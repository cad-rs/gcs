//! Sketches people drew, not this crate (tracking item C-47): a sample of
//! the FreeCAD parts library's (CC-BY 3.0; who drew each, and where it is,
//! are in `tests/real_sketches/README.md` and the manifest), written into
//! `tests/real_sketches/manifest.json` by `cargo xtask corpus sample
//! freecad-library <n>` with what gcs made of each then.
//!
//! Each is one sketch of a FreeCAD document, at the geometry FreeCAD solved
//! it to, its constraints read as gcs constraints (`xtask/src/fcsketch.rs`).
//! Held here:
//!
//! - the geometry meets the constraints (to 1e-9 of the sketch's size): they
//!   are read as FreeCAD meant them;
//! - the diagnosis there finds the freedoms left and the redundancy it found
//!   when the sample was taken, and no conflict;
//! - drawn off by a hundredth of its size (`Sketch::drift_free_params`,
//!   seeded with a hash of its id), it solves again (to 1e-9 of the size, or
//!   the solver's tolerance where that is more), and comes back where a
//!   solve from the geometry as stored goes (FreeCAD's geometry is only as
//!   near the solution as its solver's tolerance) where it did when the
//!   sample was taken.
//!
//! The whole library is measured by `cargo xtask corpus report
//! freecad-library`, outside the tests.

#![cfg(feature = "serde")]

use gcs::interchange::Model;
use gcs::{EntityKind, Sketch};
use serde_json::Value;

fn manifest() -> Value {
    let path =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/real_sketches/manifest.json");
    let text = std::fs::read_to_string(&path).expect("the sample");
    serde_json::from_str(&text).expect("JSON")
}

/// FNV-1a, as the sampler seeds each case's drift.
fn hash(text: &str) -> u64 {
    text.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

struct Case {
    id: String,
    entry: Value,
    sketch: Sketch,
    size: f64,
}

fn cases() -> Vec<Case> {
    let manifest = manifest();
    assert!(
        manifest["licence"]
            .as_str()
            .is_some_and(|l| l.starts_with("CC-BY-3.0")),
        "{}",
        manifest["licence"]
    );
    let cases = manifest["cases"].as_array().expect("cases");
    assert!(cases.len() >= 20, "{} cases", cases.len());
    cases
        .iter()
        .map(|entry| {
            let id = entry["id"].as_str().expect("an id").to_string();
            // The credit CC-BY asks for.
            for key in ["author", "path", "url", "licence_stated"] {
                assert!(
                    entry[key].as_str().is_some_and(|s| !s.trim().is_empty()),
                    "{id}: no {key}"
                );
            }
            let Ok(Model::Sketch { sketch }) = Model::from_json(&entry["document"].to_string())
            else {
                panic!("{id}: no sketch");
            };
            Case {
                size: entry["size"].as_f64().expect("a size"),
                id,
                entry: entry.clone(),
                sketch: *sketch,
            }
        })
        .collect()
}

/// The root mean square of all the equations of a sketch where it is, as a
/// solve reports its residual (a solve of no iterations would first set what
/// one equation alone fixes).
fn at_rest(sketch: &Sketch) -> f64 {
    let params = sketch.params_snapshot();
    let (mut sum, mut count) = (0.0, 0usize);
    for c in sketch.constraints() {
        let mut out = vec![0.0; c.equation_count(&sketch.entities)];
        c.residuals(&params, &sketch.entities, &mut out);
        sum += out.iter().map(|x| x * x).sum::<f64>();
        count += out.len();
    }
    (sum / count.max(1) as f64).sqrt()
}

/// Whether two sets of a sketch's numbers put it in the same place, each to
/// `tol`, an angle (an arc's ends, a contact's place on a circle or an
/// ellipse) the same once round or more (as `cargo xtask corpus report`
/// has it).
fn same_place(sketch: &Sketch, a: &[f64], b: &[f64], tol: f64) -> bool {
    let mut turns = vec![false; a.len()];
    for e in &sketch.entities {
        let at: &[usize] = match e.kind {
            EntityKind::Arc => &[3, 4],
            EntityKind::EllipseArc => &[5, 6],
            EntityKind::Contact => match e.on.map(|c| sketch.entities[c].kind) {
                Some(
                    EntityKind::Circle
                    | EntityKind::Arc
                    | EntityKind::Ellipse
                    | EntityKind::EllipseArc,
                ) => &[0],
                _ => &[],
            },
            _ => &[],
        };
        for k in at {
            if let Some(t) = turns.get_mut(e.param_start + k) {
                *t = true;
            }
        }
    }
    (a.iter().zip(b).zip(&turns)).all(|((x, y), &turn)| {
        let d = x - y;
        let tau = std::f64::consts::TAU;
        let d = if turn { d - (d / tau).round() * tau } else { d };
        d.abs() <= tol
    })
}

#[test]
fn the_geometry_freecad_solved_to_meets_the_constraints_as_read() {
    for c in cases() {
        let r = at_rest(&c.sketch);
        assert!(r <= 1e-9 * c.size, "{}: residual {r:e}", c.id);
    }
}

#[test]
fn the_diagnosis_there_is_what_it_was() {
    for c in cases() {
        let d = c.sketch.diagnose();
        assert!(
            d.conflicting.is_empty(),
            "{}: a conflict {:?}",
            c.id,
            d.conflicting
        );
        assert_eq!(
            d.dof,
            c.entry["dof"].as_i64().expect("dof"),
            "{}: freedoms",
            c.id
        );
        let redundant = d.redundant.len() + d.partially_redundant.len();
        assert_eq!(
            redundant as u64,
            c.entry["redundant"].as_u64().expect("redundant"),
            "{}: redundant",
            c.id
        );
    }
}

#[test]
fn drawn_off_it_solves_again_and_comes_back_where_it_did() {
    let (mut solved, mut back) = (0, 0);
    for c in cases() {
        let mut home = c.sketch.clone();
        home.solve();
        let mut again = c.sketch.clone();
        again.drift_free_params(0.01 * c.size, hash(&c.id));
        let r = again.solve();
        let to = (1e-9 * c.size).max(gcs::numerics::RESIDUAL_TOL);
        assert!(
            r.residual <= to,
            "{}: residual {:e} after the solve ({:?})",
            c.id,
            r.residual,
            r.status
        );
        solved += 1;
        let near = same_place(
            &c.sketch,
            &again.params_snapshot(),
            &home.params_snapshot(),
            1e-6 * c.size.max(1.0),
        );
        let was = c.entry["back"].as_bool().expect("back");
        assert_eq!(near, was, "{}: back where FreeCAD had it", c.id);
        back += usize::from(near);
    }
    assert!(solved > 0 && back > 0, "solved {solved}, back {back}");
}
