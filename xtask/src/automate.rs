//! AutoMate's assemblies as gcs assemblies.
//!
//! Each assembly of `assemblies.zip` (`assemblies/<id>.json`) has its part
//! occurrences, each with its pose in the assembly (a 4 × 4 transform, row
//! major, in metres) and whether it is fixed, and its mates, each between two
//! occurrences, of an Onshape mate type, at two mate connector frames (4 × 4,
//! one on each occurrence, in its own coordinates). An occurrence is a body
//! here, at the pose the assembly has it in (a solution: Onshape solved it).
//!
//! What each mate becomes, its two frames the joint's:
//!
//! - fastened: a `Lock`, at the pose of the second frame against the first
//!   that the frames being one makes;
//! - revolute, slider, cylindrical, planar, ball: that `Joint` (a slider is a
//!   prismatic joint);
//! - pin slot: a planar `Joint` from the second frame to the first, with its
//!   Y driven to nothing (a turn about Z and a slide along X are left): the
//!   slot is along the X axis of the second frame, as the poses Onshape
//!   solved show (taken from the first, a fifth of the pin slots were not met
//!   where the two frames are turned about Z);
//! - parallel: `Parallel` of the two Z axes.
//!
//! A fixed occurrence is `Fixed` where it is; a mate group, `Lock`s of its
//! occurrences to the first where they are. Tangent mates (of faces, which
//! the data does not have) and mate relations (gears, racks, screws, linear)
//! are not converted, and counted.
//!
//! **What the data leaves out of a mate.** Onshape's mate dialog has options
//! that the mate connector frames of the data do not carry: the primary axis
//! flipped (the second Z the other way), the secondary axis reoriented (a
//! quarter turn about Z) and an offset along Z. Each is read back from where
//! the poses as stored have the two frames, within what that option can do
//! and only for a mate it does something to: a flip where the two Z axes are
//! opposite (all but the ball and parallel mates); quarter turns about Z for
//! the fastened and slider mates (the others are free to turn about it); an
//! offset along Z for the fastened, revolute, planar and pin slot mates (the
//! slider and cylindrical are free to slide along it). How many mates took
//! each is counted. What is left over, the poses do not meet: those are in
//! the data so, and the report shows them.

use std::collections::BTreeMap;
use std::fs;
use std::io::Read;

use gcs::interchange::Model;
use gcs::rigid3d::{Constraint, ConstraintSystem, Coordinate, Frame, Joint};
use glam::{DMat3, DMat4, DQuat, DVec3};
use serde::Deserialize;
use serde_json::json;

use crate::cases;
use crate::fetch;
use crate::sources::Source;

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Assembly {
    assembly_id: String,
    occurrences: Vec<Occurrence>,
    #[serde(default)]
    mates: Vec<Mate>,
    #[serde(default)]
    mate_relations: Vec<serde_json::Value>,
    #[serde(default)]
    mate_groups: Vec<Group>,
    #[serde(default)]
    sub_assemblies: Vec<serde_json::Value>,
}

/// A list of numbers, some of which the data writes as text.
fn numbers<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Vec<f64>, D::Error> {
    let values: Vec<serde_json::Value> = Deserialize::deserialize(d)?;
    (values.iter())
        .map(|v| match v {
            serde_json::Value::Number(n) => n.as_f64(),
            serde_json::Value::String(s) => s.parse().ok(),
            _ => None,
        })
        .collect::<Option<Vec<f64>>>()
        .ok_or_else(|| serde::de::Error::custom("not a number"))
}

fn frames<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Vec<Vec<f64>>, D::Error> {
    #[derive(Deserialize)]
    struct Numbers(#[serde(deserialize_with = "numbers")] Vec<f64>);
    let list: Vec<Numbers> = Deserialize::deserialize(d)?;
    Ok(list.into_iter().map(|n| n.0).collect())
}

#[derive(Deserialize)]
struct Occurrence {
    #[serde(deserialize_with = "numbers")]
    transform: Vec<f64>,
    #[serde(default)]
    fixed: bool,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Mate {
    mate_type: String,
    occurrences: Vec<usize>,
    #[serde(deserialize_with = "frames")]
    mcfs: Vec<Vec<f64>>,
}

#[derive(Deserialize)]
struct Group {
    occurrences: Vec<usize>,
}

/// A row-major 4 × 4 as a rigid motion: its turn and where it takes the
/// origin, or none where it is not one (to 1e-6).
pub fn rigid(m: &[f64]) -> Option<(DQuat, DVec3)> {
    if m.len() != 16 || m.iter().any(|x| !x.is_finite()) {
        return None;
    }
    let matrix = DMat4::from_cols_array(&[
        m[0], m[4], m[8], m[12], m[1], m[5], m[9], m[13], m[2], m[6], m[10], m[14], m[3], m[7],
        m[11], m[15],
    ]);
    let r = DMat3::from_mat4(matrix);
    let orthonormal = (r.transpose() * r - DMat3::IDENTITY)
        .to_cols_array()
        .iter()
        .all(|x| x.abs() < 1e-6);
    let bottom = [m[12], m[13], m[14], m[15]];
    if !orthonormal || r.determinant() < 0.0 || bottom != [0.0, 0.0, 0.0, 1.0] {
        return None;
    }
    Some((
        DQuat::from_mat3(&r).normalize(),
        DVec3::new(m[3], m[7], m[11]),
    ))
}

/// The second frame of a mate of `kind` with the options its dialog had that
/// the data leaves out (see the module docs), read from where the bodies are
/// (`at`: the first body's position and turn, then the second's); each one
/// taken counted in `taken`.
fn options(
    kind: &str,
    f1: Frame,
    mut f2: Frame,
    at: (DVec3, DQuat, DVec3, DQuat),
    taken: &mut BTreeMap<String, usize>,
) -> Frame {
    let (pa, qa, pb, qb) = at;
    // The second frame against the first, where the bodies are.
    let relative = |f2: Frame| {
        let (o1, r1) = (pa + qa * f1.origin, qa * f1.rotation);
        let (o2, r2) = (pb + qb * f2.origin, qb * f2.rotation);
        (r1.inverse() * (o2 - o1), r1.inverse() * r2)
    };
    let axis = !matches!(kind, "BALL" | "PARALLEL");
    let quarters = matches!(kind, "FASTENED" | "SLIDER");
    let offset = matches!(kind, "FASTENED" | "REVOLUTE" | "PLANAR" | "PIN_SLOT");
    if axis && (relative(f2).1 * DVec3::Z).z < 0.0 {
        f2.rotation *= DQuat::from_rotation_x(std::f64::consts::PI);
        *taken.entry(format!("{kind}: flipped")).or_default() += 1;
    }
    if quarters {
        let x = relative(f2).1 * DVec3::X;
        let turn = x.y.atan2(x.x);
        let quarter = (turn / std::f64::consts::FRAC_PI_2).round();
        let snapped = quarter * std::f64::consts::FRAC_PI_2;
        if quarter != 0.0 && (turn - snapped).abs() < 1e-6 {
            f2.rotation *= DQuat::from_rotation_z(-snapped);
            *taken.entry(format!("{kind}: quarter turns")).or_default() += 1;
        }
    }
    if offset {
        let z = relative(f2).0.z;
        if z != 0.0 {
            f2.origin -= f2.rotation * DVec3::new(0.0, 0.0, z);
            let size = (f1.origin.length() + f2.origin.length()).max(1e-3);
            if z.abs() > 1e-9 * size {
                *taken.entry(format!("{kind}: offset along Z")).or_default() += 1;
            }
        }
    }
    f2
}

/// What became of an assembly: the case, and what of it was left out.
pub struct Converted {
    pub id: String,
    pub model: Option<Model>,
    /// What was not converted, by kind ("a TANGENT mate", …): a case with any
    /// is not written.
    pub left: BTreeMap<String, usize>,
    /// The mates, by type, of the assembly.
    pub mates: BTreeMap<String, usize>,
    pub bodies: usize,
}

fn convert_one(a: &Assembly) -> Converted {
    let mut left: BTreeMap<String, usize> = BTreeMap::new();
    let mut mates: BTreeMap<String, usize> = BTreeMap::new();
    let mut leave = |what: String| *left.entry(what).or_default() += 1;
    let mut system = ConstraintSystem::with_components(a.occurrences.len());
    let mut positions = Vec::new();
    let mut rotations = Vec::new();
    for o in &a.occurrences {
        match rigid(&o.transform) {
            Some((q, p)) => {
                positions.push(p);
                rotations.push(q);
            }
            None => {
                leave("an occurrence that is no rigid motion".into());
                positions.push(DVec3::ZERO);
                rotations.push(DQuat::IDENTITY);
            }
        }
    }
    for (b, o) in a.occurrences.iter().enumerate() {
        if o.fixed {
            system.add_constraint(Constraint::fixed_with_orientation(
                b,
                positions[b],
                rotations[b],
            ));
        }
    }
    for m in &a.mates {
        *mates.entry(m.mate_type.clone()).or_default() += 1;
        let [b1, b2] = m.occurrences[..] else {
            leave(format!(
                "a {} mate of {} occurrences",
                m.mate_type,
                m.occurrences.len()
            ));
            continue;
        };
        if b1 >= positions.len() || b2 >= positions.len() || b1 == b2 || m.mcfs.len() != 2 {
            leave(format!(
                "a {} mate that names no two occurrences",
                m.mate_type
            ));
            continue;
        }
        let (Some((q1, p1)), Some((q2, p2))) = (rigid(&m.mcfs[0]), rigid(&m.mcfs[1])) else {
            leave(format!(
                "a {} mate whose frames are no rigid motions",
                m.mate_type
            ));
            continue;
        };
        let f1 = Frame::new(p1, q1);
        let at = (positions[b1], rotations[b1], positions[b2], rotations[b2]);
        let f2 = options(&m.mate_type, f1, Frame::new(p2, q2), at, &mut mates);
        let (q2, p2) = (f2.rotation, f2.origin);
        let joint = |kind| Constraint::joint(b1, f1, b2, f2, kind);
        match m.mate_type.as_str() {
            "FASTENED" => {
                // body2 ∘ f2 = body1 ∘ f1: body2 = body1 ∘ (f1 ∘ f2⁻¹).
                let rotation = q1 * q2.inverse();
                let translation = p1 - rotation * p2;
                system.add_constraint(Constraint::lock(b1, b2, translation, rotation));
            }
            "REVOLUTE" => {
                system.add_constraint(joint(Joint::Revolute));
            }
            "SLIDER" => {
                system.add_constraint(joint(Joint::Prismatic));
            }
            "CYLINDRICAL" => {
                system.add_constraint(joint(Joint::Cylindrical));
            }
            "PLANAR" => {
                system.add_constraint(joint(Joint::Planar));
            }
            "BALL" => {
                system.add_constraint(joint(Joint::Ball));
            }
            "PIN_SLOT" => {
                let j = system.add_constraint(Constraint::joint(b2, f2, b1, f1, Joint::Planar));
                system.add_constraint(Constraint::drive(j, Coordinate::Y, 0.0));
            }
            "PARALLEL" => {
                system.add_constraint(Constraint::parallel(b1, q1 * DVec3::Z, b2, q2 * DVec3::Z));
            }
            other => leave(format!("a {other} mate")),
        }
    }
    for g in &a.mate_groups {
        let mut members = g
            .occurrences
            .iter()
            .copied()
            .filter(|&b| b < positions.len());
        if let Some(first) = members.next() {
            for b in members.filter(|&b| b != first) {
                let rotation = rotations[first].inverse() * rotations[b];
                let translation = rotations[first].inverse() * (positions[b] - positions[first]);
                system.add_constraint(Constraint::lock(first, b, translation, rotation));
            }
        }
    }
    for r in &a.mate_relations {
        let kind = r["relationType"].as_str().unwrap_or("?");
        leave(format!("a {kind} mate relation"));
    }
    if !a.sub_assemblies.is_empty() {
        // Their parts are among the occurrences, flattened; counted only.
        *mates.entry("(sub-assemblies)".into()).or_default() += a.sub_assemblies.len();
    }
    let model = left.is_empty().then(|| Model::Assembly {
        system: Box::new(system),
        positions,
        rotations,
    });
    Converted {
        id: a.assembly_id.clone(),
        model,
        left,
        mates,
        bodies: a.occurrences.len(),
    }
}

/// Every assembly of the archive, read and converted, `each` called with
/// each in the order of the archive (the first `limit`, where there is one).
pub fn each(
    source: &Source,
    limit: Option<usize>,
    mut each: impl FnMut(Converted),
) -> Result<usize, String> {
    let path = fetch::path_of(source, "assemblies.zip")?;
    let file = fs::File::open(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut zip = zip::ZipArchive::new(file).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut done = 0;
    for i in 0..zip.len() {
        if limit.is_some_and(|n| done >= n) {
            break;
        }
        let mut entry = zip
            .by_index(i)
            .map_err(|e| format!("{}: {e}", path.display()))?;
        let name = entry
            .name()
            .map_err(|e| format!("{}: {e}", path.display()))?
            .into_owned();
        if !name.ends_with(".json") {
            continue;
        }
        let mut text = String::new();
        entry
            .read_to_string(&mut text)
            .map_err(|e| format!("{name}: {e}"))?;
        let assembly: Assembly = serde_json::from_str(&text).map_err(|e| format!("{name}: {e}"))?;
        each(convert_one(&assembly));
        done += 1;
    }
    Ok(done)
}

/// Converts the archive: each assembly all of which is converted, as a case
/// (`cases.rs`), and a manifest of what became of the rest and of what was
/// left out.
pub fn convert(source: &Source, limit: Option<usize>, files: bool) -> Result<(), String> {
    let dir = source.converted();
    let mut writer = cases::Writer::create(&dir, files)?;
    let mut left_out: BTreeMap<String, usize> = BTreeMap::new();
    let mut mates: BTreeMap<String, usize> = BTreeMap::new();
    let mut not_written = 0usize;
    let mut failed = None;
    let read = each(source, limit, |c| {
        for (k, n) in &c.mates {
            *mates.entry(k.clone()).or_default() += n;
        }
        for (k, n) in &c.left {
            *left_out.entry(k.clone()).or_default() += n;
        }
        let Some(model) = c.model else {
            not_written += 1;
            return;
        };
        if let Err(why) = writer.case(&c.id, "automate", &model, json!({"bodies": c.bodies})) {
            failed.get_or_insert(why);
        }
    })?;
    if let Some(why) = failed {
        return Err(why);
    }
    let written = writer.count;
    let generator = format!("cargo xtask corpus convert {}", source.name);
    writer.finish(&generator)?;
    let manifest = json!({
        "generator": generator,
        "source": source.title,
        "licence": source.licence,
        "attribution": source.attribution,
        "read": read,
        "written": written,
        "not_written": not_written,
        "mates": mates,
        "left_out": left_out,
    });
    let text = serde_json::to_string_pretty(&manifest).map_err(|e| e.to_string())?
        + "
";
    fs::write(dir.join("manifest.json"), text).map_err(|e| format!("{}: {e}", dir.display()))?;
    println!("  {read} assemblies read, {written} written to {} ({not_written} with something not converted)", dir.display());
    println!("  mates, and the options read back for them:");
    for (what, n) in &mates {
        println!("    {n:>8}  {what}");
    }
    println!("  not converted:");
    for (what, n) in &left_out {
        println!("    {n:>8}  {what}");
    }
    Ok(())
}
