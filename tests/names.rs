//! Names a host gives entities and constraints (`gcs::names`): one to one in a
//! container, gone with what they name, kept through `compact()` and through
//! a model written out and read back, in a 2D sketch, a 3D sketch and its
//! workplanes, and an assembly.

use gcs::constraint::Constraint;
use gcs::entity::PointRef;
#[cfg(feature = "serde")]
use gcs::interchange::{Error, Model};
use gcs::rigid3d::{diagnose_assembly, Constraint as Mate, ConstraintSystem};
use gcs::space3d::{SpaceConstraint, SpacePointRef, SpaceSketch};
use gcs::{NameError, Sketch};
use glam::{DQuat, DVec3};

/// A name is of one entity and of one constraint, and is looked up both
/// ways; the empty name, a name that is taken and an entity that is not
/// there are refused; a new name takes the old one's place, which is then
/// free.
#[test]
fn a_name_is_of_one_thing_and_is_looked_up_both_ways() {
    let mut sk = Sketch::new();
    let (p, q) = (sk.add_point(0.0, 0.0), sk.add_point(3.0, 4.0));
    let d = sk.add_constraint(Constraint::point_distance(p, q, 5.0));
    assert_eq!(sk.set_entity_name(p, "origin"), Ok(()));
    assert_eq!(sk.names().entity(p), Some("origin"));
    assert_eq!(sk.names().entity_named("origin"), Some(p));
    assert_eq!(sk.set_entity_name(p, "origin"), Ok(()), "again, the same");
    assert_eq!(sk.set_entity_name(q, "origin"), Err(NameError::Taken(p)));
    assert_eq!(sk.set_entity_name(q, ""), Err(NameError::Empty));
    assert_eq!(sk.set_entity_name(7, "far"), Err(NameError::NoSuch));
    assert_eq!(sk.set_constraint_name(1, "far"), Err(NameError::NoSuch));
    // A constraint may have the name of an entity.
    assert_eq!(sk.set_constraint_name(d, "origin"), Ok(()));
    assert_eq!(sk.names().constraint_named("origin"), Some(d));
    // Renamed, the old name is free.
    assert_eq!(sk.set_entity_name(p, "start"), Ok(()));
    assert_eq!(sk.names().entity_named("origin"), None);
    assert_eq!(sk.set_entity_name(q, "origin"), Ok(()));
    let entities: Vec<(usize, &str)> = sk.names().entities().collect();
    assert_eq!(entities, [(p, "start"), (q, "origin")]);
}

/// Removed, an entity takes its name with it, and so do the constraints
/// removed with it, and a constraint removed alone; the names are free again,
/// and what is removed cannot be named. A constraint put in a named slot has
/// the name.
#[test]
fn a_name_goes_with_what_it_names() {
    let mut sk = Sketch::new();
    let base = sk.add_line(0.0, 0.0, 4.0, 0.1);
    let p = sk.add_point(1.0, 1.0);
    let flat = sk.add_constraint(Constraint::Horizontal(base));
    let held = sk.add_constraint(Constraint::fix_point(p, 1.0, 1.0));
    let long = sk.add_constraint(Constraint::LineLength {
        line: base,
        length: 4.0,
    });
    sk.set_entity_name(base, "base").unwrap();
    sk.set_constraint_name(flat, "flat").unwrap();
    sk.set_constraint_name(held, "held").unwrap();
    sk.set_constraint_name(long, "long").unwrap();
    // Put in its slot, another constraint has its name.
    sk.replace_constraint(long, Constraint::Vertical(base));
    assert_eq!(sk.names().constraint_named("long"), Some(long));

    assert_eq!(sk.remove_entity(base), [flat, long]);
    for gone in ["base", "flat", "long"] {
        assert_eq!(sk.names().entity_named(gone), None, "{gone}");
        assert_eq!(sk.names().constraint_named(gone), None, "{gone}");
    }
    assert_eq!(sk.set_entity_name(base, "x"), Err(NameError::NoSuch));
    assert_eq!(sk.set_constraint_name(flat, "x"), Err(NameError::NoSuch));
    assert_eq!(sk.set_entity_name(p, "base"), Ok(()), "free again");

    assert!(sk.remove_constraint(held));
    assert_eq!(sk.names().constraint_named("held"), None);
    assert_eq!(sk.names().constraints().count(), 0);
}

/// Compacted, what is left keeps its names under its new numbers, and a
/// report is read by them: of two distances between the same points, the
/// later one is the one to take out.
#[test]
fn names_hold_through_compact_and_read_a_report() {
    let mut sk = Sketch::new();
    let junk = sk.add_point(9.0, 9.0);
    let (p, q) = (sk.add_point(0.0, 0.0), sk.add_point(3.0, 4.0));
    let junk_held = sk.add_constraint(Constraint::fix_point(junk, 9.0, 9.0));
    let anchor = sk.add_constraint(Constraint::fix_point(p, 0.0, 0.0));
    let d5 = sk.add_constraint(Constraint::point_distance(p, q, 5.0));
    let d6 = sk.add_constraint(Constraint::point_distance(p, q, 6.0));
    for (id, name) in [(junk, "junk"), (p, "p"), (q, "q")] {
        sk.set_entity_name(id, name).unwrap();
    }
    for (index, name) in [
        (junk_held, "junk held"),
        (anchor, "anchor"),
        (d5, "d5"),
        (d6, "d6"),
    ] {
        sk.set_constraint_name(index, name).unwrap();
    }
    sk.remove_entity(junk);
    let r = sk.compact();
    assert_eq!(r.entity(p), Some(0));
    for (old, name) in [(p, "p"), (q, "q")] {
        assert_eq!(sk.names().entity_named(name), r.entity(old), "{name}");
    }
    for (old, name) in [(anchor, "anchor"), (d5, "d5"), (d6, "d6")] {
        assert_eq!(
            sk.names().constraint_named(name),
            r.constraint(old),
            "{name}"
        );
    }
    assert_eq!(sk.names().entity_named("junk"), None);
    assert_eq!(sk.names().constraint_named("junk held"), None);
    let d6 = sk.names().constraint_named("d6").unwrap();
    assert_eq!(sk.constraint_value(d6), Some(6.0), "the same constraint");

    let named = |indices: &[usize]| -> Vec<String> {
        let name = |&c: &usize| sk.names().constraint(c).unwrap().to_owned();
        indices.iter().map(name).collect()
    };
    let conflicts = sk.conflicts();
    assert_eq!(conflicts.len(), 1, "{conflicts:?}");
    assert_eq!(named(&conflicts[0].constraints), ["d6", "d5"]);
    assert_eq!(named(&[conflicts[0].suggested()]), ["d6"]);
}

/// A 3D sketch names its own entities and constraints, and each workplane's
/// sketch its own, apart (one name in both); a report numbers them all in one
/// list and is read by name; an entity removed from a workplane takes the
/// names of what goes with it, in the plane and in space; compacted, the names
/// hold.
#[test]
fn a_three_d_sketch_and_its_workplanes_have_names() {
    let mut space = SpaceSketch::new();
    let junk = space.add_point(9.0, 9.0, 9.0);
    let a = space.add_point(0.0, 0.0, 1.0);
    let wp = space.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let b = space.workplane_mut(wp).add_point(0.5, 0.25);
    let c = space.workplane_mut(wp).add_point(1.0, 0.0);
    let on_b = SpacePointRef::OnWorkplane {
        workplane: wp,
        point: PointRef::Point(b),
    };
    let held = space.add_constraint(SpaceConstraint::fix_point(a, 0.0, 0.0, 1.0));
    let above = space.add_constraint(SpaceConstraint::point_distance(a, on_b, 1.0));
    let fix_b = (space.workplane_mut(wp)).add_constraint(Constraint::fix_point(b, 0.5, 0.25));
    let fix_c = (space.workplane_mut(wp)).add_constraint(Constraint::fix_point(c, 1.0, 0.0));
    space.set_entity_name(junk, "junk").unwrap();
    space.set_entity_name(a, "a").unwrap();
    space.set_constraint_name(held, "held").unwrap();
    space.set_constraint_name(above, "above").unwrap();
    let plane = space.workplane_mut(wp);
    plane.set_entity_name(b, "a").unwrap();
    plane.set_entity_name(c, "c").unwrap();
    plane.set_constraint_name(fix_b, "fix b").unwrap();
    plane.set_constraint_name(fix_c, "fix c").unwrap();
    assert_eq!(space.names().entity_named("a"), Some(a));
    assert_eq!(space.workplane(wp).names().entity_named("a"), Some(b));
    // The numbering of reports: the 3D sketch's, then the workplane's.
    let own = space.constraints.len();
    assert_eq!(space.reported_constraint_name(above), Some("above"));
    assert_eq!(space.reported_constraint_name(own + fix_c), Some("fix c"));
    assert_eq!(
        space.reported_constraint_name(own + 2),
        None,
        "past the end"
    );
    let entities = space.entities.len();
    assert_eq!(space.reported_entity_name(entities + c), Some("c"));

    let removed = space.remove_workplane_entity(wp, b);
    assert_eq!(removed, [above, own + fix_b]);
    assert_eq!(space.names().constraint_named("above"), None);
    let plane = space.workplane(wp).names();
    assert_eq!(
        (plane.entity_named("a"), plane.constraint_named("fix b")),
        (None, None)
    );

    space.remove_entity(junk);
    assert_eq!(space.names().entity_named("junk"), None);
    let r = space.compact();
    assert_eq!(space.names().entity_named("a"), r.sketch.entity(a));
    assert_eq!(
        space.names().constraint_named("held"),
        r.sketch.constraint(held)
    );
    let plane = space.workplane(wp).names();
    assert_eq!(plane.entity_named("c"), r.workplanes[wp].entity(c));
    assert_eq!(
        plane.constraint_named("fix c"),
        r.workplanes[wp].constraint(fix_c)
    );
    assert_eq!(space.names().entity_named("junk"), None);
}

/// An assembly names its bodies and constraints: a body removed takes its
/// name and those of its constraints, and compacted, the rest hold; its
/// diagnosis is read by name.
#[test]
fn an_assembly_names_its_bodies_and_constraints() {
    let mut system = ConstraintSystem::with_components(3);
    let junk_fixed = system.add_constraint(Mate::fixed(0, DVec3::ZERO));
    let ground = system.add_constraint(Mate::fixed(1, DVec3::ZERO));
    let rod = system.add_constraint(Mate::distance(1, DVec3::ZERO, 2, DVec3::ZERO, 1.0));
    for (body, name) in [(0, "junk"), (1, "ground"), (2, "door")] {
        system.set_component_name(body, name).unwrap();
    }
    for (index, name) in [(junk_fixed, "junk fixed"), (ground, "ground"), (rod, "rod")] {
        system.set_constraint_name(index, name).unwrap();
    }
    assert_eq!(
        system.set_component_name(1, "door"),
        Err(NameError::Taken(2))
    );
    assert_eq!(system.set_component_name(3, "x"), Err(NameError::NoSuch));

    assert_eq!(system.remove_component(0), [junk_fixed]);
    assert_eq!(system.names().entity_named("junk"), None);
    assert_eq!(system.names().constraint_named("junk fixed"), None);
    assert_eq!(system.set_component_name(0, "x"), Err(NameError::NoSuch));
    let r = system.compact();
    assert_eq!(system.names().entity_named("door"), Some(1));
    assert_eq!(system.names().entity_named("ground"), r.entity(1));
    assert_eq!(system.names().constraint_named("rod"), r.constraint(rod));

    // Its diagnosis numbers constraints by slot, as the sketches do: read by
    // name, the ground held twice is held again.
    let again = system.add_constraint(Mate::fixed(0, DVec3::ZERO));
    system.set_constraint_name(again, "again").unwrap();
    let d = diagnose_assembly(&system, &[DVec3::ZERO, DVec3::X], &[DQuat::IDENTITY; 2]);
    let named: Vec<&str> = (d.redundant.iter())
        .map(|&c| system.names().constraint(c).unwrap())
        .collect();
    assert_eq!(named, ["again"], "{d:?}");
}

/// Written out and read back, a model has its names; a name of what is not
/// there, two names of one thing and an empty name are not read. (Written
/// out with `serde`: the crate alone has no `interchange` without it.)
#[cfg(feature = "serde")]
#[test]
fn names_are_written_out_and_read_back() {
    let mut sk = Sketch::new();
    let (p, q) = (sk.add_point(0.0, 0.0), sk.add_point(3.0, 4.0));
    let gone = sk.add_point(1.0, 1.0);
    let d = sk.add_constraint(Constraint::point_distance(p, q, 5.0));
    sk.set_entity_name(p, "p").unwrap();
    sk.set_entity_name(q, "q").unwrap();
    sk.set_constraint_name(d, "d").unwrap();
    sk.remove_entity(gone);
    let mut system = ConstraintSystem::with_components(1);
    system.add_constraint(Mate::fixed(0, DVec3::ZERO));
    system.set_component_name(0, "base").unwrap();
    let mut space = SpaceSketch::new();
    let wp = space.add_workplane([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let w = space.workplane_mut(wp).add_point(0.5, 0.25);
    space.workplane_mut(wp).set_entity_name(w, "w").unwrap();
    let models = [
        Model::Sketch {
            sketch: Box::new(sk.clone()),
        },
        Model::Space {
            sketch: Box::new(space),
        },
        Model::Assembly {
            system: Box::new(system),
            positions: vec![DVec3::ZERO],
            rotations: vec![DQuat::IDENTITY],
        },
    ];
    for model in &models {
        let back = Model::from_json(&model.to_json().unwrap()).unwrap();
        assert_eq!(format!("{back:?}"), format!("{model:?}"));
    }
    let Model::Sketch { sketch: back } = Model::from_json(&models[0].to_json().unwrap()).unwrap()
    else {
        unreachable!()
    };
    assert_eq!(back.names(), sk.names());

    let document: serde_json::Value = serde_json::from_str(&models[0].to_json().unwrap()).unwrap();
    let names = &document["model"]["sketch"]["names"];
    assert_eq!(names["entities"], serde_json::json!({"p": 0, "q": 1}));
    assert_eq!(names["constraints"], serde_json::json!({"d": 0}));
    let with_names = |entities: serde_json::Value| {
        let mut changed = document.clone();
        changed["model"]["sketch"]["names"]["entities"] = entities;
        changed.to_string()
    };
    for (entities, said) in [
        (
            serde_json::json!({"p": 0, "gone": 2}),
            "entity 2, which is not there",
        ),
        (
            serde_json::json!({"p": 0, "far": 9}),
            "entity 9, which is not there",
        ),
    ] {
        match Model::from_json(&with_names(entities)) {
            Err(Error::Invalid(what)) => assert!(what.iter().any(|w| w.contains(said)), "{what:?}"),
            other => panic!("{other:?} for {said}"),
        }
    }
    for (entities, said) in [
        (serde_json::json!({"p": 0, "also p": 0}), "two names"),
        (serde_json::json!({"": 0}), "cannot be empty"),
    ] {
        match Model::from_json(&with_names(entities)) {
            Err(Error::Json(e)) => assert!(e.to_string().contains(said), "{e}"),
            other => panic!("{other:?} for {said}"),
        }
    }
}
