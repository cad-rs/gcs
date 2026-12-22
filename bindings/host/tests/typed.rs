//! The typed 3D sketch and assembly of the bindings (`gcs_host::SpaceSketch`,
//! `gcs_host::Assembly`, C-40): built a call at a time they come to the same
//! document as the requests by name that build them; they are solved,
//! dragged and driven; what does not fit them is refused and changes nothing;
//! and every family takes one edit or query of a request at a time.

use gcs::rigid3d::{ConstraintKind, Cursor, Grip};
use gcs::space3d::{SpaceConstraint, SpacePointRef};
use gcs::PointRef;
use gcs_host::{Assembly, SpaceSketch};
use glam::{DQuat, DVec3};
use serde_json::{json, Value};

/// Answers a request of edits of a model of `family`, from none.
fn built(family: &str, edits: Value) -> Value {
    let asked = json!({ "format": "gcs", "version": 1, "request": "edit", "family": family, "edits": edits });
    let answer: Value = serde_json::from_str(&gcs_host::request(&asked.to_string())).unwrap();
    assert_eq!(answer["answer"], "edited", "{answer}");
    answer["model"].clone()
}

/// The model of a document.
fn model_of(document: &str) -> Value {
    let mut file: Value = serde_json::from_str(document).unwrap();
    file["model"].take()
}

/// A post of height 5 standing on a floor at a spot, by typed calls, every
/// entity and constraint named as the request names them.
fn post() -> SpaceSketch {
    let mut sk = SpaceSketch::new();
    let floor = sk.add_plane([0.0; 3], [0.0, 0.0, 1.0]).unwrap();
    sk.set_entity_name(floor, "floor").unwrap();
    sk.fix_entity(floor).unwrap();
    let spot = sk.add_point([1.0, 2.0, 0.0]).unwrap();
    sk.set_entity_name(spot, "spot").unwrap();
    sk.fix_entity(spot).unwrap();
    let post = sk.add_line([1.1, 2.2, 0.3], [1.5, 1.8, 4.0]).unwrap();
    sk.set_entity_name(post, "post").unwrap();
    let foot =
        SpaceConstraint::Coincident(SpacePointRef::LineStart(post), SpacePointRef::Point(spot));
    let named = [
        ("foot", foot),
        (
            "upright",
            SpaceConstraint::LinePerpendicularPlane {
                line: post,
                plane: floor,
            },
        ),
        (
            "height",
            SpaceConstraint::LineLength {
                line: post,
                length: 5.0,
            },
        ),
    ];
    for (name, c) in named {
        let index = sk.add_constraint(c).unwrap();
        sk.set_constraint_name(index, name).unwrap();
    }
    assert!(sk.solve(None).unwrap().converged);
    sk
}

#[test]
fn a_space_sketch_built_call_by_call_is_the_one_a_request_builds() {
    let by_request = built(
        "space",
        json!([
            { "edit": "add_plane", "name": "floor", "through": [0, 0, 0], "normal": [0, 0, 1] },
            { "edit": "fix", "entity": "floor" },
            { "edit": "add_point", "name": "spot", "at": [1, 2, 0] },
            { "edit": "fix", "entity": "spot" },
            { "edit": "add_line", "name": "post", "from": [1.1, 2.2, 0.3], "to": [1.5, 1.8, 4] },
            { "edit": "constrain", "name": "foot",
              "constraint": { "Coincident": [{ "LineStart": "post" }, { "Point": "spot" }] } },
            { "edit": "constrain", "name": "upright",
              "constraint": { "LinePerpendicularPlane": { "line": "post", "plane": "floor" } } },
            { "edit": "constrain", "name": "height",
              "constraint": { "LineLength": { "line": "post", "length": 5 } } },
            { "edit": "solve" }
        ]),
    );
    let sk = post();
    assert_eq!(model_of(&sk.to_json().unwrap()), by_request);
    assert_eq!(sk.dof().unwrap(), 0);
    let top = sk.point_coords(SpacePointRef::LineEnd(2)).unwrap();
    assert!(
        (DVec3::from(top) - DVec3::new(1.0, 2.0, 5.0)).length() < 1e-9,
        "{top:?}"
    );
    // Read back as a document, it is the same.
    let again = SpaceSketch::from_json(&sk.to_json().unwrap()).unwrap();
    assert_eq!(again.to_json().unwrap(), sk.to_json().unwrap());
    // And a query by name answers of it.
    let described = sk.query(json!({ "query": "describe" })).unwrap();
    assert_eq!(described["constraints"][2]["constraint"], "height");
    assert_eq!(sk.measure(2).unwrap(), Some(5.0));
}

#[test]
fn a_space_sketch_is_dragged_call_by_call() {
    let mut sk = post();
    // Its height taken away, the top is dragged out sideways and up: the post
    // stays upright on its spot, and comes as high as the cursor.
    let height = sk.constraint_named("height").unwrap();
    sk.remove_constraint(height).unwrap();
    assert_eq!(sk.dof().unwrap(), 1);
    let top = SpacePointRef::LineEnd(sk.entity_named("post").unwrap());
    let drag = sk.begin_drag(&[top], Some(30)).unwrap();
    for k in 1..=10 {
        let z = 5.0 + 0.2 * f64::from(k);
        let frame = sk
            .drag_to(&drag, &[Cursor::At(DVec3::new(1.5, 2.0, z))])
            .unwrap();
        let converged = [
            gcs::SolveStatus::Converged,
            gcs::SolveStatus::ConvergedToPrecision,
        ];
        assert!(converged.contains(&frame.status), "{frame:?}");
    }
    assert!(sk.end_drag(drag).unwrap().converged);
    let at = DVec3::from(sk.point_coords(top).unwrap());
    assert!((at - DVec3::new(1.0, 2.0, 7.0)).length() < 1e-6, "{at}");
    // A cursor for no handle, or one that is no number, moves nothing.
    let drag = sk.begin_drag(&[top], None).unwrap();
    assert!(sk.drag_to(&drag, &[]).is_err());
    let nowhere = Cursor::At(DVec3::new(f64::NAN, 0.0, 0.0));
    assert!(sk.drag_to(&drag, &[nowhere]).is_err());
    assert_eq!(DVec3::from(sk.point_coords(top).unwrap()), at);
}

#[test]
fn a_workplane_is_added_typed_and_its_sketch_edited_by_name() {
    let mut sk = SpaceSketch::new();
    let w = sk
        .add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], Some([1.0, 0.0, 0.0]))
        .unwrap();
    assert_eq!((w, sk.workplane_count()), (0, 1));
    let made = sk
        .edit(json!({ "edit": "workplane", "workplane": 0, "edits": [
            { "edit": "add_point", "name": "c", "x": 1, "y": 3 },
        ] }))
        .unwrap();
    assert_eq!(made["results"][0]["entity"], "c");
    let c = SpacePointRef::on(0, PointRef::Point(0));
    assert_eq!(sk.point_coords(c).unwrap(), [1.0, 3.0, 2.0]);
    let at = sk.workplane_at(0).unwrap();
    assert_eq!(
        (at.origin, at.axes, at.frame),
        ([0.0, 0.0, 2.0], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], None)
    );
    // Let move and held 3 higher by a 3D dimension of its point, it goes up.
    let frame = sk.free_workplane(0).unwrap();
    assert_eq!(sk.workplane_at(0).unwrap().frame, Some(frame));
    let floor = sk.add_plane([0.0; 3], [0.0, 0.0, 1.0]).unwrap();
    sk.fix_entity(floor).unwrap();
    sk.add_constraint(SpaceConstraint::PointPlaneDistance {
        point: c,
        plane: floor,
        distance: 5.0,
    })
    .unwrap();
    assert!(sk.solve(None).unwrap().converged);
    assert!((sk.point_coords(c).unwrap()[2] - 5.0).abs() < 1e-9);
    assert_eq!(sk.workplane_sketch(0).unwrap().entity_named("c"), Some(0));
}

#[test]
fn what_does_not_fit_a_space_sketch_is_refused_and_changes_nothing() {
    let mut sk = post();
    let before = sk.to_json().unwrap();
    let post = sk.entity_named("post").unwrap();
    let refused = [
        sk.add_point([f64::INFINITY, 0.0, 0.0]).map(|_| ()),
        sk.add_plane([0.0; 3], [0.0; 3]).map(|_| ()),
        sk.add_cylinder([0.0; 3], [0.0; 3], 1.0).map(|_| ()),
        sk.add_spline(&[[0.0; 3]; 3]).map(|_| ()),
        sk.add_constraint(SpaceConstraint::LineLength {
            line: 99,
            length: 1.0,
        })
        .map(|_| ()),
        sk.add_constraint(SpaceConstraint::LineLength {
            line: 0,
            length: 1.0,
        })
        .map(|_| ()),
        sk.point_coords(SpacePointRef::SphereCenter(post))
            .map(|_| ()),
        sk.point_coords(SpacePointRef::on(3, PointRef::Point(0)))
            .map(|_| ()),
        sk.set_constraint_value(0, 2.0),
        sk.set_constraint_value(2, f64::NAN),
        sk.remove_entity(99).map(|_| ()),
        sk.set_entity_name(post, "floor"),
        sk.free_workplane(0).map(|_| ()),
        sk.begin_drag(&[], None).map(|_| ()),
        // An edit by name: the name is taken, so the point is not added either.
        sk.edit(json!({ "edit": "add_point", "name": "spot", "at": [0, 0, 0] }))
            .map(|_| ()),
        sk.edit(json!({ "edit": "no_such_edit" })).map(|_| ()),
        sk.query(json!({ "query": "no_such_query" })).map(|_| ()),
    ];
    for (k, r) in refused.iter().enumerate() {
        assert!(r.is_err(), "{k}: {r:?}");
    }
    assert_eq!(sk.to_json().unwrap(), before);
}

/// A base held where it is and an arm hinged to it at the origin, turned by
/// a motor to half a radian, by typed calls, named as the request names
/// them.
fn hinge() -> (Assembly, usize, usize) {
    let mut asm = Assembly::new();
    let base = asm.add_body([0.0; 3], [0.0, 0.0, 0.0, 1.0], 1.0).unwrap();
    asm.set_body_name(base, "base").unwrap();
    let arm = asm
        .add_body([0.1, -0.2, 0.05], [0.02, 0.0, 0.1, 1.0], 1.0)
        .unwrap();
    asm.set_body_name(arm, "arm").unwrap();
    let held = asm.ground(base).unwrap();
    asm.set_constraint_name(held, "held").unwrap();
    let frame = gcs::rigid3d::Frame::new(DVec3::ZERO, DQuat::IDENTITY);
    let joint = ConstraintKind::Joint {
        body1: base,
        frame1: frame,
        body2: arm,
        frame2: frame,
        joint: gcs::rigid3d::Joint::Revolute,
    };
    let hinge = asm.add_constraint(joint).unwrap();
    asm.set_constraint_name(hinge, "hinge").unwrap();
    let drive = ConstraintKind::Drive {
        joint: hinge,
        coordinate: gcs::rigid3d::Coordinate::Angle,
        value: 0.5,
    };
    let turn = asm.add_constraint(drive).unwrap();
    asm.set_constraint_name(turn, "turn").unwrap();
    assert!(asm.solve(None).unwrap().converged);
    (asm, arm, turn)
}

/// The direction body `arm`'s x axis is turned to.
fn x_axis(asm: &Assembly, arm: usize) -> DVec3 {
    DQuat::from_array(asm.pose(arm).unwrap().rotation) * DVec3::X
}

#[test]
fn an_assembly_built_call_by_call_is_the_one_a_request_builds() {
    let frame = json!({ "origin": [0, 0, 0], "rotation": [0, 0, 0, 1] });
    let by_request = built(
        "assembly",
        json!([
            { "edit": "add_body", "name": "base" },
            { "edit": "add_body", "name": "arm", "position": [0.1, -0.2, 0.05], "rotation": [0.02, 0, 0.1, 1] },
            { "edit": "ground", "body": "base", "name": "held" },
            { "edit": "constrain", "name": "hinge", "constraint": { "Joint": {
                "body1": "base", "frame1": frame, "body2": "arm", "frame2": frame, "joint": "Revolute" } } },
            { "edit": "constrain", "name": "turn", "constraint": { "Drive": {
                "joint": "hinge", "coordinate": "Angle", "value": 0.5 } } },
            { "edit": "solve" }
        ]),
    );
    let (asm, arm, turn) = hinge();
    assert_eq!(model_of(&asm.to_json().unwrap()), by_request);
    assert_eq!(asm.dof().unwrap(), 0);
    assert!((x_axis(&asm, arm) - DVec3::new(0.5_f64.cos(), 0.5_f64.sin(), 0.0)).length() < 1e-9);
    assert!((asm.measure(turn).unwrap().unwrap() - 0.5).abs() < 1e-9);
    let advice = asm.query(json!({ "query": "advise" })).unwrap();
    assert_eq!(advice, json!([]), "{advice}");
}

#[test]
fn an_assembly_is_driven_and_dragged_by_a_motion() {
    let (mut asm, arm, turn) = hinge();
    let pi = std::f64::consts::PI;
    // Driven a quarter turn on, then all the way: the drive keeps the value
    // it came to, and the arm is where it says.
    let mut motion = asm.begin_motion().unwrap();
    let frame = asm
        .drive_to(&mut motion, &[(turn, 0.5 + pi / 2.0)])
        .unwrap();
    assert!(frame.reached, "{frame:?}");
    let at = 0.5 + pi / 2.0;
    assert!((x_axis(&asm, arm) - DVec3::new(at.cos(), at.sin(), 0.0)).length() < 1e-9);
    let frame = asm.drive_to(&mut motion, &[(turn, 3.0 * pi)]).unwrap();
    assert!(
        frame.reached && (frame.values[0] - 3.0 * pi).abs() < 1e-9,
        "{frame:?}"
    );
    assert!((asm.constraint_value(turn).unwrap().unwrap() - 3.0 * pi).abs() < 1e-9);
    // What drives nothing, or twice, is refused.
    assert!(asm.drive_to(&mut motion, &[(0, 1.0)]).is_err());
    assert!(asm
        .drive_to(&mut motion, &[(turn, 1.0), (turn, 2.0)])
        .is_err());
    // The motor off, the motion is of the assembly as it was: refused, and
    // another is begun; the tip is taken round a quarter turn from where it is.
    asm.set_constraint_enabled(turn, false).unwrap();
    let tip = Grip {
        body: arm,
        point: DVec3::new(2.0, 0.0, 0.0),
    };
    let from = 3.0 * pi;
    assert!(asm
        .drag_to(&mut motion, &[(tip, Cursor::At(DVec3::X))])
        .is_err());
    let mut motion = asm.begin_motion().unwrap();
    for k in 1..=12 {
        let a = from + f64::from(k) * std::f64::consts::FRAC_PI_2 / 12.0;
        let cursor = Cursor::At(DVec3::new(2.0 * a.cos(), 2.0 * a.sin(), 0.0));
        let frame = asm.drag_to(&mut motion, &[(tip, cursor)]).unwrap();
        assert!(frame.reached, "{k}: {frame:?}");
    }
    let to = from + std::f64::consts::FRAC_PI_2;
    assert!((x_axis(&asm, arm) - DVec3::new(to.cos(), to.sin(), 0.0)).length() < 1e-6);
    // A motion begun on another assembly is not this one's.
    let (other, _, _) = hinge();
    let mut theirs = other.begin_motion().unwrap();
    assert!(asm
        .drag_to(&mut theirs, &[(tip, Cursor::At(DVec3::X))])
        .is_err());
}

#[test]
fn what_does_not_fit_an_assembly_is_refused_and_changes_nothing() {
    let (mut asm, arm, turn) = hinge();
    let before = asm.to_json().unwrap();
    let refused = [
        asm.add_body([0.0; 3], [0.0; 4], 1.0).map(|_| ()),
        asm.add_body([f64::NAN, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], 1.0)
            .map(|_| ()),
        asm.add_body([0.0; 3], [0.0, 0.0, 0.0, 1.0], 0.0)
            .map(|_| ()),
        asm.place(arm, Some([0.0; 3]), Some([0.0; 4])),
        asm.place(9, Some([0.0; 3]), None),
        asm.ground(9).map(|_| ()),
        asm.add_constraint(ConstraintKind::Distance {
            body1: arm,
            point1: DVec3::ZERO,
            body2: 9,
            point2: DVec3::ZERO,
            distance: 1.0,
        })
        .map(|_| ()),
        asm.set_constraint_value(0, 1.0),
        asm.set_constraint_value(turn, f64::INFINITY),
        asm.set_body_name(arm, "base"),
        asm.edit(json!({ "edit": "add_body", "name": "base" }))
            .map(|_| ()),
        asm.query(json!({ "query": "nothing" })).map(|_| ()),
    ];
    for (k, r) in refused.iter().enumerate() {
        assert!(r.is_err(), "{k}: {r:?}");
    }
    assert_eq!(asm.to_json().unwrap(), before);
}

#[test]
fn a_2d_sketch_takes_the_edits_it_has_no_call_for() {
    let mut sk = gcs_host::Sketch::new();
    let made = sk
        .edit(
            json!({ "edit": "add_spline_through", "name": "s", "degree": 3,
                      "points": [[0, 0], [1, 2], [3, 1], [4, 3]] }),
        )
        .unwrap();
    assert_eq!(made["entity"], "s");
    let count = sk.entity_count();
    // A name that is taken: nothing is added.
    let again = json!({ "edit": "add_point", "name": "s", "x": 0, "y": 0 });
    assert!(sk.edit(again).is_err());
    assert_eq!(sk.entity_count(), count);
    let dof = sk.query(json!({ "query": "dof" })).unwrap();
    assert_eq!(dof, json!(sk.dof().unwrap()));
}

#[test]
fn every_model_and_its_motion_can_go_to_another_thread() {
    fn send<T: Send>() {}
    send::<gcs_host::Sketch>();
    send::<SpaceSketch>();
    send::<Assembly>();
    send::<gcs_host::Motion>();
    send::<gcs::space3d::SpaceDrag>();
}
