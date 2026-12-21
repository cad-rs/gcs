//! Cams and paths: a point of one body against a curve drawn in a plane of
//! another ([`ConstraintKind::Cam`], [`ConstraintKind::Path`]).
//!
//! The curve is one of [`crate::curves`]: a line, a circle, an arc, an
//! ellipse, a spline, an offset of one, taken out of a 2D sketch
//! ([`crate::Sketch::curve`]) and kept by the system
//! ([`ConstraintSystem::add_profile`]); a constraint draws it in the XY plane
//! of a frame of a body. Where the point is against it is read off the point
//! of the curve nearest to the point's place in that plane (its foot): how
//! far across the curve the point is, along the curve's normal there, and
//! how far out of the plane. Both are smooth where the foot is one point:
//! moving the point along the curve moves the foot with it and changes
//! neither, so a step sees the curve's normal and nothing of how it bends,
//! and no unknown is added for where on the curve the point is.
//!
//! A cam's equation is the distance across less the roller's radius, on
//! whichever side the roller is; of a knife edge (a radius of nothing) the
//! signed distance itself. A path's are the distance out of the plane and
//! the distance across.

use glam::{DQuat, DVec2, DVec3};

use super::constraint::{ConstraintKind, ConstraintSystem};
use super::joint::Frame;
use super::solver::{add_to, turns, ResidualJacobian};
use super::Point3;
use crate::curves::Curve;

/// A point against a curve in the plane of a frame of a body, at given poses.
struct Against {
    /// The origin of the body the curve is on, and how it is turned.
    body: (DVec3, DQuat),
    /// The plane's origin and its normal, in the world.
    origin: DVec3,
    normal: DVec3,
    /// The point, in the world.
    point: DVec3,
    /// The foot of the point on the curve, in the world, and the curve's
    /// normal there, in the plane, to the curve's left.
    foot: DVec3,
    across: DVec3,
}

impl Against {
    /// Of `curve` read `scale` times as large as it is drawn.
    fn of(
        frame: &Frame,
        (curve, scale): (&Curve, f64),
        body: (DVec3, DQuat),
        point: Point3,
        other: (DVec3, DQuat),
    ) -> Self {
        let turned = body.1 * frame.rotation.normalize();
        let origin = body.0 + body.1 * frame.origin;
        let (x, y) = (turned * DVec3::X, turned * DVec3::Y);
        let point = other.0 + other.1 * point;
        let rel = point - origin;
        let at = DVec2::new(rel.dot(x), rel.dot(y)) / scale;
        let mut jet = curve.at(curve.nearest(at));
        jet.point *= scale;
        let at = at * scale;
        let left = jet.d1.perp();
        let left = if left.length() > 0.0 {
            left.normalize()
        } else {
            (at - jet.point).normalize_or(DVec2::Y)
        };
        Against {
            body,
            origin,
            normal: turned * DVec3::Z,
            point,
            foot: origin + x * jet.point.x + y * jet.point.y,
            across: x * left.x + y * left.y,
        }
    }

    /// How far the point is across the curve, to its left.
    fn distance(&self) -> f64 {
        (self.point - self.foot).dot(self.across)
    }

    /// How far the point is out of the plane.
    fn out(&self) -> f64 {
        (self.point - self.origin).dot(self.normal)
    }

    /// Row `row` of `out`: `by` times what `along · (point − at)` changes by,
    /// `at` a point of body `bodies[0]` (the curve's) and `along` a direction
    /// it carries, the point one of body `bodies[1]`, turned by `turned` and
    /// `arm` from its origin.
    #[allow(clippy::too_many_arguments)]
    fn push(
        &self,
        row: usize,
        by: f64,
        (at, along): (DVec3, DVec3),
        bodies: [usize; 2],
        (turned, arm): (DQuat, DVec3),
        out: &mut ResidualJacobian,
    ) {
        let (origin, rot) = self.body;
        // The first body moves `at` and turns `along`.
        let moved = turns(rot, at - origin);
        let carried = turns(rot, along);
        let gap = self.point - at;
        let first: [f64; 3] =
            std::array::from_fn(|k| by * (carried[k].dot(gap) - along.dot(moved[k])));
        add_to(&mut out.j, row, bodies[0], -along * by, first);
        let second = turns(turned, arm).map(|v| by * along.dot(v));
        add_to(&mut out.j, row, bodies[1], along * by, second);
    }
}

/// The equations of a cam or a path, over its own two bodies (0 and 1, the
/// curve's first), at `positions` and `rots`.
pub(crate) fn hold(
    kind: &ConstraintKind,
    curve: (&Curve, f64),
    positions: &[DVec3],
    rots: &[DQuat],
    out: &mut ResidualJacobian,
) {
    out.clear(kind.dof_removed(), positions.len());
    let (b1, frame, b2, point) = match *kind {
        ConstraintKind::Cam {
            body1,
            frame,
            body2,
            point,
            ..
        }
        | ConstraintKind::Path {
            body1,
            frame,
            body2,
            point,
            ..
        } => (body1, frame, body2, point),
        _ => return,
    };
    let against = Against::of(
        &frame,
        curve,
        (positions[b1], rots[b1]),
        point,
        (positions[b2], rots[b2]),
    );
    let second = (rots[b2], rots[b2] * point);
    let across = (against.foot, against.across);
    let bodies = [b1, b2];
    match *kind {
        ConstraintKind::Cam { radius, .. } => {
            let d = against.distance();
            if radius > 0.0 {
                let side = if d < 0.0 { -1.0 } else { 1.0 };
                out.r[0] = side * d - radius;
                against.push(0, side, across, bodies, second, out);
            } else {
                out.r[0] = d;
                against.push(0, 1.0, across, bodies, second, out);
            }
        }
        _ => {
            out.r[0] = against.out();
            let plane = (against.origin, against.normal);
            against.push(0, 1.0, plane, bodies, second, out);
            out.r[1] = against.distance();
            against.push(1, 1.0, across, bodies, second, out);
        }
    }
}

/// What a cam's radius would have to be for it to hold at these poses: how
/// far its point is across its curve.
pub(crate) fn measure(
    kind: &ConstraintKind,
    curve: &Curve,
    scale: f64,
    positions: &[DVec3],
    rots: &[DQuat],
) -> f64 {
    let ConstraintKind::Cam {
        body1,
        frame,
        body2,
        point,
        ..
    } = *kind
    else {
        return f64::NAN;
    };
    let against = Against::of(
        &frame,
        (curve, scale),
        (positions[body1], rots[body1]),
        point,
        (positions[body2], rots[body2]),
    );
    against.distance().abs()
}

impl ConstraintSystem {
    /// Keeps `curve` for cams and paths to run on (see the
    /// [module docs](crate::rigid3d::profile)): a curve of a 2D sketch,
    /// [`crate::Sketch::curve`]; a constraint draws it in a plane of a body.
    /// Returns its number, which stays its own.
    pub fn add_profile(&mut self, curve: Curve) -> usize {
        self.profiles.push(curve);
        self.profiles.len() - 1
    }

    /// The curves cams and paths run on, by number.
    pub fn profiles(&self) -> &[Curve] {
        &self.profiles
    }
}

#[cfg(test)]
mod tests {
    use super::super::joint::tests::check;
    use super::*;
    use crate::numerics::uniform;

    /// Curves of every kind a cam runs on.
    fn curves() -> Vec<Curve> {
        let mut sk = crate::Sketch::new();
        let ids = [
            sk.add_circle(0.4, -0.2, 1.3),
            sk.add_ellipse((0.1, 0.2), (1.5, 0.4), 0.8),
            sk.add_arc(0.0, 0.0, 1.1, -0.5, 2.0),
            sk.add_line(-1.0, -0.5, 1.5, 0.7),
            sk.add_spline(3, &[(-1.0, 0.0), (-0.3, 1.2), (0.6, -0.4), (1.4, 0.9)]),
        ];
        ids.into_iter().map(|id| sk.curve(id).unwrap()).collect()
    }

    /// The derivatives of a cam, of a roller and of a knife edge, and of a
    /// path, are those of their equations, on every kind of curve, at poses
    /// anyhow; the cam's equation goes down as its radius goes up, and what it
    /// measures is the radius it would hold at.
    #[test]
    fn the_derivatives_of_cams_and_paths_are_those_of_their_equations() {
        for seed in 0..6 {
            let mut next = uniform(300 + seed);
            let mut vec = |by: f64| DVec3::from_array(std::array::from_fn(|_| by * (next() - 0.5)));
            let frame = Frame::new(vec(1.0), DQuat::from_scaled_axis(vec(3.0)));
            let point = vec(1.0);
            let positions = [vec(2.0), vec(2.0)];
            let rots = [vec(3.0), vec(3.0)].map(DQuat::from_scaled_axis);
            for (c, curve) in curves().into_iter().enumerate() {
                for (b1, b2) in [(0, 1), (1, 0)] {
                    let kinds = [
                        ConstraintKind::Cam {
                            body1: b1,
                            frame,
                            profile: 0,
                            body2: b2,
                            point,
                            radius: 0.3,
                        },
                        ConstraintKind::Cam {
                            body1: b1,
                            frame,
                            profile: 0,
                            body2: b2,
                            point,
                            radius: 0.0,
                        },
                        ConstraintKind::Path {
                            body1: b1,
                            frame,
                            profile: 0,
                            body2: b2,
                            point,
                        },
                    ];
                    // As drawn, and on a body 2.5 times as large.
                    for scale in [1.0, 2.5] {
                        for kind in kinds {
                            let what = format!("{seed}, curve {c}, ×{scale}, {kind:?}");
                            let rows = |p: &[DVec3], q: &[DQuat], out: &mut ResidualJacobian| {
                                hold(&kind, (&curve, scale), p, q, out);
                            };
                            check(&what, rows, &positions, &rots);
                        }
                        let cam = kinds[0];
                        let mut out = ResidualJacobian::default();
                        hold(&cam, (&curve, scale), &positions, &rots, &mut out);
                        let is = measure(&cam, &curve, scale, &positions, &rots);
                        assert!((is - 0.3 - out.r[0]).abs() < 1e-12, "{seed}, curve {c}");
                    }
                }
            }
        }
    }
}
