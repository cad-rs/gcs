//! Mates: how a face of one body lies to a face of another.
//!
//! A mate ([`super::ConstraintKind::Mate`]) names two faces ([`Face`]) and a
//! relation between them ([`Relation`]). It says the same whichever of the two
//! is named first, but for two planes that run the same way, where the gap is
//! measured from the first.
//!
//! What each comes to is stated between a frame on either face, with the
//! equations of the joints ([`super::joint`]): directions that are to run the
//! same way do, from wherever a solve starts. Two cylinders that touch side by
//! side can run either way.

use glam::{DQuat, DVec3};

use super::constraint::ComponentId;
use super::joint::{Between, Frame, Moving, Placed};
use super::solver::ResidualJacobian;
use super::Point3;

/// A face of a body, in the body's own coordinates.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Face {
    /// The plane through `origin` across `normal`, which points away from the
    /// material.
    Plane { origin: Point3, normal: DVec3 },
    /// The cylinder of `radius` about the line through `origin` along `axis`:
    /// a shaft or a bore, and with a radius of nothing the line itself.
    Cylinder {
        origin: Point3,
        axis: DVec3,
        radius: f64,
    },
    /// The sphere of `radius` about `center`, and with a radius of nothing the
    /// point.
    Sphere { center: Point3, radius: f64 },
}

/// How two faces lie to each other.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Relation {
    /// They touch, or are `gap` apart all along: less than nothing where they
    /// go into each other.
    ///
    /// Two planes face each other, or run the same way if the mate is
    /// `flipped`. A cylinder lies along a plane, and a cylinder or a sphere is
    /// in front of it, or behind it if `flipped`. Of two that are round each is
    /// outside of the other, cylinders side by side; or, `flipped`, the smaller
    /// is inside of the larger, a shaft against the wall of its bore.
    ///
    /// (Where that puts a centre on an axis or on another centre, say
    /// `Concentric`: how far from it is no direction to go in.)
    Touch { gap: f64 },
    /// Two cylinders have one axis, the same way, or the opposite way if the
    /// mate is `flipped`; a sphere has its centre on the axis of a cylinder, or
    /// in that of another sphere.
    Concentric,
    /// The normals of planes and the axes of cylinders are at `angle`, between
    /// nothing and a half turn; with the second taken the other way if the mate
    /// is `flipped`.
    Angle { angle: f64 },
}

impl Face {
    /// Where it is, which way it points if it does, and its radius.
    fn parts(&self) -> (Point3, Option<DVec3>, f64) {
        match *self {
            Face::Plane { origin, normal } => (origin, Some(normal), 0.0),
            Face::Cylinder {
                origin,
                axis,
                radius,
            } => (origin, Some(axis), radius),
            Face::Sphere { center, radius } => (center, None, radius),
        }
    }

    pub(crate) fn is_finite(&self) -> bool {
        let (at, along, radius) = self.parts();
        at.is_finite() && along.is_none_or(|along| along.is_finite()) && radius.is_finite()
    }

    /// Where it is.
    pub(crate) fn at(&self) -> Point3 {
        self.parts().0
    }

    /// The direction it has, if any.
    pub(crate) fn direction(&self) -> Option<DVec3> {
        self.parts().1
    }

    /// The face midway between two faces of one body: of two parallel planes,
    /// the plane halfway across, running the way the first does; of two
    /// cylinders with parallel axes, the line halfway between the axes (a
    /// cylinder of no radius); of two spheres, the point halfway between their
    /// centres (a sphere of no radius). `None` for two of different kinds, or
    /// not parallel.
    ///
    /// It is what a width mate is: a tab centred in a groove is the middle of
    /// the tab's two sides mated to the middle of the groove's two walls, the
    /// planes touching with no gap. A face of no radius is an edge or a vertex
    /// already: a cylinder of radius nothing is the line, a sphere the point.
    pub fn middle(a: Face, b: Face) -> Option<Face> {
        let parallel = |u: DVec3, v: DVec3| {
            let (u, v) = (u.normalize_or_zero(), v.normalize_or_zero());
            u != DVec3::ZERO && v != DVec3::ZERO && u.cross(v).length() <= 1e-9
        };
        match (a, b) {
            (
                Face::Plane { origin, normal },
                Face::Plane {
                    origin: o,
                    normal: m,
                },
            ) if parallel(normal, m) => {
                let n = normal.normalize();
                Some(Face::Plane {
                    origin: origin + n * (n.dot(o - origin) / 2.0),
                    normal,
                })
            }
            (
                Face::Cylinder { origin, axis, .. },
                Face::Cylinder {
                    origin: o, axis: w, ..
                },
            ) if parallel(axis, w) => {
                let along = axis.normalize();
                let across = (o - origin) - along * along.dot(o - origin);
                Some(Face::Cylinder {
                    origin: origin + across / 2.0,
                    axis,
                    radius: 0.0,
                })
            }
            (Face::Sphere { center, .. }, Face::Sphere { center: c, .. }) => Some(Face::Sphere {
                center: (center + c) / 2.0,
                radius: 0.0,
            }),
            _ => None,
        }
    }

    /// Planes before cylinders before spheres.
    fn order(&self) -> usize {
        match self {
            Face::Plane { .. } => 0,
            Face::Cylinder { .. } => 1,
            Face::Sphere { .. } => 2,
        }
    }
}

/// What a mate comes to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Rule {
    /// Z the same way, and the gap along it.
    PlaneOnPlane,
    /// Z of the second across that of the first, and the gap along that.
    CylinderOnPlane,
    /// The gap along Z of the first.
    SphereOnPlane,
    /// Z parallel, and the gap across it.
    CylinderOnCylinder,
    /// The gap across Z of the first.
    SphereOnCylinder,
    /// The gap.
    SphereOnSphere,
    /// Z the same way, and nothing across it.
    OneAxis,
    /// Nothing across Z of the first.
    CentreOnAxis,
    OneCentre,
    /// The angle between the two Z.
    Angle,
}

/// A mate as equations between two frames.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Mated {
    pub(crate) between: Between,
    rule: Rule,
    /// What the gap is measured beyond: the radii, as they count.
    beyond: f64,
    /// Which way it is measured.
    way: f64,
    value: f64,
}

impl Mated {
    /// `None` for two faces that the relation says nothing of.
    pub(crate) fn new(
        bodies: [ComponentId; 2],
        faces: [Face; 2],
        relation: Relation,
        flipped: bool,
    ) -> Option<Self> {
        let swapped = faces[0].order() > faces[1].order();
        let (bodies, faces) = if swapped {
            ([bodies[1], bodies[0]], [faces[1], faces[0]])
        } else {
            (bodies, faces)
        };
        use Rule::*;
        let kinds = faces.map(|face| face.order());
        let (rule, value) = match (relation, kinds) {
            (Relation::Touch { gap }, [0, 0]) => (PlaneOnPlane, gap),
            (Relation::Touch { gap }, [0, 1]) => (CylinderOnPlane, gap),
            (Relation::Touch { gap }, [0, _]) => (SphereOnPlane, gap),
            (Relation::Touch { gap }, [1, 1]) => (CylinderOnCylinder, gap),
            (Relation::Touch { gap }, [1, _]) => (SphereOnCylinder, gap),
            (Relation::Touch { gap }, _) => (SphereOnSphere, gap),
            (Relation::Concentric, [1, 1]) => (OneAxis, 0.0),
            (Relation::Concentric, [1, 2]) => (CentreOnAxis, 0.0),
            (Relation::Concentric, [2, 2]) => (OneCentre, 0.0),
            (Relation::Angle { angle }, [0 | 1, 0 | 1]) => (Angle, angle),
            _ => return None,
        };
        let [first, second] = faces.map(|face| face.parts());
        let (a, b) = (first.2, second.2);
        if !(a >= 0.0 && b >= 0.0) {
            return None;
        }
        // The gap is what is beyond the radii, outwards or, from inside, what
        // is left to the wall.
        let (way, beyond) = match (rule, flipped) {
            (PlaneOnPlane | Angle, _) => (1.0, 0.0),
            (CylinderOnPlane | SphereOnPlane, true) => (-1.0, b),
            (_, true) => (-1.0, -(a - b).abs()),
            (_, false) => (1.0, a + b),
        };
        // Two planes that touch face each other.
        let turned = match rule {
            PlaneOnPlane => !flipped,
            OneAxis | Angle => flipped,
            _ => false,
        };
        let frame = |(at, along, _): (Point3, Option<DVec3>, f64), turned: bool| match along {
            Some(along) => {
                let along = if turned { -along } else { along };
                Frame::from_axes(at, along, DVec3::ZERO)
            }
            None => Frame::new(at, DQuat::IDENTITY),
        };
        Some(Self {
            between: Between {
                bodies,
                frames: [frame(first, false), frame(second, turned)],
            },
            rule,
            beyond,
            way,
            value,
        })
    }

    pub(crate) fn equation_count(&self) -> usize {
        match self.rule {
            Rule::OneAxis => 4,
            Rule::PlaneOnPlane | Rule::CylinderOnCylinder | Rule::OneCentre => 3,
            Rule::CylinderOnPlane | Rule::CentreOnAxis => 2,
            Rule::SphereOnPlane | Rule::SphereOnCylinder | Rule::SphereOnSphere | Rule::Angle => 1,
        }
    }

    /// The gap or the angle, for a relation that has one.
    fn measured(&self, placed: &Placed) -> Option<Moving> {
        let offset = |i| placed.offset(i);
        let far = match self.rule {
            Rule::PlaneOnPlane | Rule::CylinderOnPlane | Rule::SphereOnPlane => offset(2),
            Rule::CylinderOnCylinder | Rule::SphereOnCylinder => Moving::size(offset(0), offset(1)),
            Rule::SphereOnSphere => Moving::size(Moving::size(offset(0), offset(1)), offset(2)),
            Rule::Angle => return Some(placed.angle_between()),
            Rule::OneAxis | Rule::CentreOnAxis | Rule::OneCentre => return None,
        };
        let gap = self.way * far.value - self.beyond;
        Some(Moving::of(gap, (self.way, far), (0.0, far)))
    }

    /// What its gap or its angle is at these poses.
    pub(crate) fn measure(&self, positions: &[DVec3], rots: &[DQuat]) -> Option<f64> {
        let placed = self.between.placed(positions, rots);
        self.measured(&placed).map(|is| is.value)
    }

    pub(crate) fn hold(&self, positions: &[DVec3], rots: &[DQuat], out: &mut ResidualJacobian) {
        out.clear(self.equation_count(), positions.len());
        let placed = self.between.placed(positions, rots);
        let mut rows = Vec::with_capacity(4);
        if let Some(mut is) = self.measured(&placed) {
            is.value -= self.value;
            rows.push(is);
        }
        match self.rule {
            Rule::PlaneOnPlane => rows.extend(placed.aligned()),
            Rule::CylinderOnPlane => rows.push(placed.dot(2, 2)),
            Rule::CylinderOnCylinder => rows.extend([placed.dot(0, 2), placed.dot(1, 2)]),
            Rule::OneAxis => {
                rows.extend([placed.offset(0), placed.offset(1)]);
                rows.extend(placed.aligned());
            }
            Rule::CentreOnAxis => rows.extend([placed.offset(0), placed.offset(1)]),
            Rule::OneCentre => rows.extend([0, 1, 2].map(|i| placed.offset(i))),
            Rule::SphereOnPlane | Rule::SphereOnCylinder | Rule::SphereOnSphere | Rule::Angle => {}
        }
        for (row, moving) in rows.into_iter().enumerate() {
            self.between.push(row, moving, out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::joint::tests::check;
    use super::super::ConstraintKind;
    use super::*;
    use crate::numerics::uniform;

    fn faces(seed: u64) -> [Face; 3] {
        let mut next = uniform(seed);
        let mut vec = || DVec3::from_array(std::array::from_fn(|_| 3.0 * next() - 1.5));
        [
            Face::Plane {
                origin: vec(),
                normal: vec(),
            },
            Face::Cylinder {
                origin: vec(),
                axis: vec(),
                radius: 0.4,
            },
            Face::Sphere {
                center: vec(),
                radius: 0.7,
            },
        ]
    }

    /// The derivatives of every mate there is are those of its equations, the
    /// equations go down by as much as its value goes up, and there are as many
    /// as freedoms they take.
    #[test]
    fn the_derivatives_of_a_mate_are_those_of_its_equations() {
        let relations = [
            Relation::Touch { gap: 0.3 },
            Relation::Concentric,
            Relation::Angle { angle: 0.8 },
        ];
        // Planes, cylinders and spheres, by one another.
        let counts = [
            [[3, 2, 1], [2, 3, 1], [1, 1, 1]],
            [[0, 0, 0], [0, 4, 2], [0, 2, 3]],
            [[1, 1, 0], [1, 1, 0], [0, 0, 0]],
        ];
        for seed in 0..5 {
            let mut next = uniform(100 + seed);
            let mut vec = || DVec3::from_array(std::array::from_fn(|_| 4.0 * next() - 2.0));
            let positions = [vec(), vec()];
            let rots = [vec(), vec()].map(DQuat::from_scaled_axis);
            for (relation, counts) in relations.into_iter().zip(counts) {
                for (i, face1) in faces(seed).into_iter().enumerate() {
                    for (k, face2) in faces(50 + seed).into_iter().enumerate() {
                        for flipped in [false, true] {
                            let kind = ConstraintKind::Mate {
                                body1: 0,
                                face1,
                                body2: 1,
                                face2,
                                relation,
                                flipped,
                            };
                            let what = format!("{kind:?}");
                            assert_eq!(kind.dof_removed(), counts[i][k], "{what}");
                            let Some(mated) = kind.mated() else {
                                assert_eq!(counts[i][k], 0, "{what}");
                                continue;
                            };
                            let rows = |p: &[DVec3], q: &[DQuat], out: &mut ResidualJacobian| {
                                mated.hold(p, q, out);
                            };
                            check(&what, rows, &positions, &rots);
                            let Some(value) = kind.value() else {
                                continue;
                            };
                            let at = |value: f64| {
                                let mut kind = kind;
                                assert!(kind.set_value(value));
                                let mut out = ResidualJacobian::default();
                                kind.mated().unwrap().hold(&positions, &rots, &mut out);
                                out.r
                            };
                            let (r, up) = (at(value), at(value + 0.1));
                            assert!((r[0] - up[0] - 0.1).abs() < 1e-14, "{what}");
                            assert_eq!(r[1..], up[1..], "{what}");
                            let is = kind.measure(&positions, &rots).unwrap();
                            assert!((is - value - r[0]).abs() < 1e-14, "{what}");
                        }
                    }
                }
            }
        }
    }
}
