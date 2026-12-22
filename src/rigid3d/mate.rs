//! Mates: how a face of one body lies to a face of another.
//!
//! A mate ([`super::ConstraintKind::Mate`]) names two faces ([`Face`]) and a
//! relation between them ([`Relation`]). It says the same whichever of the two
//! is named first, but for two planes that run the same way and two cones one
//! in the other, where the gap is measured from the first.
//!
//! What each comes to is stated between a frame on either face, with the
//! equations of the joints ([`super::joint`]): directions that are to run the
//! same way do, from wherever a solve starts. Two cylinders that touch side by
//! side can run either way.

use crate::portable::Portable;
use std::f64::consts::FRAC_PI_2;

use glam::{DQuat, DVec3};

use super::constraint::ComponentId;
use super::joint::{Between, Frame, Moving, Placed};
use super::solver::ResidualJacobian;
use super::Point3;
use crate::limits::Range;

/// A face of a body, in the body's own coordinates.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Face {
    /// The plane through `origin` across `normal`, which points away from the
    /// material.
    Plane {
        /// A point of it.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        origin: Point3,
        /// Which way it faces.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        normal: DVec3,
    },
    /// The cylinder of `radius` about the line through `origin` along `axis`:
    /// a shaft or a bore, and with a radius of nothing the line itself.
    Cylinder {
        /// A point of its axis.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        origin: Point3,
        /// The direction of its axis.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        axis: DVec3,
        /// Its radius.
        radius: f64,
    },
    /// The sphere of `radius` about `center`, and with a radius of nothing the
    /// point.
    Sphere {
        /// Its centre.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        center: Point3,
        /// Its radius.
        radius: f64,
    },
    /// The cone about the line through `origin` along `axis`, `radius` across
    /// at `origin` and widening along `axis` at `angle` to it, more than
    /// nothing and less than a quarter turn: a taper, a countersink, a seat.
    /// With a radius of nothing `origin` is its apex.
    Cone {
        /// A point of its axis, where it is `radius` across.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        origin: Point3,
        /// The direction of its axis, the way it widens.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        axis: DVec3,
        /// Its radius at `origin`.
        radius: f64,
        /// The angle between its axis and its side, in radians.
        angle: f64,
    },
    /// The torus about the line through `center` along `axis`: the tube of
    /// `minor_radius` about the circle of `major_radius` round that line,
    /// across it — a ring, a tyre, the groove a ball runs in. With a tube of
    /// nothing it is the circle: a round edge.
    Torus {
        /// The centre of the circle its tube is round.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        center: Point3,
        /// The axis of that circle.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        axis: DVec3,
        /// The radius of that circle.
        major_radius: f64,
        /// The radius of its tube.
        minor_radius: f64,
    },
}

/// How two faces lie to each other.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Relation {
    /// They touch, or are `gap` apart all along: less than nothing where they
    /// go into each other.
    ///
    /// Two planes face each other, or run the same way if the mate is
    /// `flipped`. A cylinder lies along a plane, a cone lies on it by a side and
    /// a torus rests on it, and they or a sphere are in front of it, or behind
    /// it if `flipped`. Of a cylinder, a torus's tube or a sphere and a sphere,
    /// or two cylinders, each is outside of the other, cylinders side by side;
    /// or, `flipped`, the smaller is inside of the larger, a shaft against the
    /// wall of its bore, a ball in the groove it runs in. A sphere is outside of
    /// a cone, or inside it if `flipped`, a ball in its seat. Two cones that
    /// open as wide lie one on the other, on one axis the same way, the second
    /// outside of the first or, `flipped`, inside it: a taper in its socket.
    /// Cones and tori touch nothing else.
    ///
    /// (Where that puts a centre on an axis, on the circle in a tube or on
    /// another centre, say `Concentric`: how far from it is no direction to go
    /// in.)
    Touch {
        /// How far apart they are.
        gap: f64,
    },
    /// Two cylinders touch across each other, or are `gap` apart: the least
    /// distance between their axes is the sum of their radii and the gap, or,
    /// `flipped`, the larger's less the smaller's (one runs in the other's
    /// wall). A rod laid across another, two crossed rollers; with radii of
    /// nothing, two lines that cross at that distance. One equation, which
    /// says nothing of parallel axes (that is `Touch`).
    Across {
        /// How far apart they are.
        gap: f64,
    },
    /// Two of cylinders, cones and tori have one axis, the same way, or the
    /// opposite way if the mate is `flipped`; a sphere has its centre on the
    /// axis of a cylinder or a cone, on the circle in the middle of the tube of
    /// a torus, or in that of another sphere.
    Concentric,
    /// The normals of planes and the axes of cylinders, cones and tori are at
    /// `angle`, between nothing and a half turn; with the second taken the
    /// other way if the mate is `flipped`.
    Angle {
        /// The angle, in radians.
        angle: f64,
    },
    /// As `Touch`, with the gap anywhere from `min` to `max`: nothing holds it
    /// in between, and what would pass an end is held at it, as a limit is
    /// (see [`super::ConstraintKind::Limit`]). What else `Touch` says — two
    /// planes parallel, a cylinder along a plane — holds as it does there. An
    /// end may be infinite: a ball kept above a floor is a sphere on a plane
    /// with the gap from nothing up.
    TouchWithin {
        /// The least gap; minus infinity for none.
        #[cfg_attr(feature = "serde", serde(with = "crate::limits::open_end::min"))]
        #[cfg_attr(feature = "schema", schemars(with = "Option<f64>"))]
        min: f64,
        /// The greatest gap; infinity for none.
        #[cfg_attr(feature = "serde", serde(with = "crate::limits::open_end::max"))]
        #[cfg_attr(feature = "schema", schemars(with = "Option<f64>"))]
        max: f64,
    },
    /// As `Angle`, with the angle anywhere from `min` to `max`.
    AngleWithin {
        /// The least angle, in radians.
        #[cfg_attr(feature = "serde", serde(with = "crate::limits::open_end::min"))]
        #[cfg_attr(feature = "schema", schemars(with = "Option<f64>"))]
        min: f64,
        /// The greatest angle, in radians.
        #[cfg_attr(feature = "serde", serde(with = "crate::limits::open_end::max"))]
        #[cfg_attr(feature = "schema", schemars(with = "Option<f64>"))]
        max: f64,
    },
}

impl Face {
    /// The face as it is on a body `by` times as large (see
    /// [`crate::rigid3d::ConstraintSystem::set_component_scale`]): its points
    /// `by` times as far from the body's origin, its radii `by` times as
    /// large; its directions and a cone's angle as they are.
    pub fn scaled(self, by: f64) -> Face {
        match self {
            Face::Plane { origin, normal } => Face::Plane {
                origin: origin * by,
                normal,
            },
            Face::Cylinder {
                origin,
                axis,
                radius,
            } => Face::Cylinder {
                origin: origin * by,
                axis,
                radius: radius * by,
            },
            Face::Sphere { center, radius } => Face::Sphere {
                center: center * by,
                radius: radius * by,
            },
            Face::Cone {
                origin,
                axis,
                radius,
                angle,
            } => Face::Cone {
                origin: origin * by,
                axis,
                radius: radius * by,
                angle,
            },
            Face::Torus {
                center,
                axis,
                major_radius,
                minor_radius,
            } => Face::Torus {
                center: center * by,
                axis,
                major_radius: major_radius * by,
                minor_radius: minor_radius * by,
            },
        }
    }

    /// Where it is, which way it points if it does, and its sizes: its radius
    /// and, for a cone its angle, for a torus the radius of its tube.
    fn parts(&self) -> (Point3, Option<DVec3>, [f64; 2]) {
        match *self {
            Face::Plane { origin, normal } => (origin, Some(normal), [0.0; 2]),
            Face::Cylinder {
                origin,
                axis,
                radius,
            } => (origin, Some(axis), [radius, 0.0]),
            Face::Sphere { center, radius } => (center, None, [radius, 0.0]),
            Face::Cone {
                origin,
                axis,
                radius,
                angle,
            } => (origin, Some(axis), [radius, angle]),
            Face::Torus {
                center,
                axis,
                major_radius,
                minor_radius,
            } => (center, Some(axis), [major_radius, minor_radius]),
        }
    }

    pub(crate) fn is_finite(&self) -> bool {
        let (at, along, sizes) = self.parts();
        at.is_finite()
            && along.is_none_or(|along| along.is_finite())
            && sizes.iter().all(|s| s.is_finite())
    }

    /// Whether its sizes are those of a face: no radius less than nothing, a
    /// cone's angle between nothing and a quarter turn, a torus round a circle.
    fn is_shaped(&self) -> bool {
        let [radius, other] = self.parts().2;
        match self {
            Face::Cone { .. } => radius >= 0.0 && other > 0.0 && other < FRAC_PI_2,
            Face::Torus { .. } => radius > 0.0 && other >= 0.0,
            _ => radius >= 0.0,
        }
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

    /// Planes, cylinders, cones, tori, spheres.
    fn order(&self) -> usize {
        match self {
            Face::Plane { .. } => 0,
            Face::Cylinder { .. } => 1,
            Face::Cone { .. } => 2,
            Face::Torus { .. } => 3,
            Face::Sphere { .. } => 4,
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
    /// Z of the second at the cone's angle from across that of the first, and
    /// the gap along that.
    ConeOnPlane,
    /// The gap along Z of the first from the nearest of the circle.
    TorusOnPlane,
    /// The gap along Z of the first.
    SphereOnPlane,
    /// Z parallel, and the gap across it.
    CylinderOnCylinder,
    /// The gap between the two Z lines.
    CylinderAcrossCylinder,
    /// The gap across Z of the first.
    SphereOnCylinder,
    /// Z the same way, nothing across it, and the gap along it as the cones
    /// come to be apart.
    ConeInCone,
    /// The gap from the cone.
    SphereOnCone,
    /// The gap from the circle.
    SphereOnTorus,
    /// The gap.
    SphereOnSphere,
    /// Z the same way, and nothing across it.
    OneAxis,
    /// Nothing across Z of the first.
    CentreOnAxis,
    /// On the circle about Z of the first.
    CentreOnCircle,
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
    /// The sizes of the first face and of the second (see [`Face::parts`]).
    sizes: [[f64; 2]; 2],
    value: f64,
    /// Where the gap or the angle may be, for a mate that has a range in place
    /// of a value.
    range: Option<Range>,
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
        let (relation, range) = match relation {
            Relation::TouchWithin { min, max } => {
                (Relation::Touch { gap: 0.0 }, Some(Range::new(min, max)?))
            }
            Relation::AngleWithin { min, max } => {
                (Relation::Angle { angle: 0.0 }, Some(Range::new(min, max)?))
            }
            relation => (relation, None),
        };
        if !faces.iter().all(Face::is_shaped) {
            return None;
        }
        let [first, second] = faces.map(|face| face.parts());
        let ([a, s], [b, t]) = (first.2, second.2);
        let kinds = faces.map(|face| face.order());
        // Two cones lie one on the other only if they open as wide.
        let alike = kinds == [2, 2] && (s - t).abs() <= 1.0e-9;
        let (rule, value) = match (relation, kinds) {
            (Relation::Touch { gap }, [0, 0]) => (PlaneOnPlane, gap),
            (Relation::Touch { gap }, [0, 1]) => (CylinderOnPlane, gap),
            (Relation::Touch { gap }, [0, 2]) => (ConeOnPlane, gap),
            (Relation::Touch { gap }, [0, 3]) => (TorusOnPlane, gap),
            (Relation::Touch { gap }, [0, 4]) => (SphereOnPlane, gap),
            (Relation::Touch { gap }, [1, 1]) => (CylinderOnCylinder, gap),
            (Relation::Across { gap }, [1, 1]) => (CylinderAcrossCylinder, gap),
            (Relation::Touch { gap }, [1, 4]) => (SphereOnCylinder, gap),
            (Relation::Touch { gap }, [2, 2]) if alike => (ConeInCone, gap),
            (Relation::Touch { gap }, [2, 4]) => (SphereOnCone, gap),
            (Relation::Touch { gap }, [3, 4]) => (SphereOnTorus, gap),
            (Relation::Touch { gap }, [4, 4]) => (SphereOnSphere, gap),
            (Relation::Concentric, [1..=3, 1..=3]) => (OneAxis, 0.0),
            (Relation::Concentric, [1 | 2, 4]) => (CentreOnAxis, 0.0),
            (Relation::Concentric, [3, 4]) => (CentreOnCircle, 0.0),
            (Relation::Concentric, [4, 4]) => (OneCentre, 0.0),
            (Relation::Angle { angle }, [0..=3, 0..=3]) => (Angle, angle),
            _ => return None,
        };
        // The gap is what is beyond the radii, outwards or, from inside, what
        // is left to the wall; the radius of a cone counts square to its side.
        let way = if flipped { -1.0 } else { 1.0 };
        let beyond = match rule {
            PlaneOnPlane | Angle => 0.0,
            CylinderOnPlane | SphereOnPlane => b,
            ConeOnPlane => b * t.cosine(),
            TorusOnPlane => t,
            ConeInCone => way * (a - b) * s.cosine(),
            SphereOnCone if flipped => b - a * s.cosine(),
            SphereOnCone => a * s.cosine() + b,
            SphereOnTorus if flipped => -(s - b).abs(),
            SphereOnTorus => s + b,
            _ if flipped => -(a - b).abs(),
            _ => a + b,
        };
        let way = if matches!(rule, PlaneOnPlane | Angle) {
            1.0
        } else {
            way
        };
        // Two planes that touch face each other.
        let turned = match rule {
            PlaneOnPlane => !flipped,
            OneAxis | Angle => flipped,
            _ => false,
        };
        let frame = |(at, along, _): (Point3, Option<DVec3>, [f64; 2]), turned: bool| match along {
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
            sizes: [first.2, second.2],
            value,
            range,
        })
    }

    /// Its equations; a range is none (see [`Self::rows`]).
    pub(crate) fn equation_count(&self) -> usize {
        let all = match self.rule {
            Rule::ConeInCone => 5,
            Rule::OneAxis => 4,
            Rule::PlaneOnPlane | Rule::CylinderOnCylinder | Rule::OneCentre => 3,
            Rule::CylinderOnPlane
            | Rule::ConeOnPlane
            | Rule::CentreOnAxis
            | Rule::CentreOnCircle => 2,
            Rule::TorusOnPlane
            | Rule::SphereOnPlane
            | Rule::SphereOnCylinder
            | Rule::SphereOnCone
            | Rule::SphereOnTorus
            | Rule::SphereOnSphere
            | Rule::CylinderAcrossCylinder
            | Rule::Angle => 1,
        };
        all - usize::from(self.range.is_some())
    }

    /// Whether its gap or its angle has a range in place of a value.
    pub(crate) fn is_ranged(&self) -> bool {
        self.range.is_some()
    }

    /// The rows it has: its equations, and with the limits in, the row of its
    /// range — nothing inside it, and past an end what holds it there.
    pub(crate) fn rows(&self, limited: bool) -> usize {
        self.equation_count() + usize::from(limited && self.is_ranged())
    }

    /// The end of its range that its gap or its angle is past at these poses;
    /// `None` inside, or with no range.
    pub(crate) fn passed(&self, positions: &[DVec3], rots: &[DQuat]) -> Option<f64> {
        self.range?.passed(self.measure(positions, rots)?, false)
    }

    /// How far its gap or its angle is past an end of its range: nothing
    /// inside.
    pub(crate) fn passed_by(&self, positions: &[DVec3], rots: &[DQuat]) -> f64 {
        let end = self.passed(positions, rots);
        end.map_or(0.0, |end| {
            self.measure(positions, rots).unwrap_or(end) - end
        })
    }

    /// The gap or the angle, for a relation that has one.
    fn measured(&self, placed: &Placed) -> Option<Moving> {
        let offset = |i| placed.offset(i);
        let across = || Moving::size(offset(0), offset(1));
        let [[radius, angle], [major, _]] = self.sizes;
        let far = match self.rule {
            Rule::PlaneOnPlane
            | Rule::CylinderOnPlane
            | Rule::ConeOnPlane
            | Rule::SphereOnPlane => offset(2),
            // The nearest of the circle is below its centre by its radius times
            // how much of the normal lies across its axis.
            Rule::TorusOnPlane => {
                let tilt = Moving::size(placed.dot(2, 0), placed.dot(2, 1));
                sum((1.0, offset(2)), (-self.way * major, tilt))
            }
            Rule::CylinderOnCylinder | Rule::SphereOnCylinder => across(),
            // Along the line square to both axes: the offset across the first
            // along Z of the second turned a quarter about Z of the first, over
            // how much of the second lies across the first.
            Rule::CylinderAcrossCylinder => {
                let (x, y) = (placed.dot(0, 2), placed.dot(1, 2));
                let (a, b) = (product(offset(1), x), product(offset(0), y));
                let lever = Moving::of(a.value - b.value, (1.0, a), (-1.0, b));
                let apart = quotient(lever, Moving::size(x, y));
                let side = if apart.value < 0.0 { -1.0 } else { 1.0 };
                times(apart, side)
            }
            Rule::ConeInCone => times(offset(2), -angle.sine()),
            // Square to the side of the cone through its origin.
            Rule::SphereOnCone => sum((angle.cosine(), across()), (-angle.sine(), offset(2))),
            Rule::SphereOnTorus => Moving::size(less(across(), radius), offset(2)),
            Rule::SphereOnSphere => Moving::size(across(), offset(2)),
            Rule::Angle => return Some(placed.angle_between()),
            Rule::OneAxis | Rule::CentreOnAxis | Rule::CentreOnCircle | Rule::OneCentre => {
                return None
            }
        };
        let gap = self.way * far.value - self.beyond;
        Some(Moving::of(gap, (self.way, far), (0.0, far)))
    }

    /// How far a gap is from a fold, for one that has one: a ball's centre
    /// from the axis of a cone, how far a torus is tilted from lying flat on a
    /// plane. At the fold the nearest of the face jumps across, and the gap
    /// has a crease along it.
    fn fold(&self, placed: &Placed) -> Option<Moving> {
        match self.rule {
            Rule::SphereOnCone => Some(Moving::size(placed.offset(0), placed.offset(1))),
            Rule::TorusOnPlane => Some(Moving::size(placed.dot(2, 0), placed.dot(2, 1))),
            _ => None,
        }
    }

    /// The row of a gap that is `off` from what it is to be, as a step of the
    /// bodies that are `free` sees it.
    ///
    /// The least step that closes it, of one row, is along what it changes
    /// by. Past the fold the gap grows again: a step that would go there falls
    /// short however short it is taken, and one that goes to it leaves the
    /// next where any way is up. Where the least step would take more than
    /// half the way to the fold, the least step that closes the gap and takes
    /// half the way is taken instead: the row is the same, and changes by that
    /// step, scaled so that the least step of the row is it. Short of that,
    /// and at the solution, it is the row.
    fn unfolded(&self, placed: &Placed, free: [bool; 2], off: Moving) -> Moving {
        let Some(from) = self.fold(placed) else {
            return off;
        };
        let (f, half) = (off.value, from.value / 2.0);
        let inner = |a: &Moving, b: &Moving| a.inner(b, free);
        let (gg, gn, nn) = (inner(&off, &off), inner(&off, &from), inner(&from, &from));
        let det = gg * nn - gn * gn;
        // Whether the least step takes more than half the distance from the
        // fold off it, and another can close the gap.
        if f * gn > half * gg && det > 1.0e-12 * gg * nn {
            // The step a·g + b·n with g·step = −f and n·step = −half, g and n
            // what the gap and the distance change by.
            let (a, b) = ((gn * half - nn * f) / det, (gn * f - gg * half) / det);
            let length = a * a * gg + 2.0 * a * b * gn + b * b * nn;
            let scale = -f / length;
            return Moving::of(f, (scale * a, off), (scale * b, from));
        }
        off
    }

    /// What its gap or its angle is at these poses.
    pub(crate) fn measure(&self, positions: &[DVec3], rots: &[DQuat]) -> Option<f64> {
        let placed = self.between.placed(positions, rots);
        self.measured(&placed).map(|is| is.value)
    }

    /// Its rows (see [`Self::rows`]).
    pub(crate) fn hold(
        &self,
        positions: &[DVec3],
        rots: &[DQuat],
        limited: bool,
        free: impl Fn(ComponentId) -> bool,
        out: &mut ResidualJacobian,
    ) {
        let free = self.between.bodies.map(free);
        out.clear(self.rows(limited), positions.len());
        let placed = self.between.placed(positions, rots);
        let mut rows = Vec::with_capacity(4);
        if let Some(mut is) = self.measured(&placed) {
            match self.range {
                None => {
                    is.value -= self.value;
                    rows.push(Some(self.unfolded(&placed, free, is)));
                }
                Some(range) if limited => match range.passed(is.value, false) {
                    Some(end) => {
                        is.value -= end;
                        rows.push(Some(self.unfolded(&placed, free, is)));
                    }
                    None => rows.push(None),
                },
                Some(_) => {}
            }
        }
        let [[radius, _], [_, angle]] = self.sizes;
        let axis = || [placed.offset(0), placed.offset(1)];
        match self.rule {
            Rule::PlaneOnPlane => rows.extend(placed.aligned().map(Some)),
            Rule::CylinderOnPlane => rows.push(Some(placed.dot(2, 2))),
            // The side that lies along the plane runs across its normal.
            Rule::ConeOnPlane => rows.push(Some(less(placed.dot(2, 2), self.way * angle.sine()))),
            Rule::CylinderOnCylinder => rows.extend([placed.dot(0, 2), placed.dot(1, 2)].map(Some)),
            Rule::OneAxis | Rule::ConeInCone => {
                rows.extend(axis().map(Some));
                rows.extend(placed.aligned().map(Some));
            }
            Rule::CentreOnAxis => rows.extend(axis().map(Some)),
            Rule::CentreOnCircle => {
                let [x, y] = axis();
                rows.extend([less(Moving::size(x, y), radius), placed.offset(2)].map(Some));
            }
            Rule::OneCentre => rows.extend([0, 1, 2].map(|i| Some(placed.offset(i)))),
            Rule::TorusOnPlane
            | Rule::SphereOnPlane
            | Rule::SphereOnCylinder
            | Rule::SphereOnCone
            | Rule::SphereOnTorus
            | Rule::SphereOnSphere
            | Rule::CylinderAcrossCylinder
            | Rule::Angle => {}
        }
        for (row, moving) in rows.into_iter().enumerate() {
            if let Some(moving) = moving {
                self.between.push(row, moving, out);
            }
        }
    }
}

/// So much of one and so much of another.
fn sum((p, a): (f64, Moving), (q, b): (f64, Moving)) -> Moving {
    Moving::of(p * a.value + q * b.value, (p, a), (q, b))
}

fn times(a: Moving, k: f64) -> Moving {
    sum((k, a), (0.0, a))
}

fn product(a: Moving, b: Moving) -> Moving {
    Moving::of(a.value * b.value, (b.value, a), (a.value, b))
}

/// `a` over `b`, which is not nothing.
fn quotient(a: Moving, b: Moving) -> Moving {
    let over = if b.value != 0.0 { 1.0 / b.value } else { 0.0 };
    Moving::of(a.value * over, (over, a), (-a.value * over * over, b))
}

fn less(a: Moving, by: f64) -> Moving {
    Moving::of(a.value - by, (1.0, a), (0.0, a))
}

#[cfg(test)]
mod tests {
    use super::super::joint::tests::check;
    use super::super::ConstraintKind;
    use super::*;
    use crate::numerics::uniform;

    fn faces(seed: u64) -> [Face; 5] {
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
            Face::Cone {
                origin: vec(),
                axis: vec(),
                radius: 0.3,
                angle: 0.4,
            },
            Face::Torus {
                center: vec(),
                axis: vec(),
                major_radius: 0.9,
                minor_radius: 0.2,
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
            Relation::Across { gap: 0.3 },
        ];
        // Planes, cylinders, cones, tori and spheres, by one another.
        let counts = [
            [
                [3, 2, 2, 1, 1],
                [2, 3, 0, 0, 1],
                [2, 0, 5, 0, 1],
                [1, 0, 0, 0, 1],
                [1, 1, 1, 1, 1],
            ],
            [
                [0, 0, 0, 0, 0],
                [0, 4, 4, 4, 2],
                [0, 4, 4, 4, 2],
                [0, 4, 4, 4, 2],
                [0, 2, 2, 2, 3],
            ],
            [
                [1, 1, 1, 1, 0],
                [1, 1, 1, 1, 0],
                [1, 1, 1, 1, 0],
                [1, 1, 1, 1, 0],
                [0, 0, 0, 0, 0],
            ],
            [
                [0, 0, 0, 0, 0],
                [0, 1, 0, 0, 0],
                [0, 0, 0, 0, 0],
                [0, 0, 0, 0, 0],
                [0, 0, 0, 0, 0],
            ],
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
                                mated.hold(p, q, false, |_| false, out);
                            };
                            check(&what, rows, &positions, &rots);
                            let Some(value) = kind.value() else {
                                continue;
                            };
                            let at = |value: f64| {
                                let mut kind = kind;
                                assert!(kind.set_value(value));
                                let mut out = ResidualJacobian::default();
                                kind.mated().unwrap().hold(
                                    &positions,
                                    &rots,
                                    false,
                                    |_| false,
                                    &mut out,
                                );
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
