//! Points put in place by construction (C-10, C-12): a block of two
//! equations in the two coordinates of one point, each of which puts it on
//! a line or a circle that the rest of the sketch holds, is solved by
//! intersecting the two, as with ruler and compass; of the points both put
//! it on, the block takes the nearest to where it stands. A sketch whose
//! blocks are all such ([`crate::Sketch::construction`]) is built point by
//! point, each from what is placed before it.

use glam::DVec2;

use crate::portable::Portable;

use crate::constraint::Constraint;
use crate::entity::{Entity, EntityKind, PointRef};

/// What an equation puts a point on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Locus {
    /// The line through `at` along `along`.
    Line { at: DVec2, along: DVec2 },
    /// The circle about `centre` of `radius` (nothing: the point itself).
    Circle { centre: DVec2, radius: f64 },
}

/// The two unknowns of a block, each the parameters it moves (aliased
/// parameters move together, as one).
#[derive(Clone, Copy)]
pub(crate) struct Free<'a>(pub(crate) [&'a [usize]; 2]);

impl Free<'_> {
    /// Which of the two unknowns parameter `k` is of.
    fn unknown_of(&self, k: usize) -> Option<usize> {
        (0..2).find(|&u| self.0[u].contains(&k))
    }

    fn moves(&self, k: usize) -> bool {
        self.unknown_of(k).is_some()
    }
}

/// The point among the references of `c` whose stored coordinates are of
/// the two unknowns, one each; `None` where none is.
fn free_point(c: &Constraint, free: Free, entities: &[Entity]) -> Option<PointRef> {
    let is_free = |p: &PointRef| {
        p.stored(entities).is_some_and(|(x, y)| {
            matches!((free.unknown_of(x), free.unknown_of(y)), (Some(a), Some(b)) if a != b)
        })
    };
    let mut found = None;
    for p in points_of(c) {
        if is_free(&p) {
            found = Some(p);
        }
    }
    found
}

/// The stored parameters of the point a constraint `c` names by the two
/// unknowns, the one of the first unknown first, and whether that is its x;
/// `None` where it names none.
pub(crate) fn free_parameters(
    c: &Constraint,
    free: Free,
    entities: &[Entity],
) -> Option<([usize; 2], bool)> {
    let p = free_point(c, free, entities)?;
    let (x, y) = p.stored(entities)?;
    Some(if free.unknown_of(x) == Some(0) {
        ([x, y], true)
    } else {
        ([y, x], false)
    })
}

/// The points a constraint of a kind with a locus names.
fn points_of(c: &Constraint) -> Vec<PointRef> {
    match *c {
        Constraint::Coincident(p1, p2)
        | Constraint::HorizontalPoints(p1, p2)
        | Constraint::VerticalPoints(p1, p2)
        | Constraint::PointDistance { p1, p2, .. }
        | Constraint::DistanceX { p1, p2, .. }
        | Constraint::DistanceY { p1, p2, .. } => vec![p1, p2],
        Constraint::Fixed { point, .. }
        | Constraint::PointOnLine { point, .. }
        | Constraint::PointLineDistance { point, .. }
        | Constraint::PointOnCircle { point, .. } => vec![point],
        Constraint::Midpoint { point, line } => {
            vec![point, PointRef::LineStart(line), PointRef::LineEnd(line)]
        }
        Constraint::SymmetricPoint { p1, p2, about } => vec![p1, p2, about],
        Constraint::Horizontal(line)
        | Constraint::Vertical(line)
        | Constraint::LineLength { line, .. }
        | Constraint::LineAngle { line, .. } => {
            vec![PointRef::LineStart(line), PointRef::LineEnd(line)]
        }
        Constraint::Parallel(l1, l2)
        | Constraint::Perpendicular(l1, l2)
        | Constraint::Angle { l1, l2, .. } => vec![
            PointRef::LineStart(l1),
            PointRef::LineEnd(l1),
            PointRef::LineStart(l2),
            PointRef::LineEnd(l2),
        ],
        _ => Vec::new(),
    }
}

/// The line `x = value`, or `y = value`.
fn upright(x: bool, value: f64) -> Locus {
    if x {
        Locus::Line {
            at: DVec2::new(value, 0.0),
            along: DVec2::Y,
        }
    } else {
        Locus::Line {
            at: DVec2::new(0.0, value),
            along: DVec2::X,
        }
    }
}

/// What equation `row` of `c` puts the point whose coordinates are the
/// parameters `free` on, where everything else it names is where `params`
/// has it; `None` for an equation of another kind, or one that names the
/// point otherwise than as one point (an end of a line it holds to itself).
pub(crate) fn locus(
    c: &Constraint,
    row: usize,
    free: Free,
    params: &[f64],
    entities: &[Entity],
) -> Option<Locus> {
    let p = free_point(c, free, entities)?;
    // A point the constraint names that is not the free one, where it is:
    // it must hold none of the free parameters.
    let held = |q: PointRef| -> Option<DVec2> {
        let (x, y) = q.stored(entities)?;
        if free.moves(x) || free.moves(y) {
            return None;
        }
        Some(DVec2::new(params[x], params[y]))
    };
    let other = |a: PointRef, b: PointRef| -> Option<DVec2> {
        if a == p {
            held(b)
        } else if b == p {
            held(a)
        } else {
            None
        }
    };
    let xy = row == 0;
    Some(match *c {
        Constraint::Coincident(a, b) => {
            let q = other(a, b)?;
            upright(xy, if xy { q.x } else { q.y })
        }
        Constraint::Fixed { x, y, .. } => upright(xy, if xy { x } else { y }),
        Constraint::PointDistance { p1, p2, distance } => Locus::Circle {
            centre: other(p1, p2)?,
            radius: distance.abs(),
        },
        Constraint::DistanceX { p1, p2, distance } => {
            let q = other(p1, p2)?;
            upright(
                true,
                if p1 == p {
                    q.x + distance
                } else {
                    q.x - distance
                },
            )
        }
        Constraint::DistanceY { p1, p2, distance } => {
            let q = other(p1, p2)?;
            upright(
                false,
                if p1 == p {
                    q.y + distance
                } else {
                    q.y - distance
                },
            )
        }
        Constraint::HorizontalPoints(a, b) => upright(false, other(a, b)?.y),
        Constraint::VerticalPoints(a, b) => upright(true, other(a, b)?.x),
        Constraint::Horizontal(line) => upright(
            false,
            other(PointRef::LineStart(line), PointRef::LineEnd(line))?.y,
        ),
        Constraint::Vertical(line) => upright(
            true,
            other(PointRef::LineStart(line), PointRef::LineEnd(line))?.x,
        ),
        Constraint::PointOnLine { line, .. } | Constraint::PointLineDistance { line, .. } => {
            if entities.get(line)?.kind != EntityKind::Line {
                return None;
            }
            let a = held(PointRef::LineStart(line))?;
            let d = held(PointRef::LineEnd(line))? - a;
            if d.length_squared() == 0.0 {
                return None;
            }
            // To the left of the line, as far as the distance.
            let off = match *c {
                Constraint::PointLineDistance { distance, .. } => d.perp() / d.length() * distance,
                _ => DVec2::ZERO,
            };
            Locus::Line {
                at: a + off,
                along: d,
            }
        }
        Constraint::PointOnCircle { circle, .. } => {
            let e = entities.get(circle)?;
            if !matches!(e.kind, EntityKind::Circle | EntityKind::Arc) {
                return None;
            }
            let centre = held(PointRef::Center(circle))?;
            let radius = params[e.param(2)];
            if free.moves(e.param(2)) {
                return None;
            }
            Locus::Circle {
                centre,
                radius: radius.abs(),
            }
        }
        Constraint::Midpoint { point, line } => {
            if entities.get(line)?.kind != EntityKind::Line {
                return None;
            }
            let (start, end) = (PointRef::LineStart(line), PointRef::LineEnd(line));
            let at = if point == p {
                (held(start)? + held(end)?) * 0.5
            } else if start == p {
                held(point)? * 2.0 - held(end)?
            } else {
                held(point)? * 2.0 - held(start)?
            };
            upright(xy, if xy { at.x } else { at.y })
        }
        Constraint::LineLength { line, length } => {
            let (start, end) = (PointRef::LineStart(line), PointRef::LineEnd(line));
            Locus::Circle {
                centre: other(start, end)?,
                radius: length.abs(),
            }
        }
        // A line at an angle, or along or across another that is held: the
        // free end on the line through the other end that way (an angle is
        // met either way along it).
        Constraint::LineAngle { line, angle_rad } => {
            let (start, end) = (PointRef::LineStart(line), PointRef::LineEnd(line));
            Locus::Line {
                at: other(start, end)?,
                along: DVec2::from_angle(angle_rad),
            }
        }
        Constraint::Parallel(l1, l2)
        | Constraint::Perpendicular(l1, l2)
        | Constraint::Angle { l1, l2, .. } => {
            let angle = match *c {
                Constraint::Parallel(..) => 0.0,
                Constraint::Perpendicular(..) => std::f64::consts::FRAC_PI_2,
                _ => c.value()?,
            };
            let ends = |l: usize| (PointRef::LineStart(l), PointRef::LineEnd(l));
            let way = |l: usize| -> Option<DVec2> {
                let (a, b) = ends(l);
                let d = held(b)? - held(a)?;
                (d.length_squared() > 0.0).then_some(d)
            };
            let (moving, held_line, turn) = if [ends(l2).0, ends(l2).1].contains(&p) {
                (l2, l1, angle)
            } else {
                (l1, l2, -angle)
            };
            let (a, b) = ends(moving);
            let at = other(a, b)?;
            let (sin, cos) = turn.sine_cosine();
            let d = way(held_line)?;
            let along = DVec2::new(cos * d.x - sin * d.y, sin * d.x + cos * d.y);
            Locus::Line { at, along }
        }
        Constraint::SymmetricPoint { p1, p2, about } => {
            let at = if about == p {
                (held(p1)? + held(p2)?) * 0.5
            } else if p1 == p {
                held(about)? * 2.0 - held(p2)?
            } else {
                held(about)? * 2.0 - held(p1)?
            };
            upright(xy, if xy { at.x } else { at.y })
        }
        _ => return None,
    })
}

/// Where two loci meet: none, one or two points; `None` where they are one
/// (two lines along each other, two circles about one centre), which is no
/// finite number of points.
pub(crate) fn meet(a: Locus, b: Locus) -> Option<Vec<DVec2>> {
    match (a, b) {
        (Locus::Line { at: p, along: d }, Locus::Line { at: q, along: e }) => {
            let cross = d.perp_dot(e);
            if cross == 0.0 || !cross.is_finite() {
                return None;
            }
            let t = (q - p).perp_dot(e) / cross;
            Some(vec![p + d * t])
        }
        (Locus::Line { at, along }, Locus::Circle { centre, radius })
        | (Locus::Circle { centre, radius }, Locus::Line { at, along }) => {
            let u = along.normalize();
            // The foot of the centre on the line, and how far either way.
            let foot = at + u * u.dot(centre - at);
            let off = (centre - foot).length();
            let square = radius * radius - off * off;
            let slack = 1.0e-12 * (radius * radius).max(off * off);
            if square < -slack {
                return Some(Vec::new());
            }
            if square <= slack {
                return Some(vec![foot]);
            }
            let half = square.sqrt();
            Some(vec![foot - u * half, foot + u * half])
        }
        (
            Locus::Circle {
                centre: c1,
                radius: r1,
            },
            Locus::Circle {
                centre: c2,
                radius: r2,
            },
        ) => {
            let way = c2 - c1;
            let d = way.length();
            if d == 0.0 {
                return None;
            }
            let u = way / d;
            // Along the line of centres from the first, and across it.
            let along = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
            let square = r1 * r1 - along * along;
            let slack = 1.0e-12 * (r1 * r1).max(r2 * r2).max(d * d);
            let foot = c1 + u * along;
            if square < -slack {
                return Some(Vec::new());
            }
            if square <= slack {
                return Some(vec![foot]);
            }
            let half = square.sqrt();
            Some(vec![foot - u.perp() * half, foot + u.perp() * half])
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(at: (f64, f64), along: (f64, f64)) -> Locus {
        Locus::Line {
            at: at.into(),
            along: along.into(),
        }
    }

    fn circle(centre: (f64, f64), radius: f64) -> Locus {
        Locus::Circle {
            centre: centre.into(),
            radius,
        }
    }

    fn near(points: &[DVec2], want: &[(f64, f64)]) -> bool {
        points.len() == want.len()
            && points
                .iter()
                .zip(want)
                .all(|(p, w)| (*p - DVec2::from(*w)).length() < 1e-12)
    }

    /// Where two loci meet, as their own equations say.
    #[test]
    fn loci_meet_where_both_hold() {
        let crossed = meet(line((0.0, 1.0), (1.0, 0.0)), line((2.0, -3.0), (1.0, 1.0))).unwrap();
        assert!(near(&crossed, &[(6.0, 1.0)]), "{crossed:?}");
        assert_eq!(
            meet(line((0.0, 0.0), (1.0, 2.0)), line((5.0, 1.0), (-2.0, -4.0))),
            None
        );
        // A line through a circle, past it, and touching it.
        let through = meet(line((-5.0, 0.0), (1.0, 0.0)), circle((0.0, 0.0), 2.0)).unwrap();
        assert!(near(&through, &[(-2.0, 0.0), (2.0, 0.0)]), "{through:?}");
        assert!(meet(line((0.0, 3.0), (1.0, 0.0)), circle((0.0, 0.0), 2.0))
            .unwrap()
            .is_empty());
        let touching = meet(circle((1.0, 1.0), 1.0), line((0.0, 2.0), (3.0, 0.0))).unwrap();
        assert!(near(&touching, &[(1.0, 2.0)]), "{touching:?}");
        // Two circles: crossing, apart, touching, about one centre.
        let crossing = meet(circle((0.0, 0.0), 3.0), circle((4.0, 0.0), 5.0)).unwrap();
        assert!(
            near(&crossing, &[(0.0, 3.0), (0.0, -3.0)])
                || near(&crossing, &[(0.0, -3.0), (0.0, 3.0)]),
            "{crossing:?}"
        );
        assert!(meet(circle((0.0, 0.0), 1.0), circle((5.0, 0.0), 1.0))
            .unwrap()
            .is_empty());
        let kissing = meet(circle((0.0, 0.0), 1.0), circle((3.0, 0.0), 2.0)).unwrap();
        assert!(near(&kissing, &[(1.0, 0.0)]), "{kissing:?}");
        assert_eq!(meet(circle((1.0, 1.0), 1.0), circle((1.0, 1.0), 2.0)), None);
    }
}
