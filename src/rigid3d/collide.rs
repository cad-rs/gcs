//! Interference and clearance of the bodies of an assembly (C-22): each body
//! carries convex [`Shape`]s in its own coordinates
//! ([`ConstraintSystem::set_shapes`]); [`clearance`] says how far apart two
//! bodies are where they stand, or how far they go into each other, and
//! [`interference`] which go into each other (or come nearer than a gap).
//! A [`crate::rigid3d::Motion`] told to ([`crate::rigid3d::Motion::stop_at_contact`])
//! stops a drive or a drag where two of them touch. A part that is not
//! convex is a closed surface of triangles ([`Mesh`]).
//!
//! The distance between two convex shapes is the distance of the origin
//! from their Minkowski difference, found by Gilbert, Johnson and Keerthi's
//! walk over its support points (GJK); where they overlap, how far is
//! found by the expanding polytope (EPA) from where that walk ended. A ball
//! and a capsule are a point and a segment with a margin round them, so
//! their distance is exact without the round surface being walked.

use glam::{DQuat, DVec3};

use super::constraint::{ComponentId, ConstraintSystem};
use super::Point3;

mod mesh;
pub use mesh::Mesh;

/// A solid a body carries, in the body's own coordinates: convex, or a
/// closed surface of triangles ([`Shape::Mesh`]).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    /// A ball.
    Sphere {
        /// Its centre.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        center: Point3,
        /// Its radius.
        radius: f64,
    },
    /// The points within `radius` of the segment from `a` to `b`.
    Capsule {
        /// One end of its axis.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        a: Point3,
        /// The other end.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        b: Point3,
        /// Its radius.
        radius: f64,
    },
    /// A cylinder with flat ends, its axis from `a` to `b`.
    Cylinder {
        /// One end of its axis.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        a: Point3,
        /// The other end.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        b: Point3,
        /// Its radius.
        radius: f64,
    },
    /// A box: `half` its half sizes along its own axes, which `rotation`
    /// turns from the body's.
    Cuboid {
        /// Its centre.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        center: Point3,
        /// Half its size along each of its own axes.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 3]"))]
        half: DVec3,
        /// What turns its axes from the body's.
        #[cfg_attr(feature = "schema", schemars(with = "[f64; 4]"))]
        rotation: DQuat,
    },
    /// The convex hull of the points (a part's outline, made convex).
    Hull {
        /// The points it is the hull of.
        #[cfg_attr(feature = "schema", schemars(with = "Vec<[f64; 3]>"))]
        points: Vec<Point3>,
    },
    /// A closed surface of triangles: a part as it is, not made convex. How
    /// far it is from another shape is exact; how far into one, approximate
    /// (see [`Mesh`]).
    Mesh(#[cfg_attr(feature = "schema", schemars(with = "mesh::MeshData"))] Mesh),
}

impl Shape {
    /// What is wrong with it, to follow "the shape …", if anything.
    pub fn defect(&self) -> Option<&'static str> {
        let finite = |p: &DVec3| p.is_finite();
        let positive = |r: f64| r.is_finite() && r > 0.0;
        match self {
            Shape::Sphere { center, radius } => (!(finite(center) && positive(*radius)))
                .then_some("needs a finite centre and a radius above nothing"),
            Shape::Capsule { a, b, radius } => (!(finite(a) && finite(b) && positive(*radius)))
                .then_some("needs finite ends and a radius above nothing"),
            Shape::Cylinder { a, b, radius } => {
                if !(finite(a) && finite(b) && positive(*radius)) {
                    Some("needs finite ends and a radius above nothing")
                } else if a == b {
                    Some("needs its ends apart")
                } else {
                    None
                }
            }
            Shape::Cuboid {
                center,
                half,
                rotation,
            } => {
                let turn = rotation.is_finite() && rotation.length() > 0.0;
                let sizes = half.x > 0.0 && half.y > 0.0 && half.z > 0.0 && half.is_finite();
                (!(finite(center) && sizes && turn))
                    .then_some("needs a finite centre, half sizes above nothing and a rotation")
            }
            Shape::Hull { points } => (points.is_empty() || !points.iter().all(finite))
                .then_some("needs points, all finite"),
            // Checked when it was made.
            Shape::Mesh(_) => None,
        }
    }

    /// Of a ball or a capsule, the radius round its core; nothing else has one.
    fn margin(&self) -> f64 {
        match self {
            Shape::Sphere { radius, .. } | Shape::Capsule { radius, .. } => *radius,
            _ => 0.0,
        }
    }

    /// The point of its core furthest along `d`: of a ball its centre, of a
    /// capsule an end of its segment, of anything else the shape itself.
    fn core_support(&self, d: DVec3) -> DVec3 {
        match self {
            Shape::Sphere { center, .. } => *center,
            Shape::Capsule { a, b, .. } => {
                if (*b - *a).dot(d) >= 0.0 {
                    *b
                } else {
                    *a
                }
            }
            Shape::Cylinder { a, b, radius } => {
                let axis = (*b - *a).normalize_or_zero();
                let end = if axis.dot(d) >= 0.0 { *b } else { *a };
                let across = d - axis * axis.dot(d);
                let length = across.length();
                if length > 1.0e-300 {
                    end + across * (*radius / length)
                } else {
                    end
                }
            }
            Shape::Cuboid {
                center,
                half,
                rotation,
            } => {
                let turn = rotation.normalize();
                let local = turn.inverse() * d;
                let corner = DVec3::new(
                    half.x.copysign(local.x),
                    half.y.copysign(local.y),
                    half.z.copysign(local.z),
                );
                *center + turn * corner
            }
            Shape::Hull { points } => {
                let mut best = points[0];
                let mut most = best.dot(d);
                for p in &points[1..] {
                    let along = p.dot(d);
                    if along > most {
                        (best, most) = (*p, along);
                    }
                }
                best
            }
            Shape::Mesh(mesh) => mesh.support(d),
        }
    }
}

/// A shape where its body is: placed by the body's pose and scaled by its
/// scale.
#[derive(Clone, Copy)]
struct Placed<'a> {
    shape: &'a Shape,
    position: DVec3,
    rotation: DQuat,
    scale: f64,
}

impl Placed<'_> {
    fn margin(&self) -> f64 {
        self.shape.margin() * self.scale
    }

    fn core(&self, d: DVec3) -> DVec3 {
        let local = self.rotation.inverse() * d;
        self.position + self.rotation * (self.shape.core_support(local) * self.scale)
    }

    /// The point of the whole shape, its margin with it, furthest along `d`.
    fn whole(&self, d: DVec3) -> DVec3 {
        let margin = self.margin();
        let core = self.core(d);
        if margin > 0.0 {
            core + d.normalize_or_zero() * margin
        } else {
            core
        }
    }

    /// Its extent along each axis: the least and most.
    fn bounds(&self) -> (DVec3, DVec3) {
        if let Shape::Mesh(mesh) = self.shape {
            let (least, most) = mesh.bounds();
            return mesh::Pose::of(self).world_box(least, most);
        }
        let along = |axis: DVec3| self.whole(axis).dot(axis);
        let most = DVec3::new(along(DVec3::X), along(DVec3::Y), along(DVec3::Z));
        let least = -DVec3::new(along(-DVec3::X), along(-DVec3::Y), along(-DVec3::Z));
        (least, most)
    }
}

impl Placed<'_> {
    /// Where it stands, a point in its middle.
    fn centre(&self) -> DVec3 {
        let local = match self.shape {
            Shape::Sphere { center, .. } | Shape::Cuboid { center, .. } => *center,
            Shape::Capsule { a, b, .. } | Shape::Cylinder { a, b, .. } => (*a + *b) * 0.5,
            Shape::Hull { points } => points.iter().sum::<DVec3>() / points.len() as f64,
            Shape::Mesh(mesh) => {
                let (least, most) = mesh.bounds();
                (least + most) * 0.5
            }
        };
        self.position + self.rotation * (local * self.scale)
    }

    /// Where it stands, its corners: of a box its eight, of a hull or a mesh
    /// its points, of a capsule or a cylinder the ends of its axis; none of
    /// a ball.
    fn corners(&self) -> Vec<DVec3> {
        let local: Vec<DVec3> = match self.shape {
            Shape::Sphere { .. } => Vec::new(),
            Shape::Capsule { a, b, .. } | Shape::Cylinder { a, b, .. } => vec![*a, *b],
            Shape::Cuboid {
                center,
                half,
                rotation,
            } => {
                let turn = rotation.normalize();
                let sign = |k: usize, bit: usize| if k & bit == 0 { -1.0 } else { 1.0 };
                (0..8)
                    .map(|k| {
                        *center + turn * (*half * DVec3::new(sign(k, 1), sign(k, 2), sign(k, 4)))
                    })
                    .collect()
            }
            Shape::Hull { points } => points.clone(),
            Shape::Mesh(mesh) => mesh.points().to_vec(),
        };
        (local.into_iter())
            .map(|p| self.position + self.rotation * (p * self.scale))
            .collect()
    }
}

/// How deep point `q` is in a placed convex shape, and the point of its
/// surface nearest: `None` where it is not in it.
fn point_depth(q: DVec3, b: &Placed, scale: f64) -> Option<(f64, DVec3)> {
    let point = |_: DVec3| q;
    let tiny = 1.0e-12 * scale.max(1.0e-300);
    let margin = b.margin();
    if margin > 0.0 {
        // A ball or a capsule: how far from its core, exactly.
        let core = |d: DVec3| b.core(d);
        if let Walk::Apart {
            distance, b: on, ..
        } = gjk(&point, &core, scale)
        {
            if distance > tiny {
                return (distance < margin)
                    .then(|| (margin - distance, on + (q - on) * (margin / distance)));
            }
        }
    }
    let whole = |d: DVec3| b.whole(d);
    match gjk(&point, &whole, scale) {
        Walk::Apart { distance, .. } => (distance <= tiny).then_some((0.0, q)),
        Walk::Overlap(simplex) => {
            Some(epa(&point, &whole, simplex, scale).map_or((0.0, q), |(depth, _, on)| (depth, on)))
        }
    }
}

/// A point of the Minkowski difference `A − B`, with the points of each it
/// is of.
#[derive(Clone, Copy, Debug)]
struct Vertex {
    w: DVec3,
    a: DVec3,
    b: DVec3,
}

fn vertex(a: &dyn Fn(DVec3) -> DVec3, b: &dyn Fn(DVec3) -> DVec3, d: DVec3) -> Vertex {
    let (pa, pb) = (a(d), b(-d));
    Vertex {
        w: pa - pb,
        a: pa,
        b: pb,
    }
}

/// The point of the simplex nearest the origin, as weights of its vertices;
/// the simplex is cut to those with weight. `None` where the origin is in
/// it (a tetrahedron that holds it).
fn nearest(simplex: &mut Vec<Vertex>) -> Option<Vec<f64>> {
    match simplex.len() {
        1 => Some(vec![1.0]),
        2 => {
            let (a, b) = (simplex[0].w, simplex[1].w);
            let ab = b - a;
            let t = (-a.dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
            if !t.is_finite() || t <= 0.0 {
                simplex.truncate(1);
                return Some(vec![1.0]);
            }
            if t >= 1.0 {
                simplex.remove(0);
                return Some(vec![1.0]);
            }
            Some(vec![1.0 - t, t])
        }
        3 => Some(nearest_on_triangle(simplex)),
        _ => nearest_on_tetrahedron(simplex),
    }
}

/// Ericson's closest point of a triangle to a point (here the origin), as
/// weights, the triangle cut to the vertices with weight.
fn nearest_on_triangle(simplex: &mut Vec<Vertex>) -> Vec<f64> {
    let (a, b, c) = (simplex[0].w, simplex[1].w, simplex[2].w);
    let (ab, ac, ap) = (b - a, c - a, -a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    let keep = |simplex: &mut Vec<Vertex>, which: &[usize], weights: Vec<f64>| {
        let kept: Vec<Vertex> = which.iter().map(|&k| simplex[k]).collect();
        *simplex = kept;
        weights
    };
    if d1 <= 0.0 && d2 <= 0.0 {
        return keep(simplex, &[0], vec![1.0]);
    }
    let bp = -b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return keep(simplex, &[1], vec![1.0]);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return keep(simplex, &[0, 1], vec![1.0 - v, v]);
    }
    let cp = -c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return keep(simplex, &[2], vec![1.0]);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return keep(simplex, &[0, 2], vec![1.0 - w, w]);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return keep(simplex, &[1, 2], vec![1.0 - w, w]);
    }
    let denom = 1.0 / (va + vb + vc);
    let (v, w) = (vb * denom, vc * denom);
    vec![1.0 - v - w, v, w]
}

/// The same for a tetrahedron: the nearest of the faces the origin is
/// outside of, or `None` where it is inside all four.
fn nearest_on_tetrahedron(simplex: &mut Vec<Vertex>) -> Option<Vec<f64>> {
    let p: Vec<DVec3> = simplex.iter().map(|v| v.w).collect();
    // Each face, and the vertex across from it.
    let faces = [
        ([0, 1, 2], 3),
        ([0, 1, 3], 2),
        ([0, 2, 3], 1),
        ([1, 2, 3], 0),
    ];
    let mut best: Option<(f64, Vec<Vertex>, Vec<f64>)> = None;
    for (face, across) in faces {
        let n = (p[face[1]] - p[face[0]]).cross(p[face[2]] - p[face[0]]);
        let (side_origin, side_across) = (n.dot(-p[face[0]]), n.dot(p[across] - p[face[0]]));
        // The origin on the other side of this face from the fourth vertex.
        if side_origin * side_across < 0.0 {
            let mut sub: Vec<Vertex> = face.iter().map(|&k| simplex[k]).collect();
            let weights = nearest_on_triangle(&mut sub);
            let at: DVec3 = sub.iter().zip(&weights).map(|(v, w)| v.w * *w).sum();
            let d = at.length_squared();
            if best.as_ref().is_none_or(|b| d < b.0) {
                best = Some((d, sub, weights));
            }
        }
    }
    let (_, sub, weights) = best?;
    *simplex = sub;
    Some(weights)
}

/// What GJK came to: the distance of the origin from `A − B` and the nearest
/// points of each, or that the origin is in it, with the simplex it ended on.
enum Walk {
    Apart { distance: f64, a: DVec3, b: DVec3 },
    Overlap(Vec<Vertex>),
}

/// GJK over the supports of two convex sets.
fn gjk(a: &dyn Fn(DVec3) -> DVec3, b: &dyn Fn(DVec3) -> DVec3, scale: f64) -> Walk {
    let start = a(DVec3::X) - b(-DVec3::X);
    let first = if start.length_squared() > 0.0 {
        -start
    } else {
        DVec3::X
    };
    let mut simplex = vec![vertex(a, b, first)];
    let tiny = 1.0e-12 * scale.max(1.0e-300);
    let mut last = f64::INFINITY;
    for _ in 0..128 {
        let Some(weights) = nearest(&mut simplex) else {
            return Walk::Overlap(simplex);
        };
        let v: DVec3 = simplex.iter().zip(&weights).map(|(s, w)| s.w * *w).sum();
        let length = v.length();
        if length <= tiny {
            return Walk::Overlap(simplex);
        }
        let w = vertex(a, b, -v);
        // No support further on: v is as near as the set comes.
        let gain = length * length - v.dot(w.w);
        let at = |which: &dyn Fn(&Vertex) -> DVec3| -> DVec3 {
            simplex
                .iter()
                .zip(&weights)
                .map(|(s, wt)| which(s) * *wt)
                .sum()
        };
        if gain <= 1.0e-12 * length * length || length >= last || simplex.iter().any(|s| s.w == w.w)
        {
            return Walk::Apart {
                distance: length,
                a: at(&|s| s.a),
                b: at(&|s| s.b),
            };
        }
        last = length;
        simplex.push(w);
    }
    let weights =
        nearest(&mut simplex).unwrap_or_else(|| vec![1.0 / simplex.len() as f64; simplex.len()]);
    let v: DVec3 = simplex.iter().zip(&weights).map(|(s, w)| s.w * *w).sum();
    Walk::Apart {
        distance: v.length(),
        a: simplex.iter().zip(&weights).map(|(s, w)| s.a * *w).sum(),
        b: simplex.iter().zip(&weights).map(|(s, w)| s.b * *w).sum(),
    }
}

/// How far two overlapping convex sets go into each other, by the expanding
/// polytope from the simplex GJK ended on: the depth, and the points of each
/// it is between. `None` where `A − B` has no volume to expand in (two flat
/// shapes in one plane): they touch, no more.
fn epa(
    a: &dyn Fn(DVec3) -> DVec3,
    b: &dyn Fn(DVec3) -> DVec3,
    mut simplex: Vec<Vertex>,
    scale: f64,
) -> Option<(f64, DVec3, DVec3)> {
    let tiny = 1.0e-12 * scale.max(1.0e-300);
    // Grow the simplex to a tetrahedron, by supports along directions that
    // leave what it spans.
    let axes = [
        DVec3::X,
        DVec3::Y,
        DVec3::Z,
        -DVec3::X,
        -DVec3::Y,
        -DVec3::Z,
    ];
    while simplex.len() < 4 {
        let found = match simplex.len() {
            1 => axes
                .iter()
                .map(|&d| vertex(a, b, d))
                .find(|v| (v.w - simplex[0].w).length() > tiny),
            2 => {
                let line = simplex[1].w - simplex[0].w;
                axes.iter()
                    .map(|&d| vertex(a, b, line.cross(d)))
                    .find(|v| line.cross(v.w - simplex[0].w).length() > tiny * line.length())
            }
            _ => {
                let n = (simplex[1].w - simplex[0].w).cross(simplex[2].w - simplex[0].w);
                [n, -n]
                    .into_iter()
                    .map(|d| vertex(a, b, d))
                    .find(|v| n.dot(v.w - simplex[0].w).abs() > tiny * n.length())
            }
        };
        simplex.push(found?);
    }
    let mut points: Vec<Vertex> = simplex;
    // Faces with outward normals (away from the inside, which holds the origin).
    let mut faces: Vec<([usize; 3], DVec3, f64)> = Vec::new();
    let centre: DVec3 = points.iter().map(|v| v.w).sum::<DVec3>() / 4.0;
    let face =
        |points: &[Vertex], f: [usize; 3], inside: DVec3| -> Option<([usize; 3], DVec3, f64)> {
            let (p0, p1, p2) = (points[f[0]].w, points[f[1]].w, points[f[2]].w);
            let mut n = (p1 - p0).cross(p2 - p0);
            let length = n.length();
            if length.is_nan() || length <= 0.0 {
                return None;
            }
            n /= length;
            let mut f = f;
            if n.dot(p0 - inside) < 0.0 {
                n = -n;
                f.swap(1, 2);
            }
            Some((f, n, n.dot(p0)))
        };
    for f in [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]] {
        faces.push(face(&points, f, centre)?);
    }
    for _ in 0..256 {
        let (k, &(f, n, d)) = faces
            .iter()
            .enumerate()
            .min_by(|x, y| x.1 .2.total_cmp(&y.1 .2))?;
        let _ = k;
        let w = vertex(a, b, n);
        let further = n.dot(w.w);
        if further - d <= 1.0e-10 * scale.max(1.0e-300) || points.iter().any(|p| p.w == w.w) {
            // The origin's projection on the face, as weights of its corners.
            let at = n * d;
            let (p0, p1, p2) = (points[f[0]].w, points[f[1]].w, points[f[2]].w);
            let (v0, v1, v2) = (p1 - p0, p2 - p0, at - p0);
            let (d00, d01, d11) = (v0.dot(v0), v0.dot(v1), v1.dot(v1));
            let (d20, d21) = (v2.dot(v0), v2.dot(v1));
            let denom = d00 * d11 - d01 * d01;
            let (v, u) = if denom != 0.0 {
                (
                    (d11 * d20 - d01 * d21) / denom,
                    (d00 * d21 - d01 * d20) / denom,
                )
            } else {
                (0.0, 0.0)
            };
            let weights = [1.0 - v - u, v, u];
            let pick = |which: &dyn Fn(&Vertex) -> DVec3| -> DVec3 {
                f.iter()
                    .zip(weights)
                    .map(|(&i, wt)| which(&points[i]) * wt)
                    .sum()
            };
            return Some((d.max(0.0), pick(&|p| p.a), pick(&|p| p.b)));
        }
        let new = points.len();
        points.push(w);
        // The faces the new point sees go; the edges they leave open get faces to it.
        let mut edges: Vec<[usize; 2]> = Vec::new();
        faces.retain(|&(f, n, d)| {
            if n.dot(w.w) - d > 0.0 {
                for e in [[f[0], f[1]], [f[1], f[2]], [f[2], f[0]]] {
                    if let Some(k) = edges.iter().position(|&x| x == [e[1], e[0]]) {
                        edges.swap_remove(k);
                    } else {
                        edges.push(e);
                    }
                }
                false
            } else {
                true
            }
        });
        let inside: DVec3 = centre;
        for e in edges {
            if let Some(f) = face(&points, [e[0], e[1], new], inside) {
                faces.push(f);
            }
        }
        if faces.is_empty() {
            return None;
        }
    }
    None
}

/// How two bodies stand to each other, where they are.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, PartialEq)]
pub struct Clearance {
    /// How far apart they are; below nothing, how far they go into each
    /// other: the least way one has to move to part them.
    pub distance: f64,
    /// Where on the first the distance is measured from: its nearest point,
    /// or, going into the other, its point deepest in it.
    pub on_a: Point3,
    /// The same of the second.
    pub on_b: Point3,
}

/// The clearance of two placed shapes.
fn between(a: &Placed, b: &Placed) -> Clearance {
    let size = |p: &Placed| {
        let (least, most) = p.bounds();
        (most - least).length().max(p.position.length())
    };
    let scale = size(a).max(size(b)).max(1.0e-300);
    // A mesh is as far as its nearest triangle (see `mesh`).
    if let Shape::Mesh(_) = a.shape {
        return mesh::between(a, b, scale);
    }
    if let Shape::Mesh(_) = b.shape {
        let c = mesh::between(b, a, scale);
        return Clearance {
            distance: c.distance,
            on_a: c.on_b,
            on_b: c.on_a,
        };
    }
    let (core_a, core_b) = (|d: DVec3| a.core(d), |d: DVec3| b.core(d));
    let (ma, mb) = (a.margin(), b.margin());
    if let Walk::Apart {
        distance,
        a: pa,
        b: pb,
    } = gjk(&core_a, &core_b, scale)
    {
        if distance > 1.0e-9 * scale || (ma == 0.0 && mb == 0.0) {
            let way = (pb - pa).normalize_or_zero();
            return Clearance {
                distance: distance - ma - mb,
                on_a: pa + way * ma,
                on_b: pb - way * mb,
            };
        }
    }
    // The cores themselves overlap (or touch): the whole shapes' depth.
    let (whole_a, whole_b) = (|d: DVec3| a.whole(d), |d: DVec3| b.whole(d));
    match gjk(&whole_a, &whole_b, scale) {
        Walk::Apart {
            distance,
            a: pa,
            b: pb,
        } => Clearance {
            distance,
            on_a: pa,
            on_b: pb,
        },
        Walk::Overlap(simplex) => match epa(&whole_a, &whole_b, simplex, scale) {
            Some((depth, pa, pb)) => Clearance {
                distance: -depth,
                on_a: pa,
                on_b: pb,
            },
            None => {
                let at = a.position;
                Clearance {
                    distance: 0.0,
                    on_a: at,
                    on_b: at,
                }
            }
        },
    }
}

/// The shapes of body `id` where it stands.
fn placed<'a>(
    system: &'a ConstraintSystem,
    id: ComponentId,
    positions: &[Point3],
    rotations: &[DQuat],
) -> impl Iterator<Item = Placed<'a>> + 'a {
    let (position, rotation) = (positions[id], rotations[id].normalize());
    let scale = system.component_scale(id);
    system.shapes(id).iter().map(move |shape| Placed {
        shape,
        position,
        rotation,
        scale,
    })
}

/// Of body `id`'s shapes, where it stands as drawn (at its origin, not
/// turned): how far they reach from its origin, and the least of their sizes
/// along an axis. Nothing for a body with no shapes.
pub(crate) fn extent(system: &ConstraintSystem, id: ComponentId) -> (f64, f64) {
    let (mut reach, mut least) = (0.0_f64, f64::INFINITY);
    for p in placed(
        system,
        id,
        &[DVec3::ZERO; 1].repeat(id + 1),
        &[DQuat::IDENTITY; 1].repeat(id + 1),
    ) {
        let (lo, hi) = p.bounds();
        reach = reach.max(lo.abs().max(hi.abs()).length());
        least = least.min((hi - lo).min_element());
        if let Shape::Mesh(mesh) = p.shape {
            // A thin wall of a mesh is thinner than its box.
            least = least.min(mesh.thickness() * p.scale);
        }
    }
    (reach, if least.is_finite() { least } else { 0.0 })
}

/// How bodies `a` and `b` of `system` stand to each other at these poses:
/// the least clearance of a shape of one from a shape of the other. `None`
/// where either has no shapes (or is not there).
pub fn clearance(
    system: &ConstraintSystem,
    positions: &[Point3],
    rotations: &[DQuat],
    a: ComponentId,
    b: ComponentId,
) -> Option<Clearance> {
    let there = |id: ComponentId| id < system.num_components && !system.is_component_removed(id);
    if !(there(a) && there(b))
        || positions.len() < system.num_components
        || rotations.len() < system.num_components
    {
        return None;
    }
    let mut best: Option<Clearance> = None;
    for sa in placed(system, a, positions, rotations) {
        for sb in placed(system, b, positions, rotations) {
            let c = between(&sa, &sb);
            if best.as_ref().is_none_or(|b| c.distance < b.distance) {
                best = Some(c);
            }
        }
    }
    best
}

/// Two bodies that go into each other, or come nearer than was asked.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, PartialEq)]
pub struct Interference {
    /// The first body, the lower number.
    pub a: ComponentId,
    /// The second body.
    pub b: ComponentId,
    /// How they stand to each other.
    pub clearance: Clearance,
}

/// Every two bodies of `system` with shapes that, at these poses, go into
/// each other or come nearer than `gap` (nothing: those that go into each
/// other, by more than a ten-billionth of their size). Each pair once, the
/// lower body first, in order; the pairs whose boxes along the axes are
/// apart by more than `gap` are not looked at closer.
pub fn interference(
    system: &ConstraintSystem,
    positions: &[Point3],
    rotations: &[DQuat],
    gap: f64,
) -> Vec<Interference> {
    let n = system.num_components;
    if positions.len() < n || rotations.len() < n {
        return Vec::new();
    }
    let gap = if gap.is_finite() { gap.max(0.0) } else { 0.0 };
    // Each body with shapes, its box.
    let mut boxes: Vec<(ComponentId, DVec3, DVec3)> = (0..n)
        .filter(|&id| !system.is_component_removed(id) && !system.shapes(id).is_empty())
        .map(|id| {
            let (mut least, mut most) =
                (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
            for p in placed(system, id, positions, rotations) {
                let (l, m) = p.bounds();
                (least, most) = (least.min(l), most.max(m));
            }
            (id, least, most)
        })
        .collect();
    boxes.sort_by(|x, y| x.1.x.total_cmp(&y.1.x).then(x.0.cmp(&y.0)));
    let mut out = Vec::new();
    for (k, &(a, la, ma)) in boxes.iter().enumerate() {
        for &(b, lb, mb) in &boxes[k + 1..] {
            if lb.x > ma.x + gap {
                break;
            }
            let apart = (lb - ma).max(la - mb).max_element();
            if apart > gap {
                continue;
            }
            let Some(c) = clearance(system, positions, rotations, a, b) else {
                continue;
            };
            let size = (ma - la).length().max((mb - lb).length());
            let into = c.distance < -1.0e-10 * size;
            if into || (gap > 0.0 && c.distance < gap) {
                let (a, b, c) = if a < b {
                    (a, b, c)
                } else {
                    let flipped = Clearance {
                        distance: c.distance,
                        on_a: c.on_b,
                        on_b: c.on_a,
                    };
                    (b, a, flipped)
                };
                out.push(Interference { a, b, clearance: c });
            }
        }
    }
    out.sort_by_key(|i| (i.a, i.b));
    out
}
