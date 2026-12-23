//! Shapes given as closed surfaces of triangles ([`Mesh`]): parts as they
//! are, not made convex.
//!
//! A mesh's triangles are sorted once, when it is made, into a tree of boxes
//! along the axes (a bounding volume hierarchy, its leaves a few triangles
//! each). How far a mesh is from another shape is how far the nearest of its
//! triangles is, by the same walk as between convex shapes (each triangle is
//! one), the tree passing over every box further than the nearest found so
//! far; two meshes walk their trees against each other. Whether a point is in
//! a mesh is whether a ray from it crosses the surface an odd number of times
//! (another ray where one grazes an edge).
//!
//! Where two go into each other, how far is approximate: the deepest that a
//! point of either found in the other is below the other's surface. The
//! points looked at are, of a mesh, the corners of its triangles that cross
//! the other and the middles of the stretches of their edges within it; of a
//! convex shape, its centre, its corners, and the point of it furthest behind
//! each triangle it crosses, with the middles of the stretches between its
//! centre and those within the mesh. A point that deep has to move that far
//! to come out, so the depth is never more than the least way to part them;
//! it is that way where the deepest point is one looked at and the surface
//! over it is flat (a ball, a box or a mesh pressed into a face).

use std::collections::HashMap;
use std::sync::Arc;

use glam::{DMat3, DVec3};

use super::{gjk, Clearance, Placed, Shape, Walk};
use crate::rigid3d::Point3;

/// At most so many triangles in a leaf of the tree.
const LEAF: usize = 4;

/// A closed surface of triangles: the outline of a solid as it is, not made
/// convex ([`Shape::Mesh`]). Made by [`Mesh::new`], which checks it and sorts
/// its triangles into a tree of boxes once, for every query after; written
/// and read as its `points` and `triangles`.
#[derive(Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(try_from = "MeshData", into = "MeshData"))]
pub struct Mesh {
    points: Vec<Point3>,
    triangles: Vec<[usize; 3]>,
    tree: Arc<Tree>,
    /// How thick it is where it is thinnest: from the middle of each
    /// triangle, straight in, to the surface on the other side.
    thickness: f64,
}

/// A mesh as it is written.
#[cfg(feature = "serde")]
#[derive(serde::Serialize, serde::Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub(super) struct MeshData {
    /// Its corners.
    #[cfg_attr(feature = "schema", schemars(with = "Vec<[f64; 3]>"))]
    points: Vec<Point3>,
    /// Its triangles, three points each, counter-clockwise seen from outside.
    triangles: Vec<[usize; 3]>,
}

#[cfg(feature = "serde")]
impl TryFrom<MeshData> for Mesh {
    type Error = &'static str;

    fn try_from(data: MeshData) -> Result<Self, Self::Error> {
        Mesh::new(data.points, data.triangles)
    }
}

#[cfg(feature = "serde")]
impl From<Mesh> for MeshData {
    fn from(mesh: Mesh) -> Self {
        MeshData {
            points: mesh.points,
            triangles: mesh.triangles,
        }
    }
}

impl PartialEq for Mesh {
    fn eq(&self, other: &Self) -> bool {
        self.points == other.points && self.triangles == other.triangles
    }
}

impl std::fmt::Debug for Mesh {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Mesh")
            .field("points", &self.points)
            .field("triangles", &self.triangles)
            .finish()
    }
}

impl Mesh {
    /// The mesh of these points and triangles, each triangle three of the
    /// points, counter-clockwise seen from outside; or what is wrong with
    /// them. The surface is to be closed, each edge of two triangles, the
    /// other way round in one of them, and to enclose a volume; no triangle
    /// is to be without area.
    ///
    /// ```
    /// use gcs::rigid3d::Mesh;
    /// use glam::DVec3;
    ///
    /// // A tetrahedron.
    /// let points = vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z];
    /// let mesh = Mesh::new(points.clone(), vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]);
    /// assert!(mesh.is_ok());
    /// // One triangle turned the other way: not closed alike.
    /// let turned = Mesh::new(points, vec![[0, 1, 2], [0, 1, 3], [0, 3, 2], [1, 2, 3]]);
    /// assert!(turned.unwrap_err().contains("closed"));
    /// ```
    pub fn new(points: Vec<Point3>, triangles: Vec<[usize; 3]>) -> Result<Mesh, &'static str> {
        if points.is_empty() || !points.iter().all(|p| p.is_finite()) {
            return Err("a mesh needs points, all finite");
        }
        if triangles.is_empty() {
            return Err("a mesh needs triangles");
        }
        let n = points.len();
        if triangles.iter().any(|t| t.iter().any(|&i| i >= n)) {
            return Err("a mesh's triangle names a point it does not have");
        }
        if (triangles.iter()).any(|&[a, b, c]| a == b || b == c || a == c) {
            return Err("a mesh's triangle names a point twice");
        }
        let (least, most) = (points.iter()).fold(
            (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
            |(l, m), p| (l.min(*p), m.max(*p)),
        );
        let size = (most - least).length();
        let flat = |&[a, b, c]: &[usize; 3]| {
            let area = (points[b] - points[a])
                .cross(points[c] - points[a])
                .length();
            area <= 1.0e-15 * size * size
        };
        if triangles.iter().any(flat) {
            return Err("a mesh's triangle has no area");
        }
        let mut edges: HashMap<(usize, usize), u32> = HashMap::with_capacity(3 * triangles.len());
        for t in &triangles {
            for k in 0..3 {
                *edges.entry((t[k], t[(k + 1) % 3])).or_insert(0) += 1;
            }
        }
        let closed =
            (edges.iter()).all(|(&(i, j), &count)| count == 1 && edges.get(&(j, i)) == Some(&1));
        if !closed {
            return Err(
                "a mesh needs a closed surface, its triangles wound alike: each edge of \
                        two triangles, the other way round in one of them",
            );
        }
        // About its middle, so that a part far from the origin loses nothing.
        let middle = (least + most) * 0.5;
        let volume: f64 = (triangles.iter())
            .map(|&[a, b, c]| {
                let (a, b, c) = (points[a] - middle, points[b] - middle, points[c] - middle);
                a.dot(b.cross(c))
            })
            .sum::<f64>()
            / 6.0;
        if volume < -1.0e-12 * size.powi(3) {
            return Err(
                "a mesh's triangles are to be counter-clockwise seen from outside: \
                        these enclose a volume below nothing",
            );
        }
        if volume <= 1.0e-12 * size.powi(3) {
            return Err("a mesh needs to enclose a volume");
        }
        let tree = Arc::new(Tree::new(&points, &triangles));
        let mut mesh = Mesh {
            points,
            triangles,
            tree,
            thickness: size,
        };
        mesh.thickness = mesh.thinnest();
        Ok(mesh)
    }

    /// Its points.
    pub fn points(&self) -> &[Point3] {
        &self.points
    }

    /// Its triangles, three of its points each, counter-clockwise seen from
    /// outside.
    pub fn triangles(&self) -> &[[usize; 3]] {
        &self.triangles
    }

    /// How thick it is where it is thinnest, in its own coordinates.
    pub(super) fn thickness(&self) -> f64 {
        self.thickness
    }

    /// The point of it furthest along `d`, in its own coordinates.
    pub(super) fn support(&self, d: DVec3) -> DVec3 {
        let mut best = self.points[0];
        let mut most = best.dot(d);
        for p in &self.points[1..] {
            let along = p.dot(d);
            if along > most {
                (best, most) = (*p, along);
            }
        }
        best
    }

    /// The box round all of it, in its own coordinates.
    pub(super) fn bounds(&self) -> (DVec3, DVec3) {
        let root = &self.tree.nodes[0];
        (root.least, root.most)
    }

    /// The length of the diagonal of its box.
    fn size(&self) -> f64 {
        let (least, most) = self.bounds();
        (most - least).length()
    }

    fn corners(&self, t: usize) -> [DVec3; 3] {
        let [a, b, c] = self.triangles[t];
        [self.points[a], self.points[b], self.points[c]]
    }

    /// The outward normal of triangle `t`, of length one.
    fn normal(&self, t: usize) -> DVec3 {
        let [a, b, c] = self.corners(t);
        (b - a).cross(c - a).normalize_or_zero()
    }

    /// How thick it is at its thinnest, from the middle of each triangle
    /// straight in.
    fn thinnest(&self) -> f64 {
        let size = self.size();
        let mut least = size;
        for t in 0..self.triangles.len() {
            let [a, b, c] = self.corners(t);
            let from = (a + b + c) / 3.0;
            let to = from - self.normal(t) * (2.0 * size);
            let mut near = f64::INFINITY;
            self.along(from, to, |hit, s, _| {
                if hit != t && s * 2.0 * size > 1.0e-12 * size {
                    near = near.min(s);
                }
            });
            if near.is_finite() {
                least = least.min(near * 2.0 * size);
            }
        }
        least
    }

    /// Each triangle the segment from `from` to `to` crosses: which, how far
    /// along (0 to 1), and whether it crosses near enough an edge or along
    /// its plane for a ray to be in doubt.
    fn along(&self, from: DVec3, to: DVec3, mut each: impl FnMut(usize, f64, bool)) {
        let way = to - from;
        let pad = 1.0e-12 * self.size();
        let mut stack = vec![0];
        while let Some(k) = stack.pop() {
            let node = &self.tree.nodes[k];
            if !segment_meets(from, way, node.least - pad, node.most + pad) {
                continue;
            }
            if node.count == 0 {
                stack.push(node.first);
                stack.push(k + 1);
                continue;
            }
            for &t in &self.tree.order[node.first..node.first + node.count] {
                match crossing(from, way, self.corners(t)) {
                    Cross::Miss => {}
                    Cross::At(s, doubt) => each(t, s, doubt),
                    Cross::Doubt => each(t, 0.0, true),
                }
            }
        }
    }

    /// Whether `p`, in its own coordinates, is inside it: an odd number of
    /// crossings along a ray, another ray where one is in doubt.
    pub(super) fn contains(&self, p: DVec3) -> bool {
        let (least, most) = self.bounds();
        if p.cmplt(least).any() || p.cmpgt(most).any() {
            return false;
        }
        let reach = 2.0 * self.size() + (p - (least + most) * 0.5).length();
        let mut odd = false;
        for d in RAYS {
            let (mut crossings, mut doubt) = (0, false);
            self.along(p, p + DVec3::from(d).normalize() * reach, |_, s, unsure| {
                crossings += 1;
                doubt |= unsure || s * reach <= 1.0e-12 * reach;
            });
            odd = crossings % 2 == 1;
            if !doubt {
                break;
            }
        }
        odd
    }

    /// The point of its surface nearest `p`, and how far it is, in its own
    /// coordinates.
    pub(super) fn nearest_on_surface(&self, p: DVec3) -> (f64, DVec3) {
        let mut best = (f64::INFINITY, p);
        let mut stack = vec![0];
        while let Some(k) = stack.pop() {
            let node = &self.tree.nodes[k];
            if point_box(p, node.least, node.most) > best.0 {
                continue;
            }
            if node.count == 0 {
                let (l, r) = (&self.tree.nodes[k + 1], &self.tree.nodes[node.first]);
                let (dl, dr) = (point_box(p, l.least, l.most), point_box(p, r.least, r.most));
                if dl <= dr {
                    stack.extend([node.first, k + 1]);
                } else {
                    stack.extend([k + 1, node.first]);
                }
                continue;
            }
            for &t in &self.tree.order[node.first..node.first + node.count] {
                let [a, b, c] = self.corners(t);
                let q = nearest_on_triangle(p, a, b, c);
                let d = p.distance(q);
                if d < best.0 {
                    best = (d, q);
                }
            }
        }
        best
    }

    /// Its corners that stand within the box `region` (along the world's
    /// axes), by the tree.
    fn corners_within(&self, pose: &Pose, region: (DVec3, DVec3)) -> Vec<usize> {
        let mut out = Vec::new();
        let mut stack = vec![0];
        while let Some(k) = stack.pop() {
            let node = &self.tree.nodes[k];
            if box_gap(pose.world_box(node.least, node.most), region) > 0.0 {
                continue;
            }
            if node.count == 0 {
                stack.extend([node.first, k + 1]);
                continue;
            }
            for &t in &self.tree.order[node.first..node.first + node.count] {
                for i in self.triangles[t] {
                    let p = pose.world(self.points[i]);
                    if p.cmpge(region.0).all() && p.cmple(region.1).all() {
                        out.push(i);
                    }
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    /// The stretches of the segment from `from` to `to` (its own coordinates)
    /// that are inside it, as how far along each begins and ends.
    fn inside(&self, from: DVec3, to: DVec3) -> Vec<(f64, f64)> {
        let mut at = Vec::new();
        self.along(from, to, |_, s, _| at.push(s));
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| (*a - *b).abs() <= 1.0e-12);
        let mut within = self.contains(from);
        let (mut start, mut out) = (0.0, Vec::new());
        for s in at {
            if within {
                out.push((start, s));
            }
            (start, within) = (s, !within);
        }
        if within {
            out.push((start, 1.0));
        }
        out
    }
}

/// Directions to cast rays along, none along an axis or a diagonal.
const RAYS: [[f64; 3]; 4] = [
    [0.5390, 0.6153, 0.5751],
    [-0.6929, 0.3381, 0.6371],
    [0.2673, -0.8018, 0.5345],
    [-0.4364, -0.2182, -0.8729],
];

/// The tree of boxes round a mesh's triangles.
struct Tree {
    /// The root first; a branch's first child right after it.
    nodes: Vec<Node>,
    /// The triangles, in the order the leaves take them.
    order: Vec<usize>,
}

#[derive(Clone, Copy)]
struct Node {
    least: DVec3,
    most: DVec3,
    /// Of a leaf, where its triangles begin in the order; of a branch, its
    /// second child.
    first: usize,
    /// Of a leaf, how many triangles; of a branch, none.
    count: usize,
}

impl Tree {
    fn new(points: &[Point3], triangles: &[[usize; 3]]) -> Tree {
        let boxes: Vec<(DVec3, DVec3, DVec3)> = (triangles.iter())
            .map(|&[a, b, c]| {
                let (a, b, c) = (points[a], points[b], points[c]);
                (a.min(b).min(c), a.max(b).max(c), (a + b + c) / 3.0)
            })
            .collect();
        let mut order: Vec<usize> = (0..triangles.len()).collect();
        let mut nodes = Vec::with_capacity(2 * triangles.len() / LEAF + 1);
        build(&mut nodes, &mut order, 0, &boxes);
        Tree { nodes, order }
    }
}

/// Puts the node of these triangles and those under it into `nodes`; its
/// index.
fn build(
    nodes: &mut Vec<Node>,
    order: &mut [usize],
    offset: usize,
    boxes: &[(DVec3, DVec3, DVec3)],
) -> usize {
    let index = nodes.len();
    let far = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    let (least, most) =
        (order.iter()).fold(far, |(l, m), &t| (l.min(boxes[t].0), m.max(boxes[t].1)));
    let (low, high) = (order.iter()).fold(far, |(l, m), &t| (l.min(boxes[t].2), m.max(boxes[t].2)));
    nodes.push(Node {
        least,
        most,
        first: offset,
        count: order.len(),
    });
    let span = high - low;
    let axis = if span.x >= span.y && span.x >= span.z {
        0
    } else if span.y >= span.z {
        1
    } else {
        2
    };
    if order.len() <= LEAF || span[axis] <= 0.0 {
        return index;
    }
    let mid = order.len() / 2;
    order.select_nth_unstable_by(mid, |&a, &b| boxes[a].2[axis].total_cmp(&boxes[b].2[axis]));
    let (left, right) = order.split_at_mut(mid);
    build(nodes, left, offset, boxes);
    let second = build(nodes, right, offset + mid, boxes);
    nodes[index].first = second;
    nodes[index].count = 0;
    index
}

/// Where a body's mesh stands: placed, turned and scaled.
#[derive(Clone, Copy)]
pub(super) struct Pose {
    position: DVec3,
    turn: DMat3,
    /// The turn with each entry made positive: what a box's half sizes go to.
    spread: DMat3,
    scale: f64,
}

impl Pose {
    pub(super) fn of(placed: &Placed) -> Pose {
        let turn = DMat3::from_quat(placed.rotation);
        let spread = DMat3::from_cols(turn.x_axis.abs(), turn.y_axis.abs(), turn.z_axis.abs());
        Pose {
            position: placed.position,
            turn,
            spread,
            scale: placed.scale,
        }
    }

    fn world(&self, p: DVec3) -> DVec3 {
        self.position + self.turn * (p * self.scale)
    }

    fn local(&self, p: DVec3) -> DVec3 {
        self.turn.transpose() * (p - self.position) / self.scale
    }

    /// The box along the world's axes round a box of its own.
    pub(super) fn world_box(&self, least: DVec3, most: DVec3) -> (DVec3, DVec3) {
        let centre = self.world((least + most) * 0.5);
        let half = self.spread * ((most - least) * (0.5 * self.scale));
        (centre - half, centre + half)
    }
}

/// How far apart two boxes are.
fn box_gap(a: (DVec3, DVec3), b: (DVec3, DVec3)) -> f64 {
    (b.0 - a.1).max(a.0 - b.1).max(DVec3::ZERO).length()
}

/// Where two boxes overlap.
fn overlap(a: (DVec3, DVec3), b: (DVec3, DVec3)) -> (DVec3, DVec3) {
    (a.0.max(b.0), a.1.min(b.1))
}

/// Whether the first box is within the second.
fn within(a: (DVec3, DVec3), b: (DVec3, DVec3)) -> bool {
    a.0.cmpge(b.0).all() && a.1.cmple(b.1).all()
}

/// How far a point is from a box.
fn point_box(p: DVec3, least: DVec3, most: DVec3) -> f64 {
    (least - p).max(p - most).max(DVec3::ZERO).length()
}

/// Whether the segment from `from` along `way` meets the box.
fn segment_meets(from: DVec3, way: DVec3, least: DVec3, most: DVec3) -> bool {
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    for k in 0..3 {
        if way[k] == 0.0 {
            if from[k] < least[k] || from[k] > most[k] {
                return false;
            }
            continue;
        }
        let (a, b) = ((least[k] - from[k]) / way[k], (most[k] - from[k]) / way[k]);
        lo = lo.max(a.min(b));
        hi = hi.min(a.max(b));
        if lo > hi {
            return false;
        }
    }
    true
}

/// How a segment meets a triangle.
enum Cross {
    Miss,
    /// It crosses so far along, near an edge (in doubt) or not.
    At(f64, bool),
    /// It runs along the triangle's plane, in it.
    Doubt,
}

/// Where the segment from `from` along `way` crosses the triangle (Möller and
/// Trumbore).
fn crossing(from: DVec3, way: DVec3, [a, b, c]: [DVec3; 3]) -> Cross {
    const EDGE: f64 = 1.0e-9;
    let (e1, e2) = (b - a, c - a);
    let p = way.cross(e2);
    let det = e1.dot(p);
    let normal = e1.cross(e2);
    if det.abs() <= 1.0e-14 * normal.length() * way.length() {
        let off = normal.normalize_or_zero().dot(from - a).abs();
        return if off <= 1.0e-12 * (e1.length() + e2.length()) {
            Cross::Doubt
        } else {
            Cross::Miss
        };
    }
    let t = from - a;
    let u = t.dot(p) / det;
    if !(-EDGE..=1.0 + EDGE).contains(&u) {
        return Cross::Miss;
    }
    let q = t.cross(e1);
    let v = way.dot(q) / det;
    if v < -EDGE || u + v > 1.0 + EDGE {
        return Cross::Miss;
    }
    let s = e2.dot(q) / det;
    if !(0.0..=1.0).contains(&s) {
        return Cross::Miss;
    }
    let doubt = u < EDGE || v < EDGE || u + v > 1.0 - EDGE;
    Cross::At(s, doubt)
}

/// The point of triangle `abc` nearest `p` (as Ericson finds it, by the
/// region of the triangle's plane `p` is over).
fn nearest_on_triangle(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> DVec3 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let whole = va + vb + vc;
    a + ab * (vb / whole) + ac * (vc / whole)
}

/// The point of three furthest along `d`.
fn support3(corners: &[DVec3; 3], d: DVec3) -> DVec3 {
    let mut best = corners[0];
    for c in &corners[1..] {
        if c.dot(d) > best.dot(d) {
            best = *c;
        }
    }
    best
}

/// The nearest a mesh comes to another shape: how far, between which points,
/// and the triangles that cross it (none unless they touch).
struct Near<T> {
    distance: f64,
    on_a: DVec3,
    on_b: DVec3,
    crossing: Vec<T>,
}

impl<T> Near<T> {
    fn new(on: DVec3) -> Self {
        Near {
            distance: f64::INFINITY,
            on_a: on,
            on_b: on,
            crossing: Vec::new(),
        }
    }

    /// Takes in how far a triangle is (below nothing where it crosses).
    fn take(&mut self, which: T, distance: f64, on_a: DVec3, on_b: DVec3) {
        if distance <= 0.0 {
            self.crossing.push(which);
        }
        if distance < self.distance {
            (self.distance, self.on_a, self.on_b) = (distance.max(0.0), on_a, on_b);
        }
    }
}

/// How far a triangle (world coordinates) is from a convex shape, less its
/// margin: below nothing where they cross.
fn triangle_and(corners: &[DVec3; 3], b: &Placed, scale: f64) -> (f64, DVec3, DVec3) {
    let triangle = |d: DVec3| support3(corners, d);
    let core = |d: DVec3| b.core(d);
    let margin = b.margin();
    match gjk(&triangle, &core, scale) {
        Walk::Apart { distance, a, b } => {
            let way = (a - b).normalize_or_zero();
            (distance - margin, a, b + way * margin)
        }
        Walk::Overlap(_) => (-margin.max(f64::MIN_POSITIVE), corners[0], corners[0]),
    }
}

/// The triangles of `mesh` nearest a convex shape.
fn near_convex(mesh: &Mesh, pose: &Pose, b: &Placed, scale: f64) -> Near<usize> {
    let other = b.bounds();
    let mut near = Near::new(b.position);
    let mut stack = vec![0];
    let gap = |k: usize| {
        let node = &mesh.tree.nodes[k];
        box_gap(pose.world_box(node.least, node.most), other)
    };
    while let Some(k) = stack.pop() {
        if gap(k) > near.distance.max(0.0) {
            continue;
        }
        let node = &mesh.tree.nodes[k];
        if node.count == 0 {
            if gap(k + 1) <= gap(node.first) {
                stack.extend([node.first, k + 1]);
            } else {
                stack.extend([k + 1, node.first]);
            }
            continue;
        }
        for &t in &mesh.tree.order[node.first..node.first + node.count] {
            let corners = mesh.corners(t).map(|p| pose.world(p));
            let (distance, on_a, on_b) = triangle_and(&corners, b, scale);
            near.take(t, distance, on_a, on_b);
        }
    }
    near
}

/// The triangles of two meshes nearest each other.
fn near_meshes(a: (&Mesh, &Pose), b: (&Mesh, &Pose), scale: f64) -> Near<(usize, usize)> {
    let mut near = Near::new(a.1.position);
    let world = |(mesh, pose): (&Mesh, &Pose), k: usize| {
        let node = &mesh.tree.nodes[k];
        pose.world_box(node.least, node.most)
    };
    let mut stack = vec![(0, 0)];
    while let Some((i, j)) = stack.pop() {
        let (box_a, box_b) = (world(a, i), world(b, j));
        if box_gap(box_a, box_b) > near.distance.max(0.0) {
            continue;
        }
        let (na, nb) = (&a.0.tree.nodes[i], &b.0.tree.nodes[j]);
        let size = |(l, m): (DVec3, DVec3)| (m - l).length_squared();
        // The nearer of two pairs looked at first.
        let mut both = |x: (usize, usize), y: (usize, usize)| {
            let gap = |(i, j)| box_gap(world(a, i), world(b, j));
            if gap(x) <= gap(y) {
                stack.extend([y, x]);
            } else {
                stack.extend([x, y]);
            }
        };
        match (na.count == 0, nb.count == 0) {
            (true, false) => both((i + 1, j), (na.first, j)),
            (false, true) => both((i, j + 1), (i, nb.first)),
            (true, true) if size(box_a) >= size(box_b) => both((i + 1, j), (na.first, j)),
            (true, true) => both((i, j + 1), (i, nb.first)),
            (false, false) => {
                for &s in &a.0.tree.order[na.first..na.first + na.count] {
                    let ca = a.0.corners(s).map(|p| a.1.world(p));
                    for &t in &b.0.tree.order[nb.first..nb.first + nb.count] {
                        let cb = b.0.corners(t).map(|p| b.1.world(p));
                        let (sa, sb) = (|d: DVec3| support3(&ca, d), |d: DVec3| support3(&cb, d));
                        match gjk(&sa, &sb, scale) {
                            Walk::Apart { distance, a, b } => near.take((s, t), distance, a, b),
                            Walk::Overlap(_) => near.take((s, t), 0.0, ca[0], ca[0]),
                        }
                    }
                }
            }
        }
    }
    near
}

/// The deepest point found of one in the other: how deep, and the points of
/// the first and the second it is between.
struct Deep {
    depth: f64,
    on_a: DVec3,
    on_b: DVec3,
}

impl Deep {
    fn take(&mut self, depth: f64, on_a: DVec3, on_b: DVec3) {
        if depth > self.depth {
            *self = Deep { depth, on_a, on_b };
        }
    }

    fn clearance(&self) -> Clearance {
        Clearance {
            distance: -self.depth,
            on_a: self.on_a,
            on_b: self.on_b,
        }
    }
}

/// How deep `p` (world coordinates) is in a placed mesh, with the point of
/// its surface nearest: none where it is not in it.
fn depth_in(mesh: &Mesh, pose: &Pose, p: DVec3) -> Option<(f64, DVec3)> {
    let local = pose.local(p);
    mesh.contains(local).then(|| {
        let (d, s) = mesh.nearest_on_surface(local);
        (d * pose.scale, pose.world(s))
    })
}

/// The clearance of mesh `a` and shape `b`.
pub(super) fn between(a: &Placed, b: &Placed, scale: f64) -> Clearance {
    let Shape::Mesh(mesh) = a.shape else {
        unreachable!("a mesh first");
    };
    let pose = Pose::of(a);
    match b.shape {
        Shape::Mesh(other) => meshes(mesh, &pose, other, &Pose::of(b), scale),
        _ => with_convex(mesh, &pose, b, scale),
    }
}

/// The clearance of a mesh and a convex shape.
fn with_convex(mesh: &Mesh, pose: &Pose, b: &Placed, scale: f64) -> Clearance {
    let near = near_convex(mesh, pose, b, scale);
    let (box_a, box_b) = (pose.world_box(mesh.bounds().0, mesh.bounds().1), b.bounds());
    let centre = b.centre();
    let first = pose.world(mesh.points[0]);
    let overlapping = !near.crossing.is_empty()
        || (within(box_b, box_a) && mesh.contains(pose.local(centre)))
        || (within(box_a, box_b) && super::point_depth(first, b, scale).is_some());
    if !overlapping {
        return Clearance {
            distance: near.distance,
            on_a: near.on_a,
            on_b: near.on_b,
        };
    }
    let mut deep = Deep {
        depth: 0.0,
        on_a: near.on_a,
        on_b: near.on_b,
    };
    // Points of the shape in the mesh: its centre, and from where the mesh's
    // surface is nearest that, the point of it furthest away; its corners;
    // the point of it furthest behind each triangle it crosses, with the
    // stretches on the way there from its centre.
    let of_b = |p: DVec3, deep: &mut Deep| {
        let found = depth_in(mesh, pose, p);
        if let Some((d, s)) = found {
            deep.take(d, s, p);
        }
        found
    };
    if let Some((_, s)) = of_b(centre, &mut deep) {
        if centre != s {
            of_b(b.whole(centre - s), &mut deep);
        }
    }
    for p in b.corners() {
        of_b(p, &mut deep);
    }
    for &t in &near.crossing {
        let behind = b.whole(-(pose.turn * mesh.normal(t)));
        of_b(behind, &mut deep);
        for (s0, s1) in mesh.inside(pose.local(centre), pose.local(behind)) {
            of_b(centre.lerp(behind, 0.5 * (s0 + s1)), &mut deep);
        }
    }
    // Points of the mesh in the shape: its corners where the two boxes
    // overlap, and the point of each triangle that crosses it nearest its
    // centre.
    let of_a = |q: DVec3, deep: &mut Deep| {
        if let Some((d, s)) = super::point_depth(q, b, scale) {
            deep.take(d, q, s);
        }
    };
    for i in mesh.corners_within(pose, overlap(box_a, box_b)) {
        of_a(pose.world(mesh.points[i]), &mut deep);
    }
    let middle = pose.local(centre);
    for &t in &near.crossing {
        let [p, q, r] = mesh.corners(t);
        of_a(pose.world(nearest_on_triangle(middle, p, q, r)), &mut deep);
    }
    deep.clearance()
}

/// The clearance of two meshes.
fn meshes(a: &Mesh, pa: &Pose, b: &Mesh, pb: &Pose, scale: f64) -> Clearance {
    let near = near_meshes((a, pa), (b, pb), scale);
    let box_a = pa.world_box(a.bounds().0, a.bounds().1);
    let box_b = pb.world_box(b.bounds().0, b.bounds().1);
    let (first_a, first_b) = (pa.world(a.points[0]), pb.world(b.points[0]));
    let b_in_a = within(box_b, box_a) && a.contains(pa.local(first_b));
    let a_in_b = within(box_a, box_b) && b.contains(pb.local(first_a));
    if near.crossing.is_empty() && !b_in_a && !a_in_b {
        return Clearance {
            distance: near.distance,
            on_a: near.on_a,
            on_b: near.on_b,
        };
    }
    let mut deep = Deep {
        depth: 0.0,
        on_a: near.on_a,
        on_b: near.on_b,
    };
    // The corners of each where the two boxes overlap, and the middles of
    // the stretches within the other of the edges of the triangles that
    // cross it.
    let region = overlap(box_a, box_b);
    for i in a.corners_within(pa, region) {
        let q = pa.world(a.points[i]);
        if let Some((d, s)) = depth_in(b, pb, q) {
            deep.take(d, q, s);
        }
    }
    for i in b.corners_within(pb, region) {
        let p = pb.world(b.points[i]);
        if let Some((d, s)) = depth_in(a, pa, p) {
            deep.take(d, s, p);
        }
    }
    let edges = |mesh: &Mesh, triangles: &mut dyn Iterator<Item = usize>| {
        let mut edges: Vec<(usize, usize)> = triangles
            .flat_map(|t| {
                let [i, j, k] = mesh.triangles[t];
                [
                    (i.min(j), i.max(j)),
                    (j.min(k), j.max(k)),
                    (k.min(i), k.max(i)),
                ]
            })
            .collect();
        edges.sort_unstable();
        edges.dedup();
        edges
    };
    let edges_a = edges(a, &mut near.crossing.iter().map(|&(s, _)| s));
    let edges_b = edges(b, &mut near.crossing.iter().map(|&(_, t)| t));
    for (i, j) in edges_a {
        let (p, q) = (pa.world(a.points[i]), pa.world(a.points[j]));
        for (s0, s1) in b.inside(pb.local(p), pb.local(q)) {
            let m = p.lerp(q, 0.5 * (s0 + s1));
            if let Some((d, s)) = depth_in(b, pb, m) {
                deep.take(d, m, s);
            }
        }
    }
    for (i, j) in edges_b {
        let (p, q) = (pb.world(b.points[i]), pb.world(b.points[j]));
        for (s0, s1) in a.inside(pa.local(p), pa.local(q)) {
            let m = p.lerp(q, 0.5 * (s0 + s1));
            if let Some((d, s)) = depth_in(a, pa, m) {
                deep.take(d, s, m);
            }
        }
    }
    deep.clearance()
}
