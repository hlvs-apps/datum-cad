// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Where the triangles of a body run through one another. (Not in OCCT.)
//!
//! Two faces that meet at an edge, or lie close to each other, do not cross, but their triangles may: each is off from its
//! surface by up to the deflection. Such a mesh has places that are inside twice, and no file of it is a solid. Every place
//! where two triangles cross gets nodes on both surfaces, and points on the curve where a side of a triangle is a piece of
//! an edge. The faces around are meshed again, until nothing crosses. The surfaces themselves are apart, so that ends.

use crate::data::{FaceData, ModelData, Parameters, STATUS_FAILURE, STATUS_REUSED};
use crate::edge_discret::insert_points;
use crate::error::Result;
use crate::mesh_algo::MeshAlgo;
use crate::model_healer::fix_face_boundaries;
use occt_bndbase::bvh::{BoxSet, BvhBox3, PairTraverse};
use occt_geom::SurfaceType;
use occt_gp::{precision, Pnt2d, XYZ};
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::ShapeEnum;
use occt_topo::top_exp::Explorer;
use occt_topo::{IndexedMapOfShape, Shape};
use std::collections::{BTreeMap, BTreeSet};

type Corners = [XYZ; 3];

/// Triangles that reach no further than this (mm) through one another touch.
pub const TOUCH: f64 = 5e-5;
/// After so many rounds of new nodes the body itself is taken to run through itself.
const ROUNDS: usize = 12;

fn normal_of(t: &Corners) -> XYZ {
    (t[1] - t[0]).crossed(t[2] - t[0])
}

/// Where two triangles run through one another by more than `touch`: the ends of the line in which they meet.
pub fn crossing(a: &Corners, b: &Corners, touch: f64) -> Option<[XYZ; 2]> {
    let (na, nb) = (normal_of(a), normal_of(b));
    let (la, lb) = (na.modulus(), nb.modulus());
    if !(la > 0.0 && lb > 0.0) {
        return None; // a line: those beside it tell
    }
    // The corners of each lie on both sides of the plane of the other.
    let above = |t: &Corners, from: XYZ, normal: XYZ| t.map(|p| (p - from).dot(normal));
    let is_across = |d: [f64; 3]| d.iter().any(|&d| d < -touch) && d.iter().any(|&d| d > touch);
    let da = above(a, b[0], nb * (1.0 / lb));
    let db = above(b, a[0], na * (1.0 / la));
    if !is_across(da) || !is_across(db) {
        return None;
    }
    let along = na.crossed(nb);
    let length = along.modulus();
    let sine = length / (la * lb);
    if sine.is_nan() || sine <= 0.0 {
        return None;
    }
    // Each covers a stretch of the line in which the two planes meet.
    let along = along * (1.0 / length);
    let mut on = a[0];
    let mut stretch = |t: &Corners, d: [f64; 3]| {
        let mut out = (f64::INFINITY, f64::NEG_INFINITY);
        for k in 0..3 {
            let l = (k + 1) % 3;
            if (d[k] < 0.0) != (d[l] < 0.0) {
                let p = t[k] + (t[l] - t[k]) * (d[k] / (d[k] - d[l]));
                let s = (p - a[0]).dot(along);
                out = (out.0.min(s), out.1.max(s));
                on = p - along * s;
            }
        }
        out
    };
    let ((a0, a1), (b0, b1)) = (stretch(a, da), stretch(b, db));
    let (from, to) = (a0.max(b0), a1.min(b1));
    // (Two ridges that touch crosswise share a stretch too, as short as they are deep in one another.)
    ((to - from) * sine > touch).then(|| [on + along * from, on + along * to])
}

/// Pairs of boxes that meet. `is_same`: of one set, each pair once.
struct Overlaps<'a> {
    sets: [&'a BoxSet<u32>; 2],
    is_same: bool,
    out: Vec<(u32, u32)>,
}

impl PairTraverse for Overlaps<'_> {
    type Metric = ();
    fn look(&mut self, amin: &[f64; 3], amax: &[f64; 3], bmin: &[f64; 3], bmax: &[f64; 3]) -> Option<()> {
        (0..3).all(|k| amin[k] <= bmax[k] && bmin[k] <= amax[k]).then_some(())
    }
    fn accept(&mut self, i: usize, j: usize) -> bool {
        let (a, b) = (*self.sets[0].element(i), *self.sets[1].element(j));
        let meets = !(self.is_same && a >= b) && !self.sets[0].bvh_box(i).is_out(self.sets[1].bvh_box(j));
        if meets {
            // Triangles that lie over one another in thousands give millions of pairs: they count, and for their memory.
            occt_parallel::ticks(16);
            self.out.push((a, b));
        }
        meets
    }
}

fn overlaps(a: &BoxSet<u32>, b: &BoxSet<u32>, is_same: bool) -> Vec<(u32, u32)> {
    let mut found = Overlaps { sets: [a, b], is_same, out: Vec::new() };
    a.select_pairs(b, &mut found);
    found.out.sort_unstable();
    found.out
}

/// The triangles of a face.
#[derive(Default)]
pub struct Sheet {
    pub triangles: Vec<Corners>,
    /// The body to which it belongs. Triangles of two bodies are not held against each other.
    pub body: u32,
    /// Whether its triangles may cross one another. Those on a plane, a cylinder, a cone, a ball or a ring do not.
    pub may_curl: bool,
    /// Two sheets that are not asked for are not held against each other.
    pub is_asked: bool,
}

/// Two triangles that cross, each by the number of its sheet and its own there, and the ends of the line in which they do.
pub type Cross = ([(usize, usize); 2], [XYZ; 2]);

/// The pairs of triangles that cross by more than `touch`, in their order.
pub fn crossings(sheets: &[Sheet], touch: f64, in_parallel: bool) -> Vec<Cross> {
    let all_places = |t: &[Corners]| {
        let mut b = BvhBox3::invalid();
        t.iter().flatten().for_each(|p| b.combine(&BvhBox3::from_minmax([p.x(), p.y(), p.z()], [p.x(), p.y(), p.z()])));
        b
    };
    let set_of = |boxes: &mut dyn Iterator<Item = BvhBox3>| {
        let mut set = BoxSet::with_capacity(boxes.size_hint().0);
        boxes.enumerate().for_each(|(i, b)| set.add(i as u32, b));
        set.build();
        set
    };
    let around = set_of(&mut sheets.iter().map(|s| all_places(&s.triangles)));
    let mut pairs = overlaps(&around, &around, true);
    pairs.extend((0..sheets.len()).filter(|&i| sheets[i].may_curl).map(|i| (i as u32, i as u32)));
    pairs.retain(|&(a, b)| {
        let (a, b) = (&sheets[a as usize], &sheets[b as usize]);
        a.body == b.body && (a.is_asked || b.is_asked)
    });
    pairs.sort_unstable();
    let mut trees: Vec<Option<BoxSet<u32>>> = vec![None; sheets.len()];
    let mut is_used = vec![false; sheets.len()];
    pairs.iter().for_each(|&(a, b)| (is_used[a as usize], is_used[b as usize]) = (true, true));
    occt_parallel::map_mut(in_parallel, false, &mut trees, &mut (), || (), |_, i, tree| {
        *tree = is_used[i].then(|| set_of(&mut sheets[i].triangles.iter().map(|t| all_places(&[*t]))));
    });
    let found = occt_parallel::map_mut(in_parallel, false, &mut pairs, &mut (), || (), |_, _, &mut (a, b)| {
        let (a, b) = (a as usize, b as usize);
        let (Some(first), Some(second)) = (&trees[a], &trees[b]) else { return Vec::new() };
        let cross = |(i, j): (u32, u32)| {
            occt_parallel::ticks(4);
            let (i, j) = (i as usize, j as usize);
            crossing(&sheets[a].triangles[i], &sheets[b].triangles[j], touch).map(|line| ([(a, i), (b, j)], line))
        };
        overlaps(first, second, a == b).into_iter().filter_map(cross).collect()
    });
    found.into_iter().flatten().collect()
}

/// By face of the model the number of the solid that it is in. A face outside of solids counts to its shell.
fn bodies_of(model: &ModelData) -> Vec<u32> {
    let mut bodies: Vec<Shape> = Explorer::find(&model.shape, ShapeEnum::Solid).collect();
    bodies.extend(Explorer::new(&model.shape, ShapeEnum::Shell, ShapeEnum::Solid));
    let mut faces = IndexedMapOfShape::new();
    let mut body = Vec::new();
    for (i, b) in bodies.iter().enumerate() {
        for f in Explorer::find(b, ShapeEnum::Face) {
            faces.add(&f);
            body.resize(faces.extent(), i as u32);
        }
    }
    let nb = bodies.len();
    let of = |(i, f): (usize, &FaceData)| match faces.find_index(f.face.as_shape()) {
        0 => (nb + i) as u32,
        at => body[at - 1],
    };
    model.faces.iter().enumerate().map(of).collect()
}

/// The triangles of all faces of a model.
fn sheets_of(model: &ModelData, bodies: &[u32], asked: &BTreeSet<usize>) -> Vec<Sheet> {
    let sheet = |(i, f): (usize, &FaceData)| {
        let mut sheet = Sheet { body: bodies[i], is_asked: asked.contains(&i), ..Sheet::default() };
        let (Some(t), location) = bt::triangulation(&f.face) else { return sheet };
        use SurfaceType::{Cone, Cylinder, Plane, Sphere, Torus};
        sheet.may_curl = f.surface.as_ref().is_some_and(|s| !matches!(s.get_type(), Plane | Cylinder | Cone | Sphere | Torus));
        let t = t.read();
        let is_moved = !location.is_identity();
        let place = |n: usize| {
            let mut p = t.nodes[n - 1];
            if is_moved {
                p.transform(location.transformation());
            }
            p.xyz()
        };
        sheet.triangles = t.triangles.iter().map(|three| three.map(place)).collect();
        sheet
    };
    model.faces.iter().enumerate().map(sheet).collect()
}

/// By face and node there: the pieces of edges that end in it, each by the edge and the number of its first point.
type Links = BTreeMap<(usize, usize), Vec<(usize, usize)>>;

/// What is to be done to a body whose triangles cross: places inside of faces, and places on edges, by the number of the
/// point before them and the part of the way to the next one.
#[derive(Default)]
struct Wanted {
    nodes: BTreeMap<usize, Vec<Pnt2d>>,
    points: BTreeMap<usize, Vec<(usize, f64)>>,
}

/// The part of the way from `a` to `b` at which `p` is nearest, and how far away that is.
fn place_between(p: XYZ, a: XYZ, b: XYZ) -> (f64, f64) {
    let ab = b - a;
    let part = ((p - a).dot(ab) / ab.dot(ab)).clamp(0.0, 1.0);
    (part, (a + ab * part - p).modulus())
}

impl Wanted {
    /// `p`, a place in a triangle where another one crosses it, is to be a node.
    fn add(&mut self, p: XYZ, (face_idx, triangle): (usize, usize), corners: &Corners, model: &ModelData, links: &Links) -> Result<()> {
        let face = &model.faces[face_idx];
        let (Some(surface), Some(t)) = (&face.surface, bt::triangulation(&face.face).0) else { return Ok(()) };
        let t = t.read();
        let nodes = t.triangles[triangle];
        // Beside an edge it is the polygon there that is off. (A node of the face may even lie between that and the curve, on
        // the wrong side of the edge.)
        for &(edge, at) in nodes.iter().filter_map(|&n| links.get(&(face_idx, n))).flatten() {
            let points = &model.edges[edge].curve.points;
            let (part, away) = place_between(p, points[at].xyz(), points[at + 1].xyz());
            if away < 0.1 * points[at].distance(&points[at + 1]) {
                self.points.entry(edge).or_default().push((at, part.clamp(0.1, 0.9)));
                return Ok(());
            }
        }
        if t.uv_nodes.len() < t.nodes.len() {
            return Ok(());
        }
        // The place in the triangle by the parts of its area.
        let normal = normal_of(corners);
        let area = normal.dot(normal);
        let parts = [0, 1, 2].map(|k: usize| (corners[(k + 2) % 3] - corners[(k + 1) % 3]).crossed(p - corners[(k + 1) % 3]).dot(normal) / area);
        let uv = parts.iter().zip(nodes).fold((0.0, 0.0), |s, (w, n)| (s.0 + w * t.uv_nodes[n - 1].x(), s.1 + w * t.uv_nodes[n - 1].y()));
        // On a plane, and along the straight lines of a surface, a node is no use.
        if (surface.adaptor().d0(uv.0, uv.1)?.xyz() - p).modulus() > 0.1 * TOUCH {
            self.nodes.entry(face_idx).or_default().push(Pnt2d::new(uv.0, uv.1));
        }
        Ok(())
    }
}

/// Gives the places where triangles of one body cross nodes on their surfaces, and meshes those faces again, until none
/// does. `false`: some still do.
pub fn uncross_faces(model: &mut ModelData, given: &Parameters) -> Result<bool> {
    let params = Parameters { min_size: precision::confusion(), ..given.clone() };
    let topo_faces = model.topo_faces();
    let bodies = bodies_of(model);
    let mut changed: BTreeSet<usize> = (0..model.faces.len()).collect();
    for _ in 0..ROUNDS {
        let sheets = sheets_of(model, &bodies, &changed);
        let found = crossings(&sheets, TOUCH, given.in_parallel);
        if found.is_empty() {
            return Ok(true);
        }
        let mut links = Links::new();
        for (e, edge) in model.edges.iter().enumerate().filter(|(_, e)| !e.degenerated) {
            for side in &edge.pcurves {
                for (at, w) in side.indices.windows(2).enumerate() {
                    w.iter().for_each(|&n| links.entry((side.face_idx, n)).or_default().push((e, at)));
                }
            }
        }
        let mut wanted = Wanted::default();
        for (both, line) in &found {
            for (p, (face, triangle)) in line.iter().flat_map(|&p| both.map(|t| (p, t))) {
                wanted.add(p, (face, triangle), &sheets[face].triangles[triangle], model, &links)?;
            }
        }
        changed.clear();
        for (edge, places) in wanted.points {
            if insert_points(&mut model.edges[edge], &places, &topo_faces)? {
                changed.extend(model.edges[edge].pcurves.iter().map(|p| p.face_idx));
            }
        }
        for (face, places) in wanted.nodes {
            model.faces[face].extra_nodes.extend(places);
            changed.insert(face);
        }
        changed.retain(|&f| !model.faces[f].is_set(STATUS_FAILURE | STATUS_REUSED));
        if changed.is_empty() {
            return Ok(false);
        }
        let ModelData { faces, edges, .. } = &mut *model;
        for &f in &changed {
            fix_face_boundaries(&mut faces[f], f, edges, &params)?;
        }
        let shared: &[crate::data::EdgeData] = edges;
        let found = occt_parallel::map_mut(given.in_parallel, true, faces, &mut (), || (), |_, i, face| {
            let surface = face.surface.as_ref().filter(|_| changed.contains(&i))?;
            Some(MeshAlgo::get_algo(surface.get_type(), given).perform(face, i, shared, given))
        });
        for (face, meshed) in faces.iter_mut().zip(found) {
            if let Some(meshed) = meshed {
                meshed.store(face, edges);
            }
        }
    }
    Ok(false)
}
