//! Surfaces for bodies that a STEP file holds as triangles only.
//!
//! The faces of such a body have neither a surface nor an edge. Booleans, distances, rays, fillets and moves work on
//! surfaces and edges, and pass over these faces without a word. But nothing about the body is unknown: its triangles
//! are exact, each a plane face. So it gets those where the file is read, and is a body like any other from there on.
//!
//! What the file calls a solid stays one where its triangles close, bound something and do not run through each other.
//! Else its faces are a surface without a solid, as an STL is, and the body is noted as lost: who asks for the solids
//! of a file gets an error that names it.

use std::collections::{BTreeMap, HashMap};

use occt_brepbuilder::make_shape_on_mesh;
use occt_gp::{Pnt, XYZ};
use occt_parallel::work;
use occt_shapeupgrade::UnifySameDomain;
use occt_step::for_datum::products_of;
use occt_step::step_control::WorkSession;
use occt_step::StepError;
use occt_topo::brep::tool;
use occt_topo::poly::Triangulation;
use occt_topo::top_exp::{map_shapes, map_shapes_and_ancestors, vertices};
use occt_topo::topods::Iterator as Children;
use occt_topo::{
    Builder, Edge, Explorer, Face, IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape,
    IndexedMapOfShape, Location, Orientation, Shape, ShapeEnum,
};

use crate::brep::is_valid;
use crate::error::{fail, Answer};
use crate::history::faces_of;
use crate::nested::{ClosedMesh, Stand, Triangle};
use crate::volumes::area_of;

/// Corners no further apart than this (mm) are one: each face of the file has a list of its own.
const SAME_CORNER: f64 = 1e-6;

const NOTHING: &str = "it has no triangle larger than 1e-6 mm";
const NO_THICKNESS: &str = "a part of it has no thickness";
const MIXED: &str = "some of its faces have a surface, and some only triangles";

/// Gives what one file holds its surfaces. The copies of a body stay copies of one body.
#[derive(Default)]
pub(crate) struct Facets {
    lost: Vec<Lost>,
    /// By the body as it was read, without its place.
    made: IndexedDataMapOfShape<Shape>,
}

/// A body, as it was read, of which nothing is left, or a solid that is none any more, and why.
struct Lost {
    body: Shape,
    why: &'static str,
    gone: bool,
}

fn faces_in(s: &Shape) -> Vec<Face> {
    let faces = Explorer::find(s, ShapeEnum::Face);
    faces.map(Face::from_shape_unchecked).collect()
}

fn lacks_surface(face: &Face) -> bool {
    !tool::is_geometric_face(face)
}

/// Whether some face of `s` has no surface.
fn lacks_some(s: &Shape) -> bool {
    faces_in(s).iter().any(lacks_surface)
}

/// Whether `s` is less than a solid: a shell, a face.
fn is_loose(s: &Shape) -> bool {
    s.shape_type() > ShapeEnum::Solid
}

fn new_group() -> Shape {
    Builder.make_compound().into()
}

impl Facets {
    /// `read` with plane faces in the place of every face that has triangles and no surface. A shape without such a
    /// face is returned as it is.
    pub(crate) fn of(&mut self, read: &Shape) -> Answer<Shape> {
        if read.is_null() || !lacks_some(read) {
            return Ok(read.clone());
        }
        let own = (read.located(Location::default())).oriented(Orientation::Forward);
        let made = match self.made.seek(&own) {
            Some(made) => made.clone(),
            None => {
                let made = self.made_of(&own)?;
                self.made.add(&own, made.clone());
                made
            }
        };
        Ok((made.located(read.location().clone())).oriented(read.orientation()))
    }

    fn made_of(&mut self, own: &Shape) -> Answer<Shape> {
        if own.shape_type() == ShapeEnum::Solid {
            return self.with_surfaces(own);
        }
        // Each solid and group on its own; faces that stand loose beside them may close together.
        let (group, loose) = (new_group(), new_group());
        let parts = if is_loose(own) {
            vec![own.clone()]
        } else {
            Children::of(own).collect()
        };
        for part in parts {
            work::tick();
            if is_loose(&part) && lacks_some(&part) {
                Builder.add(&loose, &part)?;
            } else {
                Builder.add(&group, &self.of(&part)?)?;
            }
        }
        if loose.nb_children() > 0 {
            Builder.add(&group, &self.with_surfaces(&loose)?)?;
        }
        Ok(group)
    }

    /// `body`, a solid or a group of loose surfaces, with surfaces.
    fn with_surfaces(&mut self, body: &Shape) -> Answer<Shape> {
        let faces = new_group();
        for face in faces_in(body).iter().filter(|f| !lacks_surface(f)) {
            work::tick();
            Builder.add(&faces, face)?;
        }
        let mut mesh = Mesh::default();
        let mut lose = |body: &Shape, why, gone| {
            let body = body.clone();
            self.lost.push(Lost { body, why, gone });
        };
        let is_solid = body.shape_type() == ShapeEnum::Solid;
        if is_solid {
            if !mesh.add(body)? {
                lose(body, NOTHING, true);
                return Ok(faces);
            }
            let solid = if faces.nb_children() == 0 {
                solid_of(&mesh)?
            } else {
                Err(MIXED)
            };
            match solid {
                Ok(solid) => return Ok(solid),
                Err(why) => lose(body, why, false),
            }
        } else {
            for part in Children::of(body) {
                work::tick();
                if !mesh.add(&part)? {
                    lose(&part, NOTHING, true);
                }
            }
        }
        if !mesh.triangles.is_empty() {
            // (A closed surface that the file calls one stays closed, but for one with a front and a back.)
            let once = without_backs(&mesh.triangles);
            if is_solid || once.len() < mesh.triangles.len() {
                mesh = mesh.apart(&once);
            }
            if let Some(flat) = mesh.plane_faces(&mesh.triangles)? {
                for face in Children::of(&flat) {
                    work::tick();
                    Builder.add(&faces, &face)?;
                }
            }
        }
        Ok(faces)
    }

    /// An error where a body in `read` is among those that were lost: with `gone`, only where nothing is left of it.
    /// It starts with `code` and names the product.
    pub(crate) fn require(
        &self,
        read: &Shape,
        ws: &WorkSession,
        gone: bool,
        code: &str,
    ) -> occt_step::Result<()> {
        for lost in self.lost.iter().filter(|lost| lost.gone || !gone) {
            work::tick();
            if Explorer::find(read, lost.body.shape_type()).any(|s| s.is_partner(&lost.body)) {
                let of = products_of(std::slice::from_ref(&lost.body), ws).concat();
                let is = if lost.gone { "nothing" } else { "no solid" };
                let why = lost.why;
                return Err(StepError::raised(format!(
                    "{code}the body of {of} is {is}: {why}"
                )));
            }
        }
        Ok(())
    }
}

/// Triangles by their corners, counterclockwise seen from outside, each corner once.
#[derive(Default)]
struct Mesh {
    corners: Vec<XYZ>,
    triangles: Vec<Triangle>,
    /// The corners in each cell of 0.001 mm. (Asked for single cells only.)
    by_cell: HashMap<[i64; 3], Vec<usize>>,
}

fn cell(x: f64) -> i64 {
    (x * 1e3).floor() as i64
}

impl Mesh {
    /// The place of a corner in the list.
    fn corner(&mut self, p: XYZ) -> Answer<usize> {
        let at = [p.x(), p.y(), p.z()];
        if !at.iter().all(|x| x.abs() < 9e15) {
            fail!(whole "a corner of a triangle has a coordinate that is no place");
        }
        // One near the border of its cell may have been put into the next.
        let near = at.map(|x| [cell(x - SAME_CORNER), cell(x + SAME_CORNER)]);
        for k in 0..8 {
            let there = self
                .by_cell
                .get(&[near[0][k & 1], near[1][(k >> 1) & 1], near[2][k >> 2]]);
            let same = |i: &&usize| (self.corners[**i] - p).modulus() <= SAME_CORNER;
            if let Some(known) = there.and_then(|there| there.iter().find(same)) {
                return Ok(*known);
            }
        }
        self.corners.push(p);
        let place = self.corners.len() - 1;
        self.by_cell.entry(at.map(cell)).or_default().push(place);
        Ok(place)
    }

    /// Adds the triangles of the faces of `body` that have no surface. False where that body has neither a triangle
    /// nor a surface.
    fn add(&mut self, body: &Shape) -> Answer<bool> {
        let before = self.triangles.len();
        let mut has_surface = false;
        for face in faces_in(body) {
            work::tick();
            let (own, at) = tool::triangulation(&face);
            has_surface |= !lacks_surface(&face);
            let Some(own) = own.filter(|_| lacks_surface(&face)) else {
                continue;
            };
            let (own, place) = (own.read(), at.transformation());
            let corners = own
                .nodes
                .iter()
                .map(|p| self.corner(p.transformed(place).xyz()));
            let corners = corners.collect::<Answer<Vec<_>>>()?;
            let turned = (face.orientation() == Orientation::Reversed) != place.is_negative();
            for &[a, b, c] in &own.triangles {
                work::tick();
                let nodes = if turned { [a, c, b] } else { [a, b, c] };
                let Some(&[Some(a), Some(b), Some(c)]) =
                    Some(&nodes.map(|n| corners.get(n.wrapping_sub(1)).copied()))
                else {
                    fail!(whole "a triangle has a corner that is not there");
                };
                if a != b && b != c && c != a {
                    self.triangles.push([a, b, c]);
                }
            }
        }
        Ok(self.triangles.len() > before || has_surface)
    }

    /// `triangles` as plane faces that share their edges and corners. `None`: there are none.
    fn plane_faces(&self, triangles: &[Triangle]) -> Answer<Option<Shape>> {
        let mut number = vec![0; self.corners.len()];
        let mut one = Triangulation::default();
        for t in triangles {
            work::tick();
            for &i in t {
                work::tick();
                if number[i] == 0 {
                    one.nodes.push(Pnt::from_xyz(self.corners[i]));
                    number[i] = one.nodes.len();
                }
            }
            one.triangles.push(t.map(|i| number[i]));
        }
        Ok(make_shape_on_mesh(&one)?.map(Into::into))
    }

    /// `triangles` with corners of their own, so that no two of their faces share an edge. What is no solid must not
    /// look like the closed surface of one, or whoever measures it finds a volume.
    fn apart(&self, triangles: &[Triangle]) -> Mesh {
        let corners: Vec<XYZ> = triangles
            .iter()
            .flatten()
            .map(|&i| self.corners[i])
            .collect();
        Mesh {
            triangles: (0..triangles.len())
                .map(|k| [3 * k, 3 * k + 1, 3 * k + 2])
                .collect(),
            corners,
            by_cell: HashMap::new(),
        }
    }
}

/// `triangles` with one of the two where one lies back to back with another. Nothing is between them: that is how a
/// sheet is written, a label or a membrane, with a front and a back.
fn without_backs(triangles: &[Triangle]) -> Vec<Triangle> {
    let mut open: BTreeMap<Triangle, usize> = BTreeMap::new();
    let mut out = Vec::new();
    for triangle in triangles {
        work::tick();
        let first = (0..3).min_by_key(|&k| triangle[k]).unwrap_or(0);
        let [a, b, c] = [0, 1, 2].map(|k| triangle[(first + k) % 3]);
        match open.get_mut(&[a, c, b]).filter(|n| **n > 0) {
            Some(front) => *front -= 1,
            None => {
                *open.entry([a, b, c]).or_default() += 1;
                out.push(*triangle);
            }
        }
    }
    out
}

/// The closed surfaces that the triangles make up, each as its triangles, in the order of their first ones. None unless
/// every edge has a triangle on each side, turned the same way round.
fn skins_of(triangles: &[Triangle]) -> Vec<Vec<Triangle>> {
    // Each side of a triangle: its ends, the lower one first, the triangle, and whether it runs upwards.
    let mut sides: Vec<([usize; 2], usize, bool)> = Vec::new();
    for (i, t) in triangles.iter().enumerate() {
        work::tick();
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            sides.push(([a.min(b), a.max(b)], i, a < b));
        }
    }
    sides.sort();
    let mut joined: Vec<usize> = (0..triangles.len()).collect();
    fn first(joined: &mut [usize], mut i: usize) -> usize {
        while joined[i] != i {
            work::tick();
            joined[i] = joined[joined[i]];
            i = joined[i];
        }
        i
    }
    for at_edge in sides.chunk_by(|a, b| a.0 == b.0) {
        work::tick();
        let [(_, a, up), (_, b, down)] = *at_edge else {
            return Vec::new();
        };
        if up == down {
            return Vec::new();
        }
        let (a, b) = (first(&mut joined, a), first(&mut joined, b));
        joined[a.max(b)] = a.min(b);
    }
    let mut skins: BTreeMap<usize, Vec<Triangle>> = BTreeMap::new();
    for (i, t) in triangles.iter().enumerate() {
        work::tick();
        // (The first triangle of a surface names it, so they come in the order of these.)
        skins.entry(first(&mut joined, i)).or_default().push(*t);
    }
    skins.into_values().collect()
}

/// The solid that the triangles of `mesh` bound, with its hollows; several where they are apart. Or why there is none.
fn solid_of(mesh: &Mesh) -> Answer<std::result::Result<Shape, &'static str>> {
    // (Also the tip of an edge as sharp as a knife: without it the solid would end too early.)
    if without_backs(&mesh.triangles).len() < mesh.triangles.len() {
        return Ok(Err(NO_THICKNESS));
    }
    let skins = skins_of(&mesh.triangles);
    if skins.is_empty() {
        return Ok(Err("its triangles do not close"));
    }
    let mut closed = Vec::new();
    for skin in &skins {
        work::tick();
        let one = ClosedMesh::new(&mesh.corners, skin);
        if one.is_flat() {
            return Ok(Err(NO_THICKNESS));
        }
        if one.runs_through_itself() {
            return Ok(Err("one of its surfaces runs through itself"));
        }
        closed.push(one);
    }
    // (Or the file has all its triangles the wrong way round.)
    let sum: f64 = closed.iter().map(ClosedMesh::volume).sum();
    let out = if sum < 0.0 { -1.0 } else { 1.0 };
    let is_hollow = |k: usize| out * closed[k].volume() < 0.0;
    // The smallest surface around each one.
    let mut around: Vec<Option<usize>> = vec![None; skins.len()];
    let size = |k: usize| closed[k].volume().abs();
    for k in 0..skins.len() {
        work::tick();
        for o in k + 1..skins.len() {
            work::tick();
            let (stand, touching) = closed[k].to(&closed[o]);
            let inner = match stand {
                Stand::Unclear => return Ok(Err("two of its surfaces run through one another")),
                Stand::Apart => None,
                Stand::Inside => Some((k, o)),
                Stand::Around => Some((o, k)),
            };
            if let Some((inner, outer)) = inner {
                if around[inner].is_none_or(|known| size(outer) < size(known)) {
                    around[inner] = Some(outer);
                }
            }
            // There is no wall between a hollow and what it touches. (A body that stands in one may do so.)
            let body = inner.is_some_and(|(inner, _)| !is_hollow(inner));
            if touching && (is_hollow(k) || is_hollow(o)) && !body {
                return Ok(Err(NO_THICKNESS));
            }
        }
    }
    let mut solids: Vec<Option<Shape>> = vec![None; skins.len()];
    for hollows in [false, true] {
        for (k, skin) in skins
            .iter()
            .enumerate()
            .filter(|(k, _)| is_hollow(*k) == hollows)
        {
            let turn = |&[a, b, c]: &Triangle| if out < 0.0 { [a, c, b] } else { [a, b, c] };
            let skin: Vec<Triangle> = skin.iter().map(turn).collect();
            let within = if hollows { around[k] } else { Some(k) };
            let faces = mesh.plane_faces(&skin)?.unwrap_or_default();
            if faces.nb_children() != skin.len() {
                return Ok(Err("one of its triangles has its corners in a line"));
            }
            let shell: Shape = Builder.make_shell().into();
            for face in Children::of(&faces) {
                work::tick();
                Builder.add(&shell, &face)?;
            }
            shell.set_closed(true);
            if !hollows {
                solids[k] = Some(Builder.make_solid().into());
            }
            let Some(solid) = within.and_then(|k| solids[k].as_ref()) else {
                return Ok(Err(
                    "one of its surfaces faces inwards and is no hollow in it",
                ));
            };
            Builder.add(solid, &shell)?;
        }
    }
    let solids = solids.iter().flatten().map(without_seams);
    let mut solids = solids.collect::<Answer<Vec<_>>>()?;
    if solids.len() == 1 {
        return Ok(Ok(solids.remove(0)));
    }
    let all = new_group();
    for solid in &solids {
        work::tick();
        Builder.add(&all, solid)?;
    }
    Ok(Ok(all))
}

/// `solid` with one plane face where several lie side by side in one plane: a flat wall is one face again, without
/// edges across it. `solid` itself where a face is not what it was made of.
pub(crate) fn without_seams(solid: &Shape) -> Answer<Shape> {
    let mut unify = UnifySameDomain::from_shape(solid.clone(), true, true, false);
    if unify.build().is_err() {
        // (The same body, with more faces.)
        return Ok(solid.clone());
    }
    let merged = unify.shape();
    let after = faces_of(merged);
    // What each new face was made of.
    let mut parts: Vec<Vec<Face>> = vec![Vec::new(); after.extent()];
    for face in faces_in(solid) {
        work::tick();
        let now = unify.history().modified(&face);
        let place = after
            .find_index(now.first().unwrap_or(&face))
            .checked_sub(1);
        match place {
            Some(k) if now.len() < 2 => parts[k].push(face),
            _ => return Ok(solid.clone()),
        }
    }
    for (face, parts) in after.iter().zip(&parts) {
        work::tick();
        if parts.is_empty() || (parts.len() > 1 && !is_together(face, parts)?) {
            return Ok(solid.clone());
        }
    }
    Ok(merged.clone())
}

/// Whether `merged` is what the plane `faces` are together.
fn is_together(merged: &Shape, faces: &[Face]) -> Answer<bool> {
    let all = new_group();
    for face in faces {
        work::tick();
        Builder.add(&all, face)?;
    }
    let (was, is) = (area_of(&all)?, area_of(merged)?);
    if (is - was).abs() > 1e-9 * was {
        return Ok(false);
    }
    // The check of the kernel compares each edge with every other: of a wall with 1600 holes that takes long. There, an
    // outline that is lost or crosses another shows in their number and in the area.
    const MANY: usize = 1000;
    let mut edges = IndexedMapOfShape::new();
    map_shapes(merged, ShapeEnum::Edge, &mut edges);
    if edges.extent() > MANY {
        return Ok(outlines_of(&all) == Some(Explorer::find(merged, ShapeEnum::Wire).count()));
    }
    is_valid(merged)
}

/// How many outlines the edges make up that only one of `faces` has. Nothing where two of them meet in a corner.
fn outlines_of(faces: &Shape) -> Option<usize> {
    let mut edges = IndexedDataMapOfShapeListOfShape::new();
    map_shapes_and_ancestors(faces, ShapeEnum::Edge, ShapeEnum::Face, &mut edges);
    // From each corner of an outline to those beside it.
    let mut corners = IndexedMapOfShape::new();
    let mut beside: Vec<Vec<usize>> = Vec::new();
    for (edge, _) in edges.iter().filter(|(_, faces)| faces.len() == 1) {
        work::tick();
        let ends = vertices(&Edge::from_shape_unchecked(edge.clone()), false);
        let (from, to) = (corners.add(&ends.0) - 1, corners.add(&ends.1) - 1);
        beside.resize_with(corners.extent(), Vec::new);
        beside[from].push(to);
        beside[to].push(from);
    }
    let mut seen = vec![false; beside.len()];
    let mut outlines = 0;
    for first in 0..beside.len() {
        work::tick();
        if seen[first] {
            continue;
        }
        outlines += 1;
        let mut at = Some(first);
        while let Some(k) = at {
            work::tick();
            seen[k] = true;
            let [one, other] = *beside[k] else {
                return None;
            };
            at = [one, other].into_iter().find(|&next| !seen[next]);
        }
    }
    Some(outlines)
}
