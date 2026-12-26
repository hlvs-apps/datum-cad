//! What the measurements of pairs know of a shape, kept from one question to the next: a collision check asks about the
//! same parts thousands of times, in other places.
//!
//! All of it follows from the shape alone, and none of it depends on what was asked before. So an answer is the same
//! whether the shape was known or not.

use std::f64::consts::PI;
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use occt_bndbase::BndBox;
use occt_brepbuilder::MakeVertex;
use occt_brepextrema::nearest::{nearest, Body};
use occt_classify::brep_class3d::SolidClassifier;
use occt_classify::curves_face::CurvesFaceIntersector;
use occt_gp::{precision, Ax2, Dir, Lin, Pnt, Trsf};
use occt_parallel::work;
use occt_topo::brep::tool::pnt;
use occt_topo::topods::Iterator as Children;
use occt_topo::{Explorer, Face, IndexedMapOfShape, Location, Shape, ShapeEnum, State, Vertex};

use crate::booleans::compound_of;
use crate::bounds::wide_box;
use crate::error::{fail, Answer};
use crate::integral::Integral;
use crate::skins::{bodies_of, Why, OPEN};
use crate::volumes::{centre_of, measured_volume_of};

/// A shape where it was made: without the place it is moved to.
pub(crate) struct Operand {
    shape: Shape,
    /// Its corners, edges and faces, to measure distances from.
    pub body: Body,
    /// A corner of every shell of its solids, and of whatever else no solid holds.
    corners: Vec<Pnt>,
    /// The bodies it is made of, where the faces outside of solids may not overlap one another.
    pieces: OnceLock<Arc<Vec<Piece>>>,
    /// Which points lie in it, if it is a solid.
    side: Mutex<Option<SolidClassifier>>,
    volume: OnceLock<Integral>,
    middles: OnceLock<Vec<Pnt>>,
    /// Its faces, to cross them with rays, once one was asked for.
    faces: Mutex<Vec<RayFace>>,
}

struct RayFace {
    around: BndBox,
    face: CurvesFaceIntersector,
}

/// One of the bodies that a shape is made of.
#[derive(Clone)]
pub(crate) struct Piece {
    /// Where it lies in the shape: the numbers of the children on the way to it. The bodies of one mesh have the same.
    pub path: Vec<usize>,
    /// That, and for the bodies of one mesh a number of their own, past those of the other children.
    pub own_path: Vec<usize>,
    /// The solid, or the faces that bound none and why.
    pub body: std::result::Result<Placed, (Placed, Why)>,
}

impl Piece {
    /// What it is made of, a body or not.
    pub fn shape(&self) -> &Placed {
        match &self.body {
            Ok(solid) | Err((solid, _)) => solid,
        }
    }

    /// Its solid. An error where there is none, for `what` cannot be measured then.
    pub fn solid(&self, what: &str) -> Answer<&Placed> {
        match &self.body {
            Ok(solid) => Ok(solid),
            Err((_, why)) => {
                let path: Vec<String> = self.path.iter().map(|k| (k + 1).to_string()).collect();
                let place = if path.is_empty() {
                    String::new()
                } else {
                    format!(" at compound path {}", path.join("."))
                };
                fail!(whole "{what}: the non-solid member{place} is {why}, so what it shares with another body cannot be measured")
            }
        }
    }
}

/// A shape and where it stands.
#[derive(Clone)]
pub(crate) struct Placed {
    pub shape: Shape,
    pub known: Arc<Operand>,
    place: Location,
}

/// How far (mm) a point may be off a face to lie on it.
const ON_A_FACE: f64 = 1e-7;

/// So often a ray that touches a face is asked again beside it, each time in another direction.
const MOST_SHIFTS: u32 = 6;
const GOLDEN: f64 = 2.399_963_229_728_653;

impl Operand {
    fn new(shape: Shape) -> Answer<Operand> {
        let mut corners = Vec::new();
        add_corners(&shape, &mut corners);
        Ok(Operand {
            body: Body::new(&shape)?,
            pieces: OnceLock::new(),
            side: Mutex::new(None),
            corners,
            volume: OnceLock::new(),
            middles: OnceLock::new(),
            faces: Mutex::new(Vec::new()),
            shape,
        })
    }

    /// Its volume (mm³).
    pub fn volume(&self) -> Answer<Integral> {
        if let Some(volume) = self.volume.get() {
            return Ok(*volume);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let volume = measured_volume_of(&self.shape)?;
        Ok(*self.volume.get_or_init(|| volume))
    }

    /// How far along `line` it crosses a face, in order; an edge may be told once for each of its faces. A line that
    /// touches a free face or runs along it is asked again a little beside it, at all faces, so that it leaves
    /// what it enters. Of two opposite sides the one counts on which it crosses less: what it only touches is no crossing.
    fn crossings(&self, line: &Lin) -> Answer<Vec<f64>> {
        let mut faces = self.faces.lock().unwrap_or_else(PoisonError::into_inner);
        if faces.is_empty() {
            let _aside = occt_parallel::work::Aside::begin();
            for face in Explorer::find(&self.shape, ShapeEnum::Face) {
                work::tick();
                let mut around = BndBox::default();
                occt_bnd::brep_bnd_lib::add(&face, &mut around, false)?;
                let face = Face::from_shape_unchecked(face);
                faces.push(RayFace {
                    around,
                    face: CurvesFaceIntersector::new(&face, ON_A_FACE)?,
                });
            }
        }
        let (from, way) = (*line.location(), *line.direction());
        let frame = Ax2::from_pnt_dir(from, way);
        let beside = |far: f64, angle: f64| {
            let (sin, cos) = angle.sin_cos();
            let (x, y) = (frame.x_direction(), frame.y_direction());
            let shifted = |p: f64, x: f64, y: f64| p + far * (cos * x + sin * y);
            let from = Pnt::new(
                shifted(from.x(), x.x(), y.x()),
                shifted(from.y(), x.y(), y.y()),
                shifted(from.z(), x.z(), y.z()),
            );
            Lin::from_pnt_dir(from, way)
        };
        let mut far = 0.0;
        for turn in 0..=MOST_SHIFTS {
            work::tick();
            let angle = GOLDEN * f64::from(turn);
            match hits_of(&mut faces, &beside(far, angle))? {
                Err(aside) => far = aside.max(1.5 * far),
                Ok(hits) if far == 0.0 => return Ok(hits),
                Ok(hits) => {
                    let opposite = hits_of(&mut faces, &beside(far, angle + PI))?;
                    return Ok(match opposite {
                        Ok(fewer) if fewer.len() < hits.len() => fewer,
                        _ => hits,
                    });
                }
            }
        }
        fail!("a ray runs along a free-form face, and where it crosses it cannot be told");
    }

    /// Points deep in this solid: its centre of mass, or where that is not inside the middle of a stretch of a line
    /// through it.
    pub fn middles(&self) -> Answer<Vec<Pnt>> {
        if let Some(middles) = self.middles.get() {
            return Ok(middles.clone());
        }
        let _aside = occt_parallel::work::Aside::begin();
        let centre = Pnt::from_xyz(centre_of(&self.shape)?);
        let mut middles = vec![centre];
        if self.room_around(&centre)? <= 0.0 {
            middles.clear();
            for way in [(1.0, 0.3, 0.2), (-0.2, 1.0, 0.3), (0.3, -0.2, 1.0)] {
                let far = 1e4;
                let way = Dir::new(way.0, way.1, way.2)?;
                let from = Pnt::new(
                    centre.x() - far * way.x(),
                    centre.y() - far * way.y(),
                    centre.z() - far * way.z(),
                );
                let hits = self
                    .crossings(&Lin::from_pnt_dir(from, way))
                    .unwrap_or_default();
                for between in hits.windows(2) {
                    work::tick();
                    let at = 0.5 * (between[0] + between[1]);
                    let (x, y, z) = (way.x(), way.y(), way.z());
                    middles.push(Pnt::new(
                        from.x() + at * x,
                        from.y() + at * y,
                        from.z() + at * z,
                    ));
                }
            }
        }
        Ok(self.middles.get_or_init(|| middles).clone())
    }

    /// The radius (mm) of the largest ball around `p` in this solid: 0 when `p` is outside.
    pub fn room_around(&self, p: &Pnt) -> Answer<f64> {
        if !self.has(p)? {
            return Ok(0.0);
        }
        let point = Body::new(&MakeVertex::new(p).into_shape())?;
        let place = nearest(&self.body, &point, &Trsf::default())?;
        Ok(place.map_or(0.0, |place| place.distance))
    }

    /// Whether `p` lies in this solid, and not on its surface.
    fn has(&self, p: &Pnt) -> Answer<bool> {
        if self.shape.shape_type() == ShapeEnum::Solid {
            if let Some(inside) = self.body.holds([p.x(), p.y(), p.z()])? {
                return Ok(inside);
            }
        }
        let mut side = self.side.lock().unwrap_or_else(PoisonError::into_inner);
        let side = match &mut *side {
            Some(side) => side,
            none => {
                let _aside = occt_parallel::work::Aside::begin();
                none.insert(SolidClassifier::new(&self.shape)?)
            }
        };
        side.perform(p, ON_A_FACE)?;
        Ok(side.state() == State::In)
    }
}

/// How far along `line` it crosses one of `faces`, in order. `Err`: it touches a free one, and how far (mm) beside it a line
/// is clear of that.
fn hits_of(faces: &mut [RayFace], line: &Lin) -> Answer<Result<Vec<f64>, f64>> {
    let mut hits = Vec::new();
    for RayFace { around, face } in faces {
        work::tick();
        if around.is_out_lin(line) {
            continue;
        }
        face.perform(line, 0.0, precision::infinite())?;
        if let Some(aside) = face.touched() {
            return Ok(Err(aside));
        }
        if !face.is_done() {
            fail!("the crossings with a face could not be found");
        }
        hits.extend((1..=face.nb_pnt()).map(|i| face.w_parameter(i)));
    }
    hits.sort_by(f64::total_cmp);
    Ok(Ok(hits))
}

/// A corner of every shell, and of every face, wire or edge that no shell holds.
fn add_corners(s: &Shape, corners: &mut Vec<Pnt>) {
    match s.shape_type() {
        ShapeEnum::Compound | ShapeEnum::CompSolid | ShapeEnum::Solid => {
            for part in Children::of(s) {
                work::tick();
                add_corners(&part, corners);
            }
        }
        _ => {
            let first = Explorer::find(s, ShapeEnum::Vertex).take(1);
            corners.extend(first.map(|v| pnt(&Vertex::from_shape_unchecked(v))));
        }
    }
}

impl Placed {
    pub fn place(&self) -> &Location {
        &self.place
    }

    /// Its corners, edges and faces as they stand, in the order of the numbers that its body gives them, from 1.
    pub fn numbers(&self) -> IndexedMapOfShape {
        let mut numbers = IndexedMapOfShape::new();
        for part in (0..).map_while(|k| self.known.body.part(k)) {
            numbers.add(&part.moved(&self.place));
        }
        numbers
    }

    /// Where `other` stands, seen from here.
    pub fn towards(&self, other: &Placed) -> Trsf {
        let place = self.place.inverted().multiplied(&other.place);
        *place.transformation()
    }

    /// How far along `line` it crosses a face ([`Operand::crossings`]).
    pub fn crossings(&self, line: &Lin) -> Answer<Vec<f64>> {
        let back = self.place.inverted();
        self.known
            .crossings(&line.transformed(back.transformation()))
    }

    /// Whether this solid holds a shell of `other` or another piece of it. The surfaces of the two must be apart: then one
    /// corner of each piece tells.
    pub fn holds(&self, other: &Placed) -> Answer<bool> {
        let there = self.towards(other);
        for p in &other.known.corners {
            work::tick();
            if self.known.has(&moved(p, &there))? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Whether its box holds a corner of `other`.
    fn may_hold(&self, other: &Placed) -> Answer<bool> {
        let around = wide_box(&self.known.shape)?;
        let there = self.towards(other);
        Ok(other
            .known
            .corners
            .iter()
            .any(|p| !around.is_out_pnt(&moved(p, &there))))
    }

    /// This one, moved on by `place`.
    fn moved(&self, place: &Location) -> Placed {
        Placed {
            shape: self.shape.moved(place),
            known: self.known.clone(),
            place: place.multiplied(&self.place),
        }
    }
}

fn moved(p: &Pnt, place: &Trsf) -> Pnt {
    let (mut x, mut y, mut z) = (p.x(), p.y(), p.z());
    place.transforms_coords(&mut x, &mut y, &mut z);
    Pnt::new(x, y, z)
}

/// The shapes that were asked about last.
#[derive(Default)]
pub(crate) struct Operands(Mutex<Vec<Arc<Operand>>>);

/// So many pieces of bodies are kept, some 400 bytes each.
const MOST_KEPT: usize = 250_000;

impl Operands {
    /// The bodies that `s` is made of, in order: its solids, and what the faces outside of them bound. The faces of one
    /// compound are one mesh, and a shell is one of its own.
    pub fn pieces(&self, s: &Placed) -> Answer<Vec<Piece>> {
        let known = match s.known.pieces.get() {
            Some(known) => known.clone(),
            None => {
                let _aside = occt_parallel::work::Aside::begin();
                let pieces = Arc::new(self.pieces_of(&s.known.shape, false)?);
                s.known.pieces.get_or_init(|| pieces).clone()
            }
        };
        let placed = |p: &Piece| {
            let body = match &p.body {
                Ok(solid) => Ok(solid.moved(&s.place)),
                Err((faces, why)) => Err((faces.moved(&s.place), *why)),
            };
            Piece { body, ..p.clone() }
        };
        Ok(known.iter().map(placed).collect())
    }

    /// The bodies that the volume of `s` adds up. They may overlap. An error where a mesh in it is no sum of bodies; an
    /// open surface has no volume.
    pub fn bodies_that_add_up(&self, s: &Shape) -> Answer<Vec<Piece>> {
        let pieces = self.pieces_of(s, true)?;
        if let Some((_, why)) = pieces.iter().find_map(|p| p.body.as_ref().err()) {
            if !why.starts_with(OPEN) {
                fail!(whole "a mesh in it is {why}");
            }
        }
        Ok(pieces)
    }

    /// The same, anew. `overlap`: whether the bodies of one mesh may overlap one another.
    pub fn pieces_of(&self, s: &Shape, overlap: bool) -> Answer<Vec<Piece>> {
        let mut pieces = Vec::new();
        self.add_pieces(s, &mut Vec::new(), overlap, &mut pieces)?;
        Ok(pieces)
    }

    fn add_pieces(
        &self,
        s: &Shape,
        path: &mut Vec<usize>,
        overlap: bool,
        pieces: &mut Vec<Piece>,
    ) -> Answer<()> {
        match s.shape_type() {
            ShapeEnum::Solid => pieces.push(Piece {
                path: path.clone(),
                own_path: path.clone(),
                body: Ok(self.of(s)?),
            }),
            ShapeEnum::Compound | ShapeEnum::CompSolid => {
                let (faces, others): (Vec<_>, Vec<_>) = Children::of(s)
                    .enumerate()
                    .partition(|(_, part)| part.shape_type() == ShapeEnum::Face);
                let from = if others.is_empty() {
                    0
                } else {
                    faces.len() + others.len()
                };
                for (k, part) in others {
                    work::tick();
                    path.push(k);
                    self.add_pieces(&part, path, overlap, pieces)?;
                    path.pop();
                }
                if !faces.is_empty() {
                    let mesh = compound_of(faces.into_iter().map(|(_, face)| face))?;
                    self.add_mesh(&mesh, path, from, overlap, pieces)?;
                }
            }
            ShapeEnum::Shell | ShapeEnum::Face => self.add_mesh(s, path, 0, overlap, pieces)?,
            // (Wires, edges and corners hold no volume.)
            _ => {}
        }
        Ok(())
    }

    fn add_mesh(
        &self,
        mesh: &Shape,
        path: &[usize],
        from: usize,
        overlap: bool,
        pieces: &mut Vec<Piece>,
    ) -> Answer<()> {
        let piece = |own_path, body| Piece {
            path: path.to_vec(),
            own_path,
            body,
        };
        match bodies_of(mesh, overlap)? {
            Err(why) => pieces.push(piece(path.to_vec(), Err((self.of(mesh)?, why)))),
            Ok(solids) => {
                let several = solids.len() > 1;
                for (k, solid) in solids.iter().enumerate() {
                    work::tick();
                    let own = several.then_some(from + k);
                    pieces.push(piece(
                        path.iter().copied().chain(own).collect(),
                        Ok(self.of(solid)?),
                    ));
                }
            }
        }
        Ok(())
    }

    /// Whether a solid of `outer` holds a piece of `inner`; the surfaces of the two must be apart.
    pub fn holds(&self, outer: &Placed, inner: &Placed) -> Answer<bool> {
        for piece in self.pieces(outer)? {
            work::tick();
            if piece.shape().may_hold(inner)? && piece.solid("separation")?.holds(inner)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    pub fn of(&self, s: &Shape) -> Answer<Placed> {
        if s.is_null() {
            fail!("the shape is null");
        }
        let still = s.located(Location::default());
        let known = match self.known(&still) {
            Some(known) => known,
            None => {
                let _aside = occt_parallel::work::Aside::begin();
                self.keep(Arc::new(Operand::new(still)?))
            }
        };
        Ok(Placed {
            shape: s.clone(),
            known,
            place: s.location().clone(),
        })
    }

    fn known(&self, still: &Shape) -> Option<Arc<Operand>> {
        let mut kept = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        let at = kept.iter().rposition(|k| k.shape.is_equal(still))?;
        // The last one asked for goes last.
        let found = kept.remove(at);
        kept.push(found.clone());
        Some(found)
    }

    fn keep(&self, new: Arc<Operand>) -> Arc<Operand> {
        // (Another thread may have been first with the same one.)
        if let Some(known) = self.known(&new.shape) {
            return known;
        }
        let mut kept = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        kept.push(new.clone());
        let mut room = MOST_KEPT;
        let from = kept
            .iter()
            .rposition(|k| match room.checked_sub(k.body.size()) {
                Some(rest) => {
                    room = rest;
                    false
                }
                None => true,
            });
        // (The new one stays, however large.)
        let old = from.map_or(0, |from| (from + 1).min(kept.len() - 1));
        kept.drain(..old);
        new
    }
}
