//! What the measurements of pairs know of a shape, kept from one question to the next: a collision check asks about the
//! same parts thousands of times, in other places.
//!
//! All of it follows from the shape alone, and none of it depends on what was asked before. So an answer is the same
//! whether the shape was known or not.

use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use occt_bndbase::BndBox;
use occt_brepextrema::nearest::Body;
use occt_classify::brep_class3d::SolidClassifier;
use occt_classify::curves_face::CurvesFaceIntersector;
use occt_gp::{precision, Ax2, Lin, Pnt, Trsf};
use occt_topo::brep::tool::pnt;
use occt_topo::topods::Iterator as Children;
use occt_topo::{Explorer, Face, Location, Shape, ShapeEnum, State, Vertex};

use crate::error::{fail, Answer};
use crate::volumes::volume_of;

/// A shape where it was made: without the place it is moved to.
pub(crate) struct Operand {
    shape: Shape,
    /// Its corners, edges and faces, to measure distances from.
    pub body: Body,
    /// A corner of every shell of its solids, and of whatever else no solid holds.
    corners: Vec<Pnt>,
    solids: Vec<SolidSide>,
    volume: OnceLock<f64>,
    /// Its faces, to cross them with rays, once one was asked for.
    faces: Mutex<Vec<RayFace>>,
}

struct RayFace {
    around: BndBox,
    face: CurvesFaceIntersector,
}

/// A solid that can tell which points lie in it.
struct SolidSide {
    solid: Shape,
    side: Mutex<Option<SolidClassifier>>,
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
        let solids = Explorer::find(&shape, ShapeEnum::Solid).map(|solid| SolidSide {
            solid,
            side: Mutex::new(None),
        });
        Ok(Operand {
            body: Body::new(&shape)?,
            solids: solids.collect(),
            corners,
            volume: OnceLock::new(),
            faces: Mutex::new(Vec::new()),
            shape,
        })
    }

    /// Its volume (mm³).
    pub fn volume(&self) -> Answer<f64> {
        if let Some(volume) = self.volume.get() {
            return Ok(*volume);
        }
        let volume = volume_of(&self.shape)?;
        Ok(*self.volume.get_or_init(|| volume))
    }

    /// How far along `line` it crosses a face, in order; an edge may be told once for each of its faces. A line that
    /// touches a free face or runs along it is asked again a little beside it, at all faces, so that it leaves
    /// what it enters.
    fn crossings(&self, line: &Lin) -> Answer<Vec<f64>> {
        let mut faces = self.faces.lock().unwrap_or_else(PoisonError::into_inner);
        if faces.is_empty() {
            for face in Explorer::find(&self.shape, ShapeEnum::Face) {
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
        let mut beside = 0.0;
        for turn in 0..=MOST_SHIFTS {
            let (sin, cos) = (GOLDEN * f64::from(turn)).sin_cos();
            let (x, y) = (frame.x_direction(), frame.y_direction());
            let shifted = |p: f64, x: f64, y: f64| p + beside * (cos * x + sin * y);
            let from = Pnt::new(
                shifted(from.x(), x.x(), y.x()),
                shifted(from.y(), x.y(), y.y()),
                shifted(from.z(), x.z(), y.z()),
            );
            let line = Lin::from_pnt_dir(from, way);
            let mut touched: Option<f64> = None;
            let mut hits = Vec::new();
            for RayFace { around, face } in faces.iter_mut() {
                if around.is_out_lin(&line) {
                    continue;
                }
                face.perform(&line, 0.0, precision::infinite())?;
                if let Some(aside) = face.touched() {
                    touched = Some(touched.map_or(aside, |t| t.max(aside)));
                    break;
                }
                if !face.is_done() {
                    fail!("the crossings with a face could not be found");
                }
                hits.extend((1..=face.nb_pnt()).map(|i| face.w_parameter(i)));
            }
            match touched {
                Some(aside) => beside = aside.max(1.5 * beside),
                None => {
                    hits.sort_by(f64::total_cmp);
                    return Ok(hits);
                }
            }
        }
        fail!("a ray runs along a free-form face, and where it crosses it cannot be told");
    }

    /// Whether `p` lies in one of its solids.
    fn has(&self, p: &Pnt) -> Answer<bool> {
        for solid in &self.solids {
            if solid.has(p)? {
                return Ok(true);
            }
        }
        Ok(false)
    }
}

impl SolidSide {
    fn has(&self, p: &Pnt) -> Answer<bool> {
        let mut side = self.side.lock().unwrap_or_else(PoisonError::into_inner);
        let side = match &mut *side {
            Some(side) => side,
            none => none.insert(SolidClassifier::new(&self.solid)?),
        };
        side.perform(p, ON_A_FACE)?;
        Ok(side.state() != State::Out)
    }
}

/// A corner of every shell, and of every face, wire or edge that no shell holds.
fn add_corners(s: &Shape, corners: &mut Vec<Pnt>) {
    match s.shape_type() {
        ShapeEnum::Compound | ShapeEnum::CompSolid | ShapeEnum::Solid => {
            for part in Children::of(s) {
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

    /// Whether one of its solids holds a shell of `other` or another piece of it. The surfaces of the two must be apart:
    /// then one corner of each piece tells.
    pub fn holds(&self, other: &Placed) -> Answer<bool> {
        let there = self.towards(other);
        for p in &other.known.corners {
            let (mut x, mut y, mut z) = (p.x(), p.y(), p.z());
            there.transforms_coords(&mut x, &mut y, &mut z);
            if self.known.has(&Pnt::new(x, y, z))? {
                return Ok(true);
            }
        }
        Ok(false)
    }
}

/// The shapes that were asked about last.
#[derive(Default)]
pub(crate) struct Operands(Mutex<Vec<Arc<Operand>>>);

/// So many pieces of bodies are kept, some 400 bytes each.
const MOST_KEPT: usize = 250_000;

impl Operands {
    pub fn of(&self, s: &Shape) -> Answer<Placed> {
        if s.is_null() {
            fail!("the shape is null");
        }
        let still = s.located(Location::default());
        let known = match self.known(&still) {
            Some(known) => known,
            None => self.keep(Arc::new(Operand::new(still)?)),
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
