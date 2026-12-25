// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepOffsetAPI_MakeOffset: the parallel of planar wires, closed ones with holes and open ones.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder::FaceError;
use occt_brepbuilder2::brep_lib::build_curves3d;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepfill::convert_wire::convert_wire;
use occt_brepfill::offset_wire::OffsetWire;
use occt_brepfill::wire_to_face::restrict_faces;
use occt_classify::fclass2d::FClass2d;
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::{CurveType, Shape as Continuity};
use occt_gp::{precision, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::wire_vertices;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{topods, Builder, Explorer, Face, Orientation, Shape, ShapeEnum, State, Wire};

use crate::enums::JoinType;
use crate::error::{Error, Result};

/// The tolerance of the angles when the input is turned into arcs and segments.
const APPROX_TOLERANCE: f64 = 0.1;

/// Whether the wire has other edges than segments and arcs.
fn needs_conversion(wire: &Shape) -> Result<bool> {
    for x in TIterator::of(wire) {
        let c = BRepAdaptorCurve::new(&topods::edge(&x)?)?;
        if !matches!(c.get_type(), CurveType::Line | CurveType::Circle) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether the first vertex of a wire lies in a face.
fn lies_in(wire: &Shape, face: &Face, class: &FClass2d) -> Result<bool> {
    let s = BRepAdaptorSurface::new(face, false)?.to_surface();
    let tol = bt::tolerance_face(face);
    let vertices = Explorer::find(wire, ShapeEnum::Vertex);
    if !vertices.more() {
        return Err(Error::NotDone("BRepOffsetAPI_MakeOffset: a wire without a vertex"));
    }
    let p = bt::pnt(&topods::vertex(vertices.current())?);
    let ext = ExtPS::new(&p, &s, tol, tol, ExtFlag::Min, ExtAlgo::Grad)?;
    let mut nearest = None;
    let mut dist2_min = precision::infinite();
    for i in 1..=ext.nb_ext()? {
        let d = ext.square_distance(i)?;
        if d < dist2_min {
            dist2_min = d;
            nearest = Some(ext.point(i)?.parameter());
        }
    }
    Ok(match nearest {
        Some((u, v)) => class.perform(&Pnt2d::new(u, v), true)? == State::In,
        None => false,
    })
}

/// The first of the wires, or if it is a hole the outermost one that it lies in. It tells which side is outside. OCCT
/// takes the first always, and with a hole in front all the parallels are on the wrong side.
fn leading_wire(wires: &[Shape]) -> Result<Shape> {
    let mut lead = wires.first().cloned().ok_or(Error::NotDone("BRepOffsetAPI_MakeOffset: no wire"))?;
    if !lead.closed() {
        return Ok(lead);
    }
    for w in &wires[1..] {
        if !w.closed() {
            continue;
        }
        if let (_, Some(f)) = make_face_wire(&topods::wire(w)?, true)? {
            if lies_in(&lead, &f, &FClass2d::new(&f, precision::confusion())?)? {
                lead = w.clone();
            }
        }
    }
    Ok(lead)
}

/// BRepLib::BuildCurves3d(S)
fn build_curves(s: &Shape) -> Result<()> {
    build_curves3d(s, 1.0e-5, Continuity::C1, 14, 0)?;
    Ok(())
}

/// The offsets of one side: one algorithm for each face that the wires bound.
#[derive(Default)]
struct Side {
    algos: Vec<OffsetWire>,
    /// The wires were turned round to build the algorithms, so the results have to be turned back.
    was_reversed: bool,
}

/// BRepOffsetAPI_MakeOffset. The name of the class is taken by BRepOffset_MakeOffset here.
#[derive(Default)]
pub struct MakeWireOffset {
    initialized: bool,
    face: Option<Face>,
    wires: Vec<Shape>,
    join: JoinType,
    is_open_result: bool,
    is_to_approx: bool,
    left: Side,
    right: Side,
    last_is_left: bool,
    shape: Shape,
    done: bool,
    error: Option<Error>,
}

impl MakeWireOffset {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn from_face(spine: &Face, join: JoinType, is_open_result: bool) -> Self {
        let mut s = Self::new();
        s.init_face(spine, join, is_open_result);
        s
    }

    pub fn from_wire(spine: &Wire, join: JoinType, is_open_result: bool) -> Self {
        let mut s = Self::new();
        s.init_mode(join, is_open_result);
        s.add_wire(spine);
        s
    }

    /// Init(Spine, Join, IsOpenResult): the wires of a planar face.
    pub fn init_face(&mut self, spine: &Face, join: JoinType, is_open_result: bool) {
        // The wires of a reversed face run the other way round, and OCCT then sees no hole inside another wire: the
        // parallels of the wires cross each other.
        let has_holes = TIterator::of(spine.as_shape()).count() > 1;
        let spine = &if has_holes { spine.oriented(Orientation::Forward) } else { spine.clone() };
        self.face = Some(spine.clone());
        self.initialized = true;
        self.join = join;
        self.is_open_result = is_open_result;
        self.is_to_approx = false;
        self.wires.extend(Explorer::find(spine.as_shape(), ShapeEnum::Wire));
    }

    /// Init(Join, IsOpenResult): the wires follow with `add_wire`. With an open result an open wire gets a parallel on
    /// one side only.
    pub fn init_mode(&mut self, join: JoinType, is_open_result: bool) {
        self.join = join;
        self.is_open_result = is_open_result;
    }

    /// SetApprox: the wires are first turned into arcs and segments.
    pub fn set_approx(&mut self, to_approx: bool) {
        self.is_to_approx = to_approx;
    }

    pub fn add_wire(&mut self, spine: &Wire) {
        self.initialized = true;
        self.wires.push(spine.as_shape().clone());
    }

    /// ConvertFace: the face with wires of arcs and segments only.
    pub fn convert_face(face: &Face, angle_tolerance: f64) -> Result<Face> {
        let or = face.orientation();
        let f = face.oriented(Orientation::Forward);
        let new_face = f.empty_copied();
        for w in TIterator::of(f.as_shape()) {
            if needs_conversion(&w)? {
                let new_wire = convert_wire(&topods::wire(&w.oriented(Orientation::Forward))?, angle_tolerance, &f)?;
                if new_wire.is_null() {
                    return Err(Error::NotDone("BRepAlgo::ConvertWire"));
                }
                build_curves(new_wire.as_shape())?;
                Builder.add(new_face.as_shape(), &new_wire.as_shape().oriented(w.orientation()))?;
            } else {
                Builder.add(new_face.as_shape(), &w)?;
            }
        }
        Ok(new_face.oriented(or))
    }

    /// BuildDomains: one algorithm for each face that the closed wires bound, with the open wires that lie in it.
    fn build_domains(&mut self, is_positive: bool) -> Result<Side> {
        let mut side = Side::default();
        let (first, face) = match &self.face {
            Some(f) => (self.wires.first().cloned().ok_or(Error::NotDone("BRepOffsetAPI_MakeOffset: no wire"))?, f.clone()),
            None => {
                let first = leading_wire(&self.wires)?;
                let (_, f) = make_face_wire(&topods::wire(&first)?, true)?;
                (first, f.ok_or(Error::NotDone("BRepOffsetAPI_MakeOffset : the wire is not planar"))?)
            }
        };
        // OCCT keeps the turned wires, and the other side is then built from them.
        let mut wires = self.wires.clone();
        let wires2 = Explorer::find(face.as_shape(), ShapeEnum::Wire);
        if wires2.more() {
            let (o1, o2) = (first.orientation(), wires2.current().orientation());
            if (o1 == o2 && is_positive) || (o1 == o2.complement() && !is_positive) {
                side.was_reversed = true;
                for w in &mut wires {
                    *w = w.reversed();
                }
            }
        }

        let mut closed = Vec::new();
        let mut open = Vec::new();
        for w in &wires {
            let (vf, vl) = wire_vertices(&topods::wire(w)?);
            if w.closed() || vf.is_same(&vl) {
                closed.push(w.clone());
            } else {
                open.push(w.clone());
            }
        }
        let faces = restrict_faces(&face, &closed, true)?
            .ok_or(Error::NotDone("BRepOffsetAPI_MakeOffset : Build Domains"))?;
        let join = match self.join {
            JoinType::Arc => occt_mat2d::JoinType::Arc,
            JoinType::Tangent => occt_mat2d::JoinType::Tangent,
            JoinType::Intersection => occt_mat2d::JoinType::Intersection,
        };

        if faces.is_empty() {
            let f = face.empty_copied();
            for w in &open {
                Builder.add(f.as_shape(), w)?;
            }
            side.algos.push(OffsetWire::new(&f, join, self.is_open_result)?);
            return Ok(side);
        }

        for f in &faces {
            let f = topods::face(f)?;
            let class = FClass2d::new(&f, precision::confusion())?;
            let mut left = Vec::new();
            for w in open {
                if lies_in(&w, &f, &class)? {
                    Builder.add(f.as_shape(), &w)?;
                } else {
                    left.push(w);
                }
            }
            open = left;
        }
        for f in &faces {
            side.algos.push(OffsetWire::new(&topods::face(f)?, join, self.is_open_result)?);
        }
        Ok(side)
    }

    /// The conversion that `set_approx` asks for.
    fn approximate(&mut self) -> Result<()> {
        if let Some(f) = &self.face {
            let f = Self::convert_face(f, APPROX_TOLERANCE)?;
            build_curves(f.as_shape())?;
            self.wires = TIterator::of(f.as_shape()).collect();
            self.face = Some(f);
            return Ok(());
        }
        let mut face = Face::default();
        for w in &self.wires {
            if let (FaceError::FaceDone, Some(f)) = make_face_wire(&topods::wire(w)?, true)? {
                face = f;
                break;
            }
        }
        for w in &mut self.wires {
            if needs_conversion(w)? {
                if face.is_null() {
                    return Err(Error::NotDone("BRepOffsetAPI_MakeOffset : the wire is not planar"));
                }
                let new_wire = convert_wire(&topods::wire(w)?, APPROX_TOLERANCE, &face)?;
                if new_wire.is_null() {
                    return Err(Error::NotDone("BRepAlgo::ConvertWire"));
                }
                build_curves(new_wire.as_shape())?;
                *w = new_wire.as_shape().oriented(w.orientation());
            }
        }
        Ok(())
    }

    /// Perform(Offset, Alt): the parallel at a distance, outside for a positive one, at the height `alt` above the
    /// plane. Ask `is_done` afterwards; `error` tells why not.
    pub fn perform(&mut self, offset: f64, alt: f64) -> Result<()> {
        if !self.initialized {
            return Err(Error::NotDone("BRepOffsetAPI_MakeOffset : Perform without Init"));
        }
        self.done = false;
        self.error = None;
        self.shape = Shape::default();
        match self.try_perform(offset, alt) {
            Ok(shape) => {
                self.done = !shape.is_null();
                self.shape = shape;
            }
            Err(e) => self.error = Some(e),
        }
        Ok(())
    }

    fn try_perform(&mut self, offset: f64, alt: f64) -> Result<Shape> {
        if self.is_to_approx {
            self.approximate()?;
        }
        self.last_is_left = offset <= 0.0;
        if self.side().algos.is_empty() {
            let side = self.build_domains(!self.last_is_left)?;
            *self.side() = side;
        }
        let side = self.side();
        let mut shapes = Vec::new();
        for algo in &mut side.algos {
            algo.perform(offset.abs(), alt)?;
            // OCCT leaves out the wires of a face whose algorithm failed, and says done if there is another face.
            if let Some(e) = algo.error() {
                return Err(e.clone().into());
            }
            if algo.is_done() && !algo.shape().is_null() {
                shapes.push(if side.was_reversed { algo.shape().reversed() } else { algo.shape().clone() });
            }
        }
        // A single result goes into the compound too: that clears its flag Free.
        let res = Builder.make_compound();
        for s in &shapes {
            Builder.add(res.as_shape(), s)?;
        }
        Ok(match shapes.as_slice() {
            [] => Shape::default(),
            [one] => one.clone(),
            _ => res.as_shape().clone(),
        })
    }

    fn side(&mut self) -> &mut Side {
        if self.last_is_left {
            &mut self.left
        } else {
            &mut self.right
        }
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// The failure of the last `perform`, which OCCT keeps to itself. None when nothing is left of a circle: this is not
    /// done either.
    pub fn error(&self) -> Option<&Error> {
        self.error.as_ref()
    }

    /// A wire, or a compound of wires, without any where the distance leaves nothing of them. Null when not done.
    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    /// Generated(S): the edges that an edge or a corner of the input gave.
    pub fn generated(&mut self, s: &Shape) -> Vec<Shape> {
        let mut r = Vec::new();
        for algo in &mut self.side().algos {
            for o in [Orientation::Forward, Orientation::Reversed] {
                r.extend(algo.generated_shapes(&s.oriented(o)).iter().cloned());
            }
        }
        r
    }
}
