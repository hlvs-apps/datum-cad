// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_FaceRestrictor.{hxx,cxx}`: the faces that a set of closed wires bounds on a surface.
//!
//! `perform` without the correction of orientations hands the wires to `TopOpeBRepBuild_WireToFace`, which is not
//! ported.

use std::sync::Arc;

use occt_classify::fclass2d::FClass2d;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Curve, HSurface, TrimmedCurve};
use occt_gp::precision;
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Builder, DataMapOfShape, Edge, Explorer, Face, Location, Orientation, Shape, ShapeEnum, State,
    Wire,
};

use crate::error::{Error, Error::NoSuchObject, Error::NotImplemented, Result};

/// `BRepAlgo_FaceRestrictor`
#[derive(Default)]
pub struct FaceRestrictor {
    done: bool,
    mode_proj: bool,
    face: Face,
    wires: Vec<Shape>,
    faces: Vec<Shape>,
    correction: bool,
    key_is_in: DataMapOfShape<Vec<Shape>>,
    key_contains: DataMapOfShape<Vec<Shape>>,
}

impl FaceRestrictor {
    pub fn new() -> Self {
        Self::default()
    }

    /// The new faces get the surface of `f`. `proj`: a missing pcurve is projected onto it. `control_orientation`: the
    /// wires are turned so that the faces are finite and apart. C++ defaults: false, false.
    pub fn init(&mut self, f: &Face, proj: bool, control_orientation: bool) {
        self.face = f.clone();
        self.mode_proj = proj;
        self.correction = control_orientation;
    }

    /// Adds a closed wire. Its edges get a pcurve on the surface if they have none.
    pub fn add(&mut self, w: &Wire) {
        self.wires.push(w.as_shape().clone());
    }

    pub fn clear(&mut self) {
        self.wires.clear();
        self.faces.clear();
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    pub fn more(&self) -> bool {
        !self.faces.is_empty()
    }

    pub fn next(&mut self) {
        if self.more() {
            self.faces.remove(0);
        }
    }

    pub fn current(&self) -> Result<Face> {
        let f = self.faces.first().ok_or(NoSuchObject("BRepAlgo_FaceRestrictor::Current"))?;
        Ok(topods::face(f)?)
    }

    /// Builds the faces. Ask `is_done` afterwards.
    pub fn perform(&mut self) -> Result<()> {
        if self.correction {
            return self.perform_with_correction();
        }
        self.done = false;
        let (s, l) = bt::surface(&self.face);
        let s = s.ok_or(Error::NullObject("BRepAlgo_FaceRestrictor::Perform"))?;

        // An edge without a pcurve on the surface gets one.
        for w in &self.wires {
            for x in Explorer::find(w, ShapeEnum::Edge) {
                let e = topods::edge(&x)?;
                if bt::curve_on_surface_sl(&e, Some(&s), &l).0.is_some() {
                    continue;
                }
                // C++ takes the answer of ChangePCurve the wrong way round: an edge with a pcurve on another surface
                // is projected too.
                let ya_pcurve = !self.mode_proj && change_pcurve(&e, &s, &l)?;
                if !ya_pcurve && !proj_curve3d(&e, &s, &l)? {
                    return Ok(());
                }
            }
        }
        self.faces = wire_to_face(&self.face, &self.wires)?;
        self.done = true;
        Ok(())
    }

    /// Builds the faces from wires that are turned first: each closed wire so that its inside is on its left, then
    /// those
    /// inside another one alternately.
    pub fn perform_with_correction(&mut self) -> Result<()> {
        self.done = false;
        let face_of = |face: &Face, w: &Shape| -> Result<Face> {
            let nf = face.empty_copied().oriented(Orientation::Forward);
            Builder.add(&nf, w)?;
            Ok(nf)
        };
        for w in &mut self.wires {
            let nf = face_of(&self.face, w)?;
            if is_closed(&topods::wire(w)?) {
                let f_class2d = FClass2d::new(&nf, precision::p_confusion())?;
                if f_class2d.perform_infinite_point()? != State::Out {
                    w.reverse();
                }
            }
        }
        // Which wire lies in which?
        for x in &self.wires {
            let w1 = topods::wire(x)?;
            if !is_closed(&w1) {
                continue;
            }
            let nf = face_of(&self.face, &w1)?;
            let mut class = None;
            for x in &self.wires {
                let w2 = topods::wire(x)?;
                if !w1.is_same(&w2) && is_inside(&w2, &nf, &mut class)? {
                    store(&w2, &w1, &mut self.key_is_in, &mut self.key_contains);
                }
            }
        }
        let outermost = |m: &DataMapOfShape<Vec<Shape>>, w: &Shape| m.seek(w).is_none_or(|l| l.is_empty());
        let wire_ext: Vec<Shape> = self.wires.iter().filter(|w| outermost(&self.key_is_in, w)).cloned().collect();
        for w in &wire_ext {
            if outermost(&self.key_is_in, w) {
                let new_face = face_of(&self.face, w)?;
                self.faces.push(new_face.as_shape().clone());
                build_face_in(
                    &new_face,
                    &topods::wire(w)?,
                    &self.key_contains,
                    &mut self.key_is_in,
                    Orientation::Forward,
                    &mut self.faces,
                )?;
            }
        }
        self.done = true;
        Ok(())
    }
}

/// `TopOpeBRepBuild_WireToFace`: the faces on the surface of `f` that the wires bound.
fn wire_to_face(_f: &Face, _wires: &[Shape]) -> Result<Vec<Shape>> {
    Err(NotImplemented("TopOpeBRepBuild_WireToFace::MakeFaces"))
}

/// `ChangePCurve`: the first pcurve of the edge becomes the one on the surface. True when the edge has none.
pub fn change_pcurve(e: &Edge, s: &HSurface, l: &Location) -> Result<bool> {
    let c2 = bt::curve_on_surface_index(e, 1).and_then(|c| c.0);
    let none = c2.is_none();
    if !none {
        Builder.update_edge_pcurve(e, c2, Some(s), l, precision::confusion())?;
    }
    Ok(none)
}

/// `ProjCurve3d`: projects the 3D curve of the edge onto the surface. False when there is no curve.
pub fn proj_curve3d(e: &Edge, s: &HSurface, l: &Location) -> Result<bool> {
    let (Some(c), le, first, last) = bt::curve(e) else {
        return Ok(false);
    };
    let ct = Curve::Trimmed(TrimmedCurve::new(c, first, last, true, true)?);
    let ll = l.inverted().multiplied(&le);
    let ct = Arc::new(ct.transformed(ll.transformation())?);
    let c2 = occt_projapprox::geom_proj_lib::curve2d(&ct, s)?;
    Builder.update_edge_pcurve(e, c2, Some(s), l, precision::confusion())?;
    Ok(true)
}

/// `IsClosed`: whether the wire is marked closed or ends where it begins.
pub fn is_closed(w: &Wire) -> bool {
    if w.closed() {
        return true;
    }
    let (v1, v2) = top_exp::wire_vertices(w);
    v1.is_same(&v2)
}

/// `IsInside`: whether the middle of the first edge of the wire lies in the face. `class` keeps the classifier of the
/// face for the next question; C++ makes it anew each time.
pub fn is_inside(wir: &Wire, f: &Face, class: &mut Option<FClass2d>) -> Result<bool> {
    let exp = Explorer::find(wir, ShapeEnum::Edge);
    if !exp.more() {
        return Ok(false);
    }
    let (c2d, first, last, _) = bt::curve_on_surface(&topods::edge(exp.current())?, f);
    let c2d = c2d.ok_or(Error::NullObject("IsInside"))?;
    let (no_first, no_last) = (precision::is_negative_infinite(first), precision::is_positive_infinite(last));
    let prm = match (no_first, no_last) {
        (false, false) => (first + last) / 2.0,
        (true, true) => 0.0,
        (true, false) => last - 1.0,
        (false, true) => first + 1.0,
    };
    let pt2d = c2d.value(prm)?;
    if class.is_none() {
        *class = Some(FClass2d::new(f, precision::p_confusion())?);
    }
    match class {
        Some(c) => Ok(c.perform(&pt2d, false)? == State::In),
        None => Ok(false),
    }
}

/// `Store`: notes that `w2` lies in `w1`.
pub fn store(
    w2: &Wire,
    w1: &Wire,
    key_is_in: &mut DataMapOfShape<Vec<Shape>>,
    key_contains: &mut DataMapOfShape<Vec<Shape>>,
) {
    key_is_in.bound_or_default(w2).push(w1.as_shape().clone());
    key_contains.bound_or_default(w1).push(w2.as_shape().clone());
}

/// `BuildFaceIn`: adds the wires that lie directly in `w` to the face `f` as holes, when `f` is bounded by `w`
/// (`orientation` = FORWARD); when `w` is a hole, each of them bounds a new face.
pub fn build_face_in(
    f: &Face,
    w: &Wire,
    key_contains: &DataMapOfShape<Vec<Shape>>,
    key_is_in: &mut DataMapOfShape<Vec<Shape>>,
    orientation: Orientation,
    faces: &mut Vec<Shape>,
) -> Result<()> {
    let Some(contained) = key_contains.seek(w).filter(|l| !l.is_empty()) else {
        return Ok(());
    };
    for wi in contained {
        let l2 = key_is_in.change_find(wi)?;
        if let Some(i) = l2.iter().position(|x| x.is_same(w)) {
            l2.remove(i);
        }
    }
    let mut wire_ext = Vec::new();
    for wi in contained {
        if key_is_in.find(wi)?.is_empty() {
            wire_ext.push(topods::wire(wi)?);
        }
    }
    for wi in &wire_ext {
        if !key_is_in.find(wi)?.is_empty() {
            continue;
        }
        if orientation == Orientation::Forward {
            Builder.add(f, &wi.reversed())?;
            build_face_in(f, wi, key_contains, key_is_in, Orientation::Reversed, faces)?;
        } else {
            let nf = topods::face(faces.first().ok_or(NoSuchObject("BuildFaceIn"))?)?.empty_copied();
            Builder.add(&nf, wi)?;
            faces.push(nf.as_shape().clone());
            build_face_in(&nf, wi, key_contains, key_is_in, Orientation::Forward, faces)?;
        }
    }
    Ok(())
}
