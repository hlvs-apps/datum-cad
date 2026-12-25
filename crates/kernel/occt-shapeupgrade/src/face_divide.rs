// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_FaceDivide, ShapeUpgrade_ClosedFaceDivide and ShapeUpgrade_FaceDivideArea.

use std::sync::Arc;

use occt_bnd::BndBox2d;
use occt_geom::{GeomAdaptorSurface, RectangularTrimmedSurface};
use occt_gprop::brep_gprop;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{get_face_uv_bounds, ShapeAnalysisCurve, ShapeAnalysisEdge, ShapeAnalysisSurface};
use occt_shapefix::ShapeFixComposeShell;

use crate::split_surface::{SplitSurface, SplitSurfaceKind};
use crate::tool::ShapeUpgradeTool;
use crate::wire_divide::WireDivide;
use crate::{Error, Result};

/// What ShapeUpgrade_FaceDivideArea and ShapeUpgrade_ShapeDivideArea are asked for.
#[derive(Clone, Copy, Debug)]
pub struct AreaOptions {
    /// -1 leaves it to the number of parts.
    pub max_area: f64,
    pub nb_parts: i32,
    pub nb_u: i32,
    pub nb_v: i32,
    pub by_number: bool,
}

impl Default for AreaOptions {
    fn default() -> Self {
        AreaOptions { max_area: INFINITE, nb_parts: 0, nb_u: -1, nb_v: -1, by_number: false }
    }
}

/// The class of a tool for faces.
#[derive(Clone, Copy, Debug)]
pub enum FaceDivideKind {
    /// ShapeUpgrade_FaceDivide.
    Plain,
    /// ShapeUpgrade_ClosedFaceDivide: a face closed on itself is cut at this number of places.
    Closed(i32),
    /// ShapeUpgrade_FaceDivideArea: the parts are no larger than an area.
    Area(AreaOptions),
}

pub struct FaceDivide {
    pub kind: FaceDivideKind,
    pub tool: ShapeUpgradeTool,
    pub segment_mode: bool,
    pub split_surface: Option<SplitSurface>,
    pub wire_divide: Option<WireDivide>,
    /// Surfaces of faces that lie side by side on them.
    pub(crate) shared: Vec<(HSurface, Location)>,
    face: Face,
    result: Shape,
    status: i32,
    /// How deep Perform for an area is in itself.
    depth: i32,
}

/// Each step makes a face smaller by half at least, so more steps than these mean that its area does not go down.
/// OCCT then runs out of stack.
const MAX_DEPTH: i32 = 50;

impl FaceDivide {
    pub fn new(kind: FaceDivideKind) -> Self {
        let mut tool = ShapeUpgradeTool::default();
        let mut surface = SplitSurfaceKind::Plain;
        if let FaceDivideKind::Area(_) = kind {
            tool.set_precision(1e-5);
            surface = SplitSurfaceKind::Area(Default::default());
        }
        FaceDivide {
            kind,
            tool,
            segment_mode: true,
            split_surface: Some(SplitSurface::new(surface)),
            wire_divide: Some(WireDivide::default()),
            shared: Vec::new(),
            face: Face::default(),
            result: Shape::default(),
            status: 0,
            depth: 0,
        }
    }

    pub fn init(&mut self, f: &Face) {
        self.face = f.clone();
        self.result = f.as_shape().clone();
    }

    pub fn result(&self) -> &Shape {
        &self.result
    }

    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    fn add_status(&mut self, s: Status) {
        self.status |= encode_status(s);
    }

    pub fn perform(&mut self) -> Result<bool> {
        if let FaceDivideKind::Area(o) = self.kind {
            return self.perform_area(o);
        }
        self.perform_with(0.)
    }

    fn perform_with(&mut self, area: f64) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        if self.face.is_null() {
            return Ok(false);
        }
        self.result = self.face.as_shape().clone();
        // Both methods of the C++ return early; what they return is not looked at.
        self.split_surface(area)?;
        self.split_curves()?;
        Ok(self.status(Status::Done))
    }

    fn split_surface(&mut self, area: f64) -> Result<bool> {
        let Some(mut split) = self.split_surface.take() else { return Ok(false) };
        let r = match self.kind {
            FaceDivideKind::Closed(nb) => self.split_closed(&mut split, nb),
            _ => self.split_with(&mut split, area),
        };
        self.split_surface = Some(split);
        r
    }

    fn result_face(&mut self) -> Option<Face> {
        if self.result.is_null() || self.result.shape_type() != ShapeEnum::Face {
            self.add_status(Status::Fail3);
            return None;
        }
        Some(as_f(&self.result))
    }

    /// ShapeUpgrade_FaceDivide::SplitSurface.
    fn split_with(&mut self, split: &mut SplitSurface, area: f64) -> Result<bool> {
        let Some(face) = self.result_face() else { return Ok(false) };
        let (Some(s), loc) = bt::surface(&face) else { return Ok(false) };
        let (uf, ul, vf, vl) = get_face_uv_bounds(&face)?;
        if [uf, ul, vf, vl].iter().any(|x| precision::is_infinite(*x)) {
            return Ok(false);
        }
        let (suf, sul, svf, svl) = s.bounds();
        // One hundredth wider, so that the pieces reach over the edges.
        let widened = |periodic: bool, mut a: f64, mut b: f64, sa: f64, sb: f64| {
            let min = |x: f64, y: f64| if y < x { y } else { x };
            if !periodic {
                let d = (b - a) * 0.01;
                if a > sa {
                    a -= min(d, a - sa);
                }
                if b < sb {
                    b += min(d, sb - b);
                }
            }
            (a, b)
        };
        split.init(&s, widened(s.is_u_periodic(), uf, ul, suf, sul), widened(s.is_v_periodic(), vf, vl, svf, svl), area)?;
        split.perform(self.segment_mode)?;
        if !split.status(Status::Done) {
            return Ok(false);
        }
        let ctx = self.tool.context();
        if split.status(Status::Done3) {
            // The surface has moved: vertices get new tolerances, those of the shape stay as they are.
            for v in Explorer::find(&face, ShapeEnum::Vertex) {
                if !ctx.is_recorded(&v) {
                    ctx.replace(&v, &v.empty_copied());
                }
            }
        }
        self.result = self.compose(split, &loc, &face, true)?;
        self.add_status(Status::Done2);
        Ok(true)
    }

    /// The face cut by the grid of a surface.
    fn compose(&mut self, split: &SplitSurface, loc: &Location, face: &Face, own_transfer: bool) -> Result<Shape> {
        let mut c = ShapeFixComposeShell::new();
        c.init(split.result().clone(), loc, face, self.tool.precision())?;
        c.root.set_context(Some(self.tool.context()));
        c.root.set_max_tolerance(self.tool.max_tolerance());
        if let (Some(s), l) = bt::surface(face) {
            c.keeps_pcurves = self.shared.iter().any(|(t, k)| Arc::ptr_eq(&s, t) && l == *k);
        }
        if let (true, Some(w)) = (own_transfer, &self.wire_divide) {
            c.set_transfer_param_tool(w.transfer.clone());
        }
        c.perform()?;
        if c.status(Status::Fail) || !c.status(Status::Done) {
            self.add_status(Status::Fail2);
        }
        Ok(c.result().clone())
    }

    fn split_curves(&mut self) -> Result<bool> {
        let Some(mut split) = self.wire_divide.take() else { return Ok(false) };
        let r = self.split_wires(&mut split);
        self.wire_divide = Some(split);
        r
    }

    fn split_wires(&mut self, split: &mut WireDivide) -> Result<bool> {
        let ctx = self.tool.context();
        split.tool.set_max_tolerance(self.tool.max_tolerance());
        for x in Explorer::find(&self.result, ShapeEnum::Face) {
            let s = ctx.apply(&x);
            if s.is_null() || s.shape_type() != ShapeEnum::Face {
                self.add_status(Status::Fail3);
                return Ok(false);
            }
            split.face = as_f(&s);
            for w in TIter::new(&s, false, true).filter(|w| w.shape_type() == ShapeEnum::Wire) {
                split.load_wire(&as_w(&w));
                split.tool.set_context(ctx.clone());
                split.perform()?;
                if split.status(Status::Fail) {
                    self.add_status(Status::Fail1);
                }
                if split.status(Status::Done) {
                    self.add_status(Status::Done1);
                    ctx.replace(&w, &split.wire);
                }
            }
        }
        self.result = ctx.apply(&self.result);
        Ok(self.status(Status::Done))
    }

    /// ShapeUpgrade_ClosedFaceDivide::SplitSurface.
    fn split_closed(&mut self, split: &mut SplitSurface, nb: i32) -> Result<bool> {
        let Some(face) = self.result_face() else { return Ok(false) };
        let (uf, ul, vf, vl) = get_face_uv_bounds(&self.face)?;
        if [uf, ul, vf, vl].iter().any(|x| precision::is_infinite(*x)) {
            return Ok(false);
        }
        let (Some(s), loc) = bt::surface(&face) else { return Ok(false) };
        let steps = |a: f64, length: f64| {
            let step = length / f64::from(nb + 1);
            let mut v = a + step;
            (0..nb).map(|_| { let x = v; v += step; x }).collect::<Vec<_>>()
        };
        let mut values: Option<(bool, Vec<f64>)> = None;
        'wires: for w in TIter::of(&face).filter(|w| w.shape_type() == ShapeEnum::Wire) {
            let mut wd = WireData::from_wire(&as_w(&w), true, true).0;
            for i in 1..=wd.nb_edges() {
                if !wd.is_seam(i) {
                    continue;
                }
                // A seam cuts the face even when its curves are not to be had.
                values.get_or_insert((false, vec![]));
                if let Some((du, dv, f)) = seam_distance(&wd.edge(i), &face)? {
                    values = Some(if du > dv { (true, steps(f.x(), du)) } else { (false, steps(f.y(), dv)) });
                }
                break 'wires;
            }
        }
        if values.is_none() {
            let prec = self.tool.precision();
            let mut sas = ShapeAnalysisSurface::new(s.clone())?;
            let (u_closed, v_closed) = (sas.is_u_closed(prec)?, sas.is_v_closed(prec)?);
            let (u1, u2, v1, v2) = s.bounds();
            let half = |a: f64, b: f64, in_u: bool| -> Result<ShapeAnalysisSurface> {
                let r = RectangularTrimmedSurface::new_one_direction(s.clone(), a, (b + a) / 2., in_u, true)?;
                Ok(ShapeAnalysisSurface::new(Arc::new(Surface::RectangularTrimmed(r)))?)
            };
            if u_closed && (u2 - u1) - (ul - uf) < GeomAdaptorSurface::new(&s)?.u_resolution(prec) && !half(u1, u2, true)?.is_u_closed(prec)? {
                values = Some((true, steps(uf, ul - uf)));
            }
            if v_closed && values.is_none() && (v2 - v1) - (vl - vf) < GeomAdaptorSurface::new(&s)?.v_resolution(prec) && !half(v1, v2, false)?.is_v_closed(prec)? {
                values = Some((false, steps(vf, vl - vf)));
            }
        }
        let Some((in_u, values)) = values else { return Ok(false) };
        split.init(&s, (uf, ul), (vf, vl), 0.)?;
        if in_u {
            split.set_u_split_values(&values);
        } else {
            split.set_v_split_values(&values);
        }
        split.perform(self.segment_mode)?;
        if !split.status(Status::Done) {
            return Ok(false);
        }
        let ctx = self.tool.context();
        let res = self.compose(split, &loc, &face, false)?;
        self.add_status(Status::Done2);
        for x in Explorer::find(&res, ShapeEnum::Face) {
            let f = ctx.apply(&x);
            self.result = f.clone();
            if self.split_closed(split, nb)? {
                ctx.replace(&f, &self.result);
            }
        }
        self.result = ctx.apply(&res);
        Ok(true)
    }

    /// ShapeUpgrade_FaceDivideArea::Perform.
    fn perform_area(&mut self, mut o: AreaOptions) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        let area = brep_gprop::surface_properties_eps(&self.face, self.tool.precision(), false)?.0.mass();
        let mut nb = 0;
        if o.max_area == -1. {
            nb = o.nb_parts;
            o.max_area = area / f64::from(nb);
            self.kind = FaceDivideKind::Area(o);
        }
        if area - o.max_area < CONFUSION {
            return Ok(false);
        }
        if nb == 0 {
            nb = (area / o.max_area).ceil() as i32;
        }
        let Some(SplitSurface { kind: SplitSurfaceKind::Area(parts), .. }) = &mut self.split_surface else { return Ok(false) };
        parts.nb_parts = nb;
        if o.by_number {
            parts.into_squares = true;
            parts.nb_u = o.nb_u;
            parts.nb_v = o.nb_v;
        }
        if !self.perform_with(area)? {
            return Ok(false);
        }
        let result = self.result.clone();
        if result.is_null() {
            return Err(Error::InvalidInput("ShapeUpgrade_FaceDivideArea::Perform: a face that could not be cut"));
        }
        if result.shape_type() == ShapeEnum::Face {
            return Ok(false);
        }
        let status = self.status;
        let ctx = self.tool.context();
        if !o.by_number {
            let copy = result.empty_copied();
            let mut modified = false;
            for x in Explorer::find(&result, ShapeEnum::Face) {
                let f = ctx.apply(&x);
                self.init(&as_f(&f));
                self.depth += 1;
                if self.depth > MAX_DEPTH {
                    self.depth = 0;
                    return Err(Error::InvalidInput("ShapeUpgrade_FaceDivideArea::Perform: the area of a face does not go down"));
                }
                let divided = self.perform()?;
                self.depth -= 1;
                if divided {
                    modified = true;
                    for y in Explorer::find(&self.result, ShapeEnum::Face) {
                        Builder.add(&copy, &y)?;
                    }
                } else {
                    Builder.add(&copy, &f)?;
                }
            }
            if modified {
                if matches!(copy.shape_type(), ShapeEnum::Wire | ShapeEnum::Shell) {
                    copy.set_closed(bt::is_closed(&copy));
                }
                ctx.replace(&result, &copy);
            }
        }
        self.status |= status;
        self.result = ctx.apply(&result);
        Ok(self.status(Status::Done))
    }
}

/// How far apart the two curves of a seam lie in U and V, and where the gap between them begins.
fn seam_distance(e: &Edge, f: &Face) -> Result<Option<(f64, f64, Pnt2d)>> {
    let sae = ShapeAnalysisEdge::new();
    let (c1, f1, l1) = sae.pcurve_face(e, f, false);
    let (c2, f2, l2) = sae.pcurve_face(&as_e(&e.as_shape().reversed()), f, false);
    let (Some(c1), Some(c2)) = (c1, c2) else { return Ok(None) };
    if Arc::ptr_eq(&c1, &c2) {
        return Ok(None);
    }
    let bounds = |c: &HCurve2d, f: f64, l: f64| -> Result<(f64, f64, f64, f64)> {
        let mut b = BndBox2d::new();
        ShapeAnalysisCurve::new().fill_bnd_box(c, f, l, 20, true, &mut b)?;
        b.get().map_err(|_| crate::Error::Construction("Bnd_Box2d is void"))
    };
    let (a, b) = (bounds(&c1, f1, l1)?, bounds(&c2, f2, l2)?);
    let gap = |min1: f64, max1: f64, min2: f64, max2: f64| if min1 < min2 { (max1, min2) } else { (max2, min1) };
    let ((xf, xl), (yf, yl)) = (gap(a.0, a.2, b.0, b.2), gap(a.1, a.3, b.1, b.3));
    Ok(Some((xl - xf, yl - yf, Pnt2d::new(xf, yf))))
}
