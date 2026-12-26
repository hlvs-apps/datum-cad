// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_Face: the wires of a face, their orientation, the seam and the bounds that a face lacks.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_bnd::{geom_bnd_lib2d, BndBox2d};
use occt_brepbuilder::tools::{compare_vertices, update};
use occt_brepbuilder2::brep_lib::make_face;
use occt_classify::fclass2d::FClass2d;
use occt_geom::geom2d::Line2d;
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorSurface, RectangularTrimmedSurface, SurfaceType};
use occt_gp::{Dir2d, Trsf2d};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{self as sa, adjust_by_period, adjust_to_period, HSurfaceAnalysis, ShapeAnalysisEdge, ShapeAnalysisWire};
use occt_shapeanalysis::shape_extend::CompositeSurface;
use occt_topo::State;

use crate::compose_shell::ShapeFixComposeShell;
use crate::intersection_tool::ShapeFixIntersectionTool;
use crate::root::ShapeFixRoot;
use crate::shapefix::least_edge_size;
use crate::wire::{analysis_of, is_one_of, ShapeFixWire};
use crate::Result;

/// The modes: -1 leaves the choice to the tool, 0 never, 1 always.
#[derive(Clone, Debug)]
pub struct FaceModes {
    pub fix_wire: i32,
    pub fix_orientation: i32,
    pub fix_add_natural_bound: i32,
    pub fix_missing_seam: i32,
    pub fix_small_area_wire: i32,
    pub remove_small_area_face: i32,
    pub fix_intersecting_wires: i32,
    pub fix_loop_wires: i32,
    pub fix_split_face: i32,
    pub auto_correct_precision: bool,
    pub fix_periodic_degenerated: i32,
}

impl Default for FaceModes {
    fn default() -> Self {
        FaceModes {
            fix_wire: -1,
            fix_orientation: -1,
            fix_add_natural_bound: -1,
            fix_missing_seam: -1,
            fix_small_area_wire: -1,
            remove_small_area_face: -1,
            fix_intersecting_wires: -1,
            fix_loop_wires: -1,
            fix_split_face: -1,
            auto_correct_precision: true,
            fix_periodic_degenerated: -1,
        }
    }
}

/// Which wires lie in which.
type MapWires = IndexedDataMapOfShape<Vec<Shape>>;

#[derive(Default)]
pub struct ShapeFixFace {
    pub root: ShapeFixRoot,
    pub modes: FaceModes,
    surf: Option<HSurfaceAnalysis>,
    face: Face,
    result: Shape,
    /// The face that was given, for the messages.
    shape: Shape,
    fix_wire: ShapeFixWire,
    fwd: bool,
    status: i32,
}

fn enc(s: Status) -> i32 {
    encode_status(s)
}
fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}
fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
fn is_plain(s: &Shape) -> bool {
    matches!(s.orientation(), Orientation::Forward | Orientation::Reversed)
}
/// A wire that bounds the face, not one that lies in it.
fn is_bound(s: &Shape) -> bool {
    s.shape_type() == ShapeEnum::Wire && is_plain(s)
}
fn empty_face(f: &Shape) -> Face {
    as_f(&f.empty_copied()).oriented(Orientation::Forward)
}
fn uv_infinite(s: &Surface) -> bool {
    let (a, b, c, d) = s.bounds();
    [a, b, c, d].into_iter().any(precision::is_infinite)
}

/// Moves the pcurve of an edge on a face, as Geom2d_Curve::Translate on the curve that the edge holds. A copy of an edge
/// holds the same curve as the edge, so the curve moves in all of `copies` that hold it.
fn translate_pcurve(edge: &Edge, face: &Face, du: f64, dv: f64, copies: &[Shape]) -> Result<()> {
    use occt_topo::brep::CurveRepresentation as Cr;
    let (Some(s), l) = bt::surface(face) else { return Ok(()) };
    let l = l.predivided(edge.location());
    let reversed = edge.orientation() == Orientation::Reversed;
    let old = edge.tshape().and_then(|t| t.edge_data()).and_then(|te| {
        te.curves.iter().find(|cr| cr.is_curve_on_surface_sl(Some(&s), &l)).and_then(|cr| match cr {
            Cr::CurveOnClosedSurface { pcurve2, .. } if reversed => Some(pcurve2.clone()),
            _ => cr.pcurve().cloned(),
        })
    });
    let Some(old) = old else { return Ok(()) };
    let mut t = Trsf2d::default();
    t.set_translation(&Vec2d::new(du, dv));
    let mut new = (*old).clone();
    new.transform(&t)?;
    let new = Arc::new(new);
    for e in std::iter::once(edge.as_shape()).chain(copies) {
        let holds = |cr: &Cr| match cr {
            Cr::CurveOnClosedSurface { pcurve, pcurve2, .. } => Arc::ptr_eq(pcurve, &old) || Arc::ptr_eq(pcurve2, &old),
            _ => cr.pcurve().is_some_and(|c| Arc::ptr_eq(c, &old)),
        };
        let Some(ts) = e.tshape() else { continue };
        if !ts.edge_data().is_some_and(|te| te.curves.iter().any(holds)) {
            continue;
        }
        let Some(mut te) = ts.edge_data_mut() else { continue };
        for cr in &mut te.curves {
            if let Cr::CurveOnClosedSurface { pcurve2, .. } = cr {
                if Arc::ptr_eq(pcurve2, &old) {
                    *pcurve2 = new.clone();
                }
            }
            if let Cr::CurveOnClosedSurface { pcurve, .. } | Cr::CurveOnSurface { pcurve, .. } = cr {
                if Arc::ptr_eq(pcurve, &old) {
                    *pcurve = new.clone();
                }
            }
        }
    }
    Ok(())
}

/// Shift2dWire.
fn shift_2d_wire(w: &Shape, f: &Face, vec: Vec2d, surf: &HSurfaceAnalysis, recompute3d: bool, context: Option<&HReShape>) -> Result<()> {
    let copies = context.map(|c| c.edges()).unwrap_or_default();
    let sae = ShapeAnalysisEdge::new();
    for e in TIter::new(w, false, true) {
        let edge = as_e(&e);
        if sae.pcurve_face(&edge, f, true).0.is_none() {
            continue;
        }
        translate_pcurve(&edge, f, vec.x(), vec.y(), &copies)?;
        if recompute3d {
            ShapeBuildEdge.remove_curve3d(&edge);
            ShapeBuildEdge.build_curve3d(&edge);
            if let (Some(c), cf, _) = sae.pcurve_face(&edge, f, true) {
                let p = surf.borrow().value_pnt2d(c.value(cf)?)?;
                Builder.update_vertex(&sae.first_vertex(&edge), &p, 0.)?;
            }
        }
    }
    Ok(())
}

/// CutInterval: takes an interval out of the free ones.
fn cut_interval(intervals: &mut Vec<(f64, f64)>, to_add: (f64, f64), period: f64) {
    if intervals.is_empty() {
        return;
    }
    for j in 0..2 {
        let mut i = 0;
        while i < intervals.len() {
            occt_parallel::tick();
            let interval = intervals[i];
            let shift = adjust_by_period(if j != 0 { to_add.0 } else { to_add.1 }, 0.5 * (interval.0 + interval.1), period);
            let add = (to_add.0 + shift, to_add.1 + shift);
            if add.1 <= interval.0 || add.0 >= interval.1 {
                i += 1;
                continue;
            }
            if add.0 > interval.0 {
                if add.1 < interval.1 {
                    intervals.insert(i, interval);
                    intervals[i + 1].0 = add.1;
                }
                intervals[i].1 = add.0;
            } else if add.1 < interval.1 {
                intervals[i].0 = add.1;
            } else {
                intervals.remove(i);
                continue;
            }
            i += 1;
        }
    }
}

/// FindBestInterval: the middle of the widest free interval.
fn find_best_interval(intervals: &[(f64, f64)]) -> f64 {
    let (mut shift, mut max) = (0., -1.);
    for i in intervals {
        if i.1 - i.0 > max {
            max = i.1 - i.0;
            shift = i.0 + 0.5 * max;
        }
    }
    shift
}

/// CheckWire: does the wire go round the surface in u or v (1 or -1), and is it degenerated? None when it does not.
fn check_wire(wire: &Shape, face: &Face, du: f64, dv: f64) -> Result<Option<(i32, i32, bool)>> {
    let sae = ShapeAnalysisEdge::new();
    let (mut x, mut y) = (0., 0.);
    let mut is_deg = true;
    for e in TIter::of(wire) {
        let edge = as_e(&e);
        if !bt::degenerated(&edge) {
            is_deg = false;
        }
        let (Some(c), f, l) = sae.pcurve_face(&edge, face, true) else { return Ok(None) };
        let (pl, pf) = (c.value(l)?, c.value(f)?);
        x += pl.x() - pf.x();
        y += pl.y() - pf.y();
    }
    let open = |v: f64, d: f64| {
        if (v.abs() - d).abs() < 0.1 * d {
            if v > 0. {
                1
            } else {
                -1
            }
        } else {
            0
        }
    };
    let (u, v) = (open(x, du), open(y, dv));
    Ok((u != 0 || v != 0).then_some((u, v, is_deg)))
}

/// A wire that goes round a surface and through its pole has the place where it does not close at the pole. It is made to begin
/// there, since it is cut from its beginning to its end.
fn begin_beside_gap(data: &mut WireData, face: &Face, period: f64) -> Result<()> {
    let sae = ShapeAnalysisEdge::new();
    let mut before: Option<Pnt2d> = None;
    for i in 1..=data.nb_edges() {
        let (Some(c), first, last) = sae.pcurve_face(&data.edge(i), face, true) else { return Ok(()) };
        if before.is_some_and(|p| c.value(first).is_ok_and(|q| p.distance(&q) > 0.5 * period)) {
            data.set_last(i - 1);
            break;
        }
        before = Some(c.value(last)?);
    }
    Ok(())
}

/// SplitWire: the closed parts of a wire.
fn split_wire(face: &Face, wire: &Shape, res: &mut Vec<Shape>) -> Result<()> {
    let sae = ShapeAnalysisEdge::new();
    let sewd = WireData::from_wire(&as_w(wire), true, true).0;
    let nb = sewd.nb_edges();
    let mut used = vec![false; nb as usize + 1];
    for i in 1..=nb {
        if used[i as usize] {
            continue;
        }
        used[i as usize] = true;
        let e1 = sewd.edge(i);
        let v0 = sae.first_vertex(&e1);
        let mut v1 = sae.last_vertex(&e1);
        let mut sewd1 = WireData::new();
        sewd1.add_edge(&e1, 0);
        let mut is_connected = true;
        let mut abandoned = false;
        for _ in 2..=nb {
            let next = (2..=nb).find(|&k| !used[k as usize] && sae.first_vertex(&sewd.edge(k)).is_same(&v1));
            let Some(k) = next else {
                is_connected = false;
                break;
            };
            let e2 = sewd.edge(k);
            sewd1.add_edge(&e2, 0);
            used[k as usize] = true;
            v1 = sae.last_vertex(&e2);
            if v1.is_same(&v0) {
                let (c1, mut a1, b1) = pcurve(&e1, face);
                let (c2, a2, mut b2) = pcurve(&e2, face);
                let (Some(c1), Some(c2)) = (c1, c2) else {
                    abandoned = true;
                    break;
                };
                if e1.orientation() == Orientation::Reversed {
                    a1 = b1;
                }
                if e2.orientation() == Orientation::Reversed {
                    b2 = a2;
                }
                let (p0, p1) = (c1.d0(a1)?, c2.d0(b2)?);
                let Some(s) = surface_of(face) else { return Ok(()) };
                let a = GeomAdaptorSurface::new(&s)?;
                let tol = max(tol_of(&v0)?, tol_of(&v1)?);
                let max_resolution = 2. * max(a.u_resolution(tol), a.v_resolution(tol));
                if p0.square_distance(&p1) < max_resolution {
                    res.push(sewd1.wire().into_shape());
                    break;
                }
            }
        }
        if abandoned {
            continue;
        }
        if !is_connected {
            res.push(sewd1.wire().into_shape());
        }
        if used[1..].iter().all(|&u| u) {
            break;
        }
    }
    Ok(())
}

/// isClosed2D: do the pcurves of the wire meet?
fn is_closed_2d(face: &Face, wire: &Wire) -> Result<bool> {
    let mut saw = ShapeAnalysisWire::from_wire_face(wire, face, CONFUSION)?;
    for i in 1..=saw.nb_edges() {
        let v = ShapeAnalysisEdge::new().first_vertex(&saw.edge(i));
        saw.set_precision(tol_of(&v)?);
        saw.check_gap_2d(i)?;
        if !saw.last_check_status(Status::Ok) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The box around the pcurves of a wire.
fn wire_box(wire: &Shape, face: &Face) -> Result<BndBox2d> {
    let mut b = BndBox2d::new();
    for e in TIter::of(wire) {
        let (Some(c), cf, cl) = pcurve(&as_e(&e), face) else { continue };
        let outside = matches!(&*c, Curve2d::BSpline(_)) && (cf < c.first_parameter() || cl > c.last_parameter());
        let gac = if outside { Geom2dAdaptorCurve::new(&c)? } else { Geom2dAdaptorCurve::with_bounds(&c, cf, cl)? };
        geom_bnd_lib2d::add_curve2d(&gac, CONFUSION, &mut b)?;
    }
    Ok(b)
}

/// What a wire is like after it was laid against the others.
#[derive(Clone, Copy, PartialEq)]
enum Side {
    /// It crosses others.
    Mixed,
    /// No other lies round it.
    Outer,
    /// It lies in another and goes round material as an outer one does.
    InnerLikeOuter,
    /// It lies in another and goes round a hole.
    Hole,
}

impl ShapeFixFace {
    pub fn new() -> Self {
        ShapeFixFace { fwd: true, ..Default::default() }
    }

    pub fn from_face(face: &Face) -> Result<Self> {
        let mut s = Self::new();
        s.init(face)?;
        Ok(s)
    }

    pub fn init(&mut self, face: &Face) -> Result<()> {
        self.status = 0;
        if let Some(s) = surface_of(face) {
            self.surf = Some(analysis_of(&s, is_one_of(face, &self.fix_wire.by_sectors))?);
        }
        self.fwd = face.orientation() != Orientation::Reversed;
        self.face = face.clone();
        self.shape = face.as_shape().clone();
        Ok(())
    }

    /// Init(surface, preci, fwd): a face without wires.
    pub fn init_surface(&mut self, surf: &HSurface, preci: f64, fwd: bool) -> Result<()> {
        self.status = 0;
        self.surf = Some(HSurfaceAnalysis::from_surface(surf)?);
        self.set_precision(preci);
        self.face = Builder.make_face(Some(surf.clone()), CONFUSION);
        self.fwd = fwd;
        if !fwd {
            self.face = self.face.oriented(Orientation::Reversed);
        }
        self.shape = self.face.as_shape().clone();
        Ok(())
    }

    pub fn clear_modes(&mut self) {
        self.modes = FaceModes::default();
    }

    pub fn set_context(&mut self, context: Option<HReShape>) {
        self.root.set_context(context);
    }

    fn context(&self) -> Option<HReShape> {
        self.root.context().cloned()
    }

    pub fn set_messages(&mut self, m: Option<HMessages>) {
        self.root.messages = m.clone();
        self.fix_wire.root.messages = m;
    }

    pub fn set_precision(&mut self, preci: f64) {
        self.root.set_precision(preci);
        self.fix_wire.set_precision(preci);
    }

    pub fn set_min_tolerance(&mut self, mintol: f64) {
        self.root.set_min_tolerance(mintol);
        self.fix_wire.root.set_min_tolerance(mintol);
    }

    pub fn set_max_tolerance(&mut self, maxtol: f64) {
        self.root.set_max_tolerance(maxtol);
        self.fix_wire.root.set_max_tolerance(maxtol);
    }

    pub fn fix_wire_tool(&mut self) -> &mut ShapeFixWire {
        &mut self.fix_wire
    }

    /// Face(): the last face that was worked on.
    pub fn face(&self) -> &Face {
        &self.face
    }

    /// Result(): the face, or several of them.
    pub fn result(&self) -> &Shape {
        &self.result
    }

    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    /// Add: a wire for a face that was made from a surface.
    pub fn add(&mut self, wire: &Wire) -> Result<()> {
        if !wire.is_null() {
            Builder.add(&self.face.oriented(Orientation::Forward), wire)?;
        }
        Ok(())
    }

    fn need_fix(flag: i32, need: bool) -> bool {
        ShapeFixRoot::need_fix(flag, need)
    }

    /// The face as the context has it now.
    fn applied(&self) -> Shape {
        match self.root.context() {
            Some(c) => c.apply(&self.face),
            None => self.face.as_shape().clone(),
        }
    }

    fn give_face_to_wire_tool(&mut self) -> Result<()> {
        match &self.surf {
            Some(s) => self.fix_wire.set_face_analysis(&self.face, s)?,
            None => self.fix_wire.set_face(&self.face)?,
        }
        Ok(())
    }

    /// The part of Perform that is done twice: each wire of the face through the wire tool. `second` for the time after
    /// a missing seam was put in.
    fn fix_wires(&mut self, second: bool, reordered: &mut IndexedDataMapOfShape<Shape>, is_fix_reorder: &mut bool) -> Result<(Shape, Face, bool, bool)> {
        let b = Builder;
        let ctx = self.context();
        let s = self.applied();
        let tmp_face = empty_face(&s);
        let mut fixed = false;
        let mut need_check_split_wire = false;
        if !second && self.modes.auto_correct_precision {
            let sav = self.root.precision();
            let size = least_edge_size(&s)?;
            let mut newpreci = min(sav, size / 2.);
            newpreci *= 1.00001;
            if sav > newpreci && newpreci > CONFUSION {
                self.set_precision(newpreci);
            }
        }
        for sub in TIter::new(&s, false, true) {
            if sub.shape_type() != ShapeEnum::Wire {
                b.add(&tmp_face, &sub)?;
                continue;
            }
            let mut wire = as_w(&sub);
            self.fix_wire.load(&wire);
            if self.fix_wire.nb_edges() == 0 {
                if self.fix_wire.wire_data().nb_non_manifold_edges() > 0 {
                    b.add(&tmp_face, &wire)?;
                } else {
                    fixed = true;
                    self.status |= enc(Status::Done5);
                }
                continue;
            }
            if self.fix_wire.perform()? {
                let st = self.fix_wire.statuses;
                let done = |s: i32| decode_status(s, Status::Done);
                if second {
                    *is_fix_reorder = done(st.reorder);
                    fixed = done(st.lacking) || done(st.self_intersection) || done(st.notches) || done(st.tails);
                } else {
                    *is_fix_reorder |= done(st.reorder);
                    fixed = done(st.small) || done(st.connected) || done(st.edge_curves) || done(st.notches) || done(st.tails) || done(st.degenerated) || done(st.closed);
                }
                let w = self.fix_wire.wire();
                if fixed {
                    if let Some(c) = &ctx {
                        c.replace(&wire, &w);
                    }
                    if !second && self.fix_wire.nb_edges() == 0 {
                        self.status |= enc(Status::Done5);
                        continue;
                    }
                } else if !wire.is_same(&w) {
                    bind(reordered, &wire, w.as_shape().clone());
                }
                wire = w;
            }
            if !second {
                b.add(&tmp_face, &wire)?;
                continue;
            }
            need_check_split_wire |= self.fix_wire.status_removed_segment();
            let mut loops = Vec::new();
            if Self::need_fix(self.modes.fix_loop_wires, true) && self.fix_loop_wire(&mut loops)? {
                if loops.len() > 1 {
                    self.root.warn(&wire, "FixAdvFace.FixLoopWire.MSG0");
                }
                self.status |= enc(Status::Done7);
                fixed = true;
                for l in &loops {
                    b.add(&tmp_face, l)?;
                }
            } else {
                b.add(&tmp_face, &wire)?;
            }
        }
        Ok((s, tmp_face, fixed, need_check_split_wire))
    }

    pub fn perform(&mut self) -> Result<bool> {
        self.status = enc(Status::Ok);
        let ctx = self.context();
        self.fix_wire.set_context(ctx.clone());
        if let Some(c) = &ctx {
            let applied = c.apply(&self.face);
            if applied.is_null() || applied.shape_type() != ShapeEnum::Face {
                self.result = applied;
                return Ok(false);
            }
        }
        let b = Builder;
        let init_face = self.face.as_shape().clone();
        let mut is_fix_reorder = false;
        let mut is_replaced = false;
        let mut reordered = IndexedDataMapOfShape::new();
        let sav_preci = self.root.precision();
        let oriented = |f: Face, fwd: bool| if fwd { f } else { f.oriented(Orientation::Reversed) };

        // The wires, but not yet lacking pieces and crossings: the seam may still be missing.
        if Self::need_fix(self.modes.fix_wire, true) {
            self.give_face_to_wire_tool()?;
            let sav = (self.fix_wire.modes.fix_lacking, self.fix_wire.modes.fix_self_intersection);
            (self.fix_wire.modes.fix_lacking, self.fix_wire.modes.fix_self_intersection) = (0, 0);
            let done = self.fix_wires(false, &mut reordered, &mut is_fix_reorder);
            (self.fix_wire.modes.fix_lacking, self.fix_wire.modes.fix_self_intersection) = sav;
            let (s, tmp_face, fixed, _) = done?;
            let tmp_face = oriented(tmp_face, self.fwd);
            if fixed {
                if let Some(c) = &ctx {
                    c.replace(&s, &tmp_face);
                }
                is_replaced = true;
            }
            if fixed || is_fix_reorder {
                self.face = tmp_face;
                if !decode_status(self.fix_wire.statuses.reorder, Status::Done5) {
                    self.status |= enc(Status::Done1);
                }
            }
        }
        self.result = self.face.as_shape().clone();
        let sav_shape = self.face.as_shape().clone();

        if Self::need_fix(self.modes.fix_periodic_degenerated, true) {
            self.fix_periodic_degenerated()?;
        }
        if Self::need_fix(self.modes.fix_missing_seam, true) && self.fix_missing_seam()? {
            self.status |= enc(Status::Done3);
        }

        let faces: Vec<Shape> = Explorer::find(&self.result, ShapeEnum::Face).collect();
        for f in faces {
            self.face = as_f(&f);
            let mut need_check_split_wire = false;
            if Self::need_fix(self.modes.fix_wire, true) {
                self.give_face_to_wire_tool()?;
                let m = &mut self.fix_wire.modes;
                let sav = (m.fix_small, m.fix_connected, m.fix_edge_curves, m.fix_degenerated);
                (m.fix_small, m.fix_connected, m.fix_edge_curves, m.fix_degenerated) = (0, 0, 0, 0);
                let done = self.fix_wires(true, &mut reordered, &mut is_fix_reorder);
                let m = &mut self.fix_wire.modes;
                (m.fix_small, m.fix_connected, m.fix_edge_curves, m.fix_degenerated) = sav;
                let (s, tmp_face, fixed, check) = done?;
                need_check_split_wire = check;
                if fixed {
                    let tmp_face = oriented(tmp_face, self.fwd);
                    if let Some(c) = &ctx {
                        if !is_replaced && !init_face.is_same(&self.result) {
                            c.replace(&init_face, &sav_shape);
                        }
                        c.replace(&s, &tmp_face);
                    }
                    self.face = tmp_face;
                    self.status |= enc(Status::Done1);
                }
            }
            // A wire that lost a piece may be several now.
            if need_check_split_wire {
                let s = self.applied();
                let tmp_face = empty_face(&s);
                let mut wires = Vec::new();
                let mut nbw = 0;
                for sub in TIter::new(&s, false, true) {
                    if is_bound(&sub) {
                        nbw += 1;
                        split_wire(&tmp_face, &sub, &mut wires)?;
                    } else {
                        b.add(&tmp_face, &sub)?;
                    }
                }
                if nbw < wires.len() {
                    for w in &wires {
                        b.add(&tmp_face, w)?;
                    }
                    if let Some(c) = &ctx {
                        c.replace(&s, &tmp_face);
                    }
                    self.status |= enc(Status::Done8);
                    self.face = tmp_face;
                }
            }
            if self.fix_wires_two_coinc_edges()? {
                self.status |= enc(Status::Done7);
            }
            if Self::need_fix(self.modes.fix_intersecting_wires, true) && self.fix_intersecting_wires()? {
                self.status |= enc(Status::Done6);
            }
            let mut map_wires = MapWires::new();
            if Self::need_fix(self.modes.fix_orientation, true) && self.fix_orientation_map(&mut map_wires)? {
                self.status |= enc(Status::Done2);
            }
            update(&self.face);
            let mut need_split = true;
            if self.fix_add_natural_bound()? {
                need_split = false;
                self.status |= enc(Status::Done5);
            }
            if Self::need_fix(self.modes.fix_split_face, true) && need_split && map_wires.extent() > 1 && self.fix_split_face(&map_wires)? {
                self.status |= enc(Status::Done8);
            }
        }
        self.set_precision(sav_preci);
        let faces: Vec<Shape> = Explorer::find(&self.result, ShapeEnum::Face).collect();
        for f in faces {
            self.face = as_f(&f);
            if Self::need_fix(self.modes.fix_small_area_wire, false) {
                let remove = Self::need_fix(self.modes.remove_small_area_face, false);
                if self.fix_small_area_wire(remove)? {
                    self.status |= enc(Status::Done4);
                }
            }
        }
        match &ctx {
            Some(c) => {
                if self.status(Status::Done) && !is_replaced && !init_face.is_same(&sav_shape) {
                    if !reordered.is_empty() {
                        for w in TIter::new(&init_face, false, true) {
                            let mut cur = w;
                            let mut left = reordered.extent();
                            while let (Some(f), true) = (reordered.seek(&cur), left > 0) {
                                occt_parallel::tick();
                                c.replace(&cur, f);
                                cur = f.clone();
                                left -= 1;
                            }
                        }
                    }
                    c.replace(&init_face, &sav_shape);
                }
                self.result = c.apply(&init_face);
            }
            None => {
                if !self.status(Status::Done) {
                    self.result = init_face;
                }
            }
        }
        Ok(self.status(Status::Done))
    }

    /// isNeedAddNaturalBound: a sphere or a torus whose wires are all holes.
    fn is_need_add_natural_bound(&self, wires: &[Shape]) -> Result<bool> {
        if !Self::need_fix(self.modes.fix_add_natural_bound, true) {
            return Ok(false);
        }
        if let Some(s) = &self.surf {
            let s = s.borrow();
            let a = s.adaptor3d();
            if !((a.is_u_periodic() && a.is_v_periodic()) || a.get_type() == SurfaceType::Sphere) {
                return Ok(false);
            }
        }
        if sa::is_outer_bound(&self.face)? {
            return Ok(false);
        }
        for w in wires {
            for e in TIter::of(w) {
                let e = as_e(&e);
                if bt::degenerated(&e) || bt::is_closed_on_face(&e, &self.face) {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// FixAddNaturalBound: a face without an outer wire gets the bounds of its surface.
    pub fn fix_add_natural_bound(&mut self) -> Result<bool> {
        let Some(handle) = self.surf.clone() else { return Ok(false) };
        let ctx = self.context();
        self.face = as_f(&self.applied());
        let b = Builder;
        let (mut ws, vs): (Vec<Shape>, Vec<Shape>) = TIter::new(&self.face, false, true).partition(is_bound);
        let gs = handle.borrow().surface().clone();
        if ws.is_empty() && !uv_infinite(&gs) {
            let new_face = make_face(&gs, CONFUSION)?.face_result()?.oriented(self.face.orientation());
            if let Some(c) = &ctx {
                c.replace(&self.face, &new_face);
            }
            self.face = new_face;
            for e in Explorer::find(&self.face, ShapeEnum::Edge) {
                self.fix_wire.fix_edge.fix_vertex_tolerance_face(&as_e(&e), &self.face)?;
            }
            self.root.warn(&self.face, "FixAdvFace.FixOrientation.MSG0");
            update(&self.face);
            self.result = self.face.as_shape().clone();
            return Ok(true);
        }
        if !self.is_need_add_natural_bound(&ws)? {
            return Ok(false);
        }
        // The seams go where the holes leave the most room.
        let (uclosed, vclosed) = {
            let mut s = handle.borrow_mut();
            (s.is_u_closed(-1.)?, s.is_v_closed(-1.)?)
        };
        let (suf, sul, svf, svl) = handle.borrow().bounds();
        let mut int_u = vec![(suf, sul)];
        let mut int_v = vec![(svf, svl)];
        let mut centers = Vec::new();
        let mut nb = ws.len();
        for w in &ws {
            let wire_face = as_f(&self.face.empty_copied());
            b.add(&wire_face, w)?;
            let (umin, umax, vmin, vmax) = sa::get_face_uv_bounds(&wire_face)?;
            if uclosed {
                cut_interval(&mut int_u, (umin, umax), sul - suf);
            }
            if vclosed {
                cut_interval(&mut int_v, (vmin, vmax), svl - svf);
            }
            centers.push((0.5 * (umin + umax), 0.5 * (vmin + vmax)));
        }
        let shift = (if uclosed { find_best_interval(&int_u) } else { 0. }, if vclosed { find_best_interval(&int_v) } else { 0. });
        let center = (shift.0 + 0.5 * (sul - suf), shift.1 + 0.5 * (svl - svf));
        for (w, c) in ws.iter().zip(&centers) {
            let du = if uclosed { adjust_by_period(c.0, center.0, sul - suf) } else { 0. };
            let dv = if vclosed { adjust_by_period(c.1, center.1, svl - svf) } else { 0. };
            shift_2d_wire(w, &self.face, Vec2d::new(du, dv), &handle, false, self.root.context())?;
        }
        let (Some(surf), l) = bt::surface(&self.face) else { return Ok(false) };
        let ftmp = make_face(&surf, CONFUSION)?.face_result()?.located(l);
        for w in TIter::new(&ftmp, false, true) {
            if w.shape_type() != ShapeEnum::Wire {
                continue;
            }
            if (shift.0 * shift.0 + shift.1 * shift.1).sqrt() >= P_CONFUSION {
                shift_2d_wire(&w, &self.face, Vec2d::new(shift.0, shift.1), &handle, true, self.root.context())?;
            }
            ws.push(w);
        }
        // On a sphere a hole that touches a pole becomes a part of the new bound.
        if matches!(*gs, Surface::Sphere(_)) && ws.len() == nb + 1 {
            let mut bnd = WireData::from_wire(&as_w(&ws[nb]), true, true).0;
            let sae = ShapeAnalysisEdge::new();
            let mut i = 0;
            while i < nb {
                occt_parallel::tick();
                let mut sbwd = WireData::from_wire(&as_w(&ws[i]), true, true).0;
                let mut joined = false;
                for j in 1..=sbwd.nb_edges() {
                    let ej = sbwd.edge(j);
                    if !bt::degenerated(&ej) {
                        continue;
                    }
                    let v = sae.first_vertex(&ej);
                    let k = (1..=bnd.nb_edges()).find(|&k| {
                        let e = bnd.edge(k);
                        bt::degenerated(&e) && compare_vertices(&v, &sae.first_vertex(&e))
                    });
                    let Some(k) = k else { continue };
                    b.degenerated(&ej, false)?;
                    b.degenerated(&bnd.edge(k), false)?;
                    sbwd.set_last(j);
                    bnd.add_wire_data(&sbwd, k + 1);
                    ws.remove(i);
                    nb -= 1;
                    self.give_face_to_wire_tool()?;
                    self.fix_wire.load_wire_data(bnd.clone());
                    self.fix_wire.fix_connected(-1.)?;
                    self.fix_wire.fix_degenerated()?;
                    bnd = self.fix_wire.wire_data().clone();
                    if let Some(last) = ws.last_mut() {
                        *last = bnd.wire().into_shape();
                    }
                    joined = true;
                    break;
                }
                if !joined {
                    i += 1;
                }
            }
        }
        let mut s = empty_face(&self.face);
        for x in ws.iter().chain(&vs) {
            b.add(&s, x)?;
        }
        if !self.fwd {
            s = s.oriented(Orientation::Reversed);
        }
        if let Some(c) = &ctx {
            c.replace(&self.face, &s);
        }
        self.face = s;
        update(&self.face);
        self.root.warn(&self.face, "FixAdvFace.FixOrientation.MSG0");
        Ok(true)
    }

    pub fn fix_orientation(&mut self) -> Result<bool> {
        self.fix_orientation_map(&mut MapWires::new())
    }

    /// FixOrientation: outer wires go round the material, holes the other way. `map_wires` gets, for each outer wire,
    /// the wires that lie in it.
    pub fn fix_orientation_map(&mut self, map_wires: &mut MapWires) -> Result<bool> {
        let mut done = false;
        let ctx = self.context();
        self.face = as_f(&self.applied());
        let b = Builder;
        let sae = ShapeAnalysisEdge::new();
        let mut ws: Vec<Shape> = Vec::new();
        let mut all: Vec<Shape> = Vec::new();
        for w in TIter::new(&self.face, false, true) {
            if w.shape_type() == ShapeEnum::Vertex || !is_plain(&w) {
                all.push(w);
                continue;
            }
            // Only a wire with a single edge is measured.
            let edges: Vec<Shape> = TIter::new(&w, false, true).take(2).collect();
            let length = match &edges[..] {
                [] => 0.,
                [e] => {
                    let mut length = 0.;
                    if let (Some(c), first, last) = sae.curve3d(&as_e(e), true) {
                        const NB_CONTROL: i32 = 10;
                        let mut prev = c.value(first)?.xyz();
                        for j in 1..NB_CONTROL {
                            let prm = (f64::from(NB_CONTROL - 1 - j) * first + f64::from(j) * last) / f64::from(NB_CONTROL - 1);
                            let curr = c.value(prm)?.xyz();
                            length += curr.subtracted(prev).modulus();
                            prev = curr;
                        }
                    }
                    length
                }
                _ => precision::REAL_LAST,
            };
            if length > CONFUSION {
                ws.push(w.clone());
                all.push(w);
            } else {
                done = true;
            }
        }
        let nb = ws.len();
        if nb == 0 {
            return Ok(false);
        }
        let is_add_natural_bounds = self.is_need_add_natural_bound(&ws)?;
        let mut nb_reversed = 0;
        let messages = self.root.messages.clone();
        let reversed = |w: &Shape, face: &Face| {
            let mut wd = WireData::from_wire(&as_w(w), true, true).0;
            wd.reverse_on_face(face);
            // OCCT makes the wire once more for the message.
            if let Some(m) = &messages {
                m.send(&wd.wire(), "FixAdvFace.FixOrientation.MSG5");
            }
            wd.wire().into_shape()
        };
        if nb == 1 {
            let af = empty_face(&self.face);
            b.add(&af, &ws[0])?;
            if !is_add_natural_bounds && !sa::is_outer_bound(&af)? {
                ws[0] = reversed(&ws[0], &self.face);
                done = true;
            }
        } else if let Some(handle) = self.surf.clone() {
            let (uclosed, vclosed) = {
                let mut s = handle.borrow_mut();
                (s.is_u_closed(-1.)?, s.is_v_closed(-1.)?)
            };
            let (suf, sul, svf, svl) = handle.borrow().bounds();
            let (u_range, v_range) = (sul - suf, svl - svf);
            let mut mw = MapWires::new();
            let mut si: IndexedDataMapOfShape<Side> = IndexedDataMapOfShape::new();
            let mut map_int_wires = MapOfShape::new();
            // The boxes round the wires, brought to the period of the first.
            let mut boxes: Vec<BndBox2d> = Vec::new();
            let mut middle: Option<(f64, f64)> = None;
            for w in &ws {
                let mut bx = wire_box(w, &self.face)?;
                let (xmin, ymin, xmax, ymax) = bx.get().map_err(|_| crate::Error::Construction("Bnd_Box2d is void"))?;
                match middle {
                    None => middle = Some(((xmin + xmax) * 0.5, (ymin + ymax) * 0.5)),
                    Some((u, v)) => {
                        let xs = if uclosed { adjust_by_period(0.5 * (xmin + xmax), u, u_range) } else { 0. };
                        let ys = if vclosed { adjust_by_period(0.5 * (ymin + ymax), v, v_range) } else { 0. };
                        bx.update(xmin + xs, ymin + ys, xmax + xs, ymax + ys);
                    }
                }
                boxes.push(bx);
            }
            for i in 0..nb {
                let aw = ws[i].clone();
                let af = empty_face(&self.face);
                b.add(&af, &aw)?;
                let clas = FClass2d::new(&af, P_CONFUSION)?;
                let staout = clas.perform_infinite_point()?;
                let mut sta = State::Out;
                let mut int_wires: Vec<Shape> = Vec::new();
                let mut wire_it = 0;
                for sh2 in &all {
                    let mut crossing = false;
                    wire_it += 1;
                    if aw.is_equal(sh2) {
                        continue;
                    }
                    let mut stb = State::Unknown;
                    if sh2.shape_type() == ShapeEnum::Vertex {
                        wire_it -= 1;
                        let p = handle.borrow_mut().value_of_uv(point_of(&as_v(sh2))?, CONFUSION)?;
                        stb = clas.perform(&p, false)?;
                        if stb == staout && uclosed {
                            stb = clas.perform(&Pnt2d::new(p.x() + u_range, p.y()), false)?;
                        }
                        if stb == staout && vclosed {
                            stb = clas.perform(&Pnt2d::new(p.x(), p.y() + v_range), false)?;
                        }
                    } else if sh2.shape_type() == ShapeEnum::Wire {
                        if boxes.get(wire_it - 1).is_some_and(|x| x.is_out(&boxes[i])) {
                            continue;
                        }
                        let mut check_shift = true;
                        for e in TIter::of(sh2) {
                            let (Some(cw), cf, cl) = pcurve(&as_e(&e), &self.face) else { continue };
                            let unp = cw.value((cf + cl) / 2.)?;
                            let ste = clas.perform(&unp, false)?;
                            if matches!(ste, State::Out | State::In) {
                                if stb == State::Unknown {
                                    stb = ste;
                                } else if stb != ste {
                                    crossing = true;
                                    break;
                                }
                            }
                            if stb != staout || !check_shift {
                                continue;
                            }
                            // Perhaps it lies in this one a period further.
                            check_shift = false;
                            let mut tries: Vec<(f64, f64)> = Vec::new();
                            if uclosed {
                                tries.extend([(u_range, 0.), (-u_range, 0.)]);
                            }
                            if vclosed {
                                tries.extend([(0., v_range), (0., -v_range)]);
                            }
                            if uclosed && vclosed {
                                tries.extend([(-u_range, -v_range), (-u_range, v_range), (u_range, -v_range), (u_range, v_range)]);
                            }
                            for (du, dv) in tries {
                                let unp1 = Pnt2d::new(unp.x() + du, unp.y() + dv);
                                if clas.perform(&unp1, false)? != staout {
                                    stb = if stb == State::In { State::Out } else { State::In };
                                    shift_2d_wire(sh2, &self.face, Vec2d::from_points(&unp, &unp1), &handle, false, self.root.context())?;
                                    break;
                                }
                            }
                        }
                        if crossing {
                            sta = State::Unknown;
                            bind(&mut si, &aw, Side::Mixed);
                        }
                    }
                    if stb == staout {
                        sta = State::In;
                    } else {
                        int_wires.push(sh2.clone());
                        map_int_wires.add(sh2);
                    }
                    if crossing {
                        break;
                    }
                }
                if sta == State::Unknown {
                    self.root.warn(&aw, "FixAdvFace.FixOrientation.MSG11");
                    continue;
                }
                bind(&mut mw, &aw, int_wires.clone());
                if sta == State::Out {
                    if staout == State::In {
                        ws[i] = reversed(&aw, &self.face);
                        nb_reversed += 1;
                        done = true;
                    }
                    bind(&mut si, &ws[i], Side::Outer);
                    bind(map_wires, &ws[i], int_wires);
                } else {
                    bind(&mut si, &aw, if staout == State::Out { Side::InnerLikeOuter } else { Side::Hole });
                }
            }
            for w in ws.iter_mut() {
                let side = si.seek(w).copied().ok_or(crate::Error::OutOfRange("NCollection_DataMap::Find"))?;
                if !matches!(side, Side::InnerLikeOuter | Side::Hole) {
                    continue;
                }
                // Not in another: a second outer wire. In another: a hole.
                let is_inner = map_int_wires.contains(w);
                if !is_inner {
                    let iw = mw.seek(w).cloned().unwrap_or_default();
                    if side == Side::Hole {
                        *w = reversed(w, &self.face);
                        nb_reversed += 1;
                        done = true;
                    }
                    bind(map_wires, w, iw);
                } else if side == Side::InnerLikeOuter {
                    *w = reversed(w, &self.face);
                    nb_reversed += 1;
                    done = true;
                }
            }
        }
        // All wires turned: they are the holes in a face whose bounds are still missing.
        if is_add_natural_bounds && nb == nb_reversed {
            done = false;
        }
        if done {
            let mut s = empty_face(&self.face);
            for w in &ws {
                b.add(&s, w)?;
            }
            if nb < all.len() {
                for x in all.iter().filter(|x| !is_bound(x)) {
                    b.add(&s, x)?;
                }
            }
            if !self.fwd {
                s = s.oriented(Orientation::Reversed);
            }
            if let Some(c) = &ctx {
                c.replace(&self.face, &s);
            }
            self.face = s;
            update(&self.face);
        }
        Ok(done)
    }

    /// FixMissingSeam: two wires that go round a closed surface get a seam between them.
    pub fn fix_missing_seam(&mut self) -> Result<bool> {
        let Some(handle) = self.surf.clone() else { return Ok(false) };
        let (uclosed, vclosed) = {
            let mut s = handle.borrow_mut();
            (s.is_u_closed(-1.)?, s.is_v_closed(-1.)?)
        };
        if !uclosed && !vclosed {
            return Ok(false);
        }
        self.face = as_f(&self.applied());
        let gs = handle.borrow().surface().clone();
        if let Surface::BSpline(b) = &*gs {
            if !b.is_u_periodic() && !b.is_v_periodic() {
                return Ok(false);
            }
        }
        let (mut suf, mut sul, mut svf, mut svl) = handle.borrow().bounds();
        let (fu1, fu2, fv1, fv2) = occt_bnd::brep_bnd_lib::uv_bounds(&self.face)?;
        for (sf, sl, f1, f2) in [(&mut suf, &mut sul, fu1, fu2), (&mut svf, &mut svl, fv1, fv2)] {
            if precision::is_infinite(*sf) || precision::is_infinite(*sl) {
                if precision::is_infinite(*sf) {
                    *sf = f1;
                }
                if precision::is_infinite(*sl) {
                    *sl = f2;
                }
                if (*sl - *sf).abs() < P_CONFUSION {
                    if precision::is_infinite(*sf) {
                        *sf -= 1000.;
                    } else {
                        *sl += 1000.;
                    }
                }
            }
        }
        let u_range = min((sul - suf).abs(), INFINITE);
        let v_range = min((svl - svf).abs(), INFINITE);
        let (mut ws, non_manif): (Vec<Shape>, Vec<Shape>) = TIter::new(&self.face, false, true).partition(is_bound);
        // The two wires that go round; how, and whether they are degenerated.
        let (mut w1, mut w2) = (Shape::default(), Shape::default());
        let (mut ismodeu, mut ismodev) = (0, 0);
        let (mut isdeg1, mut isdeg2) = (0, 0);
        let mut i = 1;
        while i <= ws.len() {
            occt_parallel::tick();
            let wire = ws[i - 1].clone();
            let Some((isuopen, isvopen, isdeg)) = check_wire(&wire, &self.face, u_range, v_range)? else {
                i += 1;
                continue;
            };
            let deg_index = if isdeg { i } else { 0 };
            if w1.is_null() {
                w1 = wire;
                (ismodeu, ismodev, isdeg1) = (isuopen, isvopen, deg_index);
            } else if w2.is_null() {
                if ismodeu == -isuopen && ismodev == -isvopen {
                    w2 = wire;
                    isdeg2 = deg_index;
                } else if ismodeu == isuopen && ismodev == isvopen {
                    w2 = wire;
                    // OCCT keeps the truth value where the index belongs.
                    isdeg2 = usize::from(isdeg);
                    if isdeg1 != 0 {
                        w1.reverse();
                        ismodeu = -ismodeu;
                        ismodev = -ismodev;
                    } else {
                        w2.reverse();
                    }
                }
            } else if isdeg || isdeg1 != 0 || isdeg2 != 0 {
                ws.remove(
                    if isdeg {
                        i
                    } else if isdeg2 != 0 {
                        isdeg2
                    } else {
                        isdeg1
                    } - 1,
                );
                w1.nullify();
                w2.nullify();
                i = 1;
                continue;
            }
            i += 1;
        }
        let b = Builder;
        let torus = match &*gs {
            Surface::Torus(t) => Some((t.major_radius(), t.minor_radius())),
            _ => None,
        };
        let is_degenerated_tor = torus.is_some_and(|(a, b)| a < b) && w2.is_null();
        if w1.is_null() {
            return Ok(false);
        }
        if w2.is_null() {
            // The other wire is the singular point of the surface.
            let same = |a: (f64, f64), b: (f64, f64)| -> Result<bool> {
                let s = handle.borrow();
                Ok(s.value(a.0, a.1)?.distance(&s.value(b.0, b.1)?) < CONFUSION)
            };
            let is_spline = matches!(*gs, Surface::BSpline(_));
            // Of two poles that is meant which is on the left of the wire. OCCT takes the first one of a spline.
            let by_sectors = self.fix_wire.goes_by_sectors();
            let (p, d, range);
            if let (true, Some((ra, ri)), true) = (ismodeu != 0, torus, is_degenerated_tor) {
                let phi = (-ra / ri).acos();
                p = Pnt2d::new(0., if ismodeu > 0 { PI + phi } else { phi });
                d = (-f64::from(ismodeu), 0.);
                range = 2. * PI;
            } else if ismodeu != 0 && matches!(*gs, Surface::Sphere(_)) {
                p = Pnt2d::new(if ismodeu < 0 { 0. } else { 2. * PI }, f64::from(ismodeu) * 0.5 * PI);
                d = (-f64::from(ismodeu), 0.);
                range = 2. * PI;
            } else if ismodev != 0 && is_spline {
                let is_pole = |&u: &f64| same((u, svf), (u, (svf + svl) / 2.));
                let sides = if by_sectors && ismodev < 0 { [sul, suf] } else { [suf, sul] };
                let mut found = None;
                for u in sides {
                    if is_pole(&u)? {
                        found = Some(u);
                        break;
                    }
                }
                let Some(u) = found else { return Ok(false) };
                p = Pnt2d::new(u, if ismodev < 0 { 0. } else { v_range });
                d = (0., -f64::from(ismodev));
                range = v_range;
            } else if ismodeu != 0 && is_spline {
                let is_pole = |&v: &f64| same((if v == svl { sul } else { suf }, v), ((suf + sul) / 2., v));
                let sides = if by_sectors && ismodeu > 0 { [svl, svf] } else { [svf, svl] };
                let mut found = None;
                for v in sides {
                    if is_pole(&v)? {
                        found = Some(v);
                        break;
                    }
                }
                let Some(v) = found else { return Ok(false) };
                p = Pnt2d::new(if ismodeu < 0 { 0. } else { u_range }, v);
                d = (-f64::from(ismodeu), 0.);
                range = u_range;
            } else if ismodeu != 0 && torus.is_none() && by_sectors {
                // OCCT leaves such a face as it is.
                let mut surf = handle.borrow_mut();
                let side = f64::from(ismodeu);
                // A wire that ends a little before a pole has gone up to it.
                const LITTLE: f64 = 1e-3;
                let end_of_wire = side * (if ismodeu > 0 { fv2 } else { fv1 }) + LITTLE * (fv2 - fv1) + P_CONFUSION;
                let mut beyond = Vec::new();
                for i in 1..=surf.nb_singularities(self.root.precision())? {
                    let Some((_, _, first, _, _, _, false)) = surf.singularity(i)? else { continue };
                    let v = side * first.y();
                    if v > end_of_wire {
                        beyond.push(v);
                    }
                }
                let Some(v) = beyond.into_iter().min_by(f64::total_cmp) else { return Ok(false) };
                p = Pnt2d::new(if ismodeu < 0 { suf } else { sul }, side * v);
                d = (-side, 0.);
                range = u_range;
            } else {
                return Ok(false);
            }
            let line = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p, Dir2d::new(d.0, d.1)?)));
            let edge = b.make_edge_empty();
            b.degenerated(&edge, true)?;
            b.update_edge_pcurve_face(&edge, Some(line), &self.face, CONFUSION)?;
            b.range_face(&edge, &self.face, 0., range)?;
            let v = b.make_vertex(&handle.borrow().value(p.x(), p.y())?, CONFUSION);
            b.add(&edge, &v.oriented(Orientation::Forward))?;
            b.add(&edge, &v.oriented(Orientation::Reversed))?;
            let w = b.make_wire();
            b.add(&w, &edge)?;
            w2 = w.into_shape();
            ws.push(w2.clone());
        }
        let (mut uf, mut vf) = (suf, svf);
        // The coordinate across the wires.
        let coord = usize::from(ismodeu != 0);
        let isneg = f64::from(if ismodeu != 0 { ismodeu } else { -ismodev });
        let period = if ismodeu != 0 { u_range } else { v_range };
        let bounds_of = |w: &Shape, f: &Face| -> Result<(f64, f64)> {
            let s = as_f(&f.empty_copied());
            b.add(&s, w)?;
            let (a, b, c, d) = sa::get_face_uv_bounds(&s)?;
            Ok([(a, b), (c, d)][coord])
        };
        let mut m1 = bounds_of(&w1, &self.face)?;
        let m2 = bounds_of(&w2, &self.face)?;
        if !vclosed || !uclosed || is_degenerated_tor {
            let delta_other = 0.5 * (m2.0 + m2.1) - 0.5 * (m1.0 + m1.1);
            if delta_other * isneg < 0. {
                w1.reverse();
                w2.reverse();
            }
        }
        let mut sfw = ShapeFixWire::new();
        sfw.set_face_analysis(&self.face, &handle)?;
        sfw.set_precision(self.root.precision());
        let mut ordered = |w: &Shape| -> Result<WireData> {
            sfw.load_wire_data(WireData::from_wire(&as_w(w), true, true).0);
            sfw.fix_reorder(false)?;
            let mut data = sfw.wire_data().clone();
            if self.fix_wire.goes_by_sectors() {
                begin_beside_gap(&mut data, &self.face, period)?;
            }
            Ok(data)
        };
        let (wd1, wd2) = (ordered(&w1)?, ordered(&w2)?);
        let (w11, w21) = (wd1.wire().into_shape(), wd2.wire().into_shape());
        let tmp_f = empty_face(&self.face);
        for w in &ws {
            let wire = if w.is_same(&w1) {
                w11.clone()
            } else if w.is_same(&w2) {
                w21.clone()
            } else {
                let curface = as_f(&tmp_f.empty_copied());
                b.add(&curface, w)?;
                if sa::is_outer_bound(&curface.oriented(self.face.orientation()))? {
                    w.reversed()
                } else {
                    w.clone()
                }
            };
            b.add(&tmp_f, &wire)?;
        }
        let tmp_f = tmp_f.oriented(self.face.orientation());
        let sae = ShapeAnalysisEdge::new();
        if uclosed && vclosed && !is_degenerated_tor {
            // On a torus the second wire goes on the right side of the first, and the others between them.
            let shiftw2 = adjust_by_period(0.5 * (m2.0 + m2.1), 0.5 * (m1.0 + m1.1 + isneg * (period + P_CONFUSION)), period);
            m1.0 = min(m1.0, m2.0 + shiftw2);
            m1.1 = max(m1.1, m2.1 + shiftw2);
            for w in TIter::new(&tmp_f, false, true) {
                if w.shape_type() != ShapeEnum::Wire || w.is_equal(&w11) {
                    continue;
                }
                let shift = if w.is_equal(&w21) {
                    shiftw2
                } else {
                    let m = bounds_of(&w, &tmp_f)?;
                    adjust_by_period(0.5 * (m.0 + m.1), 0.5 * (m1.0 + m1.1), period)
                };
                if shift != 0. {
                    let copies = self.root.context().map(|c| c.edges()).unwrap_or_default();
                    let (du, dv) = if coord == 0 { (shift, 0.) } else { (0., shift) };
                    for e in TIter::of(&w) {
                        translate_pcurve(&as_e(&e), &tmp_f, du, dv, &copies)?;
                    }
                }
            }
            if m1.1 - m1.0 <= period {
                let other = 0.5 * (m1.0 + m1.1 - period);
                if ismodeu != 0 {
                    vf = other;
                } else {
                    uf = other;
                }
            }
        }
        // The seam starts in a vertex, best in one of both wires.
        let (mut found_u, mut found_v) = (0, 0);
        let (nb1, nb2) = (wd1.nb_edges(), wd2.nb_edges());
        for i1 in 1..=nb1 + nb2 {
            let edge1 = if i1 <= nb1 { wd1.edge(i1) } else { wd2.edge(i1 - nb1) };
            let (Some(c), _, l) = sae.pcurve_face(&edge1, &tmp_f, true) else { return Ok(false) };
            let mut pos1 = c.value(l)?;
            let mut skip_u = !uclosed;
            if uclosed && ismodeu != 0 {
                pos1.set_x(pos1.x() + adjust_by_period(pos1.x(), suf, u_range));
                if found_u == 2 && pos1.x().abs() > uf.abs() {
                    skip_u = true;
                } else if found_u == 0 || (found_u == 1 && pos1.x().abs() < uf.abs()) {
                    found_u = 1;
                    uf = pos1.x();
                }
            }
            let mut skip_v = !vclosed;
            if vclosed && ismodeu == 0 {
                pos1.set_y(pos1.y() + adjust_by_period(pos1.y(), svf, v_range));
                if found_v == 2 && pos1.y().abs() > vf.abs() {
                    skip_v = true;
                } else if found_v == 0 || (found_v == 1 && pos1.y().abs() < vf.abs()) {
                    found_v = 1;
                    vf = pos1.y();
                }
            }
            if skip_u && skip_v {
                if i1 <= nb1 {
                    continue;
                }
                break;
            }
            if i1 > nb1 {
                continue;
            }
            for i2 in 1..=nb2 {
                let (Some(c), f, _) = sae.pcurve_face(&wd2.edge(i2), &tmp_f, true) else { return Ok(false) };
                let mut pos2 = c.value(f)?;
                if uclosed && ismodeu != 0 {
                    pos2.set_x(pos2.x() + adjust_by_period(pos2.x(), pos1.x(), u_range));
                    if (pos2.x() - pos1.x()).abs() < P_CONFUSION && (found_u != 2 || pos1.x().abs() < uf.abs()) {
                        found_u = 2;
                        uf = pos1.x();
                    }
                }
                if vclosed && ismodeu == 0 {
                    pos2.set_y(pos2.y() + adjust_by_period(pos2.y(), pos1.y(), v_range));
                    if (pos2.y() - pos1.y()).abs() < P_CONFUSION && (found_v != 2 || pos1.y().abs() < vf.abs()) {
                        found_v = 2;
                        vf = pos1.y();
                    }
                }
            }
        }
        if uf < suf || uf > sul {
            uf += adjust_to_period(uf, suf, suf + u_range);
        }
        if vf < svf || vf > svl {
            vf += adjust_to_period(vf, svf, svf + v_range);
        }
        // The face is composed on the surface that is cut open there.
        let rts: HSurface = Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new(gs.clone(), uf, uf + u_range, vf, vf + v_range, true, true)?));
        let (grid, _) = CompositeSurface::from_grid(vec![vec![rts.clone()]], occt_shapeanalysis::shape_extend::Parametrisation::Natural);
        for x in &non_manif {
            b.add(&tmp_f, x)?;
        }
        let ctx = match self.context() {
            Some(c) => c,
            None => {
                let c = HReShape::new();
                self.set_context(Some(c.clone()));
                c
            }
        };
        let mut comp = ShapeFixComposeShell::new();
        comp.init(grid, &Location::default(), &tmp_f, CONFUSION)?;
        comp.closed_mode = true;
        comp.by_sectors = self.fix_wire.by_sectors.clone();
        comp.root.set_context(Some(ctx.clone()));
        comp.root.set_max_tolerance(self.root.max_tolerance());
        comp.perform()?;
        let by_sectors = self.fix_wire.goes_by_sectors();
        if by_sectors {
            self.fix_wire.by_sectors.push(rts.clone());
        }
        self.surf = Some(analysis_of(&rts, by_sectors)?);
        self.result = comp.result().clone();
        ctx.replace(&self.face, &self.result);

        // Faces without a wire of some length go.
        let mut nb_faces = 0;
        for f in Explorer::find(&self.result, ShapeEnum::Face) {
            let face = as_f(&f);
            let mut nb_wires = 0;
            for w in Explorer::find(&face, ShapeEnum::Wire) {
                let mut sfw = ShapeFixWire::from_wire_face(&as_w(&w), &face, self.root.precision())?;
                sfw.set_context(Some(ctx.clone()));
                if sfw.nb_edges() > 0 {
                    sfw.fix_small(true, self.root.precision())?;
                }
                if sfw.nb_edges() == 0 {
                    ctx.remove(&w);
                } else {
                    nb_wires += 1;
                }
            }
            if nb_wires == 0 {
                ctx.remove(&face);
            } else {
                nb_faces += 1;
            }
        }
        self.result = ctx.apply(&self.result);
        let faces: Vec<Shape> = Explorer::find(&self.result, ShapeEnum::Face).collect();
        for f in faces {
            self.face = as_f(&ctx.apply(&f));
            if self.face.is_null() {
                continue;
            }
            if nb_faces > 1 {
                self.fix_small_area_wire(true)?;
                let s = ctx.apply(&self.face);
                if s.is_null() {
                    continue;
                }
                self.face = as_f(&s);
            }
            update(&self.face);
        }
        self.result = ctx.apply(&self.result);
        self.root.warn(&self.shape, "FixAdvFace.FixMissingSeam.MSG0");
        Ok(true)
    }

    /// FixSmallAreaWire: removes wires that go round nothing.
    pub fn fix_small_area_wire(&mut self, remove_small_face: bool) -> Result<bool> {
        let ctx = self.context();
        self.face = as_f(&self.applied());
        let face = empty_face(&self.face);
        let mut nb_removed = 0;
        let mut nb_wires = 0;
        for s in TIter::new(&self.face, false, true) {
            if s.shape_type() != ShapeEnum::Wire && !is_plain(&s) {
                continue;
            }
            let wire = as_w(&s);
            let mut saw = ShapeAnalysisWire::from_wire_face(&wire, &self.face, self.root.precision())?;
            if saw.check_small_area(&wire)? {
                self.root.warn(&wire, "FixAdvFace.FixSmallAreaWire.MSG0");
                nb_removed += 1;
            } else {
                Builder.add(&face, &wire)?;
                nb_wires += 1;
            }
        }
        if nb_removed == 0 {
            return Ok(false);
        }
        if nb_wires == 0 {
            if let (true, Some(c)) = (remove_small_face, &ctx) {
                c.remove(&self.face);
            }
            return Ok(false);
        }
        let face = face.oriented(self.face.orientation());
        if let Some(c) = &ctx {
            c.replace(&self.face, &face);
        }
        self.face = face;
        Ok(true)
    }

    /// FixLoopWire: a wire that runs several times through a vertex becomes several wires.
    fn fix_loop_wire(&mut self, res: &mut Vec<Shape>) -> Result<bool> {
        let mut vertices = IndexedMapOfShape::new();
        let mut vertex_edges = IndexedDataMapOfShape::new();
        let (mut small, mut seams) = (MapOfShape::new(), MapOfShape::new());
        if !self.fix_wire.analyzer.check_loop(&mut vertices, &mut vertex_edges, &mut small, &mut seams)? {
            return Ok(false);
        }
        let ends = |w: &Shape| top_exp::wire_vertices(&as_w(w));
        let reordered = |wd: WireData| -> Result<Shape> {
            let mut sfw = ShapeFixWire::new();
            sfw.load_wire_data(wd);
            sfw.fix_reorder(false)?;
            Ok(sfw.wire().into_shape())
        };
        let mut used = MapOfShape::new();
        let mut seq: Vec<Shape> = Vec::new();
        for vert in vertices.iter() {
            for edge in vertex_edges.seek(vert).cloned().unwrap_or_default() {
                if used.contains(&edge) {
                    continue;
                }
                let mut wd = WireData::new();
                wd.add_shape(&edge, 0);
                if seams.contains(&edge) {
                    wd.add_shape(&edge.reversed(), 0);
                }
                used.add(&edge);
                find_next(vert, &edge, &vertices, &vertex_edges, &small, &seams, &mut used, &mut wd);
                if wd.nb_edges() == 1 && small.contains(&wd.edge(1)) {
                    continue;
                }
                let wire = wd.wire().into_shape();
                let (v1, v2) = ends(&wire);
                if v1.is_same(&v2) {
                    res.push(reordered(WireData::from_wire(&as_w(&wire), true, true).0)?);
                } else {
                    seq.push(wire);
                }
            }
        }
        let joined = |a: &Shape, b: &Shape| {
            let mut wd = WireData::from_wire(&as_w(a), true, true).0;
            wd.add_wire(&as_w(b), 0);
            reordered(wd)
        };
        if seq.len() == 1 {
            res.append(&mut seq);
        } else {
            let mut i = 0;
            while i < seq.len() {
                occt_parallel::tick();
                let (v1, v2) = ends(&seq[i]);
                let mate = (i + 1..seq.len()).find(|&j| {
                    let (v21, v22) = ends(&seq[j]);
                    (v1.is_same(&v21) || v1.is_same(&v22)) && (v2.is_same(&v21) || v2.is_same(&v22))
                });
                if let Some(j) = mate {
                    res.push(joined(&seq[i], &seq[j])?);
                    seq.remove(j);
                    self.status |= enc(Status::Done7);
                    seq.remove(i);
                    continue;
                }
                i += 1;
            }
            if seq.len() < 3 {
                res.append(&mut seq);
            } else {
                let mut i = 0;
                while i < seq.len() {
                    occt_parallel::tick();
                    let mut wire = seq[i].clone();
                    let (mut v1, mut v2) = ends(&wire);
                    let mut j = i + 1;
                    while j < seq.len() {
                        occt_parallel::tick();
                        let (v21, v22) = ends(&seq[j]);
                        if v1.is_same(&v21) || v1.is_same(&v22) || v2.is_same(&v21) || v2.is_same(&v22) {
                            wire = joined(&wire, &seq[j])?;
                            (v1, v2) = ends(&wire);
                            seq.remove(j);
                            self.status |= enc(Status::Done7);
                        } else {
                            j += 1;
                        }
                    }
                    res.push(wire);
                    i += 1;
                }
            }
        }
        let mut is_closed = true;
        if self.surf.as_ref().is_some_and(|s| s.borrow().adaptor3d().get_type() != SurfaceType::Plane) {
            let tmp = empty_face(&self.face);
            for w in res.iter() {
                is_closed = is_closed && is_closed_2d(&tmp, &as_w(w))?;
            }
        }
        Ok(!res.is_empty() && is_closed)
    }

    pub fn fix_intersecting_wires(&mut self) -> Result<bool> {
        ShapeFixIntersectionTool::new(self.context(), self.root.precision(), self.root.max_tolerance()).fix_intersecting_wires(&mut self.face)
    }

    /// FixWiresTwoCoincEdges: a wire that runs along an edge and back is no hole.
    pub fn fix_wires_two_coinc_edges(&mut self) -> Result<bool> {
        let ctx = self.context();
        self.face = as_f(&self.applied());
        if TIter::new(&self.face, false, true).filter(is_bound).count() < 2 {
            return Ok(false);
        }
        let face = empty_face(&self.face);
        let mut is_fixed = false;
        for w in TIter::new(&self.face, false, true) {
            if is_bound(&w) {
                let sewd = WireData::from_wire(&as_w(&w), true, true).0;
                if sewd.nb_edges() == 2 && sewd.edge(1).is_same(&sewd.edge(2)) {
                    is_fixed = true;
                    continue;
                }
            }
            Builder.add(&face, &w)?;
        }
        if is_fixed {
            let face = face.oriented(self.face.orientation());
            if let Some(c) = &ctx {
                c.replace(&self.face, &face);
            }
            self.face = face;
        }
        Ok(is_fixed)
    }

    /// FixSplitFace: a face with several outer wires becomes several faces.
    pub fn fix_split_face(&mut self, map_wires: &MapWires) -> Result<bool> {
        let b = Builder;
        let ctx = self.context();
        let s = self.applied();
        let sae = ShapeAnalysisEdge::new();
        let mut faces: Vec<Face> = Vec::new();
        let (mut nb_wires, mut nb_wires_new) = (0, 0);
        for w in TIter::new(&s, false, true).filter(is_bound) {
            nb_wires += 1;
            let Some(int_wires) = map_wires.seek(&w) else { continue };
            let sewd = WireData::from_wire(&as_w(&w), true, true).0;
            let nb = sewd.nb_edges();
            if nb == 0 {
                continue;
            }
            if !sae.first_vertex(&sewd.edge(1)).is_same(&sae.last_vertex(&sewd.edge(nb))) {
                return Ok(false);
            }
            let tmp = empty_face(&s);
            b.add(&tmp, &w)?;
            nb_wires_new += 1;
            for iw in int_wires {
                let f = empty_face(&tmp);
                b.add(&f, iw)?;
                let staout = FClass2d::new(&f, P_CONFUSION)?.perform_infinite_point()?;
                b.add(&tmp, &if staout == State::In { iw.clone() } else { iw.reversed() })?;
                nb_wires_new += 1;
            }
            faces.push(if self.fwd { tmp } else { tmp.oriented(Orientation::Reversed) });
        }
        if nb_wires != nb_wires_new || faces.len() < 2 {
            return Ok(false);
        }
        let comp = b.make_compound();
        for f in &faces {
            b.add(&comp, f)?;
        }
        self.result = comp.into_shape();
        if let Some(c) = &ctx {
            c.replace(&self.face, &self.result);
        }
        for f in Explorer::find(&self.result, ShapeEnum::Face) {
            self.face = as_f(&f);
            update(&self.face);
        }
        Ok(true)
    }

    /// FixPeriodicDegenerated: a cone with one wire round it reaches to its apex, which becomes the second wire.
    pub fn fix_periodic_degenerated(&mut self) -> Result<bool> {
        let ctx = self.context();
        self.face = as_f(&self.applied());
        let wires: Vec<Shape> = TIter::new(&self.face, false, true).filter(is_bound).collect();
        let Some(surf) = surface_of(&self.face) else { return Ok(false) };
        let ([wire], Surface::Cone(cone)) = (&wires[..], &*surf) else { return Ok(false) };
        let prec = self.root.precision();
        // IsPeriodicConicalLoop.
        let sae = ShapeAnalysisEdge::new();
        let (mut sum, mut sum_abs) = (0.0, 0.0);
        let (mut min_u, mut min_v) = (precision::REAL_LAST, precision::REAL_LAST);
        let (mut max_u, mut max_v) = (-min_u, -min_v);
        for e in TIter::new(wire, false, true) {
            let (Some(c), f, l) = sae.pcurve(&as_e(&e), &surf, &Location::default(), true) else { return Ok(false) };
            let (pf, pl) = (c.value(f)?, c.value(l)?);
            min_u = min(min_u, min(pf.x(), pl.x()));
            max_u = max(max_u, max(pf.x(), pl.x()));
            min_v = min(min_v, min(pf.y(), pl.y()));
            max_v = max(max_v, max(pf.y(), pl.y()));
            let delta = pl.x() - pf.x();
            sum += delta;
            sum_abs += delta.abs();
        }
        if (sum_abs - 2. * PI).abs() > prec || (max_u - min_u).abs() <= 2. * PI - prec {
            return Ok(false);
        }
        let Curve::Circle(base) = cone.v_iso(0.0)? else { return Ok(false) };
        if cone.semi_angle().abs() <= CONFUSION {
            return Ok(false);
        }
        let apex_v = -(base.radius() / cone.semi_angle().sin());
        if (apex_v - min_v).abs() <= prec || (apex_v - max_v).abs() <= prec || (apex_v < max_v && apex_v > min_v) {
            return Ok(false);
        }
        let mut wire = wire.clone();
        let (at, dir) = if apex_v < min_v { (min_u, 1.) } else { (max_u, -1.) };
        if (sum < 0.) == (dir < 0.) {
            wire.reverse();
        }
        let b = Builder;
        let line = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(at, apex_v), Dir2d::new(dir, 0.)?)));
        let apex = b.make_vertex(&cone.apex(), CONFUSION);
        let edge = b.make_edge_empty();
        b.update_edge_pcurve_face(&edge, Some(line), &self.face, prec)?;
        b.add(&edge, &apex)?;
        b.add(&edge, &apex.reversed())?;
        b.degenerated(&edge, true)?;
        b.range(&edge, 0., (max_u - min_u).abs(), false)?;
        let mut mw = occt_brepbuilder::MakeWire::new();
        mw.add_edge(&edge)?;
        let apex_wire = mw.wire()?.clone();
        let new_face = empty_face(&self.face);
        b.add(&new_face, &wire)?;
        b.add(&new_face, &apex_wire)?;
        self.result = new_face.oriented(self.face.orientation()).into_shape();
        if let Some(c) = &ctx {
            c.replace(&self.face, &self.result);
        }
        Ok(true)
    }
}

/// FindNext: the edges that follow without a branch, up to the next vertex with several.
#[allow(clippy::too_many_arguments)]
fn find_next(vert: &Shape, edge: &Shape, vertices: &IndexedMapOfShape, vertex_edges: &IndexedDataMapOfShape<Vec<Shape>>, small: &MapOfShape, seams: &MapOfShape, used: &mut MapOfShape, wd: &mut WireData) {
    let (mut vert, mut edge) = (vert.clone(), edge.clone());
    loop {
        occt_parallel::tick();
        let other = TIter::of(&edge).find(|v| !v.is_same(&vert));
        if other.is_none() && !small.contains(&edge) {
            return;
        }
        if let Some(v) = other {
            if vertices.contains(&v) {
                return;
            }
            vert = v;
        }
        let next = vertex_edges.seek(&vert).and_then(|l| l.iter().find(|e| !used.contains(e) && !e.is_same(&edge)));
        let Some(next) = next else { return };
        wd.add_shape(next, 0);
        if seams.contains(next) {
            wd.add_shape(&next.reversed(), 0);
        }
        used.add(next);
        edge = next.clone();
    }
}
