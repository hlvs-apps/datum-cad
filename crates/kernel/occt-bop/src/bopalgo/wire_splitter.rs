// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_WireSplitter.{hxx,lxx,cxx}`
//! and `BOPAlgo_WireSplitter_1.cxx`.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

use occt_bopds::boptools::{AlgoTools2D, ConnexityBlock};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::adaptor2d::Geom2dAdaptorCurve;
use occt_classify::lprop::CLProps2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, Line2d};
use occt_geom::{CurveType, SurfaceType};
use occt_gp::{precision, Dir2d, Pnt2d, Vec2d};
use occt_int2d::{Domain as Domain2d, GInter};
use occt_inttools::Context;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Builder as BRepBuilder, Edge, Face, Orientation, Shape, Wire};

use crate::bopalgo::wire_edge_set::WireEdgeSet;
use crate::error::{BopReport, Error, Result};
use crate::shape_ext::{IndexedDataMap, ShapeExt, ShapeKey};
use crate::tools;

/// Auxiliary edge metadata used during minimal-angle loop tracing (`BOPAlgo_EdgeInfo`).
#[derive(Debug, Clone)]
pub struct EdgeInfo {
    edge: Edge,
    is_in: bool,
    is_inside: bool,
    passed: bool,
    angle: f64,
}

impl EdgeInfo {
    pub fn new(edge: Edge, is_in: bool) -> Self {
        Self {
            edge,
            is_in,
            is_inside: false,
            passed: false,
            angle: 0.0,
        }
    }

    #[inline]
    pub fn edge(&self) -> &Edge {
        &self.edge
    }
    #[inline]
    pub fn is_in(&self) -> bool {
        self.is_in
    }
    #[inline]
    pub fn is_inside(&self) -> bool {
        self.is_inside
    }
    #[inline]
    pub fn set_is_inside(&mut self, v: bool) {
        self.is_inside = v;
    }
    #[inline]
    pub fn passed(&self) -> bool {
        self.passed
    }
    #[inline]
    pub fn set_passed(&mut self, v: bool) {
        self.passed = v;
    }
    #[inline]
    pub fn angle(&self) -> f64 {
        self.angle
    }
    #[inline]
    pub fn set_angle(&mut self, a: f64) {
        self.angle = a;
    }
}

/// Splits a set of edges on a face into closed wires (`BOPAlgo_WireSplitter`).
pub struct WireSplitter {
    report: BopReport,
    run_parallel: bool,
    context: Option<Context>,
}

impl Default for WireSplitter {
    fn default() -> Self {
        Self::new()
    }
}

impl WireSplitter {
    pub fn new() -> Self {
        Self {
            report: BopReport::new(),
            run_parallel: false,
            context: None,
        }
    }

    pub fn set_run_parallel(&mut self, flag: bool) {
        self.run_parallel = flag;
    }

    pub fn set_context(&mut self, ctx: Context) {
        self.context = Some(ctx);
    }

    pub fn take_context(&mut self) -> Option<Context> {
        self.context.take()
    }

    pub fn report(&self) -> &BopReport {
        &self.report
    }

    pub fn has_errors(&self) -> bool {
        self.report.has_errors()
    }

    /// Runs `WireSplitter::Perform` on `wes`.
    pub fn perform(&mut self, wes: &mut WireEdgeSet) -> Result<()> {
        self.report.clear();
        let mut lcb =
            tools::make_connexity_blocks(wes.start_elements(), occt_topo::ShapeEnum::Vertex, occt_topo::ShapeEnum::Edge);
        let face = wes.face().clone();
        // The wires of the regular blocks come first.
        for cb in lcb.iter().filter(|cb| cb.is_regular()) {
            wes.add_shape(Self::make_wire(cb.shapes())?.into_shape());
        }
        lcb.retain(|cb| !cb.is_regular());
        // The blocks do not depend on each other. Each thread has its own context, as in BOPTools_Parallel.
        let long = lcb.iter().any(|cb| cb.shapes().len() > 100);
        let own = self.context.get_or_insert_with(Context::new);
        let split = occt_parallel::map_mut(self.run_parallel, long, &mut lcb, own, Context::new, |ctx, _, cb| {
            Self::split_block(&face, cb, ctx)
        });
        split.into_iter().collect::<Result<()>>()?;
        for w in lcb.iter().flat_map(ConnexityBlock::loops) {
            wes.add_shape(w.clone());
        }
        Ok(())
    }

    /// `BOPAlgo_WireSplitter::MakeWire`.
    pub fn make_wire(edges: &[Shape]) -> Result<Wire> {
        let bb = BRepBuilder;
        let w = bb.make_wire();
        for e in edges {
            bb.add(w.as_shape(), e)?;
        }
        w.as_shape().set_closed(brep_tool::is_closed(w.as_shape()));
        Ok(w)
    }

    /// `BOPAlgo_WireSplitter::SplitBlock`.
    pub fn split_block(face: &Face, cb: &mut ConnexityBlock, ctx: &mut Context) -> Result<()> {
        let my_edges = cb.shapes().to_vec();
        let mut smart_map: IndexedDataMap<ShapeKey, Vec<EdgeInfo>> = IndexedDataMap::new();
        let mut vert_map: HashMap<ShapeKey, bool> = HashMap::new();
        let mut ms: HashSet<ShapeKey> = HashSet::new();

        // 1. Fill smart_map
        for es in &my_edges {
            let Some(e) = es.as_edge() else {
                continue;
            };
            if !AlgoTools2D::has_curve_on_surface(&e, face) {
                continue;
            }
            let mut is_closed = brep_tool::degenerated(&e) || brep_tool::is_closed_on_face(&e, face);
            let ek = ShapeKey(es.clone());
            if !ms.insert(ek.clone()) && !is_closed {
                ms.remove(&ek);
            }

            let mut it_v = occt_topo::topods::Iterator::new(es, true, true);
            let mut v1_opt: Option<Shape> = None;
            let mut i = 0;
            while it_v.more() {
                occt_parallel::tick();
                let v = it_v.value().clone();
                let is_in = v.orientation() == Orientation::Reversed;
                smart_map
                    .entry_or_default(ShapeKey(v.clone()))
                    .push(EdgeInfo::new(e.clone(), is_in));

                if i == 0 {
                    v1_opt = Some(v.clone());
                } else if let Some(ref v1) = v1_opt {
                    is_closed = is_closed || v1.is_same(&v);
                }

                let vk = ShapeKey(v);
                vert_map
                    .entry(vk)
                    .and_modify(|prev| {
                        if is_closed {
                            *prev = true;
                        }
                    })
                    .or_insert(is_closed);

                i += 1;
                it_v.next();
            }
        }

        let nb = smart_map.len();
        let mut nothing_to_do = true;
        for i in 0..nb {
            let (_, lei) = smart_map.get_index(i).unwrap();
            let mut cnt_in = 0;
            let mut cnt_out = 0;
            for ei in lei {
                if ei.is_in() {
                    cnt_in += 1;
                } else {
                    cnt_out += 1;
                }
            }
            if cnt_in != 1 || cnt_out != 1 {
                nothing_to_do = false;
                break;
            }
        }

        // Check for duplicate TShape edges.
        if nothing_to_do {
            let mut map_ee: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
            for e in &my_edges {
                map_ee
                    .entry_or_default(ShapeKey(e.clone()))
                    .push(e.clone());
            }
            let mut flag = true;
            for i in 0..map_ee.len() {
                let (_, lex) = map_ee.get_index(i).unwrap();
                match lex.len() {
                    1 => {}
                    2 => {
                        if lex[0].is_same(&lex[1]) {
                            flag = false;
                            break;
                        }
                    }
                    _ => {
                        flag = false;
                        break;
                    }
                }
            }
            nothing_to_do = nothing_to_do && flag;
        }

        if nothing_to_do {
            let w = Self::make_wire(&my_edges)?;
            cb.change_loops().push(w.into_shape());
            return Ok(());
        }

        // 3. Compute 2D angles in smart_map.
        // Clone surface adaptor so we don't hold a mutable borrow on ctx across calls.
        let bas = ctx.surface_adaptor(face)?.clone();

        for i in 0..nb {
            let (vk, lei_len) = {
                let (k, v) = smart_map.get_index(i).unwrap();
                (k.clone(), v.len())
            };
            let Some(v_base) = vk.0.as_vertex() else {
                continue;
            };
            for j in 0..lei_len {
                let (e, is_in) = {
                    let (_, lei) = smart_map.get_index(i).unwrap();
                    (lei[j].edge().clone(), lei[j].is_in())
                };
                let is_inside = !ms.contains(&ShapeKey(e.as_shape().clone()));
                let ori = if is_in {
                    Orientation::Reversed
                } else {
                    Orientation::Forward
                };
                let vv = v_base.as_shape().oriented_shape(ori).as_vertex().unwrap();
                let ang = angle_2d(&vv, &e, face, &bas, is_in, ctx)?;
                let (_, lei) = smart_map.get_index_mut(i).unwrap();
                lei[j].set_is_inside(is_inside);
                lei[j].set_angle(ang);
            }
        }

        refine_angles_map(face, &mut smart_map, ctx)?;

        // 4. Trace closed loops.
        for i in 0..nb {
            let (va, lei_len) = {
                let (k, v) = smart_map.get_index(i).unwrap();
                (k.0.clone(), v.len())
            };
            let Some(va_v) = va.as_vertex() else {
                continue;
            };
            for j in 0..lei_len {
                let should_start = {
                    let (_, lei) = smart_map.get_index(i).unwrap();
                    !lei[j].is_in() && !lei[j].passed()
                };
                if should_start {
                    trace_path(&bas, face, &vert_map, &va_v, i, j, cb, &mut smart_map)?;
                }
            }
        }
        Ok(())
    }
}

const NO_VERTEX: Error = Error::Failed("BOPAlgo_WireSplitter: a vertex of no edge");

fn trace_path(
    bas: &BRepAdaptorSurface,
    face: &Face,
    vert_map: &HashMap<ShapeKey, bool>,
    v_first: &occt_topo::Vertex,
    start_vi: usize,
    start_ej: usize,
    cb: &mut ConnexityBlock,
    smart_map: &mut IndexedDataMap<ShapeKey, Vec<EdgeInfo>>,
) -> Result<()> {
    let two_pi = PI + PI;
    let eps = f64::EPSILON;

    let mut va = v_first.clone();
    let mut cur_vi = start_vi;
    let mut cur_ej = start_ej;
    let mut e_out_a = smart_map.get_index(cur_vi).unwrap().1[cur_ej]
        .edge()
        .clone();

    let mut ls: Vec<Edge> = Vec::new();
    let mut vert_va: Vec<occt_topo::Vertex> = Vec::new();
    let mut coord_va: Vec<Pnt2d> = Vec::new();
    let mut info_idx: Vec<(usize, usize)> = Vec::new();

    loop {
        occt_parallel::tick();
        if ls.len() == 1 && ls[0].as_shape().is_same(e_out_a.as_shape()) {
            return Ok(());
        }

        smart_map.get_index_mut(cur_vi).unwrap().1[cur_ej].set_passed(true);
        ls.push(e_out_a.clone());
        vert_va.push(va.clone());
        info_idx.push((cur_vi, cur_ej));

        let p_va = va
            .as_shape()
            .oriented_shape(Orientation::Forward)
            .as_vertex()
            .unwrap();
        let pa = coord_2d(&p_va, &e_out_a, face)?;
        coord_va.push(pa);

        let mut vb = get_next_vertex(&p_va, &e_out_a);
        let pb = coord_2d(&vb, &e_out_a, face)?;

        let tol_2d = 2.0 * tolerance_2d(&vb, bas);
        let tol_2d_sq = tol_2d * tol_2d;
        let is_closed = *vert_map.get(&ShapeKey(vb.as_shape().clone())).ok_or(NO_VERTEX)?;

        let mut buf: Vec<Shape> = Vec::new();
        let mut has_edge = false;
        let nb = ls.len();
        let mut found_loop = None;
        for idx in (0..nb).rev() {
            let v_prev = &vert_va[idx];
            let pa_prev = &coord_va[idx];
            let e_prev = &ls[idx];
            buf.push(e_prev.as_shape().clone());
            if !has_edge {
                has_edge = !brep_tool::degenerated(e_prev);
                if !has_edge {
                    continue;
                }
            }
            let same_v = v_prev.as_shape().is_same(vb.as_shape());
            let mut same_v2d = same_v;
            if same_v && is_closed {
                let d2 = pa_prev.square_distance(&pb);
                same_v2d = d2 < tol_2d_sq;
                if same_v2d {
                    let udist = (pa_prev.x() - pb.x()).abs();
                    let vdist = (pa_prev.y() - pb.y()).abs();
                    let tol_u = 2.0 * u_tolerance_2d(&vb, bas);
                    let tol_v = 2.0 * v_tolerance_2d(&vb, bas);
                    if udist > tol_u || vdist > tol_v {
                        same_v2d = false;
                    }
                }
                same_v2d = same_v2d || is_one_place(&vb, bas, pa_prev, &pb)?;
            }
            if same_v && same_v2d {
                found_loop = Some(idx);
                break;
            }
        }

        if let Some(idx) = found_loop {
            let mut priz = true;
            if buf.len() == 2 && buf[0].is_same(&buf[1]) {
                priz = false;
            }
            if priz {
                let w = WireSplitter::make_wire(&buf)?;
                cb.change_loops().push(w.into_shape());
            }
            if idx == 0 {
                return Ok(());
            }
            vb = vert_va[idx].clone();
            ls.truncate(idx);
            vert_va.truncate(idx);
            coord_va.truncate(idx);
            info_idx.truncate(idx);
            e_out_a = ls.last().unwrap().clone();
            let last_info = *info_idx.last().unwrap();
            cur_vi = last_info.0;
            cur_ej = last_info.1;
        }

        let vb_vi = smart_map.find_index(&ShapeKey(vb.as_shape().clone())).ok_or(NO_VERTEX)?;
        let is_boundary = !smart_map.get_index(cur_vi).unwrap().1[cur_ej].is_inside();
        let angle_in_val = {
            let (_, lei) = smart_map.get_index(vb_vi).unwrap();
            angle_in(&e_out_a, lei)
        };
        let nb_ways = {
            let (_, lei) = smart_map.get_index(vb_vi).unwrap();
            nb_ways_out(lei)
        };

        let mut min_angle = 100.0_f64;
        let mut chosen_ej: Option<usize> = None;
        let mut nb_ways_inside = 0;
        let mut only_way_in: Option<usize> = None;

        let lei_len = smart_map.get_index(vb_vi).unwrap().1.len();
        for ej in 0..lei_len {
            let (e_cand, is_out, is_not_passed, is_inside, ang_out) = {
                let ei = &smart_map.get_index(vb_vi).unwrap().1[ej];
                (ei.edge().clone(), !ei.is_in(), !ei.passed(), ei.is_inside(), ei.angle())
            };
            if is_out && is_not_passed {
                if nb_ways == 0 {
                    return Ok(());
                }
                if nb_ways == 1 {
                    chosen_ej = Some(ej);
                    break;
                }
                let ang = if e_cand.as_shape().is_same(e_out_a.as_shape()) {
                    two_pi
                } else {
                    if is_closed {
                        let p2dx = coord_2d_vf(&e_cand, face)?;
                        if p2dx.square_distance(&pb) > tol_2d_sq && !is_one_place(&vb, bas, &p2dx, &pb)? {
                            continue;
                        }
                    }
                    clockwise_angle(angle_in_val, ang_out)
                };

                if is_boundary && is_inside {
                    nb_ways_inside += 1;
                    only_way_in = Some(ej);
                }

                if ang < min_angle - eps {
                    min_angle = ang;
                    chosen_ej = Some(ej);
                }
            }
        }
        if nb_ways_inside == 1 {
            chosen_ej = only_way_in;
        }
        let Some(next_ej) = chosen_ej else {
            return Ok(());
        };
        va = vb;
        cur_vi = vb_vi;
        cur_ej = next_ej;
        e_out_a = smart_map.get_index(cur_vi).unwrap().1[cur_ej]
            .edge()
            .clone();
    }
}

fn clockwise_angle(angle_in: f64, angle_out: f64) -> f64 {
    let two_pi = PI + PI;
    let mut a_in = angle_in;
    let mut a_out = angle_out;
    if a_in >= two_pi {
        a_in -= two_pi;
    }
    if a_out >= two_pi {
        a_out -= two_pi;
    }
    let mut a1 = a_in + PI;
    if a1 >= two_pi {
        a1 -= two_pi;
    }
    let mut da = a1 - a_out;
    if da <= 0.0 {
        da += two_pi;
    } else if da <= 1.0e-14 {
        da = two_pi;
    }
    da
}

fn coord_2d(v: &occt_topo::Vertex, e: &Edge, f: &Face) -> Result<Pnt2d> {
    let t = brep_tool::parameter_on_face(v, e, f)?;
    let c2d = brep_tool::curve_on_surface(e, f).0.ok_or(Error::Failed("BOPAlgo_WireSplitter: an edge without a curve on the face"))?;
    Ok(c2d.value(t)?)
}

fn coord_2d_vf(e: &Edge, f: &Face) -> Result<Pnt2d> {
    let mut it = occt_topo::topods::Iterator::new(e.as_shape(), true, true);
    while it.more() {
        occt_parallel::tick();
        let vx = it.value();
        if vx.orientation() == Orientation::Forward {
            if let Some(v) = vx.as_vertex() {
                return coord_2d(&v, e, f);
            }
        }
        it.next();
    }
    Ok(Pnt2d::new(99.0, 99.0))
}

fn nb_ways_out(lei: &[EdgeInfo]) -> usize {
    lei.iter().filter(|ei| !ei.is_in() && !ei.passed()).count()
}

fn angle_in(e_in: &Edge, lei: &[EdgeInfo]) -> f64 {
    for ei in lei {
        if ei.is_in() && ei.edge().as_shape().is_equal(e_in.as_shape()) {
            return ei.angle();
        }
    }
    0.0
}

fn get_next_vertex(v: &occt_topo::Vertex, e: &Edge) -> occt_topo::Vertex {
    let mut it = occt_topo::topods::Iterator::new(e.as_shape(), true, true);
    while it.more() {
        occt_parallel::tick();
        let vx = it.value();
        if !vx.is_equal(v.as_shape()) {
            if let Some(v1) = vx.as_vertex() {
                return v1;
            }
        }
        it.next();
    }
    v.clone()
}

fn angle_2d(
    v: &occt_topo::Vertex,
    edge: &Edge,
    face: &Face,
    bas: &BRepAdaptorSurface,
    is_in: bool,
    ctx: &mut Context,
) -> Result<f64> {
    let tv = brep_tool::parameter_on_face(v, edge, face)?;
    if precision::is_infinite(tv) {
        return Ok(0.0);
    }
    let (c2d, first, last, _) = AlgoTools2D::curve_on_surface(edge, face, ctx)?;
    let tol2d = 2.0 * tolerance_2d(v, bas);
    let gac = Geom2dAdaptorCurve::new(&c2d)?;
    let mut dt = gac.resolution(tol2d).max(precision::p_confusion());

    if gac.get_type() != CurveType::Line {
        let mut props = CLProps2d::new(&c2d, tv, 2, precision::p_confusion())?;
        let curvature = if props.is_tangent_defined()? { props.curvature()? } else { 0.0 };
        if curvature > precision::p_confusion() {
            // A curve with a big radius would get a small step otherwise.
            let r = 1.0 / curvature;
            dt = dt.max((r / (r + tol2d)).acos());
        }
    }

    let mut a_tx = 0.05 * (last - first);
    if a_tx < 5.0e-5 {
        a_tx = (5.0e-5_f64).min((last - first) / 2.0);
    }
    if dt > a_tx {
        dt = a_tx;
    }
    let tv1 = if (tv - first).abs() < (tv - last).abs() {
        tv + dt
    } else {
        tv - dt
    };
    let (pv1, pv) = (gac.value(tv1)?, gac.value(tv)?);
    let v2d = if is_in {
        Vec2d::from_points(&pv1, &pv)
    } else {
        Vec2d::from_points(&pv, &pv1)
    };
    // Without a direction there is no angle, and no other angle is less or more than it.
    Ok(Dir2d::new(v2d.x(), v2d.y()).map_or(f64::NAN, |d| angle_of(&d)))
}

/// `Angle`: the angle of a direction from the U axis, from 0 to 2 PI.
fn angle_of(d: &Dir2d) -> f64 {
    let a = Dir2d::DX.angle(d);
    if a < 0.0 {
        a + (PI + PI)
    } else {
        a
    }
}

fn tolerance_2d(v: &occt_topo::Vertex, bas: &BRepAdaptorSurface) -> f64 {
    let tol_v3d = brep_tool::tolerance_vertex(v);
    let ur = bas.u_resolution(tol_v3d);
    let vr = bas.v_resolution(tol_v3d);
    let mut tol_2d = if vr > ur { vr } else { ur };
    if tol_2d < tol_v3d {
        tol_2d = tol_v3d;
    }
    if bas.get_type() == SurfaceType::BSplineSurface {
        tol_2d *= 1.1;
    }
    tol_2d
}

fn u_tolerance_2d(v: &occt_topo::Vertex, bas: &BRepAdaptorSurface) -> f64 {
    bas.u_resolution(brep_tool::tolerance_vertex(v))
}

fn v_tolerance_2d(v: &occt_topo::Vertex, bas: &BRepAdaptorSurface) -> f64 {
    bas.v_resolution(brep_tool::tolerance_vertex(v))
}

/// Whether two parameters of a vertex are the same place of the surface. Not in OCCT, whose tolerance in `u` is that of the
/// equator of a ball: a line that ends on the seam beside a pole is off by more. Near the pole itself all angles are one
/// point, and nothing is said.
fn is_one_place(v: &occt_topo::Vertex, bas: &BRepAdaptorSurface, p: &Pnt2d, q: &Pnt2d) -> Result<bool> {
    let g = bas.d1(p.x(), p.y())?;
    let [u0, u1, v0, v1] = [bas.first_u_parameter(), bas.last_u_parameter(), bas.first_v_parameter(), bas.last_v_parameter()];
    let tol = 2.0 * brep_tool::tolerance_vertex(v);
    let within = |off: f64, slope: f64, range: f64| tol < 1e-3 * range * slope && off.abs() * slope <= tol;
    Ok(within(p.x() - q.x(), g.d1u.magnitude(), u1 - u0) && within(p.y() - q.y(), g.d1v.magnitude(), v1 - v0))
}

fn refine_angles_map(
    face: &Face,
    smart_map: &mut IndexedDataMap<ShapeKey, Vec<EdgeInfo>>,
    ctx: &mut Context,
) -> Result<()> {
    let nb = smart_map.len();
    for i in 0..nb {
        let (v_opt, mut lei) = {
            let (vk, lei_ref) = smart_map.get_index(i).unwrap();
            (vk.0.as_vertex(), lei_ref.clone())
        };
        if let Some(v) = v_opt {
            refine_angles_vertex(&v, face, &mut lei, ctx)?;
            *smart_map.get_index_mut(i).unwrap().1 = lei;
        }
    }
    Ok(())
}

fn refine_angles_vertex(
    v: &occt_topo::Vertex,
    face: &Face,
    lei: &mut [EdgeInfo],
    ctx: &mut Context,
) -> Result<()> {
    let mut a1 = 0.0_f64;
    let mut a2 = 0.0_f64;
    let mut cnt_bnd = 0;
    let mut cnt_int = 0;

    for ei in lei.iter() {
        let a = ei.angle();
        if !ei.is_inside() {
            cnt_bnd += 1;
            if !ei.is_in() {
                a1 = a;
            } else {
                a2 = a;
            }
        } else {
            cnt_int += 1;
        }
    }
    if cnt_bnd != 2 {
        return Ok(());
    }

    let delta = clockwise_angle(a2, a1);
    let mut dmsr: HashMap<ShapeKey, f64> = HashMap::new();

    for ei in lei.iter() {
        if !ei.is_inside() || ei.is_in() {
            continue;
        }
        let mut a = ei.angle();
        let da = clockwise_angle(a2, a);
        if da < delta {
            continue;
        }
        if let Some(refined) = refine_angle_2d(v, ei.edge(), face, a1, a2, delta, ctx)? {
            dmsr.insert(ShapeKey(ei.edge().as_shape().clone()), refined);
        } else if cnt_int == 2 {
            a = if a <= a1 {
                a1 + precision::angular()
            } else {
                a2 - precision::angular()
            };
            dmsr.insert(ShapeKey(ei.edge().as_shape().clone()), a);
        }
    }

    if dmsr.is_empty() {
        return Ok(());
    }

    for ei in lei.iter_mut() {
        if let Some(&new_a) = dmsr.get(&ShapeKey(ei.edge().as_shape().clone())) {
            ei.set_angle(if ei.is_in() { new_a + PI } else { new_a });
        }
    }
    Ok(())
}

fn refine_angle_2d(
    v: &occt_topo::Vertex,
    e: &Edge,
    face: &Face,
    a1: f64,
    a2: f64,
    delta: f64,
    ctx: &mut Context,
) -> Result<Option<f64>> {
    let cf = 0.01;
    let tol_int = 1.0e-10;
    let (c2d, t1, t2, _) = AlgoTools2D::curve_on_surface(e, face, ctx)?;
    let gac1 = Geom2dAdaptorCurve::with_bounds(&c2d, t1, t2)?;
    let tv = brep_tool::parameter_on_face(v, e, face)?;
    let pv = gac1.value(tv)?;
    let t_op = if (tv - t1).abs() < (tv - t2).abs() {
        t2
    } else {
        t1
    };
    let max_dt = 0.3 * (t2 - t1);
    let (p1, p2) = (gac1.value(t1)?, gac1.value(t2)?);
    let dom1 = Domain2d::new(&p1, t1, tol_int, &p2, t2, tol_int);
    let dom2 = Domain2d::default();

    for ai in [a1, a2 + PI] {
        // An angle that is no number gives a line without a direction, which meets nothing.
        let Ok(diri) = Dir2d::new(ai.cos(), ai.sin()) else {
            continue;
        };
        let li = std::sync::Arc::new(Curve2d::Line(Line2d::from_pnt_dir(pv, diri)));
        let gac2 = Geom2dAdaptorCurve::new(&li)?;
        let mut inter = GInter::new();
        inter.perform_domains(&gac1, &dom1, &gac2, &dom2, tol_int, tol_int)?;
        if !inter.is_done() {
            continue;
        }
        let mut t1_max = tv;
        let mut t2_max = -1.0_f64;
        for j in 1..=inter.nb_points()? {
            let ip = inter.point(j)?;
            let (t1j, t2j) = (ip.param_on_first(), ip.param_on_second());
            if t2j > t2_max && (t1j - tv).abs() < max_dt {
                t2_max = t2j;
                t1_max = t1j;
            }
        }
        if t2_max > 0.0 {
            let dt = t_op - t1_max;
            if dt.abs() < tol_int {
                continue;
            }
            let v2d = Vec2d::from_points(&pv, &gac1.value(t1_max + cf * dt)?);
            // Without a direction the angle is no number, and that is not less than another one.
            if let Ok(dir2d) = Dir2d::new(v2d.x(), v2d.y()) {
                let ang = angle_of(&dir2d);
                if clockwise_angle(a2, ang) < delta {
                    return Ok(Some(ang));
                }
            }
        }
    }
    Ok(None)
}
