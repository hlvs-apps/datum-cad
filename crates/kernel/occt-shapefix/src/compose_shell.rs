// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_ComposeShell: cuts a face along the joints of a grid of surfaces and puts the pieces on the patches.
//!
//! The wires are loaded as segments, cut by the lines between the patches (which adds the pieces of these lines that
//! lie in the face), broken where the new edges begin, collected to closed wires and dispatched on the patches.

use std::sync::Arc;

use occt_classify::fclass2d::FClass2d;
use occt_extrema2::ext_pc2d::ExtPC2d;
use occt_geom::geom2d::Line2d;
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorSurface};
use occt_gp::{Dir2d, Lin2d, Trsf, Trsf2d, TrsfForm};
use occt_int2d::ginter::GInter;
use occt_int2d::intres2d::{Domain, Position};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{
    adjust_by_period, adjust_to_period, get_face_uv_bounds, is_outer_bound, ShapeAnalysisCurve, ShapeAnalysisEdge, ShapeAnalysisSurface,
    TransferParameters, TransferParametersProj, WireOrder,
};
use occt_shapeanalysis::shape_extend::CompositeSurface;
use occt_topo::State;

use crate::edge::{replace_shared_pcurve, ShapeFixEdge};
use crate::face::ShapeFixFace;
use crate::root::ShapeFixRoot;
use crate::wire::{analysis_of, is_one_of, ShapeFixWire};
use crate::wire_segment::ShapeFixWireSegment;
use crate::poles::has_poles;
use crate::{Error, Result};

const TOLINT: f64 = 1.0e-10;

// On which side of a line a piece of wire lies.
const IOR_UNDEF: i32 = 0;
const IOR_LEFT: i32 = 1;
const IOR_RIGHT: i32 = 2;
const IOR_BOTH: i32 = 3;
/// In closed mode: the piece goes round, from the left to the right.
const IOR_POS: i32 = 4;

// What a point of the line is: a crossing, the begin or end of a piece on the line, a touch.
const ITP_INTER: i32 = 8;
const ITP_BEGSEG: i32 = 16;
const ITP_ENDSEG: i32 = 32;
const ITP_TANG: i32 = 64;

/// How parameters are carried between the 3D curve and the pcurve.
#[derive(Clone)]
pub enum TransferParamTool {
    Linear(TransferParameters),
    Proj(Box<TransferParametersProj>),
}

impl TransferParamTool {
    pub fn set_max_tolerance(&mut self, tol: f64) {
        match self {
            Self::Linear(t) => t.set_max_tolerance(tol),
            Self::Proj(t) => t.set_max_tolerance(tol),
        }
    }
    pub fn init(&mut self, e: &Edge, f: &Face) -> Result<()> {
        match self {
            Self::Linear(t) => t.init(e, f),
            Self::Proj(t) => t.init(e, f)?,
        }
        Ok(())
    }
    pub fn is_same_range(&self) -> bool {
        match self {
            Self::Linear(t) => t.is_same_range(),
            Self::Proj(t) => t.is_same_range(),
        }
    }
    pub fn perform_seq(&self, params: &[f64], to_2d: bool) -> Result<Vec<f64>> {
        Ok(match self {
            Self::Linear(t) => t.perform_seq(params, to_2d),
            Self::Proj(t) => t.perform_seq(params, to_2d)?,
        })
    }
    pub fn transfer_range(&self, e: &Edge, a: f64, b: f64, is_2d: bool) -> Result<()> {
        match self {
            Self::Linear(t) => t.transfer_range(e, a, b, is_2d),
            Self::Proj(t) => t.transfer_range(e, a, b, is_2d)?,
        }
        Ok(())
    }
}

#[derive(Clone)]
pub struct ShapeFixComposeShell {
    pub root: ShapeFixRoot,
    /// The surface is closed and the wires go round it: they are cut at the seam.
    pub closed_mode: bool,
    /// A neighbour of the face lies on the same surface and needs the pcurves of their common edges there.
    pub keeps_pcurves: bool,
    /// As in [`ShapeFixWire`].
    pub by_sectors: Vec<HSurface>,
    transfer_param_tool: TransferParamTool,
    grid: CompositeSurface,
    loc: Location,
    face: Face,
    orient: Orientation,
    result: Shape,
    status: i32,
    u_resolution: f64,
    v_resolution: f64,
    invert_edge_status: bool,
    u_closed: bool,
    v_closed: bool,
    u_period: f64,
    v_period: f64,
}

impl Default for ShapeFixComposeShell {
    fn default() -> Self {
        Self {
            root: ShapeFixRoot::new(),
            closed_mode: false,
            keeps_pcurves: false,
            by_sectors: Vec::new(),
            transfer_param_tool: TransferParamTool::Proj(Box::default()),
            grid: CompositeSurface::new(),
            loc: Location::default(),
            face: Face::default(),
            orient: Orientation::Forward,
            result: Shape::default(),
            status: 0,
            u_resolution: precision::REAL_LAST,
            v_resolution: precision::REAL_LAST,
            invert_edge_status: true,
            u_closed: false,
            v_closed: false,
            u_period: 0.,
            v_period: 0.,
        }
    }
}

/// std::min: the first when they are equal.
fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

fn point_line_deviation(p: &Pnt2d, line: &Lin2d) -> f64 {
    let dir = line.direction();
    let (nx, ny) = (-dir.y(), dir.x());
    let d = p.xy().subtracted(line.location().xy());
    XY::new(nx, ny).dot(d)
}
fn point_line_position(p: &Pnt2d, line: &Lin2d) -> (i32, f64) {
    let dev = point_line_deviation(p, line);
    let pos = if dev > TOLINT {
        IOR_LEFT
    } else if dev < -TOLINT {
        IOR_RIGHT
    } else {
        IOR_UNDEF
    };
    (pos, dev)
}
fn param_point_on_line(p: &Pnt2d, line: &Lin2d) -> f64 {
    line.direction().xy().dot(p.xy().subtracted(line.location().xy()))
}
/// The parameter where the way from `p1` to `p2` meets the line.
fn param_points_on_line(p1: &Pnt2d, p2: &Pnt2d, line: &Lin2d) -> f64 {
    let dist1 = point_line_deviation(p1, line);
    let dist2 = point_line_deviation(p2, line);
    let middle = || 0.5 * (param_point_on_line(p1, line) + param_point_on_line(p2, line));
    if dist1.abs() < P_CONFUSION {
        return if dist2.abs() < P_CONFUSION { middle() } else { param_point_on_line(p1, line) };
    }
    if dist2.abs() < P_CONFUSION {
        return param_point_on_line(p2, line);
    }
    if dist2 * dist1 > 0. {
        return middle();
    }
    (param_point_on_line(p1, line) * dist2 - param_point_on_line(p2, line) * dist1) / (dist2 - dist1)
}
fn project_point_on_line(p: &Pnt2d, line: &Lin2d) -> Pnt2d {
    Pnt2d::from_xy(line.location().xy().added(line.direction().xy().multiplied(param_point_on_line(p, line))))
}

fn is_coincided(p1: &Pnt2d, p2: &Pnt2d, u_res: f64, v_res: f64, tol: f64) -> bool {
    let (ut, vt) = (u_res * tol, v_res * tol);
    (p1.x() - p2.x()).abs() <= max(TOLINT, ut) && (p1.y() - p2.y()).abs() <= max(TOLINT, vt)
}

/// ApplyContext: puts what the context has for an edge in its place; how many edges it is now.
fn apply_context(wire: &mut ShapeFixWireSegment, iedge: i32, context: &HReShape) -> Result<i32> {
    let edge = wire.edge(iedge);
    let res = context.apply(&edge);
    if res.is_same(&edge) {
        return Ok(1);
    }
    if res.is_null() {
        return Err(Error::NullObject("ShapeFix_ComposeShell: an edge was removed"));
    }
    if res.shape_type() == ShapeEnum::Edge {
        wire.set_edge(iedge, &as_e(&res));
        return Ok(1);
    }
    let mut segw = WireData::new();
    segw.set_manifold_mode(false);
    for x in TIter::new(&res, true, true) {
        if !x.is_null() {
            segw.add_edge(&as_e(&x), 0);
        }
    }
    let nb = segw.nb_edges();
    if nb > 0 {
        let (iumin, iumax, ivmin, ivmax) = wire.get_patch_index(iedge);
        let direct = matches!(edge.orientation(), Orientation::Forward | Orientation::Internal);
        for i in 1..=nb {
            let e = segw.edge(if direct { i } else { nb - i + 1 });
            if i == 1 {
                wire.set_edge(iedge, &e);
            } else {
                wire.add_edge_indexed(iedge + i - 1, &e, iumin, iumax, ivmin, ivmax);
            }
        }
    }
    Ok(nb)
}

/// GetPatchIndex: in which patch a parameter lies; of a closed surface the count goes on after each turn.
fn patch_index(param: f64, params: &[f64], is_closed: bool) -> i32 {
    let np = params.len();
    let (first, last) = (params[0], params[np - 1]);
    let period = last - first;
    let shift = if is_closed { adjust_to_period(param, first, last) } else { 0. };
    let p = param + shift;
    let mut i = 2;
    while i < np && !(p < params[i - 1]) {
        occt_parallel::tick();
        i += 1;
    }
    i -= 1;
    let ish = shift / period;
    let ishift = (if ish < 0. { ish - 0.5 } else { ish + 0.5 }) as i32;
    i as i32 - ishift * (np as i32 - 1)
}

/// DistributeSplitPoints: the split points of edge `index` go to the pieces it was cut into meanwhile.
fn distribute_split_points(sbwd: &WireData, face: &Face, index: i32, nsplit: i32, indexes: &mut [i32], values: &[f64]) {
    let isreversed = nsplit > 0 && sbwd.edge(index).orientation() == Orientation::Reversed;
    let params: Vec<f64> = (0..nsplit)
        .map(|i| {
            let (f, l) = bt::range_on_face(&sbwd.edge(index + i), face);
            if isreversed {
                l
            } else {
                f
            }
        })
        .collect();
    let mut i = 0;
    while i < indexes.len() && indexes[i] < index {
        occt_parallel::tick();
        i += 1;
    }
    let mut shift = 1;
    while i < indexes.len() && indexes[i] == index {
        occt_parallel::tick();
        while shift < nsplit && isreversed != (values[i] > params[shift as usize]) {
            occt_parallel::tick();
            shift += 1;
        }
        indexes[i] = index + shift - 1;
        i += 1;
    }
    for x in &mut indexes[i..] {
        *x += nsplit - 1;
    }
}

fn check_by_curve3d(pos: &Pnt, c3d: Option<&HCurve>, param: f64, t: &Trsf, tol: f64) -> Result<bool> {
    let Some(c) = c3d else { return Ok(true) };
    let mut p = c.value(param)?;
    if t.form() != TrsfForm::Identity {
        p.transform(t);
    }
    Ok(pos.square_distance(&p) <= tol * tol)
}

/// DefinePatch: the edge `nb` lies on one side of the joint `cut_index`.
fn define_patch(wire: &mut ShapeFixWireSegment, code: i32, is_cut_by_u: bool, cut_index: i32) {
    let nb = wire.nb_edges();
    if is_cut_by_u {
        if code & IOR_LEFT == 0 {
            wire.define_iu_min(nb, cut_index);
        }
        if code & IOR_RIGHT == 0 {
            wire.define_iu_max(nb, cut_index);
        }
    } else {
        if code & IOR_RIGHT == 0 {
            wire.define_iv_min(nb, cut_index);
        }
        if code & IOR_LEFT == 0 {
            wire.define_iv_max(nb, cut_index);
        }
    }
}

/// GetGridResolution: a third of the smaller patch beside a joint. On a closed grid the index can lie past the last joint;
/// OCCT then reads what stands behind the array, here it is 0.
fn grid_resolution(split_values: &[f64], cut_index: i32) -> f64 {
    let nb = split_values.len() as i32;
    let v = |i: i32| split_values.get((i - 1) as usize).copied().unwrap_or(0.);
    let left = if cut_index > 1 { v(cut_index) - v(cut_index - 1) } else { v(nb) - v(nb - 1) };
    let right = if cut_index < nb { v(cut_index + 1) - v(cut_index) } else { v(2) - v(1) };
    min(left, right) / 3.
}

/// IsSamePatch: can the first edge of the wire lie in one patch with the ranges given; `extend` takes its range in.
fn is_same_patch(wire: &ShapeFixWireSegment, nu: i32, nv: i32, range: &mut [i32; 4], extend: bool) -> bool {
    let (mut jumin, mut jumax, mut jvmin, mut jvmax) = wire.get_patch_index(1);
    let [iumin, iumax, ivmin, ivmax] = *range;
    // By whole turns nearer.
    let turns = |j: i32, i: i32, n: i32| {
        if j - i > n {
            -(j - i) / n
        } else if i - j > n {
            (i - j) / n
        } else {
            0
        }
    };
    let du = turns(jumin, iumin, nu);
    let dv = turns(jvmin, ivmin, nv);
    jumin += du * nu;
    jumax += du * nu;
    jvmin += dv * nv;
    jvmax += dv * nv;
    let iun = iumin.min(jumin);
    let iux = iumax.max(jumax);
    let ivn = ivmin.min(jvmin);
    let ivx = ivmax.max(jvmax);
    let ok = (iun == iux || iun + 1 == iux) && (ivn == ivx || ivn + 1 == ivx);
    if ok && extend {
        *range = [iun, iux, ivn, ivx];
    }
    ok
}

fn is_manifold(o: Orientation) -> bool {
    matches!(o, Orientation::Forward | Orientation::Reversed)
}

/// The points where a wire was cut by a line, in the order along the line.
#[derive(Default)]
struct LinePoints {
    par: Vec<f64>,
    code: Vec<i32>,
    vertex: Vec<Shape>,
}

impl LinePoints {
    fn push(&mut self, par: f64, code: i32, vertex: Shape) {
        self.par.push(par);
        self.code.push(code);
        self.vertex.push(vertex);
    }
}

/// Where a wire meets a line: the edge, the parameter on it and the parameter on the line.
#[derive(Default)]
struct WirePoints {
    edge: Vec<i32>,
    par: Vec<f64>,
    line: Vec<f64>,
}

impl WirePoints {
    fn len(&self) -> usize {
        self.par.len()
    }
    fn remove(&mut self, i: usize) {
        self.edge.remove(i);
        self.par.remove(i);
        self.line.remove(i);
    }
}

impl ShapeFixComposeShell {
    pub fn new() -> Self {
        Self::default()
    }

    /// Init: the grid, and the face whose surface it stands for.
    pub fn init(&mut self, grid: CompositeSurface, l: &Location, face: &Face, prec: f64) -> Result<()> {
        self.u_closed = grid.is_u_closed();
        self.v_closed = grid.is_v_closed();
        let (nu, nv) = (grid.nb_u_patches(), grid.nb_v_patches());
        if nu == 0 || nv == 0 {
            return Err(Error::NullObject("ShapeFix_ComposeShell::Init: no patches"));
        }
        self.u_period = grid.u_joint_value(nu + 1) - grid.u_joint_value(1);
        self.v_period = grid.v_joint_value(nv + 1) - grid.v_joint_value(1);
        let (Some(s), _) = bt::surface(face) else { return Err(Error::NullObject("ShapeFix_ComposeShell::Init: no surface")) };
        if matches!(&*s, Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_)) {
            self.u_closed = self.u_closed && s.is_u_closed();
            self.v_closed = self.v_closed && s.is_v_closed();
        } else {
            let (mut u0, mut u1, mut v0, mut v1) = s.bounds();
            let inf = precision::is_infinite;
            let (mut gu0, mut gu1, mut gv0, mut gv1) = (0., 0., 0., 0.);
            if inf(u0) || inf(u1) || inf(v0) || inf(v1) {
                (gu0, gu1, gv0, gv1) = occt_bnd::brep_bnd_lib::uv_bounds(face)?;
            }
            if self.u_closed {
                if inf(v0) {
                    v0 = gv0;
                }
                if inf(v1) {
                    v1 = gv1;
                }
                let p0 = s.value(u0, (v0 + v1) / 2.)?;
                let p1 = s.value(u1, (v0 + v1) / 2.)?;
                if p0.distance(&p1) > CONFUSION * 10. {
                    self.u_closed = false;
                }
            }
            if self.v_closed {
                if inf(u0) {
                    u0 = gu0;
                }
                if inf(u1) {
                    u1 = gu1;
                }
                let p0 = s.value((u0 + u1) / 2., v0)?;
                let p1 = s.value((u0 + u1) / 2., v1)?;
                if p0.distance(&p1) > CONFUSION * 10. {
                    self.v_closed = false;
                }
            }
        }
        self.loc = l.clone();
        self.face = as_f(&face.oriented(Orientation::Forward));
        self.orient = face.orientation();
        self.root.set_precision(prec);
        self.status = encode_status(Status::Ok);

        self.u_resolution = precision::REAL_LAST;
        self.v_resolution = precision::REAL_LAST;
        for i in 1..=nu {
            let u_range = grid.u_joint_value(i + 1) - grid.u_joint_value(i);
            for j in 1..=nv {
                let v_range = grid.v_joint_value(j + 1) - grid.v_joint_value(j);
                let patch = grid.patch(i, j);
                let (u1, u2, v1, v2) = patch.bounds();
                let gas = GeomAdaptorSurface::new(patch)?;
                let ures = gas.u_resolution(1.) * u_range / (u2 - u1);
                let vres = gas.v_resolution(1.) * v_range / (v2 - v1);
                if ures > 0. && self.u_resolution > ures {
                    self.u_resolution = ures;
                }
                if vres > 0. && self.v_resolution > vres {
                    self.v_resolution = vres;
                }
            }
        }
        if self.u_resolution == precision::REAL_LAST {
            self.u_resolution = precision::parametric(1.);
        }
        if self.v_resolution == precision::REAL_LAST {
            self.v_resolution = precision::parametric(1.);
        }
        self.grid = grid;
        Ok(())
    }

    pub fn set_transfer_param_tool(&mut self, tool: TransferParamTool) {
        self.transfer_param_tool = tool;
    }
    pub fn transfer_param_tool(&self) -> &TransferParamTool {
        &self.transfer_param_tool
    }
    /// Result: a face, or a shell when there are several.
    pub fn result(&self) -> &Shape {
        &self.result
    }
    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    fn context(&mut self) -> HReShape {
        match self.root.context() {
            Some(c) => c.clone(),
            None => {
                let c = HReShape::new();
                self.root.set_context(Some(c.clone()));
                c
            }
        }
    }

    pub fn perform(&mut self) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        self.invert_edge_status = false;
        let mut seqw = self.load_wires()?;
        if seqw.is_empty() {
            self.status = encode_status(Status::Fail6);
            return Ok(false);
        }
        self.split_by_grid(&mut seqw)?;
        self.break_wires(&mut seqw);
        let mut wires = self.collect_wires(&mut seqw)?;
        let mut faces = self.dispatch_wires(&mut wires)?;
        self.result = if faces.len() == 1 {
            faces.remove(0)
        } else {
            let s = Builder.make_shell();
            for f in &faces {
                Builder.add(&s, f)?;
            }
            s.as_shape().clone()
        };
        self.result.set_orientation(self.orient);
        self.status |= encode_status(Status::Done1);
        Ok(true)
    }

    /// SplitEdges: only cuts the edges; what became of them is in the context.
    pub fn split_edges(&mut self) -> Result<()> {
        self.status = encode_status(Status::Ok);
        let mut seqw = self.load_wires()?;
        self.split_by_grid(&mut seqw)
    }

    /// LoadWires: the wires as segments. Edges that do not bound the face are kept apart from those that do.
    fn load_wires(&mut self) -> Result<Vec<ShapeFixWireSegment>> {
        let ctx = self.context();
        let mut seqw = Vec::new();
        for w in TIter::new(&self.face, false, true) {
            let tmp_w = ctx.apply(&w);
            if tmp_w.is_null() {
                return Err(Error::NullObject("ShapeFix_ComposeShell::LoadWires: a wire was removed"));
            }
            if tmp_w.shape_type() != ShapeEnum::Wire {
                if tmp_w.shape_type() == ShapeEnum::Vertex {
                    let mut seg = ShapeFixWireSegment::new();
                    seg.set_vertex(as_v(&tmp_w));
                    seg.set_orientation(tmp_w.orientation());
                    seqw.push(seg);
                }
                continue;
            }
            let wire = as_w(&tmp_w);
            if !is_manifold(wire.orientation()) {
                let (sbwd, _) = WireData::from_wire(&wire, true, false);
                if sbwd.nb_edges() != 0 {
                    seqw.push(ShapeFixWireSegment::from_wire_data(&sbwd, Orientation::Internal));
                }
                continue;
            }
            let mut sbwd_m = WireData::new();
            let mut sbwd_nm = WireData::new();
            sbwd_nm.set_manifold_mode(false);
            for x in TIter::new(&wire, true, true) {
                let e = as_e(&x);
                if is_manifold(e.orientation()) {
                    sbwd_m.add_edge(&e, 0);
                } else {
                    sbwd_nm.add_edge(&e, 0);
                }
            }
            if sbwd_nm.nb_edges() != 0 {
                seqw.push(ShapeFixWireSegment::from_wire_data(&sbwd_nm, Orientation::Internal));
            }
            if sbwd_m.nb_edges() == 0 {
                continue;
            }
            let mut sfw = ShapeFixWire::new();
            sfw.load_wire_data(sbwd_m);
            let mut stat = 0;
            let gs = surface_of(&self.face).ok_or(Error::NullObject("ShapeFix_ComposeShell: no surface"))?;
            if gs.is_u_periodic() && gs.is_v_periodic() {
                // On a torus the order of the edges is looked for in the parameters.
                let mut sawo = WireOrder::with_mode(false, 0., false);
                let sae = ShapeAnalysisEdge::new();
                for i in 1..=sfw.nb_edges() {
                    let e = sfw.wire_data().edge(i);
                    let (Some(c2d), f, l) = sae.pcurve_face(&e, &self.face, true) else { continue };
                    sawo.add_2d(c2d.value(f)?.xy(), c2d.value(l)?.xy());
                }
                sawo.perform(true);
                stat = if sawo.status() < 0 { -1 } else { 1 };
                sfw.fix_reorder_with(&sawo);
            }
            sfw.fix_reorder(false)?;
            if decode_status(sfw.statuses.reorder, Status::Done3) {
                stat = -1;
            }
            let mut sbwd_m = sfw.wire_data().clone();
            if stat < 0 {
                // The new order may have turned the wire round.
                let is_outer = {
                    let face = as_f(&self.face.empty_copied());
                    Builder.add(&face, &wire)?;
                    is_outer_bound(&face)?
                };
                let face = as_f(&self.face.empty_copied());
                Builder.add(&face, &sbwd_m.wire())?;
                if is_outer != is_outer_bound(&face)? {
                    sbwd_m.reverse_on_face(&face);
                }
            }
            seqw.push(ShapeFixWireSegment::from_wire_data(&sbwd_m, Orientation::Reversed));
        }
        Ok(seqw)
    }

    /// ComputeCode: on which side of the line the wire goes from one point to the next.
    #[allow(clippy::too_many_arguments)]
    fn compute_code(
        &mut self,
        wire: &WireData,
        line: &Lin2d,
        beg_ind: i32,
        end_ind: i32,
        beg_par: f64,
        end_par: f64,
        is_internal: bool,
    ) -> Result<i32> {
        const NPOINTS: i32 = 5;
        let mut code = IOR_UNDEF;
        let sae = ShapeAnalysisEdge::new();
        let along = matches!(wire.edge(beg_ind).orientation(), Orientation::Forward | Orientation::Internal);
        // The way leads round the whole wire and ends on the edge it began on.
        let mut special = i32::from(beg_ind == end_ind && along == (beg_par > end_par));
        if special == 0 && beg_ind == end_ind && beg_par == end_par && (self.closed_mode || is_internal) {
            special = 1;
        }
        let along_u = line.direction().x().abs() < P_CONFUSION;
        let along_v = line.direction().y().abs() < P_CONFUSION;
        let (org_x, org_y) = (line.location().x(), line.location().y());
        let mut begin = true;
        let mut shift = 0.;
        let mut p2d0 = Pnt2d::new(0., 0.);
        let nb = wire.nb_edges();
        let mut i = beg_ind;
        let mut turns = 0;
        loop {
            occt_parallel::tick();
            if i > nb {
                i = 1;
                turns += 1;
                if turns > 3 {
                    return Err(Error::NotDone("ShapeFix_ComposeShell::ComputeCode: the last edge has no pcurve"));
                }
            }
            let edge = wire.edge(i);
            let (Some(c2d), f, l) = sae.pcurve_face(&edge, &self.face, false) else {
                self.status |= encode_status(Status::Fail3);
                i += 1;
                continue;
            };
            let tol = self.root.limit_tolerance(bt::tolerance_edge(&edge));
            let isreversed = edge.orientation() == Orientation::Reversed;
            let par1 = if i == beg_ind && special >= 0 {
                beg_par
            } else if isreversed {
                l
            } else {
                f
            };
            let par2 = if i == end_ind && special <= 0 {
                end_par
            } else if isreversed {
                f
            } else {
                l
            };
            let dpar = (par2 - par1) / f64::from(NPOINTS - 1);
            let np = if dpar.abs() < P_CONFUSION { 1 } else { NPOINTS };
            let mut left_line = false;
            for j in 0..np {
                let par = par1 + dpar * f64::from(j);
                let mut p2d = c2d.value(par)?;
                if self.closed_mode {
                    if self.u_closed && along_u {
                        if begin {
                            shift = adjust_by_period(p2d.x(), org_x, self.u_period);
                        } else if j == 0 {
                            shift = adjust_by_period(p2d.x() - p2d0.x(), 0., self.u_period);
                        }
                        p2d.set_x(p2d.x() + shift);
                    }
                    if self.v_closed && along_v {
                        if begin {
                            shift = adjust_by_period(p2d.y(), org_y, self.v_period);
                        } else if j == 0 {
                            shift = adjust_by_period(p2d.y() - p2d0.y(), 0., self.v_period);
                        }
                        p2d.set_y(p2d.y() + shift);
                    }
                    begin = false;
                }
                p2d0 = p2d;
                let (pos, _) = point_line_position(&p2d, line);
                if pos == IOR_UNDEF {
                    continue;
                }
                let p2dl = project_point_on_line(&p2d, line);
                if !is_coincided(&p2d, &p2dl, self.u_resolution, self.v_resolution, tol) {
                    if !self.closed_mode {
                        code = pos;
                        left_line = true;
                        break;
                    }
                    code |= pos;
                }
            }
            if left_line {
                return Ok(code);
            }
            if i == end_ind {
                if special <= 0 {
                    break;
                }
                special = -1;
            }
            i += 1;
        }
        if self.closed_mode {
            if code != IOR_UNDEF && !begin {
                let dev = point_line_deviation(&p2d0, line);
                let mut round = |period: f64| {
                    if (dev.abs() - period).abs() < 0.1 * period {
                        code = IOR_BOTH;
                        if dev > 0. {
                            code |= IOR_POS;
                        }
                    } else if code == IOR_BOTH {
                        code = IOR_UNDEF;
                    }
                };
                if self.u_closed && along_u {
                    round(self.u_period);
                }
                if self.v_closed && along_v {
                    round(self.v_period);
                }
            }
            return Ok(code);
        }
        Ok(IOR_UNDEF)
    }

    /// The resolutions near a vertex: no more than a third of a patch in the direction that is cut.
    fn resolutions_at(&self, is_cut_by_u: bool, cut_index: i32, vtol: f64) -> (f64, f64) {
        let (mut ures, mut vres) = (self.u_resolution, self.v_resolution);
        if is_cut_by_u {
            ures = min(ures, grid_resolution(self.grid.u_joint_values(), cut_index) / vtol);
        } else {
            vres = min(vres, grid_resolution(self.grid.v_joint_values(), cut_index) / vtol);
        }
        (ures, vres)
    }

    /// SplitWire: cuts the edges of a wire at the parameters `values` (of the edges `indexes`) and gives the vertices
    /// there. `segment_codes` says for the piece behind each point on which side of the joint it lies.
    #[allow(clippy::too_many_arguments)]
    fn split_wire(
        &mut self,
        wire: &mut ShapeFixWireSegment,
        indexes: &mut [i32],
        values: &[f64],
        segment_codes: &[i32],
        is_cut_by_u: bool,
        cut_index: i32,
    ) -> Result<(ShapeFixWireSegment, Vec<Shape>)> {
        let b = Builder;
        let ctx = self.context();
        let sae = ShapeAnalysisEdge::new();
        let sbe = ShapeBuildEdge;
        let mut vertices: Vec<Shape> = Vec::new();
        let mut result = ShapeFixWireSegment::new();
        let surf = surface_of(&self.face).ok_or(Error::NullObject("ShapeFix_ComposeShell: no surface"))?;
        let mut surf_tool = ShapeAnalysisSurface::new(surf)?;
        let nb_splits = indexes.len();
        let mut start = 0;
        let wire_orient = wire.orientation();
        let t = if self.loc.is_identity() { Trsf::default() } else { self.loc.inverted().transformation().clone() };
        let transformed = |p: Pnt| if t.form() != TrsfForm::Identity { p.transformed(&t) } else { p };
        // The code of the piece before the point `j`, counted from 0.
        let code_before = |j: usize| -> Result<i32> {
            let k = if j > 0 { j - 1 } else { segment_codes.len().wrapping_sub(1) };
            segment_codes.get(k).copied().ok_or(Error::OutOfRange("ShapeFix_ComposeShell::SplitWire"))
        };
        let mut i = 1;
        while i <= wire.nb_edges() {
            occt_parallel::tick();
            let nsplit = apply_context(wire, i, &ctx)?;
            if nsplit != 1 {
                distribute_split_points(wire.wire_data(), &self.face, i, nsplit, indexes, values);
                if nsplit <= 0 {
                    // The edge is still there and would come again without end.
                    return Err(Error::NotDone("ShapeFix_ComposeShell::SplitWire: edge dismissed"));
                }
            }
            let mut edge = wire.edge(i);
            let (iumin, iumax, ivmin, ivmax) = wire.get_patch_index(i);
            i += 1;
            let mut code = code_before(start)?;
            let mut stop = start;
            while stop < nb_splits && indexes[stop] == i - 1 {
                occt_parallel::tick();
                stop += 1;
            }
            if stop == start {
                result.add_edge_indexed(0, &edge, iumin, iumax, ivmin, ivmax);
                if code != 0 || wire.orientation() != Orientation::External {
                    define_patch(&mut result, code, is_cut_by_u, cut_index);
                }
                continue;
            }

            // Vertices inside the edge, with their parameters.
            let mut nm: Vec<(Shape, f64)> = Vec::new();
            let nm_vertices: Vec<Shape> = TIter::new(&edge, false, true).filter(|v| !is_manifold(v.orientation())).collect();
            let tol_edge = bt::tolerance_edge(&edge);
            let mut prev_v = sae.first_vertex(&edge);
            let mut last_v = sae.last_vertex(&edge);
            let mut prev_vtol = self.root.limit_tolerance(tol_of(&prev_v)?);
            let last_vtol = self.root.limit_tolerance(tol_of(&last_v)?);
            let mut prev_vpnt = transformed(point_of(&prev_v)?);
            let last_vpnt = transformed(point_of(&last_v)?);
            let (c3d, f3d, l3d) = match sae.curve3d(&edge, true) {
                (Some(c), f, l) => (Some(c), f, l),
                _ => (None, 0., 0.),
            };
            let (c2d, first_par, last_par) = sae.pcurve_face(&edge, &self.face, true);
            let Some(c2d) = c2d else {
                self.status |= encode_status(Status::Fail2);
                return Err(Error::NullObject("ShapeFix_ComposeShell::SplitWire: edge without pcurve"));
            };
            if !nm_vertices.is_empty() {
                let adc = Geom2dAdaptorCurve::new(&c2d)?;
                for v in nm_vertices {
                    let p = point_of(&as_v(&v))?;
                    let mut par = first_par;
                    if let Some(c) = &c3d {
                        par = ShapeAnalysisCurve::new().project(c, &p, CONFUSION, true)?.2;
                    } else {
                        let p2 = surf_tool.value_of_uv(p, CONFUSION)?;
                        let ext = ExtPC2d::new(&p2, &adc, 1.0e-10)?;
                        if ext.is_done() && ext.nb_ext()? > 0 {
                            let mut best = (ext.square_distance(1)?, 1);
                            for k in 2..=ext.nb_ext()? {
                                let d2 = ext.square_distance(k)?;
                                if d2 < best.0 {
                                    best = (d2, k);
                                }
                            }
                            par = ext.point(best.1)?.parameter();
                        }
                    }
                    nm.push((v, par));
                }
            }

            let sp = f3d == first_par && l3d == last_par;
            let span2d = last_par - first_par;
            let mut prev_par = first_par;
            let mut prev_pnt2d = c2d.value(prev_par)?;
            let last_pnt2d = c2d.value(last_par)?;
            let mut prev_pnt = self.grid.value_pnt2d(prev_pnt2d)?;
            let last_pnt = self.grid.value_pnt2d(last_pnt2d)?;
            let period = if c2d.is_periodic() { Some(c2d.period()?) } else { None };
            let nb_edges_start = result.nb_edges();
            let mut splitted = false;
            let mut curr_par = last_par;
            let par3d = |p: f64| f3d + (p - first_par) * (l3d - f3d) / span2d;
            let mut j = start;
            while j <= stop {
                occt_parallel::tick();
                if !splitted && j >= stop {
                    break;
                }
                curr_par = if j < stop { values[j] } else { last_par };
                if let Some(period) = period {
                    if curr_par > max(last_par, first_par) + P_CONFUSION || curr_par < min(first_par, last_par) - P_CONFUSION {
                        curr_par += adjust_by_period(curr_par, (first_par + last_par) * 0.5, period);
                    }
                }
                // Where the edge is cut: at one of its ends, at the point before, or between.
                let mut curr_pnt2d = Pnt2d::new(0., 0.);
                let mut curr_pnt = Pnt::new(0., 0., 0.);
                let mut do_cut = true;
                let mut v: Option<Vertex> = None;
                let mut at_previous = false;
                if (curr_par - last_par).abs() < P_CONFUSION {
                    v = Some(last_v.clone());
                    do_cut = false;
                } else if (curr_par - prev_par).abs() < P_CONFUSION {
                    at_previous = true;
                } else {
                    curr_pnt2d = c2d.value(curr_par)?;
                    curr_pnt = self.grid.value_pnt2d(curr_pnt2d)?;
                    let near_last = curr_pnt.distance(&last_vpnt) <= last_vtol
                        && check_by_curve3d(&last_vpnt, c3d.as_ref(), par3d(curr_par), &t, last_vtol + 2. * CONFUSION)?
                        && last_pnt.distance(&self.grid.value_pnt2d(c2d.value(0.5 * (curr_par + last_par))?)?) <= last_vtol;
                    if near_last {
                        v = Some(last_v.clone());
                        let (ures, vres) = self.resolutions_at(is_cut_by_u, cut_index, last_vtol);
                        if is_coincided(&last_pnt2d, &curr_pnt2d, ures, vres, last_vtol)
                            && is_coincided(&last_pnt2d, &c2d.value(0.5 * (curr_par + last_par))?, ures, vres, last_vtol)
                        {
                            do_cut = false;
                        }
                    } else if curr_pnt.distance(&prev_vpnt) <= prev_vtol
                        && check_by_curve3d(&prev_vpnt, c3d.as_ref(), par3d(curr_par), &t, prev_vtol + 2. * CONFUSION)?
                        && prev_pnt.distance(&self.grid.value_pnt2d(c2d.value(0.5 * (curr_par + prev_par))?)?) <= prev_vtol
                    {
                        v = Some(prev_v.clone());
                        let (ures, vres) = self.resolutions_at(is_cut_by_u, cut_index, prev_vtol);
                        if is_coincided(&prev_pnt2d, &curr_pnt2d, ures, vres, prev_vtol)
                            && is_coincided(&prev_pnt2d, &c2d.value(0.5 * (curr_par + prev_par))?, ures, vres, prev_vtol)
                        {
                            at_previous = true;
                        }
                    } else if bt::degenerated(&edge) && prev_v.is_same(&last_v) {
                        v = Some(prev_v.clone());
                    }
                }
                if at_previous {
                    vertices.push(prev_v.as_shape().clone());
                    code = segment_codes[j];
                    prev_par = curr_par;
                    j += 1;
                    continue;
                }

                if j > start {
                    code = code_before(j)?;
                }
                let mut v = match v {
                    None => {
                        let v = b.make_vertex(&curr_pnt.transformed(self.loc.transformation()), tol_edge);
                        vertices.push(v.as_shape().clone());
                        v
                    }
                    Some(v) if !do_cut => {
                        while j < stop {
                            occt_parallel::tick();
                            vertices.push(last_v.as_shape().clone());
                            j += 1;
                        }
                        if !splitted {
                            break;
                        }
                        curr_par = last_par;
                        v
                    }
                    Some(v) => {
                        vertices.push(v.as_shape().clone());
                        v
                    }
                };
                // The first cut: the edge gets end vertices of its own.
                if !splitted {
                    let f_v = as_v(&prev_v.empty_copied());
                    ctx.replace(&prev_v, &f_v);
                    let l_v = if prev_v.is_same(&last_v) {
                        as_v(&f_v.oriented(last_v.orientation()))
                    } else {
                        let l_v = as_v(&last_v.empty_copied());
                        ctx.replace(&last_v, &l_v);
                        l_v
                    };
                    if v.is_same(&last_v) {
                        v = l_v.clone();
                    } else if v.is_same(&prev_v) {
                        v = f_v.clone();
                    }
                    last_v = l_v;
                    prev_v = f_v;
                }
                splitted = true;

                prev_v.set_orientation(Orientation::Forward);
                v.set_orientation(Orientation::Reversed);
                let mut init_edge = edge.clone();
                let ismanifold = is_manifold(edge.orientation());
                if !ismanifold {
                    init_edge.set_orientation(Orientation::Forward);
                }
                let mut new_edge = sbe.copy_replace_vertices(&init_edge, &prev_v, &v);
                // The vertices inside go to the piece they lie on, or become one with a cut.
                let mut n = 0;
                while n < nm.len() {
                    occt_parallel::tick();
                    let (nv, par) = nm[n].clone();
                    let tmp_v = ctx.apply(&nv);
                    let at_prev = (par - prev_par).abs() <= P_CONFUSION;
                    let at_curr = (par - curr_par).abs() <= P_CONFUSION;
                    if at_prev {
                        ctx.replace(&tmp_v, &prev_v);
                    } else if at_curr {
                        ctx.replace(&tmp_v, &v);
                    }
                    let inside = par > prev_par && par < curr_par;
                    if inside {
                        b.add(&new_edge, &tmp_v)?;
                    }
                    if (at_prev || at_curr) && inside {
                        // The C++ takes one entry too many off its list here.
                        if n == 0 {
                            return Err(Error::OutOfRange("ShapeFix_ComposeShell::SplitWire: vertex at a cut"));
                        }
                        nm.remove(n);
                        n -= 1;
                        nm.remove(n);
                    } else if at_prev || at_curr || inside {
                        nm.remove(n);
                    } else {
                        n += 1;
                    }
                }
                sbe.copy_pcurves(&new_edge, &init_edge);
                let max_tol = self.root.max_tolerance();
                self.transfer_param_tool.set_max_tolerance(max_tol);
                self.transfer_param_tool.init(&init_edge, &self.face)?;
                self.transfer_param_tool.transfer_range(&new_edge, prev_par, curr_par, true)?;
                if !ismanifold {
                    new_edge.set_orientation(if code == IOR_UNDEF { Orientation::External } else { edge.orientation() });
                }
                if !sp && !bt::degenerated(&new_edge) {
                    b.same_range(&new_edge, false)?;
                }
                if code == 0 && wire.orientation() == Orientation::External {
                    code = if is_cut_by_u == (j == 0) { IOR_LEFT } else { IOR_RIGHT };
                }
                result.add_edge_indexed(0, &new_edge, iumin, iumax, ivmin, ivmax);
                define_patch(&mut result, code, is_cut_by_u, cut_index);

                prev_vtol = self.root.limit_tolerance(tol_of(&v)?);
                prev_vpnt = point_of(&v)?;
                prev_v = v;
                prev_pnt = curr_pnt;
                prev_pnt2d = curr_pnt2d;
                prev_par = curr_par;
                j += 1;
            }
            start = stop;

            if splitted {
                let res_wire = b.make_wire();
                let direct = matches!(edge.orientation(), Orientation::Forward | Orientation::Internal);
                let nb = result.nb_edges();
                for k in nb_edges_start..nb {
                    b.add(&res_wire, &result.edge(if direct { k + 1 } else { nb - k + nb_edges_start }))?;
                }
                ctx.replace(&edge, &res_wire);
            } else {
                if wire_orient == Orientation::Internal && code == 0 {
                    // The edge lies on the joint: it becomes a seam there.
                    if edge.orientation() == Orientation::Internal {
                        edge.set_orientation(Orientation::Forward);
                    }
                    let mut e1 = sbe.copy(&edge, false);
                    b.update_edge_pcurves_face(&e1, Some(c2d.clone()), Some(Arc::new((*c2d).clone())), &self.face, 0.)?;
                    e1.set_orientation(Orientation::External);
                    ctx.replace(&edge, &e1);
                    result.add_edge_indexed(0, &e1, iumin, iumax, ivmin, ivmax);
                } else {
                    result.add_edge_indexed(0, &edge, iumin, iumax, ivmin, ivmax);
                }
                if code == 0 && wire.orientation() == Orientation::External {
                    code = if is_cut_by_u == ((first_par - curr_par).abs() < (last_par - curr_par).abs()) { IOR_RIGHT } else { IOR_LEFT };
                }
                define_patch(&mut result, code, is_cut_by_u, cut_index);
            }
        }
        result.set_orientation(wire_orient);
        Ok((result, vertices))
    }

    /// SplitByLine for one wire: cuts it where it meets the line and adds the points to `points`.
    fn split_wire_by_line(
        &mut self,
        wire: &mut ShapeFixWireSegment,
        line: &Lin2d,
        is_cut_by_u: bool,
        cut_index: i32,
        points: &mut LinePoints,
    ) -> Result<bool> {
        let ctx = self.context();
        let sae = ShapeAnalysisEdge::new();
        let line_c: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_lin2d(line)));
        let j_gac = Geom2dAdaptorCurve::new(&line_c)?;
        let isnonmanifold = wire.orientation() == Orientation::Internal;

        if wire.is_vertex() {
            let surf = surface_of(&self.face).ok_or(Error::NullObject("ShapeFix_ComposeShell: no surface"))?;
            let vert = wire.get_vertex().clone();
            let p3d = point_of(&vert)?;
            let p2d = ShapeAnalysisSurface::new(surf)?.value_of_uv(p3d, CONFUSION)?;
            if point_line_position(&p2d, line).0 != IOR_UNDEF {
                return Ok(false);
            }
            let mut vert_new = Builder.make_vertex(&p3d, tol_of(&vert)?);
            vert_new.set_orientation(Orientation::Forward);
            ctx.replace(&vert, &vert_new);
            points.push(param_point_on_line(&p2d, line), ITP_TANG, vert_new.as_shape().clone());
            wire.set_vertex(vert_new);
            return Ok(true);
        }

        let sewd = wire.wire_data().clone();
        let nbe = sewd.nb_edges();
        // In closed mode the line may be met one period further: 1 for V, -1 for U.
        let mut closed_dir = 0;
        if self.closed_mode {
            if self.u_closed && line.direction().x().abs() < P_CONFUSION {
                closed_dir = -1;
            } else if self.v_closed && line.direction().y().abs() < P_CONFUSION {
                closed_dir = 1;
            }
        }
        let half_period = 0.5 * if closed_dir < 0 { self.u_period } else if closed_dir > 0 { self.v_period } else { 0. };

        let mut pts = WirePoints::default();
        let (mut first_code, mut prev_code) = (0, 0);
        let (mut first_pos, mut prev_pos) = (Pnt2d::new(0., 0.), Pnt2d::new(0., 0.));
        let (mut first_dev, mut prev_dev) = (0., 0.);
        for iedge in 1..=nbe {
            let e = sewd.edge(iedge);
            let isreversed = e.orientation() == Orientation::Reversed;
            let (Some(mut c2d), f, l) = sae.pcurve_face(&e, &self.face, false) else { continue };
            let (mut posf, mut posl) = (c2d.value(f)?, c2d.value(l)?);
            let (mut pppf, mut pppl) = (posf, posl);
            let mut nb_iter = 1;
            let mut shift_next = Vec2d::new(0., 0.);
            if self.closed_mode && closed_dir != 0 {
                let mut bx = occt_bnd::BndBox2d::new();
                ShapeAnalysisCurve::new().fill_bnd_box(&c2d, f, l, 41, true, &mut bx)?;
                let (umin, vmin, umax, vmax) = bx.get()?;
                let by_u = closed_dir < 0;
                let (x, period, bmin, bmax) = if by_u {
                    (line.location().x(), self.u_period, umin, umax)
                } else {
                    (line.location().y(), self.v_period, vmin, vmax)
                };
                let vec = |d: f64| if by_u { Vec2d::new(d, 0.) } else { Vec2d::new(0., d) };
                let moved = |p: Pnt2d, d: f64| if by_u { Pnt2d::new(p.x() + d, p.y()) } else { Pnt2d::new(p.x(), p.y() + d) };
                let along = |p: &Pnt2d| if by_u { p.x() } else { p.y() };
                let shift = adjust_to_period(bmin, x - period, x);
                if shift != 0. {
                    let mut c = (*c2d).clone();
                    c.translate(&vec(shift))?;
                    c2d = Arc::new(c);
                    pppf = moved(pppf, shift);
                    pppl = moved(pppl, shift);
                }
                let dmax = bmax + shift - x;
                shift_next = vec(if dmax > 0. { -period } else { period });
                nb_iter = (1. + dmax.abs() / period) as i32;
                posf = moved(posf, adjust_by_period(along(&posf), x, period));
                posl = moved(posl, adjust_by_period(along(&posl), x, period));
            }

            // Is the line crossed between two edges?
            let mut pos = if isreversed { posl } else { posf };
            let (code, dev) = point_line_position(&pos, line);
            if iedge == 1 {
                first_code = code;
                first_pos = pos;
                first_dev = dev;
            } else if (code == IOR_UNDEF || code != prev_code) && (closed_dir == 0 || (dev - prev_dev).abs() < half_period) {
                pts.line.push(param_points_on_line(&pos, &prev_pos, line));
                pts.par.push(if isreversed { l } else { f });
                pts.edge.push(iedge);
            }
            pos = if isreversed { posf } else { posl };
            (prev_code, prev_dev) = point_line_position(&pos, line);
            prev_pos = pos;

            // The crossings of the edge itself.
            for iter in 1..=nb_iter {
                let i_dom = Domain::new(&pppf, f, TOLINT, &pppl, l, TOLINT);
                let i_gac = Geom2dAdaptorCurve::new(&c2d)?;
                let mut inter = GInter::new();
                inter.perform_domains(&j_gac, &GInter::compute_domain(&j_gac, TOLINT)?, &i_gac, &i_dom, TOLINT, TOLINT)?;
                if inter.is_done() {
                    for i in 1..=inter.nb_points()? {
                        let ip = inter.point(i)?;
                        if ip.transition_of_second().position_on_curve() == Position::Middle || (code != IOR_UNDEF && prev_code != IOR_UNDEF) {
                            pts.line.push(ip.param_on_first());
                            pts.par.push(ip.param_on_second());
                        }
                    }
                    for i in 1..=inter.nb_segments()? {
                        let is = inter.segment(i)?;
                        if is.has_first_point() {
                            let ip = is.first_point()?;
                            pts.line.push(ip.param_on_first());
                            pts.par.push(ip.param_on_second());
                        }
                        if is.has_last_point() {
                            let ip = is.last_point()?;
                            pts.line.push(ip.param_on_first());
                            pts.par.push(ip.param_on_second());
                        }
                    }
                }
                if iter < nb_iter {
                    let mut c = (*c2d).clone();
                    c.translate(&shift_next)?;
                    c2d = Arc::new(c);
                    pppf = Pnt2d::from_xy(pppf.xy().added(shift_next.xy()));
                    pppl = Pnt2d::from_xy(pppl.xy().added(shift_next.xy()));
                }
            }

            // The new points in the order along the edge.
            let start = pts.edge.len();
            for p in &mut pts.par[start..] {
                if *p < f {
                    *p = f;
                } else if *p > l {
                    *p = l;
                }
            }
            let n = pts.len();
            for i in (start + 1..n).rev() {
                for j in start..i {
                    if isreversed == (pts.par[j + 1] < pts.par[j]) {
                        continue;
                    }
                    pts.line.swap(j, j + 1);
                    pts.par.swap(j, j + 1);
                }
            }
            pts.edge.resize(n, iedge);

            // Is the line crossed between the last edge and the first?
            if iedge == nbe
                && wire.orientation() != Orientation::External
                && wire.orientation() != Orientation::Internal
                && (prev_code == IOR_UNDEF || prev_code != first_code)
                && (closed_dir == 0 || (first_dev - prev_dev).abs() < half_period)
            {
                pts.line.push(param_points_on_line(&pos, &first_pos, line));
                pts.par.push(if isreversed { f } else { l });
                pts.edge.push(iedge);
            }
        }
        if pts.len() < 1 {
            return Ok(false);
        }

        // In closed mode double points go: twice on an edge, or at the end of one edge and the begin of the next.
        if self.closed_mode && pts.len() > 1 {
            let mut j = pts.len() - 1;
            let mut i = 0;
            while i < pts.len() {
                occt_parallel::tick();
                if i == j {
                    break;
                }
                let mut double = pts.edge[i] == pts.edge[j] && (pts.par[i] - pts.par[j]).abs() < P_CONFUSION;
                if !double && (nbe == 1 || pts.edge[i] == (pts.edge[j] % nbe) + 1) {
                    let (e1, e2) = (sewd.edge(pts.edge[j]), sewd.edge(pts.edge[i]));
                    let (a1, b1) = bt::range_on_face(&e1, &self.face);
                    let (a2, b2) = bt::range_on_face(&e2, &self.face);
                    let end1 = if e1.orientation() == Orientation::Forward { b1 } else { a1 };
                    let beg2 = if e2.orientation() == Orientation::Forward { a2 } else { b2 };
                    double = (pts.par[j] - end1).abs() < P_CONFUSION && (pts.par[i] - beg2).abs() < P_CONFUSION;
                }
                if double {
                    pts.remove(i);
                    if j > i {
                        j -= 1;
                    }
                    continue;
                }
                j = i;
                i += 1;
            }
        }

        // On which side the wire goes between the points.
        let n = pts.len();
        let mut segment_codes = Vec::with_capacity(n);
        for i in 0..n {
            let j = if i + 1 < n { i + 1 } else { 0 };
            segment_codes.push(self.compute_code(&sewd, line, pts.edge[i], pts.edge[j], pts.par[i], pts.par[j], isnonmanifold)?);
        }

        let mut int_code: Vec<i32> = Vec::new();
        let mut new_seg_codes: Vec<i32> = Vec::new();
        if wire.orientation() == Orientation::External {
            int_code = vec![ITP_TANG | IOR_BOTH; n];
            new_seg_codes.clone_from(&segment_codes);
        } else {
            if wire.orientation() != Orientation::Internal {
                // Points between two pieces on the line say nothing.
                let mut i = 0;
                while i < pts.len() {
                    occt_parallel::tick();
                    let len = pts.len();
                    let j = if i > 0 { i - 1 } else { len - 1 };
                    let k = if i + 1 < len { i + 1 } else { 0 };
                    if segment_codes[j] == IOR_UNDEF
                        && segment_codes[i] == IOR_UNDEF
                        && !(self.closed_mode && (pts.line[i] - pts.line[j]) * (pts.line[k] - pts.line[i]) <= 0.)
                    {
                        pts.remove(i);
                        segment_codes.remove(i);
                        continue;
                    }
                    i += 1;
                }
            }
            let len = pts.len();
            if len < 1 {
                return Ok(false);
            }
            let mut j = len - 1;
            for i in 0..len {
                let mut codej = segment_codes[j];
                let mut codei = segment_codes[i];
                if self.closed_mode {
                    if codej & IOR_BOTH == IOR_BOTH {
                        codej = if codej & IOR_POS != 0 { IOR_RIGHT } else { IOR_LEFT };
                    }
                    if codei & IOR_BOTH == IOR_BOTH {
                        codei = if codei & IOR_POS != 0 { IOR_LEFT } else { IOR_RIGHT };
                    }
                    new_seg_codes.push(codei);
                    if pts.edge[i] == pts.edge[j] {
                        new_seg_codes.push(codej);
                    }
                } else {
                    new_seg_codes.push(codei);
                }
                let mut ipcode = codej | codei;
                if codej == IOR_UNDEF {
                    ipcode |= if pts.line[i] > pts.line[j] { ITP_ENDSEG } else { ITP_BEGSEG };
                } else if codei == IOR_UNDEF {
                    let next = if i + 1 < len { i + 1 } else { 0 };
                    ipcode |= if pts.line[next] > pts.line[i] { ITP_BEGSEG } else { ITP_ENDSEG };
                } else if i == j {
                    ipcode |= if ipcode & IOR_BOTH == IOR_BOTH && !isnonmanifold { ITP_INTER } else { ITP_TANG };
                } else if codei == codej || isnonmanifold {
                    ipcode |= ITP_TANG;
                } else {
                    ipcode |= ITP_INTER;
                }
                int_code.push(ipcode);
                j = i;
            }
        }

        let (new_wire, int_vertices) = self.split_wire(wire, &mut pts.edge, &pts.par, &new_seg_codes, is_cut_by_u, cut_index)?;
        *wire = new_wire;
        for i in 0..pts.len() {
            let v = int_vertices.get(i).ok_or(Error::OutOfRange("ShapeFix_ComposeShell::SplitByLine: a point without vertex"))?;
            points.push(pts.line[i], int_code[i], v.clone());
        }
        Ok(true)
    }

    /// SplitByLine: cuts all wires by a line and adds the pieces of the line that lie in the face.
    fn split_by_line(&mut self, wires: &mut Vec<ShapeFixWireSegment>, line: &Lin2d, is_cut_by_u: bool, cut_index: i32) -> Result<()> {
        let ctx = self.context();
        let b = Builder;
        let mut pts = LinePoints::default();
        for w in wires.iter_mut() {
            self.split_wire_by_line(w, line, is_cut_by_u, cut_index, &mut pts)?;
        }
        // Along the line.
        for i in (1..pts.par.len()).rev() {
            for j in 0..i {
                if pts.par[j] > pts.par[j + 1] {
                    pts.par.swap(j, j + 1);
                    pts.code.swap(j, j + 1);
                    pts.vertex.swap(j, j + 1);
                }
            }
        }
        // Where a piece on the line ends and another begins, one point is enough.
        let mut i = 0;
        while i + 1 < pts.par.len() {
            occt_parallel::tick();
            let apart = (pts.par[i + 1] - pts.par[i]).abs() > P_CONFUSION && !pts.vertex[i].is_same(&pts.vertex[i + 1]);
            let (c1, c2) = (pts.code[i], pts.code[i + 1]);
            if !apart && ((c1 & ITP_ENDSEG != 0 && c2 & ITP_BEGSEG != 0) || (c1 & ITP_BEGSEG != 0 && c2 & ITP_ENDSEG != 0)) {
                let code = (c1 | c2) & IOR_BOTH;
                pts.code[i] = code | if code == IOR_BOTH { ITP_INTER } else { ITP_TANG };
                pts.par.remove(i + 1);
                pts.code.remove(i + 1);
                pts.vertex.remove(i + 1);
            }
            i += 1;
        }

        // Between two points inside the face a new edge.
        let mut parity = 0;
        let mut halfparity = 0;
        let mut tanglevel = 0;
        let nb = pts.par.len();
        for i in 0..nb {
            let code = pts.code[i];
            let interior = tanglevel == 0 && parity % 2 != 0;
            if code & ITP_INTER != 0 {
                parity += 1;
            } else if code & (ITP_BEGSEG | ITP_ENDSEG) != 0 {
                tanglevel += if code & ITP_BEGSEG != 0 { 1 } else { -1 };
                if halfparity == 0 {
                    halfparity = code & IOR_BOTH;
                } else if halfparity != (code & IOR_BOTH) {
                    parity += 1;
                }
            }
            if !interior || i == 0 {
                continue;
            }
            let mut v1 = as_v(&ctx.apply(&pts.vertex[i - 1]));
            let mut v2 = as_v(&ctx.apply(&pts.vertex[i]));
            if v1.is_null() || v2.is_null() {
                return Err(Error::NullObject("ShapeFix_ComposeShell::SplitByLine: a vertex was removed"));
            }
            // A piece shorter than a tolerance: its ends become one vertex.
            let can_be_merged = i > 1 || i + 1 < nb;
            let mut max_tol = self.root.max_tolerance();
            if max_tol <= 2. * CONFUSION {
                max_tol = INFINITE;
            }
            let tol1 = min(tol_of(&v1)?, max_tol);
            let tol2 = min(tol_of(&v2)?, max_tol);
            let d = point_of(&v1)?.square_distance(&point_of(&v2)?);
            if pts.par[i] - pts.par[i - 1] < P_CONFUSION || (can_be_merged && (d <= tol1 * tol1 || d <= tol2 * tol2)) {
                if !v1.is_same(&v2) {
                    let v = ShapeBuildVertex.combine_vertex(&v1, &v2, 1.0001)?;
                    ctx.replace(&v1, &v.oriented(v1.orientation()));
                    ctx.replace(&v2, &v.oriented(v2.orientation()));
                }
                continue;
            }
            let edge = b.make_edge_empty();
            v1.set_orientation(Orientation::Forward);
            v2.set_orientation(Orientation::Reversed);
            b.add(&edge, &v1)?;
            b.add(&edge, &v2)?;
            let lin = || -> HCurve2d { Arc::new(Curve2d::Line(Line2d::from_lin2d(line))) };
            b.update_edge_pcurves_face(&edge, Some(lin()), Some(lin()), &self.face, CONFUSION)?;
            b.range_face(&edge, &self.face, pts.par[i - 1], pts.par[i])?;
            let mut sbwd = WireData::new();
            sbwd.add_edge(&edge, 0);
            let mut seg = ShapeFixWireSegment::from_wire_data(&sbwd, Orientation::External);
            define_patch(&mut seg, IOR_UNDEF, is_cut_by_u, cut_index);
            // In the other direction the patch follows from the parameter.
            let (joints, closed) = if is_cut_by_u { (self.grid.v_joint_values(), self.v_closed) } else { (self.grid.u_joint_values(), self.u_closed) };
            let shift = if self.closed_mode && closed { adjust_to_period(pts.par[i - 1] - TOLINT, joints[0], joints[1]) } else { 0. };
            let par = pts.par[i - 1] + shift;
            let lo = patch_index(par + P_CONFUSION, joints, closed);
            let hi = patch_index(par - P_CONFUSION, joints, closed) + 1;
            if is_cut_by_u {
                seg.define_iv_min(1, lo);
                seg.define_iv_max(1, hi);
            } else {
                seg.define_iu_min(1, lo);
                seg.define_iu_max(1, hi);
            }
            wires.push(seg);
        }
        if parity % 2 != 0 {
            self.status |= encode_status(Status::Fail4);
        }
        for w in wires.iter_mut() {
            let mut j = 1;
            while j <= w.nb_edges() {
                occt_parallel::tick();
                let n = apply_context(w, j, &ctx)?;
                if n <= 0 {
                    return Err(Error::NotDone("ShapeFix_ComposeShell::SplitByLine: edge dismissed"));
                }
                j += n;
            }
        }
        Ok(())
    }

    /// SplitByGrid: cuts the wires by all joints of the grid.
    fn split_by_grid(&mut self, seqw: &mut Vec<ShapeFixWireSegment>) -> Result<()> {
        let (uf, ul, vf, vl) = occt_bnd::brep_bnd_lib::uv_bounds(&self.face)?;
        let (umin, umax, vmin, vmax) = self.grid.bounds();
        let pprec = TOLINT;
        // The patches that a wire can lie in at first.
        let uj = self.grid.u_joint_values().to_vec();
        let vj = self.grid.v_joint_values().to_vec();
        let (uc, vc) = (self.u_closed, self.v_closed);
        if self.closed_mode {
            for wire in seqw.iter_mut() {
                let tmp_f = as_f(&self.face.empty_copied().oriented(Orientation::Forward));
                Builder.add(&tmp_f, &wire.wire_data().wire())?;
                let (mut uf1, mut ul1, mut vf1, mut vl1) = get_face_uv_bounds(&tmp_f)?;
                let shift_u = if uc { adjust_to_period(ul1 - pprec, uj[0], uj[1]) } else { 0. };
                let shift_v = if vc { adjust_to_period(vl1 - pprec, vj[0], vj[1]) } else { 0. };
                uf1 += shift_u;
                ul1 += shift_u;
                vf1 += shift_v;
                vl1 += shift_v;
                let iumin = patch_index(uf1 + pprec, &uj, uc).max(0);
                let iumax = patch_index(ul1 - pprec, &uj, uc) + 1;
                let ivmin = patch_index(vf1 + pprec, &vj, vc).max(0);
                let ivmax = patch_index(vl1 - pprec, &vj, vc) + 1;
                for j in 1..=wire.nb_edges() {
                    wire.define_iu_min(j, iumin);
                    wire.define_iu_max(j, iumax);
                    wire.define_iv_min(j, ivmin);
                    wire.define_iv_max(j, ivmax);
                }
            }
        } else {
            let iumin = patch_index(uf + pprec, &uj, uc);
            let iumax = patch_index(ul - pprec, &uj, uc) + 1;
            let ivmin = patch_index(vf + pprec, &vj, vc);
            let ivmax = patch_index(vl - pprec, &vj, vc) + 1;
            for wire in seqw.iter_mut() {
                for j in 1..=wire.nb_edges() {
                    wire.define_iu_min(j, iumin);
                    wire.define_iu_max(j, iumax);
                    wire.define_iv_min(j, ivmin);
                    wire.define_iv_max(j, ivmax);
                }
            }
        }
        for by_u in [true, false] {
            let (joints, closed) = if by_u { (&uj, uc) } else { (&vj, vc) };
            let (first, last, gmin, gmax) = if by_u { (uf, ul, umin, umax) } else { (vf, vl, vmin, vmax) };
            let line_at = |x: f64| if by_u { Lin2d::new(Pnt2d::new(x, 0.), Dir2d::DY) } else { Lin2d::new(Pnt2d::new(0., x), Dir2d::DX) };
            for i in if closed { 1 } else { 2 }..joints.len() {
                let x = joints[i - 1];
                if self.closed_mode || !closed {
                    self.split_by_line(seqw, &line_at(x), by_u, i as i32)?;
                    continue;
                }
                let period = gmax - gmin;
                let mut sh = adjust_to_period(x, first, first + period);
                let mut turns = 0;
                while x + sh <= last + pprec {
                    occt_parallel::tick();
                    let cut_index = patch_index(x + sh + pprec, joints, closed);
                    self.split_by_line(seqw, &line_at(x + sh), by_u, cut_index)?;
                    sh += period;
                    turns += 1;
                    if turns > 1_000 {
                        return Err(Error::OutOfRange("ShapeFix_ComposeShell::SplitByGrid: the face goes round without end"));
                    }
                }
            }
        }
        Ok(())
    }

    /// BreakWires: the wires are broken at the ends of the edges on the joints.
    fn break_wires(&self, seqw: &mut Vec<ShapeFixWireSegment>) {
        let sae = ShapeAnalysisEdge::new();
        let mut split_vertices = MapOfShape::new();
        for w in seqw.iter() {
            let ori_wire = w.orientation();
            if is_manifold(ori_wire) {
                continue;
            }
            for j in 1..=w.nb_edges() {
                let edge = w.edge(j);
                if ori_wire == Orientation::External || edge.orientation() == Orientation::External {
                    split_vertices.add(&sae.first_vertex(&edge));
                    split_vertices.add(&sae.last_vertex(&edge));
                }
            }
        }
        let mut out: Vec<ShapeFixWireSegment> = Vec::with_capacity(seqw.len());
        for wire in seqw.drain(..) {
            let ori = wire.orientation();
            let nb = wire.nb_edges();
            let first = (1..=nb).find(|&j| split_vertices.contains(&sae.first_vertex(&wire.edge(j))));
            let (false, Some(j)) = (wire.is_vertex(), first) else {
                out.push(wire);
                continue;
            };
            // A closed wire begins at the first break.
            let mut shift = 0;
            if j > 1 && !self.closed_mode && wire.is_closed() && !split_vertices.contains(&sae.first_vertex(&wire.edge(1))) {
                shift = j - 1;
            }
            let mut nbnew = 0;
            let mut new_wire = ShapeFixWireSegment::new();
            let mut cur_ori = ori;
            for ind in 1..=nb {
                let j = 1 + (ind - 1 + shift) % nb;
                let mut edge = wire.edge(j);
                if ind == 1 || split_vertices.contains(&sae.first_vertex(&edge)) {
                    if new_wire.nb_edges() != 0 {
                        new_wire.set_orientation(cur_ori);
                        out.push(new_wire.clone());
                        nbnew += 1;
                    }
                    new_wire.clear();
                    cur_ori = ori;
                }
                let (iumin, iumax, ivmin, ivmax) = wire.get_patch_index(j);
                if ori == Orientation::Internal && edge.orientation() == Orientation::External {
                    cur_ori = Orientation::External;
                    edge.set_orientation(Orientation::Forward);
                    nbnew += 1;
                }
                new_wire.add_edge_indexed(0, &edge, iumin, iumax, ivmin, ivmax);
            }
            if nbnew != 0 {
                new_wire.set_orientation(cur_ori);
                out.push(new_wire);
            } else {
                out.push(wire);
            }
        }
        *seqw = out;
    }

    /// IsShortSegment: 1 when all edges of the segment lie within the tolerance of its vertex, -1 when they do so only
    /// in space, 0 when they do not.
    fn is_short_segment(&self, seg: &ShapeFixWireSegment) -> Result<i32> {
        let sae = ShapeAnalysisEdge::new();
        if seg.nb_edges() == 0 {
            return Err(Error::OutOfRange("ShapeFix_ComposeShell: a segment without edges"));
        }
        let vf = seg.first_vertex();
        if !vf.is_same(&seg.last_vertex()) {
            return Ok(0);
        }
        let pnt = point_of(&vf)?;
        let tol = tol_of(&vf)?;
        let mut code = 1;
        for i in 1..=seg.nb_edges() {
            let edge = seg.edge(i);
            if !vf.is_same(&sae.last_vertex(&edge)) {
                return Ok(0);
            }
            let (Some(c2d), f, l) = sae.pcurve_face(&edge, &self.face, true) else { continue };
            let end_pnt = c2d.value(l)?;
            let mid_pnt = c2d.value((f + l) / 2.)?;
            if !is_coincided(&end_pnt, &mid_pnt, self.u_resolution, self.v_resolution, tol) {
                code = -1;
            }
            let mut mid = self.grid.d0(mid_pnt.x(), mid_pnt.y())?;
            if !self.loc.is_identity() {
                mid.transform(self.loc.transformation());
            }
            if mid.square_distance(&pnt) > tol * tol {
                return Ok(0);
            }
        }
        Ok(code)
    }

    /// CollectWires: makes closed wires of the segments, at each vertex with the segment that goes on best.
    fn collect_wires(&mut self, seqw: &mut Vec<ShapeFixWireSegment>) -> Result<Vec<ShapeFixWireSegment>> {
        let sae = ShapeAnalysisEdge::new();
        let (surf, loc) = bt::surface(&self.face);
        let surf = surf.ok_or(Error::NullObject("ShapeFix_ComposeShell: no surface"))?;
        let (nu, nv) = (self.grid.nb_u_patches() as i32, self.grid.nb_v_patches() as i32);
        let mut wires: Vec<ShapeFixWireSegment> = Vec::new();
        let mut shorts: Vec<i32> = Vec::with_capacity(seqw.len());
        let mut i = 0;
        while i < seqw.len() {
            occt_parallel::tick();
            if seqw[i].is_vertex() || seqw[i].orientation() == Orientation::Internal {
                wires.push(seqw.remove(i));
                continue;
            }
            let short = self.is_short_segment(&seqw[i])?;
            shorts.push(short);
            if short > 0
                && (seqw[i].orientation() == Orientation::External || (seqw[i].nb_edges() == 1 && bt::degenerated(&seqw[i].edge(1))))
            {
                seqw[i].set_orientation(Orientation::Internal);
            }
            i += 1;
        }

        let mut sbwd: Option<WireData> = None;
        let mut end_pnt = Pnt2d::new(0., 0.);
        let mut first_pnt = Pnt2d::new(0., 0.);
        let mut end_tan = Vec2d::new(0., 0.);
        let mut first_tan = Vec2d::new(0., 0.);
        let (mut first_v, mut end_v) = (Vertex::default(), Vertex::default());
        let (mut first_edge, mut last_edge) = (Edge::default(), Edge::default());
        let mut tol = 0.;
        let mut range = [0i32; 4];
        let (mut dsu, mut dsv) = (0., 0.);
        let mut can_be_closed = false;
        loop {
            occt_parallel::tick();
            let mut index: Option<usize> = None;
            let mut misoriented = true;
            let mut samepatch = false;
            let mut reverse = false;
            let mut connected = false;
            let mut angle = -std::f64::consts::PI;
            let mut mindist = precision::REAL_LAST;
            let mut weight = 0;
            let (mut shiftu, mut shiftv) = (0., 0.);
            for i in 0..seqw.len() {
                let seg = &seqw[i];
                let an_or = seg.orientation();
                if seg.is_vertex() || an_or == Orientation::Internal {
                    continue;
                }
                // A new wire begins with a segment of the old boundary.
                if sbwd.is_none() {
                    if shorts[i] > 0 || an_or == Orientation::External {
                        continue;
                    }
                    if an_or == Orientation::Forward {
                        reverse = true;
                    }
                    index = Some(i);
                    range = seg.get_patch_index(1).into();
                    misoriented = false;
                    dsu = 0.;
                    dsv = 0.;
                    break;
                }
                let sp = is_same_patch(seg, nu, nv, &mut range, false);
                if !sp && (can_be_closed || (index.is_some() && samepatch)) {
                    continue;
                }
                let wire = seg.wire_data();
                let nbe = wire.nb_edges();
                for at_last in [false, true] {
                    let v = if at_last { seg.last_vertex() } else { seg.first_vertex() };
                    if !end_v.is_same(&v) {
                        continue;
                    }
                    let misor = an_or == if at_last { Orientation::Reversed } else { Orientation::Forward };
                    // Back on the same edge only when there is nothing else.
                    if last_edge.is_same(&wire.edge(if at_last { nbe } else { 1 })) {
                        if index.is_none() && !can_be_closed {
                            index = Some(i);
                            reverse = at_last;
                            connected = true;
                            misoriented = misor;
                            samepatch = sp;
                            weight = if sp { 16 } else { 0 } + 8 + if misor { 0 } else { 4 };
                            dsu = 0.;
                            dsv = 0.;
                        }
                        continue;
                    }
                    let mut l_pnt = Pnt2d::new(0., 0.);
                    let mut l_vec = Vec2d::new(0., 0.);
                    let mut edge_tol = 0.;
                    let mut found = false;
                    for k in 1..=nbe {
                        let edge = if at_last { as_e(&wire.edge(nbe - k + 1).reversed()) } else { wire.edge(k) };
                        edge_tol = bt::tolerance_edge(&edge);
                        if sae.end_tangent2d(&edge, &surf, &loc, false, &mut l_pnt, &mut l_vec, 1.0e-3)? {
                            found = true;
                            break;
                        }
                    }
                    if !found {
                        self.status |= encode_status(Status::Fail2);
                    }
                    if self.closed_mode {
                        if self.u_closed {
                            shiftu = adjust_by_period(l_pnt.x(), end_pnt.x(), self.u_period);
                            l_pnt.set_x(l_pnt.x() + shiftu);
                        }
                        if self.v_closed {
                            shiftv = adjust_by_period(l_pnt.y(), end_pnt.y(), self.v_period);
                            l_pnt.set_y(l_pnt.y() + shiftv);
                        }
                    }
                    let mut ang = if shorts[i] > 0 { std::f64::consts::PI } else { end_tan.angle(&l_vec)? };
                    if self.closed_mode && shorts[i] <= 0 && std::f64::consts::PI - ang < precision::angular() {
                        ang = 0.;
                    }
                    let ctol = max(edge_tol, tol_of(&end_v)?);
                    let conn = is_coincided(&end_pnt, &l_pnt, self.u_resolution, self.v_resolution, ctol);
                    let dist = end_pnt.square_distance(&l_pnt);
                    let w1 = if sp { 16 } else { 0 } + if conn { 4 } else { 0 } + if misor { 0 } else { 8 };
                    let tail1 = if !conn && dist < mindist { 2 } else { 0 } + i32::from(ang > angle);
                    let tail2 = if !connected && dist > mindist { 2 } else { 0 } + i32::from(ang < angle);
                    if w1 + tail1 <= weight + tail2 {
                        continue;
                    }
                    index = Some(i);
                    reverse = at_last;
                    angle = ang;
                    mindist = dist;
                    connected = conn;
                    misoriented = misor;
                    samepatch = sp;
                    weight = w1;
                    dsu = shiftu;
                    dsv = shiftv;
                }
            }

            if let Some(ix) = index {
                if misoriented {
                    self.invert_edge_status = true;
                }
                if sbwd.is_some() && samepatch {
                    is_same_patch(&seqw[ix], nu, nv, &mut range, true);
                }
                let seg = &mut seqw[ix];
                if self.closed_mode {
                    range = seg.get_patch_index(1).into();
                }
                let sbwd = sbwd.get_or_insert_with(WireData::new);
                if reverse {
                    let mut wire = WireData::new();
                    wire.set_manifold_mode(false);
                    wire.add_wire_data(seg.wire_data(), 0);
                    wire.reverse_on_face(&self.face);
                    sbwd.add_wire_data(&wire, 0);
                } else {
                    sbwd.add_wire_data(seg.wire_data(), 0);
                }
                // An edge on a joint is taken twice, once in each direction.
                seg.set_orientation(if seg.orientation() == Orientation::External {
                    if reverse {
                        Orientation::Reversed
                    } else {
                        Orientation::Forward
                    }
                } else {
                    Orientation::Internal
                });
            }
            let Some(wd) = &sbwd else { break };

            if end_v.is_null() {
                first_edge = wd.edge(1);
                first_v = sae.first_vertex(&first_edge);
                sae.end_tangent2d(&first_edge, &surf, &loc, false, &mut first_pnt, &mut first_tan, 1.0e-3)?;
            }
            if index.is_some_and(|ix| shorts[ix] <= 0 || end_v.is_null()) {
                last_edge = wd.edge(wd.nb_edges());
                end_v = sae.last_vertex(&last_edge);
                tol = tol_of(&end_v)?;
                let mut k = wd.nb_edges();
                while k >= 1 && !sae.end_tangent2d(&wd.edge(k), &surf, &loc, true, &mut end_pnt, &mut end_tan, 1.0e-3)? {
                    occt_parallel::tick();
                    k -= 1;
                }
                if k < 1 {
                    self.status |= encode_status(Status::Fail2);
                }
                if self.u_closed {
                    end_pnt.set_x(end_pnt.x() + dsu);
                }
                if self.v_closed {
                    end_pnt.set_y(end_pnt.y() + dsv);
                }
            }

            can_be_closed = end_v.is_same(&first_v);
            if index.is_none()
                || (can_be_closed
                    && !last_edge.is_same(&first_edge)
                    && is_coincided(&end_pnt, &first_pnt, self.u_resolution, self.v_resolution, 2. * tol))
            {
                if !end_v.is_same(&sae.first_vertex(&first_edge)) {
                    self.status |= encode_status(Status::Fail5);
                }
                let mut s = ShapeFixWireSegment::from_wire_data(wd, Orientation::Forward);
                s.define_iu_min(1, range[0]);
                s.define_iu_max(1, range[1]);
                s.define_iv_min(1, range[2]);
                s.define_iv_max(1, range[3]);
                wires.push(s);
                sbwd = None;
                end_v = Vertex::default();
                can_be_closed = false;
            }
        }

        // The short segments left over go into the wires that pass their vertex.
        for i in 0..seqw.len() {
            if shorts[i] != 1 || seqw[i].is_vertex() || matches!(seqw[i].orientation(), Orientation::Internal | Orientation::External) {
                continue;
            }
            let wd = seqw[i].wire_data().clone();
            let v = seqw[i].first_vertex();
            let mut best: Option<(usize, i32)> = None;
            let mut mindist = 0.;
            let mut samepatch = false;
            let mut range: [i32; 4] = seqw[i].get_patch_index(1).into();
            let (mut p2d, mut vec) = (Pnt2d::new(0., 0.), Vec2d::new(0., 0.));
            sae.end_tangent2d(&wd.edge(1), &surf, &loc, false, &mut p2d, &mut vec, 0.)?;
            for (j, w) in wires.iter().enumerate() {
                for k in 1..=w.nb_edges() {
                    let e = w.edge(k);
                    if !v.is_same(&sae.first_vertex(&e)) {
                        continue;
                    }
                    let sp = is_same_patch(w, nu, nv, &mut range, false);
                    if samepatch && !sp {
                        continue;
                    }
                    let mut pp = Pnt2d::new(0., 0.);
                    sae.end_tangent2d(&e, &surf, &loc, false, &mut pp, &mut vec, 0.)?;
                    let dist = pp.square_distance(&p2d);
                    if (sp && !samepatch) || best.is_none() || mindist > dist {
                        best = Some((j, k));
                        mindist = dist;
                        samepatch = sp;
                    }
                }
            }
            match best {
                None => wires.push(ShapeFixWireSegment::from_wire_data(&wd, Orientation::Forward)),
                Some((j, k)) => {
                    for n in 1..=wd.nb_edges() {
                        wires[j].wire_data_mut().add_edge(&wd.edge(n), k + n - 1);
                    }
                }
            }
        }
        Ok(wires)
    }

    /// GetMiddlePoint: the middle of a wire in the parameters.
    fn middle_point(&self, wire: &ShapeFixWireSegment) -> Result<Pnt2d> {
        if wire.is_vertex() {
            let surf = surface_of(&self.face).ok_or(Error::NullObject("ShapeFix_ComposeShell: no surface"))?;
            return Ok(ShapeAnalysisSurface::new(surf)?.value_of_uv(point_of(wire.get_vertex())?, CONFUSION)?);
        }
        let mut bx = occt_bnd::BndBox2d::new();
        let sae = ShapeAnalysisEdge::new();
        for i in 1..=wire.nb_edges() {
            if let (Some(c2d), cf, cl) = sae.pcurve_face(&wire.edge(i), &self.face, false) {
                ShapeAnalysisCurve::new().fill_bnd_box(&c2d, cf, cl, 3, false, &mut bx)?;
            }
        }
        if bx.is_void() {
            return Ok(Pnt2d::new(0., 0.));
        }
        let (xmin, ymin, xmax, ymax) = bx.get()?;
        Ok(Pnt2d::new(0.5 * (xmax + xmin), 0.5 * (ymax + ymin)))
    }

    /// MakeFacesOnPatch: faces of the wires on one patch, each outer wire with the holes that lie in it.
    fn make_faces_on_patch(&mut self, faces: &mut Vec<Shape>, surf: &HSurface, mut loops: Vec<Shape>) -> Result<()> {
        let b = Builder;
        let new_face = |loc: &Location| b.make_face_loc(Some(surf.clone()), loc, CONFUSION);
        if loops.len() == 1 {
            let face = new_face(&self.loc);
            if loops[0].shape_type() != ShapeEnum::Wire {
                return Ok(());
            }
            b.add(&face, &loops[0])?;
            if self.invert_edge_status {
                // Some edges were taken against their direction: which side is the face?
                let mut sff = ShapeFixFace::from_face(&face)?;
                sff.modes.fix_add_natural_bound = 0;
                sff.fix_orientation()?;
                faces.push(sff.face().as_shape().clone());
            } else {
                faces.push(face.as_shape().clone());
            }
            return Ok(());
        }
        let ctx = self.context();
        let pf = new_face(&self.loc);
        let tr_surf = surface_of(&pf).ok_or(Error::NullObject("ShapeFix_ComposeShell: no surface"))?;
        let mut surf_tool = ShapeAnalysisSurface::new(tr_surf)?;
        let bounds_face = |s: &Shape| s.shape_type() == ShapeEnum::Wire && is_manifold(s.orientation());

        // The wires that lie in no other are the outer ones.
        let mut roots: Vec<Shape> = Vec::new();
        for i in 0..loops.len() {
            if !bounds_face(&loops[i]) {
                continue;
            }
            let edges: Vec<Edge> = TIter::new(&loops[i], true, true).map(|e| as_e(&e)).collect();
            let Some(first) = edges.iter().position(|e| is_manifold(e.orientation())) else { continue };
            let (Some(cw), cf, cl) = pcurve(&edges[first], &pf) else { continue };
            let unp = cw.value(0.5 * (cf + cl))?;
            // An edge iterator that goes on from the first edge, for all other wires.
            let mut at = first;
            let mut inside_other = false;
            for (j, other) in loops.iter().enumerate() {
                if i == j || !bounds_face(other) {
                    continue;
                }
                let tmp = b.make_wire();
                let mut nbe = 0;
                for x in TIter::new(other, true, true) {
                    if is_manifold(x.orientation()) {
                        b.add(&tmp, &x)?;
                        nbe += 1;
                    }
                }
                if nbe == 0 {
                    continue;
                }
                let fc = new_face(&self.loc);
                b.add(&fc, &tmp)?;
                let clas = FClass2d::new(&fc, P_CONFUSION)?;
                let mut st_point = clas.perform(&unp, false)?;
                let unsure = |s: State| matches!(s, State::On | State::Unknown);
                if unsure(st_point) {
                    let (mut acw, _, mut acl) = pcurve(&edges[at.min(edges.len() - 1)], &pf);
                    while unsure(st_point) {
                        occt_parallel::tick();
                        let c = acw.as_ref().ok_or(Error::NullObject("ShapeFix_ComposeShell::MakeFacesOnPatch: edge without pcurve"))?;
                        st_point = clas.perform(&c.value(acl)?, false)?;
                        at += 1;
                        let Some(e) = edges.get(at) else { break };
                        if !is_manifold(e.orientation()) {
                            continue;
                        }
                        let (c2d, _, l) = pcurve(e, &pf);
                        acl = l;
                        if c2d.is_some() {
                            acw = c2d;
                        }
                    }
                }
                if st_point != clas.perform_infinite_point()? {
                    inside_other = true;
                    break;
                }
            }
            if !inside_other {
                roots.push(loops[i].clone());
            }
        }
        loops.retain(|l| !roots.iter().any(|r| l.is_same(r)));
        if roots.is_empty() && !loops.is_empty() {
            roots.append(&mut loops);
        }

        let mut i = 0;
        while i < roots.len() {
            occt_parallel::tick();
            let wire = roots[i].clone();
            let fc = new_face(&self.loc);
            b.add(&fc, &wire)?;
            let clas = FClass2d::new(&fc, P_CONFUSION)?;
            // A wire the wrong way round has its holes outside.
            let reverse = clas.perform_infinite_point()? == State::In;
            let mut holes: Vec<Shape> = Vec::new();
            let mut j = 0;
            while j < loops.len() {
                occt_parallel::tick();
                let unp = match loops[j].shape_type() {
                    ShapeEnum::Wire => {
                        let c = first_child(&loops[j]).map(|e| pcurve(&as_e(&e), &pf));
                        match c {
                            Some((Some(cw), cf, cl)) => cw.value(0.5 * (cf + cl))?,
                            _ => {
                                j += 1;
                                continue;
                            }
                        }
                    }
                    ShapeEnum::Vertex => surf_tool.value_of_uv(point_of(&as_v(&loops[j]))?, CONFUSION)?,
                    _ => {
                        j += 1;
                        continue;
                    }
                };
                if (clas.perform(&unp, false)? == State::Out) == reverse {
                    holes.push(loops.remove(j));
                } else {
                    j += 1;
                }
            }
            let face = new_face(&self.loc);
            b.add(&face, &wire)?;
            for h in &holes {
                if h.shape_type() == ShapeEnum::Vertex {
                    let nv = TransferParametersProj::copy_nm_vertex_face(&as_v(h), &face, &self.face)?;
                    ctx.replace(h, &nv);
                    b.add(&face, &nv)?;
                } else {
                    b.add(&face, h)?;
                }
            }
            faces.push(face.as_shape().clone());
            // What is still left becomes faces of their own.
            i += 1;
            if i == roots.len() && !loops.is_empty() {
                roots.extend(loops.drain(..).filter(|l| bounds_face(l)));
            }
        }
        Ok(())
    }

    /// DispatchWires: gives the edges their pcurves on the patches and makes the faces.
    fn dispatch_wires(&mut self, wires: &mut Vec<ShapeFixWireSegment>) -> Result<Vec<Shape>> {
        let b = Builder;
        let ctx = self.context();
        let sbe = ShapeBuildEdge;
        let sae = ShapeAnalysisEdge::new();
        let mut faces: Vec<Shape> = Vec::new();

        if self.closed_mode {
            // An edge on a seam needs two pcurves that lie a period apart.
            for w in wires.iter().filter(|w| !w.is_vertex()) {
                for jl in 1..=w.nb_edges() {
                    let e = w.edge(jl);
                    if e.orientation() != Orientation::Reversed || !bt::is_closed_on_face(&e, &self.face) {
                        continue;
                    }
                    let (Some(c21), f1, l1) = pcurve(&e, &self.face) else { continue };
                    let (Some(c22), f2, l2) = pcurve(&as_e(&e.reversed()), &self.face) else { continue };
                    let preci = P_CONFUSION * P_CONFUSION;
                    let (pf1, pl1) = (c21.value(f1)?, c21.value(l1)?);
                    let (pf2, pl2) = (c22.value(f2)?, c22.value(l2)?);
                    if Arc::ptr_eq(&c21, &c22) || pf1.square_distance(&pf2) < preci || pl1.square_distance(&pl2) < preci {
                        let mut shift = Vec2d::new(0., 0.);
                        if self.u_closed && (pf2.x() - pl2.x()).abs() < P_CONFUSION {
                            shift.set_x(self.u_period);
                        }
                        if self.v_closed && (pf2.y() - pl2.y()).abs() < P_CONFUSION {
                            shift.set_y(self.v_period);
                        }
                        let mut moved = (*c22).clone();
                        moved.translate(&shift)?;
                        replace_shared_pcurve(&e, &c22, &Arc::new(moved));
                    }
                }
            }
            let mut sfw = ShapeFixWire::new();
            match surface_of(&self.face) {
                Some(s) => sfw.set_face_analysis(&self.face, &analysis_of(&s, is_one_of(&self.face, &self.by_sectors))?)?,
                None => sfw.set_face(&self.face)?,
            }
            sfw.set_precision(self.root.precision());
            sfw.by_sectors = self.by_sectors.clone();
            let is_at_poles = match surface_of(&self.face) {
                Some(s) if sfw.goes_by_sectors() => has_poles(&s, self.root.precision())?,
                _ => false,
            };
            let mut i = 0;
            while i < wires.len() {
                occt_parallel::tick();
                if wires[i].is_vertex() {
                    i += 1;
                    continue;
                }
                let sbwd = wires[i].wire_data();
                if sbwd.nb_edges() <= 0 || (sbwd.nb_edges() == 1 && bt::degenerated(&sbwd.edge(1))) {
                    wires.remove(i);
                    continue;
                }
                let mut sbwd = sbwd.clone();
                if is_at_poles {
                    // Without these edges the wire is laid to the side of the poles on which the face is.
                    for jl in (1..=sbwd.nb_edges()).rev() {
                        if bt::degenerated(&sbwd.edge(jl)) {
                            sbwd.remove(jl);
                        }
                    }
                }
                sfw.load_wire_data(sbwd);
                sfw.fix_shifted()?;
                for jl in 1..=sfw.nb_edges() {
                    let e = sfw.wire_data().edge(jl);
                    if bt::degenerated(&e) {
                        sbe.remove_pcurve_face(&e, &self.face);
                    }
                }
                sfw.fix_degenerated()?;
                *wires[i].wire_data_mut() = sfw.wire_data().clone();
                i += 1;
            }
        }
        if wires.is_empty() {
            return Ok(faces);
        }

        let mut m_pnts: Vec<Pnt2d> = Vec::with_capacity(wires.len());
        for w in wires.iter() {
            m_pnts.push(self.middle_point(w)?);
        }
        let rs = HReShape::new();
        let mut sfe = ShapeFixEdge::new();
        let (u1, u2, v1, v2) = self.grid.bounds();
        for (w, pnt) in wires.iter_mut().zip(&mut m_pnts) {
            let (mut ush, mut vsh) = (0., 0.);
            if self.u_closed {
                ush = adjust_to_period(pnt.x(), u1, u2);
                pnt.set_x(pnt.x() + ush);
            }
            if self.v_closed {
                vsh = adjust_to_period(pnt.y(), v1, v2);
                pnt.set_y(pnt.y() + vsh);
            }
            let ind_u = self.grid.locate_u_parameter(pnt.x());
            let ind_v = self.grid.locate_v_parameter(pnt.y());
            let (mut need_t, u_fact, mut t) = self.grid.global_to_local_transformation(ind_u, ind_v)?;
            if ush != 0. || vsh != 0. {
                let mut sh = Trsf2d::default();
                sh.set_translation(&Vec2d::new(ush, vsh));
                t.multiply(&sh);
                need_t = true;
            }
            if w.is_vertex() {
                continue;
            }
            let face = b.make_face_loc(Some(self.grid.patch(ind_u, ind_v).clone()), &self.loc, CONFUSION);
            for j in 1..=w.nb_edges() {
                let edge = w.edge(j);
                let ismanifold = is_manifold(edge.orientation());
                let new_edge = if rs.is_recorded(&edge) {
                    as_e(&rs.value(&edge))
                } else {
                    let mut init_edge = edge.clone();
                    if !ismanifold {
                        init_edge.set_orientation(Orientation::Forward);
                    }
                    let mut e = sbe.copy(&init_edge, false);
                    if !ismanifold {
                        e.set_orientation(edge.orientation());
                    }
                    rs.replace(&edge, &e);
                    ctx.replace(&edge, &e);
                    e
                };
                let kept = if self.keeps_pcurves && !bt::is_closed_on_face(&new_edge, &self.face) { pcurve(&new_edge, &self.face) } else { (None, 0., 0.) };
                sbe.reassign_pcurve(&new_edge, &self.face, &face);
                if let (Some(c), f, l) = kept {
                    b.update_edge_pcurve_face(&new_edge, Some(c), &self.face, 0.)?;
                    b.range_face(&new_edge, &self.face, f, l)?;
                }
                if need_t {
                    if let (Some(c2d), f, l) = sae.pcurve_face(&new_edge, &face, false) {
                        let (mut newf, mut newl) = (f, l);
                        let c2dnew = sbe.transform_pcurve(&c2d, &t, u_fact, &mut newf, &mut newl)?;
                        let other = if bt::is_closed_on_face(&new_edge, &face) {
                            sae.pcurve_face(&as_e(&new_edge.reversed()), &face, false).0
                        } else {
                            None
                        };
                        match other {
                            Some(c2) if new_edge.orientation() == Orientation::Forward => {
                                b.update_edge_pcurves_face(&new_edge, Some(c2dnew), Some(c2), &face, 0.)?
                            }
                            Some(c2) => b.update_edge_pcurves_face(&new_edge, Some(c2), Some(c2dnew), &face, 0.)?,
                            None => b.update_edge_pcurve_face(&new_edge, Some(c2dnew), &face, 0.)?,
                        }
                        b.range_face(&new_edge, &face, newf, newl)?;
                        if (newf != f || newl != l) && !bt::degenerated(&new_edge) {
                            b.same_range(&new_edge, false)?;
                        }
                    }
                }
                if !bt::same_range(&new_edge) {
                    let etmp = if ismanifold { sbe.copy(&new_edge, false) } else { sbe.copy(&as_e(&new_edge.oriented(Orientation::Forward)), false) };
                    sfe.fix_add_curve3d(&etmp)?;
                    if let (Some(c3d), cf, cl) = sae.curve3d(&etmp, false) {
                        b.update_edge_curve(&new_edge, Some(c3d), &Location::default(), 0.)?;
                        sbe.set_range_3d(&new_edge, cf, cl);
                    }
                } else {
                    sfe.fix_add_curve3d(&new_edge)?;
                }
                w.wire_data_mut().set(&new_edge, j);
            }
        }

        // The faces, patch by patch in the order of the wires.
        let nb = wires.len();
        let mut used = vec![false; nb];
        loop {
            occt_parallel::tick();
            let mut loops: Vec<Shape> = Vec::new();
            let mut surf: Option<HSurface> = None;
            for i in 0..nb {
                if used[i] {
                    continue;
                }
                let s = self.grid.patch_at(m_pnts[i].x(), m_pnts[i].y());
                match &surf {
                    None => surf = Some(s.clone()),
                    Some(x) if !Arc::ptr_eq(x, s) => continue,
                    _ => {}
                }
                used[i] = true;
                if wires[i].is_vertex() {
                    let v = wires[i].get_vertex();
                    if v.orientation() == Orientation::Internal {
                        loops.push(v.as_shape().clone());
                    }
                } else {
                    loops.push(wires[i].wire_data().wire().as_shape().clone());
                }
            }
            let Some(surf) = surf else { break };
            self.make_faces_on_patch(&mut faces, &surf, loops)?;
        }
        Ok(faces)
    }
}
