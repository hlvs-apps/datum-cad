// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepLib::SameParameter (TKTopAlgo/BRepLib/BRepLib.cxx): the edge form (EvalTol, ComputeTol, GetCurve3d,
//! UpdateVTol, SameParameter(E, Tol, NewTol, IsUseOldEdge)) and the shape form, on the input shape or on copies that
//! a ReShape keeps (InternalSameParameter, GetEdgeTol, UpdTolMap, UpdShTol, then UpdateTolerances).

use crate::error::{Error, Result};
use crate::reshape::ReShape;
use occt_gp::cmax;
use occt_projapprox::curvlin::CurvilinearParameter;
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_approx2::approx_same_parameter::SameParameter as ApproxSameParameter;
use occt_approx2::geomlib;
use occt_brepbuilder::brep_lib::{set_tolerance, tolerance_updates};
use occt_brepadaptor::{BRepAdaptorSurface, Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_bspl::bsplclib;
use occt_convert::concat::c0_bspline_to_c1;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{
    Curve, CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Shape as Cont,
    Surface, SurfaceType,
};
use occt_gp::{elslib, precision as prec, Pnt2d};
use occt_math::poly::epsilon;
use occt_topo::brep::tool as bt;
use occt_topo::brep::CurveRepresentation;
use occt_topo::topods::Iterator as TIter;
use occt_topo::{top_exp, Builder, Edge, Explorer, Face, Location, MapOfShape, Shape, ShapeEnum, Vertex};
use std::sync::Arc;

pub(crate) fn transformed_surface(s: &HSurface, l: &Location) -> Result<HSurface> {
    let mut c: Surface = (**s).clone();
    c.transform(l.transformation())?;
    Ok(Arc::new(c))
}

pub(crate) fn transformed_curve(c: &HCurve, l: &Location) -> Result<HCurve> {
    Ok(Arc::new(c.transformed(l.transformation())?))
}

/// The samples of ComputeTol in SameParameter.
const NCONTROL: i32 = 22;

/// EvalTol: the largest distance from 5 points of the pcurve on the surface to the 3D curve (Extrema_LocateExtPC
/// from the same parameter); true when more than 2 projections succeeded.
fn eval_tol(pc: &HCurve2d, s: &HSurface, gac: &GeomAdaptorCurve, tol: f64) -> Result<(bool, f64)> {
    let mut ok = 0;
    let f = gac.first_parameter();
    let l = gac.last_parameter();
    let ca = CurveAdaptor::Geom(gac.clone());
    let mut projector = occt_approx2::extrema_pc::LocateExtPC::new(&ca, f, l, tol)?;
    let mut tolbail = tol;
    for i in 1..=5 {
        let mut t = i as f64 / 6.;
        t = (1. - t) * f + t * l;
        let uv = pc.value(t)?;
        let p = s.value(uv.x(), uv.y())?;
        projector.perform(&p, t)?;
        if projector.is_done() {
            let dist2 = projector.square_distance()?;
            if dist2 > tolbail * tolbail {
                tolbail = dist2.sqrt();
            }
            ok += 1;
        }
    }
    Ok((ok > 2, tolbail))
}

/// What becomes of a C0 B-spline pcurve in SameParameter.
enum Smoothed {
    /// Another curve, or none when the pcurve stays as it is.
    Good(Option<NewPCurve>),
    /// The pcurve cannot be brought to the parameter of the 3D curve.
    Bad,
}

struct NewPCurve {
    pcurve: HCurve2d,
    adaptor: Geom2dAdaptorCurve,
    error: f64,
    /// It is nearer to the 3D curve than the pcurve was.
    is_better: bool,
}

/// Moves the origin of a periodic curve to the knot where the point `origin` lies.
fn turn_to(c: &mut BSplineCurve2d, origin: &Pnt2d) -> Result<()> {
    if !c.is_periodic() {
        return Ok(());
    }
    let elsewhere =
        |p: Pnt2d| (origin.x() - p.x()).abs() > prec::p_confusion() || (origin.y() - p.y()).abs() > prec::p_confusion();
    if elsewhere(c.value(c.first_parameter())?) {
        for (i, k) in c.knots().to_vec().into_iter().enumerate() {
            if !elsewhere(c.value(k)?) {
                return Ok(c.set_origin(i as i32 + 1)?);
            }
        }
    }
    Ok(())
}

/// Whether the spans of a B-spline are too unlike for Approx_SameParameter, and yet long enough for
/// Approx_CurvilinearParameter.
fn has_uneven_knots(c: &BSplineCurve2d, tolerance: f64) -> bool {
    let spans: Vec<f64> = c.knots().windows(2).map(|k| k[1] - k[0]).collect();
    let uneven = spans.windows(2).any(|d| (if d[1] > d[0] { d[1] / d[0] } else { d[0] / d[1] }) > 10.);
    let dtmin = spans.iter().skip(1).fold(spans[0], |a, &b| if b < a { b } else { a });
    uneven && !(dtmin < c.resolution(cmax(1.0e-3, tolerance)))
}

/// The part of SameParameter for C0 B-spline pcurves: makes them C1, if that is possible, and gives uneven ones a
/// parameter by their length.
#[allow(clippy::too_many_arguments)]
fn smooth_pcurve(
    gac: &GeomAdaptorCurve,
    gac2d: &Geom2dAdaptorCurve,
    gas: &GeomAdaptorSurface,
    s: &HSurface,
    cur_pc: &HCurve2d,
    (f3d, l3d): (f64, f64),
    tolerance: f64,
    tol_same_range: f64,
    error: f64,
) -> Result<Smoothed> {
    let load = |c: &HCurve2d| Geom2dAdaptorCurve::with_bounds(c, f3d, l3d);
    let min_res = |t: f64| -> Result<f64> {
        let (u, v) = (gas.u_resolution(t), gas.v_resolution(t));
        Ok(if v < u { v } else { u })
    };
    let tol_conf2d = cmax(min_res(tolerance)?, prec::p_confusion());
    let before = gac2d.bspline().ok_or(Error::NullObject("Geom2dAdaptor_Curve::BSpline"))?;
    let bs2dsov = match &**cur_pc {
        Curve2d::Trimmed(t) => t.basis_curve().clone(),
        _ => cur_pc.clone(),
    };
    let (f_c0, l_c0) = (before.first_parameter(), before.last_parameter());
    let origin = before.value(f_c0)?;
    let mut bs2d = c0_bspline_to_c1(before, tol_conf2d)?;
    turn_to(&mut bs2d, &origin)?;
    if bs2d.continuity() == Cont::C0 {
        let (is_near, tolbail) = eval_tol(cur_pc, s, gac, tolerance)?;
        if !is_near {
            return Ok(Smoothed::Bad);
        }
        let d2 = before.poles().windows(2).map(|p| p[0].square_distance(&p[1])).fold(prec::infinite(), f64::min);
        let d = d2.sqrt() * 0.1;
        let bail = min_res(tolbail)?;
        let tol2dbail = cmax(if d < bail { d } else { bail }, tol_conf2d);
        bs2d = c0_bspline_to_c1(before, tol2dbail)?;
        turn_to(&mut bs2d, &origin)?;
    }
    let smooth = bs2d.continuity() != Cont::C0;
    let mut new = None;
    if smooth {
        let mut knots = bs2d.knots().to_vec();
        bsplclib::reparametrize(f_c0, l_c0, &mut knots);
        bs2d.set_knots(&knots)?;
        let pcurve: HCurve2d = Arc::new(Curve2d::BSpline(bs2d.clone()));
        let adaptor = load(&pcurve)?;
        let error1 = compute_tol(gac, &adaptor, gas, NCONTROL)?;
        if error1 > error {
            bs2d = before.clone();
            new = Some(NewPCurve { adaptor: load(&bs2dsov)?, pcurve: bs2dsov, error, is_better: false });
        } else {
            new = Some(NewPCurve { pcurve, adaptor, error: error1, is_better: true });
        }
    } else {
        bs2d = before.clone();
    }

    let error = new.as_ref().map_or(error, |n| n.error);
    let cont = bs2d.continuity();
    if cont != Cont::C0 && error > cmax(1.0e-3, tolerance) && has_uneven_knots(&bs2d, tolerance) {
        let cont = if matches!(cont, Cont::C3 | Cont::CN) { Cont::C2 } else { cont };
        let max_deg = if bs2d.degree() == 1 { 14 } else { bs2d.degree() };
        let current = new.as_ref().map_or(gac2d, |n| &n.adaptor).clone();
        let app = CurvilinearParameter::from_curve_on_surface(
            &Curve2dAdaptor::Geom(current),
            &SurfaceAdaptor::Geom(gas.clone()),
            cmax(1.0e-3, tolerance),
            cont,
            max_deg,
            10,
        )?;
        if app.is_done() || app.has_result() {
            let mut c = app.curve2d1().ok_or(Error::NullObject("Approx_CurvilinearParameter::Curve2d1"))?.clone();
            if (c.first_parameter() - f_c0).abs() > tol_same_range || (c.last_parameter() - l_c0).abs() > tol_same_range {
                // OCCT loads the curve once with its own range, which can fail.
                load(&Arc::new(Curve2d::BSpline(c.clone())))?;
                let mut knots = c.knots().to_vec();
                bsplclib::reparametrize(f_c0, l_c0, &mut knots);
                c.set_knots(&knots)?;
            }
            let pcurve: HCurve2d = Arc::new(Curve2d::BSpline(c));
            let adaptor = load(&pcurve)?;
            let is_better = new.is_none_or(|n| n.is_better);
            new = Some(NewPCurve { pcurve, adaptor, error, is_better });
        }
    }
    Ok(Smoothed::Good(new))
}

/// ComputeTol: 1.5 times the largest distance between the 3D curve and the curve on surface at nbp + 1 samples
/// (points far outside a non-periodic surface's box count by their parametric distance).
fn compute_tol(c3d: &GeomAdaptorCurve, c2d: &Geom2dAdaptorCurve, surf: &GeomAdaptorSurface, nbp: i32) -> Result<f64> {
    let mut dist = vec![-1.0f64; (nbp + 10) as usize];
    let uf = surf.first_u_parameter();
    let ul = surf.last_u_parameter();
    let vf = surf.first_v_parameter();
    let vl = surf.last_v_parameter();
    let du = 0.01 * (ul - uf);
    let dv = 0.01 * (vl - vf);
    let is_up = surf.is_u_periodic();
    let is_vp = surf.is_v_periodic();
    let dsdu = 1. / surf.u_resolution(1.);
    let dsdv = 1. / surf.v_resolution(1.);
    let mut d2 = 0.;
    let first = c3d.first_parameter();
    let last = c3d.last_parameter();
    let mut dapp = -1.;
    for i in 0..=nbp {
        let t = i as f64 / nbp as f64;
        let u = first * (1. - t) + last * t;
        let pc3d = c3d.value(u)?;
        let puv = c2d.value(u)?;
        if !is_up {
            if puv.x() < uf - du {
                dapp = cmax(dapp, dsdu * (uf - puv.x()));
                continue;
            } else if puv.x() > ul + du {
                dapp = cmax(dapp, dsdu * (puv.x() - ul));
                continue;
            }
        }
        if !is_vp {
            if puv.y() < vf - dv {
                dapp = cmax(dapp, dsdv * (vf - puv.y()));
                continue;
            } else if puv.y() > vl + dv {
                dapp = cmax(dapp, dsdv * (puv.y() - vl));
                continue;
            }
        }
        let pcons = surf.value(puv.x(), puv.y())?;
        if prec::is_infinite(pcons.x()) || prec::is_infinite(pcons.y()) || prec::is_infinite(pcons.z()) {
            d2 = prec::infinite();
            break;
        }
        let temp = pc3d.square_distance(&pcons);
        dist[i as usize] = temp;
        d2 = cmax(d2, temp);
    }
    if prec::is_infinite(d2) {
        return Ok(d2);
    }
    d2 = d2.sqrt();
    if dapp > d2 {
        return Ok(dapp);
    }
    let mut ana = false;
    let mut dd2 = 0.;
    let (mut n1, mut n2, mut n3) = (0, 0, 0);
    for &d in &dist {
        if d > 0. {
            if d < 1.0 {
                n1 += 1;
            } else {
                n2 += 1;
            }
        }
    }
    if n1 > n2 && n2 != 0 {
        n3 = 100 * n2 / (n1 + n2);
    }
    if n3 < 10 && n3 != 0 {
        ana = true;
        for &d in &dist {
            if d > 0. && d < 1.0 {
                dd2 = cmax(dd2, d);
            }
        }
    }
    d2 = if !ana { 1.5 * d2 } else { 1.5 * dd2.sqrt() };
    d2 = cmax(d2, 1.0e-7);
    Ok(d2)
}

/// GetCurve3d: the first BRep_GCurve that is a 3D curve representation (its curve may be null).
fn get_curve3d(e: &Edge) -> (Option<HCurve>, f64, f64, Location, bool) {
    let ts = e.tshape().expect("null edge");
    let te = ts.edge_data().expect("BRep_TEdge");
    for cr in &te.curves {
        if let CurveRepresentation::Curve3D { g, curve } = cr {
            return (curve.clone(), g.first, g.last, g.location.clone(), true);
        }
    }
    (None, 0., 0., Location::default(), false)
}

/// UpdateVTol: raises the tolerances of the (non-null) vertices.
fn update_vtol(v1: &Vertex, v2: &Vertex, tol: f64) -> Result<()> {
    let b = Builder;
    if !v1.is_null() {
        b.update_vertex_tol(v1, tol)?;
    }
    if !v2.is_null() {
        b.update_vertex_tol(v2, tol)?;
    }
    Ok(())
}

/// BRepLib::SameParameter(E, Tolerance): the edge made same parameter in place, its vertices' tolerances raised
/// to the edge's new tolerance.
pub fn same_parameter_edge(e: &Edge, tolerance: f64) -> Result<()> {
    let (_, new_tol) = same_parameter_edge_ext(e, tolerance, true)?;
    if new_tol > 0. {
        let (v1, v2) = top_exp::vertices(e, false);
        update_vtol(&v1, &v2, new_tol)?;
    }
    Ok(())
}

fn set_pcurve(cr: &mut CurveRepresentation, i: usize, c: HCurve2d) {
    match (cr, i) {
        (CurveRepresentation::CurveOnSurface { pcurve, .. }, 0)
        | (CurveRepresentation::CurveOnClosedSurface { pcurve, .. }, 0)
        | (CurveRepresentation::CurveOnClosedSurface { pcurve2: pcurve, .. }, 1) => *pcurve = c,
        _ => {}
    }
}

/// BRepLib::SameParameter(E, Tolerance, NewTol, IsUseOldEdge): the edge (`e` itself, or an empty copy with its
/// vertices when `use_old_edge` is false) with every pcurve reparametrised on the 3D curve (Approx_SameParameter)
/// and its tolerance set to the deviation reached; None when the edge is already SameParameter or has no 3D curve.
/// The second value is NewTol (-1 when the tolerance was not set).
pub fn same_parameter_edge_ext(e: &Edge, tolerance: f64, use_old_edge: bool) -> Result<(Option<Edge>, f64)> {
    let mut new_tol = -1.;
    if bt::same_parameter(e) {
        return Ok((None, new_tol));
    }
    let (c3d0, mut f3d, mut l3d, l3dloc, _) = get_curve3d(e);
    let Some(mut c3d) = c3d0 else { return Ok((None, new_tol)) };
    let b = Builder;
    let ne: Edge = if use_old_edge {
        e.clone()
    } else {
        let ne = Edge::from_shape_unchecked(e.as_shape().empty_copied());
        for c in TIter::of(e.as_shape()) {
            b.add(ne.as_shape(), &c)?;
        }
        ne
    };
    let nts = ne.tshape().expect("edge").clone();

    let mut trimmed_periodical = false;
    if let Curve::Trimmed(t) = c3d.as_ref() {
        trimmed_periodical = t.basis_curve().is_periodic();
    }
    if !c3d.is_periodic() {
        let udeb = c3d.first_parameter();
        let ufin = c3d.last_parameter();
        if !trimmed_periodical {
            if udeb > f3d {
                f3d = udeb;
            }
            if l3d > ufin {
                l3d = ufin;
            }
        }
    }
    if !l3dloc.is_identity() {
        c3d = transformed_curve(&c3d, &l3dloc)?;
    }
    let gac = GeomAdaptorCurve::with_bounds(&c3d, f3d, l3d)?;
    let prec_c3d = occt_check::validate_edge::prec_curve(&CurveAdaptor::Geom(gac.clone()))?;

    let mut is_same_p = true;
    let mut maxdist: f64 = 0.;
    let an_edge_tol = bt::tolerance_edge(&ne);
    let same_range = bt::same_range(&ne);
    let mut ya_pcu = false;
    const BIG_ERROR: f64 = 1.0e10;

    let ncurves = nts.edge_data().expect("BRep_TEdge").curves.len();
    for ci in 0..ncurves {
        // The representation as it is now (an earlier pass may not have touched it, but read it fresh).
        let cr = nts.edge_data().expect("BRep_TEdge").curves[ci].clone();
        let mut is_ana = false;
        let mut is_bsp = false;
        if !(cr.is_gcurve() && cr.is_curve_on_surface()) {
            continue;
        }
        ya_pcu = true;
        let mut pc: [Option<HCurve2d>; 2] = [cr.pcurve().cloned(), None];
        let pcloc = cr.location().clone();
        let mut s = cr.surface().cloned().ok_or(Error::NullObject("BRep_CurveOnSurface surface"))?;
        if !pcloc.is_identity() {
            s = transformed_surface(&s, &pcloc)?;
        }
        let gas = GeomAdaptorSurface::new(&s)?;
        if cr.is_curve_on_closed_surface() {
            pc[1] = cr.pcurve2().cloned();
        }
        let (gfirst, glast) = cr.range();
        let tol_same_range = cmax(gac.resolution(tolerance), prec::p_confusion());
        for i in 0..2 {
            let Some(pci) = pc[i].clone() else { break };
            let mut cur_pc = pci.clone();
            let mut updatepc = false;
            if !same_range {
                if let Some(n) = geomlib::same_range(tol_same_range, &pci, gfirst, glast, f3d, l3d)? {
                    cur_pc = n;
                }
                updatepc = !Arc::ptr_eq(&cur_pc, &pci);
            }
            let mut goodpc = true;
            let mut gac2d = Geom2dAdaptorCurve::with_bounds(&cur_pc, f3d, l3d)?;
            let mut error = compute_tol(&gac, &gac2d, &gas, NCONTROL)?;
            if error > BIG_ERROR {
                maxdist = error;
                break;
            }
            if gac2d.get_type() == CurveType::BSplineCurve && gac2d.continuity()? == Cont::C0 {
                is_bsp = true;
                match smooth_pcurve(&gac, &gac2d, &gas, &s, &cur_pc, (f3d, l3d), tolerance, tol_same_range, error)? {
                    Smoothed::Good(Some(new)) => {
                        cur_pc = new.pcurve;
                        gac2d = new.adaptor;
                        error = new.error;
                        updatepc |= new.is_better;
                        is_ana |= !new.is_better;
                    }
                    Smoothed::Good(None) => {}
                    Smoothed::Bad => goodpc = false,
                }
            }
            if goodpc {
                let a_tol = if is_ana && is_bsp { 1.0e-7 } else { tolerance };
                let samep = ApproxSameParameter::with_adaptors(
                    CurveAdaptor::Geom(gac.clone()),
                    Curve2dAdaptor::Geom(gac2d.clone()),
                    SurfaceAdaptor::Geom(gas.clone()),
                    a_tol,
                )?;
                if samep.is_same_parameter() {
                    maxdist = cmax(maxdist, samep.tol_reached());
                    if updatepc {
                        set_pcurve(&mut nts.edge_data_mut().expect("BRep_TEdge").curves[ci], i, cur_pc.clone());
                    }
                } else if samep.is_done() {
                    let tolreached = samep.tol_reached();
                    if tolreached <= error {
                        cur_pc = samep.curve2d().cloned().ok_or(Error::NullObject("Approx_SameParameter::Curve2d"))?;
                        updatepc = true;
                        maxdist = cmax(maxdist, tolreached);
                    } else {
                        maxdist = cmax(maxdist, error);
                    }
                    if updatepc {
                        set_pcurve(&mut nts.edge_data_mut().expect("BRep_TEdge").curves[ci], i, cur_pc.clone());
                    }
                } else {
                    // Approx_SameParameter failed: maybe the 3D and 2D curves do not have the same range.
                    if let Some(n) = geomlib::same_range(tol_same_range, &pci, gfirst, glast, f3d, l3d)? {
                        cur_pc = n;
                    }
                    set_pcurve(&mut nts.edge_data_mut().expect("BRep_TEdge").curves[ci], i, cur_pc.clone());
                    is_same_p = false;
                }
            } else {
                is_same_p = false;
            }
            if !is_same_p {
                let prec_surf = occt_check::validate_edge::prec_surface(&SurfaceAdaptor::Geom(gas.clone()))?;
                let cur_tol = an_edge_tol + cmax(prec_c3d, prec_surf);
                if cur_tol >= error {
                    maxdist = cmax(maxdist, an_edge_tol);
                    is_same_p = true;
                }
            }
        }
    }
    b.range(&ne, f3d, l3d, false)?;
    b.same_range(&ne, true)?;
    if is_same_p {
        if ya_pcu {
            maxdist = cmax(maxdist, prec::confusion());
            new_tol = maxdist;
            nts.set_modified(true);
            nts.edge_data_mut().expect("BRep_TEdge").tolerance = maxdist;
        }
        b.same_parameter(&ne, true)?;
    }
    Ok((Some(ne), new_tol))
}

/// GetEdgeTol: for an edge on a plane without a pcurve there, 1.05 times the largest distance between its 3D
/// curve and the curve's projection on the plane (24 samples); None when the edge has a pcurve on the plane.
fn get_edge_tol(e: &Edge, f: &Face) -> Result<Option<f64>> {
    let (s, l) = bt::surface(f);
    let s = s.ok_or(Error::NullObject("BRep_Tool::Surface"))?;
    let le = l.predivided(e.location());
    {
        let ts = e.tshape().expect("edge");
        let te = ts.edge_data().expect("BRep_TEdge");
        for cr in &te.curves {
            if cr.is_curve_on_surface_sl(Some(&s), &le) {
                return Ok(None);
            }
        }
    }
    let mut gp: HSurface = match s.as_ref() {
        Surface::RectangularTrimmed(rt) => rt.basis_surface().clone(),
        _ => s.clone(),
    };
    // OCCT down-casts to Geom_Plane; only planar faces get here.
    let (c, lc, first, last) = bt::curve(e);
    let c = c.ok_or(Error::NullObject("BRep_Tool::Curve"))?;
    let hc = GeomAdaptorCurve::new(&c)?;
    let lc = l.predivided(&lc);
    if !lc.is_identity() {
        gp = transformed_surface(&gp, &lc)?;
    }
    let gas = GeomAdaptorSurface::new(&gp)?;
    let (plane, curve) = (SurfaceAdaptor::Geom(gas.clone()), CurveAdaptor::Geom(hc.clone()));
    let proj = ProjectedCurve::with_default_tolerance(&plane, &curve)?;
    let pc = proj.make_curve()?;
    let pln = gas.plane()?;
    let mut d2: f64 = 0.;
    let nn = 23;
    let unsurnn = 1. / nn as f64;
    for i in 0..=nn {
        let t = unsurnn * i as f64;
        let u = first * (1. - t) + last * t;
        let pc3d = hc.value(u)?;
        let p2d = pc.value(u)?;
        let pcons = elslib::plane_value(p2d.x(), p2d.y(), pln.position());
        let mut eps = cmax(pc3d.xyz().square_modulus(), pcons.xyz().square_modulus());
        eps = epsilon(eps);
        let mut temp = pc3d.square_distance(&pcons);
        if temp <= eps {
            temp = 0.;
        }
        if temp > d2 {
            d2 = temp;
        }
    }
    d2 = 1.05 * d2.sqrt();
    Ok(Some(d2))
}

/// The ShToTol map of InternalSameParameter: shapes with the tolerance to raise them to, in bind order (the
/// values do not depend on the order: vertices and edges only ever go up).
#[derive(Default)]
pub(crate) struct ShToTol {
    pub keys: Vec<Shape>,
    map: std::collections::HashMap<(usize, u64), (usize, f64)>,
}

impl ShToTol {
    fn key(s: &Shape) -> (usize, u64) {
        (s.tshape_addr(), s.location().hash_code())
    }
    pub fn seek(&self, s: &Shape) -> Option<f64> {
        self.map.get(&Self::key(s)).map(|e| e.1)
    }
    /// UpdTolMap: binds (or raises) the tolerance of a vertex or edge when it is above the shape's own.
    pub fn upd_tol_map(&mut self, s: &Shape, new_tol: f64) {
        let sh_tol = match s.shape_type() {
            ShapeEnum::Vertex => bt::tolerance_vertex(&Vertex::from_shape_unchecked(s.clone())),
            ShapeEnum::Edge => bt::tolerance_edge(&Edge::from_shape_unchecked(s.clone())),
            _ => return,
        };
        if new_tol > sh_tol {
            match self.map.get_mut(&Self::key(s)) {
                None => {
                    self.map.insert(Self::key(s), (self.keys.len(), new_tol));
                    self.keys.push(s.clone());
                }
                Some(e) => e.1 = cmax(e.1, new_tol),
            }
        }
    }
}

/// UpdShTol: the new tolerances go to the shapes themselves or, with a reshaper, to copies of those that are not new.
fn upd_sh_tol<'a>(updates: impl Iterator<Item = (&'a Shape, f64)>, mut reshaper: Option<&mut ReShape>, force_vertex: bool) -> Result<()> {
    for (k, t) in updates {
        let Some(r) = reshaper.as_deref_mut() else {
            set_tolerance(k, t, force_vertex)?;
            continue;
        };
        let new = r.value(k);
        if r.is_new_shape(k) || !new.is_same(k) {
            set_tolerance(&new, t, force_vertex)?;
            continue;
        }
        let copy = copy_with_children(k)?;
        copy.set_free(k.free());
        copy.set_checked(k.checked());
        copy.set_orientable(k.orientable());
        copy.set_closed(k.closed());
        copy.set_infinite(k.infinite());
        copy.set_convex(k.convex());
        set_tolerance(&copy, t, force_vertex)?;
        r.replace(k, &copy);
    }
    Ok(())
}

fn copy_with_children(s: &Shape) -> Result<Shape> {
    let copy = s.empty_copied();
    let mut it = TIter::of(s);
    while it.more() {
        occt_parallel::tick();
        Builder.add(&copy, it.value())?;
        it.next();
    }
    Ok(copy)
}

/// BRepLib::SameParameter(S, Tolerance, forced): every edge of the shape made same parameter in place
/// (with `forced`, also those already flagged SameParameter or SameRange), vertex tolerances raised, edges on
/// planes without pcurves checked against the plane, then BRepLib::UpdateTolerances(S).
pub fn same_parameter_shape(s: &Shape, tolerance: f64, forced: bool) -> Result<()> {
    internal_same_parameter(s, None, tolerance, forced)
}

/// BRepLib::SameParameter(S, theReshaper, Tolerance, forced): the shape stays as it is, `reshaper` replaces what changes.
pub fn same_parameter_shape_reshaped(s: &Shape, reshaper: &mut ReShape, tolerance: f64, forced: bool) -> Result<()> {
    internal_same_parameter(s, Some(reshaper), tolerance, forced)
}

fn internal_same_parameter(s: &Shape, mut reshaper: Option<&mut ReShape>, tolerance: f64, forced: bool) -> Result<()> {
    let b = Builder;
    let mut sh = ShToTol::default();
    let mut done = MapOfShape::new();
    let mut ex = Explorer::find(s, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        let ce = Edge::from_shape_unchecked(ex.current().clone());
        ex.next();
        if !done.add(ce.as_shape()) {
            continue;
        }
        let (mut ne, mut use_old) = (ce.clone(), true);
        if let Some(r) = reshaper.as_deref_mut() {
            ne = Edge::from_shape_unchecked(r.value(&ce));
            use_old = r.is_new_shape(&ce) || !ne.is_same(&ce);
        }
        if forced && (bt::same_range(&ce) || bt::same_parameter(&ce)) {
            if let (false, Some(r)) = (use_old, reshaper.as_deref_mut()) {
                ne = Edge::from_shape_unchecked(copy_with_children(&ce)?);
                r.replace(&ce, &ne);
                use_old = true;
            }
            b.same_range(&ne, false)?;
            b.same_parameter(&ne, false)?;
        }
        let (made, new_tol) = same_parameter_edge_ext(&ne, tolerance, use_old)?;
        if let (false, Some(made), Some(r)) = (use_old, made, reshaper.as_deref_mut()) {
            r.replace(&ne, &made);
        }
        if new_tol > 0. {
            let (v1, v2) = top_exp::vertices(&ce, false);
            if !v1.is_null() {
                sh.upd_tol_map(v1.as_shape(), new_tol);
            }
            if !v2.is_null() {
                sh.upd_tol_map(v2.as_shape(), new_tol);
            }
        }
    }
    done.clear();
    let mut ex = Explorer::find(s, ShapeEnum::Face);
    while ex.more() {
        occt_parallel::tick();
        let curface = Face::from_shape_unchecked(ex.current().clone());
        ex.next();
        if !done.add(curface.as_shape()) {
            continue;
        }
        let bs = BRepAdaptorSurface::new(&curface, true)?;
        if bs.to_surface().get_type()? != SurfaceType::Plane {
            continue;
        }
        let mut ex2 = Explorer::find(curface.as_shape(), ShapeEnum::Edge);
        while ex2.more() {
            occt_parallel::tick();
            let e = Edge::from_shape_unchecked(ex2.current().clone());
            ex2.next();
            if bt::degenerated(&e) {
                continue;
            }
            let new = reshaper.as_deref().map_or_else(|| e.clone(), |r| Edge::from_shape_unchecked(r.value(&e)));
            if let Some(t) = get_edge_tol(&new, &curface)? {
                if t >= 0. {
                    sh.upd_tol_map(e.as_shape(), t);
                }
            }
        }
    }
    upd_sh_tol(sh.keys.iter().map(|k| (k, sh.seek(k).expect("bound"))), reshaper.as_deref_mut(), false)?;
    let updates = tolerance_updates(s, false)?;
    upd_sh_tol(updates.iter().map(|(k, t)| (k, *t)), reshaper, true)
}
