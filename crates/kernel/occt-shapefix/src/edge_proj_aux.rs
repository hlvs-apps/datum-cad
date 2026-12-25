// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_EdgeProjAux: the range of an edge on its pcurve, from its ends in space. Init3d, which nothing calls, is not
//! ported.

use crate::Result;
use std::sync::Arc;

use occt_brepadaptor::curve_on_surface::CurveOnSurface;
use occt_brepadaptor::{Curve2dAdaptor, SurfaceAdaptor};
use occt_bspl::bsplclib;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, SurfaceType};
use occt_gp::{elclib, precision, Pnt, Pnt2d};
use occt_shapeanalysis::shape_analysis::{
    adjust_to_period, ShapeAnalysisCurve, ShapeAnalysisEdge, ShapeAnalysisSurface,
};
use occt_topo::brep::tool as bt;
use occt_topo::top_exp;
use occt_topo::{Edge, Face};
use occt_shapeanalysis::prelude::surface_of;

use occt_shapeanalysis::prelude::point_of;
use crate::edge::replace_shared_pcurve;

/// `ShapeFix_EdgeProjAux`.
#[derive(Clone, Default)]
pub struct ShapeFixEdgeProjAux {
    face: Face,
    edge: Edge,
    first_param: f64,
    last_param: f64,
    first_done: bool,
    last_done: bool,
}

impl ShapeFixEdgeProjAux {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn from_face_edge(face: &Face, edge: &Edge) -> Self {
        let mut s = Self::default();
        s.init(face, edge);
        s
    }

    /// `ShapeFix_EdgeProjAux::Init`.
    pub fn init(&mut self, face: &Face, edge: &Edge) {
        self.face = face.clone();
        self.edge = edge.clone();
        self.first_param = 0.0;
        self.last_param = 0.0;
        self.first_done = false;
        self.last_done = false;
    }

    /// `ShapeFix_EdgeProjAux::Compute`.
    pub fn compute(&mut self, preci: f64) -> Result<()> {
        self.first_done = false;
        self.last_done = false;
        self.first_param = 0.0;
        self.last_param = 0.0;
        self.init_2d(preci)?;
        if self.is_first_done() && self.is_last_done() {
            let mut u1 = self.first_param;
            let mut u2 = self.last_param;
            if u1 >= u2 {
                std::mem::swap(&mut u1, &mut u2);
            }
            self.first_param = u1;
            self.first_done = true;
            self.last_param = u2;
            self.last_done = true;
        }
        Ok(())
    }

    #[inline]
    pub fn is_first_done(&self) -> bool {
        self.first_done
    }

    #[inline]
    pub fn is_last_done(&self) -> bool {
        self.last_done
    }

    #[inline]
    pub fn first_param(&self) -> f64 {
        self.first_param
    }

    #[inline]
    pub fn last_param(&self) -> f64 {
        self.last_param
    }

    fn init_2d(&mut self, preci: f64) -> Result<()> {
        self.first_done = false;
        self.last_done = false;
        let Some(surface) = surface_of(&self.face) else {
            return Ok(());
        };
        let (Some(mut curve2d), mut cf, mut cl, _) = bt::curve_on_surface(&self.edge, &self.face)
        else {
            return Ok(());
        };
        self.first_param = 0.0;
        self.last_param = 0.0;

        let (v1, v2) = top_exp::vertices(&self.edge, false);
        let sae = ShapeAnalysisEdge::new();
        let (c3d, a, b) = sae.curve3d(&self.edge, false);
        let (pt1, pt2) = if let Some(c) = c3d {
            let (Ok(p1), Ok(p2)) = (c.value(a), c.value(b)) else {
                return Ok(());
            };
            (p1, p2)
        } else {
            (point_of(&v1)?, point_of(&v2)?)
        };

        if v1.as_shape().is_same(v2.as_shape()) {
            let mut stsu = ShapeAnalysisSurface::new(surface.clone())?;
            if let Some((apt1, apt2, firstpar, lastpar)) = stsu.degenerated_values(pt1, preci)? {
                if matches!(curve2d.as_ref(), Curve2d::Line(_)) {
                    if let (Ok(cp1), Ok(cp2)) = (curve2d.value(firstpar), curve2d.value(lastpar)) {
                        if apt1.is_equal(&cp1, preci) && apt2.is_equal(&cp2, preci) {
                            self.first_param = firstpar;
                            self.last_param = lastpar;
                            self.first_done = true;
                            self.last_done = true;
                            return Ok(());
                        }
                    }
                }
            }
        }

        let mut par_u = false;
        let mut par_v = false;
        let Ok(sa) = GeomAdaptorSurface::new(&surface) else {
            return Ok(());
        };
        let _ = (cf, cl);
        cf = curve2d.first_parameter();
        cl = curve2d.last_parameter();

        if precision::is_infinite(cf) || precision::is_infinite(cl) {
            if let Curve2d::Line(lin) = curve2d.as_ref() {
                let (mut uf, mut ul, mut vf, mut vl) = surface.bounds();
                // The curve under a hyperbola grows without bound: exp(23) is where the C++ stops.
                let hyperbola = sa.basis_curve().is_ok_and(|c| c.get_type() == CurveType::Hyperbola);
                match sa.get_type() {
                    SurfaceType::SurfaceOfExtrusion if hyperbola => {
                        uf = uf.max(-23.0);
                        ul = ul.min(23.0);
                    }
                    SurfaceType::SurfaceOfRevolution if hyperbola => {
                        vf = vf.max(-23.0);
                        vl = vl.min(23.0);
                    }
                    _ => {}
                }
                if !precision::is_infinite(uf)
                    && !precision::is_infinite(ul)
                    && !precision::is_infinite(vf)
                    && !precision::is_infinite(vl)
                {
                    let pnt = lin.location();
                    let dir = lin.direction();
                    let (cfi, cli) = if dir.y() == 0.0 {
                        par_u = true;
                        ((uf - pnt.x()) / dir.x(), (ul - pnt.x()) / dir.x())
                    } else if dir.x() == 0.0 {
                        par_v = true;
                        ((vf - pnt.y()) / dir.y(), (vl - pnt.y()) / dir.y())
                    } else {
                        let xfi = (uf - pnt.x()) / dir.x();
                        let xli = (ul - pnt.x()) / dir.x();
                        let yfi = (vf - pnt.y()) / dir.y();
                        let yli = (vl - pnt.y()) / dir.y();
                        if dir.x() * dir.y() > 0.0 {
                            (
                                if (xli - xfi).abs() < (xli - yfi).abs() {
                                    xfi
                                } else {
                                    yfi
                                },
                                if (xfi - xli).abs() < (xfi - yli).abs() {
                                    xli
                                } else {
                                    yli
                                },
                            )
                        } else {
                            (
                                if (xli - xfi).abs() < (xli - yli).abs() {
                                    xfi
                                } else {
                                    yli
                                },
                                if (yli - xli).abs() < (yli - yfi).abs() {
                                    xli
                                } else {
                                    yfi
                                },
                            )
                        }
                    };
                    if cfi < cli {
                        cf = cfi;
                        cl = cli;
                    } else {
                        cf = cli;
                        cl = cfi;
                    }
                } else if !precision::is_infinite(uf) && !precision::is_infinite(ul) {
                    let dir = lin.direction();
                    if dir.x() != 0.0 {
                        if dir.y() == 0.0 {
                            par_u = true;
                        }
                        let pnt = lin.location();
                        let cfi = (uf - pnt.x()) / dir.x();
                        let cli = (ul - pnt.x()) / dir.x();
                        if cfi < cli {
                            cf = cfi;
                            cl = cli;
                        } else {
                            cf = cli;
                            cl = cfi;
                        }
                    } else {
                        cf = -10000.0;
                        cl = 10000.0;
                    }
                } else {
                    cf = -10000.0;
                    cl = 10000.0;
                }
            } else {
                cf = -10000.0;
                cl = 10000.0;
                if let Curve2d::BSpline(bs) = curve2d.as_ref() {
                    let mut new_knots = bs.knots().to_vec();
                    bsplclib::reparametrize(cf, cl, &mut new_knots);
                    let rebuilt = if bs.is_rational() {
                        BSplineCurve2d::new_rational(
                            bs.poles().to_vec(),
                            bs.weights().to_vec(),
                            new_knots,
                            bs.multiplicities().to_vec(),
                            bs.degree(),
                            bs.is_periodic(),
                        )
                    } else {
                        BSplineCurve2d::new(
                            bs.poles().to_vec(),
                            new_knots,
                            bs.multiplicities().to_vec(),
                            bs.degree(),
                            bs.is_periodic(),
                        )
                    };
                    if let Ok(r) = rebuilt {
                        curve2d = Arc::new(Curve2d::BSpline(r));
                    }
                }
            }
        }

        let Ok(mut ca) = Geom2dAdaptorCurve::new(&curve2d) else {
            return Ok(());
        };
        let _ = ca.load_with_bounds(&curve2d, cf, cl);
        let Ok(cons) = CurveOnSurface::new(Curve2dAdaptor::Geom(ca), SurfaceAdaptor::Geom(sa))
        else {
            return Ok(());
        };
        let uinf = cons.first_parameter();
        let usup = cons.last_parameter();

        let sac = ShapeAnalysisCurve::new();
        let (dist1, mut w1, _) = project_cos(&sac, &cons, &pt1, preci)?;
        if precision::is_infinite(dist1) {
            return Ok(());
        }
        self.first_done = true;
        self.first_param = w1;

        let (dist2, mut w2, _) = project_cos(&sac, &cons, &pt2, preci)?;
        if precision::is_infinite(dist2) {
            return Ok(());
        }
        self.last_done = true;
        self.last_param = w2;

        if (w1 - w2).abs() < precision::p_confusion()
            && !surface.is_u_periodic()
            && !surface.is_v_periodic()
        {
            return Ok(());
        }

        if self.first_param == uinf && self.last_param == usup {
            return Ok(());
        }
        if self.first_param == usup && self.last_param == uinf {
            self.first_param = curve2d.reversed_parameter(usup);
            self.last_param = curve2d.reversed_parameter(uinf);
            self.reverse_pcurve(&mut curve2d);
            return Ok(());
        }

        if let (Ok(pu1), Ok(pu2)) = (cons.value(uinf), cons.value(usup)) {
            if pu1.distance(&pu2) < precision::confusion() {
                if (self.first_param - uinf).abs() < precision::p_confusion()
                    && (self.last_param - uinf).abs() < precision::p_confusion()
                {
                    self.last_param = usup;
                    w2 = usup;
                } else if (self.first_param - usup).abs() < precision::p_confusion()
                    && (self.last_param - usup).abs() < precision::p_confusion()
                {
                    self.first_param = uinf;
                    w1 = uinf;
                }
            }
        }

        if par_u || par_v {
            let (uf, ul, vf, vl) = surface.bounds();
            let period = if par_u { ul - uf } else { vl - vf };
            w1 += adjust_to_period(w1, 0.0, period);
            self.first_param = w1;
            w2 += adjust_to_period(w2, 0.0, period);
            self.last_param = w2;
            let (Some(c3d1), c3f, c3l) = sae.curve3d(&self.edge, false) else {
                self.update_param_2d(&mut curve2d);
                return Ok(());
            };
            let Ok(mid) = c3d1.value((c3f + c3l) / 2.0) else {
                self.update_param_2d(&mut curve2d);
                return Ok(());
            };
            let (_, mut wmid, _) = project_cos(&sac, &cons, &mid, preci)?;
            wmid += adjust_to_period(wmid, 0.0, period);
            if w1 >= w2 {
                if w2 > wmid {
                    self.first_param -= period;
                } else if w1 > wmid {
                    self.update_param_2d(&mut curve2d);
                } else {
                    self.last_param += period;
                }
            } else if w1 > wmid {
                self.last_param -= period;
                self.update_param_2d(&mut curve2d);
            } else if w2 < wmid {
                self.first_param += period;
                self.update_param_2d(&mut curve2d);
            }
        }
        self.update_param_2d(&mut curve2d);
        Ok(())
    }

    fn update_param_2d(&mut self, curve2d: &mut HCurve2d) {
        if self.first_param < self.last_param {
            return;
        }
        let cf = curve2d.first_parameter();
        let cl = curve2d.last_parameter();
        let preci2d = precision::p_confusion();

        if ShapeAnalysisCurve::is_periodic_2d(curve2d) {
            let (f, l) = elclib::adjust_periodic(cf, cl, preci2d, self.first_param, self.last_param);
            self.first_param = f;
            self.last_param = l;
        } else if curve2d.is_closed() {
            if (self.first_param - cl).abs() <= preci2d {
                self.first_param = cf;
            } else if (self.last_param - cf).abs() <= preci2d {
                self.last_param = cl;
            }
        } else if let Curve2d::BSpline(bs) = curve2d.as_ref() {
            let sp: Pnt2d = bs.start_point();
            let ep: Pnt2d = bs.end_point();
            if sp.distance(&ep) <= preci2d {
                if (self.first_param - cl).abs() <= preci2d {
                    self.first_param = cf;
                } else if (self.last_param - cf).abs() <= preci2d {
                    self.last_param = cl;
                }
            }
        } else {
            let tmp1 = self.first_param;
            let tmp2 = self.last_param;
            self.first_param = curve2d.reversed_parameter(tmp1);
            self.last_param = curve2d.reversed_parameter(tmp2);
            self.reverse_pcurve(curve2d);
        }
    }

    /// The pcurve turned round, in the edge too.
    fn reverse_pcurve(&self, curve2d: &mut HCurve2d) {
        let rev: HCurve2d = Arc::new(curve2d.reversed());
        replace_shared_pcurve(&self.edge, curve2d, &rev);
        *curve2d = rev;
    }
}

fn project_cos(
    sac: &ShapeAnalysisCurve,
    cons: &CurveOnSurface,
    pt: &Pnt,
    preci: f64,
) -> Result<(f64, f64, Pnt)> {
    let tool = occt_shapeanalysis::shape_analysis::curve::AdaptorCurveTool::new(
        occt_brepadaptor::CurveAdaptor::OnSurface(Box::new(cons.clone())),
    );
    let (dist, pnt, param) = sac.project_adaptor(&tool, pt, preci, false)?;
    Ok((dist, param, pnt))
}
