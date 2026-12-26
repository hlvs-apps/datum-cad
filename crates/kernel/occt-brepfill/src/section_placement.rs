// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepFill_SectionPlacement`: where on a path a section belongs, and the motion into the frame there.

use std::sync::Arc;

use occt_brepadaptor::{CompCurve, CurveAdaptor};
use occt_convert::conic::ParameterisationType;
use occt_convert::geom_convert::CompCurveToBSplineCurve;
use occt_geom::{Curve, HCurve, TrimmedCurve};
use occt_geomfill::section_placement::{Section, SectionPlacement as GeomSectionPlacement};
use occt_gp::precision::{confusion, p_confusion};
use occt_gp::Trsf;
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::topods::{self, Edge, Shape, Vertex};

use crate::helpers::{point, vertex_tolerance};
use crate::location_law::LocationLaw;
use crate::{Error, Result};

fn path_curve(law: &LocationLaw, ind: usize) -> Result<&CurveAdaptor> {
    law.law(ind)?.get_curve().ok_or(Error::NullObject("BRepFill_SectionPlacement"))
}

/// The parameter of a vertex on the curve of the law's edge.
fn search_param(law: &LocationLaw, ind: usize, the_v: &Vertex) -> Result<f64> {
    let e = law.edge(ind)?;
    let t = tool::parameter(the_v, e)?;
    if e.orientation() != Orientation::Reversed {
        return Ok(t);
    }
    let (_, f, l) = tool::curve_transformed(e)?;
    let c = path_curve(law, ind)?;
    let (lf, ll) = (c.first_parameter(), c.last_parameter());
    Ok(ll - (t - f) * (ll - lf) / (l - f))
}

/// The edge's curve on its own range.
fn trimmed(e: &Edge) -> Result<Option<Curve>> {
    if e.is_null() || tool::degenerated(e) {
        return Ok(None);
    }
    let (c, f, l) = tool::curve_transformed(e)?;
    c.map(|c| Ok(Curve::Trimmed(TrimmedCurve::with_defaults(c, f, l)?))).transpose()
}

/// The section as one curve, or as a point when it has no edge.
fn section_geometry(section: &Shape) -> Result<Section> {
    let mut exp = Explorer::new(section, ShapeEnum::Edge, ShapeEnum::Shape);
    let mut first: Option<Curve> = None;
    while exp.more() && first.is_none() {
        occt_parallel::tick();
        first = trimmed(&topods::edge(exp.current())?)?;
        exp.next();
    }
    let Some(first) = first else {
        let v = Explorer::new(section, ShapeEnum::Vertex, ShapeEnum::Shape);
        if !v.more() {
            return Err(Error::NoSuchObject("BRepFill_SectionPlacement: an empty section"));
        }
        return Ok(Section::Point(point(&topods::vertex(v.current())?)?));
    };
    if !exp.more() {
        return Ok(Section::Curve(Arc::new(first)));
    }
    let mut conv = CompCurveToBSplineCurve::with_curve(&first, ParameterisationType::TgtThetaOver2)?;
    while exp.more() {
        occt_parallel::tick();
        let e = topods::edge(exp.current())?;
        if let Some(c) = trimmed(&e)? {
            let (vf, vl) = top_exp::vertices(&e, false);
            let vertex_tol = vertex_tolerance(&vf)?.max(vertex_tolerance(&vl)?);
            if !conv.add(&c, confusion().min(vertex_tol), false, true, 0)? {
                conv.add(&c, confusion().max(vertex_tol), false, true, 0)?;
            }
        }
        exp.next();
    }
    let c: HCurve = Arc::new(Curve::BSpline(conv.bspline_curve().ok_or(Error::NullObject("BRepFill_SectionPlacement"))?.clone()));
    Ok(Section::Curve(c))
}

pub struct SectionPlacement {
    my_trsf: Trsf,
    my_param: f64,
    my_index: usize,
}

impl SectionPlacement {
    /// `vertex` may be null; one of the path's own puts the section there.
    pub fn new(law: &mut LocationLaw, section: &Shape, vertex: &Vertex, with_contact: bool, with_correction: bool) -> Result<Self> {
        let mut place = GeomSectionPlacement::new(&section_geometry(section)?)?;
        place.perform(&CompCurve::new(law.wire(), false)?.into(), confusion())?;
        let section_param = place.parameter_on_path();

        // The path as a whole counts its edges: 0..1 is the first, 1..2 the second.
        let nb_law = law.nb_law();
        let mut index1 = 0;
        let mut index2 = 0;
        for i in 1..=nb_law {
            let curr = (i - 1) as f64;
            let next = i as f64;
            if curr - p_confusion() <= section_param && next + p_confusion() >= section_param {
                index1 = i;
                if (section_param - curr).abs() < p_confusion() && i > 1 {
                    index2 = i - 1;
                } else if (section_param - next).abs() < p_confusion() && i < nb_law {
                    index2 = i + 1;
                }
                break;
            }
        }
        if index1 == 0 {
            return Err(Error::Construction("Interval is not found"));
        }

        let mut on_law = false;
        if !vertex.is_null() {
            for i in 1..=nb_law {
                let (v1, v2) = top_exp::vertices(law.edge(i)?, false);
                if v1.is_same(vertex.as_shape()) || v2.is_same(vertex.as_shape()) {
                    on_law = true;
                    index1 = i;
                    index2 = 0;
                    break;
                }
            }
        }

        let mut put = |law: &LocationLaw, i: usize| -> Result<()> {
            if on_law {
                place.perform_at(path_curve(law, i)?, search_param(law, i, vertex)?, confusion())?;
            } else {
                place.perform(path_curve(law, i)?, confusion())?;
            }
            Ok(())
        };
        put(law, index1)?;
        let mut s = Self {
            my_trsf: place.transformation(law.law_mut(index1)?.as_mut(), with_contact, with_correction)?,
            my_param: place.parameter_on_path(),
            my_index: index1,
        };
        if index2 != 0 {
            let angle = place.angle();
            place.perform(path_curve(law, index2)?, confusion())?;
            if place.angle() > angle {
                s.my_trsf = place.transformation(law.law_mut(index2)?.as_mut(), with_contact, with_correction)?;
                s.my_param = place.parameter_on_path();
                s.my_index = index2;
            }
        }
        Ok(s)
    }

    pub fn transformation(&self) -> &Trsf {
        &self.my_trsf
    }

    pub fn abscissa_on_path(&self, law: &mut LocationLaw) -> Result<f64> {
        law.abscissa(self.my_index, self.my_param)
    }
}
