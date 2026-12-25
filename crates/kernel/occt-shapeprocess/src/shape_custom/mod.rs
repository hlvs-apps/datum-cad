// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom: changes the geometry of whole shapes. Each class is a BRepTools_Modification that BRepTools_Modifier
//! puts through. (ShapeCustom_Curve, ShapeCustom_Curve2d and ShapeCustom_Surface are in occt-shapeanalysis.)

use std::sync::Arc;

use occt_brepbuilder2::modifier::{Modification, Modifier};
use occt_gp::Trsf;
use occt_shapeanalysis::prelude::*;
use occt_topo::brep::CurveRepresentation as Cr;

use crate::Result;

mod bspline_restriction;
mod convert_to_bspline;
mod convert_to_revolution;
mod direct_modification;
mod swept_to_elementary;
mod trsf_modification;

pub use bspline_restriction::{BSplineRestriction, Restriction, RestrictionParameters};
pub use convert_to_bspline::ConvertToBSpline;
pub use convert_to_revolution::ConvertToRevolution;
pub use direct_modification::DirectModification;
pub use swept_to_elementary::SweptToElementary;
pub use trsf_modification::TrsfModification;

/// What a modification answers.
pub(crate) type Answer<T> = occt_brepbuilder2::Result<Option<T>>;

/// An answer of the modifications: a curve in space with its location and its tolerance.
pub(crate) type NewCurve = (Option<HCurve>, Location, f64);

pub(crate) fn failed(e: impl std::fmt::Display) -> occt_brepbuilder2::Error {
    occt_brepbuilder2::Error::Modification(e.to_string())
}

/// The pcurves of an edge with their surfaces.
pub(crate) fn pcurves_of(e: &Edge) -> Vec<(HCurve2d, HSurface, Location)> {
    let Some(te) = e.tshape().and_then(|t| t.edge_data()) else { return vec![] };
    te.curves
        .iter()
        .filter_map(|c| match c {
            Cr::CurveOnSurface { g, pcurve, surface: Some(s), .. } | Cr::CurveOnClosedSurface { g, pcurve, surface: Some(s), .. } => {
                Some((pcurve.clone(), s.clone(), g.location.clone()))
            }
            _ => None,
        })
        .collect()
}

/// The edge with a copy of its curve, when it lies on a surface that is converted.
pub(crate) fn copy_of_curve(e: &Edge, on: impl Fn(&HSurface, &Location) -> bool) -> Option<NewCurve> {
    if !pcurves_of(e).iter().any(|(_, s, l)| on(s, l)) {
        return None;
    }
    let (c, l, _, _) = bt::curve(e);
    Some((c.map(|c| Arc::new((*c).clone())), l, bt::tolerance_edge(e)))
}

/// UpdateShapeBuild: what the modifier did to a shape and to everything below it goes into the context.
fn update_shape_build(s: &Shape, md: &Modifier, ctx: &HReShape) {
    fn one(s: &Shape, md: &Modifier, ctx: &HReShape) -> bool {
        match md.modified_shape(s) {
            Ok(r) if !r.is_null() && !s.is_same(r) => {
                ctx.replace(s, r);
                true
            }
            _ => false,
        }
    }
    fn below(s: &Shape, md: &Modifier, ctx: &HReShape) {
        for c in TIter::new(s, false, true) {
            if one(&c, md, ctx) {
                below(&c, md, ctx);
            }
        }
    }
    one(s, md, ctx);
    below(s, md, ctx);
}

/// ShapeCustom::ApplyModifier: the parts of a compound go through one by one. `context` keeps what became of each, and
/// `reshape` takes what became of everything below.
pub fn apply_modifier<M: Modification + ?Sized>(
    s: &Shape,
    m: &M,
    context: &mut IndexedDataMapOfShape<Shape>,
    md: &mut Modifier,
    reshape: Option<&HReShape>,
) -> Result<Shape> {
    let mut sf = s.oriented(Orientation::Forward);
    if sf.shape_type() == ShapeEnum::Compound {
        let mut modified = false;
        let c = Builder.make_compound();
        sf.set_location(Location::default());
        for child in TIter::of(&sf) {
            let res = match context.seek(&child.located(Location::default())) {
                Some(r) => r.oriented(child.orientation()).located(child.location().clone()),
                None => apply_modifier(&child, m, context, md, reshape)?,
            };
            modified |= !res.is_same(&child);
            Builder.add(&c, &res)?;
        }
        if !modified {
            return Ok(s.clone());
        }
        let mut c = c.as_shape().oriented(s.orientation());
        bind(context, &sf.oriented(s.orientation()), c.clone());
        c.set_location(s.location().clone());
        if let Some(r) = reshape {
            r.replace(s, &c);
        }
        return Ok(c);
    }
    md.init(&sf);
    md.perform(m)?;
    if !md.is_done() {
        return Ok(s.clone());
    }
    let result = md.modified_shape(&sf)?.oriented(s.orientation());
    if !sf.is_same(&result) {
        bind(context, &s.located(Location::default()), result.located(Location::default()));
    }
    if let Some(r) = reshape {
        update_shape_build(&sf, md, r);
    }
    Ok(result)
}

fn apply_alone(s: &Shape, m: &impl Modification) -> Result<Shape> {
    apply_modifier(s, m, &mut IndexedDataMapOfShape::new(), &mut Modifier::default(), None)
}

/// ShapeCustom::DirectFaces: elementary surfaces with a left-handed system, or cones with a negative angle, get the
/// right-handed one with a positive angle.
pub fn direct_faces(s: &Shape) -> Result<Shape> {
    apply_alone(s, &DirectModification)
}

/// ShapeCustom::ScaleShape.
pub fn scale_shape(s: &Shape, scale: f64) -> Result<Shape> {
    let mut t = Trsf::default();
    t.set_scale(&Pnt::new(0., 0., 0.), scale)?;
    apply_alone(s, &TrsfModification::new(&t))
}

/// ShapeCustom::BSplineRestriction: splines within a degree and a number of segments.
pub fn bspline_restriction(s: &Shape, options: Restriction) -> Result<Shape> {
    apply_alone(s, &BSplineRestriction::new(options))
}

/// ShapeCustom::ConvertToRevolution: elementary surfaces round an axis become surfaces of revolution.
pub fn convert_to_revolution(s: &Shape) -> Result<Shape> {
    apply_alone(s, &ConvertToRevolution)
}

/// ShapeCustom::SweptToElementary: swept surfaces that are cylinders, cones, spheres or tori become those.
pub fn swept_to_elementary(s: &Shape) -> Result<Shape> {
    apply_alone(s, &SweptToElementary)
}

/// ShapeCustom::ConvertToBSpline.
pub fn convert_to_bspline(s: &Shape, m: &ConvertToBSpline) -> Result<Shape> {
    apply_alone(s, m)
}
