// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What nearly every file of the healing crates needs.

pub use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
pub use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
pub use occt_gp::{gp, precision, Pnt, Pnt2d, Vec2d, Vec3, XY, XYZ};
pub use occt_topo::brep::tool as bt;
pub use occt_topo::top_exp;
pub use occt_topo::topods::Iterator as TIter;
pub use occt_topo::{
    Builder, Compound, Edge, Explorer, Face, IndexedDataMapOfShape, IndexedMapOfShape, Location, MapOfShape, Orientation, Shape, ShapeEnum,
    Shell, Solid, Vertex, Wire,
};

pub use crate::shape_build::{HReShape, ShapeBuildEdge, ShapeBuildVertex};
pub use crate::shape_extend::{decode_status, encode_status, HMessages, Status, WireData};

pub const CONFUSION: f64 = precision::confusion();
pub const P_CONFUSION: f64 = precision::p_confusion();
pub const INFINITE: f64 = precision::infinite();

/// TopoDS::Vertex and its sisters, without the check of the type (the release build has none).
pub fn as_v(s: &Shape) -> Vertex {
    Vertex::from_shape_unchecked(s.clone())
}
pub fn as_e(s: &Shape) -> Edge {
    Edge::from_shape_unchecked(s.clone())
}
pub fn as_w(s: &Shape) -> Wire {
    Wire::from_shape_unchecked(s.clone())
}
pub fn as_f(s: &Shape) -> Face {
    Face::from_shape_unchecked(s.clone())
}
pub fn as_shell(s: &Shape) -> Shell {
    Shell::from_shape_unchecked(s.clone())
}
pub fn as_solid(s: &Shape) -> Solid {
    Solid::from_shape_unchecked(s.clone())
}

/// NCollection_DataMap::Bind: the value of a key that is there is replaced.
pub fn bind<V>(m: &mut IndexedDataMapOfShape<V>, k: &Shape, v: V) {
    match m.change_seek(k) {
        Some(x) => *x = v,
        None => {
            m.add(k, v);
        }
    }
}

/// NCollection_DataMap::UnBind.
pub fn unbind<V>(m: &mut IndexedDataMapOfShape<V>, k: &Shape) {
    let i = m.find_index(k);
    if i != 0 {
        m.remove_from_index(i);
    }
}

/// The list bound to a key, made empty when there is none.
pub fn bound_list<'a>(m: &'a mut IndexedDataMapOfShape<Vec<Shape>>, k: &Shape) -> &'a mut Vec<Shape> {
    let i = m.add(k, Vec::new());
    m.change_from_index(i)
}

/// BRep_Tool::Curve(E, First, Last): the 3D curve with the location applied.
pub fn curve3d(e: &Edge) -> (Option<HCurve>, f64, f64) {
    bt::curve_transformed(e).unwrap_or((None, 0.0, 0.0))
}

/// BRep_Tool::Pnt: an error for a null vertex, as an edge without vertices gives.
pub fn point_of(v: &Vertex) -> crate::Result<Pnt> {
    if v.is_null() {
        return Err(crate::Error::NullObject("BRep_Tool::Pnt: a null vertex"));
    }
    Ok(bt::pnt(v))
}

/// BRep_Tool::Tolerance of a vertex.
pub fn tol_of(v: &Vertex) -> crate::Result<f64> {
    if v.is_null() {
        return Err(crate::Error::NullObject("BRep_Tool::Tolerance: a null vertex"));
    }
    Ok(bt::tolerance_vertex(v))
}

/// BRep_Tool::CurveOnSurface(E, F, First, Last).
pub fn pcurve(e: &Edge, f: &Face) -> (Option<HCurve2d>, f64, f64) {
    let (c, a, b, _) = curve_on_surface(e, f);
    (c, a, b)
}

/// BRep_Tool::CurveOnSurface(E, F, First, Last, IsStored). A plane needs no stored curve: the edge is projected, and
/// approximated where that gives no line, conic or spline, which occt-topo cannot do.
pub fn curve_on_surface(e: &Edge, f: &Face) -> (Option<HCurve2d>, f64, f64, bool) {
    let (s, l) = bt::surface(f);
    let e = if f.orientation() == Orientation::Reversed { e.reversed() } else { e.clone() };
    curve_on_surface_sl(&e, s.as_ref(), &l)
}

/// The same on a surface with a location.
pub fn curve_on_surface_sl(e: &Edge, s: Option<&HSurface>, l: &Location) -> (Option<HCurve2d>, f64, f64, bool) {
    let found = bt::curve_on_surface_sl(e, s, l);
    match s {
        Some(s) if found.0.is_none() => {
            let (c, first, last) = occt_projapprox::brep_tool::curve_on_plane(e, s, l).unwrap_or((None, 0., 0.));
            (c, first, last, false)
        }
        _ => found,
    }
}

/// BRep_Tool::Surface(F): the surface with the location applied.
pub fn surface_of(f: &Face) -> Option<HSurface> {
    bt::surface_transformed(f).ok().flatten()
}

/// The first child of a shape, with its own orientation (as an iterator that does not add the one of the shape).
pub fn first_child(s: &Shape) -> Option<Shape> {
    std::iter::Iterator::next(&mut TIter::new(s, false, true))
}

/// TopExp_Explorer(S, T).Current(): the first shape of a kind.
pub fn first_of(s: &Shape, t: ShapeEnum) -> Option<Shape> {
    std::iter::Iterator::next(&mut Explorer::find(s, t))
}
