// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepGProp (ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp.cxx): the linear, surface and volume properties of
//! a shape, summed over its edges or faces with GProp_GProps::Add.
//!
//! Every function starts from `GProp_GProps(P)` with P the origin moved by the shape's location; faces are
//! integrated about a rough barycentre (the mean of the vertices). The volume of a shape with solids sharing a
//! TShape is computed once per TShape and reused, moved rigidly (and negated for an opposite orientation).
//!
//! A face without a surface counts by its triangles and an edge without a curve by its polygon; one that has neither is
//! left out. `UseTriangulation` is no parameter.

use std::collections::HashMap;

use occt_bnd::brep_bnd_lib::polygon_of_edge;
use occt_brepadaptor::BRepAdaptorCurve;
use occt_check::shell::ShellCheck;
use occt_check::status::Status;
use occt_gp::{Pln, Pnt, TrsfForm, XYZ};
use occt_math::poly::epsilon;
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::Explorer;
use occt_topo::top_loc::Location;
use occt_topo::top_tools::MapOfShape;
use occt_topo::topods::{Edge, Face, Shape, Shell, Vertex};

use crate::cinert::cinert;
use crate::domain::Domain;
use crate::face::GFace;
use crate::gprops::GProps;
use crate::inert::{Sinert, Vinert};
use crate::mesh::{mesh_props, polygon_props};
use crate::vinert_gk::{GkRef, VinertGK};
use crate::Result;

/// The origin moved by the shape's location.
fn shape_origin(s: &Shape) -> Pnt {
    let mut p = Pnt::new(0., 0., 0.);
    p.transform(s.location().transformation());
    p
}

/// roughBaryCenter: the mean of the vertices (with repetitions, as explored). Without vertices the first node of the
/// first mesh, and the origin without a mesh.
pub fn rough_bary_center(s: &Shape) -> Pnt {
    let mut xyz = XYZ::new(0., 0., 0.);
    let mut i = 0;
    let mut ex = Explorer::find(s, ShapeEnum::Vertex);
    while ex.more() {
        occt_parallel::tick();
        xyz += bt::pnt(&Vertex::from_shape_unchecked(ex.current().clone())).xyz();
        i += 1;
        ex.next();
    }
    if i > 0 {
        xyz.divide(i as f64);
        return Pnt(xyz);
    }
    let first_node = |f: Face| {
        let (t, l) = bt::triangulation(&f);
        let first = t?.read().nodes.first().copied()?;
        Some(first.transformed(l.transformation()))
    };
    faces_of(s, None).into_iter().find_map(first_node).unwrap_or(Pnt(xyz))
}

/// BRepGProp::LinearProperties(S, SProps, SkipShared, UseTriangulation = false)
pub fn linear_properties(s: &Shape, skip_shared: bool) -> Result<GProps> {
    let p = shape_origin(s);
    let mut props = GProps::new(p);
    let mut emap = MapOfShape::default();
    let mut ex = Explorer::find(s, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        let e = Edge::from_shape_unchecked(ex.current().clone());
        ex.next();
        if skip_shared && !emap.add(&e) {
            continue;
        }
        if !bt::is_geometric_edge(&e) {
            if let Some((points, _)) = polygon_of_edge(&e) {
                props.add(&polygon_props(&points, p), 1.0)?;
            }
            continue;
        }
        let c = BRepAdaptorCurve::new(&e)?;
        let cg = cinert(&c, p)?;
        props.add(&cg, 1.0)?;
    }
    Ok(props)
}

/// Whether the face has a surface.
fn has_surface(f: &Face) -> bool {
    bt::surface(f).0.is_some()
}

/// The area of the triangles of a face, or the volume of the pyramids from `loc` over them. `None` where it has none.
fn of_triangles(f: &Face, loc: Pnt, is_volume: bool) -> Result<Option<GProps>> {
    let (Some(t), l) = bt::triangulation(f) else { return Ok(None) };
    let t = t.read();
    if t.nodes.is_empty() || t.triangles.is_empty() {
        return Ok(None);
    }
    mesh_props(&t, &l, f.orientation() == Orientation::Reversed, loc, is_volume).map(Some)
}

fn surface_properties_impl(
    s: &Shape,
    props: &mut GProps,
    eps: f64,
    skip_shared: bool,
) -> Result<f64> {
    let mut error_max = 0.0f64;
    let p = rough_bary_center(s);
    let mut g = Sinert::new(p);
    let mut bf = GFace::new(false);
    let mut bd = Domain::default();
    let mut fmap = MapOfShape::default();
    let mut ex = Explorer::find(s, ShapeEnum::Face);
    while ex.more() {
        occt_parallel::tick();
        let f = Face::from_shape_unchecked(ex.current().clone());
        ex.next();
        if skip_shared && !fmap.add(&f) {
            continue;
        }
        if !has_surface(&f) {
            if let Some(own) = of_triangles(&f, p, false)? {
                props.add(&own, 1.0)?;
            }
            continue;
        }
        bf.load_face(&f)?;
        let natural = f.nb_children() == 0;
        if !natural {
            bd.init_face(&f);
        }
        if eps < 1.0 {
            g.perform_eps(&mut bf, &mut bd, eps)?;
            let e = g.epsilon();
            if error_max < e {
                error_max = e;
            }
        } else if natural {
            g.perform_natural(&bf)?;
        } else {
            g.perform_domain(&mut bf, &mut bd)?;
        }
        props.add(&g.props, 1.0)?;
    }
    Ok(error_max)
}

/// BRepGProp::SurfaceProperties(S, Props, SkipShared, UseTriangulation = false)
pub fn surface_properties(s: &Shape, skip_shared: bool) -> Result<GProps> {
    let mut props = GProps::new(shape_origin(s));
    surface_properties_impl(s, &mut props, 1.0, skip_shared)?;
    Ok(props)
}

/// BRepGProp::SurfaceProperties(S, Props, Eps, SkipShared): adaptive when Eps < 1; returns the largest
/// per-face error estimate.
pub fn surface_properties_eps(s: &Shape, eps: f64, skip_shared: bool) -> Result<(GProps, f64)> {
    let mut props = GProps::new(shape_origin(s));
    let e = surface_properties_impl(s, &mut props, eps, skip_shared)?;
    Ok((props, e))
}

/// The faces of `s` as TopExp_Explorer(S, FACE) gives them.
fn faces_of(s: &Shape, avoid: Option<ShapeEnum>) -> Vec<Face> {
    let mut v = Vec::new();
    let mut ex = match avoid {
        Some(a) => Explorer::new(s, ShapeEnum::Face, a),
        None => Explorer::find(s, ShapeEnum::Face),
    };
    while ex.more() {
        occt_parallel::tick();
        v.push(Face::from_shape_unchecked(ex.current().clone()));
        ex.next();
    }
    v
}

/// volumePropertiesFaces
fn volume_properties_faces(
    faces: &[Face],
    props: &mut GProps,
    ref_pnt: Pnt,
    eps: f64,
    skip_shared: bool,
) -> Result<f64> {
    let mut error_max = 0.0f64;
    let mut g = Vinert::new(ref_pnt);
    let mut bf = GFace::new(false);
    let mut bd = Domain::default();
    let mut fwd = MapOfShape::default();
    let mut rvs = MapOfShape::default();
    for f in faces {
        let ori = f.orientation();
        let is_fwd = ori == Orientation::Forward;
        let is_rvs = !is_fwd && ori == Orientation::Reversed;
        if skip_shared && ((is_fwd && !fwd.add(f)) || (is_rvs && !rvs.add(f))) {
            continue;
        }
        if !(is_fwd || is_rvs) {
            continue;
        }
        if !has_surface(f) {
            if let Some(own) = of_triangles(f, ref_pnt, true)? {
                props.add(&own, 1.0)?;
            }
            continue;
        }
        bf.load_face(f)?;
        let natural = f.nb_children() == 0;
        if !natural {
            bd.init_face(f);
        }
        if eps < 1.0 {
            g.perform_eps(&mut bf, &mut bd, None, eps)?;
            let e = g.epsilon();
            if error_max < e {
                error_max = e;
            }
        } else if natural {
            g.perform_natural(&bf, None)?;
        } else {
            g.perform_domain(&mut bf, &mut bd, None)?;
        }
        props.add(&g.props, 1.0)?;
    }
    Ok(error_max)
}

/// GPropTransformer::ApplyTransform
fn apply_transform(p: &mut GProps, t: &occt_gp::Trsf) {
    p.loc.transform(t);
    let form = t.form();
    if form != TrsfForm::Identity && form != TrsfForm::Translation {
        let r = t.vectorial_part();
        let mut gxyz = p.g.xyz();
        gxyz.multiply_mat(&r);
        p.g = Pnt(gxyz);
        let rt = r.transposed();
        p.inertia = r.multiplied(&p.inertia).multiplied(&rt);
    }
}

/// volumeProperties
fn volume_properties_impl(
    s: &Shape,
    props: &mut GProps,
    eps: f64,
    skip_shared: bool,
) -> Result<f64> {
    let p = rough_bary_center(s);
    let mut has_shared_solids = false;
    {
        let mut seen = std::collections::HashSet::new();
        let mut ex = Explorer::find(s, ShapeEnum::Solid);
        while ex.more() {
            occt_parallel::tick();
            if !seen.insert(ex.current().tshape_addr()) {
                has_shared_solids = true;
                break;
            }
            ex.next();
        }
    }
    if !has_shared_solids {
        return volume_properties_faces(&faces_of(s, None), props, p, eps, skip_shared);
    }
    struct Entry {
        props: GProps,
        location: Location,
        orientation: Orientation,
    }
    let mut cache: HashMap<usize, Entry> = HashMap::new();
    let mut error_max = 0.0f64;
    let mut ex = Explorer::find(s, ShapeEnum::Solid);
    while ex.more() {
        occt_parallel::tick();
        let solid = ex.current().clone();
        ex.next();
        let key = solid.tshape_addr();
        if let Some(cached) = cache.get(&key) {
            let rel = solid.location().multiplied(&cached.location.inverted());
            if skip_shared && rel.is_identity() && solid.orientation() == cached.orientation {
                continue;
            }
            let t = rel.transformation();
            if (t.scale_factor().abs() - 1.0).abs() > 1.0e-14 || t.is_negative() {
                let mut sp = GProps::new(p);
                let e =
                    volume_properties_faces(&faces_of(&solid, None), &mut sp, p, eps, skip_shared)?;
                if error_max < e {
                    error_max = e;
                }
                props.add(&sp, 1.0)?;
                continue;
            }
            let mut tp = cached.props;
            if !rel.is_identity() {
                apply_transform(&mut tp, t);
            }
            if solid.orientation() != cached.orientation {
                tp.dim = -tp.dim;
                tp.inertia.multiply_scalar(-1.0);
            }
            props.add(&tp, 1.0)?;
        } else {
            let mut sp = GProps::new(p);
            let e = volume_properties_faces(&faces_of(&solid, None), &mut sp, p, eps, skip_shared)?;
            if error_max < e {
                error_max = e;
            }
            cache.insert(
                key,
                Entry {
                    props: sp,
                    location: solid.location().clone(),
                    orientation: solid.orientation(),
                },
            );
            props.add(&sp, 1.0)?;
        }
    }
    // The faces outside any solid, gathered in a compound (exploring the compound gives them in the same order and
    // orientation).
    let free = faces_of(s, Some(ShapeEnum::Solid));
    if !free.is_empty() {
        let mut fp = GProps::new(p);
        let e = volume_properties_faces(&free, &mut fp, p, eps, skip_shared)?;
        if error_max < e {
            error_max = e;
        }
        props.add(&fp, 1.0)?;
    }
    Ok(error_max)
}

/// The shells BRepGProp's OnlyClosed variants keep: closed (BRep_Tool::IsClosed), unique when SkipShared.
fn closed_shells(s: &Shape, skip_shared: bool) -> Vec<Shape> {
    let mut v = Vec::new();
    let mut map = MapOfShape::default();
    let mut ex = Explorer::find(s, ShapeEnum::Shell);
    while ex.more() {
        occt_parallel::tick();
        let sh = ex.current().clone();
        ex.next();
        if skip_shared && !map.add(&sh) {
            continue;
        }
        if bt::is_closed(&sh) {
            v.push(sh);
        }
    }
    v
}

/// BRepGProp::VolumeProperties(S, Props, OnlyClosed, SkipShared, UseTriangulation = false)
pub fn volume_properties(s: &Shape, only_closed: bool, skip_shared: bool) -> Result<GProps> {
    let mut props = GProps::new(shape_origin(s));
    if only_closed {
        for sh in closed_shells(s, skip_shared) {
            volume_properties_impl(&sh, &mut props, 1.0, skip_shared)?;
        }
    } else {
        volume_properties_impl(s, &mut props, 1.0, skip_shared)?;
    }
    Ok(props)
}

/// BRepGProp::VolumeProperties(S, Props, Eps, OnlyClosed, SkipShared): returns the largest error estimate.
pub fn volume_properties_eps(
    s: &Shape,
    eps: f64,
    only_closed: bool,
    skip_shared: bool,
) -> Result<(GProps, f64)> {
    let mut props = GProps::new(shape_origin(s));
    let mut error_max = 0.0f64;
    if only_closed {
        for sh in closed_shells(s, skip_shared) {
            let e = volume_properties_impl(&sh, &mut props, eps, skip_shared)?;
            if error_max < e {
                error_max = e;
            }
        }
    } else {
        error_max = volume_properties_impl(s, &mut props, eps, skip_shared)?;
    }
    Ok((props, error_max))
}

/// volumePropertiesGK (both overloads)
#[allow(clippy::too_many_arguments)]
fn volume_properties_gk_impl(
    s: &Shape,
    props: &mut GProps,
    pln: Option<&Pln>,
    tol: f64,
    is_use_span: bool,
    cg_flag: bool,
    i_flag: bool,
    skip_shared: bool,
) -> Result<f64> {
    let loc = rough_bary_center(s);
    let mut vp = VinertGK::new(loc);
    let mut face = GFace::new(is_use_span);
    let mut dom = Domain::default();
    let mut error = 0.0f64;
    let mut fwd = MapOfShape::default();
    let mut rvs = MapOfShape::default();
    for f in faces_of(s, None) {
        let ori = f.orientation();
        let is_fwd = ori == Orientation::Forward;
        let is_rvs = !is_fwd && ori == Orientation::Reversed;
        if skip_shared && ((is_fwd && !fwd.add(&f)) || (is_rvs && !rvs.add(&f))) {
            continue;
        }
        if !has_surface(&f) {
            continue;
        }
        if is_fwd || is_rvs {
            face.load_face(&f)?;
            let natural = f.nb_children() == 0;
            let r = match pln {
                Some(p) => GkRef::Plane(*p),
                None => GkRef::Location,
            };
            let local = if natural {
                vp.perform(&mut face, None, r, tol, cg_flag, i_flag)?
            } else {
                dom.init_face(&f);
                vp.perform(&mut face, Some(&mut dom), r, tol, cg_flag, i_flag)?
            };
            if local < 0. {
                return Ok(local);
            }
            error += local;
            props.add(&vp.props, 1.0)?;
        }
    }
    Ok(error)
}

#[allow(clippy::too_many_arguments)]
fn volume_properties_gk_any(
    s: &Shape,
    pln: Option<&Pln>,
    eps: f64,
    only_closed: bool,
    is_use_span: bool,
    cg_flag: bool,
    i_flag: bool,
    skip_shared: bool,
) -> Result<(GProps, f64)> {
    let mut props = GProps::new(shape_origin(s));
    let mut err = 0.0;
    if only_closed {
        let mut shells = Vec::new();
        let mut map = MapOfShape::default();
        let mut ex = Explorer::find(s, ShapeEnum::Shell);
        while ex.more() {
            occt_parallel::tick();
            let sh = Shell::from_shape_unchecked(ex.current().clone());
            ex.next();
            if skip_shared && !map.add(&sh) {
                continue;
            }
            if ShellCheck::new(&sh).closed(false)? == Status::NoError {
                shells.push(sh);
            }
        }
        if shells.is_empty() {
            return Ok((props, -1.));
        }
        for sh in &shells {
            let e = volume_properties_gk_impl(
                sh,
                &mut props,
                pln,
                eps,
                is_use_span,
                cg_flag,
                i_flag,
                skip_shared,
            )?;
            if e < 0. {
                return Ok((props, e));
            }
            err += e;
        }
    } else {
        err = volume_properties_gk_impl(
            s,
            &mut props,
            pln,
            eps,
            is_use_span,
            cg_flag,
            i_flag,
            skip_shared,
        )?;
    }
    let vol = props.mass();
    if vol > epsilon(1.) {
        err /= vol;
    }
    Ok((props, err))
}

/// BRepGProp::VolumePropertiesGK(S, Props, Eps, OnlyClosed, IsUseSpan, CGFlag, IFlag, SkipShared)
#[allow(clippy::too_many_arguments)]
pub fn volume_properties_gk(
    s: &Shape,
    eps: f64,
    only_closed: bool,
    is_use_span: bool,
    cg_flag: bool,
    i_flag: bool,
    skip_shared: bool,
) -> Result<(GProps, f64)> {
    volume_properties_gk_any(
        s,
        None,
        eps,
        only_closed,
        is_use_span,
        cg_flag,
        i_flag,
        skip_shared,
    )
}

/// BRepGProp::VolumePropertiesGK(S, Props, Pln, Eps, OnlyClosed, IsUseSpan, CGFlag, IFlag, SkipShared)
#[allow(clippy::too_many_arguments)]
pub fn volume_properties_gk_plane(
    s: &Shape,
    pln: &Pln,
    eps: f64,
    only_closed: bool,
    is_use_span: bool,
    cg_flag: bool,
    i_flag: bool,
    skip_shared: bool,
) -> Result<(GProps, f64)> {
    volume_properties_gk_any(
        s,
        Some(pln),
        eps,
        only_closed,
        is_use_span,
        cg_flag,
        i_flag,
        skip_shared,
    )
}
