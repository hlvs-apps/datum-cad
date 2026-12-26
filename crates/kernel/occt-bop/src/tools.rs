// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What of `BOPTools_AlgoTools` works on whole faces, shells and solids (BOPTools_AlgoTools.cxx, _2.cxx), and
//! `BOPAlgo_Tools::ClassifyFaces` and `FillInternals` (BOPAlgo_Tools.cxx). The rest is in `occt-bopds::boptools`.

use std::collections::{HashMap, HashSet};

use occt_bnd::{brep_bnd_lib, BndBox};
use occt_bopds::boptools::algo_tools_3d::NearEdge;
use occt_bopds::boptools::box_tree::BoxTree;
use occt_bopds::boptools::parallel::is_simple_face;
use occt_bopds::boptools::{AlgoTools as BopdsAlgoTools, AlgoTools2D, AlgoTools3D, ConnexityBlock};
use occt_extrema::ExtPElS;
use occt_geom::{GeomCurve, SurfaceType};
use occt_gp::{precision, Dir, Lin, Pln, Pnt, Vec3};
use occt_inttools::{Context, Tools as IntTools};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Builder as BRepBuilder, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, Solid, State, Vertex};

use crate::error::{BopAlertKind, BopReport, Error, Result};
use crate::shape_ext::{
    edge_vertices, first_vertex, map_shapes_and_ancestors, map_shapes_type, IndexedDataMap,
    IndexedSet, OrientedShapeKey, ShapeExt, ShapeKey,
};

// ---------------------------------------------------------------------------
// Dimension & compound helpers (BOPTools_AlgoTools_2.cxx)
// ---------------------------------------------------------------------------

/// `BOPTools_AlgoTools::TreatCompound`.
pub fn treat_compound(s: &Shape, out: &mut Vec<Shape>, fence: Option<&mut HashSet<ShapeKey>>) {
    if s.is_null() {
        return;
    }
    if s.shape_type() != ShapeEnum::Compound {
        let should_add = match fence {
            Some(f) => f.insert(ShapeKey(s.clone())),
            None => true,
        };
        if should_add {
            out.push(s.clone());
        }
        return;
    }
    let mut it = occt_topo::topods::Iterator::new(s, true, true);
    match fence {
        Some(f) => {
            while it.more() {
                occt_parallel::tick();
                treat_compound(it.value(), out, Some(f));
                it.next();
            }
        }
        None => {
            while it.more() {
                occt_parallel::tick();
                treat_compound(it.value(), out, None);
                it.next();
            }
        }
    }
}

fn single_dimension(s: &Shape) -> i32 {
    match s.shape_type() {
        ShapeEnum::Vertex => 0,
        ShapeEnum::Edge | ShapeEnum::Wire => 1,
        ShapeEnum::Face | ShapeEnum::Shell => 2,
        ShapeEnum::Solid | ShapeEnum::CompSolid => 3,
        _ => -1,
    }
}

/// `BOPTools_AlgoTools::Dimensions`.
pub fn dimensions(s: &Shape) -> (i32, i32) {
    let d = single_dimension(s);
    if d >= 0 {
        return (d, d);
    }
    let mut ls = Vec::new();
    let mut fence = HashSet::new();
    treat_compound(s, &mut ls, Some(&mut fence));
    if ls.is_empty() {
        return (-1, -1);
    }
    let mut dmin = 3;
    let mut dmax = 0;
    for item in &ls {
        let di = single_dimension(item);
        if di < dmin {
            dmin = di;
        }
        if di > dmax {
            dmax = di;
        }
    }
    (dmin, dmax)
}

/// `BOPTools_AlgoTools::Dimension`.
pub fn dimension(s: &Shape) -> i32 {
    let (dmin, dmax) = dimensions(s);
    if dmin == dmax { dmin } else { -1 }
}

/// `BOPTools_AlgoTools::MakeContainer`.
pub fn make_container(t: ShapeEnum) -> Shape {
    let bb = BRepBuilder;
    match t {
        ShapeEnum::Compound => bb.make_compound().into_shape(),
        ShapeEnum::CompSolid => bb.make_compsolid().into_shape(),
        ShapeEnum::Solid => bb.make_solid().into_shape(),
        ShapeEnum::Shell => bb.make_shell().into_shape(),
        ShapeEnum::Wire => bb.make_wire().into_shape(),
        _ => Shape::default(),
    }
}

// ---------------------------------------------------------------------------
// Connexity blocks (BOPTools_AlgoTools.cxx)
// ---------------------------------------------------------------------------

/// `BOPTools_AlgoTools::MakeConnexityBlocks` (returns list of element lists + connection map).
pub fn make_connexity_blocks_raw(
    s: &Shape,
    conn_type: ShapeEnum,
    elem_type: ShapeEnum,
) -> (Vec<Vec<Shape>>, IndexedDataMap<ShapeKey, Vec<Shape>>) {
    let mut conn_map: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
    map_shapes_and_ancestors(s, conn_type, elem_type, &mut conn_map);

    let mut blocks: Vec<Vec<Shape>> = Vec::new();
    let mut fence: HashSet<ShapeKey> = HashSet::new();

    let mut exp = Explorer::find(s, elem_type);
    while exp.more() {
        occt_parallel::tick();
        let start = exp.current().clone();
        exp.next();
        if !fence.insert(ShapeKey(start.clone())) {
            continue;
        }
        let mut block = vec![start];
        let mut idx = 0;
        while idx < block.len() {
            occt_parallel::tick();
            let s1 = block[idx].clone();
            idx += 1;
            let mut exp_ss = Explorer::find(&s1, conn_type);
            while exp_ss.more() {
                occt_parallel::tick();
                let sub = exp_ss.current();
                if let Some(ancestors) = conn_map.get(&ShapeKey(sub.clone())) {
                    for s2 in ancestors {
                        if fence.insert(ShapeKey(s2.clone())) {
                            block.push(s2.clone());
                        }
                    }
                }
                exp_ss.next();
            }
        }
        blocks.push(block);
    }
    (blocks, conn_map)
}

/// `BOPTools_AlgoTools::MakeConnexityBlocks` (returns list of `Compound` blocks).
pub fn make_connexity_blocks_compounds(
    s: &Shape,
    conn_type: ShapeEnum,
    elem_type: ShapeEnum,
) -> Vec<Shape> {
    let (blocks, _) = make_connexity_blocks_raw(s, conn_type, elem_type);
    let bb = BRepBuilder;
    blocks
        .into_iter()
        .map(|lb| {
            let c = bb.make_compound().into_shape();
            for item in &lb {
                let _ = bb.add(&c, item);
            }
            c
        })
        .collect()
}

/// `BOPTools_AlgoTools::MakeConnexityBlocks` (from list of shapes into `ConnexityBlock`s).
pub fn make_connexity_blocks(
    ls: &[Shape],
    conn_type: ShapeEnum,
    elem_type: ShapeEnum,
) -> Vec<ConnexityBlock> {
    let bb = BRepBuilder;
    let c_start = bb.make_compound().into_shape();
    let mut fence: HashSet<ShapeKey> = HashSet::new();
    let mut non_regular: HashSet<ShapeKey> = HashSet::new();

    for s in ls {
        let key = ShapeKey(s.clone());
        if fence.insert(key.clone()) {
            let _ = bb.add(&c_start, s);
        } else {
            non_regular.insert(key);
        }
    }

    let (blocks, conn_map) = make_connexity_blocks_raw(&c_start, conn_type, elem_type);
    let mut out = Vec::with_capacity(blocks.len());

    for block in blocks {
        let mut cb = ConnexityBlock::new();
        let mut regular = true;
        for s in block {
            if non_regular.contains(&ShapeKey(s.clone())) {
                regular = false;
                cb.change_shapes()
                    .push(s.oriented_shape(Orientation::Forward));
                cb.change_shapes()
                    .push(s.oriented_shape(Orientation::Reversed));
            } else {
                if regular {
                    let mut exp = Explorer::find(&s, conn_type);
                    while exp.more() && regular {
                        occt_parallel::tick();
                        let cnt = conn_map
                            .get(&ShapeKey(exp.current().clone()))
                            .map(|v| v.len())
                            .unwrap_or(0);
                        regular = cnt == 2;
                        exp.next();
                    }
                }
                cb.change_shapes().push(s);
            }
        }
        cb.set_regular(regular);
        out.push(cb);
    }

    out
}

// ---------------------------------------------------------------------------
// Wire & Shell orientation (BOPTools_AlgoTools.cxx)
// ---------------------------------------------------------------------------

/// `BOPTools_AlgoTools::OrientEdgesOnWire`.
pub fn orient_edges_on_wire(wire: &mut Shape) {
    let mut ve_map: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
    map_shapes_and_ancestors(wire, ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
    if ve_map.is_empty() {
        return;
    }

    let bb = BRepBuilder;
    let new_wire = bb.make_wire().into_shape();
    let mut fence: HashSet<OrientedShapeKey> = HashSet::new();

    for child in wire.children(true, true) {
        let Some(ec) = child.as_edge() else {
            continue;
        };
        if !fence.insert(OrientedShapeKey(child.clone())) {
            continue;
        }
        let _ = bb.add(&new_wire, &child);

        let (Some(v1), Some(v2)) = edge_vertices(&ec, true) else {
            continue;
        };
        if v1.as_shape().is_same(v2.as_shape()) {
            continue;
        }

        for i in 0..2 {
            let mut vc = if i == 0 {
                v1.as_shape().clone()
            } else {
                v2.as_shape().clone()
            };
            loop {
                occt_parallel::tick();
                let Some(le) = ve_map.get(&ShapeKey(vc.clone())) else {
                    break;
                };
                if le.len() != 2 {
                    break;
                }
                let mut stop = true;
                for en_s in le {
                    if fence.contains(&OrientedShapeKey(en_s.clone())) {
                        continue;
                    }
                    let Some(en) = en_s.as_edge() else {
                        continue;
                    };
                    let (Some(vn1), Some(vn2)) = edge_vertices(&en, true) else {
                        continue;
                    };
                    if vn1.as_shape().is_same(vn2.as_shape()) {
                        break;
                    }
                    if (i == 0 && vc.is_same(vn2.as_shape()))
                        || (i == 1 && vc.is_same(vn1.as_shape()))
                    {
                        let _ = bb.add(&new_wire, en_s);
                    } else {
                        let _ = bb.add(&new_wire, &en_s.reversed_shape());
                    }
                    fence.insert(OrientedShapeKey(en_s.clone()));
                    vc = if vc.is_same(vn1.as_shape()) {
                        vn2.as_shape().clone()
                    } else {
                        vn1.as_shape().clone()
                    };
                    stop = false;
                    break;
                }
                if stop {
                    break;
                }
            }
        }
    }

    *wire = new_wire;
}

/// `BOPTools_AlgoTools::OrientFacesOnShell`.
pub fn orient_faces_on_shell(shell: &mut Shape) {
    let bb = BRepBuilder;
    let new_shell = make_container(ShapeEnum::Shell);
    let mut ef_map: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
    map_shapes_and_ancestors(shell, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_map);
    let mut faces_of: Vec<(Edge, Vec<Shape>)> = Vec::with_capacity(ef_map.len());
    for i in 0..ef_map.len() {
        let Some((key, faces)) = ef_map.get_index(i) else { continue };
        let Some(e) = key.0.as_edge() else { continue };
        if brep_tool::degenerated(&e) {
            continue;
        }
        let mut once: IndexedSet<ShapeKey> = IndexedSet::new();
        for f in faces {
            once.add(ShapeKey(f.clone()));
        }
        faces_of.push((e, once.iter().map(|k| k.0.clone()).collect()));
    }

    // The faces of the new shell, each as it was put there.
    let mut processed: IndexedDataMap<ShapeKey, Shape> = IndexedDataMap::new();
    let add = |processed: &mut IndexedDataMap<ShapeKey, Shape>, f: &Shape| {
        processed.add(ShapeKey(f.clone()), f.clone());
        let _ = bb.add(&new_shell, f);
    };
    for (e, faces) in &faces_of {
        let [f1, f2] = &faces[..] else { continue };
        let known = |processed: &IndexedDataMap<ShapeKey, Shape>, f: &Shape| processed.get(&ShapeKey(f.clone())).cloned();
        let mut done1 = known(&processed, f1);
        let done2 = known(&processed, f2);
        if done1.is_some() && done2.is_some() {
            continue;
        }
        if done1.is_none() && done2.is_none() {
            add(&mut processed, f1);
            done1 = Some(f1.clone());
        }
        let or1 = orientation_in(e, done1.as_ref().unwrap_or(f1));
        let or2 = orientation_in(e, done2.as_ref().unwrap_or(f2));
        let seam = |f: &Shape| f.as_face().is_some_and(|f| brep_tool::is_closed_on_face(e, &f));
        let mut next = if done1.is_some() { f2.clone() } else { f1.clone() };
        if or1 == or2 && !seam(f1) && !seam(f2) {
            next.reverse();
        }
        add(&mut processed, &next);
    }
    // The faces without an edge that two faces share.
    for (_, faces) in &faces_of {
        if faces.len() != 2 {
            for f in faces {
                if !processed.contains_key(&ShapeKey(f.clone())) {
                    add(&mut processed, f);
                }
            }
        }
    }
    *shell = new_shell;
}

/// The orientation that the edge has in the face, `Internal` when the face has no such edge.
fn orientation_in(e: &Edge, f: &Shape) -> Orientation {
    let mut exp = Explorer::find(f, ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        if exp.current().is_same(e.as_shape()) {
            return exp.current().orientation();
        }
        exp.next();
    }
    Orientation::Internal
}

// ---------------------------------------------------------------------------
// Classification helpers (BOPTools_AlgoTools.cxx)
// ---------------------------------------------------------------------------

/// `BOPTools_AlgoTools::ComputeState(gp_Pnt, Solid, tol, ctx)`.
pub fn compute_state_pnt(p: &Pnt, ref_solid: &Solid, tol: f64, ctx: &mut Context) -> Result<State> {
    let sc = ctx.solid_classifier(ref_solid)?;
    sc.perform(p, tol)?;
    Ok(sc.state())
}

/// `BOPTools_AlgoTools::ComputeState(Vertex, Solid, tol, ctx)`.
pub fn compute_state_vertex(v: &Vertex, ref_solid: &Solid, tol: f64, ctx: &mut Context) -> Result<State> {
    let p = brep_tool::pnt(v);
    compute_state_pnt(&p, ref_solid, tol, ctx)
}

/// `BOPTools_AlgoTools::ComputeState(Edge, Solid, tol, ctx)`.
pub fn compute_state_edge(e: &Edge, ref_solid: &Solid, tol: f64, ctx: &mut Context) -> Result<State> {
    let (c3d_opt, loc, t1, t2) = brep_tool::curve(e);
    let p3d = match c3d_opt {
        None => {
            let Some(v) = first_vertex(e) else {
                return Ok(State::Unknown);
            };
            brep_tool::pnt(&v)
        }
        Some(c3d) => {
            let f_inf = precision::is_negative_infinite(t1);
            let l_inf = precision::is_positive_infinite(t2);
            let t = if f_inf && !l_inf {
                t2 - 10.0
            } else if !f_inf && l_inf {
                t1 + 10.0
            } else if f_inf && l_inf {
                0.0
            } else {
                IntTools::intermediate_point(t1, t2)
            };
            let mut p = c3d.value(t)?;
            if !loc.is_identity() {
                p.transform(loc.transformation());
            }
            p
        }
    };
    compute_state_pnt(&p3d, ref_solid, tol, ctx)
}

/// `BOPTools_AlgoTools::ComputeState(Face, Solid, tol, bounds, ctx)`.
pub fn compute_state_face(
    f: &Face,
    ref_solid: &Solid,
    tol: f64,
    bounds: &IndexedSet<ShapeKey>,
    ctx: &mut Context,
) -> Result<State> {
    let mut exp = Explorer::find(f.as_shape(), ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        let es = exp.current();
        if let Some(e) = es.as_edge() {
            if !brep_tool::degenerated(&e) && !bounds.contains(&ShapeKey(es.clone())) {
                // OCCT takes the first one as it is. An edge may lie on the solid by less than the tolerance though its face
                // does not, as the seam of a ball beside another ball: then the others are asked, and points of the face.
                let state = compute_state_edge(&e, ref_solid, tol, ctx)?;
                if matches!(state, State::In | State::Out) {
                    return Ok(state);
                }
            }
        }
        exp.next();
    }

    // All edges are edges of the solid, or lie on it: a point inside the face decides, or one near an edge.
    let mut found = AlgoTools3D::point_in_face(f, ctx).ok().flatten().map(|(p, _)| p);
    let mut exp = Explorer::find(f.as_shape(), ShapeEnum::Edge);
    while exp.more() && found.is_none() {
        occt_parallel::tick();
        if let Some(e) = exp.current().as_edge() {
            if !brep_tool::degenerated(&e) {
                if let Ok(NearEdge::In(_, p)) = AlgoTools3D::point_near_edge(&e, f, ctx) {
                    found = Some(p);
                }
            }
        }
        exp.next();
    }
    let state = match found {
        Some(p) => compute_state_pnt(&p, ref_solid, tol, ctx)?,
        None => State::Unknown,
    };
    if state != State::On {
        return Ok(state);
    }
    let more = AlgoTools3D::more_points_in_face(f, ctx).unwrap_or_default();
    for p in &more {
        if let s @ (State::In | State::Out) = compute_state_pnt(p, ref_solid, tol, ctx)? {
            return Ok(s);
        }
    }
    Ok(state)
}

/// `BOPTools_AlgoTools::ComputeStateByOnePoint`.
pub fn compute_state_by_one_point(
    s: &Shape,
    ref_solid: &Solid,
    tol: f64,
    ctx: &mut Context,
) -> Result<State> {
    match s.shape_type() {
        ShapeEnum::Vertex => s
            .as_vertex()
            .map(|v| compute_state_vertex(&v, ref_solid, tol, ctx))
            .unwrap_or(Ok(State::Unknown)),
        ShapeEnum::Edge => s
            .as_edge()
            .map(|e| compute_state_edge(&e, ref_solid, tol, ctx))
            .unwrap_or(Ok(State::Unknown)),
        ShapeEnum::Face => {
            let mut bounds = IndexedSet::new();
            map_shapes_type(ref_solid.as_shape(), ShapeEnum::Edge, &mut bounds);
            s.as_face()
                .map(|f| compute_state_face(&f, ref_solid, tol, &bounds, ctx))
                .unwrap_or(Ok(State::Unknown))
        }
        _ => {
            // OCCT classifies the first sub-shape here and drops the answer.
            Ok(State::Unknown)
        }
    }
}

/// `BOPTools_AlgoTools::GetEdgeOff`.
pub fn get_edge_off(e1: &Edge, f2: &Face) -> Option<Edge> {
    let or1c = e1.as_shape().orientation().reverse();
    let mut exp = Explorer::find(f2.as_shape(), ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        let cur = exp.current();
        if cur.is_same(e1.as_shape()) && cur.orientation() == or1c {
            return cur.as_edge();
        }
        exp.next();
    }
    None
}

fn angle_with_ref(d1: &Dir, d2: &Dir, d_ref: &Dir) -> f64 {
    let mut cross = d1.xyz();
    cross.cross(d2.xyz());
    // Not the angle itself, but it grows with it from 0 to PI. The modulus of the cross product is never negative, so
    // the other branch of the C++ is dead.
    let beta = 0.5 * std::f64::consts::PI * (1.0 - d1.dot(d2));
    if cross.dot(d_ref.xyz()) < 0.0 {
        -beta
    } else {
        beta
    }
}

/// `MinStep3D`: how far from the edge the directions into the faces are measured, and whether a face is too small for it.
fn min_step_3d(e1: &Edge, f1: &Face, lcs: &[(Edge, Face)], p: &Pnt, ctx: &mut Context) -> Result<(f64, bool)> {
    let tol_e = brep_tool::tolerance_edge(e1);
    let mut dt_max = -1.0_f64;
    let mut dt_min = 5.0e-6_f64;
    let faces: Vec<&Face> = lcs.iter().map(|(_, f)| f).chain([f1]).collect();
    for f in &faces {
        let dt = 2.0 * (tol_e + brep_tool::tolerance_face(f));
        if dt > dt_max {
            dt_max = dt;
        }
        let bas = ctx.surface_adaptor(f)?;
        let mut r = 0.0;
        match bas.get_type() {
            SurfaceType::Cylinder => r = bas.cylinder()?.radius(),
            SurfaceType::Cone => r = Lin::new(*bas.cone()?.axis()).distance(p),
            SurfaceType::Sphere => {
                dt_min = dt_min.max(5.0e-4);
                r = bas.sphere()?.radius();
            }
            SurfaceType::Torus => r = bas.torus()?.major_radius(),
            // Planes too.
            _ => dt_min = dt_min.max(5.0e-4),
        }
        if r > 100.0 {
            let d = 10.0 * precision::p_confusion();
            dt_min = dt_min.max((d * d + 2.0 * d * r).sqrt());
        }
    }
    if dt_max < dt_min {
        dt_max = dt_min;
    }
    for f in &faces {
        let (umin, umax, vmin, vmax) = ctx.uv_bounds(f)?;
        let bas = ctx.surface_adaptor(f)?;
        let (du, dv) = (umax - umin, vmax - vmin);
        if (du > 0.0 && 2.0 * bas.u_resolution(dt_max) > du) || (dv > 0.0 && 2.0 * bas.v_resolution(dt_max) > dv) {
            return Ok((dt_max, true));
        }
    }
    Ok((dt_max, false))
}

/// The nearest point of the plane, as GeomAPI_ProjectPointOnSurf finds it.
fn project_onto_plane(p: &Pnt, plane: &Pln) -> Result<Pnt> {
    let mut ext = ExtPElS::new();
    ext.perform_plane(p, plane, precision::confusion());
    Ok(ext.point(1)?.value())
}

/// gp_Dir::Crossed without the check for parallel directions.
fn crossed(a: &Dir, b: &Dir) -> Dir {
    let mut c = a.xyz();
    c.cross(b.xyz());
    Dir::from_xyz_unchecked(c.divided(c.modulus()))
}

/// `GetFaceDir`: the normal of the face at a point of its edge, the direction from there into the face, and whether that
/// direction was found with certainty.
#[allow(clippy::too_many_arguments)]
fn get_face_dir(
    e: &Edge,
    f: &Face,
    p: &Pnt,
    t: f64,
    d_tgt: &Dir,
    small_faces: bool,
    plane: &Pln,
    dt: f64,
    ctx: &mut Context,
) -> Result<(Dir, Dir, bool)> {
    let mut dn = AlgoTools3D::get_normal_to_face_on_edge_at(e, f, t, ctx)?;
    if f.as_shape().orientation() == Orientation::Reversed {
        dn.reverse();
    }
    let mut db = crossed(&dn, d_tgt);
    if !small_faces && find_point_in_face(f, p, &mut db, plane, dt, brep_tool::tolerance_edge(e), ctx)? {
        return Ok((dn, db, true));
    }
    let (near, normal, found) = AlgoTools3D::approx_normal_to_face_on_edge(e, f, t, dt, ctx)?;
    let on_plane = project_onto_plane(&near.unwrap_or_default(), plane)?;
    let db = Dir::from_xyz_no_check(Vec3::from_points(p, &on_plane).xyz());
    Ok((normal.unwrap_or(dn), db, found))
}

/// `FindPointInFace`: turns `db` until it points to a point that lies on the face, `dt` away from `p`. All happens in the
/// plane across the edge.
fn find_point_in_face(
    f: &Face,
    p: &Pnt,
    db: &mut Dir,
    plane: &Pln,
    dt: f64,
    tol_e: f64,
    ctx: &mut Context,
) -> Result<bool> {
    let pm = p.xyz().modulus();
    let d_tol = if pm > 1000.0 { 5.0e-16 * pm } else { precision::angular() };
    let Some((_, _, _, near)) = ctx.project_point_on_face(p, f)? else { return Ok(false) };
    let ps = project_onto_plane(&near, plane)?;
    let ps = Pnt::from_xyz(ps.xyz() + db.xyz() * (2.0 * tol_e));
    let Some((_, _, _, near)) = ctx.project_point_on_face(&ps, f)? else { return Ok(false) };
    let ps = project_onto_plane(&near, plane)?;

    let mut iterations = 15;
    loop {
        occt_parallel::tick();
        let p1 = Pnt::from_xyz(ps.xyz() + db.xyz() * dt);
        let Some((_, _, dist, near)) = ctx.project_point_on_face(&p1, f)? else { return Ok(false) };
        let v = Vec3::from_points(&ps, &project_onto_plane(&near, plane)?);
        if v.square_magnitude() < precision::square_confusion() {
            return Ok(false);
        }
        *db = Dir::from_xyz_no_check(v.xyz());
        if dist > d_tol {
            iterations -= 1;
            if iterations > 0 {
                continue;
            }
        }
        return Ok(dist < d_tol);
    }
}

/// `BOPTools_AlgoTools::GetFaceOff`: the face of `lcs` that comes first when one turns around the edge from the inside of
/// `f1`, and whether the answer is certain.
pub fn get_face_off(e1: &Edge, f1: &Face, lcs: &[(Edge, Face)], ctx: &mut Context) -> Result<(bool, Option<Face>)> {
    face_off_and_angles(e1, f1, lcs, ctx).map(|(certain, off, _)| (certain, off))
}

/// The same with the angles from the first face to each of the others, from 0 to a whole turn.
fn face_off_and_angles(e1: &Edge, f1: &Face, lcs: &[(Edge, Face)], ctx: &mut Context) -> Result<(bool, Option<Face>, Vec<f64>)> {
    let mut angles = Vec::with_capacity(lcs.len());
    let two_pi = std::f64::consts::PI + std::f64::consts::PI;
    let (Some(c3d), t1, t2) = brep_tool::curve_transformed(e1)? else {
        return Err(Error::InvalidInput("BOPTools_AlgoTools::GetFaceOff: edge without a curve"));
    };
    let t = AlgoTools2D::intermediate_point(t1, t2);
    let px = c3d.value(t)?;
    let d_tgt = Dir::from_xyz_no_check(AlgoTools2D::edge_tangent(e1, t)?.unwrap_or_default().xyz());
    let or1 = e1.as_shape().orientation();
    let plane = Pln::from_pnt_dir(px, d_tgt);

    let (dt, small_faces) = min_step_3d(e1, f1, lcs, &px, ctx)?;
    let (dn1, dbf, _) = get_face_dir(e1, f1, &px, t, &d_tgt, small_faces, &plane, dt, ctx)?;
    let dtf = crossed(&dn1, &dbf);

    let mut angle_min = 100.0_f64;
    let mut certain = true;
    let mut face_off = None;
    for (e2, f2) in lcs {
        let d_tgt2 = if e2.as_shape().orientation() == or1 { d_tgt } else { d_tgt.reversed() };
        let (_, dbf2, is_computed) = get_face_dir(e2, f2, &px, t, &d_tgt2, small_faces, &plane, dt, ctx)?;
        let mut angle = angle_with_ref(&dbf, &dbf2, &dtf);
        if angle.abs() < precision::angular() {
            if f2.as_shape().is_equal(f1.as_shape()) {
                angle = std::f64::consts::PI;
            } else if f2.as_shape().is_same(f1.as_shape()) || !is_computed {
                angle = two_pi;
            }
        }
        if angle.abs() < precision::confusion() || (angle - angle_min).abs() < precision::confusion() {
            certain = false;
        }
        if angle < 0.0 {
            angle += two_pi;
        }
        angles.push(angle);
        if angle < angle_min {
            angle_min = angle;
            face_off = Some(f2.clone());
        }
    }
    Ok((certain, face_off, angles))
}

/// `BOPTools_AlgoTools::AreFacesSameDomain`.
pub fn are_faces_same_domain(f1: &Face, f2: &Face, ctx: &mut Context, fuzz: f64) -> Result<bool> {
    let Some((p1, _)) = AlgoTools3D::point_in_face(f1, ctx)? else {
        return Ok(false);
    };
    Ok(ctx.is_valid_point_for_face(&p1, f2, tolerance_of_two(f1, f2, fuzz))?)
}

/// Not in OCCT, whose [`are_faces_same_domain`] asks one point: whether more points of the first face are on the second
/// one, for two faces with the same bounds. Two halves of balls that lie a hair beside each other have one line of bounds, and
/// come together near it. (Two planes with the bounds of one another are the same.)
pub(crate) fn are_faces_in_one_place(f1: &Face, f2: &Face, ctx: &mut Context, fuzz: f64) -> Result<bool> {
    if ctx.surface_adaptor(f1)?.get_type() == SurfaceType::Plane && ctx.surface_adaptor(f2)?.get_type() == SurfaceType::Plane {
        return Ok(true);
    }
    let tol = tolerance_of_two(f1, f2, fuzz);
    for p in AlgoTools3D::more_points_in_face(f1, ctx)? {
        if !ctx.is_valid_point_for_face(&p, f2, tol)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// How far a point of the first face may be off the second one, where both are one.
fn tolerance_of_two(f1: &Face, f2: &Face, fuzz: f64) -> f64 {
    let mut tol_e_max = -1.0_f64;
    let mut exp = Explorer::find(f1.as_shape(), ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        if let Some(e) = exp.current().as_edge() {
            if !brep_tool::degenerated(&e) {
                tol_e_max = tol_e_max.max(brep_tool::tolerance_edge(&e));
            }
        }
        exp.next();
    }
    brep_tool::tolerance_face(f1).max(tol_e_max) + brep_tool::tolerance_face(f2).max(tol_e_max) + fuzz.max(precision::confusion())
}

/// `BOPTools_AlgoTools::IsSplitToReverse` for faces.
pub fn is_split_to_reverse_face(f_sp: &Face, f_sr: &Face, ctx: &mut Context) -> (bool, i32) {
    let (s_sp, loc_sp) = brep_tool::surface(f_sp);
    let (s_sr, loc_sr) = brep_tool::surface(f_sr);
    if let (Some(a), Some(b)) = (&s_sp, &s_sr) {
        // Moved surfaces are copies in OCCT, never the same one.
        if std::sync::Arc::ptr_eq(a, b) && loc_sp.is_identity() && loc_sr.is_identity() {
            return (f_sp.as_shape().orientation() != f_sr.as_shape().orientation(), 0);
        }
    }
    let mut found = AlgoTools3D::point_in_face(f_sp, ctx).ok().flatten();
    let mut exp = Explorer::find(f_sp.as_shape(), ShapeEnum::Edge);
    while exp.more() && found.is_none() {
        occt_parallel::tick();
        if let Some(e) = exp.current().as_edge() {
            if !brep_tool::degenerated(&e) && !brep_tool::is_closed_on_face(&e, f_sp) {
                if let Ok(NearEdge::In(p2d, p)) = AlgoTools3D::point_near_edge(&e, f_sp, ctx) {
                    found = Some((p, p2d));
                }
            }
        }
        exp.next();
    }
    let Some((p, p2d)) = found else {
        return (false, 1);
    };
    let normal = |f: &Face, u: f64, v: f64| -> Option<Dir> {
        let s = brep_tool::surface_transformed(f).ok()??;
        let mut n = AlgoTools3D::get_normal_to_surface(&s, u, v)?;
        if f.as_shape().orientation() == Orientation::Reversed {
            n.reverse();
        }
        Some(n)
    };
    let Some(n_sp) = normal(f_sp, p2d.x(), p2d.y()) else {
        return (false, 2);
    };
    let Ok(Some((u, v, _, _))) = ctx.project_point_on_face(&p, f_sr) else {
        return (false, 3);
    };
    let Some(n_sr) = normal(f_sr, u, v) else {
        return (false, 4);
    };
    (n_sp.dot(&n_sr) < 0.0, 0)
}

/// `BOPTools_AlgoTools::IsSplitToReverse` dispatching on shape type.
pub fn is_split_to_reverse(sp: &Shape, sr: &Shape, ctx: &mut Context) -> (bool, i32) {
    match sp.shape_type() {
        ShapeEnum::Edge => {
            let (Some(esp), Some(esr)) = (sp.as_edge(), sr.as_edge()) else {
                return (false, 100);
            };
            BopdsAlgoTools::is_split_to_reverse_edge(&esp, &esr, ctx)
        }
        ShapeEnum::Face => {
            let (Some(fsp), Some(fsr)) = (sp.as_face(), sr.as_face()) else {
                return (false, 100);
            };
            is_split_to_reverse_face(&fsp, &fsr, ctx)
        }
        _ => (false, 100),
    }
}

/// `BOPTools_AlgoTools::IsSplitToReverseWithWarn`.
pub fn is_split_to_reverse_with_warn(
    split: &Shape,
    orig: &Shape,
    ctx: &mut Context,
    report: &mut BopReport,
) -> bool {
    let (rev, err) = is_split_to_reverse(split, orig, ctx);
    if err != 0 {
        let bb = BRepBuilder;
        let wc = bb.make_compound().into_shape();
        let _ = bb.add(&wc, split);
        let _ = bb.add(&wc, orig);
        report.add_warning_with_shape(BopAlertKind::UnableToOrientTheShape, wc);
    }
    rev
}

// ---------------------------------------------------------------------------
// IsInternalFace & BOPAlgo_Tools::ClassifyFaces / FillInternals
// ---------------------------------------------------------------------------

/// `BOPTools_AlgoTools::IsInternalFace(face, edge, f1, f2, ctx)`: whether the face lies between the two faces of a solid
/// that meet in the edge. `None` when that can not be told.
/// Whether the first of two angles about an edge is nearly none, or nearly the other one.
fn touches(angles: &[f64]) -> bool {
    let turn = 2.0 * std::f64::consts::PI;
    let near = |a: f64| (a / turn - (a / turn).round()).abs() * turn < LEAST_ANGLE;
    matches!(angles, [first, other] if near(*first) || near(first - other))
}

/// Below this angle between two faces at an edge a point inside the face is asked where it lies.
const LEAST_ANGLE: f64 = 1e-3;

fn is_internal_face_pair(face: &Face, edge: &Edge, f1: &Face, f2: &Face, ctx: &mut Context) -> Option<bool> {
    let mut e1 = BopdsAlgoTools::get_edge_on_face(edge, f1)?;
    let mut e2 = e1.clone();
    if e1.as_shape().orientation() == Orientation::Internal || f1.as_shape().is_equal(f2.as_shape()) {
        e1.set_orientation(Orientation::Forward);
        e2.set_orientation(Orientation::Reversed);
    } else {
        e2 = BopdsAlgoTools::get_edge_on_face(edge, f2)?;
    }
    let lcs = [(edge.clone(), face.clone()), (e2, f2.clone())];
    match face_off_and_angles(&e1, f1, &lcs, ctx) {
        // (Not in OCCT: where the face touches one of the two along the edge, rounding decides on which side of it it lies.)
        Ok((_, _, angles)) if touches(&angles) => None,
        Ok((true, off, _)) => Some(off.is_some_and(|off| face.as_shape().is_equal(off.as_shape()))),
        _ => None,
    }
}

/// `BOPTools_AlgoTools::IsInternalFace(face, solid, mef, tol, ctx)`; `mef` holds the faces of the solid by their edges.
pub fn is_internal_face(
    face: &Face,
    solid: &Solid,
    mef: &IndexedDataMap<ShapeKey, Vec<Shape>>,
    tol: f64,
    ctx: &mut Context,
) -> Result<bool> {
    let mut exp = Explorer::find(face.as_shape(), ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        let es = exp.current().clone();
        exp.next();
        let (Some(e), Some(lf)) = (es.as_edge(), mef.get(&ShapeKey(es.clone()))) else { continue };
        if es.orientation() == Orientation::Internal || brep_tool::degenerated(&e) {
            continue;
        }
        let answer = match &lf[..] {
            [f1] => {
                let Some(f1) = f1.as_face() else { continue };
                let on_face = BopdsAlgoTools::get_edge_on_face(&e, &f1);
                if on_face.is_none_or(|e1| e1.as_shape().orientation() != Orientation::Internal) {
                    continue;
                }
                let answer = is_internal_face_pair(face, &e, &f1, &f1, ctx);
                if answer.is_none() {
                    // No other edge is asked then.
                    break;
                }
                answer
            }
            [f1, f2] => {
                let (Some(f1), Some(f2)) = (f1.as_face(), f2.as_face()) else { continue };
                is_internal_face_pair(face, &e, &f1, &f2, ctx)
            }
            _ => None,
        };
        if let Some(inside) = answer {
            return Ok(inside);
        }
    }
    let mut bounds = IndexedSet::new();
    map_shapes_type(solid.as_shape(), ShapeEnum::Edge, &mut bounds);
    Ok(compute_state_face(face, solid, tol, &bounds, ctx)? == State::In)
}

/// `BOPAlgo_Tools::ClassifyFaces`: for every solid, the faces that lie inside it.
pub fn classify_faces(
    faces: &[Shape],
    solids: &[Shape],
    run_parallel: bool,
    ctx: &mut Context,
    shape_box_map: &HashMap<ShapeKey, BndBox>,
    solids_if: &HashMap<ShapeKey, Vec<Shape>>,
) -> Result<IndexedDataMap<ShapeKey, Vec<Shape>>> {
    let mut boxed: Vec<(Shape, BndBox)> = faces.iter().map(|f| (f.clone(), BndBox::new())).collect();
    let made = occt_parallel::map_mut(run_parallel, false, &mut boxed, &mut (), || (), |_, _, (f, b)| {
        if let Some(known) = shape_box_map.get(&ShapeKey(f.clone())) {
            *b = *known;
            return Ok(());
        }
        brep_bnd_lib::add(f, b, false)
    });
    made.into_iter().collect::<std::result::Result<(), _>>()?;
    let mut tree = BoxTree::with_capacity(faces.len());
    for (i, (_, bx)) in boxed.iter().enumerate() {
        tree.add_bnd(i as i32, bx)?;
    }
    tree.build();

    // The solids do not depend on each other. Each thread has its own context, as in BOPTools_Parallel.
    let mut tasks: Vec<Solid> = solids.iter().filter_map(ShapeExt::as_solid).collect();
    let long = !faces.iter().all(|f| f.as_face().is_some_and(|f| is_simple_face(&f)));
    let inside = occt_parallel::map_mut(run_parallel, long, &mut tasks, ctx, Context::new, |ctx, _, solid| {
        let key = ShapeKey(solid.as_shape().clone());
        let bx = match shape_box_map.get(&key) {
            Some(b) => *b,
            None => {
                let mut b = BndBox::new();
                brep_bnd_lib::add(solid.as_shape(), &mut b, false)?;
                if !b.is_whole() && BopdsAlgoTools::is_inverted_solid(solid)? {
                    b.set_whole();
                }
                b
            }
        };
        let own = solids_if.get(&key).map_or(&[][..], |v| &v[..]);
        faces_in_solid(solid, &bx, own, &boxed, &tree, ctx)
    });
    let mut in_parts: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
    for (solid, in_faces) in tasks.into_iter().zip(inside) {
        in_parts.add(ShapeKey(solid.into_shape()), in_faces?);
    }
    Ok(in_parts)
}

/// The edges of a face, by the wires.
fn edges_of_wires(f: &Shape) -> Vec<Shape> {
    let wires = f.children(true, true).into_iter().filter(|w| w.shape_type() == ShapeEnum::Wire);
    wires.flat_map(|w| w.children(true, true)).collect()
}

/// `BOPAlgo_FillIn3DParts::Perform`: the faces inside one solid. Faces that hang together without crossing the solid lie
/// all inside or all outside, so one of them is asked.
fn faces_in_solid(
    solid: &Solid,
    box_s: &BndBox,
    own_internal: &[Shape],
    boxed: &[(Shape, BndBox)],
    tree: &BoxTree,
    ctx: &mut Context,
) -> Result<Vec<Shape>> {
    let mut indices = tree.select(box_s)?;
    if indices.is_empty() {
        return Ok(Vec::new());
    }
    let mut own_edges: IndexedSet<ShapeKey> = IndexedSet::new();
    map_shapes_type(solid.as_shape(), ShapeEnum::Edge, &mut own_edges);
    let mut own_faces: IndexedSet<ShapeKey> = IndexedSet::new();
    map_shapes_type(solid.as_shape(), ShapeEnum::Face, &mut own_faces);
    let is_empty = own_faces.is_empty();
    for f in own_internal {
        own_faces.add(ShapeKey(f.clone()));
    }
    indices.retain(|&i| !own_faces.contains(&ShapeKey(boxed[i as usize].0.clone())));
    indices.sort_unstable();
    let candidates: Vec<&Shape> = indices.iter().map(|&i| &boxed[i as usize].0).collect();
    if is_empty {
        return Ok(candidates.into_iter().cloned().collect());
    }

    let mut faces_by_edge: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
    if candidates.len() > 1 {
        for f in &candidates {
            for e in edges_of_wires(f) {
                faces_by_edge.entry_or_default(ShapeKey(e)).push((*f).clone());
            }
        }
    }
    let mut faces_of_solid: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
    let mut done: HashSet<ShapeKey> = HashSet::new();
    let mut in_faces = Vec::new();
    for start in candidates {
        if !done.insert(ShapeKey(start.clone())) {
            continue;
        }
        // MakeConnexityBlock
        let mut block = vec![start.clone()];
        let mut to_classify: Option<Shape> = None;
        let mut i = 0;
        while !faces_by_edge.is_empty() && i < block.len() {
            occt_parallel::tick();
            let f = block[i].clone();
            i += 1;
            for e in edges_of_wires(&f) {
                let key = ShapeKey(e.clone());
                if own_edges.contains(&key) || e.as_edge().is_some_and(|e| brep_tool::degenerated(&e)) {
                    to_classify.get_or_insert_with(|| f.clone());
                    continue;
                }
                for next in faces_by_edge.get(&key).into_iter().flatten() {
                    if done.insert(ShapeKey(next.clone())) {
                        block.push(next.clone());
                    }
                }
            }
        }
        if !box_s.is_whole() && block.iter().any(|f| has_vertex_outside(f, box_s)) {
            continue;
        }
        if faces_of_solid.is_empty() {
            map_shapes_and_ancestors(solid.as_shape(), ShapeEnum::Edge, ShapeEnum::Face, &mut faces_of_solid);
        }
        let Some(asked) = to_classify.as_ref().unwrap_or(start).as_face() else { continue };
        if is_internal_face(&asked, solid, &faces_of_solid, precision::confusion(), ctx)? {
            in_faces.append(&mut block);
        }
    }
    Ok(in_faces)
}

fn has_vertex_outside(f: &Shape, bx: &BndBox) -> bool {
    let mut exp = Explorer::find(f, ShapeEnum::Vertex);
    while exp.more() {
        occt_parallel::tick();
        if let Some(v) = exp.current().as_vertex() {
            let mut b = BndBox::new();
            b.add_pnt(&brep_tool::pnt(&v));
            b.set_gap(brep_tool::tolerance_vertex(&v));
            if bx.is_out(&b) {
                return true;
            }
        }
        exp.next();
    }
    false
}

/// `BOPAlgo_Tools::FillInternals`.
pub fn fill_internals(
    solids: &[Shape],
    parts: &[Shape],
    images: &HashMap<ShapeKey, Vec<Shape>>,
    ctx: &mut Context,
) -> Result<()> {
    if solids.is_empty() || parts.is_empty() {
        return Ok(());
    }

    let mut ms_solids: IndexedSet<ShapeKey> = IndexedSet::new();
    for s in solids {
        if s.shape_type() == ShapeEnum::Solid {
            map_shapes_type(s, ShapeEnum::Vertex, &mut ms_solids);
            map_shapes_type(s, ShapeEnum::Edge, &mut ms_solids);
            map_shapes_type(s, ShapeEnum::Face, &mut ms_solids);
        }
    }

    let mut queue: Vec<Shape> = parts.to_vec();
    let mut l_parts: Vec<Shape> = Vec::new();
    let mut qi = 0;
    while qi < queue.len() {
        occt_parallel::tick();
        let part = queue[qi].clone();
        qi += 1;
        match part.shape_type() {
            ShapeEnum::Vertex | ShapeEnum::Edge | ShapeEnum::Face => {
                if let Some(im) = images.get(&ShapeKey(part.clone())) {
                    for p_im in im {
                        if !ms_solids.contains(&ShapeKey(p_im.clone())) {
                            l_parts.push(p_im.clone());
                        }
                    }
                } else if !ms_solids.contains(&ShapeKey(part.clone())) {
                    l_parts.push(part);
                }
            }
            _ => {
                let mut it = occt_topo::topods::Iterator::new(&part, true, true);
                while it.more() {
                    occt_parallel::tick();
                    queue.push(it.value().clone());
                    it.next();
                }
            }
        }
    }

    let bb = BRepBuilder;
    let mut in_faces_map: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
    for s in solids {
        let Some(sd) = s.as_solid() else {
            continue;
        };
        let mut remaining = Vec::with_capacity(l_parts.len());
        for part in l_parts.drain(..) {
            let state = compute_state_by_one_point(&part, &sd, precision::confusion(), ctx)?;
            if state == State::In {
                if part.shape_type() == ShapeEnum::Face {
                    in_faces_map.entry_or_default(ShapeKey(s.clone())).push(part);
                } else {
                    let _ = bb.add(s, &part.oriented_shape(Orientation::Internal));
                }
            } else {
                remaining.push(part);
            }
        }
        l_parts = remaining;
    }

    for i in 0..in_faces_map.len() {
        let Some((ShapeKey(sd), faces)) = in_faces_map.get_index(i) else { continue };
        let cf = bb.make_compound().into_shape();
        for f in faces {
            let _ = bb.add(&cf, f);
        }
        let blocks = make_connexity_blocks_compounds(&cf, ShapeEnum::Edge, ShapeEnum::Face);
        for cb in blocks {
            let sh = bb.make_shell().into_shape();
            let mut exp_f = Explorer::find(&cb, ShapeEnum::Face);
            while exp_f.more() {
                occt_parallel::tick();
                let _ = bb.add(&sh, &exp_f.current().oriented_shape(Orientation::Internal));
                exp_f.next();
            }
            let _ = bb.add(sd, &sh);
        }
    }
    Ok(())
}
