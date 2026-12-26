// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateFace`.

use super::translate_curve_bounded_surface::face_surface;
use super::translate_edge_loop::translate_edge_loop;
use super::translate_poly_loop::translate_poly_loop;
use super::translate_vertex_loop::translate_vertex_loop;
use super::turned_conic::{is_cut_by_reader, part_between_poles};
use super::{NmTool, Tool};
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::{Any, EntityClass, Grid, Handle, Ref, ToAny};
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom::is_valid_point;
use crate::transfer::{CurvedFace, TransientProcess};
use occt_brepbuilder2::brep_lib::{make_face, make_face_bounds};
use occt_geom::{GeomSurface, Surface};
use occt_gp::{precision, Dir, Pnt, Vec3};
use occt_shapeanalysis::prelude::as_e;
use occt_topo::poly::{HTriangulation, Triangulation};
use occt_topo::topods::Iterator as TIter;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Explorer, Face, Orientation, Shape, ShapeEnum};

/// `StepToTopoDS_TranslateFace::Init(StepShape_FaceSurface)`.
pub fn translate_face_surface(
    model: &StepModel,
    face: Ref<ss::FaceSurface>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    if let Some(found) = tool.find(face) {
        return Ok(Some(found.clone()));
    }
    let f = &model[face];
    let Some(step_surface) = f.face_geometry else {
        tp.add_fail(face, " Surface has not been created");
        return Ok(None);
    };
    if nm_tool.active {
        if let Some(found) = nm_tool.shapes.get(&step_surface.into()) {
            // The next shell sees it from the other side.
            return Ok(Some(found.reversed()));
        }
    }
    if model.is_kind(step_surface, sg::OffsetSurface::CLASS) {
        tp.add_warning(step_surface, " Type OffsetSurface is out of scope of AP 214");
    }
    let Some(surface) = face_surface(model, step_surface, tp, factors)? else {
        tp.add_fail(step_surface, " Surface has not been created");
        return Ok(None);
    };
    // A torus with a negative radius is seen from the other side.
    let face_sense = f.same_sense != tp.sides.turned.contains(&face);
    let same_sense = face_sense != is_reversed(model, step_surface);
    tool.surfaces.add(surface.continuity());
    let b = Builder;
    let mut made = b.make_face(Some(surface.clone()), precision::confusion());
    let orientation = |forward: bool| if forward { Orientation::Forward } else { Orientation::Reversed };

    let mut is_whole = false;
    for bound in f.bounds.iter().copied().flatten() {
        let Some(lp) = model[bound].bound else { continue };
        if let Some(vertex_loop) = model.cast::<ss::VertexLoop>(lp) {
            // A single vertex as the only bound: the whole surface.
            is_whole = f.bounds.len() == 1 && matches!(*surface, Surface::Sphere(_) | Surface::BSpline(_) | Surface::Revolution(_));
            if is_whole {
                let part = if tp.sides.by_sectors.contains(&face) { part_between_poles(&surface, face_sense, preci) } else { None };
                let natural = match part {
                    Some((v1, v2)) => {
                        let (u1, u2, _, _) = surface.bounds();
                        make_face_bounds(&surface, u1, u2, v1, v2, preci)?
                    }
                    None => make_face(&surface, preci)?,
                };
                for wire in TIter::of(natural.face_result()?) {
                    b.add(&made, &wire)?;
                }
                continue;
            }
            if matches!(*surface, Surface::Torus(_)) {
                continue;
            }
            if matches!(*surface, Surface::Plane(_)) {
                tp.add_warning(vertex_loop, "VertexLoop on plane is ignored");
                continue;
            }
            match translate_vertex_loop(model, vertex_loop, tool, nm_tool, tp, factors)? {
                Some(wire) => b.add(&made, &wire)?,
                None => tp.add_warning(vertex_loop, " a VertexLoop not mapped to TopoDS"),
            }
        } else if let Some(poly_loop) = model.cast::<ss::PolyLoop>(lp) {
            made.set_orientation(orientation(face_sense));
            match translate_poly_loop(model, poly_loop, tool, &surface, &made, tp, preci, factors)? {
                Some(wire) => b.add(&made, &wire.oriented(orientation(model[bound].orientation)))?,
                None => tp.add_warning(poly_loop, " a PolyLoop not mapped to TopoDS"),
            }
        } else if model.is_kind(lp, ss::EdgeLoop::CLASS) {
            let wire = translate_edge_loop(
                model, bound, &made, &surface, step_surface, same_sense, tool, nm_tool, tp, preci, factors,
            )?;
            let bound_sense = model[bound].orientation != tp.sides.with_turned_border.contains(&face);
            match wire {
                // In the file the wire goes round the surface, here round the face.
                Some(wire) => b.add(&made, &wire.oriented(orientation(bound_sense == same_sense)))?,
                None => {
                    tp.add_fail(lp, " EdgeLoop not mapped to TopoDS");
                    if model.is_kind(bound, ss::FaceOuterBound::CLASS) {
                        tp.add_warning(face, "No Outer Bound : Face not done");
                    }
                }
            }
        } else {
            tp.add_fail(lp, " Type of loop not yet implemented");
        }
    }
    made.set_orientation(orientation(face_sense));
    if !matches!(*surface, Surface::Plane(_) | Surface::Cylinder(_)) {
        let is_half_unknown = is_cut_by_reader(model, step_surface, &surface) && !has_curves_on_surface(&made);
        tp.sides.faces.push(CurvedFace { entity: face, face: made.clone(), is_half_unknown, is_whole });
    }
    tool.bind(face, &made, tp)?;
    if nm_tool.active {
        nm_tool.shapes.insert(step_surface.into(), made.as_shape().clone());
    }
    Ok(Some(made.into_shape()))
}

/// Whether every edge of a face has kept a curve on its surface. Those that the file has are not all kept (`CheckPCurves`).
fn has_curves_on_surface(face: &Face) -> bool {
    Explorer::find(face, ShapeEnum::Edge).all(|e| bt::curve_on_surface(&as_e(&e), face).0.is_some())
}

/// `StepToTopoDS_TranslateFace::Init(StepVisual_TessellatedFace)`: gives the face it belongs to its triangulation, or makes
/// one that has nothing else. With the face: whether it has a surface that could be read (`theHasGeom`).
pub fn translate_tessellated_face(
    model: &StepModel,
    face: Ref<sv::TessellatedFace>,
    nm_tool: &mut NmTool,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    let linked = model.cast::<ss::Face>(model[face].geometric_link).and_then(|f| own_shape(tp, f, ShapeEnum::Face));
    let has_geom = linked.is_some();
    let made = match linked {
        Some(linked) => {
            let linked = Face::from_shape_unchecked(linked);
            if only_without_brep && occt_topo::brep::tool::surface(&linked).0.is_some() {
                return Ok((None, true));
            }
            linked
        }
        None => Builder.make_face_empty(),
    };
    let mesh = tessellated(model, face.into(), &[sv::TriangulatedFace::CLASS, sv::ComplexTriangulatedFace::CLASS], tp, factors);
    let Some(mesh) = mesh else { return Ok((None, has_geom)) };
    Builder.update_face_triangulation(&made, Some(HTriangulation::new(mesh)), true)?;
    let made = made.into_shape();
    if nm_tool.active {
        nm_tool.shapes.insert(face.into(), made.clone());
    }
    tp.set_shape_result(face, &made)?;
    Ok((Some(made), has_geom))
}

/// `StepToTopoDS_TranslateFace::Init(StepVisual_TessellatedSurfaceSet)`.
pub fn translate_tessellated_surface_set(
    model: &StepModel,
    set: Ref<sv::TessellatedSurfaceSet>,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let classes = [sv::TriangulatedSurfaceSet::CLASS, sv::ComplexTriangulatedSurfaceSet::CLASS];
    let Some(mesh) = tessellated(model, set.into(), &classes, tp, factors) else { return Ok(None) };
    let made = Builder.make_face_empty();
    Builder.update_face_triangulation(&made, Some(HTriangulation::new(mesh)), true)?;
    let made = made.into_shape();
    if nm_tool.active {
        nm_tool.shapes.insert(set.into(), made.clone());
    }
    Ok(Some(made))
}

/// The shape that an entity became, if it is of this kind (`TransferBRep_ShapeBinder::Face` and its sisters).
pub(super) fn own_shape(tp: &TransientProcess, entity: impl ToAny, kind: ShapeEnum) -> Option<Shape> {
    tp.find(entity)?.own_shape().filter(|s| !s.is_null() && s.shape_type() == kind).cloned()
}

/// The triangulation of an item of one of the classes, or a warning.
fn tessellated(
    model: &StepModel,
    item: Ref<sv::TessellatedItem>,
    classes: &[crate::entities::ClassId],
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Option<Triangulation> {
    if !classes.iter().any(|&c| model.is_kind(item, c)) {
        tp.add_warning(item, " Triangulated or ComplexTriangulated entity is supported only.");
        return None;
    }
    let mesh = create_mesh(model, item, factors);
    if mesh.is_none() {
        tp.add_warning(item, " Poly triangulation is not set to TopoDS face.");
    }
    mesh
}

/// What the classes of triangulated faces and surface sets have in common. `strips` and `fans` are only in the complex ones.
struct FaceElements<'a> {
    coordinates: Handle<sv::CoordinatesList>,
    normals: &'a Grid<f64>,
    /// The number of the point of each node. Empty: node by node.
    pn_indices: &'a [i32],
    triangles: Option<&'a Grid<i32>>,
    strips: &'a [Vec<i32>],
    fans: &'a [Vec<i32>],
}

/// `StepToTopoDS_TranslateFace.cxx GetSimpleFaceElements, GetComplexFaceElements`.
fn get_face_elements(model: &StepModel, item: Ref<Any>) -> Option<FaceElements<'_>> {
    let simple = |coordinates, normals, pn_indices, triangles| {
        Some(FaceElements { coordinates, normals, pn_indices, triangles: Some(triangles), strips: &[], fans: &[] })
    };
    if let Some(f) = model.get::<sv::TriangulatedFace>(item) {
        return simple(f.coordinates, &f.normals, &f.pnindex, &f.triangles);
    }
    if let Some(s) = model.get::<sv::TriangulatedSurfaceSet>(item) {
        return simple(s.coordinates, &s.normals, &s.pnindex, &s.triangles);
    }
    if let Some(f) = model.get::<sv::ComplexTriangulatedFace>(item) {
        return Some(FaceElements {
            coordinates: f.coordinates,
            normals: &f.normals,
            pn_indices: &f.pnindex,
            triangles: None,
            strips: &f.triangle_strips,
            fans: &f.triangle_fans,
        });
    }
    let s = model.get::<sv::ComplexTriangulatedSurfaceSet>(item)?;
    Some(FaceElements {
        coordinates: s.coordinates,
        normals: &s.normals,
        pn_indices: &s.pnindex,
        triangles: None,
        strips: &s.triangle_strips,
        fans: &s.triangle_fans,
    })
}

/// `StepToTopoDS_TranslateFace::createMesh`. `None`: a number stands for no point. OCCT only looks at those of strips and
/// fans, and keeps triangles without points.
fn create_mesh(model: &StepModel, item: Ref<sv::TessellatedItem>, factors: &StepFactors) -> Option<Triangulation> {
    let e = get_face_elements(model, item.any())?;
    let points = &model[e.coordinates?].points;
    let node = |p: &[f64; 3]| {
        let lf = factors.length_factor;
        Some(Pnt::new(lf * p[0], lf * p[1], lf * p[2])).filter(is_valid_point)
    };
    let at = |i: i32| usize::try_from(i).ok()?.checked_sub(1);
    let nodes: Vec<Pnt> = if e.pn_indices.is_empty() {
        points.iter().map(node).collect::<Option<_>>()?
    } else {
        e.pn_indices.iter().map(|&i| node(points.get(at(i)?)?)).collect::<Option<_>>()?
    };

    let mut triangles = Vec::new();
    let number = |i: i32| usize::try_from(i).ok().filter(|i| (1..=nodes.len()).contains(i));
    if let Some(all) = e.triangles.filter(|_| e.strips.is_empty() && e.fans.is_empty()) {
        for t in all.rows() {
            let [a, b, c, ..] = t[..] else { return None };
            triangles.push([number(a)?, number(b)?, number(c)?]);
        }
    }
    let mut add = |a: usize, b: usize, c: usize| {
        let (p, q, r) = (nodes[a - 1], nodes[b - 1], nodes[c - 1]);
        // One whose points lie on one another or in a line is no triangle.
        if p.is_equal(&q, 0.) || p.is_equal(&r, 0.) || q.is_equal(&r, 0.) {
            return;
        }
        let normal = Vec3::from_points(&p, &q).crossed(&Vec3::from_points(&p, &r));
        if normal.x() != 0. || normal.y() != 0. || normal.z() != 0. {
            triangles.push([a, b, c]);
        }
    };
    let numbers = |list: &[i32]| list.iter().map(|&i| number(i)).collect::<Option<Vec<usize>>>();
    let strips = e.strips.iter().map(|s| numbers(s)).collect::<Option<Vec<_>>>()?;
    let fans = e.fans.iter().map(|s| numbers(s)).collect::<Option<Vec<_>>>()?;
    for strip in &strips {
        for (i, w) in strip.windows(3).enumerate() {
            if i % 2 == 1 {
                add(w[1], w[0], w[2]);
            } else {
                add(w[0], w[1], w[2]);
            }
        }
    }
    for fan in &fans {
        for w in fan.windows(2).skip(1) {
            add(fan[0], w[0], w[1]);
        }
    }

    let mut mesh = Triangulation::from_nodes(nodes, triangles);
    let nb_normals = e.normals.nb_rows();
    if nb_normals > 0 && (nb_normals == 1 || nb_normals == mesh.nb_nodes()) && e.normals.nb_columns() == 3 {
        mesh.add_normals();
        for i in 1..=mesh.nb_nodes() {
            let row = if nb_normals == 1 { 0 } else { i - 1 };
            let n = e.normals.rows().nth(row)?;
            // One without length stays zero.
            if let Ok(d) = Dir::new(n[0], n[1], n[2]) {
                mesh.set_normal(i, &d).ok()?;
            }
        }
    }
    Some(mesh)
}

/// `StepToTopoDS_TranslateFace.cxx isReversed`: a torus with a negative radius, or a part of one.
fn is_reversed(model: &StepModel, surface: Ref<sg::Surface>) -> bool {
    let mut at = surface;
    // A surface that could be made is no endless chain.
    while let Some(basis) = model.get::<sg::RectangularTrimmedSurface>(at).and_then(|t| t.basis_surface) {
        occt_parallel::tick();
        at = basis;
    }
    model.get::<sg::ToroidalSurface>(at).is_some_and(|t| t.major_radius < 0.)
}
