// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_Evolved: a profile led along the wires of a planar face at a fixed distance, with round corners. The parts
//! of the profile on each side of the spine are made one by one: tubes along the edges of the spine and revolutions
//! about its corners, cut at the bisectors.

mod multi_line;
mod trim_surface_tool;

use std::f64::consts::PI;
use std::sync::Arc;

use occt_bnd::geom_bnd_lib2d::add_curve2d;
use occt_bnd::BndBox2d;
use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepalgo::face_restrictor::FaceRestrictor;
use occt_brepalgo::loop_::Loop;
use occt_brepbuilder::make_edge::{MakeEdge, MakeVertex};
use occt_brepbuilder::make_face::MakeFace;
use occt_brepbuilder::make_wire::{MakeWire, WireError};
use occt_brepbuilder::{brep_lib::update_tolerances, tools};
use occt_brepbuilder2::brep_lib::build_curves3d;
use occt_brepbuilder2::brep_lib::same_parameter::same_parameter_edge;
use occt_brepbuilder2::find_surface::{make_face_wire, FindSurface};
use occt_brepbuilder2::modifier::{Modifier, TrsfModification};
use occt_extrema2::ext_cc2d::ExtremaCurveCurve2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{Curve, CurveType, Geom2dAdaptorCurve, GeomCurve, HSurface, Plane, Surface};
use occt_gp::{gp, precision, Ax1, Ax3, Dir, Dir2d, Pln, Pnt, Pnt2d, Trsf, Vec3};
use occt_int2d::GInter;
use occt_mat2d::brep_mat2d::{BisectingLocus, Explorer as MatExplorer, LinkTopoBilo};
use occt_mat2d::mat::{NodeId, Side as MatSide};
use occt_mat2d::mat2d::cut_curve;
use occt_mat2d::{JoinType, Rules};
use occt_prim::prism::Prism;
use occt_prim::revol::Revol;
use occt_projapprox::geom_proj_lib::project_on_plane;
use occt_sewing::Quilt;
use occt_topo::brep::{tool, Continuity};
use occt_topo::top_exp::{vertices, wire_vertices};
use occt_topo::top_tools::{IndexedDataMapOfShape, MapOfShape};
use occt_topo::{topods, Builder, Edge, Explorer, Face, Location, Orientation, Shape, ShapeEnum, Vertex, Wire};

use crate::helpers::{bind, children, orient_closed_solid_shell, point, vertex_tolerance};
use crate::offset_ancestors::OffsetAncestors;
use crate::offset_wire::OffsetWire;
use crate::pipe::Pipe;
use crate::trim_edge_tool::simple_expression;
use crate::{Error, Result};

use multi_line::{on_plane, placed_curve};
use trim_surface_tool::{Crossing, TrimSurfaceTool};

/// BRepFill_Confusion()
const CONFUSION: f64 = 1.0e-6;
const NOT_FOUND: Error = Error::NoSuchObject("NCollection_DataMap::Find");

/// What is made from each part of the profile.
type OfProfile = IndexedDataMapOfShape<Vec<Shape>>;
/// The same for each part of the spine.
type Generated = IndexedDataMapOfShape<OfProfile>;
/// The shape that each part of a cut wire comes from.
type Origins = IndexedDataMapOfShape<Shape>;

fn found<'a>(map: &'a Generated, spine: &Shape, profile: &Shape) -> Result<&'a Vec<Shape>> {
    map.seek(spine).and_then(|m| m.seek(profile)).ok_or(NOT_FOUND)
}

fn found_mut<'a>(map: &'a mut Generated, spine: &Shape, profile: &Shape) -> Result<&'a mut Vec<Shape>> {
    map.change_seek(spine).and_then(|m| m.change_seek(profile)).ok_or(NOT_FOUND)
}

/// The list of a part of the spine and a part of the profile, made when it is not there.
fn listed<'a>(map: &'a mut Generated, spine: &Shape, profile: &Shape) -> &'a mut Vec<Shape> {
    let i = map.find_index(spine);
    let i = if i == 0 { map.add(spine, OfProfile::new()) } else { i };
    let of = map.change_from_index(i);
    let i = of.find_index(profile);
    let i = if i == 0 { of.add(profile, Vec::new()) } else { i };
    of.change_from_index(i)
}

fn first(l: &[Shape]) -> Result<&Shape> {
    l.first().ok_or(Error::NoSuchObject("NCollection_List::First"))
}

/// The vertices of the edge in its own direction.
fn edge_vertices(e: &Edge) -> (Vertex, Vertex) {
    let (v1, v2) = vertices(e, false);
    if e.orientation() == Orientation::Reversed {
        (v2, v1)
    } else {
        (v1, v2)
    }
}

/// The edges of a wire in the order of BRepTools_WireExplorer.
fn walk(w: &Wire) -> Result<Vec<Edge>> {
    let mut e = WireExplorer::new(w)?;
    let mut edges = Vec::new();
    while e.more() {
        occt_parallel::tick();
        edges.push(e.current().clone());
        e.next()?;
    }
    Ok(edges)
}

fn distance_to_oz(v: &Vertex) -> Result<f64> {
    Ok(point(v)?.y().abs())
}

fn altitude(v: &Vertex) -> Result<f64> {
    Ok(point(v)?.z())
}

fn is_line(e: &Edge) -> bool {
    matches!(tool::curve(e).0.as_deref(), Some(Curve::Line(_)))
}

fn is_vertical(e: &Edge) -> Result<bool> {
    let (v1, v2) = vertices(e, false);
    Ok((point(&v1)?.y() - point(&v2)?.y()).abs() < CONFUSION && is_line(e))
}

fn is_planar(e: &Edge) -> Result<bool> {
    let (v1, v2) = vertices(e, false);
    Ok((point(&v1)?.z() - point(&v2)?.z()).abs() < CONFUSION && is_line(e))
}

/// The way in which a part of the profile makes its faces.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Other,
    Planar,
    Vertical,
}

/// Side: whether a part of the profile lies left of the spine, and its kind. Its first edge tells both.
fn side(profile: &Wire) -> Result<(bool, Kind)> {
    let e = Explorer::find(profile, ShapeEnum::Edge).find(|_| true).ok_or(Error::NoSuchObject("TopExp_Explorer::Current"))?;
    let e = Edge::from_shape_unchecked(e);
    let (v1, v2) = vertices(&e, false);
    let left = !(point(&v1)?.y() < -CONFUSION || point(&v2)?.y() < -CONFUSION);
    let kind = if is_vertical(&e)? {
        Kind::Vertical
    } else if is_planar(&e)? {
        Kind::Planar
    } else {
        Kind::Other
    };
    Ok((left, kind))
}

/// BRepTools::OriEdgeInFace
fn ori_edge_in_face(e: &Shape, f: &Face) -> Result<Orientation> {
    Explorer::find(&f.oriented(Orientation::Forward), ShapeEnum::Edge)
        .find(|x| x.is_same(e))
        .map(|x| x.orientation())
        .ok_or(Error::Construction("BRepTools::OriEdgeInFace"))
}

/// The direction in which an edge leaves its start.
fn start_direction(e: &Edge) -> Result<Vec3> {
    let c = BRepAdaptorCurve::new(e)?;
    Ok(if e.orientation() == Orientation::Forward { c.d1(c.first_parameter())?.d1 } else { -c.d1(c.last_parameter())?.d1 })
}

/// IsInversed: whether the edges on both borders of a tube run against the edge of the spine.
fn is_inversed(s: &Shape, borders: [&Edge; 2]) -> Result<[bool; 2]> {
    if s.shape_type() != ShapeEnum::Edge {
        return Ok([false; 2]);
    }
    let along = start_direction(&topods::edge(s)?)?;
    let against = |e: &Edge| Ok::<bool, Error>(tool::degenerated(e) || along.dot(&start_direction(e)?) < 0.);
    Ok([against(borders[0])?, against(borders[1])?])
}

/// ConcaveSide: whether the tube lies on the inner side of a circle of the spine, where it may close.
fn concave_side(s: &Shape, f: &Face) -> Result<bool> {
    if s.shape_type() != ShapeEnum::Edge {
        return Ok(false);
    }
    let e = topods::edge(s)?;
    let (c, first, last, _) = tool::curve_on_surface(&e, f);
    let ac = Geom2dAdaptorCurve::with_bounds(&c.ok_or(Error::NullObject("BRep_Tool::CurveOnSurface"))?, first, last)?;
    if ac.get_type() != CurveType::Circle {
        return Ok(false);
    }
    Ok(ac.circle()?.is_direct() != (s.orientation() == Orientation::Reversed))
}

/// Where a distance lies between the distances of the ends of an edge of the profile (PosOnFace).
#[derive(Clone, Copy, PartialEq)]
enum Position {
    Out,
    First,
    Inside,
    Last,
}

fn position(d: f64, first: f64, last: f64) -> Position {
    if (d - first).abs() <= CONFUSION {
        return Position::First;
    }
    if (d - last).abs() <= CONFUSION {
        return Position::Last;
    }
    let (low, high) = if first < last { (first, last) } else { (last, first) };
    if d > low + CONFUSION && d < high - CONFUSION {
        Position::Inside
    } else {
        Position::Out
    }
}

/// DoubleOrNotInFace: whether no edge ends in the vertex, or more than one.
fn double_or_not_in_face(edges: &[Shape], v: &Shape) -> bool {
    let mut seen = 0;
    for e in edges {
        let (v1, v2) = vertices(&Edge::from_shape_unchecked(e.clone()), false);
        seen += i32::from(v1.is_same(v)) + i32::from(v2.is_same(v));
    }
    seen != 1
}

/// Compare: the orientation in which the second edge runs like the first.
fn compare(e1: &Edge, e2: &Edge) -> Result<Orientation> {
    let p1 = point(&vertices(e1, false).0)?;
    let (v1, v2) = vertices(e2, false);
    Ok(if p1.distance(&point(&v2)?) < p1.distance(&point(&v1)?) { Orientation::Reversed } else { Orientation::Forward })
}

/// Relative: whether both wires have an edge at the vertex.
fn is_common(w1: &Wire, w2: &Wire, v: &Shape) -> bool {
    let has = |w: &Wire| {
        Explorer::find(w, ShapeEnum::Edge).any(|e| {
            let (v1, v2) = vertices(&Edge::from_shape_unchecked(e), false);
            v1.is_same(v) || v2.is_same(v)
        })
    };
    has(w1) && has(w2)
}

/// CutEdgeProf: an edge of the profile laid into the plane and cut where its distance to the axis is extreme and
/// where it crosses the axis.
fn cut_edge_prof(e: &Edge, plane: &HSurface, axis: &HCurve2d, moved: &mut Origins) -> Result<Vec<Edge>> {
    let Surface::Plane(pl) = &**plane else {
        return Err(Error::NullObject("BRepFill_Evolved: not a plane"));
    };
    let c = project_on_plane(&placed_curve(e)?, pl.position(), pl.position().direction(), false)?.ok_or(Error::NullObject("GeomProjLib::ProjectOnPlane"))?;
    let c2d = on_plane(&c, plane)?;
    let (f, l) = (c2d.first_parameter(), c2d.last_parameter());

    let mut cuts = Vec::new();
    let ac = Geom2dAdaptorCurve::new(&c2d)?;
    let mut b = BndBox2d::new();
    add_curve2d(&ac, CONFUSION, &mut b)?;
    let (_, u1, _, u2) = b.get().map_err(|_| Error::Failure("Bnd_Box2d::Get: void box"))?;
    if u1 != u2 {
        let extrema = ExtremaCurveCurve2d::new(axis, &c2d, u1 - 1., u2 + 1., f, l)?;
        for i in 1..=extrema.nb_extrema() {
            cuts.push(extrema.parameters(i)?.1);
        }
    }
    let mut inter = GInter::new();
    inter.perform(&Geom2dAdaptorCurve::new(axis)?, &ac, 0., precision::intersection())?;
    cuts.extend(inter.points().iter().map(|p| p.param_on_second()));
    cuts.sort_by(f64::total_cmp);

    let (ref_first, ref_last) = vertices(e, false);
    let mut projected = |v: &Vertex, u: f64| -> Result<Vertex> {
        if let Some(there) = moved.seek(v) {
            return Ok(topods::vertex(there)?);
        }
        let new = Builder.make_vertex(&c.d0(u)?, vertex_tolerance(v)?);
        moved.add(v, new.as_shape().clone());
        Ok(new)
    };
    let mut vf = projected(&ref_first, f)?;
    let vl = projected(&ref_last, l)?;
    let mut edges = Vec::new();
    let mut before = f;
    for u in cuts {
        if (u - before).abs() > CONFUSION && (u - l).abs() > CONFUSION {
            let v = MakeVertex::new(&c.d0(u)?);
            edges.push(MakeEdge::curve_vertices(&c, &vf, &v)?.edge()?.oriented(e.orientation()));
            before = u;
            vf = v;
        }
    }
    edges.push(MakeEdge::curve_vertices(&c, &vf, &vl)?.edge()?.oriented(e.orientation()));
    if e.orientation() != Orientation::Forward {
        edges.reverse();
    }
    Ok(edges)
}

/// CutEdge: an edge of the spine cut at its points of inflexion and where its curvature is extreme; a closed circle
/// in three parts. Empty when it stays whole.
fn cut_edge(e: &Edge, f: &Face) -> Result<Vec<Edge>> {
    let (v1, v2) = vertices(e, false);
    let (c, first, last, _) = tool::curve_on_surface(e, f);
    let ct = TrimmedCurve2d::with_defaults(c.ok_or(Error::NullObject("BRep_Tool::CurveOnSurface"))?, first, last)?;
    let vertex = |p: Pnt2d| MakeVertex::new(&Pnt::new(p.x(), p.y(), 0.));
    let part = |from: Shape, to: Shape, a: f64, b: f64| -> Result<Edge> {
        let mut new = e.empty_copied();
        new.set_orientation(Orientation::Forward);
        Builder.add(&new, &from)?;
        Builder.add(&new, &to)?;
        Builder.range(&new, a, b, false)?;
        Ok(new.oriented(e.orientation()))
    };
    if matches!(&**ct.basis_curve(), Curve2d::Circle(_)) && tool::is_closed(e) {
        let m1 = (2. * first + last) / 3.;
        let m2 = (first + 2. * last) / 3.;
        let vl1 = vertex(ct.d0(m1)?);
        let vl2 = vertex(ct.d0(m2)?);
        let (forward, reversed) = (Orientation::Forward, Orientation::Reversed);
        return Ok(vec![
            part(v1.into_shape(), vl1.oriented(reversed).into_shape(), first, m1)?,
            part(vl1.oriented(forward).into_shape(), vl2.oriented(reversed).into_shape(), m1, m2)?,
            part(vl2.oriented(forward).into_shape(), v2.into_shape(), m2, last)?,
        ]);
    }
    let parts = cut_curve(&Arc::new(Curve2d::Trimmed(ct)))?;
    let mut cuts = Vec::new();
    let mut from = v1;
    for (i, c) in parts.iter().enumerate() {
        let to = if i + 1 == parts.len() { v2.clone() } else { vertex(c.d0(c.last_parameter())?) };
        cuts.push(part(
            from.oriented(Orientation::Forward).into_shape(),
            to.oriented(Orientation::Reversed).into_shape(),
            c.first_parameter(),
            c.last_parameter(),
        )?);
        from = to;
    }
    Ok(cuts)
}

/// PutProfilAt: the profile upright at the start or at the end of an edge of the spine.
fn put_profile_at(profile: &Wire, axe_ref: &Ax3, e: &Edge, f: &Face, at_start: bool) -> Result<Wire> {
    let (c, first, last, _) = tool::curve_on_surface(e, f);
    let c = c.ok_or(Error::Construction("ConstructionError in PutProfilAt"))?;
    let reversed = e.orientation() == Orientation::Reversed;
    let d = c.d1(if reversed == at_start { last } else { first })?;
    let v = if reversed { -d.d1 } else { d.d1 };
    let ax = Ax3::new(Pnt::new(d.p.x(), d.p.y(), 0.), Dir::DZ, Dir::from_vec(Vec3::new(v.x(), v.y(), 0.))?)?;
    let mut t = Trsf::new();
    t.set_transformation(&ax, axe_ref);
    Ok(profile.moved(&Location::new(&t)))
}

/// TrimEdge: the parts of an edge between the vertices that lie on it.
fn trim_edge(edge: &Edge, control: &[Shape], vertices_on: &mut Vec<Shape>, params: &mut Vec<f64>) -> Result<Vec<Shape>> {
    let mut on: Vec<(f64, Shape)> = params.iter().copied().zip(vertices_on.iter().cloned()).collect();
    on.sort_by(|a, b| a.0.total_cmp(&b.0));
    if !tool::degenerated(edge) {
        on.retain(|(_, v)| !double_or_not_in_face(control, v));
        // Of two vertices that are one, the second goes, and the first too when it is not the end of one edge.
        let mut k = 0;
        while k + 1 < on.len() {
            occt_parallel::tick();
            if on[k].1.is_same(&on[k + 1].1) {
                on.remove(k + 1);
                if double_or_not_in_face(control, &on[k].1) {
                    on.remove(k);
                }
            } else {
                k += 1;
            }
        }
    }
    let mut parts = Vec::new();
    for pair in on.chunks_exact(2) {
        let new = edge.empty_copied();
        let (start, end) = if new.orientation() == Orientation::Reversed {
            (Orientation::Reversed, Orientation::Forward)
        } else {
            (Orientation::Forward, Orientation::Reversed)
        };
        Builder.add(&new, &pair[0].1.oriented(start))?;
        Builder.add(&new, &pair[1].1.oriented(end))?;
        Builder.range(&new, pair[0].0, pair[1].0, false)?;
        update_tolerances(&new, false)?;
        parts.push(new.into_shape());
    }
    // OCCT works on the lists themselves.
    (*params, *vertices_on) = on.into_iter().unzip();
    Ok(parts)
}

/// AddDegeneratedEdge: where the wire jumps on the face, a degenerated edge is missing.
fn add_degenerated_edge(f: &Face, w: &Wire) -> Result<()> {
    const TOL: f64 = 1.0e-4;
    let (s, _) = tool::surface(f);
    let s = s.ok_or(Error::NullObject("BRep_Tool::Surface"))?;
    let is_plane = |s: &Surface| matches!(s, Surface::Plane(_));
    if is_plane(&s) || matches!(&*s, Surface::RectangularTrimmed(t) if is_plane(t.basis_surface())) {
        return Ok(());
    }
    let insert = |from: Pnt2d, to: Pnt2d, v: &Vertex| -> Result<()> {
        let line: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(from, Dir2d::from_xy(to.xy() - from.xy())?)));
        let new = MakeEdge::pcurve(&line, &s)?.edge()?.clone();
        Builder.degenerated(&new, true)?;
        Builder.add(&new, &v.oriented(Orientation::Forward))?;
        Builder.add(&new, &v.oriented(Orientation::Reversed))?;
        Builder.range(&new, 0., from.distance(&to), false)?;
        Ok(Builder.add(w, &new)?)
    };
    // Each edge that is added closes one jump; the bound is there for a wire that never closes.
    for _ in 0..1000 {
        let mut start: Option<(Vertex, Pnt2d)> = None;
        let mut before = Pnt2d::default();
        let mut last = Vertex::default();
        let mut changed = false;
        let mut we = WireExplorer::with_face(w, f)?;
        while we.more() {
            occt_parallel::tick();
            let e = we.current().clone();
            let (v1, v2) = edge_vertices(&e);
            let (mut p1, mut p2) = tool::uv_points_face(&e, f);
            if e.orientation() == Orientation::Reversed {
                std::mem::swap(&mut p1, &mut p2);
            }
            if start.is_none() {
                start = Some((v1, p1));
            } else if !p1.is_equal(&before, TOL) {
                insert(before, p1, &v1)?;
                changed = true;
                break;
            }
            before = p2;
            last = v2;
            we.next()?;
        }
        if let (false, Some((vf, pf))) = (changed, &start) {
            if vf.is_same(&last) && !pf.is_equal(&before, TOL) {
                insert(before, *pf, vf)?;
                changed = true;
            }
        }
        if !changed {
            return Ok(());
        }
    }
    Err(Error::Failure("BRepFill_Evolved: a wire that does not close"))
}

/// TrimFace: the faces that the edges cut out of a face.
fn trim_face(face: &Face, mut edges: Vec<Shape>) -> Result<Vec<Shape>> {
    let mut faces = Vec::new();
    while !edges.is_empty() {
        occt_parallel::tick();
        let mut wire = MakeWire::from_edges(&[topods::edge(&edges.remove(0))?])?;
        let mut good = wire.wire()?.clone();
        let mut i = 0;
        while i < edges.len() {
            occt_parallel::tick();
            let e = topods::edge(&edges[i])?;
            if tool::degenerated(&e) {
                edges.remove(i);
                good = wire.wire()?.clone();
                i = 0;
                continue;
            }
            wire.add_edge(&e)?;
            if wire.error() == WireError::WireDone {
                edges.remove(i);
                good = wire.wire()?.clone();
                i = 0;
            } else {
                i += 1;
            }
        }
        let mut cut = face.empty_copied();
        cut.set_orientation(Orientation::Forward);
        tools::update(&cut);
        add_degenerated_edge(&cut, &good)?;
        Builder.add(&cut, &good)?;
        cut.set_orientation(face.orientation());
        faces.push(cut.into_shape());
    }
    Ok(faces)
}

/// A part of a bisector above the faces, with the vertices at its ends.
struct Interval {
    from: (f64, Shape),
    to: (f64, Shape),
}

/// ComputeIntervals: the parts of the bisector between its crossings with the edges that lie on the faces.
fn compute_intervals(
    on_first: (&[Shape], &[Crossing]),
    on_last: (&[Shape], &[Crossing]),
    trim: &TrimSurfaceTool,
    start: Option<&Vertex>,
    end: Option<&Vertex>,
) -> Result<Vec<Interval>> {
    let mut stops: Vec<(f64, Shape)> = Vec::new();
    if let Some(v) = start {
        stops.push((trim.bis.first_parameter(), v.as_shape().clone()));
    }
    let (mut i, mut j) = (0, 0);
    while i < on_first.0.len() || j < on_last.0.len() {
        occt_parallel::tick();
        // The nearer of the next crossings.
        if j >= on_last.0.len() || (i < on_first.0.len() && on_first.1[i].on_bisector < on_last.1[j].on_bisector) {
            stops.push((on_first.1[i].on_bisector, on_first.0[i].clone()));
            i += 1;
        } else {
            stops.push((on_last.1[j].on_bisector, on_last.0[j].clone()));
            j += 1;
        }
    }
    if let Some(v) = end {
        stops.push((trim.bis.last_parameter(), v.as_shape().clone()));
    }
    let mut parts = Vec::new();
    for pair in stops.windows(2) {
        if !pair[1].1.is_same(&pair[0].1) && trim.is_on_face(&trim.bis.d0((pair[1].0 + pair[0].0) * 0.5)?)? {
            parts.push(Interval { from: pair[0].clone(), to: pair[1].clone() });
        }
    }
    Ok(parts)
}

/// The vertex of a node of the map on each part of the profile.
type NodeVertices = std::collections::BTreeMap<NodeId, Origins>;

/// VertexFromNode: where a node lies on the face of an edge of the profile, and its vertex there.
fn vertex_from_node(locus: &BisectingLocus, node: NodeId, e: &Edge, vf: &Vertex, vl: &Vertex, made: &mut NodeVertices) -> Result<(Position, Option<Vertex>)> {
    let n = &locus.graph()[node];
    let place = if n.infinite() { Position::Out } else { position(n.distance, distance_to_oz(vf)?, distance_to_oz(vl)?) };
    let on = match place {
        Position::Out => return Ok((place, None)),
        Position::First => vf.as_shape(),
        Position::Inside => e.as_shape(),
        Position::Last => vl.as_shape(),
    };
    let vertices = made.entry(node).or_default();
    if let Some(v) = vertices.seek(on) {
        return Ok((place, Some(topods::vertex(v)?)));
    }
    let v = Builder.make_vertex_empty();
    vertices.add(on, v.as_shape().clone());
    Ok((place, Some(v)))
}

/// The crossings of a bisector with the edges at one vertex of the profile, and their vertices.
#[derive(Clone, Default)]
struct OnEdge {
    vertices: Vec<Shape>,
    crossings: Vec<Crossing>,
}

/// BRepFill_Evolved
#[derive(Clone)]
pub struct Evolved {
    spine: Face,
    profile: Wire,
    shape: Shape,
    is_done: bool,
    join_type: JoinType,
    map: Generated,
    top: Shape,
    bottom: Shape,
}

impl Default for Evolved {
    fn default() -> Self {
        Evolved {
            spine: Face::default(),
            profile: Wire::default(),
            shape: Shape::default(),
            is_done: false,
            join_type: JoinType::Arc,
            map: Generated::new(),
            top: Shape::default(),
            bottom: Shape::default(),
        }
    }
}

impl Evolved {
    pub fn new() -> Self {
        Self::default()
    }

    /// Perform(Spine, Profile, AxeProf, Join, Solid) with a wire as the spine.
    pub fn perform_wire(&mut self, spine: &Wire, profile: &Wire, axe_prof: &Ax3, join: JoinType, solid: bool) -> Result<()> {
        let (_, face) = make_face_wire(spine, true)?;
        self.perform(&face.ok_or(Error::NotDone("BRep_API: command not done"))?, profile, axe_prof, join, solid)
    }

    /// Perform(Spine, Profile, AxeProf, Join, Solid): `axe_prof` is the frame in which the profile lies in the plane
    /// YOZ, with the spine at the origin and running along X. Only round corners can be made.
    pub fn perform(&mut self, spine: &Face, profile: &Wire, axe_prof: &Ax3, join: JoinType, solid: bool) -> Result<()> {
        self.spine = spine.oriented(Orientation::Forward);
        self.profile = profile.oriented(Orientation::Forward);
        self.join_type = join;
        self.map = Generated::new();
        if join != JoinType::Arc {
            return Err(Error::NotImplemented("BRepFill_Evolved with a join other than GeomAbs_Arc"));
        }
        // Everything is made with the spine in the plane XOY and the profile in YOZ.
        let l_spine = find_location(&self.spine)?;
        let mut t = Trsf::new();
        t.set_transformation_to(axe_prof);
        let init_spine = self.spine.location().clone();
        let init_profile = self.profile.location().clone();
        self.spine.move_(&l_spine);
        self.profile.move_(&Location::new(&t));

        let (work_profiles, map_prof) = self.prepare_profile()?;
        let (work_spine, map_spine) = self.prepare_spine()?;
        let sides = work_profiles.iter().map(side).collect::<Result<Vec<_>>>()?;

        let whole = Builder.make_wire();
        for w in &work_profiles {
            for e in walk(w)? {
                Builder.add(&whole, &e)?;
            }
        }
        let mut cut = Evolved { spine: work_spine.clone(), profile: whole, ..Evolved::default() };
        let mut glue = Quilt::new();
        let mut make = |face: &Face, left: bool| -> Result<()> {
            let exp = MatExplorer::new(face)?;
            let map = |rules: Rules| -> Result<(BisectingLocus, LinkTopoBilo)> {
                let locus = BisectingLocus::new(&exp, 1, MatSide::Left, JoinType::Arc, false, rules)?;
                let link = LinkTopoBilo::new(&exp, &locus)?;
                let graph = locus.graph();
                for i in 1..=graph.number_of_arcs() {
                    let arc = &graph[graph.arc(i)?];
                    link.generating_shape(arc.first_element)?;
                    link.generating_shape(arc.second_element)?;
                }
                Ok((locus, link))
            };
            // The bisectors between circles about one centre have no shapes by OCCT's rules.
            let (locus, link) = map(Rules::Occt).or_else(|_| map(Rules::Repaired))?;
            for (w, &(is_left, kind)) in work_profiles.iter().zip(&sides) {
                if is_left != left {
                    continue;
                }
                let mut part = Evolved { spine: face.oriented(Orientation::Forward), profile: w.clone(), ..Evolved::default() };
                part.shape = Builder.make_compound().into_shape();
                match kind {
                    Kind::Other => part.elementary_perform(&locus, &link)?,
                    Kind::Planar => part.planar_perform(&locus, &link, join)?,
                    Kind::Vertical => part.vertical_perform(&locus, &link, join)?,
                }
                cut.add(&part, w, &mut glue)?;
            }
            Ok(())
        };
        if sides.iter().any(|s| s.0) {
            make(&work_spine, true)?;
        }
        if sides.iter().any(|s| !s.0) {
            // Right of the spine each wire is a contour of its own, seen from the other side.
            for w in Explorer::find(&work_spine, ShapeEnum::Wire) {
                let plane: HSurface = Arc::new(Surface::Plane(Plane::from_pln(&Pln::from_coefficients(0., 0., 1., 0.)?)));
                let mut f = MakeFace::surface(&plane, precision::confusion())?;
                f.add(&topods::wire(&w.reversed())?)?;
                make(f.face_result()?, false)?;
            }
        }
        if solid {
            cut.add_top_and_bottom(&mut glue)?;
        }
        cut.continuity_on_offset_edge()?;
        cut.shape = glue.shells()?;

        self.transfer(cut, &map_prof, &map_spine, &l_spine.inverted(), &init_spine, &init_profile)?;
        if solid {
            self.make_solid()?;
        }
        update_tolerances(&self.shape, false)?;
        self.is_done = true;
        Ok(())
    }

    /// ElementaryPerform: tubes and revolutions of a part of the profile, cut at the bisectors.
    fn elementary_perform(&mut self, locus: &BisectingLocus, link: &LinkTopoBilo) -> Result<()> {
        let axe_ref = Ax3::new(Pnt::new(0., 0., 0.), Dir::DZ, Dir::DX)?;
        for w in Explorer::find(&self.spine.clone(), ShapeEnum::Wire) {
            for e in walk(&topods::wire(&w)?)? {
                let (_, last) = edge_vertices(&e);
                for _ in link.elements(&last) {
                    self.make_revol(&e, &last, &axe_ref)?;
                }
                for _ in link.elements(&e) {
                    self.make_pipe(&e, &axe_ref)?;
                }
            }
        }

        let profile = walk(&self.profile)?;
        let mut nodes = NodeVertices::new();
        // The edges and vertices that the bisectors leave on each face and on each parallel edge.
        let mut map_bis: IndexedDataMapOfShape<Vec<Shape>> = IndexedDataMapOfShape::new();
        let mut map_par: IndexedDataMapOfShape<Vec<f64>> = IndexedDataMapOfShape::new();
        let graph = locus.graph();
        for i in 1..=graph.number_of_arcs() {
            let arc = &graph[graph.arc(i)?];
            let (bisec, reverse) = locus.geom_bis(graph.arc(i)?)?;
            let mut bis = simple_expression(bisec)?;
            let elements = [arc.first_element, arc.second_element];
            let s = [link.generating_shape(elements[0])?.clone(), link.generating_shape(elements[1])?.clone()];
            let concave = [concave_side(&s[0], &self.spine)?, concave_side(&s[1], &self.spine)?];
            let mut known: IndexedDataMapOfShape<OnEdge> = IndexedDataMapOfShape::new();

            for pe in &profile {
                let (vf, vl) = edge_vertices(pe);
                let made = |s: &Shape, p: &Shape| -> Result<Shape> { Ok(first(found(&self.map, s, p)?)?.clone()) };
                let f = [topods::face(&made(&s[0], pe)?)?, topods::face(&made(&s[1], pe)?)?];
                // The edges at the first and at the last vertex of the profile, on both faces.
                let at_first = [topods::edge(&made(&s[0], &vf)?)?, topods::edge(&made(&s[1], &vf)?)?];
                let at_last = [topods::edge(&made(&s[0], &vl)?)?, topods::edge(&made(&s[1], &vl)?)?];
                let mut inv = [[false; 2]; 2];
                for k in 0..2 {
                    if concave[k] {
                        inv[k] = is_inversed(&s[k], [&at_first[k], &at_last[k]])?;
                    }
                }
                let mut trim = TrimSurfaceTool { bis: &mut bis, faces: [&f[0], &f[1]], edges: [&at_first[0], &at_first[1]], inv: [inv[0][0], inv[1][0]] };

                let (mut node1, node2) = if reverse { (arc.second_node()?, arc.first_node()?) } else { (arc.first_node()?, arc.second_node()?) };
                if graph[node1].on_basic_elt() {
                    // The node is a corner of the spine.
                    if let Some(k) = (0..2).find(|&k| s[k].shape_type() == ShapeEnum::Vertex) {
                        let start = graph[elements[k]].start_arc().ok_or(Error::NullObject("MAT_BasicElt::StartArc"))?;
                        node1 = graph[start].first_node()?;
                    }
                }
                let (start_on, vs) = vertex_from_node(locus, node1, pe, &vf, &vl, &mut nodes)?;
                let (end_on, ve) = vertex_from_node(locus, node2, pe, &vf, &vl, &mut nodes)?;

                let new_first = !known.contains(&vf);
                let mut on = |v: &Vertex, edges: &[Edge; 2], inversed: bool, place: Position| -> Result<OnEdge> {
                    if let Some(o) = known.seek(v) {
                        return Ok(o.clone());
                    }
                    if inversed {
                        return Ok(OnEdge::default());
                    }
                    let crossings = trim.intersect_with(&edges[0], &edges[1])?;
                    let mut vertices: Vec<Shape> = crossings.iter().map(|_| Builder.make_vertex_empty().into_shape()).collect();
                    const NONE: Error = Error::OutOfRange("NCollection_Sequence::ChangeValue");
                    if let (true, Some(v)) = (start_on == place, &vs) {
                        *vertices.first_mut().ok_or(NONE)? = v.as_shape().clone();
                    }
                    if let (true, Some(v)) = (end_on == place, &ve) {
                        *vertices.last_mut().ok_or(NONE)? = v.as_shape().clone();
                    }
                    Ok(OnEdge { vertices, crossings })
                };
                let on_first = on(&vf, &at_first, inv[0][0] || inv[1][0], Position::First)?;
                let on_last = on(&vl, &at_last, inv[0][1] || inv[1][1], Position::Last)?;
                let new_last = !known.contains(&vl);

                // The bisector does not lie above the face, or only its end does.
                if start_on == Position::Out && end_on == Position::Out && on_last.vertices.len() + on_first.vertices.len() <= 1 {
                    continue;
                }
                let parts =
                    compute_intervals((&on_first.vertices, &on_first.crossings), (&on_last.vertices, &on_last.crossings), &trim, vs.as_ref(), ve.as_ref())?;
                for part in parts {
                    let (common, continuity) = trim.project(part.from.0, part.to.0)?;
                    let c = &common.curve;
                    let (cf, cl) = (c.first_parameter(), c.last_parameter());
                    let new = Builder.make_edge(Some(c.clone()), CONFUSION);
                    Builder.update_vertex(&topods::vertex(&part.from.1)?, &c.d0(cf)?, CONFUSION)?;
                    Builder.update_vertex(&topods::vertex(&part.to.1)?, &c.d0(cl)?, CONFUSION)?;
                    Builder.add(&new, &part.from.1.oriented(Orientation::Forward))?;
                    Builder.add(&new, &part.to.1.oriented(Orientation::Reversed))?;
                    Builder.range(&new, cf, cl, false)?;
                    Builder.update_edge_pcurve_face(&new, Some(common.on_face1), &f[0], CONFUSION)?;
                    Builder.update_edge_pcurve_face(&new, Some(common.on_face2), &f[1], CONFUSION)?;
                    Builder.continuity_faces(&new, &f[0], &f[1], brep_continuity(continuity))?;
                    let ori = [ori_edge_in_face(&at_first[0], &f[0])?, ori_edge_in_face(&at_first[1], &f[1])?];
                    // The edge runs along the first face like its edge at the spine, or against it on the inner side.
                    let same = if distance_to_oz(&vf)? < distance_to_oz(&vl)? { 0 } else { 1 };
                    for k in [same, 1 - same] {
                        let o = if k == same { ori[k] } else { ori[k].complement() };
                        let at = if map_bis.contains(&f[k]) { map_bis.find_index(&f[k]) } else { map_bis.add(&f[k], Vec::new()) };
                        map_bis.change_from_index(at).push(new.oriented(o).into_shape());
                    }
                }
                for (is_new, on, edges) in [(new_first, &on_first, &at_first), (new_last, &on_last, &at_last)] {
                    if !is_new || on.vertices.is_empty() {
                        continue;
                    }
                    for (k, e) in edges.iter().enumerate() {
                        if !map_bis.contains(e) {
                            map_bis.add(e, Vec::new());
                            map_par.add(e, Vec::new());
                        }
                        map_bis.change_seek(e).ok_or(NOT_FOUND)?.extend(on.vertices.iter().cloned());
                        let params = on.crossings.iter().map(|c| if k == 0 { c.on_edge1 } else { c.on_edge2 });
                        map_par.change_seek(e).ok_or(NOT_FOUND)?.extend(params);
                    }
                }
                bind(&mut known, &vf, on_first);
                bind(&mut known, &vl, on_last);
            }
        }

        // The parallel edges, cut at the vertices on them. A face beside the edge that is part of the result tells
        // which vertices end an edge. OCCT walks the parts of the spine in the order of addresses, and at the first
        // edge of the profile it still knows the last one of the part before; here that is the part made before.
        let spine_parts: Vec<Shape> = self.map.keys().to_vec();
        let mut before: Option<&Edge> = None;
        for sp in &spine_parts {
            for pe in &profile {
                let (vf, _) = edge_vertices(pe);
                let mut control = first(found(&self.map, sp, pe)?)?.clone();
                if let (false, Some(before)) = (map_bis.contains(&control), before) {
                    control = first(found(&self.map, sp, before)?)?.clone();
                }
                self.cut_parallel(sp, &vf, &control, &mut map_bis, &mut map_par)?;
                before = Some(pe);
            }
            let Some(last) = profile.last() else { continue };
            let (_, vl) = edge_vertices(last);
            // With a closed profile this edge has been cut already.
            if found(&self.map, sp, &vl)?.len() <= 1 {
                let control = first(found(&self.map, sp, last)?)?.clone();
                self.cut_parallel(sp, &vl, &control, &mut map_bis, &mut map_par)?;
            }
        }

        // The faces, cut by the edges on them. A face without edges is no part of the result.
        for sp in &spine_parts {
            for pe in &profile {
                let list = found_mut(&mut self.map, sp, pe)?;
                let face = topods::face(first(list)?)?;
                list.clear();
                let Some(edges) = map_bis.change_seek(&face) else { continue };
                let (vf, vl) = edge_vertices(pe);
                for v in [&vf, &vl] {
                    let parallels = found(&self.map, sp, v)?;
                    let ori = ori_edge_in_face(first(parallels)?, &face)?;
                    edges.extend(parallels[1..].iter().map(|e| e.oriented(ori)));
                }
                for f in trim_face(&face, std::mem::take(edges))? {
                    Builder.add(&self.shape, &f)?;
                    found_mut(&mut self.map, sp, pe)?.push(f);
                }
            }
            // The edges that were cut go, their parts stay.
            let mut seen = MapOfShape::new();
            for v in Explorer::find(&self.profile, ShapeEnum::Vertex) {
                if seen.add(&v) {
                    let list = found_mut(&mut self.map, sp, &v)?;
                    if !list.is_empty() {
                        list.remove(0);
                    }
                }
            }
        }
        self.is_done = true;
        Ok(())
    }

    /// Adds to the edge at a vertex of the profile its parts between the vertices on it, when the control face is part
    /// of the result.
    fn cut_parallel(
        &mut self,
        spine: &Shape,
        v: &Vertex,
        control: &Shape,
        map_bis: &mut IndexedDataMapOfShape<Vec<Shape>>,
        map_par: &mut IndexedDataMapOfShape<Vec<f64>>,
    ) -> Result<()> {
        let e = topods::edge(first(found(&self.map, spine, v)?)?)?;
        let Some(control) = map_bis.seek(control).cloned() else { return Ok(()) };
        let (Some(on), Some(params)) = (map_bis.change_seek(&e), map_par.change_seek(&e)) else { return Ok(()) };
        let parts = trim_edge(&e, &control, on, params)?;
        found_mut(&mut self.map, spine, v)?.extend(parts);
        Ok(())
    }

    /// PlanarPerform: flat parts of the profile, as faces between two parallels of the spine.
    fn planar_perform(&mut self, locus: &BisectingLocus, link: &LinkTopoBilo, join: JoinType) -> Result<()> {
        let mut parallels: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
        let mut paral = OffsetWire::empty();
        for e in walk(&self.profile)? {
            let mut restrictor = FaceRestrictor::new();
            let mut ancestors = OffsetAncestors::new();
            let (v1, v2) = edge_vertices(&e);
            let alt = altitude(&v1)?;
            let offsets = [distance_to_oz(&v1)?, distance_to_oz(&v2)?];
            let farther = if offsets[0] < offsets[1] { 1 } else { 0 };
            for (i, v) in [&v1, &v2].into_iter().enumerate() {
                if !parallels.contains(v) {
                    paral.perform_with_bilo(&self.spine, offsets[i], locus, link, join, alt)?;
                    ancestors.perform(&mut paral);
                    parallels.add(v, paral.shape().clone());
                    for w in Explorer::find(&paral.shape().clone(), ShapeEnum::Edge) {
                        let from = ancestors.ancestor(&topods::edge(&w)?)?.clone();
                        if !self.map.seek(&from).is_some_and(|m| m.contains(v)) {
                            *listed(&mut self.map, &from, v) = paral.generated_shapes(&from).to_vec();
                        }
                    }
                }
                let rest = parallels.seek(v).ok_or(NOT_FOUND)?;
                if rest.is_null() {
                    continue;
                }
                let wires = if rest.shape_type() == ShapeEnum::Wire { vec![rest.clone()] } else { Explorer::find(rest, ShapeEnum::Wire).collect() };
                for w in wires {
                    restrictor.add(&topods::wire(&if i == farther { w.reversed() } else { w })?);
                }
            }
            let mut t = Trsf::new();
            t.set_translation(&Vec3::new(0., 0., alt));
            restrictor.init(&self.spine.moved(&Location::new(&t)), false, false);
            restrictor.perform()?;
            while restrictor.more() {
                occt_parallel::tick();
                let f = restrictor.current()?;
                Builder.add(&self.shape, &f)?;
                for w in Explorer::find(&f, ShapeEnum::Edge) {
                    let w = topods::edge(&w)?;
                    if ancestors.has_ancestor(&w) {
                        let from = ancestors.ancestor(&w)?.clone();
                        listed(&mut self.map, &from, &e).push(f.as_shape().clone());
                    }
                }
                restrictor.next();
            }
        }
        Ok(())
    }

    /// VerticalPerform: upright parts of the profile, as prisms over a parallel of the spine.
    fn vertical_perform(&mut self, locus: &BisectingLocus, link: &LinkTopoBilo, join: JoinType) -> Result<()> {
        let mut base: Option<Shape> = None;
        for e in walk(&self.profile)? {
            let (v1, v2) = edge_vertices(&e);
            let (alt1, alt2) = (altitude(&v1)?, altitude(&v2)?);
            let from = match base.take() {
                Some(b) => b,
                None => {
                    let mut offset = distance_to_oz(&v1)?;
                    if offset.abs() < CONFUSION {
                        offset = 0.;
                    }
                    let mut paral = OffsetWire::empty();
                    paral.perform_with_bilo(&self.spine, offset, locus, link, join, alt1)?;
                    let ancestors = OffsetAncestors::of(&mut paral);
                    for w in Explorer::find(paral.shape(), ShapeEnum::Edge) {
                        let from = ancestors.ancestor(&topods::edge(&w)?)?.clone();
                        listed(&mut self.map, &from, &v1).push(w);
                    }
                    paral.shape().clone()
                }
            };
            let mut prism = Prism::new(&from, &Vec3::new(0., 0., alt2 - alt1), false, true)?;
            base = Some(prism.sweep.last_shape(&from)?);
            for f in Explorer::find(&prism.shape()?, ShapeEnum::Face) {
                Builder.add(&self.shape, &f)?;
            }
            for sp in self.map.keys().to_vec() {
                for o in found(&self.map, &sp, &v1)?.clone() {
                    listed(&mut self.map, &sp, &v2).push(prism.sweep.last_shape(&o)?);
                    listed(&mut self.map, &sp, &e).push(prism.sweep.shape_gen(&o)?);
                }
            }
        }
        Ok(())
    }

    /// PrepareProfile: the profile laid into the plane YOZ and cut into wires that lie on one side of the axis OZ and
    /// are all flat, all upright or neither. The second answer tells where each part comes from.
    fn prepare_profile(&self) -> Result<(Vec<Wire>, Origins)> {
        let plane: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::from_ax2(&gp::YOZ))));
        let axis: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(0., 0.), Dir2d::DY)));
        let mut moved = Origins::new();
        let mut origins = Origins::new();
        let mut wires = vec![Builder.make_wire()];
        let edges = walk(&self.profile)?;
        for (i, e) in edges.iter().enumerate() {
            let cuts = cut_edge_prof(e, &plane, &axis, &mut moved)?;
            for (k, new) in cuts.iter().enumerate() {
                bind(&mut origins, new, e.as_shape().clone());
                let (v1, v2) = edge_vertices(new);
                for v in [&v1, &v2] {
                    if !origins.contains(v) {
                        origins.add(v, e.as_shape().clone());
                    }
                }
                Builder.add(&wires[wires.len() - 1], new)?;
                let is_end = k + 1 == cuts.len() && i + 1 == edges.len();
                if distance_to_oz(&v2)? < CONFUSION && distance_to_oz(&v1)? > CONFUSION && !is_end {
                    // The edge ends on the axis: what follows is another wire.
                    wires.push(Builder.make_wire());
                }
            }
        }

        let mut work = Vec::new();
        for w in wires {
            let edges: Vec<Edge> = Explorer::find(&w, ShapeEnum::Edge).map(Edge::from_shape_unchecked).collect();
            let split = edges.iter().map(|e| Ok(is_vertical(e)? || is_planar(e)?)).collect::<Result<Vec<_>>>()?;
            if !split.contains(&true) {
                work.push(w);
                continue;
            }
            let mut before = None;
            for e in &edges {
                let kind = if is_vertical(e)? {
                    Kind::Vertical
                } else if is_planar(e)? {
                    Kind::Planar
                } else {
                    Kind::Other
                };
                if before != Some(kind) {
                    work.push(Builder.make_wire());
                    before = Some(kind);
                }
                Builder.add(&work[work.len() - 1], e)?;
            }
        }
        for (old, new) in moved.iter() {
            bind(&mut origins, new, old.clone());
        }
        Ok((work, origins))
    }

    /// PrepareSpine: the spine with its edges cut where bisectors need it.
    fn prepare_spine(&self) -> Result<(Face, Origins)> {
        let (s, l) = tool::surface(&self.spine);
        let work = Builder.make_face_loc(s, &l, tool::tolerance_face(&self.spine));
        let mut origins = Origins::new();
        for w in children(&self.spine) {
            let new_wire = Builder.make_wire();
            for e in children(&w) {
                let e = topods::edge(&e)?;
                let (v1, v2) = edge_vertices(&e);
                bind(&mut origins, &v1, v1.as_shape().clone());
                bind(&mut origins, &v2, v2.as_shape().clone());
                let cuts = cut_edge(&e, &self.spine)?;
                if cuts.is_empty() {
                    Builder.add(&new_wire, &e)?;
                    bind(&mut origins, &e, e.as_shape().clone());
                }
                for new in cuts {
                    Builder.add(&new_wire, &new)?;
                    bind(&mut origins, &new, e.as_shape().clone());
                    let (v1, v2) = edge_vertices(&new);
                    for v in [&v1, &v2] {
                        if !origins.contains(v) {
                            origins.add(v, e.as_shape().clone());
                        }
                    }
                }
            }
            new_wire.set_closed(w.closed());
            Builder.add(&work, &new_wire)?;
        }
        build_curves3d(&work, 1.0e-5, occt_geom::Shape::C1, 14, 0)?;
        Ok((work, origins))
    }

    /// Add: joins the faces of a part, sharing the edges that its profile has in common with this one.
    fn add(&mut self, part: &Evolved, profile: &Wire, glue: &mut Quilt) -> Result<()> {
        if part.shape.is_null() {
            return Ok(());
        }
        for v in Explorer::find(profile, ShapeEnum::Vertex) {
            if !is_common(&self.profile, profile, &v) {
                continue;
            }
            for (sp, of) in self.map.iter() {
                let (Some(mine), Some(new)) = (of.seek(&v), part.map.seek(sp).and_then(|m| m.seek(&v))) else {
                    continue;
                };
                for (i, m) in mine.iter().enumerate() {
                    let m = topods::edge(m)?;
                    let n = topods::edge(new.get(i).ok_or(Error::NoSuchObject("NCollection_List::Iterator"))?)?;
                    glue.bind_edge(&n.oriented(Orientation::Forward), &m.oriented(compare(&m, &n)?))?;
                }
            }
        }
        glue.add(&part.shape)?;
        for (sp, of) in part.map.iter() {
            for (pe, shapes) in of.iter() {
                if self.map.seek(sp).is_some_and(|m| m.contains(pe)) {
                    continue;
                }
                // The shapes that share something are other ones in the quilt.
                let mut copies = Vec::new();
                for s in shapes {
                    copies.push(if glue.is_copied(s) { glue.copy(s)?.clone() } else { s.clone() });
                }
                *listed(&mut self.map, sp, pe) = copies;
            }
        }
        Ok(())
    }

    /// Transfert: takes the shape and the history back to where the spine and the profile were.
    fn transfer(
        &mut self,
        from: Evolved,
        map_prof: &Origins,
        map_spine: &Origins,
        ls: &Location,
        init_spine: &Location,
        init_profile: &Location,
    ) -> Result<()> {
        self.shape = from.shape;
        self.spine.set_location(init_spine.clone());
        self.profile.set_location(init_profile.clone());
        self.shape.move_(ls);
        for e in Explorer::find(&self.shape, ShapeEnum::Edge) {
            let e = topods::edge(&e)?;
            Builder.same_range(&e, false)?;
            Builder.same_parameter(&e, false)?;
            same_parameter_edge(&e, 1.0e-5)?;
        }
        for (sp, of) in from.map.iter() {
            let mut initial_spine = map_spine.seek(sp).ok_or(NOT_FOUND)?.clone();
            initial_spine.move_(ls);
            for (pe, shapes) in of.iter() {
                let initial_profile = map_prof.seek(pe).ok_or(NOT_FOUND)?.located(init_profile.clone());
                listed(&mut self.map, &initial_spine, &initial_profile).extend(shapes.iter().map(|s| s.moved(ls)));
            }
        }
        self.top = from.top;
        self.top.move_(ls);
        self.bottom = from.bottom;
        self.bottom.move_(ls);
        Ok(())
    }

    /// AddTopAndBottom: flat faces at the ends of an open profile.
    fn add_top_and_bottom(&mut self, glue: &mut Quilt) -> Result<()> {
        let (v0, v1) = wire_vertices(&self.profile);
        if v0.is_same(&v1) {
            return Ok(());
        }
        let u_at = |f: f64, l: f64| 0.3 * f + 0.7 * l;
        for (i, v) in [v0, v1].iter().enumerate() {
            let plane: HSurface = Arc::new(Surface::Plane(Plane::from_pln(&Pln::from_coefficients(0., 0., 1., -altitude(v)?)?)));
            let mut lp = Loop::new();
            lp.init(MakeFace::surface(&plane, precision::confusion())?.face_result()?);
            for es in Explorer::find(&self.spine, ShapeEnum::Edge) {
                let es = topods::edge(&es)?;
                let mut to_reverse = None;
                for e in self.generated_shapes(&es, v) {
                    let e = topods::edge(e)?;
                    let to_reverse = match to_reverse {
                        Some(r) => r,
                        None => {
                            let ((f, l), (fs, ls)) = (tool::range(&e), tool::range(&es));
                            let along = BRepAdaptorCurve::new(&es)?.d1(u_at(fs, ls))?.d1;
                            *to_reverse.insert(along.dot(&BRepAdaptorCurve::new(&e)?.d1(u_at(f, l))?.d1) < 0.)
                        }
                    };
                    let o = es.orientation();
                    lp.add_const_edge(&e.oriented(if to_reverse { o.reverse() } else { o }));
                }
            }
            let is_out = point(v)?.y() < 0.;
            let mut seen = MapOfShape::new();
            for vs in Explorer::find(&self.spine, ShapeEnum::Vertex) {
                if !seen.add(&vs) {
                    continue;
                }
                for e in self.generated_shapes(&vs, v) {
                    let e = topods::edge(e)?;
                    if tool::degenerated(&e) {
                        continue;
                    }
                    // The arc goes round the corner of the spine, which lies in the cap when the profile is outside.
                    let (f, l) = tool::range(&e);
                    let d = BRepAdaptorCurve::new(&e)?.d1(u_at(f, l))?;
                    let turn = Vec3::from_points(&point(&topods::vertex(&vs)?)?, &d.p).crossed(&d.d1).z();
                    let to_reverse = if is_out { turn < 0. } else { turn > 0. };
                    lp.add_const_edge(&e.oriented(if to_reverse { Orientation::Reversed } else { Orientation::Forward }));
                }
            }
            lp.perform()?;
            lp.wires_to_faces()?;
            let faces = lp.new_faces();
            for f in faces {
                glue.add(f)?;
            }
            let cap = match faces {
                [] => continue,
                [f] => f.clone(),
                _ => {
                    let all = Builder.make_compound();
                    for f in faces {
                        Builder.add(&all, f)?;
                    }
                    all.into_shape()
                }
            };
            if i == 0 {
                self.top = cap;
            } else {
                self.bottom = cap;
            }
        }
        Ok(())
    }

    /// MakeSolid: a solid of each shell.
    fn make_solid(&mut self) -> Result<()> {
        let mut solids = Vec::new();
        for shell in Explorer::find(&self.shape, ShapeEnum::Shell) {
            solids.push(orient_closed_solid_shell(&shell)?);
        }
        if solids.len() != 1 {
            let all = Builder.make_compound();
            for s in &solids {
                Builder.add(&all, s)?;
            }
            solids = vec![all.into_shape()];
        }
        self.shape = solids.remove(0);
        Ok(())
    }

    /// The profile as it goes to the edge of the spine: turned by half when it lies right of it.
    fn profile_at(&self, e: &Edge, axe_ref: &Ax3, at_start: bool) -> Result<Wire> {
        let mut t = Trsf::new();
        if !side(&self.profile)?.0 {
            t.set_rotation(&gp::OZ, PI);
        }
        put_profile_at(&self.profile.moved(&Location::new(&t)), axe_ref, e, &self.spine, at_start)
    }

    /// MakePipe: the tubes along an edge of the spine.
    fn make_pipe(&mut self, e: &Edge, axe_ref: &Ax3) -> Result<()> {
        let placed = self.profile_at(e, axe_ref, true)?;
        // A copy, so that the edges of the profile do not gather locations.
        let mut modifier = Modifier::new(&placed);
        modifier.perform(&TrsfModification::new(&Trsf::new()))?;
        let copy = topods::wire(modifier.modified_shape(&placed)?)?;
        let pipe = Pipe::new(MakeWire::from_edges(std::slice::from_ref(e))?.wire()?, &copy)?;
        let mut of = OfProfile::new();
        for (i, (pe, ce)) in walk(&self.profile)?.iter().zip(walk(&copy)?).enumerate() {
            let ((vf, vl), (cf, cl)) = (edge_vertices(pe), edge_vertices(&ce));
            if i == 0 {
                bind(&mut of, &vf, vec![pipe.edge(e, &cf)?.into_shape()]);
            }
            bind(&mut of, &vl, vec![pipe.edge(e, &cl)?.into_shape()]);
            bind(&mut of, pe, vec![pipe.face(e, &ce)?]);
        }
        bind(&mut self.map, e, of);
        Ok(())
    }

    /// MakeRevol: the revolutions about a corner of the spine.
    fn make_revol(&mut self, e: &Edge, corner: &Vertex, axe_ref: &Ax3) -> Result<()> {
        let mut placed = self.profile_at(e, axe_ref, false)?;
        let axis = Ax1::new(point(corner)?, Dir::DZ.reversed());
        // The seam goes where no bisector crosses it.
        let mut t = Trsf::new();
        t.set_rotation(&axis, 1.5 * PI);
        placed.move_(&Location::new(&t));
        let mut revol = Revol::new(&placed, &axis, 2. * PI, true)?;
        let mut of = OfProfile::new();
        for (i, (pe, ce)) in walk(&self.profile)?.iter().zip(walk(&placed)?).enumerate() {
            let ((vf, vl), (cf, cl)) = (edge_vertices(pe), edge_vertices(&ce));
            if i == 0 {
                bind(&mut of, &vf, vec![revol.sweep.shape_gen(&cf)?]);
            }
            let f = revol.sweep.shape_gen(&ce)?;
            bind(&mut of, pe, vec![f.oriented(f.orientation().compose(ce.orientation()))]);
            bind(&mut of, &vl, vec![revol.sweep.shape_gen(&cl)?]);
        }
        bind(&mut self.map, corner, of);
        Ok(())
    }

    /// ContinuityOnOffsetEdge: how smooth the result is over the edges of vertices of the profile on the axis, where
    /// the parts left and right of the spine meet, and over the seam of a closed profile.
    fn continuity_on_offset_edge(&self) -> Result<()> {
        let code = |v: &Vertex, e: &Edge, before: &Edge| -> Result<()> {
            let (u1, u2) = (tool::parameter(v, e)?, tool::parameter(v, before)?);
            let c = occt_prim::sweep::continuity(e, before, u1, u2, precision::confusion(), precision::angular())?;
            if c < Continuity::G1 {
                return Ok(());
            }
            for of in self.map.values() {
                let first = |s: &Shape| of.seek(s).and_then(|l| l.first());
                if let (Some(edge), Some(f1), Some(f2)) = (first(v), first(e), first(before)) {
                    Builder.continuity_faces(&topods::edge(edge)?, &topods::face(f1)?, &topods::face(f2)?, c)?;
                }
            }
            Ok(())
        };
        let mut we = WireExplorer::new(&self.profile)?;
        let first = we.current().clone();
        let mut before = first.clone();
        let mut current: Option<Edge> = None;
        if we.more() {
            we.next()?;
        }
        while we.more() {
            occt_parallel::tick();
            let e = we.current().clone();
            let v = we.current_vertex().clone();
            if distance_to_oz(&v)? <= CONFUSION {
                code(&v, &e, &before)?;
            }
            before = e.clone();
            current = Some(e);
            we.next()?;
        }
        let (vf, _) = edge_vertices(&first);
        let (_, vl) = edge_vertices(&before);
        if vf.is_same(&vl) {
            code(&vf, &current.ok_or(Error::NullObject("BRepFill_Evolved: a profile of one edge"))?, &first)?;
        }
        Ok(())
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }

    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    pub fn join_type(&self) -> JoinType {
        self.join_type
    }

    /// The face at the first vertex of the profile of a solid.
    pub fn top(&self) -> &Shape {
        &self.top
    }

    /// The face at the last vertex of the profile of a solid.
    pub fn bottom(&self) -> &Shape {
        &self.bottom
    }

    /// GeneratedShapes: what an edge or vertex of the spine and one of the profile make together.
    pub fn generated_shapes(&self, spine: &Shape, profile: &Shape) -> &[Shape] {
        self.map.seek(spine).and_then(|m| m.seek(profile)).map_or(&[], Vec::as_slice)
    }
}

/// FindLocation: takes the plane of the face to XOY.
fn find_location(face: &Face) -> Result<Location> {
    let (mut s, mut l) = tool::surface(face);
    if !matches!(s.as_deref(), Some(Surface::Plane(_))) {
        let fs = FindSurface::new(face, -1., true, false)?;
        if !fs.found() {
            return Err(Error::NoSuchObject("BRepFill_Evolved : The Face is not planar"));
        }
        s = fs.surface().cloned();
        l = fs.location().clone();
    }
    let s = s.ok_or(Error::NullObject("BRep_Tool::Surface"))?;
    let s = if l.is_identity() { (*s).clone() } else { s.transformed(l.transformation())? };
    let Surface::Plane(p) = s else {
        return Err(Error::NoSuchObject("BRepFill_Evolved : The Face is not planar"));
    };
    let mut t = Trsf::new();
    t.set_transformation(&Ax3::new(Pnt::new(0., 0., 0.), Dir::DZ, Dir::DX)?, p.position());
    Ok(Location::new(&t))
}

fn brep_continuity(c: occt_geom::Shape) -> Continuity {
    if c == occt_geom::Shape::C0 {
        Continuity::C0
    } else {
        Continuity::G1
    }
}
