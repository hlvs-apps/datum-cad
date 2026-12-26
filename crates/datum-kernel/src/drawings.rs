//! Drawings, sections and outlines.

use std::sync::Arc;

use occt_bndbase::BndBox;
use occt_bop::{Operation, SectionApi};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, CurveAdaptor, WireExplorer};
use occt_brepalgo::face_restrictor::FaceRestrictor;
use occt_brepbnd::{add, add_optimal};
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder::tools::outer_wire;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepfill::offset_wire::OffsetWire;
use occt_extrema::gcpnts::{QuasiUniformDeflection, UniformAbscissa};
use occt_geom::Shape as Continuity;
use occt_geom::{Curve, CurveType, GeomCurve, SurfaceType};
use occt_gp::{Ax2, Ax3, Dir, Pln, Pnt, Trsf, Vec3};
use occt_hlr::hlralgo::projector::Projector;
use occt_hlr::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge as Kind};
use occt_mat2d::JoinType;
use occt_parallel::work;
use occt_prim::api::MakeBox;
use occt_shapeanalysis::shape_analysis::free_bounds::FreeBounds;
use occt_shapeupgrade::UnifySameDomain;
use occt_step::for_datum::spline_of;
use occt_topo::brep::tool::{curve as tool_curve, degenerated, is_closed, pnt};
use occt_topo::{
    top_exp, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex, Wire,
};

use crate::booleans::{boolean, compound_of, require_volume_of};
use crate::brep::is_valid;
use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, Answer, Result};
use crate::history::FaceHist;
use crate::integral::area_integral;
use crate::primitives::finite;
use crate::profiles::drawn;
use crate::transforms::transformed;
use crate::volumes::signed_volume;

/// The largest chord error of an outline of a cut face (mm).
const SECTION_DEFLECTION: f64 = 0.01;
/// The most points on one edge of such an outline.
const SECTION_MAX_POINTS: i32 = 2048;
/// How near something is to lie on the plane of a section (mm).
const SECTION_PLANE_TOL: f64 = 1e-6;

/// The box of the geometry of `s`: no mesh and no tolerances in it.
fn tight_box(s: &Shape) -> Answer<([f64; 3], [f64; 3])> {
    let mut b = BndBox::default();
    add_optimal(s, &mut b, false, false)?;
    if b.is_void() {
        fail!("a solid has an empty bounding box");
    }
    let (x0, y0, z0, x1, y1, z1) = b.get()?;
    Ok(([x0, y0, z0], [x1, y1, z1]))
}

/// Whether all of `face` is within the tolerance of the plane, at its ends too.
fn face_extent_on_plane(face: &Shape, axis: usize, offset: f64) -> Answer<bool> {
    let mut b = BndBox::default();
    add_optimal(face, &mut b, false, false)?;
    if b.is_void() {
        return Ok(false);
    }
    let (x0, y0, z0, x1, y1, z1) = b.get()?;
    let (lo, hi) = ([x0, y0, z0], [x1, y1, z1]);
    Ok((lo[axis] - offset).abs() <= SECTION_PLANE_TOL
        && (hi[axis] - offset).abs() <= SECTION_PLANE_TOL)
}

fn face_on_plane(face: &Shape, axis: usize, offset: f64) -> Answer<bool> {
    let surface = BRepAdaptorSurface::new(&Face::from_shape_unchecked(face.clone()), false)?;
    Ok(surface.get_type() == SurfaceType::Plane && face_extent_on_plane(face, axis, offset)?)
}

fn any_face_on_plane(shape: &Shape, axis: usize, offset: f64) -> Answer<bool> {
    for face in Explorer::find(shape, ShapeEnum::Face) {
        work::tick();
        if face_on_plane(&face, axis, offset)? {
            return Ok(true);
        }
    }
    Ok(false)
}

fn require_plane(axis: usize, offset: f64) -> Answer<()> {
    if axis > 2 {
        fail!("the section axis must be 0 (X), 1 (Y) or 2 (Z)");
    }
    if !offset.is_finite() {
        fail!("the section offset must be finite");
    }
    Ok(())
}

/// The outline of one edge of a cut face onto `out`, as segments `[face, a, b]` in the direction
/// that the edge has in the face. An edge that cannot be cut into segments is an error: an open
/// outline would hatch empty space.
fn section_edge(edge: &Edge, face: f64, out: &mut Vec<f64>) -> Answer<()> {
    if degenerated(edge) {
        return Ok(());
    }
    let c = CurveAdaptor::from(BRepAdaptorCurve::new(edge)?);
    let (first, last) = (c.first_parameter(), c.last_parameter());
    let mut points: Vec<Pnt> = Vec::new();
    if c.get_type() == CurveType::Line {
        points.extend([c.d0(first)?, c.d0(last)?]);
    } else {
        let q = QuasiUniformDeflection::new(&c, SECTION_DEFLECTION, first, last, Continuity::C1)?;
        let n = if q.is_done() { q.nb_points()? } else { 0 };
        if (2..=SECTION_MAX_POINTS).contains(&n) {
            for i in 1..=n {
                work::tick();
                points.push(q.value(i)?);
            }
        } else {
            let even = UniformAbscissa::with_nb_points(&c, SECTION_MAX_POINTS, first, last, -1.0)?;
            if !even.is_done() || even.nb_points()? < 2 {
                fail!("a cut-face boundary edge could not be tessellated");
            }
            for i in 1..=even.nb_points()? {
                work::tick();
                points.push(c.value(even.parameter(i)?)?);
            }
        }
    }
    // The ends are the points of the vertices, so that two edges at a vertex end in the same numbers.
    let start: Vertex = top_exp::first_vertex(edge, false);
    let end: Vertex = top_exp::last_vertex(edge, false);
    if let (false, Some(at)) = (start.is_null(), points.first_mut()) {
        *at = pnt(&start);
    }
    if let (false, Some(at)) = (end.is_null(), points.last_mut()) {
        *at = pnt(&end);
    }
    if edge.orientation() == Orientation::Reversed {
        points.reverse();
    }
    for two in points.windows(2) {
        work::tick();
        let (a, b) = (two[0], two[1]);
        out.extend([face, a.x(), a.y(), a.z(), b.x(), b.y(), b.z()]);
    }
    Ok(())
}

/// The corners of one outline of a plate onto `data`, four numbers each: which outline, the point,
/// and the DXF bulge of the segment from it. An arc is split into parts of at most half a circle.
fn laser_wire(wire: &Wire, index: f64, data: &mut Vec<f64>) -> Answer<()> {
    if !is_closed(wire.as_shape()) {
        fail!(whole "open laser boundary");
    }
    let mut count = 0;
    let mut vertex = |p: Pnt, bulge: f64| data.extend([index, p.x(), p.y(), bulge]);
    let mut walk = WireExplorer::new(wire)?;
    while walk.more() {
        work::tick();
        count += 1;
        let edge = walk.current();
        let curve = CurveAdaptor::from(BRepAdaptorCurve::new(edge)?);
        let (mut a, mut b) = (curve.first_parameter(), curve.last_parameter());
        let reverse = edge.orientation() == Orientation::Reversed;
        if reverse {
            std::mem::swap(&mut a, &mut b);
        }
        match curve.get_type() {
            CurveType::Line => vertex(curve.d0(a)?, 0.0),
            CurveType::Circle => {
                let n = (((b - a).abs() / std::f64::consts::PI).ceil() as i32).max(1);
                let delta = (b - a) / f64::from(n);
                let up = curve.circle()?.axis().direction().z() > 0.0;
                let sign = if up { 1.0 } else { -1.0 };
                for i in 0..n {
                    work::tick();
                    vertex(
                        curve.d0(a + f64::from(i) * delta)?,
                        (sign * delta / 4.0).tan(),
                    );
                }
            }
            _ => {
                let (first, last) = (curve.first_parameter(), curve.last_parameter());
                let sample =
                    QuasiUniformDeflection::new(&curve, 0.001, first, last, Continuity::C1)?;
                if !sample.is_done() || sample.nb_points()? < 2 {
                    fail!(whole "could not approximate a laser boundary curve");
                }
                let n = sample.nb_points()?;
                for i in 1..n {
                    work::tick();
                    vertex(sample.value(if reverse { n + 1 - i } else { i })?, 0.0);
                }
            }
        }
        walk.next()?;
    }
    let expected = Explorer::find(wire.as_shape(), ShapeEnum::Edge).count();
    if count == 0 || count != expected {
        fail!(whole "disconnected laser boundary");
    }
    Ok(())
}

/// Whether nothing of `a` is left without `b`.
fn difference_is_empty(a: &Shape, b: &Shape) -> Answer<bool> {
    let operands = [a.clone(), b.clone()];
    let cut = boolean(Operation::Cut, &operands)?;
    require_volume_of(Operation::Cut, &operands, cut.shape())?;
    Ok(!Explorer::new(cut.shape(), ShapeEnum::Solid, ShapeEnum::Shape).more())
}

fn plate_outline(shape: &Shape) -> Answer<Vec<f64>> {
    let solids = Explorer::find(shape, ShapeEnum::Solid).take(2).count();
    if solids == 0 {
        fail!(whole "laser cutting requires a solid plate");
    }
    if solids > 1 {
        fail!(whole "laser cutting requires one plate per part");
    }
    let mut unify = UnifySameDomain::from_shape(private_copy(shape)?, true, true, false);
    unify.build()?;
    let solid = unify.shape().clone();
    let (lo, hi) = tight_box(&solid)?;
    let (mut top, mut bottom) = (None, None);
    for face in Explorer::find(&solid, ShapeEnum::Face) {
        work::tick();
        // (A flat end of a thickened patch can be a spline or an offset surface.)
        if face_extent_on_plane(&face, 2, lo[2])? {
            bottom = Some(face.clone());
        }
        if !face_extent_on_plane(&face, 2, hi[2])? {
            continue;
        }
        if top.is_some() {
            fail!(whole "multiple disjoint top faces on a laser plate");
        }
        top = Some(face);
    }
    let (Some(top), Some(bottom)) = (top, bottom) else {
        fail!(whole "laser plate needs flat ends normal to print_up");
    };
    // The boxes of splines can hold a tolerance. The thickness is from the points of the ends, and
    // the whole prism is held against the plate.
    let height = |face: &Shape| {
        let first = Iterator::next(&mut Explorer::find(face, ShapeEnum::Vertex));
        first.map(|v| pnt(&Vertex::from_shape_unchecked(v)).z())
    };
    let (Some(upper), Some(lower)) = (height(&top), height(&bottom)) else {
        fail!(whole "laser plate has no end vertices");
    };
    let thickness = upper - lower;
    let prism = drawn(&top, [0.0, 0.0, -thickness])?;
    if !difference_is_empty(&solid, &prism)? || !difference_is_empty(&prism, &solid)? {
        fail!(whole "laser plate must have constant thickness and only through cuts");
    }
    let outer = outer_wire(&Face::from_shape_unchecked(top.clone()))?;
    if outer.as_shape().is_null() {
        fail!(whole "laser plate has no outline");
    }
    let mut data = vec![thickness];
    let mut index = 0;
    for wire in Explorer::find(&top, ShapeEnum::Wire) {
        work::tick();
        if !wire.is_same(outer.as_shape()) {
            laser_wire(
                &Wire::from_shape_unchecked(wire),
                f64::from(index),
                &mut data,
            )?;
            index += 1;
        }
    }
    laser_wire(&outer, f64::from(index), &mut data)?;
    Ok(data)
}

/// The points of a curved edge of a drawing: a number of them, not a deflection, so that the number of
/// segments does not depend on the curve.
const DRAW_ARC_POINTS: i32 = 32;

/// How far apart two ends of the edges of an outline may be and still meet (mm).
const OUTLINE_JOIN: f64 = 1e-6;

/// The vector of length 1 along `d`. `name` is for the message.
fn unit_direction([x, y, z]: [f64; 3], name: &str) -> Answer<[f64; 3]> {
    if !finite(&[x, y, z]) {
        fail!("the {name} direction must be finite");
    }
    let l = (x * x + y * y + z * z).sqrt();
    if l < 1e-9 {
        fail!("the {name} direction is degenerate (zero length)");
    }
    Ok([x / l, y / l, z / l])
}

/// The projector of a drawing seen along `d` with `u` upwards on the page. With `u` along `d`, the kernel
/// chooses what is upwards.
fn page_projector(d: [f64; 3], [ux, uy, uz]: [f64; 3]) -> Answer<Projector> {
    let [nx, ny, nz] = unit_direction(d, "view")?;
    let [vx, vy, vz] = [uy * nz - uz * ny, uz * nx - ux * nz, ux * ny - uy * nx];
    let n = Dir::new(nx, ny, nz)?;
    let o = Pnt::new(0.0, 0.0, 0.0);
    let ax = if (vx * vx + vy * vy + vz * vz).sqrt() < 1e-9 {
        Ax2::from_pnt_dir(o, n)
    } else {
        Ax2::new(o, n, Dir::new(vx, vy, vz)?)?
    };
    Ok(Projector::from_ax2(&ax))
}

/// The hidden lines of `shapes`, which hide each other, seen by `projector`.
fn hidden_lines(shapes: &[Shape], projector: Projector) -> Answer<Algo> {
    let mut algo = Algo::new();
    for shape in shapes {
        work::tick();
        algo.add(shape, 0);
    }
    algo.set_projector(projector);
    algo.update()?;
    algo.hide()?;
    Ok(algo)
}

/// The edges of one kind of a drawing, of the shape `of` or of all. In the plane z = 0, which is the page.
fn drawn_edges(
    algo: &mut Algo,
    of: Option<&Shape>,
    kind: Kind,
    visible: bool,
) -> Answer<Vec<Shape>> {
    Ok(match compound_of_edges(algo, of, kind, visible, false)? {
        Some(all) => Explorer::find(&all, ShapeEnum::Edge).collect(),
        None => Vec::new(),
    })
}

/// The segments of one edge of a drawing, five numbers each.
fn page_segments(edge: &Shape, kind: f64, out: &mut Vec<f64>) -> Answer<()> {
    let edge = Edge::from_shape_unchecked(edge.clone());
    // What has no curve is no line of a drawing.
    let Ok(curve) = BRepAdaptorCurve::new(&edge) else {
        return Ok(());
    };
    let curve = CurveAdaptor::from(curve);
    let mut segment = |a: Pnt, b: Pnt| out.extend([a.x(), a.y(), b.x(), b.y(), kind]);
    if curve.get_type() == CurveType::Line {
        let (start, end) = top_exp::vertices(&edge, false);
        if !start.is_null() && !end.is_null() {
            segment(pnt(&start), pnt(&end));
        }
        return Ok(());
    }
    let (first, last) = (curve.first_parameter(), curve.last_parameter());
    let even = UniformAbscissa::with_nb_points(&curve, DRAW_ARC_POINTS, first, last, -1.0)?;
    if !even.is_done() || even.nb_points()? < 2 {
        return Ok(());
    }
    for i in 1..even.nb_points()? {
        work::tick();
        segment(
            curve.d0(even.parameter(i)?)?,
            curve.d0(even.parameter(i + 1)?)?,
        );
    }
    Ok(())
}

/// The drawing of the shape `of`, or of all: the seen sharp edges and outlines, then the hidden ones.
fn page_drawing(algo: &mut Algo, of: Option<&Shape>) -> Answer<Vec<f64>> {
    let mut out = Vec::new();
    for visible in [true, false] {
        for kind in [Kind::Sharp, Kind::OutLine] {
            for edge in drawn_edges(algo, of, kind, visible)? {
                work::tick();
                page_segments(&edge, f64::from(u8::from(!visible)), &mut out)?;
            }
        }
    }
    Ok(out)
}

/// The area inside the closed wire of a plane. None when it bounds no face.
fn wire_area(wire: &Wire) -> Answer<Option<f64>> {
    match make_face_wire(wire, true)? {
        (_, Some(face)) => Ok(Some(area_integral(face.as_shape())?.value.abs())),
        _ => Ok(None),
    }
}

/// The wire of `wires` that goes round the largest area, and that area.
fn widest_wire(wires: impl IntoIterator<Item = Shape>) -> Answer<Option<(Wire, f64)>> {
    let mut best: Option<(Wire, f64)> = None;
    for wire in wires {
        work::tick();
        if wire.is_null() || wire.shape_type() != ShapeEnum::Wire {
            continue;
        }
        let wire = Wire::from_shape_unchecked(wire);
        let Some(area) = wire_area(&wire)? else {
            continue;
        };
        if area > best.as_ref().map_or(0.0, |(_, a)| *a) {
            best = Some((wire, area));
        }
    }
    Ok(best)
}

/// `wire` moved outwards by `by` in its plane, with round corners. One wire, or a compound of several.
fn parallel(wire: &Wire, by: f64) -> Answer<Shape> {
    let face = match make_face_wire(wire, true)? {
        (_, Some(face)) => face,
        _ => fail!("the wire is not planar"),
    };
    // The wire goes the way round that the face of its plane does not take it.
    let inner = Iterator::next(&mut Explorer::find(face.as_shape(), ShapeEnum::Wire));
    let reversed = inner.is_some_and(|w| w.orientation() == wire.orientation());
    let mut spine = wire.as_shape().clone();
    if reversed {
        spine.reverse();
    }
    let mut restrict = FaceRestrictor::new();
    restrict.init(&face, true, false);
    restrict.add(&Wire::from_shape_unchecked(spine));
    restrict.perform()?;
    let mut parallels = Vec::new();
    while restrict.is_done() && restrict.more() {
        work::tick();
        let mut off = OffsetWire::new(&restrict.current()?, JoinType::Arc, false)?;
        off.perform(by, 0.0)?;
        if off.is_done() && !off.shape().is_null() {
            let mut shape = off.shape().clone();
            if reversed {
                shape.reverse();
            }
            parallels.push(shape);
        }
        restrict.next();
    }
    match parallels.len() {
        0 => fail!("the 2D clearance offset of the silhouette failed"),
        1 => Ok(parallels.remove(0)),
        _ => compound_of(parallels),
    }
}

/// STEP has no offset of a spline, which a parallel of a spline is made of: those curves become splines.
fn offset_curves_to_bsplines(wire: Wire) -> Answer<Wire> {
    let mut any = false;
    let mut made = MakeWire::new();
    let mut walk = WireExplorer::new(&wire)?;
    while walk.more() {
        work::tick();
        let edge = walk.current().clone();
        walk.next()?;
        let (curve, at, first, last) = tool_curve(&edge);
        let offset = curve.filter(|c| {
            let basis = match &**c {
                Curve::Trimmed(t) => t.basis_curve(),
                _ => c,
            };
            matches!(&**basis, Curve::Offset(_))
        });
        let Some(mut offset) = offset else {
            made.add_edge(&edge)?;
            continue;
        };
        any = true;
        if !at.is_identity() {
            offset = Arc::new(offset.transformed(at.transformation())?);
        }
        let mut spline = spline_of(&offset, first, last)?.curve;
        if edge.orientation() == Orientation::Reversed {
            spline.reverse();
        }
        let rebuilt = MakeEdge::curve(&Arc::new(Curve::BSpline(spline)))?;
        if !rebuilt.is_done() {
            fail!("could not rebuild an offset silhouette edge");
        }
        made.add_edge(rebuilt.edge()?)?;
        if !made.is_done() {
            fail!("could not reconnect the converted silhouette wire");
        }
    }
    if !any {
        return Ok(wire);
    }
    if !made.is_done() || !is_closed(made.wire()?.as_shape()) {
        fail!("the converted silhouette wire is not closed");
    }
    Ok(made.wire()?.clone())
}

impl OcctCtx {
    /// The outline of solid `h` seen along a direction, grown by `clearance` (mm) and drawn along
    /// that direction by `length` (mm): the way that a part needs to get in.
    pub fn swept_outline(
        &mut self,
        h: usize,
        dx: f64,
        dy: f64,
        dz: f64,
        length: f64,
        clearance: f64,
    ) -> Result<usize> {
        called("swept_outline", || {
            if !finite(&[dx, dy, dz]) {
                fail!("the sweep direction must be finite");
            }
            let [nx, ny, nz] = unit_direction([dx, dy, dz], "sweep")?;
            if !length.is_finite() || length <= 0.0 {
                fail!("the sweep length must be positive and finite");
            }
            if !clearance.is_finite() || clearance < 0.0 {
                fail!("the clearance must be non-negative and finite");
            }
            let solid = self.at(h)?.clone();
            if solid.is_null() {
                fail!("base solid is null");
            }
            let view = Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::new(nx, ny, nz)?);
            let mut algo = hidden_lines(&[private_copy(&solid)?], Projector::from_ax2(&view))?;
            // The outline is among the seen sharp edges (of a prism) and the seen outlines (of a
            // cylinder).
            let mut edges = drawn_edges(&mut algo, None, Kind::Sharp, true)?;
            edges.extend(drawn_edges(&mut algo, None, Kind::OutLine, true)?);
            if edges.is_empty() {
                fail!("the projection produced no silhouette edges");
            }
            let wires = FreeBounds::connect_edges_to_wires(&mut edges, OUTLINE_JOIN, false)?;
            if wires.is_empty() {
                fail!("could not assemble the silhouette into a closed wire");
            }
            // The outer wire. Holes in the part need no room on the way in.
            let Some((outer, area)) = widest_wire(wires)? else {
                fail!("no closed outer silhouette wire with positive area");
            };
            let mut grown = outer;
            if clearance > 0.0 {
                let off = parallel(&grown, clearance)?;
                grown = if off.shape_type() == ShapeEnum::Wire {
                    Wire::from_shape_unchecked(off)
                } else {
                    match widest_wire(Explorer::find(&off, ShapeEnum::Wire))? {
                        Some((widest, _)) => widest,
                        None => fail!("the grown silhouette had no usable outer wire"),
                    }
                };
                // A parallel that runs inwards would lose the clearance that was asked for.
                let Some(grown_area) = wire_area(&grown)? else {
                    fail!("could not measure the grown silhouette for the clearance check");
                };
                if grown_area.is_nan() || grown_area <= area * (1.0 + 1e-6) {
                    fail!(
                        "the clearance offset did not grow the insert silhouette outward \
                         (the requested running clearance would be lost) — reduce the \
                         clearance or supply a simpler (STEP) solid"
                    );
                }
            }
            let grown = offset_curves_to_bsplines(grown)?;
            let (_, Some(face)) = make_face_wire(&grown, true)? else {
                fail!("could not build a planar face from the grown silhouette");
            };
            // The page is the plane z = 0 of the view. The prism starts at the deep end of the part.
            let mut b = BndBox::default();
            add(&solid, &mut b, true)?;
            if b.is_void() {
                fail!("the insert has an empty bounding box");
            }
            let (x0, y0, z0, x1, y1, z1) = b.get()?;
            let mut deep = f64::INFINITY;
            for x in [x0, x1] {
                for y in [y0, y1] {
                    for z in [z0, z1] {
                        deep = deep.min(x * nx + y * ny + z * nz);
                    }
                }
            }
            let mut seat = Trsf::default();
            seat.set_translation(&Vec3::new(0.0, 0.0, deep));
            let seated = transformed(face.as_shape(), &seat)?;
            let local = drawn(&seated, [0.0, 0.0, length])?;
            let mut to_world = Trsf::default();
            to_world.set_transformation_to(&Ax3::from_ax2(&view));
            to_world.invert()?;
            let result = transformed(&local, &to_world)?;
            if !is_valid(&result)? {
                fail!("the swept silhouette is an invalid solid");
            }
            let volume = signed_volume(&result)?;
            if !volume.is_finite() || volume <= 0.0 {
                fail!("the swept silhouette has no positive volume");
            }
            self.push(result, FaceHist::New)
        })
    }

    /// The edges of `h` seen along `d`, with `u` upwards on the page: five numbers for each
    /// segment, `[x1, y1, x2, y2, kind]`, `kind` 0 when it is visible.
    pub fn project_hlr(
        &mut self,
        h: usize,
        dx: f64,
        dy: f64,
        dz: f64,
        ux: f64,
        uy: f64,
        uz: f64,
    ) -> Result<Vec<f64>> {
        called("project_hlr", || {
            let projector = page_projector([dx, dy, dz], [ux, uy, uz])?;
            let solid = self.at(h)?.clone();
            if solid.is_null() {
                fail!("base solid is null");
            }
            let mut algo = hidden_lines(&[private_copy(&solid)?], projector)?;
            // The wrapper of datum-occt puts the segments in order.
            page_drawing(&mut algo, None)
        })
    }

    /// The same of several bodies that hide each other, and of the segments `lines` between them,
    /// which hide nothing. By body, and then for all lines, how many numbers follow, and these.
    pub fn project_hlr_bodies(
        &mut self,
        bodies: &[usize],
        lines: &[f64],
        dx: f64,
        dy: f64,
        dz: f64,
        ux: f64,
        uy: f64,
        uz: f64,
    ) -> Result<Vec<f64>> {
        called("project_hlr_bodies", || {
            let projector = page_projector([dx, dy, dz], [ux, uy, uz])?;
            // One shape of the drawing for each: that is how its edges are told apart. A body that is
            // named twice is one shape.
            let mut shapes: Vec<Shape> = Vec::new();
            for (i, &h) in bodies.iter().enumerate() {
                work::tick();
                let shape = self.at(h)?;
                if shape.is_null() {
                    fail!("a body is null");
                }
                let shape = match bodies[..i].iter().position(|&b| b == h) {
                    Some(first) => shapes[first].clone(),
                    None => private_copy(shape)?,
                };
                shapes.push(shape);
            }
            let mut wires = Vec::new();
            for line in lines.as_chunks::<6>().0 {
                work::tick();
                let edge = MakeEdge::from_points(
                    &Pnt::new(line[0], line[1], line[2]),
                    &Pnt::new(line[3], line[4], line[5]),
                )?;
                if !edge.is_done() {
                    fail!("a line has no length");
                }
                wires.push(edge.edge()?.as_shape().clone());
            }
            if !wires.is_empty() {
                shapes.push(compound_of(wires)?);
            }
            let mut algo = hidden_lines(&shapes, projector)?;
            let mut out = Vec::new();
            for shape in &shapes {
                work::tick();
                let own = page_drawing(&mut algo, Some(shape))?;
                out.push(own.len() as f64);
                out.extend(own);
            }
            Ok(out)
        })
    }

    /// The part of `h` above (or below) the plane `p[axis] = offset`. `out_faces` gets the outlines
    /// of the cut faces, seven numbers for each segment: which face, and both ends. `E0484` when
    /// the plane cuts nothing or lies on a face.
    pub fn section(
        &mut self,
        h: usize,
        axis: usize,
        offset: f64,
        keep_above: bool,
        out_faces: &mut Vec<f64>,
    ) -> Result<usize> {
        called("section", || {
            require_plane(axis, offset)?;
            let shape = self.at(h)?.clone();
            if shape.is_null() {
                fail!("the shape to section is null");
            }
            // Whether a face that lies on the plane is cut material or was there before cannot be told.
            if any_face_on_plane(&shape, axis, offset)? {
                fail!(
                    whole "E0484: the section plane coincides with a planar face of the part — move it \
                     slightly off the face (e.g. by 0.01mm)"
                );
            }
            let solids: Vec<Shape> = Explorer::find(&shape, ShapeEnum::Solid).collect();
            if solids.is_empty() {
                fail!(whole "E0484: the part has no solid to section");
            }
            // The half space: the box of the part, grown, and cut at the plane on the side that stays.
            let (lo, hi) = tight_box(&shape)?;
            let [dx, dy, dz] = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
            let margin = 1.0 + 0.01 * (dx * dx + dy * dy + dz * dz).sqrt();
            let mut b0 = lo.map(|v| v - margin);
            let mut b1 = hi.map(|v| v + margin);
            if keep_above {
                b0[axis] = offset;
            } else {
                b1[axis] = offset;
            }
            if b1[axis] - b0[axis] <= 1e-9 {
                fail!(whole "E0484: the section plane leaves no material on the kept side");
            }
            let [x0, y0, z0] = b0;
            let [x1, y1, z1] = b1;
            let half =
                MakeBox::from_corners(&Pnt::new(x0, y0, z0), &Pnt::new(x1, y1, z1)).solid()?;
            let half = half.as_shape().clone();
            let mut cap = None;
            for face in Explorer::find(&half, ShapeEnum::Face) {
                work::tick();
                if face_on_plane(&face, axis, offset)? {
                    cap = Some(face);
                    break;
                }
            }
            let Some(cap) = cap else {
                fail!("internal: the half-space box has no face on the plane");
            };

            let mut kept: Vec<Shape> = Vec::new();
            let mut cut_faces: Vec<Shape> = Vec::new();
            for solid in &solids {
                work::tick();
                let (slo, shi) = tight_box(solid)?;
                let (whole, dropped) = if keep_above {
                    (
                        slo[axis] >= offset + SECTION_PLANE_TOL,
                        shi[axis] <= offset + SECTION_PLANE_TOL,
                    )
                } else {
                    (
                        shi[axis] <= offset - SECTION_PLANE_TOL,
                        slo[axis] >= offset - SECTION_PLANE_TOL,
                    )
                };
                if whole {
                    kept.push(solid.clone());
                    continue;
                }
                if dropped {
                    continue;
                }
                let made = boolean(Operation::Common, &[solid.clone(), half.clone()])?;
                let result = made.shape();
                require_volume_of(Operation::Common, &[solid.clone(), half.clone()], result)?;
                // A solid that reaches well past the plane has material on the side that stays.
                let reaches = slo[axis] < offset - 1e-4 && shi[axis] > offset + 1e-4;
                if reaches && !Explorer::new(result, ShapeEnum::Solid, ShapeEnum::Shape).more() {
                    fail!(code "E0417", "the geometry kernel returned a wrong solid: nothing of a solid \
                           that the plane goes through");
                }
                let mut faces = IndexedMapOfShape::default();
                top_exp::map_shapes(result, ShapeEnum::Face, &mut faces);
                for face in made.modified(&cap) {
                    work::tick();
                    if faces.contains(&face)
                        && face.shape_type() == ShapeEnum::Face
                        && face_on_plane(&face, axis, offset)?
                    {
                        cut_faces.push(face);
                    }
                }
                kept.extend(Explorer::find(result, ShapeEnum::Solid));
            }
            if cut_faces.is_empty() || kept.is_empty() {
                fail!(
                    whole "E0484: the section plane cuts no material (it misses every solid of the \
                     part, or passes through a gap between bodies)"
                );
            }
            for (i, face) in cut_faces.iter().enumerate() {
                work::tick();
                for edge in Explorer::find(face, ShapeEnum::Edge) {
                    work::tick();
                    section_edge(&Edge::from_shape_unchecked(edge), i as f64, out_faces)?;
                }
            }
            let kept = compound_of(kept)?;
            self.push(kept, FaceHist::default())
        })
    }

    /// Whether that plane lies on a flat face of `h`.
    pub fn section_plane_on_face(&mut self, h: usize, axis: usize, offset: f64) -> Result<bool> {
        called("section_plane_on_face", || {
            require_plane(axis, offset)?;
            let shape = self.at(h)?;
            if shape.is_null() {
                fail!("the shape to probe is null");
            }
            // The test that `section` refuses with.
            any_face_on_plane(shape, axis, offset)
        })
    }

    /// The curves in which that plane cuts `h`.
    pub fn section_curves(&mut self, h: usize, axis: u8, offset: f64) -> Result<Vec<f64>> {
        called("section_curves", || {
            if axis > 2 || !offset.is_finite() {
                fail!("axis 0..2 and a finite offset");
            }
            let shape = self.at(h)?;
            if shape.is_null() {
                fail!("the shape is null");
            }
            let along = |i: u8, v: f64| if axis == i { v } else { 0.0 };
            let o = Pnt::new(along(0, offset), along(1, offset), along(2, offset));
            let n = Dir::new(along(0, 1.0), along(1, 1.0), along(2, 1.0))?;
            let mut cut = SectionApi::with_plane(shape.clone(), &Pln::from_pnt_dir(o, n), false)?;
            cut.set_approximation(true);
            cut.set_run_parallel(false);
            cut.set_non_destructive(true);
            cut.build();
            if !cut.is_done() {
                fail!("the section failed");
            }
            let mut edges = IndexedMapOfShape::default();
            top_exp::map_shapes(cut.shape(), ShapeEnum::Edge, &mut edges);
            let mut out = Vec::new();
            for i in 1..=edges.extent() {
                work::tick();
                let edge = Edge::from_shape_unchecked(edges.find_key(i).clone());
                if degenerated(&edge) {
                    continue;
                }
                let c = CurveAdaptor::from(BRepAdaptorCurve::new(&edge)?);
                let (a, b) = (c.first_parameter(), c.last_parameter());
                let mut points = Vec::new();
                if c.get_type() == CurveType::Line {
                    out.push(0.0);
                    points.extend([c.d0(a)?, c.d0(b)?]);
                } else {
                    if c.get_type() == CurveType::Circle {
                        let circle = c.circle()?;
                        let at = circle.location();
                        out.extend([1.0, at.x(), at.y(), at.z(), circle.radius()]);
                    } else {
                        out.push(2.0);
                    }
                    let q = QuasiUniformDeflection::new(&c, 1e-4, a, b, Continuity::C1)?;
                    let n = if q.is_done() { q.nb_points()? } else { 0 };
                    if (17..=4001).contains(&n) {
                        for k in 1..=n {
                            work::tick();
                            points.push(q.value(k)?);
                        }
                    } else {
                        let m = if n > 4001 { 4001 } else { 17 };
                        for k in 0..m {
                            work::tick();
                            let u = a + (b - a) * f64::from(k) / f64::from(m - 1);
                            points.push(c.d0(u)?);
                        }
                    }
                }
                out.push(points.len() as f64);
                for p in points {
                    work::tick();
                    out.extend([p.x(), p.y(), p.z()]);
                }
            }
            Ok(out)
        })
    }

    /// The outline of plate `h`, for cutting it out of a sheet.
    pub fn laser_profile(&mut self, h: usize) -> Result<Vec<f64>> {
        called("laser profile", || plate_outline(self.at(h)?))
    }
}
