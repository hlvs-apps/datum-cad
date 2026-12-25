//! Drawings, sections and outlines.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

// For what is only declared here.
use occt_hlr as _;

use occt_bndbase::BndBox;
use occt_bop::{Operation, SectionApi};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, CurveAdaptor, WireExplorer};
use occt_brepbnd::add_optimal;
use occt_brepbuilder::tools::outer_wire;
use occt_extrema::gcpnts::{QuasiUniformDeflection, UniformAbscissa};
use occt_geom::Shape as Continuity;
use occt_geom::{CurveType, SurfaceType};
use occt_gp::{Dir, Pln, Pnt};
use occt_prim::api::MakeBox;
use occt_shapeupgrade::UnifySameDomain;
use occt_topo::brep::tool::{degenerated, is_closed, pnt};
use occt_topo::{
    top_exp, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex, Wire,
};

use crate::booleans::{boolean, compound_of};
use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, not_yet, Answer, Result};
use crate::history::FaceHist;
use crate::profiles::drawn;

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
                points.push(q.value(i)?);
            }
        } else {
            let even = UniformAbscissa::with_nb_points(&c, SECTION_MAX_POINTS, first, last, -1.0)?;
            if !even.is_done() || even.nb_points()? < 2 {
                fail!("a cut-face boundary edge could not be tessellated");
            }
            for i in 1..=even.nb_points()? {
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
    let cut = boolean(Operation::Cut, &[a.clone(), b.clone()])?;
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
        not_yet("swept_outline")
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
        not_yet("project_hlr")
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
        not_yet("project_hlr_bodies")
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
                // A solid that reaches well past the plane has material on the side that stays.
                let reaches = slo[axis] < offset - 1e-4 && shi[axis] > offset + 1e-4;
                if reaches && !Explorer::new(result, ShapeEnum::Solid, ShapeEnum::Shape).more() {
                    fail!(code "E0417", "the geometry kernel returned a wrong solid: nothing of a solid \
                           that the plane goes through");
                }
                let mut faces = IndexedMapOfShape::default();
                top_exp::map_shapes(result, ShapeEnum::Face, &mut faces);
                for face in made.modified(&cap) {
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
                for edge in Explorer::find(face, ShapeEnum::Edge) {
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
                            points.push(q.value(k)?);
                        }
                    } else {
                        let m = if n > 4001 { 4001 } else { 17 };
                        for k in 0..m {
                            let u = a + (b - a) * f64::from(k) / f64::from(m - 1);
                            points.push(c.d0(u)?);
                        }
                    }
                }
                out.push(points.len() as f64);
                for p in points {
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
