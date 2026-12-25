//! Flat faces in the plane z = 0, and the solids that are drawn or turned from them.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

// For what is only declared here.
use occt_fillet2d as _;

use std::f64::consts::PI;
use std::sync::Arc;

use occt_approx::interpolate::GeomApiInterpolate;
use occt_bndbase::BndBox;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_brepbnd::add_optimal;
use occt_brepbuilder::make_face::plane;
use occt_brepbuilder::{FaceError, MakeEdge, MakeFace, MakePolygon, MakeVertex};
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepbuilder2::make_edge::MakeEdgeP;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_extrema::geom_api::to_2d;
use occt_gce::gc::MakeArcOfCircle;
use occt_geom::{BezierCurve, Curve, Ellipse, GeomCurve, HCurve, HSurface, SurfaceType};
use occt_gp::precision::{confusion, p_confusion};
use occt_gp::{gp, Ax2, Ax3, Dir, Pln, Pnt, Trsf, Vec3};
use occt_int2d::InterCurveCurve;
use occt_prim::prism::MakePrism;
use occt_prim::MakeRevol;
use occt_topo::brep::tool::{degenerated, is_closed, pnt};
use occt_topo::{Edge, Explorer, Face, Orientation, Shape, ShapeEnum, Vertex, Wire};

use crate::brep::is_valid;
use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, not_yet, Answer, Result};
use crate::history::FaceHist;
use crate::primitives::{finite, positive, valid_positive_solid};
use crate::transforms::transformed;
use crate::volumes::signed_area;

/// The plane z = 0.
fn ground() -> HSurface {
    plane(&Pln::new(Ax3::from_ax2(&gp::XOY)))
}

/// The flat face that `wire` bounds.
pub(crate) fn flat_face(wire: &Wire) -> Answer<Shape> {
    match make_face_wire(wire, true)? {
        (FaceError::FaceDone, Some(face)) => Ok(face.into_shape()),
        (why, _) => fail!("could not build the section face ({why:?})"),
    }
}

/// The flat face inside the closed polygon through `corners`, the first of them not repeated.
pub(crate) fn polygon_face(corners: impl IntoIterator<Item = Pnt>) -> Answer<Shape> {
    let corners: Vec<Pnt> = corners.into_iter().collect();
    let polygon = MakePolygon::from_points(&corners, true)?;
    if !polygon.is_done() {
        fail!("could not build the section wire");
    }
    flat_face(polygon.wire()?)
}

/// The solid that `face` makes, drawn along `by`. (Of a copy: the kernel writes the curves on the new walls
/// into the edges it draws.)
pub(crate) fn drawn(face: &Shape, by: [f64; 3]) -> Answer<Shape> {
    let [x, y, z] = by;
    let solid = MakePrism::new(&private_copy(face)?, &Vec3::new(x, y, z), false, true)?.shape;
    if solid.is_null() {
        fail!("produced a null solid");
    }
    Ok(solid)
}

/// How many numbers a corner of an outline has: `[x, y, kind, ax, ay, bx, by]`. The edge from it is a line
/// (`kind` 0), the arc of a circle through a (1), or the Bezier curve with the control point a (2) or a and
/// b (3).
const CORNER: usize = 7;

/// The wire along one loop in the plane z = 0. `vertices` are those of the face so far: loops that touch in a
/// corner share it, or the kernel takes the face for one whose loops cross.
fn outline_wire(corners: &[[f64; CORNER]], vertices: &mut Vec<Vertex>) -> Answer<Wire> {
    if corners.len() < 2 {
        fail!("an outline needs at least 2 vertices");
    }
    if !finite(corners.as_flattened()) {
        fail!("non-finite outline value");
    }
    let loop_: Vec<Vertex> = (corners.iter())
        .map(|&[x, y, ..]| {
            let p = Pnt::new(x, y, 0.0);
            let known = vertices.iter().find(|v| pnt(v).distance(&p) <= confusion());
            known.cloned().unwrap_or_else(|| MakeVertex::new(&p))
        })
        .collect();
    vertices.extend(loop_.iter().cloned());
    let mut edges = Vec::with_capacity(corners.len());
    for (i, &[x, y, kind, ax, ay, bx, by]) in corners.iter().enumerate() {
        let j = (i + 1) % corners.len();
        let [p, a, b] = [(x, y), (ax, ay), (bx, by)].map(|(x, y)| Pnt::new(x, y, 0.0));
        let q = Pnt::new(corners[j][0], corners[j][1], 0.0);
        if p.distance(&q) <= confusion() {
            fail!("two consecutive outline vertices coincide");
        }
        let curve = if kind == 1.0 {
            let Ok(arc) = MakeArcOfCircle::pnt_pnt_pnt(&p, &a, &q) else {
                fail!("an outline arc is degenerate (its three points are collinear)");
            };
            Some(Curve::Trimmed(arc))
        } else if kind == 2.0 {
            Some(Curve::Bezier(BezierCurve::new(vec![p, a, q])?))
        } else if kind == 3.0 {
            Some(Curve::Bezier(BezierCurve::new(vec![p, a, b, q])?))
        } else {
            None
        };
        let edge = match curve {
            None => MakeEdge::from_vertices(&loop_[i], &loop_[j])?,
            Some(curve) => MakeEdgeP::curve_vertices(&Arc::new(curve), &loop_[i], &loop_[j])?,
        };
        edges.push(edge);
    }
    let wire = joined(edges)?;
    if !is_closed(&wire) {
        fail!("the outline wire is not closed");
    }
    Ok(wire)
}

/// `face`, when it is a valid one with an area.
fn sound_face(face: Shape) -> Answer<Shape> {
    if face.is_null() || !is_valid(&face)? {
        fail!("the outline face is not valid");
    }
    if !positive(&[signed_area(&face)?]) {
        fail!("the outline face has no area");
    }
    Ok(face)
}

/// The wire along these edges, each of which begins where the one before it ends.
fn joined(edges: impl IntoIterator<Item = MakeEdge>) -> Answer<Wire> {
    let mut wire = MakeWire::new();
    for edge in edges {
        if !edge.is_done() {
            fail!("could not build an outline edge ({:?})", edge.error());
        }
        wire.add_edge(edge.edge()?)?;
        if !wire.is_done() {
            fail!("the outline edges do not chain into one wire");
        }
    }
    Ok(wire.wire()?.clone())
}

/// The part of the plane z = 0 inside `wire`.
fn ground_face(wire: &Wire) -> Answer<Shape> {
    let face = MakeFace::surface_wire(&ground(), wire, true)?;
    if !face.is_done() {
        fail!("could not fill the closed profile ({:?})", face.error());
    }
    Ok(face.face_result()?.clone().into_shape())
}

/// `face`, facing up, when it is a valid flat face in a horizontal plane with one outline and an area.
fn finished_profile(mut face: Shape) -> Answer<Shape> {
    let loops = Explorer::find(&face, ShapeEnum::Wire).count();
    if loops != 1 {
        fail!("the result is not a single closed outline ({loops} loops)");
    }
    let surface = BRepAdaptorSurface::new(&Face::from_shape_unchecked(face.clone()), true)?;
    if surface.get_type() != SurfaceType::Plane {
        fail!("the result face is not planar");
    }
    let up = surface.plane()?.axis().direction().z();
    if (up.abs() - 1.0).abs() > 1e-9 {
        fail!("the result face left the section plane");
    }
    if (up < 0.0) != (face.orientation() == Orientation::Reversed) {
        face.reverse();
    }
    if !is_valid(&face)? {
        fail!("the result face is invalid (self-intersecting)");
    }
    // (It is negative when the outline runs the wrong way round.)
    if signed_area(&face)? <= 1e-9 {
        fail!("the result has no area");
    }
    Ok(face)
}

/// An error when the closed `curve` in the plane z = 0 crosses or touches itself elsewhere than where it
/// begins and ends.
fn meets_itself_only_at_its_ends(curve: &HCurve) -> Answer<()> {
    let Some(flat) = to_2d(curve, &Pln::new(Ax3::from_ax2(&gp::XOY)))? else {
        fail!("the curve does not lie in its plane");
    };
    let meets = InterCurveCurve::new_self(&flat, confusion())?;
    if !meets.is_done() || meets.nb_segments() > 0 {
        fail!("could not establish a simple outline (crossing or tangency)");
    }
    for at in meets.intersector().points() {
        let (a, b) = (at.param_on_first(), at.param_on_second());
        // A third branch through the ends is still an error: it meets them at another parameter.
        if (a.min(b) - curve.first_parameter()).abs() > p_confusion()
            || (a.max(b) - curve.last_parameter()).abs() > p_confusion()
        {
            fail!("the outline crosses itself between landmarks");
        }
    }
    Ok(())
}

/// `s`, when it is a flat face in the plane z = 0. Every edge has to lie there, which also tells of the plane.
pub(crate) fn section_face(s: &Shape) -> Answer<Face> {
    if s.is_null() || s.shape_type() != ShapeEnum::Face {
        fail!("the profile is not a face");
    }
    let face = Face::from_shape_unchecked(s.clone());
    let surface = BRepAdaptorSurface::new(&face, true)?;
    if surface.get_type() != SurfaceType::Plane {
        fail!("the profile is not planar");
    }
    let up = surface.plane()?.axis().direction().z().abs();
    let (_, _, z0, _, _, z1) = edges_box(s)?.get()?;
    if z0.abs() > 1e-7 || z1.abs() > 1e-7 || (up - 1.0).abs() > 1e-9 {
        fail!("the profile does not lie in the z = 0 plane");
    }
    Ok(face)
}

/// The box of the edges of `s`, without their tolerances. (The box of a flat face may be that of its range in u
/// and v, which is larger where these run askew.)
fn edges_box(s: &Shape) -> Answer<BndBox> {
    let mut out = BndBox::default();
    for edge in Explorer::find(s, ShapeEnum::Edge) {
        if !degenerated(&Edge::from_shape_unchecked(edge.clone())) {
            add_optimal(&edge, &mut out, false, false)?;
        }
    }
    if out.is_void() {
        fail!("the profile has no boundary");
    }
    Ok(out)
}

/// How far (mm) a profile may reach across the axis it is turned about.
const ACROSS_AXIS: f64 = 1e-6;

impl OcctCtx {
    /// The face inside one loop, seven numbers for each corner ([`CORNER`]). An arc is a true circle, so
    /// what is turned from it is a true torus or sphere.
    pub fn profile_outline(&mut self, pts: &[f64]) -> Result<usize> {
        called("profile_outline", || {
            let (corners, []) = pts.as_chunks::<CORNER>() else {
                fail!("an outline has seven numbers for each vertex");
            };
            let face = flat_face(&outline_wire(corners, &mut Vec::new())?)?;
            self.push(sound_face(face)?, FaceHist::New)
        })
    }

    /// The same with holes: the corners of all loops, and how many each has. The first is the outer one,
    /// counterclockwise; holes run clockwise.
    pub fn profile_area(&mut self, pts: &[f64], loops: &[usize]) -> Result<usize> {
        called("profile_area", || {
            let (mut corners, []) = pts.as_chunks::<CORNER>() else {
                fail!("an outline has seven numbers for each vertex");
            };
            let mut vertices = Vec::new();
            let mut wires = Vec::new();
            for &n in loops {
                let Some((loop_, rest)) = corners.split_at_checked(n) else {
                    fail!("a loop is longer than its vertices");
                };
                corners = rest;
                wires.push(outline_wire(loop_, &mut vertices)?);
            }
            let [outer, holes @ ..] = &wires[..] else {
                fail!("an area needs an outer loop");
            };
            let mut face = MakeFace::surface_wire(&ground(), outer, true)?;
            for hole in holes {
                face.add(hole)?;
            }
            let face = face.face_result()?.clone().into_shape();
            self.push(sound_face(face)?, FaceHist::New)
        })
    }

    /// Face `h` turned about the line through (`ax`, `ay`) along (`dx`, `dy`) in its plane, by `angle` (rad),
    /// and set so that this line is the Z axis: its point goes to the origin, its direction to +Z, and the
    /// profile to x >= 0, from where it turns counterclockwise. An error when it reaches across the axis.
    pub fn revolve_profile(
        &mut self,
        h: usize,
        ax: f64,
        ay: f64,
        dx: f64,
        dy: f64,
        angle: f64,
    ) -> Result<usize> {
        called("revolve_profile", || {
            if !finite(&[ax, ay, dx, dy]) {
                fail!("the axis point and direction must be finite");
            }
            let length = dx.hypot(dy);
            if length <= 1e-12 {
                fail!("the axis direction must be non-zero");
            }
            if !positive(&[angle]) || angle > 2.0 * PI + 1e-9 {
                fail!("the angle must be in (0, 2*pi] and finite");
            }
            let face = section_face(self.at(h)?)?;
            // The axis goes to +Z, what is to its right to +X, and what was up to -Y.
            let right = Dir::new(dy / length, -dx / length, 0.0)?;
            let from = Ax3::new(Pnt::new(ax, ay, 0.0), gp::DZ, right)?;
            let to = Ax3::new(gp::ORIGIN, Dir::new(0.0, -1.0, 0.0)?, gp::DX)?;
            let mut onto = Trsf::default();
            onto.set_displacement(&from, &to);
            let mut section = transformed(&face, &onto)?;
            let (low, _, _, high, _, _) = edges_box(&section)?.get()?;
            if low < -ACROSS_AXIS && high > ACROSS_AXIS {
                fail!(
                    "the profile crosses the revolve axis (it reaches {:.6} mm on one side and \
                     {high:.6} mm on the other); a revolved profile must lie on one side of its axis",
                    -low
                );
            }
            if high <= ACROSS_AXIS {
                let mut half = Trsf::default();
                half.set_rotation(&gp::OZ, PI);
                section = transformed(&section, &half)?;
            }
            let full = angle >= 2.0 * PI - 1e-12;
            let angle = if full { 2.0 * PI } else { angle };
            let solid = MakeRevol::new(&section, &gp::OZ, angle, false)?.shape;
            self.push(valid_positive_solid(solid)?, FaceHist::New)
        })
    }

    /// The face inside a polygon: x and y of each corner, counterclockwise, the first not repeated.
    pub fn profile(&mut self, pts: &[f64]) -> Result<usize> {
        called("profile", || {
            let (corners, []) = pts.as_chunks::<2>() else {
                fail!("polygon needs at least 3 (x, y) points");
            };
            if corners.len() < 3 {
                fail!("polygon needs at least 3 (x, y) points");
            }
            if !finite(pts) {
                fail!("non-finite polygon point");
            }
            let face = polygon_face(corners.iter().map(|&[x, y]| Pnt::new(x, y, 0.0)))?;
            self.push(face, FaceHist::New)
        })
    }

    /// Face `h` drawn up along Z.
    pub fn extrude(&mut self, h: usize, height: f64) -> Result<usize> {
        called("extrude", || {
            if !positive(&[height]) {
                fail!("height must be positive and finite");
            }
            let solid = drawn(self.shape(h)?, [0.0, 0.0, height])?;
            self.push(solid, FaceHist::New)
        })
    }

    /// The face inside an ellipse with these radii along X and Y. It begins at +X, whichever is the
    /// larger.
    pub fn profile_ellipse(&mut self, rx: f64, ry: f64) -> Result<usize> {
        called("ellipse_profile", || {
            if !positive(&[rx, ry]) {
                fail!("ellipse radii must be positive and finite");
            }
            // The kernel counts the angle of an ellipse from its longer axis.
            let (along, first) = if rx >= ry {
                (gp::DX, 0.0)
            } else {
                (gp::DY, -PI / 2.0)
            };
            let axes = Ax2::new(gp::ORIGIN, gp::DZ, along)?;
            let ellipse = Ellipse::new(axes, rx.max(ry), rx.min(ry))?;
            let whole = first + 2.0 * PI;
            let edge = MakeEdge::curve_params(&Arc::new(Curve::Ellipse(ellipse)), first, whole)?;
            let wire = joined([edge])?;
            self.push(finished_profile(ground_face(&wire)?)?, FaceHist::New)
        })
    }

    /// The face inside the closed cubic spline through 3 to 1024 points (x and y each), one edge from point to
    /// point. It is C2 but for its first point, where it is C1. An error when it crosses itself.
    pub fn profile_spline(&mut self, pts: &[f64]) -> Result<usize> {
        called("spline_profile", || {
            let points = match pts.as_chunks::<2>() {
                (points, []) if (3..=1024).contains(&points.len()) => points,
                _ => fail!("needs 3 to 1024 landmarks"),
            };
            if !finite(pts) {
                fail!("non-finite landmark");
            }
            let points: Vec<Pnt> = (points.iter()).map(|&[x, y]| Pnt::new(x, y, 0.0)).collect();
            let mut through = GeomApiInterpolate::new(&points, true, confusion())?;
            through.perform()?;
            if !through.is_done() {
                fail!("could not interpolate the landmarks");
            }
            let spline = through.curve()?;
            let knots = spline.knots().to_vec();
            let curve = Arc::new(Curve::BSpline(spline));
            meets_itself_only_at_its_ends(&curve)?;
            // One edge from knot to knot: each is a polynomial, which the kernel integrates exactly, and
            // the sections of a loft find each other by them.
            let spans = knots.windows(2);
            let edges = spans.map(|span| MakeEdge::curve_params(&curve, span[0], span[1]));
            let wire = joined(edges.collect::<std::result::Result<Vec<_>, _>>()?)?;
            self.push(finished_profile(ground_face(&wire)?)?, FaceHist::New)
        })
    }

    /// Face `h` with its outline moved outwards by `distance` (mm), corners rounded; inwards when
    /// negative. An error when nothing is left, or several outlines are.
    pub fn offset_profile(&mut self, h: usize, distance: f64) -> Result<usize> {
        not_yet("offset_profile")
    }

    /// Face `h` with the corners `[x, y, radius]*` rounded; without any, all corners at which the
    /// outline is not smooth, by `radius`.
    pub fn fillet_profile(&mut self, h: usize, radius: f64, corners: &[f64]) -> Result<usize> {
        not_yet("fillet_profile")
    }
}
