//! Boxes and extents.

use std::pin::Pin;

use occt_bnd::brep_bnd_lib;
use occt_bndbase::uv_bounds::uv_bounds;
use occt_bndbase::BndBox;
use occt_brepbnd::{add_snug, add_tight};
use occt_convert::geom_convert::{curve_to_bspline_curve, surface_to_bspline_surface};
use occt_convert::ParameterisationType;
use occt_geom::{Curve, HCurve, HSurface, RectangularTrimmedSurface, Surface, TrimmedCurve};
use occt_gp::{Dir, Pnt, XYZ};
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::{Edge, Explorer, Face, Shape, ShapeEnum, Vertex};

use crate::boxes::Aabb;
use crate::context::OcctCtx;
use crate::error::{called, fail, Answer, Result};
use crate::primitives::finite;
use crate::types::BBoxResult;

/// Adds to `out` the box of `s` that `add` gives from the exact geometry. A mesh without surfaces has
/// none, and gets that of its triangles. (Never the triangles where there are surfaces: a coarse mesh on
/// a shape would make its box too large.)
fn box_of(s: &Shape, add: impl Fn(&Shape, &mut BndBox) -> Answer<()>) -> Answer<BndBox> {
    let mut out = BndBox::default();
    add(s, &mut out)?;
    if out.is_void() {
        brep_bnd_lib::add(s, &mut out, true)?;
    }
    if out.is_void() {
        fail!("the shape has an empty bounding box");
    }
    Ok(out)
}

/// A box that holds `s` with its tolerances. It may be larger.
pub(crate) fn wide_box(s: &Shape) -> Answer<BndBox> {
    box_of(s, |s, out| Ok(brep_bnd_lib::add(s, out, false)?))
}

/// A box that holds `s` with its tolerances, no more than about a thousandth of its size too large.
fn close_box(s: &Shape) -> Answer<BndBox> {
    box_of(s, |s, out| Ok(add_snug(s, out)?))
}

/// The box of the geometry of `s`, without its tolerances, no more than about a ten thousandth of its size too large.
pub(crate) fn tight_box(s: &Shape) -> Answer<BndBox> {
    box_of(s, |s, out| Ok(add_tight(s, out)?))
}

fn told(b: &BndBox) -> Answer<BBoxResult> {
    let (min_x, min_y, min_z, max_x, max_y, max_z) = b.get()?;
    if !finite(&[min_x, min_y, min_z, max_x, max_y, max_z]) {
        fail!("measured a non-finite corner");
    }
    Ok(BBoxResult {
        min_x,
        min_y,
        min_z,
        max_x,
        max_y,
        max_z,
    })
}

/// A box that holds shape `h`.
pub fn measure_bbox(ctx: Pin<&mut OcctCtx>, h: usize) -> Result<BBoxResult> {
    called("measure_bbox", || told(&close_box(ctx.shape(h)?)?))
}

/// The box of the geometry of shape `h`: for a size that is told to the user.
pub fn measure_bbox_tight(ctx: Pin<&mut OcctCtx>, h: usize) -> Result<BBoxResult> {
    called("measure_bbox_tight", || told(&tight_box(ctx.shape(h)?)?))
}

impl OcctCtx {
    /// How long the box of `h` is along a direction (mm).
    pub fn bounding_extent(&mut self, h: usize, dx: f64, dy: f64, dz: f64) -> Result<f64> {
        called("bounding_extent", || {
            if !finite(&[dx, dy, dz]) || XYZ::new(dx, dy, dz).modulus() < 1e-12 {
                fail!("the direction must be finite and non-zero");
            }
            let along = Dir::new(dx, dy, dz)?;
            let b = told(&close_box(self.shape(h)?)?)?;
            // The corners that are farthest out both ways.
            let reach = |d: f64, low: f64, high: f64| d.abs() * (high - low);
            Ok(reach(along.x(), b.min_x, b.max_x)
                + reach(along.y(), b.min_y, b.max_y)
                + reach(along.z(), b.min_z, b.max_z))
        })
    }

    /// What of `h` is no solid (faces outside of solids, edges outside of faces, corners outside of
    /// edges): `[1 there is any, 1 all of it has a proven box, that box]`.
    pub fn loose_geometry(&self, h: usize, out: &mut Vec<f64>) -> Result<()> {
        called("loose_geometry", || {
            let s = self.shape(h)?;
            let mut loose: Vec<Shape> = Vec::new();
            for (kind, holder) in [
                (ShapeEnum::Face, ShapeEnum::Solid),
                (ShapeEnum::Edge, ShapeEnum::Face),
                (ShapeEnum::Vertex, ShapeEnum::Edge),
            ] {
                loose.extend(Explorer::new(s, kind, holder));
            }
            // (The curves and corners of a face may lie beside it.)
            let parts = loose.iter().flat_map(|part| {
                let kinds = [ShapeEnum::Face, ShapeEnum::Edge, ShapeEnum::Vertex];
                kinds
                    .into_iter()
                    .flat_map(|kind| Explorer::find(part, kind))
            });
            let mut around: Option<Aabb> = None;
            let mut proven = true;
            for part in parts {
                work::tick();
                match proven_box(&part)? {
                    Proven::Box(own) => around = Some(around.map_or(own, |all| all.with(&own))),
                    Proven::Nothing => {}
                    Proven::No => {
                        proven = false;
                        break;
                    }
                }
            }
            let around = around.filter(|_| proven);
            out.extend([loose.is_empty(), around.is_none()].map(|no| f64::from(u8::from(!no))));
            let (low, high) = around.map_or(([0.0; 3], [0.0; 3]), |b| (b.low, b.high));
            out.extend(low.into_iter().chain(high));
            Ok(())
        })
    }
}

/// What is known of where a vertex, an edge or a face lies.
enum Proven {
    /// No point of it is outside of this, its tolerance counted.
    Box(Aabb),
    /// It is an edge without length: all of it is its vertex.
    Nothing,
    No,
}

/// Each span of a spline is cut into so many before its poles are taken: the poles of a short piece are close to it.
const CUTS: usize = 4;

/// A box that holds a vertex, an edge or a face. (The kernel boxes some curves and surfaces by points on them, and adds
/// what it guesses to lie between those.)
///
/// A spline lies within the box of its poles, and every other curve and surface but the parallel of one is a spline
/// exactly. Its rounding is far below the tolerance, by which the box grows.
fn proven_box(part: &Shape) -> Answer<Proven> {
    let (poles, tolerance) = match part.shape_type() {
        ShapeEnum::Vertex => {
            let vertex = Vertex::from_shape_unchecked(part.clone());
            (
                Some(vec![tool::pnt(&vertex)]),
                tool::tolerance_vertex(&vertex),
            )
        }
        ShapeEnum::Edge => {
            let edge = Edge::from_shape_unchecked(part.clone());
            if tool::degenerated(&edge) {
                return Ok(Proven::Nothing);
            }
            let (curve, from, to) = tool::curve_transformed(&edge)?;
            let poles = curve.and_then(|curve| curve_poles(curve, from, to));
            (poles, tool::tolerance_edge(&edge))
        }
        _ => {
            let face = Face::from_shape_unchecked(part.clone());
            let poles = match tool::surface_transformed(&face)? {
                Some(surface) => surface_poles(surface, uv_bounds(&face)?),
                None => None,
            };
            (poles, tool::tolerance_face(&face))
        }
    };
    let Some(poles) = poles.filter(|p| !p.is_empty()) else {
        return Ok(Proven::No);
    };
    let poles: Vec<XYZ> = poles.into_iter().map(Pnt::xyz).collect();
    let mut around = Aabb::of(&poles);
    for k in 0..3 {
        around.low[k] -= tolerance;
        around.high[k] += tolerance;
    }
    let known = around.low.iter().chain(&around.high).all(|x| x.is_finite());
    Ok(if known {
        Proven::Box(around)
    } else {
        Proven::No
    })
}

/// The poles of this part of a curve as a spline. `None` for what is no spline exactly, and where the part reaches past
/// the end of its curve.
fn curve_poles(curve: HCurve, from: f64, to: f64) -> Option<Vec<Pnt>> {
    if !is_spline(&curve) {
        return None;
    }
    let part = TrimmedCurve::new(curve, from, to, true, false).ok()?;
    let mut spline =
        curve_to_bspline_curve(&part.into(), ParameterisationType::TgtThetaOver2).ok()?;
    let (knots, mults) = cuts(spline.knots());
    spline.insert_knots(&knots, &mults, 0.0, true).ok()?;
    Some(spline.poles().to_vec())
}

fn surface_poles(surface: HSurface, (u0, u1, v0, v1): (f64, f64, f64, f64)) -> Option<Vec<Pnt>> {
    fn is_exact(s: &Surface) -> bool {
        match s {
            Surface::Offset(_) => false,
            Surface::RectangularTrimmed(t) => is_exact(t.basis_surface()),
            Surface::LinearExtrusion(e) => is_spline(e.basis_curve()),
            Surface::Revolution(r) => is_spline(r.basis_curve()),
            _ => true,
        }
    }
    if !is_exact(&surface) {
        return None;
    }
    let part = RectangularTrimmedSurface::new(surface, u0, u1, v0, v1, true, true).ok()?;
    let mut spline = surface_to_bspline_surface(&part.into()).ok()?;
    let (knots, mults) = cuts(spline.u_knots());
    spline.insert_u_knots(&knots, &mults, 0.0, true).ok()?;
    let (knots, mults) = cuts(spline.v_knots());
    spline.insert_v_knots(&knots, &mults, 0.0, true).ok()?;
    Some(spline.poles().to_vec())
}

/// Whether a curve is a spline exactly.
fn is_spline(c: &Curve) -> bool {
    match c {
        Curve::Offset(_) => false,
        Curve::Trimmed(t) => is_spline(t.basis_curve()),
        _ => true,
    }
}

/// New knots inside of the spans between `knots`, with their multiplicities.
fn cuts(knots: &[f64]) -> (Vec<f64>, Vec<i32>) {
    let inside = |ends: &[f64]| {
        let (from, long) = (ends[0], ends[1] - ends[0]);
        (1..CUTS).map(move |k| from + long * k as f64 / CUTS as f64)
    };
    let cuts: Vec<f64> = knots.windows(2).flat_map(inside).collect();
    let once = vec![1; cuts.len()];
    (cuts, once)
}

#[cfg(test)]
mod tests {
    use occt_geom::GeomSurface;

    use super::*;
    use crate::context::empty_ctx;

    /// Curves and faces of every kind.
    fn bodies(ctx: &mut OcctCtx) -> Vec<usize> {
        let profile = [2.0, 0.0, 9.0, 0.0, 8.0, 4.0, 5.0, 7.0, 2.0, 5.0];
        let spline = ctx.profile_spline(&profile).unwrap();
        let ellipse = ctx.profile_ellipse(6.0, 2.5).unwrap();
        let mut made = vec![
            ctx.cylinder(4.0, 9.0).unwrap(),
            ctx.cone(5.0, 2.0, 7.0).unwrap(),
            ctx.sphere(6.0).unwrap(),
            ctx.extrude(spline, 5.0).unwrap(),
            ctx.extrude(ellipse, 5.0).unwrap(),
            ctx.revolve_profile(spline, 0.0, 0.0, 0.0, 1.0, 3.5)
                .unwrap(),
        ];
        let tool = ctx.box3(5.0, 6.0, 7.0).unwrap();
        for k in 0..made.len() {
            work::tick();
            let turned = ctx.rotate(made[k], 1.0, 0.3, -0.5, 0.6).unwrap();
            made.push(turned);
            made.push(ctx.cut(turned, tool).unwrap());
        }
        made
    }

    #[test]
    fn a_face_and_an_edge_lie_within_their_boxes() {
        let mut ctx = empty_ctx();
        let ctx = &mut *ctx.pin_mut();
        let mut kinds = std::collections::BTreeSet::new();
        for h in bodies(ctx) {
            work::tick();
            let s = ctx.at(h).unwrap().clone();
            for part in [ShapeEnum::Face, ShapeEnum::Edge]
                .into_iter()
                .flat_map(|kind| Explorer::find(&s, kind))
            {
                let around = match proven_box(&part).unwrap() {
                    Proven::Box(around) => around,
                    Proven::Nothing => continue,
                    Proven::No => panic!("no box of {part:?}"),
                };
                let mut points = Vec::new();
                if part.shape_type() == ShapeEnum::Face {
                    let face = Face::from_shape_unchecked(part.clone());
                    let (u0, u1, v0, v1) = uv_bounds(&face).unwrap();
                    let surface = tool::surface_transformed(&face).unwrap().unwrap();
                    kinds.insert(format!("{surface:?}").split('(').next().unwrap().to_owned());
                    for (i, j) in (0..=40).flat_map(|i| (0..=40).map(move |j| (i, j))) {
                        let at =
                            |from: f64, to: f64, k: i32| from + (to - from) * f64::from(k) / 40.0;
                        points.push(surface.d0(at(u0, u1, i), at(v0, v1, j)).unwrap().xyz());
                    }
                } else {
                    let edge = Edge::from_shape_unchecked(part.clone());
                    let (curve, from, to) = tool::curve_transformed(&edge).unwrap();
                    let curve = curve.unwrap();
                    for k in 0..=400 {
                        let at = from + (to - from) * f64::from(k) / 400.0;
                        points.push(occt_geom::GeomCurve::d0(&*curve, at).unwrap().xyz());
                    }
                }
                let seen = Aabb::of(&points);
                for k in 0..3 {
                    assert!(around.low[k] <= seen.low[k] && seen.high[k] <= around.high[k]);
                    // It is no larger than it has to be by more than a tenth of the part.
                    let size = (0..3)
                        .map(|k| seen.high[k] - seen.low[k])
                        .fold(0.0, f64::max);
                    let more = (seen.low[k] - around.low[k]).max(around.high[k] - seen.high[k]);
                    assert!(
                        more <= 0.1 * size + 1e-3,
                        "{more} more than {size}: {part:?}"
                    );
                }
            }
        }
        assert!(kinds.len() >= 6, "{kinds:?}");
    }
}
