//! What of a shape lies in a region, for `fillet_in` and for the loads and supports of a FEM.

use occt_bnd::BndBox;
use occt_bndbase::uv_bounds::uv_bounds;
use occt_bop::Operation;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbnd::add_optimal;
use occt_brepbuilder::make_edge::MakeVertex;
use occt_brepextrema::DistShapeShape;
use occt_classify::brep_class3d::SolidClassifier;
use occt_classify::fclass2d::FClass2d;
use occt_classify::inter::Inter;
use occt_extrema::gcpnts::AbscissaPoint;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::adaptor::GeomAdaptorCurve;
use occt_geom::lprop::SLProps;
use occt_geom::{CurveType, Shape as Continuity, SurfaceType};
use occt_gp::precision::confusion;
use occt_gp::{Pnt, Pnt2d, Vec3, XYZ};
use occt_parallel::work;
use occt_shapeanalysis::shape_analysis::curve::ShapeAnalysisCurve;
use occt_shapeanalysis::shape_analysis::surface::ShapeAnalysisSurface;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::map_shapes_and_ancestors;
use occt_topo::{Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, Shape, ShapeEnum, State};

use crate::booleans::{boolean, boolean_of_groups, compound_of};
use crate::bounds::wide_box;
use crate::context::OcctCtx;
use crate::error::{called, fail, Answer, Result};
use crate::history::faces_of;
use crate::integral::{area_integral, area_properties};
use crate::pairs::apart;
use crate::viewer::display::{meet_smoothly, normal_on_edge};
use crate::volumes::signed_volume;

/// How far (mm) a point may be off the surface of a region to lie on it.
const REGION_TOL: f64 = 1e-4;
/// The points looked at on a straight and on a curved edge, its ends among them.
const SAMPLES_LINE: usize = 9;
const SAMPLES_CURVE: usize = 33;
/// Below this (rad) two faces meet tangentially.
const TANGENT_ANGLE: f64 = 0.1;
/// The most crossings of one edge with the surface of a region that are looked at.
const MAX_CROSSINGS: usize = 10_000;
/// The points looked at inside of a face, in each direction.
const FACE_GRID: i32 = 9;

/// One solid of a region, with its classifier and a box around it.
struct RegionSolid {
    shape: Shape,
    side: SolidClassifier,
    around: BndBox,
}

impl RegionSolid {
    /// On which side of this solid `p` lies, on it within `tol`.
    fn state(&mut self, p: &Pnt, tol: f64) -> Answer<State> {
        if self.around.is_out_pnt(p) {
            return Ok(State::Out);
        }
        self.side.perform(p, tol)?;
        Ok(self.side.state())
    }

    /// Whether `p` lies in or on it. A point that cannot be told makes the region unusable.
    fn contains(&mut self, p: &Pnt) -> Answer<bool> {
        let state = self.state(p, REGION_TOL)?;
        if state == State::Unknown {
            fail!("E0483: a point could not be classified against the region (the region solid is likely malformed)");
        }
        Ok(state != State::Out)
    }
}

/// The solids of `region`, each of which must enclose a finite, positive volume. `tag` begins every error.
fn load_solids(region: &Shape, tag: &str, tol: f64) -> Answer<Vec<RegionSolid>> {
    let mut solids = Vec::new();
    for shape in Explorer::find(region, ShapeEnum::Solid) {
        work::tick();
        let volume = signed_volume(&shape)?;
        if !volume.is_finite() || volume <= 0.0 {
            fail!("{tag}a region solid has no positive volume (it is open or inverted)");
        }
        let mut around = wide_box(&shape)?;
        around.enlarge(tol);
        solids.push(RegionSolid {
            side: SolidClassifier::new(&shape)?,
            around,
            shape,
        });
    }
    if solids.is_empty() {
        fail!("{tag}the region is not a solid (it encloses no volume)");
    }
    Ok(solids)
}

/// The curve of `edge` where the edge stands, between its ends.
pub(crate) fn curve_of(edge: &Edge) -> Answer<Option<(GeomAdaptorCurve, f64, f64)>> {
    let (Some(curve), first, last) = bt::curve_transformed(edge)? else {
        return Ok(None);
    };
    if !(first.is_finite() && last.is_finite() && last > first) {
        return Ok(None);
    }
    let curve = GeomAdaptorCurve::with_bounds(&curve, first, last)?;
    Ok(Some((curve, first, last)))
}

/// How long a curve is, measured from knot to knot.
pub(crate) fn length_of(curve: &GeomAdaptorCurve) -> Answer<f64> {
    let spans = curve.spans(Continuity::CN)?;
    let (first, last) = (curve.first_parameter(), curve.last_parameter());
    Ok(AbscissaPoint::length_over(
        curve, &spans, first, last, None,
    )?)
}

/// Whether the whole of `edge` lies in or on the solid: the middle of every piece between its crossings with
/// the surface of the solid does. Points alone miss a short way out of a region that is not convex.
fn stays_inside(edge: &Edge, solid: &mut RegionSolid) -> Answer<bool> {
    let Some((curve, first, last)) = curve_of(edge)? else {
        return Ok(false);
    };
    let mut at = vec![first, last];
    let mut inter = Inter::new(&solid.shape, &curve, REGION_TOL)?;
    let mut seen = 0;
    while inter.more() {
        work::tick();
        seen += 1;
        if seen > MAX_CROSSINGS {
            return Ok(false);
        }
        let w = inter.point()?.w;
        if w.is_finite() && w > first && w < last {
            at.push(w);
        }
        inter.next()?;
    }
    at.sort_by(f64::total_cmp);
    for pair in at.windows(2) {
        work::tick();
        if pair[1] - pair[0] > 1e-12 && !solid.contains(&curve.value(0.5 * (pair[0] + pair[1]))?)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The points by which an edge is judged: their curve and their number. None for an edge without a curve.
fn samples(edge: &Edge) -> Option<(BRepAdaptorCurve, usize)> {
    let curve = BRepAdaptorCurve::new(edge).ok()?;
    if !(curve.first_parameter().is_finite() && curve.last_parameter().is_finite()) {
        return None;
    }
    let many = match curve.get_type() {
        CurveType::Line => SAMPLES_LINE,
        _ => SAMPLES_CURVE,
    };
    Some((curve, many))
}

/// The point `k` of `many` along `curve`.
fn sample(curve: &BRepAdaptorCurve, k: usize, many: usize) -> Answer<Pnt> {
    let (a, b) = (curve.first_parameter(), curve.last_parameter());
    Ok(curve.d0(a + (b - a) * k as f64 / (many - 1) as f64)?)
}

/// The edges of `solid` that lie entirely in or on one solid of `region`, between two faces that do not meet
/// tangentially, in the order of the kernel's map. `partial` takes the sharp ones that lie only partly in it.
pub(crate) fn edges_of_region(
    solid: &Shape,
    region: &Shape,
    mut partial: Option<&mut Vec<Edge>>,
) -> Answer<Vec<Edge>> {
    let mut solids = load_solids(region, "E0483: ", REGION_TOL)?;
    let mut edge_faces = IndexedDataMapOfShapeListOfShape::new();
    map_shapes_and_ancestors(solid, ShapeEnum::Edge, ShapeEnum::Face, &mut edge_faces);

    let mut selected = Vec::new();
    for i in 1..=edge_faces.extent() {
        work::tick();
        let edge = Edge::from_shape_unchecked(edge_faces.find_key(i).clone());
        if edge.is_null() || bt::degenerated(&edge) {
            continue;
        }
        // Two different faces: a seam lists its face twice.
        let mut faces: Vec<Face> = Vec::new();
        for face in edge_faces.find_from_index(i) {
            work::tick();
            if !faces.iter().any(|known| known.is_same(face)) {
                faces.push(Face::from_shape_unchecked(face.clone()));
            }
        }
        let [one, other] = faces.as_slice() else {
            continue;
        };
        let Some((curve, many)) = samples(&edge) else {
            continue;
        };
        let mut inside_some = false;
        let mut touches = false;
        for region in &mut solids {
            work::tick();
            let mut inside = true;
            let mut found = 0;
            for k in 0..many {
                work::tick();
                if region.contains(&sample(&curve, k, many)?)? {
                    found += 1;
                } else {
                    inside = false;
                    if partial.is_none() || found > 0 {
                        break;
                    }
                }
            }
            if inside && stays_inside(&edge, region)? {
                inside_some = true;
                break;
            }
            touches |= found > 0;
        }
        if !inside_some {
            if let Some(partial) = partial.as_deref_mut() {
                if touches && !meet_smoothly(&edge, one, other, TANGENT_ANGLE)? {
                    partial.push(edge);
                }
            }
            continue;
        }
        if !meet_smoothly(&edge, one, other, TANGENT_ANGLE)? {
            selected.push(edge);
        }
    }
    Ok(selected)
}

/// Whether `face` lies entirely in or on the solid: its edges by the rule for edges, and a grid of points
/// inside of it.
fn face_inside(face: &Face, solid: &mut RegionSolid) -> Answer<bool> {
    let around = wide_box(face)?;
    if solid.around.is_out(&around) {
        return Ok(false);
    }
    let mut any_edge = false;
    for edge in Explorer::find(face, ShapeEnum::Edge) {
        work::tick();
        let edge = Edge::from_shape_unchecked(edge);
        if bt::degenerated(&edge) {
            continue;
        }
        let Some((curve, many)) = samples(&edge) else {
            return Ok(false);
        };
        for k in 0..many {
            work::tick();
            if !solid.contains(&sample(&curve, k, many)?)? {
                return Ok(false);
            }
        }
        if !stays_inside(&edge, solid)? {
            return Ok(false);
        }
        any_edge = true;
    }
    if !any_edge {
        return Ok(false);
    }
    let (u0, u1, v0, v1) = uv_bounds(face)?;
    let within = FClass2d::new(face, 1e-9)?;
    let surface = BRepAdaptorSurface::new(face, true)?;
    let at = |a: f64, b: f64, i: i32| a + (b - a) * f64::from(i) / f64::from(FACE_GRID + 1);
    for i in 1..=FACE_GRID {
        work::tick();
        for j in 1..=FACE_GRID {
            work::tick();
            let (u, v) = (at(u0, u1, i), at(v0, v1, j));
            if within.perform(&Pnt2d::new(u, v), true)? == State::In
                && !solid.contains(&surface.d0(u, v)?)?
            {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// The solids of a region, so that no surface lies in two of them: those that overlap, nest or touch are
/// replaced by the solids of their union. Else surface inside of two would count twice.
fn disjoint(kept: &OcctCtx, solids: &[RegionSolid]) -> Answer<Vec<Shape>> {
    // Each names the first of its group.
    let mut group: Vec<usize> = (0..solids.len()).collect();
    for i in 0..solids.len() {
        work::tick();
        for j in i + 1..solids.len() {
            work::tick();
            if group[i] == group[j] || solids[i].around.is_out(&solids[j].around) {
                continue;
            }
            let a = kept.operands.of(&solids[i].shape)?;
            let b = kept.operands.of(&solids[j].shape)?;
            if apart(&a, &b, 1e-6)? && !a.holds(&b)? && !b.holds(&a)? {
                continue;
            }
            let (keep, gone) = (group[i].min(group[j]), group[i].max(group[j]));
            for g in &mut group {
                work::tick();
                if *g == gone {
                    *g = keep;
                }
            }
        }
    }
    let mut out = Vec::new();
    for first in 0..solids.len() {
        work::tick();
        let members: Vec<Shape> = (0..solids.len())
            .filter(|&i| group[i] == first)
            .map(|i| solids[i].shape.clone())
            .collect();
        match members.len() {
            0 => {}
            1 => out.extend(members),
            _ => {
                let merged = boolean(Operation::Fuse, &members)?;
                let before = out.len();
                out.extend(Explorer::find(merged.shape(), ShapeEnum::Solid));
                if out.len() == before {
                    fail!("the union of the region's overlapping solids has no solid");
                }
            }
        }
    }
    Ok(out)
}

/// The smallest distance from `p` to `s`, and where on `s`, if it is within `reach`.
fn near_point(p: &Pnt, s: &Shape, reach: f64) -> Answer<Option<Pnt>> {
    let mut around = wide_box(s)?;
    around.enlarge(reach);
    if around.is_void() || around.is_out_pnt(p) {
        return Ok(None);
    }
    let corner: Shape = MakeVertex::new(p).into();
    let found = DistShapeShape::new(&corner, s, ExtFlag::MinMax, ExtAlgo::Grad, 1)?;
    if !found.is_done() || found.nb_solution() < 1 || found.value()? > reach {
        return Ok(None);
    }
    Ok(Some(found.point_on_shape2(1)?))
}

impl OcctCtx {
    /// How many edges `round_in` would take.
    pub fn edges_in_region(&mut self, h: usize, region: usize) -> Result<usize> {
        called("edges_in_region", || {
            let (solid, region) = (self.at(h)?, self.at(region)?);
            if solid.is_null() || region.is_null() {
                fail!("the solid or the region is null");
            }
            Ok(edges_of_region(solid, region, None)?.len())
        })
    }

    /// By point (x, y and z each): 0 outside of every solid of `region`, 1 within `tol` (mm) of its
    /// surface, 2 inside.
    pub fn classify_points(&mut self, region: usize, pts: &[f64], tol: f64) -> Result<Vec<u8>> {
        called("classify_points", || {
            if !(tol.is_finite() && tol > 0.0) {
                fail!("the tolerance must be positive and finite");
            }
            if !pts.len().is_multiple_of(3) {
                fail!("malformed point buffer");
            }
            let mut solids = load_solids(self.shape(region)?, "", tol)?;
            let mut out = Vec::with_capacity(pts.len() / 3);
            for (i, p) in pts.as_chunks::<3>().0.iter().enumerate() {
                work::tick();
                if !p.iter().all(|v| v.is_finite()) {
                    fail!("point {i} is not finite");
                }
                let p = Pnt::new(p[0], p[1], p[2]);
                // Over several solids inside wins over on, on over outside.
                let mut code = 0;
                for solid in &mut solids {
                    work::tick();
                    match solid.state(&p, tol)? {
                        State::Unknown => fail!("point {i} could not be classified against the region (the region solid is likely malformed)"),
                        State::In => {
                            code = 2;
                            break;
                        }
                        State::On => code = 1,
                        State::Out => {}
                    }
                }
                out.push(code);
            }
            Ok(out)
        })
    }

    /// The faces of `h` that lie in or on one solid of `region`, six numbers each: the place in the
    /// face map, the centre, the area and how far that may be off.
    pub fn faces_in_region(&mut self, h: usize, region: usize, out: &mut Vec<f64>) -> Result<()> {
        called("faces_in_region", || {
            let shape = self.shape(h)?;
            let mut solids = load_solids(self.at(region)?, "", REGION_TOL)?;
            let faces = faces_of(shape);
            if faces.extent() == 0 {
                fail!("the shape has no faces");
            }
            for i in 1..=faces.extent() {
                work::tick();
                let face = Face::from_shape_unchecked(faces.find_key(i).clone());
                let mut inside = false;
                for solid in &mut solids {
                    work::tick();
                    if face_inside(&face, solid)? {
                        inside = true;
                        break;
                    }
                }
                if inside {
                    let measured = area_properties(&face)?;
                    let c = measured.centre;
                    let area = measured.mass;
                    out.extend([(i - 1) as f64, c.x(), c.y(), c.z(), area.value, area.error]);
                }
            }
            Ok(())
        })
    }

    /// What the faces of `h` share with the solids of `region`: the area, how far that may be off,
    /// and its box; zeros when there is nothing.
    pub fn region_overlap(&mut self, h: usize, region: usize, out: &mut Vec<f64>) -> Result<()> {
        called("region_overlap", || {
            let (part, region) = (self.at(h)?, self.at(region)?);
            if part.is_null() || region.is_null() {
                fail!("the part or the region is null");
            }
            let faces: Vec<Shape> = Explorer::find(part, ShapeEnum::Face).collect();
            if faces.is_empty() {
                fail!("the part has no faces");
            }
            let faces = compound_of(faces)?;
            let solids = load_solids(region, "", REGION_TOL)?;
            let (mut area, mut error) = (0.0, 0.0);
            let mut around = BndBox::default();
            for solid in disjoint(self, &solids)? {
                work::tick();
                let common =
                    boolean_of_groups(Operation::Common, vec![faces.clone()], vec![solid])?;
                let shared = common.shape();
                if shared.is_null() {
                    continue;
                }
                let part = area_integral(shared)?;
                if !part.value.is_finite() {
                    fail!("the overlap area is not finite");
                }
                error += part.error;
                if part.value > 0.0 {
                    area += part.value;
                    add_optimal(shared, &mut around, false, false)?;
                }
            }
            out.extend([area, error]);
            if area > 0.0 && !around.is_void() {
                let (x0, y0, z0, x1, y1, z1) = around.get()?;
                out.extend([x0, y0, z0, x1, y1, z1]);
            } else {
                out.extend([0.0; 6]);
            }
            Ok(())
        })
    }

    /// How `h` bends within `reach` (mm) of a point: the smallest radius of a curved face (0: all
    /// are flat), and 1 when a sharp inner edge is there, else 0.
    pub fn surface_curvature_near(
        &mut self,
        h: usize,
        x: f64,
        y: f64,
        z: f64,
        reach: f64,
        out: &mut Vec<f64>,
    ) -> Result<()> {
        called("surface_curvature_near", || {
            let shape = self.shape(h)?;
            if !([x, y, z, reach].iter().all(|v| v.is_finite()) && reach > 0.0) {
                fail!("a non-finite point or a reach that is not > 0");
            }
            let p = Pnt::new(x, y, z);
            let faces = faces_of(shape);
            if faces.extent() == 0 {
                fail!("the shape has no faces");
            }
            let mut radius = 0.0;
            for i in 1..=faces.extent() {
                work::tick();
                let face = Face::from_shape_unchecked(faces.find_key(i).clone());
                if BRepAdaptorSurface::new(&face, true)?.get_type() == SurfaceType::Plane {
                    continue;
                }
                let Some(q) = near_point(&p, &face, reach)? else {
                    continue;
                };
                // The curvature is the same wherever the face stands.
                let (Some(surface), place) = bt::surface(&face) else {
                    continue;
                };
                let q = q.transformed(&place.transformation().inverted()?);
                let uv = ShapeAnalysisSurface::new(surface.clone())?.value_of_uv(q, confusion())?;
                let mut props = SLProps::new(surface, 2, confusion())?;
                props.set_parameters(uv.x(), uv.y())?;
                if !props.is_curvature_defined()? {
                    continue;
                }
                let c = props.curvatures()?;
                let k = c.min.abs().max(c.max.abs());
                if k.is_finite() && k > 1e-9 && (radius == 0.0 || 1.0 / k < radius) {
                    radius = 1.0 / k;
                }
            }

            let mut sharp = false;
            let mut edge_faces = IndexedDataMapOfShapeListOfShape::new();
            map_shapes_and_ancestors(shape, ShapeEnum::Edge, ShapeEnum::Face, &mut edge_faces);
            for i in 1..=edge_faces.extent() {
                work::tick();
                let edge = Edge::from_shape_unchecked(edge_faces.find_key(i).clone());
                let [f1, f2] = edge_faces.find_from_index(i).as_slice() else {
                    continue;
                };
                if bt::degenerated(&edge) || f1.is_same(f2) {
                    continue;
                }
                let Some(q) = near_point(&p, &edge, reach)? else {
                    continue;
                };
                let Some((curve, first, last)) = curve_of(&edge)? else {
                    continue;
                };
                let (t, on, _) =
                    ShapeAnalysisCurve::new().project_adaptor(&curve, &q, confusion(), true)?;
                let part = ((t - first) / (last - first)).clamp(0.0, 1.0);
                let f1 = Face::from_shape_unchecked(f1.clone());
                let f2 = Face::from_shape_unchecked(f2.clone());
                let (Some(n1), Some(n2)) = (
                    normal_on_edge(&edge, &f1, part)?,
                    normal_on_edge(&edge, &f2, part)?,
                ) else {
                    continue;
                };
                if n1.crossed(n2).modulus().atan2(n1.dot(n2)) < TANGENT_ANGLE {
                    continue;
                }
                let way: XYZ = n1 - n2;
                if way.modulus() <= 1e-9 {
                    continue;
                }
                let way = way * (f64::min(1e-2, 0.1 * reach) / way.modulus());
                let probe = on.translated(&Vec3::new(way.x(), way.y(), way.z()));
                let mut side = SolidClassifier::new(shape)?;
                side.perform(&probe, confusion())?;
                if side.state() == State::In {
                    sharp = true;
                    break;
                }
            }
            out.extend([radius, if sharp { 1.0 } else { 0.0 }]);
            Ok(())
        })
    }
}
