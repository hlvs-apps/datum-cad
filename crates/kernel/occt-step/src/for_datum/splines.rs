// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What `GeomToStep` can write of a shape (`step_file.cpp` of datum-occt).
//!
//! It has no word for an offset curve, though STEP has one, nor for a surface that is extruded or turned from one. It leaves
//! out a face it cannot write, and calls the file written. So a shape is written with a spline in the place of each such curve
//! and surface. The spline has the parameter of the curve, so that every edge keeps its line on every face. How far the two are
//! apart is measured between every two knots of either: the figure of the approximation says nothing about a spline that joins
//! two pieces more smoothly than the curve does.

use std::sync::Arc;

use occt_approx2::approx_surface::ApproxSurface;
use occt_bnd::brep_bnd_lib::uv_bounds;
use occt_brepbuilder2::modifier::{Modification, Modifier, NewSurface};
use occt_brepbuilder2::Error as BuildError;
use occt_brepadaptor::SurfaceAdaptor;
use occt_geom::geom2d::{Curve2d, HCurve2d};
use occt_geom::{
    BSplineCurve, BSplineSurface, Curve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface,
    Shape as Continuity, Surface, SurfaceOfLinearExtrusion, SurfaceOfRevolution,
};
use occt_geomfill::geom_convert_approx::GeomConvertApproxCurve;
use occt_gp::Pnt;
use occt_shapeprocess::shape_custom::apply_modifier;
use occt_topo::brep::{tool as brep_tool, CurveRepresentation};
use occt_topo::{top_exp, Edge, Face, IndexedDataMapOfShape, Location, Orientation, Shape, ShapeEnum, Vertex};

use crate::error::{Result, StepError};

/// How close (mm) a spline is asked to come, how close is good enough to ask no further, and how close it has to be.
const ASKED: f64 = 1e-6;
const GOOD: f64 = 1e-5;
const WITHIN: f64 = 1e-4;

/// Whether `GeomToStep_MakeCurve` has a word for a curve.
fn writes_curve(curve: &Curve) -> bool {
    match curve {
        Curve::Trimmed(t) => writes_curve(t.basis_curve()),
        Curve::Offset(_) => false,
        _ => true,
    }
}

fn writes_curve2d(curve: &Curve2d) -> bool {
    match curve {
        Curve2d::Trimmed(t) => writes_curve2d(t.basis_curve()),
        Curve2d::Offset(_) => false,
        _ => true,
    }
}

/// Whether `GeomToStep_MakeSurface` has a word for a surface.
fn writes_surface(surface: &Surface) -> bool {
    match surface {
        Surface::RectangularTrimmed(t) => writes_surface(t.basis_surface()),
        Surface::Offset(o) => writes_surface(o.basis_surface()),
        Surface::LinearExtrusion(e) => writes_curve(e.basis_curve()),
        Surface::Revolution(r) => writes_curve(r.basis_curve()),
        _ => true,
    }
}

fn too_far(what: &str, off: f64) -> StepError {
    StepError::raised(format!(
        "a STEP file has no word for {what} of this shape, and the spline in its place stays {off:.6} mm away from it (at most \
         {WITHIN:.4} mm are allowed)"
    ))
}

/// The parameters between which something is one smooth formula.
#[derive(Default)]
struct Joints(Vec<f64>);

impl Joints {
    /// The knots of a spline, with every turn of a periodic one from `first` to `last`.
    fn add_knots(&mut self, knots: &[f64], periodic: bool, first: f64, last: f64) {
        let (Some(&start), Some(&end)) = (knots.first(), knots.last()) else { return };
        let period = end - start;
        let turn = |x: f64| if periodic { ((x - start) / period).floor() } else { 0. };
        let (mut at, to) = (turn(first), turn(last));
        // A spline is never asked for more than a few turns.
        for _ in 0..1000 {
            if !(at <= to) {
                break;
            }
            self.0.extend(knots.iter().map(|k| k + at * period));
            at += 1.;
        }
    }

    fn add_curve(&mut self, curve: &Curve, first: f64, last: f64) {
        match curve {
            Curve::Trimmed(t) => self.add_curve(t.basis_curve(), first, last),
            Curve::Offset(o) => self.add_curve(o.basis_curve(), first, last),
            Curve::BSpline(s) => self.add_knots(s.knots(), s.is_periodic(), first, last),
            _ => {}
        }
    }

    /// The pieces from `first` to `last` between two joints, none of them shorter than `least`.
    fn pieces(mut self, first: f64, last: f64, least: f64) -> Vec<(f64, f64)> {
        self.0.extend([first, last]);
        self.0.sort_by(f64::total_cmp);
        self.0.dedup();
        let mut out = Vec::new();
        let mut from = first;
        for to in self.0 {
            let apart = to - from >= least && last - to >= least;
            if to > first && to <= last && (apart || to == last) {
                out.push((from, to));
                from = to;
            }
        }
        out
    }
}

/// The joints of a surface in both directions, over the parameters of `part`.
fn surface_joints(u: &mut Joints, v: &mut Joints, surface: &Surface, part: &GeomAdaptorSurface) {
    let (u0, u1, v0, v1) =
        (part.first_u_parameter(), part.last_u_parameter(), part.first_v_parameter(), part.last_v_parameter());
    match surface {
        Surface::RectangularTrimmed(t) => surface_joints(u, v, t.basis_surface(), part),
        Surface::Offset(o) => surface_joints(u, v, o.basis_surface(), part),
        Surface::LinearExtrusion(e) => u.add_curve(e.basis_curve(), u0, u1),
        Surface::Revolution(r) => v.add_curve(r.basis_curve(), v0, v1),
        Surface::BSpline(s) => {
            u.add_knots(s.u_knots(), s.is_u_periodic(), u0, u1);
            v.add_knots(s.v_knots(), s.is_v_periodic(), v0, v1);
        }
        _ => {}
    }
}

/// The most that `at_most(n)` finds with ever more places to look at, 2 to the `n` in each direction: until twice as many find
/// little more. Where that never comes to rest nothing is known, and it is infinite.
fn settled(least: u32, mut at_most: impl FnMut(u32) -> Result<f64>) -> Result<f64> {
    let mut off = at_most(least)?;
    for n in least + 1..least + 5 {
        let closer = off.max(at_most(n)?);
        if closer <= GOOD || closer <= 1.1 * off {
            return Ok(closer);
        }
        off = closer;
    }
    Ok(f64::INFINITY)
}

fn steps(from: f64, to: f64, n: u32) -> impl Iterator<Item = f64> {
    let nb = 1u32 << n;
    (0..=nb).map(move |k| from + (to - from) * f64::from(k) / f64::from(nb))
}

fn farthest_of_curve(curve: &GeomAdaptorCurve, basis: &Curve, spline: &BSplineCurve) -> Result<f64> {
    let (first, last) = (curve.first_parameter(), curve.last_parameter());
    let spline: Curve = spline.clone().into();
    let mut joints = Joints::default();
    joints.add_curve(basis, first, last);
    joints.add_curve(&spline, first, last);
    let mut off = 0f64;
    for (from, to) in joints.pieces(first, last, 0.) {
        off = off.max(settled(3, |n| {
            let mut most = 0f64;
            for t in steps(from, to, n) {
                most = most.max(curve.value(t)?.distance(&spline.value(t)?));
            }
            Ok(most)
        })?);
    }
    Ok(off)
}

fn farthest_of_surface(part: &GeomAdaptorSurface, basis: &Surface, spline: &BSplineSurface) -> Result<f64> {
    let spline: Surface = spline.clone().into();
    let (mut u, mut v) = (Joints::default(), Joints::default());
    surface_joints(&mut u, &mut v, basis, part);
    surface_joints(&mut u, &mut v, &spline, part);
    let v = v.pieces(part.first_v_parameter(), part.last_v_parameter(), 0.);
    let mut off = 0f64;
    for (u0, u1) in u.pieces(part.first_u_parameter(), part.last_u_parameter(), 0.) {
        for &(v0, v1) in &v {
            off = off.max(settled(2, |n| {
                let mut most = 0f64;
                for a in steps(u0, u1, n) {
                    for b in steps(v0, v1, n) {
                        most = most.max(part.value(a, b)?.distance(&spline.value(a, b)?));
                    }
                }
                Ok(most)
            })?);
        }
    }
    Ok(off)
}

/// A curve between two parameters as a spline of the same parameter, and how far (mm) the two are apart, measured.
#[derive(Clone, Debug)]
pub struct Splined {
    pub curve: BSplineCurve,
    pub off: f64,
}

/// A spline that is made anew between every two joints of a curve. An approximation looks at a curve only here and there, and
/// passes over a feature that is narrow against the whole.
fn joined_spline(curve: &HCurve, first: f64, last: f64) -> Result<Option<BSplineCurve>> {
    const DEGREE: i32 = 8;
    let mut joints = Joints::default();
    joints.add_curve(curve, first, last);
    let mut poles: Vec<Pnt> = Vec::new();
    let (mut knots, mut multiplicities) = (vec![first], vec![DEGREE + 1]);
    // No spline is made of less. What is left out is measured with the rest.
    let least = 1e-8 * (last - first);
    for (from, to) in joints.pieces(first, last, least) {
        let part = GeomAdaptorCurve::with_bounds(curve, from, to)?;
        let made = GeomConvertApproxCurve::new(&part, ASKED, Continuity::C1, 50, DEGREE)?;
        let Some(mut piece) = made.into_curve() else { return Ok(None) };
        piece.increase_degree(DEGREE)?;
        poles.extend(piece.poles().iter().skip(usize::from(!poles.is_empty())));
        for (k, (&knot, &m)) in piece.knots().iter().zip(piece.multiplicities()).enumerate().skip(1) {
            knots.push(if k + 1 == piece.knots().len() { to } else { knot });
            multiplicities.push(m.min(DEGREE));
        }
    }
    if let Some(m) = multiplicities.last_mut() {
        *m = DEGREE + 1;
    }
    let mut out = BSplineCurve::new(poles, knots, multiplicities, DEGREE, false)?;
    // As smooth at the joints as the curve is.
    for k in (2..out.nb_knots()).rev() {
        let mut m = DEGREE - 3;
        while m < out.multiplicity(k)? && !out.remove_knot(k, m, ASKED)? {
            occt_parallel::tick();
            m += 1;
        }
    }
    Ok(Some(out))
}

/// `spline_of`: a curve between two parameters on a spline that is at most 1e-4 mm away, or an error.
pub fn spline_of(curve: &HCurve, mut first: f64, mut last: f64) -> Result<Splined> {
    if !curve.is_periodic() {
        first = first.max(curve.first_parameter());
        last = last.min(curve.last_parameter());
    }
    let part = GeomAdaptorCurve::with_bounds(curve, first, last)?;
    // The offset of a curve is one step less smooth than the curve, and an approximation that asks for more than there is
    // misses it at every joint.
    let pieces = part.nb_intervals(Continuity::C2)?;
    let mut best: Option<Splined> = None;
    let off = |best: &Option<Splined>| best.as_ref().map_or(f64::INFINITY, |b| b.off);
    for (smooth, segments) in [(Continuity::C2, 200), (Continuity::C1, 200 + 8 * pieces), (Continuity::C0, 200 + 8 * pieces)] {
        if off(&best) > GOOD {
            let made = GeomConvertApproxCurve::new(&part, ASKED, smooth, segments, 8)?;
            let known = made.max_error();
            if let Some(spline) = made.into_curve() {
                let far = known.max(farthest_of_curve(&part, curve, &spline)?);
                if far < off(&best) {
                    best = Some(Splined { curve: spline, off: far });
                }
            }
        }
    }
    if off(&best) > GOOD {
        if let Some(spline) = joined_spline(curve, first, last)? {
            let far = farthest_of_curve(&part, curve, &spline)?;
            if far < off(&best) {
                best = Some(Splined { curve: spline, off: far });
            }
        }
    }
    let far = off(&best);
    best.filter(|b| b.off <= WITHIN).ok_or_else(|| too_far("a curve", far))
}

/// A surface over the parameters of a face, on splines, and how far that is off. One that is swept from a curve stays swept,
/// from the spline of it.
fn on_splines(surface: &HSurface, [mut u0, mut u1, mut v0, mut v1]: [f64; 4]) -> Result<(HSurface, f64)> {
    match &**surface {
        Surface::RectangularTrimmed(t) => return on_splines(t.basis_surface(), [u0, u1, v0, v1]),
        Surface::LinearExtrusion(e) => {
            let basis = spline_of(e.basis_curve(), u0, u1)?;
            let made = SurfaceOfLinearExtrusion::new(Curve::from(basis.curve), *e.direction());
            return Ok((Arc::new(made.into()), basis.off));
        }
        Surface::Revolution(r) => {
            let basis = spline_of(r.basis_curve(), v0, v1)?;
            let made = SurfaceOfRevolution::new(Curve::from(basis.curve), &r.axis());
            return Ok((Arc::new(made.into()), basis.off));
        }
        _ => {}
    }
    let (a, b, c, d) = surface.bounds();
    if !surface.is_u_periodic() {
        (u0, u1) = (u0.max(a), u1.min(b));
    }
    if !surface.is_v_periodic() {
        (v0, v1) = (v0.max(c), v1.min(d));
    }
    let part = GeomAdaptorSurface::with_bounds(surface, u0, u1, v0, v1, 0., 0.)?;
    let pieces = part.nb_u_intervals(Continuity::C2)? * part.nb_v_intervals(Continuity::C2)?;
    let mut best: Option<(HSurface, f64)> = None;
    for smooth in [Continuity::C1, Continuity::C0] {
        let adaptor = SurfaceAdaptor::Geom(part.clone());
        let made = ApproxSurface::of_adaptor(&adaptor, ASKED, [smooth; 2], [8; 2], 200 + 8 * pieces as usize, 1)?;
        let Some(spline) = made.surface() else { continue };
        let off = made.max_error().max(farthest_of_surface(&part, surface, spline)?);
        if best.as_ref().map_or(true, |b| off < b.1) {
            best = Some((Arc::new(spline.clone().into()), off));
        }
        if best.as_ref().is_some_and(|b| b.1 <= GOOD) {
            break;
        }
    }
    let off = best.as_ref().map_or(f64::INFINITY, |b| b.1);
    best.filter(|b| b.1 <= WITHIN).ok_or_else(|| too_far("a surface", off))
}

/// Whether the lines of an edge on its faces are written, and the surfaces they lie on.
fn writes_lines_of(edge: &Edge) -> bool {
    let data = edge.tshape().and_then(|t| t.edge_data());
    let writes = |surface: &Option<HSurface>, lines: &[&HCurve2d]| {
        surface.as_ref().map_or(true, |s| writes_surface(s)) && lines.iter().all(|l| writes_curve2d(l))
    };
    data.map_or(true, |d| {
        d.curves.iter().all(|line| match line {
            CurveRepresentation::CurveOnSurface { pcurve, surface, .. } => writes(surface, &[pcurve]),
            CurveRepresentation::CurveOnClosedSurface { pcurve, pcurve2, surface, .. } => writes(surface, &[pcurve, pcurve2]),
            _ => true,
        })
    })
}

fn is_plane(surface: &Surface) -> bool {
    match surface {
        Surface::RectangularTrimmed(t) => is_plane(t.basis_surface()),
        Surface::Plane(_) => true,
        _ => false,
    }
}

/// Puts splines in the place of what the writer has no word for, and leaves the rest alone.
struct OnSplines;

type Built<T> = occt_brepbuilder2::Result<T>;

fn failed(e: StepError) -> BuildError {
    BuildError::Modification(e.to_string())
}

impl Modification for OnSplines {
    fn new_surface(&self, face: &Face) -> Built<Option<NewSurface>> {
        let (Some(surface), loc) = brep_tool::surface(face) else { return Ok(None) };
        if writes_surface(&surface) {
            return Ok(None);
        }
        let (u0, u1, v0, v1) = uv_bounds(face)?;
        let (made, off) = on_splines(&surface, [u0, u1, v0, v1]).map_err(failed)?;
        let tol = brep_tool::tolerance_face(face) + off;
        Ok(Some(NewSurface { surface: Some(made), loc, tol, rev_wires: false, rev_face: false }))
    }

    /// An edge is made anew also where only a line of it on a face is: the new line would be added to the edge of the shape
    /// itself.
    fn new_curve(&self, edge: &Edge) -> Built<Option<(Option<HCurve>, Location, f64)>> {
        let (curve, loc, first, last) = brep_tool::curve(edge);
        let tolerance = brep_tool::tolerance_edge(edge);
        match curve {
            Some(c) if !writes_curve(&c) => {
                let made = spline_of(&c, first, last).map_err(failed)?;
                Ok(Some((Some(Arc::new(made.curve.into())), loc, tolerance + made.off.max(ASKED))))
            }
            _ if writes_lines_of(edge) => Ok(None),
            curve => Ok(Some((curve, loc, tolerance + ASKED))),
        }
    }

    fn new_point(&self, _: &Vertex) -> Built<Option<(Pnt, f64)>> {
        Ok(None)
    }

    fn new_curve2d(
        &self,
        edge: &Edge,
        face: &Face,
        new_edge: &Edge,
        _: Option<&Face>,
    ) -> Built<Option<(Option<HCurve2d>, f64)>> {
        let (Some(surface), _) = brep_tool::surface(face) else { return Ok(None) };
        if writes_surface(&surface) && edge.is_same(new_edge) {
            return Ok(None);
        }
        // On a plane a line is worked out where the edge has none: from its curve, which is written. That is where the offset
        // lines are, below and above an extruded offset.
        let (Some(line), _, _, true) = brep_tool::curve_on_surface(edge, face) else { return Ok(None) };
        if !writes_curve2d(&line) && is_plane(&surface) {
            return Ok(None);
        }
        Ok(Some((Some(line), brep_tool::tolerance_edge(edge))))
    }

    fn new_parameter(&self, _: &Vertex, _: &Edge) -> Built<Option<(f64, f64)>> {
        Ok(None)
    }

    fn continuity(&self, edge: &Edge, one: &Face, other: &Face, _: &Edge, _: &Face, _: &Face) -> Built<Continuity> {
        Ok(brep_tool::continuity_faces(edge, one, other))
    }
}

fn parts<T: TryFrom<Shape>>(shape: &Shape, of: ShapeEnum) -> impl Iterator<Item = T> {
    let mut all = occt_topo::IndexedMapOfShape::new();
    top_exp::map_shapes(shape, of, &mut all);
    let all: Vec<T> = all.iter().filter_map(|s| T::try_from(s.clone()).ok()).collect();
    all.into_iter()
}

fn writes_all_of(shape: &Shape) -> bool {
    parts::<Face>(shape, ShapeEnum::Face).all(|f| brep_tool::surface(&f).0.map_or(true, |s| writes_surface(&s)))
        && parts::<Edge>(shape, ShapeEnum::Edge)
            .all(|e| brep_tool::curve(&e).0.map_or(true, |c| writes_curve(&c)) && writes_lines_of(&e))
}

/// The shapes of one file as the writer can write them: where a face or an edge lies on geometry it has no word for, on
/// splines within 1e-4 mm of it.
#[derive(Default)]
pub struct StepShapes {
    made: IndexedDataMapOfShape<Shape>,
}

impl StepShapes {
    /// A shape without such geometry comes back as it is, and copies of one shape stay copies of one. The shape itself is
    /// never changed.
    pub fn writable(&mut self, shape: &Shape) -> Result<Shape> {
        if shape.is_null() || writes_all_of(shape) {
            return Ok(shape.clone());
        }
        if let Some(known) = self.made.seek(&shape.located(Location::default())) {
            return Ok(known.located(shape.location().clone()).oriented(shape.orientation()));
        }
        apply_modifier(shape, &OnSplines, &mut self.made, &mut Modifier::default(), None).map_err(|e| match e {
            // What `failed` made of it.
            occt_shapeprocess::Error::BRepBuilder2(BuildError::Modification(text)) => StepError::Raised(text),
            e => e.into(),
        })
    }
}

/// How many solids, shells, faces and outlines a file of this shape has to hold.
///
/// What bounds nothing does not count, and OCCT leaves it out by design. Where a cylinder touches a face from within, a boolean
/// draws the line of contact into the face: an outline of an internal edge, with the face on both sides of it.
pub fn step_contents(shape: &Shape) -> [u64; 4] {
    use occt_topo::Explorer;
    let bounds = |s: &Shape| matches!(s.orientation(), Orientation::Forward | Orientation::Reversed);
    let all = |s: &Shape, of| Explorer::new(s, of, ShapeEnum::Shape).collect::<Vec<Shape>>();
    let bounds_as_edge = |s: &Shape| {
        bounds(s) && Edge::try_from(s.clone()).is_ok_and(|e| !brep_tool::degenerated(&e))
    };
    let mut out = [0; 4];
    for solid in all(shape, ShapeEnum::Solid) {
        out[0] += 1;
        out[1] += all(&solid, ShapeEnum::Shell).iter().filter(|s| all(s, ShapeEnum::Face).iter().any(bounds)).count() as u64;
    }
    for face in all(shape, ShapeEnum::Face).iter().filter(|f| bounds(f)) {
        out[2] += 1;
        let wires = all(face, ShapeEnum::Wire);
        out[3] += wires.iter().filter(|w| all(w, ShapeEnum::Edge).iter().any(bounds_as_edge)).count() as u64;
    }
    out
}
