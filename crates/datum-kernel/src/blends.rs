//! Fillets, chamfers, shells and grown solids.
//!
//! A round that does not fit is refused: the builder of the kernel, as that of OpenCASCADE, may give back an
//! open or an invalid body for one, so every result is checked.

use std::cell::RefCell;
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};

use occt_extrema::gcpnts::AbscissaPoint;
use occt_fillet::{FilletShape, LocalOperation, MakeChamfer, MakeFillet};
use occt_gp::{Pnt, XYZ};
use occt_gprop::brep_gprop::linear_properties;
use occt_parallel::work;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::{map_shapes_and_ancestors, vertices};
use occt_topo::{Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, Shape, ShapeEnum};

use crate::bounds::tight_box;
use crate::brep::is_valid;
use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, Answer, Failure, Result};
use crate::history::FaceHist;
use crate::integral::area_properties;
use crate::regions::{curve_of, edges_of_region};
use crate::viewer::display::normal_on_edge;
use crate::volumes::{area_of, has_open_surface, signed_volume, volume_of};
use occt_offset::{JoinType, MakeOffsetShape, MakeThickSolid, OffsetMode};

/// The tolerance of an offset.
const OFFSET_TOLERANCE: f64 = 1.0e-3;

/// The edges listed in a message, and the chains tried on their own.
const LISTED: usize = 8;
const TRIED_ALONE: i32 = 16;

/// The builder of a round or of a bevel.
enum Blend {
    Fillet(Box<MakeFillet>),
    Chamfer(Box<MakeChamfer>),
}

impl Blend {
    fn new(solid: &Shape, chamfer: bool) -> Blend {
        if chamfer {
            Blend::Chamfer(Box::new(MakeChamfer::new(solid)))
        } else {
            Blend::Fillet(Box::new(MakeFillet::new(solid, FilletShape::Rational)))
        }
    }

    /// Adds the chain of `edge`, with the radius or the distance `size`.
    fn add(&mut self, size: f64, edge: &Edge) -> Answer<()> {
        match self {
            Blend::Fillet(f) => f.add_radius(size, edge)?,
            Blend::Chamfer(c) => c.add_dist(size, edge)?,
        }
        Ok(())
    }

    fn op(&self) -> &dyn LocalOperation {
        match self {
            Blend::Fillet(f) => &**f,
            Blend::Chamfer(c) => &**c,
        }
    }

    fn op_mut(&mut self) -> &mut dyn LocalOperation {
        match self {
            Blend::Fillet(f) => &mut **f,
            Blend::Chamfer(c) => &mut **c,
        }
    }

    /// The edges of chain `contour` (from 1).
    fn chain(&self, contour: i32) -> Answer<Vec<Edge>> {
        let op = self.op();
        (1..=op.nb_edges(contour)?)
            .map(|i| Ok(op.edge(contour, i)?))
            .collect()
    }

    /// The rounded solid. An error in words when the builder gave none.
    fn build(&mut self) -> std::result::Result<Shape, String> {
        let op = self.op_mut();
        let built = catch_unwind(AssertUnwindSafe(|| {
            op.build()?;
            if !op.is_done() {
                return Ok(None);
            }
            op.shape().map(Some)
        }));
        match built {
            Ok(Ok(Some(shape))) if shape.is_null() => {
                Err("the operation produced a null shape".into())
            }
            Ok(Ok(Some(shape))) => Ok(shape),
            Ok(Ok(None)) => Err("the kernel operation did not converge".into()),
            Ok(Err(e)) => Err(format!("the kernel failed: {e}")),
            // Too much work is the answer of the whole operation, not a radius that does not fit.
            Err(panic) if panic.is::<work::TooMuchWork>() => resume_unwind(panic),
            Err(_) => Err("the kernel failed".into()),
        }
    }
}

/// The most that rounding or bevelling `edges` of `solid` by `size` can take away or add (mm³): along each
/// edge what lies between its two faces and the round, with its ends, twice over.
fn most_moved(solid: &Shape, edges: &[Edge], size: f64, chamfer: bool) -> Answer<f64> {
    let mut edge_faces = IndexedDataMapOfShapeListOfShape::new();
    map_shapes_and_ancestors(solid, ShapeEnum::Edge, ShapeEnum::Face, &mut edge_faces);
    let mut most = 0.0;
    for edge in edges {
        work::tick();
        let at = edge_faces.find_index(edge);
        if at == 0 || bt::degenerated(edge) {
            continue;
        }
        let faces = edge_faces.find_from_index(at);
        let (Some(one), Some(other)) = (faces.first(), faces.last()) else {
            continue;
        };
        let one = Face::from_shape_unchecked(one.clone());
        let other = Face::from_shape_unchecked(other.clone());
        // The widest angle between the two normals.
        let mut turn: f64 = 0.0;
        for part in [0.02, 0.25, 0.5, 0.75, 0.98] {
            if let (Some(a), Some(b)) = (
                normal_on_edge(edge, &one, part)?,
                normal_on_edge(edge, &other, part)?,
            ) {
                turn = turn.max(a.crossed(b).modulus().atan2(a.dot(b)));
            }
        }
        // The setback from the edge, and the area of the cross-section.
        let (back, area) = if chamfer {
            (size, 0.5 * size * size)
        } else {
            let half = (0.5 * turn).min(1.55).tan();
            (size * half, size * size * (half - 0.5 * turn))
        };
        let back = back.max(size);
        let area = area.max(0.25 * size * size);
        let length = match curve_of(edge)? {
            Some((curve, first, last)) => AbscissaPoint::length(&curve, first, last, None)?,
            None => 0.0,
        };
        most += 2.0 * area * (length + 2.0 * back);
    }
    Ok(most)
}

/// Whether `result` is what rounding `edges` of `solid` can give: closed, valid, as many solids as before,
/// and a volume that the round can account for.
fn fits(
    solid: &Shape,
    result: &Shape,
    edges: &[Edge],
    size: f64,
    chamfer: bool,
) -> Answer<std::result::Result<(), &'static str>> {
    let solids = |s: &Shape| Explorer::find(s, ShapeEnum::Solid).count();
    if solids(result) == 0 {
        return Ok(Err("the operation produced no solid"));
    }
    let invalid = Ok(Err("the operation produced an invalid solid"));
    if solids(result) != solids(solid) || (has_open_surface(result) && !has_open_surface(solid)) {
        return invalid;
    }
    if !is_valid(result)? && is_valid(solid)? {
        return invalid;
    }
    if let Ok(before) = volume_of(solid) {
        let after = volume_of(result)?;
        let most = most_moved(solid, edges, size, chamfer)?;
        if !(after > 0.0 && (after - before).abs() <= most + 1e-6 * before.abs() + 1e-6) {
            return invalid;
        }
    }
    Ok(Ok(()))
}

/// The edges of all chains of `blend`.
fn all_chains(blend: &Blend) -> Answer<Vec<Edge>> {
    let mut edges = Vec::new();
    for contour in 1..=blend.op().nb_contours() {
        work::tick();
        edges.extend(blend.chain(contour)?);
    }
    Ok(edges)
}

/// Rounds `edges` of the copy `solid`: the solid and the builder, or nothing where the round does not fit.
fn rounded(
    solid: &Shape,
    edges: &[Edge],
    size: f64,
    chamfer: bool,
) -> Answer<Option<(Shape, Blend)>> {
    let mut blend = Blend::new(solid, chamfer);
    for edge in edges {
        work::tick();
        if blend.add(size, edge).is_err() {
            return Ok(None);
        }
    }
    let Ok(result) = blend.build() else {
        return Ok(None);
    };
    let chains = all_chains(&blend)?;
    Ok(fits(solid, &result, &chains, size, chamfer)?
        .is_ok()
        .then_some((result, blend)))
}

/// The edge of `solid` whose middle is nearest to each key `[x, y, z, length]`.
fn edges_by_keys(solid: &Shape, keys: &[f64]) -> Answer<Vec<Edge>> {
    if keys.is_empty() || !keys.len().is_multiple_of(4) {
        fail!("fillet/chamfer_edges: edge keys must be a non-empty multiple of 4 doubles");
    }
    if !keys.iter().all(|k| k.is_finite()) {
        fail!("fillet/chamfer_edges: non-finite edge key");
    }
    let mut centres = Vec::new();
    for edge in Explorer::find(solid, ShapeEnum::Edge) {
        work::tick();
        let centre = linear_properties(&edge, false)?.centre_of_mass();
        centres.push((Edge::from_shape_unchecked(edge), centre));
    }
    let mut selected = Vec::new();
    for key in keys.as_chunks::<4>().0 {
        work::tick();
        let target = Pnt::new(key[0], key[1], key[2]);
        let nearest = centres
            .iter()
            .map(|(edge, c)| (c.distance(&target), edge))
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((distance, edge)) = nearest else {
            fail!("fillet/chamfer_edges: the solid has no edges");
        };
        if distance > 1e-3 {
            fail!("fillet/chamfer_edges: a resolved edge did not match any edge of the solid");
        }
        selected.push(edge.clone());
    }
    Ok(selected)
}

impl OcctCtx {
    /// All edges, or those named by `keys`, rounded or bevelled by `size`.
    fn blend(&mut self, h: usize, keys: Option<&[f64]>, size: f64, chamfer: bool) -> Answer<usize> {
        let (op, what) = if chamfer {
            ("chamfer", "distance")
        } else {
            ("fillet", "radius")
        };
        let name = |many: &str| format!("{op}{many}");
        if !(size.is_finite() && size > 0.0) {
            let op = name(if keys.is_some() { "_edges" } else { "" });
            fail!(whole "{op}: {what} must be positive and finite");
        }
        if self.at(h)?.is_null() {
            fail!("base solid is null");
        }
        let solid = private_copy(self.at(h)?)?;
        let edges = match keys {
            Some(keys) => edges_by_keys(&solid, keys)?,
            None => Explorer::find(&solid, ShapeEnum::Edge)
                .map(Edge::from_shape_unchecked)
                .collect(),
        };
        if edges.is_empty() {
            fail!(
                "the solid has no edges to {}",
                if chamfer { "bevel" } else { "round" }
            );
        }
        let Some((result, blend)) = rounded(&solid, &edges, size, chamfer)? else {
            let selected = if keys.is_some() { "selected " } else { "" };
            fail!("the operation failed (the {what} is likely too large for the smallest {selected}edge)");
        };
        let hist = FaceHist::of_builder(&result, &[(h, solid)], |face| blend.op().modified(face));
        self.push(result, hist)
    }

    /// Solid `h` with all its edges rounded.
    pub fn fillet(&mut self, h: usize, radius: f64) -> Result<usize> {
        called("fillet", || self.blend(h, None, radius, false))
    }

    /// Solid `h` with all its edges bevelled, by the same distance on both sides.
    pub fn chamfer(&mut self, h: usize, distance: f64) -> Result<usize> {
        called("chamfer", || self.blend(h, None, distance, true))
    }

    /// Solid `h` with the edges `[x, y, z, length]*` rounded: each names the edge whose middle is
    /// nearest.
    pub fn fillet_edges(&mut self, h: usize, edges: &[f64], radius: f64) -> Result<usize> {
        called("fillet_edges", || self.blend(h, Some(edges), radius, false))
    }

    /// The same edges bevelled.
    pub fn chamfer_edges(&mut self, h: usize, edges: &[f64], distance: f64) -> Result<usize> {
        called("chamfer_edges", || {
            self.blend(h, Some(edges), distance, true)
        })
    }

    /// Solid `h` with the sharp edges that lie in or on one solid of `region` rounded, or bevelled
    /// when `chamfer`. `E0483` when there is none.
    pub fn round_in(&mut self, h: usize, region: usize, size: f64, chamfer: bool) -> Result<usize> {
        let op = if chamfer { "chamfer_in" } else { "fillet_in" };
        called(op, || {
            // How many edges were selected and which, for every message after that.
            let mut selected = (0, String::new());
            self.round_selected(h, region, size, chamfer, &mut selected)
                .map_err(|failure| {
                    let (many, list) = &selected;
                    match failure {
                        // The code stays in front.
                        Failure::Said(what) | Failure::Whole(what)
                            if what.starts_with("E0483:") =>
                        {
                            Failure::Whole(what)
                        }
                        Failure::Said(what) => {
                            Failure::Whole(format!("{op} on {many} selected edge(s){list}: {what}"))
                        }
                        Failure::Kernel(what) => {
                            Failure::Kernel(format!("on {many} selected edge(s){list}: {what}"))
                        }
                        other => other,
                    }
                })
        })
    }

    fn round_selected(
        &mut self,
        h: usize,
        region: usize,
        size: f64,
        chamfer: bool,
        told: &mut (usize, String),
    ) -> Answer<usize> {
        if !(size.is_finite() && size > 0.0) {
            fail!("the size must be positive and finite");
        }
        let region = self.at(region)?;
        if self.at(h)?.is_null() || region.is_null() {
            fail!("the solid or the region is null");
        }
        let solid = private_copy(self.at(h)?)?;
        let selected = edges_of_region(&solid, region, None)?;
        told.0 = selected.len();
        if selected.is_empty() {
            let mut partial = Vec::new();
            edges_of_region(&solid, region, Some(&mut partial))?;
            let near = if partial.is_empty() {
                "; no sharp edge of the solid even touches the region".to_string()
            } else {
                format!(
                    "; {} sharp edge(s) cross the region's boundary (partly inside): {}",
                    partial.len(),
                    describe(&partial)?
                )
            };
            fail!(whole "E0483: the region selects no edges of the solid — an edge is selected only if it lies ENTIRELY inside-or-on the region and is a sharp edge between two faces; enlarge or move the region so it fully encloses the edges to round{near}");
        }
        told.1 = format!(" {}", describe(&selected)?);
        if !is_valid(&solid)? {
            fail!("the input solid is not a valid B-rep (BRepCheck), so it cannot be rounded reliably");
        }
        let (result, blend) = build_round(&solid, &selected, size, chamfer)?;
        let hist = FaceHist::of_builder(&result, &[(h, solid)], |face| blend.op().modified(face));
        self.push(result, hist)
    }
}

/// Rounds the chains of exactly the `selected` edges, or says why it cannot.
fn build_round(
    solid: &Shape,
    selected: &[Edge],
    size: f64,
    chamfer: bool,
) -> Answer<(Shape, Blend)> {
    let mut blend = Blend::new(solid, chamfer);
    let mut failure = None;
    for edge in selected {
        work::tick();
        if let Err(e) = blend.add(size, edge) {
            failure = Some(match e {
                Failure::Kernel(what) | Failure::Said(what) | Failure::Whole(what) => {
                    format!("the kernel failed: {what}")
                }
                Failure::Coded(_, what) => what,
            });
        }
    }
    if let Some(failure) = failure {
        fail!("{failure}");
    }
    // The builder declines an edge that it holds for smooth, without a word.
    let declined: Vec<Edge> = (selected.iter())
        .filter(|e| blend.op().contour(e) == 0)
        .cloned()
        .collect();
    if !declined.is_empty() {
        fail!(whole "E0483: the kernel declines {} selected edge(s) as too smooth to round (their faces meet almost tangentially): {} — shrink the region to exclude them", declined.len(), describe(&declined)?);
    }
    let has = |edges: &[Edge], e: &Edge| edges.iter().any(|x| x.is_same(e));
    let mut escaped: Vec<Edge> = Vec::new();
    for edge in all_chains(&blend)? {
        work::tick();
        if !has(selected, &edge) && !has(&escaped, &edge) {
            escaped.push(edge);
        }
    }
    if !escaped.is_empty() {
        // Where the chain leaves the region: an escaped edge at a selected one, else any.
        let exits: Vec<Edge> = (escaped.iter())
            .filter(|e| selected.iter().any(|s| share_a_vertex(e, s)))
            .cloned()
            .collect();
        let exits = if exits.is_empty() { &escaped } else { &exits };
        let first = diags(exits)?.swap_remove(0).1;
        fail!(whole "E0483: the round would propagate along a tangent chain to {} edge(s) outside the region — the chain leaves the region at the edge {first}; outside: {}; selected: {} — enlarge the region to cover the whole tangent chain (the kernel rounds a tangent chain as a whole; it cannot stop part-way along it)", escaped.len(), describe(&escaped)?, describe(selected)?);
    }
    let failure = match blend.build() {
        Ok(result) => match fits(solid, &result, &all_chains(&blend)?, size, chamfer)? {
            Ok(()) => return Ok((result, blend)),
            Err(why) => why.to_string(),
        },
        Err(why) => why,
    };
    let mut detail = fault_detail(&blend).unwrap_or_default();
    if detail.is_empty() {
        detail = alone_detail(solid, &blend, selected, size, chamfer).unwrap_or_default();
    }
    fail!("{failure}{detail}");
}

/// What a fillet tells about why it failed.
fn fault_detail(blend: &Blend) -> Answer<String> {
    let Blend::Fillet(fillet) = blend else {
        return Ok(String::new());
    };
    let mut out = String::new();
    let many = fillet.nb_contours();
    for i in 1..=fillet.nb_faulty_contours().min(4) {
        work::tick();
        let contour = fillet.faulty_contour(i);
        if contour < 1 || contour > many {
            continue; // One that the kernel has dropped.
        }
        // (The names of `ChFiDS_ErrorStatus`.)
        let status = match format!("{:?}", fillet.stripe_status(contour)?).as_str() {
            "Ok" => "ok",
            "WalkingFailure" => "the rolling-ball walk failed",
            "StartsolFailure" => "no start solution",
            "TwistedSurface" => "the round surface twists",
            _ => "failed",
        };
        out += &format!("; tangent chain {contour} of {many} fails ({status})");
        if many > 1 {
            out += &format!(": {}", describe(&blend.chain(contour)?)?);
        }
    }
    let mut corners: Vec<XYZ> = Vec::new();
    for i in 1..=fillet.nb_faulty_vertices() {
        work::tick();
        corners.push(bt::pnt(&fillet.faulty_vertex(i)?).xyz());
    }
    corners.sort_by(|a, b| {
        (a.x().total_cmp(&b.x()))
            .then(a.y().total_cmp(&b.y()))
            .then(a.z().total_cmp(&b.z()))
    });
    for c in corners.iter().take(4) {
        work::tick();
        out += &format!("; problem corner at {}", point_text(c));
    }
    Ok(out)
}

/// Which of the chains fails on its own, when there are several.
fn alone_detail(
    solid: &Shape,
    blend: &Blend,
    selected: &[Edge],
    size: f64,
    chamfer: bool,
) -> Answer<String> {
    let many = blend.op().nb_contours();
    if !(2..=TRIED_ALONE).contains(&many) {
        return Ok(String::new());
    }
    let mut failing = Vec::new();
    for contour in 1..=many {
        work::tick();
        let chain: Vec<Edge> = (selected.iter())
            .filter(|e| blend.op().contour(e) == contour)
            .cloned()
            .collect();
        if rounded(solid, &chain, size, chamfer)?.is_none() {
            failing.push(contour);
        }
    }
    if failing.is_empty() {
        return Ok(format!(
            "; each of the {many} tangent chains rounds on its own — they fail together where they meet, so split the region into separate calls (one per chain)"
        ));
    }
    let mut out = String::new();
    for contour in failing.into_iter().take(4) {
        work::tick();
        out += &format!(
            "; tangent chain {contour} of {many} fails on its own: {}",
            describe(&blend.chain(contour)?)?
        );
    }
    Ok(out)
}

fn share_a_vertex(a: &Edge, b: &Edge) -> bool {
    let (a1, a2) = vertices(a, false);
    let (b1, b2) = vertices(b, false);
    [a1, a2].iter().any(|x| {
        [&b1, &b2]
            .iter()
            .any(|y| !x.is_null() && !y.is_null() && x.is_same(y))
    })
}

/// Millimetres to 3 decimals, without trailing zeros, and never "-0".
fn mm(v: f64) -> String {
    let text = format!("{:.3}", (v * 1000.0).round() / 1000.0);
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0" } else { text }.to_string()
}

fn point_text(p: &XYZ) -> String {
    format!("({}, {}, {})", mm(p.x()), mm(p.y()), mm(p.z()))
}

/// The edges named by the middle and the length of each, in the order of those, so that a message depends on
/// the geometry alone.
fn diags(edges: &[Edge]) -> Answer<Vec<([f64; 4], String)>> {
    let mut out = Vec::new();
    for edge in edges {
        work::tick();
        let measured = match curve_of(edge)? {
            Some((curve, first, last)) => {
                let middle = curve.value(0.5 * (first + last))?.xyz();
                let length = AbscissaPoint::length(&curve, first, last, None)?;
                Some((middle, length))
            }
            None => None,
        };
        out.push(match measured {
            Some((m, length)) => (
                [m.x(), m.y(), m.z(), length].map(|v| (v * 1000.0).round()),
                format!("{} L={}mm", point_text(&m), mm(length)),
            ),
            None => (
                [f64::MAX; 4],
                "(an edge with no measurable 3D curve)".to_string(),
            ),
        });
    }
    out.sort_by(|a, b| {
        (a.0.iter().zip(&b.0))
            .map(|(x, y)| x.total_cmp(y))
            .find(|o| o.is_ne())
            .unwrap_or_else(|| a.1.cmp(&b.1))
    });
    Ok(out)
}

fn describe(edges: &[Edge]) -> Answer<String> {
    let all = diags(edges)?;
    let mut out: Vec<String> = all.iter().take(LISTED).map(|d| d.1.clone()).collect();
    if all.len() > LISTED {
        out.push(format!("… and {} more", all.len() - LISTED));
    }
    Ok(format!("[{}]", out.join("; ")))
}

/// The solids of `s`.
fn solid_total(s: &Shape) -> usize {
    Explorer::find(s, ShapeEnum::Solid).count()
}

/// Whether `result`, made by an offset of `solid`, is a body like it: closed, valid and as many solids.
fn same_kind_of_body(solid: &Shape, result: &Shape) -> Answer<bool> {
    Ok(solid_total(result) == solid_total(solid)
        && (!has_open_surface(result) || has_open_surface(solid))
        && (is_valid(result)? || !is_valid(solid)?))
}

impl OcctCtx {
    /// Solid `h` grown by `dist` (mm) on all sides, its corners rounded. An error unless it has
    /// more volume than before.
    pub fn offset_shape(&mut self, h: usize, dist: f64) -> Result<usize> {
        called("offset_shape", || {
            if !dist.is_finite() || dist <= 0.0 {
                fail!("the offset distance must be positive and finite");
            }
            let solid = self.at(h)?;
            if solid.is_null() {
                fail!("base solid is null");
            }
            let solid = private_copy(solid)?;
            let mut offset = MakeOffsetShape::new();
            offset.perform_by_join(
                &solid,
                dist,
                OFFSET_TOLERANCE,
                OffsetMode::Skin,
                false,
                false,
                JoinType::Arc,
                false,
            )?;
            if !offset.is_done() {
                fail!("the outward offset failed (the geometry may be too complex to offset; reduce the clearance or supply a simpler (STEP) solid)");
            }
            let result = offset.shape().clone();
            if result.is_null() {
                fail!("produced a null solid");
            }
            if !same_kind_of_body(&solid, &result)? {
                fail!("the outward offset produced an invalid solid (the geometry may be too complex to offset; reduce the clearance or supply a simpler (STEP) solid)");
            }
            let before = signed_volume(&solid)?;
            let after = signed_volume(&result)?;
            if !after.is_finite() {
                fail!("the offset solid has a non-finite volume");
            }
            // The grown solid lies in the box of the input, wider by `dist` on every side.
            let (x0, y0, z0, x1, y1, z1) = tight_box(&solid)?.get()?;
            let wide = |a: f64, b: f64| b - a + 2.0 * dist;
            let most = wide(x0, x1) * wide(y0, y1) * wide(z0, z1);
            if !(after > before * (1.0 + 1.0e-6) && after <= most * (1.0 + 1.0e-6)) {
                fail!("the outward offset removed/did not add material — the geometry may be too complex to offset; reduce the clearance or supply a simpler (STEP) solid");
            }
            self.push(result, FaceHist::New)
        })
    }

    /// Solid `h` hollowed to a wall of `thickness` (mm), without the faces `[x, y, z, nx, ny,
    /// nz]*`: each names the face whose centre is nearest.
    pub fn shell(&mut self, h: usize, open_faces: &[f64], thickness: f64) -> Result<usize> {
        called("shell", || {
            if !thickness.is_finite() || thickness <= 0.0 {
                fail!("thickness must be positive and finite");
            }
            if open_faces.is_empty() || !open_faces.len().is_multiple_of(6) {
                fail!("open-face keys must be a non-empty multiple of 6 doubles");
            }
            if !open_faces.iter().all(|v| v.is_finite()) {
                fail!("non-finite open-face key");
            }
            if self.at(h)?.is_null() {
                fail!("base solid is null");
            }
            let solid = private_copy(self.at(h)?)?;
            let closing = faces_by_centres(&solid, open_faces)?;
            let mut thick = MakeThickSolid::new();
            thick.make_thick_solid_by_join(
                &solid,
                &closing,
                -thickness,
                OFFSET_TOLERANCE,
                OffsetMode::Skin,
                false,
                false,
                JoinType::Arc,
                false,
            )?;
            if !thick.is_done() {
                fail!("the operation failed (the thickness is likely too large for the wall)");
            }
            let result = thick.shape().clone();
            if result.is_null() {
                fail!("produced a null solid");
            }
            let before = signed_volume(&solid)?;
            let after = signed_volume(&result)?;
            if !(after > 0.0 && after < before * (1.0 - 1.0e-6)) {
                fail!("the wall is too thick — the solid could not be hollowed (the result removed no material)");
            }
            // A wall has no more volume than its thickness times the outside, twice that round inner edges.
            if !(same_kind_of_body(&solid, &result)? && after <= 2.0 * thickness * area_of(&solid)?)
            {
                fail!("the operation produced an invalid solid (the thickness is likely too large for the wall)");
            }
            let thick = RefCell::new(thick);
            let hist = FaceHist::of_builder(&result, &[(h, solid)], |face| {
                thick.borrow_mut().modified(face).to_vec()
            });
            self.push(result, hist)
        })
    }
}

/// The face of `solid` whose centre is nearest to each key `[x, y, z, nx, ny, nz]`.
fn faces_by_centres(solid: &Shape, keys: &[f64]) -> Answer<Vec<Face>> {
    let mut centres = Vec::new();
    for face in Explorer::find(solid, ShapeEnum::Face) {
        work::tick();
        let centre = area_properties(&face)?.centre;
        centres.push((Face::from_shape_unchecked(face), centre));
    }
    keys.as_chunks::<6>()
        .0
        .iter()
        .map(|key| {
            let away = |c: &XYZ| Pnt::from_xyz(*c).distance(&Pnt::new(key[0], key[1], key[2]));
            let Some((face, centre)) = centres
                .iter()
                .min_by(|a, b| away(&a.1).total_cmp(&away(&b.1)))
            else {
                fail!("the solid has no faces to open");
            };
            if away(centre) > 1e-3 {
                fail!("a resolved open face did not match any face of the solid");
            }
            Ok(face.clone())
        })
        .collect()
}
