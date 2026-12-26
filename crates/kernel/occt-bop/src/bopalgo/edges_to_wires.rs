// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BOPAlgo_Tools::EdgesToWires and WiresToFaces: loose edges become flat wires, and flat wires become faces.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder::make_face::MakeFace;
use occt_brepbuilder2::brep_lib::build_pcurve_for_edge_on_plane;
use occt_geom::{CurveType, HSurface, Plane, Surface};
use occt_gp::{precision, Dir, Pln};
use occt_topo::brep::tool;
use occt_topo::top_exp::{map_shapes, map_shapes_and_ancestors};
use occt_topo::top_tools::{IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape};
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{topods, Builder as BRepBuilder, Edge, Explorer, Orientation, Shape, ShapeEnum};
use std::sync::Arc;

use super::{Builder, BuilderFace};
use crate::correct_tolerances::{correct_shape_tolerances, correct_tolerances, Avoid};
use crate::error::{Error, Result};
use crate::tools::make_connexity_blocks_compounds;

/// What the search for planes knows of the edges already.
#[derive(Default)]
struct Known {
    tangents: IndexedDataMapOfShape<Dir>,
    /// Edges that lie in no plane of their own.
    without_plane: MapOfShape,
}

fn children(s: &Shape) -> Vec<Shape> {
    let mut it = TIterator::of(s);
    let mut v = Vec::new();
    while it.more() {
        occt_parallel::tick();
        v.push(it.value().clone());
        it.next();
    }
    v
}

fn compound(shapes: &[Shape]) -> Result<Shape> {
    let c = BRepBuilder.make_compound().into_shape();
    for s in shapes {
        BRepBuilder.add(&c, s)?;
    }
    Ok(c)
}

const NB_POINTS: i32 = 11;

/// FindEdgeTangent for a curve: the direction of a line, or the first derivative that is not null.
fn curve_tangent(c: &BRepAdaptorCurve) -> Result<Option<Dir>> {
    if !c.is_3d_curve() {
        return Ok(None);
    }
    if c.get_type() == CurveType::Line {
        return Ok(Some(*c.line()?.direction()));
    }
    let (first, last) = (c.first_parameter(), c.last_parameter());
    let step = (last - first) / f64::from(NB_POINTS);
    let mut t = first + step;
    while t <= last && step > 0. {
        occt_parallel::tick();
        let d = c.d1(t)?.d1;
        if d.magnitude() > precision::confusion() {
            return Ok(Some(Dir::from_vec(d)?));
        }
        t += step;
    }
    Ok(None)
}

/// FindPlane for a curve that bends.
fn curve_plane(c: &BRepAdaptorCurve) -> Result<Option<Pln>> {
    if !c.is_3d_curve() {
        return Ok(None);
    }
    let normal = match c.get_type() {
        CurveType::Line => return Ok(None),
        CurveType::Circle => *c.circle()?.position().direction(),
        CurveType::Ellipse => *c.ellipse()?.position().direction(),
        CurveType::Hyperbola => *c.hyperbola()?.position().direction(),
        CurveType::Parabola => *c.parabola()?.position().direction(),
        _ => {
            let (first, last) = (c.first_parameter(), c.last_parameter());
            let step = (last - first) / f64::from(NB_POINTS);
            let start = c.d1(first)?.d1;
            let mut found = None;
            let mut t = first + step;
            while t <= last && step > 0. {
                occt_parallel::tick();
                let n = start.crossed(&c.d1(t)?.d1);
                if n.magnitude() > precision::confusion() {
                    found = Some(n);
                    break;
                }
                t += step;
            }
            match found {
                Some(n) => Dir::from_vec(n)?,
                None => return Ok(None),
            }
        }
    };
    Ok(Some(Pln::from_pnt_dir(c.d0(c.first_parameter())?, normal)))
}

impl Known {
    /// FindEdgeTangent
    fn tangent(&mut self, e: &Edge) -> Result<Option<Dir>> {
        if let Some(d) = self.tangents.seek(e) {
            return Ok(Some(*d));
        }
        let d = curve_tangent(&BRepAdaptorCurve::new(e)?)?;
        if let Some(d) = d {
            self.tangents.add(e, d);
        }
        Ok(d)
    }

    /// FindPlane for a wire or a block of edges: from two edges that are not parallel, or from one that bends.
    fn plane(&mut self, wire: &Shape) -> Result<Option<Pln>> {
        let edges: Vec<Edge> = Explorer::find(wire, ShapeEnum::Edge).map(Edge::from_shape_unchecked).collect();
        for e1 in &edges {
            let Some(d1) = self.tangent(e1)? else { continue };
            for e2 in &edges {
                if e1.is_same(e2) {
                    continue;
                }
                let Some(d2) = self.tangent(e2)? else { continue };
                if d1.is_parallel(&d2, precision::angular()) {
                    continue;
                }
                let v = children(e1).into_iter().next().ok_or(Error::Failed("BOPAlgo_Tools: an edge without vertices"))?;
                return Ok(Some(Pln::from_pnt_dir(tool::pnt(&topods::vertex(&v)?), d1.crossed(&d2)?)));
            }
        }
        for e in &edges {
            if self.without_plane.contains(e) {
                continue;
            }
            if let Some(p) = curve_plane(&BRepAdaptorCurve::new(e)?)? {
                return Ok(Some(p));
            }
            self.without_plane.add(e);
        }
        Ok(None)
    }

    /// MakeWires: a wire of each connected block of the edges, or of those blocks only that lie in one plane.
    fn make_wires(&mut self, edges: &IndexedMapOfShape, check_plane: bool, wires: &mut Vec<Shape>) -> Result<()> {
        for block in make_connexity_blocks_compounds(&compound(edges.keys())?, ShapeEnum::Vertex, ShapeEnum::Edge) {
            if check_plane && self.plane(&block)?.is_none() {
                continue;
            }
            let wire = BRepBuilder.make_wire();
            for e in children(&block) {
                BRepBuilder.add(&wire, &e)?;
            }
            wires.push(wire.into_shape());
        }
        Ok(())
    }
}

/// BOPAlgo_Tools::EdgesToWires: a compound of wires, each of edges that are connected and lie in one plane. `shared`
/// says that the edges share their vertices already; else they are intersected first. None without edges, or when the
/// intersection fails.
pub fn edges_to_wires(edges: &Shape, shared: bool, ang_tol: f64) -> Result<Option<Shape>> {
    let list: Vec<Shape> = Explorer::find(edges, ShapeEnum::Edge)
        .filter(|e| {
            let e = Edge::from_shape_unchecked(e.clone());
            !tool::degenerated(&e) && tool::is_geometric_edge(&e)
        })
        .collect();
    if list.is_empty() {
        return Ok(None);
    }
    if list.len() == 1 {
        let wire = BRepBuilder.make_wire();
        BRepBuilder.add(&wire, &list[0])?;
        return Ok(Some(compound(&[wire.into_shape()])?));
    }
    let shared_edges = if shared {
        compound(&list)?
    } else {
        let mut b = Builder::new();
        b.set_arguments(list);
        b.perform();
        if b.has_errors() {
            return Ok(None);
        }
        b.shape().clone()
    };

    // The planes of the edges that bend, and the directions of the others.
    let mut known = Known::default();
    let mut planes: IndexedDataMapOfShape<Pln> = IndexedDataMapOfShape::new();
    let mut straight = Vec::new();
    for e in Explorer::find(&shared_edges, ShapeEnum::Edge) {
        let c = BRepAdaptorCurve::new(&topods::edge(&e)?)?;
        if let Some(p) = curve_plane(&c)? {
            planes.add(&e, p);
        } else if let Some(d) = curve_tangent(&c)? {
            known.tangents.add(&e, d);
            straight.push(e.clone());
            known.without_plane.add(&e);
        }
    }
    let straight = compound(&straight)?;
    let directions: Vec<(Shape, Dir)> = known.tangents.iter().map(|(e, d)| (e.clone(), *d)).collect();
    let mut wires = Vec::new();
    // Each plane is used once.
    let mut normals: Vec<Dir> = Vec::new();

    let mut seen = MapOfShape::new();
    for i in 1..=planes.extent() {
        let e = planes.find_key(i);
        if !seen.add(e) {
            continue;
        }
        let normal = *planes.find_from_index(i).position().direction();
        normals.push(normal);
        let mut in_plane = IndexedMapOfShape::new();
        in_plane.add(e);
        let mut vertices = IndexedMapOfShape::new();
        map_shapes(e, ShapeEnum::Vertex, &mut vertices);
        for j in i + 1..=planes.extent() {
            if normal.is_parallel(planes.find_from_index(j).position().direction(), ang_tol) {
                let e = planes.find_key(j);
                in_plane.add(e);
                seen.add(e);
                map_shapes(e, ShapeEnum::Vertex, &mut vertices);
            }
        }
        let across: Vec<Shape> = directions.iter().filter(|(_, d)| normal.is_normal(d, ang_tol)).map(|(e, _)| e.clone()).collect();
        for block in make_connexity_blocks_compounds(&compound(&across)?, ShapeEnum::Vertex, ShapeEnum::Edge) {
            // A block counts when it is connected with the edges so far, or is a flat wire itself.
            if Explorer::find(&block, ShapeEnum::Vertex).any(|v| vertices.contains(&v)) || known.plane(&block)?.is_some() {
                for e in children(&block) {
                    in_plane.add(&e);
                }
            }
        }
        known.make_wires(&in_plane, false, &mut wires)?;
    }

    // The planes of two straight edges that meet.
    let mut at_vertex = IndexedDataMapOfShapeListOfShape::new();
    map_shapes_and_ancestors(&straight, ShapeEnum::Vertex, ShapeEnum::Edge, &mut at_vertex);
    for i in 1..=at_vertex.extent() {
        let edges = at_vertex.find_from_index(i).clone();
        for e1 in &edges {
            for e2 in &edges {
                let missing = Error::Failed("NCollection_IndexedDataMap::FindFromKey");
                if e2.is_same(e1) {
                    continue;
                }
                let (Some(&d1), Some(&d2)) = (known.tangents.seek(e1), known.tangents.seek(e2)) else {
                    return Err(missing);
                };
                if d1.is_parallel(&d2, ang_tol) {
                    continue;
                }
                let normal = d1.crossed(&d2)?;
                if normals.iter().any(|n| normal.is_parallel(n, ang_tol)) {
                    continue;
                }
                normals.push(normal);
                let mut in_plane = IndexedMapOfShape::new();
                in_plane.add(e1);
                in_plane.add(e2);
                for (e, _) in directions.iter().filter(|(_, d)| normal.is_normal(d, ang_tol)) {
                    in_plane.add(e);
                }
                known.make_wires(&in_plane, true, &mut wires)?;
            }
        }
    }

    // What is left.
    let mut used = IndexedMapOfShape::new();
    map_shapes(&compound(&wires)?, ShapeEnum::Edge, &mut used);
    let mut alone = IndexedMapOfShape::new();
    for (e, _) in directions.iter().filter(|(e, _)| !used.contains(e)) {
        alone.add(e);
    }
    known.make_wires(&alone, false, &mut wires)?;
    Ok(Some(compound(&wires)?))
}

/// BOPAlgo_Tools::WiresToFaces: a compound of the faces that the flat wires of each plane bound together.
pub fn wires_to_faces(wires: &Shape, ang_tol: f64) -> Result<Shape> {
    const MAX: f64 = 1.0e8;
    let mut known = Known::default();
    let mut flat: IndexedDataMapOfShape<(Pln, f64)> = IndexedDataMapOfShape::new();
    for w in Explorer::find(wires, ShapeEnum::Wire) {
        if let Some(p) = known.plane(&w)? {
            flat.add(&w, (p, tool::max_tolerance(&w, ShapeEnum::Edge)));
        }
    }
    let mut seen = MapOfShape::new();
    let mut faces = Vec::new();
    for i in 1..=flat.extent() {
        let w = flat.find_key(i);
        if !seen.add(w) {
            continue;
        }
        let (plane, tol) = *flat.find_from_index(i);
        let mut together = vec![w.clone()];
        for j in i + 1..=flat.extent() {
            let other = flat.find_key(j);
            let (p, t) = flat.find_from_index(j);
            if seen.contains(other)
                || !plane.position().direction().is_parallel(p.position().direction(), ang_tol)
                || plane.distance(p.location()) > tol + t
            {
                continue;
            }
            together.push(other.clone());
            seen.add(other);
        }
        let mut edges = Vec::new();
        for e in together.iter().flat_map(children) {
            edges.push(e.oriented(Orientation::Forward));
            edges.push(e.oriented(Orientation::Reversed));
        }
        // OCCT goes on with the next plane when one throws.
        let split = || -> Result<Option<Vec<Shape>>> {
            let s: HSurface = Arc::new(Surface::Plane(Plane::from_pln(&plane)));
            let face = MakeFace::surface_bounds(&s, -MAX, MAX, -MAX, MAX, precision::confusion())?.face_result()?.oriented(Orientation::Forward);
            for e in &edges {
                build_pcurve_for_edge_on_plane(&topods::edge(e)?, &face)?;
            }
            let mut b = BuilderFace::new();
            b.set_shapes(edges.clone());
            b.set_face(&face);
            b.perform()?;
            Ok((!b.has_errors()).then(|| b.areas().to_vec()))
        };
        if let Ok(Some(areas)) = split() {
            faces.extend(areas);
        }
    }
    let result = compound(&faces)?;
    let avoid = Avoid::default();
    correct_tolerances(&result, &avoid, 0.05)?;
    correct_shape_tolerances(&result, &avoid)?;
    Ok(result)
}
