// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeStepWire`.

use super::make_step_edge::make_step_edge;
use super::make_step_vertex::make_step_vertex;
use super::{topological_item, MakeWireError, Tool};
use crate::entities::step_geom::CartesianPoint;
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{OrNull, Result};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_brepadaptor::WireExplorer;
use occt_geom::{geom2d::GeomCurve2d, Curve, GeomCurve, GeomSurface, Surface};
use occt_gp::precision;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisEdge;
use occt_shapeanalysis::shape_extend::WireData;
use occt_shapefix::ShapeFixWire;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp;
use occt_topo::{Face, Orientation, ShapeEnum, Vertex, Wire};

type Made = Result<std::result::Result<Ref<ss::TopologicalRepresentationItem>, MakeWireError>>;

/// `TopoDSToStep_MakeStepWire::Init`.
pub fn make_step_wire(
    model: &mut StepModel,
    w: &Wire,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Made {
    if tool.is_bound(w) {
        return Ok(Ok(tool.find(model, w).or_null("the entity of a wire")?));
    }
    if matches!(w.orientation(), Orientation::Internal | Orientation::External) {
        fp.add_warning(w, " Wire(internal/external) from Non Manifold Topology");
        return Ok(Err(MakeWireError::NonManifoldWire));
    }
    if tool.faceted {
        poly_loop(model, w, tool, fp, factors)
    } else {
        edge_loop(model, w, tool, fp, factors)
    }
}

fn poly_loop(model: &mut StepModel, w: &Wire, tool: &mut Tool, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    let mut polygon = Vec::new();
    let mut edges = WireExplorer::with_face(w, &tool.current_face)?;
    while edges.more() {
        occt_parallel::tick();
        let edge = edges.current();
        let (first, last) = top_exp::vertices(edge, false);
        let vertex = if edge.orientation() == Orientation::Forward { first } else { last };
        let made = make_step_vertex(model, &vertex, tool, fp, factors)?;
        let point = model.get::<ss::VertexPoint>(made).and_then(|v| v.vertex_geometry);
        polygon.push(model.cast::<CartesianPoint>(point));
        edges.next()?;
    }
    if polygon.len() < 3 {
        fp.add_warning(w, " PolyLoop: Wire has less than 3 points");
        return Ok(Err(MakeWireError::Other));
    }
    let entity = model.make(ss::PolyLoop { base: ss::Loop { base: topological_item() }, polygon });
    tool.bind(w, entity);
    Ok(Ok(entity.into()))
}

fn edge_loop(model: &mut StepModel, w: &Wire, tool: &mut Tool, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    let mut fix = ShapeFixWire::from_wire_face(&w.oriented(Orientation::Forward), &tool.current_face, precision::confusion())?;
    // On a torus the edges can only be brought into order in space and on the surface at once.
    fix.fix_reorder(true)?;
    let wire = fix.wire_data();

    if let Some(vertex) = vertex_of_seams(wire).filter(|_| is_whole_surface(wire, &tool.current_face)) {
        let vertex = make_step_vertex(model, &vertex, tool, fp, factors)?;
        let base = ss::Loop { base: topological_item() };
        let loop_vertex = model.cast(vertex);
        let entity = model.make(ss::VertexLoop { base, loop_vertex });
        tool.bind(w, entity);
        return Ok(Ok(entity.into()));
    }

    let mut edge_list = Vec::new();
    for i in 1..=wire.nb_edges() {
        let edge = wire.edge(i);
        if bt::degenerated(&edge) {
            fp.add_warning(w, " EdgeLoop: Degenerated Pcurve not mapped");
            continue;
        }
        let Ok(made) = make_step_edge(model, &edge, tool, fp, factors)? else {
            fp.add_warning(w, " EdgeLoop: an Edge not mapped");
            return Ok(Err(MakeWireError::Other));
        };
        let base = ss::Edge { base: topological_item(), edge_start: None, edge_end: None };
        let edge_element = model.cast(made);
        let orientation = edge.orientation() == Orientation::Forward;
        edge_list.push(Some(model.make(ss::OrientedEdge { base, edge_element, orientation })));
    }
    if edge_list.is_empty() {
        fp.add_warning(w, " No Edges of this Wire were mapped");
        return Ok(Err(MakeWireError::Other));
    }
    let entity = model.make(ss::EdgeLoop { base: ss::Loop { base: topological_item() }, edge_list });
    tool.bind(w, entity);
    Ok(Ok(entity.into()))
}

/// Whether a wire goes round all of its surface, and a reader sees that from a vertex alone. A circle that is turned about an
/// axis which it crosses is a surface with two parts: the vertex does not say which of them is the face. If there are holes
/// beside the vertex, OCCT's reader takes only a sphere for whole.
fn is_whole_surface(wire: &WireData, face: &Face) -> bool {
    let Some(surface) = bt::surface(face).0 else { return true };
    if !matches!(&*surface, Surface::Sphere(_)) && top_exp::Explorer::find(face, ShapeEnum::Wire).count() > 1 {
        return false;
    }
    let sae = ShapeAnalysisEdge::new();
    let (mut low, mut high) = ([f64::MAX; 2], [f64::MIN; 2]);
    for i in 1..=wire.nb_edges() {
        let (Some(c), first, last) = sae.pcurve_face(&wire.edge(i), face, true) else { return true };
        for p in [first, last].into_iter().filter_map(|t| c.value(t).ok()) {
            for (k, x) in [p.x(), p.y()].into_iter().enumerate() {
                low[k] = low[k].min(x);
                high[k] = high[k].max(x);
            }
        }
    }
    let (u1, u2, mut v1, mut v2) = surface.bounds();
    if let Surface::Revolution(s) = &*surface {
        // The file has the curve without the ends that it was trimmed to.
        let mut meridian = s.basis_curve();
        while let Curve::Trimmed(c) = &**meridian {
            occt_parallel::tick();
            meridian = c.basis_curve();
        }
        (v1, v2) = (meridian.first_parameter(), meridian.last_parameter());
    }
    let is_all = |k: usize, size: f64| high[k] - low[k] > size * (1. - 1e-6);
    is_all(0, u2 - u1) && is_all(1, v2 - v1)
}

/// The first vertex of a wire that only runs along a seam and back, like that of a whole sphere. Such a wire is written as
/// that vertex.
fn vertex_of_seams(wire: &WireData) -> Option<Vertex> {
    let mut edges = WireData::new();
    for i in 1..=wire.nb_edges() {
        let edge = wire.edge(i);
        if !bt::degenerated(&edge) {
            edges.add_edge(&edge, 0);
        }
    }
    let nb = edges.nb_edges();
    if nb % 2 != 0 {
        return None;
    }
    // Two neighbours that are the same edge: the first of them becomes the last one of the wire.
    let same = (1..nb).find(|&i| edges.edge(i).is_same(&edges.edge(i + 1)))?;
    edges.set_last(same);
    let is_back = (nb / 2 + 1..=nb).all(|i| edges.edge(i).is_same(&edges.edge(nb - i + 1)));
    is_back.then(|| ShapeAnalysisEdge::new().first_vertex(&edges.edge(1)))
}
