// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_MeshTool (ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_MeshTool.hxx, .cxx): work on the triangles and links
//! of a mesh in the plane. DumpTriangles is left out.

use crate::circle_tool::CircleTool;
use crate::containers::{IntBoolMap, PackedMap};
use crate::ds::{DataStructureOfDelaun, MeshEdge, MeshTriangle, Selector};
use crate::error::Result;
use crate::vertex_tool::DegreeOfFreedom;
use occt_gp::precision;

/// findApexIndex: which of the nodes is opposite to the link.
fn find_apex_index(nodes: &[usize; 3], link: &MeshEdge) -> Option<usize> {
    nodes.iter().position(|&n| n != link.first_node() && n != link.last_node())
}

/// checkCircle: whether the circle through the nodes holds the point.
pub fn check_circle(ds: &DataStructureOfDelaun, nodes: &[usize; 3], point: usize) -> bool {
    let p = |n: usize| ds.get_node(n).coord();
    CircleTool::make_circle(p(nodes[0]), p(nodes[1]), p(nodes[2])).is_some_and(|(location, radius)| {
        p(point).subtracted(location).square_modulus() - radius * radius < precision::square_confusion()
    })
}

/// addLink: its number, and whether it runs from the first to the second node.
pub fn add_link(ds: &mut DataStructureOfDelaun, first_node: usize, last_node: usize) -> (usize, bool) {
    let info = ds.add_link(MeshEdge::new(first_node, last_node, DegreeOfFreedom::Free));
    (info.unsigned_abs() as usize, info > 0)
}

/// addTriangle: gives its links.
pub fn add_triangle(ds: &mut DataStructureOfDelaun, p1: usize, p2: usize, p3: usize) -> Result<[usize; 3]> {
    let links = [add_link(ds, p1, p2), add_link(ds, p2, p3), add_link(ds, p3, p1)];
    let edges = links.map(|(e, _)| e);
    ds.add_element(MeshTriangle::new(edges, links.map(|(_, o)| o), DegreeOfFreedom::Free))?;
    Ok(edges)
}

/// Legalize: turns the link, and then the links around it, where the two triangles on it are not Delaunay's.
pub fn legalize(ds: &mut DataStructureOfDelaun, link_index: usize) -> Result<()> {
    let mut stack = vec![link_index];
    let mut used = PackedMap::new();
    while let Some(link_index) = stack.pop() {
        occt_parallel::tick();
        used.add(link_index);
        let link = *ds.get_link(link_index);
        let pair = *ds.elements_connected_to(link_index);
        if link.movability() == DegreeOfFreedom::Frontier || pair.extent() != 2 {
            continue;
        }
        let nodes = [1, 2].map(|k| ds.element_nodes(ds.get_element(pair.index(k) as usize)));
        let (Some(a), Some(b)) = (find_apex_index(&nodes[0], &link), find_apex_index(&nodes[1], &link)) else { continue };
        if check_circle(ds, &nodes[0], nodes[1][b]) || check_circle(ds, &nodes[1], nodes[0][a]) {
            for t in pair.iter() {
                ds.remove_element(t);
            }
            ds.remove_link(link_index, false);
            for (n, own, other) in [(nodes[0], a, nodes[1][b]), (nodes[1], b, nodes[0][a])] {
                // addTriangleAndUpdateStack
                let edges = add_triangle(ds, n[own], n[(own + 1) % 3], other)?;
                stack.extend(edges.into_iter().filter(|&e| !used.contains(e)));
            }
        }
    }
    Ok(())
}

/// EraseItemsConnectedTo: the triangles and links at a node, and that.
pub fn erase_items_connected_to(ds: &mut DataStructureOfDelaun, node: usize) {
    let mut selector = Selector::new();
    selector.neighbours_of_node(ds, node);
    let mut loop_edges = IntBoolMap::new();
    erase_triangles(ds, selector.elements(), &mut loop_edges);
    erase_free_links_in(ds, &loop_edges);
    ds.remove_node(node, false);
}

/// CleanFrontierLinks: removes the triangles outside of the frontier links, and what hangs on them.
pub fn clean_frontier_links(ds: &mut DataStructureOfDelaun) {
    let mut to_erase = PackedMap::new();
    for frontier in get_edges_by_type(ds, DegreeOfFreedom::Frontier).iter() {
        let link = *ds.get_link(frontier);
        let outer = ds.elements_connected_to(frontier).iter().find_map(|t| {
            let element = ds.get_element(t);
            let n = (0..3).find(|&n| element.edges()[n] == frontier && !element.orientations[n])?;
            Some((t, element.edges(), n))
        });
        if let Some((t, e, n)) = outer {
            to_erase.add(t);
            for k in 1..=2 {
                collect_triangles_on_free_links_around_nodes_of(ds, &link, e[(n + k) % 3], &mut to_erase);
            }
        }
    }
    let mut loop_edges = IntBoolMap::new();
    erase_triangles(ds, &to_erase, &mut loop_edges);
    erase_free_links_in(ds, &loop_edges);
}

/// EraseTriangles
pub fn erase_triangles(ds: &mut DataStructureOfDelaun, triangles: &PackedMap, loop_edges: &mut IntBoolMap) {
    for t in triangles.iter() {
        erase_triangle(ds, t, loop_edges);
    }
}

/// EraseTriangle: its links go into `loop_edges`. One that comes there a second time is removed.
pub fn erase_triangle(ds: &mut DataStructureOfDelaun, triangle: usize, loop_edges: &mut IntBoolMap) {
    let element = *ds.get_element(triangle);
    ds.remove_element(triangle);
    for (e, o) in element.edges().into_iter().zip(element.orientations) {
        if !loop_edges.bind(e, o) {
            loop_edges.unbind(e);
            ds.remove_link(e, false);
        }
    }
}

/// EraseFreeLinks: all links without a triangle, of whatever kind.
pub fn erase_free_links(ds: &mut DataStructureOfDelaun) {
    for i in 1..=ds.nb_links() {
        if ds.elements_connected_to(i).is_empty() && ds.get_link(i).movability() != DegreeOfFreedom::Deleted {
            ds.get_link_mut(i).set_movability(DegreeOfFreedom::Free);
            ds.remove_link(i, false);
        }
    }
}

/// EraseFreeLinks(Links)
pub fn erase_free_links_in(ds: &mut DataStructureOfDelaun, links: &IntBoolMap) {
    for link in links.keys() {
        if ds.elements_connected_to(link).is_empty() {
            ds.remove_link(link, false);
        }
    }
}

/// collectTrianglesOnFreeLinksAroundNodesOf
fn collect_triangles_on_free_links_around_nodes_of(
    ds: &DataStructureOfDelaun,
    constraint: &MeshEdge,
    start_link: usize,
    triangles: &mut PackedMap,
) {
    let mut used = PackedMap::new();
    let mut stack = vec![start_link];
    used.add(start_link);
    let ends = [constraint.first_node(), constraint.last_node()];
    while let Some(index) = stack.pop() {
        occt_parallel::tick();
        let link = ds.get_link(index);
        let touches = ends.contains(&link.first_node()) || ends.contains(&link.last_node());
        if link.movability() != DegreeOfFreedom::Free || !touches {
            continue;
        }
        for t in ds.elements_connected_to(index).iter() {
            triangles.add(t);
            stack.extend(ds.get_element(t).edges().into_iter().filter(|&e| e != index && used.add(e)));
        }
    }
}

/// GetEdgesByType
pub fn get_edges_by_type(ds: &DataStructureOfDelaun, edge_type: DegreeOfFreedom) -> PackedMap {
    let mut result = PackedMap::new();
    for e in ds.links_of_domain().iter() {
        if ds.get_link(e).movability() == edge_type {
            result.add(e);
        }
    }
    result
}
