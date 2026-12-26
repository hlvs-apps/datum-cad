// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_Delaun (ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_Delaun.hxx, .cxx): the Delaunay triangulation of points
//! in the plane by Watson's algorithm, with links that have to be in it.
//!
//! UseEdge is left out: OCCT's does nothing. The recursion of killTrianglesOnIntersectingLinks runs on a stack of its
//! own, so that a large mesh does not use up the one of the thread.

use crate::circle_tool::CircleTool;
use crate::containers::{heap_sort, Cursor, IntBoolMap, Marks, PackedMap};
use crate::ds::{DataStructureOfDelaun, MeshEdge, MeshTriangle, Selector};
use crate::error::Result;
use crate::geom_tool::{int_seg_seg, IntFlag};
use crate::vertex_tool::{DegreeOfFreedom, MeshVertex};
use occt_bnd::{BndB2d, BndBox2d};
use occt_gp::{precision, Pnt2d, Vec2d, XY};
use std::collections::VecDeque;
use std::f64::consts::PI;

const ANG_DEVIATION_90_DEG: f64 = 90.0 * (PI / 180.0);
const ANGLE_2PI: f64 = 2.0 * PI;
const PRECISION: f64 = precision::p_confusion();
const PRECISION2: f64 = PRECISION * PRECISION;

/// UpdateBndBox
fn box_of(p1: &XY, p2: &XY) -> BndB2d {
    let mut b = BndB2d::new();
    b.add_xy(p1);
    b.add_xy(p2);
    b.enlarge(PRECISION);
    b
}

/// The number of a link without its direction.
#[inline]
fn id(info: i32) -> usize {
    info.unsigned_abs() as usize
}

#[inline]
fn oriented(link: usize, forward: bool) -> i32 {
    if forward {
        link as i32
    } else {
        -(link as i32)
    }
}

/// ComparatorOfIndexedVertexOfDelaun: along the direction (1, 1).
fn sort_vertices(ds: &DataStructureOfDelaun, indices: &mut [usize]) {
    let mut keyed: Vec<(f64, usize)> = indices
        .iter()
        .map(|&i| {
            let p = ds.get_node(i).coord();
            (p.x() + p.y(), i)
        })
        .collect();
    heap_sort(&mut keyed, |a, b| a.0 < b.0);
    for (to, (_, i)) in indices.iter_mut().zip(keyed) {
        *to = i;
    }
}

/// ReplaceFlag: where createAndReplacePolygonLink puts the new link.
#[derive(Clone, Copy, PartialEq, Eq)]
enum ReplaceFlag {
    Replace,
    InsertAfter,
}

/// A closed row of links, each with its sign, and the box of each.
#[derive(Clone, Default)]
struct Polygon {
    links: Vec<i32>,
    boxes: Vec<BndB2d>,
}

impl Polygon {
    fn len(&self) -> usize {
        self.links.len()
    }
    fn push(&mut self, link: i32, b: BndB2d) {
        self.links.push(link);
        self.boxes.push(b);
    }
    fn clear(&mut self) {
        self.links.clear();
        self.boxes.clear();
    }
}

/// The links that killTrianglesAroundVertex works on.
struct Kill<'a> {
    polygon: &'a Polygon,
    /// The links of the polygon.
    ignored: Marks,
    vertices: Vec<usize>,
    is_vertex: Marks,
    survived: Marks,
    /// Links that do not cross the polygon.
    uncrossed: Marks,
    loop_edges: IntBoolMap,
}

/// BRepMesh_Delaun
pub struct Delaun {
    pub mesh_data: DataStructureOfDelaun,
    pub circles: CircleTool,
    sup_vert: Vec<usize>,
    init_circles: bool,
    sup_trian: MeshTriangle,
    /// Hanging ends, and links that are left out for a while: meshLeftPolygonOf's.
    dead_links: Marks,
    leprous_links: Marks,
    /// Frontier links that got no triangle when the constraints were last looked at.
    bare_frontier: Vec<usize>,
}

impl Delaun {
    fn over(mesh_data: DataStructureOfDelaun, reserved: usize) -> Self {
        Delaun {
            mesh_data,
            circles: CircleTool::new(reserved),
            sup_vert: Vec::with_capacity(3),
            init_circles: false,
            sup_trian: MeshTriangle::default(),
            dead_links: Marks::default(),
            leprous_links: Marks::default(),
            bare_frontier: Vec::new(),
        }
    }
    /// BRepMesh_Delaun(OldMesh, CellsCountU, CellsCountV, FillCircles): a mesh that is there already.
    pub fn from_mesh(ds: DataStructureOfDelaun, cells_u: i32, cells_v: i32, fill_circles: bool) -> Result<Self> {
        let mut d = Self::over(ds, 0);
        if fill_circles {
            d.init_circles_tool(cells_u, cells_v)?;
        }
        Ok(d)
    }
    /// BRepMesh_Delaun(Vertices)
    pub fn from_vertices(vertices: &[MeshVertex]) -> Result<Self> {
        Self::with_vertices(DataStructureOfDelaun::new(vertices.len()), vertices)
    }
    /// BRepMesh_Delaun(OldMesh, Vertices)
    pub fn with_vertices(ds: DataStructureOfDelaun, vertices: &[MeshVertex]) -> Result<Self> {
        let mut d = Self::over(ds, vertices.len());
        if vertices.len() > 2 {
            let mut indices: Vec<usize> = vertices.iter().map(|v| d.mesh_data.add_node(*v, false)).collect();
            d.perform(&mut indices, -1, -1)?;
        }
        Ok(d)
    }
    /// BRepMesh_Delaun(OldMesh, VertexIndices, CellsCountU, CellsCountV)
    pub fn with_ds(ds: DataStructureOfDelaun, vertex_indices: &mut [usize], cells_u: i32, cells_v: i32) -> Result<Self> {
        let mut d = Self::over(ds, vertex_indices.len());
        d.perform(vertex_indices, cells_u, cells_v)?;
        Ok(d)
    }
    /// Circles
    pub fn circles_mut(&mut self) -> &mut CircleTool {
        &mut self.circles
    }
    /// SetAuxVertices
    pub fn set_aux_vertices(&mut self, vertices: Vec<usize>) {
        self.sup_vert = vertices;
    }
    #[inline]
    fn coord(&self, node: usize) -> XY {
        *self.mesh_data.get_node(node).coord()
    }
    /// InitCirclesTool: the circles of the triangles that are there.
    pub fn init_circles_tool(&mut self, cells_u: i32, cells_v: i32) -> Result<()> {
        let mut b = BndBox2d::new();
        for i in 1..=self.mesh_data.nb_nodes() {
            b.add_pnt(&Pnt2d::from_xy(self.coord(i)));
        }
        b.enlarge(PRECISION);
        self.init_circles_tool_in(&b, cells_u, cells_v)?;
        let elements: Vec<usize> = self.mesh_data.elements_of_domain().iter().collect();
        for i in elements {
            let [a, b, c] = self.mesh_data.element_nodes(self.mesh_data.get_element(i));
            let (a, b, c) = (self.coord(a), self.coord(b), self.coord(c));
            self.circles.bind_triangle(i, &a, &b, &c);
        }
        Ok(())
    }
    /// initCirclesTool
    fn init_circles_tool_in(&mut self, b: &BndBox2d, cells_u: i32, cells_v: i32) -> Result<()> {
        let (min_x, min_y, max_x, max_y) = b.get()?;
        // (OCCT means to take 7 for more than 1000 nodes, but asks for more than 100 first.)
        let scaler = if self.mesh_data.nb_nodes() > 100 { 5 } else { 2 };
        self.circles.set_min_max_size(XY::new(min_x, min_y), XY::new(max_x, max_y));
        self.circles
            .set_cell_size((max_x - min_x) / cells_u.max(scaler) as f64, (max_y - min_y) / cells_v.max(scaler) as f64);
        self.init_circles = true;
        Ok(())
    }
    /// perform: the first triangle is large enough to hold all.
    fn perform(&mut self, vertex_indices: &mut [usize], cells_u: i32, cells_v: i32) -> Result<()> {
        if vertex_indices.len() <= 2 {
            return Ok(());
        }
        let mut b = BndBox2d::new();
        for &i in vertex_indices.iter() {
            b.add_pnt(&Pnt2d::from_xy(self.coord(i)));
        }
        b.enlarge(PRECISION);
        self.init_circles_tool_in(&b, cells_u, cells_v)?;
        self.super_mesh(&b)?;
        sort_vertices(&self.mesh_data, vertex_indices);
        self.compute(vertex_indices)
    }
    /// superMesh
    fn super_mesh(&mut self, b: &BndBox2d) -> Result<()> {
        let (min_x, min_y, max_x, max_y) = b.get()?;
        let (delta_x, delta_y) = (max_x - min_x, max_y - min_y);
        let (delta_min, delta_max) = (delta_x.min(delta_y), delta_x.max(delta_y));
        let delta = delta_x + delta_y;
        for p in [
            XY::new((min_x + max_x) / 2.0, max_y + delta_max),
            XY::new(min_x - delta, min_y - delta_min),
            XY::new(max_x + delta, min_y - delta_min),
        ] {
            let node = self.mesh_data.add_node(MeshVertex::new(p, 0, DegreeOfFreedom::Free), false);
            self.sup_vert.push(node);
        }
        let v = [self.sup_vert[0], self.sup_vert[1], self.sup_vert[2]];
        let info: [i32; 3] =
            std::array::from_fn(|i| self.mesh_data.add_link(MeshEdge::new(v[i], v[(i + 1) % 3], DegreeOfFreedom::Free)));
        self.sup_trian = MeshTriangle::new(info.map(id), info.map(|i| i > 0), DegreeOfFreedom::Free);
        Ok(())
    }
    /// deleteTriangle: its links go into `loop_edges`. One that comes there a second time is deleted.
    fn delete_triangle(&mut self, index: usize, loop_edges: &mut IntBoolMap) {
        self.delete_triangle_but(index, loop_edges, None);
    }
    /// deleteTriangle, where the links in `kept` are not deleted.
    fn delete_triangle_but(&mut self, index: usize, loop_edges: &mut IntBoolMap, kept: Option<&Marks>) {
        if self.init_circles {
            self.circles.delete(index);
        }
        let element = *self.mesh_data.get_element(index);
        self.mesh_data.remove_element(index);
        for (e, o) in element.edges().into_iter().zip(element.orientations) {
            if !loop_edges.bind(e, o) {
                loop_edges.unbind(e);
                if !kept.is_some_and(|kept| kept.contains(e)) {
                    self.mesh_data.remove_link(e, false);
                }
            }
        }
    }
    /// compute
    fn compute(&mut self, vertex_indices: &[usize]) -> Result<()> {
        let mut loop_edges = IntBoolMap::new();
        for e in self.sup_trian.edges() {
            loop_edges.bind(e, true);
        }
        if let Some(&first) = vertex_indices.first() {
            // Three triangles with the first node and the links of the super triangle.
            self.create_triangles(first, &mut loop_edges)?;
            self.create_triangles_on_new_vertices(vertex_indices)?;
        }
        self.remove_aux_elements();
        Ok(())
    }
    /// RemoveAuxElements: the triangles at the corners of the super triangle, and these.
    pub fn remove_aux_elements(&mut self) {
        let mut loop_edges = IntBoolMap::new();
        let mut selector = Selector::new();
        for &v in &self.sup_vert {
            selector.neighbours_of_node(&self.mesh_data, v);
        }
        for t in selector.elements().iter() {
            self.delete_triangle(t, &mut loop_edges);
        }
        self.remove_free_links(&loop_edges);
        for i in 0..self.sup_vert.len() {
            self.mesh_data.remove_node(self.sup_vert[i], false);
        }
    }
    /// Removes those of `links` that have no triangle any more.
    fn remove_free_links(&mut self, links: &IntBoolMap) {
        for e in links.keys() {
            if self.mesh_data.elements_connected_to(e).is_empty() {
                self.mesh_data.remove_link(e, false);
            }
        }
    }
    /// createTriangles: between a node and the links of a polygon.
    fn create_triangles(&mut self, vertex_index: usize, poly: &mut IntBoolMap) -> Result<()> {
        let mut loop_edges: VecDeque<i32> = VecDeque::new();
        let mut external_edges: VecDeque<usize> = VecDeque::new();
        let vertex_coord = self.coord(vertex_index);
        for (edge_id, is_positive) in poly.iter() {
            let edge = *self.mesh_data.get_link(edge_id);
            let (first, last) = if is_positive {
                (edge.first_node(), edge.last_node())
            } else {
                (edge.last_node(), edge.first_node())
            };
            let nodes = [first, vertex_index, last];
            let (first_vertex, last_vertex) = (self.coord(first), self.coord(last));
            let edge_dir = last_vertex.subtracted(first_vertex);
            let edge_len = edge_dir.modulus();
            if edge_len < PRECISION {
                continue;
            }
            let edge_dir = XY::new(edge_dir.x() / edge_len, edge_dir.y() / edge_len);
            let first_link_dir = first_vertex.subtracted(vertex_coord);
            let last_link_dir = vertex_coord.subtracted(last_vertex);
            let dist12 = first_link_dir.crossed(edge_dir);
            let dist23 = edge_dir.crossed(last_link_dir);
            if dist12.abs() < PRECISION || dist23.abs() < PRECISION {
                continue;
            }
            let edge_info = oriented(edge_id, is_positive);
            let info = [
                self.mesh_data.add_link(MeshEdge::new(nodes[1], nodes[0], DegreeOfFreedom::Free)),
                edge_info,
                self.mesh_data.add_link(MeshEdge::new(nodes[2], nodes[1], DegreeOfFreedom::Free)),
            ];
            if dist12 > 0.0 && dist23 > 0.0 {
                self.add_triangle(info, nodes)?;
            } else {
                loop_edges.push_back(edge_info);
                let longer = first_link_dir.square_modulus() > last_link_dir.square_modulus();
                external_edges.push_back(id(if longer { info[0] } else { info[2] }));
            }
        }

        poly.clear();
        while let Some(e) = external_edges.pop_front() {
            occt_parallel::tick();
            let pair = *self.mesh_data.elements_connected_to(e);
            if !pair.is_empty() {
                self.delete_triangle(pair.first_index() as usize, poly);
            }
        }
        self.remove_free_links(poly);
        while let Some(info) = loop_edges.pop_front() {
            occt_parallel::tick();
            if self.mesh_data.get_link(id(info)).movability() != DegreeOfFreedom::Deleted {
                self.mesh_left_polygon_of(id(info), info > 0, None)?;
            }
        }
        Ok(())
    }
    /// createTrianglesOnNewVertices
    fn create_triangles_on_new_vertices(&mut self, vertex_indices: &[usize]) -> Result<()> {
        let (tol_u, tol_v) = self.mesh_data.data().get_tolerance();
        let sq_tol = tol_u * tol_u + tol_v * tol_v;
        let mut loop_edges = IntBoolMap::new();
        let mut circles: Vec<usize> = Vec::new();
        for &vertex_index in vertex_indices {
            loop_edges.reset();
            let vertex = *self.mesh_data.get_node(vertex_index);
            circles.clear();
            circles.extend_from_slice(self.circles.select(vertex.coord()));

            // A node comes into the mesh where it lies in a triangle, and all triangles that go for it have to hang
            // together with that one.
            let mut found = None;
            for (at, &circle) in circles.iter().enumerate() {
                let Some(on_edge) = self.contains(circle, &vertex, sq_tol) else { continue };
                // A free node too close to a frontier edge can be left out.
                if on_edge != 0
                    && self.mesh_data.get_link(on_edge).movability() != DegreeOfFreedom::Free
                    && vertex.movability() == DegreeOfFreedom::Free
                {
                    continue;
                }
                found = Some(at);
                break;
            }
            let Some(at) = found else { continue };
            let triangle = circles.remove(at);
            self.delete_triangle(triangle, &mut loop_edges);
            while let Some(at) = circles.iter().position(|&c| {
                let e = self.mesh_data.get_element(c).edges();
                e.into_iter().any(|e| loop_edges.is_bound(e))
            }) {
                occt_parallel::tick();
                let triangle = circles.remove(at);
                self.delete_triangle(triangle, &mut loop_edges);
            }
            self.create_triangles(vertex_index, &mut loop_edges)?;
        }
        self.process_constraints()
    }
    /// ProcessConstraints
    pub fn process_constraints(&mut self) -> Result<()> {
        self.insert_internal_edges()?;
        self.frontier_adjust()
    }
    /// insertInternalEdges: triangles that cross an internal link make room for it.
    fn insert_internal_edges(&mut self) -> Result<()> {
        for link in self.get_edges_by_type(DegreeOfFreedom::Fixed).iter() {
            // On which sides of the link there is a triangle yet to come.
            let mut is_go = [true, true];
            for t in self.mesh_data.elements_connected_to(link).iter() {
                let element = self.mesh_data.get_element(t);
                if let Some(i) = element.edges().into_iter().position(|e| e == link) {
                    is_go[if element.orientations[i] { 0 } else { 1 }] = false;
                }
            }
            if is_go[0] {
                self.mesh_left_polygon_of(link, true, None)?;
            }
            if is_go[1] {
                self.mesh_left_polygon_of(link, false, None)?;
            }
        }
        Ok(())
    }
    /// isBoundToFrontier: whether the triangles around the node lead from the link to one that is not free.
    fn is_bound_to_frontier(&self, ref_node: usize, ref_link: usize) -> bool {
        let mut stack = vec![ref_link];
        let mut visited: Vec<usize> = Vec::new();
        while let Some(current) = stack.pop() {
            occt_parallel::tick();
            let pair = self.mesh_data.elements_connected_to(current);
            if pair.is_empty() {
                return false;
            }
            for t in pair.iter() {
                for e in self.mesh_data.get_element(t).edges() {
                    if e == current {
                        continue;
                    }
                    let edge = self.mesh_data.get_link(e);
                    if edge.first_node() != ref_node && edge.last_node() != ref_node {
                        continue;
                    }
                    if edge.movability() != DegreeOfFreedom::Free {
                        return true;
                    }
                    if !visited.contains(&e) {
                        visited.push(e);
                        stack.push(e);
                    }
                }
            }
        }
        false
    }
    /// Whether a triangle on a free link is hemmed in by others, which have nothing to do with the super triangle.
    fn is_surrounded(&self, triangle: usize, free_edge: usize) -> bool {
        let edges = self.mesh_data.get_element(triangle).edges();
        let Some(at) = edges.iter().position(|&e| e == free_edge) else { return true };
        [1, 2].into_iter().all(|k| {
            let pair = self.mesh_data.elements_connected_to(edges[(at + k) % 3]);
            pair.extent() == 2
                && pair.iter().filter(|&t| t != triangle).all(|t| {
                    let nodes = self.mesh_data.element_nodes(self.mesh_data.get_element(t));
                    !nodes.iter().any(|n| self.sup_vert.contains(n))
                })
        })
    }
    /// cleanupMesh: takes away free triangles from outside.
    fn cleanup_mesh(&mut self) {
        loop {
            occt_parallel::tick();
            let mut loop_edges = IntBoolMap::new();
            let mut del_triangles = PackedMap::new();
            for free_edge in self.get_edges_by_type(DegreeOfFreedom::Free).iter() {
                let edge = *self.mesh_data.get_link(free_edge);
                if edge.movability() == DegreeOfFreedom::Frontier {
                    continue;
                }
                let pair = self.mesh_data.elements_connected_to(free_edge);
                if pair.is_empty() {
                    loop_edges.bind(free_edge, true);
                    continue;
                }
                let triangle = pair.first_index() as usize;
                if self.is_surrounded(triangle, free_edge) {
                    continue;
                }
                let first = self.is_bound_to_frontier(edge.first_node(), free_edge);
                let last = self.is_bound_to_frontier(edge.last_node(), free_edge);
                if !first || !last {
                    del_triangles.add(triangle);
                }
            }
            for t in del_triangles.iter() {
                self.delete_triangle(t, &mut loop_edges);
            }
            self.remove_free_links(&loop_edges);
            if del_triangles.is_empty() {
                break;
            }
        }
    }
    /// frontierAdjust
    fn frontier_adjust(&mut self) -> Result<()> {
        let frontier: Vec<usize> = self.get_edges_by_type(DegreeOfFreedom::Frontier).iter().collect();
        let mut failed_frontiers = Vec::new();
        let mut loop_edges = IntBoolMap::new();
        let mut int_frontier_edges = Marks::default();
        int_frontier_edges.clear();
        // The first pass finds triangles outside of the frontier links, the second those that came up when others were
        // replaced.
        for pass in 1..=2 {
            for &link in &frontier {
                let outer = self.mesh_data.elements_connected_to(link).iter().find(|&t| {
                    let element = self.mesh_data.get_element(t);
                    element.edges().into_iter().zip(element.orientations).any(|(e, o)| e == link && !o)
                });
                if let Some(t) = outer {
                    self.delete_triangle(t, &mut loop_edges);
                }
            }
            self.remove_free_links(&loop_edges);
            // Triangles that cross the frontier make room for it. (Not those that got none before nodes were added: where the
            // outline crosses itself each of them walks through the whole mesh, in every round.)
            for &link in &frontier {
                if self.mesh_data.elements_connected_to(link).is_empty() && self.bare_frontier.binary_search(&link).is_err() {
                    let is_success = self.mesh_left_polygon_of(link, true, Some(&mut int_frontier_edges))?;
                    if pass == 2 && !is_success {
                        failed_frontiers.push(link);
                    }
                }
            }
        }
        self.cleanup_mesh();
        // Once more, for a frontier link whose triangle on the right side has free links across other ones.
        for link in failed_frontiers {
            if self.mesh_data.elements_connected_to(link).is_empty() {
                self.mesh_left_polygon_of(link, true, Some(&mut int_frontier_edges))?;
            }
        }
        if crate::as_occt() {
            return Ok(());
        }
        self.fill_holes()?;
        self.bare_frontier = frontier.into_iter().filter(|&l| self.mesh_data.elements_connected_to(l).is_empty()).collect();
        self.bare_frontier.sort_unstable();
        Ok(())
    }
    /// meshLeftPolygonOf: collects the polygon on the left of the link, where the material is, and fills it.
    fn mesh_left_polygon_of(&mut self, start_edge: usize, is_forward: bool, skipped: Option<&mut Marks>) -> Result<bool> {
        if skipped.as_ref().is_some_and(|s| s.contains(start_edge)) || self.is_point(start_edge) {
            return Ok(true);
        }
        let Some(mut polygon) = self.left_polygon(start_edge, is_forward, skipped.as_deref(), false)? else { return Ok(false) };
        // Other than OCCT (DEPARTURES.md): a row of links with its room on the right is no polygon to be filled. OCCT removes
        // the triangles all round it, and puts none in their place.
        if !crate::as_occt() && self.poly_area(&polygon, 0, polygon.len() - 1) < 0.0 {
            return Ok(false);
        }
        self.cleanup_polygon(&polygon)?;
        self.mesh_polygon(&mut polygon, skipped)?;
        Ok(true)
    }
    /// Whether the ends of a link lie together.
    fn is_point(&self, link: usize) -> bool {
        let [a, b] = self.oriented_nodes(link as i32).map(|n| self.coord(n));
        Vec2d::from_xy(b.subtracted(a)).square_magnitude() < PRECISION2
    }
    /// Whether a link, in the direction of `info`, has room on its left that belongs to the face: the outline has it on its
    /// left.
    fn is_open(&self, info: i32) -> bool {
        let is_outside = info < 0 && self.mesh_data.get_link(id(info)).movability() == DegreeOfFreedom::Frontier;
        !is_outside && self.inner_triangle(info).is_none()
    }
    /// The first half of meshLeftPolygonOf: the polygon on the left of the link, None where the links do not close one.
    /// `is_hole`: it goes round room without triangles.
    fn left_polygon(&mut self, start_edge: usize, is_forward: bool, skipped: Option<&Marks>, is_hole: bool) -> Result<Option<Polygon>> {
        let mut polygon = Polygon::default();
        let [first_node, mut pivot_node] = self.oriented_nodes(oriented(start_edge, is_forward));
        let mut pivot = self.coord(pivot_node);
        let start = self.coord(first_node);
        let mut ref_link_dir = Vec2d::from_xy(pivot.subtracted(start));
        polygon.push(oriented(start_edge, is_forward), box_of(&start, &pivot));
        self.dead_links.clear();
        self.leprous_links.clear();
        self.leprous_links.add(start_edge);
        let mut is_skip_leprous = true;
        while pivot_node != first_node {
            occt_parallel::tick();
            let next = self.find_next_polygon_link(
                first_node,
                pivot_node,
                &pivot,
                &ref_link_dir,
                &polygon,
                skipped,
                is_skip_leprous,
                is_hole,
            )?;
            if let Some((link, node, dir, b)) = next {
                ref_link_dir = dir;
                pivot_node = node;
                pivot = self.coord(node);
                polygon.push(link, b);
                is_skip_leprous = true;
            } else {
                if polygon.len() == 1 {
                    return Ok(None);
                }
                // Back to the point before.
                let dead = id(polygon.links.pop().unwrap_or(0));
                polygon.boxes.pop();
                self.dead_links.add(dead);
                self.leprous_links.remove(dead);
                let [start_node, node] = self.oriented_nodes(polygon.links[polygon.len() - 1]);
                pivot_node = node;
                pivot = self.coord(node);
                ref_link_dir = Vec2d::from_xy(pivot.subtracted(self.coord(start_node)));
                is_skip_leprous = false;
            }
        }
        Ok((polygon.len() >= 3).then_some(polygon))
    }
    /// Other than OCCT (DEPARTURES.md): the room that triangles across the frontier leave can lie among free links only.
    /// No frontier link fills it then.
    fn fill_holes(&mut self) -> Result<()> {
        for link in self.get_edges_by_type(DegreeOfFreedom::Free).iter() {
            let l = self.mesh_data.get_link(link);
            let pair = self.mesh_data.elements_connected_to(link);
            if l.movability() != DegreeOfFreedom::Free || pair.extent() != 1 || self.is_point(link) {
                continue;
            }
            let element = self.mesh_data.get_element(pair.first_index() as usize);
            let Some(at) = element.edges().iter().position(|&e| e == link) else { continue };
            let is_forward = !element.orientations[at];
            let Some(mut polygon) = self.left_polygon(link, is_forward, None, true)? else { continue };
            if self.poly_area(&polygon, 0, polygon.len() - 1) > 0.0 {
                self.mesh_polygon(&mut polygon, None)?;
            }
        }
        Ok(())
    }
    /// findNextPolygonLink: the link at the pivot node with the greatest angle to the one before. All others there are
    /// marked as leprous and left out until a hanging end comes up. Gives the link, its other node, direction and box.
    #[allow(clippy::too_many_arguments)]
    fn find_next_polygon_link(
        &mut self,
        first_node: usize,
        pivot_node: usize,
        pivot: &XY,
        ref_link_dir: &Vec2d,
        polygon: &Polygon,
        skipped: Option<&Marks>,
        is_skip_leprous: bool,
        is_hole: bool,
    ) -> Result<Option<(i32, usize, Vec2d, BndB2d)>> {
        let mut max_angle = f64::MIN;
        let mut next = None;
        for link_id in self.mesh_data.links_connected_to(pivot_node) {
            if self.dead_links.contains(link_id) || skipped.is_some_and(|s| s.contains(link_id)) {
                continue;
            }
            let is_leprous = self.leprous_links.contains(link_id);
            if is_skip_leprous && is_leprous {
                continue;
            }
            let link = self.mesh_data.get_link(link_id);
            let info = oriented(link_id, link.first_node() == pivot_node);
            if is_hole && !self.is_open(info) {
                continue;
            }
            // Does the link belong to the mesh?
            if link.movability() == DegreeOfFreedom::Free && self.mesh_data.elements_connected_to(link_id).is_empty() {
                self.dead_links.add(link_id);
                continue;
            }
            let other_node = link.other_node(pivot_node);
            let link_dir = Vec2d::from_xy(self.mesh_data.get_node(other_node).coord().subtracted(*pivot));
            if link_dir.square_magnitude() < PRECISION2 {
                self.dead_links.add(link_id);
                continue;
            }
            if !is_leprous {
                self.leprous_links.add(link_id);
            }
            let mut angle = ref_link_dir.angle(&link_dir)?;
            let mut is_check_point_on_edge = true;
            if link.movability() == DegreeOfFreedom::Frontier && (angle.abs() - PI).abs() < precision::angular() {
                // Glued constraints: not to be tested for a crossing.
                is_check_point_on_edge = false;
                angle = angle.abs();
            }
            if angle <= max_angle {
                continue;
            }
            let is_check_end_points = other_node != first_node;
            let (is_not_intersect, b) = self.check_intersection(link, polygon, is_check_end_points, is_check_point_on_edge, true);
            if is_not_intersect {
                max_angle = angle;
                next = Some((info, other_node, link_dir, b));
            }
        }
        Ok(next)
    }
    /// checkIntersection: true where the link does not cross the polygon. Also gives the box of the link.
    fn check_intersection(
        &self,
        link: &MeshEdge,
        polygon: &Polygon,
        is_consider_end_point_touch: bool,
        is_consider_point_on_edge: bool,
        is_skip_last_edge: bool,
    ) -> (bool, BndB2d) {
        let b = box_of(self.mesh_data.get_node(link.first_node()).coord(), self.mesh_data.get_node(link.last_node()).coord());
        let len = polygon.len() - is_skip_last_edge as usize;
        let is_frontier = link.movability() == DegreeOfFreedom::Frontier;
        for (&info, poly_box) in polygon.links.iter().zip(&polygon.boxes).take(len) {
            if b.is_out(poly_box) {
                continue;
            }
            let poly_link = self.mesh_data.get_link(id(info));
            // Not between two frontier links.
            if poly_link.movability() == DegreeOfFreedom::Frontier && is_frontier {
                continue;
            }
            let (flag, _) = self.int_seg_seg(link, poly_link, is_consider_end_point_touch, is_consider_point_on_edge);
            if flag != IntFlag::NoIntersection {
                return (false, b);
            }
        }
        (true, b)
    }
    /// addTriangle: from its links with their signs. Not where no circle goes through its corners.
    fn add_triangle(&mut self, edges_info: [i32; 3], nodes: [usize; 3]) -> Result<()> {
        let triangle = MeshTriangle::new(edges_info.map(id), edges_info.map(|i| i > 0), DegreeOfFreedom::Free);
        let new = self.mesh_data.add_element(triangle)?;
        if self.init_circles {
            let [a, b, c] = nodes.map(|n| self.coord(n));
            if !self.circles.bind_triangle(new, &a, &b, &c) {
                self.mesh_data.remove_element(new);
            }
        }
        Ok(())
    }
    /// The triangle on that side of a link of a polygon on which the polygon lies.
    fn inner_triangle(&self, info: i32) -> Option<usize> {
        self.mesh_data.elements_connected_to(id(info)).iter().find(|&t| {
            let element = self.mesh_data.get_element(t);
            element.edges().into_iter().zip(element.orientations).any(|(e, o)| e == id(info) && o == (info > 0))
        })
    }
    /// cleanupPolygon: removes the triangles inside of it.
    fn cleanup_polygon(&mut self, polygon: &Polygon) -> Result<()> {
        if polygon.len() < 3 {
            return Ok(());
        }
        let mut kill = Kill {
            polygon,
            ignored: Marks::default(),
            vertices: Vec::with_capacity(polygon.len() + 2),
            is_vertex: Marks::default(),
            survived: Marks::default(),
            uncrossed: Marks::default(),
            loop_edges: IntBoolMap::new(),
        };
        kill.is_vertex.clear();
        kill.ignored.clear();
        kill.uncrossed.clear();
        for (i, &info) in polygon.links.iter().enumerate() {
            let link = id(info);
            kill.ignored.add(link);
            if let Some(t) = self.inner_triangle(info) {
                self.delete_triangle(t, &mut kill.loop_edges);
            }
            // Every second link has two new vertices.
            if i % 2 == 0 {
                for n in self.oriented_nodes(info) {
                    kill.is_vertex.add(n);
                    kill.vertices.push(n);
                }
            }
        }
        // A closed row.
        if kill.vertices.first() != kill.vertices.last() {
            kill.vertices.push(kill.vertices[0]);
        }
        kill.survived = kill.ignored.clone();
        let mut frames: Vec<(usize, usize)> = Vec::new();
        for i in 0..kill.vertices.len() - 1 {
            // Frames of nodes: the last frame goes first, but within a frame the first node.
            let mut nodes: Vec<usize> = Vec::new();
            let mut victim = Some(kill.vertices[i]);
            while let Some(v) = victim {
                occt_parallel::tick();
                let before = nodes.len();
                self.kill_triangles_around_vertex(v, &mut kill, &mut nodes)?;
                if nodes.len() > before {
                    frames.push((before, nodes.len()));
                }
                victim = frames.last_mut().map(|(at, _)| {
                    *at += 1;
                    nodes[*at - 1]
                });
                if frames.last().is_some_and(|(at, end)| at == end) {
                    frames.pop();
                }
            }
        }
        for e in kill.loop_edges.keys() {
            if !kill.ignored.contains(e) && self.mesh_data.elements_connected_to(e).is_empty() {
                self.mesh_data.remove_link(e, false);
            }
        }
        Ok(())
    }
    /// killTrianglesAroundVertex: removes the triangles and links that lie inside the polygon or cross it.
    fn kill_triangles_around_vertex(&mut self, zombie: usize, kill: &mut Kill, victims: &mut Vec<usize>) -> Result<()> {
        // (Links leave the list while it is walked.)
        let mut at = self.mesh_data.links_from(zombie);
        while let Some(link_id) = self.mesh_data.link_at(at) {
            occt_parallel::tick();
            self.kill_link_at_vertex(link_id, zombie, kill, victims)?;
            at = self.mesh_data.link_after(at);
        }
        if !crate::as_occt() {
            self.kill_triangles_across(zombie, kill);
        }
        Ok(())
    }
    /// Other than OCCT (DEPARTURES.md): a corner of the polygon can lie at a corner of a triangle, and run out through the
    /// side across from it. No link at the corner crosses the polygon then, but that side does.
    fn kill_triangles_across(&mut self, node: usize, kill: &mut Kill) {
        let mut across = Vec::new();
        for link in self.mesh_data.links_connected_to(node) {
            for t in self.mesh_data.elements_connected_to(link).iter() {
                let sides = self.mesh_data.get_element(t).edges();
                across.extend(sides.into_iter().filter(|&e| {
                    let e = self.mesh_data.get_link(e);
                    e.first_node() != node && e.last_node() != node
                }));
            }
        }
        for link in across {
            let l = self.mesh_data.get_link(link);
            let ends = [l.first_node(), l.last_node()];
            if l.movability() != DegreeOfFreedom::Deleted && self.kill_if_intersecting(link, kill) {
                self.kill_triangles_from(&ends, kill);
            }
        }
    }
    fn kill_link_at_vertex(&mut self, link_id: usize, zombie: usize, kill: &mut Kill, victims: &mut Vec<usize>) -> Result<()> {
        if kill.survived.contains(link_id) {
            return Ok(());
        }
        let link = *self.mesh_data.get_link(link_id);
        if link.movability() == DegreeOfFreedom::Frontier {
            // It stays, but if it lies on the polygon its triangles go.
            if self.check_intersection(&link, kill.polygon, false, true, false).0 {
                kill.survived.add(link_id);
                return Ok(());
            }
        } else {
            let other_node = link.other_node(zombie);
            if !kill.is_vertex.contains(other_node) {
                if self.is_vertex_inside_polygon(other_node, &kill.vertices)? {
                    victims.push(other_node);
                } else {
                    // It is outside, but the link may cross the polygon.
                    self.kill_triangles_on_intersecting_links(link_id, other_node, kill);
                    return Ok(());
                }
            }
        }
        kill.survived.add(link_id);
        self.kill_link_triangles(link_id, kill);
        Ok(())
    }
    /// isVertexInsidePolygon: by the sum of the angles.
    fn is_vertex_inside_polygon(&self, vertex: usize, polygon_vertices: &[usize]) -> Result<bool> {
        if polygon_vertices.len() < 3 {
            return Ok(false);
        }
        let center = self.coord(vertex);
        let dir_to = |v: usize| Vec2d::from_xy(self.coord(v).subtracted(center));
        let mut prev_dir = dir_to(polygon_vertices[0]);
        if prev_dir.square_magnitude() < PRECISION2 {
            return Ok(true);
        }
        let mut total = 0.0;
        for &v in &polygon_vertices[1..] {
            let dir = dir_to(v);
            if dir.square_magnitude() < PRECISION2 {
                return Ok(true);
            }
            total += dir.angle(&prev_dir)?;
            prev_dir = dir;
        }
        Ok((f64::abs(total) - ANGLE_2PI).abs() <= precision::angular())
    }
    /// killTrianglesOnIntersectingLinks: if the link crosses the polygon its triangles go, and the links at its end are
    /// looked at in the same way.
    fn kill_triangles_on_intersecting_links(&mut self, link: usize, end_point: usize, kill: &mut Kill) {
        if self.kill_if_intersecting(link, kill) {
            self.kill_triangles_from(&[end_point], kill);
        }
    }
    /// The links at some nodes that cross the polygon, and those at their other ends, and so on: their triangles go.
    fn kill_triangles_from(&mut self, nodes: &[usize], kill: &mut Kill) {
        let mut stack: Vec<(usize, Cursor, bool)> = nodes.iter().map(|&n| (n, self.mesh_data.links_from(n), true)).collect();
        while let Some((node, at, is_first)) = stack.last_mut() {
            occt_parallel::tick();
            if !std::mem::take(is_first) {
                *at = self.mesh_data.link_after(*at);
            }
            let (node, at) = (*node, *at);
            let Some(link) = self.mesh_data.link_at(at) else {
                stack.pop();
                continue;
            };
            let other_node = self.mesh_data.get_link(link).other_node(node);
            if self.kill_if_intersecting(link, kill) {
                stack.push((other_node, self.mesh_data.links_from(other_node), true));
            }
        }
    }
    /// Whether the link, looked at for the first time, crosses the polygon. Then its triangles are gone.
    fn kill_if_intersecting(&mut self, link: usize, kill: &mut Kill) -> bool {
        if kill.survived.contains(link) || kill.uncrossed.contains(link) {
            return false;
        }
        if self.check_intersection(self.mesh_data.get_link(link), kill.polygon, false, false, false).0 {
            // Other than OCCT (DEPARTURES.md), which takes the link for one that is dealt with: when it is between two corners
            // of the polygon, and these are looked at later, its triangles have to go.
            if crate::as_occt() { &mut kill.survived } else { &mut kill.uncrossed }.add(link);
            return false;
        }
        kill.survived.add(link);
        self.kill_link_triangles(link, kill);
        true
    }
    /// killLinkTriangles
    fn kill_link_triangles(&mut self, link: usize, kill: &mut Kill) {
        // Other than OCCT (DEPARTURES.md): a link of the polygon stays, also when the triangles on both its sides go. OCCT
        // deletes it, and then uses it in a new triangle.
        let kept = (!crate::as_occt()).then_some(&kill.ignored);
        for _ in 0..self.mesh_data.elements_connected_to(link).extent() {
            let first = self.mesh_data.elements_connected_to(link).first_index();
            if first >= 0 {
                self.delete_triangle_but(first as usize, &mut kill.loop_edges, kept);
            }
        }
    }
    /// getOrientedNodes: the start and the end of a link with its sign.
    #[inline]
    fn oriented_nodes(&self, info: i32) -> [usize; 2] {
        let link = self.mesh_data.get_link(id(info));
        if info > 0 {
            [link.first_node(), link.last_node()]
        } else {
            [link.last_node(), link.first_node()]
        }
    }
    /// processLoop: meshes the links between two of the polygon as a polygon of their own. (Places count from 0.)
    fn process_loop(&mut self, link_from: usize, link_to: usize, polygon: &Polygon) -> Result<()> {
        if link_to < link_from + 4 {
            return Ok(());
        }
        let mut part = Polygon {
            links: polygon.links[link_from + 1..link_to].to_vec(),
            boxes: polygon.boxes[link_from + 1..link_to].to_vec(),
        };
        self.mesh_polygon(&mut part, None)
    }
    /// createAndReplacePolygonLink
    fn create_and_replace_polygon_link(
        &mut self,
        nodes: [usize; 2],
        points: [XY; 2],
        at: usize,
        flag: ReplaceFlag,
        polygon: &mut Polygon,
    ) {
        let new = self.mesh_data.add_link(MeshEdge::new(nodes[0], nodes[1], DegreeOfFreedom::Free));
        let b = box_of(&points[0], &points[1]);
        match flag {
            ReplaceFlag::Replace => {
                polygon.links[at] = new;
                polygon.boxes[at] = b;
            }
            ReplaceFlag::InsertAfter => {
                polygon.links.insert(at + 1, new);
                polygon.boxes.insert(at + 1, b);
            }
        }
    }
    /// meshPolygon: straightens out crossings of the frontier links in it, then fills it with triangles.
    fn mesh_polygon(&mut self, polygon: &mut Polygon, skipped: Option<&mut Marks>) -> Result<()> {
        if self.mesh_elementary_polygon(polygon)? {
            return Ok(());
        }
        if !self.correct_boundary(polygon, skipped)? {
            return Ok(());
        }
        let mut parts: VecDeque<Polygon> = VecDeque::new();
        let mut current = std::mem::take(polygon);
        loop {
            occt_parallel::tick();
            let cut = self.decompose_simple_polygon(&mut current)?;
            if cut.len() > 0 {
                parts.push_back(cut);
            }
            if current.len() == 0 {
                match parts.pop_front() {
                    Some(p) => current = p,
                    None => return Ok(()),
                }
            }
        }
    }
    /// The first half of meshPolygon. False where the polygon is dealt with already. (Places count from 0.)
    fn correct_boundary(&mut self, polygon: &mut Polygon, mut skipped: Option<&mut Marks>) -> Result<bool> {
        let small_loop_area = 0.001 * self.poly_area(polygon, 0, polygon.len() - 1).abs();
        let is_frontier = |ds: &DataStructureOfDelaun, info: i32| ds.get_link(id(info)).movability() == DegreeOfFreedom::Frontier;
        let mut at = 0;
        'links: while at + 1 < polygon.len() {
            occt_parallel::tick();
            let info = polygon.links[at];
            if !is_frontier(&self.mesh_data, info) {
                at += 1;
                continue;
            }
            let mut cur_edge = *self.mesh_data.get_link(id(info));
            let mut cur_nodes = self.oriented_nodes(info);
            let mut cur_pnts = cur_nodes.map(|n| self.coord(n));
            let mut next_at = at + 1;
            while next_at < polygon.len() {
                occt_parallel::tick();
                let next_info = polygon.links[next_at];
                if !is_frontier(&self.mesh_data, next_info) {
                    next_at += 1;
                    continue;
                }
                let next_edge = *self.mesh_data.get_link(id(next_info));
                let mut next_nodes = self.oriented_nodes(next_info);
                let mut next_pnts = next_nodes.map(|n| self.coord(n));
                let (flag, int_pnt) = self.int_seg_seg(&cur_edge, &next_edge, false, true);
                let mut is_remove_from_first = false;
                let mut is_add_replacing_edge = true;
                let mut remove_to = next_at;
                match flag {
                    IntFlag::Cross => {
                        let mut loop_area = self.poly_area(polygon, at + 1, next_at);
                        let vec1 = cur_pnts[1].subtracted(int_pnt);
                        let vec2 = next_pnts[0].subtracted(int_pnt);
                        loop_area += vec1.crossed(vec2) / 2.0;
                        if loop_area.abs() > small_loop_area {
                            next_nodes[1] = cur_nodes[0];
                            next_pnts[1] = cur_pnts[0];
                            self.create_and_replace_polygon_link(next_nodes, next_pnts, next_at, ReplaceFlag::Replace, polygon);
                            self.process_loop(at, next_at, polygon)?;
                            return Ok(false);
                        }
                        // The nearer end.
                        let square_distance = |p: &XY| Pnt2d::from_xy(int_pnt).square_distance(&Pnt2d::from_xy(*p));
                        let is_close_to_start = square_distance(&next_pnts[0]) < square_distance(&next_pnts[1]);
                        let end = if is_close_to_start { 0 } else { 1 };
                        cur_nodes[1] = next_nodes[end];
                        cur_pnts[1] = next_pnts[end];
                        if is_close_to_start {
                            remove_to -= 1;
                        }
                        // Here only frontier links can cross one another.
                        if let Some(skipped) = skipped.as_deref_mut() {
                            for &l in &polygon.links[at..=remove_to] {
                                skipped.add(id(l));
                            }
                        }
                    }
                    IntFlag::PointOnSegment => {
                        // Which of the two is touched by the other's end?
                        let touching = (0..2).find(|&k| {
                            let vec1 = next_pnts[0].subtracted(cur_pnts[k]);
                            let vec2 = next_pnts[1].subtracted(cur_pnts[k]);
                            vec1.crossed(vec2).abs() < PRECISION
                        });
                        if let Some(k) = touching {
                            // Split the second link.
                            is_add_replacing_edge = false;
                            is_remove_from_first = k == 0;
                            let split = [next_nodes[0], cur_nodes[k], next_nodes[1]];
                            let split_pnts = [next_pnts[0], cur_pnts[k], next_pnts[1]];
                            for (i, flag) in [ReplaceFlag::Replace, ReplaceFlag::InsertAfter].into_iter().enumerate() {
                                self.create_and_replace_polygon_link(
                                    [split[i], split[i + 1]],
                                    [split_pnts[i], split_pnts[i + 1]],
                                    next_at,
                                    flag,
                                    polygon,
                                );
                            }
                            self.process_loop(at + k, remove_to, polygon)?;
                        } else {
                            // Split the first link.
                            self.create_and_replace_polygon_link(
                                [next_nodes[1], cur_nodes[1]],
                                [next_pnts[1], cur_pnts[1]],
                                at,
                                ReplaceFlag::InsertAfter,
                                polygon,
                            );
                            cur_nodes[1] = next_nodes[1];
                            cur_pnts[1] = next_pnts[1];
                            remove_to += 1;
                            self.process_loop(at + 1, remove_to, polygon)?;
                        }
                    }
                    IntFlag::Glued => {
                        if cur_nodes[1] == next_nodes[0] {
                            cur_nodes[1] = next_nodes[1];
                            cur_pnts[1] = next_pnts[1];
                        }
                    }
                    IntFlag::Same => {
                        self.process_loop(at, next_at, polygon)?;
                        is_remove_from_first = true;
                        is_add_replacing_edge = false;
                    }
                    IntFlag::NoIntersection | IntFlag::EndPointTouch => {
                        next_at += 1;
                        continue;
                    }
                }
                if is_add_replacing_edge {
                    self.create_and_replace_polygon_link(cur_nodes, cur_pnts, at, ReplaceFlag::Replace, polygon);
                    cur_edge = *self.mesh_data.get_link(id(polygon.links[at]));
                }
                let remove_from = if is_remove_from_first { at } else { at + 1 };
                if remove_from <= remove_to {
                    polygon.links.drain(remove_from..=remove_to);
                    polygon.boxes.drain(remove_from..=remove_to);
                }
                if is_remove_from_first {
                    // The link that is at this place now.
                    continue 'links;
                }
                next_at = at + 1;
            }
            at += 1;
        }
        Ok(true)
    }
    /// meshElementaryPolygon: false where the polygon has more than three links.
    fn mesh_elementary_polygon(&mut self, polygon: &Polygon) -> Result<bool> {
        if polygon.len() != 3 {
            return Ok(polygon.len() < 3);
        }
        let info = [polygon.links[0], polygon.links[1], polygon.links[2]];
        let edge1 = self.mesh_data.get_link(id(info[0]));
        let edge2 = self.mesh_data.get_link(id(info[1]));
        let mut nodes = [edge1.first_node(), edge1.last_node(), edge2.first_node()];
        if nodes[2] == nodes[0] || nodes[2] == nodes[1] {
            nodes[2] = edge2.last_node();
        }
        self.add_triangle(info, nodes)?;
        Ok(true)
    }
    /// decomposeSimplePolygon: cuts the best triangle on the first link off. What is on the other side of it is given
    /// back, what is left stays in `polygon`. (`it` counts from 1, as in OCCT.)
    fn decompose_simple_polygon(&mut self, polygon: &mut Polygon) -> Result<Polygon> {
        let mut cut = Polygon::default();
        if self.mesh_elementary_polygon(polygon)? {
            polygon.clear();
            return Ok(cut);
        }
        let first_info = polygon.links[0];
        let [n0, n1] = self.oriented_nodes(first_info);
        let (v0, v1) = (self.coord(n0), self.coord(n1));
        let mut ref_edge_dir = Vec2d::from_xy(v1.subtracted(v0));
        let ref_edge_len = ref_edge_dir.magnitude();
        if ref_edge_len < PRECISION {
            polygon.clear();
            return Ok(cut);
        }
        ref_edge_dir = ref_edge_dir.divided(ref_edge_len);

        // The point nearest to the end of the first link.
        let mut used: Option<(usize, usize, XY)> = None;
        let (mut opt_angle, mut min_dist) = (0.0, f64::MAX);
        let len = polygon.len();
        for it in 3..=len {
            let info = polygon.links[it - 1];
            let pivot_node = self.oriented_nodes(info)[0];
            // The ends touch here.
            if pivot_node == n1 {
                continue;
            }
            let pivot = self.coord(pivot_node);
            let distance_dir = Vec2d::from_xy(pivot.subtracted(v1));
            let dist = ref_edge_dir.crossed(&distance_dir);
            let angle = ref_edge_dir.angle(&distance_dir)?.abs();
            let abs_dist = dist.abs();
            if abs_dist < PRECISION || dist < 0.0 {
                continue;
            }
            if abs_dist >= min_dist && (angle <= opt_angle || angle > ANG_DEVIATION_90_DEG) {
                continue;
            }
            let crosses = [(n0, v0), (n1, v1)].into_iter().any(|(node, vertex)| {
                let b = box_of(&vertex, &pivot);
                let check_link = MeshEdge::new(node, pivot_node, DegreeOfFreedom::Free);
                (2..=len).filter(|&k| k != it && !b.is_out(&polygon.boxes[k - 1])).any(|k| {
                    let poly_link = self.mesh_data.get_link(id(polygon.links[k - 1]));
                    !check_link.is_equal(poly_link)
                        && self.int_seg_seg(&check_link, poly_link, false, false).0 != IntFlag::NoIntersection
                })
            });
            if crosses {
                continue;
            }
            opt_angle = angle;
            min_dist = abs_dist;
            used = Some((it, pivot_node, pivot));
        }
        let Some((used_link, n2, v2)) = used else {
            polygon.clear();
            return Ok(cut);
        };
        let new1 = self.mesh_data.add_link(MeshEdge::new(n1, n2, DegreeOfFreedom::Free));
        let new2 = self.mesh_data.add_link(MeshEdge::new(n2, n0, DegreeOfFreedom::Free));
        self.add_triangle([first_info, new1, new2], [n0, n1, n2])?;
        if used_link == 3 {
            polygon.links.remove(0);
            polygon.boxes.remove(0);
            polygon.links[0] = -new2;
            polygon.boxes[0] = box_of(&v0, &v2);
        } else {
            // On both sides of the triangle there is a part.
            if used_link < len {
                cut.push(-new2, box_of(&v0, &v2));
                cut.links.extend(polygon.links.drain(used_link - 1..));
                cut.boxes.extend(polygon.boxes.drain(used_link - 1..));
            } else {
                polygon.links.pop();
                polygon.boxes.pop();
            }
            polygon.links[0] = -new1;
            polygon.boxes[0] = box_of(&v1, &v2);
        }
        Ok(cut)
    }
    /// RemoveVertex
    pub fn remove_vertex(&mut self, vertex: &MeshVertex) -> Result<()> {
        let mut selector = Selector::new();
        selector.neighbours_of_vertex(&mut self.mesh_data, vertex);
        let mut loop_edges = IntBoolMap::new();
        for t in selector.elements().iter() {
            self.delete_triangle(t, &mut loop_edges);
        }
        let mut count = loop_edges.len() as i32;
        let Some((mut edge_id, is_positive)) = loop_edges.iter().next() else { return Ok(()) };
        let mut polygon = Polygon::default();
        let [last_node, mut pivot_node] = self.oriented_nodes(oriented(edge_id, is_positive));
        polygon.push(oriented(edge_id, is_positive), box_of(&self.coord(last_node), &self.coord(pivot_node)));
        loop_edges.unbind(edge_id);
        while pivot_node != last_node {
            occt_parallel::tick();
            let next = self.mesh_data.links_connected_to(pivot_node).find(|&l| l != edge_id && loop_edges.is_bound(l));
            if let Some(link) = next {
                edge_id = link;
                let edge = *self.mesh_data.get_link(link);
                let is_last = edge.last_node() == pivot_node;
                // (That is the pivot node again, whichever end it is: OCCT goes no further, and leaves the hole.)
                let node = if is_last { edge.last_node() } else { edge.first_node() };
                polygon.push(oriented(link, is_last), box_of(&self.coord(node), &self.coord(pivot_node)));
                pivot_node = node;
                loop_edges.unbind(link);
            }
            if count <= 0 {
                break;
            }
            count -= 1;
        }
        self.mesh_polygon(&mut polygon, None)
    }
    /// AddVertices
    pub fn add_vertices(&mut self, vertices: &mut [usize]) -> Result<()> {
        sort_vertices(&self.mesh_data, vertices);
        self.create_triangles_on_new_vertices(vertices)
    }
    /// getEdgesByType: for `Free` all links with less than two triangles.
    pub fn get_edges_by_type(&self, edge_type: DegreeOfFreedom) -> PackedMap {
        let mut result = PackedMap::new();
        for e in self.mesh_data.links_of_domain().iter() {
            let is_to_add = if edge_type == DegreeOfFreedom::Free {
                self.mesh_data.elements_connected_to(e).extent() <= 1
            } else {
                self.mesh_data.get_link(e).movability() == edge_type
            };
            if is_to_add {
                result.add(e);
            }
        }
        result
    }
    /// Contains: whether the triangle holds the vertex. Gives the link on which that lies, 0 for none.
    fn contains(&self, triangle: usize, vertex: &MeshVertex, sq_tolerance: f64) -> Option<usize> {
        let element = self.mesh_data.get_element(triangle);
        let e = element.edges();
        let points = self.mesh_data.element_nodes(element).map(|n| self.coord(n));
        // calculateDist
        let mut distance = [0.0; 3];
        let (mut sq_min_dist, mut nearest) = (f64::MAX, 0);
        for i in 0..3 {
            let edge = points[(i + 1) % 3].subtracted(points[i]);
            let sq_modulus = edge.square_modulus();
            if sq_modulus <= PRECISION2 {
                return None;
            }
            distance[i] = edge.crossed(vertex.coord().subtracted(points[i]));
            let dist = distance[i] * distance[i] / sq_modulus;
            if dist < sq_min_dist {
                nearest = i;
                sq_min_dist = dist;
            }
        }
        let mut on_edge = 0;
        if sq_min_dist <= sq_tolerance {
            if self.mesh_data.get_link(e[nearest]).movability() != DegreeOfFreedom::Free {
                return None;
            }
            on_edge = e[nearest];
        }
        distance.iter().all(|&d| d >= 0.0).then_some(on_edge)
    }
    /// intSegSeg
    fn int_seg_seg(&self, a: &MeshEdge, b: &MeshEdge, end_point_touch: bool, point_on_edge: bool) -> (IntFlag, XY) {
        let p = |n: usize| self.mesh_data.get_node(n).coord();
        let (flag, at) =
            int_seg_seg(p(a.first_node()), p(a.last_node()), p(b.first_node()), p(b.last_node()), end_point_touch, point_on_edge);
        (flag, at.xy())
    }
    /// polyArea: of the loop between two links. (Places count from 0.)
    fn poly_area(&self, polygon: &Polygon, start: usize, end: usize) -> f64 {
        if start >= end || start >= polygon.len() {
            return 0.0;
        }
        let ref_pnt = self.coord(self.oriented_nodes(polygon.links[start])[0]);
        let mut area = 0.0;
        for &info in &polygon.links[start + 1..=end] {
            let [a, b] = self.oriented_nodes(info).map(|n| self.coord(n).subtracted(ref_pnt));
            area += a.crossed(b);
        }
        area / 2.0
    }
}
