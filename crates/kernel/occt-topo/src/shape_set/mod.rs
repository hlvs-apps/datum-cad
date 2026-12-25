// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What a shape shares, numbered for a `.brep` file: TopTools_ShapeSet, TopTools_LocationSet, BRepTools_ShapeSet and
//! the sets of GeomTools for the text format, and their twins of BinTools for the binary one. Both number the same
//! things in the same order.

pub(crate) mod geom_read;
pub(crate) mod geom_write;

use crate::brep::{CurveRepresentation, PointRepresentation, TFace};
use crate::error::{Error, Result};
use crate::poly::{mesh_purpose, HTriangulation, Polygon3D, PolygonOnTriangulation};
use crate::top_loc::Location;
use crate::topods::{Builder, Edge, Shape};
use occt_geom::geom2d::{Curve2d, HCurve2d};
use occt_geom::{Curve, HCurve, HSurface, Surface};
use std::collections::HashMap;
use std::sync::Arc;

/// An indexed map of handles, told apart by their address (NCollection_IndexedMap of Handle(Standard_Transient)).
pub(crate) struct PtrMap<T> {
    index: HashMap<usize, usize>,
    pub items: Vec<Arc<T>>,
}

impl<T> Default for PtrMap<T> {
    fn default() -> Self {
        PtrMap { index: HashMap::new(), items: Vec::new() }
    }
}

impl<T> PtrMap<T> {
    pub fn add(&mut self, h: &Arc<T>) -> usize {
        let k = Arc::as_ptr(h) as *const u8 as usize;
        if let Some(&i) = self.index.get(&k) {
            return i;
        }
        self.items.push(h.clone());
        self.index.insert(k, self.items.len());
        self.items.len()
    }
    /// FindIndex, 0 for what is not in the map.
    pub fn find(&self, h: Option<&Arc<T>>) -> usize {
        h.and_then(|h| self.index.get(&(Arc::as_ptr(h) as *const u8 as usize)).copied()).unwrap_or(0)
    }
}

/// TopTools_LocationSet / BinTools_LocationSet: locations numbered from 1; 0 is the identity.
#[derive(Default)]
pub struct LocationSet {
    index: HashMap<u64, Vec<usize>>,
    items: Vec<Location>,
}

impl LocationSet {
    /// NCollection_IndexedMap::FindIndex
    pub(crate) fn find_index(&self, l: &Location) -> usize {
        self.index.get(&l.hash_code()).and_then(|v| v.iter().copied().find(|&i| self.items[i - 1] == *l)).unwrap_or(0)
    }
    /// NCollection_IndexedMap::Add
    pub(crate) fn map_add(&mut self, l: &Location) -> usize {
        let i = self.find_index(l);
        if i > 0 {
            return i;
        }
        self.items.push(l.clone());
        let n = self.items.len();
        self.index.entry(l.hash_code()).or_default().push(n);
        n
    }
    /// Clear
    pub fn clear(&mut self) {
        *self = LocationSet::default();
    }
    /// Add: the elementary locations `l` is made of, then `l`.
    pub fn add(&mut self, l: &Location) -> usize {
        if l.is_identity() {
            return 0;
        }
        let n = self.find_index(l);
        if n > 0 {
            return n;
        }
        let mut nl = l.clone();
        loop {
            occt_parallel::tick();
            self.map_add(&Location::from_datum(nl.first_datum()));
            nl = nl.next_location().clone();
            if nl.is_identity() {
                break;
            }
        }
        self.map_add(l)
    }
    /// Location(I)
    pub fn location(&self, i: i32) -> Result<Location> {
        if i == 0 {
            return Ok(Location::default());
        }
        usize::try_from(i.wrapping_sub(1)).ok().and_then(|i| self.items.get(i)).cloned().ok_or(Error::Format("location index"))
    }
    /// Index(L)
    pub fn index(&self, l: &Location) -> usize {
        if l.is_identity() {
            0
        } else {
            self.find_index(l)
        }
    }
    /// NbLocations
    pub fn nb_locations(&self) -> usize {
        self.items.len()
    }
    /// The locations, the first is number 1.
    pub fn items(&self) -> &[Location] {
        &self.items
    }
    pub(crate) fn into_items(self) -> Vec<Location> {
        self.items
    }
}

/// myTriangulations: an indexed map by handle. The value says if the normals are written, and the first one stays.
#[derive(Default)]
pub(crate) struct Triangulations {
    index: HashMap<usize, usize>,
    pub items: Vec<(HTriangulation, bool)>,
}

impl Triangulations {
    fn add(&mut self, t: &HTriangulation, normals: bool) {
        if !self.index.contains_key(&t.addr()) {
            self.items.push((t.clone(), normals));
            self.index.insert(t.addr(), self.items.len());
        }
    }
    pub fn find(&self, t: Option<&HTriangulation>) -> usize {
        t.and_then(|t| self.index.get(&t.addr()).copied()).unwrap_or(0)
    }
}

/// TopTools_ShapeSet with BRepTools_ShapeSet, or BinTools_ShapeSet: the shapes, locations, curves, surfaces and meshes of
/// the shapes that were added.
#[derive(Default)]
pub struct ShapeSet {
    with_triangles: bool,
    with_normals: bool,
    pub(crate) shapes: Vec<Shape>,
    shape_index: HashMap<usize, usize>,
    pub(crate) locations: LocationSet,
    pub(crate) curves: PtrMap<Curve>,
    pub(crate) curves2d: PtrMap<Curve2d>,
    pub(crate) surfaces: PtrMap<Surface>,
    pub(crate) polygons3d: PtrMap<Polygon3D>,
    pub(crate) nodes: PtrMap<PolygonOnTriangulation>,
    pub(crate) triangulations: Triangulations,
}

impl ShapeSet {
    /// SetWithTriangles, SetWithNormals. Without triangles the mesh of a face that has no surface is kept all the same.
    pub fn new(with_triangles: bool, with_normals: bool) -> ShapeSet {
        ShapeSet { with_triangles, with_normals, ..Default::default() }
    }

    /// IsWithTriangles
    pub fn is_with_triangles(&self) -> bool {
        self.with_triangles
    }

    /// Add: the number of `s`, 0 for a null shape.
    pub fn add(&mut self, s: &Shape) -> usize {
        let Some(t) = s.tshape() else { return 0 };
        self.locations.add(s.location());
        let key = Arc::as_ptr(t) as usize;
        if let Some(&i) = self.shape_index.get(&key) {
            return i;
        }
        let s2 = s.located(Location::default());
        self.add_geometry(&s2);
        for c in t.children().iter() {
            self.add(c);
        }
        self.shapes.push(s2);
        let i = self.shapes.len();
        self.shape_index.insert(key, i);
        i
    }

    /// Index(S) of the shape without its location, 0 for what was not added.
    pub fn index(&self, s: &Shape) -> usize {
        s.tshape().and_then(|t| self.shape_index.get(&(Arc::as_ptr(t) as usize)).copied()).unwrap_or(0)
    }

    /// Locations
    pub fn locations(&self) -> &LocationSet {
        &self.locations
    }

    /// NbShapes
    pub fn nb_shapes(&self) -> usize {
        self.shapes.len()
    }

    /// BRepTools_ShapeSet::AddGeometry, BinTools_ShapeSet::AddShape
    fn add_geometry(&mut self, s: &Shape) {
        let Some(t) = s.tshape() else { return };
        if let Some(tv) = t.vertex_data() {
            for pr in &tv.points {
                match pr {
                    PointRepresentation::OnCurve { curve, .. } => {
                        if let Some(c) = curve {
                            self.curves.add(c);
                        }
                    }
                    PointRepresentation::OnCurveOnSurface { pcurve, surface, .. } => {
                        if let Some(c) = pcurve {
                            self.curves2d.add(c);
                        }
                        self.add_surface(surface);
                    }
                    PointRepresentation::OnSurface { surface, .. } => self.add_surface(surface),
                }
                self.locations.add(pr.location());
            }
        }
        if let Some(te) = t.edge_data() {
            for cr in &te.curves {
                match cr {
                    CurveRepresentation::Curve3D { g, curve } => {
                        if let Some(c) = curve {
                            self.curves.add(c);
                            self.locations.add(&g.location);
                        }
                    }
                    CurveRepresentation::CurveOnSurface { g, pcurve, surface, .. } => {
                        self.add_surface(surface);
                        self.curves2d.add(pcurve);
                        self.locations.add(&g.location);
                    }
                    CurveRepresentation::CurveOnClosedSurface { g, pcurve, pcurve2, surface, .. } => {
                        self.add_surface(surface);
                        self.curves2d.add(pcurve);
                        self.locations.add(&g.location);
                        self.curves2d.add(pcurve2);
                    }
                    CurveRepresentation::CurveOn2Surfaces { location, surface, surface2, location2, .. } => {
                        self.add_surface(surface);
                        self.locations.add(location);
                        self.add_surface(surface2);
                        self.locations.add(location2);
                    }
                    _ if !self.with_triangles => {}
                    CurveRepresentation::Polygon3D { location, polygon } => {
                        if let Some(p) = polygon {
                            self.polygons3d.add(p);
                            self.locations.add(location);
                        }
                    }
                    CurveRepresentation::PolygonOnTriangulation { location, triangulation, polygon } => {
                        self.add_nodes(triangulation.as_ref(), polygon.as_ref(), location);
                    }
                    CurveRepresentation::PolygonOnClosedTriangulation { location, triangulation, polygon, polygon2 } => {
                        self.add_nodes(triangulation.as_ref(), polygon.as_ref(), location);
                        if let Some(p) = polygon2 {
                            self.nodes.add(p);
                        }
                    }
                    CurveRepresentation::PolygonOnSurface { location, surface, .. }
                    | CurveRepresentation::PolygonOnClosedSurface { location, surface, .. } => {
                        self.add_surface(surface);
                        self.locations.add(location);
                    }
                }
            }
        }
        if let Some(tf) = t.face_data() {
            self.add_surface(&tf.surface);
            if let Some(t) = self.mesh_of(&tf) {
                self.triangulations.add(t, self.with_normals || tf.surface.is_none());
            }
            self.locations.add(&tf.location);
        }
    }

    /// The mesh of a face that goes into the file.
    pub(crate) fn mesh_of<'a>(&self, tf: &'a TFace) -> Option<&'a HTriangulation> {
        tf.triangulation(mesh_purpose::NONE).filter(|_| self.with_triangles || tf.surface.is_none())
    }

    fn add_nodes(&mut self, t: Option<&HTriangulation>, p: Option<&Arc<PolygonOnTriangulation>>, l: &Location) {
        if let Some(t) = t {
            self.triangulations.add(t, false);
        }
        if let Some(p) = p {
            self.nodes.add(p);
        }
        self.locations.add(l);
    }

    fn add_surface(&mut self, s: &Option<HSurface>) {
        if let Some(s) = s {
            self.surfaces.add(s);
        }
    }
}

/// The locations, curves, surfaces and meshes read from a file. A number out of the table is a null handle.
#[derive(Default)]
pub(crate) struct Geometry {
    pub locations: LocationSet,
    pub curves2d: Vec<Option<HCurve2d>>,
    pub curves: Vec<Option<HCurve>>,
    pub surfaces: Vec<Option<HSurface>>,
    pub polygons3d: Vec<Option<Arc<Polygon3D>>>,
    pub nodes: Vec<Option<Arc<PolygonOnTriangulation>>>,
    pub triangulations: Vec<Option<HTriangulation>>,
}

pub(crate) fn get<T: Clone>(v: &[Option<T>], i: i32) -> Option<T> {
    usize::try_from(i.wrapping_sub(1)).ok().and_then(|i| v.get(i)).cloned().flatten()
}

impl Geometry {
    pub fn loc(&self, l: i32) -> Location {
        self.locations.location(l).unwrap_or_default()
    }

    /// Gives the edge the polygon of number `c`.
    pub fn add_polygon3d(&self, e: &Edge, c: i32, l: &Location) -> Result<()> {
        match get(&self.polygons3d, c) {
            Some(p) => Builder.update_edge_polygon3d(e, Some(p), l),
            None => Ok(()),
        }
    }

    /// Gives the edge the nodes it has in the triangulation of number `t`; two rows of them for a seam.
    pub fn add_polygons_on_triangulation(&self, e: &Edge, pt: i32, pt2: Option<i32>, t: i32, l: &Location) -> Result<()> {
        let (p1, t) = (get(&self.nodes, pt), get(&self.triangulations, t));
        let p2 = pt2.map(|pt2| get(&self.nodes, pt2));
        let (Some(p1), Some(t)) = (p1, t) else { return Ok(()) };
        if let Some(None) = p2 {
            return Ok(());
        }
        let p2 = p2.flatten();
        let nb = t.read().nb_nodes();
        if p1.nodes.iter().chain(p2.iter().flat_map(|p| &p.nodes)).any(|&n| n > nb) {
            return Err(Error::Format("node index"));
        }
        match p2 {
            Some(p2) => Builder.update_edge_polygons_on_triangulation(e, Some(p1), Some(p2), Some(&t), l),
            None => Builder.update_edge_polygon_on_triangulation(e, Some(p1), Some(&t), l),
        }
    }
}
