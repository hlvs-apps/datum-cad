// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What a shape shares, numbered for a `.brep` file: TopTools_ShapeSet, TopTools_LocationSet, BRepTools_ShapeSet and
//! the sets of GeomTools for the text format, and their twins of BinTools for the binary one. Both number the same
//! things in the same order.

pub(crate) mod geom_read;
pub(crate) mod geom_write;

use crate::brep::{CurveRepresentation, PointRepresentation};
use crate::error::{Error, Result};
use crate::top_loc::Location;
use crate::topods::Shape;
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
        usize::try_from(i - 1).ok().and_then(|i| self.items.get(i)).cloned().ok_or(Error::Format("location index"))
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

/// TopTools_ShapeSet with BRepTools_ShapeSet, or BinTools_ShapeSet: the shapes, locations, curves and surfaces of the
/// shapes that were added.
#[derive(Default)]
pub struct ShapeSet {
    pub(crate) shapes: Vec<Shape>,
    shape_index: HashMap<usize, usize>,
    pub(crate) locations: LocationSet,
    pub(crate) curves: PtrMap<Curve>,
    pub(crate) curves2d: PtrMap<Curve2d>,
    pub(crate) surfaces: PtrMap<Surface>,
}

impl ShapeSet {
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
                    // Written without triangles: no polygons either.
                    _ => {}
                }
            }
        }
        if let Some(tf) = t.face_data() {
            self.add_surface(&tf.surface);
            self.locations.add(&tf.location);
        }
    }

    fn add_surface(&mut self, s: &Option<HSurface>) {
        if let Some(s) = s {
            self.surfaces.add(s);
        }
    }
}

/// The locations, curves and surfaces read from a file. A number out of the table is a null handle.
#[derive(Default)]
pub(crate) struct Geometry {
    pub locations: LocationSet,
    pub curves2d: Vec<Option<HCurve2d>>,
    pub curves: Vec<Option<HCurve>>,
    pub surfaces: Vec<Option<HSurface>>,
}

pub(crate) fn get<T: Clone>(v: &[Option<T>], i: i32) -> Option<T> {
    usize::try_from(i - 1).ok().and_then(|i| v.get(i)).cloned().flatten()
}

impl Geometry {
    pub fn loc(&self, l: i32) -> Location {
        self.locations.location(l).unwrap_or_default()
    }
}
