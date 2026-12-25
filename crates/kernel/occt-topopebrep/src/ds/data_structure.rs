// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_DataStructure.{hxx,cxx}`.
//!
//! In the C++ everybody holds a reference to one data structure and changes it, often while reading it through another
//! reference. So all functions here take `&self`: what they read comes back as a copy (geometry, shapes and
//! interferences are shared, a copy is cheap), and what the C++ changes through `Change...` is changed in a closure.
//! The closure gets a copy that is stored when it returns, so it may read the data structure, but changes it makes to
//! the same entry by another way are lost: do those outside.
//!
//! Overloads: the function with an index keeps the name, the one with a shape ends in `_of`; setters start with
//! `set_`. `FindKeep` is `true` by default in the C++.

use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::fmt;

use occt_geom::HSurface;
use occt_topo::topods;
use occt_topo::{Edge, IndexedDataMapOfShape, IndexedMapOfShape, Shape};

use super::{
    Config, Curve, CurveData, HInterference, ListOfInterference, Point, PointData, ShapeData, ShapeWithState, Surface,
    SurfaceData,
};
use crate::error::{Error, Result};
use crate::handle::Handle;
use crate::tool::shape_tool;

/// `NCollection_IndexedDataMap<TopoDS_Shape, TopOpeBRepDS_ShapeWithState, TopTools_ShapeMapHasher>`.
pub type IndexedDataMapOfShapeWithState = IndexedDataMapOfShape<ShapeWithState>;

/// The new geometry of an operation (surfaces, curves and points with an index from 1), the shapes it touches, and the
/// interferences of both.
#[derive(Default)]
pub struct DataStructure {
    nb_surfaces: Cell<i32>,
    surfaces: RefCell<BTreeMap<i32, SurfaceData>>,
    nb_curves: Cell<i32>,
    curves: RefCell<BTreeMap<i32, CurveData>>,
    nb_points: Cell<i32>,
    points: RefCell<BTreeMap<i32, PointData>>,
    shapes: RefCell<IndexedDataMapOfShape<ShapeData>>,
    section_edges: RefCell<IndexedMapOfShape>,
    /// What the C++ hands out for an entry that is not there. A caller may change it, and the next one sees that.
    empty_list_of_interference: RefCell<ListOfInterference>,
    empty_point: Cell<Point>,
    empty_surface: RefCell<Surface>,
    empty_curve: RefCell<Curve>,
    new_surface: RefCell<IndexedDataMapOfShape<HSurface>>,
    isfafa: Cell<bool>,
    map_of_shape_with_state_obj: RefCell<IndexedDataMapOfShapeWithState>,
    map_of_shape_with_state_tool: RefCell<IndexedDataMapOfShapeWithState>,
    map_of_rejected_shapes_obj: RefCell<IndexedMapOfShape>,
    map_of_rejected_shapes_tool: RefCell<IndexedMapOfShape>,
}

impl fmt::Debug for DataStructure {
    /// How much there is of what.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DataStructure")
            .field("surfaces", &self.nb_surfaces())
            .field("curves", &self.nb_curves())
            .field("points", &self.nb_points())
            .field("shapes", &self.nb_shapes())
            .finish_non_exhaustive()
    }
}

/// Changes a copy of the cell's content and stores it.
fn change_in<T: Clone, R>(cell: &RefCell<T>, f: impl FnOnce(&mut T) -> R) -> R {
    let mut copy = cell.borrow().clone();
    let r = f(&mut copy);
    let old = cell.replace(copy);
    drop(old);
    r
}

fn to_usize(i: i32) -> usize {
    usize::try_from(i).unwrap_or(0)
}

impl DataStructure {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Init()`: empties it. The new surfaces of faces stay, as in the C++.
    pub fn init(&self) {
        self.nb_surfaces.set(0);
        self.nb_curves.set(0);
        self.nb_points.set(0);
        self.surfaces.take();
        self.curves.take();
        self.points.take();
        self.shapes.take();
        self.map_of_shape_with_state_obj.take();
        self.map_of_shape_with_state_tool.take();
        self.map_of_rejected_shapes_obj.take();
        self.map_of_rejected_shapes_tool.take();
        self.init_section_edges();
    }

    // Surfaces

    pub fn add_surface(&self, s: &Surface) -> i32 {
        let n = self.nb_surfaces.get() + 1;
        self.nb_surfaces.set(n);
        self.surfaces.borrow_mut().insert(n, SurfaceData::new(s.clone()));
        n
    }

    pub fn remove_surface(&self, i: i32) {
        self.surfaces.borrow_mut().remove(&i);
    }

    pub fn keep_surface(&self, i: i32) -> bool {
        self.surface(i).keep()
    }

    pub fn change_keep_surface(&self, i: i32, find_keep: bool) {
        self.change_surface(i, |s| s.change_keep(find_keep));
    }

    /// `mySurfaces.IsBound(I)`.
    pub(crate) fn is_surface_bound(&self, i: i32) -> bool {
        self.surfaces.borrow().contains_key(&i)
    }

    /// `Surface(I)`: an empty one when there is none with this index.
    pub fn surface(&self, i: i32) -> Surface {
        match self.surfaces.borrow().get(&i) {
            Some(d) => d.surface.clone(),
            None => self.empty_surface.borrow().clone(),
        }
    }

    pub fn change_surface<R>(&self, i: i32, f: impl FnOnce(&mut Surface) -> R) -> R {
        let bound = self.is_surface_bound(i);
        let mut s = self.surface(i);
        let r = f(&mut s);
        if bound {
            if let Some(d) = self.surfaces.borrow_mut().get_mut(&i) {
                d.surface = s;
            }
        } else {
            self.empty_surface.replace(s);
        }
        r
    }

    pub fn nb_surfaces(&self) -> i32 {
        self.nb_surfaces.get()
    }

    // Curves

    /// `AddCurve(S)`: the curve given gets its index too.
    pub fn add_curve(&self, c: &mut Curve) -> i32 {
        let n = self.nb_curves.get() + 1;
        self.nb_curves.set(n);
        c.change_ds_index(n);
        self.curves.borrow_mut().insert(n, CurveData::new(c.clone()));
        n
    }

    pub fn remove_curve(&self, i: i32) {
        let c = self.curve(i);
        let (s1, s2) = c.get_shapes();
        if let Some(i1) = c.get_sci1() {
            self.remove_shape_interference(&s1, i1);
        }
        if let Some(i2) = c.get_sci2() {
            self.remove_shape_interference(&s2, i2);
        }
        self.change_curve(i, |c| c.change_keep(false));
    }

    pub fn keep_curve(&self, i: i32) -> bool {
        self.curve(i).keep()
    }

    pub fn change_keep_curve(&self, i: i32, find_keep: bool) {
        self.change_curve(i, |c| c.change_keep(find_keep));
    }

    /// `myCurves.IsBound(I)`.
    pub(crate) fn is_curve_bound(&self, i: i32) -> bool {
        self.curves.borrow().contains_key(&i)
    }

    /// `Curve(I)`: an empty one when there is none with this index.
    pub fn curve(&self, i: i32) -> Curve {
        match self.curves.borrow().get(&i) {
            Some(d) => d.curve.clone(),
            None => self.empty_curve.borrow().clone(),
        }
    }

    pub fn change_curve<R>(&self, i: i32, f: impl FnOnce(&mut Curve) -> R) -> R {
        let bound = self.is_curve_bound(i);
        let mut c = self.curve(i);
        let r = f(&mut c);
        if bound {
            if let Some(d) = self.curves.borrow_mut().get_mut(&i) {
                d.curve = c;
            }
        } else {
            self.empty_curve.replace(c);
        }
        r
    }

    pub fn nb_curves(&self) -> i32 {
        self.nb_curves.get()
    }

    pub fn change_nb_curves(&self, n: i32) {
        self.nb_curves.set(n);
    }

    // Points

    pub fn add_point(&self, p: &Point) -> i32 {
        let n = self.nb_points.get() + 1;
        self.nb_points.set(n);
        self.points.borrow_mut().insert(n, PointData::new(*p));
        n
    }

    /// `AddPointSS(PDS, S1, S2)`: the C++ does not use the shapes.
    pub fn add_point_ss(&self, p: &Point, _s1: &Shape, _s2: &Shape) -> i32 {
        self.add_point(p)
    }

    pub fn remove_point(&self, i: i32) -> Result<()> {
        self.change_point(i, |p| p.change_keep(false))
    }

    pub fn keep_point(&self, i: i32) -> Result<bool> {
        Ok(self.point(i)?.keep())
    }

    pub fn change_keep_point(&self, i: i32, find_keep: bool) -> Result<()> {
        self.change_point(i, |p| p.change_keep(find_keep))
    }

    /// `myPoints.IsBound(I)`.
    pub(crate) fn is_point_bound(&self, i: i32) -> bool {
        self.points.borrow().contains_key(&i)
    }

    pub fn point(&self, i: i32) -> Result<Point> {
        if i < 1 || i > self.nb_points.get() {
            return Err(Error::Program("TopOpeBRepDS_DataStructure::Point"));
        }
        Ok(match self.points.borrow().get(&i) {
            Some(d) => d.point,
            None => self.empty_point.get(),
        })
    }

    pub fn change_point<R>(&self, i: i32, f: impl FnOnce(&mut Point) -> R) -> Result<R> {
        let bound = self.is_point_bound(i);
        let mut p = self.point(i)?;
        let r = f(&mut p);
        if bound {
            if let Some(d) = self.points.borrow_mut().get_mut(&i) {
                d.point = p;
            }
        } else {
            self.empty_point.set(p);
        }
        Ok(r)
    }

    pub fn nb_points(&self) -> i32 {
        self.nb_points.get()
    }

    // Shapes

    /// `AddShape(S)`: the index of the shape, new or not. A new shape is its own reference, oriented as itself.
    pub fn add_shape(&self, s: &Shape) -> i32 {
        self.add_new_shape(s).0
    }

    /// `AddShape(S, I)`: a new shape gets the rank of its ancestor too.
    pub fn add_shape_with_rank(&self, s: &Shape, ianc: i32) -> i32 {
        let (i, new) = self.add_new_shape(s);
        if new {
            self.set_ancestor_rank(i, ianc);
        }
        i
    }

    fn add_new_shape(&self, s: &Shape) -> (i32, bool) {
        let i = self.shapes.borrow().find_index(s) as i32;
        if i != 0 {
            return (i, false);
        }
        let i = self.shapes.borrow_mut().add(s, ShapeData::new()) as i32;
        self.set_same_domain_ref(i, i);
        self.set_same_domain_ori(i, Config::SameOriented);
        (i, true)
    }

    fn is_shape_index(&self, i: i32) -> bool {
        i >= 1 && i <= self.nb_shapes()
    }

    /// Reads the data of the shape with an index: `None` when there is none.
    fn data<R>(&self, i: i32, f: impl FnOnce(&ShapeData) -> R) -> Option<R> {
        self.is_shape_index(i).then(|| f(self.shapes.borrow().find_from_index(to_usize(i))))
    }

    /// Reads the data of a shape: `None` when it is null or not there.
    fn data_of<R>(&self, s: &Shape, f: impl FnOnce(&ShapeData) -> R) -> Option<R> {
        if s.is_null() {
            return None;
        }
        self.shapes.borrow().seek(s).map(f)
    }

    fn set_data(&self, i: i32, f: impl FnOnce(&mut ShapeData)) {
        if self.is_shape_index(i) {
            f(self.shapes.borrow_mut().change_from_index(to_usize(i)));
        }
    }

    fn set_data_of(&self, s: &Shape, f: impl FnOnce(&mut ShapeData)) {
        if !s.is_null() {
            if let Some(d) = self.shapes.borrow_mut().change_seek(s) {
                f(d);
            }
        }
    }

    pub fn keep_shape(&self, i: i32, find_keep: bool) -> bool {
        self.data(i, |d| !find_keep || d.keep).unwrap_or(false)
    }

    pub fn keep_shape_of(&self, s: &Shape, find_keep: bool) -> bool {
        self.data_of(s, |d| !find_keep || d.keep).unwrap_or(false)
    }

    pub fn change_keep_shape(&self, i: i32, find_keep: bool) {
        self.set_data(i, |d| d.keep = find_keep);
    }

    pub fn change_keep_shape_of(&self, s: &Shape, find_keep: bool) {
        self.set_data_of(s, |d| d.keep = find_keep);
    }

    pub fn nb_shapes(&self) -> i32 {
        self.shapes.borrow().extent() as i32
    }

    /// `Shape(I, FindKeep)`: a null shape when there is none.
    pub fn shape(&self, i: i32, find_keep: bool) -> Shape {
        if self.keep_shape(i, find_keep) {
            self.shapes.borrow().find_key(to_usize(i)).clone()
        } else {
            Shape::default()
        }
    }

    /// `Shape(S, FindKeep)`: the index of the shape, 0 when it is not there.
    pub fn shape_index(&self, s: &Shape, find_keep: bool) -> i32 {
        if self.has_shape(s, find_keep) {
            self.shapes.borrow().find_index(s) as i32
        } else {
            0
        }
    }

    pub fn has_geometry(&self, s: &Shape) -> bool {
        self.has_shape(s, true) && !self.shape_interferences_of(s, true).is_empty()
    }

    pub fn has_shape(&self, s: &Shape, find_keep: bool) -> bool {
        self.keep_shape_of(s, find_keep)
    }

    /// `ChangeShapes()`.
    pub fn change_shapes<R>(&self, f: impl FnOnce(&mut IndexedDataMapOfShape<ShapeData>) -> R) -> R {
        change_in(&self.shapes, f)
    }

    // Edges of the section

    pub fn init_section_edges(&self) {
        self.section_edges.take();
    }

    pub fn add_section_edge(&self, e: &Edge) -> i32 {
        self.section_edges.borrow_mut().add(e) as i32
    }

    pub fn nb_section_edges(&self) -> i32 {
        self.section_edges.borrow().extent() as i32
    }

    /// `SectionEdge(I, FindKeep)`.
    pub fn section_edge(&self, i: i32, find_keep: bool) -> Result<Edge> {
        if i < 1 || i > self.nb_section_edges() {
            return Err(Error::OutOfRange("TopOpeBRepDS_DataStructure::SectionEdge"));
        }
        let s = self.section_edges.borrow().find_key(to_usize(i)).clone();
        if self.has_shape(&s, find_keep) {
            Ok(topods::edge(&s)?)
        } else {
            Ok(Edge::default())
        }
    }

    /// `SectionEdge(E, FindKeep)`: the index of the edge, 0 when it is not there.
    pub fn section_edge_index(&self, e: &Edge, find_keep: bool) -> i32 {
        if self.keep_shape_of(e, find_keep) {
            self.section_edges.borrow().find_index(e) as i32
        } else {
            0
        }
    }

    pub fn is_section_edge(&self, e: &Edge, find_keep: bool) -> bool {
        self.keep_shape_of(e, find_keep) && self.section_edges.borrow().contains(e)
    }

    // Interferences

    pub fn surface_interferences(&self, i: i32) -> ListOfInterference {
        match self.surfaces.borrow().get(&i) {
            Some(d) => d.geometry.interferences().clone(),
            None => self.empty_list_of_interference.borrow().clone(),
        }
    }

    pub fn change_surface_interferences<R>(&self, i: i32, f: impl FnOnce(&mut ListOfInterference) -> R) -> R {
        let bound = self.is_surface_bound(i);
        let mut l = self.surface_interferences(i);
        let r = f(&mut l);
        if bound {
            if let Some(d) = self.surfaces.borrow_mut().get_mut(&i) {
                *d.geometry.change_interferences() = l;
            }
        } else {
            self.empty_list_of_interference.replace(l);
        }
        r
    }

    pub fn curve_interferences(&self, i: i32) -> ListOfInterference {
        match self.curves.borrow().get(&i) {
            Some(d) => d.geometry.interferences().clone(),
            None => self.empty_list_of_interference.borrow().clone(),
        }
    }

    pub fn change_curve_interferences<R>(&self, i: i32, f: impl FnOnce(&mut ListOfInterference) -> R) -> R {
        let bound = self.is_curve_bound(i);
        let mut l = self.curve_interferences(i);
        let r = f(&mut l);
        if bound {
            if let Some(d) = self.curves.borrow_mut().get_mut(&i) {
                *d.geometry.change_interferences() = l;
            }
        } else {
            self.empty_list_of_interference.replace(l);
        }
        r
    }

    pub fn point_interferences(&self, i: i32) -> ListOfInterference {
        match self.points.borrow().get(&i) {
            Some(d) => d.geometry.interferences().clone(),
            None => self.empty_list_of_interference.borrow().clone(),
        }
    }

    pub fn change_point_interferences<R>(&self, i: i32, f: impl FnOnce(&mut ListOfInterference) -> R) -> R {
        let bound = self.is_point_bound(i);
        let mut l = self.point_interferences(i);
        let r = f(&mut l);
        if bound {
            if let Some(d) = self.points.borrow_mut().get_mut(&i) {
                *d.geometry.change_interferences() = l;
            }
        } else {
            self.empty_list_of_interference.replace(l);
        }
        r
    }

    /// `ShapeInterferences(I, FindKeep)`.
    pub fn shape_interferences(&self, i: i32, find_keep: bool) -> Result<ListOfInterference> {
        if find_keep && !self.keep_shape(i, true) {
            return Ok(self.empty_list_of_interference.borrow().clone());
        }
        self.data(i, |d| d.interferences.clone())
            .ok_or(Error::OutOfRange("TopOpeBRepDS_DataStructure::ShapeInterferences"))
    }

    /// `ShapeInterferences(S, FindKeep)`.
    pub fn shape_interferences_of(&self, s: &Shape, find_keep: bool) -> ListOfInterference {
        if self.has_shape(s, find_keep) {
            self.data_of(s, |d| d.interferences.clone()).unwrap_or_default()
        } else {
            self.empty_list_of_interference.borrow().clone()
        }
    }

    /// `ChangeShapeInterferences(I)`.
    pub fn change_shape_interferences<R>(&self, i: i32, f: impl FnOnce(&mut ListOfInterference) -> R) -> Result<R> {
        let mut l = self
            .data(i, |d| d.interferences.clone())
            .ok_or(Error::OutOfRange("TopOpeBRepDS_DataStructure::ChangeShapeInterferences"))?;
        let r = f(&mut l);
        self.set_data(i, |d| d.interferences = l);
        Ok(r)
    }

    /// `ChangeShapeInterferences(S)`.
    pub fn change_shape_interferences_of<R>(&self, s: &Shape, f: impl FnOnce(&mut ListOfInterference) -> R) -> R {
        let there = self.has_shape(s, true);
        let mut l = self.shape_interferences_of(s, true);
        let r = f(&mut l);
        if there {
            self.set_data_of(s, |d| d.interferences = l);
        } else {
            self.empty_list_of_interference.replace(l);
        }
        r
    }

    pub fn add_shape_interference(&self, s: &Shape, i: HInterference) {
        self.change_shape_interferences_of(s, |l| l.push(i));
    }

    /// `RemoveShapeInterference(S, I)`: takes the interference out of the list of the shape, once.
    pub fn remove_shape_interference(&self, s: &Shape, i: &HInterference) {
        self.change_shape_interferences_of(s, |l| {
            if let Some(k) = Self::find_interference(l, i) {
                l.remove(k);
            }
        });
    }

    /// `FindInterference(IT, I)`: where in the list this very interference is.
    fn find_interference(l: &[HInterference], i: &HInterference) -> Option<usize> {
        l.iter().position(|x| Handle::is_same(x, i))
    }

    // Shapes with the same domain

    pub fn shape_same_domain(&self, i: i32) -> Vec<Shape> {
        self.data(i, |d| d.same_domain.clone()).unwrap_or_default()
    }

    pub fn shape_same_domain_of(&self, s: &Shape) -> Vec<Shape> {
        self.data_of(s, |d| d.same_domain.clone()).unwrap_or_default()
    }

    pub fn change_shape_same_domain<R>(&self, i: i32, f: impl FnOnce(&mut Vec<Shape>) -> R) -> Result<R> {
        let mut l = self
            .data(i, |d| d.same_domain.clone())
            .ok_or(Error::OutOfRange("TopOpeBRepDS_DataStructure::ChangeShapeSameDomain"))?;
        let r = f(&mut l);
        self.set_data(i, |d| d.same_domain = l);
        Ok(r)
    }

    pub fn change_shape_same_domain_of<R>(&self, s: &Shape, f: impl FnOnce(&mut Vec<Shape>) -> R) -> Result<R> {
        let mut l = self
            .data_of(s, |d| d.same_domain.clone())
            .ok_or(Error::NoSuchObject("TopOpeBRepDS_DataStructure::ChangeShapeSameDomain"))?;
        let r = f(&mut l);
        self.set_data_of(s, |d| d.same_domain = l);
        Ok(r)
    }

    pub fn add_shape_same_domain(&self, s: &Shape, ssd: &Shape) -> Result<()> {
        if self.shape_same_domain_of(s).iter().any(|x| x.is_same(ssd)) {
            return Ok(());
        }
        self.change_shape_same_domain_of(s, |l| l.push(ssd.clone()))
    }

    pub fn remove_shape_same_domain(&self, s: &Shape, ssd: &Shape) -> Result<()> {
        self.change_shape_same_domain_of(s, |l| l.retain(|x| !x.is_same(ssd)))
    }

    pub fn same_domain_ref(&self, i: i32) -> i32 {
        self.data(i, |d| d.same_domain_ref).unwrap_or(0)
    }

    pub fn same_domain_ref_of(&self, s: &Shape) -> i32 {
        self.data_of(s, |d| d.same_domain_ref).unwrap_or(0)
    }

    pub fn set_same_domain_ref(&self, i: i32, r: i32) {
        self.set_data(i, |d| d.same_domain_ref = r);
    }

    pub fn set_same_domain_ref_of(&self, s: &Shape, r: i32) {
        self.set_data_of(s, |d| d.same_domain_ref = r);
    }

    pub fn same_domain_ori(&self, i: i32) -> Config {
        self.data(i, |d| d.same_domain_ori).unwrap_or(Config::UnshGeometry)
    }

    pub fn same_domain_ori_of(&self, s: &Shape) -> Config {
        self.data_of(s, |d| d.same_domain_ori).unwrap_or(Config::UnshGeometry)
    }

    pub fn set_same_domain_ori(&self, i: i32, ori: Config) {
        self.set_data(i, |d| d.same_domain_ori = ori);
    }

    pub fn set_same_domain_ori_of(&self, s: &Shape, ori: Config) {
        self.set_data_of(s, |d| d.same_domain_ori = ori);
    }

    pub fn same_domain_ind(&self, i: i32) -> i32 {
        self.data(i, |d| d.same_domain_ind).unwrap_or(0)
    }

    pub fn same_domain_ind_of(&self, s: &Shape) -> i32 {
        self.data_of(s, |d| d.same_domain_ind).unwrap_or(0)
    }

    pub fn set_same_domain_ind(&self, i: i32, ind: i32) {
        self.set_data(i, |d| d.same_domain_ind = ind);
    }

    pub fn set_same_domain_ind_of(&self, s: &Shape, ind: i32) {
        self.set_data_of(s, |d| d.same_domain_ind = ind);
    }

    pub fn ancestor_rank(&self, i: i32) -> i32 {
        self.data(i, |d| d.ancestor_rank).unwrap_or(0)
    }

    pub fn ancestor_rank_of(&self, s: &Shape) -> i32 {
        self.data_of(s, |d| d.ancestor_rank).unwrap_or(0)
    }

    pub fn set_ancestor_rank(&self, i: i32, ianc: i32) {
        self.set_data(i, |d| d.ancestor_rank = ianc);
    }

    pub fn set_ancestor_rank_of(&self, s: &Shape, ianc: i32) {
        self.set_data_of(s, |d| d.ancestor_rank = ianc);
    }

    /// The orientation part of `FillShapesSameDomain`: writes the orientation of a shape when it is not defined yet or
    /// its geometry is not shared, and says whether it did.
    fn define_orientation(&self, i: i32, s: &Shape) -> bool {
        let (is_def, ori) =
            self.data(i, |d| (d.orientation_def, d.same_domain_ori)).unwrap_or((false, Config::UnshGeometry));
        let to_def = !is_def || ori == Config::UnshGeometry;
        if to_def {
            self.set_data(i, |d| {
                d.orientation = s.orientation();
                d.orientation_def = true;
            });
        }
        to_def
    }

    /// `FillShapesSameDomain(S1, S2, refFirst = true)`.
    pub fn fill_shapes_same_domain(&self, s1: &Shape, s2: &Shape, ref_first: bool) -> Result<()> {
        let is1 = self.add_shape_with_rank(s1, 1);
        let todef1 = self.define_orientation(is1, s1);
        let is2 = self.add_shape_with_rank(s2, 2);
        let todef2 = self.define_orientation(is2, s2);

        let n1 = self.shape_same_domain_of(s1).len();
        let n2 = self.shape_same_domain_of(s2).len();
        self.add_shape_same_domain(s1, s2)?;
        self.add_shape_same_domain(s2, s1)?;
        let n11 = self.shape_same_domain_of(s1).len();
        let n22 = self.shape_same_domain_of(s2).len();
        if n11 == n1 && n22 == n2 && !todef1 && !todef2 {
            // Nothing has changed.
            return Ok(());
        }

        // A shape that is its own reference takes the one of the other. If both are, or both have another one,
        // `refFirst` decides.
        let r1 = self.same_domain_ref_of(s1);
        let r2 = self.same_domain_ref_of(s2);
        let r = match (r1 == is1, r2 == is2) {
            (true, true) => {
                if ref_first {
                    is1
                } else {
                    is2
                }
            }
            (true, false) => r2,
            (false, true) => r1,
            (false, false) => {
                if ref_first {
                    r1
                } else {
                    r2
                }
            }
        };
        if r == 0 {
            return Err(Error::Program("FacesFiller::Insert SD 2"));
        }

        let mut sr = self.shape(r, true);
        let osr = self
            .data_of(&sr, |d| d.orientation)
            .ok_or(Error::NoSuchObject("TopOpeBRepDS_DataStructure::FillShapesSameDomain"))?;
        sr.set_orientation(osr);

        if r != r1 || todef1 {
            let mut o = Config::SameOriented;
            if (r != is1 || todef1) && !shape_tool::shapes_same_oriented(s1, &sr)? {
                o = Config::DiffOriented;
            }
            self.set_same_domain_ref(is1, r);
            self.set_same_domain_ori(is1, o);
        }

        if r != r2 || todef2 {
            let mut o = Config::SameOriented;
            if (r != is2 || todef2) && !shape_tool::shapes_same_oriented(s2, &sr)? {
                o = Config::DiffOriented;
            }
            self.set_same_domain_ref(is2, r);
            self.set_same_domain_ori(is2, o);
        }

        self.set_same_domain_ind_of(s1, 1);
        self.set_same_domain_ind_of(s2, 2);
        Ok(())
    }

    /// `FillShapesSameDomain(S1, S2, c1, c2, refFirst = true)`.
    pub fn fill_shapes_same_domain_config(
        &self,
        s1: &Shape,
        s2: &Shape,
        c1: Config,
        c2: Config,
        ref_first: bool,
    ) -> Result<()> {
        let is1 = self.add_shape_with_rank(s1, 1);
        let isdef1 = self.data(is1, |d| d.orientation_def).unwrap_or(false);
        let todef1 = !(c1 == Config::UnshGeometry && isdef1);

        let is2 = self.add_shape_with_rank(s2, 2);
        let isdef2 = self.data(is2, |d| d.orientation_def).unwrap_or(false);
        let todef2 = !(c2 == Config::UnshGeometry && isdef2);

        if todef1 || todef2 {
            self.fill_shapes_same_domain(s1, s2, ref_first)?;
        }
        if todef1 && c1 == Config::UnshGeometry {
            self.set_same_domain_ori_of(s1, Config::UnshGeometry);
        }
        if todef2 && c2 == Config::UnshGeometry {
            self.set_same_domain_ori_of(s2, Config::UnshGeometry);
        }
        Ok(())
    }

    pub fn unfill_shapes_same_domain(&self, s1: &Shape, s2: &Shape) -> Result<()> {
        self.remove_shape_same_domain(s1, s2)?;
        self.remove_shape_same_domain(s2, s1)
    }

    // New surfaces of faces

    /// `SetNewSurface(F, S)`.
    pub fn set_new_surface(&self, f: &Shape, s: HSurface) {
        let mut m = self.new_surface.borrow_mut();
        match m.change_seek(f) {
            Some(v) => *v = s,
            None => {
                m.add(f, s);
            }
        }
    }

    pub fn has_new_surface(&self, f: &Shape) -> bool {
        self.new_surface.borrow().contains(f)
    }

    pub fn new_surface(&self, f: &Shape) -> Option<HSurface> {
        self.new_surface.borrow().seek(f).cloned()
    }

    /// `Isfafa(isfafa)`.
    pub fn set_isfafa(&self, b: bool) {
        self.isfafa.set(b);
    }

    pub fn isfafa(&self) -> bool {
        self.isfafa.get()
    }

    // Shapes with a state

    pub fn change_map_of_shape_with_state_obj<R>(&self, f: impl FnOnce(&mut IndexedDataMapOfShapeWithState) -> R) -> R {
        change_in(&self.map_of_shape_with_state_obj, f)
    }

    pub fn change_map_of_shape_with_state_tool<R>(
        &self,
        f: impl FnOnce(&mut IndexedDataMapOfShapeWithState) -> R,
    ) -> R {
        change_in(&self.map_of_shape_with_state_tool, f)
    }

    /// `ChangeMapOfShapeWithState(aShape, aFlag)`: the map that holds the shape; `None` where the C++ sets the flag to
    /// `false`.
    pub fn change_map_of_shape_with_state<R>(
        &self,
        shape: &Shape,
        f: impl FnOnce(&mut IndexedDataMapOfShapeWithState) -> R,
    ) -> Option<R> {
        if self.map_of_shape_with_state_obj.borrow().contains(shape) {
            Some(self.change_map_of_shape_with_state_obj(f))
        } else if self.map_of_shape_with_state_tool.borrow().contains(shape) {
            Some(self.change_map_of_shape_with_state_tool(f))
        } else {
            None
        }
    }

    pub fn get_shape_with_state(&self, shape: &Shape) -> ShapeWithState {
        if let Some(s) = self.map_of_shape_with_state_obj.borrow().seek(shape) {
            return s.clone();
        }
        self.map_of_shape_with_state_tool.borrow().seek(shape).cloned().unwrap_or_default()
    }

    pub fn change_map_of_rejected_shapes_obj<R>(&self, f: impl FnOnce(&mut IndexedMapOfShape) -> R) -> R {
        change_in(&self.map_of_rejected_shapes_obj, f)
    }

    pub fn change_map_of_rejected_shapes_tool<R>(&self, f: impl FnOnce(&mut IndexedMapOfShape) -> R) -> R {
        change_in(&self.map_of_rejected_shapes_tool, f)
    }
}
