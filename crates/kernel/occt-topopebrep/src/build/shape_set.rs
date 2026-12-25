// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_ShapeSet.{hxx,cxx}`. The functions that dump, and the names for them, are left out.

use occt_check::Analyzer;
use occt_topo::{IndexedDataMapOfShapeListOfShape, Shape, ShapeEnum};

use crate::error::{Error, Result};
use crate::maps::IndexedMapOfOrientedShape;
use crate::tool::ShapeExplorer;

/// The virtual functions of `TopOpeBRepBuild_ShapeSet`, which `WireEdgeSet` and `ShellFaceSet` override, and the
/// functions of the base class that call them. The bodies here are those of the base class.
pub trait ShapeSetClass {
    /// The base class part of the object.
    fn base(&self) -> &ShapeSet;
    fn base_mut(&mut self) -> &mut ShapeSet;

    /// `AddShape(S)`: adds a whole shape (a wire, a shell), which is an element of the result by itself.
    fn add_shape(&mut self, s: &Shape) -> Result<()> {
        if self.base().check_shape_of(s, false)? {
            self.base_mut().process_add_shape(s);
        }
        Ok(())
    }

    /// `AddStartElement(S)`: adds an element from which blocks are started.
    fn add_start_element(&mut self, s: &Shape) -> Result<()> {
        if self.base().check_shape_of(s, false)? {
            self.base_mut().process_add_start_element(s);
        }
        Ok(())
    }

    /// `AddElement(S)`: adds an element that is only reached through its neighbours.
    fn add_element(&mut self, s: &Shape) -> Result<()> {
        if self.base().check_shape_of(s, false)? {
            self.base_mut().process_add_element(s);
        }
        Ok(())
    }

    /// `InitNeighbours(S)`: starts to go through the elements that share a subshape with `S`.
    fn init_neighbours(&mut self, s: &Shape) -> Result<()> {
        self.base_mut().start_neighbours(s);
        self.find_neighbours()
    }

    /// `FindNeighbours()`: goes on to the next subshape of the current element that has neighbours.
    fn find_neighbours(&mut self) -> Result<()> {
        while self.base().sub_shape_explorer.more() {
            let v = self.base().sub_shape_explorer.current().clone();
            let e = self.base().current_shape.clone();
            let l = self.make_neighbours_list(&e, &v)?;
            let b = self.base_mut();
            b.incident_shapes = l;
            b.incident_shapes_index = 0;
            if b.more_neighbours() {
                break;
            }
            b.sub_shape_explorer.next();
        }
        Ok(())
    }

    /// `MakeNeighboursList(E, V)`: the elements that share the subshape `V` with `E`.
    fn make_neighbours_list(&mut self, _e: &Shape, v: &Shape) -> Result<Vec<Shape>> {
        let l = self.base().sub_shape_map.seek(v).cloned();
        l.ok_or(Error::NoSuchObject("TopOpeBRepBuild_ShapeSet::MakeNeighboursList"))
    }

    /// `NextNeighbour()`.
    fn next_neighbour(&mut self) -> Result<()> {
        let b = self.base_mut();
        b.incident_shapes_index += 1;
        if !b.more_neighbours() && b.sub_shape_explorer.more() {
            b.sub_shape_explorer.next();
            self.find_neighbours()?;
        }
        Ok(())
    }
}

/// A set of elements (edges, faces) that are put together to wires or shells by their common subshapes.
pub struct ShapeSet {
    pub(crate) shape_type: ShapeEnum,
    pub(crate) sub_shape_type: ShapeEnum,
    pub(crate) sub_shape_explorer: ShapeExplorer,
    pub(crate) start_shapes: Vec<Shape>,
    start_shapes_index: usize,
    pub(crate) sub_shape_map: IndexedDataMapOfShapeListOfShape,
    /// The list that `myIncidentShapesIter` of the C++ goes through.
    pub(crate) incident_shapes: Vec<Shape>,
    pub(crate) incident_shapes_index: usize,
    shapes: Vec<Shape>,
    shapes_index: usize,
    pub(crate) current_shape: Shape,
    pub(crate) current_shape_neighbours: Vec<Shape>,
    omss: IndexedMapOfOrientedShape,
    omes: IndexedMapOfOrientedShape,
    omsh: IndexedMapOfOrientedShape,
    check_shape: bool,
}

impl ShapeSetClass for ShapeSet {
    fn base(&self) -> &ShapeSet {
        self
    }

    fn base_mut(&mut self) -> &mut ShapeSet {
        self
    }
}

impl ShapeSet {
    /// `TopOpeBRepBuild_ShapeSet(SubShapeType, checkshape = true)`: the C++ sets the check to `false` whatever is asked.
    pub fn new(sub_shape_type: ShapeEnum, _check_shape: bool) -> Result<Self> {
        let shape_type = match sub_shape_type {
            ShapeEnum::Edge => ShapeEnum::Face,
            ShapeEnum::Vertex => ShapeEnum::Edge,
            _ => return Err(Error::Program("TopOpeBRepBuild_ShapeSet : bad ShapeType")),
        };
        Ok(Self {
            shape_type,
            sub_shape_type,
            sub_shape_explorer: ShapeExplorer::default(),
            start_shapes: Vec::new(),
            start_shapes_index: 0,
            sub_shape_map: IndexedDataMapOfShapeListOfShape::new(),
            incident_shapes: Vec::new(),
            incident_shapes_index: 0,
            shapes: Vec::new(),
            shapes_index: 0,
            current_shape: Shape::default(),
            current_shape_neighbours: Vec::new(),
            omss: IndexedMapOfOrientedShape::new(),
            omes: IndexedMapOfOrientedShape::new(),
            omsh: IndexedMapOfOrientedShape::new(),
            check_shape: false,
        })
    }

    pub(crate) fn process_add_shape(&mut self, s: &Shape) {
        if !self.omsh.contains(s) {
            self.omsh.add(s);
            self.shapes.push(s.clone());
        }
    }

    pub(crate) fn process_add_start_element(&mut self, s: &Shape) {
        if !self.omss.contains(s) {
            self.omss.add(s);
            self.start_shapes.push(s.clone());
            self.process_add_element(s);
        }
    }

    pub(crate) fn process_add_element(&mut self, s: &Shape) {
        if self.omes.contains(s) {
            return;
        }
        self.omes.add(s);
        let mut ex = ShapeExplorer::new(s, self.sub_shape_type, ShapeEnum::Shape);
        while ex.more() {
            let i = self.sub_shape_map.add(ex.current(), Vec::new());
            self.sub_shape_map.change_from_index(i).push(s.clone());
            ex.next();
        }
    }

    pub fn start_elements(&self) -> &Vec<Shape> {
        &self.start_shapes
    }

    pub fn init_shapes(&mut self) {
        self.shapes_index = 0;
    }

    pub fn more_shapes(&self) -> bool {
        self.shapes_index < self.shapes.len()
    }

    pub fn next_shape(&mut self) {
        self.shapes_index += 1;
    }

    /// `Shape()`.
    pub fn shape(&self) -> Result<&Shape> {
        self.shapes.get(self.shapes_index).ok_or(Error::NoSuchObject("TopOpeBRepBuild_ShapeSet::Shape"))
    }

    pub fn init_start_elements(&mut self) {
        self.start_shapes_index = 0;
    }

    pub fn more_start_elements(&self) -> bool {
        self.start_shapes_index < self.start_shapes.len()
    }

    pub fn next_start_element(&mut self) {
        self.start_shapes_index += 1;
    }

    pub fn start_element(&self) -> Result<&Shape> {
        self.start_shapes
            .get(self.start_shapes_index)
            .ok_or(Error::NoSuchObject("TopOpeBRepBuild_ShapeSet::StartElement"))
    }

    /// The part of `InitNeighbours` before `FindNeighbours`.
    pub(crate) fn start_neighbours(&mut self, s: &Shape) {
        self.sub_shape_explorer.init(s, self.sub_shape_type, ShapeEnum::Shape);
        self.current_shape = s.clone();
    }

    pub fn more_neighbours(&self) -> bool {
        self.incident_shapes_index < self.incident_shapes.len()
    }

    pub fn neighbour(&self) -> Result<&Shape> {
        self.incident_shapes
            .get(self.incident_shapes_index)
            .ok_or(Error::NoSuchObject("TopOpeBRepBuild_ShapeSet::Neighbour"))
    }

    pub fn change_start_shapes(&mut self) -> &mut Vec<Shape> {
        &mut self.start_shapes
    }

    /// `MaxNumberSubShape(Shape)`: the largest number of elements that meet at a subshape of the shape.
    pub fn max_number_sub_shape(&self, shape: &Shape) -> i32 {
        let mut m = 0;
        let mut se = ShapeExplorer::new(shape, self.sub_shape_type, ShapeEnum::Shape);
        while se.more() {
            if let Some(l) = self.sub_shape_map.seek(se.current()) {
                m = m.max(l.len() as i32);
            }
            se.next();
        }
        m
    }

    /// `CheckShape(checkshape)`.
    pub fn set_check_shape(&mut self, b: bool) {
        self.check_shape = b;
    }

    /// `CheckShape()`.
    pub fn check_shape(&self) -> bool {
        self.check_shape
    }

    /// `CheckShape(S, checkgeom = false)`.
    pub fn check_shape_of(&self, s: &Shape, check_geom: bool) -> Result<bool> {
        if !self.check_shape {
            return Ok(true);
        }
        Ok(Analyzer::new(s, check_geom)?.is_valid_shape()?)
    }
}
