// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Builder.{hxx,cxx}`.

use std::rc::Rc;

use occt_topo::{Edge, Face, IndexedMapOfShape, MapOfShape, Orientation, Shape, ShapeEnum, Solid, State};

use crate::build::{PaveSet, ShapeSetClass, WireEdgeSet};
use crate::ds::{
    BuildTool, DataMapOfShapeListOfShapeOn1State, DataStructure, Filter, HDataStructure, ListOfShapeOn1State,
    PointIterator, Reducer,
};
use crate::error::{Error, Result};
use crate::tool::{ShapeClassifier, ShapeExplorer};
use std::collections::BTreeMap;

use occt_topo::{top_exp, topods};

/// Splits the shapes of a data structure at the new geometry and puts the parts together.
///
/// `STATIC_SOLIDINDEX` of the C++, a global, is a member. Members that only the parts for two bodies use (`KPart`, the
/// section curves, `FuseFace`) are left out.
pub struct Builder {
    pub(crate) state1: State,
    pub(crate) state2: State,
    pub(crate) shape1: Shape,
    pub(crate) shape2: Shape,
    pub(crate) data_structure: Option<Rc<HDataStructure>>,
    pub(crate) build_tool: BuildTool,
    /// The vertex of the point with index `i` is at `i - 1`.
    pub(crate) new_vertices: Vec<Shape>,
    /// By the index of the curve.
    pub(crate) new_edges: BTreeMap<i32, Vec<Shape>>,
    /// The faces of the surface with index `i` are at `i - 1`.
    pub(crate) new_faces: Vec<Vec<Shape>>,
    pub(crate) split_in: DataMapOfShapeListOfShapeOn1State,
    pub(crate) split_on: DataMapOfShapeListOfShapeOn1State,
    pub(crate) split_out: DataMapOfShapeListOfShapeOn1State,
    pub(crate) merged_in: DataMapOfShapeListOfShapeOn1State,
    pub(crate) merged_on: DataMapOfShapeListOfShapeOn1State,
    pub(crate) merged_out: DataMapOfShapeListOfShapeOn1State,
    /// What the C++ hands out for a list that is not there. A caller may change it, and the next one sees that.
    pub(crate) empty_shape_list: Vec<Shape>,
    pub(crate) section_done: bool,
    pub(crate) split_section_edges_done: bool,
    pub(crate) section: Vec<Shape>,
    pub(crate) solid_reference: Solid,
    pub(crate) solid_to_fill: Solid,
    pub(crate) face_avoid: Vec<Shape>,
    pub(crate) face_reference: Face,
    pub(crate) face_to_fill: Face,
    pub(crate) edge_avoid: Vec<Shape>,
    pub(crate) edge_reference: Edge,
    pub(crate) edge_to_fill: Edge,
    pub(crate) vertex_avoid: Vec<Shape>,
    pub(crate) map1: IndexedMapOfShape,
    pub(crate) map2: IndexedMapOfShape,
    pub(crate) is_k_part: i32,
    pub(crate) classify_def: bool,
    pub(crate) classify_val: bool,
    pub(crate) shape_classifier: ShapeClassifier,
    pub(crate) memo_split: MapOfShape,
    pub(crate) process_on: bool,
    /// `STATIC_SOLIDINDEX`.
    pub(crate) solid_index: i32,
}

/// `TopType(S)`: the type of the uppermost shape found in `S`.
pub fn top_type(s: &Shape) -> ShapeEnum {
    let types = ShapeEnum::ALL.into_iter().filter(|&t| t != ShapeEnum::Shape);
    types.into_iter().find(|&t| ShapeExplorer::new(s, t, ShapeEnum::Shape).more()).unwrap_or(ShapeEnum::Shape)
}

/// `Reverse(ToBuild1, ToBuild2)`: must the orientation be turned for these states?
pub fn reverse(to_build1: State, to_build2: State) -> bool {
    to_build1 == State::In && to_build2 != State::In
}

/// `Orient(Ori, Reverse)`.
pub fn orient(ori: Orientation, reverse: bool) -> Orientation {
    if reverse {
        ori.complement()
    } else {
        ori
    }
}

/// `Contains(S, L)`: by `IsSame`.
pub fn contains(s: &Shape, l: &[Shape]) -> bool {
    l.iter().any(|x| x.is_same(s))
}

impl Builder {
    /// `TopOpeBRepBuild_Builder(BT)`.
    pub fn new(bt: &BuildTool) -> Self {
        Self {
            state1: State::Unknown,
            state2: State::Unknown,
            shape1: Shape::default(),
            shape2: Shape::default(),
            data_structure: None,
            build_tool: bt.clone(),
            new_vertices: Vec::new(),
            new_edges: BTreeMap::new(),
            new_faces: Vec::new(),
            split_in: DataMapOfShapeListOfShapeOn1State::new(),
            split_on: DataMapOfShapeListOfShapeOn1State::new(),
            split_out: DataMapOfShapeListOfShapeOn1State::new(),
            merged_in: DataMapOfShapeListOfShapeOn1State::new(),
            merged_on: DataMapOfShapeListOfShapeOn1State::new(),
            merged_out: DataMapOfShapeListOfShapeOn1State::new(),
            empty_shape_list: Vec::new(),
            section_done: false,
            split_section_edges_done: false,
            section: Vec::new(),
            solid_reference: Solid::default(),
            solid_to_fill: Solid::default(),
            face_avoid: Vec::new(),
            face_reference: Face::default(),
            face_to_fill: Face::default(),
            edge_avoid: Vec::new(),
            edge_reference: Edge::default(),
            edge_to_fill: Edge::default(),
            vertex_avoid: Vec::new(),
            map1: IndexedMapOfShape::new(),
            map2: IndexedMapOfShape::new(),
            is_k_part: 0,
            classify_def: false,
            classify_val: true,
            shape_classifier: ShapeClassifier::new(),
            memo_split: MapOfShape::new(),
            process_on: false,
            solid_index: 0,
        }
    }

    pub fn change_build_tool(&mut self) -> &mut BuildTool {
        &mut self.build_tool
    }

    pub fn build_tool(&self) -> &BuildTool {
        &self.build_tool
    }

    /// `DataStructure()`: `None` before `Perform`.
    pub fn data_structure(&self) -> Option<&Rc<HDataStructure>> {
        self.data_structure.as_ref()
    }

    /// `myDataStructure`, where the C++ takes for granted that it is there.
    pub(crate) fn hds(&self) -> Result<Rc<HDataStructure>> {
        self.data_structure.clone().ok_or(Error::NullObject("TopOpeBRepBuild_Builder::myDataStructure"))
    }

    /// `Perform(HDS)`: makes the vertices, edges and faces of the new geometry and splits the edges of the section.
    pub fn perform(&mut self, hds: &Rc<HDataStructure>) -> Result<()> {
        self.clear()?;
        self.data_structure = Some(Rc::clone(hds));
        self.build_vertices(hds)?;
        self.split_eviso_on_periodic_f()?;
        self.build_edges(hds)?;
        self.build_faces(hds)?;
        self.is_k_part = 0;
        self.init_section();
        self.split_section_edges()?;
        Filter::new(hds, Some(&mut self.shape_classifier)).process_face_interferences(&self.split_on)?;
        Reducer::new(hds).process_face_interferences(&self.split_on)
    }

    /// `Clear()`: forgets what was merged, and the splits of the edges that are not in the section.
    pub fn clear(&mut self) -> Result<()> {
        if let Some(hds) = self.data_structure.clone() {
            for m in [&mut self.split_out, &mut self.split_in, &mut self.split_on] {
                for i in 1..=m.extent() {
                    let e = m.find_key(i).clone();
                    if e.shape_type() == ShapeEnum::Edge && !hds.ds().is_section_edge(&topods::edge(&e)?, true) {
                        m.change_from_index(i).clear();
                    }
                }
            }
        }
        self.merged_out.clear();
        self.merged_in.clear();
        self.merged_on.clear();
        Ok(())
    }

    /// `NewFaces(I)`: the faces made on the surface with this index.
    pub fn new_faces(&self, i: i32) -> Result<&[Shape]> {
        at(&self.new_faces, i).map(Vec::as_slice).ok_or(Error::OutOfRange("TopOpeBRepBuild_Builder::NewFaces"))
    }

    pub fn change_new_faces(&mut self, i: i32) -> Result<&mut Vec<Shape>> {
        at_mut(&mut self.new_faces, i).ok_or(Error::OutOfRange("TopOpeBRepBuild_Builder::ChangeNewFaces"))
    }

    /// `NewEdges(I)`: the edges made on the curve with this index.
    pub fn new_edges(&self, i: i32) -> &[Shape] {
        self.new_edges.get(&i).map_or(&[], Vec::as_slice)
    }

    pub fn change_new_edges(&mut self, i: i32) -> &mut Vec<Shape> {
        self.new_edges.entry(i).or_default()
    }

    /// `NewVertex(I)`: the vertex made at the point with this index.
    pub fn new_vertex(&self, i: i32) -> Result<&Shape> {
        at(&self.new_vertices, i).ok_or(Error::OutOfRange("TopOpeBRepBuild_Builder::NewVertex"))
    }

    pub fn change_new_vertex(&mut self, i: i32) -> Result<&mut Shape> {
        at_mut(&mut self.new_vertices, i).ok_or(Error::OutOfRange("TopOpeBRepBuild_Builder::ChangeNewVertex"))
    }

    pub fn to_split(&self, s: &Shape, to_build: State) -> Result<bool> {
        let hds = self.hds()?;
        Ok(!self.is_split(s, to_build) && (hds.has_geometry(s) || hds.has_same_domain(s, true)))
    }

    /// The map of the splits with one state: `None` for `TopAbs_UNKNOWN`.
    fn split_map(&self, state: State) -> Option<&DataMapOfShapeListOfShapeOn1State> {
        match state {
            State::Out => Some(&self.split_out),
            State::In => Some(&self.split_in),
            State::On => Some(&self.split_on),
            State::Unknown => None,
        }
    }

    fn split_map_mut(&mut self, state: State) -> Option<&mut DataMapOfShapeListOfShapeOn1State> {
        match state {
            State::Out => Some(&mut self.split_out),
            State::In => Some(&mut self.split_in),
            State::On => Some(&mut self.split_on),
            State::Unknown => None,
        }
    }

    /// `MarkSplit(S, ToBuild, B = true)`.
    pub fn mark_split(&mut self, s: &Shape, to_build: State, b: bool) {
        if let Some(m) = self.split_map_mut(to_build) {
            let i = m.add(s, ListOfShapeOn1State::new());
            m.change_from_index(i).split(b);
        }
    }

    pub fn is_split(&self, s: &Shape, to_build: State) -> bool {
        self.split_map(to_build).and_then(|m| m.seek(s)).is_some_and(ListOfShapeOn1State::is_split)
    }

    /// `Splits(S, ToBuild)`: the parts of `S` with this state.
    pub fn splits(&self, s: &Shape, to_build: State) -> &[Shape] {
        self.split_map(to_build).and_then(|m| m.seek(s)).map_or(&[], |l| l.list_on_state())
    }

    pub fn change_split(&mut self, s: &Shape, to_build: State) -> &mut Vec<Shape> {
        let m = match to_build {
            State::Out => &mut self.split_out,
            State::In => &mut self.split_in,
            State::On => &mut self.split_on,
            State::Unknown => return &mut self.empty_shape_list,
        };
        let i = m.add(s, ListOfShapeOn1State::new());
        m.change_from_index(i).change_list_on_state()
    }

    /// `ShapePosition(S, LS)`: the state of `S` in the first shape of the list that does not leave it outside.
    pub fn shape_position(&mut self, s: &Shape, ls: &[Shape]) -> Result<State> {
        let avoid = if s.shape_type() == ShapeEnum::Face { self.edge_avoid.as_slice() } else { &[] };
        let mut state = State::Unknown;
        for sls in ls {
            state = self.shape_classifier.state_shape_shape_avoiding_list(s, avoid, sls)?;
            if state != State::Out && state != State::Unknown {
                return Ok(state);
            }
        }
        Ok(if state == State::Unknown { state } else { State::Out })
    }

    pub fn keep_shape(&mut self, s1: &Shape, ls2: &[Shape], to_build1: State) -> Result<bool> {
        Ok(ls2.is_empty() || self.shape_position(s1, ls2)? == to_build1)
    }

    /// `FindSameDomain(L1, L2)`: completes both lists with the shapes that share the domain of those in the other. New
    /// shapes go to the front of a list.
    pub fn find_same_domain(&self, l1: &mut Vec<Shape>, l2: &mut Vec<Shape>) -> Result<()> {
        let hds = self.hds()?;
        let complete = |from: &[Shape], to: &mut Vec<Shape>| {
            let mut n = 0;
            for s in from {
                for sd in hds.same_domain(s) {
                    if !contains(&sd, to) {
                        to.insert(0, sd);
                        n += 1;
                    }
                }
            }
            n
        };
        let (mut n1, mut n2) = (l1.len(), l2.len());
        while n1 > 0 || n2 > 0 {
            n2 += complete(l1.get(..n1).unwrap_or_default(), l2);
            n1 = complete(l2.get(..n2).unwrap_or_default(), l1);
            n2 = 0;
        }
        Ok(())
    }

    pub fn map_shapes(&mut self, s1: &Shape, s2: &Shape) {
        self.clear_maps();
        if !s1.is_null() {
            top_exp::map_shapes_all(s1, &mut self.map1, true, true);
        }
        if !s2.is_null() {
            top_exp::map_shapes_all(s2, &mut self.map2, true, true);
        }
    }

    pub fn clear_maps(&mut self) {
        self.map1.clear();
        self.map2.clear();
    }

    /// `SplitEdge(E, ToBuild1, ToBuild2)`.
    pub fn split_edge(&mut self, e: &Shape, to_build1: State, to_build2: State) -> Result<()> {
        self.split_edge1(e, to_build1, to_build2)
    }

    /// `SplitFace(F, ToBuild1, ToBuild2)`.
    pub fn split_face(&mut self, f: &Shape, to_build1: State, to_build2: State) -> Result<()> {
        self.split_face1(f, to_build1, to_build2)
    }

    /// `IsKPart()` (`TopOpeBRepBuild_KPart.cxx`): 0 after `Perform(HDS)`. The other values are for two bodies.
    pub fn is_k_part(&self) -> i32 {
        self.is_k_part
    }
}

/// The element with an index from 1.
fn at<T>(l: &[T], i: i32) -> Option<&T> {
    usize::try_from(i).ok().and_then(|i| i.checked_sub(1)).and_then(|i| l.get(i))
}

fn at_mut<T>(l: &mut [T], i: i32) -> Option<&mut T> {
    usize::try_from(i).ok().and_then(|i| i.checked_sub(1)).and_then(|i| l.get_mut(i))
}

/// `FUN_touched`, TopOpeBRepBuild_Builder.cxx line 1703.
pub(crate) fn fun_touched(bds: &DataStructure, eor: &Edge) -> Result<bool> {
    Err(Error::NotImplemented("FUN_touched"))
}

impl Builder {
    /// `TopOpeBRepBuild_Builder::AddIntersectionEdges`, TopOpeBRepBuild_Builder.cxx line 151.
    pub fn add_intersection_edges(
        &self,
        a_face: &mut Shape,
        to_build1: State,
        rev_ori1: bool,
        wes: &mut dyn ShapeSetClass,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::AddIntersectionEdges"))
    }

    /// `TopOpeBRepBuild_Builder::SplitEdge1`, TopOpeBRepBuild_Builder.cxx line 942.
    pub fn split_edge1(&mut self, eoriented: &Shape, to_build1: State, to_build2: State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::SplitEdge1"))
    }

    /// `TopOpeBRepBuild_Builder::SplitFace1`, TopOpeBRepBuild_Builder.cxx line 1172.
    pub fn split_face1(&mut self, foriented: &Shape, to_build1: State, to_build2: State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::SplitFace1"))
    }

    /// `TopOpeBRepBuild_Builder::SplitSolid`, TopOpeBRepBuild_Builder.cxx line 1536.
    pub fn split_solid(&mut self, s1oriented: &Shape, to_build1: State, to_build2: State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::SplitSolid"))
    }

    /// `TopOpeBRepBuild_Builder::SplitShapes`, TopOpeBRepBuild_Builder.cxx line 1714.
    pub fn split_shapes(
        &mut self,
        ex: &mut ShapeExplorer,
        to_build1: State,
        to_build2: State,
        a_set: &mut dyn ShapeSetClass,
        rev_ori: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::SplitShapes"))
    }

    /// `TopOpeBRepBuild_Builder::FillShape`, TopOpeBRepBuild_Builder.cxx line 1877.
    pub fn fill_shape(
        &mut self,
        s1: &Shape,
        to_build1: State,
        ls2: &[Shape],
        to_build2: State,
        a_set: &mut dyn ShapeSetClass,
        in_rev_ori: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::FillShape"))
    }

    /// `TopOpeBRepBuild_Builder::FillFace`, TopOpeBRepBuild_Builder.cxx line 1952.
    pub fn fill_face(
        &mut self,
        f1: &Shape,
        to_build1: State,
        lf2: &[Shape],
        to_build2: State,
        wes: &mut WireEdgeSet,
        rev_ori: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::FillFace"))
    }

    /// `TopOpeBRepBuild_Builder::FillSolid`, TopOpeBRepBuild_Builder.cxx line 1980.
    pub fn fill_solid(
        &mut self,
        s1: &Shape,
        to_build1: State,
        ls2: &[Shape],
        to_build2: State,
        a_set: &mut dyn ShapeSetClass,
        rev_ori: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::FillSolid"))
    }

    /// `TopOpeBRepBuild_Builder::FillVertexSet`, TopOpeBRepBuild_Builder.cxx line 1992.
    pub fn fill_vertex_set(&self, it: &mut PointIterator, to_build: State, pvs: &mut PaveSet) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::FillVertexSet"))
    }

    /// `TopOpeBRepBuild_Builder::FillVertexSetOnValue`, TopOpeBRepBuild_Builder.cxx line 2004.
    pub fn fill_vertex_set_on_value(&self, it: &PointIterator, to_build: State, pvs: &mut PaveSet) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::FillVertexSetOnValue"))
    }
}
