// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Builder.{hxx,cxx}`.

use std::collections::BTreeMap;
use std::rc::Rc;

use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::GeomCurve;
use occt_gp::precision;
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Solid, State,
};

use crate::build::{
    EdgeBuilder, FaceBuilder, Loops, Pave, PaveClassifier, PaveSet, ShapeSetClass, ShellFaceSet, SolidBuilder,
    WireEdgeSet,
};
use crate::ds::{
    BuildTool, Config, DataMapOfShapeListOfShapeOn1State, DataStructure, Filter, HDataStructure,
    ListOfShapeOn1State, PointIterator, Reducer,
};
use crate::error::{Error, Result};
use crate::tool::{ShapeClassifier, ShapeExplorer};

/// Splits the shapes of a data structure at the new geometry and puts the parts together.
///
/// `STATIC_SOLIDINDEX`, `GLOBAL_issp` and `GLOBAL_faces2d` of the C++ are members. Members that only the parts for two
/// bodies use (`KPart`, the section curves, `FuseFace`) are left out.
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
    pub(crate) process_on: bool,
    /// `STATIC_SOLIDINDEX`.
    pub(crate) solid_index: i32,
    /// The faces against which the edges of a face are classified while it is filled.
    pub(crate) list_of_face: Vec<Shape>,
    /// `GLOBAL_issp`: the state of the parts of a section edge that are made, `Unknown` when it is not one.
    pub(crate) issp: State,
    /// `GLOBAL_faces2d`: are faces split that share their domain? Only `GridFF` does that.
    pub(crate) faces2d: bool,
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
            process_on: false,
            solid_index: 0,
            list_of_face: Vec::new(),
            issp: State::Unknown,
            faces2d: false,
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

/// `FUN_touched`: is a vertex of the edge in the data structure?
fn fun_touched(bds: &DataStructure, eor: &Edge) -> bool {
    let (vf, vl) = top_exp::vertices(eor, false);
    bds.has_shape(&vf, true) || bds.has_shape(&vl, true)
}

impl Builder {
    /// `AddIntersectionEdges(aFace, ToBuild1, RevOri1, WES)`: adds the edges of the new curves on the face.
    pub fn add_intersection_edges(
        &self,
        a_face: &mut Shape,
        to_build1: State,
        rev_ori1: bool,
        wes: &mut dyn ShapeSetClass,
    ) -> Result<()> {
        let mut f_curves = self.hds()?.face_curves_of(a_face);
        while f_curves.more() {
            let newori = orient(f_curves.orientation(to_build1)?, rev_ori1);
            if newori != Orientation::External {
                let pc = f_curves.pcurve()?;
                for new_edge in self.new_edges(f_curves.current()?) {
                    let mut an_edge = new_edge.oriented(newori);
                    if let Some(pc) = &pc {
                        self.build_tool.pcurve(a_face, &mut an_edge, pc)?;
                    }
                    wes.add_start_element(&an_edge)?;
                }
            }
            f_curves.next();
        }
        Ok(())
    }

    /// The end of `SplitEdge1`, `SplitFace1` and `SplitSolid`: the shapes `l1` were split for `to_build1` into
    /// `parts`, and the shapes `l2` that share their domain for `to_build2`.
    fn connect(&mut self, l1: &[Shape], to_build1: State, parts: &[Shape], l2: &[Shape], to_build2: State) {
        for s in l1 {
            self.mark_split(s, to_build1, true);
            *self.change_split(s, to_build1) = parts.to_vec();
        }
        for s in l2 {
            self.mark_split(s, to_build2, true);
            self.change_split(s, to_build2);
        }
    }

    /// `SplitEdge1(Eoriented, ToBuild1, ToBuild2)`: splits the edge at the points of the data structure.
    pub fn split_edge1(&mut self, eoriented: &Shape, to_build1: State, to_build2: State) -> Result<()> {
        let eforward = eoriented.oriented(Orientation::Forward);
        if !self.to_split(eoriented, to_build1)? {
            return Ok(());
        }
        let (mut le1, mut le2) = (vec![eforward.clone()], Vec::new());
        self.find_same_domain(&mut le1, &mut le2)?;

        let mut pvs = PaveSet::new(&eforward)?;
        self.fill_vertex_set(&mut self.hds()?.edge_points(&eforward), to_build1, &mut pvs)?;
        let mut vcl = PaveClassifier::new(&eforward)?;
        if pvs.has_equal_parameters()? {
            vcl.set_first_parameter(pvs.equal_parameters());
        }
        // Also an edge without vertices counts as split.
        self.mark_split(&eforward, to_build1, true);
        pvs.init_loop()?;
        if !pvs.more_loop() {
            return Ok(());
        }

        let mut ebu = EdgeBuilder::from_pave_set(&mut pvs, &mut vcl, false)?;
        let mut edge_list = std::mem::take(self.change_merged(&eforward, to_build1));
        self.make_edges(&eforward, &mut ebu, &mut edge_list)?;
        self.connect(&le1, to_build1, &edge_list, &le2, to_build2);
        *self.change_merged(&eforward, to_build1) = edge_list;
        Ok(())
    }

    /// `SplitFace1(Foriented, ToBuild1, ToBuild2)`: builds the faces that the parts of its edges and the edges of the
    /// new curves bound on the face.
    pub fn split_face1(&mut self, foriented: &Shape, to_build1: State, to_build2: State) -> Result<()> {
        if !self.to_split(foriented, to_build1)? {
            return Ok(());
        }
        let mut fforward = foriented.oriented(Orientation::Forward);
        let (mut lf1, mut lf2) = (vec![fforward.clone()], Vec::new());
        self.find_same_domain(&mut lf1, &mut lf2)?;
        // A face without another in its domain keeps its orientation.
        let rev_ori1 = reverse(to_build1, to_build2) && !lf2.is_empty();
        let rev_ori2 = reverse(to_build2, to_build1) && !lf1.is_empty();

        let mut wes = WireEdgeSet::new(&fforward)?;
        for fcur in &lf1 {
            self.fill_face(fcur, to_build1, &lf2, to_build2, &mut wes, rev_ori1)?;
        }
        for fcur in &lf2 {
            self.fill_face(fcur, to_build2, &lf1, to_build1, &mut wes, rev_ori2)?;
        }
        self.add_intersection_edges(&mut fforward, to_build1, rev_ori1, &mut wes)?;

        let mut fbu = FaceBuilder::new();
        fbu.init_face_builder(&mut wes, &fforward, false)?;
        let mut face_list = std::mem::take(self.change_merged(&fforward, to_build1));
        self.make_faces(&fforward, &mut fbu, &mut face_list)?;
        self.connect(&lf1, to_build1, &face_list, &lf2, to_build2);
        *self.change_merged(&fforward, to_build1) = face_list;
        Ok(())
    }

    /// `SplitSolid(S1oriented, ToBuild1, ToBuild2)`: builds the solids, or the shells for a shell, that the parts of
    /// its faces and the new faces bound.
    pub fn split_solid(&mut self, s1oriented: &Shape, to_build1: State, to_build2: State) -> Result<()> {
        let is_shell = s1oriented.shape_type() == ShapeEnum::Shell;
        let mut tosplit = false;
        if is_shell {
            for f in Explorer::find(s1oriented, ShapeEnum::Face) {
                tosplit = self.to_split(&f, to_build1)?;
                if tosplit {
                    break;
                }
            }
        } else {
            tosplit = self.to_split(s1oriented, to_build1)?;
        }
        if !tosplit {
            return Ok(());
        }

        let s1forward = s1oriented.oriented(Orientation::Forward);
        let (mut ls1, mut ls2) = (vec![s1forward.clone()], Vec::new());
        self.find_same_domain(&mut ls1, &mut ls2)?;
        let rev_ori1 = reverse(to_build1, to_build2) && !ls2.is_empty();
        let rev_ori2 = reverse(to_build2, to_build1) && !ls1.is_empty();

        let mut sfs = ShellFaceSet::new()?;
        self.solid_index = 1;
        for scur in &ls1 {
            self.fill_solid(scur, to_build1, &ls2, to_build2, &mut sfs, rev_ori1)?;
        }
        self.solid_index = 2;
        for scur in &ls2 {
            self.fill_solid(scur, to_build2, &ls1, to_build1, &mut sfs, rev_ori2)?;
        }

        let hds = self.hds()?;
        if hds.nb_surfaces() > 0 {
            let mut s_surfaces = hds.solid_surfaces_of(&s1forward);
            while s_surfaces.more() {
                let ori = s_surfaces.orientation(to_build1)?;
                for a_face in self.new_faces(s_surfaces.current()?)? {
                    sfs.add_element(&a_face.oriented(ori))?;
                }
                s_surfaces.next();
            }
        }

        let mut sobu = SolidBuilder::from_shell_face_set(&mut sfs, false)?;
        let mut solid_list = std::mem::take(self.change_merged(s1oriented, to_build1));
        if is_shell {
            self.make_shells(&mut sobu, &mut solid_list)?;
        } else {
            self.make_solids(&mut sobu, &mut solid_list)?;
        }
        self.connect(&ls1, to_build1, &solid_list, &ls2, to_build2);
        *self.change_merged(s1oriented, to_build1) = solid_list;
        Ok(())
    }

    /// Is an edge that was not split a part with the state `to_build1`? Asked for an edge of the data structure without
    /// points and for one that only touches it: it is classified in the faces of the other shape that share the domain
    /// of the face that is filled, or in the other shape.
    fn keep_whole_edge(&mut self, e: &Shape, to_build1: State) -> Result<bool> {
        let hds = self.hds()?;
        let hs = hds.has_shape(e, true);
        let hg = hds.has_geometry(e);
        let e = topods::edge(e)?;
        if hg || !(hs || fun_touched(hds.ds(), &e)) {
            return Ok(true);
        }
        if !self.list_of_face.is_empty() {
            let list_of_face = std::mem::take(&mut self.list_of_face);
            let keep = self.keep_shape(&e, &list_of_face, to_build1);
            self.list_of_face = list_of_face;
            return keep;
        }
        let sol = if self.solid_index == 1 { &self.shape2 } else { &self.shape1 };
        if sol.is_null() {
            return Ok(true);
        }
        let (Some(c3d), first, last) = bt::curve_transformed(&e)? else {
            return Err(Error::Program("SplitShapes no 3D curve on edge"));
        };
        let tt = 0.127956477;
        let p3d = c3d.d0((1.0 - tt) * first + tt * last)?;
        let mut scl = SolidClassifier::new(sol)?;
        scl.perform(&p3d, precision::confusion())?;
        Ok(scl.state() == to_build1)
    }

    /// `SplitShapes(Ex, ToBuild1, ToBuild2, aSet, RevOri)`: splits the shapes of the explorer and adds the parts, or
    /// the shape itself when it has none, to the set.
    pub fn split_shapes(
        &mut self,
        ex: &mut ShapeExplorer,
        to_build1: State,
        to_build2: State,
        a_set: &mut dyn ShapeSetClass,
        rev_ori: bool,
    ) -> Result<()> {
        while ex.more() {
            let a_shape = ex.current().clone();
            ex.next();
            let newori = orient(a_shape.orientation(), rev_ori);
            let t = a_shape.shape_type();
            match t {
                ShapeEnum::Solid | ShapeEnum::Shell => self.split_solid(&a_shape, to_build1, to_build2)?,
                ShapeEnum::Face => self.split_face(&a_shape, to_build1, to_build2)?,
                ShapeEnum::Edge => self.split_edge(&a_shape, to_build1, to_build2)?,
                _ => continue,
            }

            if self.is_split(&a_shape, to_build1) {
                let mut ls = self.splits(&a_shape, to_build1).to_vec();
                // Without parts IN, those that are ON something.
                let is_ls_on = t == ShapeEnum::Edge && to_build1 == State::In && ls.is_empty();
                if is_ls_on {
                    ls = self.splits(&a_shape, State::On).to_vec();
                }
                for s in &ls {
                    let new_shape = s.oriented(newori);
                    if is_ls_on && !self.list_of_face.is_empty() {
                        let list_of_face = std::mem::take(&mut self.list_of_face);
                        let keep = self.keep_shape(&new_shape, &list_of_face, to_build1);
                        self.list_of_face = list_of_face;
                        if !keep? {
                            continue;
                        }
                    }
                    a_set.add_start_element(&new_shape)?;
                }
            } else if t != ShapeEnum::Edge || self.keep_whole_edge(&a_shape, to_build1)? {
                a_set.add_element(&a_shape.oriented(newori))?;
            }
        }
        Ok(())
    }

    /// `FillShape(S1, ToBuild1, LS2, ToBuild2, aSet, RevOri)`: adds the wires of a face, or the shells of a solid, that
    /// are in the state `to_build1` in the shapes `ls2`, and the parts of those that are in the data structure.
    pub fn fill_shape(
        &mut self,
        s1: &Shape,
        to_build1: State,
        ls2: &[Shape],
        to_build2: State,
        a_set: &mut dyn ShapeSetClass,
        in_rev_ori: bool,
    ) -> Result<()> {
        let (t1, t11) = match s1.shape_type() {
            ShapeEnum::Face => (ShapeEnum::Wire, ShapeEnum::Edge),
            ShapeEnum::Solid | ShapeEnum::Shell => (ShapeEnum::Shell, ShapeEnum::Face),
            _ => (ShapeEnum::Compound, ShapeEnum::Compound),
        };
        let hds = self.hds()?;
        // The orientation is that of the reference of the shapes with the same domain.
        let turned = hds.has_same_domain(s1, true) && hds.same_domain_orientation(s1) == Config::DiffOriented;
        let rev_ori = in_rev_ori != turned;

        let mut ex1 = ShapeExplorer::new(&s1.oriented(Orientation::Forward), t1, ShapeEnum::Shape);
        while ex1.more() {
            let a_sub_shape = ex1.current().clone();
            ex1.next();
            if hds.has_shape(&a_sub_shape, true) {
                let mut ex11 = ShapeExplorer::new(&a_sub_shape, t11, ShapeEnum::Shape);
                self.split_shapes(&mut ex11, to_build1, to_build2, a_set, rev_ori)?;
            } else if self.keep_shape(&a_sub_shape, ls2, to_build1)? {
                a_set.add_shape(&a_sub_shape.oriented(orient(a_sub_shape.orientation(), rev_ori)))?;
            }
        }
        Ok(())
    }

    /// `FillFace(F1, ToBuild1, LF2, ToBuild2, WES, RevOri)`: `fill_shape` for a face.
    pub fn fill_face(
        &mut self,
        f1: &Shape,
        to_build1: State,
        lf2: &[Shape],
        to_build2: State,
        wes: &mut WireEdgeSet,
        rev_ori: bool,
    ) -> Result<()> {
        self.list_of_face = lf2.to_vec();
        self.fill_shape(f1, to_build1, lf2, to_build2, wes, rev_ori)?;
        self.list_of_face.clear();
        Ok(())
    }

    /// `FillSolid(S1, ToBuild1, LS2, ToBuild2, aSet, RevOri)`: `fill_shape` for a solid.
    pub fn fill_solid(
        &mut self,
        s1: &Shape,
        to_build1: State,
        ls2: &[Shape],
        to_build2: State,
        a_set: &mut dyn ShapeSetClass,
        rev_ori: bool,
    ) -> Result<()> {
        self.fill_shape(s1, to_build1, ls2, to_build2, a_set, rev_ori)
    }

    /// `FillVertexSet(IT, ToBuild, PVS)`: appends the points and vertices of the iterator.
    pub fn fill_vertex_set(&self, it: &mut PointIterator, to_build: State, pvs: &mut PaveSet) -> Result<()> {
        while it.more() {
            self.fill_vertex_set_on_value(it, to_build, pvs)?;
            it.next();
        }
        Ok(())
    }

    /// `FillVertexSetOnValue(IT, ToBuild, PVS)`: appends the current point or vertex.
    pub fn fill_vertex_set_on_value(&self, it: &PointIterator, to_build: State, pvs: &mut PaveSet) -> Result<()> {
        let hds = self.hds()?;
        let ind = it.current()?;
        let v = if it.is_point()? && ind <= hds.nb_points() {
            self.new_vertex(ind)?.clone()
        } else {
            hds.shape(ind, true)
        };
        pvs.append(Pave::new(&v.oriented(it.orientation(to_build)?), it.parameter()?, false));
        Ok(())
    }
}
