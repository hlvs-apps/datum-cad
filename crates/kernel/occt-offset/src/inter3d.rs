// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Inter3d.{hxx,cxx}`: intersection of offset faces with each other. The new edges go into the AsDes.

use occt_bnd::BndBox;
use occt_bop::tools::make_connexity_blocks_compounds;
use occt_bopds::{AlgoTools, BoxTree};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepalgo::{HAsDes, Image};
use occt_brepbuilder::make_edge::MakeVertex;
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape,
    Orientation, Shape, ShapeEnum, State,
};

use crate::analyse::Analyse;
use crate::enums::TypeOfConcavity;
use crate::error::{Error, Result};
use crate::shape_maps::{
    DataMapOfShapeListOfShape, DataMapOfShapeMapOfShape, DataMapOfShapeOffset, DataMapOfShapeShape,
};
use crate::tool;

/// `BRepOffset_Inter3d`. `touched` and `new_edges` are open because the caller works on both at the same time
/// (`TouchedFaces()`, `NewEdges()`).
pub struct Inter3d {
    as_des: HAsDes,
    /// The faces that have been cut.
    pub touched: IndexedMapOfShape,
    done: DataMapOfShapeListOfShape,
    /// The edges found.
    pub new_edges: IndexedMapOfShape,
    side: State,
    tol: f64,
}

impl Inter3d {
    pub fn new(as_des: &HAsDes, side: State, tol: f64) -> Self {
        Self {
            as_des: as_des.clone(),
            touched: IndexedMapOfShape::new(),
            done: DataMapOfShapeListOfShape::new(),
            new_edges: IndexedMapOfShape::new(),
            side,
            tol,
        }
    }

    pub fn as_des(&self) -> &HAsDes {
        &self.as_des
    }

    /// `BRepOffset_Inter3d::SetDone`: marks the pair of faces as done.
    pub fn set_done(&mut self, f1: &Face, f2: &Face) {
        self.done.bound_or_default(f1).push(f2.as_shape().clone());
        self.done.bound_or_default(f2).push(f1.as_shape().clone());
    }

    /// `BRepOffset_Inter3d::IsDone`: whether the pair of faces is marked as done.
    pub fn is_done(&self, f1: &Face, f2: &Face) -> bool {
        self.done.seek(f1).is_some_and(|l| l.iter().any(|f| f.is_same(f2)))
    }

    /// Intersects every pair of `set_of_faces` whose boxes meet.
    pub fn complet_int(&mut self, set_of_faces: &[Shape], init_offset_face: &Image) -> Result<()> {
        let mut a_bb_tree = BoxTree::with_capacity(set_of_faces.len());
        let mut a_m_faces = IndexedMapOfShape::new();
        for x in set_of_faces {
            let mut a_box_f = BndBox::new();
            occt_bnd::brep_bnd_lib::add(x, &mut a_box_f, true)?;
            let i = a_m_faces.add(x);
            a_bb_tree.add_bnd(i as i32, &a_box_f)?;
        }
        a_bb_tree.build();
        // Each pair comes once, sorted by its first index, which need not be the smaller one.
        let mut a_pairs = Vec::new();
        BoxTree::select_pairs(&a_bb_tree, &a_bb_tree, true, &mut a_pairs);
        a_pairs.sort_unstable();
        for (id1, id2) in a_pairs {
            let a_f1 = topods::face(a_m_faces.find_key(id1.min(id2) as usize))?;
            let a_f2 = topods::face(a_m_faces.find_key(id1.max(id2) as usize))?;
            self.face_inter(&a_f1, &a_f2, init_offset_face)?;
        }
        Ok(())
    }

    /// Intersects two offset faces, unless what they share says that they meet there only.
    pub fn face_inter(&mut self, f1: &Face, f2: &Face, init_offset_face: &Image) -> Result<()> {
        if f1.is_same(f2) || self.is_done(f1, f2) {
            return Ok(());
        }
        let init_f1 = init_offset_face.image_from(f1)?;
        let init_f2 = init_offset_face.image_from(f2)?;
        if init_f1.is_same(init_f2) {
            return Ok(());
        }
        let both = |t: ShapeEnum| init_f1.shape_type() == t && init_f2.shape_type() == t;
        let inter_pipes = both(ShapeEnum::Edge);
        let inter_faces = both(ShapeEnum::Face);
        let (mut l_int1, mut l_int2) = (Vec::new(), Vec::new());
        let (mut le, mut lv) = (Vec::new(), Vec::new());
        if tool::find_common_shapes(f1, f2, &mut le, &mut lv) || self.as_des.has_common_descendant(f1, f2, &mut le) {
            if le.is_empty() && !lv.is_empty() {
                if inter_pipes {
                    // The pipes share a vertex. Without a sphere there they are intersected.
                    let ve1 = top_exp::vertices(&topods::edge(init_f1)?, false);
                    let ve2 = top_exp::vertices(&topods::edge(init_f2)?, false);
                    let mut v = Shape::default();
                    for v1 in [&ve1.0, &ve1.1] {
                        for v2 in [&ve2.0, &ve2.1] {
                            if v1.is_same(v2) {
                                v = v1.as_shape().clone();
                            }
                        }
                    }
                    if !init_offset_face.has_image(&v) {
                        tool::pipe_inter(f1, f2, &mut l_int1, &mut l_int2, self.side)?;
                    }
                } else if inter_faces {
                    // The faces share vertices only: they are intersected when the first faces share an edge or
                    // nothing.
                    let common =
                        tool::find_common_shapes(&topods::face(init_f1)?, &topods::face(init_f2)?, &mut le, &mut lv);
                    if !common || !le.is_empty() {
                        self.inter_3d(f1, f2, &mut l_int1, &mut l_int2)?;
                    }
                }
            }
        } else if inter_pipes {
            tool::pipe_inter(f1, f2, &mut l_int1, &mut l_int2, self.side)?;
        } else {
            self.inter_3d(f1, f2, &mut l_int1, &mut l_int2)?;
        }
        self.store(f1, f2, &l_int1, &l_int2);
        Ok(())
    }

    /// `BRepOffset_Tool::Inter3D` on this side, without an edge to refer to.
    fn inter_3d(&self, f1: &Face, f2: &Face, l_int1: &mut Vec<Shape>, l_int2: &mut Vec<Shape>) -> Result<()> {
        let (null_edge, null_face) = (Edge::default(), Face::default());
        tool::inter_3d(f1, f2, l_int1, l_int2, self.side, &null_edge, &null_face, &null_face)
    }

    /// Intersects the offset faces on both sides of the edges where nothing is put in between, and the pipes with what
    /// they meet at a vertex without a sphere.
    pub fn connex_int_by_arc(
        &mut self,
        _: &[Shape],
        shape_init: &Shape,
        analyse: &Analyse,
        init_offset_face: &Image,
    ) -> Result<()> {
        let ot = if self.side == State::Out { TypeOfConcavity::Convex } else { TypeOfConcavity::Concave };
        let (mut l_int1, mut l_int2) = (Vec::new(), Vec::new());
        let image_of = |s: &Shape| -> Result<Face> { Ok(topods::face(&first_image(init_offset_face, s)?)?) };

        // The faces beside an edge that is concave for an offset outwards, convex for one inwards.
        for x in Explorer::find(shape_init, ShapeEnum::Edge) {
            let e = topods::edge(&x)?;
            if !analyse.edge_type(&e)?.first().is_some_and(|i| i.kind() == ot) {
                continue;
            }
            if let [anc1, anc2] = analyse.ancestors(&e)? {
                let (init_f1, init_f2) = (topods::face(anc1)?, topods::face(anc2)?);
                let (f1, f2) = (image_of(&init_f1)?, image_of(&init_f2)?);
                if !self.is_done(&f1, &f2) {
                    tool::inter_3d(&f1, &f2, &mut l_int1, &mut l_int2, self.side, &e, &init_f1, &init_f2)?;
                    self.store(&f1, &f2, &l_int1, &l_int2);
                }
            }
        }

        // A pipe that has a vertex without a sphere: with the pipes of the other edges there, and with the faces beside
        // edges without a pipe.
        for x in Explorer::find(shape_init, ShapeEnum::Edge) {
            let e1 = topods::edge(&x)?;
            if !init_offset_face.has_image(&e1) {
                continue;
            }
            let f1 = image_of(&e1)?;
            let (v1, v2) = top_exp::vertices(&e1, false);
            let anc_e1 = analyse.ancestors(&e1)?;
            let beside_e1 = |f: &Shape| {
                anc_e1.first().is_some_and(|x| f.is_same(x)) || anc_e1.last().is_some_and(|x| f.is_same(x))
            };
            for v in [v1, v2] {
                if init_offset_face.has_image(&v) {
                    continue;
                }
                let anc = analyse.ancestors(&v)?;
                let mut tang_on_v = Vec::new();
                analyse.tangent_edges(&e1, &v, &mut tang_on_v)?;
                let mut mtev = MapOfShape::new();
                for t in &tang_on_v {
                    mtev.add(t);
                }
                for x in anc {
                    let e2 = topods::edge(x)?;
                    if e1.is_same(&e2) {
                        continue;
                    }
                    let l = analyse.edge_type(&e2)?;
                    if mtev.contains(&e2) && l.first().is_none_or(|i| i.kind() != ot) {
                        continue;
                    }
                    if init_offset_face.has_image(&e2) {
                        let f2 = image_of(&e2)?;
                        if !self.is_done(&f1, &f2) {
                            tool::pipe_inter(&f1, &f2, &mut l_int1, &mut l_int2, self.side)?;
                            self.store(&f1, &f2, &l_int1, &l_int2);
                        }
                        continue;
                    }
                    if l.first().is_some_and(|i| i.kind() == TypeOfConcavity::Tangential) {
                        continue;
                    }
                    let anc_e2 = analyse.ancestors(&e2)?;
                    if anc_e2.len() == 2 {
                        for init_f2 in anc_e2 {
                            if beside_e1(init_f2) {
                                continue;
                            }
                            let f2 = image_of(init_f2)?;
                            if !self.is_done(&f1, &f2) {
                                self.inter_3d(&f1, &f2, &mut l_int1, &mut l_int2)?;
                                self.store(&f1, &f2, &l_int1, &l_int2);
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// Intersects the enlarged offset faces that meet at an edge, and with `b_is_planar` those that meet at a vertex
    /// only. `mes`: offset faces and what they were enlarged to; `build`: edges and vertices, and the new edges at
    /// their
    /// place; `failed`: those without a new edge. C++ default: `b_is_planar` = false.
    pub fn connex_int_by_int(
        &mut self,
        si: &Shape,
        map_sf: &DataMapOfShapeOffset,
        analyse: &Analyse,
        mes: &mut DataMapOfShapeShape,
        build: &mut DataMapOfShapeShape,
        failed: &mut Vec<Shape>,
        b_is_planar: bool,
    ) -> Result<()> {
        let mut ve_map = IndexedMapOfShape::new();
        top_exp::map_shapes(si, ShapeEnum::Edge, &mut ve_map);
        // Vertex: the faces that meet there only, in pairs.
        let mut a_dmv_lf: DataMapOfShapePairs = DataMapOfShapePairs::new();
        if b_is_planar {
            let a_nb = ve_map.extent();
            for i in 1..=a_nb {
                let a_f_gen = analyse.generated(ve_map.find_key(i));
                if !a_f_gen.is_null() {
                    top_exp::map_shapes(&a_f_gen, ShapeEnum::Edge, &mut ve_map);
                }
            }
            top_exp::map_shapes(si, ShapeEnum::Vertex, &mut ve_map);
            for f in analyse.new_faces() {
                top_exp::map_shapes(f, ShapeEnum::Vertex, &mut ve_map);
            }

            // The edges inside a face, for which it is left out.
            let mut a_dm_fei = DataMapOfShapeMapOfShape::new();
            for a_fx in Explorer::find(si, ShapeEnum::Face) {
                let mut a_mei = MapOfShape::new();
                for a_ex in Explorer::find(&a_fx, ShapeEnum::Edge) {
                    if !matches!(a_ex.orientation(), Orientation::Forward | Orientation::Reversed) {
                        a_mei.add(&a_ex);
                    }
                }
                if !a_mei.is_empty() {
                    a_dm_fei.bind(&a_fx, a_mei);
                }
            }
            for i in a_nb + 1..=ve_map.extent() {
                let a_s = ve_map.find_key(i);
                if a_s.shape_type() == ShapeEnum::Vertex {
                    let pairs = faces_at_vertex_only(a_s, analyse, &a_dm_fei)?;
                    if !pairs.is_empty() {
                        a_dmv_lf.bind(a_s, pairs);
                    }
                }
            }
        }

        // New edge: the faces it was made from, and the edges and vertices.
        let mut a_dm_int_ff = DataMapOfShapeListOfShape::new();
        let mut a_dm_int_e = IndexedDataMapOfShapeListOfShape::new();
        for a_s in ve_map.iter() {
            let mut e = Edge::default();
            let cur_side;
            let mut on_edge = Vec::new();
            let pairs: &[(Face, Face)] = if a_s.shape_type() == ShapeEnum::Edge {
                e = topods::edge(a_s)?;
                cur_side = match analyse.edge_type(&e)?.first().map(|i| i.kind()) {
                    Some(TypeOfConcavity::Concave) => State::In,
                    Some(TypeOfConcavity::Convex) => State::Out,
                    _ => continue,
                };
                let [f1, f2] = analyse.ancestors(&e)? else {
                    continue;
                };
                on_edge.push((topods::face(f1)?, topods::face(f2)?));
                &on_edge
            } else {
                let Some(pairs) = a_dmv_lf.seek(a_s) else {
                    continue;
                };
                cur_side = self.side;
                pairs
            };
            for (f1, f2) in pairs {
                let nf1 = enlarged(f1, map_sf, analyse, mes)?;
                let nf2 = enlarged(f2, map_sf, analyse, mes)?;
                if !self.is_done(&nf1, &nf2) {
                    let (mut l_int1, mut l_int2) = (Vec::new(), Vec::new());
                    tool::inter_3d(&nf1, &nf2, &mut l_int1, &mut l_int2, cur_side, &e, f1, f2)?;
                    self.set_done(&nf1, &nf2);
                    if l_int1.is_empty() {
                        failed.push(a_s.clone());
                        continue;
                    }
                    self.store(&nf1, &nf2, &l_int1, &l_int2);
                    let c = compound_of_built(build, a_s)?;
                    for a_ne in &l_int1 {
                        Builder.add(&c, a_ne)?;
                        let i = a_dm_int_e.add(a_ne, Vec::new());
                        a_dm_int_e.change_from_index(i).push(a_s.clone());
                        a_dm_int_ff.bind(a_ne, vec![f1.as_shape().clone(), f2.as_shape().clone()]);
                    }
                    build.bind(a_s, c);
                } else {
                    let a_l_int1 = self.as_des.descendant(&nf1);
                    let a_l_int2 = self.as_des.descendant(&nf2);
                    if a_l_int1.is_empty() {
                        failed.push(a_s.clone());
                        continue;
                    }
                    let c = compound_of_built(build, a_s)?;
                    for an_e1 in &a_l_int1 {
                        for an_e2 in &a_l_int2 {
                            if an_e1.is_same(an_e2) {
                                Builder.add(&c, an_e1)?;
                                if let Some(l) = a_dm_int_e.change_seek(an_e1) {
                                    l.push(a_s.clone());
                                }
                            }
                        }
                    }
                    build.bind(a_s, c);
                }
            }
        }

        // An edge that was made at several places gets a copy for each.
        for (a_e, a_ls) in a_dm_int_e.iter() {
            if a_ls.len() < 2 {
                continue;
            }
            let a_e = topods::edge(a_e)?;
            let a_lff = a_dm_int_ff.find(&a_e)?;
            let [a_f1, .., a_f2] = a_lff.as_slice() else {
                continue;
            };
            let (a_lcb, a_me_connection) = connected_places(a_ls, a_f1, a_f2)?;
            if a_lcb.len() == 1 {
                continue;
            }
            let a_nf1 = mes.find(map_sf.find(a_f1)?.face())?;
            let a_nf2 = mes.find(map_sf.find(a_f2)?.face())?;
            for a_cb in a_lcb.iter().skip(1) {
                let (a_v1, a_v2) = top_exp::vertices(&a_e, false);
                let (a_t1, a_t2) = bt::range(&a_e);
                let a_new_edge = AlgoTools::make_split_edge(&a_e, Some(&a_v1), a_t1, Some(&a_v2), a_t2)?;
                self.as_des.add(a_nf1, &a_new_edge);
                self.as_des.add(a_nf2, &a_new_edge);
                for a_s in TIterator::of(a_cb) {
                    if a_me_connection.contains(&a_s) {
                        continue;
                    }
                    let a_ci = build.change_find(&a_s)?;
                    let a_new_ci = Builder.make_compound();
                    for a_sx in Explorer::find(a_ci, ShapeEnum::Edge) {
                        if !a_sx.is_same(&a_e) {
                            Builder.add(&a_new_ci, &a_sx)?;
                        }
                    }
                    Builder.add(&a_new_ci, &a_new_edge)?;
                    *a_ci = a_new_ci.into_shape();
                }
            }
        }
        Ok(())
    }

    /// Intersects the caps `context_faces` with the enlarged offset faces that meet them at an edge, and with
    /// `b_is_planar` at a vertex. `extent_context`: the caps are enlarged too. The other arguments are those of
    /// `connex_int_by_int`. C++ default: `b_is_planar` = false.
    pub fn context_int_by_int(
        &mut self,
        context_faces: &IndexedMapOfShape,
        extent_context: bool,
        map_sf: &DataMapOfShapeOffset,
        analyse: &Analyse,
        mes: &mut DataMapOfShapeShape,
        build: &mut DataMapOfShapeShape,
        failed: &mut Vec<Shape>,
        b_is_planar: bool,
    ) -> Result<()> {
        for cf in context_faces.iter() {
            self.touched.add(cf);
            if extent_context {
                let (_, nf) = tool::enlarge_face(
                    &topods::face(cf)?,
                    false,
                    false,
                    true,
                    true,
                    true,
                    1,
                    -1.0,
                    -1.0,
                    -1.0,
                    -1.0,
                )?;
                mes.bind(cf, nf.into_shape());
            }
        }
        for cf in context_faces.iter() {
            let cf = topods::face(cf)?;
            let wcf = if extent_context { topods::face(mes.find(&cf)?)? } else { cf.clone() };
            let mut ve_map = IndexedMapOfShape::new();
            let cf_forward = cf.oriented(Orientation::Forward);
            top_exp::map_shapes(&cf_forward, ShapeEnum::Edge, &mut ve_map);
            if b_is_planar {
                top_exp::map_shapes(&cf_forward, ShapeEnum::Vertex, &mut ve_map);
            }
            for a_s in ve_map.iter() {
                let mut e = Edge::default();
                let anc: Vec<Shape>;
                if a_s.shape_type() == ShapeEnum::Edge {
                    e = topods::edge(a_s)?;
                    if !analyse.has_ancestor(&e) {
                        // An edge of the cap that is not in the first shape can be in the result.
                        if !extent_context {
                            self.as_des.add(&cf, &e);
                            self.new_edges.add(&e);
                        } else if let Some(ne) = mes.seek(&e) {
                            self.as_des.add(&cf, &ne.oriented(e.orientation()));
                        } else {
                            let ne = self.extent_context_edge(&cf, &e)?;
                            self.new_edges.add(&ne);
                            mes.bind(&e, ne.into_shape());
                        }
                        continue;
                    }
                    anc = analyse.ancestors(&e)?.to_vec();
                } else {
                    if !analyse.has_ancestor(a_s) {
                        continue;
                    }
                    anc = faces_at_vertex_of_cap(a_s, analyse, &ve_map)?;
                }

                for f in &anc {
                    let f = topods::face(f)?;
                    let of = map_sf.find(&f)?.face();
                    let nf = match mes.seek(of) {
                        Some(nf) => topods::face(nf)?,
                        None => {
                            let (_, nf) =
                                tool::enlarge_face(of, true, true, true, true, true, 1, -1.0, -1.0, -1.0, -1.0)?;
                            mes.bind(of, nf.as_shape().clone());
                            nf
                        }
                    };
                    if self.is_done(&nf, &cf) {
                        continue;
                    }
                    let (mut l_int1, mut l_int2) = (Vec::new(), Vec::new());
                    tool::inter_3d(&wcf, &nf, &mut l_int1, &mut l_int2, State::Out, &e, &cf, &f)?;
                    self.set_done(&nf, &cf);
                    if l_int1.is_empty() {
                        failed.push(a_s.clone());
                        continue;
                    }
                    self.store(&cf, &nf, &l_int1, &l_int2);
                    if l_int1.len() == 1 && !build.is_bound(a_s) {
                        build.bind(a_s, l_int1.remove(0));
                    } else {
                        let c = compound_of_built(build, a_s)?;
                        for x in &l_int1 {
                            Builder.add(&c, x)?;
                        }
                        build.bind(a_s, c);
                    }
                }
            }
        }
        Ok(())
    }

    /// The edge `e` of the cap `cf`, made longer, with the vertices of `e` in the AsDes: it is cut there later.
    fn extent_context_edge(&self, cf: &Face, e: &Edge) -> Result<Edge> {
        let (f, l) = bt::range(e);
        let tol = bt::tolerance_edge(e);
        let ne = extent_edge(e)?.oriented(Orientation::Forward);
        let (v1, v2) = top_exp::vertices(e, false);
        self.as_des.add(&ne, &v1.oriented(Orientation::Reversed));
        self.as_des.add(&ne, &v2.oriented(Orientation::Forward));
        Builder.update_vertex_on_edge(&v1.oriented(Orientation::Internal), f, &ne, tol)?;
        Builder.update_vertex_on_edge(&v2.oriented(Orientation::Internal), l, &ne, tol)?;
        let ne = ne.oriented(e.orientation());
        self.as_des.add(cf, &ne);
        Ok(ne)
    }

    /// Puts the caps `context_faces` and the offset faces, pipes and spheres that meet them together. `in_side`: the
    /// caps
    /// keep their edges, else those are made longer. `init_offset_edge`: edges and vertices, and the edges made from
    /// them.
    pub fn context_int_by_arc(
        &mut self,
        context_faces: &IndexedMapOfShape,
        in_side: bool,
        analyse: &Analyse,
        init_offset_face: &Image,
        init_offset_edge: &mut Image,
    ) -> Result<()> {
        let mut mv = MapOfShape::new();
        for cf in context_faces.iter() {
            self.touched.add(cf);
        }
        let face_of = |s: &Shape| -> Result<Face> { Ok(topods::face(&first_image(init_offset_face, s)?)?) };
        for cf in context_faces.iter() {
            let cf = topods::face(cf)?;
            let cf_forward = cf.oriented(Orientation::Forward);
            for x in Explorer::find(&cf_forward, ShapeEnum::Edge) {
                let e = topods::edge(&x)?;
                if !analyse.has_ancestor(&e) {
                    if in_side {
                        self.as_des.add(&cf, &e);
                    } else if !init_offset_edge.has_image(&e) {
                        let ne = self.extent_context_edge(&cf, &e)?;
                        init_offset_edge.bind(&e, &ne)?;
                    } else {
                        let ne = first_image(init_offset_edge, &e)?;
                        self.as_des.add(&cf, &ne.oriented(e.orientation()));
                    }
                    continue;
                }
                // The offset face beside the edge.
                let si = analyse.ancestors(&e)?.first().ok_or(Error::NoSuchObject("BRepOffset_Inter3d::ContextIntByArc"))?;
                let of1 = face_of(si)?;
                let oe = topods::edge(&first_image(init_offset_edge, &e)?)?;
                if !self.store_trace(&cf, &of1, &oe)? {
                    continue;
                }
                // The pipes at its vertices.
                let (v1, v2) = top_exp::vertices(&e, false);
                for v in [v1, v2] {
                    if !mv.add(&v) {
                        continue;
                    }
                    for ev in analyse.ancestors(&v)? {
                        if init_offset_face.has_image(ev) {
                            let of1 = face_of(ev)?;
                            let oe = topods::edge(&first_image(init_offset_edge, &v)?)?;
                            self.store_trace(&cf, &of1, &oe)?;
                        }
                    }
                }
            }

            // The other offset faces that come to a vertex of the cap.
            for v in Explorer::find(&cf_forward, ShapeEnum::Vertex) {
                if !analyse.has_ancestor(&v) {
                    continue;
                }
                for ev in analyse.ancestors(&v)? {
                    for fev in analyse.ancestors(ev)? {
                        let of1 = face_of(fev)?;
                        if self.is_done(&of1, &cf) {
                            continue;
                        }
                        // Is one of its edges on the cap? If not, intersect.
                        let loe: Vec<Shape> =
                            Explorer::find(&of1.oriented(Orientation::Forward), ShapeEnum::Edge).collect();
                        let (mut l_int1, mut l_int2) = (Vec::new(), Vec::new());
                        if !tool::try_project(&cf, &of1, &loe, &mut l_int1, &mut l_int2, self.side, self.tol)?
                            || l_int1.is_empty()
                        {
                            self.inter_3d(&cf, &of1, &mut l_int1, &mut l_int2)?;
                        }
                        self.store(&cf, &of1, &l_int1, &l_int2);
                    }
                }
            }
        }
        Ok(())
    }

    /// Stores `oe`, an edge of the offset face `of1`, as an edge of the cap `cf`. False when it has no pcurve on one of
    /// them.
    fn store_trace(&mut self, cf: &Face, of1: &Face, oe: &Edge) -> Result<bool> {
        if tool::curve_on_surface(oe, cf)?.0.is_none() || tool::curve_on_surface(oe, of1)?.0.is_none() {
            return Ok(false);
        }
        let (o1, _) = tool::orient_section(oe, cf, of1)?;
        self.store(cf, of1, &[oe.oriented(o1.reverse()).into_shape()], &[]);
        Ok(true)
    }

    /// Stores the new edges of the two faces and marks the pair as done.
    pub fn store(&mut self, f1: &Face, f2: &Face, l_int1: &[Shape], l_int2: &[Shape]) {
        if !l_int1.is_empty() {
            self.touched.add(f1);
            self.touched.add(f2);
            self.as_des.add_list(f1, l_int1);
            self.as_des.add_list(f2, l_int2);
            for e in l_int1 {
                self.new_edges.add(e);
            }
        }
        self.set_done(f1, f2);
    }
}

/// Vertex: pairs of faces.
type DataMapOfShapePairs = occt_topo::DataMapOfShape<Vec<(Face, Face)>>;

/// The faces round the vertex `a_s`, in pairs that have no common edge there. `a_dm_fei`: the edges inside a face.
fn faces_at_vertex_only(
    a_s: &Shape,
    analyse: &Analyse,
    a_dm_fei: &DataMapOfShapeMapOfShape,
) -> Result<Vec<(Face, Face)>> {
    let mut a_lf: Vec<Shape> = Vec::new();
    for e in analyse.ancestors(a_s)? {
        for f in analyse.ancestors(e)? {
            // NCollection_List::Contains compares the orientation too.
            if !a_lf.contains(f) {
                a_lf.push(f.clone());
            }
        }
    }
    let mut pairs = Vec::new();
    if a_lf.len() < 2 {
        return Ok(pairs);
    }
    let is_internal = |f: &Shape, e: &Shape| a_dm_fei.seek(f).is_some_and(|m| m.contains(e));
    for (i, a_fv1) in a_lf.iter().enumerate() {
        // The edges of the first face at the vertex. A face with an edge inside is left out.
        let Some(le1) = analyse.descendants(a_fv1, false) else {
            continue;
        };
        if le1.iter().any(|e| is_internal(a_fv1, e)) {
            continue;
        }
        let mut a_me = MapOfShape::new();
        for a_e in &le1 {
            if TIterator::of(a_e).any(|v| a_s.is_same(&v)) {
                a_me.add(a_e);
            }
        }
        for a_fv2 in &a_lf[i + 1..] {
            let Some(le2) = analyse.descendants(a_fv2, false) else {
                continue;
            };
            let mut share_edge = false;
            for a_ev2 in &le2 {
                if a_me.contains(a_ev2)
                    && (is_internal(a_fv2, a_ev2)
                        || analyse.has_ancestor(a_ev2) && analyse.ancestors(a_ev2)?.len() == 2)
                {
                    share_edge = true;
                    break;
                }
            }
            if !share_edge {
                pairs.push((topods::face(a_fv1)?, topods::face(a_fv2)?));
            }
        }
    }
    Ok(pairs)
}

/// The faces round the vertex `a_s` of a cap that have no edge in common with it. `ve_map`: edges and vertices of the
/// cap.
fn faces_at_vertex_of_cap(a_s: &Shape, analyse: &Analyse, ve_map: &IndexedMapOfShape) -> Result<Vec<Shape>> {
    let mut anc = Vec::new();
    for a_e in analyse.ancestors(a_s)? {
        if bt::degenerated(&topods::edge(a_e)?) || ve_map.contains(a_e) {
            continue;
        }
        for a_f in analyse.ancestors(a_e)? {
            if !Explorer::find(a_f, ShapeEnum::Edge).any(|e| ve_map.contains(&e)) {
                anc.push(a_f.clone());
            }
        }
    }
    Ok(anc)
}

/// The offset face of `f`, enlarged where the faces beside `f` do not go on tangentially.
fn enlarged(f: &Face, map_sf: &DataMapOfShapeOffset, analyse: &Analyse, mes: &mut DataMapOfShapeShape) -> Result<Face> {
    let of = map_sf.find(f)?.face();
    if let Some(nf) = mes.seek(of) {
        return Ok(topods::face(nf)?);
    }
    let (enlarge_u, enlarge_vfirst, enlarge_vlast) = tool::check_bounds(f, analyse)?;
    let (_, nf) = tool::enlarge_face(
        of,
        true,
        true,
        enlarge_u,
        enlarge_vfirst,
        enlarge_vlast,
        1,
        -1.0,
        -1.0,
        -1.0,
        -1.0,
    )?;
    mes.bind(of, nf.as_shape().clone());
    Ok(nf)
}

/// A new compound with the edges that `build` has at `a_s`.
fn compound_of_built(build: &DataMapOfShapeShape, a_s: &Shape) -> Result<Shape> {
    let c = Builder.make_compound();
    if let Some(a_se) = build.seek(a_s) {
        for a_ne in Explorer::find(a_se, ShapeEnum::Edge) {
            Builder.add(&c, &a_ne)?;
        }
    }
    Ok(c.into_shape())
}

/// Groups the edges and vertices `a_ls`, at which the faces `a_f1` and `a_f2` met, by what is connected. Edges of the
/// two
/// faces that lead from one of them to another connect too; these are the map.
fn connected_places(a_ls: &[Shape], a_f1: &Shape, a_f2: &Shape) -> Result<(Vec<Shape>, MapOfShape)> {
    let mut a_lv = Vec::new();
    let a_ce = Builder.make_compound();
    let mut a_ms = MapOfShape::new();
    for a_s in a_ls {
        a_ms.add(a_s);
        if a_s.shape_type() == ShapeEnum::Edge {
            Builder.add(&a_ce, a_s)?;
        } else {
            a_lv.push(a_s);
        }
    }
    let mut a_me_connection = MapOfShape::new();
    for a_f in [a_f1, a_f2] {
        for a_ef in Explorer::find(a_f, ShapeEnum::Edge) {
            if a_ms.contains(&a_ef) || a_me_connection.contains(&a_ef) {
                continue;
            }
            let (a_v1, a_v2) = top_exp::vertices(&topods::edge(&a_ef)?, false);
            let touches =
                |a_s: &&Shape| Explorer::find(a_s, ShapeEnum::Vertex).any(|v| v.is_same(&a_v1) || v.is_same(&a_v2));
            if a_ls.iter().filter(touches).count() >= 2 {
                Builder.add(&a_ce, &a_ef)?;
                a_me_connection.add(&a_ef);
            }
        }
    }
    let mut a_lcb = make_connexity_blocks_compounds(&a_ce, ShapeEnum::Vertex, ShapeEnum::Edge);
    // A vertex goes into the group that has it, or makes one of its own.
    let mut a_lcbv = Vec::new();
    for a_v in a_lv {
        match a_lcb.iter().find(|a_cb| Explorer::find(a_cb, ShapeEnum::Vertex).any(|v| a_v.is_same(&v))) {
            Some(a_cb) => Builder.add(a_cb, a_v)?,
            None => {
                let a_cv = Builder.make_compound();
                Builder.add(&a_cv, a_v)?;
                a_lcbv.push(a_cv.into_shape());
            }
        }
    }
    a_lcb.extend(a_lcbv);
    Ok((a_lcb, a_me_connection))
}

/// `ExtentEdge`: the edge, longer by a hundred times its length at both ends.
pub fn extent_edge(e: &Edge) -> Result<Edge> {
    // Enough for lines and conics. In general the crossing of the surfaces would have to be computed again.
    let ne = e.empty_copied().oriented(Orientation::Forward);
    let (mut f, mut l) = bt::range(e);
    let length = l - f;
    f -= 100.0 * length;
    l += 100.0 * length;
    Builder.range(&ne, f, l, false)?;
    let ce = BRepAdaptorCurve::new(e)?;
    let v1 = MakeVertex::new(&ce.d0(f)?);
    let v2 = MakeVertex::new(&ce.d0(l)?);
    Builder.add(&ne, &v1.oriented(Orientation::Forward))?;
    Builder.add(&ne, &v2.oriented(Orientation::Reversed))?;
    Ok(ne.oriented(e.orientation()))
}

/// `Image(S).First()`
fn first_image(image: &Image, s: &Shape) -> Result<Shape> {
    image.image(s).into_iter().next().ok_or(Error::NoSuchObject("BRepAlgo_Image::Image"))
}
