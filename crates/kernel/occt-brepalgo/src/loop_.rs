// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_Loop.{hxx,cxx}`: builds the closed wires from a set of edges on a face.

use occt_geom::geom2d::GeomCurve2d;
use occt_gp::{precision, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{
    top_exp, topods, Builder, DataMapOfShape, Edge, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape,
    MapOfShape, Orientation, Shape, ShapeEnum, Vertex,
};

use crate::error::{Error, Result};
use crate::face_restrictor::FaceRestrictor;
use crate::image::Image;

/// `BRepAlgo_Loop`
pub struct Loop {
    face: Face,
    const_edges: Vec<Shape>,
    edges: Vec<Shape>,
    ver_on_edges: DataMapOfShape<Vec<Shape>>,
    new_wires: Vec<Shape>,
    new_faces: Vec<Shape>,
    cut_edges: DataMapOfShape<Vec<Shape>>,
    vertices_for_substitute: DataMapOfShape<Shape>,
    image_vv: Image,
    tol_conf: f64,
}

impl Default for Loop {
    fn default() -> Self {
        Self::new()
    }
}

impl Loop {
    pub fn new() -> Self {
        Self {
            face: Face::default(),
            const_edges: Vec::new(),
            edges: Vec::new(),
            ver_on_edges: DataMapOfShape::new(),
            new_wires: Vec::new(),
            new_faces: Vec::new(),
            cut_edges: DataMapOfShape::new(),
            vertices_for_substitute: DataMapOfShape::new(),
            image_vv: Image::new(),
            tol_conf: 0.001,
        }
    }

    /// The edges must have pcurves on `f`.
    pub fn init(&mut self, f: &Face) {
        self.const_edges.clear();
        self.edges.clear();
        self.ver_on_edges.clear();
        self.new_wires.clear();
        self.new_faces.clear();
        self.cut_edges.clear();
        self.face = f.clone();
    }

    /// Adds `e`, which will be copied and cut at the vertices `lv`.
    pub fn add_edge(&mut self, e: &Edge, lv: &[Shape]) {
        self.edges.push(e.as_shape().clone());
        self.ver_on_edges.bind(e, lv.to_vec());
    }

    /// Adds `e` as it is. It can be in the result.
    pub fn add_const_edge(&mut self, e: &Edge) {
        self.const_edges.push(e.as_shape().clone());
    }

    pub fn add_const_edges(&mut self, le: &[Shape]) {
        self.const_edges.extend_from_slice(le);
    }

    /// Sets the image vertex - vertex.
    pub fn set_image_vv(&mut self, the_image_vv: &Image) {
        self.image_vv = the_image_vv.clone();
    }

    /// The wires found by `perform`.
    pub fn new_wires(&self) -> &[Shape] {
        &self.new_wires
    }

    /// The faces made by `wires_to_faces`.
    pub fn new_faces(&self) -> &[Shape] {
        &self.new_faces
    }

    /// The edges made from `e`. `e` must have been cut (OCCT: Standard_NoSuchObject).
    pub fn new_edges(&self, e: &Edge) -> Result<&[Shape]> {
        Ok(self.cut_edges.find(e)?)
    }

    /// The vertices and what replaces them.
    pub fn get_vertices_for_substitute(&self) -> &DataMapOfShape<Shape> {
        &self.vertices_for_substitute
    }

    /// VerticesForSubstitute: sets the vertices and what replaces them.
    pub fn set_vertices_for_substitute(&mut self, ver_ver_map: &DataMapOfShape<Shape>) {
        self.vertices_for_substitute = ver_ver_map.clone();
    }

    /// The largest distance at which two vertices count as one.
    pub fn set_tol_conf(&mut self, the_tol_conf: f64) {
        self.tol_conf = the_tol_conf;
    }

    pub fn get_tol_conf(&self) -> f64 {
        self.tol_conf
    }

    /// Builds the faces from the wires found.
    pub fn wires_to_faces(&mut self) -> Result<()> {
        if self.new_wires.is_empty() {
            return Ok(());
        }
        let mut fr = FaceRestrictor::new();
        fr.init(&self.face.oriented(occt_topo::Orientation::Forward), false, false);
        for w in &self.new_wires {
            fr.add(&occt_topo::topods::wire(w)?);
        }
        fr.perform()?;
        if fr.is_done() {
            let ori_f = self.face.orientation();
            while fr.more() {
                occt_parallel::tick();
                self.new_faces.push(fr.current()?.oriented(ori_f).into_shape());
                fr.next();
            }
        }
        Ok(())
    }

    /// Builds the closed wires. The edges are cut first; an edge without a neighbour is left out.
    pub fn perform(&mut self) -> Result<()> {
        // Cut the edges.
        for x in &self.edges {
            let e = topods::edge(x)?;
            if let Some(vertices) = self.ver_on_edges.seek(&e) {
                let mut lce = Vec::new();
                self.cut_edge(&e, vertices, &mut lce)?;
                self.cut_edges.bind(&e, lce);
            }
        }

        // Vertex: its edges.
        let mut mve = IndexedDataMapOfShapeListOfShape::new();
        let mut ya_couture = false;
        let mut emap = MapOfShape::new();
        for x in &self.edges {
            let Some(lce) = self.cut_edges.seek(x) else {
                continue;
            };
            for x in lce {
                if emap.add(x) {
                    let mut e = topods::edge(x)?;
                    store_in_mve(
                        &self.face,
                        &mut e,
                        &mut mve,
                        &mut ya_couture,
                        &mut self.vertices_for_substitute,
                        self.tol_conf,
                    )?;
                }
            }
        }
        // A seam can be there once or twice; `store_in_mve` doubles it, so it is called once.
        let mut deja_vu = MapOfShape::new();
        for x in &self.const_edges {
            if deja_vu.add(x) {
                let mut e = topods::edge(x)?;
                store_in_mve(
                    &self.face,
                    &mut e,
                    &mut mve,
                    &mut ya_couture,
                    &mut self.vertices_for_substitute,
                    self.tol_conf,
                )?;
            }
        }

        // The wires.
        self.update_ve_map(&mut mve)?;
        let mut used_edges = MapOfShape::new();
        while mve.extent() > 0 {
            occt_parallel::tick();
            let nw = Builder.make_wire();
            remove_pending_edges(&mut mve)?;
            if mve.extent() == 0 {
                break;
            }
            // Start edge, and the vertex the new wire starts at.
            let first = mve.find_from_index(1).first().ok_or(Error::NoSuchObject("BRepAlgo_Loop::Perform"))?;
            let ef = topods::edge(first)?;
            let mut ce = ef.clone();
            let (v1, v2) = top_exp::vertices(&ce, false);
            let vf = if ce.orientation() == Orientation::Forward { v1 } else { v2 };
            let mut cv = vf.clone();
            let Some(a_list_edges) = mve.change_seek(&cv) else {
                // C++ goes round for ever here: nothing has changed since the last round.
                return Err(Error::NoSuchObject("BRepAlgo_Loop::Perform"));
            };
            if let Some(i) = a_list_edges.iter().position(|x| x.is_equal(&ce)) {
                a_list_edges.remove(i);
            }

            let mut end = false;
            let mut ne = Edge::default();
            while !end {
                occt_parallel::tick();
                let (v1, v2) = top_exp::vertices(&ce, false);
                cv = if !cv.is_same(&v1) { v1 } else { v2 };
                Builder.add(&nw, &ce)?;
                used_edges.add(&ce);

                match mve.change_seek(&cv).filter(|l| !l.is_empty()) {
                    None => end = true,
                    Some(l) => {
                        end = !select_edge(&self.face, &ce, &cv, &mut ne, l)?;
                        if !end {
                            ce = ne.clone();
                            if l.is_empty() {
                                mve.remove_from_index(mve.find_index(&cv));
                            }
                        }
                    }
                }
            }

            if vf.is_same(&cv) {
                if same_pnt2d(&vf, &ef, &ce, &self.face)? {
                    nw.set_closed(true);
                    self.new_wires.push(nw.into_shape());
                } else if bt::try_tolerance_vertex(&vf)? < self.tol_conf {
                    Builder.update_vertex_tol(&vf, self.tol_conf)?;
                    if same_pnt2d(&vf, &ef, &ce, &self.face)? {
                        nw.set_closed(true);
                        self.new_wires.push(nw.into_shape());
                    }
                }
            }
        }

        purge_new_edges(&mut self.cut_edges, &used_edges);
        Ok(())
    }

    /// Cuts `e` at the vertices `v_on_e`. The parts are appended to `ne`; very short ones are left out.
    pub fn cut_edge(&self, e: &Edge, v_on_e: &[Shape], ne: &mut Vec<Shape>) -> Result<()> {
        let we = e.oriented(Orientation::Forward);
        let mut sv = v_on_e.to_vec();
        bubble(&we, &mut sv)?;

        // The vertices at the ends of the edge need not be in the list.
        if sv.is_empty() {
            ne.push(e.as_shape().clone());
            return Ok(());
        }
        let (f, l) = bt::range(&we);
        let (mut vf, mut vl) = top_exp::vertices(&we, false);
        if let [first, last] = sv.as_slice() {
            if first.is_equal(&vf) && last.is_equal(&vl) {
                ne.push(e.as_shape().clone());
                return Ok(());
            }
        }
        // A vertex on the closing vertex of a closed edge has to be at the beginning and at the end.
        if !vf.is_null() && vf.is_same(&vl) {
            let vcei = update_closed_edge(&we, &mut sv)?;
            if !vcei.is_null() {
                vf = vcei.oriented(Orientation::Forward);
                vl = vcei.oriented(Orientation::Reversed);
            }
            sv.insert(0, vf.as_shape().clone());
            sv.push(vl.as_shape().clone());
        } else {
            // C++ reads `sv.First()` and `sv.Last()`, which are there: the list is not empty.
            if !vf.is_null() && !sv.first().is_some_and(|v| vf.is_same(v)) {
                sv.insert(0, vf.as_shape().clone());
            }
            if !vl.is_null() && !sv.last().is_some_and(|v| vl.is_same(v)) {
                sv.push(vl.as_shape().clone());
            }
        }

        let mut sv = sv.into_iter().peekable();
        loop {
            occt_parallel::tick();
            while sv.next_if(|v| v.orientation() != Orientation::Forward).is_some() { occt_parallel::tick(); }
            let Some(v1) = sv.next() else {
                break;
            };
            let Some(v2) = sv.next_if(|v| v.orientation() == Orientation::Reversed) else {
                continue;
            };
            // Copy the edge and bound it by v1 and v2.
            let new_edge = we.empty_copied();
            Builder.add(&new_edge, &v1.oriented(Orientation::Forward))?;
            Builder.add(&new_edge, &v2.oriented(Orientation::Reversed))?;
            let parameter = |v: &Shape| bt::parameter(&topods::vertex(&v.oriented(Orientation::Internal))?, &we);
            let u1 = if v1.is_same(&vf) { f } else { parameter(&v1)? };
            let u2 = if v2.is_same(&vl) { l } else { parameter(&v2)? };
            Builder.range(&new_edge, u1, u2, false)?;
            ne.push(new_edge.oriented(e.orientation()).into_shape());
        }

        // Leave out edges that are not longer than the tolerance.
        const TOL: f64 = 0.001;
        let mut kept = Vec::with_capacity(ne.len());
        for x in ne.drain(..) {
            let ee = topods::edge(&x)?;
            let (fpar, lpar) = bt::range(&ee);
            if lpar - fpar <= precision::confusion() {
                continue;
            }
            let (pf, pl) = bt::uv_points_face(&ee, &self.face);
            if pf.distance(&pl) <= TOL && !bt::is_closed(&ee) {
                continue;
            }
            kept.push(x);
        }
        *ne = kept;
        Ok(())
    }

    /// Makes one vertex of the images of the same vertex that have one edge each.
    pub fn update_ve_map(&self, the_ve_map: &mut IndexedDataMapOfShapeListOfShape) -> Result<()> {
        let mut ver_lver = IndexedDataMapOfShapeListOfShape::new();
        for (a_vertex, a_elist) in the_ve_map.iter() {
            if a_elist.len() == 1 && self.image_vv.is_image(a_vertex) {
                let a_pro_vertex = self.image_vv.image_from(a_vertex)?;
                let v = a_vertex.oriented(Orientation::Forward);
                match ver_lver.change_seek(a_pro_vertex) {
                    Some(l) => l.push(v),
                    None => {
                        ver_lver.add(a_pro_vertex, vec![v]);
                    }
                }
            }
        }
        if ver_lver.is_empty() {
            return Ok(());
        }

        const NAME: &str = "BRepAlgo_Loop::UpdateVEmap";
        let edge_of = |v: &Shape| -> Result<Edge> {
            let l = the_ve_map.seek(v).and_then(|l| l.first()).ok_or(Error::NoSuchObject(NAME))?;
            Ok(topods::edge(l)?)
        };
        for a_vlist in ver_lver.values() {
            if a_vlist.len() == 1 {
                continue;
            }
            let mut a_max_tol = 0.0;
            let mut points = Vec::with_capacity(a_vlist.len());
            for v in a_vlist {
                let v = topods::vertex(v)?;
                a_max_tol = f64::max(a_max_tol, bt::try_tolerance_vertex(&v)?);
                points.push(bt::try_pnt(&v)?);
            }
            let (an_axis, _) = occt_geomfill::geomlib::axe_of_inertia(&points, 1.0e-7)?;
            let a_centre = *an_axis.location();
            let mut a_max_dist = 0.0;
            for p in &points {
                a_max_dist = f64::max(a_max_dist, a_centre.square_distance(p));
            }
            a_max_tol = f64::max(a_max_tol, a_max_dist.sqrt());

            // The vertex that stays: one of a given edge, or the first.
            let mut a_const_vertex = topods::vertex(&a_vlist[0])?;
            for v in a_vlist {
                let an_edge = edge_of(v)?;
                if self.const_edges.iter().any(|x| an_edge.is_same(x)) {
                    a_const_vertex = topods::vertex(v)?;
                    break;
                }
            }
            Builder.update_vertex(&a_const_vertex, &a_centre, a_max_tol)?;

            for v in a_vlist {
                if v.is_same(&a_const_vertex) {
                    continue;
                }
                let an_edge = edge_of(v)?.oriented(Orientation::Forward);
                let (a_v1, a_v2) = top_exp::vertices(&an_edge, false);
                let a_vertex_to_remove = if a_v1.is_same(v) { a_v1 } else { a_v2 };
                an_edge.set_free(true);
                Builder.remove(&an_edge, &a_vertex_to_remove)?;
                Builder.add(&an_edge, &a_const_vertex.oriented(a_vertex_to_remove.orientation()))?;
            }
        }

        let mut emap = IndexedMapOfShape::new();
        for a_elist in the_ve_map.values() {
            for x in a_elist {
                emap.add(x);
            }
        }
        the_ve_map.clear();
        for x in emap.iter() {
            top_exp::map_shapes_and_ancestors(x, ShapeEnum::Vertex, ShapeEnum::Edge, the_ve_map);
        }
        Ok(())
    }
}

/// `Bubble`: orders the vertices by their parameter on `e`, and removes those that are there twice.
pub fn bubble(e: &Edge, seq: &mut Vec<Shape>) -> Result<()> {
    let mut i = 0;
    while i < seq.len() {
        occt_parallel::tick();
        let mut j = i + 1;
        while j < seq.len() {
            occt_parallel::tick();
            if seq[i].is_equal(&seq[j]) {
                seq.remove(j);
            } else {
                j += 1;
            }
        }
        i += 1;
    }

    // C++ asks for the parameters again and again; they do not change.
    if seq.len() < 2 {
        return Ok(());
    }
    let mut us = Vec::with_capacity(seq.len());
    for v in seq.iter() {
        us.push(bt::parameter(&topods::vertex(&v.oriented(Orientation::Internal))?, e)?);
    }
    let mut invert = true;
    while invert {
        occt_parallel::tick();
        invert = false;
        for i in 1..seq.len() {
            if us[i] < us[i - 1] {
                us.swap(i - 1, i);
                seq.swap(i - 1, i);
                invert = true;
            }
        }
    }
    Ok(())
}

/// `UpdateClosedEdge`: when the first or the last vertex of `sv` lies on the closing vertex, it is removed and
/// returned; the caller puts it at the beginning and at the end. A null vertex when neither does.
pub fn update_closed_edge(e: &Edge, sv: &mut Vec<Shape>) -> Result<Vertex> {
    let mut v_res = Vertex::default();
    let (v1, _) = top_exp::vertices(e, false);
    let tol = bt::try_tolerance_vertex(&v1)?;
    let (Some(first), Some(last)) = (sv.first(), sv.last()) else {
        return Ok(v_res);
    };
    let vb = [topods::vertex(first)?, topods::vertex(last)?];
    let pc = bt::try_pnt(&v1)?;
    let mut on = [false; 2];
    for i in 0..2 {
        if bt::try_pnt(&vb[i])?.is_equal(&pc, tol) {
            v_res = vb[i].clone();
            on[i] = true;
        }
    }
    match on {
        [true, true] => {
            // Two different vertices on the closing vertex both stay.
            if vb[0].is_same(&vb[1]) {
                sv.remove(0);
                sv.pop();
            }
        }
        [true, false] => {
            sv.remove(0);
        }
        [false, true] => {
            sv.pop();
        }
        [false, false] => {}
    }
    Ok(v_res)
}

/// `RemovePendingEdges`: removes the edges with a free end, until none is left.
pub fn remove_pending_edges(mve: &mut IndexedDataMapOfShapeListOfShape) -> Result<()> {
    loop {
        occt_parallel::tick();
        let mut v_to_remove = Vec::new();
        let mut e_to_remove = MapOfShape::new();
        for (a_vertex, an_edges) in mve.iter() {
            match an_edges.as_slice() {
                [] => v_to_remove.push(a_vertex.clone()),
                [e] => {
                    let (v1, v2) = top_exp::vertices(&topods::edge(e)?, false);
                    if !v1.is_same(&v2) {
                        v_to_remove.push(a_vertex.clone());
                        e_to_remove.add(e);
                    }
                }
                _ => {}
            }
        }
        if v_to_remove.is_empty() {
            return Ok(());
        }
        for v in &v_to_remove {
            mve.remove_from_index(mve.find_index(v));
        }
        if !e_to_remove.is_empty() {
            for i in 1..=mve.extent() {
                mve.change_from_index(i).retain(|e| !e_to_remove.contains(e));
            }
        }
    }
}

/// The pcurve of `e` on `f`, which has to be there, and its range.
fn pcurve(e: &Edge, f: &Face, name: &'static str) -> Result<(occt_geom::geom2d::HCurve2d, f64, f64)> {
    let (c, first, last, _) = bt::curve_on_surface(e, f);
    Ok((c.ok_or(Error::NullObject(name))?, first, last))
}

/// `SamePnt2d`: whether `e1` begins where `e2` ends, in the parameters of the face.
pub fn same_pnt2d(v: &Vertex, e1: &Edge, e2: &Edge, f: &Face) -> Result<bool> {
    let ff = f.oriented(Orientation::Forward);
    let (c1, f1, l1) = pcurve(e1, &ff, "SamePnt2d")?;
    let (c2, f2, l2) = pcurve(e2, &ff, "SamePnt2d")?;
    let p1 = c1.value(if e1.orientation() == Orientation::Forward { f1 } else { l1 })?;
    let p2 = c2.value(if e2.orientation() == Orientation::Forward { l2 } else { f2 })?;
    let tol = 100.0 * bt::try_tolerance_vertex(v)?;
    Ok(p1.distance(&p2) < tol)
}

/// `SelectEdge`: finds in `le` the edge `ne` that goes on from `ce` at the vertex `cv`, and removes it from the list.
/// `ce` with the same orientation is removed too.
pub fn select_edge(f: &Face, ce: &Edge, cv: &Vertex, ne: &mut Edge, le: &mut Vec<Shape>) -> Result<bool> {
    ne.nullify();
    if let Some(i) = le.iter().position(|x| x.is_equal(ce)) {
        le.remove(i);
    }
    match le.len() {
        0 => Ok(false),
        1 => {
            *ne = topods::edge(&le.remove(0))?;
            Ok(true)
        }
        _ => {
            // Of several edges the one that begins nearest to the end of `ce` in the parameters of the face.
            let f_forward = f.oriented(Orientation::Forward);
            let at = |e: &Edge, last: bool| -> Result<Pnt2d> {
                let (c, f, l) = pcurve(e, &f_forward, "SelectEdge")?;
                Ok(c.value(if last { l } else { f })?)
            };
            let pv = at(ce, ce.orientation() == Orientation::Forward)?;
            let mut distmin = 100.0 * bt::try_tolerance_vertex(cv)?;
            let mut kmin = None;
            for (k, x) in le.iter().enumerate() {
                let e = topods::edge(x)?;
                if !e.is_same(ce) {
                    let dist = pv.distance(&at(&e, e.orientation() != Orientation::Forward)?);
                    if dist <= distmin {
                        kmin = Some(k);
                        distmin = dist;
                    }
                }
            }
            let Some(k) = kmin else {
                return Ok(false);
            };
            *ne = topods::edge(&le.remove(k))?;
            Ok(true)
        }
    }
}

/// `PurgeNewEdges`: only used edges stay in the lists.
pub fn purge_new_edges(new_edges: &mut DataMapOfShape<Vec<Shape>>, used_edges: &MapOfShape) {
    for k in new_edges.keys().to_vec() {
        if let Some(l) = new_edges.change_seek(&k) {
            l.retain(|e| used_edges.contains(e));
        }
    }
}

/// `StoreInMVE`: puts the edge into the lists of its vertices. A vertex of the edge that lies on one of the map is
/// replaced by that one first. A seam is put in twice, once turned round.
pub fn store_in_mve(
    f: &Face,
    e: &mut Edge,
    mve: &mut IndexedDataMapOfShapeListOfShape,
    ya_couture: &mut bool,
    vertices_for_substitute: &mut DataMapOfShape<Shape>,
    the_tol_conf: f64,
) -> Result<()> {
    for i_v in 1..=mve.extent() {
        let mut v = topods::vertex(mve.find_key(i_v))?;
        let p = bt::try_pnt(&v)?;
        for x in TIterator::of(e) {
            let v1 = topods::vertex(&x)?;
            let p1 = bt::try_pnt(&v1)?;
            if !p.is_equal(&p1, the_tol_conf) || v.is_same(&v1) {
                continue;
            }
            v.set_orientation(v1.orientation());
            if let Some(old_new_v) = vertices_for_substitute.seek(&v1).cloned() {
                if !old_new_v.is_same(&v) {
                    vertices_for_substitute.bind(&old_new_v, v.as_shape().clone());
                    vertices_for_substitute.bind(&v1, v.as_shape().clone());
                }
            } else if let Some(new_new_v) = vertices_for_substitute.seek(&v).cloned() {
                if !new_new_v.is_same(&v1) {
                    vertices_for_substitute.bind(&v1, new_new_v);
                }
            } else {
                vertices_for_substitute.bind(&v1, v.as_shape().clone());
                let of_v1 = |(k, x): (&Shape, &Shape)| x.is_same(&v1).then(|| k.clone());
                let keys: Vec<Shape> = vertices_for_substitute.iter().filter_map(of_v1).collect();
                for k in &keys {
                    vertices_for_substitute.bind(k, v.as_shape().clone());
                }
            }
            e.set_free(true);
            Builder.remove(e, &v1)?;
            Builder.add(e, &v)?;
        }
    }

    let (v1, v2) = top_exp::vertices(e, false);
    if v1.is_null() && v2.is_null() {
        *ya_couture = false;
        return Ok(());
    }
    fn append(mve: &mut IndexedDataMapOfShapeListOfShape, v: &Vertex, x: Shape) {
        match mve.change_seek(v) {
            Some(l) => l.push(x),
            None => {
                mve.add(v, vec![x]);
            }
        }
    }
    append(mve, &v1, e.as_shape().clone());
    if !v1.is_same(&v2) {
        append(mve, &v2, e.as_shape().clone());
    }
    let (s, l) = bt::surface(f);
    if bt::is_closed_on_surface(e, s.as_ref(), &l) {
        append(mve, &v2, e.reversed().into_shape());
        if !v1.is_same(&v2) {
            append(mve, &v1, e.reversed().into_shape());
        }
        *ya_couture = true;
    }
    Ok(())
}
