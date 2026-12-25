// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_FaceConnect: sews the free edges of faces that are known to be neighbours, and puts the common edges into
//! the shell.

use occt_sewing::sewing::Sewing;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisEdge, WireOrder};

use crate::face::ShapeFixFace;
use crate::wire::ShapeFixWire;
use crate::{Error, Result};

type Lists = IndexedDataMapOfShape<Vec<Shape>>;

/// NCollection_DataMap::Find of a key that must be there.
fn found<'a, V>(m: &'a IndexedDataMapOfShape<V>, k: &Shape) -> Result<&'a V> {
    m.seek(k).ok_or(Error::OutOfRange("ShapeFix_FaceConnect::Build: a shape that is in no list"))
}

fn found_mut<'a, V>(m: &'a mut IndexedDataMapOfShape<V>, k: &Shape) -> Result<&'a mut V> {
    m.change_seek(k).ok_or(Error::OutOfRange("ShapeFix_FaceConnect::Build: a shape that is in no list"))
}

#[derive(Default)]
pub struct ShapeFixFaceConnect {
    /// The neighbours of each face.
    connected: Lists,
    /// The free edges of each face.
    ori_free_edges: Lists,
    /// For each free edge what is still free of it after the sewing, and what is shared.
    res_free_edges: Lists,
    res_shar_edges: Lists,
}

/// The nearest vertex to a point.
#[derive(Default)]
struct Nearest {
    dist: Option<f64>,
    vertex: Vertex,
}

impl Nearest {
    fn offer(&mut self, d: f64, v: &Vertex) {
        if self.dist.is_none_or(|x| d < x) {
            self.dist = Some(d);
            self.vertex = v.clone();
        }
    }
}

impl ShapeFixFaceConnect {
    pub fn new() -> Self {
        Self::default()
    }

    /// Tells that two faces are neighbours.
    pub fn add(&mut self, first: &Face, second: &Face) -> bool {
        if first.is_null() || second.is_null() {
            return false;
        }
        let list = bound_list(&mut self.connected, first);
        if list.iter().any(|f| f.is_same(second)) {
            return true;
        }
        list.push(second.as_shape().clone());
        if !first.is_same(second) {
            bound_list(&mut self.connected, second).push(first.as_shape().clone());
        }
        true
    }

    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// Build: the shell with the neighbours joined.
    pub fn build(&mut self, shell: &Shell, sewtoler: f64, fixtoler: f64) -> Result<Shell> {
        self.collect_free_edges(shell)?;
        if self.ori_free_edges.is_empty() {
            return Ok(shell.clone());
        }
        self.sew_pairs(sewtoler)?;
        let (rep_edges, rep_vertices) = self.replacements()?;
        if rep_edges.is_empty() {
            return Ok(shell.clone());
        }
        let reshape = HReShape::new();
        for (e, w) in rep_edges.iter() {
            reshape.replace(e, w);
        }
        let mut result = as_shell(&reshape.apply(shell));
        if reshape.status(Status::Ok) || reshape.status(Status::Fail1) {
            return Ok(result);
        }
        result = rebuild_faces(&result, sewtoler, fixtoler)?;
        if !rep_vertices.is_empty() {
            result = merge_vertices(&result, &rep_vertices, &reshape)?;
        }
        Ok(result)
    }

    fn collect_free_edges(&mut self, shell: &Shell) -> Result<()> {
        self.ori_free_edges.clear();
        self.res_free_edges.clear();
        self.res_shar_edges.clear();
        let mut free: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
        for f in TIter::of(shell) {
            for e in Explorer::find(&f, ShapeEnum::Edge) {
                if free.contains(&e) {
                    unbind(&mut free, &e);
                } else {
                    free.add(&e, f.clone());
                }
            }
        }
        for (e, f) in free.iter() {
            if self.connected.contains(f) && !bt::degenerated(&as_e(e)) {
                bound_list(&mut self.ori_free_edges, f).push(e.clone());
                if !self.res_free_edges.contains(e) {
                    self.res_free_edges.add(e, vec![e.clone()]);
                    self.res_shar_edges.add(e, Vec::new());
                }
            }
        }
        Ok(())
    }

    /// Sews the free edges of every pair of neighbours.
    fn sew_pairs(&mut self, sewtoler: f64) -> Result<()> {
        let mut processed: Lists = IndexedDataMapOfShape::new();
        for i in 1..=self.connected.extent() {
            let first = self.connected.find_key(i).clone();
            if !self.ori_free_edges.contains(&first) {
                continue;
            }
            let mut to_sew = vec![first.clone()];
            let mut done = Vec::new();
            let neighbours = self.connected.find_from_index(i).clone();
            for second in &neighbours {
                if !self.ori_free_edges.contains(second) {
                    continue;
                }
                done.push(second.clone());
                if processed.seek(second).is_some_and(|l| l.iter().any(|f| f.is_same(&first))) {
                    // The pair was sewn from its other side.
                    continue;
                }
                // A face that is its own neighbour is sewn with the neighbour before it, if there was one.
                if to_sew.len() == 2 {
                    to_sew[1] = second.clone();
                } else if !first.is_same(second) {
                    to_sew.push(second.clone());
                }
                self.sew(&to_sew, sewtoler)?;
            }
            bind(&mut processed, &first, done);
        }
        Ok(())
    }

    fn sew(&mut self, faces: &[Shape], sewtoler: f64) -> Result<()> {
        let b = Builder;
        let mut wires: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
        let mut sewer = Sewing::new(sewtoler, true, true, true, false);
        for face in faces {
            let aux = face.empty_copied();
            for orig in found(&self.ori_free_edges, face)? {
                for e in found(&self.res_free_edges, orig)? {
                    let w = b.make_wire();
                    b.add(&w, e)?;
                    b.add(&aux, &w)?;
                    bind(&mut wires, e, w.as_shape().clone());
                    sewer.add(&w)?;
                }
            }
            sewer.add(&aux)?;
        }
        if sewer.perform().is_err() || sewer.sewed_shape().is_null() {
            return Ok(());
        }
        // An edge that comes out of two free edges is shared, the others stay free.
        let mut results: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
        for face in faces {
            for orig in found(&self.ori_free_edges, face)?.clone() {
                let old = std::mem::take(found_mut(&mut self.res_free_edges, &orig)?);
                let mut kept = Vec::new();
                for e in old {
                    let w = found(&wires, &e)?;
                    if !sewer.is_modified(w) {
                        kept.push(e);
                        continue;
                    }
                    for n in Explorer::find(&sewer.modified(w), ShapeEnum::Edge) {
                        if let Some(other) = results.seek(&n).cloned() {
                            found_mut(&mut self.res_shar_edges, &other)?.push(n.clone());
                            found_mut(&mut self.res_shar_edges, &orig)?.push(n.clone());
                            unbind(&mut results, &n);
                        } else {
                            results.add(&n, orig.clone());
                        }
                    }
                }
                *found_mut(&mut self.res_free_edges, &orig)? = kept;
            }
        }
        for (e, orig) in results.iter() {
            found_mut(&mut self.res_free_edges, orig)?.push(e.clone());
        }
        Ok(())
    }

    /// The wire of new edges for each old edge, and the new vertices for each old one.
    fn replacements(&self) -> Result<(IndexedDataMapOfShape<Shape>, Lists)> {
        let b = Builder;
        let mut rep_edges = IndexedDataMapOfShape::new();
        let mut rep_vertices: Lists = IndexedDataMapOfShape::new();
        for (_, edges) in self.ori_free_edges.iter() {
            for old in edges {
                let wire = b.make_wire();
                let mut empty = true;
                for e in found(&self.res_free_edges, old)?.iter().chain(found(&self.res_shar_edges, old)?) {
                    if !e.is_same(old) {
                        b.add(&wire, e)?;
                        empty = false;
                    }
                }
                if empty {
                    continue;
                }
                let (v1, v2) = top_exp::vertices(&as_e(old), false);
                let ends = [(point_of(&v1)?, v1), (point_of(&v2)?, v2)];
                let mut near = [Nearest::default(), Nearest::default()];
                for v in Explorer::find(&wire, ShapeEnum::Vertex) {
                    let v = as_v(&v);
                    let p = bt::pnt(&v);
                    for (n, (q, _)) in near.iter_mut().zip(&ends) {
                        n.offer(q.distance(&p), &v);
                    }
                }
                for (n, (_, v)) in near.iter().zip(&ends) {
                    if !v.is_same(&n.vertex) {
                        let list = bound_list(&mut rep_vertices, v);
                        if !list.iter().any(|x| x.is_same(&n.vertex)) {
                            list.push(n.vertex.as_shape().clone());
                        }
                    }
                }
                bind(&mut rep_edges, old, wire.as_shape().clone());
            }
        }
        Ok((rep_edges, rep_vertices))
    }
}

/// The faces of the shell with their wires in order and turned the right way.
fn rebuild_faces(shell: &Shell, sewtoler: f64, fixtoler: f64) -> Result<Shell> {
    let b = Builder;
    let sae = ShapeAnalysisEdge::new();
    let mut sfw = ShapeFixWire::new();
    let mut sff = ShapeFixFace::new();
    let new_shell = as_shell(&shell.as_shape().empty_copied());
    for f in TIter::of(shell) {
        let mut face = as_f(&f.empty_copied());
        for w in TIter::of(&f) {
            if w.shape_type() != ShapeEnum::Wire {
                continue;
            }
            let (sewd, _) = WireData::from_wire(&as_w(&w), true, true);
            let mut order = WireOrder::with_mode(false, 0., false);
            let fwd = as_f(&face.oriented(Orientation::Forward));
            for i in 1..=sewd.nb_edges() {
                let (Some(c), f, l) = sae.pcurve_face(&sewd.edge(i), &fwd, true) else { continue };
                order.add_2d(c.value(f)?.xy(), c.value(l)?.xy());
            }
            order.perform(true);
            sfw.load_wire_data(sewd);
            sfw.fix_reorder_with(&order);
            sfw.fix_reorder(false)?;
            sfw.set_face(&face)?;
            sfw.set_precision(fixtoler);
            sfw.root.set_max_tolerance(sewtoler);
            sfw.fix_edge_curves()?;
            sfw.fix_self_intersection()?;
            b.add(&face, &sfw.wire())?;
        }
        sff.init(&face)?;
        if sff.fix_orientation()? {
            face = sff.face().clone();
        }
        b.add(&new_shell, &face)?;
    }
    new_shell.set_closed(bt::is_closed(&new_shell));
    Ok(new_shell)
}

/// Every group of vertices that belong together becomes one vertex in the middle of their box.
fn merge_vertices(shell: &Shell, rep_vertices: &Lists, reshape: &HReShape) -> Result<Shell> {
    let mut old_vertices: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
    let mut new_vertices: Lists = IndexedDataMapOfShape::new();
    for (old, news) in rep_vertices.iter() {
        let mut list = Vec::new();
        for new in news {
            if let Some(rep) = old_vertices.seek(new).cloned() {
                if !rep.is_same(old) {
                    bind(&mut old_vertices, &rep, old.clone());
                    list.push(rep.clone());
                    for aux in found(&new_vertices, &rep)?.clone() {
                        *found_mut(&mut old_vertices, &aux)? = old.clone();
                        list.push(aux);
                    }
                    unbind(&mut new_vertices, &rep);
                }
            } else {
                old_vertices.add(new, old.clone());
                list.push(new.clone());
            }
        }
        bind(&mut new_vertices, old, list);
    }

    for (v, olds) in new_vertices.iter() {
        let new_vert = as_v(v);
        let p = point_of(&new_vert)?;
        let xyz = |p: Pnt| <[f64; 3]>::from(p.coord());
        let (mut lo, mut hi) = (xyz(p), xyz(p));
        for o in olds {
            for (k, val) in xyz(point_of(&as_v(o))?).into_iter().enumerate() {
                if val < lo[k] {
                    lo[k] = val;
                } else if val > hi[k] {
                    hi[k] = val;
                }
            }
        }
        let mid = |k: usize| (lo[k] + hi[k]) / 2.;
        let position = Pnt::new(mid(0), mid(1), mid(2));
        let mut tolerance = 0.;
        for o in olds.iter().chain([v]) {
            let o = as_v(o);
            let cur = position.distance(&point_of(&o)?) + tol_of(&o)?;
            if cur > tolerance {
                tolerance = cur;
            }
        }
        Builder.update_vertex(&new_vert, &position, tolerance)?;
    }

    reshape.clear();
    for (k, v) in old_vertices.iter() {
        reshape.replace(&k.oriented(Orientation::Forward), &v.oriented(Orientation::Forward));
    }
    Ok(as_shell(&reshape.apply(shell)))
}
