// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeLoops.{hxx,cxx}`: cuts the offset faces along the edges in the AsDes and keeps what became of them.

use occt_brepalgo::{HAsDes, Image, Loop};
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{top_exp, topods, Builder, Edge, Explorer, MapOfShape, Orientation, Shape, ShapeEnum};

use crate::analyse::Analyse;
use crate::error::Result;
use crate::shape_maps::DataMapOfShapeShape;

/// `BRepOffset_MakeLoops`
#[derive(Clone, Default)]
pub struct MakeLoops {
    ver_ver_map: DataMapOfShapeShape,
}

/// Cuts the face of `loops` and binds the new faces to `f`, and the new edges to the edges they come from.
fn unwind(loops: &mut Loop, f: &Shape, added_edges: &[Edge], image: &mut Image) -> Result<()> {
    loops.perform()?;
    loops.wires_to_faces()?;
    image.bind_list(f, loops.new_faces())?;
    for e in added_edges {
        let new_edges = loops.new_edges(e)?;
        if image.has_image(e) {
            image.add_list(e, new_edges)?;
        } else {
            image.bind_list(e, new_edges)?;
        }
    }
    Ok(())
}

impl MakeLoops {
    pub fn new() -> Self {
        Self::default()
    }

    /// Cuts the faces `lf` along their edges in the AsDes. `image`: the edges that were cut before, and the result.
    /// `the_image_vv`: vertices that belong together.
    pub fn build(&mut self, lf: &[Shape], as_des: &HAsDes, image: &mut Image, the_image_vv: &mut Image) -> Result<()> {
        let mut loops = Loop::new();
        loops.set_vertices_for_substitute(&self.ver_ver_map);
        loops.set_image_vv(the_image_vv);
        for x in lf {
            let f = topods::face(x)?;
            loops.init(&f);
            let mut added_edges = Vec::new();
            for x in as_des.descendant(&f) {
                let e = topods::edge(&x)?;
                if image.has_image(&e) {
                    // Cut in another face before: the parts get the orientation of the edge.
                    for ce in image.image(&e) {
                        loops.add_const_edge(&topods::edge(&ce.oriented(e.orientation()))?);
                    }
                } else {
                    loops.add_edge(&e, &as_des.descendant(&e));
                    added_edges.push(e);
                }
            }
            unwind(&mut loops, &f, &added_edges, image)?;
        }
        self.substitute_vertices(&loops, lf, as_des, image)
    }

    /// Cuts the caps `l_context`: faces that stay where they are and meet the offset faces. `in_side`: the offset runs
    /// inwards.
    pub fn build_on_context(
        &mut self,
        l_context: &[Shape],
        analyse: &Analyse,
        as_des: &HAsDes,
        image: &mut Image,
        in_side: bool,
    ) -> Result<()> {
        let mut loops = Loop::new();
        loops.set_vertices_for_substitute(&self.ver_ver_map);
        let mut map_extent = MapOfShape::new();
        for x in l_context {
            let f = topods::face(x)?;
            let mut m_bound = MapOfShape::new();
            // A turned face goes into the offset shape, which is turned as a whole at the end.
            if in_side {
                loops.init(&f.reversed());
            } else {
                loops.init(&f);
            }
            // The edges the face has now.
            for x in Explorer::find(&f.oriented(Orientation::Forward), ShapeEnum::Edge) {
                let ce = topods::edge(&x)?;
                m_bound.add(&ce);
                if analyse.has_ancestor(&ce) {
                    loops.add_const_edge(&if in_side { ce } else { ce.reversed() });
                }
            }
            // The traces of the offset faces, and the edges between two caps.
            let mut added_edges = Vec::new();
            for x in as_des.descendant(&f) {
                let e = topods::edge(&x)?;
                if image.has_image(&e) {
                    for ce in image.image(&e) {
                        let mut ce = topods::edge(&ce.oriented(e.orientation()))?;
                        if map_extent.contains(&e) {
                            loops.add_const_edge(&ce);
                            continue;
                        }
                        if !m_bound.contains(&e) {
                            ce = ce.reversed();
                        }
                        loops.add_const_edge(&if in_side { ce } else { ce.reversed() });
                    }
                } else if is_between_corks(&e, as_des, l_context) {
                    if as_des.has_descendant(&e) {
                        map_extent.add(&e);
                        let mut lv = as_des.descendant(&e);
                        if in_side {
                            lv.iter_mut().for_each(Shape::reverse);
                        }
                        loops.add_edge(&e, &lv);
                        added_edges.push(e);
                    } else {
                        loops.add_const_edge(&if in_side { e } else { e.reversed() });
                    }
                } else {
                    loops.add_const_edge(&if in_side { e.reversed() } else { e });
                }
            }
            unwind(&mut loops, &f, &added_edges, image)?;
        }
        self.substitute_vertices(&loops, l_context, as_des, image)
    }

    /// Cuts again those of the faces `lf` that have edges which were cut.
    pub fn build_faces(&mut self, lf: &[Shape], as_des: &HAsDes, image: &mut Image) -> Result<()> {
        let mut loops = Loop::new();
        loops.set_vertices_for_substitute(&self.ver_ver_map);
        for x in lf {
            let f = topods::face(x)?;
            loops.init(&f);
            if image.has_image(&f) {
                continue;
            }
            let mut to_rebuild = false;
            let mut added_edges = Vec::new();
            let le = as_des.descendant(&f);
            // Old vertices, and the new ones at the same place.
            let mut monv = DataMapOfShapeShape::new();
            for x in &le {
                let e = topods::edge(x)?;
                if !image.has_image(&e) {
                    continue;
                }
                let lce = image.image(&e);
                if let [ce] = lce.as_slice() {
                    if ce.is_same(&e) {
                        loops.add_const_edge(&topods::edge(&ce.oriented(e.orientation()))?);
                        continue;
                    }
                }
                to_rebuild = true;
                for ce in &lce {
                    let ce = topods::edge(&ce.oriented(e.orientation()))?;
                    let (ov1, ov2) = top_exp::vertices(&e, false);
                    let (nv1, nv2) = top_exp::vertices(&ce, false);
                    if !ov1.is_same(&nv1) {
                        monv.bind(&ov1, nv1.into_shape());
                    }
                    if !ov2.is_same(&nv2) {
                        monv.bind(&ov2, nv2.into_shape());
                    }
                    loops.add_const_edge(&ce);
                }
            }
            if !to_rebuild {
                continue;
            }
            // The other edges are cut where one of their vertices has a new one.
            for x in &le {
                let e = topods::edge(x)?;
                if image.has_image(&e) {
                    continue;
                }
                let (first, last) = bt::range(&e);
                let (ov1, ov2) = top_exp::vertices(&e, false);
                let mut lv = Vec::new();
                for (ov, ori, par) in [(ov1, Orientation::Forward, first), (ov2, Orientation::Reversed, last)] {
                    if let Some(v) = monv.seek(&ov) {
                        lv.push(v.oriented(ori));
                        let v = topods::vertex(&v.oriented(Orientation::Internal))?;
                        Builder.update_vertex_on_edge(&v, par, &e, bt::try_tolerance_vertex(&v)?)?;
                    }
                }
                if lv.is_empty() {
                    loops.add_const_edge(&e);
                } else {
                    loops.add_edge(&e, &lv);
                    added_edges.push(e);
                }
            }
            unwind(&mut loops, &f, &added_edges, image)?;
        }
        self.substitute_vertices(&loops, lf, as_des, image)
    }

    /// The end of all three: `loops` found vertices at the place of others. Those are replaced in the last images of
    /// `lf`.
    fn substitute_vertices(&mut self, loops: &Loop, lf: &[Shape], as_des: &HAsDes, image: &Image) -> Result<()> {
        self.ver_ver_map = loops.get_vertices_for_substitute().clone();
        if self.ver_ver_map.is_empty() {
            return Ok(());
        }
        for f in lf {
            let mut lif = Vec::new();
            image.last_image(f, &mut lif);
            for i_f in &lif {
                for e in Explorer::find(i_f, ShapeEnum::Edge) {
                    for v in TIterator::of(&e) {
                        let Some(new_v) = self.ver_ver_map.seek(&v) else {
                            continue;
                        };
                        e.set_free(true);
                        let new_v = new_v.oriented(v.orientation());
                        merge_vertex(&v, &new_v);
                        as_des.replace(&v, &new_v);
                        Builder.remove(&e, &v)?;
                        Builder.add(&e, &new_v)?;
                    }
                }
            }
        }
        Ok(())
    }
}

/// `new_v` takes over the parameters of `v` on edges and faces, and its tolerance when that is larger.
fn merge_vertex(v: &Shape, new_v: &Shape) {
    if v.is_partner(new_v) {
        return;
    }
    let (Some(tv), Some(new_tv)) = (v.tshape(), new_v.tshape()) else {
        return;
    };
    let (tolerance, points) = match tv.vertex_data_mut() {
        Some(mut d) => (d.tolerance, std::mem::take(&mut d.points)),
        None => return,
    };
    if let Some(mut d) = new_tv.vertex_data_mut() {
        d.update_tolerance(tolerance);
        d.points.extend(points);
    }
}

/// `IsBetweenCorks`: whether all faces the edge lies in are caps.
pub fn is_between_corks(e: &Shape, as_des: &HAsDes, l_context: &[Shape]) -> bool {
    !as_des.has_ascendant(e) || as_des.ascendant(e).iter().all(|s| l_context.iter().any(|x| s.is_same(x)))
}
