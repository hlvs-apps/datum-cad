// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMAT2d_BisectingLocus: the bisecting locus on one side of the contours of a face.

use std::collections::BTreeMap;
use std::sync::Arc;

use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_gp::{precision, Pnt2d};

use super::Explorer;
use crate::bisector::{Bisec, JoinType, Rules};
use crate::mat::{ArcId, EltId, Graph, NodeId, Side};
use crate::mat2d::{cut_curve, Circuit, Geometry, Mat2d, Tool2d};
use crate::{Error, Result};

/// BRepMAT2d_BisectingLocus
#[derive(Clone, Debug, Default)]
pub struct BisectingLocus {
    graph: Graph,
    tool: Option<Tool2d>,
    is_done: bool,
    /// The number of parts that a curve of a contour was cut into.
    nb_sect: BTreeMap<(i32, i32), i32>,
    nb_contours: i32,
}

/// CutSketch: each curve of the figure is replaced by its parts.
fn cut_sketch(figure: Vec<Vec<Geometry>>, nb_sect: &mut BTreeMap<(i32, i32), i32>) -> Result<Vec<Vec<Geometry>>> {
    let mut cut = Vec::with_capacity(figure.len());
    for (i, contour) in figure.into_iter().enumerate() {
        let mut new = Vec::with_capacity(contour.len());
        for (j, item) in contour.into_iter().enumerate() {
            let parts = cut_curve(item.curve()?)?;
            nb_sect.insert((i as i32 + 1, j as i32 + 1), parts.len().max(1) as i32);
            if parts.is_empty() {
                new.push(item);
            } else {
                new.extend(parts.into_iter().map(|p| Geometry::Curve(Arc::new(Curve2d::Trimmed(p)))));
            }
        }
        cut.push(new);
    }
    Ok(cut)
}

impl BisectingLocus {
    /// Compute(anExplo, LineIndex, aSide, aJoinType, IsOpenResult)
    pub fn new(
        explo: &Explorer,
        index_line: i32,
        side: Side,
        join_type: JoinType,
        is_open_result: bool,
        rules: Rules,
    ) -> Result<BisectingLocus> {
        let mut b = BisectingLocus { nb_contours: explo.number_of_contours(), ..BisectingLocus::default() };
        if b.nb_contours == 0 {
            return Ok(b);
        }
        let mut figure = Vec::new();
        for i in 1..=b.nb_contours {
            figure.push(explo.contour(i)?.iter().map(|c| Geometry::Curve(c.clone())).collect());
        }
        let figure = cut_sketch(figure, &mut b.nb_sect)?;
        let circuit =
            Circuit::new(join_type, is_open_result, figure, explo.is_closed(), index_line, side == Side::Left, rules)?;
        let mut tool = Tool2d::new(side, join_type, circuit, is_open_result, rules);
        let mut mat = Mat2d::new(&mut tool, is_open_result)?;
        b.is_done = mat.is_done();
        if b.is_done {
            let (semi_infinite, nb_bisectors) = (mat.semi_infinite(), mat.number_of_bisectors());
            let (pool, roots) = mat.roots();
            b.graph.perform(semi_infinite, pool, roots, tool.number_of_items(), nb_bisectors)?;
            // Several contours: what stands in the ring more than once is joined again.
            if b.nb_contours > 1 {
                let mut new_map = BTreeMap::new();
                for i in 1..=b.nb_contours {
                    b.renumeration_and_fusion(&mut tool, i, &mut new_map)?;
                }
                b.graph.change_basic_elts(new_map);
                b.graph.compact_arcs();
                b.graph.compact_nodes();
            }
        }
        b.tool = Some(tool);
        Ok(b)
    }

    /// RenumerationAndFusion: numbers the elements in the order of the contours and joins the doubled ones.
    fn renumeration_and_fusion(
        &mut self,
        tool: &mut Tool2d,
        line: i32,
        new_map: &mut BTreeMap<i32, EltId>,
    ) -> Result<()> {
        for i in 1..=tool.circuit().line_length(line)? {
            let places = tool.circuit().ref_to_equi(line, i)?.to_vec();
            let (&first, others) =
                places.split_first().ok_or(Error::NoSuchObject("MAT2d_Circuit::RefToEqui"))?;
            new_map.insert(new_map.len() as i32 + 1, self.graph.basic_elt(first)?);
            for &other in others {
                let fusion = self.graph.fusion_of_basic_elts(first, other)?;
                for (i1, i2) in [fusion.arc1, fusion.arc2].into_iter().flatten() {
                    tool.bisec_fusion(i1, i2)?;
                }
            }
        }
        Ok(())
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }
    pub fn graph(&self) -> &Graph {
        &self.graph
    }
    pub fn number_of_contours(&self) -> i32 {
        self.nb_contours
    }
    fn tool(&self) -> Result<&Tool2d> {
        self.tool.as_ref().ok_or(Error::NotDone("BRepMAT2d_BisectingLocus"))
    }
    /// NumberOfElts(IndLine)
    pub fn number_of_elts(&self, line: i32) -> Result<i32> {
        self.tool()?.circuit().line_length(line)
    }
    /// NumberOfSections(IndLine, Index)
    pub fn number_of_sections(&self, line: i32, index: i32) -> Result<i32> {
        self.nb_sect.get(&(line, index)).copied().ok_or(Error::NoSuchObject("BRepMAT2d_BisectingLocus::NumberOfSections"))
    }
    /// BasicElt(IndLine, Index)
    pub fn basic_elt(&self, line: i32, index: i32) -> Result<EltId> {
        let mut ind = index;
        for i in 1..line {
            ind += self.number_of_elts(i)?;
        }
        self.graph.basic_elt(ind)
    }
    /// GeomElt(aBasicElt)
    pub fn geom_elt(&self, e: EltId) -> Result<&Geometry> {
        self.tool()?.geom_elt(self.graph[e].geom_index)
    }
    /// GeomElt(aNode)
    pub fn geom_node(&self, n: NodeId) -> Result<Pnt2d> {
        self.tool()?.geom_pnt(self.graph[n].geom_index).copied()
    }
    /// GeomBis(anArc, Reverse): the bisector, and true when it runs from the second node of the arc to the first.
    pub fn geom_bis(&self, arc: ArcId) -> Result<(&Bisec, bool)> {
        let bisec = self.tool()?.geom_bis(self.graph[arc].geom_index)?;
        let bis = bisec.value();
        let mut reverse = false;
        if bis.first_parameter() <= -precision::infinite() {
            reverse = true;
        } else if bis.last_parameter() < precision::infinite() {
            let pf = bis.d0(bis.first_parameter())?;
            let pl = bis.d0(bis.last_parameter())?;
            let p_node = self.geom_node(self.graph[arc].first_node()?)?;
            if p_node.square_distance(&pf) > p_node.square_distance(&pl) {
                reverse = true;
            }
        }
        Ok((bisec, reverse))
    }
}
