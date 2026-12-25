// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRTopoBRep_OutLiner`: a shape with its outlines, seen from a projector, as inner edges of its faces.

use super::{ds_filler, Data};
use crate::brep_top_adaptor::MapOfShapeTool;
use crate::contap::{Contour, View};
use crate::hlralgo::Projector;
use crate::Result;
use occt_brepadaptor::{BRepAdaptorCurve, CurveAdaptor};
use occt_extrema::ext_pc::ExtPC;
use occt_extrema2::curve::AdCurve;
use occt_geom::CurveType;
use occt_gp::{Dir, Pnt, Vec3};
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::{top_exp, Builder, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, MapOfShape, Shape, Wire};

/// HLRTopoBRep_OutLiner
#[derive(Clone, Default)]
pub struct OutLiner {
    original: Shape,
    outlined: Shape,
    ds: Data,
    as_occt: bool,
}

impl OutLiner {
    pub fn new(original: Shape) -> Self {
        OutLiner { original, ..Default::default() }
    }
    /// The outlines are left as OCCT makes them, bad ones too. This is for comparing.
    pub fn set_as_occt(&mut self, on: bool) {
        self.as_occt = on;
    }
    pub fn original_shape(&self) -> &Shape {
        &self.original
    }
    pub fn outlined_shape(&self) -> &Shape {
        &self.outlined
    }
    pub fn data_structure(&self) -> &Data {
        &self.ds
    }
    /// OutLinedShape(TopoDS_Shape()) and DataStructure().Clear()
    pub fn nullify_outlined_shape(&mut self) {
        self.outlined = Shape::default();
        self.ds.clear();
    }

    /// Fill(P, MST, nbIso)
    pub fn fill(&mut self, p: &Projector, mst: &mut MapOfShapeTool, nb_iso: i32) -> Result<()> {
        if self.original.is_null() || !self.outlined.is_null() {
            return Ok(());
        }
        let mut vecz = Vec3::new(0.0, 0.0, 1.0);
        let mut tr = *p.transformation();
        tr.invert()?;
        vecz.transform(&tr);
        let view = if p.perspective() {
            View::Eye(Pnt::from_xyz(vecz.xyz().multiplied(p.focus()?)))
        } else {
            // A gp_Dir, handed on as a gp_Vec and made a gp_Dir again.
            View::Direction(Dir::from_vec(Vec3::from_dir(&Dir::from_vec(vecz)?))?)
        };
        ds_filler::insert(&self.original, &mut Contour::new(view), &mut self.ds, mst, nb_iso, self.as_occt)?;
        self.build_shape(mst)
    }

    /// BuildShape(MST)
    fn build_shape(&mut self, mst: &mut MapOfShapeTool) -> Result<()> {
        let result = Builder.make_compound().into_shape();
        let mut shape_map = MapOfShape::new();
        let original = self.original.clone();
        for shell in Explorer::find(&original, ShapeEnum::Shell) {
            let the_shell = Builder.make_shell().into_shape();
            the_shell.set_closed(shell.closed());
            for f in Explorer::find(&shell, ShapeEnum::Face) {
                if shape_map.add(&f) {
                    self.process_face(&Face::from_shape_unchecked(f), &the_shell, mst)?;
                }
            }
            Builder.add(&result, &the_shell)?;
        }
        for f in Explorer::new(&original, ShapeEnum::Face, ShapeEnum::Shell) {
            if shape_map.add(&f) {
                self.process_face(&Face::from_shape_unchecked(f), &result, mst)?;
            }
        }
        for e in Explorer::new(&original, ShapeEnum::Edge, ShapeEnum::Face) {
            Builder.add(&result, &e)?;
        }
        self.outlined = result;
        Ok(())
    }

    /// ProcessFace(F, S, MST): F with its split edges, its outlines and its iso lines goes into S.
    fn process_face(&mut self, f: &Face, s: &Shape, mst: &mut MapOfShapeTool) -> Result<()> {
        let mut ve_map = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(f, ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
        let nf = f.empty_copied();
        for wire in Explorer::find(f, ShapeEnum::Wire) {
            let w = Builder.make_wire();
            for e in Explorer::find(&wire, ShapeEnum::Edge) {
                let e = Edge::from_shape_unchecked(e);
                let parts = self.ds.edge_spl_e(&e).to_vec();
                if parts.is_empty() {
                    Builder.add(&w, &e)?;
                }
                for new in parts {
                    let new = new.oriented(e.orientation());
                    self.ds.add_old_s(&new, &e);
                    Builder.add(&w, &new)?;
                }
            }
            Builder.add(&nf, &w)?;
        }
        self.ds.face_data(f);

        let mut w: Option<Wire> = None;
        for e in self.ds.face_int_l(f).to_vec() {
            let e = e.oriented(Orientation::Internal);
            if coincides_with_an_edge(&e, &ve_map)? {
                self.ds.face_data(f).out_l.push(e);
            } else {
                self.add_inner(&e, f, &mut w)?;
            }
        }
        if let Some(w) = &w {
            Builder.add(&nf, w)?;
        }
        let mut w: Option<Wire> = None;
        for e in self.ds.face_iso_l(f).to_vec() {
            self.add_inner(&e.oriented(Orientation::Internal), f, &mut w)?;
        }
        if let Some(w) = &w {
            Builder.add(&nf, w)?;
        }
        self.ds.add_old_s(&nf, f);
        let tool = mst.of_face(f)?;
        mst.bind(&nf, tool);
        Builder.add(s, &nf)?;
        Ok(())
    }

    /// An inner line of F, or the parts it was split into, goes into the wire, which is made with the first one.
    fn add_inner(&mut self, e: &Edge, f: &Face, w: &mut Option<Wire>) -> Result<()> {
        let w = w.get_or_insert_with(|| Builder.make_wire());
        let mut parts = self.ds.edge_spl_e(e).to_vec();
        if parts.is_empty() {
            parts.push(e.clone());
        }
        for new in parts {
            let new = new.oriented(Orientation::Internal);
            self.ds.add_old_s(&new, f);
            Builder.add(w, &new)?;
        }
        Ok(())
    }
}

/// Does the outline run along an edge of the face with the same ends?
fn coincides_with_an_edge(e: &Edge, ve_map: &IndexedDataMapOfShapeListOfShape) -> Result<bool> {
    let c = BRepAdaptorCurve::new(e)?;
    let par = 0.34 * c.first_parameter() + 0.66 * c.last_parameter();
    let p = c.d0(par)?;
    let (v1, v2) = top_exp::vertices(e, false);
    if v1.is_null() {
        return Ok(false);
    }
    let Some(edges) = ve_map.seek(&v1) else { return Ok(false) };
    for a in edges {
        let a = Edge::from_shape_unchecked(a.clone());
        let (a1, a2) = top_exp::vertices(&a, false);
        if !((v1.is_same(&a1) && v2.is_same(&a2)) || (v1.is_same(&a2) && v2.is_same(&a1))) {
            continue;
        }
        let ac = BRepAdaptorCurve::new(&a)?;
        if c.get_type() == CurveType::Line && ac.get_type() == CurveType::Line {
            return Ok(true);
        }
        let ac = AdCurve::new(CurveAdaptor::BRep(Box::new(ac)))?;
        let ext = ExtPC::new(&p, &ac, 1.0e-10)?;
        if ext.is_done() {
            for i in 1..=ext.nb_ext()? {
                if ext.square_distance(i)? <= 1.0e-14 {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}
