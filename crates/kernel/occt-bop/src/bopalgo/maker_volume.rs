// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_MakerVolume.{hxx,lxx,cxx}`: builds solids from a set of faces.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use std::collections::HashSet;

use occt_bnd::BndBox;
use occt_bopds::PaveFiller;
use occt_gp::Pnt;
use occt_prim::api::MakeBox;
use occt_topo::{
    topods, Builder as BRepBuilder, Explorer, MapOfShape, Orientation, Shape, ShapeEnum, Solid,
};

use crate::bopalgo::builder::Builder;
use crate::bopalgo::builder_solid::BuilderSolid;
use crate::error::{BopAlertKind, Error, Result};
use crate::shape_ext::ShapeKey;
use crate::tools;

/// `BOPAlgo_MakerVolume`. The base class `BOPAlgo_Builder` is the member `builder`: arguments, images, origins, the
/// data structure, the report and the result are read and set there.
pub struct MakerVolume {
    pub builder: Builder,
    intersect: bool,
    bbox: BndBox,
    sbox: Solid,
    faces: Vec<Shape>,
    avoid_internal_shapes: bool,
}

impl Default for MakerVolume {
    fn default() -> Self {
        Self::new()
    }
}

impl MakerVolume {
    pub fn new() -> Self {
        Self {
            builder: Builder::new(),
            intersect: true,
            bbox: BndBox::default(),
            sbox: Solid::default(),
            faces: Vec::new(),
            avoid_internal_shapes: false,
        }
    }

    pub fn clear(&mut self) {
        self.builder.clear();
        self.intersect = true;
        self.bbox = BndBox::default();
        self.sbox = Solid::default();
        self.faces.clear();
        self.avoid_internal_shapes = false;
    }

    /// Whether the arguments are intersected with each other first (default: yes).
    pub fn set_intersect(&mut self, intersect: bool) {
        self.intersect = intersect;
    }

    pub fn is_intersect(&self) -> bool {
        self.intersect
    }

    /// The box around all arguments, whose faces bound the outer space.
    pub fn sbox(&self) -> &Solid {
        &self.sbox
    }

    /// The faces the solids are built from.
    pub fn faces(&self) -> &[Shape] {
        &self.faces
    }

    pub fn set_avoid_internal_shapes(&mut self, avoid: bool) {
        self.avoid_internal_shapes = avoid;
    }

    pub fn is_avoid_internal_shapes(&self) -> bool {
        self.avoid_internal_shapes
    }

    /// Intersects the arguments and builds the solids. The result is `builder.shape()`: a solid, or a compound when there
    /// are none or several.
    pub fn perform(&mut self) {
        let b = &mut self.builder;
        b.report.clear();
        let mut pf = PaveFiller::new();
        if self.intersect {
            pf.set_arguments(b.arguments.clone());
        } else {
            // One compound as the only argument: nothing is intersected.
            let args = BRepBuilder.make_compound().into_shape();
            if b.arguments.iter().any(|s| BRepBuilder.add(&args, s).is_err()) {
                b.report.add_error(BopAlertKind::BuilderFailed);
                return;
            }
            pf.set_arguments(vec![args]);
        }
        pf.set_run_parallel(b.run_parallel);
        pf.set_fuzzy_value(b.fuzzy_value);
        pf.set_non_destructive(b.non_destructive);
        pf.set_glue(b.glue);
        pf.set_use_obb(b.use_obb);
        pf.perform();
        // BOPAlgo_Builder::PerformInternal: an exception is the alert that the builder has failed.
        self.builder.report.clear();
        if self.perform_internal1(pf).is_err() {
            self.builder.report.add_error(BopAlertKind::BuilderFailed);
        }
    }

    fn check_data(&mut self) {
        if self.builder.arguments.is_empty() {
            self.builder.report.add_error(BopAlertKind::TooFewArguments);
            return;
        }
        self.builder.check_filler();
    }

    fn perform_internal1(&mut self, pf: PaveFiller) -> Result<()> {
        self.builder.pave_filler = Some(pf);
        self.builder.take_filler_context();
        self.check_data();
        if self.builder.has_errors() {
            return Ok(());
        }
        self.builder.prepare();
        if self.builder.has_errors() {
            return Ok(());
        }
        if self.intersect {
            for t in [ShapeEnum::Vertex, ShapeEnum::Edge, ShapeEnum::Wire, ShapeEnum::Face] {
                self.builder.fill_images(t);
                if self.builder.has_errors() {
                    return Ok(());
                }
            }
        }
        self.collect_faces()?;
        let mut box_faces = MapOfShape::new();
        self.make_box(&mut box_faces)?;
        let mut lsr = self.build_solids();
        if self.builder.has_errors() {
            return Ok(());
        }
        Self::remove_box(&mut lsr, &box_faces);
        self.fill_internal_shapes(&lsr)?;
        self.build_shape(&lsr)?;
        self.builder.prepare_history();
        if self.builder.has_errors() {
            return Ok(());
        }
        self.builder.post_treat();
        Ok(())
    }

    /// The faces of the arguments, or their images, each in both orientations, and the box round them.
    fn collect_faces(&mut self) -> Result<()> {
        let ds = self.builder.ds().ok_or(Error::Failed("BOPAlgo_MakerVolume::CollectFaces"))?;
        let mut m_fence = MapOfShape::new();
        for i in 0..ds.nb_source_shapes() {
            let si = ds.shape_info(i as i32);
            if si.shape_type() != ShapeEnum::Face {
                continue;
            }
            self.bbox.add(si.bnd_box());
            let f = si.shape_unwrap();
            match self.builder.images.get(&ShapeKey(f.clone())) {
                Some(lf_im) => {
                    for f_im in lf_im {
                        if m_fence.add(f_im) {
                            add_face(f_im, &mut self.faces);
                        }
                    }
                }
                None => add_face(f, &mut self.faces),
            }
        }
        Ok(())
    }

    /// A box twice as large as all arguments. Its faces bound the outer space.
    fn make_box(&mut self, the_box_faces: &mut MapOfShape) -> Result<()> {
        let ext = self.bbox.square_extent().sqrt() * 0.5;
        self.bbox.enlarge(ext);
        let (xmin, ymin, zmin, xmax, ymax, zmax) =
            self.bbox.get().map_err(|_| Error::Failed("BOPAlgo_MakerVolume::MakeBox"))?;
        self.sbox = MakeBox::from_corners(&Pnt::new(xmin, ymin, zmin), &Pnt::new(xmax, ymax, zmax))
            .solid()
            .map_err(|_| Error::Failed("BOPAlgo_MakerVolume::MakeBox"))?;
        for f in Explorer::find(&self.sbox, ShapeEnum::Face) {
            the_box_faces.add(&f);
            self.faces.push(f);
        }
        Ok(())
    }

    fn build_solids(&mut self) -> Vec<Shape> {
        let mut bs = BuilderSolid::new();
        bs.set_shapes(self.faces.clone());
        bs.set_run_parallel(self.builder.run_parallel);
        bs.set_avoid_internal_shapes(self.avoid_internal_shapes);
        bs.perform();
        if bs.has_errors() {
            self.builder.report.add_error(BopAlertKind::SolidBuilderFailed);
            return Vec::new();
        }
        self.builder.report.merge(bs.report());
        bs.areas().to_vec()
    }

    /// Takes the solid outside of all, which has faces of the box, out of the list.
    fn remove_box(the_lsr: &mut Vec<Shape>, the_box_faces: &MapOfShape) {
        let outer =
            the_lsr.iter().position(|sr| Explorer::find(sr, ShapeEnum::Face).any(|f| the_box_faces.contains(&f)));
        if let Some(i) = outer {
            the_lsr.remove(i);
        }
    }

    /// Puts the edges and vertices among the arguments into the solids they lie in.
    fn fill_internal_shapes(&mut self, the_lsr: &[Shape]) -> Result<()> {
        if self.avoid_internal_shapes {
            return Ok(());
        }
        let ds = self.builder.ds().ok_or(Error::Failed("BOPAlgo_MakerVolume::FillInternalShapes"))?;
        let mut lsc: Vec<Shape> = Vec::new();
        let mut m_fence: HashSet<ShapeKey> = HashSet::new();
        for s in ds.arguments() {
            tools::treat_compound(s, &mut lsc, Some(&mut m_fence));
        }
        let mut lve: Vec<Shape> = Vec::new();
        for s in lsc {
            match s.shape_type() {
                ShapeEnum::Wire => {
                    lve.extend(topods::Iterator::of(&s).filter(|ss| m_fence.insert(ShapeKey(ss.clone()))));
                }
                ShapeEnum::Vertex | ShapeEnum::Edge => lve.push(s),
                _ => {}
            }
        }
        tools::fill_internals(the_lsr, &lve, &self.builder.images, &mut self.builder.context)?;
        Ok(())
    }

    fn build_shape(&mut self, the_lsr: &[Shape]) -> Result<()> {
        if let [sol] = the_lsr {
            self.builder.shape_state.shape = sol.clone();
        } else {
            for sol in the_lsr {
                BRepBuilder.add(&self.builder.shape_state.shape, sol)?;
            }
        }
        Ok(())
    }
}

/// `AddFace`: the face in both orientations.
fn add_face(the_f: &Shape, the_lf: &mut Vec<Shape>) {
    the_lf.push(the_f.oriented(Orientation::Forward));
    the_lf.push(the_f.oriented(Orientation::Reversed));
}
