// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRAppli_ReflectLines`: the outlines of a shape, as edges in space.

use crate::hlralgo::Projector;
use crate::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge};
use crate::{Error, Result};
use occt_brepbuilder2::brep_lib::same_parameter_shape;
use occt_gp::{precision, Ax3, Dir, Pnt, Trsf};
use occt_topo::Shape;

/// HLRAppli_ReflectLines
pub struct ReflectLines {
    shape: Shape,
    proj: Projector,
    algo: Option<Algo>,
    as_occt: bool,
}

impl ReflectLines {
    pub fn new(shape: &Shape) -> Self {
        ReflectLines { shape: shape.clone(), proj: Projector::default(), algo: None, as_occt: false }
    }

    /// `Algo::set_as_occt`
    pub fn set_as_occt(&mut self, on: bool) {
        self.as_occt = on;
    }

    /// SetAxes(Nx, Ny, Nz, XAt, YAt, ZAt, XUp, YUp, ZUp): the direction to the eye, the point looked at, and the
    /// direction that is up.
    pub fn set_axes(&mut self, normal: &Dir, at: &Pnt, up: &Dir) -> Result<()> {
        let x = up.crossed(normal)?;
        let mut t = Trsf::new();
        t.set_transformation_to(&Ax3::new(*at, *normal, x)?);
        self.proj = Projector::from_trsf(t, false, 1.0);
        Ok(())
    }

    /// Perform()
    pub fn perform(&mut self) -> Result<()> {
        let mut a = Algo::new();
        a.set_as_occt(self.as_occt);
        a.add(&self.shape, 0);
        a.set_projector(self.proj.clone());
        a.update()?;
        a.hide()?;
        self.algo = Some(a);
        Ok(())
    }

    /// GetCompoundOf3dEdges(type, visible, In3d). None when there are none.
    pub fn compound_of_3d_edges(&mut self, typ: TypeOfResultingEdge, visible: bool, in_3d: bool) -> Result<Option<Shape>> {
        let a = self.algo.as_mut().ok_or(Error::NotDone("HLRAppli_ReflectLines: Perform"))?;
        let c = compound_of_edges(a, None, typ, visible, in_3d)?;
        if let Some(c) = &c {
            same_parameter_shape(c, precision::p_confusion(), false)?;
        }
        Ok(c)
    }

    /// GetResult(): the outlines that are seen.
    pub fn result(&mut self) -> Result<Option<Shape>> {
        self.compound_of_3d_edges(TypeOfResultingEdge::OutLine, true, true)
    }
}
