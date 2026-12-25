// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFilletAPI_MakeFillet2d: [`Builder`] with the interface of BRepBuilderAPI_MakeShape.

use crate::builder::Builder;
use crate::chfi2d::ConstructionError;
use crate::error::{Error, Result};
use occt_topo::topods::{Edge, Face};

/// BRepFilletAPI_MakeFillet2d. The functions of [`Builder`] are its own; `build` then takes the result.
///
/// Unlike [`Builder::new`], it does not give the edges of the face the 3D curves they may lack.
#[derive(Clone, Debug, Default)]
pub struct MakeFillet2d {
    builder: Builder,
    shape: Option<Face>,
}

impl std::ops::Deref for MakeFillet2d {
    type Target = Builder;
    fn deref(&self) -> &Builder {
        &self.builder
    }
}
impl std::ops::DerefMut for MakeFillet2d {
    fn deref_mut(&mut self) -> &mut Builder {
        &mut self.builder
    }
}

impl MakeFillet2d {
    /// BRepFilletAPI_MakeFillet2d(F)
    pub fn new(f: &Face) -> Result<MakeFillet2d> {
        let mut m = MakeFillet2d::default();
        m.init(f)?;
        Ok(m)
    }
    /// Build(): done when the last fillet or chamfer was.
    pub fn build(&mut self) {
        self.shape = (self.status() == ConstructionError::IsDone).then(|| self.result());
    }
    pub fn is_done(&self) -> bool {
        self.shape.is_some()
    }
    /// Shape(), which builds first when that has not been done.
    pub fn shape(&mut self) -> Result<&Face> {
        if self.shape.is_none() {
            self.build();
        }
        self.shape.as_ref().ok_or(Error::NotDone("BRep_API: command not done"))
    }
    /// Modified(E): what is left of the edge.
    pub fn modified(&self, e: &Edge) -> Result<&Edge> {
        self.descendant_edge(e)
    }
    /// NbCurves()
    pub fn nb_curves(&self) -> usize {
        self.fillet_edges().len() + self.chamfer_edges().len()
    }
    /// NewEdges(I): the fillets and then the chamfers, from 1.
    pub fn new_edge(&self, i: usize) -> Result<&Edge> {
        self.fillet_edges()
            .iter()
            .chain(self.chamfer_edges())
            .nth(i.wrapping_sub(1))
            .ok_or(Error::OutOfRange("BRepFilletAPI_MakeFillet2d::NewEdges"))
    }
}
