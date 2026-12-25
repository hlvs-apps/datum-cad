// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `IntTools_TopolTool` (OCCT 8.0.2): an `Adaptor3d_TopolTool` whose sample points depend on the size of the surface
//! and on how much it bends. The sampling itself is `occt_intss::adaptor::topol_tool::TopolTool::adaptive`.

use occt_brepadaptor::SurfaceAdaptor;
use occt_intss::adaptor::topol_tool::TopolTool as BaseTopolTool;

use crate::error::Result;

pub struct TopolTool;

impl TopolTool {
    /// `IntTools_TopolTool(theSurface)`.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(surface: &SurfaceAdaptor) -> Result<BaseTopolTool<'_>> {
        Ok(BaseTopolTool::adaptive(surface)?)
    }
}
