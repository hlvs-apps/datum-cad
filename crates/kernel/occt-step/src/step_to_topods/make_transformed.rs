// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_MakeTransformed`.

use occt_gp::{Trsf, TrsfForm};
use occt_topo::{Location, Shape};

/// `StepToTopoDS_MakeTransformed::Transform`. Whether there was anything to do.
pub fn transform(trsf: &Trsf, shape: &mut Shape) -> bool {
    if trsf.form() == TrsfForm::Identity {
        return false;
    }
    shape.move_(&Location::new(trsf));
    true
}
