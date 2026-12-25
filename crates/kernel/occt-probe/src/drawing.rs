// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Drawings with hidden lines.

use crate::shapes::origin;
use crate::Outcome;
use occt_gp::{Ax2, Dir};
use occt_hlr::hlralgo::Projector;
use occt_hlr::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge as Kind};
use occt_topo::Shape;

/// How long the lines of a drawing are that one sees and that are hidden, looked at from `towards`.
pub fn lengths(s: Shape, towards: Dir) -> Outcome<(f64, f64)> {
    let mut algorithm = Algo::new();
    algorithm.add(&s, 0);
    algorithm.set_projector(Projector::from_ax2(&Ax2::from_pnt_dir(origin(), towards)));
    algorithm.update()?;
    algorithm.hide()?;
    Ok((length(&mut algorithm, true)?, length(&mut algorithm, false)?))
}

/// The length of the sharp edges and outlines that are `visible`, or that are not.
fn length(algorithm: &mut Algo, visible: bool) -> Outcome<f64> {
    let mut sum = 0.0;
    for kind in [Kind::Sharp, Kind::OutLine] {
        if let Some(lines) = compound_of_edges(algorithm, None, kind, visible, false)? {
            occt_brepbuilder2::brep_lib::build_curves3d(&lines, 1e-5, occt_geom::Shape::C1, 14, 0)?;
            sum += occt_gprop::brep_gprop::linear_properties(&lines, false)?.mass();
        }
    }
    Ok(sum)
}
