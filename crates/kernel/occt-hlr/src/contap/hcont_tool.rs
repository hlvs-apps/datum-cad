// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `Contap_HContTool.{hxx,cxx}`: where a surface is sampled for the mean length of its normal. The counts per
//! direction and the questions about arcs are those of Adaptor3d_HSurfaceTool and IntPatch_HInterTool.

use crate::brep_top_adaptor::finite_bounds;
use occt_intss::Result;
use occt_geom::SurfaceType;
use occt_intss::adaptor::hsurface_tool::{nb_samples_u, nb_samples_v};
use occt_intss::adaptor::Surface;
pub use occt_intss::intpatch::hinter_tool::{nb_samples_on_arc, project};

/// NbSamplePoints(S) and SamplePoint(S, Index) for every index.
pub fn sample_points(s: &Surface) -> Result<Vec<(f64, f64)>> {
    let (uinf, usup, vinf, vsup) = finite_bounds(s);
    if s.get_type()? == SurfaceType::BSplineSurface {
        let nb_int_u = nb_samples_u(s)? / 3;
        let nb_int_v = nb_samples_v(s)? / 3;
        if nb_int_u * nb_int_v > 5 {
            return Ok((0..nb_int_u * nb_int_v)
                .map(|i| {
                    let ind_u = i / nb_int_u;
                    let ind_v = i - ind_u * nb_int_u;
                    (
                        uinf + ((usup - uinf) / (nb_int_u + 1) as f64) * (ind_u + 1) as f64,
                        vinf + ((vsup - vinf) / (nb_int_v + 2) as f64) * (ind_v + 1) as f64,
                    )
                })
                .collect());
        }
    }
    Ok(vec![
        (0.75 * uinf + 0.25 * usup, 0.75 * vinf + 0.25 * vsup),
        (0.75 * uinf + 0.25 * usup, 0.25 * vinf + 0.75 * vsup),
        (0.25 * uinf + 0.75 * usup, 0.75 * vinf + 0.25 * vsup),
        (0.25 * uinf + 0.75 * usup, 0.25 * vinf + 0.75 * vsup),
        (0.5 * (uinf + usup), 0.5 * (vinf + vsup)),
    ])
}
