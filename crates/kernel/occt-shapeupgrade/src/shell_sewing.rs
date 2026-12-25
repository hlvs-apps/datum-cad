// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_ShellSewing: sews the faces of each shell, and turns the solids that came out inside out.

use occt_classify::brep_class3d::SolidClassifier;
use occt_sewing::sewing::Sewing;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeTolerance;
use occt_shapeanalysis::shape_build::ShapeBuildReShape;
use occt_topo::State;

use crate::Result;

/// ApplySewing: the shape with its shells sewn; None when no shell could be sewn. A tolerance of 0 or less asks for the
/// mean tolerance of the shape.
pub fn apply_sewing(s: &Shape, tol: f64) -> Result<Option<Shape>> {
    if s.is_null() {
        return Ok(Some(s.clone()));
    }
    let tol = if tol <= 0. { ShapeTolerance::new().tolerance(s, 0, ShapeEnum::Shape)? } else { tol };
    let mut shells = IndexedMapOfShape::new();
    for x in Explorer::find(s, ShapeEnum::Shell) {
        shells.add(&x);
    }
    let mut reshape = ShapeBuildReShape::new();
    let mut nb = 0;
    for shell in shells.iter() {
        let mut sewing = Sewing::new(tol, true, true, true, false);
        for f in Explorer::find(shell, ShapeEnum::Face) {
            sewing.add(&f)?;
        }
        sewing.perform()?;
        let new = sewing.sewed_shape();
        if !new.is_null() {
            reshape.replace(shell, new);
            nb += 1;
        }
    }
    if nb == 0 {
        return Ok(None);
    }
    let mut res = reshape.apply_buildmode(s, ShapeEnum::Face, 2);
    reshape.clear();
    let mut turned = false;
    for x in Explorer::find(s, ShapeEnum::Solid) {
        let mut c = SolidClassifier::new(&x)?;
        c.perform_infinite_point()?;
        if c.state() == State::In {
            reshape.replace(&x, &x.reversed());
            turned = true;
        }
    }
    if turned {
        res = reshape.apply_buildmode(&res, ShapeEnum::Shell, 2);
    }
    Ok(Some(res))
}
