// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Which flags of a file are taken for wrong, when it contradicts itself. Not a part of OCCT.
//!
//! OCCT turns faces and shells round until they fit together, whatever the file says of them. Where a border goes through a
//! pole that is not enough: the wrong side of it fits as well, if all the other faces are turned. So the body for which the
//! fewest flags of the file have to be wrong is looked for.

use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

use crate::entities::step_shape::Face as StepFace;
use crate::entities::{Any, Ref};
use crate::step_data::StepModel;
use crate::transfer::{Sides, UnsureFace};
use occt_check::Analyzer;
use occt_geom::HSurface;
use occt_gprop::{surface_properties, volume_properties};
use occt_shapeanalysis::prelude::{as_f, as_v, point_of, surface_of, tol_of};
use occt_shapeanalysis::shape_analysis::ShapeAnalysisSurface;
use occt_topo::{Explorer, Orientation, Shape, ShapeEnum};

/// Of more faces than this it is not asked, one by one, whether their flags are wrong.
const MOST_FACES: usize = 8;

/// More than any number of wrong flags.
const NO_BODY: usize = 1_000_000;

/// The surface of a face, which no two share, and on which side of it the material is.
type Side = (HSurface, Orientation);

fn sides(shape: &Shape) -> Vec<Side> {
    let faces = Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shape);
    faces.filter_map(|f| Some((surface_of(&as_f(&f))?, f.orientation()))).collect()
}

/// The faces of a shape, shell by shell. With each shell: whether it is a cavity.
pub(super) fn sides_of(shape: &Shape) -> Vec<(bool, Vec<Side>)> {
    let mut all = Vec::new();
    for solid in Explorer::new(shape, ShapeEnum::Solid, ShapeEnum::Shape) {
        let shells = Explorer::new(&solid, ShapeEnum::Shell, ShapeEnum::Shape);
        all.extend(shells.enumerate().map(|(i, shell)| (i > 0, sides(&shell))));
    }
    all
}

/// How many faces the healing turned. A whole cavity is not counted: many programs turn those the other way.
pub(super) fn nb_turned(told: &[(bool, Vec<Side>)], healed: &Shape) -> usize {
    let now: HashMap<_, _> = sides(healed).into_iter().map(|(s, o)| (Arc::as_ptr(&s), o)).collect();
    let of_shell = |(is_cavity, sides): &(bool, Vec<Side>)| {
        let nb = sides.iter().filter(|(s, o)| now.get(&Arc::as_ptr(s)).is_some_and(|n| n != o)).count();
        if *is_cavity { nb.min(sides.len() - nb) } else { nb }
    };
    told.iter().map(of_shell).sum()
}

/// Whether the surfaces look inward, or a shell has nothing inside: two halves of a ball that lie on each other are closed,
/// too.
fn is_inside_out(body: &Shape) -> bool {
    let volume = |s: &Shape| volume_properties(s, false, false).map_or(0., |p| p.mass());
    let is_flat = |s: Shape| surface_properties(&s, false).is_ok_and(|p| volume(&s).abs() < 1e-9 * p.mass().powf(1.5));
    volume(body) <= 0. || Explorer::new(body, ShapeEnum::Shell, ShapeEnum::Shape).any(is_flat)
}

/// How many flags have to be wrong for this body.
pub(super) fn cost(body: Option<&Shape>, nb_flags: usize) -> usize {
    let is_right = |s: &&Shape| {
        Explorer::new(s, ShapeEnum::Solid, ShapeEnum::Shape).more()
            && !is_inside_out(s)
            && Analyzer::new(s, true).and_then(|a| a.is_valid_shape()).unwrap_or(false)
    };
    if body.filter(is_right).is_some() { nb_flags } else { NO_BODY + nb_flags }
}

fn passes_pole(f: &UnsureFace, precision: f64) -> bool {
    let Some(surface) = surface_of(&f.face) else { return false };
    let mut surface = ShapeAnalysisSurface::new(surface);
    Explorer::new(&f.face, ShapeEnum::Vertex, ShapeEnum::Shape).any(|v| {
        let v = as_v(&v);
        let (Ok(p), Ok(tol)) = (point_of(&v), tol_of(&v)) else { return false };
        surface.degenerated_values(p, precision.max(tol)).is_some()
    })
}

/// The flags that may be wrong together, and how many that are.
pub(super) fn hypotheses(model: &StepModel, sides: &Sides, precision: f64) -> Vec<(BTreeSet<Ref<Any>>, usize)> {
    let mut all = Vec::new();
    // All faces on one surface mean the same half of its curve.
    let surface = |f: &UnsureFace| model[f.entity].face_geometry;
    let halves: Vec<_> = sides.unsure.iter().filter(|f| f.is_half_unknown).collect();
    let surfaces: BTreeSet<_> = halves.iter().filter_map(|f| surface(f)).collect();
    // A program that writes files always means the same one.
    if surfaces.len() > 1 {
        all.push((halves.iter().map(|f| f.entity.any()).collect(), 0));
    }
    for s in surfaces.into_iter().take(MOST_FACES) {
        all.push((halves.iter().filter(|f| surface(f) == Some(s)).map(|f| f.entity.any()).collect(), 0));
    }
    for f in sides.unsure.iter().filter(|f| passes_pole(f, precision)).take(MOST_FACES) {
        all.push((BTreeSet::from([f.entity.any()]), 1));
        let face: Ref<StepFace> = f.entity.into();
        if let [Some(bound)] = model[face].bounds[..] {
            all.push((BTreeSet::from([bound.any()]), 1));
        }
    }
    all
}
