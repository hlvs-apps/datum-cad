// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Which flags of a file are taken for wrong, when it contradicts itself. Not a part of OCCT.
//!
//! OCCT turns faces and shells round until they fit together, whatever the file says of them. Where a border goes through a
//! pole that is not enough: the wrong side of it fits as well, if all the other faces are turned. So the body for which the
//! fewest flags of the file have to be wrong is looked for.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::Arc;

use crate::entities::step_shape::Face as StepFace;
use crate::entities::{Any, Ref};
use crate::step_data::StepModel;
use crate::transfer::{Sides, UnsureFace};
use occt_check::Analyzer;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomSurface, Surface};
use occt_gp::{Pnt, Vec3};
use occt_gprop::{surface_properties, volume_properties};
use occt_shapeanalysis::prelude::{as_e, as_f, as_v, point_of, surface_of, tol_of};
use occt_shapeanalysis::shape_analysis::ShapeAnalysisSurface;
use occt_topo::brep::tool as bt;
use occt_topo::{Explorer, Face, Orientation, Shape, ShapeEnum};

/// Of more faces than this it is not asked, one by one, whether their flags are wrong.
const MOST_FACES: usize = 8;

/// More than any number of wrong flags.
const NO_BODY: usize = 1_000_000;

/// The surface of a face, which no two share. The healing may cut it.
fn surface_id(face: &Face) -> Option<*const Surface> {
    let surface = surface_of(face)?;
    Some(match &*surface {
        Surface::RectangularTrimmed(t) => Arc::as_ptr(t.basis_surface()),
        _ => Arc::as_ptr(&surface),
    })
}

/// The faces of a shape by their surfaces.
fn faces_of(shape: &Shape) -> Vec<(*const Surface, Face)> {
    let faces = Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shape).map(|f| as_f(&f));
    faces.filter_map(|f| Some((surface_id(&f)?, f))).collect()
}

/// A shell as it was translated: whether it is a cavity, and its faces.
pub(super) type Told = (bool, Vec<(*const Surface, Face)>);

/// The shells of the solids of a shape.
pub(super) fn shells_of(shape: &Shape) -> Vec<Told> {
    let mut all = Vec::new();
    for solid in Explorer::new(shape, ShapeEnum::Solid, ShapeEnum::Shape) {
        let shells = Explorer::new(&solid, ShapeEnum::Shell, ShapeEnum::Shape);
        all.extend(shells.enumerate().map(|(i, shell)| (i > 0, faces_of(&shell))));
    }
    all
}

/// Places and weights of the Gauss rule for five points between 0 and 1.
const GAUSS: [(f64, f64); 5] = [
    (0.046910077030668, 0.118463442528095),
    (0.230765344947158, 0.239314335249683),
    (0.5, 0.284444444444444),
    (0.769234655052842, 0.239314335249683),
    (0.953089922969332, 0.118463442528095),
];

/// Places and weights between `a` and `b`, cut in `nb` pieces.
fn places(a: f64, b: f64, nb: usize) -> impl Iterator<Item = (f64, f64)> {
    let piece = (b - a) / nb as f64;
    (0..nb).flat_map(move |i| GAUSS.map(|(x, w)| (a + piece * (i as f64 + x), w * piece)))
}

/// The volume between a face and `origin` and the area of the face, to a few hundredths.
fn roughly(face: &Face, origin: &Pnt) -> Option<(f64, f64)> {
    let surface = surface_of(face)?;
    let (u1, u2, _, _) = surface.bounds();
    let side = if face.orientation() == Orientation::Reversed { -1. } else { 1. };
    let face = as_f(&face.oriented(Orientation::Forward));
    let (mut start, mut volume, mut area) = (None, 0., 0.);
    for e in Explorer::new(&face, ShapeEnum::Edge, ShapeEnum::Shape) {
        let edge = as_e(&e);
        let (c, a, b, _) = bt::curve_on_surface(&edge, &face);
        let c = c?;
        let way = if edge.orientation() == Orientation::Reversed { -1. } else { 1. };
        for (t, w) in places(a, b, 2) {
            let at = c.d1(t).ok()?;
            let dv = way * w * at.d1.y();
            if dv == 0. {
                continue;
            }
            let start = *start.get_or_insert(at.p.x());
            let nb = (4. * (at.p.x() - start).abs() / (u2 - u1)).ceil().clamp(1., 8.);
            for (u, w) in places(start, at.p.x(), nb as usize) {
                let s = surface.d1(u, at.p.y()).ok()?;
                let normal = s.d1u.crossed(&s.d1v);
                volume += w * dv * Vec3::from_points(origin, &s.p).dot(&normal) / 3.;
                area += w * dv * normal.magnitude();
            }
        }
    }
    Some((side * volume, area.abs()))
}

/// Whether the shells have something inside. Not if the surfaces look inward, and not if two halves of a ball lie on each
/// other, which are closed, too.
fn has_inside(body: &Shape) -> bool {
    let mut all = 0.;
    for shell in Explorer::new(body, ShapeEnum::Shell, ShapeEnum::Shape) {
        let faces: Vec<Face> = Explorer::new(&shell, ShapeEnum::Face, ShapeEnum::Shape).map(|f| as_f(&f)).collect();
        let mut corners = Explorer::new(&shell, ShapeEnum::Vertex, ShapeEnum::Shape).map(|v| point_of(&as_v(&v)));
        let Some(Ok(origin)) = corners.next() else { return false };
        let rough = faces.iter().try_fold((0., 0.), |sum: (f64, f64), f| {
            let (volume, area) = roughly(f, &origin)?;
            Some((sum.0 + volume, sum.1 + area))
        });
        // A flat or strange one is measured exactly, which takes long.
        let volume = match rough {
            Some((volume, area)) if volume.abs() > 0.01 * area.powf(1.5) => volume,
            _ => {
                let exact = (volume_properties(&shell, false, false), surface_properties(&shell, false));
                let (Ok(volume), Ok(area)) = exact else { return false };
                if volume.mass().abs() < 1e-9 * area.mass().powf(1.5) {
                    return false;
                }
                volume.mass()
            }
        };
        all += volume;
    }
    all > 0.
}

/// Whether each wire of a face ends on the surface where it began.
fn closes(face: &Face) -> bool {
    let mut wires = Explorer::new(&face.oriented(Orientation::Forward), ShapeEnum::Wire, ShapeEnum::Shape);
    wires.all(|wire| {
        let (mut du, mut dv) = (0., 0.);
        for e in Explorer::new(&wire, ShapeEnum::Edge, ShapeEnum::Shape) {
            let edge = as_e(&e);
            let way = if edge.orientation() == Orientation::Reversed { -1. } else { 1. };
            let (Some(c), a, b, _) = bt::curve_on_surface(&edge, face) else { return false };
            let (Ok(p), Ok(q)) = (c.value(a), c.value(b)) else { return false };
            (du, dv) = (du + way * (q.x() - p.x()), dv + way * (q.y() - p.y()));
        }
        du.abs() + dv.abs() < 1e-3
    })
}

/// How many flags of the file are wrong if this is the body: `nb_flags`, which were turned to get it, and those of the faces
/// that the healing turned. A whole cavity is not counted: many programs turn those the other way.
///
/// `is_first_look`: of the faces in question only their wires are looked at. All of `BRepCheck` takes as long as the healing.
pub(super) fn cost(body: Option<&Shape>, told: &[Told], sides: &Sides, precision: f64, nb_flags: usize, is_first_look: bool) -> usize {
    let nb_solids = told.iter().filter(|(is_cavity, _)| !is_cavity).count();
    let has_all = |s: &&Shape| Explorer::new(s, ShapeEnum::Solid, ShapeEnum::Shape).count() == nb_solids;
    let Some(body) = body.filter(has_all) else { return NO_BODY };
    let faces = faces_of(body);
    let now: HashMap<_, _> = faces.iter().cloned().collect();
    let mut nb = nb_flags;
    let mut same = HashSet::new();
    for (is_cavity, faces) in told {
        same.extend(faces.iter().map(|(s, _)| *s));
        let turned = faces.iter().filter(|(s, f)| now.get(s).is_some_and(|n| n.orientation() != f.orientation())).count();
        nb += if *is_cavity { turned.min(faces.len() - turned) } else { turned };
    }
    // The faces in question, and those that got another surface.
    let unsure = sides.unsure.iter().filter(|f| f.is_half_unknown || passes_pole(f, precision)).take(2 * MOST_FACES);
    let unsure = unsure.filter_map(|f| now.get(&surface_id(&f.face)?));
    let changed = faces.iter().filter(|(s, _)| !same.contains(s)).map(|(_, f)| f).take(2 * MOST_FACES);
    let is_valid = |f: &Face| {
        if is_first_look { closes(f) } else { Analyzer::new(f, true).and_then(|a| a.is_valid_shape()).unwrap_or(false) }
    };
    if unsure.chain(changed).all(is_valid) && has_inside(body) { nb } else { NO_BODY + nb }
}

fn passes_pole(f: &UnsureFace, precision: f64) -> bool {
    let Some(surface) = surface_of(&f.face) else { return false };
    let Ok(mut surface) = ShapeAnalysisSurface::new(surface) else { return false };
    Explorer::new(&f.face, ShapeEnum::Vertex, ShapeEnum::Shape).any(|v| {
        let v = as_v(&v);
        let (Ok(p), Ok(tol)) = (point_of(&v), tol_of(&v)) else { return false };
        surface.degenerated_values(p, precision.max(tol)).is_ok_and(|found| found.is_some())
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
