// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! On which side of its border a face at a pole lies. Not a part of OCCT.
//!
//! Where a border goes through a pole or round it, both sides of it are faces. The healing of OCCT takes the nearer one and
//! turns the other faces until they fit, whatever the file says of them: a ball without its cap comes back as the cap. So the
//! body that it makes is compared with the file. If one with some of these faces on the other side fits the file better, the item is
//! translated and healed once more, and these faces are put where the file says.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use crate::entities::step_shape::FaceSurface;
use crate::entities::Ref;
use crate::step_data::StepModel;
use crate::transfer::Sides;
use occt_check::Analyzer;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Curve, GeomSurface, Surface};
use occt_gp::{Pnt, Vec3};
use occt_gprop::{surface_properties, volume_properties};
use occt_shapeanalysis::prelude::{as_e, as_f, as_v, as_w, point_of, surface_of, WireData};
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisEdge, ShapeAnalysisSurface};
use occt_shapefix::has_poles;
use occt_topo::brep::tool as bt;
use occt_topo::{Explorer, Face, IndexedDataMapOfShape, Orientation, Shape, ShapeEnum};

/// Of more surfaces than this it is not asked, one by one, which half of a turned curve they mean.
const MOST_SURFACES: usize = 8;

fn faces_of(shape: &Shape) -> Vec<Face> {
    Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shape).map(|f| as_f(&f)).collect()
}

/// A shell as it was translated, or a face that is in none.
pub(super) struct Told {
    /// The number of its solid, if it has one.
    solid: Option<usize>,
    is_cavity: bool,
    /// Its faces, and whether they lie on both sides of a pole by the curves on the surface in the file.
    faces: Vec<(Face, bool)>,
}

/// The shells of a shape that is not healed yet: the healing gives the edges other curves on the surface.
pub(super) fn shells_of(shape: &Shape, precision: f64) -> Vec<Told> {
    let faces_of = |shape: &Shape| {
        let with_side = |f: Face| {
            let is_turned = surface_of(&f).is_some_and(|s| matches!(*s, Surface::Revolution(_)));
            let is_behind = is_turned && outline_of(&f).is_some_and(|o| o.is_closed && goes_behind_pole(&f, &o, precision));
            (f, is_behind)
        };
        faces_of(shape).into_iter().map(with_side).collect()
    };
    let mut all = Vec::new();
    for (i, solid) in Explorer::new(shape, ShapeEnum::Solid, ShapeEnum::Shape).enumerate() {
        let shells = Explorer::new(&solid, ShapeEnum::Shell, ShapeEnum::Shape).enumerate();
        all.extend(shells.map(|(k, shell)| Told { solid: Some(i), is_cavity: k > 0, faces: faces_of(&shell) }));
    }
    let free = |shape: &Shape| Told { solid: None, is_cavity: false, faces: faces_of(shape) };
    all.extend(Explorer::new(shape, ShapeEnum::Shell, ShapeEnum::Solid).map(|s| free(&s)));
    all.extend(Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shell).map(|f| free(&f)));
    all
}

/// How far a border goes along each of its curves in space: forward and back again is 0.
fn along_curves<'a>(faces: impl IntoIterator<Item = &'a Face>) -> BTreeMap<*const Curve, f64> {
    let mut all = BTreeMap::new();
    for face in faces {
        for e in Explorer::new(&face.oriented(Orientation::Forward), ShapeEnum::Edge, ShapeEnum::Shape) {
            let (Some(curve), _, first, last) = bt::curve(&as_e(&e)) else { continue };
            let by = if e.orientation() == Orientation::Reversed { first - last } else { last - first };
            *all.entry(Arc::as_ptr(&curve)).or_default() += by;
        }
    }
    all
}

/// How a face came out of the healing.
struct Look {
    /// One of `Sides::faces`.
    number: Option<usize>,
    /// It is seen from the other side than in the file.
    is_turned: bool,
    /// Its border goes the other way through space than in the file.
    is_border_turned: bool,
    /// It is a whole surface, and has no border but seams.
    is_whole: bool,
}

/// The healed body beside the file.
pub(super) struct Judged {
    /// The faces of each shell, and whether the shell is a cavity.
    shells: Vec<(bool, Vec<Look>)>,
    /// Which of `Sides::faces` are at a pole or go round it.
    at_pole: Vec<bool>,
    is_half_unknown: Vec<bool>,
    /// Those of `Sides::faces` that are no faces any more.
    broken: BTreeSet<usize>,
    /// What came out is no body.
    is_none: bool,
}

/// Flags of a file that are wrong all at once: that of every face, that of every bound.
type AllTurned = (bool, bool);

const PATTERNS: [AllTurned; 4] = [(false, false), (true, true), (true, false), (false, true)];

impl Judged {
    /// Compares `body`, which came of `told`, with the file. `modified`: what became of the parts. `None`: there is nothing to ask.
    pub fn new(body: &Shape, told: &[Told], modified: &IndexedDataMapOfShape<Shape>, sides: &Sides, precision: f64) -> Option<Self> {
        let at_pole: Vec<bool> = sides.faces.iter().map(|f| surface_of(&f.face).is_some_and(|s| has_poles(&s, precision))).collect();
        let is_half_unknown: Vec<bool> = sides.faces.iter().map(|f| f.is_half_unknown).collect();
        let is_asked: Vec<bool> = at_pole.iter().zip(&is_half_unknown).map(|(a, b)| *a || *b).collect();
        if !is_asked.contains(&true) {
            return None;
        }
        let mut numbers = IndexedDataMapOfShape::new();
        for (i, f) in sides.faces.iter().enumerate() {
            numbers.add(&f.face, i);
        }

        let solids: Vec<Shape> = Explorer::new(body, ShapeEnum::Solid, ShapeEnum::Shape).collect();
        let nb_solids = told.iter().filter_map(|t| t.solid).max().map_or(0, |last| last + 1);
        let map_of_faces = |s: &Shape| {
            let mut map = IndexedDataMapOfShape::new();
            faces_of(s).into_iter().for_each(|f| {
                map.add(&f, f.clone());
            });
            map
        };
        let is_none = solids.len() != nb_solids;
        // Solids that share a face see it from different sides.
        let all = map_of_faces(body);
        let of_solids: Vec<_> = if is_none { Vec::new() } else { solids.iter().map(map_of_faces).collect() };

        let mut judged = Self { shells: Vec::new(), at_pole, is_half_unknown, broken: BTreeSet::new(), is_none };
        for shell in told {
            if !shell.faces.iter().any(|(f, _)| numbers.seek(f).is_some_and(|&i| is_asked[i])) {
                continue;
            }
            let now = shell.solid.and_then(|i| of_solids.get(i)).unwrap_or(&all);
            let mut looks = Vec::new();
            for (before, is_behind) in &shell.faces {
                let number = numbers.seek(before).copied();
                let may_go_behind = *is_behind && !number.is_some_and(|i| sides.faces[i].is_whole);
                let made = modified.seek(before).map_or_else(|| vec![before.clone()], faces_of);
                let after: Vec<Face> = made.iter().filter_map(|f| now.seek(f)).cloned().collect();
                if after.is_empty() {
                    judged.broken.extend(number);
                    continue;
                }
                let is_turned = after[0].orientation() != before.orientation();
                let (was, is) = (along_curves([before]), along_curves(&after));
                let same: f64 = was.iter().filter_map(|(curve, by)| Some(by * is.get(curve)?)).sum();
                if std::env::var("DBGS").is_ok() && number.is_some() { for f in [&before.clone(), &after[0]] { eprint!("     {:?}:", f.orientation()); for w in Explorer::new(&f.oriented(Orientation::Forward), ShapeEnum::Wire, ShapeEnum::Shape) { eprint!(" [{:?}", w.orientation()); let data = WireData::from_wire(&as_w(&w), true, true).0; for i in 1..=data.nb_edges() { let e = data.edge(i); if let (Some(c), a, b) = ShapeAnalysisEdge::new().pcurve_face(&e, f, true) { let (p, m, q) = (c.value(a).unwrap(), c.value(0.5*(a+b)).unwrap(), c.value(b).unwrap()); eprint!(" {}{:?}({:.4},{:.4} {:.4},{:.4} {:.4},{:.4})", if bt::degenerated(&e) {"deg "} else {""}, e.orientation(), p.x(), p.y(), m.x(), m.y(), q.x(), q.y()); } } eprint!("]"); } eprintln!(); } eprintln!("  {number:?} {} was {was:?} is {is:?}", surface_of(before).map(|s| format!("{:?}", *s).chars().take(30).collect::<String>()).unwrap_or_default()); }
                // Beside what the file says, not what was made of it.
                let is_one_of = |all: &BTreeSet<Ref<FaceSurface>>| number.is_some_and(|i| all.contains(&sides.faces[i].entity));
                looks.push(Look {
                    number,
                    is_turned: is_turned != is_one_of(&sides.turned),
                    is_border_turned: (is_turned != (same < 0.)) != is_one_of(&sides.with_turned_border),
                    is_whole: was.values().all(|by| by.abs() < LITTLE),
                });
                if let Some(i) = number.filter(|&i| judged.at_pole[i] && !after.iter().all(|f| is_sound(f, may_go_behind, precision))) {
                    judged.broken.insert(i);
                }
            }
            judged.shells.push((shell.is_cavity, looks));
        }
        // A face that is alone may be a whole surface that lies on itself, which fits to every flag.
        let is_alone = judged.shells.iter().any(|(_, faces)| faces.len() == 1);
        let is_doubtful = is_alone || !judged.is_as_told() || !sides.by_sectors.is_empty();
        judged.is_none |= is_doubtful && nb_solids > 0 && !has_inside(body);
        if std::env::var("DBGS").is_ok() {
            eprintln!("judged none {} broken {:?} poles {:?} halves {:?} cost {:?} v {}", judged.is_none, judged.broken, judged.at_pole, judged.is_half_unknown, judged.cost(), volume_properties(body, false, false).map(|v| v.mass()).unwrap_or(-0.123));
            for (c, l) in &judged.shells {
                eprintln!("   cavity {c} {:?}", l.iter().map(|l| (l.number, l.is_turned, l.is_border_turned)).collect::<Vec<_>>());
            }
            eprintln!("   sectors {:?} turned {:?}", sides.by_sectors, (&sides.turned, &sides.with_turned_border));
        }
        Some(judged)
    }

    pub fn is_as_told(&self) -> bool {
        !self.is_none && self.broken.is_empty() && self.nb_wrong() == 0
    }

    /// Bodies are first of all sound, and then need as few wrong flags as possible.
    pub fn cost(&self) -> (bool, usize) {
        (self.is_none || !self.broken.is_empty(), self.nb_wrong())
    }

    /// How many flags of the file have to be wrong if this is the body.
    fn nb_wrong(&self) -> usize {
        self.shells.iter().map(|(is_cavity, faces)| PATTERNS.map(|p| self.nb_wrong_in(faces, p, price(p, *is_cavity))).into_iter().min().unwrap_or(0)).sum()
    }

    fn is_wrong(&self, face: &Look, all_turned: AllTurned) -> (bool, bool) {
        let means_nothing = face.number.is_some_and(|i| self.is_half_unknown[i]);
        (face.is_turned != all_turned.0 && !means_nothing, face.is_border_turned != all_turned.1 && !face.is_whole)
    }

    fn nb_wrong_in(&self, faces: &[Look], all_turned: AllTurned, price: usize) -> usize {
        faces.iter().map(|f| self.is_wrong(f, all_turned)).map(|(a, b)| usize::from(a) + usize::from(b)).sum::<usize>() + price
    }

    /// The faces of a shell that lie on the other side in the body for which the fewest flags are wrong. None, if that is this one.
    ///
    /// If the face goes to the other side of its border, all other faces have to be turned to fit again, or it has to be turned itself.
    /// So of a face at a pole only the flag of its border counts.
    fn on_other_side<'a>(&self, is_cavity: bool, faces: &'a [Look]) -> Vec<(usize, &'a Look)> {
        let mut least = PATTERNS.map(|p| self.nb_wrong_in(faces, p, price(p, is_cavity))).into_iter().min().unwrap_or(0);
        let mut best = Vec::new();
        for all_turned in PATTERNS {
            let (mut nb, mut moved) = (if all_turned.0 == all_turned.1 { 0 } else { price(all_turned, is_cavity) }, Vec::new());
            for face in faces {
                let (is_face_wrong, is_border_wrong) = self.is_wrong(face, all_turned);
                nb += usize::from(is_border_wrong);
                match face.number.filter(|&i| self.at_pole[i] && !self.is_half_unknown[i]) {
                    Some(i) if is_face_wrong => moved.push((i, face)),
                    Some(_) => {}
                    None => nb += usize::from(is_face_wrong),
                }
            }
            if nb < least && !moved.is_empty() {
                (least, best) = (nb, moved);
            }
        }
        best
    }

    /// Other bodies that the file may mean, the likeliest first.
    pub fn others(&self, model: &StepModel, sides: &Sides) -> Vec<Sides> {
        let entity = |i: usize| sides.faces[i].entity;
        let is_bad = |i: usize| self.broken.contains(&i) || (self.is_none && self.at_pole[i]);
        let mut by_sectors: BTreeSet<Ref<FaceSurface>> = (0..sides.faces.len()).filter(|&i| is_bad(i)).map(entity).collect();
        let mut with_turned_border = BTreeSet::new();
        for (is_cavity, faces) in &self.shells {
            for (i, face) in self.on_other_side(*is_cavity, faces) {
                by_sectors.insert(entity(i));
                // It is on the side that the file says, and has to go to the other one.
                if face.is_turned == face.is_border_turned && !face.is_whole {
                    with_turned_border.insert(entity(i));
                }
            }
        }
        let halves: Vec<usize> = (0..sides.faces.len()).filter(|&i| self.is_half_unknown[i]).collect();
        by_sectors.extend(halves.iter().map(|&i| entity(i)));
        if by_sectors.is_empty() {
            return Vec::new();
        }
        // All faces on one surface mean the same half of its curve, and a program that writes files always means the same one.
        let surface = |i: usize| model[entity(i)].face_geometry;
        let surfaces: BTreeSet<_> = halves.iter().filter_map(|&i| surface(i)).collect();
        let mut other_halves = vec![Vec::new()];
        if surfaces.len() > 1 {
            other_halves.push(halves.clone());
        }
        other_halves.extend(surfaces.into_iter().take(MOST_SURFACES).map(|s| halves.iter().copied().filter(|&i| surface(i) == Some(s)).collect()));
        let with_halves = |other: Vec<usize>| {
            let turned = other.into_iter().map(entity).collect();
            Sides { turned, with_turned_border: with_turned_border.clone(), by_sectors: by_sectors.clone(), faces: Vec::new() }
        };
        other_halves.into_iter().map(with_halves).collect()
    }
}

/// How many wrong flags it is if all are: more than one, so that it does not count for less than a single mistake. Many programs
/// turn cavities the other way.
fn price(all_turned: AllTurned, is_cavity: bool) -> usize {
    if is_cavity || all_turned == (false, false) { 0 } else { 2 }
}

/// Whether a face at a pole is one: its wires close on the surface and do not cross, and it does not go on behind the pole, unless
/// it `may_go_behind`.
fn is_sound(face: &Face, may_go_behind: bool, precision: f64) -> bool {
    let is_degenerated = |e: Shape| bt::degenerated(&as_e(&e));
    let goes_to_pole = Explorer::new(face, ShapeEnum::Edge, ShapeEnum::Shape).any(is_degenerated);
    let is_valid = || Analyzer::new(face, true).and_then(|a| a.is_valid_shape()).unwrap_or(false);
    let is_on_one_side = |outline: &Outline| may_go_behind || !goes_behind_pole(face, outline, precision);
    if std::env::var("DBGS").is_ok() { eprintln!("closed {:?} behind {:?} valid {}", outline_of(face).map(|o| o.is_closed), outline_of(face).map(|o| goes_behind_pole(face, &o, precision)), is_valid()); }
    outline_of(face).is_some_and(|o| o.is_closed && is_on_one_side(&o)) && (!goes_to_pole || is_valid())
}

/// How the wires of a face lie on its surface.
struct Outline {
    /// Each wire ends where it began, no edge begins on another side of the surface than the one before it ends, and the face is
    /// on the left.
    is_closed: bool,
    /// From where to where the face goes along `v`.
    low: f64,
    high: f64,
}

/// `None`: an edge has no curve on the surface.
fn outline_of(face: &Face) -> Option<Outline> {
    let (u1, u2, v1, v2) = surface_of(face)?.bounds();
    let mut outline = Outline { is_closed: true, low: f64::INFINITY, high: f64::NEG_INFINITY };
    let mut area = 0.;
    for wire in Explorer::new(&face.oriented(Orientation::Forward), ShapeEnum::Wire, ShapeEnum::Shape) {
        let data = WireData::from_wire(&as_w(&wire), true, true).0;
        let mut ends = Vec::new();
        for i in 1..=data.nb_edges() {
            const NB: u32 = 8;
            let (Some(c), first, last) = ShapeAnalysisEdge::new().pcurve_face(&data.edge(i), face, true) else { return None };
            let at = |k| c.value(first + (last - first) * f64::from(k) / f64::from(NB)).ok();
            let points = (0..=NB).map(at).collect::<Option<Vec<_>>>()?;
            area += points.windows(2).map(|p| 0.5 * (p[0].x() + p[1].x()) * (p[1].y() - p[0].y())).sum::<f64>();
            outline.low = points.iter().map(|p| p.y()).fold(outline.low, f64::min);
            outline.high = points.iter().map(|p| p.y()).fold(outline.high, f64::max);
            ends.push((points[0], points[NB as usize]));
        }
        let before = ends.iter().cycle().skip(ends.len().saturating_sub(1));
        outline.is_closed &= ends.iter().zip(before).all(|(e, b)| {
            (e.0.x() - b.1.x()).abs() < 0.05 * (u2 - u1) && (e.0.y() - b.1.y()).abs() < 0.05 * (v2 - v1)
        });
    }
    outline.is_closed &= area > -LITTLE;
    Some(outline)
}

/// What does not count among the parameters of a surface.
const LITTLE: f64 = 1e-3;

/// Whether a face lies on both sides of a pole between the borders of its surface.
fn goes_behind_pole(face: &Face, outline: &Outline, precision: f64) -> bool {
    let Some(surface) = surface_of(face).filter(|s| matches!(**s, Surface::Revolution(_))) else { return false };
    let mut surface = ShapeAnalysisSurface::new(surface);
    surface.count_inner_poles();
    let is_behind = |v: f64| outline.low < v - LITTLE && outline.high > v + LITTLE;
    (1..=surface.nb_singularities(precision)).any(|i| surface.singularity(i).is_some_and(|s| !s.6 && is_behind(s.2.y())))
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
        // A face whose wire goes to and fro has no area either.
        let size = corners.flatten().map(|p| p.distance(&origin)).fold(0., f64::max);
        let rough = faces.iter().try_fold((0., 0.), |sum: (f64, f64), f| {
            let (volume, area) = roughly(f, &origin)?;
            Some((sum.0 + volume, sum.1 + area))
        });
        // A flat or strange one is measured exactly, which takes long.
        let volume = match rough {
            Some((volume, area)) if volume.abs() > 0.01 * area.sqrt().max(0.01 * size).powi(3) => volume,
            _ => {
                let exact = (volume_properties(&shell, false, false), surface_properties(&shell, false));
                let (Ok(volume), Ok(area)) = exact else { return false };
                if volume.mass().abs() < 1e-9 * area.mass().sqrt().max(size).powi(3) {
                    return false;
                }
                volume.mass()
            }
        };
        all += volume;
    }
    all > 0.
}
