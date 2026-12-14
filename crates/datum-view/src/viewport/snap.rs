//! The point one would measure from at a position of the view, as Rhino's object snaps find it.
//!
//! ```text
//! edges, circle middles, cut outlines near the pointer
//!   ─► the points they offer (end, mid, foot of a perpendicular, …)   exact.rs: where exactly
//!   ─► the nearest one that is in sight; of those equally near the one with the higher rank
//!   ─► else the edge itself, else the face or cut surface, else the construction plane
//! ```
//!
//! Nothing is remembered from one place of the pointer to the next, so nothing sticks. The
//! polylines and triangles only say what is near; the point itself is exact, or comes with the
//! question ([`Find`]) the kernel has to answer.

use datum_view_proto::{
    Curve, PointOn, PointRule, Scene, SectionPlane, SnapKind, Surface as Shape, Target,
};

use super::border::{self, Place, DRAWN};
use super::camera::Ray;
use super::exact::{self, Circle, Solved};
use super::math::*;
use super::pick::{nearest_on, Picker, Surface, EDGE_LIFT};
use super::plane::{spacing, stepped, Plane, FAR};
use super::section::CutLine;

/// How near (in points) the pointer must be to a point, and to an edge, to take it.
pub const POINT_REACH: f64 = 10.0;
const EDGE_REACH: f64 = 7.0;
/// Tangent borders are rarely what one wants to measure, and fillets have two close ones.
const SMOOTH_REACH: f64 = 3.0;

/// Points that differ by less than this in their distance to the pointer are equally near, and
/// the order of the kinds decides.
const TIE: f64 = 3.0;

/// A finger covers more than it points at.
const FINGER: f64 = 1.8;

/// So many pieces of edges, the nearest to the viewer, are tried against each other.
const MOST_CROSSING: usize = 48;

/// With more pieces than this around the pointer most are behind something, and a look at what
/// is in front ([`Front`]) costs less than asking for each.
const CROWD: usize = 100;

/// With more than this of them in front, a field of threads seen from far away, only those right
/// under the pointer count.
const THRONG: usize = 400;

/// So many are looked at for one that is near enough and not too small.
const LOOKS_PER_PIECE: usize = 20;

/// So many points at most are looked at for being in sight. Where that is not enough, one could
/// not tell them apart on the screen either.
const MOST_LOOKS: usize = 200;

/// What is shorter than this on the screen, in points, is too small to mean it.
const TINY: f64 = 2.5;

/// Which snaps are on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snaps(u16);

impl Snaps {
    pub const NONE: Snaps = Snaps(0);

    pub fn of(kinds: &[SnapKind]) -> Snaps {
        kinds.iter().fold(Snaps::NONE, |s, k| s.with(*k, true))
    }

    pub fn has(self, kind: SnapKind) -> bool {
        self.0 & (1 << kind as u16) != 0
    }

    /// As it is remembered from one visit to the next.
    pub fn word(self) -> String {
        format!("s{}", self.0)
    }

    pub fn from_word(word: &str) -> Option<Snaps> {
        word.strip_prefix('s')?.parse().ok().map(Snaps)
    }

    pub fn with(self, kind: SnapKind, on: bool) -> Snaps {
        let bit = 1 << kind as u16;
        Snaps(if on { self.0 | bit } else { self.0 & !bit })
    }
}

/// A line the point has to lie on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    pub through: Vec3,
    /// Unit.
    pub dir: Vec3,
}

impl Line {
    /// The point of it level with `p`.
    pub fn foot(&self, p: Vec3) -> Vec3 {
        along(self.through, self.dir, dot(sub(p, self.through), self.dir))
    }
}

/// What is asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aim {
    pub snaps: Snaps,
    /// The point before this one: perpendiculars and tangents start there.
    pub from: Option<Vec3>,
    /// The user keeps a direction, or sets a height.
    pub line: Option<Line>,
    /// Points in empty space lie here.
    pub plane: Plane,
}

/// The keys that are held.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Keys {
    /// Along an axis from the point before.
    pub axis: bool,
    /// No snapping.
    pub free: bool,
    /// Through the model onto the construction plane.
    pub plane: bool,
    /// A finger, not a mouse.
    pub touch: bool,
}

/// How a point is found exactly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Find {
    On(PointOn),
    /// Where a line from `from` touches the circle.
    Tangent {
        circle: Circle,
        from: Vec3,
    },
}

/// What the pointer caught.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Caught {
    /// Exact, unless `asks`.
    pub at: Vec3,
    pub snap: SnapKind,
    /// What it lies on, or belongs to.
    pub face: Option<u32>,
    pub edge: Option<u32>,
    /// `None`: `at` stands for itself.
    pub find: Option<Find>,
    /// Only the kernel knows the exact place; `at` is from the mesh.
    pub asks: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spot {
    pub at: Vec3,
    pub caught: Caught,
    /// `at` is the point of this line level with what was caught.
    pub line: Option<Line>,
}

impl Spot {
    /// On a cut surface, which belongs to no face.
    pub fn is_cut(&self) -> bool {
        self.caught.snap == SnapKind::Cut
    }
}

/// What [`Picker::spot`] found.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Aimed {
    pub spot: Option<Spot>,
    /// The foot of the perpendicular on what is under the pointer, farther away than it snaps.
    pub foot: Option<Vec3>,
    /// Why there is no point where one should be.
    pub blind: Option<Blind>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Blind {
    /// The construction plane is seen as a line.
    Plane,
    /// The line to stay on is seen as a point.
    Line,
}

/// A point on offer.
#[derive(Clone, Copy)]
struct Offer {
    caught: Caught,
    /// From the pointer, on the screen.
    points: f64,
    /// Along the line of sight.
    t: f64,
}

/// A piece of an edge near the pointer, the part of it that is not cut away.
struct Near {
    edge: u32,
    a: Vec3,
    b: Vec3,
    /// Its point nearest to the pointer.
    at: Vec3,
    points: f64,
    t: f64,
}

/// A piece of the outline of a cut surface near the pointer.
struct NearCut {
    face: u32,
    a: Vec3,
    b: Vec3,
    at: Vec3,
    points: f64,
    t: f64,
}

/// Lower goes first among points equally near.
fn rank(kind: SnapKind) -> u8 {
    kind as u8
}

impl Picker<'_> {
    pub fn spot(&self, pos: [f64; 2], aim: &Aim, keys: Keys) -> Aimed {
        let ray = self.view.ray(pos, self.size);
        let line = match (aim.line, aim.from) {
            (Some(line), _) => Some(line),
            (None, Some(from)) if keys.axis => self.axis(pos, from, &aim.plane),
            _ => None,
        };
        if aim.line.is_none() && keys.axis && aim.from.is_some() && line.is_none() {
            return Aimed {
                blind: Some(Blind::Line),
                ..Aimed::default()
            };
        }
        let snaps = if keys.free { Snaps::NONE } else { aim.snaps };
        let grid = snaps
            .has(SnapKind::Grid)
            .then(|| spacing(self.view, self.size));
        let surface = self.surface(&ray);
        // On a given line the foot of a perpendicular says nothing.
        let from = aim.from.filter(|_| line.is_none());
        let reach = if keys.touch { FINGER } else { 1.0 };
        let mut search = Search {
            picker: self,
            pos,
            ray: &ray,
            surface,
            snaps,
            from,
            reach,
            offers: Vec::new(),
            foot: None,
            front: None,
        };
        let caught = search.run();
        let foot = search.foot.map(|f| f.1);

        if let Some(line) = line {
            // Of a whole face only one square to the line is at one height.
            let face = || {
                let s = surface.filter(|s| !s.cut && !keys.free)?;
                match &self.model.scene.faces.get(s.face as usize)?.surface {
                    Shape::Plane { normal, .. } if dot(*normal, line.dir).abs() > 1.0 - 1e-9 => {
                        self.on_surface(&ray, &s)
                    }
                    _ => None,
                }
            };
            let caught = caught.or_else(face).or_else(|| {
                let mut at = self.beside(pos, &line)?;
                if let Some(step) = grid {
                    let far = dot(sub(at, line.through), line.dir);
                    at = along(line.through, line.dir, stepped(far, step));
                }
                let snap = match grid {
                    Some(_) => SnapKind::Grid,
                    None => SnapKind::Free,
                };
                Some(Caught::free(at, snap))
            });
            return Aimed {
                spot: caught.map(|caught| Spot {
                    at: line.foot(caught.at),
                    caught,
                    line: Some(line),
                }),
                foot: None,
                blind: caught.is_none().then_some(Blind::Line),
            };
        }

        let on_plane = || {
            let p = aim.plane.meet(self.view, pos, self.size)?;
            Some(match grid {
                Some(step) => Caught::free(aim.plane.crossing(p, step), SnapKind::Grid),
                None => Caught::free(p, SnapKind::Free),
            })
        };
        let model = || {
            let s = surface.filter(|_| !keys.plane)?;
            let center = snaps
                .has(SnapKind::Center)
                .then(|| self.middle_of_wall(&ray, &s));
            center.flatten().or_else(|| self.on_surface(&ray, &s))
        };
        let caught = caught.or_else(model).or_else(on_plane);
        Aimed {
            spot: caught.map(|caught| Spot {
                at: caught.at,
                caught,
                line: None,
            }),
            foot,
            blind: (caught.is_none() && aim.plane.is_edge_on(self.view)).then_some(Blind::Plane),
        }
    }

    /// The line through `from` along the axis of the plane the pointer is nearest to.
    fn axis(&self, pos: [f64; 2], from: Vec3, plane: &Plane) -> Option<Line> {
        let lines = plane.axes().map(|dir| Line { through: from, dir });
        let far = |line: &Line| {
            let (o, d) = self.on_screen(line)?;
            let w = [pos[0] - o[0], pos[1] - o[1]];
            Some((w[0] * d[1] - w[1] * d[0]).abs())
        };
        lines
            .into_iter()
            .filter_map(|l| Some((far(&l)?, l)))
            .reduce(|a, b| if b.0 < a.0 { b } else { a })
            .map(|(_, l)| l)
    }

    /// A line on the screen: a point of it and its direction. `None` when it is seen end on.
    fn on_screen(&self, line: &Line) -> Option<([f64; 2], [f64; 2])> {
        let mm = self.view.mm_per_point(line.through, self.size);
        // A hundred points along it, were it seen square on.
        let next = along(line.through, line.dir, 100.0 * mm);
        let (a, b) = (
            self.view.project(line.through, self.size)?,
            self.view.project(next, self.size)?,
        );
        let d = [b[0] - a[0], b[1] - a[1]];
        let l = d[0].hypot(d[1]);
        (l > 5.0).then(|| (a, d.map(|x| x / l)))
    }

    /// The point of a line right beside the pointer.
    fn beside(&self, pos: [f64; 2], line: &Line) -> Option<Vec3> {
        let (o, d) = self.on_screen(line)?;
        let s = (pos[0] - o[0]) * d[0] + (pos[1] - o[1]) * d[1];
        let ray = self.view.ray([o[0] + s * d[0], o[1] + s * d[1]], self.size);
        // Where the line and the line of sight through it meet.
        let (w, across) = (sub(line.through, ray.origin), dot(line.dir, ray.dir));
        let det = 1.0 - across * across;
        if det < 1e-6 {
            return None;
        }
        let t = (across * dot(w, ray.dir) - dot(w, line.dir)) / det;
        let p = along(line.through, line.dir, t);
        // Towards where the line vanishes a point of the screen is a kilometre.
        let deep = self.view.depth(p);
        let wild = self.view.perspective && !(0.0..=FAR[1] * self.view.distance()).contains(&deep);
        (!wild).then_some(p)
    }

    /// The point of the face or cut surface exactly under the pointer.
    fn on_surface(&self, ray: &Ray, s: &Surface) -> Option<Caught> {
        let at = ray.at(s.t);
        if s.cut {
            return Some(Caught {
                at,
                snap: SnapKind::Cut,
                face: Some(s.face),
                edge: None,
                find: None,
                asks: false,
            });
        }
        let shape = &self.model.scene.faces.get(s.face as usize)?.surface;
        let mut near = at;
        let mut asks = false;
        if exact::has_formula(shape) {
            // Seen at a flat angle that may be a good way off, beyond the cut even.
            let kept = |p: &Vec3| self.shown.cut.is_none_or(|c| c.height(*p) <= DRAWN);
            near = exact::under(shape, ray.dir, at).filter(kept).unwrap_or(at);
            match border::place(self.model, s.face, near) {
                Place::Within => {}
                // A hole is larger than it is drawn.
                Place::Beside => near = border::nearest(self.model, s.face, at).unwrap_or(near),
                Place::Unsure => asks = true,
            }
        }
        let rule = PointOn {
            on: Target::Face { face: s.face },
            rule: PointRule::Nearest,
            near,
        };
        let c = self.caught(SnapKind::Face, Some(s.face), None, rule)?;
        Some(Caught {
            asks: c.asks || asks,
            ..c
        })
    }

    /// For a bore: the middle of its end that is nearest to where the pointer is on the wall.
    fn middle_of_wall(&self, ray: &Ray, s: &Surface) -> Option<Caught> {
        let scene = &self.model.scene;
        let (origin, axis) = match &scene.faces.get(s.face as usize)?.surface {
            Shape::Cylinder {
                origin,
                axis,
                internal: true,
                ..
            }
            | Shape::Cone {
                origin,
                axis,
                internal: true,
                ..
            } => (*origin, *axis),
            _ => return None,
        };
        if s.cut {
            return None;
        }
        let height = |p: Vec3| dot(sub(p, origin), axis);
        let mut ends: Vec<(Circle, Option<u32>)> = Vec::new();
        let mut round = 0.0_f64;
        for e in self.model.edges_of(s.face) {
            let Some(c) = exact::circle_of(scene, *e) else {
                continue;
            };
            let off = cross(sub(c.center, origin), axis);
            if length(cross(c.axis, axis)) > 1e-6 || length(off) > 1e-4 {
                continue;
            }
            let level = |o: &Circle| (height(o.center) - height(c.center)).abs() < 1e-6;
            // An end in several arcs counts as one.
            let around = ends
                .iter()
                .filter(|(o, _)| level(o))
                .fold(c.sweep(), |sum, (o, _)| sum + o.sweep());
            round = round.max(around);
            ends.push((c, Some(*e)));
        }
        // A rounded corner is no bore.
        if round < std::f64::consts::PI {
            return None;
        }
        if let Some(cut) = &self.shown.cut {
            let plane = cut.plane();
            ends.retain(|(c, _)| cut.height(c.center) <= cut.eps);
            let shape = &scene.faces[s.face as usize].surface;
            // Only if the bore is as long as that: its surface is endless.
            let mut outline = self.section.iter().flat_map(|s| &s.lines);
            if outline.any(|l| l.face == s.face) {
                ends.extend(exact::cut_circle(shape, &plane).map(|c| (c, None)));
            }
        }
        let here = height(ray.at(s.t));
        let far = |c: &Circle| (height(c.center) - here).abs();
        let (end, edge) = ends
            .into_iter()
            .reduce(|a, b| if far(&b.0) < far(&a.0) { b } else { a })?;
        Some(Caught {
            at: end.center,
            snap: SnapKind::Center,
            face: Some(s.face),
            edge,
            find: None,
            asks: false,
        })
    }

    /// A point of a face found by a rule. The surface goes on beyond the face, the face does not.
    fn on_face(&self, snap: SnapKind, face: u32, rule: PointRule, near: Vec3) -> Option<Caught> {
        let on = Target::Face { face };
        let c = self.caught(snap, Some(face), None, PointOn { on, rule, near })?;
        if !exact::has_formula(&self.model.scene.faces.get(face as usize)?.surface) {
            // The kernel looks for the borders itself.
            return Some(c);
        }
        // A walk that does not arrive: the plane only touches the surface.
        if c.asks {
            return None;
        }
        match border::place(self.model, face, c.at) {
            Place::Within => Some(c),
            Place::Beside => None,
            Place::Unsure => Some(Caught { asks: true, ..c }),
        }
    }

    /// A point found by a rule; `None` when there is none after all.
    fn caught(
        &self,
        snap: SnapKind,
        face: Option<u32>,
        edge: Option<u32>,
        rule: PointOn,
    ) -> Option<Caught> {
        let (at, asks) = match exact::solve(&self.model.scene, &rule) {
            Solved::At(p) => (p, false),
            Solved::Nowhere => return None,
            Solved::Ask => (rule.near, true),
        };
        Some(Caught {
            at,
            snap,
            face,
            edge,
            find: Some(Find::On(rule)),
            asks,
        })
    }
}

impl Caught {
    /// Whether it is where it is because the model is cut there.
    pub fn is_on_cut(&self) -> bool {
        let Some(Find::On(on)) = &self.find else {
            // An outline belongs to no edge, and only edges and outlines have these.
            let round = [SnapKind::Center, SnapKind::Quad, SnapKind::Tangent];
            return self.snap == SnapKind::Cut || self.edge.is_none() && round.contains(&self.snap);
        };
        matches!(
            on.rule,
            PointRule::OnPlane { .. } | PointRule::FootOnPlane { .. }
        )
    }

    fn free(at: Vec3, snap: SnapKind) -> Caught {
        Caught {
            at,
            snap,
            face: None,
            edge: None,
            find: None,
            asks: false,
        }
    }
}

/// How deep the first surface is at places around the pointer.
struct Front {
    /// Where the pointer is, and how far apart the places are, in points.
    center: [f64; 2],
    step: f64,
    /// Row by row.
    depth: Vec<f64>,
    deepest: f64,
}

impl Front {
    const SIDE: usize = 5;

    fn new(s: &Search) -> Front {
        let p = s.picker;
        let half = (Self::SIDE / 2) as f64;
        let step = POINT_REACH * s.reach / half;
        let depth: Vec<f64> = (0..Self::SIDE * Self::SIDE)
            .map(|i| {
                let off = [i % Self::SIDE, i / Self::SIDE].map(|k| (k as f64 - half) * step);
                let ray = p.view.ray([s.pos[0] + off[0], s.pos[1] + off[1]], p.size);
                p.depth(&ray)
            })
            .collect();
        Front {
            center: s.pos,
            step,
            deepest: depth.iter().fold(f64::NEG_INFINITY, |d, x| x.max(d)),
            depth,
        }
    }

    /// Whether a point may be in sight: it is not behind everything around it.
    fn may_show(&self, s: &Search, p: Vec3) -> bool {
        let picker = s.picker;
        let Some(at) = picker.view.project(p, picker.size) else {
            return false;
        };
        let half = (Self::SIDE / 2) as f64;
        let last = Self::SIDE - 2;
        let [x, y] = [0, 1].map(|k| {
            let cell = (at[k] - self.center[k]) / self.step + half;
            (cell.max(0.0) as usize).min(last)
        });
        let corners = [0, 1, Self::SIDE, Self::SIDE + 1].map(|k| y * Self::SIDE + x + k);
        let deepest = corners
            .iter()
            .fold(f64::NEG_INFINITY, |d, i| d.max(self.depth[*i]));
        let ray = picker.view.ray(at, picker.size);
        dot(sub(p, ray.origin), ray.dir) <= deepest + slack(s.mm(p))
    }

    /// Whether all of a box is behind everything around the pointer.
    fn hides(&self, s: &Search, b: &Aabb) -> bool {
        let (c, h, d) = (b.center(), b.half(), s.ray.dir);
        let half = h[0] * d[0].abs() + h[1] * d[1].abs() + h[2] * d[2].abs();
        let nearest = dot(sub(c, s.ray.origin), d) - half;
        nearest > self.deepest + slack(s.mm(c))
    }
}

/// How far behind a surface a point still counts as on it, mm.
fn slack(mm_per_point: f64) -> f64 {
    EDGE_LIFT * mm_per_point + DRAWN
}

struct Search<'a> {
    picker: &'a Picker<'a>,
    pos: [f64; 2],
    ray: &'a Ray,
    surface: Option<Surface>,
    snaps: Snaps,
    from: Option<Vec3>,
    reach: f64,
    offers: Vec<Offer>,
    /// The nearest foot of a perpendicular out of reach: how far, and where.
    foot: Option<(f64, Vec3)>,
    /// Only in a crowd.
    front: Option<Front>,
}

impl Search<'_> {
    fn run(&mut self) -> Option<Caught> {
        if self.snaps == Snaps::NONE {
            return None;
        }
        let (mut near, all) = self.near_edges(CROWD, 1.0);
        if !all {
            self.front = Some(Front::new(self));
            for share in [1.0, 0.4, 0.15] {
                let (found, all) = self.near_edges(THRONG, share);
                near = found;
                if all {
                    break;
                }
            }
        }
        near.sort_by(|a, b| a.edge.cmp(&b.edge).then(a.points.total_cmp(&b.points)));
        self.points_of_edges(&near);
        self.crossings(&near);
        self.middles();
        let mut cuts = self.near_outline();
        cuts.sort_by(|a, b| a.face.cmp(&b.face).then(a.points.total_cmp(&b.points)));
        self.points_of_outline(&cuts);
        self.foot_on_face();
        self.foot = self.foot.filter(|(_, p)| self.in_sight(*p));
        self.best().or_else(|| self.nearest_edge(&near, &cuts))
    }

    fn scene(&self) -> &Scene {
        &self.picker.model.scene
    }

    fn mm(&self, p: Vec3) -> f64 {
        self.picker.view.mm_per_point(p, self.picker.size)
    }

    /// How far from the pointer a point is seen, and how deep. `None` behind the eye.
    fn seen(&self, p: Vec3) -> Option<(f64, f64)> {
        let t = dot(sub(p, self.ray.origin), self.ray.dir);
        let mm = self.mm(p);
        (t > self.ray.t_min && mm > 0.0).then(|| (length(sub(p, self.ray.at(t))) / mm, t))
    }

    fn in_sight(&self, p: Vec3) -> bool {
        self.picker.in_sight(p, DRAWN)
    }

    fn kept(&self, p: Vec3) -> bool {
        let cut = self.picker.shown.cut.as_ref();
        cut.is_none_or(|c| c.height(p) <= c.eps)
    }

    /// Put a point on offer if it is near enough.
    fn offer(&mut self, caught: Option<Caught>, reach: f64) {
        let Some(caught) = caught else {
            return;
        };
        let Some((points, t)) = self.seen(caught.at).filter(|_| self.kept(caught.at)) else {
            return;
        };
        if points <= reach * self.reach {
            self.offers.push(Offer { caught, points, t });
        } else if caught.snap == SnapKind::Perpendicular
            && self.foot.is_none_or(|(d, _)| points < d)
        {
            self.foot = Some((points, caught.at));
        }
    }

    /// The face an edge is named by: the one under the pointer, or for a circle the round one,
    /// else one that is turned to the viewer.
    fn face_at(&self, edge: u32, round: bool) -> Option<u32> {
        let scene = self.scene();
        let faces = &scene.edges.get(edge as usize)?.faces;
        let shown = |f: &&u32| self.picker.shown.faces.get(**f as usize) == Some(&true);
        let flat = |f: &&u32| {
            let face = scene.faces.get(**f as usize);
            matches!(face.map(|f| &f.surface), Some(Shape::Plane { .. }))
        };
        let turned_away = |f: &&u32| match scene.faces.get(**f as usize).map(|f| &f.surface) {
            Some(Shape::Plane { normal, .. }) => dot(*normal, self.ray.dir) >= 0.0,
            _ => false,
        };
        let curved = faces.iter().filter(shown).find(|f| round && !flat(f));
        let here = self.surface.map(|s| s.face);
        let under = faces.iter().filter(shown).find(|f| Some(**f) == here);
        curved
            .or(under)
            .or_else(|| faces.iter().filter(shown).find(|f| !turned_away(f)))
            .or_else(|| faces.iter().find(shown))
            .copied()
    }

    /// The pieces of edges around the pointer, what is cut away clipped off, and whether these
    /// are all and not just `most`. `share`: of the usual reach.
    fn near_edges(&self, most: usize, share: f64) -> (Vec<Near>, bool) {
        let p = self.picker;
        let reach = POINT_REACH * self.reach * share;
        let enough = std::cell::Cell::new(false);
        let mut looks = 0;
        let radius = |b: &Aabb, longest: f64| {
            let (center, half) = (b.center(), length(b.half()));
            // The far end of the box, where a point covers the most mm, and the near one.
            let [far, near] = [-half, half].map(|h| self.mm(along(center, p.view.back, h)));
            let tiny = longest < TINY * near;
            // Not even looked into.
            if tiny || enough.get() || self.front.as_ref().is_some_and(|f| f.hides(self, b)) {
                return -1.0;
            }
            reach * far + DRAWN
        };
        let mut out = Vec::new();
        let mut look = |i: u32| {
            let piece = &p.model.pieces[i as usize];
            if enough.get() || !p.shown.edges[piece.edge as usize] {
                return;
            }
            looks += 1;
            enough.set(looks > LOOKS_PER_PIECE * most);
            let (mut a, mut b) = (wide(piece.a), wide(piece.b));
            if f64::from(piece.length) < TINY * self.mm(a) {
                return;
            }
            if let Some(cut) = &p.shown.cut {
                let (ha, hb) = (cut.height(a), cut.height(b));
                match (ha > cut.eps, hb > cut.eps) {
                    (true, true) => return,
                    (true, false) => a = lerp(a, b, ha / (ha - hb)),
                    (false, true) => b = lerp(b, a, hb / (hb - ha)),
                    (false, false) => {}
                }
            }
            let at = nearest_on(a, b, self.ray);
            if let Some((points, t)) = self.seen(at) {
                let mm = self.mm(at);
                if points * mm <= reach * mm + DRAWN {
                    out.push(Near {
                        edge: piece.edge,
                        a,
                        b,
                        at,
                        points,
                        t,
                    });
                    if out.len() > most {
                        enough.set(true);
                    }
                }
            }
        };
        for bvh in &p.model.piece_bvhs {
            bvh.around(self.ray, |b| radius(b, bvh.longest), &mut look);
        }
        (out, !enough.get())
    }

    fn points_of_edges(&mut self, near: &[Near]) {
        let picker = self.picker;
        let scene = &picker.model.scene;
        let plane = picker.shown.cut.map(|c| c.plane());
        for mine in near.chunk_by(|a, b| a.edge == b.edge) {
            let edge = mine[0].edge;
            let Some(e) = scene.edges.get(edge as usize) else {
                continue;
            };
            let on = |rule, near| PointOn {
                on: Target::Edge { edge },
                rule,
                near,
            };
            let face = self.face_at(edge, false);
            if self.snaps.has(SnapKind::End) {
                for at in exact::ends_of(scene, edge).into_iter().flatten() {
                    let end = Caught {
                        at,
                        snap: SnapKind::End,
                        face,
                        edge: Some(edge),
                        find: None,
                        asks: false,
                    };
                    self.offer(Some(end), POINT_REACH);
                }
            }
            if let Some(plane) = plane.filter(|_| self.snaps.has(SnapKind::Intersection)) {
                let cut = picker.shown.cut;
                for n in mine {
                    for p in [n.a, n.b] {
                        if cut.is_some_and(|c| c.height(p).abs() <= c.eps) {
                            let rule = on(PointRule::OnPlane { plane }, p);
                            let c = picker.caught(SnapKind::Intersection, face, Some(edge), rule);
                            // A walk that went elsewhere is not the crossing at this piece.
                            let c = c.filter(|c| length(sub(c.at, p)) < 2.0 * DRAWN);
                            self.offer(c, POINT_REACH);
                        }
                    }
                }
            }
            let circle = exact::circle_of(scene, edge);
            // The points along a short edge must not take all of it.
            let long = |mm: f64, share: f64| (share * mm).min(POINT_REACH);
            let size = 1.0 / self.mm(mine[0].at).max(1e-12);
            if self.snaps.has(SnapKind::Mid) {
                let about = match &e.curve {
                    Curve::Other { .. } => half_way(scene, edge),
                    _ => Some([0.0; 3]),
                };
                let closed = exact::ends_of(scene, edge).is_none();
                if let Some(about) = about.filter(|_| !closed) {
                    let rule = on(PointRule::Middle, about);
                    let c = picker.caught(SnapKind::Mid, face, Some(edge), rule);
                    self.offer(c, long(e.length * size, 0.2));
                }
            }
            let round = circle.and(self.face_at(edge, true));
            if let Some(c) = circle.filter(|_| self.snaps.has(SnapKind::Quad)) {
                let reach = long(c.radius * std::f64::consts::FRAC_PI_2 * size, 0.25);
                if c.radius * size >= 12.0 {
                    for at in c.quadrants() {
                        let quad = Caught {
                            at,
                            snap: SnapKind::Quad,
                            face: round,
                            edge: Some(edge),
                            find: None,
                            asks: false,
                        };
                        self.offer(Some(quad), reach);
                    }
                }
            }
            let Some(from) = self.from else {
                continue;
            };
            if self.snaps.has(SnapKind::Perpendicular) {
                // Where the cut ends the edge it has no foot, though it may have one beyond.
                let cut = picker.shown.cut;
                let there = |p: &Vec3| cut.is_none_or(|c| c.height(*p) < -c.eps);
                let feet: Vec<Vec3> = match &e.curve {
                    Curve::Other { .. } => {
                        let feet = mine.iter().filter_map(|n| foot_between(n.a, n.b, from));
                        feet.filter(there).collect()
                    }
                    // Near the pointer, or on the far side of it.
                    _ => vec![mine[0].at],
                };
                for p in feet {
                    let rule = on(PointRule::Foot { from }, p);
                    let c = picker.caught(SnapKind::Perpendicular, face, Some(edge), rule);
                    self.offer(c.filter(|c| length(sub(c.at, from)) > 1e-6), POINT_REACH);
                }
            }
            if let Some(circle) = circle.filter(|_| self.snaps.has(SnapKind::Tangent)) {
                self.tangents(&circle, from, circle.tangents(from), round, Some(edge));
            }
        }
    }

    fn tangents(
        &mut self,
        circle: &Circle,
        from: Vec3,
        touch: Vec<Vec3>,
        face: Option<u32>,
        edge: Option<u32>,
    ) {
        for at in touch {
            let c = Caught {
                at,
                snap: SnapKind::Tangent,
                face,
                edge,
                find: Some(Find::Tangent {
                    circle: *circle,
                    from,
                }),
                asks: false,
            };
            self.offer(Some(c), POINT_REACH);
        }
    }

    /// Where edges of different parts cross. Those of one part meet at their ends.
    fn crossings(&mut self, near: &[Near]) {
        if !self.snaps.has(SnapKind::Intersection) {
            return;
        }
        let picker = self.picker;
        let model = picker.model;
        let body = |n: &Near| {
            let face = model.scene.edges[n.edge as usize].faces.first()?;
            model.face_body.get(*face as usize).copied()
        };
        let mut front: Vec<&Near> = near.iter().collect();
        front.sort_by(|a, b| a.t.total_cmp(&b.t).then(a.edge.cmp(&b.edge)));
        front.truncate(MOST_CROSSING);
        for (i, a) in front.iter().enumerate() {
            for b in &front[i + 1..] {
                if a.edge == b.edge || body(a) == body(b) {
                    continue;
                }
                let [p, q] = between_segments([a.a, a.b], [b.a, b.b]);
                if length(sub(p, q)) > 2.0 * DRAWN {
                    continue;
                }
                let rule = PointOn {
                    on: Target::Edge { edge: a.edge },
                    rule: PointRule::Crossing { edge: b.edge },
                    near: lerp(p, q, 0.5),
                };
                let face = self.face_at(a.edge, false);
                let c = picker.caught(SnapKind::Intersection, face, Some(a.edge), rule);
                self.offer(c, POINT_REACH);
            }
        }
    }

    /// The middles of circles right under the pointer.
    fn middles(&mut self) {
        if !self.snaps.has(SnapKind::Center) {
            return;
        }
        let picker = self.picker;
        let reach = POINT_REACH * self.reach;
        let radius = |b: &Aabb| reach * self.mm(b.center());
        let mut found = Vec::new();
        (picker.model.center_bvh).around(self.ray, radius, |i| found.push(i));
        for i in found {
            let edge = picker.model.centers[i as usize];
            if !picker.shown.edges[edge as usize] {
                continue;
            }
            let Some(c) = exact::circle_of(&picker.model.scene, edge) else {
                continue;
            };
            // In a small circle the rim must stay in reach as well.
            let size = c.radius / self.mm(c.center).max(1e-12);
            let center = Caught {
                at: c.center,
                snap: SnapKind::Center,
                face: self.face_at(edge, true),
                edge: Some(edge),
                find: None,
                asks: false,
            };
            self.offer(Some(center), (0.6 * size).clamp(3.0, POINT_REACH));
        }
    }

    /// The pieces of the outlines of cut surfaces around the pointer.
    fn near_outline(&self) -> Vec<NearCut> {
        let Some(s) = self.picker.section else {
            return vec![];
        };
        let down = dot(self.ray.dir, s.cut.normal);
        // From the side the outline is a line, and from behind the material hides it.
        if down.abs() < 0.02 {
            return vec![];
        }
        let here = self.ray.at(-s.cut.height(self.ray.origin) / down);
        let q = [dot(here, s.u), dot(here, s.v)];
        let around = (POINT_REACH * self.reach * self.mm(here) + DRAWN) / down.abs();
        let close = |l: &CutLine| {
            (0..2)
                .all(|k| l.a[k].min(l.b[k]) - around <= q[k] && q[k] <= l.a[k].max(l.b[k]) + around)
        };
        let mut out = Vec::new();
        for l in s.lines.iter().filter(|l| close(l)) {
            if !self.picker.shown.faces[l.face as usize] {
                continue;
            }
            let (a, b) = (s.point(l.a), s.point(l.b));
            let at = nearest_on(a, b, self.ray);
            if let Some((points, t)) = self.seen(at).filter(|s| s.0 <= POINT_REACH * self.reach) {
                out.push(NearCut {
                    face: l.face,
                    a,
                    b,
                    at,
                    points,
                    t,
                });
            }
        }
        out
    }

    fn points_of_outline(&mut self, near: &[NearCut]) {
        let picker = self.picker;
        let Some(plane) = picker.shown.cut.map(|c| c.plane()) else {
            return;
        };
        let scene = &picker.model.scene;
        for mine in near.chunk_by(|a, b| a.face == b.face) {
            let face = mine[0].face;
            let shape = &scene.faces[face as usize].surface;
            let circle = exact::cut_circle(shape, &plane);
            // Only where the outline really goes: the face may be a part of the round.
            let there = |p: &Vec3| border::place(picker.model, face, *p) == Place::Within;
            if let Some(c) = circle.filter(|_| self.snaps.has(SnapKind::Quad)) {
                let size = c.radius / self.mm(c.center).max(1e-12);
                let reach = (0.25 * std::f64::consts::FRAC_PI_2 * size).min(POINT_REACH);
                let quadrants = match size >= 12.0 {
                    true => c.quadrants(),
                    false => vec![],
                };
                for at in quadrants.into_iter().filter(there) {
                    let quad = Caught {
                        at,
                        snap: SnapKind::Quad,
                        face: Some(face),
                        edge: None,
                        find: None,
                        asks: false,
                    };
                    self.offer(Some(quad), reach);
                }
            }
            let Some(from) = self.from else {
                continue;
            };
            if self.snaps.has(SnapKind::Perpendicular) {
                let feet: Vec<Vec3> = if exact::has_formula(shape) {
                    vec![mine[0].at]
                } else {
                    (mine.iter().filter_map(|n| foot_between(n.a, n.b, from))).collect()
                };
                for p in feet {
                    let rule = PointRule::FootOnPlane { from, plane };
                    let c = picker.on_face(SnapKind::Perpendicular, face, rule, p);
                    self.offer(c.filter(|c| length(sub(c.at, from)) > 1e-6), POINT_REACH);
                }
            }
            if let Some(c) = circle.filter(|_| self.snaps.has(SnapKind::Tangent)) {
                let touch = c.tangents(from).into_iter().filter(there).collect();
                self.tangents(&c, from, touch, Some(face), None);
            }
        }
    }

    /// The foot of the perpendicular on the face under the pointer.
    fn foot_on_face(&mut self) {
        let picker = self.picker;
        let (Some(from), Some(s)) = (self.from, self.surface.filter(|s| !s.cut)) else {
            return;
        };
        if !self.snaps.has(SnapKind::Perpendicular) {
            return;
        }
        let Some(f) = self.scene().faces.get(s.face as usize) else {
            return;
        };
        let here = self.ray.at(s.t);
        // Where the surface has no formula: straight across from here, along its normal.
        let near = if exact::has_formula(&f.surface) {
            here
        } else {
            let n = picker.model.normal_at(s.triangle, here);
            let d = sub(from, here);
            along(add(here, d), n, -dot(d, n))
        };
        let rule = PointRule::Foot { from };
        let c = picker.on_face(SnapKind::Perpendicular, s.face, rule, near);
        self.offer(c.filter(|c| length(sub(c.at, from)) > 1e-6), POINT_REACH);
    }

    /// The nearest point in sight; of those equally near the one that ranks first.
    fn best(&self) -> Option<Caught> {
        let front = self.front.as_ref();
        let may_show = |o: &&Offer| front.is_none_or(|f| f.may_show(self, o.caught.at));
        let mut left: Vec<&Offer> = self.offers.iter().filter(may_show).collect();
        left.sort_by(|a, b| {
            (a.points.total_cmp(&b.points))
                .then(a.t.total_cmp(&b.t))
                .then(a.caught.edge.cmp(&b.caught.edge))
        });
        let mut looked = vec![false; left.len()];
        let mut first = 0;
        for _ in 0..MOST_LOOKS {
            while looked.get(first) == Some(&true) {
                first += 1;
            }
            let tie = left.get(first)?.points + TIE;
            let equal = (first..left.len()).take_while(|i| left[*i].points <= tie);
            let i = equal.filter(|i| !looked[*i]).min_by(|i, k| {
                let (a, b) = (left[*i], left[*k]);
                (rank(a.caught.snap).cmp(&rank(b.caught.snap)))
                    .then(in_front(a.points, a.t, b.points, b.t))
            })?;
            looked[i] = true;
            if self.in_sight(left[i].caught.at) {
                return Some(left[i].caught);
            }
        }
        None
    }

    /// The edge or outline under the pointer: the middle of its circle, or just a point on it.
    fn nearest_edge(&self, near: &[Near], cuts: &[NearCut]) -> Option<Caught> {
        let picker = self.picker;
        let scene = self.scene();
        enum On {
            Edge(u32),
            Cut(u32),
        }
        let mut found: Vec<(f64, f64, Vec3, On)> = Vec::new();
        for n in near {
            let smooth = scene.edges[n.edge as usize].smooth;
            let reach = if smooth { SMOOTH_REACH } else { EDGE_REACH };
            if n.points <= reach * self.reach {
                found.push((n.points, n.t, n.at, On::Edge(n.edge)));
            }
        }
        for n in cuts.iter().filter(|n| n.points <= EDGE_REACH * self.reach) {
            found.push((n.points, n.t, n.at, On::Cut(n.face)));
        }
        found.sort_by(|a, b| in_front(a.0, a.1, b.0, b.1));
        let front = self.front.as_ref();
        let (_, _, at, on) = found
            .into_iter()
            .filter(|f| front.is_none_or(|front| front.may_show(self, f.2)))
            .take(MOST_LOOKS)
            .find(|f| self.in_sight(f.2))?;
        let (circle, face, edge, point) = match on {
            On::Edge(edge) => {
                let circle = exact::circle_of(scene, edge);
                let face = self.face_at(edge, circle.is_some());
                let rule = PointOn {
                    on: Target::Edge { edge },
                    rule: PointRule::Nearest,
                    near: at,
                };
                let point = picker.caught(SnapKind::Edge, face, Some(edge), rule);
                (circle, face, Some(edge), point)
            }
            On::Cut(face) => {
                let plane = picker.shown.cut?.plane();
                let circle = exact::cut_circle(&scene.faces[face as usize].surface, &plane);
                let rule = PointRule::OnPlane { plane };
                let point = picker.on_face(SnapKind::Edge, face, rule, at);
                (circle, Some(face), None, point)
            }
        };
        if let Some(c) = circle.filter(|_| self.snaps.has(SnapKind::Center)) {
            return Some(Caught {
                at: c.center,
                snap: SnapKind::Center,
                face,
                edge,
                find: None,
                asks: false,
            });
        }
        point.filter(|_| self.snaps.has(SnapKind::Edge))
    }
}

/// Of two things seen in the same place, to the point, the one nearer to the viewer goes first:
/// the rim of a cut, not the one at the far end of the same wall. Else the one nearer to the
/// pointer.
fn in_front(points: f64, t: f64, other_points: f64, other_t: f64) -> std::cmp::Ordering {
    (points.round().total_cmp(&other_points.round()))
        .then(t.total_cmp(&other_t))
        .then(points.total_cmp(&other_points))
}

/// The point of the piece `a b` that is square to the direction from `from`.
fn foot_between(a: Vec3, b: Vec3, from: Vec3) -> Option<Vec3> {
    let d = sub(b, a);
    let len2 = dot(d, d);
    if len2 <= 0.0 {
        return None;
    }
    let t = dot(sub(from, a), d) / len2;
    // A little beyond: where two pieces meet at an angle the foot may fall between them.
    (-0.2..=1.2)
        .contains(&t)
        .then(|| along(a, d, t.clamp(0.0, 1.0)))
}

/// Half way along the polyline of an edge.
fn half_way(scene: &Scene, edge: u32) -> Option<Vec3> {
    let e = scene.edges.get(edge as usize)?;
    let range = e.points as usize..e.points as usize + e.count as usize;
    let points = scene.mesh.edge_points.get(range)?;
    let step = |w: &[[f32; 3]]| length(sub(wide(w[1]), wide(w[0])));
    let half = 0.5 * points.windows(2).map(step).sum::<f64>();
    let mut gone = 0.0;
    for w in points.windows(2) {
        let l = step(w);
        if gone + l >= half && l > 0.0 {
            return Some(lerp(wide(w[0]), wide(w[1]), (half - gone) / l));
        }
        gone += l;
    }
    None
}

/// The cut plane as the questions to the kernel take it.
impl super::model::Cut {
    pub fn plane(&self) -> SectionPlane {
        SectionPlane {
            normal: self.normal,
            offset: self.offset,
        }
    }
}
