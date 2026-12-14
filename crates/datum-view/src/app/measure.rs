//! Measuring: what was picked, the estimate from the mesh at once, the exact answer later.

use datum_view_proto::{
    Answer, Curve, Measurement, NodeRole, Query, QueryError, Scene, Surface, Target,
};

use super::geo::*;
use super::words;
use crate::viewport::{Dimension, Hit, Marked, Snap};

/// More point-against-triangle tests than this would be felt; the exact answer comes anyway.
const MAX_TESTS: usize = 4_000_000;

/// One measurement: `a` alone (its own size) or from `a` to `b`.
#[derive(Debug)]
pub struct Entry {
    pub a: Target,
    pub b: Option<Target>,
    pub names: (String, Option<String>),
    /// From the mesh.
    pub estimate: Option<Measurement>,
    /// From the kernel.
    pub exact: Option<Result<Measurement, String>>,
    /// The query on its way.
    request: Option<u64>,
    /// Both ends are bores or planes and at least one a bore: what counts is where the axes
    /// are, not where the walls are.
    by_axis: bool,
    /// What the distance between two axes or straight edges is called.
    lines: &'static str,
}

impl Entry {
    pub fn best(&self) -> Option<&Measurement> {
        match &self.exact {
            Some(Ok(m)) => Some(m),
            _ => self.estimate.as_ref(),
        }
    }

    /// The number that matters most.
    pub fn headline(&self) -> Option<(&'static str, String)> {
        headline(self.best()?, self.by_axis)
    }

    /// The other known numbers, as label and value.
    pub fn details(&self) -> Vec<(&'static str, String)> {
        let mut out = self.best().map(rows).unwrap_or_default();
        let first = self.headline();
        out.retain(|row| Some(row) != first.as_ref());
        for row in &mut out {
            if row.0 == "Axis distance" {
                row.0 = self.lines;
            }
        }
        out
    }

    pub fn waiting(&self) -> bool {
        self.request.is_some() && self.exact.is_none()
    }
}

#[derive(Debug, Default)]
pub struct Measure {
    pub on: bool,
    pub entries: Vec<Entry>,
    /// The last entry still takes a second pick.
    pub open: bool,
    requests: u64,
}

impl Measure {
    pub fn leave(&mut self) {
        self.on = false;
        self.clear();
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.open = false;
    }

    pub fn remove(&mut self, i: usize) {
        if i + 1 == self.entries.len() {
            self.open = false;
        }
        if i < self.entries.len() {
            self.entries.remove(i);
        }
    }

    /// The next thing picked: the second end of the open measurement, or a new one.
    pub fn pick(&mut self, scene: &Scene, target: Target) {
        let name = target_name(scene, target);
        match self.entries.last_mut() {
            Some(e) if self.open && e.a != target => {
                e.b = Some(target);
                e.names.1 = Some(name);
                e.by_axis = by_axis(scene, e.a, target);
                let round = |t| axis_of(scene, t).is_some();
                let flat = |t| plane_of(scene, t).is_some();
                e.lines = match (round(e.a) || round(target), flat(e.a) || flat(target)) {
                    (true, _) => "Axis distance",
                    (false, true) => "Line to plane",
                    (false, false) => "Between lines",
                };
                e.estimate = estimate(scene, e.a, e.b);
                e.exact = None;
                e.request = None;
                self.open = false;
            }
            // The same thing twice is still one thing.
            Some(_) if self.open => {}
            _ => {
                self.entries.push(Entry {
                    a: target,
                    b: None,
                    names: (name, None),
                    estimate: estimate(scene, target, None),
                    exact: None,
                    request: None,
                    by_axis: false,
                    lines: "Axis distance",
                });
                self.open = true;
            }
        }
    }

    /// The exact queries still to be asked, marked as asked.
    pub fn queries(&mut self) -> Vec<(u64, Query)> {
        let mut out = Vec::new();
        for e in &mut self.entries {
            if e.request.is_none() && e.exact.is_none() {
                self.requests += 1;
                e.request = Some(self.requests);
                out.push((self.requests, Query::Measure { a: e.a, b: e.b }));
            }
        }
        out
    }

    /// The connection was lost: what was not answered is asked again.
    pub fn forget_asked(&mut self) {
        for e in &mut self.entries {
            if e.exact.is_none() {
                e.request = None;
            }
        }
    }

    pub fn answer(&mut self, request: u64, result: Result<Answer, QueryError>) {
        // An answer to something removed or replaced meanwhile has no taker.
        let Some(e) = self.entries.iter_mut().find(|e| e.request == Some(request)) else {
            return;
        };
        e.exact = Some(match result {
            Ok(Answer::Measure(m)) => Ok(m),
            Ok(_) => Err("the server answered something else".into()),
            Err(QueryError::NoScene) => Err("there is no finished build to measure".into()),
            Err(QueryError::StaleRef { built, current }) => Err(format!(
                "this was picked in build {built}, the model is now build {current}; pick again"
            )),
            Err(QueryError::Kernel { why }) => Err(why),
        });
    }

    pub fn marked(&self) -> Vec<Marked> {
        let Some(e) = self.entries.last() else {
            return vec![];
        };
        std::iter::once(e.a)
            .chain(e.b)
            .map(|t| match t {
                Target::Face { face } => Marked::Face(face),
                Target::Edge { edge } => Marked::Edge(edge),
                Target::Node { node } => Marked::Node(node),
                Target::Point { at } => Marked::Point(at),
            })
            .collect()
    }

    pub fn dimensions(&self, scene: &Scene) -> Vec<Dimension> {
        self.entries
            .iter()
            .filter_map(|e| dimension(scene, e))
            .collect()
    }
}

pub fn target_of(hit: &Hit) -> Target {
    match hit.snap {
        Snap::Corner(at) => Target::Point { at },
        Snap::Edge(edge) => Target::Edge { edge },
        Snap::Face(face) => Target::Face { face },
    }
}

/// `bore wall of bore_hole`.
pub fn target_name(scene: &Scene, t: Target) -> String {
    // With the pass, or two bores of one row would have the same name.
    let name = |n: u32| match scene.nodes.get(n as usize) {
        Some(n) => match words::pass(&n.chain) {
            Some(pass) => format!("{} ({pass})", n.name),
            None => n.name.clone(),
        },
        None => "?".into(),
    };
    let of_face = |f: &u32| scene.faces.get(*f as usize);
    match t {
        Target::Point { at } => format!("corner at {}", words::point(at)),
        Target::Node { node } => match scene.nodes.get(node as usize) {
            Some(n) if n.role != NodeRole::Feature => {
                format!("{} ({})", n.name, words::role(n.role))
            }
            _ => name(node),
        },
        Target::Face { face } => match of_face(&face) {
            Some(f) => format!(
                "{} of {}",
                words::surface_name(&f.surface).to_lowercase(),
                name(f.node)
            ),
            None => "face".into(),
        },
        Target::Edge { edge } => match scene.edges.get(edge as usize) {
            Some(e) => {
                let kind = match &e.curve {
                    Curve::Circle { full: true, .. } => "circle",
                    Curve::Circle { .. } => "arc",
                    Curve::Line { .. } => "straight edge",
                    Curve::Other { .. } => "edge",
                };
                match e.faces.first().and_then(of_face) {
                    Some(f) => format!("{kind} of {}", name(f.node)),
                    None => kind.into(),
                }
            }
            None => "edge".into(),
        },
    }
}

fn by_axis(scene: &Scene, a: Target, b: Target) -> bool {
    let round = |t| axis_of(scene, t).is_some();
    let flat = |t| plane_of(scene, t).is_some();
    (round(a) && (round(b) || flat(b))) || (flat(a) && round(b))
}

fn headline(m: &Measurement, by_axis: bool) -> Option<(&'static str, String)> {
    let rows = rows(m);
    let order: &[&str] = if by_axis {
        &["Axis distance", "Distance", "Angle"]
    } else {
        &[
            "Distance",
            "Diameter",
            "Length",
            "Between planes",
            "Angle",
            "Area",
            "Size",
        ]
    };
    order
        .iter()
        .find_map(|label| rows.iter().find(|r| r.0 == *label).cloned())
}

/// Every known number.
fn rows(m: &Measurement) -> Vec<(&'static str, String)> {
    let mut out: Vec<(&'static str, String)> = Vec::new();
    let mut put = |label, v: Option<String>| out.extend(v.map(|v| (label, v)));
    put("Distance", m.distance.map(words::mm));
    put("Axis distance", m.axis_distance.map(words::mm));
    put("Between planes", m.plane_distance.map(words::mm));
    if let Some(d) = m.delta {
        put("Δx", Some(words::mm(d[0])));
        put("Δy", Some(words::mm(d[1])));
        put("Δz", Some(words::mm(d[2])));
    }
    put("Angle", m.angle_deg.map(words::deg));
    put("Diameter", m.diameter.map(words::mm));
    put("Length", m.length.map(words::mm));
    put("Area", m.area.map(|a| format!("{} mm²", words::num(a))));
    put("Volume", m.volume.map(|a| format!("{} mm³", words::num(a))));
    put("Size", m.bbox.map(|b| words::size(&b)));
    out
}

/// The line drawn for an entry, with the headline on it.
fn dimension(scene: &Scene, e: &Entry) -> Option<Dimension> {
    let m = e.best()?;
    let (_, text) = e.headline()?;
    let Some(b) = e.b else {
        // One thing alone: only a diameter has ends to draw between.
        let r = m.diameter? / 2.0;
        let c = match sphere_center(scene, e.a) {
            Some(c) => c,
            None => on_axis(scene, e.a)?,
        };
        let d = axis_of(scene, e.a).map_or([0.0, 0.0, 1.0], |a| a.1);
        let side = scale(across(d), r);
        return Some(Dimension {
            points: vec![sub(c, side), add(c, side)],
            text: format!("Ø {text}"),
            ..Dimension::default()
        });
    };
    let ends = if e.by_axis && m.axis_distance.is_some() {
        let (from, to, swap) = match on_axis(scene, e.a) {
            Some(p) => (p, b, false),
            None => (on_axis(scene, b)?, e.a, true),
        };
        let other = match (axis_of(scene, to), plane_of(scene, to)) {
            (Some((o, d)), _) => foot(from, o, d),
            (_, Some((o, n))) => sub(from, scale(n, dot(sub(from, o), n))),
            _ => return None,
        };
        if swap {
            [other, from]
        } else {
            [from, other]
        }
    } else {
        m.points?
    };
    Some(Dimension {
        points: ends.into(),
        text,
        ..Dimension::default()
    })
}

/// The middle of a round thing, on its axis.
fn on_axis(scene: &Scene, t: Target) -> Option<V> {
    let (o, d) = axis_of(scene, t)?;
    Some(foot(middle(scene, t).unwrap_or(o), o, d))
}

fn sphere_center(scene: &Scene, t: Target) -> Option<V> {
    match t {
        Target::Face { face } => match &scene.faces.get(face as usize)?.surface {
            Surface::Sphere { center, .. } => Some(*center),
            _ => None,
        },
        _ => None,
    }
}

/// The point of the line through `o` along `d` nearest to `p`.
fn foot(p: V, o: V, d: V) -> V {
    add(o, scale(d, dot(sub(p, o), d)))
}

fn middle(scene: &Scene, t: Target) -> Option<V> {
    match t {
        Target::Face { face } => Some(scene.faces.get(face as usize)?.centroid),
        Target::Edge { edge } => match &scene.edges.get(edge as usize)?.curve {
            Curve::Circle { center, .. } => Some(*center),
            _ => None,
        },
        Target::Point { at } => Some(at),
        Target::Node { .. } => None,
    }
}

fn axis_of(scene: &Scene, t: Target) -> Option<(V, V)> {
    match t {
        Target::Face { face } => match &scene.faces.get(face as usize)?.surface {
            Surface::Cylinder { origin, axis, .. } | Surface::Cone { origin, axis, .. } => {
                Some((*origin, *axis))
            }
            Surface::Torus { center, axis, .. } => Some((*center, *axis)),
            _ => None,
        },
        Target::Edge { edge } => {
            let e = scene.edges.get(edge as usize)?;
            match &e.curve {
                Curve::Circle { center, axis, .. } => Some((*center, *axis)),
                _ => None,
            }
        }
        _ => None,
    }
}

/// The line a straight edge lies on, or an axis.
fn line_of(scene: &Scene, t: Target) -> Option<(V, V)> {
    if let Target::Edge { edge } = t {
        let e = scene.edges.get(edge as usize)?;
        if let Curve::Line { direction } = &e.curve {
            let p = scene.mesh.edge_points.get(e.points as usize)?;
            return Some((wide(*p), *direction));
        }
    }
    axis_of(scene, t)
}

fn plane_of(scene: &Scene, t: Target) -> Option<(V, V)> {
    match t {
        Target::Face { face } => match &scene.faces.get(face as usize)?.surface {
            Surface::Plane { origin, normal } => Some((*origin, *normal)),
            _ => None,
        },
        _ => None,
    }
}

/// What the mesh and the surfaces say. The distance is between facets, so it can be off by
/// the mesh's coarseness.
pub fn estimate(scene: &Scene, a: Target, b: Option<Target>) -> Option<Measurement> {
    let Some(b) = b else {
        return own_size(scene, a);
    };
    let mut m = Measurement::default();
    if let Some([p, q]) = closest(&pieces(scene, a), &pieces(scene, b)) {
        let d = sub(q, p);
        m.distance = Some(len(d));
        m.points = Some([p, q]);
        m.delta = Some(d);
    }
    let acute = |x: f64| x.abs().min(1.0).acos().to_degrees();
    const PARALLEL: f64 = 1e-6;
    match (
        plane_of(scene, a),
        plane_of(scene, b),
        line_of(scene, a),
        line_of(scene, b),
    ) {
        (Some((o1, n1)), Some((o2, n2)), ..) => {
            m.angle_deg = Some(acute(dot(n1, n2)));
            if len(cross(n1, n2)) < PARALLEL {
                m.plane_distance = Some(dot(sub(o2, o1), n1).abs());
            }
        }
        (Some((o1, n)), _, _, Some((o2, d))) | (_, Some((o1, n)), Some((o2, d)), _) => {
            m.angle_deg = Some(90.0 - acute(dot(n, d)));
            if dot(n, d).abs() < PARALLEL {
                m.axis_distance = Some(dot(sub(o2, o1), n).abs());
            }
        }
        (_, _, Some((o1, d1)), Some((o2, d2))) => {
            m.angle_deg = Some(acute(dot(d1, d2)));
            if len(cross(d1, d2)) < PARALLEL {
                m.axis_distance = Some(len(sub(foot(o1, o2, d2), o1)));
            }
        }
        _ => {}
    }
    (m != Measurement::default()).then_some(m)
}

fn own_size(scene: &Scene, t: Target) -> Option<Measurement> {
    let mut m = Measurement::default();
    match t {
        Target::Point { .. } => return None,
        Target::Face { face } => {
            let f = scene.faces.get(face as usize)?;
            m.area = Some(f.area);
            m.bbox = Some(f.bbox);
            m.diameter = match &f.surface {
                Surface::Cylinder { radius, .. } | Surface::Sphere { radius, .. } => {
                    Some(2.0 * radius)
                }
                _ => None,
            };
        }
        Target::Edge { edge } => {
            let e = scene.edges.get(edge as usize)?;
            m.length = Some(e.length);
            if let Curve::Circle { radius, .. } = &e.curve {
                m.diameter = Some(2.0 * radius);
            }
        }
        Target::Node { node } => m.bbox = scene.nodes.get(node as usize)?.bbox,
    }
    Some(m)
}

#[derive(Default)]
struct Pieces {
    points: Vec<V>,
    segments: Vec<[V; 2]>,
    triangles: Vec<[V; 3]>,
}

fn pieces(scene: &Scene, t: Target) -> Pieces {
    let mut out = Pieces::default();
    let mut faces = |wanted: &dyn Fn(u32) -> bool| {
        for (tri, f) in scene.mesh.triangles.iter().zip(&scene.mesh.triangle_face) {
            if wanted(*f) {
                let t = tri.map(|v| wide(scene.mesh.positions[v as usize]));
                out.points.extend(t);
                out.triangles.push(t);
            }
        }
    };
    match t {
        Target::Point { at } => out.points.push(at),
        Target::Face { face } => faces(&|f| f == face),
        Target::Node { node } => {
            let below = below(scene, node);
            faces(&|f| below[scene.faces[f as usize].node as usize]);
        }
        Target::Edge { edge } => {
            if let Some(e) = scene.edges.get(edge as usize) {
                let range = e.points as usize..(e.points + e.count) as usize;
                if let Some(p) = scene.mesh.edge_points.get(range) {
                    out.points = p.iter().map(|p| wide(*p)).collect();
                    out.segments = out.points.windows(2).map(|w| [w[0], w[1]]).collect();
                }
            }
        }
    }
    out
}

/// For every node whether it is `top` or lies below it.
pub fn below(scene: &Scene, top: u32) -> Vec<bool> {
    let mut out = vec![false; scene.nodes.len()];
    for (i, n) in scene.nodes.iter().enumerate() {
        out[i] = i == top as usize || n.parent.is_some_and(|p| out[p as usize]);
    }
    out
}

fn closest(a: &Pieces, b: &Pieces) -> Option<[V; 2]> {
    let things = |p: &Pieces| p.triangles.len() + p.segments.len() + 1;
    let tests = a.points.len() * things(b)
        + b.points.len() * things(a)
        + a.segments.len() * b.segments.len();
    if a.points.is_empty() || b.points.is_empty() || tests > MAX_TESTS {
        return None;
    }
    let mut best: Option<(f64, [V; 2])> = None;
    let mut take = |p: V, q: V| {
        let d = len(sub(p, q));
        if best.is_none_or(|(b, _)| d < b) {
            best = Some((d, [p, q]));
        }
    };
    let mut one_way = |a: &Pieces, b: &Pieces, flip: bool| {
        for p in &a.points {
            let mut put = |q: V| if flip { take(q, *p) } else { take(*p, q) };
            for t in &b.triangles {
                put(on_triangle(*p, *t));
            }
            for s in &b.segments {
                put(between_segments([*p, *p], *s)[1]);
            }
            if b.triangles.is_empty() && b.segments.is_empty() {
                b.points.iter().for_each(|q| put(*q));
            }
        }
    };
    one_way(a, b, false);
    one_way(b, a, true);
    for s in &a.segments {
        for t in &b.segments {
            let [p, q] = between_segments(*s, *t);
            take(p, q);
        }
    }
    best.map(|b| b.1)
}
