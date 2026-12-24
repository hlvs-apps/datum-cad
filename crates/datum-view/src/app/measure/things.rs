//! Measuring whole things: the smallest distance between two faces, edges or parts, how far
//! their axes are apart, the size of one. The estimate from the mesh comes at once, the exact
//! answer later.

use datum_view_proto::{Curve, Measurement, NodeRole, Query, Scene, Surface, Target};

use super::super::geo::*;
use super::super::words;
use crate::viewport::{Dimension, Hit, Marked, Snap};

/// More point-against-triangle tests than this would be felt; the exact answer comes anyway.
const MAX_TESTS: u64 = 4_000_000;

/// One measurement: `a` alone (its own size) or from `a` to `b`.
#[derive(Debug)]
pub struct Things {
    /// Another one for every result.
    pub id: u64,
    pub a: Target,
    pub b: Option<Target>,
    pub names: (String, Option<String>),
    /// The nodes `a` and `b` belong to.
    pub on: (u32, u32),
    /// From the mesh.
    pub estimate: Option<Measurement>,
    /// From the kernel.
    pub exact: Option<Result<Measurement, String>>,
    /// Why the volume the exact answer left open is not known.
    no_volume: Option<String>,
    /// The query on its way.
    pub request: Option<u64>,
    /// Both ends are bores or planes and at least one a bore: what counts is where the axes
    /// are, not where the walls are. From one to the other.
    axes: Option<[V; 2]>,
    /// What the distance between two axes or straight edges is called.
    lines: &'static str,
}

impl Things {
    pub fn best(&self) -> Option<&Measurement> {
        match &self.exact {
            Some(Ok(m)) => Some(m),
            _ => self.estimate.as_ref(),
        }
    }

    pub fn new(scene: &Scene, id: u64, a: Target, node: u32) -> Things {
        Things {
            id,
            a,
            b: None,
            names: (target_name(scene, a), None),
            on: (node, node),
            estimate: estimate(scene, a, None),
            exact: None,
            no_volume: None,
            request: None,
            axes: None,
            lines: "Axis distance",
        }
    }

    /// The second thing, which makes another result of it.
    pub fn to(&mut self, scene: &Scene, id: u64, target: Target, node: u32) {
        self.id = id;
        self.on.1 = node;
        self.b = Some(target);
        self.names.1 = Some(target_name(scene, target));
        self.axes = between_axes(scene, self.a, target);
        let round = |t| axis_of(scene, t).is_some();
        let flat = |t| plane_of(scene, t).is_some();
        let (a, b) = (self.a, target);
        self.lines = match (round(a) || round(b), flat(a) || flat(b)) {
            (true, _) => "Axis distance",
            (false, true) => "Line to plane",
            (false, false) => "Between lines",
        };
        self.estimate = estimate(scene, a, self.b);
        self.exact = None;
        self.no_volume = None;
        self.request = None;
    }

    /// What is still to be asked: the exact size, and then a volume that takes longer.
    pub fn query(&self) -> Option<Query> {
        match (&self.exact, self.a) {
            (None, _) => Some(Query::Measure {
                a: self.a,
                b: self.b,
            }),
            (Some(Ok(m)), Target::Node { node }) if m.volume_open && self.no_volume.is_none() => {
                Some(Query::Volume { node })
            }
            _ => None,
        }
    }

    pub fn answered(&mut self, result: Result<Measurement, String>) {
        self.request = None;
        match (&self.exact, result) {
            // Everything but the volume stays.
            (Some(Ok(_)), Err(why)) => self.no_volume = Some(why),
            (_, result) => self.exact = Some(result),
        }
    }

    pub fn marked(&self) -> Vec<Marked> {
        std::iter::once((self.a, self.on.0))
            .chain(self.b.map(|b| (b, self.on.1)))
            .map(|(t, on)| match t {
                Target::Face { face } => Marked::Face(face),
                Target::Edge { edge } => Marked::Edge(edge),
                Target::Node { node } => Marked::Node(node),
                Target::Point { at } => Marked::PointOn { node: on, at },
            })
            .collect()
    }

    /// The number that matters most.
    pub fn headline(&self) -> Option<(&'static str, String)> {
        headline(self.best()?, self.axes.is_some())
    }

    /// Between which two places the headline is the distance.
    fn ends(&self) -> Option<[V; 2]> {
        let m = self.best()?;
        self.axes.filter(|_| m.axis_distance.is_some()).or(m.points)
    }

    /// How far it is along X, Y and Z, when the headline is a distance.
    pub fn delta(&self) -> Option<V> {
        self.ends().map(|[a, b]| sub(b, a))
    }

    /// The other known numbers, as label and value.
    pub fn details(&self) -> Vec<(&'static str, String)> {
        let mut out = self.best().map(rows).unwrap_or_default();
        let first = self.headline();
        out.retain(|row| Some(row) != first.as_ref());
        if self.best().is_some_and(|m| m.volume_open) {
            let known = match &self.no_volume {
                Some(why) => format!("not known: {}", why.trim_end_matches('.')),
                None => "is being measured".to_string(),
            };
            let after = out.iter().position(|row| row.0 == "Area");
            out.insert(after.map_or(0, |i| i + 1), ("Volume", known));
        }
        for row in &mut out {
            if row.0 == "Axis distance" {
                row.0 = self.lines;
            }
        }
        // Right below the number they belong to.
        let delta = self.delta().map(|d| d.map(words::num).join("   "));
        out.splice(0..0, delta.map(|d| ("Δx Δy Δz", d)));
        out
    }

    pub fn waiting(&self) -> bool {
        self.request.is_some() && self.exact.is_none()
    }
}

pub fn target_of(hit: &Hit) -> Target {
    match hit.snap {
        Snap::Corner(at) => Target::Point { at },
        Snap::Edge(edge) => Target::Edge { edge },
        Snap::Face(face) => Target::Face { face },
    }
}

/// With the pass, or two bores of one row would have the same name.
pub fn node_name(scene: &Scene, node: u32) -> String {
    match scene.nodes.get(node as usize) {
        Some(n) => match words::pass(&n.chain) {
            Some(pass) => format!("{} ({pass})", n.name),
            None => n.name.clone(),
        },
        None => "?".into(),
    }
}

/// `bore wall of bore_hole`.
pub fn target_name(scene: &Scene, t: Target) -> String {
    let name = |n: u32| node_name(scene, n);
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

/// From the axis of one thing to that of the other, or straight onto a plane.
fn between_axes(scene: &Scene, a: Target, b: Target) -> Option<[V; 2]> {
    let onto = |from: V, to: Target| match (axis_of(scene, to), plane_of(scene, to)) {
        (Some((o, d)), _) => Some(foot(from, o, d)),
        (_, Some((o, n))) => Some(sub(from, scale(n, dot(sub(from, o), n)))),
        _ => None,
    };
    match (on_axis(scene, a), on_axis(scene, b)) {
        (Some(p), _) => Some([p, onto(p, b)?]),
        (_, Some(q)) => Some([onto(q, a)?, q]),
        _ => None,
    }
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
    put("Angle", m.angle_deg.map(words::deg));
    put("Diameter", m.diameter.map(words::mm));
    put("Length", m.length.map(words::mm));
    put("Area", m.area.map(|a| format!("{} mm²", words::num(a))));
    put("Volume", m.volume.map(|a| format!("{} mm³", words::num(a))));
    let between =
        |[low, high]: [f64; 2]| format!("{} to {} mm³", words::num(low), words::num(high));
    put("Volume", m.volume_between.map(between));
    put("Size", m.bbox.map(|b| words::size(&b)));
    out
}

/// The line drawn for an entry, with the headline on it.
pub fn dimension(scene: &Scene, e: &Things) -> Option<Dimension> {
    let m = e.best()?;
    let (_, text) = e.headline()?;
    if e.b.is_none() {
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
    }
    Some(Dimension {
        points: e.ends()?.into(),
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
            let ends = scene.mesh.edge_ends.get(edge as usize)?;
            return Some((ends[0], *direction));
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
fn below(scene: &Scene, top: u32) -> Vec<bool> {
    let mut out = vec![false; scene.nodes.len()];
    for (i, n) in scene.nodes.iter().enumerate() {
        out[i] = i == top as usize || n.parent.is_some_and(|p| out[p as usize]);
    }
    out
}

/// How many tests it takes to compare two things with so many points, segments and triangles.
/// Not in usize, which has 32 bits in the browser: two parts of 26,755 triangles wrap there.
fn tests_needed(a: [u64; 3], b: [u64; 3]) -> u64 {
    let [[p, s, t], [q, r, u]] = [a, b];
    p * (u + r + 1) + q * (t + s + 1) + s * r
}

fn closest(a: &Pieces, b: &Pieces) -> Option<[V; 2]> {
    let counts =
        |p: &Pieces| [p.points.len(), p.segments.len(), p.triangles.len()].map(|n| n as u64);
    let tests = tests_needed(counts(a), counts(b));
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

#[cfg(test)]
mod tests {
    use super::*;

    /// The browser counts in 32 bits unless told otherwise; 6 · 26,755 · 26,756 is over that.
    #[test]
    fn two_big_parts_are_not_compared_triangle_by_triangle() {
        let part = |t: u64| [3 * t, 0, t];
        assert_eq!(tests_needed(part(26_755), part(26_755)), 4_295_140_680);
        assert!(tests_needed(part(815), part(815)) < MAX_TESTS);
        let pieces = |t: usize| Pieces {
            points: vec![[0.0; 3]; 3 * t],
            segments: vec![],
            triangles: vec![[[0.0; 3]; 3]; t],
        };
        assert!(closest(&pieces(26_755), &pieces(26_755)).is_none());
        assert!(closest(&pieces(2), &pieces(2)).is_some());
    }
}
