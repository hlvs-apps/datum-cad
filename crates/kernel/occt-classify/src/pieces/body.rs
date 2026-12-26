//! The corners, edges and faces of a shape, in a tree of ever smaller pieces.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::OnceLock;

use occt_bnd::BndBox;
use occt_geom::{Curve, GeomAdaptorCurve, GeomAdaptorSurface, GeomSurface, HCurve, HSurface, Shape as Cont, Surface};
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face, IndexedMapOfShape, Shape, ShapeEnum, Vertex};

use super::carrier::Carrier;
use super::geometry::{normal_of_plane, plane_of_curve, untrimmed, At, Bend, Geometry, Range};
use super::trim::{Stretch, Trim};
use super::vec3::{add, cross, dot, length, sub, times, Move, V};
use crate::{Error, Result};

/// A shape to measure distances from. It holds what was learned of the shape on the way, so it is worth keeping for the
/// next question. Many threads may ask at once.
pub struct Body {
    parts: Vec<Part>,
    root: Option<Node>,
    /// How many pieces were made of it since.
    made: AtomicUsize,
}

/// A corner, an edge or a face.
pub struct Part {
    pub shape: Shape,
    /// The number of its parameters.
    pub parameters: usize,
    /// A corner, a straight edge or a plane face.
    pub flat: bool,
    /// The direction square to all of it, of a plane face or an edge that lies in a plane.
    pub square: Option<V>,
    /// The whole surface of a face, if it is one with a formula for the distance from it.
    pub carrier: Option<Carrier>,
    /// Whether what lies outside of the outline of a face is left out.
    outlined: bool,
    /// Which part of its surface to take, if not that in the box of the outline.
    range: Option<Range>,
    inside: OnceLock<Inside>,
}

struct Inside {
    /// How many pieces it starts with.
    count: usize,
    sheets: Vec<Sheet>,
    trim: Option<Trim>,
    pieces: Box<[Node]>,
}

/// A curve or surface of a part: its own, or a line or a point where that has a kink. (The nearest place may lie on a
/// kink, and no derivative vanishes there.)
pub struct Sheet {
    pub geometry: Geometry,
    pub range: Range,
    /// Of a kink in a face: the parameter that does not change, and its value.
    fixed: Option<(usize, f64)>,
}

impl Sheet {
    /// The parameters on the surface of the face that `at` stands for.
    fn on_surface(&self, at: At) -> At {
        match self.fixed {
            None => at,
            Some((0, u)) => [u, at[0]],
            Some((_, v)) => [at[0], v],
        }
    }
}

/// Something of a body: all its points are `centre + s0 axes[0] + s1 axes[1] + s2 axes[2] + r`, with the `s` from -1 to
/// 1 and an `r` no longer than `off`.
pub struct Node {
    pub centre: V,
    pub axes: [V; 3],
    /// How many of the axes there are.
    pub count: usize,
    pub off: f64,
    /// It lies within a ball of this radius.
    pub reach: f64,
    pub what: What,
    /// What it is made of; a piece may be cut across either parameter.
    below: [OnceLock<Box<[Node]>>; 2],
}

pub enum What {
    /// Several others.
    Group,
    /// All of the part with this number.
    Part(usize),
    Piece(Piece),
}

/// A piece of a sheet between two values of each parameter.
pub struct Piece {
    pub part: usize,
    pub sheet: usize,
    pub middle: At,
    pub half: At,
    pub bend: Bend,
    /// The second derivatives of the middle, scaled like those of `bend`.
    pub second: [V; 3],
    /// The outline of the face as far as it may enter the piece.
    border: Box<[Stretch]>,
}

impl Node {
    fn new(centre: V, axes: [V; 3], count: usize, off: f64, what: What) -> Node {
        let reach = axes[..count].iter().map(|a| length(*a)).sum::<f64>() + off;
        Node { centre, axes, count, off, reach, what, below: Default::default() }
    }

    /// The box from `low` to `high`.
    fn around(low: V, high: V, what: What) -> Node {
        let half = [0, 1, 2].map(|i| 0.5 * (high[i] - low[i]));
        let mut node = Node::new(
            [0, 1, 2].map(|i| 0.5 * (high[i] + low[i])),
            [[half[0], 0.0, 0.0], [0.0, half[1], 0.0], [0.0, 0.0, half[2]]],
            3,
            0.0,
            what,
        );
        node.reach = length(half);
        node
    }

    /// The corners of the box around it.
    fn limits(&self) -> [V; 2] {
        let half = [0, 1, 2].map(|i| self.axes[..self.count].iter().map(|a| a[i].abs()).sum::<f64>() + self.off);
        [[0, 1, 2].map(|i| self.centre[i] - half[i]), [0, 1, 2].map(|i| self.centre[i] + half[i])]
    }

    pub fn piece(&self) -> Option<&Piece> {
        match &self.what {
            What::Piece(piece) => Some(piece),
            _ => None,
        }
    }

    /// The part it belongs to, if it is one.
    pub fn part(&self) -> Option<usize> {
        match &self.what {
            What::Group => None,
            What::Part(part) => Some(*part),
            What::Piece(piece) => Some(piece.part),
        }
    }
}

/// `nodes` in a tree.
fn tree(mut nodes: Vec<Node>) -> Option<Node> {
    if nodes.len() < 2 {
        return nodes.pop();
    }
    let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    let (mut from, mut to) = (low, high);
    for node in &nodes {
        let [a, b] = node.limits();
        for i in 0..3 {
            (low[i], high[i]) = (low[i].min(a[i]), high[i].max(b[i]));
            (from[i], to[i]) = (from[i].min(node.centre[i]), to[i].max(node.centre[i]));
        }
    }
    let axis = (0..3).max_by(|&i, &j| (to[i] - from[i]).total_cmp(&(to[j] - from[j]))).unwrap_or(0);
    nodes.sort_by(|a, b| a.centre[axis].total_cmp(&b.centre[axis]));
    let rest = nodes.split_off(nodes.len() / 2);
    let node = Node::around(low, high, What::Group);
    let halves: Vec<Node> = [nodes, rest].into_iter().filter_map(tree).collect();
    let _ = node.below[0].set(halves.into());
    Some(node)
}

fn surface(f: &Face) -> Result<HSurface> {
    bt::surface_transformed(f)?.ok_or(Error::NotImplemented("the distance from a face without a surface"))
}

/// Where a surface ends in each parameter, if it does. (A trim within an offset surface is no end of it: a face may go on
/// past it, and OCCT leaves such ones when it joins faces.)
fn ends_of(s: &Surface) -> [Option<[f64; 2]>; 2] {
    match s {
        Surface::RectangularTrimmed(t) => ends_of(t.basis_surface()),
        Surface::Offset(o) => ends_of(o.basis_surface()),
        s => {
            let (u0, u1, v0, v1) = s.bounds();
            [(!s.is_u_periodic()).then_some([u0, u1]), (!s.is_v_periodic()).then_some([v0, v1])]
        }
    }
}

fn finite(range: [f64; 2]) -> Result<[f64; 2]> {
    if range.iter().any(|x| occt_gp::precision::is_infinite(*x)) {
        return Err(Error::NotImplemented("the distance from a shape without an end"));
    }
    Ok(range)
}

impl Part {
    fn new(shape: Shape) -> Result<Part> {
        let turned = |v: Option<V>, place: &occt_topo::Location| v.map(|v| Move::new(place.transformation()).turned(v));
        let mut carrier = None;
        let (parameters, flat, square) = match shape.shape_type() {
            ShapeEnum::Vertex => (0, true, None),
            ShapeEnum::Edge => {
                let (curve, place, _, _) = bt::curve(&Edge::from_shape_unchecked(shape.clone()));
                let straight = curve.as_ref().is_some_and(|c| matches!(untrimmed(c), Curve::Line(_)));
                (1, straight, turned(curve.and_then(|c| plane_of_curve(&c)), &place))
            }
            _ => {
                let (surface, place) = bt::surface(&Face::from_shape_unchecked(shape.clone()));
                carrier = surface.as_ref().and_then(|s| Carrier::new(s, &place));
                let normal = surface.and_then(|s| normal_of_plane(&s));
                (2, normal.is_some(), turned(normal, &place))
            }
        };
        Ok(Part { shape, parameters, flat, square, carrier, outlined: true, range: None, inside: OnceLock::new() })
    }

    pub fn of_edge(edge: &Edge) -> Result<Part> {
        Part::new(edge.as_shape().clone())
    }

    /// The edge for these parameters only: it may have no end.
    pub fn of_curve(edge: &Edge, range: [f64; 2]) -> Result<Part> {
        Ok(Part { range: Some([range, [0.0; 2]]), ..Part::of_edge(edge)? })
    }

    pub fn of_face(face: &Face) -> Result<Part> {
        Part::new(face.as_shape().clone())
    }

    /// The surface of a face, as far as the box of its outline goes.
    pub fn without_outline(face: &Face) -> Result<Part> {
        Ok(Part { outlined: false, ..Part::new(face.as_shape().clone())? })
    }

    /// This part of the surface of a face, wherever its outline is.
    pub fn of_surface(face: &Face, range: Range) -> Result<Part> {
        Ok(Part { range: Some(range), ..Part::without_outline(face)? })
    }

    /// Whether `at` on this sheet belongs to the part.
    pub fn has(&self, sheet: &Sheet, at: At) -> Result<bool> {
        self.trim().map_or(Ok(true), |trim| trim.has(sheet.on_surface(at)))
    }

    /// The same, and not on the outline of the face.
    pub fn is_within(&self, sheet: &Sheet, at: At) -> Result<bool> {
        self.trim().map_or(Ok(true), |trim| trim.is_within(sheet.on_surface(at)))
    }

    /// Whether the face goes on around `at`, or not. Nothing where its outline is nearer than `room` (mm).
    pub fn is_clear(&self, sheet: &Sheet, at: At, room: f64) -> Result<Option<bool>> {
        let jet = sheet.geometry.jet(at)?;
        let within = self.is_within(sheet, at)?;
        for i in 0..2 {
            for side in [-room, room] {
                let mut beside = at;
                beside[i] += side / length(jet.d[i]).max(1e-12);
                let [from, to] = sheet.range[i];
                if beside[i] < from || beside[i] > to {
                    // Past the seam of a surface that closes on itself it goes on; else here is its edge.
                    let mut other = at;
                    (beside[i], other[i]) = (from, to);
                    let step = sub(sheet.geometry.jet(beside)?.p, sheet.geometry.jet(other)?.p);
                    if within && length(step) > 1e-6 {
                        return Ok(None);
                    }
                } else if self.is_within(sheet, beside)? != within {
                    return Ok(None);
                }
            }
        }
        Ok(Some(within))
    }

    fn trim(&self) -> Option<&Trim> {
        self.inside.get()?.trim.as_ref()
    }

    /// The sheet of `piece`, which is one of this part.
    pub fn sheet(&self, piece: &Piece) -> Option<&Sheet> {
        self.inside.get()?.sheets.get(piece.sheet)
    }

    /// Whether the normal of the face changes in this place, if the sheet is a line where two parts of its spline meet. A circle
    /// made of splines has such lines and is round there. (Any other sheet bends.)
    pub(super) fn bends_at(&self, sheet: &Sheet, at: At) -> Result<bool> {
        let Some((across, _)) = sheet.fixed else { return Ok(true) };
        let Some(face) = self.sheets(0)?.first() else { return Ok(true) };
        let on = sheet.on_surface(at);
        let [from, to] = face.range[across];
        let normal = |side: f64| -> Result<V> {
            let mut beside = on;
            beside[across] += side * 1e-9 * (to - from);
            let jet = face.geometry.jet(beside)?;
            let n = cross(jet.d[0], jet.d[1]);
            Ok(times(n, 1.0 / length(n)))
        };
        let turn = length(sub(normal(-1.0)?, normal(1.0)?));
        // (No number where there is no normal.)
        Ok(turn.is_nan() || turn > 1e-6)
    }

    /// All of it, as the part with this `number`.
    pub fn pieces(&self, number: usize) -> Result<&[Node]> {
        Ok(&self.look_inside(number)?.pieces)
    }
    pub fn sheets(&self, number: usize) -> Result<&[Sheet]> {
        Ok(&self.look_inside(number)?.sheets)
    }

    /// What one of its nodes is made of; a piece cut across its parameter `across`.
    pub fn below<'a>(&self, node: &'a Node, across: usize) -> Result<&'a [Node]> {
        let What::Piece(piece) = &node.what else {
            return Ok(node.below[0].get().map_or(&[], |b| b));
        };
        let below = &node.below[across];
        if let Some(below) = below.get() {
            return Ok(below);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let mut halves = Vec::with_capacity(2);
        if let Some(sheet) = self.sheet(piece) {
            let trim = self.trim();
            for side in [-0.5, 0.5] {
                let (mut middle, mut half) = (piece.middle, piece.half);
                middle[across] += side * half[across];
                half[across] *= 0.5;
                halves.extend(self::piece(piece.part, piece.sheet, sheet, trim, middle, half, &piece.border)?);
            }
        }
        Ok(below.get_or_init(|| halves.into()))
    }

    fn look_inside(&self, number: usize) -> Result<&Inside> {
        if let Some(inside) = self.inside.get() {
            return Ok(inside);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let inside = self.make(number)?;
        Ok(self.inside.get_or_init(|| inside))
    }

    fn make(&self, number: usize) -> Result<Inside> {
        let mut sheets = Vec::new();
        let mut trim = None;
        // The bounds of its smooth pieces, by sheet and parameter.
        let mut bounds: Vec<[Vec<f64>; 2]> = Vec::new();
        let corner = |p: occt_gp::Pnt| Sheet { geometry: Geometry::Corner([p.x(), p.y(), p.z()]), range: [[0.0; 2]; 2], fixed: None };
        let none = || vec![0.0, 0.0];
        match self.shape.shape_type() {
            ShapeEnum::Vertex => {
                sheets.push(corner(bt::pnt(&Vertex::from_shape_unchecked(self.shape.clone()))));
                bounds.push([none(), none()]);
            }
            ShapeEnum::Edge => {
                let e = Edge::from_shape_unchecked(self.shape.clone());
                let (curve, from, to) = bt::curve_transformed(&e)?;
                let range = finite(self.range.map_or([from, to], |r| r[0]))?;
                let ([from, to], range) = (range, [range, [0.0; 2]]);
                let geometry = match curve {
                    Some(c) => Geometry::Curve(c),
                    None => {
                        let (Some(c), Some(s), place, _, _) = bt::curve_on_surface_first(&e) else {
                            return Err(Error::NotImplemented("the distance from an edge without a curve"));
                        };
                        let s = if place.is_identity() { s } else { s.transformed(place.transformation())?.into() };
                        Geometry::CurveOnSurface(c, s)
                    }
                };
                let (pieces, kinks) = match &geometry {
                    Geometry::Curve(c) => {
                        let c = GeomAdaptorCurve::with_bounds(c, from, to)?;
                        (c.spans(Cont::CN)?, c.spans(Cont::C1)?)
                    }
                    Geometry::CurveOnSurface(c, _) => {
                        let c = occt_geom::Geom2dAdaptorCurve::with_bounds(c, from, to)?;
                        (c.spans(Cont::CN)?, c.spans(Cont::C1)?)
                    }
                    _ => (vec![from, to], Vec::new()),
                };
                let mut bends = Vec::new();
                for &t in kinks.iter().take(kinks.len().saturating_sub(1)).skip(1) {
                    let [x, y, z] = geometry.jet([t, 0.0])?.p;
                    bends.push(corner(occt_gp::Pnt::new(x, y, z)));
                }
                sheets.push(Sheet { geometry, range, fixed: None });
                bounds.push([pieces, none()]);
                bounds.extend(bends.iter().map(|_| [none(), none()]));
                sheets.append(&mut bends);
            }
            _ => {
                let f = Face::from_shape_unchecked(self.shape.clone());
                let s = surface(&f)?;
                let mut range = match self.range {
                    Some(range) => range,
                    None => {
                        let (u0, u1, v0, v1) = occt_bnd::brep_bnd_lib::uv_bounds(&f)?;
                        [finite([u0, u1])?, finite([v0, v1])?]
                    }
                };
                // (The box of the outline may be a little larger than a surface that ends.)
                for (range, end) in range.iter_mut().zip(ends_of(&s)) {
                    if let Some([from, to]) = end {
                        *range = [range[0].max(from), range[1].min(to)];
                    }
                }
                let a = GeomAdaptorSurface::with_bounds(&s, range[0][0], range[0][1], range[1][0], range[1][1], 0.0, 0.0)?;
                let pieces = [a.u_spans(Cont::CN)?, a.v_spans(Cont::CN)?];
                let kinks = [a.u_spans(Cont::C1)?, a.v_spans(Cont::C1)?];
                let mut lines: Vec<(HCurve, usize, f64)> = Vec::new();
                for (i, kinks) in kinks.iter().enumerate() {
                    for &at in kinks.iter().take(kinks.len().saturating_sub(1)).skip(1) {
                        let line = if i == 0 { s.u_iso(at)? } else { s.v_iso(at)? };
                        lines.push((line.into(), i, at));
                    }
                }
                if self.outlined {
                    trim = Some(Trim::new(&f)?);
                }
                sheets.push(Sheet { geometry: Geometry::Surface(s), range, fixed: None });
                for (line, i, at) in lines {
                    sheets.push(Sheet { geometry: Geometry::Curve(line), range: [range[1 - i], [0.0; 2]], fixed: Some((i, at)) });
                    bounds.push([pieces[1 - i].clone(), none()]);
                }
                bounds.insert(0, pieces);
            }
        }
        let mut nodes = Vec::new();
        for (k, (sheet, [us, vs])) in sheets.iter().zip(&bounds).enumerate() {
            let border = trim.as_ref().filter(|_| sheet.fixed.is_none()).map_or(&[][..], Trim::border);
            let (us, vs) = (wide_pieces(sheet, us, 0), wide_pieces(sheet, vs, 1));
            for u in us.windows(2) {
                for v in vs.windows(2) {
                    let (middle, half) = ([0.5 * (u[0] + u[1]), 0.5 * (v[0] + v[1])], [0.5 * (u[1] - u[0]), 0.5 * (v[1] - v[0])]);
                    nodes.extend(piece(number, k, sheet, trim.as_ref(), middle, half, border)?);
                }
            }
        }
        Ok(Inside { count: 2 * nodes.len(), sheets, trim, pieces: tree(nodes).into_iter().collect() })
    }
}

/// `bounds`, with two pieces for each one where only a few places tell how it is bent: a whole ellipse may be bent the
/// same at both ends and in the middle.
fn wide_pieces(sheet: &Sheet, bounds: &[f64], parameter: usize) -> Vec<f64> {
    let cuts = match &sheet.geometry {
        _ if parameter >= sheet.geometry.parameters() || sheet.geometry.is_flat() => 1,
        Geometry::Surface(occt_surface) if occt_surface.is_u_periodic() || occt_surface.is_v_periodic() => 4,
        _ if bounds.len() > 2 => 1,
        _ => 2,
    };
    let mut all = Vec::with_capacity(cuts * bounds.len());
    for b in bounds.windows(2) {
        all.extend((0..cuts).map(|k| b[0] + (b[1] - b[0]) * k as f64 / cuts as f64));
    }
    all.extend(bounds.last());
    all
}

/// A piece of a sheet, unless all of it lies outside of the face.
fn piece(part: usize, number: usize, sheet: &Sheet, trim: Option<&Trim>, middle: At, half: At, border: &[Stretch]) -> Result<Option<Node>> {
    let border = match trim {
        Some(trim) if sheet.fixed.is_none() => match trim.inside(middle, half, border)? {
            Some(near) => near,
            None => return Ok(None),
        },
        _ => Box::default(),
    };
    let jet = sheet.geometry.jet(middle)?;
    let bend = sheet.geometry.bend(middle, half, &jet)?;
    let [a, b] = half;
    let axes = [times(jet.d[0], a), times(jet.d[1], b), [0.0; 3]];
    let second = [times(jet.dd[0], a * a), times(jet.dd[1], a * b), times(jet.dd[2], b * b)];
    let what = What::Piece(Piece { part, sheet: number, middle, half, bend, second, border });
    Ok(Some(Node::new(jet.p, axes, sheet.geometry.parameters(), bend.off(), what)))
}

impl Body {
    /// The corners, edges and faces of `s`. (An edge without length is a corner.)
    pub fn new(s: &Shape) -> Result<Body> {
        let mut parts = Vec::new();
        let mut nodes = Vec::new();
        for kind in [ShapeEnum::Vertex, ShapeEnum::Edge, ShapeEnum::Face] {
            let mut found = IndexedMapOfShape::new();
            occt_topo::top_exp::map_shapes(s, kind, &mut found);
            for k in 1..=found.extent() {
                let shape = found.find_key(k).clone();
                if kind == ShapeEnum::Edge && bt::degenerated(&Edge::from_shape_unchecked(shape.clone())) {
                    continue;
                }
                let part = Part::new(shape)?;
                let number = parts.len();
                if part.flat && part.parameters < 2 {
                    // Its one piece holds it closer than a box.
                    nodes.extend(part.make(number)?.pieces);
                    parts.push(part);
                    parts[number].look_inside(number)?;
                    continue;
                }
                let mut around = BndBox::default();
                occt_bnd::brep_bnd_lib::add(&part.shape, &mut around, false)?;
                let (x0, y0, z0, x1, y1, z1) = around.get().map_err(|_| Error::Construction("Bnd_Box is void"))?;
                nodes.push(Node::around([x0, y0, z0], [x1, y1, z1], What::Part(number)));
                parts.push(part);
            }
        }
        Ok(Body { parts, root: tree(nodes), made: AtomicUsize::new(0) })
    }

    /// The corner, edge or face with this number.
    pub fn part(&self, number: usize) -> Option<&Shape> {
        self.parts.get(number).map(|part| &part.shape)
    }

    /// How much of it is kept: some 400 bytes for each of these.
    pub fn size(&self) -> usize {
        2 * self.parts.len() + self.made.load(Ordering::Relaxed)
    }

    pub fn root(&self) -> Option<&Node> {
        self.root.as_ref()
    }
    pub fn part_of(&self, node: &Node) -> Option<&Part> {
        self.parts.get(node.part()?)
    }

    /// What `node` is made of; a piece cut across its parameter `across`.
    pub fn below<'a>(&'a self, node: &'a Node, across: usize) -> Result<&'a [Node]> {
        match &node.what {
            What::Group => Ok(node.below[0].get().map_or(&[], |b| b)),
            What::Part(number) => {
                let part = &self.parts[*number];
                if part.inside.get().is_none() {
                    self.made.fetch_add(part.look_inside(*number)?.count, Ordering::Relaxed);
                }
                part.pieces(*number)
            }
            What::Piece(piece) => {
                if node.below[across].get().is_none() {
                    self.made.fetch_add(2, Ordering::Relaxed);
                }
                self.parts[piece.part].below(node, across)
            }
        }
    }
}

impl Piece {
    /// Across which parameter to cut it: the longer way, or that which is bent more.
    pub fn across(&self, node: &Node, bent: bool) -> usize {
        if node.count < 2 {
            return 0;
        }
        let [uu, _, vv] = self.bend.most;
        let long = |k: usize| dot(node.axes[k], node.axes[k]);
        usize::from(if bent { vv > uu } else { long(1) > long(0) })
    }
}

impl Piece {
    /// Across which parameter to cut it so that the ways along both turn less.
    pub fn across_the_turn(&self, node: &Node) -> usize {
        if node.count < 2 {
            return 0;
        }
        let [uu, uv, vv] = self.bend.most;
        let [u, v] = [0, 1].map(|k| length(node.axes[k]).max(1e-300));
        usize::from(uv / u + vv / v > uu / u + uv / v)
    }
}

/// A point of `node` by the `s` of its axes.
pub fn point_of(node: &Node, s: &[f64]) -> V {
    node.axes.iter().zip(s).fold(node.centre, |p, (axis, s)| add(p, times(*axis, *s)))
}
