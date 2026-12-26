// Written for datum, not from Open CASCADE Technology: see NOTICE.
//! A box that holds a shape for certain and is hardly larger than it, for a little more time than the plain one.
//!
//! Every side is looked for on its own. No piece of an edge or a face goes farther than its poles do (of a turned surface:
//! the poles of the line, turned as far). The piece that may go farthest is cut in two until a point of the shape is known
//! that is nearly as far; what lies outside the outline of its face is left out. A surface of straight lines goes no
//! farther than its edges. What lies beside a line or a surface goes farther by as much as the normals of the piece lean that
//! way. What has no poles keeps its plain box.
//!
//! Where a surface rises all the way along a parameter, its piece goes farthest at that end, or on an edge of the face:
//! only that end is looked at further. (An edge that lies level would need thousands of pieces else.)

use crate::optimal::{add_optimal, can_use_edges};
use crate::Result;
use occt_bnd::{brep_bnd_lib, BndBox};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_classify::pieces::vec3::{add, cross, dot, length, sub, times, V};
use occt_classify::pieces::{Stretch, Trim};
use occt_geom::{Curve, GeomCurve, GeomSurface, HSurface, Surface};
use occt_gp::{precision, Dir, Pnt};
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Explorer, Face, IndexedMapOfShape, Shape, ShapeEnum};
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::f64::consts::{FRAC_PI_2, PI};

/// How close a box has to be.
#[derive(Clone, Copy)]
struct Close {
    /// How far a side of the box may lie from the shape, as a part of the longest side of the plain box.
    room: f64,
    /// So many pieces are looked at for one side. Then it stays where it is known to hold the shape.
    most: usize,
    tolerances: bool,
}

type Range = [f64; 2];
/// A pole times its weight, and the weight.
type Heavy = [f64; 4];

/// Adds the box of `s` to `b`, with the tolerances as `BRepBndLib::Add` has them.
pub fn add_snug(s: &Shape, b: &mut BndBox) -> Result<()> {
    add_close_to(s, b, Close { room: 2e-4, most: 4000, tolerances: true }).map(drop)
}

/// The same without the tolerances, and closer to the shape: by about a twenty thousandth of its size. Each side is the closer
/// one of two boxes. [`add_optimal`] finds the places farthest out and may miss that they lie outside of a face; the other one
/// shuts out all that lies farther, and ends early where a surface is level for long. A side that `add_optimal` puts nearer
/// than a point of the shape does not count: it looks at a grid of points and does not see a hill between them.
pub fn add_tight(s: &Shape, b: &mut BndBox) -> Result<()> {
    let (mut found, mut shut) = (BndBox::new(), BndBox::new());
    add_optimal(s, &mut found, false, false)?;
    let known = add_close_to(s, &mut shut, Close { room: 5e-5, most: 40_000, tolerances: false })?;
    let Some(known) = known.filter(|_| !(found.is_void() || shut.is_void() || found.is_open() || shut.is_open())) else {
        b.add(&found);
        return Ok(());
    };
    let (p, q) = (found.get()?, shut.get()?);
    let low = [(p.0, q.0), (p.1, q.1), (p.2, q.2)];
    let high = [(p.3, q.3), (p.4, q.4), (p.5, q.5)];
    let side = |(found, shut): (f64, f64), known: f64, out: f64| {
        let holds = out * (known - found) <= precision::confusion();
        if holds && out * (shut - found) > 0.0 { found } else { shut }
    };
    let low = [0, 1, 2].map(|i| side(low[i], known[0][i], -1.0));
    let high = [0, 1, 2].map(|i| side(high[i], known[1][i], 1.0));
    b.update(low[0], low[1], low[2], high[0], high[1], high[2]);
    Ok(())
}

/// Gives how far points of the shape go for certain, below and above; nothing where only the plain box is known.
fn add_close_to(s: &Shape, b: &mut BndBox, close: Close) -> Result<Option<[V; 2]>> {
    let mut plain = BndBox::new();
    let mut parts = Parts { close, all: Vec::new(), known: IndexedMapOfShape::default(), numbers: Vec::new() };
    for (kind, within) in [(ShapeEnum::Face, None), (ShapeEnum::Edge, Some(ShapeEnum::Face)), (ShapeEnum::Vertex, Some(ShapeEnum::Edge))] {
        let mut all = match within {
            None => Explorer::find(s, kind),
            Some(within) => Explorer::new(s, kind, within),
        };
        while all.more() {
            occt_parallel::tick();
            if let Some(number) = parts.number(all.current())? {
                let [low, high] = parts.all[number].limits;
                plain.update(low[0], low[1], low[2], high[0], high[1], high[2]);
            }
            all.next();
        }
    }
    if plain.is_void() {
        return Ok(None);
    }
    let first = parts.all.len();
    let (x0, y0, z0, x1, y1, z1) = plain.get()?;
    let room = close.room * (x1 - x0).max(y1 - y0).max(z1 - z0);
    if !room.is_finite() || plain.is_open() {
        b.add(&plain);
        return Ok(None);
    }
    let (mut low, mut high) = ([x0, y0, z0], [x1, y1, z1]);
    let mut known = [[0.0; 3]; 2];
    for axis in 0..3 {
        let (below, above) = (parts.farthest(axis, -1.0, room, first)?, parts.farthest(axis, 1.0, room, first)?);
        low[axis] = low[axis].max(-below.most);
        high[axis] = high[axis].min(above.most);
        (known[0][axis], known[1][axis]) = (-below.least, above.least);
    }
    b.update(low[0], low[1], low[2], high[0], high[1], high[2]);
    Ok(Some(known))
}

/// How far a shape goes: a point of it is as far as `least`, none is farther than `most`.
struct Far {
    least: f64,
    most: f64,
}

/// The faces and edges that were met.
struct Parts {
    close: Close,
    all: Vec<Part>,
    known: IndexedMapOfShape,
    /// The number of each shape in `known`, or none for one without a box.
    numbers: Vec<Option<usize>>,
}

struct Part {
    shape: Shape,
    limits: [V; 2],
    form: Option<Form>,
}

/// What is inside of a part.
struct Form {
    kind: Kind,
    tolerance: f64,
    /// How far a face lies from the surface that `kind` describes, along its normal.
    offset: f64,
    range: [Range; 2],
    trim: Option<Trim>,
    surface: Option<HSurface>,
    edges: Vec<usize>,
}

enum Kind {
    /// It goes no farther than its edges.
    Edges,
    /// Only its plain box is known.
    Unknown,
    Line(Line),
    /// A line by the second parameter, turned about an axis by the first.
    Turned { line: Line, origin: V, axis: V },
    Net { poles: Vec<Heavy>, u: Knots, v: Knots },
}

enum Line {
    Straight { from: V, way: V },
    Arc { centre: V, x: V, y: V },
    Spline { poles: Vec<Heavy>, knots: Knots },
    /// Beside another line by `by`, along the way of that line x `about`.
    Beside { line: Box<Line>, by: f64, about: V },
}

/// The knots of a spline, each as often as it counts.
struct Knots {
    flat: Vec<f64>,
    degree: usize,
    periodic: bool,
}

/// A piece of a part, and how far it may go.
struct Piece {
    bound: f64,
    part: usize,
    /// None: all of the part.
    range: Option<[Range; 2]>,
    border: Box<[Stretch]>,
}

impl Ord for Piece {
    fn cmp(&self, o: &Piece) -> Ordering {
        self.bound.total_cmp(&o.bound).then_with(|| o.part.cmp(&self.part))
    }
}
impl PartialOrd for Piece {
    fn partial_cmp(&self, o: &Piece) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl PartialEq for Piece {
    fn eq(&self, o: &Piece) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for Piece {}

/// How far a piece goes.
struct Reach {
    /// No farther than this.
    bound: f64,
    /// Points of the surface or line that go far: the parameters, and how far.
    points: Vec<([f64; 2], f64)>,
    /// Across which parameter to cut it.
    across: usize,
    /// The end of each parameter's range towards which all of the piece rises (0, 1), if there is one.
    ends: [Option<usize>; 2],
}

impl Parts {
    /// The number of a face, an edge or a corner. None if it has no box.
    fn number(&mut self, s: &Shape) -> Result<Option<usize>> {
        let at = self.known.add(s);
        if let Some(number) = self.numbers.get(at - 1) {
            return Ok(*number);
        }
        let mut around = BndBox::new();
        let degenerated = s.shape_type() == ShapeEnum::Edge && bt::degenerated(&Edge::from_shape_unchecked(s.clone()));
        if !degenerated {
            brep_bnd_lib::add(s, &mut around, false)?;
        }
        let number = (!around.is_void()).then_some(self.all.len());
        if number.is_some() {
            let (x0, y0, z0, x1, y1, z1) = around.get()?;
            self.all.push(Part { shape: s.clone(), limits: [[x0, y0, z0], [x1, y1, z1]], form: None });
        }
        self.numbers.push(number);
        Ok(number)
    }

    /// How far the shape goes along an axis or against it: at least so far, and no more than `room` farther.
    fn farthest(&mut self, axis: usize, side: f64, room: f64, first: usize) -> Result<Far> {
        let mut way = [0.0; 3];
        way[axis] = side;
        let whole = |parts: &Parts, part: usize| {
            let limits = &parts.all[part].limits;
            Piece { bound: (side * limits[0][axis]).max(side * limits[1][axis]), part, range: None, border: Box::default() }
        };
        let mut pieces: BinaryHeap<Piece> = (0..first).map(|part| whole(self, part)).collect();
        let mut met = vec![true; first];
        let mut reached = f64::NEG_INFINITY;
        let mut count = 0;
        while let Some(piece) = pieces.pop() {
            occt_parallel::tick();
            count += 1;
            if piece.bound <= reached + room || count > self.close.most {
                return Ok(Far { least: reached, most: piece.bound.max(reached) });
            }
            if self.all[piece.part].form.is_none() {
                let form = self.form(piece.part)?;
                self.all[piece.part].form = Some(form);
            }
            if piece.range.is_none() {
                let edges = self.all[piece.part].form.iter().flat_map(|f| f.edges.iter().copied()).collect::<Vec<_>>();
                met.resize(self.all.len(), false);
                for edge in edges {
                    if !std::mem::replace(&mut met[edge], true) {
                        pieces.push(whole(self, edge));
                    }
                }
            }
            let Some(form) = &self.all[piece.part].form else { continue };
            let below = match piece.range {
                None => form.starts(),
                Some(range) => {
                    let Some(reach) = form.reach(range, way) else { return Ok(Far { least: reached, most: piece.bound.max(reached) }) };
                    let across = if range[reach.across][0] < range[reach.across][1] { reach.across } else { 1 - reach.across };
                    let [from, to] = range[across];
                    let middle = 0.5 * (from + to);
                    if !(from < middle && middle < to) {
                        return Ok(Far { least: reached, most: piece.bound.max(reached) });
                    }
                    let (mut one, mut other) = (range, range);
                    (one[across][1], other[across][0]) = (middle, middle);
                    vec![one, other]
                }
            };
            if below.is_empty() && matches!(form.kind, Kind::Unknown) {
                return Ok(Far { least: reached, most: piece.bound.max(reached) });
            }
            for mut range in below {
                let Some(mut reach) = form.reach(range, way) else {
                    return Ok(Far { least: reached, most: piece.bound.max(reached) });
                };
                if form.trim.is_some() && reach.ends.iter().any(Option::is_some) {
                    for (range, end) in range.iter_mut().zip(reach.ends) {
                        *range = end.map_or(*range, |end| [range[end]; 2]);
                    }
                    reach.bound = form.reach(range, way).map_or(reach.bound, |r| r.bound.min(reach.bound));
                }
                if reach.bound <= reached {
                    continue;
                }
                let mut border = Box::default();
                if let Some(trim) = &form.trim {
                    let middle = range.map(|[a, b]| 0.5 * (a + b));
                    // (An end alone has no width: the outline is followed to where it is near.)
                    let half = [0, 1].map(|i| (0.5 * (range[i][1] - range[i][0])).max(1e-5 * (form.range[i][1] - form.range[i][0])));
                    let around = if piece.range.is_none() { trim.border() } else { &piece.border };
                    match trim.inside(middle, half, around)? {
                        Some(near) => border = near,
                        None => continue,
                    }
                }
                for (at, far) in reach.points {
                    if far > reached && (border.is_empty() || form.trim.as_ref().map_or(Ok(true), |t| t.has(at))?) {
                        reached = far;
                    }
                }
                if form.trim.is_some() && range.iter().all(|[a, b]| a == b) {
                    continue; // a point: it is on the face and counts already, or it is not
                }
                pieces.push(Piece { bound: reach.bound.min(piece.bound), part: piece.part, range: Some(range), border });
            }
        }
        Ok(Far { least: reached, most: reached })
    }

    fn form(&mut self, part: usize) -> Result<Form> {
        let shape = self.all[part].shape.clone();
        let mut form = Form { kind: Kind::Unknown, tolerance: 0.0, offset: 0.0, range: [[0.0; 2]; 2], trim: None, surface: None, edges: Vec::new() };
        match shape.shape_type() {
            ShapeEnum::Edge => {
                let e = Edge::from_shape_unchecked(shape);
                form.tolerance = if self.close.tolerances { bt::tolerance_edge(&e) } else { 0.0 };
                if let (Some(c), from, to) = bt::curve_transformed(&e)? {
                    form.range[0] = [from, to];
                    form.kind = Line::new(&c).map_or(Kind::Unknown, Kind::Line);
                }
            }
            ShapeEnum::Face => {
                let f = Face::from_shape_unchecked(shape);
                form.tolerance = if self.close.tolerances { bt::tolerance_face(&f) } else { 0.0 };
                let mut edges = Explorer::find(f.as_shape(), ShapeEnum::Edge);
                while edges.more() {
                    occt_parallel::tick();
                    form.edges.extend(self.number(edges.current())?);
                    edges.next();
                }
                let Some(s) = bt::surface_transformed(&f)? else { return Ok(form) };
                if can_use_edges(&BRepAdaptorSurface::new(&f, false)?.to_surface())? {
                    if !form.edges.is_empty() {
                        form.kind = Kind::Edges;
                    }
                    return Ok(form);
                }
                let (u0, u1, v0, v1) = brep_bnd_lib::uv_bounds(&f)?;
                form.range = [[u0, u1], [v0, v1]];
                (form.kind, form.offset) = Kind::of_surface(&s);
                if let Kind::Net { u, v, .. } = &form.kind {
                    form.range = [u.within(form.range[0]), v.within(form.range[1])];
                } else if let Kind::Turned { line, .. } = &form.kind {
                    form.range[1] = line.within(form.range[1]);
                }
                form.trim = Some(Trim::new(&f)?);
                form.surface = Some(s);
            }
            _ => {}
        }
        if form.range.iter().flatten().any(|x| occt_gp::precision::is_infinite(*x)) {
            form.kind = Kind::Unknown;
        }
        Ok(form)
    }
}

impl Form {
    /// The pieces it starts with: within them the poles hold it.
    fn starts(&self) -> Vec<[Range; 2]> {
        let (us, vs) = match &self.kind {
            Kind::Edges | Kind::Unknown => return Vec::new(),
            Kind::Line(line) => (line.cuts(self.range[0]), vec![0.0, 0.0]),
            Kind::Turned { line, .. } => (self.range[0].to_vec(), line.cuts(self.range[1])),
            Kind::Net { u, v, .. } => (u.cuts(self.range[0]), v.cuts(self.range[1])),
        };
        us.windows(2).flat_map(|u| vs.windows(2).map(|v| [[u[0], u[1]], [v[0], v[1]]])).collect()
    }

    /// How far a piece goes along `way`. None where that is not known.
    fn reach(&self, range: [Range; 2], way: V) -> Option<Reach> {
        let [[u0, u1], [v0, v1]] = range;
        let mut reach = match &self.kind {
            Kind::Edges | Kind::Unknown => return None,
            Kind::Line(line) => {
                let far: Vec<f64> = line.poles(range[0])?.iter().map(|p| dot(*p, way)).collect();
                Reach { bound: most(&far), points: vec![([u0, 0.0], *far.first()?), ([u1, 0.0], *far.last()?)], across: 0, ends: [None; 2] }
            }
            Kind::Turned { line, origin, axis } => {
                let poles = line.poles(range[1])?;
                let far: Vec<[f64; 2]> = poles.iter().map(|p| turned(sub(*p, *origin), *axis, range[0], way)).collect();
                let base = dot(*origin, way);
                let bound = base + most(&far.iter().map(|f| f[1]).collect::<Vec<_>>());
                let [first, last] = [far.first()?, far.last()?];
                let long: f64 = poles.windows(2).map(|p| length(sub(p[1], p[0]))).sum();
                let round = poles.iter().map(|p| length(cross(*axis, sub(*p, *origin)))).fold(0.0, f64::max) * (u1 - u0);
                // How far the ways between the poles, and the turn at each pole, lead along `way` at least and at most.
                let back = times(way, -1.0);
                let between = line.ways(range[1], &poles);
                let up = between.iter().map(|w| -turned(*w, *axis, range[0], back)[1]).fold(f64::INFINITY, f64::min);
                let down = between.iter().map(|w| turned(*w, *axis, range[0], way)[1]).fold(f64::NEG_INFINITY, f64::max);
                let round_ways: Vec<V> = poles.iter().map(|p| cross(*axis, sub(*p, *origin))).collect();
                let round_up = round_ways.iter().map(|w| -turned(*w, *axis, range[0], back)[1]).fold(f64::INFINITY, f64::min);
                let round_down = round_ways.iter().map(|w| turned(*w, *axis, range[0], way)[1]).fold(f64::NEG_INFINITY, f64::max);
                let ends = [end_of(round_up, round_down), end_of(up, down)];
                // The turn is known exactly: it is cut only where the outline of the face may be near.
                let is_free = self.trim.as_ref().is_none_or(|t| t.border().is_empty());
                Reach { bound, points: vec![([first[0], v0], base + first[1]), ([last[0], v1], base + last[1])], across: usize::from(is_free || long >= round), ends }
            }
            Kind::Net { poles, u, v } => {
                let net = net_of(poles, u, v, range)?;
                let far: Vec<Vec<f64>> = net.iter().map(|row| row.iter().map(|(p, _)| dot(*p, way)).collect()).collect();
                let bound = most(&far.iter().map(|row| most(row)).collect::<Vec<_>>());
                let wide = |values: &mut dyn Iterator<Item = f64>| {
                    let (low, high) = values.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
                    high - low
                };
                let along_v = far.iter().map(|row| wide(&mut row.iter().copied())).fold(0.0, f64::max);
                let along_u = (0..far.first()?.len()).map(|k| wide(&mut far.iter().map(|row| row[k]))).fold(0.0, f64::max);
                let (first, last) = (far.first()?, far.last()?);
                let points = vec![([u0, v0], *first.first()?), ([u0, v1], *first.last()?), ([u1, v0], *last.first()?), ([u1, v1], *last.last()?)];
                let ends = if is_product(&net) { rises(&far) } else { [None; 2] };
                Reach { bound, points, across: usize::from(along_v >= along_u), ends }
            }
        };
        if self.offset != 0.0 {
            let (least, most) = self.kind.lean(range, way).unwrap_or((-1.0, 1.0));
            reach.bound += (self.offset * least).max(self.offset * most);
            let at = [0.5 * (u0 + u1), 0.5 * (v0 + v1)];
            let p = self.surface.as_ref()?.value(at[0], at[1]).ok()?;
            reach.points = vec![(at, dot([p.x(), p.y(), p.z()], way))];
            reach.ends = [None; 2];
        }
        reach.bound += self.tolerance;
        reach.points.iter_mut().for_each(|p| p.1 += self.tolerance);
        reach.bound.is_finite().then_some(reach)
    }
}

impl Kind {
    /// A surface, and how far it lies from what is described.
    fn of_surface(s: &Surface) -> (Kind, f64) {
        let arc = |centre: V, x: &Dir, z: &Dir, radius: f64| Line::Arc { centre, x: times(xyz(x), radius), y: times(xyz(z), radius) };
        let kind = match s {
            Surface::RectangularTrimmed(t) => return Kind::of_surface(t.basis_surface()),
            Surface::Offset(o) => {
                return match Kind::of_surface(o.basis_surface()) {
                    (kind, 0.0) => (kind, o.offset()),
                    _ => (Kind::Unknown, 0.0),
                };
            }
            Surface::Sphere(ball) => {
                let at = ball.position();
                let centre = point(at.location());
                Kind::Turned { line: arc(centre, at.x_direction(), at.direction(), ball.radius()), origin: centre, axis: about(at) }
            }
            Surface::Torus(ring) => {
                let at = ring.position();
                let origin = point(at.location());
                let centre = add(origin, times(xyz(at.x_direction()), ring.major_radius()));
                Kind::Turned { line: arc(centre, at.x_direction(), at.direction(), ring.minor_radius()), origin, axis: about(at) }
            }
            Surface::Revolution(r) => match Line::new(r.basis_curve()) {
                Some(line) => Kind::Turned { line, origin: point(r.location()), axis: xyz(r.direction()) },
                None => Kind::Unknown,
            },
            Surface::Bezier(b) => {
                let ends = |degree: i32| Knots::whole(degree as usize);
                net(b.poles(), b.weights(), b.nb_u_poles() as usize, ends(b.u_degree()), ends(b.v_degree()))
            }
            Surface::BSpline(b) => {
                let mut b = b.clone();
                let periodic = [b.is_u_periodic(), b.is_v_periodic()];
                if periodic[0] {
                    b.set_u_not_periodic();
                }
                if periodic[1] {
                    b.set_v_not_periodic();
                }
                let u = Knots { flat: b.u_knot_sequence().to_vec(), degree: b.u_degree() as usize, periodic: periodic[0] };
                let v = Knots { flat: b.v_knot_sequence().to_vec(), degree: b.v_degree() as usize, periodic: periodic[1] };
                net(b.poles(), b.weights(), b.nb_u_poles() as usize, u, v)
            }
            _ => Kind::Unknown,
        };
        (kind, 0.0)
    }

    /// How much the normal (the way of the first parameter x that of the second) of a piece goes along `way`, at least and at
    /// most: 1 where it is all along it. None where the piece is bent too much to say.
    fn lean(&self, range: [Range; 2], way: V) -> Option<(f64, f64)> {
        match self {
            Kind::Net { poles, u, v } => {
                let net = net_of(poles, u, v, range)?;
                if !is_product(&net) {
                    return None;
                }
                let along_u = net.windows(2).flat_map(|r| r[1].iter().zip(&r[0]).map(|(b, a)| sub(b.0, a.0))).collect::<Vec<_>>();
                let along_v: Vec<V> = net.iter().flat_map(|row| row.windows(2).map(|p| sub(p[1].0, p[0].0))).collect();
                let (middle, about) = Kind::normals(&along_u, &along_v)?;
                let lean = dot(middle, way).clamp(-1.0, 1.0).acos();
                Some(((lean + about).min(PI).cos(), (lean - about).max(0.0).cos()))
            }
            Kind::Turned { line, origin, axis } => {
                let poles = line.poles(range[1])?;
                let round: Vec<V> = poles.iter().map(|p| cross(*axis, sub(*p, *origin))).collect();
                let (middle, about) = Kind::normals(&round, &line.ways(range[1], &poles))?;
                // The same all the way round, but turned.
                let far = |way: V| (turned(middle, *axis, range[0], way)[1].clamp(-1.0, 1.0).acos() - about).max(0.0).cos();
                Some((-far(times(way, -1.0)), far(way)))
            }
            _ => None,
        }
    }

    /// The middle of all sums of products of the one way and the other, none of them backwards, and the angle that all of them
    /// keep to it. None for more than a right angle.
    fn normals(one: &[V], other: &[V]) -> Option<(V, f64)> {
        let all = one.iter().flat_map(|a| other.iter().map(|b| cross(*a, *b)));
        let all: Vec<V> = all.filter_map(|n| (length(n) > 0.0).then(|| times(n, 1.0 / length(n)))).collect();
        let sum = all.iter().fold([0.0; 3], |sum, n| add(sum, *n));
        let middle = (length(sum) > 0.0).then(|| times(sum, 1.0 / length(sum)))?;
        let least = all.iter().map(|n| dot(*n, middle)).fold(1.0, f64::min);
        (least > 0.0).then(|| (middle, least.acos()))
    }
}

/// The poles as `Kind::Net` has them: all of the first row, of the second, and so on; the rows go by the first parameter.
fn net(poles: &[Pnt], weights: &[f64], rows: usize, u: Knots, v: Knots) -> Kind {
    let poles = heavy(poles, weights);
    if rows == 0 || rows + u.degree + 1 != u.flat.len() || poles.len() / rows + v.degree + 1 != v.flat.len() {
        return Kind::Unknown;
    }
    Kind::Net { poles, u, v }
}

fn heavy(poles: &[Pnt], weights: &[f64]) -> Vec<Heavy> {
    let weight = |i: usize| weights.get(i).copied().unwrap_or(1.0);
    poles.iter().enumerate().map(|(i, p)| [p.x() * weight(i), p.y() * weight(i), p.z() * weight(i), weight(i)]).collect()
}

/// A pole without its weight. None where the poles hold nothing.
fn light(p: Heavy) -> Option<V> {
    (p[3] > 0.0).then(|| [p[0] / p[3], p[1] / p[3], p[2] / p[3]])
}

/// The end towards which something rises whose slope is from `least` to `most`.
fn end_of(least: f64, most: f64) -> Option<usize> {
    if least > 0.0 {
        Some(1)
    } else if most < 0.0 {
        Some(0)
    } else {
        None
    }
}

/// Whether the weight of each pole is one of its row times one of its column, as in a surface without weights or a turned
/// one. Then the ways from row to row in each column hold the slopes.
fn is_product(net: &[Vec<(V, f64)>]) -> bool {
    let corner = net[0][0].1;
    net.iter().all(|row| row.iter().zip(&net[0]).all(|(p, top)| (p.1 * corner - row[0].1 * top.1).abs() <= 1e-12 * corner * p.1))
}

/// The end of each parameter's range towards which all poles rise.
fn rises(far: &[Vec<f64>]) -> [Option<usize>; 2] {
    let slopes = |steps: &mut dyn Iterator<Item = f64>| {
        let (least, most) = steps.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
        end_of(least, most)
    };
    [
        slopes(&mut far.windows(2).flat_map(|r| r[1].iter().zip(&r[0]).map(|(b, a)| b - a))),
        slopes(&mut far.iter().flat_map(|row| row.windows(2).map(|p| p[1] - p[0]))),
    ]
}

fn net_of(poles: &[Heavy], u: &Knots, v: &Knots, range: [Range; 2]) -> Option<Vec<Vec<(V, f64)>>> {
    let row = v.flat.len() - v.degree - 1;
    // The rows of poles for this part of v; of those, each column for this part of u.
    let first = u.span(range[0])? - u.degree;
    let rows: Vec<Vec<Heavy>> =
        (first..=first + u.degree).map(|i| v.poles_of_part(poles.get(i * row..(i + 1) * row)?, range[1])).collect::<Option<_>>()?;
    let mut net = vec![Vec::with_capacity(v.degree + 1); u.degree + 1];
    for k in 0..=v.degree {
        let column: Vec<Heavy> = rows.iter().map(|r| r[k]).collect();
        for (row, p) in net.iter_mut().zip(u.poles_from(&column, range[0])?) {
            row.push((light(p)?, p[3]));
        }
    }
    Some(net)
}

impl Knots {
    /// Those of a Bezier curve.
    fn whole(degree: usize) -> Knots {
        let flat = (0..2 * degree + 2).map(|i| if i <= degree { 0.0 } else { 1.0 }).collect();
        Knots { flat, degree, periodic: false }
    }

    fn ends(&self) -> Range {
        [self.flat[self.degree], self.flat[self.flat.len() - 1 - self.degree]]
    }

    /// `range` without what lies beyond the ends.
    fn within(&self, [a, b]: Range) -> Range {
        let [first, last] = self.ends();
        if self.periodic { [a, b] } else { [a.clamp(first, last), b.clamp(first, last)] }
    }

    /// Where `range` is to be cut so that one polynomial tells of each piece.
    fn cuts(&self, [a, b]: Range) -> Vec<f64> {
        let [first, last] = self.ends();
        let period = last - first;
        let rounds = if self.periodic { ((a - first) / period).floor() as i64..=((b - first) / period).floor() as i64 } else { 0..=0 };
        let mut cuts = vec![a];
        for round in rounds {
            let shift = round as f64 * period;
            for k in &self.flat[self.degree..self.flat.len() - self.degree] {
                if k + shift > cuts[cuts.len() - 1] && k + shift < b {
                    cuts.push(k + shift);
                }
            }
        }
        cuts.push(b);
        cuts
    }

    /// `range` moved by whole periods to between the ends.
    fn moved(&self, [a, b]: Range) -> Range {
        let [first, last] = self.ends();
        if !self.periodic {
            return [a, b];
        }
        let shift = ((0.5 * (a + b) - first) / (last - first)).floor() * (last - first);
        [a - shift, b - shift]
    }

    /// The number of the last knot before the middle of `range`.
    fn span(&self, range: Range) -> Option<usize> {
        let [a, b] = self.moved(range);
        let middle = 0.5 * (a + b);
        let (first, last) = (self.degree, self.flat.len().checked_sub(self.degree + 2)?);
        let mut span = (self.flat.partition_point(|k| *k <= middle)).checked_sub(1)?.clamp(first, last);
        while span > first && self.flat[span + 1] <= self.flat[span] {
            occt_parallel::tick();
            span -= 1;
        }
        Some(span)
    }

    fn poles_of_part(&self, all: &[Heavy], range: Range) -> Option<Vec<Heavy>> {
        let first = self.span(range)? - self.degree;
        self.poles_from(all.get(first..=first + self.degree)?, range)
    }

    /// The poles of the same polynomial as a Bezier curve on `range`: the i-th is its polar form with the end taken i times
    /// and the start for the rest. `near`: the poles that count there.
    fn poles_from(&self, near: &[Heavy], range: Range) -> Option<Vec<Heavy>> {
        let (span, p) = (self.span(range)?, self.degree);
        let [a, b] = self.moved(range);
        let mut out = Vec::with_capacity(p + 1);
        for ends in 0..=p {
            let mut d = near.to_vec();
            for r in 1..=p {
                let x = if r <= ends { b } else { a };
                for j in (r..=p).rev() {
                    let (from, to) = (self.flat[span + j - p], self.flat[span + 1 + j - r]);
                    let part = (x - from) / (to - from);
                    d[j] = [0, 1, 2, 3].map(|k| (1.0 - part) * d[j - 1][k] + part * d[j][k]);
                }
            }
            out.push(d[p]);
        }
        Some(out)
    }
}

impl Line {
    fn new(c: &Curve) -> Option<Line> {
        let oval = |at: &occt_gp::Ax2, a: f64, b: f64| Line::Arc { centre: point(at.location()), x: times(xyz(at.x_direction()), a), y: times(xyz(at.y_direction()), b) };
        Some(match c {
            Curve::Trimmed(t) => return Line::new(t.basis_curve()),
            Curve::Line(l) => Line::Straight { from: point(l.position().location()), way: xyz(l.position().direction()) },
            Curve::Circle(c) => oval(c.position(), c.radius(), c.radius()),
            Curve::Ellipse(e) => oval(e.position(), e.major_radius(), e.minor_radius()),
            Curve::Bezier(b) => Line::Spline { poles: heavy(b.poles(), &b.weights()), knots: Knots::whole(b.degree() as usize) },
            Curve::BSpline(b) => {
                let periodic = b.is_periodic();
                let mut b = b.clone();
                if periodic {
                    b.set_not_periodic();
                }
                let knots = Knots { flat: b.knot_sequence().to_vec(), degree: b.degree() as usize, periodic };
                let poles = heavy(b.poles(), &b.weights());
                if poles.len() + knots.degree + 1 != knots.flat.len() {
                    return None;
                }
                Line::Spline { poles, knots }
            }
            Curve::Offset(o) => Line::Beside { line: Box::new(Line::new(o.basis_curve())?), by: o.offset(), about: xyz(o.direction()) },
            _ => return None,
        })
    }

    fn within(&self, range: Range) -> Range {
        match self {
            Line::Spline { knots, .. } => knots.within(range),
            Line::Beside { line, .. } => line.within(range),
            _ => range,
        }
    }

    fn cuts(&self, [a, b]: Range) -> Vec<f64> {
        match self {
            Line::Straight { .. } => vec![a, b],
            Line::Arc { .. } => {
                let nb = ((b - a) / FRAC_PI_2).ceil().max(1.0);
                (0..=nb as usize).map(|i| if i as f64 == nb { b } else { a + (b - a) * i as f64 / nb }).collect()
            }
            Line::Spline { knots, .. } => knots.cuts([a, b]),
            Line::Beside { line, .. } => line.cuts([a, b]),
        }
    }

    /// Every way along a piece is a sum of these, none of them backwards. `poles`: of the piece.
    fn ways(&self, [a, b]: Range, poles: &[V]) -> Vec<V> {
        match self {
            Line::Straight { way, .. } => vec![*way],
            Line::Arc { x, y, .. } => [a, b].map(|t| sub(times(*y, t.cos()), times(*x, t.sin()))).to_vec(),
            // (From each pole to the next: of a curve with weights the ways between any two are sums of these.)
            Line::Spline { .. } => poles.windows(2).map(|p| sub(p[1], p[0])).collect(),
            // (On the inner side of a sharp bend it goes the other way: both count.)
            Line::Beside { line, .. } => {
                let ways = line.poles([a, b]).map_or_else(Vec::new, |poles| line.ways([a, b], &poles));
                ways.iter().flat_map(|w| [*w, times(*w, -1.0)]).collect()
            }
        }
    }

    /// Points that hold a piece between them; the first and the last are its ends.
    fn poles(&self, [a, b]: Range) -> Option<Vec<V>> {
        match self {
            Line::Straight { from, way } => Some([a, b].map(|t| add(*from, times(*way, t))).to_vec()),
            Line::Arc { centre, x, y } => {
                let at = |t: f64, by: f64| add(*centre, add(times(*x, by * t.cos()), times(*y, by * t.sin())));
                // The tangents at both ends meet above the middle.
                Some(vec![at(a, 1.0), at(0.5 * (a + b), 1.0 / (0.5 * (b - a)).cos()), at(b, 1.0)])
            }
            Line::Spline { poles, knots } => knots.poles_of_part(poles, [a, b])?.into_iter().map(light).collect(),
            Line::Beside { line, by, about } => {
                let near = line.poles([a, b])?;
                let [first, others @ .., last] = &corners_of_ways(&line.ways([a, b], &near), *about)?[..] else { return None };
                let beside = |p: &V, side: &V| add(*p, times(*side, *by));
                let between = near.iter().flat_map(|p| others.iter().map(|side| beside(p, side)));
                Some(std::iter::once(beside(near.first()?, first)).chain(between).chain([beside(near.last()?, last)]).collect())
            }
        }
    }
}

/// The ways to the side, each `way` x `about` and of length 1, of a line that goes along sums of `ways`: that at its start,
/// points that hold all of them between them, that at its end.
fn corners_of_ways(ways: &[V], about: V) -> Option<Vec<V>> {
    let sides: Vec<V> = ways.iter().map(|w| cross(*w, about)).filter(|n| length(*n) > 0.0).collect();
    let [first, last] = [sides.first()?, sides.last()?].map(|n| times(*n, 1.0 / length(*n)));
    let across = times(cross(about, first), 1.0 / length(about));
    let angles = sides.iter().map(|n| dot(*n, across).atan2(dot(*n, first)));
    let (least, most) = angles.fold((0.0, 0.0), |(a, b): (f64, f64), x| (a.min(x), b.max(x)));
    let at = |angle: f64, far: f64| add(times(first, far * angle.cos()), times(across, far * angle.sin()));
    let half = 0.5 * (most - least);
    let between = if half < 1.0 {
        // The tangents at both ends of the arc meet above its middle.
        vec![at(least, 1.0), at(least + half, 1.0 / half.cos()), at(most, 1.0)]
    } else {
        (0..4).map(|i| at(FRAC_PI_2 * f64::from(i), 2f64.sqrt())).collect()
    };
    Some([vec![first], between, vec![last]].concat())
}

/// Where a point turned about an axis through the origin by angles of a range goes farthest along `way`, and how far.
fn turned(p: V, axis: V, [from, to]: Range, way: V) -> [f64; 2] {
    let along = dot(p, axis);
    let out = sub(p, times(axis, along));
    let (c, s, base) = (dot(out, way), dot(cross(axis, out), way), along * dot(axis, way));
    let far = |u: f64| base + c * u.cos() + s * u.sin();
    let best = s.atan2(c);
    let best = best + ((from - best) / (2.0 * PI)).ceil() * 2.0 * PI;
    if best <= to {
        [best, base + c.hypot(s)]
    } else if far(from) > far(to) {
        [from, far(from)]
    } else {
        [to, far(to)]
    }
}

fn most(values: &[f64]) -> f64 {
    values.iter().copied().fold(f64::NEG_INFINITY, f64::max)
}

fn point(p: &Pnt) -> V {
    [p.x(), p.y(), p.z()]
}

fn xyz(d: &Dir) -> V {
    [d.x(), d.y(), d.z()]
}

/// The axis about which the first parameter of a ball or a ring turns: the other way in a left-handed frame.
fn about(at: &occt_gp::Ax3) -> V {
    times(xyz(at.direction()), if at.direct() { 1.0 } else { -1.0 })
}
