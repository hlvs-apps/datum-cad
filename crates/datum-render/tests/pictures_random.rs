//! Random scenes against an answer that needs no kernel and no renderer: every pixel of a flat
//! picture is asked of the solids themselves, as intervals along its line of sight, and the shaded
//! picture of the same view has to have the light and the paper in the same places.
//!
//! `DATUM_RENDER_SEED` and `DATUM_RENDER_SEEDS` choose other scenes and more of them,
//! `DATUM_RENDER_EXPLAIN` tells what is around a wrong pixel.

use datum_core::geom::display::{DisplayFace, FaceSurface};
use datum_core::geom::{GeometryBackend, Handle};
use datum_occt::OcctBackend;
use datum_render::pictures::{IdColored, Painter, RenderView};

type V = [f64; 3];

fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn add(a: V, b: V, k: f64) -> V {
    [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]]
}
fn unit(a: V) -> V {
    let l = dot(a, a).sqrt();
    a.map(|x| x / l)
}
/// `v` turned about the unit axis `k`.
fn turn(v: V, k: V, angle: f64) -> V {
    let (s, c) = angle.sin_cos();
    let a = add(v.map(|x| x * c), cross(k, v), s);
    add(a, k, dot(k, v) * (1.0 - c))
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    fn direction(&mut self) -> V {
        loop {
            let v = [0; 3].map(|_| self.within(-1.0, 1.0));
            if (0.01..1.0).contains(&dot(v, v)) {
                return unit(v);
            }
        }
    }
}

/// Convex, in a frame of its own.
#[derive(Clone, Copy, Debug)]
enum Kind {
    Box(V),
    /// Radius below, radius above, height.
    Cone(f64, f64, f64),
    Ball(f64),
}

#[derive(Clone, Copy, Debug)]
struct Primitive {
    kind: Kind,
    axis: V,
    angle: f64,
    shift: V,
}

const NEVER: [f64; 2] = [f64::INFINITY, f64::NEG_INFINITY];

impl Primitive {
    fn build(&self, b: &mut OcctBackend) -> Handle {
        let raw = match self.kind {
            Kind::Box([x, y, z]) => b.box3(x, y, z),
            Kind::Cone(r, s, h) if r == s => b.cylinder(2.0 * r, h),
            Kind::Cone(r, s, h) => b.cone(2.0 * r, 2.0 * s, h),
            Kind::Ball(r) => b.sphere(2.0 * r),
        };
        let [x, y, z] = self.axis;
        let turned = match self.angle {
            0.0 => raw,
            angle => raw.and_then(|h| b.rotate(h, x, y, z, angle)),
        };
        let [x, y, z] = self.shift;
        (turned.and_then(|h| b.translate(h, x, y, z))).expect("a primitive")
    }

    /// Where the line `o + t d` is inside.
    fn inside(&self, o: V, d: V) -> [f64; 2] {
        let o = turn(add(o, self.shift, -1.0), self.axis, -self.angle);
        let d = turn(d, self.axis, -self.angle);
        let slab = |o: f64, d: f64, lo: f64, hi: f64| {
            if d.abs() < 1e-14 {
                return if (lo..=hi).contains(&o) {
                    [f64::NEG_INFINITY, f64::INFINITY]
                } else {
                    NEVER
                };
            }
            let (a, b) = ((lo - o) / d, (hi - o) / d);
            [a.min(b), a.max(b)]
        };
        let both = |a: [f64; 2], b: [f64; 2]| [a[0].max(b[0]), a[1].min(b[1])];
        match self.kind {
            Kind::Box(s) => (0..3).fold([f64::NEG_INFINITY, f64::INFINITY], |i, k| {
                both(i, slab(o[k], d[k], 0.0, s[k]))
            }),
            Kind::Ball(r) => {
                let (b, c) = (dot(o, d), dot(o, o) - r * r);
                let q = b * b - c;
                if q <= 0.0 {
                    return NEVER;
                }
                [-b - q.sqrt(), -b + q.sqrt()]
            }
            Kind::Cone(r, s, h) => {
                let ends = slab(o[2], d[2], 0.0, h);
                // x^2 + y^2 <= (r + m z)^2, a convex part of which lies between the ends.
                let m = (s - r) / h;
                let at = r + m * o[2];
                let a = d[0] * d[0] + d[1] * d[1] - m * m * d[2] * d[2];
                let b = o[0] * d[0] + o[1] * d[1] - m * d[2] * at;
                let c = o[0] * o[0] + o[1] * o[1] - at * at;
                let whole = [f64::NEG_INFINITY, f64::INFINITY];
                let wall: Vec<[f64; 2]> = if a.abs() < 1e-14 {
                    if b.abs() < 1e-14 {
                        vec![if c <= 0.0 { whole } else { NEVER }]
                    } else {
                        let t = -c / (2.0 * b);
                        vec![if b > 0.0 {
                            [f64::NEG_INFINITY, t]
                        } else {
                            [t, f64::INFINITY]
                        }]
                    }
                } else {
                    let q = b * b - a * c;
                    if q <= 0.0 {
                        vec![if a > 0.0 { NEVER } else { whole }]
                    } else {
                        let (t, u) = ((-b - q.sqrt()) / a, (-b + q.sqrt()) / a);
                        let (t, u) = (t.min(u), t.max(u));
                        if a > 0.0 {
                            vec![[t, u]]
                        } else {
                            vec![[f64::NEG_INFINITY, t], [u, f64::INFINITY]]
                        }
                    }
                };
                // Of the two halves of the double cone the ends cut out one.
                let parts = wall.into_iter().map(|w| both(w, ends));
                let best = parts.max_by(|a, b| (a[1] - a[0]).total_cmp(&(b[1] - b[0])));
                best.unwrap_or(NEVER)
            }
        }
    }

    /// A ball around it.
    fn sphere(&self) -> (V, f64) {
        let (middle, r) = match self.kind {
            Kind::Box(s) => (s.map(|x| 0.5 * x), 0.5 * dot(s, s).sqrt()),
            Kind::Cone(r, s, h) => ([0.0, 0.0, 0.5 * h], r.max(s).hypot(0.5 * h)),
            Kind::Ball(r) => ([0.0; 3], r),
        };
        (add(turn(middle, self.axis, self.angle), self.shift, 1.0), r)
    }
}

/// The first primitive with others added and taken away one after another.
struct Solid {
    first: Primitive,
    then: Vec<(bool, Primitive)>,
    /// The plane through the origin it is mirrored on when it is done.
    mirror: Option<V>,
    /// Then it is turned and shifted as a whole.
    moved: Option<(V, f64, V)>,
}

impl Solid {
    fn build(&self, b: &mut OcctBackend) -> Option<Handle> {
        let mut h = self.first.build(b);
        for (more, p) in &self.then {
            let other = p.build(b);
            h = match more {
                true => b.fuse(h, other),
                false => b.cut(h, other),
            }
            .ok()?;
        }
        if let Some([x, y, z]) = self.mirror {
            h = b.mirror(h, x, y, z).ok()?;
        }
        if let Some((axis, angle, shift)) = self.moved {
            h = b.locate(h, axis, angle, shift).ok()?;
        }
        Some(h)
    }

    /// Where a point of the finished solid was before it was mirrored and moved; `at` is 0 for a
    /// direction.
    fn back(&self, mut p: V, at: f64) -> V {
        if let Some((axis, angle, shift)) = self.moved {
            p = turn(add(p, shift, -at), axis, -angle);
        }
        if let Some(n) = self.mirror {
            p = add(p, n, -2.0 * dot(p, n));
        }
        p
    }

    /// Where a point of the solid is when that is finished.
    fn place(&self, mut p: V) -> V {
        if let Some(n) = self.mirror {
            p = add(p, n, -2.0 * dot(p, n));
        }
        if let Some((axis, angle, shift)) = self.moved {
            p = add(turn(p, axis, angle), shift, 1.0);
        }
        p
    }

    /// The stretches of the line that are inside, in order.
    fn inside(&self, o: V, d: V) -> Vec<[f64; 2]> {
        let (o, d) = (self.back(o, 1.0), self.back(d, 0.0));
        let real = |i: [f64; 2]| (i[1] > i[0]).then_some(i);
        let mut all: Vec<[f64; 2]> = real(self.first.inside(o, d)).into_iter().collect();
        for (more, p) in &self.then {
            let Some(other) = real(p.inside(o, d)) else {
                continue;
            };
            if *more {
                all.push(other);
                all.sort_by(|a, b| a[0].total_cmp(&b[0]));
                let mut joined: Vec<[f64; 2]> = Vec::new();
                for i in all {
                    match joined.last_mut() {
                        Some(last) if last[1] >= i[0] => last[1] = last[1].max(i[1]),
                        _ => joined.push(i),
                    }
                }
                all = joined;
            } else {
                let without = all.into_iter().flat_map(|i| {
                    [[i[0], i[1].min(other[0])], [i[0].max(other[1]), i[1]]]
                        .into_iter()
                        .filter(|i| i[1] > i[0])
                });
                all = without.collect();
            }
        }
        all
    }
}

fn primitive(r: &mut Rng, size: f64, at: V, straight: bool) -> Primitive {
    let some = |r: &mut Rng| {
        let v = r.within(0.15, 1.0) * size;
        // Round numbers meet in the same planes.
        if straight {
            (v / size * 8.0).ceil() / 8.0 * size
        } else {
            v
        }
    };
    let kind = match r.below(5) {
        0 | 1 => Kind::Box([some(r), some(r), some(r)]),
        2 => {
            let radius = 0.5 * some(r);
            Kind::Cone(radius, radius, some(r))
        }
        3 => {
            let (a, b) = (0.5 * some(r), 0.5 * some(r));
            Kind::Cone(a, if a == b { 0.5 * b } else { b }, some(r))
        }
        _ => Kind::Ball(0.5 * some(r)),
    };
    let (axis, angle) = match straight {
        true => {
            let axis = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]][r.below(3)];
            (axis, std::f64::consts::FRAC_PI_2 * r.below(4) as f64)
        }
        false => (r.direction(), r.within(0.0, 6.0)),
    };
    let off = |r: &mut Rng| {
        let v = r.within(-0.4, 0.4);
        size * if straight { (v * 8.0).round() / 8.0 } else { v }
    };
    let shift = [at[0] + off(r), at[1] + off(r), at[2] + off(r)];
    Primitive {
        kind,
        axis,
        angle,
        shift,
    }
}

/// How far `p` is from a surface.
fn off(f: &FaceSurface, p: V) -> f64 {
    match f {
        FaceSurface::Plane { origin, normal } => dot(add(p, *origin, -1.0), unit(*normal)).abs(),
        FaceSurface::Cylinder {
            origin,
            axis,
            radius,
            ..
        } => {
            let w = add(p, *origin, -1.0);
            let c = cross(w, unit(*axis));
            (dot(c, c).sqrt() - radius).abs()
        }
        FaceSurface::Sphere { center, radius, .. } => {
            let w = add(p, *center, -1.0);
            (dot(w, w).sqrt() - radius).abs()
        }
        // Of a cone the box has to do.
        _ => 0.0,
    }
}

/// What may be seen at a point of the picture: the colours of everything that comes first there.
#[derive(Debug, PartialEq)]
enum Seen {
    Nothing,
    /// Which item, and where.
    Item(usize, V, bool),
    /// Too close to call.
    Several,
}

struct Case {
    solids: Vec<Solid>,
    clip: Option<(V, f64)>,
    size: f64,
}

impl Case {
    fn seen(&self, o: V, d: V, near: f64) -> Seen {
        let mut first: Vec<(f64, usize, bool)> = Vec::new();
        for (i, s) in self.solids.iter().enumerate() {
            let mut all = s.inside(o, d);
            // Nothing is as thin as that, but what two surfaces in one place leave of rounding.
            let hair = 1e-6 * self.size;
            all.retain(|i| i[1] - i[0] > hair);
            // Where the cut goes in, if it does.
            let mut from_cut = f64::NEG_INFINITY;
            if let Some((n, offset)) = self.clip {
                let l = dot(n, n).sqrt();
                let (n, offset) = (n.map(|x| x / l), offset / l);
                let (h, rise) = (dot(n, o) - offset, dot(n, d));
                let kept = if rise.abs() < 1e-12 {
                    if h > 0.0 {
                        NEVER
                    } else {
                        [f64::NEG_INFINITY, f64::INFINITY]
                    }
                } else if rise > 0.0 {
                    [f64::NEG_INFINITY, -h / rise]
                } else {
                    from_cut = -h / rise;
                    [-h / rise, f64::INFINITY]
                };
                all = (all.iter())
                    // A face that lies in the plane is what shows there.
                    .map(|i| match (i[0] - kept[0]).abs() < hair {
                        true => *i,
                        false => [i[0].max(kept[0]), i[1]],
                    })
                    .map(|i| [i[0], i[1].min(kept[1])])
                    .filter(|i| i[1] - i[0] > hair)
                    .collect();
            }
            if let Some(i0) = all.first() {
                first.push((i0[0], i, i0[0] == from_cut));
            }
        }
        first.sort_by(|a, b| a.0.total_cmp(&b.0));
        match first[..] {
            [] => Seen::Nothing,
            [(t, ..), (u, ..), ..] if u - t < near => Seen::Several,
            [(t, i, cut), ..] => Seen::Item(i, add(o, d, t), cut),
        }
    }
}

struct Outcome {
    /// Pixels where nothing is seen, a face of a shape of one colour, a face with a colour of its
    /// own, a cut surface.
    kinds: [usize; 4],
    asked: usize,
    wrong: Vec<String>,
}

#[allow(clippy::too_many_lines)]
fn run(seed: u64, painter: &mut Painter, b: &mut OcctBackend) -> Option<Outcome> {
    let mut r = Rng(seed.wrapping_mul(0x1234_5678_9abc_def1));
    let size = [10.0, 40.0, 0.5, 2000.0, 100.0, 5.0][r.below(6)];
    let straight = r.below(2) == 0;
    let home = match r.below(4) {
        0 => [0; 3].map(|_| size * r.within(-30.0, 30.0)),
        _ => [0.0; 3],
    };
    let mut solids = Vec::new();
    for _ in 0..1 + r.below(3) {
        let at = [0; 3].map(|_| size * r.within(-0.6, 0.6));
        let at = add(home, at, 1.0);
        let first = primitive(&mut r, size, at, straight);
        let then = (0..r.below(4))
            .map(|_| (r.below(3) == 0, primitive(&mut r, 0.8 * size, at, straight)))
            .collect();
        let near = home == [0.0; 3];
        let mirror = (r.below(4) == 0 && near).then(|| match straight {
            true => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]][r.below(3)],
            false => r.direction(),
        });
        let moved = (r.below(4) == 0 && near).then(|| {
            let shift = [0; 3].map(|_| size * r.within(-0.5, 0.5));
            match straight {
                true => ([0.0, 0.0, 1.0], std::f64::consts::FRAC_PI_2, [0.0; 3]),
                false => (r.direction(), r.within(0.0, 6.0), shift),
            }
        });
        solids.push(Solid {
            first,
            then,
            mirror,
            moved,
        });
    }
    let mut items: Vec<IdColored> = Vec::new();
    let mut faces: Vec<Vec<DisplayFace>> = Vec::new();
    let mut kept = Vec::new();
    let each = r.below(2) == 0;
    let mut color = 0u32;
    let mut next = || {
        color += 1;
        let n = color * 4_099 % 0x00ff_fffe;
        [(n >> 16) as u8, (n >> 8) as u8, n as u8]
    };
    for s in solids {
        // The kernel may refuse a boolean, or nothing may be left of a solid.
        let Some(shape) = s.build(b) else { continue };
        if !b.volume(shape).is_ok_and(|v| v > 1e-6 * size.powi(3)) {
            continue;
        }
        let made = b
            .display_meshes(&[shape], &|_| 0.01 * size)
            .remove(0)
            .ok()?;
        let mut there = made.mesh.faces.clone();
        for f in &mut there {
            // The faces' own frame is not the design's when the body was moved as a whole.
            let place = |p: V| std::array::from_fn(|k| dot(made.at.rot[k], p) + made.at.trans[k]);
            let turned = |p: V| std::array::from_fn(|k| dot(made.at.rot[k], p));
            match &mut f.surface {
                FaceSurface::Plane { origin, normal } => {
                    (*origin, *normal) = (place(*origin), turned(*normal));
                }
                FaceSurface::Cylinder { origin, axis, .. } => {
                    (*origin, *axis) = (place(*origin), turned(*axis));
                }
                FaceSurface::Sphere { center, .. } => *center = place(*center),
                _ => {}
            }
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for i in 0..8 {
                let c = std::array::from_fn(|k| match i >> k & 1 {
                    0 => f.bbox_min[k],
                    _ => f.bbox_max[k],
                });
                let c = place(c);
                for k in 0..3 {
                    lo[k] = lo[k].min(c[k]);
                    hi[k] = hi[k].max(c[k]);
                }
            }
            (f.bbox_min, f.bbox_max) = (lo, hi);
        }
        items.push(IdColored {
            shape,
            colors: match each {
                true => there.iter().map(|_| next()).collect(),
                false => vec![next()],
            },
        });
        faces.push(there);
        kept.push(s);
    }
    if items.is_empty() {
        return None;
    }
    let ends = |k: usize| {
        let all = (kept.iter()).flat_map(|s| {
            let more = s.then.iter().filter(|t| t.0).map(|t| &t.1);
            (std::iter::once(&s.first).chain(more)).map(|p| {
                let (c, r) = p.sphere();
                (s.place(c), r)
            })
        });
        let all: Vec<(V, f64)> = all.collect();
        let lo = all
            .iter()
            .map(|(c, r)| c[k] - r)
            .fold(f64::INFINITY, f64::min);
        let hi = all
            .iter()
            .map(|(c, r)| c[k] + r)
            .fold(f64::NEG_INFINITY, f64::max);
        (lo, hi)
    };
    let around = [ends(0), ends(1), ends(2)];
    let middle = around.map(|(lo, hi)| 0.5 * (lo + hi));
    let extent = around
        .map(|(lo, hi)| hi - lo)
        .into_iter()
        .fold(0.0, f64::max);
    let clip = match r.below(3) {
        0 => None,
        _ => {
            let n = match straight {
                true => {
                    let mut n = [0.0; 3];
                    n[r.below(3)] = [1.0, -1.0, 2.5][r.below(3)];
                    n
                }
                false => r.direction(),
            };
            let mut p = middle;
            for (k, x) in p.iter_mut().enumerate() {
                *x += extent * r.within(-0.25, 0.25);
                if straight {
                    // Often right on a face.
                    *x = home[k] + ((*x - home[k]) / size * 8.0).round() / 8.0 * size;
                }
            }
            Some((n, dot(n, p)))
        }
    };
    let direction = match r.below(3) {
        0 => {
            let mut d = [0.0; 3];
            d[r.below(3)] = [1.0, -1.0][r.below(2)];
            d
        }
        _ => r.direction(),
    };
    let up = r.direction();
    let zoom = [1.6, 1.1, 0.5, 0.1][r.below(4)];
    let center = std::array::from_fn(|k| middle[k] + (0.2 * extent) * r.within(-1.0, 1.0));
    let height = extent * zoom;
    let (w, h) = [(96u32, 72u32), (61, 90), (128, 40)][r.below(3)];
    let view = RenderView {
        direction,
        up,
        frame: Some((center, height)),
        clip,
        flat: true,
    };
    let case = Case {
        solids: kept,
        clip,
        size,
    };
    let rgb = match painter.render_ids(b, &items, &view, w, h) {
        Ok(rgb) => rgb,
        Err(e) => {
            return Some(Outcome {
                kinds: [0; 4],
                asked: 1,
                wrong: vec![format!("seed {seed}: {}", e.message)],
            })
        }
    };
    let back = unit(direction.map(|x| -x));
    let right = unit(cross(up, back));
    let top = cross(back, right);
    let px = height / f64::from(h);
    let forward = back.map(|x| -x);
    // The mesh may lie half a pixel, or 0.005 mm, beside the shape.
    let room = 1.0 + (0.5_f64).max(0.005 / px) + 1e-6 * dot(home, home).sqrt() / px;
    let near = 1e-3 * extent + 2.0 * px;
    // The same in light: a colour each that can be told from its shades.
    let bright = |i: usize| [[250, 130, 90], [90, 250, 130], [130, 90, 250]][i];
    let lit: Vec<IdColored> = (items.iter().enumerate())
        .map(|(i, item)| IdColored {
            shape: item.shape,
            colors: vec![bright(i)],
        })
        .collect();
    let lit = match painter.render_ids(
        b,
        &lit,
        &RenderView {
            flat: false,
            ..view
        },
        w,
        h,
    ) {
        Ok(rgb) => rgb,
        Err(e) => {
            return Some(Outcome {
                kinds: [0; 4],
                asked: 1,
                wrong: vec![format!("seed {seed}, shaded: {}", e.message)],
            })
        }
    };
    let mut out = Outcome {
        kinds: [0; 4],
        asked: 0,
        wrong: Vec::new(),
    };
    for y in 0..h {
        for x in 0..w {
            let at = |dx: f64, dy: f64| {
                let a = (f64::from(x) + 0.5 - 0.5 * f64::from(w) + dx) * px;
                let c = (0.5 * f64::from(h) - f64::from(y) - 0.5 + dy) * px;
                let o = add(add(center, right, a), top, c);
                case.seen(add(o, forward, -4.0 * extent), forward, near)
            };
            let seen = at(0.0, 0.0);
            let kind = |s: &Seen| match s {
                Seen::Nothing => Some((usize::MAX, false)),
                Seen::Item(i, _, cut) => Some((*i, *cut)),
                Seen::Several => None,
            };
            let Some(want) = kind(&seen) else { continue };
            let steady = (0..12).all(|k| {
                let (s, c) = (f64::from(k) * std::f64::consts::TAU / 12.0).sin_cos();
                kind(&at(room * c, room * s)) == Some(want)
                    && kind(&at(0.5 * room * s, 0.5 * room * c)) == Some(want)
            });
            if !steady {
                continue;
            }
            let i = 3 * (y * w + x) as usize;
            let got = [rgb[i], rgb[i + 1], rgb[i + 2]];
            let good = match &seen {
                Seen::Nothing => got == [255; 3],
                Seen::Several => true,
                Seen::Item(i, _, _) if items[*i].colors.len() == 1 => got == items[*i].colors[0],
                Seen::Item(_, _, true) => got == [255; 3],
                Seen::Item(i, p, false) => {
                    // The faces the point may lie on.
                    let slack = near.max(4.0 * px);
                    let on = |f: &DisplayFace| {
                        (0..3)
                            .all(|k| f.bbox_min[k] - slack <= p[k] && p[k] <= f.bbox_max[k] + slack)
                            && off(&f.surface, *p) < 1e-6 * case.size + 1e-7 * extent
                    };
                    let fits: Vec<usize> = (0..faces[*i].len())
                        .filter(|f| on(&faces[*i][*f]))
                        .collect();
                    if fits.is_empty() {
                        false
                    } else {
                        // Beside an edge its neighbours may be seen.
                        let all = |dx: f64, dy: f64| match at(dx, dy) {
                            Seen::Item(j, q, false) if j == *i => (faces[*i].iter().enumerate())
                                .filter(|(_, f)| {
                                    off(&f.surface, q) < 1e-6 * case.size + 1e-7 * extent
                                })
                                .map(|(k, _)| items[*i].colors[k])
                                .collect::<Vec<_>>(),
                            _ => Vec::new(),
                        };
                        fits.iter().any(|f| items[*i].colors[*f] == got)
                            || (0..8).any(|k| {
                                let (s, c) = (f64::from(k) * std::f64::consts::TAU / 8.0).sin_cos();
                                all(room * c, room * s).contains(&got)
                            })
                    }
                }
            };
            out.asked += 1;
            out.kinds[match &seen {
                Seen::Item(_, _, true) => 3,
                Seen::Item(i, ..) if items[*i].colors.len() == 1 => 1,
                Seen::Item(..) => 2,
                _ => 0,
            }] += 1;
            // Lines are in front of faces, two pixels wide; beside them the light is seen. It is
            // never as weak as in the inside of a part.
            let shade = |x: u32, y: u32| {
                let i = 3 * (y * w + x) as usize;
                [lit[i], lit[i + 1], lit[i + 2]].map(f64::from)
            };
            let fits = |x: u32, y: u32| match &seen {
                Seen::Item(i, _, cut) => {
                    let (own, is) = (bright(*i).map(f64::from), shade(x, y));
                    let least = if *cut { 0.5 } else { 0.62 };
                    let top = (0..3).fold(0, |a, k| if own[k] > own[a] { k } else { a });
                    let k = is[top] / own[top];
                    let whiter = 255.0 * 0.15;
                    (least..1.03).contains(&k)
                        && (0..3).all(|c| {
                            is[c] >= k.min(1.0) * own[c] - 4.0
                                && is[c] <= k.min(1.0) * own[c] + whiter
                        })
                }
                _ => shade(x, y) == [255.0; 3],
            };
            let around = |x: u32, y: u32| {
                let near = |v: u32, end: u32| v.saturating_sub(2)..(v + 3).min(end);
                near(y, h).any(|v| near(x, w).any(|u| fits(u, v)))
            };
            // Where nothing is near, nothing is drawn, not even a part of a pixel.
            let bare = seen == Seen::Nothing
                && shade(x, y) != [255.0; 3]
                && (0..60).all(|k| {
                    let (s, c) = (f64::from(k) * std::f64::consts::TAU / 20.0).sin_cos();
                    let out = room + f64::from(1 + k / 20) * 1.5;
                    at(out * c, out * s) == Seen::Nothing
                });
            let good_light = !bare && around(x, y);
            if good && !good_light {
                let is = shade(x, y);
                out.wrong.push(format!(
                    "seed {seed} pixel {x},{y}, shaded: {is:?}, {seen:?}"
                ));
            }
            if !good && std::env::var_os("DATUM_RENDER_EXPLAIN").is_some() {
                for dy in -3..=3 {
                    for dx in -3..=3 {
                        println!("{dx},{dy}: {:?}", at(f64::from(dx), f64::from(dy)));
                    }
                }
                if let Seen::Item(i, p, _) = &seen {
                    for (f, c) in faces[*i].iter().zip(&items[*i].colors) {
                        let (lo, hi) = (f.bbox_min, f.bbox_max);
                        println!(
                            "{c:?} {} {:?} {lo:?} {hi:?}",
                            off(&f.surface, *p),
                            f.surface
                        );
                    }
                    println!("px {px} size {size} {view:?}");
                }
            }
            if !good && out.wrong.len() < 100_000 {
                out.wrong
                    .push(format!("seed {seed} pixel {x},{y}: {got:?}, {seen:?}"));
            }
        }
    }
    Some(out)
}

fn seeds(from: u64, to: u64) {
    let mut painter = Painter::new().unwrap_or_else(|e| panic!("{e}"));
    let mut b = OcctBackend::new();
    let (mut asked, mut cases, mut bad) = (0, 0, Vec::new());
    let mut kinds = [0; 4];
    for seed in from..to {
        let Some(out) = run(seed, &mut painter, &mut b) else {
            continue;
        };
        cases += 1;
        asked += out.asked;
        kinds = std::array::from_fn(|k| kinds[k] + out.kinds[k]);
        if let Some(first) = out.wrong.first() {
            bad.push(format!(
                "{} of {} wrong: {first}",
                out.wrong.len(),
                out.asked
            ));
        }
    }
    println!(
        "{cases} scenes, {asked} pixels {kinds:?}, {} with a wrong pixel",
        bad.len()
    );
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// Bodies that are cut, joined and inside of each other, from all sides, whole and cut open.
#[test]
fn random_scenes_show_what_is_there() {
    let number = |name: &str, or: u64| {
        let set = std::env::var(name).ok().and_then(|v| v.parse().ok());
        set.unwrap_or(or)
    };
    let from = number("DATUM_RENDER_SEED", 0);
    seeds(from, from + number("DATUM_RENDER_SEEDS", 20));
}
