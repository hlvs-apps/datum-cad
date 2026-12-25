//! Pictures of the designs in `examples/` (threads, gears, text, springs, sweeps, shells) against
//! the lines of sight themselves: the kernel tells where each one goes through a solid, without a
//! mesh and without a renderer.
//!
//! `DATUM_RENDER_EXAMPLES=a.datum,b.datum` and `DATUM_RENDER_VIEWS` choose others and more views.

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

/// Numbers that look random and are the same every time.
struct Mixed(u64);
impl Mixed {
    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        lo + (hi - lo) * ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// The solid that a design emits last; `None` for one that has to be refused or needs files.
fn solid(b: &mut OcctBackend, name: &str) -> Option<Handle> {
    let path = format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"));
    let source = std::fs::read_to_string(path).ok()?;
    let made = datum_core::pipeline::compile(&source);
    if !made.accepted() {
        return None;
    }
    datum_core::geom::lower(made.design.as_ref()?, b).ok()
}

const W: u32 = 56;
const H: u32 = 42;
/// So many lines of sight belong to a pixel: its own, and a ring around it.
const RAYS: usize = 9;

/// Which solid a line of sight meets first, and whether that is where it is cut open.
type Seen = Option<(usize, bool)>;
/// The same with how far away that is; `Err` where it cannot be told.
type Met = Result<Option<(f64, usize, bool)>, ()>;

#[allow(clippy::too_many_lines)]
fn check(name: &str, views: u64) -> Result<usize, String> {
    // A painter knows the shapes of one backend.
    let mut b = OcctBackend::new();
    let mut painter = Painter::new().map_err(|e| e.message)?;
    let Some(shape) = solid(&mut b, name) else {
        return Ok(0);
    };
    let said = |e: datum_core::geom::GeometryError| format!("{name}: {}", e.message);
    let solids = b.solids_of(shape).map_err(said)?;
    let around = b.measure_bbox_tight(shape).map_err(said)?;
    let middle: V = std::array::from_fn(|k| 0.5 * (around.min[k] + around.max[k]));
    let size: V = std::array::from_fn(|k| around.max[k] - around.min[k]);
    let extent = dot(size, size).sqrt();
    let color = |i: usize| [1 + i as u8, 200, 9];
    let (mut asked, mut wrong) = (0, 0);
    let mut first = String::new();
    let mut r = Mixed(
        name.bytes()
            .fold(views, |a: u64, c| a.wrapping_mul(31) ^ u64::from(c)),
    );
    for view in 0..views {
        let direction = match view % 3 {
            0 => [[0.0, 1.0, 0.0], [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]][(view / 3 % 3) as usize],
            _ => unit([0; 3].map(|_| r.within(-1.0, 1.0) + 1e-3)),
        };
        let normal = match view % 4 {
            0 => None,
            // Cut open towards the viewer, or across.
            1 => Some(direction.map(|x| -x)),
            _ => Some(unit([0; 3].map(|_| r.within(-1.0, 1.0) + 1e-3))),
        };
        let through: V = std::array::from_fn(|k| middle[k] + size[k] * r.within(-0.35, 0.35));
        let clip = normal.map(|n| (n, dot(n, through)));
        let up = unit([0.1, 0.2, 1.0 + r.within(-0.5, 0.5)]);
        let height = extent * [1.05, 0.4, 0.15][(view % 5 % 3) as usize];
        let at = RenderView {
            direction,
            up,
            frame: Some((through, height)),
            clip,
            flat: true,
        };
        let one: Vec<IdColored> = (solids.iter().enumerate())
            .map(|(i, s)| IdColored {
                shape: *s,
                colors: vec![color(i)],
            })
            .collect();
        let mut each = Vec::new();
        for (i, s) in solids.iter().enumerate() {
            let n = b.face_count(*s).map_err(said)?;
            each.push(IdColored {
                shape: *s,
                colors: vec![if n == 1 { [0, 0, 0] } else { color(i) }; n],
            });
        }
        let rgb = painter.render_ids(&mut b, &one, &at, W, H).map_err(said)?;
        let faces = painter.render_ids(&mut b, &each, &at, W, H).map_err(said)?;

        let back = direction.map(|x| -x);
        let right = unit(cross(up, back));
        let top = cross(back, right);
        let px = height / f64::from(H);
        // The mesh may lie half a pixel, or 0.005 mm, beside the shape.
        let room = 1.0 + 0.5_f64.max(0.005 / px);
        let far = 2.0 * extent;
        let mut rays = Vec::new();
        for y in 0..H {
            for x in 0..W {
                for k in 0..RAYS {
                    let (s, c) = (k as f64 * std::f64::consts::TAU / 8.0).sin_cos();
                    let out = if k == 0 { 0.0 } else { room };
                    let u = (f64::from(x) + 0.5 - 0.5 * f64::from(W) + out * c) * px;
                    let v = (0.5 * f64::from(H) - f64::from(y) - 0.5 + out * s) * px;
                    let o = add(add(add(through, right, u), top, v), back, far);
                    rays.push([o[0], o[1], o[2], direction[0], direction[1], direction[2]]);
                }
            }
        }
        // Per line what comes first, `Err` where the kernel met an edge or two solids are close.
        let near = 2e-3 * extent;
        let mut met: Vec<Met> = vec![Ok(None); rays.len()];
        for (i, s) in solids.iter().enumerate() {
            let hits = b.ray_hits(*s, &rays).map_err(said)?;
            for ((ray, mut t), met) in rays.iter().zip(hits).zip(&mut met) {
                t.sort_by(f64::total_cmp);
                if t.len() % 2 == 1 || t.windows(2).any(|w| w[1] - w[0] < 1e-6 * extent) {
                    *met = Err(());
                    continue;
                }
                let (mut from, mut to) = (f64::NEG_INFINITY, f64::INFINITY);
                if let Some((n, offset)) = clip {
                    let h = dot(n, [ray[0], ray[1], ray[2]]) - offset;
                    let rise = dot(n, direction);
                    if rise.abs() < 1e-9 {
                        if h > 0.0 {
                            continue;
                        }
                    } else if rise > 0.0 {
                        to = -h / rise;
                    } else {
                        from = -h / rise;
                    }
                }
                let kept = t
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .find(|i| i[1] > from && i[0] < to);
                let Some(i0) = kept else { continue };
                let mine = (i0[0].max(from), i, i0[0] < from);
                // As far as the mesh may lie beside the shape, it may lie behind the plane.
                if i0[1].min(to) - mine.0 < room * px {
                    *met = Err(());
                    continue;
                }
                *met = match *met {
                    Ok(Some(other)) if (other.0 - mine.0).abs() < near => Err(()),
                    Ok(Some(other)) if other.0 < mine.0 => Ok(Some(other)),
                    Err(()) => Err(()),
                    _ => Ok(Some(mine)),
                };
            }
        }
        for (p, lines) in met.as_chunks::<RAYS>().0.iter().enumerate() {
            let kind = |m: &Met| -> Result<Seen, ()> { m.map(|m| m.map(|(_, i, cut)| (i, cut))) };
            let Ok(want) = kind(&lines[0]) else { continue };
            if lines.iter().any(|l| kind(l) != Ok(want)) {
                continue;
            }
            let of = |rgb: &[u8]| [rgb[3 * p], rgb[3 * p + 1], rgb[3 * p + 2]];
            let good = match want {
                None => of(&rgb) == [255; 3] && of(&faces) == [255; 3],
                Some((i, false)) => of(&rgb) == color(i) && of(&faces) != [255; 3],
                Some((i, true)) => {
                    let single = each[i].colors.len() == 1;
                    of(&rgb) == color(i) && (single || of(&faces) == [255; 3])
                }
            };
            asked += 1;
            if !good {
                wrong += 1;
                if first.is_empty() {
                    let (x, y) = (p as u32 % W, p as u32 / W);
                    let is = [of(&rgb), of(&faces)];
                    first = format!("view {view}, pixel {x},{y}: {is:?} for {want:?}, {at:?}");
                }
            }
        }
    }
    println!(
        "{name}: {} solids, {asked} pixels, {wrong} wrong",
        solids.len()
    );
    match wrong {
        0 => Ok(asked),
        _ => Err(format!(
            "{name}: {wrong} of {asked} pixels wrong, the first in {first}"
        )),
    }
}

#[test]
fn the_examples_are_drawn_as_they_are() {
    let only = std::env::var("DATUM_RENDER_EXAMPLES");
    let few = [
        "bushing.datum",
        "loft_transition.datum",
        "profiles_trig_mirror.datum",
    ];
    let names: Vec<String> = match only {
        Ok(names) => names.split(',').map(str::to_string).collect(),
        Err(_) => few.map(str::to_string).to_vec(),
    };
    let views = std::env::var("DATUM_RENDER_VIEWS").ok();
    let views = views.and_then(|v| v.parse().ok()).unwrap_or(4);
    let done: Vec<_> = names.iter().map(|n| check(n, views)).collect();
    let bad: Vec<&String> = done.iter().filter_map(|d| d.as_ref().err()).collect();
    assert!(bad.is_empty(), "{bad:#?}");
}
