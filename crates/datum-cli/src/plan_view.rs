//! A plan of a part with its tunable arguments on it (`datum configure --render`): the
//! outline the kernel projects, and one dimension per argument that is a length of the part,
//! labelled `name=value`. Laid out so that no two labels overlap.

use std::collections::BTreeMap;

use datum_core::dimension::{DimKind, ProjectedDim};
use datum_core::draw_png::{encode_rgb_png, font_glyph};
use datum_core::geom::{EdgeKind, Segment2D};
use datum_core::ir::{format_quantity, Provenance};

/// A place on the plan: millimetres with `y` up, or pixels with `y` down.
type P2 = (f64, f64);
type Rgb = [u8; 3];

const PAPER: Rgb = [252, 252, 252];
const OUTLINE: Rgb = [40, 40, 40];
const HIDDEN: Rgb = [175, 175, 175];
const WITNESS: Rgb = [165, 165, 165];
const DIMENSION: Rgb = [0, 110, 190];
const LABEL: Rgb = [0, 80, 150];
const CAPTION: Rgb = [150, 150, 150];

/// Each font pixel is this many picture pixels; a character is 5 of them and a gap wide and
/// 7 high.
const FONT: i64 = 2;
const CHAR_W: f64 = (6 * FONT) as f64;
/// Between two dimension lines, or two labels above one another.
const STEP: f64 = 22.0;
/// Around the picture, and between the labels left of the part and the lines.
const MARGIN: f64 = 30.0;
/// A picture is at least this big, and grows until the part has the second size.
const SIZE: P2 = (760.0, 560.0);
const PART: P2 = (420.0, 320.0);

/// The plan as PNG bytes.
pub(crate) fn plan_png(title: &str, edges: &[Segment2D], dims: &[ProjectedDim]) -> Vec<u8> {
    let plan = Plan::new(edges, dims);
    let (w, h) = (plan.size.0 as u32, plan.size.1 as u32);
    let mut canvas = Canvas::new(w, h);
    // What is seen goes over what is hidden behind it.
    for (kind, color) in [(EdgeKind::Hidden, HIDDEN), (EdgeKind::Visible, OUTLINE)] {
        for s in edges.iter().filter(|s| s.kind == kind) {
            canvas.line(plan.px(s.a), plan.px(s.b), color);
        }
    }
    for d in &plan.dims {
        if let Some((a, b)) = d.line {
            canvas.line(d.from.0, a, WITNESS);
            canvas.line(d.from.1, b, WITNESS);
            canvas.line(a, b, DIMENSION);
            canvas.arrow(a, b);
            canvas.arrow(b, a);
            if d.beside {
                // Lead from the label to the middle of its line.
                let start = (d.label.0 + d.half_width + 3.0, d.label.1);
                canvas.line(start, ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0), CAPTION);
            }
        }
        canvas.label(d.label, &d.text);
    }
    canvas.text((6, 6), title, CAPTION);
    encode_rgb_png(w, h, &canvas.rgb)
}

/// One argument's dimension in its place, pixels.
#[derive(Clone, Debug, PartialEq)]
struct Placed {
    /// The two places of the part it measures between.
    from: (P2, P2),
    /// The dimension line; none for a number that is no length on this plan (a count).
    line: Option<(P2, P2)>,
    /// The middle of the label.
    label: P2,
    half_width: f64,
    /// The label stands in the column left of the lines, not on its own.
    beside: bool,
    text: String,
}

/// Where everything goes: the horizontal dimensions below the part, a line each with its label
/// on it; the vertical ones to the left, their labels (wider than the lines are apart) in a
/// column of their own; numbers without a length below everything.
struct Plan {
    size: P2,
    /// Pixels per millimetre, and the plan's upper left corner in both.
    scale: f64,
    corner: P2,
    corner_px: P2,
    dims: Vec<Placed>,
}

impl Plan {
    fn px(&self, p: P2) -> P2 {
        (
            self.corner_px.0 + (p.0 - self.corner.0) * self.scale,
            self.corner_px.1 - (p.1 - self.corner.1) * self.scale,
        )
    }

    fn new(edges: &[Segment2D], dims: &[ProjectedDim]) -> Plan {
        let dims = one_per_argument(dims);
        let (notes, lines): (Vec<&ProjectedDim>, Vec<&ProjectedDim>) =
            dims.iter().copied().partition(|d| span(d) < 1e-9);
        let (mut level, mut upright): (Vec<&ProjectedDim>, Vec<&ProjectedDim>) = lines
            .into_iter()
            .partition(|d: &&ProjectedDim| (d.b2.0 - d.a2.0).abs() >= (d.b2.1 - d.a2.1).abs());
        // The shortest next to the part, so no witness line crosses a dimension line.
        let by_span = |d: &&ProjectedDim| (tenths_of_a_micron(span(d)), dim_label(d));
        level.sort_by_cached_key(by_span);
        upright.sort_by_cached_key(by_span);

        let width = |d: &ProjectedDim| dim_label(d).chars().count() as f64 * CHAR_W;
        let widest = |of: &[&ProjectedDim]| of.iter().map(|d| width(d)).fold(0.0, f64::max);
        let column = match upright.len() {
            0 => 0.0,
            n => widest(&upright) + MARGIN + STEP * n as f64,
        };
        let rows = STEP * (level.len() + notes.len()) as f64;
        let size = (
            (column + PART.0.max(widest(&level)).max(widest(&notes)) + 2.0 * MARGIN)
                .max(SIZE.0)
                .ceil(),
            (rows + PART.1)
                .max(STEP * upright.len() as f64)
                .max(SIZE.1 - 2.0 * MARGIN)
                .ceil()
                + 2.0 * MARGIN,
        );

        let ends = dims.iter().flat_map(|d| [d.a2, d.b2]);
        let (lo, hi) = bounds(edges.iter().flat_map(|s| [s.a, s.b]).chain(ends));
        let part = (hi.0 - lo.0, hi.1 - lo.1);
        let room = (size.0 - column - 2.0 * MARGIN, size.1 - rows - 2.0 * MARGIN);
        let scale = (room.0 / part.0.max(1e-6)).min(room.1 / part.1.max(1e-6));
        let mut plan = Plan {
            size,
            scale,
            corner: (lo.0, hi.1),
            corner_px: (
                MARGIN + column + (room.0 - part.0 * scale) / 2.0,
                MARGIN + (room.1 - part.1 * scale) / 2.0,
            ),
            dims: Vec::new(),
        };

        // Nothing below the part reaches into the column.
        let left = plan.corner_px.0 - STEP * upright.len() as f64;
        let right = size.0 - MARGIN;
        let mut y = plan.px(lo).1;
        for d in level {
            y += STEP;
            let (from, half_width) = ((plan.px(d.a2), plan.px(d.b2)), width(d) / 2.0);
            let ends = (from.0 .0.min(from.1 .0), from.0 .0.max(from.1 .0));
            // On its line, or beside one that is too short to carry it.
            let beside = half_width + 8.0;
            let x = if ends.1 - ends.0 > 2.0 * beside + 16.0 {
                (ends.0 + ends.1) / 2.0
            } else if ends.1 + beside + half_width <= right {
                ends.1 + beside
            } else {
                ends.0 - beside
            };
            plan.dims.push(Placed {
                from,
                line: Some(((from.0 .0, y), (from.1 .0, y))),
                label: (x.max(left - MARGIN / 2.0 + half_width), y),
                half_width,
                beside: false,
                text: dim_label(d),
            });
        }
        for d in notes {
            y += STEP;
            let half_width = width(d) / 2.0;
            plan.dims.push(Placed {
                from: (plan.corner_px, plan.corner_px),
                line: None,
                label: (left + half_width, y),
                half_width,
                beside: false,
                text: dim_label(d),
            });
        }
        let mut beside: Vec<Placed> = (upright.iter().zip(1u32..))
            .map(|(d, n)| {
                let x = plan.corner_px.0 - STEP * f64::from(n);
                let from = (plan.px(d.a2), plan.px(d.b2));
                let half_width = width(d) / 2.0;
                Placed {
                    from,
                    line: Some(((x, from.0 .1), (x, from.1 .1))),
                    label: (left - MARGIN - half_width, (from.0 .1 + from.1 .1) / 2.0),
                    half_width,
                    beside: true,
                    text: dim_label(d),
                }
            })
            .collect();
        // Level with its line, or as near as its neighbours allow: pushed down from the top,
        // and back up from the end of the picture.
        beside.sort_by_cached_key(|d| (tenths_of_a_micron(d.label.1), d.text.clone()));
        let mut free = MARGIN;
        for d in &mut beside {
            d.label.1 = d.label.1.max(free);
            free = d.label.1 + STEP;
        }
        let mut free = size.1 - MARGIN;
        for d in beside.iter_mut().rev() {
            d.label.1 = d.label.1.min(free);
            free = d.label.1 - STEP;
        }
        plan.dims.extend(beside);
        plan
    }
}

/// The box around `points`, a unit square around nothing.
fn bounds(points: impl Iterator<Item = P2>) -> (P2, P2) {
    points
        .map(|p| (p, p))
        .reduce(|(lo, hi), (p, _)| {
            (
                (lo.0.min(p.0), lo.1.min(p.1)),
                (hi.0.max(p.0), hi.1.max(p.1)),
            )
        })
        .unwrap_or(((0.0, 0.0), (1.0, 1.0)))
}

/// The dimensions of the part's own arguments, each once: an argument that shapes eight
/// holes labels the longest of them.
fn one_per_argument(dims: &[ProjectedDim]) -> Vec<&ProjectedDim> {
    let mut best: BTreeMap<&str, &ProjectedDim> = BTreeMap::new();
    // Longest first, then by place, so the choice never depends on the order.
    let rank = |d: &ProjectedDim| {
        let at = [d.a2.0, d.a2.1, d.b2.0, d.b2.1].map(tenths_of_a_micron);
        (-tenths_of_a_micron(span(d)), at, dim_label(d))
    };
    for d in dims {
        if let Provenance::Direct { param } = &d.provenance {
            best.entry(param)
                .and_modify(|old| {
                    if rank(d) < rank(old) {
                        *old = d;
                    }
                })
                .or_insert(d);
        }
    }
    best.into_values().collect()
}

/// `name=value`, with `D` / `R` / `x` for a diameter, a radius, a count.
fn dim_label(d: &ProjectedDim) -> String {
    let value = format_quantity(&d.value);
    let value = match d.kind {
        DimKind::Diameter => format!("D{value}"),
        DimKind::Radius => format!("R{value}"),
        DimKind::Count => format!("x{value}"),
        DimKind::Linear | DimKind::Angular => value,
    };
    match &d.provenance {
        Provenance::Direct { param } => format!("{param}={value}"),
        _ => value,
    }
}

/// Rounded, so that comparisons do not hang on the last bit.
fn tenths_of_a_micron(v: f64) -> i64 {
    (v * 1e4).round() as i64
}

fn span(d: &ProjectedDim) -> f64 {
    (d.b2.0 - d.a2.0).hypot(d.b2.1 - d.a2.1)
}

struct Canvas {
    w: i64,
    h: i64,
    rgb: Vec<u8>,
}

impl Canvas {
    fn new(w: u32, h: u32) -> Canvas {
        Canvas {
            w: i64::from(w),
            h: i64::from(h),
            rgb: PAPER.repeat(w as usize * h as usize),
        }
    }

    fn put(&mut self, x: i64, y: i64, color: Rgb) {
        if (0..self.w).contains(&x) && (0..self.h).contains(&y) {
            let i = (y * self.w + x) as usize * 3;
            self.rgb[i..i + 3].copy_from_slice(&color);
        }
    }

    fn line(&mut self, a: P2, b: P2, color: Rgb) {
        let steps = (b.0 - a.0).abs().max((b.1 - a.1).abs()).ceil().max(1.0);
        // What is drawn lies on the picture, so this only bounds a broken outline.
        let steps = steps.min(1e5) as u32;
        for i in 0..=steps {
            let t = f64::from(i) / f64::from(steps);
            let at = |p: f64, q: f64| (p + (q - p) * t).round() as i64;
            self.put(at(a.0, b.0), at(a.1, b.1), color);
        }
    }

    /// An arrowhead at `tip`, away from `from`.
    fn arrow(&mut self, tip: P2, from: P2) {
        let (dx, dy) = (from.0 - tip.0, from.1 - tip.1);
        let len = dx.hypot(dy).max(1e-9);
        let (ux, uy) = (7.0 * dx / len, 7.0 * dy / len);
        for side in [-0.4, 0.4] {
            let barb = (tip.0 + ux - uy * side, tip.1 + uy + ux * side);
            self.line(tip, barb, DIMENSION);
        }
    }

    /// `text` around `middle`, on a clean patch of paper: it may stand on its line.
    fn label(&mut self, middle: P2, text: &str) {
        let (w, h) = (text.chars().count() as i64 * 6 * FONT, 7 * FONT);
        let left = middle.0.round() as i64 - w / 2;
        let top = middle.1.round() as i64 - h / 2;
        for y in top - 2..top + h + 2 {
            for x in left - 3..left + w + 1 {
                self.put(x, y, PAPER);
            }
        }
        self.text((left, top), text, LABEL);
    }

    fn text(&mut self, (left, top): (i64, i64), text: &str, color: Rgb) {
        let mut x = left;
        for ch in text.chars() {
            for column in font_glyph(ch) {
                for row in (0..7).filter(|r| column >> r & 1 == 1) {
                    for d in 0..FONT * FONT {
                        self.put(x + d % FONT, top + row * FONT + d / FONT, color);
                    }
                }
                x += FONT;
            }
            x += FONT;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::draw::ViewDir;
    use datum_core::units::Quantity;

    fn dim(param: &str, a2: P2, b2: P2) -> ProjectedDim {
        ProjectedDim {
            view: ViewDir::Top,
            a2,
            b2,
            mid: ((a2.0 + b2.0) / 2.0, (a2.1 + b2.1) / 2.0),
            offset_dir: (0.0, 1.0),
            value: Quantity::mm((b2.0 - a2.0).hypot(b2.1 - a2.1)),
            kind: DimKind::Linear,
            provenance: Provenance::Direct {
                param: param.into(),
            },
            editable: true,
        }
    }

    const CHAR_H: f64 = (7 * FONT) as f64;

    /// A plate of 60 x 56 mm with crowded widths: four share their middle.
    fn crowded() -> (Vec<Segment2D>, Vec<ProjectedDim>) {
        let corners = [(0.0, 0.0), (60.0, 0.0), (60.0, 56.0), (0.0, 56.0)];
        let edges = (0..4)
            .map(|i| Segment2D {
                a: corners[i],
                b: corners[(i + 1) % 4],
                kind: EdgeKind::Visible,
            })
            .collect();
        let dims = vec![
            dim("plate_width", (0.0, 0.0), (0.0, 56.0)),
            dim("cavity_width", (10.0, 15.0), (10.0, 41.0)),
            dim("mouth_width", (10.0, 18.0), (10.0, 38.0)),
            dim("rib_width", (30.0, 12.0), (30.0, 44.0)),
            dim("plate_length", (0.0, 0.0), (60.0, 0.0)),
            dim("slot", (20.0, 28.0), (26.0, 28.0)),
            dim("holes", (5.0, 5.0), (5.0, 5.0)),
        ];
        (edges, dims)
    }

    fn check(edges: &[Segment2D], dims: &[ProjectedDim]) {
        let plan = Plan::new(edges, dims);
        assert_eq!(plan.dims.len(), dims.len());
        for (i, p) in plan.dims.iter().enumerate() {
            let (x, y) = p.label;
            assert!(
                x - p.half_width >= 0.0
                    && x + p.half_width <= plan.size.0
                    && y - CHAR_H / 2.0 >= 0.0
                    && y + CHAR_H / 2.0 <= plan.size.1,
                "{} is cut off",
                p.text
            );
            for q in &plan.dims[i + 1..] {
                assert!(
                    (x - q.label.0).abs() >= p.half_width + q.half_width
                        || (y - q.label.1).abs() > CHAR_H,
                    "{} overlaps {}",
                    p.text,
                    q.text
                );
            }
            let d = (dims.iter().find(|d| dim_label(d) == p.text)).expect("an argument");
            let Some((a, b)) = p.line else {
                assert_eq!(span(d), 0.0, "{} has no line", p.text);
                continue;
            };
            let drawn = (b.0 - a.0).hypot(b.1 - a.1) / plan.scale;
            assert!((drawn - span(d)).abs() < 1e-6, "{}: {drawn} mm", p.text);
        }
        // The part itself stays easy to see.
        let (lo, hi) = bounds(edges.iter().flat_map(|s| [plan.px(s.a), plan.px(s.b)]));
        assert!(hi.0 - lo.0 >= PART.0 - 1.0 || hi.1 - lo.1 >= PART.1 - 1.0);
    }

    #[test]
    fn labels_never_overlap_and_lines_keep_their_length() {
        let (edges, mut dims) = crowded();
        check(&edges, &dims);
        // Far more arguments than fit beside the part at its first size.
        for i in 0..40 {
            let at = f64::from(i);
            dims.push(dim(&format!("height_{i}"), (1.0, 1.0), (1.0, 2.0 + at)));
            dims.push(dim(
                &format!("a_rather_long_name_{i}"),
                (50.0, 1.0),
                (50.1 + at / 10.0, 1.0),
            ));
        }
        check(&edges, &dims);
        check(&edges, &[]);
    }

    #[test]
    fn an_argument_used_twice_is_shown_once_whatever_the_order() {
        let long = dim("w", (0.0, 0.0), (0.0, 12.0));
        let left = dim("w", (0.0, 0.0), (0.0, 10.0));
        let right = dim("w", (5.0, 0.0), (5.0, 10.0));
        assert_eq!(one_per_argument(&[left.clone(), long.clone()]), [&long]);
        assert_eq!(one_per_argument(&[left.clone(), right.clone()]), [&left]);
        assert_eq!(one_per_argument(&[right.clone(), left.clone()]), [&left]);
        // A number worked out inside the part is nobody's argument.
        let inner = ProjectedDim {
            provenance: Provenance::None,
            ..right
        };
        assert!(one_per_argument(&[inner]).is_empty());
    }
}
