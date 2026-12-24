use super::*;
use crate::geom::arc_through;
use crate::text::{Edge, Loop};
use std::fmt::Write;

type Point = (f64, f64);

/// Every letter there is but the space.
const LETTERS: &str = "ABCDEFGHIJKLMNOPQRSTUVWXYZÄÖÜabcdefghijklmnopqrstuvwxyzäöüß0123456789\
                       .,:;-_+/()#%=<>*'!?&@\"\\$[]^{|}~`×±°Øµ";

/// The holes of every area of a letter, fewest first.
fn holes(ch: char) -> &'static [usize] {
    match ch {
        'A' | 'D' | 'O' | 'P' | 'Q' | 'R' | 'a' | 'b' | 'd' | 'e' | 'g' | 'o' | 'p' | 'q' | '0'
        | '6' | '9' | '#' | '@' | '°' => &[1],
        'B' | '8' | '&' | 'Ø' => &[2],
        'i' | 'j' | ':' | ';' | '=' | '!' | '?' | '"' | '±' => &[0, 0],
        'Ä' | 'Ö' | 'ä' | 'ö' => &[0, 0, 1],
        'Ü' | 'ü' => &[0, 0, 0],
        '%' => &[0, 1, 1],
        _ => &[0],
    }
}

fn found_holes(areas: &[Area]) -> Vec<usize> {
    let mut found: Vec<usize> = areas.iter().map(|a| a.holes.len()).collect();
    found.sort_unstable();
    found
}

/// The areas of a letter 1 high.
fn letter(ch: char, stroke: f64) -> Vec<Area> {
    let height = 1.0;
    Technical { height, stroke }.shape(u32::from(ch)).areas
}

/// The strokes every letter is looked at with: thin, ISO 3098 type B, the usual one, the widest.
fn strokes(ch: char) -> [f64; 4] {
    [0.05, 0.1, 1.0 / 7.0, widest(ch)]
}

fn distance(a: Point, b: Point) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// Whether an arc from angle `start` over `sweep` passes the direction `d`.
fn passes(start: f64, sweep: f64, d: Point) -> bool {
    let turned = sweep.signum() * (d.1.atan2(d.0) - start);
    turned.rem_euclid(std::f64::consts::TAU) <= sweep.abs()
}

/// Where a circle crosses the height `y`, as far as `on` says it is there.
fn circle_at(c: Point, r: f64, y: f64, on: impl Fn(Point) -> bool) -> Vec<f64> {
    let (up, half) = (y - c.1, (r * r - (y - c.1).powi(2)).sqrt());
    [-half, half]
        .into_iter()
        .filter(|half| !half.is_nan() && on((*half, up)))
        .map(|half| c.0 + half)
        .collect()
}

fn line_at(p: Point, q: Point, y: f64) -> Option<f64> {
    ((p.1 <= y) != (q.1 <= y)).then(|| p.0 + (q.0 - p.0) * (y - p.1) / (q.1 - p.1))
}

/// Where the outlines cross the height `y`, from left to right.
fn outline_at(areas: &[Area], y: f64) -> Vec<f64> {
    let mut found = Vec::new();
    for (p, edge, q) in areas.iter().flat_map(Area::loops).flat_map(Loop::edges) {
        match edge {
            Edge::Arc { through } => {
                let (c, r, start, sweep) = arc_through(p, through, q).expect("an arc");
                found.extend(circle_at(c, r, y, |d| passes(start, sweep, d)));
            }
            _ => found.extend(line_at(p, q, y)),
        }
    }
    found.sort_by(f64::total_cmp);
    found
}

/// The centre lines of a letter 1 high, where its shape has them.
fn centre_lines(ch: char, pen: f64) -> Vec<(Point, Edge, Point)> {
    let glyph = glyph(ch, pen).expect("a letter");
    let start = 0.5 * GAP - glyph.tight.0 + pen;
    glyph
        .strokes
        .into_iter()
        .flat_map(|s| s.moved(start).centre_line())
        .collect()
}

/// How far `p` is from a line or an arc.
fn away(p: Point, (from, edge, to): (Point, Edge, Point)) -> f64 {
    let ends = distance(p, from).min(distance(p, to));
    if let Edge::Arc { through } = edge {
        let (c, r, start, sweep) = arc_through(from, through, to).expect("an arc");
        let beside = passes(start, sweep, (p.0 - c.0, p.1 - c.1));
        return if beside {
            (distance(p, c) - r).abs()
        } else {
            ends
        };
    }
    let (d, long) = ((to.0 - from.0, to.1 - from.1), distance(from, to));
    let along = ((p.0 - from.0) * d.0 + (p.1 - from.1) * d.1) / long;
    if (0.0..=long).contains(&along) {
        ((p.0 - from.0) * d.1 - (p.1 - from.1) * d.0).abs() / long
    } else {
        ends
    }
}

/// Where the edge of what a pen covers may be at the height `y`: beside a line or an arc, and round
/// their ends.
fn pen_at(lines: &[(Point, Edge, Point)], pen: f64, y: f64) -> Vec<f64> {
    let mut found = Vec::new();
    for &(from, edge, to) in lines {
        for end in [from, to] {
            found.extend(circle_at(end, pen, y, |_| true));
        }
        if let Edge::Arc { through } = edge {
            let (c, r, ..) = arc_through(from, through, to).expect("an arc");
            found.extend(circle_at(c, r - pen, y, |_| true));
            found.extend(circle_at(c, r + pen, y, |_| true));
        } else if from != to {
            let f = pen / distance(from, to);
            let n = (f * (from.1 - to.1), f * (to.0 - from.0));
            for n in [n, (-n.0, -n.1)] {
                let beside = |p: Point| (p.0 + n.0, p.1 + n.1);
                found.extend(line_at(beside(from), beside(to), y));
            }
        }
    }
    found
}

/// Heights with their weights for the area of an outline: Fejér's rule between the corners and the
/// highest and lowest points of the arcs, where the width is smooth.
fn levels(areas: &[Area]) -> Vec<(f64, f64)> {
    const EACH: u32 = 12;
    let mut stops = Vec::new();
    for (p, edge, q) in areas.iter().flat_map(Area::loops).flat_map(Loop::edges) {
        stops.push(p.1);
        if let Edge::Arc { through } = edge {
            let (c, r, ..) = arc_through(p, through, q).expect("an arc");
            stops.extend([c.1 - r, c.1 + r]);
        }
    }
    stops.sort_by(f64::total_cmp);
    stops.dedup_by(|a, b| *a - *b < 1e-9);
    let step = std::f64::consts::PI / f64::from(EACH);
    let between = |x: &[f64]| {
        let (middle, half) = (0.5 * (x[0] + x[1]), 0.5 * (x[1] - x[0]));
        (0..EACH).map(move |k| {
            let angle = step * (f64::from(k) + 0.5);
            let sum: f64 = (1..=EACH / 2)
                .map(|j| f64::from(2 * j))
                .map(|j| (j * angle).cos() / (j * j - 1.0))
                .sum();
            let weight = 2.0 / f64::from(EACH) * (1.0 - 2.0 * sum);
            (middle - half * angle.cos(), half * weight)
        })
    };
    stops.windows(2).flat_map(between).collect()
}

/// The shape is what a round pen covers: a point belongs to it when a centre line is no further away
/// than half the stroke. Along some hundred level lines per letter the two agree to 1e-6 of the
/// letter height, and the area with what the pen covers there to 1e-4 of the height squared.
// Value: protects=the outline of a letter is the exact union of its strokes: every opening is open,
// nothing is filled twice or missing, all loops run the right way; fails_when=an offset lies on the
// wrong side, a join or an end is missing, a flush end sticks out of the stroke it lies in, a radius
// or an opening is lost near the widest stroke; why_new=it measures the distance to the centre
// lines, the shape comes from offsets and the union; no_claim=the letters look good
#[test]
fn a_letter_is_what_a_round_pen_covers() {
    for ch in LETTERS.chars() {
        for stroke in strokes(ch) {
            let areas = letter(ch, stroke);
            assert_eq!(found_holes(&areas), holes(ch), "{ch} {stroke}");
            for area in &areas {
                assert!(area.outer.area() > 0.0, "{ch} {stroke}");
                assert!(area.holes.iter().all(|h| h.area() < 0.0), "{ch} {stroke}");
            }
            let lines = centre_lines(ch, 0.5 * stroke);
            let mut area = 0.0;
            for (y, weight) in levels(&areas) {
                let outline = outline_at(&areas, y);
                assert_eq!(outline.len() % 2, 0, "{ch} {stroke} at {y}");
                let mut places = pen_at(&lines, 0.5 * stroke, y);
                places.extend(&outline);
                places.sort_by(f64::total_cmp);
                let mut wrong = 0.0;
                for x in places.windows(2) {
                    let (middle, wide) = (0.5 * (x[0] + x[1]), x[1] - x[0]);
                    let filled = outline.partition_point(|o| *o < middle) % 2 == 1;
                    let nearest = lines.iter().map(|&line| away((middle, y), line));
                    let covered = nearest.fold(f64::INFINITY, f64::min) <= 0.5 * stroke;
                    if covered {
                        area += weight * wide;
                    }
                    if covered != filled {
                        wrong += wide;
                    }
                }
                assert!(wrong < 1e-6, "{ch} {stroke} at {y}: {wrong}");
            }
            let exact: f64 = areas.iter().map(Area::area).sum();
            assert!((area - exact).abs() < 1e-4, "{ch} {stroke}: {area} {exact}");
        }
    }
}

/// The directions in which an edge starts and ends.
fn directions((p, edge, q): (Point, Edge, Point)) -> (Point, Point) {
    let Edge::Arc { through } = edge else {
        let long = distance(p, q);
        let d = ((q.0 - p.0) / long, (q.1 - p.1) / long);
        return (d, d);
    };
    let (c, r, _, sweep) = arc_through(p, through, q).expect("an arc");
    let f = sweep.signum() / r;
    let at = |p: Point| (f * (c.1 - p.1), f * (p.0 - c.0));
    (at(p), at(q))
}

// Value: protects=outlines a kernel and a sketch can use: no sliver and no short edge, a line goes
// over into an arc without a bend; fails_when=two strokes nearly coincide, or the place where they
// part is kept as the union found it; why_new=the comparison with the pen does not see 1e-6;
// no_claim=what the kernel makes of them (datum-occt/tests/text.rs)
#[test]
fn the_outlines_are_clean() {
    for ch in LETTERS.chars() {
        for stroke in strokes(ch) {
            for outline in letter(ch, stroke).iter().flat_map(Area::loops) {
                let edges: Vec<_> = outline.edges().collect();
                for (k, &edge) in edges.iter().enumerate() {
                    let long = distance(edge.0, edge.2);
                    assert!(long > 1e-3, "{ch} {stroke}: an edge of {long}");
                    let (_, u) = directions(edge);
                    let (v, _) = directions(edges[(k + 1) % edges.len()]);
                    let turn = (u.0 * v.1 - u.1 * v.0).atan2(u.0 * v.0 + u.1 * v.1);
                    assert!(
                        turn.abs() < 1e-7 || turn.abs() > 0.02,
                        "{ch} {stroke}: a bend of {turn} at {:?}",
                        edge.2
                    );
                }
            }
        }
    }
}

// Value: protects=the widest stroke a message names is one that works, with room to spare, and is
// not refused without need; fails_when=a changed letter closes earlier; why_new=the limits are a
// table; no_claim=the message (E0543)
#[test]
fn a_letter_is_open_up_to_its_widest_stroke() {
    for ch in LETTERS.chars() {
        let shape_at = |stroke: f64| found_holes(&letter(ch, stroke)) == holes(ch);
        for stroke in (1..=21).map(|k| 0.01 * f64::from(k)).chain([0.001]) {
            if stroke < widest(ch) + 0.0101 {
                assert!(shape_at(stroke), "{ch} {stroke}");
            }
        }
        if widest(ch) < 0.2 {
            assert!(!shape_at(widest(ch) + 0.02), "{ch} allows more");
        }
    }
    assert_eq!(Technical::max_stroke("M6", 5.0), 1.0);
    assert_eq!(Technical::max_stroke("Pfosten", 5.0), 0.9);
    assert_eq!(Technical::max_stroke("Pfosten@", 3.3), 0.561);
    assert_eq!(Technical::max_stroke("a", 0.27), 0.054);
    assert_eq!(Technical::max_stroke("a", 12_345.0), 2469.0);
}

// Value: protects=the height is the height of the ink and the letters stand on one line at every
// stroke width; fails_when=a letter is given by its centre lines; why_new=no other test measures it;
// no_claim=signs, which hang where they belong
#[test]
fn the_ink_ends_on_the_lines_of_the_lettering() {
    for stroke in [0.05, 1.0 / 7.0, 0.17] {
        let height = 8.0;
        let source = Technical {
            height,
            stroke: height * stroke,
        };
        let check = |letters: &str, low: f64, high: f64| {
            for ch in letters.chars() {
                let ink = source.shape(u32::from(ch)).bounds().expect("ink");
                let got = (ink.min.1 / height, ink.max.1 / height);
                assert!(
                    distance(got, (low, high)) < 1e-9,
                    "{ch} {stroke}: {got:?}, not {low} {high}"
                );
            }
        };
        check("ABCDEFGHIJKLMNOPQRSTUVWXYZØß0123456789bdfhikl", 0.0, 1.0);
        check("acemnorsuvwxz", 0.0, 0.7);
        check("gpqyµ", -0.3, 0.7);
        check("j", -0.3, 1.0);
    }
}

fn run(text: &str, stroke: f64) -> Run {
    let height = 1.0;
    let run = Technical { height, stroke }.run(text);
    run.unwrap_or_else(|e| panic!("{text}: {e:?}"))
}

/// Points of the outline of a letter, no further apart than 0.02.
fn points(ch: char, stroke: f64) -> Vec<Point> {
    let mut found = Vec::new();
    for (p, edge, q) in letter(ch, stroke)
        .iter()
        .flat_map(Area::loops)
        .flat_map(Loop::edges)
    {
        let arc = match edge {
            Edge::Arc { through } => arc_through(p, through, q),
            _ => None,
        };
        let long = arc.map_or(distance(p, q), |(_, r, _, sweep)| r * sweep.abs());
        let n = (long / 0.02).ceil();
        found.extend((0..n as u32).map(|k| {
            let t = f64::from(k) / n;
            match arc {
                Some((c, r, start, sweep)) => {
                    let (sin, cos) = (start + t * sweep).sin_cos();
                    (c.0 + r * cos, c.1 + r * sin)
                }
                None => (p.0 + t * (q.0 - p.0), p.1 + t * (q.1 - p.1)),
            }
        }));
    }
    found
}

// Value: protects=no two neighbours touch, whichever they are; fails_when=a letter reaches past its
// width, or a pair is moved together too far; why_new=the solids of letters that touch are built
// another way, and slower; no_claim=the spacing looks even
#[test]
fn neighbours_stand_apart() {
    let stroke = 0.17;
    // Of every letter the points that come near a neighbour: the outermost in each strip of 0.02.
    let sides = |ch: char| {
        let mut left = vec![f64::INFINITY; 100];
        let mut right = vec![f64::NEG_INFINITY; 100];
        for (x, y) in points(ch, stroke) {
            let strip = ((y + 0.45) / 0.02) as usize;
            left[strip] = left[strip].min(x);
            right[strip] = right[strip].max(x);
        }
        (left, right)
    };
    let sides: Vec<_> = LETTERS.chars().map(|ch| (ch, sides(ch))).collect();
    for (a, (_, right)) in &sides {
        for (b, (left, _)) in &sides {
            let at = run(&format!("{a}{b}"), stroke).letters[1].at.0;
            for (i, x) in right.iter().enumerate() {
                for (j, next) in left.iter().enumerate() {
                    let apart = (at + next - x).hypot(0.02 * i.abs_diff(j) as f64);
                    assert!(
                        at + next - x > 0.0 || apart > 0.05,
                        "{a}{b} overlap at {i} {j}"
                    );
                    assert!(apart > 0.05, "{a}{b}: {apart}");
                }
            }
        }
    }
}

// Value: protects=how a run is set: digits in columns, whatever stands around them, a space without
// ink, both µ, and the first character without a letter by its place; fails_when=a digit is moved
// towards a neighbour, a blank gets a shape, or an unknown character is skipped; why_new=the builder
// relies on it; no_claim=tabs and lines
#[test]
fn a_run_is_set_letter_by_letter() {
    let stroke = 0.1;
    let slot = DIGIT + GAP + stroke;
    for text in ["0123456789", "7777177771"] {
        let run = run(text, stroke);
        for (k, l) in run.letters.iter().enumerate() {
            assert!((l.at.0 - slot * k as f64).abs() < 1e-12, "{text} {k}");
        }
        assert!((run.advance - 10.0 * slot).abs() < 1e-12);
    }
    // T and o stand closer than on their own, in this order only.
    let width = |text: &str| run(text, stroke).advance;
    assert!((width("To") - width("T") - width("o") + 0.08).abs() < 1e-12);
    assert!((width("oT") - width("T") - width("o")).abs() < 1e-12);

    let height = 4.0;
    let source = Technical {
        height,
        stroke: 0.4,
    };
    let set = source.run("5 \u{b5}\u{3bc}").expect("letters for all");
    assert_eq!(set.letters[1].ch, ' ');
    assert!(source.shape(set.letters[1].key).areas.is_empty());
    assert_eq!(set.letters[2].key, set.letters[3].key);
    assert_eq!(
        (set.letters[2].ch, set.letters[3].ch),
        ('\u{b5}', '\u{3bc}')
    );
    assert!((set.letters[1].at.0 - height * slot).abs() < 1e-12);
    assert_eq!(source.line_spacing(), 7.0);

    let missing = |text: &str| source.run(text).map_err(|e| (e.ch, e.index));
    assert_eq!(missing("Maß 5€ é"), Err(('€', 5)));
    let known: String = (' '..='\u{2fff}')
        .filter(|&ch| missing(&ch.to_string()).is_ok())
        .collect();
    let mut all: Vec<char> = LETTERS.chars().chain([' ', '\u{3bc}']).collect();
    all.sort_unstable();
    assert_eq!(known, String::from_iter(all));
    assert!((' '..='~').all(|ch| known.contains(ch)));
}

// Value: protects=letters of the same proportions are one shape at every size; fails_when=a fixed
// length gets into a letter; why_new=the outlines are looked at in one size only; no_claim=nothing
#[test]
fn the_shapes_scale() {
    let (one, large) = (
        Technical {
            height: 1.0,
            stroke: 0.125,
        },
        Technical {
            height: 1000.0,
            stroke: 125.0,
        },
    );
    for key in LETTERS.chars().map(u32::from) {
        let scaled: Vec<Area> = one
            .shape(key)
            .areas
            .iter()
            .map(|a| a.scaled(1000.0))
            .collect();
        let all = |areas: &[Area]| -> Vec<Point> {
            let loops = areas.iter().flat_map(Area::loops);
            loops
                .flat_map(|l| l.vertices.iter().map(|v| v.at))
                .collect()
        };
        let (scaled, large) = (all(&scaled), all(&large.shape(key).areas));
        assert_eq!(scaled.len(), large.len());
        let mut pairs = scaled.iter().zip(&large);
        assert!(pairs.all(|(a, b)| distance(*a, *b) < 1e-9));
    }
}

/// Every outline of the lettering 1 high at the usual stroke, a seventh of the height. A letter that
/// changes changes every part that carries it.
// Value: protects=the letters stay as they are; fails_when=any point of any letter moves by more
// than 1e-9; why_new=the other tests hold for other letters too; no_claim=the letters are right
#[test]
fn the_letters_stay_as_they_are() {
    let source = Technical {
        height: 1.0,
        stroke: 1.0 / 7.0,
    };
    // A zero has no sign here.
    let number = |x: f64| (x * 1e9).round() / 1e9 + 0.0;
    let point = |p: Point| format!("{:.9} {:.9}", number(p.0), number(p.1));
    let mut all = String::new();
    for ch in LETTERS.chars() {
        let advance = run(&ch.to_string(), source.stroke).advance;
        writeln!(all, "{ch} advance {:.9}", number(advance)).expect("a string");
        for area in &source.shape(u32::from(ch)).areas {
            for (k, outline) in area.loops().enumerate() {
                let name = if k == 0 { "area" } else { "hole" };
                writeln!(all, "  {name}").expect("a string");
                for (p, edge, _) in outline.edges() {
                    let over = match edge {
                        Edge::Arc { through } => format!(" over {}", point(through)),
                        _ => String::new(),
                    };
                    writeln!(all, "    {}{over}", point(p)).expect("a string");
                }
            }
        }
    }
    insta::assert_snapshot!("outlines", all);
}
