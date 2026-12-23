//! Where the letters of a text stand: runs along a line, lines one below the other, the block centred.

use std::collections::BTreeMap;

use super::{Bounds, LetterShape, LetterSource, MissingLetter, PlacedLetter, TextProfile};

/// The distance between two tab stops, in letter heights.
const TAB: f64 = 4.0;

/// How the lines of a text stand to each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Align {
    /// They start one below the other. Blanks before the first letter of a line indent it.
    Left,
    /// The middles of their ink are one below the other.
    Center,
    /// Their ink ends one below the other.
    Right,
}

/// `text` set in the letters of `source`, which are `height` mm high, as one block.
///
/// A line starts with the ink of its first letter, and its tab stops are counted from there. The
/// block is centred: x on its ink, y between the top of the first line's capitals and the last
/// baseline, so an empty line counts and a letter below the baseline does not. A missing letter is
/// counted from the start of the text.
pub(crate) fn set(
    text: &str,
    source: &dyn LetterSource,
    height: f64,
    align: Align,
) -> Result<TextProfile, MissingLetter> {
    let mut shapes = Shapes {
        source,
        known: BTreeMap::new(),
        made: Vec::new(),
    };
    let mut letters = Vec::new();
    let mut block: Option<Bounds> = None;
    let mut before = 0;
    let mut baseline = 0.0;
    for (k, line) in text.split('\n').enumerate() {
        baseline = -(k as f64) * source.line_spacing();
        let (mut line_letters, ink) = shapes.line(line, before, TAB * height)?;
        before += line.chars().count() + 1;
        let Some(ink) = ink else { continue };
        let x = match align {
            Align::Left => 0.0,
            Align::Center => -0.5 * (ink.min.0 + ink.max.0),
            Align::Right => -ink.max.0,
        };
        for letter in &mut line_letters {
            letter.at.0 += x;
            letter.at.1 += baseline;
        }
        letters.append(&mut line_letters);
        let ink = ink.moved((x, baseline));
        block = Some(block.map_or(ink, |b| b.union(ink)));
    }
    if let Some(block) = block {
        let (x, y) = (0.5 * (block.min.0 + block.max.0), 0.5 * (height + baseline));
        for letter in &mut letters {
            letter.at.0 -= x;
            letter.at.1 -= y;
        }
    }
    Ok(TextProfile {
        content: text.to_string(),
        shapes: shapes.made,
        letters,
    })
}

/// The letter shapes a text needs, each made once.
struct Shapes<'a> {
    source: &'a dyn LetterSource,
    /// By the key of the source: the place in `made` and the box, `None` for a blank.
    known: BTreeMap<u32, Option<(usize, Bounds)>>,
    made: Vec<LetterShape>,
}

impl Shapes<'_> {
    fn shape(&mut self, key: u32) -> Option<(usize, Bounds)> {
        if let Some(known) = self.known.get(&key) {
            return *known;
        }
        let shape = self.source.shape(key);
        let found = shape.bounds().map(|b| (self.made.len(), b));
        if found.is_some() {
            self.made.push(shape);
        }
        self.known.insert(key, found);
        found
    }

    /// The letters of one line on the baseline y = 0 and the box of their ink. `before` characters of
    /// the text come before it.
    fn line(
        &mut self,
        line: &str,
        mut before: usize,
        tab: f64,
    ) -> Result<(Vec<PlacedLetter>, Option<Bounds>), MissingLetter> {
        let mut letters = Vec::new();
        let mut ink: Option<Bounds> = None;
        let mut pen = 0.0;
        for (k, piece) in line.split('\t').enumerate() {
            if k > 0 {
                pen = next_stop(pen, tab);
                before += 1;
            }
            let run = self.source.run(piece).map_err(|m| MissingLetter {
                index: before + m.index,
                ..m
            })?;
            before += piece.chars().count();
            for letter in &run.letters {
                let Some((shape, bounds)) = self.shape(letter.key) else {
                    continue;
                };
                if k == 0 && letters.is_empty() {
                    pen -= bounds.min.0;
                }
                let at = (pen + letter.at.0, letter.at.1);
                letters.push(PlacedLetter {
                    ch: letter.ch,
                    shape,
                    at,
                });
                let here = bounds.moved(at);
                ink = Some(ink.map_or(here, |i| i.union(here)));
            }
            pen += run.advance;
        }
        Ok((letters, ink))
    }
}

/// The first multiple of `tab` after `pen`. A pen that stands on one but for rounding goes on.
fn next_stop(pen: f64, tab: f64) -> f64 {
    ((pen / tab + 1e-9).floor() + 1.0) * tab
}

/// The fuel to charge for comparing the letters of `text` with each other.
pub(crate) fn pairs_cost(text: &TextProfile) -> u64 {
    let n = text.letters.len() as u64;
    n * n / 256
}

/// The fuel for making `text` a solid: its outline edges, and those of every two letters whose boxes
/// meet once more, because their outlines have to be united.
pub(crate) fn solid_cost(text: &TextProfile) -> u64 {
    let shapes: Vec<(u64, Option<Bounds>)> = text
        .shapes
        .iter()
        .map(|s| (s.edge_count() as u64, s.bounds()))
        .collect();
    let letters: Vec<(u64, Bounds)> = text
        .letters
        .iter()
        .filter_map(|l| {
            let (edges, bounds) = shapes.get(l.shape)?;
            Some((*edges, (*bounds)?.moved(l.at)))
        })
        .collect();
    let mut cost = 0;
    for (i, (edges, bounds)) in letters.iter().enumerate() {
        cost += edges;
        for (others, other) in &letters[..i] {
            if bounds.meets(other, 0.0) {
                cost += edges + others;
            }
        }
    }
    cost
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::text::{Area, Edge, Loop, LoopVertex, Run, RunLetter};

    /// Letters that are rectangles: `x` from 0.25 to 1.25, `w` from 0.5 to 2.5, both on the baseline
    /// and 3 high, `g` like `x` but 1 lower. The pen goes 0.25 further, a blank moves it by 0.5.
    struct Blocks;

    impl LetterSource for Blocks {
        fn run(&self, text: &str) -> Result<Run, MissingLetter> {
            let mut pen = 0.0;
            let mut letters = Vec::new();
            for (index, ch) in text.chars().enumerate() {
                let wide = match ch {
                    ' ' => 0.5,
                    'x' | 'g' => 1.5,
                    'w' => 2.75,
                    _ => return Err(MissingLetter { ch, index }),
                };
                letters.push(RunLetter {
                    ch,
                    key: u32::from(ch),
                    at: (pen, 0.0),
                });
                pen += wide;
            }
            Ok(Run {
                letters,
                advance: pen,
            })
        }

        fn shape(&self, key: u32) -> LetterShape {
            let (x, y, w) = match char::from_u32(key) {
                Some('x') => (0.25, 0.0, 1.0),
                Some('g') => (0.25, -1.0, 1.0),
                Some('w') => (0.5, 0.0, 2.0),
                _ => return LetterShape { areas: Vec::new() },
            };
            let corners = [(x, y), (x + w, y), (x + w, y + 3.0), (x, y + 3.0)];
            let vertices = corners.map(|at| LoopVertex {
                at,
                edge: Edge::Line,
            });
            let outer = Loop {
                vertices: vertices.to_vec(),
            };
            let holes = Vec::new();
            LetterShape {
                areas: vec![Area { outer, holes }],
            }
        }

        fn line_spacing(&self) -> f64 {
            5.0
        }
    }

    /// Where the ink of every letter starts (left, bottom), and the width of the block.
    fn ink(text: &str, align: Align) -> (Vec<(f64, f64)>, f64) {
        let t = set(text, &Blocks, 3.0, align).expect("a text");
        let bounds = t.bounds().expect("ink");
        assert_eq!(bounds.min.0, -bounds.max.0, "{text:?} is centred");
        let at = |l| {
            let shape: &LetterShape = t.shape_of(l).expect("a shape");
            shape.bounds().expect("ink").moved(l.at).min
        };
        (
            t.letters.iter().map(at).collect(),
            bounds.max.0 - bounds.min.0,
        )
    }

    // Value: protects=where every line and column of a text stands, for all three alignments, and
    // that the width is the same for all of them; fails_when=a line is placed on its pen instead of
    // its ink, a tab counts from the wrong place, or an empty line is dropped; why_new=letters of
    // plain numbers make every place a number to read; no_claim=the letters of a real source
    #[test]
    fn lines_and_columns_stand_where_they_should() {
        use Align::{Center, Left, Right};
        type Case = (&'static str, Align, &'static [(f64, f64)], f64);
        let cases: [Case; 14] = [
            // On the middle of the capitals, with a letter below the baseline too.
            ("x", Left, &[(-0.5, -1.5)], 1.0),
            ("g", Right, &[(-0.5, -2.5)], 1.0),
            ("wx", Left, &[(-1.75, -1.5), (0.75, -1.5)], 3.5),
            // The widest line gives the width; the ink of the lines is flush.
            ("w\nx", Left, &[(-1.0, 1.0), (-1.0, -4.0)], 2.0),
            ("w\nx", Center, &[(-1.0, 1.0), (-0.5, -4.0)], 2.0),
            ("w\nx", Right, &[(-1.0, 1.0), (0.0, -4.0)], 2.0),
            // Empty lines count, blanks at the end of a line do not.
            ("w\n\nx  ", Right, &[(-1.0, 3.5), (0.0, -6.5)], 2.0),
            ("x\n", Left, &[(-0.5, 1.0)], 1.0),
            ("\nx", Left, &[(-0.5, -4.0)], 1.0),
            // A tab goes on to the next multiple of 12 from where the ink of the line starts.
            ("x\tx", Left, &[(-6.625, -1.5), (5.625, -1.5)], 13.25),
            (
                "w\tx\nx\tw",
                Left,
                &[(-7.25, 1.0), (5.0, 1.0), (-7.25, -4.0), (5.25, -4.0)],
                14.5,
            ),
            // Blanks before a line indent it, where lines start below each other.
            ("w\n x", Left, &[(-1.0, 1.0), (-0.5, -4.0)], 2.0),
            ("w\n x", Right, &[(-1.0, 1.0), (0.0, -4.0)], 2.0),
            (
                "x\tx\n\tx",
                Left,
                &[(-6.625, 1.0), (5.625, 1.0), (5.625, -4.0)],
                13.25,
            ),
        ];
        for (text, align, want, width) in cases {
            assert_eq!(
                ink(text, align),
                (want.to_vec(), width),
                "{text:?} {align:?}"
            );
        }
    }

    // Value: protects=a tab always moves on; fails_when=a pen on a stop, or just before it by
    // rounding, stays there; why_new=no whole text ends on a stop by itself; no_claim=nothing else
    #[test]
    fn a_tab_never_stands_still() {
        for (pen, stop) in [
            (0.0, 0.8),
            (0.79, 0.8),
            (0.8, 1.6),
            (0.8 - 1e-12, 1.6),
            (3.0 * 0.8, 3.2),
            (-0.1, 0.0),
        ] {
            assert!((next_stop(pen, 0.8) - stop).abs() < 1e-12, "{pen}");
        }
    }

    #[test]
    fn a_missing_letter_is_counted_from_the_start_and_a_shape_is_made_once() {
        for (text, ch, index) in [("x€", '€', 1), ("xx\n\tw\tg?", '?', 7), ("\n\n\r", '\r', 2)]
        {
            let missing = set(text, &Blocks, 3.0, Align::Left).expect_err("missing");
            assert_eq!(missing, MissingLetter { ch, index }, "{text:?}");
        }
        let t = set("xw x\nxw", &Blocks, 3.0, Align::Left).expect("a text");
        let shapes: Vec<usize> = t.letters.iter().map(|l| l.shape).collect();
        assert_eq!((t.shapes.len(), shapes), (2, vec![0, 1, 0, 0, 1]));
    }

    // Value: protects=the budget sees how much there is to unite; fails_when=letters on top of each
    // other cost no more than letters apart; why_new=E0300 comes too late or never otherwise;
    // no_claim=that a step of fuel takes the same time everywhere
    #[test]
    fn letters_that_overlap_cost_more() {
        let cost = |xs: &[f64]| {
            let mut t = set(&"x".repeat(xs.len()), &Blocks, 3.0, Align::Left).expect("a text");
            for (letter, x) in t.letters.iter_mut().zip(xs) {
                letter.at.0 = *x;
            }
            solid_cost(&t)
        };
        assert_eq!(cost(&[0.0, 1.5, 3.0]), 12);
        assert_eq!(cost(&[0.0, 0.5, 3.0]), 20);
        assert_eq!(cost(&[0.0, 0.0, 0.0]), 36);
    }
}
