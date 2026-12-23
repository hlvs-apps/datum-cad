//! The technical lettering: upright, one stroke width, round ends, in the manner of ISO 3098 type B.
//!
//! A letter is a few strokes of a round pen along lines and circular arcs. Its table entry gives the
//! centre lines for letters 1 high; heights follow the pen, so that the ink ends on the same lines
//! at every stroke width. Widths do not: a wider pen makes the letter wider by itself.

use super::stroke::{at, closed, left, open, right, Stroke, Turn};
use super::union::{union, Steps, CORNER};
use super::{Area, LetterShape, LetterSource, MissingLetter, Run, RunLetter};

#[cfg(test)]
mod tests;

/// The height of the small letters.
const X_HEIGHT: f64 = 0.7;

/// How far a letter goes below the baseline.
const DEPTH: f64 = 0.3;

/// The clear space between two upright strokes of neighbours, at every stroke width.
const GAP: f64 = 0.2;

/// How far a space moves the pen.
const SPACE: f64 = 0.25;

/// How much closer a neighbour stands to a round side of a letter, and to a slanted one.
const ROUND: f64 = 0.03;
const SLANT: f64 = 0.07;

/// The width of every digit: numbers stand in columns.
const DIGIT: f64 = 0.44;

/// The width of the small letters with a stem and a bowl or an arch.
const SMALL: f64 = 0.42;

/// The distance between two baselines.
const LINES: f64 = 1.75;

/// The size (mm) every letter is made at before it is scaled: [`union`] works with fixed lengths,
/// and letters of the same proportions are the same shape at every height.
const MADE_AT: f64 = 10.0;

/// The technical lettering at one letter height and stroke width.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Technical {
    /// The height of a capital letter or a digit: from the baseline to the top of the ink (mm).
    pub height: f64,
    /// The width of the strokes (mm): from a thousandth of the height, below which small features get
    /// lost, to [`Technical::max_stroke`].
    pub stroke: f64,
}

impl Technical {
    /// The widest stroke (mm) for `text` at this letter height (mm, positive), rounded down to three
    /// digits. With a wider one an opening of a letter closes or is hardly there any more. Never less
    /// than a sixth of the height. Characters without a letter do not count.
    pub fn max_stroke(text: &str, height: f64) -> f64 {
        let widest = height * text.chars().map(widest).fold(0.2, f64::min);
        let digits = (2.0 - widest.log10().floor()).max(0.0);
        let unit = 10.0_f64.powf(digits);
        // A little more, for a product that lies just below the number meant.
        (widest * unit + 1e-6).floor() / unit
    }

    /// The radius of the pen for letters 1 high.
    fn pen(&self) -> f64 {
        0.5 * self.stroke / self.height
    }
}

/// The widest stroke of a letter 1 high.
fn widest(ch: char) -> f64 {
    match ch {
        '@' => 0.17,
        's' => 0.18,
        'e' => 0.19,
        _ => 0.2,
    }
}

impl LetterSource for Technical {
    fn run(&self, text: &str) -> Result<Run, MissingLetter> {
        let mut x = 0.0;
        let mut letters = Vec::new();
        let mut before = ' ';
        for (index, ch) in text.chars().enumerate() {
            let letter = one_form(ch);
            let glyph = glyph(letter, self.pen()).ok_or(MissingLetter { ch, index })?;
            x -= closer(before, letter);
            letters.push(RunLetter {
                ch,
                key: u32::from(letter),
                at: (x * self.height, 0.0),
            });
            x += glyph.advance(self.pen());
            before = letter;
        }
        Ok(Run {
            letters,
            advance: x * self.height,
        })
    }

    fn shape(&self, key: u32) -> LetterShape {
        let pen = self.pen();
        let glyph = char::from_u32(key).and_then(|ch| glyph(ch, pen));
        let strokes = glyph.map_or(Vec::new(), |g| g.outlines(pen));
        // Strokes that do not unite stay as they are: `extrude` then names the letter.
        let areas = united(&strokes).unwrap_or(strokes);
        LetterShape {
            areas: areas
                .iter()
                .map(|a| a.scaled(self.height / MADE_AT))
                .collect(),
        }
    }

    fn line_spacing(&self) -> f64 {
        LINES * self.height
    }
}

/// The union of the strokes of a letter, `None` where there is none.
fn united(strokes: &[Area]) -> Option<Vec<Area>> {
    let corners: Vec<(f64, f64)> = strokes
        .iter()
        .flat_map(Area::loops)
        .flat_map(|l| l.vertices.iter().map(|v| v.at))
        .collect();
    // Where one outline leaves another without a corner, the union finds the place a little off. It
    // is a corner of one of them.
    let exact = |p: (f64, f64)| {
        let near = |c: &&(f64, f64)| (c.0 - p.0).hypot(c.1 - p.1) <= CORNER;
        corners.iter().find(near).copied().unwrap_or(p)
    };
    let areas = union(strokes, &mut Steps::new()).ok()?;
    (areas.is_empty() == strokes.is_empty())
        .then(|| areas.iter().map(|a| a.mapped(exact)).collect())
}

/// The character whose letter `ch` is written with: the micro sign and the Greek µ are one.
fn one_form(ch: char) -> char {
    match ch {
        '\u{3bc}' => '\u{b5}',
        _ => ch,
    }
}

/// How much closer than usual two letters stand whose shapes leave a hole between them. Never a
/// digit: numbers stand in columns.
fn closer(left: char, right: char) -> f64 {
    let small = "acdegmnopqrsuvwxyz".contains(right);
    match (left, right) {
        ('T', _) if small => 0.08,
        ('Y', _) if small => 0.06,
        ('V' | 'W', _) if small => 0.03,
        ('T' | 'V' | 'W' | 'Y', 'A') | ('A' | 'Ä', 'T' | 'V' | 'W' | 'Y') => 0.05,
        ('P' | 'F', 'A') => 0.06,
        ('L', 'T' | 'V' | 'Y') => 0.09,
        ('L', 'W') => 0.05,
        ('P' | 'F' | 'T' | 'V' | 'W' | 'Y', '.' | ',') => 0.1,
        ('r' | 'v' | 'w' | 'y', '.' | ',') => 0.05,
        _ => 0.0,
    }
}

/// A letter 1 high.
struct Glyph {
    /// The width it is set with: from its leftmost centre line, at x = 0, to the rightmost one.
    width: f64,
    /// How much closer than [`GAP`] its neighbours stand, left and right.
    tight: (f64, f64),
    strokes: Vec<Stroke>,
}

impl Glyph {
    /// The way to the next letter.
    fn advance(&self, pen: f64) -> f64 {
        if self.strokes.is_empty() {
            return self.width;
        }
        GAP + self.width + 2.0 * pen - self.tight.0 - self.tight.1
    }

    /// The outline of every stroke, [`MADE_AT`] times as large. Half the gap lies before the ink.
    fn outlines(self, pen: f64) -> Vec<Area> {
        let start = 0.5 * GAP - self.tight.0 + pen;
        self.strokes
            .into_iter()
            .map(|s| s.moved(start).scaled(MADE_AT).outline(pen * MADE_AT))
            .collect()
    }

    fn tight(mut self, left: f64, right: f64) -> Glyph {
        self.tight = (left, right);
        self
    }

    fn with(mut self, strokes: impl IntoIterator<Item = Stroke>) -> Glyph {
        self.strokes.extend(strokes);
        self
    }

    /// Left and right exchanged; not for a letter with a closed stroke.
    fn mirrored(self) -> Glyph {
        let middle = 0.5 * self.width;
        self.turned(|s| s.mirrored(middle))
    }

    /// Turned by 180° about its middle at height `y`.
    fn half_turned(self, y: f64) -> Glyph {
        let middle = (0.5 * self.width, y);
        self.turned(|s| s.half_turned(middle))
    }

    fn turned(self, stroke: impl Fn(Stroke) -> Stroke) -> Glyph {
        wide(self.width, self.strokes.into_iter().map(stroke)).tight(self.tight.1, self.tight.0)
    }
}

/// A letter of this width between straight, upright neighbours.
fn wide(width: f64, strokes: impl IntoIterator<Item = Stroke>) -> Glyph {
    Glyph {
        width,
        tight: (0.0, 0.0),
        strokes: strokes.into_iter().collect(),
    }
}

fn line(a: (f64, f64), b: (f64, f64)) -> Stroke {
    open(&[at(a.0, a.1), at(b.0, b.1)])
}

fn upright(x: f64, low: f64, high: f64) -> Stroke {
    line((x, low), (x, high))
}

fn level(y: f64, from: f64, to: f64) -> Stroke {
    line((from, y), (to, y))
}

fn dot(x: f64, y: f64) -> Stroke {
    open(&[at(x, y)])
}

fn dots(width: f64, y: f64) -> [Stroke; 2] {
    let middle = 0.5 * width;
    [dot(middle - 0.13, y), dot(middle + 0.13, y)]
}

/// Two half circles and what is between them.
fn oval(width: f64, low: f64, high: f64) -> Stroke {
    let r = 0.5 * width;
    closed(&[left(r, high - r, r), left(r, low + r, r)])
}

/// The angle (degrees) at which a circle about (x, _) crosses the stem at x = 0 above its centre.
/// An arch that starts there leaves the stem with a notch between them.
fn crossing(x: f64, radius: f64) -> f64 {
    180.0 - (x / radius).acos().to_degrees()
}

/// Two circles that touch at the top of an arch or a bowl between a stem at x = 0 and x = `width`.
struct Arch {
    x: f64,
    /// The radius on the side of the stem, and where it leaves the stem.
    first: f64,
    angle: f64,
    /// The radius on the other side.
    second: f64,
}

impl Arch {
    fn new(width: f64) -> Arch {
        let (x, first) = (0.58 * width, 0.61 * width);
        Arch {
            x,
            first,
            angle: crossing(x, first),
            second: width - x,
        }
    }

    /// Over the top, from the stem to the other side.
    fn over(&self, top: f64) -> [Turn; 2] {
        [
            right(self.x, top - self.first, self.first).from(self.angle),
            right(self.x, top - self.second, self.second),
        ]
    }

    /// Along the bottom, back to the stem.
    fn back(&self, bottom: f64) -> [Turn; 2] {
        [
            right(self.x, bottom + self.second, self.second),
            right(self.x, bottom + self.first, self.first).to(-self.angle),
        ]
    }
}

/// The arch of an n.
fn arch(width: f64, low: f64, high: f64) -> Stroke {
    let [a, b] = Arch::new(width).over(high);
    open(&[a, b, at(width, low)]).starts_inside()
}

/// The bowl of a b.
fn bowl(width: f64, low: f64, high: f64) -> Stroke {
    let arch = Arch::new(width);
    open(&[arch.over(high), arch.back(low)].concat())
        .starts_inside()
        .ends_inside()
}

/// An S.
fn ess(width: f64, low: f64, high: f64) -> Stroke {
    let tall = high - low;
    let (r1, r2) = (0.235 * tall, 0.255 * tall);
    let inset = 0.02 * tall;
    open(&[
        left(width - inset - r1, high - r1, r1).from(25.0),
        left(inset + r1, high - r1, r1),
        right(width - r2, low + r2, r2),
        right(r2, low + r2, r2).to(-155.0),
    ])
}

/// The letter for `ch`, 1 high, drawn with a pen of this radius.
fn glyph(ch: char, pen: f64) -> Option<Glyph> {
    // The centre lines that put the ink on the lines of the lettering.
    let base = pen;
    let cap = 1.0 - pen;
    let x = X_HEIGHT - pen;
    let low = pen - DEPTH;
    // Brackets go a little below the baseline.
    let foot = pen - 0.16;
    let tall = cap - base;
    // The middle of the signs that stand between numbers.
    let axis = 0.45;
    // Where a round letter in two storeys has its waist.
    let waist = base + 0.53 * tall;
    // The end of a stroke above a dot on the baseline.
    let over_dot = base + 2.0 * pen + 0.13;
    let mirrored = |of: char| glyph(of, pen).map(Glyph::mirrored);
    let umlaut = |of: char, y: f64| {
        let glyph = glyph(of, pen)?;
        let above = dots(glyph.width, y);
        Some(glyph.with(above))
    };
    let made = match ch {
        ' ' => wide(SPACE, []),
        'A' => {
            let (w, bar) = (0.62, 0.3);
            let leg = 0.5 * w * (bar - base) / tall;
            wide(
                w,
                [
                    open(&[at(0.0, base), at(0.5 * w, cap), at(w, base)]),
                    level(bar, leg, w - leg).starts_inside().ends_inside(),
                ],
            )
            .tight(SLANT, SLANT)
        }
        'B' => {
            let (upper, lower) = (0.5 * (cap - waist), 0.5 * (waist - base));
            wide(
                0.49,
                [open(&[
                    at(0.0, waist),
                    right(0.265, base + lower, lower),
                    at(0.0, base),
                    at(0.0, cap),
                    right(0.265, waist + upper, upper).to(-90.0),
                ])
                .starts_inside()
                .ends_inside()],
            )
            .tight(0.0, ROUND)
        }
        'C' => {
            let r = 0.28;
            wide(
                2.0 * r - 0.01,
                [open(&[
                    left(r, cap - r, r).from(30.0),
                    left(r, base + r, r).to(-30.0),
                ])],
            )
            .tight(ROUND, ROUND + 0.01)
        }
        'D' => {
            let (w, r) = (0.56, 0.3);
            wide(
                w,
                [closed(&[
                    at(0.0, base),
                    left(w - r, base + r, r),
                    left(w - r, cap - r, r),
                    at(0.0, cap),
                ])],
            )
            .tight(0.0, ROUND)
        }
        'E' => wide(
            0.43,
            [
                open(&[at(0.43, cap), at(0.0, cap), at(0.0, base), at(0.43, base)]),
                level(0.52, 0.0, 0.37).starts_inside(),
            ],
        )
        .tight(0.0, ROUND),
        'F' => wide(
            0.42,
            [
                open(&[at(0.42, cap), at(0.0, cap), at(0.0, base)]),
                level(0.5, 0.0, 0.36).starts_inside(),
            ],
        )
        .tight(0.0, 0.05),
        'G' => {
            let r = 0.285;
            wide(
                2.0 * r,
                [open(&[
                    left(r, cap - r, r).from(30.0),
                    left(r, base + r, r),
                    at(2.0 * r, 0.46),
                    at(0.32, 0.46),
                ])],
            )
            .tight(ROUND, 0.0)
        }
        'H' => wide(
            0.52,
            [
                upright(0.0, base, cap),
                upright(0.52, base, cap),
                level(0.52, 0.0, 0.52).starts_inside().ends_inside(),
            ],
        ),
        'I' => wide(0.0, [upright(0.0, base, cap)]),
        'J' => {
            let r = 0.18;
            wide(
                2.0 * r,
                [open(&[at(2.0 * r, cap), right(r, base + r, r).to(-160.0)])],
            )
            .tight(ROUND, 0.0)
        }
        'K' => {
            // The leg stands on the arm.
            let (arm, leg) = ((0.5, 0.36), 0.3);
            let from = (leg * arm.0, arm.1 + leg * (cap - arm.1));
            wide(
                0.52,
                [
                    upright(0.0, base, cap),
                    line((0.0, arm.1), (arm.0, cap)).starts_inside(),
                    line(from, (0.52, base)).starts_inside(),
                ],
            )
            .tight(0.0, SLANT)
        }
        'L' => wide(0.42, [open(&[at(0.0, cap), at(0.0, base), at(0.42, base)])]).tight(0.0, 0.05),
        'M' => wide(
            0.66,
            [open(&[
                at(0.0, base),
                at(0.0, cap),
                at(0.33, 0.32),
                at(0.66, cap),
                at(0.66, base),
            ])],
        ),
        'N' => wide(
            0.54,
            [open(&[
                at(0.0, base),
                at(0.0, cap),
                at(0.54, base),
                at(0.54, cap),
            ])],
        ),
        'O' => wide(0.64, [oval(0.64, base, cap)]).tight(ROUND, ROUND),
        'P' => {
            let r = 0.5 * (cap - 0.44);
            wide(
                0.5,
                [open(&[
                    at(0.0, base),
                    at(0.0, cap),
                    right(0.5 - r, cap - r, r),
                    at(0.0, 0.44),
                ])
                .ends_inside()],
            )
            .tight(0.0, ROUND)
        }
        'Q' => glyph('O', pen)?.with([line((0.4, 0.28), (0.66, base))]),
        'R' => {
            let r = 0.5 * (cap - 0.47);
            wide(
                0.52,
                [
                    open(&[
                        at(0.0, base),
                        at(0.0, cap),
                        right(0.5 - r, cap - r, r),
                        at(0.0, 0.47),
                    ])
                    .ends_inside(),
                    line((0.24, 0.47), (0.52, base)).starts_inside(),
                ],
            )
            .tight(0.0, 0.04)
        }
        'S' => wide(0.52, [ess(0.52, base, cap)]).tight(ROUND, ROUND),
        'T' => wide(
            0.56,
            [
                level(cap, 0.0, 0.56),
                upright(0.28, base, cap).ends_inside(),
            ],
        )
        .tight(0.06, 0.06),
        'U' => wide(
            0.52,
            [open(&[
                at(0.0, cap),
                left(0.26, base + 0.26, 0.26),
                at(0.52, cap),
            ])],
        ),
        'V' => wide(0.6, [open(&[at(0.0, cap), at(0.3, base), at(0.6, cap)])]).tight(SLANT, SLANT),
        'W' => wide(
            0.92,
            [open(&[
                at(0.0, cap),
                at(0.23, base),
                at(0.46, cap),
                at(0.69, base),
                at(0.92, cap),
            ])],
        )
        .tight(0.05, 0.05),
        'X' => wide(
            0.54,
            [
                line((0.0, base), (0.54, cap)),
                line((0.0, cap), (0.54, base)),
            ],
        )
        .tight(SLANT, SLANT),
        'Y' => wide(
            0.58,
            [
                open(&[at(0.0, cap), at(0.29, 0.45), at(0.58, cap)]),
                upright(0.29, base, 0.45).ends_inside(),
            ],
        )
        .tight(SLANT, SLANT),
        'Z' => wide(
            0.5,
            [open(&[
                at(0.0, cap),
                at(0.5, cap),
                at(0.0, base),
                at(0.5, base),
            ])],
        )
        .tight(0.02, 0.02),
        'Ä' => umlaut('A', 1.13 + pen)?,
        'Ö' => umlaut('O', 1.13 + pen)?,
        'Ü' => umlaut('U', 1.13 + pen)?,
        'Ø' => glyph('O', pen)?.with([line((-0.02, base), (0.66, cap))]),
        'a' => wide(
            SMALL,
            [
                upright(SMALL, base, x),
                bowl(SMALL, base, x).mirrored(0.5 * SMALL),
            ],
        )
        .tight(ROUND, 0.0),
        'b' => wide(SMALL, [upright(0.0, base, cap), bowl(SMALL, base, x)]).tight(0.0, ROUND),
        'c' => wide(
            0.39,
            [open(&[
                left(0.2, x - 0.2, 0.2).from(35.0),
                left(0.2, base + 0.2, 0.2).to(-35.0),
            ])],
        )
        .tight(ROUND, 0.05),
        'd' => mirrored('b')?,
        'e' => {
            let r = 0.21;
            let bar = 0.5 * (base + x) + 0.02;
            wide(
                2.0 * r,
                [open(&[
                    at(0.0, bar),
                    at(2.0 * r, bar),
                    left(r, x - r, r),
                    left(r, base + r, r).to(-45.0),
                ])
                .starts_inside()],
            )
            .tight(ROUND, ROUND)
        }
        'f' => wide(
            0.3,
            [
                open(&[at(0.12, base), right(0.29, cap - 0.17, 0.17).to(85.0)]),
                level(x, 0.0, 0.28),
            ],
        )
        .tight(0.03, 0.07),
        'g' => {
            let r = 0.5 * SMALL;
            wide(
                SMALL,
                [
                    open(&[at(SMALL, x), right(r, low + r, r).to(-145.0)]),
                    bowl(SMALL, base, x).mirrored(r),
                ],
            )
            .tight(ROUND, 0.0)
        }
        'h' => wide(SMALL, [upright(0.0, base, cap), arch(SMALL, base, x)]),
        'i' => wide(0.0, [upright(0.0, base, x), dot(0.0, cap)]),
        'j' => wide(
            0.16,
            [
                open(&[at(0.16, x), right(0.0, low + 0.16, 0.16).to(-100.0)]),
                dot(0.16, cap),
            ],
        )
        .tight(0.06, 0.0),
        'k' => {
            let (arm, leg) = ((0.37, 0.26), 0.36);
            let from = (leg * arm.0, arm.1 + leg * (x - arm.1));
            wide(
                0.4,
                [
                    upright(0.0, base, cap),
                    line((0.0, arm.1), (arm.0, x)).starts_inside(),
                    line(from, (0.4, base)).starts_inside(),
                ],
            )
            .tight(0.0, 0.05)
        }
        'l' => wide(
            0.17,
            [open(&[
                at(0.0, cap),
                left(0.16, base + 0.16, 0.16).to(-85.0),
            ])],
        )
        .tight(0.0, 0.05),
        'm' => wide(
            0.72,
            [
                upright(0.0, base, x),
                arch(0.36, base, x),
                arch(0.36, base, x).moved(0.36),
            ],
        ),
        'n' => wide(SMALL, [upright(0.0, base, x), arch(SMALL, base, x)]),
        'o' => wide(0.44, [oval(0.44, base, x)]).tight(ROUND, ROUND),
        'p' => wide(SMALL, [upright(0.0, low, x), bowl(SMALL, base, x)]).tight(0.0, ROUND),
        'q' => mirrored('p')?,
        'r' => {
            let (over, radius) = (0.25, 0.264);
            wide(
                0.3,
                [
                    upright(0.0, base, x),
                    open(&[right(over, x - radius, radius)
                        .from(crossing(over, radius))
                        .to(75.0)])
                    .starts_inside(),
                ],
            )
            .tight(0.0, 0.06)
        }
        's' => wide(0.38, [ess(0.38, base, x)]).tight(ROUND, ROUND),
        't' => wide(
            0.3,
            [
                open(&[
                    at(0.12, cap - 0.06),
                    left(0.28, base + 0.16, 0.16).to(-80.0),
                ]),
                level(x, 0.0, 0.28),
            ],
        )
        .tight(0.03, 0.06),
        'u' => glyph('n', pen)?.half_turned(0.5 * (base + x)),
        'v' => wide(0.44, [open(&[at(0.0, x), at(0.22, base), at(0.44, x)])]).tight(SLANT, SLANT),
        'w' => wide(
            0.72,
            [open(&[
                at(0.0, x),
                at(0.18, base),
                at(0.36, x),
                at(0.54, base),
                at(0.72, x),
            ])],
        )
        .tight(0.05, 0.05),
        'x' => wide(
            0.42,
            [line((0.0, base), (0.42, x)), line((0.0, x), (0.42, base))],
        )
        .tight(SLANT, SLANT),
        'y' => {
            let foot = 0.44 - 0.22 * (x - low) / (x - base);
            wide(
                0.44,
                [
                    line((0.44, x), (foot, low)),
                    line((0.0, x), (0.22, base)).ends_inside(),
                ],
            )
            .tight(SLANT, SLANT)
        }
        'z' => wide(
            0.38,
            [open(&[
                at(0.0, x),
                at(0.38, x),
                at(0.0, base),
                at(0.38, base),
            ])],
        )
        .tight(0.02, 0.02),
        'ä' => umlaut('a', cap)?,
        'ö' => umlaut('o', cap)?,
        'ü' => umlaut('u', cap)?,
        '\u{b5}' => {
            let bow = open(&Arch::new(SMALL).over(x).map(|t| t.to(0.0)))
                .starts_inside()
                .ends_inside();
            wide(
                SMALL,
                [
                    upright(SMALL, base, base + x - low),
                    upright(0.0, base, x),
                    bow,
                ],
            )
            .half_turned(0.5 * (base + x))
        }
        'ß' => {
            let waist = 0.56;
            let (upper, lower) = (0.5 * (cap - waist), 0.5 * (waist - base));
            wide(
                0.51,
                [
                    open(&[
                        at(0.0, base),
                        right(upper, waist + upper, upper),
                        right(0.27, waist + upper, upper).to(-90.0),
                    ])
                    .ends_inside(),
                    open(&[at(0.22, waist), right(0.27, base + lower, lower).to(-100.0)]),
                ],
            )
            .tight(0.0, ROUND)
        }
        '0' => wide(DIGIT, [oval(DIGIT, base, cap)]),
        '1' => wide(
            DIGIT,
            [open(&[at(0.09, cap - 0.2), at(0.29, cap), at(0.29, base)])],
        ),
        '2' => wide(
            DIGIT,
            [open(&[
                right(0.225, cap - 0.215, 0.215).from(165.0),
                at(0.0, base),
                at(DIGIT, base),
            ])],
        ),
        '3' => {
            let (upper, lower) = (0.5 * (cap - waist), 0.5 * (waist - base));
            wide(
                DIGIT,
                [
                    open(&[right(0.21, waist + upper, upper).from(150.0).to(-90.0)]).ends_inside(),
                    open(&[at(0.14, waist), right(0.21, base + lower, lower).to(-155.0)]),
                ],
            )
        }
        '4' => wide(
            DIGIT,
            [
                open(&[at(0.24, cap), at(0.0, 0.27), at(DIGIT, 0.27)]),
                upright(0.33, base, 0.5),
            ],
        ),
        '5' => {
            let (stem, top, r) = (0.035, 0.6, 0.225);
            // The bowl leaves the lower end of the stem like an arch.
            let (over, radius) = (0.18, 0.25);
            let angle = crossing(over, radius);
            let start = top - radius * (1.0 - angle.to_radians().sin());
            wide(
                DIGIT,
                [
                    open(&[at(0.4, cap), at(stem + 0.02, cap), at(stem, start)]),
                    open(&[
                        right(stem + over, top - radius, radius).from(angle),
                        right(stem + over, top - r, r),
                        right(stem + over, base + r, r).to(-155.0),
                    ])
                    .starts_inside(),
                ],
            )
        }
        '6' => {
            let r = 0.5 * DIGIT;
            let top = 0.65 - pen;
            wide(
                DIGIT,
                [open(&[
                    left(0.44, cap - 0.44, 0.44).from(85.0),
                    left(r, base + r, r),
                    left(r, top - r, r).to(180.0),
                ])
                .ends_inside()],
            )
        }
        '7' => wide(
            DIGIT,
            [open(&[at(0.0, cap), at(DIGIT, cap), at(0.13, base)])],
        ),
        '8' => {
            let (upper, lower) = (0.5 * (cap - waist), 0.5 * (waist - base));
            wide(
                DIGIT,
                [
                    closed(&[left(0.5 * DIGIT, waist + upper, upper)]),
                    closed(&[left(0.5 * DIGIT, base + lower, lower)]),
                ],
            )
        }
        '9' => glyph('6', pen)?.half_turned(0.5),
        '.' => wide(0.0, [dot(0.0, base)]).tight(0.04, 0.04),
        ',' => wide(0.05, [line((0.05, base), (0.0, base - 0.13))]).tight(0.04, 0.04),
        ':' => wide(0.0, [dot(0.0, base), dot(0.0, x)]),
        ';' => glyph(',', pen)?.with([dot(0.05, x)]).tight(0.0, 0.0),
        '-' => wide(0.26, [level(0.38, 0.0, 0.26)]).tight(0.02, 0.02),
        '_' => wide(0.44, [level(-0.08 - pen, 0.0, 0.44)]).tight(0.06, 0.06),
        '+' => wide(
            0.42,
            [
                level(axis, 0.0, 0.42),
                upright(0.21, axis - 0.21, axis + 0.21),
            ],
        )
        .tight(0.02, 0.02),
        '±' => wide(
            0.42,
            [
                level(0.56, 0.0, 0.42),
                upright(0.21, 0.35, 0.77),
                level(base, 0.0, 0.42),
            ],
        )
        .tight(0.02, 0.02),
        '=' => wide(
            0.42,
            [level(axis - 0.13, 0.0, 0.42), level(axis + 0.13, 0.0, 0.42)],
        )
        .tight(0.02, 0.02),
        '×' => wide(
            0.34,
            [
                line((0.0, axis - 0.17), (0.34, axis + 0.17)),
                line((0.0, axis + 0.17), (0.34, axis - 0.17)),
            ],
        )
        .tight(0.02, 0.02),
        '/' => wide(0.4, [line((0.0, base - 0.08), (0.4, cap + 0.02))]).tight(SLANT, SLANT),
        '\\' => mirrored('/')?,
        '(' => wide(
            0.25,
            [open(&[left(0.68, axis, 0.68).from(128.0).to(232.0)])],
        )
        .tight(0.0, 0.05),
        ')' => mirrored('(')?,
        '[' => wide(
            0.18,
            [open(&[
                at(0.18, cap),
                at(0.0, cap),
                at(0.0, foot),
                at(0.18, foot),
            ])],
        )
        .tight(0.0, 0.03),
        ']' => mirrored('[')?,
        '{' => {
            let r = 0.13;
            let nib = 0.5 * (cap + foot);
            wide(
                0.32,
                [
                    open(&[
                        at(0.32, cap),
                        left(0.04 + 2.0 * r, cap - r, r),
                        right(0.04, nib + r, r).to(-90.0),
                    ])
                    .ends_inside(),
                    open(&[
                        at(0.0, nib),
                        right(0.04, nib - r, r),
                        left(0.04 + 2.0 * r, foot + r, r),
                        at(0.32, foot),
                    ]),
                ],
            )
            .tight(0.05, 0.03)
        }
        '}' => mirrored('{')?,
        '|' => wide(0.0, [upright(0.0, low, cap)]),
        '<' => wide(
            0.4,
            [open(&[
                at(0.4, axis + 0.22),
                at(0.0, axis),
                at(0.4, axis - 0.22),
            ])],
        )
        .tight(0.03, 0.03),
        '>' => mirrored('<')?,
        '^' => wide(
            0.4,
            [open(&[
                at(0.0, cap - 0.26),
                at(0.2, cap),
                at(0.4, cap - 0.26),
            ])],
        )
        .tight(0.03, 0.03),
        '~' => wide(
            0.5,
            [open(&[
                right(0.13, axis - 0.06, 0.13).from(160.0),
                left(0.37, axis + 0.06, 0.13).to(-20.0),
            ])],
        )
        .tight(0.02, 0.02),
        '`' => wide(0.12, [line((0.0, cap), (0.12, cap - 0.16))]).tight(0.03, 0.03),
        '\'' => wide(0.0, [upright(0.0, cap - 0.2, cap)]).tight(0.02, 0.02),
        '"' => wide(
            0.25,
            [upright(0.0, cap - 0.2, cap), upright(0.25, cap - 0.2, cap)],
        )
        .tight(0.02, 0.02),
        '!' => wide(0.0, [upright(0.0, over_dot, cap), dot(0.0, base)]),
        '?' => wide(
            0.4,
            [
                open(&[
                    right(0.2, cap - 0.2, 0.2).from(165.0),
                    at(0.2, over_dot + 0.04),
                    at(0.2, over_dot),
                ]),
                dot(0.2, base),
            ],
        )
        .tight(0.04, 0.04),
        '*' => {
            let r = 0.2;
            let arm = |angle: f64| {
                let (sin, cos) = angle.to_radians().sin_cos();
                let y = cap - r;
                line((r - r * cos, y - r * sin), (r + r * cos, y + r * sin))
            };
            wide(2.0 * r, [arm(90.0), arm(30.0), arm(150.0)]).tight(0.03, 0.03)
        }
        '°' => wide(0.3, [closed(&[left(0.15, cap - 0.15, 0.15)])]).tight(ROUND, ROUND),
        '#' => wide(
            0.64,
            [
                level(0.35, 0.0, 0.6),
                level(0.65, 0.04, 0.64),
                line((0.14, base), (0.22, cap)),
                line((0.42, base), (0.5, cap)),
            ],
        )
        .tight(0.03, 0.03),
        '%' => wide(
            0.88,
            [
                closed(&[left(0.15, cap - 0.15, 0.15)]),
                closed(&[left(0.73, base + 0.15, 0.15)]),
                line((0.23, base), (0.65, cap)),
            ],
        )
        .tight(0.03, 0.03),
        '&' => wide(
            0.6,
            [open(&[
                at(0.6, base),
                right(0.24, cap - 0.16, 0.16),
                left(0.21, base + 0.21, 0.21),
                at(0.59, 0.42),
            ])],
        )
        .tight(ROUND, 0.04),
        '$' => glyph('S', pen)?.with([
            upright(0.26, cap, cap + 0.12).starts_inside(),
            upright(0.26, base - 0.12, base).ends_inside(),
        ]),
        '@' => {
            let r = 0.43;
            // The inner letter, with a stem that runs on into the ring.
            let (from, to, foot, top) = (0.29, 0.59, 0.28, 0.66);
            let hook = r - 0.5 * to;
            let middle = 0.5 * (from + to);
            let bowl = to - middle;
            wide(
                2.0 * r,
                [
                    open(&[
                        at(to, top),
                        left(to + hook, foot + hook, hook),
                        left(r, cap - r, r),
                        left(r, base - 0.1 + r, r).to(-65.0),
                    ]),
                    closed(&[
                        left(middle, top - bowl, bowl),
                        left(middle, foot + bowl, bowl),
                    ]),
                ],
            )
            .tight(ROUND, ROUND)
        }
        _ => return None,
    };
    Some(made)
}
