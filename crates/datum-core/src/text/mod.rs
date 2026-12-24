//! Text on parts: the letters of a `text_profile` as exact filled areas.
//!
//! `label.rs` prints numbers into a text. Both letter sources, the technical lettering and a font
//! file of the project, give the same [`LetterShape`]s (lines, circular arcs, Bézier curves).
//! Everything after them (the kernel's solid, the laser contours, the Fusion sketches) reads only a
//! [`TextProfile`].

pub(crate) mod call;
pub(crate) mod centres;
pub(crate) mod content;
mod direction;
mod font;
pub(crate) mod kept;
pub(crate) mod label;
pub(crate) mod layout;
mod lettering;
pub(crate) mod mirrored;
mod outline;
pub(crate) mod size;
mod solid;
mod stroke;
mod union;

pub(crate) use font::too_large;
pub use font::{Font, FontLetters, MAX_ALL_FONTS_BYTES, MAX_FONT_BYTES};
pub use lettering::Technical;
pub use outline::{Area, Bounds, Edge, Loop, LoopVertex};
pub(crate) use solid::extrude;

use std::fmt;

use crate::diag::Diagnostic;
use crate::ir::{Design, Profile, ShapeId, ShapeKind};
use crate::span::Span;

/// The most characters a text has.
pub const MAX_TEXT_CHARS: usize = 256;

/// `E0545`: `what` needs one closed outline, a text has one or more per letter.
pub fn needs_one_outline(what: &str, span: Span) -> Diagnostic {
    Diagnostic::error(
        format!(
            "{what} needs a profile with one closed outline, and a text_profile has several: \
             extrude the text first, then use the solid"
        ),
        span,
    )
    .with_code("E0545")
}

/// The text that `shape` raises to solids, and how high.
pub(crate) fn raised(design: &Design, shape: ShapeId) -> Option<(&TextProfile, f64)> {
    let ShapeKind::Extrude { profile, height } = &design.shapes.get(shape.0)?.kind else {
        return None;
    };
    match design.profiles.get(profile.0)? {
        Profile::Text(text) => Some((text, height.value)),
        _ => None,
    }
}

/// One shape of a letter at its final size (mm). Its origin is the pen position on the baseline.
///
/// The areas of the technical lettering are apart from each other. Those of a font may overlap (an
/// accent on its letter, the pieces of a variable font): the letter is their union.
#[derive(Clone, PartialEq)]
pub struct LetterShape {
    /// The filled areas, each outer loop counterclockwise and its holes clockwise.
    pub areas: Vec<Area>,
}

/// One letter of a [`TextProfile`].
#[derive(Clone, Copy, PartialEq)]
pub struct PlacedLetter {
    /// The character it shows (of a ligature the first one).
    pub ch: char,
    /// Its shape, an index into [`TextProfile::shapes`].
    pub shape: usize,
    /// Where the shape's origin lies in the profile's plane (mm).
    pub at: (f64, f64),
}

/// The profile of a `text_profile`: every distinct letter shape once, and where it stands.
///
/// The numbers are plain mm, not quantities with an expression: a letter's outline is fixed at
/// evaluation, no parameter moves its points on their own.
#[derive(Clone, Debug, PartialEq)]
pub struct TextProfile {
    /// The text as written, for messages.
    pub content: String,
    /// The distinct shapes in order of first use. None is empty: a blank has no letter here.
    pub shapes: Vec<LetterShape>,
    /// The letters in reading order.
    pub letters: Vec<PlacedLetter>,
}

/// `{:?}` has every bit, because the gate cache and the Fusion export hash it. `{:#?}` is short and rounded to
/// a millionth of a µm: it is what the golden file of a design shows, and letters have golden files
/// of their own.
impl fmt::Debug for LetterShape {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if !f.alternate() {
            return f
                .debug_struct("LetterShape")
                .field("areas", &self.areas)
                .finish();
        }
        let holes: usize = self.areas.iter().map(|a| a.holes.len()).sum();
        let filled: f64 = self.areas.iter().map(Area::area).sum();
        write!(
            f,
            "{} areas, {holes} holes, {} edges, {} mm²",
            self.areas.len(),
            self.edge_count(),
            short(filled)
        )?;
        self.bounds().map_or(Ok(()), |b| {
            let ((x0, y0), (x1, y1)) = (shortened(b.min), shortened(b.max));
            write!(f, ", ({x0}, {y0}) to ({x1}, {y1})")
        })
    }
}

/// As [`LetterShape`].
impl fmt::Debug for PlacedLetter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let PlacedLetter { ch, shape, at } = self;
        if !f.alternate() {
            return f
                .debug_struct("PlacedLetter")
                .field("ch", ch)
                .field("shape", shape)
                .field("at", at)
                .finish();
        }
        let (x, y) = shortened(*at);
        write!(f, "{ch:?} is shape {shape} at ({x}, {y})")
    }
}

fn short(v: f64) -> f64 {
    // Adding 0 makes a zero that is not negative.
    (v * 1e9).round() / 1e9 + 0.0
}

fn shortened(p: (f64, f64)) -> (f64, f64) {
    (short(p.0), short(p.1))
}

impl LetterShape {
    /// The exact box around the shape, `None` without an area.
    pub fn bounds(&self) -> Option<Bounds> {
        self.areas
            .iter()
            .map(|a| a.outer.bounds())
            .reduce(Bounds::union)
    }

    /// The number of its outline edges.
    pub fn edge_count(&self) -> usize {
        self.areas
            .iter()
            .flat_map(Area::loops)
            .map(|l| l.vertices.len())
            .sum()
    }
}

impl TextProfile {
    /// The shape of `letter`.
    pub fn shape_of(&self, letter: &PlacedLetter) -> Option<&LetterShape> {
        self.shapes.get(letter.shape)
    }

    /// The exact box around all letters.
    pub fn bounds(&self) -> Option<Bounds> {
        self.letters
            .iter()
            .filter_map(|l| Some(self.shape_of(l)?.bounds()?.moved(l.at)))
            .reduce(Bounds::union)
    }

    /// The number of outline edges of every placed letter together: what later steps are charged by.
    pub fn edge_count(&self) -> usize {
        self.letters
            .iter()
            .filter_map(|l| self.shape_of(l))
            .map(LetterShape::edge_count)
            .sum()
    }
}

/// A letter of a [`Run`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RunLetter {
    /// The character it shows (of a ligature the first one).
    pub ch: char,
    /// Names the shape within its source ([`LetterSource::shape`]).
    pub key: u32,
    /// The pen position from the start of the run (mm).
    pub at: (f64, f64),
}

/// A stretch of text without tab or line break, set in one source.
#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    /// The letters, blanks included (their shape has no area).
    pub letters: Vec<RunLetter>,
    /// How far the pen moved (mm).
    pub advance: f64,
}

/// A character a source has no letter for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MissingLetter {
    /// The character.
    pub ch: char,
    /// Its place in the run, counted in characters.
    pub index: usize,
}

/// The fuel a builtin charges for each character of a text before it asks a [`LetterSource`] for
/// anything.
pub const FUEL_PER_CHARACTER: u64 = 16;

/// Where letters come from: the technical lettering or a font file, at one letter height.
pub trait LetterSource {
    /// Set a run of text: which letters at which pen positions, kerning included.
    fn run(&self, text: &str) -> Result<Run, MissingLetter>;
    /// The shape of a letter of a run, at its final size.
    fn shape(&self, key: u32) -> LetterShape;
    /// The distance between two baselines (mm).
    fn line_spacing(&self) -> f64;
    /// The fuel to charge before [`LetterSource::run`] of `text` and the shapes of its letters, on
    /// top of [`FUEL_PER_CHARACTER`], which pays for asking.
    fn cost(&self, text: &str) -> u64 {
        text.chars().count() as u64
    }
    /// Why `text` cannot be set though every character of it may have a letter. Paid for by
    /// [`FUEL_PER_CHARACTER`].
    fn refusal(&self, _text: &str) -> Option<String> {
        None
    }
    /// Why the letter is missing, where there is more to say than that the source has none.
    fn reason(&self, _missing: MissingLetter) -> Option<String> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a cache that hashes `{:?}` of a design sees the smallest change of a letter;
    // fails_when=the short form of the golden files is used there, and an old verdict is taken for
    // new letters; why_new=the two forms differ for texts only; no_claim=other caches
    #[test]
    fn the_plain_debug_form_has_every_bit() {
        let letters = Technical {
            height: 5.0,
            stroke: 0.7,
        };
        let shape = letters.shape(u32::from('a'));
        let mut other = shape.clone();
        let at = &mut other.areas[0].outer.vertices[0].at;
        at.0 = f64::from_bits(at.0.to_bits() + 1);
        assert_ne!(format!("{shape:?}"), format!("{other:?}"));
        assert_eq!(format!("{shape:#?}"), format!("{other:#?}"));
        let letter = |x| PlacedLetter {
            ch: 'a',
            shape: 0,
            at: (x, 0.0),
        };
        let (a, b) = (letter(0.1), letter(0.1 + 1e-16));
        assert_ne!(format!("{a:?}"), format!("{b:?}"));
        assert_eq!(format!("{a:#?}"), format!("{b:#?}"));
    }
}
