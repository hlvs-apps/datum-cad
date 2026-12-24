//! Letters from a font file of the project (`import_font`).
//!
//! The module loader reads the file; a [`Font`] is its bytes and needs no disk. Outlines are the
//! font's own Bézier curves, without hinting, a variable font at its default. A contour of a font may
//! run either way, cross itself and overlap others: what the contours of a letter wind about is
//! filled, and that is what a [`LetterShape`] here holds, as areas that are apart.

use std::collections::BTreeMap;
use std::fmt;
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use harfrust::font::glyph::outline::{DrawMemory, DrawOptions, PathSink};
use harfrust::font::Format;
use harfrust::{
    unicode, Buffer, BufferFlags, ClusterLevel, Direction, GlyphId, Script, ShapeOptions,
    ShaperFont,
};
use sha2::{Digest, Sha256};

use super::direction;
use super::outline::Curve;
use super::union::{wound, Steps};
use super::{
    Area, Bounds, Edge, LetterShape, LetterSource, Loop, LoopVertex, MissingLetter, Run, RunLetter,
};

/// The largest font file (bytes).
pub const MAX_FONT_BYTES: u64 = 16 << 20;

/// The largest size of all font files of one design together (bytes). They stay in memory.
pub const MAX_ALL_FONTS_BYTES: u64 = 64 << 20;

/// Why a file with more than [`MAX_FONT_BYTES`] is refused.
pub(crate) fn too_large() -> String {
    format!("it is larger than {} MiB", MAX_FONT_BYTES >> 20)
}

/// The largest number of outline edges of one letter. A real one has a thousand at most.
const MAX_EDGES: usize = 8192;

/// The steps for finding the areas of a letter: a first look that nobody pays for, and what a letter
/// gets that needs more, for [`HARD_FUEL`]. Of 470,000 letters of real fonts fewer than one in two
/// hundred does, and none takes 10 million.
const FIRST_STEPS: usize = 1 << 18;
const HARD_STEPS: usize = 1 << 24;
const HARD_FUEL: u64 = 2048;

/// A TrueType or OpenType font. Two are equal when their files are.
#[derive(Clone)]
pub struct Font(Arc<Inner>);

struct Inner {
    /// As the design names it.
    name: String,
    digest: [u8; 32],
    face: harfrust::Font,
    /// The size of a font unit in letters as they are kept: a power of two, so nothing is rounded,
    /// that makes the em 8 to 16 mm. The union of outlines is made for such sizes.
    unit: f64,
    /// The height of the capitals and the distance of two baselines (font units).
    cap_height: f64,
    line_spacing: f64,
    /// The letters asked for so far.
    letters: Mutex<BTreeMap<u32, Arc<Letter>>>,
}

/// A letter of a font, its em 8 to 16 mm.
struct Letter {
    /// The contours as the font has them.
    contours: Vec<Loop>,
    /// Whether the first look did not find the areas.
    hard: bool,
    /// The areas they fill, or why the letter cannot be used. Of a hard letter once it is used.
    areas: OnceLock<Result<Vec<Area>, String>>,
}

const NOT_A_FONT: &str = "it is not a TrueType or OpenType font (.ttf, .otf)";

impl PartialEq for Font {
    fn eq(&self, other: &Font) -> bool {
        self.0.digest == other.0.digest
    }
}

impl fmt::Debug for Font {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Font({:?}, {})", self.0.name, self.sha256())
    }
}

impl Font {
    /// The font in `bytes`, called `name` in messages, or why it cannot be used.
    pub fn new(name: &str, bytes: Vec<u8>) -> Result<Font, String> {
        if bytes.len() as u64 > MAX_FONT_BYTES {
            return Err(too_large());
        }
        if bytes.starts_with(b"wOFF") || bytes.starts_with(b"wOF2") {
            return Err("it is a web font (WOFF): convert it to .ttf or .otf".into());
        }
        if !matches!(Format::new(&bytes), Some(Format::Sfnt(_))) {
            return Err(NOT_A_FONT.into());
        }
        if bytes.starts_with(b"ttcf") {
            return Err(
                "it is a collection of fonts: save the one you want as a file of its own".into(),
            );
        }
        let whole = tables(&bytes)
            .filter(|tables| tables.iter().all(|(_, end)| *end <= bytes.len() as u64));
        let tables = whole.ok_or("the file is cut off")?;
        let digest = Sha256::digest(&bytes).into();
        let face = harfrust::Font::new(bytes, 0).ok_or(NOT_A_FONT)?;
        if face.outline_glyphs().is_empty() {
            return Err("its letters have no outlines (a bitmap or colour font)".into());
        }
        if !face.charmap().has_unicode() {
            return Err("it does not say which character each letter shows".into());
        }
        let has = |tag: &[u8; 4]| tables.iter().any(|(name, _)| name == tag);
        if !has(b"hhea") || !has(b"hmtx") {
            return Err("it does not say how wide its letters are".into());
        }
        let em = f64::from(face.units_per_em());
        let mut unit = 1.0;
        while em * unit > 16.0 {
            unit *= 0.5;
        }
        let line = face.metrics().h_line();
        let line_spacing = line.map_or(0.0, |l| {
            l.ascender.to_f64() - l.descender.to_f64() + l.line_gap.to_f64()
        });
        let mut inner = Inner {
            name: name.to_string(),
            digest,
            face,
            unit,
            cap_height: 0.0,
            line_spacing,
            letters: Mutex::default(),
        };
        // Some fonts state another height than their capitals have.
        inner.cap_height = inner.height_of('H') / unit;
        if inner.cap_height <= 0.0 {
            let stated = inner.face.metrics().cap_height;
            inner.cap_height = stated.map_or(0.0, |h| h.to_f64());
        }
        if inner.cap_height <= 0.0 {
            return Err("it has no capital height: it states none and has no letter H".into());
        }
        if inner.line_spacing <= 0.0 {
            return Err("it states no distance between lines".into());
        }
        Ok(Font(Arc::new(inner)))
    }

    /// The file as the design names it.
    pub fn name(&self) -> &str {
        &self.0.name
    }

    /// The SHA-256 of the file as it was read, in lower-case hex.
    pub fn sha256(&self) -> String {
        self.0.digest.iter().map(|b| format!("{b:02x}")).collect()
    }
}

/// The tables a font file lists: their names, and where each ends. `None` if the list is cut off.
fn tables(bytes: &[u8]) -> Option<Vec<([u8; 4], u64)>> {
    let count = u16::from_be_bytes(*bytes.get(4..)?.first_chunk()?);
    let (entries, _) = bytes.get(12..)?.as_chunks::<16>();
    let number = |bytes| u64::from(u32::from_be_bytes(bytes));
    let tables = entries
        .get(..usize::from(count))?
        .iter()
        // The name, a checksum, where the table starts and how long it is.
        .map(|&[a, b, c, d, _, _, _, _, e, f, g, h, i, j, k, l]| {
            ([a, b, c, d], number([e, f, g, h]) + number([i, j, k, l]))
        });
    Some(tables.collect())
}

impl Inner {
    /// How high the outline of `ch` reaches, 0 without one.
    fn height_of(&self, ch: char) -> f64 {
        let Some(glyph) = self.face.charmap().map_unicode(ch) else {
            return 0.0;
        };
        let letter = self.letter(glyph.to_u32());
        let bounds = letter
            .contours
            .iter()
            .map(Loop::bounds)
            .reduce(Bounds::union);
        bounds.map_or(0.0, |b| b.max.1)
    }

    /// The letter with this glyph number.
    fn letter(&self, glyph: u32) -> Arc<Letter> {
        let mut letters = self.letters.lock().unwrap_or_else(PoisonError::into_inner);
        let known = letters
            .entry(glyph)
            .or_insert_with(|| Arc::new(Letter::new(self.contours(GlyphId::new(glyph)))));
        known.clone()
    }

    fn contours(&self, glyph: GlyphId) -> Result<Vec<Loop>, String> {
        let broken = || "its outline cannot be read".to_string();
        let outline = self.face.outline_glyphs().get(glyph).ok_or_else(broken)?;
        let mut pen = Pen {
            unit: self.unit,
            at: (0.0, 0.0),
            open: Vec::new(),
            loops: Vec::new(),
            edges: 0,
        };
        outline
            .draw(&DrawOptions::new(), DrawMemory::Scratch, &mut pen)
            .map_err(|_| broken())?;
        pen.close();
        if pen.edges > MAX_EDGES {
            return Err(format!("its outline has more than {MAX_EDGES} edges"));
        }
        let finite = |l: &Loop| {
            let b = l.bounds();
            [b.min.0, b.min.1, b.max.0, b.max.1]
                .iter()
                .all(|v| v.is_finite())
        };
        if !pen.loops.iter().all(finite) {
            return Err(broken());
        }
        Ok(pen.loops)
    }
}

impl Letter {
    fn new(contours: Result<Vec<Loop>, String>) -> Letter {
        let steps = Steps::paid(FIRST_STEPS);
        let (contours, areas) = match contours {
            Ok(contours) => {
                let found = wound(&contours, &steps).map_err(|e| e.message);
                (contours, found)
            }
            Err(why) => (Vec::new(), Err(why)),
        };
        let hard = !steps.are_left();
        Letter {
            contours,
            hard,
            areas: if hard {
                OnceLock::new()
            } else {
                OnceLock::from(areas)
            },
        }
    }

    /// The number of its edges.
    fn edges(&self) -> u64 {
        self.contours.iter().map(|l| l.vertices.len() as u64).sum()
    }

    /// The fuel to charge before [`Letter::areas`].
    fn cost(&self) -> u64 {
        if self.hard {
            HARD_FUEL
        } else {
            0
        }
    }

    /// The areas the letter fills, or why it cannot be used.
    fn areas(&self) -> Result<&[Area], &str> {
        let steps = || Steps::paid(HARD_STEPS);
        let found = self
            .areas
            .get_or_init(|| wound(&self.contours, &steps()).map_err(|e| e.message));
        found.as_deref().map_err(String::as_str)
    }
}

/// Collects the contours of a letter.
struct Pen {
    unit: f64,
    /// Where the pen is.
    at: (f64, f64),
    open: Vec<LoopVertex>,
    loops: Vec<Loop>,
    /// The number of edges so far. Past [`MAX_EDGES`] they are only counted.
    edges: usize,
}

impl Pen {
    fn point(&self, x: f32, y: f32) -> (f64, f64) {
        (f64::from(x) * self.unit, f64::from(y) * self.unit)
    }

    fn edge(&mut self, edge: Edge, to: (f64, f64)) {
        let from = std::mem::replace(&mut self.at, to);
        let nothing = match edge {
            Edge::Line | Edge::Arc { .. } => from == to,
            Edge::Quad { control } => from == to && control == to,
            Edge::Cubic { first, second } => from == to && first == to && second == to,
        };
        if nothing {
            return;
        }
        // A loop has two edges at least, also one that a single curve closes.
        let cuts: &[(f64, f64)] = if from == to {
            &[(0.0, 0.5), (0.5, 1.0)]
        } else {
            &[(0.0, 1.0)]
        };
        self.edges += cuts.len();
        if self.edges > MAX_EDGES {
            return;
        }
        let curve = Curve::new(from, edge, to);
        for &(a, b) in cuts {
            self.open.push(LoopVertex {
                at: if a == 0.0 { from } else { curve.at(a) },
                edge: if b - a == 1.0 { edge } else { curve.part(a, b) },
            });
        }
    }
}

impl PathSink for Pen {
    fn move_to(&mut self, x: f32, y: f32) {
        self.close();
        self.at = self.point(x, y);
    }

    fn line_to(&mut self, x: f32, y: f32) {
        self.edge(Edge::Line, self.point(x, y));
    }

    fn quad_to(&mut self, cx: f32, cy: f32, x: f32, y: f32) {
        let control = self.point(cx, cy);
        self.edge(Edge::Quad { control }, self.point(x, y));
    }

    fn curve_to(&mut self, ax: f32, ay: f32, bx: f32, by: f32, x: f32, y: f32) {
        let (first, second) = (self.point(ax, ay), self.point(bx, by));
        self.edge(Edge::Cubic { first, second }, self.point(x, y));
    }

    fn close(&mut self) {
        if let Some(start) = self.open.first() {
            self.edge(Edge::Line, start.at);
            let vertices = std::mem::take(&mut self.open);
            if vertices.len() > 1 {
                self.loops.push(Loop { vertices });
            }
        }
    }
}

/// The characters of `text`, each with its place, in stretches of one script: a font sets the letters of
/// each script by rules of their own. Blanks, digits and signs go with the letters before them.
fn stretches(text: &str) -> Vec<Vec<(u32, char)>> {
    let mut all: Vec<Vec<(u32, char)>> = Vec::new();
    let mut current = None;
    for (i, ch) in (0..).zip(text.chars()) {
        let script = Some(unicode::script(u32::from(ch)))
            .filter(|s| ![Script::COMMON, Script::INHERITED, Script::UNKNOWN].contains(s));
        match all.last_mut() {
            Some(stretch) if script.is_none() || current.is_none() || script == current => {
                stretch.push((i, ch));
            }
            _ => all.push(vec![(i, ch)]),
        }
        current = script.or(current);
    }
    all
}

/// The letters of a font at one height.
#[derive(Clone, Debug)]
pub struct FontLetters {
    font: Font,
    /// The size of a font unit (mm).
    scale: f64,
}

impl FontLetters {
    /// The letters of `font` with capitals `height` mm high.
    pub fn new(font: Font, height: f64) -> FontLetters {
        let scale = height / font.0.cap_height;
        FontLetters { font, scale }
    }

    /// Set `text` with the font's kerning, marks and ligatures: its stretches of one script, from left to
    /// right. `None` for a font whose tables lead nowhere.
    fn shaped(&self, text: &str) -> Option<Vec<Buffer>> {
        let way = direction::of(text);
        let mut stretches = stretches(text);
        if way == Direction::RightToLeft {
            stretches.reverse();
        }
        let font = ShaperFont::new(&self.font.0.face);
        let set = |stretch: Vec<(u32, char)>| {
            let mut buffer = Buffer::new();
            for (i, ch) in stretch {
                buffer.push(u32::from(ch), i);
            }
            buffer.set_flags(BufferFlags::DO_NOT_INSERT_DOTTED_CIRCLE);
            // Every character by its own number, a mark too.
            buffer.set_cluster_level(ClusterLevel::MonotoneCharacters);
            buffer.set_direction(way);
            buffer.guess_segment_properties();
            harfrust::shape(&font, &mut buffer, ShapeOptions::new()).ok()?;
            buffer.allocation_successful().then_some(buffer)
        };
        stretches.into_iter().map(set).collect()
    }

    /// The first character of `cluster` (some characters that became one letter) that the font does
    /// not have.
    fn missing(&self, cluster: &[(usize, char)]) -> MissingLetter {
        let map = self.font.0.face.charmap();
        let lacks = |ch: char| map.map_unicode(ch).is_none_or(|g| g.to_u32() == 0);
        let found = cluster.iter().find(|c| lacks(c.1)).or(cluster.first());
        let (index, ch) = found.copied().unwrap_or((0, ' '));
        MissingLetter { ch, index }
    }
}

impl LetterSource for FontLetters {
    fn run(&self, text: &str) -> Result<Run, MissingLetter> {
        let chars: Vec<(usize, char)> = text.chars().enumerate().collect();
        let Some(buffers) = self.shaped(text) else {
            return Err(self.missing(&chars));
        };
        let blank = self.font.0.face.charmap().map_unicode(' ');
        let glyphs = || buffers.iter().flat_map(Buffer::glyph_infos);
        let mut starts: Vec<usize> = glyphs().map(|info| info.cluster as usize).collect();
        starts.sort_unstable();
        starts.dedup();
        let cluster = |start: usize| {
            let next = starts.partition_point(|&s| s <= start);
            let end = starts.get(next).copied().unwrap_or(chars.len());
            chars.get(start..end).unwrap_or_default()
        };
        // The characters that show something, and those that must.
        let mut inked = vec![false; chars.len()];
        let mut empty = Vec::new();
        let mut letters = Vec::new();
        let mut pen = (0.0, 0.0);
        let places = buffers.iter().flat_map(Buffer::glyph_positions);
        for (info, at) in glyphs().zip(places) {
            let start = info.cluster as usize;
            let (key, of) = (info.glyph_id, cluster(start));
            let Some(&(_, ch)) = of.first() else {
                continue;
            };
            if key == 0 {
                return Err(self.missing(of));
            }
            match self.font.0.letter(key).areas() {
                Err(_) => return Err(self.missing(of)),
                Ok(areas) if !areas.is_empty() => inked[start] = true,
                Ok(_) if Some(key) == blank.map(|g| g.to_u32()) || ch.is_whitespace() => {}
                Ok(_) => empty.push(start),
            }
            letters.push(RunLetter {
                ch,
                key,
                at: (
                    (pen.0 + f64::from(at.x_offset)) * self.scale,
                    (pen.1 + f64::from(at.y_offset)) * self.scale,
                ),
            });
            pen.0 += f64::from(at.x_advance);
            pen.1 += f64::from(at.y_advance);
        }
        if let Some(&start) = empty.iter().find(|&&start| !inked[start]) {
            return Err(self.missing(cluster(start)));
        }
        Ok(Run {
            letters,
            advance: pen.0 * self.scale,
        })
    }

    fn shape(&self, key: u32) -> LetterShape {
        let letter = self.font.0.letter(key);
        let k = self.scale / self.font.0.unit;
        let areas = letter.areas().unwrap_or_default();
        LetterShape {
            areas: areas.iter().map(|a| a.scaled(k)).collect(),
        }
    }

    fn line_spacing(&self) -> f64 {
        self.font.0.line_spacing * self.scale
    }

    fn cost(&self, text: &str) -> u64 {
        let mut keys: Vec<u32> = (self.shaped(text).iter().flatten())
            .flat_map(Buffer::glyph_infos)
            .map(|info| info.glyph_id)
            .collect();
        keys.sort_unstable();
        let mut cost = 0;
        let mut before = None;
        for key in keys {
            let letter = self.font.0.letter(key);
            cost += 1 + letter.edges();
            // Its areas are found once.
            if before != Some(key) {
                cost += letter.cost();
            }
            before = Some(key);
        }
        cost
    }

    fn refusal(&self, text: &str) -> Option<String> {
        direction::both_ways(text)
    }

    fn reason(&self, missing: MissingLetter) -> Option<String> {
        let glyph = self.font.0.face.charmap().map_unicode(missing.ch)?;
        if glyph.to_u32() == 0 {
            return None;
        }
        match self.font.0.letter(glyph.to_u32()).areas() {
            Err(why) => Some(why.to_string()),
            Ok([]) => Some("it has no outline there (a bitmap or colour letter)".into()),
            Ok(_) => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Subsets of Noto Sans (its licence beside them) made with fontTools' `pyftsubset`: the TrueType
    // font, the OpenType one with CFF outlines, and the variable one, whose letters are made of
    // pieces that overlap. One em is 1000 units, the capitals are 714 high. The one of Noto Sans
    // Arabic has no capitals and says they are 416 high.
    const TTF: &[u8] = include_bytes!("../../tests/fixtures/fonts/NotoSans-subset.ttf");
    const OTF: &[u8] = include_bytes!("../../tests/fixtures/fonts/NotoSans-subset.otf");
    const VARIABLE: &[u8] = include_bytes!("../../tests/fixtures/fonts/NotoSans-wght-subset.ttf");
    const ARABIC: &[u8] = include_bytes!("../../tests/fixtures/fonts/NotoSansArabic-subset.ttf");

    /// The letters of a font in its own units.
    fn units(bytes: &[u8]) -> FontLetters {
        FontLetters::new(Font::new("a font", bytes.to_vec()).expect("a font"), 714.0)
    }

    // Value: protects=each script of a text is set by its own rules; fails_when=the first letter decides
    // for the whole text, or a sign starts a stretch of its own; why_new=no test font has two scripts that
    // run the same way; no_claim=what a font makes of a stretch
    #[test]
    fn a_text_is_set_script_by_script() {
        let parts = |text| -> Vec<String> {
            let of = |s: &Vec<(u32, char)>| s.iter().map(|c| c.1).collect();
            stretches(text).iter().map(of).collect()
        };
        for (text, want) in [
            ("", vec![]),
            ("M6 x 20 µm, Ä!", vec!["M6 x 20 µm, Ä!"]),
            ("12 Ω", vec!["12 Ω"]),
            ("A कि 3 B", vec!["A ", "कि 3 ", "B"]),
            ("אב محمد", vec!["אב ", "محمد"]),
        ] {
            assert_eq!(parts(text), want, "{text:?}");
        }
        let places: Vec<u32> = stretches("A कि").concat().iter().map(|c| c.0).collect();
        assert_eq!(places, [0, 1, 2, 3]);
    }

    /// The areas of the one letter that shows `text`.
    fn areas(letters: &FontLetters, text: &str) -> Vec<Area> {
        let run = letters.run(text).expect("in the font");
        assert_eq!(run.letters.len(), 1, "{text}");
        letters.shape(run.letters[0].key).areas
    }

    /// Where the font lists its table `tag`.
    fn entry(bytes: &[u8], tag: &[u8]) -> usize {
        bytes.windows(4).position(|w| w == tag).expect("the table")
    }

    /// Where the table `tag` starts, and how long it is.
    fn table(bytes: &[u8], tag: &[u8]) -> (usize, usize) {
        let number = |at: usize| {
            let bytes: [u8; 4] = bytes[at..at + 4].try_into().expect("four bytes");
            u32::from_be_bytes(bytes) as usize
        };
        let entry = entry(bytes, tag);
        (number(entry + 8), number(entry + 12))
    }

    /// The font without its table `tag`.
    fn without(bytes: &[u8], tag: &[u8]) -> Vec<u8> {
        let mut out = bytes.to_vec();
        out[entry(bytes, tag)] = b'z';
        out
    }

    /// The font without outlines for its letters, as one that has them as pictures: all its tables,
    /// and the places of the outlines all 0.
    fn without_outlines(bytes: &[u8]) -> Vec<u8> {
        let mut out = bytes.to_vec();
        let (from, length) = table(bytes, b"loca");
        out[from..from + length].fill(0);
        out
    }

    // Value: protects=a letter has exactly the outline the font gives it, whichever way its contours
    // run and whatever curves it has: as many areas and holes, the area to a millionth of a unit;
    // fails_when=an implied point of a TrueType curve is wrong, a hole is lost, filled or given to a
    // dot, or pieces that overlap are counted twice; why_new=nothing else reads fonts; no_claim=
    // other fonts, where the same comparison was made once with 475,000 letters
    #[test]
    fn letters_have_the_areas_the_font_draws() {
        // The areas are fontTools': its area pen, and the winding along scan lines for the letters
        // of the variable font that have pieces.
        type Letter = (&'static str, &'static [usize], f64, f64);
        let cases: [(&[u8], &[Letter]); 3] = [
            (
                TTF,
                &[
                    ("A", &[1], 141_583.25, 1e-6),
                    ("8", &[2], 160_276.791_667, 1e-6),
                    ("ä", &[1, 0, 0], 134_143.416_667, 1e-6),
                    ("g", &[1], 170_486.666_667, 1e-6),
                ],
            ),
            (
                OTF,
                &[
                    ("A", &[1], 141_560.0, 1e-6),
                    ("8", &[2], 160_268.95, 1e-6),
                    ("ä", &[1, 0, 0], 134_157.45, 1e-6),
                    ("g", &[1], 170_431.75, 1e-6),
                ],
            ),
            (
                VARIABLE,
                &[
                    ("A", &[1], 141_563.541_667, 1e-6),
                    ("ŧ", &[0], 94_266.9, 0.2),
                    ("Ɇ", &[2], 174_715.0, 1e-6),
                    ("Ç", &[0], 141_157.7, 2.0),
                ],
            ),
        ];
        for (font, expected) in cases {
            let letters = units(font);
            for &(ch, holes, area, off) in expected {
                let mut found = areas(&letters, ch);
                found.sort_by(|a, b| b.area().total_cmp(&a.area()));
                let got: Vec<usize> = found.iter().map(|a| a.holes.len()).collect();
                assert_eq!(got, holes, "{ch}");
                let sum: f64 = found.iter().map(Area::area).sum();
                assert!((sum - area).abs() <= off + 1e-6, "{ch}: {sum} {area}");
                for a in &found {
                    assert!(a.outer.area() > 0.0 && a.holes.iter().all(|h| h.area() < 0.0));
                }
            }
        }
        // Straight edges keep their corners, curves stay curves of their kind.
        let slash = &areas(&units(TTF), "/")[0].outer;
        assert_eq!(slash.vertices.len(), 4);
        let kinds = |font: &[u8]| {
            let round = &areas(&units(font), "o")[0].outer;
            let quads = round.edges().filter(|e| matches!(e.1, Edge::Quad { .. }));
            let cubics = round.edges().filter(|e| matches!(e.1, Edge::Cubic { .. }));
            (quads.count() > 0, cubics.count() > 0)
        };
        assert_eq!((kinds(TTF), kinds(OTF)), ((true, false), (false, true)));
    }

    // Value: protects=letters stand where the font puts them at the height asked for: kerning,
    // ligatures and marks, scaled by the capitals; fails_when=the em is taken for the height,
    // kerning is dropped, or a mark stands after its letter; why_new=no other test shapes text;
    // no_claim=scripts that join or run to the left
    #[test]
    fn a_run_has_the_fonts_kerning_ligatures_and_marks() {
        for font in [TTF, OTF, VARIABLE] {
            let letters = FontLetters::new(Font::new("a font", font.to_vec()).expect("ok"), 7.14);
            let run = |text: &str| {
                let run = letters.run(text).expect("in the font");
                let at: Vec<(char, i64, i64)> = run
                    .letters
                    .iter()
                    .map(|l| {
                        let hundredths = |v: f64| {
                            assert!((v * 100.0 - (v * 100.0).round()).abs() < 1e-9, "{v}");
                            (v * 100.0).round() as i64
                        };
                        (l.ch, hundredths(l.at.0), hundredths(l.at.1))
                    })
                    .collect();
                (at, (run.advance * 100.0).round() as i64)
            };
            assert_eq!(run("AV"), (vec![('A', 0, 0), ('V', 599, 0)], 1199));
            assert_eq!(
                run("HO H").0.iter().map(|l| l.0).collect::<String>(),
                "HO H"
            );
            assert_eq!(run("fi").0.len(), 1, "a ligature");
            // One letter, or one of two characters that shows the first.
            assert_eq!(run("ä"), (vec![('ä', 0, 0)], 561));
            assert_eq!(run("a\u{308}"), (vec![('a', 0, 0)], 561));
            assert_eq!(run("x\u{308}").0, [('x', 0, 0), ('\u{308}', 264, 0)]);
            assert_eq!(run(""), (vec![], 0));
            // (1069 + 293) / 714 of the height.
            assert!((letters.line_spacing() - 13.62).abs() < 1e-9);
            // A capital is as high as asked for, and one shape serves every height.
            let h = letters.run("H").expect("H").letters[0].key;
            let bounds = letters.shape(h).bounds().expect("an outline");
            assert!((bounds.max.1 - 7.14).abs() < 1e-12 && bounds.min.1.abs() < 1e-12);
            let other = FontLetters::new(letters.font.clone(), 14.28);
            let double = letters.shape(h).areas[0].scaled(2.0);
            assert_eq!(other.shape(h).areas, [double]);
        }
    }

    // Value: protects=a character the font cannot show is named with its place, a mark and one in
    // the middle of a ligature included, and so is one that has a letter without an outline;
    // fails_when=an empty box or nothing is set for it; why_new=the font decides, no other code can;
    // no_claim=the message (builders)
    #[test]
    fn a_character_without_a_letter_is_named() {
        let letters = units(TTF);
        let missing = |text: &str| letters.run(text).expect_err("not in the font");
        for (text, ch, index) in [
            ("A§", '§', 1),
            ("a\u{327}", '\u{327}', 1),
            ("ffi\u{327}", '\u{327}', 3),
            ("Привет", 'П', 0),
        ] {
            assert_eq!(missing(text), MissingLetter { ch, index }, "{text}");
            assert_eq!(letters.reason(missing(text)), None);
        }
        let letters = units(&without_outlines(TTF));
        let gone = letters.run("A 8").expect_err("no outline");
        assert_eq!(gone, MissingLetter { ch: 'A', index: 0 });
        let why = letters.reason(gone).expect("a reason");
        assert!(why.contains("no outline"), "{why}");
        assert_eq!(letters.run(" ").expect("a blank").letters.len(), 1);
    }

    // Value: protects=a text is as high as it says: the H of the font is, whatever the font states;
    // fails_when=the stated height is taken although there is an H, or none is left without an H;
    // why_new=every text in a font is scaled by it; no_claim=an H that is not as high as the others
    #[test]
    fn capitals_are_as_high_as_the_h() {
        let height = |bytes: &[u8]| {
            let font = Font::new("a font", bytes.to_vec()).expect("a font");
            font.0.cap_height
        };
        let (os2, _) = table(TTF, b"OS/2");
        let mut wrong = TTF.to_vec();
        let stated = &mut wrong[os2 + 88..os2 + 90];
        assert_eq!(stated, 714_u16.to_be_bytes());
        stated.copy_from_slice(&600_u16.to_be_bytes());
        for font in [TTF, OTF, VARIABLE, &wrong, &without(TTF, b"OS/2")] {
            assert_eq!(height(font), 714.0);
        }
        // An H without an outline, and none.
        assert_eq!(height(&without_outlines(&wrong)), 600.0);
        assert_eq!(height(ARABIC), 416.0);
    }

    // Value: protects=letters that run to the left stand from right to left with their signs, brackets
    // turned round, and digits alone from left to right; fails_when=the way is not given to the
    // shaper, or guessed from the script of a digit; why_new=no other font here runs to the left;
    // no_claim=letters that join
    #[test]
    fn letters_that_run_to_the_left_stand_in_their_order() {
        let letters = FontLetters::new(Font::new("a font", ARABIC.to_vec()).expect("ok"), 416.0);
        let run = |text: &str| {
            let run = letters.run(text).expect("in the font").letters;
            let at = run.iter().map(|l| (l.ch, l.at.0.round() as i64));
            (at.collect::<Vec<_>>(), run.iter().map(|l| l.key).collect())
        };
        let key = |text: &str| -> Vec<u32> { run(text).1 };
        let (at, _) = run("دار!");
        assert_eq!(at, [('!', 0), ('ر', 269), ('ا', 636), ('د', 874)]);
        let (at, keys) = run("«دا»");
        assert_eq!(at, [('»', 0), ('ا', 509), ('د', 747), ('«', 1224)]);
        assert_eq!(keys, [key("«"), key("ا"), key("د"), key("»")].concat());
        for digits in ["12", "١٢", "۱۲", "۱٫۲", "12٪"] {
            let set: String = run(digits).0.iter().map(|l| l.0).collect();
            assert_eq!(set, digits);
        }
        assert_eq!(letters.refusal("دار!"), None);
        assert!(letters.refusal("دار 12").is_some());
    }

    // Value: protects=a file that is no usable font is refused with the reason; fails_when=one is
    // taken and its letters are missing or have no size; why_new=the file is the user's; no_claim=
    // what the loader refuses before (cli_font.rs)
    #[test]
    fn a_file_that_is_no_usable_font_says_why() {
        let collection = [b"ttcf\0\x01\0\0\0\0\0\x02\0\0\0\x14\0\0\0\x14", TTF].concat();
        let large = vec![0; MAX_FONT_BYTES as usize + 1];
        for (bytes, why) in [
            (Vec::new(), "not a TrueType or OpenType font"),
            (b"import_font brand;".to_vec(), "not a TrueType"),
            (
                b"%!PS-AdobeFont-1.0: Brand, a Type 1 font".to_vec(),
                "not a TrueType",
            ),
            ([b"wOF2", TTF].concat(), "web font"),
            (collection, "a collection of fonts"),
            (TTF[..TTF.len() - 9].to_vec(), "cut off"),
            (large, "larger than 16 MiB"),
            (without(TTF, b"glyf"), "no outlines"),
            (without(OTF, b"CFF "), "no outlines"),
            (without(TTF, b"cmap"), "which character"),
            (without(TTF, b"hhea"), "how wide"),
            (without(TTF, b"hmtx"), "how wide"),
            (
                without(&without_outlines(TTF), b"OS/2"),
                "no capital height",
            ),
        ] {
            let said = Font::new("a font", bytes).expect_err(why);
            assert!(said.contains(why), "{said} / {why}");
        }
        // Cut anywhere in the list of tables, of which there are 16 bytes each after the first 12.
        for font in [TTF, OTF] {
            let list = 12 + 16 * usize::from(font[5]);
            for end in 12..=list {
                let said = Font::new("a font", font[..end].to_vec()).expect_err("cut");
                assert!(said.contains("cut off"), "{end}: {said}");
            }
        }
        for end in (0..TTF.len()).step_by(97) {
            assert!(Font::new("a font", TTF[..end].to_vec()).is_err(), "{end}");
        }
    }

    /// Set a text in `bytes` if it is a font: this must end, soon and without a panic.
    fn try_font(bytes: &[u8]) {
        let Ok(font) = Font::new("a font", bytes.to_vec()) else {
            return;
        };
        let letters = FontLetters::new(font, 5.0);
        for text in ["AVTÄ8", "ŧfi Bx\u{308}"] {
            // A design could not pay for more.
            if letters.cost(text) > 1_000_000 {
                continue;
            }
            for letter in letters.run(text).map(|r| r.letters).unwrap_or_default() {
                for area in letters.shape(letter.key).areas {
                    assert!(area.area() > 0.0 && area.area().is_finite());
                }
            }
        }
    }

    // Value: protects=a damaged or hostile font ends in an error or in some letters, never in a
    // panic, a hang or a letter without a size; fails_when=a number of the file is trusted;
    // why_new=the file is the user's; no_claim=fonts made to be slow (below)
    #[test]
    fn damaged_fonts_neither_panic_nor_hang() {
        let mut seed = 1_u64;
        let mut below = |n: usize| {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            (seed >> 33) as usize % n
        };
        for font in [TTF, OTF, VARIABLE] {
            for _ in 0..FUZZ {
                let mut bytes = font.to_vec();
                for _ in 0..1 + below(8) {
                    let at = below(bytes.len());
                    bytes[at] = [0, 0xff, 0x7f, 0x80, below(256) as u8][below(5)];
                }
                try_font(&bytes);
            }
        }
    }

    // Value: protects=the evaluator can charge a text before the work, and pays the same whatever was
    // asked before; fails_when=the cost is taken from what is known by then, or a letter that is
    // hard to join is free; why_new=a design must not run longer than its fuel; no_claim=the time
    #[test]
    fn the_cost_of_a_text_is_known_before_and_stays() {
        let letters = units(TTF);
        // T and H have straight edges only: 8 and 12.
        let cost = letters.cost("TTH");
        assert_eq!(cost, 3 + 8 + 8 + 12);
        letters.run("TTH").expect("in the font");
        assert_eq!(letters.cost("TTH"), cost);
        // Twenty bars across each other: more than a first look finds.
        let bar = |k: usize| {
            let (at, long) = (0.2 * (k / 2) as f64, 5.0);
            let points = if k.is_multiple_of(2) {
                [(at, 0.0), (at + 0.1, 0.0), (at + 0.1, long), (at, long)]
            } else {
                [(0.0, at), (long, at), (long, at + 0.1), (0.0, at + 0.1)]
            };
            let vertices = points.map(|at| LoopVertex {
                at,
                edge: Edge::Line,
            });
            Loop {
                vertices: vertices.to_vec(),
            }
        };
        let hard = Letter::new(Ok((0..20).map(bar).collect()));
        assert_eq!((hard.edges(), hard.cost()), (80, HARD_FUEL));
        // 10 bars of 5 × 0.1 each way that share 100 squares.
        let area: f64 = hard.areas().expect("areas").iter().map(Area::area).sum();
        assert!((area - 9.0).abs() < 1e-9, "{area}");
        assert_eq!(hard.cost(), HARD_FUEL);
        // Far more than any letter has: an error, not minutes.
        let bars = |k: usize| bar(k).moved((0.0, 0.001 * k as f64));
        let endless = Letter::new(Ok((0..1000).map(bars).collect()));
        let why = endless.areas().expect_err("too many");
        assert!(why.contains("too many edges"), "{why}");
    }

    /// How many damaged copies of each font are tried.
    const FUZZ: usize = 200;
}
