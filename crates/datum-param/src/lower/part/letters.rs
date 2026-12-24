//! The letters of a text as sketches of the model: native curves in numbers no parameter moves,
//! raised by the extrude's own expression.

use std::collections::BTreeMap;

use datum_core::areas::check_areas;
use datum_core::diag::Diagnostic;
use datum_core::geom::{GeometryBackend, OutlinePoint};
use datum_core::ir::{ProfileId, ShapeId};
use datum_core::text::{Area, LetterShape};

use super::{Fail, PartLowerer, R};
use crate::model::*;

/// The most text (bytes) the numbers of one sketch of letters may print. A target writes a sketch
/// as one statement of a script (Fusion: 30 KB per call with the helpers).
const MAX_SKETCH_TEXT: usize = 10_000;

/// What a number prints, with what stands between two of them.
const NUMBER_TEXT: usize = 13;

/// The filled areas of the letters of `text`, for the check that they are apart; an error where a
/// letter has a curve no sketch can carry.
fn outlines(text: &TextProfile) -> Result<Vec<Vec<Vec<OutlinePoint>>>, String> {
    let mut out = Vec::new();
    for letter in &text.letters {
        let areas = text.shape_of(letter).map_or(&[][..], |s| &s.areas);
        for area in areas {
            let loops = area.loops().map(|l| l.moved(letter.at).outline());
            let loops: Option<Vec<_>> = loops.collect();
            out.push(loops.ok_or_else(|| {
                "the letters of a font file are Bézier curves, which the target's sketches are not \
                 proven to keep exact"
                    .to_string()
            })?);
        }
    }
    Ok(out)
}

/// How much text the outline of `shape` prints.
fn outline_text(shape: &LetterShape) -> usize {
    let loops = shape.areas.iter().flat_map(Area::loops);
    let numbers = |l: &datum_core::text::Loop| -> usize {
        let arcs = l.outline().unwrap_or_default();
        let arcs = arcs.iter().filter(|p| p.arc_through.is_some()).count();
        2 * (l.vertices.len() + arcs)
    };
    loops.map(numbers).sum::<usize>() * NUMBER_TEXT
}

/// The letters of `text` as the sketches that hold them, each within [`MAX_SKETCH_TEXT`]. All letters
/// of one shape are in one sketch, so that a target needs each shape once: a text has 256 letters at
/// most, whose places and one outline always fit.
fn sketches(text: &TextProfile) -> Vec<TextProfile> {
    let mut letters_of: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, letter) in text.letters.iter().enumerate() {
        letters_of.entry(letter.shape).or_default().push(i);
    }
    let mut chunks: Vec<Vec<usize>> = Vec::new();
    let mut used = 0;
    for (shape, letters) in letters_of {
        let outline = text.shapes.get(shape).map_or(0, outline_text);
        let prints = outline + 2 * NUMBER_TEXT * letters.len();
        match chunks.last_mut() {
            Some(chunk) if used + prints <= MAX_SKETCH_TEXT => chunk.extend(letters),
            _ => {
                chunks.push(letters);
                used = 0;
            }
        }
        used += prints;
    }
    chunks
        .into_iter()
        .map(|mut chunk| {
            chunk.sort_unstable();
            only(text, &chunk)
        })
        .collect()
}

/// `text` with the letters `keep` alone and the shapes they have.
fn only(text: &TextProfile, keep: &[usize]) -> TextProfile {
    let mut out = TextProfile {
        content: String::new(),
        shapes: Vec::new(),
        letters: Vec::new(),
    };
    let mut known: BTreeMap<usize, usize> = BTreeMap::new();
    for letter in keep.iter().filter_map(|&i| text.letters.get(i)) {
        let Some(shape) = text.shape_of(letter) else {
            continue;
        };
        let shape = *known.entry(letter.shape).or_insert_with(|| {
            out.shapes.push(shape.clone());
            out.shapes.len() - 1
        });
        out.content.push(letter.ch);
        out.letters
            .push(datum_core::text::PlacedLetter { shape, ..*letter });
    }
    out
}

impl<B: GeometryBackend> PartLowerer<'_, '_, B> {
    /// `extrude(text_profile(…), height)`: a sketch and an extrude per group of letters.
    pub(super) fn letters(
        &mut self,
        id: ShapeId,
        profile: ProfileId,
        text: &TextProfile,
        height: ExprId,
    ) -> R<Vec<BodyId>> {
        let areas = outlines(text).map_err(Fail::Freeze)?;
        // What touches is one solid in datum, whose outline no letter has.
        check_areas(&areas)
            .map_err(|why| Fail::Freeze(format!("its letters are not apart: {why}")))?;
        self.fixed_letters(profile, text);
        let mut bodies = Vec::new();
        for part in sketches(text) {
            let several = part
                .letters
                .iter()
                .filter_map(|l| part.shape_of(l))
                .map(|s| s.areas.len())
                .sum::<usize>()
                > 1;
            let plane = SketchPlane::Base(BasePlane::XY);
            let sketch = FeatureKind::Sketch(Sketch::of_letters(plane, part));
            let sketch = self.feat(id, " profile", sketch);
            let body = self.new_body(id);
            self.feat(
                id,
                "",
                FeatureKind::Extrude {
                    profile: sketch,
                    distance: height,
                    direction: ExtentDirection::Positive,
                    op: BodyOp::New(body),
                },
            );
            if several {
                self.groups.insert(body);
            }
            bodies.push(body);
        }
        Ok(bodies)
    }

    /// The `W0910` of a text whose letters depend on a parameter: a sketch holds them as they are.
    fn fixed_letters(&mut self, profile: ProfileId, text: &TextProfile) {
        let Some(found) = self.cx.report.texts.iter().find(|t| t.profile == profile) else {
            return;
        };
        let names: Vec<String> = found.depends_on.iter().map(|n| format!("`{n}`")).collect();
        let (s, it) = match names.len() {
            1 => ("", "it"),
            _ => ("s", "them"),
        };
        let warning = Diagnostic::warning(
            format!(
                "the text {:?} is exported with the letters it has now: they do not follow \
                 parameter{s} {} — a change of {it} needs a re-export",
                text.content,
                names.join(", ")
            ),
            found.span,
        )
        .with_code("W0910");
        // A text that several solids are made of is said once.
        if self.cx.diagnostics.contains(&warning) {
            return;
        }
        self.cx.diagnostics.push(warning);
        let deps: Vec<&str> = found.depends_on.iter().map(String::as_str).collect();
        let note = "the letters are drawn as they are at export";
        self.cx
            .builder
            .fixed(&format!("text {:?}", text.content), &deps, note);
    }
}
