//! `W0541`: the centres of letters (`O`, `A`, `8`) that fall out where a text is cut right through a
//! part.
//!
//! The finished part is measured, whether it was built or read from a cache: a centre is a piece of
//! its own that lies in the hole of a letter. So a blind pocket, a centre that something holds again
//! and a part that was in several pieces before give no warning.

use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet};

use super::union::{union, Outline, Steps};
use super::{raised, TextProfile};
use crate::assembly::{leaf_members, Transform};
use crate::diag::{Diagnostic, Label};
use crate::geom::{GeometryBackend, GeometryResult, Handle};
use crate::ir::{Design, Shape, ShapeId, ShapeKind};
use crate::printed_thread::reaches;
use crate::tree_walk::{walk, Frame};

/// How far (mm) a corner of a centre may lie from the outline it was cut along.
const GAP: f64 = 1e-4;

/// The most steps the walk to the texts of one part takes.
const WALK_BUDGET: usize = 200_000;

/// The parts of the deliverable `root` that have a text in their tree.
pub(crate) fn parts_to_measure(design: &Design, root: ShapeId) -> Vec<ShapeId> {
    let texts: BTreeSet<ShapeId> = design
        .shapes
        .iter()
        .map(|s| s.id)
        .filter(|&id| raised(design, id).is_some())
        .collect();
    if texts.is_empty() {
        return Vec::new();
    }
    let mut parts = leaf_members(design, root);
    parts.retain(|&part| !design.is_reference(part) && reaches(design, part, &texts));
    parts
}

/// Where a shape stands in a part, and whether it is cut out of the part there.
#[derive(Clone, Copy)]
struct Stands {
    at: Option<Transform>,
    cuts: bool,
}

impl Frame for Stands {
    type Key = (<Option<Transform> as Frame>::Key, bool);

    fn key(&self) -> Self::Key {
        (self.at.key(), self.cuts)
    }

    fn below(&self, shape: &Shape, step: Option<Transform>) -> Self {
        let at = self.at.below(shape, step);
        Stands { at, ..*self }
    }

    fn within(&self, shape: &Shape, input: usize) -> Self {
        let tool = matches!(shape.kind, ShapeKind::Cut | ShapeKind::CutOpt) && input > 0;
        // What is cut out of a tool stays in the part.
        let cuts = self.cuts != tool;
        Stands { cuts, ..*self }
    }
}

/// A text where it is cut out of a part.
struct Placed<'a> {
    shape: ShapeId,
    text: &'a TextProfile,
    height: f64,
    /// From the part into the frame of the letters.
    into: Transform,
}

/// Every copy of a text that is cut out of `part`. One that is raised has no centres to lose.
fn texts_in(design: &Design, part: ShapeId) -> Vec<Placed<'_>> {
    let mut found = Vec::new();
    let mut budget = WALK_BUDGET;
    let start = Stands {
        at: Some(Transform::IDENTITY),
        cuts: false,
    };
    walk(design, part, start, &mut budget, |shape, stands| {
        let Some((text, height)) = raised(design, shape) else {
            return true;
        };
        found.extend(stands.at.filter(|_| stands.cuts).map(|at| Placed {
            shape,
            text,
            height,
            into: at.inverse(),
        }));
        false
    });
    found
}

/// A hole of a letter: the character and the outline in the frame of the letters.
type Hole = (char, Outline);

fn holes_of(text: &TextProfile, steps: &Steps) -> GeometryResult<Vec<Hole>> {
    // The pieces of a font's letter may overlap.
    let shapes: Vec<_> = text
        .shapes
        .iter()
        .map(|s| union(&s.areas, steps))
        .collect::<GeometryResult<_>>()?;
    let mut holes = Vec::new();
    for letter in &text.letters {
        for area in shapes.get(letter.shape).into_iter().flatten() {
            let moved = area.holes.iter().map(|h| h.moved(letter.at));
            holes.extend(moved.map(|h| (letter.ch, Outline::new(h))));
        }
    }
    Ok(holes)
}

impl Placed<'_> {
    /// The character in which of `holes` the piece with these `corners` lies, at the depth of the
    /// text.
    fn around(
        &self,
        holes: &[Hole],
        corners: &[[f64; 3]],
        steps: &Steps,
    ) -> GeometryResult<Option<char>> {
        let corners: Vec<[f64; 3]> = corners.iter().map(|&p| self.into.apply(p)).collect();
        let below_top = corners.iter().any(|p| p[2] < self.height - GAP);
        let above_bottom = corners.iter().any(|p| p[2] > GAP);
        if !(below_top && above_bottom) {
            return Ok(None);
        }
        for (ch, hole) in holes {
            let mut inside = true;
            for p in &corners {
                inside = hole.holds((p[0], p[1]), GAP, steps)?;
                if !inside {
                    break;
                }
            }
            if inside {
                return Ok(Some(*ch));
            }
        }
        Ok(None)
    }
}

/// One warning per text that leaves loose centres in `part`, whose solid `h` (in the part's own
/// frame) is in `pieces` pieces (`None`: not known).
pub(crate) fn warnings<B: GeometryBackend>(
    backend: &mut B,
    design: &Design,
    part: ShapeId,
    h: Handle,
    pieces: Option<usize>,
) -> Vec<Diagnostic> {
    let mark = backend.arena_mark();
    // A backend that cannot tell says nothing.
    let found = loose_centres(backend, design, part, h, pieces).unwrap_or_default();
    // Only what was made to measure goes; a backend that keeps it is none the worse.
    let _ = backend.arena_truncate(mark);
    let mut texts: Vec<(ShapeId, Vec<char>)> = Vec::new();
    for (text, ch) in found {
        match texts.iter_mut().find(|(t, _)| *t == text) {
            Some((_, chars)) => chars.push(ch),
            None => texts.push((text, vec![ch])),
        }
    }
    texts
        .into_iter()
        .filter_map(|(shape, chars)| {
            let (text, _) = raised(design, shape)?;
            Some(fall_out(design, part, shape, &text.content, &chars))
        })
        .collect()
}

/// Every piece of the part that is a centre of a letter and hangs on nothing: its text and the
/// character.
fn loose_centres<B: GeometryBackend>(
    backend: &mut B,
    design: &Design,
    part: ShapeId,
    h: Handle,
    pieces: Option<usize>,
) -> GeometryResult<Vec<(ShapeId, char)>> {
    let steps = Steps::new();
    let texts = texts_in(design, part);
    if texts.is_empty() {
        return Ok(Vec::new());
    }
    let mut holes: BTreeMap<ShapeId, Vec<Hole>> = BTreeMap::new();
    for placed in &texts {
        if let Entry::Vacant(new) = holes.entry(placed.shape) {
            new.insert(holes_of(placed.text, &steps)?);
        }
    }
    let mut centres: Vec<(Handle, (ShapeId, char))> = Vec::new();
    let mut rest: Vec<Handle> = Vec::new();
    for solid in backend.solids_of(h)? {
        let corners: Vec<[f64; 3]> = backend
            .describe_brep(solid)
            .map(|b| b.vertices.iter().map(|v| v.point).collect())
            .unwrap_or_default();
        let mut of = None;
        for placed in &texts {
            let holes = &holes[&placed.shape];
            if let Some(ch) = placed.around(holes, &corners, &steps)? {
                of = Some((placed.shape, ch));
                break;
            }
        }
        match of {
            Some(of) => centres.push((solid, of)),
            None => rest.push(solid),
        }
    }
    if centres.is_empty() {
        return Ok(Vec::new());
    }
    let mut count = |solids: &[Handle]| -> GeometryResult<usize> {
        if solids.is_empty() {
            return Ok(0);
        }
        let all = backend.compound(solids)?;
        backend.connected_pieces(all)
    };
    // What the kernel cannot count is taken for loose: it is a solid of its own.
    if let (Some(all), Ok(others)) = (pieces, count(&rest)) {
        if all != others + centres.len() {
            // Some of them hang on the rest.
            centres.retain(|&(centre, _)| {
                rest.push(centre);
                let with = count(&rest);
                rest.pop();
                !with.is_ok_and(|with| with <= others)
            });
        }
    }
    Ok(centres.into_iter().map(|(_, of)| of).collect())
}

/// The `W0541` of the `text` that `shape` raises: `chars` has the character of every loose centre.
fn fall_out(
    design: &Design,
    part: ShapeId,
    shape: ShapeId,
    text: &str,
    chars: &[char],
) -> Diagnostic {
    let mut named: Vec<char> = text.chars().filter(|c| chars.contains(c)).collect();
    let mut seen = BTreeSet::new();
    named.retain(|c| seen.insert(*c));
    let named: Vec<String> = named.iter().map(|c| format!("`{c}`")).collect();
    let (centres, fall) = if chars.len() == 1 {
        ("centre", "falls")
    } else {
        ("centres", "fall")
    };
    let part_name = design
        .part_name(part)
        .map_or_else(|| "the part".to_string(), |n| format!("part `{n}`"));
    Diagnostic::warning(
        format!(
            "the {centres} of {} {fall} out of {part_name}: the text {text:?} is cut right through \
             it. Cut the text less deep, or leave a bar across these letters",
            named.join(", ")
        ),
        design.shapes[shape.0].span,
    )
    .with_code("W0541")
    .with_label(Label::new(
        design.shapes[part.0].span,
        format!(
            "{} loose here",
            if chars.len() == 1 {
                "it is"
            } else {
                "they are"
            }
        ),
    ))
}
