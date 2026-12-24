//! The solids of an extruded text: one group of separate solids.

use super::union::{touch, union, Steps, TOUCH};
use super::{Area, TextProfile};
use crate::diag::Diagnostic;
use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::span::Span;

/// How far the kernel's volume may lie from area × height, relative to it.
const VOLUME_REL: f64 = 1e-6;

/// The largest number of separate areas in one text. A letter has a handful at most.
const MAX_AREAS: usize = 20_000;

/// The areas of a letter shape, apart from each other, each with its solid once it is needed.
type Pieces = Vec<(Area, Option<Handle>)>;

/// The solids of `text` raised by `height` along +Z.
///
/// What overlaps is united in the plane, exactly, and then raised: the areas of one shape, and
/// letters that overlap each other. So no two solids of the result share material or a wall, and
/// no face has a seam. Solids that touch in a line have that line in common, which a later `cut`
/// or `fuse` needs. A shape is built once and placed for every letter that stands alone. Any
/// failure is `E0443` and names the text and the letters.
pub(crate) fn extrude<B: GeometryBackend>(
    backend: &mut B,
    text: &TextProfile,
    height: f64,
    span: Span,
) -> Result<Handle, Diagnostic> {
    build(backend, text, height).map_err(|(letters, e)| {
        let named: String = letters.iter().map(|&i| text.letters[i].ch).collect();
        let one = if letters.len() == 1 { "" } else { "s" };
        Diagnostic::error(
            format!(
                "could not build the letter{one} {named:?} of the text {:?} ({})",
                text.content, e.message
            ),
            e.span.unwrap_or(span),
        )
        .with_code("E0443")
    })
}

/// The letters that failed, and why.
type Failed = (Vec<usize>, GeometryError);

fn build<B: GeometryBackend>(
    backend: &mut B,
    text: &TextProfile,
    height: f64,
) -> Result<Handle, Failed> {
    let steps = Steps::new();
    let all = || (0..text.letters.len()).collect::<Vec<_>>();
    let mut shapes: Vec<Pieces> = vec![Vec::new(); text.shapes.len()];
    // Every area of every letter: the letter, and the area's place in its shape.
    let mut areas: Vec<(usize, usize)> = Vec::new();
    let mut boxes = Vec::new();
    for (i, letter) in text.letters.iter().enumerate() {
        let shape = text.shape_of(letter).ok_or_else(|| {
            let e = GeometryError::new("internal error: the letter has no shape");
            (vec![i], e)
        })?;
        let pieces = &mut shapes[letter.shape];
        if pieces.is_empty() {
            let united = union(&shape.areas, &steps).map_err(|e| (vec![i], e))?;
            pieces.extend(united.into_iter().map(|area| (area, None)));
        }
        if pieces.is_empty() {
            let e = GeometryError::new("its outline encloses nothing");
            return Err((vec![i], e));
        }
        for (k, (area, _)) in pieces.iter().enumerate() {
            areas.push((i, k));
            boxes.push(area.outer.bounds().moved(letter.at));
        }
        if areas.len() > MAX_AREAS {
            return Err((vec![i], GeometryError::new("too many separate areas")));
        }
    }
    let groups = connected(areas.len(), |a, b| Ok(boxes[a].meets(&boxes[b], TOUCH)))
        .map_err(|e| (all(), e))?;
    let mut solids = Vec::new();
    for group in groups {
        let group: Vec<(usize, usize)> = group.into_iter().map(|g| areas[g]).collect();
        solids.extend(
            group_solids(backend, text, &mut shapes, &group, height, &steps).map_err(|e| {
                let mut letters: Vec<usize> = group.iter().map(|&(i, _)| i).collect();
                letters.dedup();
                (letters, e)
            })?,
        );
    }
    match solids[..] {
        [one] => Ok(one),
        _ => backend.compound(&solids).map_err(|e| (all(), e)),
    }
}

/// The solids of a group of areas (letter, place in its shape) whose boxes hang together.
fn group_solids<B: GeometryBackend>(
    backend: &mut B,
    text: &TextProfile,
    shapes: &mut [Pieces],
    group: &[(usize, usize)],
    height: f64,
    steps: &Steps,
) -> GeometryResult<Vec<Handle>> {
    let placed: Vec<Area> = group
        .iter()
        .map(|&(i, k)| {
            let letter = &text.letters[i];
            shapes[letter.shape][k].0.moved(letter.at)
        })
        .collect();
    // The areas of one letter are united already.
    let united = if group.iter().all(|g| g.0 == group[0].0) {
        placed.clone()
    } else {
        union(&placed, steps)?
    };
    let mut solids = Vec::new();
    if united == placed {
        for &(i, k) in group {
            let letter = &text.letters[i];
            let (area, solid) = &mut shapes[letter.shape][k];
            let solid = match *solid {
                Some(known) => known,
                None => *solid.insert(raised(backend, area, height)?),
            };
            let at = [letter.at.0, letter.at.1, 0.0];
            solids.push(backend.locate(solid, [0.0, 0.0, 1.0], 0.0, at)?);
        }
    } else {
        for area in &united {
            solids.push(raised(backend, area, height)?);
        }
    }
    connected(united.len(), |a, b| touch(&united[a], &united[b], steps))?
        .into_iter()
        .map(|touching| match touching[..] {
            [one] => Ok(solids[one]),
            _ => {
                let members: Vec<Handle> = touching.iter().map(|&k| solids[k]).collect();
                let area: f64 = touching.iter().map(|&k| united[k].area()).sum();
                let solid = backend.fuse_many(&members)?;
                measured(backend, solid, area * height)
            }
        })
        .collect()
}

/// One area raised by `height`.
fn raised<B: GeometryBackend>(backend: &mut B, area: &Area, height: f64) -> GeometryResult<Handle> {
    let face = backend.profile_area(area)?;
    let solid = backend.extrude(face, height)?;
    measured(backend, solid, area.area() * height)
}

/// `solid`, which must have the volume `want` where the backend can measure one.
fn measured<B: GeometryBackend>(
    backend: &mut B,
    solid: Handle,
    want: f64,
) -> GeometryResult<Handle> {
    match backend.volume(solid) {
        Ok(got) if (got - want).abs() > VOLUME_REL * want => Err(GeometryError::new(format!(
            "the kernel's solid has {got:.6} mm³ where the outline has {want:.6} mm³"
        ))),
        _ => Ok(solid),
    }
}

/// The groups of `0..n` that hang together by `linked`, each in order, the groups by their first
/// member.
fn connected(
    n: usize,
    mut linked: impl FnMut(usize, usize) -> GeometryResult<bool>,
) -> GeometryResult<Vec<Vec<usize>>> {
    let mut left: Vec<usize> = (0..n).collect();
    let mut groups = Vec::new();
    while !left.is_empty() {
        let mut group = vec![left.remove(0)];
        let mut next = 0;
        while let Some(&a) = group.get(next) {
            let mut rest = Vec::new();
            for b in left {
                if linked(a, b)? {
                    group.push(b);
                } else {
                    rest.push(b);
                }
            }
            left = rest;
            next += 1;
        }
        group.sort_unstable();
        groups.push(group);
    }
    Ok(groups)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{StubBackend, StubNode};
    use crate::text::{Edge, LetterShape, Loop, LoopVertex, PlacedLetter};

    fn square(size: f64) -> Area {
        let corners = [(0.0, 0.0), (size, 0.0), (size, size), (0.0, size)];
        let vertices = corners
            .iter()
            .map(|&at| LoopVertex {
                at,
                edge: Edge::Line,
            })
            .collect();
        Area {
            outer: Loop { vertices },
            holes: Vec::new(),
        }
    }

    fn text(at: &[f64], size: f64) -> TextProfile {
        TextProfile {
            content: "■".repeat(at.len()),
            shapes: vec![LetterShape {
                areas: vec![square(size)],
            }],
            letters: at
                .iter()
                .map(|&x| PlacedLetter {
                    ch: '■',
                    shape: 0,
                    at: (x, 0.0),
                })
                .collect(),
        }
    }

    // Value: protects=a shape is built once however often its letter stands in the text, and only
    // letters that overlap get a solid of their own; fails_when=every letter is built again; why_new=
    // the result is the same either way, only slower; no_claim=the solids (datum-occt/tests/text.rs)
    #[test]
    fn a_shape_is_built_once() {
        let built = |at: &[f64]| {
            let mut stub = StubBackend::new();
            let span = Span::new(0, 0);
            extrude(&mut stub, &text(at, 2.0), 1.0, span).expect("a text");
            let count = |of: fn(&StubNode) -> bool| stub.nodes().iter().filter(|n| of(n)).count();
            (
                count(|n| matches!(n, StubNode::Extrude { .. })),
                count(|n| matches!(n, StubNode::Fuse { .. })),
            )
        };
        assert_eq!(built(&[0.0, 3.0, 6.0, 9.0]), (1, 0));
        assert_eq!(built(&[0.0, 3.0, 6.0, 7.5]), (2, 0));
    }

    // Value: protects=a letter without anything to fill is an error that names it, not a letter that
    // is missing; fails_when=the empty shape is skipped; why_new=no builder makes one, so nothing
    // else shows it; no_claim=other failures
    #[test]
    fn a_letter_that_encloses_nothing_is_named() {
        let span = Span::new(3, 9);
        let e = extrude(&mut StubBackend::new(), &text(&[0.0], 0.0), 1.0, span)
            .expect_err("nothing to fill");
        assert_eq!(e.code.as_deref(), Some("E0443"));
        assert_eq!(e.span, span);
        assert!(
            e.message.contains("letter \"■\" of the text \"■\""),
            "{}",
            e.message
        );
    }

    // Value: protects=a solid the kernel gets wrong is refused with the text and its letters, one
    // that stands alone and one made of letters that touch, never built into the part; fails_when=
    // `measured` is left out of either way or takes any volume; why_new=the kernel is right about
    // every letter there is a test for; seam=StubBackend::with_volume; no_claim=how far a volume may
    // be off
    #[test]
    fn a_solid_of_the_wrong_volume_is_refused() {
        let mut two = text(&[0.0, 5.0], 2.0);
        two.content = "AB".into();
        two.shapes.push(LetterShape {
            areas: vec![square(3.0)],
        });
        two.letters[0].ch = 'A';
        two.letters[1].ch = 'B';
        two.letters[1].shape = 1;
        let built = |text: &TextProfile, volume: f64| {
            let mut stub = StubBackend::with_volume(volume);
            extrude(&mut stub, text, 1.5, Span::new(3, 9)).map_err(|e| {
                assert_eq!(e.code.as_deref(), Some("E0443"));
                e.message
            })
        };
        // An A has 6 mm³, a B 13.5.
        let refused = built(&two, 6.0).expect_err("a B of 6 mm³");
        assert!(
            refused.contains("letter \"B\" of the text \"AB\""),
            "{refused}"
        );
        assert!(refused.contains("6.000000 mm³"), "{refused}");
        let refused = built(&two, 6.001).expect_err("an A of 6.001 mm³");
        assert!(refused.contains("letter \"A\" of"), "{refused}");
        assert!(built(&text(&[0.0, 5.0], 2.0), 6.0).is_ok());

        // The corners of these two touch, so they are made one solid, which should have 12 mm³.
        let mut touching = text(&[0.0, 2.0], 2.0);
        touching.letters[1].at.1 = 2.0;
        let refused = built(&touching, 6.0).expect_err("two letters of 6 mm³ in all");
        assert!(refused.contains("letters \"■■\" of"), "{refused}");
    }
}
