//! The letters of a text in the script: every distinct shape once, as a constant named by its
//! content, and a call that draws the shapes where the letters stand (the runtime's `letters`).

use std::collections::BTreeMap;

use datum_core::text::{Edge, LetterShape, Loop};

use super::brep::data_key;
use super::expr::number;
use crate::model::TextProfile;

/// A coordinate to 1e-9 mm: a letter is drawn by its numbers alone, and what lies below that is
/// noise that makes a script twice as long.
fn short(v: f64) -> String {
    number((v * 1e9).round() / 1e9)
}

fn list(items: impl Iterator<Item = String>) -> String {
    format!("[{}]", items.collect::<Vec<_>>().join(", "))
}

/// A loop: its vertices `[u, v]`, or `[u, v, u, v]` where an arc through the second point leaves.
fn ring(l: &Loop) -> String {
    list(l.vertices.iter().map(|v| {
        let mut at = vec![v.at.0, v.at.1];
        // (a sketch of letters has lines and arcs only: `validate`)
        if let Edge::Arc { through } = v.edge {
            at.extend([through.0, through.1]);
        }
        list(at.into_iter().map(short))
    }))
}

/// A shape as the script has it: its areas, each its loops, the boundary first.
fn shape(s: &LetterShape) -> String {
    list(s.areas.iter().map(|a| list(a.loops().map(ring))))
}

/// What `letters` draws `text` by, with every letter moved by `by`: a row `[shape, u, v, u, v, …]`
/// per distinct shape, and its stamp, the hash of them. The constant of each shape goes to `shapes` by its
/// name, the hash of its content: the statement that draws it is another one when the shape changes.
pub(super) fn drawn(
    text: &TextProfile,
    by: (f64, f64),
    shapes: &mut BTreeMap<String, String>,
) -> (String, String) {
    let rows = list(text.shapes.iter().enumerate().map(|(k, s)| {
        let outline = shape(s);
        let name = format!("G_{}", data_key(&outline));
        let places = text.letters.iter().filter(|l| l.shape == k);
        let places = places.flat_map(|l| [l.at.0 + by.0, l.at.1 + by.1]);
        let row = list(std::iter::once(name.clone()).chain(places.map(short)));
        shapes.insert(name, outline);
        row
    }));
    let stamp = data_key(&rows);
    (rows, stamp)
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::text::{LetterSource, PlacedLetter, Technical};

    // Value: protects=the statement that draws a letter changes with its shape although the letter
    // stands where it stood, so an edit in place builds it again (`stages::with_marks` hashes
    // statements, not constants), and a shape used twice is one constant; fails_when=the constants
    // are numbered; seam=drawn; no_claim=the edit itself
    #[test]
    fn a_shape_is_named_by_its_content() {
        let drawn = |stroke: f64, shapes: &mut BTreeMap<String, String>| {
            let pen = Technical {
                height: 5.0,
                stroke,
            };
            let at = |x: f64| PlacedLetter {
                ch: 'I',
                shape: 0,
                at: (x, 0.0),
            };
            let text = TextProfile {
                content: "II".to_string(),
                shapes: vec![pen.shape(u32::from('I'))],
                letters: vec![at(0.0), at(2.0000000000004)],
            };
            super::drawn(&text, (1.0, 0.5), shapes)
        };
        let mut shapes = BTreeMap::new();
        let thin = drawn(0.5, &mut shapes);
        assert!(thin.0.ends_with(", 1, 0.5, 3, 0.5]]"), "{thin:?}");
        assert_eq!(drawn(0.5, &mut shapes), thin);
        assert_eq!(shapes.len(), 1);
        assert_ne!(drawn(0.6, &mut shapes), thin);
        assert_eq!(shapes.len(), 2);
    }
}
