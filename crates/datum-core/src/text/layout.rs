//! Where the letters of a text stand: one run after the other, line under line.

use std::collections::BTreeMap;

use super::{LetterSource, MissingLetter, PlacedLetter, TextProfile};

/// How the lines of a text stand to each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Align {
    /// They start one below the other.
    Left,
    /// Their middles are one below the other.
    Center,
    /// They end one below the other.
    Right,
}

/// `text` set in the letters of `source`, which are `height` high, as one centred block.
pub(crate) fn set(
    text: &str,
    source: &dyn LetterSource,
    height: f64,
    _align: Align,
) -> Result<TextProfile, MissingLetter> {
    let run = source.run(text)?;
    let mut shapes = Vec::new();
    let mut known: BTreeMap<u32, Option<usize>> = BTreeMap::new();
    let mut letters = Vec::new();
    for letter in run.letters {
        let shape = *known.entry(letter.key).or_insert_with(|| {
            let shape = source.shape(letter.key);
            // A blank has no shape.
            shape.bounds().map(|_| {
                shapes.push(shape);
                shapes.len() - 1
            })
        });
        if let Some(shape) = shape {
            letters.push(PlacedLetter {
                ch: letter.ch,
                shape,
                at: letter.at,
            });
        }
    }
    let mut made = TextProfile {
        content: text.to_string(),
        shapes,
        letters,
    };
    if let Some(b) = made.bounds() {
        let middle = 0.5 * (b.min.0 + b.max.0);
        for letter in &mut made.letters {
            letter.at.0 -= middle;
            letter.at.1 -= 0.5 * height;
        }
    }
    Ok(made)
}
