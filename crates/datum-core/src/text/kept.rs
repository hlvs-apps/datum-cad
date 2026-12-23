//! The technical lettering with every letter made once in an evaluation.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

use super::{LetterShape, LetterSource, MissingLetter, Run, Technical};

/// The fuel for making a letter: uniting its strokes takes about half a millisecond.
const FUEL_PER_LETTER: u64 = 500;

/// The letters made so far, by letter height, stroke and key. Each was paid for, so fuel bounds them.
#[derive(Default)]
pub(crate) struct KeptLetters(RefCell<BTreeMap<(u64, u64, u32), LetterShape>>);

/// [`Technical`], which looks into the [`KeptLetters`] before it makes one.
pub(crate) struct Kept {
    pub(crate) letters: Technical,
    pub(crate) made: KeptLetters,
}

impl Kept {
    fn place(&self, key: u32) -> (u64, u64, u32) {
        let Technical { height, stroke } = self.letters;
        (height.to_bits(), stroke.to_bits(), key)
    }
}

impl LetterSource for Kept {
    fn run(&self, text: &str) -> Result<Run, MissingLetter> {
        self.letters.run(text)
    }

    fn shape(&self, key: u32) -> LetterShape {
        let mut made = self.made.0.borrow_mut();
        let shape = made.entry(self.place(key));
        shape.or_insert_with(|| self.letters.shape(key)).clone()
    }

    fn line_spacing(&self) -> f64 {
        self.letters.line_spacing()
    }

    fn cost(&self, text: &str) -> u64 {
        let made = self.made.0.borrow();
        let keys: BTreeSet<u32> = text.chars().map(u32::from).collect();
        let new = keys.iter().filter(|k| !made.contains_key(&self.place(**k)));
        self.letters.cost(text) + FUEL_PER_LETTER * new.count() as u64
    }
}
