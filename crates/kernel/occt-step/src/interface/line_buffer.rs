// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Interface_LineBuffer`: the line that is being written.

/// A line of at most `max` characters, `init` of them blanks before it. `keep` marks a place where the line may be torn:
/// what follows it moves to the next line together with what does not fit any more.
pub(crate) struct LineBuffer {
    line: Vec<u8>,
    max: usize,
    init: usize,
    /// How much was asked for last.
    get: usize,
    /// Negative: marked. Positive: in use, since the last question did not fit.
    keep: isize,
    /// One more than the indent that comes back with the next line; 0: none is put aside.
    frozen: usize,
}

impl LineBuffer {
    pub fn new(max: usize) -> Self {
        Self { line: Vec::with_capacity(max + 1), max, init: 0, get: 0, keep: 0, frozen: 0 }
    }

    /// `SetInitial`. The C++ throws where the indent is as long as the line; the callers never ask for that.
    pub fn set_initial(&mut self, initial: usize) {
        if self.frozen == 0 {
            self.init = initial.min(self.max - 1);
        }
    }

    pub fn set_keep(&mut self) {
        self.keep = -(self.line.len() as isize);
    }

    pub fn can_get(&mut self, more: usize) -> bool {
        self.get = more;
        if self.line.len() + self.init + more <= self.max {
            return true;
        }
        self.keep = self.keep.abs();
        false
    }

    pub fn freeze_initial(&mut self) {
        self.frozen = self.init + 1;
        self.init = 0;
    }

    pub fn clear(&mut self) {
        self.line.clear();
        (self.get, self.keep, self.frozen) = (0, 0, 0);
    }

    /// The length with the indent.
    pub fn len(&self) -> usize {
        self.line.len() + self.init
    }

    /// How many characters still fit.
    pub fn room(&self) -> usize {
        self.max.saturating_sub(self.len())
    }

    /// `Moved`: adds the line and a line break to `out` and begins the next one.
    pub fn move_to(&mut self, out: &mut Vec<u8>) {
        // `Prepare`.
        let blanks = if self.line.len() + self.init > self.max { 0 } else { self.init };
        let fits = self.init == 0 || blanks > 0;
        let mut cut = 0;
        if fits && self.keep > 0 {
            cut = self.keep as usize;
            if (self.line.len() + self.get).saturating_sub(cut + 1) >= self.max {
                cut = 0;
            }
        }
        let kept = if cut > 0 { cut } else { self.line.len() };
        out.resize(out.len() + blanks, b' ');
        out.extend_from_slice(&self.line[..kept.min(self.line.len())]);
        out.push(b'\n');
        // `Keep`.
        if cut > 0 {
            self.line.drain(..cut.min(self.line.len()));
        } else {
            self.line.clear();
            // `Clear` forgets the indent that was put aside, too.
            self.frozen = 0;
        }
        (self.get, self.keep) = (0, 0);
        if self.frozen > 0 {
            self.init = self.frozen - 1;
            self.frozen = 0;
        }
    }

    /// Adds as much of `text` as there is room for.
    pub fn add(&mut self, text: &[u8]) {
        let room = self.room();
        self.line.extend_from_slice(&text[..text.len().min(room)]);
    }
}
