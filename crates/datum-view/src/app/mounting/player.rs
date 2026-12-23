//! Playing the steps of a mounting: which one is shown, how far it is, and when the next one is
//! due.

use datum_view_proto::Step;

/// So many seconds a step moves for every key of its longest track, and at least and at most.
const PER_KEY: f64 = 0.15;
const MOVES: (f64, f64) = (1.2, 5.0);

/// Then the parts rest for so long before the next step, and longer while its words need so many
/// seconds a letter to be read.
const REST: f64 = 0.8;
const PER_LETTER: f64 = 0.045;
const READS: (f64, f64) = (1.6, 6.0);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Run {
    #[default]
    Still,
    /// To the end of this step.
    Step,
    /// To the end of the last one.
    All,
}

#[derive(Debug, Default)]
pub struct Player {
    /// The step, and for how many seconds it is shown already. `None`: nothing has begun, and
    /// everything is in its place.
    at: Option<(usize, f64)>,
    run: Run,
}

/// So long something of the step moves.
fn moves(step: &Step) -> f64 {
    let keys = step.tracks.iter().map(|t| t.keys.len()).max();
    keys.map_or(0.0, |n| (PER_KEY * n as f64).clamp(MOVES.0, MOVES.1))
}

/// So long it is shown before the next one.
fn lasts(step: &Step) -> f64 {
    let letters = step.text.chars().count() as f64;
    let reads = (PER_LETTER * letters).clamp(READS.0, READS.1);
    (moves(step) + REST).max(reads)
}

/// Slowly off and slowly in.
pub fn eased(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

impl Player {
    /// The step, and how far it is from 0 to 1.
    pub fn at(&self, steps: &[Step]) -> Option<(usize, f64)> {
        let (step, time) = self.at?;
        let all = moves(steps.get(step)?);
        let done = if time >= all { 1.0 } else { eased(time / all) };
        Some((step, done))
    }

    /// The step that is shown.
    pub fn step(&self) -> Option<usize> {
        Some(self.at?.0)
    }

    pub fn begun(&self) -> bool {
        self.at.is_some()
    }

    /// All is mounted.
    pub fn finished(&self, steps: &[Step]) -> bool {
        self.at(steps)
            .is_some_and(|(step, done)| step + 1 == steps.len() && done >= 1.0)
    }

    pub fn runs(&self) -> bool {
        self.run != Run::Still
    }

    /// Go on from here to the end, or from the beginning once that is reached.
    pub fn play(&mut self, steps: &[Step]) {
        self.at = match self.at {
            Some((step, time)) if !self.finished(steps) => {
                // Who presses it at the end of a step has looked at that one.
                let rests = steps.get(step).is_some_and(|s| time >= moves(s));
                Some((step, if rests { f64::INFINITY } else { time }))
            }
            _ => Some((0, 0.0)),
        };
        self.run = Run::All;
    }

    pub fn pause(&mut self) {
        self.run = Run::Still;
    }

    /// Show this step from its beginning to its end.
    pub fn show(&mut self, step: usize, steps: &[Step]) {
        if step < steps.len() {
            self.at = Some((step, 0.0));
            self.run = Run::Step;
        }
    }

    /// As it is when this step is done, or the last one if there are not so many.
    pub fn end_of(&mut self, step: usize, steps: &[Step]) {
        let step = step.min(steps.len().saturating_sub(1));
        self.at = steps.get(step).map(|s| (step, moves(s)));
        self.run = Run::Still;
    }

    /// The step after this one, if there is one.
    pub fn next(&self, steps: &[Step]) -> Option<usize> {
        let next = self.step().map_or(0, |s| s + 1);
        (next < steps.len()).then_some(next)
    }

    /// Take this step back.
    pub fn back(&mut self, steps: &[Step]) {
        match self.step().and_then(|s| s.checked_sub(1)) {
            Some(before) => self.end_of(before, steps),
            None => *self = Player::default(),
        }
    }

    /// So many seconds have passed. Whether anything is elsewhere now.
    pub fn go_on(&mut self, seconds: f64, steps: &[Step]) -> bool {
        let before = self.at(steps);
        if let Some((_, time)) = self.at.as_mut().filter(|_| self.run != Run::Still) {
            *time += seconds;
        }
        while let (Some((step, time)), true) = (self.at, self.runs()) {
            let Some(shown) = steps.get(step) else {
                *self = Player::default();
                break;
            };
            let (moves, lasts) = (moves(shown), lasts(shown));
            let last = step + 1 == steps.len();
            if time >= moves && (last || self.run == Run::Step) {
                self.end_of(step, steps);
            } else if time >= lasts {
                // One frame that took long is not worth a step.
                let over = if time.is_finite() { time - lasts } else { 0.0 };
                self.at = Some((step + 1, over));
            } else {
                break;
            }
        }
        self.at(steps) != before
    }

    /// In how many seconds there is something new to see; at once while something moves.
    pub fn due(&self, steps: &[Step]) -> Option<f64> {
        let (step, time) = self.at.filter(|_| self.runs())?;
        let shown = steps.get(step)?;
        Some(match time < moves(shown) {
            true => 0.0,
            false => (lasts(shown) - time).max(0.0),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_view_proto::{Key, Pose, Track};

    fn step(keys: usize, text: &str) -> Step {
        let key = |i| Key {
            at: i as f64 / (keys - 1) as f64,
            pose: Pose::STILL,
        };
        Step {
            text: text.into(),
            brings: vec![1],
            tracks: match keys {
                0 => vec![],
                _ => vec![Track {
                    nodes: vec![1],
                    pivot: [0.0; 3],
                    keys: (0..keys).map(key).collect(),
                }],
            },
            ..Step::default()
        }
    }

    /// Frames of any length show the same steps, and come to rest at the end of the last.
    #[test]
    fn it_ends_at_the_last_step_however_long_the_frames_are() {
        let steps = [step(2, "one"), step(0, "press it in"), step(70, "screw")];
        for frame in [0.016, 0.25, 3.0, 100.0] {
            let mut p = Player::default();
            p.play(&steps);
            let mut seen = Vec::new();
            for _ in 0..10_000 {
                seen.extend(p.at(&steps));
                p.go_on(frame, &steps);
                assert_eq!(p.runs(), p.due(&steps).is_some());
                if !p.runs() {
                    break;
                }
            }
            assert!(p.finished(&steps) && !p.runs(), "{frame}: {p:?}");
            assert_eq!(p.at(&steps), Some((2, 1.0)));
            let order = seen.windows(2).all(|w| w[0].0 <= w[1].0);
            assert!(order, "{frame}: never back");
            if frame < 1.0 {
                let shown: std::collections::BTreeSet<_> = seen.iter().map(|s| s.0).collect();
                assert_eq!(shown.len(), 3, "{frame}");
            }
        }
    }

    /// While the parts rest no frame is needed until the next step.
    #[test]
    fn it_wakes_when_the_next_step_is_due() {
        let steps = [step(2, "one"), step(2, "two")];
        let mut p = Player::default();
        assert_eq!(p.due(&steps), None);
        p.play(&steps);
        assert_eq!(p.due(&steps), Some(0.0));
        p.go_on(MOVES.0, &steps);
        assert_eq!(p.at(&steps), Some((0, 1.0)));
        let rest = p.due(&steps).unwrap();
        assert!(rest > 0.5, "{rest}");
        assert!(!p.go_on(rest - 0.01, &steps), "nothing moved");
        assert!(p.go_on(0.02, &steps));
        assert_eq!(p.step(), Some(1));
        // Paused at the end of a step it goes on with the next one at once.
        p.end_of(0, &steps);
        assert_eq!(p.due(&steps), None);
        p.play(&steps);
        p.go_on(0.0, &steps);
        assert_eq!(p.at(&steps), Some((1, 0.0)));
    }
}
