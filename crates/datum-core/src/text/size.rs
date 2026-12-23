//! Which letter heights and strokes can be made.

use super::label::in_full;
use super::Technical;
use crate::units::Quantity;

/// The smallest and the largest letter height (mm).
const HEIGHT: (f64, f64) = (0.1, 10_000.0);

/// The stroke without a `stroke:`, as a part of the height (ISO 3098 type A is 1/14, type B 1/10).
const USUAL_STROKE: f64 = 1.0 / 7.0;

/// The thinnest stroke, as a part of the height and in mm: thinner letters lose their dots.
const THINNEST_STROKE: (f64, f64) = (0.001, 0.001);

fn mm(v: f64) -> String {
    in_full(Quantity::mm(v))
}

/// Why letters cannot be `height` mm high.
pub(crate) fn bad_height(height: f64) -> Option<String> {
    let (min, max) = HEIGHT;
    (!(min..=max).contains(&height)).then(|| {
        format!(
            "letters are {} to {} high, not {}",
            mm(min),
            mm(max),
            mm(height)
        )
    })
}

/// The technical lettering for `text`, `height` mm high (a good height), or why its stroke cannot be
/// `stroke` mm wide.
pub(crate) fn technical(text: &str, height: f64, stroke: Option<f64>) -> Result<Technical, String> {
    let stroke = stroke.unwrap_or(height * USUAL_STROKE);
    let (part, least) = THINNEST_STROKE;
    let min = (height * part).max(least);
    let max = Technical::max_stroke(text, height);
    if (min..=max).contains(&stroke) {
        return Ok(Technical { height, stroke });
    }
    let what = if stroke > max {
        "too wide: the openings of the letters close"
    } else {
        "too thin: the dots of the letters get lost"
    };
    Err(format!(
        "a stroke of {} is {what}. For this text {} high it is {} to {}",
        mm(stroke),
        mm(height),
        mm(min),
        mm(max)
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=no height or stroke that is no size at all reaches the letters, and the one that
    // is usual always fits; fails_when=a comparison lets NaN through, or `height / 7` is refused for a
    // letter with narrow openings; why_new=source text cannot write NaN; no_claim=that the sizes can be
    // built (datum-occt/tests/text.rs)
    #[test]
    fn only_sizes_within_the_limits_are_taken() {
        for height in [0.1, 5.0, 10_000.0] {
            assert_eq!(bad_height(height), None);
            for text in ["M", "@se"] {
                let usual = technical(text, height, None).expect("the usual stroke");
                assert_eq!(usual.stroke, height * USUAL_STROKE);
                let max = Technical::max_stroke(text, height);
                assert!(
                    technical(text, height, Some(max)).is_ok(),
                    "{text} {height}"
                );
                let why = technical(text, height, Some(1.001 * max)).expect_err("too wide");
                assert!(why.ends_with(&format!(" to {}", mm(max))), "{why}");
            }
        }
        for v in [f64::NAN, f64::INFINITY, -5.0, 0.0, 0.099, 10_001.0] {
            assert!(bad_height(v).is_some(), "{v}");
        }
        for v in [f64::NAN, f64::INFINITY, -0.5, 0.0, 0.0049] {
            assert!(technical("M", 5.0, Some(v)).is_err(), "{v}");
        }
        assert!(technical("M", 0.2, Some(0.0009)).is_err());
    }
}
