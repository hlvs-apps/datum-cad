//! Which letter heights and strokes can be made.

use super::label::in_full;
use super::Technical;
use crate::units::Quantity;

/// The smallest and the largest letter height (mm).
const HEIGHT: (f64, f64) = (0.1, 10_000.0);

/// The stroke without a `stroke:`, as a part of the height (ISO 3098 type A is 1/14, type B 1/10).
const USUAL_STROKE: f64 = 1.0 / 7.0;

/// The thinnest stroke, as a part of the height: thinner letters lose their small features.
const THINNEST_STROKE: f64 = 1.0 / 1000.0;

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
    let (min, max) = (
        height * THINNEST_STROKE,
        Technical::max_stroke(text, height),
    );
    if (min..=max).contains(&stroke) {
        return Ok(Technical { height, stroke });
    }
    let what = if stroke > max {
        "too wide: the openings of the letters close"
    } else {
        "too thin"
    };
    Err(format!(
        "a stroke of {} is {what}. For this text {} high it is {} to {}",
        mm(stroke),
        mm(height),
        mm(min),
        mm(max)
    ))
}
