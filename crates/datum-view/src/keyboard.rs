//! What the keyboard of a phone leaves of the page, for browsers that lay it over the page and move
//! the page up under it (Safari), so that the line one writes in is in sight and the model is not.
//! Others make the page lower themselves, as `index.html` asks them to.

/// The page is so much higher than what one sees of it: less is a rounding or a bar that slides.
const LEAST: f64 = 80.0;

/// What one sees of the page, as the browser's `visualViewport` says, in points.
#[derive(Clone, Copy, Debug)]
pub struct Seen {
    pub height: f64,
    /// How far down the page it begins.
    pub top: f64,
    /// Who enlarges the page sees less of it as well.
    pub scale: f64,
}

/// Where the canvas has to be on a page so high: its upper edge and its height. `None`: it has the
/// whole page.
pub fn canvas(page: f64, seen: Seen) -> Option<(f64, f64)> {
    let enlarged = (seen.scale - 1.0).abs() > 0.01;
    let covered = page - seen.height >= LEAST;
    (covered && !enlarged && seen.height > 0.0).then_some((seen.top, seen.height))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_canvas_is_what_the_keyboard_leaves() {
        let seen = |height, top, scale| Seen { height, top, scale };
        for (what, page, seen, want) in [
            ("no keyboard", 760.0, seen(760.0, 0.0, 1.0), None),
            (
                "up, the page moved",
                760.0,
                seen(420.0, 200.0, 1.0),
                Some((200.0, 420.0)),
            ),
            (
                "up, the page did not",
                760.0,
                seen(420.0, 0.0, 1.0),
                Some((0.0, 420.0)),
            ),
            ("a bar that slides", 760.0, seen(704.0, 0.0, 1.0), None),
            ("an enlarged page", 760.0, seen(380.0, 90.0, 2.0), None),
            ("a page that is not there", 760.0, seen(0.0, 0.0, 1.0), None),
        ] {
            assert_eq!(canvas(page, seen), want, "{what}");
        }
    }
}
