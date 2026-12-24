//! Which way letters run. datum sets each stretch of a text (between tabs and line breaks) one way: to
//! the right, or to the left as Hebrew and Arabic do. One that needs both is refused.

use harfrust::{unicode, Buffer, Direction, Script};

/// Which way `ch` makes its text run; `None` for a sign or a mark, which goes along with the letters.
fn own(ch: char) -> Option<Direction> {
    let script = unicode::script(u32::from(ch));
    let to_the_left = runs_to_the_left(script);
    if ch.is_numeric() {
        // Between letters that run to the left, the digits of these scripts run to the right.
        let turned = [Script::ARABIC, Script::HANIFI_ROHINGYA, Script::GARAY].contains(&script);
        return Some(if to_the_left && !turned {
            Direction::RightToLeft
        } else {
            Direction::LeftToRight
        });
    }
    // The stroke that lengthens Arabic words belongs to no script.
    let lengthens = ch == '\u{640}';
    if !ch.is_alphabetic() || lengthens || script == Script::INHERITED {
        return None;
    }
    Some(if to_the_left {
        Direction::RightToLeft
    } else {
        Direction::LeftToRight
    })
}

fn runs_to_the_left(script: Script) -> bool {
    let mut buffer = Buffer::new();
    buffer.set_script(Some(script));
    buffer.guess_segment_properties();
    buffer.direction() == Direction::RightToLeft
}

/// Which way the stretch `text` runs.
pub(super) fn of(text: &str) -> Direction {
    if text
        .chars()
        .any(|ch| own(ch) == Some(Direction::RightToLeft))
    {
        Direction::RightToLeft
    } else {
        Direction::LeftToRight
    }
}

/// Why `text` cannot be set, if a stretch of it runs both ways.
pub(super) fn both_ways(text: &str) -> Option<String> {
    let mixed = text
        .split(['\n', '\t'])
        .find(|stretch| of(stretch) == Direction::RightToLeft && !right(stretch).is_empty())?;
    Some(format!(
        "the letters of {text:?} run from right to left, but `{}` in it from left to right: datum sets \
         a text one way only. Make a text of its own for each and place them beside each other",
        right(mixed)
    ))
}

/// The first letters or digits in `stretch` that run to the right.
fn right(stretch: &str) -> String {
    let to_the_right = |ch: &char| own(*ch) == Some(Direction::LeftToRight);
    stretch
        .chars()
        .skip_while(|ch| !to_the_right(ch))
        .take_while(to_the_right)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a stretch that needs both ways is refused with what runs the other way, and no
    // other is; fails_when=digits, signs or marks are taken for letters of the wrong side; why_new=
    // the shaper gives every stretch one way without a word; no_claim=signs without a letter or digit
    // that Unicode turns to the right (Braille, notes)
    #[test]
    fn a_stretch_runs_one_way() {
        let (left, right) = (Direction::RightToLeft, Direction::LeftToRight);
        for (text, way, other) in [
            ("אב 25", left, Some("25")),
            ("אבג M6", left, Some("M6")),
            ("M6 אבג", left, Some("M6")),
            ("محمد 12", left, Some("12")),
            ("אב Ж", left, Some("Ж")),
            ("אב 中", left, Some("中")),
            ("אב µ", left, Some("µ")),
            // The digits of Arabic run to the right too.
            ("محمد ١٢", left, Some("١٢")),
            ("محمد ۱۲", left, Some("۱۲")),
            ("אב\n25 אב", left, Some("25")),
            // One stretch each.
            ("אב\t25", left, None),
            ("אב\n25", left, None),
            // Signs and marks go along with the letters.
            ("(אב) [ג] «ד», ה-ו! ז?", left, None),
            ("אב × ± ° % # +", left, None),
            ("שָׁלוֹם", left, None),
            ("محـمد، مُحَمَّد؟", left, None),
            // Digits that run to the left like the letters.
            ("ߞߏ ߁߂", left, None),
            ("߁߂", left, None),
            ("M6 (25) – Ø 3,5", right, None),
            ("Привет 25 µm", right, None),
            ("۱۲٫۵٪", right, None),
            ("(25)", right, None),
            ("", right, None),
        ] {
            assert_eq!(of(text), way, "{text}");
            let said = both_ways(text);
            assert_eq!(said.is_some(), other.is_some(), "{text}: {said:?}");
            let named = said.as_deref().and_then(|s| s.split('`').nth(1));
            assert_eq!(named, other, "{text}");
        }
    }
}
