//! Which texts can be set, and what is wrong with the others (`E0540`).

use super::{LetterSource, MissingLetter};

/// Of a text without a letter in it.
pub(crate) const ONLY_BLANKS: &str = "the text has only blanks: it needs at least one letter";

/// Whether there is something to set in `text`, or why not.
pub(crate) fn check(text: &str) -> Result<(), &'static str> {
    if text.is_empty() {
        Err("the text is empty: it needs at least one letter")
    } else if text.chars().all(char::is_whitespace) {
        Err(ONLY_BLANKS)
    } else {
        Ok(())
    }
}

/// A mark that is typed behind the letter it stands over.
fn is_mark(ch: char) -> bool {
    ('\u{300}'..='\u{36f}').contains(&ch)
}

/// The one character for `letter` with `mark` over it, where the technical lettering has it.
fn as_one(letter: char, mark: char) -> Option<char> {
    let umlauts = [
        ('A', 'Ä'),
        ('O', 'Ö'),
        ('U', 'Ü'),
        ('a', 'ä'),
        ('o', 'ö'),
        ('u', 'ü'),
    ];
    let found = umlauts.iter().find(|(l, _)| *l == letter)?;
    (mark == '\u{308}').then_some(found.1)
}

/// That `source`, called `name`, has no letter for a character of `text`.
pub(crate) fn no_letter(
    text: &str,
    missing: MissingLetter,
    source: &dyn LetterSource,
    name: &str,
) -> String {
    let MissingLetter { ch, index } = missing;
    let code = format!("U+{:04X}", u32::from(ch));
    let shown = if ch.is_control() || ch.is_whitespace() || is_mark(ch) {
        code
    } else {
        format!("`{ch}` ({code})")
    };
    let hint = if is_mark(ch) {
        let before = index.checked_sub(1).and_then(|i| text.chars().nth(i));
        let one = before
            .and_then(|letter| as_one(letter, ch))
            .filter(|one| source.run(&one.to_string()).is_ok());
        match one {
            Some(one) => {
                format!(": it is a mark over the letter before it, type `{one}` as one character")
            }
            None => ": it is a mark over the letter before it".to_string(),
        }
    } else {
        source
            .reason(missing)
            .map_or(String::new(), |why| format!(": {why}"))
    };
    format!(
        "{name} has no letter for {shown}, character {} of {text:?}{hint}",
        index + 1
    )
}
