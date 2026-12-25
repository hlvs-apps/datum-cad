// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `step.lex`: takes the text of a file apart into words.
//!
//! The rules of `step.lex` stand beside the code. As in flex the rule that takes the most characters wins, counting those
//! it only looks at, and of two that take as many the first one.

use super::read_data::ReadData;
use crate::step_data::ParamType;

/// The words of the grammar, by their numbers in the tables of the parser.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(super) enum Token {
    End = 0,
    Step = 3,
    Header = 4,
    Endsec = 5,
    Data = 6,
    Endstep = 7,
    Scope = 8,
    Endscope = 9,
    Entity = 10,
    Type = 11,
    Ident = 14,
    Quid = 19,
    Semicolon = 21,
    Open = 22,
    Close = 23,
    Comma = 24,
    Equals = 25,
    Slash = 26,
}

pub(super) struct Scanner<'a> {
    text: &'a [u8],
    at: usize,
    line: usize,
    /// Behind `END-ISO-10303-21;`.
    ended: bool,
}

fn is_word(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_'
}

/// How many characters from `from` on are of a kind.
fn run(text: &[u8], from: usize, is: impl Fn(u8) -> bool) -> usize {
    text.get(from..).map_or(0, |t| t.iter().take_while(|&&b| is(b)).count())
}

impl<'a> Scanner<'a> {
    pub fn new(text: &'a [u8]) -> Self {
        Self { text, at: 0, line: 1, ended: false }
    }

    /// The number of the line. The messages of the parser say one more, as in OCCT.
    pub fn lineno(&self) -> usize {
        self.line
    }

    /// The next word. Its text goes to `data`, where the parser finds it.
    pub fn lex(&mut self, data: &mut ReadData) -> Token {
        if self.ended {
            // <End>[^\n] and <*>[\n]: everything behind END-ISO is passed over.
            self.line += self.text[self.at..].iter().filter(|&&b| b == b'\n').count();
            self.at = self.text.len();
        }
        loop {
            occt_parallel::tick();
            let t = self.text;
            let Some(&b) = t.get(self.at) else { return Token::End };
            let start = self.at;
            match b {
                b' ' | b'\t' | b'\r' | 0 => {
                    self.at += 1;
                    continue;
                }
                b'\n' => {
                    self.line += 1;
                    self.at += 1;
                    continue;
                }
                b'\'' => {
                    if let Some(len) = self.quoted() {
                        self.at += len;
                        data.create_new_text(start, len);
                        data.set_type_arg(ParamType::Text);
                        return Token::Quid;
                    }
                    return Token::End;
                }
                b'/' if t.get(start + 1) == Some(&b'*') => {
                    if !self.comment() {
                        return Token::End;
                    }
                    continue;
                }
                _ => {}
            }
            let single = match b {
                b'(' => Token::Open,
                b')' => Token::Close,
                b',' => {
                    data.prepare_new_arg();
                    Token::Comma
                }
                b'=' => Token::Equals,
                b';' => Token::Semicolon,
                b'/' => Token::Slash,
                _ => return self.word(data, b),
            };
            self.at += 1;
            return single;
        }
    }

    /// A string, from its quote on: the length up to the quote before `,` or `)`. Any other quote belongs to it.
    ///
    /// `<Text>[']/[" "\n\r]*[\)\,]`: only blanks and line ends (and, by the way the rule is written, double quotes) may
    /// stand between them.
    fn quoted(&mut self) -> Option<usize> {
        let t = self.text;
        let start = self.at;
        let mut i = start + 1;
        while i < t.len() {
            occt_parallel::tick();
            match t[i] {
                b'\n' => self.line += 1,
                b'\'' => {
                    let end = i + 1 + run(t, i + 1, |b| matches!(b, b' ' | b'"' | b'\n' | b'\r'));
                    if matches!(t.get(end), Some(b')' | b',')) {
                        self.at = start;
                        return Some(i + 1 - start);
                    }
                }
                _ => {}
            }
            i += 1;
        }
        self.at = t.len();
        None
    }

    /// Passes over a comment. `false`: it does not end.
    fn comment(&mut self) -> bool {
        let t = self.text;
        let mut i = self.at + 2;
        while i < t.len() {
            occt_parallel::tick();
            match t[i] {
                b'\n' => self.line += 1,
                b'*' if t.get(i + 1) == Some(&b'/') => {
                    self.at = i + 2;
                    return true;
                }
                _ => {}
            }
            i += 1;
        }
        self.at = t.len();
        false
    }

    /// Everything that is more than one sign.
    fn word(&mut self, data: &mut ReadData, b: u8) -> Token {
        let t = self.text;
        let start = self.at;
        let rest = &t[start..];
        let digits = |from: usize| run(rest, from, |b| b.is_ascii_digit());
        let mut best = (0, Token::Quid, None);
        // `len` counts what is only looked at; `take` is what the word gets.
        let mut offer = |len: usize, token: Token, kind: Option<ParamType>| {
            if len > best.0 {
                best = (len, token, kind);
            }
        };
        if b == b'#' {
            let nb = digits(1);
            if nb > 0 {
                // #[0-9]+/=  and  #[0-9]+/[ \t]*=
                let gap = run(rest, 1 + nb, |b| matches!(b, b' ' | b'\t'));
                let token = if rest.get(1 + nb + gap) == Some(&b'=') { Token::Entity } else { Token::Ident };
                self.at += 1 + nb;
                data.create_new_text(start, 1 + nb);
                return token;
            }
        }
        // [-+0-9][0-9]*
        if matches!(b, b'-' | b'+' | b'0'..=b'9') {
            offer(1 + digits(1), Token::Quid, Some(ParamType::Integer));
        }
        // [-+\.0-9][\.0-9]+  and, with an exponent,  E[-+0-9][0-9]*
        if matches!(b, b'-' | b'+' | b'.' | b'0'..=b'9') {
            let more = run(rest, 1, |b| b == b'.' || b.is_ascii_digit());
            if more > 0 {
                let len = 1 + more;
                offer(len, Token::Quid, Some(ParamType::Real));
                if matches!(rest.get(len), Some(b'E' | b'e')) && matches!(rest.get(len + 1), Some(b'-' | b'+' | b'0'..=b'9')) {
                    offer(len + 2 + digits(len + 2), Token::Quid, Some(ParamType::Real));
                }
            }
        }
        // ["][0-9A-F]+["]
        if b == b'"' {
            let nb = run(rest, 1, |b| b.is_ascii_hexdigit());
            if nb > 0 && rest.get(1 + nb) == Some(&b'"') {
                offer(nb + 2, Token::Quid, Some(ParamType::Hexa));
            }
        }
        // [.]*[A-Z0-9_]+[.]
        let points = run(rest, 0, |b| b == b'.');
        let letters = run(rest, points, is_word);
        if letters > 0 && rest.get(points + letters) == Some(&b'.') {
            offer(points + letters + 1, Token::Quid, Some(ParamType::Enum));
        }
        if b == b'$' {
            offer(1, Token::Quid, Some(ParamType::Void));
        }
        let word = if points == 0 { letters } else { 0 };
        if word > 0 || b == b'&' || b == b'!' {
            self.keywords(rest, word, &mut offer);
        }
        // [^)]
        offer(1, Token::Quid, Some(ParamType::Misc));
        let (len, token, kind) = best;
        self.at += len;
        match token {
            Token::Quid | Token::Type => {
                data.create_new_text(start, len);
                if let Some(kind) = kind {
                    data.set_type_arg(kind);
                }
            }
            // ENDSTEP;.*  and END-ISO...; with everything behind it
            Token::Endstep if rest.len() > 4 && rest[3] == b'-' => self.ended = true,
            _ => {}
        }
        token
    }

    /// The words of the frame, in letters of any case, then every other word as the type of an entity.
    fn keywords(&self, rest: &[u8], word: usize, offer: &mut impl FnMut(usize, Token, Option<ParamType>)) {
        let is = |text: &str| rest.get(..text.len()).is_some_and(|r| r.eq_ignore_ascii_case(text.as_bytes()));
        for (text, token) in
            [("STEP;", Token::Step), ("HEADER;", Token::Header), ("ENDSEC;", Token::Endsec), ("DATA;", Token::Data), ("ENDSTEP;", Token::Endstep)]
        {
            if is(text) {
                offer(text.len(), token, None);
            }
        }
        if is("ENDSTEP;") {
            offer(8 + run(rest, 8, |b| b != b'\n'), Token::Endstep, None);
        }
        for (text, token) in [("END-ISO", Token::Endstep), ("ISO", Token::Step)] {
            if is(text) {
                let len = text.len() + run(rest, text.len(), |b| b.is_ascii_digit() || b == b'-');
                if rest.get(len) == Some(&b';') {
                    offer(len + 1, token, None);
                }
            }
        }
        if is("&SCOPE") {
            offer(6, Token::Scope, None);
        }
        if is("ENDSCOPE") {
            offer(8, Token::Endscope, None);
        }
        if word > 0 {
            offer(word, Token::Type, None);
        }
        if rest.first() == Some(&b'!') {
            let nb = run(rest, 1, is_word);
            if nb > 0 {
                offer(1 + nb, Token::Type, None);
            }
        }
    }
}
