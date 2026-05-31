//! The token alphabet for datum cad, defined as a `logos` lexer.
//!
//! The token set is FROZEN. The parser ([`crate::parser`]) consumes
//! `Spanned<Token>` produced by [`crate::lexer`].
//!
//! Design notes on literals (these decisions are load-bearing for the parser):
//! - A *unit-suffixed* numeric literal like `2.0mm`, `6.0mm`, `20deg` is a
//!   single [`Token::Number`] carrying the numeric text and the unit suffix
//!   together. The lexer keeps them joined so `2.0mm` is one token, not
//!   `2.0` followed by an identifier `mm`. The `units` stage interprets the
//!   suffix into a `Dimension`.
//! - A *bare* integer like `17` is [`Token::Int`] — used for `Count`.
//! - A bare float like `2.0` (no suffix) is also [`Token::Number`] with an
//!   empty unit, so the grammar treats suffixed and unsuffixed reals uniformly.

use logos::Logos;

/// A lexical token. Keyword tokens are distinct variants; everything else
/// (identifiers, literals, punctuation, operators) carries any needed text.
#[derive(Logos, Clone, Debug, PartialEq, Eq, Hash)]
// Skip ASCII whitespace and `//` line comments between tokens.
#[logos(skip r"[ \t\r\n\f]+")]
#[logos(skip r"//[^\n]*")]
pub enum Token {
    // ---- keywords (language constructs) ----
    #[token("param")]
    Param,
    #[token("target")]
    Target,
    #[token("struct")]
    Struct,
    #[token("fn")]
    Fn,
    #[token("let")]
    Let,
    #[token("return")]
    Return,

    // ---- identifiers ----
    // Identifiers cover variable/param/fn/struct/type names, fit classes
    // (H7, g6), targets (fdm), and the reserved built-in callee names
    // (require, ensure, obligation, provide, connect). The parser/checker
    // special-cases the reserved callees; the lexer does not.
    #[regex(r"[A-Za-z_][A-Za-z0-9_]*", |lex| lex.slice().to_owned())]
    Ident(String),

    // ---- numeric literals ----
    // Real number with an OPTIONAL unit suffix, kept as one token.
    // Matches: 2.0mm, 6.0mm, 20deg, 2.0, 1.2mm, 45deg, 3.14 ...
    // A leading integer part is required; the fraction and suffix are optional.
    // The captured String is the full slice (e.g. "2.0mm"); the lexer splits it
    // into (value, unit) when building Spanned<Token>.
    #[regex(r"[0-9]+(\.[0-9]+)?(mm|deg|rad)?", priority = 3, callback = |lex| lex.slice().to_owned())]
    Number(String),

    // A bare integer with NO unit and NO decimal point: a Count literal.
    // Lower priority than Number so that "17" with no suffix still lexes here;
    // we disambiguate in the lexer (see lexer.rs) by re-checking the slice.
    #[regex(r"[0-9]+", priority = 2, callback = |lex| lex.slice().to_owned())]
    Int(String),

    // ---- punctuation ----
    #[token("{")]
    LBrace,
    #[token("}")]
    RBrace,
    #[token("(")]
    LParen,
    #[token(")")]
    RParen,
    #[token(":")]
    Colon,
    #[token(";")]
    Semi,
    #[token(",")]
    Comma,
    #[token(".")]
    Dot,
    #[token("->")]
    Arrow,

    // ---- operators ----
    #[token("+")]
    Plus,
    #[token("-")]
    Minus,
    #[token("*")]
    Star,
    #[token("/")]
    Slash,
    // Comparisons. Two-char operators must out-prioritize their one-char
    // prefixes; logos resolves longest-match so `>=` beats `>`.
    #[token(">=")]
    Ge,
    #[token(">")]
    Gt,
    #[token("<=")]
    Le,
    #[token("<")]
    Lt,
    #[token("==")]
    EqEq,
    #[token("=")]
    Eq,
}

impl Token {
    /// A short human-readable name for a token *kind*, for use in parser error
    /// messages ("expected `;`, found number"). Payload tokens render their
    /// category, not their text.
    pub fn describe(&self) -> &'static str {
        match self {
            Token::Param => "`param`",
            Token::Target => "`target`",
            Token::Struct => "`struct`",
            Token::Fn => "`fn`",
            Token::Let => "`let`",
            Token::Return => "`return`",
            Token::Ident(_) => "identifier",
            Token::Number(_) => "number",
            Token::Int(_) => "integer",
            Token::LBrace => "`{`",
            Token::RBrace => "`}`",
            Token::LParen => "`(`",
            Token::RParen => "`)`",
            Token::Colon => "`:`",
            Token::Semi => "`;`",
            Token::Comma => "`,`",
            Token::Dot => "`.`",
            Token::Arrow => "`->`",
            Token::Plus => "`+`",
            Token::Minus => "`-`",
            Token::Star => "`*`",
            Token::Slash => "`/`",
            Token::Ge => "`>=`",
            Token::Gt => "`>`",
            Token::Le => "`<=`",
            Token::Lt => "`<`",
            Token::EqEq => "`==`",
            Token::Eq => "`=`",
        }
    }
}
