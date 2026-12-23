//! The token alphabet for datum cad (LANGUAGE v2), defined as a `logos` lexer.
//!
//! The parser ([`crate::parser`]) consumes `Spanned<Token>` produced by
//! [`crate::lexer`].
//!
//! v2 token changes (the surface redesign):
//! - REMOVED: `param`, `target` keyword tokens (the v1 header is gone).
//! - ADDED: `pub` (visibility), `import` (module declarations), `process` and
//!   `emit` (entry-point statements), `::` ([`Token::ColonColon`], qualified
//!   path access), and a double-quoted string literal ([`Token::Str`]: a text, a
//!   part name, or the path of an `import`).
//!
//! Design notes on literals (these decisions are load-bearing for the parser):
//! - A *unit-suffixed* numeric literal like `2.0mm`, `20deg`, `20N`, `30MPa` is a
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
    #[token("import")]
    Import,
    // `import_geometry <name> "path";` — reference an external B-rep asset
    // (Pillar 5). An EXPLICIT token (longer than `import`); logos prefers the
    // longest match, so `import_geometry` lexes here, never as `import` + an
    // `_geometry` ident.
    #[token("import_geometry")]
    ImportGeometry,
    // `import_assembly <name> "path.step";` — reference a MULTI-BODY external B-rep
    // and explode it into N distinct, non-fused assembly members (assembly-motion
    // inference M0). An EXPLICIT token (longer than `import`); logos prefers the
    // longest match, so `import_assembly` lexes here, never as `import` + an
    // `_assembly` ident. The sibling of `import_geometry` (one solid) — this brings
    // in an assembly (many solids) as a `Part`.
    #[token("import_assembly")]
    ImportAssembly,
    // `import_font <name> "path.ttf";`: a font file of the project.
    #[token("import_font")]
    ImportFont,
    #[token("pub")]
    Pub,
    #[token("struct")]
    Struct,
    #[token("fn")]
    Fn,
    #[token("let")]
    Let,
    #[token("return")]
    Return,
    #[token("process")]
    Process,
    #[token("emit")]
    Emit,
    // `context name: Type = default;` — a module-level CONTEXT parameter: every
    // function of the declaring module may read `name`, and it is passed down to
    // every call into a function of a module that declares the same context
    // (crate::context). Reserved, like the other item keywords.
    #[token("context")]
    Context,
    // Control-flow keywords. Exact `#[token]`s; logos prioritizes them over the
    // `Ident` `#[regex]`, so they become reserved words. Backward-incompat: any
    // identifier literally spelled `if`/`else`/`for`/`in` now fails to lex as an
    // ident.
    #[token("if")]
    If,
    #[token("else")]
    Else,
    #[token("for")]
    For,
    #[token("in")]
    In,

    // ---- identifiers ----
    // Identifiers cover variable/arg/fn/struct/type names, fit classes
    // (H7, g6), process idents (fdm, cnc_mill), and the reserved built-in callee
    // names (require, ensure, obligation, provide, connect). The parser/checker
    // special-cases the reserved callees; the lexer does not.
    #[regex(r"[A-Za-z_][A-Za-z0-9_]*", |lex| lex.slice().to_owned())]
    Ident(String),

    // ---- string literals ----
    // A double-quoted string on one line: a text, a part name or an import path. A
    // backslash keeps the next character inside (`\"`). The captured String EXCLUDES the
    // surrounding quotes; `lexer.rs` resolves its escapes (crate::string_lit).
    #[regex(r#""([^"\\\n]|\\[^\n])*""#, |lex| {
        let s = lex.slice();
        // Strip the surrounding quotes. The regex guarantees both are present.
        s[1..s.len() - 1].to_owned()
    })]
    Str(String),

    // ---- numeric literals ----
    // Real number with an OPTIONAL unit suffix, kept as one token.
    // Matches: 2.0mm, 6.0mm, 20deg, 2.0, 1.2mm, 45deg, 3.14, 20N, 2.5kN, 30MPa,
    // 2GPa ... A leading integer part is required; the fraction and suffix are
    // optional. The suffix alternation spells EXACTLY `units::UNIT_SUFFIXES` (a
    // lexer test keeps the two in sync). The captured String is the full slice
    // (e.g. "2.0mm"); the lexer splits it into (value, unit) when building
    // Spanned<Token>.
    #[regex(r"[0-9]+(\.[0-9]+)?(mm|deg|rad|N|kN|MPa|GPa)?", priority = 3, callback = |lex| lex.slice().to_owned())]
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
    // List delimiters: `[T]` types, `[a, b]` literals, `xs[i]` indexing. logos
    // longest-match makes source order irrelevant.
    #[token("[")]
    LBracket,
    #[token("]")]
    RBracket,
    // `::` (path access) must out-prioritize `:`; logos resolves longest-match
    // so `::` beats `:`.
    #[token("::")]
    ColonColon,
    #[token(":")]
    Colon,
    #[token(";")]
    Semi,
    #[token(",")]
    Comma,
    #[token(".")]
    Dot,
    // `..` (half-open range) must out-prioritize `.`; logos resolves longest-match
    // so `..` beats `.`. In `0..3`, the `Number` regex requires `[0-9]+` AFTER the
    // `\.`, so after `0.` comes `.` (not a digit), the fraction group fails, logos
    // backtracks to match `0` (then reclassified `Int`), then `..` as `DotDot`.
    #[token("..")]
    DotDot,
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
            Token::Import => "`import`",
            Token::ImportGeometry => "`import_geometry`",
            Token::ImportAssembly => "`import_assembly`",
            Token::ImportFont => "`import_font`",
            Token::Pub => "`pub`",
            Token::Struct => "`struct`",
            Token::Fn => "`fn`",
            Token::Let => "`let`",
            Token::Return => "`return`",
            Token::Process => "`process`",
            Token::Emit => "`emit`",
            Token::Context => "`context`",
            Token::If => "`if`",
            Token::Else => "`else`",
            Token::For => "`for`",
            Token::In => "`in`",
            Token::Ident(_) => "identifier",
            Token::Str(_) => "string",
            Token::Number(_) => "number",
            Token::Int(_) => "integer",
            Token::LBrace => "`{`",
            Token::RBrace => "`}`",
            Token::LParen => "`(`",
            Token::RParen => "`)`",
            Token::LBracket => "`[`",
            Token::RBracket => "`]`",
            Token::ColonColon => "`::`",
            Token::Colon => "`:`",
            Token::Semi => "`;`",
            Token::Comma => "`,`",
            Token::Dot => "`.`",
            Token::DotDot => "`..`",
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
