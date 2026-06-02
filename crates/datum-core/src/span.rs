//! Source spans and span-carrying wrappers.
//!
//! A [`Span`] is a byte range into the original source string. Every AST node,
//! IR node, and diagnostic carries one so errors can be localized back to the
//! exact construct that produced them. Spans are FROZEN: downstream stages
//! (type checker, evaluator, static checks, diagnostics) all depend on this
//! representation, and the design doc requires "span mapping stays entirely on
//! the Rust side".

use std::ops::Range;

/// A byte range `[start, end)` into the original source text.
///
/// We deliberately use a plain `Range<usize>` (newtyped) rather than
/// `std::ops::Range` directly so it can be `Copy` and `Ord` — both required for
/// deterministic, allocation-free span handling and for use as map keys.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Span {
    pub start: usize,
    pub end: usize,
}

impl Span {
    /// Construct a span from raw byte offsets.
    pub fn new(start: usize, end: usize) -> Self {
        Span { start, end }
    }

    /// The smallest span covering both `self` and `other`. Used to grow a
    /// parent node's span to enclose its children.
    pub fn merge(self, other: Span) -> Span {
        Span {
            start: self.start.min(other.start),
            end: self.end.max(other.end),
        }
    }

    /// Length of the span in bytes.
    pub fn len(self) -> usize {
        self.end.saturating_sub(self.start)
    }

    /// Whether the span is empty (zero-width).
    pub fn is_empty(self) -> bool {
        self.end <= self.start
    }
}

impl std::fmt::Debug for Span {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}..{}", self.start, self.end)
    }
}

impl From<Range<usize>> for Span {
    fn from(r: Range<usize>) -> Self {
        Span {
            start: r.start,
            end: r.end,
        }
    }
}

impl From<Span> for Range<usize> {
    fn from(s: Span) -> Self {
        s.start..s.end
    }
}

/// A value paired with the source span it originated from.
///
/// The lexer emits `Spanned<Token>`; the parser threads spans onto every AST
/// node. `T` is the payload; `span` is where it came from.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Spanned<T> {
    pub node: T,
    pub span: Span,
}

impl<T> Spanned<T> {
    pub fn new(node: T, span: Span) -> Self {
        Spanned { node, span }
    }

    /// Apply a function to the payload, preserving the span.
    pub fn map<U>(self, f: impl FnOnce(T) -> U) -> Spanned<U> {
        Spanned {
            node: f(self.node),
            span: self.span,
        }
    }

    /// Borrow the payload while keeping the span.
    pub fn as_ref(&self) -> Spanned<&T> {
        Spanned {
            node: &self.node,
            span: self.span,
        }
    }
}

impl<T: std::fmt::Debug> std::fmt::Debug for Spanned<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:?}@{:?}", self.node, self.span)
    }
}
