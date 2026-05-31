//! The abstract syntax tree for datum cad.
//!
//! This AST is FROZEN and designed to cover the WHOLE M0 language so the type
//! checker, evaluator, and static-check stages can rely on its shape.
//!
//! Every node carries a [`Span`] for diagnostics. The convention:
//! - Leaf and compound nodes that need a location store a `span` field, OR are
//!   wrapped in [`Spanned<T>`] by their parent. We use `Spanned<T>` for things
//!   that are conceptually "a T at a location" (expressions, statements, type
//!   expressions), and inline `span` fields for the larger declaration structs.
//!
//! Reserved-callee note: `require`, `ensure`, `obligation`, `provide`, and
//! `connect` are NOT special AST nodes. They parse as ordinary [`Expr::Call`]
//! with a callee [`Expr::Ident`] whose name is reserved. The static checker
//! ([`crate::check`]) special-cases them by name. This keeps the grammar tiny,
//! exactly as the design doc requires.

use crate::span::{Span, Spanned};

/// A whole compilation unit: a sequence of top-level items.
pub type Program = Vec<Item>;

/// A top-level item.
#[derive(Clone, Debug, PartialEq)]
pub enum Item {
    /// `param name: Type = expr;`
    Param(ParamDecl),
    /// `target name = Kind { field: expr, ... };`
    Target(TargetDecl),
    /// `struct Name { field: Type, ... }`
    Struct(StructDecl),
    /// `fn name(args) -> Ret { body }`
    Fn(FnDecl),
}

impl Item {
    /// The full source span of this item.
    pub fn span(&self) -> Span {
        match self {
            Item::Param(d) => d.span,
            Item::Target(d) => d.span,
            Item::Struct(d) => d.span,
            Item::Fn(d) => d.span,
        }
    }

    /// The declared name of this item.
    pub fn name(&self) -> &str {
        match self {
            Item::Param(d) => &d.name.node,
            Item::Target(d) => &d.name.node,
            Item::Struct(d) => &d.name.node,
            Item::Fn(d) => &d.name.node,
        }
    }
}

/// `param name: Type = default;`
///
/// In M0 every param has a default, so it is a compile-time constant the
/// evaluator can fully resolve.
#[derive(Clone, Debug, PartialEq)]
pub struct ParamDecl {
    pub name: Spanned<String>,
    pub ty: TypeExpr,
    pub default: Expr,
    pub span: Span,
}

/// `target name = Kind { field: expr, ... };`
///
/// The kind (e.g. `FDM`) names a process; the fields carry its parameters
/// (`min_wall`, `max_overhang`).
#[derive(Clone, Debug, PartialEq)]
pub struct TargetDecl {
    pub name: Spanned<String>,
    pub kind: Spanned<String>,
    pub fields: Vec<FieldInit>,
    pub span: Span,
}

/// `struct Name { field: Type, ... }`
///
/// Structs declare typed interface signatures (e.g. `Bore`, `GearMesh`) as well
/// as plain data records.
#[derive(Clone, Debug, PartialEq)]
pub struct StructDecl {
    pub name: Spanned<String>,
    pub fields: Vec<StructField>,
    pub span: Span,
}

/// A single `field: Type` member of a struct declaration.
#[derive(Clone, Debug, PartialEq)]
pub struct StructField {
    pub name: Spanned<String>,
    pub ty: TypeExpr,
    pub span: Span,
}

/// `fn name(p: T, ...) -> Ret { stmts }`
#[derive(Clone, Debug, PartialEq)]
pub struct FnDecl {
    pub name: Spanned<String>,
    pub params: Vec<FnParam>,
    /// Return type. `None` means no `-> T` was written (unit return).
    pub ret: Option<TypeExpr>,
    pub body: Block,
    pub span: Span,
}

/// A single formal parameter `name: Type` in a function signature.
#[derive(Clone, Debug, PartialEq)]
pub struct FnParam {
    pub name: Spanned<String>,
    pub ty: TypeExpr,
    pub span: Span,
}

/// A brace-delimited block of statements, optionally ending in a `return`.
#[derive(Clone, Debug, PartialEq)]
pub struct Block {
    pub stmts: Vec<Stmt>,
    pub span: Span,
}

/// A statement inside a function body.
#[derive(Clone, Debug, PartialEq)]
pub enum Stmt {
    /// `let name: Type = expr;` — the type annotation is optional.
    Let {
        name: Spanned<String>,
        ty: Option<TypeExpr>,
        value: Expr,
        span: Span,
    },
    /// `return expr;`
    Return { value: Expr, span: Span },
    /// A bare expression statement, e.g. `require(...);`, `connect(...);`.
    Expr { expr: Expr, span: Span },
}

impl Stmt {
    pub fn span(&self) -> Span {
        match self {
            Stmt::Let { span, .. } => *span,
            Stmt::Return { span, .. } => *span,
            Stmt::Expr { span, .. } => *span,
        }
    }
}

/// An expression. Wrapped in [`Spanned`] via the `span` accessor on the inner
/// kind. We store the span inline on each variant's data where it is a compound
/// node, and provide [`Expr::span`].
#[derive(Clone, Debug, PartialEq)]
pub enum Expr {
    /// A numeric literal with an optional unit suffix: `2.0mm`, `20deg`, `2.0`.
    /// `value` is the parsed magnitude; `unit` is the raw suffix ("mm", "deg",
    /// "rad") or empty for a bare real. The `units` stage maps the suffix to a
    /// `Dimension`.
    Number {
        value: f64,
        unit: String,
        span: Span,
    },
    /// A bare integer literal (a `Count`): `17`.
    Int { value: i64, span: Span },
    /// An identifier reference: a variable, param, fn, struct, fit class (`H7`),
    /// or target (`fdm`).
    Ident { name: String, span: Span },
    /// A binary operation: `a + b`, `a >= b`, `module * teeth`.
    Binary {
        op: BinOp,
        lhs: Box<Expr>,
        rhs: Box<Expr>,
        span: Span,
    },
    /// A unary negation: `-x`.
    Unary {
        op: UnOp,
        operand: Box<Expr>,
        span: Span,
    },
    /// A function/builtin call: `foo(a, b)`, `require(...)`, `cylinder(...)`.
    /// The callee is an expression (normally an [`Expr::Ident`]); reserved
    /// callee names are interpreted by the static checker.
    Call {
        callee: Box<Expr>,
        args: Vec<Expr>,
        span: Span,
    },
    /// Field access: `body.inner`, `g1.axis`. In M0 these are symbolic
    /// construction-history names resolved pre-kernel.
    Field {
        base: Box<Expr>,
        field: Spanned<String>,
        span: Span,
    },
    /// A struct literal: `Bore { d: bore, fit: H7 }`.
    StructLit {
        name: Spanned<String>,
        fields: Vec<FieldInit>,
        span: Span,
    },
}

impl Expr {
    /// The source span of this expression.
    pub fn span(&self) -> Span {
        match self {
            Expr::Number { span, .. } => *span,
            Expr::Int { span, .. } => *span,
            Expr::Ident { span, .. } => *span,
            Expr::Binary { span, .. } => *span,
            Expr::Unary { span, .. } => *span,
            Expr::Call { span, .. } => *span,
            Expr::Field { span, .. } => *span,
            Expr::StructLit { span, .. } => *span,
        }
    }
}

/// A `field: expr` initializer, shared by struct literals and target decls.
#[derive(Clone, Debug, PartialEq)]
pub struct FieldInit {
    pub name: Spanned<String>,
    pub value: Expr,
    pub span: Span,
}

/// A type annotation, e.g. `Length`, `Count`, `Angle`, `Solid`, `Axis`,
/// `FitClass`, or a user struct name like `Bore`.
///
/// In M0 all type expressions are simple named types; we keep this an enum (not
/// a bare `String`) so it can grow (generics, etc.) without breaking callers.
#[derive(Clone, Debug, PartialEq)]
pub enum TypeExpr {
    /// A named type: the identifier and its span.
    Named { name: String, span: Span },
}

impl TypeExpr {
    pub fn span(&self) -> Span {
        match self {
            TypeExpr::Named { span, .. } => *span,
        }
    }

    pub fn name(&self) -> &str {
        match self {
            TypeExpr::Named { name, .. } => name,
        }
    }
}

/// Binary operators.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    /// `>=`
    Ge,
    /// `>`
    Gt,
    /// `<=`
    Le,
    /// `<`
    Lt,
    /// `==` (tolerance-band approx_eq for dimensioned values, never exact float)
    Eq,
}

impl BinOp {
    /// Whether this operator yields a boolean (a comparison).
    pub fn is_comparison(self) -> bool {
        matches!(
            self,
            BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq
        )
    }

    /// A symbol for diagnostics.
    pub fn symbol(self) -> &'static str {
        match self {
            BinOp::Add => "+",
            BinOp::Sub => "-",
            BinOp::Mul => "*",
            BinOp::Div => "/",
            BinOp::Ge => ">=",
            BinOp::Gt => ">",
            BinOp::Le => "<=",
            BinOp::Lt => "<",
            BinOp::Eq => "==",
        }
    }
}

/// Unary operators.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UnOp {
    /// Arithmetic negation `-x`.
    Neg,
}
