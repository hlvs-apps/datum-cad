//! Every expression below a node, each before the ones inside it.
//!
//! [`shared`] reads them, [`exclusive`] may change them. The closure says whether to go on
//! into the expression it was given (as it left it).

macro_rules! walker {
    ($(#[$doc:meta])* $name:ident, <$($life:lifetime)?>, $($by:tt)+) => {
        $(#[$doc])*
        pub mod $name {
            use crate::ast::{Arg, Block, Expr, FieldInit, FnParam, ForIter, Item, Stmt};

            pub fn item<$($life)?>(
                item: $($by)+ Item,
                f: &mut dyn FnMut($($by)+ Expr) -> bool,
            ) {
                match item {
                    Item::Import(_)
                    | Item::ImportGeometry(_)
                    | Item::ImportAssembly(_)
                    | Item::ImportFont(_)
                    | Item::Struct(_) => {}
                    Item::Context(d) => {
                        let crate::ast::ContextDecl { default, .. } = d;
                        expr(default, f);
                    }
                    Item::Fn(d) => {
                        let crate::ast::FnDecl { params, body, .. } = d;
                        for FnParam { default, .. } in params {
                            if let Some(e) = default {
                                expr(e, f);
                            }
                        }
                        block(body, f);
                    }
                }
            }

            pub fn block<$($life)?>(
                b: $($by)+ Block,
                f: &mut dyn FnMut($($by)+ Expr) -> bool,
            ) {
                let Block { stmts, .. } = b;
                for s in stmts {
                    stmt(s, f);
                }
            }

            pub fn stmt<$($life)?>(
                s: $($by)+ Stmt,
                f: &mut dyn FnMut($($by)+ Expr) -> bool,
            ) {
                match s {
                    Stmt::Let { value, .. }
                    | Stmt::LetTuple { value, .. }
                    | Stmt::Return { value, .. }
                    | Stmt::Emit { value, .. } => expr(value, f),
                    Stmt::Process { settings, .. } => {
                        for FieldInit { value, .. } in settings {
                            expr(value, f);
                        }
                    }
                    Stmt::Assign { target, value, .. } => {
                        expr(target, f);
                        expr(value, f);
                    }
                    Stmt::Name { target, .. } => expr(target, f),
                    Stmt::Expr { expr: e, .. } => expr(e, f),
                    Stmt::If {
                        cond,
                        then_block,
                        else_block,
                        ..
                    } => {
                        expr(cond, f);
                        block(then_block, f);
                        if let Some(b) = else_block {
                            block(b, f);
                        }
                    }
                    Stmt::For { iter, body, .. } => {
                        for_iter(iter, f);
                        block(body, f);
                    }
                }
            }

            pub fn for_iter<$($life)?>(
                it: $($by)+ ForIter,
                f: &mut dyn FnMut($($by)+ Expr) -> bool,
            ) {
                match it {
                    ForIter::Range { start, end } => {
                        expr(start, f);
                        expr(end, f);
                    }
                    ForIter::List(e) => expr(e, f),
                }
            }

            pub fn expr<$($life)?>(
                e: $($by)+ Expr,
                f: &mut dyn FnMut($($by)+ Expr) -> bool,
            ) {
                if !f(e) {
                    return;
                }
                match e {
                    Expr::Number { .. }
                    | Expr::Int { .. }
                    | Expr::Str { .. }
                    | Expr::Path { .. }
                    | Expr::Ident { .. } => {}
                    Expr::Field { base: e, .. }
                    | Expr::Unary { operand: e, .. }
                    | Expr::Spread { list: e, .. } => expr(e, f),
                    Expr::Binary { lhs: a, rhs: b, .. }
                    | Expr::Index {
                        base: a, index: b, ..
                    } => {
                        expr(a, f);
                        expr(b, f);
                    }
                    Expr::Call { callee, args, .. } => {
                        expr(callee, f);
                        for Arg { value, .. } in args {
                            expr(value, f);
                        }
                    }
                    Expr::StructLit { fields, .. } => {
                        for FieldInit { value, .. } in fields {
                            expr(value, f);
                        }
                    }
                    Expr::List { elems, .. } | Expr::Tuple { elems, .. } => {
                        for e in elems {
                            expr(e, f);
                        }
                    }
                    Expr::ListComp { elem, iter, .. } => {
                        for_iter(iter, f);
                        expr(elem, f);
                    }
                }
            }
        }
    };
}

walker!(shared, <'a>, &'a);
walker!(exclusive, <>, &mut);
