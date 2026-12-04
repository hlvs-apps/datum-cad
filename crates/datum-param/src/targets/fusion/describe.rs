//! The COMMENT of a Fusion user parameter (docs/targets/FUSION.md §3.4): what someone who
//! has only the Fusion document needs to change the parameter —
//!
//! ```text
//! <the author's description> → <the parts it changes> [<its allowed range>]
//! Dicke der Schalbretter (innen, je Turmseite) → 3-BS-A-2022_Brett_A, 3-BS-A-2023_Brett_B, … (+13) [≥ 1 mm]
//! ```
//!
//! - the DESCRIPTION is the parameter's `///` doc comment, verbatim (LANGUAGE.md §1.1); a
//!   parameter without one shows its datum name instead (`c.tb`, with the description of its
//!   context in parentheses when that has one) — and the export warns (`W0960`);
//! - `→` the documents it changes: every part whose features or joint origins read it
//!   (directly or through a derived parameter), in the model's component order, then the
//!   assembly ([`ParamModel::name`]) when it moves an occurrence or a joint; cut to
//!   [`COMMENT_BUDGET`] characters with `… (+n)`; `→ –` when it changes none of them (the
//!   export holds everything it drives at its value: `W0962`);
//! - `[…]` the constant range datum's conditions give it (`require` / `ensure` / `if` /
//!   ranges: [`crate::model::ParamModel::derive_ranges`]): `[2 mm … 5 mm]`, an excluded end
//!   `> 0 mm`, one side `[≥ 0 mm]`;
//! - datum's own note (a value `fn main` computed, …), when there is one, last after ` · `.
//!
//! The words datum adds are symbols and names only — no language of their own: the
//! description is the author's, in the author's language. The comment is ONE line (a line
//! break or tab of the description becomes a space). Fusion stores any length and every
//! character (measured: 20 000 characters, umlauts, `→ … – ≤`, emoji kept through save and
//! reopen; a part document's derived `<name>_Ref` shows the parameters document's comment);
//! the budget is the dialog's single comment column, not a limit of Fusion.
//!
//! The parameter is recognised by its `datum` / `name` ATTRIBUTE, never by the comment
//! (FUSION.md §14.1) — the comment is free for people.

use std::collections::{BTreeMap, BTreeSet};

use super::expr::literal;
use crate::model::{
    connector_exprs, feature_exprs, joint_exprs, placement_exprs, walk_occurrences, Bound,
    ComponentRole, ExprId, Node, ParamModel, ParamRole, MAX_OCCURRENCES,
};

/// The comment's length the parts list is cut to (characters): about what the parameter
/// dialog's comment column shows on a wide screen. Never cuts the description.
pub const COMMENT_BUDGET: usize = 240;

/// A description longer than this many characters is `W0961`: the dialog shows one line.
pub const DESCRIPTION_MAX: usize = 160;

/// What the expressions `ids` read: every expression node they reach (a derived parameter
/// counts where its expression is one of them — the writer names it there), with the names of
/// the free parameters at the leaves.
struct Reach {
    nodes: Vec<bool>,
    names: BTreeSet<String>,
}

impl Reach {
    fn of(model: &ParamModel, ids: impl IntoIterator<Item = ExprId>) -> Reach {
        let mut nodes = vec![false; model.arena.len()];
        let mut names = BTreeSet::new();
        let mut stack: Vec<ExprId> = ids.into_iter().collect();
        while let Some(i) = stack.pop() {
            let (Some(n), Some(seen)) = (model.arena.get(i), nodes.get_mut(i.index())) else {
                continue;
            };
            if std::mem::replace(seen, true) {
                continue;
            }
            match &n.node {
                Node::Param { name, .. } => {
                    names.insert(name.clone());
                }
                other => other.for_each_operand(|c| stack.push(c)),
            }
        }
        Reach { nodes, names }
    }

    /// Whether parameter `p` is read: a free one by name, a derived one by its expression.
    fn reads(&self, p: &crate::model::Parameter) -> bool {
        match p.role {
            ParamRole::Free { .. } => self.names.contains(&p.name),
            ParamRole::Derived { expr } => self.nodes.get(expr.index()).copied().unwrap_or(false),
        }
    }
}

/// The documents each parameter changes, by datum name: the parts (component names, in
/// component order) that read it, then the assembly when its occurrences or joints read it.
pub fn affected(model: &ParamModel) -> BTreeMap<String, Vec<String>> {
    let sites = super::documents::joint_sites(model);
    let mut parts: Vec<usize> = super::documents::part_documents(model)
        .into_iter()
        .map(|(c, _)| c.0)
        .collect();
    if parts.is_empty() {
        // A single part (no occurrence places it): every component with a timeline.
        parts = (0..model.components.len())
            .filter(|&i| !model.components[i].features.is_empty())
            .collect();
    }
    parts.retain(|&i| !matches!(model.components[i].role, ComponentRole::Reference));
    let reads: Vec<(usize, Reach)> = parts
        .iter()
        .map(|&c| {
            let mut ids: Vec<ExprId> = model.components[c]
                .features
                .iter()
                .flat_map(|f| feature_exprs(&f.kind))
                .map(|(_, id, _)| id)
                .collect();
            ids.extend(
                sites
                    .iter()
                    .filter(|s| s.component == c)
                    .flat_map(|s| s.origin),
            );
            (c, Reach::of(model, ids))
        })
        .collect();
    let mut asm_ids: Vec<ExprId> = Vec::new();
    for (_, _, o) in walk_occurrences(model, MAX_OCCURRENCES) {
        asm_ids.extend(
            placement_exprs(&o.placement)
                .into_iter()
                .map(|(_, id, _)| id),
        );
    }
    for j in model.joints.iter().chain(&model.loop_joints) {
        asm_ids.extend(joint_exprs(j).into_iter().map(|(_, id, _)| id));
    }
    for c in &model.connectors {
        asm_ids.extend(connector_exprs(c).into_iter().map(|(_, id, _)| id));
    }
    let assembly =
        !model.occurrences.is_empty() && model.occurrences.len() + model.joints.len() > 1;
    let asm = assembly.then(|| Reach::of(model, asm_ids));
    let mut out = BTreeMap::new();
    for p in &model.params {
        let mut docs: Vec<String> = reads
            .iter()
            .filter(|(_, r)| r.reads(p))
            .map(|(c, _)| model.components[*c].name.clone())
            .collect();
        if asm.as_ref().is_some_and(|r| r.reads(p)) {
            docs.push(model.name.clone());
        }
        out.insert(p.name.clone(), docs);
    }
    out
}

/// One line: every line break and tab a space.
fn one_line(s: &str) -> String {
    s.replace(['\n', '\r', '\t', '\u{2028}', '\u{2029}'], " ")
}

fn bound(b: &Option<Bound>) -> Option<(String, bool)> {
    b.as_ref()
        .and_then(|b| literal(b.value).ok().map(|(s, _)| (s, b.inclusive)))
}

/// The range as `[2 mm … 5 mm]` (an excluded end with `>` / `<`), `[≥ 0 mm]`, `[≤ 5 mm]`,
/// or `None` without a constant bound.
fn range_text(model: &ParamModel, name: &str) -> Option<String> {
    let p = model.param(name)?;
    match (bound(&p.range.min), bound(&p.range.max)) {
        (None, None) => None,
        (Some((lo, li)), Some((hi, hi_inc))) => Some(format!(
            "[{}{lo} … {}{hi}]",
            if li { "" } else { "> " },
            if hi_inc { "" } else { "< " }
        )),
        (Some((lo, li)), None) => Some(format!("[{} {lo}]", if li { "≥" } else { ">" })),
        (None, Some((hi, hi_inc))) => Some(format!("[{} {hi}]", if hi_inc { "≤" } else { "<" })),
    }
}

/// What the comment starts with: the description, else the datum name (with its group's
/// description).
fn head(p: &crate::model::Parameter) -> String {
    match (&p.description, &p.group) {
        (Some(d), _) => one_line(d),
        (None, Some(g)) => format!("{} ({})", p.name, one_line(g)),
        (None, None) => p.name.clone(),
    }
}

/// The comment of every parameter of `model` (see the module docs), by datum name.
pub fn param_comments(model: &ParamModel) -> BTreeMap<String, String> {
    let affected = affected(model);
    let mut out = BTreeMap::new();
    for p in &model.params {
        let head = head(p);
        let range = range_text(model, &p.name);
        let note = (!p.comment.is_empty()).then(|| one_line(&p.comment));
        let tail_len = range.as_ref().map_or(0, |r| r.chars().count() + 1)
            + note.as_ref().map_or(0, |n| n.chars().count() + 3);
        let docs = affected.get(&p.name).cloned().unwrap_or_default();
        let mut s = head.clone();
        if docs.is_empty() && !p.structural {
            s.push_str(" → –");
        } else if !docs.is_empty() {
            // As many names as fit the budget (at least one), then `… (+n)`.
            let room = COMMENT_BUDGET.saturating_sub(head.chars().count() + tail_len + 3);
            let mut list = String::new();
            let mut shown = 0;
            for (k, d) in docs.iter().enumerate() {
                let sep = if k == 0 { "" } else { ", " };
                let rest = docs.len() - k - 1;
                let more = if rest > 0 {
                    format!(", … (+{rest})").chars().count()
                } else {
                    0
                };
                let len = list.chars().count() + sep.len() + d.chars().count() + more;
                if k > 0 && len > room {
                    break;
                }
                list.push_str(sep);
                list.push_str(d);
                shown += 1;
            }
            if shown < docs.len() {
                list.push_str(&format!(", … (+{})", docs.len() - shown));
            }
            s.push_str(" → ");
            s.push_str(&list);
        }
        if let Some(r) = range {
            s.push(' ');
            s.push_str(&r);
        }
        if let Some(n) = note {
            s.push_str(" · ");
            s.push_str(&n);
        }
        out.insert(p.name.clone(), s);
    }
    out
}

/// The exported parameters without a description (`W0960`): every non-structural
/// parameter of the model (a structural one is no user parameter), in declaration order.
pub fn undescribed(model: &ParamModel) -> Vec<&crate::model::Parameter> {
    model
        .params
        .iter()
        .filter(|p| !p.structural && p.description.as_deref().is_none_or(|d| d.trim().is_empty()))
        .collect()
}

/// The exported parameters no document reads (`W0962`): changing one in the target changes
/// nothing — what it drives is held at its value at export (a pose its joint does not follow,
/// `W0920`; a frozen number, `W0901`).
pub fn inert(model: &ParamModel) -> Vec<&crate::model::Parameter> {
    let affected = affected(model);
    model
        .params
        .iter()
        .filter(|p| !p.structural && affected.get(&p.name).is_none_or(Vec::is_empty))
        .collect()
}

/// The exported parameters whose description is longer than [`DESCRIPTION_MAX`] characters
/// (`W0961`).
pub fn long_descriptions(model: &ParamModel) -> Vec<&crate::model::Parameter> {
    model
        .params
        .iter()
        .filter(|p| {
            !p.structural
                && p.description
                    .as_deref()
                    .is_some_and(|d| d.chars().count() > DESCRIPTION_MAX)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Bound, FeatureKind, ModelBuilder, Primitive};
    use datum_core::units::Quantity;

    /// `n` single-box parts, each `w` wide (`t` read by the first only).
    fn boxes(n: usize) -> ParamModel {
        let mut b = ModelBuilder::new("asm");
        b.param("w", Quantity::mm(10.0)).unwrap();
        b.param("t", Quantity::mm(2.0)).unwrap();
        b.param("unused", Quantity::mm(1.0)).unwrap();
        for i in 0..n {
            let c = b.component(
                &format!("3-BS-A-20{i:02}_Brett"),
                crate::model::ComponentRole::Made,
            );
            let body = b.body(c, "b");
            let shape = Primitive::Box {
                x: b.e("w").unwrap(),
                y: b.e("10 mm").unwrap(),
                z: b.e(if i == 0 { "t" } else { "2 mm" }).unwrap(),
            };
            b.feature(c, "box", FeatureKind::Primitive { shape, body });
        }
        b.describe("w", Some("Breite der Bretter\n(außen)"), None, None)
            .unwrap();
        b.describe("t", None, Some("Maschinenkonfiguration"), None)
            .unwrap();
        b.finish().unwrap()
    }

    #[test]
    fn the_comment_is_the_description_the_documents_and_the_range() {
        let mut m = boxes(2);
        m.params[1].range.min = Some(Bound {
            value: Quantity::mm(1.0),
            inclusive: true,
        });
        m.params[1].range.max = Some(Bound {
            value: Quantity::mm(5.0),
            inclusive: false,
        });
        let c = param_comments(&m);
        // one line; the parts in component order
        assert_eq!(
            c["w"],
            "Breite der Bretter (außen) → 3-BS-A-2000_Brett, 3-BS-A-2001_Brett"
        );
        // no description: the datum name and the group's description
        assert_eq!(
            c["t"],
            "t (Maschinenkonfiguration) → 3-BS-A-2000_Brett [1 mm … < 5 mm]"
        );
        assert_eq!(c["unused"], "unused → –");
        let names: Vec<&str> = inert(&m).iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, vec!["unused"]);
        let names: Vec<&str> = undescribed(&m).iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, vec!["t", "unused"]);
        m.params[1].range.max = None;
        assert!(param_comments(&m)["t"].ends_with(" [≥ 1 mm]"));
    }

    #[test]
    fn a_long_parts_list_is_cut_to_the_budget_with_a_count() {
        let m = boxes(30);
        let c = &param_comments(&m)["w"];
        assert!(
            c.chars().count() <= COMMENT_BUDGET,
            "{} chars: {c}",
            c.chars().count()
        );
        assert!(
            c.starts_with("Breite der Bretter (außen) → 3-BS-A-2000_Brett, "),
            "{c}"
        );
        let shown = c.matches("_Brett").count();
        assert!(c.ends_with(&format!(", … (+{})", 30 - shown)), "{c}");
        // a description over the budget still names the first part
        let mut m = boxes(3);
        let long = "x".repeat(300);
        m.params[0].description = Some(long.clone());
        let c = &param_comments(&m)["w"];
        assert_eq!(c, &format!("{long} → 3-BS-A-2000_Brett, … (+2)"));
        assert_eq!(long_descriptions(&m).len(), 1);
    }
}
