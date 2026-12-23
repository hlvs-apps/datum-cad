//! STAGES: a build script too large for one `MCP.ExecuteTypeScript` call (the Fusion MCP's
//! transport fails on a source over about 30 KB) split into several scripts that run one
//! after the other in the same document ([`split_stages`]).
//!
//! The writer's build script is regular: a prelude of top-level helpers, then `run()`, whose
//! body is a setup (the document, the export identity) and then statements at one indent —
//! the parameters, every occurrence's timeline, the joints, the pose checks. A stage is a run
//! of whole statements with only the prelude helpers it uses (by name, transitively). What a
//! later stage needs from an earlier one is taken back from the document:
//!
//! - a root occurrence by the script id its `tag()` stored, its component through it;
//! - a body slot (of its component, or of the root for a part built alone) by the name its
//!   bodies carry (`named(…, 'n')`, a frozen body's own name; empty when it was emptied
//!   last), when every assignment of the slot is of these forms and
//!   no other slot of its component uses the name;
//! - a joint origin (`const j = JO(c, …)`) by the name its own stage gives it;
//! - a local helper function (`  function f(…) { … }`) by repeating it;
//! - a constant TABLE that reads nothing of the run (`const GUARDS: any[][] = […];`, datum's
//!   conditions checked at the end) by repeating it — never an accumulator a later statement
//!   fills (`CHECKS.push(…)`);
//! - the parameter-name map from the parameters' `datum` / `name` attributes (an older export's
//!   `datum: <name>` comments).
//!
//! Anything else an earlier statement defines (a sketch frame, a feature, a joint origin)
//! keeps its users in the same stage. Every stage checks that the active document is this
//! export and that the stage before it ran (`datum` / `stage` attribute). A group of
//! statements that does not fit one call makes the split fail (`None`: the caller keeps the
//! one script).

use std::collections::{BTreeMap, BTreeSet};

/// The identifiers of `text` outside string literals and comments.
fn identifiers(text: &str) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    let b = text.as_bytes();
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        if c == b'\'' || c == b'"' || c == b'`' {
            let q = c;
            i += 1;
            while i < b.len() && b[i] != q {
                i += if b[i] == b'\\' { 2 } else { 1 };
            }
            i += 1;
        } else if c == b'/' && b.get(i + 1) == Some(&b'/') {
            while i < b.len() && b[i] != b'\n' {
                i += 1;
            }
        } else if c.is_ascii_alphabetic() || c == b'_' || c == b'$' {
            let s = i;
            while i < b.len() && (b[i].is_ascii_alphanumeric() || b[i] == b'_' || b[i] == b'$') {
                i += 1;
            }
            out.insert(text[s..i].to_string());
        } else if c.is_ascii_digit() {
            // A number (also `1e-9`): never an identifier.
            while i < b.len() && (b[i].is_ascii_alphanumeric() || b[i] == b'.') {
                i += 1;
            }
        } else {
            i += 1;
        }
    }
    out
}

/// The word (identifier) at the start of `s`.
fn word(s: &str) -> String {
    s.chars()
        .take_while(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '$')
        .collect()
}

/// The names a declaration line at `indent` spaces defines (`const a`, `let a = …, b = …`,
/// `function f(`, `type T`).
fn declared(line: &str, indent: usize) -> Vec<String> {
    let Some(rest) = line.get(indent..) else {
        return Vec::new();
    };
    if line[..indent].bytes().any(|c| c != b' ') || rest.starts_with(' ') {
        return Vec::new();
    }
    for kw in [
        "function ",
        "const ",
        "type ",
        "interface ",
        "class ",
        "var ",
    ] {
        if let Some(r) = rest.strip_prefix(kw) {
            let w = word(r);
            return if w.is_empty() { Vec::new() } else { vec![w] };
        }
    }
    let Some(r) = rest.strip_prefix("let ") else {
        return Vec::new();
    };
    // Declarators split at depth-0 commas.
    let mut names = Vec::new();
    let (mut depth, mut start) = (0i32, 0usize);
    for (k, &c) in r.as_bytes().iter().enumerate() {
        match c {
            b'(' | b'[' | b'{' => depth += 1,
            b')' | b']' | b'}' => depth -= 1,
            b',' if depth == 0 => {
                names.push(word(r[start..].trim_start()));
                start = k + 1;
            }
            b';' if depth == 0 => break,
            _ => {}
        }
    }
    names.push(word(r[start..].trim_start()));
    names.retain(|n| !n.is_empty());
    names
}

/// A top-level prelude block: its lines and the names it defines.
struct Block {
    text: String,
    names: Vec<String>,
}

fn prelude_blocks(lines: &[&str]) -> Vec<Block> {
    let mut blocks: Vec<Block> = Vec::new();
    for line in lines {
        if line.trim_start().starts_with("//") || line.trim().is_empty() {
            continue;
        }
        let top = !line.starts_with(' ') && !line.starts_with('}') && !line.starts_with(')');
        if top || blocks.is_empty() {
            blocks.push(Block {
                text: String::new(),
                names: declared(line, 0),
            });
        }
        let b = blocks.last_mut().expect("a block");
        b.text.push_str(line);
        b.text.push('\n');
    }
    blocks
}

/// The prelude blocks `uses` needs, transitively, in prelude order.
fn needed(blocks: &[Block], uses: &BTreeSet<String>) -> String {
    let mut want: BTreeSet<usize> = BTreeSet::new();
    let mut todo: Vec<String> = uses.iter().cloned().collect();
    let mut by_name: BTreeMap<&str, usize> = BTreeMap::new();
    for (k, b) in blocks.iter().enumerate() {
        for n in &b.names {
            by_name.entry(n.as_str()).or_insert(k);
        }
        if b.names.is_empty() && want.insert(k) {
            // A statement of its own: always kept.
            todo.extend(identifiers(&b.text));
        }
    }
    while let Some(n) = todo.pop() {
        if let Some(&k) = by_name.get(n.as_str()) {
            if want.insert(k) {
                todo.extend(identifiers(&blocks[k].text));
            }
        }
    }
    want.iter().map(|&k| blocks[k].text.as_str()).collect()
}

/// One statement of `run()` (with its continuation lines; comment-only lines dropped).
struct Unit {
    text: String,
    defines: Vec<String>,
    uses: BTreeSet<String>,
    /// Its first line's index in the script's lines.
    line: usize,
}

/// What a body slot holds after an assignment.
#[derive(Clone, Debug, PartialEq)]
enum SlotState {
    /// The bodies named so in the slot's component.
    Named(String),
    /// Nothing.
    Empty,
}

/// How a later stage gets a name an earlier stage defined back from the document.
enum Recover {
    /// A root occurrence by the script id its `tag()` stored.
    Occurrence(String),
    /// The component of a root occurrence (by its script id).
    ComponentOf(String),
    /// A body slot of the component variable `.0`, by its assignments (unit, state).
    Slot(String, Vec<(usize, SlotState)>),
    /// A local helper function: its definition, repeated.
    Copy(String),
    /// A joint origin of the component variable `.0`, by the name its stage gives it.
    JointOrigin(String),
}

/// The most bytes of the main script's header account (the model, its connectors, what is
/// fixed at export) a staged main script keeps.
const ABOUT_BYTES: usize = 3000;

/// Split the build script `main` into stage scripts of at most `max_bytes` each, in run
/// order; the LAST is the main script (it keeps the `run_order_mark` line, where the caller
/// lists every script to run before it). `None` when the script cannot be split so.
pub fn split_stages(main: &str, max_bytes: usize, run_order_mark: &str) -> Option<Vec<String>> {
    split_stages_measured(main, max_bytes, run_order_mark, &|s: &str| s.len())
}

/// [`split_stages`], a stage's size taken by `measure` (the minified size, when the scripts
/// are minified after the split).
pub fn split_stages_measured(
    main: &str,
    max_bytes: usize,
    run_order_mark: &str,
    measure: &dyn Fn(&str) -> usize,
) -> Option<Vec<String>> {
    match analyze(main, max_bytes, run_order_mark, measure, Mode::Split)? {
        Out::Stages(s) => Some(s),
        Out::Groups(..) => None,
    }
}

/// What [`analyze`] does with the script.
enum Mode {
    /// Split it into stages.
    Split,
    /// Only report its setup, its statements and their groups.
    Groups,
    /// Split the build from group `g` on (the earlier groups are in the document already):
    /// the stages of a RESUMED rebuild (FUSION.md §14.3), numbered from 1.
    Resume(usize),
}

enum Out {
    Stages(Vec<String>),
    /// The setup's text, each statement's (text, first line index) and the groups
    /// (`[from, to)` statement ranges a stage boundary may fall between).
    Groups(String, Vec<(String, usize)>, Vec<(usize, usize)>),
}

/// The start of a group MARK statement ([`with_marks`]).
const MARK_CALL: &str = "TLM(";

/// `main` (a part's build script) with a MARK statement `TLM(g, 'hash');` before every group
/// of statements a stage boundary may fall between that builds something (calls a function on
/// a component): at run time it records the timeline position where mark `g` stands and the
/// hash of the build BEFORE it (the setup with the values parameters are declared with, the
/// export identities and the body-slot declarations left out, then every statement) in the
/// design (`datum` / `marks`). A rebuild in place keeps the timeline up to the last mark whose
/// hash did not change and builds only from there
/// ([`resume_stages`], FUSION.md §14.3). A statement that builds a frozen body names only its
/// function: that function, of `frozen` (`brep::body_fn`; it names the exact data by its key), is
/// hashed with it, else a rebuild would keep a body whose data changed. `main` unchanged when it is
/// not a build script of that form.
pub fn with_marks(main: &str, frozen: &[String]) -> String {
    let Some(Out::Groups(setup, units, groups)) =
        analyze(main, usize::MAX, "", &|s: &str| s.len(), Mode::Groups)
    else {
        return main.to_string();
    };
    let lines: Vec<&str> = main.lines().collect();
    let setup: String = setup
        .lines()
        .filter(|l| {
            !l.contains("'datum', 'export'")
                && !l.contains("deriveParams(")
                && !l.contains("checkData(")
        })
        .map(|l| format!("{l}\n"))
        .collect();
    let mut h = super::sync::chain(0, &super::sync::mask_declared(&setup));
    let frozen: Vec<&str> = frozen.iter().flat_map(|f| f.lines()).collect();
    let frozen = prelude_blocks(&frozen);
    let mut at: BTreeMap<usize, String> = BTreeMap::new();
    // Only before a group that builds (calls something on a component: `f(root, …)`,
    // `upright(c0)`): the hash still covers every group before it.
    let builds = |t: &str| {
        let b = t.as_bytes();
        t.match_indices('(').any(|(i, _)| {
            let r = &t[i + 1..];
            let w = word(r);
            (w == "root"
                || (w.len() > 1
                    && w.starts_with('c')
                    && w[1..].bytes().all(|c| c.is_ascii_digit())))
                && matches!(r.as_bytes().get(w.len()), Some(b',') | Some(b')'))
                && i > 0
                && (b[i - 1].is_ascii_alphanumeric() || b[i - 1] == b'_')
        })
    };
    let mut g = 0usize;
    for &(from, to) in &groups {
        // A declaration of the body slots (`let b0_0: BRepBody[] = [], …;`) builds nothing:
        // a part with one more body keeps the hashes of the groups before the new one.
        let text: String = units[from..to]
            .iter()
            .map(|(t, _)| t.as_str())
            .filter(|t| !(t.starts_with("  let ") && t.ends_with("= [];\n")))
            .collect();
        let mark = format!("  {MARK_CALL}{g}, '{h:016x}');");
        if units[from..to].iter().any(|(t, _)| builds(t)) {
            at.insert(units[from].1, mark);
            g += 1;
        }
        h = super::sync::chain(h, &text);
        if text.contains("datumFrozen_") {
            let called = identifiers(&text);
            let bodies = frozen
                .iter()
                .filter(|b| b.names.iter().any(|n| called.contains(n)));
            h = bodies.fold(h, |h, b| super::sync::chain(h, &b.text));
        }
    }
    let mut out = String::with_capacity(main.len() + 32 * groups.len());
    for (i, l) in lines.iter().enumerate() {
        if let Some(m) = at.get(&i) {
            out.push_str(m);
            out.push('\n');
        }
        out.push_str(l);
        out.push('\n');
    }
    flush_last_mark(&mut out);
    out
}

/// The last mark in each call commits its batch, including in an unsplit
/// build and in a resumed suffix. Older scripts write each mark immediately.
fn flush_last_mark(text: &mut String) {
    let mut end = text.len();
    for line in text.split_inclusive('\n').rev() {
        end -= line.len();
        if line.starts_with("  TLM(") {
            if let Some(prefix) = line.trim_end().strip_suffix("');") {
                text.insert_str(end + prefix.len() + 1, ", true");
            }
            return;
        }
    }
}

/// The group hashes of a script [`with_marks`] marked (minified or not), in group order.
pub fn mark_hashes(script: &str) -> Vec<String> {
    let mut out = Vec::new();
    for part in script.split(MARK_CALL).skip(1) {
        let Some((g, rest)) = part.split_once(',') else {
            continue;
        };
        if g.trim().parse::<usize>().is_err() {
            continue;
        }
        let rest = rest.trim_start();
        let q = rest.chars().next().unwrap_or(' ');
        if !matches!(q, '\'' | '"' | '`') {
            continue;
        }
        if let Some((hash, _)) = rest[1..].split_once(q) {
            out.push(hash.to_string());
        }
    }
    out
}

/// The stages of a build resumed at group `g` of `main` (a script [`with_marks`] marked):
/// every statement from that group's mark on, recovering what it needs of the earlier groups
/// from the document (as a later stage does), numbered from 1 — the document must carry
/// `datum` / `stage` = `1` and the export identity. `None` when it does not split so.
pub fn resume_stages(
    main: &str,
    g: usize,
    max_bytes: usize,
    measure: &dyn Fn(&str) -> usize,
) -> Option<Vec<String>> {
    match analyze(main, max_bytes, "", measure, Mode::Resume(g))? {
        Out::Stages(s) => Some(s),
        Out::Groups(..) => None,
    }
}

fn analyze(
    main: &str,
    max_bytes: usize,
    run_order_mark: &str,
    measure: &dyn Fn(&str) -> usize,
    mode: Mode,
) -> Option<Out> {
    let lines: Vec<&str> = main.lines().collect();
    let run_start = lines.iter().position(|l| *l == "function run() {")?;
    let run_end = run_start + lines[run_start..].iter().position(|l| *l == "}")?;
    if !lines[run_end + 1..].contains(&"run();") {
        return None;
    }
    let head_end = lines.iter().position(|l| !l.starts_with("//"))?;
    // The header's account of the model (`// Model:`, the connectors, what is fixed at
    // export) stays at the top of the main (last) script.
    // At most a few KB of it: the rest of the call is the build's.
    let mut about = String::new();
    let account: Vec<&&str> = lines[..head_end]
        .iter()
        .skip_while(|l| !l.starts_with("// Model:"))
        .take_while(|l| !l.starts_with("// SPLIT"))
        .collect();
    for (k, l) in account.iter().enumerate() {
        if about.len() + l.len() > ABOUT_BYTES {
            about.push_str(&format!(
                "//   … ({} more lines of the export's notes: see `datum export`'s output)\n",
                account.len() - k
            ));
            break;
        }
        about.push_str(l);
        about.push('\n');
    }
    let blocks = prelude_blocks(&lines[head_end..run_start]);
    // A frozen body's name by its function (`datumFrozen_x` builds body "x").
    let mut frozen_name: BTreeMap<String, String> = BTreeMap::new();
    for b in &blocks {
        if let Some(f) = b.names.first().filter(|n| n.starts_with("datumFrozen_")) {
            if let Some(r) = b.text.split("datumFrozenBody(root, \"").nth(1) {
                if let Some((n, _)) = r.split_once('"') {
                    frozen_name.insert(f.clone(), n.to_string());
                }
            }
        }
    }
    let body = &lines[run_start + 1..run_end];
    let first = body
        .iter()
        .position(|l| l.starts_with("  // occurrence ") || l.starts_with("  // ---- "))?;
    let setup: String = body[..first]
        .iter()
        .filter(|l| !l.trim_start().starts_with("//"))
        .map(|l| format!("{l}\n"))
        .collect();
    let setup_names: BTreeSet<String> = body[..first].iter().flat_map(|l| declared(l, 2)).collect();
    // The export identity the setup stores, checked by every later stage.
    let identity = body[..first].iter().find_map(|l| {
        l.trim()
            .strip_prefix("DESIGN.attributes.add('datum', 'export', ")
            .and_then(|r| r.strip_suffix(");"))
            .map(str::to_string)
    })?;

    // The statements.
    let mut units: Vec<Unit> = Vec::new();
    for (li, l) in body[first..].iter().enumerate() {
        if l.trim_start().starts_with("//") || l.trim().is_empty() {
            continue;
        }
        let starts = l.starts_with("  ")
            && !l.starts_with("   ")
            && !l.starts_with("  }")
            && !l.starts_with("  )");
        if starts || units.is_empty() {
            units.push(Unit {
                text: String::new(),
                defines: declared(l, 2),
                uses: BTreeSet::new(),
                line: run_start + 1 + first + li,
            });
        }
        let u = units.last_mut().expect("a unit");
        u.text.push_str(l);
        u.text.push('\n');
    }
    for u in &mut units {
        u.uses = identifiers(&u.text);
    }
    let mut def_unit: BTreeMap<String, usize> = BTreeMap::new();
    for (i, u) in units.iter().enumerate() {
        for d in &u.defines {
            def_unit.entry(d.clone()).or_insert(i);
        }
    }

    // What can be recovered.
    let mut recover: BTreeMap<String, Recover> = BTreeMap::new();
    let mut tag_of: BTreeMap<String, String> = BTreeMap::new();
    for u in &units {
        let t = u.text.trim();
        if let Some(r) = t.strip_prefix("tag(") {
            if let Some((o, k)) = r.strip_suffix(");").and_then(|r| r.split_once(", ")) {
                tag_of.insert(o.to_string(), k.to_string());
            }
        }
    }
    let mut slot_states: BTreeMap<String, Vec<(usize, SlotState)>> = BTreeMap::new();
    let mut bad_slots: BTreeSet<String> = BTreeSet::new();
    let mut slot_decl: BTreeMap<String, usize> = BTreeMap::new();
    for (i, u) in units.iter().enumerate() {
        let t = u.text.trim_end();
        let s = t.trim_start();
        if let Some(r) = s.strip_prefix("const ") {
            if let Some((name, init)) = r.split_once(" = ") {
                if init.starts_with("root.occurrences.") {
                    if let Some(k) = tag_of.get(name) {
                        recover.insert(name.to_string(), Recover::Occurrence(k.clone()));
                    }
                } else if let Some(o) = init.strip_suffix(".component;") {
                    if let Some(k) = tag_of.get(o) {
                        recover.insert(name.to_string(), Recover::ComponentOf(k.clone()));
                    }
                }
            }
        }
        if let Some(r) = s.strip_prefix("const ") {
            if let Some((name, init)) = r.split_once(" = JO(") {
                let comp = word(init);
                if !comp.is_empty() && !init.contains('\n') && init.ends_with(");") {
                    recover.insert(name.to_string(), Recover::JointOrigin(comp));
                }
            }
        }
        if s.starts_with("function ") && !u.defines.is_empty() {
            recover.insert(u.defines[0].clone(), Recover::Copy(u.text.clone()));
        }
        // A constant table that reads nothing of the run (`const GUARDS: any[][] = […];`,
        // datum's conditions, checked at the end) is repeated where it is used.
        let table = u.defines.len() == 1
            && u.defines[0]
                .bytes()
                .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == b'_');
        if s.starts_with("const ") && table && !recover.contains_key(&u.defines[0]) {
            let reads_run = u.uses.iter().any(|n| {
                n != &u.defines[0] && (def_unit.contains_key(n) || setup_names.contains(n))
            });
            // Never an accumulator (`const CHECKS: any[] = [];` filled by later statements):
            // a copy would start empty.
            let name = &u.defines[0];
            let filled = units.iter().any(|v| {
                v.text.contains(&format!("{name}.push(")) || v.text.contains(&format!("{name}["))
            });
            if !reads_run && !filled {
                recover.insert(u.defines[0].clone(), Recover::Copy(u.text.clone()));
            }
        }
        if s.starts_with("let ") {
            for d in &u.defines {
                slot_decl.insert(d.clone(), i);
            }
        }
        // `bK_M = …;` assignments.
        let w = word(s);
        if !w.is_empty() && s[w.len()..].starts_with(" = ") && slot_decl.contains_key(&w) {
            let init = &s[w.len() + 3..];
            let state = if init == "[];" {
                Some(SlotState::Empty)
            } else if let Some(r) = init.strip_prefix("named(") {
                r.strip_suffix("');")
                    .and_then(|r| r.rsplit_once(", '"))
                    .map(|(_, n)| SlotState::Named(n.to_string()))
            } else if let Some(r) = init
                .strip_prefix("prismAt(")
                .or_else(|| init.strip_prefix("prismsAt("))
            {
                // `prismAt(c, 'name', …)` names its bodies `name`.
                r.split_once(", '")
                    .and_then(|(_, r)| r.split_once('\''))
                    .filter(|(n, _)| !n.contains('\\'))
                    .map(|(n, _)| SlotState::Named(n.to_string()))
            } else if let Some(r) = init.strip_prefix('[') {
                let f = word(r);
                frozen_name
                    .get(&f)
                    .filter(|_| r.ends_with(")];"))
                    .map(|n| SlotState::Named(n.clone()))
            } else {
                None
            };
            match state {
                Some(st) => slot_states.entry(w).or_default().push((i, st)),
                None => {
                    bad_slots.insert(w);
                }
            }
        }
    }
    // A slot is recoverable when its component variable is (`bK_M` → `cK`), every
    // assignment had a known form and its names are its own within the component.
    // A slot's component variable: `bK_M` → `cK`, or the root when no `cK` is defined (a
    // part built alone, in the root component — every stage has `root`).
    let comp_of = |slot: &str| -> Option<String> {
        let (pre, _) = slot.split_once('_')?;
        let k = pre.strip_prefix('b')?;
        if k.is_empty() || !k.bytes().all(|c| c.is_ascii_digit()) {
            return None;
        }
        let c = format!("c{k}");
        Some(if def_unit.contains_key(&c) {
            c
        } else {
            "root".to_string()
        })
    };
    let mut owners: BTreeMap<(String, String), BTreeSet<String>> = BTreeMap::new();
    for (slot, states) in &slot_states {
        if let Some(comp) = comp_of(slot) {
            for (_, st) in states {
                if let SlotState::Named(n) = st {
                    owners
                        .entry((comp.clone(), n.clone()))
                        .or_default()
                        .insert(slot.clone());
                }
            }
        }
    }
    for slot in slot_decl.keys() {
        if bad_slots.contains(slot) {
            continue;
        }
        let Some(comp) = comp_of(slot) else { continue };
        if comp != "root" && !matches!(recover.get(&comp), Some(Recover::ComponentOf(_))) {
            continue;
        }
        let states = slot_states.get(slot).cloned().unwrap_or_default();
        let shared = states.iter().any(|(_, st)| match st {
            SlotState::Named(n) => owners
                .get(&(comp.clone(), n.clone()))
                .is_some_and(|o| o.len() > 1),
            SlotState::Empty => false,
        });
        if !shared {
            recover.insert(slot.clone(), Recover::Slot(comp, states));
        }
    }

    // A joint origin a later stage may take back is named where it is made.
    for u in &mut units {
        if let Some(d) = u.defines.first() {
            if matches!(recover.get(d), Some(Recover::JointOrigin(_))) {
                u.text.push_str(&format!("  {d}.name = 'datum {d}';\n"));
            }
        }
    }

    // Statements that must share a stage: a use of a name that cannot be recovered keeps
    // every statement from its definition to the use together.
    let mut reach: Vec<usize> = (0..units.len()).collect();
    for (j, u) in units.iter().enumerate() {
        for n in &u.uses {
            if let Some(&i) = def_unit.get(n) {
                if i < j && !recover.contains_key(n) {
                    reach[i] = reach[i].max(j);
                }
            }
        }
    }
    let mut groups: Vec<(usize, usize)> = Vec::new();
    let mut s = 0;
    while s < units.len() {
        let mut e = reach[s];
        let mut k = s;
        while k <= e {
            e = e.max(reach[k]);
            k += 1;
        }
        groups.push((s, e + 1));
        s = e + 1;
    }
    let start_unit = match mode {
        Mode::Groups => {
            return Some(Out::Groups(
                setup.clone(),
                units.iter().map(|u| (u.text.clone(), u.line)).collect(),
                groups,
            ))
        }
        Mode::Split => 0,
        Mode::Resume(g) => {
            let mark = format!("  {MARK_CALL}{g}, ");
            units.iter().position(|u| u.text.starts_with(&mark))?
        }
    };
    let resumed = start_unit > 0;

    let batched_marks = main.contains("function TLM(g: number, h: string, flush");
    let render = |k: usize, last: bool, from: usize, to: usize| -> Option<String> {
        let mut text: String = units[from..to].iter().map(|u| u.text.as_str()).collect();
        if batched_marks {
            flush_last_mark(&mut text);
        }
        let mut pre = String::new();
        if k == 0 {
            pre.push_str(&setup);
        } else {
            pre.push_str(
                "  const t0 = Date.now();\n  const app = adsk.core.Application.get();\n  \
                 DESIGN = app.activeProduct as Design;\n  const root = DESIGN.rootComponent;\n",
            );
            pre.push_str(&format!(
                "  {{ const a = DESIGN.attributes.itemByName('datum', 'export'); if (!a || \
                 a.value !== {identity}) throw new Error('the active document is not this \
                 export: run its scripts in order, in one session'); }}\n  {{ const a = \
                 DESIGN.attributes.itemByName('datum', 'stage'); if (!a || a.value !== '{k}') \
                 throw new Error('stage {} needs stage {k} to have run first'); }}\n",
                k + 1
            ));
        }
        // The names this stage takes from earlier ones, with what they need in turn.
        let mut want: BTreeSet<String> = BTreeSet::new();
        let mut todo: Vec<String> = units[from..to]
            .iter()
            .flat_map(|u| u.uses.iter().cloned())
            .collect();
        while let Some(n) = todo.pop() {
            let Some(&i) = def_unit.get(&n) else { continue };
            if i >= from || want.contains(&n) {
                continue;
            }
            let r = recover.get(&n)?;
            want.insert(n.clone());
            match r {
                Recover::Slot(comp, _) | Recover::JointOrigin(comp) => todo.push(comp.clone()),
                Recover::Copy(t) => todo.extend(identifiers(t)),
                Recover::Occurrence(_) | Recover::ComponentOf(_) => {}
            }
        }
        let (mut occ, mut slots, mut copies) = (String::new(), String::new(), String::new());
        for n in &want {
            match &recover[n] {
                Recover::Occurrence(t) => occ.push_str(&format!("  const {n} = OCC({t});\n")),
                Recover::ComponentOf(t) => {
                    occ.push_str(&format!("  const {n} = OCC({t}).component;\n"))
                }
                Recover::Slot(comp, states) => {
                    let st = states.iter().rev().find(|(i, _)| *i < from).map(|(_, s)| s);
                    match st {
                        Some(SlotState::Named(b)) => slots.push_str(&format!(
                            "  let {n}: BRepBody[] = BN({comp}, {});\n",
                            super::writer::js(b)
                        )),
                        _ => slots.push_str(&format!("  let {n}: BRepBody[] = [];\n")),
                    }
                }
                Recover::Copy(t) => copies.push_str(t),
                Recover::JointOrigin(comp) => slots.push_str(&format!(
                    "  const {n} = {comp}.jointOrigins.itemByName('datum {n}')!;\n"
                )),
            }
        }
        if k > 0 {
            pre.push_str(
                "  { const ups = DESIGN.userParameters; for (let i = 0; i < ups.count; i++) { \
                 const p = ups.item(i); const a = p.attributes.itemByName('datum', 'name'); const m = a ? \
                 null : /^datum: ([^;]+)/.exec(p.comment); const n = a ? a.value : m ? m[1] : null; \
                 if (n) NAMES[n] = p.name; } }\n",
            );
        }
        if !occ.is_empty() {
            pre.push_str(
                "  const OCCS: any = Object.create(null);\n  { const all = root.occurrences; for \
                 (let i = 0; i < all.count; i++) { const t = tagOf(all.item(i)); if (t) \
                 OCCS[t] = all.item(i); } }\n  function OCC(k: number): Occurrence { const o = \
                 OCCS[String(k)]; if (!o) throw new Error('no occurrence with the script id ' + \
                 k); return o; }\n",
            );
        }
        // Recovery precedes every feature of this stage. Snapshot each component's
        // body names once instead of crossing the Fusion API for every slot × body.
        if slots.contains(" = BN(") {
            pre.push_str(
                "  const BN_ROWS = new Map<Component, [string, BRepBody][]>();\n  \
                 function BN(c: Component, n: string): BRepBody[] { let rows = BN_ROWS.get(c); \
                 if (!rows) { rows = []; const all = c.bRepBodies; for (let i = 0, end = all.count; \
                 i < end; i++) { const b = all.item(i); rows.push([b.name, b]); } BN_ROWS.set(c, rows); } \
                 const r: BRepBody[] = []; const m: [number, BRepBody][] = []; \
                 for (const [name, b] of rows) { if (name === n) { r.push(b); \
                 continue; } const x = /^(.*) \\((\\d+)\\)$/.exec(name); if (x && x[1] === \
                 n) m.push([Number(x[2]), b]); } m.sort((a, b) => a[0] - b[0]); return \
                 r.concat(m.map((x) => x[1])); }\n",
            );
        }
        pre.push_str(&occ);
        pre.push_str(&slots);
        pre.push_str(&copies);
        if !last {
            text.push_str(&format!(
                "  DESIGN.attributes.add('datum', 'stage', '{}');\n  report({{ ok: true, stage: \
                 {}, ms: Date.now() - t0 }});\n",
                k + 1,
                k + 1
            ));
        }
        let run = format!("function run() {{\n{pre}{text}}}\n\nrun();\n");
        let mut uses_all = identifiers(&run);
        uses_all.insert("DESIGN".into());
        for n in &setup_names {
            uses_all.remove(n);
        }
        let mut s = String::from(
            "// Generated by datum-param (Fusion 360 target). Do not edit: re-export instead.\n",
        );
        if last {
            s.push_str(&about);
            s.push_str(
                "// SPLIT for the size of one call: this script builds in the ACTIVE document. \
                 Run these scripts FIRST, in this order, in the same session (the first opens \
                 the document), then this one:\n",
            );
            s.push_str(run_order_mark);
        } else {
            s.push_str(&format!(
                "// Stage {} of the build: run in order, in one session (the main script's \
                 header lists the order).\n",
                k + 1
            ));
        }
        s.push_str(&needed(&blocks, &uses_all));
        s.push('\n');
        s.push_str(&run);
        Some(s)
    };

    // Greedy: each stage takes whole groups while the rendered stage fits.
    let total = units.len();
    let fitted = |k: usize, from: usize, to: usize| {
        render(k, to == total, from, to).filter(|s| measure(s) <= max_bytes)
    };
    let mut out = Vec::new();
    let off = usize::from(resumed);
    let mut from = start_unit;
    let mut current = None;
    for &(gs, ge) in &groups {
        if gs < start_unit {
            continue;
        }
        let k = out.len() + off;
        if let Some(script) = fitted(k, from, ge) {
            current = Some(script);
            continue;
        }
        out.push(current.take()?);
        from = gs;
        current = Some(fitted(k + 1, from, ge)?);
    }
    out.push(current.or_else(|| {
        render(off, true, start_unit, start_unit).filter(|s| measure(s) <= max_bytes)
    })?);
    Some(Out::Stages(out))
}

#[cfg(test)]
mod tests {
    use super::*;

    const MARK: &str = "//@order@\n";

    fn script() -> String {
        let mut s =
            String::from("// datum header\n// more\n// Model: m\n//   [0] bolted a <-> b\n");
        s.push_str("type Design = import('@adsk/fusion').adsk.fusion.Design;\n");
        s.push_str("type Component = import('@adsk/fusion').adsk.fusion.Component;\n");
        s.push_str("type Occurrence = import('@adsk/fusion').adsk.fusion.Occurrence;\n");
        s.push_str("type BRepBody = import('@adsk/fusion').adsk.fusion.BRepBody;\n");
        s.push_str("let DESIGN: Design;\n");
        s.push_str("const NAMES: { [d: string]: string } = Object.create(null);\n");
        s.push_str("function report(r: any) { adsk.result = JSON.stringify(r); }\n");
        s.push_str("function tag(o: Occurrence, k: number) { o.attributes.add('datum', 'occurrence', String(k)); }\n");
        s.push_str("function tagOf(o: Occurrence): string {\n  const a = o.attributes.itemByName('datum', 'occurrence');\n  return a ? a.value : '';\n}\n");
        s.push_str("function named(bs: any[], name: string) { return bs; }\n");
        s.push_str("function unused() { return 1; }\n");
        s.push_str("function frame(c: any) { return c; }\n");
        s.push_str("function datumFrozen_fuse_7(root: Component): BRepBody {\n  return datumFrozenBody(root, \"fuse_7\", []);\n}\n");
        s.push_str("function datumFrozenBody(root: Component, name: string, d: number[]): BRepBody { return root.bRepBodies.item(0); }\n");
        s.push_str("function run() {\n  const t0 = Date.now();\n  const app = adsk.core.Application.get();\n  DESIGN = app.activeProduct as Design;\n  DESIGN.attributes.add('datum', 'export', 'm (assembly) 1234');\n  const root = DESIGN.rootComponent;\n");
        s.push_str("  // ---- parameters\n  // a comment\n");
        s.push_str("  // occurrence a\n  const o0 = root.occurrences.addNewComponent(M)!;\n  tag(o0, 0);\n  const c0 = o0.component;\n");
        s.push_str("  let b0_0: BRepBody[] = [], b0_1: BRepBody[] = [];\n");
        s.push_str("  b0_1 = [datumFrozen_fuse_7(c0)];\n");
        for k in 0..200 {
            // A sketch frame and its use stay together; the body slot crosses stages.
            s.push_str(&format!(
                "  // f{k}: extrude\n  const s0_{k} = frame(c0);\n"
            ));
            s.push_str(&format!(
                "  b0_0 = named([s0_{k}, b0_1, 'xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx'], 'plate');\n"
            ));
        }
        s.push_str("  // occurrence b\n  const o1 = root.occurrences.addExistingComponent(c0, M)!;\n  tag(o1, 1);\n");
        s.push_str("  // ---- joints\n  function JO(c: Component) { return c; }\n  const jo0 = JO(c0);\n  o0.isGrounded = true;\n  o1.isGrounded = true;\n  JO(c0);\n");
        s.push_str("  report({ model: 'm', ms: Date.now() - t0, n: b0_0.length });\n}\n\nrun();\n");
        s
    }

    #[test]
    fn a_script_that_fits_is_one_stage() {
        let s = script();
        let out = split_stages(&s, 1 << 20, MARK).expect("split");
        assert_eq!(out.len(), 1);
        assert!(out[0].contains(MARK));
        assert!(
            !out[0].contains("function unused"),
            "an unused helper is dropped"
        );
    }

    #[test]
    fn a_large_script_splits_into_stages_that_recover_what_they_take() {
        let s = script();
        let one = split_stages(&s, 1 << 20, MARK).unwrap()[0].len();
        let limit = one / 2;
        let out = split_stages(&s, limit, MARK).expect("split");
        assert!(out.len() >= 3, "{}", out.len());
        for (k, st) in out.iter().enumerate() {
            assert!(st.len() <= limit);
            assert!(st.contains("function run() {") && st.ends_with("run();\n"));
            if k > 0 {
                assert!(
                    st.contains(&format!("a.value !== '{k}'")),
                    "stage order check"
                );
                assert!(st.contains("a.value !== 'm (assembly) 1234'"));
            }
            // Every sketch frame is used in the stage that makes it.
            for line in st.lines() {
                if let Some(r) = line.trim().strip_prefix("b0_0 = named([s0_") {
                    let k = r.split(',').next().unwrap();
                    assert!(st.contains(&format!("const s0_{k} = frame(c0);")));
                }
            }
        }
        assert!(out[0].contains("DESIGN.attributes.add('datum', 'export'"));
        let last = out.last().unwrap();
        assert!(last.contains(MARK) && last.contains("report({ model: 'm'"));
        // The header's account of the model stays at the top of the main script only.
        assert!(
            last.contains("// Model: m\n//   [0] bolted a <-> b\n"),
            "{last}"
        );
        assert!(out[..out.len() - 1]
            .iter()
            .all(|s| !s.contains("// Model: m")));
        // Later stages find the occurrence, its component and the body slots again.
        let later = &out[1..];
        assert!(later
            .iter()
            .any(|s| s.contains("const c0 = OCC(0).component;")));
        assert!(later.iter().any(|s| s.contains(&format!(
            "let b0_1: BRepBody[] = BN(c0, {});",
            super::super::writer::js("fuse_7")
        ))));
        assert!(later.iter().any(|s| s.contains(&format!(
            "let b0_0: BRepBody[] = BN(c0, {});",
            super::super::writer::js("plate")
        ))));
        // The joint helper is repeated where it is used.
        assert!(last.contains("function JO(c: Component)"));
        assert!(last.contains("const o0 = OCC(0);"));
        // A joint origin is named where it is made, so a later stage could take it back.
        assert!(out.iter().any(|s| s.contains("jo0.name = 'datum jo0';")));
    }

    #[test]
    fn a_group_larger_than_a_call_is_no_split() {
        assert!(split_stages(&script(), 600, MARK).is_none());
    }

    #[test]
    fn declarations_name_every_declarator() {
        assert_eq!(
            declared(
                "  let b0_0: BRepBody[] = [], b0_1: BRepBody[] = [f(a, b)];",
                2
            ),
            ["b0_0", "b0_1"]
        );
        assert_eq!(declared("  const o1 = x(1, 2);", 2), ["o1"]);
        assert!(declared("    const inner = 1;", 2).is_empty());
        assert_eq!(declared("function N(d: string) {", 0), ["N"]);
    }

    #[test]
    fn identifiers_skip_strings_comments_and_numbers() {
        let ids = identifiers("f('c1 o2', \"x\") // o3\n g(1e-9, `t`)");
        assert_eq!(ids.into_iter().collect::<Vec<_>>(), ["f", "g"]);
    }

    #[test]
    fn each_stage_commits_its_last_mark_once_including_on_resume() {
        let mut m = with_marks(&script(), &[]);
        m.insert_str(0, "function TLM(g: number, h: string, flush = false) {}\n");
        let check = |stage: &str| {
            let marks: Vec<_> = stage.lines().filter(|l| l.starts_with("  TLM(")).collect();
            if let Some((last, rest)) = marks.split_last() {
                assert!(last.ends_with(", true);"), "{last}");
                assert!(rest.iter().all(|l| l.ends_with("');")));
            }
        };
        check(&m);
        let limit = m.len() / 3;
        let split = split_stages(&m, limit, MARK).unwrap();
        let resumed = resume_stages(&m, 20, limit, &|s| s.len()).unwrap();
        assert!(split.len() > 1 && resumed.len() > 1);
        for stage in split.iter().chain(&resumed) {
            check(stage);
        }
        let hashes = mark_hashes(&m);
        assert_eq!(
            split
                .iter()
                .flat_map(|s| mark_hashes(s))
                .collect::<Vec<_>>(),
            hashes
        );
        assert_eq!(
            resumed
                .iter()
                .flat_map(|s| mark_hashes(s))
                .collect::<Vec<_>>(),
            hashes[20..]
        );
    }

    #[test]
    fn marks_hash_each_group_and_a_resumed_build_starts_at_one() {
        let s = script();
        let m = with_marks(&s, &[]);
        let h = mark_hashes(&m);
        assert!(h.len() > 100, "{}", h.len());
        // Only before groups that build: `frame(c0)`, not `named([s0_0, …])`.
        assert!(h.len() < 220, "{}", h.len());
        assert_eq!(with_marks(&s, &[]), m, "deterministic");
        assert!(m.contains("  // f0: extrude\n"), "comments kept");
        // Minified, the hashes read the same.
        assert_eq!(mark_hashes(&crate::targets::fusion::minify::minify(&m)), h);
        // A change in a late statement: the hashes before it stay, from it on they differ.
        let late = s.replace("named([s0_150, b0_1,", "named([s0_150, b0_0,");
        let h2 = mark_hashes(&with_marks(&late, &[]));
        assert_eq!(h.len(), h2.len());
        let first = h
            .iter()
            .zip(&h2)
            .position(|(a, b)| a != b)
            .expect("a change");
        assert!(first > 100, "{first}");
        assert!(h[first..].iter().zip(&h2[first..]).all(|(a, b)| a != b));
        // Resumed at the last equal mark (a hash covers the build BEFORE its mark): stage 1 on
        // (the document says so), the plate's bodies taken back by name, nothing of the
        // groups before built again.
        let first = first - 1;
        let r = resume_stages(&m, first, 1 << 20, &|s: &str| s.len()).expect("resume");
        assert_eq!(r.len(), 1);
        assert!(r[0].contains("a.value !== '1'"), "{}", r[0]);
        assert!(r[0].contains("BN(c0, 'plate')"), "{}", r[0]);
        assert!(!r[0].contains("const s0_0 = frame"), "{}", r[0]);
        assert!(r[0].contains(&format!("TLM({first}, ")), "{}", r[0]);
        // A marked script still splits into stages.
        let one = split_stages(&m, 1 << 20, MARK).unwrap()[0].len();
        assert!(split_stages(&m, one / 2, MARK).is_some_and(|v| v.len() >= 2));
    }
}
