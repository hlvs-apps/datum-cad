//! The PLAN of an incremental `datum fusion-push` (docs/targets/FUSION.md §14): which document
//! of an existing folder gets which action, from the export's manifests (`// DATUM-DOC {json}`,
//! `datum_param::targets::fusion::sync`) and what the folder holds (each document's datum
//! attributes, read in Fusion). Pure and deterministic: the inputs in, the actions out, in the
//! export's document order. For a push into a folder TREE (`--tree`, FUSION.md §15)
//! [`plan_tree`] adds where every document goes: the moves, the folders to make and the
//! datum-made folders to remove.

use std::collections::BTreeMap;

use serde_json::Value;

/// Details available locally from a part's complete, readable build.
#[derive(Clone, Debug, PartialEq)]
pub struct BuildHints {
    pub groups: u64,
    pub first_mark: String,
    pub layout: String,
    pub library: bool,
}

/// One document of the export (its manifest).
#[derive(Clone, Debug, PartialEq)]
pub struct Wanted {
    /// `part`, `parameters`, `assembly`.
    pub kind: String,
    /// The datum identity.
    pub key: String,
    /// Its document name (the runner names the parameters and assembly documents).
    pub name: String,
    /// A part's component name before part names (adopting an older export's document).
    pub legacy: Option<String>,
    /// The export identity its scripts stamp.
    pub identity: String,
    pub fp: String,
    pub structure: String,
    pub build: Option<BuildHints>,
    /// The assembly's insert / joints / check script counts.
    pub counts: Option<[usize; 3]>,
    /// Its folder below a tree root, as its rule gives it (FUSION.md §15).
    pub folder: Option<String>,
    /// Why the tree's rules give it none.
    pub folder_error: Option<String>,
}

impl Wanted {
    /// The manifest of a `// DATUM-DOC {json}` line, `None` for any other line.
    pub fn parse(line: &str) -> Option<Wanted> {
        let v: Value = serde_json::from_str(
            line.strip_prefix(datum_param::targets::fusion::sync::MANIFEST_MARK)?,
        )
        .ok()?;
        let s = |k: &str| v.get(k).and_then(Value::as_str).map(str::to_string);
        let counts = v.get("counts").and_then(Value::as_array).and_then(|a| {
            let n: Vec<usize> = a
                .iter()
                .filter_map(Value::as_u64)
                .map(|x| x as usize)
                .collect();
            <[usize; 3]>::try_from(n).ok()
        });
        Some(Wanted {
            kind: s("kind")?,
            key: s("key")?,
            name: s("name").unwrap_or_default(),
            legacy: s("legacy"),
            identity: s("identity").unwrap_or_default(),
            fp: s("fp")?,
            structure: s("structure")?,
            build: None,
            counts,
            folder: s("folder"),
            folder_error: s("folder_error"),
        })
    }
}

/// The export-wide `// DATUM-TREE {json}` line of a documents export made with a `[tree]` in
/// its project file (FUSION.md §15).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TreeHeader {
    /// The export's scope: its root's identity (what tells its documents from those of another
    /// export in the same tree).
    pub scope: String,
    /// Its subsystem folder name (for messages).
    pub subsystem: String,
    /// Where a retired document goes (`None`: it stays).
    pub retired: Option<String>,
    /// Single-document subfolders collapsed into their parent.
    pub collapse: bool,
    /// The names the registry retired for good, with the identity key of their part.
    pub discarded: Vec<(String, String)>,
}

impl TreeHeader {
    /// The header of a `// DATUM-TREE {json}` line, `None` for any other line.
    pub fn parse(line: &str) -> Option<TreeHeader> {
        let v: Value =
            serde_json::from_str(line.strip_prefix(datum_param::targets::fusion::sync::TREE_MARK)?)
                .ok()?;
        let s = |k: &str| v.get(k).and_then(Value::as_str).map(str::to_string);
        Some(TreeHeader {
            scope: s("scope")?,
            subsystem: s("subsystem").unwrap_or_default(),
            retired: s("retired"),
            collapse: v.get("collapse").and_then(Value::as_bool).unwrap_or(true),
            discarded: v
                .get("discarded")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|p| {
                    Some((
                        p.get(0)?.as_str()?.to_string(),
                        p.get(1)?.as_str()?.to_string(),
                    ))
                })
                .collect(),
        })
    }
}

/// One document the folder holds, as the scan read it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Found {
    /// Its `DataFile.id`.
    pub id: String,
    pub name: String,
    /// Its latest version number.
    pub version: u64,
    /// The datum attributes (`None`: not there).
    pub key: Option<String>,
    pub fp: Option<String>,
    pub structure: Option<String>,
    pub groups: Option<u64>,
    pub first_mark: Option<String>,
    pub layout: Option<String>,
    /// The signature of its timeline / parameters when datum saved it, and now.
    pub sig: Option<String>,
    pub sig_now: Option<String>,
    /// The assembly: the hash of the part and parameter fingerprints it was saved with. A part:
    /// what is known of its faces, its `fp` ([`Found::is_compared`]) or [`failed_check`] of it. It
    /// stands here because a datum that knows nothing of it takes `parts` off every part it saves.
    pub parts: Option<String>,
    /// `datum` / `export` (an older export's identity) and `datum` / `parameters`.
    pub export: Option<String>,
    pub parameters: Option<String>,
    /// A document it references has a newer version than the one it uses.
    pub outdated: bool,
    /// Its folder below the tree root (`""`: the root, or the one folder of a flat push).
    pub folder: String,
    /// `datum` / `scope`: the export it belongs to in a tree.
    pub scope: Option<String>,
    /// `datum` / `folder`: the folder its rule gave when datum last saved it.
    pub rule: Option<String>,
    /// `datum` / `folders`: the ids of the folders datum made in the tree (an assembly's
    /// ledger).
    pub ledger: Vec<String>,
    /// `DataFile.hasOutofDateChildReferences`: a document it references (an occurrence's
    /// part, a derive's parameters document) has a newer version than the one it uses.
    pub stale: bool,
    /// How many of its sketches are visible (`Sketch.isVisible`): datum hides every one.
    pub visible_sketches: u64,
    /// A part whose derive feature lost its link to the parameters document (FUSION.md §13.7):
    /// no value of it arrives any more, only a whole rebuild derives anew.
    pub lost: bool,
}

impl Found {
    /// Whether every face of a part is known to lie where datum's build has it: datum built it
    /// whole, or held each face against a new build. An edit in place by datum v0.36.0.0 or older
    /// could leave a fillet at its old corner (volume, area and box stay the same) and stamped the
    /// part as current, marks included, so nothing else tells.
    pub fn is_compared(&self) -> bool {
        self.fp.is_some() && self.parts == self.fp
    }

    /// Whether a part is datum's whole build of its `fp`, saved although its check failed
    /// (`--keep-going`): another build of the same scripts is no better.
    pub fn failed_check(&self) -> bool {
        let failed = self.fp.as_deref().map(failed_check);
        failed.is_some() && self.parts == failed
    }

    /// A mark hashes everything before it. With a different first mark
    /// the resume search would open and close the part just to keep nothing.
    pub fn may_resume(&self, wanted: &Wanted) -> bool {
        // With --force the stamp can predate an edit to the kept prefix. A lost link is in it, and
        // so is a face at an old place, whose marks are those of the right one.
        if self.hand_edited() || self.lost || !self.is_compared() {
            return false;
        }
        match (&self.first_mark, &wanted.build) {
            (Some(old), Some(new)) => old == &new.first_mark,
            _ => true,
        }
    }

    /// Reject a scratch build early when we already know the two builds differ.
    /// A mark is a group boundary, not a timeline item. Equal counts alone never
    /// prove compatibility. Old, incomparable stamps still get the checked edit.
    pub fn skip_edit(&self, wanted: &Wanted) -> Option<&'static str> {
        if self.hand_edited() {
            return Some("edited in Fusion");
        }
        if self.lost {
            return Some(LOST_LINK);
        }
        if let Some(build) = &wanted.build {
            if self.groups.is_some_and(|n| n != build.groups) {
                return Some("different build group counts");
            }
            // The UPDATE signature includes literal coordinates. A change to
            // those alone can still be edited, preserving raw-face joints.
            // Matching groups and feature kinds allow the checked attempt
            // (the edit itself refuses a frozen body whose geometry changed).
            if let Some(saved) = &self.layout {
                if saved != &build.layout {
                    return Some("different timeline features");
                }
                if !saved.is_empty() && self.groups.is_some() {
                    return None;
                }
            }
        }
        (self.same_structure(&wanted.structure) == Some(false))
            .then_some("different build structure")
    }

    /// Whether datum made it (any of its stamps).
    pub fn is_datum(&self) -> bool {
        self.key.is_some() || self.export.is_some() || self.parameters.is_some()
    }

    /// An older export's document (no key yet): what it was — `part` with its component name,
    /// `assembly`, `parameters`.
    pub fn legacy(&self) -> Option<(&'static str, Option<String>)> {
        if self.key.is_some() {
            return None;
        }
        if self.parameters.is_some() {
            return Some(("parameters", None));
        }
        let e = self.export.as_deref()?;
        // `<stem> (assembly) <hash>` / `<stem> (component #<i> <name>) <hash>`
        let inner = e.split_once(" (")?.1.rsplit_once(") ")?.0;
        if inner == "assembly" {
            return Some(("assembly", None));
        }
        let rest = inner.strip_prefix("component #")?;
        let name = rest.split_once(' ')?.1;
        Some(("part", Some(name.to_string())))
    }

    /// Edited in Fusion since datum saved it: its signature now is not the one datum stored
    /// (both by the same recipe, `<version>:<hash>`; one by another recipe is not compared).
    pub fn hand_edited(&self) -> bool {
        matches!((&self.sig, &self.sig_now), (Some(a), Some(b))
            if recipe(a).is_some() && recipe(a) == recipe(b) && a != b)
    }

    /// Whether the STRUCTURE it was saved with is `wanted`'s: `Some(true)` / `Some(false)` when
    /// both are by the same recipe (`s2:<hash>`, `sync::STRUCTURE_RECIPE`), `None` when they
    /// cannot be compared — stamped by another recipe (an older datum's, untagged) or not at
    /// all: such a document is unchanged when its scripts are, else REBUILT (edited in place
    /// first) and then stamped with this recipe — an update's checks cannot see every change (a
    /// hole moved inside a plate keeps solids, volume, area and box), so a document whose
    /// structure cannot be compared is never only updated.
    pub fn same_structure(&self, wanted: &str) -> Option<bool> {
        let s = self.structure.as_deref()?;
        (recipe(s).is_some() && recipe(s) == recipe(wanted)).then(|| s == wanted)
    }
}

/// The recipe tag of a stamp `<recipe>:<hash>` (`None`: untagged — an older recipe).
fn recipe(s: &str) -> Option<&str> {
    s.split_once(':').map(|(v, _)| v)
}

/// What happens to one document.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Already what datum builds: untouched (no new version; renamed when its name changed).
    Unchanged,
    /// Only its parameters moved (or adopted from an older export): references refreshed,
    /// recomputed, checked — a new version; rebuilt when the check fails.
    Update,
    /// Changed: rebuilt in its own document (joint origins kept) — a new version.
    Rebuild,
    /// New: a new document.
    Create,
}

impl Action {
    pub fn label(self) -> &'static str {
        match self {
            Action::Unchanged => "unchanged",
            Action::Update => "update",
            Action::Rebuild => "rebuild",
            Action::Create => "new",
        }
    }
}

/// One document's planned action.
#[derive(Clone, Debug, PartialEq)]
pub struct Step {
    /// Index into the wanted documents.
    pub wanted: usize,
    /// The existing document (its index into the found ones), `None` for a new one.
    pub found: Option<usize>,
    pub action: Action,
    /// Its name changes (from the found one's): renamed.
    pub rename: Option<String>,
    /// Why, in words.
    pub why: String,
}

/// Whose a document of the folder (or tree) is — decided before anything is matched: only
/// THIS export's documents are ever matched, updated, rebuilt, renamed or reported.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    /// This export's: the same tree scope (`datum` / `scope`), or its export stamp (`datum` /
    /// `export`, the parameters document's `datum` / `parameters`) names this export.
    Ours,
    /// Another datum export's: another tree scope, or a stamp naming another export. Never
    /// matched, never reported; its name is taken (`E0929`).
    Theirs,
    /// A datum document whose stamps say nothing of its export (a `key` but no readable export
    /// stamp): adopted only with `--force`, else treated as [`Owner::Theirs`].
    Unproven,
    /// Not made by datum: never touched; its name is taken (`E0928`).
    Foreign,
}

/// The EXPORT a datum stamp names: the `<stem>` and `<tag>` of its file stem, the part before
/// ` (` — `<stem>.<tag>` for the assembly and the parameters document, `<stem>.<part>.<tag>` for
/// a part (`datum_param::targets::fusion::export_identity`; a sanitized stem and part name hold
/// no `.`). `None` for anything else.
pub fn export_root(identity: &str) -> Option<(&str, &str)> {
    let file = identity.split_once(" (")?.0;
    let parts: Vec<&str> = file.split('.').collect();
    match parts.as_slice() {
        [s, t] | [s, _, t] if !s.is_empty() && !t.is_empty() => Some((*s, *t)),
        _ => None,
    }
}

/// The export the wanted documents belong to (the root of the first identity that has one).
fn wanted_root(wanted: &[Wanted]) -> Option<(&str, &str)> {
    wanted.iter().find_map(|w| export_root(&w.identity))
}

/// Whose document `f` is, for a push of the export `root` (`None`: unknown — nothing is then
/// provably this export's but by its scope) in tree scope `scope` (`None`: a flat push).
pub fn owner(f: &Found, scope: Option<&str>, root: Option<(&str, &str)>) -> Owner {
    if !f.is_datum() {
        return Owner::Foreign;
    }
    if let (Some(a), Some(b)) = (scope, f.scope.as_deref()) {
        return if a == b { Owner::Ours } else { Owner::Theirs };
    }
    let stamp = f
        .export
        .as_deref()
        .or(f.parameters.as_deref())
        .and_then(export_root);
    match (stamp, root) {
        (Some(s), Some(r)) if s == r => Owner::Ours,
        (Some(_), Some(_)) => Owner::Theirs,
        _ => Owner::Unproven,
    }
}

/// The plan.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plan {
    /// One step per wanted document, in the wanted order.
    pub steps: Vec<Step>,
    /// datum documents of the folder the export no longer has: never deleted, reported.
    pub removed: Vec<usize>,
    /// Refusals (`E0929` unless `--force` covers them; `E0928` for a foreign name).
    pub refusals: Vec<String>,
    /// Whether a foreign document holds a wanted name (`E0928`).
    pub foreign: bool,
    /// Per found document: whose it is ([`owner`]).
    pub owner: Vec<Owner>,
}

/// The hash of the part and parameter fingerprints an assembly is saved with: when it
/// differs, the assembly's references must be brought up to date.
pub fn parts_hash(wanted: &[Wanted]) -> String {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for w in wanted.iter().filter(|w| w.kind != "assembly") {
        for s in [w.key.as_str(), "=", w.fp.as_str(), "\n"] {
            for b in s.bytes() {
                h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
            }
        }
    }
    format!("{h:016x}")
}

/// The `parts` stamp of a part that was built at `fp` and failed its check ([`Found::parts`]).
pub fn failed_check(fp: &str) -> String {
    format!("failed {fp}")
}

/// Why a part is rebuilt whole although nothing in it changed ([`Found::lost`]).
const LOST_LINK: &str = "its link to the parameters document is lost";

/// Why a part is held against a new build although nothing, or only a value, changed
/// ([`Found::is_compared`]).
const NOT_COMPARED: &str = "never compared face by face (an older datum saved it, or its check \
                            failed): compared with a new build once, rebuilt only where a face \
                            lies elsewhere";

/// Why a changed document whose structure an older datum stamped is rebuilt
/// ([`Found::same_structure`]): its structure cannot be compared, and an update's checks
/// (volume, area, box, poses) cannot see every change — a hole moved inside a plate keeps them
/// all — so only a rebuild (edited in place first, keeping faces and joint origins) is safe.
const OLDER_STRUCTURE: &str = "its structure was stamped by an older datum (another recipe) \
                               and its scripts changed: rebuilt (edited in place first)";

/// Plan the push of `wanted` (their final names set) into a folder holding `found`. `force`:
/// a document edited by hand is rebuilt instead of refused.
#[cfg(test)]
pub fn plan(wanted: &[Wanted], found: &[Found], force: bool) -> Plan {
    plan_scoped(wanted, found, force, None)
}

/// Plan the push of `wanted` into a folder — or a folder TREE shared by several exports, of
/// which this one has `scope` — holding `found`. Only a document that provably belongs to THIS
/// export ([`owner`]: the same scope, or an export stamp naming this export) is a candidate: the
/// generic identities (`assembly`, `parameters`, `member:<path>`) of another export's documents,
/// a flat push's or a tree push's, are never taken for this one's. Another export's documents
/// are never matched, renamed, rebuilt or reported — only their names are taken. A datum
/// document without a readable export stamp is adopted only with `force` (else refused when it
/// carries a wanted identity). `force` also rebuilds a document edited by hand instead of
/// refusing it.
pub fn plan_scoped(wanted: &[Wanted], found: &[Found], force: bool, scope: Option<&str>) -> Plan {
    let root = wanted_root(wanted);
    let mut out = Plan {
        owner: found.iter().map(|f| owner(f, scope, root)).collect(),
        ..Plan::default()
    };
    // Whether a document may be matched at all: this export's (an unproven one with --force).
    let eligible: Vec<bool> = out
        .owner
        .iter()
        .map(|o| *o == Owner::Ours || (force && *o == Owner::Unproven))
        .collect();
    // Not eligible, or matched already: no candidate any more.
    let mut taken: Vec<bool> = eligible.iter().map(|e| !e).collect();
    // Matched to a wanted document (its name is then that one's).
    let mut used: Vec<bool> = vec![false; found.len()];
    // By key first (every key once — a key on two documents is refused).
    let mut by_key: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (i, f) in found.iter().enumerate() {
        if let Some(k) = &f.key {
            if !taken[i] {
                by_key.entry(k.as_str()).or_default().push(i);
            }
        }
    }
    for (k, is) in &by_key {
        if is.len() > 1 {
            let names: Vec<String> = is.iter().map(|&i| format!("`{}`", found[i].name)).collect();
            out.refusals.push(format!(
                "{} documents carry the datum identity `{k}`: {} — keep one (rename or move the \
                 others out of the folder)",
                is.len(),
                names.join(", ")
            ));
        }
    }
    let mut matched: Vec<Option<usize>> = vec![None; wanted.len()];
    for (w, m) in wanted.iter().zip(matched.iter_mut()) {
        if let Some(is) = by_key.get(w.key.as_str()) {
            if is.len() == 1 {
                *m = Some(is[0]);
                taken[is[0]] = true;
                used[is[0]] = true;
            }
        }
    }
    // A datum document with this export's identity but no stamp that says it is this export's:
    // never adopted silently.
    let mut noted: Vec<bool> = vec![false; found.len()];
    for (w, m) in wanted.iter().zip(&matched) {
        if m.is_some() {
            continue;
        }
        for (i, f) in found.iter().enumerate() {
            if out.owner[i] == Owner::Unproven && !eligible[i] && f.key.as_deref() == Some(&w.key) {
                noted[i] = true;
                out.refusals.push(format!(
                    "`{}` carries the datum identity `{}` but no export stamp naming this export \
                     (`datum` / `export`) — datum cannot tell it is this export's `{}`: pass \
                     --force to adopt it (it is then updated or rebuilt as this export's), or move \
                     it out of the folder",
                    f.name, w.key, w.name
                ));
            }
        }
    }
    // Then an older export's documents (no key): parts by their component name — the one
    // document of that name, not taken; the parameters / assembly document by its kind.
    for (wi, w) in wanted.iter().enumerate() {
        if matched[wi].is_some() {
            continue;
        }
        let cands: Vec<usize> = found
            .iter()
            .enumerate()
            .filter(|(i, f)| {
                !taken[*i]
                    && f.legacy().is_some_and(|(kind, name)| {
                        kind == w.kind
                            && (kind != "part"
                                || (name.is_some()
                                    && (name.as_deref() == w.legacy.as_deref()
                                        || name.as_deref() == Some(w.name.as_str()))))
                    })
            })
            .map(|(i, _)| i)
            .collect();
        match cands.as_slice() {
            [i] => {
                matched[wi] = Some(*i);
                taken[*i] = true;
                used[*i] = true;
            }
            [] => {}
            many => {
                let names: Vec<String> = many
                    .iter()
                    .map(|&i| format!("`{}`", found[i].name))
                    .collect();
                out.refusals.push(format!(
                    "{} documents of an older datum export could be `{}`: {} — keep one",
                    many.len(),
                    w.name,
                    names.join(", ")
                ));
            }
        }
    }
    let hash = parts_hash(wanted);
    for (wi, w) in wanted.iter().enumerate() {
        let Some(fi) = matched[wi] else {
            // A new document: its name must be free (a document matched to another wanted one
            // takes that one's name).
            if let Some((i, f)) = found
                .iter()
                .enumerate()
                .find(|(i, f)| !used[*i] && f.name == w.name)
            {
                let place = if f.folder.is_empty() {
                    "/"
                } else {
                    f.folder.as_str()
                };
                match out.owner[i] {
                    Owner::Theirs if f.scope.is_some() && scope.is_some() => {
                        out.refusals.push(format!(
                            "`{}` is the name of a document of another datum export in the tree \
                             (scope `{}`, in `{place}`) — a named part belongs to one export: \
                             push it with that one, or rename one of them",
                            w.name,
                            f.scope.as_deref().unwrap_or("?"),
                        ));
                    }
                    Owner::Theirs => {
                        let theirs = f
                            .export
                            .as_deref()
                            .or(f.parameters.as_deref())
                            .and_then(export_root)
                            .map_or("?".to_string(), |(s, t)| format!("{s}.{t}"));
                        out.refusals.push(format!(
                            "`{}` is the name of a document of another datum export (`{theirs}`, \
                             in `{place}`) — datum never takes over another export's document: \
                             push this export into another folder, or rename one of them",
                            w.name,
                        ));
                    }
                    // (refused above already when it carries this document's identity)
                    Owner::Unproven if !eligible[i] && noted[i] => {}
                    Owner::Unproven if !eligible[i] => {
                        out.refusals.push(format!(
                            "`{}` is the name of a datum document without an export stamp naming \
                             this export (in `{place}`) — datum cannot tell it is this export's: \
                             pass --force to adopt such documents, or rename or move it in Fusion",
                            w.name,
                        ));
                    }
                    Owner::Ours | Owner::Unproven => {
                        out.refusals.push(format!(
                            "`{}` is the name of a datum document of another part ({}) — rename \
                             it in Fusion (or retire that part's name)",
                            w.name,
                            f.key.as_deref().unwrap_or("an older export")
                        ));
                    }
                    Owner::Foreign => {
                        out.foreign = true;
                        out.refusals.push(format!(
                            "name taken: the target folder already holds a document not made by \
                             datum: `{}` — datum never saves over a document it did not make; \
                             rename or move it in Fusion (or push into another folder)",
                            w.name
                        ));
                    }
                }
            }
            out.steps.push(Step {
                wanted: wi,
                found: None,
                action: Action::Create,
                rename: None,
                why: "not in the folder".into(),
            });
            continue;
        };
        let f = &found[fi];
        let rename = (f.name != w.name).then(|| w.name.clone());
        let (action, why) = if f.hand_edited() {
            if force {
                (
                    Action::Rebuild,
                    "edited in Fusion since datum saved it — --force: rebuilt".to_string(),
                )
            } else {
                out.refusals.push(format!(
                    "`{}` was edited in Fusion since datum saved it (its timeline or parameters \
                     differ) — datum does not overwrite that: undo it in Fusion (restore the \
                     version datum saved), or pass --force to rebuild it (the edit stays in its \
                     version history)",
                    f.name
                ));
                (Action::Rebuild, "edited in Fusion".to_string())
            }
        } else if f.lost {
            (
                Action::Rebuild,
                format!("{LOST_LINK}: rebuilt with a new one"),
            )
        } else if f.key.is_none() {
            (
                Action::Update,
                "an older export's document: adopted (checked, stamped)".to_string(),
            )
        } else if w.kind == "assembly" {
            if f.fp.as_deref() == Some(w.fp.as_str())
                && f.parts.as_deref() == Some(hash.as_str())
                && !f.outdated
            {
                (Action::Unchanged, "same scripts, same parts".to_string())
            } else {
                match f.same_structure(&w.structure) {
                    Some(true) => (
                        Action::Update,
                        "same structure: references updated, poses checked".to_string(),
                    ),
                    None => (Action::Rebuild, OLDER_STRUCTURE.to_string()),
                    Some(false) => (
                        Action::Rebuild,
                        "its occurrences or joints changed".to_string(),
                    ),
                }
            }
        } else if w.kind != "parameters"
            && !f.is_compared()
            && (f.fp.as_deref() == Some(w.fp.as_str())
                || f.same_structure(&w.structure) == Some(true))
        {
            (Action::Rebuild, NOT_COMPARED.to_string())
        } else if f.fp.as_deref() == Some(w.fp.as_str()) {
            (Action::Unchanged, "same scripts".to_string())
        } else if w.kind == "parameters" {
            (Action::Update, "parameter values changed".to_string())
        } else {
            match f.same_structure(&w.structure) {
                Some(true) => (
                    Action::Update,
                    "only values changed (parameters it reads)".to_string(),
                ),
                None => (Action::Rebuild, OLDER_STRUCTURE.to_string()),
                Some(false) => (Action::Rebuild, "its geometry changed".to_string()),
            }
        };
        out.steps.push(Step {
            wanted: wi,
            found: Some(fi),
            action,
            rename,
            why,
        });
    }
    // Only this export's documents are reported (another export's are not this one's to miss).
    for i in 0..found.len() {
        if !used[i] && out.owner[i] == Owner::Ours {
            out.removed.push(i);
        }
    }
    out
}

// ---------------------------------------------------------------------------------------
// The folder TREE (FUSION.md §15): where every document goes, which ones move, which
// folders are made and which datum-made folders are removed — planned before anything moves.
// ---------------------------------------------------------------------------------------

/// A folder of the tree as the scan read it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TreeFolder {
    pub id: String,
    /// Its path below the tree root (`""`: the root).
    pub path: String,
}

/// The tree as the scan read it, beside its design documents (`Found::folder`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TreeState {
    /// Every folder (the root first, `path` `""`).
    pub folders: Vec<TreeFolder>,
    /// Every file that is no design (a drawing, an upload): its name and folder path — never
    /// moved, it keeps its folder.
    pub others: Vec<(String, String)>,
    /// The ids of the folders datum made (the union of every datum document's ledger).
    pub ledger: Vec<String>,
}

/// One planned move of an existing document.
#[derive(Clone, Debug, PartialEq)]
pub struct TreeMove {
    /// Index into the found documents.
    pub found: usize,
    pub from: String,
    pub to: String,
    /// Why, in words.
    pub why: String,
}

/// The tree part of a plan.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TreePlan {
    /// Per wanted document: the folder it ends in (`""` when it has none — then `missing`).
    pub target: Vec<String>,
    /// Existing documents that change folder (theirs: a rename, a retire, a Rang change, a
    /// subfolder grown to two or shrunk to one).
    pub moves: Vec<TreeMove>,
    /// The folders to make, parents first.
    pub create: Vec<String>,
    /// The folders datum made that end empty: removed, deepest first.
    pub remove: Vec<TreeFolder>,
    /// The documents of the tree whose name the registry retired (moved to, or already in,
    /// the retired folder): no `note:` that they left the export.
    pub retired: Vec<usize>,
    /// `E0951`: documents the rules place nowhere.
    pub missing: Vec<String>,
    /// `E0953`: conflicts (an ambiguous folder, a name twice in a folder).
    pub conflicts: Vec<String>,
}

/// The parent of a folder path (`""` for a top-level one).
fn parent(p: &str) -> &str {
    p.rsplit_once('/').map_or("", |(a, _)| a)
}

fn depth(p: &str) -> usize {
    if p.is_empty() {
        0
    } else {
        p.split('/').count()
    }
}

/// Whether path `p` lies in folder `f` or below it.
fn under(p: &str, f: &str) -> bool {
    f.is_empty() || p == f || p.strip_prefix(f).is_some_and(|r| r.starts_with('/'))
}

/// Plan the tree: `plan` is [`plan_scoped`]'s plan of the same documents, `h` the export's
/// tree header, `st` the tree. Every document of this export ([`Owner::Ours`]) the export does
/// not hold any more, whose name the registry retired (`h.discarded`, by its identity key or its
/// name), goes to the retired folder. Every other datum document that recorded its rule folder (`Found::rule`) — of this
/// export or another — stays at that folder (it moves when the collapse decides so), except
/// another export's document in the retired folder (that export retired it: it stays); a
/// document datum did not make, and every file that is no design, never moves. With
/// `h.collapse`, a subfolder below a top-level folder that would hold ONE document (counted
/// over its whole subtree, every file counted) is not used: the document goes into the parent
/// — deepest folders first. Folders are made only where a document goes; a folder datum made
/// (`st.ledger`) that ends with nothing in it is removed.
pub fn plan_tree(
    wanted: &[Wanted],
    found: &[Found],
    plan: &Plan,
    h: &TreeHeader,
    st: &TreeState,
) -> TreePlan {
    let mut out = TreePlan {
        target: vec![String::new(); wanted.len()],
        ..TreePlan::default()
    };
    // The occupants: (movable, its path — rule folder, then the decided target —, the found
    // document it is, the wanted document it is, its name, why it moves).
    struct Occ {
        movable: bool,
        // the folder its rule gives (before the collapse)
        rule: String,
        path: String,
        found: Option<usize>,
        wanted: Option<usize>,
        name: String,
        why: &'static str,
    }
    let mut occ: Vec<Occ> = Vec::new();
    let mut seen: Vec<bool> = vec![false; found.len()];
    for st_ in &plan.steps {
        let w = &wanted[st_.wanted];
        if let Some(fi) = st_.found {
            seen[fi] = true;
        }
        match (&w.folder, &w.folder_error) {
            (Some(p), _) => occ.push(Occ {
                movable: true,
                path: p.clone(),
                rule: p.clone(),
                found: st_.found,
                wanted: Some(st_.wanted),
                name: w.name.clone(),
                why: "its rule",
            }),
            (None, e) => out.missing.push(e.clone().unwrap_or_else(|| {
                format!("`{}` has no folder (re-export with a [tree])", w.name)
            })),
        }
    }
    for (fi, f) in found.iter().enumerate() {
        if seen[fi] {
            continue;
        }
        // (only this export's own: a document of another export — or of a flat push — is
        // never moved for this one's registry)
        let discarded = plan.owner.get(fi) == Some(&Owner::Ours)
            && h.discarded
                .iter()
                .any(|(n, k)| f.key.as_deref() == Some(k.as_str()) || f.name == *n);
        let (movable, path, why) = match (&h.retired, discarded, &f.rule) {
            (Some(r), true, _) => {
                out.retired.push(fi);
                (true, r.clone(), "its name is retired")
            }
            // Another export's document in the retired folder: its own export retired it
            // there — a move makes no new version, so its stamped rule folder is still the one
            // it had before. It stays (this export never moves it back).
            (Some(r), false, Some(_))
                if !r.is_empty()
                    && plan.owner.get(fi) != Some(&Owner::Ours)
                    && under(&f.folder, r) =>
            {
                (false, f.folder.clone(), "")
            }
            (_, _, Some(rule)) if f.is_datum() => (true, rule.clone(), "its rule"),
            _ => (false, f.folder.clone(), ""),
        };
        occ.push(Occ {
            movable,
            rule: path.clone(),
            path,
            found: Some(fi),
            wanted: None,
            name: f.name.clone(),
            why,
        });
    }
    let fixed_others: Vec<&(String, String)> = st.others.iter().collect();
    // The collapse: a subfolder (depth ≥ 2) that would hold one document → its parent.
    if h.collapse {
        let mut cands: Vec<String> = Vec::new();
        for o in occ.iter().filter(|o| o.movable) {
            let mut p = o.path.as_str();
            while depth(p) >= 2 {
                if !cands.iter().any(|c| c == p) {
                    cands.push(p.to_string());
                }
                p = parent(p);
            }
        }
        cands.sort_by(|a, b| depth(b).cmp(&depth(a)).then(a.cmp(b)));
        for c in &cands {
            let inside: Vec<usize> = occ
                .iter()
                .enumerate()
                .filter(|(_, o)| under(&o.path, c))
                .map(|(i, _)| i)
                .collect();
            let files = fixed_others.iter().filter(|(_, p)| under(p, c)).count();
            if inside.len() + files == 1 && files == 0 && occ[inside[0]].movable {
                occ[inside[0]].path = parent(c).to_string();
            }
        }
    }
    // Ambiguous folders: two folders of one name in one parent, on a path a document needs.
    let mut paths: BTreeMap<&str, usize> = BTreeMap::new();
    for f in &st.folders {
        *paths.entry(f.path.as_str()).or_default() += 1;
    }
    for (p, n) in &paths {
        if *n > 1
            && occ
                .iter()
                .any(|o| o.movable && (under(&o.path, p) || o.path == *p))
        {
            out.conflicts.push(format!(
                "the tree has {n} folders `{p}` — rename one (datum cannot tell where to put the \
                 documents)"
            ));
        }
    }
    // A name twice in one folder (a design file, after the plan).
    let mut by_place: BTreeMap<(&str, &str), usize> = BTreeMap::new();
    for o in &occ {
        *by_place
            .entry((o.path.as_str(), o.name.as_str()))
            .or_default() += 1;
    }
    for ((p, n), k) in &by_place {
        if *k > 1 {
            out.conflicts.push(format!(
                "{k} documents named `{n}` would lie in `{}` — rename or move one",
                if p.is_empty() { "/" } else { p }
            ));
        }
    }
    // The targets and the moves.
    for o in &occ {
        if let Some(k) = o.wanted {
            out.target[k] = o.path.clone();
        }
        if let Some(fi) = o.found {
            if o.movable && found[fi].folder != o.path {
                let from = found[fi].folder.as_str();
                let renamed = o.wanted.is_some_and(|k| wanted[k].name != found[fi].name);
                let why = if o.why != "its rule" {
                    o.why.to_string()
                } else if o.rule != o.path {
                    format!("alone in `{}`: into its parent", o.rule)
                } else if from != o.rule && under(&o.rule, from) {
                    format!("`{}` holds more than one document now", o.rule)
                } else if renamed {
                    "renamed: its rule gives another folder".to_string()
                } else {
                    "its rule gives another folder".to_string()
                };
                out.moves.push(TreeMove {
                    found: fi,
                    from: found[fi].folder.clone(),
                    to: o.path.clone(),
                    why,
                });
            }
        }
    }
    // Folders to make: every target and its parents that does not exist.
    let exists = |p: &str| p.is_empty() || paths.contains_key(p);
    let mut create: Vec<String> = Vec::new();
    for o in occ.iter().filter(|o| o.movable) {
        let mut p = o.path.as_str();
        while !p.is_empty() {
            if !exists(p) && !create.iter().any(|c| c == p) {
                create.push(p.to_string());
            }
            p = parent(p);
        }
    }
    create.sort_by(|a, b| depth(a).cmp(&depth(b)).then(a.cmp(b)));
    out.create = create;
    // Folders datum made that end empty: no document and no file in their subtree, every
    // folder below them made by datum too.
    let mut remove: Vec<TreeFolder> = st
        .folders
        .iter()
        .filter(|f| {
            !f.path.is_empty()
                && st.ledger.contains(&f.id)
                && !occ.iter().any(|o| under(&o.path, &f.path))
                && !fixed_others.iter().any(|(_, p)| under(p, &f.path))
                && st
                    .folders
                    .iter()
                    .filter(|g| g.path != f.path && under(&g.path, &f.path))
                    .all(|g| st.ledger.contains(&g.id))
        })
        .cloned()
        .collect();
    remove.sort_by(|a, b| {
        depth(&b.path)
            .cmp(&depth(&a.path))
            .then(a.path.cmp(&b.path))
    });
    out.remove = remove;
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_param::targets::fusion::sync::STRUCTURE_RECIPE;

    /// A structure by this datum's recipe.
    fn tagged(st: &str) -> String {
        format!("{STRUCTURE_RECIPE}{st}")
    }

    fn part(key: &str, name: &str, fp: &str, st: &str) -> Wanted {
        Wanted {
            kind: "part".into(),
            key: key.into(),
            name: name.into(),
            legacy: Some(name.to_lowercase()),
            identity: format!("rig.{name}.fusion (component #0 {name}) 0123"),
            fp: fp.into(),
            structure: tagged(st),
            build: None,
            counts: None,
            folder: None,
            folder_error: None,
        }
    }
    fn params(fp: &str) -> Wanted {
        Wanted {
            kind: "parameters".into(),
            key: "parameters".into(),
            name: "rig parameters".into(),
            legacy: None,
            identity: "rig.fusion (assembly) 0123".into(),
            fp: fp.into(),
            structure: tagged("s"),
            build: None,
            counts: None,
            folder: None,
            folder_error: None,
        }
    }
    fn asm(fp: &str, st: &str) -> Wanted {
        Wanted {
            kind: "assembly".into(),
            key: "assembly".into(),
            name: "rig".into(),
            legacy: None,
            identity: "rig.fusion (assembly) 0123".into(),
            fp: fp.into(),
            structure: tagged(st),
            build: None,
            counts: Some([1, 1, 1]),
            folder: None,
            folder_error: None,
        }
    }
    /// The folder as datum saved `w`: each document stamped with its export identity (the
    /// parameters document's as `datum` / `parameters`).
    fn saved(w: &[Wanted]) -> Vec<Found> {
        let hash = parts_hash(w);
        w.iter()
            .enumerate()
            .map(|(i, w)| Found {
                id: format!("id{i}"),
                name: w.name.clone(),
                version: 1,
                key: Some(w.key.clone()),
                fp: Some(w.fp.clone()),
                structure: Some(w.structure.clone()),
                sig: Some("2:sig".into()),
                sig_now: Some("2:sig".into()),
                parts: match w.kind.as_str() {
                    "assembly" => Some(hash.clone()),
                    "part" => Some(w.fp.clone()),
                    _ => None,
                },
                export: (w.kind != "parameters").then(|| w.identity.clone()),
                parameters: (w.kind == "parameters").then(|| w.identity.clone()),
                outdated: false,
                ..Found::default()
            })
            .collect()
    }
    #[test]
    fn scratch_build_requires_a_plausible_edit() {
        let mut w = part("plate", "plate", "fp", "old");
        let mut f = saved(&[w.clone()]).remove(0);
        assert!(f.skip_edit(&w).is_none());
        w.structure = tagged("new");
        assert_eq!(f.skip_edit(&w), Some("different build structure"));
        w.build = Some(BuildHints {
            groups: 433,
            layout: "EE".into(),
            first_mark: "a".into(),
            library: false,
        });
        assert!(f.may_resume(&w));
        f.first_mark = Some("b".into());
        assert!(!f.may_resume(&w));
        f.first_mark = Some("a".into());
        assert!(f.may_resume(&w));
        f.groups = Some(405);
        assert_eq!(f.skip_edit(&w), Some("different build group counts"));
        f.groups = Some(433);
        f.layout = Some("ET".into());
        assert_eq!(f.skip_edit(&w), Some("different timeline features"));
        // A tab's size is structure to an UPDATE but may be copied by EDIT.
        f.layout = Some("EE".into());
        assert!(f.skip_edit(&w).is_none());
        f.structure = Some("older".into());
        f.layout = None;
        assert!(f.skip_edit(&w).is_none());
        f.groups = Some(405);
        assert_eq!(f.skip_edit(&w), Some("different build group counts"));
        f.structure = Some(w.structure.clone());
        assert_eq!(f.skip_edit(&w), Some("different build group counts"));
        f.sig_now = Some("2:manual".into());
        assert_eq!(f.skip_edit(&w), Some("edited in Fusion"));
        assert!(!f.may_resume(&w));
    }

    /// Another design `zeug`: the same generic identities (`parameters`, `assembly`,
    /// `member:b`) as [`base`], its own names and export stamp.
    fn zeug() -> Vec<Wanted> {
        base()
            .into_iter()
            .map(|mut w| {
                w.identity = w.identity.replacen("rig.", "zeug.", 1);
                w.name = format!("zeug {}", w.name);
                w.fp.push('z');
                w
            })
            .collect()
    }
    fn actions(p: &Plan) -> Vec<&'static str> {
        p.steps.iter().map(|s| s.action.label()).collect()
    }
    fn base() -> Vec<Wanted> {
        vec![
            params("p1"),
            part("name:a", "A-1", "fa", "sa"),
            part("member:b", "b", "fb", "sb"),
            asm("fx", "sx"),
        ]
    }

    #[test]
    fn an_unchanged_export_touches_nothing() {
        let w = base();
        let p = plan(&w, &saved(&w), false);
        assert_eq!(actions(&p), ["unchanged"; 4]);
        assert!(p.removed.is_empty() && p.refusals.is_empty());
        assert!(p.steps.iter().all(|s| s.rename.is_none()));
    }

    #[test]
    fn a_changed_part_is_rebuilt_and_the_assembly_updated() {
        let w0 = base();
        let mut w = w0.clone();
        w[1].fp = "fa2".into();
        w[1].structure = tagged("sa2");
        let p = plan(&w, &saved(&w0), false);
        assert_eq!(actions(&p), ["unchanged", "rebuild", "unchanged", "update"]);
        assert_eq!(
            p.steps[1].found,
            Some(1),
            "the same document, a new version"
        );
    }

    #[test]
    fn only_parameter_values_update_the_parameters_and_the_parts_that_read_them() {
        let w0 = base();
        let mut w = w0.clone();
        w[0].fp = "p2".into();
        w[1].fp = "fa2".into(); // reads the parameter: same structure
        w[3].fp = "fx2".into(); // poses moved: same structure
        let p = plan(&w, &saved(&w0), false);
        assert_eq!(actions(&p), ["update", "update", "unchanged", "update"]);
        // The parameters document already updated (an earlier run that stopped): the part is
        // still updated — its structure decides, the update's datum check confirms it.
        let mut f = saved(&w0);
        f[0].fp = Some("p2".into());
        assert_eq!(
            actions(&plan(&w, &f, false)),
            ["unchanged", "update", "unchanged", "update"]
        );
        // Its structure changed: rebuilt.
        let mut w2 = w0.clone();
        w2[1].fp = "fa2".into();
        w2[1].structure = tagged("sa2");
        assert_eq!(actions(&plan(&w2, &saved(&w0), false))[1], "rebuild");
    }

    // Value: protects=a document an older datum saved (its `structure` stamped by another
    // recipe: untagged) whose scripts changed is REBUILT (edited in place first) by the first push
    // of this datum, never only updated (an update's checks miss a hole moved inside a plate), and
    // one whose scripts did not change stays unchanged; a differing structure by this recipe is
    // still a rebuild; fails_when=an uncomparable structure is planned as an update (a change the
    // checks cannot see is stamped as done) or an unchanged document is rebuilt;
    // why_new=the structure recipe changed; seam=none; no_claim=what the rebuild does in Fusion.
    #[test]
    fn a_changed_document_stamped_by_an_older_recipe_is_rebuilt_an_unchanged_one_stays() {
        let w0 = base();
        // the folder as an older datum saved it: 16 hex digits, no recipe tag
        let mut old = saved(&w0);
        for (i, f) in old.iter_mut().enumerate() {
            f.structure = Some(format!("{i:016x}"));
        }
        let mut w = w0.clone();
        w[1].fp = "fa2".into();
        w[1].structure = tagged("sa2");
        w[3].fp = "fx2".into();
        w[3].structure = tagged("sx2");
        // its structure cannot be compared and an update's checks cannot see every change:
        // a changed document of an older recipe is rebuilt (edited in place first)
        let p = plan(&w, &old, false);
        assert_eq!(
            actions(&p),
            ["unchanged", "rebuild", "unchanged", "rebuild"]
        );
        assert!(p.steps[1].why.contains("older datum"), "{}", p.steps[1].why);
        assert!(p.steps[3].why.contains("older datum"), "{}", p.steps[3].why);
        // unchanged scripts stay unchanged, whatever recipe stamped the structure
        assert_eq!(actions(&plan(&w0, &old, false)), ["unchanged"; 4]);
        // stamped by THIS recipe, the other structures are rebuilt
        assert_eq!(
            actions(&plan(&w, &saved(&w0), false)),
            ["unchanged", "rebuild", "unchanged", "rebuild"]
        );
        // a structure of another tagged recipe, or none at all, is not compared either
        let mut f = saved(&w0);
        f[1].structure = Some("s3:0123456789abcdef".into());
        f[3].structure = None;
        assert_eq!(
            actions(&plan(&w, &f, false)),
            ["unchanged", "rebuild", "unchanged", "rebuild"]
        );
        assert_eq!(old[1].same_structure(&w[1].structure), None);
        assert_eq!(saved(&w)[1].same_structure(&w[1].structure), Some(true));
        assert_eq!(saved(&w0)[1].same_structure(&w[1].structure), Some(false));
    }

    // Value: protects=a part that lost its link to the parameters document is rebuilt whole by
    // the next push, whatever else changed: nothing (`unchanged` hid it), a value (an update
    // waits two minutes for one that never comes) or its geometry (an edit keeps the dead
    // derive); no_claim=Fusion.
    #[test]
    fn a_part_that_lost_its_link_to_the_parameters_is_rebuilt_whole() {
        let w = base();
        let part = w.iter().position(|w| w.kind == "part").unwrap();
        let mut f = saved(&w);
        f[part].lost = true;
        let mut value = w.clone();
        value[part].fp = "another".into();
        let mut geometry = value.clone();
        geometry[part].structure = tagged("another");
        for w in [w, value, geometry] {
            let p = plan(&w, &f, false);
            assert!(p.refusals.is_empty());
            let st = &p.steps[part];
            assert_eq!(st.action, Action::Rebuild);
            assert!(st.why.contains(LOST_LINK), "{}", st.why);
            assert_eq!(f[part].skip_edit(&w[part]), Some(LOST_LINK));
            assert!(!f[part].may_resume(&w[part]));
        }
        // somebody's edit is still not overwritten without --force
        f[part].sig_now = Some("2:manual".into());
        assert_eq!(plan(&base(), &f, false).refusals.len(), 1);
    }

    // Value: protects=a part without the stamp that every face was compared is never `unchanged`
    // and never only updated, and nothing of its timeline is kept unseen; the parameters document
    // and the assembly need no stamp; fails_when=the plan trusts `fp` or `structure` of such a part,
    // or a resumed rebuild keeps a prefix that holds the wrong face, whose marks are the right
    // ones; why_new=the stamp; seam=none; no_claim=what the comparison does (cli_fusion_push.rs)
    #[test]
    fn a_part_that_was_never_compared_is_held_against_a_new_build() {
        let w0 = base();
        let mut f = saved(&w0);
        f[1].parts = None;
        let p = plan(&w0, &f, false);
        assert_eq!(
            actions(&p),
            ["unchanged", "rebuild", "unchanged", "unchanged"]
        );
        assert_eq!(p.steps[1].why, NOT_COMPARED);
        assert_eq!(f[1].skip_edit(&w0[1]), None, "edited in place first");
        assert!(!f[1].may_resume(&w0[1]));
        assert!(f[2].may_resume(&w0[2]));
        // only a value changed: the update's checks would not see the face
        let mut w = w0.clone();
        w[1].fp = "fa2".into();
        w[2].fp = "fb2".into();
        assert_eq!(actions(&plan(&w, &f, false))[1..3], ["rebuild", "update"]);
        // built whole, but its check failed
        f[1].parts = Some(failed_check("fa"));
        assert!(f[1].failed_check() && !f[1].is_compared() && !f[2].failed_check());
        assert_eq!(actions(&plan(&w0, &f, false))[1], "rebuild");
        // somebody's edit is still not overwritten without --force
        f[1].sig_now = Some("2:manual".into());
        assert_eq!(plan(&w0, &f, false).refusals.len(), 1);
    }

    #[test]
    fn a_new_part_is_created_and_a_removed_one_reported() {
        let w0 = base();
        let mut w = w0.clone();
        w.remove(2);
        w.insert(2, part("member:c", "c", "fc", "sc"));
        w[3] = asm("fx2", "sx2"); // another part inserted: other assembly scripts
        let p = plan(&w, &saved(&w0), false);
        assert_eq!(actions(&p), ["unchanged", "unchanged", "new", "rebuild"]);
        assert_eq!(p.removed, [2], "b is reported, never deleted");
    }

    #[test]
    fn a_renamed_part_keeps_its_document() {
        let w0 = base();
        let mut w = w0.clone();
        w[1].name = "A-2".into();
        let p = plan(&w, &saved(&w0), false);
        assert_eq!(actions(&p), ["unchanged"; 4]);
        assert_eq!(p.steps[1].rename.as_deref(), Some("A-2"));
        assert_eq!(p.steps[1].found, Some(1));
    }

    #[test]
    fn an_assembly_behind_its_parts_latest_versions_is_updated() {
        let w = base();
        let mut f = saved(&w);
        f[3].outdated = true;
        assert_eq!(
            actions(&plan(&w, &f, false)),
            ["unchanged", "unchanged", "unchanged", "update"]
        );
    }

    #[test]
    fn a_hand_edited_document_is_refused_unless_forced() {
        let w = base();
        let mut f = saved(&w);
        f[2].sig_now = Some("2:other".into());
        let p = plan(&w, &f, false);
        assert_eq!(p.refusals.len(), 1, "{:?}", p.refusals);
        assert!(p.refusals[0].contains("`b` was edited in Fusion"));
        let p = plan(&w, &f, true);
        assert!(p.refusals.is_empty());
        assert_eq!(
            actions(&p),
            ["unchanged", "unchanged", "rebuild", "unchanged"]
        );
        // A signature by an earlier recipe is not compared.
        f[2].sig = Some("0123abcd".into());
        assert!(plan(&w, &f, false).refusals.is_empty());
    }

    #[test]
    fn an_older_exports_documents_are_adopted_by_component_name() {
        let w = base();
        let legacy = |id: &str, name: &str, export: Option<&str>, parameters: bool| Found {
            id: id.into(),
            name: name.into(),
            version: 3,
            export: export.map(str::to_string),
            parameters: parameters.then(|| "rig.fusion (assembly) 0".to_string()),
            ..Found::default()
        };
        let f = vec![
            legacy(
                "1",
                "a-1",
                Some("rig.a-1.fusion (component #0 a-1) 77"),
                false,
            ),
            legacy("2", "b", Some("rig.b.fusion (component #1 b) 77"), false),
            legacy("3", "rig parameters", None, true),
            legacy("4", "rig", Some("rig.fusion (assembly) 77"), false),
            legacy("5", "probe Outside", None, false),
        ];
        let p = plan(&w, &f, false);
        assert_eq!(actions(&p), ["update"; 4]);
        assert_eq!(
            p.steps.iter().map(|s| s.found).collect::<Vec<_>>(),
            [Some(2), Some(0), Some(1), Some(3)]
        );
        assert_eq!(
            p.steps[1].rename.as_deref(),
            Some("A-1"),
            "the named part's new name"
        );
        assert!(
            p.removed.is_empty(),
            "the outside document is no datum document"
        );
    }

    #[test]
    fn a_foreign_document_with_a_wanted_name_is_refused() {
        let w = base();
        let mut f = saved(&w);
        f.remove(2);
        f.push(Found {
            id: "x".into(),
            name: "b".into(),
            ..Found::default()
        });
        let p = plan(&w, &f, false);
        assert!(p.foreign);
        assert!(p.refusals[0].starts_with("name taken"));
    }

    #[test]
    fn an_export_stamp_names_its_export() {
        assert_eq!(
            export_root("rig.fusion (assembly) 0123"),
            Some(("rig", "fusion"))
        );
        assert_eq!(
            export_root("rig.3-A.fusion (component #2 3-A) 0123"),
            Some(("rig", "fusion"))
        );
        assert_eq!(export_root("x"), None);
        assert_eq!(export_root("a.b.c.d (assembly) 1"), None);
    }

    #[test]
    fn a_flat_push_of_another_design_takes_none_of_the_folders_documents() {
        // The folder holds design `zeug`'s export (pushed flat: no scope). Pushing `rig` into
        // it: its `parameters`, `assembly`, `member:b` (and even an equal `name:a`) are
        // `zeug`'s, never `rig`'s — every document new, nothing of `zeug` renamed, rebuilt or
        // reported.
        let w = base();
        let f = saved(&zeug());
        let p = plan(&w, &f, false);
        assert_eq!(actions(&p), ["new"; 4]);
        assert!(p.steps.iter().all(|s| s.found.is_none()));
        assert!(p.refusals.is_empty(), "{:?}", p.refusals);
        assert!(
            p.removed.is_empty(),
            "another export's documents are not reported"
        );
        assert_eq!(p.owner, [Owner::Theirs; 4]);
        // --force adopts no other export's document either.
        assert_eq!(actions(&plan(&w, &f, true)), ["new"; 4]);
        // A wanted name that IS one of `zeug`'s documents: refused (E0929), no takeover.
        let mut w2 = base();
        w2[3].name = "zeug rig".into();
        let p = plan(&w2, &f, false);
        assert!(!p.foreign);
        assert_eq!(p.refusals.len(), 1, "{:?}", p.refusals);
        assert!(
            p.refusals[0].contains(
                "`zeug rig` is the name of a document of another datum export (`zeug.fusion`"
            ),
            "{:?}",
            p.refusals
        );
    }

    #[test]
    fn a_datum_document_without_an_export_stamp_is_adopted_only_with_force() {
        let w = base();
        let mut f = saved(&w);
        for f in &mut f {
            f.export = None;
            f.parameters = None;
        }
        // Without --force: never matched, refused once per document.
        let p = plan(&w, &f, false);
        assert_eq!(p.owner, [Owner::Unproven; 4]);
        assert_eq!(p.refusals.len(), 4, "{:?}", p.refusals);
        assert!(p.refusals[3]
            .contains("`rig` carries the datum identity `assembly` but no export stamp"));
        assert!(p.refusals[3].contains("pass --force"));
        assert!(p.steps.iter().all(|s| s.found.is_none()));
        // With --force: adopted (here: unchanged).
        let p = plan(&w, &f, true);
        assert!(p.refusals.is_empty(), "{:?}", p.refusals);
        assert_eq!(actions(&p), ["unchanged"; 4]);
        assert_eq!(p.steps[3].found, Some(3));
    }

    #[test]
    fn a_manifest_line_parses() {
        let l = "// DATUM-DOC {\"kind\":\"assembly\",\"key\":\"assembly\",\"name\":\"\",\"identity\":\"x\",\"fp\":\"1\",\"structure\":\"2\",\"counts\":[1,2,3]}";
        let w = Wanted::parse(l).unwrap();
        assert_eq!(w.counts, Some([1, 2, 3]));
        assert_eq!(w.kind, "assembly");
        assert!(Wanted::parse("// datum export x 1").is_none());
    }

    // --- the folder tree (FUSION.md §15) ---

    /// A wanted document with its rule folder.
    fn at(mut w: Wanted, folder: &str) -> Wanted {
        w.folder = Some(folder.to_string());
        w
    }

    fn header() -> TreeHeader {
        TreeHeader {
            scope: "name:sys".into(),
            subsystem: "V".into(),
            retired: Some("Verworfen".into()),
            collapse: true,
            discarded: Vec::new(),
        }
    }

    /// The tree with `docs` (each: a document of scope `S` as datum saved `w`, in `folder`) and
    /// `folders` (path, id); `ledger` the ids datum made.
    fn tree(folders: &[(&str, &str)], ledger: &[&str]) -> TreeState {
        let mut fs = vec![TreeFolder {
            id: "root".into(),
            path: String::new(),
        }];
        fs.extend(folders.iter().map(|(p, id)| TreeFolder {
            id: id.to_string(),
            path: p.to_string(),
        }));
        TreeState {
            folders: fs,
            others: Vec::new(),
            ledger: ledger.iter().map(|s| s.to_string()).collect(),
        }
    }

    /// The documents as datum saved `w` into `folders` (the final folder of each), scope `name:sys`.
    fn saved_in(w: &[Wanted], folders: &[&str]) -> Vec<Found> {
        let mut f = saved(w);
        for ((f, w), p) in f.iter_mut().zip(w).zip(folders) {
            f.folder = p.to_string();
            f.rule = w.folder.clone();
            f.scope = Some("name:sys".into());
        }
        f
    }

    fn plan_both(w: &[Wanted], f: &[Found], st: &TreeState) -> (Plan, TreePlan) {
        let h = header();
        let p = plan_scoped(w, f, false, Some(&h.scope));
        let t = plan_tree(w, f, &p, &h, st);
        (p, t)
    }

    fn moves(t: &TreePlan, f: &[Found]) -> Vec<String> {
        t.moves
            .iter()
            .map(|m| format!("{}: {} -> {}", f[m.found].name, m.from, m.to))
            .collect()
    }

    /// The system: three Rang-3 parts, the Rang-1 assembly, no parameters document.
    fn system() -> Vec<Wanted> {
        vec![
            at(part("name:a", "3-A", "fa", "sa"), "Komponenten/V"),
            at(part("name:b", "3-B", "fb", "sb"), "Komponenten/V"),
            at(part("name:c", "3-C", "fc", "sc"), "Komponenten/V"),
            at(asm("fx", "sx"), "Subsysteme/V"),
        ]
    }

    #[test]
    fn a_first_push_makes_only_the_folders_a_document_goes_into() {
        let w = system();
        let (p, t) = plan_both(&w, &[], &tree(&[], &[]));
        assert_eq!(actions(&p), ["new"; 4]);
        // The assembly alone in `Subsysteme/V`: it goes into `Subsysteme` itself; `Systeme`,
        // `Verworfen`, `Referenzsysteme` are never made — nothing goes there.
        assert_eq!(
            t.target,
            [
                "Komponenten/V",
                "Komponenten/V",
                "Komponenten/V",
                "Subsysteme"
            ]
        );
        assert_eq!(t.create, ["Komponenten", "Subsysteme", "Komponenten/V"]);
        assert!(t.moves.is_empty() && t.remove.is_empty() && t.missing.is_empty());
        // With a parameters document beside it, `Subsysteme/V` holds two: made.
        let mut w2 = vec![at(params("p1"), "Subsysteme/V")];
        w2.extend(system());
        let (_, t) = plan_both(&w2, &[], &tree(&[], &[]));
        assert_eq!(t.target[0], "Subsysteme/V");
        assert_eq!(t.target[4], "Subsysteme/V");
        // Fixed folders (collapse = false): every rule folder as it is.
        let mut h = header();
        h.collapse = false;
        let p = plan_scoped(&w, &[], false, Some(&h.scope));
        let t = plan_tree(&w, &[], &p, &h, &tree(&[], &[]));
        assert_eq!(t.target[3], "Subsysteme/V");
        assert_eq!(
            t.create,
            ["Komponenten", "Subsysteme", "Komponenten/V", "Subsysteme/V"]
        );
    }

    #[test]
    fn rename_rang_change_and_retire_move_documents_and_folders_follow() {
        let w0 = system();
        let st = tree(
            &[
                ("Komponenten", "k"),
                ("Subsysteme", "s"),
                ("Komponenten/V", "kv"),
            ],
            &["k", "s", "kv"],
        );
        let f = saved_in(
            &w0,
            &[
                "Komponenten/V",
                "Komponenten/V",
                "Komponenten/V",
                "Subsysteme",
            ],
        );
        // Unchanged: nothing moves, nothing is made or removed.
        let (_, t) = plan_both(&w0, &f, &st);
        assert!(
            t.moves.is_empty() && t.create.is_empty() && t.remove.is_empty(),
            "{t:?}"
        );
        // `3-A` renamed (same Rang: stays), `3-B` → `2-B` (Rang 2: Subsysteme/V — beside the
        // assembly, so `Subsysteme/V` grows to two: made, the assembly moved in), `3-C` gone
        // from the design and its name retired → `Verworfen`.
        let mut w = system();
        w[0].name = "3-A2".into();
        w[1] = at(part("name:b", "2-B", "fb2", "sb"), "Subsysteme/V");
        w.remove(2);
        let mut h = header();
        h.discarded = vec![("3-C".into(), "name:c".into())];
        let p = plan_scoped(&w, &f, false, Some(&h.scope));
        assert_eq!(p.steps[0].rename.as_deref(), Some("3-A2"));
        let t = plan_tree(&w, &f, &p, &h, &st);
        // `Komponenten/V` keeps only `3-A2`: it shrinks to one — `3-A2` goes up into
        // `Komponenten` and the folder datum made is removed.
        assert_eq!(
            moves(&t, &f),
            [
                "3-A: Komponenten/V -> Komponenten",
                "3-B: Komponenten/V -> Subsysteme/V",
                "rig: Subsysteme -> Subsysteme/V",
                "3-C: Komponenten/V -> Verworfen",
            ]
        );
        assert_eq!(t.moves[0].why, "alone in `Komponenten/V`: into its parent");
        assert_eq!(
            t.moves[2].why,
            "`Subsysteme/V` holds more than one document now"
        );
        assert_eq!(t.moves[3].why, "its name is retired");
        assert_eq!(t.retired, [2], "no note that `3-C` left the export");
        assert_eq!(t.create, ["Verworfen", "Subsysteme/V"]);
        assert_eq!(
            t.remove,
            [TreeFolder {
                id: "kv".into(),
                path: "Komponenten/V".into()
            }]
        );
        // Deterministic: the same inputs, the same plan.
        assert_eq!(t, plan_tree(&w, &f, &p, &h, &st));
    }

    #[test]
    fn what_datum_did_not_make_stays_and_keeps_its_folder() {
        let w0 = system();
        let mut f = saved_in(
            &w0,
            &[
                "Komponenten/V",
                "Komponenten/V",
                "Komponenten/V",
                "Subsysteme",
            ],
        );
        // Someone's document in `Komponenten/V` and a drawing in `Subsysteme/V2`.
        f.push(Found {
            id: "x".into(),
            name: "Fremdteil".into(),
            folder: "Komponenten/V".into(),
            ..Found::default()
        });
        let mut st = tree(
            &[
                ("Komponenten", "k"),
                ("Subsysteme", "s"),
                ("Komponenten/V", "kv"),
                ("Subsysteme/V2", "sv2"),
                ("Leer", "leer"),
            ],
            &["k", "s", "kv", "sv2"],
        );
        st.others.push(("Zeichnung".into(), "Subsysteme/V2".into()));
        // Two of three parts gone and retired: `3-A` and the foreign document still make two
        // in `Komponenten/V` — no collapse; the foreign one never moves.
        let mut w = system();
        w.remove(1);
        w.remove(1);
        let mut h = header();
        h.discarded = vec![
            ("3-B".into(), "name:b".into()),
            ("3-C".into(), "name:c".into()),
        ];
        let p = plan_scoped(&w, &f, false, Some(&h.scope));
        let t = plan_tree(&w, &f, &p, &h, &st);
        assert_eq!(
            moves(&t, &f),
            [
                "3-B: Komponenten/V -> Verworfen",
                "3-C: Komponenten/V -> Verworfen"
            ]
        );
        assert!(
            t.remove.is_empty(),
            "a folder with a drawing, a folder datum did not make: kept ({:?})",
            t.remove
        );
        // Without a retired folder, a retired document stays where it is.
        h.retired = None;
        let t = plan_tree(&w, &f, &p, &h, &st);
        assert!(t.moves.is_empty(), "{:?}", moves(&t, &f));
    }

    #[test]
    fn another_exports_documents_count_and_their_names_are_taken() {
        // The tree holds the system (scope `name:sys`); the GROUP export (scope `name:grp`)
        // adds its assembly to `Subsysteme/V` — beside the system's (alone in `Subsysteme`
        // until now): `Subsysteme/V` grows to two, both go in.
        let sys = system();
        let f = saved_in(
            &sys,
            &[
                "Komponenten/V",
                "Komponenten/V",
                "Komponenten/V",
                "Subsysteme",
            ],
        );
        let st = tree(
            &[
                ("Komponenten", "k"),
                ("Subsysteme", "s"),
                ("Komponenten/V", "kv"),
            ],
            &["k", "s", "kv"],
        );
        let mut grp_asm = at(asm("gx", "gs"), "Subsysteme/V");
        grp_asm.name = "grp".into();
        let grp = vec![
            at(part("name:d", "3-D", "fd", "sd"), "Komponenten/V"),
            grp_asm,
        ];
        let mut h = header();
        h.scope = "name:grp".into();
        let p = plan_scoped(&grp, &f, false, Some(&h.scope));
        assert_eq!(
            actions(&p),
            ["new", "new"],
            "the system's `assembly` is not the group's"
        );
        assert!(
            p.removed.is_empty(),
            "another export's documents are not reported"
        );
        let t = plan_tree(&grp, &f, &p, &h, &st);
        assert_eq!(t.target, ["Komponenten/V", "Subsysteme/V"]);
        assert_eq!(moves(&t, &f), ["rig: Subsysteme -> Subsysteme/V"]);
        // A new part named like another export's document: refused.
        let clash = vec![at(part("name:z", "3-A", "fz", "sz"), "Komponenten/V")];
        let p = plan_scoped(&clash, &f, false, Some(&h.scope));
        assert!(
            p.refusals[0].contains("another datum export in the tree"),
            "{:?}",
            p.refusals
        );
    }

    // Value: protects=a push never moves another export's RETIRED document out of the
    // retired folder; fails_when=its stamped rule folder (the one it had before its own export
    // retired it — a move makes no new version) sends it back (`3-BS-A-2003_Bein: Verworfen →
    // Komponenten/Verschalung` in the Zentrifuge's MSUP dry run, 2026-12-17); why_new=a team
    // tree holds several exports; seam=plan_tree; no_claim=the Fusion move itself
    #[test]
    fn another_exports_retired_document_stays_in_the_retired_folder() {
        let sys = system();
        let f = saved_in(
            &sys,
            &["Komponenten/V", "Komponenten/V", "Verworfen", "Subsysteme"],
        );
        let st = tree(
            &[
                ("Komponenten", "k"),
                ("Subsysteme", "s"),
                ("Komponenten/V", "kv"),
                ("Verworfen", "x"),
            ],
            &["k", "s", "kv", "x"],
        );
        let grp = vec![at(part("name:d", "3-D", "fd", "sd"), "Komponenten/G")];
        let mut h = header();
        h.scope = "name:grp".into();
        h.subsystem = "G".into();
        let p = plan_scoped(&grp, &f, false, Some(&h.scope));
        let t = plan_tree(&grp, &f, &p, &h, &st);
        assert!(t.moves.is_empty(), "{:?}", moves(&t, &f));
        assert!(t.retired.is_empty());
        // The system's own push still brings a document it holds again back by its rule.
        let p = plan_scoped(&sys, &f, false, Some("name:sys"));
        let t = plan_tree(&sys, &f, &p, &header(), &st);
        assert_eq!(moves(&t, &f), ["3-C: Verworfen -> Komponenten/V"]);
    }

    #[test]
    fn a_tree_push_beside_a_flat_export_leaves_it_untouched() {
        // `--tree /` of the system over a project that holds design `zeug`, pushed flat (no
        // scope, no rule folder) into `Alt`: its `parameters` and `assembly` are not the
        // system's — every document of the system new, `zeug`'s neither matched, moved nor
        // reported.
        let mut fx = saved(&zeug());
        for f in &mut fx {
            f.folder = "Alt".into();
        }
        let st = tree(&[("Alt", "alt")], &[]);
        let mut w = vec![at(params("p1"), "Subsysteme/V")];
        w.extend(system());
        let (p, t) = plan_both(&w, &fx, &st);
        assert_eq!(actions(&p), ["new"; 5]);
        assert!(p.refusals.is_empty(), "{:?}", p.refusals);
        assert!(p.removed.is_empty());
        assert_eq!(p.owner, [Owner::Theirs; 4]);
        assert!(t.moves.is_empty(), "{:?}", moves(&t, &fx));
        assert!(t.retired.is_empty());
        // Not even when this export's registry retired a name `zeug` uses.
        let mut h = header();
        h.discarded = vec![
            ("zeug b".into(), "member:b".into()),
            ("zeug A-1".into(), "name:a".into()),
        ];
        let t = plan_tree(&w, &fx, &p, &h, &st);
        assert!(t.moves.is_empty(), "{:?}", moves(&t, &fx));
        // The system's own documents of an earlier tree push are still found by their scope,
        // even with another export stamp (the design's model renamed since).
        let mut fs = saved_in(
            &system(),
            &[
                "Komponenten/V",
                "Komponenten/V",
                "Komponenten/V",
                "Subsysteme",
            ],
        );
        for f in &mut fs {
            f.export = f.export.as_ref().map(|e| e.replacen("rig.", "alt.", 1));
        }
        let (p, _) = plan_both(&system(), &fs, &st);
        assert_eq!(actions(&p), ["unchanged"; 4]);
    }

    #[test]
    fn no_folder_and_an_ambiguous_folder_are_reported() {
        let mut w = system();
        w[1].folder = None;
        w[1].folder_error = Some("`3-B`: no [[tree.rule]] places `3-B`".into());
        let st = tree(&[("Komponenten", "k1"), ("Komponenten", "k2")], &[]);
        let (_, t) = plan_both(&w, &[], &st);
        assert_eq!(t.missing, ["`3-B`: no [[tree.rule]] places `3-B`"]);
        assert!(
            t.conflicts[0].contains("2 folders `Komponenten`"),
            "{:?}",
            t.conflicts
        );
    }

    #[test]
    fn a_tree_line_parses() {
        let h = TreeHeader::parse(
            "// DATUM-TREE {\"scope\":\"name:a.datum:m:g\",\"subsystem\":\"V\",\"retired\":\"Verworfen\",\"collapse\":false,\"discarded\":[[\"3-C\",\"name:c\"]]}",
        )
        .unwrap();
        assert_eq!(h.retired.as_deref(), Some("Verworfen"));
        assert!(!h.collapse);
        assert_eq!(h.discarded, [("3-C".to_string(), "name:c".to_string())]);
        assert!(TreeHeader::parse("// DATUM-DOC {}").is_none());
    }
}
