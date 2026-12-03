//! The PLAN of an incremental `datum fusion-push` (docs/targets/FUSION.md §14): which document
//! of an existing folder gets which action, from the export's manifests (`// DATUM-DOC {json}`,
//! `datum_param::targets::fusion::sync`) and what the folder holds (each document's datum
//! attributes, read in Fusion). Pure and deterministic: the inputs in, the actions out, in the
//! export's document order.

use std::collections::BTreeMap;

use serde_json::Value;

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
    /// The assembly's insert / joints / check script counts.
    pub counts: Option<[usize; 3]>,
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
            counts,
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
    /// The signature of its timeline / parameters when datum saved it, and now.
    pub sig: Option<String>,
    pub sig_now: Option<String>,
    /// The assembly: the hash of the part and parameter fingerprints it was saved with.
    pub parts: Option<String>,
    /// `datum` / `export` (an older export's identity) and `datum` / `parameters`.
    pub export: Option<String>,
    pub parameters: Option<String>,
    /// A document it references has a newer version than the one it uses.
    pub outdated: bool,
}

impl Found {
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
        let recipe = |s: &str| s.split_once(':').map(|(v, _)| v.to_string());
        matches!((&self.sig, &self.sig_now), (Some(a), Some(b))
            if recipe(a).is_some() && recipe(a) == recipe(b) && a != b)
    }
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

/// Plan the push of `wanted` (their final names set) into a folder holding `found`. `force`:
/// a document edited by hand is rebuilt instead of refused.
pub fn plan(wanted: &[Wanted], found: &[Found], force: bool) -> Plan {
    let mut out = Plan::default();
    let mut taken: Vec<bool> = vec![false; found.len()];
    // By key first (every key once — a key on two documents is refused).
    let mut by_key: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (i, f) in found.iter().enumerate() {
        if let Some(k) = &f.key {
            by_key.entry(k.as_str()).or_default().push(i);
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
            // A new document: its name must be free.
            if let Some(f) = found
                .iter()
                .enumerate()
                .find(|(i, f)| !taken[*i] && f.name == w.name)
            {
                if f.1.is_datum() {
                    out.refusals.push(format!(
                        "`{}` is the name of a datum document of another part ({}) — rename it in \
                         Fusion (or retire that part's name)",
                        w.name,
                        f.1.key.as_deref().unwrap_or("an older export")
                    ));
                } else {
                    out.foreign = true;
                    out.refusals.push(format!(
                        "name taken: the target folder already holds a document not made by \
                         datum: `{}` — datum never saves over a document it did not make; rename \
                         or move it in Fusion (or push into another folder)",
                        w.name
                    ));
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
            } else if f.structure.as_deref() == Some(w.structure.as_str()) {
                (
                    Action::Update,
                    "same structure: references updated, poses checked".to_string(),
                )
            } else {
                (
                    Action::Rebuild,
                    "its occurrences or joints changed".to_string(),
                )
            }
        } else if f.fp.as_deref() == Some(w.fp.as_str()) {
            (Action::Unchanged, "same scripts".to_string())
        } else if w.kind == "parameters" {
            (Action::Update, "parameter values changed".to_string())
        } else if f.structure.as_deref() == Some(w.structure.as_str()) {
            (
                Action::Update,
                "only values changed (parameters it reads)".to_string(),
            )
        } else {
            (Action::Rebuild, "its geometry changed".to_string())
        };
        out.steps.push(Step {
            wanted: wi,
            found: Some(fi),
            action,
            rename,
            why,
        });
    }
    for (i, f) in found.iter().enumerate() {
        if !taken[i] && f.is_datum() {
            out.removed.push(i);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn part(key: &str, name: &str, fp: &str, st: &str) -> Wanted {
        Wanted {
            kind: "part".into(),
            key: key.into(),
            name: name.into(),
            legacy: Some(name.to_lowercase()),
            identity: String::new(),
            fp: fp.into(),
            structure: st.into(),
            counts: None,
        }
    }
    fn params(fp: &str) -> Wanted {
        Wanted {
            kind: "parameters".into(),
            key: "parameters".into(),
            name: "rig parameters".into(),
            legacy: None,
            identity: String::new(),
            fp: fp.into(),
            structure: "s".into(),
            counts: None,
        }
    }
    fn asm(fp: &str, st: &str) -> Wanted {
        Wanted {
            kind: "assembly".into(),
            key: "assembly".into(),
            name: "rig".into(),
            legacy: None,
            identity: String::new(),
            fp: fp.into(),
            structure: st.into(),
            counts: Some([1, 1, 1]),
        }
    }
    /// The folder as datum saved `w`.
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
                parts: (w.kind == "assembly").then(|| hash.clone()),
                export: Some("x".into()),
                parameters: None,
                outdated: false,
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
        w[1].structure = "sa2".into();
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
        w2[1].structure = "sa2".into();
        assert_eq!(actions(&plan(&w2, &saved(&w0), false))[1], "rebuild");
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
    fn a_manifest_line_parses() {
        let l = "// DATUM-DOC {\"kind\":\"assembly\",\"key\":\"assembly\",\"name\":\"\",\"identity\":\"x\",\"fp\":\"1\",\"structure\":\"2\",\"counts\":[1,2,3]}";
        let w = Wanted::parse(l).unwrap();
        assert_eq!(w.counts, Some([1, 2, 3]));
        assert_eq!(w.kind, "assembly");
        assert!(Wanted::parse("// datum export x 1").is_none());
    }
}
