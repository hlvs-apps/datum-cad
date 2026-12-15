//! How the agent points at things: by name, by source line, by an id from an earlier
//! answer. Ids carry the build they come from (`face:12@3`), because the numbers shift with
//! every build and an old one must not silently mean another face.

use std::collections::BTreeMap;

use datum_view_proto::{NodeRole, Scene, Target};

use super::args::{parse_point, TargetArg};
use super::text;
use crate::serve::{self, Id, IdKind};

/// What a word stands for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Resolved {
    pub target: Target,
    /// The build an id comes from; `None` for a point.
    pub generation: Option<u64>,
}

pub fn face_id(face: u32, generation: u64) -> String {
    format!("face:{face}@{generation}")
}

pub fn edge_id(edge: u32, generation: u64) -> String {
    format!("edge:{edge}@{generation}")
}

pub fn node_id(node: u32, generation: u64) -> String {
    format!("node:{node}@{generation}")
}

/// Find what `arg` means in `scene`, or say why it means nothing (or too much).
pub fn resolve(scene: &Scene, arg: &TargetArg) -> Result<Resolved, String> {
    let word = match arg {
        TargetArg::Point(at) => return point(*at),
        TargetArg::Named(word) => word.trim(),
    };
    if let Some(at) = parse_point(word) {
        return point(at);
    }
    if let Some(id) = parse_id(word) {
        return id;
    }
    let found = find(scene, word);
    match found[..] {
        [] => Err(format!(
            "`{word}` is not in build {}. {}",
            scene.generation,
            hint(scene, word)
        )),
        [node] => Ok(Resolved {
            target: Target::Node { node },
            generation: Some(scene.generation),
        }),
        _ => {
            const LISTED: usize = 12;
            let mut lines: Vec<String> = found
                .iter()
                .take(LISTED)
                .map(|n| format!("  {}", text::node_line(scene, *n)))
                .collect();
            if found.len() > LISTED {
                lines.push(format!("  … and {} more", found.len() - LISTED));
            }
            Err(format!(
                "`{word}` stands for {} things in build {}. Name the one you mean by its id:\n{}",
                found.len(),
                scene.generation,
                lines.join("\n")
            ))
        }
    }
}

fn point(at: [f64; 3]) -> Result<Resolved, String> {
    if at.iter().all(|x| x.is_finite()) {
        Ok(Resolved {
            target: Target::Point { at },
            generation: None,
        })
    } else {
        Err("the point must be three finite numbers in mm".to_string())
    }
}

/// `face:12@3`; `None` when `word` does not look like an id at all.
fn parse_id(word: &str) -> Option<Result<Resolved, String>> {
    let id = Id::parse(word)?;
    if id.generation.is_none() {
        return Some(Err(without_build(word)));
    }
    let target = match id.kind {
        IdKind::Face => Target::Face { face: id.number },
        IdKind::Edge => Target::Edge { edge: id.number },
        IdKind::Node => Target::Node { node: id.number },
    };
    Some(Ok(Resolved {
        target,
        generation: id.generation,
    }))
}

fn without_build(id: &str) -> String {
    let bare = id.split('@').next().unwrap_or(id);
    format!(
        "`{id}` lacks the build it comes from: write it as the answer gave it, like {bare}@3. The \
         numbers change with every build"
    )
}

/// An id of another build than the one on screen.
pub fn stale_id(built: u64, current: u64) -> String {
    format!(
        "that id is from build {built}, the scene is now build {current}, and ids change with \
         every build. Get a new one with lookup, or use a name or a source line"
    )
}

/// An id of this build that stands for nothing.
pub fn no_such_id(scene: &Scene, id: Id) -> Option<String> {
    let (what, count) = match id.kind {
        IdKind::Face => ("face", scene.faces.len()),
        IdKind::Edge => ("edge", scene.edges.len()),
        IdKind::Node => ("node", scene.nodes.len()),
    };
    (id.number as usize >= count).then(|| {
        format!(
            "there is no {what} {} in build {}, which has {count}. Take ids from an answer",
            id.number, scene.generation
        )
    })
}

/// What a layout does for `word`: an id says nothing by itself, and one of a face means more
/// than the face.
pub fn shown(scene: &Scene, word: &str) -> String {
    let Some(id) = Id::parse(word) else {
        return word.to_string();
    };
    let names: Vec<&str> = find(scene, word)
        .into_iter()
        .filter_map(|n| scene.nodes.get(n as usize))
        .map(|n| n.name.as_str())
        .collect();
    match id.kind {
        IdKind::Node => format!("{word} ({})", names.join(", ")),
        _ => format!("{word} (the whole of {})", names.join(", ")),
    }
}

/// The nodes `word` names, by the same rule as in a layout.
pub fn find(scene: &Scene, word: &str) -> Vec<u32> {
    serve::select(without_column(word), scene)
}

/// `plate.datum:42:7` as `plate.datum:42`: a step is named by its line, and diagnostics print
/// the column too.
pub fn without_column(word: &str) -> &str {
    match word.rsplit_once(':') {
        Some((line, column)) if column.parse::<u32>().is_ok() && split_line(line).is_some() => line,
        _ => word,
    }
}

/// `plate.datum:42`.
fn split_line(word: &str) -> Option<(&str, u32)> {
    let (file, line) = word.rsplit_once(':')?;
    Some((
        file.ends_with(".datum").then_some(file)?,
        line.parse().ok()?,
    ))
}

/// The scene names files from the design's folder; the agent may say more or less of the path.
fn same_file(a: &str, b: &str) -> bool {
    let parts = |p: &str| -> Vec<String> {
        p.split(['/', '\\'])
            .filter(|s| !s.is_empty() && *s != ".")
            .map(String::from)
            .collect()
    };
    let (a, b) = (parts(a), parts(b));
    !a.is_empty() && !b.is_empty() && (a.ends_with(&b) || b.ends_with(&a))
}

/// The existing names closest to one that does not exist.
pub fn closest(scene: &Scene, word: &str) -> Vec<String> {
    const SHOWN: usize = 4;
    if let Some((file, line)) = split_line(without_column(word)) {
        let mut lines: BTreeMap<u32, String> = BTreeMap::new();
        for s in scene.nodes.iter().filter_map(|n| n.source.as_ref()) {
            if same_file(&s.file, file) {
                lines.insert(s.line, format!("{}:{}", s.file, s.line));
            }
        }
        let mut lines: Vec<(u32, String)> = lines.into_iter().collect();
        lines.sort_by_key(|(at, _)| at.abs_diff(line));
        return lines.into_iter().take(SHOWN).map(|(_, s)| s).collect();
    }
    let wanted = word.to_lowercase();
    // By distance, then parts before steps, then by name: the same order every time.
    let mut ranked: BTreeMap<(u32, bool, String), ()> = BTreeMap::new();
    for n in &scene.nodes {
        let name = n.name.to_lowercase();
        let alike = strsim::normalized_damerau_levenshtein(&wanted, &name);
        let contained = !wanted.is_empty() && (name.contains(&wanted) || wanted.contains(&name));
        if alike >= 0.5 || contained {
            let distance = (1000.0 * (1.0 - if contained { alike.max(0.7) } else { alike })) as u32;
            ranked.insert((distance, n.role == NodeRole::Feature, n.name.clone()), ());
        }
    }
    let mut names: Vec<String> = Vec::new();
    for (_, _, name) in ranked.into_keys() {
        if !names.contains(&name) {
            names.push(name);
        }
    }
    names.truncate(SHOWN);
    names
}

/// What to try instead of a name that does not exist, or an id a layout cannot use.
pub fn hint(scene: &Scene, word: &str) -> String {
    if let Some(id) = Id::parse(word) {
        return match id.generation {
            None => without_build(word),
            Some(built) if built != scene.generation => stale_id(built, scene.generation),
            Some(_) => no_such_id(scene, id).unwrap_or_else(|| {
                "an edge belongs to the faces beside it: name one of those, or a step".to_string()
            }),
        };
    }
    let near = closest(scene, word);
    if !near.is_empty() {
        return format!("Closest: {}", near.join(", "));
    }
    let mut parts: Vec<&str> = Vec::new();
    for n in scene.nodes.iter().filter(|n| n.role == NodeRole::Part) {
        if !parts.contains(&n.name.as_str()) {
            parts.push(&n.name);
        }
    }
    if parts.is_empty() {
        return "The scene has no parts".to_string();
    }
    const SHOWN: usize = 20;
    let more = match parts.len().saturating_sub(SHOWN) {
        0 => String::new(),
        n => format!(" and {n} more"),
    };
    parts.truncate(SHOWN);
    format!("The parts are: {}{more}", parts.join(", "))
}

/// The parts that are in none of `only`, and the names in `only` that do not exist. A group
/// keeps the parts in it, and a part stays whole when one of its steps is named.
pub fn others(scene: &Scene, only: &[String]) -> (Vec<u32>, Vec<String>) {
    let mut kept: Vec<u32> = Vec::new();
    let mut unknown = Vec::new();
    for word in only {
        let found = find(scene, word);
        if found.is_empty() {
            unknown.push(word.clone());
        }
        kept.extend(found);
    }
    let gone = (0u32..)
        .zip(&scene.nodes)
        .filter(|(_, n)| n.role == NodeRole::Part)
        .map(|(i, _)| i)
        .filter(|i| {
            !kept
                .iter()
                .any(|k| scene.is_below(*i, *k) || scene.is_below(*k, *i))
        })
        .collect();
    (gone, unknown)
}

/// The names that stand for `parts`. A name stands for every copy of a part, so one that some
/// other part has too is replaced by the id.
pub fn names_of(scene: &Scene, parts: &[u32]) -> Vec<String> {
    let mut names: Vec<String> = Vec::new();
    for part in parts {
        let name = &scene.nodes[*part as usize].name;
        let shared = (0u32..)
            .zip(&scene.nodes)
            .any(|(i, n)| n.role == NodeRole::Part && n.name == *name && !parts.contains(&i));
        if shared {
            names.push(node_id(*part, scene.generation));
        } else if !names.contains(name) {
            names.push(name.clone());
        }
    }
    names
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::sample;

    fn word(w: &str) -> TargetArg {
        TargetArg::Named(w.to_string())
    }

    #[test]
    fn a_part_wins_over_a_step_of_the_same_name() {
        let scene = sample::scene();
        // Node 1 is the part `plate`, node 2 the step `plate` in it.
        assert_eq!(find(&scene, "plate"), [1]);
    }

    #[test]
    fn a_line_names_what_it_makes_however_much_of_the_path_is_given() {
        let scene = sample::scene();
        for file in ["plate.datum:42", "/home/x/designs/plate.datum:42:9"] {
            assert_eq!(find(&scene, file), [3, 4], "{file}");
        }
        assert!(find(&scene, "late.datum:42").is_empty());
        // The call that led there names it too.
        assert_eq!(find(&scene, "plate.datum:88"), [3, 4]);
    }

    #[test]
    fn an_ambiguous_name_lists_ids_that_work() {
        let scene = sample::scene();
        let why = resolve(&scene, &word("bore_hole")).unwrap_err();
        assert!(
            why.contains("node:3@5") && why.contains("node:4@5"),
            "{why}"
        );
        assert_eq!(
            resolve(&scene, &word("node:4@5")).unwrap().target,
            Target::Node { node: 4 }
        );
    }

    #[test]
    fn an_id_without_its_build_is_refused() {
        let why = resolve(&sample::scene(), &word("face:1")).unwrap_err();
        assert!(why.contains("build"), "{why}");
        // The session decides whether build 3 is still the one on screen.
        assert_eq!(
            resolve(&sample::scene(), &word("face:1@3"))
                .unwrap()
                .generation,
            Some(3)
        );
    }

    #[test]
    fn an_id_of_this_build_names_its_step_and_any_other_says_what_is_wrong() {
        let scene = sample::scene();
        assert_eq!(find(&scene, "node:4@5"), [4]);
        // The wall of the second bore: a layout marks the bore.
        assert_eq!(find(&scene, "face:1@5"), [4]);
        assert_eq!(
            shown(&scene, "face:1@5"),
            "face:1@5 (the whole of bore_hole)"
        );
        for (id, why) in [
            ("node:4@4", "from build 4, the scene is now build 5"),
            ("node:99@5", "no node 99 in build 5"),
            ("node:4", "lacks the build"),
            ("edge:0@5", "the faces beside it"),
        ] {
            assert!(find(&scene, id).is_empty(), "{id}");
            assert!(hint(&scene, id).contains(why), "{id}: {}", hint(&scene, id));
        }
    }

    #[test]
    fn a_wrong_name_comes_back_with_the_closest() {
        let scene = sample::scene();
        assert_eq!(closest(&scene, "bore_hoel"), ["bore_hole"]);
        assert_eq!(closest(&scene, "LID"), ["lid"]);
        assert_eq!(closest(&scene, "plate.datum:43")[0], "plate.datum:42");
        // Nothing alike: the parts there are.
        assert!(hint(&scene, "xyz").contains("plate, lid"));
    }

    #[test]
    fn showing_only_some_hides_the_rest() {
        let scene = sample::scene();
        let (hide, unknown) = others(&scene, &["plate.datum:42".into(), "nope".into()]);
        assert_eq!(names_of(&scene, &hide), ["lid"]);
        assert_eq!(unknown, ["nope"]);
        // The group holds everything.
        assert!(others(&scene, &["tower".into()]).0.is_empty());
    }
}
