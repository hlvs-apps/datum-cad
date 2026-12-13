//! How the agent points at things: by name, by source line, by an id from an earlier
//! answer. Ids carry the build they come from (`face:12@3`), because the numbers shift with
//! every build and an old one must not silently mean another face.

use std::collections::BTreeMap;

use datum_view_proto::{NodeRole, Scene, Target};

use super::args::{parse_point, TargetArg};
use super::text;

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
    let (kind, rest) = word.split_once(':')?;
    if !matches!(kind, "face" | "edge" | "node") {
        return None;
    }
    let (number, build) = match rest.split_once('@') {
        Some((n, b)) => (n, Some(b)),
        None => (rest, None),
    };
    let number: u32 = number.parse().ok()?;
    let Some(generation) = build.and_then(|b| b.parse().ok()) else {
        return Some(Err(format!(
            "`{word}` lacks the build it comes from: write it as the answer gave it, like \
             {kind}:{number}@3. The numbers change with every build"
        )));
    };
    let target = match kind {
        "face" => Target::Face { face: number },
        "edge" => Target::Edge { edge: number },
        _ => Target::Node { node: number },
    };
    Some(Ok(Resolved {
        target,
        generation: Some(generation),
    }))
}

/// The nodes `word` names. A part or group goes before a construction step of the same name,
/// and of nodes inside each other only the outermost counts: naming a thing means all of it.
pub fn find(scene: &Scene, word: &str) -> Vec<u32> {
    let mut found = match split_line(word) {
        Some((file, line)) => at_line(scene, file, line),
        None => named(scene, word),
    };
    if found
        .iter()
        .any(|n| scene.nodes[*n as usize].role != NodeRole::Feature)
    {
        found.retain(|n| scene.nodes[*n as usize].role != NodeRole::Feature);
    }
    let all = found.clone();
    found.retain(|n| {
        let path = scene.path(*n);
        !all.iter().any(|other| other != n && path.contains(other))
    });
    found
}

fn named(scene: &Scene, word: &str) -> Vec<u32> {
    let matching = |same: &dyn Fn(&str) -> bool| -> Vec<u32> {
        (0u32..)
            .zip(&scene.nodes)
            .filter(|(_, n)| same(&n.name))
            .map(|(i, _)| i)
            .collect()
    };
    let exact = matching(&|name| name == word);
    if !exact.is_empty() {
        return exact;
    }
    matching(&|name| name.eq_ignore_ascii_case(word))
}

/// `plate.datum:42` (a column after it is ignored).
fn split_line(word: &str) -> Option<(&str, u32)> {
    let (rest, last) = word.rsplit_once(':')?;
    let last: u32 = last.parse().ok()?;
    match rest
        .rsplit_once(':')
        .and_then(|(f, l)| Some((f, l.parse().ok()?)))
    {
        Some((file, line)) => Some((file, line)),
        None => Some((rest, last)),
    }
}

/// What a source line makes: the steps that start on it, else those whose call spans it.
fn at_line(scene: &Scene, file: &str, line: u32) -> Vec<u32> {
    let on = |within: bool| -> Vec<u32> {
        (0u32..)
            .zip(&scene.nodes)
            .filter(|(_, n)| {
                n.source.as_ref().is_some_and(|s| {
                    same_file(&s.file, file)
                        && if within {
                            (s.line..=s.end_line).contains(&line)
                        } else {
                            s.line == line
                        }
                })
            })
            .map(|(i, _)| i)
            .collect()
    };
    let starting = on(false);
    if !starting.is_empty() {
        return starting;
    }
    on(true)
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
    if let Some((file, line)) = split_line(word) {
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

/// What to try instead of a name that does not exist.
pub fn hint(scene: &Scene, word: &str) -> String {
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

/// Every part that is in none of `only`: what to hide so that just those are left. A group
/// keeps the parts in it, and a part stays whole when one of its steps is named.
pub fn others(scene: &Scene, only: &[String]) -> (Vec<String>, Vec<String>) {
    let mut kept: Vec<u32> = Vec::new();
    let mut unknown = Vec::new();
    for word in only {
        let found = find(scene, word);
        if found.is_empty() {
            unknown.push(word.clone());
        }
        kept.extend(found);
    }
    let mut stay: Vec<&str> = Vec::new();
    let mut go: Vec<&str> = Vec::new();
    for (i, n) in (0u32..).zip(&scene.nodes) {
        if n.role != NodeRole::Part {
            continue;
        }
        let keep = kept
            .iter()
            .any(|k| scene.is_below(i, *k) || scene.is_below(*k, i));
        let list = if keep { &mut stay } else { &mut go };
        if !list.contains(&n.name.as_str()) {
            list.push(&n.name);
        }
    }
    // Names stand for every copy, so a name that stays cannot also go.
    go.retain(|n| !stay.contains(n));
    (go.into_iter().map(String::from).collect(), unknown)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::sample::{self, word};

    #[test]
    fn a_part_wins_over_a_step_of_the_same_name() {
        let scene = sample::scene();
        // Node 1 is the part `plate`, node 2 the step `plate` in it.
        assert_eq!(find(&scene, "plate"), [1]);
        assert_eq!(find(&scene, "PLATE"), [1]);
    }

    #[test]
    fn a_line_names_what_it_makes_however_much_of_the_path_is_given() {
        let scene = sample::scene();
        for file in ["plate.datum:42", "/home/x/designs/plate.datum:42:9"] {
            assert_eq!(find(&scene, file), [3, 4], "{file}");
        }
        assert!(find(&scene, "late.datum:42").is_empty());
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
    fn a_wrong_name_comes_back_with_the_closest() {
        let scene = sample::scene();
        assert_eq!(closest(&scene, "bore_hoel"), ["bore_hole"]);
        assert_eq!(closest(&scene, "plate.datum:43")[0], "plate.datum:42");
        // Nothing alike: the parts there are.
        assert!(hint(&scene, "xyz").contains("plate, lid"));
    }

    #[test]
    fn showing_only_some_hides_the_rest() {
        let scene = sample::scene();
        let (hide, unknown) = others(&scene, &["plate.datum:42".into(), "nope".into()]);
        assert_eq!(hide, ["lid"]);
        assert_eq!(unknown, ["nope"]);
        // The group holds everything.
        assert!(others(&scene, &["tower".into()]).0.is_empty());
    }
}
