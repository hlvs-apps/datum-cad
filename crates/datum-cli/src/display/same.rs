//! Which thing of one build is which of another. The numbers of nodes and faces mean nothing in
//! the next build, and an edit of the source may move a step in the tree, put it on another line
//! or change what it says. So a thing is found again by what is left of it, and only where
//! nothing else could be meant.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use datum_view_proto::{ChainStep, Face, Node, NodeRole, Scene, Surface};

use super::math::{cross, dot, norm, sub};

/// Places closer than this are one, mm: the kernel computes them anew in every build.
const SAME: f64 = 1e-3;

/// A number for every node of these builds, the same one for the same thing in several of them.
pub(super) fn things(scenes: &BTreeMap<u64, Arc<Scene>>) -> BTreeMap<u64, Vec<usize>> {
    let mut things: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    let mut count = 0;
    for (build, scene) in scenes {
        let mut mine: Vec<Option<usize>> = vec![None; scene.nodes.len()];
        let mut used = BTreeSet::new();
        // The build before knows most. What it lacks may have been there earlier.
        for (earlier, known) in things.iter().rev() {
            for (thing, node) in known.iter().zip(found_again(&scenes[earlier], scene)) {
                let free = node.map(|n| &mut mine[n as usize]);
                if let Some(free) = free.filter(|f| f.is_none() && used.insert(*thing)) {
                    *free = Some(*thing);
                }
            }
        }
        let mine = mine.into_iter().map(|thing| {
            thing.unwrap_or_else(|| {
                count += 1;
                count - 1
            })
        });
        things.insert(*build, mine.collect());
    }
    things
}

/// What is known of a node besides its number.
struct Marks {
    /// The part it is a step of, by its number in the newer build.
    part: Option<u32>,
    /// Its name, and whether it is a part, a group or a step.
    name: String,
    /// The names down to it, for a step from its part on.
    path: String,
    /// What the source says where it is made, not on which line.
    made: String,
}

/// For every node of `old` the one of `new` that is the same thing.
fn found_again(old: &Scene, new: &Scene) -> Vec<Option<u32>> {
    let mut found = vec![None; old.nodes.len()];
    // A step is only looked for in its own part, so those come first.
    for steps in [false, true] {
        let was = marks(old, steps, |part| found[part as usize]);
        let is = marks(new, steps, Some);
        pair(&mut found, &was, &is, false, |m| (&m.path, &m.made));
        pair(&mut found, &was, &is, false, |m| (&m.name, &m.made));
        // Several with one path come in the order of the source.
        pair(&mut found, &was, &is, true, |m| (&m.path, ""));
        pair(&mut found, &was, &is, false, |m| (&m.name, ""));
    }
    found
}

/// Of the steps or of everything else. `part` gives a part's number in the newer build; what is
/// in a part that is not there has no marks.
fn marks(scene: &Scene, steps: bool, part: impl Fn(u32) -> Option<u32>) -> Vec<Option<Marks>> {
    let name = |n: &Node| format!("{:?} {}", n.role, n.name);
    let mut paths: Vec<String> = Vec::with_capacity(scene.nodes.len());
    let mut out = Vec::with_capacity(scene.nodes.len());
    for (n, i) in scene.nodes.iter().zip(0u32..) {
        let above = (n
            .parent
            .and_then(|p| scene.nodes.get(p as usize).zip(paths.get(p as usize))))
        .filter(|(p, _)| !(steps && p.role == NodeRole::Part));
        paths.push(match above {
            Some((_, path)) => format!("{path}/{}", name(n)),
            None => name(n),
        });
        let within = scene.part_of(i).filter(|_| steps);
        let part = within.map(&part);
        out.push(
            ((n.role == NodeRole::Feature) == steps && part != Some(None)).then(|| Marks {
                part: part.flatten(),
                name: name(n),
                path: paths[i as usize].clone(),
                made: made(n),
            }),
        );
    }
    out
}

fn made(n: &Node) -> String {
    let mut said = format!("{} {:?}", n.kind, n.copy);
    let source = n.source.iter().map(|s| s.excerpt.clone());
    let chain = n.chain.iter().map(|step| match step {
        ChainStep::Call { function, at } => format!("{function} {}", at.excerpt),
        ChainStep::Loop {
            var, pass, value, ..
        } => match value {
            Some(value) => format!("{var} = {value}"),
            None => format!("{var} #{pass}"),
        },
    });
    for part in source.chain(chain) {
        said.push('\n');
        said.push_str(&part);
    }
    said
}

/// Pair what has no partner yet and the same `key`: one with one, and several too if they are
/// `in_order` and as many as before.
fn pair<'a>(
    found: &mut [Option<u32>],
    was: &'a [Option<Marks>],
    is: &'a [Option<Marks>],
    in_order: bool,
    key: impl Fn(&'a Marks) -> (&'a String, &'a str),
) {
    let taken: BTreeSet<u32> = found.iter().flatten().copied().collect();
    let free = |i: u32| found[i as usize].is_none();
    let mut alike: BTreeMap<_, [Vec<u32>; 2]> = BTreeMap::new();
    for (side, all) in [was, is].into_iter().enumerate() {
        for (m, i) in all.iter().zip(0u32..) {
            let open = if side == 0 {
                free(i)
            } else {
                !taken.contains(&i)
            };
            if let Some(m) = m.as_ref().filter(|_| open) {
                alike.entry((m.part, key(m))).or_default()[side].push(i);
            }
        }
    }
    for [was, is] in alike.into_values() {
        if was.len() == is.len() && (in_order || was.len() == 1) {
            for (was, is) in was.into_iter().zip(is) {
                found[was as usize] = Some(is);
            }
        }
    }
}

/// The face of `node` in `new` that was face `was` of `old`, and was clicked at `point`.
pub(super) fn face(
    old: &Scene,
    was: u32,
    point: Option<[f64; 3]>,
    new: &Scene,
    node: u32,
) -> Option<u32> {
    let before = old.faces.get(was as usize)?;
    let of = |scene: &Scene, node: u32, like: &dyn Fn(&Surface) -> bool| -> Vec<u32> {
        (0u32..)
            .zip(&scene.faces)
            .filter(|(_, f)| f.node == node && like(&f.surface))
            .map(|(i, _)| i)
            .collect()
    };
    let like = |s: &Surface| of_one_kind(s, &before.surface);
    let kin = of(new, node, &like);
    let only = |fits: &dyn Fn(&Face) -> bool| {
        let mut fitting = (kin.iter().copied()).filter(|f| fits(&new.faces[*f as usize]));
        fitting.next().filter(|_| fitting.next().is_none())
    };
    let goes_on = |f: &Face| in_one_place(&f.surface, &before.surface);
    // A cut may have made two of it, and then it is the one that was clicked.
    let clicked = |f: &Face| {
        let near = |k: usize, p: f64| (f.bbox.min[k] - SAME..=f.bbox.max[k] + SAME).contains(&p);
        goes_on(f) && point.is_some_and(|p| (0..3).all(|k| near(k, p[k])))
    };
    only(&|f| norm(sub(f.centroid, before.centroid)) < SAME)
        .or_else(|| only(&goes_on))
        .or_else(|| only(&clicked))
        // Moved or made bigger, but still the only one of its kind.
        .or_else(|| {
            let was_only = of(old, before.node, &like).len() == 1;
            only(&|_| true).filter(|_| was_only)
        })
}

fn parallel(a: [f64; 3], b: [f64; 3]) -> bool {
    norm(cross(a, b)) < 1e-6
}

/// Two bore walls along one direction, two flat faces that look the same way.
fn of_one_kind(a: &Surface, b: &Surface) -> bool {
    match (a, b) {
        (Surface::Plane { normal: a, .. }, Surface::Plane { normal: b, .. }) => {
            parallel(*a, *b) && dot(*a, *b) > 0.0
        }
        (
            Surface::Cylinder {
                axis: a,
                internal: i,
                ..
            },
            Surface::Cylinder {
                axis: b,
                internal: j,
                ..
            },
        ) => parallel(*a, *b) && i == j,
        _ => std::mem::discriminant(a) == std::mem::discriminant(b),
    }
}

/// Of one kind, and the one goes on in the other.
fn in_one_place(a: &Surface, b: &Surface) -> bool {
    let apart = match (a, b) {
        (Surface::Plane { origin: p, normal }, Surface::Plane { origin: q, .. }) => {
            dot(*normal, sub(*p, *q)).abs()
        }
        (
            Surface::Cylinder {
                origin: p,
                axis,
                radius: r,
                ..
            },
            Surface::Cylinder {
                origin: q,
                radius: s,
                ..
            },
        ) => norm(cross(*axis, sub(*p, *q))).max((r - s).abs()),
        // Those are told by their middle.
        _ => f64::INFINITY,
    };
    of_one_kind(a, b) && apart < SAME
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_view_proto::SourceRef;

    /// A part `plate` with these steps: how deep in it, the name, the source and the line.
    fn plate(build: u64, steps: &[(usize, &str, &str, u32)]) -> Arc<Scene> {
        let node = |parent, role, name: &str, excerpt: &str, line| Node {
            parent,
            role,
            name: name.into(),
            kind: "step".into(),
            source: Some(SourceRef {
                line,
                excerpt: excerpt.into(),
                ..SourceRef::default()
            }),
            chain: Vec::new(),
            copy: None,
            bbox: None,
        };
        let mut nodes = vec![node(None, NodeRole::Part, "plate", "", 1)];
        let mut above = vec![0];
        for (depth, name, excerpt, line) in steps {
            above.truncate(*depth);
            let parent = above.last().copied();
            above.push(nodes.len() as u32);
            nodes.push(node(parent, NodeRole::Feature, name, excerpt, *line));
        }
        Arc::new(Scene {
            generation: build,
            nodes,
            ..Scene::default()
        })
    }

    /// Where the steps of `old` are in `new`, both counted from 0.
    fn steps(old: Arc<Scene>, new: Arc<Scene>) -> Vec<Option<usize>> {
        let (a, b) = (old.generation, new.generation);
        let all = things(&BTreeMap::from([(a, old), (b, new)]));
        assert_eq!(all[&a][0], all[&b][0], "the part");
        let place = |t: &usize| all[&b].iter().position(|u| u == t).map(|i| i - 1);
        all[&a][1..].iter().map(place).collect()
    }

    #[test]
    fn a_step_is_found_again_after_every_kind_of_edit() {
        let old = || {
            plate(
                1,
                &[
                    (1, "body", "box(a)", 10),
                    (1, "hole", "bore(p)", 11),
                    (1, "hole", "bore(q)", 12),
                    (1, "hole", "bore(r)", 13),
                ],
            )
        };
        let body = (1, "body", "box(a)", 11);
        // One more cut around the first two, a line further down: line 12 was another hole.
        let wrapped = plate(
            2,
            &[
                (1, "slotted", "cut(x)", 14),
                (2, "body", "box(a)", 11),
                (2, "slot", "box(s)", 10),
                (2, "hole", "bore(p)", 12),
                (1, "hole", "bore(q)", 13),
                (1, "hole", "bore(r)", 14),
            ],
        );
        assert_eq!(steps(old(), wrapped), [Some(1), Some(3), Some(4), Some(5)]);
        // The first hole is gone, the second is now what the first was counted as.
        let fewer = plate(
            2,
            &[body, (1, "hole", "bore(q)", 12), (1, "hole", "bore(r)", 13)],
        );
        assert_eq!(steps(old(), fewer), [Some(0), None, Some(1), Some(2)]);
        // The second was made bigger.
        let bigger = plate(
            2,
            &[
                body,
                (1, "hole", "bore(p)", 11),
                (1, "hole", "bore(q, 2mm)", 12),
                (1, "hole", "bore(r)", 13),
            ],
        );
        assert_eq!(steps(old(), bigger), [Some(0), Some(1), Some(2), Some(3)]);
        // Two were changed and moved down: which is which, nobody knows.
        let both = plate(
            2,
            &[
                body,
                (1, "holes", "cut(y)", 14),
                (2, "hole", "bore(s)", 11),
                (2, "hole", "bore(t)", 12),
                (1, "hole", "bore(r)", 13),
            ],
        );
        assert_eq!(steps(old(), both), [Some(0), None, None, Some(4)]);
    }

    #[test]
    fn a_step_that_was_gone_for_one_build_is_the_same_when_it_is_back() {
        let hole = (1, "hole", "bore(p)", 11);
        let body = (1, "body", "box(a)", 10);
        let all = things(&BTreeMap::from([
            (3, plate(3, &[body, hole])),
            (5, plate(5, &[body])),
            (8, plate(8, &[hole, body])),
        ]));
        assert_eq!(all[&3], [0, 1, 2]);
        assert_eq!(all[&5], [0, 1]);
        assert_eq!(all[&8], [0, 2, 1]);
    }

    /// A step of the same name in another part is another step.
    #[test]
    fn a_step_stays_in_its_part() {
        let two = |build, names: [&str; 2]| {
            let mut scene = Scene::clone(&plate(build, &[(1, "hole", "bore(p)", 3)]));
            scene.nodes.extend(scene.nodes.clone());
            scene.nodes[3].parent = Some(2);
            for (part, name) in [(0, names[0]), (2, names[1])] {
                scene.nodes[part].name = name.into();
            }
            Arc::new(scene)
        };
        let all = things(&BTreeMap::from([
            (1, two(1, ["lid", "box"])),
            (2, two(2, ["box", "foot"])),
        ]));
        assert_eq!(all[&2][..2], all[&1][2..]);
        assert!(all[&2][2..].iter().all(|t| !all[&1].contains(t)));
    }

    #[test]
    fn a_face_is_found_again_where_it_was_or_as_the_only_one_of_its_kind() {
        let flat = |z: f64, x: [f64; 2], up: f64| Face {
            node: 0,
            exact: true,
            surface: Surface::Plane {
                origin: [x[0], 0.0, z],
                normal: [0.0, 0.0, up],
            },
            area: 1.0,
            centroid: [0.5 * (x[0] + x[1]), 0.0, z],
            bbox: datum_view_proto::BBox {
                min: [x[0], -1.0, z],
                max: [x[1], 1.0, z],
            },
        };
        let with = |faces: &[Face]| Scene {
            faces: faces.to_vec(),
            ..Scene::default()
        };
        let (bottom, top) = (flat(0.0, [0.0, 40.0], -1.0), flat(8.0, [0.0, 40.0], 1.0));
        let old = with(&[top.clone(), bottom.clone()]);
        let find = |new: &[Face], x: f64| face(&old, 0, Some([x, 0.0, 8.0]), &with(new), 0);
        assert_eq!(find(&[bottom.clone(), top], 3.0), Some(1));
        // A groove takes the middle out of it.
        let halves = [
            flat(8.0, [0.0, 10.0], 1.0),
            flat(6.0, [10.0, 15.0], 1.0),
            flat(8.0, [15.0, 40.0], 1.0),
        ];
        assert_eq!(find(&halves, 3.0), Some(0));
        assert_eq!(find(&halves, 30.0), Some(2));
        assert_eq!(find(&halves, 12.0), None);
        // Higher, and still the only one that looks up; then one of two that do.
        let higher = flat(10.0, [0.0, 40.0], 1.0);
        assert_eq!(find(&[bottom, higher.clone()], 3.0), Some(1));
        assert_eq!(find(&[higher, flat(4.0, [40.0, 50.0], 1.0)], 3.0), None);
    }
}
