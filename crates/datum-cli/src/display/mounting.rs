//! How the assemblies of a scene are mounted: the answer to [`datum_view_proto::Query::Mounting`].
//!
//! ```text
//!  design.json ─► compile again ─► the same source and the same bodies? ─► settle the order
//!  sources.json ─────────────────────┘             │                       (Orders, as `datum
//!  members.json ───────────────────────────────────┘                        assembly` does)
//!                                                                                 │
//!  Mountings ◄── node by node ◄── order, instructions, which node every body is ◄─┘
//! ```
//!
//! The search needs none of the shapes the build saved: it lowers the design itself, mostly from
//! the geometry cache. What the build knew of the scene is compared before anything is said about
//! it, so whatever does not fit is refused and never shown as a wrong motion.

mod steps;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use datum_core::assembly::{gear_train_diagnostics, member_display_names, solve, AssemblyGraph};
use datum_core::assembly_export::hardware;
use datum_core::insertion::{InsertionOrder, OrderOutcome};
use datum_core::ir::{Design, ShapeId};
use datum_core::mounting_pose::{set_back, Deliverable};
use datum_view_proto::{BBox, Group, Mounting, Mountings, NoOrder, QueryError, Scene};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};

use super::build::{compile_for_viewer, BuildArgs, Compiled};
use super::protocol::{DESIGN_FILE, MEMBERS_FILE, SOURCES_FILE};
use super::ways::Placed;
use crate::mounting_pose::Orders;
use crate::sources::Sources;

/// In [`Mounting::not_checked`] of an order with such bolts: each is shown on the axis of its
/// stack, wherever its hole is.
pub(super) const UNPLACED: &str = "the holes of bolts without a position";

/// What the scene was built from.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct Made {
    pub design: PathBuf,
    pub args: BuildArgs,
}

/// Which node of the scene everything is that can be mounted.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub(super) struct Members {
    /// How many nodes the scene has.
    pub nodes: u32,
    /// One for each of [`datum_view_proto::Scene::assemblies`], in the same order.
    pub assemblies: Vec<Assembled>,
    /// And the groups the source makes in it.
    pub groups: Vec<Vec<Group>>,
    /// The box of everything that is mounted, by node, with everything below it.
    pub boxes: BTreeMap<u32, BBox>,
}

/// One assembly of the scene as the build knew it.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub(crate) struct Assembled {
    /// Its group.
    pub node: u32,
    /// The shape it was emitted from, a [`ShapeId`].
    pub shape: usize,
    /// As [`names`] gives them.
    pub names: Vec<String>,
    /// `false`: its bolts, nuts and springs could not be placed, so the scene has none.
    pub whole: bool,
    pub placed: Placed,
}

impl Members {
    pub fn of(scene: &Scene, assemblies: Vec<Assembled>) -> Self {
        let mounted = scene.assemblies.iter().flat_map(|a| &a.ways);
        let boxed = |node: u32| Some((node, scene.nodes.get(node as usize)?.bbox?));
        Members {
            nodes: scene.nodes.len() as u32,
            assemblies,
            groups: scene.assemblies.iter().map(|a| a.groups.clone()).collect(),
            boxes: mounted.filter_map(|w| boxed(w.node)).collect(),
        }
    }
}

/// What the parts, bolts, washers and nuts of a deliverable are called, in the order of its graph:
/// as long as these are the same, member 3 is still what it was.
pub(super) fn names(design: &Design, graph: &AssemblyGraph) -> Vec<String> {
    let members = member_display_names(design, graph);
    let named = hardware(design, graph, members.clone());
    let fasteners = named.fasteners.into_iter().map(|f| f.name);
    let nuts = named.nuts.into_iter().map(|n| n.name);
    members.into_iter().chain(fasteners).chain(nuts).collect()
}

/// The answer about the build in `dir`.
pub(super) fn answer(dir: &Path) -> Result<Mountings, QueryError> {
    let made: Made = read(dir, DESIGN_FILE)?;
    let known: Members = read(dir, MEMBERS_FILE)?;
    let sources: Sources = read(dir, SOURCES_FILE)?;
    search(&made, &known, &sources, |orders, i| {
        let order = orders.settled(i)?;
        eprintln!("{}: {}", order.outcome.label(), order.detail);
        Some(order)
    })
}

fn read<T: DeserializeOwned>(dir: &Path, name: &str) -> Result<T, QueryError> {
    let bytes = std::fs::read(dir.join(name)).map_err(|e| e.to_string());
    let read = bytes.and_then(|b| serde_json::from_slice(&b).map_err(|e| e.to_string()));
    read.map_err(|e| internal(format!("`{name}` of the build cannot be read: {e}")))
}

fn internal(why: String) -> QueryError {
    QueryError::Kernel {
        why: format!("internal: {why}"),
    }
}

/// The order of the emitted shape with this number.
type Settle<'a> = &'a dyn Fn(&Orders<'_>, usize) -> Option<InsertionOrder>;

fn search(
    made: &Made,
    known: &Members,
    sources: &Sources,
    settled: impl Fn(&Orders<'_>, usize) -> Option<InsertionOrder>,
) -> Result<Mountings, QueryError> {
    if known.assemblies.is_empty() {
        return Err(QueryError::OnePart);
    }
    unchanged(sources)?;
    let compiled = compile_for_viewer(&made.design, &made.args);
    // An edit that was undone again leaves no trace on the disk, only in what was read.
    let mut read = compiled.sources(&made.design, made.args.wrapper.as_deref());
    if !read.same_as(sources) {
        return Err(QueryError::SourceChanged);
    }
    let out = settle(&compiled, known, &settled)?;
    unchanged_since(&mut read)?;
    Ok(out)
}

/// Whether what is proven here and now holds for the model that was built from `sources`.
fn unchanged(sources: &Sources) -> Result<(), QueryError> {
    if !sources.same_program() {
        let why = "datum was updated since this build, or runs with other switches \
                   (`DATUM_…`, `CSF_…`). Show the design again";
        return Err(QueryError::Kernel { why: why.into() });
    }
    followed(sources)?;
    match sources.changed() {
        Some(_) => Err(QueryError::SourceChanged),
        None => Ok(()),
    }
}

/// Whether it is known at all which files the kernel reads.
pub(super) fn followed(sources: &Sources) -> Result<(), QueryError> {
    let Some((file, why)) = sources.unfollowed() else {
        return Ok(());
    };
    let name = file.file_name().unwrap_or_default().to_string_lossy();
    Err(QueryError::Kernel {
        why: format!(
            "`{name}` {why}, so nobody can say whether the model is still made of the same files"
        ),
    })
}

/// The same when the kernel has read the imported files again since `read` was listed.
pub(super) fn unchanged_since(read: &mut Sources) -> Result<(), QueryError> {
    match read.written_meanwhile() {
        true => Err(QueryError::SourceChanged),
        false => unchanged(read),
    }
}

/// How the assemblies of `known`, which were built from `compiled`, are mounted.
pub(super) fn settle(
    compiled: &Compiled,
    known: &Members,
    settled: Settle<'_>,
) -> Result<Mountings, QueryError> {
    let Some((design, shapes)) = compiled.emitted() else {
        return Err(internal("the design compiles no more".to_string()));
    };
    let (joints, gate) = crate::gate_verdict(design, &shapes);
    let orders = Orders::new(design, &shapes, &joints, &gate);
    let mut assemblies = Vec::with_capacity(known.assemblies.len());
    for assembled in &known.assemblies {
        let root = ShapeId(assembled.shape);
        let index = orders.index(Some(root));
        let index = index.ok_or_else(|| internal("an assembly is emitted no more".to_string()))?;
        let emitted = Deliverable::new(design, Some(root));
        same_bodies(assembled, &emitted)?;
        if let Some(none) = unplaced(assembled, &emitted) {
            assemblies.push(without_order(assembled, none));
            continue;
        }
        let missing = || internal("an assembly has no search".to_string());
        let order = settled(&orders, index).ok_or_else(missing)?;
        // Put together as another emitted pose, it only says which: the ways are in that one's.
        let as_emitted = order.mounting_pose.as_ref().and_then(|p| p.emitted);
        let order = match as_emitted.and_then(|number| number.checked_sub(1)) {
            Some(there) => InsertionOrder {
                mounting_pose: order.mounting_pose,
                ..orders.settled(there).ok_or_else(missing)?
            },
            None => order,
        };
        // (One that places nothing says nothing.)
        assemblies.push(if order.is_ordered() && !order.order.is_empty() {
            let order = order.without_environment(&emitted.design, &emitted.graph);
            let mounted = mounted_as(design, &shapes, &emitted, &order);
            let mounted = mounted.as_ref();
            steps::steps(&Settled {
                assembled,
                known,
                emitted: &emitted,
                mounted,
                order: &order,
                instructions: &datum_core::mounting::every_step(&emitted, mounted, &order),
            })?
        } else {
            let mut none = no_order(assembled, &order);
            none.stuck
                .extend(stuck_hardware(assembled, &emitted, &order));
            without_order(assembled, none)
        });
    }
    let out = Mountings {
        nodes: known.nodes,
        assemblies,
    };
    // Whoever gets it draws it as it is.
    out.check()
        .map_err(|e| internal(format!("the mounting does not fit the scene: {e}")))?;
    Ok(out)
}

/// The numbers of the build must mean the same bodies here.
fn same_bodies(assembled: &Assembled, here: &Deliverable<'_>) -> Result<(), QueryError> {
    let placed = &assembled.placed;
    let edges = here.graph.edges.len();
    let same = names(&here.design, &here.graph) == assembled.names
        && placed.members.len() == here.graph.parts.len()
        && placed.fasteners.iter().all(|f| f.edge < edges)
        && (placed.nuts.iter()).all(|n| n.connector < here.design.connectors.len())
        && (placed.springs.is_empty() || {
            let sites = steps::springs(here);
            let known = |site: usize| sites.iter().any(|s| s.0 == site);
            placed.springs.iter().all(|s| known(s.site))
        });
    match same {
        true => Ok(()),
        false => Err(internal(
            "the design now has other parts than the model on screen. Show it again".to_string(),
        )),
    }
}

/// Why nothing is searched for: the model on screen is not the assembly that would be mounted.
fn unplaced(assembled: &Assembled, here: &Deliverable<'_>) -> Option<NoOrder> {
    let why = if !assembled.whole {
        "its bolts, nuts and springs could not be placed, so nobody knows how they go in"
            .to_string()
    } else {
        // The solver has put the wheels of such a train one onto another.
        gear_train_diagnostics(&here.design, &here.graph)
            .first()?
            .message
            .clone()
    };
    Some(NoOrder {
        why,
        stuck: Vec::new(),
    })
}

/// What the search says of an order it has not found, with the parts it could not bring in.
fn no_order(assembled: &Assembled, order: &InsertionOrder) -> NoOrder {
    let what = match order.outcome {
        OrderOutcome::Blocked => {
            "datum found no order in which all parts go in without a collision"
        }
        _ => "datum could not find out in which order the parts go in",
    };
    let hardware = &order.stuck_hardware;
    let why = match (order.chain_diagnostics.first(), hardware.is_empty()) {
        (Some(d), _) => format!("{what}: {}", d.message),
        (None, false) => {
            let why: Vec<&str> = hardware.iter().map(|h| h.why.as_str()).collect();
            format!("{what}: {}", why.join("; "))
        }
        (None, true) => format!("{what}. `datum assembly` says more"),
    };
    let members = &assembled.placed.members;
    // All of them, the base too: then none was tried, and none is stuck more than another.
    let tried = order.blocked.len() < members.len();
    let stuck = order.blocked.iter().filter(|_| tried);
    NoOrder {
        why,
        stuck: stuck
            .filter_map(|m| members.get(*m).copied().flatten())
            .collect(),
    }
}

/// The bolts, washers and nuts that cannot go in, each once however much is in its way.
fn stuck_hardware(
    assembled: &Assembled,
    here: &Deliverable<'_>,
    order: &InsertionOrder,
) -> Vec<u32> {
    let placed = &assembled.placed;
    let stuck = |connector| (order.stuck_hardware.iter()).any(|h| h.connector == connector);
    let at = |edge: usize| here.graph.edges.get(edge).map(|e| e.connector);
    let fasteners = placed.fasteners.iter();
    let fasteners = fasteners.filter(|f| at(f.edge).is_some_and(stuck));
    let nuts = placed.nuts.iter().filter(|n| stuck(n.connector));
    (fasteners.map(|f| f.node).chain(nuts.map(|n| n.node))).collect()
}

fn without_order(assembled: &Assembled, none: NoOrder) -> Mounting {
    Mounting {
        assembly: assembled.node,
        no_order: Some(none),
        ..Mounting::default()
    }
}

/// The deliverable in the pose its parts are put together in, when that is not the pose it is
/// emitted in. Member for member the same bodies.
fn mounted_as<'d>(
    design: &'d Design,
    shapes: &[ShapeId],
    emitted: &Deliverable<'_>,
    order: &InsertionOrder,
) -> Option<Deliverable<'d>> {
    let pose = order.mounting_pose.as_ref()?;
    match pose.emitted {
        Some(number) => {
            let there = shapes.get(number.checked_sub(1)?)?;
            Some(Deliverable::new(design, Some(*there)))
        }
        None => {
            let back = set_back(&emitted.design, pose.joint, pose.at);
            let solved = solve(&back, &emitted.graph);
            Some(Deliverable {
                design: std::borrow::Cow::Owned(back),
                graph: emitted.graph.clone(),
                solved,
            })
        }
    }
}

/// An assembly with a proven order: all that its steps are written from.
pub(super) struct Settled<'a> {
    /// Which node everything is.
    pub assembled: &'a Assembled,
    /// The assembly in its scene.
    pub known: &'a Members,
    /// As the scene shows it.
    pub emitted: &'a Deliverable<'a>,
    /// As it is while it is mounted, when that is another pose ([`InsertionOrder::mounting_pose`]).
    pub mounted: Option<&'a Deliverable<'a>>,
    /// Its directions and paths are those of `mounted`.
    pub order: &'a InsertionOrder,
    /// What to do, step by step, and what moves ([`datum_core::mounting::every_step`]).
    pub instructions: &'a datum_core::mounting::Mounting,
}

#[cfg(test)]
mod tests {
    use super::super::build::{compile, construct, Outcome};
    use super::*;
    use datum_core::ir::ShapeKind;

    const PAIR: &str = "\
fn plate() -> Solid { return box(20mm, 20mm, 5mm); }
fn post() -> Solid { return move(box(5mm, 5mm, 9mm), 5mm, 5mm, 5mm); }
fn main() { process fdm; emit union(plate(), post()); }
";

    const PRINTER: &str = "\
[[printer.neu.thread]]
size = \"M8\"
hole = { standing = \"0mm\" }
";

    /// What a build has left for the search.
    struct Left {
        dir: tempfile::TempDir,
        made: Made,
        known: Members,
        sources: Sources,
    }

    fn built(source: &str) -> Left {
        built_in(tempfile::tempdir().unwrap(), source)
    }

    fn built_in(dir: tempfile::TempDir, source: &str) -> Left {
        built_with(dir, source, &[])
    }

    /// `sets`: the values the user tries.
    fn built_with(dir: tempfile::TempDir, source: &str, sets: &[&str]) -> Left {
        // Its own project file, so one further up is not looked for.
        std::fs::write(dir.path().join("datum.toml"), "").unwrap();
        let design = dir.path().join("pair.datum");
        std::fs::write(&design, source).unwrap();
        let args = BuildArgs {
            sets: sets.iter().map(|set| set.to_string()).collect(),
            ..BuildArgs::default()
        };
        let compiled = compile(&design, &args);
        let sources = compiled.sources(&design, None);
        let Outcome::Built(built) = construct(&design, &args, &compiled, None) else {
            panic!("it is a good design")
        };
        Left {
            dir,
            known: Members::of(&built.scene, built.assembled),
            made: Made { design, args },
            sources,
        }
    }

    impl Left {
        /// `during`: what happens to the design while the order is looked for.
        fn search(&self, during: impl Fn(&Path)) -> Result<Mountings, QueryError> {
            search(&self.made, &self.known, &self.sources, |_, _| {
                during(&self.dir.path().join("pair.datum"));
                Some(InsertionOrder {
                    outcome: OrderOutcome::Blocked,
                    order: vec![0],
                    blocked: vec![1],
                    ..InsertionOrder::default()
                })
            })
        }
    }

    #[test]
    fn a_stuck_part_is_named_by_its_node() {
        let left = built(PAIR);
        let found = left.search(|_| {}).unwrap();
        assert_eq!(found.nodes, left.known.nodes);
        let of = &left.known.assemblies[0];
        let mounting = found.of(of.node).unwrap();
        let none = mounting.no_order.as_ref().unwrap();
        assert_eq!(none.stuck, [of.placed.members[1].unwrap()]);
        assert!(none.why.contains("found no order"), "{}", none.why);

        // Where nothing could be tried no part is to blame.
        let untried = InsertionOrder {
            outcome: OrderOutcome::Indeterminate,
            blocked: vec![0, 1],
            ..InsertionOrder::default()
        };
        assert!(no_order(of, &untried).stuck.is_empty());
    }

    // Value: protects=the mounting order is that of the machine on the screen, with the values the
    // user tries; fails_when=what the build leaves for the search has lost them; why_new=live
    // parameters and the mounting are new to each other; no_claim=the order itself
    #[test]
    fn the_search_is_about_the_values_the_user_tries() {
        let source = PAIR.replace("fn post()", "fn post(h: Length = 9mm)");
        let source = source.replace("5mm, 5mm, 9mm)", "5mm, 5mm, h)");
        for (sets, high) in [(&[][..], 9.0), (&["post.h=14mm"], 14.0)] {
            let left = built_with(tempfile::tempdir().unwrap(), &source, sets);
            // As the child process reads it.
            let made = serde_json::to_string(&left.made).unwrap();
            let made: Made = serde_json::from_str(&made).unwrap();
            let compiled = compile(&made.design, &made.args);
            let (design, _) = compiled.emitted().unwrap();
            let is_post = |kind: &ShapeKind| match kind {
                ShapeKind::Box { dx, dz, .. } => dx.value == 5.0 && dz.value == high,
                _ => false,
            };
            assert!(design.shapes.iter().any(|s| is_post(&s.kind)), "{sets:?}");
        }
    }

    /// On a chain a bolt can hit another link and have no way in either: then the search lists it
    /// twice.
    #[test]
    fn a_bolt_that_is_stuck_for_two_reasons_is_named_once() {
        let left = built(include_str!(
            "../../tests/fixtures/hardware/bolt_under_roof.datum"
        ));
        let found = search(&left.made, &left.known, &left.sources, |orders, i| {
            let mut order = orders.settled(i)?;
            let mut again = order.stuck_hardware[0].clone();
            again.why = "it runs into a link".into();
            order.stuck_hardware.push(again);
            Some(order)
        });
        let found = found.unwrap();
        let none = found.assemblies[0].no_order.as_ref().unwrap();
        let placed = &left.known.assemblies[0].placed;
        let stuck = [placed.members[1].unwrap(), placed.fasteners[0].node];
        assert_eq!(none.stuck, stuck);
        for why in ["cannot be put in", "it runs into a link"] {
            assert!(none.why.contains(why), "{}", none.why);
        }
    }

    // Value: protects=wheels the solver has put one into another are never searched, and the answer
    // says why; fails_when=the search is asked for their order; why_new=no test reached that
    // answer; seam=none; no_claim=the display build, which refuses such a train (`E0420`), so that
    // the bodies here are those of the train in a row.
    #[test]
    fn a_wheel_that_drives_three_has_no_order() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/gear_chain.datum"
        );
        let wheel = "        gear(module, 17, pa),\n";
        let row = std::fs::read_to_string(path).unwrap();
        let row = row.replace(wheel, &wheel.repeat(2));
        let left = built(&row);
        let hub = row.replace("mesh(gears[i - 1])", "mesh(gears[0])");
        assert_ne!(row, hub);
        std::fs::write(&left.made.design, hub).unwrap();
        let compiled = compile(&left.made.design, &left.made.args);
        let search = |_: &Orders<'_>, _| panic!("nothing is searched for");
        let found = settle(&compiled, &left.known, &search).unwrap();
        let none = found.assemblies[0].no_order.as_ref().unwrap();
        assert!(none.why.contains("meshes with 3 gears"), "{}", none.why);
        assert!(none.stuck.is_empty());
    }

    #[test]
    fn an_edit_during_the_search_is_noticed() {
        let left = built(PAIR);
        let edit = |to: &str| {
            let to = to.to_string();
            left.search(move |design| std::fs::write(design, &to).unwrap())
        };
        assert_eq!(
            edit(&PAIR.replace("9mm", "8mm")),
            Err(QueryError::SourceChanged)
        );
        // From now on it is another source than the build's.
        assert_eq!(left.search(|_| {}), Err(QueryError::SourceChanged));
        // Saved again as it was: the same source.
        std::fs::write(left.dir.path().join("pair.datum"), PAIR).unwrap();
        assert!(edit(PAIR).is_ok());
    }

    /// None of these is a file of the design, and each changes its threads or whether it is accepted.
    #[test]
    fn what_lies_above_the_design_belongs_to_the_source() {
        let up = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(up.path().join("repo/parts")).unwrap();
        let file = |name: &str| up.path().join("repo").join(name);
        std::fs::write(file("../datum-printer.toml"), PRINTER).unwrap();
        std::fs::write(file("datum.toml"), "").unwrap();
        let design = file("parts/pair.datum");
        std::fs::write(&design, PAIR).unwrap();
        let args = BuildArgs::default();
        let read = || compile(&design, &args).sources(&design, None);
        let built = read();
        assert_eq!(built.changed(), None);
        assert!(read().same_as(&built));

        let new = |name: &str| {
            std::fs::write(file(name), "").unwrap();
            let (changed, now) = (built.changed().expect(name), read());
            assert_eq!(changed.file_name(), file(name).file_name());
            std::fs::remove_file(file(name)).unwrap();
            assert_eq!(built.changed(), None, "{name}");
            now
        };
        for nearer in ["parts/datum-printer.toml", "parts/datum.toml"] {
            assert!(!new(nearer).same_as(&built), "{nearer}");
        }
        new(datum_core::naming::DEFAULT_REGISTRY);
        // The way up ends at the root of a repository.
        std::fs::create_dir(file(".git")).unwrap();
        assert!(built.changed().unwrap().ends_with("datum-printer.toml"));
        assert!(!read().same_as(&built));
        std::fs::remove_dir(file(".git")).unwrap();
        std::fs::remove_file(file("../datum-printer.toml")).unwrap();
        assert!(built.changed().unwrap().ends_with("datum-printer.toml"));
        assert!(!read().same_as(&built));
    }

    #[test]
    fn a_calibration_edited_during_the_search_is_noticed() {
        let left = built(PAIR);
        let found = left.search(|design| {
            let printers = design.with_file_name("datum-printer.toml");
            std::fs::write(printers, PRINTER).unwrap();
        });
        assert_eq!(found, Err(QueryError::SourceChanged));
    }

    /// The kernel reads such a file itself, in the middle of the search.
    #[test]
    fn an_imported_file_that_was_another_one_meanwhile_is_noticed() {
        let dir = tempfile::tempdir().unwrap();
        let fixtures = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
        let step = std::fs::read(fixtures.join("laser_bezier_plate.step")).unwrap();
        let file = dir.path().join("plate.step");
        std::fs::write(&file, &step).unwrap();
        let left = built_in(
            dir,
            "\
import_geometry plate \"plate.step\";
fn main() { process fdm; emit union(plate, move(box(5mm, 5mm, 5mm), 0mm, 0mm, 99mm)); }
",
        );
        assert!(left.search(|_| {}).is_ok());
        let found = left.search(|_| {
            std::fs::write(&file, "another one").unwrap();
            std::fs::write(&file, &step).unwrap();
        });
        assert_eq!(found, Err(QueryError::SourceChanged));
        assert!(left.search(|_| {}).is_ok(), "it is again what was built");
    }

    /// Whatever the build says of the bodies must be so here, or their numbers mean others.
    #[test]
    fn other_bodies_than_the_build_had_are_refused() {
        let left = built(PAIR);
        let refused = |change: &dyn Fn(&mut Assembled)| {
            let mut known = left.known.clone();
            change(&mut known.assemblies[0]);
            let order = |_: &Orders<'_>, _| Some(InsertionOrder::default());
            match search(&left.made, &known, &left.sources, order) {
                Err(QueryError::Kernel { why }) => why.starts_with("internal"),
                _ => false,
            }
        };
        assert!(!refused(&|_| {}));
        assert!(refused(&|a| a.names[1] = "lid".into()));
        assert!(refused(&|a| a.names.push("ISO 4762 M4x12".into())));
        assert!(refused(&|a| a.placed.members.truncate(1)));
        assert!(refused(&|a| a.shape = 0));
        assert!(refused(&|a| a.node = 999));
    }
}
