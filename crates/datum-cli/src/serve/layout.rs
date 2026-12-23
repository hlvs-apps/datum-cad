//! The agent's layout: names, source lines and ids, resolved to the nodes of one scene.

use std::collections::BTreeMap;

use datum_view_proto::{
    ApartSpec, CameraSpec, ChainStep, Layout, Node, NodeRole, Scene, SourceRef,
};

use super::handle::{ApartRequest, CameraRequest, LayoutRequest};

/// An id from an earlier answer, `node:7@3`: node 7 of build 3.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Id {
    pub kind: IdKind,
    pub number: u32,
    /// Left out by whoever wrote it, when `None`.
    pub generation: Option<u64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum IdKind {
    Face,
    Edge,
    Node,
}

impl Id {
    /// `None` when `word` does not look like an id at all.
    pub fn parse(word: &str) -> Option<Id> {
        let (kind, rest) = word.split_once(':')?;
        let kind = match kind {
            "face" => IdKind::Face,
            "edge" => IdKind::Edge,
            "node" => IdKind::Node,
            _ => return None,
        };
        let (number, build) = match rest.split_once('@') {
            Some((number, build)) => (number, Some(build)),
            None => (rest, None),
        };
        Some(Id {
            kind,
            number: number.parse().ok()?,
            generation: build.and_then(|b| b.parse().ok()),
        })
    }

    /// The node a layout acts on: a face stands for the step that made it. `None` for an id of
    /// another build, and for an edge, which no step has to itself.
    fn node(self, scene: &Scene) -> Option<u32> {
        if self.generation != Some(scene.generation) {
            return None;
        }
        match self.kind {
            IdKind::Node => ((self.number as usize) < scene.nodes.len()).then_some(self.number),
            IdKind::Face => scene.faces.get(self.number as usize).map(|f| f.node),
            IdKind::Edge => None,
        }
    }
}

/// What the ids of a layout stand for, by [`Scene::keys`]: the numbers are good for one build
/// and the layout stays for all that follow.
pub(super) type Ids = BTreeMap<String, String>;

/// The ids in `request` that are `scene`'s.
pub(super) fn ids(request: &LayoutRequest, scene: &Scene) -> Ids {
    let fit: &[String] = match &request.camera {
        Some(CameraRequest::Named { fit, .. }) => fit,
        _ => &[],
    };
    let of: &[String] = match &request.apart {
        Some(ApartRequest::Step { of, .. }) => of.as_slice(),
        _ => &[],
    };
    let names = [&request.hide[..], &request.highlight[..], fit, of].concat();
    let mut found = names
        .into_iter()
        .filter_map(|name| Some((Id::parse(&name)?.node(scene)?, name)))
        .peekable();
    if found.peek().is_none() {
        return Ids::new();
    }
    let keys = scene.keys();
    found
        .filter_map(|(node, name)| Some((name, keys.get(node as usize)?.clone())))
        .collect()
}

/// What the agent wants the users to see.
pub(super) struct Wanted {
    pub request: LayoutRequest,
    /// [`Layout::request`].
    pub number: u64,
    /// What the ids in it stand for in later builds.
    pub ids: Ids,
    /// The tabs did not get its camera yet.
    pub camera_due: bool,
}

/// The layout for this scene and the names that match nothing in it, each once.
pub(super) fn resolve(wanted: &Wanted, scene: &Scene) -> (Layout, Vec<String>) {
    let Wanted { request, ids, .. } = wanted;
    let keys = if ids.is_empty() {
        Vec::new()
    } else {
        scene.keys()
    };
    let find = |name: &String| match ids.get(name) {
        Some(key) => (0u32..)
            .zip(&keys)
            .filter(|(_, k)| *k == key)
            .map(|(node, _)| node)
            .collect(),
        None => select(name, scene),
    };
    let mut unknown: Vec<String> = Vec::new();
    let mut nodes = |names: &[String]| {
        let mut found: Vec<u32> = Vec::new();
        for name in names {
            let hits = find(name);
            if hits.is_empty() && !unknown.contains(name) {
                unknown.push(name.clone());
            }
            found.extend(hits);
        }
        found.sort_unstable();
        found.dedup();
        found
    };
    let layout = Layout {
        generation: scene.generation,
        request: wanted.number,
        camera: request.camera.as_ref().map(|camera| match camera {
            CameraRequest::Named { view, fit } => CameraSpec::Named {
                name: *view,
                fit: nodes(fit),
            },
            CameraRequest::Exact(camera) => CameraSpec::Exact { camera: *camera },
        }),
        hidden: nodes(&request.hide),
        highlight: nodes(&request.highlight),
        color_by: request.color_by,
        section: request.section,
        apart: request.apart.as_ref().and_then(|apart| match apart {
            ApartRequest::Explode(explode) => {
                (!scene.assemblies.is_empty()).then_some(ApartSpec::Explode(*explode))
            }
            ApartRequest::Step { of, step } => {
                let among = of.as_ref().map(|name| nodes(std::slice::from_ref(name)));
                let assembly = assembly_in(scene, among.as_deref())?;
                Some(ApartSpec::Step {
                    assembly,
                    step: *step,
                })
            }
        }),
    };
    (layout, unknown)
}

/// The first assembly of the scene that is one of the nodes `among`, or the first of all.
pub(crate) fn assembly_in(scene: &Scene, among: Option<&[u32]>) -> Option<u32> {
    let mut all = scene.assemblies.iter().map(|a| a.node);
    all.find(|node| among.is_none_or(|nodes| nodes.contains(node)))
}

/// The nodes a name means, without those below another hit (a layout acts on whole trees).
///
/// `file.datum:42`: what the builder calls starting on that line make, through helper
/// functions too; without one there, the innermost call that spans the line. `node:7@3`,
/// `face:2@3`: that step, as long as build 3 is the scene. Anything else is a name: of parts
/// and groups first, of construction steps only when no part has it.
pub(crate) fn select(name: &str, scene: &Scene) -> Vec<u32> {
    if let Some(id) = Id::parse(name) {
        return id.node(scene).into_iter().collect();
    }
    let pick = |wanted: &dyn Fn(&Node) -> bool| topmost(scene, wanted);
    let first_found = |found: Vec<u32>, otherwise: &dyn Fn() -> Vec<u32>| {
        if found.is_empty() {
            otherwise()
        } else {
            found
        }
    };
    if let Some((file, line)) = source_line(name) {
        let starts = |at: &SourceRef| at.line == line && same_file(&at.file, file);
        let found = pick(&|n| {
            n.source.as_ref().is_some_and(starts)
                || n.chain.iter().any(|step| match step {
                    ChainStep::Call { at, .. } => starts(at),
                    ChainStep::Loop { .. } => false,
                })
        });
        return first_found(found, &|| {
            let height = |n: &Node| {
                let at = n.source.as_ref()?;
                (at.line <= line && line <= at.end_line && same_file(&at.file, file))
                    .then(|| at.end_line - at.line)
            };
            let innermost = scene.nodes.iter().filter_map(height).min();
            pick(&|n| innermost.is_some() && height(n) == innermost)
        });
    }
    first_found(
        pick(&|n| n.role != NodeRole::Feature && n.name == name),
        &|| pick(&|n| n.role == NodeRole::Feature && n.name == name),
    )
}

/// `kopf.datum:42` as file and line.
fn source_line(name: &str) -> Option<(&str, u32)> {
    let (file, line) = name.rsplit_once(':')?;
    (file.ends_with(".datum")).then_some((file, line.parse().ok()?))
}

/// Whether `asked` names the file `file`: the same path or the end of it, by whole folders.
fn same_file(file: &str, asked: &str) -> bool {
    let ends = |long: &str, short: &str| {
        long.strip_suffix(short)
            .is_some_and(|rest| rest.is_empty() || rest.ends_with('/'))
    };
    let asked = asked.trim_start_matches("./");
    ends(file, asked) || ends(asked, file)
}

fn topmost(scene: &Scene, wanted: &dyn Fn(&Node) -> bool) -> Vec<u32> {
    // Parents come before children, so one pass knows about everything above.
    let mut covered = vec![false; scene.nodes.len()];
    let mut hits = Vec::new();
    for (i, node) in scene.nodes.iter().enumerate() {
        let above = node
            .parent
            .and_then(|p| covered.get(p as usize).copied())
            .unwrap_or(false);
        let hit = wanted(node);
        if hit && !above {
            hits.push(i as u32);
        }
        covered[i] = above || hit;
    }
    hits
}
