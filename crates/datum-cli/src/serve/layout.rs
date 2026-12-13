//! The agent's layout: names and source lines, resolved to the nodes of one scene.

use datum_view_proto::{CameraSpec, ChainStep, Layout, Node, NodeRole, Scene, SourceRef};

use super::handle::{CameraRequest, LayoutRequest};

/// The layout for this scene and the names that match nothing in it, each once.
pub(super) fn resolve(request: &LayoutRequest, scene: &Scene) -> (Layout, Vec<String>) {
    let mut unknown: Vec<String> = Vec::new();
    let mut nodes = |names: &[String]| {
        let mut found: Vec<u32> = Vec::new();
        for name in names {
            let hits = select(name, scene);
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
    };
    (layout, unknown)
}

/// The nodes a name means, without those below another hit (a layout acts on whole trees).
///
/// `file.datum:42`: what the builder calls starting on that line make, through helper
/// functions too; without one there, the innermost call that spans the line. Anything else is
/// a name: of parts and groups first, of construction steps only when no part has it.
pub(crate) fn select(name: &str, scene: &Scene) -> Vec<u32> {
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
