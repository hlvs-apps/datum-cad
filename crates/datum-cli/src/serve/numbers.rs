//! The numbers in a message from a page are checked here, once, when it comes in. Whatever draws
//! or looks them up later counts on them. The viewer itself never sends one that is refused, but
//! whoever reaches the port can send anything. (Those of an exact query are checked by the
//! process that answers it, which gets them from the agent too.)

use datum_view_proto::{
    Apart, Camera, SectionPlane, ViewState, ViewerMessage, MAX_MEASUREMENTS, MAX_PARAMETERS,
    MAX_PICKS,
};

/// How wide or high a 3D view can be, points.
const WIDEST: f64 = 100_000.0;

/// Nothing is farther from anything than this, mm. A design is at most 10 km from the origin,
/// and the camera goes 50 times its size away.
const FARTHEST: f64 = 1e12;

/// The longest path anybody clicks together.
const MOST_ENDS: usize = 1000;

/// How many nodes and faces a build has.
#[derive(Clone, Copy, Debug)]
pub(super) struct Counts {
    pub nodes: usize,
    pub faces: usize,
}

/// `Err`: what is wrong. `counts`: of a build that is still there. `newest`: the last build that
/// was started.
pub(super) fn check(
    m: &ViewerMessage,
    newest: u64,
    counts: impl Fn(u64) -> Option<Counts>,
) -> Result<(), String> {
    if m.picks.len() > MAX_PICKS {
        let many = m.picks.len();
        return Err(format!(
            "{many} things are selected, at most {MAX_PICKS} are allowed"
        ));
    }
    if m.measurements.len() > MAX_MEASUREMENTS {
        let many = m.measurements.len();
        return Err(format!(
            "{many} measurements are attached, at most {MAX_MEASUREMENTS} are allowed"
        ));
    }
    if m.parameters.len() > MAX_PARAMETERS {
        let many = m.parameters.len();
        return Err(format!(
            "{many} values are sent, at most {MAX_PARAMETERS} are allowed"
        ));
    }
    let build = |generation: u64| match generation > newest {
        true => Err(format!("there is no build {generation}")),
        false => Ok(counts(generation)),
    };
    let view = |v: &ViewState| {
        let counts = build(v.generation)?;
        check_view(v, counts).map_err(|why| format!("a view of build {}: {why}", v.generation))
    };
    view(&m.view)?;
    for p in &m.picks {
        let of = p.generation;
        if let Some(there) = build(of)? {
            let face = p.face_index.is_none_or(|f| (f as usize) < there.faces);
            if p.node as usize >= there.nodes || !face {
                return Err(format!("what is selected is not in build {of}"));
            }
        }
        if !p.point.iter().all(near) {
            return Err(format!("a click on build {of} is too far away"));
        }
        if let Some(v) = &p.view {
            if v.generation != of {
                let seen = v.generation;
                return Err(format!("a click on build {of} in a view of build {seen}"));
            }
            view(v)?;
        }
    }
    for d in &m.measurements {
        let of = d.generation;
        build(of)?;
        if let Some(v) = &d.view {
            if v.generation != of {
                let seen = v.generation;
                return Err(format!("measured on build {of} in a view of build {seen}"));
            }
            view(v)?;
        }
        if d.ends.len().max(d.line.len()) > MOST_ENDS {
            return Err(format!("a measurement has more than {MOST_ENDS} points"));
        }
        let mut places = d.ends.iter().filter_map(|e| e.at.as_ref()).chain(&d.line);
        if !places.all(near) {
            return Err("a point of a measurement is too far away".to_string());
        }
    }
    Ok(())
}

fn check_view(v: &ViewState, counts: Option<Counts>) -> Result<(), &'static str> {
    if !v.size.iter().all(|s| (0.0..=WIDEST).contains(s)) {
        return Err("its size is no size of a window");
    }
    if !v.camera.as_ref().is_none_or(looks_somewhere) {
        return Err("its camera looks nowhere");
    }
    if !v.section.as_ref().is_none_or(cuts) {
        return Err("its cut is no plane");
    }
    let hidden = &v.hidden_nodes;
    let known =
        |c: Counts| hidden.len() <= c.nodes && hidden.iter().all(|n| (*n as usize) < c.nodes);
    if !counts.is_none_or(known) {
        return Err("it hides what is not there");
    }
    let nodes = counts.map_or(u32::MAX as usize, |c| c.nodes);
    let stands = |a: &Apart| a.check(nodes).is_ok();
    if !v.apart.as_deref().is_none_or(stands) {
        return Err("its parts stand nowhere");
    }
    Ok(())
}

fn near(v: &[f64; 3]) -> bool {
    v.iter().all(|x| x.abs() <= FARTHEST)
}

fn length(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// Its eye is not where it looks, and up is not where it looks either.
fn looks_somewhere(c: &Camera) -> bool {
    let back: [f64; 3] = std::array::from_fn(|k| c.eye[k] - c.target[k]);
    let [a, b] = [c.up, back].map(|v| v.map(|x| x / length(v)));
    let across = [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
    [c.eye, c.target, c.up].iter().all(near)
        && (1e-9..=FARTHEST).contains(&c.height)
        && length(back) >= 1e-9
        && length(across) >= 1e-9
}

fn cuts(p: &SectionPlane) -> bool {
    near(&p.normal) && length(p.normal) >= 1e-9 && p.offset.abs() <= FARTHEST
}
