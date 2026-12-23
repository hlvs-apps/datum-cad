//! `user_view`: the pictures of what the user saw, each with a text that says all of it.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use std::sync::Arc;

use datum_view_proto::{
    MessageRecord, NodeRole, PickContext, PickScope, Scene, ViewState, ViewerMessage,
};
use serde_json::{json, Value};

use super::names::{face_id, node_id};
use super::text;
use super::tools::{share, tried_json, Picture, Reply, Tried};
use crate::display::user_view::{
    displaced, draw, moments, pick_color, Drawn, Entry, Moment, NoPicture, Owner, Seen, Why,
};

/// So many colours are explained, as for `render`.
const LISTED: usize = 40;

/// So many pictures are in one answer.
const MOST: usize = 8;

/// How many pictures there are of a message.
pub fn count(message: &ViewerMessage) -> usize {
    moments(message).len()
}

/// The builds the pictures `which` are of.
pub fn builds(message: &ViewerMessage, which: Range<usize>) -> Vec<u64> {
    let all = moments(message);
    all[which].iter().map(|(_, build, _)| *build).collect()
}

/// The pictures one answer has, counted from 0, when the agent asks for them from `first` on.
pub fn which(record: &MessageRecord, first: Option<usize>) -> Result<Range<usize>, String> {
    let count = count(&record.message);
    let first = first.unwrap_or(1);
    if !(1..=count).contains(&first) {
        return Err(format!(
            "message {} has {count} pictures, counted from 1: there is no picture {first}",
            record.id
        ));
    }
    Ok(first - 1..count.min(first - 1 + MOST))
}

/// The answer about message `record`, with the pictures `which`. `scenes`: the builds it is
/// about, as far as they are still there. `now`: the build on screen. `tried`: the values the user
/// tried in the builds that are drawn.
pub fn reply(
    record: &MessageRecord,
    scenes: &BTreeMap<u64, Arc<Scene>>,
    others: bool,
    which: Range<usize>,
    now: Option<u64>,
    tried: &Tried,
) -> Result<Reply, String> {
    let m = &record.message;
    let moments = moments(m);
    let count = moments.len();
    let all = draw(m, scenes, others, which.clone());
    let alike = same_colours(&all, scenes);
    let drawn = all.pictures;
    if drawn.iter().all(Result::is_err) && drawn.len() == count {
        let why: Vec<NoPicture> = drawn.into_iter().filter_map(Result::err).collect();
        return Err(none_at_all(record, &why));
    }
    let drawn_builds: BTreeSet<u64> = drawn.iter().flatten().map(|s| s.scene.generation).collect();
    let mut head = String::new();
    for build in &drawn_builds {
        if let Some(said) = tried.get(build).and_then(|v| text::tried(*build, v)) {
            head.push_str(&format!("{said}\n"));
        }
    }
    head.push_str(&match m.text.trim() {
        "" => format!("Message {}: values from the parameter panel.", record.id),
        text => format!("Message {}: \"{text}\".", record.id),
    });
    head.push_str(&match m.picks.len() {
        0 => format!(
            " Nothing was selected, so {} is the user's view when they sent it, with everything \
             they saw.",
            if count > 1 { "the first" } else { "this" }
        ),
        1 => " What the user saw when they clicked.".to_string(),
        n => format!(" What the user saw at each of their {n} clicks, in that order."),
    });
    if count > m.picks.len().max(1) {
        head.push_str(" Then what they saw when they measured, on a build the others do not show.");
    }
    if count > 1 {
        head.push_str(&format!(
            " {alike}; what made it is said at the first one that shows it."
        ));
    }
    if which.len() < count {
        head.push_str(&format!(
            " There are {count} pictures; these are {} to {}.",
            which.start + 1,
            which.end
        ));
        if which.end < count {
            head.push_str(&format!(
                " LEFT OUT: the rest, from user_view(message_id = {}, first = {}) on.",
                record.id,
                which.end + 1
            ));
        }
    }
    if !m.picks.is_empty() {
        head.push_str(&if others {
            " Everything they saw is drawn.".to_string()
        } else {
            format!(
                " Only the parts they selected something in are drawn; user_view(message_id = \
                 {}, others = true) draws everything they saw.",
                record.id
            )
        });
    }
    let mut data = Vec::new();
    let mut pictures = Vec::new();
    let mut told = BTreeSet::new();
    for (i, drawn) in which.zip(drawn) {
        let (said, facts) = match &drawn {
            Ok(seen) => (
                picture_text(m, i, &moments, seen, now, &mut told),
                picture_json(i, seen, now),
            ),
            Err(why) => (
                format!(
                    "Picture {} of {count}: {}",
                    i + 1,
                    no_picture(moments[i].0, why)
                ),
                json!({"picture": i + 1, "missing": true}),
            ),
        };
        data.push(facts);
        let png = match drawn {
            Ok(seen) => {
                Some((seen.canvas.png()).map_err(|e| format!("a picture cannot be encoded: {e}"))?)
            }
            Err(_) => None,
        };
        pictures.push(Picture { text: said, png });
    }
    let data = json!({
        "message_id": record.id,
        "others": others,
        "pictures_in_all": count,
        "pictures": data,
        "tried": tried_json(tried, drawn_builds),
    });
    let mut reply = Reply::ok(head, data);
    reply.pictures = pictures;
    Ok(reply)
}

/// What can be said of a colour that is in several pictures.
fn same_colours(drawn: &Drawn, scenes: &BTreeMap<u64, Arc<Scene>>) -> String {
    let mut said = "The same thing has the same colour in every picture".to_string();
    if drawn.builds.len() < 2 {
        return said;
    }
    let builds = listed(drawn.builds.iter().map(u64::to_string).collect());
    said.push_str(&format!(
        ", in builds {builds} as far as it could be recognised"
    ));
    if !drawn.not_in_all.is_empty() {
        const NAMED: usize = 10;
        let mut names: Vec<String> = (drawn.not_in_all.iter())
            .filter_map(|(build, node)| Some((build, node, scenes.get(build)?)))
            .map(|(build, node, scene)| format!("{} of build {build}", in_part(scene, *node)))
            .collect();
        // The holes of one loop.
        names.dedup();
        if names.len() > NAMED {
            let more = names.split_off(NAMED).len();
            names.push(format!("{more} more"));
        }
        said.push_str(&format!(
            " (not found in {}: {})",
            if drawn.builds.len() == 2 {
                "the other"
            } else {
                "all of them"
            },
            names.join(", ")
        ));
    }
    said
}

/// `4, 5 and 8`.
fn listed(mut words: Vec<String>) -> String {
    match words.pop() {
        Some(last) if !words.is_empty() => format!("{} and {last}", words.join(", ")),
        last => last.unwrap_or_default(),
    }
}

/// `bore in plate`.
fn in_part(scene: &Scene, node: u32) -> String {
    match scene.part_of(node).filter(|p| *p != node) {
        Some(part) => format!("{} in {}", name(scene, node), name(scene, part)),
        None => name(scene, node),
    }
}

/// `build 4`, if it is one of this session's.
fn called(build: u64) -> String {
    match build {
        0 => "a build of an earlier session".to_string(),
        n => format!("build {n}"),
    }
}

fn no_picture(moment: Moment, why: &NoPicture) -> String {
    let did = match moment {
        Moment::Pick(_) => "clicked on",
        Moment::Send => "looked at",
        Moment::Measured(_) => "measured on",
    };
    match why {
        NoPicture::Gone(build) => format!(
            "none. The user {did} {}, and its geometry is not kept any more: it is while \
             they write about it and until the message is answered, but not when their page was \
             closed or lost its connection in between.",
            called(*build)
        ),
        NoPicture::Empty => "none. The 3D view showed nothing at that moment.".to_string(),
    }
}

fn none_at_all(record: &MessageRecord, why: &[NoPicture]) -> String {
    let mut builds: Vec<String> = (why.iter())
        .filter_map(|w| match w {
            NoPicture::Gone(build) => Some(called(*build)),
            NoPicture::Empty => None,
        })
        .collect();
    builds.dedup();
    if builds.is_empty() {
        return format!(
            "there is no picture for message {}: the 3D view showed nothing when it was sent",
            record.id
        );
    }
    let answered = match record.state {
        datum_view_proto::MessageState::Answered => "The message is answered and the",
        _ => "The",
    };
    format!(
        "there is no picture for message {}. {answered} design was rebuilt since, and the geometry \
         of {}, on which the user clicked, is not kept any more. What was selected is still \
         in the message: go by its source line and names, or call render for the design as it is \
         now",
        record.id,
        listed(builds)
    )
}

/// `red, first pick`.
fn nth(i: usize) -> String {
    const WORDS: [&str; 6] = ["first", "second", "third", "fourth", "fifth", "sixth"];
    match WORDS.get(i) {
        Some(word) => format!("{word} pick"),
        None => format!("pick {}", i + 1),
    }
}

/// What was picked, as short as it can be told from others: `bore_hole (i = 2) in plate`.
fn picked(scene: &Scene, p: &PickContext) -> String {
    let Some(node) = p.path.last() else {
        return "something".to_string();
    };
    let mut name = match p.scope {
        PickScope::Face => format!("a face of {}", node.name),
        PickScope::Part | PickScope::Feature => node.name.clone(),
    };
    let alike = scene.nodes.iter().filter(|n| n.name == node.name).count();
    let mut which: Vec<String> = text::pass(&node.chain).into_iter().collect();
    which.extend(node.copy.map(|c| format!("copy {}", c + 1)));
    if alike > 1 && !which.is_empty() {
        name.push_str(&format!(" ({})", which.join(", ")));
    }
    let part = p.path.iter().rev().find(|n| n.role == NodeRole::Part);
    if let Some(part) = part.filter(|q| !std::ptr::eq(*q, node)) {
        name.push_str(&format!(" in {}", part.name));
    }
    name
}

/// `measurement 1 (25.00 mm)`.
fn length(message: &ViewerMessage, i: usize) -> String {
    let shown = message.measurements.get(i).map_or("", |m| &m.shown);
    format!("measurement {} ({shown})", i + 1)
}

/// Everything there is to say about picture `i`. `told`: the nodes of which builds an earlier
/// picture has explained; a call chain of a big machine is long.
fn picture_text(
    message: &ViewerMessage,
    i: usize,
    moments: &[(Moment, u64, Option<&ViewState>)],
    seen: &Seen,
    now: Option<u64>,
    told: &mut BTreeSet<(u64, u32)>,
) -> String {
    let picks = &message.picks[..];
    let scene = &*seen.scene;
    let build = scene.generation;
    let mut lines = Vec::new();
    let (moment, _, view) = moments[i];
    let mut title = format!(
        "Picture {} of {}: what the user saw when they ",
        i + 1,
        moments.len()
    );
    let pick = match moment {
        Moment::Pick(i) => picks.get(i),
        _ => None,
    };
    match (moment, pick) {
        (Moment::Measured(i), _) => title.push_str(&format!(
            "attached {}, with everything they saw",
            length(message, i)
        )),
        (_, None) => title.push_str("sent the message"),
        (_, Some(p)) => {
            let how = if p.point.is_some() {
                "clicked"
            } else {
                "selected"
            };
            title.push_str(&format!(
                "{how} {} ({}, {})",
                picked(scene, p),
                pick_color(i),
                nth(i)
            ));
            title.push_str(&match (p.point, seen.clicked) {
                (None, _) => "; chosen in the tree, so there is no click to mark".to_string(),
                (Some(_), None) => "; the click is outside this picture".to_string(),
                (Some(_), Some([x, y])) => {
                    let on = match seen.on_cut_of {
                        Some(body) => format!(", on the cut surface of {}", name(scene, body)),
                        None => String::new(),
                    };
                    format!("; clicked at pixel ({x}, {y}){on}, where the ring with the cross is")
                }
            });
        }
    }
    lines.push(format!("{title}."));
    let then = match moment {
        Moment::Pick(_) => "the one they clicked on",
        Moment::Send => "the one they looked at",
        Moment::Measured(_) => "the one they measured on",
    };
    lines.push(match now {
        Some(now) if now == build => format!("It shows build {build}, the one on screen."),
        Some(now) => format!("It shows build {build}, {then}; on screen is build {now} now."),
        None => format!("It shows build {build}, {then}; no scene is on screen now."),
    });
    // That at Send is told with the message, but where things are drawn belongs to the picture.
    if let Some(view) = view.filter(|v| moment != Moment::Send || v.apart.is_some()) {
        lines.push(format!("The user's view then: {}.", text::view(view)));
    }
    if displaced(view) {
        lines.push(
            "The parts are drawn where the user saw them. Positions in the message are those in \
             the assembled design."
                .to_string(),
        );
    }
    if !seen.marked.is_empty() {
        let names = seen.marked.iter().map(|n| name(scene, *n)).collect();
        lines.push(format!(
            "The step is about what has a thick black outline: {}.",
            listed(names)
        ));
    }
    let lengths = seen.measured.iter().map(|i| length(message, *i));
    let lengths: Vec<String> = lengths.collect();
    if !lengths.is_empty() {
        lines.push(format!(
            "Black with a white rim and a dot at each point is what they measured: {}.",
            listed(lengths)
        ));
    }
    for (j, d) in message.measurements.iter().enumerate() {
        if seen.measured.contains(&j) {
            continue;
        }
        let shows_it = |(_, b, v): &(_, u64, _)| *b == d.generation && !displaced(*v);
        let there = moments.iter().position(shows_it);
        let why = match there {
            _ if d.generation == build && d.line.is_empty() => "no line belongs to it".to_string(),
            Some(k) if d.generation == build && displaced(view) => format!(
                "it was taken between parts in their places, see picture {}",
                k + 1
            ),
            None if d.generation == build => {
                "it was taken between parts in their places, and here they are apart".to_string()
            }
            _ if d.generation == build => "it is outside the view".to_string(),
            Some(k) => format!("taken on build {}, see picture {}", d.generation, k + 1),
            None => format!("taken on {}", called(d.generation)),
        };
        lines.push(format!(
            "NOT IN THIS PICTURE: {}: {why}.",
            length(message, j)
        ));
    }
    for (j, why) in &seen.missing {
        lines.push(format!(
            "NOT IN THIS PICTURE: {} ({}, {}): {}.",
            picks.get(*j).map_or_else(String::new, |p| picked(scene, p)),
            pick_color(*j),
            nth(*j),
            reason(scene, why)
        ));
    }
    for (j, why) in &seen.uncovered {
        lines.push(format!(
            "The user could not see {} ({}) from here: {}. This picture leaves that out.",
            picks.get(*j).map_or_else(String::new, |p| picked(scene, p)),
            pick_color(*j),
            reason(scene, why)
        ));
    }
    lines.push(
        "Colours (white is the background, thin black lines are the borders of faces):".to_string(),
    );
    let all: u64 = seen.legend.iter().map(|e| e.pixels).sum();
    for e in seen.legend.iter().take(LISTED) {
        lines.push(format!("  {}", entry_text(seen, e, all, now, told)));
    }
    if seen.legend.len() > LISTED {
        lines.push(format!("  … and {} more", seen.legend.len() - LISTED));
    }
    lines.join("\n")
}

fn entry_text(
    seen: &Seen,
    e: &Entry,
    all: u64,
    now: Option<u64>,
    told: &mut BTreeSet<(u64, u32)>,
) -> String {
    let scene = &*seen.scene;
    let mut line = format!("{} ({})  ", e.color, e.hex);
    let percent = format!("  {} %", text::num(share(e.pixels, all)));
    if e.owner == Owner::Cut {
        let own = |b: &&u32| {
            !seen.legend.iter().any(|e| {
                matches!(e.owner, Owner::Pick(_)) && scene.is_below(**b, e.node) && e.face.is_none()
            })
        };
        let parts: Vec<String> = (seen.cut.iter().filter(own))
            .take(LISTED)
            .map(|b| name(scene, *b))
            .collect();
        line.push_str(&format!(
            "cut material, where the cut plane goes through: {}{percent}",
            parts.join(", ")
        ));
        return line;
    }
    if let Owner::Pick(i) = e.owner {
        line.push_str(&format!("{}: ", nth(i).to_uppercase()));
        if e.face.is_some() {
            line.push_str("the picked face of ");
        }
    }
    line.push_str(&in_part(scene, e.node));
    // Ids of an older build are refused everywhere.
    if now == Some(scene.generation) {
        let id = match e.face {
            Some(face) => face_id(face, scene.generation),
            None => node_id(e.node, scene.generation),
        };
        line.push_str(&format!("  {id}"));
    }
    if let Some(n) = scene.nodes.get(e.node as usize) {
        if let Some(s) = &n.source {
            line.push_str(&format!("  {}", text::place(s)));
        }
        let first = told.insert((scene.generation, e.node));
        if let Some(c) = text::chain(&n.chain).filter(|_| first) {
            line.push_str(&format!(", made by {c}"));
        }
    }
    line.push_str(&percent);
    if e.wider {
        line.push_str("  less than 3 pixels wide here, so it is drawn wider than it is");
    }
    if !e.same_color_as.is_empty() {
        let same: Vec<String> = e.same_color_as.iter().map(|n| name(scene, *n)).collect();
        line.push_str(&format!("  SAME COLOUR AS {}", same.join(", ")));
    }
    line
}

fn name(scene: &Scene, node: u32) -> String {
    (scene.nodes.get(node as usize)).map_or_else(|| "?".to_string(), |n| n.name.clone())
}

fn reason(scene: &Scene, why: &Why) -> String {
    match why {
        Why::NotThere(build) => format!(
            "it was clicked on build {build}, and nothing in build {} is surely the same",
            scene.generation
        ),
        Why::Gone(build) => format!(
            "it was clicked on {}, and the geometry of that build is not kept any more, so it \
             could not be looked for here",
            called(*build)
        ),
        Why::Same(other) => format!(
            "it is the same thing as the {}, which has the colour ({})",
            nth(*other),
            pick_color(*other)
        ),
        Why::HiddenByUser => "the user had hidden it".to_string(),
        Why::NotInYet => "it comes in a later step of the mounting".to_string(),
        Why::CutAway => "the cut takes it away".to_string(),
        Why::OutsideTheView => "it is outside the view".to_string(),
        Why::EdgeOn => "it is seen edge-on, or smaller than a pixel".to_string(),
        Why::Nothing => "no face of it is left in the finished part".to_string(),
        Why::Behind(nodes) if nodes.is_empty() => "something is in front of it".to_string(),
        Why::Behind(nodes) => {
            let names: Vec<String> = nodes.iter().map(|n| name(scene, *n)).collect();
            format!("it is behind {}", names.join(", "))
        }
    }
}

fn picture_json(i: usize, seen: &Seen, now: Option<u64>) -> Value {
    let build = seen.scene.generation;
    json!({
        "picture": i + 1,
        "build": build,
        "on_screen": now == Some(build),
        "size": [seen.canvas.width, seen.canvas.height],
        "clicked_at_pixel": seen.clicked,
        "measurements": seen.measured.iter().map(|i| i + 1).collect::<Vec<_>>(),
        "not_in_it": seen.missing.iter().map(|(i, _)| i + 1).collect::<Vec<_>>(),
    })
}
