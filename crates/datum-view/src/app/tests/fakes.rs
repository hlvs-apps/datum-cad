use std::cell::RefCell;
use std::collections::{BTreeMap, VecDeque};
use std::rc::Rc;
use std::sync::Arc;

use datum_view_proto::*;

use crate::app::link::{Dial, Wire, WireEvent};
use crate::app::view::View3d;
use crate::scroll::Scrolling;
use crate::viewport::palette;
use crate::viewport::{
    Click, EarlyBodies, Hit, Look, Marked, Pull, PullStep, Snap, ViewportOutput,
};

// ---- the server ------------------------------------------------------------------------

/// What a server knows, and everything it was told.
pub struct FakeServer {
    pub proto: u8,
    pub session: u64,
    pub build: BuildStatus,
    pub scene: Option<Scene>,
    pub layout: Option<Layout>,
    pub messages: Vec<MessageRecord>,
    pub agent: AgentLink,
    pub params: Option<Params>,
    /// So many changes of them came over this connection.
    pub changes: u64,
    /// Messages arrive but are never confirmed.
    pub mute: bool,
    /// Nobody answers the door.
    pub down: bool,
    /// So many of the next chunks lose their end on the way.
    pub cut: usize,
    pub heard: Vec<ClientMsg>,
    pub dials: u32,
    wire: Option<VecDeque<WireEvent>>,
}

pub fn done(generation: u64) -> BuildStatus {
    BuildStatus {
        generation,
        state: BuildState::Done {
            seconds: 1.8,
            triangles: 1204,
            faces_exact: 22,
            faces: 23,
            empty: false,
            warnings: vec![],
        },
        shown: Some(generation),
        finished: Some(generation),
        tried: vec![],
    }
}

/// The word that it comes, its table and its bodies.
pub fn scene_frames(scene: &Scene) -> Vec<Vec<u8>> {
    let file = encode_scene(scene).unwrap();
    let frames = frames(&file).unwrap();
    frames.into_iter().map(<[u8]>::to_vec).collect()
}

impl FakeServer {
    pub fn idle() -> Self {
        FakeServer {
            proto: PROTO_VERSION,
            session: 1,
            build: BuildStatus {
                generation: 0,
                state: BuildState::Idle,
                shown: None,
                finished: None,
                tried: vec![],
            },
            scene: None,
            layout: None,
            messages: vec![],
            agent: AgentLink::Polling,
            params: None,
            changes: 0,
            mute: false,
            down: false,
            cut: 0,
            heard: vec![],
            dials: 0,
            wire: None,
        }
    }

    pub fn with(scene: Scene) -> Self {
        FakeServer {
            build: done(scene.generation),
            scene: Some(scene),
            ..Self::idle()
        }
    }

    pub fn state(state: BuildState, scene: Option<Scene>) -> Self {
        let shown = scene.as_ref().map(|s| s.generation);
        let generation = shown.unwrap_or(0) + 1;
        let finished = match state {
            BuildState::Running { .. } | BuildState::Idle => shown,
            _ => Some(generation),
        };
        FakeServer {
            build: BuildStatus {
                generation,
                state,
                shown,
                finished,
                tried: vec![],
            },
            scene,
            ..Self::idle()
        }
    }

    fn push(&mut self, e: WireEvent) {
        if let Some(w) = &mut self.wire {
            w.push_back(e);
        }
    }

    pub fn say(&mut self, m: ServerMsg) {
        self.push(WireEvent::Text(serde_json::to_string(&m).unwrap()));
    }

    pub fn garbage(&mut self, text: &str) {
        self.push(WireEvent::Text(text.into()));
    }

    /// A finished build, as a server announces it.
    pub fn rebuilt(&mut self, scene: Scene) {
        self.status(done(scene.generation));
        self.send_scene(&scene);
        self.scene = Some(scene);
    }

    /// The same with a value that somebody tries.
    pub fn rebuilt_with(&mut self, scene: Scene, tried: ParamChange) {
        self.status(BuildStatus {
            tried: vec![tried],
            ..done(scene.generation)
        });
        self.send_scene(&scene);
        self.scene = Some(scene);
    }

    /// A build for changed parameters has started.
    pub fn tuning(&mut self) {
        let old = self.build.clone();
        self.status(BuildStatus {
            generation: old.generation + 1,
            state: BuildState::Running {
                trigger: Trigger::Params,
            },
            ..old
        });
    }

    /// It has come to its end, so well.
    pub fn tuned(&mut self) {
        self.rebuilt(super::demo::scene(self.build.generation));
    }

    /// It has failed.
    pub fn failed(&mut self) {
        self.status(BuildStatus {
            state: super::states::rejected(),
            finished: Some(self.build.generation),
            ..self.build.clone()
        });
    }

    /// All of it, as to a page that holds nothing.
    fn send_scene(&mut self, scene: &Scene) {
        for frame in scene_frames(scene) {
            self.frame(frame);
        }
    }

    pub fn frame(&mut self, mut frame: Vec<u8>) {
        if self.cut > 0 && matches!(Frame::read(&frame), Ok(Frame::Chunk(..))) {
            self.cut -= 1;
            frame.truncate(frame.len() / 2);
        }
        self.push(WireEvent::Binary(frame));
    }

    /// A finished body of the build that runs.
    pub fn early(&mut self, part: &str, shape: &Shape) {
        let Packed { id, bytes } = shape.pack().unwrap();
        let word = SceneWord::Early {
            generation: self.build.generation,
            body: Early {
                part: part.into(),
                chunk: id,
                placement: Placement::HERE,
            },
        };
        for frame in [Frame::Chunk(id, &bytes), Frame::Word(word)] {
            self.frame(frame.bytes().unwrap());
        }
    }

    /// The agent opens another design in the running session.
    pub fn open(&mut self, title: &str) {
        self.scene = None;
        self.layout = None;
        self.build = FakeServer::idle().build;
        self.say(ServerMsg::Hello {
            proto: self.proto,
            datum: "0.27".into(),
            title: title.into(),
            session: self.session,
        });
        self.say(ServerMsg::Build(self.build.clone()));
    }

    pub fn status(&mut self, build: BuildStatus) {
        self.say(ServerMsg::Build(build.clone()));
        self.build = build;
    }

    /// The rows as they are after all it has heard.
    pub fn set_params(&mut self, p: Params) {
        let heard = self.changes;
        self.set_params_after(p, heard);
    }

    /// The rows after so many changes.
    pub fn set_params_after(&mut self, p: Params, heard: u64) {
        let p = Params { heard, ..p };
        self.say(ServerMsg::Params {
            params: Some(p.clone()),
        });
        self.params = Some(p);
    }

    pub fn hang_up(&mut self) {
        self.push(WireEvent::Closed("gone".into()));
    }

    /// Another server takes the place of this one.
    pub fn restart(&mut self, other: FakeServer) {
        self.hang_up();
        let wire = self.wire.take();
        *self = FakeServer { wire, ..other };
    }

    fn everything(&mut self) {
        self.say(ServerMsg::Hello {
            proto: self.proto,
            datum: "0.27".into(),
            title: self.scene.as_ref().map_or("", |s| &s.title).into(),
            session: self.session,
        });
        self.say(ServerMsg::Build(self.build.clone()));
        if let Some(s) = &self.scene {
            self.send_scene(&s.clone());
        }
        if let Some(l) = self.layout.clone() {
            self.say(ServerMsg::Layout(l));
        }
        self.say(ServerMsg::Messages {
            all: self.messages.clone(),
        });
        self.say(ServerMsg::Agent { link: self.agent });
        self.say(ServerMsg::Params {
            params: self.params.clone(),
        });
    }

    fn hear(&mut self, m: ClientMsg) {
        self.heard.push(m.clone());
        match m {
            ClientMsg::Hello { .. } => {
                self.changes = 0;
                self.everything();
            }
            ClientMsg::Unusable { again: true, .. } => {
                if let Some(s) = self.scene.clone() {
                    self.send_scene(&s);
                }
            }
            ClientMsg::SetParams { .. } | ClientMsg::ResetParams => self.changes += 1,
            ClientMsg::Send(message) if !self.mute => {
                let known = |r: &MessageRecord| r.message.client_id == message.client_id;
                if self.messages.iter().any(known) {
                    return;
                }
                let record = MessageRecord {
                    id: self.messages.len() as u64 + 1,
                    message,
                    state: MessageState::Queued,
                    replies: vec![],
                    sent_at_generation: None,
                };
                self.messages.push(record.clone());
                self.say(ServerMsg::Message(record));
            }
            _ => {}
        }
    }

    /// The last exact query asked.
    pub fn last_query(&self) -> Option<(u64, u64, Query)> {
        self.heard.iter().rev().find_map(|m| match m {
            ClientMsg::Query {
                request,
                generation,
                query,
            } => Some((*request, *generation, query.clone())),
            _ => None,
        })
    }

    /// Of what it sent these were of no use, and whether the page asked for it once more.
    pub fn unusable(&self) -> Vec<(usize, bool)> {
        let of = |m: &ClientMsg| match m {
            ClientMsg::Unusable { chunks, again } => Some((chunks.len(), *again)),
            _ => None,
        };
        self.heard.iter().filter_map(of).collect()
    }

    pub fn sent(&self) -> Vec<&ViewerMessage> {
        let mut out = Vec::new();
        for m in &self.heard {
            if let ClientMsg::Send(m) = m {
                out.push(m);
            }
        }
        out
    }

    pub fn pins(&self) -> Vec<BTreeMap<String, String>> {
        self.changes_of_pins().map(|(pins, _)| pins).collect()
    }

    /// Which of them came while the user was dragging.
    pub fn live(&self) -> Vec<bool> {
        self.changes_of_pins().map(|(_, live)| live).collect()
    }

    fn changes_of_pins(&self) -> impl Iterator<Item = (BTreeMap<String, String>, bool)> + '_ {
        self.heard.iter().filter_map(|m| match m {
            ClientMsg::SetParams { pins, live, .. } => Some((pins.clone(), *live)),
            _ => None,
        })
    }
}

#[derive(Clone)]
pub struct Server(Rc<RefCell<FakeServer>>);

impl Server {
    pub fn new(s: FakeServer) -> Self {
        Server(Rc::new(RefCell::new(s)))
    }

    pub fn get(&self) -> std::cell::RefMut<'_, FakeServer> {
        self.0.borrow_mut()
    }

    pub fn dial(&self) -> Dial {
        let server = self.clone();
        Box::new(move |_url, _ctx| {
            let mut s = server.get();
            s.dials += 1;
            if s.down {
                return Err("connection refused".into());
            }
            s.wire = Some(VecDeque::from([WireEvent::Opened]));
            drop(s);
            Ok(Box::new(FakeWire(server.clone())) as Box<dyn Wire>)
        })
    }
}

struct FakeWire(Server);

impl Wire for FakeWire {
    fn send(&mut self, text: String) {
        let m = serde_json::from_str(&text).expect("the app speaks the protocol");
        self.0.get().hear(m);
    }

    fn poll(&mut self) -> Option<WireEvent> {
        self.0.get().wire.as_mut()?.pop_front()
    }
}

impl Drop for FakeWire {
    fn drop(&mut self) {
        // The app may drop the socket while the server is being looked at.
        if let Ok(mut s) = self.0 .0.try_borrow_mut() {
            s.wire = None;
        }
    }
}

// ---- the 3D view -----------------------------------------------------------------------

#[derive(Default)]
pub struct Seen {
    pub scene: Option<Arc<Scene>>,
    pub early: Option<EarlyBodies>,
    /// What the pointer does in the next frame.
    next: Option<ViewportOutput>,
    /// What they do with the arrow of the cut, until they let go.
    pull: Option<Pull>,
    pub look: Look,
    pub camera: Option<Camera>,
    pub views: Vec<(NamedView, Vec<u32>)>,
    pub fits: Vec<Vec<u32>>,
    /// How the bodies were told to stand, one after the other.
    pub stands: Vec<Arrangement>,
    /// The build from which on the model is too large for the picture.
    pub outgrown: Option<u64>,
    /// Parts that are moved apart do not all fit into the picture.
    pub cramped: bool,
    /// Real pointer clicks that reached the view.
    pub clicks: u32,
    /// Where the picture was that the last one met.
    pub met: Option<egui::Rect>,
    /// The lowest picture that was drawn.
    pub lowest: Option<f32>,
    pub scrolling: Scrolling,
    /// How often it heard Esc, which puts a cut back that is being dragged.
    pub escapes: usize,
}

#[derive(Clone, Default)]
pub struct View(Rc<RefCell<Seen>>);

impl View {
    pub fn get(&self) -> std::cell::RefMut<'_, Seen> {
        self.0.borrow_mut()
    }

    /// `how`: any of `alt`, `shift`, `double`.
    pub fn click_face(&self, s: &Scene, face: u32, how: &str) {
        let f = &s.faces[face as usize];
        self.click(
            Some(Hit {
                face,
                node: f.node,
                point: f.centroid,
                snap: Snap::Face(face),
                cut: false,
            }),
            how,
        );
    }

    pub fn click(&self, hit: Option<Hit>, how: &str) {
        self.get().next = Some(ViewportOutput {
            hover: hit,
            click: Some(Click {
                hit,
                spot: None,
                label: None,
                alt: how.contains("alt"),
                shift: how.contains("shift"),
                command: how.contains("command"),
                double: how.contains("double"),
            }),
            ..Default::default()
        });
    }
}

impl View {
    /// The pointer is on this one of the early bodies, or clicks it.
    pub fn on_early(&self, node: u32, clicked: bool) {
        self.get().next = Some(ViewportOutput {
            early: Some((node, clicked)),
            ..Default::default()
        });
    }

    /// The user does this with the arrow of the cut.
    pub fn pull(&self, pull: Pull) {
        self.get().pull = Some(pull);
    }
}

/// Draws the scene roughly, so a screenshot looks like something.
pub struct FakeView(pub View);

impl View3d for FakeView {
    fn set_scene(&mut self, scene: Arc<Scene>) {
        let mut v = self.0.get();
        if v.camera.is_none() && !scene.faces.is_empty() {
            let d = [0.62, -0.62, 0.48];
            let target = [60.0, 36.0, 38.0];
            v.camera = Some(Camera {
                eye: std::array::from_fn(|i| target[i] + 400.0 * d[i]),
                target,
                up: [0.0, 0.0, 1.0],
                height: 190.0,
                perspective: false,
            });
        }
        v.scene = Some(scene);
        v.early = None;
    }

    fn set_early(&mut self, bodies: Option<EarlyBodies>) {
        self.0.get().early = bodies;
    }

    fn set_arrangement(&mut self, arrangement: &Arrangement) {
        self.0.get().stands.push(arrangement.clone());
    }

    fn ui(&mut self, ui: &mut egui::Ui, look: &Look) -> ViewportOutput {
        let (rect, r) = ui.allocate_exact_size(ui.available_size(), egui::Sense::click_and_drag());
        let mut v = self.0.get();
        v.look = look.clone();
        v.clicks += u32::from(r.clicked());
        v.met = r.clicked().then_some(rect).or(v.met);
        v.lowest = Some(rect.height().min(v.lowest.unwrap_or(f32::INFINITY)));
        v.escapes += usize::from(ui.input(|i| i.key_pressed(egui::Key::Escape)));
        if let (Some(s), Some(c)) = (&v.scene, &v.camera) {
            let stands = v.stands.last().cloned().unwrap_or_default();
            picture(ui, rect, s, c, look, &stands);
        }
        let pull = v.pull;
        v.pull = pull.filter(|p| p.step == PullStep::Held);
        ViewportOutput {
            pull,
            ..v.next.take().unwrap_or_default()
        }
    }

    fn camera(&self) -> Option<Camera> {
        self.0.get().camera
    }

    fn heads_for(&self) -> Option<Camera> {
        self.camera()
    }

    fn set_camera(&mut self, camera: Camera) {
        self.0.get().camera = Some(camera);
    }

    fn look_from(&mut self, view: NamedView, nodes: &[u32], _look: &Look) {
        self.0.get().views.push((view, nodes.to_vec()));
    }

    fn fit(&mut self, nodes: &[u32], _look: &Look) {
        self.0.get().fits.push(nodes.to_vec());
    }

    fn shows_all(&self, _look: &Look) -> bool {
        let v = self.0.get();
        let now = v.scene.as_ref().map_or(0, |s| s.generation);
        let apart = v.cramped && v.stands.last().is_some_and(Arrangement::displaces);
        v.outgrown.is_none_or(|from| now < from) && !apart
    }

    fn shows_clear(&self, look: &Look) -> bool {
        self.shows_all(look)
    }

    fn set_scrolling(&mut self, scrolling: Scrolling) {
        self.0.get().scrolling = scrolling;
    }
}

/// Flat shaded triangles, far ones first.
fn picture(
    ui: &egui::Ui,
    rect: egui::Rect,
    s: &Scene,
    c: &Camera,
    look: &Look,
    stands: &Arrangement,
) {
    let poses = stands.by_node(s);
    use crate::app::geo::{cross, dot, sub, unit};
    let back = unit(sub(c.eye, c.target)).unwrap();
    let right = unit(cross(c.up, back)).unwrap();
    let up = cross(back, right);
    let scale = f64::from(rect.height()) / c.height;
    let project = |p: [f64; 3]| {
        let d = sub(p, c.target);
        rect.center() + egui::vec2((dot(d, right) * scale) as f32, -(dot(d, up) * scale) as f32)
    };
    let colors = palette::node_colors(s, look.color_by);
    let wide = |p: [f32; 3]| p.map(f64::from);
    let gone = |n: u32| {
        let hides = |i: &u32| look.hidden.contains(i) || stands.hidden.contains(i);
        s.path(n).iter().any(hides)
    };
    let marked = |list: &[Marked], f: u32| {
        list.iter().any(|m| match m {
            Marked::Node(n) => s.is_below(s.faces[f as usize].node, *n),
            Marked::Face(g) => *g == f,
            _ => false,
        })
    };
    let mut tris: Vec<(f64, [egui::Pos2; 3], egui::Color32)> = Vec::new();
    for (t, f) in s.mesh.triangles.iter().zip(&s.mesh.triangle_face) {
        let node = s.faces[*f as usize].node;
        let pose = poses[node as usize].unwrap_or(Pose::STILL);
        let p = t.map(|v| pose.point(wide(s.mesh.positions[v as usize])));
        let n = pose.direction(wide(s.mesh.normals[t[0] as usize]));
        let mid: [f64; 3] = std::array::from_fn(|i| (p[0][i] + p[1][i] + p[2][i]) / 3.0);
        if gone(node) || dot(n, back) < 0.0 {
            continue;
        }
        if look.section.is_some_and(|c| dot(c.normal, mid) > c.offset) {
            continue;
        }
        let light = 0.55 + 0.45 * dot(n, unit([0.3, -0.5, 0.8]).unwrap()).max(0.0);
        let base = if look.stale {
            [130, 132, 136]
        } else if marked(&look.selected, *f) {
            [90, 162, 255]
        } else if s.path(node).iter().any(|i| stands.marked.contains(i)) {
            [232, 176, 75]
        } else {
            colors[node as usize]
        };
        let c = base.map(|c| (f64::from(c) * light) as u8);
        tris.push((
            dot(mid, back),
            p.map(project),
            egui::Color32::from_rgb(c[0], c[1], c[2]),
        ));
    }
    tris.sort_by(|a, b| a.0.total_cmp(&b.0));
    let painter = ui.painter().with_clip_rect(rect);
    for (_, p, c) in tris {
        painter.add(egui::Shape::convex_polygon(
            p.to_vec(),
            c,
            egui::Stroke::new(0.6, c),
        ));
    }
    for d in &look.dimensions {
        let (a, b) = (project(d.points[0]), project(d.points[d.points.len() - 1]));
        painter.line_segment([a, b], egui::Stroke::new(2.0, egui::Color32::YELLOW));
        let font = egui::FontId::proportional(14.0);
        let at = a.lerp(b, 0.5) - egui::vec2(0.0, 12.0);
        painter.text(
            at,
            egui::Align2::CENTER_CENTER,
            &d.text,
            font,
            egui::Color32::YELLOW,
        );
    }
}
