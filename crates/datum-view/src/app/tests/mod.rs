//! The app against a small but honest server (it answers a hello with its whole state and
//! takes every message once) and a 3D view that hits what the test says it hits.

mod connection;
mod cutting;
mod demo;
mod early;
mod fakes;
mod full_screen;
mod measuring;
mod messaging;
mod model_only;
mod mounting;
mod panels;
pub(in crate::app) mod parameters;
mod picking;
mod pointing;
mod shots;
mod states;
mod touch;
mod tree_panel;

use std::cell::Cell;
use std::rc::Rc;
use std::sync::Arc;

use datum_view_proto::*;
use egui_kittest::kittest::{NodeT, Queryable};
use egui_kittest::Harness;

use super::link::Link;
use super::{theme, ViewerApp};
use fakes::{FakeServer, FakeView, Server, View};

/// The app, its server and its 3D view.
struct Rig {
    h: Harness<'static, ViewerApp>,
    server: Server,
    view: View,
    /// How long the tab was hidden, seconds. egui does not count that.
    hidden: Rc<Cell<f64>>,
}

impl Rig {
    fn new(server: FakeServer) -> Rig {
        Self::sized(server, [1280.0, 800.0], egui::Theme::Dark)
    }

    fn sized(server: FakeServer, size: [f32; 2], theme: egui::Theme) -> Rig {
        Self::started(server, size, theme, None)
    }

    /// `unsent`: what the page before this one left.
    fn started(
        server: FakeServer,
        size: [f32; 2],
        theme: egui::Theme,
        unsent: Option<&str>,
    ) -> Rig {
        let server = Server::new(server);
        let view = View::default();
        let hidden = Rc::new(Cell::new(0.0));
        let mut app = ViewerApp::with(
            Link::new("ws://test/ws".into(), server.dial()),
            Box::new(FakeView(view.clone())),
            {
                let hidden = hidden.clone();
                Box::new(move |ctx| ctx.input(|i| i.time) + hidden.get())
            },
            "tab".into(),
        );
        if let Some(unsent) = unsent {
            app.take_up(unsent);
        }
        let h = Harness::builder()
            .with_size(size)
            .with_theme(theme)
            .with_context_setup(theme::install)
            .build_ui_state(
                |ui, app: &mut ViewerApp| {
                    app.listen(ui.ctx());
                    app.window(ui);
                },
                app,
            );
        let mut rig = Rig {
            h,
            server,
            view,
            hidden,
        };
        rig.settle();
        rig
    }

    /// On a touch screen of this size.
    fn touched(server: FakeServer, size: [f32; 2], theme: egui::Theme) -> Rig {
        let mut rig = Self::sized(server, size, theme);
        let ctx = rig.h.ctx.clone();
        rig.app_mut().use_fingers(&ctx, true);
        rig.settle();
        rig
    }

    /// With the demo design built and shown.
    fn ready() -> Rig {
        Self::new(FakeServer::with(demo::scene(12)))
    }

    /// A few frames; spinners and countdowns never come to rest, so no waiting for that.
    fn settle(&mut self) {
        for _ in 0..4 {
            self.h.step();
        }
        // In every state every control has a name a screen reader can say.
        self.h.check_accessibility();
    }

    /// The tab is in the background: nothing is drawn, and a timer runs the rest once a second.
    fn hide(&mut self, seconds: u32) {
        for _ in 0..seconds {
            self.hidden.set(self.hidden.get() + 1.0);
            let (ctx, app) = (self.h.ctx.clone(), self.h.state_mut());
            let _ = ctx.run_logic(&egui::RawInput::default(), |ctx| app.listen(ctx));
        }
    }

    fn app(&self) -> &ViewerApp {
        self.h.state()
    }

    fn app_mut(&mut self) -> &mut ViewerApp {
        self.h.state_mut()
    }

    fn click(&mut self, label: &str) {
        self.h.get_by_label(label).click();
        self.settle();
    }

    /// Move the mouse there and leave it for a moment.
    fn point_at(&mut self, at: egui::Pos2) {
        self.h.hover_at(at);
        self.settle();
    }

    /// Press and release where the mouse is, each in a frame of its own.
    fn mouse_click(&mut self, at: egui::Pos2) {
        self.h.drag_at(at);
        self.h.step();
        self.h.drop_at(at);
        self.settle();
    }

    fn key(&mut self, key: egui::Key) {
        self.h.key_press(key);
        self.settle();
    }

    /// Type over what stands in the field one is in, a key at a time.
    fn type_over(&mut self, text: &str) {
        self.h
            .key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
        self.settle();
        for c in text.chars() {
            self.h.event(egui::Event::Text(c.into()));
            self.settle();
        }
    }

    fn type_message(&mut self, text: &str) {
        self.h.get_by_label("Message to the agent").focus();
        self.h.step();
        self.h.get_by_label("Message to the agent").type_text(text);
        self.settle();
    }

    /// Whether some text on screen contains `part`.
    fn says(&self, part: &str) -> bool {
        self.h.query_all_by_label_contains(part).next().is_some()
    }

    #[track_caller]
    fn must_say(&self, part: &str) {
        assert!(self.says(part), "nothing says {part:?}:\n{:#?}", self.h);
    }

    fn scene(&self) -> Arc<Scene> {
        self.app().scene.clone().expect("a scene is shown")
    }

    /// The node called `name`, the `nth` of them.
    fn node(&self, name: &str, nth: usize) -> u32 {
        demo::node(&self.scene(), name, nth)
    }

    /// A click in the 3D view on a face of that node.
    fn hit(&mut self, name: &str, nth: usize, how: &str) {
        let scene = self.scene();
        let node = demo::node(&scene, name, nth);
        self.view
            .click_face(&scene, demo::face_of(&scene, node), how);
        self.settle();
    }

    /// The questions the app has taken back.
    fn cancelled(&self) -> Vec<u64> {
        let server = self.server.get();
        let request = |m: &ClientMsg| match m {
            ClientMsg::Cancel { request } => Some(*request),
            _ => None,
        };
        server.heard.iter().filter_map(request).collect()
    }

    /// The names of the selected nodes, with `face` for a single face.
    fn selected(&self) -> Vec<String> {
        self.app()
            .selection
            .picks
            .iter()
            .map(|p| match p.scope {
                PickScope::Face => format!("face of {}", p.context.path.last().unwrap().name),
                _ => p.context.path.last().unwrap().name.clone(),
            })
            .collect()
    }
}
