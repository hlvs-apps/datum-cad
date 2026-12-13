//! The 3D view on its own, with a made-up scene.
//!
//! ```sh
//! cargo run -p datum-view --example viewport                # a window
//! cargo run -p datum-view --example viewport -- --shots DIR # PNGs, without a window
//! ```

mod demo;
mod headless;

use std::collections::BTreeSet;
use std::path::Path;
use std::sync::Arc;

use datum_view::viewport::{Dimension, Look, Marked, Viewport};
use datum_view_proto::{ColorBy, NamedView, NodeRole, Scene, SectionPlane};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match &args[..] {
        [] => window(),
        [flag, dir] if flag == "--shots" => shots(Path::new(dir)),
        _ => Err("usage: viewport [--shots DIR]".into()),
    }
}

fn find(scene: &Scene, name: &str) -> u32 {
    let at = scene.nodes.iter().position(|n| n.name == name);
    at.unwrap_or_else(|| panic!("the demo scene has a {name}")) as u32
}

/// Named looks at the demo scene, for the PNGs.
fn looks(scene: &Scene) -> Vec<(&'static str, NamedView, Look)> {
    let base = Look::default();
    let cut = |normal, offset| Some(SectionPlane { normal, offset });
    vec![
        ("iso", NamedView::Iso, base.clone()),
        ("front", NamedView::Front, base.clone()),
        (
            "section",
            NamedView::Iso,
            Look {
                section: cut([0.0, -1.0, 0.0], 0.0),
                ..base.clone()
            },
        ),
        (
            "section_top",
            NamedView::Top,
            Look {
                section: cut([0.0, 0.0, 1.0], 17.0),
                ..base.clone()
            },
        ),
        (
            "selected",
            NamedView::Iso,
            Look {
                selected: vec![Marked::Node(find(scene, "shaft"))],
                hovered: Some(Marked::Node(find(scene, "m6_screw"))),
                highlight: BTreeSet::from([find(scene, "window")]),
                ..base.clone()
            },
        ),
        (
            "features",
            NamedView::Iso,
            Look {
                color_by: ColorBy::Feature,
                hidden: BTreeSet::from([find(scene, "wheel")]),
                ..base.clone()
            },
        ),
        (
            "measure",
            NamedView::Iso,
            Look {
                color_by: ColorBy::Plain,
                dimensions: vec![
                    Dimension {
                        a: [-62.0, -38.0, 12.0],
                        b: [62.0, -38.0, 12.0],
                        text: "124.00 mm".into(),
                    },
                    Dimension {
                        a: [42.0, -29.5, 26.0],
                        b: [42.0, -29.5, 12.0],
                        text: "14.00".into(),
                    },
                ],
                selected: vec![
                    Marked::Point([-62.0, -38.0, 12.0]),
                    Marked::Point([62.0, -38.0, 12.0]),
                    Marked::Edge(scene.edges.iter().position(|e| e.count > 60).unwrap_or(0) as u32),
                ],
                ..base.clone()
            },
        ),
        (
            "stale",
            NamedView::Iso,
            Look {
                stale: true,
                selected: vec![Marked::Node(find(scene, "shaft_bore"))],
                ..base
            },
        ),
    ]
}

fn shots(dir: &Path) -> Result<(), Box<dyn std::error::Error>> {
    std::fs::create_dir_all(dir)?;
    let scene = Arc::new(demo::machine());
    for dark in [false, true] {
        let theme = if dark { "dark" } else { "light" };
        let mut h = headless::Headless::new([1400, 900], 1.0, dark)?;
        for (name, from, look) in looks(&scene) {
            let mut view = Viewport::new();
            view.attach_gpu(h.state.clone());
            view.set_scene(scene.clone());
            view.look_from(from, &[], &Look::default());
            let path = dir.join(format!("{name}_{theme}.png"));
            h.settle(&mut view, &look).save(&path)?;
            println!("{}", path.display());
        }
    }
    let info = headless::Headless::new([64, 64], 1.0, true)?
        .state
        .adapter
        .get_info();
    println!("drawn by {} ({:?})", info.name, info.backend);
    Ok(())
}

fn window() -> Result<(), Box<dyn std::error::Error>> {
    eframe::run_native(
        "datum viewport",
        eframe::NativeOptions::default(),
        Box::new(|cc| {
            let mut view = Viewport::new();
            if let Some(state) = &cc.wgpu_render_state {
                view.attach_gpu(state.clone());
            }
            let scene = Arc::new(demo::machine());
            view.set_scene(scene.clone());
            Ok(Box::new(Demo {
                scene,
                view,
                look: Look::default(),
                axis: 1,
                offset: 0.0,
            }))
        }),
    )?;
    Ok(())
}

struct Demo {
    scene: Arc<Scene>,
    view: Viewport,
    look: Look,
    axis: usize,
    offset: f64,
}

impl eframe::App for Demo {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        ui.horizontal(|ui| {
            egui::widgets::global_theme_preference_buttons(ui);
            for (name, view) in [
                ("Fit", NamedView::Iso),
                ("Front", NamedView::Front),
                ("Top", NamedView::Top),
                ("Right", NamedView::Right),
            ] {
                if ui.button(name).clicked() {
                    self.view.look_from(view, &[], &self.look);
                }
            }
            if let Some(mut c) = self.view.camera() {
                if ui.checkbox(&mut c.perspective, "Perspective").changed() {
                    self.view.set_camera(c);
                }
            }
            for (name, by) in [
                ("Parts", ColorBy::Part),
                ("Steps", ColorBy::Feature),
                ("Plain", ColorBy::Plain),
            ] {
                ui.selectable_value(&mut self.look.color_by, by, name);
            }
            ui.checkbox(&mut self.look.stale, "Stale");
            let mut cut = self.look.section.is_some();
            ui.checkbox(&mut cut, "Section");
            if cut {
                for (k, name) in ["X", "Y", "Z"].into_iter().enumerate() {
                    ui.selectable_value(&mut self.axis, k, name);
                }
                ui.add(egui::Slider::new(&mut self.offset, -75.0..=90.0));
            }
            self.look.section = cut.then(|| {
                let mut normal = [0.0; 3];
                normal[self.axis] = 1.0;
                SectionPlane {
                    normal,
                    offset: self.offset,
                }
            });
            if ui.button("Show all").clicked() {
                self.look.hidden.clear();
            }
            ui.label("Alt: one face · double click: hide the part");
        });
        let out = self.view.ui(ui, &self.look);
        self.look.hovered = out.hover.map(|h| Marked::Node(h.node));
        if let Some(click) = out.click {
            self.look.selected = match click.hit {
                Some(h) if click.alt => vec![Marked::Face(h.face)],
                Some(h) => vec![Marked::Node(h.node)],
                None => vec![],
            };
            if let Some(h) = click.hit.filter(|_| click.double) {
                let part = self.scene.part_of(h.node);
                self.look.hidden.extend(part);
                debug_assert!(
                    part.is_none_or(|p| self.scene.nodes[p as usize].role == NodeRole::Part)
                );
            }
        }
    }
}
