//! The 3D view on its own, with a made-up scene.
//!
//! ```sh
//! cargo run -p datum-view --example viewport                # a window
//! cargo run -p datum-view --example viewport -- --shots DIR # PNGs, without a window
//! cargo run -p datum-view --example viewport --release -- --measure 1000000 # timings
//! ```

mod demo;
mod headless;

use std::collections::BTreeSet;
use std::path::Path;
use std::sync::Arc;

use datum_view::viewport::plane::Plane;
use datum_view::viewport::{Dimension, Grid, Look, Marked, Viewport};
use datum_view_proto::{ColorBy, NamedView, NodeRole, Scene, SectionPlane};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match &args[..] {
        [] => window(),
        [flag, dir] if flag == "--shots" => shots(Path::new(dir)),
        [flag, n] if flag == "--measure" => measure(n.parse()?),
        _ => Err("usage: viewport [--shots DIR | --measure TRIANGLES]".into()),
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
                        points: vec![[-62.0, -38.0, 12.0], [62.0, -38.0, 12.0]],
                        text: "124.00 mm".into(),
                        ..Dimension::default()
                    },
                    Dimension {
                        points: vec![[42.0, -29.5, 26.0], [42.0, -29.5, 12.0]],
                        text: "14.00".into(),
                        ..Dimension::default()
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
            "grid",
            NamedView::Iso,
            Look {
                grid: Plane::of_view(NamedView::Top, [0.0; 3]).map(|plane| Grid {
                    plane,
                    name: "Top".into(),
                    on_top: false,
                }),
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
            if name == "iso" {
                // The same from close by, in perspective, on a screen with fine pixels.
                let mut c = view.camera().ok_or("the view was framed")?;
                c.perspective = true;
                c.height *= 0.55;
                view.set_camera(c);
                h.pixels_per_point = 2.0;
                let path = dir.join(format!("perspective_{theme}.png"));
                h.settle(&mut view, &look).save(&path)?;
                h.pixels_per_point = 1.0;
                println!("{}", path.display());
            }
        }
    }
    let info = headless::Headless::new([64, 64], 1.0, true)?
        .state
        .adapter
        .get_info();
    println!("drawn by {} ({:?})", info.name, info.backend);
    Ok(())
}

/// What a frame costs with a big scene: the time of the whole frame in milliseconds,
/// reading the picture back not included.
fn measure(triangles: usize) -> Result<(), Box<dyn std::error::Error>> {
    let scene = Arc::new(demo::field(triangles));
    println!(
        "{} triangles, {} faces, {} edges, {} nodes",
        scene.mesh.triangles.len(),
        scene.faces.len(),
        scene.edges.len(),
        scene.nodes.len()
    );
    let mut h = headless::Headless::new([1600, 1000], 1.0, true)?;
    println!("drawn by {}", h.state.adapter.get_info().name);
    let start = std::time::Instant::now();
    let mut view = Viewport::new();
    view.set_scene(scene.clone());
    let built = start.elapsed();
    view.attach_gpu(h.state.clone());
    println!(
        "scene prepared in {} ms, uploaded in {} ms",
        built.as_millis(),
        (start.elapsed() - built).as_millis()
    );

    let mut look = Look::default();
    h.settle(&mut view, &look);
    let mut report = |what: &str, step: &mut dyn FnMut(usize, &mut Look) -> Vec<egui::Event>| {
        let mut ms: Vec<f64> = (0..200)
            .map(|i| {
                let events = step(i, &mut look);
                let (out, spent) = h.time(&mut view, &look, events);
                if what.starts_with("hover") {
                    look.hovered = out.hover.map(|h| Marked::Node(h.node));
                }
                spent.as_secs_f64() * 1e3
            })
            .collect();
        ms.sort_by(f64::total_cmp);
        println!("{what:<28} median {:6.2}  99 % {:6.2}", ms[100], ms[198]);
    };
    let spot = |i: usize| {
        // Somewhere else in the picture every time.
        let t = i as f32;
        egui::pos2(200.0 + (t * 37.7) % 1200.0, 150.0 + (t * 61.3) % 700.0)
    };
    report("at rest", &mut |_, _| vec![]);
    report("pointer moved, only picked", &mut |i, _| {
        vec![egui::Event::PointerMoved(spot(i))]
    });
    report("hover, always elsewhere", &mut |i, _| {
        vec![egui::Event::PointerMoved(spot(i))]
    });
    report("zoom", &mut |i, look| {
        look.hovered = None;
        vec![egui::Event::Zoom(if i % 40 < 20 {
            1.05
        } else {
            1.0 / 1.05
        })]
    });
    report("cut plane dragged", &mut |i, look| {
        look.section = Some(SectionPlane {
            normal: [0.0, -1.0, 0.0],
            offset: -400.0 - i as f64,
        });
        vec![]
    });
    report("hover over the cut", &mut |i, _| {
        vec![egui::Event::PointerMoved(spot(i))]
    });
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
