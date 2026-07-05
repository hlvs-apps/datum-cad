//! The eframe application: a side table of every tunable argument, a 3D orbit view,
//! and the three 2D feature plans — live-rebuilt on a background thread as you tune.

use crate::raster::Camera;
use crate::session::{build_render, placed_dims, PlacedDim, RenderData};
use crate::view2d::paint_plan;
use crate::view3d;
use datum_core::ast::Program;
use datum_core::configure::{render_wrapper, ArgModel};
use datum_core::diag::{Diagnostic, Severity};
use datum_core::ir::Provenance;
use datum_core::units::{Dimension, Quantity};
use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Coarser-than-export meshing for snappy live preview.
const PREVIEW_DEFLECTION: f64 = 0.4;
/// Debounce window so dragging a value does not spawn a build per pixel.
const DEBOUNCE: Duration = Duration::from_millis(250);

type RebuildMsg = (u64, Result<RenderData, Vec<Diagnostic>>);

/// A single-entry cache of the heavy per-frame plan layout — the placed dimensions for
/// each view plus the on-plan param set — keyed on the applied build generation and the
/// integer-px plan-panel size. `placed_dims` (a fixed-point step solve, heavier since
/// Lane A) and `on_plan()` are otherwise recomputed every egui frame (clones + BTreeMaps).
/// Refilled lazily on a miss in the paint path: a window resize changes the viewport with
/// NO rebuild message, so paint — the only place the panel size is known — is the correct
/// fill site.
struct PlanCache {
    key: (u64, (u32, u32)),
    /// Placed dims per view, aligned with the applied build's `RenderData::views`.
    placed: Vec<Vec<PlacedDim>>,
    on_plan: BTreeSet<String>,
}

/// The set of arg names that drive a `Direct` (editable) dimension on any plan.
fn compute_on_plan(rd: &RenderData) -> BTreeSet<String> {
    let mut set = BTreeSet::new();
    for v in &rd.views {
        for d in &v.dims {
            if let Provenance::Direct { param } = &d.provenance {
                set.insert(param.clone());
            }
        }
    }
    set
}

pub struct ConfigureApp {
    program: Arc<Program>,
    fn_name: String,
    output: PathBuf,
    model: ArgModel,
    /// Current value per row (display units: Length=mm, Angle=deg, Count=count),
    /// aligned with `model.rows`.
    display: Vec<f64>,

    last_good: Option<RenderData>,
    status: String,
    errors: Vec<String>,
    cam: Camera,
    /// The cached 3D texture + whether it must be re-rasterized (camera/mesh changed).
    tex3d: Option<egui::TextureHandle>,
    dirty3d: bool,
    /// Whether the 3D view was being orbited/zoomed on the previous frame — so the
    /// interacting→idle transition can force one full-res re-raster (drag-tier B1).
    was_interacting3d: bool,
    /// Per-(generation, viewport) cache of the plan layout + on-plan set (B3).
    plan_cache: Option<PlanCache>,
    /// The argument currently being edited via a clicked plan dimension, if any.
    editing: Option<String>,

    tx: Sender<RebuildMsg>,
    rx: Receiver<RebuildMsg>,
    generation: u64,
    applied: u64,
    in_flight: bool,
    dirty: bool,
    last_edit: Instant,
}

impl ConfigureApp {
    pub fn new(program: Arc<Program>, fn_name: String, output: PathBuf, model: ArgModel) -> Self {
        // Seed each row's display value from its default (or 0 when none).
        let display = model
            .rows
            .iter()
            .map(|r| r.default.map(|q| to_display(q, r.dim)).unwrap_or(0.0))
            .collect();
        let (tx, rx) = channel();
        let mut app = ConfigureApp {
            program,
            fn_name,
            output,
            model,
            display,
            last_good: None,
            status: "building…".to_string(),
            errors: Vec::new(),
            cam: Camera::default(),
            tex3d: None,
            dirty3d: true,
            was_interacting3d: false,
            plan_cache: None,
            editing: None,
            tx,
            rx,
            generation: 0,
            applied: 0,
            in_flight: false,
            dirty: false,
            last_edit: Instant::now(),
        };
        app.spawn_rebuild();
        app
    }

    /// The pinned argument map from the current display values.
    fn pinned(&self) -> BTreeMap<String, Quantity> {
        self.model
            .rows
            .iter()
            .zip(&self.display)
            .map(|(r, &v)| (r.name.clone(), from_display(v, r.dim)))
            .collect()
    }

    fn spawn_rebuild(&mut self) {
        self.generation += 1;
        let generation = self.generation;
        let program = self.program.clone();
        let fn_name = self.fn_name.clone();
        let pinned = self.pinned();
        let tx = self.tx.clone();
        self.in_flight = true;
        std::thread::spawn(move || {
            let r = build_render(&program, &fn_name, &pinned, PREVIEW_DEFLECTION);
            let _ = tx.send((generation, r));
        });
    }

    fn drain_results(&mut self) {
        while let Ok((generation, result)) = self.rx.try_recv() {
            if generation < self.applied {
                continue; // a stale build superseded by a newer one
            }
            self.applied = generation;
            if generation == self.generation {
                self.in_flight = false;
            }
            match result {
                Ok(rd) => {
                    self.last_good = Some(rd);
                    self.errors.clear();
                    self.status = "up to date".to_string();
                    self.dirty3d = true; // a new mesh — re-rasterize the 3D view
                }
                Err(diags) => {
                    self.errors = diags
                        .iter()
                        .filter(|d| d.severity == Severity::Error)
                        .map(|d| match &d.code {
                            Some(c) => format!("[{c}] {}", d.message),
                            None => d.message.clone(),
                        })
                        .collect();
                    self.status = "last valid build shown".to_string();
                }
            }
        }
    }

    /// The set of arg names that drive a `Direct` (editable) dimension on a plan, from
    /// the current last-good build (used when the layout cache is cold or stale).
    fn on_plan(&self) -> BTreeSet<String> {
        match &self.last_good {
            Some(rd) => compute_on_plan(rd),
            None => BTreeSet::new(),
        }
    }

    fn save(&mut self) {
        let text = render_wrapper(&self.model, &self.pinned());
        match std::fs::write(&self.output, &text) {
            Ok(()) => self.status = format!("saved {}", self.output.display()),
            Err(e) => self.status = format!("save failed: {e}"),
        }
    }
}

impl eframe::App for ConfigureApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.drain_results();
        // Debounced rebuild after the last edit settles.
        if self.dirty && !self.in_flight && self.last_edit.elapsed() >= DEBOUNCE {
            self.dirty = false;
            self.spawn_rebuild();
        }
        if self.in_flight || self.dirty {
            ctx.request_repaint_after(Duration::from_millis(80));
        }

        // The side-table ● tags read the on-plan set from the layout cache when it
        // matches the applied build (filled in the paint path below); a direct scan runs
        // only on a cold/just-applied frame.
        let on_plan: BTreeSet<String> = match &self.plan_cache {
            Some(c) if c.key.0 == self.applied => c.on_plan.clone(),
            _ => self.on_plan(),
        };

        egui::SidePanel::right("configure_table")
            .default_width(320.0)
            .show(ctx, |ui| {
                ui.heading(format!("{}()", self.model.fn_name));
                ui.label("Tune any argument — the views rebuild live.");
                ui.separator();

                let mut changed = false;
                egui::ScrollArea::vertical().show(ui, |ui| {
                    egui::Grid::new("args")
                        .num_columns(3)
                        .striped(true)
                        .show(ui, |ui| {
                            for (i, row) in self.model.rows.iter().enumerate() {
                                let tag = if on_plan.contains(&row.name) { "●" } else { " " };
                                ui.label(tag);
                                ui.label(&row.name);
                                let resp = ui.add(
                                    egui::DragValue::new(&mut self.display[i])
                                        .speed(unit_speed(row.dim))
                                        .suffix(unit_suffix(row.dim)),
                                );
                                if resp.changed() {
                                    changed = true;
                                }
                                ui.end_row();
                            }
                        });
                });
                if changed {
                    self.dirty = true;
                    self.last_edit = Instant::now();
                }

                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("Save wrapper").clicked() {
                        self.save();
                    }
                    if ui.button("Reset defaults").clicked() {
                        for (i, row) in self.model.rows.iter().enumerate() {
                            self.display[i] =
                                row.default.map(|q| to_display(q, row.dim)).unwrap_or(0.0);
                        }
                        self.dirty = true;
                        self.last_edit = Instant::now();
                    }
                });
                ui.label(format!("→ {}", self.output.display()));
                ui.separator();
                ui.label(&self.status);
                for e in &self.errors {
                    ui.colored_label(egui::Color32::from_rgb(190, 60, 50), e);
                }
            });

        egui::CentralPanel::default().show(ctx, |ui| {
            let full = ui.available_size();
            let h3d = full.y * 0.56;

            // 3D viewport (orbit on drag, zoom on scroll), z-buffer-rasterized to a
            // texture so the surface is gap-free.
            let (resp, painter) =
                ui.allocate_painter(egui::vec2(full.x, h3d), egui::Sense::drag());
            let drag = resp.drag_delta();
            if drag.x != 0.0 || drag.y != 0.0 {
                self.cam.yaw += drag.x * 0.01;
                self.cam.pitch = (self.cam.pitch + drag.y * 0.01).clamp(-1.5, 1.5);
                self.dirty3d = true;
            }
            let mut scrolled = false;
            if resp.hovered() {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                if scroll != 0.0 {
                    self.cam.zoom = (self.cam.zoom * (1.0 + scroll * 0.001)).clamp(0.1, 10.0);
                    self.dirty3d = true;
                    scrolled = true;
                }
            }
            // Actively manipulating the 3D view this frame ⇒ render the reduced drag tier.
            let interacting3d = resp.dragged() || scrolled;
            // On the interacting→idle transition, force exactly one full-res re-raster.
            if self.was_interacting3d && !interacting3d {
                self.dirty3d = true;
            }
            self.was_interacting3d = interacting3d;
            // Keep the frame loop alive while interacting so the release re-raster lands.
            if interacting3d {
                ctx.request_repaint();
            }
            match self.last_good.as_ref() {
                Some(rd) => {
                    view3d::show(
                        ui,
                        resp.rect,
                        &rd.mesh,
                        &self.cam,
                        &mut self.tex3d,
                        self.dirty3d,
                        interacting3d,
                    );
                    self.dirty3d = false;
                }
                None => {
                    painter.rect_filled(resp.rect, 4.0, egui::Color32::from_gray(238));
                    painter.text(
                        resp.rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "building…",
                        egui::FontId::proportional(16.0),
                        egui::Color32::from_gray(120),
                    );
                }
            }

            ui.add_space(4.0);
            // The three feature plans, side by side. A clicked dimension label returns
            // its argument, which opens the inline editor.
            let mut plan_click: Option<String> = None;
            if let Some(rd) = self.last_good.as_ref() {
                let n = rd.views.len().max(1);
                let gap = 6.0;
                let pw = (ui.available_width() - gap * (n as f32 - 1.0)) / n as f32;
                let ph = ui.available_height();
                // Refill the layout cache on a (generation, size) miss — a resize changes
                // the viewport with no rebuild message, so this paint-path fill is the
                // only correct site. The heavy `placed_dims` then runs once per key.
                let key = (self.applied, (pw.round().max(0.0) as u32, ph.round().max(0.0) as u32));
                if self.plan_cache.as_ref().map(|c| c.key) != Some(key) {
                    let vp = (pw as f64, ph as f64);
                    let placed: Vec<Vec<PlacedDim>> =
                        rd.views.iter().map(|v| placed_dims(v, vp)).collect();
                    let on_plan = compute_on_plan(rd);
                    self.plan_cache = Some(PlanCache {
                        key,
                        placed,
                        on_plan,
                    });
                }
                let cache = self.plan_cache.as_ref().expect("cache filled on miss above");
                ui.horizontal(|ui| {
                    for (v, placed) in rd.views.iter().zip(&cache.placed) {
                        let (_id, r) = ui.allocate_space(egui::vec2(pw, ph));
                        if let Some(p) = paint_plan(ui, r, v, placed) {
                            plan_click = Some(p);
                        }
                    }
                });
            }
            if plan_click.is_some() {
                self.editing = plan_click;
            }
        });

        // Inline editor for a dimension clicked on a plan: a floating field for that
        // argument (the same value the side table edits), so you tune it on the drawing.
        if let Some(param) = self.editing.clone() {
            match self.model.rows.iter().position(|r| r.name == param) {
                Some(i) => {
                    let dim = self.model.rows[i].dim;
                    let mut open = true;
                    let mut done = false;
                    egui::Window::new(format!("edit  {param}"))
                        .collapsible(false)
                        .resizable(false)
                        .open(&mut open)
                        .show(ctx, |ui| {
                            let resp = ui.add(
                                egui::DragValue::new(&mut self.display[i])
                                    .speed(unit_speed(dim))
                                    .suffix(unit_suffix(dim)),
                            );
                            if resp.changed() {
                                self.dirty = true;
                                self.last_edit = Instant::now();
                            }
                            if ui.button("done").clicked() {
                                done = true;
                            }
                        });
                    if done || !open {
                        self.editing = None;
                    }
                }
                None => self.editing = None,
            }
        }
    }
}

fn to_display(q: Quantity, dim: Dimension) -> f64 {
    match dim {
        Dimension::Angle => q.value * 180.0 / std::f64::consts::PI,
        _ => q.value,
    }
}

fn from_display(v: f64, dim: Dimension) -> Quantity {
    match dim {
        Dimension::Length => Quantity::mm(v),
        Dimension::Angle => Quantity::rad(v * std::f64::consts::PI / 180.0),
        Dimension::Count | Dimension::Dimensionless => Quantity::count(v),
    }
}

fn unit_suffix(dim: Dimension) -> &'static str {
    match dim {
        Dimension::Length => " mm",
        Dimension::Angle => "°",
        Dimension::Count | Dimension::Dimensionless => "",
    }
}

fn unit_speed(dim: Dimension) -> f64 {
    match dim {
        Dimension::Length => 0.1,
        Dimension::Angle => 0.5,
        Dimension::Count | Dimension::Dimensionless => 1.0,
    }
}
