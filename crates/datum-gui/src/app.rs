//! The eframe application: a side table of every tunable argument, a 3D orbit view,
//! and the three 2D feature plans — live-rebuilt on a background thread as you tune.

use crate::raster::Camera;
use crate::session::{build_render, placed_dims, PlacedDim, RenderData, PREVIEW_VIEWS};
use crate::view2d::paint_plan;
use crate::view3d;
use datum_core::ast::Program;
use datum_core::configure::{display_unit, render_wrapper, ArgModel, ArgRow};
use datum_core::diag::{Diagnostic, Severity};
use datum_core::draw::ViewDir;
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
/// the SELECTED view plus the on-plan param set — keyed on the applied build generation,
/// the selected view index, and the integer-px plan-panel size. `placed_dims` (a
/// fixed-point step solve, heavier since Lane A) and `on_plan()` are otherwise recomputed
/// every egui frame (clones + BTreeMaps). Refilled lazily on a miss in the paint path: a
/// window resize OR a view switch changes what is drawn with NO rebuild message, so paint
/// — the only place the panel size + selection are known — is the correct fill site.
struct PlanCache {
    key: (u64, usize, (u32, u32)),
    /// Placed dims for the selected view (`RenderData::views[selected_view]`).
    placed: Vec<PlacedDim>,
    /// On-plan param set — view-INDEPENDENT (computed over all views), so it stays valid
    /// across a view switch and only the `(applied, view, size)` key gates a refill.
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
    /// The printer calibration every rebuild uses (LANGUAGE.md §11.4).
    calibration: datum_core::calibration::Calibration,
    fn_name: String,
    output: PathBuf,
    model: ArgModel,
    /// Current value per row, in the row's display unit (`configure::display_unit`:
    /// Length=mm, Angle=deg, Force=N, Stress=MPa, Mass=kg, …; Count/ratio bare),
    /// aligned with `model.rows`.
    display: Vec<f64>,
    /// Whether each row is PINNED (its value is frozen and written to the wrapper),
    /// aligned with `model.rows`. An unpinned DERIVED row follows its formula live —
    /// it is omitted from [`Self::pinned_args`] so its default drives — and its
    /// display refreshes from the build's `resolved_args` each rebuild.
    pinned: Vec<bool>,
    /// The `generation` at which the user last touched (edited/pinned) each row —
    /// the edit-race guard (V16). A build only refreshes `display[i]` from
    /// `resolved_args` when `edit_stamp[i] <= (that build's generation)`, so a value
    /// the user changed WHILE the build was in flight is never clobbered by it.
    edit_stamp: Vec<u64>,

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
    /// Per-(generation, view, viewport) cache of the plan layout + on-plan set (B3).
    plan_cache: Option<PlanCache>,
    /// Which of the three plans (`PREVIEW_VIEWS` / `RenderData::views` — Front/Top/Right)
    /// the 2D area shows. ONE plan at a time, at the full central width, so a dimensioned
    /// plan has room for the part outline AND its vertical-label column (three side-by-side
    /// plans never did). A Front/Top/Right selector row above the plan drives it.
    selected_view: usize,

    tx: Sender<RebuildMsg>,
    rx: Receiver<RebuildMsg>,
    generation: u64,
    applied: u64,
    in_flight: bool,
    dirty: bool,
    last_edit: Instant,
}

impl ConfigureApp {
    pub fn new(
        program: Arc<Program>,
        fn_name: String,
        output: PathBuf,
        model: ArgModel,
        seed: Option<BTreeMap<String, Quantity>>,
        calibration: datum_core::calibration::Calibration,
    ) -> Self {
        // Seed each row from an existing wrapper's pins when present, else the free/
        // derived/required default pattern:
        //  - a SEEDED row → pinned at its saved value;
        //  - a free row (`!derived && default.is_some()`) → pinned at its default;
        //  - a derived row → unpinned/live (follows its formula);
        //  - a required row (no default) → unpinned, seeded to 0 and badge-flagged.
        let seed = seed.unwrap_or_default();
        let mut display = Vec::with_capacity(model.rows.len());
        let mut pinned = Vec::with_capacity(model.rows.len());
        for row in &model.rows {
            match seed.get(&row.name) {
                Some(q) => {
                    display.push(to_display(*q, row.dim));
                    pinned.push(true);
                }
                None => {
                    display.push(row.default.map(|q| to_display(q, row.dim)).unwrap_or(0.0));
                    pinned.push(initial_pin(row));
                }
            }
        }
        let edit_stamp = vec![0u64; model.rows.len()];
        let (tx, rx) = channel();
        let mut app = ConfigureApp {
            program,
            calibration,
            fn_name,
            output,
            model,
            display,
            pinned,
            edit_stamp,
            last_good: None,
            status: "building…".to_string(),
            errors: Vec::new(),
            cam: Camera::default(),
            tex3d: None,
            dirty3d: true,
            was_interacting3d: false,
            plan_cache: None,
            // Open on TOP — the plan whose concentric widths the user tunes most; falls
            // back to the first view if PREVIEW_VIEWS is ever reordered.
            selected_view: PREVIEW_VIEWS
                .iter()
                .position(|v| *v == ViewDir::Top)
                .unwrap_or(0),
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

    /// The argument map sent to `build_render` (and written by [`Self::save`]):
    /// ONLY the pinned rows. An unpinned derived row is OMITTED so its default (the
    /// formula) drives — this is what makes "edit the lips distance, the rest follows"
    /// work. A pure function of `(rows, display, pinned)` so it is unit-testable.
    fn pinned_args(&self) -> BTreeMap<String, Quantity> {
        pinned_args(&self.model, &self.display, &self.pinned)
    }

    fn spawn_rebuild(&mut self) {
        self.generation += 1;
        let generation = self.generation;
        let program = self.program.clone();
        let calibration = self.calibration.clone();
        let fn_name = self.fn_name.clone();
        let pinned = self.pinned_args();
        let tx = self.tx.clone();
        self.in_flight = true;
        std::thread::spawn(move || {
            let r = build_render(
                &program,
                &fn_name,
                &pinned,
                PREVIEW_DEFLECTION,
                &calibration,
            );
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
                    // Refresh each UNPINNED row's display to the value its formula
                    // now yields (`resolved_args`), so a derived row shows live. The
                    // edit-race guard (V16): skip a row the user touched AFTER this
                    // build was spawned (`edit_stamp > generation`), so an in-flight
                    // build never clobbers a fresher edit.
                    for i in 0..self.model.rows.len() {
                        if !should_refresh(self.pinned[i], self.edit_stamp[i], generation) {
                            continue;
                        }
                        let name = &self.model.rows[i].name;
                        let dim = self.model.rows[i].dim;
                        if let Some(q) = rd.resolved_args.get(name) {
                            // Round to a clean drawing precision so f64 arithmetic
                            // noise (e.g. 25.1 + 0.4) never renders as a 17-digit label.
                            self.display[i] = snap_display(to_display(*q, dim), dim);
                        }
                    }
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
        let text = render_wrapper(&self.model, &self.pinned_args());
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

                let mut dirtied = false;
                egui::ScrollArea::vertical().show(ui, |ui| {
                    egui::Grid::new("args")
                        .num_columns(3)
                        .striped(true)
                        .show(ui, |ui| {
                            for i in 0..self.model.rows.len() {
                                // Row facts into locals so the mutable field edits
                                // below do not fight the `self.model` borrow.
                                let name = self.model.rows[i].name.clone();
                                let dim = self.model.rows[i].dim;
                                let derived = self.model.rows[i].derived;
                                let required = self.model.rows[i].is_required();
                                let formula = self.model.rows[i].formula.clone();

                                // Pin toggle: ON freezes the current value into the
                                // wrapper; OFF reverts a derived row to live (it
                                // refreshes from `resolved_args` on the next rebuild).
                                let mut pin = self.pinned[i];
                                let pin_resp = ui.checkbox(&mut pin, "").on_hover_text(if pin {
                                    "pinned"
                                } else {
                                    "live — follows its default"
                                });
                                if pin_resp.changed() {
                                    self.pinned[i] = pin;
                                    self.edit_stamp[i] = self.generation;
                                    dirtied = true;
                                }

                                // Name, with the on-plan ● tag and a `required` badge
                                // while an unset required row still needs a value.
                                ui.horizontal(|ui| {
                                    let tag = if on_plan.contains(&name) { "●" } else { " " };
                                    ui.label(tag);
                                    ui.label(&name);
                                    if required && !self.pinned[i] {
                                        ui.colored_label(
                                            egui::Color32::from_rgb(200, 60, 50),
                                            "required",
                                        );
                                    }
                                });

                                // Value: an unpinned DERIVED row is DIMMED (muted text)
                                // with its formula as a hover tooltip; editing it takes
                                // control (pins the row).
                                let dimmed = derived && !self.pinned[i];
                                let resp = ui
                                    .scope(|ui| {
                                        if dimmed {
                                            let muted = ui.visuals().weak_text_color();
                                            ui.visuals_mut().override_text_color = Some(muted);
                                        }
                                        ui.add(
                                            egui::DragValue::new(&mut self.display[i])
                                                .speed(unit_speed(dim))
                                                .suffix(unit_suffix(dim)),
                                        )
                                    })
                                    .inner;
                                let resp = match &formula {
                                    Some(f) => resp.on_hover_text(f),
                                    None => resp,
                                };
                                if resp.changed() {
                                    self.pinned[i] = true;
                                    self.edit_stamp[i] = self.generation;
                                    dirtied = true;
                                }
                                ui.end_row();
                            }
                        });
                });
                if dirtied {
                    self.dirty = true;
                    self.last_edit = Instant::now();
                }

                ui.separator();
                // Save is BLOCKED while any required row is unset (unpinned): the
                // wrapper would omit it and the part could not build.
                let unset_required: Vec<String> = (0..self.model.rows.len())
                    .filter(|&i| self.model.rows[i].is_required() && !self.pinned[i])
                    .map(|i| self.model.rows[i].name.clone())
                    .collect();
                let can_save = unset_required.is_empty();
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(can_save, egui::Button::new("Save wrapper"))
                        .clicked()
                    {
                        self.save();
                    }
                    if ui.button("Reset defaults").clicked() {
                        for i in 0..self.model.rows.len() {
                            self.display[i] = self.model.rows[i]
                                .default
                                .map(|q| to_display(q, self.model.rows[i].dim))
                                .unwrap_or(0.0);
                            self.pinned[i] = initial_pin(&self.model.rows[i]);
                            self.edit_stamp[i] = self.generation;
                        }
                        self.dirty = true;
                        self.last_edit = Instant::now();
                    }
                });
                if !can_save {
                    ui.colored_label(
                        egui::Color32::from_rgb(200, 60, 50),
                        format!("set required before saving: {}", unset_required.join(", ")),
                    );
                }
                ui.label(format!("→ {}", self.output.display()));
                ui.separator();
                ui.label(&self.status);
                for e in &self.errors {
                    ui.colored_label(egui::Color32::from_rgb(190, 60, 50), e);
                }
            });

        egui::CentralPanel::default().show(ctx, |ui| {
            let full = ui.available_size();
            // Give the 2D plan a comfortable share (it now shows ONE plan full-width, so
            // it can use the room): an even split with the 3D orbit view.
            let h3d = full.y * 0.50;

            // 3D viewport (orbit on drag, zoom on scroll), z-buffer-rasterized to a
            // texture so the surface is gap-free.
            let (resp, painter) = ui.allocate_painter(egui::vec2(full.x, h3d), egui::Sense::drag());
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
            // ONE feature plan at the FULL central width, chosen by a Front/Top/Right
            // selector — a dimensioned plan needs room for the part outline AND its
            // vertical-label column, which three side-by-side plans (~305 px each) never
            // had. At the full width (~700–950 px) the fit stays in the full-fit regime so
            // both fit un-clipped. An editable dimension label is a scrub-to-edit control;
            // the drag delta it returns is applied LIVE below.
            let mut plan_scrub: Option<(String, f32)> = None;
            if let Some(rd) = self.last_good.as_ref() {
                if !rd.views.is_empty() {
                    // Keep the selection in range (rd.views is always the 3 PREVIEW_VIEWS).
                    let sel = self.selected_view.min(rd.views.len() - 1);

                    // Selector row: highlight the shown plan; a click switches it (the new
                    // plan renders next frame — egui repaints on the interaction).
                    ui.horizontal(|ui| {
                        ui.label("Plan:");
                        for (i, v) in rd.views.iter().enumerate() {
                            if ui
                                .selectable_label(sel == i, format!("{:?}", v.view))
                                .clicked()
                            {
                                self.selected_view = i;
                            }
                        }
                    });

                    // Current per-parameter display values, so an editable plan label shows
                    // its LIVE number the instant it is scrubbed (before the rebuild lands).
                    let live: BTreeMap<String, Quantity> = self
                        .model
                        .rows
                        .iter()
                        .enumerate()
                        .map(|(i, row)| (row.name.clone(), from_display(self.display[i], row.dim)))
                        .collect();

                    // The single selected plan fills the full remaining central area.
                    let pw = ui.available_width();
                    let ph = ui.available_height();
                    // Refill the layout cache on a (generation, view, size) miss — a resize
                    // OR a view switch changes what must be drawn with no rebuild message, so
                    // this paint-path fill is the only correct site. The heavy `placed_dims`
                    // then runs once per key. `on_plan` is view-independent (over all views).
                    let key = (
                        self.applied,
                        sel,
                        (pw.round().max(0.0) as u32, ph.round().max(0.0) as u32),
                    );
                    if self.plan_cache.as_ref().map(|c| c.key) != Some(key) {
                        let vp = (pw as f64, ph as f64);
                        let placed: Vec<PlacedDim> = placed_dims(&rd.views[sel], vp);
                        let on_plan = compute_on_plan(rd);
                        self.plan_cache = Some(PlanCache {
                            key,
                            placed,
                            on_plan,
                        });
                    }
                    let cache = self
                        .plan_cache
                        .as_ref()
                        .expect("cache filled on miss above");
                    let (_id, r) = ui.allocate_space(egui::vec2(pw, ph));
                    if let Some(s) = paint_plan(ui, r, &rd.views[sel], &cache.placed, &live) {
                        plan_scrub = Some(s);
                    }
                }
            }
            // Apply a plan-dimension scrub LIVE: convert the pixel drag to a value delta
            // with the SAME per-dimension speed the side-table DragValue uses, nudge the
            // row, and pin it (so scrubbing a derived/mid-chain value is meaningful — it
            // would otherwise snap back to live). The debounced rebuild then follows, so
            // the geometry updates promptly with NO OK button — it applies like the zoom.
            if let Some((param, dx)) = plan_scrub {
                if let Some(i) = self.model.rows.iter().position(|r| r.name == param) {
                    let dim = self.model.rows[i].dim;
                    // Snap the pixel-accumulated value to a clean precision — otherwise
                    // the scrub stores an ugly float (57.49978027343751mm) that both
                    // reads badly and, being ~30 chars, blows up the plan's fit box so
                    // the part shrinks to nothing. Mirrors egui DragValue's own rounding.
                    self.display[i] =
                        snap_display(self.display[i] + dx as f64 * unit_speed(dim), dim);
                    self.pinned[i] = true;
                    self.edit_stamp[i] = self.generation;
                    self.dirty = true;
                    self.last_edit = Instant::now();
                    ctx.request_repaint();
                }
            }
        });
    }
}

/// A canonical value in the row's DISPLAY unit ([`display_unit`]: mm, deg, N, MPa,
/// mm², kg, g/cm³, …; a bare number for a Count / ratio).
fn to_display(q: Quantity, dim: Dimension) -> f64 {
    display_unit(dim).from_canonical(q.value)
}

/// Round a display value to a clean drawing precision so a label never renders as a
/// 17-digit f64 (from pixel-accumulated scrubbing or arithmetic noise). Length keeps
/// 0.001 mm, Angle 0.01°, Count is integral — fine enough for a real part, always
/// short. Every other dimension (a ratio, a force, a mass in kg, …) keeps 6
/// significant digits, so a small ratio or density is never rounded away. Shared by
/// the scrub-apply and the derived-row refresh.
fn snap_display(v: f64, dim: Dimension) -> f64 {
    let q = match dim {
        Dimension::Length => 1000.0,
        Dimension::Angle => 100.0,
        Dimension::Count => 1.0,
        _ => return snap_significant(v, 6),
    };
    (v * q).round() / q
}

/// `v` rounded to `digits` significant decimal digits (`0` and non-finite values, or
/// a scale that would overflow, pass through unchanged).
fn snap_significant(v: f64, digits: i32) -> f64 {
    if v == 0.0 || !v.is_finite() {
        return v;
    }
    let scale = 10f64.powi(digits - 1 - v.abs().log10().floor() as i32);
    let snapped = (v * scale).round() / scale;
    if snapped.is_finite() {
        snapped
    } else {
        v
    }
}

/// A display value (in the row's [`display_unit`]) as the canonical [`Quantity`] the
/// wrapper pins. A Count / ratio row is a `Count` (one unit-less group, as `--set`
/// and a source literal give it).
fn from_display(v: f64, dim: Dimension) -> Quantity {
    let value = display_unit(dim).to_canonical(v);
    if dim.is_scalar_like() {
        Quantity::count(value)
    } else {
        Quantity::new(value, dim)
    }
}

/// The DragValue suffix for a row: ` mm`, `°`, ` N`, ` MPa`, ` mm²`, ` kg`, … (none
/// for a Count / ratio).
fn unit_suffix(dim: Dimension) -> String {
    match display_unit(dim).spelling {
        "" => String::new(),
        "deg" => "°".to_string(),
        unit => format!(" {unit}"),
    }
}

/// The DragValue drag speed (display units per pixel) of a row.
fn unit_speed(dim: Dimension) -> f64 {
    match dim {
        Dimension::Length => 0.1,
        Dimension::Angle => 0.5,
        Dimension::Count => 1.0,
        // A ratio (0.35), a density in g/cm³ (1.24), a mass in kg, a time in s: fine.
        Dimension::Dimensionless | Dimension::Density | Dimension::Mass | Dimension::Time => 0.01,
        // N, MPa, mm², mm³, N·mm, N/mm: whole-unit steps.
        _ => 1.0,
    }
}

/// The pinned-only argument map: EXACTLY the rows whose `pinned` flag is set, from
/// the current `display` values. An unpinned derived row is OMITTED so its default
/// (the formula) drives on the next rebuild — "edit the lips distance, the rest
/// follows". Extracted from [`ConfigureApp::pinned_args`] so it is unit-testable.
fn pinned_args(model: &ArgModel, display: &[f64], pinned: &[bool]) -> BTreeMap<String, Quantity> {
    let mut out = BTreeMap::new();
    for (i, row) in model.rows.iter().enumerate() {
        if pinned[i] {
            out.insert(row.name.clone(), from_display(display[i], row.dim));
        }
    }
    out
}

/// The initial pin state for a row on a FRESH open (no wrapper seed): a FREE row (a
/// constant default) opens pinned; a DERIVED row opens live (unpinned) to follow its
/// formula; a REQUIRED row (no default) opens unpinned so its `required` badge shows
/// until the user sets it.
fn initial_pin(row: &ArgRow) -> bool {
    !row.derived && row.default.is_some()
}

/// Whether a build of generation `applied_gen` may refresh row `i`'s display from its
/// `resolved_args` value: only UNPINNED rows the user did NOT touch after this build
/// was spawned (`edit_stamp <= applied_gen`). This is the edit-race guard (V16) — an
/// in-flight build never clobbers a fresher edit.
fn should_refresh(pinned: bool, edit_stamp: u64, applied_gen: u64) -> bool {
    !pinned && edit_stamp <= applied_gen
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> ArgModel {
        ArgModel {
            fn_name: "part".into(),
            callee: "part".into(),
            import: None,
            ret: Some("Solid".into()),
            rows: vec![
                ArgRow {
                    name: "w".into(),
                    dim: Dimension::Length,
                    default: Some(Quantity::mm(60.0)),
                    derived: false,
                    formula: None,
                    description: None,
                    group: None,
                    declared_at: None,
                },
                ArgRow {
                    name: "cav_w".into(),
                    dim: Dimension::Length,
                    default: Some(Quantity::mm(25.5)),
                    derived: true,
                    formula: Some("bp_width + side_clear".into()),
                    description: None,
                    group: None,
                    declared_at: None,
                },
                ArgRow {
                    name: "req".into(),
                    dim: Dimension::Length,
                    default: None,
                    derived: false,
                    formula: None,
                    description: None,
                    group: None,
                    declared_at: None,
                },
            ],
            structs: Vec::new(),
        }
    }

    #[test]
    fn initial_pin_pins_free_rows_only() {
        let m = model();
        assert!(initial_pin(&m.rows[0]), "a free literal row opens pinned");
        assert!(!initial_pin(&m.rows[1]), "a derived row opens live");
        assert!(!initial_pin(&m.rows[2]), "a required row opens unpinned");
    }

    #[test]
    fn pinned_args_omits_unpinned_rows() {
        let m = model();
        let display = vec![62.5, 26.5, 0.0];
        // Only `w` pinned → only `w` is written; derived + required omitted.
        let args = pinned_args(&m, &display, &[true, false, false]);
        assert_eq!(args.len(), 1);
        assert_eq!(args.get("w"), Some(&Quantity::mm(62.5)));
        assert!(!args.contains_key("cav_w"));
        assert!(!args.contains_key("req"));
        // Pinning the derived row too writes it at its current display value.
        let args2 = pinned_args(&m, &display, &[true, true, false]);
        assert_eq!(args2.get("cav_w"), Some(&Quantity::mm(26.5)));
    }

    #[test]
    fn snap_display_shortens_scrubbed_and_noisy_values() {
        // The pixel-accumulated scrub value that broke the render: snapped to a short,
        // clean number (its shortest f64 repr is now "57.5", not 17 digits).
        let v = snap_display(57.49978027343751, Dimension::Length);
        assert_eq!(v, 57.5);
        assert!(format!("{v}").len() <= 5, "got {v}");
        // f64 arithmetic noise collapses to the intended value.
        assert_eq!(snap_display(25.1 + 0.4, Dimension::Length), 25.5);
        // Legitimate sub-mm precision (0.001) is preserved.
        assert_eq!(snap_display(2.015, Dimension::Length), 2.015);
        // Count snaps to an integer.
        assert_eq!(snap_display(4.4, Dimension::Count), 4.0);
    }

    #[test]
    fn should_refresh_guards_pins_and_in_flight_edits() {
        // Unpinned + untouched since this build's spawn → refresh.
        assert!(should_refresh(false, 3, 5));
        assert!(should_refresh(false, 5, 5));
        // Pinned → never refreshed (the user owns the value).
        assert!(!should_refresh(true, 0, 5));
        // Touched AFTER the build was spawned (edit_stamp > gen) → not clobbered.
        assert!(!should_refresh(false, 6, 5));
    }

    #[test]
    fn every_named_dimension_shows_and_edits_in_its_unit() {
        // Force/Stress edit in their canonical N / MPa; a Mass in kg (canonical t).
        assert_eq!(unit_suffix(Dimension::Force), " N");
        assert_eq!(unit_suffix(Dimension::Stress), " MPa");
        assert_eq!(unit_suffix(Dimension::Area), " mm²");
        assert_eq!(unit_suffix(Dimension::Mass), " kg");
        assert_eq!(unit_suffix(Dimension::Density), " g/cm³");
        assert_eq!(unit_suffix(Dimension::Dimensionless), "");
        // The legacy look is kept.
        assert_eq!(unit_suffix(Dimension::Length), " mm");
        assert_eq!(unit_suffix(Dimension::Angle), "°");
        assert_eq!(unit_suffix(Dimension::Count), "");

        assert_eq!(to_display(Quantity::newton(20.0), Dimension::Force), 20.0);
        assert_eq!(from_display(20.0, Dimension::Force), Quantity::newton(20.0));
        assert_eq!(from_display(30.0, Dimension::Stress), Quantity::mpa(30.0));
        let m = Quantity::new(0.002, Dimension::Mass);
        assert_eq!(to_display(m, Dimension::Mass), 2.0);
        assert_eq!(from_display(2.0, Dimension::Mass), m);
        // A ratio row pins a unit-less Count, like `--set r=0.35`.
        assert_eq!(
            from_display(0.35, Dimension::Dimensionless),
            Quantity::count(0.35)
        );
    }

    #[test]
    fn snap_display_keeps_small_ratios_and_densities() {
        // A ratio is NOT snapped to an integer (it used to fall into the Count arm).
        assert_eq!(snap_display(0.35, Dimension::Dimensionless), 0.35);
        assert_eq!(snap_display(0.1 + 0.2, Dimension::Dimensionless), 0.3);
        // Six significant digits for the other dimensions.
        assert_eq!(snap_display(1.2400000000000002, Dimension::Density), 1.24);
        assert_eq!(snap_display(1234.5678901, Dimension::Force), 1234.57);
        assert_eq!(snap_display(0.0, Dimension::Force), 0.0);
    }
}
