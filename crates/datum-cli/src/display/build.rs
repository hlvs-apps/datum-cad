//! The DISPLAY BUILD: compile a design, build every emitted body where it belongs, and turn
//! the result into a [`Scene`].
//!
//! The source goes through the loader and the checks of `datum build`, and the geometry
//! through the same lowering and geometry cache, so a design the agent just built is read
//! back instead of built again. An assembly is shown SOLVED, with its bolts, nuts and
//! springs, by the planner `datum assembly -o` and `datum draw` use.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, PoisonError};

use datum_core::assembly::{layout_warnings, leaf_members, member_display_names};
use datum_core::assembly_export::{hardware, plan_deliverable, DeliverablePlan};
use datum_core::ast::{self, Item};
use datum_core::calibration::discover::{Loaded, Sought};
use datum_core::configure::ConfigureError;
use datum_core::diag::SourceMap;
use datum_core::geom::display::{DisplayEdge, DisplayMesh, EdgeCurve, FaceSurface, PlacedMesh};
use datum_core::geom::origin::FaceOrigin;
use datum_core::geom::{face_origins, lower_standard_part, GeometryBackend, GeometryError, Handle};
use datum_core::ir::{Design, NutRef, ShapeId, ShapeKind};
use datum_core::module::{AssetPath, LoadedModule};
use datum_core::profile::Stamp;
use datum_core::ride_assembly::note;
use datum_core::units::Quantity;
use datum_core::{Severity, Span};
use datum_occt::OcctBackend;
use datum_view_proto::{
    BBox, ChunkId, Curve, Diagnostic, Edge, FaceRun, FaceShape, NodeRole, Placement, Scene, Shape,
    Surface,
};
use serde::{Deserialize, Serialize};

use super::mounting::{self, Assembled};
use super::packing::Packing;
use super::protocol::{Missing, Summary};
use super::source::{clean, Names, Places};
use super::tree::{add_boxes, Tree};
use super::ways::{self, Placed, PlacedFastener, PlacedNut, PlacedSpring};
use crate::sources::{name, Folder, Link, LookedFor, Program, Source, Sources};

/// What to build.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub(crate) struct BuildArgs {
    /// One chord tolerance for every part, mm; `None`: by the size of each ([`deflection`]).
    pub deflection: Option<f64>,
    /// Build this part function alone (the parameter panel) instead of `fn main`.
    pub function: Option<String>,
    /// `name=value`: arguments for `function`, else parameters of the whole design
    /// ([`datum_core::tune`]).
    pub sets: Vec<String>,
    /// The wrapper the panel saves to: an earlier one is left out.
    pub wrapper: Option<PathBuf>,
}

pub(crate) enum Outcome {
    Built(Box<Built>),
    /// The source was rejected, by a check or by the kernel.
    Rejected(Vec<Diagnostic>),
}

/// A good build: the scene, and the exact shapes it was meshed from.
pub(crate) struct Built {
    pub scene: Scene,
    pub summary: Summary,
    pub bodies: Vec<Body>,
    pub missing: Vec<Missing>,
    /// One for each of [`Scene::assemblies`].
    pub assembled: Vec<Assembled>,
    pub backend: OcctBackend,
}

/// One body of the scene. Its faces and edges are a run of the scene's lists, in the
/// kernel's order.
#[derive(Clone, Debug)]
pub(crate) struct Body {
    /// The part it is.
    pub node: u32,
    /// The first part of the body it is a piece of: the members of a `union` are parts of their own
    /// here, and still what they share is there once ([`datum_core::discharge::bodies`]).
    pub piece_of: u32,
    pub handle: Handle,
    pub faces: Range<u32>,
    pub edges: Range<u32>,
}

/// The coarsest chord tolerance a body is drawn with, mm: it keeps a small bore in a big plate
/// round, and costs nothing: on a machine of 231 bodies 0.5 mm saves only 2 % of the triangles
/// 0.05 mm gives, because the faces themselves need most of them.
const COARSEST: f64 = 0.05;

/// The chord tolerance a body is drawn with: about a 1000th of its diagonal, one pixel off when it
/// fills a screen, so a part looks equally round at any size. Never finer than the mesh
/// `datum export` writes. It comes in steps, down from [`COARSEST`]: an edit that hardly changes
/// the size of a part leaves its tolerance alone, and with it the meshes of the faces it did not
/// touch.
pub(super) fn deflection(diagonal: f64) -> f64 {
    let wanted = diagonal / 1000.0;
    let mut step = COARSEST;
    while step > wanted && step > crate::MESH_DEFLECTION_MM {
        step *= 0.92;
    }
    step.max(crate::MESH_DEFLECTION_MM)
}

/// Build `design` for display.
pub(crate) fn build(design: &Path, args: &BuildArgs) -> Outcome {
    construct(design, args, &compile(design, args), None)
}

/// The first half: read and check the source.
pub(crate) fn compile(design: &Path, args: &BuildArgs) -> Compiled {
    compile_with(design, args, crate::load_calibration(design))
}

/// [`compile`] in a child of the viewer: a `--printer` that the design does not have (any more) is an
/// error of the design like any other. It is no fault of datum, as which the viewer shows a child
/// that ends in another way.
pub(crate) fn compile_for_viewer(design: &Path, args: &BuildArgs) -> Compiled {
    let mut printers = crate::read_calibration(design);
    if let Some(why) = printers.flag_error.take() {
        let missing = datum_core::Diagnostic::error(why, Span::new(0, 0));
        printers.diagnostics.push(missing.with_code("E0713"));
    }
    compile_with(design, args, printers)
}

fn compile_with(design: &Path, args: &BuildArgs, mut printers: Loaded) -> Compiled {
    let started = Stamp::now();
    let name = design.display().to_string();
    // Its printed threads are built with the printer calibration (LANGUAGE.md §11.4).
    let sought = std::mem::take(&mut printers.sought);
    let mut compiled = match &args.function {
        None => {
            let r =
                crate::compile_changed(design, printers, |loaded| try_values(loaded, &args.sets));
            let project = r.project.as_ref();
            Compiled {
                source: r.source_map(&name),
                emits: r
                    .emits
                    .iter()
                    .map(|e| Emit {
                        name: e.name.clone(),
                        span: e.span,
                        shape: e.shape,
                        standard_part: e.standard_part,
                    })
                    .collect(),
                no_registry: (project.filter(|p| !p.registry_exists))
                    .map(|p| p.registry_path.clone()),
                program: r.program,
                asset_paths: r.asset_paths,
                diagnostics: r.diagnostics,
                design: r.design,
                sought: Vec::new(),
            }
        }
        Some(function) => compile_function(design, &name, function, args, printers),
    };
    compiled.sought = sought;
    note("display: compile", started);
    compiled
}

/// The second half: the geometry and the scene. With `packing` every body is packed for the
/// browser as soon as it is meshed; without, the scene's bodies have no names.
pub(crate) fn construct(
    design: &Path,
    args: &BuildArgs,
    compiled: &Compiled,
    packing: Option<&Packing>,
) -> Outcome {
    let mut places = Places::new(&compiled.source, design);
    let is_error = |d: &&datum_core::Diagnostic| d.severity == Severity::Error;
    let title = design
        .file_name()
        .map(|f| f.to_string_lossy().into_owned())
        .unwrap_or_else(|| design.display().to_string());
    if compiled.diagnostics.iter().any(|d| is_error(&d)) {
        // `fn main` without an `emit` is a design just begun, not a broken one.
        let only_empty = compiled
            .diagnostics
            .iter()
            .filter(is_error)
            .all(|d| d.code.as_deref() == Some("E0391"));
        let mut all = places.diagnostics(&compiled.diagnostics);
        if !only_empty {
            return Outcome::Rejected(all);
        }
        all.iter_mut().for_each(|d| d.error = false);
        return Outcome::Built(Box::new(Built {
            scene: Scene {
                title,
                ..Scene::default()
            },
            summary: Summary {
                empty: true,
                warnings: all,
                ..Summary::default()
            },
            bodies: Vec::new(),
            missing: Vec::new(),
            assembled: Vec::new(),
            backend: OcctBackend::new(),
        }));
    }
    let Some(ir) = &compiled.design else {
        return Outcome::Rejected(places.diagnostics(&[datum_core::Diagnostic::error(
            "internal: compile succeeded but produced no IR",
            Span::new(0, 0),
        )]));
    };
    // Notes ("2 obligations deferred") are about checks this build does not run.
    let mut warnings = places.diagnostics(
        &(compiled.diagnostics.iter())
            .filter(|d| d.severity == Severity::Warning)
            .cloned()
            .collect::<Vec<_>>(),
    );
    let names = Names::of(&compiled.program);
    let mut scene = Assembling {
        scene: Scene {
            title,
            ..Scene::default()
        },
        bodies: Vec::new(),
        backend: OcctBackend::new(),
        own_boxes: BTreeMap::new(),
        deflection: args.deflection,
        packing,
        missing: Vec::new(),
        assembled: Vec::new(),
        unmeshed: Vec::new(),
    };
    let mut part_names = std::collections::BTreeSet::new();
    for emit in &compiled.emits {
        let scoped = datum_core::joint::scoped_design(ir, emit.shape);
        let mut tree = Tree::new(
            &scoped,
            &names,
            Places::new(&compiled.source, design),
            std::mem::take(&mut scene.scene.nodes),
            std::mem::take(&mut part_names),
        );
        match scene.add_deliverable(&mut tree, emit) {
            Ok(found) => warnings.extend(places.diagnostics(&found)),
            Err(found) => return Outcome::Rejected(places.diagnostics(&found)),
        }
        (scene.scene.nodes, part_names) = tree.into_nodes();
    }
    let Assembling {
        mut scene,
        bodies,
        backend,
        own_boxes,
        missing,
        assembled,
        mut unmeshed,
        ..
    } = scene;
    if bodies.is_empty() && !unmeshed.is_empty() {
        return Outcome::Rejected(places.diagnostics(&unmeshed));
    }
    (unmeshed.iter_mut()).for_each(|d| d.severity = Severity::Warning);
    warnings.extend(places.diagnostics(&unmeshed));
    add_boxes(&mut scene.nodes, &own_boxes);
    let summary = Summary {
        triangles: scene.mesh.triangles.len() as u64,
        faces: scene.faces.len() as u64,
        faces_exact: scene.faces.iter().filter(|f| f.exact).count() as u64,
        empty: bodies.is_empty(),
        warnings,
    };
    Outcome::Built(Box::new(Built {
        scene,
        summary,
        bodies,
        missing,
        assembled,
        backend,
    }))
}

pub(crate) struct Compiled {
    source: SourceMap,
    program: ast::Program,
    asset_paths: Vec<AssetPath>,
    diagnostics: Vec<datum_core::Diagnostic>,
    design: Option<Design>,
    emits: Vec<Emit>,
    /// What decided about the printer calibration.
    sought: Vec<Sought>,
    /// Where the project would have its name registry.
    no_registry: Option<PathBuf>,
}

impl Compiled {
    /// The design and the shapes it emits. `None` for one with errors.
    pub(crate) fn emitted(&self) -> Option<(&Design, Vec<ShapeId>)> {
        let is_error = |d: &datum_core::Diagnostic| d.severity == Severity::Error;
        let design = (self.design.as_ref()).filter(|_| !self.diagnostics.iter().any(is_error))?;
        Some((design, self.emits.iter().filter_map(|e| e.shape).collect()))
    }

    /// The deliverable a command writes into the one file `output`; why there is none.
    pub(crate) fn only_emit(&self, output: &Path) -> Result<&Emit, String> {
        crate::only_emit(&self.emits, |e| &e.name, output)
    }

    /// `found` as the viewer and the terminal show it, with its place in the source.
    pub(crate) fn placed(
        &self,
        design: &Path,
        found: &[datum_core::Diagnostic],
    ) -> Vec<Diagnostic> {
        Places::new(&self.source, design).diagnostics(found)
    }

    /// Everything the build depends on, its files absolute: what the loader read, fonts
    /// included, and the STEP and STL files the kernel will, with those that a STEP file names. Ask
    /// before the kernel runs.
    pub(crate) fn sources(&self, design: &Path, wrapper: Option<&Path>) -> Sources {
        let absolute = |path: &Path| std::path::absolute(path).ok().map(|p| clean(&p));
        let mut files = Vec::new();
        // The `.datum` files by folder, and the folders that are modules.
        let mut read: BTreeMap<PathBuf, Vec<String>> = BTreeMap::new();
        let mut modules = BTreeSet::new();
        // The files that are modules of their own, because somebody imports them.
        let mut imported_files = BTreeSet::new();
        if design.is_dir() {
            modules.extend(absolute(design));
        }
        for file in &self.source.files {
            let Some(path) = absolute(Path::new(&file.path)) else {
                continue;
            };
            let (from, to) = (file.start, file.start + file.len);
            let text = self.source.text.get(from..to).unwrap_or_default();
            if let (Some(folder), Some("datum")) =
                (path.parent(), path.extension().and_then(|e| e.to_str()))
            {
                let known = read.entry(folder.to_path_buf()).or_default();
                known.push(name(&path));
                // A folder that is imported is read whole.
                for item in &datum_core::parser::parse_source(text).program {
                    if let Item::Import(import) = item {
                        match absolute(&folder.join(&import.path.node)) {
                            Some(path) if path.is_dir() => modules.insert(path),
                            Some(path) => imported_files.insert(path),
                            None => false,
                        };
                    }
                }
            }
            // A missing one is an error of this build, not a file that could change.
            if !text.is_empty() || path.is_file() {
                files.push(Source::read_as(&path, text));
            }
        }
        // Whether the kernel follows what it names: only the reader that knows products does.
        let mut imported: BTreeMap<PathBuf, bool> = BTreeMap::new();
        let mut fonts = BTreeMap::new();
        for item in &self.program {
            let (path, follows) = match item {
                Item::ImportGeometry(d) => (&d.path.node, d.product.is_some()),
                Item::ImportAssembly(d) => (&d.path.node, false),
                Item::ImportFont(d) => {
                    let path = absolute(Path::new(&d.path.node)).filter(|path| path.is_file());
                    fonts.extend(path.map(|path| (path, d.font.as_ref())));
                    continue;
                }
                _ => continue,
            };
            if let Some(path) = absolute(Path::new(path)).filter(|path| path.is_file()) {
                *imported.entry(path).or_default() |= follows;
            }
        }
        files.extend(fonts.iter().map(|(path, font)| match font {
            // As the loader read it.
            Some(font) => Source::hashed_as(path, font.sha256()),
            // The loader refused it, maybe for its size.
            None => Source::unread(path),
        }));
        let (followed, alone): (Vec<_>, Vec<_>) = imported.into_iter().partition(|i| i.1);
        files.extend(alone.iter().map(|(path, _)| Source::by_kernel(path)));
        let followed = followed.into_iter().map(|(path, _)| path);
        files.extend(Source::imported(followed.collect()));
        files.sort_by(|a, b| a.path.cmp(&b.path));
        // Read twice, with an edit in between: both stay, and one of them shows it.
        files.dedup();

        let links = self.asset_paths.iter().filter_map(|asset| {
            let written = std::path::absolute(&asset.written).ok()?;
            asset.file.is_file().then(|| Link {
                written,
                file: asset.file.clone(),
            })
        });
        let links = links.collect::<BTreeSet<_>>().into_iter().collect();

        let looked_for = self.looked_for(design);

        // The loader took the files beside a design that is one file, or it did not.
        let design = absolute(design).filter(|design| !design.is_dir());
        let beside = design.as_deref().and_then(Path::parent);
        let mut alone = false;
        if let (Some(design), Some(folder)) = (&design, beside) {
            let joined = |file: &String| {
                let file = folder.join(file);
                file != *design && !imported_files.contains(&file)
            };
            alone = !read
                .get(folder)
                .is_some_and(|known| known.iter().any(joined));
            modules.insert(folder.to_path_buf());
        }
        // What the panel saves is no part of the design.
        if let Some(wrapper) = wrapper.and_then(absolute) {
            if let Some(known) = wrapper.parent().and_then(|folder| read.get_mut(folder)) {
                known.push(name(&wrapper));
            }
        }
        read.retain(|folder, _| modules.contains(folder));
        let folder = |(path, known): (PathBuf, _)| Folder {
            alone: (design.clone()).filter(|_| alone && beside == Some(path.as_path())),
            path,
            known,
        };
        Sources {
            files,
            links,
            looked_for,
            folders: read.into_iter().map(folder).collect(),
            printer: crate::printer_flag().map(str::to_string),
            made_by: Program::current(),
        }
    }

    /// What lies above the design, or would.
    fn looked_for(&self, design: &Path) -> Vec<LookedFor> {
        // As it is written: the way up from it is the loader's.
        let mut folder = std::path::absolute(design).unwrap_or_default();
        if !folder.is_dir() {
            folder.pop();
        }
        let above = self.sought.iter().map(|sought| LookedFor {
            name: sought.name.to_string(),
            folder: folder.clone(),
            upwards: true,
            found: sought.path.as_deref().map(|path| match &sought.text {
                Some(text) => Source::read_as(path, text),
                None => Source::now(path),
            }),
        });
        let registry = self.no_registry.iter().filter_map(|path| {
            let path = std::path::absolute(path).ok()?;
            Some(LookedFor {
                name: name(&path),
                folder: path.parent()?.to_path_buf(),
                upwards: false,
                found: None,
            })
        });
        above.chain(registry).collect()
    }
}

pub(crate) struct Emit {
    pub name: String,
    pub span: Span,
    /// `None`: a purchased part emitted on its own.
    shape: Option<ShapeId>,
    /// Which one, in [`Design::standard_parts`].
    standard_part: Option<usize>,
}

/// Put the values to try into the loaded design. What does not fit is an error where the
/// number is written, like any other.
fn try_values(loaded: &mut LoadedModule, sets: &[String]) {
    if sets.is_empty() || loaded.has_errors() {
        return;
    }
    let model = datum_core::tune::discover(loaded);
    let mut values = BTreeMap::new();
    let mut misfits = Vec::new();
    for set in sets {
        let value =
            crate::split_set(set).and_then(|(key, text)| Ok((key, model.parse(key, text)?)));
        match value {
            Ok((key, value)) => {
                values.insert(key.to_string(), value);
            }
            Err(why) => misfits.push((set, why)),
        }
    }
    if let Err(why) = datum_core::tune::apply(loaded, &model, &values) {
        misfits.push((&sets[0], why));
    }
    loaded
        .diagnostics
        .extend(misfits.into_iter().map(|(set, why)| {
            let row = set.split_once('=').and_then(|(key, _)| model.row(key));
            let at = row.map_or(Span::new(0, 0), |row| row.at);
            datum_core::Diagnostic::error(why, at).with_code("E0477")
        }));
}

/// The parameter panel's build: one part function run with the pinned arguments, as `datum
/// configure` runs it. The panel checked the function and the pins when the user opened it, so
/// what does not fit any more is an edit of the source, and an error like any other there.
fn compile_function(
    design: &Path,
    name: &str,
    function: &str,
    args: &BuildArgs,
    printers: Loaded,
) -> Compiled {
    let loaded = match &args.wrapper {
        Some(wrapper) => crate::configure::load_without(design, wrapper),
        None => datum_core::module::load(design),
    };
    let source = SourceMap::new(name, loaded.source.clone(), loaded.files.clone());
    let mut out = Compiled {
        source,
        diagnostics: loaded.diagnostics.clone(),
        program: loaded.program.clone(),
        asset_paths: loaded.asset_paths.clone(),
        design: None,
        emits: Vec::new(),
        sought: Vec::new(),
        no_registry: None,
    };
    if loaded.has_errors() {
        return out;
    }
    let (symbol, pinned) = match find_part(&loaded, function, &args.sets) {
        Ok(found) => found,
        Err(misfit) => {
            out.diagnostics.push(misfit);
            return out;
        }
    };
    // As for `datum configure`, a broken calibration is the error, with its own source.
    if printers.has_errors() {
        out.source = printers.source_map();
        out.diagnostics = printers.diagnostics;
        return out;
    }
    let calibration = printers.calibration;
    // The evaluator recurses over the source; see `compile_input` for the big stack.
    let run = || {
        datum_core::eval::evaluate_for_configure_calibrated(
            &loaded.program,
            &symbol,
            &pinned,
            &calibration,
        )
    };
    let eval = std::thread::scope(|scope| {
        std::thread::Builder::new()
            .name("datum-evaluate".into())
            .stack_size(crate::COMPILE_STACK_BYTES)
            .spawn_scoped(scope, run)
            .map(|h| h.join())
    });
    let eval = match eval {
        Ok(Ok(eval)) => eval,
        Ok(Err(panic)) => std::panic::resume_unwind(panic),
        Err(_) => run(),
    };
    out.diagnostics.extend(eval.diagnostics);
    // The configure evaluation records whether each `require` holds; nothing else checks it.
    out.diagnostics.extend(
        eval.design
            .requirements
            .iter()
            .filter(|r| !r.holds)
            .map(|r| {
                datum_core::Diagnostic::error(
                    format!("requirement does not hold: {}", r.description),
                    r.span,
                )
                .with_code("E0402")
            }),
    );
    match eval.root {
        Some(root) => out.emits.push(Emit {
            name: function.to_string(),
            span: Span::new(0, 0),
            shape: Some(root),
            standard_part: None,
        }),
        None if out
            .diagnostics
            .iter()
            .all(|d| d.severity != Severity::Error) =>
        {
            out.diagnostics.push(
                datum_core::Diagnostic::error(
                    format!("`{function}` builds no solid to show"),
                    Span::new(0, 0),
                )
                .with_code("E0400"),
            );
        }
        None => {}
    }
    out.design = Some(eval.design);
    out
}

/// The part function's name in the flat program and its pinned arguments.
fn find_part(
    loaded: &LoadedModule,
    function: &str,
    sets: &[String],
) -> Result<(String, BTreeMap<String, Quantity>), datum_core::Diagnostic> {
    use datum_core::configure::{discover_args, resolve_target};
    let nowhere = Span::new(0, 0);
    let error = |message: String, span: Span, code: &str| {
        datum_core::Diagnostic::error(message, span).with_code(code)
    };
    let target = resolve_target(&loaded.program, &loaded.entry_imports, Some(function))
        .map_err(|e| error(gone(function), nowhere, e.code()))?;
    let part = loaded.program.iter().find_map(|item| match item {
        Item::Fn(f) if f.name.node == target.symbol => Some(f),
        _ => None,
    });
    let model = discover_args(&loaded.program, &target.symbol).map_err(|e| match &e {
        ConfigureError::FnNotFound { .. } => error(gone(function), nowhere, e.code()),
        ConfigureError::NonTunableParam { param, .. }
        | ConfigureError::NoConstructor { param, .. }
        | ConfigureError::NonTunableField { param, .. } => {
            let written = part.and_then(|f| f.params.iter().find(|p| p.name.node == *param));
            let span = written.map(|p| p.span).or(part.map(|f| f.name.span));
            error(e.message(), span.unwrap_or(nowhere), e.code())
        }
    })?;
    let mut pinned = BTreeMap::new();
    for set in sets {
        let span = part.map_or(nowhere, |f| f.name.span);
        let (name, value) =
            crate::parse_set(set, &model).map_err(|why| error(why, span, "E0477"))?;
        pinned.insert(name, value);
    }
    Ok((target.symbol, pinned))
}

fn gone(function: &str) -> String {
    format!(
        "the design has no function `{function}` to show alone. If it was renamed, open the \
         design again with its new name"
    )
}

/// The scene being put together.
struct Assembling<'a> {
    scene: Scene,
    bodies: Vec<Body>,
    backend: OcctBackend,
    /// The box of each node's own faces.
    own_boxes: BTreeMap<u32, BBox>,
    deflection: Option<f64>,
    packing: Option<&'a Packing>,
    missing: Vec<Missing>,
    assembled: Vec<Assembled>,
    /// Why each [`Missing::Part`] is.
    unmeshed: Diagnostics,
}

type Diagnostics = Vec<datum_core::Diagnostic>;

impl Assembling<'_> {
    /// Adds one `emit` as a root; returns its warnings.
    fn add_deliverable(
        &mut self,
        tree: &mut Tree,
        emit: &Emit,
    ) -> Result<Diagnostics, Diagnostics> {
        let Some(root) = emit.shape else {
            return self.add_purchased(tree, emit);
        };
        let started = Stamp::now();
        let DeliverablePlan {
            graph,
            solved,
            plan,
            mut warnings,
            unplaced,
        } = plan_deliverable(tree.design(), root, &mut self.backend)?;
        note("display: build and place every body", started);
        warnings.extend(layout_warnings(tree.design(), &graph, &solved));
        let no_hardware = !unplaced.is_empty();
        let shown = if graph.parts.len() > 1 {
            "the assembly is shown without its bolts, nuts and springs"
        } else {
            "the part is shown as built, before its springs act on it"
        };
        warnings.extend(unplaced.into_iter().map(|d| datum_core::Diagnostic {
            severity: Severity::Warning,
            message: format!("{}; {shown}", d.message),
            ..d
        }));
        let display = member_display_names(tree.design(), &graph);
        let top = self.add_members(tree, emit, root, &display, plan.items.len() > plan.members);
        // A single part is there whole, only its springs are not.
        let whole = top.group.or_else(|| top.members.get(&root).copied());
        let group = whole.filter(|n| tree.nodes[*n as usize].role == NodeRole::Group);
        if let Some(group) = group.filter(|_| no_hardware) {
            self.missing.push(Missing::Hardware(group));
        }
        let mut new = Vec::with_capacity(plan.items.len());
        let mut placed = Placed::default();
        let mut first_of: BTreeMap<ShapeId, u32> = BTreeMap::new();
        for members in datum_core::discharge::bodies(tree.design(), &[root]) {
            let nodes = members.iter().filter_map(|m| top.members.get(m));
            if let Some(&first) = nodes.min() {
                first_of.extend(members.into_iter().map(|m| (m, first)));
            }
        }
        for (part, item) in graph.parts.iter().zip(&plan.items) {
            let node = top.members.get(&part.shape).copied();
            placed.members.push(node);
            if let Some(node) = node {
                new.push(NewBody {
                    piece_of: first_of.get(&part.shape).copied().unwrap_or(node),
                    ..NewBody::of(node, Some(part.shape), item.handle)
                });
            }
        }
        let named = hardware(tree.design(), &graph, display);
        let mut items = plan.items[plan.members..].iter();
        for (fastener, item) in named.fasteners.iter().zip(&mut items) {
            let part = &tree.design().standard_parts[fastener.part];
            let (kind, span) = (part.designation.clone(), part.span);
            let source = tree.places.at(span);
            let node = tree.add_part(top.group, NodeRole::Part, &fastener.name, kind, source);
            let conn = &tree.design().connectors[graph.edges[fastener.edge].connector];
            placed.fasteners.push(PlacedFastener {
                node,
                edge: fastener.edge,
                washer: conn.washer() == Some(fastener.part),
            });
            new.push(NewBody::of(node, None, item.handle));
        }
        for (nut, item) in named.nuts.iter().zip(&mut items) {
            let (node, made_from) = match nut.site.nut.nut {
                NutRef::Solid(shape) => {
                    let node = tree.add_shape_part(top.group, shape, &nut.name);
                    tree.expand(node, shape);
                    (node, Some(shape))
                }
                NutRef::Standard(i) => {
                    let part = tree.design().standard_parts.get(i);
                    let kind = part.map_or("nut".to_string(), |p| p.designation.clone());
                    let span = part.map_or(Span::new(0, 0), |p| p.span);
                    let source = tree.places.at(span);
                    let node = tree.add_part(top.group, NodeRole::Part, &nut.name, kind, source);
                    (node, None)
                }
            };
            placed.nuts.push(PlacedNut {
                node,
                connector: nut.site.connector,
            });
            new.push(NewBody::of(node, made_from, item.handle));
        }
        for (site, item) in plan.spring_sites.iter().zip(&mut items) {
            let span = tree.design().spring_sites[site.0].span;
            let source = tree.places.at(span);
            // `<product>\t<instance>` in the STEP; people read it as `instance «product»`.
            let name = match item.name.split_once('\t') {
                Some((product, instance)) => format!("{instance} «{product}»"),
                None => item.name.clone(),
            };
            let node = tree.add_part(top.group, NodeRole::Part, &name, "spring".into(), source);
            placed.springs.push(PlacedSpring { node, site: site.0 });
            new.push(NewBody::of(node, None, item.handle));
        }
        if let Some(group) = top.group {
            let started = Stamp::now();
            let assembly = ways::assembly(tree, group, &graph, &solved, &placed);
            if assembly.is_some() {
                self.assembled.push(Assembled {
                    node: group,
                    shape: root.0,
                    names: mounting::names(tree.design(), &graph),
                    whole: !no_hardware,
                    placed,
                });
            }
            self.scene.assemblies.extend(assembly);
            note("display: which way every body comes off", started);
        }
        self.add_bodies(tree, new)?;
        Ok(warnings)
    }

    /// A bolt or bearing emitted on its own.
    fn add_purchased(&mut self, tree: &mut Tree, emit: &Emit) -> Result<Diagnostics, Diagnostics> {
        let parts = &tree.design().standard_parts;
        let Some(part) = emit.standard_part.and_then(|i| parts.get(i)) else {
            return Ok(Vec::new());
        };
        let handle = lower_standard_part(part, &mut self.backend)
            .map_err(|e| vec![e.into_diagnostic(part.span)])?;
        let name = format!("{} {}", part.kind.norm_reference(), part.designation);
        let (kind, span) = (part.designation.clone(), part.span);
        let source = tree.places.at(span);
        let node = tree.add_part(None, NodeRole::Part, &name, kind, source);
        self.add_bodies(tree, vec![NewBody::of(node, None, handle)])?;
        Ok(Vec::new())
    }

    /// The groups and parts of `root`, with every part's construction below it.
    /// `with_hardware`: the deliverable has bolts or springs too, so even a single part needs
    /// a group to stand in with them.
    fn add_members(
        &mut self,
        tree: &mut Tree,
        emit: &Emit,
        root: ShapeId,
        display: &[String],
        with_hardware: bool,
    ) -> Members {
        let leaves = leaf_members(tree.design(), root);
        let labelled = |tree: &Tree, shape: ShapeId, name: &str| {
            datum_core::assembly::labelled(tree.design(), shape, name)
        };
        let mut out = Members::default();
        let is_union = |tree: &Tree, shape: ShapeId| {
            matches!(
                tree.design().shapes.get(shape.0).map(|s| &s.kind),
                Some(ShapeKind::Union)
            )
        };
        if !is_union(tree, root) {
            let name = labelled(tree, root, &emit.name);
            if with_hardware {
                let (group, part) = (format!("{} assembly", emit.name), name);
                let group = tree.add_part(None, NodeRole::Group, &group, "assembly".into(), None);
                out.group = Some(group);
                out.members
                    .insert(root, tree.add_shape_part(Some(group), root, &part));
            } else {
                out.members
                    .insert(root, tree.add_shape_part(None, root, &name));
            }
            tree.expand(out.members[&root], root);
            return out;
        }
        // (shape, the group it stands in, the union above it, its nesting)
        let mut todo = vec![(root, None::<u32>, None::<ShapeId>, 0usize)];
        while let Some((shape, parent, above, depth)) = todo.pop() {
            if out.members.contains_key(&shape) {
                continue;
            }
            let leaf = leaves.iter().position(|l| *l == shape);
            let name = match (leaf.and_then(|i| display.get(i)), above) {
                (Some(n), _) => n.clone(),
                (None, None) => emit.name.clone(),
                (None, Some(above)) => tree
                    .member_name(above, shape)
                    .or_else(|| self.group_name(tree.design(), shape, &leaves, display, depth))
                    .or_else(|| tree.feature_name(shape))
                    .unwrap_or_else(|| "group".to_string()),
            };
            let name = labelled(tree, shape, &name);
            let node = tree.add_shape_part(parent, shape, &name);
            out.members.insert(shape, node);
            if leaf.is_some() {
                tree.expand(node, shape);
                continue;
            }
            if parent.is_none() {
                out.group = Some(node);
            }
            let inputs = tree.design().shapes[shape.0].inputs.clone();
            todo.extend(
                inputs
                    .into_iter()
                    .rev()
                    .map(|i| (i, Some(node), Some(shape), depth + 1)),
            );
        }
        out
    }

    /// A nested assembly's name: its members are called `br/arm`, `br/foot`, so it is `br`.
    fn group_name(
        &self,
        design: &Design,
        group: ShapeId,
        leaves: &[ShapeId],
        display: &[String],
        depth: usize,
    ) -> Option<String> {
        let first = *leaf_members(design, group).first()?;
        let name = display.get(leaves.iter().position(|l| *l == first)?)?;
        let parts: Vec<&str> = name.split('/').collect();
        (parts.len() > depth).then(|| parts[..depth].join("/"))
    }

    /// Mesh `new` and add them to the scene, in order. All at once, because meshing is most
    /// of the wait for a big machine and the kernel does several bodies side by side.
    /// One that cannot be meshed is noted as missing, so a bad part does not hide a machine.
    fn add_bodies(&mut self, tree: &mut Tree, new: Vec<NewBody>) -> Result<(), Diagnostics> {
        let span = |b: &NewBody| {
            b.made_from
                .and_then(|s| tree.design().shapes.get(s.0))
                .map_or(Span::new(0, 0), |s| s.span)
        };
        let spans: Vec<Span> = new.iter().map(span).collect();
        let handles: Vec<Handle> = new.iter().map(|b| b.handle).collect();
        let fixed = self.deflection;
        let before = self.backend.display_mesh_stats();
        let started = Stamp::now();
        let made: Vec<_> = new.iter().map(|_| Mutex::new(None)).collect();
        let (packing, nodes) = (self.packing, &tree.nodes);
        self.backend.display_meshes_as_made(
            &handles,
            &|diagonal| fixed.unwrap_or(deflection(diagonal)),
            &|i, mesh| {
                let part = &nodes[new[i].node as usize].name;
                let meshed = mesh
                    .and_then(|mesh| Meshed::of(&mesh, part, packing).map_err(GeometryError::new));
                *made[i].lock().unwrap_or_else(PoisonError::into_inner) = Some(meshed);
            },
        );
        let stats = self.backend.display_mesh_stats();
        let label = format!(
            "display: mesh every body ({} meshes made, {} kept; {} faces made)",
            stats.made - before.made,
            stats.kept - before.kept,
            stats.faces_made - before.faces_made
        );
        note(&label, started);
        for ((body, made), span) in new.into_iter().zip(made).zip(spans) {
            let made = made.into_inner().unwrap_or_else(PoisonError::into_inner);
            match made.unwrap_or_else(|| Err(GeometryError::new("it was not meshed"))) {
                Ok(meshed) => self.add_body(tree, body, meshed, span)?,
                Err(e) => {
                    let name = &tree.nodes[body.node as usize].name;
                    self.missing.push(Missing::Part(body.node));
                    self.unmeshed.push(
                        datum_core::Diagnostic::error(
                            format!("`{name}` cannot be shown: {}", e.message),
                            span,
                        )
                        .with_code("E0471"),
                    );
                }
            }
        }
        Ok(())
    }

    fn add_body(
        &mut self,
        tree: &mut Tree,
        body: NewBody,
        meshed: Meshed,
        span: Span,
    ) -> Result<(), Diagnostics> {
        let NewBody {
            node,
            piece_of,
            made_from,
            handle,
        } = body;
        let fail = |e: GeometryError| vec![e.into_diagnostic(span)];
        let count = meshed.shape.faces.len();
        let origins = match made_from {
            Some(shape) => {
                let found =
                    face_origins(tree.design(), &mut self.backend, shape, handle).map_err(fail)?;
                // A table that does not fit names wrong faces; the part itself is certain.
                if found.len() == count {
                    found
                } else {
                    vec![FaceOrigin::approximate(shape); count]
                }
            }
            None => Vec::new(),
        };
        let nodes: Vec<(u32, bool)> = (0..count)
            .map(|i| match origins.get(i) {
                Some(o) => (tree.face_node(node, o), o.exact),
                None => (node, true),
            })
            .collect();
        let placed = datum_view_proto::Placed {
            chunk: meshed.chunk,
            node,
            placement: meshed.placement,
            faces: FaceRun::of(nodes),
            boxes: meshed.boxes,
        };
        (self.scene.add(meshed.shape, &placed)).map_err(|e| {
            vec![datum_core::Diagnostic::error(e.to_string(), span).with_code("E0471")]
        })?;
        let Some(added) = self.scene.bodies.last() else {
            return Ok(());
        };
        let (faces, edges) = (added.faces.clone(), added.edges.clone());
        for f in &self.scene.faces[faces.start as usize..] {
            self.own_boxes
                .entry(f.node)
                .and_modify(|b| *b = b.joined(f.bbox))
                .or_insert(f.bbox);
        }
        self.bodies.push(Body {
            node,
            piece_of,
            handle,
            faces,
            edges,
        });
        Ok(())
    }
}

/// A meshed body as the browser gets it.
struct Meshed {
    /// In the body's own frame, so that it stays the same when the body is moved.
    shape: Shape,
    /// Its name; the default where nothing is packed.
    chunk: ChunkId,
    placement: Placement,
    /// [`Placed::boxes`].
    boxes: Vec<BBox>,
}

impl Meshed {
    /// `part`: what the body is called. The error is one line for people.
    fn of(mesh: &PlacedMesh, part: &str, packing: Option<&Packing>) -> Result<Meshed, String> {
        let shape = shape(&mesh.mesh);
        let placement = Placement {
            turn: mesh.at.rot,
            shift: mesh.at.trans,
        };
        let packed = packing.map(|p| p.add(part, &mesh.key, &shape, placement));
        let boxes = mesh.boxes.iter().map(|b| BBox {
            min: b.min,
            max: b.max,
        });
        Ok(Meshed {
            shape,
            chunk: packed.transpose()?.unwrap_or_default(),
            placement,
            boxes: boxes.filter(|_| !placement.keeps_boxes()).collect(),
        })
    }
}

/// What a browser gets of a mesh.
fn shape(mesh: &DisplayMesh) -> Shape {
    let mut out = Shape {
        faces: (mesh.faces.iter())
            .map(|f| FaceShape {
                surface: surface(&f.surface),
                area: f.area,
                centroid: f.centroid,
                bbox: BBox {
                    min: f.bbox_min,
                    max: f.bbox_max,
                },
            })
            .collect(),
        mesh: datum_view_proto::Mesh {
            positions: mesh.positions.clone(),
            normals: mesh.normals.clone(),
            triangles: mesh.tris.clone(),
            triangle_face: mesh.tri_face.clone(),
            ..Default::default()
        },
        edges: Vec::with_capacity(mesh.edges.len()),
    };
    for e in &mesh.edges {
        let points = out.mesh.edge_points.len() as u32;
        out.mesh.edge_points.extend(&e.points);
        out.mesh.edge_ends.push(e.ends);
        out.edges.push(edge(e, points));
    }
    out
}

/// A body on its way into the scene.
struct NewBody {
    node: u32,
    /// [`Body::piece_of`].
    piece_of: u32,
    /// The shape it was lowered from; `None` for a purchased part or a spring, which is one
    /// thing whole.
    made_from: Option<ShapeId>,
    handle: Handle,
}

impl NewBody {
    fn of(node: u32, made_from: Option<ShapeId>, handle: Handle) -> Self {
        NewBody {
            node,
            piece_of: node,
            made_from,
            handle,
        }
    }
}

#[derive(Default)]
struct Members {
    /// Where bolts and springs go: the deliverable's own group.
    group: Option<u32>,
    members: BTreeMap<ShapeId, u32>,
}

fn edge(e: &DisplayEdge, points: u32) -> Edge {
    Edge {
        curve: match &e.curve {
            EdgeCurve::Line { direction } => Curve::Line {
                direction: *direction,
            },
            EdgeCurve::Circle {
                center,
                axis,
                radius,
                full,
            } => Curve::Circle {
                center: *center,
                axis: *axis,
                radius: *radius,
                full: *full,
            },
            EdgeCurve::Other { kind } => Curve::Other { name: kind.clone() },
        },
        length: e.length,
        points,
        count: e.points.len() as u32,
        faces: e.faces.clone(),
        smooth: e.smooth,
    }
}

fn surface(s: &FaceSurface) -> Surface {
    match s {
        FaceSurface::Plane { origin, normal } => Surface::Plane {
            origin: *origin,
            normal: *normal,
        },
        FaceSurface::Cylinder {
            origin,
            axis,
            radius,
            internal,
        } => Surface::Cylinder {
            origin: *origin,
            axis: *axis,
            radius: *radius,
            internal: *internal,
        },
        FaceSurface::Cone {
            origin,
            axis,
            radius,
            semi_angle,
            internal,
        } => Surface::Cone {
            origin: *origin,
            axis: *axis,
            radius: *radius,
            half_angle_deg: semi_angle.to_degrees(),
            internal: *internal,
        },
        FaceSurface::Sphere {
            center,
            radius,
            internal,
        } => Surface::Sphere {
            center: *center,
            radius: *radius,
            internal: *internal,
        },
        FaceSurface::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => Surface::Torus {
            center: *center,
            axis: *axis,
            major_radius: *major_radius,
            minor_radius: *minor_radius,
        },
        FaceSurface::Other { kind } => Surface::Other { name: kind.clone() },
    }
}
