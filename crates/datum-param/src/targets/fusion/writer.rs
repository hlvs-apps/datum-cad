//! The Fusion 360 writer: a [`ParamModel`] as ONE inline TypeScript script for
//! `MCP.ExecuteTypeScript` (docs/targets/FUSION.md is the recipe book; every recipe here
//! is one proven there or by this crate's acceptance runs).
//!
//! The script makes a new parametric document, declares every parameter as a user
//! parameter (`createByString`, a unit on every literal, the name resolved at run time
//! and every expression validated with `isValidExpression`), builds each component's
//! timeline from construction planes and fully-dimensioned sketches, places the
//! occurrences, recomputes, health-checks every timeline item and reports what it built
//! (`adsk.result`: parameters, every body's volume / area / centroid / box / topology).
//!
//! Output is a pure function of the model: the same model gives the same bytes.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use super::expr::{literal, number, param_unit, Printer};
use super::fold::{Placed, Prism, Rigid, Sum};
use super::names::fusion_names;
use super::prelude::prelude_for;
use crate::model::*;
use crate::target::*;
use datum_core::param::ExprEval;
use datum_core::span::Span;

/// The Fusion 360 target (TypeScript for `MCP.ExecuteTypeScript`).
#[derive(Clone, Copy, Debug, Default)]
pub struct FusionTarget;

impl ParamTarget for FusionTarget {
    fn name(&self) -> &'static str {
        "fusion"
    }

    fn capabilities(&self) -> Capabilities {
        capabilities()
    }

    fn emit(
        &self,
        model: &ParamModel,
        options: &EmitOptions,
    ) -> Result<Vec<OutputFile>, EmitError> {
        let script = build_script(model, options)?;
        Ok(vec![OutputFile {
            path: format!("{}.ts", options.stem),
            contents: script,
        }])
    }
}

/// The Fusion capability table (docs/targets/MODEL.md mirrors it).
pub fn capabilities() -> Capabilities {
    use Construct as C;
    use Support::*;
    let row = |construct, support, proven| Capability {
        construct,
        support,
        proven,
    };
    Capabilities {
        target: "fusion",
        rows: vec![
            row(C::SurfacePatch, Partial("exact NURBS sheet and rectangular boundary in a base feature; changes to its poles or trims require re-export"), true),
            row(C::Parameter, Partial("Length / Angle / Count / ratio (and Area, Volume, Force, Stress, Mass, Time); names resolved at run time; ranges are comments and every guard is checked by the scripts (after the recompute; the parameters script also before it assigns); a structural parameter is built in at export (no user parameter)"), true),
            row(C::Sketch, Partial("base / offset / angled planes and the plane normal to a path start; lines, three-point arcs, circles, ellipses (major-axis order checked), rectangles, polygons fully dimensioned; a spline path runs through FIXED points"), true),
            row(C::Extrude, Parametric, true),
            row(C::Revolve, Parametric, true),
            row(C::Sweep, Partial("along a line or an arc (parametric), a chain of several (parametric; checked by kernel replay, not yet run in Fusion) or a spline (fixed points)"), true),
            row(C::Loft, Parametric, true),
            row(C::Primitive, Parametric, true),
            row(C::Fillet, Partial("edges picked by key once, on the default geometry; Fusion's topology naming carries them"), true),
            row(C::Chamfer, Partial("edges picked by key once, on the default geometry"), true),
            row(C::Stitch, Parametric, true),
            row(C::Thicken, Parametric, true),
            row(C::Shell, Partial("open faces picked by key once, on the default geometry"), true),
            row(C::Combine, Partial("the tools of a body pattern are the copies present at build time"), true),
            row(C::Move, Partial("a rotation axis is fixed at export (the angle follows)"), true),
            row(C::Mirror, Partial("normals along X / Y / Z only (else reported); the normal is fixed at export"), true),
            row(C::Pattern, Partial("linear along X / Y / Z; circular over a constant full turn (else reported)"), true),
            row(C::Hole, Parametric, true),
            row(C::Thread, Partial("ISO Metric profile, designation `M<d>x<p>`, class 6g / 6H, modeled, the full length of the cylindrical face picked at export on its axis (fixed at export; size and class editable in Fusion); the check measures the body with it not modeled and checks its designation and class"), false),
            row(C::Frozen, Partial("an exact fixed body: BRepBodyDefinition in a base feature (FUSION.md §7); follows no parameter; needs the B-rep in the model, else reported"), true),
            row(C::Component, Parametric, true),
            row(C::Occurrence, Partial("placed by its joint (the ground, sub-assemblies and parts no joint places grounded at their pose); the script checks every pose after recompute (1e-4 mm)"), true),
            row(C::SubAssembly, Partial("nested components, grounded at the identity; their members jointed in the root's context"), true),
            row(C::Purchased, Partial("an empty component marked with its designation, or its frozen envelope"), true),
            row(C::Connector, Partial("kept as data in the script header; the one that places a part is its joint"), true),
            row(C::Joint, Partial("documents: joint origins on each part's own geometry (a circular edge on the axis, a planar face through the origin; picked at export, followed by Fusion's topological naming), loop joints of moving loops (Fusion closes them), motion checks of the driving joints; one timeline: joint origins at the component origin whose offsets are expressions (orientation fixed at export); rigid / revolute / slider / cylindrical / planar / ball motions; limits on a revolute / slider coordinate, relative to the exported pose; a joint VALUE is no parameter (Fusion resets it on recompute)"), true),
        ],
    }
}

/// The main script's header line that says how the design's printed threads are exported
/// (`// threads: iso …` / `// threads: printed …`; absent: no printed thread) — what
/// `datum fusion-push --printed-threads` is checked against.
pub const THREADS_LINE: &str = "// threads: ";

/// A JavaScript single-quoted string literal (`brep::js_quoted`'s escaping: control
/// characters and the line terminators U+2028 / U+2029 included).
pub(super) fn js(s: &str) -> String {
    super::brep::js_quoted(s, '\'')
}

/// A comment line's text: every JavaScript line terminator (`\n`, `\r`, U+2028, U+2029)
/// becomes a space, so the text cannot end the comment.
fn comment(s: &str) -> String {
    s.replace(['\n', '\r', '\u{2028}', '\u{2029}'], " ")
}

fn nums(v: &[f64]) -> String {
    let parts: Vec<String> = v.iter().map(|x| number(*x)).collect();
    format!("[{}]", parts.join(", "))
}

type Vec3 = [f64; 3];

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// datum's frame → Fusion's: the ONE rigid turn at the export boundary (datum is Z-up,
/// Fusion shows Y-up): datum +X stays +X, +Z becomes +Y, +Y becomes −Z (FUSION.md §12).
pub(super) fn up(v: Vec3) -> Vec3 {
    [v[0], v[2], -v[1]]
}

/// A rotation (row-major) seen in Fusion's frame: `U · r · Uᵀ` ([`up`]).
pub(super) fn up_rot(r: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    // Columns: U r Uᵀ e_x = U r e_x, e_y ↦ U r e_z, e_z ↦ −U r e_y.
    let col = |c: usize| up([r[0][c], r[1][c], r[2][c]]);
    let (cx, cy, cz) = (col(0), col(2), col(1).map(|v| -v));
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        out[i] = [cx[i], cy[i], cz[i]];
    }
    out
}

/// The rows of the shared PARAMETERS document (FUSION.md §13.6): every free,
/// non-structural parameter of `model` the Fusion writer can declare — `(datum name, Fusion
/// name, value expression, unit, expected internal value)`, in declaration order.
pub(crate) fn free_param_rows(model: &ParamModel) -> Vec<(String, String, String, String, f64)> {
    let fusion = fusion_names(model.params.iter().map(|p| p.name.as_str()));
    let mut out = Vec::new();
    for p in &model.params {
        if p.structural || !matches!(p.role, ParamRole::Free { .. }) {
            continue;
        }
        let (Some((unit, factor)), Ok((text, _))) = (param_unit(p.dim), literal(p.default)) else {
            continue;
        };
        let fname = fusion
            .get(&p.name)
            .cloned()
            .unwrap_or_else(|| p.name.clone());
        out.push((
            p.name.clone(),
            fname,
            text,
            unit.to_string(),
            p.default.value * factor,
        ));
    }
    out
}

/// A part's [`PartExpect`] as the `checkPart` row, in Fusion's frame ([`up`]): `[solids,
/// volume, area, min x y z, max x y z, |ΔV|, |ΔA|]` — the last two the volume and area
/// bounds of a surface within [`SURFACE_TOL_MM`] of datum's ([`PartExpect::tolerances`]).
pub(super) fn expect_row(e: &PartExpect) -> String {
    let (lo, hi) = (e.min, e.max);
    let (dv, da) = e.tolerances(SURFACE_TOL_MM);
    // The bounds rounded UP to 4 significant digits (a short literal, never tighter).
    let up4 = |v: f64| {
        if v <= 0.0 || !v.is_finite() {
            return v;
        }
        let m = 10f64.powi(3 - v.log10().floor() as i32);
        (v * m).ceil() / m
    };
    let mut row = vec![
        e.solids as f64,
        e.volume,
        e.area,
        lo[0],
        lo[2],
        -hi[1],
        hi[0],
        hi[2],
        -lo[1],
        up4(dv),
        up4(da),
    ];
    // A component with Fusion thread features: their count (`checkPart` measures with them
    // not modeled, then checks each one's ISO designation and class).
    if e.threads > 0 {
        row.push(e.threads as f64);
    }
    nums(&row)
}

/// The prelude function that checks a part against its [`expect_row`] `row`: `checkPart`, or
/// `checkThreads` for a row that carries a thread count (12 numbers — Fusion's ISO threads
/// checked by their parameters, the bodies with them not modeled; LANGUAGE.md §11.4).
pub(super) fn check_call(row: &str) -> &'static str {
    if row.matches(',').count() >= 11 {
        "checkThreads"
    } else {
        "checkPart"
    }
}

fn axis_vec(a: Axis) -> Vec3 {
    match a {
        Axis::X => [1.0, 0.0, 0.0],
        Axis::Y => [0.0, 1.0, 0.0],
        Axis::Z => [0.0, 0.0, 1.0],
    }
}

fn axis_index(a: Axis) -> usize {
    match a {
        Axis::X => 0,
        Axis::Y => 1,
        Axis::Z => 2,
    }
}

fn base_index(b: BasePlane) -> usize {
    match b {
        BasePlane::XY => 0,
        BasePlane::XZ => 1,
        BasePlane::YZ => 2,
    }
}

/// The `(u, v)` axes of a coordinate plane (model.rs conventions).
fn base_frame(b: BasePlane) -> (Vec3, Vec3) {
    super::fold::base_axes(b)
}

/// `v` turned by `a` about the unit vector `k` (Rodrigues).
fn rotate_vec(v: Vec3, k: Vec3, a: f64) -> Vec3 {
    let (s, c) = a.sin_cos();
    let kxv = cross(k, v);
    let kv = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
    let mut out = [0.0; 3];
    for i in 0..3 {
        out[i] = v[i] * c + kxv[i] * s + k[i] * kv * (1.0 - c);
    }
    out
}

/// A plane's numeric frame at the default point: origin, u, v (mm / unit vectors).
#[derive(Clone, Copy)]
struct Frame3 {
    o: Vec3,
    u: Vec3,
    v: Vec3,
}

impl Frame3 {
    fn n(&self) -> Vec3 {
        cross(self.u, self.v)
    }

    fn point(&self, u: f64, v: f64) -> Vec3 {
        [
            self.o[0] + u * self.u[0] + v * self.v[0],
            self.o[1] + u * self.u[1] + v * self.v[1],
            self.o[2] + u * self.u[2] + v * self.v[2],
        ]
    }
}

/// The emitter's state for one script.
struct Writer<'m> {
    check_only: bool,
    model: &'m ParamModel,
    printer: Printer<'m>,
    out: String,
    notes: Vec<String>,
    unsupported: Vec<Unsupported>,
    /// Per component index: its TS variable once created.
    comp_var: BTreeMap<usize, String>,
    /// Per (component, plane key): the construction plane's TS variable.
    planes: BTreeMap<(usize, String), String>,
    /// Per (component, path sketch): the path start, model mm.
    path_start: BTreeMap<(usize, usize), Vec3>,
    /// The guide rail of each helix path sketch `(component, feature)`: the profile-plane
    /// point `(u, v)` (mm) whose helix guides the sweep along it.
    helix_rails: BTreeMap<(usize, usize), (f64, f64)>,
    /// The script id of every occurrence ([`occurrence_ids`]): its variable `o<id>` and its
    /// `tag` (what the report finds it by).
    occ_ids: OccIds,
    /// The frozen bodies' names (= their functions' identifiers), in emission order.
    frozen_names: Vec<String>,
    /// The frozen bodies' functions (`brep::frozen_body_ts`), in emission order.
    frozen_fns: Vec<String>,
    /// The numbers of the frozen bodies' exact geometry ([`BuildScript::frozen`]), in emission
    /// order.
    frozen: Vec<Vec<f64>>,
    /// SPLIT mode ([`emit_calls`]): every frozen body reads its data from the design's
    /// attributes (stored by the data scripts, slices of at most this many bytes) instead
    /// of carrying it inline.
    data_mode: Option<usize>,
    /// In split mode: each distinct frozen data's key and slices, in emission order.
    frozen_data: Vec<(String, Vec<String>)>,
    /// The keys of the frozen data emitted so far (`D_<key>()` once per distinct data).
    data_keys: Vec<String>,
    /// LIBRARY mode (a documents export): the frozen data is read from the open library
    /// document of this identity (`brep::LIB_RUNTIME`), not carried by the script.
    library: Option<String>,
    /// The current component's folds ([`super::fold`]).
    plan: super::fold::Plan,
    /// The pose the next frozen body is built at (a fold).
    frozen_at: Option<super::fold::Rigid>,
    /// The letter shapes the sketches draw, by the name of their constant.
    letter_shapes: BTreeMap<String, String>,
    /// The stamps of the sketches of letters, in timeline order ([`Stamps::letters`]).
    letters: Vec<String>,
}

impl<'m> Writer<'m> {
    fn line(&mut self, s: &str) {
        if self.check_only {
            return;
        }
        self.out.push_str("  ");
        self.out.push_str(s);
        self.out.push('\n');
    }

    fn note(&mut self, s: String) {
        if !self.notes.contains(&s) {
            self.notes.push(s);
        }
    }

    fn unsupported(&mut self, site: &str, construct: Construct, reason: &str) {
        self.unsupported.push(Unsupported {
            site: site.to_string(),
            construct,
            reason: reason.to_string(),
        });
    }

    fn val(&self, id: ExprId) -> f64 {
        self.model.default_value(id).map(|q| q.value).unwrap_or(0.0)
    }

    fn is_const(&self, id: ExprId) -> bool {
        matches!(
            self.model.arena.get(id).map(|n| &n.node),
            Some(Node::Const(_))
        )
    }

    /// An expression template (`{w} / 4`), or `0` with the failure recorded.
    fn ex(&mut self, site: &str, id: ExprId) -> String {
        match self.printer.print(id, self.model.params.len()) {
            Ok(s) => s,
            Err(e) => {
                self.unsupported(site, Construct::Parameter, &e.message());
                "0".to_string()
            }
        }
    }

    /// A coordinate template: `''` when STRUCTURALLY zero (a constant 0).
    fn coord(&mut self, site: &str, id: ExprId) -> String {
        if self.is_const(id) && self.val(id) == 0.0 {
            String::new()
        } else {
            self.ex(site, id)
        }
    }

    /// `s` as an expression template (`''`: a zero no parameter moves), or `0` with the
    /// failure recorded.
    fn sum(&mut self, site: &str, s: &Sum) -> String {
        self.sum_text(s).unwrap_or_else(|| {
            let e = super::expr::PrintError::TooLong;
            self.unsupported(site, Construct::Parameter, &e.message());
            "0".to_string()
        })
    }

    fn sum_val(&self, s: &Sum) -> f64 {
        if s.is_zero() {
            return 0.0;
        }
        s.c + s.terms.iter().map(|&(k, id)| k * self.val(id)).sum::<f64>()
    }

    /// Coordinate `id` moved by `off`: its template (`''` when structurally zero) and value.
    fn coord_at(&mut self, site: &str, id: ExprId, off: &Sum) -> (String, f64) {
        if off.is_zero() {
            return (self.coord(site, id), self.val(id));
        }
        let mut s = if self.varies(&[id]) {
            Sum::of(id)
        } else {
            Sum::constant(self.val(id))
        };
        s.add(1.0, off);
        (self.sum(site, &s), self.sum_val(&s))
    }

    /// Whether any of `ids` depends on a parameter.
    fn varies(&self, ids: &[ExprId]) -> bool {
        ids.iter().any(|id| !self.model.arena.reads(*id).is_empty())
    }

    fn v3(&self, v: V3) -> Vec3 {
        [self.val(v[0]), self.val(v[1]), self.val(v[2])]
    }

    /// A geometric key's point as the expressions its numbers follow (`['{w} / 2', '', '{h}']`,
    /// `''` a structural zero): written beside the numbers for the STRUCTURE only
    /// (`sync::structure_masking` masks the numbers a parameter moves and keeps these — the
    /// helper ignores them). An expression that does not print is its number at the export
    /// values: structure, so a change of it is a rebuild (never an export failure).
    fn key_exprs(&self, v: V3) -> String {
        let parts: Vec<String> = v
            .iter()
            .map(|&id| {
                let t = if self.is_const(id) && self.val(id) == 0.0 {
                    String::new()
                } else {
                    self.printer
                        .print(id, self.model.params.len())
                        .unwrap_or_else(|_| number(self.val(id)))
                };
                js(&t)
            })
            .collect();
        format!("[{}]", parts.join(", "))
    }

    // ---- parameters ------------------------------------------------------------

    fn params(&mut self, fusion: &BTreeMap<String, String>, derived: bool) {
        self.line("// ---- parameters (datum name, Fusion name, expression, unit, comment, expected internal value)");
        let model = self.model;
        let comments = super::describe::param_comments(model);
        for (i, p) in model.params.iter().enumerate() {
            let site = format!("parameter {}", p.name);
            if p.structural {
                // It fixes HOW MUCH geometry there is: no CAD parameter can follow it, so
                // its uses are its value at export (Printer) and it is no user parameter.
                let value = literal(p.default).map(|l| l.0).unwrap_or_default();
                self.line(&format!(
                    "// {} = {value}: structural — fixed at export, not a user parameter",
                    comment(&p.name)
                ));
                self.note(format!(
                    "parameter {} = {value} is STRUCTURAL (it fixes how much geometry there is): its value at export is built in; re-export to change it",
                    p.name
                ));
                continue;
            }
            let Some((unit, factor)) = param_unit(p.dim) else {
                self.unsupported(
                    &site,
                    Construct::Parameter,
                    &format!("no Fusion unit for a {}", p.dim.type_name()),
                );
                continue;
            };
            let text = match p.role {
                ParamRole::Free { .. } => match literal(p.default) {
                    Ok((s, _)) => s,
                    Err(e) => {
                        self.unsupported(&site, Construct::Parameter, &e.message());
                        continue;
                    }
                },
                ParamRole::Derived { expr } => match self.printer.print(expr, i) {
                    Ok(s) => s,
                    Err(e) => {
                        self.unsupported(&site, Construct::Parameter, &e.message());
                        continue;
                    }
                },
            };
            // The user parameter's comment: the author's description, the documents it
            // changes, its range (FUSION.md §3.4).
            let note = comments.get(&p.name).cloned().unwrap_or_default();
            let fname = fusion
                .get(&p.name)
                .cloned()
                .unwrap_or_else(|| p.name.clone());
            let expect = p.default.value * factor;
            // A free parameter of a part document follows the parameters document.
            let call = if derived && matches!(p.role, ParamRole::Free { .. }) {
                "paramRef"
            } else {
                "param"
            };
            let l = format!(
                "{call}({}, {}, {}, {}, {}, {});",
                js(&p.name),
                js(&fname),
                js(&text),
                js(unit),
                js(&note),
                number(expect)
            );
            self.line(&l);
        }
    }

    // ---- planes and sketches ---------------------------------------------------------

    /// The plane's numeric frame at the default point, and its TS expression.
    fn plane(
        &mut self,
        ci: usize,
        cv: &str,
        site: &str,
        plane: &SketchPlane,
    ) -> Option<(Frame3, String)> {
        match *plane {
            SketchPlane::Base(b) => {
                let (u, v) = base_frame(b);
                let name = [
                    "xYConstructionPlane",
                    "xZConstructionPlane",
                    "yZConstructionPlane",
                ][base_index(b)];
                Some((Frame3 { o: [0.0; 3], u, v }, format!("{cv}.{name}")))
            }
            SketchPlane::Offset { base, distance } => {
                let (u, v) = base_frame(base);
                let n = cross(u, v);
                let d = self.val(distance);
                let f = Frame3 {
                    o: [n[0] * d, n[1] * d, n[2] * d],
                    u,
                    v,
                };
                let key = format!("offset {} #{}", base_index(base), distance.index());
                if let Some(var) = self.planes.get(&(ci, key.clone())) {
                    return Some((f, var.clone()));
                }
                let var = format!("pl{ci}_{}", self.planes.len());
                let e = self.ex(&format!("{site}.plane.offset"), distance);
                let l = format!(
                    "const {var} = offsetPlane({cv}, {}, {}, {}, {});",
                    base_index(base),
                    js(&e),
                    nums(&n),
                    js(&format!("plane {var}"))
                );
                self.line(&l);
                self.planes.insert((ci, key), var.clone());
                Some((f, var))
            }
            SketchPlane::Angled { base, axis, angle } => {
                let in_plane = match base {
                    BasePlane::XY => axis != Axis::Z,
                    BasePlane::XZ => axis != Axis::Y,
                    BasePlane::YZ => axis != Axis::X,
                };
                if !in_plane {
                    self.unsupported(
                        site,
                        Construct::Sketch,
                        "an angled plane's axis must lie in its base plane",
                    );
                    return None;
                }
                let (u0, v0) = base_frame(base);
                let a = self.val(angle);
                let k = axis_vec(axis);
                let f = Frame3 {
                    o: [0.0; 3],
                    u: rotate_vec(u0, k, a),
                    v: rotate_vec(v0, k, a),
                };
                let key = format!(
                    "angle {} {} #{}",
                    base_index(base),
                    axis_index(axis),
                    angle.index()
                );
                if let Some(var) = self.planes.get(&(ci, key.clone())) {
                    return Some((f, var.clone()));
                }
                let var = format!("pl{ci}_{}", self.planes.len());
                let e = self.ex(&format!("{site}.plane.angle"), angle);
                let l = format!(
                    "const {var} = anglePlane({cv}, {}, {}, {}, {}, {});",
                    base_index(base),
                    axis_index(axis),
                    js(&e),
                    nums(&f.n()),
                    js(&format!("plane {var}"))
                );
                self.line(&l);
                self.planes.insert((ci, key), var.clone());
                Some((f, var))
            }
            // Handled by the sketch itself (a pipe section).
            SketchPlane::PathStart { .. } => None,
        }
    }

    fn segs(&mut self, site: &str, segs: &[Segment], off: &[Sum; 2]) -> String {
        let mut parts = Vec::new();
        for (i, s) in segs.iter().enumerate() {
            let ss = format!("{site}.segments[{i}]");
            match s {
                Segment::Line { to } => {
                    let (ue, u) = self.coord_at(&ss, to.u, &off[0]);
                    let (ve, v) = self.coord_at(&ss, to.v, &off[1]);
                    parts.push(format!(
                        "['L', {}, {}, {}, {}]",
                        number(u),
                        number(v),
                        js(&ue),
                        js(&ve)
                    ));
                }
                Segment::Arc { mid, to, radius } => {
                    let (mue, mu) = self.coord_at(&ss, mid.u, &off[0]);
                    let (mve, mv) = self.coord_at(&ss, mid.v, &off[1]);
                    let (ue, u) = self.coord_at(&ss, to.u, &off[0]);
                    let (ve, v) = self.coord_at(&ss, to.v, &off[1]);
                    let re = match radius {
                        Some(r) => self.ex(&ss, *r),
                        None => String::new(),
                    };
                    parts.push(format!(
                        "['A', {}, {}, {}, {}, {}, {}, {}, {}, {}]",
                        number(mu),
                        number(mv),
                        js(&mue),
                        js(&mve),
                        number(u),
                        number(v),
                        js(&ue),
                        js(&ve),
                        js(&re)
                    ));
                }
            }
        }
        format!("[{}]", parts.join(", "))
    }

    /// The coordinate plane a turned base plane lies on: the sketch frame (the turned axes)
    /// and the plane's expression, with the turn as text (the frame's numbers are no
    /// structure, `sync::structure_masking`; the axes a sketch is drawn along are).
    fn turned(&self, cv: &str, base: BasePlane, m: &Placed) -> (Frame3, String, String) {
        let (u, v) = base_frame(base);
        let f = Frame3 {
            o: [0.0; 3],
            u: m.dir(u),
            v: m.dir(v),
        };
        let name = |d: Vec3| match super::fold::axis(d) {
            Some((k, s)) => format!("{}{}", if s < 0.0 { '-' } else { '+' }, ['x', 'y', 'z'][k]),
            None => String::new(),
        };
        let plane = match super::fold::axis(f.n()) {
            Some((0, _)) => "yZConstructionPlane",
            Some((1, _)) => "xZConstructionPlane",
            _ => "xYConstructionPlane",
        };
        let axes = if m.turns() {
            format!(", {}", js(&format!("{}{}", name(f.u), name(f.v))))
        } else {
            String::new()
        };
        (f, format!("{cv}.{plane}"), axes)
    }

    /// Emit sketch feature `fi` of component `ci`.
    fn sketch(&mut self, ci: usize, cv: &str, fi: usize, name: &str, s: &Sketch) {
        let site = format!("{}/{}", self.model.components[ci].name, name);
        let fv = format!("s{ci}_{fi}");
        if let SketchPlane::PathStart { path } = s.plane {
            // validate(): one circle centred on (0, 0).
            let Some(Curve::Circle { diameter, .. }) = s.curves.first() else {
                return;
            };
            let start = self
                .path_start
                .get(&(ci, path.0))
                .copied()
                .unwrap_or([0.0; 3]);
            let de = self.ex(&site, *diameter);
            let l = format!(
                "const {fv} = pathCircle({cv}, pa{ci}_{}, {}, {}, {}, {});",
                path.0,
                nums(&start),
                number(self.val(*diameter)),
                js(&de),
                js(name)
            );
            self.line(&l);
            return;
        }
        // Drawn where the moves of the one body made of it take it ([`super::fold`]).
        let seat = self.plan.sketches.get(&fi).cloned();
        let placed = match (&seat, &s.plane) {
            (Some(m), SketchPlane::Base(b)) => Some(self.turned(cv, *b, m)),
            _ => self
                .plane(ci, cv, &site, &s.plane)
                .map(|(f, p)| (f, p, String::new())),
        };
        let Some((f3, pv, axes)) = placed else {
            return;
        };
        let off = match &seat {
            Some(m) => [m.along(f3.u), m.along(f3.v)],
            None => [Sum::default(), Sum::default()],
        };
        let moved = off.iter().any(|o| !o.terms.is_empty());
        let l = format!(
            "const {fv} = frame({cv}, {pv}, {}, {}, {}, {}{axes});",
            js(name),
            nums(&f3.o),
            nums(&f3.u),
            nums(&f3.v)
        );
        self.line(&l);
        if let Some(text) = &s.letters {
            // (no parameter moves letters in their plane: `fold::drawable`)
            let by = (off[0].c, off[1].c);
            let (rows, stamp) = super::letters::drawn(text, by, &mut self.letter_shapes);
            self.line(&format!(
                "const n{ci}_{fi} = letters({fv}, {rows}, '{stamp}');"
            ));
            self.letters.push(stamp);
        }
        for (k, c) in s.curves.iter().enumerate() {
            let cs = format!("{site}.curves[{k}]");
            match c {
                Curve::Ellipse {
                    center,
                    width,
                    height,
                } => {
                    let (u, cu) = self.coord_at(&cs, center.u, &off[0]);
                    let (v, cv) = self.coord_at(&cs, center.v, &off[1]);
                    let (w, h) = (self.ex(&cs, *width), self.ex(&cs, *height));
                    let center = nums(&[cu, cv]);
                    let sizes = nums(&[self.val(*width), self.val(*height)]);
                    self.line(&format!(
                        "ellipse({fv}, {center}, {sizes}, [{}, {}], [{}, {}]);",
                        js(&u),
                        js(&v),
                        js(&w),
                        js(&h)
                    ));
                }
                Curve::Circle { center, diameter } => {
                    let (ue, u) = self.coord_at(&cs, center.u, &off[0]);
                    let (ve, v) = self.coord_at(&cs, center.v, &off[1]);
                    let de = self.ex(&cs, *diameter);
                    let l = format!(
                        "circle({fv}, {}, {}, {}, {}, {}, {});",
                        number(u),
                        number(v),
                        number(self.val(*diameter)),
                        js(&ue),
                        js(&ve),
                        js(&de)
                    );
                    self.line(&l);
                }
                Curve::Rect {
                    corner,
                    width,
                    height,
                } => {
                    let (ue, u) = self.coord_at(&cs, corner.u, &off[0]);
                    let (ve, v) = self.coord_at(&cs, corner.v, &off[1]);
                    let (we, he) = (self.ex(&cs, *width), self.ex(&cs, *height));
                    let l = format!(
                        "rect({fv}, {}, {}, {}, {}, {}, {}, {}, {});",
                        number(u),
                        number(v),
                        number(self.val(*width)),
                        number(self.val(*height)),
                        js(&ue),
                        js(&ve),
                        js(&we),
                        js(&he)
                    );
                    self.line(&l);
                }
                Curve::Polygon { vertices }
                    if !moved
                        && !self.varies(
                            &vertices.iter().flat_map(|v| [v.u, v.v]).collect::<Vec<_>>(),
                        ) =>
                {
                    // No parameter moves it: drawn exactly at its vertices, no dimensions.
                    let uv: Vec<f64> = vertices
                        .iter()
                        .flat_map(|v| {
                            [
                                self.coord_at(&cs, v.u, &off[0]).1,
                                self.coord_at(&cs, v.v, &off[1]).1,
                            ]
                        })
                        .collect();
                    self.line(&format!("polyAt({fv}, {});", nums(&uv)));
                }
                Curve::Polygon { vertices } => {
                    let mut pts = Vec::new();
                    let mut exs = Vec::new();
                    for v in vertices {
                        let (ue, u) = self.coord_at(&cs, v.u, &off[0]);
                        let (ve, w) = self.coord_at(&cs, v.v, &off[1]);
                        pts.push(nums(&[u, w]));
                        exs.push(format!("[{}, {}]", js(&ue), js(&ve)));
                    }
                    let l = format!("poly({fv}, [{}], [{}]);", pts.join(", "), exs.join(", "));
                    self.line(&l);
                }
                Curve::Outline { start, segments } | Curve::Chain { start, segments } => {
                    let closed = matches!(c, Curve::Outline { .. });
                    let (ue, u) = self.coord_at(&cs, start.u, &off[0]);
                    let (ve, v) = self.coord_at(&cs, start.v, &off[1]);
                    let st = format!("[{}, {}, {}, {}]", number(u), number(v), js(&ue), js(&ve));
                    let sg = self.segs(&cs, segments, &off);
                    if closed {
                        self.line(&format!("chain({fv}, {st}, {sg}, true);"));
                    } else {
                        self.line(&format!(
                            "const k{ci}_{fi} = chain({fv}, {st}, {sg}, false);"
                        ));
                        // Several curves: exactly these, in order (no chain Fusion looks for).
                        self.line(&if segments.len() > 1 {
                            format!("const pa{ci}_{fi} = pathOf({cv}, k{ci}_{fi});")
                        } else {
                            format!("const pa{ci}_{fi} = {cv}.features.createPath(k{ci}_{fi}[0]);")
                        });
                        let p = f3.point(self.val(start.u), self.val(start.v));
                        self.path_start.insert((ci, fi), p);
                    }
                }
                Curve::Helix {
                    radius,
                    pitch,
                    turns,
                } => {
                    if self.varies(&[*radius, *pitch, *turns]) {
                        self.note(format!(
                            "{site}: the helix path is a NURBS curve FIXED at export (its radius, pitch and turns do not follow)"
                        ));
                    }
                    let (r, p, t) = (self.val(*radius), self.val(*pitch), self.val(*turns));
                    // The guide rail: the helix the profile's outermost point runs on (the
                    // same screw motion), so the sweep turns the profile with the screw.
                    let (ru, rv) = self.helix_rails.get(&(ci, fi)).copied().unwrap_or((r, 0.0));
                    self.line(&format!(
                        "const k{ci}_{fi} = helix({fv}, {}, {}, {}, {}, {});",
                        number(r),
                        number(p),
                        number(t),
                        number(ru),
                        number(rv)
                    ));
                    self.line(&format!("const pa{ci}_{fi} = pathOf({cv}, k{ci}_{fi}[0]);"));
                }
                Curve::Spline { points } => {
                    let pts: Vec<String> = points.iter().map(|p| nums(&self.v3(*p))).collect();
                    if self.varies(&points.iter().flatten().copied().collect::<Vec<_>>()) {
                        self.note(format!(
                            "{site}: the spline path runs through points FIXED at export"
                        ));
                    }
                    self.line(&format!(
                        "const k{ci}_{fi} = spline({fv}, [{}]);",
                        pts.join(", ")
                    ));
                    self.line(&format!(
                        "const pa{ci}_{fi} = {cv}.features.createPath(k{ci}_{fi}[0]);"
                    ));
                    if let Some(p) = points.first() {
                        let p = self.v3(*p);
                        self.path_start.insert((ci, fi), p);
                    }
                }
            }
        }
    }

    /// What a feature takes of profile sketch `fid`: `profileOf(s…, loops)`, or for a sketch of
    /// several areas `areasOf(s…, [loops of each])` (letters: what drew them says how many).
    fn profile(&self, ci: usize, fid: FeatureId) -> String {
        let sketch = match self.model.components[ci]
            .features
            .get(fid.0)
            .map(|f| &f.kind)
        {
            Some(FeatureKind::Sketch(s)) => Some(s),
            _ => None,
        };
        match sketch {
            Some(s) if s.letters.is_some() => format!("areasOf(s{ci}_{f}, n{ci}_{f})", f = fid.0),
            Some(s) if !s.area_starts.is_empty() => {
                let loops: Vec<String> = s
                    .by_area(&s.curves)
                    .iter()
                    .map(|a| a.len().to_string())
                    .collect();
                format!("areasOf(s{ci}_{}, [{}])", fid.0, loops.join(", "))
            }
            _ => format!(
                "profileOf(s{ci}_{}, {})",
                fid.0,
                sketch.map_or(1, |s| s.curves.len())
            ),
        }
    }

    /// The flip-aware frame variable of a sketch (for extrude directions).
    fn op_args(&self, ci: usize, op: BodyOp) -> (&'static str, String) {
        let b = op.body().0;
        match op {
            BodyOp::New(_) => ("0", "null".to_string()),
            BodyOp::Join(_) => ("1", format!("b{ci}_{b}")),
            BodyOp::Cut(_) => ("2", format!("b{ci}_{b}")),
            BodyOp::Intersect(_) => ("3", format!("b{ci}_{b}")),
        }
    }

    fn body_name(&self, ci: usize, b: BodyId) -> String {
        self.model.components[ci]
            .bodies
            .get(b.0)
            .cloned()
            .unwrap_or_default()
    }

    /// After a body-making feature: a NEW op names its slot.
    fn result(&mut self, ci: usize, fv: &str, op: BodyOp) {
        if let BodyOp::New(b) = op {
            let l = format!(
                "b{ci}_{} = named(bodiesOf({fv}), {});",
                b.0,
                js(&self.body_name(ci, b))
            );
            self.line(&l);
        }
    }

    fn bodies_list(&self, ci: usize, bs: &[BodyId]) -> String {
        if bs.len() == 1 {
            return format!("b{ci}_{}", bs[0].0);
        }
        let parts: Vec<String> = bs.iter().map(|b| format!("...b{ci}_{}", b.0)).collect();
        format!("[{}]", parts.join(", "))
    }

    fn edges(&mut self, ci: usize, site: &str, body: BodyId, e: &EdgeSelection) -> (String, bool) {
        match e {
            EdgeSelection::All => (format!("allEdges(b{ci}_{})", body.0), true),
            EdgeSelection::Keys(keys) => {
                self.note("edge / face references are picked by geometric key ONCE, on the default geometry; Fusion's own topology naming carries them through a change".to_string());
                let parts: Vec<String> = keys
                    .iter()
                    .map(|k| {
                        format!(
                            "edgeByKey(b{ci}_{}, {}, {}, {})",
                            body.0,
                            nums(&self.v3(k.point)),
                            nums(&self.v3(k.direction)),
                            self.key_exprs(k.point)
                        )
                    })
                    .collect();
                let _ = site;
                (format!("[{}]", parts.join(", ")), false)
            }
        }
    }

    /// The coordinate axis `v` (default) is parallel to: `(index, sign)`.
    fn axis_of(v: Vec3) -> Option<(usize, f64)> {
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if n == 0.0 {
            return None;
        }
        (0..3).find_map(|i| {
            let c = v[i] / n;
            (c.abs() > 1.0 - 1e-12).then_some((i, c.signum()))
        })
    }

    fn feature(&mut self, ci: usize, cv: &str, fi: usize, f: &Feature) {
        let model = self.model;
        let comp = &model.components[ci];
        let site = format!("{}/{}", comp.name, f.name);
        let fv = format!("f{ci}_{fi}");
        if self.plan.skip.contains(&fi) {
            let (what, into) = match f.kind {
                FeatureKind::Combine { .. } => ("combine", "a later one"),
                FeatureKind::Primitive { .. } => ("primitive", "an earlier one"),
                _ => ("move", "an earlier feature"),
            };
            self.line(&format!(
                "// {}: {what} (folded into {into})",
                comment(&f.name)
            ));
            return;
        }
        self.line(&format!(
            "// {}: {}",
            comment(&f.name),
            f.kind.construct().name()
        ));
        if let (Some(all), FeatureKind::Primitive { body, .. }) =
            (self.plan.prisms.get(&fi).cloned(), &f.kind)
        {
            self.shared_prisms(ci, cv, &site, *body, &all);
            return;
        }
        if let (Some(m), FeatureKind::Primitive { shape, body }) =
            (self.plan.placed.get(&fi).copied(), &f.kind)
        {
            self.placed_primitive(ci, cv, shape, *body, &m);
            return;
        }
        let seat = self.plan.seated.get(&fi).cloned();
        if let (Some(m), FeatureKind::Primitive { shape, body }) = (&seat, &f.kind) {
            self.seated_primitive(ci, cv, fi, &site, &f.name, shape, *body, m);
            return;
        }
        if let (Some(m), FeatureKind::Move { bodies, .. }) =
            (self.plan.merged.get(&fi).cloned(), &f.kind)
        {
            self.merged_move(ci, cv, &fv, &site, bodies, &m);
            return;
        }
        match &f.kind {
            FeatureKind::Sketch(s) => self.sketch(ci, cv, fi, &f.name, s),
            FeatureKind::Extrude {
                profile,
                distance,
                direction,
                op,
            } => {
                let d = self.ex(&site, *distance);
                let (o, t) = self.op_args(ci, *op);
                let start = match (&seat, comp.features.get(profile.0).map(|f| &f.kind)) {
                    (
                        Some(m),
                        Some(FeatureKind::Sketch(Sketch {
                            plane: SketchPlane::Base(b) | SketchPlane::Offset { base: b, .. },
                            ..
                        })),
                    ) => {
                        let (u, v) = base_frame(*b);
                        self.start(&site, &m.along(m.dir(cross(u, v))))
                    }
                    _ => String::new(),
                };
                let l = format!(
                    "const {fv} = extrude({cv}, s{ci}_{}, {}, {}, {}, {o}, {t}{start});",
                    profile.0,
                    self.profile(ci, *profile),
                    js(&d),
                    *direction == ExtentDirection::Positive
                );
                self.line(&l);
                self.result(ci, &fv, *op);
            }
            FeatureKind::Revolve {
                profile,
                axis,
                angle,
                op,
            } => {
                let mut a = self.ex(&site, *angle);
                let (o, t) = self.op_args(ci, *op);
                let mut k = axis_index(*axis);
                if let Some((to, sign)) = seat
                    .as_ref()
                    .and_then(|m| super::fold::axis(m.dir(axis_vec(*axis))))
                {
                    k = to;
                    if sign < 0.0 {
                        a = format!("-({a})");
                    }
                }
                let l = format!(
                    "const {fv} = revolve({cv}, {}, {k}, {}, {o}, {t});",
                    self.profile(ci, *profile),
                    js(&a)
                );
                self.line(&l);
                self.result(ci, &fv, *op);
            }
            FeatureKind::Sweep { profile, path, op } => {
                if let Some(FeatureKind::Sketch(s)) = comp.features.get(path.0).map(|f| &f.kind) {
                    if matches!(s.curves.first(), Some(Curve::Spline { .. })) {
                        self.note(format!("{site}: swept along a spline through fixed points"));
                    }
                }
                let (o, t) = self.op_args(ci, *op);
                let helix = matches!(comp.features.get(path.0).map(|f| &f.kind),
                    Some(FeatureKind::Sketch(s)) if matches!(s.curves.first(), Some(Curve::Helix { .. })));
                let rail = if helix {
                    format!("k{ci}_{}[1]", path.0)
                } else {
                    "null".to_string()
                };
                let l = format!(
                    "const {fv} = sweep({cv}, {}, pa{ci}_{}, {o}, {t}, {rail});",
                    self.profile(ci, *profile),
                    path.0
                );
                self.line(&l);
                self.result(ci, &fv, *op);
            }
            FeatureKind::Loft { sections, op } => {
                self.note(format!(
                    "{site}: the loft's surfaces are Fusion's own blend through the sections \
                     (datum's kernel may blend them otherwise: MODEL.md §6)"
                ));
                let profs: Vec<String> = sections.iter().map(|s| self.profile(ci, *s)).collect();
                let (o, t) = self.op_args(ci, *op);
                let l = format!("const {fv} = loft({cv}, [{}], {o}, {t});", profs.join(", "));
                self.line(&l);
                self.result(ci, &fv, *op);
            }
            FeatureKind::Primitive { shape, body } => {
                self.primitive(ci, cv, fi, &site, &f.name, shape, *body)
            }
            FeatureKind::Fillet {
                body,
                edges,
                radius,
            } => {
                let (es, chain) = self.edges(ci, &site, *body, edges);
                let r = self.ex(&site, *radius);
                self.line(&format!(
                    "const {fv} = fillet({cv}, {es}, {}, {chain});",
                    js(&r)
                ));
            }
            FeatureKind::Chamfer {
                body,
                edges,
                distance,
            } => {
                let (es, _) = self.edges(ci, &site, *body, edges);
                let d = self.ex(&site, *distance);
                self.line(&format!("const {fv} = chamfer({cv}, {es}, {});", js(&d)));
            }
            FeatureKind::Stitch { sheets, body } => {
                self.line(&format!(
                    "const {fv} = stitch({cv}, {});",
                    self.bodies_list(ci, sheets)
                ));
                self.result(ci, &fv, BodyOp::New(*body));
                for sheet in sheets {
                    self.line(&format!("b{ci}_{} = [];", sheet.0));
                }
            }
            FeatureKind::Thicken {
                sheet,
                thickness,
                body,
            } => {
                let distance = self.ex(&site, *thickness);
                self.line(&format!(
                    "const {fv} = thicken({cv}, b{ci}_{}[0], {});",
                    sheet.0,
                    js(&distance)
                ));
                self.result(ci, &fv, BodyOp::New(*body));
                self.line(&format!("b{ci}_{} = [];", sheet.0));
            }
            FeatureKind::Shell {
                body,
                open,
                thickness,
            } => {
                self.note("edge / face references are picked by geometric key ONCE, on the default geometry; Fusion's own topology naming carries them through a change".to_string());
                let faces: Vec<String> = open
                    .iter()
                    .map(|k| {
                        format!(
                            "faceByKey({cv}, b{ci}_{}, {}, {}, {})",
                            body.0,
                            nums(&self.v3(k.point)),
                            nums(&self.v3(k.normal)),
                            self.key_exprs(k.point)
                        )
                    })
                    .collect();
                let t = self.ex(&site, *thickness);
                self.line(&format!(
                    "const {fv} = shell({cv}, [{}], {});",
                    faces.join(", "),
                    js(&t)
                ));
            }
            FeatureKind::Combine {
                target,
                tools,
                op,
                keep_tools,
            } => {
                let o = match op {
                    CombineOp::Join => "1",
                    CombineOp::Cut => "2",
                    CombineOp::Intersect => "3",
                };
                let mut tools = self.plan.tools.get(&fi).unwrap_or(tools).clone();
                tools.retain(|b| !self.plan.shared.contains(&b.0));
                let tools = &tools;
                let tl = self.bodies_list(ci, tools);
                // Every body the combine leaves is the target slot's (a join of bodies that
                // do not touch leaves several in Fusion), named for a later stage.
                self.line(&format!(
                    "b{ci}_{t} = named(combine({cv}, b{ci}_{t}, {tl}, {o}, {keep_tools}), {});",
                    js(&self.body_name(ci, *target)),
                    t = target.0
                ));
                let _ = fv;
                if !keep_tools {
                    for t in tools {
                        self.line(&format!("b{ci}_{} = [];", t.0));
                    }
                }
            }
            FeatureKind::Move { bodies, motion } => {
                let bl = self.bodies_list(ci, bodies);
                match motion {
                    Motion::Translate { offset } => {
                        let [x, y, z] = [
                            self.ex(&site, offset[0]),
                            self.ex(&site, offset[1]),
                            self.ex(&site, offset[2]),
                        ];
                        self.line(&format!(
                            "const {fv} = translate({cv}, {bl}, {}, {}, {});",
                            js(&x),
                            js(&y),
                            js(&z)
                        ));
                    }
                    Motion::Rotate { axis, angle } => {
                        if self.varies(axis) {
                            self.note(format!(
                                "{site}: the rotation axis is fixed at export (its angle follows)"
                            ));
                        }
                        let dir = self.v3(*axis);
                        let mut a = self.ex(&site, *angle);
                        let k = match Self::axis_of(dir) {
                            Some((i, s)) => {
                                if s < 0.0 {
                                    a = format!("-({a})");
                                }
                                i as i64
                            }
                            None => -1,
                        };
                        if dir == [0.0; 3] {
                            self.unsupported(&site, Construct::Move, "a zero rotation axis");
                            return;
                        }
                        self.line(&format!(
                            "const {fv} = rotate({cv}, {bl}, {k}, {}, {}, {});",
                            nums(&dir),
                            js(&a),
                            js(&f.name)
                        ));
                    }
                }
            }
            FeatureKind::Mirror { body, normal } => {
                let n = self.v3(*normal);
                let Some((k, _)) = Self::axis_of(n) else {
                    self.unsupported(
                        &site,
                        Construct::Mirror,
                        "Fusion mirrors across the origin planes only (normal along X, Y or Z)",
                    );
                    return;
                };
                if self.varies(normal) {
                    self.note(format!("{site}: the mirror plane is fixed at export"));
                }
                let l = format!(
                    "b{ci}_{} = named(mirror({cv}, b{ci}_{}, {k}), {});",
                    body.0,
                    body.0,
                    js(&self.body_name(ci, *body))
                );
                self.line(&l);
            }
            FeatureKind::Pattern { of, layout } => {
                let ents = match of {
                    PatternOf::Bodies(b) => format!("b{ci}_{}", b.0),
                    PatternOf::Features(fs) => {
                        let p: Vec<String> = fs.iter().map(|x| format!("f{ci}_{}", x.0)).collect();
                        format!("[{}]", p.join(", "))
                    }
                };
                match layout {
                    PatternLayout::Linear {
                        direction,
                        count,
                        spacing,
                    } => {
                        let (n, d) = (self.ex(&site, *count), self.ex(&site, *spacing));
                        self.line(&format!(
                            "const {fv} = linPattern({cv}, {ents}, {}, {}, {});",
                            axis_index(*direction),
                            js(&n),
                            js(&d)
                        ));
                    }
                    PatternLayout::Circular { axis, count, angle } => {
                        let full = self.is_const(*angle)
                            && (self.val(*angle) - std::f64::consts::TAU).abs() < 1e-12;
                        if !full {
                            self.unsupported(&site, Construct::Pattern, "a circular pattern over less than a constant full turn (Fusion places the last copy AT the total angle)");
                            return;
                        }
                        let n = self.ex(&site, *count);
                        self.line(&format!(
                            "const {fv} = cirPattern({cv}, {ents}, {}, {}, '360 deg');",
                            axis_index(*axis),
                            js(&n)
                        ));
                    }
                }
                if let PatternOf::Bodies(b) = of {
                    self.line(&format!(
                        "b{ci}_{} = named(uniqueBodies(b{ci}_{}.concat(bodiesOf({fv}))), {});",
                        b.0,
                        b.0,
                        js(&self.body_name(ci, *b))
                    ));
                    let uses = comp.features[fi + 1..].iter().any(|g| {
                        matches!(&g.kind, FeatureKind::Combine { tools, .. } if tools.contains(b))
                    });
                    if uses {
                        self.note(format!("{site}: a combine takes the pattern's copies present at build time — a count change needs a re-export"));
                    }
                }
            }
            FeatureKind::Hole(h) => self.hole(ci, cv, fi, &site, &f.name, h),
            FeatureKind::Thread(t) => {
                let fv = format!("f{ci}_{fi}");
                self.line(&format!(
                    "const {fv} = thread({cv}, {}, {}, {}, {}, {}, {}, {}, {}, {});",
                    js(&f.name),
                    t.internal,
                    js(&t.designation()),
                    js(t.class()),
                    number(t.radius),
                    nums(&t.origin),
                    nums(&t.axis),
                    number(if t.internal { -t.pitch } else { 0.0 }),
                    number(t.length)
                ));
            }
            FeatureKind::SurfacePatch {
                body,
                default_sheet,
                ..
            } => {
                if self
                    .exact_body(ci, cv, &site, *body, default_sheet, Construct::SurfacePatch)
                    .is_none()
                {
                    return;
                }
                self.line(&format!(
                    "if (b{ci}_{b}[0].isSolid || b{ci}_{b}[0].faces.count !== 1) throw new Error({});",
                    js(&format!("{site}: expected a single-face NURBS sheet")), b = body.0,
                ));
            }
            FeatureKind::Frozen(fz) => {
                let Some(desc) = fz.geometry.brep.as_deref() else {
                    self.unsupported(
                        &site,
                        Construct::Frozen,
                        &format!("frozen geometry `{}` carries no B-rep", fz.geometry.id),
                    );
                    return;
                };
                self.frozen_at = self.plan.frozen.get(&fi).copied();
                let Some(name) = self.exact_body(ci, cv, &site, fz.body, desc, Construct::Frozen)
                else {
                    return;
                };
                let ignores = if fz.ignores.is_empty() {
                    String::new()
                } else {
                    format!(" (does not follow {})", fz.ignores.join(", "))
                };
                self.note(format!(
                    "{site}: a FROZEN exact body `{}` (base feature frozen_{name}){ignores}",
                    fz.geometry.id
                ));
            }
        }
    }

    /// A move's motion (`None`: a parameter turns it).
    fn motion(&self, m: &Motion) -> Option<Placed> {
        match m {
            Motion::Translate { offset } => Some(Placed {
                r: Rigid::ID.r,
                t: offset.map(|id| {
                    if self.varies(&[id]) {
                        Sum::of(id)
                    } else {
                        Sum::constant(self.val(id))
                    }
                }),
            }),
            Motion::Rotate { axis, angle } => {
                let ids = [axis[0], axis[1], axis[2], *angle];
                let a = self.v3(*axis);
                (!self.varies(&ids) && a != [0.0; 3])
                    .then(|| Rigid::rotation(a, self.val(*angle)).into())
            }
        }
    }

    /// `s` as an expression, when it prints within half an expression's length (it may be
    /// added to another).
    fn sum_text(&self, s: &Sum) -> Option<String> {
        let print = |id: ExprId| self.printer.print(id, self.model.params.len());
        let mut out = String::new();
        for &(k, id) in &s.terms {
            let e = print(id).ok()?;
            let sign = match (out.is_empty(), k < 0.0) {
                (true, false) => "",
                (true, true) => "-",
                (false, false) => " + ",
                (false, true) => " - ",
            };
            out.push_str(sign);
            if k.abs() != 1.0 {
                out.push_str(&format!("{} * ({e})", number(k.abs())));
            } else if k < 0.0 {
                out.push_str(&format!("({e})"));
            } else {
                out.push_str(&e);
            }
            if out.len() > super::expr::MAX_EXPR_LEN / 2 {
                return None;
            }
        }
        if s.is_zero() {
            return Some(out);
        }
        if out.is_empty() {
            return Some(format!("{} mm", number(s.c)));
        }
        if s.c.abs() >= 1e-12 {
            let sign = if s.c < 0.0 { "-" } else { "+" };
            out.push_str(&format!(" {sign} {} mm", number(s.c.abs())));
        }
        Some(out)
    }

    /// Reads a component's numbers for [`super::fold`].
    fn numbers<T>(&self, read: impl FnOnce(&super::fold::Numbers) -> T) -> T {
        read(&super::fold::Numbers {
            motion: &|m| self.motion(m),
            varies: &|id| self.varies(&[id]),
            value: &|id| self.val(id),
            text: &|s| self.sum_text(s),
        })
    }

    /// The start argument of an `extrude` (`, '…'`; nothing for a start on the sketch).
    fn start(&mut self, site: &str, s: &Sum) -> String {
        match self.sum(site, s) {
            e if e.is_empty() => e,
            e => format!(", {}", js(&e)),
        }
    }

    /// A length argument: a number no parameter moves, else its expression.
    fn length(&mut self, site: &str, s: &Sum) -> String {
        match s.fixed() {
            Some(c) => number(if s.is_zero() { 0.0 } else { c }),
            None => {
                let e = self.sum(site, s);
                js(&e)
            }
        }
    }

    /// A `box` / `cylinder` built where its moves take it, `m` ([`super::fold`]): a fixed
    /// upright footprint drawn at its place (a [`Self::placed_primitive`] whose height or start
    /// follows a parameter), else its dimensioned sketch, offset, on the plane the turn takes
    /// it to.
    #[allow(clippy::too_many_arguments)]
    fn seated_primitive(
        &mut self,
        ci: usize,
        cv: &str,
        fi: usize,
        site: &str,
        name: &str,
        shape: &Primitive,
        body: BodyId,
        m: &Placed,
    ) {
        let bn = js(&self.body_name(ci, body));
        let (foot, height) = match *shape {
            Primitive::Box { x, y, z } => (vec![x, y], z),
            Primitive::Cylinder { diameter, height } => (vec![diameter], height),
            _ => return,
        };
        if let Some(p) = self.numbers(|n| Prism::of(shape, m, n)) {
            let foot = match p.foot.len() {
                3 => format!("null, {}", nums(&p.foot)),
                _ => format!("{}, null", nums(&p.foot)),
            };
            let (z0, h) = (self.length(site, &p.z0), self.length(site, &p.h));
            self.line(&format!(
                "b{ci}_{} = prismAt({cv}, {bn}, {foot}, {z0}, {h});",
                body.0
            ));
            return;
        }
        let (fv, sv) = (format!("f{ci}_{fi}"), format!("s{ci}_{fi}"));
        let (f3, plane, axes) = self.turned(cv, BasePlane::XY, m);
        self.line(&format!(
            "const {sv} = frame({cv}, {plane}, {}, [0, 0, 0], {}, {}{axes});",
            js(&format!("{name} sketch")),
            nums(&f3.u),
            nums(&f3.v)
        ));
        let (du, dv) = (m.along(f3.u), m.along(f3.v));
        let (ue, ve) = (self.sum(site, &du), self.sum(site, &dv));
        let (u, v) = (self.sum_val(&du), self.sum_val(&dv));
        let sizes: Vec<String> = foot.iter().map(|id| number(self.val(*id))).collect();
        let exprs: Vec<String> = foot
            .iter()
            .map(|id| {
                let e = self.ex(site, *id);
                js(&e)
            })
            .collect();
        self.line(&format!(
            "{}({sv}, {}, {}, {}, {}, {}, {});",
            if foot.len() == 2 { "rect" } else { "circle" },
            number(u),
            number(v),
            sizes.join(", "),
            js(&ue),
            js(&ve),
            exprs.join(", ")
        ));
        let he = self.ex(site, height);
        let start = self.start(site, &m.along(f3.n()));
        self.line(&format!(
            "const {fv} = extrude({cv}, {sv}, profileOf({sv}, 1), {}, true, 0, null{start});",
            js(&he)
        ));
        self.line(&format!("b{ci}_{} = named(bodiesOf({fv}), {bn});", body.0));
    }

    /// The prisms `all` (feature indices, the first one's body `body`) as one sketch and one
    /// extrude ([`super::fold::Plan::prisms`]).
    fn shared_prisms(&mut self, ci: usize, cv: &str, site: &str, body: BodyId, all: &[usize]) {
        let model = self.model;
        let feats = &model.components[ci].features;
        let made: Vec<Prism> = all
            .iter()
            .filter_map(|i| {
                let FeatureKind::Primitive { shape, .. } = &feats.get(*i)?.kind else {
                    return None;
                };
                let m = self.plan.seated.get(i).cloned();
                let m = m.or_else(|| self.plan.placed.get(i).map(|r| (*r).into()));
                let m = m.unwrap_or(Rigid::ID.into());
                self.numbers(|n| Prism::of(shape, &m, n))
            })
            .collect();
        let Some(first) = made.first().cloned() else {
            return;
        };
        let feet: Vec<String> = made.iter().map(|p| nums(&p.foot)).collect();
        let (z0, h) = (self.length(site, &first.z0), self.length(site, &first.h));
        self.line(&format!(
            "b{ci}_{} = prismsAt({cv}, {}, [{}], {z0}, {h});",
            body.0,
            js(&self.body_name(ci, body)),
            feet.join(", ")
        ));
    }

    /// A run of moves of the same bodies as one move, or a turn and a translation.
    fn merged_move(
        &mut self,
        ci: usize,
        cv: &str,
        fv: &str,
        site: &str,
        bodies: &[BodyId],
        m: &Placed,
    ) {
        let bl = self.bodies_list(ci, bodies);
        let mut shift = m.clone();
        let mut var = fv.to_string();
        if m.turns() || m.rigid().is_some() {
            let r = Rigid {
                r: m.r,
                t: [m.t[0].c, m.t[1].c, m.t[2].c],
            };
            self.line(&format!(
                "const {fv} = moveM({cv}, {bl}, {});",
                rigid_ts(&r)
            ));
            for s in &mut shift.t {
                s.c = 0.0;
            }
            var.push('t');
        }
        if m.rigid().is_some() {
            return;
        }
        let e: Vec<String> = shift
            .t
            .iter()
            .map(|s| match self.sum(site, s) {
                e if e.is_empty() => js("0 mm"),
                e => js(&e),
            })
            .collect();
        self.line(&format!(
            "const {var} = translate({cv}, {bl}, {});",
            e.join(", ")
        ));
    }

    /// A constant `box` / `cylinder` built at its final pose `m` (vertical, [`super::fold`]):
    /// its footprint drawn where it ends up and extruded up from its final bottom.
    fn placed_primitive(
        &mut self,
        ci: usize,
        cv: &str,
        shape: &Primitive,
        body: BodyId,
        m: &super::fold::Rigid,
    ) {
        let name = js(&self.body_name(ci, body));
        let (foot, circ, lo, hi) = match *shape {
            Primitive::Box { x, y, z } => {
                let (x, y, z) = (self.val(x), self.val(y), self.val(z));
                let corners = [[0.0, 0.0], [x, 0.0], [x, y], [0.0, y]];
                let bottom: Vec<Vec3> =
                    corners.iter().map(|c| m.apply([c[0], c[1], 0.0])).collect();
                let top = m.apply([0.0, 0.0, z]);
                let uv: Vec<f64> = bottom.iter().flat_map(|p| [p[0], p[1]]).collect();
                (
                    nums(&uv),
                    "null".to_string(),
                    bottom[0][2].min(top[2]),
                    bottom[0][2].max(top[2]),
                )
            }
            Primitive::Cylinder { diameter, height } => {
                let (d, h) = (self.val(diameter), self.val(height));
                let (b, t) = (m.apply([0.0; 3]), m.apply([0.0, 0.0, h]));
                (
                    "null".to_string(),
                    nums(&[b[0], b[1], d]),
                    b[2].min(t[2]),
                    b[2].max(t[2]),
                )
            }
            _ => return,
        };
        self.line(&format!(
            "b{ci}_{} = prismAt({cv}, {name}, {foot}, {circ}, {}, {});",
            body.0,
            number(lo),
            number(hi - lo)
        ));
    }

    fn exact_body(
        &mut self,
        ci: usize,
        cv: &str,
        site: &str,
        body: BodyId,
        desc: &datum_core::geom::BrepDesc,
        construct: Construct,
    ) -> Option<String> {
        // The frozen body's name doubles as its function's identifier
        // (`datumFrozen_<name>`): an identifier, unique in the script.
        let base: String = self
            .body_name(ci, body)
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '_' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let mut name = if base.is_empty() {
            "frozen".to_string()
        } else {
            base
        };
        let stem = name.clone();
        let mut k = 2;
        while self.frozen_names.contains(&name) {
            name = format!("{stem}_{k}");
            k += 1;
        }
        if self.check_only {
            if let Err(e) = super::brep::checked_data(desc, &name) {
                self.unsupported(site, construct, &e.to_string());
                return None;
            }
            self.frozen_names.push(name.clone());
            self.frozen_at.take();
            return Some(name);
        }
        let data = match super::brep::checked_data(desc, &name) {
            Ok(d) => d,
            Err(e) => {
                self.unsupported(site, construct, &e.to_string());
                return None;
            }
        };
        let packed = super::brep::pack(&data);
        // Equal data is carried once (`D_<key>()`): a part's identical threaded holes share it.
        let key = super::brep::data_key(&packed);
        if !self.data_keys.contains(&key) {
            self.data_keys.push(key.clone());
            match (&self.library, self.data_mode) {
                (Some(lib), _) => self
                    .frozen_fns
                    .push(super::brep::data_fn_library(&key, lib)),
                (None, None) => self
                    .frozen_fns
                    .push(super::brep::data_fn_inline(&key, &packed)),
                (None, Some(max)) => {
                    let (f, slices) = super::brep::data_fn_reader(&key, &packed, max);
                    self.frozen_fns.push(f);
                    self.frozen_data.push((key.clone(), slices));
                }
            }
        }
        self.frozen_names.push(name.clone());
        self.frozen_fns
            .push(super::brep::body_fn(desc, &name, &key));
        let at = self.frozen_at.take();
        let mut numbers = data;
        numbers.extend(at.iter().flat_map(rigid_numbers));
        self.frozen.push(numbers);
        match at {
            Some(m) => self.line(&format!(
                "b{ci}_{} = [datumFrozen_{name}({cv}, {})];",
                body.0,
                rigid_ts(&m)
            )),
            None => self.line(&format!("b{ci}_{} = [datumFrozen_{name}({cv})];", body.0)),
        }
        Some(name)
    }

    #[allow(clippy::too_many_arguments)]
    fn primitive(
        &mut self,
        ci: usize,
        cv: &str,
        fi: usize,
        site: &str,
        name: &str,
        shape: &Primitive,
        body: BodyId,
    ) {
        let fv = format!("f{ci}_{fi}");
        let sv = format!("s{ci}_{fi}");
        let bn = js(&self.body_name(ci, body));
        let new = "0";
        let sk = js(&format!("{name} sketch"));
        let half = |s: &str| format!("({s}) / 2");
        match *shape {
            Primitive::Box { x, y, z } => {
                let (xe, ye, ze) = (self.ex(site, x), self.ex(site, y), self.ex(site, z));
                self.line(&format!("const {sv} = frame({cv}, {cv}.xYConstructionPlane, {sk}, [0, 0, 0], [1, 0, 0], [0, 1, 0]);"));
                let l = format!(
                    "rect({sv}, 0, 0, {}, {}, '', '', {}, {});",
                    number(self.val(x)),
                    number(self.val(y)),
                    js(&xe),
                    js(&ye)
                );
                self.line(&l);
                self.line(&format!(
                    "const {fv} = extrude({cv}, {sv}, profileOf({sv}, 1), {}, true, {new}, null);",
                    js(&ze)
                ));
            }
            Primitive::Cylinder { diameter, height } => {
                let (de, he) = (self.ex(site, diameter), self.ex(site, height));
                self.line(&format!("const {sv} = frame({cv}, {cv}.xYConstructionPlane, {sk}, [0, 0, 0], [1, 0, 0], [0, 1, 0]);"));
                self.line(&format!(
                    "circle({sv}, 0, 0, {}, '', '', {});",
                    number(self.val(diameter)),
                    js(&de)
                ));
                self.line(&format!(
                    "const {fv} = extrude({cv}, {sv}, profileOf({sv}, 1), {}, true, {new}, null);",
                    js(&he)
                ));
            }
            Primitive::Cone {
                base_diameter,
                top_diameter,
                height,
            } => {
                let (be, te, he) = (
                    self.ex(site, base_diameter),
                    self.ex(site, top_diameter),
                    self.ex(site, height),
                );
                let (b, t, h) = (
                    self.val(base_diameter),
                    self.val(top_diameter),
                    self.val(height),
                );
                self.line(&format!("const {sv} = frame({cv}, {cv}.xZConstructionPlane, {sk}, [0, 0, 0], [1, 0, 0], [0, 0, 1]);"));
                // Half-section (radius, height) revolved a full turn about Z; a constant-0
                // top is a point tip (a triangle).
                let tip = self.is_const(top_diameter) && t == 0.0;
                let (bh, th) = (half(&be), half(&te));
                let l = if tip {
                    format!(
                        "poly({sv}, [[0, 0], [{}, 0], [0, {}]], [['', ''], [{}, ''], ['', {}]]);",
                        number(b / 2.0),
                        number(h),
                        js(&bh),
                        js(&he)
                    )
                } else {
                    format!(
                        "poly({sv}, [[0, 0], [{}, 0], [{}, {}], [0, {}]], [['', ''], [{}, ''], [{}, {}], ['', {}]]);",
                        number(b / 2.0),
                        number(t / 2.0),
                        number(h),
                        number(h),
                        js(&bh),
                        js(&th),
                        js(&he),
                        js(&he)
                    )
                };
                self.line(&l);
                self.line(&format!(
                    "const {fv} = revolve({cv}, profileOf({sv}, 1), 2, '360 deg', {new}, null);"
                ));
            }
            Primitive::Sphere { diameter } => {
                let de = self.ex(site, diameter);
                self.line(&format!("const {sv} = frame({cv}, {cv}.xZConstructionPlane, {sk}, [0, 0, 0], [1, 0, 0], [0, 0, 1]);"));
                self.line(&format!(
                    "halfDisc({sv}, {}, {});",
                    number(self.val(diameter)),
                    js(&half(&de))
                ));
                self.line(&format!(
                    "const {fv} = revolve({cv}, profileOf({sv}, 1), 2, '360 deg', {new}, null);"
                ));
            }
        }
        self.line(&format!("b{ci}_{} = named(bodiesOf({fv}), {bn});", body.0));
    }

    fn hole(&mut self, ci: usize, cv: &str, fi: usize, site: &str, name: &str, h: &Hole) {
        let Some((f3, pv)) = self.plane(ci, cv, site, &h.plane) else {
            return;
        };
        let sv = format!("s{ci}_{fi}");
        let fv = format!("f{ci}_{fi}");
        self.line(&format!(
            "const {sv} = frame({cv}, {pv}, {}, {}, {}, {});",
            js(&format!("{name} point")),
            nums(&f3.o),
            nums(&f3.u),
            nums(&f3.v)
        ));
        let (ue, ve) = (self.coord(site, h.at.u), self.coord(site, h.at.v));
        let d = self.ex(site, h.diameter);
        let (kind, a, b) = match h.kind {
            HoleKind::Simple => (0, String::new(), String::new()),
            HoleKind::Counterbore { diameter, depth } => {
                (1, self.ex(site, diameter), self.ex(site, depth))
            }
            HoleKind::Countersink { diameter, angle } => {
                (2, self.ex(site, diameter), self.ex(site, angle))
            }
        };
        let depth = match h.extent {
            HoleExtent::Blind(x) => self.ex(site, x),
            HoleExtent::Through => String::new(),
        };
        let tip = match h.tip_angle {
            Some(t) => self.ex(site, t),
            None => "180 deg".to_string(),
        };
        let l = format!(
            "const {fv} = hole({cv}, {sv}, {}, {}, {}, {}, {kind}, {}, {}, {}, {}, {}, b{ci}_{});",
            number(self.val(h.at.u)),
            number(self.val(h.at.v)),
            js(&ue),
            js(&ve),
            js(&d),
            js(&a),
            js(&b),
            js(&depth),
            js(&tip),
            h.body.0
        );
        self.line(&l);
    }

    /// Emit component `ci` (its timeline, then its child occurrences) into `cv`.
    fn component_body(&mut self, ci: usize, cv: &str) {
        let model = self.model;
        let comp = &model.components[ci];
        match &comp.role {
            ComponentRole::Made => {}
            ComponentRole::LaserCut {
                kerf_mm,
                sheet_normal: [x, y, z],
            } => {
                self.line(&format!(
                    "{cv}.attributes.add('datum', 'process', 'laser_cut');"
                ));
                self.line(&format!(
                    "{cv}.attributes.add('datum', 'kerf_mm', '{kerf_mm}');"
                ));
                self.line(&format!(
                    "{cv}.attributes.add('datum', 'sheet_normal', '[{x},{y},{z}]');"
                ));
            }
            ComponentRole::Purchased { designation } => {
                self.line(&format!("{cv}.partNumber = {};", js(designation)));
                self.line(&format!(
                    "{cv}.description = {};",
                    js("purchased (not fabricated)")
                ));
                if comp.features.is_empty() {
                    self.note(format!("component {}: PURCHASED ({designation}) — an empty, marked component (no envelope geometry in the model)", comp.name));
                }
            }
            ComponentRole::DeformedElement { .. } => {
                self.line(&format!(
                    "{cv}.description = {};",
                    js("spring at its operating pose (frozen)")
                ));
            }
            ComponentRole::Reference => {
                self.line(&format!(
                    "{cv}.description = {};",
                    js("reference geometry (not fabricated)")
                ));
            }
        }
        if !comp.bodies.is_empty() {
            let decl: Vec<String> = (0..comp.bodies.len())
                .map(|b| format!("b{ci}_{b}: BRepBody[] = []"))
                .collect();
            self.line(&format!("let {};", decl.join(", ")));
        }
        self.plan = {
            let constant = |p: &Primitive| !self.varies(&primitive_exprs(p));
            self.numbers(|n| super::fold::plan(comp, n, &constant))
        };
        for (fi, f) in comp.features.iter().enumerate() {
            self.feature(ci, cv, fi, f);
        }
        self.plan = super::fold::Plan::default();
        if !comp.bodies.is_empty() {
            self.line("// datum's Z-up frame turned to Fusion's Y-up (FUSION.md §12)");
            self.line(&format!("upright({cv});"));
        }
        for (j, occ) in comp.occurrences.iter().enumerate() {
            self.occurrence(cv, (Some(ci), j), occ);
        }
    }

    /// The numeric pose of a placement: (x, y, z axes, translation).
    fn pose(&mut self, site: &str, p: &Placement) -> Option<(Vec3, Vec3, Vec3, Vec3)> {
        let t = self.v3(p.translation);
        let (x, y, z) = match p.rotation {
            Rotation::Identity => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            Rotation::AxisAngle { axis, angle } => {
                let a = self.v3(axis);
                let n = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
                if n == 0.0 {
                    self.unsupported(site, Construct::Occurrence, "a zero rotation axis");
                    return None;
                }
                let k = [a[0] / n, a[1] / n, a[2] / n];
                let ang = self.val(angle);
                (
                    rotate_vec([1.0, 0.0, 0.0], k, ang),
                    rotate_vec([0.0, 1.0, 0.0], k, ang),
                    rotate_vec([0.0, 0.0, 1.0], k, ang),
                )
            }
            Rotation::Basis { x, y, z } => (self.v3(x), self.v3(y), self.v3(z)),
        };
        let c = cross(x, y);
        let det = c[0] * z[0] + c[1] * z[1] + c[2] * z[2];
        if (det - 1.0).abs() > 1e-6 {
            self.unsupported(
                site,
                Construct::Occurrence,
                "the rotation is not a proper rigid rotation",
            );
            return None;
        }
        Some((x, y, z, t))
    }

    /// Place occurrence `occ` — `key` in [`occurrence_ids`] — in the component variable
    /// `parent`, tagged with its script id; build its component on first use.
    fn occurrence(&mut self, parent: &str, key: OccKey, occ: &Occurrence) {
        let ci = occ.component.0;
        let site = format!("occurrence {}", occ.name);
        let ids: Vec<ExprId> = placement_exprs(&occ.placement)
            .into_iter()
            .map(|(_, id, _)| id)
            .collect();
        if self.varies(&ids) && !self.model.joints.iter().any(|j| self.is_placed(j, occ)) {
            self.note(format!(
                "{site}: its pose is a fixed transform at export (no joint places it)"
            ));
        }
        let Some((x, y, z, t)) = self.pose(&site, &occ.placement) else {
            return;
        };
        // In Fusion's frame (`up`): U · [x y z | t] · Uᵀ.
        let (x, y, z, t) = (up(x), up(z), up(y).map(|v| -v), up(t));
        let m = format!("M({}, {}, {}, {})", nums(&x), nums(&y), nums(&z), nums(&t));
        let Some(&id) = self.occ_ids.get(&key) else {
            self.unsupported(&site, Construct::Occurrence, "no script id (internal)");
            return;
        };
        let ov = format!("o{id}");
        self.line(&format!("// occurrence {}", comment(&occ.name)));
        if let Some(cv) = self.comp_var.get(&ci).cloned() {
            self.line(&format!(
                "const {ov} = {parent}.occurrences.addExistingComponent({cv}, {m})!;"
            ));
            self.line(&format!("tag({ov}, {id});"));
            return;
        }
        let cv = format!("c{ci}");
        self.line(&format!(
            "const {ov} = {parent}.occurrences.addNewComponent({m})!;"
        ));
        self.line(&format!("tag({ov}, {id});"));
        self.line(&format!("const {cv} = {ov}.component;"));
        self.line(&format!(
            "{cv}.name = {};",
            js(&self.model.components[ci].name)
        ));
        self.comp_var.insert(ci, cv.clone());
        self.component_body(ci, &cv);
    }
}

impl Writer<'_> {
    /// Whether joint `j` places occurrence `occ` (by identity of the occurrence record).
    fn is_placed(&self, j: &Joint, occ: &Occurrence) -> bool {
        self.model
            .occurrence(&j.placed)
            .is_some_and(|o| std::ptr::eq(o, occ))
    }

    /// Every occurrence path's NATIVE variable: `o<id>`, the script id ([`occurrence_ids`])
    /// of the occurrence record the path ends in (an occurrence inside a component is placed
    /// once, in that component; each path reaches it through its own parents' proxies).
    fn occurrence_vars(&self) -> BTreeMap<Vec<usize>, String> {
        let mut out = BTreeMap::new();
        for (path, _, _) in walk_occurrences(self.model, MAX_OCCURRENCES) {
            let key: Option<OccKey> = match path.0.split_last() {
                Some((&last, [])) => Some((None, last)),
                Some((&last, up)) => self
                    .model
                    .occurrence(&OccPath(up.to_vec()))
                    .map(|o| (Some(o.component.0), last)),
                None => None,
            };
            if let Some(id) = key.and_then(|k| self.occ_ids.get(&k)) {
                out.insert(path.0.clone(), format!("o{id}"));
            }
        }
        out
    }

    /// The root-context occurrence of `path` (a top-level occurrence itself; a nested one
    /// as its proxy through its parents, `createForAssemblyContext`), declared once.
    fn proxy(
        &mut self,
        path: &[usize],
        vars: &BTreeMap<Vec<usize>, String>,
        proxies: &mut BTreeMap<Vec<usize>, String>,
    ) -> Option<String> {
        if let Some(p) = proxies.get(path) {
            return Some(p.clone());
        }
        let own = vars.get(path)?.clone();
        let expr = match path.split_last() {
            Some((_, up)) if !up.is_empty() => {
                let parent = self.proxy(up, vars, proxies)?;
                let q = format!(
                    "{}{}",
                    if proxies.contains_key(&Vec::new()) {
                        "r"
                    } else {
                        "q"
                    },
                    proxies.len()
                );
                self.line(&format!(
                    "const {q} = {own}.createForAssemblyContext({parent});"
                ));
                q
            }
            _ => own,
        };
        proxies.insert(path.to_vec(), expr.clone());
        Some(expr)
    }

    /// The coordinates of the point `origin` (mm expressions) along each of the unit `axes`
    /// (numbers): expression templates, `0 mm` where every term is structurally zero.
    fn axis_offsets(&mut self, site: &str, origin: V3, axes: [Vec3; 3]) -> [String; 3] {
        let model = self.model;
        axis_offsets_with(model, origin, axes, &mut |k, id| {
            self.ex(&format!("{site}.offset[{k}]"), id)
        })
    }

    /// The joint origin of `frame` in component `ci` (declared once per distinct frame): at
    /// the component origin, turned onto the frame's axes (fixed at export) and moved by the
    /// origin's coordinates IN those axes (expressions — FUSION.md §6.1).
    fn joint_origin(
        &mut self,
        site: &str,
        ci: usize,
        frame: &MateFrame,
        origins: &mut BTreeMap<(usize, [ExprId; 9]), String>,
    ) -> Option<String> {
        let key = (
            ci,
            [
                frame.origin[0],
                frame.origin[1],
                frame.origin[2],
                frame.z[0],
                frame.z[1],
                frame.z[2],
                frame.x[0],
                frame.x[1],
                frame.x[2],
            ],
        );
        if let Some(v) = origins.get(&key) {
            return Some(v.clone());
        }
        let cv = self.comp_var.get(&ci)?.clone();
        let unit = |v: Vec3| {
            let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            if n > 1e-12 {
                Some([v[0] / n, v[1] / n, v[2] / n])
            } else {
                None
            }
        };
        let (Some(z), Some(x)) = (unit(self.v3(frame.z)), unit(self.v3(frame.x))) else {
            self.unsupported(site, Construct::Joint, "a mate frame with a zero axis");
            return None;
        };
        let axes: Vec<ExprId> = frame.z.iter().chain(frame.x.iter()).copied().collect();
        if self.varies(&axes) {
            self.note(format!(
                "{site}: the joint frame's orientation is fixed at export (its axes depend on parameters)"
            ));
        }
        let y = cross(z, x);
        // The axes the joint origin turns onto, in Fusion's frame (`up`; the offsets along
        // them — dot products — are the same in either frame).
        let (zf, xf) = (up(z), up(x));
        // Fusion's frame: z along an axis entity (flipped when negative), x along another,
        // then turned by `angle` about z (FUSION.md §6.1, `15-joint-origins.ts`).
        let axis_of = |v: Vec3| -> Option<(usize, f64)> {
            (0..3).find_map(|i| ((v[i].abs() - 1.0).abs() < 1e-12).then_some((i, v[i].signum())))
        };
        let base = [
            "xConstructionAxis",
            "yConstructionAxis",
            "zConstructionAxis",
        ];
        let (z_ent, flip) = match axis_of(zf) {
            Some((2, s)) => (String::new(), s < 0.0),
            Some((i, s)) => (format!("{cv}.{}", base[i]), s < 0.0),
            None => (format!("AXL({cv}, {})", nums(&zf)), false),
        };
        let (x_ent, turn) = match axis_of(xf) {
            Some((0, s)) if z_ent.is_empty() => (String::new(), s < 0.0),
            Some((i, s)) => (format!("{cv}.{}", base[i]), s < 0.0),
            None => (format!("AXL({cv}, {})", nums(&xf)), false),
        };
        // The offsets: the origin's coordinates along the frame's own x, y, z.
        let off = self.axis_offsets(site, frame.origin, [x, y, z]);
        let v = format!("jo{}", origins.len());
        self.line(&format!(
            "const {v} = JO({cv}, {}, {}, {}, {}, {}, {}, {});",
            js(&off[0]),
            js(&off[1]),
            js(&off[2]),
            if z_ent.is_empty() {
                "null".to_string()
            } else {
                z_ent
            },
            if x_ent.is_empty() {
                "null".to_string()
            } else {
                x_ent
            },
            flip,
            turn
        ));
        origins.insert(key, v.clone());
        Some(v)
    }

    /// Every joint of the model (docs/targets/JOINTS.md): the joint origins, the joints in
    /// the root's context between the occurrences' proxies, their motions and limits; every
    /// occurrence no joint places is grounded at its pose.
    fn joints(&mut self) {
        let model = self.model;
        if model.joints.is_empty() {
            return;
        }
        self.line(
            "// ---- joints (each datum connector that places a part; docs/targets/JOINTS.md)",
        );
        self.line("function AXL(c: Component, d: number[]) { const sk = c.sketches.add(c.xYConstructionPlane); const l = sk.sketchCurves.sketchLines.addByTwoPoints(P(0, 0, 0), P(10 * d[0], 10 * d[1], 10 * d[2])); l.isConstruction = true; return l; }");
        self.line("function JO(c: Component, ox: string, oy: string, oz: string, z: any, x: any, flip: boolean, turn: boolean) { const i = c.jointOrigins.createInput(adsk.fusion.JointGeometry.createByPoint(c.originConstructionPoint)!); if (z) i.zAxisEntity = z; if (x) i.xAxisEntity = x; if (flip) i.isFlipped = true; if (turn) i.angle = adsk.core.ValueInput.createByString('180 deg'); i.offsetX = V(ox, 'mm'); i.offsetY = V(oy, 'mm'); i.offsetZ = V(oz, 'mm'); return c.jointOrigins.add(i)!; }");
        let vars = self.occurrence_vars();
        let mut proxies: BTreeMap<Vec<usize>, String> = BTreeMap::new();
        let mut origins: BTreeMap<(usize, [ExprId; 9]), String> = BTreeMap::new();
        let placed: std::collections::BTreeSet<Vec<usize>> =
            model.joints.iter().map(|j| j.placed.0.clone()).collect();
        // Ground every occurrence no joint places (the ground member, the sub-assemblies).
        for (path, name, _) in walk_occurrences(model, MAX_OCCURRENCES) {
            if placed.contains(&path.0) {
                continue;
            }
            match self.proxy(&path.0, &vars, &mut proxies) {
                Some(p) => self.line(&format!("{p}.isGrounded = true; // {}", comment(&name))),
                None => self.unsupported(
                    &format!("occurrence {name}"),
                    Construct::Joint,
                    "an occurrence of a shared sub-assembly cannot be grounded",
                ),
            }
        }
        // The placing joints, then the loop joints (Fusion closes the loops, JOINTS.md §6).
        for (k, j) in model.joints.iter().chain(&model.loop_joints).enumerate() {
            let site = format!("joint[{k}] {}", j.name);
            let (Some(ob), Some(op)) = (model.occurrence(&j.base), model.occurrence(&j.placed))
            else {
                self.unsupported(&site, Construct::Joint, "names no occurrence");
                continue;
            };
            let (cb, cp) = (ob.component.0, op.component.0);
            let (Some(pb), Some(pp)) = (
                self.proxy(&j.base.0, &vars, &mut proxies),
                self.proxy(&j.placed.0, &vars, &mut proxies),
            ) else {
                self.unsupported(
                    &site,
                    Construct::Joint,
                    "an occurrence of a shared sub-assembly",
                );
                continue;
            };
            // A joint about another axis than z holds its fixed twist in the base frame (a
            // Fusion joint's angle / offset turn about / move along z).
            let axis = j.kind.axis();
            let (ang, off) = (self.val(j.angle), self.val(j.offset));
            if axis != Axis::Z && (ang != 0.0 || off != 0.0) {
                self.unsupported(
                    &site,
                    Construct::Joint,
                    "a twist about an axis other than the frames' z (the lowering folds it into the base frame)",
                );
                continue;
            }
            self.line(&format!(
                "// joint {} ({}): {}",
                comment(&j.name),
                j.kind.name(),
                comment(&j.note)
            ));
            let Some(jb) = self.joint_origin(&site, cb, &j.frame_base, &mut origins) else {
                continue;
            };
            let Some(jp) = self.joint_origin(&site, cp, &j.frame_placed, &mut origins) else {
                continue;
            };
            let iv = format!("ji{k}");
            self.line(&format!(
                "const {iv} = root.joints.createInput({jp}.createForAssemblyContext({pp}), {jb}.createForAssemblyContext({pb}));"
            ));
            let dir = |a: Axis| match a {
                Axis::X => "adsk.fusion.JointDirections.XAxisJointDirection",
                Axis::Y => "adsk.fusion.JointDirections.YAxisJointDirection",
                Axis::Z => "adsk.fusion.JointDirections.ZAxisJointDirection",
            };
            let motion = match j.kind {
                JointKind::Rigid => "setAsRigidJointMotion()".to_string(),
                JointKind::Revolute { axis } => format!("setAsRevoluteJointMotion({})", dir(axis)),
                JointKind::Slider { axis } => format!("setAsSliderJointMotion({})", dir(axis)),
                JointKind::Cylindrical { axis } => {
                    format!("setAsCylindricalJointMotion({})", dir(axis))
                }
                JointKind::Planar { normal } => format!("setAsPlanarJointMotion({})", dir(normal)),
                JointKind::Ball => {
                    format!("setAsBallJointMotion({}, {})", dir(Axis::Z), dir(Axis::X))
                }
            };
            self.line(&format!("{iv}.{motion};"));
            // The twist at the exported pose: Fusion's joint angle about z, offset along z
            // (expressions; a free coordinate's value — Fusion's motion value resets on
            // recompute, the alignment does not).
            if !(self.is_const(j.angle) && ang == 0.0) {
                let t = self.ex(&format!("{site}.angle"), j.angle);
                self.line(&format!("{iv}.angle = V({}, 'deg');", js(&t)));
            }
            if !(self.is_const(j.offset) && off == 0.0) {
                let t = self.ex(&format!("{site}.offset"), j.offset);
                self.line(&format!("{iv}.offset = V({}, 'mm');", js(&t)));
            }
            let jv = format!("j{k}");
            self.line(&format!("const {jv} = root.joints.add({iv})!;"));
            self.line(&format!("{jv}.name = {};", js(&j.name)));
            if let Some(l) = j.limits {
                // Fusion's motion is 0 at the exported pose: the range relative to it.
                let (lo, hi) = (self.val(l.lo), self.val(l.hi));
                // The turn at the pose taken inside the range (its principal angle may be
                // a whole turn off: 250° … 290° at 270° is −20° … 20°).
                let (limits, at, scale) = match j.kind {
                    JointKind::Revolute { .. } => ("rotationLimits", turn_within(ang, lo, hi), 1.0),
                    _ => ("slideLimits", off, 0.1),
                };
                if !self.is_const(l.lo) || !self.is_const(l.hi) {
                    self.note(format!("{site}: its limits are fixed at export"));
                }
                self.line(&format!(
                    "{{ const L = ({jv}.jointMotion as any).{limits}; L.isMinimumValueEnabled = true; L.minimumValue = {}; L.isMaximumValueEnabled = true; L.maximumValue = {}; }}",
                    number((lo - at) * scale),
                    number((hi - at) * scale)
                ));
            }
        }
    }

    /// After the recompute: every occurrence's pose (root context) against the pose the
    /// model computes at the export values — a joint that lands elsewhere fails loudly.
    fn pose_checks(&mut self) {
        let model = self.model;
        if model.joints.is_empty() {
            return;
        }
        let ev = model.evaluate(&model.default_point());
        if !ev.issues.is_empty() {
            self.unsupported("joints", Construct::Joint, "the poses do not evaluate");
            return;
        }
        self.line("// ---- every occurrence where the model puts it (rows of [R | t], mm): positions to 1e-4 mm, rotation entries to 1e-6 (0.1 µm at 100 mm)");
        self.line(POSE_CHECK);
        let vars = self.occurrence_vars();
        let mut proxies: BTreeMap<Vec<usize>, String> = BTreeMap::new();
        // (the empty path marks this table: its proxies are `r…`, not the joints' `q…`)
        proxies.insert(Vec::new(), String::new());
        for p in &ev.poses {
            let Some(q) = self.proxy(&p.path.0, &vars, &mut proxies) else {
                continue;
            };
            self.line(&format!(
                "POSE({q}, {}, {});",
                pose_matrix(&p.pose),
                js(&p.name)
            ));
        }
    }
}

const POSE_CHECK: &str = "function POSE(o: Occurrence, e: number[], name: string) { const a = o.transform2.asArray(); for (let i = 0; i < 12; i++) { const v = (i % 4 === 3) ? a[i] * 10 : a[i]; if (Math.abs(v - e[i]) > ((i % 4 === 3) ? 1e-4 : 1e-6)) throw new Error('occurrence ' + name + ' is not at its datum pose: ' + JSON.stringify(a)); } }";

/// A datum pose as the 12 row-major `[R | t]` entries an occurrence has in Fusion's frame
/// ([`up_rot`], [`up`]).
fn pose_matrix(t: &datum_core::assembly::Transform) -> String {
    let (rot, trans) = (up_rot(t.rot), up(t.trans));
    let e: Vec<f64> = (0..3)
        .flat_map(|r| [rot[r][0], rot[r][1], rot[r][2], trans[r]])
        .map(|v| if v.abs() < 1e-12 { 0.0 } else { v })
        .collect();
    nums(&e)
}

impl Writer<'_> {
    /// After the recompute: every built component against datum's own build of it
    /// ([`PartExpect`], in Fusion's frame) — `checkPart` throws naming the part, the values
    /// and its bodies when they differ (FUSION.md §12). `CHECKS` holds what each measured.
    fn part_checks(&mut self) {
        let model = self.model;
        self.line("// ---- every part against datum's own build of it (FUSION.md §12)");
        self.line("const CHECKS: any[] = [];");
        for (ci, comp) in model.components.iter().enumerate() {
            let Some(cv) = self.comp_var.get(&ci).cloned() else {
                continue;
            };
            match &comp.expect {
                Some(e) => {
                    let row = expect_row(e);
                    self.line(&format!(
                        "CHECKS.push({}({}, {cv}, {row}));",
                        check_call(&row),
                        js(&comp.name)
                    ));
                }
                None if !comp.features.is_empty() => self.note(format!(
                    "component {}: NOT checked against datum's geometry (the export has no \
                     measurement of it)",
                    comp.name
                )),
                None => {}
            }
        }
    }
}

/// An occurrence's place in the model: the component holding it (`None`: the model's own
/// top-level list) and its index there.
type OccKey = (Option<usize>, usize);

/// The script id of every occurrence the script places, by [`OccKey`].
type OccIds = BTreeMap<OccKey, usize>;

/// The script ids, numbered in the order the script places the occurrences: the top level
/// (the root's, or — `flatten` — the component built in the root's own list), a component's
/// own occurrences right after it is first built (its first occurrence). The writer names
/// each `o<id>` and tags it with the id; the report's member table finds it by the tag.
/// The joint-origin offsets along the frame's `axes` of a frame origin `origin` (expression
/// templates; `ex` prints one coordinate, `k` the axis): `Writer::axis_offsets`.
fn axis_offsets_with(
    model: &ParamModel,
    origin: V3,
    axes: [Vec3; 3],
    ex: &mut dyn FnMut(usize, ExprId) -> String,
) -> [String; 3] {
    let is_const =
        |id: ExprId| matches!(model.arena.get(id).map(|n| &n.node), Some(Node::Const(_)));
    let val = |id: ExprId| model.default_value(id).map(|q| q.value).unwrap_or(0.0);
    let mut off: [String; 3] = Default::default();
    for (k, axis) in axes.into_iter().enumerate() {
        let mut terms: Vec<String> = Vec::new();
        for (i, &c) in axis.iter().enumerate() {
            let c = if c.abs() < 1e-15 { 0.0 } else { c };
            if c == 0.0 || (is_const(origin[i]) && val(origin[i]) == 0.0) {
                continue;
            }
            let e = ex(k, origin[i]);
            terms.push(if c == 1.0 {
                format!("({e})")
            } else if c == -1.0 {
                format!("-({e})")
            } else {
                format!("{} * ({e})", super::expr::number(c))
            });
        }
        off[k] = if terms.is_empty() {
            "0 mm".to_string()
        } else {
            terms.join(" + ")
        };
    }
    off
}

/// The `jointOrigins` rows of component `ci` exactly as its part script writes them (the
/// offsets as expressions): what the in-place EDIT re-points the joint origins with
/// (`sync::part_edit_script`). `None` when an offset cannot be printed.
pub(crate) fn joint_origin_rows(model: &ParamModel, ci: usize) -> Option<Vec<String>> {
    let printer = Printer::new(model);
    let sites = super::documents::joint_sites(model);
    let mut ok = true;
    let rows = super::documents::site_rows(&sites, ci, |s, axes| {
        axis_offsets_with(model, s.origin, axes, &mut |_, id| {
            printer.print(id, model.params.len()).unwrap_or_else(|_| {
                ok = false;
                "0".to_string()
            })
        })
    });
    ok.then_some(rows)
}

fn occurrence_ids(model: &ParamModel, flatten: Option<usize>) -> OccIds {
    let mut ids = OccIds::new();
    let mut built = vec![false; model.components.len()];
    let mut next = 0usize;
    let (top_parent, top): (Option<usize>, &[Occurrence]) = match flatten {
        Some(ci) => {
            if let Some(b) = built.get_mut(ci) {
                *b = true;
            }
            (
                Some(ci),
                model
                    .components
                    .get(ci)
                    .map(|c| c.occurrences.as_slice())
                    .unwrap_or(&[]),
            )
        }
        None => (None, &model.occurrences),
    };
    // Depth-first in placement order (an explicit stack of (parent, list, next index)).
    let mut stack: Vec<(Option<usize>, &[Occurrence], usize)> = vec![(top_parent, top, 0)];
    while let Some((parent, list, j)) = stack.pop() {
        let Some(occ) = list.get(j) else { continue };
        stack.push((parent, list, j + 1));
        ids.insert((parent, j), next);
        next += 1;
        let ci = occ.component.0;
        if let Some(b) = built.get_mut(ci).filter(|b| !**b) {
            *b = true;
            if let Some(c) = model.components.get(ci) {
                stack.push((Some(ci), c.occurrences.as_slice(), 0));
            }
        }
    }
    ids
}

/// The member table the report walks: (`/`-joined member name, the path of script ids from
/// the root — [`occurrence_ids`], what the prelude's `occAt` matches the occurrences' tags
/// against, never Fusion's listing order).
fn members(model: &ParamModel, flatten: Option<usize>) -> Vec<(String, Vec<usize>)> {
    // A single component in the root: its child occurrences are the root's.
    let top: &[Occurrence] = match flatten {
        Some(ci) => model
            .components
            .get(ci)
            .map(|c| c.occurrences.as_slice())
            .unwrap_or(&[]),
        None => &model.occurrences,
    };
    let ids = occurrence_ids(model, flatten);
    walk_occurrences_from(model, top, MAX_OCCURRENCES)
        .into_iter()
        .map(|(p, n, _)| {
            let mut parent = flatten;
            let mut path = Vec::with_capacity(p.0.len());
            for &j in &p.0 {
                path.push(ids.get(&(parent, j)).copied().unwrap_or(usize::MAX));
                let list: &[Occurrence] = match parent {
                    Some(ci) => model
                        .components
                        .get(ci)
                        .map(|c| c.occurrences.as_slice())
                        .unwrap_or(&[]),
                    None => &model.occurrences,
                };
                parent = list.get(j).map(|o| o.component.0);
            }
            (n, path)
        })
        .collect()
}

fn members_ts(members: &[(String, Vec<usize>)]) -> String {
    let rows: Vec<String> = members
        .iter()
        .map(|(n, p)| {
            let idx: Vec<String> = p.iter().map(|i| i.to_string()).collect();
            format!("[{}, [{}]]", js(n), idx.join(", "))
        })
        .collect();
    format!(
        "const MEMBERS: [string, number[]][] = [{}];",
        rows.join(", ")
    )
}

/// Which component the script builds directly in the root, if any: the scoped one, or a
/// lone unplaced part.
fn root_component(model: &ParamModel, scope: &Scope) -> Result<Option<usize>, EmitError> {
    match scope {
        Scope::Component(id) => {
            if model.components.get(id.0).is_none() {
                return Err(EmitError::Options(format!("no component #{}", id.0)));
            }
            Ok(Some(id.0))
        }
        Scope::Assembly => {
            if let [occ] = model.occurrences.as_slice() {
                let lone = model.connectors.is_empty()
                    && model
                        .components
                        .get(occ.component.0)
                        .is_some_and(|c| c.occurrences.is_empty())
                    && occ.placement.rotation == Rotation::Identity
                    && occ.placement.translation.iter().all(|id| {
                        matches!(model.arena.get(*id).map(|n| &n.node), Some(Node::Const(q)) if q.value == 0.0)
                    });
                if lone {
                    return Ok(Some(occ.component.0));
                }
            }
            Ok(None)
        }
    }
}

/// The model's GUARDS as Fusion-evaluable rows (datum's `require` / `ensure` / `if`
/// decisions and parameter relations: each must decide as it did at export, else the model
/// no longer describes the datum design): `[lhs, op, rhs, unit, factor, floor, outcome,
/// note]` — both sides as expression templates naming the LIVE Fusion parameters the
/// geometry names (a derived one as itself, `{dd}`, so a direct edit of it in Fusion is
/// checked too; a structural one is its literal), evaluated by
/// `unitsManager.evaluateExpression(…, unit)` and divided by `factor` (Fusion's internal
/// value → datum's). Two sides within datum's tolerance band (`1e-6 · max(|a|, |b|,
/// floor)`, `floor < 0`: absolute — a count on EITHER side, `quantity_approx_eq`'s rule)
/// are a tie: `==` / `===` hold, an order keeps the recorded `outcome` (Fusion's centimetre
/// floats cannot decide a tie as datum's millimetres did). A guard that reads no parameter
/// Fusion can move (only constants or structural ones) is left out: it cannot change.
/// Second: every guard that CANNOT be checked in Fusion (no Fusion unit for its dimension,
/// an expression it cannot print), as `note (why)` with the guard's source span.
fn guard_table(
    model: &ParamModel,
    component: Option<usize>,
) -> (Vec<String>, Vec<(String, Option<Span>)>) {
    let printer = Printer::new(model);
    let all = model.params.len();
    let mut rows = Vec::new();
    let mut unchecked = Vec::new();
    for g in &model.guards {
        let mut reads = model.arena.reads(g.cond.lhs);
        reads.extend(model.arena.reads(g.cond.rhs));
        let moving = reads
            .iter()
            .any(|n| model.param(n).is_some_and(|p| !p.structural));
        if !moving {
            continue;
        }
        let Some(dim) = model.default_value(g.cond.lhs).map(|q| q.dim) else {
            unchecked.push((format!("`{}` (its value is unknown)", g.note), g.span));
            continue;
        };
        let Some((unit, factor)) = param_unit(dim) else {
            unchecked.push((
                format!("`{}` (no Fusion unit for a {})", g.note, dim.type_name()),
                g.span,
            ));
            continue;
        };
        let (l, r) = match (
            printer.print(g.cond.lhs, all),
            printer.print(g.cond.rhs, all),
        ) {
            (Ok(l), Ok(r)) => (l, r),
            (Err(e), _) | (_, Err(e)) => {
                unchecked.push((format!("`{}` ({})", g.note, e.message()), g.span));
                continue;
            }
        };
        let rhs_dim = model.default_value(g.cond.rhs).map(|q| q.dim);
        let floor = if dim == Dimension::Count || rhs_dim == Some(Dimension::Count) {
            -1.0
        } else if dim.has_human_scale_unit() {
            1.0
        } else {
            0.0
        };
        rows.push(format!(
            "[{}, {}, {}, {}, {}, {}, {}, {}]",
            js(&l),
            js(g.cond.op.symbol()),
            js(&r),
            js(unit),
            number(factor),
            number(floor),
            g.outcome,
            js(&g.note)
        ));
    }
    // A Fusion ellipse has a fixed major-axis direction. Changing the longer
    // diameter, including moving into or out of a circle, needs a re-export.
    for (ci, comp) in model.components.iter().enumerate() {
        if component.is_some_and(|selected| ci != selected) {
            continue;
        }
        // Check a sheet driver once even if this component has several patches using it.
        // Parameter names, including editable derived names, resolve through the same
        // OLD+NEW substitution as datum's ordinary guards, before the first assignment.
        let mut seen = std::collections::BTreeSet::new();
        for f in &comp.features {
            let FeatureKind::SurfacePatch { fixed_drivers, .. } = &f.kind else {
                continue;
            };
            for driver in fixed_drivers {
                if !seen.insert(driver) {
                    continue;
                }
                let Some(p) = model.param(driver) else {
                    continue;
                };
                let note = format!(
                    "{}/{}: changing {driver} requires re-export of its fixed NURBS sheet",
                    comp.name, f.name
                );
                // Fusion computes in cm/radians. Allow conversion roundoff, while
                // comparing far more tightly than a geometric require/ensure.
                let roundoff =
                    Quantity::new(64. * f64::EPSILON * p.default.value.abs().max(1.), p.dim);
                match (literal(p.default), literal(roundoff)) {
                    (Ok((value, _)), Ok((tol, _))) => rows.push(format!(
                        "[{}, '==', '1', '', 1, 0, true, {}]",
                        js(&format!(
                            "if(abs(({{{driver}}}) - ({value})) <= ({tol}); 1; 0)"
                        )),
                        js(&note)
                    )),
                    (Err(e), _) | (_, Err(e)) => {
                        unchecked.push((format!("{note} ({})", e.message()), None))
                    }
                }
            }
        }
        let curves = comp.features.iter().filter_map(|f| match &f.kind {
            FeatureKind::Sketch(sk) => Some((f.name.as_str(), &sk.curves)),
            _ => None,
        });
        for (name, sketch_curves) in curves {
            for curve in sketch_curves {
                let Curve::Ellipse { width, height, .. } = curve else {
                    continue;
                };
                if width == height {
                    continue;
                }
                let mut reads = model.arena.reads(*width);
                reads.extend(model.arena.reads(*height));
                if !reads
                    .iter()
                    .any(|n| model.param(n).is_some_and(|p| !p.structural))
                {
                    continue;
                }
                let note = format!(
                    "{}/{name} ellipse major axis must remain as exported",
                    comp.name
                );
                match (printer.print(*width, all), printer.print(*height, all)) {
                    (Ok(w), Ok(h)) => {
                        let Some((x, y)) = model
                            .default_value(*width)
                            .zip(model.default_value(*height))
                        else {
                            unchecked.push((format!("{note} (unknown diameter)"), None));
                            continue;
                        };
                        let op = match x.value.total_cmp(&y.value) {
                            std::cmp::Ordering::Less => "<",
                            std::cmp::Ordering::Equal => "==",
                            std::cmp::Ordering::Greater => ">",
                        };
                        // Evaluate to an integer, so the guard machinery's length
                        // tolerance cannot mask a change of axis or a switch to a circle.
                        rows.push(format!(
                            "[{}, '==', '1', '', 1, 0, true, {}]",
                            js(&format!("if(({w}) {op} ({h}); 1; 0)")),
                            js(&note)
                        ));
                    }
                    (Err(e), _) | (_, Err(e)) => {
                        unchecked.push((format!("{note} ({})", e.message()), None));
                    }
                }
            }
        }
    }
    (rows, unchecked)
}

fn guard_check(model: &ParamModel) -> &'static str {
    if model
        .guards
        .iter()
        .any(|g| g.cond.op == CmpOp::Exact && !g.structural)
    {
        "checkPinnedGuards"
    } else {
        "checkGuards"
    }
}

/// The guards of `model` a Fusion script cannot check (see [`guard_table`]): `note (why)`
/// each with the guard's source span (`None`: a hand-built model) — the export warns about
/// them (`W0922`) and `--strict` refuses them.
pub fn unchecked_guards(model: &ParamModel) -> Vec<(String, Option<Span>)> {
    guard_table(model, None).1
}

/// The `GUARDS` table line of a script (inside `run()`), if the model has a checkable guard.
fn guards_ts(rows: &[String]) -> Option<String> {
    (!rows.is_empty()).then(|| format!("const GUARDS: any[][] = [{}];", rows.join(", ")))
}

/// FNV-1a over everything written to it (a content hash without a dependency).
struct Fnv(u64);

impl std::fmt::Write for Fnv {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        for b in s.bytes() {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
        }
        Ok(())
    }
}

/// The IDENTITY of an export: the file stem, the export's scope (the whole assembly, or
/// the ONE component a `--part` export resolved to, by its unsanitized name and index — two
/// `--part` names that sanitize to the same stem never share it) and a content hash of the
/// model and that scope (its every parameter, guard, component, feature, occurrence and
/// joint, the same bytes for the same model — the arena's `Debug` prints its nodes only,
/// never the hash-cons index). The build script stores it on the design (`attributes`
/// `datum` / `export`); the parameters script refuses a design that does not carry it —
/// another export, or another document — and a split build script refuses data scripts
/// that do not carry it.
pub fn export_identity(model: &ParamModel, stem: &str, scope: &Scope) -> String {
    identity_from(model, stem, scope, format_args!("{model:?}"))
}

fn identity_from(
    model: &ParamModel,
    stem: &str,
    scope: &Scope,
    content: std::fmt::Arguments<'_>,
) -> String {
    let what = match scope {
        Scope::Assembly => "assembly".to_string(),
        Scope::Component(id) => format!(
            "component #{} {}",
            id.0,
            model.components.get(id.0).map_or("?", |c| c.name.as_str())
        ),
    };
    let mut h = Fnv(0xcbf2_9ce4_8422_2325);
    let _ = write!(h, "{what}\n{content}");
    format!("{stem} ({what}) {:016x}", h.0)
}

/// The marker line of a split main script's header that [`emit_calls`] replaces by the
/// data scripts' exact names, in run order.
const DATA_SCRIPTS_MARK: &str = "//@datum-data-scripts@\n";

/// The placeholder of a split main script's `checkData` call that [`emit_calls`] replaces
/// by the number of data scripts.
const DATA_COUNT_MARK: &str = "/*@datum-data-count@*/";

const HEADER: &str =
    "// Generated by datum-param (Fusion 360 target). Do not edit: re-export instead.
// An inline script for MCP.ExecuteTypeScript: it creates a NEW parametric document,
// declares the user parameters, builds the timeline, recomputes, checks every timeline
// item's health and reports (adsk.result) the parameters and every body's measures.
";

fn header(model: &ParamModel, notes: &[String], assembly: bool) -> String {
    let mut h = String::from(HEADER);
    let _ = writeln!(h, "// Model: {}", comment(&model.name));
    if !assembly && !model.connectors.is_empty() {
        let _ = writeln!(
            h,
            "// {} connector(s): the assembly script lists them",
            model.connectors.len()
        );
    }
    if assembly && !model.connectors.is_empty() {
        h.push_str(
            "// Connectors (the one that places a part is its joint; the others close loops):\n",
        );
        let names: BTreeMap<_, _> = walk_occurrences(model, MAX_OCCURRENCES)
            .into_iter()
            .map(|(path, name, _)| (path, name))
            .collect();
        let name = |p: &OccPath| {
            names
                .get(p)
                .cloned()
                .unwrap_or_else(|| format!("{:?}", p.0))
        };
        for (i, c) in model.connectors.iter().enumerate() {
            let free: Vec<&str> = c
                .free
                .iter()
                .map(|d| match d {
                    Dof::Tx => "Tx",
                    Dof::Ty => "Ty",
                    Dof::Tz => "Tz",
                    Dof::Rx => "Rx",
                    Dof::Ry => "Ry",
                    Dof::Rz => "Rz",
                })
                .collect();
            let _ = writeln!(
                h,
                "//   [{i}] {} {} <-> {} (free: {}){}",
                comment(&c.kind),
                comment(&name(&c.a)),
                comment(&name(&c.b)),
                if free.is_empty() {
                    "none".to_string()
                } else {
                    free.join(" ")
                },
                if c.note.is_empty() {
                    String::new()
                } else {
                    format!(" — {}", comment(&c.note))
                }
            );
        }
    }
    match model.threads {
        ThreadMode::None => {}
        ThreadMode::Iso => {
            let _ = writeln!(
                h,
                "{THREADS_LINE}iso — every printed thread is Fusion's ISO Metric profile thread \
                 (6g / 6H, modeled) on its plain cylinder / bore; `--printed-threads` for the \
                 printed geometry"
            );
        }
        ThreadMode::Printed => {
            let _ = writeln!(
                h,
                "{THREADS_LINE}printed — the printed thread solids datum builds \
                 (`--printed-threads`: pretuned thread + printer calibration)"
            );
        }
    }
    if !notes.is_empty() {
        h.push_str("// Not parametric in Fusion (fixed at export):\n");
        for n in notes {
            let _ = writeln!(h, "//   - {}", comment(n));
        }
    }
    h
}

/// The expressions of a primitive's sizes.
fn primitive_exprs(p: &Primitive) -> Vec<ExprId> {
    match *p {
        Primitive::Box { x, y, z } => vec![x, y, z],
        Primitive::Cylinder { diameter, height } => vec![diameter, height],
        Primitive::Cone {
            base_diameter,
            top_diameter,
            height,
        } => vec![base_diameter, top_diameter, height],
        Primitive::Sphere { diameter } => vec![diameter],
    }
}

/// A rigid motion as the 12 numbers `[r | t]` row-major (t in mm) the prelude's `moveM` and
/// the frozen bodies take.
fn rigid_ts(m: &super::fold::Rigid) -> String {
    nums(&rigid_numbers(m))
}

fn rigid_numbers(m: &super::fold::Rigid) -> Vec<f64> {
    let mut v = Vec::with_capacity(12);
    for i in 0..3 {
        v.extend_from_slice(&m.r[i]);
        v.push(m.t[i]);
    }
    v
}

/// For every helix path sketch `(component, feature)` a sweep runs along: the radial
/// offset (mm, at the export values) of the outermost point of the swept profile — where
/// the guide rail runs that turns the profile with the screw motion.
fn helix_rails(model: &ParamModel) -> BTreeMap<(usize, usize), (f64, f64)> {
    let val = |id: ExprId| model.arena.value(id).map_or(0.0, |q| q.value);
    let mut out = BTreeMap::new();
    for (ci, comp) in model.components.iter().enumerate() {
        for f in &comp.features {
            let FeatureKind::Sweep { profile, path, .. } = &f.kind else {
                continue;
            };
            let sketch = |id: FeatureId| match comp.features.get(id.0).map(|f| &f.kind) {
                Some(FeatureKind::Sketch(s)) => Some(s),
                _ => None,
            };
            if !matches!(
                sketch(*path).and_then(|s| s.curves.first()),
                Some(Curve::Helix { .. })
            ) {
                continue;
            }
            // The profile's points that bound it (vertices, arc points, a circle's extremes).
            let mut pts: Vec<(f64, f64)> = Vec::new();
            for c in sketch(*profile).map(|s| s.curves.as_slice()).unwrap_or(&[]) {
                let p = |q: &P2| (val(q.u), val(q.v));
                match c {
                    Curve::Polygon { vertices } => pts.extend(vertices.iter().map(p)),
                    Curve::Outline { start, segments } | Curve::Chain { start, segments } => {
                        pts.push(p(start));
                        for g in segments {
                            match g {
                                Segment::Line { to } => pts.push(p(to)),
                                Segment::Arc { mid, to, .. } => pts.extend([p(mid), p(to)]),
                            }
                        }
                    }
                    Curve::Rect {
                        corner,
                        width,
                        height,
                    } => {
                        let (u, v) = p(corner);
                        pts.extend([(u, v), (u + val(*width), v + val(*height))]);
                    }
                    Curve::Circle { center, diameter } => {
                        let ((u, v), r) = (p(center), val(*diameter) / 2.0);
                        pts.extend([(u - r, v - r), (u + r, v + r)]);
                    }
                    Curve::Ellipse {
                        center,
                        width,
                        height,
                    } => {
                        let ((u, v), a, b) = (p(center), val(*width) / 2.0, val(*height) / 2.0);
                        pts.extend([(u - a, v - b), (u + a, v + b)]);
                    }
                    Curve::Spline { .. } | Curve::Helix { .. } => {}
                }
            }
            // The rail runs through the centre of the profile's box: through a vertex
            // Fusion's sweep fails (ASM_SWEEP_INTERNAL_ERROR, measured 2026-12-02); inside
            // or outside the section it turns the profile the same.
            let pts: Vec<(f64, f64)> = pts
                .into_iter()
                .filter(|q| q.0.is_finite() && q.1.is_finite())
                .collect();
            if !pts.is_empty() {
                let (mut lo, mut hi) = (
                    (f64::INFINITY, f64::INFINITY),
                    (f64::NEG_INFINITY, f64::NEG_INFINITY),
                );
                for q in pts {
                    lo = (lo.0.min(q.0), lo.1.min(q.1));
                    hi = (hi.0.max(q.0), hi.1.max(q.1));
                }
                out.insert((ci, path.0), ((lo.0 + hi.0) / 2.0, (lo.1 + hi.1) / 2.0));
            }
        }
    }
    out
}

fn build_script(model: &ParamModel, options: &EmitOptions) -> Result<String, EmitError> {
    Ok(build_script_mode(model, options, None, None, None, false)?.text)
}

/// A build script ([`build_script_mode`]).
#[derive(Default)]
struct BuildScript {
    text: String,
    /// Split mode: every frozen body's name and data slices.
    data: Vec<(String, Vec<String>)>,
    /// The numbers its frozen bodies and surface sheets are built from (their data, then the
    /// motion they are built at), in timeline order: what [`super::brep::frozen_stamp`] stamps.
    frozen: Vec<Vec<f64>>,
    /// [`Stamps::letters`].
    letters: Vec<String>,
}

/// The script, inline ([`build_script`]) or in SPLIT mode (`data_mode = Some(max)`): the
/// frozen bodies read their data from the design's attributes and the script builds in the
/// active document the data scripts opened.
fn build_script_mode(
    model: &ParamModel,
    options: &EmitOptions,
    data_mode: Option<usize>,
    library: Option<&str>,
    identity: Option<&str>,
    check_only: bool,
) -> Result<BuildScript, EmitError> {
    model.validate().map_err(EmitError::Invalid)?;
    let flatten = root_component(model, &options.scope)?;
    let fusion = fusion_names(model.params.iter().map(|p| p.name.as_str()));
    let mut w = Writer {
        check_only,
        model,
        printer: Printer::new(model),
        out: String::new(),
        notes: Vec::new(),
        unsupported: Vec::new(),
        comp_var: BTreeMap::new(),
        planes: BTreeMap::new(),
        path_start: BTreeMap::new(),
        helix_rails: helix_rails(model),
        occ_ids: occurrence_ids(model, flatten),
        frozen_names: Vec::new(),
        frozen_fns: Vec::new(),
        frozen: Vec::new(),
        data_mode,
        frozen_data: Vec::new(),
        data_keys: Vec::new(),
        library: library.map(str::to_string),
        plan: super::fold::Plan::default(),
        frozen_at: None,
        letter_shapes: BTreeMap::new(),
        letters: Vec::new(),
    };
    w.line("const t0 = Date.now();");
    w.line("const app = adsk.core.Application.get();");
    if data_mode.is_none() {
        w.line("app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);");
    } else {
        w.line("// the ACTIVE document: the one the frozen-data scripts opened");
    }
    w.line("DESIGN = app.activeProduct as Design;");
    if !check_only {
        let identity = match identity {
            Some(identity) => js(identity),
            None => js(&export_identity(model, &options.stem, &options.scope)),
        };
        if data_mode.is_some() {
            // Every data script of THIS export ran here, before anything is built or stamped.
            w.line(&format!("checkData({identity}, {DATA_COUNT_MARK});"));
        }
        w.line("DESIGN.designType = adsk.fusion.DesignTypes.ParametricDesignType;");
        // The parameters script checks this stamp before changing a value.
        w.line(&format!(
            "DESIGN.attributes.add('datum', 'export', {identity});"
        ));
    }
    w.line("const root = DESIGN.rootComponent;");
    if let Some(id) = &options.parameters {
        // The free parameters follow the shared PARAMETERS document (FUSION.md §13.6).
        w.line(&format!("deriveParams({});", js(id)));
    }
    w.params(&fusion, options.parameters.is_some());
    let (guard_rows, unchecked) = guard_table(model, flatten);
    let guards = guards_ts(&guard_rows);
    if let Some(g) = &guards {
        w.line("// ---- datum's conditions on the parameters (checked after the recompute)");
        w.line(g);
    }
    for (u, _) in &unchecked {
        w.note(format!("condition {u} is NOT checked in Fusion"));
    }
    // A part built alone lists only its own fixed numbers (the others are the assembly's).
    let own = match &options.scope {
        Scope::Component(c) => model.components.get(c.0).map(|c| format!("{}/", c.name)),
        _ => None,
    };
    let mut elsewhere = 0usize;
    for f in &model.fixed {
        if own
            .as_ref()
            .is_some_and(|o| !f.site.starts_with(o.as_str()))
        {
            elsewhere += 1;
            continue;
        }
        w.note(format!(
            "{}: held at its value at export although it depends on {} ({})",
            f.site,
            f.depends_on.join(", "),
            f.note
        ));
    }
    if elsewhere > 0 {
        w.note(format!(
            "{elsewhere} number(s) of other parts / of the assembly are held at their values at \
             export (the assembly script lists them)"
        ));
    }
    match flatten {
        Some(ci) => {
            w.line(&format!(
                "// ---- component {} (in the root)",
                comment(&model.components[ci].name)
            ));
            w.comp_var.insert(ci, "root".to_string());
            w.component_body(ci, "root");
        }
        None => {
            w.line("// ---- occurrences (each distinct part is one component; copies are occurrences of it)");
            for (j, occ) in model.occurrences.iter().enumerate() {
                w.occurrence("root", (None, j), occ);
            }
            if options.scope == Scope::Assembly {
                w.joints();
            }
        }
    }
    w.line("DESIGN.computeAll();");
    w.line("checkHealth();");
    if guards.is_some() {
        w.line(&format!(
            "{}(GUARDS, {{}}, 'after the recompute');",
            guard_check(model)
        ));
    }
    if flatten.is_none() && options.scope == Scope::Assembly {
        w.pose_checks();
    }
    w.part_checks();
    if let Some(ci) = flatten {
        // The part's joint origins on its own geometry, where the assembly's joints attach
        // (docs/targets/JOINTS.md §5): after the check, on the finished (upright) bodies.
        let sites = super::documents::joint_sites(model);
        let rows = super::documents::site_rows(&sites, ci, |s, axes| {
            w.axis_offsets(&format!("joint origin {}", s.name), s.origin, axes)
        });
        if !rows.is_empty() {
            w.line("// ---- the joint origins of the assembly's joints, on this part's geometry (JOINTS.md §5)");
            w.line(&format!("jointOrigins(root, [{}]);", rows.join(", ")));
        }
    }
    if options.report {
        w.line(&format!(
            "report({{ model: {}, ms: Date.now() - t0, params: paramReport(), bodies: measureAll(MEMBERS), parts: measureParts(), checks: CHECKS, joint_origins: JO_REPORT }});",
            js(&model.name)
        ));
    }
    if !w.unsupported.is_empty() {
        return Err(EmitError::Unsupported(w.unsupported));
    }
    if check_only {
        return Ok(BuildScript::default());
    }
    let body = format!(
        "{}\n\nfunction run() {{\n{}}}\n\nrun();\n",
        members_ts(&members(model, flatten)),
        w.out
    );
    // A part built alone records where each group of its build starts (a rebuild in place
    // resumes after the groups that did not change, FUSION.md §14.3).
    let body = if flatten.is_some() && matches!(options.scope, Scope::Component(_)) {
        super::stages::with_marks(&body, &w.frozen_fns)
    } else {
        body
    };
    let mut s = header(model, &w.notes, options.scope == Scope::Assembly);
    if data_mode.is_some() {
        s.push_str(
            "// SPLIT for the size of one call: this script builds in the ACTIVE document. Run \
             these data scripts FIRST, in this order, in the same session (the first opens the \
             document, every one stores frozen-body data in its attributes), then this one:\n",
        );
        s.push_str(DATA_SCRIPTS_MARK);
    }
    s.push_str(&prelude_for(&body));
    s.push('\n');
    if !w.frozen_fns.is_empty() {
        // The frozen-body interpreter once, then one function per frozen body.
        s.push_str(super::brep::RUNTIME);
        s.push('\n');
        if w.library.is_some() {
            s.push_str(super::brep::LIB_RUNTIME);
            s.push('\n');
        }
        for f in &w.frozen_fns {
            s.push_str(f);
            s.push('\n');
        }
    }
    for (name, shape) in &w.letter_shapes {
        let _ = writeln!(s, "const {name} = {shape};");
    }
    s.push_str(&body);
    Ok(BuildScript {
        text: s,
        data: w.frozen_data,
        frozen: w.frozen,
        letters: w.letters,
    })
}

/// The stamps of what no parameter moves in a part, in timeline order: what a check of its saved
/// document compares, because measures cannot tell a hole moved inside a frozen body, or "21" for
/// "12". `None`: not compared.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stamps {
    /// Of the frozen bodies ([`super::brep::frozen_stamp`]).
    pub frozen: Option<Vec<String>>,
    /// Of the letters each sketch of a text draws ([`super::letters::drawn`]).
    pub letters: Option<Vec<String>>,
}

impl Stamps {
    /// The statements that compare the open document of `part`.
    pub(super) fn checks(&self, part: &str) -> Vec<String> {
        let all = [
            ("checkFrozen", &self.frozen),
            ("checkLetters", &self.letters),
        ];
        let call = |(check, stamps): (&str, &Option<Vec<String>>)| {
            let stamps: Vec<String> = stamps.as_ref()?.iter().map(|s| js(s)).collect();
            Some(format!("{check}({}, [{}]);", js(part), stamps.join(", ")))
        };
        all.into_iter().filter_map(call).collect()
    }
}

/// The default size limit of ONE script call (bytes): the Fusion MCP's transport takes
/// about 30 KB per `MCP.ExecuteTypeScript` call (docs/targets/FUSION.md §7.1).
pub const MAX_CALL_BYTES: usize = 30_000;

/// The model as scripts of at most about `max_bytes` each, for a transport that limits one
/// call: the parametric script `<stem>.ts` alone when it fits; else every frozen body's
/// exact data moves into DATA scripts `<stem>.data-01.ts`, `<stem>.data-02.ts`, …
/// ([`data_script_name`]; run first, in order — the main script's header lists them by
/// name: the first opens the document, each stores data in its attributes,
/// [`super::brep::frozen_data_scripts`]) and `<stem>.ts` reads it back and builds in that
/// active document. A build still too large is split into STAGE scripts
/// `<stem>.stage-01.ts`, … ([`stage_script_name`], [`super::stages::split_stages`]: whole
/// sections per call, run after the data scripts, before `<stem>.ts`, which lists them all);
/// one that does not split so stays one file (the caller checks every file against the
/// limit).
/// Deterministic, like [`FusionTarget`]'s emit (which is this without a limit).
pub fn emit_calls(
    model: &ParamModel,
    options: &EmitOptions,
    max_bytes: usize,
) -> Result<Vec<OutputFile>, EmitError> {
    emit_calls_with(model, options, max_bytes, None, true)
}

/// [`emit_calls`]; with `library` (a documents export, [`super::documents`]) every frozen
/// body reads its data from the open library document of that identity instead of carrying
/// it (`brep::library_scripts` writes the library). `minify`: every file without comments
/// and spare whitespace ([`super::minify`], sizes taken minified); else the readable text.
/// The readable build script of part scope `options` (`Scope::Component`) with its group
/// marks (`stages::with_marks`), as one script — what `datum fusion-push` resumes a rebuild in
/// place from (`stages::resume_stages`, FUSION.md §14.3). With `library` (a documents export)
/// its frozen bodies read the library document, as the part's own scripts do.
pub fn resume_script(
    model: &ParamModel,
    options: &EmitOptions,
    library: Option<&str>,
) -> Result<String, EmitError> {
    Ok(build_script_mode(model, options, None, library, None, false)?.text)
}

pub fn emit_calls_with(
    model: &ParamModel,
    options: &EmitOptions,
    max_bytes: usize,
    library: Option<&str>,
    minify: bool,
) -> Result<Vec<OutputFile>, EmitError> {
    let identity = export_identity(model, &options.stem, &options.scope);
    let single = build_script_mode(model, options, None, library, Some(&identity), false)?.text;
    calls_from_script(
        single, model, options, max_bytes, library, minify, &identity,
    )
}

/// The readable grouped script is also used to put the exported part's timeline into
/// an existing document during a resume. Keep it alongside the transport-sized calls.
pub struct DocumentCalls {
    pub files: Vec<OutputFile>,
    pub resume: String,
    pub identity: String,
    /// What an update of the document checks ([`super::sync::part_update_script`]).
    pub stamps: Stamps,
}

/// Writer for a documents export. Each document's identity hashes the same model text
/// with its own scope prefix, so format the model only once.
pub struct DocumentWriter<'a> {
    model: &'a ParamModel,
    content: String,
}

impl<'a> DocumentWriter<'a> {
    pub fn new(model: &'a ParamModel) -> Self {
        Self {
            model,
            content: format!("{model:?}"),
        }
    }

    pub fn identity(&self, stem: &str, scope: &Scope) -> String {
        identity_from(self.model, stem, scope, format_args!("{}", self.content))
    }

    pub fn part_calls(
        &self,
        options: &EmitOptions,
        max_bytes: usize,
        library: Option<&str>,
        minify: bool,
    ) -> Result<DocumentCalls, EmitError> {
        let identity = self.identity(&options.stem, &options.scope);
        let BuildScript {
            text: resume,
            frozen,
            letters,
            ..
        } = build_script_mode(self.model, options, None, library, Some(&identity), false)?;
        let files = calls_from_script(
            resume.clone(),
            self.model,
            options,
            max_bytes,
            library,
            minify,
            &identity,
        )?;
        Ok(DocumentCalls {
            files,
            resume,
            identity,
            stamps: Stamps {
                frozen: (!frozen.is_empty()).then(|| {
                    let stamp = |n: &Vec<f64>| super::brep::frozen_stamp(n, None);
                    frozen.iter().map(stamp).collect()
                }),
                letters: (!letters.is_empty()).then_some(letters),
            },
        })
    }
}

/// The numbers of the frozen bodies and surface sheets part `c`, built alone, is made with
/// ([`BuildScript::frozen`]), and the stamps of its letters.
pub(super) fn held_geometry(
    model: &ParamModel,
    c: ComponentId,
) -> Result<(Vec<Vec<f64>>, Vec<String>), EmitError> {
    let held = |f: &Feature| match &f.kind {
        FeatureKind::Frozen(_) | FeatureKind::SurfacePatch { .. } => true,
        FeatureKind::Sketch(s) => s.letters.is_some(),
        _ => false,
    };
    let comp = model.components.get(c.0);
    if !comp.is_some_and(|c| c.features.iter().any(held)) {
        return Ok(Default::default());
    }
    let options = EmitOptions {
        stem: String::new(),
        scope: Scope::Component(c),
        report: true,
        parameters: None,
    };
    let made = build_script_mode(model, &options, None, None, Some(""), false)?;
    Ok((made.frozen, made.letters))
}

fn calls_from_script(
    single: String,
    model: &ParamModel,
    options: &EmitOptions,
    max_bytes: usize,
    library: Option<&str>,
    minify: bool,
    identity: &str,
) -> Result<Vec<OutputFile>, EmitError> {
    let compact = minify.then(|| super::minify::minify(&single));
    if compact.as_ref().unwrap_or(&single).len() <= max_bytes {
        return Ok(vec![OutputFile {
            path: format!("{}.ts", options.stem),
            contents: compact.unwrap_or(single),
        }]);
    }
    drop(compact);
    let files = split_calls(
        single,
        model,
        options,
        max_bytes,
        library,
        identity,
        &|s: &str| {
            if minify {
                super::minify::minify(s).len()
            } else {
                s.len()
            }
        },
    )?;
    Ok(if minify {
        files
            .into_iter()
            .map(|f| OutputFile {
                contents: super::minify::minify(&f.contents),
                ..f
            })
            .collect()
    } else {
        files
    })
}

fn split_calls(
    single: String,
    model: &ParamModel,
    options: &EmitOptions,
    max_bytes: usize,
    library: Option<&str>,
    identity: &str,
    measure: &dyn Fn(&str) -> usize,
) -> Result<Vec<OutputFile>, EmitError> {
    let one = |contents: String| OutputFile {
        path: format!("{}.ts", options.stem),
        contents,
    };
    // Each data script's own lines (comments, `run()`) take well under 1 KB.
    let budget = max_bytes.saturating_sub(1024).max(1024);
    let BuildScript {
        text: main, data, ..
    } = if library.is_none() {
        build_script_mode(model, options, Some(budget), None, Some(identity), false)?
    } else {
        BuildScript::default()
    };
    let (main, scripts, over_budget) = if data.is_empty() {
        // The original script was already measured before trying to split it.
        (single, Vec::new(), true)
    } else {
        let over_budget = measure(&main) > max_bytes;
        (
            main,
            super::brep::frozen_data_scripts(&data, budget, identity),
            over_budget,
        )
    };
    // A FIXED zero-pad width (`data-01` …), so the run order is the names' order and a
    // re-export never writes the same script under another name.
    let mut out: Vec<OutputFile> = scripts
        .into_iter()
        .enumerate()
        .map(|(k, contents)| OutputFile {
            path: data_script_name(&options.stem, k + 1),
            contents,
        })
        .collect();
    let count = out.len().to_string();
    // Still too large: the build itself in STAGES (whole sections per call), when it splits.
    // (Room for the run-order lines and the `// datum export` mark a caller puts first.)
    let staged = if over_budget {
        super::stages::split_stages_measured(
            &main,
            max_bytes.saturating_sub(512),
            DATA_SCRIPTS_MARK,
            measure,
        )
    } else {
        None
    };
    let is_staged = staged.is_some();
    let main = match staged {
        Some(mut stages) => {
            let last = stages.pop().unwrap_or_default();
            for (k, contents) in stages.into_iter().enumerate() {
                out.push(OutputFile {
                    path: stage_script_name(&options.stem, k + 1),
                    contents,
                });
            }
            last
        }
        None if out.is_empty() => return Ok(vec![one(main)]),
        None => main,
    };
    let list: String = if is_staged {
        // Compact (the list must fit the main script's own call): one numbered RANGE per
        // kind, `//   a–b. <first> … <last>` — the files in between are the same name with
        // each number (zero-padded to two digits).
        let n_data = out.len() - out.iter().filter(|f| f.path.contains(".stage-")).count();
        let mut l = String::new();
        for (a, b) in [(0, n_data), (n_data, out.len())] {
            if a < b {
                l.push_str(&format!(
                    "//   {}–{}. {} … {}\n",
                    a + 1,
                    b,
                    comment(&out[a].path),
                    comment(&out[b - 1].path)
                ));
            }
        }
        l
    } else {
        out.iter()
            .enumerate()
            .map(|(k, f)| format!("//   {}. {}\n", k + 1, comment(&f.path)))
            .collect()
    };
    for f in &mut out {
        f.contents = f.contents.replacen(DATA_COUNT_MARK, &count, 1);
    }
    out.push(one(main.replacen(DATA_SCRIPTS_MARK, &list, 1).replacen(
        DATA_COUNT_MARK,
        &count,
        1,
    )));
    Ok(out)
}

/// The name of the `k`-th (from 1) STAGE script of a staged build ([`super::stages`]):
/// `<stem>.stage-NN.ts`, run after the data scripts and before `<stem>.ts`.
pub fn stage_script_name(stem: &str, k: usize) -> String {
    format!("{stem}.stage-{k:02}.ts")
}

/// The name of the `k`-th (from 1) data script of a split export with file stem `stem`:
/// `<stem>.data-NN.ts`, zero-padded to two digits (three and more past 99).
pub fn data_script_name(stem: &str, k: usize) -> String {
    format!("{stem}.data-{k:02}.ts")
}

/// The Fusion target with a size limit per script call ([`emit_calls`]).
#[derive(Clone, Copy, Debug)]
pub struct FusionCallsTarget {
    /// The most bytes one script may carry (about; [`MAX_CALL_BYTES`] for the Fusion MCP).
    pub max_call_bytes: usize,
    /// Minify every script ([`super::minify`]); `false` writes the readable text.
    pub minify: bool,
}

impl Default for FusionCallsTarget {
    fn default() -> Self {
        FusionCallsTarget {
            max_call_bytes: MAX_CALL_BYTES,
            minify: true,
        }
    }
}

impl ParamTarget for FusionCallsTarget {
    fn name(&self) -> &'static str {
        "fusion"
    }

    fn capabilities(&self) -> Capabilities {
        capabilities()
    }

    fn emit(
        &self,
        model: &ParamModel,
        options: &EmitOptions,
    ) -> Result<Vec<OutputFile>, EmitError> {
        emit_calls_with(model, options, self.max_call_bytes, None, self.minify)
    }
}

/// Run Fusion's writer checks for the component fallback loop. Documents exports
/// write their own library, parts and assembly after the model passes these checks.
pub struct FusionDocumentsPreflight;

impl ParamTarget for FusionDocumentsPreflight {
    fn name(&self) -> &'static str {
        "fusion"
    }

    fn capabilities(&self) -> Capabilities {
        capabilities()
    }

    fn emit(
        &self,
        model: &ParamModel,
        options: &EmitOptions,
    ) -> Result<Vec<OutputFile>, EmitError> {
        build_script_mode(model, options, None, None, None, true)?;
        Ok(Vec::new())
    }
}

/// A second script for the SAME open document: set free parameters to `values`,
/// recompute, health-check and report like the build script (the parameters are found by
/// their `datum: <name>` comment, so run-time renames do not matter). `stem` is the build
/// script's file stem (its [`export_identity`]).
///
/// Before it changes anything it checks that the active design IS this export (the
/// identity the build script stored), that every parameter it sets exists and every value
/// is a valid expression, and that every one of datum's conditions on the parameters
/// ([`guard_table`]) decides at the new values as it did at export — computed with ALL the
/// new values substituted together (every parameter of the export as its expression, the set
/// ones as their new values, resolved through each other: a value or a derived parameter
/// that refers to another parameter sees its new value), BEFORE any is assigned; a failure
/// changes nothing and names the condition. After the recompute the health and the
/// conditions are checked again (a parameter changed in Fusion's own dialog since is caught
/// there too); a failure there — or in an assignment — puts EVERY parameter of the export
/// back to its previous expression, recomputes, and then fails.
pub fn set_parameters_script(
    model: &ParamModel,
    values: &BTreeMap<String, Quantity>,
    scope: &Scope,
    stem: &str,
) -> Result<String, EmitError> {
    model.validate().map_err(EmitError::Invalid)?;
    let flatten = root_component(model, scope)?;
    let mut rows = Vec::new();
    for (name, q) in values {
        let p = model
            .param(name)
            .ok_or_else(|| EmitError::Options(format!("`{name}` is not a parameter")))?;
        if p.structural {
            return Err(EmitError::Options(format!(
                "`{name}` is structural — it is built in at export; re-export to change it"
            )));
        }
        if !matches!(p.role, ParamRole::Free { .. }) {
            return Err(EmitError::Options(format!(
                "`{name}` is derived — set its drivers"
            )));
        }
        let ok = q.dim == p.dim || (q.dim.is_scalar_like() && p.dim.is_scalar_like());
        let unit = param_unit(p.dim).map(|u| u.0);
        let (Some(unit), true) = (unit, ok) else {
            return Err(EmitError::Options(format!(
                "`{name}`: a {} value is needed",
                p.dim.type_name()
            )));
        };
        let (text, _) = literal(*q).map_err(|e| EmitError::Options(e.message()))?;
        rows.push(format!("[{}, {}, {}]", js(name), js(&text), js(unit)));
    }
    let mut point = model.default_point();
    point.extend(values.iter().map(|(n, q)| (n.clone(), *q)));
    if let Some(i) = area_issues(model, &mut ExprEval::new(&model.arena, &point)).first() {
        return Err(EmitError::Options(format!("{}: {}", i.site, i.error)));
    }
    let (guard_rows, unchecked) = guard_table(model, flatten);
    let mut s = String::from(
        "// Generated by datum-param (Fusion 360 target): set parameters of the OPEN document,\n\
         // recompute and report. It changes nothing unless the active design is this export, every\n\
         // parameter exists and datum's conditions on the parameters decide at the new values as\n\
         // they did at export (else re-export from datum at those values).\n",
    );
    let _ = writeln!(s, "// Model: {}", comment(&model.name));
    for (u, _) in &unchecked {
        let _ = writeln!(s, "// NOT checked in Fusion: condition {}", comment(u));
    }
    let head = s;
    let identity = export_identity(model, stem, scope);
    let assembly_members = members(model, flatten);
    let mut s = members_ts(&assembly_members);
    let check_spring_seats = *scope == Scope::Assembly
        && model
            .components
            .iter()
            .any(|c| matches!(c.role, ComponentRole::DeformedElement { .. }));
    if check_spring_seats {
        let _ = writeln!(s, "\n{POSE_CHECK}");
    }
    s.push_str("\n\nfunction run() {\n");
    s.push_str("  const t0 = Date.now();\n");
    s.push_str("  DESIGN = adsk.core.Application.get().activeProduct as Design;\n");
    let _ = writeln!(s, "  const ID = {};", js(&identity));
    s.push_str("  const mark = DESIGN ? DESIGN.attributes.itemByName('datum', 'export') : null;\n");
    s.push_str("  if (!mark || mark.value !== ID) throw new Error('the active design is not the datum export ' + ID + ' (it is ' + (mark ? mark.value : 'no datum export') + '): open the document its build script made — nothing was changed');\n");
    s.push_str("  const ups = DESIGN.userParameters;\n");
    s.push_str("  for (let i = 0; i < ups.count; i++) {\n");
    s.push_str("    const p = ups.item(i);\n");
    s.push_str("    const n = datumName(p);\n");
    s.push_str("    if (n) NAMES[n] = p.name;\n");
    s.push_str("  }\n");
    let _ = writeln!(
        s,
        "  const SET: [string, string, string][] = [{}];",
        rows.join(", ")
    );
    s.push_str("  // Every parameter and value first: nothing is assigned unless all are valid.\n");
    s.push_str("  const missing = SET.filter(([d]) => !has(NAMES, d) || !ups.itemByName(NAMES[d])).map(([d]) => d);\n");
    s.push_str("  if (missing.length) throw new Error('no user parameter for ' + missing.join(', ') + ' in the active design — nothing was changed');\n");
    s.push_str(
        "  // Every parameter's expression now (Fusion name -> expression), and the new values.\n",
    );
    s.push_str("  const OLD: any = Object.create(null), NEW: any = Object.create(null), AT: any = Object.create(null);\n");
    s.push_str("  for (const d of Object.keys(NAMES)) OLD[NAMES[d]] = ups.itemByName(NAMES[d])!.expression;\n");
    s.push_str("  for (const [d, e, u] of SET) NEW[N(d)] = X(e, u);\n");
    let guards = guards_ts(&guard_rows);
    let check = guard_check(model);
    if let Some(g) = &guards {
        let _ = writeln!(s, "  {g}");
        s.push_str("  // Decided on ALL the new values together (a value or a derived parameter that refers to another one sees its new value).\n");
        s.push_str("  for (const n of Object.keys(OLD)) AT[n] = has(NEW, n) ? NEW[n] : OLD[n];\n");
        let _ = writeln!(
            s,
            "  {check}(GUARDS, AT, 'the new values (nothing was changed)');"
        );
    }
    s.push_str("  try {\n");
    s.push_str("    for (const [d] of SET) ups.itemByName(N(d))!.expression = NEW[N(d)];\n");
    s.push_str("    DESIGN.computeAll();\n");
    s.push_str("    checkHealth();\n");
    if guards.is_some() {
        let _ = writeln!(s, "    {check}(GUARDS, {{}}, 'after the recompute');");
    }
    if check_spring_seats {
        // The guards keep the seat frames fixed within their members. Verify the
        // members and the operating coil in the assembly frame after recompute.
        let ev = model.evaluate(&model.default_point());
        let poses: BTreeMap<_, _> = ev
            .poses
            .iter()
            .map(|p| (p.name.as_str(), &p.pose))
            .collect();
        for (i, (name, _)) in assembly_members.iter().enumerate() {
            let pose = poses.get(name.as_str()).ok_or_else(|| {
                EmitError::Options(format!(
                    "cannot verify the spring assembly pose of `{name}`"
                ))
            })?;
            let _ = writeln!(
                s,
                "    POSE(occAt(MEMBERS[{i}][1]), {}, {});",
                pose_matrix(pose),
                js(name)
            );
        }
    }
    s.push_str("  } catch (err) {\n");
    s.push_str("    // Put EVERY parameter back as it was, recompute, then fail.\n");
    s.push_str("    const stuck: string[] = [];\n");
    s.push_str("    for (const n of Object.keys(OLD)) { try { const p = ups.itemByName(n)!; if (p.expression !== OLD[n]) p.expression = OLD[n]; } catch (e2) { stuck.push(n); } }\n");
    s.push_str("    try { DESIGN.computeAll(); } catch (e3) { stuck.push('the recompute (' + e3 + ')'); }\n");
    s.push_str("    throw new Error(String(err) + (stuck.length ? ' — and ' + stuck.join(', ') + ' could not be restored' : ' — every parameter was restored to its previous value'));\n");
    s.push_str("  }\n");
    let _ = writeln!(
        s,
        "  report({{ model: {}, ms: Date.now() - t0, params: paramReport(), bodies: measureAll(MEMBERS), parts: measureParts() }});",
        js(&model.name)
    );
    s.push_str("}\n\nrun();\n");
    Ok(format!("{head}{}\n{s}", prelude_for(&s)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strings_and_comments_cannot_break_out_of_their_line() {
        let raw = "a'b\\c\nd\re\u{2028}f\u{2029}g\u{1}h";
        let s = js(raw);
        assert_eq!(s, "'a\\'b\\\\c\\u000ad\\u000de\\u2028f\\u2029g\\u0001h'");
        assert!(!s.contains(['\n', '\r', '\u{2028}', '\u{2029}']));
        let c = comment(raw);
        assert!(!c.contains(['\n', '\r', '\u{2028}', '\u{2029}']), "{c:?}");
    }

    #[test]
    fn datum_up_is_fusion_up() {
        // +Z → +Y, +Y → −Z, +X stays.
        assert_eq!(up([0.0, 0.0, 1.0]), [0.0, 1.0, 0.0]);
        assert_eq!(up([0.0, 1.0, 0.0]), [0.0, 0.0, -1.0]);
        assert_eq!(up([1.0, 0.0, 0.0]), [1.0, 0.0, 0.0]);
        // A quarter turn about datum Z is a quarter turn about Fusion Y (same sense).
        let rz = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
        let ry = up_rot(rz);
        let p = [2.0, 3.0, 5.0];
        let turned = |r: [[f64; 3]; 3], v: [f64; 3]| {
            [0, 1, 2].map(|i| r[i][0] * v[0] + r[i][1] * v[1] + r[i][2] * v[2])
        };
        let a = up(turned(rz, p));
        let b = turned(ry, up(p));
        for i in 0..3 {
            assert!((a[i] - b[i]).abs() < 1e-12, "{a:?} {b:?}");
        }
        assert!((ry[1][1] - 1.0).abs() < 1e-12, "{ry:?}");
    }

    #[test]
    fn the_check_row_is_datums_build_in_fusions_frame() {
        let e = PartExpect {
            solids: 2,
            volume: 6000.0,
            area: 2200.0,
            min: [0.0, -5.0, 1.0],
            max: [10.0, 20.0, 30.0],
            turning: 100.0,
            threads: 0,
        };
        // The box x stays, z becomes y, y becomes −z (min and max swap there); then the
        // bounds: 1e-4 mm × 2200 mm² (+ floor) and 1e-4 mm × 100 mm (+ floor).
        assert_eq!(
            expect_row(&e),
            "[2, 6000, 2200, 0, 1, -20, 10, 30, 5, 0.2201, 0.01001]"
        );
    }
}
