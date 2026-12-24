//! [`lower_part`]: one part's shape tree as the bodies and features of a component, in
//! the part's own modeling frame (the frame `datum export` writes the part's STEP in).
//!
//! Every shape kind maps onto the features of the same meaning, MIRRORING
//! `datum_core::geom`'s decomposition so the model builds the very geometry datum
//! builds (docs/targets/MODEL.md §7):
//!
//! - **primitives** (`box`, `cylinder`, `cone`, `sphere`) → [`Primitive`]; the
//!   rectangular `revolve` → a rectangle on XZ revolved about Z; the general `revolve`,
//!   `extrude`, `loft` and an `arc_path` `sweep` → sketches + the feature; a `sweep` along a
//!   `segment_path` without transitions → one sweep per planar run of the path, joined
//!   ([`PathRun`]);
//! - **profiles** → closed sketch curves of the section datum's kernel builds:
//!   `rect_profile` a rectangle, `circle_profile` the exact circle (datum builds the same
//!   exact circle), `regular_profile` / `polygon_profile` polygons with datum's vertices,
//!   `rounded_rect_profile` its exact lines and quarter arcs (datum's kernel builds the
//!   same exact outline), a builder outline its exact lines and arcs, and `offset_profile` /
//!   `fillet_profile` the exact outline the kernel's offset (round joins) / 2D fillet
//!   makes, as expressions of the base's vertices; a `text_profile` in the technical lettering
//!   its lines and arcs as they are at export, in one or more sketches of letters ([`letters`]);
//! - **transforms** → `Move` / `Mirror` (a mirror off the origin planes is frozen);
//! - **rounds and shell** → `Fillet` / `Chamfer` (all edges) or by EDGE / FACE KEYS from
//!   the same §3 tag resolution datum uses, the key points expressions of the box;
//! - **booleans** → separate bodies (`union`) or a `Combine` (`fuse` / `cut` /
//!   `intersect`; `cut_opt` decided like datum: a tool that misses leaves the base);
//! - **patterns** → a body `Pattern` (the count a parametric integer);
//! - **`bore_hole`** → a `Hole` that cuts datum's own cutter cylinder.
//!
//! What has no exact parametric form is a FROZEN subtree (`W0910` names the parameters
//! it ignores): gears, imports, `pocket_to_fit`, the insertion bevel / channel,
//! `fillet_in` / `chamfer_in`, a text in the letters of a font file, point-path, clothoid and
//! helix sweeps, a joint's or printed thread's generated geometry, and every construct whose
//! operand is a body group the target cannot treat as one body. Nothing is approximated silently.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use datum_core::diag::Diagnostic;
use datum_core::geom::{self, GeometryBackend};
use datum_core::ir::{
    FilletRadii, Path, PathId, PathSegment, Profile, ProfileId, SegmentShape, ShapeId, ShapeKind,
    SubShapeKind,
};
use datum_core::param::slots::{Coord, PathField, ProfileField, ShapeField, Slot};
use datum_core::param::ExprError;
use datum_core::span::Span;
use datum_core::units::Quantity;

use super::cx::{internal, shape_kind_name, LowerCx};
use crate::model::*;

mod letters;

/// The most features one part may lower to; past it the part is one frozen body (a
/// shared subtree is lowered once per use, so a deep DAG could otherwise explode).
pub const MAX_PART_FEATURES: usize = 10_000;

/// Whether the lowering's arcs carry their radius. They do not: every arc's mid point is
/// an expression, so a target pins all three points (one circle, one arc); a radius
/// dimension with the two end points leaves TWO arcs to a timeline target's solver — in
/// the real-Fusion acceptance run it took the major arc of a 90° profile fillet.
const ARC_RADIUS: bool = false;

/// The most text (bytes) the coordinates of one [`PathRun`] may print: each its expression, and
/// 25 for its number. A point spells out all the segments before it, and a target writes the
/// run's sketch as ONE statement of a script (Fusion: 30 KB per call with the helpers).
const MAX_RUN_TEXT: usize = 10_000;

/// The bound a guard holds `value` (as it is at export) to, so that it never reaches `limit`: a
/// script takes two sides within 1e-6 of each other for a tie and lets them pass, so the bound
/// lies `margin` before the limit (unless the export is nearer than that already).
fn clear_of(value: f64, limit: f64, margin: f64) -> f64 {
    let room = value - limit;
    if room.abs() > margin {
        limit + margin.copysign(room)
    } else {
        limit
    }
}

/// Why a shape was not lowered.
enum Fail {
    /// The shape (with its subtree) has no exact parametric form: freeze it.
    Freeze(String),
    /// The whole PART must be frozen (a member placement the model cannot carry).
    Part(String),
    /// A hard error.
    Error(Vec<Diagnostic>),
}

impl From<Diagnostic> for Fail {
    fn from(d: Diagnostic) -> Self {
        Fail::Error(vec![d])
    }
}

impl From<Vec<Diagnostic>> for Fail {
    fn from(d: Vec<Diagnostic>) -> Self {
        Fail::Error(d)
    }
}

type R<T> = Result<T, Fail>;

/// A spring's exact operating B-rep, in the same seat frame as its occurrence.
pub(crate) fn lower_spring<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    component: ComponentId,
    name: &str,
    pose: &datum_core::assembly_export::SpringBody,
    span: Span,
    depends_on: &[String],
) -> Result<(), Vec<Diagnostic>> {
    let body = datum_core::assembly_export::lower_spring_body(cx.design(), pose, cx.backend)?;
    let geometry = cx.backend.describe_brep(body).map_err(|e| {
        vec![Diagnostic::error(
            format!("cannot extract exact B-rep of `{name}`: {}", e.message),
            span,
        )
        .with_code("E0845")]
    })?;
    let dependency = if depends_on.is_empty() {
        String::new()
    } else {
        format!("; re-export to change {}", depends_on.join(", "))
    };
    let (deformation, unit) = pose.deformation();
    cx.diagnostics.push(
        Diagnostic::warning(
            format!(
                "`{name}` at {deformation:.6} {unit} is exported as an exact frozen spring body{dependency}"
            ),
            span,
        )
        .with_code("W0910"),
    );
    cx.add_frozen_body(
        component,
        name,
        FrozenRef {
            id: format!("{name} operating coil"),
            brep: Some(Box::new(geometry)),
        },
        depends_on.to_vec(),
        "a spring is exported as its solved operating body",
    );
    Ok(())
}

/// Fill the (already created, empty) component `component` with the part rooted at
/// `root` (see the module docs).
pub fn lower_part<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    component: ComponentId,
    root: ShapeId,
) -> Result<(), Vec<Diagnostic>> {
    let name = cx
        .builder
        .model()
        .component(component)
        .map(|c| c.name.clone())
        .ok_or_else(|| {
            vec![internal(
                format!("no component #{} to lower the part into", component.0),
                Span::new(0, 0),
            )]
        })?;
    if cx.design().shapes.get(root.0).is_none() {
        return Err(vec![internal(
            format!("no shape #{} to lower", root.0),
            Span::new(0, 0),
        )]);
    }
    let cp = cx.checkpoint(component);
    let mut p = PartLowerer::new(cx, component, root);
    match p.lower(root) {
        Ok(bodies) => {
            p.name_roots(&bodies, &name);
            for g in p.guards {
                cx.builder.push_guard(g);
            }
        }
        Err(Fail::Part(why)) | Err(Fail::Freeze(why)) => {
            cx.rollback(&cp);
            cx.freeze_because(component, root, &name, Some(&why))?;
        }
        Err(Fail::Error(d)) => return Err(d),
    }
    // The target's own ISO threads on the plain cylinders / bores, after every body
    // feature (LANGUAGE.md §11.4).
    if cx.native_threads {
        super::threads::add_thread_features(cx, component, root);
    }
    Ok(())
}

/// One edge of the box edge catalog, symbolically: its midpoint expressions, its
/// direction, and its midpoint at the default point (to match a resolved key).
struct KeyEdge {
    point: V3,
    direction: [f64; 3],
    at: (f64, f64, f64),
}

/// A point of a path from its start: every length and radius times how far the path goes along
/// both axes per unit of it. A size is ONE term however many segments have it, which keeps the
/// expressions of a long path short.
type Sum = Vec<(ExprId, (ExprId, ExprId))>;

/// A planar RUN of a segment path, a sketch being planar: level ground (lines and turns) or
/// one vertical plane (lines and bends). It is drawn from the origin along `+X` with `up` along
/// `+Z`, and its sweep is turned about Z by `heading` and moved to `start`. Every run starts
/// level: a path does, and turns need level ground.
struct PathRun {
    /// XY for level ground, XZ for a vertical plane (`None`: only lines so far).
    plane: Option<BasePlane>,
    start: V3,
    heading: ExprId,
    segments: Vec<Segment>,
    /// Where the drawing is.
    at: Sum,
    /// Its direction there, from `+X`: the heading turned so far, or the grade.
    dir: ExprId,
}

struct PartLowerer<'p, 'a, B: GeometryBackend> {
    cx: &'p mut LowerCx<'a, B>,
    comp: ComponentId,
    root: ShapeId,
    /// The roots of builder-generated geometry (a joint's mover / receiver): frozen, their
    /// sizes are derived.
    generated: BTreeSet<ShapeId>,
    /// Every shape of a printed thread's subtree (its helix sweep is lowered as a sweep).
    threads: BTreeSet<ShapeId>,
    /// The body slots that hold a GROUP (a body pattern's original + copies).
    groups: BTreeSet<BodyId>,
    /// What must hold for the features lowered so far to be datum's shape ([`Self::hold`]).
    guards: Vec<ModelGuard>,
    /// Each named shape's name stem ([`Self::name_for`]) and the last number given per kind.
    names: BTreeMap<ShapeId, String>,
    kinds: BTreeMap<String, usize>,
}

impl<'p, 'a, B: GeometryBackend> PartLowerer<'p, 'a, B> {
    fn new(cx: &'p mut LowerCx<'a, B>, comp: ComponentId, root: ShapeId) -> Self {
        let design = cx.design();
        let mut generated = BTreeSet::new();
        for j in &design.joints {
            generated.insert(j.mover);
            generated.insert(j.receiver);
        }
        // A printed thread is built by the target from its ordinary IR nodes (a polygon
        // swept along the exact helix, cut from a cylinder): the helix sweep is exact and
        // the target's booleans on the helical faces stay within the 1e-4 mm surface
        // tolerance of the check against datum's build (docs/targets/FUSION.md §12). Its
        // subtree is remembered: only a thread's helix sweep is lowered as a sweep.
        let mut threads = BTreeSet::new();
        for t in &design.threads {
            let mut todo = vec![t.shape];
            while let Some(s) = todo.pop() {
                if threads.insert(s) {
                    if let Some(shape) = design.shapes.get(s.0) {
                        todo.extend(shape.inputs.iter().copied());
                    }
                }
            }
        }
        PartLowerer {
            cx,
            comp,
            root,
            generated,
            threads,
            groups: BTreeSet::new(),
            guards: Vec::new(),
            names: BTreeMap::new(),
            kinds: BTreeMap::new(),
        }
    }

    // ---- the walk ------------------------------------------------------------------

    /// Lower shape `id` to its body slots, freezing it when it has no parametric form.
    fn lower(&mut self, id: ShapeId) -> R<Vec<BodyId>> {
        let cp = self.cx.checkpoint(self.comp);
        let bodies_before = self.bodies_len();
        let guards_before = self.guards.len();
        match self.try_lower(id) {
            Ok(v) => Ok(v),
            Err(Fail::Freeze(why)) => {
                self.cx.rollback(&cp);
                self.guards.truncate(guards_before);
                self.groups.retain(|b| b.0 < bodies_before);
                let name = self.name_for(id);
                let b = self.cx.freeze_because(self.comp, id, &name, Some(&why))?;
                Ok(vec![b])
            }
            Err(e) => Err(e),
        }
    }

    /// [`Self::lower`] of an operand that must be ONE body (not a group, not a union).
    fn lower_one(&mut self, id: ShapeId, what: &str) -> R<BodyId> {
        let bodies = self.lower(id)?;
        match bodies.as_slice() {
            [b] if !self.groups.contains(b) => Ok(*b),
            _ => Err(Fail::Freeze(format!(
                "its {what} is several bodies (a union, a pattern, a text), which the model's \
                 feature cannot take as one"
            ))),
        }
    }

    fn try_lower(&mut self, id: ShapeId) -> R<Vec<BodyId>> {
        let design = self.cx.design();
        // A printed thread exported as the target's ISO thread: its plain cylinder / bore
        // (the plain view's), its numbers fixed at export; the thread feature ends the
        // component ([`super::threads`]).
        if self.cx.native_threads {
            if let Some(t) = design.threads.iter().find(|t| t.shape == id) {
                return self.plain_thread(id, t);
            }
        }
        let shape = design.shapes.get(id.0).ok_or_else(|| {
            Fail::from(internal(
                format!("dangling shape #{}", id.0),
                Span::new(0, 0),
            ))
        })?;
        let span = shape.span;
        if self.features_len() > MAX_PART_FEATURES {
            return Err(Fail::Part(format!(
                "the part needs more than {MAX_PART_FEATURES} features"
            )));
        }
        if self.generated.contains(&id) {
            return Err(Fail::Freeze(
                "it is generated by a joint builder whose sizes are derived".to_string(),
            ));
        }
        let input = |i: usize| {
            shape.inputs.get(i).copied().ok_or_else(|| {
                Fail::from(internal(
                    format!(
                        "{} #{} has no input {i}",
                        shape_kind_name(&shape.kind),
                        id.0
                    ),
                    span,
                ))
            })
        };
        use ShapeField as F;
        match &shape.kind {
            ShapeKind::Axis => Err(internal(
                format!("shape #{} is a construction datum, not a body", id.0),
                span,
            )
            .into()),
            ShapeKind::Box { .. } => {
                let shape = Primitive::Box {
                    x: self.s(id, F::Dx)?,
                    y: self.s(id, F::Dy)?,
                    z: self.s(id, F::Dz)?,
                };
                Ok(vec![self.primitive(id, shape)])
            }
            ShapeKind::Cylinder { .. } => {
                let shape = Primitive::Cylinder {
                    diameter: self.s(id, F::Diameter)?,
                    height: self.s(id, F::Height)?,
                };
                Ok(vec![self.primitive(id, shape)])
            }
            ShapeKind::Cone { .. } => {
                let shape = Primitive::Cone {
                    base_diameter: self.s(id, F::BaseDiameter)?,
                    top_diameter: self.s(id, F::TopDiameter)?,
                    height: self.s(id, F::Height)?,
                };
                Ok(vec![self.primitive(id, shape)])
            }
            ShapeKind::Sphere { .. } => {
                let shape = Primitive::Sphere {
                    diameter: self.s(id, F::Diameter)?,
                };
                Ok(vec![self.primitive(id, shape)])
            }
            ShapeKind::Revolve { .. } => {
                let (w, h, angle) = (
                    self.s(id, F::Width)?,
                    self.s(id, F::Height)?,
                    self.s(id, F::Angle)?,
                );
                let z = self.mm(0.0)?;
                let curve = Curve::Rect {
                    corner: P2 { u: z, v: z },
                    width: w,
                    height: h,
                };
                let sk = self.sketch(id, " section", SketchPlane::Base(BasePlane::XZ), curve);
                Ok(vec![self.revolve(id, sk, angle)])
            }
            ShapeKind::RevolveProfile { profile, .. } => {
                let angle = self.s(id, F::Angle)?;
                let off = self.s(id, F::AxisOffset)?;
                let curve = self.profile_curve(*profile, span)?;
                // datum re-seats the profile with its axis on +Z (u = x + axis_offset,
                // v = y) and turns a profile on the far side half a revolution, so every
                // revolution starts in the +X half-plane (`revolve_profile`).
                let (lo, hi) = self.u_range(&curve);
                let offv = self.val(off);
                let flip = hi + offv <= 1e-6 && lo + offv < -1e-6;
                let curve = self.shift_u(curve, off, flip)?;
                let sk = self.sketch(id, " section", SketchPlane::Base(BasePlane::XZ), curve);
                Ok(vec![self.revolve(id, sk, angle)])
            }
            ShapeKind::Extrude { profile, .. } => {
                let height = self.s(id, F::Height)?;
                if let Some(Profile::Text(text)) = design.profiles.get(profile.0) {
                    return self.letters(id, *profile, text, height);
                }
                let curve = self.profile_curve(*profile, span)?;
                let sk = self.sketch(id, " profile", SketchPlane::Base(BasePlane::XY), curve);
                let b = self.new_body(id);
                self.feat(
                    id,
                    "",
                    FeatureKind::Extrude {
                        profile: sk,
                        distance: height,
                        direction: ExtentDirection::Positive,
                        op: BodyOp::New(b),
                    },
                );
                Ok(vec![b])
            }
            ShapeKind::Thicken { .. } => {
                let sheet = self.lower_one(input(0)?, "surface patch")?;
                let thickness = self.s(id, F::Distance)?;
                let body = self.new_body(id);
                self.feat(
                    id,
                    "",
                    FeatureKind::Thicken {
                        sheet,
                        thickness,
                        body,
                    },
                );
                Ok(vec![body])
            }
            ShapeKind::Stitch => {
                let sheets = shape
                    .inputs
                    .iter()
                    .map(|&patch| self.lower_one(patch, "stitch surface"))
                    .collect::<R<Vec<_>>>()?;
                let body = self.new_body(id);
                self.feat(id, "", FeatureKind::Stitch { sheets, body });
                Ok(vec![body])
            }
            ShapeKind::SweepSections { .. } => Err(Fail::Freeze(
                "a varying sweep needs multiple sections on a guided spine".to_string(),
            )),
            ShapeKind::SurfacePatch { .. } | ShapeKind::TrimSurface { .. } => {
                self.surface_patch(id)
            }
            ShapeKind::PlacedLoft { .. } => Err(Fail::Freeze(
                "independently placed loft sections need general sketch frames".to_string(),
            )),
            ShapeKind::Loft { profiles, .. } => {
                if let Some(why) = loft_skin_differs(self.cx.design(), profiles) {
                    return Err(Fail::Freeze(why));
                }
                let height = self.s(id, F::Height)?;
                let n = profiles.len();
                if n < 2 {
                    return Err(internal("a loft with fewer than 2 sections", span).into());
                }
                let mut sections = Vec::with_capacity(n);
                for (k, &pid) in profiles.iter().enumerate() {
                    let curve = self.profile_curve(pid, span)?;
                    let plane = if k == 0 {
                        SketchPlane::Base(BasePlane::XY)
                    } else {
                        // datum: `height * k / (n - 1)`.
                        let kk = self.k(k as f64)?;
                        let m = self.mul(height, kk)?;
                        let d = self.k((n - 1) as f64)?;
                        let distance = self.div(m, d)?;
                        SketchPlane::Offset {
                            base: BasePlane::XY,
                            distance,
                        }
                    };
                    sections.push(self.sketch(id, &format!(" section {k}"), plane, curve));
                }
                let b = self.new_body(id);
                self.feat(
                    id,
                    "",
                    FeatureKind::Loft {
                        sections,
                        op: BodyOp::New(b),
                    },
                );
                Ok(vec![b])
            }
            ShapeKind::Sweep { profile, path } => {
                let design = self.cx.design();
                if let Some(Path::Helix { .. }) = design.paths.get(path.0) {
                    if !self.threads.contains(&id) {
                        return Err(Fail::Freeze(
                            "a helix sweep that is no printed thread: Fusion's sweep along a \
                             helix misses a large or steep section (the funnel ramp: 9120 vs \
                             13469 mm³, measured 2026-12-02) — only a thread's groove is exact"
                                .to_string(),
                        ));
                    }
                    // datum's helix sweep: the profile is the helix's AXIAL section, drawn
                    // on XZ (u = x radially outward, v = y along the axis), swept by the
                    // screw motion about the axis through (-radius, 0, 0).
                    let helix = Curve::Helix {
                        radius: self.pathf(*path, PathField::Radius)?,
                        pitch: self.pathf(*path, PathField::Pitch)?,
                        turns: self.pathf(*path, PathField::Turns)?,
                    };
                    let curve = self.profile_curve(*profile, span)?;
                    let ps = self.sketch(id, " profile", SketchPlane::Base(BasePlane::XZ), curve);
                    let pa = self.sketch(id, " path", SketchPlane::Base(BasePlane::XY), helix);
                    let b = self.new_body(id);
                    self.feat(
                        id,
                        "",
                        FeatureKind::Sweep {
                            profile: ps,
                            path: pa,
                            op: BodyOp::New(b),
                        },
                    );
                    return Ok(vec![b]);
                }
                match design.paths.get(path.0) {
                    Some(Path::Arc { .. }) => {}
                    Some(Path::Segments { segments, .. }) => {
                        return self.segment_sweep(id, *profile, *path, segments, span);
                    }
                    Some(Path::Sub { base, .. })
                        if matches!(design.paths.get(base.0), Some(Path::Segments { .. })) =>
                    {
                        return Err(Fail::Freeze(
                            "a sub_path is cut out of its segment_path by arc length: which \
                             lines and arcs it holds changes with the parameters"
                                .to_string(),
                        ));
                    }
                    _ => {
                        return Err(Fail::Freeze(
                            "a point-path sweep has no exact parametric sweep (a fitted spline \
                             is another curve than datum's point path)"
                                .to_string(),
                        ));
                    }
                }
                let r = self.pathf(*path, PathField::Radius)?;
                let a = self.pathf(*path, PathField::Angle)?;
                if self.val(a) >= TAU - 1e-9 {
                    return Err(Fail::Freeze(
                        "a full-turn arc path is a closed circle, which no three-point arc \
                         can carry"
                            .to_string(),
                    ));
                }
                // datum's spine (`OcctCtx::sweep`): the exact arc in the X-Z plane from
                // the origin through (r(1 - cos a/2), r sin a/2) to (r(1 - cos a), r sin a).
                let point = |p: &mut Self, t: ExprId| -> R<P2> {
                    let c = p.call(Func::Cos, &[t])?;
                    let s = p.call(Func::Sin, &[t])?;
                    let one = p.k(1.0)?;
                    let omc = p.sub(one, c)?;
                    Ok(P2 {
                        u: p.mul(r, omc)?,
                        v: p.mul(r, s)?,
                    })
                };
                let half = self.k(0.5)?;
                let ha = self.mul(a, half)?;
                let mid = point(self, ha)?;
                let to = point(self, a)?;
                let z = self.mm(0.0)?;
                let chain = Curve::Chain {
                    start: P2 { u: z, v: z },
                    segments: vec![Segment::Arc {
                        mid,
                        to,
                        radius: ARC_RADIUS.then_some(r),
                    }],
                };
                let curve = self.profile_curve(*profile, span)?;
                let ps = self.sketch(id, " profile", SketchPlane::Base(BasePlane::XY), curve);
                let pa = self.sketch(id, " path", SketchPlane::Base(BasePlane::XZ), chain);
                let b = self.new_body(id);
                self.feat(
                    id,
                    "",
                    FeatureKind::Sweep {
                        profile: ps,
                        path: pa,
                        op: BodyOp::New(b),
                    },
                );
                Ok(vec![b])
            }
            ShapeKind::Translate { .. } => {
                let bodies = self.lower(input(0)?)?;
                let offset = [self.s(id, F::Dx)?, self.s(id, F::Dy)?, self.s(id, F::Dz)?];
                if offset.iter().all(|e| self.is_zero_const(*e)) {
                    return Ok(bodies);
                }
                self.feat(
                    id,
                    "",
                    FeatureKind::Move {
                        bodies: bodies.clone(),
                        motion: Motion::Translate { offset },
                    },
                );
                Ok(bodies)
            }
            ShapeKind::Rotate { .. } => {
                let bodies = self.lower(input(0)?)?;
                let axis = [self.s(id, F::Ax)?, self.s(id, F::Ay)?, self.s(id, F::Az)?];
                let angle = self.s(id, F::Angle)?;
                if self.is_zero_const(angle) {
                    return Ok(bodies);
                }
                self.feat(
                    id,
                    "",
                    FeatureKind::Move {
                        bodies: bodies.clone(),
                        motion: Motion::Rotate { axis, angle },
                    },
                );
                Ok(bodies)
            }
            ShapeKind::Mirror { .. } => {
                let normal = [self.s(id, F::Nx)?, self.s(id, F::Ny)?, self.s(id, F::Nz)?];
                let n = normal.map(|e| self.val(e));
                let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                if !(0..3).any(|i| len > 0.0 && (n[i] / len).abs() > 1.0 - 1e-12) {
                    return Err(Fail::Freeze(
                        "its mirror plane is no origin plane (the normal is not along X, Y \
                         or Z)"
                            .to_string(),
                    ));
                }
                let bodies = self.lower(input(0)?)?;
                for &b in &bodies {
                    self.feat(id, "", FeatureKind::Mirror { body: b, normal });
                }
                Ok(bodies)
            }
            ShapeKind::Fillet { .. } | ShapeKind::Chamfer { .. } => {
                let fillet = matches!(shape.kind, ShapeKind::Fillet { .. });
                let size = if fillet {
                    self.s(id, F::Radius)?
                } else {
                    self.s(id, F::Distance)?
                };
                let b = self.lower_one(input(0)?, "solid")?;
                self.round(id, b, fillet, EdgeSelection::All, size);
                Ok(vec![b])
            }
            ShapeKind::FilletEdges { edges, .. } | ShapeKind::ChamferEdges { edges, .. } => {
                let fillet = matches!(shape.kind, ShapeKind::FilletEdges { .. });
                let size = if fillet {
                    self.s(id, F::Radius)?
                } else {
                    self.s(id, F::Distance)?
                };
                let base = input(0)?;
                let leaf = strip_transforms(design, base);
                let imported = matches!(
                    design.shapes.get(leaf.0).map(|s| &s.kind),
                    Some(ShapeKind::ImportedSolid { .. })
                );
                let selection = if imported && edges.tag == "all" {
                    EdgeSelection::All
                } else {
                    EdgeSelection::Keys(self.edge_keys(base, &edges.tag, span)?)
                };
                let b = self.lower_one(base, "solid")?;
                self.round(id, b, fillet, selection, size);
                Ok(vec![b])
            }
            ShapeKind::Shell { open, .. } => {
                let thickness = self.s(id, F::Thickness)?;
                let base = input(0)?;
                let mut keys: Vec<FaceKey> = Vec::new();
                let mut seen: Vec<[i64; 3]> = Vec::new();
                for r in open {
                    if r.kind != SubShapeKind::Face {
                        return Err(internal("shell with an edge reference", span).into());
                    }
                    for (k, n) in self.face_keys(base, &r.tag, span)? {
                        if !seen.contains(&n) {
                            seen.push(n);
                            keys.push(k);
                        }
                    }
                }
                let b = self.lower_one(base, "solid")?;
                self.feat(
                    id,
                    "",
                    FeatureKind::Shell {
                        body: b,
                        open: keys,
                        thickness,
                    },
                );
                Ok(vec![b])
            }
            ShapeKind::BoreHole { .. } => self.bore_hole(id, input(0)?, span),
            ShapeKind::Union => {
                self.identity_members(id, "union")?;
                let mut out = Vec::new();
                for &m in &shape.inputs {
                    out.extend(self.lower(m)?);
                }
                Ok(out)
            }
            ShapeKind::Fuse => {
                self.identity_members(id, "fuse")?;
                let mut all = Vec::new();
                for &m in &shape.inputs {
                    all.extend(self.lower(m)?);
                }
                // The others join the first body that is one solid: a union has no order.
                let one = all.iter().position(|b| !self.groups.contains(b));
                let Some(one) = one else {
                    return Err(Fail::Freeze(
                        "none of its members is one solid (each is a pattern or a text)"
                            .to_string(),
                    ));
                };
                let target = all.remove(one);
                if !all.is_empty() {
                    self.combine(id, target, all, CombineOp::Join);
                }
                Ok(vec![target])
            }
            ShapeKind::Cut => {
                let target = self.lower_one(input(0)?, "base")?;
                let tools = self.lower(input(1)?)?;
                self.combine(id, target, tools, CombineOp::Cut);
                Ok(vec![target])
            }
            ShapeKind::CutOpt => {
                let (base, tool) = (input(0)?, input(1)?);
                if !self.cut_opt_hits(base, tool, span)? {
                    // datum keeps the base unchanged (W0491): the tool is not built. Whether
                    // it misses moves with the base's parameters as much as the tool's (a
                    // fixed cutter beside a parameterised plate).
                    let deps = self.cx.subtrees_params(&[base, tool]);
                    let deps: Vec<&str> = deps.iter().map(String::as_str).collect();
                    self.fixed_feature(
                        &format!("cut_opt #{}", id.0),
                        &deps,
                        "its tool misses the base at export, so it is not applied (a change \
                         that makes it reach the base needs a re-export)",
                        span,
                    );
                    return self.lower(base);
                }
                let target = self.lower_one(base, "base")?;
                let tools = self.lower(tool)?;
                self.combine(id, target, tools, CombineOp::Cut);
                Ok(vec![target])
            }
            ShapeKind::Intersect => {
                let target = self.lower_one(input(0)?, "first operand")?;
                let tool = self.lower_one(input(1)?, "second operand")?;
                self.combine(id, target, vec![tool], CombineOp::Intersect);
                Ok(vec![target])
            }
            ShapeKind::LinearPattern { .. } => {
                let count = self.s(id, F::Count)?;
                let spacing = self.s(id, F::Spacing)?;
                let bodies = self.lower(input(0)?)?;
                if self.is_const_one(count) {
                    return Ok(bodies);
                }
                for &b in &bodies {
                    self.feat(
                        id,
                        "",
                        FeatureKind::Pattern {
                            of: PatternOf::Bodies(b),
                            layout: PatternLayout::Linear {
                                direction: Axis::Z,
                                count,
                                spacing,
                            },
                        },
                    );
                    self.groups.insert(b);
                }
                Ok(bodies)
            }
            ShapeKind::CircularPattern { .. } => {
                let count = self.s(id, F::Count)?;
                let radius = self.s(id, F::Radius)?;
                let bodies = self.lower(input(0)?)?;
                // datum: every copy is the base moved +X by the radius, then turned
                // k·2π/count about +Z.
                let z = self.mm(0.0)?;
                self.feat(
                    id,
                    " arm",
                    FeatureKind::Move {
                        bodies: bodies.clone(),
                        motion: Motion::Translate {
                            offset: [radius, z, z],
                        },
                    },
                );
                if self.is_const_one(count) {
                    return Ok(bodies);
                }
                let angle = self.c(Quantity::rad(TAU))?;
                for &b in &bodies {
                    self.feat(
                        id,
                        "",
                        FeatureKind::Pattern {
                            of: PatternOf::Bodies(b),
                            layout: PatternLayout::Circular {
                                axis: Axis::Z,
                                count,
                                angle,
                            },
                        },
                    );
                    self.groups.insert(b);
                }
                Ok(bodies)
            }
            ShapeKind::Gear { .. } => Err(Fail::Freeze(
                "an involute gear has no parametric feature form".to_string(),
            )),
            ShapeKind::ImportedSolid { .. } | ShapeKind::ImportedAssembly { .. } => Err(
                Fail::Freeze("imported geometry is a fixed body".to_string()),
            ),
            ShapeKind::PocketToFit { .. } => Err(Fail::Freeze(
                "a `pocket_to_fit` is sized from the imported part's measured mate".to_string(),
            )),
            ShapeKind::InsertionBevel { .. } => Err(Fail::Freeze(
                "an insertion bevel is sized from the imported part's measured mate".to_string(),
            )),
            ShapeKind::InsertionChannel { .. } => Err(Fail::Freeze(
                "an insertion channel is the offset sweep of the seated insert".to_string(),
            )),
            ShapeKind::SweptVolume { .. } => Err(Fail::Freeze(
                "a swept volume is built from the moving part's visible faces".to_string(),
            )),
            ShapeKind::FilletIn { .. } | ShapeKind::ChamferIn { .. } => Err(Fail::Freeze(
                "a region-selected round picks its edges on the kernel's geometry".to_string(),
            )),
            ShapeKind::Opaque => Err(internal("an opaque shape has no geometry", span).into()),
        }
    }

    // ---- features ------------------------------------------------------------------

    fn bodies_len(&self) -> usize {
        self.cx
            .builder
            .model()
            .component(self.comp)
            .map_or(0, |c| c.bodies.len())
    }

    fn surface_patch(&mut self, root: ShapeId) -> R<Vec<BodyId>> {
        let design = self.cx.design();
        let mut patch = root;
        let mut trims = Vec::new();
        // Keep only the final trimmed sheet. Defining intermediate sheets would leave
        // unwanted bodies in a component, especially when this input is later thickened.
        let net = loop {
            let shape = &design.shapes[patch.0];
            match &shape.kind {
                ShapeKind::TrimSurface { .. } => {
                    let mut bound = |i| self.s(patch, ShapeField::TrimBound(i));
                    trims.push([bound(0)?, bound(1)?, bound(2)?, bound(3)?]);
                    patch = *shape
                        .inputs
                        .first()
                        .ok_or_else(|| internal("trimmed surface has no base", shape.span))?;
                }
                ShapeKind::SurfacePatch { net } => break net,
                _ => return Err(Fail::Freeze("trimmed sheet has no control net".into())),
            }
        };
        trims.reverse();
        let net = net
            .iter()
            .enumerate()
            .map(|(row, points)| {
                points
                    .iter()
                    .enumerate()
                    .map(|(col, _)| {
                        let mut pole =
                            |coord| self.s(patch, ShapeField::PatchPole { row, col, coord });
                        Ok([pole(Coord::X)?, pole(Coord::Y)?, pole(Coord::Z)?])
                    })
                    .collect::<R<Vec<_>>>()
            })
            .collect::<R<Vec<_>>>()?;
        let span = design.shapes[root.0].span;
        let default_sheet = self.cx.describe_shape(root, span)?;
        let free = self.cx.subtree_params(root);
        // Sheet B-reps remain fixed in Fusion. In addition to free drivers, a
        // named derived expression can be edited directly in the open document.
        let model = self.cx.builder.model();
        let mut pending: Vec<_> = net
            .iter()
            .flatten()
            .flatten()
            .chain(trims.iter().flatten())
            .copied()
            .collect();
        let mut seen = BTreeSet::new();
        while let Some(expr) = pending.pop() {
            if seen.insert(expr) {
                if let Some(node) = model.arena.get(expr) {
                    node.node.for_each_operand(|child| pending.push(child));
                }
            }
        }
        let fixed_drivers: Vec<_> = model
            .params
            .iter()
            .filter(|p| {
                !p.structural
                    && match p.role {
                        ParamRole::Free { .. } => free.contains(&p.name),
                        ParamRole::Derived { expr } => {
                            seen.contains(&expr)
                                && !matches!(
                                    model.arena.get(expr).map(|n| &n.node),
                                    Some(Node::Const(_))
                                )
                        }
                    }
            })
            .map(|p| p.name.clone())
            .collect();
        if !fixed_drivers.is_empty() {
            self.cx.diagnostics.push(Diagnostic::warning(format!(
                "Fusion fixes the NURBS sheet in its base feature. Re-export after changing its control net or trim parameter(s): {}",
                fixed_drivers.join(", ")
            ), span).with_code("W0910"));
        }
        let body = self.new_body(root);
        self.feat(
            root,
            "",
            FeatureKind::SurfacePatch {
                body,
                net,
                trims,
                fixed_drivers,
                default_sheet,
            },
        );
        Ok(vec![body])
    }

    fn features_len(&self) -> usize {
        self.cx
            .builder
            .model()
            .component(self.comp)
            .map_or(0, |c| c.features.len())
    }

    /// `box_2`, `cut_1`, … — a shape's body / feature name stem: its kind and its number
    /// among the shapes of that kind THIS part names, in the order it names them — never the
    /// design-wide shape id, so a shape added to another part renames nothing here (a part's
    /// document keeps its timeline, FUSION.md §14.3).
    fn name_for(&mut self, id: ShapeId) -> String {
        if let Some(n) = self.names.get(&id) {
            return n.clone();
        }
        let kind = self
            .cx
            .design()
            .shapes
            .get(id.0)
            .map(|s| shape_kind_name(&s.kind))
            .unwrap_or_else(|| "shape".to_string());
        let n = self.kinds.entry(kind.clone()).or_insert(0);
        *n += 1;
        let name = format!("{kind}_{n}");
        self.names.insert(id, name.clone());
        name
    }

    /// A printed thread's plain solid (the plain view's, [`datum_core::printed_thread::plain_view`]):
    /// the screw a cylinder on `d` from `z = 0` to its length, the hole cutter a cylinder on
    /// the ISO minor diameter `D1` from one pitch outside the entry to its depth.
    fn plain_thread(&mut self, id: ShapeId, t: &datum_core::ir::ThreadFeature) -> R<Vec<BodyId>> {
        let r = datum_core::printed_thread::radii_of(
            datum_core::printed_thread::feature_kind(t),
            datum_core::printed_thread::Basis::Iso,
            t.d,
            t.pitch,
        );
        let hole = t.kind == datum_core::ir::ThreadKind::Hole;
        let (diameter, height) = if hole {
            (2.0 * r.bottom, t.length + t.pitch)
        } else {
            (2.0 * r.major, t.length)
        };
        let shape = Primitive::Cylinder {
            diameter: self.mm(diameter)?,
            height: self.mm(height)?,
        };
        let b = self.primitive(id, shape);
        if hole {
            let offset = [self.mm(0.0)?, self.mm(0.0)?, self.mm(-t.pitch)?];
            self.feat(
                id,
                " entry",
                FeatureKind::Move {
                    bodies: vec![b],
                    motion: Motion::Translate { offset },
                },
            );
        }
        Ok(vec![b])
    }

    fn new_body(&mut self, id: ShapeId) -> BodyId {
        let stem = self.name_for(id);
        let name = self.cx.unique_name(self.comp, &stem, false);
        self.cx.builder.body(self.comp, &name)
    }

    fn feat(&mut self, id: ShapeId, suffix: &str, kind: FeatureKind) -> FeatureId {
        let base = format!("{}{suffix}", self.name_for(id));
        let name = self.cx.unique_name(self.comp, &base, true);
        self.cx.builder.feature(self.comp, &name, kind)
    }

    fn sketch(&mut self, id: ShapeId, suffix: &str, plane: SketchPlane, c: Curve) -> FeatureId {
        self.feat(id, suffix, FeatureKind::Sketch(Sketch::new(plane, vec![c])))
    }

    fn primitive(&mut self, id: ShapeId, shape: Primitive) -> BodyId {
        let body = self.new_body(id);
        self.feat(id, "", FeatureKind::Primitive { shape, body });
        body
    }

    fn revolve(&mut self, id: ShapeId, profile: FeatureId, angle: ExprId) -> BodyId {
        let b = self.new_body(id);
        self.feat(
            id,
            "",
            FeatureKind::Revolve {
                profile,
                axis: Axis::Z,
                angle,
                op: BodyOp::New(b),
            },
        );
        b
    }

    fn round(
        &mut self,
        id: ShapeId,
        body: BodyId,
        fillet: bool,
        edges: EdgeSelection,
        size: ExprId,
    ) {
        let kind = if fillet {
            FeatureKind::Fillet {
                body,
                edges,
                radius: size,
            }
        } else {
            FeatureKind::Chamfer {
                body,
                edges,
                distance: size,
            }
        };
        self.feat(id, "", kind);
    }

    fn combine(&mut self, id: ShapeId, target: BodyId, tools: Vec<BodyId>, op: CombineOp) {
        for t in &tools {
            self.groups.remove(t);
        }
        self.feat(
            id,
            "",
            FeatureKind::Combine {
                target,
                tools,
                op,
                keep_tools: false,
            },
        );
    }

    /// Name the part's final bodies after the component.
    fn name_roots(&mut self, bodies: &[BodyId], name: &str) {
        let one = bodies.len() == 1;
        for (i, &b) in bodies.iter().enumerate() {
            let want = if one {
                name.to_string()
            } else {
                format!("{name}_{}", i + 1)
            };
            let taken = self
                .cx
                .builder
                .model()
                .component(self.comp)
                .is_some_and(|c| {
                    c.bodies
                        .iter()
                        .enumerate()
                        .any(|(j, n)| j != b.0 && *n == want)
                });
            if !taken {
                self.cx.builder.rename_body(self.comp, b, &want);
            }
        }
    }

    /// Every member of the union / fuse `id` must sit where it was built (no connector
    /// placement) — else the whole part is frozen exactly as datum places it.
    fn identity_members(&mut self, id: ShapeId, what: &str) -> R<()> {
        let identity = |t: datum_core::assembly::Transform| {
            let i = datum_core::assembly::Transform::IDENTITY;
            t.trans.iter().all(|v| *v == 0.0)
                && (0..3).all(|r| (0..3).all(|c| (t.rot[r][c] - i.rot[r][c]).abs() <= 1e-12))
        };
        if self.cx.member_transforms(self.root, id).all(identity) {
            Ok(())
        } else {
            Err(Fail::Part(format!(
                "a {what} member is placed by a connector (a solved pose, not a feature)"
            )))
        }
    }

    /// Whether `cut_opt(base, tool)`'s tool removes material — decided by datum's own
    /// decision ([`geom::cut_effect`]).
    fn cut_opt_hits(&mut self, base: ShapeId, tool: ShapeId, span: Span) -> R<bool> {
        let design = self.cx.design();
        let backend = &mut *self.cx.backend;
        let (b, _) = geom::lower_shape_to(design, backend, base)?;
        let (t, _) = geom::lower_shape_to(design, backend, tool)?;
        let r = backend.cut(b, t).map_err(|e| e.into_diagnostic(span))?;
        Ok(geom::cut_effect(backend, b, t, r) != geom::CutEffect::Missed)
    }

    /// `bore_hole(blank, d)`: datum's cutter is a cylinder of the bore spanning the
    /// blank's on-axis `+Z` interval plus `max(1mm, 10 %)` at each end — a flat-bottomed
    /// `Hole` from the cutter's top down its length.
    fn bore_hole(&mut self, id: ShapeId, blank: ShapeId, span: Span) -> R<Vec<BodyId>> {
        let (z0, z1) = self.z_interval(blank, span)?;
        let bore = self.s(id, ShapeField::Bore)?;
        let b = self.lower_one(blank, "blank")?;
        let height = self.sub(z1, z0)?;
        let tenth = self.k(0.1)?;
        let h10 = self.mul(height, tenth)?;
        let one = self.mm(1.0)?;
        let margin = self.call(Func::Max, &[one, h10])?;
        let two = self.k(2.0)?;
        let m2 = self.mul(two, margin)?;
        let depth = self.add(height, m2)?;
        let low = self.sub(z0, margin)?;
        let top = self.add(low, depth)?;
        let z = self.mm(0.0)?;
        self.feat(
            id,
            "",
            FeatureKind::Hole(Hole {
                body: b,
                plane: SketchPlane::Offset {
                    base: BasePlane::XY,
                    distance: top,
                },
                at: P2 { u: z, v: z },
                diameter: bore,
                extent: HoleExtent::Blind(depth),
                kind: HoleKind::Simple,
                tip_angle: None,
            }),
        );
        Ok(vec![b])
    }

    /// The blank's on-axis `+Z` interval as expressions — `history::shape_z_interval`,
    /// symbolically (checked against it at the default point).
    fn z_interval(&mut self, blank: ShapeId, span: Span) -> R<(ExprId, ExprId)> {
        let design = self.cx.design();
        let Some((n0, n1)) = datum_core::history::shape_z_interval(design, blank) else {
            return Err(Fail::Freeze(
                "its blank has no on-axis extent the IR knows".to_string(),
            ));
        };
        let mut shift = self.mm(0.0)?;
        let mut cur = blank;
        for _ in 0..=design.shapes.len() {
            let s = design
                .shapes
                .get(cur.0)
                .ok_or_else(|| Fail::from(internal("dangling bore_hole blank", span)))?;
            let height = match &s.kind {
                ShapeKind::Cylinder { .. } | ShapeKind::Cone { .. } => {
                    Some(self.s(cur, ShapeField::Height)?)
                }
                ShapeKind::Gear { .. } => Some(self.s(cur, ShapeField::Width)?),
                ShapeKind::Box { .. } => Some(self.s(cur, ShapeField::Dz)?),
                ShapeKind::Translate { .. } => {
                    let dz = self.s(cur, ShapeField::Dz)?;
                    shift = self.add(shift, dz)?;
                    None
                }
                ShapeKind::BoreHole { .. } | ShapeKind::Rotate { .. } => None,
                _ => return Err(internal("bore_hole blank interval mismatch", span).into()),
            };
            if let Some(h) = height {
                let top = self.add(shift, h)?;
                let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0);
                if !(close(self.val(shift), n0) && close(self.val(top), n1)) {
                    return Err(internal("bore_hole blank interval mismatch", span).into());
                }
                return Ok((shift, top));
            }
            cur = *s
                .inputs
                .first()
                .ok_or_else(|| Fail::from(internal("bore_hole blank without input", span)))?;
        }
        Err(internal("bore_hole blank chain too long", span).into())
    }

    // ---- segment paths -----------------------------------------------------------------

    /// `sweep(profile, segment_path(…))`: every planar run ([`PathRun`]) swept in its own frame
    /// and moved into place, then joined on the sections they share.
    fn segment_sweep(
        &mut self,
        id: ShapeId,
        profile: ProfileId,
        path: PathId,
        segments: &[PathSegment],
        span: Span,
    ) -> R<Vec<BodyId>> {
        let runs = self.path_runs(id, path, segments, span)?;
        let curve = self.profile_curve(profile, span)?;
        let origin = self.mm(0.0)?;
        let start = P2 {
            u: origin,
            v: origin,
        };
        let (zero, one) = (self.k(0.0)?, self.k(1.0)?);
        let mut bodies = Vec::with_capacity(runs.len());
        for run in runs {
            // On YZ u is left of travel, v up and the normal the tangent: the profile's frame.
            let section = SketchPlane::Base(BasePlane::YZ);
            let profile = self.sketch(id, " profile", section, curve.clone());
            let plane = SketchPlane::Base(run.plane.unwrap_or(BasePlane::XY));
            let chain = Curve::Chain {
                start,
                segments: run.segments,
            };
            let path = self.sketch(id, " path", plane, chain);
            let b = self.new_body(id);
            let op = BodyOp::New(b);
            self.feat(id, "", FeatureKind::Sweep { profile, path, op });
            if !self.is_zero_const(run.heading) {
                let motion = Motion::Rotate {
                    axis: [zero, zero, one],
                    angle: run.heading,
                };
                let bodies = vec![b];
                self.feat(id, " heading", FeatureKind::Move { bodies, motion });
            }
            if !run.start.iter().all(|e| self.is_zero_const(*e)) {
                let motion = Motion::Translate { offset: run.start };
                let bodies = vec![b];
                self.feat(id, " start", FeatureKind::Move { bodies, motion });
            }
            bodies.push(b);
        }
        let Some((&target, tools)) = bodies.split_first() else {
            return Err(internal("a segment path without segments", span).into());
        };
        if !tools.is_empty() {
            self.combine(id, target, tools.to_vec(), CombineOp::Join);
        }
        Ok(vec![target])
    }

    /// The planar runs of segment path `path`, every number an expression of the authored ones.
    /// What datum refuses (`E0528`) and what would change a run's form is a guard.
    fn path_runs(
        &mut self,
        id: ShapeId,
        path: PathId,
        segments: &[PathSegment],
        span: Span,
    ) -> R<Vec<PathRun>> {
        let name = self.name_for(id);
        let level = self.c(Quantity::rad(0.0))?;
        let mut run = PathRun {
            plane: None,
            start: [
                self.pathf(path, PathField::Start(Coord::X))?,
                self.pathf(path, PathField::Start(Coord::Y))?,
                self.pathf(path, PathField::Start(Coord::Z))?,
            ],
            heading: self.pathf(path, PathField::Heading)?,
            segments: Vec::new(),
            at: Vec::new(),
            dir: level,
        };
        let mut runs = Vec::new();
        for (index, s) in segments.iter().enumerate() {
            let size = self.pathf(path, PathField::SegmentSize { index })?;
            let site = format!("segment {index} of its path");
            let least = clear_of(self.val(size), 0.0, 1e-4);
            let least = self.mm(least)?;
            self.hold(
                (size, CmpOp::Gt, least),
                format!("{name}: {site} has a positive size"),
                span,
            );
            let (plane, limit) = match s.shape {
                SegmentShape::Line => {
                    let (sin, cos) = (
                        self.trig(Func::Sin, run.dir)?,
                        self.trig(Func::Cos, run.dir)?,
                    );
                    run.at = self.further(&run.at, size, (cos, sin))?;
                    let to = self.sum_of(&run.at)?;
                    run.segments.push(Segment::Line { to });
                    continue;
                }
                SegmentShape::Turn { .. } => (BasePlane::XY, 360.0),
                // (`SegmentPath` refuses a grade of 89°.)
                SegmentShape::Bend { .. } => (BasePlane::XZ, 89.0),
            };
            let transition = self.pathf(path, PathField::SegmentTransition { index })?;
            if !self.is_zero_const(transition) {
                return Err(Fail::Freeze(if self.val(transition) == 0.0 {
                    format!(
                        "the transition of {site} is 0 now but follows a parameter, and any \
                         other length is a clothoid, which no sketch curve is exactly"
                    )
                } else {
                    format!(
                        "the transition of {site} is a clothoid, which no sketch curve is \
                         exactly (a fitted spline is another curve)"
                    )
                }));
            }
            let angle = self.pathf(path, PathField::SegmentAngle { index })?;
            if self.val(angle).abs() >= TAU - 1e-9 {
                return Err(Fail::Freeze(format!(
                    "{site} is a full turn, a closed circle, which no three-point arc can carry"
                )));
            }
            if run.plane.is_some_and(|p| p != plane) {
                let next = self.next_run(&run, &name, span)?;
                runs.push(std::mem::replace(&mut run, next));
            }
            run.plane = Some(plane);
            // The sign is the angle's at export, so the angle has to keep it.
            let sign = self.val(angle).signum();
            let half = self.k(0.5)?;
            let half = self.mul(angle, half)?;
            let middle = self.add(run.dir, half)?;
            let end = self.turned(run.dir, angle)?;
            let mid = self.arc_to(&run, size, sign, middle)?;
            run.at = self.arc_to(&run, size, sign, end)?;
            run.dir = end;
            let (mid, to) = (self.sum_of(&mid)?, self.sum_of(&run.at)?);
            run.segments.push(Segment::Arc {
                mid,
                to,
                radius: None,
            });
            let (keeps, within) = if sign > 0.0 {
                (CmpOp::Gt, CmpOp::Lt)
            } else {
                (CmpOp::Lt, CmpOp::Gt)
            };
            let least = clear_of(self.val(angle).to_degrees(), 0.0, 1e-3);
            let least = self.c(Quantity::rad(least.to_radians()))?;
            self.hold(
                (angle, keeps, least),
                format!("{name}: {site} keeps the sense it has at export"),
                span,
            );
            let (what, note) = match plane {
                BasePlane::XY => (angle, "turns less than a full circle"),
                _ => (end, "stays below a grade of 89 degrees"),
            };
            let limit = clear_of(self.val(what).to_degrees(), sign * limit, 1e-3);
            let limit = self.c(Quantity::rad(limit.to_radians()))?;
            self.hold(
                (what, within, limit),
                format!("{name}: {site} {note}"),
                span,
            );
        }
        runs.push(run);
        for (n, run) in runs.iter().enumerate() {
            let points = run.segments.iter().flat_map(|s| match s {
                Segment::Line { to } => vec![to.u, to.v],
                Segment::Arc { mid, to, .. } => vec![mid.u, mid.v, to.u, to.v],
            });
            let arena = &self.cx.builder.model().arena;
            let mut left = MAX_RUN_TEXT;
            for e in points.chain(run.start) {
                left = left.saturating_sub(arena.display_limited(e, left).len() + 25);
                if left == 0 {
                    return Err(Fail::Freeze(format!(
                        "its path is too long for one sketch of a script (planar run {n}: more than \
                         {MAX_RUN_TEXT} characters of coordinates)"
                    )));
                }
            }
        }
        Ok(runs)
    }

    /// The run after `run`, which has to end level.
    fn next_run(&mut self, run: &PathRun, name: &str, span: Span) -> R<PathRun> {
        let level = self.c(Quantity::rad(0.0))?;
        let at = self.sum_of(&run.at)?;
        let (sin, cos) = (
            self.trig(Func::Sin, run.heading)?,
            self.trig(Func::Cos, run.heading)?,
        );
        let [x, y, z] = run.start;
        // Its end: `u` ahead of its start and `v` to the left (level ground) or up.
        let ahead = self.along(P2 { u: x, v: y }, (cos, sin), at.u)?;
        let (start, heading) = if run.plane == Some(BasePlane::XZ) {
            self.hold(
                (run.dir, CmpOp::Eq, level),
                format!("{name}: its path is level where it turns"),
                span,
            );
            ([ahead.u, ahead.v, self.add(z, at.v)?], run.heading)
        } else {
            let left = (self.neg(sin)?, cos);
            let end = self.along(ahead, left, at.v)?;
            ([end.u, end.v, z], self.turned(run.heading, run.dir)?)
        };
        Ok(PathRun {
            plane: None,
            start,
            heading,
            segments: Vec::new(),
            at: Vec::new(),
            dir: level,
        })
    }

    /// Where an arc of `radius` from the end of `run`, to the left (up) for a positive `sign`,
    /// has the direction `dir`.
    fn arc_to(&mut self, run: &PathRun, radius: ExprId, sign: f64, dir: ExprId) -> R<Sum> {
        let (s0, c0) = (
            self.trig(Func::Sin, run.dir)?,
            self.trig(Func::Cos, run.dir)?,
        );
        let (s1, c1) = (self.trig(Func::Sin, dir)?, self.trig(Func::Cos, dir)?);
        let chord = if sign > 0.0 {
            (self.sub(s1, s0)?, self.sub(c0, c1)?)
        } else {
            (self.sub(s0, s1)?, self.sub(c1, c0)?)
        };
        self.further(&run.at, radius, chord)
    }

    /// The point `at` and `size` further along `way`.
    fn further(&mut self, at: &Sum, size: ExprId, way: (ExprId, ExprId)) -> R<Sum> {
        let mut at = at.clone();
        match at.iter_mut().find(|(s, _)| *s == size) {
            Some((_, sum)) => *sum = (self.add(sum.0, way.0)?, self.add(sum.1, way.1)?),
            None => at.push((size, way)),
        }
        Ok(at)
    }

    /// The coordinates of a [`Sum`].
    fn sum_of(&mut self, at: &Sum) -> R<P2> {
        let none = self.mm(0.0)?;
        let mut p = P2 { u: none, v: none };
        for &(size, way) in at {
            p = self.along(p, way, size)?;
        }
        Ok(p)
    }

    /// Direction `dir` turned by `angle`. A turn back by the very same expression, either way
    /// round, is exactly zero, as is what rounding leaves of a constant sum (datum's own 1e-12).
    fn turned(&mut self, dir: ExprId, angle: ExprId) -> R<ExprId> {
        let sum = self.add(dir, angle)?;
        if self.neg(dir)? == angle
            || self.neg(angle)? == dir
            || self.konst(sum).is_some_and(|q| q.value.abs() < 1e-12)
        {
            return self.c(Quantity::rad(0.0));
        }
        Ok(sum)
    }

    /// `f(angle)`, the zero of a constant quarter turn exact.
    fn trig(&mut self, f: Func, angle: ExprId) -> R<ExprId> {
        let v = self.call(f, &[angle])?;
        if self.konst(v).is_some_and(|q| q.value.abs() < 1e-15) {
            return self.c(Quantity::ratio(0.0));
        }
        Ok(v)
    }

    /// The exported features are datum's shape only while `lhs op rhs` holds, as it does at
    /// export: a guard of the model, unless no parameter moves it.
    fn hold(&mut self, (lhs, op, rhs): (ExprId, CmpOp, ExprId), note: String, span: Span) {
        let cond = Cond { op, lhs, rhs };
        if self.reads(lhs).is_empty() || self.guards.iter().any(|g| g.cond == cond) {
            return;
        }
        self.guards.push(ModelGuard {
            cond,
            outcome: true,
            structural: false,
            note,
            span: Some(span),
        });
    }

    // ---- §3 keys ---------------------------------------------------------------------

    /// The box under `base` (datum resolves tags on a primitive `box` only).
    fn box_dims(&mut self, base: ShapeId, span: Span) -> R<((f64, f64, f64), [ExprId; 3])> {
        let design = self.cx.design();
        match design.shapes.get(base.0).map(|s| &s.kind) {
            Some(ShapeKind::Box { dx, dy, dz }) => Ok((
                (dx.value, dy.value, dz.value),
                [
                    self.s(base, ShapeField::Dx)?,
                    self.s(base, ShapeField::Dy)?,
                    self.s(base, ShapeField::Dz)?,
                ],
            )),
            _ => Err(internal("a construction tag on a non-box solid", span).into()),
        }
    }

    /// The edge keys of tag `tag` of the box `base`: datum's own §3 resolution selects
    /// them; each becomes its catalog edge's midpoint as expressions of the box.
    fn edge_keys(&mut self, base: ShapeId, tag: &str, span: Span) -> R<Vec<EdgeKey>> {
        let (ext, [dx, dy, dz]) = self.box_dims(base, span)?;
        let resolved = match tag.strip_prefix("between:") {
            Some(rest) => {
                let (a, b) = rest.split_once(',').unwrap_or((rest, ""));
                geom::resolve_box_edge_between(Some(ext), a, b).unwrap_or_default()
            }
            None => geom::resolve_box_edge_tag(Some(ext), tag),
        };
        if resolved.is_empty() {
            return Err(internal(format!("edge tag `{tag}` resolves to nothing"), span).into());
        }
        let two = self.k(2.0)?;
        let z = self.mm(0.0)?;
        let (hx, hy, hz) = (self.div(dx, two)?, self.div(dy, two)?, self.div(dz, two)?);
        let (ex, ey, ez) = ext;
        let x = [1.0, 0.0, 0.0];
        let y = [0.0, 1.0, 0.0];
        let zz = [0.0, 0.0, 1.0];
        let e = |point: V3, direction: [f64; 3], at: (f64, f64, f64)| KeyEdge {
            point,
            direction,
            at,
        };
        let catalog = [
            e([hx, z, z], x, (ex / 2.0, 0.0, 0.0)),
            e([hx, dy, z], x, (ex / 2.0, ey, 0.0)),
            e([z, hy, z], y, (0.0, ey / 2.0, 0.0)),
            e([dx, hy, z], y, (ex, ey / 2.0, 0.0)),
            e([hx, z, dz], x, (ex / 2.0, 0.0, ez)),
            e([hx, dy, dz], x, (ex / 2.0, ey, ez)),
            e([z, hy, dz], y, (0.0, ey / 2.0, ez)),
            e([dx, hy, dz], y, (ex, ey / 2.0, ez)),
            e([z, z, hz], zz, (0.0, 0.0, ez / 2.0)),
            e([dx, z, hz], zz, (ex, 0.0, ez / 2.0)),
            e([z, dy, hz], zz, (0.0, ey, ez / 2.0)),
            e([dx, dy, hz], zz, (ex, ey, ez / 2.0)),
        ];
        let mut out = Vec::with_capacity(resolved.len());
        for k in resolved {
            let hit = catalog.iter().find(|c| {
                (c.at.0 - k.point.0).abs() <= 1e-9
                    && (c.at.1 - k.point.1).abs() <= 1e-9
                    && (c.at.2 - k.point.2).abs() <= 1e-9
            });
            let Some(c) = hit else {
                return Err(internal("an edge key outside the box catalog", span).into());
            };
            let mut direction = [z; 3];
            for (i, v) in c.direction.iter().enumerate() {
                direction[i] = self.k(*v)?;
            }
            out.push(EdgeKey {
                point: c.point,
                direction,
            });
        }
        Ok(out)
    }

    /// The face keys of tag `tag` of the box `base` (datum's §3 resolution), each with
    /// its outward normal on the grid datum dedupes by.
    fn face_keys(&mut self, base: ShapeId, tag: &str, span: Span) -> R<Vec<(FaceKey, [i64; 3])>> {
        let (ext, [dx, dy, dz]) = self.box_dims(base, span)?;
        let resolved = geom::resolve_box_face_tag(Some(ext), tag);
        if resolved.is_empty() {
            return Err(internal(format!("face tag `{tag}` resolves to nothing"), span).into());
        }
        let two = self.k(2.0)?;
        let z = self.mm(0.0)?;
        let (hx, hy, hz) = (self.div(dx, two)?, self.div(dy, two)?, self.div(dz, two)?);
        let mut out = Vec::new();
        for k in resolved {
            let n = k.normal;
            let point = match (n.0 as i64, n.1 as i64, n.2 as i64) {
                (0, 0, -1) => [hx, hy, z],
                (0, 0, 1) => [hx, hy, dz],
                (-1, 0, 0) => [z, hy, hz],
                (1, 0, 0) => [dx, hy, hz],
                (0, -1, 0) => [hx, z, hz],
                (0, 1, 0) => [hx, dy, hz],
                _ => return Err(internal("a face key outside the box catalog", span).into()),
            };
            let normal = [self.k(n.0)?, self.k(n.1)?, self.k(n.2)?];
            out.push((
                FaceKey { point, normal },
                [n.0 as i64, n.1 as i64, n.2 as i64],
            ));
        }
        Ok(out)
    }

    // ---- profiles --------------------------------------------------------------------

    /// The closed sketch curve of profile `pid` (see the module docs).
    fn profile_curve(&mut self, pid: ProfileId, span: Span) -> R<Curve> {
        let design = self.cx.design();
        let profile = design
            .profiles
            .get(pid.0)
            .ok_or_else(|| Fail::from(internal(format!("dangling profile #{}", pid.0), span)))?;
        match profile {
            Profile::Rect { .. } => {
                let w = self.pf(pid, ProfileField::W)?;
                let h = self.pf(pid, ProfileField::H)?;
                let two = self.k(2.0)?;
                let (hw, hh) = (self.div(w, two)?, self.div(h, two)?);
                Ok(Curve::Rect {
                    corner: P2 {
                        u: self.neg(hw)?,
                        v: self.neg(hh)?,
                    },
                    width: w,
                    height: h,
                })
            }
            Profile::Ellipse { .. } => {
                let z = self.mm(0.0)?;
                Ok(Curve::Ellipse {
                    center: P2 { u: z, v: z },
                    width: self.pf(pid, ProfileField::W)?,
                    height: self.pf(pid, ProfileField::H)?,
                })
            }
            // Only an extrude takes a text (E0545), and it has the letters lowered by itself.
            Profile::Text(_) => Err(internal("a text where one outline is needed", span).into()),
            Profile::Spline { .. } => Err(Fail::Freeze(
                "the target sketch vocabulary cannot represent this closed profile".into(),
            )),
            // The EXACT circle — datum's kernel builds the same circle
            // (`geom::circle_outline`).
            Profile::Circle { .. } => {
                let d = self.pf(pid, ProfileField::D)?;
                let z = self.mm(0.0)?;
                Ok(Curve::Circle {
                    center: P2 { u: z, v: z },
                    diameter: d,
                })
            }
            // The exact rounded rectangle (four lines, four quarter arcs) — datum's
            // kernel builds the same exact outline (`geom::rounded_rect_outline`).
            Profile::RoundedRect { .. } => {
                let w = self.pf(pid, ProfileField::W)?;
                let h = self.pf(pid, ProfileField::H)?;
                let r = self.pf(pid, ProfileField::R)?;
                self.rounded_outline(w, h, r)
            }
            Profile::Regular { .. } | Profile::Polygon { .. } => Ok(Curve::Polygon {
                vertices: self.polygon(pid, span)?,
            }),
            Profile::Outline { vertices } => {
                let n = vertices.len();
                if n < 2 {
                    return Err(internal("an outline with fewer than 2 vertices", span).into());
                }
                let mut pts = Vec::with_capacity(n);
                for i in 0..n {
                    pts.push(P2 {
                        u: self.pf(pid, vertex(i, Coord::X))?,
                        v: self.pf(pid, vertex(i, Coord::Y))?,
                    });
                }
                let mut segments = Vec::with_capacity(n);
                for (i, v) in vertices.iter().enumerate() {
                    let to = pts[(i + 1) % n];
                    segments.push(match v.arc_through {
                        Some(_) => Segment::Arc {
                            mid: P2 {
                                u: self.pf(pid, through(i, Coord::X))?,
                                v: self.pf(pid, through(i, Coord::Y))?,
                            },
                            to,
                            radius: None,
                        },
                        None => Segment::Line { to },
                    });
                }
                Ok(Curve::Outline {
                    start: pts[0],
                    segments,
                })
            }
            Profile::Offset { base, distance } => {
                let d = self.pf(pid, ProfileField::Distance)?;
                if distance.value == 0.0 {
                    // datum: a zero offset is the identity.
                    let deps = self.reads(d);
                    if !deps.is_empty() {
                        let deps: Vec<&str> = deps.iter().map(String::as_str).collect();
                        self.fixed_feature(
                            &format!("offset profile #{}", pid.0),
                            &deps,
                            "a zero offset is not applied (a change that makes it nonzero \
                             needs a re-export)",
                            span,
                        );
                    }
                    return self.profile_curve(*base, span);
                }
                match design.profiles.get(base.0) {
                    // A circle offset is the concentric circle.
                    Some(Profile::Circle { .. }) => {
                        let dia = self.pf(*base, ProfileField::D)?;
                        let two = self.k(2.0)?;
                        let dd = self.mul(two, d)?;
                        let diameter = self.add(dia, dd)?;
                        let z = self.mm(0.0)?;
                        Ok(Curve::Circle {
                            center: P2 { u: z, v: z },
                            diameter,
                        })
                    }
                    // A rounded rectangle grows by d on every side, its radius by d.
                    Some(Profile::RoundedRect { r, .. }) if r.value + distance.value > 0.0 => {
                        let w = self.pf(*base, ProfileField::W)?;
                        let h = self.pf(*base, ProfileField::H)?;
                        let rr = self.pf(*base, ProfileField::R)?;
                        let two = self.k(2.0)?;
                        let dd = self.mul(two, d)?;
                        let (w2, h2, r2) = (self.add(w, dd)?, self.add(h, dd)?, self.add(rr, d)?);
                        self.rounded_outline(w2, h2, r2)
                    }
                    Some(
                        Profile::Rect { .. } | Profile::Regular { .. } | Profile::Polygon { .. },
                    ) => {
                        let poly = self.polygon_or_rect(*base, span)?;
                        let rs = vec![None; poly.len()];
                        self.offset_polygon(&poly, &rs, d, span)
                    }
                    // An offset of a filleted polygon: its rounds stay concentric.
                    Some(Profile::Fillet { base: inner, radii })
                        if matches!(
                            design.profiles.get(inner.0),
                            Some(
                                Profile::Polygon { .. }
                                    | Profile::Rect { .. }
                                    | Profile::Regular { .. }
                            )
                        ) =>
                    {
                        let (poly, rs) = self.fillet_radii(*base, *inner, radii, span)?;
                        self.offset_polygon(&poly, &rs, d, span)
                    }
                    _ => Err(Fail::Freeze(
                        "an offset of a builder outline or of a derived profile has no exact \
                         outline here"
                            .to_string(),
                    )),
                }
            }
            Profile::Fillet { base, radii } => {
                let base_profile = design.profiles.get(base.0);
                if !matches!(
                    base_profile,
                    Some(Profile::Polygon { .. } | Profile::Rect { .. } | Profile::Regular { .. })
                ) {
                    return Err(Fail::Freeze(
                        "a fillet of an offset / fillet result has no exact outline here"
                            .to_string(),
                    ));
                }
                let (poly, rs) = self.fillet_radii(pid, *base, radii, span)?;
                let uniform = matches!(radii, FilletRadii::Uniform(_));
                let (curve, rounded) = self.rounded_polygon(&poly, &rs, uniform, span)?;
                // The corners rounded are exactly datum's (`fillet_corners`).
                let corners = geom::fillet_corners(design, *base, radii, span)?.unwrap_or_default();
                let near = |a: f64, b: f64| (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0);
                let same = rounded.len() == corners.len()
                    && rounded
                        .iter()
                        .all(|(x, y)| corners.iter().any(|c| near(c.0, *x) && near(c.1, *y)));
                if !same {
                    return Err(internal("the filleted corners differ from datum's", span).into());
                }
                Ok(curve)
            }
        }
    }

    /// Whether the polygon of `pid` was authored clockwise (datum reverses it: vertex 0
    /// stays, the rest run backwards).
    fn polygon_reversed(&self, pid: ProfileId) -> bool {
        match self.cx.design().profiles.get(pid.0) {
            Some(Profile::Polygon { points }) => {
                let n = points.len();
                let mut area2 = 0.0;
                for i in 0..n {
                    let (a, b) = (points[i], points[(i + 1) % n]);
                    area2 += a.0.value * b.1.value - b.0.value * a.1.value;
                }
                area2 < 0.0
            }
            _ => false,
        }
    }

    /// The CCW vertices of a polygonal profile (a rectangle's four corners included).
    fn polygon_or_rect(&mut self, pid: ProfileId, span: Span) -> R<Vec<P2>> {
        match self.cx.design().profiles.get(pid.0) {
            Some(Profile::Rect { .. }) => {
                let w = self.pf(pid, ProfileField::W)?;
                let h = self.pf(pid, ProfileField::H)?;
                let two = self.k(2.0)?;
                let (hw, hh) = (self.div(w, two)?, self.div(h, two)?);
                let (nw, nh) = (self.neg(hw)?, self.neg(hh)?);
                Ok(vec![
                    P2 { u: nw, v: nh },
                    P2 { u: hw, v: nh },
                    P2 { u: hw, v: hh },
                    P2 { u: nw, v: hh },
                ])
            }
            _ => self.polygon(pid, span),
        }
    }

    /// The vertices datum's `profile_polygon` gives profile `pid` (CCW), as expressions
    /// — checked against it at the default point.
    fn polygon(&mut self, pid: ProfileId, span: Span) -> R<Vec<P2>> {
        let design = self.cx.design();
        let profile = design
            .profiles
            .get(pid.0)
            .ok_or_else(|| Fail::from(internal(format!("dangling profile #{}", pid.0), span)))?;
        let mut out: Vec<P2> = Vec::new();
        match profile {
            Profile::Regular { n, .. } => {
                let af = self.pf(pid, ProfileField::AcrossFlats)?;
                let ne = self.pf(pid, ProfileField::N)?;
                let deps = self.reads(ne);
                if !deps.is_empty() {
                    let deps: Vec<&str> = deps.iter().map(String::as_str).collect();
                    self.fixed_feature(
                        &format!("regular profile #{} sides", pid.0),
                        &deps,
                        "the side count is built in at export (it fixes how many vertices \
                         the outline has)",
                        span,
                    );
                }
                let sides = n.value.round() as u32;
                let two = self.k(2.0)?;
                let apothem = self.div(af, two)?;
                let cosk = self.k((PI / sides as f64).cos())?;
                let r = self.div(apothem, cosk)?;
                for i in 0..sides {
                    let theta = FRAC_PI_2 + TAU * (i as f64) / (sides as f64);
                    out.push(P2 {
                        u: self.scale(r, theta.cos())?,
                        v: self.scale(r, theta.sin())?,
                    });
                }
            }
            Profile::Polygon { points } => {
                let n = points.len();
                let reversed = self.polygon_reversed(pid);
                for j in 0..n {
                    let i = if reversed && j > 0 { n - j } else { j };
                    out.push(P2 {
                        u: self.pf(pid, point(i, Coord::X))?,
                        v: self.pf(pid, point(i, Coord::Y))?,
                    });
                }
            }
            _ => return Err(internal("not a polygonal profile", span).into()),
        }
        // The safety net: the very polygon datum hands the kernel.
        let want = geom::profile_polygon(profile, span)?;
        let ok = want.len() == out.len()
            && want.iter().zip(&out).all(|(w, p)| {
                let (u, v) = (self.val(p.u), self.val(p.v));
                let tol = 1e-9 * w.0.abs().max(w.1.abs()).max(1.0);
                (u - w.0).abs() <= tol && (v - w.1).abs() <= tol
            });
        if !ok {
            return Err(internal(
                format!(
                    "the polygon of profile #{} does not reproduce datum's",
                    pid.0
                ),
                span,
            )
            .into());
        }
        Ok(out)
    }

    /// The exact `w × h` rectangle centred on the origin with corner radius `r`: four
    /// lines and four quarter arcs (a side the arcs use up entirely is no line).
    fn rounded_outline(&mut self, w: ExprId, h: ExprId, r: ExprId) -> R<Curve> {
        let two = self.k(2.0)?;
        let (hw, hh) = (self.div(w, two)?, self.div(h, two)?);
        let a = self.sub(hw, r)?;
        let b = self.sub(hh, r)?;
        let (na, nb, nhw, nhh) = (self.neg(a)?, self.neg(b)?, self.neg(hw)?, self.neg(hh)?);
        let rc = self.scale(r, (PI / 4.0).cos())?;
        let (ap, bp) = (self.add(a, rc)?, self.add(b, rc)?);
        let (nap, nbp) = (self.neg(ap)?, self.neg(bp)?);
        let p = |u, v| P2 { u, v };
        // CCW from the bottom edge's right end: (corner-arc mid, arc end, the next line's end).
        let start = p(a, nhh);
        let corners = [
            (p(ap, nbp), p(hw, nb), p(hw, b)),
            (p(ap, bp), p(a, hh), p(na, hh)),
            (p(nap, bp), p(nhw, b), p(nhw, nb)),
            (p(nap, nbp), p(na, nhh), start),
        ];
        let mut segments = Vec::new();
        for (mid, to, line_to) in corners {
            segments.push(Segment::Arc {
                mid,
                to,
                radius: ARC_RADIUS.then_some(r),
            });
            let gap =
                (self.val(line_to.u) - self.val(to.u)).hypot(self.val(line_to.v) - self.val(to.v));
            // datum's own threshold (the kernel's Precision::Confusion): a shorter side is
            // dropped there too.
            if gap > datum_core::geom::ROUNDED_RECT_MIN_SIDE {
                segments.push(Segment::Line { to: line_to });
            }
        }
        let curve = Curve::Outline { start, segments };
        self.check_simple(&curve)?;
        Ok(curve)
    }

    /// The CCW corners of a `fillet_profile`'s polygonal base and each corner's radius
    /// (`None` = sharp): a uniform radius on every corner, per-corner radii by the
    /// AUTHORED point order (datum's `fillet_corners`).
    fn fillet_radii(
        &mut self,
        pid: ProfileId,
        base: ProfileId,
        radii: &FilletRadii,
        span: Span,
    ) -> R<(Vec<P2>, Vec<Option<ExprId>>)> {
        let poly = self.polygon_or_rect(base, span)?;
        let n = poly.len();
        let reversed = self.polygon_reversed(base);
        let mut rs = Vec::with_capacity(n);
        for j in 0..n {
            let r = match radii {
                FilletRadii::Uniform(_) => self.pf(pid, ProfileField::Radius { corner: None })?,
                FilletRadii::PerCorner(_) => {
                    let i = if reversed && j > 0 { n - j } else { j };
                    self.pf(pid, ProfileField::Radius { corner: Some(i) })?
                }
            };
            rs.push((self.val(r) != 0.0).then_some(r));
        }
        Ok((poly, rs))
    }

    /// A CCW polygon with corner `k` rounded by radius `rs[k]` — the exact tangent arc of
    /// the kernel's 2D fillet: tangent points `r / tan(α/2)` along both edges, the arc's
    /// mid point on the bisector (a reflex corner's arc fills it, the same construction).
    /// A straight vertex is skipped when `skip_straight` (a uniform radius: datum does),
    /// else it is an error. Returns the outline and the rounded corners (default point).
    fn rounded_polygon(
        &mut self,
        poly: &[P2],
        rs: &[Option<ExprId>],
        skip_straight: bool,
        span: Span,
    ) -> R<(Curve, Vec<(f64, f64)>)> {
        let n = poly.len();
        let mut in_pts = Vec::with_capacity(n);
        let mut arcs: Vec<Option<(P2, P2, ExprId)>> = Vec::with_capacity(n);
        let mut setbacks = vec![0.0; n];
        let mut rounded = Vec::new();
        for k in 0..n {
            let v = poly[k];
            let (p, q) = (poly[(k + n - 1) % n], poly[(k + 1) % n]);
            let Some(r) = rs[k] else {
                in_pts.push(v);
                arcs.push(None);
                continue;
            };
            let unit = |s: &mut Self, a: P2| -> R<(ExprId, ExprId)> {
                let x = s.sub(a.u, v.u)?;
                let y = s.sub(a.v, v.v)?;
                let l = s.hypot(x, y)?;
                Ok((s.div(x, l)?, s.div(y, l)?))
            };
            let u = unit(self, p)?;
            let w = unit(self, q)?;
            let (uv, wv) = (
                (self.val(u.0), self.val(u.1)),
                (self.val(w.0), self.val(w.1)),
            );
            let alpha = (uv.0 * wv.1 - uv.1 * wv.0)
                .abs()
                .atan2(uv.0 * wv.0 + uv.1 * wv.1);
            if PI - alpha < 1e-9 {
                if skip_straight {
                    in_pts.push(v);
                    arcs.push(None);
                    continue;
                }
                return Err(internal("a fillet of a straight vertex", span).into());
            }
            let c0 = self.mul(u.0, w.0)?;
            let c1 = self.mul(u.1, w.1)?;
            let cos_a = self.add(c0, c1)?;
            let one = self.k(1.0)?;
            let two = self.k(2.0)?;
            let plus = self.add(one, cos_a)?;
            let minus = self.sub(one, cos_a)?;
            let ch = self.div(plus, two)?;
            let ch = self.call(Func::Sqrt, &[ch])?;
            let sh = self.div(minus, two)?;
            let sh = self.call(Func::Sqrt, &[sh])?;
            let rc = self.mul(r, ch)?;
            let setback = self.div(rc, sh)?;
            setbacks[k] = self.val(setback);
            let t1 = self.along(v, u, setback)?;
            let t2 = self.along(v, w, setback)?;
            // The bisector (u + w) / (2 cos(α/2)); the arc's mid point at r/sin(α/2) − r.
            let bxs = self.add(u.0, w.0)?;
            let bys = self.add(u.1, w.1)?;
            let den = self.mul(two, ch)?;
            let bx = self.div(bxs, den)?;
            let by = self.div(bys, den)?;
            let ros = self.div(r, sh)?;
            let reach = self.sub(ros, r)?;
            let mid = self.along(v, (bx, by), reach)?;
            in_pts.push(t1);
            arcs.push(Some((mid, t2, r)));
            rounded.push((self.val(v.u), self.val(v.v)));
        }
        // Every round must fit on its two edges (the kernel's E0488 rule).
        for k in 0..n {
            let j = (k + 1) % n;
            let len = (self.val(poly[j].u) - self.val(poly[k].u))
                .hypot(self.val(poly[j].v) - self.val(poly[k].v));
            if setbacks[k] + setbacks[j] > len * (1.0 + 1e-9) {
                return Err(Fail::Freeze(
                    "the rounds of an edge's two corners overlap (the outline's topology \
                     changes)"
                        .to_string(),
                ));
            }
        }
        let out_of = |k: usize| match &arcs[k] {
            Some((_, t2, _)) => *t2,
            None => in_pts[k],
        };
        let start = out_of(0);
        let mut segments = Vec::new();
        for step in 1..=n {
            let k = step % n;
            let from = out_of((k + n - 1) % n);
            let to = in_pts[k];
            let gap = (self.val(to.u) - self.val(from.u)).hypot(self.val(to.v) - self.val(from.v));
            if gap > 1e-9 || arcs[k].is_none() {
                segments.push(Segment::Line { to });
            }
            if let Some((mid, t2, r)) = arcs[k] {
                segments.push(Segment::Arc {
                    mid,
                    to: t2,
                    radius: ARC_RADIUS.then_some(r),
                });
            }
        }
        let curve = Curve::Outline { start, segments };
        self.check_simple(&curve)?;
        Ok((curve, rounded))
    }

    /// `offset_profile` by `d` of a CCW polygon whose corners carry the radii `rs` (a
    /// `fillet_profile`, or none): datum's kernel offset (`BRepOffsetAPI_MakeOffset`,
    /// `GeomAbs_Arc`) moves every edge `d` outwards; where two moved edges part (a
    /// convex corner of an outward offset, a reflex one of an inward offset) it joins
    /// them with an arc about the old vertex, where they cross it mitres them, and a
    /// rounded corner's arc stays concentric (its radius grows by `d` at a convex corner,
    /// shrinks at a reflex one). That is exactly the MITRED offset polygon rounded with
    /// radius `r ± d` (`|d|` at a sharp parting corner) — the outline built here. An
    /// edge that vanishes or a round that dies changes the topology: frozen.
    fn offset_polygon(
        &mut self,
        poly: &[P2],
        rs: &[Option<ExprId>],
        d: ExprId,
        span: Span,
    ) -> R<Curve> {
        let n = poly.len();
        let dv = self.val(d);
        let mut normals: Vec<(ExprId, ExprId)> = Vec::with_capacity(n);
        let mut dirs: Vec<(f64, f64)> = Vec::with_capacity(n);
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            let ex = self.sub(b.u, a.u)?;
            let ey = self.sub(b.v, a.v)?;
            let len = self.hypot(ex, ey)?;
            // The outward normal of a CCW edge: (ey, -ex) / len.
            let nx = self.div(ey, len)?;
            let ney = self.neg(ex)?;
            let ny = self.div(ney, len)?;
            dirs.push((self.val(ex), self.val(ey)));
            normals.push((nx, ny));
        }
        let mut mitre = Vec::with_capacity(n);
        let mut radii = Vec::with_capacity(n);
        for i in 0..n {
            let prev = (i + n - 1) % n;
            let (e0, e1) = (dirs[prev], dirs[i]);
            let turn = e0.0 * e1.1 - e0.1 * e1.0;
            let scale = e0.0.hypot(e0.1) * e1.0.hypot(e1.1);
            let convex = if turn > 1e-12 * scale {
                1.0
            } else if turn < -1e-12 * scale {
                -1.0
            } else {
                0.0
            };
            let (n0, n1) = (normals[prev], normals[i]);
            // The mitre point: v + d (n0 + n1) / (1 + n0·n1).
            let sx = self.add(n0.0, n1.0)?;
            let sy = self.add(n0.1, n1.1)?;
            let d0 = self.mul(n0.0, n1.0)?;
            let d1 = self.mul(n0.1, n1.1)?;
            let dot = self.add(d0, d1)?;
            let one = self.k(1.0)?;
            let den = self.add(one, dot)?;
            if self.val(den) <= 1e-9 {
                return Err(Fail::Freeze("an offset of a folding outline".to_string()));
            }
            let mx = self.div(sx, den)?;
            let my = self.div(sy, den)?;
            mitre.push(self.along(poly[i], (mx, my), d)?);
            // The corner's radius after the offset (signed: grows where the edges part).
            let rho = match rs[i] {
                Some(r) => {
                    let sd = self.scale(d, convex)?;
                    let rho = self.add(r, sd)?;
                    // A round the offset consumes leaves the two moved edges meeting in
                    // their mitre (every point there is farther than `d` from the arc).
                    (self.val(rho) > 1e-9).then_some(rho)
                }
                None if convex * dv > 0.0 => Some(if dv > 0.0 { d } else { self.neg(d)? }),
                None => None,
            };
            radii.push(rho);
        }
        // Every moved edge keeps its direction (else it vanished: another topology).
        for i in 0..n {
            let (a, b) = (mitre[i], mitre[(i + 1) % n]);
            let along = (self.val(b.u) - self.val(a.u)) * dirs[i].0
                + (self.val(b.v) - self.val(a.v)) * dirs[i].1;
            if along <= 1e-9 * (dirs[i].0 * dirs[i].0 + dirs[i].1 * dirs[i].1) {
                return Err(Fail::Freeze(
                    "the offset makes an edge vanish (the outline's topology changes)".to_string(),
                ));
            }
        }
        if radii.iter().all(Option::is_none) {
            let curve = Curve::Polygon { vertices: mitre };
            let pts: Vec<(f64, f64)> = match &curve {
                Curve::Polygon { vertices } => vertices
                    .iter()
                    .map(|p| (self.val(p.u), self.val(p.v)))
                    .collect(),
                _ => Vec::new(),
            };
            if geom::polygon_points(&pts).is_err() {
                return Err(Fail::Freeze("the offset outline is not simple".to_string()));
            }
            return Ok(curve);
        }
        Ok(self.rounded_polygon(&mitre, &radii, true, span)?.0)
    }

    /// An outline that is no simple closed loop at the default point is frozen.
    fn check_simple(&self, c: &Curve) -> R<()> {
        let Curve::Outline { start, segments } = c else {
            return Ok(());
        };
        let pt = |p: &P2| (self.val(p.u), self.val(p.v));
        let mut outline = vec![geom::OutlinePoint {
            at: pt(start),
            arc_through: None,
        }];
        for (i, s) in segments.iter().enumerate() {
            let last = i + 1 == segments.len();
            match s {
                Segment::Line { to } => {
                    if !last {
                        outline.push(geom::OutlinePoint {
                            at: pt(to),
                            arc_through: None,
                        });
                    }
                }
                Segment::Arc { mid, to, .. } => {
                    if let Some(prev) = outline.last_mut() {
                        prev.arc_through = Some(pt(mid));
                    }
                    if !last {
                        outline.push(geom::OutlinePoint {
                            at: pt(to),
                            arc_through: None,
                        });
                    }
                }
            }
        }
        match geom::outline_ccw(&outline) {
            Ok(_) => Ok(()),
            Err(m) => Err(Fail::Freeze(format!(
                "the exact outline is not simple ({m})"
            ))),
        }
    }

    /// The `u` range of a curve's points at the default point.
    fn u_range(&self, c: &Curve) -> (f64, f64) {
        let mut us: Vec<f64> = Vec::new();
        match c {
            Curve::Rect { corner, width, .. } => {
                let u = self.val(corner.u);
                us.extend([u, u + self.val(*width)]);
            }
            Curve::Polygon { vertices } => us.extend(vertices.iter().map(|p| self.val(p.u))),
            Curve::Outline { start, segments } | Curve::Chain { start, segments } => {
                us.push(self.val(start.u));
                for s in segments {
                    match s {
                        Segment::Line { to } => us.push(self.val(to.u)),
                        Segment::Arc { mid, to, .. } => {
                            us.push(self.val(mid.u));
                            us.push(self.val(to.u));
                        }
                    }
                }
            }
            Curve::Circle { center, diameter }
            | Curve::Ellipse {
                center,
                width: diameter,
                ..
            } => {
                let (u, r) = (self.val(center.u), self.val(*diameter) / 2.0);
                us.extend([u - r, u + r]);
            }
            Curve::Spline { .. } | Curve::Helix { .. } => {}
        }
        let lo = us.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = us.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        (lo, hi)
    }

    /// The curve with every `u` mapped to `u + off` (and negated when `flip`).
    fn shift_u(&mut self, c: Curve, off: ExprId, flip: bool) -> R<Curve> {
        let m = |s: &mut Self, p: P2| -> R<P2> {
            let u = s.add(p.u, off)?;
            Ok(P2 {
                u: if flip { s.neg(u)? } else { u },
                v: p.v,
            })
        };
        Ok(match c {
            Curve::Rect {
                corner,
                width,
                height,
            } if !flip => Curve::Rect {
                corner: m(self, corner)?,
                width,
                height,
            },
            Curve::Rect {
                corner,
                width,
                height,
            } => {
                let u1 = self.add(corner.u, width)?;
                let v1 = self.add(corner.v, height)?;
                let pts = [
                    corner,
                    P2 { u: u1, v: corner.v },
                    P2 { u: u1, v: v1 },
                    P2 { u: corner.u, v: v1 },
                ];
                let mut vertices = Vec::with_capacity(4);
                for p in pts {
                    vertices.push(m(self, p)?);
                }
                Curve::Polygon { vertices }
            }
            Curve::Polygon { vertices } => {
                let mut out = Vec::with_capacity(vertices.len());
                for p in vertices {
                    out.push(m(self, p)?);
                }
                Curve::Polygon { vertices: out }
            }
            Curve::Outline { start, segments } => {
                let start = m(self, start)?;
                let mut out = Vec::with_capacity(segments.len());
                for s in segments {
                    out.push(match s {
                        Segment::Line { to } => Segment::Line { to: m(self, to)? },
                        Segment::Arc { mid, to, radius } => Segment::Arc {
                            mid: m(self, mid)?,
                            to: m(self, to)?,
                            radius,
                        },
                    });
                }
                Curve::Outline {
                    start,
                    segments: out,
                }
            }
            Curve::Ellipse {
                center,
                width,
                height,
            } => Curve::Ellipse {
                center: m(self, center)?,
                width,
                height,
            },
            Curve::Circle { center, diameter } => Curve::Circle {
                center: m(self, center)?,
                diameter,
            },
            other => {
                return Err(internal(
                    format!("a revolve section of kind {other:?}"),
                    Span::new(0, 0),
                )
                .into())
            }
        })
    }

    // ---- expressions -----------------------------------------------------------------

    fn s(&mut self, shape: ShapeId, field: ShapeField) -> R<ExprId> {
        Ok(self.cx.slot_expr(&Slot::Shape { shape, field })?)
    }

    fn pf(&mut self, profile: ProfileId, field: ProfileField) -> R<ExprId> {
        Ok(self.cx.slot_expr(&Slot::Profile { profile, field })?)
    }

    fn pathf(&mut self, path: PathId, field: PathField) -> R<ExprId> {
        Ok(self.cx.slot_expr(&Slot::Path { path, field })?)
    }

    fn val(&self, id: ExprId) -> f64 {
        self.cx
            .builder
            .model()
            .arena
            .value(id)
            .map_or(f64::NAN, |q| q.value)
    }

    /// A FEATURE held in its form at export although it depends on parameters `deps` (a
    /// `cut_opt` whose tool misses, a zero offset, a side count): a fixed number of the model
    /// and, when it depends on any parameter, a `W0913` — a fallback `--strict` refuses.
    fn fixed_feature(&mut self, site: &str, deps: &[&str], note: &str, span: Span) {
        self.cx.builder.fixed(site, deps, note);
        if deps.is_empty() {
            return;
        }
        let names: Vec<String> = deps.iter().map(|n| format!("`{n}`")).collect();
        self.cx.diagnostics.push(
            Diagnostic::warning(
                format!(
                    "{site} is exported in its form at export although it depends on \
                     parameter{} {}: {note}",
                    if names.len() == 1 { "" } else { "s" },
                    names.join(", ")
                ),
                span,
            )
            .with_code("W0913"),
        );
    }

    fn reads(&self, id: ExprId) -> Vec<String> {
        self.cx
            .builder
            .model()
            .arena
            .reads(id)
            .into_iter()
            .collect()
    }

    fn is_zero_const(&self, id: ExprId) -> bool {
        matches!(self.cx.builder.model().arena.get(id).map(|n| &n.node),
            Some(Node::Const(q)) if q.value == 0.0)
    }

    fn is_const_one(&self, id: ExprId) -> bool {
        matches!(self.cx.builder.model().arena.get(id).map(|n| &n.node),
            Some(Node::Const(q)) if q.value == 1.0)
    }

    fn op(&mut self, f: impl FnOnce(&mut ExprArena) -> Result<ExprId, ExprError>) -> R<ExprId> {
        f(self.cx.builder.arena())
            .map_err(|e| Fail::from(internal(format!("expression: {e}"), Span::new(0, 0))))
    }

    fn c(&mut self, q: Quantity) -> R<ExprId> {
        self.op(|a| a.constant(q))
    }

    fn k(&mut self, v: f64) -> R<ExprId> {
        self.c(Quantity::count(v))
    }

    fn mm(&mut self, v: f64) -> R<ExprId> {
        self.c(Quantity::mm(v))
    }

    // The constructions below fold what is exact (a constant operation is its value, `x ± 0`
    // is `x`, `x · 1` and `x / 1` are `x`, `0 · x` is 0): the same numbers, shorter
    // expressions — every target prints each coordinate in full.

    /// The constant `id` is, if it is one.
    fn konst(&self, id: ExprId) -> Option<Quantity> {
        match self.cx.builder.model().arena.get(id).map(|n| &n.node) {
            Some(Node::Const(q)) => Some(*q),
            _ => None,
        }
    }

    /// `op(args)`, folded to a constant when every operand is one.
    fn fold(
        &mut self,
        args: &[ExprId],
        f: impl FnOnce(&mut ExprArena) -> Result<ExprId, ExprError>,
    ) -> R<ExprId> {
        let id = self.op(f)?;
        if args.iter().all(|a| self.konst(*a).is_some()) {
            let q = self
                .cx
                .builder
                .model()
                .arena
                .value(id)
                .ok_or_else(|| Fail::from(internal("a folded constant", Span::new(0, 0))))?;
            return self.c(q);
        }
        Ok(id)
    }

    fn is_value(&self, id: ExprId, v: f64) -> bool {
        self.konst(id).is_some_and(|q| q.value == v)
    }

    fn add(&mut self, a: ExprId, b: ExprId) -> R<ExprId> {
        let same = |s: &Self| {
            s.cx.builder.model().arena.value(a).map(|q| q.dim)
                == s.cx.builder.model().arena.value(b).map(|q| q.dim)
        };
        if self.is_value(b, 0.0) && same(self) {
            return Ok(a);
        }
        if self.is_value(a, 0.0) && same(self) {
            return Ok(b);
        }
        self.fold(&[a, b], |x| x.add(a, b))
    }

    fn sub(&mut self, a: ExprId, b: ExprId) -> R<ExprId> {
        let same = |s: &Self| {
            s.cx.builder.model().arena.value(a).map(|q| q.dim)
                == s.cx.builder.model().arena.value(b).map(|q| q.dim)
        };
        if self.is_value(b, 0.0) && same(self) {
            return Ok(a);
        }
        if self.is_value(a, 0.0) && same(self) && self.konst(b).is_none() {
            return self.neg(b);
        }
        self.fold(&[a, b], |x| x.sub(a, b))
    }

    fn mul(&mut self, a: ExprId, b: ExprId) -> R<ExprId> {
        let scalar = |s: &Self, id: ExprId| {
            s.cx.builder
                .model()
                .arena
                .value(id)
                .is_some_and(|q| q.dim.is_scalar_like())
        };
        if self.is_value(b, 1.0) && scalar(self, b) {
            return Ok(a);
        }
        if self.is_value(a, 1.0) && scalar(self, a) {
            return Ok(b);
        }
        if self.is_value(a, 0.0) || self.is_value(b, 0.0) {
            let dim = self.op(|x| x.mul(a, b))?;
            let q = self
                .cx
                .builder
                .model()
                .arena
                .value(dim)
                .ok_or_else(|| Fail::from(internal("a product", Span::new(0, 0))))?;
            return self.c(Quantity::new(0.0, q.dim));
        }
        self.fold(&[a, b], |x| x.mul(a, b))
    }

    fn div(&mut self, a: ExprId, b: ExprId) -> R<ExprId> {
        let scalar = self
            .cx
            .builder
            .model()
            .arena
            .value(b)
            .is_some_and(|q| q.dim.is_scalar_like());
        if self.is_value(b, 1.0) && scalar {
            return Ok(a);
        }
        if self.is_value(a, 0.0) && self.val(b) != 0.0 {
            let q = self.op(|x| x.div(a, b))?;
            let dim = self
                .cx
                .builder
                .model()
                .arena
                .value(q)
                .ok_or_else(|| Fail::from(internal("a quotient", Span::new(0, 0))))?;
            return self.c(Quantity::new(0.0, dim.dim));
        }
        self.fold(&[a, b], |x| x.div(a, b))
    }

    fn neg(&mut self, a: ExprId) -> R<ExprId> {
        self.fold(&[a], |x| x.neg(a))
    }

    fn call(&mut self, f: Func, args: &[ExprId]) -> R<ExprId> {
        self.fold(args, |x| x.call(f, args))
    }

    /// `sqrt(x² + y²)`.
    fn hypot(&mut self, x: ExprId, y: ExprId) -> R<ExprId> {
        let xx = self.mul(x, x)?;
        let yy = self.mul(y, y)?;
        let s = self.add(xx, yy)?;
        self.call(Func::Sqrt, &[s])
    }

    /// `e · c` for a constant factor (exact for 0 and ±1, as datum's `r * c` is).
    fn scale(&mut self, e: ExprId, c: f64) -> R<ExprId> {
        if c == 0.0 {
            let dim = self
                .cx
                .builder
                .model()
                .arena
                .value(e)
                .map_or(datum_core::units::Dimension::Length, |q| q.dim);
            return self.c(Quantity::new(0.0, dim));
        }
        if c == 1.0 {
            return Ok(e);
        }
        if c == -1.0 {
            return self.neg(e);
        }
        let k = self.k(c)?;
        self.mul(e, k)
    }

    /// `p + dir · t` (a point moved along a dimensionless direction by a length).
    fn along(&mut self, p: P2, dir: (ExprId, ExprId), t: ExprId) -> R<P2> {
        let du = self.mul(dir.0, t)?;
        let dv = self.mul(dir.1, t)?;
        Ok(P2 {
            u: self.add(p.u, du)?,
            v: self.add(p.v, dv)?,
        })
    }
}

/// `id` with every `move` / `rotate` peeled (datum's `strip_rigid_transforms`).
fn strip_transforms(design: &datum_core::ir::Design, id: ShapeId) -> ShapeId {
    let mut cur = id;
    for _ in 0..=design.shapes.len() {
        match design.shapes.get(cur.0) {
            Some(s)
                if matches!(
                    s.kind,
                    ShapeKind::Translate { .. } | ShapeKind::Rotate { .. }
                ) =>
            {
                match s.inputs.first() {
                    Some(&i) => cur = i,
                    None => return cur,
                }
            }
            _ => return cur,
        }
    }
    cur
}

fn point(index: usize, coord: Coord) -> ProfileField {
    ProfileField::Point { index, coord }
}

fn vertex(index: usize, coord: Coord) -> ProfileField {
    ProfileField::Vertex { index, coord }
}

fn through(index: usize, coord: Coord) -> ProfileField {
    ProfileField::ArcThrough { index, coord }
}

/// Why Fusion's loft through these sections is not datum's, if it is not: datum's kernel
/// joins two POLYGON sections of as many vertices vertex to vertex (each side face ruled
/// between edge `i` of one and edge `i` of the next), Fusion's loft by ARC LENGTH along
/// each outline. They agree only when every vertex lies at the same fraction of its
/// outline's length in every section (similar outlines, a scaled one). Measured
/// 2026-12-17 (the Zentrifuge's funnel: a 96-gon on r 100 lofted 13 mm up to a square of
/// 96 points on the same rays): datum 568938 mm³, Fusion 572830 mm³ — its arc-length
/// skin, 572837 mm³; rails through every vertex pair still missed by 148 mm³.
/// `None` for every other loft (other profile kinds, unequal vertex counts: no evidence).
pub(super) fn loft_skin_differs(
    design: &datum_core::ir::Design,
    profiles: &[ProfileId],
) -> Option<String> {
    let mut fractions: Vec<Vec<f64>> = Vec::with_capacity(profiles.len());
    for pid in profiles {
        let Some(Profile::Polygon { points }) = design.profiles.get(pid.0) else {
            return None;
        };
        let raw: Vec<(f64, f64)> = points.iter().map(|(x, y)| (x.value, y.value)).collect();
        let pts = geom::polygon_points(&raw).ok()?;
        let n = pts.len();
        let edge = |i: usize| {
            let (a, b) = (pts[i], pts[(i + 1) % n]);
            (b.0 - a.0).hypot(b.1 - a.1)
        };
        let total: f64 = (0..n).map(edge).sum();
        let mut at = 0.0;
        let mut f = Vec::with_capacity(n);
        for i in 0..n {
            f.push(at / total);
            at += edge(i);
        }
        fractions.push(f);
    }
    let first = fractions.first()?;
    for (k, f) in fractions.iter().enumerate().skip(1) {
        if f.len() != first.len() {
            return None;
        }
        let worst = (0..f.len())
            .max_by(|&a, &b| (f[a] - first[a]).abs().total_cmp(&(f[b] - first[b]).abs()))?;
        if (f[worst] - first[worst]).abs() > 1e-9 {
            return Some(format!(
                "a loft of polygon sections whose vertices lie at different fractions of their \
                 outlines (vertex {worst}: {:.4} of section {k}'s length, {:.4} of section 0's): \
                 Fusion's loft joins sections by arc length, datum's vertex to vertex — another skin",
                f[worst], first[worst]
            ));
        }
    }
    None
}
