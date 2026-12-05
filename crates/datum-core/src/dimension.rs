//! Driven 2D dimensioning for the `datum configure` GUI.
//!
//! "Driven" means the dimension's VALUE is read straight off the model (the
//! evaluated IR), not authored on a drawing — and, via the evaluator's
//! [`crate::ir::Provenance`] sidecar, a dimension that is exactly one tunable
//! argument is *editable in place* (drag the witness line in the GUI ⇒ re-run the
//! part fn with the new arg). This module is the geometry half of that:
//!
//! 1. [`driven_dimensions`] walks the construction tree from a deliverable root,
//!    accumulating a world [`crate::placement::Xform`], and emits one [`DrivenDim`]
//!    per dimensional field of every CORE primitive (box / cylinder / cone /
//!    revolve) plus pattern `spacing`/`radius`/`count`. Each dimension carries the
//!    world-space endpoints it measures and the provenance copied from
//!    [`crate::ir::Design::dim_provenance`].
//! 2. [`project_dims`] orthographically projects those 3D dimensions into one
//!    drawing view (using the exact [`crate::draw::ViewDir`] page basis), dropping
//!    any whose measured direction is foreshortened (unreadable) in that view.
//!
//! It is OCCT-free (std + crate types only) and deterministic — the walk runs over
//! `Vec`s in IR order, never a `HashMap`, so the dimension list is reproducible.

use crate::draw::ViewDir;
use crate::ir::{Design, Provenance, ShapeId, ShapeKind};
use crate::placement::Xform;
use crate::units::Quantity;

/// What a dimension measures — drives how the GUI renders it (a plain linear
/// witness pair, a diameter symbol, a radius arrow, an angular arc, a count badge).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DimKind {
    /// A straight length between two points (a box edge, a height).
    Linear,
    /// A diameter (Ø) — `a`/`b` span the full diameter across the axis.
    Diameter,
    /// A radius (R).
    Radius,
    /// An angle, in radians (a revolve's swept angle).
    Angular,
    /// A pure count (a pattern's copy count) — no geometry, a label.
    Count,
}

/// One world-space driven dimension: the value read off the model, what it
/// measures, the two world points it spans, a suggested witness/offset direction,
/// and the provenance that makes it editable (or not) in the GUI.
#[derive(Clone, Debug, PartialEq)]
pub struct DrivenDim {
    /// The IR shape this dimension belongs to.
    pub shape: ShapeId,
    /// The fixed per-`ShapeKind` dimensional index (Box 0/1/2 = dx/dy/dz, etc.) —
    /// the same ordering [`crate::ir::DimProvenance`] keys on.
    pub dim_index: usize,
    /// The measured value, read off the model.
    pub value: Quantity,
    /// What this dimension measures.
    pub kind: DimKind,
    /// The first world-space endpoint the dimension measures.
    pub a: [f64; 3],
    /// The second world-space endpoint the dimension measures.
    pub b: [f64; 3],
    /// A suggested witness/offset direction (unit-ish) for laying out the dimension
    /// line off the feature — a hint, not load-bearing geometry.
    pub normal: [f64; 3],
    /// Where this value came from — `Direct{param}` ⇒ editable in place.
    pub provenance: Provenance,
}

/// A guard on how many pattern copies the dimensioning walk re-emits feature
/// dimensions for. The pattern's own `spacing`/`radius`/`count` dims are ALWAYS
/// emitted regardless; this only bounds the per-copy feature re-walk so a
/// thousand-copy pattern does not produce a thousand redundant box-dx dims.
const MAX_PATTERN_WALK: i64 = 64;

/// Walk the construction tree from `root`, accumulating world transforms, and emit
/// one [`DrivenDim`] per dimensional field of every CORE primitive (box, cylinder,
/// cone, revolve) plus pattern spacing/radius/count. Provenance is copied from
/// `design.dim_provenance` by `(shape, dim_index)`; an absent entry ⇒
/// [`Provenance::None`].
///
/// The walk is finite (the construction graph is a DAG) and bounded: pass-through
/// nodes recurse with the same frame, transforms compose into the frame, and a
/// pattern re-walks its base once per copy up to [`MAX_PATTERN_WALK`]. A `visited`
/// set guards against pathological re-walks of a shared sub-graph at the SAME
/// frame, but a pattern intentionally re-emits its base per copy (each copy is a
/// distinct frame), so the visited key includes the frame's translation.
pub fn driven_dimensions(design: &Design, root: ShapeId) -> Vec<DrivenDim> {
    let mut out = Vec::new();
    let mut visited: std::collections::BTreeSet<(usize, [i64; 3], [i64; 9])> =
        std::collections::BTreeSet::new();
    walk(design, root, Xform::identity(), &mut out, &mut visited);
    out
}

/// A global ceiling on distinct (shape, frame) nodes the walk visits. Patterns take
/// and return a `Solid`, so `linear_pattern(linear_pattern(…))` fans out ~64^depth
/// distinct frames — a runaway that would hang this GUI helper (it is NOT the
/// fuel-bounded sandbox evaluator, so nothing else caps it). Bail once exceeded: the
/// emitted dim set truncates at a deterministic point (the walk order is fixed) rather
/// than the tool hanging. No real part approaches this — a 1000-copy pattern re-walks
/// its base at most [`MAX_PATTERN_WALK`] times per level.
const MAX_WALK_FRAMES: usize = 200_000;

/// Quantize a frame into a stable, hashable fingerprint (floats can't be `Eq`) — the
/// shape id, the translation, AND the full 3×3 rotation, all quantized at 1e-4 (the
/// drawing quantum). Including the rotation is what lets the SAME shape reached under
/// two DIFFERENT rotations about the same point (identical translation) emit both
/// copies' dims instead of collapsing the second into the first.
fn frame_key(shape: ShapeId, frame: &Xform) -> (usize, [i64; 3], [i64; 9]) {
    let q = |v: f64| (v * 1.0e4).round() as i64;
    let r = &frame.r;
    (
        shape.0,
        [q(frame.t[0]), q(frame.t[1]), q(frame.t[2])],
        [
            q(r[0][0]),
            q(r[0][1]),
            q(r[0][2]),
            q(r[1][0]),
            q(r[1][1]),
            q(r[1][2]),
            q(r[2][0]),
            q(r[2][1]),
            q(r[2][2]),
        ],
    )
}

fn walk(
    design: &Design,
    id: ShapeId,
    frame: Xform,
    out: &mut Vec<DrivenDim>,
    visited: &mut std::collections::BTreeSet<(usize, [i64; 3], [i64; 9])>,
) {
    // Runaway guard: once the walk has visited MAX_WALK_FRAMES distinct frames, stop.
    // This bounds pathologically nested patterns (~64^depth frames) to a finite,
    // deterministic amount of work instead of hanging the configure GUI.
    if visited.len() >= MAX_WALK_FRAMES {
        return;
    }

    let Some(shape) = design.shapes.get(id.0) else {
        return;
    };

    // Guard against re-walking the SAME shape at the SAME frame (a shared
    // sub-graph reachable by two pass-through parents). A pattern's per-copy walk
    // uses distinct frames, so each copy still gets its own dimensions.
    let key = frame_key(id, &frame);
    if !visited.insert(key) {
        return;
    }

    match &shape.kind {
        // --- Transforms: compose into the frame, recurse into the base. ---------
        ShapeKind::Translate { dx, dy, dz } => {
            // Kernel `lower_translate` is `frame ∘ T` (translate in the base's LOCAL
            // frame). `compose(&inner)` is `self ∘ inner`, so compose on the RIGHT.
            let f = frame.compose(&Xform::translation(dx.value, dy.value, dz.value));
            if let Some(&base) = shape.inputs.first() {
                walk(design, base, f, out, visited);
            }
        }
        ShapeKind::Rotate { ax, ay, az, angle } => {
            // Kernel `lower_rotate` is `frame ∘ R` (rotate about the axis through the
            // base's LOCAL origin) — compose the rotation on the RIGHT.
            let f = frame.compose(&Xform::rotation(ax.value, ay.value, az.value, angle.value));
            if let Some(&base) = shape.inputs.first() {
                walk(design, base, f, out, visited);
            }
        }
        ShapeKind::Mirror { nx, ny, nz } => {
            // Kernel `lower_mirror` reflects across the plane through the base's LOCAL
            // origin (`frame ∘ M`) — compose the reflection on the RIGHT, like Rotate.
            let f = frame.compose(&Xform::mirror(nx.value, ny.value, nz.value));
            if let Some(&base) = shape.inputs.first() {
                walk(design, base, f, out, visited);
            }
        }

        // --- Patterns: emit own dims, then re-walk the base once per copy. -------
        ShapeKind::LinearPattern { count, spacing } => {
            emit_pattern_count(out, design, id, count);
            emit_linear_spacing(out, design, id, &frame, spacing);
            if let Some(&base) = shape.inputs.first() {
                let copies = pattern_copies(count.value);
                for k in 0..copies {
                    // Kernel per-copy: `frame ∘ T(off)`.
                    let off = crate::placement::linear_pattern_offset(k, spacing.value);
                    let f = frame.compose(&Xform::translation(off[0], off[1], off[2]));
                    walk(design, base, f, out, visited);
                }
            }
        }
        ShapeKind::CircularPattern { count, radius } => {
            emit_pattern_count(out, design, id, count);
            emit_circular_radius(out, design, id, &frame, radius);
            if let Some(&base) = shape.inputs.first() {
                let n = count.value.round() as i64;
                let copies = pattern_copies(count.value);
                let arm = crate::placement::circular_pattern_arm(radius.value);
                for k in 0..copies {
                    // Match the kernel `lower_circular_pattern`: each copy is
                    // `rotate_z(translate(base, arm), theta)`, i.e. world =
                    // `frame ∘ Rz(theta) ∘ T(arm)`. Compose right-to-left.
                    let theta = crate::placement::circular_pattern_angle(k, n);
                    let f = frame
                        .compose(&Xform::rotation(0.0, 0.0, 1.0, theta))
                        .compose(&Xform::translation(arm[0], arm[1], arm[2]));
                    walk(design, base, f, out, visited);
                }
            }
        }

        // --- Core leaves: emit intrinsic dims anchored via the frame. ------------
        ShapeKind::Box { dx, dy, dz } => emit_box(out, design, id, &frame, dx, dy, dz),
        ShapeKind::Cylinder { diameter, height } => {
            emit_cylinder(out, design, id, &frame, diameter, height)
        }
        ShapeKind::Cone {
            base_diameter,
            top_diameter,
            height,
        } => emit_cone(out, design, id, &frame, base_diameter, top_diameter, height),
        ShapeKind::Revolve {
            width,
            height,
            angle,
        } => emit_revolve(out, design, id, &frame, width, height, angle),

        // --- Pass-through / composer / unmeasured nodes: recurse all inputs. -----
        // Cut/Union/Fillet/Chamfer/BoreHole/etc. carry no intrinsic driven
        // dimension of their own (a fillet radius is a v2 concern); the features
        // INSIDE them anchor where they sit, so recurse every input at the SAME
        // frame.
        _ => {
            for &input in &shape.inputs {
                walk(design, input, frame, out, visited);
            }
        }
    }
}

/// The number of pattern copies whose base we re-walk for feature dimensions —
/// `count` rounded to a positive integer, capped at [`MAX_PATTERN_WALK`].
fn pattern_copies(count: f64) -> i64 {
    let n = count.round() as i64;
    n.clamp(0, MAX_PATTERN_WALK)
}

/// The provenance recorded for `(shape, dim_index)`, or [`Provenance::None`].
fn prov(design: &Design, shape: ShapeId, dim_index: usize) -> Provenance {
    design
        .dim_provenance
        .iter()
        .find(|e| e.shape == shape && e.dim_index == dim_index)
        .map(|e| e.provenance.clone())
        .unwrap_or(Provenance::None)
}

#[allow(clippy::too_many_arguments)]
fn push(
    out: &mut Vec<DrivenDim>,
    design: &Design,
    shape: ShapeId,
    dim_index: usize,
    value: Quantity,
    kind: DimKind,
    a: [f64; 3],
    b: [f64; 3],
    normal: [f64; 3],
) {
    out.push(DrivenDim {
        shape,
        dim_index,
        value,
        kind,
        a,
        b,
        normal,
        provenance: prov(design, shape, dim_index),
    });
}

// ---------------------------------------------------------------------------
// Per-kind emitters.
// ---------------------------------------------------------------------------

#[allow(clippy::too_many_arguments)]
fn emit_box(
    out: &mut Vec<DrivenDim>,
    design: &Design,
    id: ShapeId,
    f: &Xform,
    dx: &Quantity,
    dy: &Quantity,
    dz: &Quantity,
) {
    // Box occupies [0,dx]x[0,dy]x[0,dz] in its local frame (corner at origin).
    // dx along +X, dy along +Y, dz along +Z, each anchored at a box corner edge.
    let origin = f.apply([0.0, 0.0, 0.0]);
    push(
        out,
        design,
        id,
        0,
        *dx,
        DimKind::Linear,
        origin,
        f.apply([dx.value, 0.0, 0.0]),
        unit_dir(f, [0.0, 0.0, 1.0]),
    );
    push(
        out,
        design,
        id,
        1,
        *dy,
        DimKind::Linear,
        origin,
        f.apply([0.0, dy.value, 0.0]),
        unit_dir(f, [0.0, 0.0, 1.0]),
    );
    push(
        out,
        design,
        id,
        2,
        *dz,
        DimKind::Linear,
        origin,
        f.apply([0.0, 0.0, dz.value]),
        unit_dir(f, [1.0, 0.0, 0.0]),
    );
}

fn emit_cylinder(
    out: &mut Vec<DrivenDim>,
    design: &Design,
    id: ShapeId,
    f: &Xform,
    diameter: &Quantity,
    height: &Quantity,
) {
    let r = diameter.value / 2.0;
    // Diameter spans the base circle across the axis (-r .. +r along local X).
    push(
        out,
        design,
        id,
        0,
        *diameter,
        DimKind::Diameter,
        f.apply([-r, 0.0, 0.0]),
        f.apply([r, 0.0, 0.0]),
        unit_dir(f, [0.0, 0.0, 1.0]),
    );
    // Height runs along the axis from the base (z=0) to z=h.
    push(
        out,
        design,
        id,
        1,
        *height,
        DimKind::Linear,
        f.apply([0.0, 0.0, 0.0]),
        f.apply([0.0, 0.0, height.value]),
        unit_dir(f, [1.0, 0.0, 0.0]),
    );
}

#[allow(clippy::too_many_arguments)]
fn emit_cone(
    out: &mut Vec<DrivenDim>,
    design: &Design,
    id: ShapeId,
    f: &Xform,
    base_d: &Quantity,
    top_d: &Quantity,
    height: &Quantity,
) {
    let rb = base_d.value / 2.0;
    let rt = top_d.value / 2.0;
    // Base diameter at the z=0 plane.
    push(
        out,
        design,
        id,
        0,
        *base_d,
        DimKind::Diameter,
        f.apply([-rb, 0.0, 0.0]),
        f.apply([rb, 0.0, 0.0]),
        unit_dir(f, [0.0, 0.0, 1.0]),
    );
    // Top diameter at the z=height plane.
    push(
        out,
        design,
        id,
        1,
        *top_d,
        DimKind::Diameter,
        f.apply([-rt, 0.0, height.value]),
        f.apply([rt, 0.0, height.value]),
        unit_dir(f, [0.0, 0.0, 1.0]),
    );
    // Height along the axis.
    push(
        out,
        design,
        id,
        2,
        *height,
        DimKind::Linear,
        f.apply([0.0, 0.0, 0.0]),
        f.apply([0.0, 0.0, height.value]),
        unit_dir(f, [1.0, 0.0, 0.0]),
    );
}

#[allow(clippy::too_many_arguments)]
fn emit_revolve(
    out: &mut Vec<DrivenDim>,
    design: &Design,
    id: ShapeId,
    f: &Xform,
    width: &Quantity,
    height: &Quantity,
    angle: &Quantity,
) {
    // The section sits in the X-Z half-plane with its inner edge on the axis:
    // width is radial (local X 0..width), height is axial (local Z 0..height).
    push(
        out,
        design,
        id,
        0,
        *width,
        DimKind::Linear,
        f.apply([0.0, 0.0, 0.0]),
        f.apply([width.value, 0.0, 0.0]),
        unit_dir(f, [0.0, 0.0, 1.0]),
    );
    push(
        out,
        design,
        id,
        1,
        *height,
        DimKind::Linear,
        f.apply([0.0, 0.0, 0.0]),
        f.apply([0.0, 0.0, height.value]),
        unit_dir(f, [1.0, 0.0, 0.0]),
    );
    // The swept angle — an angular label anchored at the axis origin (v1: the
    // endpoints span the section's outer corner before/at the swept extent).
    push(
        out,
        design,
        id,
        2,
        *angle,
        DimKind::Angular,
        f.apply([width.value, 0.0, 0.0]),
        f.apply([
            width.value * angle.value.cos(),
            width.value * angle.value.sin(),
            0.0,
        ]),
        unit_dir(f, [0.0, 0.0, 1.0]),
    );
}

/// Emit a pattern's `count` dimension (dim_index 0) — a pure label, no geometry,
/// so its endpoints both sit at the frame origin.
fn emit_pattern_count(out: &mut Vec<DrivenDim>, design: &Design, id: ShapeId, count: &Quantity) {
    out.push(DrivenDim {
        shape: id,
        dim_index: 0,
        value: *count,
        kind: DimKind::Count,
        a: [0.0, 0.0, 0.0],
        b: [0.0, 0.0, 0.0],
        normal: [0.0, 0.0, 1.0],
        provenance: prov(design, id, 0),
    });
}

/// Emit a `linear_pattern`'s `spacing` dimension (dim_index 1) — the offset between
/// copy 0 and copy 1, measured along the pattern axis from the current frame.
fn emit_linear_spacing(
    out: &mut Vec<DrivenDim>,
    design: &Design,
    id: ShapeId,
    f: &Xform,
    spacing: &Quantity,
) {
    let a = f.apply([0.0, 0.0, 0.0]);
    let b = f.apply([0.0, 0.0, spacing.value]);
    push(
        out,
        design,
        id,
        1,
        *spacing,
        DimKind::Linear,
        a,
        b,
        unit_dir(f, [1.0, 0.0, 0.0]),
    );
}

/// Emit a `circular_pattern`'s `radius` dimension (dim_index 1) — the bolt-circle
/// radius, measured from the axis out along +X from the current frame.
fn emit_circular_radius(
    out: &mut Vec<DrivenDim>,
    design: &Design,
    id: ShapeId,
    f: &Xform,
    radius: &Quantity,
) {
    let a = f.apply([0.0, 0.0, 0.0]);
    let b = f.apply([radius.value, 0.0, 0.0]);
    push(
        out,
        design,
        id,
        1,
        *radius,
        DimKind::Radius,
        a,
        b,
        unit_dir(f, [0.0, 0.0, 1.0]),
    );
}

/// Rotate a local direction into world space by the frame's rotation (ignoring its
/// translation), then normalize — a witness/offset hint that follows the frame's
/// orientation. A degenerate (zero) result falls back to `+Z`.
fn unit_dir(f: &Xform, local: [f64; 3]) -> [f64; 3] {
    let rotated = [
        f.r[0][0] * local[0] + f.r[0][1] * local[1] + f.r[0][2] * local[2],
        f.r[1][0] * local[0] + f.r[1][1] * local[1] + f.r[1][2] * local[2],
        f.r[2][0] * local[0] + f.r[2][1] * local[1] + f.r[2][2] * local[2],
    ];
    let len = (rotated[0].powi(2) + rotated[1].powi(2) + rotated[2].powi(2)).sqrt();
    if len > 0.0 {
        [rotated[0] / len, rotated[1] / len, rotated[2] / len]
    } else {
        [0.0, 0.0, 1.0]
    }
}

// ---------------------------------------------------------------------------
// Orthographic projection into one drawing view.
// ---------------------------------------------------------------------------

/// A driven dimension projected into one 2D drawing view, ready for the GUI to
/// render. Page coordinates follow the `draw.rs` HLR convention:
/// `page(p) = (p · (up × dir), p · up)`.
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedDim {
    /// The view this projection is for.
    pub view: ViewDir,
    /// The first endpoint, in page coordinates `(x, y)`.
    pub a2: (f64, f64),
    /// The second endpoint, in page coordinates.
    pub b2: (f64, f64),
    /// The midpoint of `a2`/`b2` (a placement anchor for the value label).
    pub mid: (f64, f64),
    /// A suggested 2D offset direction for the dimension line (the projected
    /// witness normal, or — if it foreshortens to a point — the in-page
    /// perpendicular of the dimension itself).
    pub offset_dir: (f64, f64),
    /// The measured value.
    pub value: Quantity,
    /// What this dimension measures.
    pub kind: DimKind,
    /// Where the value came from.
    pub provenance: Provenance,
    /// `true` iff the dimension is exactly one tunable arg (drag-editable).
    pub editable: bool,
}

/// Orthographically project `dims` into one drawing `view`, matching the `draw.rs`
/// HLR convention `page = (p·x, p·(dir×x))` with `x = up×dir`. A dimension whose MEASURED direction
/// (`b - a`) is nearly parallel to the view direction is dropped — it foreshortens
/// to (near) a point and is unreadable in this view. A [`DimKind::Count`] dim has
/// no geometry (both endpoints at the origin) and is ALWAYS kept (it is a label).
pub fn project_dims(dims: &[DrivenDim], view: ViewDir) -> Vec<ProjectedDim> {
    let dir = norm(view.dir());
    let up = norm(view.up());
    let vx = norm3(cross(up, dir)); // page-X
                                    // page-Y = dir × page-X — the projector's frame (`draw::frame_project`). It equals
                                    // `up` only when `up ⊥ dir` (the orthographic views); for the ISO it does not.
    let vy = cross(dir, vx);
    let page = |p: [f64; 3]| (dot(p, vx), dot(p, vy));

    let mut out = Vec::new();
    for d in dims {
        let measured = sub(d.b, d.a);
        let mlen = mag(measured);

        // A Count dim is a pure label (zero-length measured vector): always keep.
        if d.kind != DimKind::Count && mlen > 1.0e-9 {
            // Drop if the measured direction is nearly parallel to the view dir —
            // foreshortened (its in-page projection is a vanishing fraction of its
            // true length). |measured · dir| / |measured| ~ 1 ⇒ along the view.
            let along = (dot(measured, dir) / mlen).abs();
            if along > 0.999 {
                continue;
            }
        }

        let a2 = page(d.a);
        let b2 = page(d.b);
        let mid = ((a2.0 + b2.0) / 2.0, (a2.1 + b2.1) / 2.0);

        // Offset direction: project the witness normal; if it foreshortens to a
        // point in this view, fall back to the in-page perpendicular of the dim.
        let n2 = page(d.normal);
        let offset_dir = if mag2(n2) > 1.0e-9 {
            norm2(n2)
        } else {
            let dv = (b2.0 - a2.0, b2.1 - a2.1);
            if mag2(dv) > 1.0e-9 {
                norm2((-dv.1, dv.0)) // perpendicular in-page
            } else {
                (0.0, 1.0)
            }
        };

        let editable = matches!(d.provenance, Provenance::Direct { .. });
        out.push(ProjectedDim {
            view,
            a2,
            b2,
            mid,
            offset_dir,
            value: d.value,
            kind: d.kind,
            provenance: d.provenance.clone(),
            editable,
        });
    }
    out
}

// --- small vector helpers (3D + 2D) ----------------------------------------

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn mag(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}
fn norm(a: (f64, f64, f64)) -> [f64; 3] {
    norm3([a.0, a.1, a.2])
}
fn norm3(v: [f64; 3]) -> [f64; 3] {
    let m = mag(v);
    if m > 0.0 {
        [v[0] / m, v[1] / m, v[2] / m]
    } else {
        v
    }
}
fn dot2(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1
}
fn mag2(a: (f64, f64)) -> f64 {
    dot2(a, a).sqrt()
}
fn norm2(a: (f64, f64)) -> (f64, f64) {
    let m = mag2(a);
    if m > 0.0 {
        (a.0 / m, a.1 / m)
    } else {
        a
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eval::evaluate_for_configure;
    use crate::lexer::lex;
    use crate::parser::parse;
    use std::collections::BTreeMap;

    /// Parse `src`, evaluate `fn_name` in configure mode with `pinned` values, and
    /// return `(design, root)` — asserting a clean lex/parse and no eval errors.
    fn configure(src: &str, fn_name: &str, pinned: &[(&str, Quantity)]) -> (Design, ShapeId) {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        let map: BTreeMap<String, Quantity> =
            pinned.iter().map(|(k, v)| (k.to_string(), *v)).collect();
        let c = evaluate_for_configure(&parsed.program, fn_name, &map);
        assert!(
            c.diagnostics
                .iter()
                .all(|d| d.severity != crate::diag::Severity::Error),
            "configure eval errors: {:?}",
            c.diagnostics
        );
        (c.design, c.root.expect("a deliverable root"))
    }

    fn close3(a: [f64; 3], b: [f64; 3]) -> bool {
        (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6 && (a[2] - b[2]).abs() < 1e-6
    }

    /// Find the single emitted dim for `(shape == root-derived kind, dim_index)`.
    fn find(dims: &[DrivenDim], dim_index: usize, kind: DimKind) -> &DrivenDim {
        dims.iter()
            .find(|d| d.dim_index == dim_index && d.kind == kind)
            .unwrap_or_else(|| panic!("no dim_index {dim_index} of kind {kind:?} in {dims:?}"))
    }

    #[test]
    fn cylinder_diameter_and_height_anchors() {
        let src = r#"
            fn part(d: Length = 10.0mm) -> Solid {
                let z: Axis = datum_z();
                return cylinder(d, 4.0mm, z);
            }
        "#;
        let (design, root) = configure(src, "part", &[("d", Quantity::mm(10.0))]);
        let dims = driven_dimensions(&design, root);

        let dia = find(&dims, 0, DimKind::Diameter);
        assert_eq!(dia.value.value, 10.0);
        assert!(close3(dia.a, [-5.0, 0.0, 0.0]));
        assert!(close3(dia.b, [5.0, 0.0, 0.0]));
        // The diameter is built straight from `d` ⇒ editable in place.
        assert_eq!(dia.provenance, Provenance::Direct { param: "d".into() });

        let h = find(&dims, 1, DimKind::Linear);
        assert_eq!(h.value.value, 4.0);
        assert!(close3(h.a, [0.0, 0.0, 0.0]));
        assert!(close3(h.b, [0.0, 0.0, 4.0]));
        // 4.0mm is a literal ⇒ no provenance.
        assert_eq!(h.provenance, Provenance::None);
    }

    #[test]
    fn box_anchors_under_translate() {
        // move(box(2,2,2), off, 0, 0) with off=7 ⇒ box dx-dim anchors (7,0,0)->(9,0,0).
        let src = r#"
            fn part(off: Length = 7.0mm) -> Solid {
                return move(box(2.0mm, 2.0mm, 2.0mm), off, 0.0mm, 0.0mm);
            }
        "#;
        let (design, root) = configure(src, "part", &[("off", Quantity::mm(7.0))]);
        let dims = driven_dimensions(&design, root);
        let dx = find(&dims, 0, DimKind::Linear);
        assert_eq!(dx.value.value, 2.0);
        assert!(close3(dx.a, [7.0, 0.0, 0.0]), "got a={:?}", dx.a);
        assert!(close3(dx.b, [9.0, 0.0, 0.0]), "got b={:?}", dx.b);
    }

    #[test]
    fn plain_box_hand_computed_anchors() {
        let src = r#"
            fn part() -> Solid {
                return box(20.0mm, 30.0mm, 40.0mm);
            }
        "#;
        let (design, root) = configure(src, "part", &[]);
        let dims = driven_dimensions(&design, root);

        let dx = &dims[0];
        assert_eq!(dx.dim_index, 0);
        assert!(close3(dx.a, [0.0, 0.0, 0.0]) && close3(dx.b, [20.0, 0.0, 0.0]));
        let dy = &dims[1];
        assert_eq!(dy.dim_index, 1);
        assert!(close3(dy.a, [0.0, 0.0, 0.0]) && close3(dy.b, [0.0, 30.0, 0.0]));
        let dz = &dims[2];
        assert_eq!(dz.dim_index, 2);
        assert!(close3(dz.a, [0.0, 0.0, 0.0]) && close3(dz.b, [0.0, 0.0, 40.0]));
    }

    #[test]
    fn box_height_dropped_in_top_present_in_front() {
        let src = r#"
            fn part() -> Solid {
                return box(20.0mm, 30.0mm, 40.0mm);
            }
        "#;
        let (design, root) = configure(src, "part", &[]);
        let dims = driven_dimensions(&design, root);

        // dz runs along +Z. In TOP (seen from above, along the Z axis) it foreshortens ⇒
        // dropped.
        let top = project_dims(&dims, ViewDir::Top);
        // The dz value (40) must not survive as a linear dim in TOP.
        assert!(
            !top.iter()
                .any(|p| p.kind == DimKind::Linear && p.value.value == 40.0),
            "dz should be dropped in TOP, got {top:?}"
        );
        // dx (20) and dy (30) lie in the XY page ⇒ both present in TOP.
        assert!(top.iter().any(|p| p.value.value == 20.0));
        assert!(top.iter().any(|p| p.value.value == 30.0));

        // In FRONT (seen from -Y) dz is vertical ⇒ present; dy foreshortens.
        let front = project_dims(&dims, ViewDir::Front);
        let dz_front = front
            .iter()
            .find(|p| p.value.value == 40.0)
            .expect("dz present in FRONT");
        // FRONT page basis: up=(0,0,1), dir=(0,-1,0) ⇒ vx = up×dir = (1,0,0).
        // dz endpoints (0,0,0)->(0,0,40) page to (0,0)->(0,40).
        assert!((dz_front.a2.0 - 0.0).abs() < 1e-6 && (dz_front.a2.1 - 0.0).abs() < 1e-6);
        assert!((dz_front.b2.0 - 0.0).abs() < 1e-6 && (dz_front.b2.1 - 40.0).abs() < 1e-6);
        // dy (along +Y) foreshortens in FRONT ⇒ dropped.
        assert!(!front.iter().any(|p| p.value.value == 30.0));
    }

    #[test]
    fn page_coords_match_up_cross_dir_on_known_point() {
        // A box dx-dim (0,0,0)->(20,0,0) in FRONT: vx = up×dir = (1,0,0), up=(0,0,1).
        // page((20,0,0)) = ((20,0,0)·(1,0,0), (20,0,0)·(0,0,1)) = (20, 0).
        let src = r#"fn part() -> Solid { return box(20.0mm, 30.0mm, 40.0mm); }"#;
        let (design, root) = configure(src, "part", &[]);
        let dims = driven_dimensions(&design, root);
        let front = project_dims(&dims, ViewDir::Front);
        let dx = front
            .iter()
            .find(|p| p.value.value == 20.0)
            .expect("dx in FRONT");
        assert!((dx.a2.0).abs() < 1e-6 && (dx.a2.1).abs() < 1e-6);
        assert!((dx.b2.0 - 20.0).abs() < 1e-6 && (dx.b2.1).abs() < 1e-6);
    }

    #[test]
    fn provenance_flows_onto_projected_and_editable_only_for_direct() {
        let src = r#"
            fn part(d: Length = 10.0mm) -> Solid {
                let z: Axis = datum_z();
                return cylinder(d, 4.0mm, z);
            }
        "#;
        let (design, root) = configure(src, "part", &[("d", Quantity::mm(10.0))]);
        let dims = driven_dimensions(&design, root);
        // The diameter spans local X; pick a view where it is readable (FRONT).
        let front = project_dims(&dims, ViewDir::Front);
        let dia = front
            .iter()
            .find(|p| p.kind == DimKind::Diameter)
            .expect("diameter projected in FRONT");
        assert_eq!(dia.provenance, Provenance::Direct { param: "d".into() });
        assert!(dia.editable, "Direct provenance ⇒ editable");

        // The literal height is NOT editable.
        let h = front
            .iter()
            .find(|p| p.kind == DimKind::Linear && p.value.value == 4.0);
        // Height runs along +Z (FRONT-vertical) so it survives projection.
        let h = h.expect("height projected in FRONT");
        assert_eq!(h.provenance, Provenance::None);
        assert!(!h.editable, "literal ⇒ not editable");
    }

    #[test]
    fn linear_pattern_emits_count_spacing_and_per_copy_features() {
        let src = r#"
            fn part(n: Count = 3, s: Length = 5.0mm) -> Solid {
                let z: Axis = datum_z();
                return linear_pattern(box(2.0mm, 2.0mm, 2.0mm), n, s, z);
            }
        "#;
        let (design, root) = configure(
            src,
            "part",
            &[("n", Quantity::count(3.0)), ("s", Quantity::mm(5.0))],
        );
        let dims = driven_dimensions(&design, root);

        // The pattern's own count + spacing dims.
        let cnt = find(&dims, 0, DimKind::Count);
        assert_eq!(cnt.value.value, 3.0);
        assert_eq!(cnt.provenance, Provenance::Direct { param: "n".into() });
        let sp = find(&dims, 1, DimKind::Linear);
        assert_eq!(sp.value.value, 5.0);
        assert_eq!(sp.provenance, Provenance::Direct { param: "s".into() });

        // Per copy (3 copies): the box dx-dim is re-emitted at z = 0, 5, 10.
        let box_dx: Vec<&DrivenDim> = dims
            .iter()
            .filter(|d| d.dim_index == 0 && d.kind == DimKind::Linear && d.value.value == 2.0)
            .collect();
        assert_eq!(box_dx.len(), 3, "one box-dx per copy");
        let zs: Vec<f64> = box_dx.iter().map(|d| d.a[2]).collect();
        assert!(
            zs.contains(&0.0) && zs.contains(&5.0) && zs.contains(&10.0),
            "zs={zs:?}"
        );
    }

    #[test]
    fn driven_dimensions_is_deterministic() {
        let src = r#"fn part() -> Solid { return box(20.0mm, 30.0mm, 40.0mm); }"#;
        let (design, root) = configure(src, "part", &[]);
        let a = driven_dimensions(&design, root);
        let b = driven_dimensions(&design, root);
        assert_eq!(a, b);
    }

    #[test]
    fn rotate_of_move_box_anchor_matches_kernel() {
        // rotate(move(box, 7, 0, 0), +Z, 90°): the moved box origin is at world
        // (7,0,0) BEFORE rotation; +90° about +Z sends it to (0,7,0). The kernel
        // order is `frame ∘ R ∘ T` — the box dx-dim must anchor at the same place.
        let src = r#"
            fn part() -> Solid {
                return rotate(move(box(2.0mm, 2.0mm, 2.0mm), 7.0mm, 0.0mm, 0.0mm),
                              0.0, 0.0, 1.0, 90deg);
            }
        "#;
        let (design, root) = configure(src, "part", &[]);
        let dims = driven_dimensions(&design, root);
        let dx = find(&dims, 0, DimKind::Linear);
        // a = R(T(0,0,0)) = R(7,0,0) = (0,7,0); b = R(9,0,0) = (0,9,0).
        assert!(close3(dx.a, [0.0, 7.0, 0.0]), "got a={:?}", dx.a);
        assert!(close3(dx.b, [0.0, 9.0, 0.0]), "got b={:?}", dx.b);
    }

    #[test]
    fn mirror_of_move_box_anchor_matches_kernel() {
        // mirror(move(box, 7, 0, 0), 1, 0, 0): reflect x → −x through the local origin
        // (kernel order `frame ∘ M ∘ T`). The dx-dim runs (7,0,0)→(9,0,0) before the
        // reflection, so (−7,0,0)→(−9,0,0) after it.
        let src = r#"
            fn part() -> Solid {
                return mirror(move(box(2.0mm, 2.0mm, 2.0mm), 7.0mm, 0.0mm, 0.0mm),
                              1.0, 0.0, 0.0);
            }
        "#;
        let (design, root) = configure(src, "part", &[]);
        let dims = driven_dimensions(&design, root);
        let dx = find(&dims, 0, DimKind::Linear);
        assert!(close3(dx.a, [-7.0, 0.0, 0.0]), "got a={:?}", dx.a);
        assert!(close3(dx.b, [-9.0, 0.0, 0.0]), "got b={:?}", dx.b);
    }

    #[test]
    fn move_of_rotate_box_anchor_matches_kernel() {
        // move(rotate(box, +Z, 90°), 5, 0, 0): rotate FIRST in the local frame, then
        // translate in world — kernel order `frame ∘ T ∘ R`. The box dx-dim's local
        // +X (2,0,0) rotates to (0,2,0), then translates to (5,2,0); the origin
        // rotates to itself and translates to (5,0,0).
        let src = r#"
            fn part() -> Solid {
                return move(rotate(box(2.0mm, 2.0mm, 2.0mm), 0.0, 0.0, 1.0, 90deg),
                            5.0mm, 0.0mm, 0.0mm);
            }
        "#;
        let (design, root) = configure(src, "part", &[]);
        let dims = driven_dimensions(&design, root);
        let dx = find(&dims, 0, DimKind::Linear);
        assert!(close3(dx.a, [5.0, 0.0, 0.0]), "got a={:?}", dx.a);
        assert!(close3(dx.b, [5.0, 2.0, 0.0]), "got b={:?}", dx.b);
    }

    #[test]
    fn pattern_under_rotate_per_copy_anchors() {
        // A linear pattern (copies march along +Z) nested under a +90° rotation about
        // +X: +Z maps to -Y, so copy k's origin lands at (0, -5k, 0). Proves per-copy
        // frames compose in kernel order (`frame ∘ T(off)`).
        let src = r#"
            fn part() -> Solid {
                let z: Axis = datum_z();
                return rotate(linear_pattern(box(2.0mm, 2.0mm, 2.0mm), 3, 5.0mm, z),
                              1.0, 0.0, 0.0, 90deg);
            }
        "#;
        let (design, root) = configure(src, "part", &[]);
        let dims = driven_dimensions(&design, root);
        // Box dx-dims are re-emitted per copy (value 2.0). Copy 1 origin ⇒ (0,-5,0).
        let box_dx: Vec<&DrivenDim> = dims
            .iter()
            .filter(|d| d.dim_index == 0 && d.kind == DimKind::Linear && d.value.value == 2.0)
            .collect();
        assert!(
            box_dx.iter().any(|d| close3(d.a, [0.0, -5.0, 0.0])),
            "expected a copy anchored at (0,-5,0), got {:?}",
            box_dx.iter().map(|d| d.a).collect::<Vec<_>>()
        );
        assert!(
            box_dx.iter().any(|d| close3(d.a, [0.0, -10.0, 0.0])),
            "expected a copy anchored at (0,-10,0)"
        );
    }

    #[test]
    fn reused_shape_under_two_rotations_emits_both() {
        // The SAME box shape is reached twice — once un-rotated, once rotated +90°
        // about +Z. Both frames have the identical (zero) translation, so keying the
        // visited-set on translation alone would drop the second copy's dims. With the
        // rotation in the key, BOTH box dx-dims are emitted.
        let src = r#"
            fn part() -> Solid {
                let b: Solid = box(2.0mm, 2.0mm, 2.0mm);
                return union(b, rotate(b, 0.0, 0.0, 1.0, 90deg));
            }
        "#;
        let (design, root) = configure(src, "part", &[]);
        let dims = driven_dimensions(&design, root);
        let box_dx: Vec<&DrivenDim> = dims
            .iter()
            .filter(|d| d.dim_index == 0 && d.kind == DimKind::Linear && d.value.value == 2.0)
            .collect();
        assert_eq!(box_dx.len(), 2, "both copies emit a box dx-dim: {box_dx:?}");
        // The un-rotated copy spans +X to (2,0,0); the rotated one to (0,2,0).
        assert!(
            box_dx.iter().any(|d| close3(d.b, [2.0, 0.0, 0.0])),
            "un-rotated copy present"
        );
        assert!(
            box_dx.iter().any(|d| close3(d.b, [0.0, 2.0, 0.0])),
            "rotated copy present"
        );
    }
}
