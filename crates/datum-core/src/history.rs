//! Construction-history READERS — pure, backend-independent functions over a
//! [`Design`] that descend a shape's `inputs[0]` construction history to read a
//! fact about the underlying solid.
//!
//! These are shared by the geometry lowerer (`geom`) and the assembly / insertion
//! / accessibility solvers so they all AGREE on a shape's axial height, its
//! imported-solid identity, and the design's deliverable root — instead of each
//! carrying its own (drifting) copy.
//!
//! Three distinct invariance classes drive the rules here:
//!  - **Intrinsic axial-Z height** ([`shape_height`]): CONSERVATIVE — an exact
//!    height for an on-axis primitive (`Cylinder`/`Gear`/`Box`/`BoreHole`), peeling
//!    only the identity `move` and a `+Z`-preserving `rotate`; a non-identity `move`,
//!    a non-Z `rotate`, a `union`, or an imported B-rep returns `None` so the caller
//!    routes loudly rather than guessing.
//!  - **On-axis `+Z` interval** ([`shape_z_interval`]): the EXACT `(z_min, z_max)` a
//!    shape occupies on the bore axis (`x = y = 0`), FOLLOWING a pure-`+Z` move and a
//!    `+Z` rotation, returning `None` for an XY move / non-Z rotate / union / import.
//!    Used by `lower_bore_hole` to size AND place the through-cutter.
//!  - **Identity / on-disk format** ([`strip_rigid_transforms`]): invariant under
//!    BOTH `move` and `rotate` (a moved/rotated bought part is still that bought
//!    part) — so peel both, all the way to the leaf.
//!
//! Every walk is BOUNDED by `design.shapes.len() + 1` (the IR is acyclic; the cap
//! is defensive against a malformed cycle) — never an unbounded loop.

use crate::ir::{Design, ShapeId, ShapeKind};

/// EPS for treating a rotation-axis component as zero (the direction is a unitless
/// ratio, so a small absolute threshold is the right test).
const AXIS_EPS: f64 = 1e-9;

/// The intrinsic axial (`+Z`) height (mm) of a shape, descending construction
/// history — CONSERVATIVE: an exact height for an on-axis primitive, else `None`.
/// Position-INDEPENDENT (the assembly / insertion / accessibility stack readers
/// want the part's intrinsic Z-extent, not where it sits): `Cylinder`/`Gear`/`Box`
/// report their height/width/`dz`; `BoreHole` keeps the blank's height; a `move` is
/// peeled ONLY when it is the identity (`dx≈dy≈dz≈0`) — a non-identity move shifts
/// the part but does NOT change its intrinsic height, yet peeling it here would let
/// a consumer treat a moved part's frame as the base frame, so we stay safe and
/// return `None`; a `rotate` is peeled ONLY when it preserves the `+Z` axis
/// ([`rotation_preserves_z`]). A `union` or an imported B-rep has no IR-readable
/// height → `None` (the caller routes that loudly, never guesses).
///
/// This is strictly ≥ the pre-diff safe set (it now reads `Box`, the identity move,
/// and the Z-rotate exactly) and identical (`None`) for the ambiguous cases — so it
/// adds NO new false-safe. The deeper "use the exact `z_max` for the assembly stack
/// top" refinement (via [`shape_z_interval`]) is deferred (see `TODOS.md`).
///
/// Iterative, BOUNDED by `design.shapes.len() + 1` — never loops on a malformed
/// cycle.
pub(crate) fn shape_height(design: &Design, id: ShapeId) -> Option<f64> {
    let mut cur = id;
    let mut guard = design.shapes.len() + 1;
    loop {
        if guard == 0 {
            return None;
        }
        guard -= 1;
        let s = design.shapes.get(cur.0)?;
        match &s.kind {
            ShapeKind::Cylinder { height, .. } => return Some(height.value),
            // A cone/frustum is an analytic primitive on `+Z` (base at `Z = 0`,
            // top at `Z = height`), so its intrinsic axial height is `height`,
            // exactly like a cylinder.
            ShapeKind::Cone { height, .. } => return Some(height.value),
            ShapeKind::Gear { width, .. } => return Some(width.value),
            // A rectangular blank/part's axial height is its `dz` extent.
            ShapeKind::Box { dz, .. } => return Some(dz.value),
            ShapeKind::BoreHole { .. } => {
                cur = *s.inputs.first()?;
            }
            // A `move` preserves the intrinsic height, but a NON-identity move shifts
            // the part off the base frame; peeling it here would let a consumer mistake
            // the moved frame for the base frame. Peel only the identity; else `None`.
            ShapeKind::Translate { dx, dy, dz } => {
                if dx.value.abs() < AXIS_EPS
                    && dy.value.abs() < AXIS_EPS
                    && dz.value.abs() < AXIS_EPS
                {
                    cur = *s.inputs.first()?;
                } else {
                    return None;
                }
            }
            // `rotate` keeps the axial height ONLY when it preserves the `+Z` axis;
            // a non-Z rotation tilts the part, so its Z-extent is no longer the
            // intrinsic height.
            // (A rotation that does NOT preserve `+Z` falls through to `_ => None`.)
            ShapeKind::Rotate {
                ax, ay, az, angle, ..
            } if rotation_preserves_z(ax.value, ay.value, az.value, angle.value) => {
                cur = *s.inputs.first()?;
            }
            _ => return None,
        }
    }
}

/// How wide (mm) the widest bore right through a shape whose [`shape_height`] is known is (0: it has none):
/// besides those its base primitive, a block, a cylinder or a gear, has no holes. `None`: any other shape.
pub(crate) fn widest_bore(design: &Design, id: ShapeId) -> Option<f64> {
    shape_height(design, id)?;
    let (mut cur, mut widest) = (id, 0.0_f64);
    for _ in 0..=design.shapes.len() {
        let s = design.shapes.get(cur.0)?;
        match &s.kind {
            ShapeKind::BoreHole { bore } => widest = widest.max(bore.value),
            ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } => {}
            ShapeKind::Cone { .. } => return None,
            _ => return Some(widest),
        }
        cur = *s.inputs.first()?;
    }
    None
}

/// The IR number [`shape_height`] reads — the height / `dz` / width slot of the base
/// primitive, found by the same walk — or `None` exactly when [`shape_height`] is `None`.
/// The parametric export expresses a legacy `+Z` stack offset by that slot's expression.
pub fn shape_height_slot(design: &Design, id: ShapeId) -> Option<crate::param::Slot> {
    use crate::param::slots::ShapeField;
    let mut cur = id;
    let mut guard = design.shapes.len() + 1;
    loop {
        if guard == 0 {
            return None;
        }
        guard -= 1;
        let s = design.shapes.get(cur.0)?;
        let field = match &s.kind {
            ShapeKind::Cylinder { .. } | ShapeKind::Cone { .. } => ShapeField::Height,
            ShapeKind::Gear { .. } => ShapeField::Width,
            ShapeKind::Box { .. } => ShapeField::Dz,
            ShapeKind::BoreHole { .. } => {
                cur = *s.inputs.first()?;
                continue;
            }
            ShapeKind::Translate { dx, dy, dz }
                if dx.value.abs() < AXIS_EPS
                    && dy.value.abs() < AXIS_EPS
                    && dz.value.abs() < AXIS_EPS =>
            {
                cur = *s.inputs.first()?;
                continue;
            }
            ShapeKind::Rotate {
                ax, ay, az, angle, ..
            } if rotation_preserves_z(ax.value, ay.value, az.value, angle.value) => {
                cur = *s.inputs.first()?;
                continue;
            }
            _ => return None,
        };
        return Some(crate::param::Slot::Shape { shape: cur, field });
    }
}

/// The exact `+Z` interval `(z_min, z_max)` (mm) a shape occupies ON THE BORE AXIS
/// (`x = y = 0`), in the global frame, descending construction history — or `None`
/// when the IR cannot know it exactly. A `+Z` origin bore commutes with a rotation
/// about `+Z` (peel) and can FOLLOW a pure-`+Z` move (shift the interval by `dz`);
/// an XY move takes the blank off the bore axis (`None`), a non-Z rotation tilts it
/// (`None`), and a `union` / imported B-rep has no IR-knowable axial extent (`None`).
///
/// Used by `lower_bore_hole` to size AND place the through-cutter so it follows a
/// `+Z`-moved blank — never a guess (a `None` becomes E0465).
///
/// Iterative, BOUNDED by `design.shapes.len() + 1` — never loops on a malformed
/// cycle.
pub fn shape_z_interval(design: &Design, id: ShapeId) -> Option<(f64, f64)> {
    let mut cur = id;
    let mut z_shift = 0.0;
    let mut guard = design.shapes.len() + 1;
    loop {
        if guard == 0 {
            return None;
        }
        guard -= 1;
        let s = design.shapes.get(cur.0)?;
        match &s.kind {
            ShapeKind::Cylinder { height, .. } => {
                return Some((z_shift, z_shift + height.value));
            }
            // A cone/frustum occupies `[0, height]` on `+Z` (base on the `Z = 0`
            // plane), exactly like a cylinder.
            ShapeKind::Cone { height, .. } => {
                return Some((z_shift, z_shift + height.value));
            }
            ShapeKind::Gear { width, .. } => return Some((z_shift, z_shift + width.value)),
            ShapeKind::Box { dz, .. } => return Some((z_shift, z_shift + dz.value)),
            ShapeKind::BoreHole { .. } => {
                cur = *s.inputs.first()?;
            }
            ShapeKind::Translate { dx, dy, dz } => {
                if dx.value.abs() < AXIS_EPS && dy.value.abs() < AXIS_EPS {
                    // Pure-`+Z` move: follow it by shifting the interval.
                    z_shift += dz.value;
                    cur = *s.inputs.first()?;
                } else {
                    // An XY move takes the blank off the bore axis.
                    return None;
                }
            }
            // (A rotation that does NOT preserve `+Z` falls through to `_ => None`.)
            ShapeKind::Rotate {
                ax, ay, az, angle, ..
            } if rotation_preserves_z(ax.value, ay.value, az.value, angle.value) => {
                cur = *s.inputs.first()?;
            }
            // Union / ImportedSolid / … : no IR-knowable axial extent.
            _ => return None,
        }
    }
}

/// True iff a `rotate(ax, ay, az, angle)` keeps the `+Z` axis fixed: the identity
/// (`angle ≈ 0`), or a rotation whose axis is parallel to Z (`ax ≈ 0 ∧ ay ≈ 0 ∧
/// az ≠ 0`). The axis components use [`AXIS_EPS`]; the angle is compared to `0`,
/// which is unit-agnostic (`0 rad == 0 deg`).
fn rotation_preserves_z(ax: f64, ay: f64, az: f64, angle: f64) -> bool {
    if angle.abs() < AXIS_EPS {
        return true;
    }
    ax.abs() < AXIS_EPS && ay.abs() < AXIS_EPS && az.abs() > AXIS_EPS
}

/// Follow `inputs[0]` through ANY `move`/`rotate` to the underlying leaf shape id —
/// for facts that are INVARIANT under rigid motion (imported-solid identity, asset
/// format). Stops at the first non-transform kind (returning its id) and returns
/// `id` unchanged if it is not transformed. Iterative, BOUNDED by
/// `design.shapes.len() + 1`.
pub(crate) fn strip_rigid_transforms(design: &Design, id: ShapeId) -> ShapeId {
    let mut cur = id;
    let mut guard = design.shapes.len() + 1;
    loop {
        if guard == 0 {
            return cur;
        }
        guard -= 1;
        let Some(s) = design.shapes.get(cur.0) else {
            return cur;
        };
        match &s.kind {
            ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } => match s.inputs.first() {
                Some(&input) => cur = input,
                None => return cur,
            },
            _ => return cur,
        }
    }
}

/// The CONSTRUCTION FRAME of a shape (located interfaces): the frame its base
/// primitive was built in — origin + axes at build, i.e. the identity — carried
/// through every `move` / `rotate` applied on the way to `id`. Frame-preserving
/// ops (`cut`, `fuse`, `fillet`, `bore_hole`, `shell`, …) are followed through
/// their FIRST operand (`inputs[0]`, the base). The walk stops at a leaf primitive
/// (`cylinder`/`cone`/`revolve`/`extrude`/`gear`: base centre on the axis, `+Z` =
/// axis; `box`: the min corner; an import: the vendor origin).
///
/// A `union` or a `linear_pattern`/`circular_pattern` on the walk has no single
/// frame (its members/copies sit at different poses) → `Err` with the reason, which
/// the caller reports as `E0356`. Iterative, BOUNDED by `design.shapes.len() + 1`.
pub(crate) fn construction_frame(
    design: &Design,
    id: ShapeId,
) -> Result<crate::ir::MateFrame, String> {
    use crate::assembly::Transform;
    let mut acc = Transform::IDENTITY;
    let mut cur = id;
    let mut guard = design.shapes.len() + 1;
    loop {
        if guard == 0 {
            return Err("the construction history is cyclic".to_string());
        }
        guard -= 1;
        let s = design
            .shapes
            .get(cur.0)
            .ok_or_else(|| "the locator references a shape that was never built".to_string())?;
        match &s.kind {
            ShapeKind::Translate { dx, dy, dz } => {
                acc = acc.compose(&Transform::translation(dx.value, dy.value, dz.value));
            }
            ShapeKind::Rotate {
                ax, ay, az, angle, ..
            } => {
                let r = Transform::rotation(ax.value, ay.value, az.value, angle.value)
                    .ok_or_else(|| "a `rotate` on the locator has a zero axis".to_string())?;
                acc = acc.compose(&r);
            }
            ShapeKind::Union => {
                return Err(
                    "the locator is (or is built on) a `union`, whose members sit at \
                            different poses"
                        .to_string(),
                )
            }
            ShapeKind::LinearPattern { .. } | ShapeKind::CircularPattern { .. } => {
                return Err(
                    "the locator is (or is built on) a pattern, whose copies sit at \
                            different poses"
                        .to_string(),
                )
            }
            ShapeKind::ImportedAssembly { .. } => {
                return Err("the locator is a multi-body `import_assembly`".to_string())
            }
            ShapeKind::Mirror { .. } => {
                return Err(
                    "the locator is (or is built on) a `mirror`, whose reflection flips \
                            handedness, so it has no rigid mate frame"
                        .to_string(),
                )
            }
            // Leaf primitives: built at the origin in their own frame.
            ShapeKind::Axis
            | ShapeKind::Cylinder { .. }
            | ShapeKind::Cone { .. }
            | ShapeKind::Box { .. }
            | ShapeKind::Revolve { .. }
            | ShapeKind::SurfacePatch { .. }
            | ShapeKind::Sphere { .. }
            | ShapeKind::RevolveProfile { .. }
            | ShapeKind::Extrude { .. }
            | ShapeKind::Sweep { .. }
            | ShapeKind::SweepSections { .. }
            | ShapeKind::Loft { .. }
            | ShapeKind::Stitch
            | ShapeKind::Thicken { .. }
            | ShapeKind::TrimSurface { .. }
            | ShapeKind::PlacedLoft { .. }
            | ShapeKind::Gear { .. }
            | ShapeKind::ImportedSolid { .. }
            | ShapeKind::Opaque => break,
            // Every other op keeps its base operand's coordinates.
            _ => {}
        }
        match s.inputs.first() {
            Some(&next) => cur = next,
            None => break,
        }
    }
    if !acc.is_finite() {
        return Err("the locator's transforms are not finite".to_string());
    }
    Ok(acc.to_frame())
}

/// Find the assembly root: the LAST shape that is not consumed as an input by any
/// other shape. The evaluator builds shapes in dependency order and appends the
/// assembly entry-point's result last, so the final un-consumed shape is the
/// deliverable. Returns `None` if the design has no shapes.
///
/// A located interface's LOCATOR solid (`provide(face, sig, locator)`) counts as
/// consumed: a frame marker built after the deliverable must never become the root.
/// So does a panel mount's custom nut solid (`panel_mount(hole, part, nut)`).
///
/// A design SCOPED to one deliverable ([`Design::scoped_to`]) has that deliverable as
/// its root.
pub(crate) fn assembly_root(design: &Design) -> Option<ShapeId> {
    if let Some(root) = design.scope_root.filter(|r| r.0 < design.shapes.len()) {
        return Some(root);
    }
    if design.shapes.is_empty() {
        return None;
    }
    // Mark every shape that appears as someone's input.
    let mut consumed = vec![false; design.shapes.len()];
    for s in &design.shapes {
        for input in &s.inputs {
            if let Some(slot) = consumed.get_mut(input.0) {
                *slot = true;
            }
        }
    }
    for iface in &design.interfaces {
        if let Some(slot) = iface.locator.and_then(|l| consumed.get_mut(l.0)) {
            *slot = true;
        }
    }
    // A `panel_mount(hole, part, nut)`'s custom nut SOLID is consumed by its connector
    // (it is placed under the panel, never the deliverable itself).
    for conn in &design.connectors {
        if let Some(crate::ir::PanelNut {
            nut: crate::ir::NutRef::Solid(id),
            ..
        }) = conn.panel_nut
        {
            if let Some(slot) = consumed.get_mut(id.0) {
                *slot = true;
            }
        }
    }
    // A retained joint's two builder features are templates the author places with
    // `move`/`rotate` (an unused one must never become the root).
    for j in &design.joints {
        for id in [j.mover, j.receiver] {
            if let Some(slot) = consumed.get_mut(id.0) {
                *slot = true;
            }
        }
    }
    // The last un-consumed shape is the deliverable.
    let mut last_unconsumed = None;
    for (i, s) in design.shapes.iter().enumerate() {
        if !consumed[i] {
            last_unconsumed = Some(s.id);
        }
    }
    last_unconsumed
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::{AssetFormat, ImportedAsset};
    use crate::span::Span;
    use crate::units::Quantity;

    fn sp() -> Span {
        Span::new(0, 0)
    }

    fn cylinder(design: &mut Design, h: f64) -> ShapeId {
        design.add_shape(
            ShapeKind::Cylinder {
                diameter: Quantity::mm(10.0),
                height: Quantity::mm(h),
            },
            sp(),
            vec![],
        )
    }

    fn box3(design: &mut Design, dz: f64) -> ShapeId {
        design.add_shape(
            ShapeKind::Box {
                dx: Quantity::mm(20.0),
                dy: Quantity::mm(30.0),
                dz: Quantity::mm(dz),
            },
            sp(),
            vec![],
        )
    }

    fn translate_by(design: &mut Design, base: ShapeId, dx: f64, dy: f64, dz: f64) -> ShapeId {
        design.add_shape(
            ShapeKind::Translate {
                dx: Quantity::mm(dx),
                dy: Quantity::mm(dy),
                dz: Quantity::mm(dz),
            },
            sp(),
            vec![base],
        )
    }

    fn rotate(design: &mut Design, base: ShapeId, ax: f64, ay: f64, az: f64, deg: f64) -> ShapeId {
        design.add_shape(
            ShapeKind::Rotate {
                ax: Quantity::ratio(ax),
                ay: Quantity::ratio(ay),
                az: Quantity::ratio(az),
                angle: Quantity::rad(deg.to_radians()),
            },
            sp(),
            vec![base],
        )
    }

    #[test]
    fn reads_primitive_heights_directly() {
        let mut d = Design::default();
        let cyl = cylinder(&mut d, 12.0);
        let gear = d.add_shape(
            ShapeKind::Gear {
                module: Quantity::mm(2.0),
                teeth: Quantity::count(20.0),
                pressure_angle: Quantity::rad(0.349),
                helix_angle: Quantity::rad(0.0),
                width: Quantity::mm(8.0),
            },
            sp(),
            vec![],
        );
        let bx = d.add_shape(
            ShapeKind::Box {
                dx: Quantity::mm(20.0),
                dy: Quantity::mm(30.0),
                dz: Quantity::mm(15.0),
            },
            sp(),
            vec![],
        );
        assert_eq!(shape_height(&d, cyl), Some(12.0));
        assert_eq!(shape_height(&d, gear), Some(8.0));
        assert_eq!(shape_height(&d, bx), Some(15.0));
    }

    #[test]
    fn shape_height_peels_the_identity_move_but_not_a_real_move() {
        // The CONSERVATIVE intrinsic-height reader: an identity move is peeled (the part
        // is in its base frame), but a NON-identity move returns None — peeling it would
        // let an assembly consumer mistake the moved frame for the base frame.
        let mut d = Design::default();
        let cyl = cylinder(&mut d, 12.0);
        let identity = translate_by(&mut d, cyl, 0.0, 0.0, 0.0);
        assert_eq!(shape_height(&d, identity), Some(12.0));
        let moved = translate_by(&mut d, cyl, 0.0, 0.0, 25.0);
        assert_eq!(shape_height(&d, moved), None);
        let moved_xy = translate_by(&mut d, cyl, 5.0, 7.0, 0.0);
        assert_eq!(shape_height(&d, moved_xy), None);
    }

    #[test]
    fn rotate_about_z_preserves_height_but_about_x_does_not() {
        let mut d = Design::default();
        let cyl = cylinder(&mut d, 12.0);
        let rz = rotate(&mut d, cyl, 0.0, 0.0, 1.0, 90.0);
        assert_eq!(shape_height(&d, rz), Some(12.0));
        let rx = rotate(&mut d, cyl, 1.0, 0.0, 0.0, 90.0);
        assert_eq!(shape_height(&d, rx), None);
    }

    #[test]
    fn identity_rotation_about_any_axis_preserves_height() {
        // An `angle == 0` rotation is the identity regardless of axis direction.
        let mut d = Design::default();
        let cyl = cylinder(&mut d, 12.0);
        let r = rotate(&mut d, cyl, 1.0, 0.0, 0.0, 0.0);
        assert_eq!(shape_height(&d, r), Some(12.0));
    }

    #[test]
    fn shape_height_of_a_union_is_none() {
        // CONSERVATIVE: a `union` has no IR-knowable intrinsic height (the deeper fused
        // operands' extents are unknown), so the reader returns None — the caller routes
        // it loudly rather than guessing the first operand's height (the round-1 false-safe).
        let mut d = Design::default();
        let bx = box3(&mut d, 12.0);
        let cyl = cylinder(&mut d, 99.0);
        let fused = d.add_shape(ShapeKind::Union, sp(), vec![bx, cyl]);
        assert_eq!(shape_height(&d, fused), None);
    }

    #[test]
    fn bore_hole_keeps_the_blank_height_through_an_identity_move() {
        let mut d = Design::default();
        let cyl = cylinder(&mut d, 12.0);
        let moved = translate_by(&mut d, cyl, 0.0, 0.0, 0.0);
        let bored = d.add_shape(
            ShapeKind::BoreHole {
                bore: Quantity::mm(4.0),
            },
            sp(),
            vec![moved],
        );
        assert_eq!(shape_height(&d, bored), Some(12.0));
    }

    #[test]
    fn strip_rigid_transforms_reaches_the_import_leaf() {
        let mut d = Design::default();
        let asset = d.add_imported_asset(ImportedAsset {
            path: "part.step".to_string(),
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: sp(),
        });
        let import = d.add_shape(ShapeKind::ImportedSolid { asset }, sp(), vec![]);
        let rotated = rotate(&mut d, import, 1.0, 0.0, 0.0, 30.0);
        let moved = translate_by(&mut d, rotated, 5.0, 7.0, 9.0);
        assert_eq!(strip_rigid_transforms(&d, moved), import);
        // An untransformed id is returned unchanged.
        assert_eq!(strip_rigid_transforms(&d, import), import);
    }

    // ---- shape_z_interval: the exact on-bore-axis +Z extent (or None) ----

    #[test]
    fn z_interval_of_a_primitive_is_zero_to_its_height() {
        let mut d = Design::default();
        let cyl = cylinder(&mut d, 12.0);
        assert_eq!(shape_z_interval(&d, cyl), Some((0.0, 12.0)));
        let bx = box3(&mut d, 15.0);
        assert_eq!(shape_z_interval(&d, bx), Some((0.0, 15.0)));
    }

    #[test]
    fn z_interval_follows_a_pure_z_move_but_not_an_xy_move() {
        let mut d = Design::default();
        let cyl = cylinder(&mut d, 12.0);
        // A pure +Z move shifts BOTH ends of the interval by dz.
        let up = translate_by(&mut d, cyl, 0.0, 0.0, 25.0);
        assert_eq!(shape_z_interval(&d, up), Some((25.0, 37.0)));
        // An XY move takes the blank off the bore axis → None.
        let sideways = translate_by(&mut d, cyl, 50.0, 0.0, 0.0);
        assert_eq!(shape_z_interval(&d, sideways), None);
    }

    #[test]
    fn z_interval_is_unchanged_by_a_z_rotation_but_none_off_z() {
        let mut d = Design::default();
        let cyl = cylinder(&mut d, 12.0);
        let rz = rotate(&mut d, cyl, 0.0, 0.0, 1.0, 90.0);
        assert_eq!(shape_z_interval(&d, rz), Some((0.0, 12.0)));
        let rx = rotate(&mut d, cyl, 1.0, 0.0, 0.0, 90.0);
        assert_eq!(shape_z_interval(&d, rx), None);
    }

    #[test]
    fn z_interval_of_a_union_or_import_is_none() {
        let mut d = Design::default();
        let bx = box3(&mut d, 12.0);
        let cyl = cylinder(&mut d, 99.0);
        let fused = d.add_shape(ShapeKind::Union, sp(), vec![bx, cyl]);
        assert_eq!(shape_z_interval(&d, fused), None);

        let asset = d.add_imported_asset(ImportedAsset {
            path: "part.step".to_string(),
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: sp(),
        });
        let import = d.add_shape(ShapeKind::ImportedSolid { asset }, sp(), vec![]);
        assert_eq!(shape_z_interval(&d, import), None);
    }

    #[test]
    fn z_interval_recurses_through_a_bore_hole() {
        let mut d = Design::default();
        let cyl = cylinder(&mut d, 12.0);
        let up = translate_by(&mut d, cyl, 0.0, 0.0, 25.0);
        let bored = d.add_shape(
            ShapeKind::BoreHole {
                bore: Quantity::mm(4.0),
            },
            sp(),
            vec![up],
        );
        assert_eq!(shape_z_interval(&d, bored), Some((25.0, 37.0)));
    }

    #[test]
    fn over_deep_chain_returns_none_without_looping() {
        // A self-referential `inputs[0]` (impossible from the evaluator, but the
        // reader must stay bounded) returns None rather than spinning.
        let mut d = Design::default();
        // Hand-forge a cycle: a Translate whose input is itself.
        let id = ShapeId(d.shapes.len());
        d.shapes.push(crate::ir::Shape {
            id,
            kind: ShapeKind::Translate {
                dx: Quantity::mm(0.0),
                dy: Quantity::mm(0.0),
                dz: Quantity::mm(0.0),
            },
            span: sp(),
            inputs: vec![id],
        });
        assert_eq!(shape_height(&d, id), None);
        assert_eq!(shape_z_interval(&d, id), None);
        // strip_rigid_transforms also terminates on the cycle (returns the node).
        assert_eq!(strip_rigid_transforms(&d, id), id);
    }
}
