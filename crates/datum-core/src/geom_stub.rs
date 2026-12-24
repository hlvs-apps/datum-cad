//! Stubbed geometry builders and measurement accessors over the IR.
//!
//! In M0 there is ZERO OCCT. The geometry builders (`cylinder`, `bore_hole`,
//! `union`) return SYMBOLIC stub shapes — nodes in the build graph, not real
//! b-reps. The measurement accessors read the parametric IR:
//! - `datum_z`, `mesh`, `center_distance` are statically derivable from the IR.
//! - `clearance` needs real geometry, so in M0 it only ever appears inside an
//!   `obligation(...)` and is recorded as deferred (never computed here).
//!
//! These are LIBRARY FUNCTIONS over the IR, invoked by the evaluator when it
//! encounters the corresponding call expressions. Signatures are frozen.
//!
//! `mesh(...)` is NOT here: resolving it requires interface bookkeeping the
//! evaluator owns (it returns a reference to a provided interface, not geometry),
//! so the evaluator handles it directly. The pure-geometry stubs live here.

use crate::ir::{
    Design, FitSymbol, MateKind, Path, PathId, Profile, ProfileId, Quantity, ShapeId, ShapeKind,
    SubShapeRef,
};
use crate::span::Span;
use crate::units::Dimension;

/// Build a symbolic Z-axis datum. In M0 this is a zero-input [`ShapeKind::Axis`]
/// node — a named construction-history reference, not geometry. Returns the new
/// shape's id.
pub fn datum_z(design: &mut Design, span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Axis, span, Vec::new())
}

/// Build a symbolic cylinder shape of the given diameter and height about an
/// axis. Returns the new shape's id, mutating `design` to record it.
///
/// The cylinder records its parametric dimensions so derived accessors (e.g.
/// `center_distance`) can read them back without geometry.
pub fn cylinder(
    design: &mut Design,
    diameter: Quantity,
    height: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Cylinder { diameter, height }, span, vec![axis])
}

/// Build a symbolic ANALYTIC cone/frustum: `base_diameter` at the base,
/// `top_diameter` at the top, over `height`, about an `axis`. Returns the new
/// shape's id, linked to the axis datum (`inputs[0]`, the same single-axis input
/// shape `cylinder` uses). Records its parametric dimensions for lowering, like
/// `cylinder`.
///
/// Degenerate dimensions (equal or both-zero diameters, a non-positive height)
/// are validated at geometry lowering (E0469), mirroring the cylinder
/// finite-check and the box (E0422) positivity guard: the builder records the
/// parameters; the kernel boundary rejects a degenerate cone before any geometry
/// is built.
pub fn cone(
    design: &mut Design,
    base_diameter: Quantity,
    top_diameter: Quantity,
    height: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::Cone {
            base_diameter,
            top_diameter,
            height,
        },
        span,
        vec![axis],
    )
}

/// Drill a symbolic bore of the given diameter through `blank` about an axis.
/// Returns the new shape's id. The result is construction-history-linked to the
/// blank it was drilled into (so `.inner`/`.axis` faces resolve through it).
pub fn bore_hole(
    design: &mut Design,
    blank: ShapeId,
    bore_diameter: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::BoreHole {
            bore: bore_diameter,
        },
        span,
        vec![blank, axis],
    )
}

/// Round ALL edges of `solid` with a uniform `radius`. Returns the new shape's
/// id, construction-history-linked to the base solid (`inputs[0]`) — the same
/// single-shape-input shape a `bore_hole`'s blank uses (so `.inner`/`.axis` faces
/// resolve through it). Records the radius for lowering.
///
/// `radius` positivity is validated at geometry lowering (E0429), and a radius too
/// large for the smallest edge surfaces the kernel fillet failure as E0430 —
/// mirroring the box (E0422) positivity guard: the builder records the parameter;
/// the kernel boundary rejects (or fails) the degenerate fillet.
pub fn fillet(design: &mut Design, solid: ShapeId, radius: Quantity, span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Fillet { radius }, span, vec![solid])
}

/// Bevel ALL edges of `solid` with a uniform setback `distance`. Returns the new
/// shape's id, construction-history-linked to the base solid (`inputs[0]`) — the
/// same single-shape-input shape a `fillet`'s base uses (so `.inner`/`.axis` faces
/// resolve through it). Records the distance for lowering.
///
/// `distance` positivity is validated at geometry lowering (E0432), and a distance
/// too large for the smallest edge surfaces the kernel chamfer failure as E0433 —
/// mirroring the fillet (E0429) positivity guard: the builder records the
/// parameter; the kernel boundary rejects (or fails) the degenerate chamfer.
pub fn chamfer(design: &mut Design, solid: ShapeId, distance: Quantity, span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Chamfer { distance }, span, vec![solid])
}

/// `fillet_in(solid, radius, region)` — round ONLY the edges of `solid` lying entirely
/// inside-or-on `region`. Returns the new shape's id, construction-history-linked to the
/// base solid (`inputs[0]`) and the region (`inputs[1]`), like a `cut`'s base + tool.
/// Records the radius for lowering; positivity (E0429), the empty-selection guard
/// (E0483) and the kernel failure (E0430) are enforced at geometry lowering.
pub fn fillet_in(
    design: &mut Design,
    solid: ShapeId,
    radius: Quantity,
    region: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::FilletIn { radius }, span, vec![solid, region])
}

/// `chamfer_in(solid, distance, region)` — bevel ONLY the edges of `solid` lying entirely
/// inside-or-on `region`. Same input layout as [`fillet_in`] (`[solid, region]`);
/// positivity (E0432), the empty-selection guard (E0483) and the kernel failure (E0433)
/// are enforced at geometry lowering.
pub fn chamfer_in(
    design: &mut Design,
    solid: ShapeId,
    distance: Quantity,
    region: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::ChamferIn { distance }, span, vec![solid, region])
}

/// `move(solid, dx, dy, dz)` — rigidly TRANSLATE `solid` by `(dx, dy, dz)`. Returns
/// the new shape's id, construction-history-linked to the base solid (`inputs[0]`) —
/// the same single-shape-input shape a `fillet`/`chamfer` uses. Records the deltas
/// for lowering; a non-finite delta is rejected at geometry lowering (E0408). Named
/// `translate_shape` (not `move`) because `move` is a Rust keyword.
pub fn translate_shape(
    design: &mut Design,
    solid: ShapeId,
    dx: Quantity,
    dy: Quantity,
    dz: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Translate { dx, dy, dz }, span, vec![solid])
}

/// `rotate(solid, ax, ay, az, angle)` — rigidly ROTATE `solid` about the axis
/// direction `(ax, ay, az)` through the origin by `angle`. Returns the new shape's
/// id, construction-history-linked to the base solid (`inputs[0]`). Records the
/// direction + angle for lowering; a zero axis direction is rejected at geometry
/// lowering (E0464) and a non-finite component/angle as E0408.
pub fn rotate_shape(
    design: &mut Design,
    solid: ShapeId,
    ax: Quantity,
    ay: Quantity,
    az: Quantity,
    angle: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Rotate { ax, ay, az, angle }, span, vec![solid])
}

/// Symbolically MIRROR `solid` across the plane through its local origin with
/// normal `(nx, ny, nz)`. A zero normal is rejected at lowering (E0489).
pub fn mirror_shape(
    design: &mut Design,
    solid: ShapeId,
    nx: Quantity,
    ny: Quantity,
    nz: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Mirror { nx, ny, nz }, span, vec![solid])
}

// --- Profile builders (Pillar 2 Phase 0) ---------------------------------
//
// Each records a 2D [`Profile`] in the profile arena and returns its
// [`ProfileId`]. The builders record ONLY the dimensioned parameters; the
// degeneracy checks (E0439: a non-positive dimension / a polygon with `< 3`
// sides) fire at geometry lowering, mirroring the box (E0422) positivity guard.

/// `rect_profile(w, h)` — a `w` x `h` rectangle centred on the local origin.
pub fn rect_profile(design: &mut Design, w: Quantity, h: Quantity) -> ProfileId {
    design.add_profile(Profile::Rect { w, h })
}

/// `circle_profile(d)` — a circle of DIAMETER `d`, centred on the origin.
pub fn circle_profile(design: &mut Design, d: Quantity) -> ProfileId {
    design.add_profile(Profile::Circle { d })
}

/// `regular_profile(n, across_flats)` — a regular `n`-gon (a polygon needs
/// `n >= 3`, else E0439 at lowering) sized by its across-flats distance.
pub fn regular_profile(design: &mut Design, n: Quantity, across_flats: Quantity) -> ProfileId {
    design.add_profile(Profile::Regular { n, across_flats })
}

/// `rounded_rect_profile(w, h, r)` — a `w` x `h` rectangle with corner radius `r`.
pub fn rounded_rect_profile(
    design: &mut Design,
    w: Quantity,
    h: Quantity,
    r: Quantity,
) -> ProfileId {
    design.add_profile(Profile::RoundedRect { w, h, r })
}

/// `polygon_profile([(x, y), …])` — a simple polygon through section-local points in
/// authored order (validated by the evaluator before recording, E0486).
pub fn polygon_profile(design: &mut Design, points: Vec<(Quantity, Quantity)>) -> ProfileId {
    design.add_profile(Profile::Polygon { points })
}

/// An outline of straight segments and exact circular arcs (see [`Profile::Outline`]).
pub fn outline_profile(design: &mut Design, vertices: Vec<crate::ir::OutlineVertex>) -> ProfileId {
    design.add_profile(Profile::Outline { vertices })
}

/// `offset_profile(base, distance)` — `base` offset outward (`distance > 0`) or inward.
pub fn offset_profile(design: &mut Design, base: ProfileId, distance: Quantity) -> ProfileId {
    design.add_profile(Profile::Offset { base, distance })
}

/// `fillet_profile(base, radius | [radius])` — `base`'s sharp corners rounded.
pub fn fillet_profile(
    design: &mut Design,
    base: ProfileId,
    radii: crate::ir::FilletRadii,
) -> ProfileId {
    design.add_profile(Profile::Fillet { base, radii })
}

/// `extrude(profile, height, axis)` — drag a 2D `profile` straight along `axis`
/// for `height`, producing a prism. Returns the new shape's id, linked to the axis
/// datum (`inputs[0]`, the same single-axis input shape `cylinder`/`revolve` use).
/// Records the `profile` id + `height` for lowering.
///
/// `height` positivity (E0441) and the profile's own degeneracy (E0439) are
/// validated at geometry lowering, mirroring the box (E0422) positivity guard: the
/// builder records the parameters; the kernel boundary rejects a degenerate prism.
pub fn extrude(
    design: &mut Design,
    profile: ProfileId,
    height: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Extrude { profile, height }, span, vec![axis])
}

// --- Path builders + sweep/loft (Pillar 2 Phase 3) -------------------------

/// `arc_path(radius, angle)` — a circular arc path (an elbow/bend). Records the
/// `Path::Arc` in the path arena; the §3 discretization to a wire and the
/// degeneracy check (E0440: radius ≤ 0 or angle outside (0, 2π]) fire at lowering.
pub fn arc_path(design: &mut Design, radius: Quantity, angle: Quantity) -> PathId {
    design.add_path(Path::Arc { radius, angle })
}

/// `helix_path(radius, pitch, turns)` — a helical path (a spring/thread). Records
/// the `Path::Helix` in the path arena; the §3 discretization to a wire and the
/// degeneracy check (E0440: non-positive radius/pitch/turns) fire at lowering.
pub fn helix_path(
    design: &mut Design,
    radius: Quantity,
    pitch: Quantity,
    turns: Quantity,
) -> PathId {
    design.add_path(Path::Helix {
        radius,
        pitch,
        turns,
    })
}

/// `sweep(profile, path)` — drag a 2D `profile` along `path`, producing a swept
/// solid (a pipe/elbow/spring). A primitive (NO solid inputs, like `extrude`'s axis
/// is its only input — `sweep` has none, the path fully determines the trajectory).
/// Records the `profile` + `path` ids for lowering.
///
/// The profile's degeneracy (E0439), the path's degeneracy (E0440), and a kernel
/// build failure — a self-intersecting sweep — (E0443) are validated at geometry
/// lowering, mirroring the box (E0422) positivity guard.
pub fn sweep(design: &mut Design, profile: ProfileId, path: PathId, span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Sweep { profile, path }, span, Vec::new())
}

/// `loft(profiles, height, axis)` — blend between the 2+ `profiles` placed evenly
/// along `axis` over `height`, producing a transitioning solid (a rect→circle
/// horn). Returns the new shape's id, linked to the axis datum (`inputs[0]`, the
/// same single-axis input shape `extrude`/`revolve` use). Records the `profiles` +
/// `height` for lowering.
///
/// The ≥2-and-bounded profile-count check (E0442, the runaway guard), the
/// non-positive `height` (E0441), each profile's degeneracy (E0439), and a kernel
/// build failure (E0443) are all validated at geometry lowering, mirroring the box
/// (E0422) positivity guard.
pub fn loft(
    design: &mut Design,
    profiles: Vec<ProfileId>,
    height: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Loft { profiles, height }, span, vec![axis])
}

/// `shell(solid, open_faces, thickness)` — HOLLOW `solid` to a uniform wall
/// `thickness`, removing the faces named by `open` so the cavity opens. Returns
/// the new shape's id, construction-history-linked to the base solid (`inputs[0]`)
/// — the same single-shape-input shape a `bore_hole`/`fillet` uses (so `.inner`/
/// `.axis` faces resolve through it). Records the open-face references + thickness
/// for lowering.
///
/// `thickness` positivity / fit (E0437), the open-set non-emptiness / not-all-faces
/// rule (E0438), and the §3 tag resolution (a zero-match tag is E0434) are all
/// validated at geometry lowering — mirroring the box (E0422) positivity guard: the
/// builder records the parameters; the kernel boundary rejects (or fails) the
/// degenerate shell.
pub fn shell(
    design: &mut Design,
    solid: ShapeId,
    open: Vec<SubShapeRef>,
    thickness: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::Shell { open, thickness }, span, vec![solid])
}

/// `fillet_edges(edges, radius)` — round ONLY the edges named by `edges` on the
/// base `solid` with a uniform `radius` (Pillar 2 Phase 2: SELECTIVE fillet).
/// Returns the new shape's id, construction-history-linked to the base solid
/// (`inputs[0]`) — the same single-shape-input shape `fillet`/`shell` use (so
/// `.inner`/`.axis` faces resolve through it). Records the edge references + radius
/// for lowering.
///
/// `radius` positivity (E0435), a radius too large for the smallest SELECTED edge
/// (E0436), and the §3 tag resolution (a zero-match tag is E0434) are all validated
/// at geometry lowering — mirroring the box (E0422) positivity guard: the builder
/// records the parameters; the kernel boundary rejects (or fails) the degenerate
/// fillet.
pub fn fillet_edges(
    design: &mut Design,
    solid: ShapeId,
    edges: SubShapeRef,
    radius: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(ShapeKind::FilletEdges { edges, radius }, span, vec![solid])
}

/// `chamfer_edges(edges, distance)` — bevel ONLY the edges named by `edges` on the
/// base `solid` with a uniform setback `distance` (Pillar 2 Phase 2: SELECTIVE
/// chamfer). Returns the new shape's id, construction-history-linked to the base
/// solid (`inputs[0]`). Records the edge references + distance for lowering.
///
/// `distance` positivity (E0435), a distance too large for the smallest SELECTED
/// edge (E0436), and the §3 tag resolution (a zero-match tag is E0434) are all
/// validated at geometry lowering — mirroring the fillet (E0435) positivity guard.
pub fn chamfer_edges(
    design: &mut Design,
    solid: ShapeId,
    edges: SubShapeRef,
    distance: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::ChamferEdges { edges, distance },
        span,
        vec![solid],
    )
}

/// `pocket_to_fit(base, mate, fit)` — size a pocket in `base` to accept the foreign
/// `imported` part's measured `mate` feature with the `fit`'s clearance band (Pillar 5
/// Phase 3). Returns the new shape's id, with `inputs[0]` the base solid (the wall to
/// pocket — so `.inner`/`.axis` faces and the pitch diameter resolve through it, like a
/// `bore_hole`) and `inputs[1]` the imported solid whose `mate` feature is measured at
/// lower time. Records the `mate` + `fit` for lowering; NO authored size (the pocket Ø
/// is DERIVED from the measured mate Ø + the fit band).
///
/// The fit validity (E0452), the wall fit (E0456), the mate resolution (E0450/E0451),
/// and the STL-mate rejection (E0448) are all validated at geometry lowering.
pub fn pocket_to_fit(
    design: &mut Design,
    base: ShapeId,
    imported: ShapeId,
    mate: MateKind,
    fit: FitSymbol,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::PocketToFit { mate, fit },
        span,
        vec![base, imported],
    )
}

/// `insertion_bevel(pocket, mouth, mate, clearance, lead_in, fit)` — a lead-in chamfer
/// on the `mouth` edges of `pocket`, sized so the foreign `imported` part self-guides in
/// (Pillar 5 Phase 3). Returns the new shape's id, with `inputs[0]` the pocket solid
/// (whose `mouth` edges are bevelled — so faces/diameter resolve through it, like a
/// `chamfer_edges`) and `inputs[1]` the imported solid whose `mate` is measured at lower
/// time. Records the `mouth` edge ref + `mate` + `clearance` + `lead_in` + `fit` for
/// lowering; the chamfer setback is DERIVED from these (not an authored raw setback).
///
/// The lead-in (E0453), clearance (E0454), derived-setback (E0455), fit (E0452), and
/// mate (E0450/E0451/E0448) checks all fire at geometry lowering.
#[allow(clippy::too_many_arguments)]
pub fn insertion_bevel(
    design: &mut Design,
    pocket: ShapeId,
    imported: ShapeId,
    mouth: SubShapeRef,
    mate: MateKind,
    clearance: Quantity,
    lead_in: Quantity,
    fit: FitSymbol,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::InsertionBevel {
            mouth,
            mate,
            clearance,
            lead_in,
            fit,
        },
        span,
        vec![pocket, imported],
    )
}

/// `swept_volume(solid, dx, dy, dz, travel[, clearance])` — the volume `solid`, grown by
/// `clearance` on every side, passes through on a straight move of `travel` along `direction`. Returns the new shape's id, with
/// `inputs[0]` the moving solid. The direction and travel are validated at lowering
/// (E0966).
pub fn swept_volume(
    design: &mut Design,
    solid: ShapeId,
    direction: [f64; 3],
    travel: Quantity,
    clearance: Option<Quantity>,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::SweptVolume {
            direction,
            travel,
            clearance,
        },
        span,
        vec![solid],
    )
}

/// `insertion_channel(base, insert, entry, depth, clearance)` (and its `_fit` /
/// `_through` siblings) — carve a straight SWEPT clearance channel in `base` so the
/// foreign `insert` can slide along the `entry` face's outward normal to its seated
/// `depth` (the M1 headline feature). Returns the new shape's id, with `inputs[0]` the
/// base solid (the body carved) and `inputs[1]` the insert whose seated sweep defines
/// the cutter. Records the `entry` face ref + `clearance` mode + `mate` + `depth` +
/// `through` for lowering; the channel geometry is DERIVED from these (the insertion
/// axis from the entry face, the cutter from the swept-offset seated insert).
///
/// The STL-insert rejection (E0463), the entry-face derivation (E0460/E0461), the
/// offset/sweep/cut kernel failures (E0459), and the far-wall breach (E0462) are all
/// validated at geometry lowering — the builder only records the node, like
/// `pocket_to_fit` / `insertion_bevel`.
#[allow(clippy::too_many_arguments)]
pub fn insertion_channel(
    design: &mut Design,
    base: ShapeId,
    insert: ShapeId,
    entry: SubShapeRef,
    clearance: crate::ir::ChannelClearance,
    mate: MateKind,
    depth: Quantity,
    through: bool,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::InsertionChannel {
            entry,
            clearance,
            mate,
            depth,
            through,
        },
        span,
        vec![base, insert],
    )
}

/// Build an axis-aligned rectangular box of the given extents, one corner at the
/// origin. Returns the new shape's id. Like `cylinder`, it has no construction
/// inputs (it is a primitive) and records its dimensions for lowering.
pub fn box3(design: &mut Design, dx: Quantity, dy: Quantity, dz: Quantity, span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Box { dx, dy, dz }, span, Vec::new())
}

/// Build a symbolic solid of revolution: a `width` x `height` rectangular section
/// revolved about `axis` by `angle`. Returns the new shape's id, linked to the axis
/// datum (`inputs[0]`, the same single-axis input shape `cylinder` uses). Records
/// its parametric dimensions for lowering, like `box3`/`cylinder`.
///
/// `width`/`height`/`angle` positivity is validated at geometry lowering (E0427 /
/// E0428), mirroring the box (E0422) positivity guard: the builder records the
/// parameters; the kernel boundary rejects a degenerate section before any geometry
/// is built.
pub fn revolve(
    design: &mut Design,
    width: Quantity,
    height: Quantity,
    angle: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::Revolve {
            width,
            height,
            angle,
        },
        span,
        vec![axis],
    )
}

/// Symbolically union two or more shapes. Returns the new shape's id, linked to
/// all its inputs.
pub fn union(design: &mut Design, inputs: &[ShapeId], span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Union, span, inputs.to_vec())
}

/// Symbolically cut `tool` out of `base` (boolean difference `base − tool`).
/// Returns the new shape's id, construction-history-linked to the base
/// (`inputs[0]`) and the tool (`inputs[1]`). Unlike `bore_hole` the tool may be
/// `move`d/`rotate`d. An empty result (tool ⊇ base) is rejected at lowering
/// (E0467).
pub fn cut(design: &mut Design, base: ShapeId, tool: ShapeId, span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Cut, span, vec![base, tool])
}

/// Symbolically OPTIONALLY cut `tool` out of `base` (`cut_opt`): like [`cut`], but a
/// tool that misses the base yields the base + a W0491 warning at lowering.
pub fn cut_opt(design: &mut Design, base: ShapeId, tool: ShapeId, span: Span) -> ShapeId {
    design.add_shape(ShapeKind::CutOpt, span, vec![base, tool])
}

/// Symbolically INTERSECT `a` and `b` (the boolean common volume). An empty result
/// (the operands do not overlap) is rejected at lowering (E0490).
pub fn intersect(design: &mut Design, a: ShapeId, b: ShapeId, span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Intersect, span, vec![a, b])
}

/// Symbolically FUSE (boolean-union) two or more shapes into ONE welded solid.
/// Returns the new shape's id, construction-history-linked to all its inputs. Unlike
/// [`union`] (which compounds separable members), the inputs fold with the boolean
/// `fuse` primitive into a single connected body at geometry lowering. A degenerate
/// fuse (fewer than two solids, or a null result) is rejected at lowering (E0480).
pub fn fuse(design: &mut Design, inputs: &[ShapeId], span: Span) -> ShapeId {
    design.add_shape(ShapeKind::Fuse, span, inputs.to_vec())
}

/// Build a symbolic linear pattern of `count` copies of `solid`, each translated
/// by `k*spacing` along `axis` (k = 0..count-1). Returns the new shape's id,
/// construction-history-linked to the base solid (`inputs[0]`) and the axis
/// datum (`inputs[1]`) — the same `[shape, axis]` shape `bore_hole` uses.
///
/// `count`/`spacing` positivity is validated at geometry lowering (E0423 /
/// E0424), mirroring the box (E0422) and gear (E0404) positivity guards: the
/// builder records the parameters; the kernel boundary rejects the degenerate
/// pattern before any geometry is built.
pub fn linear_pattern(
    design: &mut Design,
    solid: ShapeId,
    count: Quantity,
    spacing: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::LinearPattern { count, spacing },
        span,
        vec![solid, axis],
    )
}

/// Build a symbolic circular pattern (a bolt circle) of `count` copies of `solid`
/// arranged evenly around a full circle of `radius` centred on `axis`: copy `k` is
/// placed at radius `radius`, angle `k*2π/count` (k = 0..count-1). Returns the new
/// shape's id, construction-history-linked to the base solid (`inputs[0]`) and the
/// axis datum (`inputs[1]`) — the same `[shape, axis]` shape `bore_hole` and
/// `linear_pattern` use.
///
/// `count`/`radius` positivity is validated at geometry lowering (E0425 / E0426),
/// mirroring the linear_pattern (E0423 / E0424) and box (E0422) positivity guards:
/// the builder records the parameters; the kernel boundary rejects the degenerate
/// pattern before any geometry is built.
pub fn circular_pattern(
    design: &mut Design,
    solid: ShapeId,
    count: Quantity,
    radius: Quantity,
    axis: ShapeId,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::CircularPattern { count, radius },
        span,
        vec![solid, axis],
    )
}

/// Build an involute gear blank (`spur_gear` / `helical_gear`). Records the gear's
/// parametric dimensions so the backend can extrude the real tooth profile and so
/// derived accessors (pitch diameter, `center_distance`) read them back without
/// geometry. The gear is built on the Z axis; `helix_angle` is zero for a spur gear.
#[allow(clippy::too_many_arguments)]
pub fn gear(
    design: &mut Design,
    module: Quantity,
    teeth: Quantity,
    pressure_angle: Quantity,
    width: Quantity,
    helix_angle: Quantity,
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::Gear {
            module,
            teeth,
            pressure_angle,
            width,
            helix_angle,
        },
        span,
        Vec::new(),
    )
}

/// The outer (pitch) diameter a shape presents, read from the parametric IR.
/// A cylinder reports its own diameter; a bore_hole reports the diameter of the
/// blank it was drilled into (its construction-history parent); a union reports
/// the largest of its inputs. Returns `None` for shapes with no diameter (an
/// axis).
///
/// This is the symbolic, pre-kernel read that makes `center_distance` derivable
/// without geometry.
///
/// Walked with an explicit worklist and a visited set rather than native
/// recursion: the evaluator builds the IR in dependency order so it is acyclic
/// by construction, but this accessor runs DURING evaluation — before
/// [`crate::check`]'s acyclicity guard — so a future IR producer that introduced
/// a cycle must not be able to make it stack-overflow. On a revisit we simply
/// stop descending that branch.
pub fn pitch_diameter(design: &Design, shape: ShapeId) -> Option<Quantity> {
    let mut visited = vec![false; design.shapes.len()];
    let mut worklist = vec![shape];
    let mut best: Option<Quantity> = None;

    while let Some(id) = worklist.pop() {
        let Some(s) = design.shapes.get(id.0) else {
            continue;
        };
        if visited[id.0] {
            continue;
        }
        visited[id.0] = true;

        match &s.kind {
            ShapeKind::Cylinder { diameter, .. } => {
                best = Some(match best {
                    Some(b) if b.value >= diameter.value => b,
                    _ => *diameter,
                });
            }
            ShapeKind::Gear { module, teeth, .. } => {
                // A gear's PITCH diameter is module * teeth (what meshing center
                // distance is derived from — not the larger tip diameter).
                let pd = module.value * teeth.value;
                best = Some(match best {
                    Some(b) if b.value >= pd => b,
                    _ => Quantity::new(pd, Dimension::Length),
                });
            }
            ShapeKind::BoreHole { .. }
            // A `cut` (boolean difference) follows its base solid (`inputs[0]`)
            // for the outer size — like a bore_hole, removing material with the
            // tool (`inputs[1]`) does not grow the (pitch) diameter the shape
            // presents.
            | ShapeKind::Cut
            | ShapeKind::CutOpt
            | ShapeKind::Fillet { .. }
            | ShapeKind::Chamfer { .. }
            // A region-selected round/bevel follows its base (`inputs[0]`); the region
            // (`inputs[1]`) only SELECTS edges and contributes no material.
            | ShapeKind::FilletIn { .. }
            | ShapeKind::ChamferIn { .. }
            // A rigid `move`/`rotate` follows the base solid (`inputs[0]`) for the
            // outer size — a translation/rotation is volume- and shape-preserving, so
            // the intrinsic (pitch) diameter the solid presents is unchanged.
            | ShapeKind::Translate { .. }
            | ShapeKind::Rotate { .. }
            // A `mirror` is an (improper) rigid motion: the reflected solid presents
            // the same (pitch) diameter as its base.
            | ShapeKind::Mirror { .. }
            | ShapeKind::FilletEdges { .. }
            | ShapeKind::ChamferEdges { .. }
            | ShapeKind::Shell { .. }
            // Pocketing a wall (Pillar 5) or bevelling its mouth follows the base
            // solid (`inputs[0]`) for the outer size — like a bore_hole/chamfer, the
            // derived feature does not change the diameter the shape presents.
            | ShapeKind::PocketToFit { .. }
            | ShapeKind::InsertionBevel { .. }
            // Carving an insertion channel (Pillar M1) follows the base solid
            // (`inputs[0]`) for the outer size — like a bore_hole/pocket, the carved
            // channel does not change the (pitch) diameter the shape presents.
            | ShapeKind::InsertionChannel { .. } => {
                // The blank / base solid is the first input; follow it for the outer
                // size. Drilling a bore, rounding, bevelling (all or some edges), or
                // hollowing the solid does not change the (pitch) diameter the shape
                // presents.
                if let Some(&base) = s.inputs.first() {
                    worklist.push(base);
                }
            }
            ShapeKind::Union | ShapeKind::Fuse => {
                // The outer size is the largest of the unioned/fused inputs.
                worklist.extend(s.inputs.iter().copied());
            }
            ShapeKind::LinearPattern { .. } | ShapeKind::CircularPattern { .. } => {
                // A pattern's circular outer size is that of its base solid
                // (`inputs[0]`); the spaced/revolved copies are placements of it. The
                // axis (`inputs[1]`) is a datum and contributes nothing.
                if let Some(&base) = s.inputs.first() {
                    worklist.push(base);
                }
            }
            // A box, a revolve, an extrude, a sweep, or a loft has no gear PITCH
            // diameter — none is a meshing primitive, so each contributes nothing to a
            // gear center-distance read (like an axis / opaque node). Their geometric
            // outer size is a freeform read the gear-mesh accessor deliberately does
            // not infer.
            ShapeKind::Box { .. }
            // A cone/frustum is an analytic primitive but NOT a meshing one, and
            // its base/top diameters differ — there is no single (pitch) diameter
            // to report, so like a box/revolve it contributes nothing to a gear
            // center-distance read.
            | ShapeKind::Cone { .. }
            | ShapeKind::Revolve { .. }
            // A sphere / general revolve (W3) is likewise not a meshing primitive.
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
            // An intersection's outer size is bounded by BOTH operands, so it has no
            // IR-knowable pitch diameter of its own (it may cut a gear's teeth away):
            // it contributes nothing rather than over-reporting a base's diameter.
            | ShapeKind::Intersect
            | ShapeKind::Axis
            // A foreign imported B-rep (Pillar 5) is freeform geometry with no
            // inferable pitch diameter — like a box/extrude, it contributes nothing
            // to a gear center-distance read.
            | ShapeKind::ImportedSolid { .. }
            // A foreign imported MULTI-BODY assembly (assembly-motion inference M0) is
            // likewise freeform — no inferable gear pitch diameter.
            | ShapeKind::ImportedAssembly { .. }
            // The space a part moves through has no pitch diameter of its own.
            | ShapeKind::SweptVolume { .. }
            | ShapeKind::Opaque => {}
        }
    }
    best
}

/// The derived center distance between two gear-like shapes, read from the
/// parametric IR. For two pitch cylinders the nominal center distance is the sum
/// of their pitch radii: `(d_a + d_b) / 2`. This is statically derivable, so it
/// is a known dimensioned value — used by `ensure(center_distance == ...)`.
///
/// Returns `None` if either shape has no readable pitch diameter (then
/// `center_distance` is undefined and the caller reports a localized error;
/// in M0 the reference pitch cylinders always have a readable diameter).
pub fn center_distance(design: &Design, a: ShapeId, b: ShapeId) -> Option<Quantity> {
    let da = pitch_diameter(design, a)?;
    let db = pitch_diameter(design, b)?;
    // Radii sum; both diameters are Lengths so the result is a Length.
    Some(Quantity::new(
        (da.value + db.value) / 2.0,
        Dimension::Length,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn span() -> Span {
        Span::new(0, 0)
    }

    #[test]
    fn cylinder_records_its_diameter() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let dia = pitch_diameter(&d, cyl).expect("a cylinder has a diameter");
        assert_eq!(dia.dim, Dimension::Length);
        assert_eq!(dia.value, 34.0);
    }

    #[test]
    fn bore_hole_reports_the_blank_outer_diameter() {
        // Drilling a hole does not change the outer (pitch) diameter.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let blank = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let body = bore_hole(&mut d, blank, Quantity::mm(8.0), ax, span());
        let dia = pitch_diameter(&d, body).expect("bore reports the blank outer diameter");
        assert_eq!(dia.value, 34.0);
    }

    #[test]
    fn center_distance_is_the_sum_of_pitch_radii() {
        // module 2mm, z1 17 -> d1 34mm; z2 31 -> d2 62mm. Center distance = 48mm.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let g1 = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let g2 = cylinder(&mut d, Quantity::mm(62.0), Quantity::mm(6.0), ax, span());
        let cd = center_distance(&d, g1, g2).expect("derivable from pitch diameters");
        assert_eq!(cd.dim, Dimension::Length);
        assert_eq!(cd.value, 48.0);
    }

    #[test]
    fn axis_has_no_pitch_diameter() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        assert!(pitch_diameter(&d, ax).is_none());
    }

    #[test]
    fn linear_pattern_records_its_base_and_axis_as_inputs() {
        // The pattern is `[base, axis]`-linked (the same shape `bore_hole` uses):
        // input 0 is the base solid, input 1 is the axis datum.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let peg = cylinder(&mut d, Quantity::mm(6.0), Quantity::mm(4.0), ax, span());
        let row = linear_pattern(
            &mut d,
            peg,
            Quantity::count(5.0),
            Quantity::mm(10.0),
            ax,
            span(),
        );
        let s = &d.shapes[row.0];
        assert!(matches!(
            s.kind,
            ShapeKind::LinearPattern { count, spacing }
                if count.value == 5.0 && spacing.value == 10.0
        ));
        assert_eq!(s.inputs, vec![peg, ax]);
    }

    fn face_top_of(solid: ShapeId) -> SubShapeRef {
        SubShapeRef {
            shape: solid,
            kind: crate::ir::SubShapeKind::Face,
            tag: "top".to_string(),
        }
    }

    #[test]
    fn shell_records_its_base_as_input_and_its_open_faces() {
        // The shell is `[base]`-linked (the same single-shape-input shape a
        // bore_hole/fillet uses): input 0 is the base solid. It records the open-face
        // refs + thickness for lowering.
        let mut d = Design::default();
        let block = box3(
            &mut d,
            Quantity::mm(50.0),
            Quantity::mm(30.0),
            Quantity::mm(20.0),
            span(),
        );
        let open = face_top_of(block);
        let cup = shell(&mut d, block, vec![open.clone()], Quantity::mm(2.0), span());
        let s = &d.shapes[cup.0];
        match &s.kind {
            ShapeKind::Shell { open: o, thickness } => {
                assert_eq!(thickness.value, 2.0);
                assert_eq!(o, &vec![open]);
            }
            other => panic!("expected a Shell, got {other:?}"),
        }
        assert_eq!(s.inputs, vec![block]);
    }

    #[test]
    fn shell_reports_its_base_pitch_diameter() {
        // Hollowing a solid does not change the (pitch) diameter a shape presents, so
        // a shell of a 34mm cylinder reads back 34mm — like a bore_hole/fillet.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let open = face_top_of(cyl);
        let hollow = shell(&mut d, cyl, vec![open], Quantity::mm(2.0), span());
        let dia = pitch_diameter(&d, hollow).expect("a shell reports its base diameter");
        assert_eq!(dia.value, 34.0);
    }

    #[test]
    fn linear_pattern_reports_its_base_pitch_diameter() {
        // A pattern's circular outer size is that of its base solid (the copies are
        // translations), so a pattern of 34mm cylinders reads back 34mm — never the
        // pattern envelope.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let row = linear_pattern(
            &mut d,
            cyl,
            Quantity::count(4.0),
            Quantity::mm(50.0),
            ax,
            span(),
        );
        let dia = pitch_diameter(&d, row).expect("a pattern reports its base diameter");
        assert_eq!(dia.value, 34.0);
    }

    #[test]
    fn circular_pattern_records_its_base_and_axis_as_inputs() {
        // The pattern is `[base, axis]`-linked (the same shape `linear_pattern` and
        // `bore_hole` use): input 0 is the base solid, input 1 is the axis datum.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let boss = cylinder(&mut d, Quantity::mm(6.0), Quantity::mm(4.0), ax, span());
        let circle = circular_pattern(
            &mut d,
            boss,
            Quantity::count(6.0),
            Quantity::mm(25.0),
            ax,
            span(),
        );
        let s = &d.shapes[circle.0];
        assert!(matches!(
            s.kind,
            ShapeKind::CircularPattern { count, radius }
                if count.value == 6.0 && radius.value == 25.0
        ));
        assert_eq!(s.inputs, vec![boss, ax]);
    }

    #[test]
    fn fillet_records_its_base_as_input() {
        // The fillet is `[base]`-linked (the same single-shape-input shape a
        // bore_hole's blank uses): input 0 is the base solid.
        let mut d = Design::default();
        let block = box3(
            &mut d,
            Quantity::mm(50.0),
            Quantity::mm(30.0),
            Quantity::mm(20.0),
            span(),
        );
        let rounded = fillet(&mut d, block, Quantity::mm(4.0), span());
        let s = &d.shapes[rounded.0];
        assert!(matches!(
            s.kind,
            ShapeKind::Fillet { radius } if radius.value == 4.0
        ));
        assert_eq!(s.inputs, vec![block]);
    }

    #[test]
    fn fillet_reports_its_base_pitch_diameter() {
        // Rounding the edges does not change the (pitch) diameter a shape presents,
        // so a fillet of a 34mm cylinder reads back 34mm — like a bore_hole.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let rounded = fillet(&mut d, cyl, Quantity::mm(2.0), span());
        let dia = pitch_diameter(&d, rounded).expect("a fillet reports its base diameter");
        assert_eq!(dia.value, 34.0);
    }

    #[test]
    fn profile_builders_record_their_parameters_in_the_arena() {
        // Each profile builder pushes ONE node into the profile arena, in order, and
        // records exactly its dimensioned parameters (no coordinates).
        let mut d = Design::default();
        let rect = rect_profile(&mut d, Quantity::mm(40.0), Quantity::mm(20.0));
        let circ = circle_profile(&mut d, Quantity::mm(12.0));
        let hex = regular_profile(&mut d, Quantity::count(6.0), Quantity::mm(18.0));
        let slot = rounded_rect_profile(
            &mut d,
            Quantity::mm(40.0),
            Quantity::mm(20.0),
            Quantity::mm(5.0),
        );
        // Ids are assigned in evaluation order, indexing the arena.
        assert_eq!((rect.0, circ.0, hex.0, slot.0), (0, 1, 2, 3));
        assert_eq!(d.profiles.len(), 4);
        assert!(matches!(
            d.profiles[rect.0],
            Profile::Rect { w, h } if w.value == 40.0 && h.value == 20.0
        ));
        assert!(matches!(d.profiles[circ.0], Profile::Circle { d } if d.value == 12.0));
        assert!(matches!(
            d.profiles[hex.0],
            Profile::Regular { n, across_flats } if n.value == 6.0 && across_flats.value == 18.0
        ));
        assert!(matches!(
            d.profiles[slot.0],
            Profile::RoundedRect { w, h, r } if w.value == 40.0 && h.value == 20.0 && r.value == 5.0
        ));
    }

    #[test]
    fn extrude_records_its_profile_height_and_axis_input() {
        // `extrude(profile, height, axis)` records the profile id + height in the
        // shape node and links the axis datum as `inputs[0]` (the same single-axis
        // input shape `cylinder`/`revolve` use). It has NO pitch diameter.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let hex = regular_profile(&mut d, Quantity::count(6.0), Quantity::mm(12.0));
        let post = extrude(&mut d, hex, Quantity::mm(25.0), ax, span());
        let s = &d.shapes[post.0];
        assert!(matches!(
            s.kind,
            ShapeKind::Extrude { profile, height }
                if profile == hex && height.value == 25.0
        ));
        assert_eq!(s.inputs, vec![ax]);
        // An extruded prism is not a meshing primitive: no readable pitch diameter.
        assert!(pitch_diameter(&d, post).is_none());
    }

    #[test]
    fn chamfer_records_its_base_as_input() {
        // The chamfer is `[base]`-linked (the same single-shape-input shape a
        // fillet's base uses): input 0 is the base solid.
        let mut d = Design::default();
        let block = box3(
            &mut d,
            Quantity::mm(50.0),
            Quantity::mm(30.0),
            Quantity::mm(20.0),
            span(),
        );
        let bevelled = chamfer(&mut d, block, Quantity::mm(4.0), span());
        let s = &d.shapes[bevelled.0];
        assert!(matches!(
            s.kind,
            ShapeKind::Chamfer { distance } if distance.value == 4.0
        ));
        assert_eq!(s.inputs, vec![block]);
    }

    #[test]
    fn chamfer_reports_its_base_pitch_diameter() {
        // Bevelling the edges does not change the (pitch) diameter a shape presents,
        // so a chamfer of a 34mm cylinder reads back 34mm — like a fillet.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let bevelled = chamfer(&mut d, cyl, Quantity::mm(2.0), span());
        let dia = pitch_diameter(&d, bevelled).expect("a chamfer reports its base diameter");
        assert_eq!(dia.value, 34.0);
    }

    #[test]
    fn fillet_edges_records_its_base_and_edge_ref() {
        // `fillet_edges(edges, radius)` is `[base]`-linked (input 0 is the base solid)
        // and records the edge SubShapeRef + radius for lowering.
        use crate::ir::SubShapeKind;
        let mut d = Design::default();
        let block = box3(
            &mut d,
            Quantity::mm(50.0),
            Quantity::mm(30.0),
            Quantity::mm(20.0),
            span(),
        );
        let edges = SubShapeRef {
            shape: block,
            kind: SubShapeKind::Edge,
            tag: "vertical".to_string(),
        };
        let rounded = fillet_edges(&mut d, block, edges.clone(), Quantity::mm(4.0), span());
        let s = &d.shapes[rounded.0];
        assert!(matches!(
            &s.kind,
            ShapeKind::FilletEdges { edges: e, radius }
                if radius.value == 4.0 && e.tag == "vertical" && e.kind == SubShapeKind::Edge
        ));
        assert_eq!(s.inputs, vec![block]);
    }

    #[test]
    fn chamfer_edges_records_its_base_and_edge_ref() {
        // `chamfer_edges(edges, distance)` mirrors fillet_edges: input 0 is the base,
        // the edge ref + distance are recorded.
        use crate::ir::SubShapeKind;
        let mut d = Design::default();
        let block = box3(
            &mut d,
            Quantity::mm(50.0),
            Quantity::mm(30.0),
            Quantity::mm(20.0),
            span(),
        );
        let edges = SubShapeRef {
            shape: block,
            kind: SubShapeKind::Edge,
            tag: "top".to_string(),
        };
        let bevelled = chamfer_edges(&mut d, block, edges, Quantity::mm(2.0), span());
        let s = &d.shapes[bevelled.0];
        assert!(matches!(
            &s.kind,
            ShapeKind::ChamferEdges { edges: e, distance }
                if distance.value == 2.0 && e.tag == "top"
        ));
        assert_eq!(s.inputs, vec![block]);
    }

    #[test]
    fn fillet_edges_reports_its_base_pitch_diameter() {
        // Rounding only some edges does not change the (pitch) diameter — a selective
        // fillet of a 34mm cylinder reads back 34mm, like the all-edges fillet.
        use crate::ir::SubShapeKind;
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(34.0), Quantity::mm(6.0), ax, span());
        let edges = SubShapeRef {
            shape: cyl,
            kind: SubShapeKind::Edge,
            tag: "all".to_string(),
        };
        let rounded = fillet_edges(&mut d, cyl, edges, Quantity::mm(2.0), span());
        let dia =
            pitch_diameter(&d, rounded).expect("a selective fillet reports its base diameter");
        assert_eq!(dia.value, 34.0);
    }

    #[test]
    fn circular_pattern_reports_its_base_pitch_diameter() {
        // A pattern's circular outer size is that of its base solid (the copies are
        // placements), so a bolt circle of 12mm cylinders reads back 12mm — never the
        // bolt-circle envelope.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(12.0), Quantity::mm(6.0), ax, span());
        let circle = circular_pattern(
            &mut d,
            cyl,
            Quantity::count(8.0),
            Quantity::mm(40.0),
            ax,
            span(),
        );
        let dia = pitch_diameter(&d, circle).expect("a pattern reports its base diameter");
        assert_eq!(dia.value, 12.0);
    }
}
