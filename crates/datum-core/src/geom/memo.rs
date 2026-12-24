//! P2 — BACKEND-level geometry memoization (plan W3 perf bullet P2, Outside Voice OV7).
//!
//! A conveyor builds ~128 chain links with the same function and the same arguments.
//! The IR keeps them as 128 DISTINCT shapes — each its own [`ShapeId`], its own assembly
//! member, its own connectors, its own connector-derived placement. That must stay so
//! (OV7: interning identical IR would merge physical instances: assembly membership
//! deduplicates by `ShapeId`, and a shared node belongs to the first member found). But
//! lowering each of them re-runs the identical fillets and booleans 128 times. This
//! module lets the LOWERING (IR → kernel) reuse kernel geometry instead, leaving the IR,
//! the `ShapeId`s, membership, connectors and per-instance placement untouched.
//!
//! ## The structural key
//!
//! Every ELIGIBLE IR shape gets a [`StructId`]: the interned canonical key of its
//! UNPLACED geometry subtree — the [`ShapeKind`] variant, every parameter (an `f64` by
//! its BIT PATTERN plus its [`Dimension`]), the referenced 2D profiles / sweep paths
//! inline, and its inputs' `StructId`s in input order (a construction axis is the
//! constant atom `axis`). Interning is a `BTreeMap` (deterministic; no hash order can
//! leak anywhere), so equal `StructId`s ⇔ equal keys ⇔ structurally identical subtrees.
//! The intern table lives in the backend ([`GeomMemo`]) and persists across lowerings,
//! so the per-part export (one lowering per part) and the many check passes that each
//! lower the design share one table.
//!
//! ## Eligibility — what may be shared without changing ANY result
//!
//! A shape is eligible when lowering it is a pure function of its own subtree AND reusing
//! a copy cannot change what any other lowering step observes:
//!
//!  - **Kind.** Pure geometry kinds only (primitives, profile solids, rigid transforms,
//!    rounds, shells, `cut`, `intersect`, `bore_hole`, patterns, gears). A `fuse` with
//!    identity member transforms can reuse its boolean result after building and
//!    recording its inputs. Any subtree containing such a fuse still runs its walker.
//!    NOT `union` (it records [`super::Placements`]), NOT `cut_opt` (its `W0491` warning carries the instance's
//!    span), NOT `opaque`, and no kind added later until someone opts it in here.
//!  - **No imported file below it.** An `import_geometry` / `import_assembly`, and so whatever
//!    is built on one or measures one, has no `StructId`: the bytes of its file decide what it
//!    is, and this memo outlives a lowering without asking for them. The persistent geometry
//!    cache does serve such shapes. Its digests hold the file's content ([`super::asset`]), and
//!    they also serve the second instance within one lowering.
//!  - **Closed subtree.** Every non-axis node strictly below it is referenced exactly
//!    ONCE in the whole design (by its parent inside the subtree). Then no kernel shape of
//!    the subtree is shared with anything outside it, so handing a later instance a
//!    private copy is indistinguishable from building it again.
//!
//! ## Storage and the arena (P3 `arena_mark` / `arena_truncate`)
//!
//! When an eligible shape whose `StructId` occurs at least twice in the design is built
//! for the first time, the backend KEEPS a pristine deep copy of it
//! ([`super::GeometryBackend::memo_keep`]) — taken immediately, before any consumer (a
//! destructive boolean may adjust an input's tolerances in place) sees the shape. Kept
//! shapes live OUTSIDE the truncatable shape arena, so `arena_truncate` can never release
//! one and no memo entry can go stale. Every later instance gets its OWN fresh deep copy
//! pushed into the arena ([`super::GeometryBackend::memo_instance`]): instances never
//! share kernel topology, exactly like independent builds, and the handle handed out is
//! always a fresh, live arena handle. The origins of a kept shape's faces go with every copy
//! ([`super::origin`]): they name input positions, so each instance answers with its OWN
//! nodes, not with those of the instance that was built.
//!
//! ## The switch
//!
//! `DATUM_GEOM_MEMO=off` (also `0` / `false` / `no`) turns the memo off for a backend
//! built afterwards ([`GeomMemo::from_env`]); a backend can also be switched with
//! [`GeomMemo::set_enabled`]. The OCCT backend memoizes by default; the dependency-free
//! stub does not (its recorded call sequence is what many tests pin), unless a test opts
//! in. Results are identical either way — the equivalence tests compare both modes.

use std::collections::BTreeMap;

use super::asset::AssetContents;
use crate::ir::{
    AssetFormat, ChannelClearance, Design, FilletRadii, Path, PathId, PointPathUp, Profile,
    ProfileId, Quantity, SegmentShape, Shape, ShapeId, ShapeKind, SubShapeKind, SubShapeRef,
};
use crate::units::Dimension;

/// The environment switch: `DATUM_GEOM_MEMO=off` (or `0` / `false` / `no`) disables the
/// geometry memo of every backend created afterwards.
pub const GEOM_MEMO_ENV: &str = "DATUM_GEOM_MEMO";

/// The most kept (pristine) shapes one backend holds. Beyond it new structures are simply
/// built every time (correct, only slower) — a bound on the memo's kernel memory.
pub const MAX_KEPT_SHAPES: usize = 4096;

/// The most distinct structures one backend interns. Beyond it a new structure gets no
/// `StructId` (it is built normally) — a bound on the intern table's memory.
pub const MAX_INTERNED_STRUCTURES: usize = 1 << 20;

/// The deepest `offset_profile` / `fillet_profile` chain keyed; deeper is not memoized.
const MAX_PROFILE_DEPTH: usize = 64;

/// The interned identity of one structural geometry subtree (see the module docs).
/// Equal ids ⇔ structurally identical unplaced subtrees. Only meaningful to the
/// [`GeomMemo`] that issued it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct StructId(pub u32);

/// A backend-defined index of one KEPT shape (outside the shape arena), returned by
/// [`super::GeometryBackend::memo_keep`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct MemoSlot(pub usize);

/// Counters of one backend's memo, for tests and timing reports.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MemoStats {
    /// Instances served as a copy of a kept shape instead of being rebuilt.
    pub hits: u64,
    /// Pristine shapes kept (one per distinct shared structure).
    pub kept: u64,
    /// Memo operations the backend refused; the shape was built normally instead.
    pub fallbacks: u64,
}

/// One atom of a canonical structural key. Ordered (`Ord`) so keys index a `BTreeMap`.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Atom {
    /// A variant / sub-structure name.
    Tag(&'static str),
    /// An `f64` by its exact bit pattern.
    Bits(u64),
    /// A quantity's dimension.
    Dim(Dimension),
    /// A length prefix, an input position, a flag.
    Int(u64),
    /// A sub-shape tag string.
    Text(String),
    /// An input's (or referenced shape's) structural id.
    Child(StructId),
    /// An input's (or referenced shape's) content digest ([`content_digests`]).
    Digest(GeomDigest),
}

/// A memo's content-keyed answers ([`GeomMemo::answers`]), handed to another backend's memo
/// ([`GeomMemo::adopt_answers`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct MemoAnswers {
    single_solids: Vec<(GeomDigest, bool)>,
    measured: Vec<(MeasuredKey, Vec<f64>)>,
}

/// A [`GeomMemo::measured`] key: the content digest, the measurement's name and its
/// parameters' bits.
type MeasuredKey = (GeomDigest, &'static str, Vec<u64>);

/// The backend-owned memo state: the structural intern table, the kept-shape index and
/// the counters. A backend that memoizes owns one and returns it from
/// [`super::GeometryBackend::geom_memo`]; the lowering does the rest.
#[derive(Debug, Default)]
pub struct GeomMemo {
    enabled: bool,
    intern: BTreeMap<Vec<Atom>, StructId>,
    kept: BTreeMap<StructId, MemoSlot>,
    stats: MemoStats,
    /// [`super::GeometryBackend::valid_single_solid`] of a freshly lowered shape, by its
    /// content digest ([`shape_digests`]): the same digest is the same geometry built the
    /// same way, so the same answer ([`Self::single_solid`]).
    single_solids: BTreeMap<GeomDigest, bool>,
    /// Kernel measurements of a shape lowered from a content digest, by that digest and the
    /// measurement's name and parameter bits ([`Self::measured`]).
    measured: BTreeMap<MeasuredKey, Vec<f64>>,
}

impl GeomMemo {
    /// A memo, on or off.
    pub fn new(enabled: bool) -> Self {
        GeomMemo {
            enabled,
            ..GeomMemo::default()
        }
    }

    /// A memo that is ON unless [`GEOM_MEMO_ENV`] says `off` / `0` / `false` / `no`
    /// (case-insensitive). Read once, when the backend is created — never by the
    /// evaluator.
    pub fn from_env() -> Self {
        GeomMemo::new(env_enables(std::env::var(GEOM_MEMO_ENV).ok().as_deref()))
    }

    /// Whether the lowering consults this memo.
    pub fn enabled(&self) -> bool {
        self.enabled
    }

    /// Switch the memo on or off. Shapes kept so far stay kept (and are reused again once
    /// it is switched back on).
    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }

    /// The counters so far.
    pub fn stats(&self) -> MemoStats {
        self.stats
    }

    /// How many distinct structures have a kept shape.
    pub fn kept_len(&self) -> usize {
        self.kept.len()
    }

    /// Plan one lowering of `design`: the eligible shapes' [`StructId`]s and how often
    /// each occurs (see the module docs). Interns new structures into this memo.
    pub(crate) fn plan(&mut self, design: &Design) -> MemoPlan {
        let n = design.shapes.len();
        // How often each shape is an INPUT anywhere in the design (axis datums included;
        // they are exempt from the closed-subtree rule because they carry no geometry).
        let mut refs = vec![0u32; n];
        for shape in &design.shapes {
            for input in &shape.inputs {
                if let Some(r) = refs.get_mut(input.0) {
                    *r = r.saturating_add(1);
                }
            }
        }
        let mut struct_of: Vec<Option<StructId>> = vec![None; n];
        let mut has_fuse = vec![false; n];
        let mut mult: BTreeMap<StructId, u32> = BTreeMap::new();
        // One forward pass: a shape's inputs are created before it, so they are keyed
        // already; an input that is not (a forward reference) leaves the shape ineligible.
        for (i, shape) in design.shapes.iter().enumerate() {
            if shape.id.0 != i {
                continue;
            }
            let fuse = matches!(shape.kind, ShapeKind::Fuse);
            let Some(key) = node_key(design, shape, &struct_of, &refs) else {
                continue;
            };
            let sid = match self.intern.get(&key) {
                Some(&sid) => sid,
                None => {
                    if self.intern.len() >= MAX_INTERNED_STRUCTURES {
                        continue;
                    }
                    let Ok(next) = u32::try_from(self.intern.len()) else {
                        continue;
                    };
                    let sid = StructId(next);
                    self.intern.insert(key, sid);
                    sid
                }
            };
            struct_of[i] = Some(sid);
            has_fuse[i] = fuse
                || shape
                    .inputs
                    .iter()
                    .any(|input| has_fuse.get(input.0).copied().unwrap_or(false));
            let m = mult.entry(sid).or_insert(0);
            *m = m.saturating_add(1);
        }
        MemoPlan {
            struct_of,
            has_fuse,
            mult,
        }
    }

    /// The kept shape of `sid`, if one is kept.
    pub(crate) fn kept(&self, sid: StructId) -> Option<MemoSlot> {
        self.kept.get(&sid).copied()
    }

    /// Whether another shape may be kept (the [`MAX_KEPT_SHAPES`] bound).
    pub(crate) fn has_room(&self) -> bool {
        self.kept.len() < MAX_KEPT_SHAPES
    }

    /// Record that `sid`'s pristine shape is kept at `slot`.
    pub(crate) fn record_kept(&mut self, sid: StructId, slot: MemoSlot) {
        self.kept.insert(sid, slot);
        self.stats.kept += 1;
    }

    /// Count one instance served from a kept shape.
    pub(crate) fn note_hit(&mut self) {
        self.stats.hits += 1;
    }

    /// Whether a shape lowered (and not touched since) from content digest `digest` is one
    /// valid solid, when a shape of that digest was checked before. Two lowerings of one
    /// digest build the same shape — the geometry cache serves either as the other, byte
    /// for byte — and the check reads nothing else. `None` when never checked or the memo
    /// is off.
    pub(crate) fn single_solid(&self, digest: &GeomDigest) -> Option<bool> {
        self.enabled
            .then(|| self.single_solids.get(digest).copied())
            .flatten()
    }

    /// Record [`Self::single_solid`]'s answer for `digest` (bounded by [`MAX_KEPT_SHAPES`]
    /// answers; beyond it a shape is simply checked again).
    pub(crate) fn record_single_solid(&mut self, digest: GeomDigest, valid: bool) {
        if self.enabled && self.single_solids.len() < MAX_KEPT_SHAPES {
            self.single_solids.insert(digest, valid);
        }
    }

    /// The values of measurement `what` with parameters `params` (by their bits) of a shape
    /// lowered from content digest `digest`, when it was recorded. Two lowerings of one digest
    /// build the same shape ([`Self::single_solid`]), so the same kernel calls on it return
    /// the same values — PROVIDED `params` carry every other input of the measurement exactly
    /// (e.g. every bit of the placement the shape was moved by and of any tool solid's
    /// dimensions): the caller's key must leave nothing out. `None` when never recorded or
    /// the memo is off.
    pub(crate) fn measured(
        &self,
        digest: &GeomDigest,
        what: &'static str,
        params: &[u64],
    ) -> Option<&[f64]> {
        if !self.enabled {
            return None;
        }
        self.measured
            .get(&(*digest, what, params.to_vec()))
            .map(Vec::as_slice)
    }

    /// Record [`Self::measured`]'s values (bounded by [`MAX_KEPT_SHAPES`] measurements;
    /// beyond it a shape is simply measured again).
    pub(crate) fn record_measured(
        &mut self,
        digest: GeomDigest,
        what: &'static str,
        params: Vec<u64>,
        values: Vec<f64>,
    ) {
        if self.enabled && self.measured.len() < MAX_KEPT_SHAPES {
            self.measured.insert((digest, what, params), values);
        }
    }

    /// Every CONTENT-KEYED answer this memo holds — [`Self::single_solid`]'s and
    /// [`Self::measured`]'s — to hand to another backend's memo ([`Self::adopt_answers`]).
    /// Unlike the kept shapes, these name no handle of this backend: each is a function of
    /// its key (a content digest and parameter bits) alone.
    pub(crate) fn answers(&self) -> MemoAnswers {
        MemoAnswers {
            single_solids: self.single_solids.iter().map(|(d, v)| (*d, *v)).collect(),
            measured: self
                .measured
                .iter()
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect(),
        }
    }

    /// Record every answer of `answers` this memo does not hold yet (as
    /// [`Self::record_single_solid`] / [`Self::record_measured`] would: nothing while the
    /// memo is off, nothing beyond its bounds). The answers are those this backend's kernel
    /// would give for the same keys ([`Self::single_solid`], [`Self::measured`]), so adopting
    /// them changes no result — another lane's measurement is simply not repeated here.
    pub(crate) fn adopt_answers(&mut self, answers: &MemoAnswers) {
        for (digest, valid) in &answers.single_solids {
            if !self.single_solids.contains_key(digest) {
                self.record_single_solid(*digest, *valid);
            }
        }
        for ((digest, what, params), values) in &answers.measured {
            let key = (*digest, *what, params.clone());
            if !self.measured.contains_key(&key) {
                self.record_measured(key.0, key.1, key.2, values.clone());
            }
        }
    }

    /// Count one refused memo operation; a refused instance also forgets the entry so the
    /// shape is rebuilt (and re-kept) from then on.
    pub(crate) fn note_fallback(&mut self, forget: Option<StructId>) {
        self.stats.fallbacks += 1;
        if let Some(sid) = forget {
            self.kept.remove(&sid);
        }
    }
}

/// Whether an environment value leaves the memo on (anything but an explicit off).
pub(crate) fn env_enables(value: Option<&str>) -> bool {
    !matches!(
        value.map(|v| v.trim().to_ascii_lowercase()).as_deref(),
        Some("off" | "0" | "false" | "no")
    )
}

/// One lowering's memo plan: each eligible shape's [`StructId`] and how many shapes of
/// the design share it.
#[derive(Debug)]
pub(crate) struct MemoPlan {
    struct_of: Vec<Option<StructId>>,
    has_fuse: Vec<bool>,
    mult: BTreeMap<StructId, u32>,
}

impl MemoPlan {
    /// The structural id of shape `id`, when it is eligible.
    pub(crate) fn struct_of(&self, id: ShapeId) -> Option<StructId> {
        if self.has_fuse.get(id.0).copied().unwrap_or(false) {
            return None;
        }
        self.struct_of.get(id.0).copied().flatten()
    }

    /// The result-only key used after an operation has recorded any fuse members.
    /// The caller checks that the actual member transforms were identities.
    pub(crate) fn placed_result_of(&self, id: ShapeId) -> Option<StructId> {
        self.has_fuse
            .get(id.0)
            .copied()
            .filter(|&has_fuse| has_fuse)?;
        self.struct_of.get(id.0).copied().flatten()
    }

    /// Whether `sid` occurs more than once in the design — worth keeping a copy of.
    pub(crate) fn shared(&self, sid: StructId) -> bool {
        self.mult.get(&sid).is_some_and(|&m| m >= 2)
    }
}

/// The canonical key of `shape`, or `None` when it is not eligible (see the module docs).
fn node_key(
    design: &Design,
    shape: &Shape,
    struct_of: &[Option<StructId>],
    refs: &[u32],
) -> Option<Vec<Atom>> {
    let mut k: Vec<Atom> = Vec::new();
    let child = |id: ShapeId| struct_of.get(id.0).copied().flatten().map(Atom::Child);
    if matches!(shape.kind, ShapeKind::Fuse) {
        k.push(Atom::Tag("fuse-result"));
    } else {
        kind_atoms(design, shape, &child, None, &mut k)?;
    }
    // The inputs, in order: a construction axis is a constant atom; every other input
    // must be keyed AND referenced only here (the closed-subtree rule).
    k.push(Atom::Int(shape.inputs.len() as u64));
    for input in &shape.inputs {
        let child = design.shapes.get(input.0)?;
        if matches!(child.kind, ShapeKind::Axis) {
            k.push(Atom::Tag("axis"));
            continue;
        }
        if refs.get(input.0).copied() != Some(1) {
            return None;
        }
        k.push(Atom::Child(struct_of.get(input.0).copied().flatten()?));
    }
    Some(k)
}

/// The kind and parameters of `shape` (no inputs), or `None` when its kind is never
/// shared. `child` names a shape a sub-shape reference points at outside the inputs; `assets`
/// are the contents of the imported files (without them an import is never shared).
fn kind_atoms(
    design: &Design,
    shape: &Shape,
    child: &dyn Fn(ShapeId) -> Option<Atom>,
    assets: Option<&AssetContents>,
    k: &mut Vec<Atom>,
) -> Option<()> {
    match &shape.kind {
        ShapeKind::Cylinder { diameter, height } => {
            k.push(Atom::Tag("cylinder"));
            quantities(k, &[diameter, height]);
        }
        ShapeKind::Cone {
            base_diameter,
            top_diameter,
            height,
        } => {
            k.push(Atom::Tag("cone"));
            quantities(k, &[base_diameter, top_diameter, height]);
        }
        ShapeKind::Box { dx, dy, dz } => {
            k.push(Atom::Tag("box"));
            quantities(k, &[dx, dy, dz]);
        }
        ShapeKind::Revolve {
            width,
            height,
            angle,
        } => {
            k.push(Atom::Tag("revolve"));
            quantities(k, &[width, height, angle]);
        }
        ShapeKind::SurfacePatch { net } => {
            k.push(Atom::Tag("surface_patch"));
            k.push(Atom::Int(net.len() as u64));
            for row in net {
                k.push(Atom::Int(row.len() as u64));
                for [x, y, z] in row {
                    quantities(k, &[x, y, z]);
                }
            }
        }
        ShapeKind::Sphere { diameter } => {
            k.push(Atom::Tag("sphere"));
            quantities(k, &[diameter]);
        }
        ShapeKind::RevolveProfile {
            profile,
            angle,
            axis_offset,
        } => {
            k.push(Atom::Tag("revolve_profile"));
            profile_atoms(design, *profile, k, 0)?;
            quantities(k, &[angle, axis_offset]);
        }
        ShapeKind::BoreHole { bore } => {
            k.push(Atom::Tag("bore_hole"));
            quantities(k, &[bore]);
        }
        ShapeKind::Fillet { radius } => {
            k.push(Atom::Tag("fillet"));
            quantities(k, &[radius]);
        }
        ShapeKind::Chamfer { distance } => {
            k.push(Atom::Tag("chamfer"));
            quantities(k, &[distance]);
        }
        ShapeKind::FilletIn { radius } => {
            k.push(Atom::Tag("fillet_in"));
            quantities(k, &[radius]);
        }
        ShapeKind::ChamferIn { distance } => {
            k.push(Atom::Tag("chamfer_in"));
            quantities(k, &[distance]);
        }
        ShapeKind::Translate { dx, dy, dz } => {
            k.push(Atom::Tag("move"));
            quantities(k, &[dx, dy, dz]);
        }
        ShapeKind::Rotate { ax, ay, az, angle } => {
            k.push(Atom::Tag("rotate"));
            quantities(k, &[ax, ay, az, angle]);
        }
        ShapeKind::Mirror { nx, ny, nz } => {
            k.push(Atom::Tag("mirror"));
            quantities(k, &[nx, ny, nz]);
        }
        ShapeKind::Extrude { profile, height } => {
            k.push(Atom::Tag("extrude"));
            profile_atoms(design, *profile, k, 0)?;
            quantities(k, &[height]);
        }
        ShapeKind::Shell { open, thickness } => {
            k.push(Atom::Tag("shell"));
            k.push(Atom::Int(open.len() as u64));
            for r in open {
                sub_shape_atoms(shape, r, child, k)?;
            }
            quantities(k, &[thickness]);
        }
        ShapeKind::FilletEdges { edges, radius } => {
            k.push(Atom::Tag("fillet_edges"));
            sub_shape_atoms(shape, edges, child, k)?;
            quantities(k, &[radius]);
        }
        ShapeKind::ChamferEdges { edges, distance } => {
            k.push(Atom::Tag("chamfer_edges"));
            sub_shape_atoms(shape, edges, child, k)?;
            quantities(k, &[distance]);
        }
        ShapeKind::Sweep { profile, path } => {
            k.push(Atom::Tag("sweep"));
            profile_atoms(design, *profile, k, 0)?;
            path_atoms(design, *path, k)?;
        }
        ShapeKind::Stitch => k.push(Atom::Tag("stitch")),
        ShapeKind::Thicken { distance } => {
            k.push(Atom::Tag("thicken"));
            quantities(k, &[distance]);
        }
        ShapeKind::SweepSections { profiles, path } => {
            k.push(Atom::Tag("sweep_sections"));
            k.push(Atom::Int(profiles.len() as u64));
            for p in profiles {
                profile_atoms(design, *p, k, 0)?;
            }
            path_atoms(design, *path, k)?;
        }
        ShapeKind::TrimSurface { bounds } => {
            k.push(Atom::Tag("trim_surface"));
            for q in bounds {
                quantities(k, &[q]);
            }
        }
        ShapeKind::PlacedLoft { sections } => {
            k.push(Atom::Tag("placed_loft"));
            k.push(Atom::Int(sections.len() as u64));
            for section in sections {
                profile_atoms(design, section.profile, k, 0)?;
                for q in section.origin.iter().chain(&section.rotation) {
                    quantities(k, &[q]);
                }
            }
        }
        ShapeKind::Loft { profiles, height } => {
            k.push(Atom::Tag("loft"));
            k.push(Atom::Int(profiles.len() as u64));
            for p in profiles {
                profile_atoms(design, *p, k, 0)?;
            }
            quantities(k, &[height]);
        }
        ShapeKind::Gear {
            module,
            teeth,
            pressure_angle,
            width,
            helix_angle,
        } => {
            k.push(Atom::Tag("gear"));
            quantities(k, &[module, teeth, pressure_angle, width, helix_angle]);
        }
        ShapeKind::SweptVolume {
            direction,
            travel,
            clearance,
        } => {
            k.push(Atom::Tag("swept_volume"));
            for x in direction {
                k.push(Atom::Int(x.to_bits()));
            }
            quantities(k, &[travel]);
            if let Some(clearance) = clearance {
                quantities(k, &[clearance]);
            }
        }
        ShapeKind::Cut => k.push(Atom::Tag("cut")),
        ShapeKind::Intersect => k.push(Atom::Tag("intersect")),
        ShapeKind::LinearPattern { count, spacing } => {
            k.push(Atom::Tag("linear_pattern"));
            quantities(k, &[count, spacing]);
        }
        ShapeKind::CircularPattern { count, radius } => {
            k.push(Atom::Tag("circular_pattern"));
            quantities(k, &[count, radius]);
        }
        ShapeKind::ImportedSolid { asset } => {
            let format = design.imported_assets.get(asset.0)?.format;
            let product = design.asset_products.get(asset).map(String::as_str);
            let content = assets?.get(*asset)?;
            import_atoms("import_geometry", format, product, &content.sha256, k);
        }
        ShapeKind::ImportedAssembly { asset } => {
            let format = design.imported_assets.get(asset.0)?.format;
            let content = assets?.get(*asset)?;
            import_atoms("import_assembly", format, None, &content.sha256, k);
        }
        // What these measure is their second input, the imported part, whose digest stands
        // beside the base's in the key.
        ShapeKind::PocketToFit { mate, fit } => {
            k.push(Atom::Tag("pocket_to_fit"));
            k.push(Atom::Tag(mate.tag()));
            k.push(Atom::Text(fit.as_str().to_string()));
        }
        ShapeKind::InsertionBevel {
            mouth,
            mate,
            clearance,
            lead_in,
            fit,
        } => {
            k.push(Atom::Tag("insertion_bevel"));
            sub_shape_atoms(shape, mouth, child, k)?;
            k.push(Atom::Tag(mate.tag()));
            quantities(k, &[clearance, lead_in]);
            k.push(Atom::Text(fit.as_str().to_string()));
        }
        ShapeKind::InsertionChannel {
            entry,
            clearance,
            mate,
            depth,
            through,
        } => {
            k.push(Atom::Tag("insertion_channel"));
            sub_shape_atoms(shape, entry, child, k)?;
            match clearance {
                ChannelClearance::Length(gap) => {
                    k.push(Atom::Tag("length"));
                    quantities(k, &[gap]);
                }
                ChannelClearance::Fit(fit) => {
                    k.push(Atom::Tag("fit"));
                    k.push(Atom::Text(fit.as_str().to_string()));
                }
            }
            k.push(Atom::Tag(mate.tag()));
            quantities(k, &[depth]);
            k.push(Atom::Int(u64::from(*through)));
        }
        // NEVER shared (module docs): `axis` (a datum, no geometry — it enters a parent's
        // key as the constant atom `axis` instead), `union` / `fuse` (design-wide
        // connector placement + recorded placements), `cut_opt` (an instance-spanned
        // warning), `opaque` (an error) — and any kind added later.
        _ => return None,
    }
    Some(())
}

/// An import: the builtin, the file's format, the `#product` it selects and the SHA-256 of the
/// file's bytes. (The unit of a STEP file is in its bytes, and an STL is read as millimetres.)
fn import_atoms(
    builtin: &'static str,
    format: AssetFormat,
    product: Option<&str>,
    content: &[u8; 32],
    k: &mut Vec<Atom>,
) {
    k.push(Atom::Tag(builtin));
    k.push(Atom::Tag(match format {
        AssetFormat::Step => "step",
        AssetFormat::Stl => "stl",
    }));
    match product {
        None => k.push(Atom::Tag("whole")),
        Some(name) => {
            k.push(Atom::Tag("product"));
            k.push(Atom::Text(name.to_string()));
        }
    }
    k.push(Atom::Digest(*content));
}

/// A content digest (SHA-256) of one shape's UNPLACED geometry subtree: the key of the
/// persistent geometry cache ([`super::GeometryBackend::geom_cache_load`]). Unlike a
/// [`StructId`] it is meaningful across processes: equal digests ⇔ equal canonical keys
/// (kind, every parameter by its bit pattern, the profiles / paths inline, an imported file by
/// the SHA-256 of its bytes, the inputs' digests in order).
pub type GeomDigest = [u8; 32];

/// The content digest of every shape the geometry cache may serve, indexed by shape
/// (`None` = never cached). Eligible: the memo's pure-geometry kinds over eligible inputs
/// — WITHOUT the memo's closed-subtree rule: a cached shape is read back as a fresh shape,
/// and no construction modifies its inputs (the booleans run non-destructively; the
/// blends — `fillet`, `chamfer`, `fillet_edges`, `chamfer_edges`, `fillet_in`, `chamfer_in`
/// — and `shell` work on a private copy of their input), so a shape shared with something
/// outside the subtree is simply built when that something needs it, and is the same shape
/// whether or not the cached one was built beside it — plus each `fuse` / `union`
/// for which `compound_ok` holds (the caller's check that no member's recorded placement
/// is ever read).
/// The content digest of every shape (see [`content_digests`]) with every `fuse` /
/// `union` eligible: two shapes with the same digest are the same geometry built the same
/// way (the export groups identical parts by it). `None` = not digestable: an import and what
/// is built on one among them, since this reads no file.
pub fn shape_digests(design: &Design) -> Vec<Option<GeomDigest>> {
    content_digests(design, None, &|_| true)
}

/// `assets`: the contents of the design's imported files; without them nothing built on an
/// import has a digest.
pub(crate) fn content_digests(
    design: &Design,
    assets: Option<&AssetContents>,
    compound_ok: &dyn Fn(&Shape) -> bool,
) -> Vec<Option<GeomDigest>> {
    content_digests_in_domain(design, assets, compound_ok, DIGEST_DOMAIN)
}

/// Keys for the result of a boolean after its operands have been built and placed.
/// The caller checks the actual transforms of every fuse and union in the subtree.
pub(crate) fn boolean_result_digests(
    design: &Design,
    assets: Option<&AssetContents>,
) -> Vec<Option<GeomDigest>> {
    content_digests_in_domain(design, assets, &|_| true, b"datum-geom-boolean-result-v1")
}

/// The digest of `import_geometry x "file.step#product"` for a file whose bytes have the
/// SHA-256 `content`: the backend that reads one product of a file keeps the others under the
/// digests their own imports ask for.
pub fn step_product_digest(product: &str, content: &[u8; 32]) -> GeomDigest {
    let mut k = Vec::new();
    import_atoms(
        "import_geometry",
        AssetFormat::Step,
        Some(product),
        content,
        &mut k,
    );
    k.push(Atom::Int(0)); // it has no inputs
    digest_of(DIGEST_DOMAIN, &k)
}

const DIGEST_DOMAIN: &[u8] = b"datum-geom-digest-v1";

fn digest_of(domain: &[u8], atoms: &[Atom]) -> GeomDigest {
    use sha2::{Digest as _, Sha256};
    let mut h = Sha256::new();
    h.update(domain);
    for atom in atoms {
        feed_atom(&mut h, atom);
    }
    h.finalize().into()
}

fn content_digests_in_domain(
    design: &Design,
    assets: Option<&AssetContents>,
    compound_ok: &dyn Fn(&Shape) -> bool,
    domain: &[u8],
) -> Vec<Option<GeomDigest>> {
    let n = design.shapes.len();
    let mut out: Vec<Option<GeomDigest>> = vec![None; n];
    for (i, shape) in design.shapes.iter().enumerate() {
        if shape.id.0 != i {
            continue;
        }
        let mut k: Vec<Atom> = Vec::new();
        if matches!(shape.kind, ShapeKind::Fuse | ShapeKind::Union) {
            if !compound_ok(shape) {
                continue;
            }
            k.push(Atom::Tag(if matches!(shape.kind, ShapeKind::Fuse) {
                "fuse"
            } else {
                "union"
            }));
        } else {
            let child = |id: ShapeId| out.get(id.0).copied().flatten().map(Atom::Digest);
            if kind_atoms(design, shape, &child, assets, &mut k).is_none() {
                continue;
            }
        }
        k.push(Atom::Int(shape.inputs.len() as u64));
        let mut inputs_ok = true;
        for input in &shape.inputs {
            match design.shapes.get(input.0) {
                Some(c) if matches!(c.kind, ShapeKind::Axis) => k.push(Atom::Tag("axis")),
                Some(_) => match out.get(input.0).copied().flatten() {
                    Some(d) => k.push(Atom::Digest(d)),
                    None => {
                        inputs_ok = false;
                        break;
                    }
                },
                None => {
                    inputs_ok = false;
                    break;
                }
            }
        }
        if !inputs_ok {
            continue;
        }
        out[i] = Some(digest_of(domain, &k));
    }
    out
}

/// One atom into a digest, self-delimiting (a type byte, then fixed-size or
/// length-prefixed bytes), so distinct atom sequences never hash the same bytes.
fn feed_atom(h: &mut sha2::Sha256, atom: &Atom) {
    use sha2::Digest as _;
    let mut text = |tag: u8, bytes: &[u8]| {
        h.update([tag]);
        h.update((bytes.len() as u64).to_le_bytes());
        h.update(bytes);
    };
    match atom {
        Atom::Tag(t) => text(1, t.as_bytes()),
        Atom::Bits(b) => {
            h.update([2]);
            h.update(b.to_le_bytes());
        }
        Atom::Dim(d) => text(3, format!("{d:?}").as_bytes()),
        Atom::Int(i) => {
            h.update([4]);
            h.update(i.to_le_bytes());
        }
        Atom::Text(t) => text(5, t.as_bytes()),
        Atom::Child(c) => {
            h.update([6]);
            h.update(c.0.to_le_bytes());
        }
        Atom::Digest(d) => {
            h.update([7]);
            h.update(d);
        }
    }
}

/// Push each quantity as its exact bit pattern + dimension.
fn quantities(k: &mut Vec<Atom>, qs: &[&Quantity]) {
    for q in qs {
        k.push(Atom::Bits(q.value.to_bits()));
        k.push(Atom::Dim(q.dim));
    }
}

/// A sub-shape reference: its kind, tag and the shape it names — by INPUT POSITION when
/// it names one of `shape`'s inputs (the usual case: a tag on the base), else by that
/// shape's structural id.
fn sub_shape_atoms(
    shape: &Shape,
    r: &SubShapeRef,
    child: &dyn Fn(ShapeId) -> Option<Atom>,
    k: &mut Vec<Atom>,
) -> Option<()> {
    let SubShapeRef {
        shape: target,
        kind,
        tag,
    } = r;
    k.push(Atom::Tag(match kind {
        SubShapeKind::Edge => "edge",
        SubShapeKind::Face => "face",
    }));
    k.push(Atom::Text(tag.clone()));
    match shape.inputs.iter().position(|i| i == target) {
        Some(pos) => {
            k.push(Atom::Tag("input"));
            k.push(Atom::Int(pos as u64));
        }
        None => k.push(child(*target)?),
    }
    Some(())
}

/// A 2D profile, inline (an offset / fillet chain recursively, bounded).
fn profile_atoms(design: &Design, id: ProfileId, k: &mut Vec<Atom>, depth: usize) -> Option<()> {
    if depth > MAX_PROFILE_DEPTH {
        return None;
    }
    let profile = design.profiles.get(id.0)?;
    match profile {
        Profile::Rect { w, h } => {
            k.push(Atom::Tag("p.rect"));
            quantities(k, &[w, h]);
        }
        Profile::Ellipse { w, h } => {
            k.push(Atom::Tag("p.ellipse"));
            quantities(k, &[w, h]);
        }
        Profile::Circle { d } => {
            k.push(Atom::Tag("p.circle"));
            quantities(k, &[d]);
        }
        Profile::Regular { n, across_flats } => {
            k.push(Atom::Tag("p.regular"));
            quantities(k, &[n, across_flats]);
        }
        Profile::RoundedRect { w, h, r } => {
            k.push(Atom::Tag("p.rounded_rect"));
            quantities(k, &[w, h, r]);
        }
        Profile::Polygon { points } | Profile::Spline { points } => {
            let tag = if matches!(profile, Profile::Spline { .. }) {
                "p.spline"
            } else {
                "p.polygon"
            };
            k.push(Atom::Tag(tag));
            k.push(Atom::Int(points.len() as u64));
            for (x, y) in points {
                quantities(k, &[x, y]);
            }
        }
        Profile::Outline { vertices } => {
            k.push(Atom::Tag("p.outline"));
            k.push(Atom::Int(vertices.len() as u64));
            for v in vertices {
                quantities(k, &[&v.at.0, &v.at.1]);
                match &v.arc_through {
                    None => k.push(Atom::Tag("line")),
                    Some((x, y)) => {
                        k.push(Atom::Tag("arc"));
                        quantities(k, &[x, y]);
                    }
                }
            }
        }
        Profile::Text(text) => text_atoms(text, k),
        Profile::Offset { base, distance } => {
            k.push(Atom::Tag("p.offset"));
            profile_atoms(design, *base, k, depth + 1)?;
            quantities(k, &[distance]);
        }
        Profile::Fillet { base, radii } => {
            k.push(Atom::Tag("p.fillet"));
            profile_atoms(design, *base, k, depth + 1)?;
            match radii {
                FilletRadii::Uniform(r) => {
                    k.push(Atom::Tag("uniform"));
                    quantities(k, &[r]);
                }
                FilletRadii::PerCorner(rs) => {
                    k.push(Atom::Tag("per_corner"));
                    k.push(Atom::Int(rs.len() as u64));
                    for r in rs {
                        quantities(k, &[r]);
                    }
                }
            }
        }
    }
    Some(())
}

/// The letters of a text profile: every number of every shape, and where the shapes stand.
fn text_atoms(text: &crate::text::TextProfile, k: &mut Vec<Atom>) {
    use crate::text::Edge;
    fn point(k: &mut Vec<Atom>, p: (f64, f64)) {
        k.extend([Atom::Bits(p.0.to_bits()), Atom::Bits(p.1.to_bits())]);
    }
    k.extend([Atom::Tag("p.text"), Atom::Int(text.shapes.len() as u64)]);
    for shape in &text.shapes {
        k.push(Atom::Int(shape.areas.len() as u64));
        for area in &shape.areas {
            k.push(Atom::Int(area.holes.len() as u64));
            for l in area.loops() {
                k.push(Atom::Int(l.vertices.len() as u64));
                for v in &l.vertices {
                    point(k, v.at);
                    match v.edge {
                        Edge::Line => k.push(Atom::Tag("line")),
                        Edge::Arc { through } => {
                            k.push(Atom::Tag("arc"));
                            point(k, through);
                        }
                        Edge::Quad { control } => {
                            k.push(Atom::Tag("quad"));
                            point(k, control);
                        }
                        Edge::Cubic { first, second } => {
                            k.push(Atom::Tag("cubic"));
                            point(k, first);
                            point(k, second);
                        }
                    }
                }
            }
        }
    }
    k.push(Atom::Int(text.letters.len() as u64));
    for letter in &text.letters {
        k.push(Atom::Int(letter.shape as u64));
        point(k, letter.at);
    }
}

/// A sweep path, inline.
fn path_atoms(design: &Design, id: PathId, k: &mut Vec<Atom>) -> Option<()> {
    match design.paths.get(id.0)? {
        Path::Arc { radius, angle } => {
            k.push(Atom::Tag("path.arc"));
            quantities(k, &[radius, angle]);
        }
        Path::Helix {
            radius,
            pitch,
            turns,
        } => {
            k.push(Atom::Tag("path.helix"));
            quantities(k, &[radius, pitch, turns]);
        }
        Path::Points { points, closed, up } => {
            k.push(Atom::Tag("path.points"));
            k.push(Atom::Int(points.len() as u64));
            for (x, y, z) in points {
                quantities(k, &[x, y, z]);
            }
            k.push(Atom::Int(u64::from(*closed)));
            match up {
                PointPathUp::Fixed((x, y, z)) => {
                    k.push(Atom::Tag("up.fixed"));
                    quantities(k, &[x, y, z]);
                }
                PointPathUp::PerPoint(ups) => {
                    k.push(Atom::Tag("up.per_point"));
                    k.push(Atom::Int(ups.len() as u64));
                    for (x, y, z) in ups {
                        quantities(k, &[x, y, z]);
                    }
                }
            }
        }
        Path::Segments {
            start: (x, y, z),
            heading,
            segments,
        } => {
            k.push(Atom::Tag("path.segments"));
            quantities(k, &[x, y, z, heading]);
            k.push(Atom::Int(segments.len() as u64));
            for s in segments {
                let (tag, rest) = match &s.shape {
                    SegmentShape::Line => ("line", None),
                    SegmentShape::Turn { angle, transition } => ("turn", Some((angle, transition))),
                    SegmentShape::Bend { angle, transition } => ("bend", Some((angle, transition))),
                };
                k.push(Atom::Tag(tag));
                quantities(k, &[&s.size]);
                if let Some((angle, transition)) = rest {
                    quantities(k, &[angle, transition]);
                }
            }
        }
        Path::Sub { base, from, to } => {
            k.push(Atom::Tag("path.sub"));
            quantities(k, &[from, to]);
            path_atoms(design, *base, k)?;
        }
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_env_switch_only_turns_off_on_an_explicit_off() {
        assert!(env_enables(None));
        assert!(env_enables(Some("")));
        assert!(env_enables(Some("on")));
        assert!(env_enables(Some("1")));
        for off in ["off", "OFF", " Off ", "0", "false", "no"] {
            assert!(!env_enables(Some(off)), "{off:?} disables the memo");
        }
    }

    // Value: protects=a lowered spring body's single-solid check is answered from the memo only for a digest checked before and only while the memo is on; fails_when=an unchecked digest gets an answer, a recorded answer is changed, or the memo answers while switched off; why_new=the single-solid memo is new; seam=GeomMemo::single_solid / record_single_solid; no_claim=does not pin which shapes general.rs records
    #[test]
    fn single_solid_answers_follow_the_digest_and_the_switch() {
        let (one, two) = ([1u8; 32], [2u8; 32]);
        let mut memo = GeomMemo::new(true);
        assert_eq!(memo.single_solid(&one), None);
        memo.record_single_solid(one, true);
        memo.record_single_solid(two, false);
        assert_eq!(memo.single_solid(&one), Some(true));
        assert_eq!(memo.single_solid(&two), Some(false));
        memo.set_enabled(false);
        assert_eq!(memo.single_solid(&one), None, "off: always checked again");

        let mut off = GeomMemo::new(false);
        off.record_single_solid(one, true);
        off.set_enabled(true);
        assert_eq!(off.single_solid(&one), None, "nothing recorded while off");
    }

    // Value: protects=a measurement of a lowered shape is answered from the memo only for the same digest, name and parameter bits, and only while the memo is on; fails_when=another digest, name or parameter (even -0.0 for 0.0) gets the recorded values, or the memo answers while off; why_new=the measurement memo is new; seam=GeomMemo::measured / record_measured; no_claim=does not pin which measurements the springs record
    #[test]
    fn measurements_follow_digest_name_and_parameter_bits() {
        let (one, two) = ([1u8; 32], [2u8; 32]);
        let zero = [0.0f64.to_bits()];
        let mut memo = GeomMemo::new(true);
        memo.record_measured(one, "fit", zero.to_vec(), vec![1.5, -2.0]);
        assert_eq!(memo.measured(&one, "fit", &zero), Some(&[1.5, -2.0][..]));
        assert_eq!(memo.measured(&two, "fit", &zero), None);
        assert_eq!(memo.measured(&one, "box", &zero), None);
        assert_eq!(memo.measured(&one, "fit", &[(-0.0f64).to_bits()]), None);
        memo.set_enabled(false);
        assert_eq!(memo.measured(&one, "fit", &zero), None);
        memo.record_measured(two, "fit", zero.to_vec(), vec![3.0]);
        memo.set_enabled(true);
        assert_eq!(
            memo.measured(&two, "fit", &zero),
            None,
            "nothing recorded while off"
        );
    }

    // Value: protects=another backend's memo adopts exactly the content-keyed answers (the
    // single-solid checks and the measurements, by digest, name and parameter bits), keeps
    // its own where it has one, and adopts nothing while off; fails_when=an answer lands
    // under another key, overwrites one the memo measured itself, or is adopted while the
    // memo is off; why_new=the motion check's side lane adopts the rigid half's answers;
    // seam=GeomMemo::answers / adopt_answers; no_claim=which answers a lane hands over
    #[test]
    fn a_memo_adopts_another_memos_content_keyed_answers_as_its_own() {
        let (one, two) = ([1u8; 32], [2u8; 32]);
        let zero = [0.0f64.to_bits()];
        let mut theirs = GeomMemo::new(true);
        theirs.record_measured(one, "fit", zero.to_vec(), vec![1.5, -2.0]);
        theirs.record_measured(two, "fit", zero.to_vec(), vec![7.0]);
        theirs.record_single_solid(one, true);
        theirs.record_single_solid(two, false);
        let answers = theirs.answers();

        let mut off = GeomMemo::new(false);
        off.adopt_answers(&answers);
        off.set_enabled(true);
        assert_eq!(
            off.answers(),
            MemoAnswers::default(),
            "nothing adopted while off"
        );

        let mut ours = GeomMemo::new(true);
        ours.record_measured(two, "fit", zero.to_vec(), vec![7.0]);
        ours.adopt_answers(&answers);
        assert_eq!(ours.measured(&one, "fit", &zero), Some(&[1.5, -2.0][..]));
        assert_eq!(ours.measured(&two, "fit", &zero), Some(&[7.0][..]));
        assert_eq!(ours.measured(&one, "fit", &[(-0.0f64).to_bits()]), None);
        assert_eq!(ours.single_solid(&one), Some(true));
        assert_eq!(ours.single_solid(&two), Some(false));
        assert_eq!(ours.answers(), answers, "the same answers, once each");
    }

    /// Every number of a text: the points of its letters and where they stand.
    fn numbers(text: &mut crate::text::TextProfile) -> Vec<&mut f64> {
        use crate::text::Edge;
        let mut points = Vec::new();
        for shape in &mut text.shapes {
            for area in &mut shape.areas {
                for l in std::iter::once(&mut area.outer).chain(&mut area.holes) {
                    for v in &mut l.vertices {
                        points.push(&mut v.at);
                        match &mut v.edge {
                            Edge::Line => {}
                            Edge::Arc { through: p } | Edge::Quad { control: p } => points.push(p),
                            Edge::Cubic { first, second } => points.extend([first, second]),
                        }
                    }
                }
            }
        }
        points.extend(text.letters.iter_mut().map(|l| &mut l.at));
        points.into_iter().flat_map(|(x, y)| [x, y]).collect()
    }

    // Value: protects=two texts that differ in one number of a letter (a corner, a point of a curve, a
    // point of a hole, its place), in the kind of an edge, in what is a hole or in which letter stands
    // where never share a cached solid, in one run or between two; fails_when=`text_atoms` leaves one
    // of them out: the old letter is then written for the new one; why_new=no other test changes a
    // letter with a cache on; seam=content_digests, GeomMemo::plan; no_claim=other profiles
    #[test]
    fn every_number_of_a_text_is_in_its_key() {
        use crate::text::{Area, Edge, LetterShape, Loop, LoopVertex, PlacedLetter, TextProfile};
        let outline = |at: f64, edges: &[Edge]| Loop {
            vertices: (0..edges.len())
                .map(|i| LoopVertex {
                    at: (at + i as f64, at - i as f64),
                    edge: edges[i],
                })
                .collect(),
        };
        let edges = [
            Edge::Line,
            Edge::Arc {
                through: (1.5, 2.5),
            },
            Edge::Quad {
                control: (3.5, 4.5),
            },
            Edge::Cubic {
                first: (5.5, 6.5),
                second: (7.5, 8.5),
            },
        ];
        let letter = |ch, shape, x| PlacedLetter {
            ch,
            shape,
            at: (x, 0.25),
        };
        let text = TextProfile {
            content: "ab".into(),
            shapes: vec![
                LetterShape {
                    areas: vec![Area {
                        outer: outline(10.0, &edges),
                        holes: vec![outline(20.0, &edges)],
                    }],
                },
                LetterShape {
                    areas: vec![Area {
                        outer: outline(30.0, &edges[..2]),
                        holes: Vec::new(),
                    }],
                },
            ],
            letters: vec![letter('a', 0, 0.5), letter('b', 1, 40.5)],
        };

        let mut texts = vec![text.clone()];
        let count = numbers(&mut text.clone()).len();
        assert_eq!(count, 2 * (8 + 8 + 3 + 2));
        for k in 0..count {
            let mut other = text.clone();
            let mut all = numbers(&mut other);
            *all[k] = all[k].next_up();
            texts.push(other);
        }
        let mut change = |by: &dyn Fn(&mut TextProfile)| {
            let mut other = text.clone();
            by(&mut other);
            texts.push(other);
        };
        change(&|t| {
            t.shapes[0].areas[0].outer.vertices[1].edge = Edge::Quad {
                control: (1.5, 2.5),
            }
        });
        change(&|t| {
            let hole = t.shapes[0].areas[0].holes.remove(0);
            t.shapes[0].areas.push(Area {
                outer: hole,
                holes: Vec::new(),
            });
        });
        change(&|t| t.letters[1].shape = 0);
        change(&|t| t.letters.truncate(1));

        let mut memo = GeomMemo::new(true);
        let (mut digests, mut ids) = (Vec::new(), Vec::new());
        for text in texts {
            let mut design = Design::default();
            let span = crate::span::Span::new(0, 0);
            let z = crate::geom_stub::datum_z(&mut design, span);
            let profile = design.add_profile(Profile::Text(Box::new(text)));
            let height = Quantity::mm(1.0);
            let solid = crate::geom_stub::extrude(&mut design, profile, height, z, span);
            digests.push(shape_digests(&design)[solid.0].expect("a digest"));
            ids.push(memo.plan(&design).struct_of(solid).expect("an id"));
        }
        let all = digests.len();
        digests.sort_unstable();
        digests.dedup();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!((digests.len(), ids.len()), (all, all));
    }
}
