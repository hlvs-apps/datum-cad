//! PARALLEL LOWERING — independent sub-trees of a design built on worker backends.
//!
//! An assembly is a `union` of parts, and most parts are sub-trees no other part reads:
//! their kernel work (the booleans of a printed body, its threads, a supplied STEP
//! product) is independent. When a backend can [`fork`](super::GeometryBackend::lowering_fork)
//! fresh backends, the lowering of an assembly's top-level `union` hands such sub-trees
//! (JOBS) to worker threads, each with its own backend, while it walks the design as
//! always. When the walk reaches a job's root it ADOPTS the worker's result instead of
//! building the sub-tree: the worker's shapes move into this backend's arena
//! ([`arena_export`](super::GeometryBackend::arena_export) /
//! [`arena_import`](super::GeometryBackend::arena_import)), and the handles, placements,
//! warnings and transformed-compound marks the worker's walk recorded are taken over in
//! the place the walk would have recorded them itself. The shapes bring the record of where
//! their faces come from ([`super::origin`]) in the bundle.
//!
//! ## Why the result is the serial one
//!
//! - **A job is closed.** Its root's sub-tree is read by nothing outside it: every node
//!   below the root (axes aside — they carry no geometry) has all its parents — inputs and
//!   sub-shape references — inside the sub-tree, every sub-shape reference inside it
//!   names a node inside it, and none of its nodes was lowered before. So no other
//!   construction ever sees a shape of the sub-tree, and the sub-tree's lowering sees no
//!   shape from outside it.
//! - **A job's kinds read only their inputs.** Kinds that read another part or an outside
//!   shape (`pocket_to_fit`, `insertion_bevel`, `insertion_channel`, an imported assembly,
//!   `opaque`) are never inside a job.
//! - **The worker walks exactly as the walk would.** Its walker is configured like this
//!   one: the same design, the same deliverable root, the same solved union / fuse member
//!   poses (handed over, not recomputed), the same persistent-cache keys. It lowers the
//!   sub-tree in the walk's order with the walk's constructions, on independent topology —
//!   as the geometry memo's private copies and the persistent cache's read-backs already
//!   are (their trust models are unchanged: a worker uses both like any lowering).
//! - **What is recorded is recorded in the same order.** The walk adopts a job when it
//!   reaches the job's root, so the placements and warnings of the sub-tree land exactly
//!   where its own lowering would have put them.
//! - **Any failure falls back.** A job whose worker fails (an error, a panic, a shape that
//!   does not move) is simply lowered by the walk itself — so an error is reported by the
//!   serial path, in its place.
//!
//! What differs is what already differs between two serial lowerings of one design on
//! backends with different histories: the arena layout (which slots hold which shapes), and
//! which shapes are a fresh build and which a geometry-memo copy (a worker starts with an
//! empty memo, so it may build a structure the walk would have copied, or copy one the walk
//! would have built) — the B-rep data structure of a copy and a build differ, their geometry
//! does not, so every measurement, verdict and export is the same (the memo's and the
//! cache's gates, `datum-occt/tests/geom_memo.rs` / `geom_cache.rs`, compare exactly that
//! with the memo on and off, the cache cold and warm; `tests/parallel_lowering.rs` the same
//! for parallel and serial). The jobs are planned from the IR alone and adopted in walk
//! order, so the result does not depend on the number of threads or their timing.
//!
//! ## Groups, threads, the switch
//!
//! Jobs of the same part (the content digest of their root below the moves that place it)
//! form one GROUP that one worker lowers in walk order: the second instance of a part then
//! reuses the first one's work through that worker's geometry memo and cache, as the serial
//! walk does (a group of more than a worker's share of the jobs is split in runs). The
//! workers of all lowerings in the process together never exceed rayon's thread count
//! (`RAYON_NUM_THREADS`); with no free slot a lowering stays serial.
//! `DATUM_PARALLEL_LOWERING=off` (or `0` / `false` / `no`) lowers serially — the reference
//! mode the equivalence tests compare against.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::Arc;

use super::{
    memo, ArenaMark, Diagnostic, GeometryBackend, Handle, Lowerer, MemberTransforms, Placements,
};
use crate::ir::{Design, ShapeId, ShapeKind, SubShapeRef};

/// The environment switch: `DATUM_PARALLEL_LOWERING=off` (or `0` / `false` / `no`) lowers
/// every design serially. Read once per process.
pub const PARALLEL_LOWERING_ENV: &str = "DATUM_PARALLEL_LOWERING";

/// The planner's bound: sub-tree nodes it may visit per shape of the design (at least
/// [`PLAN_WORK_MIN`]).
const PLAN_WORK_PER_SHAPE: usize = 16;
const PLAN_WORK_MIN: usize = 200_000;

/// The stack of a worker thread (virtual memory, committed only as touched): the lowering
/// recurses over the design's shape tree, as on the compile thread and the check lanes.
const WORKER_STACK_BYTES: usize = 256 * 1024 * 1024;

/// Shapes moved out of one backend's arena ([`GeometryBackend::arena_export`]) on their way
/// into another's ([`GeometryBackend::arena_import`]). Backend-defined contents; it owns its
/// shapes exclusively, so it may cross threads.
pub struct ArenaBundle(pub Box<dyn std::any::Any + Send>);

/// A factory of fresh backends for lowering workers ([`GeometryBackend::lowering_fork`]),
/// called on the worker thread that uses the backend.
pub type LoweringFork<B> = Box<dyn Fn() -> B + Send + Sync>;

/// Whether parallel lowering is on ([`PARALLEL_LOWERING_ENV`] unset or anything but an
/// explicit off). Read once per process.
pub fn enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| memo::env_enables(std::env::var(PARALLEL_LOWERING_ENV).ok().as_deref()))
}

thread_local! {
    /// Jobs the lowerings on this thread adopted so far ([`jobs_adopted`]).
    static JOBS_ADOPTED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// How many jobs the lowerings on THIS thread have adopted so far (each a sub-tree a worker
/// lowered): what the equivalence tests read to know they compared a parallel lowering.
pub fn jobs_adopted() -> u64 {
    JOBS_ADOPTED.with(std::cell::Cell::get)
}

/// Worker threads lowering right now, in the whole process.
static ACTIVE_WORKERS: AtomicUsize = AtomicUsize::new(0);

/// Take up to `want` worker slots (the process-wide limit is rayon's thread count); the
/// number taken, possibly zero. Give them back with [`release`].
fn acquire(want: usize) -> usize {
    let limit = rayon::current_num_threads();
    let mut active = ACTIVE_WORKERS.load(Ordering::Acquire);
    loop {
        let taken = want.min(limit.saturating_sub(active));
        match ACTIVE_WORKERS.compare_exchange(
            active,
            active + taken,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => return taken,
            Err(now) => active = now,
        }
    }
}

fn release(n: usize) {
    ACTIVE_WORKERS.fetch_sub(n, Ordering::AcqRel);
}

/// The jobs of one lowering: groups of sub-tree roots in walk order, each group lowered by
/// one worker in its order.
#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct JobPlan {
    pub(crate) groups: Vec<Vec<ShapeId>>,
    /// Whether some job holds a `fuse` (the workers then need the fuse member poses).
    pub(crate) fuses: bool,
}

/// Kinds a job may contain: every kind whose lowering reads nothing but its own inputs
/// (and its profiles / paths, which are data).
fn kind_reads_only_inputs(kind: &ShapeKind, inputs: &[ShapeId]) -> bool {
    let refs_inputs = |r: &SubShapeRef| inputs.contains(&r.shape);
    match kind {
        ShapeKind::ImportedAssembly { .. }
        | ShapeKind::PocketToFit { .. }
        | ShapeKind::InsertionBevel { .. }
        | ShapeKind::InsertionChannel { .. }
        | ShapeKind::Opaque => false,
        ShapeKind::Shell { open, .. } => open.iter().all(refs_inputs),
        ShapeKind::FilletEdges { edges, .. } | ShapeKind::ChamferEdges { edges, .. } => {
            refs_inputs(edges)
        }
        _ => true,
    }
}

/// Kinds worth a worker: real kernel work (a lone primitive or move is cheaper to build
/// than to hand over).
fn kind_is_heavy(kind: &ShapeKind) -> bool {
    !matches!(
        kind,
        ShapeKind::Axis
            | ShapeKind::Box { .. }
            | ShapeKind::Cylinder { .. }
            | ShapeKind::Cone { .. }
            | ShapeKind::Sphere { .. }
            | ShapeKind::Revolve { .. }
            | ShapeKind::Translate { .. }
            | ShapeKind::Rotate { .. }
            | ShapeKind::Mirror { .. }
            | ShapeKind::Union
    )
}

/// The sub-shape references of a kind (the shapes they name).
pub(crate) fn sub_shape_targets(kind: &ShapeKind) -> Vec<ShapeId> {
    match kind {
        ShapeKind::Shell { open, .. } => open.iter().map(|r| r.shape).collect(),
        ShapeKind::FilletEdges { edges, .. } | ShapeKind::ChamferEdges { edges, .. } => {
            vec![edges.shape]
        }
        ShapeKind::InsertionBevel { mouth, .. } => vec![mouth.shape],
        ShapeKind::InsertionChannel { entry, .. } => vec![entry.shape],
        _ => Vec::new(),
    }
}

/// Plan the jobs of the `union` shape `top` (see the module docs): its members' sub-trees,
/// looked into through nested unions and through nodes that cannot be a job themselves;
/// `lowered(id)` says whether the walk already holds shape `id`; `assets` are the contents of
/// the imported files, which tell equal parts with an import from different ones.
pub(crate) fn plan(
    design: &Design,
    top: ShapeId,
    assets: &super::asset::AssetContents,
    lowered: &dyn Fn(ShapeId) -> bool,
) -> JobPlan {
    let n = design.shapes.len();
    // Every reader of each shape: its parents through inputs and sub-shape references.
    let mut parents: Vec<Vec<ShapeId>> = vec![Vec::new(); n];
    for shape in &design.shapes {
        let mut seen = BTreeSet::new();
        for c in shape
            .inputs
            .iter()
            .copied()
            .chain(sub_shape_targets(&shape.kind))
        {
            if c.0 < n && seen.insert(c) {
                parents[c.0].push(shape.id);
            }
        }
    }
    let is_axis = |id: ShapeId| {
        design
            .shapes
            .get(id.0)
            .is_some_and(|s| matches!(s.kind, ShapeKind::Axis))
    };
    // The planner's work (sub-tree nodes visited) is bounded by a few times the design's
    // size: a design whose members are deep chains of shared nodes would otherwise cost the
    // square of its size. Spent, nothing more is planned (the walk lowers the rest itself).
    let budget = std::cell::Cell::new(PLAN_WORK_PER_SHAPE.saturating_mul(n).max(PLAN_WORK_MIN));
    // Whether `root`'s sub-tree is a closed job of only-input kinds, and whether it is
    // worth one and holds a fuse.
    let job = |root: ShapeId| -> Option<(bool, bool)> {
        let mut inside = BTreeSet::new();
        let mut stack = vec![root];
        while let Some(id) = stack.pop() {
            if !inside.insert(id) {
                continue;
            }
            budget.set(budget.get().checked_sub(1)?);
            let shape = design.shapes.get(id.0)?;
            if shape.id != id || lowered(id) {
                return None;
            }
            stack.extend(shape.inputs.iter().copied());
        }
        let (mut heavy, mut fuses) = (false, false);
        for &id in &inside {
            let shape = design.shapes.get(id.0)?;
            if !kind_reads_only_inputs(&shape.kind, &shape.inputs) {
                return None;
            }
            if id != root && !is_axis(id) && parents[id.0].iter().any(|p| !inside.contains(p)) {
                return None;
            }
            heavy |= kind_is_heavy(&shape.kind);
            fuses |= matches!(shape.kind, ShapeKind::Fuse);
        }
        Some((heavy, fuses))
    };
    let mut roots: Vec<ShapeId> = Vec::new();
    let mut fuses = false;
    let mut visited = BTreeSet::new();
    // Depth first in input order: the order the walk lowers the members in.
    let mut stack: Vec<ShapeId> = design
        .shapes
        .get(top.0)
        .map(|s| s.inputs.iter().rev().copied().collect())
        .unwrap_or_default();
    while let Some(id) = stack.pop() {
        if budget.get() == 0 {
            break;
        }
        if !visited.insert(id) || is_axis(id) {
            continue;
        }
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        if !matches!(shape.kind, ShapeKind::Union) {
            match job(id) {
                Some((true, f)) => {
                    roots.push(id);
                    fuses |= f;
                    continue;
                }
                Some((false, _)) => continue,
                None => {}
            }
        }
        stack.extend(shape.inputs.iter().rev().copied());
    }
    // One group per content — of the part itself, whatever moves place it — in the order
    // of its first member.
    let keys = memo::content_digests(design, Some(assets), &|_| true);
    let placed_from = |mut id: ShapeId| {
        while let Some(shape) = design.shapes.get(id.0) {
            match (&shape.kind, shape.inputs.as_slice()) {
                (
                    ShapeKind::Translate { .. }
                    | ShapeKind::Rotate { .. }
                    | ShapeKind::Mirror { .. },
                    &[input],
                ) => id = input,
                _ => break,
            }
        }
        id
    };
    let mut group_of: BTreeMap<memo::GeomDigest, usize> = BTreeMap::new();
    let mut groups: Vec<Vec<ShapeId>> = Vec::new();
    for root in roots {
        match keys.get(placed_from(root).0).copied().flatten() {
            Some(key) => match group_of.get(&key) {
                Some(&g) => groups[g].push(root),
                None => {
                    group_of.insert(key, groups.len());
                    groups.push(vec![root]);
                }
            },
            None => groups.push(vec![root]),
        }
    }
    JobPlan { groups, fuses }
}

/// `groups` for `workers` workers: a group with more jobs than a worker's share of all of
/// them is split into consecutive runs of that share (each run then builds the part's
/// shared pieces once, instead of one worker building every instance of a part the walk
/// soon waits for). Walk order is kept.
fn balanced(groups: Vec<Vec<ShapeId>>, workers: usize) -> Vec<Vec<ShapeId>> {
    let jobs: usize = groups.iter().map(Vec::len).sum();
    let share = jobs.div_ceil(workers.max(1)).max(2);
    groups
        .into_iter()
        .flat_map(|g| {
            if g.len() <= share {
                vec![g]
            } else {
                g.chunks(share).map(<[ShapeId]>::to_vec).collect()
            }
        })
        .collect()
}

/// Everything a worker's walker shares with the walk it works for.
struct JobCtx {
    root: Option<ShapeId>,
    union_poses: Option<MemberTransforms>,
    union_uses_fuse_graph: bool,
    fuse_poses: Option<MemberTransforms>,
    fuse_members: Option<BTreeSet<ShapeId>>,
    digests: Option<Arc<Vec<Option<memo::GeomDigest>>>>,
    boolean_digests: Option<Arc<Vec<Option<memo::GeomDigest>>>>,
    assets: Arc<super::asset::AssetContents>,
}

/// What a worker's walk of one job recorded, its handles those of the worker's arena.
struct JobOut {
    handle: Option<Handle>,
    cache: Vec<(ShapeId, Handle)>,
    placements: Placements,
    warnings: Vec<Diagnostic>,
    transformed: Vec<ShapeId>,
    unpinned: Vec<ShapeId>,
}

/// A finished job: its record and its shapes, moved out of the worker's arena together with
/// the handles they had there.
struct JobDone {
    out: JobOut,
    bundle: super::ArenaBundle,
    handles: Vec<Handle>,
}

/// The jobs a walk waits for: their results as they arrive.
pub(crate) struct Jobs {
    rx: Receiver<(ShapeId, Option<JobDone>)>,
    pending: BTreeSet<ShapeId>,
    arrived: BTreeMap<ShapeId, Option<JobDone>>,
    cancel: Arc<AtomicBool>,
}

impl Jobs {
    /// The result of the job rooted at `id`, waiting for it: `None` when `id` is no job
    /// (or was taken already), `Some(None)` when its worker failed.
    fn take(&mut self, id: ShapeId) -> Option<Option<JobDone>> {
        if !self.pending.remove(&id) {
            return None;
        }
        loop {
            if let Some(done) = self.arrived.remove(&id) {
                return Some(done);
            }
            match self.rx.recv() {
                Ok((root, done)) => {
                    self.arrived.insert(root, done);
                }
                // Every worker is gone without this result.
                Err(_) => return Some(None),
            }
        }
    }
}

/// One job, lowered by a walker configured like the one it works for.
fn lower_job<B: GeometryBackend>(
    design: &Design,
    backend: &mut B,
    ctx: &JobCtx,
    memo_plan: Option<Arc<memo::MemoPlan>>,
    root: ShapeId,
) -> Result<JobOut, Diagnostic> {
    let mut walker = Lowerer {
        design,
        backend,
        cache: vec![None; design.shapes.len()],
        placements: Vec::new(),
        warnings: Vec::new(),
        memo: memo_plan,
        digests: ctx.digests.clone(),
        boolean_digests: ctx.boolean_digests.clone(),
        assets: ctx.assets.clone(),
        unpinned: BTreeSet::new(),
        root: ctx.root,
        union_poses: ctx.union_poses.clone(),
        union_uses_fuse_graph: ctx.union_uses_fuse_graph,
        fuse_poses: ctx.fuse_poses.clone(),
        fuse_members: ctx.fuse_members.clone(),
        transformed_compounds: BTreeSet::new(),
        may_fork: false,
        jobs: None,
    };
    let handle = walker.lower_shape(root)?;
    let cache = walker
        .cache
        .iter()
        .enumerate()
        .filter_map(|(i, h)| h.map(|h| (ShapeId(i), h)))
        .collect();
    Ok(JobOut {
        handle,
        cache,
        placements: walker.placements,
        warnings: walker.warnings,
        transformed: walker.transformed_compounds.into_iter().collect(),
        unpinned: walker.unpinned.into_iter().collect(),
    })
}

/// A worker thread: a fresh backend, then whole groups taken in order until none is left
/// (or the walk no longer needs them), each job's result sent as it is done.
fn worker<B: GeometryBackend>(
    design: &Design,
    fork: &LoweringFork<B>,
    ctx: &JobCtx,
    groups: &[Vec<ShapeId>],
    next: &AtomicUsize,
    cancel: &AtomicBool,
    tx: Sender<(ShapeId, Option<JobDone>)>,
) {
    let mut backend = fork();
    let memo_plan = backend
        .geom_memo()
        .filter(|m| m.enabled())
        .map(|m| Arc::new(m.plan(design)));
    loop {
        if cancel.load(Ordering::Acquire) {
            return;
        }
        let g = next.fetch_add(1, Ordering::AcqRel);
        let Some(group) = groups.get(g) else {
            return;
        };
        for &root in group {
            let mark: ArenaMark = backend.arena_mark();
            let lowered = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                lower_job(design, &mut backend, ctx, memo_plan.clone(), root)
            }));
            let (done, healthy) = match lowered {
                Ok(Ok(out)) => match backend.arena_export(mark) {
                    Ok((bundle, handles)) => (
                        Some(JobDone {
                            out,
                            bundle,
                            handles,
                        }),
                        true,
                    ),
                    Err(_) => (None, backend.arena_truncate(mark).is_ok()),
                },
                Ok(Err(_)) => (None, backend.arena_truncate(mark).is_ok()),
                // A panic leaves the backend in an unknown state: this worker stops.
                Err(_) => (None, false),
            };
            if tx.send((root, done)).is_err() || !healthy {
                return;
            }
        }
    }
}

impl<B: GeometryBackend> Lowerer<'_, B> {
    /// At the walk's top-level `union` `top` (its member poses solved): plan its jobs and,
    /// when there are at least two groups and worker slots, run `walk` — the walk of the
    /// union's members — while workers lower the jobs; else run `walk` alone.
    pub(super) fn with_jobs<T>(
        &mut self,
        top: ShapeId,
        walk: impl FnOnce(&mut Self) -> Result<T, Diagnostic>,
    ) -> Result<T, Diagnostic> {
        if !self.may_fork || self.jobs.is_some() || !enabled() {
            return walk(self);
        }
        // Planned once per walk, at the first union it lowers.
        self.may_fork = false;
        let Some(fork) = self.backend.lowering_fork() else {
            return walk(self);
        };
        let cache = &self.cache;
        let plan = plan(self.design, top, &self.assets, &|id| {
            cache.get(id.0).is_some_and(Option::is_some)
        });
        if plan.groups.len() < 2 {
            return walk(self);
        }
        let workers = acquire(plan.groups.len());
        if workers == 0 {
            return walk(self);
        }
        if plan.fuses && !self.union_uses_fuse_graph {
            // The poses a fuse places its members by, solved once here for every worker
            // (the walk solves the same ones itself when it first needs them).
            let design = self.design;
            self.fuse_members.get_or_insert_with(|| {
                crate::history::assembly_root(design)
                    .into_iter()
                    .flat_map(|root| crate::assembly::leaf_members(design, root))
                    .collect()
            });
            self.fuse_poses
                .get_or_insert_with(|| MemberTransforms::new(design, None, false));
        }
        let ctx = JobCtx {
            root: self.root,
            union_poses: self.union_poses.clone(),
            union_uses_fuse_graph: self.union_uses_fuse_graph,
            fuse_poses: self.fuse_poses.clone(),
            fuse_members: self.fuse_members.clone(),
            digests: self.digests.clone(),
            boolean_digests: self.boolean_digests.clone(),
            assets: self.assets.clone(),
        };
        let groups = balanced(plan.groups, workers);
        let pending: BTreeSet<ShapeId> = groups.iter().flatten().copied().collect();
        let next = AtomicUsize::new(0);
        let cancel = Arc::new(AtomicBool::new(false));
        let design = self.design;
        let result = std::thread::scope(|scope| {
            let (tx, rx) = channel();
            for i in 0..workers {
                let tx = tx.clone();
                let (fork, ctx, groups, next, cancel) = (&fork, &ctx, &groups, &next, &*cancel);
                let spawned = std::thread::Builder::new()
                    .name(format!("datum-lower-{i}"))
                    .stack_size(WORKER_STACK_BYTES)
                    .spawn_scoped(scope, move || {
                        // A panic outside a job (making the backend, planning its memo)
                        // only ends this worker: its unsent jobs fall back to the walk.
                        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                            worker(design, fork, ctx, groups, next, cancel, tx)
                        }));
                    });
                // A worker that cannot start leaves its groups to the others (or, with
                // none, every job to the walk).
                drop(spawned);
            }
            drop(tx);
            self.jobs = Some(Jobs {
                rx,
                pending,
                arrived: BTreeMap::new(),
                cancel: Arc::clone(&cancel),
            });
            let result = walk(self);
            // Whatever the walk did not adopt is not needed: stop the workers early.
            if let Some(jobs) = self.jobs.take() {
                jobs.cancel.store(true, Ordering::Release);
                drop(jobs);
            }
            result
        });
        release(workers);
        result
    }

    /// When `id` is a job's root: adopt the job's result into this walk (its handle), or
    /// `None` — no job, or the job failed and the walk lowers `id` itself.
    pub(super) fn adopt_job(&mut self, id: ShapeId) -> Option<Handle> {
        let done = self.jobs.as_mut()?.take(id)??;
        let new = self.backend.arena_import(done.bundle).ok()?;
        if new.len() != done.handles.len() {
            return None;
        }
        let moved: BTreeMap<Handle, Handle> = done.handles.into_iter().zip(new).collect();
        let at = |h: Handle| moved.get(&h).copied();
        let out = done.out;
        // Every handle the job recorded must have moved (all were made in its arena range);
        // otherwise the walk lowers the sub-tree itself.
        let handle = at(out.handle?)?;
        let cache: Vec<(ShapeId, Handle)> = out
            .cache
            .iter()
            .map(|&(sid, h)| Some((sid, at(h)?)))
            .collect::<Option<_>>()?;
        let placements: Placements = out
            .placements
            .iter()
            .map(|&(sid, h)| Some((sid, at(h)?)))
            .collect::<Option<_>>()?;
        for (sid, h) in cache {
            // Only the job's own shapes are new here; an axis datum the walk holds already
            // keeps its handle (the job lowered its own, equal one).
            if let Some(slot @ None) = self.cache.get_mut(sid.0) {
                *slot = Some(h);
            }
        }
        self.placements.extend(placements);
        self.warnings.extend(out.warnings);
        self.transformed_compounds.extend(out.transformed);
        self.unpinned.extend(out.unpinned);
        JOBS_ADOPTED.with(|n| n.set(n.get() + 1));
        Some(handle)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn design(src: &str) -> (Design, ShapeId) {
        let r = crate::pipeline::compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("an IR");
        let root = crate::history::assembly_root(&design).expect("an assembly root");
        (design, root)
    }

    // Value: protects=a part whose sub-tree is shared with another part is never a job (its
    // shared node would be built twice and recorded twice), while closed parts are, grouped by
    // content in walk order; fails_when=the closedness check, the grouping or the order
    // changes; why_new=the job planner is new; seam=plan; no_claim=the kernel results (the
    // OCCT equivalence tests)
    #[test]
    fn closed_heavy_parts_are_jobs_grouped_by_content() {
        let (d, root) = design(
            "fn part(x: Length) -> Solid { return move(cut(box(10mm, 10mm, 10mm), \
             cylinder(4mm, 30mm, datum_z())), x, 0mm, 0mm); }\n\
             fn main() { let shared = cylinder(2mm, 40mm, datum_z()); \
             let a = part(0mm); let b = part(20mm); let c = move(part(40mm), 0mm, 5mm, 0mm); \
             let d = cut(box(5mm, 5mm, 5mm), shared); let e = cut(box(6mm, 6mm, 6mm), shared); \
             let plain = box(1mm, 1mm, 1mm); \
             emit union(a, b, c, d, e, plain); }",
        );
        let p = plan(&d, root, &Default::default(), &|_| false);
        let members = d.shapes[root.0].inputs.clone();
        // a, b, c are closed and heavy, and the same part placed three times (one group, in
        // walk order); d and e share `shared` (not closed: their cuts, looked into, are not
        // closed either, but `shared` itself is a light primitive); the lone box is light.
        let flat: Vec<ShapeId> = p.groups.iter().flatten().copied().collect();
        assert!(!flat.contains(&members[3]) && !flat.contains(&members[4]));
        assert!(!flat.contains(&members[5]));
        assert_eq!(
            p.groups,
            vec![vec![members[0], members[1], members[2]]],
            "{:?}",
            p.groups
        );
        assert!(!p.fuses);
        // Nothing already lowered is planned.
        let none = plan(&d, root, &Default::default(), &|id| id == members[2]);
        assert!(!none.groups.iter().flatten().any(|&r| r == members[2]));
    }
}
