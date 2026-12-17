//! The PROCESS-WIDE share of collision meshes: a meshing is done once, whichever backend
//! asks first — and the meshings the mesher refused, remembered across runs.
//!
//! Every backend keeps the collision meshes of its handles (`OcctBackend::meshes`), but the
//! checks of `datum assembly` run on several backends at once — the motion check and its
//! spring side lane, the collision lane, the insertion lane (`datum-cli`'s `phases`), an
//! emitted root and its order lane — and each lowers the same views, so each would mesh the
//! same parts again: the same CPU, the same triangles and BVHs held once per lane. And within
//! one backend, the instances of a repeated part (a memo copy per instance) are meshed one by
//! one. Here a mesh is keyed by everything it is made of and shared (an `Arc`, read only) by
//! every handle of every backend whose meshing has that key.
//!
//! ## The keys: one per MESHING
//!
//! A handle's collision mesh is the outcome of a LADDER of meshings (`OcctBackend::
//! obtain_meshes`): its shape at [`datum_core::collide::MESH_DEFLECTION_MM`], and — when that
//! gives no collision mesh — at a quarter of it. Each meshing is a function of its inputs
//! alone, and its key holds every one of them ([`mesh_key`]):
//!
//! - WHAT is meshed ([`MeshOf`]): the whole shape (`collision_mesh`), or the compound of its
//!   solids alone (`solids_collision_mesh`, a part with loose geometry beside its solids:
//!   `GeometryBackend::solids_collision_mesh`) — two meshes of one shape, never one for the
//!   other;
//! - the shape's CONTENT ([`ContentKey`]): a meshing meshes a private copy of the shape at
//!   the identity location (`collision_mesh_of` in the shim: `BRepBuilderAPI_Copy` without
//!   the mesh, then `BRepMesh`, the deviation measured on the copy, the face bands), so its
//!   triangles, BVH, bands and deviation are a function of that shape alone. Its key is the
//!   SHA-256 of the shape's exact bytes at the identity (`exact_brep_write`, the persistent
//!   geometry cache's description of a shape: every double, transform and analytic frame by
//!   bit pattern, the flags, the sub-shape sharing and a surface-less face's triangulation —
//!   the only mesh the copy keeps) — the trust model the cache already rests on: two shapes
//!   with the same bytes are the same shape to every computation (a cache hit is served as
//!   the shape that was built; the solids-only meshing meshes a private copy of the
//!   compound of the solids of such a copy, so it is a function of the same bytes);
//! - the DEFLECTION the shape is meshed at (by bit pattern): each step of the ladder is its
//!   own meshing with its own key, so a mesh or a refusal at one deflection never stands for
//!   another — and the ladder itself (which steps, in which order) is the caller's, applied
//!   the same way to the outcomes of its steps whether they come from the share, from a
//!   record or from a build;
//! - the ACCEPTANCE rule: the bound [`datum_core::collide::MAX_MESH_DEVIATION_MM`] a measured
//!   deviation must keep (by bit pattern; the rest of the rule — sizes, a mesh
//!   `CollisionMesh::with_bands` accepts — is code, salted into every record's name like the
//!   mesher itself).
//!
//! The POSE is not an input of a mesh: the triangles come back in the shape's own frame, and
//! each handle places the mesh at its own location, read exactly as the mesher reads it
//! (`OcctBackend::mesh_keys`). So a mesh from the share is exactly the mesh the handle's own
//! meshing would give, whichever backend built it and when.
//!
//! - Only outcomes that are a function of the key are shared: a mesh, or a refusal measured
//!   by the mesher ([`Refusal`]: a deviation above the bound, triangles that make no collision
//!   mesh). A meshing the kernel FAILED (an exception: out of memory, say) is not shared;
//!   whoever needs that key next meshes it itself, as it would have.
//! - The share holds meshes WEAKLY: a mesh lives as long as some backend keeps it, so the
//!   share never raises what the process holds; a key whose mesh was dropped is built again
//!   when asked (the same mesh). Refusals are kept (a few bytes each).
//! - A key being built is CLAIMED: another backend asking for it waits for that build
//!   instead of starting the same one (the same mesh, built once — a part whose meshing takes
//!   seconds and gigabytes is never meshed by two lanes at once). A backend NEVER WAITS
//!   WHILE HOLDING A CLAIM: it first builds and publishes everything it claimed, and a claim
//!   that passes to it while it waits (the builder released it, or every holder dropped the
//!   mesh) is built and settled at once, before its next wait ([`wait_each`]; [`wait`]
//!   releases any claim still held before it blocks). A ladder's next step is claimed only
//!   in the caller's next round, once every claim of this one is settled. So no two backends
//!   wait on each other, in whatever order their keys come. A claim whose build ends without
//!   a shareable outcome (a kernel failure, a panic) is released, and a waiter then claims
//!   and builds it.
//!
//! ## Refusals remembered across runs
//!
//! A refusal is also kept in the PERSISTENT geometry cache (`geom_cache`, when it is on) as
//! a record under [`refusal_key`] of the meshing's key — and the cache mixes the OpenCascade
//! and datum versions and the hash of every source deciding a build (the mesher, its
//! deflections and bound, `CollisionMesh` among them) into every entry's name. A later
//! meshing of that key is settled as refused without meshing: the outcome the mesher would
//! measure again, under the trust model the cache already rests on. A record is written only
//! for a shape whose bytes READ BACK exactly (`mesh_keys` checked: the cache's condition for
//! storing a shape), only for an outcome the mesher measured (never a kernel failure), and
//! a damaged or foreign record is no record (the shape is meshed). It is the costly outcome
//! to repeat — a B-spline part meshed at two deflections, both above the bound (one part of
//! the Verschalung: about 19 s of meshing and a transient of about 3.5 GB, in every run), or
//! a tapered part refused at the coarse deflection (it goes straight to the fine one).
//! Meshes themselves are not stored. The records are read and written whenever the geometry
//! cache is on, by every backend, also one outside the share.
//!
//! `DATUM_SHARED_MESHES=off` (or `0` / `false` / `no`) switches the share off: every handle
//! is meshed by its own backend, as before — the reference mode the equivalence tests
//! compare against (with `DATUM_GEOM_CACHE=off` as well, no refusal is remembered either).
//! Read once per process.

use std::collections::BTreeMap;
use std::sync::{Arc, Condvar, Mutex, OnceLock, Weak};

use datum_core::collide::CollisionMesh;
use sha2::{Digest, Sha256};

/// The environment switch: `DATUM_SHARED_MESHES=off` (or `0` / `false` / `no`) meshes every
/// handle on its own backend. Read once per process.
pub const SHARED_MESHES_ENV: &str = "DATUM_SHARED_MESHES";

/// The content digest's domain: a key is never confused with another use of the same bytes.
const KEY_DOMAIN: &[u8] = b"datum collision mesh key 1\n";

/// A shape's CONTENT key: the SHA-256 of its exact bytes at the identity
/// ([`digest_into`]).
pub(crate) type ContentKey = [u8; 32];

/// The domain of a meshing's key ([`mesh_key`]).
const MESH_DOMAIN: &[u8] = b"datum collision meshing 3\n";

/// A MESHING's key ([`mesh_key`]): the share's key, and the refusal records' — every input
/// of one meshing.
pub(crate) type MeshKey = [u8; 32];

/// WHAT a meshing meshes of a shape (part of its [`mesh_key`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum MeshOf {
    /// The whole shape (the shim's `collision_mesh`).
    Shape,
    /// The compound of its solids alone, its non-solid geometry left out (the shim's
    /// `solids_collision_mesh`).
    Solids,
}

impl MeshOf {
    /// Its byte in a [`mesh_key`].
    fn tag(self) -> u8 {
        match self {
            MeshOf::Shape => 1,
            MeshOf::Solids => 2,
        }
    }
}

/// The key of meshing `of` the shape of content `content` at `deflection` against the
/// acceptance bound [`datum_core::collide::MAX_MESH_DEVIATION_MM`]: every input of that
/// meshing (see *The keys: one per MESHING*).
pub(crate) fn mesh_key(content: &ContentKey, of: MeshOf, deflection: f64) -> MeshKey {
    let mut h = Sha256::new();
    h.update(MESH_DOMAIN);
    h.update(content);
    h.update([of.tag()]);
    h.update(deflection.to_bits().to_le_bytes());
    h.update(
        datum_core::collide::MAX_MESH_DEVIATION_MM
            .to_bits()
            .to_le_bytes(),
    );
    h.finalize().into()
}

/// The domain of a refusal record's key ([`refusal_key`]).
const REFUSAL_DOMAIN: &[u8] = b"datum collision mesh refusal 2\n";

/// The persistent geometry cache key of the refusal record of the meshing with key `key`
/// (domain-separated from every other entry's key: the shapes', the exact pairs').
pub(crate) fn refusal_key(key: &MeshKey) -> [u8; 32] {
    let mut h = Sha256::new();
    h.update(REFUSAL_DOMAIN);
    h.update(key);
    h.finalize().into()
}

/// Why a meshing the mesher MEASURED gives no collision mesh — the same for every shape with
/// its key.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Refusal {
    /// Its measured deviation (finite) lies above the bound.
    Deviation(f64),
    /// Its triangles make no collision mesh (the deviation no number, the sizes off, or
    /// `CollisionMesh::with_bands` refused them: an open surface).
    Unusable,
}

/// The payload of a refusal record: this, then the kind (1: [`Refusal::Deviation`] and the
/// deviation's `f64` bits, little-endian; 2: [`Refusal::Unusable`]).
const REFUSAL_MAGIC: &[u8] = b"DATUM-MESH-REFUSED 2\n";

/// The record of `refusal`: none for a [`Refusal::Deviation`] that is no refusal (not finite,
/// or within the bound).
pub(crate) fn refusal_record(refusal: Refusal) -> Option<Vec<u8>> {
    let mut payload = REFUSAL_MAGIC.to_vec();
    match refusal {
        Refusal::Deviation(d) => {
            if !(d.is_finite() && d > datum_core::collide::MAX_MESH_DEVIATION_MM) {
                return None;
            }
            payload.push(1);
            payload.extend_from_slice(&d.to_bits().to_le_bytes());
        }
        Refusal::Unusable => payload.push(2),
    }
    Some(payload)
}

/// The refusal a record's payload holds: `None` for anything but a well-formed record (a
/// deviation must be finite and above the bound).
pub(crate) fn parse_refusal(payload: &[u8]) -> Option<Refusal> {
    match payload.strip_prefix(REFUSAL_MAGIC)? {
        [1, bits @ ..] => {
            let d = f64::from_bits(u64::from_le_bytes(bits.try_into().ok()?));
            (d.is_finite() && d > datum_core::collide::MAX_MESH_DEVIATION_MM)
                .then_some(Refusal::Deviation(d))
        }
        [2] => Some(Refusal::Unusable),
        _ => None,
    }
}

/// Whether the share is on ([`SHARED_MESHES_ENV`] unset or anything but an explicit off).
pub fn enabled() -> bool {
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| enabled_from(std::env::var(SHARED_MESHES_ENV).ok().as_deref()))
}

/// [`enabled`] for an explicit [`SHARED_MESHES_ENV`] value (`None` = unset).
pub fn enabled_from(value: Option<&str>) -> bool {
    !matches!(
        value.map(|v| v.trim().to_ascii_lowercase()).as_deref(),
        Some("off" | "0" | "false" | "no")
    )
}

/// The content key ([`ContentKey`]) of a shape's exact bytes into `out`; false (nothing
/// written) when `out` is not 32 bytes long.
pub(crate) fn digest_into(bytes: &[u8], out: &mut [u8]) -> bool {
    if out.len() != 32 {
        return false;
    }
    let mut h = Sha256::new();
    h.update(KEY_DOMAIN);
    h.update((bytes.len() as u64).to_le_bytes());
    h.update(bytes);
    out.copy_from_slice(&h.finalize());
    true
}

/// What one key's meshing gave, as shared: its mesh, or no usable mesh (refused by the
/// mesher's own measure — the same for every shape with this key).
#[derive(Clone)]
pub(crate) enum Outcome {
    Mesh(Arc<CollisionMesh>),
    Refused,
}

impl Outcome {
    /// The mesh, if any.
    pub(crate) fn mesh(&self) -> Option<Arc<CollisionMesh>> {
        match self {
            Outcome::Mesh(m) => Some(Arc::clone(m)),
            Outcome::Refused => None,
        }
    }
}

/// One key in the share.
enum Slot {
    /// Claimed: some backend is building it.
    Building,
    /// Built (alive while some backend keeps the mesh).
    Mesh(Weak<CollisionMesh>),
    /// Refused by the mesher.
    Refused,
}

/// The answer to a [`lookup`]: the outcome, or the caller now holds the key's claim (build
/// it, then [`Claims::publish`]), or another backend is building it ([`wait`] after
/// publishing your own claims).
pub(crate) enum Lookup {
    Done(Outcome),
    Claimed,
    Pending,
}

struct Share {
    slots: Mutex<BTreeMap<MeshKey, Slot>>,
    /// Signalled whenever a claim is published or released.
    settled: Condvar,
    /// The share's size at which dead entries are dropped next.
    prune_at: Mutex<usize>,
}

/// The size of the share below which dead entries are never pruned.
const PRUNE_MIN: usize = 4096;

fn share() -> &'static Share {
    static SHARE: OnceLock<Share> = OnceLock::new();
    SHARE.get_or_init(|| Share {
        slots: Mutex::new(BTreeMap::new()),
        settled: Condvar::new(),
        prune_at: Mutex::new(PRUNE_MIN),
    })
}

fn slots() -> std::sync::MutexGuard<'static, BTreeMap<MeshKey, Slot>> {
    // A panic while the lock was held leaves the map consistent (every update is a single
    // insert or remove): keep using it.
    share().slots.lock().unwrap_or_else(|e| e.into_inner())
}

/// The state of `key` under the lock: its outcome, or claim it when nobody holds a live
/// one (absent, released, or a mesh every backend has dropped).
fn lookup_locked(map: &mut BTreeMap<MeshKey, Slot>, key: &MeshKey) -> Lookup {
    match map.get(key) {
        Some(Slot::Building) => Lookup::Pending,
        Some(Slot::Refused) => Lookup::Done(Outcome::Refused),
        Some(Slot::Mesh(weak)) => match weak.upgrade() {
            Some(mesh) => Lookup::Done(Outcome::Mesh(mesh)),
            None => {
                map.insert(*key, Slot::Building);
                Lookup::Claimed
            }
        },
        None => {
            map.insert(*key, Slot::Building);
            Lookup::Claimed
        }
    }
}

/// Look `key` up: its outcome, or its claim for the caller ([`Lookup::Claimed`] — the
/// caller must publish or release it through a [`Claims`]), or [`Lookup::Pending`].
pub(crate) fn lookup(key: &MeshKey, claims: &mut Claims) -> Lookup {
    let found = lookup_locked(&mut slots(), key);
    if matches!(found, Lookup::Claimed) {
        claims.held.push(*key);
    }
    found
}

/// Wait until `key` is no longer being built: its outcome, or its claim for the caller
/// (its builder released it, or every backend dropped its mesh). A caller never waits while
/// holding a claim — two callers holding each other's next key would wait forever — so any
/// claim `claims` still holds is RELEASED first (whoever needs that key next builds it: the
/// same mesh). Callers settle their claims before they wait ([`wait_each`]); this makes the
/// rule hold whatever a caller does.
pub(crate) fn wait(key: &MeshKey, claims: &mut Claims) -> Lookup {
    claims.release_all();
    let mut map = slots();
    loop {
        match lookup_locked(&mut map, key) {
            Lookup::Pending => {
                map = share().settled.wait(map).unwrap_or_else(|e| e.into_inner());
            }
            Lookup::Claimed => {
                claims.held.push(*key);
                return Lookup::Claimed;
            }
            done => return done,
        }
    }
}

/// Wait for each key of `pending` (`(i, key)`: the caller's item `i` stands for `key`) in
/// turn, never holding a claim while waiting: `each(i, Some(outcome))` for a key another
/// backend settled; `each(i, None)` when the key's claim passed to the caller (its builder
/// released it, or every backend dropped its mesh) — `each` builds it and publishes it (or
/// releases it) right there, BEFORE the next wait; a claim it leaves unsettled is released
/// by that wait. `claims` is locked only while waiting, so `each` may publish through it.
/// Two callers waiting on the same keys in opposite orders therefore never wait on each
/// other: neither holds a claim while it waits.
pub(crate) fn wait_each(
    pending: &[(usize, MeshKey)],
    claims: &Mutex<Claims>,
    mut each: impl FnMut(usize, Option<Outcome>),
) {
    for (i, key) in pending {
        let got = wait(key, &mut claims.lock().unwrap_or_else(|e| e.into_inner()));
        match got {
            Lookup::Done(outcome) => each(*i, Some(outcome)),
            // (`wait` never returns `Pending`; were it to, the caller builds the key on its
            // own, unshared — the same mesh.)
            Lookup::Claimed | Lookup::Pending => each(*i, None),
        }
    }
}

/// The keys a caller has claimed and not yet published: released (for another backend to
/// build) when dropped unpublished — a build that failed or panicked never leaves a waiter
/// stuck.
#[derive(Default)]
pub(crate) struct Claims {
    held: Vec<MeshKey>,
}

impl Claims {
    /// Release every claim still held (another backend asking for one of these keys builds
    /// it).
    fn release_all(&mut self) {
        for key in std::mem::take(&mut self.held) {
            settle(&key, None);
        }
    }

    /// Settle the claim on `key`: share `outcome`, or release the key when `None` (a build
    /// whose result is not a function of the key: a kernel failure).
    pub(crate) fn publish(&mut self, key: &MeshKey, outcome: Option<&Outcome>) {
        let Some(at) = self.held.iter().position(|k| k == key) else {
            return;
        };
        self.held.swap_remove(at);
        settle(key, outcome);
    }
}

impl Drop for Claims {
    fn drop(&mut self) {
        self.release_all();
    }
}

fn settle(key: &MeshKey, outcome: Option<&Outcome>) {
    {
        let mut map = slots();
        match outcome {
            Some(Outcome::Mesh(mesh)) => {
                map.insert(*key, Slot::Mesh(Arc::downgrade(mesh)));
            }
            Some(Outcome::Refused) => {
                map.insert(*key, Slot::Refused);
            }
            None => {
                map.remove(key);
            }
        }
        prune(&mut map);
    }
    share().settled.notify_all();
}

/// Drop the entries whose mesh every backend has dropped, once the share has doubled since
/// the last prune (so the share stays within twice its live entries, at least
/// [`PRUNE_MIN`]).
fn prune(map: &mut BTreeMap<MeshKey, Slot>) {
    let mut at = share().prune_at.lock().unwrap_or_else(|e| e.into_inner());
    if map.len() < *at {
        return;
    }
    map.retain(|_, slot| match slot {
        Slot::Mesh(weak) => weak.strong_count() > 0,
        Slot::Building | Slot::Refused => true,
    });
    *at = (2 * map.len()).max(PRUNE_MIN);
}

/// Drop `key` from the share, as a new process starts without it — for tests.
#[cfg(test)]
pub(crate) fn forget(key: &MeshKey) {
    slots().remove(key);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(n: u8) -> MeshKey {
        // Far from any real digest's prefix, so these tests never meet a real key.
        let mut k = [0xA5u8; 32];
        k[0] = n;
        k[31] = 0x5A;
        k
    }

    fn mesh() -> Arc<CollisionMesh> {
        let pts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let tris = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
        Arc::new(CollisionMesh::new(&pts, &tris, 0.0).expect("a tetrahedron meshes"))
    }

    #[test]
    fn the_switch_reads_explicit_offs_only() {
        assert!(enabled_from(None));
        assert!(enabled_from(Some("on")));
        for off in ["off", "0", "false", "no", " OFF "] {
            assert!(!enabled_from(Some(off)), "{off}");
        }
    }

    #[test]
    fn the_digest_is_sha256_of_the_domain_the_length_and_the_bytes() {
        let mut out = [0u8; 32];
        assert!(digest_into(b"abc", &mut out));
        let mut h = Sha256::new();
        h.update(KEY_DOMAIN);
        h.update(3u64.to_le_bytes());
        h.update(b"abc");
        assert_eq!(out[..], h.finalize()[..]);
        let mut other = [0u8; 32];
        assert!(digest_into(b"abd", &mut other));
        assert_ne!(out, other);
        assert!(
            !digest_into(b"abc", &mut [0u8; 31]),
            "a short slot is refused"
        );
    }

    /// A key is claimed by the first caller, pending for the others until published, then
    /// served to everyone; a refusal is served as such.
    #[test]
    fn the_first_caller_claims_and_the_others_get_its_outcome() {
        let (k, r) = (key(1), key(2));
        let mut mine = Claims::default();
        assert!(matches!(lookup(&k, &mut mine), Lookup::Claimed));
        let mut theirs = Claims::default();
        assert!(matches!(lookup(&k, &mut theirs), Lookup::Pending));
        let m = mesh();
        mine.publish(&k, Some(&Outcome::Mesh(Arc::clone(&m))));
        match lookup(&k, &mut theirs) {
            Lookup::Done(Outcome::Mesh(got)) => assert!(Arc::ptr_eq(&got, &m)),
            _ => panic!("the published mesh is served"),
        }
        assert!(matches!(lookup(&r, &mut mine), Lookup::Claimed));
        mine.publish(&r, Some(&Outcome::Refused));
        assert!(matches!(
            lookup(&r, &mut theirs),
            Lookup::Done(Outcome::Refused)
        ));
        assert!(theirs.held.is_empty() && mine.held.is_empty());
    }

    /// The share never keeps a mesh alive: once every holder drops it, the key is claimed
    /// (built again) by the next caller.
    #[test]
    fn a_dropped_mesh_is_built_again() {
        let k = key(3);
        let mut c = Claims::default();
        assert!(matches!(lookup(&k, &mut c), Lookup::Claimed));
        let m = mesh();
        c.publish(&k, Some(&Outcome::Mesh(Arc::clone(&m))));
        drop(m);
        assert!(matches!(lookup(&k, &mut c), Lookup::Claimed));
        c.publish(&k, None);
        // Released: the key is free again, the next caller claims it. (The share's size is
        // no measure here: other tests share it, and `forget` drops keys.)
        assert!(matches!(lookup(&k, &mut c), Lookup::Claimed));
        c.publish(&k, None);
    }

    /// A claim dropped unpublished (a failed build, a panic) is released: a waiter claims it.
    #[test]
    fn a_released_claim_passes_to_a_waiter() {
        let k = key(4);
        let mut builder = Claims::default();
        assert!(matches!(lookup(&k, &mut builder), Lookup::Claimed));
        let waiter = std::thread::spawn(move || {
            let mut c = Claims::default();
            match lookup(&k, &mut c) {
                Lookup::Pending => matches!(wait(&k, &mut c), Lookup::Claimed),
                Lookup::Claimed => true,
                Lookup::Done(_) => false,
            }
        });
        std::thread::sleep(std::time::Duration::from_millis(20));
        drop(builder);
        assert!(
            waiter.join().expect("the waiter ends"),
            "the waiter claims the key"
        );
    }

    /// The claims one caller (a third backend) holds pass to two waiters that wait for them
    /// in OPPOSITE orders, and each build fails (released, as a kernel failure is): each
    /// waiter builds a claim that passes to it before its next wait, so neither ever waits
    /// on the other. (Collecting such claims to build after the last wait hung here: each
    /// waiter took one key and then waited for the other's.)
    #[test]
    fn waiters_in_opposite_orders_never_wait_on_each_other() {
        use std::sync::mpsc;
        use std::time::Duration;
        for round in 0..64u8 {
            let at = |n: u8| {
                let mut k = [0xC3u8; 32];
                k[0] = round;
                k[1] = n;
                k
            };
            let (x, y) = (at(0), at(1));
            let mut holder = Claims::default();
            assert!(matches!(lookup(&x, &mut holder), Lookup::Claimed));
            assert!(matches!(lookup(&y, &mut holder), Lookup::Claimed));
            let (tx, rx) = mpsc::channel();
            for order in [[x, y], [y, x]] {
                let tx = tx.clone();
                std::thread::spawn(move || {
                    let claims = Mutex::new(Claims::default());
                    let pending: Vec<(usize, MeshKey)> =
                        order.iter().copied().enumerate().collect();
                    let mut built = 0usize;
                    wait_each(&pending, &claims, |i, got| {
                        if got.is_none() {
                            // The build fails in the kernel: the claim is released.
                            built += 1;
                            claims
                                .lock()
                                .unwrap_or_else(|e| e.into_inner())
                                .publish(&pending[i].1, None);
                        }
                    });
                    let held = claims.lock().unwrap_or_else(|e| e.into_inner()).held.len();
                    let _ = tx.send((built, held));
                });
            }
            drop(tx);
            std::thread::sleep(Duration::from_millis(2));
            // Both keys released at once (a failed batch's claims, dropped together).
            drop(holder);
            for _ in 0..2 {
                let (built, held) = rx
                    .recv_timeout(Duration::from_secs(30))
                    .expect("a waiter ends: no two waiters wait on each other");
                assert!(built <= 2);
                assert_eq!(held, 0, "a waiter ends holding no claim");
            }
        }
    }

    /// `wait` releases a claim the caller still holds before it blocks: a caller can never
    /// wait while holding a claim, whatever it does with its claims.
    #[test]
    fn wait_releases_the_callers_claims_first() {
        let (mine, theirs) = (key(6), key(7));
        let mut other = Claims::default();
        assert!(matches!(lookup(&theirs, &mut other), Lookup::Claimed));
        let mut c = Claims::default();
        assert!(matches!(lookup(&mine, &mut c), Lookup::Claimed));
        let waiter = std::thread::spawn(move || {
            let got = wait(&theirs, &mut c);
            (matches!(got, Lookup::Done(Outcome::Refused)), c.held.len())
        });
        // The waiter released `mine` before blocking: another caller claims it.
        let mut third = Claims::default();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        loop {
            match lookup(&mine, &mut third) {
                Lookup::Claimed => break,
                Lookup::Pending if std::time::Instant::now() < deadline => {
                    std::thread::sleep(std::time::Duration::from_millis(1));
                }
                _ => panic!("the waiter's claim is released"),
            }
        }
        third.publish(&mine, None);
        other.publish(&theirs, Some(&Outcome::Refused));
        let (refused, held) = waiter.join().expect("the waiter ends");
        assert!(refused && held == 0);
    }

    /// Waiters get the builder's outcome, whatever the threads' timing.
    #[test]
    fn waiters_get_the_published_mesh() {
        let k = key(5);
        let mut builder = Claims::default();
        assert!(matches!(lookup(&k, &mut builder), Lookup::Claimed));
        let m = mesh();
        let waiters: Vec<_> = (0..4)
            .map(|_| {
                std::thread::spawn(move || {
                    let mut c = Claims::default();
                    match lookup(&k, &mut c) {
                        Lookup::Pending => match wait(&k, &mut c) {
                            Lookup::Done(o) => o.mesh(),
                            _ => None,
                        },
                        Lookup::Done(o) => o.mesh(),
                        Lookup::Claimed => None,
                    }
                })
            })
            .collect();
        std::thread::sleep(std::time::Duration::from_millis(20));
        builder.publish(&k, Some(&Outcome::Mesh(Arc::clone(&m))));
        for w in waiters {
            let got = w.join().expect("a waiter ends").expect("it gets the mesh");
            assert!(Arc::ptr_eq(&got, &m));
        }
    }
}
