//! The PROCESS-WIDE share of collision meshes: a shape is meshed once, whichever backend
//! asks first.
//!
//! Every backend keeps the collision meshes of its handles (`OcctBackend::meshes`), but the
//! checks of `datum assembly` run on several backends at once — the motion check and its
//! spring side lane, the collision lane, the insertion lane (`datum-cli`'s `phases`), an
//! emitted root and its order lane — and each lowers the same views, so each would mesh the
//! same parts again: the same CPU, the same triangles and BVHs held once per lane. And within
//! one backend, the instances of a repeated part (a memo copy per instance) are meshed one by
//! one. Here a mesh is keyed by its shape's CONTENT and shared (an `Arc`, read only) by every
//! handle of every backend whose shape has that content.
//!
//! ## Why a shared mesh is the mesh the backend would build
//!
//! A handle's collision mesh is built from a private copy of its shape at the identity
//! location (`collision_mesh_of` in the shim: `BRepBuilderAPI_Copy` without the mesh, then
//! `BRepMesh`, the deviation measured on the copy, the face bands), placed by the shape's
//! location. Its triangles, BVH, bands and deviation are therefore a function of the shape
//! at the identity alone, and its pose a function of the location alone. The KEY is the
//! SHA-256 of the shape's exact bytes at the identity (`exact_brep_write`, the persistent
//! geometry cache's description of a shape: every double, transform and analytic frame by
//! bit pattern, the flags and the sub-shape sharing, no mesh) — the trust model the cache
//! already rests on: two shapes with the same bytes are the same shape to every computation
//! (a cache hit is served as the shape that was built). The POSE is read from the requesting
//! handle's location exactly as the mesher reads it. So a mesh from the share is exactly the
//! mesh the handle's own build would give, whichever backend built it and when.
//!
//! - Only outcomes that are a function of the key are shared: a mesh, or a refusal measured
//!   by the mesher (a deviation above the bound at both deflections, no triangles). A build
//!   the kernel FAILED (an exception: out of memory, say) is not shared; whoever needs that
//!   key next builds it itself, as it would have.
//! - The share holds meshes WEAKLY: a mesh lives as long as some backend keeps it, so the
//!   share never raises what the process holds; a key whose mesh was dropped is built again
//!   when asked (the same mesh). Refusals are kept (a few bytes each).
//! - A key being built is CLAIMED: another backend asking for it waits for that build
//!   instead of starting the same one (the same mesh, built once — a part whose meshing takes
//!   seconds and gigabytes is never meshed by two lanes at once). A backend first builds and
//!   publishes everything it claimed and only then waits, so no two backends wait on each
//!   other; a claim whose build ends without a shareable outcome (a kernel failure, a panic)
//!   is released, and a waiter then claims and builds it.
//!
//! `DATUM_SHARED_MESHES=off` (or `0` / `false` / `no`) switches the share off: every handle
//! is meshed by its own backend, as before — the reference mode the equivalence tests
//! compare against. Read once per process.

use std::collections::BTreeMap;
use std::sync::{Arc, Condvar, Mutex, OnceLock, Weak};

use datum_core::collide::CollisionMesh;
use sha2::{Digest, Sha256};

/// The environment switch: `DATUM_SHARED_MESHES=off` (or `0` / `false` / `no`) meshes every
/// handle on its own backend. Read once per process.
pub const SHARED_MESHES_ENV: &str = "DATUM_SHARED_MESHES";

/// The digest's domain: a key is never confused with another use of the same bytes.
const KEY_DOMAIN: &[u8] = b"datum collision mesh key 1\n";

/// A collision mesh's content key: the SHA-256 of its shape's exact bytes at the identity.
pub(crate) type MeshKey = [u8; 32];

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

/// The key digest of a shape's exact bytes into `out`; false (nothing written) when `out`
/// is not 32 bytes long.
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

/// What one key's build gave, as shared: its mesh, or no usable mesh (refused by the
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
/// (its builder released it, or every backend dropped its mesh). Call only once every claim
/// the caller holds is published or released (so no two callers wait on each other).
pub(crate) fn wait(key: &MeshKey, claims: &mut Claims) -> Lookup {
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

/// The keys a caller has claimed and not yet published: released (for another backend to
/// build) when dropped unpublished — a build that failed or panicked never leaves a waiter
/// stuck.
#[derive(Default)]
pub(crate) struct Claims {
    held: Vec<MeshKey>,
}

impl Claims {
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
        for key in std::mem::take(&mut self.held) {
            settle(&key, None);
        }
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

/// How many keys the share holds (live, refused or being built) — for tests.
#[cfg(test)]
pub(crate) fn len() -> usize {
    slots().len()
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
        assert!(len() > 0);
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
