//! The context: an arena of shapes named by handles, and the shapes kept for the geometry memo.
//!
//! A handle is `(generation << 32) | slot`. A slot gets the EPOCH current when it was filled as its
//! generation, and the epoch only advances when [`OcctCtx::arena_truncate`] releases shapes. So before
//! the first release a handle is the bare number of its slot, and after one every handle to a released
//! shape is stale: [`OcctCtx::at`] refuses it, even when its slot is in use again.
//!
//! Shapes are reference counted (`Arc`) and may be read from several threads, so a context is `Sync`
//! without further ado. Batches still read it only through `&self`. What a shape holds can be written
//! through any copy of it, which nobody may do to a shape of the arena: see [`private_copy`].

use std::ops::Deref;
use std::pin::Pin;
use std::sync::{Arc, Mutex, OnceLock};

use occt_brepbuilder2::modifier::Copy;
use occt_parallel::work;
use occt_topo::{Explorer, Shape, ShapeEnum};

use crate::error::{called, fail, Answer, Result};
use crate::history::FaceHist;
use crate::integral::Integral;
use crate::meshed::Triangles;
use crate::operands::Operands;

const SLOT_BITS: u32 = 32;
const SLOT_MASK: usize = 0xFFFF_FFFF;

/// The version of the kernel. It is part of every key of a cache whose entries the kernel computed.
pub fn occt_version() -> String {
    "8.0.2-rust".to_string()
}

/// What `datum-occt` hands over when it makes a context: how it digests the bytes of a shape and of a
/// face into the keys of its caches.
#[derive(Clone, Copy, Debug)]
pub struct Digests {
    /// Of a collision mesh, into 32 bytes; false when there is no room for them.
    pub mesh_key: fn(&[u8], &mut [u8]) -> bool,
    /// Of a face of a display mesh.
    pub face_key: fn(&[u8]) -> [u8; 32],
}

/// An owned object of the bridge, with those methods of `cxx::UniquePtr` that `datum-occt` calls. It can
/// be a plain `Box` once `datum-occt` has only this kernel.
#[derive(Debug)]
pub struct UniquePtr<T>(Box<T>);

impl<T> UniquePtr<T> {
    pub fn new(value: T) -> Self {
        UniquePtr(Box::new(value))
    }
    pub fn into_inner(self) -> T {
        *self.0
    }
    pub fn as_ref(&self) -> Option<&T> {
        Some(&self.0)
    }
}

impl<T: Unpin> UniquePtr<T> {
    pub fn pin_mut(&mut self) -> Pin<&mut T> {
        Pin::new(&mut self.0)
    }
    pub fn as_mut(&mut self) -> Option<Pin<&mut T>> {
        Some(self.pin_mut())
    }
}

impl<T> Deref for UniquePtr<T> {
    type Target = T;
    fn deref(&self) -> &T {
        &self.0
    }
}

/// The triangles of a shape, and the deflection (mm) they keep.
pub(crate) type Kept = (f64, Arc<Triangles>);

/// A shape of the arena.
pub(crate) struct Slot {
    shape: Shape,
    generation: u32,
    /// Where its faces come from.
    hist: FaceHist,
    /// How many faces and edges it has: see [`allow_for`](crate::error::allow_for).
    pieces: OnceLock<usize>,
    /// Its volume, once measured. Whoever has a boolean checked asks for it again.
    volume: OnceLock<Integral>,
    /// Its triangles, once they were made for a file, and the deflection they keep.
    triangles: Mutex<Option<Kept>>,
}

/// The arena, and what is kept outside of it.
pub struct OcctCtx {
    slots: Vec<Slot>,
    epoch: u32,
    /// The shapes kept for the memo. No truncation releases one.
    kept: Vec<Shape>,
    pub(crate) digests: Digests,
    /// What is known of the shapes whose distances and overlaps were asked for.
    pub(crate) operands: Operands,
}

/// Shapes moved out of the arena of one context, on their way into another one, with their histories,
/// which name an operand by its place in the bundle.
pub struct ShapeBundle {
    shapes: Vec<(Shape, FaceHist)>,
}

/// A context may be read by several threads, and a bundle handed to one.
const _: () = {
    const fn shared<T: Send + Sync>() {}
    shared::<OcctCtx>();
    shared::<ShapeBundle>();
};

pub fn new_ctx(digests: Digests) -> UniquePtr<OcctCtx> {
    UniquePtr::new(OcctCtx {
        slots: Vec::new(),
        epoch: 0,
        kept: Vec::new(),
        digests,
        operands: Operands::default(),
    })
}

/// A context for the tests inside of this crate, without caches.
#[cfg(test)]
pub(crate) fn empty_ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// A copy of `s` that shares nothing with it, without its triangles.
///
/// Fillets, shells, prisms and the mesher write into the shape they are given: tolerances, curves on
/// faces, triangles. A shape of the arena is part of whatever else was made from it, and reads back from
/// the geometry cache as it was built. So such an operation gets a copy. The copy has the order of
/// sub-shapes, the geometry and the tolerances of its source.
pub(crate) fn private_copy(s: &Shape) -> Answer<Shape> {
    let copy = Copy::new(s, true)?;
    let copy = copy.shape()?;
    if copy.is_null() {
        fail!("could not copy the shape");
    }
    Ok(copy.clone())
}

/// The number of faces and edges, as often as they are used.
fn pieces_of(s: &Shape) -> usize {
    [ShapeEnum::Face, ShapeEnum::Edge]
        .map(|kind| Explorer::find(s, kind).count())
        .iter()
        .sum()
}

impl OcctCtx {
    /// `s` as a new shape of the arena, whose faces come from where `hist` says.
    pub(crate) fn push(&mut self, s: Shape, hist: FaceHist) -> Answer<usize> {
        if self.slots.len() >= SLOT_MASK {
            fail!("the shape arena is full (2^32 shapes)");
        }
        self.slots.push(Slot {
            shape: s,
            generation: self.epoch,
            hist,
            pieces: OnceLock::new(),
            volume: OnceLock::new(),
            triangles: Mutex::new(None),
        });
        Ok(self.handle(self.slots.len() - 1, self.epoch))
    }

    fn handle(&self, slot: usize, generation: u32) -> usize {
        ((generation as usize) << SLOT_BITS) | slot
    }

    pub(crate) fn slot(&self, h: usize) -> Answer<&Slot> {
        let (at, generation) = (h & SLOT_MASK, h >> SLOT_BITS);
        match self.slots.get(at) {
            Some(slot) if slot.generation as usize == generation => Ok(slot),
            None if generation >= self.epoch as usize => {
                fail!(whole "geometry handle out of range")
            }
            _ => {
                fail!(whole "geometry handle is stale: its shape was released by an arena truncate")
            }
        }
    }

    /// The shape of handle `h`, which may be a null one.
    pub(crate) fn at(&self, h: usize) -> Answer<&Shape> {
        let slot = self.slot(h)?;
        crate::error::allow_for(*slot.pieces.get_or_init(|| pieces_of(&slot.shape)));
        Ok(&slot.shape)
    }

    /// The shape of handle `h`, which is none of the null ones.
    pub(crate) fn shape(&self, h: usize) -> Answer<&Shape> {
        let s = self.at(h)?;
        if s.is_null() {
            fail!("the shape is null");
        }
        Ok(s)
    }

    /// The history of handle `h`, and the place of its measured volume.
    pub(crate) fn hist(&self, h: usize) -> Answer<&FaceHist> {
        Ok(&self.slot(h)?.hist)
    }
    pub(crate) fn volume_of_slot(&self, h: usize) -> Answer<&OnceLock<Integral>> {
        Ok(&self.slot(h)?.volume)
    }
    pub(crate) fn triangles_of_slot(&self, h: usize) -> Answer<&Mutex<Option<Kept>>> {
        Ok(&self.slot(h)?.triangles)
    }

    // ---- marks -------------------------------------------------------------------------------------
    // A mark is (`arena_len`, `arena_epoch`). It is stale once a truncation released a part of the arena
    // below it: then the slot below `len` was filled again in a later epoch, or is gone.

    pub fn arena_len(&self) -> usize {
        self.slots.len()
    }

    pub fn arena_epoch(&self) -> u64 {
        self.epoch.into()
    }

    pub fn arena_mark_live(&self, len: usize, epoch: u64) -> bool {
        let below = len.checked_sub(1).map(|last| self.slots.get(last));
        epoch <= self.arena_epoch()
            && match below {
                None => true,
                Some(last) => last.is_some_and(|slot| u64::from(slot.generation) <= epoch),
            }
    }

    fn require_live(&self, len: usize, epoch: u64) -> Answer<()> {
        if !self.arena_mark_live(len, epoch) {
            fail!(
                "the mark is stale (an earlier truncate already released part of the arena it names)"
            );
        }
        Ok(())
    }

    /// Releases every shape made since the mark.
    pub fn arena_truncate(&mut self, len: usize, epoch: u64) -> Result<()> {
        called("arena_truncate", || {
            self.require_live(len, epoch)?;
            self.release(len).map(drop)
        })
    }

    /// Takes the shapes from slot `len` on out of the arena. Their handles are stale from here on.
    fn release(&mut self, len: usize) -> Answer<Vec<Slot>> {
        if len >= self.slots.len() {
            return Ok(Vec::new());
        }
        let Some(next) = self.epoch.checked_add(1) else {
            fail!("the arena generation counter is exhausted");
        };
        self.epoch = next;
        Ok(self.slots.split_off(len))
    }

    // ---- bundles -----------------------------------------------------------------------------------
    // How a worker of a parallel lowering hands over what it built. The shapes are moved, not shared:
    // the worker's arena forgets them, as it does with every other result of its work.

    /// Moves the shapes made since the mark into a bundle and writes their handles to `handles`.
    pub fn arena_export(
        &mut self,
        len: usize,
        epoch: u64,
        handles: &mut Vec<usize>,
    ) -> Result<UniquePtr<ShapeBundle>> {
        called("arena_export", || {
            self.require_live(len, epoch)?;
            let from = handles.len();
            for (at, slot) in self.slots.iter().enumerate().skip(len) {
                work::tick();
                handles.push(self.handle(at, slot.generation));
            }
            let slots = match self.release(len) {
                Ok(slots) => slots,
                Err(why) => {
                    handles.truncate(from);
                    return Err(why);
                }
            };
            // An operand by its place in the bundle; a history with one that stays behind is none.
            let in_bundle = |operand: usize| (operand & SLOT_MASK).checked_sub(len);
            let shapes = slots.into_iter().map(|slot| {
                let hist = slot.hist.renamed(in_bundle).unwrap_or_default();
                (slot.shape, hist)
            });
            Ok(UniquePtr::new(ShapeBundle {
                shapes: shapes.collect(),
            }))
        })
    }

    /// Pushes the shapes of `bundle`, in its order; their handles.
    pub fn arena_import(&mut self, bundle: UniquePtr<ShapeBundle>) -> Result<Vec<usize>> {
        called("arena_import", || {
            let mut out: Vec<usize> = Vec::new();
            for (shape, hist) in bundle.into_inner().shapes {
                work::tick();
                // An operand comes before its result, so it is in this arena already.
                let hist = hist.renamed(|operand| out.get(operand).copied());
                out.push(self.push(shape, hist.unwrap_or_default())?);
            }
            Ok(out)
        })
    }

    // ---- the memo ----------------------------------------------------------------------------------
    // A kept shape and every instance of it are copies that share nothing, as if each had been built on
    // its own: a STEP file writes shapes that share as instances of one product.

    /// Keeps a copy of shape `h`; its number.
    pub fn memo_keep(&mut self, h: usize) -> Result<usize> {
        called("memo_keep", || {
            let copy = memo_copy(self.shape(h)?)?;
            self.kept.push(copy);
            Ok(self.kept.len() - 1)
        })
    }

    /// Pushes a new copy of kept shape `slot`.
    pub fn memo_instance(&mut self, slot: usize) -> Result<usize> {
        called("memo_instance", || {
            let Some(kept) = self.kept.get(slot) else {
                fail!("memo slot out of range");
            };
            let copy = memo_copy(kept)?;
            self.push(copy, FaceHist::Unknown)
        })
    }

    /// Marks the operands of a batch as parts of another shape, before its threads start.
    ///
    /// Whatever puts a shape into a compound marks it so, and booleans and distances do that with their
    /// operands. The mark is atomic here, so this hides no race. But a batch may stop early, and then it
    /// depends on the threads which of its queries ran. The mark is part of the shape's exact bytes,
    /// which name it in the caches.
    pub fn freeze_operands(&mut self, handles: &[usize]) {
        for &h in handles {
            work::tick();
            // (A stale handle is told by its query.)
            if let Some(operand) = self.at(h).ok().and_then(Shape::tshape) {
                operand.set_free(false);
            }
        }
    }
}

/// A copy of `s` for the memo. The kernel returns a part without geometry, such as an empty compound, as
/// it is. Such a shape is refused, and datum builds it again.
fn memo_copy(s: &Shape) -> Answer<Shape> {
    let copy = private_copy(s)?;
    let source = crate::brep::tshapes_of(s);
    if crate::brep::tshapes_of(&copy)
        .iter()
        .any(|t| source.binary_search(t).is_ok())
    {
        fail!("the copy would share a part without geometry with its source: not memoized");
    }
    Ok(copy)
}
