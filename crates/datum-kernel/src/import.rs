//! Files, read.
//!
//! What a file calls a body is a body here, or an error that names it (`facets.rs`). A file comes from anywhere: a
//! damaged one is an error, and never a part of what is in it.

use std::pin::Pin;
use std::rc::Rc;

use occt_parallel::work;
use occt_step::for_datum::{self, StepTree};
use occt_step::step_caf_control::Files;
use occt_step::step_control::WorkSession;
use occt_step::StepError;
use occt_topo::{Explorer, Shape, ShapeEnum};

use crate::brep::{bytes_of, carries_mesh};
use crate::context::OcctCtx;
use crate::error::{called, fail, message, Answer, Result};
use crate::facets::Facets;
use crate::history::FaceHist;
use crate::step::failure;
use crate::stl;
use crate::types::ImportResult;

/// How many documents are open in the STEP reader and writer. Here a document is a value that ends with the
/// call it was made for, so there is none.
pub fn xcaf_open_documents() -> usize {
    0
}

/// The hash of the bytes of a file (FNV-1a, 16 hex digits), as `datum-core` has it.
fn hash_of(bytes: &[u8]) -> String {
    let hash = bytes.iter().fold(0xcbf2_9ce4_8422_2325, |hash: u64, byte| {
        (hash ^ u64::from(*byte)).wrapping_mul(0x100_0000_01b3)
    });
    format!("{hash:016x}")
}

fn read_file(path: &str) -> Answer<Vec<u8>> {
    match std::fs::read(path) {
        Ok(bytes) => Ok(bytes),
        Err(e) => fail!(whole "could not open `{path}`: {e}"),
    }
}

/// The files that a STEP file names for the shapes of its products: wherever they are, as the C++ side has it.
struct OtherFiles;

impl Files for OtherFiles {
    fn exists(&self, path: &str) -> bool {
        // Nobody knows where a device or a folder ends.
        std::fs::metadata(path).is_ok_and(|m| m.is_file() || is_pipe(&m))
    }
    fn read(&self, path: &str) -> std::io::Result<Vec<u8>> {
        if !self.exists(path) {
            return Err(std::io::Error::other("there is no such file"));
        }
        std::fs::read(path)
    }
}

#[cfg(unix)]
fn is_pipe(m: &std::fs::Metadata) -> bool {
    std::os::unix::fs::FileTypeExt::is_fifo(&m.file_type())
}
#[cfg(not(unix))]
fn is_pipe(_: &std::fs::Metadata) -> bool {
    false
}

fn tree_of(path: &str, bytes: Vec<u8>) -> Answer<StepTree> {
    crate::error::allow_for_bytes(bytes.len());
    StepTree::new(path, bytes, Some(Rc::new(OtherFiles))).map_err(failure)
}

/// What the reader asks for each body that it has read. `solids`: whoever asks takes only the solids.
fn with_surfaces<'a>(
    facets: &'a mut Facets,
    solids: bool,
    code: &'a str,
) -> impl FnMut(&Shape, &WorkSession) -> occt_step::Result<Shape> + 'a {
    move |read, ws| {
        let made = facets
            .of(read)
            .map_err(|e| StepError::raised(e.told("import")))?;
        facets.require(read, ws, !solids, code)?;
        Ok(made)
    }
}

impl OcctCtx {
    /// Every shape of a STEP file, as one. (`path` is only its name.)
    pub fn import_step(&mut self, path: &str, bytes: &[u8]) -> Result<usize> {
        called("import_step", || {
            let mut facets = Facets::default();
            let mut whole = with_surfaces(&mut facets, false, "");
            let shape =
                for_datum::import_step(path, bytes.to_vec(), &mut whole).map_err(failure)?;
            self.push(shape, FaceHist::Unknown)
        })
    }

    /// The solids of a STEP file, in the order of their centres (z, y, x). `E0448` when there is
    /// none, `E0466` when two cannot be told apart. `left_out`: the products with a surface beside
    /// the solids.
    pub fn import_assembly(
        &mut self,
        path: &str,
        bytes: &[u8],
        left_out: &mut Vec<String>,
    ) -> Result<Vec<usize>> {
        called("import_assembly", || {
            let mut facets = Facets::default();
            let mut solids = with_surfaces(&mut facets, true, "E0448: ");
            let (members, names) =
                for_datum::import_assembly(path, bytes.to_vec(), &mut solids).map_err(failure)?;
            left_out.extend(names);
            members
                .into_iter()
                .map(|m| self.push(m, FaceHist::Unknown))
                .collect()
        })
    }

    /// Every solid of a STEP file where it stands, in the order of the file: their handles, and the
    /// names on the way to each.
    pub fn inspect_step(
        &mut self,
        path: &str,
        out_handles: &mut Vec<usize>,
    ) -> Result<Vec<String>> {
        called("inspect_step", || {
            let mut facets = Facets::default();
            let tree = tree_of(path, read_file(path)?)?;
            let bodies = tree.bodies(&mut with_surfaces(&mut facets, false, ""));
            let mut names = Vec::new();
            for (body, name) in bodies.map_err(failure)? {
                work::tick();
                out_handles.push(self.push(body, FaceHist::Unknown)?);
                names.push(name);
            }
            Ok(names)
        })
    }
}

/// One product of a STEP file by its name. `reusable`: whether its bytes tell all of it, so that it
/// may be cached.
pub fn import_step_product(
    ctx: Pin<&mut OcctCtx>,
    path: &str,
    product: &str,
    snapshot: &[u8],
    reusable: &mut bool,
) -> Result<ImportResult> {
    let (mut bytes, mut lens) = (Vec::new(), Vec::new());
    import_step_product_with(
        ctx,
        path,
        product,
        snapshot,
        &[],
        reusable,
        &mut bytes,
        &mut lens,
    )
}

/// The same, and the bytes of the products `others` out of the same reading: how many each has,
/// `u64::MAX` for one that is not there or does not read back exactly.
///
/// `snapshot`: the bytes of the file, if the caller has them. They are what is read, and the hash is empty. Else the
/// file is read, and the hash is that of its bytes.
pub fn import_step_product_with(
    ctx: Pin<&mut OcctCtx>,
    path: &str,
    product: &str,
    snapshot: &[u8],
    others: &[String],
    reusable: &mut bool,
    other_bytes: &mut Vec<u8>,
    other_lens: &mut Vec<u64>,
) -> Result<ImportResult> {
    *reusable = false;
    called("import_step_product", || {
        let (bytes, hash) = if snapshot.is_empty() {
            let bytes = read_file(path)?;
            let hash = hash_of(&bytes);
            (bytes, hash)
        } else {
            (snapshot.to_vec(), String::new())
        };
        let tree = tree_of(path, bytes)?;
        let mut facets = Facets::default();
        let mut solids = with_surfaces(&mut facets, true, "");
        let found = tree.product(product, &mut solids).map_err(failure)?;
        // What is in another file changes without this one.
        let alone = !snapshot.is_empty() && tree.reader.files.is_empty();
        *reusable = alone && !carries_mesh(&found);
        for other in others {
            work::tick();
            // Whatever is wrong with it is told by its own import.
            let bytes = message("import_step_product", || {
                let shape = tree.product(other, &mut solids).map_err(failure)?;
                if !alone || carries_mesh(&shape) || !has_solid(&shape) {
                    fail!("not one to keep");
                }
                bytes_of(&shape, true)
            });
            other_lens.push(bytes.as_ref().map_or(u64::MAX, |b| b.len() as u64));
            other_bytes.extend(bytes.unwrap_or_default());
        }
        let handle = ctx.get_mut().push(found, FaceHist::Unknown)?;
        Ok(ImportResult { handle, hash })
    })
}

fn has_solid(s: &Shape) -> bool {
    Explorer::find(s, ShapeEnum::Solid).more()
}

/// The mesh of an STL file, as plane faces.
pub fn import_stl(ctx: Pin<&mut OcctCtx>, path: &str) -> Result<ImportResult> {
    called("import_stl", || {
        let bytes = read_file(path)?;
        let handle = ctx.get_mut().push(stl::read(&bytes)?, FaceHist::Unknown)?;
        Ok(ImportResult {
            handle,
            hash: hash_of(&bytes),
        })
    })
}
