//! STEP files, written.
//!
//! Writing only reads the context. So these take `&self`, where the C++ bridge takes a `Pin<&mut OcctCtx>`.
//!
//! The kernel makes the text of a file (`occt_step::for_datum`): copies of a body as one product at several places,
//! splines for the curves that the format has no word for, the names, the colours, and a header without the time. It
//! says no where anything could not be written.

use occt_step::for_datum::{self, AssemblyItem};
use occt_step::StepError;

use crate::context::OcctCtx;
use crate::error::{called, fail, Answer, Failure, Result};

/// An error of the reader or the writer. What these say about a file is said as it is, with the code that may stand
/// in front of it.
pub(crate) fn failure(e: StepError) -> Failure {
    match e {
        StepError::Raised(text) | StepError::File(text) | StepError::Limit(text) => {
            Failure::Whole(text)
        }
        e => e.into(),
    }
}

/// The name of a file without its folder.
fn base_name(path: &str) -> &str {
    path.rsplit(['/', '\\']).next().unwrap_or(path)
}

fn save(path: &str, text: &[u8]) -> Answer<()> {
    if let Err(e) = std::fs::write(path, text) {
        fail!(whole "STEP write failed: {e}");
    }
    Ok(())
}

impl OcctCtx {
    /// Writes a STEP file of `h`.
    pub fn write_step(&self, h: usize, path: &str) -> Result<()> {
        called("write_step", || {
            let text = for_datum::write_step(self.shape(h)?, base_name(path)).map_err(failure)?;
            save(path, &text)
        })
    }

    /// Writes compound `h` as a tree of named products: how many members each has, in the order of
    /// the tree, and the names, one on a line.
    pub fn write_step_named(
        &self,
        h: usize,
        counts: &[u32],
        names: &str,
        path: &str,
    ) -> Result<()> {
        called("write_step_named", || {
            let names: Vec<String> = names.split('\n').map(String::from).collect();
            let shape = self.shape(h)?;
            let text = for_datum::write_step_named(shape, counts, &names, base_name(path));
            save(path, &text.map_err(failure)?)
        })
    }

    /// Writes one product for each handle, named and coloured, in one assembly.
    pub fn write_step_assembly(
        &self,
        handles: &[usize],
        names: &str,
        rgb: &[f64],
        top_name: &str,
        path: &str,
    ) -> Result<()> {
        called("write_step_assembly", || {
            if rgb.len() != 3 * handles.len() {
                fail!(whole "assembly STEP: one RGB triple per member is required");
            }
            let names: Vec<&str> = names.split('\n').collect();
            if !handles.is_empty() && names.len() != handles.len() {
                fail!(whole "assembly STEP: one name per member is required");
            }
            let items = handles.iter().zip(names).zip(rgb.as_chunks::<3>().0);
            let items = items.map(|((&h, name), rgb)| {
                Ok(AssemblyItem {
                    shape: self.shape(h)?.clone(),
                    name: name.to_string(),
                    rgb: *rgb,
                })
            });
            let items = items.collect::<Answer<Vec<_>>>()?;
            let text = for_datum::write_step_assembly(&items, top_name).map_err(failure)?;
            save(path, &text)
        })
    }

    /// What a STEP file of `h` has to hold: solids, shells, faces, outlines of faces.
    pub fn step_contents(&self, h: usize) -> Result<Vec<u64>> {
        called("step_contents", || {
            Ok(for_datum::step_contents(self.shape(h)?).to_vec())
        })
    }
}
