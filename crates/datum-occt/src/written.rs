//! Every STEP and STL datum writes goes through here: it gets its name only when the file holds what
//! the shapes have.
//!
//! The kernel's STEP writer drops what it cannot write and reports success. What it has no word for
//! is handed to it as splines (`src/step_file.cpp`), and whatever else may go missing is found by
//! counting solids, shells, faces and their outlines in the file ([`datum_core::step_count`]). A
//! mesh must cover every face (`src/meshed.cpp`), and all its triangles must be in the file: the
//! kernel does not look whether the last of them got there, on a full disk say.

use std::path::Path;
use std::pin::Pin;

use datum_core::geom::{GeometryError, GeometryResult};
use datum_core::step_count::{contents, Contents};

use crate::{err, ffi, write_atomically, OcctBackend};

/// `e`, which kept a file from being written: with the code of that, unless what went wrong has one
/// of its own.
pub fn not_written(mut e: GeometryError) -> GeometryError {
    e.code.get_or_insert_with(|| "E0518".into());
    e
}

fn read_again(staged: &Path) -> GeometryResult<Vec<u8>> {
    std::fs::read(staged)
        .map_err(|e| GeometryError::new(format!("could not read the written file again: {e}")))
}

/// The triangles the ASCII STL `text` holds whole.
fn triangles_in(text: &[u8]) -> usize {
    let lines = text.split(|b| *b == b'\n');
    lines.filter(|l| l.trim_ascii() == b"endfacet").count()
}

impl OcctBackend {
    /// Lets `write` make a STEP of the shapes `handles` under another name, and gives it the name
    /// `path` when it holds all of them. On an error there is no file, and one that was there before
    /// is unchanged.
    pub(crate) fn write_whole_step(
        &mut self,
        handles: &[usize],
        path: &Path,
        write: impl FnOnce(Pin<&mut ffi::OcctCtx>, &Path) -> GeometryResult<()>,
    ) -> GeometryResult<()> {
        let written = self.step_contents(handles).and_then(|has| {
            write_atomically(path, |staged| {
                write(self.ctx.pin_mut(), staged)?;
                let holds = contents(&read_again(staged)?)
                    .map_err(|e| GeometryError::new(e.to_string()))?;
                has.all_in(holds).map_err(GeometryError::new)
            })
        });
        written.map_err(not_written)
    }

    /// The same for an STL, whose triangles `write` counts.
    pub(crate) fn write_whole_stl(
        &mut self,
        path: &Path,
        write: impl FnOnce(Pin<&mut ffi::OcctCtx>, &Path) -> GeometryResult<usize>,
    ) -> GeometryResult<usize> {
        let written = write_atomically(path, |staged| {
            let triangles = write(self.ctx.pin_mut(), staged)?;
            let held = triangles_in(&read_again(staged)?);
            if held != triangles {
                return Err(GeometryError::new(format!(
                    "the file would hold {held} of {triangles} triangles"
                )));
            }
            Ok(triangles)
        });
        written.map_err(not_written)
    }

    /// What a STEP file of the shapes `handles` has to hold.
    fn step_contents(&self, handles: &[usize]) -> GeometryResult<Contents> {
        let mut all = Contents::default();
        for &h in handles {
            let counts = self.ctx.step_contents(h).map_err(err)?;
            let [solids, shells, faces, outlines] = counts[..] else {
                return Err(GeometryError::new("a shape was not counted"));
            };
            all.add(Contents {
                solids,
                shells,
                faces,
                outlines,
            });
        }
        Ok(all)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::geom::GeometryBackend;

    // Value: protects=a STEP that lacks a body, a hole or a face of what it was written from gets no name, whatever the reason, and what stood there stays; fails_when=the count is left out, or made of the wrong shapes; why_new=the kernel reports a file it left things out of as written; seam=`write_whole_step`'s writer, here one that writes something else; no_claim=which shapes the kernel cannot write.
    #[test]
    fn a_step_that_lacks_something_is_not_written() {
        let dir = tempfile::tempdir().expect("a directory");
        let path = dir.path().join("part.step");
        let mut b = OcctBackend::new();
        let block = b.box3(20.0, 20.0, 10.0).expect("block");
        let drill = b.cylinder(5.0, 30.0).expect("drill");
        let drill = b.translate(drill, 10.0, 10.0, -10.0).expect("place it");
        let drilled = b.cut(block, drill).expect("drill");
        let beside = b.translate(drilled, 50.0, 0.0, 0.0).expect("a second");
        let two = b.compound(&[drilled, beside]).expect("both");
        for (has, wrote, missing) in [
            (drilled, block, "6 of 7 faces, 6 of 9 outlines"),
            (two, drilled, "1 of 2 solids"),
            (block, drill, "3 of 6 faces"),
            (drilled, two, "2 of 1 solids"),
        ] {
            std::fs::write(&path, "before").expect("write");
            let e = b
                .write_whole_step(&[has.0], &path, |ctx, staged| {
                    ctx.write_step(wrote.0, crate::path_str(staged)?)
                        .map_err(err)
                })
                .expect_err(missing);
            assert_eq!(e.code.as_deref(), Some("E0518"), "{e:?}");
            assert!(e.message.contains(missing), "{e:?}");
            assert_eq!(std::fs::read_to_string(&path).expect("read"), "before");
        }
        b.write_step(two, &path).expect("the whole of it");
    }

    // Value: protects=an STL that breaks off gets no name; fails_when=the triangles in the file are not counted; why_new=the kernel's writer does not look at the last write; seam=`write_whole_stl`'s writer, here one that cuts the file short; no_claim=where the triangles are.
    #[test]
    fn an_stl_that_breaks_off_is_not_written() {
        let dir = tempfile::tempdir().expect("a directory");
        let path = dir.path().join("part.stl");
        let mut b = OcctBackend::new();
        let ball = b.sphere(20.0).expect("ball");
        let whole = b.write_stl(ball, &path, 0.1).expect("write");
        let bytes = std::fs::metadata(&path).expect("the file").len();
        std::fs::write(&path, "before").expect("write");
        for left in [bytes - 30, bytes / 2, 0] {
            let e = b
                .write_whole_stl(&path, |ctx, staged| {
                    let n = ctx.write_stl(ball.0, crate::path_str(staged)?, 0.1);
                    let file = std::fs::File::options().write(true).open(staged);
                    file.and_then(|f| f.set_len(left)).expect("cut it short");
                    n.map_err(err)
                })
                .expect_err("the file is cut short");
            assert_eq!(e.code.as_deref(), Some("E0518"), "{e:?}");
            assert!(
                e.message.contains(&format!("of {whole} triangles")),
                "{e:?}"
            );
            assert_eq!(std::fs::read_to_string(&path).expect("read"), "before");
        }
    }
}
