//! Every STEP and STL datum writes goes through here: it gets its name only when the file holds what
//! the shapes have.
//!
//! The kernel's STEP writer drops what it cannot write and reports success. What it has no word for
//! is handed to it as splines (`src/step_file.cpp`), and whatever else may go missing is found by
//! counting solids, shells, faces and their outlines in the file ([`datum_core::step_count`]). A
//! mesh must cover every face (`src/meshed.cpp`), and all its triangles must be in the file: the
//! kernel does not look whether the last of them got there, on a full disk say.

use std::fs::File;
use std::io::{BufRead, BufReader, Error};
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

fn unread(e: Error) -> GeometryError {
    GeometryError::new(format!("could not read the written file again: {e}"))
}

fn read_again(staged: &Path) -> GeometryResult<BufReader<File>> {
    File::open(staged).map(BufReader::new).map_err(unread)
}

/// The triangles the ASCII STL `file` holds, which has to end as one does.
fn triangles_in(mut file: impl BufRead) -> GeometryResult<usize> {
    let (mut triangles, mut ended) = (0, false);
    let mut line = Vec::new();
    while file.read_until(b'\n', &mut line).map_err(unread)? > 0 {
        match line.trim_ascii() {
            b"" => {}
            b"endfacet" => (triangles, ended) = (triangles + 1, false),
            text => ended = text == b"endsolid" || text.starts_with(b"endsolid "),
        }
        line.clear();
    }
    if !ended {
        return Err(GeometryError::new(format!(
            "the file would break off after {triangles} triangles"
        )));
    }
    Ok(triangles)
}

impl OcctBackend {
    /// Lets `write` make a STEP of the shapes `handles` under another name, and gives it the name
    /// `path` when it holds all of them. On an error there is no file, and one that was there before
    /// is unchanged. `names`: of the shapes, for the error, where there are several.
    pub(crate) fn write_whole_step(
        &mut self,
        handles: &[usize],
        names: &[String],
        path: &Path,
        write: impl FnOnce(Pin<&mut ffi::OcctCtx>, &Path) -> GeometryResult<()>,
    ) -> GeometryResult<()> {
        let written = self.step_contents(handles, names).and_then(|has| {
            write_atomically(path, |staged| {
                write(self.ctx.pin_mut(), staged)?;
                let holds =
                    contents(read_again(staged)?).map_err(|e| GeometryError::new(e.to_string()))?;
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
            let held = triangles_in(read_again(staged)?)?;
            if held != triangles {
                return Err(GeometryError::new(format!(
                    "the file would hold {held} of {triangles} triangles"
                )));
            }
            Ok(triangles)
        });
        written.map_err(not_written)
    }

    /// What a STEP file of the shapes `handles` has to hold. One without a face is an error, also
    /// beside others: nothing of it would be in the file.
    fn step_contents(&self, handles: &[usize], names: &[String]) -> GeometryResult<Contents> {
        let mut all = Contents::default();
        for (k, &h) in handles.iter().enumerate() {
            let counts = self.ctx.step_contents(h).map_err(err)?;
            let [solids, shells, faces, outlines] = counts[..] else {
                return Err(GeometryError::new("a shape was not counted"));
            };
            let one = Contents {
                solids,
                shells,
                faces,
                outlines,
            };
            one.not_empty().map_err(|why| {
                // (`<part>\t<instance>` names both.)
                let name = names.get(k).and_then(|n| n.split('\t').next());
                let name = name.map(|n| format!("`{n}`: ")).unwrap_or_default();
                GeometryError::new(name + &why)
            })?;
            all.add(one);
        }
        Ok(all)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::geom::{AssemblyStepItem, GeometryBackend};
    use datum_core::step_names::NamedNode;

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
                .write_whole_step(&[has.0], &[], &path, |ctx, staged| {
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

    // Value: protects=a part without a face is an error that names it, also beside others whose faces are all in the file; fails_when=only the sum over all parts is looked at; why_new=a machine with such a part was reported OK; seam=none; no_claim=how such a shape comes about (an import of one is refused).
    #[test]
    fn a_part_without_a_face_is_named() {
        let dir = tempfile::tempdir().expect("a directory");
        let path = dir.path().join("machine.step");
        let mut b = OcctBackend::new();
        let plate = b.box3(20.0, 20.0, 10.0).expect("plate");
        let beside = b.translate(plate, 50.0, 0.0, 0.0).expect("beside");
        let nothing = b.intersect(plate, beside).expect("what they share");
        let item = |handle, name: &str| AssemblyStepItem {
            handle,
            name: name.into(),
            rgb: [0.5; 3],
        };
        let items = [item(plate, "plate\tplate"), item(nothing, "lid\tlid 1")];
        let both = b.compound(&[plate, nothing]).expect("both");
        let node = |name: &str, children| NamedNode {
            name: name.into(),
            children,
        };
        let leaves = vec![node("plate", Vec::new()), node("lid", Vec::new())];
        for written in [
            b.write_step_assembly(&items, "machine", &path),
            b.write_step_named(both, &node("machine", leaves), &path),
        ] {
            let e = written.expect_err("the lid has no face");
            assert_eq!(e.code.as_deref(), Some("E0518"), "{e:?}");
            assert!(e.message.contains("`lid`"), "{e:?}");
            assert!(!path.exists());
        }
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
        // Within the last triangle, after it, in the middle, and at the start.
        let end = "endsolid\n".len() as u64;
        for left in [bytes - 30, bytes - end, bytes - 3, bytes / 2, 0] {
            let e = b
                .write_whole_stl(&path, |ctx, staged| {
                    let n = ctx.write_stl(ball.0, crate::path_str(staged)?, 0.1);
                    let file = std::fs::File::options().write(true).open(staged);
                    file.and_then(|f| f.set_len(left)).expect("cut it short");
                    n.map_err(err)
                })
                .expect_err("the file is cut short");
            assert_eq!(e.code.as_deref(), Some("E0518"), "{e:?}");
            assert!(e.message.contains("would break off"), "{whole}: {e:?}");
            assert_eq!(std::fs::read_to_string(&path).expect("read"), "before");
        }
    }
}
