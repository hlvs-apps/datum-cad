//! The build script's step that writes the viewer's files: interrupted anywhere, it must not
//! leave a state that the next build takes for a finished one.

#[path = "../build_once.rs"]
mod build_once;

use std::path::{Path, PathBuf};

use build_once::make_once;

struct Step {
    _dir: tempfile::TempDir,
    folder: PathBuf,
}

impl Step {
    fn new() -> Self {
        let dir = tempfile::tempdir_in(env!("CARGO_TARGET_TMPDIR")).unwrap();
        Step {
            folder: dir.path().join("viewer"),
            _dir: dir,
        }
    }

    /// Whether the files were written again.
    fn run(&self, source: &str) -> bool {
        let mut ran = false;
        make_once(&self.folder, source, |folder| {
            ran = true;
            write(folder, source);
            Ok(())
        })
        .unwrap();
        assert_eq!(self.read("view.js"), source, "the files fit the source");
        assert_eq!(self.read("snippets/a.js"), "a");
        ran
    }

    fn read(&self, name: &str) -> String {
        std::fs::read_to_string(self.folder.join(name)).unwrap()
    }
}

fn write(folder: &Path, source: &str) {
    std::fs::create_dir_all(folder.join("snippets")).unwrap();
    std::fs::write(folder.join("view.js"), source).unwrap();
    std::fs::write(folder.join("snippets/a.js"), "a").unwrap();
}

#[test]
fn the_files_are_made_once_per_source() {
    let step = Step::new();
    assert!(step.run("one"));
    assert!(!step.run("one"));
    assert!(step.run("two"));
    // What the next step adds to the folder does not count.
    std::fs::write(step.folder.join("index.html"), "page").unwrap();
    assert!(!step.run("two"));
}

/// Edit, build, Ctrl+C in the middle, take the edit back, build.
#[test]
fn a_step_that_was_interrupted_is_repeated_also_for_the_source_before() {
    let step = Step::new();
    step.run("one");
    let cut = make_once(&step.folder, "two", |folder| {
        // The old files are gone, not all new ones are there.
        assert!(!folder.exists());
        std::fs::create_dir(folder).unwrap();
        std::fs::write(folder.join("view.js"), "tw").unwrap();
        Err("interrupted".into())
    });
    assert_eq!(cut.unwrap_err(), "interrupted");
    assert!(step.run("one"));
    assert!(!step.run("one"));
}

#[test]
fn a_file_that_is_missing_or_cut_short_is_made_again() {
    let step = Step::new();
    step.run("one");
    std::fs::remove_file(step.folder.join("snippets/a.js")).unwrap();
    assert!(step.run("one"));
    std::fs::write(step.folder.join("view.js"), "o").unwrap();
    assert!(step.run("one"));
    std::fs::remove_dir_all(&step.folder).unwrap();
    assert!(step.run("one"));
}
