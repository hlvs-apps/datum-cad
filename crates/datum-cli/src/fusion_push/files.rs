//! The files of an export, all of them read before the push asks Fusion for anything, and none of them
//! after that. A push takes minutes, and the next export goes into the same folder: what was checked is
//! what runs, and a document is stamped with what it was built from.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use super::{documents, header_files, run_order, shared, PushError};

#[derive(Default)]
pub(super) struct Files {
    texts: RefCell<BTreeMap<PathBuf, Rc<str>>>,
}

impl Files {
    /// The text of `file`, as it was when it was asked for first.
    pub fn text(&self, file: &Path) -> Result<Rc<str>, PushError> {
        if let Some(text) = self.texts.borrow().get(file) {
            return Ok(text.clone());
        }
        let text = std::fs::read_to_string(file)
            .map_err(|e| PushError(format!("cannot read `{}`: {e}", file.display())))?;
        Ok(self.put(file.to_path_buf(), text))
    }

    /// Keep the `text` of `file`, a script that the push makes itself.
    pub fn put(&self, file: PathBuf, text: String) -> Rc<str> {
        let text: Rc<str> = text.into();
        self.texts.borrow_mut().insert(file, text.clone());
        text
    }

    /// Read the files `listed`: one that cannot be read is an error at once.
    pub fn read<'a>(&self, listed: impl IntoIterator<Item = &'a PathBuf>) -> Result<(), PushError> {
        let mut listed = listed.into_iter();
        listed.try_for_each(|file| self.text(file).map(drop))
    }

    /// Read every file of the export with the main script `script`. If the next export is written there
    /// meanwhile, some files are of one and some of the other: that is an error.
    pub fn read_export(&self, script: &Path) -> Result<(), PushError> {
        self.read_all(script)?;
        for (file, text) in self.texts.borrow().iter() {
            let now = std::fs::read_to_string(file);
            if now.map_or(true, |now| now != **text) {
                return Err(PushError(format!(
                    "the export was written anew while it was read; push again (`{}` is not what it \
                     was)",
                    file.display()
                )));
            }
        }
        Ok(())
    }

    /// (What tells which files a script lists reads them, too.)
    fn read_all(&self, script: &Path) -> Result<(), PushError> {
        let Some((_, parts, ..)) = documents(self, script)? else {
            return run_order(self, script).map(drop);
        };
        for (_, main) in &parts {
            run_order(self, main)?;
        }
        shared(self, script)?;
        for tag in ["UPDATE ", "EDIT ", "RESUME ", "PARAMETERS-UPDATE"] {
            header_files(self, script, tag)?;
        }
        Ok(())
    }
}
