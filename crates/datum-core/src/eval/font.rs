//! The fonts a module binds with `import_font`.

use super::Evaluator;
use crate::ast::ImportFontDecl;
use crate::diag::Diagnostic;

impl Evaluator<'_> {
    /// Bind the font the module loader read. A program that did not come through the loader has
    /// none (`E0544`): the evaluator reads no file.
    pub(super) fn seed_font(&mut self, d: &ImportFontDecl) {
        match &d.font {
            Some(font) => {
                self.fonts.insert(d.name.node.clone(), font.clone());
            }
            None => self.diagnostics.push(
                Diagnostic::error(
                    format!(
                        "cannot use the font `{}`: it is read when a design file or folder is \
                         loaded, and this source came without one",
                        d.path.node
                    ),
                    d.path.span,
                )
                .with_code("E0544"),
            ),
        }
    }
}
