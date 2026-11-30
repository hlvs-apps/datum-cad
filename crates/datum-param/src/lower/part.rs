//! [`lower_part`]: one part's shape tree as the bodies and features of a component, in
//! the part's own modeling frame (the frame `datum export` writes the part's STEP in).

use datum_core::diag::Diagnostic;
use datum_core::geom::GeometryBackend;
use datum_core::ir::ShapeId;

use super::cx::{internal, LowerCx};
use crate::model::ComponentId;

/// Fill the (already created, empty) component `component` with the part rooted at
/// `root`.
pub fn lower_part<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    component: ComponentId,
    root: ShapeId,
) -> Result<(), Vec<Diagnostic>> {
    let name = cx
        .builder
        .model()
        .component(component)
        .map(|c| c.name.clone())
        .ok_or_else(|| {
            vec![internal(
                format!("no component #{} to lower the part into", component.0),
                datum_core::span::Span::new(0, 0),
            )]
        })?;
    cx.freeze(component, root, &name)?;
    Ok(())
}
