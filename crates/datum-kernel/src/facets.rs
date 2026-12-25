//! Surfaces for bodies that a STEP file holds as triangles only.

use occt_step::for_datum::products_of;
use occt_step::step_control::WorkSession;
use occt_step::StepError;
use occt_topo::brep::tool;
use occt_topo::{Explorer, Face, Shape, ShapeEnum};

use crate::error::{fail, Answer};

/// Gives what one file holds its surfaces. The copies of a body stay copies of one body.
#[derive(Default)]
pub(crate) struct Facets {
    lost: Vec<Lost>,
}

/// A body, as it was read, of which nothing is left, or a solid that is none any more, and why.
struct Lost {
    body: Shape,
    why: &'static str,
    gone: bool,
}

fn lacks_surface(face: &Shape) -> bool {
    !tool::is_geometric_face(&Face::from_shape_unchecked(face.clone()))
}

impl Facets {
    /// `read` with plane faces in the place of every face that has triangles and no surface.
    pub(crate) fn of(&mut self, read: &Shape) -> Answer<Shape> {
        if read.is_null() || !Explorer::find(read, ShapeEnum::Face).any(|f| lacks_surface(&f)) {
            return Ok(read.clone());
        }
        fail!(whole "bodies of triangles in a STEP file are not yet read by the Rust kernel")
    }

    /// An error where a body in `read` is among those that were lost: with `gone`, only where nothing is left of it.
    /// It starts with `code` and names the product.
    pub(crate) fn require(
        &self,
        read: &Shape,
        ws: &WorkSession,
        gone: bool,
        code: &str,
    ) -> occt_step::Result<()> {
        for lost in self.lost.iter().filter(|lost| lost.gone || !gone) {
            if Explorer::find(read, lost.body.shape_type()).any(|s| s.is_partner(&lost.body)) {
                let of = products_of(std::slice::from_ref(&lost.body), ws).concat();
                let is = if lost.gone {
                    "is nothing"
                } else {
                    "is no solid"
                };
                return Err(StepError::raised(format!(
                    "{code}the body of {of} {is}: {}",
                    lost.why
                )));
            }
        }
        Ok(())
    }
}
