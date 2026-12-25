//! The display mesh of a body, made face by face.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use super::{BodyRaw, FacePartRaw, OcctCtx, OwnFrameRaw};
use crate::context::UniquePtr;
use crate::error::{not_yet, Result};

/// A body in its own frame on the way to its display mesh. It is only read once it is made, by several
/// threads: a private copy of the shape with its edges cut into lines, its faces and edges by number, and how
/// the keys of faces are digested (`Digests::face_key` of the context).
#[derive(Debug)]
pub struct DisplayModel {}

/// Where shape `h` stands, and how large it is.
pub fn own_frame(ctx: &OcctCtx, h: usize) -> Result<OwnFrameRaw> {
    not_yet("own_frame")
}

/// By face of shape `h`, the box of the face in its own frame turned by `rot` (row-major): six numbers.
pub fn turned_face_boxes(ctx: &OcctCtx, h: usize, rot: &[f64; 9]) -> Result<Vec<f64>> {
    not_yet("turned_face_boxes")
}

/// The body of shape `h` with its edges cut into lines, `deflection` (mm) from the curves at most.
pub fn new_display_model(
    ctx: &OcctCtx,
    h: usize,
    deflection: f64,
) -> Result<UniquePtr<DisplayModel>> {
    not_yet("new_display_model")
}

/// 32 bytes for each face: two faces with the same key have the same part.
pub fn face_keys(m: &DisplayModel) -> Result<Vec<u8>> {
    not_yet("face_keys")
}

/// The mesh and the facts of face `k`.
pub fn face_part(m: &DisplayModel, k: u32) -> Result<FacePartRaw> {
    not_yet("face_part")
}

/// The edges of the body, and where its faces are anchored.
pub fn display_body(m: &DisplayModel) -> Result<BodyRaw> {
    not_yet("display_body")
}
