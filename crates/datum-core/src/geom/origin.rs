//! FACE ORIGINS: which construction node made each face of a built shape.
//!
//! A click in the viewer must name ONE boolean piece of a part (the bore, not the plate it
//! was cut from). The kernel knows, per operation, which result face came from which
//! operand face; this module is the vocabulary that knowledge leaves the geometry layer in.
//!
//! An origin is a PATH through the IR's construction tree, from the shape that was lowered
//! down to the node whose surface the face lies on:
//!
//! ```text
//! cut ── plate                      face on the bore wall:
//!  └──── bore_hole (cylinder)       path = [cut, bore_hole], exact = true
//! ```
//!
//! Paths are relative to the lowered root, so the same table is right for every instance of
//! a shape that the memo, the geometry cache or a lowering fork hands out.

use crate::ir::ShapeId;

/// One node on the way from the lowered root to the node that made a face.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct OriginStep {
    /// The construction node.
    pub shape: ShapeId,
    /// Which copy of this node the face belongs to, when the step ABOVE repeats its input
    /// (a linear / circular pattern, a mirror that keeps its original): 0-based, in the
    /// pattern's own order. `None` where nothing repeats.
    pub copy: Option<u32>,
}

/// Where one face of a lowered shape comes from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FaceOrigin {
    /// Root first, the node that made the face's surface last. Never empty.
    pub path: Vec<OriginStep>,
    /// `true`: the kernel's own history names this node. `false`: an operation without
    /// face history stands between (an imported STEP body, a rebuilt thread), so the path
    /// stops at THAT operation's node. Shown as "approximate", never hidden.
    pub exact: bool,
}

impl FaceOrigin {
    /// A face known only to be part of `shape`.
    pub fn approximate(shape: ShapeId) -> Self {
        FaceOrigin {
            path: vec![OriginStep { shape, copy: None }],
            exact: false,
        }
    }

    /// The node that made the face (`None` only for a malformed, empty path).
    pub fn node(&self) -> Option<ShapeId> {
        self.path.last().map(|s| s.shape)
    }
}
