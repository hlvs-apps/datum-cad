//! The shape list of a design, which knows which list it is.

use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicU64, Ordering};

use crate::ir::Shape;

/// A design's shapes, indexed by [`ShapeId`](crate::ir::ShapeId): a `Vec<Shape>` with an
/// [`identity`](Self::identity).
///
/// A `ShapeId` is a place in ONE list. The checks lower many small designs beside the one they
/// are about (a spring, a seal, a copy with a part changed), so whoever keeps a `ShapeId` for
/// later has to know which list it was for.
#[derive(Clone, Default)]
pub struct Shapes {
    list: Vec<Shape>,
    identity: ShapesId,
}

/// The identity of a [`Shapes`]: two lists with the same one hold the same shapes. A copy keeps
/// it, and every mutable access gives a new one. Lists built apart never share it, equal or not.
/// Only good for comparing within a process; never part of a result.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct ShapesId(u64);

impl ShapesId {
    fn fresh() -> Self {
        // 0 is the empty list's.
        static NEXT: AtomicU64 = AtomicU64::new(1);
        ShapesId(NEXT.fetch_add(1, Ordering::Relaxed))
    }
}

impl Shapes {
    pub fn identity(&self) -> ShapesId {
        self.identity
    }
}

impl Deref for Shapes {
    type Target = Vec<Shape>;

    fn deref(&self) -> &Vec<Shape> {
        &self.list
    }
}

impl DerefMut for Shapes {
    fn deref_mut(&mut self) -> &mut Vec<Shape> {
        self.identity = ShapesId::fresh();
        &mut self.list
    }
}

impl<'a> IntoIterator for &'a Shapes {
    type Item = &'a Shape;
    type IntoIter = std::slice::Iter<'a, Shape>;

    fn into_iter(self) -> Self::IntoIter {
        self.list.iter()
    }
}

impl<'a> IntoIterator for &'a mut Shapes {
    type Item = &'a mut Shape;
    type IntoIter = std::slice::IterMut<'a, Shape>;

    fn into_iter(self) -> Self::IntoIter {
        self.iter_mut()
    }
}

/// By the shapes alone.
impl PartialEq for Shapes {
    fn eq(&self, other: &Self) -> bool {
        self.list == other.list
    }
}

/// As the plain list: the golden dumps of a design must not name the identity.
impl std::fmt::Debug for Shapes {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.list.fmt(f)
    }
}

#[cfg(test)]
mod tests {
    use crate::ir::{Design, ShapeKind};
    use crate::span::Span;

    // Value: protects=no changed list passes as the one it was copied from, which is what keeps
    // a record of one design from being read as another's; fails_when=a way to change the list
    // keeps the identity; why_new=new; seam=none; no_claim=none
    #[test]
    fn a_copy_is_the_same_list_until_one_of_them_changes() {
        let mut a = Design::default();
        let id = a.add_shape(ShapeKind::Stitch, Span::new(0, 0), Vec::new());
        let b = a.clone();
        assert_eq!(a.shapes.identity(), b.shapes.identity());
        let changes: [fn(&mut Design); 4] = [
            |d| d.shapes[0].kind = ShapeKind::Fuse,
            |d| d.shapes.iter_mut().for_each(|s| s.kind = ShapeKind::Fuse),
            |d| (&mut d.shapes).into_iter().for_each(|s| s.inputs.clear()),
            |d| drop(d.shapes.pop()),
        ];
        for change in changes {
            let mut c = a.clone();
            change(&mut c);
            assert_ne!(a.shapes.identity(), c.shapes.identity());
        }
        a.add_shape(ShapeKind::Fuse, Span::new(0, 0), vec![id]);
        assert_ne!(a.shapes.identity(), b.shapes.identity());
    }
}
