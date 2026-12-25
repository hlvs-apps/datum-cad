//! The boundary representation itself: exact bytes, descriptions, validity, what shapes share.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use std::sync::Arc;

use occt_check::Analyzer;
use occt_topo::brep::tool;
use occt_topo::topods::Iterator as Children;
use occt_topo::{Explorer, Face, Shape, ShapeEnum};

use crate::batch::side_by_side;
use crate::context::OcctCtx;
use crate::error::{called, fail, not_yet, Answer, Result};

/// Whether `s` is a valid shape (`BRepCheck_Analyzer`).
pub(crate) fn is_valid(s: &Shape) -> Answer<bool> {
    Ok(Analyzer::new(s, true)?.is_valid_shape()?)
}

/// The identities of `s` and of all below it, each once, in ascending order. (They are addresses: good
/// for asking whether two shapes share something, and for nothing that shows in a result.)
pub(crate) fn tshapes_of(s: &Shape) -> Vec<usize> {
    let mut seen = std::collections::BTreeSet::new();
    let mut todo = vec![s.clone()];
    while let Some(s) = todo.pop() {
        if let Some(t) = s.tshape() {
            if seen.insert(Arc::as_ptr(t).addr()) {
                todo.extend(Children::new(&s, false, false));
            }
        }
    }
    seen.into_iter().collect()
}

/// Whether two ascending lists have something in common.
fn meet(a: &[usize], b: &[usize]) -> bool {
    let (mut a, mut b) = (a.iter().peekable(), b.iter().peekable());
    while let (Some(x), Some(y)) = (a.peek(), b.peek()) {
        match x.cmp(y) {
            std::cmp::Ordering::Less => drop(a.next()),
            std::cmp::Ordering::Greater => drop(b.next()),
            std::cmp::Ordering::Equal => return true,
        }
    }
    false
}

/// Whether a face of `s` has triangles or an edge a polygon. The boxes of a shape are those of its
/// triangles, if it has any, and its exact bytes leave them out.
pub(crate) fn carries_mesh(s: &Shape) -> bool {
    let meshed = |f: Shape| {
        !tool::triangulations(&Face::from_shape_unchecked(f))
            .0
            .is_empty()
    };
    let drawn = |e: Shape| {
        let on = e.tshape().and_then(|e| e.edge_data());
        on.is_some_and(|e| {
            e.curves.iter().any(|c| {
                c.is_polygon3d() || c.is_polygon_on_surface() || c.is_polygon_on_triangulation()
            })
        })
    };
    Explorer::find(s, ShapeEnum::Face).any(meshed) || Explorer::find(s, ShapeEnum::Edge).any(drawn)
}

impl OcctCtx {
    pub fn brep_check_valid(&mut self, h: usize) -> Result<bool> {
        called("brep_check_valid", || is_valid(self.shape(h)?))
    }

    /// Whether `h` holds triangles or polygons, which its exact bytes leave out.
    pub fn has_mesh(&self, h: usize) -> Result<bool> {
        called("has_mesh", || Ok(carries_mesh(self.at(h)?)))
    }

    /// By pair, 1 when its two shapes share a part, or one of them cannot be read, else 0.
    pub fn pairs_share(
        &self,
        a: &[usize],
        b: &[usize],
        threads: usize,
        shared: &mut Vec<u8>,
    ) -> Result<()> {
        called("pairs_share", || {
            if a.len() != b.len() {
                fail!("the pair lists differ in length");
            }
            let mut all = [a, b].concat();
            all.sort_unstable();
            all.dedup();
            let costs: Vec<usize> = all.iter().map(|&h| self.cost(&[h])).collect();
            let parts = side_by_side(&costs, threads, |k| self.at(all[k]).ok().map(tshapes_of));
            let of = |h: &usize| all.binary_search(h).ok().and_then(|k| parts[k].as_ref());
            shared.extend(a.iter().zip(b).map(|(a, b)| match (of(a), of(b)) {
                (Some(x), Some(y)) => u8::from(a == b || meet(x, y)),
                _ => 1,
            }));
            Ok(())
        })
    }

    /// The exact bytes of `h`, without triangles. They may not read back exactly.
    pub fn brep_write(&self, h: usize) -> Result<Vec<u8>> {
        not_yet("brep_write")
    }

    /// The same. An error unless they read back to a shape with the same bytes.
    pub fn brep_bytes(&self, h: usize) -> Result<Vec<u8>> {
        not_yet("brep_bytes")
    }

    /// Pushes the shape of such bytes. With `check`, an error unless it has the same bytes again.
    pub fn brep_load(&mut self, bytes: &[u8], check: bool) -> Result<usize> {
        not_yet("brep_load")
    }

    /// The bytes of every shape where it stands, one after the other, and how many each has: 0 for
    /// one without a face or with triangles, and with `checked` for one that does not read back
    /// exactly.
    pub fn shape_contents(
        &self,
        hs: &[usize],
        checked: bool,
        threads: usize,
        bytes: &mut Vec<u8>,
        lens: &mut Vec<u64>,
    ) -> Result<()> {
        not_yet("shape_contents")
    }

    /// By shape, the digest of its bytes without its place (32 bytes), its place (row-major 3x4),
    /// and 1; or zeros when it has no key.
    pub fn mesh_keys(
        &self,
        hs: &[usize],
        checked: bool,
        threads: usize,
        digests: &mut Vec<u8>,
        poses: &mut Vec<f64>,
        ok: &mut Vec<u8>,
    ) -> Result<()> {
        not_yet("mesh_keys")
    }

    /// The faces, edges and curves of `h` as numbers. (`brep.rs` of `datum-occt` reads them.)
    /// `E0511` for a kind of surface or curve that has no description.
    pub fn describe_brep(&mut self, h: usize) -> Result<Vec<f64>> {
        not_yet("describe_brep")
    }

    /// Pushes the shape of such a description.
    pub fn brep_rebuild(&mut self, data: &[f64]) -> Result<usize> {
        not_yet("brep_rebuild")
    }
}

#[cfg(test)]
mod tests {
    use super::meet;

    #[test]
    fn two_lists_meet_where_they_have_one_number_in_common() {
        assert!(meet(&[1, 4, 9], &[2, 3, 9]));
        assert!(!meet(&[1, 4, 9], &[2, 3, 10]));
        assert!(!meet(&[], &[1]));
    }
}
