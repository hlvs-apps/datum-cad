// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_connex.{hxx,cxx}`: which faces of a shape meet at an edge.
//!
//! The C++ keeps the answers of `FDSCNX_Prepare` in thread-local maps, whatever data structure is asked for later: so
//! does this. `FDSCNX_DumpIndex` and `FDSCNX_Dump` print and are left out.

use std::cell::RefCell;
use std::rc::Rc;

use occt_topo::{Explorer, IndexedDataMapOfShape, Shape, ShapeEnum};

use crate::ds::HDataStructure;
use crate::error::{Error, Result};

/// What `FDSCNX_Prepare` found: the faces at each edge of the first and of the second shape, and the edges of each face.
#[derive(Default)]
struct Connexity {
    elf1: IndexedDataMapOfShape<Vec<Shape>>,
    elf2: IndexedDataMapOfShape<Vec<Shape>>,
    fle: IndexedDataMapOfShape<Vec<Shape>>,
    prepared: bool,
}

thread_local! {
    static CONNEXITY: RefCell<Option<Connexity>> = const { RefCell::new(None) };
}

/// `FDSCNX_Close`, TopOpeBRepDS_connex.cxx line 41.
pub fn fdscnx_close() {
    let old = CONNEXITY.take();
    drop(old);
}

/// `FDSCNX_EdgeConnexityShapeIndex`, TopOpeBRepDS_connex.cxx line 60.
pub fn fdscnx_edge_connexity_shape_index(e: &Shape, hds: &Rc<HDataStructure>, si: i32) -> Result<Vec<Shape>> {
    let prepared = CONNEXITY.with_borrow(|c| c.as_ref().is_some_and(|c| c.prepared));
    if !prepared || (si != 1 && si != 2) || e.is_null() || e.shape_type() != ShapeEnum::Edge {
        return Ok(Vec::new());
    }
    if !fdscnx_has_connex_face(e, hds)? || hds.ds().ancestor_rank_of(e) == 0 {
        return Ok(Vec::new());
    }
    CONNEXITY
        .with_borrow(|c| c.as_ref().and_then(|c| if si == 1 { &c.elf1 } else { &c.elf2 }.seek(e).cloned()))
        .ok_or(Error::NoSuchObject("FDSCNX_EdgeConnexityShapeIndex"))
}

/// `FDSCNX_EdgeConnexitySameShape`, TopOpeBRepDS_connex.cxx line 103: of an edge the faces that meet at it, of a face
/// its edges.
pub fn fdscnx_edge_connexity_same_shape(s: &Shape, hds: &Rc<HDataStructure>) -> Result<Vec<Shape>> {
    if s.is_null() {
        return Ok(Vec::new());
    }
    match s.shape_type() {
        ShapeEnum::Edge => fdscnx_edge_connexity_shape_index(s, hds, hds.ds().ancestor_rank_of(s)),
        ShapeEnum::Face => {
            Ok(CONNEXITY.with_borrow(|c| c.as_ref().and_then(|c| c.fle.seek(s).cloned())).unwrap_or_default())
        }
        _ => Ok(Vec::new()),
    }
}

fn append(m: &mut IndexedDataMapOfShape<Vec<Shape>>, k: &Shape, v: &Shape) {
    match m.change_seek(k) {
        Some(l) => l.push(v.clone()),
        None => {
            m.add(k, vec![v.clone()]);
        }
    }
}

/// `FDSCNX_Prepare`, TopOpeBRepDS_connex.cxx line 127; the C++ does not use the two shapes it is given.
pub fn fdscnx_prepare(hds: &Rc<HDataStructure>) {
    let mut c = Connexity::default();
    let bds = hds.ds();
    for i in 1..=bds.nb_shapes() {
        let f = bds.shape(i, true);
        if f.is_null() || f.shape_type() != ShapeEnum::Face {
            continue;
        }
        let rf = bds.ancestor_rank_of(&f);
        if rf == 0 {
            continue;
        }
        let elf = if rf == 1 { &mut c.elf1 } else { &mut c.elf2 };
        let mut exe = Explorer::find(&f, ShapeEnum::Edge);
        while exe.more() {
            occt_parallel::tick();
            let e = exe.current();
            if bds.has_shape(e, true) {
                append(&mut c.fle, &f, e);
                append(elf, e, &f);
            }
            exe.next();
        }
    }
    c.prepared = true;
    let old = CONNEXITY.replace(Some(c));
    drop(old);
}

/// `FDSCNX_HasConnexFace`, TopOpeBRepDS_connex.cxx line 222.
pub fn fdscnx_has_connex_face(s: &Shape, hds: &Rc<HDataStructure>) -> Result<bool> {
    if s.is_null() {
        return Ok(false);
    }
    let t = s.shape_type();
    if t != ShapeEnum::Face && t != ShapeEnum::Edge {
        return Ok(false);
    }
    let rs = hds.ds().ancestor_rank_of(s);
    if rs == 0 {
        return Ok(false);
    }
    Ok(CONNEXITY.with_borrow(|c| {
        c.as_ref().is_some_and(|c| {
            let m = match (t, rs) {
                (ShapeEnum::Face, _) => &c.fle,
                (_, 1) => &c.elf1,
                _ => &c.elf2,
            };
            m.contains(s)
        })
    }))
}

/// `FDSCNX_FaceEdgeConnexFaces`, TopOpeBRepDS_connex.cxx line 253: the other faces at the edge `e` of the face `f`.
pub fn fdscnx_face_edge_connex_faces(
    f: &Shape,
    e: &Shape,
    hds: &Rc<HDataStructure>,
    lf: &mut Vec<Shape>,
) -> Result<()> {
    lf.clear();
    if !fdscnx_edge_connexity_same_shape(f, hds)?.iter().any(|x| x.is_same(e)) {
        return Ok(());
    }
    lf.extend(fdscnx_edge_connexity_same_shape(e, hds)?.into_iter().filter(|x| !x.is_same(f)));
    Ok(())
}
