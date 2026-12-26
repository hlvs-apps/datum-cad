// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_samdom.{hxx,cxx}`: the shapes of both solids that share the geometry of a shape.

use std::rc::Rc;

use occt_topo::{IndexedDataMapOfShape, Shape};

use crate::ds::HDataStructure;

/// The two lists of each shape with shapes of the same domain. The C++ keeps them, and the data structure, in static
/// variables from `FDSSDM_prepare` to `FDSSDM_Close`.
pub struct SameDomains {
    hds: Rc<HDataStructure>,
    /// The shapes on the side of the key, and those on the other side.
    gps: IndexedDataMapOfShape<(Vec<Shape>, Vec<Shape>)>,
}

impl SameDomains {
    /// `FDSSDM_prepare`, TopOpeBRepDS_samdom.cxx line 50.
    pub fn prepare(hds: &Rc<HDataStructure>) -> Self {
        let mut r = Self { hds: Rc::clone(hds), gps: IndexedDataMapOfShape::new() };
        for i in 1..=hds.nb_shapes() {
            let s = hds.shape(i, true);
            if s.is_null() || !hds.has_same_domain(&s, true) {
                continue;
            }
            let (mut ls1, mut ls2) = r.gps.seek(&s).cloned().unwrap_or_default();
            r.makes1s2(&s, &mut ls1, &mut ls2);
            match r.gps.change_seek(&s) {
                Some(l) => *l = (ls1, ls2),
                None => {
                    r.gps.add(&s, (ls1, ls2));
                }
            }
        }
        r
    }

    /// `FDSSDM_makes1s2`, TopOpeBRepDS_samdom.cxx line 102: `l1` gets `s`, and both lists are completed with the shapes
    /// of the data structure that have the same domain. New shapes come first.
    pub fn makes1s2(&self, s: &Shape, l1: &mut Vec<Shape>, l2: &mut Vec<Shape>) {
        l1.push(s.clone());
        let (mut nl1, mut nl2) = (l1.len(), l2.len());
        while nl1 > 0 || nl2 > 0 {
            occt_parallel::tick();
            nl2 += self.complete(l1, nl1, l2);
            nl1 = self.complete(l2, nl2, l1);
            nl2 = 0;
        }
    }

    /// Puts the shapes with the domain of one of the first `n` of `from` in front of `to`, and counts them.
    fn complete(&self, from: &[Shape], n: usize, to: &mut Vec<Shape>) -> usize {
        let mut added = 0;
        for a in from.iter().take(n) {
            for b in self.hds.same_domain(a) {
                if !contains(&b, to) {
                    to.insert(0, b);
                    added += 1;
                }
            }
        }
        added
    }

    /// `FDSSDM_s1s2makesordor`, TopOpeBRepDS_samdom.cxx line 166: sorts the shapes of both lists into those oriented like
    /// the first shape of `ls1`, and the others.
    pub fn s1s2makesordor(&self, ls1: &[Shape], ls2: &[Shape], lso: &mut Vec<Shape>, ldo: &mut Vec<Shape>) {
        let Some(sref) = ls1.first() else {
            return;
        };
        let oref = self.hds.same_domain_orientation(sref);
        for s in ls1.iter().chain(ls2) {
            let l = if self.hds.same_domain_orientation(s) == oref { &mut *lso } else { &mut *ldo };
            if !contains(s, l) {
                l.push(s.clone());
            }
        }
    }

    /// `FDSSDM_hass1s2`, TopOpeBRepDS_samdom.cxx line 215.
    pub fn hass1s2(&self, s: &Shape) -> bool {
        self.gps.contains(s)
    }

    /// `FDSSDM_s1s2`, TopOpeBRepDS_samdom.cxx line 223.
    pub fn s1s2(&self, s: &Shape, ls1: &mut Vec<Shape>, ls2: &mut Vec<Shape>) {
        ls1.clear();
        ls2.clear();
        match self.gps.seek(s) {
            Some((l1, l2)) => {
                copylist(l1, ls1);
                copylist(l2, ls2);
            }
            None => self.makes1s2(s, ls1, ls2),
        }
    }

    /// `FDSSDM_sordor`, TopOpeBRepDS_samdom.cxx line 241: the shapes with the domain of `s`, those oriented like it and
    /// the others.
    pub fn sordor(&self, s: &Shape, lso: &mut Vec<Shape>, ldo: &mut Vec<Shape>) {
        lso.clear();
        ldo.clear();
        let (mut ls1, mut ls2) = (Vec::new(), Vec::new());
        self.s1s2(s, &mut ls1, &mut ls2);
        self.s1s2makesordor(&ls1, &ls2, lso, ldo);
    }
}

/// `FDSSDM_contains`, TopOpeBRepDS_samdom.cxx line 252: is `s` one of the shapes?
pub fn contains(s: &Shape, l: &[Shape]) -> bool {
    l.iter().any(|sl| sl.is_same(s))
}

/// `FDSSDM_copylist`, TopOpeBRepDS_samdom.cxx line 267: appends the elements `i1` to `i2` of a list, counted from 1.
pub fn copylist_range(lin: &[Shape], i1: usize, i2: usize, lou: &mut Vec<Shape>) {
    lou.extend(lin.iter().take(i2).skip(i1.saturating_sub(1)).cloned());
}

/// `FDSSDM_copylist`, TopOpeBRepDS_samdom.cxx line 284: appends a list.
pub fn copylist(lin: &[Shape], lou: &mut Vec<Shape>) {
    copylist_range(lin, 1, lin.len(), lou);
}
