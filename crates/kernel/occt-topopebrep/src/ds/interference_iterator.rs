// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_InterferenceIterator.{hxx,cxx}`.

use super::{HInterference, Interference, Kind};

/// Goes through the interferences of a list that match given kinds and indices.
///
/// The C++ iterator refers to the list; this one holds a copy of it, which shares the interferences.
#[derive(Clone, Debug)]
pub struct InterferenceIterator {
    list: Vec<HInterference>,
    index: usize,
    matches: Matches,
    gk: Option<Kind>,
    g: Option<i32>,
    sk: Option<Kind>,
    s: Option<i32>,
}

/// The class of the iterator, which decides what `MatchInterference` asks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Matches {
    /// `TopOpeBRepDS_InterferenceIterator` and `TopOpeBRepDS_SurfaceIterator`.
    KindsAndIndices,
    /// `TopOpeBRepDS_CurveIterator`.
    Curves,
    /// `TopOpeBRepDS_PointIterator`.
    PointsAndVertices,
}

impl InterferenceIterator {
    /// `TopOpeBRepDS_InterferenceIterator(L)`.
    pub fn new(l: &[HInterference]) -> Self {
        Self::with_matches(l, Matches::KindsAndIndices)
    }

    /// The constructors of the classes below. In the C++ the base class constructor stops at the first element, and
    /// the constructor of the class then looks for the first match.
    pub(crate) fn with_matches(l: &[HInterference], matches: Matches) -> Self {
        let mut it = Self { list: l.to_vec(), index: 0, matches, gk: None, g: None, sk: None, s: None };
        it.do_match();
        it
    }

    /// `Init(L)`: the kinds and indices to match stay.
    pub fn init(&mut self, l: &[HInterference]) {
        self.list = l.to_vec();
        self.index = 0;
        self.do_match();
    }

    /// `GeometryKind(GK)`. It holds from the next step on: the current interference is not looked at again.
    pub fn geometry_kind(&mut self, gk: Kind) {
        self.gk = Some(gk);
    }

    /// `Geometry(G)`.
    pub fn geometry(&mut self, g: i32) {
        self.g = Some(g);
    }

    /// `SupportKind(ST)`.
    pub fn support_kind(&mut self, sk: Kind) {
        self.sk = Some(sk);
    }

    /// `Support(S)`.
    pub fn support(&mut self, s: i32) {
        self.s = Some(s);
    }

    /// `Match()`: goes on to the next interference that matches.
    pub fn do_match(&mut self) {
        while let Some(i) = self.list.get(self.index) {
            occt_parallel::tick();
            if self.match_interference(&i.get()) {
                break;
            }
            self.index += 1;
        }
    }

    pub fn match_interference(&self, i: &Interference) -> bool {
        match self.matches {
            Matches::KindsAndIndices => {
                self.gk.is_none_or(|k| i.geometry_type() == k)
                    && self.sk.is_none_or(|k| i.support_type() == k)
                    && self.g.is_none_or(|g| i.geometry() == g)
                    && self.s.is_none_or(|s| i.support() == s)
            }
            Matches::Curves => i.geometry_type() == Kind::Curve,
            Matches::PointsAndVertices => matches!(i.geometry_type(), Kind::Point | Kind::Vertex),
        }
    }

    pub fn more(&self) -> bool {
        self.index < self.list.len()
    }

    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) {
        if self.more() {
            self.index += 1;
            self.do_match();
        }
    }

    /// `Value()`: `None` past the end.
    pub fn value(&self) -> Option<&HInterference> {
        self.list.get(self.index)
    }
}
