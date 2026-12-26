// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Check.{hxx,cxx}` and `TopOpeBRepDS_CheckStatus.hxx`: verifies the integrity and structure of a data
//! structure.
//!
//! `CheckEdgeParameter` is left out: it asks whether a parameter, taken for an `int`, is larger than 1e50, and nobody
//! uses the answer.

use std::rc::Rc;

use occt_topo::{Shape, ShapeEnum};

use super::top_ope_brep_ds::{is_topology, kind_to_shape};
use crate::ds::{HDataStructure, HInterference, Kind, PointExplorer};
use crate::error::Result;
use crate::maps::DataMapOfInteger;
use crate::tool::shape_tool;

/// `TopOpeBRepDS_CheckStatus`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckStatus {
    Ok,
    Nok,
}

/// Checks a data structure and remembers what it found of each surface, curve, point and shape.
#[derive(Clone, Debug)]
pub struct Check {
    hds: Rc<HDataStructure>,
    map_surface_status: DataMapOfInteger<CheckStatus>,
    map_curve_status: DataMapOfInteger<CheckStatus>,
    map_point_status: DataMapOfInteger<CheckStatus>,
    map_shape_status: DataMapOfInteger<CheckStatus>,
}

/// A `NOK` replaces what is there, an `OK` does not.
fn note(m: &mut DataMapOfInteger<CheckStatus>, i: i32, ok: bool) -> bool {
    if !ok {
        m.un_bind(i);
        m.bind(i, CheckStatus::Nok);
    } else if !m.is_bound(i) {
        m.bind(i, CheckStatus::Ok);
    }
    ok
}

impl Check {
    /// `TopOpeBRepDS_Check(HDS)`.
    pub fn new(hds: &Rc<HDataStructure>) -> Self {
        Self {
            hds: Rc::clone(hds),
            map_surface_status: DataMapOfInteger::new(),
            map_curve_status: DataMapOfInteger::new(),
            map_point_status: DataMapOfInteger::new(),
            map_shape_status: DataMapOfInteger::new(),
        }
    }

    /// `ChkIntg`, TopOpeBRepDS_Check.cxx line 65: are the interferences whole? Of the shapes only the last one counts, and
    /// a list is not looked at any more after one that is not whole.
    pub fn chk_intg(&mut self) -> Result<bool> {
        let hds = Rc::clone(&self.hds);
        let ds = hds.ds();
        let mut bi = false;
        for i in 1..=ds.nb_shapes() {
            bi = self.chk_intg_interf(&ds.shape_interferences(i, true)?);
        }
        for i in 1..=ds.nb_surfaces() {
            bi = bi && self.chk_intg_interf(&ds.surface_interferences(i));
        }
        for i in 1..=ds.nb_curves() {
            bi = bi && self.chk_intg_interf(&ds.curve_interferences(i));
        }
        for i in 1..=ds.nb_points() {
            bi = bi && self.chk_intg_interf(&ds.point_interferences(i));
        }
        Ok(bi)
    }

    /// `ChkIntgInterf`, TopOpeBRepDS_Check.cxx line 109: are the supports and geometries of a list there?
    pub fn chk_intg_interf(&mut self, li: &[HInterference]) -> bool {
        let mut is_ok = true;
        for i in li {
            let (gt, g, st, s) = i.get().gkgsks();
            is_ok = is_ok && self.check_ds(s, st);
            is_ok = is_ok && self.check_ds(g, gt);
        }
        is_ok
    }

    /// `CheckDS`, TopOpeBRepDS_Check.cxx line 127: is there an element `i`, and is a shape of the kind `k`?
    pub fn check_ds(&mut self, i: i32, k: Kind) -> bool {
        match k {
            Kind::Surface => return note(&mut self.map_surface_status, i, self.hds.nb_surfaces() >= i),
            Kind::Curve => return note(&mut self.map_curve_status, i, self.hds.nb_curves() >= i),
            Kind::Point => return note(&mut self.map_point_status, i, self.hds.nb_points() >= i),
            _ => {}
        }
        // The C++ takes the kinds above a solid, and an unknown one, for a compound.
        let se = match kind_to_shape(k) {
            t if is_topology(k) && t >= ShapeEnum::Solid => t,
            _ => ShapeEnum::Compound,
        };
        let s = self.hds.shape(i, true);
        let ok = self.hds.nb_shapes() >= i && !s.is_null() && s.shape_type() == se;
        note(&mut self.map_shape_status, i, ok)
    }

    /// `ChkIntgSamDom`, TopOpeBRepDS_Check.cxx line 240: are the shapes with the same domain whole?
    pub fn chk_intg_sam_dom(&self) -> bool {
        let mut b = true;
        // The C++ does not set this back for the next shape.
        let mut bb = false;
        let bds = self.hds.ds();
        for i in 1..=self.hds.nb_shapes() {
            // Are the shapes with the same domain in the DS?
            let sind = self.hds.shape(i, true);
            if !self.check_shapes(&bds.shape_same_domain_of(&sind)) {
                b = false;
            }

            // SameDomainRef
            let curr = bds.same_domain_ref(i);
            if curr == 0 {
                continue;
            }
            if curr != bds.same_domain_ref(curr) {
                b = false;
            }

            // Are the shapes of one domain of the same type?
            let sref = self.hds.shape(curr, true);
            if sind.is_null() || sref.is_null() || sind.shape_type() != sref.shape_type() {
                b = false;
            }

            // ShapeSameDomain(Sref) has to contain Sind, unless Sind == Sref
            if i != curr {
                if bds.shape_same_domain_of(&sref).iter().any(|sh| self.hds.shape_index(sh, true) == i) {
                    bb = true;
                }
                if !bb {
                    b = false;
                }
            }
        }
        b
    }

    /// `CheckShapes`, TopOpeBRepDS_Check.cxx line 302: are the shapes in the data structure?
    pub fn check_shapes(&self, ls: &[Shape]) -> bool {
        ls.iter().all(|s| self.hds.shape_index(s, true) != 0)
    }

    /// `OneVertexOnPnt`, TopOpeBRepDS_Check.cxx line 321: vertices that are at the same place have the same domain, the
    /// others have not, and no new point is where a vertex is. The C++ also compares the points with each other, but does
    /// nothing with it.
    pub fn one_vertex_on_pnt(&self) -> Result<bool> {
        let mut b = true;
        let mut vert = Vec::new();
        for i in 1..=self.hds.nb_shapes() {
            let s = self.hds.shape(i, true);
            if !s.is_null() && s.shape_type() == ShapeEnum::Vertex && self.hds.has_shape(&s, true) {
                vert.push(s);
            }
        }
        for (i, s1) in vert.iter().enumerate() {
            let sdr1 = self.hds.same_domain_reference(s1);
            let tol1 = shape_tool::tolerance(s1)?;
            let p1 = shape_tool::pnt(s1)?;
            for s2 in vert.iter().skip(i + 1) {
                let sdr2 = self.hds.same_domain_reference(s2);
                let near = p1.distance(&shape_tool::pnt(s2)?) <= tol1 + shape_tool::tolerance(s2)?;
                if near != (sdr1 == sdr2) {
                    b = false;
                }
            }
            let mut pe = PointExplorer::new(self.hds.ds(), true)?;
            while pe.more() {
                occt_parallel::tick();
                let ds_pnt = pe.point()?;
                if ds_pnt.point().distance(&p1) <= ds_pnt.tolerance() + tol1 {
                    b = false;
                }
                pe.next()?;
            }
        }
        Ok(b)
    }

    /// `PrintIntg`, TopOpeBRepDS_Check.cxx line 460: what was checked, as text.
    pub fn print_intg(&self) -> String {
        let mut os = String::from("\n\n************************************************\n");
        os += "state of the DS : (only the tested elements)\n\n";

        // Display of the geometry
        print_map(&self.map_surface_status, "Surface", &mut os);
        print_map(&self.map_curve_status, "Curve", &mut os);
        print_map(&self.map_point_status, "Point", &mut os);

        // display of the topology
        for (t, name) in [
            (ShapeEnum::Vertex, "Vertex"),
            (ShapeEnum::Edge, "Edge"),
            (ShapeEnum::Wire, "Wire"),
            (ShapeEnum::Face, "Face"),
            (ShapeEnum::Solid, "Solid"),
        ] {
            let mut m = DataMapOfInteger::new();
            for (i, &st) in self.map_shape_status.iter() {
                let s = self.hds.shape(i, true);
                if !s.is_null() && s.shape_type() == t {
                    m.bind(i, st);
                }
            }
            print_map(&m, name, &mut os);
        }
        os += "\n\n";
        os
    }

    /// `PrintShape(index)`, TopOpeBRepDS_Check.cxx line 627.
    pub fn print_shape(&self, index: i32) -> &'static str {
        if self.hds.nb_shapes() < index {
            "**PB**IN**TopOpeBRepDS_Check::PrintShape** "
        } else if !self.map_shape_status.is_bound(index) {
            "NO CHECK HAS PROCESSING\n"
        } else {
            " "
        }
    }

    /// `HDS()`.
    pub fn hds(&self) -> &Rc<HDataStructure> {
        &self.hds
    }
}

/// `PrintMap`, TopOpeBRepDS_Check.cxx line 514.
fn print_map(m: &DataMapOfInteger<CheckStatus>, eltstr: &str, os: &mut String) {
    if m.extent() == 0 {
        return;
    }
    *os += &format!(" {eltstr}\t(/{})\tnumber ", m.extent());
    let mut b = true;
    print_elts(m, CheckStatus::Ok, &mut b, os);
    if !b {
        *os += " = OK\n";
    }
    print_elts(m, CheckStatus::Nok, &mut b, os);
    if !b {
        *os += " = NOK\n";
    }
}

/// `PrintElts`, TopOpeBRepDS_Check.cxx line 544: the elements with one status. `b` is set to `false` when there is one.
fn print_elts(m: &DataMapOfInteger<CheckStatus>, stat: CheckStatus, b: &mut bool, os: &mut String) {
    let mut bb = !*b;
    *b = true;
    for (i, _) in m.iter().filter(|(_, &s)| s == stat) {
        *b = false;
        if bb {
            *os += "\t\tnumber ";
            bb = false;
        }
        *os += &format!("{i} ");
    }
}

/// `Print(stat)`, TopOpeBRepDS_Check.cxx line 578.
pub fn print_status(stat: CheckStatus) -> &'static str {
    match stat {
        CheckStatus::Ok => "OK",
        CheckStatus::Nok => "NOK",
    }
}

/// `PrintShape(SE)`, TopOpeBRepDS_Check.cxx line 597.
pub fn print_shape_enum(se: ShapeEnum) -> &'static str {
    match se {
        ShapeEnum::Solid => "Solid ",
        ShapeEnum::Shell => "Shell ",
        ShapeEnum::Face => "Face  ",
        ShapeEnum::Wire => "Wire  ",
        ShapeEnum::Edge => "Edge  ",
        ShapeEnum::Vertex => "Vertex",
        _ => "",
    }
}
