// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_repvg.{hxx,cxx}`: reduces the interferences of an edge at one point or vertex, on one face.

use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Shape, ShapeEnum};

use super::edge_interference_tool::EdgeInterferenceTool;
use super::export::{fds_state_e_with_f2d, idata};
use crate::ds::{fds_parameter, fun_ds_getoov, DataStructure, HInterference, Kind, Point, Tki, Transition};
use crate::error::{Error, Result};
use crate::maps::DataMapOfInteger;

/// `FDS_repvg2`, TopOpeBRepDS_repvg.cxx line 39: `li` -> `rli` (the reduced ones) + `li`.
pub fn fds_repvg2(
    bds: &DataStructure,
    eix: i32,
    gt: Kind,
    li: &mut Vec<HInterference>,
    rli: &mut Vec<HInterference>,
) -> Result<()> {
    let e = topods::edge(&bds.shape(eix, true))?;
    if brep_tool::degenerated(&e) {
        return Ok(());
    }

    let isvertex = gt == Kind::Vertex;
    let n_li = li.len();

    let mut it1 = 0;
    while let Some(i1) = li.get(it1).cloned() {
        occt_parallel::tick();
        let mut d1 = idata(&i1);
        if d1.sb != ShapeEnum::Face || d1.sa != ShapeEnum::Face || d1.gt != gt {
            it1 += 1;
            continue;
        }

        // if G1 is a vertex same domain, make sure rk(G1)= rk(E1)
        if isvertex && bds.ancestor_rank(d1.g) != bds.ancestor_rank(d1.s) {
            let mut oov_g = Shape::default();
            if !fun_ds_getoov(&bds.shape(d1.g, true), bds, &mut oov_g)? {
                it1 += 1;
                continue;
            }
            d1.g = bds.shape_index(&oov_g, true);
        }

        let e1 = topods::edge(&bds.shape(d1.s, true))?;
        let f1 = topods::face(&bds.shape(d1.ib, true))?;
        let mut pds = Point::default();
        let mut vds = Shape::default();
        match gt {
            Kind::Point => pds = bds.point(d1.g)?,
            Kind::Vertex => vds = bds.shape(d1.g, true),
            _ => return Err(Error::Failure("TopOpeBRepDS FDS_repvg2 1")),
        }

        if brep_tool::degenerated(&e1) {
            it1 += 1;
            continue;
        }

        let mut ei_tool = EdgeInterferenceTool::new();
        let mut meme_s = false;
        let mut trmeme_s = Transition::new();
        let mut is_complex = false;

        let mut it2 = it1 + 1;
        while let Some(i2) = li.get(it2).cloned() {
            occt_parallel::tick();
            let d2 = idata(&i2);
            if d2.sb != ShapeEnum::Face || d2.sa != ShapeEnum::Face || d1.g != d2.g {
                it2 += 1;
                continue;
            }

            let e2 = topods::edge(&bds.shape(d2.s, true))?;
            if brep_tool::degenerated(&e2) {
                it2 += 1;
                continue;
            }

            meme_s = d1.s == d2.s && n_li == 2;

            if meme_s {
                if is_complex {
                    it2 += 1;
                    continue;
                }
                let pe = fds_parameter(&i1)?;
                if !fds_state_e_with_f2d(bds, &e, pe, d1.gt, d1.g, &f1, &mut trmeme_s)? {
                    it2 += 1;
                    continue;
                }
                li.remove(it2);
                continue;
            }

            if !is_complex {
                is_complex = true;
                ei_tool.init(&e, &i1)?;
                if isvertex {
                    ei_tool.add_at_vertex(&e1, &vds, &i1)?;
                } else {
                    ei_tool.add_at_point(&e, &pds, &i1)?;
                }
            }
            if isvertex {
                ei_tool.add_at_vertex(&e2, &vds, &i2)?;
            } else {
                ei_tool.add_at_point(&e, &pds, &i2)?;
            }
            li.remove(it2);
        }

        if !is_complex && meme_s {
            trmeme_s.set_index(i1.get().transition().index()?);
            i1.change(|i| i.set_transition(trmeme_s));
            rli.push(i1);
            li.remove(it1);
        } else if is_complex && !meme_s {
            ei_tool.transition(&i1);
            rli.push(i1);
            li.remove(it1);
        } else {
            it1 += 1;
        }
    }
    Ok(())
}

/// `FDS_repvg`, TopOpeBRepDS_repvg.cxx line 246: `loi` -> `rloi` + `loi`, face by face. An interference that is alone on
/// its face is dropped.
pub fn fds_repvg(
    bds: &DataStructure,
    eix: i32,
    gt: Kind,
    loi: &mut Vec<HInterference>,
    rloi: &mut Vec<HInterference>,
) -> Result<()> {
    // Only to refuse what has no place in the table.
    Tki::new().fill_on_geometry(loi)?;

    let mut map_itrasha: DataMapOfInteger<Vec<HInterference>> = DataMapOfInteger::new();
    for i in loi.drain(..) {
        let isa = i.get().transition().index()?;
        match map_itrasha.change_seek(isa) {
            Some(l) => l.push(i),
            None => {
                map_itrasha.bind(isa, vec![i]);
            }
        }
    }

    for (_, l) in map_itrasha.iter() {
        if l.len() < 2 {
            continue;
        }
        let mut l = l.clone();
        fds_repvg2(bds, eix, gt, &mut l, rloi)?;
        loi.append(&mut l);
    }
    Ok(())
}
