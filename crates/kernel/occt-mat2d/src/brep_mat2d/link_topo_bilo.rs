// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMAT2d_LinkTopoBilo: the edges and vertices that the elements of a bisecting locus come from.

use std::collections::BTreeMap;

use occt_brepadaptor::WireExplorer;
use occt_topo::top_exp::vertices;
use occt_topo::top_tools::IndexedDataMapOfShape;
use occt_topo::{Edge, Orientation, Shape, ShapeEnum, Wire};

use super::{BisectingLocus, Explorer};
use crate::mat::EltId;
use crate::mat2d::at;
use crate::{Error, Result};

/// BRepMAT2d_LinkTopoBilo
#[derive(Clone, Default)]
pub struct LinkTopoBilo {
    map: IndexedDataMapOfShape<Vec<EltId>>,
    be_shape: BTreeMap<EltId, Shape>,
}

/// NCollection_Primes::NextPrimeForMap for the sizes that contours can have.
fn next_prime_for_map(n: usize) -> usize {
    const PRIMES: [usize; 12] =
        [101, 1009, 2003, 5003, 10007, 20011, 37003, 57037, 65003, 100019, 209953, 472393];
    PRIMES.into_iter().find(|&p| p > n).unwrap_or(n + 1)
}

/// The order in which an NCollection_DataMap with integer keys is walked: bucket by bucket, the newest key first.
/// OCCT lists the elements of a shape in this order.
fn data_map_order(keys: impl Iterator<Item = i32>) -> Vec<i32> {
    let mut buckets: Vec<Vec<i32>> = Vec::new();
    let mut size = 0;
    for key in keys {
        if size == 0 || size > buckets.len() {
            let nb = next_prime_for_map(size);
            if nb > buckets.len() {
                let old = std::mem::replace(&mut buckets, vec![Vec::new(); nb]);
                for k in old.into_iter().flatten() {
                    buckets[k as usize % nb].insert(0, k);
                }
            }
        }
        let nb = buckets.len();
        let bucket = &mut buckets[key as usize % nb];
        if !bucket.contains(&key) {
            bucket.insert(0, key);
            size += 1;
        }
    }
    buckets.into_iter().flatten().collect()
}

/// LinkToContour: for each element of a contour the number of the curve it comes from, negative on the way back along
/// an open line.
fn link_to_contour(explo: &Explorer, ind_c: i32, bilo: &BisectingLocus) -> Result<Vec<(i32, i32)>> {
    let mut link = Vec::new();
    let mut direct_sense = true;
    let mut last_point = false;
    let cont = explo.contour(ind_c)?;
    let mut ind_on_cont = 1;
    let mut prec_ind_on_cont = -1;
    let mut nb_sect = bilo.number_of_sections(ind_c, 1)?;
    let mut i_sect = 0;
    for i in 1..=bilo.number_of_elts(ind_c)? {
        let be = bilo.basic_elt(ind_c, i)?;
        let index = bilo.graph()[be].index;
        let is_curve = !bilo.geom_elt(be)?.is_point();
        if is_curve {
            i_sect += 1;
            link.push((index, if direct_sense { ind_on_cont } else { -ind_on_cont }));
        } else {
            // A point belongs to the curve before it.
            link.push((index, if direct_sense || last_point { prec_ind_on_cont } else { -prec_ind_on_cont }));
        }
        prec_ind_on_cont = ind_on_cont;
        if is_curve && i_sect == nb_sect {
            // All parts of the curve have passed.
            i_sect = 0;
            if ind_on_cont < cont.len() as i32 && direct_sense {
                ind_on_cont += 1;
                nb_sect = bilo.number_of_sections(ind_c, ind_on_cont)?;
            } else {
                if !direct_sense {
                    ind_on_cont -= 1;
                    if ind_on_cont != 0 {
                        nb_sect = bilo.number_of_sections(ind_c, ind_on_cont)?;
                    }
                    last_point = false;
                } else {
                    last_point = true;
                }
                direct_sense = false;
            }
        }
    }
    Ok(link)
}

impl LinkTopoBilo {
    /// Perform(Explo, BiLo)
    pub fn new(explo: &Explorer, bilo: &BisectingLocus) -> Result<LinkTopoBilo> {
        let s = explo.shape();
        if s.is_null() || s.shape_type() != ShapeEnum::Face {
            return Err(Error::Construction("BRepMAT2d_LinkTopoBilo::Perform"));
        }
        let mut l = LinkTopoBilo::default();
        let mut exp = occt_topo::Explorer::find(s, ShapeEnum::Wire);
        let mut ind_contour = 1;
        while exp.more() {
            occt_parallel::tick();
            l.link_to_wire(&Wire::from_shape_unchecked(exp.current().clone()), explo, ind_contour, bilo)?;
            exp.next();
            ind_contour += 1;
        }
        Ok(l)
    }

    fn link_to_wire(&mut self, w: &Wire, explo: &Explorer, ind_c: i32, bilo: &BisectingLocus) -> Result<()> {
        let mut topo_seq: Vec<Edge> = Vec::new();
        let mut exp = WireExplorer::new(w)?;
        while exp.more() {
            occt_parallel::tick();
            topo_seq.push(exp.current().clone());
            exp.next()?;
        }
        let link: BTreeMap<i32, i32> = link_to_contour(explo, ind_c, bilo)?.into_iter().collect();
        for key in data_map_order(link.keys().copied()) {
            let kc = link[&key];
            let be = bilo.graph().basic_elt(key)?;
            let edge = at(&topo_seq, kc.abs())?;
            let mut s = edge.as_shape().clone();
            if bilo.geom_elt(be)?.is_point() {
                let (v1, v2) = vertices(edge, false);
                let (vf, vl) = if edge.orientation() == Orientation::Reversed { (v2, v1) } else { (v1, v2) };
                s = if kc > 0 { vl.into_shape() } else { vf.into_shape() };
            }
            if !self.map.contains(&s) {
                self.map.add(&s, Vec::new());
            }
            if let Some(l) = self.map.change_seek(&s) {
                l.push(be);
            }
            self.be_shape.insert(be, if kc < 0 { s.reversed() } else { s });
        }
        Ok(())
    }

    /// Init, More, Next, Value: the elements that come from a shape.
    pub fn elements(&self, s: &Shape) -> &[EltId] {
        self.map.seek(s).map_or(&[], Vec::as_slice)
    }

    /// GeneratingShape(aBE)
    pub fn generating_shape(&self, be: EltId) -> Result<&Shape> {
        self.be_shape.get(&be).ok_or(Error::NoSuchObject("BRepMAT2d_LinkTopoBilo::GeneratingShape"))
    }
}
