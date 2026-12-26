// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_HDataStructure.{hxx,cxx}`.
//!
//! `occ::handle<TopOpeBRepDS_HDataStructure>` is `Rc<HDataStructure>`; the functions take `&self` like those of
//! [`DataStructure`]. The name that the `Store...` functions of the C++ take for a trace is left out.

use std::rc::Rc;

use occt_topo::brep::tool as brep_tool;
use occt_topo::topods;
use occt_topo::{Orientation, Shape, ShapeEnum, State};

use super::{
    is_geometry, is_topology, kind_to_shape, Config, Curve, CurveIterator, DataStructure, HInterference, Kind,
    ListOfInterference, Point, PointIterator, Surface, SurfaceCurveInterference, SurfaceIterator,
};
use crate::error::{Error, Result};
use crate::tool::ShapeExplorer;

/// The data structure behind a handle, with functions that ask it about whole shapes.
#[derive(Debug, Default)]
pub struct HDataStructure {
    ds: DataStructure,
}

/// `FUN_HDS_FACESINTERFER`: does an edge of `F2` cross `F1`?
pub fn fun_hds_faces_interfer(f1: &Shape, f2: &Shape, hds: &HDataStructure) -> bool {
    let ds = hds.ds();
    if !ds.has_shape(f1, true) {
        return false;
    }
    let if2 = ds.shape_index(f2, true);
    ds.shape_interferences_of(f1, true).iter().any(|i| i.get().gkgsks_is(Kind::Edge, Kind::Face, if2))
}

/// `FUN_DS_SortOnParameter(List, SList)`: appends the interferences in the order of their parameters. Of equal
/// parameters the first comes first.
pub fn fun_ds_sort_on_parameter(list: &[HInterference], sorted: &mut ListOfInterference) -> Result<()> {
    let mut taken = vec![false; list.len()];
    // The C++ keeps the last interference it found when an iteration finds none.
    let mut found: Option<(usize, HInterference)> = None;
    for _ in 0..list.len() {
        let mut parmin = f64::MAX;
        let mut it = PointIterator::new(list);
        let mut itest = 0;
        while it.more() {
            occt_parallel::tick();
            if !taken.get(itest).copied().unwrap_or(true) {
                let par = it.parameter()?;
                if par < parmin {
                    parmin = par;
                    found = it.value().map(|i| (itest, i.clone()));
                }
            }
            it.next();
            itest += 1;
        }
        let Some((i, intf)) = &found else {
            return Err(Error::Program("FUN_DS_SortOnParameter: no point"));
        };
        sorted.push(intf.clone());
        if let Some(t) = taken.get_mut(*i) {
            *t = true;
        }
    }
    Ok(())
}

impl HDataStructure {
    /// `new TopOpeBRepDS_HDataStructure()`.
    #[allow(clippy::new_ret_no_self)]
    pub fn new() -> Rc<Self> {
        Rc::new(Self::default())
    }

    /// `AddAncestors(S)`: adds the wires, faces, shells and solids of `S` that hold a shape of the data structure.
    pub fn add_ancestors(&self, s: &Shape) {
        self.add_ancestors_of_type(s, ShapeEnum::Wire, ShapeEnum::Edge);
        self.add_ancestors_of_type(s, ShapeEnum::Face, ShapeEnum::Wire);
        self.add_ancestors_of_type(s, ShapeEnum::Shell, ShapeEnum::Face);
        self.add_ancestors_of_type(s, ShapeEnum::Solid, ShapeEnum::Shell);
    }

    /// `AddAncestors(S, T1, T2)`: adds the shapes of type `T1` in `S` that hold a known shape of type `T2`.
    pub fn add_ancestors_of_type(&self, s: &Shape, t1: ShapeEnum, t2: ShapeEnum) {
        let rank = self.ds.ancestor_rank_of(s);
        let mut e1 = ShapeExplorer::new(s, t1, ShapeEnum::Shape);
        while e1.more() {
            occt_parallel::tick();
            let mut e2 = ShapeExplorer::new(e1.current(), t2, ShapeEnum::Shape);
            while e2.more() {
                occt_parallel::tick();
                if self.ds.has_shape(e2.current(), true) {
                    self.ds.add_shape_with_rank(e1.current(), rank);
                    break;
                }
                e2.next();
            }
            e1.next();
        }
    }

    /// `ChkIntg()`: lets a `Check` look at everything. Like the C++, it does not say what that found.
    pub fn chk_intg(self: &Rc<Self>) -> Result<()> {
        super::Check::new(self).chk_intg().map(|_| ())
    }

    /// `DS()` and `ChangeDS()`.
    pub fn ds(&self) -> &DataStructure {
        &self.ds
    }

    pub fn nb_surfaces(&self) -> i32 {
        self.ds.nb_surfaces()
    }

    pub fn nb_curves(&self) -> i32 {
        self.ds.nb_curves()
    }

    pub fn nb_points(&self) -> i32 {
        self.ds.nb_points()
    }

    pub fn surface(&self, i: i32) -> Surface {
        self.ds.surface(i)
    }

    /// `SurfaceCurves(I)`: the curves on a surface.
    pub fn surface_curves(&self, i: i32) -> CurveIterator {
        CurveIterator::new(&self.ds.surface_interferences(i))
    }

    pub fn curve(&self, i: i32) -> Curve {
        self.ds.curve(i)
    }

    pub fn change_curve<R>(&self, i: i32, f: impl FnOnce(&mut Curve) -> R) -> R {
        self.ds.change_curve(i, f)
    }

    /// `CurvePoints(I)`: the points on a curve.
    pub fn curve_points(&self, i: i32) -> PointIterator {
        PointIterator::new(&self.ds.curve_interferences(i))
    }

    pub fn point(&self, i: i32) -> Result<Point> {
        self.ds.point(i)
    }

    pub fn has_geometry(&self, s: &Shape) -> bool {
        self.ds.has_geometry(s)
    }

    /// `HasShape(S, FindKeep = true)`.
    pub fn has_shape(&self, s: &Shape, find_keep: bool) -> bool {
        self.ds.has_shape(s, find_keep)
    }

    /// `HasSameDomain(S, FindKeep = true)`.
    pub fn has_same_domain(&self, s: &Shape, find_keep: bool) -> bool {
        self.has_shape(s, find_keep) && !self.ds.shape_same_domain_of(s).is_empty()
    }

    /// `SameDomain(S)`: the C++ gives an iterator.
    pub fn same_domain(&self, s: &Shape) -> Vec<Shape> {
        self.ds.shape_same_domain_of(s)
    }

    pub fn same_domain_orientation(&self, s: &Shape) -> Config {
        if !self.has_shape(s, true) {
            return Config::UnshGeometry;
        }
        self.ds.same_domain_ori_of(s)
    }

    pub fn same_domain_reference(&self, s: &Shape) -> i32 {
        if !self.has_shape(s, true) {
            return 0;
        }
        self.ds.same_domain_ref_of(s)
    }

    pub fn nb_shapes(&self) -> i32 {
        self.ds.nb_shapes()
    }

    /// `Shape(I, FindKeep = true)`.
    pub fn shape(&self, i: i32, find_keep: bool) -> Shape {
        self.ds.shape(i, find_keep)
    }

    /// `Shape(S, FindKeep = true)`: the index of the shape.
    pub fn shape_index(&self, s: &Shape, find_keep: bool) -> i32 {
        self.ds.shape_index(s, find_keep)
    }

    /// `SolidSurfaces(S)`.
    pub fn solid_surfaces_of(&self, s: &Shape) -> SurfaceIterator {
        SurfaceIterator::new(&self.ds.shape_interferences_of(s, true))
    }

    /// `SolidSurfaces(I)`.
    pub fn solid_surfaces(&self, i: i32) -> Result<SurfaceIterator> {
        Ok(SurfaceIterator::new(&self.ds.shape_interferences(i, true)?))
    }

    /// `FaceCurves(F)`.
    pub fn face_curves_of(&self, f: &Shape) -> CurveIterator {
        CurveIterator::new(&self.ds.shape_interferences_of(f, true))
    }

    /// `FaceCurves(I)`.
    pub fn face_curves(&self, i: i32) -> Result<CurveIterator> {
        Ok(CurveIterator::new(&self.ds.shape_interferences(i, true)?))
    }

    /// `EdgePoints(E)`.
    pub fn edge_points(&self, e: &Shape) -> PointIterator {
        PointIterator::new(&self.ds.shape_interferences_of(e, true))
    }

    /// `MakeCurve(C1, C2)`: adds `newC` as a daughter of `curC`, with interferences of its own on the same shapes.
    pub fn make_curve(&self, cur_c: &Curve, new_c: &mut Curve) -> i32 {
        let copy = |i: Option<&HInterference>| i.map(|i| SurfaceCurveInterference::from_interference(&i.get()));
        let sci1 = copy(cur_c.get_sci1());
        let sci2 = copy(cur_c.get_sci2());
        if let Some(i) = &sci1 {
            self.ds.add_shape_interference(cur_c.shape1(), i.clone());
        }
        if let Some(i) = &sci2 {
            self.ds.add_shape_interference(cur_c.shape2(), i.clone());
        }
        new_c.set_shapes(cur_c.shape1(), cur_c.shape2());
        new_c.set_sci(sci1.clone(), sci2.clone());
        new_c.change_mother(cur_c.ds_index());
        let inew = self.ds.add_curve(new_c);
        for i in [sci1, sci2].iter().flatten() {
            i.change(|i| i.set_geometry(inew));
        }
        inew
    }

    pub fn remove_curve(&self, i: i32) {
        self.ds.remove_curve(i);
    }

    pub fn nb_geometry(&self, k: Kind) -> i32 {
        if !is_geometry(k) {
            return 0;
        }
        match k {
            Kind::Point => self.nb_points(),
            Kind::Curve => self.nb_curves(),
            Kind::Surface => self.nb_surfaces(),
            _ => 0,
        }
    }

    pub fn nb_topology(&self) -> i32 {
        self.ds.nb_shapes()
    }

    /// `NbTopology(K)`: the number of shapes of one kind.
    pub fn nb_topology_of_kind(&self, k: Kind) -> i32 {
        if !is_topology(k) {
            return 0;
        }
        let t = kind_to_shape(k);
        (1..=self.nb_topology())
            .filter(|&i| self.ds.keep_shape(i, false) && self.ds.shape(i, false).shape_type() == t)
            .count() as i32
    }

    pub fn edges_same_parameter(&self) -> Result<bool> {
        for i in 1..=self.ds.nb_shapes() {
            let s = self.ds.shape(i, true);
            if !s.is_null() && s.shape_type() == ShapeEnum::Edge && !brep_tool::same_parameter(&topods::edge(&s)?) {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// `SortOnParameter(L1, L2)`: the sorted list starts with the first interference that goes in.
    pub fn sort_on_parameter_into(&self, list: &[HInterference], sorted: &mut ListOfInterference) -> Result<()> {
        fun_ds_sort_on_parameter(list, sorted)?;
        let first = sorted
            .iter()
            .position(|i| i.get().transition().orientation(State::In) == Orientation::Forward)
            .unwrap_or(sorted.len());
        sorted.rotate_left(first);
        Ok(())
    }

    /// `SortOnParameter(L)`: nothing happens to a list without points.
    pub fn sort_on_parameter(&self, list: &mut ListOfInterference) -> Result<()> {
        if PointIterator::new(list).more() {
            let mut sorted = Vec::new();
            self.sort_on_parameter_into(list, &mut sorted)?;
            *list = sorted;
        }
        Ok(())
    }

    /// `MinMaxOnParameter(L, Min, Max)`: `None` for an empty list, where the C++ leaves the numbers as they were.
    pub fn min_max_on_parameter(&self, list: &[HInterference]) -> Result<Option<(f64, f64)>> {
        if list.is_empty() {
            return Ok(None);
        }
        let mut parmin = f64::MAX;
        let mut parmax = f64::MIN;
        let mut it = PointIterator::new(list);
        while it.more() {
            occt_parallel::tick();
            let par = it.parameter()?;
            parmin = parmin.min(par);
            parmax = parmax.max(par);
            it.next();
        }
        Ok(Some((parmin, parmax)))
    }

    /// `ScanInterfList(IT, PDS)`: from `start` on, the index in the list of the first interference whose point or
    /// vertex lies where `PDS` lies.
    pub fn scan_interf_list(&self, list: &[HInterference], start: usize, pds: &Point) -> Result<Option<usize>> {
        for (k, i) in list.iter().enumerate().skip(start) {
            let i = i.get();
            let same = match i.geometry_type() {
                Kind::Point => pds.is_equal(&self.ds.point(i.geometry())?),
                Kind::Vertex => pds.is_equal(&Point::from_shape(&self.ds.shape(i.geometry(), true))?),
                _ => false,
            };
            if same {
                return Ok(Some(k));
            }
        }
        Ok(None)
    }

    /// `GetGeometry(IT, PDS, G, K)`: where `ScanInterfList` stops, and the index and kind of that geometry.
    pub fn get_geometry(
        &self,
        list: &[HInterference],
        start: usize,
        pds: &Point,
    ) -> Result<Option<(usize, i32, Kind)>> {
        Ok(self.scan_interf_list(list, start, pds)?.and_then(|k| {
            list.get(k).map(|i| {
                let i = i.get();
                (k, i.geometry(), i.geometry_type())
            })
        }))
    }

    /// `StoreInterference(I, L)`: appends the interference to the list, and to that of its surface or curve.
    pub fn store_interference(&self, i: &HInterference, list: &mut ListOfInterference) {
        list.push(i.clone());
        self.store_on_geometry(i);
    }

    fn store_on_geometry(&self, i: &HInterference) {
        let (gt, g, _, _) = i.get().gkgsks();
        match gt {
            Kind::Surface => self.ds.change_surface_interferences(g, |l| l.push(i.clone())),
            Kind::Curve => self.ds.change_curve_interferences(g, |l| l.push(i.clone())),
            _ => {}
        }
    }

    /// `StoreInterference(I, S)`.
    pub fn store_interference_on_shape(&self, i: &HInterference, s: &Shape) -> Result<()> {
        if !self.ds.has_shape(s, true) {
            return Err(Error::Program("StoreInterference on shape out of DS"));
        }
        self.ds.add_shape_interference(s, i.clone());
        self.store_on_geometry(i);
        Ok(())
    }

    /// `StoreInterference(I, IS)`.
    pub fn store_interference_on_index(&self, i: &HInterference, is: i32) -> Result<()> {
        if is < 1 || is > self.ds.nb_shapes() {
            return Err(Error::Program("StoreInterference on index out of DS"));
        }
        self.ds.change_shape_interferences(is, |l| l.push(i.clone()))?;
        self.store_on_geometry(i);
        Ok(())
    }

    /// `StoreInterferences(LI, IS)`.
    pub fn store_interferences_on_index(&self, li: &[HInterference], is: i32) -> Result<()> {
        self.ds.change_shape_interferences(is, |l| l.extend_from_slice(li))?;
        li.iter().for_each(|i| self.store_on_geometry(i));
        Ok(())
    }

    /// `StoreInterferences(LI, S)`.
    pub fn store_interferences_on_shape(&self, li: &[HInterference], s: &Shape) {
        self.ds.change_shape_interferences_of(s, |l| l.extend_from_slice(li));
        li.iter().for_each(|i| self.store_on_geometry(i));
    }

    /// `ClearStoreInterferences(LI, IS)`.
    pub fn clear_store_interferences_on_index(&self, li: &[HInterference], is: i32) -> Result<()> {
        self.ds.change_shape_interferences(is, |l| l.clear())?;
        self.store_interferences_on_index(li, is)
    }

    /// `ClearStoreInterferences(LI, S)`.
    pub fn clear_store_interferences_on_shape(&self, li: &[HInterference], s: &Shape) {
        self.ds.change_shape_interferences_of(s, |l| l.clear());
        self.store_interferences_on_shape(li, s);
    }
}
