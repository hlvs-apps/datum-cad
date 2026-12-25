// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder.{hxx,cxx}`: the class, its construction, and `Compute`.

use std::rc::Rc;

use occt_blend::blend_func::SectionShape;
use occt_blend::chfids::{
    ChFiDSCommonPoint, ChFiDSFaceInterference, ChFiDSMap, ChFiDSRegul, ChFiDSStripeMap, ChFiDSSurfData, ChamfMode,
    ErrorStatus, HSpine, HStripe, HSurfData, State as ChFiDSState,
};
use occt_blend::linear::{std_max, std_min};
use occt_brepbuilder2::brep_lib::same_parameter::same_parameter_shape;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{HCurve, HSurface, Shape as GeomAbsShape};
use occt_gp::{precision, Pnt2d};
use occt_shapefix::shapefix;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Builder as BRepBuilder, Explorer, IndexedDataMapOfShape, Shape, ShapeEnum, State, Vertex};
use occt_topopebrep::ds::{Curve, CurveExplorer, DataStructure, HDataStructure, Kind, PointIterator};
use occt_topopebrep::HBuilder;

use super::builder_0::{
    compute_arete, fil_ds, index_of_surf_data, index_point_in_ds, number_of_sharp_edges, stripe_edge_inter,
};
use crate::error::{Error, Result};

/// What the classes below `ChFi3d_Builder` add to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BuilderKind {
    /// `ChFi3d_FilBuilder`, with its `myShape`.
    Fil(SectionShape),
    /// `FilletSurf_InternalBuilder`, a `ChFi3d_FilBuilder` that overrides `PerformSurf`.
    FilletSurf(SectionShape),
    /// `ChFi3d_ChBuilder`, with its `myMode`.
    Ch(ChamfMode),
}

/// `ChFi3d_Builder`: makes the surfaces of fillets or chamfers along the edges of a shape and puts the shape together
/// anew.
///
/// The C++ has an abstract class with `ChFi3d_FilBuilder`, `ChFi3d_ChBuilder` and `FilletSurf_InternalBuilder` below it.
/// Here one struct holds the members of all, and `kind` says which it is. Its functions are spread over one file for
/// each C++ file. A virtual function is dispatched in `builder_not_imp.rs`; the versions of the classes are functions of
/// this struct too, and start with `fil_`, `ch_` and `fillet_surf_`. The other functions of the classes are those of
/// [`super::FilBuilder`], [`super::ChBuilder`] and `fillet_surf::InternalBuilder`, which wrap this struct.
///
/// A function often reads the data structure and calls others that change `self`. Take the handle first:
/// `let hds = self.hds(); let dstr = hds.ds();`. `DStr` of the C++ is this `dstr`.
pub struct Builder {
    pub(crate) kind: BuilderKind,
    pub(crate) tolappangle: f64,
    pub(crate) tolesp: f64,
    pub(crate) tol2d: f64,
    pub(crate) tolapp3d: f64,
    pub(crate) tolapp2d: f64,
    pub(crate) fleche: f64,
    pub(crate) my_conti: GeomAbsShape,
    /// Faces at an edge.
    pub(crate) my_ef_map: ChFiDSMap,
    /// Solids at an edge.
    pub(crate) my_eso_map: ChFiDSMap,
    /// Shells at an edge.
    pub(crate) my_esh_map: ChFiDSMap,
    /// Faces at a vertex.
    pub(crate) my_vf_map: ChFiDSMap,
    /// Edges at a vertex.
    pub(crate) my_ve_map: ChFiDSMap,
    pub(crate) my_ds: Rc<HDataStructure>,
    pub(crate) my_coup: HBuilder,
    pub(crate) my_list_stripe: Vec<HStripe>,
    pub(crate) my_v_data_map: ChFiDSStripeMap,
    pub(crate) my_regul: Vec<ChFiDSRegul>,
    pub(crate) badstripes: Vec<HStripe>,
    pub(crate) badvertices: Vec<Shape>,
    /// The indices of the surfaces made for an edge or a vertex, for `Generated`.
    pub(crate) my_evi_map: IndexedDataMapOfShape<Vec<i32>>,
    pub(crate) my_edge_first_face: IndexedDataMapOfShape<Shape>,
    pub(crate) done: bool,
    pub(crate) hasresult: bool,
    pub(crate) my_shape: Shape,
    pub(crate) angular: f64,
    pub(crate) my_generated: Vec<Shape>,
    pub(crate) my_shape_result: Shape,
    pub(crate) bad_shape: Shape,
    /// Without the faults of OCCT that DEPARTURES.md names. The operations of `BRepFilletAPI` ask for that.
    pub(crate) repaired: bool,
}

/// So many pieces a repaired builder allows a surface to have along its edge.
pub(crate) const MOST_PIECES: i32 = 1000;

/// So many steps a repaired builder allows a walk along an edge to have.
pub(crate) const MOST_STEPS: f64 = 100_000.0;

/// `Bind(K, I)` of a data map: takes the place of what the map has for the key.
pub(crate) fn bind<V>(map: &mut IndexedDataMapOfShape<V>, key: &Shape, item: V) {
    match map.change_seek(key) {
        Some(old) => *old = item,
        None => {
            map.add(key, item);
        }
    }
}

/// The geometry of a surface of the data structure.
pub(crate) fn surface_in_ds(dstr: &DataStructure, i: i32) -> Result<HSurface> {
    dstr.surface(i).surface().cloned().ok_or(Error::NoSuchObject("TopOpeBRepDS_DataStructure::Surface"))
}

/// `Fi.PCurveOnSurf()->Value(Fi.Parameter(IsFirst))`.
pub(crate) fn end_on_surf(fi: &ChFiDSFaceInterference, is_first: bool) -> Result<Pnt2d> {
    let pc = fi.p_curve_on_surf().ok_or(Error::NoSuchObject("ChFiDS_FaceInterference::PCurveOnSurf"))?;
    Ok(pc.value(fi.parameter(is_first))?)
}

/// `S->SetOfSurfData()->Sequence().Value(I)`. `PerformMoreThreeCorner` may ask for a surface that it has taken out before:
/// OCCT gives another one then and makes a damaged body; here it is an error.
pub(crate) fn surf_data_at(seq: &[HSurfData], i: i32) -> Result<HSurfData> {
    let i = usize::try_from(i).ok().and_then(|i| i.checked_sub(1));
    i.and_then(|i| seq.get(i)).cloned().ok_or(Error::OutOfRange("ChFiDS_Stripe::SetOfSurfData"))
}

/// `St->Spine()`.
pub(crate) fn spine_of(st: &HStripe) -> Result<HSpine> {
    st.get().spine().cloned().ok_or(Error::NoSuchObject("ChFiDS_Stripe::Spine"))
}

/// The data of the surface that lies at a vertex, and whether the vertex is at its start.
pub(crate) fn surf_data_of_vertex(vtx: &Vertex, stripe: &HStripe) -> Result<(Rc<ChFiDSSurfData>, bool)> {
    let mut sens = 0;
    let num = index_of_surf_data(vtx, stripe, &mut sens)?;
    Ok((surf_data_at(stripe.get().set_of_surf_data(), num)?.get(), sens == 1))
}

/// Gives a stripe a degenerated edge at one end: from the points `cv1` and `cv2`, which lie at one place, and the ends of
/// the pcurves of `fd`. `ivtx` is the index of the point.
pub(crate) fn degenerated_end(
    stripe: &HStripe,
    [cv1, cv2]: [&ChFiDSCommonPoint; 2],
    fd: &ChFiDSSurfData,
    isfirst: bool,
    ivtx: i32,
    dstr: &DataStructure,
    c3d: &mut Option<HCurve>,
    pcurv: &mut Option<HCurve2d>,
    tol3d: f64,
    tol2d: f64,
) -> Result<()> {
    let v_on_s1 = end_on_surf(fd.interference_on_s1(), isfirst)?;
    let v_on_s2 = end_on_surf(fd.interference_on_s2(), isfirst)?;
    let (mut pardeb, mut parfin, mut tolreached) = (0.0, 0.0, 0.0);
    compute_arete(
        cv1,
        &v_on_s1,
        cv2,
        &v_on_s2,
        &surface_in_ds(dstr, fd.surf())?,
        c3d,
        pcurv,
        &mut pardeb,
        &mut parfin,
        tol3d,
        tol2d,
        &mut tolreached,
        0,
    )?;
    let icurv = dstr.add_curve(&mut Curve::new(c3d.clone(), tolreached, false));
    stripe.change(|s| {
        s.set_curve(icurv, isfirst);
        s.set_parameters(isfirst, pardeb, parfin);
        *s.change_p_curve(isfirst) = pcurv.clone();
        s.set_index_point(ivtx, isfirst, 1);
        s.set_index_point(ivtx, isfirst, 2);
    });
    Ok(())
}

/// Does the stripe have no width at this end?
pub(crate) fn is_degenerated(fd: &ChFiDSSurfData, isfirst: bool) -> bool {
    fd.vertex(isfirst, 1).point().is_equal(fd.vertex(isfirst, 2).point(), 0.0)
}

/// What the C++ catches as `Standard_Failure`. A function without a port is none.
fn caught(e: Error) -> Result<()> {
    match e {
        Error::NotImplemented(_) => Err(e),
        _ => Ok(()),
    }
}

/// The keys of an `NCollection_Map<int>` in the order of its iterator: by the buckets, which hold the last key first.
fn in_order_of_map(keys: &[i32]) -> Vec<i32> {
    /// The start of the table of `NCollection_Primes`.
    const PRIMES: [usize; 7] = [101, 1009, 2003, 5003, 10007, 20011, 37003];
    let put = |buckets: &mut Vec<Vec<i32>>, k: i32| {
        let i = k as usize % buckets.len();
        buckets[i].insert(0, k);
    };
    let mut buckets: Vec<Vec<i32>> = Vec::new();
    let mut size = 0;
    for &k in keys {
        if size == 0 || size > buckets.len() {
            let more = PRIMES.iter().copied().find(|&p| p > size).unwrap_or(size + 1);
            let old = std::mem::replace(&mut buckets, vec![Vec::new(); more]);
            old.into_iter().flatten().for_each(|k| put(&mut buckets, k));
        }
        if !buckets.iter().any(|b| b.contains(&k)) {
            put(&mut buckets, k);
            size += 1;
        }
    }
    buckets.into_iter().flatten().collect()
}

/// `CompleteDS`, ChFi3d_Builder.cxx line 80: the wires of the edges and the shells of the faces that have geometry, and
/// the ranges of the curves.
pub(crate) fn complete_ds(dstr: &DataStructure, s: &Shape) -> Result<()> {
    let mut map_ew = ChFiDSMap::new();
    let mut map_fs = ChFiDSMap::new();
    map_ew.fill(s, ShapeEnum::Edge, ShapeEnum::Wire);
    map_fs.fill(s, ShapeEnum::Face, ShapeEnum::Shell);

    let mut exp_e = Explorer::find(s, ShapeEnum::Edge);
    while exp_e.more() {
        occt_parallel::tick();
        let e = exp_e.current();
        if dstr.has_geometry(e) {
            for wire_anc in map_ew.find_from_key(e)? {
                dstr.add_shape(wire_anc);
            }
        }
        exp_e.next();
    }

    let mut exp_f = Explorer::find(s, ShapeEnum::Face);
    while exp_f.more() {
        occt_parallel::tick();
        let f = exp_f.current();
        if dstr.has_geometry(f) {
            for shell_anc in map_fs.find_from_key(f)? {
                dstr.add_shape(shell_anc);
            }
        }
        exp_f.next();
    }

    // set the range on the DS Curves
    for ic in 1..=dstr.nb_curves() {
        let (mut parmin, mut parmax) = (f64::MAX, f64::MIN);
        let mut it = PointIterator::new(&dstr.curve_interferences(ic));
        while it.more() {
            occt_parallel::tick();
            let par = it.parameter()?;
            parmin = std_min(parmin, par);
            parmax = std_max(parmax, par);
            it.next();
        }
        dstr.change_curve(ic, |c| c.set_range(parmin, parmax));
    }
    Ok(())
}

/// The part of `Compute` that raises the tolerances: those of the vertices and points at a curve to that of the curve, and
/// that of a curve without geometry to those of its ends.
fn adjust_tolerances(hds: &HDataStructure) -> Result<()> {
    let dstr = hds.ds();
    let mut cex = CurveExplorer::new(dstr, true)?;
    while cex.more() {
        occt_parallel::tick();
        let c = cex.curve()?;
        let degen = c.curve().is_none();
        let mut tolc = if degen { 0.0 } else { c.tolerance() };
        let ic = cex.index();
        let mut it = hds.curve_points(ic);
        while let Some(ii) = it.value().map(|h| h.get()) {
            occt_parallel::tick();
            it.next();
            if ii.as_curve_point().is_none() {
                continue;
            }
            let gi = ii.geometry();
            match ii.geometry_type() {
                Kind::Vertex => {
                    let v = topods::vertex(&hds.shape(gi, true))?;
                    if v.is_null() {
                        return Err(Error::NoSuchObject("TopOpeBRepDS_HDataStructure::Shape"));
                    }
                    let mut tolv = brep_tool::tolerance_vertex(&v);
                    if tolv > 0.0001 {
                        tolv += 0.0003;
                        if tolc < tolv {
                            tolc = tolv + 0.00001;
                        }
                    }
                    if degen && tolc < tolv {
                        tolc = tolv;
                    } else if tolc > tolv {
                        BRepBuilder.update_vertex_tol(&v, tolc)?;
                    }
                }
                Kind::Point => {
                    let tolp = dstr.point(gi)?.tolerance();
                    if degen && tolc < tolp {
                        tolc = tolp;
                    } else if tolc > tolp {
                        dstr.change_point(gi, |p| p.set_tolerance(tolc))?;
                    }
                }
                _ => {}
            }
        }
        if degen {
            dstr.change_curve(ic, |c| c.set_tolerance(tolc));
        }
        cex.next()?;
    }
    Ok(())
}

impl Builder {
    /// Without the faults of OCCT that DEPARTURES.md names, or as OCCT does it.
    pub fn repair(&mut self, on: bool) {
        self.repaired = on;
    }

    /// `myShape`: the body that gets the fillets.
    pub fn given_shape(&self) -> &Shape {
        &self.my_shape
    }

    /// `ChFi3d_Builder::ExtentAnalyse`, ChFi3d_Builder.cxx line 144.
    pub fn extent_analyse(&mut self) -> Result<()> {
        for iv in 1..=self.my_v_data_map.extent() {
            let stripes = self.my_v_data_map.find_from_index(iv)?.to_vec();
            let vtx = self.my_v_data_map.find_key(iv)?;
            let nbedges = number_of_sharp_edges(&vtx, &self.my_ve_map, &self.my_ef_map)?;
            match stripes.as_slice() {
                [only] => self.extent_one_corner(&vtx, only)?,
                [_, _] if nbedges <= 3 => self.extent_two_corner(&vtx, &stripes)?,
                [_, _, _] if nbedges <= 3 => self.extent_three_corner(&vtx, &stripes)?,
                _ => {}
            }
        }
        Ok(())
    }

    /// `ChFi3d_Builder::Compute`, ChFi3d_Builder.cxx line 178.
    pub fn compute(&mut self) -> Result<()> {
        self.update_tolesp()?;

        if self.my_list_stripe.is_empty() {
            return Err(Error::Construction("There are no suitable edges for chamfer or fillet"));
        }

        self.reset()?;
        self.my_ds = HDataStructure::new();
        let hds = self.hds();
        let dstr = hds.ds();
        self.done = true;
        self.hasresult = false;

        self.fill_vertices()?;
        self.perform_stripes()?;

        // construct fillets on each vertex + feed the Ds
        if self.done {
            for j in 1..=self.my_v_data_map.extent() {
                if let Err(e) = self.perform_fillet_on_vertex(j) {
                    caught(e)?;
                    self.badvertices.push(self.my_v_data_map.find_key(j)?.into_shape());
                    self.hasresult = false;
                    self.done = true;
                }
                if !self.done {
                    self.badvertices.push(self.my_v_data_map.find_key(j)?.into_shape());
                }
                self.done = true;
            }
            if !self.hasresult {
                self.done = self.badvertices.is_empty();
            }
        }

        let mut ind_so = Vec::new();
        let mut expso = Explorer::find(&self.my_shape, ShapeEnum::Solid);
        while expso.more() {
            occt_parallel::tick();
            ind_so.push(dstr.add_shape(expso.current()));
            expso.next();
        }
        let mut expsh = Explorer::new(&self.my_shape, ShapeEnum::Shell, ShapeEnum::Solid);
        while expsh.more() {
            occt_parallel::tick();
            ind_so.push(dstr.add_shape(expsh.current()));
            expsh.next();
        }
        let map_ind_so = in_order_of_map(&ind_so);

        if self.done {
            let list_stripe = self.my_list_stripe.clone();
            for (i1, st) in list_stripe.iter().enumerate() {
                // First we'll check ain't there intersections between fillets. Do not twice intersect the stripes
                for check_stripe in &list_stripe[i1 + 1..] {
                    if let Err(e) = stripe_edge_inter(st, check_stripe, dstr, self.tol2d) {
                        caught(e)?;
                        self.badstripes.push(st.clone());
                        self.hasresult = false;
                        self.done = false;
                        break;
                    }
                }
                let solidindex = st.get().solid_index();
                fil_ds(solidindex, st, dstr, &mut self.my_regul, self.tolapp3d, self.tol2d)?;
                if !self.done {
                    break;
                }
            }

            if self.done {
                complete_ds(dstr, &self.my_shape)?;
                adjust_tolerances(&hds)?;
                self.reconstruct(&hds, &map_ind_so)?;
                // Regularities are coded after cutting.
                self.set_regul()?;
            }
        }

        // Inspect the new faces to provide sameparameter if it is necessary
        if self.is_done() {
            let same_par_tol = precision::confusion();
            for i_f in 1..=self.my_ds.nb_surfaces() {
                for f in self.my_coup.new_faces(i_f)?.to_vec() {
                    same_parameter_shape(&f, same_par_tol, true)?;
                    shapefix::same_parameter(&f, false, same_par_tol, None)?;
                }
            }
        }
        Ok(())
    }

    /// The part of `Compute` that finds the contours at each vertex, and makes them longer where a corner needs it.
    pub(crate) fn fill_vertices(&mut self) -> Result<()> {
        // filling of myVDatatMap
        for st in &self.my_list_stripe.clone() {
            for isfirst in [true, false] {
                let sp = spine_of(st)?.get();
                let status = sp.status(isfirst);
                let v = if isfirst { sp.first_vertex()? } else { sp.last_vertex()? };
                if status as i32 <= ChFiDSState::BreakPoint as i32 {
                    self.my_v_data_map.add(&v, st);
                } else if status == ChFiDSState::FreeBoundary {
                    self.extent_one_corner(&v, st)?;
                }
            }
        }
        // preanalysis to evaluate the extensions.
        self.extent_analyse()
    }

    /// The part of `Compute` that makes the surfaces along each contour. A contour that fails goes to the bad ones.
    pub(crate) fn perform_stripes(&mut self) -> Result<()> {
        // Construction of the stripe of fillet on each stripe.
        for st in &self.my_list_stripe.clone() {
            let spine = spine_of(st)?;
            spine.change(|s| s.set_error_status(ErrorStatus::Ok));
            if let Err(e) = self.perform_set_of_surf(&mut st.clone(), false) {
                caught(e)?;
                self.badstripes.push(st.clone());
                self.done = true;
                if spine.get().error_status() == ErrorStatus::Ok {
                    spine.change(|s| s.set_error_status(ErrorStatus::Error));
                }
            }
            if !self.done {
                self.badstripes.push(st.clone());
            }
            self.done = true;
        }
        self.done = self.badstripes.is_empty();
        Ok(())
    }

    /// The part of `Compute` that makes the new solids.
    fn reconstruct(&mut self, hds: &Rc<HDataStructure>, map_ind_so: &[i32]) -> Result<()> {
        let dstr = hds.ds();
        let b1 = BRepBuilder;
        self.my_coup.perform(hds)?;
        for &indsol in map_ind_so {
            self.my_coup.merge_solid(&dstr.shape(indsol, true), State::In)?;
        }

        for i in 1..=dstr.nb_shapes() {
            let s = dstr.shape(i, true);
            // A shape that is not kept is null, and the C++ asks a null shape for its type.
            if s.is_null() {
                return Err(Error::NoSuchObject("TopOpeBRepDS_DataStructure::Shape"));
            }
            if s.shape_type() != ShapeEnum::Edge || !self.my_coup.is_split(&s, State::In) {
                continue;
            }
            for new_e in self.my_coup.splits(&s, State::In) {
                let tole = brep_tool::tolerance_edge(&topods::edge(new_e)?);
                let mut exv = Explorer::find(new_e, ShapeEnum::Vertex);
                while exv.more() {
                    occt_parallel::tick();
                    let v = topods::vertex(exv.current())?;
                    if tole > brep_tool::tolerance_vertex(&v) {
                        b1.update_vertex_tol(&v, tole)?;
                    }
                    exv.next();
                }
            }
        }

        let result = b1.make_compound().into_shape();
        for &indsol in map_ind_so {
            let curshape = dstr.shape(indsol, true);
            let merged = self.my_coup.merged(&curshape, State::In);
            if merged.is_empty() {
                b1.add(&result, &curshape)?;
            }
            for m in merged {
                // If the old type of Shape is Shell, Shell is placed instead of Solid.
                // However there is a problem for compound of open Shell.
                if !self.hasresult && curshape.shape_type() == ShapeEnum::Shell {
                    let expsh2 = Explorer::find(m, ShapeEnum::Shell);
                    if !expsh2.more() {
                        return Err(Error::NoSuchObject("TopExp_Explorer::Current"));
                    }
                    b1.add(&result, expsh2.current())?;
                } else {
                    b1.add(&result, m)?;
                }
            }
        }
        if !self.hasresult {
            self.my_shape_result = result;
        } else {
            self.done = false;
            self.bad_shape = result;
        }
        Ok(())
    }

    /// `ChFi3d_Builder::PerformSingularCorner`, ChFi3d_Builder.cxx line 682: loads the vertex and the degenerated edges.
    pub fn perform_singular_corner(&mut self, index: i32) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        let vtx = self.my_v_data_map.find_key(index)?;

        let mut ivtx = 0;
        for (i, stripe) in self.my_v_data_map.find_from_index(index)?.iter().enumerate() {
            // SurfData concerned and its CommonPoints,
            let (fd, isfirst) = surf_data_of_vertex(&vtx, stripe)?;
            // Is it always degenerated ?
            if is_degenerated(&fd, isfirst) {
                // if yes the vertex is stored in the stripe
                // and the edge at end is created
                if i == 0 {
                    ivtx = index_point_in_ds(fd.vertex(isfirst, 1), dstr)?;
                }
                let cv = [fd.vertex(isfirst, 1), fd.vertex(isfirst, 2)];
                let (mut c3d, mut pcurv) = (None, None);
                let (tol3d, tol2d) = (self.tolapp3d, self.tolapp2d);
                degenerated_end(stripe, cv, &fd, isfirst, ivtx, dstr, &mut c3d, &mut pcurv, tol3d, tol2d)?;
            }
        }
        Ok(())
    }

    /// `ChFi3d_Builder::PerformFilletOnVertex`, ChFi3d_Builder.cxx line 759.
    pub fn perform_fillet_on_vertex(&mut self, index: i32) -> Result<()> {
        let vtx = self.my_v_data_map.find_key(index)?;
        let stripes = self.my_v_data_map.find_from_index(index)?.to_vec();

        let mut nondegenere = true;
        let mut toujoursdegenere = true;
        let mut isfirst = false;
        let mut sp = None;
        for stripe in &stripes {
            sp = Some(spine_of(stripe)?);
            // SurfData and its CommonPoints,
            let fd;
            (fd, isfirst) = surf_data_of_vertex(&vtx, stripe)?;
            // Is it always degenerated ?
            if is_degenerated(&fd, isfirst) {
                nondegenere = false;
            } else {
                toujoursdegenere = false;
            }
        }
        let i = stripes.len() as i32;

        // calcul du nombre de faces = nombre d'aretes
        let nba = number_of_sharp_edges(&vtx, &self.my_ve_map, &self.my_ef_map)?;

        if nondegenere {
            // Normal processing
            match i {
                1 => {
                    if sp.is_some_and(|sp| sp.get().status(isfirst) == ChFiDSState::FreeBoundary) {
                        return Ok(());
                    }
                    if nba > 3 {
                        self.perform_intersection_at_end(index)
                    } else if self.more_surfdata(index)? {
                        self.perform_more_surfdata(index)
                    } else {
                        self.perform_one_corner(index, false)
                    }
                }
                2 if nba <= 3 => self.perform_two_corner(index),
                3 if nba <= 3 => self.perform_three_corner(index),
                _ => self.perform_more_three_corner(index, i),
            }
        } else if toujoursdegenere {
            // Single case processing
            self.perform_singular_corner(index)
        } else {
            self.perform_more_three_corner(index, i) // Last chance...
        }
    }

    /// `ChFi3d_Builder::Reset`, ChFi3d_Builder.cxx line 924.
    pub fn reset(&mut self) -> Result<()> {
        self.done = false;
        self.my_v_data_map.clear();
        self.my_regul.clear();
        self.my_evi_map.clear();
        self.badstripes.clear();
        self.badvertices.clear();

        self.my_list_stripe.retain(|st| st.get().spine().is_some());
        for st in &self.my_list_stripe {
            st.change(|s| s.reset())?;
        }
        Ok(())
    }

    /// `ChFi3d_Builder::Generated`, ChFi3d_Builder.cxx line 950.
    pub fn generated(&mut self, eou_v: &Shape) -> Result<Vec<Shape>> {
        self.my_generated.clear();
        if eou_v.is_null() || !matches!(eou_v.shape_type(), ShapeEnum::Edge | ShapeEnum::Vertex) {
            return Ok(Vec::new());
        }
        if let Some(l) = self.my_evi_map.seek(eou_v) {
            for &i in l {
                self.my_generated.extend_from_slice(self.my_coup.new_faces(i)?);
            }
        }
        Ok(self.my_generated.clone())
    }
}
