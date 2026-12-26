// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPAlgo_PaveFiller_6.cxx` (OCCT 8.0.2), first part: the intersection of faces (`PerformFF`), the section
//! edges (`MakeBlocks`) and the vertices on the intersection curves. The second part is `pave_filler_6_post.rs`.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

use std::collections::{HashMap, HashSet};
use std::sync::OnceLock;

use occt_bnd::BndBox;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_brepbuilder2::brep_lib::find_valid_range;
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_extrema2::brep_bnd;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{CurveType, GeomAdaptorCurve, GeomCurve, HSurface, Surface, SurfaceType};
use occt_gp::{gp, precision, Dir, Pnt, Trsf, Vec3};
use occt_inttools::tools::Tools as IntTools;
use occt_inttools::{Curve3d, FaceFace};
use occt_intss::intsurf::PntOn2S;
use occt_topo::brep::tool as bt;
use occt_topo::nc_map::{IntMap, IntSet};
use occt_topo::{Builder, Edge, Face, IndexedMapOfShape, Location, ShapeEnum, Vertex};

use crate::bopalgo::pave_filler::{GlueEnum, PaveFiller};
use crate::bopalgo::pave_filler_6_post::{append_vertex, Section};
use crate::bopalgo::tools::AlgoToolsBOP;
use crate::bopds::{CoupleOfPaveBlocks, Curve, IndexedPbSet, InterfFF, Pair, Pave, PaveBlockHandle, Point};
use crate::boptools::algo_tools_3d::AlgoTools3D;
use crate::boptools::box_tree::BoxTree;
use crate::boptools::parallel::{is_flat, is_simple_face};
use crate::boptools::AlgoTools;
use crate::error::{Error, Result};
use crate::shape_ext::ShapeExt;

/// `IsPlaneFF`.
fn is_plane_ff(s: &HSurface) -> bool {
    match s.as_ref() {
        Surface::Plane(_) => true,
        Surface::Offset(off) => matches!(off.basis_surface().as_ref(), Surface::Plane(_)),
        Surface::RectangularTrimmed(rts) => matches!(rts.basis_surface().as_ref(), Surface::Plane(_)),
        _ => false,
    }
}

/// The surface of a face with its place, and whether it is a plane.
struct Ground {
    surface: Option<HSurface>,
    location: Location,
    is_plane: bool,
}

impl Ground {
    fn new(f: &Face) -> Self {
        let (surface, location) = bt::surface(f);
        let is_plane = surface.as_ref().is_some_and(is_plane_ff);
        Self { surface, location, is_plane }
    }

    /// `IsClosedFF`: whether the edge is a seam of the surface. Meshes do not lie in the shapes, so a seam that only a
    /// mesh knows is not asked for.
    fn is_seam(&self, e: &Edge) -> bool {
        !self.is_plane && bt::is_closed_on_surface(e, self.surface.as_ref(), &self.location)
    }
}

/// `ToleranceFF`.
fn tolerance_ff(bas1: &BRepAdaptorSurface, bas2: &BRepAdaptorSurface) -> f64 {
    let tol_ff = bas1.tolerance().max(bas2.tolerance());
    let is_ana = |b: &BRepAdaptorSurface| {
        matches!(
            b.get_type(),
            SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus
        )
    };
    if !is_ana(bas1) || !is_ana(bas2) {
        tol_ff.max(5.0e-6)
    } else {
        tol_ff
    }
}

/// What `BOPAlgo_FaceFace` is given.
struct FfTask {
    nf1: i32,
    nf2: i32,
    f1: Face,
    f2: Face,
    box1: BndBox,
    box2: BndBox,
    tol_ff: f64,
    points: Vec<PntOn2S>,
}

struct FfResult {
    tangent_faces: bool,
    /// The curves long enough for an edge, with their boxes; `nb_curves` counts all.
    curves: Vec<(Curve3d, BndBox, f64)>,
    nb_curves: usize,
    points: Vec<Pnt>,
}

/// One vertex's place on a curve, for `FilterPavesOnCurves`.
struct PaveBlockDist {
    pb: PaveBlockHandle,
    square_dist: f64,
    /// Sine of the angle between the way from the vertex to the curve and the curve.
    sin_angle: f64,
    tolerance: f64,
}

impl PaveFiller {
    pub(crate) fn vertex(&self, nv: i32) -> Result<Vertex> {
        self.ds().shape(nv).as_vertex().ok_or(Error::NoSuchObject("BOPDS_DS::Shape: no vertex"))
    }
    pub(crate) fn edge(&self, ne: i32) -> Result<Edge> {
        self.ds().shape(ne).as_edge().ok_or(Error::NoSuchObject("BOPDS_DS::Shape: no edge"))
    }
    pub(crate) fn face(&self, nf: i32) -> Result<Face> {
        self.ds().shape(nf).as_face().ok_or(Error::NoSuchObject("BOPDS_DS::Shape: no face"))
    }

    /// `BOPAlgo_PaveFiller::PerformFF`.
    pub(crate) fn perform_ff(&mut self) -> Result<()> {
        let pairs = {
            let (Some(ds), Some(iter)) = (&self.ds, &mut self.iterator) else {
                return Ok(());
            };
            iter.collect_pairs(ds, ShapeEnum::Face, ShapeEnum::Face)
        };
        // The faces to bring up to date: those that meet others, and those that something was found on before.
        let mut mi_fence = IntSet::new();
        for &(nf1, nf2) in &pairs {
            mi_fence.insert(nf1);
            mi_fence.insert(nf2);
        }
        for i in 0..self.ds().nb_source_shapes() as i32 {
            let si = self.ds().shape_info(i);
            if si.shape_type() == ShapeEnum::Face && si.has_reference() {
                mi_fence.insert(i);
            }
        }
        self.ds_mut().update_face_info_on_set(&mi_fence);
        self.ds_mut().update_face_info_in_set(&mi_fence);
        if pairs.is_empty() {
            return Ok(());
        }

        let approx = self.section_attribute.approximation;
        let (c2d1, c2d2) = (self.section_attribute.pcurve_on_s1, self.section_attribute.pcurve_on_s2);
        let approx_tol = 1.0e-7;

        // The new vertices of each pair of edges.
        let mut ee_map: HashMap<Pair, Vec<i32>> = HashMap::new();
        for ee in self.ds().interf_ee() {
            if let Some(nv) = ee.get_index_new() {
                ee_map.entry(Pair::from_indices(ee.index1(), ee.index2())).or_default().push(nv);
            }
        }

        let mut tasks: Vec<FfTask> = Vec::new();
        for (nf1, nf2) in pairs {
            let mut nothing = InterfFF::default();
            nothing.set_indices(nf1, nf2);
            if self.glue != GlueEnum::Off {
                self.ds_mut().change_interf_ff().push(nothing);
                continue;
            }
            let (f1, f2) = (self.face(nf1)?, self.face(nf2)?);
            let bas1 = self.context.surface_adaptor(&f1)?.clone();
            let bas2 = self.context.surface_adaptor(&f2)?.clone();
            let planes = [&bas1, &bas2].map(|b| b.get_type() == SurfaceType::Plane);
            if planes == [true, true] && !self.check_planes(nf1, nf2) {
                self.ds_mut().change_interf_ff().push(nothing);
                continue;
            }
            let (moved1, moved2, shift) = if planes == [true, true] {
                (f1.clone(), f2.clone(), 0.0)
            } else {
                self.shift_to_seam(&f1, &f2, &ee_map)?
            };
            let points = self.get_ef_pnts(nf1, nf2)?;
            tasks.push(FfTask {
                nf1,
                nf2,
                f1: moved1,
                f2: moved2,
                box1: *self.ds().shape_info(nf1).bnd_box(),
                box2: *self.ds().shape_info(nf2).bnd_box(),
                tol_ff: shift.max(tolerance_ff(&bas1, &bas2)),
                points,
            });
        }

        // The largest vertex of each face, looked for when it is first asked for. (OCCT does so for every pair: for a plate
        // with a thousand holes that took longer than the crossings.)
        let largest: HashMap<i32, OnceLock<f64>> =
            tasks.iter().flat_map(|t| [t.nf1, t.nf2]).map(|nf| (nf, OnceLock::new())).collect();
        let largest_vertex = |nf: i32, f: &Face| {
            *largest[&nf].get_or_init(|| {
                let _aside = occt_parallel::work::Aside::begin();
                bt::max_tolerance(f.as_shape(), ShapeEnum::Vertex)
            })
        };

        let (fuzz, as_occt) = (self.options.fuzzy_value(), self.is_as_occt);
        let simple = |a: &Face, b: &Face| is_flat(a) && is_simple_face(b);
        let long = !tasks.iter().all(|t| simple(&t.f1, &t.f2) || simple(&t.f2, &t.f1));
        let results = occt_inttools::context::map_mut(
            self.options.run_parallel(),
            long,
            &mut tasks,
            &mut self.context,
            |ctx, _, task| -> Result<FfResult> {
                let mut ff = FaceFace::new();
                ff.set_as_occt(as_occt);
                ff.set_list(std::mem::take(&mut task.points));
                ff.set_parameters(approx, c2d1, c2d2, approx_tol);
                ff.set_fuzzy_value(fuzz);
                // Faces far from the origin are intersected near it.
                let trsf = AlgoToolsBOP::trsf_to_point(&task.box1, &task.box2);
                match &trsf {
                    Some(t) => {
                        let l = Location::new(t);
                        ff.perform(&task.f1.moved(&l), &task.f2.moved(&l), ctx)?;
                    }
                    None => ff.perform(&task.f1, &task.f2, ctx)?,
                }
                if !ff.is_done() {
                    return Err(Error::NotDone("IntTools_FaceFace"));
                }
                ff.prepare_lines3d(false)?;
                // Without a move too: gp_Ax2::Transform computes the main direction of a conic again.
                ff.transform(&trsf.map_or(Ok(Trsf::default()), |t| t.inverted())?)?;
                let lines = ff.lines()?;
                let mut box_expand = task.tol_ff;
                if !lines.is_empty() {
                    // The curve may extend beyond the box of the face by the size of its vertices.
                    box_expand += largest_vertex(task.nf1, &task.f1).max(largest_vertex(task.nf2, &task.f2));
                }
                let mut curves = Vec::with_capacity(lines.len());
                for ic in lines {
                    let mut bx = BndBox::new();
                    if IntTools::check_curve(ic, &mut bx)? {
                        bx.enlarge(box_expand);
                        curves.push((ic.clone(), bx, ic.tolerance().max(task.tol_ff)));
                    }
                }
                Ok(FfResult {
                    tangent_faces: ff.tangent_faces(),
                    curves,
                    nb_curves: lines.len(),
                    points: ff.points().iter().map(|p| *p.p1().pnt()).collect(),
                })
            },
        );

        for (task, res) in tasks.iter().zip(results) {
            let mut ff = InterfFF::default();
            ff.set_indices(task.nf1, task.nf2);
            let res = match res {
                Ok(res) => res,
                Err(e) => {
                    self.ds_mut().change_interf_ff().push(ff);
                    self.fail_at_pair(task.nf1, task.nf2, &e);
                    continue;
                }
            };
            if res.nb_curves > 0 || !res.points.is_empty() {
                self.ds_mut().add_interf(task.nf1, task.nf2);
            }
            ff.set_tangent_faces(res.tangent_faces);
            ff.init(res.nb_curves, res.points.len());
            for (curve, bx, tol) in res.curves {
                let mut nc = Curve::new();
                nc.set_curve(curve);
                nc.set_box(bx);
                nc.set_tolerance(tol);
                ff.change_curves().push(nc);
            }
            for pnt in res.points {
                let mut np = Point::new();
                np.set_pnt(pnt);
                ff.change_points().push(np);
            }
            self.ds_mut().change_interf_ff().push(ff);
        }
        Ok(())
    }

    /// The part of `PerformFF` that moves a face whose seam crosses an edge of the other face a little beside it, so
    /// that the intersection line goes through the vertex between the two. The faces, and how far one was moved.
    fn shift_to_seam(&mut self, f1: &Face, f2: &Face, ee_map: &HashMap<Pair, Vec<i32>>) -> Result<(Face, Face, f64)> {
        let (mut shifted1, mut shifted2, mut shift) = (f1.clone(), f2.clone(), 0.0);
        let edges = |f: &Face| -> Vec<Edge> {
            let wires = f.as_shape().children(true, true);
            wires.iter().flat_map(|w| w.children(true, true)).filter_map(|e| e.as_edge()).collect()
        };
        let (ground1, ground2) = (Ground::new(f1), Ground::new(f2));
        let (edges1, edges2) = (edges(f1), edges(f2));
        let seams2: Vec<bool> = edges2.iter().map(|e| ground2.is_seam(e)).collect();
        if ee_map.is_empty() {
            return Ok((shifted1, shifted2, shift));
        }
        for e1 in &edges1 {
            let (ne1, closed1) = (self.ds().index(e1.as_shape()), ground1.is_seam(e1));
            for (e2, &closed2) in edges2.iter().zip(&seams2) {
                if !closed1 && !closed2 {
                    continue;
                }
                let ne2 = self.ds().index(e2.as_shape());
                let Some(vertices) = ee_map.get(&Pair::from_indices(ne1, ne2)) else {
                    continue;
                };
                let mut found = false;
                for &nv in vertices {
                    let v = self.vertex(nv)?;
                    let p = bt::pnt(&v);
                    let mut nearest = |e: &Edge| -> Result<Option<Pnt>> { Ok(self.context.nearest_on_edge(&p, e)?) };
                    let (p1, p2) = (nearest(e1)?, nearest(e2)?);
                    if p1.is_none() && p2.is_none() {
                        continue;
                    }
                    let (p1, p2) = (p1.unwrap_or(p), p2.unwrap_or(p));
                    let dist = p1.distance(&p2);
                    if dist > bt::tolerance_vertex(&v) {
                        let mut t = Trsf::default();
                        t.set_translation(&if closed1 { Vec3::from_points(&p1, &p2) } else { Vec3::from_points(&p2, &p1) });
                        let shifted = if closed1 { &mut shifted1 } else { &mut shifted2 };
                        *shifted = shifted.moved(&Location::new(&t));
                        shift = dist;
                        found = true;
                    }
                }
                if found {
                    return Ok((shifted1, shifted2, shift));
                }
            }
        }
        Ok((shifted1, shifted2, shift))
    }

    /// `BOPAlgo_PaveFiller::CheckPlanes`: whether two planes share two vertices.
    fn check_planes(&mut self, nf1: i32, nf2: i32) -> bool {
        self.ds_mut().change_face_info(nf1);
        self.ds_mut().change_face_info(nf2);
        let ds = self.ds();
        let (Some(fi1), Some(fi2)) = (ds.face_info(nf1), ds.face_info(nf2)) else {
            return false;
        };
        let shared = fi2.vertices_in().iter().chain(fi2.vertices_on().iter());
        shared.filter(|nv| fi1.vertices_in().contains(nv) || fi1.vertices_on().contains(nv)).nth(1).is_some()
    }

    /// `BOPAlgo_PaveFiller::GetEFPnts`: where the edges of either face cross the other, as start points for the
    /// intersection of the two.
    fn get_ef_pnts(&mut self, nf1: i32, nf2: i32) -> Result<Vec<PntOn2S>> {
        let mut mi = IntSet::new();
        self.get_full_shape_map(nf1, &mut mi);
        self.get_full_shape_map(nf2, &mut mi);
        let hits: Vec<(i32, i32, f64)> = self
            .ds()
            .interf_ef()
            .iter()
            .filter(|ef| ef.get_index_new().is_some() && mi.contains(&ef.index1()) && mi.contains(&ef.index2()))
            .map(|ef| (ef.index1(), ef.index2(), ef.common_part().vertex_parameter1()))
            .collect();
        let mut out = Vec::new();
        for (ne, nf_opposite, par) in hits {
            let (e, f_opposite) = (self.edge(ne)?, self.face(nf_opposite)?);
            let nf = if nf_opposite == nf1 { nf2 } else { nf1 };
            let f = self.face(nf)?;
            let point = AlgoTools::point_on_edge(&e, par)?;
            let on_own = match bt::curve_on_surface(&e, &f).0 {
                Some(pc) => {
                    let p2d = pc.value(par)?;
                    Some((p2d.x(), p2d.y()))
                }
                None => self.context.project_point_on_face(&point, &f)?.map(|(u, v, _, _)| (u, v)),
            };
            let on_opposite = self.context.project_point_on_face(&point, &f_opposite)?;
            if let (Some((u1, v1)), Some((u2, v2, _, _))) = (on_own, on_opposite) {
                let mut p = PntOn2S::new();
                if nf == nf1 {
                    p.set_params(u1, v1, u2, v2);
                } else {
                    p.set_params(u2, v2, u1, v1);
                }
                out.push(p);
            }
        }
        Ok(out)
    }

    /// `BOPAlgo_PaveFiller::MakeBlocks`.
    pub(crate) fn make_blocks(&mut self) -> Result<()> {
        if self.glue != GlueEnum::Off || self.ds().interf_ff().is_empty() {
            return Ok(());
        }
        let mut s = Section::default();
        // The pave blocks of edges that take the place of section edges.
        let mut mpb_add: HashSet<u64> = HashSet::new();
        let mut micro_pb = IndexedPbSet::new();
        let mut dm_vlv: IntMap<Vec<i32>> = IntMap::new();
        let mut verts_on_rejected_pb = IndexedMapOfShape::new();

        let nb_ff = self.ds().interf_ff().len();
        let mut order: Vec<usize> = (0..nb_ff).collect();
        let mut i = 0;
        while i < order.len() {
            occt_parallel::tick();
            let cur = order[i];
            let first_time = i < nb_ff;
            i += 1;
            let (nf1, nf2, nb_p, nb_c) = {
                let ff = &self.ds().interf_ff()[cur];
                (ff.index1(), ff.index2(), ff.points().len(), ff.curves().len())
            };
            if nb_p == 0 && nb_c == 0 {
                continue;
            }
            let (f1, f2) = (self.face(nf1)?, self.face(nf2)?);
            let tol_ff = bt::tolerance_face(&f1).max(bt::tolerance_face(&f2));
            self.ds_mut().change_face_info(nf1);
            self.ds_mut().change_face_info(nf2);

            let (mut mv_on_in, mut mv_common) = (IntSet::new(), IntSet::new());
            let (mut mpb_on_in, mut mpb_common) = (IndexedPbSet::new(), HashSet::new());
            self.ds().sub_shapes_on_in(nf1, nf2, &mut mv_on_in, &mut mv_common, &mut mpb_on_in, &mut mpb_common);
            let mut lse = Vec::new();
            self.ds().shared_edges(nf1, nf2, &mut lse);

            // 1. The points where the faces only touch.
            for j in 0..nb_p {
                let p = *self.ds().interf_ff()[cur].points()[j].pnt();
                if !self.is_existing_vertex(&p, tol_ff, &mv_on_in)? {
                    let mut cpb = CoupleOfPaveBlocks::new();
                    // OCCT gives the number of the turn here, which is no number of an interference when a pair of
                    // faces comes for the second time.
                    cpb.set_index_interf(cur as i32);
                    cpb.set_index(j as i32);
                    s.shapes.add(AlgoTools::make_new_vertex_pnt(&p, tol_ff).as_shape(), cpb);
                }
            }

            // 2. The vertices on the curves. For them only the vertices of the edges count, and the shared ones.
            mv_on_in.clear();
            mv_on_in.extend(mv_common.iter().copied());
            for pb in mpb_on_in.iter() {
                let (v1, v2) = pb.borrow().indices();
                mv_on_in.insert(v1);
                mv_on_in.insert(v2);
            }
            let (mut mv_stick, mut mv_ef, mut mi) = (IntSet::new(), IntSet::new(), IntSet::new());
            self.get_stick_vertices(nf1, nf2, &mut mv_stick, &mut mv_ef, &mut mi);

            let mut mv_tol: IntMap<f64> = IntMap::new();
            for j in 0..nb_c {
                self.ds_mut().change_interf_ff()[cur].change_curves()[j].init_pave_block1();
                let all = self.ds().interf_ff()[cur].curves().to_vec();
                self.put_paves_on_curve(&mv_on_in, &mv_common, &all, j, &mi, &mv_ef, &mut mv_tol, &mut dm_vlv)?;
            }
            // The curves share their pave blocks with the data structure, so these copies stay up to date.
            let vnc = self.ds().interf_ff()[cur].curves().to_vec();
            self.filter_paves_on_curves(&vnc, &mv_tol)?;

            let mut dmbv: IntMap<Vec<i32>> = IntMap::new();
            let mut mv_bounds = IntSet::new();
            for (j, nc) in vnc.iter().enumerate() {
                self.put_stick_paves_on_curve(&f1, &f2, &mi, &vnc, nc, &mv_stick, &mut mv_tol, &mut dm_vlv)?;
                if nb_c == 1 {
                    self.put_ef_paves_on_curve(&vnc, nc, &mi, &mv_ef, &mut mv_tol, &mut dm_vlv)?;
                }
                if nc.curve().has_bounds() {
                    let lbv = self.put_bound_pave_on_curve(&f1, &f2, nc)?;
                    if !lbv.is_empty() {
                        mv_bounds.extend(lbv.iter().copied());
                        dmbv.insert(j as i32, lbv);
                    }
                }
            }
            for nc in &vnc {
                self.put_closing_pave_on_curve(nc)?;
            }

            // 3. The section edges.
            let mut pb_tree = BoxTree::with_capacity(mpb_on_in.len());
            for (ipb, pb) in mpb_on_in.iter().enumerate() {
                let pb = pb.borrow();
                if pb.has_edge() && !self.ds().shape_info(pb.original_edge()).has_flag() {
                    pb_tree.add_bnd(ipb as i32, self.ds().shape_info(pb.edge()).bnd_box())?;
                }
            }
            pb_tree.build();

            let mut is_to_recheck = nb_c > 0 && first_time;
            for (j, nc) in vnc.iter().enumerate() {
                let ic = nc.curve();
                let tol_r3d = nc.tolerance().max(nc.tangential_tolerance());
                let mut lpb = Vec::new();
                nc.pave_block1().borrow_mut().update(&mut lpb, false);
                if !lpb.is_empty() {
                    is_to_recheck = false;
                }
                for pb in lpb {
                    let ((nv1, nv2), (t1, t2)) = (pb.borrow().indices(), pb.borrow().range());
                    if (t1 - t2).abs() < precision::p_confusion() {
                        continue;
                    }
                    if !self.context.is_valid_block_for_faces(t1, t2, ic, &f1, &f2, tol_r3d)? {
                        continue;
                    }
                    if let Some((ne_out, tol_new)) = self.is_existing_shared_edge(&pb, nc, &lse)? {
                        self.update_edge_tolerance(ne_out, tol_new)?;
                        self.update_saved_tolerance(ne_out, tol_new, &mut mv_tol);
                        continue;
                    }
                    let (v1, v2) = (self.vertex(nv1)?, self.vertex(nv2)?);
                    let c3d = ic.curve().ok_or(Error::NoSuchObject("IntTools_Curve::Curve"))?;
                    let has_range = find_valid_range(
                        &GeomAdaptorCurve::new(c3d)?.into(),
                        tol_r3d,
                        t1,
                        &bt::pnt(&v1),
                        tol_r3d.max(bt::tolerance_vertex(&v1)),
                        t2,
                        &bt::pnt(&v2),
                        tol_r3d.max(bt::tolerance_vertex(&v2)),
                    );
                    if has_range.is_none() {
                        // Too short for an edge, but its ends have to become one vertex.
                        if !mv_bounds.contains(&nv1) && !mv_bounds.contains(&nv2) {
                            micro_pb.add(pb);
                            s.vertices.add(v1.as_shape());
                            s.vertices.add(v2.as_shape());
                        }
                        continue;
                    }
                    let found = self.is_existing_pave_block(&pb, nc, tol_r3d, &mpb_on_in, &pb_tree, &mpb_common)?;
                    if let Some((pb_out, mut tol_new)) = found {
                        let (in1, in2) = (self.is_on_or_in(&pb_out, nf1), self.is_on_or_in(&pb_out, nf2));
                        if in1 && in2 {
                            continue;
                        }
                        let ne = pb_out.borrow().edge();
                        let tol_e = bt::tolerance_edge(&self.edge(ne)?);
                        if tol_new < nc.tolerance() {
                            tol_new = nc.tolerance();
                        }
                        if tol_new > tol_e {
                            self.update_edge_tolerance(ne, tol_new)?;
                            self.update_saved_tolerance(ne, tol_new, &mut mv_tol);
                        }
                        s.add_face_of(&pb_out, if in1 { nf2 } else { nf1 });
                        // The section edge is not made: its vertices still have to be met by the other edges.
                        let (nv_out1, nv_out2) = pb_out.borrow().indices();
                        for (nv, v) in [(nv1, &v1), (nv2, &v2)] {
                            if nv != nv_out1 && nv != nv_out2 && !mv_bounds.contains(&nv) {
                                verts_on_rejected_pb.add(v.as_shape());
                            }
                        }
                        if mpb_add.insert(pb_out.id()) {
                            self.prepare_post_treat_ff(cur, j, &pb_out, &mut s)?;
                        }
                        continue;
                    }

                    let es = AlgoTools::make_edge(ic, &v1, t1, &v2, t2, tol_r3d)?;
                    AlgoTools::make_pcurve(
                        &es,
                        &f1,
                        &f2,
                        ic,
                        self.section_attribute.pcurve_on_s1,
                        self.section_attribute.pcurve_on_s2,
                        &mut self.context,
                    )?;
                    self.ds_mut().change_interf_ff()[cur].change_curves()[j].change_pave_blocks().push(pb.clone());
                    let mut cpb = CoupleOfPaveBlocks::new();
                    cpb.set_index_interf(cur as i32);
                    cpb.set_index(j as i32);
                    cpb.set_pave_block1(Some(pb));
                    s.shapes.add(es.as_shape(), cpb);
                    s.vertices.add(v1.as_shape());
                    s.vertices.add(v2.as_shape());
                    mv_tol.remove(&nv1);
                    mv_tol.remove(&nv2);
                    self.process_existing_pave_blocks(cur, j, nf1, nf2, &es, &mpb_on_in, &pb_tree, &mut s, &mut mpb_add)?;
                }
                // The block that held the vertices goes; what stands behind it are the section edges.
                self.ds_mut().change_interf_ff()[cur].change_curves()[j].change_pave_blocks().remove(0);
            }
            if is_to_recheck {
                order.push(cur);
            }

            // 4. The tolerances of vertices that no section edge has used go back to what they were.
            for (&nv, &tol) in &mv_tol {
                let v = self.vertex(nv)?;
                Builder.set_vertex_tolerance(&v, tol);
                let mut bx = BndBox::new();
                brep_bnd::add(v.as_shape(), &mut bx)?;
                bx.set_gap(bx.get_gap() + precision::confusion());
                self.ds_mut().change_shape_info(nv).set_box(bx);
                dm_vlv.remove(&nv);
            }
            self.process_existing_pave_blocks_on_bounds(cur, nf1, nf2, &mpb_on_in, &pb_tree, &dmbv, &mut s, &mut mpb_add)?;
        }

        self.remove_micro_section_edges(&mut s, &mut micro_pb)?;
        let mut dm_new_sd = self.make_sd_vertices_ff(&dm_vlv)?;
        let mut dm_ex_edges = self.post_treat_ff(&s, &mut dm_new_sd, &micro_pb, &verts_on_rejected_pb)?;
        if self.has_errors() {
            return Ok(());
        }
        self.correct_tolerance_of_se()?;
        self.update_face_info(&mut dm_ex_edges, &dm_new_sd, &s)?;
        self.update_pave_blocks(&dm_new_sd)?;
        self.put_se_in_other_faces()
    }

    /// Whether a pave block lies on the bounds of a face or inside it.
    pub(crate) fn is_on_or_in(&self, pb: &PaveBlockHandle, nf: i32) -> bool {
        self.ds().face_info(nf).is_some_and(|fi| fi.pave_blocks_on().contains(pb) || fi.pave_blocks_in().contains(pb))
    }

    /// `UpdateSavedTolerance`.
    fn update_saved_tolerance(&self, ne: i32, tol_new: f64, mv_tol: &mut IntMap<f64>) {
        for nv in self.ds().shape_info(ne).sub_shapes() {
            if let Some(saved) = mv_tol.get_mut(nv).filter(|saved| **saved < tol_new) {
                *saved = tol_new;
            }
        }
    }

    /// `BOPAlgo_PaveFiller::IsExistingVertex`.
    fn is_existing_vertex(&self, p: &Pnt, tol_r3d: f64, mv_on_in: &IntSet) -> Result<bool> {
        let tol_check = tol_r3d + self.options.fuzzy_value();
        let mut bx = BndBox::new();
        bx.add_pnt(p);
        bx.enlarge(tol_r3d);
        for &nv in mv_on_in {
            if !bx.is_out(self.ds().shape_info(nv).bnd_box())
                && AlgoTools::compute_vv_pnt(&self.vertex(nv)?, p, tol_check) == 0
            {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// `BOPAlgo_PaveFiller::IsExistingPaveBlock` with the edges that both faces have: the edge along which the block
    /// runs, and how far off.
    fn is_existing_shared_edge(&mut self, pb: &PaveBlockHandle, nc: &Curve, lse: &[i32]) -> Result<Option<(i32, f64)>> {
        if lse.is_empty() {
            return Ok(None);
        }
        let ((t1, t2), (nv1, nv2)) = (pb.borrow().range(), pb.borrow().indices());
        let tol = bt::tolerance_vertex(&self.vertex(nv1)?).max(bt::tolerance_vertex(&self.vertex(nv2)?));
        let Some(pm) = nc.curve().d0(IntTools::intermediate_point(t1, t2))? else {
            return Ok(None);
        };
        let mut bx = BndBox::new();
        bx.add_pnt(&pm);
        bx.enlarge(tol);
        for &ne in lse.iter().filter(|ne| **ne >= 0) {
            if self.ds().shape_info(ne).bnd_box().is_out(&bx) {
                continue;
            }
            let e = self.edge(ne)?;
            let tol_check = bt::tolerance_edge(&e).max(tol) + self.options.fuzzy_value();
            let (flag, _, dist) = self.context.compute_pe(&pm, tol_check, &e)?;
            if flag == 0 {
                return Ok(Some((ne, dist)));
            }
        }
        Ok(None)
    }

    /// `BOPAlgo_PaveFiller::IsExistingPaveBlock` with the edges on and in the faces: the pave block that the section
    /// edge would double, and the tolerance it needs.
    fn is_existing_pave_block(
        &mut self,
        pb: &PaveBlockHandle,
        nc: &Curve,
        tol_r3d: f64,
        mpb_on_in: &IndexedPbSet,
        pb_tree: &BoxTree,
        mpb_common: &HashSet<PaveBlockHandle>,
    ) -> Result<Option<(PaveBlockHandle, f64)>> {
        let ic = nc.curve();
        let c3d = ic.curve().ok_or(Error::NoSuchObject("IntTools_Curve::Curve"))?.clone();
        let ((t1, t2), (nv11, nv12)) = (pb.borrow().range(), pb.borrow().indices());
        let fuzz = self.options.fuzzy_value();

        let p1 = c3d.d0(t1)?;
        let tol_v11 = bt::tolerance_vertex(&self.vertex(nv11)?);
        let mut box_p1 = BndBox::new();
        box_p1.add_pnt(&p1);
        box_p1.enlarge(tol_v11);
        let selected = pb_tree.select(&box_p1)?;
        if selected.is_empty() {
            return Ok(None);
        }

        let middle = c3d.d1(IntTools::intermediate_point(t1, t2))?;
        let pm = middle.p;
        let mut box_pm = BndBox::new();
        box_pm.add_pnt(&pm);
        let tgt1 = if middle.d1.square_magnitude() > gp::resolution() { Some(middle.d1.normalized()?) } else { None };

        let p2 = c3d.d0(t2)?;
        let tol_v12 = bt::tolerance_vertex(&self.vertex(nv12)?);
        let mut box_p2 = BndBox::new();
        box_p2.add_pnt(&p2);
        box_p2.enlarge(tol_v12);

        let tol_v1 = tol_v11.max(tol_v12) + fuzz;
        let tol_check = tol_r3d + fuzz;
        // How much more tolerance an edge may be given to take the section edge in.
        let max_tol_add = 0.001_f64.min(10.0 * tol_check);

        let mut best: Option<(PaveBlockHandle, f64)> = None;
        for at in selected {
            let cand = mpb_on_in.get(at as usize);
            let (nv21, nv22) = cand.borrow().indices();
            let tol_v21 = bt::tolerance_vertex(&self.vertex(nv21)?);
            let tol_v22 = bt::tolerance_vertex(&self.vertex(nv22)?);
            let tol_v2 = tol_v21.max(tol_v22) + fuzz;
            let ne = cand.borrow().edge();
            let sp = self.edge(ne)?;
            let box_sp = *self.ds().shape_info(ne).bnd_box();

            // 2: the ends are one vertex; 1: they may lie on the edge.
            let mut flag1 = if nv11 == nv21 || nv11 == nv22 { 2 } else { 1 };
            let mut flag2 = if nv12 == nv21 || nv12 == nv22 {
                2
            } else {
                i32::from(!box_sp.is_out(&box_p2))
            };
            if flag2 == 0 {
                continue;
            }
            let mut coeff = 1.0;
            let mut dist_middle = 0.0;
            let mut status = 1;
            let mut real_tol = tol_check;
            if self.ds().is_common_block(cand) {
                real_tol = real_tol.max(tol_v1.max(tol_v2));
                if mpb_common.contains(cand) {
                    real_tol *= 2.0;
                }
            } else if flag1 == 2 && flag2 == 2 && (nv11 == nv12) == (nv21 == nv22) {
                if let Some(tgt1) = &tgt1 {
                    let bac2 = occt_brepadaptor::BRepAdaptorCurve::new(&sp)?;
                    if ic.curve_type()? != CurveType::Line || bac2.get_type() != CurveType::Line {
                        let tol_add = 2.0 * max_tol_add.min(real_tol.max(tol_v1.max(tol_v2)));
                        let (st, t, d) = self.context.compute_pe(&pm, tol_add, &sp)?;
                        (status, dist_middle) = (st, d);
                        if status == 0 {
                            let tgt2 = bac2.d1(t)?.d1;
                            // Nearly parallel: less than 25 degrees between the two.
                            if tgt2.square_magnitude() > gp::resolution() && tgt1.dot(&tgt2.normalized()?).abs() >= 0.9063 {
                                real_tol = tol_add;
                                coeff = 2.0;
                            }
                        }
                    }
                }
            }
            let mut box_tmp = box_pm;
            box_tmp.enlarge(real_tol);
            let mut dist_to_sp = 0.0;
            if box_sp.is_out(&box_tmp) || status < 0 {
                continue;
            } else if status == 0 {
                dist_to_sp = dist_middle;
            } else if status == 1 {
                let (st, _, d) = self.context.compute_pe(&pm, real_tol, &sp)?;
                dist_to_sp = d;
                if st < 0 {
                    continue;
                }
            }
            for (flag, p) in [(&mut flag1, &p1), (&mut flag2, &p2)] {
                if *flag == 1 {
                    let (st, _, d) = self.context.compute_pe(p, real_tol, &sp)?;
                    *flag = i32::from(st == 0);
                    if st == 0 && dist_to_sp < d {
                        dist_to_sp = d;
                    }
                }
            }
            if flag1 != 0 && flag2 != 0 && best.as_ref().is_none_or(|b| dist_to_sp < b.1) {
                best = Some((cand.clone(), coeff * dist_to_sp));
            }
        }
        Ok(best)
    }

    /// `getBoundPaves`: the vertices at the two ends of the curve, -1 where none is there.
    fn get_bound_paves(&self, nc: &Curve) -> Result<[i32; 2]> {
        let mut nv = [-1, -1];
        let (mut tmin, mut tmax) = (f64::MAX, -f64::MAX);
        for pave in nc.pave_block1().borrow().ext_paves() {
            let (n, t) = pave.contents();
            if t < tmin {
                (nv[0], tmin) = (n, t);
            }
            if t > tmax {
                (nv[1], tmax) = (n, t);
            }
        }
        if nv == [-1, -1] {
            return Ok(nv);
        }
        // Whether they are really there: OCCT looks at the ends of the curve, which a curve without bounds does not have.
        let Some((_, _, pf, pl)) = nc.curve().bounds()? else {
            return Ok(nv);
        };
        let tol = nc.tolerance().max(nc.tangential_tolerance()) + precision::confusion();
        for (n, p) in nv.iter_mut().zip([pf, pl]) {
            if AlgoTools::compute_vv_pnt(&self.vertex(*n)?, &p, tol) != 0 {
                *n = -1;
            }
        }
        Ok(nv)
    }

    /// `BOPAlgo_PaveFiller::PutBoundPaveOnCurve`: new vertices at the ends of the curve that have none.
    fn put_bound_pave_on_curve(&mut self, f1: &Face, f2: &Face, nc: &Curve) -> Result<Vec<i32>> {
        let mut lvb = Vec::new();
        let ic = nc.curve();
        let Some((tf, tl, pf, pl)) = ic.bounds()? else {
            return Ok(lvb);
        };
        let (t, p) = ([tf, tl], [pf, pl]);
        let tol_r3d = nc.tolerance().max(nc.tangential_tolerance());
        let bnd_nv = self.get_bound_paves(nc)?;
        let is_closed = p[1].is_equal(&p[0], precision::confusion());
        if is_closed && (bnd_nv[0] > 0 || bnd_nv[1] > 0) {
            return Ok(lvb);
        }
        for j in 0..2 {
            if bnd_nv[j] >= 0 || (j == 1 && is_closed) {
                continue;
            }
            if !self.context.is_valid_point_for_faces(&p[j], f1, f2, tol_r3d)? {
                continue;
            }
            let vn = AlgoTools::make_new_vertex_pnt(&p[j], tol_r3d);
            AlgoTools::update_vertex_ct(ic, t[j], &vn)?;
            let nvn = append_vertex(self, vn.as_shape())?;
            nc.pave_block1().borrow_mut().append_ext_pave(Pave::from(nvn, t[j]));
            lvb.push(nvn);
        }
        Ok(lvb)
    }

    /// `BOPAlgo_PaveFiller::PutPavesOnCurve`.
    #[allow(clippy::too_many_arguments)]
    fn put_paves_on_curve(
        &mut self,
        mv_on_in: &IntSet,
        mv_common: &IntSet,
        all: &[Curve],
        j: usize,
        mi: &IntSet,
        mv_ef: &IntSet,
        mv_tol: &mut IntMap<f64>,
        dm_vlv: &mut IntMap<Vec<i32>>,
    ) -> Result<()> {
        let nc = &all[j];
        let tol_r3d = nc.tolerance().max(nc.tangential_tolerance());
        // The points of the edge/face intersections first.
        for &nv in mv_ef {
            self.put_pave_on_curve(nv, tol_r3d, nc, mi, mv_tol, dm_vlv, Some((2, all)))?;
        }
        for &nv in mv_on_in {
            if mv_ef.contains(&nv) {
                continue;
            }
            if !mv_common.contains(&nv)
                && (nc.bnd_box().is_out(self.ds().shape_info(nv).bnd_box()) || !self.ds().is_new_shape(nv))
            {
                continue;
            }
            self.put_pave_on_curve(nv, tol_r3d, nc, mi, mv_tol, dm_vlv, Some((1, all)))?;
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::FilterPavesOnCurves`: takes vertices off curves that pass much farther from them than
    /// another curve does.
    fn filter_paves_on_curves(&mut self, vnc: &[Curve], mv_tol: &IntMap<f64>) -> Result<()> {
        let eps = gp::resolution();
        let mut order: Vec<i32> = Vec::new();
        let mut vert_pbs: HashMap<i32, Vec<PaveBlockDist>> = HashMap::new();
        for nc in vnc {
            let tolerance = nc.tolerance().max(nc.tangential_tolerance());
            let c3d = nc.curve().curve().ok_or(Error::NoSuchObject("IntTools_Curve::Curve"))?;
            let gac = GeomAdaptorCurve::new(c3d)?;
            let pb = nc.pave_block1();
            for pave in pb.borrow().ext_paves() {
                let nv = pave.index();
                let on_curve = gac.d1(pave.parameter())?;
                let proj_vec = Vec3::from_points(&bt::pnt(&self.vertex(nv)?), &on_curve.p);
                let square_dist = proj_vec.square_magnitude();
                let sq_d1_mod = on_curve.d1.square_magnitude();
                let mut sin_angle = proj_vec.cross_square_magnitude(&on_curve.d1);
                if square_dist > eps && sq_d1_mod > eps {
                    sin_angle = (sin_angle / square_dist / sq_d1_mod).sqrt();
                }
                let list = vert_pbs.entry(nv).or_insert_with(|| {
                    order.push(nv);
                    Vec::new()
                });
                list.push(PaveBlockDist { pb: pb.clone(), square_dist, sin_angle, tolerance });
            }
        }
        const SIN_ANGLE_MIN: f64 = 0.5;
        for nv in order {
            let list = &vert_pbs[&nv];
            let min_dist = list.iter().fold(f64::MAX, |m, d| if d.square_dist < m { d.square_dist } else { m });
            let (mut max_dist_kept, mut is_removed) = (-1.0, false);
            for d in list {
                let check_dist = 100.0 * (d.tolerance * d.tolerance).max(min_dist);
                if d.square_dist > check_dist && d.sin_angle < SIN_ANGLE_MIN {
                    d.pb.borrow_mut().remove_ext_pave(nv);
                    is_removed = true;
                } else if d.square_dist > max_dist_kept {
                    max_dist_kept = d.square_dist;
                }
            }
            if is_removed && max_dist_kept > 0.0 {
                if let Some(tol) = mv_tol.get(&nv) {
                    let real_tol = tol.max(max_dist_kept.sqrt() + precision::confusion());
                    let v = self.vertex(nv)?;
                    Builder.set_vertex_tolerance(&v, real_tol);
                }
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::ExtendedTolerance`: how large the tolerance of a vertex between two of the shapes would be
    /// if it held the whole common part. `kind`: 1 for edge/edge, 2 for edge/face, 0 for both.
    fn extended_tolerance(&self, nv: i32, mi: &IntSet, tol_ext: &mut f64, kind: i32) -> Result<bool> {
        if !self.ds().is_new_shape(nv) {
            return Ok(false);
        }
        let pv = bt::pnt(&self.vertex(nv)?);
        let ds = self.ds();
        let meant = |(new, i1, i2): (Option<i32>, i32, i32)| new == Some(nv) && mi.contains(&i1) && mi.contains(&i2);
        let ee = ds.interf_ee().iter().filter(|_| kind != 2);
        let ef = ds.interf_ef().iter().filter(|_| kind != 1);
        let part = ee
            .filter(|x| meant((x.get_index_new(), x.index1(), x.index2())))
            .map(|x| x.common_part())
            .chain(ef.filter(|x| meant((x.get_index_new(), x.index1(), x.index2()))).map(|x| x.common_part()))
            .next();
        let Some(part) = part else {
            return Ok(false);
        };
        let e1 = part.edge1().ok_or(Error::NoSuchObject("IntTools_CommonPrt::Edge1"))?;
        let (t11, t12) = part.range1_bounds();
        let d1 = pv.distance(&AlgoTools::point_on_edge(e1, t11)?);
        let d2 = pv.distance(&AlgoTools::point_on_edge(e1, t12)?);
        let d = if d1 > d2 { d1 } else { d2 };
        if d > *tol_ext {
            *tol_ext = d;
        }
        Ok(true)
    }

    /// `BOPAlgo_PaveFiller::PutEFPavesOnCurve`: the points of edge/face intersections go on a free-form curve even if
    /// it passes them at a distance.
    fn put_ef_paves_on_curve(
        &mut self,
        vnc: &[Curve],
        nc: &Curve,
        mi: &IntSet,
        mv_ef: &IntSet,
        mv_tol: &mut IntMap<f64>,
        dm_vlv: &mut IntMap<Vec<i32>>,
    ) -> Result<()> {
        if mv_ef.is_empty() || !matches!(nc.curve().curve_type()?, CurveType::BezierCurve | CurveType::BSplineCurve) {
            return Ok(());
        }
        let mut mv = mv_ef.clone();
        remove_used_vertices(vnc, &mut mv);
        let c3d = nc.curve().curve().ok_or(Error::NoSuchObject("IntTools_Curve::Curve"))?.clone();
        // (Not in OCCT: a curve that goes from vertex to vertex misses none. What is left is a place beside it where an edge
        // only touches the other face, and on the curve it would be one with a vertex of it, however far away.)
        let near = GeomAdaptorCurve::new(&c3d)?.resolution(10.0 * precision::confusion());
        let has_vertex = |end: f64| nc.pave_block1().borrow().ext_paves().iter().any(|pave| (pave.parameter() - end).abs() < near);
        if has_vertex(c3d.first_parameter()) && has_vertex(c3d.last_parameter()) {
            return Ok(());
        }
        for &nv in &mv {
            let pv = bt::pnt(&self.vertex(nv)?);
            let proj = ProjectPointOnCurve::with_range(&pv, &c3d, c3d.first_parameter(), c3d.last_parameter())?;
            if proj.nb_points() > 0 {
                self.put_pave_on_curve(nv, proj.lower_distance()?, nc, mi, mv_tol, dm_vlv, None)?;
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::PutStickPavesOnCurve`: vertices between the faces that lie near an end of the curve, where
    /// the two surfaces touch.
    #[allow(clippy::too_many_arguments)]
    fn put_stick_paves_on_curve(
        &mut self,
        f1: &Face,
        f2: &Face,
        mi: &IntSet,
        vnc: &[Curve],
        nc: &Curve,
        mv_stick: &IntSet,
        mv_tol: &mut IntMap<f64>,
        dm_vlv: &mut IntMap<Vec<i32>>,
    ) -> Result<()> {
        let bnd_nv = self.get_bound_paves(nc)?;
        if bnd_nv[0] >= 0 && bnd_nv[1] >= 0 {
            return Ok(());
        }
        let mut mv = mv_stick.clone();
        remove_used_vertices(vnc, &mut mv);
        if mv.is_empty() {
            return Ok(());
        }
        let ic = nc.curve();
        let (Some(c2d1), Some(c2d2)) = (ic.first_curve2d(), ic.second_curve2d()) else {
            return Ok(());
        };
        let (Some(s1), Some(s2)) = (bt::surface_transformed(f1)?, bt::surface_transformed(f2)?) else {
            return Ok(());
        };
        let Some((tf, tl, pf, pl)) = ic.bounds()? else {
            return Ok(());
        };
        const DT2: f64 = 2e-7;
        const DSC_PR: f64 = 5e-9;
        let (tc, pc) = ([tf, tl], [pf, pl]);
        for &nv in &mv {
            let pv = bt::pnt(&self.vertex(nv)?);
            for m in 0..2 {
                if bnd_nv[m] >= 0 {
                    continue;
                }
                let d2 = pc[m].square_distance(&pv);
                if d2 > DT2 {
                    continue;
                }
                // The normals of the surfaces must be nearly parallel.
                let normal = |s: &HSurface, c: &occt_geom::geom2d::HCurve2d| -> Result<Dir> {
                    let p2d = c.d0(tc[m])?;
                    Ok(AlgoTools3D::get_normal_to_surface(s, p2d.x(), p2d.y()).unwrap_or_default())
                };
                let sc_pr = 1.0 - normal(&s1, c2d1)?.dot(&normal(&s2, c2d2)?).abs();
                if sc_pr <= DSC_PR {
                    self.put_pave_on_curve(nv, d2.sqrt(), nc, mi, mv_tol, dm_vlv, None)?;
                }
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::GetStickVertices`: the vertices that intersections between the two faces and their bounds
    /// have given (`mv_stick`), those of them between an edge and a face (`mv_ef`), and the faces' own shapes (`mi`).
    pub(crate) fn get_stick_vertices(&self, nf1: i32, nf2: i32, mv_stick: &mut IntSet, mv_ef: &mut IntSet, mi: &mut IntSet) {
        mi.clear();
        self.get_full_shape_map(nf1, mi);
        self.get_full_shape_map(nf2, mi);
        let ds = self.ds();
        let mut add = |base: &crate::bopds::InterfBase, is_ef: bool| {
            if let Some(nv) = base.get_index_new() {
                if mi.contains(&base.index1()) && mi.contains(&base.index2()) {
                    let nv = ds.get_same_domain_index(nv);
                    mv_stick.insert(nv);
                    if is_ef {
                        mv_ef.insert(nv);
                    }
                }
            }
        };
        ds.interf_vv().iter().for_each(|x| add(&x.base, false));
        ds.interf_ve().iter().for_each(|x| add(&x.base, false));
        ds.interf_ee().iter().for_each(|x| add(&x.base, false));
        ds.interf_vf().iter().for_each(|x| add(&x.base, false));
        ds.interf_ef().iter().for_each(|x| add(&x.base, true));
    }

    /// `BOPAlgo_PaveFiller::GetFullShapeMap`.
    fn get_full_shape_map(&self, nf: i32, mi: &mut IntSet) {
        mi.insert(nf);
        mi.extend(self.ds().shape_info(nf).sub_shapes().iter().copied());
    }

    /// `BOPAlgo_PaveFiller::PutPaveOnCurve`. `check_extend`: which common parts may widen the vertex (see
    /// `extended_tolerance`), 0 for none.
    #[allow(clippy::too_many_arguments)]
    fn put_pave_on_curve(
        &mut self,
        nv: i32,
        tol_r3d: f64,
        nc: &Curve,
        mi: &IntSet,
        mv_tol: &mut IntMap<f64>,
        dm_vlv: &mut IntMap<Vec<i32>>,
        extend: Option<(i32, &[Curve])>,
    ) -> Result<()> {
        let v = self.vertex(nv)?;
        let (pb, ic) = (nc.pave_block1(), nc.curve());
        let mut tol_v = mv_tol.get(&nv).copied().unwrap_or_else(|| bt::tolerance_vertex(&v));
        let tol_line = tol_r3d + self.options.fuzzy_value();
        let mut on_line = self.context.is_vertex_on_line_tol(&v, tol_v, ic, tol_line)?;
        if let Some((kind, all)) = extend.filter(|_| on_line.is_none() && !self.verts_to_avoid_extension.contains(&nv)) {
            let mut extra_tol = tol_v;
            let is_other_end = !self.is_as_occt && leads_to(all, &bt::pnt(&v), ic, 10.0 * tol_line)?;
            if !is_other_end && self.extended_tolerance(nv, mi, &mut extra_tol, kind)? {
                on_line = self.context.is_vertex_on_line_tol(&v, extra_tol, ic, tol_line)?;
                if let Some(p) = on_line.map(|t| ic.d0(t)).transpose()?.flatten() {
                    tol_v = p.distance(&bt::pnt(&v));
                }
            }
        }
        let Some(t) = on_line else {
            return Ok(());
        };
        let c3d = ic.curve().ok_or(Error::NoSuchObject("IntTools_Curve::Curve"))?;
        let gac = GeomAdaptorCurve::new(c3d)?;
        let p_tol = gac.resolution(tol_r3d.max(tol_v));
        let used = pb.borrow().contains_parameter(t, p_tol);
        if let Some(nv_used) = used {
            // Another vertex is there already: the two will be one.
            if !dm_vlv.contains_key(&nv_used) {
                dm_vlv.insert(nv_used, vec![nv_used]);
                if !mv_tol.contains_key(&nv_used) {
                    mv_tol.insert(nv_used, bt::tolerance_vertex(&self.vertex(nv_used)?));
                }
            }
            let list = dm_vlv.or_default(nv_used);
            if !list.contains(&nv) {
                list.push(nv);
            }
            if !mv_tol.contains_key(&nv) {
                mv_tol.insert(nv, bt::tolerance_vertex(&v));
            }
        } else {
            pb.borrow_mut().append_ext_pave(Pave::from(nv, t));
            let tol_v = bt::tolerance_vertex(&v);
            let dist = gac.value(t)?.distance(&bt::pnt(&v));
            let d_tol = AlgoTools::d_tolerance();
            if tol_v < dist + d_tol {
                Builder.update_vertex_tol(&v, dist + d_tol)?;
                if !mv_tol.contains_key(&nv) {
                    mv_tol.insert(nv, tol_v);
                }
                let bx = self.ds_mut().change_shape_info(nv).change_box();
                brep_bnd::add(v.as_shape(), bx)?;
                bx.set_gap(bx.get_gap() + precision::confusion());
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::PutClosingPaveOnCurve`: a closed curve that has a vertex at one end gets it at the other
    /// end too.
    fn put_closing_pave_on_curve(&mut self, nc: &Curve) -> Result<()> {
        let ic = nc.curve();
        let (Some(c3d), Some((tf, tl, pf, pl))) = (ic.curve(), ic.bounds()?) else {
            return Ok(());
        };
        let pb = nc.pave_block1();
        let at_end = pb.borrow().ext_paves().iter().find_map(|pave| {
            let near = |t: f64| (pave.parameter() - t).abs() < precision::p_confusion();
            if near(tf) {
                Some((pave.index(), tl, pl))
            } else if near(tl) {
                Some((pave.index(), tf, pf))
            } else {
                None
            }
        });
        let Some((mut nv, t_op, p_op)) = at_end else {
            return Ok(());
        };
        let v = self.vertex(nv)?;
        let tol_v = bt::tolerance_vertex(&v);
        let tol_p = nc.tolerance().max(nc.tangential_tolerance()) + precision::confusion();
        let dist_vp = bt::pnt(&v).distance(&p_op);
        if dist_vp > tol_v + tol_p {
            return Ok(());
        }
        // An edge from the vertex to itself must have a part outside of it.
        let new_tol_v = tol_v.max(dist_vp + AlgoTools::d_tolerance());
        let gac = GeomAdaptorCurve::new(c3d)?.into();
        if find_valid_range(&gac, ic.tolerance(), tf, &pf, new_tol_v, tl, &pl, new_tol_v).is_none() {
            return Ok(());
        }
        if new_tol_v > tol_v {
            nv = self.update_vertex(nv, new_tol_v)?;
        }
        pb.borrow_mut().change_ext_paves().push(Pave::from(nv, t_op));
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::MakeSDVerticesFF`: one vertex for each group that lies at one place of a curve.
    fn make_sd_vertices_ff(&mut self, dm_vlv: &IntMap<Vec<i32>>) -> Result<IntMap<i32>> {
        let mut dm_new_sd = IntMap::new();
        for list in dm_vlv.values() {
            let n_sd = self.make_sd_vertices(list, false)?;
            list.iter().for_each(|nv| {
                dm_new_sd.insert(*nv, n_sd);
            });
        }
        Ok(dm_new_sd)
    }

    /// `BOPAlgo_PaveFiller::UpdateBlocksWithSharedVertices`.
    pub(crate) fn update_blocks_with_shared_vertices(&mut self) -> Result<()> {
        if !self.non_destructive {
            return Ok(());
        }
        let nb_ff = self.ds().interf_ff().len();
        let mut mf = IntSet::new();
        for i in 0..nb_ff {
            let ff = &self.ds().interf_ff()[i];
            if ff.curves().is_empty() {
                continue;
            }
            let ((nf1, nf2), curves) = ((ff.index1(), ff.index2()), ff.curves().to_vec());
            for nf in [nf1, nf2] {
                if mf.insert(nf) {
                    self.ds_mut().update_face_info_on(nf);
                }
                self.ds_mut().change_face_info(nf);
            }
            // The old vertices that both faces have.
            let mut mi = IntSet::new();
            if let (Some(fi1), Some(fi2)) = (self.ds().face_info(nf1), self.ds().face_info(nf2)) {
                for &nv in fi1.vertices_on().iter().chain(fi1.vertices_in().iter()) {
                    if !self.ds().is_new_shape(nv) && (fi2.vertices_on().contains(&nv) || fi2.vertices_in().contains(&nv)) {
                        mi.insert(nv);
                    }
                }
            }
            for nc in &curves {
                let tol_r3d = nc.tolerance().max(nc.tangential_tolerance());
                for &nv in &mi {
                    if self.ds().has_shape_sd(nv).is_some() {
                        continue;
                    }
                    let v = self.vertex(nv)?;
                    // `EstimatePaveOnCurve`
                    if self.context.is_vertex_on_line(&v, nc.curve(), tol_r3d)?.is_some() {
                        self.update_vertex(nv, bt::tolerance_vertex(&v))?;
                        self.ds_mut().init_pave_blocks_for_vertex(nv)?;
                    }
                }
            }
        }
        self.update_common_blocks_with_sd_vertices()
    }

    /// `BOPAlgo_PaveFiller::PreparePostTreatFF`.
    pub(crate) fn prepare_post_treat_ff(&mut self, i_int: usize, i_cur: usize, pb: &PaveBlockHandle, s: &mut Section) -> Result<()> {
        self.ds_mut().change_interf_ff()[i_int].change_curves()[i_cur].change_pave_blocks().push(pb.clone());
        let ((nv1, nv2), ne) = (pb.borrow().indices(), pb.borrow().edge());
        let mut cpb = CoupleOfPaveBlocks::new();
        cpb.set_index_interf(i_int as i32);
        cpb.set_index(i_cur as i32);
        cpb.set_pave_block1(Some(pb.clone()));
        s.shapes.add(self.edge(ne)?.as_shape(), cpb);
        s.vertices.add(self.vertex(nv1)?.as_shape());
        s.vertices.add(self.vertex(nv2)?.as_shape());
        Ok(())
    }
}

/// `BOPAlgo_PaveFiller::RemoveUsedVertices`.
pub(crate) fn remove_used_vertices(vnc: &[Curve], mv: &mut IntSet) {
    if mv.is_empty() {
        return;
    }
    for pb in vnc.iter().flat_map(|nc| nc.pave_blocks()) {
        let pb = pb.borrow();
        for pave in pb.ext_paves() {
            mv.remove(&pave.index());
        }
        mv.remove(&pb.pave1().index());
        mv.remove(&pb.pave2().index());
    }
}

/// Not in OCCT: whether one of the lines goes from the point `p` to an end of `line`. Then `p` is not that end, however
/// near it is and however flat the edge that made it crosses the face.
fn leads_to(all: &[Curve], p: &Pnt, line: &occt_inttools::Curve3d, tol: f64) -> Result<bool> {
    let Some((_, _, from, to)) = line.bounds()? else { return Ok(false) };
    for other in all.iter().filter(|o| !std::ptr::eq(o.curve(), line)) {
        let Some((_, _, a, b)) = other.curve().bounds()? else { continue };
        let is_way = |x: &Pnt, y: &Pnt| x.distance(p) < tol && y.distance(p) > tol && (y.distance(&from) < tol || y.distance(&to) < tol);
        if is_way(&a, &b) || is_way(&b, &a) {
            return Ok(true);
        }
    }
    Ok(false)
}
