// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_UnifySameDomain: joins faces that lie on one surface.

use std::sync::Arc;

use occt_approx2::approx_surface::ApproxSurface;
use occt_brepbuilder::tools::{is_really_closed, outer_wire};
use occt_brepbuilder2::brep_lib;
use occt_geom::{BSplineSurface, RectangularTrimmedSurface, Shape as Cont};
use occt_shapeanalysis::prelude::*;

use super::tools::*;
use super::UnifySameDomain;
use crate::{Error, Result};

/// The shells of each face.
pub(super) type FaceShells = IndexedDataMapOfShape<MapOfShape>;

/// Faces on one surface, and the edges round them.
struct Group {
    faces: Vec<Shape>,
    /// The edges that bound the faces together.
    edges: Vec<Shape>,
    /// Those between two of the faces.
    removed: Vec<Shape>,
    /// Edges that stay inside.
    internal: IndexedMapOfShape,
    ref_face: Face,
    temporary: Temporary,
    base_surface: HSurface,
    periods: [f64; 2],
}

impl Group {
    fn ref_face_fwd(&self) -> Face {
        as_f(&self.ref_face.oriented(Orientation::Forward))
    }
    fn drop_face(&mut self, i: usize) {
        let f = self.faces.remove(i);
        add_ordinary_edges(&mut self.edges, &f, &mut self.removed);
    }
    fn vertex_edges(&self) -> Lists {
        unique_ancestors(&self.edges, ShapeEnum::Vertex, ShapeEnum::Edge)
    }

    /// Puts another surface under the common face, with pcurves for the edges. Of the old one the edges keep what they have.
    fn change_surface(&mut self, surf: HSurface, edges: &[Shape], mut new_pcurves: impl FnMut(&Shape) -> Result<Option<[HCurve2d; 2]>>) -> Result<()> {
        let orientation = self.ref_face.orientation();
        self.ref_face = as_f(&Builder.make_face_loc(Some(surf), &Location::default(), 0.).oriented(orientation));
        for e in edges {
            if let Some(c) = new_pcurves(e)? {
                put_pcurves(e, c, &self.ref_face)?;
            }
        }
        Ok(())
    }

    /// Puts the faces beside each other on a surface like the common one. That one belongs to a face of the input, whose
    /// pcurves stay as they are.
    fn move_faces(&mut self, shifts: &Shifts, moved: [bool; 2]) -> Result<()> {
        let old = self.ref_face.clone();
        let (Some(s), _) = bt::surface(&old) else { return Err(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: no surface")) };
        self.change_surface(Arc::new((*s).clone()), shifts.edges(), |e| shifts.pcurves(e, &old, moved))
    }
}

/// The wires and faces that were built of the edges of a group.
#[derive(Default)]
struct Built {
    wires: Vec<Shape>,
    faces: Vec<Shape>,
    edges: MapOfShape,
}

impl UnifySameDomain {
    /// UnifyFaces: joins the faces of each shell, and the faces that are in none.
    pub(super) fn unify_all_faces(&mut self) -> Result<()> {
        let mut face_map = IndexedMapOfShape::new();
        top_exp::map_shapes(&self.shape, ShapeEnum::Face, &mut face_map);
        // Each face of the shape once, so that shared ones do not count twice.
        let mut g_edge_faces = Lists::new();
        for f in face_map.iter() {
            top_exp::map_shapes_and_ancestors(f, ShapeEnum::Edge, ShapeEnum::Face, &mut g_edge_faces);
        }
        let mut face_shells = FaceShells::new();
        for sh in Explorer::find(&self.shape, ShapeEnum::Shell) {
            for f in TIter::new(&sh, true, true) {
                let i = face_shells.add(&f, MapOfShape::new());
                face_shells.change_from_index(i).add(&sh);
            }
        }
        // The free bounds of shells that are in no solid stay.
        let mut free_bounds = MapOfShape::new();
        for sh in Explorer::new(&self.shape, ShapeEnum::Shell, ShapeEnum::Solid) {
            let mut m = Lists::new();
            top_exp::map_shapes_and_ancestors(&sh, ShapeEnum::Edge, ShapeEnum::Face, &mut m);
            for (e, l) in m.iter() {
                if !bt::degenerated(&as_e(e)) && l.len() == 1 {
                    free_bounds.add(e);
                }
            }
        }
        for sh in Explorer::find(&self.shape, ShapeEnum::Shell) {
            self.int_unify_faces(&sh, &g_edge_faces, &face_shells, &free_bounds)?;
        }
        let free: Vec<Shape> = Explorer::new(&self.shape, ShapeEnum::Face, ShapeEnum::Shell).collect();
        if !free.is_empty() {
            let c = Builder.make_compound();
            for f in &free {
                Builder.add(&c, f)?;
            }
            self.int_unify_faces(&c, &g_edge_faces, &FaceShells::new(), &free_bounds)?;
        }
        self.shape = self.context.apply(&self.shape);
        Ok(())
    }

    /// IntUnifyFaces: joins the faces of one shell.
    fn int_unify_faces(&mut self, shape: &Shape, g_edge_faces: &Lists, face_shells: &FaceShells, free_bounds: &MapOfShape) -> Result<()> {
        let mut edge_faces = Lists::new();
        top_exp::map_shapes_and_ancestors(shape, ShapeEnum::Edge, ShapeEnum::Face, &mut edge_faces);
        let mut processed = MapOfShape::new();
        for x in Explorer::find(shape, ShapeEnum::Face) {
            if processed.contains(&x) {
                continue;
            }
            let face = as_f(&x);
            let Some(surf) = surface_of(&face).map(clear_rts) else { continue };
            let ref_face = as_f(&Builder.make_face_loc(Some(surf.clone()), &Location::default(), 0.).oriented(face.orientation()));
            let mut g = Group {
                faces: vec![x.clone()],
                edges: Vec::new(),
                removed: Vec::new(),
                internal: IndexedMapOfShape::new(),
                ref_face,
                temporary: Temporary::default(),
                periods: [
                    if surf.is_u_periodic() { surf.u_period()? } else { 0. },
                    if surf.is_v_periodic() { surf.v_period()? } else { 0. },
                ],
                base_surface: surf,
            };
            add_ordinary_edges(&mut g.edges, &face, &mut g.removed);
            self.find_faces(&mut g, &face, &edge_faces, g_edge_faces, face_shells, free_bounds, &mut processed)?;
            if g.faces.len() > 1 {
                if let Some(plane) = self.face_plane_map.seek(&g.faces[0]) {
                    Builder.update_face(&g.ref_face, Some(plane.clone()), &Location::default(), CONFUSION)?;
                }
                add_pcurves(&g.faces, &g.ref_face, g_edge_faces, &mut g.temporary)?;
                self.keep_edges(&mut g, g_edge_faces, free_bounds)?;
            }

            // The edges as they are in the faces that are left; those that stay inside apart.
            let map_ef = unique_ancestors(&g.faces, ShapeEnum::Edge, ShapeEnum::Face);
            let mut outer = Vec::with_capacity(g.edges.len());
            for e in std::mem::take(&mut g.edges) {
                let i = map_ef.find_index(&e);
                if i == 0 {
                    return Err(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: an edge without a face"));
                }
                let stays_inside = self.allow_internal && self.keep_shapes.contains(&e) && map_ef.find_from_index(i).len() == 2;
                if stays_inside {
                    g.internal.add(&e.oriented(Orientation::Internal));
                } else if e.orientation() == Orientation::Internal {
                    g.internal.add(&e);
                } else {
                    let e = map_ef.find_key(i).clone();
                    if e.orientation() == Orientation::Internal {
                        g.internal.add(&e);
                    } else {
                        outer.push(e);
                    }
                }
            }
            if g.ref_face.orientation() == Orientation::Reversed {
                outer = outer.iter().map(|e| e.reversed()).collect();
            }
            g.edges = outer;
            if g.faces.len() > 1 {
                let orientation = g.ref_face.orientation();
                self.build_face(g, orientation, &map_ef, g_edge_faces)?;
            }
        }
        Ok(())
    }

    /// The faces that go on from the first one over edges of the group, on the same surface.
    #[allow(clippy::too_many_arguments)]
    fn find_faces(
        &mut self,
        g: &mut Group,
        face: &Face,
        edge_faces: &Lists,
        g_edge_faces: &Lists,
        face_shells: &FaceShells,
        free_bounds: &MapOfShape,
        processed: &mut MapOfShape,
    ) -> Result<()> {
        let is_plane = matches!(&*g.base_surface, Surface::Plane(_));
        let shells = face_shells.seek(face);
        let mut i = 0;
        while i < g.edges.len() {
            occt_parallel::tick();
            let edge = as_e(&g.edges[i]);
            i += 1;
            if bt::degenerated(&edge) {
                continue;
            }
            if !self.allow_internal && (find(g_edge_faces, &edge)?.len() != 2 || self.keep_shapes.contains(&edge) || free_bounds.contains(&edge)) {
                continue;
            }
            let list = find(edge_faces, &edge)?;
            if list.len() < 2 {
                continue;
            }
            if !self.safe_input_mode && is_plane {
                brep_lib::build_pcurve_for_edge_on_plane(&edge, face)?;
            }
            let (f, l) = bt::range(&edge);
            let mid = (f + l) * 0.5;
            let normal = normal_to_surface(face, &edge, mid)?;
            for x in list {
                if x.is_same(face) || processed.contains(x) || !is_same_sets(shells, face_shells.seek(x)) {
                    continue;
                }
                let checked = as_f(x);
                if let Some(n1) = &normal {
                    if let Some(n2) = normal_to_surface(&checked, &edge, mid)? {
                        if n1.angle(&n2) > self.ang_tol {
                            continue;
                        }
                    }
                }
                if is_same_domain(face, &checked, self.lin_tol, self.ang_tol, &mut self.face_plane_map)? {
                    if let Some(at) = add_ordinary_edges(&mut g.edges, x, &mut g.removed) {
                        i = at;
                    }
                    g.faces.push(x.clone());
                    processed.add(x);
                    break;
                }
            }
        }
        Ok(())
    }

    /// Edges between the faces that must stay: those with more faces, kept ones and free bounds. Without internal edges
    /// the faces at them leave the group.
    fn keep_edges(&self, g: &mut Group, g_edge_faces: &Lists, free_bounds: &MapOfShape) -> Result<()> {
        let mut map_ef = Lists::new();
        for f in &g.faces {
            top_exp::map_shapes_and_ancestors(f, ShapeEnum::Edge, ShapeEnum::Face, &mut map_ef);
        }
        let mut keep: Vec<Shape> = Vec::new();
        for (e, l) in map_ef.iter() {
            if l.len() == 2 && (find(g_edge_faces, e)?.len() > 2 || self.keep_shapes.contains(e) || free_bounds.contains(e)) {
                keep.push(e.clone());
            }
        }
        if keep.is_empty() {
            return Ok(());
        }
        if self.allow_internal {
            g.edges.extend(keep.iter().map(|e| e.oriented(Orientation::Internal)));
            return Ok(());
        }
        // A face at such an edge goes when it is joined with no face that is at none.
        let mut avoid = MapOfShape::new();
        for e in &keep {
            for f in find(&map_ef, e)? {
                avoid.add(f);
            }
        }
        let mut i = 0;
        while i < g.faces.len() {
            occt_parallel::tick();
            let mut others = !avoid.contains(&g.faces[i]);
            if !others {
                for e in Explorer::find(&g.faces[i], ShapeEnum::Edge) {
                    let l = find(&map_ef, &e)?;
                    if l.len() > 1 && l.iter().any(|f| !avoid.contains(f)) {
                        others = true;
                        break;
                    }
                }
            }
            if others {
                i += 1;
            } else {
                g.drop_face(i);
            }
        }
        // Both faces at such an edge may still be there: then both go.
        if g.faces.is_empty() {
            return Ok(());
        }
        let mut map_faces = MapOfShape::new();
        for f in &g.faces {
            map_faces.add(f);
        }
        for e in &keep {
            let [f1, f2] = &find(&map_ef, e)?[..] else { continue };
            if !(map_faces.contains(f1) && map_faces.contains(f2)) {
                continue;
            }
            let mut i = 0;
            while i < g.faces.len() {
                occt_parallel::tick();
                if g.faces[i].is_equal(f1) || g.faces[i].is_equal(f2) {
                    g.drop_face(i);
                } else {
                    i += 1;
                }
            }
        }
        Ok(())
    }

    /// Builds the common face, or several, and puts them into the context.
    fn build_face(&mut self, mut g: Group, orientation: Orientation, map_ef: &Lists, g_edge_faces: &Lists) -> Result<()> {
        let first_ref_face = g.ref_face.clone();
        let mut edges_map = MapOfShape::new();
        let mut coord_tol = min_edge_size(&g.edges, &g.ref_face_fwd(), &mut edges_map)?;
        coord_tol /= 10.;
        coord_tol = max(coord_tol, CONFUSION);

        // Seams of the faces, along U and along V.
        let mut seams = [false, false];
        let mut with_2_pcurves: Option<Edge> = None;
        for f in &g.faces {
            let face = as_f(f);
            let wire = outer_wire(&face)?;
            for x in TIter::new(&wire, true, true) {
                let e = as_e(&x);
                if bt::is_closed_on_face(&e, &face) {
                    if is_really_closed(&e, &face) {
                        seams[if is_uiso(&e, &face)? { 0 } else { 1 }] = true;
                    } else {
                        with_2_pcurves = Some(e);
                    }
                }
            }
        }
        if let (true, Some(e), false) = (self.concat_bsplines, &with_2_pcurves, seams[0] || seams[1]) {
            let l = find(g_edge_faces, e)?;
            if let (Some(f1), Some(f2)) = (l.first(), l.last()) {
                let cont = brep_lib::continuity_of_faces(e, &as_f(f1), &as_f(f2), self.ang_tol)?;
                if cont >= Cont::G1 {
                    make_periodic(&mut g, e)?;
                }
            }
        }

        self.place_on_closed_surface(&mut g, &mut seams, map_ef, &edges_map, coord_tol)?;

        let [mut uperiod, mut vperiod] = g.periods;
        if uperiod == 0. || vperiod == 0. {
            let (Some(s), _) = bt::surface(&g.ref_face) else { return Err(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: no surface")) };
            let s = clear_rts(s);
            let (u1, u2, v1, v2) = s.bounds();
            if uperiod == 0. && s.is_u_closed() {
                uperiod = u2 - u1;
            }
            if vperiod == 0. && s.is_v_closed() {
                vperiod = v2 - v1;
            }
        }
        let ve_map = g.vertex_edges();
        let Some(mut built) = build_wires(&mut g, orientation, ve_map, (uperiod, vperiod), coord_tol)? else {
            // The faces stay as they are, and so do their pcurves.
            return g.temporary.take_back(&first_ref_face, None);
        };
        g.internal.iter().for_each(|e| {
            built.edges.add(e);
        });
        // What the new faces do not need goes, so that the old ones stay as they were.
        let same_surface = matches!((bt::surface(&g.ref_face), bt::surface(&first_ref_face)), ((Some(s), _), (Some(t), _)) if Arc::ptr_eq(&s, &t));
        g.temporary.take_back(&first_ref_face, same_surface.then_some(&built.edges))?;
        let internal = internal_wires(&mut g)?;
        self.put_faces(&g, orientation, built, &internal)
    }

    /// Brings the faces of the group beside each other where the surface is closed, and moves its seam away from them.
    fn place_on_closed_surface(&self, g: &mut Group, seams: &mut [bool; 2], map_ef: &Lists, edges_map: &MapOfShape, coord_tol: f64) -> Result<()> {
        let mut shifts = Shifts::new(&g.faces, &g.ref_face, g.periods)?;
        // Where the faces go all the way round, they stay on the surface as it is, and the edges at the end become seams.
        let round = [0, 1].map(|ii| (seams[ii] || shifts.round[ii]) && shifts.moves(ii));
        if round != [false; 2] {
            g.move_faces(&shifts, round)?;
            shifts = Shifts::new(&g.faces, &g.ref_face, g.periods)?;
        }
        let (u1, _, v1, _) = g.base_surface.bounds();
        let surf_min = [u1, v1];
        for ii in 0..2 {
            let period = g.periods[ii];
            if period == 0. || seams[ii] || round[ii] {
                continue;
            }
            let ref_face = g.ref_face_fwd();
            let Some(b) = find_coord_bounds(&g.faces, &ref_face, map_ef, edges_map, ii, period)? else { break };
            let moves = shifts.moves(ii);
            if !moves && b.max - b.min > period - 1.0e-5 {
                seams[ii] = true;
                continue;
            }
            if !moves && b.intervals != 2 {
                continue;
            }
            // The faces lie on both sides of the seam.
            let Some(first) = b.face_max.checked_sub(1).filter(|i| *i < g.faces.len()) else {
                return Err(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: no face at the seam"));
            };
            shifts.keep_in_place(first, ii);
            let moved = [ii == 0, ii == 1];
            let (mut lo, mut hi) = (precision::REAL_LAST, precision::REAL_FIRST);
            let mut new_pcurves = Vec::with_capacity(g.edges.len());
            for x in &g.edges {
                let Some(c) = shifts.pcurves(x, &ref_face, moved)? else { break };
                let c = c[usize::from(!is_forward(x))].clone();
                update_boundaries(&c, c.first_parameter(), c.last_parameter(), ii, &mut lo, &mut hi)?;
                new_pcurves.push(c);
            }
            if new_pcurves.len() != g.edges.len() {
                break;
            }
            let outside = |x: f64| -CONFUSION >= x || x >= period + CONFUSION;
            if hi - lo < period - coord_tol && (outside(lo) || outside(hi)) {
                let rest = period - (hi - lo);
                let mut origin = lo - rest / 2.;
                if origin < surf_min[ii] {
                    origin = surf_min[ii];
                }
                let surf = if origin == surf_min[ii] {
                    g.base_surface.clone()
                } else {
                    Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new_one_direction(g.base_surface.clone(), origin, origin + period, ii == 0, true)?))
                };
                // An edge between the faces may be a seam in the other direction: all of them get a pcurve.
                g.change_surface(surf, shifts.edges(), |e| shifts.pcurves(e, &ref_face, moved))?;
            } else if moves {
                g.move_faces(&shifts, moved)?;
            }
        }
        Ok(())
    }

    /// The new faces for the old ones: in the context, and noted for the pcurves of joined edges.
    fn put_faces(&mut self, g: &Group, orientation: Orientation, built: Built, internal: &[Shape]) -> Result<()> {
        let b = Builder;
        let mut put = |old: &[Shape], new: &Shape| {
            self.context.merge(old, new);
            for f in old {
                bind(&mut self.face_new_face, f, new.clone());
            }
        };
        match &built.faces[..] {
            [] => {
                let (s, l) = bt::surface(&g.ref_face);
                let r = b.make_face_loc(s, &l, 0.);
                for w in built.wires.iter().chain(internal) {
                    b.add(&r, w)?;
                }
                put(&g.faces, &r.oriented(orientation));
            }
            [one] => {
                let f = one.oriented(Orientation::Forward);
                for w in built.wires.iter().chain(internal) {
                    b.add(&f, w)?;
                }
                put(&g.faces, one);
            }
            many => {
                insert_wires_into_faces(&built.wires, many, &g.ref_face)?;
                insert_wires_into_faces(internal, many, &g.ref_face)?;
                let parts: Vec<MapOfShape> = g
                    .faces
                    .iter()
                    .map(|f| {
                        let mut m = MapOfShape::new();
                        top_exp::map_shapes_set(f, &mut m, true, true);
                        m
                    })
                    .collect();
                for new in many {
                    let mut old: Vec<Shape> = Vec::new();
                    for x in Explorer::find(new, ShapeEnum::Edge) {
                        let e = as_e(&x);
                        if bt::degenerated(&e) || bt::is_closed_on_face(&e, &g.ref_face) {
                            continue;
                        }
                        let i = parts.iter().position(|m| m.contains(&e));
                        let f = i.and_then(|i| g.faces.get(i)).ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: an edge of no face"))?;
                        if !old.iter().any(|o| o.is_same(f)) {
                            old.push(f.clone());
                        }
                    }
                    put(&old, new);
                }
            }
        }
        Ok(())
    }
}

/// A surface that closes smoothly at an edge with two pcurves becomes periodic.
fn make_periodic(g: &mut Group, edge: &Edge) -> Result<()> {
    let ref_face = g.ref_face_fwd();
    let (c1, _, _) = need_pcurve(edge, &ref_face)?;
    let (c2, first, _) = need_pcurve(&as_e(&edge.reversed()), &ref_face)?;
    let (p1, p2) = (c1.value(first)?, c2.value(first)?);
    let along_u = (p1.x() - p2.x()).abs() > (p1.y() - p2.y()).abs();
    let i = if along_u { 0 } else { 1 };
    if g.periods[i] != 0. {
        return Ok(());
    }
    let mut spline: BSplineSurface = match &*g.base_surface {
        Surface::BSpline(b) => b.clone(),
        _ => {
            let a = ApproxSurface::new(&g.base_surface, 1.0e-4, [Cont::C1, Cont::C1], [14, 14], 16, 1)?;
            a.surface().cloned().ok_or(Error::Construction("GeomConvert_ApproxSurface"))?
        }
    };
    if along_u {
        spline.set_u_periodic();
        g.periods[0] = spline.u_period()?;
    } else {
        spline.set_v_periodic();
        g.periods[1] = spline.v_period()?;
    }
    // The C++ changes a spline surface in place, so that all pcurves on it stay valid; here they move to the new one.
    let mut edges = g.edges.clone();
    let surf: HSurface = Arc::new(Surface::BSpline(spline));
    if matches!(&*g.base_surface, Surface::BSpline(_)) {
        edges.extend(g.removed.iter().cloned());
        g.base_surface = surf.clone();
    }
    let old = g.ref_face_fwd();
    g.change_surface(surf, &edges, |x| {
        let e = as_e(&x.oriented(Orientation::Forward));
        Ok(pcurve(&e, &old).0.zip(pcurve(&as_e(&e.reversed()), &old).0).map(|(a, b)| [a, b]))
    })
}

/// Builds wires of the edges, each edge followed by the one that goes on from it in the parameters. `None` when that
/// fails somewhere.
fn build_wires(g: &mut Group, orientation: Orientation, mut ve_map: Lists, periods: (f64, f64), coord_tol: f64) -> Result<Option<Built>> {
    let b = Builder;
    let (uperiod, vperiod) = periods;
    let ref_face = g.ref_face_fwd();
    let mut built = Built::default();
    let mut used = MapOfShape::new();
    // More than half a period away from each other.
    let apart = |p: &Pnt2d, q: &Pnt2d| {
        (uperiod != 0. && (p.x() - q.x()).abs() > uperiod / 2.) || (vperiod != 0. && (p.y() - q.y()).abs() > vperiod / 2.)
    };
    while !g.edges.is_empty() {
        occt_parallel::tick();
        let mut istart = 0;
        while bt::degenerated(&as_e(&g.edges[istart])) && istart + 1 < g.edges.len() {
            occt_parallel::tick();
            istart += 1;
        }
        let start_edge = as_e(&g.edges[istart]);
        let wire = b.make_wire();
        b.add(&wire, &start_edge)?;
        remove_edge_from_map(&start_edge, &mut ve_map);
        let mut splitting = IndexedMapOfShape::new();
        let (Some(c), f, l) = pcurve(&start_edge, &ref_face) else {
            g.edges.remove(istart);
            continue;
        };
        let (start_vertex, mut cur_vertex) = top_exp::vertices(&start_edge, true);
        let (from, to) = if is_forward(&start_edge) { (f, l) } else { (l, f) };
        let start_point = c.value(from)?;
        let mut cur_point = c.value(to)?;
        let mut cur_edge = start_edge.clone();
        // The edges of the wire, and where each begins.
        let mut path = vec![(start_edge.clone(), start_point)];
        loop {
            occt_parallel::tick();
            let seam = |cur_edge: &Edge, cur_vertex: &Vertex, cur_point: &Pnt2d| {
                reconstruct_missed_seam(&g.removed, &ref_face, cur_edge, cur_vertex, cur_point, periods)
            };
            let mut next: Option<(Edge, Pnt2d)> = None;
            let list = ve_map.seek(&cur_vertex).cloned().unwrap_or_default();
            let at_start = cur_vertex.is_same(&start_vertex);
            if list.is_empty() && at_start {
                if !apart(&start_point, &cur_point) {
                    break;
                }
                next = seam(&cur_edge, &cur_vertex, &cur_point)?;
            }
            if next.is_none() {
                if !list.iter().any(|e| bt::degenerated(&as_e(e))) && list.len() > 1 {
                    splitting.add(&cur_vertex);
                }
                let mut follow: Vec<Shape> =
                    list.iter().filter(|e| !used.contains(e) && top_exp::first_vertex(&as_e(e), true).is_same(&cur_vertex)).cloned().collect();
                if follow.len() > 1 && uperiod == 0. && vperiod == 0. {
                    // Several ways on: the one furthest to the left.
                    if let Some((p, dir)) = direction_at(&cur_edge, &ref_face, true)? {
                        cur_point = p;
                        let mut max_angle = precision::REAL_FIRST;
                        let mut best = None;
                        for e in &follow {
                            let Some((_, d)) = direction_at(&as_e(e), &ref_face, false)? else { continue };
                            let angle = dir.angle(&d)?;
                            if angle > max_angle {
                                max_angle = angle;
                                best = Some(e.clone());
                            }
                        }
                        follow = best.into_iter().collect();
                    }
                }
                for x in &follow {
                    let e = as_e(x);
                    let (Some(c), f, l) = pcurve(&e, &ref_face) else { continue };
                    let (from, to) = if is_forward(&e) { (f, l) } else { (l, f) };
                    let p = c.value(from)?;
                    let (du, dv) = ((p.x() - cur_point.x()).abs(), (p.y() - cur_point.y()).abs());
                    let elsewhere = |d: f64, period: f64| period != 0. && d > coord_tol && (d - period).abs() > coord_tol;
                    if elsewhere(du, uperiod) || elsewhere(dv, vperiod) {
                        continue;
                    }
                    next = if (uperiod != 0. && du > uperiod / 2.) || (vperiod != 0. && dv > vperiod / 2.) {
                        // On the other side of the seam.
                        seam(&cur_edge, &cur_vertex, &cur_point)?
                    } else {
                        Some((e, c.value(to)?))
                    };
                    break;
                }
            }
            if next.is_none() {
                if uperiod == 0. && vperiod == 0. {
                    return Ok(None);
                }
                let near = |d: f64, period: f64| period == 0. || d.abs() < period / 2.;
                if at_start && near(start_point.x() - cur_point.x(), uperiod) && near(start_point.y() - cur_point.y(), vperiod) {
                    break;
                }
                next = seam(&cur_edge, &cur_vertex, &cur_point)?;
            }
            let Some((e, p)) = next else { return Ok(None) };
            path.push((e.clone(), cur_point));
            cur_point = p;
            cur_vertex = top_exp::last_vertex(&e, true);
            b.add(&wire, &e)?;
            used.add(&e);
            remove_edge_from_map(&e, &mut ve_map);
            cur_edge = e;
            if wire.nb_children() > 2 * (g.edges.len() + g.removed.len()) + 2 {
                // Seams can be taken again and again: the C++ would not end here.
                return Err(Error::Construction("ShapeUpgrade_UnifySameDomain: a wire does not close"));
            }
        }
        wire.set_closed(true);
        used.add(&start_edge);
        path.iter().for_each(|(e, _)| {
            built.edges.add(e);
        });
        g.edges.retain(|e| !used.contains(e));

        // A wire with a seam bounds a face of its own.
        if TIter::new(&wire, true, true).any(|e| bt::is_closed_on_face(&as_e(&e), &g.ref_face)) {
            let (s, loc) = bt::surface(&g.ref_face);
            let f = b.make_face_loc(s, &loc, 0.);
            let holes = holes_on_the_way(&mut path, &g.ref_face, coord_tol);
            if holes.is_empty() {
                b.add(&f, &wire)?;
            } else {
                b.add(&f, closed_wire(&path)?.as_shape())?;
                for h in &holes {
                    built.wires.push(closed_wire(h)?.as_shape().clone());
                }
            }
            built.faces.push(f.as_shape().oriented(orientation));
        } else if !splitting.is_empty() {
            split_wire(&wire, &ref_face, &splitting, &mut built.wires)?;
        } else {
            built.wires.push(wire.as_shape().clone());
        }
    }
    Ok(Some(built))
}

fn closed_wire(edges: &[(Edge, Pnt2d)]) -> Result<Wire> {
    let w = Builder.make_wire();
    for (e, _) in edges {
        Builder.add(&w, e)?;
    }
    w.set_closed(true);
    Ok(w)
}

/// Takes the holes out of a wire with a seam: ways without a seam that come back to where they began. The seam goes from one
/// edge of the surface to the other through the vertices of such a hole.
fn holes_on_the_way(path: &mut Vec<(Edge, Pnt2d)>, ref_face: &Face, tol: f64) -> Vec<Vec<(Edge, Pnt2d)>> {
    let mut holes = Vec::new();
    let mut end = 1;
    while end < path.len() {
        occt_parallel::tick();
        let at = path[end].1;
        let v = top_exp::first_vertex(&path[end].0, true);
        let back = (0..end).rev().take_while(|&i| !bt::is_closed_on_face(&path[i].0, ref_face)).find(|&i| {
            let p = path[i].1;
            (p.x() - at.x()).abs() <= tol && (p.y() - at.y()).abs() <= tol && top_exp::first_vertex(&path[i].0, true).is_same(&v)
        });
        match back {
            Some(i) if !bt::degenerated(&path[i].0) => {
                holes.push(path.drain(i..end).collect());
                end = i + 1;
            }
            _ => end += 1,
        }
    }
    holes
}

/// Wires of the edges that stay inside.
fn internal_wires(g: &mut Group) -> Result<Vec<Shape>> {
    let mut ve_map = Lists::new();
    for e in g.internal.iter() {
        top_exp::map_shapes_and_ancestors(e, ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
    }
    let mut wires = Vec::new();
    while !g.internal.is_empty() {
        occt_parallel::tick();
        let first = as_e(g.internal.find_key(1));
        g.internal.remove_from_index(1);
        remove_edge_from_map(&first, &mut ve_map);
        let wire = Builder.make_wire();
        Builder.add(&wire, &first)?;
        let mut ends = [first.clone(), first.clone()];
        let (v1, v2) = top_exp::vertices(&first, false);
        let mut v = [v1, v2];
        while !v[0].is_same(&v[1]) {
            occt_parallel::tick();
            let mut found = false;
            for i in 0..2 {
                let next = find(&ve_map, &v[i])?.iter().find(|e| !e.is_same(&ends[i])).cloned();
                let Some(x) = next else { continue };
                found = true;
                let e = as_e(&x);
                g.internal.remove_key(&e);
                remove_edge_from_map(&e, &mut ve_map);
                Builder.add(&wire, &e)?;
                let (a, b) = top_exp::vertices(&e, false);
                v[i] = if a.is_same(&v[i]) { b } else { a };
                ends[i] = e;
            }
            if !found {
                break;
            }
        }
        wires.push(wire.as_shape().clone());
    }
    Ok(wires)
}
