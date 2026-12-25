// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_DraftAngle.{hxx,cxx}`: tilts faces of a shape for pulling it out of a mould.

use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d};
use occt_brepbuilder::make_edge::MakeVertex;
use occt_brepbuilder::tools::is_really_closed;
use occt_brepbuilder2::brep_lib::curves::set_pcurve;
use occt_brepbuilder2::modifier::{Modification, Modifier};
use occt_brepbuilder2::reshape::{ReShape, Substitution};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::GeomSurface;
use occt_gp::{precision, Dir, Pln, Pnt, Vec2d};
use occt_int2d::GInter;
use occt_math::poly::epsilon;
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{
    top_exp, topods, Builder, DataMapOfShape, Edge, Explorer, Face, MapOfShape, Orientation, Shape, ShapeEnum, Vertex,
};

use crate::draft::{DraftErrorStatus, DraftModification};
use crate::error::{Error, Result};
use crate::shape_maps::{DataMapOfShapeListOfShape, DataMapOfShapeShape};

/// `BRepOffsetAPI_DraftAngle`. The base class `BRepBuilderAPI_ModifyShape` is `initial_shape`, `modifier`,
/// `modification`, `shape`, `done` and `generated`.
#[derive(Default)]
pub struct DraftAngle {
    initial_shape: Shape,
    modifier: Option<Modifier>,
    modification: Option<DraftModification>,
    shape: Shape,
    done: bool,
    generated: Vec<Shape>,
    vtx_to_replace: DataMapOfShapeShape,
    subs: ReShape,
}

impl DraftAngle {
    /// Without a shape: `init` has to follow.
    pub fn empty() -> Self {
        Self::default()
    }

    pub fn new(s: &Shape) -> Self {
        Self {
            initial_shape: s.clone(),
            modification: Some(DraftModification::new(s)),
            ..Self::default()
        }
    }

    /// Removes all faces.
    pub fn clear(&mut self) {
        if let Some(m) = &mut self.modification {
            m.clear();
        }
    }

    pub fn init(&mut self, s: &Shape) {
        self.initial_shape = s.clone();
        self.done = false;
        match &mut self.modification {
            Some(m) => m.init(s),
            None => self.modification = Some(DraftModification::new(s)),
        }
    }

    fn draft(&self) -> Result<&DraftModification> {
        self.modification.as_ref().ok_or(Error::NullObject("BRepOffsetAPI_DraftAngle: initial shape is not set"))
    }

    fn draft_mut(&mut self) -> Result<&mut DraftModification> {
        self.modification.as_mut().ok_or(Error::NullObject("BRepOffsetAPI_DraftAngle: initial shape is not set"))
    }

    /// Adds the face `f` and the faces tangent to it: `d` is the direction of pulling, `angle` the draft angle in
    /// radians;
    /// where the face meets `plane` it keeps its place. An angle up to 1.0e-4 does nothing. C++ default: `flag` = true.
    /// Ask `add_done` afterwards.
    pub fn add(&mut self, f: &Face, d: &Dir, angle: f64, plane: &Pln, flag: bool) -> Result<()> {
        if angle.abs() <= 1.0e-4 {
            return Ok(());
        }
        self.draft_mut()?.add(f, d, angle, plane, flag)?;
        Ok(())
    }

    /// Whether all faces could be added. If not, remove the face `problematic_shape` belongs to.
    pub fn add_done(&self) -> Result<bool> {
        Ok(self.draft()?.problematic_shape().is_null())
    }

    /// Removes the face `f` and those that were added with it.
    pub fn remove(&mut self, f: &Face) -> Result<()> {
        self.draft_mut()?.remove(f)
    }

    /// The face, edge or vertex that could not be computed.
    pub fn problematic_shape(&self) -> Result<&Shape> {
        Ok(self.draft()?.problematic_shape())
    }

    pub fn status(&self) -> Result<DraftErrorStatus> {
        Ok(self.draft()?.error())
    }

    /// All faces that were added with `f`.
    pub fn connected_faces(&mut self, f: &Face) -> Result<&[Shape]> {
        self.draft_mut()?.connected_faces(f)
    }

    /// All faces that were added.
    pub fn modified_faces(&mut self) -> Result<&[Shape]> {
        self.draft_mut()?.modified_faces()
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// The result.
    pub fn shape(&self) -> Result<&Shape> {
        if self.done {
            Ok(&self.shape)
        } else {
            Err(Error::NotDone("BRepOffsetAPI_DraftAngle::Shape"))
        }
    }

    /// The new face made from the tilted face `s`.
    pub fn generated(&mut self, s: &Shape) -> Result<&[Shape]> {
        self.generated.clear();
        if s.shape_type() == ShapeEnum::Face && self.has_new_surface(s)? {
            self.generated = vec![self.modified_shape(s)?];
        }
        Ok(&self.generated)
    }

    /// What became of the face `s`, which was not tilted itself.
    pub fn modified(&mut self, s: &Shape) -> Result<&[Shape]> {
        self.generated.clear();
        if s.shape_type() == ShapeEnum::Face && !self.has_new_surface(s)? {
            let m = self.modified_shape(s)?;
            if !m.is_same(s) {
                self.generated = vec![m];
            }
        }
        Ok(&self.generated)
    }

    fn has_new_surface(&self, s: &Shape) -> Result<bool> {
        Ok(self.draft()?.new_surface(&occt_topo::topods::face(s)?)?.is_some())
    }

    /// What became of the subshape `s`.
    pub fn modified_shape(&self, s: &Shape) -> Result<Shape> {
        if s.shape_type() == ShapeEnum::Vertex {
            if let Some(v) = self.vtx_to_replace.seek(s) {
                return Ok(v.clone());
            }
        }
        let modifier = self.modifier.as_ref().ok_or(Error::NotDone("BRepOffsetAPI_DraftAngle::ModifiedShape"))?;
        let ns = modifier.modified_shape(s)?;
        Ok(if self.vtx_to_replace.is_empty() { ns.clone() } else { self.subs.value(ns) })
    }

    /// `BRepOffsetAPI_DraftAngle::Build`. Ask `is_done` and `status` afterwards.
    pub fn build(&mut self) -> Result<()> {
        self.draft_mut()?.perform()?;
        if !self.draft()?.is_done() {
            self.done = false;
            return Ok(());
        }
        // BRepBuilderAPI_ModifyShape::DoModif: nothing to do when it is done already.
        if !self.done {
            let mut modifier = Modifier::new(&self.initial_shape);
            modifier.perform(self.draft()?)?;
            self.done = modifier.is_done();
            if self.done {
                self.shape = modifier.modified_shape(&self.initial_shape)?.clone();
            }
            self.modifier = Some(modifier);
        }
        self.correct_wires()?;
        self.correct_vertex_tol()
    }

    /// `BRepOffsetAPI_DraftAngle::CorrectWires`: where the other wires of a face cross its seam after the faces moved,
    /// cuts both and makes one wire of them.
    pub fn correct_wires(&mut self) -> Result<()> {
        let seams = Seams::new(&self.shape)?;
        let mut cuts = Cuts::default();
        for seam in &seams.0 {
            cuts.intersect(seam)?;
        }
        cuts.sort();
        let mut a_sub = Substitution::new();
        for ns in &cuts.non_seam {
            cuts.on_seam_of(ns, &seams, &mut a_sub)?;
        }
        for on in cuts.on_seams.borrow_mut().iter_mut() {
            on.sort_and_purge();
        }
        // The seams, and those of their first vertices that are left out with the edge there.
        let mut ve_map = DataMapOfShapeShape::new();
        for (e, seq) in cuts.e_map.iter() {
            let on = cuts.on_seams.borrow();
            let on = on.iter().find(|o| o.seam.is_same(e)).ok_or(MISSING)?;
            if let Some(new_edges) = cut_seam(&topods::edge(e)?, seq, on, &mut ve_map)? {
                a_sub.substitute(e, &new_edges);
            }
        }
        for (v, e) in ve_map.iter() {
            let Some(w) = seams.0.iter().find(|s| e.is_same(&s.edge)).map(|s| &s.wire) else {
                continue;
            };
            for x in TIterator::of(w) {
                let cur_e = topods::edge(&x)?;
                if cur_e.is_same(e) {
                    continue;
                }
                let (vfirst, vlast) = top_exp::vertices(&cur_e, false);
                if vfirst.is_same(v) || vlast.is_same(v) {
                    w.set_free(true);
                    Builder.remove(w, &cur_e)?;
                    break;
                }
            }
        }

        a_sub.build(&self.shape)?;
        if a_sub.is_copied(&self.shape) {
            if let Some(s) = a_sub.copy(&self.shape)?.first() {
                self.shape = s.clone();
            }
        }

        // The wires that crossed a seam go into its wire.
        let first_copy = |s: &Shape| -> Result<Shape> { a_sub.copy(s)?.first().cloned().ok_or(MISSING) };
        for (w, l) in cuts.ww_map.iter() {
            let cur_wire = first_copy(w)?;
            cur_wire.set_free(true);
            for x in l {
                let cur_face = topods::face(cuts.wf_map.find(x)?)?;
                let a_wire = first_copy(x)?;
                for e in TIterator::of(&a_wire) {
                    into_first_turn(&topods::edge(&e)?, &cur_face)?;
                }
                for e in TIterator::new(&a_wire, false, true) {
                    Builder.add(&cur_wire, &e)?;
                }
                let cur_face =
                    if a_sub.is_copied(&cur_face) { first_copy(&cur_face)? } else { cur_face.into_shape() };
                cur_face.set_free(true);
                Builder.remove(&cur_face, &a_wire)?;
            }
        }
        Ok(())
    }

    /// `BRepOffsetAPI_DraftAngle::CorrectVertexTol`: raises the tolerance of the vertices to that of the new edges. A
    /// vertex of the first shape is replaced by a new one.
    pub fn correct_vertex_tol(&mut self) -> Result<()> {
        let mut an_init_vertices = MapOfShape::new();
        let mut an_init_edges = MapOfShape::new();
        for e in Explorer::find(&self.initial_shape, ShapeEnum::Edge) {
            an_init_edges.add(&e);
            for v in TIterator::of(&e) {
                an_init_vertices.add(&v);
            }
        }
        self.vtx_to_replace.clear();
        let mut a_new_edges = MapOfShape::new();
        for an_e in Explorer::find(&self.shape, ShapeEnum::Edge) {
            if an_init_edges.contains(&an_e) || !a_new_edges.add(&an_e) {
                continue;
            }
            let an_e_tol = bt::tolerance_edge(&topods::edge(&an_e)?);
            let tol = an_e_tol + epsilon(an_e_tol);
            for x in TIterator::of(&an_e) {
                let a_vtx = topods::vertex(&x)?;
                if !an_init_vertices.contains(&a_vtx) {
                    Builder.update_vertex_tol(&a_vtx, tol)?;
                } else if let Some(v) = self.vtx_to_replace.seek(&a_vtx) {
                    Builder.update_vertex_tol(&topods::vertex(v)?, tol)?;
                } else if bt::try_tolerance_vertex(&a_vtx)? < an_e_tol {
                    let a_new_vtx = Builder.make_vertex(&bt::try_pnt(&a_vtx)?, tol).oriented(a_vtx.orientation());
                    self.vtx_to_replace.bind(&a_vtx, a_new_vtx.into_shape());
                }
            }
        }
        if self.vtx_to_replace.is_empty() {
            return Ok(());
        }
        self.subs.clear();
        for (old, new) in self.vtx_to_replace.iter() {
            self.subs.replace(old, new);
        }
        self.subs.apply(&self.shape, ShapeEnum::Shape)?;
        self.shape = self.subs.value(&self.shape);
        Ok(())
    }
}

const MISSING: Error = Error::NoSuchObject("BRepOffsetAPI_DraftAngle::CorrectWires");

/// A seam with its wire and face.
struct Seam {
    edge: Shape,
    wire: Shape,
    face: Shape,
}

struct Seams(Vec<Seam>);

impl Seams {
    fn new(shape: &Shape) -> Result<Self> {
        let mut seams = Vec::new();
        for face in Explorer::find(shape, ShapeEnum::Face) {
            for wire in TIterator::of(&face) {
                let mut emap = MapOfShape::new();
                for e in TIterator::of(&wire) {
                    emap.add(&e);
                }
                for edge in emap.iter() {
                    if is_really_closed(&topods::edge(edge)?, &topods::face(&face)?) {
                        seams.push(Seam { edge: edge.clone(), wire: wire.clone(), face: face.clone() });
                    }
                }
            }
        }
        Ok(Self(seams))
    }
}

/// An edge that crosses a seam: at each crossing the parameter on it, the seam and the parameter on that.
struct NonSeam {
    edge: Edge,
    pars: Vec<(f64, Shape, f64)>,
}

/// The cuts on a seam: parameter and vertex.
struct OnSeam {
    seam: Shape,
    cuts: Vec<(f64, Shape)>,
}

impl OnSeam {
    fn sort_and_purge(&mut self) {
        exchange_sort(&mut self.cuts, |c| c.0);
        let mut remove = true;
        while remove {
            occt_parallel::tick();
            remove = false;
            let mut i = 0;
            while i + 1 < self.cuts.len() {
                occt_parallel::tick();
                if (self.cuts[i].0 - self.cuts[i + 1].0).abs() <= precision::confusion() {
                    self.cuts.remove(i + 1);
                    remove = true;
                }
                i += 1;
            }
        }
    }
}

/// The sort of C++, which decides about the order of equal parameters.
fn exchange_sort<T>(v: &mut [T], key: impl Fn(&T) -> f64) {
    for i in 0..v.len() {
        for j in i + 1..v.len() {
            if key(&v[j]) < key(&v[i]) {
                v.swap(i, j);
            }
        }
    }
}

/// All crossings of seams and other wires.
#[derive(Default)]
struct Cuts {
    /// Seam: the parameters.
    e_map: DataMapOfShape<Vec<f64>>,
    non_seam: Vec<NonSeam>,
    on_seams: std::cell::RefCell<Vec<OnSeam>>,
    /// Crossed wire: its face.
    wf_map: DataMapOfShapeShape,
    /// Wire of a seam: the wires that cross it.
    ww_map: DataMapOfShapeListOfShape,
}

impl Cuts {
    /// Intersects the seam with the other wires of its face.
    fn intersect(&mut self, seam: &Seam) -> Result<()> {
        const TOL_INTER: f64 = 1.0e-7;
        let a_face = topods::face(&seam.face)?;
        let cur_edge = topods::edge(&seam.edge)?;
        // The two pcurves of the seam.
        let a_bac2d1 = BRepAdaptorCurve2d::new(&cur_edge, &a_face)?;
        let a_bac2d1r = BRepAdaptorCurve2d::new(&cur_edge.reversed(), &a_face)?;
        let a_surf = bt::surface(&a_face).0.ok_or(MISSING)?;
        let a_tol_cur_e = bt::tolerance_edge(&cur_edge);
        for a_wire in TIterator::of(&a_face) {
            if a_wire.is_same(&seam.wire) {
                continue;
            }
            let mut pts: Vec<Pnt> = Vec::new();
            let mut wadd = false;
            for x in TIterator::of(&a_wire) {
                let an_edge = topods::edge(&x)?;
                let a_bac2d2 = BRepAdaptorCurve2d::new(&an_edge, &a_face)?;
                let mut a_g_inter = GInter::new();
                a_g_inter.perform(a_bac2d1.adaptor(), a_bac2d2.adaptor(), TOL_INTER, TOL_INTER)?;
                if !a_g_inter.is_done() || a_g_inter.is_empty()? {
                    a_g_inter.perform(a_bac2d1r.adaptor(), a_bac2d2.adaptor(), TOL_INTER, TOL_INTER)?;
                    if !a_g_inter.is_done() || a_g_inter.is_empty()? {
                        continue;
                    }
                }
                wadd = true;
                if !self.wf_map.is_bound(&a_wire) {
                    self.wf_map.bind(&a_wire, seam.face.clone());
                }
                let ind = match self.non_seam.iter().position(|n| an_edge.is_same(&n.edge)) {
                    Some(i) => i,
                    None => {
                        self.non_seam.push(NonSeam { edge: an_edge.clone(), pars: Vec::new() });
                        self.non_seam.len() - 1
                    }
                };
                if !self.e_map.is_bound(&cur_edge) {
                    self.e_map.bind(&cur_edge, Vec::new());
                    self.on_seams.borrow_mut().push(OnSeam { seam: seam.edge.clone(), cuts: Vec::new() });
                }
                let a_tol_cmp = a_tol_cur_e.max(bt::tolerance_edge(&an_edge));
                for ip in a_g_inter.points() {
                    let a_p3d = a_surf.value(ip.value().x(), ip.value().y())?;
                    if pts.iter().any(|p| a_p3d.is_equal(p, a_tol_cmp)) {
                        continue;
                    }
                    pts.push(a_p3d);
                    self.e_map.change_find(&cur_edge)?.push(ip.param_on_first());
                    let pars = (ip.param_on_second(), seam.edge.clone(), ip.param_on_first());
                    self.non_seam[ind].pars.push(pars);
                }
            }
            if wadd {
                self.ww_map.bound_or_default(&seam.wire).push(a_wire);
            }
        }
        Ok(())
    }

    fn sort(&mut self) {
        for n in &mut self.non_seam {
            exchange_sort(&mut n.pars, |p| p.0);
        }
        for e in self.e_map.keys().to_vec() {
            if let Some(seq) = self.e_map.change_seek(&e) {
                exchange_sort(seq, |p| *p);
            }
        }
    }

    /// Cuts an edge where it crosses seams and notes the new vertices on those.
    fn on_seam_of(&self, ns: &NonSeam, seams: &Seams, a_sub: &mut Substitution) -> Result<()> {
        let an_edge = &ns.edge;
        let conf = precision::confusion();
        let (vfirst, vlast) = top_exp::vertices(an_edge, false);
        let (first_par, last_par) = bt::range(an_edge);
        let (par, seam_edge, par_on_seam) = ns.pars.first().ok_or(MISSING)?;
        if !seams.0.iter().any(|s| seam_edge.is_same(&s.edge)) {
            return Err(MISSING);
        }
        let note = |v: &Vertex, seam: &Shape, par: f64, tol: f64| -> Result<()> {
            Builder.update_vertex_on_edge(v, par, &topods::edge(seam)?, tol)?;
            let mut on = self.on_seams.borrow_mut();
            on.iter_mut().find(|o| o.seam.is_same(seam)).ok_or(MISSING)?.cuts.push((par, v.as_shape().clone()));
            Ok(())
        };
        let piece = |f: f64, l: f64, v1: &Vertex, v2: &Vertex, new_e: Edge| -> Result<Shape> {
            Builder.range(&new_e, f, l, false)?;
            let new_e = new_e.oriented(Orientation::Forward);
            Builder.add(&new_e, &v1.oriented(Orientation::Forward))?;
            Builder.add(&new_e, &v2.oriented(Orientation::Reversed))?;
            Ok(new_e.into_shape())
        };

        let mut firstind = 0;
        if (par - first_par).abs() <= conf {
            note(&vfirst, seam_edge, *par_on_seam, bt::try_tolerance_vertex(&vfirst)?)?;
            firstind = 1;
        }
        let mut new_edges = Vec::new();
        let mut prevpar = first_par;
        let mut prev_v = vfirst.clone();
        for (j, (par, seam_edge, par_on_seam)) in ns.pars.iter().enumerate().skip(firstind) {
            let new_e = an_edge.empty_copied();
            Builder.range(&new_e, prevpar, *par, false)?;
            let new_v;
            if j + 1 == ns.pars.len() && (par - last_par).abs() <= conf {
                new_v = vlast.clone();
                if firstind == 1 && j == 1 {
                    note(&vlast, seam_edge, *par_on_seam, bt::try_tolerance_vertex(&vlast)?)?;
                    break;
                }
            } else {
                new_v = MakeVertex::new(&BRepAdaptorCurve::new(&new_e)?.d0(*par)?);
                Builder.update_vertex_on_edge(&new_v, *par, &new_e, 10.0 * conf)?;
            }
            note(&new_v, seam_edge, *par_on_seam, 10.0 * conf)?;
            new_edges.push(piece(prevpar, *par, &prev_v, &new_v, new_e)?);
            prevpar = *par;
            prev_v = new_v;
        }
        if (prevpar - last_par).abs() > conf {
            new_edges.push(piece(prevpar, last_par, &prev_v, &vlast, an_edge.empty_copied())?);
        }
        a_sub.substitute(an_edge, &new_edges);
        Ok(())
    }
}

/// The parts of a seam outside the wires that cross it. `seq`: the parameters of all crossings; `on`: those with a
/// vertex of their own. Nothing when the last one is the end of the seam: C++ leaves the seam as it is then.
fn cut_seam(
    an_edge: &Edge,
    seq: &[f64],
    on: &OnSeam,
    ve_map: &mut DataMapOfShapeShape,
) -> Result<Option<Vec<Shape>>> {
    let conf = precision::confusion();
    let (vfirst, vlast) = top_exp::vertices(an_edge, false);
    let (first_par, last_par) = bt::range(an_edge);
    let vertex = |i: usize| on.cuts.get(i).map(|c| &c.1).ok_or(MISSING);
    let piece = |f: f64, l: f64, v1: &Shape, v2: &Shape| -> Result<Shape> {
        let new_e = an_edge.empty_copied();
        Builder.range(&new_e, f, l, false)?;
        let new_e = new_e.oriented(Orientation::Forward);
        Builder.add(&new_e, &v1.oriented(Orientation::Forward))?;
        Builder.add(&new_e, &v2.oriented(Orientation::Reversed))?;
        Ok(new_e.into_shape())
    };
    let mut new_edges = Vec::new();
    let mut fpar = first_par;
    let mut lpar = *seq.first().ok_or(MISSING)?;
    // Counted from 0: where the next parts begin.
    let mut firstind = 0;
    let mut onepoint = false;
    if (fpar - lpar).abs() <= conf {
        firstind = 1;
        fpar = seq[0];
        lpar = *seq.get(1).ok_or(MISSING)?;
    } else if seq.len() % 2 != 0 {
        // The seam begins inside another wire: that part is left out.
        ve_map.bind(&vfirst, an_edge.as_shape().clone());
        firstind = 1;
        fpar = seq[0];
        if seq.len() > 2 {
            lpar = seq[1];
        } else {
            onepoint = true;
        }
    }
    if !onepoint {
        new_edges.push(if firstind == 0 {
            piece(fpar, lpar, &vfirst, vertex(0)?)?
        } else {
            piece(fpar, lpar, vertex(0)?, vertex(1)?)?
        });
        let mut i = firstind + 1;
        while i + 1 < seq.len() {
            occt_parallel::tick();
            let j = on.cuts.iter().position(|c| (seq[i] - c.0).abs() <= conf).ok_or(MISSING)?;
            new_edges.push(piece(seq[i], seq[i + 1], vertex(j)?, vertex(j + 1)?)?);
            i += 2;
        }
    }
    let fpar = seq[seq.len() - 1];
    if (fpar - last_par).abs() <= conf {
        return Ok(None);
    }
    let last = on.cuts.last().map(|c| &c.1).ok_or(MISSING)?;
    new_edges.push(piece(fpar, last_par, last, &vlast)?);
    Ok(Some(new_edges))
}

/// Moves the pcurve of the edge on the face by a turn when it lies outside 0 to 2 * PI.
fn into_first_turn(an_edge: &Edge, cur_face: &Face) -> Result<()> {
    let two_pi = 2.0 * std::f64::consts::PI;
    let (the_surf, l) = bt::surface(cur_face);
    let (pfirst, plast) = bt::uv_points_face(an_edge, cur_face);
    let bc2d = BRepAdaptorCurve2d::new(an_edge, cur_face)?;
    let pmid = bc2d.value((bc2d.first_parameter() + bc2d.last_parameter()) / 2.0)?;
    let us = [pfirst.x(), plast.x(), pmid.x()];
    let mut offset = None;
    if us.iter().any(|u| u - two_pi > precision::confusion()) {
        offset = Some(Vec2d::new(-two_pi, 0.0));
    }
    if us.iter().any(|u| *u < -precision::confusion()) {
        offset = Some(Vec2d::new(two_pi, 0.0));
    }
    let Some(offset) = offset else {
        return Ok(());
    };
    if let Some(mut te) = an_edge.tshape().and_then(|t| t.edge_data_mut()) {
        let i = te.curves.iter().position(|c| c.is_gcurve() && c.is_curve_on_surface_sl(the_surf.as_ref(), &l));
        if let Some(i) = i {
            // C++ puts it at the end of the list.
            let mut gc = te.curves.remove(i);
            if let Some(pc) = gc.pcurve() {
                let mut pc = pc.as_ref().clone();
                pc.translate(&offset)?;
                set_pcurve(&mut gc, 0, Arc::new(pc));
            }
            te.curves.push(gc);
        }
    }
    Ok(())
}
