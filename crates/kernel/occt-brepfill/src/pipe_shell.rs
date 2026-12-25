// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepFill_PipeShell`: a shell swept from sections along a path.

use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_brepadaptor::{CompCurve, CurveAdaptor, SurfaceAdaptor};
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepbuilder2::modifier::api::{Copy as BRepCopy, Transform as BRepTransform};
use occt_extrema2::curve::AdCurve;
use occt_extrema2::int_cs::HInter;
use occt_geom::{GeomAdaptorSurface, Shape as GeomShape};
use occt_geomfill::law::{LawFunc, LawInterpol};
use occt_geomfill::location::{CurveAndTrihedron, GuideTrihedron, LocationGuide};
use occt_geomfill::sweep::ApproxStyle;
use occt_geomfill::trihedron::{
    ConstantBiNormal, CorrectedFrenet, DiscreteTrihedron, Fixed, Frenet, GuideTrihedronAC, GuideTrihedronPlan, PipeError,
    TrihedronKind, TrihedronLaw,
};
use occt_gp::precision::confusion;
use occt_gp::{Ax2, Dir, Pnt, Pnt2d, Trsf, Vec3};
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::top_tools::{IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, MapOfShape};
use occt_topo::topods::{self, Builder, Edge, Shape, Vertex, Wire};

use crate::brep_fill;
use crate::compatible_wires::CompatibleWires;
use crate::enums::{TransitionStyle, TypeOfContact};
use crate::helpers::{bound, children, not_null, orient_closed_solid_shell, point};
use crate::location_law::LocationLaw;
use crate::section::Section;
use crate::section_law::{NSections, SectionLaw, ShapeLaw};
use crate::section_placement::SectionPlacement;
use crate::sweep::{ShapeGrid, Sweep, SweepResult, TapeMap};
use crate::{Error, Result};

const NO_LOCATION: Error = Error::Construction("PipeShell: no law of location");
const NOT_FOUND: Error = Error::NoSuchObject("BRepFill_PipeShell::BuildHistory: a shape that the maps do not have");
const OUT_OF_RANGE: Error = Error::OutOfRange("BRepFill_PipeShell::BuildHistory: an edge beyond the rows of the shell");

/// Is every edge of the shape degenerated?
fn only_degenerated(s: &Shape) -> Result<bool> {
    let mut exp = Explorer::new(s, ShapeEnum::Edge, ShapeEnum::Shape);
    while exp.more() {
        occt_parallel::tick();
        if !tool::degenerated(&topods::edge(exp.current())?) {
            return Ok(false);
        }
        exp.next();
    }
    Ok(true)
}

/// `ComputeSection` in `BRepFill_PipeShell.cxx`.
fn compute_section(w1: &Wire, w2: &Wire, p1: f64, p2: f64) -> Result<Wire> {
    let mut cw = CompatibleWires::from_sections(&[w1.clone(), w2.clone()]);
    cw.set_percent(0.1);
    cw.perform(true)?;
    if !cw.is_done() {
        return Err(Error::NotDone("Uncompatible wires"));
    }
    let shapes: Vec<Shape> = cw.shapes().iter().map(|w| w.as_shape().clone()).collect();
    let mut sl = NSections::with_params(&shapes, &[], &[0.0, 1.0], 0.0, 1.0, false)?;
    let us = p1 / (p1 + p2);
    let res = sl.d0(us)?;
    Ok(topods::wire(&res)?)
}

/// `PerformTransition` in `BRepFill_PipeShell.cxx`.
fn perform_transition(mode: TransitionStyle, loc: &mut LocationLaw, angmin: f64) -> Result<()> {
    loc.delete_transform();
    if mode == TransitionStyle::Modified {
        loc.transform_in_g0_law()?;
    } else {
        loc.transform_in_compatible_law(angmin)?;
    }
    Ok(())
}

/// `PerformPlan` in `BRepFill_PipeShell.cxx`.
fn perform_plan(s: &mut Shape) -> Result<bool> {
    if only_degenerated(s)? {
        *s = Shape::default();
        return Ok(true);
    }
    let w = topods::wire(s)?;
    let (_, face_opt) = make_face_wire(&w, true)?;
    if let Some(f) = face_opt {
        *s = f.into_shape();
        Ok(true)
    } else {
        Ok(false)
    }
}

/// `IsSameOriented` in `BRepFill_PipeShell.cxx`.
fn is_same_oriented(the_face: &Shape, the_shell: &Shape) -> bool {
    let mut ef_map = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(the_shell, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_map);

    let mut face_exp = Explorer::new(the_face, ShapeEnum::Edge, ShapeEnum::Shape);
    while face_exp.more() {
        occt_parallel::tick();
        let cur_edge = face_exp.current();
        let idx = ef_map.find_index(cur_edge);
        if idx == 0 {
            face_exp.next();
            continue;
        }
        let cur_ori = cur_edge.orientation();
        let adj_faces = ef_map.find_from_index(idx);
        if let Some(adj_face) = adj_faces.first() {
            let mut adj_exp = Explorer::new(adj_face, ShapeEnum::Edge, ShapeEnum::Shape);
            while adj_exp.more() {
                occt_parallel::tick();
                let adj_edge = adj_exp.current();
                if adj_edge.is_same(cur_edge) {
                    return cur_ori != adj_edge.orientation();
                }
                adj_exp.next();
            }
        }
        face_exp.next();
    }
    true
}

/// `BuildBoundaries` in `BRepFill_PipeShell.cxx`: the wires at both ends. What is not found stays as it was.
fn build_boundaries(v_edges: &ShapeGrid, section: &dyn SectionLaw, bottom: &mut Shape, top: &mut Shape) -> Result<()> {
    let bb = Builder;
    let bottom_wire = bb.make_wire();
    let top_wire = bb.make_wire();
    let mut found_bottom = false;
    let mut found_top = false;
    let mut all_same = true;
    for i in 1..=section.nb_law() {
        let bottom_edge = v_edges.get(i, 1);
        if !bottom_edge.is_null() && bottom_edge.shape_type() == ShapeEnum::Edge {
            bb.add(bottom_wire.as_shape(), bottom_edge)?;
            found_bottom = true;
        }
        let top_edge = v_edges.get(i, v_edges.nb_cols());
        if !top_edge.is_null() && top_edge.shape_type() == ShapeEnum::Edge {
            bb.add(top_wire.as_shape(), top_edge)?;
            found_top = true;
        }
        if !bottom_edge.is_null() && !top_edge.is_null() && !bottom_edge.is_same(top_edge) {
            all_same = false;
        }
    }
    if section.is_u_closed() {
        bottom_wire.set_closed(true);
        top_wire.set_closed(true);
    }
    if found_bottom {
        *bottom = bottom_wire.into_shape();
    }
    if found_top {
        *top = top_wire.into_shape();
    }
    if all_same && found_bottom && found_top {
        *top = bottom.clone();
    }
    Ok(())
}

/// Port of OCCT 8.0.2 `BRepFill_PipeShell`.
pub struct PipeShell {
    my_spine: Wire,
    my_first: Shape,
    my_last: Shape,
    my_shape: Shape,
    my_seq: Vec<Section>,
    w_seq: Vec<Wire>,
    my_ind_of_sec: Vec<usize>,
    my_edge_new_edges: IndexedDataMapOfShape<Vec<Shape>>,
    my_gen_map: IndexedDataMapOfShape<Vec<Shape>>,
    my_tol3d: f64,
    my_bound_tol: f64,
    my_tol_angular: f64,
    angmin: f64,
    angmax: f64,
    my_max_degree: i32,
    my_max_segments: i32,
    my_force_approx_c1: bool,
    my_is_automatic_law: bool,
    my_law: Option<LawFunc>,
    my_location: Option<LocationLaw>,
    my_section: Option<Box<dyn SectionLaw>>,
    my_trihedron: TrihedronKind,
    my_transition: TransitionStyle,
    my_status: PipeError,
    my_error_on_surf: f64,
    my_is_build_history: bool,
}

impl PipeShell {
    pub fn new(spine: &Wire) -> Self {
        let s = spine.clone();
        if !s.is_null() && !s.as_shape().closed() {
            let (vf, vl) = top_exp::wire_vertices(&s);
            if vf.as_shape().is_same(vl.as_shape()) {
                s.as_shape().set_closed(true);
            }
        }
        Self {
            my_spine: s,
            my_first: Shape::default(),
            my_last: Shape::default(),
            my_shape: Shape::default(),
            my_seq: Vec::new(),
            w_seq: Vec::new(),
            my_ind_of_sec: Vec::new(),
            my_edge_new_edges: IndexedDataMapOfShape::new(),
            my_gen_map: IndexedDataMapOfShape::new(),
            my_tol3d: 1.0e-4,
            my_bound_tol: 1.0e-4,
            my_tol_angular: 1.0e-2,
            angmin: 1.0e-2,
            angmax: 6.0,
            my_max_degree: 11,
            my_max_segments: 100,
            my_force_approx_c1: false,
            my_is_automatic_law: false,
            my_law: None,
            my_location: None,
            my_section: None,
            my_trihedron: TrihedronKind::CorrectedFrenet,
            my_transition: TransitionStyle::Modified,
            my_status: PipeError::PipeOk,
            my_error_on_surf: 0.0,
            my_is_build_history: true,
        }
    }

    fn spine(&self) -> Result<&Wire> {
        not_null(&self.my_spine)?;
        Ok(&self.my_spine)
    }

    /// The sections have to be placed again after this.
    fn set_trihedron(&mut self, kind: TrihedronKind, law: Box<dyn TrihedronLaw>) -> Result<()> {
        self.my_trihedron = kind;
        self.my_location = Some(LocationLaw::edge_3d_law(self.spine()?, &CurveAndTrihedron::new(law))?);
        self.my_section = None;
        Ok(())
    }

    /// `Set(IsFrenet)`. As in OCCT the kind is `Frenet` for the corrected frame too.
    pub fn set_frenet(&mut self, is_frenet: bool) -> Result<()> {
        let law: Box<dyn TrihedronLaw> = if is_frenet { Box::new(Frenet::new()) } else { Box::new(CorrectedFrenet::new(false)) };
        self.set_trihedron(TrihedronKind::Frenet, law)
    }

    pub fn set_discrete(&mut self) -> Result<()> {
        self.set_trihedron(TrihedronKind::DiscreteTrihedron, Box::new(DiscreteTrihedron::new()))
    }

    pub fn set_fixed(&mut self, axe: &Ax2) -> Result<()> {
        let law = Fixed::new(&Vec3::from_dir(axe.direction()), &Vec3::from_dir(axe.x_direction()))?;
        self.set_trihedron(TrihedronKind::Fixed, Box::new(law))
    }

    pub fn set_constant_binormal(&mut self, binormal: &Dir) -> Result<()> {
        self.set_trihedron(TrihedronKind::ConstantNormal, Box::new(ConstantBiNormal::new(binormal)))
    }

    /// `Set(SpineSupport)`: the normal of the faces that the path lies on. False when they do not carry it.
    pub fn set_spine_support(&mut self, spine_support: &Shape) -> Result<bool> {
        let Some(law) = LocationLaw::edge_on_surf_law(self.spine()?, not_null(spine_support)?)? else { return Ok(false) };
        self.my_location = Some(law);
        self.my_trihedron = TrihedronKind::Darboux;
        self.my_section = None;
        Ok(true)
    }

    /// `Set(AuxiliarySpine, CurvilinearEquivalence, KeepContact)`: a second path leads the sections.
    pub fn set_auxiliary_spine(&mut self, auxiliary_spine: &Wire, curvilinear_equivalence: bool, keep_contact: TypeOfContact) -> Result<()> {
        if auxiliary_spine.is_null() {
            return Err(Error::Construction("PipeShell: null auxiliary spine"));
        }
        let mut the_guide = auxiliary_spine.clone();
        let sp_close = self.spine()?.closed();
        let guide_close = auxiliary_spine.closed();
        if keep_contact == TypeOfContact::ContactOnBorder {
            self.my_is_automatic_law = true;
        }
        if !sp_close && !guide_close {
            // The guide has to run as the path does.
            let mut cw = CompatibleWires::from_sections(&[self.my_spine.clone(), the_guide]);
            cw.set_percent(0.1);
            cw.perform(true)?;
            if !cw.is_done() {
                return Err(Error::NotDone("Uncompatible wires"));
            }
            the_guide = cw.shapes().get(1).ok_or(Error::NotDone("Uncompatible wires"))?.clone();
        } else if guide_close {
            let (sp_or, dir) = if sp_close {
                let d = CompCurve::new(&self.my_spine, false)?.d1(0.0)?;
                (d.p, d.d1)
            } else {
                let (vf, vl) = top_exp::wire_vertices(&self.my_spine);
                let mut sp_or = point(&vf)?;
                let p = point(&vl)?;
                let v = Vec3::from_points(&p, &sp_or);
                sp_or.bary_center(0.5, &p, 0.5);
                (sp_or, v)
            };
            the_guide = brep_fill::search_origin(&the_guide, &sp_or, &dir, 100.0 * self.my_tol3d)?;
        }
        let guide: CurveAdaptor = CompCurve::new(&the_guide, false)?.into();
        let contact = keep_contact != TypeOfContact::NoContact;
        if curvilinear_equivalence {
            self.my_trihedron = if contact { TrihedronKind::GuideACWithContact } else { TrihedronKind::GuideAC };
            let mut loc = LocationGuide::new(GuideTrihedron::Ac(Box::new(GuideTrihedronAC::new(&guide)?)))?;
            self.my_location = Some(LocationLaw::acr_law(&self.my_spine, &mut loc)?);
        } else {
            self.my_trihedron = if contact { TrihedronKind::GuidePlanWithContact } else { TrihedronKind::GuidePlan };
            let loc = LocationGuide::new(GuideTrihedron::Plan(Box::new(GuideTrihedronPlan::new(&guide)?)))?;
            self.my_location = Some(LocationLaw::edge_3d_law(&self.my_spine, &loc)?);
        }
        self.my_section = None;
        Ok(())
    }

    pub fn set_max_degree(&mut self, deg: i32) {
        self.my_max_degree = deg;
    }

    pub fn set_max_segments(&mut self, seg: i32) {
        self.my_max_segments = seg;
    }

    pub fn set_force_approx_c1(&mut self, force: bool) {
        self.my_force_approx_c1 = force;
    }

    pub fn set_build_history(&mut self, enable: bool) {
        self.my_is_build_history = enable;
    }

    pub fn add(&mut self, profile: &Shape, with_contact: bool, with_correction: bool) -> Result<()> {
        self.add_at(profile, &Vertex::default(), with_contact, with_correction)
    }

    pub fn add_at(&mut self, profile: &Shape, location: &Vertex, with_contact: bool, with_correction: bool) -> Result<()> {
        self.delete_profile(profile)?;
        let mut s = Section::new(profile, location, with_contact, with_correction)?;
        if self.my_is_automatic_law {
            self.my_seq.clear();
            s.set(true);
        }
        self.my_seq.push(s);
        self.my_section = None;
        self.reset_loc()?;
        if self.my_is_automatic_law {
            self.my_law = Some(self.automatic_law(profile)?);
        }
        Ok(())
    }

    /// The scale of the section along the path: how far the guide is from it, against where the section lies.
    fn automatic_law(&mut self, profile: &Shape) -> Result<LawFunc> {
        let loc = self.my_location.as_mut().ok_or(NO_LOCATION)?.law_mut(1)?.as_guide_mut().ok_or(NO_LOCATION)?;
        let (_, mut par_and_rad) = loc.compute_automatic_law()?;
        let bary_center = occt_gprop::brep_gprop::linear_properties(profile, false)?.centre_of_mass();
        let (_, face) = make_face_wire(&topods::wire(profile)?, true)?;
        let (plane, _) = tool::surface(&face.ok_or(Error::NotDone("BRepFill_PipeShell: a section without a plane"))?);
        let plane = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&plane.ok_or(Error::NullObject("PipeShell"))?)?);
        let curves = [loc.path().ok_or(NO_LOCATION)?.clone(), loc.guide().clone()];
        let mut on_spines = [Pnt::new(0.0, 0.0, 0.0); 2];
        for (c, on) in curves.into_iter().zip(&mut on_spines) {
            let mut min_dist = f64::MAX;
            for p in &HInter::perform(&AdCurve::new(c)?, &plane)?.points {
                let dist = bary_center.distance(&p.p);
                if dist < min_dist {
                    min_dist = dist;
                    *on = p.p;
                }
            }
        }
        let initial_width = on_spines[0].distance(&on_spines[1]);
        for p in &mut par_and_rad {
            *p = Pnt2d::new(p.x(), p.y() / initial_width);
        }
        let is_periodic = (par_and_rad[0].y() - par_and_rad[par_and_rad.len() - 1].y()).abs() < confusion();
        Ok(LawFunc::BSpFunc(LawInterpol::build(&par_and_rad, is_periodic)?))
    }

    pub fn set_law(
        &mut self,
        profile: &Shape,
        law: LawFunc,
        with_contact: bool,
        with_correction: bool,
    ) -> Result<()> {
        self.set_law_at(profile, law, &Vertex::default(), with_contact, with_correction)
    }

    pub fn set_law_at(
        &mut self,
        profile: &Shape,
        law: LawFunc,
        location: &Vertex,
        with_contact: bool,
        with_correction: bool,
    ) -> Result<()> {
        self.my_seq.clear();
        let mut s = Section::new(profile, location, with_contact, with_correction)?;
        s.set(true);
        self.my_seq.push(s);
        self.my_law = Some(law);
        self.my_section = None;
        self.reset_loc()
    }

    pub fn delete_profile(&mut self, profile: &Shape) -> Result<()> {
        if let Some(i) = self.my_seq.iter().position(|sec| profile.is_same(sec.original_shape())) {
            self.my_seq.remove(i);
            self.my_section = None;
        }
        self.reset_loc()
    }

    /// `ResetLoc`: the laws of location forget the sections.
    fn reset_loc(&mut self) -> Result<()> {
        if matches!(self.my_trihedron, TrihedronKind::GuidePlanWithContact | TrihedronKind::GuideACWithContact) {
            if let Some(loc) = &mut self.my_location {
                for i in 1..=loc.nb_law() {
                    if let Some(g) = loc.law_mut(i)?.as_guide_mut() {
                        g.erase_rotation();
                    }
                }
            }
        }
        Ok(())
    }

    pub fn is_ready(&self) -> bool {
        !self.my_seq.is_empty()
    }

    pub fn get_status(&self) -> PipeError {
        self.my_status
    }

    pub fn set_tolerance(&mut self, tol3d: f64, bound_tol: f64, tol_angular: f64) {
        self.my_tol3d = tol3d;
        self.my_bound_tol = bound_tol;
        self.my_tol_angular = tol_angular;
    }

    pub fn set_transition(&mut self, mode: TransitionStyle, angmin: f64, angmax: f64) {
        if self.my_transition != mode {
            self.my_section = None;
        }
        self.my_transition = mode;
        self.angmin = angmin;
        self.angmax = angmax;
    }

    pub fn shape(&self) -> &Shape {
        &self.my_shape
    }

    pub fn error_on_surface(&self) -> f64 {
        self.my_error_on_surf
    }

    pub fn first_shape(&self) -> &Shape {
        &self.my_first
    }

    pub fn last_shape(&self) -> &Shape {
        &self.my_last
    }

    pub fn generated(&self, s: &Shape) -> &[Shape] {
        self.my_gen_map.seek(s).map_or(&[], Vec::as_slice)
    }

    /// The section in the frame of the path: the wire, the motion, and the length of the path up to it.
    fn place(&mut self, sec: &Section) -> Result<(Wire, Trsf, f64)> {
        let loc = self.my_location.as_mut().ok_or(NO_LOCATION)?;
        let place = SectionPlacement::new(loc, sec.wire().as_shape(), sec.vertex(), sec.with_contact(), sec.with_correction())?;
        let w = topods::wire(BRepTransform::new(sec.wire().as_shape(), place.transformation(), true)?.shape()?)?;
        let param = place.abscissa_on_path(loc)?;
        Ok((w, *place.transformation(), param))
    }

    fn prepare(&mut self) -> Result<()> {
        if !self.is_ready() {
            return Err(Error::NotDone("PipeShell"));
        }
        // OCCT forgets the placed sections before it looks whether everything is ready.
        if self.my_location.is_some() && self.my_section.is_some() {
            return Ok(());
        }
        self.w_seq.clear();
        self.my_edge_new_edges.clear();
        self.my_ind_of_sec.clear();

        // Points are allowed at the ends alone, and not on their own.
        let n = self.my_seq.len();
        let points = self.my_seq.iter().map(|s| only_degenerated(s.wire().as_shape())).collect::<Result<Vec<bool>>>()?;
        if (n > 2 && points[1..n - 1].contains(&true)) || (n <= 2 && !points.contains(&false)) {
            return Err(Error::Failure("Wrong usage of punctual sections"));
        }

        if self.my_location.is_none() {
            if self.my_trihedron != TrihedronKind::CorrectedFrenet {
                return Err(Error::Construction("PipeShell"));
            }
            let law = CurveAndTrihedron::new(Box::new(CorrectedFrenet::new(false)));
            self.my_location = Some(LocationLaw::edge_3d_law(self.spine()?, &law)?);
        }
        perform_transition(self.my_transition, self.my_location.as_mut().ok_or(NO_LOCATION)?, self.angmin)?;

        self.my_section = Some(if n == 1 { self.one_section()? } else { self.many_sections()? });

        // The laws that keep contact with the guide have to know the section.
        if matches!(self.my_trihedron, TrihedronKind::GuidePlanWithContact | TrihedronKind::GuideACWithContact) {
            let loc = self.my_location.as_mut().ok_or(NO_LOCATION)?;
            let sec = self.my_section.as_ref().ok_or(NO_LOCATION)?.concatened_law()?;
            let (_, length) = loc.curvilinear_bounds(loc.nb_law())?;
            let (fs, l) = sec.get_domain();
            let delta = (l - fs) / length;
            let mut old_angle = 0.0;
            for ipath in 1..=loc.nb_law() {
                let (f, l) = loc.curvilinear_bounds(ipath)?;
                let g = loc.law_mut(ipath)?.as_guide_mut().ok_or(NO_LOCATION)?;
                old_angle = g.set(sec.copy_box(), true, fs + f * delta, fs + l * delta, old_angle)?;
            }
        }

        self.my_status = self.my_location.as_ref().ok_or(NO_LOCATION)?.get_status();
        if !self.my_section.as_ref().is_some_and(|s| s.is_done()) {
            self.my_status = PipeError::PipeNotOk;
        }
        Ok(())
    }

    fn one_section(&mut self) -> Result<Box<dyn SectionLaw>> {
        let sec = self.my_seq[0].clone();
        let (the_sect, _, _) = self.place(&sec)?;
        let law = if sec.is_law() {
            let l = self.my_law.clone().ok_or(Error::NullObject("PipeShell: missing law"))?;
            ShapeLaw::from_wire_and_law(&the_sect, l, true)?
        } else {
            ShapeLaw::from_wire(&the_sect, true)?
        };
        self.my_ind_of_sec.push(1);
        for e in children(the_sect.as_shape()) {
            bound(&mut self.my_edge_new_edges, &e).push(e.clone());
        }
        self.w_seq.push(the_sect);
        Ok(Box::new(law))
    }

    fn many_sections(&mut self) -> Result<Box<dyn SectionLaw>> {
        let loc = self.my_location.as_mut().ok_or(NO_LOCATION)?;
        let is_closed = loc.is_closed();
        let (_, v2) = loc.curvilinear_bounds(loc.nb_law())?;
        let v1 = 0.0;
        let n = self.my_seq.len();
        let mut param = Vec::new();
        let mut ind_sec: Vec<usize> = (1..=n).collect();
        let mut transformations = Vec::new();
        let mut ideb = None;
        let mut ifin = None;
        for (iseq, sec) in self.my_seq.clone().iter().enumerate() {
            let (w, trsf, p) = self.place(sec)?;
            param.push(p);
            self.w_seq.push(w);
            transformations.push(trsf);
            if p == v1 {
                ideb = Some(iseq);
            }
            if p == v2 {
                ifin = Some(iseq);
            }
        }

        if is_closed {
            // The path begins and ends with the same section. OCCT gives the repeated one no index of its own and sorts
            // past the end of the list then.
            if let Some(i) = ideb {
                param.push(v2);
                self.w_seq.push(self.w_seq[i].clone());
                ind_sec.push(self.w_seq.len());
            } else if let Some(i) = ifin {
                param.push(v1);
                self.w_seq.push(self.w_seq[i].clone());
                ind_sec.push(self.w_seq.len());
            } else {
                let mut min = 0;
                let mut max = 0;
                for i in 1..n {
                    if param[i] < param[min] {
                        min = i;
                    }
                    if param[i] > param[max] {
                        max = i;
                    }
                }
                let wres = compute_section(&self.w_seq[min], &self.w_seq[max], (param[min] - v1).abs(), (param[max] - v2).abs())?;
                for v in [v1, v2] {
                    param.push(v);
                    self.w_seq.push(wres.clone());
                    ind_sec.push(self.w_seq.len());
                }
            }
        }

        let mut play_again = true;
        while play_again {
            occt_parallel::tick();
            play_again = false;
            for i in 0..param.len() {
                for j in i + 1..param.len() {
                    if param[i] > param[j] {
                        param.swap(i, j);
                        self.w_seq.swap(i, j);
                        ind_sec.swap(i, j);
                        play_again = true;
                    }
                }
            }
        }
        for ii in 1..=n {
            if let Some(jj) = ind_sec.iter().position(|&x| x == ii) {
                self.my_ind_of_sec.push(jj + 1);
            }
        }

        let mut georges = CompatibleWires::from_sections(&self.w_seq);
        georges.set_percent(0.1);
        georges.perform(false)?;
        if !georges.is_done() {
            return Err(Error::Construction("PipeShell : uncompatible wires"));
        }
        let working: Vec<Shape> = georges.shapes().iter().map(|w| w.as_shape().clone()).collect();
        for w in &self.w_seq {
            let mut explo = Explorer::new(w.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape);
            while explo.more() {
                occt_parallel::tick();
                let e = topods::edge(explo.current())?;
                *bound(&mut self.my_edge_new_edges, e.as_shape()) = georges.generated_shapes(&e).to_vec();
                explo.next();
            }
        }
        Ok(Box::new(NSections::with_params(&working, &transformations, &param, v1, v2, true)?))
    }

    /// `n` sections along the path.
    pub fn simulate(&mut self, n: i32) -> Result<Vec<Shape>> {
        self.prepare()?;
        let loc = self.my_location.as_mut().ok_or(NO_LOCATION)?;
        let sec = self.my_section.as_mut().ok_or(NO_LOCATION)?;
        let nb_l = loc.nb_law();
        let (first_s, last) = sec.law(1)?.get_domain();
        let delta_s = last - first_s;
        let (_, length) = loc.curvilinear_bounds(nb_l)?;
        let mut delta = length;
        if n > 1 {
            delta /= f64::from(n - 1);
        }
        let (mut first, mut last) = loc.curvilinear_bounds(1)?;
        let mut list = Vec::new();
        let mut finis = false;
        let mut ii = 1;
        let mut u = 0.0;
        while !finis {
            occt_parallel::tick();
            if u >= length {
                u = length;
                finis = true;
            } else {
                if ii < nb_l {
                    (first, last) = loc.curvilinear_bounds(nb_l)?;
                }
                if u > last {
                    u = (last + first) / 2.0;
                }
                if u > first {
                    ii += 1;
                }
            }
            let us = first_s + (u / length) * delta_s;
            let w = sec.d0(us)?;
            list.push(loc.d0_shape(u, &w)?);
            u += delta;
        }
        Ok(list)
    }

    pub fn build(&mut self) -> Result<bool> {
        self.prepare()?;
        if self.my_status != PipeError::PipeOk {
            self.my_shape = Builder.make_shell().into_shape();
            return Ok(false);
        }
        let mut loc = self.my_location.take().ok_or(NO_LOCATION)?;
        let mut sec = match self.my_section.take() {
            Some(s) => s,
            None => {
                self.my_location = Some(loc);
                return Err(NO_LOCATION);
            }
        };
        let done = self.build_with(&mut loc, sec.as_mut());
        self.my_location = Some(loc);
        self.my_section = Some(sec);
        let done = done?;
        if !done {
            self.my_shape = Builder.make_shell().into_shape();
            if self.my_status == PipeError::PipeOk {
                self.my_status = PipeError::PipeNotOk;
            }
        }
        Ok(done)
    }

    fn build_with(&mut self, loc: &mut LocationLaw, sec: &mut dyn SectionLaw) -> Result<bool> {
        // The sections at both ends.
        let (first_s, last_s) = sec.law(1)?.get_domain();
        self.my_first = sec.d0(first_s)?;
        self.my_first = loc.d0_shape(0.0, &self.my_first)?;
        if sec.is_v_closed() && loc.is_closed() {
            if loc.is_g1(0, 1.0e-7, 1.0e-4)? >= 0 {
                self.my_last = self.my_first.clone();
            } else {
                self.my_first = Shape::default();
                self.my_last = Shape::default();
            }
        } else {
            let (_, length) = loc.curvilinear_bounds(loc.nb_law())?;
            self.my_last = sec.d0(last_s)?;
            self.my_last = loc.d0_shape(length, &self.my_last)?;
            // They must not share a TShape: the tolerances of what is built on them may differ.
            if self.my_first.is_partner(&self.my_last) {
                let copy = BRepCopy::new(&self.my_last, true)?;
                if copy.is_done() {
                    self.my_last = copy.shape()?.clone();
                }
            }
        }

        let mut sw = Sweep::new(sec, loc, true);
        sw.set_tolerance(self.my_tol3d, self.my_bound_tol, 1.0e-5, self.my_tol_angular);
        sw.set_angular_control(self.angmin, self.angmax);
        sw.set_force_approx_c1(self.my_force_approx_c1);
        let as_wire = |s: &Shape| if s.is_null() { Ok(Wire::default()) } else { topods::wire(s) };
        sw.set_bounds(&as_wire(&self.my_first)?, &as_wire(&self.my_last)?)?;
        let continuity = if self.my_trihedron == TrihedronKind::DiscreteTrihedron { GeomShape::C0 } else { GeomShape::C2 };
        sw.build(
            &mut MapOfShape::new(),
            &mut TapeMap::new(),
            &mut TapeMap::new(),
            self.my_transition,
            continuity,
            ApproxStyle::Location,
            self.my_max_degree,
            self.my_max_segments,
        )?;
        let r = sw.into_result();
        self.my_status = loc.get_status();
        if !(r.is_done && self.my_status == PipeError::PipeOk) {
            return Ok(false);
        }
        self.my_shape = r.shape.clone();
        self.my_error_on_surf = r.error;
        build_boundaries(&r.sections, sec, &mut self.my_first, &mut self.my_last)?;
        if sec.is_u_closed() && only_degenerated(&self.my_first)? && only_degenerated(&self.my_last)? {
            self.my_shape.set_closed(true);
        }
        if self.my_is_build_history {
            self.build_history(loc, sec, &r)?;
        }
        Ok(true)
    }

    pub fn make_solid(&mut self) -> Result<bool> {
        if self.my_shape.is_null() {
            return Err(Error::NotDone("PipeShell is not built"));
        }
        let mut b = self.my_shape.closed();
        let bs = Builder;
        if !b {
            if !self.my_first.is_null() && !self.my_last.is_null() {
                b = self.my_first.closed() && self.my_last.closed();
            }
            if b {
                b = perform_plan(&mut self.my_first)?;
                if b {
                    b = perform_plan(&mut self.my_last)?;
                    if b {
                        if !self.my_first.is_null()
                            && !is_same_oriented(&self.my_first, &self.my_shape)
                        {
                            self.my_first = self.my_first.reversed();
                        }
                        if !self.my_last.is_null()
                            && !is_same_oriented(&self.my_last, &self.my_shape)
                        {
                            self.my_last = self.my_last.reversed();
                        }
                        if !self.my_first.is_null() {
                            bs.add(&self.my_shape, &self.my_first)?;
                        }
                        if !self.my_last.is_null() {
                            bs.add(&self.my_shape, &self.my_last)?;
                        }
                        self.my_shape.set_closed(true);
                    }
                }
            }
        }
        if b {
            self.my_shape = orient_closed_solid_shell(&self.my_shape)?;
            self.my_shape.set_closed(true);
        }
        Ok(b)
    }

    /// What every edge and vertex of the sections and of the path made.
    fn build_history(&mut self, loc: &LocationLaw, sec_law: &dyn SectionLaw, r: &SweepResult) -> Result<()> {
        let bb = Builder;
        let (a_faces, an_u_edges, a_v_edges) = (&r.faces, &r.u_edges, &r.sections);
        let mut ind_wire: Vec<Option<Vec<Shape>>> = vec![None; an_u_edges.nb_rows() + 1];
        let index_of = |e: &Shape| -> Result<i32> { sec_law.index_of_edge(&topods::edge(e)?).ok_or(NOT_FOUND) };

        for (indw, sec_info) in self.my_seq.iter().enumerate() {
            let section = sec_info.original_shape();
            if sec_info.is_punctual() {
                let list = bound(&mut self.my_gen_map, section);
                for i in 1..=an_u_edges.nb_rows() {
                    for j in 1..=an_u_edges.nb_cols() {
                        list.push(an_u_edges.get(i, j).clone());
                    }
                }
                continue;
            }
            let the_wire = self.my_ind_of_sec.get(indw).and_then(|&i| self.w_seq.get(i - 1)).ok_or(OUT_OF_RANGE)?;
            let mut wexp_sec = WireExplorer::new(&topods::wire(section)?)?;
            let mut inde = 1;
            while wexp_sec.more() {
                occt_parallel::tick();
                let original = wexp_sec.current().clone();
                wexp_sec.next()?;
                if tool::degenerated(&topods::edge(&sec_info.modified_shape(original.as_shape()))?) {
                    continue;
                }
                let (v0, v1) = top_exp::vertices(&original, false);
                let sign = |forward: bool| if forward { 1 } else { -1 };
                let sign_of_an_edge = sign(original.orientation() == Orientation::Forward);

                // The same edge of the placed wire, and the pieces it was cut into.
                let mut the_edge = Edge::default();
                let mut wexp = WireExplorer::new(the_wire)?;
                let mut i = 1;
                while wexp.more() {
                    occt_parallel::tick();
                    the_edge = wexp.current().clone();
                    if i == inde {
                        break;
                    }
                    i += 1;
                    wexp.next()?;
                }
                inde += 1;
                let new_edges = self.my_edge_new_edges.seek(the_edge.as_shape()).ok_or(NOT_FOUND)?;
                let (Some(first_new), Some(last_new)) = (new_edges.first(), new_edges.last()) else { return Err(NOT_FOUND) };
                let a_shell = bb.make_shell();
                let mut sign_of_a_new_edge = 0;
                let mut sign_of_index = 0;
                for e in new_edges {
                    sign_of_a_new_edge = sign(e.orientation() == Orientation::Forward);
                    let ind = index_of(e)?;
                    sign_of_index = sign(ind > 0);
                    let tape = (ind.unsigned_abs() as usize).checked_sub(1).and_then(|i| r.tapes.get(i)).ok_or(OUT_OF_RANGE)?;
                    for f in children(tape.as_shape()) {
                        bb.add(a_shell.as_shape(), &f)?;
                    }
                }

                // The rows of the rails that start at the edge's vertices.
                let to_reverse = sign_of_an_edge * sign_of_a_new_edge * sign_of_index;
                let mut u_index = [index_of(first_new)?.abs(), index_of(last_new)?.abs() + to_reverse];
                if to_reverse == -1 {
                    u_index[0] += 1;
                    u_index[1] += 1;
                }
                if sec_law.is_u_closed() {
                    for u in &mut u_index {
                        if *u > sec_law.nb_law() as i32 {
                            *u = 1;
                        }
                    }
                }
                if sign_of_an_edge == -1 || sign_of_a_new_edge == -1 {
                    u_index.swap(0, 1);
                }

                let mut ve_map = IndexedDataMapOfShapeListOfShape::new();
                top_exp::map_shapes_and_ancestors(a_shell.as_shape(), ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
                for (v, u) in [v0, v1].iter().zip(u_index) {
                    if self.my_gen_map.contains(v.as_shape()) {
                        continue;
                    }
                    let u = usize::try_from(u).ok().filter(|u| (1..=an_u_edges.nb_rows()).contains(u)).ok_or(OUT_OF_RANGE)?;
                    if ind_wire[u].is_none() {
                        ind_wire[u] = rail(an_u_edges, u, &ve_map, loc.is_closed())?;
                    }
                    if let Some(w) = &ind_wire[u] {
                        *bound(&mut self.my_gen_map, v.as_shape()) = w.clone();
                    }
                }
                *bound(&mut self.my_gen_map, original.as_shape()) = children(a_shell.as_shape());
            }
        }

        // The edges and vertices of the path.
        let mut wexp = WireExplorer::new(&self.my_spine)?;
        let mut inde = 0;
        loop {
            occt_parallel::tick();
            let to_exit = !wexp.more();
            inde += 1;
            if !to_exit {
                let list = bound(&mut self.my_gen_map, wexp.current().as_shape());
                if inde <= a_faces.nb_cols() {
                    for i in 1..=a_faces.nb_rows() {
                        let f = a_faces.get(i, inde);
                        if !f.is_null() && f.shape_type() == ShapeEnum::Face {
                            list.push(f.clone());
                        }
                    }
                }
            }
            let list = bound(&mut self.my_gen_map, wexp.current_vertex().as_shape());
            if inde <= a_v_edges.nb_cols() {
                for i in 1..=a_v_edges.nb_rows() {
                    let vshape = a_v_edges.get(i, inde);
                    if vshape.is_null() {
                        continue;
                    }
                    let flat = |s: &Shape| matches!(s.shape_type(), ShapeEnum::Edge | ShapeEnum::Face);
                    if flat(vshape) {
                        list.push(vshape.clone());
                        continue;
                    }
                    for sub in children(vshape) {
                        if flat(&sub) {
                            list.push(sub);
                        } else {
                            list.extend(children(&sub));
                        }
                    }
                }
            }
            if to_exit {
                return Ok(());
            }
            wexp.next()?;
        }
    }
}

/// The edges along the path in row `u`, one after the other. Where round corners leave a gap between them, the edge
/// of the shell that closes it comes in between.
fn rail(an_u_edges: &ShapeGrid, u: usize, ve_map: &IndexedDataMapOfShapeListOfShape, path_closed: bool) -> Result<Option<Vec<Shape>>> {
    let bridge = |from: &Vertex, to: &Vertex, but: &Edge| -> Result<Option<Shape>> {
        for candidate in ve_map.seek(from.as_shape()).ok_or(NOT_FOUND)? {
            if candidate.is_same(but.as_shape()) {
                continue;
            }
            let (v1, v2) = top_exp::vertices(&topods::edge(candidate)?, false);
            if v1.is_same(to.as_shape()) || v2.is_same(to.as_shape()) {
                return Ok(Some(candidate.clone()));
            }
        }
        Ok(None)
    };
    if an_u_edges.get(u, 1).is_null() {
        return Ok(None);
    }
    let first_edge = topods::edge(an_u_edges.get(u, 1))?;
    let (first_vertex, mut cur_vertex) = top_exp::vertices(&first_edge, false);
    // In a wire, as in OCCT: an edge that is part of something can no longer be changed (`TopoDS_TShape::Free`).
    let wire = Builder.make_wire();
    Builder.add(wire.as_shape(), first_edge.as_shape())?;
    let mut cur_edge = Edge::default();
    for jj in 2..=an_u_edges.nb_cols() {
        cur_edge = topods::edge(an_u_edges.get(u, jj))?;
        let (vfirst, vlast) = top_exp::vertices(&cur_edge, false);
        if !cur_vertex.is_same(vfirst.as_shape()) {
            if let Some(e) = bridge(&vfirst, &cur_vertex, &cur_edge)? {
                Builder.add(wire.as_shape(), &e)?;
            }
        }
        cur_vertex = vlast;
        Builder.add(wire.as_shape(), cur_edge.as_shape())?;
    }
    if path_closed && !cur_vertex.is_same(first_vertex.as_shape()) {
        if let Some(e) = bridge(&cur_vertex, &first_vertex, &cur_edge)? {
            Builder.add(wire.as_shape(), &e)?;
        }
    }
    Ok(Some(children(wire.as_shape())))
}
