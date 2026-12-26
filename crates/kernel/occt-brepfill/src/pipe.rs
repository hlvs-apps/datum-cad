// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepFill_Pipe`: a profile of any kind (vertex, edge, wire, face, shell, compound) moved along a path.

use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_brepbuilder2::modifier::api::Transform as BRepTransform;
use occt_geom::{Curve, GeomAdaptorSurface, GeomCurve, Geom2dAdaptorCurve, Shape as GeomShape};
use occt_geomfill::location::CurveAndTrihedron;
use occt_geomfill::sweep::ApproxStyle;
use occt_geomfill::trihedron::{CorrectedFrenet, DiscreteTrihedron, Frenet, TrihedronKind, TrihedronLaw};
use occt_gp::precision::{confusion, p_confusion};
use occt_gp::{Pnt, Trsf};
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::top_loc::Location;
use occt_topo::top_tools::{IndexedDataMapOfShape, MapOfShape};
use occt_topo::topods::{self, Builder, Edge, Face, Iterator as TIterator, Shape, Vertex, Wire};

use crate::enums::TransitionStyle;
use crate::helpers::{bound, children, orient_closed_solid_shell, remove_locations_compound, trsf_from_mat_vec};
use crate::location_law::LocationLaw;
use crate::section_law::{SectionLaw, ShapeLaw};
use crate::section_placement::SectionPlacement;
use crate::sweep::{ShapeGrid, Sweep, SweepResult, TapeMap};
use crate::{Error, Result};

const NOT_DONE: Error = Error::NotDone("BRepFill_Pipe");

/// Adds a shape to the key's list unless it is there.
fn update_map(key: &Shape, value: &Shape, map: &mut IndexedDataMapOfShape<Vec<Shape>>) {
    let i = map.add(key, Vec::new());
    let list = map.change_from_index(i);
    if !list.iter().any(|s| value.is_same(s)) {
        list.push(value.clone());
    }
}

/// The edge's tolerance covers its 2D curve on the face at the end of the pipe.
fn update_tol_from_top_or_bottom_pcurve(face: &Face, edge: &Edge) -> Result<()> {
    const NCONTROL: i32 = 22;
    let (Some(pcurve), _, _, _) = tool::curve_on_surface(edge, face) else { return Ok(()) };
    let (Some(curve), fpar, lpar) = tool::curve_transformed(edge)? else { return Ok(()) };
    let surf = tool::surface_transformed(face)?.ok_or(Error::NullObject("BRepFill_Pipe"))?;
    let on = occt_brepadaptor::CurveOnSurface::new(
        occt_brepadaptor::Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&pcurve, fpar, lpar)?),
        GeomAdaptorSurface::new(&surf)?.into(),
    )?;
    let init_tol = tool::tolerance_edge(edge);
    let mut tol_tol = init_tol * init_tol;
    let delta = (lpar - fpar) / f64::from(NCONTROL);
    for i in 0..=NCONTROL {
        let par = fpar + f64::from(i) * delta;
        let sqdist = curve.value(par)?.square_distance(&on.value(par)?);
        if sqdist > tol_tol {
            tol_tol = sqdist;
        }
    }
    let tol = 1.00005 * tol_tol.sqrt();
    if tol >= init_tol {
        Builder.update_edge_tol(edge, tol)?;
        for v in children(edge.as_shape()) {
            Builder.update_vertex_tol(&topods::vertex(&v)?, tol)?;
        }
    }
    Ok(())
}

/// The rows of both tables.
fn stacked(a: Option<ShapeGrid>, b: &ShapeGrid) -> ShapeGrid {
    let Some(a) = a else { return b.clone() };
    let mut out = ShapeGrid::new(a.nb_rows() + b.nb_rows(), b.nb_cols());
    for j in 1..=b.nb_cols() {
        for i in 1..=a.nb_rows() {
            out.set(i, j, a.get(i, j).clone());
        }
        for i in 1..=b.nb_rows() {
            out.set(a.nb_rows() + i, j, b.get(i, j).clone());
        }
    }
    out
}

pub struct Pipe {
    my_spine: Wire,
    my_profile: Shape,
    my_shape: Shape,
    my_trsf: Trsf,
    my_loc: Option<LocationLaw>,
    my_sections: Option<ShapeGrid>,
    my_faces: Option<ShapeGrid>,
    my_edges: Option<ShapeGrid>,
    my_reversed_edges: MapOfShape,
    my_tapes: TapeMap,
    my_rails: TapeMap,
    my_cur_index_of_section_edge: usize,
    my_first: Shape,
    my_last: Shape,
    my_degmax: i32,
    my_segmax: i32,
    my_continuity: GeomShape,
    my_mode: TrihedronKind,
    my_force_approx_c1: bool,
    my_error_on_surf: f64,
    my_gen_map: IndexedDataMapOfShape<Vec<Shape>>,
}

impl Default for Pipe {
    fn default() -> Self {
        Self::empty()
    }
}

impl Pipe {
    pub fn empty() -> Self {
        Self {
            my_spine: Wire::default(),
            my_profile: Shape::default(),
            my_shape: Shape::default(),
            my_trsf: Trsf::default(),
            my_loc: None,
            my_sections: None,
            my_faces: None,
            my_edges: None,
            my_reversed_edges: MapOfShape::new(),
            my_tapes: TapeMap::new(),
            my_rails: TapeMap::new(),
            my_cur_index_of_section_edge: 1,
            my_first: Shape::default(),
            my_last: Shape::default(),
            my_degmax: 11,
            my_segmax: 100,
            my_continuity: GeomShape::C2,
            my_mode: TrihedronKind::CorrectedFrenet,
            my_force_approx_c1: false,
            my_error_on_surf: 0.0,
            my_gen_map: IndexedDataMapOfShape::new(),
        }
    }

    pub fn new(spine: &Wire, profile: &Shape) -> Result<Self> {
        let mut p = Self::empty();
        p.perform(spine, profile)?;
        Ok(p)
    }

    pub fn with_mode(spine: &Wire, profile: &Shape, mode: TrihedronKind, force_approx_c1: bool) -> Result<Self> {
        let mut p = Self::empty();
        if matches!(mode, TrihedronKind::Frenet | TrihedronKind::DiscreteTrihedron) {
            p.my_mode = mode;
        }
        if p.my_mode == TrihedronKind::DiscreteTrihedron {
            p.my_continuity = GeomShape::C0;
        }
        p.my_force_approx_c1 = force_approx_c1;
        p.perform(spine, profile)?;
        Ok(p)
    }

    pub fn perform(&mut self, spine: &Wire, profile: &Shape) -> Result<()> {
        self.my_sections = None;
        self.my_faces = None;
        self.my_edges = None;
        self.my_spine = spine.clone();
        self.my_profile = profile.clone();
        self.define_real_segmax()?;

        let law: Box<dyn TrihedronLaw> = match self.my_mode {
            TrihedronKind::Frenet => Box::new(Frenet::new()),
            TrihedronKind::DiscreteTrihedron => Box::new(DiscreteTrihedron::new()),
            _ => Box::new(CorrectedFrenet::new(false)),
        };
        let mut loc = LocationLaw::edge_3d_law(&self.my_spine, &CurveAndTrihedron::new(law))?;
        loc.transform_in_g0_law()?;
        self.my_trsf = *SectionPlacement::new(&mut loc, profile, &Vertex::default(), false, false)?.transformation();

        // The profile in the frame of the path, and at both ends of it.
        let the_prof = self.my_profile.located(Location::new(&self.my_trsf).multiplied(profile.location()));
        let (first, _) = loc.law(1)?.get_domain();
        let loc_first = self.motion(&mut loc, 1, first)?;
        self.my_first = remove_locations_compound(&self.moved_profile(&loc_first)?)?;
        let nb_law = loc.nb_law();
        let (_, last) = loc.law(nb_law)?.get_domain();
        let loc_last = self.motion(&mut loc, nb_law, last)?;
        self.my_last = if !loc.is_closed() || Location::new(&loc_first) != Location::new(&loc_last) {
            self.moved_profile(&loc_last)?
        } else {
            self.my_first.clone()
        };
        self.my_last = remove_locations_compound(&self.my_last)?;

        self.my_loc = Some(loc);
        self.my_shape = self.make_shape(&the_prof, &self.my_profile.clone(), &self.my_first.clone(), &self.my_last.clone())?;
        Ok(())
    }

    /// The motion of the profile to the parameter `u` of an edge of the path.
    fn motion(&self, loc: &mut LocationLaw, index: usize, u: f64) -> Result<Trsf> {
        let (m, v) = loc.law_mut(index)?.d0(u)?.ok_or(Error::Failure("BRepFill_Pipe: no frame"))?;
        let mut fila = trsf_from_mat_vec(&m, &v)?;
        fila.multiply(&self.my_trsf);
        Ok(fila)
    }

    fn moved_profile(&self, t: &Trsf) -> Result<Shape> {
        if Location::new(t).is_identity() {
            return Ok(self.my_profile.clone());
        }
        Ok(BRepTransform::new(&self.my_profile, t, true)?.shape()?.clone())
    }

    pub fn spine(&self) -> &Wire {
        &self.my_spine
    }
    pub fn profile(&self) -> &Shape {
        &self.my_profile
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

    /// The column of an edge of the path.
    fn spine_index(&self, e: &Edge) -> Result<usize> {
        let loc = self.my_loc.as_ref().ok_or(NOT_DONE)?;
        for ii in 1..=loc.nb_law() {
            if e.is_same(loc.edge(ii)?.as_shape()) {
                return Ok(ii);
            }
        }
        Err(Error::Domain("BRepFill_Pipe::Edge  : Edge not in the Spine"))
    }

    /// The face that an edge of the profile makes along an edge of the path. Where a sweep about an axis turns an edge
    /// into itself there is no face, and the edge that stands in the grid is given.
    pub fn face(&self, e_spine: &Edge, e_profile: &Edge) -> Result<Shape> {
        if tool::degenerated(e_profile) {
            return Ok(Shape::default());
        }
        let iprof = find_edge(&self.my_profile, e_profile, &mut 0)?;
        if iprof == 0 {
            return Err(Error::Domain("BRepFill_Pipe::Face : Edge not in the Profile"));
        }
        let ispin = self.spine_index(e_spine)?;
        Ok(self.my_faces.as_ref().ok_or(NOT_DONE)?.get(iprof, ispin).clone())
    }

    /// The edge that a vertex of the profile makes along an edge of the path.
    pub fn edge(&self, e_spine: &Edge, v_profile: &Vertex) -> Result<Edge> {
        let iprof = find_vertex(&self.my_profile, v_profile, &mut 0)?;
        if iprof == 0 {
            return Err(Error::Domain("BRepFill_Pipe::Edge : Vertex not in the Profile"));
        }
        let ispin = self.spine_index(e_spine)?;
        Ok(topods::edge(self.my_edges.as_ref().ok_or(NOT_DONE)?.get(iprof, ispin))?)
    }

    /// The edges of the profile at a vertex of the path.
    pub fn section(&self, v_spine: &Vertex) -> Result<Shape> {
        let loc = self.my_loc.as_ref().ok_or(NOT_DONE)?;
        let ispin = (1..=loc.nb_law() + 1).find(|&ii| v_spine.is_same(loc.vertex(ii).as_shape()));
        let ispin = ispin.ok_or(Error::Domain("BRepFill_Pipe::Section  : Vertex not in the Spine"))?;
        let comp = Builder.make_compound();
        let sections = self.my_sections.as_ref().ok_or(NOT_DONE)?;
        for ii in 1..=sections.nb_rows() {
            Builder.add(comp.as_shape(), sections.get(ii, ispin))?;
        }
        Ok(comp.into_shape())
    }

    /// The way of a point that moves with the profile.
    pub fn pipe_line(&mut self, point: &Pnt) -> Result<Wire> {
        let v = Builder.make_vertex(&point.transformed(&self.my_trsf), confusion());
        let r = self.sweep(ShapeLaw::from_vertex(&v, true)?, None)?;
        self.my_error_on_surf = r.error;
        self.build_history(&r, v.as_shape())?;
        Ok(topods::wire(&r.shape)?)
    }

    fn sweep(&mut self, mut section: ShapeLaw, bounds: Option<(&Shape, &Shape)>) -> Result<SweepResult> {
        let loc = self.my_loc.as_mut().ok_or(NOT_DONE)?;
        let mut sw = Sweep::new(&mut section, loc, true);
        if let Some((first, last)) = bounds {
            sw.set_bounds(&topods::wire(first)?, &topods::wire(last)?)?;
        }
        sw.set_force_approx_c1(self.my_force_approx_c1);
        sw.build(
            &mut self.my_reversed_edges,
            &mut self.my_tapes,
            &mut self.my_rails,
            TransitionStyle::Modified,
            self.my_continuity,
            ApproxStyle::Location,
            self.my_degmax,
            self.my_segmax,
        )?;
        Ok(sw.into_result())
    }

    fn make_shape(&mut self, s: &Shape, the_original_s: &Shape, first_shape: &Shape, last_shape: &Shape) -> Result<Shape> {
        let bb = Builder;
        let initial_length = self.my_faces.as_ref().map_or(0, ShapeGrid::nb_rows);
        let mut the_s = s.clone();
        let mut the_first = first_shape.clone();
        let mut the_last = last_shape.clone();
        let mut explode = false;
        let mut result = match s.shape_type() {
            ShapeEnum::Vertex => bb.make_wire().into_shape(),
            ShapeEnum::Edge => {
                for x in [&mut the_s, &mut the_first, &mut the_last] {
                    if !x.is_null() {
                        let w = bb.make_wire();
                        bb.add(w.as_shape(), x)?;
                        w.set_closed(tool::is_closed(x));
                        *x = w.into_shape();
                    }
                }
                let r = bb.make_shell().into_shape();
                r.set_closed(tool::is_closed(&r));
                r
            }
            ShapeEnum::Wire => bb.make_shell().into_shape(),
            ShapeEnum::Face => {
                explode = true;
                let r = bb.make_shell().into_shape();
                if !self.my_spine.closed() && !the_first.is_null() {
                    bb.add(&r, &the_first.reversed())?;
                }
                r.set_closed(tool::is_closed(&r));
                r
            }
            ShapeEnum::Shell => {
                explode = true;
                bb.make_compsolid().into_shape()
            }
            ShapeEnum::Compound => {
                explode = true;
                bb.make_compound().into_shape()
            }
            _ => return Err(Error::Domain("BRepFill_Pipe::profile contains solids")),
        };

        if explode {
            let parts = |s: &Shape| if s.is_null() { Vec::new() } else { children(s) };
            let (firsts, lasts, originals) = (parts(&the_first), parts(&the_last), children(the_original_s));
            for (i, part) in children(s).iter().enumerate() {
                let at = |l: &[Shape]| l.get(i).cloned().unwrap_or_default();
                let made = self.make_shape(part, &at(&originals), &at(&firsts), &at(&lasts))?;
                if the_s.shape_type() != ShapeEnum::Face {
                    bb.add(&result, &made)?;
                }
            }
        } else if the_s.shape_type() == ShapeEnum::Vertex {
            let r = self.sweep(ShapeLaw::from_vertex(&topods::vertex(&the_s)?, true)?, None)?;
            result = r.shape.clone();
            update_map(the_original_s, &result, &mut self.my_gen_map);
            self.my_error_on_surf = r.error;
            if r.sections.nb_cols() > 0 {
                self.my_first = r.sections.get(1, 1).clone();
                self.my_last = r.sections.get(1, r.sections.nb_cols()).clone();
            }
            self.build_history(&r, the_original_s)?;
        } else {
            let r = self.sweep(ShapeLaw::from_wire(&topods::wire(&the_s)?, true)?, Some((&the_first, &the_last)))?;
            result = r.shape.clone();
            self.my_error_on_surf = r.error;
            if let Some(s) = &self.my_sections {
                self.my_cur_index_of_section_edge = s.nb_rows() + 1;
            }
            self.my_faces = Some(stacked(self.my_faces.take(), &r.faces));
            self.my_sections = Some(stacked(self.my_sections.take(), &r.sections));
            self.my_edges = Some(stacked(self.my_edges.take(), &r.u_edges));
            self.build_history(&r, the_original_s)?;
        }

        if the_s.shape_type() != ShapeEnum::Face {
            return Ok(result);
        }
        // A face makes a solid: its walls, closed at both ends.
        let mut explo = Explorer::new(&result, ShapeEnum::Face, ShapeEnum::Shape);
        while explo.more() {
            occt_parallel::tick();
            self.rebuild_top_or_bottom_face(&explo.current().reversed(), true)?;
            explo.next();
        }
        let faces = self.my_faces.as_ref().ok_or(NOT_DONE)?;
        for ii in initial_length + 1..=faces.nb_rows() {
            for jj in 1..=faces.nb_cols() {
                let f = faces.get(ii, jj);
                if !f.is_null() && f.shape_type() == ShapeEnum::Face {
                    bb.add(&result, f)?;
                }
            }
        }
        if !self.my_spine.closed() {
            self.rebuild_top_or_bottom_face(&the_last, false)?;
            bb.add(&result, &the_last)?;
        }
        result.set_closed(true);
        let solid = orient_closed_solid_shell(&result)?;
        update_map(the_original_s, &solid, &mut self.my_gen_map);
        Ok(solid)
    }

    /// The number of spans of the path bounds the segments of the approximation.
    fn define_real_segmax(&mut self) -> Result<()> {
        let mut real_segmax = 0;
        for e in children(self.my_spine.as_shape()) {
            let (Some(mut c), first, last) = tool::curve_transformed(&topods::edge(&e)?)? else { continue };
            loop {
                occt_parallel::tick();
                c = match &*c {
                    Curve::Trimmed(t) => t.basis_curve().clone(),
                    Curve::Offset(o) => o.basis_curve().clone(),
                    _ => break,
                };
            }
            if let Curve::BSpline(bc) = &*c {
                let nb_knots = bc.nb_knots();
                let mut real_nb_knots = nb_knots;
                if first > bc.first_parameter() {
                    real_nb_knots -= bc.locate_u(first, p_confusion(), false).0 - 1;
                }
                if last < bc.last_parameter() {
                    real_nb_knots -= nb_knots - bc.locate_u(last, p_confusion(), false).1;
                }
                real_segmax += real_nb_knots - 1;
            }
        }
        self.my_segmax = self.my_segmax.max(real_segmax);
        Ok(())
    }

    /// Puts the edges of the walls into the wires of the face at an end.
    fn rebuild_top_or_bottom_face(&self, a_face: &Shape, is_top: bool) -> Result<()> {
        let secs = self.my_sections.as_ref().ok_or(NOT_DONE)?;
        let index_of_section = if is_top { 1 } else { secs.nb_cols() };
        let face = topods::face(a_face)?;
        for a_wire in children(a_face) {
            let mut edges = Vec::new();
            for an_edge in children(&a_wire) {
                let same = (self.my_cur_index_of_section_edge..=secs.nb_rows())
                    .map(|ii| secs.get(ii, index_of_section))
                    .find(|e| an_edge.is_same(e));
                if let Some(e) = same {
                    edges.push((an_edge, e.clone()));
                }
            }
            a_wire.set_free(true);
            for (init, res) in &edges {
                Builder.remove(&a_wire, init)?;
                update_tol_from_top_or_bottom_pcurve(&face, &topods::edge(res)?)?;
                Builder.add(&a_wire, res)?;
            }
        }
        Ok(())
    }

    /// What every edge and vertex of the section and of the path made.
    fn build_history(&mut self, r: &SweepResult, the_section: &Shape) -> Result<()> {
        if the_section.shape_type() == ShapeEnum::Wire {
            let mut wexp_sec = WireExplorer::new(&topods::wire(the_section)?)?;
            let mut inde = 0;
            while wexp_sec.more() {
                occt_parallel::tick();
                inde += 1;
                let an_edge = wexp_sec.current().clone();
                wexp_sec.next()?;
                if tool::degenerated(&an_edge) || self.my_gen_map.contains(an_edge.as_shape()) {
                    continue;
                }
                let (v0, v1) = top_exp::vertices(&an_edge, false);
                let mut u_index = [inde, inde + 1];
                if an_edge.orientation() == Orientation::Reversed {
                    u_index.swap(0, 1);
                }
                for (v, u) in [v0, v1].iter().zip(u_index) {
                    if !self.my_gen_map.contains(v.as_shape()) {
                        *bound(&mut self.my_gen_map, v.as_shape()) =
                            (1..=r.u_edges.nb_cols()).map(|jj| r.u_edges.get(u, jj)).filter(|e| !e.is_null()).cloned().collect();
                    }
                }
                *bound(&mut self.my_gen_map, an_edge.as_shape()) = r.tapes.get(inde - 1).map_or(Vec::new(), |t| children(t.as_shape()));
            }
        }

        let mut wexp = WireExplorer::new(&self.my_spine)?;
        let mut inde = 0;
        loop {
            occt_parallel::tick();
            let to_exit = !wexp.more();
            inde += 1;
            if !to_exit {
                for i in 1..=r.faces.nb_rows() {
                    update_map(wexp.current().as_shape(), r.faces.get(i, inde), &mut self.my_gen_map);
                }
            }
            for i in 1..=r.sections.nb_rows() {
                update_map(wexp.current_vertex().as_shape(), r.sections.get(i, inde), &mut self.my_gen_map);
            }
            if to_exit {
                return Ok(());
            }
            wexp.next()?;
        }
    }
}

/// The number of an edge among the edges of a profile, 0 when it is not there.
fn find_edge(s: &Shape, e: &Edge, initial_length: &mut usize) -> Result<usize> {
    let mut result = 0;
    match s.shape_type() {
        ShapeEnum::Edge => {
            *initial_length += 1;
            if s.is_same(e.as_shape()) {
                result = *initial_length;
            }
        }
        ShapeEnum::Wire => {
            let sec = ShapeLaw::from_wire(&topods::wire(s)?, false)?;
            for ii in 1..=sec.nb_law() {
                if e.is_same(sec.edge_at(ii)?.as_shape()) {
                    result = *initial_length + ii;
                    break;
                }
            }
            *initial_length += sec.nb_law();
        }
        ShapeEnum::Face | ShapeEnum::Shell | ShapeEnum::Compound => {
            let mut it = TIterator::of(s);
            while it.more() && result == 0 {
                occt_parallel::tick();
                result = find_edge(it.value(), e, initial_length)?;
                it.next();
            }
        }
        ShapeEnum::Solid | ShapeEnum::CompSolid => return Err(Error::Domain("BRepFill_Pipe::SOLID or COMPSOLID")),
        _ => {}
    }
    Ok(result)
}

/// The number of a vertex among the vertices of a profile, 0 when it is not there. As in OCCT the second wire of a
/// face is asked with numbers that run on from the first, so its vertices are not all found.
fn find_vertex(s: &Shape, v: &Vertex, initial_length: &mut usize) -> Result<usize> {
    let mut result = 0;
    match s.shape_type() {
        ShapeEnum::Vertex => {
            *initial_length += 1;
            if s.is_same(v.as_shape()) {
                result = *initial_length;
            }
        }
        ShapeEnum::Edge => {
            let (mut vf, mut vl) = top_exp::vertices(&topods::edge(s)?, false);
            if s.orientation() == Orientation::Reversed {
                std::mem::swap(&mut vf, &mut vl);
            }
            if vf.is_same(v.as_shape()) {
                result = *initial_length + 1;
            } else if vl.is_same(v.as_shape()) {
                result = *initial_length + 2;
            }
            *initial_length += 2;
        }
        ShapeEnum::Wire => {
            let mut sec = ShapeLaw::from_wire(&topods::wire(s)?, false)?;
            let start = *initial_length + 1;
            *initial_length += sec.nb_law() + 1;
            for ii in start..=*initial_length {
                if v.is_same(sec.vertex(ii, 0.0)?.as_shape()) {
                    result = ii;
                    break;
                }
            }
        }
        ShapeEnum::Face | ShapeEnum::Shell | ShapeEnum::Compound => {
            let mut it = TIterator::of(s);
            while it.more() && result == 0 {
                occt_parallel::tick();
                result = find_vertex(it.value(), v, initial_length)?;
                it.next();
            }
        }
        ShapeEnum::Solid | ShapeEnum::CompSolid => return Err(Error::Domain("BRepFill_Pipe::SOLID or COMPSOLID")),
        _ => {}
    }
    Ok(result)
}
