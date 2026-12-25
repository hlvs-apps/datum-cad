// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKOffset/BRepOffsetAPI/BRepOffsetAPI_ThruSections.{hxx,cxx}`.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0
//!
//! Original copyright:
//! Copyright (c) 1995-1999 Matra Datavision
//! Copyright (c) 1999-2014 OPEN CASCADE SAS

use std::sync::Arc;

use occt_approx::bspl_compute_line::ParametrizationType;
use occt_brepadaptor::brep::BRepAdaptorSurface;
use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_brepbuilder::make_face::MakeFace;
use occt_brepbuilder2::brep_lib::regularity::encode_regularity;
use occt_brepbuilder2::brep_lib::same_parameter::{same_parameter_edge, same_parameter_edge_ext};
use occt_brepbuilder2::find_surface::{find_plane, make_face_wire};
use occt_brepbuilder2::reshape::ReShape;
use occt_convert::conic::ParameterisationType;
use occt_convert::geom_convert::CompCurveToBSplineCurve;
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{BSplineCurve, BSplineSurface, Curve, GeomSurface, HCurve, HSurface, Shape as GeomShape, Surface, SurfaceType};
use occt_geomfill::app_blend::{AppBlendApprox, AppSurf};
use occt_geomfill::profiler::{GeomFillLine, GeomFillSectionGenerator};
use occt_gp::precision::{confusion, is_infinite, p_confusion};
use occt_gp::{Dir2d, Pnt2d};
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::top_tools::{IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape};
use occt_topo::topods::{self, Builder, Edge, Face, Shape, Shell, Vertex, Wire};

use crate::compatible_wires::CompatibleWires;
use crate::enums::ThruSectionErrorStatus;
use crate::generator::Generator;
use crate::helpers::{bind, children, edge_to_bspline, orient_closed_solid_shell, point, vertex_tolerance, wire_edges};
use crate::{Error, Result};

/// `PreciseUpar`: the knot next to a parameter.
fn precise_u_par(u: f64, surf: &BSplineSurface) -> Result<f64> {
    let (i1, i2) = surf.locate_u(u, p_confusion(), false)?;
    let (u1, u2) = (surf.u_knot(i1)?, surf.u_knot(i2)?);
    Ok(if u - u1 < u2 - u { u1 } else { u2 })
}

fn sub_shapes(s: &Shape, kind: ShapeEnum) -> Vec<Shape> {
    let mut it = Explorer::new(s, kind, ShapeEnum::Shape);
    let mut v = Vec::new();
    while it.more() {
        occt_parallel::tick();
        v.push(it.current().clone());
        it.next();
    }
    v
}

fn all_degenerated(edges: &[Shape]) -> Result<bool> {
    for e in edges {
        if !tool::degenerated(&topods::edge(e)?) {
            return Ok(false);
        }
    }
    Ok(true)
}

fn ancestors(s: &Shape, sub: ShapeEnum, of: ShapeEnum) -> IndexedDataMapOfShapeListOfShape {
    let mut m = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(s, sub, of, &mut m);
    m
}

fn find<'a>(m: &'a IndexedDataMapOfShapeListOfShape, k: &Shape) -> Result<&'a [Shape]> {
    m.seek(k).map(Vec::as_slice).ok_or(Error::NoSuchObject("NCollection_IndexedDataMap::FindFromKey"))
}

/// `PerformPlan`: the face that closes one end; a null face when the end is a point, none when it cannot be closed.
fn perform_plan(w: &Wire, pres_pln: f64) -> Result<Option<Face>> {
    if all_degenerated(&children(w.as_shape()))? {
        return Ok(Some(Face::default()));
    }
    if let Some(pl) = find_plane(w.as_shape(), pres_pln)? {
        let plane: HSurface = Arc::new(Surface::Plane(pl));
        return Ok(Some(MakeFace::surface_wire(&plane, w, true)?.face_result()?.clone()));
    }
    Ok(make_face_wire(w, false)?.1)
}

/// `IsSameOriented`: whether the face lies on the same side as the shell.
fn is_same_oriented(face: &Face, shell: &Shell) -> Result<bool> {
    let edge = Explorer::new(face.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape).current().clone();
    let map = ancestors(shell.as_shape(), ShapeEnum::Edge, ShapeEnum::Face);
    let adjacent = find(&map, &edge)?.first().ok_or(Error::NoSuchObject("NCollection_List::First"))?;
    let edges = sub_shapes(adjacent, ShapeEnum::Edge);
    let other = edges.iter().find(|e| e.is_same(&edge)).or(edges.last());
    Ok(other.map(Shape::orientation) != Some(edge.orientation()))
}

/// `MakeSolid`: closes the ends and makes a solid that is finite.
fn make_solid(shell: &Shell, wire1: &Wire, wire2: &Wire, pres_pln: f64) -> Result<(Shape, Face, Face)> {
    let bb = Builder;
    let (mut face1, mut face2) = (Face::default(), Face::default());
    if !shell.closed() {
        if let Some(f) = perform_plan(wire1, pres_pln)? {
            face1 = f;
            if let Some(f) = perform_plan(wire2, pres_pln)? {
                face2 = f;
                for f in [&mut face1, &mut face2] {
                    if !f.is_null() && !is_same_oriented(f, shell)? {
                        *f = f.reversed();
                    }
                }
                for f in [&face1, &face2] {
                    if !f.is_null() {
                        bb.add(shell.as_shape(), f.as_shape())?;
                    }
                }
                shell.set_closed(true);
            }
        }
    }
    let solid = orient_closed_solid_shell(shell.as_shape())?;
    solid.set_closed(true);
    Ok((solid, face1, face2))
}

/// Port of OCCT 8.0.2 `BRepOffsetAPI_ThruSections`.
pub struct ThruSections {
    my_wires: Vec<Wire>,
    my_input_wires: Vec<Wire>,
    my_is_solid: bool,
    my_is_ruled: bool,
    my_w_check: bool,
    my_mutable_input: bool,
    my_pres3d: f64,
    my_first: Shape,
    my_last: Shape,
    my_shape: Shape,
    my_done: bool,
    my_edge_face: IndexedDataMapOfShape<Shape>,
    my_param_type: ParametrizationType,
    my_deg_max: i32,
    my_continuity: GeomShape,
    my_crit_weights: [f64; 3],
    my_use_smoothing: bool,
    my_status: ThruSectionErrorStatus,
    my_nb_edges_in_section: usize,
    my_degen1: bool,
    my_degen2: bool,
    my_edge_new_indices: IndexedDataMapOfShape<Vec<usize>>,
    my_vertex_index: IndexedDataMapOfShape<i32>,
    my_generator: Option<Generator>,
}

impl ThruSections {
    pub fn new(is_solid: bool, ruled: bool, pres3d: f64) -> Self {
        Self {
            my_wires: Vec::new(),
            my_input_wires: Vec::new(),
            my_is_solid: is_solid,
            my_is_ruled: ruled,
            my_w_check: true,
            my_mutable_input: true,
            my_pres3d: pres3d,
            my_first: Shape::default(),
            my_last: Shape::default(),
            my_shape: Shape::default(),
            my_done: false,
            my_edge_face: IndexedDataMapOfShape::new(),
            my_param_type: ParametrizationType::ChordLength,
            my_deg_max: 8,
            my_continuity: GeomShape::C2,
            my_crit_weights: [0.4, 0.2, 0.4],
            my_use_smoothing: false,
            my_status: ThruSectionErrorStatus::NotDone,
            my_nb_edges_in_section: 0,
            my_degen1: false,
            my_degen2: false,
            my_edge_new_indices: IndexedDataMapOfShape::new(),
            my_vertex_index: IndexedDataMapOfShape::new(),
            my_generator: None,
        }
    }

    pub fn init(&mut self, is_solid: bool, ruled: bool, pres3d: f64) {
        self.my_is_solid = is_solid;
        self.my_is_ruled = ruled;
        self.my_pres3d = pres3d;
        self.my_w_check = true;
        self.my_mutable_input = true;
        self.my_param_type = ParametrizationType::ChordLength;
        // (8 in the constructor.)
        self.my_deg_max = 6;
        self.my_continuity = GeomShape::C2;
        self.my_crit_weights = [0.4, 0.2, 0.4];
        self.my_use_smoothing = false;
        self.my_status = ThruSectionErrorStatus::NotDone;
    }

    pub fn add_wire(&mut self, wire: &Wire) {
        self.my_wires.push(wire.clone());
        self.my_input_wires.push(wire.clone());
    }

    pub fn add_vertex(&mut self, a_vertex: &Vertex) -> Result<()> {
        let bb = Builder;
        let deg_edge = bb.make_edge_empty();
        let vf = a_vertex.oriented(Orientation::Forward);
        let vr = a_vertex.oriented(Orientation::Reversed);
        bb.add(deg_edge.as_shape(), vf.as_shape())?;
        bb.add(deg_edge.as_shape(), vr.as_shape())?;
        bb.degenerated(&deg_edge, true)?;

        let deg_wire = bb.make_wire();
        bb.add(deg_wire.as_shape(), deg_edge.as_shape())?;
        deg_wire.as_shape().set_closed(true);
        self.my_wires.push(deg_wire.clone());
        self.my_input_wires.push(deg_wire);
        Ok(())
    }

    pub fn check_compatibility(&mut self, check: bool) {
        self.my_w_check = check;
    }

    pub fn set_par_type(&mut self, par_type: ParametrizationType) {
        self.my_param_type = par_type;
    }

    pub fn par_type(&self) -> ParametrizationType {
        self.my_param_type
    }

    pub fn set_continuity(&mut self, cont: GeomShape) {
        self.my_continuity = cont;
    }

    pub fn continuity(&self) -> GeomShape {
        self.my_continuity
    }

    pub fn set_criterium_weight(&mut self, w1: f64, w2: f64, w3: f64) {
        if w1 < 0.0 || w2 < 0.0 || w3 < 0.0 {
            self.my_status = ThruSectionErrorStatus::Failed;
            return;
        }
        self.my_crit_weights = [w1, w2, w3];
    }

    pub fn criterium_weight(&self) -> (f64, f64, f64) {
        (
            self.my_crit_weights[0],
            self.my_crit_weights[1],
            self.my_crit_weights[2],
        )
    }

    pub fn set_max_degree(&mut self, max_deg: i32) {
        self.my_deg_max = max_deg;
    }

    pub fn max_degree(&self) -> i32 {
        self.my_deg_max
    }

    pub fn set_smoothing(&mut self, use_var: bool) {
        self.my_use_smoothing = use_var;
    }

    pub fn use_smoothing(&self) -> bool {
        self.my_use_smoothing
    }

    pub fn set_mutable_input(&mut self, is_mutable: bool) {
        self.my_mutable_input = is_mutable;
    }

    pub fn is_mutable_input(&self) -> bool {
        self.my_mutable_input
    }

    pub fn get_status(&self) -> ThruSectionErrorStatus {
        self.my_status
    }

    pub fn is_done(&self) -> bool {
        self.my_done
    }

    pub fn shape(&self) -> &Shape {
        &self.my_shape
    }

    pub fn first_shape(&self) -> &Shape {
        &self.my_first
    }

    pub fn last_shape(&self) -> &Shape {
        &self.my_last
    }

    /// `GeneratedFace`: the face that starts at an edge of a section; null when there is none.
    pub fn generated_face(&self, edge: &Shape) -> Shape {
        self.my_edge_face.seek(edge).cloned().unwrap_or_default()
    }

    pub fn build(&mut self) -> Result<()> {
        self.my_done = false;
        self.my_status = ThruSectionErrorStatus::Done;
        self.my_generator = None;
        for sec in &self.my_wires {
            for e in sub_shapes(sec.as_shape(), ShapeEnum::Edge) {
                let e = topods::edge(&e)?;
                if tool::degenerated(&e) {
                    continue;
                }
                let (f, l) = tool::range(&e);
                let (vf, vl) = top_exp::vertices(&e, false);
                if vf.is_null() || vl.is_null() || !f.is_finite() || !l.is_finite() || is_infinite(f) || is_infinite(l) {
                    self.my_status = ThruSectionErrorStatus::ProfilesInconsistent;
                    return Ok(());
                }
            }
        }

        // Only the first and the last section may be a point, and not both of two.
        let n = self.my_wires.len();
        let mut points = Vec::with_capacity(n);
        for w in &self.my_wires {
            points.push(all_degenerated(&sub_shapes(w.as_shape(), ShapeEnum::Edge))?);
        }
        if (n > 2 && points[1..n - 1].contains(&true)) || (n <= 2 && !points.contains(&false)) {
            self.my_status = ThruSectionErrorStatus::WrongUsage;
            return Ok(());
        }
        if n < 2 {
            // (OCCT crashes with one section.)
            return Err(Error::OutOfRange("BRepOffsetAPI_ThruSections::Build: one section"));
        }

        self.my_nb_edges_in_section = 0;
        if self.my_w_check {
            let mut georges = CompatibleWires::from_sections(&self.my_wires);
            georges.perform(true)?;
            if !georges.is_done() {
                self.my_status = georges.get_status();
                return Ok(());
            }
            self.my_degen1 = georges.is_degenerated_first_section();
            self.my_degen2 = georges.is_degenerated_last_section();
            let working = georges.shapes().to_vec();
            self.my_nb_edges_in_section += working[usize::from(self.my_degen1)].nb_children();
            for (old, new) in self.my_wires.iter().zip(&working) {
                let new_edges = wire_edges(new)?;
                for e in children(old.as_shape()) {
                    let edge = topods::edge(&e)?;
                    let (vf, vl) = top_exp::vertices(&edge, false);
                    let pieces = georges.generated_shapes(&edge);
                    let mut sign = 1;
                    let mut indices = Vec::with_capacity(pieces.len());
                    for (kk, piece) in pieces.iter().enumerate() {
                        let mut at = new_edges.len() + 1;
                        if let Some(i) = new_edges.iter().position(|w| w.is_same(piece)) {
                            at = i + 1;
                            sign = if new_edges[i].orientation() == Orientation::Forward { 1 } else { -1 };
                        }
                        indices.push(at);
                        if kk == 0 || kk + 1 == pieces.len() {
                            let (nf, nl) = top_exp::vertices(&topods::edge(piece)?, false);
                            if nf.is_same(&vf) {
                                bind_new(&mut self.my_vertex_index, &vf, sign * at as i32);
                            }
                            if nl.is_same(&vl) {
                                bind_new(&mut self.my_vertex_index, &vl, -sign * at as i32);
                            }
                        }
                    }
                    bind(&mut self.my_edge_new_indices, &e, indices);
                }
            }
            self.my_wires = working;
        } else {
            for (ii, w) in self.my_wires.iter().enumerate() {
                let edges = sub_shapes(w.as_shape(), ShapeEnum::Edge);
                for (k, e) in edges.iter().enumerate() {
                    let inde = k + 1;
                    bind(&mut self.my_edge_new_indices, e, vec![inde]);
                    let (v1, v2) = top_exp::vertices(&topods::edge(e)?, false);
                    bind_new(&mut self.my_vertex_index, &v1, inde as i32);
                    bind_new(&mut self.my_vertex_index, &v2, -(inde as i32));
                }
                self.my_nb_edges_in_section = self.my_nb_edges_in_section.max(edges.len());
                if edges.len() == 1 && tool::degenerated(&topods::edge(&edges[0])?) {
                    if ii == 0 {
                        self.my_degen1 = true;
                    } else {
                        self.my_degen2 = true;
                    }
                }
            }
        }

        let made = if self.my_wires.len() == 2 || self.my_is_ruled { self.create_ruled() } else { self.create_smoothed() };
        if made.is_err() || self.my_status != ThruSectionErrorStatus::Done {
            self.my_done = false;
            return made;
        }
        encode_regularity(&self.my_shape, 1.0e-10)?;
        Ok(())
    }

    fn create_ruled(&mut self) -> Result<()> {
        let mut generator = Generator::new();
        generator.set_mutable_input(self.my_mutable_input);
        for w in &self.my_wires {
            generator.add_wire(w);
        }
        generator.perform()?;
        if generator.get_status() != ThruSectionErrorStatus::Done {
            self.my_status = generator.get_status();
            return Ok(());
        }
        let shell = generator.shell().clone();
        let (first, last) = (&self.my_wires[0], &self.my_wires[self.my_wires.len() - 1]);
        if !self.my_is_solid {
            self.my_shape = shell.as_shape().clone();
        } else if first.is_same(last) {
            self.my_shape = orient_closed_solid_shell(shell.as_shape())?;
        } else {
            let wire1 = topods::wire(&generator.result_shape(first))?;
            let wire2 = topods::wire(&generator.result_shape(last))?;
            let (solid, f1, f2) = make_solid(&shell, &wire1, &wire2, self.my_pres3d)?;
            self.my_shape = solid;
            self.my_first = f1.into_shape();
            self.my_last = f2.into_shape();
        }
        self.my_done = true;

        // Which face stands on which edge: the one that touches the edge and the edge opposite.
        let by_edge = ancestors(shell.as_shape(), ShapeEnum::Edge, ShapeEnum::Face);
        let by_vertex = ancestors(shell.as_shape(), ShapeEnum::Vertex, ShapeEnum::Face);
        let faces_at = |e: &Edge, degenerated: bool| -> Result<&[Shape]> {
            if degenerated {
                find(&by_vertex, &generator.result_shape(&top_exp::first_vertex(e, false)))
            } else {
                find(&by_edge, &generator.result_shape(e))
            }
        };
        for pair in self.my_wires.windows(2) {
            let (w1, w2) = (wire_edges(&pair[0])?, wire_edges(&pair[1])?);
            let (mut i1, mut i2) = (0, 0);
            let mut more = !w1.is_empty() && !w2.is_empty();
            while more {
                occt_parallel::tick();
                let (e1, e2) = (&w1[i1], &w2[i2]);
                let (degen1, degen2) = (tool::degenerated(e1), tool::degenerated(e2));
                let mut faces = MapOfShape::new();
                for f in faces_at(e2, degen2)? {
                    faces.add(f);
                }
                if let Some(f) = faces_at(e1, degen1)?.iter().find(|f| faces.contains(f)) {
                    bind(&mut self.my_edge_face, e1, f.clone());
                }
                if !degen1 {
                    i1 += 1;
                }
                if !degen2 {
                    i2 += 1;
                }
                more = match (degen1, degen2) {
                    (false, false) => i1 < w1.len() && i2 < w2.len(),
                    (true, false) => i2 < w2.len(),
                    (false, true) => i1 < w1.len(),
                    // (Two points in a row: OCCT would go on for ever.)
                    (true, true) => false,
                };
            }
        }
        self.my_generator = Some(generator);
        Ok(())
    }

    fn create_smoothed(&mut self) -> Result<()> {
        let nb_sects = self.my_wires.len();
        let mut sections = Vec::with_capacity(nb_sects);
        for w in &self.my_wires {
            sections.push(wire_edges(w)?);
        }
        let w1_point = sections[0].iter().all(tool::degenerated);
        let w2_point = sections[nb_sects - 1].iter().all(tool::degenerated);
        let v_closed = self.my_wires[0].is_same(&self.my_wires[nb_sects - 1]);
        let nb_edges = sections[usize::from(w1_point)].len();

        // One row of edges for every section; a point stands for as many edges as the others have.
        let mut u_closed = true;
        let mut shapes: Vec<Edge> = Vec::with_capacity(nb_sects * nb_edges);
        for (i, (wire, edges)) in self.my_wires.iter().zip(&sections).enumerate() {
            if !wire.closed() {
                let (v1, v2) = top_exp::wire_vertices(wire);
                if !v1.is_same(&v2) {
                    u_closed = false;
                }
            }
            if (i == 0 && w1_point) || (i + 1 == nb_sects && w2_point) {
                let point = edges.first().ok_or(Error::NoSuchObject("BRepTools_WireExplorer::Current"))?;
                shapes.extend(std::iter::repeat_n(point.clone(), nb_edges));
            } else {
                shapes.extend(edges.iter().cloned());
            }
        }
        if shapes.len() != nb_sects * nb_edges {
            // (OCCT fails later, on an index out of range or on an edge that is null.)
            return Err(Error::OutOfRange("BRepOffsetAPI_ThruSections::CreateSmoothed: sections with other numbers of edges"));
        }

        let Some(total) = self.total_surf(&shapes, nb_sects, nb_edges, w1_point, w2_point, v_closed)? else {
            self.my_status = ThruSectionErrorStatus::Failed;
            return Ok(());
        };

        let bb = Builder;
        let shell = bb.make_shell();
        let (new_w1, new_w2) = (bb.make_wire(), bb.make_wire());
        let tol = confusion();
        let line = |x: f64, y: f64, d: Dir2d| -> Option<HCurve2d> { Some(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(x, y), d)))) };
        let ends = |e: &Edge| {
            let (f, l) = top_exp::vertices(e, false);
            if e.orientation() == Orientation::Reversed { (l, f) } else { (f, l) }
        };
        let add_ends = |e: &Edge, f: &Vertex, l: &Vertex, range: (f64, f64)| -> Result<()> {
            bb.add(e.as_shape(), f.oriented(Orientation::Forward).as_shape())?;
            bb.add(e.as_shape(), l.oriented(Orientation::Reversed).as_shape())?;
            bb.range(e, range.0, range.1, false)?;
            Ok(())
        };
        let mut couture = Edge::default();
        let mut before = Edge::default();
        for i in 0..nb_edges {
            // The part of the whole surface over this edge.
            let mut surface = total.clone();
            let u1 = precise_u_par(i as f64, &surface)?;
            let u2 = precise_u_par((i + 1) as f64, &surface)?;
            let v1 = surface.v_knot(surface.first_v_knot_index())?;
            let v2 = surface.v_knot(surface.last_v_knot_index())?;
            surface.segment(u1, u2, v1, v2, p_confusion(), p_confusion())?;
            let (f1, l1, f2, l2) = surface.bounds();
            let iso_edge = |c: Curve| -> Edge {
                let c: HCurve = Arc::new(c);
                bb.make_edge(Some(c), tol)
            };
            let (v1f, v1l) = ends(&shapes[i]);
            let (v2f, v2l) = ends(&shapes[(nb_sects - 1) * nb_edges + i]);
            let face = bb.make_face(Some(Arc::new(Surface::BSpline(surface.clone()))), tol);
            let w = bb.make_wire();

            // The four borders: along the first section, along the last, and the two between.
            let edge1 = if w1_point { shapes[0].empty_copied().oriented(Orientation::Forward) } else { iso_edge(surface.v_iso(f2)?) };
            add_ends(&edge1, &v1f, &v1l, (f1, l1))?;
            let edge2 = if v_closed {
                edge1.clone()
            } else {
                let last = &shapes[nb_sects * nb_edges - 1];
                let e = if w2_point { last.empty_copied().oriented(Orientation::Forward) } else { iso_edge(surface.v_iso(l2)?) };
                add_ends(&e, &v2f, &v2l, (f1, l1))?;
                e
            }
            .reversed();
            let edge3 = if i == 0 {
                let e = iso_edge(surface.u_iso(f1)?);
                add_ends(&e, &v1f, &v2f, (f2, l2))?;
                if u_closed {
                    couture = e.clone();
                }
                e
            } else {
                before
            }
            .reversed();
            let edge4 = if u_closed && i + 1 == nb_edges {
                couture.clone()
            } else {
                let e = iso_edge(surface.u_iso(l1)?);
                add_ends(&e, &v1l, &v2l, (f2, l2))?;
                e
            };
            for e in [&edge1, &edge4, &edge2, &edge3] {
                bb.add(w.as_shape(), e.as_shape())?;
            }

            let (dx, dy) = (Dir2d::DX, Dir2d::DY);
            if v_closed {
                bb.update_edge_pcurves_face(&edge1, line(0.0, f2, dx), line(0.0, l2, dx), &face, tol)?;
                bb.range_face(&edge1, &face, f1, l1)?;
            } else {
                bb.update_edge_pcurve_face(&edge1, line(0.0, f2, dx), &face, tol)?;
                bb.range_face(&edge1, &face, f1, l1)?;
                bb.update_edge_pcurve_face(&edge2, line(0.0, l2, dx), &face, tol)?;
                bb.range_face(&edge2, &face, f1, l1)?;
            }
            if u_closed && nb_edges == 1 {
                bb.update_edge_pcurves_face(&edge3, line(l1, 0.0, dy), line(f1, 0.0, dy), &face, tol)?;
                bb.range_face(&edge3, &face, f2, l2)?;
            } else {
                bb.update_edge_pcurve_face(&edge3, line(f1, 0.0, dy), &face, tol)?;
                bb.range_face(&edge3, &face, f2, l2)?;
                bb.update_edge_pcurve_face(&edge4, line(l1, 0.0, dy), &face, tol)?;
                bb.range_face(&edge4, &face, f2, l2)?;
            }
            bb.add(face.as_shape(), w.as_shape())?;
            bb.add(shell.as_shape(), face.as_shape())?;
            bb.add(new_w1.as_shape(), edge1.reversed().as_shape())?;
            bb.add(new_w2.as_shape(), edge2.reversed().as_shape())?;
            bind(&mut self.my_edge_face, &shapes[i], face.into_shape());
            before = edge4;
        }
        if u_closed && w1_point && w2_point {
            shell.set_closed(true);
        }

        if !self.my_is_solid {
            self.my_shape = shell.into_shape();
        } else if v_closed {
            self.my_shape = orient_closed_solid_shell(shell.as_shape())?;
        } else {
            let (solid, f1, f2) = make_solid(&shell, &new_w1, &new_w2, self.my_pres3d)?;
            self.my_shape = solid;
            self.my_first = f1.into_shape();
            self.my_last = f2.into_shape();
        }
        self.my_done = true;

        let mut vertex_tol: IndexedDataMapOfShape<f64> = IndexedDataMapOfShape::new();
        for e in sub_shapes(&self.my_shape, ShapeEnum::Edge) {
            let e = topods::edge(&e)?;
            bb.same_range(&e, false)?;
            bb.same_parameter(&e, false)?;
            let tol = tool::tolerance_edge(&e);
            if self.my_mutable_input {
                same_parameter_edge(&e, tol)?;
                continue;
            }
            // The vertices belong to the sections: what they would become is noted, and copies take it.
            let (_, new_tol) = same_parameter_edge_ext(&e, tol, true)?;
            if new_tol > 0.0 {
                let (v1, v2) = top_exp::vertices(&e, false);
                for v in [v1, v2] {
                    if !v.is_null() && vertex_tol.seek(&v).is_none_or(|t| *t < new_tol) {
                        bind(&mut vertex_tol, &v, new_tol);
                    }
                }
            }
        }
        if !self.my_mutable_input {
            let mut reshaper = ReShape::new();
            for (v, new_tol) in vertex_tol.iter() {
                let v = topods::vertex(v)?;
                if vertex_tolerance(&v)? < *new_tol {
                    let copy = v.empty_copied();
                    bb.update_vertex_tol(&copy, *new_tol)?;
                    reshaper.replace(v.as_shape(), copy.as_shape());
                }
            }
            self.my_shape = reshaper.apply(&self.my_shape, ShapeEnum::Shape)?;
        }
        Ok(())
    }

    /// `TotalSurf`: every section as one curve, and one surface through them all.
    fn total_surf(
        &self,
        shapes: &[Edge],
        nb_sects: usize,
        nb_edges: usize,
        w1_point: bool,
        w2_point: bool,
        v_closed: bool,
    ) -> Result<Option<BSplineSurface>> {
        let mut section = GeomFillSectionGenerator::new();
        let of_point = |e: &Edge| -> Result<HCurve> {
            let (vl, vf) = top_exp::vertices(e, false);
            Ok(Arc::new(Curve::BSpline(BSplineCurve::new(vec![point(&vf)?, point(&vl)?], vec![0.0, 1.0], vec![2, 2], 1, false)?)))
        };
        let first = usize::from(w1_point);
        let last = nb_sects - usize::from(w2_point);
        if w1_point {
            section.add_curve(&of_point(&shapes[0])?)?;
        }
        let mut first_curve: Option<HCurve> = None;
        for j in first..last {
            if let (true, Some(c)) = (j + 1 == last && v_closed, &first_curve) {
                section.add_curve(c)?;
                continue;
            }
            let row = &shapes[j * nb_edges..(j + 1) * nb_edges];
            let Some(c) = edge_curve(&row[0])? else { return Ok(None) };
            let mut comp = CompCurveToBSplineCurve::with_curve(&c, ParameterisationType::TgtThetaOver2)?;
            for e in &row[1..] {
                let (vf, vl) = top_exp::vertices(e, false);
                let tol = confusion().max(vertex_tolerance(&vf)?).max(vertex_tolerance(&vl)?).min(1.0e-3);
                let Some(c) = edge_curve(e)? else { return Ok(None) };
                comp.add(&c, tol, true, false, 1)?;
            }
            let c: HCurve = Arc::new(Curve::BSpline(comp.bspline_curve().cloned().ok_or(Error::Failure("GeomConvert_CompCurveToBSplineCurve"))?));
            section.add_curve(&c)?;
            if j == first && v_closed {
                first_curve = Some(c);
            }
        }
        if w2_point {
            section.add_curve(&of_point(&shapes[nb_sects * nb_edges - 1])?)?;
        }

        section.perform(p_confusion())?;
        let line = GeomFillLine::new(nb_sects as i32);
        let nb_it = if self.my_pres3d <= 1.0e-3 { 0 } else { 3 };
        let degmin = 2;
        let mut approx = AppSurf::with_params(degmin, self.my_deg_max.max(degmin), self.my_pres3d, self.my_pres3d, nb_it, false);
        approx.set_continuity(self.my_continuity);
        if self.my_use_smoothing {
            let [w1, w2, w3] = self.my_crit_weights;
            approx.set_criterium_weight(w1, w2, w3)?;
            approx.perform_smoothing(&line, &section)?;
        } else {
            approx.set_par_type(self.my_param_type);
            approx.perform(&line, &section, true)?;
        }
        if !approx.is_done() {
            return Ok(None);
        }
        let (udeg, vdeg, _, nb_v, _, _) = approx.surf_shape()?;
        Ok(Some(BSplineSurface::new_rational(
            approx.surf_poles(),
            approx.surf_weights(),
            nb_v,
            approx.surf_u_knots(),
            approx.surf_v_knots(),
            approx.surf_u_mults(),
            approx.surf_v_mults(),
            udeg,
            vdeg,
            false,
            false,
        )?))
    }

    /// `Generated`: the faces that grew from an edge of a section, or the long edges that start at a vertex of the
    /// first one (or at a point that is a whole section). OCCT raises for some shapes; so does this.
    pub fn generated(&self, s: &Shape) -> Result<Vec<Shape>> {
        let faces = sub_shapes(&self.my_shape, ShapeEnum::Face);
        let nb_wires = self.my_wires.len();
        match s.shape_type() {
            ShapeEnum::Edge => {
                let Some(indices) = self.my_edge_new_indices.seek(s) else { return Ok(Vec::new()) };
                let rounds = if self.my_is_ruled { nb_wires.saturating_sub(1).max(1) } else { 1 };
                let all = (0..rounds).flat_map(|k| indices.iter().map(move |i| i + k * self.my_nb_edges_in_section));
                Ok(all.filter_map(|i| faces.get(i - 1).cloned()).collect())
            }
            ShapeEnum::Vertex => {
                let Some(index) = self.my_vertex_index.seek(s) else { return Ok(Vec::new()) };
                let is_end = |degenerated: bool, w: &Wire| {
                    degenerated && Explorer::new(w.as_shape(), ShapeEnum::Vertex, ShapeEnum::Shape).current().is_same(s)
                };
                if is_end(self.my_degen1, &self.my_wires[0]) {
                    return self.edges_from_point(s, true);
                }
                if is_end(self.my_degen2, &self.my_wires[nb_wires - 1]) {
                    return self.edges_from_point(s, false);
                }
                self.edges_from_vertex(*index, &faces)
            }
            _ => Ok(Vec::new()),
        }
    }

    /// What a shape of the sections became in the result. (The generator only copies what it may not change.)
    fn result_of(&self, s: &Shape) -> Shape {
        match &self.my_generator {
            Some(g) if self.my_is_ruled || !self.my_mutable_input => g.result_shape(s),
            _ => s.clone(),
        }
    }

    fn edges_from_point(&self, s: &Shape, at_start: bool) -> Result<Vec<Shape>> {
        let map = ancestors(&self.my_shape, ShapeEnum::Vertex, ShapeEnum::Edge);
        let point = self.result_of(s);
        let mut edges = IndexedMapOfShape::new();
        for e in find(&map, &point)? {
            let edge = topods::edge(e)?;
            if !tool::degenerated(&edge) {
                // (One vertex may be both ends of the loft: only edges that go the right way count.)
                let (f, l) = top_exp::vertices(&edge, false);
                if point.is_same(if at_start { &f } else { &l }) {
                    edges.add(e);
                }
            }
        }
        let nb_wires = self.my_wires.len();
        let mut out = Vec::new();
        for e in edges.iter() {
            out.push(e.clone());
            if !self.my_is_ruled {
                continue;
            }
            let mut edge = e.clone();
            for i in 2..nb_wires {
                let section = if at_start { i } else { nb_wires + 1 - i };
                let ends = topods::edge(&edge)?;
                let v = if at_start { top_exp::last_vertex(&ends, false) } else { top_exp::first_vertex(&ends, false) };
                let around = find(&map, &v)?;
                let mut in_section = IndexedMapOfShape::new();
                top_exp::map_shapes(&self.result_of(&self.my_wires[section - 1]), ShapeEnum::Edge, &mut in_section);
                let next = around.iter().find(|n| !n.is_same(&edge) && !in_section.contains(n)).or(around.last());
                edge = next.cloned().unwrap_or_default();
                out.push(edge.clone());
            }
        }
        Ok(out)
    }

    fn edges_from_vertex(&self, index: i32, faces: &[Shape]) -> Result<Vec<Shape>> {
        let at_start = index > 0;
        let mut index = index.unsigned_abs() as usize;
        let forward = |i: usize| -> Result<Face> {
            // A sequence that is asked for more than it has gives its last item. That happens with sections that do not
            // have the same number of edges.
            let f = faces.get(i - 1).or(faces.last()).ok_or(Error::OutOfRange("NCollection_Sequence::Value"))?;
            Ok(topods::face(&f.oriented(Orientation::Forward))?)
        };
        let face = forward(index)?;
        let mut map = ancestors(face.as_shape(), ShapeEnum::Vertex, ShapeEnum::Edge);
        let edges = sub_shapes(face.as_shape(), ShapeEnum::Edge);
        let none = || Error::NoSuchObject("TopExp_Explorer::Current");
        let mut edge = if self.my_degen1 && BRepAdaptorSurface::new(&face, false)?.get_type() == SurfaceType::Plane {
            // Three edges: the first or the third.
            edges.get(if at_start { 2 } else { 0 }).ok_or_else(none)?.clone()
        } else {
            let mut exp = WireExplorer::new(&self.my_wires[0])?;
            let (mut first_edge, mut start) = (Edge::default(), Vertex::default());
            let mut i = 1;
            while exp.more() {
                occt_parallel::tick();
                first_edge = exp.current().clone();
                if i == index {
                    first_edge = topods::edge(&self.result_of(&first_edge))?;
                    start = exp.current_vertex().clone();
                    break;
                }
                exp.next()?;
                i += 1;
            }
            let in_face = edges.first().ok_or_else(none)?;
            let (a, b) = top_exp::vertices(&first_edge, false);
            let vertex = if a.is_same(&start) == at_start { a } else { b };
            let wanted = if at_start { Orientation::Reversed } else { Orientation::Forward };
            let around = find(&map, &vertex)?;
            let mut found = around.last();
            for e in around {
                if !e.is_same(in_face) && !tool::degenerated(&topods::edge(e)?) && e.orientation() == wanted {
                    found = Some(e);
                    break;
                }
            }
            found.cloned().ok_or_else(none)?
        };
        let mut out = vec![edge.clone()];
        if self.my_is_ruled {
            // The chain of long edges to the last section: each step leaves the vertex by the other edge of the face.
            let other = |list: &[Shape], e: &Shape| -> Result<Shape> {
                let (f, l) = (list.first().ok_or_else(none)?, list.last().ok_or_else(none)?);
                Ok(if e.is_same(f) { l.clone() } else { f.clone() })
            };
            for _ in 2..self.my_wires.len() {
                let v = top_exp::last_vertex(&topods::edge(&edge)?, false);
                let first_edge = other(find(&map, &v)?, &edge)?;
                index += self.my_nb_edges_in_section;
                map = ancestors(forward(index)?.as_shape(), ShapeEnum::Vertex, ShapeEnum::Edge);
                edge = other(find(&map, &v)?, &first_edge)?;
                out.push(edge.clone());
            }
        }
        Ok(out)
    }
}

fn bind_new<V>(m: &mut IndexedDataMapOfShape<V>, k: &Shape, v: V) {
    if !m.contains(k) {
        m.add(k, v);
    }
}

fn edge_curve(e: &Edge) -> Result<Option<Curve>> {
    Ok(edge_to_bspline(e, true)?.map(Curve::BSpline))
}
