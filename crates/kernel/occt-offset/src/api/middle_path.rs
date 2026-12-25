// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MiddlePath.{hxx,cxx}`: the path in the middle of a shape like a pipe, between two of its ends.

use std::sync::Arc;

use occt_approx::interpolate::GeomApiInterpolate;
use occt_brepadaptor::{BRepAdaptorCurve, WireExplorer};
use occt_brepbuilder::tools::outer_wire;
use occt_brepbuilder::{MakeEdge, MakeWire};
use occt_brepbuilder2::brep_lib::build_curve3d;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepextrema::{DistShapeShape, SupportType};
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Circle, Curve, CurveType, GeomCurve};
use occt_gp::{precision, Ax1, Ax2, Circ, Dir, Lin, Pnt, Vec3};
use occt_shapeupgrade::unify_same_domain::UnifySameDomain;
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{
    top_exp, topods, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape,
    Orientation, Shape, ShapeEnum, Vertex, Wire,
};

use crate::error::{Error, Result};
use crate::gce::make_line2d;

/// `BRepOffsetAPI_MiddlePath`
pub struct MiddlePath {
    initial_shape: Shape,
    start_wire: Wire,
    end_wire: Wire,
    closed_section: bool,
    start_wire_edges: MapOfShape,
    end_wire_edges: MapOfShape,
    paths: Vec<Vec<Shape>>,
    shape: Shape,
    done: bool,
}

impl MiddlePath {
    /// `start_shape` and `end_shape` are a face or a wire of `a_shape` each.
    pub fn new(a_shape: &Shape, start_shape: &Shape, end_shape: &Shape) -> Result<Self> {
        let mut unifier = UnifySameDomain::from_shape(a_shape.clone(), true, true, false);
        unifier.build()?;
        let wire_of = |s: &Shape| -> Result<Wire> {
            if !s.is_null() && s.shape_type() == ShapeEnum::Face {
                Ok(outer_wire(&topods::face(s)?)?)
            } else {
                Ok(topods::wire(s)?)
            }
        };
        let start_wire = get_unified_wire(&wire_of(start_shape)?, &unifier)?;
        let end_wire = get_unified_wire(&wire_of(end_shape)?, &unifier)?;
        Ok(Self {
            initial_shape: unifier.shape().clone(),
            closed_section: !start_wire.is_null() && start_wire.closed(),
            start_wire,
            end_wire,
            start_wire_edges: MapOfShape::new(),
            end_wire_edges: MapOfShape::new(),
            paths: Vec::new(),
            shape: Shape::default(),
            done: false,
        })
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// The path, a wire.
    pub fn shape(&self) -> Result<&Shape> {
        if self.done {
            Ok(&self.shape)
        } else {
            Err(Error::NotDone("BRepOffsetAPI_MiddlePath::Shape"))
        }
    }

    /// `BRepOffsetAPI_MiddlePath::Build`: follows the edges that lead from the start wire to the end wire, joins their
    /// vertices to sections of the shape, and connects the centres of the sections. Nothing is done, and there is no
    /// error, when a vertex of the start wire has no edge that leads away.
    pub fn build(&mut self) -> Result<()> {
        let mut start_vertices: Vec<Vertex> = Vec::new();
        let mut end_vertices = MapOfShape::new();
        let mut end_edges = MapOfShape::new();
        // For each section its edges, one between two neighbouring paths.
        let mut sections_edges: Vec<Vec<Edge>> = Vec::new();
        let mut edge_seq: Vec<Edge> = Vec::new();

        let mut wexp = WireExplorer::new(&self.start_wire)?;
        while wexp.more() {
            occt_parallel::tick();
            start_vertices.push(wexp.current_vertex().clone());
            edge_seq.push(wexp.current().clone());
            wexp.next()?;
        }
        if !self.closed_section {
            start_vertices.push(wexp.current_vertex().clone());
        }
        sections_edges.push(edge_seq.clone());
        let mut wexp = WireExplorer::new(&self.end_wire)?;
        while wexp.more() {
            occt_parallel::tick();
            end_vertices.add(wexp.current_vertex());
            end_edges.add(wexp.current());
            wexp.next()?;
        }
        if !self.closed_section {
            end_vertices.add(wexp.current_vertex());
        }
        for e in topods::Iterator::of(&self.start_wire) {
            self.start_wire_edges.add(&e);
        }
        for e in topods::Iterator::of(&self.end_wire) {
            self.end_wire_edges.add(&e);
        }

        let mut ve_map = IndexedDataMapOfShapeListOfShape::new();
        let mut ef_map = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(&self.initial_shape, ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
        top_exp::map_shapes_and_ancestors(&self.initial_shape, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_map);

        // The first edge of each path.
        let mut cur_vertices = MapOfShape::new();
        for start_vertex in &start_vertices {
            let mut edges = Vec::new();
            for e in ancestors(&ve_map, start_vertex)? {
                if self.start_wire_edges.contains(e) {
                    continue;
                }
                let mut an_edge = topods::edge(e)?;
                let (v1, v2) = top_exp::vertices(&an_edge, true);
                if v1.is_same(start_vertex) {
                    cur_vertices.add(&v2);
                } else {
                    an_edge.reverse();
                    cur_vertices.add(&v1);
                }
                edges.push(an_edge.into_shape());
                break;
            }
            if edges.is_empty() {
                return Ok(());
            }
            self.paths.push(edges);
        }

        // The other edges. A path stands at a vertex for one section when more than one edge leads on from it.
        loop {
            occt_parallel::tick();
            let mut next_vertices: Vec<Vertex> = Vec::new();
            for path in &mut self.paths {
                let the_shape = at(path, path.len())?;
                let (the_edge, the_vertex) = if the_shape.shape_type() == ShapeEnum::Edge {
                    let e = topods::edge(the_shape)?;
                    let v = top_exp::last_vertex(&e, true);
                    (e, v)
                } else {
                    (topods::edge(at(path, path.len() - 1)?)?, topods::vertex(the_shape)?)
                };
                if end_vertices.contains(&the_vertex) {
                    continue;
                }
                let mut next_edge_candidates = MapOfShape::new();
                for e in ancestors(&ve_map, &the_vertex)? {
                    let mut an_edge = topods::edge(e)?;
                    if an_edge.is_same(&the_edge) {
                        continue;
                    }
                    let (v1, v2) = top_exp::vertices(&an_edge, true);
                    let next_vertex = if v1.is_same(&the_vertex) {
                        v2
                    } else {
                        an_edge.reverse();
                        v1
                    };
                    if !cur_vertices.contains(&next_vertex) {
                        next_edge_candidates.add(&an_edge);
                    }
                }
                if next_edge_candidates.extent() > 1 {
                    path.push(the_vertex.into_shape());
                } else if let Some(e) = next_edge_candidates.iter().next() {
                    path.push(e.clone());
                    next_vertices.push(top_exp::last_vertex(&topods::edge(e)?, true));
                }
            }
            if next_vertices.is_empty() {
                break;
            }
            for v in &next_vertices {
                cur_vertices.add(v);
            }
        }

        self.build_sections(&ve_map, &mut ef_map, &end_edges, edge_seq, &mut sections_edges)?;
        let centers = self.centers_of_sections(&sections_edges)?;
        let mut mid_edges = self.mid_edges(&centers)?;
        self.interpolate_missed_edges(&centers, &mut mid_edges)?;

        let mut make_final_wire = MakeWire::new();
        for e in &mid_edges {
            if !e.is_null() {
                make_final_wire.add_edge(e)?;
            }
        }
        self.shape = make_final_wire.wire()?.as_shape().clone();
        self.done = true;
        Ok(())
    }

    /// In `Build`: the sections after the start wire. The indices are those of C++. Where the paths stand still again and
    /// again, OCCT makes sections until the memory is full; here that is an error.
    fn build_sections(
        &mut self,
        ve_map: &IndexedDataMapOfShapeListOfShape,
        ef_map: &mut IndexedDataMapOfShapeListOfShape,
        end_edges: &MapOfShape,
        mut edge_seq: Vec<Edge>,
        sections_edges: &mut Vec<Vec<Edge>>,
    ) -> Result<()> {
        let nb_e = edge_seq.len();
        let nb_paths = self.paths.len();
        let nb_ver = if self.closed_section { nb_paths + 1 } else { nb_paths };
        // In each section at least one path goes on by one step.
        let limit = 2 * self.paths.iter().map(Vec::len).sum::<usize>() + 2;
        let mut i = 1;
        loop {
            occt_parallel::tick();
            if i > limit {
                return Err(Error::Construction("BRepOffsetAPI_MiddlePath::Build: the sections do not come to the end"));
            }
            edge_seq.iter_mut().for_each(|e| *e = Edge::default());
            let mut to_insert_vertex = false;
            let mut j = 2;
            while j <= nb_ver {
                occt_parallel::tick();
                let ej = j - 1;
                j += 1;
                if !seq_edge(&edge_seq, ej)?.is_null() {
                    continue;
                }
                // The paths on both sides of the edge.
                let sides = [ej, if ej < nb_paths { ej + 1 } else { 1 }];
                // Behind the end of the shape a path stands at its last vertex.
                for k in sides {
                    if self.path(k).len() < i {
                        let e = topods::edge(at(self.path(k), i - 1)?)?;
                        self.paths[k - 1].push(top_exp::last_vertex(&e, true).into_shape());
                    }
                }
                if to_insert_vertex {
                    for k in sides {
                        let s = at(self.path(k), i)?;
                        if s.shape_type() == ShapeEnum::Edge {
                            let f_ver = top_exp::first_vertex(&topods::edge(s)?, true);
                            self.paths[k - 1].insert(i - 1, f_ver.into_shape());
                        }
                    }
                    to_insert_vertex = false;
                }

                let step1 = at(self.path(sides[0]), i)?.clone();
                let step2 = at(self.path(sides[1]), i)?.clone();
                let mut e1 = edge_or_null(&step1)?;
                let mut e2 = edge_or_null(&step2)?;
                let e12 = sections_edges.get(i - 1).ok_or(OUT_OF_RANGE)?;
                let e12 = seq_edge(e12, ej)?.clone();
                let e1or_e2 = if e1.is_null() { &e2 } else { &e1 };
                if e1or_e2.is_null() {
                    // Both paths stand still.
                    edge_seq[ej - 1] = e12;
                    continue;
                }
                // The face on which this edge and the one of the section before lie.
                let lf2 = ancestors(ef_map, &e12)?;
                let lf = ancestors(ef_map, e1or_e2)?;
                let the_face = lf.iter().find(|f| lf2.iter().any(|f2| f.is_same(f2)));
                let the_face = the_face.map_or(Ok(Face::default()), topods::face)?;

                let end_of = |e: &Edge, step: &Shape| -> Result<Vertex> {
                    if e.is_null() {
                        Ok(topods::vertex(step)?)
                    } else {
                        Ok(top_exp::last_vertex(e, true))
                    }
                };
                let prev_vertex = end_of(&e1, &step1)?;
                let cur_vertex = end_of(&e2, &step2)?;
                let mut proper_edge = Edge::default();
                let mut edges_of_the_face = IndexedMapOfShape::new();
                top_exp::map_shapes(&the_face, ShapeEnum::Edge, &mut edges_of_the_face);
                for e in ancestors(ve_map, &prev_vertex)? {
                    let e = topods::edge(e)?;
                    let (v1, v2) = top_exp::vertices(&e, false);
                    // The second condition is for a section of two edges, the third for a shape like a torus.
                    if ((v1.is_same(&prev_vertex) && v2.is_same(&cur_vertex))
                        || (v1.is_same(&cur_vertex) && v2.is_same(&prev_vertex)))
                        && edges_of_the_face.contains(&e)
                        && !e.is_same(&e1)
                    {
                        proper_edge = e;
                        break;
                    }
                }
                if !proper_edge.is_null()
                    || (step1.shape_type() == ShapeEnum::Vertex && step2.shape_type() == ShapeEnum::Vertex)
                {
                    edge_seq[ej - 1] = proper_edge;
                    continue;
                }

                // No edge connects the two vertices: one is made on the face.
                if the_face.is_null() {
                    return Err(Error::NullObject("BRepOffsetAPI_MiddlePath::Build"));
                }
                let one_face = vec![the_face.as_shape().clone()];
                let start_of = |e: &Edge, end: &Vertex| {
                    if e.is_null() {
                        end.clone()
                    } else {
                        top_exp::first_vertex(e, true)
                    }
                };
                let prev_prev_ver = start_of(&e1, &prev_vertex);
                let prev_cur_ver = start_of(&e2, &cur_vertex);
                let one_stands = e1.is_null() || e2.is_null();
                if e1.is_null() {
                    e1 = topods::edge(at(self.path(sides[0]), i - 1)?)?;
                }
                if e2.is_null() {
                    e2 = topods::edge(at(self.path(sides[1]), i - 1)?)?;
                }
                // The points in the parameters of the face where both edges start and end.
                let ends = |e: &Edge| -> Result<(occt_gp::Pnt2d, occt_gp::Pnt2d)> {
                    let (c, f, l, _) = bt::curve_on_surface(e, &the_face);
                    let c = c.ok_or(Error::NullObject("BRepOffsetAPI_MiddlePath::Build"))?;
                    let (f, l) = if e.orientation() == Orientation::Forward { (f, l) } else { (l, f) };
                    Ok((c.value(f)?, c.value(l)?))
                };
                let (prev_first_pnt2d, first_pnt2d) = ends(&e1)?;
                let (prev_last_pnt2d, last_pnt2d) = ends(&e2)?;
                let the_surf = bt::surface_transformed(&the_face)?;
                let the_surf = the_surf.ok_or(Error::NullObject("BRepOffsetAPI_MiddlePath::Build"))?;
                let line_edge = |p1: occt_gp::Pnt2d, p2: occt_gp::Pnt2d, v1: &Vertex, v2: &Vertex| -> Result<Edge> {
                    let line = make_line2d(p1, p2)?;
                    let me = MakeEdge::pcurve_vertices_params(&line, &the_surf, v1, v2, 0.0, p1.distance(&p2))?;
                    let e = me.edge()?.clone();
                    build_curve3d(&e, 1.0e-5, Continuity::C1, 14, 0)?;
                    Ok(e)
                };
                let new_edge = line_edge(first_pnt2d, last_pnt2d, &prev_vertex, &cur_vertex)?;
                if one_stands {
                    ef_map.add(&new_edge, one_face);
                    edge_seq[ej - 1] = new_edge;
                    continue;
                }
                let new_edge1 = line_edge(prev_first_pnt2d, last_pnt2d, &prev_prev_ver, &cur_vertex)?;
                let new_edge2 = line_edge(first_pnt2d, prev_last_pnt2d, &prev_vertex, &prev_cur_ver)?;
                let good_ne = is_valid_edge(&new_edge, &the_face)?;
                let good_ne1 = is_valid_edge(&new_edge1, &the_face)?;
                let type_e1 = type_of_edge(&e1)?;
                let type_e2 = type_of_edge(&e2)?;
                let choose_edge = if type_e1 == type_e2 {
                    if good_ne {
                        0
                    } else if good_ne1 {
                        1
                    } else {
                        2
                    }
                } else if type_e1 == CurveType::Line {
                    1
                } else if type_e2 == CurveType::Line {
                    2
                } else {
                    0
                };
                match choose_edge {
                    0 => {
                        ef_map.add(&new_edge, one_face);
                        edge_seq[ej - 1] = new_edge;
                    }
                    1 => {
                        // This path and all before it stand still, and the section starts anew.
                        ef_map.add(&new_edge1, one_face);
                        edge_seq[ej - 1] = new_edge1;
                        edge_seq[..ej - 1].iter_mut().for_each(|e| *e = Edge::default());
                        for k in 1..=ej {
                            let last_edge = topods::edge(at(self.path(k), i)?)?;
                            let vertex_as_edge = top_exp::first_vertex(&last_edge, true);
                            self.paths[k - 1].insert(i - 1, vertex_as_edge.into_shape());
                        }
                        j = 2;
                    }
                    _ => {
                        // The next path stands still.
                        ef_map.add(&new_edge2, one_face);
                        edge_seq[ej - 1] = new_edge2;
                        to_insert_vertex = true;
                    }
                }
            }
            sections_edges.push(edge_seq.clone());
            if edge_seq.iter().filter(|e| end_edges.contains(e)).count() == nb_e {
                return Ok(());
            }
            i += 1;
        }
    }

    /// The path with the 1-based index `k`.
    fn path(&self, k: usize) -> &[Shape] {
        &self.paths[k - 1]
    }

    /// In `Build`: the centre of each section: of its face when it is plane, else of its edges.
    fn centers_of_sections(&self, sections_edges: &[Vec<Edge>]) -> Result<Vec<Pnt>> {
        let mut centers = Vec::new();
        for section in sections_edges {
            let mut mw = MakeWire::new();
            for e in section {
                if e.is_null() {
                    return Err(Error::NullObject("BRepOffsetAPI_MiddlePath::Build"));
                }
                mw.add_edge(e)?;
            }
            if !self.closed_section {
                let (v1, v2) = top_exp::wire_vertices(mw.wire()?);
                mw.add_edge(MakeEdge::from_vertices(&v2, &v1)?.edge()?)?;
            }
            let wire = mw.wire()?;
            let props = match make_face_wire(wire, true)?.1 {
                Some(f) => occt_gprop::brep_gprop::surface_properties(&f, false)?,
                None => occt_gprop::brep_gprop::linear_properties(wire, false)?,
            };
            centers.push(props.centre_of_mass());
        }
        Ok(centers)
    }

    /// In `Build`: the straight pieces and the arcs of the path. The others are null.
    fn mid_edges(&self, centers: &[Pnt]) -> Result<Vec<Edge>> {
        let mut mid_edges = Vec::new();
        for i in 1..centers.len() {
            let mut steps = Vec::new();
            let mut type_of_mid_edge = CurveType::OtherCurve;
            for (j, path) in self.paths.iter().enumerate() {
                let step = at(path, i)?;
                if step.shape_type() == ShapeEnum::Vertex {
                    type_of_mid_edge = CurveType::OtherCurve;
                    break;
                }
                let e = topods::edge(step)?;
                let ty = type_of_edge(&e)?;
                steps.push(e);
                if j == 0 {
                    type_of_mid_edge = ty;
                } else if ty != type_of_mid_edge {
                    type_of_mid_edge = CurveType::OtherCurve;
                    break;
                }
            }
            let (c1, c2) = (&centers[i - 1], &centers[i]);
            mid_edges.push(match type_of_mid_edge {
                CurveType::Line => MakeEdge::from_points(c1, c2)?.edge()?.clone(),
                CurveType::Circle => mid_arc(&steps, c1, c2)?.unwrap_or_default(),
                _ => Edge::default(),
            });
        }
        Ok(mid_edges)
    }

    /// In `Build`: a spline through the centres for each run of pieces that are neither straight nor arcs.
    fn interpolate_missed_edges(&self, centers: &[Pnt], mid_edges: &mut [Edge]) -> Result<()> {
        let nb_sec_faces = centers.len();
        let is_vertex = |s: &Shape| s.shape_type() == ShapeEnum::Vertex;
        let mut i = 1;
        while i < nb_sec_faces {
            occt_parallel::tick();
            if !mid_edges[i - 1].is_null() {
                i += 1;
                continue;
            }
            // The edges from i to j-1 are null.
            let j = (i + 1..nb_sec_faces).find(|&j| !mid_edges[j - 1].is_null()).unwrap_or(nb_sec_faces);
            let mut tangents = Vec::new();
            for k in i..=j {
                // The middle of the tangents of all paths.
                let mut pnt_seq = Vec::new();
                for path in &self.paths {
                    let mut tangent = if k == i {
                        let s = at(path, k)?;
                        if is_vertex(s) {
                            continue;
                        }
                        tangent_of_edge(s, true)?
                    } else if k == j {
                        let s = at(path, k - 1)?;
                        if is_vertex(s) {
                            continue;
                        }
                        tangent_of_edge(s, false)?
                    } else {
                        let (s1, s2) = (at(path, k - 1)?, at(path, k)?);
                        if is_vertex(s1) || is_vertex(s2) {
                            continue;
                        }
                        tangent_of_edge(s1, false)?.added(&tangent_of_edge(s2, true)?)
                    };
                    tangent.normalize()?;
                    pnt_seq.push(Pnt::from_xyz(tangent.xyz()));
                }
                tangents.push(Vec3::from_xyz(occt_geomfill::geomlib::inertia(&pnt_seq)?.0.xyz()));
            }
            let mut interpol = GeomApiInterpolate::new(&centers[i - 1..j], false, LIN_TOL)?;
            interpol.load(&tangents, &vec![true; tangents.len()], true)?;
            interpol.perform()?;
            let inter_curve = Arc::new(Curve::BSpline(interpol.curve()?));
            mid_edges[i - 1] = MakeEdge::curve(&inter_curve)?.edge()?.clone();
            i = j + 1;
        }
        Ok(())
    }
}

const LIN_TOL: f64 = 1.0e-5;
const ANG_TOL: f64 = 1.0e-7;
const OUT_OF_RANGE: Error = Error::NoSuchObject("BRepOffsetAPI_MiddlePath::Build: index out of range");

/// NCollection_Sequence::Value, 1-based.
fn at(seq: &[Shape], i: usize) -> Result<&Shape> {
    i.checked_sub(1).and_then(|i| seq.get(i)).ok_or(OUT_OF_RANGE)
}

fn seq_edge(seq: &[Edge], i: usize) -> Result<&Edge> {
    i.checked_sub(1).and_then(|i| seq.get(i)).ok_or(OUT_OF_RANGE)
}

/// NCollection_IndexedDataMap::FindFromKey
fn ancestors<'a>(m: &'a IndexedDataMapOfShapeListOfShape, s: &Shape) -> Result<&'a Vec<Shape>> {
    m.seek(s).ok_or(Error::NoSuchObject("NCollection_IndexedDataMap::FindFromKey"))
}

/// The step of a path as an edge, null when the path stands at a vertex.
fn edge_or_null(step: &Shape) -> Result<Edge> {
    if step.shape_type() == ShapeEnum::Edge {
        Ok(topods::edge(step)?)
    } else {
        Ok(Edge::default())
    }
}

/// In `Build`: the arc between two centres when all steps of the paths are arcs round one axis with the same ends. An
/// edge that cannot be made is null too.
fn mid_arc(steps: &[Edge], center1: &Pnt, center2: &Pnt) -> Result<Option<Edge>> {
    let mut reference: Option<(Ax1, Dir, Dir, f64, Vec3)> = None;
    for e in steps {
        let (Some(mut curve), fpar, lpar) = bt::curve_transformed(e)? else {
            return Err(Error::NullObject("BRepOffsetAPI_MiddlePath::Build"));
        };
        if let Curve::Trimmed(t) = curve.as_ref() {
            curve = t.basis_curve().clone();
        }
        let Curve::Circle(circle) = curve.as_ref() else {
            return Err(Error::NullObject("BRepOffsetAPI_MiddlePath::Build"));
        };
        let circ = circle.circ();
        let dir_to = |u: f64| -> Result<Dir> { Ok(Dir::from_vec(Vec3::from_points(circ.location(), &curve.value(u)?))?) };
        let (dir1, dir2) = (dir_to(fpar)?, dir_to(lpar)?);
        if let Some((axis, the_dir1, the_dir2, _, _)) = &reference {
            let an_axis = circ.axis();
            if !Lin::new(*an_axis).contains(axis.location(), LIN_TOL) || !an_axis.is_parallel(axis, ANG_TOL) {
                return Ok(None);
            }
            let same = |a: &Dir, b: &Dir| a.is_equal(b, ANG_TOL);
            if !((same(&dir1, the_dir1) && same(&dir2, the_dir2)) || (same(&dir1, the_dir2) && same(&dir2, the_dir1))) {
                return Ok(None);
            }
        } else {
            let is_forward = e.orientation() == Orientation::Forward;
            let mut tangent = curve.d1(if is_forward { fpar } else { lpar })?.d1;
            if e.orientation() == Orientation::Reversed {
                tangent.reverse();
            }
            reference = Some((*circ.axis(), dir1, dir2, lpar - fpar, tangent));
        }
    }
    let Some((mut the_axis, _, _, the_angle, the_tangent)) = reference else {
        return Ok(None);
    };
    let axis_loc = the_axis.location().xyz();
    let axis_dir = the_axis.direction().xyz();
    let parameter = (center1.xyz() - axis_loc).dot(axis_dir);
    let center_of_circ = Pnt::from_xyz(axis_loc + axis_dir * parameter);
    let vec1 = Vec3::from_points(&center_of_circ, center1);
    let vec2 = Vec3::from_points(&center_of_circ, center2);
    let mut an_angle = vec1.angle_with_ref(&vec2, &Vec3::from_dir(the_axis.direction()))?;
    if an_angle < 0.0 {
        an_angle += 2.0 * std::f64::consts::PI;
    }
    if (an_angle - the_angle).abs() > ANG_TOL {
        the_axis.reverse();
    }
    let circle_round = |axis: &Ax1| -> Result<Arc<Curve>> {
        let ax2 = Ax2::new(center_of_circ, *axis.direction(), Dir::from_vec(vec1)?)?;
        Ok(Arc::new(Curve::Circle(Circle::from_circ(&Circ::new(ax2, vec1.magnitude())?))))
    };
    let mut the_circle = circle_round(&the_axis)?;
    if the_circle.d1(0.0)?.d1.dot(&the_tangent) < 0.0 {
        the_axis.reverse();
        the_circle = circle_round(&the_axis)?;
    }
    let me = MakeEdge::curve_params(&the_circle, 0.0, the_angle)?;
    Ok(if me.is_done() { Some(me.edge()?.clone()) } else { None })
}

/// `IsLinear`: the line the edge lies on, if it is straight.
pub fn is_linear(an_edge: &Edge) -> Result<Option<Lin>> {
    let (Some(mut curve), _, _) = bt::curve_transformed(an_edge)? else {
        return Err(Error::NullObject("IsLinear"));
    };
    if let Curve::Trimmed(t) = curve.as_ref() {
        curve = t.basis_curve().clone();
    }
    let line = |p1: Pnt, p2: Pnt| -> Result<Option<Lin>> {
        // gce_MakeLin leaves out coincident points.
        if p1.distance(&p2) < occt_gp::gp::resolution() {
            return Err(Error::NotDone("gce_MakeLin"));
        }
        Ok(Some(Lin::from_pnt_dir(p1, Dir::from_vec(Vec3::from_points(&p1, &p2))?)))
    };
    match curve.as_ref() {
        Curve::Line(l) => Ok(Some(l.lin())),
        Curve::Bezier(b) if b.nb_poles() == 2 => line(b.pole(1)?, b.pole(2)?),
        Curve::BSpline(b) if b.nb_poles() == 2 => line(b.pole(1)?, b.pole(2)?),
        _ => Ok(None),
    }
}

/// `TypeOfEdge`: the type of its curve; a spline of two poles counts as a line.
pub fn type_of_edge(an_edge: &Edge) -> Result<CurveType> {
    if is_linear(an_edge)?.is_some() {
        return Ok(CurveType::Line);
    }
    Ok(BRepAdaptorCurve::new(an_edge)?.get_type())
}

/// `TangentOfEdge`: the tangent at the first or last point, in the direction of the edge.
pub fn tangent_of_edge(a_shape: &Shape, on_first: bool) -> Result<Vec3> {
    let an_edge = topods::edge(a_shape)?;
    let or = an_edge.orientation();
    let (Some(curve), fpar, lpar) = bt::curve_transformed(&an_edge)? else {
        return Err(Error::NullObject("TangentOfEdge"));
    };
    let par = if on_first == (or == Orientation::Forward) { fpar } else { lpar };
    let mut tangent = curve.d1(par)?.d1;
    if or == Orientation::Reversed {
        tangent.reverse();
    }
    Ok(tangent)
}

/// `IsValidEdge`: whether the edge meets the border of the face only at its own vertices.
pub fn is_valid_edge(the_edge: &Edge, the_face: &Face) -> Result<bool> {
    let (v1, v2) = top_exp::vertices(the_edge, false);
    let tol = precision::confusion();
    for e in Explorer::find(the_face, ShapeEnum::Edge) {
        let dist_mini = DistShapeShape::new(the_edge, &e, ExtFlag::MinMax, ExtAlgo::Grad, 1)?;
        if dist_mini.value()? <= tol {
            for i in 1..=dist_mini.nb_solution() {
                if dist_mini.support_type_shape2(i)? == SupportType::IsOnEdge {
                    return Ok(false);
                }
                let a_vertex = dist_mini.support_on_shape2(i)?;
                if !(a_vertex.is_same(&v1) || a_vertex.is_same(&v2)) {
                    return Ok(false);
                }
            }
        }
    }
    Ok(true)
}

/// `GetUnifiedWire`: the wire of the edges that `the_unifier` made of the edges of `the_wire`.
pub fn get_unified_wire(the_wire: &Wire, the_unifier: &UnifySameDomain) -> Result<Wire> {
    let mut wmaker = MakeWire::new();
    let mut generated_edges = MapOfShape::new();
    let mut wexp = WireExplorer::new(the_wire)?;
    while wexp.more() {
        occt_parallel::tick();
        let ls = the_unifier.history().modified(wexp.current());
        if ls.is_empty() {
            wmaker.add_edge(wexp.current())?;
        }
        for s in ls {
            // Several edges can have become one.
            if generated_edges.add(s) {
                wmaker.add_edge(&topods::edge(s)?)?;
            }
        }
        wexp.next()?;
    }
    Ok(wmaker.wire()?.clone())
}
