// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_OffsetWire: the parallel of the wires of a planar face. The parallel of each edge, and with round corners a
//! circle about each salient corner, is cut at the bisectors to its neighbours; the pieces that are far enough from
//! the wires are joined to new wires.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepadaptor::BRepAdaptorSurface;
use occt_brepbuilder::{MakeEdge, MakeVertex};
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder2::brep_lib::{build_curve3d, build_curves3d};
use occt_brepbuilder2::reshape::Substitution;
use occt_classify::lprop::CLProps2d;
use occt_geom::geom2d::{Circle2d, Curve2d, GeomCurve2d, HCurve2d, Line2d, OffsetCurve2d, TrimmedCurve2d};
use occt_geom::{
    Curve, CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomCurve, GeomSurface, HSurface, Shape as Continuity,
    Surface,
};
use occt_gp::{gp, precision, Ax2d, Circ2d, Dir2d, Pnt, Pnt2d, Trsf, Vec2d, Vec3, XYZ};
use occt_mat2d::bisector::Bisec;
use occt_mat2d::brep_mat2d::{BisectingLocus, Explorer as MatExplorer, LinkTopoBilo};
use occt_mat2d::mat::{NodeId, Side};
use occt_mat2d::mat2d::cut_curve;
use occt_mat2d::offset_adaptor::{offset_circle, offset_line};
use occt_mat2d::{JoinType, Rules};
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::{map_shapes, map_shapes_and_ancestors, vertices, wire_vertices};
use occt_topo::top_tools::{IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape};
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{topods, Builder, Edge, Explorer, Face, Location, Orientation, Shape, ShapeEnum, Vertex, Wire};

use crate::spine_distance::SpineDistance;
use crate::trim_edge_tool::{extends, pcurve, Crossing, Ends, TrimEdgeTool};
use crate::wire_crossings::{edges_meet, Meeting};
use crate::{Error, Result};

const CONF: f64 = precision::confusion();
const P_CONF: f64 = precision::p_confusion();
const NOT_FOUND: Error = Error::NoSuchObject("NCollection_DataMap::Find");

/// NCollection_IndexedDataMap<TopoDS_Shape, V> with the default hasher: two shapes that differ in their orientation
/// are two keys.
#[derive(Clone, Default)]
struct OrientedMap<V> {
    keys: Vec<Shape>,
    values: Vec<V>,
    /// The index of a shape for each orientation, from 1 on.
    index: IndexedDataMapOfShape<[usize; 4]>,
}

impl<V> OrientedMap<V> {
    fn find_index(&self, k: &Shape) -> usize {
        self.index.seek(k).map_or(0, |i| i[k.orientation() as usize])
    }
    fn contains(&self, k: &Shape) -> bool {
        self.find_index(k) != 0
    }
    fn get(&self, k: &Shape) -> Option<&V> {
        self.values.get(self.find_index(k).wrapping_sub(1))
    }
    fn get_mut(&mut self, k: &Shape) -> Option<&mut V> {
        let i = self.find_index(k);
        self.values.get_mut(i.wrapping_sub(1))
    }
    fn set_index(&mut self, k: &Shape, i: usize) {
        if !self.index.contains(k) {
            self.index.add(k, [0; 4]);
        }
        if let Some(x) = self.index.change_seek(k) {
            x[k.orientation() as usize] = i;
        }
    }
    /// Add: a key that is there keeps its value.
    fn add(&mut self, k: &Shape, v: V) {
        if !self.contains(k) {
            self.keys.push(k.clone());
            self.values.push(v);
            self.set_index(k, self.keys.len());
        }
    }
    /// RemoveFromIndex (from 0 on): the last pair takes the place.
    fn remove_at(&mut self, i: usize) -> Option<V> {
        if i >= self.keys.len() {
            return None;
        }
        let key = self.keys.swap_remove(i);
        let value = self.values.swap_remove(i);
        self.set_index(&key, 0);
        if let Some(moved) = self.keys.get(i).cloned() {
            self.set_index(&moved, i + 1);
        }
        Some(value)
    }
    fn len(&self) -> usize {
        self.keys.len()
    }
    fn clear(&mut self) {
        self.keys.clear();
        self.values.clear();
        self.index.clear();
    }
}

/// NCollection_DataMap::Bind on a map by IsSame.
fn bind(m: &mut IndexedDataMapOfShape<Shape>, k: &Shape, v: &Shape) {
    match m.change_seek(k) {
        Some(x) => *x = v.clone(),
        None => {
            m.add(k, v.clone());
        }
    }
}

/// `BRep_Tool::CurveOnSurface(E, F, f, l)`
pub(crate) fn curve_on_face(e: &Edge, f: &Face) -> Result<(HCurve2d, f64, f64)> {
    let (c, first, last, _) = bt::curve_on_surface(e, f);
    Ok((c.ok_or(Error::NullObject("BRep_Tool::CurveOnSurface"))?, first, last))
}

/// The surface of the face, which has to be a plane.
fn plane_of(f: &Face) -> Result<HSurface> {
    let s = bt::surface_transformed(f)?.ok_or(Error::NullObject("BRep_Tool::Surface"))?;
    match &*s {
        Surface::Plane(_) => Ok(s),
        _ => Err(Error::NullObject("BRepFill_OffsetWire: the face is not on a Geom_Plane")),
    }
}

/// BRep_Tool::Pnt, which throws Standard_NullObject for a null vertex.
fn pnt(v: &Vertex) -> Result<Pnt> {
    if v.is_null() {
        return Err(Error::NullObject("BRep_Tool:: TopoDS_Vertex hasn't gp_Pnt"));
    }
    Ok(bt::pnt(v))
}

/// EdgeVertices: the vertices of an edge in its direction.
fn edge_vertices(e: &Edge) -> (Vertex, Vertex) {
    let (v1, v2) = vertices(e, false);
    if e.orientation() == Orientation::Reversed {
        (v2, v1)
    } else {
        (v1, v2)
    }
}

/// BRepLib_MakeEdge(V1, V2) as an edge.
fn segment(v1: &Vertex, v2: &Vertex) -> Result<Edge> {
    Ok(MakeEdge::from_vertices(v1, v2)?.edge()?.clone())
}

/// BRepFill_OffsetWire
#[derive(Clone)]
pub struct OffsetWire {
    spine: Face,
    work_spine: Face,
    /// The work spine of the last Perform, with the chains that stood in for edges.
    last_spine: Face,
    offset: f64,
    is_open_result: bool,
    shape: Shape,
    is_done: bool,
    join_type: JoinType,
    map: OrientedMap<Vec<Shape>>,
    /// The maps of the work spine by OCCT's rules and with the repairs, as far as they were asked for.
    maps: [Option<Result<Arc<Map>>>; 2],
    /// The shape of the spine each shape of the work spine comes from. OCCT walks this map in the order of addresses.
    map_spine: IndexedDataMapOfShape<Shape>,
    /// The map as it was before the last Perform put chains for edges into it.
    prepared_map_spine: Option<IndexedDataMapOfShape<Shape>>,
    call_gen: bool,
    error: Option<Error>,
    /// Edges that bend more than the offset allows are in the spine.
    beyond_bend: bool,
    rules: Rules,
}

/// The map of the bisectors on the left of a spine.
struct Map {
    bilo: BisectingLocus,
    link: LinkTopoBilo,
}

impl Map {
    fn new(spine: &Face, join_type: JoinType, is_open_result: bool, rules: Rules) -> Result<Map> {
        let exp = MatExplorer::new(spine)?;
        let bilo = BisectingLocus::new(&exp, 1, Side::Left, join_type, is_open_result, rules)?;
        let link = LinkTopoBilo::new(&exp, &bilo)?;
        Ok(Map { bilo, link })
    }
}

/// How the edges are treated that the map of bisectors or the parallel has trouble with.
#[derive(Clone, Copy)]
struct Way {
    /// Edges that bend more than the offset allows keep their parallels, which turn back on themselves: only the parts
    /// that no other point of the edge is nearer to count.
    beyond_bend: bool,
    /// How far these edges may be from chains of segments that stand in for them, as a part of the offset. 0: none do.
    segments: f64,
    /// Whole circles are cut in parts: the map breaks off at some of them.
    cut_circles: bool,
}

impl Way {
    const NONE: Way = Way { beyond_bend: false, segments: 0., cut_circles: false };
    const OCCT: Way = Way { segments: 0.01, ..Way::NONE };
}

/// What a Perform leaves behind.
struct Answer {
    shape: Shape,
    is_done: bool,
    map: OrientedMap<Vec<Shape>>,
    map_spine: IndexedDataMapOfShape<Shape>,
}

/// What is asked of an answer besides that no point is nearer to the spine than the offset.
#[derive(Clone, Copy, PartialEq)]
enum Ask {
    Nothing,
    /// Of each wire of the spine that has points at the offset with nothing nearer, one of them is there.
    EachWire,
    /// All such points are there, and nothing lies on another parallel.
    All,
}

/// What [`OffsetWire::whole_circle`] finds out about a parallel.
enum Circle {
    /// It is not that of a whole circle.
    None,
    /// All of it counts.
    Whole,
    /// The vertices that are left end its pieces, two each.
    Cut,
}

/// A point where parallels touch, with its parameters on those that have it inside. On others it is a corner.
struct Touch {
    vertex: Shape,
    sides: Vec<(Shape, f64)>,
}

/// What KPartCircle makes: nothing when the radius would vanish.
type KPart = Option<Shape>;

/// KPartCircle: a face of one edge that is a closed circle, or that is any edge where the result may be open, has a
/// parallel without corners. None when the face is another one.
fn k_part_circle(
    spine: &Face,
    offset: f64,
    is_open_result: bool,
    alt: f64,
    map: &mut OrientedMap<Vec<Shape>>,
) -> Result<Option<KPart>> {
    let mut exp = Explorer::find(spine, ShapeEnum::Edge);
    if !exp.more() {
        return Ok(None);
    }
    let e = topods::edge(exp.current())?;
    exp.next();
    if exp.more() {
        return Ok(None);
    }
    let (c, _, _, _) = bt::curve(&e);
    let Some(c) = c else { return Ok(None) };
    let is_circle = match match &*c {
        Curve::Trimmed(t) => &**t.basis_curve(),
        c => c,
    } {
        Curve::Circle(_) => true,
        // An ellipse with equal axes. In OCCT it ends in the map of the bisectors, which breaks off.
        Curve::Ellipse(e) => e.major_radius() - e.minor_radius() <= CONF,
        _ => false,
    };
    if !((is_circle && bt::is_closed(&e)) || is_open_result) {
        return Ok(None);
    }

    let mut an_offset = offset;
    let (pcurve, f, l) = curve_on_face(&e, spine)?;
    let ahc = Geom2dAdaptorCurve::with_bounds(&pcurve, f, l)?;
    if e.orientation() == Orientation::Forward {
        an_offset *= -1.;
    }
    let oc: Curve2d = match ahc.get_type() {
        CurveType::Line => Line2d::from_lin2d(&offset_line(&ahc.line()?, an_offset)?).into(),
        t @ (CurveType::Circle | CurveType::Ellipse) if is_circle || t == CurveType::Circle => {
            let circ = if t == CurveType::Circle {
                ahc.circle()?
            } else {
                let e = ahc.ellipse()?;
                Circ2d::from_ax22d(e.axis(), e.major_radius())?
            };
            // OCCT forgets that the circle may run clockwise in the plane, and offsets it to the wrong side.
            if !bt::is_closed(&e) || !circ.is_direct() {
                an_offset *= -1.;
            }
            if an_offset > 0. || an_offset.abs() < circ.radius() {
                Circle2d::from_circ2d(&Circ2d::from_ax22d(circ.position(), circ.radius() + an_offset)?).into()
            } else {
                return Ok(Some(None));
            }
        }
        _ => {
            let t = TrimmedCurve2d::with_defaults(pcurve, f, l)?;
            OffsetCurve2d::new(Arc::new(t.into()), an_offset, false)?.into()
        }
    };
    let plane = plane_of(spine)?;
    let mut edge = MakeEdge::pcurve_params(&Arc::new(oc), &plane, f, l)?.edge()?.clone();
    build_curve3d(&edge, 1.0e-5, Continuity::C1, 14, 0)?;
    // The plane has the location of the face already. OCCT gives the edge that of the old edge as well.
    edge.set_orientation(e.orientation());
    if alt.abs() > gp::resolution() {
        let nor = *BRepAdaptorSurface::new(spine, false)?.plane()?.axis();
        let mut t = Trsf::new();
        t.set_translation(&(alt * Vec3::from_dir(nor.direction())));
        edge.move_(&Location::new(&t));
    }
    map.add(&e, vec![edge.as_shape().clone()]);
    let wire = MakeWire::from_edges(&[edge])?.wire()?.clone();
    Ok(Some(Some(wire.into_shape())))
}

impl OffsetWire {
    /// BRepFill_OffsetWire(): what [`OffsetWire::perform_with_bilo`] starts from.
    pub fn empty() -> OffsetWire {
        OffsetWire {
            spine: Face::default(),
            work_spine: Face::default(),
            last_spine: Face::default(),
            offset: 0.,
            is_open_result: false,
            shape: Shape::default(),
            is_done: false,
            join_type: JoinType::Arc,
            map: OrientedMap::default(),
            maps: [None, None],
            map_spine: IndexedDataMapOfShape::new(),
            prepared_map_spine: None,
            call_gen: false,
            error: None,
            beyond_bend: false,
            rules: Rules::Occt,
        }
    }

    /// BRepFill_OffsetWire(Spine, Join, IsOpenResult): cuts the spine for the bisectors. OCCT computes their map here,
    /// this is done in the first Perform that needs it.
    pub fn new(spine: &Face, join_type: JoinType, is_open_result: bool) -> Result<OffsetWire> {
        let spine = spine.oriented(Orientation::Forward);
        plane_of(&spine)?;
        let exp = MatExplorer::new(&spine)?;
        let mut w = OffsetWire {
            spine: topods::face(&exp.modified_shape(&spine))?,
            is_open_result,
            join_type,
            ..OffsetWire::empty()
        };
        w.prepare_spine()?;
        // The explorer puts a new edge or corner for one that leaves a gap to its neighbour. In OCCT nothing leads back from
        // it to the edge of the spine.
        let old = [ShapeEnum::Edge, ShapeEnum::Vertex].into_iter().flat_map(|k| Explorer::find(&spine, k));
        for x in old {
            let new = exp.modified_shape(&x);
            if new.is_same(&x) {
                continue;
            }
            for i in 1..=w.map_spine.extent() {
                let origin = w.map_spine.change_from_index(i);
                if origin.is_same(&new) {
                    *origin = x.oriented(origin.orientation());
                }
            }
        }
        Ok(w)
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }
    pub fn spine(&self) -> &Face {
        &self.spine
    }
    /// Shape: the generated wire, or a compound of several.
    pub fn shape(&self) -> &Shape {
        &self.shape
    }
    pub fn join_type(&self) -> JoinType {
        self.join_type
    }
    /// The exception that ended the last Perform without a result, which OCCT catches and forgets.
    pub fn error(&self) -> Option<&Error> {
        self.error.as_ref()
    }

    /// GeneratedShapes: the edges that an edge or vertex of the spine gave in the last Perform.
    pub fn generated_shapes(&mut self, spine_shape: &Shape) -> &[Shape] {
        if !self.call_gen {
            let pairs: Vec<(Shape, Shape)> = self.map_spine.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
            for (key, value) in pairs {
                for (k, v) in [(key.clone(), value.clone()), (key.reversed(), value.reversed())] {
                    if self.map.contains(&k) {
                        self.map.add(&v, Vec::new());
                        if !v.is_same(&k) {
                            let i = self.map.find_index(&k);
                            let mut l = self.map.values.get_mut(i - 1).map(std::mem::take).unwrap_or_default();
                            if let Some(x) = self.map.get_mut(&v) {
                                x.append(&mut l);
                            }
                            self.map.remove_at(i - 1);
                        }
                    }
                }
            }
            self.call_gen = true;
        }
        self.map.get(spine_shape).map_or(&[], Vec::as_slice)
    }

    /// Perform(Offset, Alt): the parallel at a distance, lifted from the plane by `alt`. An exception on the way
    /// leaves the object without a result; a wire that does not close is an error.
    pub fn perform(&mut self, offset: f64, alt: f64) -> Result<()> {
        self.error = None;
        match self.perform_all(offset, alt) {
            Ok(true) => return Ok(()),
            Ok(false) => {}
            Err(e) => {
                self.error = Some(e);
                self.shape = Shape::default();
                self.is_done = false;
                return Ok(());
            }
        }
        if !self.is_open_result && !self.shape.is_null() {
            let mut exp = Explorer::find(&self.shape, ShapeEnum::Wire);
            while exp.more() {
                occt_parallel::tick();
                if !exp.current().closed() {
                    self.shape = Shape::default();
                    self.is_done = false;
                    return Err(Error::Construction("Offset wire is not closed."));
                }
                exp.next();
            }
        }
        Ok(())
    }

    /// The guarded part of Perform; true where OCCT returns from Perform at once.
    fn perform_all(&mut self, offset: f64, alt: f64) -> Result<bool> {
        self.call_gen = false;
        self.forget_last_perform();
        if let Some(r) = k_part_circle(&self.work_spine, offset, self.is_open_result, alt, &mut self.map)? {
            self.is_done = r.is_some();
            if let Some(s) = r {
                self.shape = s;
            }
            return Ok(true);
        }

        if offset < CONF {
            return self.attempt(Rules::Occt, Way::OCCT, offset, alt);
        }
        const TOL: f64 = 1.0e-5;
        // How far an answer may be off, as a part of the offset: with OCCT segments may stand in for a curve.
        const SHARES: [f64; 4] = [1.0e-4, 1.1e-3, 3.0e-3, 0.011];
        const WRONG: Error = Error::NotDone("BRepFill_OffsetWire: the wires are not the whole parallel");
        let mut error = None;
        // Only the parallel with round corners is known without an algorithm: all points at the offset. Of the others it
        // is known that no point is nearer, and as a rule the points at the offset belong to them too.
        if self.join_type != JoinType::Arc || self.is_open_result {
            let mut near = None;
            for rules in [Rules::Occt, Rules::Repaired] {
                let r = self.attempt(rules, Way::OCCT, offset, alt);
                let crosses = r.is_ok() && edges_meet(&self.shape)? == Meeting::Crossing;
                if !crosses && self.is_right(&r, offset, TOL, Ask::All) {
                    return r;
                }
                let is_near = !crosses && SHARES.iter().any(|s| self.is_right(&r, offset, TOL.max(s * offset), Ask::EachWire));
                if is_near && near.is_none() {
                    near = Some((r.clone(), self.answer()));
                }
                error = error.or(r.err());
            }
            let (r, answer) = near.ok_or(error.unwrap_or(WRONG))?;
            self.set_answer(answer);
            return r;
        }

        // What OCCT does fails here and there. The answer is held against the definition, and other ways are tried.
        let bad_edges = !self.bad_edges(Rules::Occt, offset).is_ok_and(|b| b.is_empty());
        let circles = !whole_circles(&self.work_spine)?.is_empty();
        // The best of the answers that are not right.
        let mut near: Option<(f64, Result<bool>, Answer)> = None;
        for (rules, way, is_of_use) in [
            (Rules::Occt, Way { beyond_bend: true, ..Way::NONE }, bad_edges),
            (Rules::Repaired, Way { beyond_bend: true, ..Way::NONE }, bad_edges),
            (Rules::Occt, Way { segments: 0.001, ..Way::NONE }, bad_edges),
            (Rules::Repaired, Way { segments: 0.001, ..Way::NONE }, bad_edges),
            (Rules::Occt, Way::OCCT, true),
            (Rules::Repaired, Way::OCCT, true),
            (Rules::Repaired, Way { cut_circles: true, ..Way::OCCT }, circles),
        ] {
            if !is_of_use {
                continue;
            }
            // Segments cannot be better than that.
            if bad_edges && near.as_ref().is_some_and(|n| n.0 < 1.1 * way.segments) {
                break;
            }
            let r = self.attempt(rules, way, offset, alt);
            let is_exact = self.is_right(&r, offset, TOL, Ask::All);
            let mut share = if is_exact { Some(TOL) } else { SHARES.into_iter().find(|s| self.is_right(&r, offset, s * offset, Ask::All)) };
            if share.is_some() {
                // The edges end that far from their vertices.
                let tolerances = Explorer::find(&self.shape, ShapeEnum::Vertex).map(|v| Ok(bt::tolerance_vertex(&topods::vertex(&v)?)));
                let loose = tolerances.collect::<Result<Vec<f64>>>()?.into_iter().fold(0., f64::max);
                match edges_meet(&self.shape)? {
                    Meeting::No if is_exact && loose <= 10. * TOL => return r,
                    Meeting::No => {}
                    // Where the map lacks a bisector a wire goes through one point twice and is not cut there.
                    Meeting::Touch => share = share.map(|s| s.max(0.002)),
                    Meeting::Crossing => share = None,
                }
                share = share.map(|s| s.max(loose / offset)).filter(|s| *s <= SHARES[3]);
            }
            if let Some(share) = share.filter(|s| near.as_ref().is_none_or(|n| *s < n.0)) {
                near = Some((share, r.clone(), self.answer()));
            }
            error = error.or(r.err());
        }
        if let Some((_, r, answer)) = near {
            self.set_answer(answer);
            return r;
        }
        Err(error.unwrap_or(WRONG))
    }

    /// The map of the work spine.
    fn map_of_bisectors(&mut self, rules: Rules) -> Result<Arc<Map>> {
        let i = usize::from(rules == Rules::Repaired);
        if self.maps[i].is_none() {
            let map = Map::new(&self.work_spine, self.join_type, self.is_open_result, rules);
            self.maps[i] = Some(map.map(Arc::new));
        }
        self.maps[i].clone().unwrap_or(Err(NOT_FOUND))
    }

    /// CheckBadEdges of the work spine.
    fn bad_edges(&mut self, rules: Rules, offset: f64) -> Result<Vec<Shape>> {
        let map = self.map_of_bisectors(rules)?;
        check_bad_edges(&self.work_spine, offset, &map.bilo, &map.link)
    }

    /// One way to the parallel; true where OCCT returns from Perform at once.
    fn attempt(&mut self, rules: Rules, way: Way, offset: f64, alt: f64) -> Result<bool> {
        self.forget_last_perform();
        self.is_done = false;
        self.shape = Shape::default();
        let mut chains = Vec::new();
        if way.segments > 0. {
            for e in self.bad_edges(rules, offset)? {
                let chain = segments_of(&topods::edge(&e)?, way.segments * offset.abs())?;
                chains.push((e, chain));
            }
        }
        if way.cut_circles {
            chains.extend(whole_circles(&self.work_spine)?);
        }
        (self.beyond_bend, self.rules) = (way.beyond_bend, rules);
        let work_spine = self.work_spine.clone();
        let r = self.perform_on_chains(&work_spine, &chains, offset, alt);
        self.last_spine = std::mem::replace(&mut self.work_spine, work_spine);
        (self.beyond_bend, self.rules) = (false, Rules::Occt);
        r
    }

    /// Whether an attempt has succeeded, with closed wires that are the parallel as far as it is asked.
    fn is_right(&self, r: &Result<bool>, offset: f64, tolerance: f64, ask: Ask) -> bool {
        let is_closed = || self.is_open_result || Explorer::find(&self.shape, ShapeEnum::Wire).all(|w| is_ring(&w));
        r.is_ok()
            && self.is_done
            && is_closed()
            && self.is_parallel(&self.work_spine, offset, tolerance, ask).unwrap_or(false)
    }

    /// What a Perform leaves behind.
    fn answer(&self) -> Answer {
        Answer {
            shape: self.shape.clone(),
            is_done: self.is_done,
            map: self.map.clone(),
            map_spine: self.map_spine.clone(),
        }
    }
    fn set_answer(&mut self, a: Answer) {
        self.shape = a.shape;
        self.is_done = a.is_done;
        self.map = a.map;
        let of_last = std::mem::replace(&mut self.map_spine, a.map_spine);
        if self.prepared_map_spine.is_none() {
            self.prepared_map_spine = Some(of_last);
        }
    }

    /// Each Perform starts from the spine as it was prepared. In OCCT an edge that was replaced once is no longer an
    /// origin of anything, and a circle keeps the edge that it gave first.
    fn forget_last_perform(&mut self) {
        self.map.clear();
        if let Some(m) = self.prepared_map_spine.take() {
            self.map_spine = m;
        }
    }

    /// Perform with some edges replaced by others; true where OCCT returns from Perform at once.
    fn perform_on_chains(
        &mut self,
        work_spine: &Face,
        chains: &[(Shape, Vec<Shape>)],
        offset: f64,
        alt: f64,
    ) -> Result<bool> {
        if !chains.is_empty() {
            let mut subst = Substitution::new();
            self.prepared_map_spine = Some(self.map_spine.clone());
            for (an_e, chain) in chains {
                self.update_map_spine(an_e, chain)?;
                subst.substitute(an_e, chain);
            }
            let mut wires = Vec::new();
            for wire in TIterator::of(work_spine) {
                subst.build(&wire)?;
                if subst.is_copied(&wire) {
                    let new_wire = subst.copy(&wire)?.first().ok_or(NOT_FOUND)?.clone();
                    new_wire.set_closed(wire.closed());
                    wires.push((wire, new_wire));
                }
            }
            subst.clear();
            for (wire, new_wire) in wires {
                subst.substitute(&wire, &[new_wire]);
            }
            subst.build(work_spine)?;
            if subst.is_copied(work_spine) {
                let changed = topods::face(subst.copy(work_spine)?.first().ok_or(NOT_FOUND)?)?;
                let map = Map::new(&changed, self.join_type, self.is_open_result, self.rules)?;
                if !map.bilo.is_done() {
                    return Ok(true);
                }
                self.perform_with_bilo(&changed, offset, &map.bilo, &map.link, self.join_type, alt)?;
                return Ok(false);
            }
        }
        let map = self.map_of_bisectors(self.rules)?;
        self.perform_with_bilo(work_spine, offset, &map.bilo, &map.link, self.join_type, alt)?;
        Ok(false)
    }

    /// Whether no point of the last parallel is nearer to the edges of a face than the offset, as far as points can tell.
    pub fn keeps_away_from(&self, face: &Face, offset: f64) -> Result<bool> {
        self.is_parallel(face, offset, 1.0e-5, Ask::Nothing)
    }

    /// Whether the pieces in the map are the parallel of a spine at the offset, as far as points on every edge can tell: a
    /// point of a piece has no point of the spine nearer than the offset, something is left on one side of each piece,
    /// and a point at the offset from an edge that has none nearer lies on a piece.
    fn is_parallel(&self, spine: &Face, offset: f64, tolerance: f64, ask: Ask) -> Result<bool> {
        let last = if self.last_spine.is_same(spine) { None } else { Some(SpineDistance::new(&self.last_spine)?) };
        let spine = SpineDistance::new(spine)?;
        // The pieces are the parallels of this one.
        let last = last.as_ref().unwrap_or(&spine);
        let mut pieces = Vec::new();
        for x in self.map.values.iter().flatten() {
            let (c, f, l) = pcurve(&topods::edge(x)?)?;
            pieces.push((x.clone(), c.clone(), f, l));
            let c = Geom2dAdaptorCurve::with_bounds(&c, f, l)?;
            for u in spine.stations(&c, f, l, offset)? {
                if spine.is_nearer(&c.value(u)?, offset - tolerance)? {
                    return Ok(false);
                }
            }
            if ask == Ask::All && is_flat(last, &c, offset)? {
                return Ok(false);
            }
        }
        if ask == Ask::Nothing {
            return Ok(true);
        }
        // For each wire the number of points that should be there, and of those that are.
        let mut found = vec![[0usize; 2]; spine.edges.iter().map(|e| e.wire + 1).max().unwrap_or(0)];
        let pieces = SpineDistance::from_curves(pieces)?;
        for e in &spine.edges {
            let mut ranges = Vec::new();
            for piece in self.map.get(&e.edge).into_iter().flatten() {
                let (_, f, l) = pcurve(&topods::edge(piece)?)?;
                ranges.push((f, l));
            }
            let c = e.curve.curve()?;
            let circle = if e.adaptor.get_type() == CurveType::Circle { Some(e.adaptor.circle()?) } else { None };
            // The trimmed parallel of an arc may lie a turn farther on its circle.
            let turn = if circle.is_some() { 2. * PI } else { 0. };
            let (f, l) = (c.first_parameter(), c.last_parameter());
            let side = if e.edge.orientation() == Orientation::Reversed { 1. } else { -1. };
            for u in spine.stations(&e.adaptor, f, l, 2. * offset)? {
                // At the ends of the edge the neighbour is as near.
                let margin = 0.01 * (l - f);
                let is_on = |u: f64| ranges.iter().any(|r| u >= r.0 && u <= r.1);
                if u < f + margin || u > l - margin {
                    continue;
                }
                if is_on(u) || is_on(u + turn) || is_on(u - turn) {
                    found[e.wire][0] += 1;
                    found[e.wire][1] += 1;
                    continue;
                }
                let d = c.d1(u)?;
                let t = Dir2d::from_vec(&d.d1)?;
                let n = Dir2d::new(side * t.y(), -side * t.x())?;
                let q = Pnt2d::new(d.p.x() + offset * n.x(), d.p.y() + offset * n.y());
                if let Some(c) = &circle {
                    // An arc may shrink to its centre.
                    let (from_p, from_q) = (Vec2d::from_points(c.location(), &d.p), Vec2d::from_points(c.location(), &q));
                    if from_p.dot(&from_q) <= 4. * tolerance * c.radius() {
                        continue;
                    }
                }
                if !spine.is_free(&d.p, &n, offset)? {
                    continue;
                }
                // Parallels that meet at a small angle may be cut beside their crossing and are near all the same.
                let is_there = pieces.is_nearer(&q, 2. * tolerance)?;
                if !is_there && ask == Ask::All {
                    return Ok(false);
                }
                found[e.wire][0] += 1;
                found[e.wire][1] += usize::from(is_there);
            }
        }
        Ok(found.iter().all(|f| f[0] == 0 || f[1] > 0))
    }

    /// The new edges and vertices come from where the replaced edge came from.
    fn update_map_spine(&mut self, old: &Shape, chain: &[Shape]) -> Result<()> {
        let Some(origin) = self.map_spine.seek(old).cloned() else { return Ok(()) };
        for new in chain {
            bind(&mut self.map_spine, new, &origin);
            let (v1, v2) = edge_vertices(&topods::edge(new)?);
            for v in [v1, v2] {
                if !self.map_spine.contains(&v) {
                    self.map_spine.add(&v, origin.clone());
                }
            }
        }
        let i = self.map_spine.find_index(old);
        self.map_spine.remove_from_index(i);
        Ok(())
    }

    /// PerformWithBiLo(WSP, Offset, Locus, Link, Join, Alt)
    pub fn perform_with_bilo(
        &mut self,
        spine: &Face,
        offset: f64,
        locus: &BisectingLocus,
        link: &LinkTopoBilo,
        join: JoinType,
        alt: f64,
    ) -> Result<()> {
        self.is_done = false;
        self.work_spine = spine.oriented(Orientation::Forward);
        self.join_type = join;
        self.offset = offset;
        self.shape = Shape::default();
        if self.spine.is_null() {
            self.spine = spine.oriented(Orientation::Forward);
        }
        self.map.clear();
        if self.offset.abs() < CONF {
            self.copy_spine(alt)?;
            self.is_done = true;
            return Ok(());
        }
        let (open, work) = (self.is_open_result, self.work_spine.clone());
        if let Some(r) = k_part_circle(&work, offset, open, alt, &mut self.map)? {
            self.is_done = r.is_some();
            if let Some(s) = r {
                self.shape = s;
            }
            return Ok(());
        }

        let mut ref_plane = plane_of(&work)?;
        if alt.abs() > gp::resolution() {
            let an_alt = if work.orientation() == Orientation::Reversed { -alt } else { alt };
            let Surface::Plane(p) = &*ref_plane else { return Err(Error::NullObject("Geom_Plane")) };
            let mut t = Trsf::new();
            t.set_translation(&(an_alt * Vec3::from_dir(p.pln().axis().direction())));
            ref_plane = Arc::new(ref_plane.transformed(&t)?);
        }

        // The parallels of the edges and the circles about the corners.
        let mut ends: Ends = [Vertex::default(), Vertex::default()];
        if open {
            let it = TIterator::of(&self.spine);
            if !it.more() {
                return Err(Error::NullObject("BRepFill_OffsetWire: no wire"));
            }
            let (v1, v2) = wire_vertices(&topods::wire(it.value())?);
            ends = [v1, v2];
        }
        if locus.number_of_contours() == 0 {
            return Ok(());
        }
        for ic in 1..=locus.number_of_contours() {
            let nb = locus.number_of_elts(ic)?;
            let mut pe = link.generating_shape(locus.basic_elt(ic, nb)?)?.clone();
            for ie in 1..=nb {
                let se = link.generating_shape(locus.basic_elt(ic, ie)?)?;
                if se.shape_type() == ShapeEnum::Vertex {
                    if !se.is_same(&ends[0]) && !se.is_same(&ends[1]) {
                        make_circle(&topods::edge(&pe)?, se, &work, offset, &mut self.map, &ref_plane)?;
                    }
                } else {
                    make_offset(&topods::edge(se)?, &work, offset, &mut self.map, &ref_plane, open, join, &ends)?;
                    pe = se.clone();
                }
            }
        }

        // Arcs at the ends of an open result hang loose.
        if open && join == JoinType::Arc {
            if self.map.keys.first().is_some_and(|k| k.shape_type() == ShapeEnum::Vertex) {
                self.map.remove_at(0);
            }
            if self.map.keys.last().is_some_and(|k| k.shape_type() == ShapeEnum::Vertex) {
                self.map.remove_at(self.map.len() - 1);
            }
        }

        // The vertices of the result: where the bisectors cut the parallels.
        // `detromp` keeps the vertices that end a piece of a bisector outside the offset: only they count.
        let builder = Builder;
        let mut map_node_vertex: Vec<(NodeId, Vertex)> = Vec::new();
        let mut on_edges: IndexedDataMapOfShape<Vec<(Shape, f64)>> = IndexedDataMapOfShape::new();
        let mut detromp: OrientedMap<Vec<Shape>> = OrientedMap::default();
        let mut touches: Vec<Touch> = Vec::new();
        let graph = locus.graph();
        let repaired = self.rules == Rules::Repaired && self.join_type == JoinType::Arc;
        for i in 1..=graph.number_of_arcs() {
            let arc_id = graph.arc(i)?;
            let arc = &graph[arc_id];
            let (bisec, reverse) = locus.geom_bis(arc_id)?;
            let s = [link.generating_shape(arc.first_element)?, link.generating_shape(arc.second_element)?];
            let (Some(l0), Some(l1)) = (self.map.get(s[0]), self.map.get(s[1])) else { continue };
            let first = |l: &[Shape]| topods::edge(l.first().ok_or(NOT_FOUND)?).map_err(Error::from);
            let e = [first(l0)?, first(l1)?];

            let (node1, node2) = if reverse {
                (arc.second_node()?, arc.first_node()?)
            } else {
                (arc.first_node()?, arc.second_node()?)
            };
            let mut node_vertex = |n: NodeId| -> Result<Option<Vertex>> {
                // VertexFromNode: a node as far from the elements as the offset is a vertex of the result.
                if graph[n].infinite() || !((graph[n].distance - offset).abs() < CONF) {
                    return Ok(None);
                }
                if let Some((_, v)) = map_node_vertex.iter().find(|(k, _)| *k == n) {
                    return Ok(Some(v.clone()));
                }
                let pn = locus.geom_node(n)?;
                let v = builder.make_vertex(&Pnt::new(pn.x(), pn.y(), 0.), CONF);
                map_node_vertex.push((n, v.clone()));
                Ok(Some(v))
            };
            let mut vs = node_vertex(node1)?;
            let mut ve = node_vertex(node2)?;
            if self.join_type == JoinType::Intersection {
                (vs, ve) = (None, None);
            }

            let (g1, g2) = (locus.geom_elt(arc.first_element)?, locus.geom_elt(arc.second_element)?);
            let trim = TrimEdgeTool::new(bisec, g1, g2, offset)?
                .only_nearest(self.beyond_bend)
                .only_met(repaired)
                .exact(self.beyond_bend || repaired);
            let mut params = trim.intersect_with(&e[0], &e[1], s[0], s[1], &ends, self.join_type, open)?;
            let mut verts: Vec<Shape> = Vec::new();
            for p in &params {
                let p2 = bisec.value().d0(p.on_bisector)?;
                verts.push(builder.make_vertex(&Pnt::new(p2.x(), p2.y(), 0.), CONF).into_shape());
            }
            if let Some(vs) = &vs {
                trim.add_or_confuse(true, &e[0], &e[1], &mut params)?;
                if params.len() == verts.len() && !params.is_empty() {
                    verts[0] = vs.as_shape().clone();
                } else {
                    verts.insert(0, vs.as_shape().clone());
                }
            }
            if let Some(ve) = &ve {
                trim.add_or_confuse(false, &e[0], &e[1], &mut params)?;
                if params.len() == verts.len() && !params.is_empty() {
                    verts[params.len() - 1] = ve.as_shape().clone();
                } else {
                    verts.push(ve.as_shape().clone());
                }
            }

            detromp.add(s[0], Vec::new());
            detromp.add(s[1], Vec::new());
            // Between the two sides of a wall as thick as twice the offset OCCT leaves both parallels, on each other. The
            // pieces on both sides of the wall find its ends at their own bisectors.
            if vs.is_some() && ve.is_some() && trim.is_flat(&params)? {
                continue;
            }
            let counted = self.vertices_that_count(&verts, &params, bisec, vs.is_some(), ve.is_some(), &trim)?;
            // Crossings between which the bisector does not leave the parallels are one place. At an end of the bisector it
            // is no touch.
            let mut groups: Vec<Vec<usize>> = Vec::new();
            for i in 0..params.len().min(verts.len()) {
                match groups.last_mut() {
                    Some(g) if !trim.is_apart(&params[i - 1], &params[i])? => g.push(i),
                    _ => groups.push(vec![i]),
                }
            }
            for g in groups {
                if vs.is_some() && g.contains(&0) || ve.is_some() && g.contains(&(verts.len() - 1)) {
                    continue;
                }
                for i in g {
                    let (v, p) = (&verts[i], &params[i]);
                    let place = pnt(&topods::vertex(v)?)?;
                    // Crossings that were found with a wide tolerance may be apart.
                    let mut is_touch = counted.iter().filter(|x| x.is_same(v)).count() == 2;
                    for (e, u) in [(&e[0], p.on_first), (&e[1], p.on_second)] {
                        let q = pcurve(e)?.0.d0(u)?;
                        is_touch = is_touch && Pnt::new(q.x(), q.y(), 0.).distance(&place) <= 10. * CONF;
                    }
                    if is_touch {
                        touches.push(Touch { vertex: v.clone(), sides: vec![(s[0].clone(), p.on_first), (s[1].clone(), p.on_second)] });
                        break;
                    }
                }
            }
            for v in counted {
                for x in s {
                    detromp.get_mut(x).ok_or(NOT_FOUND)?.push(v.clone());
                }
            }

            if !verts.is_empty() && params.len() == verts.len() {
                for (k, edge) in e.iter().enumerate() {
                    if !on_edges.contains(edge) {
                        on_edges.add(edge, Vec::new());
                    }
                    let l = on_edges.change_seek(edge).ok_or(NOT_FOUND)?;
                    for (v, p) in verts.iter().zip(&params) {
                        l.push((v.clone(), if k == 0 { p.on_first } else { p.on_second }));
                    }
                }
            } else {
                // A whole circle may lie in its zone without meeting the border.
                for edge in &e {
                    if !on_edges.contains(edge) && graph[node1].distance > offset && graph[node2].distance > offset {
                        on_edges.add(edge, Vec::new());
                    }
                }
            }
        }

        // The border of the zone may touch a parallel where the zones of two others meet: their corner lies on it.
        for (spine, list) in detromp.keys.iter().zip(&detromp.values) {
            for v in list.iter().filter(|v| list.iter().filter(|x| x.is_same(v)).count() == 2) {
                let is_corner = detromp.values.iter().any(|l| stands_once(l, v));
                if !is_corner || touches.iter().any(|t| t.vertex.is_same(v)) {
                    continue;
                }
                let parallel = self.map.get(spine).and_then(|l| l.first());
                let place = parallel.and_then(|e| on_edges.seek(e)).and_then(|l| l.iter().find(|x| x.0.is_same(v)));
                if let Some((_, u)) = place {
                    touches.push(Touch { vertex: v.clone(), sides: vec![(spine.clone(), *u)] });
                }
            }
        }

        // The pieces of the parallels.
        let mut map_vv: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
        let mut distance = None;
        for j in 0..self.map.len() {
            let current_spine = self.map.keys[j].clone();
            let current_edge = topods::edge(self.map.values[j].first().ok_or(NOT_FOUND)?)?;
            self.map.values[j].clear();
            let Some(on_edge) = on_edges.change_seek(&current_edge) else { continue };
            if on_edge.is_empty() {
                // A whole circle.
                vertices_to_z0(&current_edge)?;
                self.map.values[j].push(current_edge.into_shape());
                continue;
            }
            let at_end = match (open, j) {
                (false, _) => None,
                (true, 0) => Some(true),
                (true, j) if j + 1 == self.map.len() => Some(false),
                _ => None,
            };
            let counted = detromp.get(&current_spine).ok_or(NOT_FOUND)?;
            let mut counted = counted.as_slice();
            let vertices;
            // With sharp corners a part may be cut off although nothing is nearer to it.
            if at_end.is_none() && (join == JoinType::Arc || self.rules == Rules::Repaired) {
                match self.whole_circle(&current_spine, &current_edge, on_edge, &mut distance)? {
                    Circle::None => {}
                    Circle::Whole => {
                        vertices_to_z0(&current_edge)?;
                        self.map.values[j].push(current_edge.into_shape());
                        continue;
                    }
                    Circle::Cut => {
                        let mut seen = MapOfShape::new();
                        vertices = on_edge.iter().map(|(v, _)| v.clone()).filter(|v| seen.add(v)).collect::<Vec<_>>();
                        counted = &vertices;
                    }
                }
            }
            self.map.values[j] =
                trim_edge(&current_edge, &current_spine, &self.spine, counted, on_edge, &mut map_vv, at_end)?;
        }

        // Vertices that fell together.
        for ind in 1..=map_vv.extent() {
            let old_v = topods::vertex(map_vv.find_key(ind))?;
            let new_v = topods::vertex(map_vv.find_from_index(ind))?;
            builder.update_vertex_tol(&new_v, pnt(&old_v)?.distance(&pnt(&new_v)?))?;
            let mut subst = Substitution::new();
            subst.substitute(&old_v, &[new_v.oriented(Orientation::Forward).into_shape()]);
            for l in &mut self.map.values {
                for x in l {
                    subst.build(x)?;
                    if subst.is_copied(x) {
                        let new = subst.copy(x)?.first().ok_or(NOT_FOUND)?;
                        *x = new.oriented(x.orientation());
                    }
                }
            }
        }

        self.make_wires()?;
        if !open {
            // Two corners that touch are one vertex already.
            for w in Explorer::find(&self.shape, ShapeEnum::Wire) {
                let mut seen = MapOfShape::new();
                let twice = ends_in_order(&w)?.into_iter().flatten().filter(|v| !seen.add(v));
                touches.extend(twice.map(|v| Touch { vertex: v.into_shape(), sides: Vec::new() }));
            }
            for t in &touches {
                self.split_at_touch(t)?;
            }
        }

        // The vertices were made in the plane z = 0.
        let mut done = MapOfShape::new();
        let mut exp = Explorer::find(&self.shape, ShapeEnum::Vertex);
        while exp.more() {
            occt_parallel::tick();
            let v = topods::vertex(exp.current())?;
            if done.add(&v) {
                let p = pnt(&v)?;
                builder.update_vertex(&v, &ref_plane.d0(p.x(), p.y())?, CONF)?;
            }
            exp.next();
        }
        build_curves3d(&self.shape, 1.0e-5, Continuity::C1, 14, 0)?;
        done.clear();
        let mut exp = Explorer::find(&self.shape, ShapeEnum::Edge);
        while exp.more() {
            occt_parallel::tick();
            let edge = topods::edge(exp.current())?;
            let (v1, v2) = vertices(&edge, false);
            let (c, loc, f, l) = bt::curve(&edge);
            let c = c.ok_or(Error::NullObject("BRep_Tool::Curve"))?.transformed(loc.transformation())?;
            const NO_VERTEX: Error = Error::NullObject("BRep_TVertex");
            let ends = [(v1, c.d0(f)?), (v2, c.d0(l)?)];
            let mut dist = [0.; 2];
            for ((v, p), d) in ends.iter().zip(&mut dist) {
                *d = p.distance(&v.tshape().and_then(|t| t.vertex_data()).ok_or(NO_VERTEX)?.pnt);
            }
            for ((v, p), d) in ends.iter().zip(dist) {
                let first_time = done.add(v);
                let mut tv = v.tshape().and_then(|t| t.vertex_data_mut()).ok_or(NO_VERTEX)?;
                if first_time {
                    tv.pnt = *p;
                } else {
                    tv.update_tolerance(1.5 * d);
                }
            }
            exp.next();
        }

        if !open {
            self.fix_holes()?;
        }
        self.is_done = true;
        Ok(())
    }

    /// The parallel of a whole circle, whose vertices do not tell where a piece starts: it may run over the start of the
    /// circle, and where two circles make up a face each vertex is found on both their bisectors. The middle of each
    /// part between two vertices tells whether the part counts. OCCT makes pieces from the first vertex on.
    fn whole_circle(
        &self,
        spine: &Shape,
        parallel: &Edge,
        on_edge: &mut Vec<(Shape, f64)>,
        distance: &mut Option<SpineDistance>,
    ) -> Result<Circle> {
        const TURN: f64 = 2. * PI;
        const TOL: f64 = 1.0e-5;
        if spine.shape_type() != ShapeEnum::Edge || !bt::is_closed(spine) {
            return Ok(Circle::None);
        }
        let (c, f, l) = pcurve(parallel)?;
        let circle = match &*c {
            Curve2d::Circle(circle) if (l - f - TURN).abs() <= P_CONF => circle.circ2d(),
            _ => return Ok(Circle::None),
        };
        let distance = match distance {
            Some(d) => d,
            None => distance.insert(SpineDistance::new(&self.work_spine)?),
        };
        let (on_spine, _, _) = curve_on_face(&topods::edge(spine)?, &self.work_spine)?;
        // The places of the vertices, and whether the part behind each one counts.
        let mut places: Vec<f64> = on_edge.iter().map(|(_, u)| *u).collect();
        places.sort_by(f64::total_cmp);
        places.dedup_by(|a, b| (*a - *b).abs() <= PAR_TOL);
        let mut counts = Vec::with_capacity(places.len());
        for (i, u) in places.iter().enumerate() {
            let next = places.get(i + 1).copied().unwrap_or(places[0] + TURN);
            let offset = self.offset.abs();
            let mut is_piece = !distance.is_nearer(&c.d0((u + next) / 2.)?, offset - TOL)?;
            // A part that lies on another parallel is none. Where a circle touches something two vertices may lie beside
            // each other: what is between them is no gap.
            if is_piece && (next - u) * circle.radius() > 4. * (TOL * circle.radius()).sqrt() {
                let mut is_free = false;
                for share in [0.5, 0.1, 0.9] {
                    let at = u + share * (next - u);
                    let p = on_spine.d0(at)?;
                    let n = Dir2d::from_vec(&Vec2d::from_points(&p, &c.d0(at)?))?;
                    is_free = is_free || distance.is_free(&p, &n, offset)?;
                }
                is_piece = is_free;
            }
            counts.push(is_piece);
        }
        if counts.iter().all(|c| *c) {
            return Ok(Circle::Whole);
        }
        // The other vertices are places where the circle only touches something.
        let n = places.len();
        let ends = |u: f64| {
            let i = places.partition_point(|p| *p < u - PAR_TOL).min(n - 1);
            counts[i] != counts[(i + n - 1) % n]
        };
        on_edge.retain(|(_, u)| ends(*u));
        if let Some(first) = places.iter().copied().find(|u| ends(*u)) {
            // The first place ends the piece that runs over the start.
            if counts[n - 1] && counts[..places.partition_point(|p| *p < first)].iter().all(|c| *c) {
                for x in on_edge.iter_mut().filter(|x| x.1 <= first + PAR_TOL) {
                    x.1 += TURN;
                }
            }
        }
        Ok(Circle::Cut)
    }

    /// Compute: without an offset the wires are copied, lifted by `alt` along Z.
    fn copy_spine(&mut self, alt: f64) -> Result<()> {
        let builder = Builder;
        let r = builder.make_compound();
        let alt = if self.spine.orientation() == Orientation::Reversed { -alt } else { alt };
        let mut t = Trsf::new();
        t.set_translation(&Vec3::new(0., 0., alt));
        let l = Location::new(&t);
        let mut exp = Explorer::find(&self.spine, ShapeEnum::Wire);
        while exp.more() {
            occt_parallel::tick();
            let new_w = exp.current().moved(&l);
            builder.add(&r, &new_w)?;
            for (old, new) in TIterator::of(exp.current()).zip(TIterator::of(&new_w)) {
                self.map.add(&old, vec![new]);
            }
            exp.next();
        }
        self.shape = r.into_shape();
        Ok(())
    }

    /// PrepareSpine: the edges are cut at the extrema of their curvature and at points of inflexion.
    fn prepare_spine(&mut self) -> Result<()> {
        let builder = Builder;
        let (s, l) = bt::surface(&self.spine);
        let work = builder.make_face_loc(s, &l, bt::tolerance_face(&self.spine));
        for wire in TIterator::of(&self.spine) {
            let nw = builder.make_wire();
            let mut edge_map = IndexedMapOfShape::new();
            map_shapes(&wire, ShapeEnum::Edge, &mut edge_map);
            let mut nb_edges = edge_map.extent();
            // Each edge, or the parts of it between corners, with the edge it comes from.
            let mut edges = Vec::new();
            for e in TIterator::of(&wire) {
                let e = topods::edge(&e)?;
                let parts = parts_between_corners(&e.oriented(Orientation::Forward))?;
                if parts.is_empty() {
                    edges.push((e.clone(), e));
                    continue;
                }
                nb_edges += parts.len() - 1;
                edges.extend(parts.into_iter().map(|part| (part.oriented(e.orientation()), e.clone())));
            }
            // A closed wire of one edge needs three parts, one of two edges three in all.
            let mut forced_cut = if nb_edges == 1 && !self.is_open_result { 2 } else { 0 };
            let mut nb_res_edges = -1;
            for (part, e) in edges {
                let (v1, v2) = edge_vertices(&e);
                bind(&mut self.map_spine, &v1, &v1);
                bind(&mut self.map_spine, &v2, &v2);
                let nb_curves =
                    part.tshape().and_then(|t| t.edge_data().map(|d| d.curves.len())).unwrap_or(0);
                if nb_edges == 2 && nb_res_edges == 0 && nb_curves > 1 {
                    forced_cut = 1;
                }
                let mut cuts = cut_edge(&part.oriented(Orientation::Forward), &self.spine, forced_cut)?;
                nb_res_edges = cuts.len() as i32;
                if cuts.is_empty() && !part.is_same(&e) {
                    cuts.push(part);
                }
                if cuts.is_empty() {
                    builder.add(&nw, &e)?;
                    bind(&mut self.map_spine, &e, &e);
                } else {
                    for ne in cuts {
                        let ne = ne.oriented(e.orientation());
                        builder.add(&nw, &ne)?;
                        bind(&mut self.map_spine, &ne, &e);
                        let (v1, v2) = edge_vertices(&ne);
                        for v in [v1, v2] {
                            if !self.map_spine.contains(&v) {
                                self.map_spine.add(&v, e.as_shape().clone());
                            }
                        }
                    }
                }
            }
            let (v1, v2) = wire_vertices(&nw);
            nw.set_closed(v1.is_same(&v2));
            builder.add(&work, &nw)?;
        }
        self.work_spine = work;
        Ok(())
    }

    /// UpdateDetromp: the vertices that end a piece of the bisector whose middle is farther from the elements than the
    /// offset. A vertex that comes twice is where the border of the zone touches the parallel.
    fn vertices_that_count(
        &self,
        verts: &[Shape],
        params: &[Crossing],
        bisec: &Bisec,
        start_on_edge: bool,
        end_on_edge: bool,
        trim: &TrimEdgeTool,
    ) -> Result<Vec<Shape>> {
        if self.join_type == JoinType::Intersection {
            return Ok(verts.to_vec());
        }
        let mut r = Vec::new();
        let bis = bisec.value();
        let (first, last) = (bis.first_parameter(), bis.last_parameter());
        let force_add =
            bis.basis_curve().is_periodic() && bis.d0(first)?.distance(&bis.d0(last)?) <= CONF;
        let mut u1 = first;
        let mut v1: Option<&Shape> = None;
        let mut ii = 0;
        if start_on_edge {
            v1 = Some(verts.first().ok_or(NOT_FOUND)?);
            ii += 1;
        }
        let outside = |u: f64| -> Result<bool> { Ok(!trim.is_inside(&bis.d0(u)?)? || force_add) };
        while ii < verts.len() && ii < params.len() {
            occt_parallel::tick();
            let u2 = params[ii].on_bisector;
            let v2 = &verts[ii];
            if outside((u2 + u1) * 0.5)? {
                r.extend(v1.cloned());
                r.push(v2.clone());
            }
            u1 = u2;
            v1 = Some(v2);
            ii += 1;
        }
        // From the last crossing to the end of the bisector.
        if !end_on_edge && (precision::is_infinite(last) || outside((last + u1) * 0.5)?) {
            r.extend(v1.cloned());
        }
        Ok(r)
    }

    /// MakeWires: chains of the pieces that have vertices in common.
    fn make_wires(&mut self) -> Result<()> {
        let mut mve: IndexedDataMapOfShapeListOfShape = IndexedDataMapOfShape::new();
        for x in self.map.values.iter().flatten() {
            let e = topods::edge(x)?;
            let (v1, v2) = vertices(&e, false);
            if (v1.is_same(&v2) && is_small_closed_edge(&e, &v1)?) || !check_small_param_on_edge(&e) {
                continue;
            }
            for v in [v1, v2] {
                if !mve.contains(&v) {
                    mve.add(&v, Vec::new());
                }
                mve.change_seek(&v).ok_or(NOT_FOUND)?.push(e.as_shape().clone());
            }
        }

        let builder = Builder;
        let mut wires: Vec<Wire> = Vec::new();
        while !mve.is_empty() {
            occt_parallel::tick();
            let nw = builder.make_wire();
            // Start at a vertex with one edge if there is one.
            let i = mve.values().iter().position(|l| l.len() == 1).unwrap_or(0) + 1;
            let vf = mve.find_key(i).clone();
            let mut cv = vf.clone();
            let l = mve.change_from_index(i);
            if l.is_empty() {
                return Err(NOT_FOUND);
            }
            let mut ce = topods::edge(&l.remove(0))?;
            if self.is_open_result && l.is_empty() {
                mve.remove_from_index(i);
            }
            let mut is_closed = false;
            let mut end = false;
            while !end {
                occt_parallel::tick();
                let (v1, v2) = vertices(&ce, false);
                cv = if !cv.is_same(&v1) { v1.into_shape() } else { v2.into_shape() };
                builder.add(&nw, &ce)?;
                let index = mve.find_index(&cv);
                if vf.is_same(&cv) || index == 0 {
                    is_closed = vf.is_same(&cv);
                    end = true;
                    let f = mve.find_index(&vf);
                    if f != 0 {
                        mve.remove_from_index(f);
                    }
                }
                if !end {
                    let l = mve.change_from_index(index);
                    if let Some(k) = l.iter().position(|x| x.is_same(&ce)) {
                        l.remove(k);
                    }
                    if !l.is_empty() {
                        ce = topods::edge(&l.remove(0))?;
                    } else if self.is_open_result {
                        end = true;
                    }
                    if l.is_empty() {
                        mve.remove_from_index(index);
                    }
                }
            }
            nw.set_closed(is_closed);
            wires.push(nw);
        }

        self.shape = if wires.len() == 1 {
            wires.remove(0).into_shape()
        } else {
            let r = builder.make_compound();
            for w in &wires {
                builder.add(&r, w)?;
            }
            r.into_shape()
        };
        Ok(())
    }

    /// Where parallels touch, nothing of the region is left between them. If they belong to one wire, it goes through the
    /// point more than once, and becomes several wires there. OCCT leaves it as it is, which is no border of a face.
    fn split_at_touch(&mut self, t: &Touch) -> Result<()> {
        // The pieces that have the point inside.
        let mut found = Vec::new();
        for (spine, u) in &t.sides {
            for (k, x) in self.map.get(spine).into_iter().flatten().enumerate() {
                let (c, f, l) = pcurve(&topods::edge(x)?)?;
                // The piece of a circle may run over its start.
                let turn = if Geom2dAdaptorCurve::with_bounds(&c, f, l)?.get_type() == CurveType::Circle { 2. * PI } else { 0. };
                if let Some(u) = [*u, *u + turn].into_iter().find(|u| *u > f + PAR_TOL && *u < l - PAR_TOL) {
                    found.push((spine, k, x.clone(), u, f, l));
                }
            }
        }
        let mut wires: Vec<Shape> = Explorer::find(&self.shape, ShapeEnum::Wire).collect();
        let Some((i, leaves)) = wires.iter().enumerate().find_map(|(i, w)| {
            let leaves = ends_in_order(w).ok().flatten()?;
            let nb_cuts = TIterator::of(w).filter(|x| found.iter().any(|c| c.2.is_same(x))).count();
            (nb_cuts + leaves.iter().filter(|v| v.is_same(&t.vertex)).count() > 1).then_some((i, leaves))
        }) else {
            return Ok(());
        };

        // Each time the wire comes to the point a new ring begins; the last one goes on in the first.
        let builder = Builder;
        let mut rings: Vec<Vec<Shape>> = vec![Vec::new()];
        for (x, leave) in TIterator::of(&wires[i]).zip(&leaves) {
            if let Some((spine, k, _, u, f, l)) = found.iter().find(|c| c.2.is_same(&x)) {
                let e = topods::edge(&x)?;
                let (v1, v2) = vertices(&e, false);
                let part = |from: &Shape, to: &Shape, f: f64, l: f64| -> Result<Shape> {
                    let new = e.empty_copied().oriented(Orientation::Forward);
                    builder.add(&new, &from.oriented(Orientation::Forward))?;
                    builder.add(&new, &to.oriented(Orientation::Reversed))?;
                    builder.range(&new, f, l, false)?;
                    Ok(new.oriented(e.orientation()).into_shape())
                };
                let parts = [part(&v1, &t.vertex, *f, *u)?, part(&t.vertex, &v2, *u, *l)?];
                let (before, behind) = if leave.is_same(&v2) { (&parts[0], &parts[1]) } else { (&parts[1], &parts[0]) };
                rings.last_mut().ok_or(NOT_FOUND)?.push(before.clone());
                rings.push(vec![behind.clone()]);
                if let Some(list) = self.map.get_mut(spine) {
                    // The parts stand at the end: the places of other pieces do not move.
                    list[*k] = parts[0].clone();
                    list.push(parts[1].clone());
                }
            } else {
                rings.last_mut().ok_or(NOT_FOUND)?.push(x);
            }
            if leave.is_same(&t.vertex) {
                rings.push(Vec::new());
            }
        }
        let mut last = rings.pop().ok_or(NOT_FOUND)?;
        let first = rings.first_mut().ok_or(NOT_FOUND)?;
        last.append(first);
        *first = last;

        let mut new = Vec::with_capacity(rings.len());
        for r in &rings {
            // Edges that do not leave the point: crossings beside each other.
            if r.iter().map(|x| is_at(x, &t.vertex)).collect::<Result<Vec<_>>>()?.into_iter().all(|x| x) {
                for list in &mut self.map.values {
                    list.retain(|x| !r.iter().any(|y| y.is_same(x)));
                }
                continue;
            }
            let w = builder.make_wire();
            for x in r {
                builder.add(&w, x)?;
            }
            w.set_closed(true);
            new.push(w.into_shape());
        }
        wires.splice(i..=i, new);
        if let [one] = wires.as_slice() {
            self.shape = one.clone();
            return Ok(());
        }
        let r = builder.make_compound();
        for w in &wires {
            builder.add(&r, w)?;
        }
        self.shape = r.into_shape();
        Ok(())
    }

    /// FixHoles: edges that a wire has twice go, and open wires whose ends are near each other are joined.
    fn fix_holes(&mut self) -> Result<()> {
        let bb = Builder;
        let (mut closed, mut unclosed, mut isolated): (Vec<Wire>, Vec<Wire>, Vec<Wire>) = Default::default();
        let mut max_tol = 0.;
        let mut exp = Explorer::find(&self.spine, ShapeEnum::Vertex);
        while exp.more() {
            occt_parallel::tick();
            let tol = bt::tolerance_vertex(&topods::vertex(exp.current())?);
            if tol > max_tol {
                max_tol = tol;
            }
            exp.next();
        }
        max_tol *= 100.;

        let mut exp = Explorer::find(&self.shape, ShapeEnum::Wire);
        while exp.more() {
            occt_parallel::tick();
            let wire = topods::wire(exp.current())?;
            let mut seen = MapOfShape::new();
            let twice: Vec<Shape> = TIterator::of(&wire).filter(|e| !seen.add(e)).collect();
            wire.set_free(true);
            for e in &twice {
                bb.remove(&wire, e)?;
            }
            if wire.closed() {
                closed.push(wire);
            } else {
                unclosed.push(wire);
            }
            exp.next();
        }

        const WRONG_WIRE: Error = Error::Failure("BRepFill_OffsetWire::FixHoles(): Wrong wire.");
        while !unclosed.is_empty() {
            occt_parallel::tick();
            let base = unclosed[0].clone();
            let (mut vf, mut vl) = wire_vertices(&base);
            if vf.is_null() || vl.is_null() {
                return Err(WRONG_WIRE);
            }
            let (pf, pl) = (pnt(&vf)?, pnt(&vl)?);
            // The nearest ends of the other wires: the distance, the index, and whether it is a first vertex.
            let mut near_f = (f64::MAX, 0, false);
            let mut near_l = (f64::MAX, 0, false);
            for (i, w) in unclosed.iter().enumerate().skip(1) {
                let (v1, v2) = wire_vertices(w);
                if v1.is_null() || v2.is_null() {
                    return Err(WRONG_WIRE);
                }
                let (p1, p2) = (pnt(&v1)?, pnt(&v2)?);
                for (p, near) in [(&pf, &mut near_f), (&pl, &mut near_l)] {
                    for (q, is_first) in [(&p1, true), (&p2, false)] {
                        let dist = p.distance(q);
                        if dist < near.0 {
                            *near = (dist, i, is_first);
                        }
                    }
                }
            }
            if near_f.0 > max_tol {
                near_f.1 = 0;
            }
            if near_l.0 > max_tol {
                near_l.1 = 0;
            }
            let mut try_to_close = true;
            if near_f.0 <= max_tol && near_l.0 <= max_tol && near_f.1 == near_l.1 && near_f.2 == near_l.2 {
                // Both ends are next to one end of another wire: the nearer one takes it.
                if near_f.0 < near_l.0 {
                    near_l = (f64::MAX, near_l.1 + 1, near_l.2);
                } else {
                    near_f = (f64::MAX, near_f.1 + 1, near_f.2);
                }
                try_to_close = false;
            }
            let has_f = near_f.0 <= max_tol;
            let has_l = near_l.0 <= max_tol && near_l.1 != near_f.1;
            if has_f {
                join_wire(&base, &mut vf, &unclosed[near_f.1], near_f.0, near_f.2, near_f.2, false)?;
            }
            if has_l {
                join_wire(&base, &mut vl, &unclosed[near_l.1], near_l.0, near_l.2, !near_l.2, true)?;
            }
            if try_to_close {
                let (mut vf, vl) = wire_vertices(&base);
                let common_tol = larger(bt::tolerance_vertex(&vf), bt::tolerance_vertex(&vl));
                let mut ve_map = IndexedDataMapOfShape::new();
                map_shapes_and_ancestors(&base, ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
                let e_last = ve_map.seek(&vl).and_then(|l| l.first()).ok_or(NOT_FOUND)?.clone();
                let dist = pnt(&vf)?.distance(&pnt(&vl)?);
                if dist <= common_tol {
                    e_last.set_free(true);
                    vf.set_orientation(vl.orientation());
                    bb.remove(&e_last, &vl)?;
                    bb.add(&e_last, &vf)?;
                    bb.update_vertex_tol(&vf, common_tol)?;
                    base.set_closed(true);
                } else if dist <= max_tol {
                    let new_edge = segment(&vf, &vl)?;
                    bb.add(&base, &new_edge)?;
                    base.set_closed(true);
                }
            }
            // The wires that were joined leave the list.
            let mut gone: Vec<usize> = Vec::new();
            if has_f {
                gone.push(near_f.1);
            }
            if has_l {
                gone.push(near_l.1);
            }
            gone.sort_unstable();
            for i in gone.into_iter().rev() {
                unclosed.remove(i);
            }
            if base.closed() {
                closed.push(base);
                unclosed.remove(0);
            } else if near_f.0 > max_tol && near_l.0 > max_tol {
                isolated.push(base);
                unclosed.remove(0);
            }
        }

        self.shape = if closed.len() + isolated.len() == 1 {
            closed.pop().or(isolated.pop()).map(Wire::into_shape).unwrap_or_default()
        } else {
            let r = bb.make_compound();
            for w in closed.iter().chain(&isolated) {
                bb.add(&r, w)?;
            }
            r.into_shape()
        };
        Ok(())
    }
}

/// Whether a piece of a parallel lies on another one, so that nothing is left on either side of it. At its ends a piece may
/// leave another one without an angle: they are apart when they have gone on by about the root of the tolerance. Of a
/// piece that is not longer nothing can be told.
fn is_flat(spine: &SpineDistance, piece: &Geom2dAdaptorCurve, offset: f64) -> Result<bool> {
    const N: i32 = 8;
    let (f, l) = (piece.first_parameter(), piece.last_parameter());
    let quarter = (l - f) / 4.;
    let length: f64 = (0..4).map(|i| f + quarter * f64::from(i)).try_fold(0., |s, u| Ok::<_, Error>(s + piece.value(u)?.distance(&piece.value(u + quarter)?)))?;
    if length < 12. * (CONF * spine.size()).sqrt() {
        return Ok(false);
    }
    let mut nb = 0;
    for i in 0..N {
        let d = piece.d1(f + (l - f) * (f64::from(i) + 0.5) / f64::from(N))?;
        nb = if spine.is_on_two(&d.p, &Dir2d::new(-d.d1.y(), d.d1.x())?, offset)? { nb + 1 } else { 0 };
        if nb == 2 {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The vertices of a parallel that stays whole, as a rule a circle, are in their places already. All others are made in
/// the plane z = 0 and go to their places at the end. OCCT moves these a second time, and the way back becomes their
/// tolerance.
fn vertices_to_z0(edge: &Edge) -> Result<()> {
    let (c, f, l) = pcurve(edge)?;
    let (v1, v2) = vertices(edge, false);
    for (v, u) in [(v1, f), (v2, l)] {
        // The parallel of a line with sharp corners has no ends.
        if !v.is_null() {
            let p = c.d0(u)?;
            Builder.update_vertex(&v, &Pnt::new(p.x(), p.y(), 0.), CONF)?;
        }
    }
    Ok(())
}

/// Whether an edge of the parallel lies in a point, before the vertices go to their places in space.
fn is_at(edge: &Shape, vertex: &Shape) -> Result<bool> {
    let p = pnt(&topods::vertex(vertex)?)?;
    let (c, f, l) = pcurve(&topods::edge(edge)?)?;
    for u in [f, (f + l) / 2., l] {
        let q = c.d0(u)?;
        if q.distance(&Pnt2d::new(p.x(), p.y())) > 10. * CONF {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The vertex in which each edge of a closed wire ends when one follows the other. None if they do not.
fn ends_in_order(wire: &Shape) -> Result<Option<Vec<Vertex>>> {
    let mut ends = Vec::new();
    for x in TIterator::of(wire) {
        ends.push(vertices(&topods::edge(&x)?, false));
    }
    let mut leaves: Vec<Vertex> = Vec::with_capacity(ends.len());
    for (k, (v1, v2)) in ends.iter().enumerate() {
        let next = &ends[(k + 1) % ends.len()];
        let shared = |v: &Vertex| v.is_same(&next.0) || v.is_same(&next.1);
        leaves.push(match leaves.last() {
            Some(from) if from.is_same(v1) => v2.clone(),
            Some(from) if from.is_same(v2) => v1.clone(),
            None if shared(v2) => v2.clone(),
            None if shared(v1) => v1.clone(),
            _ => return Ok(None),
        });
    }
    Ok(Some(leaves))
}

/// The segments that stand in for an edge.
fn segments_of(e: &Edge, deflection: f64) -> Result<Vec<Shape>> {
    let (vf, vl) = vertices(e, false);
    let (c, f, l) = bt::curve_transformed(e)?;
    let c = c.ok_or(Error::NullObject("BRep_Tool::Curve"))?;
    let points = perform_curve(&GeomAdaptorCurve::with_bounds(&c, f, l)?, deflection, f, l, CONF, 2)?;
    let mut chain = Vec::new();
    let mut fv = vf;
    if points.len() > 2 {
        for p in &points[1..points.len() - 1] {
            let lv = MakeVertex::new(p);
            chain.push(segment(&fv, &lv)?.into_shape());
            fv = lv;
        }
    }
    chain.push(segment(&fv, &vl)?.into_shape());
    Ok(chain)
}

/// Whether each vertex of a wire ends an even number of its edges. MakeWires calls a single edge closed that nothing
/// is joined to: it goes there and back.
fn is_ring(wire: &Shape) -> bool {
    let mut is_odd: IndexedDataMapOfShape<bool> = IndexedDataMapOfShape::new();
    for e in TIterator::of(wire) {
        for v in TIterator::of(&e) {
            if !is_odd.contains(&v) {
                is_odd.add(&v, false);
            }
            if let Some(x) = is_odd.change_seek(&v) {
                *x = !*x;
            }
        }
    }
    wire.closed() && !is_odd.values().iter().any(|x| *x)
}

/// `std::max`
fn larger(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// The edges of `wire` join `base` at its vertex `v`, turned round if `reverse`. `at_first`: the first vertex of the
/// wire is the one next to `v`; else its last. A gap gets an edge of its own (from `v` if `from_v`).
fn join_wire(
    base: &Wire,
    v: &mut Vertex,
    wire: &Wire,
    dist: f64,
    at_first: bool,
    reverse: bool,
    from_v: bool,
) -> Result<()> {
    let bb = Builder;
    let (v1, v2) = wire_vertices(wire);
    let the_vertex = if at_first { v1 } else { v2 };
    let mut ve_map = IndexedDataMapOfShape::new();
    map_shapes_and_ancestors(wire, ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
    let mut the_edge = ve_map.seek(&the_vertex).and_then(|l| l.first()).ok_or(NOT_FOUND)?.clone();
    for e in TIterator::of(wire) {
        let e = if reverse { e.reversed() } else { e };
        if !e.is_same(&the_edge) {
            bb.add(base, &e)?;
        }
    }
    let common_tol = larger(bt::tolerance_vertex(v), bt::tolerance_vertex(&the_vertex));
    if dist <= common_tol {
        the_edge.set_free(true);
        v.set_orientation(the_vertex.orientation());
        bb.remove(&the_edge, &the_vertex)?;
        bb.add(&the_edge, v)?;
        bb.update_vertex_tol(v, common_tol)?;
        if reverse {
            the_edge.reverse();
        }
        bb.add(base, &the_edge)?;
    } else {
        if reverse {
            the_edge.reverse();
        }
        bb.add(base, &the_edge)?;
        let new_edge = if from_v { segment(v, &the_vertex)? } else { segment(&the_vertex, v)? };
        bb.add(base, &new_edge)?;
    }
    Ok(())
}

/// CutEdge: the parts of an edge between the extrema of its curvature and its points of inflexion; none when it stays
/// whole. `force_cut` 1: at least two parts, 2: at least three.
fn cut_edge(e: &Edge, f: &Face, force_cut: i32) -> Result<Vec<Edge>> {
    let ((first, last), ct2d) = trimmed_on_face(e, f)?;
    if matches!(&**ct2d.basis_curve(), Curve2d::Circle(_)) && (first - last).abs() >= PI {
        return Ok(Vec::new());
    }
    let ct: HCurve2d = Arc::new(ct2d.clone().into());
    let mut curves = cut_curve(&ct)?;
    match force_cut {
        1 if curves.is_empty() => curves = cut_equally(&ct2d, 2)?,
        2 if curves.is_empty() => curves = cut_equally(&ct2d, 3)?,
        2 if curves.len() == 2 => {
            let (a, b) = (&curves[0], &curves[1]);
            curves = if a.last_parameter() > (last + first) / 2. {
                let mut r = cut_equally(a, 2)?;
                r.push(b.clone());
                r
            } else {
                let mut r = vec![a.clone()];
                r.extend(cut_equally(b, 2)?);
                r
            };
        }
        _ => {}
    }
    edges_of_cuts(e, &curves)
}

/// The pcurve of an edge in the range of its 3D curve, and this range.
fn trimmed_on_face(e: &Edge, f: &Face) -> Result<((f64, f64), TrimmedCurve2d)> {
    let (c2d, _, _) = curve_on_face(e, f)?;
    let (_, first, last) = bt::curve_transformed(e)?;
    Ok(((first, last), TrimmedCurve2d::with_defaults(c2d, first, last)?))
}

/// An edge for each part of the curve of an edge, with new vertices between them.
fn edges_of_cuts(e: &Edge, curves: &[TrimmedCurve2d]) -> Result<Vec<Edge>> {
    let ranges: Vec<_> = curves.iter().map(|c| (c.first_parameter(), c.last_parameter())).collect();
    edges_of_ranges(e, &ranges, |_, _| Ok(e.empty_copied()))
}

/// The same for the ranges of the curve; `new` makes the edges without their vertices.
fn edges_of_ranges(e: &Edge, ranges: &[(f64, f64)], new: impl Fn(f64, f64) -> Result<Edge>) -> Result<Vec<Edge>> {
    let builder = Builder;
    let tol = bt::tolerance_edge(e);
    let (v1, v2) = vertices(e, false);
    let (c, _, _) = bt::curve_transformed(e)?;
    let nb = ranges.len();
    let mut cuts = Vec::with_capacity(nb);
    let mut vf = v1;
    for (k, &(f, l)) in ranges.iter().enumerate() {
        let vl = if k + 1 == nb {
            v2.clone()
        } else {
            let c = c.as_ref().ok_or(Error::NullObject("BRep_Tool::Curve"))?;
            let v = MakeVertex::new(&c.d0(l)?);
            builder.update_vertex_tol(&v, tol)?;
            v
        };
        let ne = new(f, l)?.oriented(Orientation::Forward);
        builder.add(&ne, &vf.oriented(Orientation::Forward))?;
        builder.add(&ne, &vl.oriented(Orientation::Reversed))?;
        builder.range(&ne, f, l, false)?;
        cuts.push(ne.oriented(e.orientation()));
        vf = vl;
    }
    Ok(cuts)
}

/// An edge on a B-spline with corners as edges between them, each with a curve of its own; none when there is no corner.
/// OCCT leaves the corners in, and Geom2d_OffsetCurve refuses such a curve.
fn parts_between_corners(e: &Edge) -> Result<Vec<Edge>> {
    let (Some(c), loc, first, last) = bt::curve(e) else { return Ok(Vec::new()) };
    let mut basis = &c;
    while let Curve::Trimmed(t) = &**basis {
        occt_parallel::tick();
        basis = t.basis_curve();
    }
    let Curve::BSpline(spline) = &**basis else { return Ok(Vec::new()) };
    let mut ranges = Vec::new();
    let mut from = first;
    for w in GeomAdaptorCurve::with_bounds(&c, first, last)?.intervals(Continuity::C1)?.windows(3) {
        let beside = 1.0e-6 * (w[1] - w[0]).min(w[2] - w[1]);
        if !spline.is_g1(w[1] - beside, w[1] + beside, precision::angular())? {
            ranges.push((from, w[1]));
            from = w[1];
        }
    }
    if ranges.is_empty() {
        return Ok(Vec::new());
    }
    ranges.push((from, last));
    edges_of_ranges(e, &ranges, |f, l| {
        let mut part = spline.clone();
        part.segment(f, l, P_CONF)?;
        Ok(Builder.make_edge_loc(Some(Arc::new(part.into())), &loc, bt::tolerance_edge(e)))
    })
}

/// CutCurve: the curve in parts of equal length of the parameter.
fn cut_equally(c: &TrimmedCurve2d, nb_parts: i32) -> Result<Vec<TrimmedCurve2d>> {
    const P_TOL: f64 = P_CONF * 10.;
    const TOL: f64 = CONF * 10.;
    let handle: HCurve2d = Arc::new(c.clone().into());
    let mut curves = Vec::new();
    let mut uf = c.first_parameter();
    let ul = c.last_parameter();
    let mut pf = c.d0(uf)?;
    let pl = c.d0(ul)?;
    let step = (ul - uf) / nb_parts as f64;
    for i in 1..nb_parts {
        // OCCT counts the steps from the last cut, not from the start.
        let uc = uf + i as f64 * step;
        let pc = c.d0(uc)?;
        if uc - uf > P_TOL && pc.distance(&pf) > TOL {
            if ul - uc < P_TOL || pl.distance(&pc) < TOL {
                continue;
            }
            curves.push(TrimmedCurve2d::with_defaults(handle.clone(), uf, uc)?);
            uf = uc;
            pf = pc;
        }
    }
    if curves.is_empty() {
        curves.push(c.clone());
    } else {
        curves.push(TrimmedCurve2d::with_defaults(handle, uf, ul)?);
    }
    Ok(curves)
}

/// MakeCircle: the circle about a vertex, from the end of the edge before it.
fn make_circle(
    e: &Edge,
    v: &Shape,
    f: &Face,
    offset: f64,
    map: &mut OrientedMap<Vec<Shape>>,
    ref_plane: &HSurface,
) -> Result<()> {
    let (gc, first, last) = curve_on_face(e, f)?;
    let (p, dx) = if e.orientation() == Orientation::Forward {
        let d = gc.d1(last)?;
        (d.p, d.d1.reversed())
    } else {
        let d = gc.d1(first)?;
        (d.p, d.d1)
    };
    let axis = Ax2d::new(p, Dir2d::from_vec(&dx)?);
    let circ = Circle2d::new(&axis, offset.abs(), offset < 0.)?;
    let oe = MakeEdge::pcurve(&Arc::new(circ.into()), ref_plane)?.edge()?.clone();
    map.add(v, vec![oe.into_shape()]);
    Ok(())
}

/// MakeOffset: the parallel of an edge, longer than the edge where it may have to reach its neighbours. A circle that
/// would shrink to nothing has none.
#[allow(clippy::too_many_arguments)]
fn make_offset(
    e: &Edge,
    face: &Face,
    offset: f64,
    map: &mut OrientedMap<Vec<Shape>>,
    ref_plane: &HSurface,
    is_open_result: bool,
    join_type: JoinType,
    ends: &Ends,
) -> Result<()> {
    let mut an_offset = offset;
    if e.orientation() == Orientation::Forward {
        an_offset *= -1.;
    }
    let (g2d, mut f, mut l) = curve_on_face(e, face)?;
    let (extend_first, extend_last) = extends(e, ends, is_open_result);
    let ac = Geom2dAdaptorCurve::with_bounds(&g2d, f, l)?;
    let g2d_oc: Curve2d = match ac.get_type() {
        CurveType::Circle => {
            let c1 = ac.circle()?;
            let (xd, yd) = (*c1.axis().x_direction(), *c1.axis().y_direction());
            let crossed = xd.x() * yd.y() - xd.y() * yd.x();
            let signe = if crossed > 0. { -1. } else { 1. };
            if !(an_offset * signe < c1.radius() - CONF) {
                return Ok(());
            }
            let cc = Circle2d::from_circ2d(&offset_circle(&c1, an_offset)?);
            let delta = 2. * PI - l + f;
            if join_type == JoinType::Arc {
                if extend_first {
                    f -= 0.2 * delta;
                }
                if extend_last {
                    l += 0.2 * delta;
                }
            } else if extend_first && extend_last {
                f = l + delta / 2.;
                l = f + 2. * PI;
            } else if extend_first {
                f = l;
                l = f + 2. * PI;
            } else if extend_last {
                l = f + 2. * PI;
            }
            TrimmedCurve2d::with_defaults(Curve2d::Circle(cc), f, l)?.into()
        }
        CurveType::Line => {
            let cc = Line2d::from_lin2d(&offset_line(&ac.line()?, an_offset)?);
            let delta = l - f;
            if extend_first {
                f = if join_type == JoinType::Arc { f - delta } else { -precision::infinite() };
            }
            if extend_last {
                l = if join_type == JoinType::Arc { l + delta } else { precision::infinite() };
            }
            TrimmedCurve2d::with_defaults(Curve2d::Line(cc), f, l)?.into()
        }
        _ => {
            let t = TrimmedCurve2d::with_defaults(g2d, f, l)?;
            OffsetCurve2d::new(Arc::new(t.into()), an_offset, false)?.into()
        }
    };
    let oe = MakeEdge::pcurve(&Arc::new(g2d_oc), ref_plane)?.edge()?.oriented(e.orientation());
    map.add(e, vec![oe.into_shape()]);
    Ok(())
}

/// StoreInMap: `v1` is replaced by `v2`, or by what `v2` was replaced by.
fn store_in_map(v1: &Shape, v2: &Shape, map_vv: &mut IndexedDataMapOfShape<Shape>) {
    let new_v = map_vv.seek(v2).unwrap_or(v2).clone();
    if let Some(x) = map_vv.change_seek(v1) {
        *x = new_v.clone();
    }
    for i in 1..=map_vv.extent() {
        if map_vv.find_from_index(i).is_same(v1) {
            *map_vv.change_from_index(i) = new_v.clone();
        }
    }
    map_vv.add(v1, new_v);
}

/// Two parameters on a parallel are one.
const PAR_TOL: f64 = 2.0 * P_CONF;

/// DoubleOrNotInside, the other way round.
fn stands_once(list: &[Shape], v: &Shape) -> bool {
    list.iter().filter(|x| x.is_same(v)).count() == 1
}

/// TrimEdge: the pieces of a parallel between every two of its vertices. `at_end`: it is the first (true) or last
/// parallel of an open result and has one vertex only.
fn trim_edge(
    e: &Edge,
    pro_e: &Shape,
    all_spine: &Face,
    detromp: &[Shape],
    on_edge: &mut Vec<(Shape, f64)>,
    map_vv: &mut IndexedDataMapOfShape<Shape>,
    at_end: Option<bool>,
) -> Result<Vec<Shape>> {
    let builder = Builder;
    on_edge.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));
    if !bt::degenerated(e) {
        // A vertex counts if it stands once in the list.
        on_edge.retain(|(v, _)| stands_once(detromp, v));
        // Of two vertices at one place one stays.
        let mut k = 0;
        while k + 1 < on_edge.len() {
            occt_parallel::tick();
            if on_edge[k].0.is_same(&on_edge[k + 1].0) || (on_edge[k].1 - on_edge[k + 1].1).abs() <= PAR_TOL {
                if k + 2 == on_edge.len() {
                    store_in_map(&on_edge[k].0, &on_edge[k + 1].0, map_vv);
                    on_edge.remove(k);
                } else {
                    store_in_map(&on_edge[k + 1].0, &on_edge[k].0, map_vv);
                    on_edge.remove(k + 1);
                }
            } else {
                k += 1;
            }
        }
    }

    let reversed = e.orientation() == Orientation::Reversed;
    let mut s = Vec::new();
    let Some(is_first) = at_end else {
        for pair in on_edge.chunks_exact(2) {
            let new_edge = e.empty_copied();
            let (o1, o2) = if reversed {
                (Orientation::Reversed, Orientation::Forward)
            } else {
                (Orientation::Forward, Orientation::Reversed)
            };
            builder.add(&new_edge, &pair[0].0.oriented(o1))?;
            builder.add(&new_edge, &pair[1].0.oriented(o2))?;
            builder.range(&new_edge, pair[0].1, pair[1].1, false)?;
            s.push(new_edge.into_shape());
        }
        return Ok(s);
    };

    // An end of an open result: from the vertex to the end of the parallel.
    let new_edge = e.empty_copied();
    let (mut v1, mut v2) = vertices(e, false);
    let (curve, mut fpar, mut lpar) = pcurve(e)?;
    let inner = is_inner_edge(pro_e, all_spine)?;
    let end_vertex = |u: f64| -> Result<Vertex> {
        let p = curve.d0(u)?;
        Ok(MakeVertex::new(&Pnt::new(p.x(), p.y(), 0.)))
    };
    let (v, par) = on_edge.first().ok_or(NOT_FOUND)?;
    // The free end is at the first parameter for the first edge, unless the edge is reversed.
    if is_first != reversed {
        if let Some((tr1, _)) = inner {
            fpar = tr1;
            v1 = end_vertex(fpar)?;
        }
        let (o1, o) = if is_first {
            (Orientation::Forward, Orientation::Reversed)
        } else {
            (Orientation::Reversed, Orientation::Forward)
        };
        builder.add(&new_edge, &v1.oriented(o1))?;
        builder.add(&new_edge, &v.oriented(o))?;
        builder.range(&new_edge, fpar, *par, false)?;
    } else {
        if let Some((_, tr2)) = inner {
            lpar = tr2;
            v2 = end_vertex(lpar)?;
        }
        let (o, o2) = if is_first {
            (Orientation::Reversed, Orientation::Forward)
        } else {
            (Orientation::Forward, Orientation::Reversed)
        };
        builder.add(&new_edge, &v.oriented(o))?;
        builder.add(&new_edge, &v2.oriented(o2))?;
        builder.range(&new_edge, *par, lpar, false)?;
    }
    s.push(new_edge.into_shape());
    Ok(s)
}

/// IsInnerEdge: the range of an edge of the spine that is not at one of its ends.
fn is_inner_edge(pro_e: &Shape, all_spine: &Face) -> Result<Option<(f64, f64)>> {
    if pro_e.shape_type() != ShapeEnum::Edge {
        return Ok(None);
    }
    let mut ve_map = IndexedDataMapOfShape::new();
    map_shapes_and_ancestors(all_spine, ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
    if ve_map.values().iter().any(|le| le.len() == 1 && pro_e.is_same(&le[0])) {
        return Ok(None);
    }
    Ok(Some(bt::range(&topods::edge(pro_e)?)))
}

/// The first curve of an edge with its range.
fn first_curve(e: &Edge) -> Option<(Option<HCurve2d>, f64, f64)> {
    let data = e.tshape()?.edge_data()?;
    let c = data.curves.first()?;
    let (f, l) = c.range();
    Some((c.pcurve().cloned(), f, l))
}

/// IsSmallClosedEdge: the edge does not leave its vertex.
fn is_small_closed_edge(e: &Edge, v: &Vertex) -> Result<bool> {
    let pv = pnt(v)?;
    let pv2d = Pnt2d::new(pv.x(), pv.y());
    let (c, f, l) = first_curve(e).ok_or(Error::NullObject("BRep_CurveRepresentation"))?;
    let c = c.ok_or(Error::NullObject("BRep_CurveRepresentation::PCurve"))?;
    let tol = bt::tolerance_vertex(v) * 1.5;
    for u in [f, l, (f + l) * 0.5] {
        if c.d0(u)?.distance(&pv2d) > tol {
            return Ok(false);
        }
    }
    Ok(true)
}

/// CheckSmallParamOnEdge: false for an edge without a range.
fn check_small_param_on_edge(e: &Edge) -> bool {
    first_curve(e).is_none_or(|(_, f, l)| !((l - f).abs() < P_CONF))
}

/// CheckBadEdges: the edges whose curvature at an end leaves no room for the offset, or that have no tangent there.
fn check_bad_edges(spine: &Face, offset: f64, locus: &BisectingLocus, link: &LinkTopoBilo) -> Result<Vec<Shape>> {
    let f = spine.oriented(Orientation::Forward);
    let lim_curv = 1. / offset;
    let mut bad: Vec<Shape> = Vec::new();
    let mut map = MapOfShape::new();
    for ic in 1..=locus.number_of_contours() {
        for ie in 1..=locus.number_of_elts(ic)? {
            let se = link.generating_shape(locus.basic_elt(ic, ie)?)?;
            if se.shape_type() != ShapeEnum::Edge || map.contains(se) {
                continue;
            }
            let e = topods::edge(se)?;
            let (g2d, first, last) = curve_on_face(&e, &f)?;
            let ac = Geom2dAdaptorCurve::with_bounds(&g2d, first, last)?;
            if matches!(ac.get_type(), CurveType::Line | CurveType::Circle) {
                continue;
            }
            let forward = e.orientation() == Orientation::Forward;
            let is_bad = |u: f64| -> Result<bool> {
                let mut props = CLProps2d::new(&g2d, u, 2, CONF)?;
                if !props.is_tangent_defined()? {
                    return Ok(true);
                }
                let crv = props.curvature()?;
                if crv >= CONF {
                    let t = props.tangent()?;
                    let mut n = Dir2d::new(t.y(), -t.x())?;
                    if forward {
                        n.reverse();
                    }
                    let dir = Vec2d::from_points(&props.value(), &props.centre_of_curvature()?);
                    return Ok(n.dot(&Dir2d::from_vec(&dir)?) > 0. && lim_curv <= crv + CONF);
                }
                Ok(false)
            };
            // OCCT looks at the ends only, because the edges are cut at the extrema of their curvature. The cuts miss
            // an extremum at a knot, where the curvature has a corner.
            let mut is_any = is_bad(first)? || is_bad(last)?;
            for w in ac.intervals(Continuity::C3)?.windows(2) {
                const N: i32 = 8;
                for i in 0..N {
                    is_any = is_any || is_bad(w[0] + (w[1] - w[0]) * f64::from(i) / f64::from(N))?;
                }
            }
            if is_any {
                bad.push(se.clone());
                map.add(se);
            }
        }
    }
    Ok(bad)
}

/// The whole circles of a face, each with the parts it can be cut into.
fn whole_circles(spine: &Face) -> Result<Vec<(Shape, Vec<Shape>)>> {
    let mut r = Vec::new();
    for x in Explorer::find(spine, ShapeEnum::Edge) {
        if bt::is_closed(&x) {
            let e = topods::edge(&x.oriented(Orientation::Forward))?;
            let (_, ct2d) = trimmed_on_face(&e, spine)?;
            if matches!(&**ct2d.basis_curve(), Curve2d::Circle(_)) {
                let parts = edges_of_cuts(&e, &cut_equally(&ct2d, 3)?)?;
                r.push((x, parts.into_iter().map(Edge::into_shape).collect()));
            }
        }
    }
    Ok(r)
}

/// PerformCurve: points on a curve that keep to a deflection.
fn perform_curve(
    c: &GeomAdaptorCurve,
    deflection: f64,
    u1: f64,
    u2: f64,
    epsilon: f64,
    nb_min: i32,
) -> Result<Vec<Pnt>> {
    let (uu1, uu2) = (if u2 < u1 { u2 } else { u1 }, if u1 < u2 { u2 } else { u1 });
    let deb = c.d1(uu1)?;
    let fin = c.d1(uu2)?;
    let mut points = vec![deb.p];
    let delta = uu2 - uu1;
    let dist = deb.p.distance(&fin.p);
    if delta / dist > 5.0e-14 {
        let start = Station { u: uu1, p: deb.p, v: deb.d1 };
        let end = Station { u: uu2, p: fin.p, v: fin.d1 };
        quasi_fleche(c, deflection * deflection, start, end, nb_min, epsilon * epsilon, &mut points, 0)?;
    }
    Ok(points)
}

/// A point of a curve with its derivative.
#[derive(Clone, Copy)]
struct Station {
    u: f64,
    p: Pnt,
    v: Vec3,
}

/// QuasiFleche
#[allow(clippy::too_many_arguments)]
fn quasi_fleche(
    c: &GeomAdaptorCurve,
    deflection2: f64,
    deb: Station,
    fin: Station,
    nb_min: i32,
    eps: f64,
    points: &mut Vec<Pnt>,
    depth: i32,
) -> Result<()> {
    // Halving the range so often leaves nothing of it.
    if depth > 1000 {
        return Err(Error::Failure("BRepFill_OffsetWire: QuasiFleche"));
    }
    let pts_length = points.len();
    let mut u_delta = fin.u - deb.u;
    let mut delta = fin;
    if nb_min > 2 {
        u_delta /= (nb_min - 1) as f64;
        let d = c.d1(deb.u + u_delta)?;
        delta = Station { u: deb.u + u_delta, p: d.p, v: d.d1 };
    }
    let norme = Vec3::from_points(&deb.p, &delta.p).square_magnitude();
    let mut fleche = 0.;
    let mut fleche_ok = false;
    if norme > eps {
        let n1 = deb.v.square_magnitude();
        let n2 = delta.v.square_magnitude();
        if n1 > eps && n2 > eps {
            let d: XYZ = deb.v.normalized()?.xyz() - delta.v.normalized()?.xyz();
            let norme_diff = d.square_modulus();
            if norme_diff > eps {
                fleche = norme_diff * norme / 64.;
                fleche_ok = true;
            }
        }
    }
    if !fleche_ok {
        let mid = Pnt::from_xyz((deb.p.xyz() + delta.p.xyz()).divided(2.));
        fleche = mid.square_distance(&c.value(deb.u + u_delta / 2.)?);
    }
    delta.u = deb.u + u_delta;
    if fleche < deflection2 {
        points.push(delta.p);
    } else {
        quasi_fleche(c, deflection2, deb, delta, 3, eps, points, depth + 1)?;
    }
    if nb_min > 2 {
        let rest = nb_min - (points.len() - pts_length) as i32;
        quasi_fleche(c, deflection2, delta, fin, rest, eps, points, depth + 1)?;
    }
    Ok(())
}
