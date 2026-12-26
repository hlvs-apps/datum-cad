// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_AdvancedEvolved: a profile swept round a flat wire with round corners, closed with lids and made a solid,
//! however the sweep cuts itself.

use std::sync::Arc;

use occt_bnd::{brep_bnd_lib, BndBox};
use occt_bop::bopalgo::{edges_to_wires, wires_to_faces, BuilderFace, MakerVolume};
use occt_bop::Builder as BopBuilder;
use occt_bopds::PaveFiller;
use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder::brep_lib::set_tolerance;
use occt_brepbuilder::make_face::MakeFace;
use occt_brepbuilder2::find_surface::{make_face_wire, FindSurface};
use occt_brepextrema::{DistShapeShape, SupportType};
use occt_classify::brep_class::FaceClassifier;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{GeomCurve, GeomSurface, HSurface, Plane, Surface, SurfaceType};
use occt_gp::{precision, Dir, Dir2d, Pln, Pnt, Pnt2d, Vec3};
use occt_shapeupgrade::UnifySameDomain;
use occt_topo::brep::tool;
use occt_topo::top_exp::{map_shapes, map_shapes_all, map_shapes_and_ancestors, map_shapes_and_unique_ancestors, vertices};
use occt_topo::top_tools::{IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape};
use occt_topo::{topods, Builder, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, State, Vertex, Wire};

use crate::enums::TransitionStyle;
use crate::helpers::{children, point, vertex_tolerance};
use crate::pipe_shell::PipeShell;
use crate::{Error, Result};

const LINEAR_TOLERANCE: f64 = 1.0e-4;
const ANGULAR_TOLERANCE: f64 = 1.0e-2;

/// How far the construction came (BRepFill_AdvancedEvolved_*).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AdvancedEvolvedStatus {
    #[default]
    Empty,
    NotPlanarSpine,
    SweepError,
    NoLids,
    NotSolid,
    NotVolume,
    Ok,
}

/// BRepFill_AdvancedEvolved
#[derive(Clone)]
pub struct AdvancedEvolved {
    status: AdvancedEvolvedStatus,
    spine: Wire,
    profile: Wire,
    pipe_shell: Shape,
    /// The lids; each of the two may be several faces.
    top_bottom: Shape,
    result: Shape,
    fuzzy_value: f64,
    is_parallel: bool,
}

impl Default for AdvancedEvolved {
    fn default() -> Self {
        Self::new()
    }
}

fn plane_of(f: &Face) -> Option<Plane> {
    match tool::surface_transformed(f).ok().flatten().as_deref() {
        Some(Surface::Plane(p)) => Some(*p),
        _ => None,
    }
}

/// The derivative of the edge at one of its vertices.
fn at_vertex(v: &Vertex, e: &Edge) -> Result<f64> {
    Ok(tool::parameter(v, e)?)
}

/// The first and the last edge at a vertex of a wire.
fn edges_at(w: &Wire, v: &Shape) -> Result<(Edge, Edge)> {
    let mut m = IndexedDataMapOfShapeListOfShape::new();
    map_shapes_and_ancestors(w, ShapeEnum::Vertex, ShapeEnum::Edge, &mut m);
    let missing = Error::NoSuchObject("NCollection_IndexedDataMap::FindFromKey");
    let l = m.seek(v).ok_or(missing.clone())?;
    let (Some(a), Some(b)) = (l.first(), l.last()) else {
        return Err(missing);
    };
    Ok((topods::edge(a)?, topods::edge(b)?))
}

/// The tangents at a vertex of its two edges. As in OCCT the second one is that of the first edge too, at the parameter
/// that the vertex has on the second.
fn tangents_at(v: &Vertex, e1: &Edge, e2: &Edge) -> Result<(Vec3, Vec3)> {
    let c = BRepAdaptorCurve::new(e1)?;
    Ok((c.d1(at_vertex(v, e1)?)?.d1, c.d1(at_vertex(v, e2)?)?.d1))
}

fn boolean(args: Vec<Shape>, fuzzy: f64, parallel: bool) -> Option<Shape> {
    let mut pf = PaveFiller::as_occt();
    pf.set_arguments(args.clone());
    pf.set_run_parallel(parallel);
    pf.set_fuzzy_value(fuzzy);
    pf.perform();
    if pf.has_errors() {
        return None;
    }
    let mut b = BopBuilder::as_occt();
    b.set_arguments(args);
    b.set_run_parallel(parallel);
    b.perform_with_filler(pf);
    (!b.has_errors()).then(|| b.shape().clone())
}

impl AdvancedEvolved {
    pub fn new() -> Self {
        AdvancedEvolved {
            status: AdvancedEvolvedStatus::Empty,
            spine: Wire::default(),
            profile: Wire::default(),
            pipe_shell: Shape::default(),
            top_bottom: Shape::default(),
            result: Shape::default(),
            fuzzy_value: 0.,
            is_parallel: true,
        }
    }

    pub fn set_parallel_mode(&mut self, parallel: bool) {
        self.is_parallel = parallel;
    }

    pub fn is_done(&self) -> bool {
        self.status == AdvancedEvolvedStatus::Ok
    }

    pub fn status(&self) -> AdvancedEvolvedStatus {
        self.status
    }

    pub fn shape(&self) -> &Shape {
        &self.result
    }

    /// Perform(Spine, Profile, Tolerance, SolidReq): the profile lies where it is swept from. Without `solid` the
    /// faces of the solid but its lids are the result.
    pub fn perform(&mut self, spine: &Wire, profile: &Wire, tolerance: f64, solid: bool) -> Result<()> {
        self.status = AdvancedEvolvedStatus::Empty;
        if self.fuzzy_value < precision::confusion() {
            self.fuzzy_value = tolerance;
        }
        self.get_spine_and_profile(spine, profile)?;
        self.pipe_shell = Shape::default();
        self.top_bottom = Shape::default();
        self.result = Shape::default();
        self.perform_sweep()?;
        self.get_lids()?;
        if self.status != AdvancedEvolvedStatus::NotSolid {
            return Ok(());
        }
        self.result = self.pipe_shell.clone();
        self.build_solid()?;
        if self.status != AdvancedEvolvedStatus::Ok || solid {
            return Ok(());
        }
        let mut lids = IndexedMapOfShape::new();
        map_shapes(&self.top_bottom, ShapeEnum::Face, &mut lids);
        let mut faces = Explorer::find(&self.result, ShapeEnum::Face).peekable();
        if faces.peek().is_some() {
            let shell = Builder.make_shell();
            for f in faces {
                if !is_lid(&topods::face(&f)?, &lids)? {
                    Builder.add(&shell, &f)?;
                }
            }
            self.result = shell.into_shape();
        }
        Ok(())
    }

    /// GetSpineAndProfile: turns the profile so that the faces of the sweep look outwards.
    fn get_spine_and_profile(&mut self, spine: &Wire, profile: &Wire) -> Result<()> {
        self.spine = spine.clone();
        self.profile = profile.clone();
        // The normal of the profile, from two of its edges.
        let mut normal = Vec3::default();
        let mut origin = Pnt::default();
        let mut m = IndexedDataMapOfShapeListOfShape::new();
        map_shapes_and_ancestors(profile, ShapeEnum::Vertex, ShapeEnum::Edge, &mut m);
        for i in 1..=m.extent() {
            let l = m.find_from_index(i);
            if l.len() < 2 {
                continue;
            }
            let v = topods::vertex(m.find_key(i))?;
            let (t1, t2) = tangents_at(&v, &topods::edge(&l[0])?, &topods::edge(&l[l.len() - 1])?)?;
            normal = t1.crossed(&t2);
            if normal.square_magnitude() > precision::square_confusion() {
                origin = point(&v)?;
                break;
            }
        }
        let second = if normal.square_magnitude() > precision::square_confusion() {
            let plane: HSurface = Arc::new(Surface::Plane(Plane::from_pln(&Pln::from_pnt_dir(origin, Dir::from_vec(normal)?))));
            let mf = MakeFace::surface_wire(&plane, profile, true)?;
            if !mf.is_done() {
                return Ok(());
            }
            mf.face_result()?.as_shape().clone()
        } else {
            profile.as_shape().clone()
        };
        let extrema = DistShapeShape::new(spine, &second, ExtFlag::MinMax, ExtAlgo::Grad, 1)?;
        if !extrema.is_done() || extrema.nb_solution() < 1 {
            return Ok(());
        }
        // Every solution has the same distance, so the last one is taken.
        let n = extrema.nb_solution();
        let on_second = if extrema.value()? < precision::confusion() { SupportType::IsInFace } else { extrema.support_type_shape2(n)? };
        let against = if on_second == SupportType::IsInFace {
            if extrema.support_type_shape1(n)? == SupportType::IsVertex {
                let v = topods::vertex(&extrema.support_on_shape1(n)?)?;
                let (e1, e2) = edges_at(spine, &v)?;
                let (t1, t2) = tangents_at(&v, &e1, &e2)?;
                // The tangent that is nearer to the normal decides.
                let sine = |t: &Vec3| t.cross_square_magnitude(&normal) / t.square_magnitude().max(1. / precision::infinite());
                (if sine(&t1) < sine(&t2) { t1 } else { t2 }).dot(&normal) > 0.
            } else {
                let c = BRepAdaptorCurve::new(&topods::edge(&extrema.support_on_shape1(n)?)?)?;
                c.d1(extrema.par_on_edge_s1(n)?)?.d1.dot(&normal) > 0.
            }
        } else {
            let (_, Some(face)) = make_face_wire(spine, true)? else {
                return Ok(());
            };
            let up = Vec3::from_dir(plane_of(&face).ok_or(Error::NullObject("BRepFill_AdvancedEvolved: not a plane"))?.position().direction());
            let tangent = if extrema.support_type_shape2(n)? == SupportType::IsVertex {
                let v = topods::vertex(&extrema.support_on_shape2(n)?)?;
                let (e1, e2) = edges_at(profile, &v)?;
                let (t1, t2) = tangents_at(&v, &e1, &e2)?;
                // The steeper one.
                let square = |t: &Vec3| if t.square_magnitude() < precision::square_confusion() { f64::MAX } else { t.square_magnitude() };
                let (d1, d2) = (t1.dot(&up), t2.dot(&up));
                if d1 * d1 * square(&t2) > d2 * d2 * square(&t1) {
                    t1
                } else {
                    t2
                }
            } else {
                let c = BRepAdaptorCurve::new(&topods::edge(&extrema.support_on_shape2(n)?)?)?;
                c.d1(extrema.par_on_edge_s2(n)?)?.d1
            };
            let mut class = FaceClassifier::new();
            class.perform_3d(&face, &extrema.point_on_shape2(n)?, precision::confusion(), false, 0.1)?;
            if class.state() != State::Out {
                up.dot(&tangent) < 0.
            } else {
                up.dot(&tangent) > 0.
            }
        };
        if against {
            self.profile.reverse();
        }
        Ok(())
    }

    fn perform_sweep(&mut self) -> Result<()> {
        self.status = AdvancedEvolvedStatus::SweepError;
        let mut pipe = PipeShell::new(&self.spine);
        pipe.set_tolerance(LINEAR_TOLERANCE, LINEAR_TOLERANCE, ANGULAR_TOLERANCE);
        pipe.set_transition(TransitionStyle::Round, 1.0e-2, 6.);
        pipe.add(&self.profile, false, false)?;
        if pipe.build()? {
            self.status = AdvancedEvolvedStatus::NoLids;
            self.pipe_shell = pipe.shape().clone();
        }
        Ok(())
    }

    /// GetLids: flat faces in the free edges of the sweep that run along the plane of the spine.
    fn get_lids(&mut self) -> Result<()> {
        if self.pipe_shell.is_null() {
            return Ok(());
        }
        if tool::is_closed(&self.profile) {
            self.status = AdvancedEvolvedStatus::NotSolid;
            return Ok(());
        }
        self.status = AdvancedEvolvedStatus::NotPlanarSpine;
        let fs = FindSurface::new(&self.spine, -1., true, false)?;
        let Some(Surface::Plane(plane)) = fs.surface().map(|s| &**s) else {
            return Ok(());
        };
        let tol = fs.tolerance().max(fs.tolerance_reached()) + self.fuzzy_value;
        let mut b = BndBox::new();
        brep_bnd_lib::add(&self.profile, &mut b, true)?;
        let square_angle = tol * tol / b.square_extent();
        let normal = plane.position().direction().xyz();

        let mut m = IndexedDataMapOfShapeListOfShape::new();
        map_shapes_and_ancestors(&self.pipe_shell, ShapeEnum::Edge, ShapeEnum::Face, &mut m);
        let mut free = Vec::new();
        for i in 1..=m.extent() {
            if m.find_from_index(i).len() != 1 {
                continue;
            }
            let e = m.find_key(i);
            let c = BRepAdaptorCurve::new(&topods::edge(e)?)?;
            if !c.is_3d_curve() {
                continue;
            }
            let t = c.d1(0.5 * (c.first_parameter() + c.last_parameter()))?.d1;
            let square = t.square_magnitude();
            let up = t.xyz().dot(normal);
            if square >= precision::confusion() && up * up <= square * square_angle {
                free.push(e.clone());
            }
        }
        if free.is_empty() {
            return Ok(());
        }
        let Some(free) = boolean(free, self.fuzzy_value, self.is_parallel) else {
            return Ok(());
        };
        let angle = square_angle.sqrt();
        let wires = edges_to_wires(&free, true, angle)?.unwrap_or_else(|| Builder.make_compound().into_shape());
        let faces = wires_to_faces(&wires, angle)?;

        // The lids look away from the sweep.
        let all = Builder.make_compound().into_shape();
        let mut points = IndexedMapOfShape::new();
        map_shapes(&self.pipe_shell, ShapeEnum::Vertex, &mut points);
        for f in Explorer::find(&faces, ShapeEnum::Face) {
            let p = plane_of(&topods::face(&f)?).ok_or(Error::NullObject("BRepFill_AdvancedEvolved: a lid that is not flat"))?;
            let mut above = false;
            for v in points.iter() {
                let delta = point(&topods::vertex(v)?)?.xyz() - p.position().location().xyz();
                let square = delta.square_modulus();
                let height = delta.dot(p.position().direction().xyz());
                if square < precision::square_confusion() || height * height < square * precision::square_confusion() {
                    continue;
                }
                above = height > 0.;
                break;
            }
            Builder.add(&all, &if above { f.reversed() } else { f })?;
        }
        self.top_bottom = all;
        self.status = AdvancedEvolvedStatus::NotSolid;
        Ok(())
    }

    fn build_solid(&mut self) -> Result<()> {
        self.status = AdvancedEvolvedStatus::NotVolume;
        let mut seen = MapOfShape::new();
        let mut faces = Vec::new();
        let mut splits = Vec::new();
        for f in Explorer::find(&self.pipe_shell, ShapeEnum::Face) {
            if seen.add(&f) {
                reduce_vertex_tolerance(&f)?;
                self.check_singularity_and_add(&topods::face(&f)?, &mut faces, &mut splits)?;
            }
        }
        faces.extend(splits.iter().cloned());
        if let Some(s) = boolean(faces, self.fuzzy_value, self.is_parallel) {
            self.pipe_shell = s;
        }
        let mut seen = MapOfShape::new();
        let mut faces: Vec<Shape> = Explorer::find(&self.pipe_shell, ShapeEnum::Face).filter(|f| seen.add(f)).collect();
        if !self.top_bottom.is_null() {
            faces.extend(children(&self.top_bottom));
        }
        let mv = self.make_volume(faces.clone(), Some(self.fuzzy_value));
        if mv.builder.has_errors() {
            return Ok(());
        }
        self.result = mv.builder.shape().clone();
        self.remove_excess_solids(&splits, faces, &mv)?;

        let mut unifier = UnifySameDomain::new();
        unifier.initialize(self.result.clone(), true, true, false);
        unifier.set_safe_input_mode(true);
        unifier.allow_internal_edges(false);
        unifier.set_linear_tolerance(LINEAR_TOLERANCE);
        unifier.set_angular_tolerance(ANGULAR_TOLERANCE);
        unifier.build()?;
        self.result = unifier.shape().clone();
        remove_internal_wires(&self.result)?;
        self.status = AdvancedEvolvedStatus::Ok;
        Ok(())
    }

    fn make_volume(&self, faces: Vec<Shape>, fuzzy: Option<f64>) -> MakerVolume {
        let mut mv = MakerVolume::as_occt();
        mv.builder.set_arguments(faces);
        if let Some(f) = fuzzy {
            mv.builder.set_fuzzy_value(f);
        }
        mv.builder.set_run_parallel(self.is_parallel);
        mv.set_intersect(true);
        mv.set_avoid_internal_shapes(true);
        mv.perform();
        mv
    }

    /// ExtractOuterSolid: a solid of the faces that bound one solid only.
    fn extract_outer_solid(&self, shape: Shape, args: &mut Vec<Shape>) -> Shape {
        let mut m = IndexedDataMapOfShapeListOfShape::new();
        map_shapes_and_ancestors(&shape, ShapeEnum::Face, ShapeEnum::Solid, &mut m);
        let outer: Vec<Shape> = (1..=m.extent()).filter(|&i| m.find_from_index(i).len() == 1).map(|i| m.find_key(i).clone()).collect();
        if outer.is_empty() {
            return shape;
        }
        args.retain(|f| outer.iter().any(|o| o.is_same(f)));
        let mv = self.make_volume(outer, None);
        if mv.builder.has_errors() {
            shape
        } else {
            mv.builder.shape().clone()
        }
    }

    /// RemoveExcessSolids: of several solids those stay that have the lids and faces that kept their side.
    fn remove_excess_solids(&mut self, splits: &[Shape], mut args: Vec<Shape>, mv: &MakerVolume) -> Result<()> {
        let mut shape = self.result.clone();
        let solids = |s: &Shape| Explorer::find(s, ShapeEnum::Solid).collect::<Vec<_>>();
        for i in 0..2 {
            if solids(&shape).len() < 2 {
                self.result = shape;
                return Ok(());
            }
            if i == 0 {
                shape = self.extract_outer_solid(shape, &mut args);
            }
        }

        let lids: Vec<Shape> = Explorer::find(&self.top_bottom, ShapeEnum::Face).collect();
        let mut chosen = Vec::new();
        for s in if lids.is_empty() { Vec::new() } else { solids(&shape) } {
            let mut parts = IndexedMapOfShape::new();
            map_shapes_all(&s, &mut parts, true, true);
            // The first lid that the solid has decides.
            if let Some(lid) = lids.iter().find(|l| parts.contains(l)) {
                if parts.find_key(parts.find_index(lid)).is_equal(lid) {
                    chosen.push(s);
                }
            }
        }
        if chosen.len() < 2 {
            self.result = chosen.pop().unwrap_or(shape);
            return Ok(());
        }
        let shape = compsolid(&chosen)?;

        for s in splits {
            if let Some(i) = args.iter().position(|a| a.is_equal(s)) {
                args.remove(i);
            }
        }
        // A face is wrong when the maker of volumes turned it. The split faces are not asked.
        let mut turned = Vec::new();
        for f in &args {
            turned.extend(mv.builder.modified(f).iter().filter(|m| m.orientation() != f.orientation()).cloned());
        }
        let mut good = Vec::new();
        for s in solids(&shape) {
            let mut faces = IndexedMapOfShape::new();
            map_shapes(&s, ShapeEnum::Face, &mut faces);
            let kept = |f: &Shape| {
                let i = faces.find_index(f);
                i == 0 || f.is_equal(faces.find_key(i))
            };
            if !turned.iter().any(|f| faces.contains(f)) && args.iter().all(kept) {
                good.push(s);
            }
        }
        self.result = match good.len() {
            0 => shape,
            1 => good.remove(0),
            _ => compsolid(&good)?,
        };
        Ok(())
    }

    /// CheckSingularityAndAdd: a face whose border meets itself is split there first, and gets degenerated edges at
    /// singular points.
    fn check_singularity_and_add(&self, face: &Face, faces: &mut Vec<Shape>, splits: &mut Vec<Shape>) -> Result<()> {
        let s = BRepAdaptorSurface::new(face, false)?.to_surface();
        let mut kind = s.get_type()?;
        if kind == SurfaceType::OffsetSurface {
            kind = s.basis_surface()?.get_type()?;
        }
        let whole = face.as_shape().clone();
        if kind == SurfaceType::Plane {
            let mut seen = MapOfShape::new();
            let edges: Vec<Shape> = Explorer::find(face, ShapeEnum::Edge).filter(|e| seen.add(e)).collect();
            let mut pf = PaveFiller::as_occt();
            pf.set_arguments(edges.clone());
            pf.set_run_parallel(self.is_parallel);
            pf.perform();
            if pf.has_errors() || pf.ds().nb_shapes() == pf.ds().nb_source_shapes() {
                faces.push(whole);
                return Ok(());
            }
            let mut b = BopBuilder::as_occt();
            b.set_arguments(edges);
            b.set_run_parallel(self.is_parallel);
            b.perform_with_filler(pf);
            if b.has_errors() {
                faces.push(whole);
                return Ok(());
            }
            let wires = edges_to_wires(b.shape(), true, 1.0e-8)?.unwrap_or_else(|| Builder.make_compound().into_shape());
            splits.extend(Explorer::find(&wires_to_faces(&wires, 1.0e-8)?, ShapeEnum::Face));
            return Ok(());
        }
        if !matches!(
            kind,
            SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::BezierSurface | SurfaceType::BSplineSurface | SurfaceType::SurfaceOfRevolution
        ) {
            faces.push(whole);
            return Ok(());
        }

        let forward = face.oriented(Orientation::Forward);
        let mut is_split = false;
        let mut all_edges = Vec::new();
        for w in children(&forward) {
            let edges: Vec<Shape> = Explorer::find(&w, ShapeEnum::Edge).collect();
            let mut pf = PaveFiller::as_occt();
            pf.set_arguments(edges.clone());
            pf.set_fuzzy_value(self.fuzzy_value);
            pf.perform();
            if pf.has_errors() || pf.ds().nb_shapes() == pf.ds().nb_source_shapes() {
                continue;
            }
            let mut b = BopBuilder::as_occt();
            b.set_arguments(edges.clone());
            b.set_run_parallel(self.is_parallel);
            b.set_non_destructive(true);
            b.perform_with_filler(pf);
            if b.has_errors() {
                continue;
            }
            let mut parts = Vec::new();
            for e in edges {
                let m = b.modified(&e);
                if m.is_empty() || tool::degenerated(&topods::edge(&e)?) {
                    parts.push(e);
                } else {
                    parts.extend(m.iter().cloned());
                }
            }
            is_split = true;
            insert_degenerated(&forward, &mut parts)?;
            all_edges.extend(parts);
        }
        if !is_split {
            faces.push(whole);
            return Ok(());
        }
        // RebuildFaces
        let mut b = BuilderFace::new();
        b.set_face(&forward);
        b.set_shapes(all_edges);
        b.perform()?;
        if b.areas().is_empty() {
            splits.push(whole);
        } else {
            splits.extend(b.areas().iter().cloned());
        }
        // As in OCCT all splits so far join the faces, not those of this face alone.
        faces.extend(splits.iter().map(|f| f.oriented(face.orientation())));
        Ok(())
    }
}

fn compsolid(solids: &[Shape]) -> Result<Shape> {
    let c = Builder.make_compsolid().into_shape();
    for s in solids {
        Builder.add(&c, s)?;
    }
    Ok(c)
}

/// IsLid: whether the face has the very plane of a lid.
fn is_lid(f: &Face, lids: &IndexedMapOfShape) -> Result<bool> {
    let plane = |f: &Face| {
        let (s, l) = tool::surface(f);
        s.filter(|s| l.is_identity() && matches!(&**s, Surface::Plane(_)))
    };
    let Some(s) = plane(f) else { return Ok(false) };
    for lid in lids.iter() {
        if plane(&topods::face(lid)?).is_some_and(|p| Arc::ptr_eq(&p, &s)) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// MakeEdgeDegenerated: a pair of degenerated edges between two points of the face that are one vertex. False when the
/// points are one too.
fn make_edge_degenerated(v: &Vertex, face: &Face, from: Pnt2d, to: Pnt2d, edges: &mut Vec<Shape>) -> Result<bool> {
    let s = BRepAdaptorSurface::new(face, false)?.to_surface();
    let tol = 2. * vertex_tolerance(v)?;
    if (from.x() - to.x()).abs() < s.u_resolution(tol)? && (from.y() - to.y()).abs() < s.v_resolution(tol)? {
        return Ok(false);
    }
    let along = to.xy() - from.xy();
    for (p, d) in [(from, along), (to, along.reversed())] {
        let line: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p, Dir2d::from_xy(d)?)));
        let e = Builder.make_edge_empty();
        Builder.update_edge_pcurve_face(&e, Some(line), face, precision::confusion())?;
        Builder.add(&e, &v.oriented(Orientation::Forward))?;
        Builder.add(&e, &v.oriented(Orientation::Reversed))?;
        Builder.degenerated(&e, true)?;
        Builder.range(&e, 0., along.modulus(), false)?;
        edges.push(e.into_shape());
    }
    Ok(true)
}

/// InsertEDegenerated: adds degenerated edges where the edges of a wire meet in space but not on the face.
fn insert_degenerated(face: &Face, edges: &mut Vec<Shape>) -> Result<()> {
    let wire = Builder.make_wire();
    for e in edges.iter() {
        Builder.add(&wire, e)?;
    }
    let mut at = IndexedDataMapOfShapeListOfShape::new();
    map_shapes_and_unique_ancestors(&wire, ShapeEnum::Vertex, ShapeEnum::Edge, &mut at, false);
    let mut exp = WireExplorer::with_face(&wire, face)?;
    if !exp.more() {
        // Only inner edges.
        return Ok(());
    }
    let first = exp.current().clone();
    let mut e1 = first.clone();
    let mut last: Option<Edge> = None;
    exp.next()?;
    let mut done = MapOfShape::new();
    for e in Explorer::find(&wire, ShapeEnum::Edge) {
        let e = topods::edge(&e)?;
        if tool::degenerated(&e) {
            done.add(&vertices(&e, false).0);
        }
    }
    let point = |v: &Vertex, e: &Edge| -> Result<Pnt2d> {
        let c = tool::curve_on_surface(e, face).0.ok_or(Error::NullObject("BRep_Tool::CurveOnSurface"))?;
        Ok(c.d0(tool::parameter(v, e)?)?)
    };
    while exp.more() {
        occt_parallel::tick();
        let e2 = exp.current().clone();
        last = Some(e2.clone());
        let v = exp.current_vertex().clone();
        exp.next()?;
        let e1 = std::mem::replace(&mut e1, e2.clone());
        if done.contains(&v) {
            continue;
        }
        let (p1, p2) = (point(&v, &e1)?, point(&v, &e2)?);
        if make_edge_degenerated(&v, face, p1, p2, edges)? {
            done.add(&v);
            continue;
        }
        // At the tip of a cone the two edges meet on the face too; the vertex has others that do not.
        let Some(list) = at.seek(&v).filter(|l| l.len() > 2) else { continue };
        let list = list.iter().map(topods::edge).collect::<std::result::Result<Vec<_>, _>>()?;
        if list.iter().any(tool::degenerated) {
            continue;
        }
        'pair: for p in [p1, p2] {
            for e in list.iter().filter(|e| !e.is_same(&e1) && !e.is_same(&e2)) {
                if make_edge_degenerated(&v, face, p, point(&v, e)?, edges)? {
                    done.add(&v);
                    break 'pair;
                }
            }
        }
    }
    // The last edge and the first.
    let Some(last) = last else { return Ok(()) };
    let (a, b) = (vertices(&first, false), vertices(&last, false));
    let single = |v: &(Vertex, Vertex)| !v.0.is_null() && v.0.is_same(&v.1);
    if single(&a) || single(&b) {
        return Ok(());
    }
    for v in [&a.0, &a.1] {
        for w in [&b.0, &b.1] {
            // A vertex with more edges is on the seam; its two places there are not to be joined.
            if !v.is_same(w) || at.seek(v).is_some_and(|l| l.len() > 2) {
                continue;
            }
            make_edge_degenerated(v, face, point(v, &first)?, point(w, &last)?, edges)?;
        }
    }
    Ok(())
}

/// RemoveInternalWires: takes out of the faces the wires that lie inside, or have edges that do.
fn remove_internal_wires(s: &Shape) -> Result<()> {
    let inside = |s: &Shape| s.orientation() == Orientation::Internal;
    for f in Explorer::find(s, ShapeEnum::Face) {
        let wires: Vec<Shape> = children(&f).into_iter().filter(|w| inside(w) || children(w).iter().any(inside)).collect();
        if !wires.is_empty() {
            f.set_free(true);
            for w in &wires {
                Builder.remove(&f, w)?;
            }
            f.set_free(false);
        }
    }
    Ok(())
}

/// ReduceVertexTolerance: the tolerance of each vertex goes down to what its edges and faces need.
fn reduce_vertex_tolerance(s: &Shape) -> Result<()> {
    let mut edges = IndexedDataMapOfShapeListOfShape::new();
    let mut faces = IndexedDataMapOfShapeListOfShape::new();
    map_shapes_and_unique_ancestors(s, ShapeEnum::Vertex, ShapeEnum::Edge, &mut edges, false);
    map_shapes_and_unique_ancestors(s, ShapeEnum::Vertex, ShapeEnum::Face, &mut faces, false);
    for i in 1..=edges.extent() {
        let v = topods::vertex(edges.find_key(i))?;
        let of_faces = faces.seek(&v).ok_or(Error::NoSuchObject("NCollection_IndexedDataMap::FindFromKey"))?;
        process_vertex(&v, edges.find_from_index(i), of_faces)?;
    }
    Ok(())
}

fn process_vertex(v: &Vertex, edges: &[Shape], faces: &[Shape]) -> Result<()> {
    let tol = vertex_tolerance(v)?;
    // The point of the vertex without its location.
    let p = v.tshape().and_then(|t| t.vertex_data().map(|d| d.pnt)).ok_or(Error::NullObject("BRep_TVertex"))?;
    let mut farthest: f64 = -1.0e6;
    for e in edges {
        let e = topods::edge(e)?;
        let curves = e.tshape().and_then(|t| t.edge_data().map(|d| d.curves.clone())).unwrap_or_default();
        for on in Explorer::find(&e, ShapeEnum::Vertex) {
            if !on.is_same(v) || !matches!(on.orientation(), Orientation::Forward | Orientation::Reversed) {
                continue;
            }
            let on = topods::vertex(&on)?;
            for cr in &curves {
                let l = e.location().multiplied(cr.location()).predivided(v.location());
                let q = if cr.is_curve3d() {
                    let Some(c) = cr.curve3d() else { continue };
                    c.d0(tool::parameter(&on, &e)?)?
                } else if cr.is_curve_on_surface() {
                    let (Some(c), Some(s)) = (cr.pcurve(), cr.surface()) else { continue };
                    let uv = c.d0(tool::parameter_on_surface(&on, &e, Some(s), &l)?)?;
                    s.d0(uv.x(), uv.y())?
                } else {
                    continue;
                };
                farthest = farthest.max(p.square_distance(&q.transformed(l.transformation())));
            }
        }
    }
    if farthest < 0. || farthest.sqrt() > tol {
        return Ok(());
    }
    let mut needed = farthest.sqrt();
    for e in edges {
        needed = needed.max(tool::tolerance_edge(&topods::edge(e)?));
    }
    for f in faces {
        needed = needed.max(tool::tolerance_face(&topods::face(f)?));
    }
    if needed <= tol {
        set_tolerance(v, needed + needed * 0.0001, true)?;
    }
    Ok(())
}
