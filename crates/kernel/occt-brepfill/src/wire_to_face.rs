// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! TopOpeBRepBuild_WireToFace: the faces that a set of closed wires bounds on the surface of a face.
//!
//! OCCT runs its general face builder here (TopOpeBRepBuild_WireEdgeSet, _FaceBuilder, _Area2dBuilder,
//! _WireEdgeClassifier, Builder::MakeFaces). With whole wires and no loose edges only these steps of it have an effect:
//! the wires are grouped into areas by comparing them pair by pair, and each area becomes a face.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d};
use occt_classify::brep_class::{BRepClassEdge, FClass2d, FaceClassifier};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Curve, HSurface, TrimmedCurve};
use occt_gp::{precision, Lin2d, Dir2d, Pnt2d, Vec2d, Vec3};
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::{map_shapes, vertices};
use occt_topo::top_tools::IndexedMapOfShape;
use occt_topo::{topods, Builder, Edge, Explorer, Face, Location, Orientation, Shape, ShapeEnum, State, Vertex};
use std::sync::Arc;

use crate::{Error, Result};

/// TopOpeBRepBuild_WireToFace::MakeFaces. The edges need a pcurve on the surface of `f`.
pub fn wire_to_face(f: &Face, wires: &[Shape]) -> Result<Vec<Shape>> {
    // TopOpeBRepBuild_ShapeSet keeps a shape once, in each orientation.
    let mut loops: Vec<Shape> = Vec::new();
    for w in wires {
        if !loops.iter().any(|l| l.is_equal(w)) {
            loops.push(w.clone());
        }
    }
    let mut faces = Vec::new();
    for area in build_areas(f, &loops)? {
        let new_face = f.empty_copied();
        for w in area {
            w.set_closed(true);
            Builder.add(new_face.as_shape(), &w)?;
        }
        faces.push(new_face.as_shape().clone());
    }
    Ok(faces)
}

/// BRepAlgo_FaceRestrictor(F, Proj) with these wires, without the correction of their orientation. None when an edge
/// has neither a pcurve on the surface nor a 3D curve.
pub fn restrict_faces(f: &Face, wires: &[Shape], proj: bool) -> Result<Option<Vec<Shape>>> {
    let (s, l) = bt::surface(f);
    let s = s.ok_or(Error::NullObject("BRepAlgo_FaceRestrictor::Perform"))?;
    for w in wires {
        for x in Explorer::find(w, ShapeEnum::Edge) {
            let e = topods::edge(&x)?;
            if bt::curve_on_surface_sl(&e, Some(&s), &l).0.is_some() {
                continue;
            }
            // C++ takes the answer of ChangePCurve the wrong way round: an edge with a pcurve on another surface is
            // projected too.
            if !proj {
                if let Some(c2) = bt::curve_on_surface_index(&e, 1).and_then(|c| c.0) {
                    Builder.update_edge_pcurve(&e, Some(c2), Some(&s), &l, precision::confusion())?;
                } else {
                    continue;
                }
            }
            if !proj_curve3d(&e, &s, &l)? {
                return Ok(None);
            }
        }
    }
    Ok(Some(wire_to_face(f, wires)?))
}

/// ProjCurve3d: projects the 3D curve of the edge onto the surface. False when there is no curve.
fn proj_curve3d(e: &Edge, s: &HSurface, l: &Location) -> Result<bool> {
    let (Some(c), le, first, last) = bt::curve(e) else { return Ok(false) };
    let ct = Curve::Trimmed(TrimmedCurve::new(c, first, last, true, true)?);
    let ll = l.inverted().multiplied(&le);
    let ct = Arc::new(ct.transformed(ll.transformation())?);
    let c2 = occt_projapprox::geom_proj_lib::curve2d(&ct, s)?;
    Builder.update_edge_pcurve(e, c2, Some(s), l, precision::confusion())?;
    Ok(true)
}

/// TopOpeBRepBuild_Area2dBuilder::InitAreaBuilder with ForceClass: the wires that bound the same face, face by face.
fn build_areas(f: &Face, loops: &[Shape]) -> Result<Vec<Vec<Shape>>> {
    // Compare, with "undecided" taken as "in".
    let is_in = |a: &Shape, b: &Shape| -> Result<bool> {
        Ok(matches!(compare_shapes(f, a, b)?, State::In | State::Unknown))
    };
    let mut areas: Vec<Vec<Shape>> = Vec::new();
    let mut boundary: Vec<Shape> = Vec::new();
    for l in loops {
        let mut found = None;
        for (i, area) in areas.iter().enumerate() {
            if area.is_empty() {
                continue;
            }
            // CompareLoopWithListOfLoop: the answer of the last comparison, or the first "out".
            let mut state = State::Unknown;
            for cur in area {
                state = compare_shapes(f, l, cur)?;
                if state == State::Out {
                    break;
                }
            }
            if matches!(state, State::In | State::Unknown) {
                found = Some(i);
                break;
            }
        }
        if let Some(area) = found.and_then(|i| areas.get_mut(i)) {
            let mut kept = Vec::new();
            for cur in area.drain(..) {
                if compare_shapes(f, &cur, l)? == State::Out {
                    boundary.push(cur);
                } else {
                    kept.push(cur);
                }
            }
            kept.push(l.clone());
            *area = kept;
        } else {
            let mut area = vec![l.clone()];
            let mut left = Vec::new();
            for lb in boundary.drain(..) {
                if is_in(&lb, l)? && is_in(l, &lb)? {
                    area.push(lb);
                } else {
                    left.push(lb);
                }
            }
            boundary = left;
            areas.push(area);
        }
    }
    if areas.is_empty() && !boundary.is_empty() {
        areas.push(boundary);
    }
    Ok(areas)
}

/// CheckEdgeLength: false for a closed edge that is a point.
fn check_edge_length(e: &Edge, bc: &BRepAdaptorCurve) -> Result<bool> {
    let mut m = IndexedMapOfShape::new();
    map_shapes(e.as_shape(), ShapeEnum::Vertex, &mut m);
    if m.extent() != 1 {
        return Ok(true);
    }
    const N: i32 = 10;
    let (f, l) = (bc.first_parameter(), bc.last_parameter());
    let dt = (l - f) / f64::from(N);
    let mut p1 = bc.d0(f)?;
    let mut length = 0.0;
    for i in 1..=N {
        let p2 = bc.d0(if i == N { l } else { f + f64::from(i) * dt })?;
        length += p1.distance(&p2);
        p1 = p2;
    }
    Ok(length > precision::confusion())
}

/// FUN_tgINE: the tangent of the edge at one of its ends, into the edge. A null vector when there is none.
fn tangent_into(v: &Vertex, vl: &Vertex, e: &Edge) -> Result<Vec3> {
    let par = bt::parameter(v, e)?;
    let none = Vec3::new(0.0, 0.0, 0.0);
    if bt::degenerated(e) {
        return Ok(none);
    }
    let bc = BRepAdaptorCurve::new(e)?;
    if !check_edge_length(e, &bc)? {
        return Ok(none);
    }
    // TopOpeBRepTool_TOOL::TggeomE
    let (f, l) = (bc.first_parameter(), bc.last_parameter());
    let tolp = bc.resolution(bc.tolerance())?;
    let on_end = (f - par).abs() < tolp || (l - par).abs() < tolp;
    if !(f < par && par < l) && !on_end {
        return Ok(none);
    }
    let mut tg = bc.d1(par)?.d1;
    tg.normalize()?;
    if v.is_same(vl) {
        tg.reverse();
    }
    Ok(tg)
}

/// ResetElement and CompareElement of TopOpeBRepBuild_WireEdgeClassifier: a point on one edge is classified against
/// others.
struct EdgeClassifier<'a> {
    face: &'a Face,
    point: Pnt2d,
    first: bool,
    fpc: FClass2d,
}

/// A point of the pcurve at a share of its range.
fn point_at(e: &Edge, f: &Face, t: f64) -> Result<Pnt2d> {
    let (c, f2, l2, _) = bt::curve_on_surface(e, f);
    let c = c.ok_or(Error::NotImplemented("FC2D_CurveOnSurface: an edge without a pcurve"))?;
    Ok(c.d0((1.0 - t) * f2 + t * l2)?)
}

impl EdgeClassifier<'_> {
    fn new<'a>(face: &'a Face, e: &Edge) -> Result<EdgeClassifier<'a>> {
        Ok(EdgeClassifier { face, point: point_at(e, face, 0.397891143689)?, first: true, fpc: FClass2d::default() })
    }
    fn compare(&mut self, e: &Edge) -> Result<()> {
        if self.first {
            let p = point_at(e, self.face, 0.33334567)?;
            let l = Lin2d::new(self.point, Dir2d::from_vec(&Vec2d::from_points(&self.point, &p))?);
            self.fpc.reset(&l, self.point.distance(&p), precision::p_confusion());
            self.first = false;
        }
        self.fpc.compare(&BRepClassEdge::new(e, self.face), e.orientation())?;
        Ok(())
    }
}

/// TopOpeBRepBuild_WireEdgeClassifier::CompareShapes: where the wire `b1` lies to the inside of the wire `b2`.
fn compare_shapes(face: &Face, b1: &Shape, b2: &Shape) -> Result<State> {
    let mut state = State::Unknown;
    let edges1: Vec<Edge> = Explorer::find(b1, ShapeEnum::Edge).map(|x| topods::edge(&x)).collect::<std::result::Result<_, _>>()?;
    let edges2: Vec<Edge> = Explorer::find(b2, ShapeEnum::Edge).map(|x| topods::edge(&x)).collect::<std::result::Result<_, _>>()?;
    if edges1.is_empty() {
        return Ok(state);
    }
    for e1 in &edges1 {
        let (vf1, vl1) = vertices(e1, false);
        let e1_closed = vf1.is_same(&vl1);
        let mut class = EdgeClassifier::new(face, e1)?;
        for e in &edges2 {
            if e.is_same(e1) {
                state = State::Unknown;
                break;
            }
            let (vf, vl) = vertices(e, false);
            let closed = vf.is_same(&vl);
            let has = |v: &Vertex| v.is_same(&vf1) || v.is_same(&vl1);
            let (has_f, has_l) = (has(&vf), has(&vl));
            if (has_f || has_l) && !e1_closed && !closed {
                // Two edges that go on in one another's line from a common vertex decide nothing.
                let shared = if has_l { &vl } else { &vf };
                let dot = tangent_into(shared, &vl1, e1)?.dot(&tangent_into(shared, &vl, e)?);
                if (1.0 + dot).abs() < precision::angular() * 1.0e4 {
                    state = State::Unknown;
                    break;
                }
            }
            class.compare(e)?;
            state = class.fpc.state();
        }
        if state != State::Unknown {
            break;
        }
    }
    if state != State::Unknown || b1.shape_type() != ShapeEnum::Wire || b2.shape_type() != ShapeEnum::Wire {
        return Ok(state);
    }

    let mut map1 = IndexedMapOfShape::new();
    map_shapes(b1, ShapeEnum::Edge, &mut map1);
    let Some(e2) = edges2.iter().find(|e| !map1.contains(e.as_shape())) else { return Ok(state) };
    let forward = face.oriented(Orientation::Forward);
    let face_of = |w: &Shape| -> Result<Face> {
        let f = forward.empty_copied();
        Builder.add(f.as_shape(), w)?;
        Ok(f)
    };
    let c2 = BRepAdaptorCurve2d::new(e2, &face_of(b2)?)?;
    let bac = BRepAdaptorCurve::new(e2)?;
    let x = 0.45678;
    let p = c2.d0((1.0 - x) * bac.last_parameter() + x * bac.first_parameter())?;
    let f1 = face_of(b1)?;
    let mut class = FaceClassifier::new();
    class.perform(&f1, &p, bt::tolerance_face(&f1), false, 0.1)?;
    Ok(class.state())
}
