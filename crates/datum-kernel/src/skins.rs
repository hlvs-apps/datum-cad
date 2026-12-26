//! The bodies that faces outside of solids bound: a mesh is a heap of flat faces, and nobody says which of them make up a
//! body.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepextrema::nearest::{within, Body};
use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::{CurveType, Surface, SurfaceType};
use occt_gp::{Ax2, Pnt, Trsf, Vec3, XYZ};
use occt_parallel::work;
use occt_topo::brep::tool::{degenerated, pnt};
use occt_topo::top_exp::{map_shapes, map_shapes_and_unique_ancestors, vertices};
use occt_topo::top_tools::IndexedDataMapOfShapeListOfShape;
use occt_topo::{
    Builder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State, Vertex,
};

use crate::error::Answer;
use crate::facets::without_seams;
use crate::nested::{ClosedMesh, Stand, Triangle};
use crate::volumes::{has_open_surface, signed_volume};

/// Why faces bound no body that can be measured.
pub(crate) type Why = &'static str;

pub(crate) const OPEN: Why = "an open or incoherently oriented surface (it bounds no volume)";
const INSEPARABLE: Why = "a surface with an edge that more than two of its faces share, and which of them belong together \
     is not clear (export the bodies apart from each other, or as STEP)";
const THROUGH_ITSELF: Why = "a closed surface that runs through itself";
const NO_INSIDE: Why = "a closed surface whose inside cannot be told from its outside";
const NO_CAVITY: Why =
    "a closed surface that faces inwards and is no cavity, or bodies that overlap beside a cavity \
     (export the bodies apart from each other, or as STEP)";
const INSIDE_ONE_ANOTHER: Why =
    "closed surfaces inside one another (a mesh with a cavity, or one that overlaps itself)";

/// Two faces less than this apart (rad) lie on one another: the corners of a mesh are rounded.
const ONE_WAY: f64 = 1e-4;

/// What to tell somebody whose boolean of these went wrong: something where one is made of triangles, else nothing.
pub(crate) fn remedy_for(operands: &[&Shape]) -> &'static str {
    // Many flat faces of three edges, or nearly all of them.
    let is_of_triangles = |s: &&Shape| {
        let (mut faces, mut edges) = (0, 0);
        for face in Explorer::find(s, ShapeEnum::Face) {
            work::tick();
            let surface =
                occt_topo::brep::tool::surface(&Face::from_shape_unchecked(face.clone())).0;
            if !surface.is_some_and(|s| matches!(*s, Surface::Plane(_))) {
                return false;
            }
            faces += 1;
            edges += Explorer::find(&face, ShapeEnum::Edge).count();
        }
        faces > 50 && edges < 4 * faces
    };
    if operands.iter().any(is_of_triangles) {
        ". One of them is made of triangles (an STL, or a STEP file that holds triangles only) or of plane faces as \
         small, and the kernel's booleans lose parts of such a body: where it comes from a file, bring it as a STEP file \
         with surfaces"
    } else {
        ""
    }
}

/// A closed surface of a mesh.
struct Skin {
    shell: Shape,
    /// The volume in it, less than 0 where it faces inwards.
    volume: f64,
    /// Its faces as triangles, if they are all that.
    triangles: Option<Vec<Triangle>>,
}

/// Whether the faces of `group`, a mesh that is closed, run through one another. Only triangles are asked.
pub(crate) fn runs_through_itself(group: &Shape) -> Answer<bool> {
    let (mut places, mut triangles) = (Vec::new(), Vec::new());
    for face in Explorer::find(group, ShapeEnum::Face) {
        work::tick();
        let Some(corners) = corners_of(&face)? else {
            return Ok(false);
        };
        triangles.push([0, 1, 2].map(|k| places.len() + k));
        places.extend(corners.map(|v| xyz(&pnt(&v))));
    }
    Ok(!triangles.is_empty() && ClosedMesh::new(&places, &triangles).runs_through_itself())
}

/// The bodies that the faces of `group` bound, each a solid with its cavities, in the order of their first faces. None when
/// it has no face. `overlap`: whether bodies may overlap one another.
pub(crate) fn bodies_of(group: &Shape, overlap: bool) -> Answer<Result<Vec<Shape>, Why>> {
    let mut faces = IndexedMapOfShape::new();
    map_shapes(group, ShapeEnum::Face, &mut faces);
    if faces.extent() == 0 {
        return Ok(Ok(Vec::new()));
    }
    if has_open_surface(group) {
        return Ok(Err(OPEN));
    }
    let surfaces = match surfaces_of(group, &faces)? {
        Ok(surfaces) => surfaces,
        Err(why) => return Ok(Err(why)),
    };
    let (mut corners, mut places) = (IndexedMapOfShape::new(), Vec::new());
    let mut skins = Vec::new();
    for surface in &surfaces {
        work::tick();
        let shell: Shape = Builder.make_shell().into();
        let mut triangles = Some(Vec::new());
        for &k in surface {
            work::tick();
            let face = faces.find_key(k + 1);
            Builder.add(&shell, face)?;
            let corners_of = corners_of(face)?;
            triangles = triangles.zip(corners_of).map(|(mut all, three)| {
                all.push(three.map(|v| {
                    let at = corners.add(v.as_shape());
                    if at > places.len() {
                        places.push(xyz(&pnt(&v)));
                    }
                    at - 1
                }));
                all
            });
        }
        if has_open_surface(&shell) {
            return Ok(Err(INSEPARABLE));
        }
        shell.set_closed(true);
        let volume = signed_volume(&shell)?;
        if !volume.is_finite() || volume == 0.0 {
            return Ok(Err(NO_INSIDE));
        }
        skins.push(Skin {
            shell,
            volume,
            triangles,
        });
    }
    let meshes: Vec<Option<ClosedMesh>> = skins
        .iter()
        .map(|s| s.triangles.as_ref().map(|t| ClosedMesh::new(&places, t)))
        .collect();
    if meshes.iter().flatten().any(ClosedMesh::runs_through_itself) {
        return Ok(Err(THROUGH_ITSELF));
    }
    solids_of(&skins, &meshes, overlap)
}

/// The solids of closed surfaces, each cavity in the smallest body around it.
fn solids_of(
    skins: &[Skin],
    meshes: &[Option<ClosedMesh>],
    overlap: bool,
) -> Answer<Result<Vec<Shape>, Why>> {
    let is_cavity = |k: usize| skins[k].volume < 0.0;
    let mut around: Vec<Option<usize>> = vec![None; skins.len()];
    for k in 0..skins.len() {
        work::tick();
        for o in k + 1..skins.len() {
            work::tick();
            let stand = match (&meshes[k], &meshes[o]) {
                (Some(a), Some(b)) => a.to(b).0,
                _ => stand_of(&skins[k], &skins[o])?,
            };
            let (inner, outer) = match stand {
                Stand::Apart => continue,
                Stand::Inside => (k, o),
                Stand::Around => (o, k),
                Stand::Unclear if is_cavity(k) || is_cavity(o) => return Ok(Err(NO_CAVITY)),
                Stand::Unclear if overlap => continue,
                Stand::Unclear => return Ok(Err(INSIDE_ONE_ANOTHER)),
            };
            // One in another is a cavity only where the bodies were told apart already. (A mesh whose triangles are all
            // the wrong way round would else count the body in its hollow.)
            if !overlap {
                return Ok(Err(INSIDE_ONE_ANOTHER));
            }
            let smaller = |known: usize| skins[outer].volume.abs() < skins[known].volume.abs();
            if around[inner].is_none_or(smaller) {
                around[inner] = Some(outer);
            }
        }
    }
    let mut solids: BTreeMap<usize, Shape> = BTreeMap::new();
    let mut turned: BTreeMap<usize, Shape> = BTreeMap::new();
    for (k, skin) in skins.iter().enumerate().filter(|(k, _)| !is_cavity(*k)) {
        work::tick();
        let solid: Shape = Builder.make_solid().into();
        Builder.add(&solid, &skin.shell)?;
        solids.insert(k, solid);
    }
    for (k, skin) in skins.iter().enumerate().filter(|(k, _)| is_cavity(*k)) {
        work::tick();
        let Some(solid) = around[k].and_then(|outer| solids.get(&outer)) else {
            if overlap || around[k].is_some() {
                return Ok(Err(NO_CAVITY));
            }
            // (It stands on its own: a body with its faces the wrong way round.)
            let solid: Shape = Builder.make_solid().into();
            Builder.add(&solid, &skin.shell.reversed())?;
            turned.insert(k, solid);
            continue;
        };
        Builder.add(solid, &skin.shell)?;
    }
    solids.append(&mut turned);
    // (The flat end of a round mesh is a fan of long triangles that all meet in one corner. A boolean would cross each of
    // them with every other.)
    let solids = solids.values().map(without_seams);
    Ok(Ok(solids.collect::<Answer<_>>()?))
}

/// How two surfaces stand to one another that are no triangles. (Where they touch nobody can say it.)
fn stand_of(a: &Skin, b: &Skin) -> Answer<Stand> {
    let (x, y) = (Body::new(&a.shell)?, Body::new(&b.shell)?);
    if within(&x, &y, &Trsf::default(), 1e-7)?.is_some() {
        return Ok(Stand::Unclear);
    }
    let is_in = |inner: &Skin, outer: &Skin| -> Answer<bool> {
        let solid: Shape = Builder.make_solid().into();
        let turned = if outer.volume < 0.0 {
            outer.shell.reversed()
        } else {
            outer.shell.clone()
        };
        Builder.add(&solid, &turned)?;
        let mut side = SolidClassifier::new(&solid)?;
        for v in Explorer::find(&inner.shell, ShapeEnum::Vertex).take(1) {
            work::tick();
            side.perform(&pnt(&Vertex::from_shape_unchecked(v)), 1e-7)?;
        }
        Ok(side.state() == State::In)
    };
    Ok(match (is_in(a, b)?, is_in(b, a)?) {
        (true, _) => Stand::Inside,
        (_, true) => Stand::Around,
        _ => Stand::Apart,
    })
}

/// The faces, by their numbers from 0, in groups that hang together by their edges.
fn surfaces_of(group: &Shape, faces: &IndexedMapOfShape) -> Answer<Result<Vec<Vec<usize>>, Why>> {
    let mut joined: Vec<usize> = (0..faces.extent()).collect();
    fn first(joined: &mut [usize], mut i: usize) -> usize {
        while joined[i] != i {
            work::tick();
            joined[i] = joined[joined[i]];
            i = joined[i];
        }
        i
    }
    let mut join = |a: &Shape, b: &Shape| {
        let (a, b) = (faces.find_index(a) - 1, faces.find_index(b) - 1);
        let (a, b) = (first(&mut joined, a), first(&mut joined, b));
        joined[a.max(b)] = a.min(b);
    };
    let mut at_edges = IndexedDataMapOfShapeListOfShape::new();
    map_shapes_and_unique_ancestors(
        group,
        ShapeEnum::Edge,
        ShapeEnum::Face,
        &mut at_edges,
        false,
    );
    for k in 1..=at_edges.extent() {
        work::tick();
        let edge = Edge::from_shape_unchecked(at_edges.find_key(k).clone());
        if degenerated(&edge) {
            continue;
        }
        match at_edges.find_from_index(k).as_slice() {
            [] | [_] => {}
            [a, b] => join(a, b),
            many => {
                let pairs = with_material_between(&edge, many)?;
                if pairs.is_empty() {
                    return Ok(Err(INSEPARABLE));
                }
                pairs.iter().for_each(|(a, b)| join(a, b));
            }
        }
    }
    let mut surfaces: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for k in 0..faces.extent() {
        work::tick();
        surfaces.entry(first(&mut joined, k)).or_default().push(k);
    }
    Ok(Ok(surfaces.into_values().collect()))
}

/// The faces around an edge that more than two of them share, in pairs with material between them; none when they do not
/// pair up. Bodies that touch along an edge share it. Going round the edge, a face with the material behind it is
/// followed by the one with the material before it.
fn with_material_between(edge: &Edge, faces: &[Shape]) -> Answer<Vec<(Shape, Shape)>> {
    let curve = BRepAdaptorCurve::new(edge)?;
    if curve.get_type() != CurveType::Line {
        return Ok(Vec::new());
    }
    let axis = *curve.line()?.direction();
    let round = Ax2::from_pnt_dir(Pnt::default(), axis);
    // Where each face leaves the edge, as an angle: those with their material behind them, and before them.
    let (mut opens, mut closes) = (Vec::new(), Vec::new());
    for face in faces {
        work::tick();
        let on = Face::from_shape_unchecked(face.clone());
        let surface = BRepAdaptorSurface::new(&on, false)?;
        if surface.get_type() != SurfaceType::Plane {
            return Ok(Vec::new());
        }
        let plane = surface.plane()?;
        let mut normal = plane
            .position()
            .x_direction()
            .crossed(plane.position().y_direction())?;
        if face.orientation() == Orientation::Reversed {
            normal.reverse();
        }
        for side in Explorer::find(face, ShapeEnum::Edge).filter(|e| e.is_same(edge)) {
            work::tick();
            // The face lies to the left of its boundary, seen against its normal.
            let forward = side.orientation() == Orientation::Forward;
            let into = Vec3::from_dir(&normal).crossed(&Vec3::from_dir(&axis));
            let into = if forward { into } else { into.reversed() };
            let along = |d| into.dot(&Vec3::from_dir(d));
            let angle = along(round.y_direction()).atan2(along(round.x_direction()));
            if forward { &mut closes } else { &mut opens }.push((face.clone(), angle));
        }
    }
    let mut pairs = Vec::new();
    let mut taken = vec![false; closes.len()];
    for (face, from) in &opens {
        work::tick();
        let turn = |k: &usize| {
            let turn = (closes[*k].1 - from).rem_euclid(TAU);
            // (No material between them, so all around them.)
            if turn < ONE_WAY {
                turn + TAU
            } else {
                turn
            }
        };
        let next = (0..closes.len()).min_by(|a, b| turn(a).total_cmp(&turn(b)));
        match next {
            Some(next) if !taken[next] => {
                taken[next] = true;
                pairs.push((face.clone(), closes[next].0.clone()));
            }
            _ => return Ok(Vec::new()),
        }
    }
    Ok(pairs)
}

fn xyz(p: &Pnt) -> XYZ {
    XYZ::new(p.x(), p.y(), p.z())
}

/// The corners of a flat face with three straight edges, counterclockwise seen from outside.
pub(crate) fn corners_of(face: &Shape) -> Answer<Option<[Vertex; 3]>> {
    let surface = BRepAdaptorSurface::new(&Face::from_shape_unchecked(face.clone()), false)?;
    let mut sides = Vec::new();
    for edge in Explorer::find(face, ShapeEnum::Edge) {
        work::tick();
        let edge = Edge::from_shape_unchecked(edge);
        if sides.len() == 3 || BRepAdaptorCurve::new(&edge)?.get_type() != CurveType::Line {
            return Ok(None);
        }
        sides.push(vertices(&edge, true));
    }
    let [first, ..] = sides.as_slice() else {
        return Ok(None);
    };
    if surface.get_type() != SurfaceType::Plane || sides.len() != 3 {
        return Ok(None);
    }
    let after = |v: &Vertex| sides.iter().find(|s| s.0.is_same(v)).map(|s| s.1.clone());
    Ok(after(&first.1).map(|third| [first.0.clone(), first.1.clone(), third]))
}
