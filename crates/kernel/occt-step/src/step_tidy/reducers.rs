// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The hashers and reducers of `StepTidy`: when two entities count as equal, and who can take one for the other.
//!
//! OCCT takes the number of coordinates for a number of bytes when it makes a hash, so only the lowest three bytes of the
//! first one count. Two points that are equal within the tolerance but not in these bytes are only put together there if
//! their hashes happen to fall into the same bucket; here they never are.

use super::{Reducible, Replacer};
use crate::entities::step_geom::{
    Axis1Placement, Axis2Placement, Axis2Placement2d, Axis2Placement3d, BSplineCurve, BSplineCurveWithKnots,
    BSplineCurveWithKnotsAndRationalBSplineCurve, BSplineSurface, BSplineSurfaceWithKnots,
    BSplineSurfaceWithKnotsAndRationalBSplineSurface, CartesianPoint, Circle, ConicalSurface, CylindricalSurface, Direction,
    ElementarySurface, Ellipse, Line, Pcurve, Plane, SeamCurve, SphericalSurface, SurfaceCurve, ToroidalSurface, TrimmedCurve,
    Vector,
};
use crate::entities::step_repr::{
    ConstructiveGeometryRepresentation, DefinitionalRepresentation, ItemDefinedTransformation, Representation,
};
use crate::entities::step_shape::{
    AdvancedBrepShapeRepresentation, AdvancedFace, EdgeCurve, GeometricCurveSet, GeometricSet, ShapeRepresentation, VertexPoint,
};
use crate::entities::step_visual::{PresentationLayerAssignment, StyledItem};
use crate::entities::{Any, ClassId, Coords, EntityClass, Handle, Ref, Text, ToAny};
use crate::step_data::StepModel;

const TOLERANCE: f64 = 1e-12;

fn name_key(name: &Text, key: &mut Vec<u8>) {
    key.push(name.is_some().into());
    key.extend_from_slice(name.as_deref().unwrap_or("").as_bytes());
}

fn coords_key(coords: &Coords, key: &mut Vec<u8>) {
    key.extend_from_slice(&coords.xyz[0].to_le_bytes()[..3]);
}

fn same_coords(a: &Coords, b: &Coords) -> bool {
    a.len() == b.len() && a.as_slice().iter().zip(b.as_slice()).all(|(a, b)| (a - b).abs() <= TOLERANCE)
}

/// Compares two handles, of which both or none may be null.
fn both<T: EntityClass>(a: Handle<T>, b: Handle<T>, same: impl Fn(Ref<T>, Ref<T>) -> bool) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => same(a, b),
        (None, None) => true,
        _ => false,
    }
}

fn key_of<T: Reducible>(model: &StepModel, entity: Handle<T>, key: &mut Vec<u8>) {
    if let Some(r) = entity {
        T::key(model, r, key);
    }
}

/// Puts `new` in the place of `old` if the field holds it.
fn put<T>(field: &mut Handle<T>, old: Ref<Any>, new: Ref<T>) -> bool {
    let found = field.to_any() == Some(old);
    if found {
        *field = Some(new);
    }
    found
}

fn put_all<'a, T: 'a>(fields: impl IntoIterator<Item = &'a mut Handle<T>>, old: Ref<Any>, new: Ref<T>) -> bool {
    fields.into_iter().fold(false, |found, f| put(f, old, new) || found)
}

/// Works on the part `U` of a user.
fn with<U: EntityClass>(model: &mut StepModel, user: Ref<Any>, f: impl FnOnce(&mut U) -> bool) -> bool {
    model.cast::<U>(user).is_some_and(|r| f(&mut model[r]))
}

fn in_items<T: EntityClass>(model: &mut StepModel, user: Ref<Any>, old: Ref<T>, new: Ref<T>) -> bool
where
    Ref<T>: Into<Ref<crate::entities::step_repr::RepresentationItem>>,
{
    with(model, user, |u: &mut Representation| put_all(&mut u.items, old.any(), new.into()))
}

fn in_layer<T: EntityClass>(model: &mut StepModel, user: Ref<Any>, old: Ref<T>, new: Ref<T>) -> bool {
    with(model, user, |u: &mut PresentationLayerAssignment| {
        let mut found = false;
        for item in u.assigned_items.iter_mut().filter(|i| i.to_any() == Some(old.any())) {
            *item = new.into();
            found = true;
        }
        found
    })
}

fn in_style<T: EntityClass>(model: &mut StepModel, user: Ref<Any>, old: Ref<T>, new: Ref<T>) -> bool
where
    Ref<T>: Into<Ref<crate::entities::step_repr::RepresentationItem>>,
{
    with(model, user, |u: &mut StyledItem| {
        let found = put(&mut u.item, old.any(), new.into());
        if found {
            u.item_ap242 = Some(new.any());
        }
        found
    })
}

fn in_surface_position(model: &mut StepModel, user: Ref<Any>, old: Ref<Axis2Placement3d>, new: Ref<Axis2Placement3d>) -> bool {
    with(model, user, |u: &mut ElementarySurface| put(&mut u.position, old.any(), new))
}

/// OCCT changes a copy of the position and calls it done. The circle keeps the old one, and so that one stays.
fn in_conic_position(model: &mut StepModel, user: Ref<Any>, old: Ref<Axis2Placement3d>, _: Ref<Axis2Placement3d>) -> bool {
    let position = |p: &Axis2Placement| p.to_any() == Some(old.any());
    with(model, user, |u: &mut Circle| position(&u.position)) || with(model, user, |u: &mut Ellipse| position(&u.position))
}

fn in_curve3d<T: EntityClass>(model: &mut StepModel, user: Ref<Any>, old: Ref<T>, new: Ref<T>) -> bool
where
    Ref<T>: Into<Ref<crate::entities::step_geom::Curve>>,
{
    with(model, user, |u: &mut SurfaceCurve| put(&mut u.curve3d, old.any(), new.into()))
}

fn in_edge<T: EntityClass>(model: &mut StepModel, user: Ref<Any>, old: Ref<T>, new: Ref<T>) -> bool
where
    Ref<T>: Into<Ref<crate::entities::step_geom::Curve>>,
{
    with(model, user, |u: &mut EdgeCurve| put(&mut u.edge_geometry, old.any(), new.into()))
}

impl Reducible for CartesianPoint {
    fn key(model: &StepModel, r: Ref<Self>, key: &mut Vec<u8>) {
        coords_key(&model[r].coordinates, key);
        name_key(&model[r].name, key);
    }

    fn same(model: &StepModel, a: Ref<Self>, b: Ref<Self>) -> bool {
        model[a].name == model[b].name && same_coords(&model[a].coordinates, &model[b].coordinates)
    }

    fn replacer(user: ClassId) -> Option<Replacer<Self>> {
        Some(match user {
            Axis1Placement::CLASS => |m, u, old, new| with(m, u, |u: &mut Axis1Placement| put(&mut u.location, old.any(), new)),
            Axis2Placement3d::CLASS => {
                |m, u, old, new| with(m, u, |u: &mut Axis2Placement3d| put(&mut u.location, old.any(), new))
            }
            VertexPoint::CLASS => {
                |m, u, old, new| with(m, u, |u: &mut VertexPoint| put(&mut u.vertex_geometry, old.any(), new.into()))
            }
            GeometricCurveSet::CLASS => |m, u, old, new| {
                with(m, u, |u: &mut GeometricSet| {
                    let mut found = false;
                    for e in u.elements.iter_mut().filter(|e| e.to_any() == Some(old.any())) {
                        *e = new.into();
                        found = true;
                    }
                    found
                })
            },
            PresentationLayerAssignment::CLASS => in_layer,
            StyledItem::CLASS => in_style,
            BSplineCurveWithKnots::CLASS | BSplineCurveWithKnotsAndRationalBSplineCurve::CLASS => {
                |m, u, old, new| with(m, u, |u: &mut BSplineCurve| put_all(&mut u.control_points_list, old.any(), new))
            }
            Line::CLASS => |m, u, old, new| with(m, u, |u: &mut Line| put(&mut u.pnt, old.any(), new)),
            BSplineSurfaceWithKnots::CLASS | BSplineSurfaceWithKnotsAndRationalBSplineSurface::CLASS => |m, u, old, new| {
                with(m, u, |u: &mut BSplineSurface| put_all(u.control_points_list.iter_mut(), old.any(), new))
            },
            Representation::CLASS => in_items,
            _ => return None,
        })
    }
}

impl Reducible for Direction {
    fn key(model: &StepModel, r: Ref<Self>, key: &mut Vec<u8>) {
        coords_key(&model[r].direction_ratios, key);
        name_key(&model[r].name, key);
    }

    fn same(model: &StepModel, a: Ref<Self>, b: Ref<Self>) -> bool {
        model[a].name == model[b].name && same_coords(&model[a].direction_ratios, &model[b].direction_ratios)
    }

    fn replacer(user: ClassId) -> Option<Replacer<Self>> {
        Some(match user {
            Axis1Placement::CLASS => |m, u, old, new| with(m, u, |u: &mut Axis1Placement| put(&mut u.axis, old.any(), new)),
            // One of the two, not both.
            Axis2Placement3d::CLASS => |m, u, old, new| {
                with(m, u, |u: &mut Axis2Placement3d| {
                    put(&mut u.axis, old.any(), new) || put(&mut u.ref_direction, old.any(), new)
                })
            },
            Vector::CLASS => |m, u, old, new| with(m, u, |u: &mut Vector| put(&mut u.orientation, old.any(), new)),
            _ => return None,
        })
    }
}

impl Reducible for Axis2Placement3d {
    fn key(model: &StepModel, r: Ref<Self>, key: &mut Vec<u8>) {
        let p = &model[r];
        key_of(model, p.location, key);
        key_of(model, p.axis, key);
        key_of(model, p.ref_direction, key);
        name_key(&p.name, key);
    }

    fn same(model: &StepModel, a: Ref<Self>, b: Ref<Self>) -> bool {
        let (p, q) = (&model[a], &model[b]);
        p.name == q.name
            && both(p.location, q.location, |a, b| CartesianPoint::same(model, a, b))
            && both(p.axis, q.axis, |a, b| Direction::same(model, a, b))
            && both(p.ref_direction, q.ref_direction, |a, b| Direction::same(model, a, b))
    }

    fn replacer(user: ClassId) -> Option<Replacer<Self>> {
        Some(match user {
            Plane::CLASS | CylindricalSurface::CLASS | ConicalSurface::CLASS | ToroidalSurface::CLASS | SphericalSurface::CLASS => {
                in_surface_position
            }
            ItemDefinedTransformation::CLASS => |m, u, old, new| {
                with(m, u, |u: &mut ItemDefinedTransformation| {
                    let first = put(&mut u.transform_item1, old.any(), new.into());
                    put(&mut u.transform_item2, old.any(), new.into()) || first
                })
            },
            ShapeRepresentation::CLASS | ConstructiveGeometryRepresentation::CLASS | AdvancedBrepShapeRepresentation::CLASS => {
                in_items
            }
            Circle::CLASS | Ellipse::CLASS => in_conic_position,
            PresentationLayerAssignment::CLASS => in_layer,
            StyledItem::CLASS => in_style,
            _ => return None,
        })
    }
}

impl Reducible for Vector {
    fn key(model: &StepModel, r: Ref<Self>, key: &mut Vec<u8>) {
        key_of(model, model[r].orientation, key);
        key.extend_from_slice(&(model[r].magnitude as i32).to_le_bytes());
        name_key(&model[r].name, key);
    }

    fn same(model: &StepModel, a: Ref<Self>, b: Ref<Self>) -> bool {
        let (p, q) = (&model[a], &model[b]);
        p.name == q.name
            && both(p.orientation, q.orientation, |a, b| Direction::same(model, a, b))
            && (p.magnitude - q.magnitude).abs() <= TOLERANCE
    }

    fn replacer(user: ClassId) -> Option<Replacer<Self>> {
        (user == Line::CLASS).then_some(|m, u, old, new| with(m, u, |u: &mut Line| put(&mut u.dir, old.any(), new)))
    }
}

impl Reducible for Line {
    fn key(model: &StepModel, r: Ref<Self>, key: &mut Vec<u8>) {
        key_of(model, model[r].pnt, key);
        key_of(model, model[r].dir, key);
        name_key(&model[r].name, key);
    }

    fn same(model: &StepModel, a: Ref<Self>, b: Ref<Self>) -> bool {
        let (p, q) = (&model[a], &model[b]);
        p.name == q.name
            && both(p.pnt, q.pnt, |a, b| CartesianPoint::same(model, a, b))
            && both(p.dir, q.dir, |a, b| Vector::same(model, a, b))
    }

    fn replacer(user: ClassId) -> Option<Replacer<Self>> {
        Some(match user {
            EdgeCurve::CLASS => in_edge,
            TrimmedCurve::CLASS => {
                |m, u, old, new| with(m, u, |u: &mut TrimmedCurve| put(&mut u.basis_curve, old.any(), new.into()))
            }
            SurfaceCurve::CLASS | SeamCurve::CLASS => in_curve3d,
            DefinitionalRepresentation::CLASS => in_items,
            _ => return None,
        })
    }
}

impl Reducible for Plane {
    fn key(model: &StepModel, r: Ref<Self>, key: &mut Vec<u8>) {
        key_of(model, model[r].position, key);
        name_key(&model[r].name, key);
    }

    fn same(model: &StepModel, a: Ref<Self>, b: Ref<Self>) -> bool {
        let (p, q) = (&model[a], &model[b]);
        p.name == q.name && both(p.position, q.position, |a, b| Axis2Placement3d::same(model, a, b))
    }

    fn replacer(user: ClassId) -> Option<Replacer<Self>> {
        Some(match user {
            AdvancedFace::CLASS => {
                |m, u, old, new| with(m, u, |u: &mut AdvancedFace| put(&mut u.face_geometry, old.any(), new.into()))
            }
            Pcurve::CLASS => |m, u, old, new| with(m, u, |u: &mut Pcurve| put(&mut u.basis_surface, old.any(), new.into())),
            _ => return None,
        })
    }
}

fn same_placement2d(model: &StepModel, a: Ref<Axis2Placement2d>, b: Ref<Axis2Placement2d>) -> bool {
    let (p, q) = (&model[a], &model[b]);
    p.name == q.name
        && both(p.location, q.location, |a, b| CartesianPoint::same(model, a, b))
        && both(p.ref_direction, q.ref_direction, |a, b| Direction::same(model, a, b))
}

impl Reducible for Circle {
    fn key(model: &StepModel, r: Ref<Self>, key: &mut Vec<u8>) {
        let c = &model[r];
        if let Some(p) = model.get::<Axis2Placement2d>(c.position) {
            key_of(model, p.location, key);
            key_of(model, p.ref_direction, key);
            name_key(&p.name, key);
        }
        key_of(model, model.cast::<Axis2Placement3d>(c.position), key);
        key.extend_from_slice(&(c.radius as i32).to_le_bytes());
        name_key(&c.name, key);
    }

    fn same(model: &StepModel, a: Ref<Self>, b: Ref<Self>) -> bool {
        let (p, q) = (&model[a], &model[b]);
        let flat = |c: &Self| model.cast::<Axis2Placement2d>(c.position);
        let space = |c: &Self| model.cast::<Axis2Placement3d>(c.position);
        p.name == q.name
            && both(flat(p), flat(q), |a, b| same_placement2d(model, a, b))
            && both(space(p), space(q), |a, b| Axis2Placement3d::same(model, a, b))
            && (p.radius - q.radius).abs() <= TOLERANCE
    }

    fn replacer(user: ClassId) -> Option<Replacer<Self>> {
        Some(match user {
            EdgeCurve::CLASS => in_edge,
            SurfaceCurve::CLASS | SeamCurve::CLASS => in_curve3d,
            _ => return None,
        })
    }
}
