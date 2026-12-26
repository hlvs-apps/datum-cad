// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Builds the shape that a text names, with the calls that datum makes.

mod blends;
mod offsets;
mod outlines;
mod sweeps;

use crate::shape_text::Node;
use crate::{say, Outcome};
use occt_bop::{BooleanOperation, Operation};
use occt_brepbuilder::{MakeSolid, MakeVertex};
use occt_gp::{Ax1, Ax2, Dir, Pnt, Trsf, Vec3};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_prim::{prism::MakePrism, MakeRevol};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::{Builder, IndexedMapOfShape, Location, Shape, ShapeEnum, Shell};
pub use outlines::strip_of_issue_162;
use std::f64::consts::PI;

pub fn build(n: &Node) -> Outcome<Shape> {
    let x = |i: usize| n.x(i);
    let kid = || build(n.child(0)?);
    let vector = || Outcome::Ok(Vec3::new(x(0)?, x(1)?, x(2)?));
    Ok(match n.op.as_str() {
        "sphere" => MakeOneAxis::sphere(x(0)?).solid()?.into_shape(),
        "cyl" => MakeOneAxis::cylinder(x(0)?, x(1)?).solid()?.into_shape(),
        "cone" => MakeOneAxis::cone(x(0)?, x(1)?, x(2)?)?.solid()?.into_shape(),
        "torus" => MakeOneAxis::torus(x(0)?, x(1)?).solid()?.into_shape(),
        "box" => MakeBox::new(x(0)?, x(1)?, x(2)?).solid()?.into_shape(),
        "half" => {
            let (low, high) = (Pnt::new(0.0, -500.0, -500.0), Pnt::new(500.0, 500.0, 500.0));
            MakeBox::from_corners(&low, &high).solid()?.into_shape()
        }
        "vertex" => MakeVertex::new(&Pnt::new(x(0)?, x(1)?, x(2)?)).into_shape(),

        "ellface" => outlines::ellipse(x(0)?, x(1)?)?,
        "ngonface" => outlines::polygon(x(0)? as usize, x(1)?)?,
        "splineface" => outlines::spline(&n.num)?,

        "extrude" => prism(&kid()?, up(x(0)?))?,
        "ellext" => prism(&outlines::ellipse(x(0)?, x(1)?)?, up(x(2)?))?,
        "ngon" => prism(&outlines::polygon(x(0)? as usize, x(1)?)?, up(x(2)?))?,
        "revolve" => turned(&kid()?, x(0)?)?,
        "ring" => turned(&outlines::two_arcs(x(0)?, x(1)?)?, 360.0)?,
        "ering" => {
            let section = placed(&outlines::ellipse(x(1)?, x(2)?)?, &Trsf::translation(&Vec3::new(x(0)?, 0.0, 0.0)))?;
            turned(&section, x(3).unwrap_or(360.0))?
        }

        "move" => kid()?.moved(&Location::new(&Trsf::translation(&vector()?))),
        "rot" => {
            let axis = Ax1::new(origin(), Dir::new(x(0)?, x(1)?, x(2)?)?);
            kid()?.moved(&Location::new(&Trsf::rotation(&axis, x(3)? * PI / 180.0)))
        }
        "copymove" => placed(&kid()?, &Trsf::translation(&vector()?))?,
        "mirrorx" => {
            let plane = Ax2::new(origin(), Dir::new(1.0, 0.0, 0.0)?, Dir::new(0.0, 1.0, 0.0)?)?;
            placed(&kid()?, &Trsf::mirror_ax2(&plane))?
        }
        "nurbs" => occt_brepbuilder2::modifier::nurbs_convert::NurbsConvert::new(&kid()?)?.shape().clone(),

        "union" => {
            let all = Builder.make_compound();
            for k in &n.kid {
                Builder.add(all.as_shape(), &build(k)?)?;
            }
            all.as_shape().clone()
        }
        "fuse" => boolean(Operation::Fuse, n.kid.iter().map(build).collect::<Outcome<_>>()?)?,
        "common" => boolean(Operation::Common, n.kid.iter().map(build).collect::<Outcome<_>>()?)?,
        "cut" => boolean(Operation::Cut, n.kid.iter().map(build).collect::<Outcome<_>>()?)?,
        "sweptalong" => {
            let (s, way) = (kid()?, vector()?);
            let mut swept = boolean(Operation::Fuse, vec![s.clone(), placed(&s, &Trsf::translation(&way))?])?;
            for f in each(&s, ShapeEnum::Face) {
                swept = boolean(Operation::Fuse, vec![swept, prism(&f, way)?])?;
            }
            swept
        }
        "unify" => {
            let mut u = occt_shapeupgrade::UnifySameDomain::from_shape(kid()?, true, true, false);
            u.build()?;
            u.shape().clone()
        }
        "sewn" => sewn(&kid()?)?,

        "rcyl" => blends::fillet(&MakeOneAxis::cylinder(x(0)?, x(1)?).solid()?.into_shape(), x(2)?, |_| true)?,
        "fillet" => blends::fillet(&kid()?, x(0)?, |_| true)?,
        "chamfer" => blends::chamfer(&kid()?, x(0)?, |_| true)?,
        "vfillet" => blends::fillet(&kid()?, x(0)?, blends::is_upright)?,
        "vchamfer" => blends::chamfer(&kid()?, x(0)?, blends::is_upright)?,
        "fillet2d" => blends::rounded_outline(&kid()?, x(0)?)?,

        "offset" => offsets::outline(kid()?, x(0)?)?,
        "shell" => offsets::hollow_open_at_the_top(&kid()?, x(0)?)?,
        "skin" => offsets::grown(&kid()?, x(0)?)?,
        "thicken" => offsets::thickened(&kid()?, x(0)?)?,

        "arcsweep" => sweeps::along_arc(&kid()?, x(0)?, x(1)? * PI / 180.0)?,
        "helix" => sweeps::along_helix(&kid()?, x(0)?, x(1)?, x(2)?)?,
        "pathsweep" => sweeps::along_path(&kid()?, x(0)? != 0.0, &n.num[1..])?,
        "loft" => sweeps::loft(&n.kid.iter().map(build).collect::<Outcome<Vec<_>>>()?, x(0)? != 0.0, &n.num[1..])?,
        other => return Err(format!("no such shape: {other}").into()),
    })
}

pub fn origin() -> Pnt {
    Pnt::new(0.0, 0.0, 0.0)
}

fn up(h: f64) -> Vec3 {
    Vec3::new(0.0, 0.0, h)
}

/// Every occurrence of a kind of shape in `s`.
pub fn each(s: &Shape, kind: ShapeEnum) -> Vec<Shape> {
    let mut e = Explorer::find(s, kind);
    let mut found = vec![];
    while e.more() {
        found.push(e.current().clone());
        e.next();
    }
    found
}

/// The shapes of a kind in `s`, each once.
pub fn distinct(s: &Shape, kind: ShapeEnum) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, kind, &mut m);
    m
}

/// The first of `s` with the others as tools.
pub fn boolean(op: Operation, mut s: Vec<Shape>) -> Outcome<Shape> {
    if s.is_empty() {
        return Err("boolean: no shapes".into());
    }
    let mut b = BooleanOperation::new();
    b.set_operation(op);
    b.set_tools(s.split_off(1));
    b.set_arguments(s);
    b.set_non_destructive(true);
    b.set_run_parallel(false);
    b.build();
    if b.has_errors() {
        let kinds: Vec<_> = b.report().errors().iter().map(|a| a.kind).collect();
        let why = b.report().errors().iter().find_map(|a| a.why.clone()).unwrap_or_default();
        return Err(format!("boolean: {kinds:?} {why}").into());
    }
    if !b.is_done() {
        return Err("boolean: not done".into());
    }
    if b.has_warnings() {
        let kinds: Vec<_> = b.report().warnings().iter().map(|a| format!("{:?}", a.kind)).collect();
        say!("warning {}", kinds.join(" "));
    }
    Ok(b.shape().clone())
}

/// A copy, moved.
pub fn placed(s: &Shape, t: &Trsf) -> Outcome<Shape> {
    Ok(occt_brepbuilder2::modifier::api::Transform::new(s, t, true)?.shape()?.clone())
}

pub fn prism(s: &Shape, way: Vec3) -> Outcome<Shape> {
    Ok(MakePrism::new(s, &way, false, true)?.shape)
}

/// A flat outline, stood up on the xz plane and turned about the z axis.
fn turned(outline: &Shape, degrees: f64) -> Outcome<Shape> {
    let axis = Ax1::new(origin(), Dir::new(0.0, 0.0, 1.0)?);
    let s = MakeRevol::new(&outlines::stood_up(outline)?, &axis, degrees * PI / 180.0, false)?.shape().clone();
    turned_right_side_out(s)
}

fn turned_right_side_out(s: Shape) -> Outcome<Shape> {
    let inside_out = occt_gprop::volume_properties(&s, false, false)?.mass() < 0.0;
    Ok(if inside_out { s.reversed() } else { s })
}

/// The faces of `s`, each a copy of its own, sewn to a solid.
fn sewn(s: &Shape) -> Outcome<Shape> {
    let mut sewing = occt_sewing::Sewing::new(1e-6, true, true, true, false);
    for f in each(s, ShapeEnum::Face) {
        sewing.add(&placed(&f, &Trsf::translation(&up(0.0)))?)?;
    }
    sewing.perform()?;
    let shell = Shell::try_from(sewing.sewed_shape().clone()).map_err(|_| "sewing: no shell")?;
    let mut solid = MakeSolid::from_shells(&[shell])?.solid().clone();
    occt_brepbuilder2::brep_lib::orient_closed_solid(&mut solid)?;
    Ok(solid.into_shape())
}
