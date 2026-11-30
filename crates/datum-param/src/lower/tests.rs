//! Unit tests of the lowering on the stub backend (a thin wrapper that DESCRIBES every
//! shape as an empty B-rep: the stub builds no real geometry).

use std::collections::BTreeMap;

use datum_core::geom::{BrepDesc, GeometryBackend, GeometryResult, Handle, StubBackend};
use datum_core::param::check::{check_bindings, DependencyReport};
use datum_core::param::slots::{ShapeField, Slot};
use datum_core::param::{compile_parametric, ParametricCompile};
use datum_core::pipeline::CompileInput;
use datum_core::units::Quantity;

use super::cx::LowerCx;
use super::part::lower_part;
use crate::model::*;

/// The stub backend, with `describe_brep` answering an empty description.
#[derive(Default)]
pub(crate) struct Describing(pub StubBackend);

impl GeometryBackend for Describing {
    fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
        self.0.cylinder(d, h)
    }
    fn cone(&mut self, b: f64, t: f64, h: f64) -> GeometryResult<Handle> {
        self.0.cone(b, t, h)
    }
    fn box3(&mut self, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
        self.0.box3(x, y, z)
    }
    fn gear_prism(
        &mut self,
        profile: &[(f64, f64)],
        width: f64,
        twist: f64,
    ) -> GeometryResult<Handle> {
        self.0.gear_prism(profile, width, twist)
    }
    fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.0.cut(a, b)
    }
    fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.0.fuse(a, b)
    }
    fn translate(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
        self.0.translate(h, x, y, z)
    }
    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        self.0.compound(parts)
    }
    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.0.distance(a, b)
    }
    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.0.common_volume(a, b)
    }
    fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
        self.0.volume(h)
    }
    fn bounding_extent(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<f64> {
        self.0.bounding_extent(h, x, y, z)
    }
    fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
        self.0.write_step(h, p)
    }
    fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
        self.0.write_stl(h, p, d)
    }
    fn describe_brep(&mut self, _h: Handle) -> GeometryResult<BrepDesc> {
        Ok(BrepDesc::default())
    }
}

pub(crate) fn compiled(src: &str) -> (ParametricCompile, DependencyReport) {
    let pins = BTreeMap::new();
    let c = compile_parametric(CompileInput::Source(src), None, &pins);
    assert!(!c.has_errors(), "{:?}", c.diagnostics);
    let r = check_bindings(CompileInput::Source(src), None, &pins);
    (c, r)
}

fn codes(d: &[datum_core::diag::Diagnostic]) -> Vec<String> {
    d.iter().filter_map(|d| d.code.clone()).collect()
}

const PLATE: &str = r#"
fn main() { process fdm; emit plate(); }
fn plate(w: Length = 40mm, d: Length = w / 2, t: Length = 5mm) -> Solid {
    require(w > 10mm);
    require(t < 20mm);
    return box(w, d, t);
}
"#;

#[test]
fn parameters_guards_and_ranges_come_from_the_record() {
    let (c, r) = compiled(PLATE);
    let mut b = Describing::default();
    let cx = LowerCx::new(&c, &r, &mut b, "plate").expect("cx");
    let (m, diags) = cx.finish().expect("model");
    assert!(diags.is_empty(), "{diags:?}");
    let names: Vec<&str> = m.params.iter().map(|p| p.name.as_str()).collect();
    assert_eq!(names, ["w", "d", "t"]);
    assert!(matches!(m.params[0].role, ParamRole::Free { .. }));
    let ParamRole::Derived { expr } = m.params[1].role else {
        panic!("d is derived: {:?}", m.params[1]);
    };
    assert_eq!(m.arena.value(expr), Some(Quantity::mm(20.0)));
    assert_eq!(m.arena.reads(expr).into_iter().collect::<Vec<_>>(), ["w"]);
    // The requires are guards, and give the ranges.
    assert_eq!(m.guards.len(), 2);
    let w = m.param("w").expect("w");
    assert_eq!(w.range.min.map(|b| b.value), Some(Quantity::mm(10.0)));
    let t = m.param("t").expect("t");
    assert_eq!(t.range.max.map(|b| b.value), Some(Quantity::mm(20.0)));
}

#[test]
fn slot_expressions_follow_the_bindings() {
    let (c, r) = compiled(PLATE);
    let mut b = Describing::default();
    let mut cx = LowerCx::new(&c, &r, &mut b, "plate").expect("cx");
    let root = c.root.expect("root");
    let slot = |field| Slot::Shape { shape: root, field };
    let dx = cx.slot_expr(&slot(ShapeField::Dx)).expect("dx");
    let dy = cx.slot_expr(&slot(ShapeField::Dy)).expect("dy");
    let dz = cx.slot_expr(&slot(ShapeField::Dz)).expect("dz");
    let m = cx.builder.model();
    assert_eq!(m.arena.display(dx), "w");
    assert_eq!(m.arena.display(dy), "w / 2");
    assert_eq!(m.arena.value(dy), Some(Quantity::mm(20.0)));
    assert_eq!(m.arena.display(dz), "t");
    // Asked again: the same node.
    assert_eq!(cx.slot_expr(&slot(ShapeField::Dy)).expect("dy"), dy);
    // A slot the design does not hold is an internal error.
    let e = cx.slot_expr(&slot(ShapeField::Radius)).unwrap_err();
    assert_eq!(e.code.as_deref(), Some("E0910"));
}

const GEARS: &str = r#"
fn main() { process fdm; emit pair(); }
fn pair(m: Length = 2mm, w: Length = 5mm) -> Solid {
    let g1 = spur_gear(m, 17, 20deg, w);
    let g2 = spur_gear(m, 31, 20deg, w);
    return union(g1, move(g2, center_distance(g1, g2), 0mm, 0mm));
}
"#;

#[test]
fn a_frozen_number_is_a_constant_a_fixed_number_and_one_w0901() {
    let (c, r) = compiled(GEARS);
    assert_eq!(r.frozen.len(), 1, "{:?}", r.frozen);
    let slot = r.frozen[0].slot.clone();
    let mut b = Describing::default();
    let mut cx = LowerCx::new(&c, &r, &mut b, "pair").expect("cx");
    let a = cx.slot_expr(&slot).expect("frozen");
    let again = cx.slot_expr(&slot).expect("frozen again");
    assert_eq!(a, again);
    let m = cx.builder.model();
    assert!(matches!(
        m.arena.get(a).map(|n| &n.node),
        Some(Node::Const(_))
    ));
    assert_eq!(m.arena.value(a), Some(Quantity::mm(48.0)));
    assert_eq!(m.fixed.len(), 1);
    assert_eq!(m.fixed[0].depends_on, ["m"]);
    assert_eq!(codes(&cx.diagnostics), ["W0901"]);
}

#[test]
fn freezing_the_root_makes_one_frozen_body_naming_what_it_ignores() {
    let (c, r) = compiled(GEARS);
    let mut b = Describing::default();
    let mut cx = LowerCx::new(&c, &r, &mut b, "pair").expect("cx");
    let comp = cx.builder.component("pair", ComponentRole::Made);
    lower_part(&mut cx, comp, c.root.expect("root")).expect("lowered");
    let (m, diags) = cx.finish().expect("model");
    assert_eq!(codes(&diags), ["W0910"]);
    assert!(
        diags[0].message.contains("`m`, `w`"),
        "{}",
        diags[0].message
    );
    let comp = &m.components[0];
    assert_eq!(comp.bodies, ["pair"]);
    assert_eq!(comp.features.len(), 1);
    let FeatureKind::Frozen(fz) = &comp.features[0].kind else {
        panic!("{:?}", comp.features[0]);
    };
    assert_eq!(comp.features[0].name, "frozen_pair");
    assert_eq!(fz.ignores, ["m", "w"]);
    assert!(fz.geometry.brep.is_some());
    assert!(fz.geometry.id.starts_with("union #"), "{}", fz.geometry.id);
}

#[test]
fn a_parameterless_frozen_body_raises_nothing_and_names_are_unique() {
    let src = r#"
fn main() { process fdm; emit p(); }
fn p() -> Solid { return box(10mm, 10mm, 10mm); }
"#;
    let (c, r) = compiled(src);
    let mut b = Describing::default();
    let mut cx = LowerCx::new(&c, &r, &mut b, "p").expect("cx");
    let comp = cx.builder.component("p", ComponentRole::Made);
    let root = c.root.expect("root");
    let b1 = cx.freeze(comp, root, "x").expect("1");
    let b2 = cx.freeze(comp, root, "x").expect("2");
    assert_ne!(b1, b2);
    let (m, diags) = cx.finish().expect("model");
    assert!(diags.is_empty(), "{diags:?}");
    assert_eq!(m.components[0].bodies, ["x", "x_2"]);
    let names: Vec<&str> = m.components[0]
        .features
        .iter()
        .map(|f| f.name.as_str())
        .collect();
    assert_eq!(names, ["frozen_x", "frozen_x_2"]);
}

#[test]
fn a_report_of_another_function_is_refused() {
    let (c, _) = compiled(PLATE);
    let (_, other) = compiled(GEARS);
    let mut b = Describing::default();
    let Err(e) = LowerCx::new(&c, &other, &mut b, "x") else {
        panic!("accepted a foreign report");
    };
    assert_eq!(codes(&e), ["E0910"]);
}
