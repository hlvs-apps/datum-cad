//! Unit tests of the lowering on the stub backend (a thin wrapper that DESCRIBES every
//! shape as an empty B-rep: the stub builds no real geometry).

use std::collections::BTreeMap;

use datum_core::geom::{
    BBox, BrepDesc, GeometryBackend, GeometryError, GeometryResult, Handle, StubBackend, StubNode,
    TriMesh,
};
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
pub(crate) struct Describing(pub StubBackend, Option<usize>);

impl Describing {
    fn measurable_box(&self, handle: Handle) -> GeometryResult<[f64; 3]> {
        if let (Some(_), Some(StubNode::Box { dx, dy, dz })) = (self.1, self.0.node(handle)) {
            Ok([*dx, *dy, *dz])
        } else {
            Err(GeometryError::new("no test measurement for this shape"))
        }
    }
}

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
        if let Ok([dx, dy, dz]) = self.measurable_box(h) {
            Ok(dx * dy * dz)
        } else {
            self.0.volume(h)
        }
    }
    fn surface_area(&mut self, h: Handle) -> GeometryResult<f64> {
        let [dx, dy, dz] = self.measurable_box(h)?;
        Ok(2.0 * (dx * dy + dx * dz + dy * dz))
    }
    fn measure_bbox_tight(&mut self, h: Handle) -> GeometryResult<BBox> {
        Ok(BBox {
            min: [0.0; 3],
            max: self.measurable_box(h)?,
        })
    }
    fn solids_of(&mut self, h: Handle) -> GeometryResult<Vec<Handle>> {
        self.measurable_box(h)?;
        Ok(vec![h])
    }
    fn triangulate(&mut self, h: Handle, _: f64) -> GeometryResult<TriMesh> {
        self.measurable_box(h)?;
        if let Some(count) = &mut self.1 {
            *count += 1;
        }
        Ok(TriMesh::default())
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
    fn mirror(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
        self.0.mirror(h, x, y, z)
    }
    fn profile(&mut self, p: &[(f64, f64)]) -> GeometryResult<Handle> {
        self.0.profile(p)
    }
    fn profile_area(&mut self, area: &datum_core::text::Area) -> GeometryResult<Handle> {
        self.0.profile_area(area)
    }
    fn extrude(&mut self, face: Handle, height: f64) -> GeometryResult<Handle> {
        self.0.extrude(face, height)
    }
    fn sweep_point_path(
        &mut self,
        h: Handle,
        spec: &datum_core::geom::PointPathSpec,
    ) -> GeometryResult<Handle> {
        self.0.sweep_point_path(h, spec)
    }
    fn sweep_point_path_range(
        &mut self,
        h: Handle,
        spec: &datum_core::geom::PointPathSpec,
        u_from: f64,
        u_to: f64,
    ) -> GeometryResult<Handle> {
        self.0.sweep_point_path_range(h, spec, u_from, u_to)
    }
    fn sweep_segment_path(
        &mut self,
        h: Handle,
        spec: &datum_core::geom::SegmentSweepSpec,
    ) -> GeometryResult<Handle> {
        self.0.sweep_segment_path(h, spec)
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

#[test]
fn cached_part_measurements_follow_geometry_across_parameter_samples() {
    use super::cx::PartMeasurements;
    use crate::export::prepare;

    let source = "fn main() { emit plate(); }
\
                  fn plate(w: Length = 20mm, offset: Length = 1mm) -> Solid { return box(w, 10mm, 4mm); }";
    let prepared = prepare(CompileInput::Source(source), None, &BTreeMap::new()).unwrap();
    let sample = prepared
        .at_pins(&BTreeMap::from([("w".into(), Quantity::mm(30.0))]))
        .unwrap();
    let unchanged = prepared
        .at_pins(&BTreeMap::from([("offset".into(), Quantity::mm(2.0))]))
        .unwrap();
    let mut backend = Describing(StubBackend::new(), Some(0));
    let mut memo = PartMeasurements::new();
    for (sample, expected_width, measurements) in [
        (&prepared, 20.0, 1),
        (&unchanged, 20.0, 1),
        (&sample, 30.0, 2),
        (&prepared, 20.0, 2),
        (&sample, 30.0, 2),
    ] {
        let mut cx = LowerCx::new(&sample.compile, &sample.report, &mut backend, "test").unwrap();
        cx.reuse_measurements(&mut memo);
        let expect = cx.measure_shape(sample.root()).expect("box measurements");
        assert_eq!(expect.max[0], expected_width);
        assert_eq!(backend.1, Some(measurements));
    }
}

#[test]
fn a_dropped_reference_is_built_without_measuring_it() {
    use crate::export::{lower, prepare, LowerOptions};

    let source = r#"
        fn main() { emit room(); }
        fn room() -> Solid { return reference(box(20mm, 10mm, 4mm)); }
    "#;
    let prepared = prepare(CompileInput::Source(source), None, &BTreeMap::new()).unwrap();
    let mut backend = Describing(StubBackend::new(), Some(0));
    let without_reference = lower(
        &prepared,
        &mut backend,
        &LowerOptions {
            drop_references: true,
            ..LowerOptions::default()
        },
    )
    .unwrap();
    assert!(without_reference.model.components.is_empty());
    assert_eq!(backend.0.nodes().len(), 1);
    assert_eq!(backend.1, Some(0));

    let with_reference = lower(&prepared, &mut backend, &LowerOptions::default()).unwrap();
    assert!(with_reference.model.components[0].expect.is_some());
    assert_eq!(backend.1, Some(1));
}

pub(super) fn codes(d: &[datum_core::diag::Diagnostic]) -> Vec<String> {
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
    // The W0901 is its object's one warning, raised when the lowering finishes.
    assert!(codes(&cx.diagnostics).is_empty());
    let comp = cx.builder.component("pair", ComponentRole::Made);
    cx.freeze(comp, c.root.expect("root"), "pair")
        .expect("frozen");
    let (_, diags) = cx.finish().expect("model");
    assert_eq!(codes(&diags), ["W0910", "W0901"]);
}

// Value: protects=the lowering's W0901 is one per IR object, for the frozen numbers the
// model holds only, even after a rollback; fails_when=one W0901 per frame number comes back
// or a rolled-back use is still reported; why_new=W0901 was raised per slot as it was used;
// seam=LowerCx::slot_expr / rollback / finish; no_claim=the report's own list (bind_tests)
#[test]
fn the_lowering_reports_one_w0901_per_object_it_holds() {
    let src = r#"
struct Seat { d: Length }
fn main() { process fdm; emit probe(); }
fn probe(a: Angle = 30deg, h: Length = 5mm) -> Solid {
    let body = box(20mm, 20mm, h);
    // The frame follows its locator's tracked numbers (the turn by `a`); the offsets a
    // builtin derives (`hypot`) are frozen, and so is the frame origin they give.
    let off = hypot(h, 0mm);
    let loc = move(rotate(cylinder(2mm, 1mm, datum_z()), 1, 0, 0, a), off, off, off);
    provide(body.seat, Seat { d: 2mm }, loc);
    return body;
}
"#;
    let (c, r) = compiled(src);
    let frame: Vec<datum_core::param::Slot> = r
        .frozen
        .iter()
        .filter(|f| matches!(f.slot, datum_core::param::Slot::Interface { .. }))
        .map(|f| f.slot.clone())
        .collect();
    assert_eq!(frame.len(), 3, "{:?}", r.frozen);
    let mut b = Describing::default();
    let mut cx = LowerCx::new(&c, &r, &mut b, "probe").expect("cx");
    let comp = cx.builder.component("probe", ComponentRole::Made);
    // A use that is rolled back is not reported.
    let cp = cx.checkpoint(comp);
    cx.slot_expr(&frame[0]).expect("frozen");
    cx.rollback(&cp);
    let (_, diags) = {
        let mut cx = cx;
        for s in &frame[1..] {
            cx.slot_expr(s).expect("frozen");
        }
        cx.finish().expect("model")
    };
    assert_eq!(codes(&diags), ["W0901"]);
    assert!(
        diags[0]
            .message
            .starts_with("2 values of interface #0 depend on parameter `h`"),
        "{}",
        diags[0].message
    );
}

#[test]
fn freezing_the_root_makes_one_frozen_body_naming_what_it_ignores() {
    let (c, r) = compiled(GEARS);
    let mut b = Describing::default();
    let mut cx = LowerCx::new(&c, &r, &mut b, "pair").expect("cx");
    let comp = cx.builder.component("pair", ComponentRole::Made);
    cx.freeze(comp, c.root.expect("root"), "pair")
        .expect("frozen");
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

// ---- per shape kind ----------------------------------------------------------------

/// Lower the `fn main` deliverable `p` (parameters `params`, body `body`) into one
/// component.
pub(super) fn part(params: &str, body: &str) -> (ParamModel, Vec<datum_core::diag::Diagnostic>) {
    let src = format!(
        "fn main() {{ process fdm; emit p(); }}\nfn p({params}) -> Solid {{\n    let z: Axis = datum_z();\n    {body}\n}}\n"
    );
    let (c, r) = compiled(&src);
    let mut b = Describing::default();
    let mut cx = LowerCx::new(&c, &r, &mut b, "p").expect("cx");
    let comp = cx.builder.component("p", ComponentRole::Made);
    lower_part(&mut cx, comp, c.root.expect("root")).expect("lowered");
    cx.finish().expect("model")
}

/// Every feature's construct, in order.
pub(super) fn constructs(m: &ParamModel) -> Vec<&'static str> {
    m.components[0]
        .features
        .iter()
        .map(|f| f.kind.construct().name())
        .collect()
}

fn sketch(m: &ParamModel, i: usize) -> &Sketch {
    let FeatureKind::Sketch(s) = &m.components[0].features[i].kind else {
        panic!(
            "feature {i} is no sketch: {:?}",
            m.components[0].features[i]
        );
    };
    s
}

fn value(m: &ParamModel, id: ExprId) -> f64 {
    m.arena.value(id).expect("value").value
}

#[test]
fn primitives_are_primitives_with_their_expressions() {
    let (m, d) = part(
        "w: Length = 30mm, d: Length = 8mm",
        "return fuse(box(w, w / 2, 5mm), cylinder(d, 12mm, z), cone(d, 0mm, 4mm, z));",
    );
    assert!(d.is_empty(), "{d:?}");
    assert_eq!(
        constructs(&m),
        ["primitive", "primitive", "primitive", "combine"]
    );
    let FeatureKind::Primitive {
        shape: Primitive::Box { x, y, .. },
        ..
    } = m.components[0].features[0].kind
    else {
        panic!()
    };
    assert_eq!(m.arena.display(x), "w");
    assert_eq!(m.arena.display(y), "w / 2");
    let FeatureKind::Combine { tools, op, .. } = &m.components[0].features[3].kind else {
        panic!()
    };
    assert_eq!((tools.len(), *op), (2, CombineOp::Join));
    assert_eq!(m.components[0].bodies[0], "p");
}

#[test]
fn profiles_become_curves_with_datums_vertices() {
    let (m, _) = part(
        "w: Length = 20mm, h: Length = 10mm, d: Length = 6mm, af: Length = 12mm",
        "return fuse(extrude(rect_profile(w, h), 5mm, z), extrude(circle_profile(d), 7mm, z), \
         extrude(regular_profile(6, af), 9mm, z), \
         extrude(polygon_profile([(0mm, 0mm), (0mm, h), (w, 0mm)]), 2mm, z));",
    );
    assert_eq!(
        constructs(&m),
        [
            "sketch", "extrude", "sketch", "extrude", "sketch", "extrude", "sketch", "extrude",
            "combine"
        ]
    );
    let Curve::Rect { corner, width, .. } = &sketch(&m, 0).curves[0] else {
        panic!()
    };
    assert_eq!(value(&m, corner.u), -10.0);
    assert_eq!(m.arena.display(*width), "w");
    // The exact circle (datum's kernel builds the same exact circle).
    let Curve::Circle { diameter, .. } = &sketch(&m, 2).curves[0] else {
        panic!()
    };
    assert_eq!(m.arena.display(*diameter), "d");
    // A hexagon: vertex 0 at +Y, circumradius af / 2 / cos 30°.
    let Curve::Polygon { vertices } = &sketch(&m, 4).curves[0] else {
        panic!()
    };
    assert_eq!(vertices.len(), 6);
    let r = 6.0 / (std::f64::consts::PI / 6.0).cos();
    assert!((value(&m, vertices[0].v) - r).abs() < 1e-12);
    assert!(value(&m, vertices[0].u).abs() < 1e-12);
    // A clockwise polygon is wound counter-clockwise (vertex 0 kept), like datum.
    let Curve::Polygon { vertices } = &sketch(&m, 6).curves[0] else {
        panic!()
    };
    let pts: Vec<(f64, f64)> = vertices
        .iter()
        .map(|p| (value(&m, p.u), value(&m, p.v)))
        .collect();
    assert_eq!(pts, [(0.0, 0.0), (20.0, 0.0), (0.0, 10.0)]);
    assert_eq!(m.arena.display(vertices[1].u), "w");
}

#[test]
fn fillet_and_offset_profiles_are_exact_outlines() {
    let (m, d) = part(
        "w: Length = 40mm, r: Length = 3mm, off: Length = 2mm",
        "return fuse(extrude(fillet_profile(rect_profile(w, 20mm), r), 5mm, z), \
         move(extrude(offset_profile(rect_profile(w, 20mm), off), 5mm, z), 0mm, 0mm, 10mm));",
    );
    assert!(d.is_empty(), "{d:?}");
    for (i, want) in [(0, "r"), (2, "off")] {
        let Curve::Outline { segments, .. } = &sketch(&m, i).curves[0] else {
            panic!("{:?}", sketch(&m, i))
        };
        // Four arcs, each pinned by its mid point (an expression of the radius), never by
        // a radius dimension (two arcs share two end points and a radius).
        let arcs: Vec<(P2, Option<ExprId>)> = segments
            .iter()
            .filter_map(|s| match s {
                Segment::Arc { mid, radius, .. } => Some((*mid, *radius)),
                Segment::Line { .. } => None,
            })
            .collect();
        assert_eq!((segments.len(), arcs.len()), (8, 4), "{segments:?}");
        assert!(arcs
            .iter()
            .all(|(mid, r)| r.is_none() && m.arena.reads(mid.u).contains(want)));
    }
    // The fillet's outline starts where the first corner's arc ends: `r` past the
    // bottom-left corner on the bottom edge.
    let Curve::Outline { start, .. } = &sketch(&m, 0).curves[0] else {
        panic!()
    };
    assert!(
        (value(&m, start.u) + 17.0).abs() < 1e-9,
        "{}",
        value(&m, start.u)
    );
    assert!((value(&m, start.v) + 10.0).abs() < 1e-9);
}

#[test]
fn revolves_sit_on_the_xz_plane_about_z() {
    let (m, _) = part(
        "w: Length = 10mm, off: Length = 5mm",
        "return fuse(revolve(w, 4mm, 270deg, z), \
         move(revolve(rect_profile(w, 2mm), 360deg, off), 0mm, 0mm, 10mm));",
    );
    assert_eq!(
        constructs(&m),
        ["sketch", "revolve", "sketch", "revolve", "move", "combine"]
    );
    assert_eq!(sketch(&m, 0).plane, SketchPlane::Base(BasePlane::XZ));
    // The general revolve: u = x + axis_offset.
    let Curve::Rect { corner, .. } = &sketch(&m, 2).curves[0] else {
        panic!()
    };
    assert_eq!(value(&m, corner.u), 0.0);
    assert_eq!(m.arena.reads(corner.u).len(), 2);
}

#[test]
fn transforms_are_moves_and_a_slanted_mirror_is_frozen() {
    let (m, d) = part(
        "a: Angle = 30deg",
        "return fuse(rotate(move(box(5mm, 5mm, 5mm), 1mm, 0mm, 0mm), 0, 0, 1, a), \
         mirror(box(4mm, 4mm, 4mm), 1, 0, 0), mirror(box(3mm, 3mm, 3mm), 1, 1, 0));",
    );
    assert_eq!(
        constructs(&m),
        [
            "primitive",
            "move",
            "move",
            "primitive",
            "mirror",
            "frozen",
            "combine"
        ]
    );
    let FeatureKind::Move {
        motion: Motion::Rotate { angle, .. },
        ..
    } = m.components[0].features[2].kind
    else {
        panic!()
    };
    assert_eq!(m.arena.display(angle), "a");
    // The slanted mirror follows no parameter: nothing lost, nothing said.
    assert!(d.is_empty(), "{d:?}");
}

// Value: protects=a loft of polygon sections whose vertices sit at different fractions of
// their outlines is frozen (Fusion's loft skins by arc length, datum's vertex to vertex);
// a scaled outline stays a parametric loft; fails_when=the funnel's 96-gon-to-square slope
// is lowered as a Fusion loft and its part misses datum's volume by 2.3 % (the push's
// `checkPart` refuses it, 2026-12-17); seam=lower_part; no_claim=Fusion's own surface
#[test]
fn a_polygon_loft_fusion_would_skin_otherwise_is_frozen() {
    // Why the loft of the design `b` (the second section) freezes, if it does.
    let why = |b: &str| {
        let src = format!(
            "fn main() {{ process fdm; emit p(); }}\nfn p() -> Solid {{\n    \
             let a = polygon_profile([(-10mm, -10mm), (10mm, -10mm), (10mm, 10mm), (-10mm, 10mm)]);\n    \
             let b = polygon_profile({b});\n    return loft([a, b], 8mm, datum_z());\n}}\n"
        );
        let (c, _) = compiled(&src);
        let d = c.design.as_ref().expect("design");
        let Some(datum_core::ir::ShapeKind::Loft { profiles, .. }) =
            c.root.map(|r| &d.shapes[r.0].kind)
        else {
            panic!("no loft")
        };
        super::part::loft_skin_differs(d, profiles)
    };
    // A 40 x 10 outline on a square: its corners at 0.4, 0.5, 0.9 of the way round, the
    // square's at 0.25, 0.5, 0.75.
    let w = why("[(-20mm, -5mm), (20mm, -5mm), (20mm, 5mm), (-20mm, 5mm)]").expect("frozen");
    assert!(
        w.contains("vertex 3: 0.9000 of section 1's length, 0.7500"),
        "{w}"
    );
    // A scaled square, the same written clockwise (datum turns it, vertex 0 first): Fusion's
    // skin is datum's.
    assert_eq!(
        why("[(-5mm, -5mm), (5mm, -5mm), (5mm, 5mm), (-5mm, 5mm)]"),
        None
    );
    assert_eq!(
        why("[(-5mm, -5mm), (-5mm, 5mm), (5mm, 5mm), (5mm, -5mm)]"),
        None
    );
    // Other vertex counts: no evidence, left as a loft.
    assert_eq!(why("[(-5mm, -5mm), (5mm, -5mm), (0mm, 5mm)]"), None);
}

#[test]
fn tagged_rounds_and_shells_carry_box_keys() {
    let (m, d) = part(
        "w: Length = 30mm, r: Length = 2mm",
        "let b = box(w, 20mm, 10mm);\n    let t = box(w, 10mm, 8mm);\n    \
         return cut(fillet_edges(b.edge_vertical, r), move(shell(t, t.face_top, 1mm), 0mm, 5mm, 4mm));",
    );
    assert!(d.is_empty(), "{d:?}");
    let feats = &m.components[0].features;
    let FeatureKind::Fillet {
        edges: EdgeSelection::Keys(keys),
        radius,
        ..
    } = &feats[1].kind
    else {
        panic!("{:?}", feats[1])
    };
    assert_eq!(m.arena.display(*radius), "r");
    assert_eq!(keys.len(), 4);
    let xs: Vec<String> = keys.iter().map(|k| m.arena.display(k.point[0])).collect();
    assert!(xs.contains(&"w".to_string()), "{xs:?}");
    assert!(keys.iter().all(|k| value(&m, k.direction[2]) == 1.0));
    let shell = feats
        .iter()
        .find_map(|f| match &f.kind {
            FeatureKind::Shell { open, .. } => Some(open),
            _ => None,
        })
        .expect("a shell");
    assert_eq!(shell.len(), 1);
    assert_eq!(value(&m, shell[0].normal[2]), 1.0);
    assert_eq!(m.arena.display(shell[0].point[0]), "w / 2");
}

#[test]
fn a_bore_hole_cuts_datums_cutter() {
    let (m, _) = part(
        "h: Length = 10mm, d: Length = 4mm",
        "return bore_hole(move(cylinder(20mm, h, z), 0mm, 0mm, 2mm), d, z);",
    );
    let feats = &m.components[0].features;
    let FeatureKind::Hole(hole) = &feats.last().expect("feature").kind else {
        panic!("{feats:?}")
    };
    // The cutter spans [z0 − m, z1 + m] with m = max(1, 0.1·h): [1, 13].
    let SketchPlane::Offset { distance, .. } = hole.plane else {
        panic!()
    };
    assert!((value(&m, distance) - 13.0).abs() < 1e-12);
    let HoleExtent::Blind(depth) = hole.extent else {
        panic!()
    };
    assert!((value(&m, depth) - 12.0).abs() < 1e-12);
    assert_eq!(m.arena.display(hole.diameter), "d");
    assert_eq!(hole.tip_angle, None);
    assert_eq!(m.arena.reads(depth).into_iter().collect::<Vec<_>>(), ["h"]);
}

#[test]
fn patterns_are_body_patterns_with_parametric_counts() {
    let (m, _) = part(
        "n: Count = 4, r: Length = 20mm",
        "return fuse(box(60mm, 60mm, 2mm), \
         circular_pattern(cylinder(3mm, 6mm, z), n, r, z), \
         linear_pattern(cylinder(2mm, 1mm, z), n, 3mm, z));",
    );
    let feats = &m.components[0].features;
    let layouts: Vec<&PatternLayout> = feats
        .iter()
        .filter_map(|f| match &f.kind {
            FeatureKind::Pattern { layout, .. } => Some(layout),
            _ => None,
        })
        .collect();
    assert_eq!(layouts.len(), 2);
    let PatternLayout::Circular { count, angle, .. } = layouts[0] else {
        panic!()
    };
    assert_eq!(m.arena.display(*count), "n");
    assert_eq!(value(&m, *angle), std::f64::consts::TAU);
    assert!(matches!(
        layouts[1],
        PatternLayout::Linear {
            direction: Axis::Z,
            ..
        }
    ));
    // The arm: the base moved +X by the radius before it is patterned.
    assert!(feats.iter().any(|f| matches!(&f.kind,
        FeatureKind::Move { motion: Motion::Translate { offset }, .. }
            if m.arena.display(offset[0]) == "r")));
}

#[test]
fn an_arc_sweep_is_a_sweep_and_a_point_path_sweep_is_frozen() {
    let (m, _) = part(
        "br: Length = 30mm",
        "return fuse(sweep(circle_profile(8mm), arc_path(br, 90deg)), \
         move(sweep(circle_profile(2mm), point_path([(0mm, 0mm, 0mm), (0mm, 5mm, 10mm), \
         (0mm, 0mm, 20mm)], (1, 0, 0))), 50mm, 0mm, 0mm));",
    );
    let c = constructs(&m);
    assert_eq!(c[..3], ["sketch", "sketch", "sweep"]);
    assert!(c.contains(&"frozen"), "{c:?}");
    let Curve::Chain { segments, .. } = &sketch(&m, 1).curves[0] else {
        panic!()
    };
    let [Segment::Arc { to, mid, radius }] = segments.as_slice() else {
        panic!()
    };
    assert!((value(&m, to.u) - 30.0).abs() < 1e-9 && (value(&m, to.v) - 30.0).abs() < 1e-9);
    assert!(radius.is_none() && m.arena.reads(mid.u).contains("br"));
}

/// `sweep(circle_profile(2mm), segment_path(<args>))` as a part.
fn path_part(params: &str, path: &str) -> (ParamModel, Vec<datum_core::diag::Diagnostic>) {
    let body = format!("return sweep(circle_profile(2mm), segment_path({path}));");
    part(params, &body)
}

/// The default point with the free parameters `values` changed (mm, degrees).
fn point_of(m: &ParamModel, values: &[(&str, f64)]) -> BTreeMap<String, Quantity> {
    let defaults = m.params.iter().map(|p| (p.name.clone(), p.default));
    let mut point: BTreeMap<String, Quantity> = defaults.collect();
    for &(n, v) in values {
        let q = point.get_mut(n).expect("a parameter");
        q.value = if q.dim == Dimension::Angle {
            v.to_radians()
        } else {
            v
        };
    }
    point
}

/// The chain of path sketch `i`: every point (an arc's mid point, then its end) at `point`.
fn chain_at(m: &ParamModel, i: usize, point: &BTreeMap<String, Quantity>) -> Vec<(f64, f64)> {
    let mut ev = datum_core::param::ExprEval::new(&m.arena, point);
    let [Curve::Chain { start, segments }] = sketch(m, i).curves.as_slice() else {
        panic!("{:?}", sketch(m, i))
    };
    assert_eq!((value(m, start.u), value(m, start.v)), (0.0, 0.0));
    let mut at = |p: &P2| (ev.value(p.u).unwrap().value, ev.value(p.v).unwrap().value);
    let mut out = Vec::new();
    for s in segments {
        match s {
            Segment::Line { to } => out.push(at(to)),
            Segment::Arc { mid, to, radius } => {
                assert!(radius.is_none());
                out.extend([at(mid), at(to)]);
            }
        }
    }
    out
}

fn assert_points(got: &[(f64, f64)], want: &[(f64, f64)]) {
    let close = |(a, b): (&(f64, f64), &(f64, f64))| (a.0 - b.0).hypot(a.1 - b.1) < 1e-9;
    assert!(
        got.len() == want.len() && got.iter().zip(want).all(close),
        "{got:?} vs {want:?}"
    );
}

/// The motions of the part's moves, in order: a turn about Z as its angle's text, a
/// translation as its three.
fn motions(m: &ParamModel) -> Vec<String> {
    let mut out = Vec::new();
    for f in &m.components[0].features {
        match f.kind {
            FeatureKind::Move {
                motion: Motion::Rotate { axis, angle },
                ..
            } => {
                assert_eq!(axis.map(|a| value(m, a)), [0.0, 0.0, 1.0]);
                out.push(format!("turn {}", m.arena.display(angle)));
            }
            FeatureKind::Move {
                motion: Motion::Translate { offset },
                ..
            } => out.push(offset.map(|o| m.arena.display(o)).join(", ")),
            _ => {}
        }
    }
    out
}

const LEVEL: SketchPlane = SketchPlane::Base(BasePlane::XY);
const VERTICAL: SketchPlane = SketchPlane::Base(BasePlane::XZ);

// Value: protects=a sweep along a segment_path is one parametric sweep per planar run, every
// point of its chain an expression of the authored numbers that is right at a moved point too,
// a right turn to the right; fails_when=it freezes again, a point is a constant or a turn's
// sign is lost; why_new=issue #40 (it was frozen); seam=lower_part; no_claim=Fusion itself
#[test]
fn a_level_segment_path_is_one_sweep_of_lines_and_arcs() {
    let path = "(0mm, 0mm, 0mm), 0deg, [path_line(l), path_turn(r, a), path_line(5mm)]";
    let (m, d) = path_part("l: Length = 20mm, r: Length = 10mm, a: Angle = 90deg", path);
    assert!(d.is_empty(), "{d:?}");
    assert_eq!(constructs(&m), ["sketch", "sketch", "sweep"]);
    // The profile: u to the left, v up, normal to the start's +X.
    assert_eq!(sketch(&m, 0).plane, SketchPlane::Base(BasePlane::YZ));
    assert_eq!(sketch(&m, 1).plane, LEVEL);
    let c = 50f64.sqrt();
    assert_points(
        &chain_at(&m, 1, &point_of(&m, &[])),
        &[
            (20.0, 0.0),
            (20.0 + c, 10.0 - c),
            (30.0, 10.0),
            (30.0, 15.0),
        ],
    );
    // Half a turn on 4 mm after 7 mm.
    assert_points(
        &chain_at(
            &m,
            1,
            &point_of(&m, &[("l", 7.0), ("r", 4.0), ("a", 180.0)]),
        ),
        &[(7.0, 0.0), (11.0, 4.0), (7.0, 8.0), (2.0, 8.0)],
    );

    // The same to the right, the sign in the source's expression; a start and a heading.
    let path = "(l, 0mm, 3mm), h, [path_line(l), path_turn(r, -a)]";
    let params = "l: Length = 20mm, r: Length = 10mm, a: Angle = 90deg, h: Angle = 30deg";
    let (m, _) = path_part(params, path);
    assert_eq!(
        constructs(&m),
        ["sketch", "sketch", "sweep", "move", "move"]
    );
    assert_points(
        &chain_at(&m, 1, &point_of(&m, &[("a", 180.0)])),
        &[(20.0, 0.0), (30.0, -10.0), (20.0, -20.0)],
    );
    assert_eq!(motions(&m), ["turn h", "l, 0mm, 3mm"]);
}

#[test]
fn a_climbing_segment_path_is_one_sweep_in_a_vertical_plane() {
    let path = "(0mm, 0mm, 0mm), 90deg, \
                [path_bend(r, a), path_line(l), path_bend(r, -a), path_line(6mm)]";
    let (m, d) = path_part("r: Length = 10mm, a: Angle = 60deg, l: Length = 8mm", path);
    assert!(d.is_empty(), "{d:?}");
    assert_eq!(constructs(&m), ["sketch", "sketch", "sweep", "move"]);
    assert_eq!(sketch(&m, 0).plane, SketchPlane::Base(BasePlane::YZ));
    assert_eq!(sketch(&m, 1).plane, VERTICAL);
    for (a, l) in [(60f64, 8.0), (30.0, 21.0)] {
        let (s, c) = a.to_radians().sin_cos();
        let (sh, ch) = (a / 2.0).to_radians().sin_cos();
        let up = (10.0 * s, 10.0 * (1.0 - c));
        let line = (up.0 + l * c, up.1 + l * s);
        let top = (line.0 + up.0, line.1 + up.1);
        assert_points(
            &chain_at(&m, 1, &point_of(&m, &[("a", a), ("l", l)])),
            &[
                (10.0 * sh, 10.0 * (1.0 - ch)),
                up,
                line,
                (line.0 + 10.0 * (s - sh), line.1 + 10.0 * (ch - c)),
                top,
                (top.0 + 6.0, top.1),
            ],
        );
    }
    // Bent back by the same angle, the last line is level whatever the angle: one height.
    let [Curve::Chain { segments, .. }] = sketch(&m, 1).curves.as_slice() else {
        panic!()
    };
    let [.., Segment::Arc { to: a, .. }, Segment::Line { to: b }] = segments.as_slice() else {
        panic!("{segments:?}")
    };
    assert_eq!(a.v, b.v);
}

#[test]
fn a_segment_path_that_turns_and_climbs_is_one_sweep_per_planar_run() {
    let path = "(0mm, 0mm, 0mm), 0deg, [path_line(l), path_turn(10mm, a), \
                path_bend(10mm, up), path_line(l), path_bend(10mm, -up), path_turn(12mm, -90deg)]";
    let params = "l: Length = 20mm, a: Angle = 90deg, up: Angle = 30deg";
    let (m, d) = path_part(params, path);
    assert!(d.is_empty(), "{d:?}");
    assert_eq!(
        constructs(&m),
        [
            "sketch", "sketch", "sweep", // level, at the origin
            "sketch", "sketch", "sweep", "move", "move", // up
            "sketch", "sketch", "sweep", "move", "move", // level again
            "combine",
        ]
    );
    let planes = [1, 4, 9].map(|i| sketch(&m, i).plane);
    assert_eq!(planes, [LEVEL, VERTICAL, LEVEL]);
    let moves = motions(&m);
    assert_eq!((moves[0].as_str(), moves[2].as_str()), ("turn a", "turn a"));
    // Where the last run starts, at a moved point: 5 mm and half a turn on 10 mm, then back
    // by the climb: 60 deg up and down on 10 mm round 5 mm of slope.
    let FeatureKind::Move {
        motion: Motion::Translate { offset },
        ..
    } = m.components[0].features[12].kind
    else {
        panic!()
    };
    let point = point_of(&m, &[("l", 5.0), ("a", 180.0), ("up", 60.0)]);
    let mut ev = datum_core::param::ExprEval::new(&m.arena, &point);
    let got = offset.map(|o| ev.value(o).unwrap().value);
    let (s, c) = 60f64.to_radians().sin_cos();
    let want = [5.0 - (20.0 * s + 5.0 * c), 20.0, 20.0 * (1.0 - c) + 5.0 * s];
    let off = (0..3).map(|i| (got[i] - want[i]).abs()).fold(0.0, f64::max);
    assert!(off < 1e-9, "{got:?} vs {want:?}");
    // One body, named after the part.
    let FeatureKind::Combine { target, tools, .. } = &m.components[0].features[13].kind else {
        panic!()
    };
    assert_eq!((target.0, tools.len()), (0, 2));
    assert_eq!(m.components[0].bodies[0], "p");
}

// Value: protects=a parameter that would make the exported sketches another path than datum's
// (a turn the other way or round past itself, a line backwards, a climb that ends off level
// ground or past datum's 89 degrees) is refused by a guard; fails_when=the model evaluates as valid there and the
// scripts build it; seam=PartLowerer::hold; no_claim=what datum's kernel refuses there
#[test]
fn a_segment_path_guards_the_form_it_was_exported_in() {
    let path = "(0mm, 0mm, 0mm), 0deg, [path_line(l), path_turn(r, a), path_bend(10mm, up), \
                path_bend(10mm, -down), path_turn(10mm, -90deg)]";
    let params = "l: Length = 20mm, r: Length = 10mm, a: Angle = 90deg, up: Angle = 30deg, \
                  down: Angle = 30deg";
    let (m, _) = path_part(params, path);
    let valid = |values: &[(&str, f64)]| m.evaluate(&point_of(&m, values)).is_valid();
    assert!(valid(&[]));
    assert!(valid(&[
        ("l", 1.0),
        ("a", 359.0),
        ("up", 80.0),
        ("down", 80.0)
    ]));
    for broken in [
        vec![("l", -1.0)],
        vec![("r", 0.0)],
        vec![("a", -90.0)],
        vec![("a", 360.0)],
        vec![("up", 40.0)],
        vec![("up", 89.0), ("down", 89.0)],
        vec![("up", -30.0), ("down", -30.0)],
    ] {
        assert!(!valid(&broken), "{broken:?}");
    }
    assert_eq!(m.guards.len(), 9, "{:?}", m.guards);
    // A path no parameter moves needs none, and a body frozen around the sweep drops its own.
    let (m, _) = path_part(
        "",
        "(0mm, 0mm, 0mm), 0deg, [path_line(5mm), path_turn(9mm, 90deg)]",
    );
    assert!(m.guards.is_empty(), "{:?}", m.guards);
    let sweep = "sweep(circle_profile(2mm), \
                 segment_path((0mm, 0mm, 0mm), 0deg, [path_line(l), path_turn(9mm, 90deg)]))";
    for (body, want, guards) in [
        (sweep.to_string(), vec!["sketch", "sketch", "sweep"], 1),
        (
            format!("cut(union({sweep}, box(1mm, 1mm, 1mm)), box(2mm, 2mm, 2mm))"),
            vec!["frozen"],
            0,
        ),
    ] {
        let (m, _) = part("l: Length = 20mm", &format!("return {body};"));
        assert_eq!(constructs(&m), want);
        assert_eq!(m.guards.len(), guards, "{:?}", m.guards);
    }
}

#[test]
fn a_segment_path_no_sketch_curve_is_exactly_is_frozen_with_its_reason() {
    let reason = |params: &str, path: &str| {
        let (m, _) = part(
            params,
            &format!("return sweep(circle_profile(2mm), {path});"),
        );
        match m.components[0].features.as_slice() {
            [Feature {
                kind: FeatureKind::Frozen(f),
                ..
            }] => f.reason.clone(),
            other => panic!("{other:?}"),
        }
    };
    let segments = |s: &str| format!("segment_path((0mm, 0mm, 0mm), 0deg, [{s}])");
    let cases = [
        (
            segments("path_line(l), path_turn(20mm, 90deg, 5mm)"),
            "the transition of segment 1 of its path is a clothoid",
        ),
        // No transition now, but the parameter can make one.
        (
            segments("path_line(l), path_bend(20mm, 40deg, t)"),
            "the transition of segment 1 of its path is 0 now but follows a parameter",
        ),
        (
            segments("path_turn(l, 360deg)"),
            "segment 0 of its path is a full turn",
        ),
        (
            format!("sub_path({}, 1mm, l)", segments("path_line(30mm)")),
            "a sub_path is cut out of its segment_path by arc length",
        ),
        (
            "point_path([(0mm, 0mm, 0mm), (0mm, 5mm, 10mm), (0mm, 0mm, l)], (1, 0, 0))".into(),
            "a point-path sweep has no exact parametric sweep",
        ),
        (
            segments(&vec!["path_line(l), path_turn(20mm, a / 40)"; 30].join(", ")),
            "its path is too long for one sketch of a script (planar run 0:",
        ),
    ];
    for (path, want) in cases {
        let why = reason("l: Length = 20mm, t: Length = 0mm, a: Angle = 90deg", &path);
        assert!(why.starts_with(want), "{path}: {why}");
    }
    // A transition written as zero is none.
    let (m, _) = path_part("", "(0mm, 0mm, 0mm), 0deg, [path_turn(20mm, 90deg, 0mm)]");
    assert_eq!(constructs(&m), ["sketch", "sketch", "sweep"]);
}

#[test]
fn a_cut_opt_is_a_cut_when_its_tool_is_not_known_to_miss() {
    // The stub measures nothing: datum keeps the cut then (the hit path).
    let (m, _) = part(
        "",
        "return cut_opt(box(10mm, 10mm, 10mm), box(2mm, 2mm, 20mm));",
    );
    assert_eq!(constructs(&m), ["primitive", "primitive", "combine"]);
}

#[test]
fn a_gear_is_frozen_and_the_move_of_it_stays_parametric() {
    let (m, d) = part(
        "dx: Length = 40mm",
        "return move(spur_gear(2mm, 17, 20deg, 5mm), dx, 0mm, 0mm);",
    );
    assert_eq!(constructs(&m), ["frozen", "move"]);
    assert!(d.is_empty(), "the gear follows no parameter: {d:?}");
    assert_eq!(m.components[0].bodies, ["p"]);
}

// ---- Fusion: groups (unions, patterns, disjoint fuses) as combine tools and moved -------
// Fusion splits a combine's result per lump (a join of bodies that do not touch is SEVERAL
// bodies, measured 2026-12-02) and a slot holds every one of them: each body slot the
// script makes is re-taken from the combine / pattern that changed it, so a later move,
// cut or stage acts on all of it — never on its first body only.

/// The Fusion script of part `p` alone (built in the root).
fn fusion_script(params: &str, body: &str) -> String {
    let (m, _) = part(params, body);
    let opts = crate::target::EmitOptions {
        stem: "p".into(),
        scope: crate::target::Scope::Component(ComponentId(0)),
        report: true,
        parameters: None,
    };
    let files = crate::targets::fusion::emit_calls_with(&m, &opts, usize::MAX, None, false)
        .expect("emitted");
    files.into_iter().map(|f| f.contents).collect()
}

// Value: protects=Fusion sweeps along EVERY curve of a run's chain, in order, in the component
// the sketch is in; fails_when=the path is made from the first curve alone; seam=Fusion writer;
// no_claim=Fusion itself (the script was never run there)
#[test]
fn a_chain_of_several_curves_is_one_path_through_all_of_them() {
    use crate::target::{EmitOptions, ParamTarget, Scope};
    let path = "(0mm, 0mm, 0mm), 0deg, [path_line(l), path_turn(9mm, a), path_line(l)]";
    let (m, _) = path_part("l: Length = 20mm, a: Angle = 90deg", path);
    // Alone the part is built in the root; placed twice, in its own component.
    let mut placed = m.clone();
    let zero = placed.arena.constant(Quantity::mm(0.0)).unwrap();
    for name in ["a", "b"] {
        placed.occurrences.push(Occurrence {
            name: name.into(),
            component: ComponentId(0),
            placement: Placement {
                rotation: Rotation::Identity,
                translation: [zero; 3],
            },
        });
    }
    for (model, scope, component) in [
        (&m, Scope::Component(ComponentId(0)), "root"),
        (&placed, Scope::Assembly, "c0"),
    ] {
        let opts = EmitOptions {
            scope,
            ..EmitOptions::default()
        };
        let files = crate::targets::fusion::FusionTarget.emit(model, &opts);
        let ts = files.expect("emitted").remove(0).contents;
        let chain = "[['L', 20, 0, '{l}', ''], ['A', ";
        for (head, tail) in [
            (
                "const k0_1 = chain(s0_1, [0, 0, '', ''], ",
                chain.to_string(),
            ),
            ("const pa0_1 = ", format!("pathOf({component}, k0_1);")),
            (
                "const f0_2 = ",
                format!("sweep({component}, profileOf(s0_0, 1), pa0_1, 0, null, null);"),
            ),
        ] {
            assert!(line_of(&ts, head).contains(&tail), "{}", line_of(&ts, head));
        }
        assert!(ts.contains("function pathOf("));
    }
    // What the form depends on is checked by the script.
    let ts = fusion_script(
        "a: Angle = 90deg",
        "return sweep(circle_profile(2mm), \
         segment_path((0mm, 0mm, 0mm), 0deg, [path_turn(9mm, a)]));",
    );
    // (A script lets two sides within 1e-6 of each other pass: its bounds lie before the limits.)
    let guards = line_of(&ts, "const GUARDS: any[][] = ");
    for bound in ["'>', '0.001 deg',", "'<', '359.999 deg',"] {
        assert!(guards.contains(&format!("['{{a}}', {bound}")), "{guards}");
    }
    // The side of its axis a point is pinned to is the side it is drawn on, also where rounding
    // leaves a zero just below 0 (a U-turn that comes back flush: a later change of its length
    // went the other way).
    assert!(ts.contains("Math.abs(c) < 1e-9 ? 0.01 * k"));
    for axis in ["xn > -1e-9 ? X(xe", "yn > -1e-9 ? X(ye"] {
        assert!(ts.contains(axis), "{axis}");
    }
}

/// Part `p` as a DOCUMENTS export writes it (its free parameters read from a parameters
/// document, minified): its scripts and their STRUCTURE — what `datum fusion-push` compares
/// to update a saved document in place or rebuild it (FUSION.md §14.1), with the export's
/// volatile identities and the part's own quoted name taken out, as the export does.
pub(super) fn documents_part(params: &str, body: &str) -> (Vec<String>, String) {
    use crate::targets::fusion::{emit_calls_with, export_identity, sync, MAX_CALL_BYTES};
    let (m, _) = part(params, body);
    let opts = crate::target::EmitOptions {
        stem: "x.p.fusion".into(),
        scope: crate::target::Scope::Component(ComponentId(0)),
        report: true,
        parameters: Some("x.fusion (assembly) 0123456789abcdef".into()),
    };
    let files = emit_calls_with(&m, &opts, MAX_CALL_BYTES, None, true).expect("emitted");
    let identity = export_identity(&m, &opts.stem, &opts.scope);
    let volatile = [
        identity.as_str(),
        "x.fusion (assembly) 0123456789abcdef",
        "`p`",
        "'p'",
        "\"p\"",
    ];
    let texts: Vec<String> = files.into_iter().map(|f| f.contents).collect();
    let t: Vec<&str> = texts.iter().map(String::as_str).collect();
    let st = sync::structure_masking(&t, &volatile, &sync::site_strings(&m, Some(ComponentId(0))));
    (texts, st)
}

// Value: protects=a CONSTANT of a part moved in datum (the pocket box placed by `prismAt` at
// 5 mm → 15 mm) changes the part's structure, so `fusion-push` REBUILDS its document — a
// value-only update keeps the old pocket and checkPart (solids, volume, area, box) cannot see
// it; a parameter's value alone still keeps the structure (an update); fails_when=the
// structure masks every number again; why_new=pre-merge review: the pocket was an update;
// seam=lowering + Fusion writer + sync::structure_masking; no_claim=Fusion itself
#[test]
fn a_moved_constant_pocket_is_another_structure_and_a_parameter_value_is_not() {
    let pocket = |x: &str| {
        documents_part(
            "",
            &format!(
                "return cut(box(40mm, 40mm, 5mm), move(box(5mm, 5mm, 10mm), {x}, 5mm, -1mm));"
            ),
        )
    };
    let ((a, sa), (_, sb)) = (pocket("5mm"), pocket("15mm"));
    assert_ne!(sa, sb, "the pocket moved 5 mm → 15 mm: a rebuild");
    let main = a.last().expect("main script");
    assert!(
        main.contains("prismAt("),
        "the pocket is placed at its pose: {main}"
    );
    // The scripts parse: datum's helpers are no structure, the build is.
    let text = crate::targets::fusion::sync::structure_text(main);
    assert!(
        !text.contains("function prismAt(") && text.contains("prismAt("),
        "{text}"
    );
    // Only a parameter's value: the same structure (an update).
    let plate = |w: &str| {
        documents_part(
            &format!("w: Length = {w}"),
            "return cut(box(w, 40mm, 5mm), move(box(5mm, 5mm, 10mm), 5mm, 5mm, -1mm));",
        )
        .1
    };
    assert_eq!(plate("40mm"), plate("50mm"));
}

// Value: protects=a body moved by a parameter is BUILT at its place — its start (or its
// sketch's coordinates) follows the parameter, no move feature is left — and a sketch laid on
// another plane by a constant turn keeps that turn in the part's structure (the numbers of a
// sketch's frame are masked: 90° → 270° would be a value update on the old geometry);
// fails_when=the offset is written as the export's number, or the axes are not; seam=lowering +
// fold.rs + Fusion writer + sync::structure_masking; no_claim=Fusion itself
#[test]
fn a_body_moved_by_a_parameter_is_built_at_its_place() {
    let part = |ret: &str| {
        let (scripts, structure) = documents_part("w: Length = 40mm", ret);
        let main = scripts.last().expect("main script").clone();
        // (the script is minified: its quotes and spaces read the same here)
        let run = main.split("function run()").nth(1).expect("run");
        (run.replace('`', "'").replace(' ', ""), structure)
    };
    // up by the parameter: a fixed footprint, its start driven
    let (run, _) = part("return move(box(10mm, 5mm, 3mm), 2mm, 3mm, w);");
    assert!(run.contains("[2,3,12,3,12,8,2,8],null,'{w}',3)"), "{run}");
    assert!(!run.contains("translate("), "{run}");
    // aside by it: the corner is dimensioned
    let (run, _) = part("return move(box(10mm, 5mm, 3mm), w + 2mm, 3mm, 0mm);");
    assert!(run.contains(",42,3,10,5,'{w}+2mm','3mm',"), "{run}");
    assert!(!run.contains("translate("), "{run}");
    // laid on its side: the sketch on another plane, the way it is turned in the structure
    let turned = |a: &str| {
        part(&format!(
            "return rotate(box(w, 5mm, 3mm), 1.0, 0.0, 0.0, {a});"
        ))
    };
    let ((one, s1), (other, s2)) = (turned("90deg"), turned("270deg"));
    for (run, axes) in [(&one, "'+x+z'"), (&other, "'+x-z'")] {
        assert!(
            run.contains("xZConstructionPlane") && run.contains(axes),
            "{run}"
        );
        assert!(!run.contains("rotate(") && !run.contains("moveM("), "{run}");
    }
    assert_ne!(s1, s2);
}

// Value: protects=a parameter that moves a KEYED face or edge — the shell's open top at (w/2,
// d/2, h), the vertical edges a fillet rounds at x = w — keeps the part's STRUCTURE, so
// `fusion-push` UPDATES its document in place (every face an outside joint holds kept; Fusion's
// topology naming carries the picked entity, FUSION.md §5), while ANOTHER edge picked (the same
// direction, the other side of a symmetric box: volume, area and box equal, so no update check
// could see it) is still a rebuild; fails_when=the key point is structure again (every keyed
// fillet / chamfer / shell rebuilt by a parameter change) or it is masked without the
// expressions it follows; why_new=fix-check review of ae8157f; seam=lowering + Fusion writer +
// sync::structure_masking; no_claim=Fusion itself
#[test]
fn a_keyed_face_or_edge_a_parameter_moves_is_no_structure_but_another_one_is() {
    let shell = |w: &str| {
        documents_part(
            &format!("w: Length = {w}"),
            "let t = box(w, 30mm, 20mm);\n    return shell(t, t.face_top, 2mm);",
        )
    };
    let ((a, sa), (_, sb)) = (shell("40mm"), shell("50mm"));
    assert_eq!(sa, sb, "the shell's open face moved with w: an update");
    let main = a.last().expect("main script");
    assert!(main.contains("faceByKey("), "{main}");
    let round = |w: &str, edges: &str| {
        documents_part(
            &format!("w: Length = {w}, r: Length = 2mm"),
            &format!("let b = box(w, 30mm, 10mm);\n    return fillet_edges({edges}, r);"),
        )
    };
    let st = |w: &str, edges: &str| round(w, edges).1;
    let all = "b.edge_vertical";
    assert_eq!(
        st("40mm", all),
        st("50mm", all),
        "the rounded edges moved with w"
    );
    let (xmin, xmax) = (
        "edge_between(b.face_top, b.face_xmin)",
        "edge_between(b.face_top, b.face_xmax)",
    );
    assert_eq!(st("40mm", xmax), st("50mm", xmax));
    assert_ne!(
        st("40mm", xmin),
        st("40mm", xmax),
        "another edge of the same direction: a rebuild"
    );
    let main = round("40mm", all).0.pop().expect("main script");
    assert!(main.contains("edgeByKey("), "{main}");
}

/// The line of `s` (trimmed) that starts with `head`.
fn line_of<'s>(s: &'s str, head: &str) -> &'s str {
    s.lines()
        .map(str::trim)
        .find(|l| l.starts_with(head))
        .unwrap_or_else(|| panic!("no line `{head}…` in\n{s}"))
}

/// The position of the line of `s` that contains `needle`.
fn at_line(s: &str, needle: &str) -> usize {
    s.lines()
        .position(|l| l.contains(needle))
        .unwrap_or_else(|| panic!("no `{needle}` in\n{s}"))
}

#[test]
fn a_cut_by_a_union_of_boxes_takes_every_box_and_keeps_every_piece() {
    let cut_by = |second: &str| {
        fusion_script(
            "",
            &format!(
                "return cut(box(40mm, 40mm, 5mm), union(move(box(5mm, 5mm, 10mm), 5mm, 5mm, \
                 -1mm), move(box(5mm, 5mm, {second}), 25mm, 25mm, -1mm)));"
            ),
        )
    };
    // Two alike are one feature with a body each, in the first one's slot (fold.rs).
    let s = cut_by("10mm");
    let feet = "[[5, 5, 10, 5, 10, 10, 5, 10], [25, 25, 30, 25, 30, 30, 25, 30]], -1, 10);";
    assert!(line_of(&s, "b0_1 = prismsAt(root, ").ends_with(feet), "{s}");
    assert!(s.contains("combine(root, b0_0, b0_1, 2, false)"), "{s}");
    let s = cut_by("11mm");
    // The cut takes BOTH boxes, and its result is the target slot again — every body of it.
    let cut = line_of(&s, "b0_0 = named(combine(root, b0_0, ");
    assert!(cut.contains("[...b0_1, ...b0_2], 2, false)"), "{cut}");
    assert!(cut.ends_with(", 'p');"), "{cut}");
    // No feature reads only the first body of a slot.
    assert!(!s.contains("b0_0[0]") && !s.contains("b0_1[0]"), "{s}");
    // The combine helper keeps every body the feature leaves (and none of a kept tool).
    assert!(s.contains("for (const b of bodiesOf(f)) if (!tool[b.entityToken]) out.push(b);"));
}

#[test]
fn a_fuse_of_parts_that_do_not_touch_is_moved_whole() {
    let s = fusion_script(
        "dz: Length = 10mm",
        "return move(fuse(box(5mm, 5mm, 5mm), move(box(5mm, 5mm, 5mm), 20mm, 0mm, 0mm)), \
         0mm, 0mm, dz);",
    );
    // The join re-takes the slot (Fusion leaves two bodies) BEFORE the move moves it.
    let join = at_line(&s, "b0_0 = named(combine(root, b0_0, b0_1, 1, false)");
    let mv = at_line(&s, "= translate(root, b0_0, '0 mm', '0 mm', '{dz}');");
    assert!(join < mv, "{s}");
    // A slot of several bodies joins them all into its first.
    assert!(s.contains("ts = [targets[0]]; tl = targets.slice(1).concat(tools);"));
}

#[test]
fn a_cut_by_a_pattern_of_copies_takes_every_copy() {
    let s = fusion_script(
        "n: Count = 4",
        "return cut(box(10mm, 10mm, 60mm), move(linear_pattern(cylinder(3mm, 4mm, z), n, 10mm, z), \
         5mm, 5mm, 5mm));",
    );
    // The pattern's copies join the slot under its name; the move and the cut take them all.
    let pat = line_of(&s, "b0_1 = named(uniqueBodies(b0_1.concat(bodiesOf(");
    assert!(pat.contains("), 'cylinder"), "{pat}");
    let mv = at_line(&s, "= translate(root, b0_1, '5 mm', '5 mm', '5 mm');");
    let cut = at_line(&s, "b0_0 = named(combine(root, b0_0, b0_1, 2, false)");
    assert!(
        at_line(&s, "b0_1 = named(uniqueBodies(") < mv && mv < cut,
        "{s}"
    );
}

#[test]
fn a_group_that_crosses_a_stage_boundary_is_taken_back_whole() {
    // Forty cutters fused into one group (bodies that do not touch: several in Fusion),
    // then cut: too large for one call, so the group crosses into a later stage.
    let cutters: Vec<String> = (0..40)
        .map(|k| {
            format!(
                "move(cylinder(2mm, 10mm, z), {}mm, {}mm, -1mm)",
                5 + (k % 8) * 10,
                5 + (k / 8) * 10
            )
        })
        .collect();
    let (m, _) = part(
        "",
        &format!(
            "let holes = fuse({});\n    return cut(box(90mm, 60mm, 5mm), holes);",
            cutters.join(", ")
        ),
    );
    let opts = crate::target::EmitOptions {
        stem: "p".into(),
        scope: crate::target::Scope::Component(ComponentId(0)),
        report: true,
        parameters: None,
    };
    let one = crate::targets::fusion::emit_calls_with(&m, &opts, usize::MAX, None, false)
        .expect("one")[0]
        .contents
        .len();
    let files =
        crate::targets::fusion::emit_calls_with(&m, &opts, one / 2, None, false).expect("staged");
    assert!(files.len() >= 2, "{}", files.len());
    let last = &files.last().expect("main").contents;
    // The stage that cuts takes the fused group back by its name — EVERY body of it: the
    // exact name and the numbered ones (`cylinder_1 (1)`, …), in order.
    let group = m.components[0].bodies[1].clone();
    let staged: Vec<&String> = files.iter().map(|f| &f.contents).collect();
    let taker = staged
        .iter()
        .find(|s| s.contains(&format!("let b0_1: BRepBody[] = BN(root, '{group}');")))
        .unwrap_or_else(|| panic!("no stage takes `{group}` back: {staged:#?}"));
    assert!(
        taker.contains("return r.concat(m.map((x) => x[1]));"),
        "{taker}"
    );
    assert!(taker.contains("b0_0 = named(combine(root, b0_0, b0_1, 2, false)"));
    assert!(last.contains("report({") && staged.iter().any(|s| s.contains("upright(root);")));
}

#[test]
fn every_part_is_turned_upright_once_and_checked_against_datum() {
    let s = fusion_script("", "return box(10mm, 20mm, 30mm);");
    // One turn, after the whole timeline, before the checks.
    assert_eq!(s.matches("upright(root);").count(), 1);
    assert!(at_line(&s, "upright(root);") < at_line(&s, "DESIGN.computeAll();"));
    // The stub backend measures nothing: no check, said in the header.
    assert!(s.contains("NOT checked against datum's geometry"), "{s}");
}
