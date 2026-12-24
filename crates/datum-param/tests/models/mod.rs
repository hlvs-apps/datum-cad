//! Hand-built [`ParamModel`]s: each mirrors a datum source (the spike probe, or a file of
//! `tests/acceptance/`) in datum's own frames — what the IR lowering will produce. Shared
//! by the golden snapshots and the Fusion acceptance runs.
#![allow(dead_code)]

use datum_core::text::{LetterSource, PlacedLetter, Technical};
use datum_param::model::*;

pub fn mm(v: f64) -> Quantity {
    Quantity::mm(v)
}

pub fn deg(v: f64) -> Quantity {
    Quantity::rad(v.to_radians())
}

fn params(b: &mut ModelBuilder, ps: &[(&str, Quantity)]) {
    for (n, q) in ps {
        b.param(n, *q).unwrap();
    }
}

fn one(b: &mut ModelBuilder, c: ComponentId, name: &str) {
    let id = b.identity().unwrap();
    b.occurrence(None, name, c, id);
}

fn xy() -> SketchPlane {
    SketchPlane::Base(BasePlane::XY)
}

fn rect(b: &mut ModelBuilder, u: &str, v: &str, w: &str, h: &str) -> Curve {
    Curve::Rect {
        corner: b.p2(u, v).unwrap(),
        width: b.e(w).unwrap(),
        height: b.e(h).unwrap(),
    }
}

/// The four vertical corner edges of a `w × d × t` box at mid height.
fn vertical_edges(b: &mut ModelBuilder) -> EdgeSelection {
    let mut keys = Vec::new();
    for (x, y) in [("0mm", "0mm"), ("w", "0mm"), ("w", "d"), ("0mm", "d")] {
        keys.push(EdgeKey {
            point: b.v3(x, y, "t / 2").unwrap(),
            direction: b.v3("0", "0", "1").unwrap(),
        });
    }
    EdgeSelection::Keys(keys)
}

const PROBE_PARAMS: [(&str, f64); 8] = [
    ("w", 60.0),
    ("d", 40.0),
    ("t", 8.0),
    ("r", 4.0),
    ("hole_d", 10.0),
    ("pocket_l", 18.0),
    ("pocket_w", 20.0),
    ("pocket_depth", 3.0),
];

fn probe_params(b: &mut ModelBuilder) {
    for (n, v) in PROBE_PARAMS {
        b.param(n, mm(v)).unwrap();
    }
    b.guard("hole_d", CmpOp::Lt, "d").unwrap();
    b.guard("pocket_w", CmpOp::Lt, "d").unwrap();
    b.guard("pocket_depth", CmpOp::Lt, "t").unwrap();
    b.guard("pocket_depth", CmpOp::Gt, "0mm").unwrap();
}

/// `docs/targets/fusion/spike/probe.datum` the way the spike's `12-roundtrip.ts` built it:
/// a sketched plate, keyed vertical fillets, a through Hole feature, a pocket cut from the
/// top plane.
pub fn probe() -> ParamModel {
    let mut b = ModelBuilder::new("probe_plate");
    probe_params(&mut b);
    let c = b.component("probe_plate", ComponentRole::Made);
    let plate = b.body(c, "probe_plate");
    let r = rect(&mut b, "0mm", "0mm", "w", "d");
    let sk = b.sketch(c, "plate", xy(), vec![r]);
    let t = b.e("t").unwrap();
    b.feature(
        c,
        "plate extrude",
        FeatureKind::Extrude {
            profile: sk,
            distance: t,
            direction: ExtentDirection::Positive,
            op: BodyOp::New(plate),
        },
    );
    let edges = vertical_edges(&mut b);
    let radius = b.e("r").unwrap();
    b.feature(
        c,
        "round corners",
        FeatureKind::Fillet {
            body: plate,
            edges,
            radius,
        },
    );
    let top = SketchPlane::Offset {
        base: BasePlane::XY,
        distance: t,
    };
    let at = b.p2("w / 4", "d / 2").unwrap();
    let diameter = b.e("hole_d").unwrap();
    b.feature(
        c,
        "through hole",
        FeatureKind::Hole(Hole {
            body: plate,
            plane: top,
            at,
            diameter,
            extent: HoleExtent::Through,
            kind: HoleKind::Simple,
            tip_angle: None,
        }),
    );
    let pr = rect(
        &mut b,
        "w / 2",
        "(d - pocket_w) / 2",
        "pocket_l",
        "pocket_w",
    );
    let psk = b.sketch(c, "pocket", top, vec![pr]);
    let depth = b.e("pocket_depth").unwrap();
    b.feature(
        c,
        "pocket cut",
        FeatureKind::Extrude {
            profile: psk,
            distance: depth,
            direction: ExtentDirection::Negative,
            op: BodyOp::Cut(plate),
        },
    );
    one(&mut b, c, "probe_plate");
    b.finish().unwrap()
}

/// The same probe in datum's IR structure: primitives, moves and combines (what a
/// lowering of `cut(cut(fillet_edges(box), move(cylinder)), move(box))` gives).
pub fn probe_primitives() -> ParamModel {
    let mut b = ModelBuilder::new("probe_plate");
    probe_params(&mut b);
    let c = b.component("probe_plate", ComponentRole::Made);
    let plate = b.body(c, "probe_plate");
    let hole = b.body(c, "hole tool");
    let pocket = b.body(c, "pocket tool");
    let shape = Primitive::Box {
        x: b.e("w").unwrap(),
        y: b.e("d").unwrap(),
        z: b.e("t").unwrap(),
    };
    b.feature(c, "plate", FeatureKind::Primitive { shape, body: plate });
    let edges = vertical_edges(&mut b);
    let radius = b.e("r").unwrap();
    b.feature(
        c,
        "round corners",
        FeatureKind::Fillet {
            body: plate,
            edges,
            radius,
        },
    );
    let shape = Primitive::Cylinder {
        diameter: b.e("hole_d").unwrap(),
        height: b.e("t + 2mm").unwrap(),
    };
    b.feature(
        c,
        "hole cylinder",
        FeatureKind::Primitive { shape, body: hole },
    );
    let offset = b.v3("w / 4", "d / 2", "-1mm").unwrap();
    b.feature(
        c,
        "place hole",
        FeatureKind::Move {
            bodies: vec![hole],
            motion: Motion::Translate { offset },
        },
    );
    b.feature(
        c,
        "cut hole",
        FeatureKind::Combine {
            target: plate,
            tools: vec![hole],
            op: CombineOp::Cut,
            keep_tools: false,
        },
    );
    let shape = Primitive::Box {
        x: b.e("pocket_l").unwrap(),
        y: b.e("pocket_w").unwrap(),
        z: b.e("pocket_depth + 1mm").unwrap(),
    };
    b.feature(
        c,
        "pocket box",
        FeatureKind::Primitive {
            shape,
            body: pocket,
        },
    );
    let offset = b
        .v3("w / 2", "(d - pocket_w) / 2", "t - pocket_depth")
        .unwrap();
    b.feature(
        c,
        "place pocket",
        FeatureKind::Move {
            bodies: vec![pocket],
            motion: Motion::Translate { offset },
        },
    );
    b.feature(
        c,
        "cut pocket",
        FeatureKind::Combine {
            target: plate,
            tools: vec![pocket],
            op: CombineOp::Cut,
            keep_tools: false,
        },
    );
    one(&mut b, c, "probe_plate");
    b.finish().unwrap()
}

/// `tests/acceptance/revolve.datum`: a section on XZ (u = radius, v = height) about +Z.
pub fn revolve() -> ParamModel {
    let mut b = ModelBuilder::new("ring");
    params(
        &mut b,
        &[
            ("ri", mm(10.0)),
            ("ro", mm(18.0)),
            ("h", mm(6.0)),
            ("a", deg(270.0)),
        ],
    );
    b.guard("ri", CmpOp::Lt, "ro").unwrap();
    let c = b.component("ring", ComponentRole::Made);
    let body = b.body(c, "ring");
    let vertices = vec![
        b.p2("ri", "0mm").unwrap(),
        b.p2("ro", "0mm").unwrap(),
        b.p2("ro", "h").unwrap(),
        b.p2("ri", "h").unwrap(),
    ];
    let sk = b.sketch(
        c,
        "section",
        SketchPlane::Base(BasePlane::XZ),
        vec![Curve::Polygon { vertices }],
    );
    let angle = b.e("a").unwrap();
    b.feature(
        c,
        "revolve",
        FeatureKind::Revolve {
            profile: sk,
            axis: Axis::Z,
            angle,
            op: BodyOp::New(body),
        },
    );
    one(&mut b, c, "ring");
    b.finish().unwrap()
}

/// `tests/acceptance/sweep.datum`: datum's `arc_path(r, a)` starts at the origin heading
/// +Z and bends toward +X (centre (r, 0, 0)) in the XZ plane; the section is normal to
/// the path at its start.
pub fn sweep() -> ParamModel {
    let mut b = ModelBuilder::new("elbow");
    params(
        &mut b,
        &[
            ("pipe_d", mm(6.0)),
            ("bend_r", mm(30.0)),
            ("bend", deg(90.0)),
        ],
    );
    let c = b.component("elbow", ComponentRole::Made);
    let body = b.body(c, "elbow");
    let start = b.p2("0mm", "0mm").unwrap();
    let mid = b
        .p2("bend_r - bend_r * cos(bend / 2)", "bend_r * sin(bend / 2)")
        .unwrap();
    let to = b
        .p2("bend_r - bend_r * cos(bend)", "bend_r * sin(bend)")
        .unwrap();
    let radius = Some(b.e("bend_r").unwrap());
    let path = b.sketch(
        c,
        "path",
        SketchPlane::Base(BasePlane::XZ),
        vec![Curve::Chain {
            start,
            segments: vec![Segment::Arc { mid, to, radius }],
        }],
    );
    let center = b.p2("0mm", "0mm").unwrap();
    let diameter = b.e("pipe_d").unwrap();
    let prof = b.sketch(
        c,
        "section",
        SketchPlane::PathStart { path },
        vec![Curve::Circle { center, diameter }],
    );
    b.feature(
        c,
        "sweep",
        FeatureKind::Sweep {
            profile: prof,
            path,
            op: BodyOp::New(body),
        },
    );
    one(&mut b, c, "elbow");
    b.finish().unwrap()
}

/// `tests/acceptance/loft.datum`: a centred rectangle at z = 0 to a circle at z = loft_h.
pub fn loft() -> ParamModel {
    let mut b = ModelBuilder::new("transition");
    params(
        &mut b,
        &[
            ("lw", mm(40.0)),
            ("lh", mm(20.0)),
            ("ld", mm(15.0)),
            ("loft_h", mm(30.0)),
        ],
    );
    let c = b.component("transition", ComponentRole::Made);
    let body = b.body(c, "transition");
    let r = rect(&mut b, "-lw / 2", "-lh / 2", "lw", "lh");
    let s0 = b.sketch(c, "bottom", xy(), vec![r]);
    let distance = b.e("loft_h").unwrap();
    let center = b.p2("0mm", "0mm").unwrap();
    let diameter = b.e("ld").unwrap();
    let s1 = b.sketch(
        c,
        "top",
        SketchPlane::Offset {
            base: BasePlane::XY,
            distance,
        },
        vec![Curve::Circle { center, diameter }],
    );
    b.feature(
        c,
        "loft",
        FeatureKind::Loft {
            sections: vec![s0, s1],
            op: BodyOp::New(body),
        },
    );
    one(&mut b, c, "transition");
    b.finish().unwrap()
}

/// `tests/acceptance/shell.datum`: a box shelled with its top face open.
pub fn shell() -> ParamModel {
    let mut b = ModelBuilder::new("cup");
    params(
        &mut b,
        &[
            ("w", mm(40.0)),
            ("d", mm(30.0)),
            ("h", mm(20.0)),
            ("wall", mm(2.0)),
        ],
    );
    b.guard("2 * wall", CmpOp::Lt, "d").unwrap();
    let c = b.component("cup", ComponentRole::Made);
    let body = b.body(c, "cup");
    let shape = Primitive::Box {
        x: b.e("w").unwrap(),
        y: b.e("d").unwrap(),
        z: b.e("h").unwrap(),
    };
    b.feature(c, "box", FeatureKind::Primitive { shape, body });
    let key = FaceKey {
        point: b.v3("w / 2", "d / 2", "h").unwrap(),
        normal: b.v3("0", "0", "1").unwrap(),
    };
    let thickness = b.e("wall").unwrap();
    b.feature(
        c,
        "shell",
        FeatureKind::Shell {
            body,
            open: vec![key],
            thickness,
        },
    );
    one(&mut b, c, "cup");
    b.finish().unwrap()
}

/// `tests/acceptance/bolt_circle.datum`: a disc, one hole cut from its top, the CUT
/// feature patterned about +Z (the count is a parameter).
pub fn bolt_circle() -> ParamModel {
    let mut b = ModelBuilder::new("flange");
    params(
        &mut b,
        &[
            ("plate_d", mm(80.0)),
            ("plate_t", mm(4.0)),
            ("hole_d", mm(5.0)),
            ("n", Quantity::count(5.0)),
            ("bc_r", mm(30.0)),
        ],
    );
    let c = b.component("flange", ComponentRole::Made);
    let body = b.body(c, "flange");
    let shape = Primitive::Cylinder {
        diameter: b.e("plate_d").unwrap(),
        height: b.e("plate_t").unwrap(),
    };
    b.feature(c, "disc", FeatureKind::Primitive { shape, body });
    let distance = b.e("plate_t").unwrap();
    let center = b.p2("bc_r", "0mm").unwrap();
    let diameter = b.e("hole_d").unwrap();
    let sk = b.sketch(
        c,
        "hole",
        SketchPlane::Offset {
            base: BasePlane::XY,
            distance,
        },
        vec![Curve::Circle { center, diameter }],
    );
    let cut = b.feature(
        c,
        "hole cut",
        FeatureKind::Extrude {
            profile: sk,
            distance,
            direction: ExtentDirection::Negative,
            op: BodyOp::Cut(body),
        },
    );
    let layout = PatternLayout::Circular {
        axis: Axis::Z,
        count: b.e("n").unwrap(),
        angle: b.c(Quantity::rad(std::f64::consts::TAU)).unwrap(),
    };
    b.feature(
        c,
        "bolt circle",
        FeatureKind::Pattern {
            of: PatternOf::Features(vec![cut]),
            layout,
        },
    );
    one(&mut b, c, "flange");
    b.finish().unwrap()
}

/// `tests/acceptance/pegs.datum`: a cylinder copied along +Z (a body pattern).
pub fn pegs() -> ParamModel {
    let mut b = ModelBuilder::new("pegs");
    params(
        &mut b,
        &[
            ("peg_d", mm(4.0)),
            ("peg_h", mm(5.0)),
            ("n_lin", Quantity::count(4.0)),
            ("pitch", mm(10.0)),
        ],
    );
    let c = b.component("pegs", ComponentRole::Made);
    let body = b.body(c, "pegs");
    let shape = Primitive::Cylinder {
        diameter: b.e("peg_d").unwrap(),
        height: b.e("peg_h").unwrap(),
    };
    b.feature(c, "peg", FeatureKind::Primitive { shape, body });
    let layout = PatternLayout::Linear {
        direction: Axis::Z,
        count: b.e("n_lin").unwrap(),
        spacing: b.e("pitch").unwrap(),
    };
    b.feature(
        c,
        "row",
        FeatureKind::Pattern {
            of: PatternOf::Bodies(body),
            layout,
        },
    );
    one(&mut b, c, "pegs");
    b.finish().unwrap()
}

/// `tests/acceptance/derived.datum`: `d` and `h` are derived from `w`.
pub fn derived() -> ParamModel {
    let mut b = ModelBuilder::new("block");
    b.param("w", mm(40.0)).unwrap();
    b.derived("d", "w / 2").unwrap();
    b.derived("h", "w / 4 + 2mm").unwrap();
    let c = b.component("block", ComponentRole::Made);
    let body = b.body(c, "block");
    let shape = Primitive::Box {
        x: b.e("w").unwrap(),
        y: b.e("d").unwrap(),
        z: b.e("h").unwrap(),
    };
    b.feature(c, "box", FeatureKind::Primitive { shape, body });
    one(&mut b, c, "block");
    b.finish().unwrap()
}

/// A glued connector between two occurrences: frame a at `origin` on a, frame b at b's
/// origin, both +Z up.
fn glued(b: &mut ModelBuilder, a: usize, bb: usize, ox: &str, oy: &str, oz: &str) -> Connector {
    Connector {
        kind: "glued".to_string(),
        a: OccPath(vec![a]),
        b: OccPath(vec![bb]),
        frame_a: MateFrame {
            origin: b.v3(ox, oy, oz).unwrap(),
            z: b.v3("0", "0", "1").unwrap(),
            x: b.v3("1", "0", "0").unwrap(),
        },
        frame_b: MateFrame {
            origin: b.v3("0mm", "0mm", "0mm").unwrap(),
            z: b.v3("0", "0", "1").unwrap(),
            x: b.v3("1", "0", "0").unwrap(),
        },
        free: Vec::new(),
        note: String::new(),
    }
}

/// `tests/acceptance/pegboard.datum`: TWO distinct parts — the base, and the peg used
/// twice (one definition, two occurrences) — at datum's solved poses, with the two glue
/// connectors as data.
pub fn pegboard() -> ParamModel {
    let mut b = ModelBuilder::new("pegboard");
    params(
        &mut b,
        &[
            ("w", mm(60.0)),
            ("d", mm(30.0)),
            ("t", mm(5.0)),
            ("peg_d", mm(6.0)),
            ("peg_h", mm(12.0)),
        ],
    );
    // The authors' descriptions (`///` doc comments): the user parameters' comments name
    // them, the documents each changes and the range (FUSION.md §3.4); `d` and `t` have none.
    b.describe(
        "w",
        Some("Breite der Grundplatte – die Stifte sitzen bei ¼ und ¾"),
        None,
        None,
    )
    .unwrap();
    b.describe("peg_d", Some("Stiftdurchmesser"), Some("Stifte"), None)
        .unwrap();
    b.describe("peg_h", None, Some("Stifte"), None).unwrap();
    let base = b.component("base", ComponentRole::Made);
    let plate = b.body(base, "base");
    let shape = Primitive::Box {
        x: b.e("w").unwrap(),
        y: b.e("d").unwrap(),
        z: b.e("t").unwrap(),
    };
    b.feature(base, "plate", FeatureKind::Primitive { shape, body: plate });
    let peg = b.component("peg", ComponentRole::Made);
    let pin = b.body(peg, "peg");
    let shape = Primitive::Cylinder {
        diameter: b.e("peg_d").unwrap(),
        height: b.e("peg_h").unwrap(),
    };
    b.feature(peg, "pin", FeatureKind::Primitive { shape, body: pin });
    let id = b.identity().unwrap();
    b.occurrence(None, "b", base, id);
    let p1 = b.at("w / 4", "d / 2", "t").unwrap();
    b.occurrence(None, "p1", peg, p1);
    let p2 = b.at("3 * w / 4", "d / 2", "t").unwrap();
    b.occurrence(None, "p2", peg, p2);
    let c1 = glued(&mut b, 0, 1, "w / 4", "d / 2", "t");
    b.connector(c1);
    let c2 = glued(&mut b, 0, 2, "3 * w / 4", "d / 2", "t");
    b.connector(c2);
    b.finish().unwrap()
}

/// A nested assembly (golden only): a `bracket` SUB-ASSEMBLY of two identical plates (one
/// definition), a lid, and two PURCHASED cap screws (no envelope geometry: marked) —
/// member names `br/a`, `br/b`, `cover`, `s1`, `s2`.
pub fn nested() -> ParamModel {
    let mut b = ModelBuilder::new("product");
    params(
        &mut b,
        &[
            ("plate_d", mm(40.0)),
            ("plate_h", mm(6.0)),
            ("bore", mm(8.0)),
        ],
    );
    let plate = b.component("plate", ComponentRole::Made);
    let disc = b.body(plate, "plate");
    let shape = Primitive::Cylinder {
        diameter: b.e("plate_d").unwrap(),
        height: b.e("plate_h").unwrap(),
    };
    b.feature(plate, "disc", FeatureKind::Primitive { shape, body: disc });
    let top = SketchPlane::Offset {
        base: BasePlane::XY,
        distance: b.e("plate_h").unwrap(),
    };
    let at = b.p2("0mm", "0mm").unwrap();
    let diameter = b.e("bore").unwrap();
    b.feature(
        plate,
        "bore",
        FeatureKind::Hole(Hole {
            body: disc,
            plane: top,
            at,
            diameter,
            extent: HoleExtent::Through,
            kind: HoleKind::Simple,
            tip_angle: None,
        }),
    );
    let bracket = b.component("bracket", ComponentRole::Made);
    let lid = b.component("lid", ComponentRole::Made);
    let lb = b.body(lid, "lid");
    let shape = Primitive::Cylinder {
        diameter: b.e("plate_d").unwrap(),
        height: b.e("plate_h").unwrap(),
    };
    b.feature(lid, "disc", FeatureKind::Primitive { shape, body: lb });
    let screw = b.component(
        "cap_screw_M8x40",
        ComponentRole::Purchased {
            designation: "ISO 4762 M8x40".to_string(),
        },
    );
    let id = b.identity().unwrap();
    b.occurrence(Some(bracket), "a", plate, id);
    let up = b.at("0mm", "0mm", "plate_h").unwrap();
    b.occurrence(Some(bracket), "b", plate, up);
    let id = b.identity().unwrap();
    b.occurrence(None, "br", bracket, id);
    let up2 = b.at("0mm", "0mm", "2 * plate_h").unwrap();
    b.occurrence(None, "cover", lid, up2);
    let x = b.v3("1", "0", "0").unwrap();
    let y = b.v3("0", "-1", "0").unwrap();
    let z = b.v3("0", "0", "-1").unwrap();
    let s1 = Placement {
        rotation: Rotation::Basis { x, y, z },
        translation: b.v3("0mm", "0mm", "3 * plate_h").unwrap(),
    };
    b.occurrence(None, "s1", screw, s1);
    let s2 = b.at("0mm", "0mm", "-1mm").unwrap();
    b.occurrence(None, "s2", screw, s2);
    let frame = |b: &mut ModelBuilder, z: &str| MateFrame {
        origin: b.v3("0mm", "0mm", z).unwrap(),
        z: b.v3("0", "0", "1").unwrap(),
        x: b.v3("1", "0", "0").unwrap(),
    };
    let fa = frame(&mut b, "plate_h");
    let fb = frame(&mut b, "0mm");
    b.connector(Connector {
        kind: "bolted".to_string(),
        a: OccPath(vec![0, 0]),
        b: OccPath(vec![0, 1]),
        frame_a: fa,
        frame_b: fb,
        free: vec![Dof::Rz],
        note: "fastener s1 (ISO 4762 M8x40)".to_string(),
    });
    let fa = frame(&mut b, "plate_h");
    let fb = frame(&mut b, "0mm");
    b.connector(Connector {
        kind: "bolted".to_string(),
        a: OccPath(vec![0, 1]),
        b: OccPath(vec![1]),
        frame_a: fa,
        frame_b: fb,
        free: vec![Dof::Rz],
        note: "fastener s2 (ISO 4762 M8x40)".to_string(),
    });
    b.finish().unwrap()
}

/// The box `lo..hi` (mm) as `describe_brep` describes one: 8 vertices, 12 line edges (low
/// → high corner index), 6 outward planar faces with counter-clockwise loops (the
/// frozen-body writer's own test box).
pub fn box_desc(lo: [f64; 3], hi: [f64; 3]) -> datum_core::geom::BrepDesc {
    use datum_core::geom::{
        BrepCoedge, BrepCurve, BrepDesc, BrepEdge, BrepFace, BrepFrame, BrepLoop, BrepShell,
        BrepSolid, BrepSurface, BrepVertex,
    };
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let corner = |k: usize| {
        [
            if k & 1 != 0 { hi[0] } else { lo[0] },
            if k & 2 != 0 { hi[1] } else { lo[1] },
            if k & 4 != 0 { hi[2] } else { lo[2] },
        ]
    };
    let vertices: Vec<BrepVertex> = (0..8)
        .map(|k| BrepVertex {
            point: corner(k),
            tolerance: 1e-7,
        })
        .collect();
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    let mut edges = Vec::new();
    let mut edge = |a: usize, b: usize| -> BrepCoedge {
        let (l, h) = (a.min(b), a.max(b));
        let i = match pairs.iter().position(|&p| p == (l, h)) {
            Some(i) => i,
            None => {
                let (p, q) = (corner(l), corner(h));
                let v = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
                let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                pairs.push((l, h));
                edges.push(BrepEdge {
                    curve: Some(BrepCurve::Line {
                        origin: p,
                        dir: [v[0] / len, v[1] / len, v[2] / len],
                    }),
                    range: [0.0, len],
                    start: l,
                    end: h,
                    tolerance: 1e-7,
                });
                pairs.len() - 1
            }
        };
        BrepCoedge {
            edge: i,
            reversed: a > b,
            pcurve: None,
        }
    };
    let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    let sides: [([usize; 4], [f64; 3], [f64; 3]); 6] = [
        ([0, 2, 3, 1], [0.0, 0.0, -1.0], y),
        ([4, 5, 7, 6], z, x),
        ([0, 1, 5, 4], [0.0, -1.0, 0.0], x),
        ([2, 6, 7, 3], y, z),
        ([0, 4, 6, 2], [-1.0, 0.0, 0.0], z),
        ([1, 3, 7, 5], x, y),
    ];
    let mut faces = Vec::new();
    for (lp, n, fx) in sides {
        let coedges = (0..4).map(|i| edge(lp[i], lp[(i + 1) % 4])).collect();
        faces.push(BrepFace {
            surface: BrepSurface::Plane {
                frame: BrepFrame {
                    origin: corner(lp[0]),
                    x: fx,
                    y: cross(n, fx),
                    z: n,
                },
            },
            reversed: false,
            loops: vec![BrepLoop { coedges }],
            tolerance: 1e-7,
        });
    }
    BrepDesc {
        vertices,
        edges,
        shells: vec![BrepShell {
            faces: (0..faces.len()).collect(),
            closed: true,
        }],
        solids: vec![BrepSolid { shells: vec![0] }],
        faces,
        loose_faces: vec![],
    }
}

/// `tests/acceptance/frozen_join.datum`: a parametric plate joined to a FROZEN block (an
/// exact B-rep body that follows no parameter).
pub fn frozen_join() -> ParamModel {
    let mut b = ModelBuilder::new("frozen_join");
    b.param("plate_t", mm(3.0)).unwrap();
    let c = b.component("frozen_join", ComponentRole::Made);
    let plate = b.body(c, "plate");
    let block = b.body(c, "block");
    let r = rect(&mut b, "0mm", "0mm", "30mm", "20mm");
    let sk = b.sketch(c, "plate", xy(), vec![r]);
    let distance = b.e("plate_t").unwrap();
    b.feature(
        c,
        "plate extrude",
        FeatureKind::Extrude {
            profile: sk,
            distance,
            direction: ExtentDirection::Negative,
            op: BodyOp::New(plate),
        },
    );
    b.feature(
        c,
        "block",
        FeatureKind::Frozen(Frozen {
            body: block,
            geometry: FrozenRef {
                id: "move(box(12mm, 8mm, 5mm), 3mm, 4mm, 0mm)".to_string(),
                brep: Some(Box::new(box_desc([3.0, 4.0, 0.0], [15.0, 12.0, 5.0]))),
            },
            ignores: Vec::new(),
            reason: String::new(),
        }),
    );
    b.feature(
        c,
        "join",
        FeatureKind::Combine {
            target: plate,
            tools: vec![block],
            op: CombineOp::Join,
            keep_tools: false,
        },
    );
    one(&mut b, c, "frozen_join");
    b.finish().unwrap()
}

/// The parameters and the plate `w x d x t` every label is on: its component and body slot.
fn label_plate(name: &str, ps: &[(&str, Quantity)]) -> (ModelBuilder, ComponentId, BodyId) {
    let mut b = ModelBuilder::new(name);
    params(&mut b, &[("w", mm(40.0)), ("d", mm(20.0)), ("t", mm(3.0))]);
    params(&mut b, ps);
    let c = b.component(name, ComponentRole::Made);
    let plate = b.body(c, name);
    let r = rect(&mut b, "0mm", "0mm", "w", "d");
    let sk = b.sketch(c, "plate", xy(), vec![r]);
    let t = b.e("t").unwrap();
    b.feature(
        c,
        "plate extrude",
        FeatureKind::Extrude {
            profile: sk,
            distance: t,
            direction: ExtentDirection::Positive,
            op: BodyOp::New(plate),
        },
    );
    (b, c, plate)
}

/// `areas` drawn on the top of the plate and extruded by `depth`: `Join` raises them, `Cut`
/// engraves them.
fn on_top(b: &mut ModelBuilder, c: ComponentId, areas: Vec<Vec<Curve>>, op: BodyOp) {
    let plane = SketchPlane::Offset {
        base: BasePlane::XY,
        distance: b.e("t").unwrap(),
    };
    let sk = match areas.len() {
        1 => b.sketch(c, "letter", plane, areas.concat()),
        _ => b.sketch_areas(c, "letter", plane, areas),
    };
    let distance = b.e("depth").unwrap();
    b.feature(
        c,
        "letter extrude",
        FeatureKind::Extrude {
            profile: sk,
            distance,
            direction: match op {
                BodyOp::Cut(_) => ExtentDirection::Negative,
                _ => ExtentDirection::Positive,
            },
            op,
        },
    );
}

/// The point `(u, v)` mm: a letter's shape is fixed.
fn fixed(b: &mut ModelBuilder, u: f64, v: f64) -> P2 {
    b.p2(&format!("{u}mm"), &format!("{v}mm")).unwrap()
}

fn round(b: &mut ModelBuilder, u: f64, v: f64, d: f64) -> Curve {
    Curve::Circle {
        center: fixed(b, u, v),
        diameter: b.e(&format!("{d}mm")).unwrap(),
    }
}

/// A closed outline from its first point: each step a line to `end`, or an arc through a point
/// to it.
fn outline(b: &mut ModelBuilder, steps: &[(Option<[f64; 2]>, [f64; 2])]) -> Curve {
    let start = steps.last().expect("an outline").1;
    let start = fixed(b, start[0], start[1]);
    let segments = steps
        .iter()
        .map(|(mid, to)| {
            let to = fixed(b, to[0], to[1]);
            match mid {
                None => Segment::Line { to },
                Some(m) => Segment::Arc {
                    mid: fixed(b, m[0], m[1]),
                    to,
                    radius: None,
                },
            }
        })
        .collect();
    Curve::Outline { start, segments }
}

/// The text of `sketch` extruded by `depth` as one tool, moved to `at` and cut from the plate.
fn engrave(
    b: &mut ModelBuilder,
    c: ComponentId,
    plate: BodyId,
    sketch: FeatureId,
    [x, y, z]: [&str; 3],
) {
    let text = b.body(c, "text");
    let distance = b.e("depth").unwrap();
    b.feature(
        c,
        "text",
        FeatureKind::Extrude {
            profile: sketch,
            distance,
            direction: ExtentDirection::Positive,
            op: BodyOp::New(text),
        },
    );
    let offset = b.v3(x, y, z).unwrap();
    b.feature(
        c,
        "place text",
        FeatureKind::Move {
            bodies: vec![text],
            motion: Motion::Translate { offset },
        },
    );
    b.feature(
        c,
        "engrave",
        FeatureKind::Combine {
            target: plate,
            tools: vec![text],
            op: CombineOp::Cut,
            keep_tools: false,
        },
    );
}

/// `tests/acceptance/label_ii.datum`: `II` engraved the way datum builds a text: two bars with
/// round ends (their shape fixed) extruded as one tool, moved to the middle of the plate and
/// cut from it. The two areas lie apart.
pub fn label_ii() -> ParamModel {
    let (mut b, c, plate) = label_plate("label_ii", &[("depth", mm(0.6))]);
    let bar = |b: &mut ModelBuilder, u: f64| {
        let steps = [
            (Some([u, -3.5]), [u + 0.5, -3.0]),
            (None, [u + 0.5, 3.0]),
            (Some([u, 3.5]), [u - 0.5, 3.0]),
            (None, [u - 0.5, -3.0]),
        ];
        vec![outline(b, &steps)]
    };
    let areas = vec![bar(&mut b, -1.25), bar(&mut b, 1.25)];
    let sk = b.sketch_areas(c, "text sketch", xy(), areas);
    engrave(&mut b, c, plate, sk, ["w / 2", "d / 2", "t - depth"]);
    one(&mut b, c, "label_ii");
    b.finish().unwrap()
}

/// Where the outlines of the two rings of an `8` meet (x, and y above the lower one's centre):
/// radius 2.25 about (0, 0) and 1.75 about (0, 3).
pub const EIGHT_WAIST: [f64; 2] = [1.3043729868748775, 1.8333333333333333];

/// `tests/acceptance/label_8.datum`: an `8` engraved from above: ONE area, an outline of two
/// arcs of more than half a circle, with two holes.
pub fn label_8() -> ParamModel {
    let (mut b, c, plate) = label_plate("label_8", &[("depth", mm(0.6))]);
    // About (20, 8).
    let [x, y] = EIGHT_WAIST;
    let steps = [
        (Some([20.0, 5.75]), [20.0 + x, 8.0 + y]),
        (Some([20.0, 12.75]), [20.0 - x, 8.0 + y]),
    ];
    let area = vec![
        outline(&mut b, &steps),
        round(&mut b, 20.0, 8.0, 2.5),
        round(&mut b, 20.0, 11.0, 1.5),
    ];
    on_top(&mut b, c, vec![area], BodyOp::Cut(plate));
    one(&mut b, c, "label_8");
    b.finish().unwrap()
}

/// `tests/acceptance/label_ae.datum`: `Ä` raised: three areas (the letter and its two dots), one
/// of them with a hole.
pub fn label_ae() -> ParamModel {
    let (mut b, c, plate) = label_plate("label_ae", &[("depth", mm(0.6))]);
    let line = |p: [f64; 2]| (None, p);
    let letter = [
        [18.0, 5.0],
        [18.75, 7.0],
        [21.25, 7.0],
        [22.0, 5.0],
        [23.0, 5.0],
        [20.5, 12.0],
        [19.5, 12.0],
        [17.0, 5.0],
    ];
    let hole = [[19.125, 8.0], [20.0, 10.5], [20.875, 8.0]];
    let areas = vec![
        vec![round(&mut b, 18.75, 13.25, 1.0)],
        vec![
            outline(&mut b, &letter.map(line)),
            outline(&mut b, &hole.map(line)),
        ],
        vec![round(&mut b, 21.25, 13.25, 1.0)],
    ];
    on_top(&mut b, c, areas, BodyOp::Join(plate));
    one(&mut b, c, "label_ae");
    b.finish().unwrap()
}

/// `tests/acceptance/label_at.datum`: areas nested like an `@`: a ring of diameters `ring` and
/// `ring - 2mm`, in its hole a slotted shape with a round hole, and in that hole a dot. The
/// innermost area comes first: the order says nothing of the nesting.
pub fn label_at() -> ParamModel {
    let (mut b, c, plate) = label_plate("label_at", &[("depth", mm(0.6)), ("ring", mm(14.0))]);
    let circle = |b: &mut ModelBuilder, d: &str| Curve::Circle {
        center: b.p2("w / 2", "d / 2").unwrap(),
        diameter: b.e(d).unwrap(),
    };
    let slot = [
        (None, [21.0, 6.5]),
        (Some([24.5, 10.0]), [21.0, 13.5]),
        (None, [19.0, 13.5]),
        (Some([15.5, 10.0]), [19.0, 6.5]),
    ];
    let areas = vec![
        vec![round(&mut b, 20.0, 10.0, 1.5)],
        vec![circle(&mut b, "ring"), circle(&mut b, "ring - 2mm")],
        vec![outline(&mut b, &slot), round(&mut b, 20.0, 10.0, 5.0)],
    ];
    on_top(&mut b, c, areas, BodyOp::Join(plate));
    one(&mut b, c, "label_at");
    b.finish().unwrap()
}

/// `text` in the technical lettering, `height` mm high, centred as `text_profile` centres a line.
fn technical(text: &str, height: f64) -> TextProfile {
    let source = Technical {
        height,
        stroke: height / 7.0,
    };
    let run = source.run(text).expect("letters");
    let mut keys: Vec<u32> = Vec::new();
    let (mut shapes, mut letters) = (Vec::new(), Vec::new());
    for letter in run.letters {
        let drawn = source.shape(letter.key);
        if drawn.areas.is_empty() {
            continue;
        }
        let shape = keys
            .iter()
            .position(|k| *k == letter.key)
            .unwrap_or_else(|| {
                keys.push(letter.key);
                shapes.push(drawn);
                keys.len() - 1
            });
        letters.push(PlacedLetter {
            ch: letter.ch,
            shape,
            at: letter.at,
        });
    }
    let content = text.to_string();
    let mut out = TextProfile {
        content,
        shapes,
        letters,
    };
    let ink = out.bounds().expect("ink");
    for letter in &mut out.letters {
        letter.at.0 -= (ink.min.0 + ink.max.0) / 2.0;
        letter.at.1 -= height / 2.0;
    }
    out
}

/// `tests/acceptance/label_text.datum`: a text as the lowering makes it: a sketch of LETTERS, each
/// shape once.
pub fn label_text() -> ParamModel {
    let (mut b, c, plate) = label_plate("label_text", &[("depth", mm(0.6))]);
    let letters = Sketch::of_letters(xy(), technical("OTTO Ä8", 5.0));
    let sk = b.feature(c, "text sketch", FeatureKind::Sketch(letters));
    engrave(&mut b, c, plate, sk, ["20mm", "10mm", "t - depth"]);
    one(&mut b, c, "label_text");
    b.finish().unwrap()
}

/// Every golden case: (name, model, scope).
pub fn cases() -> Vec<(&'static str, ParamModel, datum_param::target::Scope)> {
    use datum_param::target::Scope;
    let peg_only = pegboard();
    let peg_id = ComponentId(1);
    vec![
        ("probe", probe(), Scope::Assembly),
        ("probe_primitives", probe_primitives(), Scope::Assembly),
        ("revolve", revolve(), Scope::Assembly),
        ("sweep", sweep(), Scope::Assembly),
        ("loft", loft(), Scope::Assembly),
        ("shell", shell(), Scope::Assembly),
        ("bolt_circle", bolt_circle(), Scope::Assembly),
        ("pegs", pegs(), Scope::Assembly),
        ("derived", derived(), Scope::Assembly),
        ("pegboard", pegboard(), Scope::Assembly),
        ("pegboard_peg", peg_only, Scope::Component(peg_id)),
        ("nested", nested(), Scope::Assembly),
        ("frozen_join", frozen_join(), Scope::Assembly),
        ("label_ii", label_ii(), Scope::Assembly),
        ("label_8", label_8(), Scope::Assembly),
        ("label_ae", label_ae(), Scope::Assembly),
        ("label_at", label_at(), Scope::Assembly),
        ("label_text", label_text(), Scope::Assembly),
    ]
}

/// The acceptance parameter change of each case (datum `configure --set` values).
pub fn changes(name: &str) -> Vec<(&'static str, Quantity)> {
    match name {
        "probe" | "probe_primitives" => vec![
            ("w", mm(72.0)),
            ("r", mm(5.0)),
            ("hole_d", mm(12.0)),
            ("pocket_depth", mm(4.5)),
        ],
        "revolve" => vec![("ro", mm(20.0)), ("h", mm(8.0)), ("a", deg(180.0))],
        "sweep" => vec![
            ("pipe_d", mm(8.0)),
            ("bend_r", mm(40.0)),
            ("bend", deg(120.0)),
        ],
        "loft" => vec![("lw", mm(50.0)), ("ld", mm(20.0)), ("loft_h", mm(35.0))],
        "shell" => vec![("w", mm(50.0)), ("h", mm(26.0)), ("wall", mm(3.0))],
        "bolt_circle" => vec![("n", Quantity::count(7.0)), ("bc_r", mm(32.0))],
        "pegs" => vec![("n_lin", Quantity::count(6.0)), ("pitch", mm(7.0))],
        "derived" => vec![("w", mm(60.0))],
        "pegboard" => vec![("w", mm(80.0)), ("peg_h", mm(15.0))],
        "frozen_join" => vec![("plate_t", mm(6.0))],
        "label_ii" | "label_8" | "label_ae" | "label_text" => {
            vec![("w", mm(50.0)), ("t", mm(4.0)), ("depth", mm(1.0))]
        }
        "label_at" => vec![("t", mm(4.0)), ("depth", mm(1.0)), ("ring", mm(17.0))],
        _ => Vec::new(),
    }
}
