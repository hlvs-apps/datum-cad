//! The frozen-body writer: byte-deterministic golden output for a box and a cylinder (the
//! spike's `11-frozen-body.ts` bodies), exact conic conversions, and its refusals.
//!
//! The goldens live in `crates/datum-param/tests/golden/`; after an INTENDED change bless
//! them with `DATUM_BLESS=1 cargo test -p datum-param` and review the diff.

use super::*;
use datum_core::geom::{
    BSplineSurface, BrepCoedge, BrepEdge, BrepFace, BrepLoop, BrepShell, BrepSolid, BrepVertex,
};

const X: [f64; 3] = [1.0, 0.0, 0.0];
const Y: [f64; 3] = [0.0, 1.0, 0.0];
const Z: [f64; 3] = [0.0, 0.0, 1.0];

fn frame(origin: [f64; 3], x: [f64; 3], z: [f64; 3]) -> BrepFrame {
    BrepFrame {
        origin,
        x,
        y: cross(z, x),
        z,
    }
}

fn vertex(point: [f64; 3]) -> BrepVertex {
    BrepVertex {
        point,
        tolerance: 1e-7,
    }
}

fn co(edge: usize, reversed: bool) -> BrepCoedge {
    BrepCoedge {
        edge,
        reversed,
        pcurve: None,
    }
}

fn solid(faces: Vec<BrepFace>) -> (Vec<BrepShell>, Vec<BrepSolid>, Vec<BrepFace>) {
    (
        vec![BrepShell {
            faces: (0..faces.len()).collect(),
            closed: true,
        }],
        vec![BrepSolid { shells: vec![0] }],
        faces,
    )
}

/// The box `lo..hi` as `describe_brep` describes one: 8 vertices, 12 line edges (low →
/// high corner index), 6 outward planar faces with counter-clockwise loops.
fn box_desc(lo: [f64; 3], hi: [f64; 3]) -> BrepDesc {
    let corner = |k: usize| {
        [
            if k & 1 != 0 { hi[0] } else { lo[0] },
            if k & 2 != 0 { hi[1] } else { lo[1] },
            if k & 4 != 0 { hi[2] } else { lo[2] },
        ]
    };
    let vertices: Vec<BrepVertex> = (0..8).map(|k| vertex(corner(k))).collect();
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
                        dir: scale(v, 1.0 / len),
                    }),
                    range: [0.0, len],
                    start: l,
                    end: h,
                    tolerance: 1e-7,
                });
                pairs.len() - 1
            }
        };
        co(i, a > b)
    };
    let sides: [([usize; 4], [f64; 3], [f64; 3]); 6] = [
        ([0, 2, 3, 1], [0.0, 0.0, -1.0], Y),
        ([4, 5, 7, 6], Z, X),
        ([0, 1, 5, 4], [0.0, -1.0, 0.0], X),
        ([2, 6, 7, 3], Y, Z),
        ([0, 4, 6, 2], [-1.0, 0.0, 0.0], Z),
        ([1, 3, 7, 5], X, Y),
    ];
    let mut faces = Vec::new();
    for (lp, n, x) in sides {
        let coedges = (0..4).map(|i| edge(lp[i], lp[(i + 1) % 4])).collect();
        faces.push(BrepFace {
            surface: BrepSurface::Plane {
                frame: frame(corner(lp[0]), x, n),
            },
            reversed: false,
            loops: vec![BrepLoop { coedges }],
            tolerance: 1e-7,
        });
    }
    let (shells, solids, faces) = solid(faces);
    BrepDesc {
        vertices,
        edges,
        faces,
        shells,
        solids,
        loose_faces: vec![],
    }
}

/// The cylinder of radius `r` on the axis through `(cx, cy)`, `z0..z1`, as OpenCascade
/// builds one: two caps with one circle each and a periodic side face whose single loop
/// runs bottom circle, seam up, top circle backwards, seam down.
fn cylinder_desc(cx: f64, cy: f64, r: f64, z0: f64, z1: f64) -> BrepDesc {
    use std::f64::consts::TAU;
    let circle = |z: f64, v: usize| BrepEdge {
        curve: Some(BrepCurve::Circle {
            frame: frame([cx, cy, z], X, Z),
            radius: r,
        }),
        range: [0.0, TAU],
        start: v,
        end: v,
        tolerance: 1e-7,
    };
    let edges = vec![
        circle(z0, 0),
        circle(z1, 1),
        BrepEdge {
            curve: Some(BrepCurve::Line {
                origin: [cx + r, cy, z0],
                dir: Z,
            }),
            range: [0.0, z1 - z0],
            start: 0,
            end: 1,
            tolerance: 1e-7,
        },
    ];
    let face = |surface: BrepSurface, coedges: Vec<BrepCoedge>| BrepFace {
        surface,
        reversed: false,
        loops: vec![BrepLoop { coedges }],
        tolerance: 1e-7,
    };
    let faces = vec![
        face(
            BrepSurface::Plane {
                frame: frame([cx, cy, z0], X, [0.0, 0.0, -1.0]),
            },
            vec![co(0, true)],
        ),
        face(
            BrepSurface::Plane {
                frame: frame([cx, cy, z1], X, Z),
            },
            vec![co(1, false)],
        ),
        face(
            BrepSurface::Cylinder {
                frame: frame([cx, cy, z0], X, Z),
                radius: r,
            },
            vec![co(0, false), co(2, false), co(1, true), co(2, true)],
        ),
    ];
    let (shells, solids, faces) = solid(faces);
    BrepDesc {
        vertices: vec![vertex([cx + r, cy, z0]), vertex([cx + r, cy, z1])],
        edges,
        faces,
        shells,
        solids,
        loose_faces: vec![],
    }
}

fn golden(file: &str, actual: &str) {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/golden")
        .join(file);
    if std::env::var_os("DATUM_BLESS").is_some() {
        std::fs::write(&path, actual).expect("bless the golden");
        return;
    }
    let expected = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("read {} ({e}); bless with DATUM_BLESS=1", path.display()));
    assert!(
        expected == actual,
        "{} differs from the writer's output — review, then bless with DATUM_BLESS=1",
        path.display()
    );
}

#[test]
fn a_box_is_byte_deterministic() {
    let d = box_desc([3.0, 4.0, 0.0], [15.0, 12.0, 5.0]);
    assert_eq!(d.validate(), Ok(()));
    let ts = frozen_body_ts(&d, "frozen_block").unwrap();
    assert_eq!(ts, frozen_body_ts(&d.clone(), "frozen_block").unwrap());
    golden("fusion_frozen_box.ts", &ts);
    golden(
        "fusion_frozen_box_script.ts",
        &frozen_body_script(&d, "frozen_block").unwrap(),
    );
}

#[test]
fn a_cylinder_drops_its_seam_and_splits_the_side_loop() {
    let d = cylinder_desc(22.0, 10.0, 3.0, 0.0, 5.0);
    assert_eq!(d.validate(), Ok(()));
    assert!(d.is_seam(2, 2));
    let data = body_data(&d).unwrap();
    // No moved copies; 2 vertices, 2 edges (the circles; the seam is gone), 1 lump of 1
    // shell of 3 faces.
    assert_eq!(data[0], 0.0);
    assert_eq!(data[1], 2.0);
    let ts = frozen_body_ts(&d, "frozen_cyl").unwrap();
    assert_eq!(ts, frozen_body_ts(&d, "frozen_cyl").unwrap());
    golden("fusion_frozen_cylinder.ts", &ts);
}

/// Evaluate the rational B-spline `kind 4` record at the start of `d` at parameter `t`.
fn eval_nurbs(d: &[f64], t: f64) -> [f64; 3] {
    let (deg, n, rational) = (d[1] as usize, d[2] as usize, d[3] != 0.0);
    let poles: Vec<[f64; 3]> = (0..n)
        .map(|i| [d[4 + 3 * i], d[5 + 3 * i], d[6 + 3 * i]])
        .collect();
    let mut at = 4 + 3 * n;
    let w: Vec<f64> = if rational {
        at += n;
        d[at - n..at].to_vec()
    } else {
        vec![1.0; n]
    };
    let distinct = d[at] as usize;
    let knots: Vec<f64> = (0..distinct)
        .flat_map(|j| std::iter::repeat_n(d[at + 1 + j], d[at + 1 + distinct + j] as usize))
        .collect();
    let k = knots.len();
    let knots = knots.as_slice();
    // Cox–de Boor basis functions.
    let basis = |i: usize, p: usize| -> f64 {
        fn rec(knots: &[f64], i: usize, p: usize, t: f64, last: f64) -> f64 {
            if p == 0 {
                let inside = knots[i] <= t && t < knots[i + 1];
                let at_end = t == last && knots[i] < knots[i + 1] && knots[i + 1] == last;
                return if inside || at_end { 1.0 } else { 0.0 };
            }
            let mut v = 0.0;
            let a = knots[i + p] - knots[i];
            if a > 0.0 {
                v += (t - knots[i]) / a * rec(knots, i, p - 1, t, last);
            }
            let b = knots[i + p + 1] - knots[i + 1];
            if b > 0.0 {
                v += (knots[i + p + 1] - t) / b * rec(knots, i + 1, p - 1, t, last);
            }
            v
        }
        rec(knots, i, p, t, knots[k - 1])
    };
    let mut num = [0.0; 3];
    let mut den = 0.0;
    for i in 0..n {
        let b = basis(i, deg) * w[i];
        den += b;
        for c in 0..3 {
            num[c] += b * poles[i][c];
        }
    }
    num.map(|v| v / den * 10.0) // back to mm
}

#[test]
fn conics_become_exact_rational_quadratics() {
    let f = frame([1.0, 2.0, 3.0], X, Z);
    type Implicit<'a> = &'a dyn Fn([f64; 3]) -> f64;
    let cases: [(BrepCurve, [f64; 2], Implicit); 3] = [
        (
            BrepCurve::Ellipse {
                frame: f,
                major_radius: 5.0,
                minor_radius: 2.0,
            },
            [-0.3, 4.9],
            &|p| ((p[0] - 1.0) / 5.0).powi(2) + ((p[1] - 2.0) / 2.0).powi(2) - 1.0,
        ),
        (
            BrepCurve::Hyperbola {
                frame: f,
                major_radius: 3.0,
                minor_radius: 1.5,
            },
            [-1.7, 2.2],
            &|p| ((p[0] - 1.0) / 3.0).powi(2) - ((p[1] - 2.0) / 1.5).powi(2) - 1.0,
        ),
        (
            BrepCurve::Parabola {
                frame: f,
                focal: 0.8,
            },
            [-2.0, 3.0],
            &|p| (p[1] - 2.0).powi(2) - 4.0 * 0.8 * (p[0] - 1.0),
        ),
    ];
    for (curve, range, implicit) in cases {
        let mut d = Vec::new();
        edge_data(&mut d, &curve, range).unwrap();
        assert_eq!(d[0], 4.0);
        let n = d[2] as usize;
        let count_at = 4 + 3 * n + if d[3] != 0.0 { n } else { 0 };
        let k = d[count_at] as usize;
        let (k0, k1) = (d[count_at + 1], d[count_at + k]);
        assert_eq!(d.len(), count_at + 1 + 2 * k, "{}", curve.kind());
        assert_eq!((k0, k1), (range[0], range[1]), "{}", curve.kind());
        for s in 0..=40 {
            let t = k0 + (k1 - k0) * s as f64 / 40.0;
            let p = eval_nurbs(&d, t);
            assert!(
                implicit(p).abs() < 1e-12,
                "{} off the curve at {t}: {p:?}",
                curve.kind()
            );
            assert!((p[2] - 3.0).abs() < 1e-12);
        }
    }
}

#[test]
fn numbers_print_shortest_and_round_trip() {
    for (v, s) in [
        (0.1, "0.1"),
        (-0.0, "0"),
        (1.0, "1"),
        (-12.5, "-12.5"),
        (1e-20, "1e-20"),
        (0.30000000000000004, "0.30000000000000004"),
    ] {
        assert_eq!(num(v), s);
        assert_eq!(
            num(v).parse::<f64>().unwrap(),
            if v == 0.0 { 0.0 } else { v }
        );
    }
    assert_eq!(js_string("a\"b\\c\n"), "\"a\\\"b\\\\c\\u000a\"");
    assert_eq!(ident("gear #2"), "gear__2");
}

#[test]
fn refusals_name_the_problem() {
    let mut d = box_desc([0.0; 3], [1.0, 1.0, 1.0]);
    assert_eq!(frozen_body_ts(&d, "").unwrap_err().code, "E0511");
    d.faces[0].surface = BrepSurface::BSpline(BSplineSurface {
        u_degree: 1,
        v_degree: 1,
        nu: 2,
        nv: 2,
        poles: vec![[0.0; 3]; 4],
        weights: None,
        u_knots: vec![0.0, 1.0],
        u_mults: vec![2, 2],
        v_knots: vec![0.0, 0.5, 1.0],
        v_mults: vec![1, 1, 1],
        v_periodic: true,
        u_periodic: false,
    });
    let e = frozen_body_ts(&d, "b").unwrap_err();
    assert_eq!(e.code, "E0511");
    assert!(
        e.message
            .contains("face 0 (bspline): a periodic B-spline surface"),
        "{e}"
    );
    d.edges[0].start = 99;
    assert!(frozen_body_ts(&d, "b")
        .unwrap_err()
        .message
        .contains("invalid B-rep"));
}

#[test]
fn chunks_carry_the_same_data() {
    let d = cylinder_desc(22.0, 10.0, 3.0, 0.0, 5.0);
    let whole = pack(&body_data(&d).unwrap());
    let one = frozen_body_chunks(&d, "c", 1 << 20).unwrap();
    assert_eq!(one.len(), 1);
    let squash = |s: &str| s.chars().filter(|c| !c.is_whitespace()).collect::<String>();
    assert!(squash(&one[0]).contains(&format!("datumUnpack(`{whole}`)")));
    assert!(one[0].contains("app.documents.add"));
    let parts = frozen_body_chunks(&d, "c", 64).unwrap();
    assert!(parts.len() >= 2, "{} parts", parts.len());
    // The slices, in order: every part's attribute value, then the last part's own slice.
    let quoted = |s: &str, after: &str| {
        let at = s.find(after).expect("the slice") + after.len();
        s[at..at + s[at..].find('`').unwrap()].to_owned()
    };
    let mut slices: Vec<String> = parts[..parts.len() - 1]
        .iter()
        .enumerate()
        .map(|(k, p)| quoted(p, &format!("\"c#{k}\", `")))
        .collect();
    slices.push(quoted(parts.last().unwrap(), "parts.push(`"));
    assert!(slices.iter().all(|s| squash(s).len() <= 256), "{slices:?}");
    assert_eq!(squash(&slices.concat()), whole);
    assert!(parts[0].contains("app.documents.add"));
    assert!(!parts.last().unwrap().contains("app.documents.add"));
    assert_eq!(parts, frozen_body_chunks(&d, "c", 64).unwrap());
}

/// `datumUnpack` in Rust: the packed text back to its numbers.
fn unpack(s: &str) -> Vec<f64> {
    let s: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    let (toks, b64) = s.split_once('|').expect("a bar");
    const A: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut bytes = Vec::new();
    for c in b64.as_bytes().chunks(4) {
        let v: Vec<u32> = c
            .iter()
            .filter(|&&x| x != b'=')
            .map(|x| A.iter().position(|a| a == x).unwrap() as u32)
            .collect();
        let n = v
            .iter()
            .enumerate()
            .fold(0u32, |n, (i, x)| n | (x << (18 - 6 * i)));
        bytes.extend_from_slice(&n.to_be_bytes()[1..v.len()]);
    }
    let mut f = bytes
        .chunks(8)
        .map(|c| f64::from_le_bytes(c.try_into().unwrap()));
    toks.split(',')
        .map(|t| {
            if t.is_empty() {
                f.next().unwrap()
            } else {
                t.parse().unwrap()
            }
        })
        .collect()
}

#[test]
fn packed_data_reads_back_exactly_and_is_shorter() {
    let data = vec![
        0.0,
        1.0,
        -3.0,
        0.1,
        1.0 / 3.0,
        -2.718281828459045e-7,
        1e-17,
        123456.789,
        0.30000000000000004,
        42.0,
    ];
    let p = pack(&data);
    let back = unpack(&p);
    assert_eq!(back.len(), data.len());
    for (a, b) in data.iter().zip(&back) {
        assert_eq!(a.to_bits(), b.to_bits(), "{a} {b}");
    }
    // Short numbers stay text, long ones go to the blob.
    assert!(p.starts_with("0,1,-3,0.1,,"), "{p}");
    let d = cylinder_desc(22.0, 10.0, 3.0, 0.0, 5.0);
    let raw = body_data(&d).unwrap();
    assert_eq!(unpack(&pack(&raw)), raw);
    assert_eq!(data_key(&pack(&raw)), data_key(&pack(&raw)));
    assert_ne!(data_key(&pack(&raw)), data_key(&pack(&data)));
}

#[test]
fn a_moved_copy_is_found_and_a_bent_one_is_not() {
    let a = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.2],
        [1.5, 1.0, 0.4],
        [0.5, 2.0, 0.9],
    ];
    // a half turn about Z, raised 0.5 (a thread's next half turn)
    let b: Vec<[f64; 3]> = a.iter().map(|p| [-p[0], -p[1], p[2] + 0.5]).collect();
    let m = rigid_fit(&a, &b).expect("a screw motion");
    assert!(
        (m[0] + 1.0).abs() < 1e-12 && (m[5] + 1.0).abs() < 1e-12 && (m[11] - 0.5).abs() < 1e-12,
        "{m:?}"
    );
    let mut bent = b.clone();
    bent[3][0] += 1e-6;
    assert!(rigid_fit(&a, &bent).is_none());
    // a mirror image is no proper motion
    let mirrored: Vec<[f64; 3]> = a.iter().map(|p| [-p[0], p[1], p[2]]).collect();
    assert!(rigid_fit(&a, &mirrored).is_none());
}

#[test]
fn copies_shorten_curves_and_lines_and_count_the_motions() {
    let curve = |poles: &[[f64; 3]]| {
        let mut r = vec![4.0, 2.0, poles.len() as f64, 0.0];
        for p in poles {
            r.extend(p);
        }
        r.extend([2.0, 0.0, 1.0, 3.0, 3.0]);
        r
    };
    let a = [[1.0, 0.0, 0.0], [1.0, 1.0, 0.1], [0.0, 1.0, 0.2]];
    let b: Vec<[f64; 3]> = a.iter().map(|p| [-p[0], -p[1], p[2] + 0.5]).collect();
    let mut c = Copies::default();
    let ends = [[0.0; 3], [9.0; 3]];
    assert_eq!(c.edge(0, curve(&a), ends), curve(&a));
    assert_eq!(c.edge(1, curve(&b), ends), vec![5.0, 0.0, 0.0]);
    assert_eq!(c.motions.len(), 1);
    // the same motion again is counted once
    let b2: Vec<[f64; 3]> = b.iter().map(|p| [-p[0], -p[1], p[2] + 0.5]).collect();
    assert_eq!(c.edge(2, curve(&b2), ends), vec![5.0, 0.0, 1.0]);
    // a straight degree-1 NURBS between the edge's vertices is a line
    let line = vec![
        4.0, 1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 9.0, 9.0, 9.0, 2.0, 0.0, 1.0, 2.0, 2.0,
    ];
    assert_eq!(c.edge(3, line, ends), vec![1.0]);
}
