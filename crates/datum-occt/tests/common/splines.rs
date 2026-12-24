//! Splines by their formula, and plates that have one for an edge.

use std::fmt::Write as _;

use super::tessellated::{step_product, STEP_END, STEP_HEAD};

/// A spline curve over [0, 1] with single knots at `inner`: x, y and a weight.
#[derive(Clone, Debug)]
pub struct Spline {
    pub poles: Vec<[f64; 3]>,
    pub inner: Vec<f64>,
}

impl Spline {
    pub fn degree(&self) -> usize {
        self.poles.len() - 1 - self.inner.len()
    }

    /// The point at `t`, by de Boor's steps.
    pub fn at(&self, t: f64) -> [f64; 2] {
        let p = self.degree();
        let knot = |i: usize| match i.checked_sub(p + 1) {
            None => 0.0,
            Some(k) => self.inner.get(k).copied().unwrap_or(1.0),
        };
        let span = p + self.inner.iter().take_while(|k| **k <= t).count();
        let mut d: Vec<[f64; 3]> = (span - p..=span)
            .map(|i| {
                let [x, y, w] = self.poles[i];
                [x * w, y * w, w]
            })
            .collect();
        for step in 1..=p {
            for m in (step..=p).rev() {
                let i = span - p + m;
                let part = (t - knot(i)) / (knot(i + p + 1 - step) - knot(i));
                d[m] = [0, 1, 2].map(|c| (1.0 - part) * d[m - 1][c] + part * d[m][c]);
            }
        }
        [d[p][0] / d[p][2], d[p][1] / d[p][2]]
    }

    /// How far the points between `t0` and `t1` are from those at the same part of the way along the chord,
    /// seen at `n` of them.
    pub fn beside_chord(&self, [t0, t1]: [f64; 2], n: usize) -> f64 {
        let (a, b) = (self.at(t0), self.at(t1));
        (1..n)
            .map(|k| {
                let part = k as f64 / n as f64;
                let p = self.at(t0 + part * (t1 - t0));
                let [x, y] = [0, 1].map(|c| p[c] - a[c] - part * (b[c] - a[c]));
                x.hypot(y)
            })
            .fold(0.0, f64::max)
    }
}

/// A STEP file of the plate between z = 0 and `high` whose outline is `edge`, which runs along +x between
/// two places of one y, and three straight lines round to it by `back`, a larger y.
pub fn plate(edge: &Spline, back: f64, high: f64) -> String {
    let (from, to) = (edge.at(0.0), edge.at(1.0));
    prism(edge, &[from, to, [to[0], back], [from[0], back]], high)
}

/// The same with `edge` alone for the outline, which ends where it begins and runs round to the left.
pub fn drop(edge: &Spline, high: f64) -> String {
    prism(edge, &[edge.at(0.0)], high)
}

/// The body between z = 0 and `high` over the `corners`, from the first to the next along `edge` and on in
/// straight lines.
fn prism(edge: &Spline, corners: &[[f64; 2]], high: f64) -> String {
    let mut out = String::from(STEP_HEAD);
    let point = |id: usize, [x, y, z]: [f64; 3]| {
        format!("#{id} = CARTESIAN_POINT('',({x:.12},{y:.12},{z:.12}));\n")
    };
    let way = |id: usize, [x, y, z]: [f64; 3]| {
        format!("#{id} = DIRECTION('',({x:.12},{y:.12},{z:.12}));\n")
    };
    out += &way(20, [0.0, 0.0, 1.0]);
    out += "#21 = VECTOR('',#20,1.);\n";
    let mut faces = Vec::new();
    let n = corners.len();
    for (k, z) in [0.0, high].into_iter().enumerate() {
        for (i, &[x, y]) in corners.iter().enumerate() {
            let (id, next) = (1000 * (k + 1) + 20 * i, 1000 * (k + 1) + 20 * ((i + 1) % n));
            out += &point(id, [x, y, z]);
            writeln!(out, "#{} = VERTEX_POINT('',#{id});", id + 1).expect("write");
            let curve = if i == 0 {
                let first = 10_000 * (k + 1);
                for (j, [x, y, _]) in edge.poles.iter().enumerate() {
                    out += &point(first + j, [*x, *y, z]);
                }
                let poles: Vec<String> = (0..edge.poles.len())
                    .map(|j| format!("#{}", first + j))
                    .collect();
                let d = edge.degree();
                let ends = |inner: Vec<String>, end: [String; 2]| {
                    let [a, b] = end;
                    [vec![a], inner, vec![b]].concat().join(",")
                };
                format!(
                    "B_SPLINE_CURVE_WITH_KNOTS('',{d},({}),.UNSPECIFIED.,.F.,.F.,({}),({}),.UNSPECIFIED.)",
                    poles.join(","),
                    ends(vec!["1".into(); edge.inner.len()], [(d + 1).to_string(), (d + 1).to_string()]),
                    ends(edge.inner.iter().map(|x| format!("{x:.12}")).collect(), ["0.".into(), "1.".into()]),
                )
            } else {
                let [u, v] = corners[(i + 1) % n];
                let long = (u - x).hypot(v - y);
                out += &way(id + 2, [(u - x) / long, (v - y) / long, 0.0]);
                writeln!(out, "#{} = VECTOR('',#{},1.);", id + 3, id + 2).expect("write");
                format!("LINE('',#{id},#{})", id + 3)
            };
            writeln!(
                out,
                "#{} = {curve};\n#{} = EDGE_CURVE('',#{},#{},#{},.T.);",
                id + 4,
                id + 5,
                id + 1,
                next + 1,
                id + 4
            )
            .expect("write");
        }
    }
    let plane = |id: usize, at: usize, normal: [f64; 3], along: [f64; 3]| {
        way(id + 1, normal)
            + &way(id + 2, along)
            + &format!(
                "#{} = AXIS2_PLACEMENT_3D('',#{at},#{},#{});\n#{id} = PLANE('',#{});\n",
                id + 3,
                id + 1,
                id + 2,
                id + 3
            )
    };
    let mut face = |out: &mut String,
                    id: usize,
                    edges: &[(usize, bool)],
                    surface: usize,
                    same: bool| {
        let mark = |x: bool| if x { ".T." } else { ".F." };
        let mut loop_of = Vec::new();
        for (j, (e, forward)) in edges.iter().enumerate() {
            writeln!(
                out,
                "#{} = ORIENTED_EDGE('',*,*,#{e},{});",
                id + 5 + j,
                mark(*forward)
            )
            .expect("write");
            loop_of.push(format!("#{}", id + 5 + j));
        }
        writeln!(
            out,
            "#{} = EDGE_LOOP('',({}));\n#{} = FACE_BOUND('',#{},.T.);\n#{id} = ADVANCED_FACE('',(#{}),#{surface},{});",
            id + 1,
            loop_of.join(","),
            id + 2,
            id + 1,
            id + 2,
            mark(same)
        )
        .expect("write");
        faces.push(format!("#{id}"));
    };
    let edge_of = |k: usize, i: usize| 1000 * (k + 1) + 20 * (i % n) + 5;
    for i in 0..n {
        let id = 3000 + 20 * i;
        let bottom = 1000 + 20 * i;
        writeln!(
            out,
            "#{id} = LINE('',#{bottom},#21);\n#{} = EDGE_CURVE('',#{},#{},#{id},.T.);",
            id + 1,
            bottom + 1,
            bottom + 1001
        )
        .expect("write");
    }
    let upright = |i: usize| 3001 + 20 * (i % n);
    for (k, id) in [(0, 4000), (1, 4100)] {
        out += &plane(id, 1000 * (k + 1), [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        let order: Vec<(usize, bool)> = match k {
            0 => (0..n).rev().map(|i| (edge_of(0, i), false)).collect(),
            _ => (0..n).map(|i| (edge_of(1, i), true)).collect(),
        };
        face(&mut out, id + 20, &order, id, k == 1);
    }
    for i in 0..n {
        let id = 5000 + 100 * i;
        if i == 0 {
            writeln!(out, "#{id} = SURFACE_OF_LINEAR_EXTRUSION('',#1004,#21);").expect("write");
        } else {
            let (a, b) = (corners[i], corners[(i + 1) % n]);
            let long = (b[0] - a[0]).hypot(b[1] - a[1]);
            let [u, v] = [0, 1].map(|c| (b[c] - a[c]) / long);
            out += &plane(id, 1000 + 20 * i, [v, -u, 0.0], [u, v, 0.0]);
        }
        let around = [
            (edge_of(0, i), true),
            (upright(i + 1), true),
            (edge_of(1, i), false),
            (upright(i), false),
        ];
        face(&mut out, id + 20, &around, id, true);
    }
    writeln!(
        out,
        "#6000 = CLOSED_SHELL('',({}));\n#6001 = MANIFOLD_SOLID_BREP('plate',#6000);",
        faces.join(",")
    )
    .expect("write");
    out + &step_product(100, "plate", &["#6001".to_string()]) + STEP_END
}
