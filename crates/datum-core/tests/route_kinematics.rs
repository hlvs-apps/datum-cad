//! W6a: the pure route / chain-motion math (`datum_core::route`), measured against closed
//! forms — circle chain closure (N·p vs circumference, chord geometry), the tensioner
//! bracket, the no-closure error, a conveyor-like loop (stadium ends + S + vertical tower,
//! per-point `up`) with hand-computed joint angles on its arcs, the OV6 full-circulation
//! finding a violation a one-pitch sweep never samples, the Lipschitz-split soundness
//! against dense brute-force sampling, the proven arc-length bound, and determinism.

use std::f64::consts::{PI, TAU};

use datum_core::geom::{PathUp, PointPathSpec};
use datum_core::route::{
    solve_closure, ChainSpec, Dof, LinkPattern, MotionSpan, MotionSpec, PairLimits, Ride, Route,
    RouteError, Tensioner, Verdict, CLOSURE_TOL,
};

type V3 = [f64; 3];

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V3, k: f64) -> V3 {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn tup(a: V3) -> (f64, f64, f64) {
    (a[0], a[1], a[2])
}

fn circle_spec(n: usize, r: f64) -> PointPathSpec {
    PointPathSpec {
        points: (0..n)
            .map(|i| {
                let a = TAU * i as f64 / n as f64;
                (r * a.cos(), r * a.sin(), 0.0)
            })
            .collect(),
        closed: true,
        up: PathUp::Fixed((0.0, 0.0, 1.0)),
    }
}

// ---------------------------------------------------------------------------------------
// A turtle that lays out track centrelines from straights and circular arcs, recording the
// floor normal (`up`) and the horizontal left normal at every point.
// ---------------------------------------------------------------------------------------

const STEP: f64 = 5.0;

struct Turtle {
    pos: V3,
    t: V3,
    l: V3,
    pts: Vec<V3>,
    ups: Vec<V3>,
    lefts: Vec<V3>,
    tags: Vec<&'static str>,
}

impl Turtle {
    fn new(pos: V3, t: V3, l: V3, tag: &'static str, push_start: bool) -> Turtle {
        let mut tu = Turtle {
            pos,
            t,
            l,
            pts: Vec::new(),
            ups: Vec::new(),
            lefts: Vec::new(),
            tags: Vec::new(),
        };
        if push_start {
            tu.push(tag);
        }
        tu
    }
    fn n(&self) -> V3 {
        cross(self.t, self.l)
    }
    fn push(&mut self, tag: &'static str) {
        self.pts.push(self.pos);
        self.ups.push(self.n());
        self.lefts.push(self.l);
        self.tags.push(tag);
    }
    fn straight(&mut self, len: f64, tag: &'static str) {
        let k = (len / STEP).ceil() as usize;
        let p0 = self.pos;
        for i in 1..=k {
            self.pos = add(p0, scale(self.t, len * i as f64 / k as f64));
            self.push(tag);
        }
    }
    /// A circular arc of radius `r` through `angle` (rad, > 0) bending toward `+side`
    /// (`plan`: the left normal; else the floor normal).
    fn arc(&mut self, r: f64, angle: f64, toward_left: bool, sign: f64, tag: &'static str) {
        let k = ((r * angle) / STEP).ceil() as usize;
        let (p0, t0) = (self.pos, self.t);
        let s0 = if toward_left { self.l } else { self.n() };
        for i in 1..=k {
            let b = angle * i as f64 / k as f64;
            self.pos = add(
                add(p0, scale(t0, r * b.sin())),
                scale(s0, sign * r * (1.0 - b.cos())),
            );
            self.t = add(scale(t0, b.cos()), scale(s0, sign * b.sin()));
            let s = sub(scale(s0, b.cos()), scale(t0, sign * b.sin()));
            if toward_left {
                self.l = s;
            }
            // (a vertical bend keeps `l`; the floor normal follows from t × l)
            self.push(tag);
        }
    }
}

/// Expected joint angles on a region of the conveyor loop: (yaw, pitch) for joints whose
/// links lie wholly on that circular arc.
fn expected_on(tag: &str, p: f64) -> Option<(f64, f64)> {
    let turn = |r: f64| 2.0 * (p / (2.0 * r)).asin();
    Some(match tag {
        "s_left" => (turn(125.0), 0.0),
        "s_right" => (-turn(125.0), 0.0),
        "bend_up" | "bend_up_ret" => (0.0, turn(80.0)),
        "bend_over" | "bend_over_ret" => (0.0, -turn(60.0)),
        "drive" | "idler" => (turn(20.0), 0.0),
        "s_left_ret" => (-turn(85.0), 0.0),
        "s_right_ret" => (turn(165.0), 0.0),
        _ => return None,
    })
}

struct Loop {
    spec: PointPathSpec,
    tags: Vec<&'static str>,
    weights: Vec<f64>,
}

/// A conveyor-like closed loop: the carrying run (load straight, an S in plan, a vertical
/// bend up, a vertical tower, a bend over the top, an exit straight), a half-turn round a
/// vertical-axis drive sprocket (R 20), the return run 40 mm to the side of the carrying
/// run, and a half-turn round the idler. `up` = the floor normal at every point. The
/// tensioner slides the idler outward (−x): weight 1 on its wrap, a 0→1 ramp along both
/// load straights.
fn conveyor_loop() -> Loop {
    let mut c = Turtle::new([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], "load", true);
    c.straight(60.0, "load");
    c.arc(125.0, PI / 3.0, true, 1.0, "s_left");
    c.arc(125.0, PI / 3.0, true, -1.0, "s_right");
    c.straight(30.0, "flat");
    c.arc(80.0, PI / 2.0, false, 1.0, "bend_up");
    c.straight(100.0, "tower");
    c.arc(60.0, PI / 2.0, false, -1.0, "bend_over");
    c.straight(50.0, "exit");
    let carry = c.pts.len();
    // The drive wrap (its last point is the return run's first).
    let mut d = Turtle::new(c.pos, c.t, c.l, "drive", false);
    d.arc(20.0, PI, true, 1.0, "drive");
    let mut pts = c.pts.clone();
    let mut ups = c.ups.clone();
    let mut tags = c.tags.clone();
    pts.extend_from_slice(&d.pts[..d.pts.len() - 1]);
    ups.extend_from_slice(&d.ups[..d.ups.len() - 1]);
    tags.extend_from_slice(&d.tags[..d.tags.len() - 1]);
    let ret_tag = |t: &str| -> &'static str {
        match t {
            "s_left" => "s_left_ret",
            "s_right" => "s_right_ret",
            "bend_up" => "bend_up_ret",
            "bend_over" => "bend_over_ret",
            "load" => "load_ret",
            _ => "ret",
        }
    };
    for i in (0..carry).rev() {
        pts.push(add(c.pts[i], scale(c.lefts[i], 40.0)));
        ups.push(c.ups[i]);
        tags.push(ret_tag(c.tags[i]));
    }
    let start = add(c.pts[0], scale(c.lefts[0], 40.0));
    let mut idl = Turtle::new(start, [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], "idler", false);
    idl.arc(20.0, PI, true, 1.0, "idler");
    pts.extend_from_slice(&idl.pts[..idl.pts.len() - 1]);
    ups.extend_from_slice(&idl.ups[..idl.ups.len() - 1]);
    tags.extend_from_slice(&idl.tags[..idl.tags.len() - 1]);
    let weights = pts
        .iter()
        .zip(&tags)
        .map(|(p, &tag)| match tag {
            "idler" => 1.0,
            "load" | "load_ret" => (1.0 - p[0] / 60.0).clamp(0.0, 1.0),
            _ => 0.0,
        })
        .collect();
    Loop {
        spec: PointPathSpec {
            points: pts.iter().copied().map(tup).collect(),
            closed: true,
            up: PathUp::PerPoint(ups.iter().copied().map(tup).collect()),
        },
        tags,
        weights,
    }
}

/// A rounded square (straight sides `side`, corner radius `r`) in the XY plane, starting
/// at the middle of the bottom side heading +x. The tensioner slides the right half +x:
/// weight 1 on the right side and its corners, a 0→1 ramp along the top and bottom sides.
fn rounded_square(side: f64, r: f64) -> Loop {
    let h = side / 2.0;
    let mut tu = Turtle::new(
        [0.0, -(h + r), 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        "bottom",
        true,
    );
    tu.straight(h, "bottom");
    tu.arc(r, PI / 2.0, true, 1.0, "corner_r");
    tu.straight(side, "right");
    tu.arc(r, PI / 2.0, true, 1.0, "corner_r");
    tu.straight(side, "top");
    tu.arc(r, PI / 2.0, true, 1.0, "corner_l");
    tu.straight(side, "left");
    tu.arc(r, PI / 2.0, true, 1.0, "corner_l");
    tu.straight(h, "bottom");
    // The last point is the first again: drop it.
    let n = tu.pts.len() - 1;
    let weights = tu.pts[..n]
        .iter()
        .zip(&tu.tags)
        .map(|(p, &tag)| match tag {
            "right" | "corner_r" => 1.0,
            "top" | "bottom" => ((p[0] + h) / side).clamp(0.0, 1.0),
            _ => 0.0,
        })
        .collect();
    Loop {
        spec: PointPathSpec {
            points: tu.pts[..n].iter().copied().map(tup).collect(),
            closed: true,
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        },
        tags: tu.tags[..n].to_vec(),
        weights,
    }
}

// ---------------------------------------------------------------------------------------
// Arc length, frames
// ---------------------------------------------------------------------------------------

/// The arc length of the route between parameters `0` and `u` by 8-point Gauss-Legendre
/// on sub-intervals of at most 0.05 (a reference far more accurate than the bound).
fn reference_arc(route: &Route, u: f64) -> f64 {
    const X: [f64; 4] = [
        0.183_434_642_495_649_8,
        0.525_532_409_916_329,
        0.796_666_477_413_626_7,
        0.960_289_856_497_536_3,
    ];
    const W: [f64; 4] = [
        0.362_683_783_378_362,
        0.313_706_645_877_887_3,
        0.222_381_034_453_374_5,
        0.101_228_536_290_376_3,
    ];
    let knots = route.point_params();
    let mut total = 0.0;
    let mut a = 0.0;
    for &k in &knots[1..] {
        let b = k.min(u);
        if b <= a {
            break;
        }
        let pieces = ((b - a) / 0.05).ceil().max(1.0) as usize;
        for i in 0..pieces {
            let (x0, x1) = (
                a + (b - a) * i as f64 / pieces as f64,
                a + (b - a) * (i + 1) as f64 / pieces as f64,
            );
            let (m, hw) = (0.5 * (x0 + x1), 0.5 * (x1 - x0));
            for (x, w) in X.iter().zip(W) {
                total += w * hw * norm(route.derivative_at_param(m + hw * x));
                total += w * hw * norm(route.derivative_at_param(m - hw * x));
            }
        }
        a = b;
    }
    total
}

#[test]
fn arc_length_is_within_its_proven_bound_everywhere() {
    for spec in [circle_spec(64, 50.0), conveyor_loop().spec] {
        let route = Route::from_point_path(&spec).unwrap();
        let bound = route.length_error_bound();
        assert!(bound > 0.0 && bound < 1e-4, "bound {bound}");
        let big_u = route.param_length();
        let l_ref = reference_arc(&route, big_u);
        assert!(
            (route.length() - l_ref).abs() <= bound + 1e-9,
            "L {} vs ref {l_ref} (bound {bound})",
            route.length()
        );
        for i in 1..40 {
            let u = big_u * (i as f64 * 0.618_033_988_75).fract();
            let s = route.arc_at_param(u);
            let s_ref = reference_arc(&route, u);
            assert!((s - s_ref).abs() <= bound + 1e-9, "u {u}: {s} vs {s_ref}");
            // The inverse is exact on the model.
            assert!((route.param_at_arc(s) - u).abs() < 1e-9);
        }
    }
}

#[test]
fn a_circle_route_has_circle_length_frames_and_laps() {
    let r = 50.0;
    let route = Route::from_point_path(&circle_spec(256, r)).unwrap();
    assert!(
        (route.length() - TAU * r).abs() < 1e-4,
        "{}",
        route.length()
    );
    for i in 0..16 {
        let s = route.length() * i as f64 / 16.0;
        let f = route.frame_at(s).unwrap();
        let radial = scale(f.origin, 1.0 / norm(f.origin));
        assert!((norm(f.origin) - r).abs() < 1e-5);
        assert!(dot(f.tangent, radial).abs() < 1e-4);
        assert!((f.up[2] - 1.0).abs() < 1e-12);
        // Left of a counter-clockwise loop is the centre.
        assert!(dot(f.lateral, radial) < -0.9999);
    }
    // Laps: one more lap is one more length, at the same point.
    let s = 17.3;
    let p0 = route.point_at(s);
    let p1 = route.point_at(s + route.length());
    assert!(norm(sub(p0, p1)) < 1e-9);
    assert!(
        (route.arc_at_param(route.param_at_arc(s) + route.param_length()) - s - route.length())
            .abs()
            < 1e-9
    );
}

#[test]
fn degenerate_routes_are_typed_errors() {
    // The kernel's geometry-free rule.
    let two = PointPathSpec {
        points: vec![(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
        closed: true,
        up: PathUp::Fixed((0.0, 0.0, 1.0)),
    };
    assert!(matches!(
        Route::from_point_path(&two),
        Err(RouteError::InvalidPath(_))
    ));
    // A path that runs along a fixed `up` (a vertical stretch with up = +Z).
    let vertical = PointPathSpec {
        points: vec![
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 10.0),
            (0.0, 0.0, 20.0),
            (5.0, 0.0, 30.0),
        ],
        closed: false,
        up: PathUp::Fixed((0.0, 0.0, 1.0)),
    };
    assert!(matches!(
        Route::from_point_path(&vertical),
        Err(RouteError::UpAlongPath { .. })
    ));
}

#[test]
fn the_conveyor_loop_frames_stay_upright() {
    let lp = conveyor_loop();
    let route = Route::from_point_path(&lp.spec).unwrap();
    let PathUp::PerPoint(ups) = &lp.spec.up else {
        unreachable!()
    };
    for (i, &u) in route.point_params()[..ups.len()].iter().enumerate() {
        let f = route.frame_at_param(u).unwrap();
        let want = [ups[i].0, ups[i].1, ups[i].2];
        assert!(
            dot(f.up, want) > 0.9999,
            "point {i} ({}): {:?}",
            lp.tags[i],
            f.up
        );
        assert!(dot(f.up, f.tangent).abs() < 1e-12);
        assert!((norm(f.lateral) - 1.0).abs() < 1e-12);
    }
    // Between the points too (the tower is vertical: a fixed +Z `up` would fail there).
    for k in 0..400 {
        let s = route.length() * k as f64 / 400.0;
        let f = route.frame_at(s).unwrap();
        assert!(dot(f.up, f.tangent).abs() < 1e-12);
    }
}

// ---------------------------------------------------------------------------------------
// Placement and closure
// ---------------------------------------------------------------------------------------

#[test]
fn a_chain_on_a_circle_closes_exactly_when_n_chords_fit() {
    let (n, p) = (12usize, 20.0);
    let r_fit = p / (2.0 * (PI / n as f64).sin());
    let chain = ChainSpec {
        links: n,
        pitch: p,
        closed: true,
    };
    let route = Route::from_point_path(&circle_spec(256, r_fit)).unwrap();
    for phase in [0.0, 3.7, 50.0] {
        let pl = route.place_chain(&chain, phase).unwrap();
        assert_eq!(pl.joints.len(), n);
        for w in pl.joints.windows(2) {
            let d = norm(sub(w[1].point, w[0].point));
            assert!((d - p).abs() < 1e-9, "chord {d}");
            assert!((norm(w[0].point) - r_fit).abs() < 1e-5);
        }
        let c = pl.closure.unwrap();
        assert!(c.gap.abs() < 1e-4 && c.residual.abs() < 1e-4, "{c:?}");
        assert!((pl.joints[0].arc - phase).abs() < 1e-9);
    }
    // A larger circle: N·p falls short of the circumference — the chord geometry predicts
    // both the closing link's stretch and the (negative) residual.
    let r = 40.0;
    let route = Route::from_point_path(&circle_spec(256, r)).unwrap();
    let pl = route.place_chain(&chain, 0.0).unwrap();
    let theta = 2.0 * (p / (2.0 * r)).asin();
    let closing = 2.0 * r * ((TAU - (n - 1) as f64 * theta) / 2.0).sin();
    let res = -2.0 * r * ((TAU - n as f64 * theta) / 2.0).sin();
    let c = pl.closure.unwrap();
    assert!(
        (c.gap - (closing - p)).abs() < 1e-4,
        "{} vs {}",
        c.gap,
        closing - p
    );
    assert!((c.residual - res).abs() < 1e-4, "{} vs {res}", c.residual);
    assert!(c.residual < 0.0 && c.gap > 0.0);
}

#[test]
fn open_chains_fit_or_report_the_joint_that_runs_off() {
    let spec = PointPathSpec {
        points: (0..11).map(|i| (i as f64 * 10.0, 0.0, 0.0)).collect(),
        closed: false,
        up: PathUp::Fixed((0.0, 0.0, 1.0)),
    };
    let route = Route::from_point_path(&spec).unwrap();
    let ok = ChainSpec {
        links: 4,
        pitch: 20.0,
        closed: false,
    };
    let pl = route.place_chain(&ok, 5.0).unwrap();
    assert_eq!(pl.joints.len(), 5);
    assert!((pl.joints[4].point[0] - 85.0).abs() < 1e-9);
    assert!(pl.closure.is_none());
    let long = ChainSpec { links: 6, ..ok };
    assert_eq!(
        route.place_chain(&long, 5.0),
        Err(RouteError::ChainLeavesPath { joint: 5 })
    );
    let closed = ChainSpec { closed: true, ..ok };
    assert!(matches!(
        route.place_chain(&closed, 0.0),
        Err(RouteError::InvalidChain { .. })
    ));
}

/// A circle whose right half stretches along +x with the tensioner (weight cos(angle)).
fn stretchy_circle(r: f64, travel: (f64, f64)) -> (Route, Tensioner) {
    let spec = circle_spec(64, r);
    let weights = spec
        .points
        .iter()
        .map(|&(x, _, _)| (x / r).max(0.0))
        .collect();
    (
        Route::from_point_path(&spec).unwrap(),
        Tensioner {
            direction: [1.0, 0.0, 0.0],
            weights,
            travel,
        },
    )
}

#[test]
fn the_tensioner_brackets_and_closes_the_loop() {
    let (n, p) = (12usize, 20.0);
    let chain = ChainSpec {
        links: n,
        pitch: p,
        closed: true,
    };
    // R 40 is too long a loop for 12 links of 20 (they need R 38.64): pulling the right
    // half in (t < 0) shortens it.
    let (route, tens) = stretchy_circle(40.0, (-10.0, 10.0));
    let lo = route.tensioned(&tens, -10.0).unwrap();
    let hi = route.tensioned(&tens, 10.0).unwrap();
    let r_lo = lo
        .place_chain(&chain, 0.0)
        .unwrap()
        .closure
        .unwrap()
        .residual;
    let r_hi = hi
        .place_chain(&chain, 0.0)
        .unwrap()
        .closure
        .unwrap()
        .residual;
    assert!(r_lo > 0.0 && r_hi < 0.0, "{r_lo} {r_hi}");
    let sol = solve_closure(&route, &tens, &chain, 0.0).unwrap();
    assert!(sol.residual.abs() <= CLOSURE_TOL, "{sol:?}");
    assert!(sol.t > -10.0 && sol.t < 0.0, "t = {}", sol.t);
    assert!((sol.slack_below - (sol.t + 10.0)).abs() < 1e-12);
    assert!((sol.slack_above - (10.0 - sol.t)).abs() < 1e-12);
    assert!(sol.gap.abs() < 1e-6, "gap {}", sol.gap);
    // The solved placement really is a closed chain of pitch p on the tensioned route.
    let at = route.tensioned(&tens, sol.t).unwrap();
    let again = at.place_chain(&chain, 0.0).unwrap();
    assert!(again.closure.unwrap().residual.abs() < 1e-6);
    for (a, b) in again.joints.iter().zip(&sol.placement.joints) {
        assert!(norm(sub(a.point, b.point)) < 1e-6);
    }
}

#[test]
fn no_closure_in_the_travel_is_a_typed_error_with_the_best_residual() {
    let chain = ChainSpec {
        links: 12,
        pitch: 20.0,
        closed: true,
    };
    // Only lengthening travel: the loop stays too long, the best residual is at t = 0.
    let (route, tens) = stretchy_circle(40.0, (0.0, 1.0));
    match solve_closure(&route, &tens, &chain, 0.0) {
        Err(RouteError::NoClosure {
            best_t,
            best_residual,
            residual_at_min,
            residual_at_max,
            ..
        }) => {
            assert_eq!(best_t, 0.0);
            assert_eq!(best_residual, residual_at_min);
            assert!(residual_at_min < 0.0 && residual_at_max < residual_at_min);
            let msg = solve_closure(&route, &tens, &chain, 0.0)
                .unwrap_err()
                .to_string();
            assert!(msg.contains("cannot close"), "{msg}");
        }
        other => panic!("expected NoClosure, got {other:?}"),
    }
    // A bad tensioner is its own error.
    let bad = Tensioner {
        weights: vec![1.0; 3],
        ..tens
    };
    assert!(matches!(
        solve_closure(&route, &bad, &chain, 0.0),
        Err(RouteError::InvalidTensioner { .. })
    ));
}

// ---------------------------------------------------------------------------------------
// The conveyor-like loop: closure, hand-computed angles, a motion check
// ---------------------------------------------------------------------------------------

/// The number of 20 mm links that closes the conveyor loop near mid-travel.
fn conveyor_ride_parts() -> (Loop, Route, Tensioner, ChainSpec) {
    let lp = conveyor_loop();
    let route = Route::from_point_path(&lp.spec).unwrap();
    let tens = Tensioner {
        direction: [-1.0, 0.0, 0.0],
        weights: lp.weights.clone(),
        travel: (-15.0, 15.0),
    };
    let p = 20.0;
    // Each link cuts its arc: a little more than the length / pitch would suggest.
    let links = ((route.length() - 8.0) / p).round() as usize;
    let chain = ChainSpec {
        links,
        pitch: p,
        closed: true,
    };
    (lp, route, tens, chain)
}

#[test]
fn the_conveyor_loop_closes_and_matches_hand_computed_angles_on_its_arcs() {
    let (lp, route, tens, chain) = conveyor_ride_parts();
    let sol = solve_closure(&route, &tens, &chain, 0.0).unwrap();
    assert!(sol.t.abs() < 10.0, "t = {}", sol.t);
    assert!(sol.residual.abs() <= CLOSURE_TOL);
    let ride = Ride::new(&route, &tens, chain, LinkPattern::uniform("link")).unwrap();
    let knots = route.point_params();
    let big_u = route.param_length();
    let tag_at = |u: f64| -> &'static str {
        let w = u.rem_euclid(big_u);
        let i = knots.partition_point(|&k| k <= w).saturating_sub(1);
        lp.tags[i.min(lp.tags.len() - 1)]
    };
    let mut checked = std::collections::BTreeMap::new();
    for k in 0..32 {
        let pose = ride.pose(k as f64 * chain.pitch / 32.0).unwrap();
        let n = chain.links;
        for j in 0..n {
            let ua = pose.joints[(j + n - 1) % n].param;
            let mut ub = pose.joints[(j + 1) % n].param;
            if ub < ua {
                ub += big_u;
            }
            // Both links wholly on one arc, a point spacing clear of its ends.
            let tag = tag_at(ua);
            let margin = STEP;
            let inside = (0..=40).all(|i| {
                let u = ua - margin + (ub - ua + 2.0 * margin) * i as f64 / 40.0;
                tag_at(u) == tag
            });
            let Some((yaw, pitch)) = expected_on(tag, chain.pitch) else {
                continue;
            };
            if !inside {
                continue;
            }
            let a = pose.joint_angles[j].angles;
            assert!(
                (a[Dof::Yaw as usize] - yaw).abs() < 2e-3
                    && (a[Dof::Pitch as usize] - pitch).abs() < 2e-3
                    && a[Dof::Twist as usize].abs() < 2e-3,
                "{tag}: joint {j} angles {a:?}, expected yaw {yaw} pitch {pitch}"
            );
            // The link riding the arc sags by the sagitta toward the centre.
            *checked.entry(tag).or_insert(0) += 1;
        }
    }
    for tag in [
        "s_left",
        "s_right",
        "bend_up",
        "bend_over",
        "drive",
        "idler",
        "s_left_ret",
        "s_right_ret",
        "bend_up_ret",
        "bend_over_ret",
    ] {
        assert!(
            checked.get(tag).copied().unwrap_or(0) > 0,
            "no joint checked on {tag}: {checked:?}"
        );
    }
}

#[test]
fn the_conveyor_motion_over_its_pattern_period_is_bounded() {
    let (_, route, tens, chain) = conveyor_ride_parts();
    let ride = Ride::new(&route, &tens, chain, LinkPattern::uniform("link")).unwrap();
    let deg = PI / 180.0;
    let spec = MotionSpec {
        span: MotionSpan::PatternPeriod,
        limits: vec![PairLimits {
            prev: 0,
            next: 0,
            ranges: [
                (-65.0 * deg, 65.0 * deg),
                (-30.0 * deg, 30.0 * deg),
                (-5.0 * deg, 5.0 * deg),
            ],
        }],
        ..MotionSpec::full_circulation(0.0)
    };
    let rep = ride.simulate(&spec).unwrap();
    assert!(rep.complete && !rep.refinement_capped);
    assert_eq!(rep.verdict(), Verdict::Pass, "{rep:#?}");
    let pair = rep.pair(0, 0).unwrap();
    let yaw = pair.dofs[Dof::Yaw as usize];
    // The sprocket wraps turn each joint by 60°: the worst yaw is there (spline ringing at
    // the wrap ends may add a little).
    assert!(
        yaw.max.value > 59.5 * deg && yaw.max.value < 62.0 * deg,
        "{yaw:?}"
    );
    assert!(yaw.bound_max - yaw.max.value <= spec.angle_resolution + 1e-12);
    let pitch = pair.dofs[Dof::Pitch as usize];
    assert!(
        pitch.max.value > 14.0 * deg && pitch.min.value < -19.0 * deg,
        "{pitch:?}"
    );
    // The tensioner stays inside its travel; the wraps sag the links by ~the sagitta.
    assert!(rep.tension.slack_below > 0.0 && rep.tension.slack_above > 0.0);
    let sag = 20.0 - (400.0_f64 - 100.0).sqrt();
    let dev = rep.deviation[0];
    assert!((dev.sampled - sag).abs() < 0.05, "{dev:?}");
    assert!(dev.bound >= dev.sampled);
    assert!(
        dev.lateral > 2.5,
        "the sag points to the wrap centre (left): {dev:?}"
    );
}

// ---------------------------------------------------------------------------------------
// OV6: one pitch is not the period
// ---------------------------------------------------------------------------------------

/// A 32-link chain with a paddle every 8th link (`P, B, A, B, A, B, A, B`) on a rounded
/// square whose four tight corners are ~8 links apart. The (B, P) joints may yaw at most 10°.
fn paddle_square() -> (Route, Tensioner, ChainSpec, LinkPattern) {
    let lp = rounded_square(150.0, 6.0);
    let route = Route::from_point_path(&lp.spec).unwrap();
    let tens = Tensioner {
        direction: [1.0, 0.0, 0.0],
        weights: lp.weights,
        travel: (-30.0, 30.0),
    };
    let chain = ChainSpec {
        links: 32,
        pitch: 20.0,
        closed: true,
    };
    let pattern = LinkPattern::new(
        vec!["P".into(), "B".into(), "A".into()],
        vec![0, 1, 2, 1, 2, 1, 2, 1],
    )
    .unwrap();
    (route, tens, chain, pattern)
}

fn paddle_limits() -> Vec<PairLimits> {
    let ten = 10.0 * PI / 180.0;
    vec![PairLimits {
        prev: 1,
        next: 0,
        ranges: [(-ten, ten), (-PI, PI), (-PI, PI)],
    }]
}

#[test]
fn a_violation_only_a_full_circulation_samples_is_found() {
    let (route, tens, chain, pattern) = paddle_square();
    assert_eq!(pattern.period(), 8);
    let ride = Ride::new(&route, &tens, chain, pattern).unwrap();
    let base = MotionSpec {
        limits: paddle_limits(),
        angle_resolution: 1.0 * PI / 180.0,
        ..MotionSpec::full_circulation(0.0)
    };
    // One pitch: the (B, P) joints (every 8th) stay on straights the whole window.
    let one_pitch = ride
        .simulate(&MotionSpec {
            span: MotionSpan::Window { end: chain.pitch },
            ..base.clone()
        })
        .unwrap();
    assert!(!one_pitch.complete);
    let bp = one_pitch.pair(1, 0).unwrap().dofs[Dof::Yaw as usize];
    assert_eq!(bp.verdict, Verdict::Pass, "one pitch {bp:?}");
    // ... yet other joints do turn the corners inside that window.
    let ab = one_pitch.pair(2, 1).unwrap().dofs[Dof::Yaw as usize];
    assert!(ab.max.value > 30.0 * PI / 180.0, "{ab:?}");
    assert_eq!(one_pitch.verdict(), Verdict::Indeterminate);
    // The complete circulation finds the (B, P) joints turning the corners.
    let full = ride.simulate(&base).unwrap();
    assert!(full.complete);
    let bp = full.pair(1, 0).unwrap().dofs[Dof::Yaw as usize];
    assert_eq!(bp.verdict, Verdict::Fail, "full {bp:?}");
    assert!(bp.max.value > 30.0 * PI / 180.0);
    assert_eq!(bp.max.index % 8, 0, "a (B, P) joint");
    assert!(
        bp.max.phase > chain.pitch,
        "found outside the one-pitch window"
    );
    assert_eq!(full.verdict(), Verdict::Fail);
    // The derived pattern period (joint 0 to where joint 8 was) finds it too, cheaper.
    let period = ride
        .simulate(&MotionSpec {
            span: MotionSpan::PatternPeriod,
            ..base.clone()
        })
        .unwrap();
    assert!(period.complete && period.samples < full.samples);
    let bp_p = period.pair(1, 0).unwrap().dofs[Dof::Yaw as usize];
    assert_eq!(bp_p.verdict, Verdict::Fail);
    assert!((bp_p.max.value - bp.max.value).abs() < base.angle_resolution);
}

#[test]
fn the_pattern_period_is_an_exact_period() {
    let (route, tens, chain, pattern) = paddle_square();
    let ride = Ride::new(&route, &tens, chain, pattern.clone()).unwrap();
    let start = 3.0;
    let a = ride.pose(start).unwrap();
    let m = pattern.period();
    let end = route.arc_at_param(a.joints[m].param);
    let b = ride.pose(end).unwrap();
    assert!((a.tension - b.tension).abs() < 1e-6);
    let n = chain.links;
    for j in 0..n {
        let pa = a.joints[(j + m) % n].point;
        let pb = b.joints[j].point;
        assert!(norm(sub(pa, pb)) < 1e-5, "joint {j}");
        assert_eq!(a.links[(j + m) % n].kind, b.links[j].kind);
    }
    // A pattern that does not tile the chain has no derived period.
    let odd = LinkPattern::new(vec!["A".into(), "B".into()], vec![0, 1, 1, 0, 1]).unwrap();
    let ride = Ride::new(&route, &tens, chain, odd).unwrap();
    assert!(matches!(
        ride.simulate(&MotionSpec {
            span: MotionSpan::PatternPeriod,
            ..MotionSpec::full_circulation(0.0)
        }),
        Err(RouteError::InvalidMotion { .. })
    ));
}

// ---------------------------------------------------------------------------------------
// Lipschitz soundness, determinism
// ---------------------------------------------------------------------------------------

#[test]
fn dense_sampling_never_exceeds_the_certified_bounds() {
    let (route, tens, chain, pattern) = paddle_square();
    let ride = Ride::new(&route, &tens, chain, pattern).unwrap();
    let spec = MotionSpec {
        angle_resolution: 2.0 * PI / 180.0,
        deviation_resolution: 0.05,
        ..MotionSpec::full_circulation(0.0)
    };
    let rep = ride.simulate(&spec).unwrap();
    assert!(!rep.refinement_capped);
    // The certified bounds are within the resolution of the worst samples.
    for pr in &rep.pairs {
        for d in &pr.dofs {
            assert!(
                d.bound_max >= d.max.value
                    && d.bound_max - d.max.value <= spec.angle_resolution + 1e-12
            );
            assert!(
                d.bound_min <= d.min.value
                    && d.min.value - d.bound_min <= spec.angle_resolution + 1e-12
            );
        }
    }
    // Brute force: 1500 evenly spaced phases (independent of the adaptive samples).
    let n = chain.links;
    let dense = 1500;
    let tol = 1e-9;
    for i in 0..dense {
        let phase = route.length() * (i as f64 + 0.37) / dense as f64;
        let pose = ride.pose(phase).unwrap();
        for j in 0..n {
            let kp = (pose.links[(j + n - 1) % n].kind, pose.links[j].kind);
            let pr = rep.pair(kp.0, kp.1).unwrap();
            for (d, &v) in pose.joint_angles[j].angles.iter().enumerate() {
                assert!(
                    v <= pr.dofs[d].bound_max + tol && v >= pr.dofs[d].bound_min - tol,
                    "phase {phase} joint {j} dof {d}: {v} outside [{}, {}]",
                    pr.dofs[d].bound_min,
                    pr.dofs[d].bound_max
                );
            }
        }
        for l in &pose.links {
            let kd = rep.deviation.iter().find(|k| k.kind == l.kind).unwrap();
            assert!(l.deviation.sampled <= kd.bound + tol);
        }
        assert!(pose.tension >= tens.travel.0 && pose.tension <= tens.travel.1);
        // The certified tensioner envelope covers turning points between the samples.
        assert!(
            pose.tension <= rep.tension.bound_max + tol
                && pose.tension >= rep.tension.bound_min - tol,
            "phase {phase}: t {} outside [{}, {}]",
            pose.tension,
            rep.tension.bound_min,
            rep.tension.bound_max
        );
    }
}

#[test]
fn the_motion_check_is_deterministic() {
    let (route, tens, chain, pattern) = paddle_square();
    let ride = Ride::new(&route, &tens, chain, pattern).unwrap();
    let spec = MotionSpec {
        span: MotionSpan::PatternPeriod,
        limits: paddle_limits(),
        ..MotionSpec::full_circulation(1.25)
    };
    let a = ride.simulate(&spec).unwrap();
    let b = ride.simulate(&spec).unwrap();
    assert_eq!(a, b);
    assert_eq!(format!("{a:?}"), format!("{b:?}"));
    let route2 = Route::from_point_path(&rounded_square(150.0, 6.0).spec).unwrap();
    assert_eq!(route, route2);
}

#[test]
fn the_stub_backend_cannot_sample_a_spine() {
    use datum_core::geom::GeometryBackend;
    let mut stub = datum_core::geom::StubBackend::new();
    let err = stub
        .sample_point_path_spine(&circle_spec(8, 10.0), &[0.0])
        .unwrap_err();
    assert!(
        err.message.contains("sample_point_path_spine"),
        "{}",
        err.message
    );
}

/// The angle (rad) of the rotation between two link frames.
fn frame_turn(a: &datum_core::route::LinkPose, b: &datum_core::route::LinkPose) -> f64 {
    // trace(Ra^T Rb) = x_a·x_b + y_a·y_b + z_a·z_b
    let tr = dot(a.x, b.x) + dot(a.y, b.y) + dot(a.z, b.z);
    ((tr - 1.0) / 2.0).clamp(-1.0, 1.0).acos()
}

/// W6b: `Ride::motion_between`'s certified per-link travel / turn and tensioner bounds hold
/// against DENSE sampling inside each interval (the path length and rotation path of every
/// link frame, the tensioner's variation), on the paddle square (arcs + straights) and the
/// conveyor loop (a tensioner, S-bends, a vertical tower) — the bounds the clearance check
/// relies on, including the monotone (endpoint-difference) and chord-perpendicular terms.
#[test]
fn link_motion_bounds_hold_under_dense_sampling() {
    let (route_a, tens_a, chain_a, pattern_a) = paddle_square();
    let (_, route_b, tens_b, chain_b) = conveyor_ride_parts();
    let cases = [
        (route_a, tens_a, chain_a, pattern_a),
        (route_b, tens_b, chain_b, LinkPattern::uniform("link")),
    ];
    for (route, tens, chain, pattern) in &cases {
        let ride = Ride::new(route, tens, *chain, pattern.clone()).unwrap();
        let n = chain.links;
        let len = route.length();
        let mut checked = 0;
        for i in 0..40 {
            let a_phase = len * (i as f64 + 0.13) / 40.0;
            for h in [0.05, 0.2, 0.8, 3.0] {
                let a = ride.sample_at(a_phase, None).unwrap();
                let b = ride.sample_at(a_phase + h, Some(a.pose().tension)).unwrap();
                let Some(m) = ride.motion_between(&a, &b) else {
                    continue;
                };
                checked += 1;
                // Dense sub-sampling of the true motion (each pose a closure solution to within
                // the solver's tolerances: the summed steps carry that noise, hence the 1e-5).
                let steps = 40;
                let mut prev = a.pose().clone();
                let mut travel = vec![0.0; n];
                let mut turn = vec![0.0; n];
                let mut tension = 0.0;
                for s in 1..=steps {
                    let ph = a_phase + h * s as f64 / steps as f64;
                    let cur = ride.pose(ph).unwrap();
                    for k in 0..n {
                        travel[k] += norm(sub(cur.links[k].origin, prev.links[k].origin));
                        turn[k] += frame_turn(&prev.links[k], &cur.links[k]);
                    }
                    tension += (cur.tension - prev.tension).abs();
                    prev = cur;
                }
                for k in 0..n {
                    assert!(
                        travel[k] <= m.travel[k] * (1.0 + 1e-9) + 1e-5,
                        "phase {a_phase} h {h} link {k}: travel {} > bound {} (arc err {}, arc {} -> {}, t {} -> {})",
                        travel[k],
                        m.travel[k],
                        route.length_error_bound(),
                        a.pose().joints[k].arc,
                        b.pose().joints[k].arc,
                        a.pose().tension,
                        b.pose().tension
                    );
                    assert!(
                        turn[k] <= m.turn[k] * (1.0 + 1e-9) + 1e-6,
                        "phase {a_phase} h {h} link {k}: turn {} > bound {}",
                        turn[k],
                        m.turn[k]
                    );
                }
                assert!(
                    tension <= m.tension + 1e-5,
                    "tension {tension} > {}",
                    m.tension
                );
            }
        }
        assert!(checked >= 20, "too few enclosable intervals: {checked}");
    }
}
