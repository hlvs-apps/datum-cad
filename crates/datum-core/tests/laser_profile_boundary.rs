//! CutProfile's public kernel-data boundary rejects unusable contours before
//! the manufacturing writers can turn them into cutter paths.
use datum_core::laser::CutProfile;

fn rectangular_loops(rects: &[[f64; 4]]) -> Vec<f64> {
    let mut records = vec![3.0]; // sheet thickness
    for (id, &[x0, y0, x1, y1]) in rects.iter().enumerate() {
        for (x, y) in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)] {
            records.extend_from_slice(&[id as f64, x, y, 0.0]);
        }
    }
    records
}

// Value: protects=invalid numeric records and physically overlapping or touching cut loops cannot be serialized;
// fails_when=a damaged kernel response is accepted, an intersecting hole is cut, or disjoint interior holes are refused;
// why_new=well-formed physical solids cannot supply malformed boundary records to the production API; seam=none; no_claim=kernel extraction.
#[test]
fn only_complete_finite_contours_with_disjoint_interior_holes_are_accepted() {
    let outline = [0.0, 0.0, 12.0, 10.0];
    let hole = [2.0, 2.0, 4.0, 4.0];
    let valid = rectangular_loops(&[hole, [6.0, 2.0, 9.0, 4.0], outline]);
    assert!(CutProfile::from_records(&valid, 0.0).is_ok());
    let mut truncated = valid.clone();
    truncated.pop();
    let mut nonfinite = valid.clone();
    nonfinite[2] = f64::NAN;
    let mut missing_loop = valid;
    missing_loop[1] = 2.0;
    for invalid in [
        truncated,
        nonfinite,
        missing_loop,
        rectangular_loops(&[[0.0, 2.0, 4.0, 4.0], outline]), // hole touches the outline
        rectangular_loops(&[hole, [3.0, 3.0, 5.0, 5.0], outline]), // two holes cross
        rectangular_loops(&[hole, [4.0, 2.0, 6.0, 4.0], outline]), // two holes share an edge
    ] {
        assert!(
            CutProfile::from_records(&invalid, 0.0).is_err(),
            "accepted {invalid:?}"
        );
    }
}

type Loop = Vec<(f64, f64, f64)>; // x, y, bulge

/// `inner` as a cut inside a large plate, or as the only outline.
fn records(inner: Option<&Loop>, outline: &Loop) -> Vec<f64> {
    let mut records = vec![3.0];
    for (id, line) in inner.into_iter().chain([outline]).enumerate() {
        for &(x, y, bulge) in line {
            records.extend_from_slice(&[id as f64, x, y, bulge]);
        }
    }
    records
}

fn straight(points: &[(f64, f64)]) -> Loop {
    points.iter().map(|&(x, y)| (x, y, 0.0)).collect()
}

fn plate() -> Loop {
    straight(&[
        (-200.0, -200.0),
        (200.0, -200.0),
        (200.0, 200.0),
        (-200.0, 200.0),
    ])
}

/// A wedge of `degrees` with its tip at the origin, open towards +Y, as a hole and as a notch
/// of the plate's upper edge.
fn wedge(degrees: f64) -> [Vec<f64>; 2] {
    let half = 90.0 * (degrees / 2.0).to_radians().tan();
    let hole = straight(&[(0.0, 0.0), (half, 90.0), (-half, 90.0)]);
    let notch = straight(&[
        (-200.0, -50.0),
        (200.0, -50.0),
        (200.0, 90.0),
        (half, 90.0),
        (0.0, 0.0),
        (-half, 90.0),
        (-200.0, 90.0),
    ]);
    [records(Some(&hole), &plate()), records(None, &notch)]
}

/// The vertices of all cut paths.
fn path_points(profile: &CutProfile) -> Vec<(f64, f64)> {
    let dxf = profile.dxf();
    let lines: Vec<&str> = dxf.lines().collect();
    let (pairs, _) = lines.as_chunks::<2>();
    pairs
        .windows(2)
        .filter(|p| p[0][0] == "10" && p[1][0] == "20")
        .map(|p| (p[0][1].parse().unwrap(), p[1][1].parse().unwrap()))
        .collect()
}

/// The place a refusal names.
fn place(records: &[f64], kerf: f64) -> (f64, f64) {
    let error = CutProfile::from_records(records, kerf).expect_err("must be refused");
    let text = error.message;
    let (_, rest) = text
        .split_once("at (")
        .unwrap_or_else(|| panic!("no place in: {text}"));
    let (x, y) = rest.split_once(") mm").unwrap().0.split_once(", ").unwrap();
    (x.parse().unwrap(), y.parse().unwrap())
}

#[test]
fn the_beam_may_round_a_corner_of_fifteen_degrees_and_more() {
    for kerf in [0.001, 0.1, 0.5, 2.0] {
        for degrees in [120.0, 90.0, 61.0, 59.0, 45.0, 30.0, 20.0, 15.1_f64] {
            for records in wedge(degrees) {
                let profile = CutProfile::from_records(&records, kerf)
                    .unwrap_or_else(|e| panic!("{degrees} degrees, kerf {kerf}: {}", e.message));
                // The path turns where the beam touches both sides.
                let nearest = path_points(&profile)
                    .iter()
                    .map(|p| p.0.hypot(p.1))
                    .fold(f64::INFINITY, f64::min);
                let turn = kerf / 2.0 / (degrees / 2.0).to_radians().sin();
                assert!(
                    (nearest - turn).abs() < 1e-6 * turn.max(1.0),
                    "{degrees} degrees, kerf {kerf}: turns at {nearest}, not {turn}"
                );
            }
        }
        for degrees in [14.9, 10.0, 5.0] {
            for records in wedge(degrees) {
                let (x, y) = place(&records, kerf);
                let turn = kerf / 2.0 / (degrees / 2.0_f64).to_radians().sin();
                assert!(
                    x.abs() < 0.2 * turn + 0.001 && y > -0.001 && y < turn + 0.001,
                    "{degrees} degrees, kerf {kerf}: named ({x}, {y})"
                );
            }
        }
    }
}

#[test]
fn a_slot_narrower_than_the_kerf_is_refused_where_it_is() {
    let kerf = 1.0;
    for width in [0.3, 0.7, 0.95, 0.999] {
        for depth in [1.0, 1.5, 3.0, 20.0] {
            // A flat end, and a pointed one of 60 degrees.
            for tip in [0.0, width * 0.75_f64.sqrt()] {
                let half = width / 2.0;
                let notched = straight(&[
                    (-20.0, 0.0),
                    (20.0, 0.0),
                    (20.0, 30.0),
                    (half, 30.0),
                    (half, 30.0 - depth),
                    (0.0, 30.0 - depth - tip),
                    (-half, 30.0 - depth),
                    (-half, 30.0),
                    (-20.0, 30.0),
                ]);
                let (x, y) = place(&records(None, &notched), kerf);
                assert!(
                    x.abs() <= half + 0.001 && y < 30.0 && y >= 30.0 - depth - tip - 0.001,
                    "{width} x {depth}: named ({x}, {y})"
                );
            }
        }
    }
}

/// A slot at the tip of a corner is lost like one in a straight side: the corner narrows, its slot
/// does not.
#[test]
fn a_slot_at_the_tip_of_a_corner_is_refused_where_it_is() {
    for kerf in [0.02, 0.2, 2.0] {
        for degrees in [16.0, 30.0, 60.0, 90.0, 150.0_f64] {
            let slope = (degrees / 2.0).to_radians().tan();
            let (half, depth) = (0.125 * kerf, 1.5 * kerf);
            let (mouth, top, far) = (half / slope, 40.0, 40.0 * slope);
            // The slot ends flat, in a point of 60 degrees and in one it reaches at 8 degrees.
            let point = half * 3.0_f64.sqrt();
            let taper = half / 4.0_f64.to_radians().tan();
            let ends: [&[(f64, f64)]; 3] = [
                &[(-half, mouth - depth), (half, mouth - depth)],
                &[
                    (-half, mouth - depth),
                    (0.0, mouth - depth - point),
                    (half, mouth - depth),
                ],
                &[(0.0, mouth - taper)],
            ];
            for end in ends {
                let mut hole = vec![
                    (half, mouth),
                    (far, top),
                    (far, top + 50.0),
                    (-far, top + 50.0),
                    (-far, top),
                    (-half, mouth),
                ];
                hole.extend_from_slice(end);
                let (x, y) = place(&records(Some(&straight(&hole)), &plate()), kerf);
                let deepest = end.iter().map(|p| p.1).fold(mouth, f64::min);
                assert!(
                    x.abs() <= half + 0.001 && y < mouth + 0.001 && y > deepest - 0.001,
                    "{degrees} degrees, kerf {kerf}, {end:?}: named ({x}, {y})"
                );
            }
        }
    }
}

/// The sides of a corner may bend and its tip may be cut off, as long as it narrows.
#[test]
fn a_corner_that_narrows_unevenly_is_accepted() {
    let kerf = 0.2;
    let cut = |low: &[(f64, f64, f64)]| {
        let mut hole = vec![(20.0, 60.0, 0.0), (-20.0, 60.0, 0.0)];
        hole.extend_from_slice(low);
        CutProfile::from_records(&records(Some(&hole), &plate()), kerf).map_err(|e| e.message)
    };
    // 36 degrees down to y = 0.3, then 20 degrees to the tip, and the same tip cut off flat.
    let bend = 0.3 * 10.0_f64.to_radians().tan();
    cut(&[(-bend, 0.3, 0.0), (0.0, 0.0, 0.0), (bend, 0.3, 0.0)]).unwrap();
    let flat = bend / 3.0;
    cut(&[
        (-bend, 0.3, 0.0),
        (-flat, 0.1, 0.0),
        (flat, 0.1, 0.0),
        (bend, 0.3, 0.0),
    ])
    .unwrap();
    // Two teeth side by side are two tips.
    let teeth = [
        (-0.06, 0.3),
        (-0.045, 0.0),
        (0.0, 0.2),
        (0.045, 0.0),
        (0.06, 0.3),
    ];
    let refused = cut(&teeth.map(|(x, y)| (x, y, 0.0))).unwrap_err();
    assert!(refused.contains("does not reach the edge"), "{refused}");
}

#[test]
fn a_neck_and_a_hole_the_beam_cannot_pass_are_named() {
    // Two rooms joined by a neck half as wide as the kerf.
    let rooms = straight(&[
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 4.95),
        (14.0, 4.95),
        (14.0, 0.0),
        (24.0, 0.0),
        (24.0, 10.0),
        (14.0, 10.0),
        (14.0, 5.05),
        (10.0, 5.05),
        (10.0, 10.0),
        (0.0, 10.0),
    ]);
    let (x, y) = place(&records(Some(&rooms), &plate()), 0.2);
    assert!(
        (10.0..=14.0).contains(&x) && (y - 5.0).abs() < 0.2,
        "({x}, {y})"
    );
    // A round hole of 0.1 mm around (5, 7).
    let hole = vec![(4.95, 7.0, 1.0), (5.05, 7.0, 1.0)];
    assert_eq!(place(&records(Some(&hole), &plate()), 0.2), (5.0, 7.0));
}

/// Sides of circles: `bulge` > 0 widens the hole between the tips, < 0 narrows it.
#[test]
fn corners_between_arcs_are_judged_where_the_beam_touches_them() {
    let sides = |n: usize, bulge: f64| -> Loop {
        (0..n)
            .map(|i| {
                let turn = std::f64::consts::TAU * i as f64 / n as f64;
                (10.0 * turn.cos(), 10.0 * turn.sin(), bulge)
            })
            .collect()
    };
    let cut = |hole: &Loop, kerf| CutProfile::from_records(&records(Some(hole), &plate()), kerf);
    // Between two sides that turn by `turn` in all, a corner of a regular n-gon opens by it.
    let bulge = |turn: f64| (turn.to_radians() / 4.0).tan();
    for kerf in [0.01, 0.2] {
        assert!(cut(&sides(2, bulge(30.0)), kerf).is_ok(), "a lens");
        assert!(cut(&sides(2, bulge(10.0)), kerf).is_err(), "a thin lens");
        assert!(
            cut(&sides(3, bulge(-30.0)), kerf).is_ok(),
            "30 degree cusps"
        );
        assert!(
            cut(&sides(3, bulge(-52.0)), kerf).is_err(),
            "8 degree cusps"
        );
    }
}

/// Random stars against the angles of their corners: the sides are long beside the kerf, so the
/// beam loses a corner only by its angle.
#[test]
fn random_outlines_and_holes_are_refused_for_their_sharpest_corner_alone() {
    let mut state = 7_u64;
    let mut random = move || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        (state >> 33) as f64 / (1_u64 << 31) as f64
    };
    let mut seen = [0; 2];
    for _ in 0..600 {
        let n = 5 + (random() * 40.0) as usize;
        let points: Vec<(f64, f64)> = (0..n)
            .map(|i| {
                let turn = std::f64::consts::TAU * (i as f64 + 0.6 * random()) / n as f64;
                let r = 20.0 + 100.0 * random();
                (r * turn.cos(), r * turn.sin())
            })
            .collect();
        // The angle of the material-free side at each corner, for a hole and for an outline.
        let inside: Vec<f64> = (0..n)
            .map(|i| {
                let [a, b, c] = [points[(i + n - 1) % n], points[i], points[(i + 1) % n]];
                let to = |p: (f64, f64)| (p.1 - b.1).atan2(p.0 - b.0);
                (to(a) - to(c))
                    .rem_euclid(std::f64::consts::TAU)
                    .to_degrees()
            })
            .collect();
        let line = straight(&points);
        for (is_hole, records) in [
            (true, records(Some(&line), &plate())),
            (false, records(None, &line)),
        ] {
            let sharpest = inside
                .iter()
                .map(|a| if is_hole { *a } else { 360.0 - a })
                .fold(360.0, f64::min);
            if (sharpest - 15.0).abs() < 0.01 {
                continue;
            }
            let cut = CutProfile::from_records(&records, 0.02);
            assert_eq!(
                cut.is_ok(),
                sharpest > 15.0,
                "{sharpest} degrees, hole {is_hole}: {:?}\n{points:?}",
                cut.err().map(|e| e.message)
            );
            seen[usize::from(sharpest > 15.0)] += 1;
        }
    }
    assert!(seen.iter().all(|n| *n > 100), "{seen:?}");
}
