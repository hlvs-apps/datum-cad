//! The plane CAPTURE CERTIFICATE of a rail's carriage in a groove of its guide
//! ([`super::groove_engagement`]): kernel-free 2D geometry on measured points.
//!
//! In one section plane normal to the rail's axis, around a centre `P` that lies in
//! the carriage and outside the guide, the kernel's exact rays give:
//!
//! - SPOKES: per direction, the carriage material from `P` out to its first boundary
//!   crossing (less a margin) — a segment of carriage material, all of them joined at `P`
//!   (the carriage's star `K` seen from `P`);
//! - WALLS: per direction, the first guide point (a margin past the guide's first
//!   boundary crossing, so strictly inside the guide's material).
//!
//! A translation `t` of the carriage in the plane COLLIDES whenever `K + t` contains a wall
//! point `W`, i.e. for every `t ∈ W − K`. Each `W − K` is connected (a star through
//! `W − P`). [`capture`] chains them: for consecutive walls `W_a`, `W_b` (angular order,
//! across a missing arc — a neck — too) it looks for spoke points `x`, `y` with
//! `y − x = W_b − W_a`, so `W_a − x = W_b − y` lies in both sets, and closes the chain
//! into one polygon of colliding translations:
//! `… W_a − y_prev → W_a − P → W_a − x = W_b − y → W_b − P → …`. When that polygon
//! winds around the origin (the carriage's solved pose), every in-plane path of the
//! carriage from its pose to far away crosses it — collides: the carriage is CAPTURED
//! (it may rattle inside, but it cannot leave the groove sideways). The walls must
//! surround `P` (each step to the next turns forward by less than half a turn) and each
//! link is chosen so the chain keeps turning with them ([`span`]); the winding number is
//! then checked on the polygon itself.
//!
//! Every point used is exact kernel material, so the certificate assumes nothing
//! between the rays: a neck as wide as the tenon, a groove open to its tenon, a wall
//! with a gap the tenon fits through simply leaves the chain unclosed (`None`). A
//! tenon wider than its neck closes it there: two of its points span the neck's two
//! wall points exactly.

/// The largest gap (mm) between the samples of a spoke segment in [`Capture::carriage`].
pub(super) const SAMPLE_MM: f64 = 0.5;
/// The most carriage points a certificate may hand on (each becomes one exact ray along
/// the axis): a section whose used spokes need more samples gets no certificate.
pub(super) const MAX_SAMPLES: usize = 4096;

/// The chained certificate: the carriage points (relative to `P`, `P` itself first; the
/// spoke segments it uses, sampled at most [`SAMPLE_MM`] apart) and the guide points
/// (relative to `P`) it uses.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Capture {
    pub carriage: Vec<[f64; 2]>,
    pub guide: Vec<[f64; 2]>,
}

fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

fn scale(a: [f64; 2], s: f64) -> [f64; 2] {
    [a[0] * s, a[1] * s]
}

/// The signed angle (rad, in `(−π, π]`) from `a` to `b` about the origin.
fn turn(a: [f64; 2], b: [f64; 2]) -> f64 {
    cross(a, b).atan2(a[0] * b[0] + a[1] * b[1])
}

/// The link from wall `a` to the next wall `b`: spoke points `x = s·e_i`, `y = t·e_j`
/// (`0 ≤ s ≤ L_i`, `0 ≤ t ≤ L_j`) with `y − x = b − a`, so the translation `z = a − x =
/// b − y` puts carriage material on both walls. Only a `z` that keeps the chain's turn
/// about the pose — the path `a → z → b` turns as far as `a → b` does, never the other
/// way round the pose (pushing the carriage's body into the guide's face behind a neck
/// collides too, but on the wrong side of the pose to enclose it) — and of those the
/// pair nearest `P` (least `s + t`, then the lowest spoke indices): the tightest
/// collision, so the chain stays close to the walls.
/// Returns `((i, s), (j, t))`.
fn span(spokes: &[([f64; 2], f64)], a: [f64; 2], b: [f64; 2]) -> Option<Link> {
    let d = sub(b, a);
    let step = turn(a, b);
    let mut best: Option<(f64, Link)> = None;
    for (i, &(ei, li)) in spokes.iter().enumerate() {
        for (j, &(ej, lj)) in spokes.iter().enumerate() {
            // t·e_j − s·e_i = d
            let det = cross(ei, ej);
            if det.abs() < 1e-9 {
                continue;
            }
            let t = cross(ei, d) / det;
            let s = cross(ej, d) / det;
            const SLACK: f64 = 1e-9;
            if !(s >= -SLACK && s <= li + SLACK && t >= -SLACK && t <= lj + SLACK) {
                continue;
            }
            let (s, t) = (s.clamp(0.0, li), t.clamp(0.0, lj));
            if best.as_ref().is_some_and(|(c, _)| s + t >= *c) {
                continue;
            }
            let z = sub(a, scale(ei, s));
            if z[0].hypot(z[1]) <= 1e-9 || (turn(a, z) + turn(z, b) - step).abs() > 1.0 {
                continue;
            }
            best = Some((s + t, ((i, s), (j, t))));
        }
    }
    best.map(|(_, link)| link)
}

/// A chain link: the spoke index and distance from `P` of `x`, then of `y`.
type Link = ((usize, f64), (usize, f64));

/// The winding number of the closed polygon `v` around the origin; `None` when the
/// origin lies within `1e-9` of it (a collision at the pose itself: no certificate).
fn winding(v: &[[f64; 2]]) -> Option<i64> {
    let n = v.len();
    let mut total = 0.0;
    for k in 0..n {
        let (a, b) = (v[k], v[(k + 1) % n]);
        let ab = sub(b, a);
        let l2 = ab[0] * ab[0] + ab[1] * ab[1];
        let u = if l2 > 0.0 {
            (-(a[0] * ab[0] + a[1] * ab[1]) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let c = [a[0] + ab[0] * u, a[1] + ab[1] * u];
        if (c[0] * c[0] + c[1] * c[1]).sqrt() <= 1e-9 {
            return None;
        }
        total += turn(a, b);
    }
    Some((total / std::f64::consts::TAU).round() as i64)
}

/// The capture certificate of the carriage star `spokes` (unit direction, length from
/// `P`) among the guide points `walls` (relative to `P`, in angular order about `P`), or
/// `None` when the chain does not close around the pose (see the module docs).
pub(super) fn capture(spokes: &[([f64; 2], f64)], walls: &[[f64; 2]]) -> Option<Capture> {
    let m = walls.len();
    if m < 3 {
        return None;
    }
    let spokes: Vec<([f64; 2], f64)> = spokes
        .iter()
        .copied()
        .filter(|&(e, l)| l > 0.0 && l.is_finite() && e[0].is_finite() && e[1].is_finite())
        .collect();
    // The walls must surround `P`: each step to the next one turns forward by less than
    // half a turn (a missing arc — a neck — included).
    if (0..m).any(|q| {
        let step = turn(walls[q], walls[(q + 1) % m]);
        !(step > 0.0 && step < std::f64::consts::PI - 1e-9)
    }) {
        return None;
    }
    // (x_q, y_q): y_q − x_q = W_{q+1} − W_q.
    let mut links = Vec::with_capacity(m);
    for q in 0..m {
        links.push(span(&spokes, walls[q], walls[(q + 1) % m])?);
    }
    let at = |(i, s): (usize, f64)| -> [f64; 2] { scale(spokes[i].0, s) };
    let mut ring = Vec::with_capacity(3 * m);
    for q in 0..m {
        let y_prev = at(links[(q + m - 1) % m].1);
        ring.push(sub(walls[q], y_prev));
        ring.push(walls[q]);
        ring.push(sub(walls[q], at(links[q].0)));
    }
    if winding(&ring)? == 0 {
        return None;
    }
    // The carriage material the chain uses: on each spoke, the segment from `P` out to the
    // farthest `x_q` / `y_q` on it, sampled at most `SAMPLE_MM` apart, and every `x_q` /
    // `y_q` itself (`P` first) — within `MAX_SAMPLES`, else no certificate: a section too
    // large to sample is not measured (the caller's unproven path), never passed.
    let mut reach = vec![0.0_f64; spokes.len()];
    for &(x, y) in &links {
        for (i, s) in [x, y] {
            reach[i] = reach[i].max(s);
        }
    }
    let mut count = 1 + 2 * m;
    for &r in &reach {
        // `r` is finite (a spoke length): the comparison bounds the count before any cast.
        let n = (r / SAMPLE_MM).ceil();
        if n > MAX_SAMPLES as f64 {
            return None;
        }
        count += n as usize;
        if count > MAX_SAMPLES {
            return None;
        }
    }
    let mut carriage = Vec::with_capacity(count);
    carriage.push([0.0, 0.0]);
    for (i, &r) in reach.iter().enumerate() {
        let n = (r / SAMPLE_MM).ceil() as usize;
        carriage.extend((1..=n).map(|k| at((i, r * k as f64 / n as f64))));
    }
    for &(x, y) in &links {
        carriage.extend([at(x), at(y)]);
    }
    Some(Capture {
        carriage,
        guide: walls.to_vec(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: usize = 64;

    fn dir(k: usize) -> [f64; 2] {
        let a = std::f64::consts::TAU * k as f64 / N as f64;
        [a.cos(), a.sin()]
    }

    /// A ray from `p` along `e`: the first crossing with the circle `(c, r)` from inside.
    fn exit_circle(p: [f64; 2], e: [f64; 2], c: [f64; 2], r: f64) -> f64 {
        let d = sub(p, c);
        let b = d[0] * e[0] + d[1] * e[1];
        let cc = d[0] * d[0] + d[1] * d[1] - r * r;
        -b + (b * b - cc).sqrt()
    }

    /// A keyhole groove: a round channel of radius `rg` about the origin and a neck of
    /// width `neck` up (+y) to `top` above the axis; the walls seen from the origin (a ray
    /// out through the neck finds none), 1e-3 past the first crossing.
    fn keyhole_walls(rg: f64, neck: f64, top: f64) -> Vec<[f64; 2]> {
        let mut out = Vec::new();
        for k in 0..N {
            let e = dir(k);
            let r = if e[1] > 0.0 && rg * e[0].abs() < neck / 2.0 {
                // inside the neck's width at the channel: the neck's side wall, if below the top
                if e[0].abs() < 1e-12 {
                    continue;
                }
                let r = (neck / 2.0) / e[0].abs();
                if r * e[1] > top {
                    continue;
                }
                r
            } else {
                rg
            };
            out.push(scale(e, r + 1e-3));
        }
        out
    }

    /// A round tenon of radius `rt` centred on the origin (P its centre): every spoke.
    fn round_tenon(rt: f64) -> Vec<([f64; 2], f64)> {
        (0..N)
            .map(|k| {
                (
                    dir(k),
                    exit_circle([0.0, 0.0], dir(k), [0.0, 0.0], rt) - 1e-3,
                )
            })
            .collect()
    }

    // Value: protects=a round tenon wider than its keyhole's neck is captured, one as wide
    // or narrower is not (the chain must span the neck's two wall points with tenon
    // points); fails_when=a narrow tenon closes the chain (a false capture) or a captured
    // one does not; why_new=the certificate replaces the declared-diameter ring;
    // seam=the kernel rays (groove_engagement); no_claim=3D (the axial stretches)
    #[test]
    fn a_tenon_is_captured_exactly_when_it_is_wider_than_the_neck() {
        let walls = keyhole_walls(2.25, 3.4, 4.0);
        assert!(capture(&round_tenon(2.0), &walls).is_some());
        assert!(capture(&round_tenon(1.75), &walls).is_some());
        assert!(capture(&round_tenon(1.65), &walls).is_none());
        assert!(capture(&round_tenon(1.0), &walls).is_none());
        // a groove open wider than the tenon
        let open = keyhole_walls(2.25, 4.2, 4.0);
        assert!(capture(&round_tenon(2.0), &open).is_none());
    }

    // Value: protects=walls on one side only (a part resting on a plate) never certify;
    // fails_when=the half-plane of contact reads as captured; why_new=the winding test;
    // seam=none; no_claim=none
    #[test]
    fn walls_on_one_side_only_do_not_wind_around_the_pose() {
        let walls: Vec<[f64; 2]> = (0..N)
            .map(dir)
            .filter(|e| e[1] < -0.05)
            .map(|e| scale(e, (0.01 / -e[1]).min(50.0)))
            .collect();
        let body: Vec<([f64; 2], f64)> = (0..N)
            .map(|k| (dir(k), if dir(k)[1] < 0.0 { 0.009 } else { 10.0 }))
            .collect();
        assert!(capture(&body, &walls).is_none());
    }

    // Value: protects=a notched (two-flank) tenon, joined above its notch, is captured by
    // its flanks spanning the neck though no disk of the neck's width fits in it;
    // fails_when=only round tenons certify; why_new=the motor's dovetail tenon of
    // issue #28; seam=none; no_claim=none
    #[test]
    fn a_notched_tenon_is_captured_by_its_flanks() {
        // P just above the notch's apex, 1.5 above the channel's axis at (0, −1.5)
        let c = [0.0, -1.5];
        let walls: Vec<[f64; 2]> = keyhole_walls(2.25, 3.4, 4.0)
            .into_iter()
            .map(|w| [w[0] + c[0], w[1] + c[1]])
            .collect();
        // re-sort by angle about P
        let mut walls = walls;
        walls.sort_by(|a, b| a[1].atan2(a[0]).total_cmp(&b[1].atan2(b[0])));
        // flanks: the circle r = 2 about (0, −1.5) relative to P, less a V notch below P
        // (|x| < 0.577·(−y − 0.05) for y < −0.05)
        let spokes: Vec<([f64; 2], f64)> = (0..N)
            .map(|k| {
                let e = dir(k);
                let mut l = exit_circle([0.0, 0.0], e, c, 2.0);
                // march to the notch
                let mut s = 0.0;
                while s < l {
                    let p = scale(e, s);
                    if p[1] < -0.05 && p[0].abs() < 0.577 * (-p[1] - 0.05) {
                        l = s;
                        break;
                    }
                    s += 1e-3;
                }
                (e, (l - 1e-3).max(0.0))
            })
            .collect();
        assert!(capture(&spokes, &walls).is_some());
    }

    // Value: protects=the certificate's work is bounded whatever the section's size (an
    // untrusted design): a keyhole scaled up until its used spokes need more than
    // MAX_SAMPLES samples gets no certificate (the caller's unproven path), the same
    // keyhole at a usable size does, every used spoke sampled once; fails_when=the samples
    // grow with the section (a huge rail hangs `datum assembly` or allocates GBs);
    // why_new=review finding #4 of issue #28; seam=none; no_claim=none
    #[test]
    fn a_section_too_large_to_sample_gets_no_certificate() {
        for k in [1.0, 4.0, 100.0] {
            let walls = keyhole_walls(2.25 * k, 3.4 * k, 4.0 * k);
            let cert = capture(&round_tenon(2.0 * k), &walls).expect("captured");
            assert!(
                cert.carriage.len() <= MAX_SAMPLES,
                "{k}: {}",
                cert.carriage.len()
            );
        }
        for k in [1.0e4, 1.0e7] {
            let t = std::time::Instant::now();
            let walls = keyhole_walls(2.25 * k, 3.4 * k, 4.0 * k);
            assert!(capture(&round_tenon(2.0 * k), &walls).is_none(), "{k}");
            assert!(t.elapsed().as_secs_f64() < 5.0, "{k}: {:?}", t.elapsed());
        }
    }

    /// The fischertechnik motor's tenon in its keyhole groove (Ø4.5 mm, 3.4 mm neck) as
    /// `datum assembly` measured it on msup-hardware bb0016e (issue #28): `P` just above
    /// the tenon's notch, +y down into the groove; walls 1e-3 into the head, spokes 1e-3
    /// short of the motor's boundary (the long ones up through the neck into its body).
    const MOTOR_WALLS: [[f64; 2]; 35] = [
        [1.701, 0.000],
        [1.701, 0.168],
        [1.830, 0.364],
        [1.978, 0.600],
        [2.102, 0.871],
        [2.194, 1.173],
        [2.244, 1.499],
        [2.245, 1.842],
        [2.191, 2.191],
        [2.080, 2.535],
        [1.912, 2.862],
        [1.690, 3.161],
        [1.418, 3.423],
        [1.103, 3.636],
        [0.755, 3.795],
        [0.383, 3.892],
        [0.000, 3.925],
        [-0.383, 3.892],
        [-0.755, 3.795],
        [-1.103, 3.636],
        [-1.418, 3.423],
        [-1.690, 3.161],
        [-1.912, 2.862],
        [-2.080, 2.535],
        [-2.191, 2.191],
        [-2.245, 1.842],
        [-2.244, 1.499],
        [-2.194, 1.173],
        [-2.102, 0.871],
        [-1.978, 0.600],
        [-1.830, 0.364],
        [-1.701, 0.168],
        [-1.701, 0.000],
        [-1.701, -0.168],
        [1.701, -0.168],
    ];
    const MOTOR_SPOKES: [f64; N] = [
        1.499, 1.506, 1.528, 1.679, 1.905, 2.136, 2.364, 2.586, 2.795, 2.977, 2.767, 0.763, 0.191,
        0.109, 0.077, 0.060, 0.049, 0.060, 0.077, 0.109, 0.191, 0.763, 2.767, 2.977, 2.795, 2.586,
        2.364, 2.136, 1.905, 1.679, 1.528, 1.506, 1.499, 1.506, 1.528, 15.674, 16.235, 14.031,
        14.883, 19.404, 21.212, 23.644, 25.751, 26.252, 32.823, 28.947, 28.731, 30.471, 30.325,
        30.471, 28.731, 28.947, 32.823, 26.252, 25.751, 23.644, 21.212, 19.404, 14.883, 14.031,
        16.235, 15.674, 1.528, 1.506,
    ];

    // Value: protects=the motor (#217) of issue #28 is captured by its notched tenon, and
    // the chain must not link the neck through the motor's body pushed into the bed (that
    // collision lies on the wrong side of the pose: winding 0); a tenon cut to the neck's
    // width is not; fails_when=the neck link takes the nearest collision regardless of its
    // side (no certificate) or a narrow tenon passes; why_new=issue #28 RC5; seam=the
    // kernel rays; no_claim=3D
    #[test]
    fn the_motor_of_issue_28_is_captured_in_its_keyhole_groove() {
        let spokes: Vec<([f64; 2], f64)> = (0..N).map(|k| (dir(k), MOTOR_SPOKES[k])).collect();
        let cert = capture(&spokes, &MOTOR_WALLS).expect("captured");
        // the neck is spanned by two tenon points 3.402 apart, below the neck
        assert!(cert
            .carriage
            .iter()
            .any(|p| (p[0] + 1.701).abs() < 1e-6 && p[1] > 0.5));
        // the flanks cut back to 1.6 mm from `P`: narrower than the neck
        let narrow: Vec<([f64; 2], f64)> = spokes
            .iter()
            .map(|&(e, l)| (e, if e[1] > 0.0 { l.min(1.6) } else { l }))
            .collect();
        assert!(capture(&narrow, &MOTOR_WALLS).is_none());
    }
}
