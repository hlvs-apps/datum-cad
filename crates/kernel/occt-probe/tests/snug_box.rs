// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The close box (`occt_brepbnd::add_snug`) of turned ovals against the formula: how far they reach along a direction.

use std::f64::consts::PI;
use std::process::Command;

fn box_of(shape: &str) -> Vec<f64> {
    let out = Command::new(env!("CARGO_BIN_EXE_occt-probe")).args(["body", shape, "box"]).output().unwrap();
    let out = String::from_utf8(out.stdout).unwrap();
    let line = out.lines().find_map(|l| l.strip_prefix("box_snug ")).unwrap_or_else(|| panic!("{shape}: {out}"));
    line.split(' ').map(|x| x.parse().unwrap()).collect()
}

#[test]
fn the_box_of_a_turned_oval_holds_it_and_is_close() {
    let mut seed = 5u64;
    let mut random = |a: f64, b: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        a + (b - a) * ((seed >> 33) as f64 / (1u64 << 31) as f64)
    };
    for k in 0..40 {
        let (radius, wide, high) = (random(6., 20.), random(1., 5.), random(1., 8.));
        let (z, turn) = (random(-1., 1.), random(0., 2. * PI));
        let flat = (1.0f64 - z * z).sqrt();
        let up = [flat * turn.cos(), flat * turn.sin(), z];
        let shape = format!(
            "(move 1 -2 3 (rot {} {} 0 {} (ering {radius} {wide} {high} 360)))",
            -up[1],
            up[0],
            z.acos().to_degrees()
        );
        let b = box_of(&shape);
        let sides = [(b[0], b[3]), (b[1], b[4]), (b[2], b[5])];
        for (c, (low, high_side)) in sides.into_iter().enumerate() {
            let flat = (1.0 - up[c] * up[c]).sqrt();
            let reach = radius * flat + (wide * flat).hypot(high * up[c]);
            let at = [1., -2., 3.][c];
            for got in [high_side - at, at - low] {
                assert!(got > reach - 1e-6 && got < reach + 0.001 * (radius + wide), "{k}: it reaches {reach}, and the box {got}");
            }
        }
    }
}

/// The tight box, which datum tells the user, of a leaning ring beside its mirror image. How far they reach along the axes is
/// known by formula.
#[test]
fn the_tight_box_of_joined_rings() {
    let (r, tube, by, lean) = (11.0f64, 2.0f64, 3.0f64, 30.0f64);
    let ring = format!("(move {by} 0 0 (rot 0 1 0 {lean} (torus {r} {tube})))");
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_occt-probe"))
        .args(["tightbox", &format!("(union {ring} (mirrorx {ring}))")])
        .output()
        .unwrap();
    let text = String::from_utf8(out.stdout).unwrap();
    let said: Vec<f64> = text.lines().find(|l| l.starts_with("box_tight ")).unwrap().split_whitespace().filter_map(|w| w.parse().ok()).collect();
    let (sin, cos) = lean.to_radians().sin_cos();
    let right = [by + r * cos + tube, r + tube, r * sin + tube];
    for k in 0..3 {
        assert!((said[k + 3] - right[k]).abs() < 1e-4 * r && (said[k] + right[k]).abs() < 1e-4 * r, "{text}: {right:?}");
    }
}
