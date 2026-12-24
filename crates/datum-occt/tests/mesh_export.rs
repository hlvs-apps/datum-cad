//! The mesh of an export (`mesh_for_export` in the shim) on large extruded curves: an inner side of
//! a wall triangle can span several chords of the outline, and finer rounds of the kernel's
//! mesher do not split it. Such walls keep the deflection with about as many triangles as their
//! outline needs, and the mesh stays closed.

mod common;

use common::letters::text;
use datum_core::geom::{lower, GeometryBackend, TriMesh};
use datum_core::geom_stub;
use datum_core::ir::{Design, Profile, Quantity};
use datum_core::pipeline::compile;
use datum_core::text::{Font, FontLetters, LetterSource};
use datum_core::Span;
use datum_occt::OcctBackend;
use std::collections::BTreeMap;

/// The default deflection of `datum export` and `datum build -o`, mm.
const DEFLECTION: f64 = 0.01;

fn mesh(design: &Design) -> TriMesh {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let h = lower(design, &mut b).unwrap_or_else(|e| panic!("{e:#?}"));
    b.triangulate(h, DEFLECTION)
        .unwrap_or_else(|e| panic!("{e:#?}"))
}

fn mesh_of(solid: &str) -> TriMesh {
    let result = compile(&format!("fn main() {{ process fdm; emit {solid}; }}"));
    assert!(result.accepted(), "{solid}\n{:#?}", result.diagnostics);
    mesh(result.design.as_ref().expect("a design"))
}

/// Every edge has exactly two triangles, one in each direction: adjacent faces mate, node for node.
fn assert_closed(what: &str, mesh: &TriMesh) {
    let mut edges = BTreeMap::new();
    for tri in &mesh.tris {
        let v = tri.map(|i| mesh.positions[i as usize].map(f64::to_bits));
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let (x, y) = (v[a], v[b]);
            edges.entry((x.min(y), x.max(y))).or_insert([0, 0])[usize::from(x < y)] += 1;
        }
    }
    assert!(!edges.is_empty(), "{what}");
    assert!(edges.values().all(|e| *e == [1, 1]), "{what}: not closed");
}

fn volume(mesh: &TriMesh) -> f64 {
    let sixth = |tri: &[u32; 3]| {
        let [a, b, c] = tri.map(|i| mesh.positions[i as usize]);
        a[0] * (b[1] * c[2] - b[2] * c[1])
            + a[1] * (b[2] * c[0] - b[0] * c[2])
            + a[2] * (b[0] * c[1] - b[1] * c[0])
    };
    mesh.tris.iter().map(sixth).sum::<f64>() / 6.0
}

#[test]
fn the_wall_of_a_large_extruded_ellipse_keeps_the_deflection() {
    let (a, b, height) = (30.9, 189.2, 15.0);
    let mesh = mesh_of(&format!(
        "extrude(ellipse_profile({a}mm, {b}mm), {height}mm, datum_z())"
    ));
    assert_closed("ellipse", &mesh);
    // The distance to the ellipse to first order, on a grid over every triangle of the wall.
    let off = |x: f64, y: f64| {
        let (p, q) = (a / 2.0, b / 2.0);
        let value = (x / p).powi(2) + (y / q).powi(2) - 1.0;
        value.abs() / (2.0 * (x / (p * p)).hypot(y / (q * q)))
    };
    let mut worst = 0.0_f64;
    for tri in &mesh.tris {
        let v = tri.map(|i| mesh.positions[i as usize]);
        if v.iter().all(|p| p[2] == v[0][2]) {
            continue; // of an end
        }
        for i in 0..=8 {
            for j in 0..=8 - i {
                let w = [f64::from(i) / 8.0, f64::from(j) / 8.0];
                let at =
                    |k: usize| v[0][k] + w[0] * (v[1][k] - v[0][k]) + w[1] * (v[2][k] - v[0][k]);
                worst = worst.max(off(at(0), at(1)));
            }
        }
    }
    assert!(worst <= 1.01 * DEFLECTION, "{worst} mm off the ellipse");
    // The kernel's finer rounds end above 35,000 triangles, still over the deflection.
    assert!(mesh.tris.len() < 6000, "{} triangles", mesh.tris.len());
}

#[test]
fn large_font_letters_keep_the_deflection() {
    let fonts =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../datum-core/tests/fixtures/fonts");
    let (size, height) = (150.0, 5.0);
    // Quadratic and cubic outlines.
    for file in ["NotoSans-subset.ttf", "NotoSans-subset.otf"] {
        let bytes = std::fs::read(fonts.join(file)).expect("a font");
        let source = FontLetters::new(Font::new(file, bytes).expect("a font"), size);
        for letter in ["a", "g", "0", "O"] {
            let what = format!("{letter} of {file}");
            let run = source.run(letter).expect("in the font");
            let placed: Vec<_> = run
                .letters
                .iter()
                .map(|l| (l.ch, source.shape(l.key).areas, l.at))
                .collect();
            let area: f64 = placed.iter().flat_map(|l| &l.1).map(|a| a.area()).sum();
            let mut d = Design::default();
            let span = Span::new(0, 0);
            let z = geom_stub::datum_z(&mut d, span);
            let profile = d.add_profile(Profile::Text(Box::new(text(&placed))));
            geom_stub::extrude(&mut d, profile, Quantity::mm(height), z, span);
            let mesh = mesh(&d);
            assert_closed(&what, &mesh);
            // The outline of one letter is shorter than 10 times its height.
            let error = (volume(&mesh) - area * height).abs();
            assert!(
                error < DEFLECTION * 10.0 * size * height,
                "{what}: {error} mm3 off"
            );
            // The kernel's finer rounds end above 34,000 triangles, still over the deflection.
            assert!(mesh.tris.len() < 8000, "{what}: {}", mesh.tris.len());
        }
    }
}

/// The rounds of this spline grow from 3,822 to 52,426 triangles before they reach the deflection.
/// Such a shape keeps their mesh, so its exported files stay the same.
#[test]
fn a_spline_that_reaches_the_deflection_late_keeps_its_mesh() {
    let mesh = mesh_of(
        "extrude(spline_profile([(27.909mm,0mm),(15.087mm,19.909mm),(4.475mm,23.006mm),\
         (-17.112mm,28.305mm),(-32.654mm,7.557mm),(-17.743mm,-6.752mm),(-12.961mm,-20.065mm),\
         (4.284mm,-21.891mm),(20.644mm,-22.286mm)]),15mm,datum_z())",
    );
    assert_closed("spline", &mesh);
    assert!(mesh.tris.len() > 50_000, "{} triangles", mesh.tris.len());
}
