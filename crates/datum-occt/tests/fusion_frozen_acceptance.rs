//! The Fusion frozen-body ACCEPTANCE scripts (`docs/targets/FUSION.md` §7): for one body per
//! surface kind and for a real gear, a printed thread and imported parts, the standalone
//! script `datum_param::targets::fusion::brep::frozen_body_script` writes, plus datum's own
//! STEP of the same body to compare against with `datum inspect`.
//!
//! Not a gate (it needs a Fusion engine to mean anything): run it by hand,
//!
//! ```sh
//! DATUM_FUSION_OUT=/some/new/dir cargo test -p datum-occt --test fusion_frozen_acceptance \
//!     -- --ignored --nocapture
//! ```
//!
//! then run each `<case>.ts` (or, for a body over the transport's size, its
//! `<case>.part<k>.ts` in order) with `MCP.ExecuteTypeScript`, export the design as STEP
//! with `MCP.IO` and `datum inspect` both files.

use std::path::PathBuf;

use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::{compile, compile_path};
use datum_occt::OcctBackend;
use datum_param::targets::fusion::brep::{frozen_body_chunks, frozen_body_script};

/// The data bytes per part of the split scripts (`DATUM_FUSION_CHUNK` overrides it).
const CHUNK: usize = 24_000;

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn source(b: &mut OcctBackend, body: &str) -> Handle {
    let src = format!("fn main() {{ process fdm; emit t(); }}\nfn t() -> Solid {{ {body} }}\n");
    let design = compile(&src);
    assert!(
        design.accepted(),
        "compile {body}: {:?}",
        design.diagnostics
    );
    lower(design.design.as_ref().unwrap(), b).expect("lowers")
}

fn example(b: &mut OcctBackend, rel: &str) -> Handle {
    let design = compile_path(&root().join("examples").join(rel))
        .design
        .unwrap_or_else(|| panic!("{rel} compiles"));
    lower(&design, b).expect("lowers")
}

#[test]
#[ignore = "writes the Fusion acceptance scripts into $DATUM_FUSION_OUT"]
fn write_the_fusion_acceptance_scripts() {
    let out = PathBuf::from(std::env::var("DATUM_FUSION_OUT").expect("set DATUM_FUSION_OUT"));
    std::fs::create_dir_all(&out).expect("create the output directory");
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let cases: Vec<(&str, Handle)> = vec![
        (
            "plane_box",
            source(&mut b, "return move(box(12mm, 8mm, 5mm), 3mm, 4mm, 0mm);"),
        ),
        (
            "cylinder_plate",
            source(
                &mut b,
                "return move(bore_hole(box(30mm, 20mm, 6mm), 8mm, datum_z()), -15mm, -10mm, 0mm);",
            ),
        ),
        (
            "cone_frustum_and_tip",
            source(
                &mut b,
                "return fuse(cone(10mm, 4mm, 8mm, datum_z()), move(cone(4mm, 0mm, 3mm, datum_z()), 0mm, 0mm, 8mm));",
            ),
        ),
        ("sphere", source(&mut b, "return move(sphere(9mm), 1mm, 2mm, 3mm);")),
        (
            "torus_rounds",
            source(&mut b, "return fillet(cylinder(20mm, 6mm, datum_z()), 2mm);"),
        ),
        (
            "mirrored_cone_sphere",
            source(
                &mut b,
                "return mirror(fuse(cone(10mm, 4mm, 8mm, datum_z()), move(sphere(6mm), 0mm, 0mm, 8mm)), 1, 0.3, 0.2);",
            ),
        ),
        (
            "nurbs_helix_sweep",
            source(
                &mut b,
                "return sweep(polygon_profile([(0mm, -0.4mm), (0.6mm, -0.1mm), (0.6mm, 0.1mm), (0mm, 0.4mm)]), helix_path(3mm, 1mm, 3));",
            ),
        ),
        (
            "nurbs_thread_ridge",
            source(
                &mut b,
                "return sweep(polygon_profile([(0mm, -0.4mm), (0.6mm, -0.1mm), (0.6mm, 0.1mm), (0mm, 0.4mm)]), helix_path(3mm, 1mm, 1));",
            ),
        ),
        ("nurbs_loft", example(&mut b, "loft_transition.datum")),
        ("slot_across_seam", example(&mut b, "bayonet_mount.datum")),
        ("gear_helical", example(&mut b, "helical_gear.datum")),
        ("gear_spur_pair", example(&mut b, "gear_pair")),
        (
            "gear_spur_z8",
            source(&mut b, "return spur_gear(1mm, 8, 20deg, 2mm);"),
        ),
        (
            "thread_m6_4mm",
            source(&mut b, "return printed_thread(6mm, 1mm, 4mm);"),
        ),
        (
            "thread_m6_screw",
            source(&mut b, "return printed_thread(6mm, 1mm, 12mm);"),
        ),
        (
            "thread_m8_hole_cutter",
            source(&mut b, "return printed_thread_hole(8mm, 1.25mm, 10mm);"),
        ),
        (
            "import_widget",
            b.import_step(&root().join("examples/vendor/widget.step"))
                .expect("import the widget")
                .0,
        ),
        ("import_plug_tray", example(&mut b, "packaging_tray.datum")),
    ];
    let mut index = String::new();
    for (name, h) in cases {
        let desc = b.describe_brep(h).expect("describe");
        let ts = frozen_body_script(&desc, name).expect("the Fusion script");
        std::fs::write(out.join(format!("{name}.ts")), &ts).expect("write the script");
        // The same body in parts of at most CHUNK bytes of data (frozen_body_chunks).
        let chunk = std::env::var("DATUM_FUSION_CHUNK")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(CHUNK);
        let parts = frozen_body_chunks(&desc, name, chunk).expect("the Fusion parts");
        if parts.len() > 1 {
            for (k, p) in parts.iter().enumerate() {
                std::fs::write(out.join(format!("{name}.part{}.ts", k + 1)), p)
                    .expect("write a part");
            }
        }
        b.write_step(h, &out.join(format!("{name}.step")))
            .expect("write datum's STEP");
        let s = b.survey(h).expect("survey");
        let line = format!(
            "{name}: {} faces, {} edges, script {} bytes ({} parts), volume {:?} mm3, area \
             {:?} mm2, centroid {:?}, box {:?}..{:?}\n",
            desc.faces.len(),
            desc.edges.len(),
            ts.len(),
            parts.len(),
            s.volume,
            s.area,
            s.centroid,
            s.bbox_min,
            s.bbox_max
        );
        eprint!("{line}");
        index.push_str(&line);
    }
    std::fs::write(out.join("index.txt"), index).expect("write the index");
}
