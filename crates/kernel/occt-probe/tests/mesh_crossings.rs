// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The triangles of a body do not run through one another, and every side of one has another one. Asked of the triangles
//! alone. Without `uncross_faces` those of the first body cross at 0.01, those of the second at 0.0103.

use std::process::Command;

fn whole(shape: &str, deflection: &str) -> String {
    let out = Command::new(env!("CARGO_BIN_EXE_occt-probe")).args(["whole", shape, deflection, "0"]).output().unwrap();
    String::from_utf8(out.stdout).unwrap()
}

#[test]
fn the_faces_of_a_body_do_not_cross_in_its_mesh() {
    let ball_on_block = "(fuse (box 16.913226956501603 13.12285945378244 18.639233872294426) (move 10.861425856128335 14.64497092179954 12.257616557180882 (sphere 9.8257597386837)))";
    let hollow = format!("(cut {ball_on_block} (move 6.5 1.1416717236861587 5.415907262824476 (cyl 1 1)))");
    let three = "(fuse (fuse (move -6.5229 -3.7246 -7.4264 (sphere 11.6178)) (move -0.1128 -6.3789 6.7395 (rot 0.4717 -0.785 1 42.9146 (torus 14.73 3.6235)))) (move 6.5776 4.2134 -2.4618 (sphere 8.2095)))";
    let mirrored = format!("(fuse (move 0.5 0 0 {three}) (mirrorx (move 0.5 0 0 {three})))");
    for (shape, deflection) in [(&hollow, "0.2"), (&hollow, "0.05"), (&hollow, "0.01"), (&mirrored, "0.0103")] {
        let said = whole(shape, deflection);
        assert!(said.contains("\nmesh_crossings 0\n") && said.contains("\nmesh_open 0\n"), "{deflection} {shape}:\n{said}");
    }
}
