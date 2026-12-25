// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bodies whose volume and area are known by a formula, for the tests of the 3D offset that ask no kernel.
#![allow(dead_code)]

/// In these cases OCCT's result is wrong, and the port gives the same. A case that comes out right has to leave the
/// list.
const OCCT_IS_WRONG: &[&str] = &[
    // Nothing is made, and there is no error.
    "4_holes_widened_until_merged",
    "2_block_end_moved_into_hole",
    "6_half_torus_flat_moved_down",
    "cylinder_side_open",
    "drilled_plate_grown_by_hole",
    "l_block_rounded_inside_grown_past_round",
    "narrow_arm_self_intersecting_shell",
    "occt_1905_offset_arc_+1",
    "occt_1905_offset_arc_-1",
    "occt_1905_offset_inter_+1",
    "occt_1905_offset_inter_-1",
    "occt_1905_thick_empty_+1",
    "occt_1905_thick_empty_-1",
    "rounded_plate_t_ge_R_sharp_collapse",
    // An exception.
    "box_spheroidal_cavity_grown",
    "box_spheroidal_cavity_shrunk",
    "meissner_body_grown",
    "oblate_spheroid_grown",
    "reuleaux_tetrahedron_grown",
    "rounded_plate_t_eq_R_sharp_collapse",
    // The solid comes back as it was, instead of an error.
    "occt_1910_box_d_-2",
    "occt_1910_cyl_d_-2",
    // Faces that cross each other, or a wall that is missing.
    "7_rounded_block_top_moved_up",
    "elliptic_cyl_shrunk_past_curv",
    "l-tray-with-a-rounded-floor",
    "l_block_open_step_inward",
    "l_block_open_step_outward",
    "offset_shape_rounded_plate_collapse",
    "plate_hole_merged_sleeve",
    "shell_box_walls_meeting",
    "slant-cut-cylinder-grown-by-four",
    "slant-cut-cylinder-grown-by-two",
    "slant-cut-cylinder-grown-past-its-ellipse-curvature",
    "sphere sealed",
    "sphere_opening_sealed",
    // Not as exact as the test asks.
    "disphenoid half_height=1e-4",
    "disphenoid half_length=1e-4",
    "disphenoid half_width=1e-4",
    "elliptic_cyl_shrunk",
    "flat-elliptic-cylinder-grown",
    "flat_elliptic_cyl_grown",
    "sphere height=high-1e-6",
];

pub fn judge(label: &str, right: bool, what: &str) {
    if OCCT_IS_WRONG.contains(&label) {
        println!("{label}: wrong as in OCCT: {what}");
        assert!(!right, "{label} is right: take it off the list");
    } else {
        assert!(right, "{label}: {what}");
    }
}
