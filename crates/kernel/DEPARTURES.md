# Where the kernel differs from OCCT 8.0.2 on purpose

| where | what | why |
|---|---|---|
| `occt-intss`, `intersection/seams.rs`, `close_seam_gaps` | A crossing line that ends on a seam is looked at from the seam's other side and walked on. | The kernel left out the short piece between the seams of two rings. The loop stayed open, and the boolean lost the overlap without a word (#66, #225). |
| `occt-intss`, `intersection/seams.rs`, `near_parallel_starts` | Two cylinders with axes up to 0.02 rad apart are walked along the line, from computed start points. | The method that goes round the cylinder in steps of its angle steps over such lines (#226). |
| `occt-intana`, `int_quad_quad.rs` | Any number of curves instead of 12; curves without length are left out. | Pairs of cones need 14 (#115); a curve without length made a boolean run for ever (#86). |
| `occt-bop`, `build()` after `new()` | Does not run the boolean a second time. | OCCT does it again on arguments whose tolerances the first run raised. |
| `occt-inttools`, `bean_face.rs` | Each edge's boxes are widened by that edge's own tolerance. | OCCT keeps the first edge's. |
| `occt-bnd`, `bndlib.rs`, `add_far_torus_points` | The box of a patch of a ring holds the patch, also when the ring leans. | OCCT's is too small by up to 8 % of the tube, and far more when the tube is thicker than the ring: a boolean of rounded pins then missed pairs of faces and lost the overlap without a word. |
| `occt-bnd`, `geom_bnd_surface.rs`, `bezier_surface_box` | The box of a part of a Bezier surface comes from the poles of that part. | OCCT looks at points on a grid and may leave a bulge out (OCCT #1799). |
| `occt-bnd`, `geom_bnd_lib2d.rs` | The box of a periodic 2D spline holds the part beyond the end of the period. | OCCT leaves it out (OCCT #1915). |
| `occt-gprop`, `face.rs` | A face swept from a curve with many spans gets as many points as they need, and the variant with a tolerance refines in both directions. | OCCT takes 18 points whatever the curve (OCCT #1675). |
| `occt-extrema2`, `ext_elc.rs` | Circles about one axis in different planes are solved by their formula. | OCCT searches with 500,000 evaluations (OCCT #1859). |
| `occt-approx2`, SameParameter | The tolerance is measured at both ends too, and a number that is none is an error. | OCCT #1843. |
| `occt-geom`, trimmed curves | Bounds that are no numbers are an error. | OCCT #1872. |
| `occt-classify`, `brep_class3d.rs`, `face_bbox` | A line that misses the box of a face is not tried on the face. | Speed; the result is the same as long as the box holds the face. |
| `occt-mesh`, `range_splitter.rs` | The grid of a face of a torus is sized by its real distance from the axis. | A narrow patch beside the axis got 16 million steps. |
| `occt-parallel` | Booleans and meshing run on all cores with the same result; `OCCT_THREADS` sets a limit. | |
