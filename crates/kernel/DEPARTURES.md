# Where the kernel differs from OCCT 8.0.2 on purpose

| where | what | why |
|---|---|---|
| `occt-intss`, `intersection/seams.rs`, `close_seam_gaps` | A crossing line that ends on a seam is looked at from the seam's other side and walked on. | The kernel left out the short piece between the seams of two rings. The loop stayed open, and the boolean lost the overlap without a word (#66, #225). |
| `occt-intss`, `intersection/seams.rs`, `near_parallel_starts` | Two cylinders with axes up to 0.02 rad apart are walked along the line, from computed start points. | The method that goes round the cylinder in steps of its angle steps over such lines (#226). |
| `occt-intana`, `int_quad_quad.rs` | Any number of curves instead of 12; curves without length are left out. | Pairs of cones need 14 (#115); a curve without length made a boolean run for ever (#86). |
| `occt-bop`, `build()` after `new()` | Does not run the boolean a second time. | OCCT does it again on arguments whose tolerances the first run raised. |
| `occt-inttools`, `bean_face.rs` | Each edge's boxes are widened by that edge's own tolerance. | OCCT keeps the first edge's. |
| `occt-mesh`, `range_splitter.rs` | The grid of a face of a torus is sized by its real distance from the axis. | A narrow patch beside the axis got 16 million steps. |
| `occt-parallel` | Booleans and meshing run on all cores with the same result; `OCCT_THREADS` sets a limit. | |
| `occt-blend`, `chfids/spine.rs`, `max_rad_from_seq_and_laws` | A periodic law that was never evaluated is evaluated once first. | It has no bounds until then, and OCCT searches from -1e100 for ever. |
| `occt-blend`, `chfikpart/`, and `occt-fillet`, `brep_blend/` | A direction without length that would become the axis of a surface, curve or section is an error. | OCCT goes on with coordinates that are not numbers and hands out such a surface. Where the direction is only compared the port does the same as OCCT. |
| `occt-blend`, `chfikpart/fcts.rs`, `in_period`, and `occt-fillet`, `brep_blend/walking.rs`, `recadre_if_periodic` | A parameter more than a million periods away is an error. | OCCT adds a period for ever when that no longer changes the number. |
