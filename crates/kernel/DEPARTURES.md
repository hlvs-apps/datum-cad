# Where the kernel differs from OCCT 8.0.2 on purpose

| where | what | why |
|---|---|---|
| `occt-intss`, `intersection/seams.rs`, `close_seam_gaps` | A crossing line that ends on a seam is looked at from the seam's other side and walked on. | The kernel left out the short piece between the seams of two rings. The loop stayed open, and the boolean lost the overlap without a word (#66, #225). |
| `occt-intss`, `intersection/seams.rs`, `near_parallel_starts` | Two cylinders with axes up to 0.02 rad apart are walked along the line, from computed start points. | The method that goes round the cylinder in steps of its angle steps over such lines (#226). |
| `occt-intana`, `int_quad_quad.rs` | Any number of curves instead of 12; curves without length are left out. | Pairs of cones need 14 (#115); a curve without length made a boolean run for ever (#86). |
| `occt-bop`, `build()` after `new()` | Does not run the boolean a second time. | OCCT does it again on arguments whose tolerances the first run raised. |
| `occt-inttools`, `bean_face.rs` | Each edge's boxes are widened by that edge's own tolerance. | OCCT keeps the first edge's. |
| `occt-mesh`, `range_splitter.rs` | The grid of a face of a torus is sized by its real distance from the axis. | A narrow patch beside the axis got 16 million steps. |
| `occt-brepalgo`, `image.rs`, `image` | A shape without an image gives a list with that shape alone. | OCCT keeps one list for all such questions of the process and appends to it. |
| `occt-parallel` | Booleans and meshing run on all cores with the same result; `OCCT_THREADS` sets a limit. | |
| `occt-gprop`, `gauss.rs`, `compute_adaptive` | The adaptive properties also split the face across its boundary curves, and their error counts it. | OCCT never does the splits (its test ends after the first round), so a sphere of splines had a volume wrong by 3e-6 while 5e-10 was reported (OCCT #1675). |
| `occt-geomfill`, `sweep.rs`, `build_kpart` | A straight profile whose line begins on the axis of the turn is an error. | OCCT makes a cone whose directions are no numbers; an evolved solid became an empty compound without a word. |
| `occt-approx2`, `variational/fem.rs`, `d2` | The second derivative of an element of degree 1 is null. | OCCT reads the memory before the coefficients, and the smoothed curve changes from run to run. |
| `occt-approx2`, `variational/mod.rs`, `approximate`, `adjusting` | Knots that fall together are an error; the loop that makes weights greater has a limit. | OCCT reads behind its arrays, or goes on for as long as the error becomes smaller. |
| `occt-brepfill`, `compatible_wires.rs`, `search_root`; `evolved/mod.rs`, the parallel edges | The order in which things were put into a map decides. | OCCT goes through its maps in the order of addresses in memory: the start of a section, the order of the faces of an evolved shape and the side its shell looks to change from run to run. |
| `occt-brepfill`, `compatible_wires.rs`, `api/thru_sections.rs` | A walk along a wire that does not lead back ends; one section alone and two points in a row are errors. | OCCT runs for ever on the first and the last, and crashes with one section. |
| `occt-geomfill`, `coons/constrained_filling.rs` | Borders that cannot be approximated are an error. | OCCT goes on without poles and crashes. |
| `occt-geomfill`, `pipe.rs`, `perform` | A pipe between two curves with polynomials gives no surface. | OCCT never ends. |
