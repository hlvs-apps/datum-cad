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
| `occt-offset`, `make_offset_1.rs`, `update_intersected_edges` | Does nothing when the map of unbounded edges is missing, as it is when faces with known bounds are cut. | OCCT reads the map through a null pointer and the program ends (thick solids of plane faces with the join by intersection). |
| `occt-offset`, `tool.rs`, `put_in_bounds` | On a face without edges a pcurve stays in the period in which it was made. | OCCT takes the bounds of such a face from memory that was never written (thick solids and offsets with the join by arcs and all faces intersected). |
| `occt-gp`, `Dir` | A direction from a vector without length is an error. | OCCT's release build divides by zero and goes on with numbers that are none: the pipe between a face without an offset and its neighbour becomes a cylinder of NaN. |
| `occt-offset`, `make_offset.rs`, `fill_contours` | When no edge goes on from the end of a free border, there is an error. | OCCT looks for one for ever. |
| `occt-brepalgo`, `loop_.rs`, `perform` | When no edge starts at the vertex where a wire goes on, there is an error. | OCCT starts the same wire again for ever. |
| `occt-parallel` | Booleans and meshing run on all cores with the same result; `OCCT_THREADS` sets a limit. | |
| `occt-gprop`, `gauss.rs`, `compute_adaptive` | The adaptive properties also split the face across its boundary curves, and their error counts it. | OCCT never does the splits (its test ends after the first round), so a sphere of splines had a volume wrong by 3e-6 while 5e-10 was reported (OCCT #1675). |
| `occt-approx2`, `extend.rs`, `extend_surf_by_length`; `occt-offset`, `tool.rs`, `enlarge_face` | A larger surface is made from a copy. | OCCT raises the degree of a B-spline surface of degree 1 in place, and changes the face the surface was taken from. |
| `occt-offset`, `tool.rs`, `edges_in_order` | When no edge of a closed wire of section edges goes on from the last one, there is an error. | OCCT looks for one for ever. |
