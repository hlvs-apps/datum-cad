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
| `occt-mat2d`, `bisector/ana.rs`, `distance` | With round corners the ends of the two curves decide which way a bisector runs only where the vectors at its start do not. | OCCT lets the ends decide always. A bisector beside a long arc ran the wrong way: the parallel of a plate with holes did not close or lost pieces. |
| `occt-mat2d`, `mat2d/tool2d.rs`, `bisec_fusion` | An ellipse or circle that two bisectors share is not trimmed itself. | OCCT takes the length of the trim for its period afterwards, and the bisector ends up elsewhere on the ellipse. |
| `occt-mat2d`, `mat2d/mini_path.rs`, `parallel_l1_l2` | Two contours with nothing but parallel curves are joined at an end of one of them. | OCCT goes on with an empty connection and reads through a null pointer (a circle in a circle about the same centre). |
| `occt-brepfill`, `offset_wire.rs`, `circles_that_meet` | A whole circle is cut in three where its parallel meets that of another wire. | OCCT keeps it whole: circles that cross each other, or none. |
| `occt-brepfill`, `offset_wire.rs`, `k_part_circle` | A circle that runs clockwise in its plane is offset to the side of the wire. | OCCT looks at the edge only and makes such a hole larger instead of smaller. |
| `occt-brepfill`, `trim_edge_tool.rs`, `intersect_with` | Of lines and circles, crossings found with a widened tolerance count only if the curves are within 1e-5 there. | OCCT cuts parallels that pass each other at up to 0.01, and loses the wire. |
| `occt-offset`, `api/make_offset.rs`, `perform` | Each call starts without a result and turns its wires back. A failure on one face is a failure of all, and `error()` tells it. | OCCT gives the result of the call before when nothing is left, turns the wires round in the second call, and leaves out the wires of a face that fails. |
| `occt-brepfill`, `offset_wire.rs`, `perform_all` with `is_whole_parallel`; `trim_edge_tool.rs`, `refine` | Where a curve bends more than the offset allows, the parallel itself is cut where it meets the next one, by Newton's method. Points on every edge are checked; if one is wrong, the curve becomes segments as in OCCT. | OCCT always takes segments, up to a hundredth of the offset away (#122). |
| `occt-brepfill`, `offset_wire.rs`, `check_bad_edges` | The bend of an edge is looked at along the edge. | OCCT looks at its ends. A bend that is strongest at a knot of a spline is missed, and the parallel folds over. |
| `occt-brepfill`, `offset_wire.rs`, `k_part_circle` | An ellipse with equal axes is offset as the circle it is. | OCCT follows a null pointer (#117). |
| `occt-topo`, `brep/tool.rs`, `trimmed_on_plane` | The pcurve of an offset curve in a plane parallel to its own is an offset curve. | OCCT approximates it by a B-spline; the occt-extrema that computes pcurves has no approximation. |
