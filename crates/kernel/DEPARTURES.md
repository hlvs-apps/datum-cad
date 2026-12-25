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
| `occt-gce` | Points that are the same, a point on the centre of a circle or an ellipse with a negative radius are errors. | OCCT leaves out gp's checks inside its library and answers with numbers that are none, or with a status it never wrote. |
| `occt-projapprox`, `hcomp.rs`, `has_seam`, `project` | The border of a surface that is cut to less than its period is no seam, and a curve that lies beyond it by less than the tolerance is projected onto it. | OCCT looks for crossings with that border. Of a curve that runs along it or ends at it, only a part is projected, or the search does not end. |
| `occt-projapprox`, `hcomp.rs`, `MAX_SPLITS`, `split_index` | At most 100 crossings with a seam; a seam is searched only when some point lies off it; a crossing behind the last point is skipped when nothing is found there. | On a torus or a turned circle OCCT does not end when the curve runs along one of the two seams. |
| `occt-topopebrep`, `tool_functions.rs`, `trsl_uv_modif_e` | Moves the curve of the one edge into the period of the face. | OCCT moves the curve itself, and with it every other edge that shares it. |
| `occt-bspl`, `bsplclib.rs`, `knot_sequence`, `prepare_unperiodize`, `unperiodize`, `build_knots` | A periodic spline whose degree reaches over more than one period repeats the period as often as it needs. | OCCT reads beyond the knots, or takes the second repetition for the first. |
| `occt-parallel` | Booleans and meshing run on all cores with the same result; `OCCT_THREADS` sets a limit. | |
| `occt-topopebrep`, `ds/tki.rs` | Goes through the indices of a kind in ascending order. | OCCT goes by the buckets of its hash map. The orders are the same as long as no index is larger than the number of buckets. |
| `occt-blend`, `chfids/fil_spine.rs`, `max_rad_from_seq_and_laws` | A law that was never evaluated is evaluated once first. | It has no bounds until then: OCCT takes the radius at -1e100, and with a periodic law it searches for ever. |
| `occt-topopebrep`, `ds/process_interferences_tool.rs`, `fun_select3d_i` | An interference that another one stands for leaves the list it is in. | OCCT removes it from another list, with an iterator of this one. That breaks both lists, and other interferences get lost. Fillets do not reach it. |
| `occt-fillet`, `chfi3d/builder_1.rs`, `reorder_faces` and `progress` | A contour that comes back to one of its edges without closing, and faces that do not go round their vertex, are an error. | OCCT goes round without end and takes more and more memory. |
| `occt-fillet`, `chfi3d/builder_c1.rs`, `extend_surface`, and `occt-geomfill`, `extend_surf_by_length` | The spline surfaces of the given faces stay as they are. | OCCT raises the degree of such a surface in place before it makes it longer: the given shape changes, and its points move by roundings. |
| `occt-fillet`, `chfi3d/builder_c1.rs`, `cut_off_shrunk_part` | When the whole end of a fillet shrinks to a line, the tolerance of the point there stays. | OCCT looks for the curve beside the line, finds none, and reads numbers that it never wrote. |
