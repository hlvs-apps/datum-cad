# Where the kernel differs from OCCT 8.0.2 on purpose

| where | what | why |
|---|---|---|
| `occt-intss`, `intersection/seams.rs`, `close_seam_gaps` | A crossing line that ends on a seam is looked at from the seam's other side and walked on. | The kernel left out the short piece between the seams of two rings. The loop stayed open, and the boolean lost the overlap without a word (#66, #225). |
| `occt-intss`, `intersection/seams.rs`, `near_parallel_starts` | Two cylinders with axes up to 0.02 rad apart are walked along the line, from computed start points. | The method that goes round the cylinder in steps of its angle steps over such lines (#226). |
| `occt-intana`, `int_quad_quad.rs` | Any number of curves instead of 12; curves without length are left out. | Pairs of cones need 14 (#115); a curve without length made a boolean run for ever (#86). |
| `occt-classify`, `fclass2d.rs`, `wide_class` | A point near the wire of a narrow face is looked at exactly wherever the polygon may be off, by the largest distance over all its points, and within the bounds of the finer polygon. | OCCT measures it at the end of each edge only and keeps the bounds of the first polygon. Points inside a sliver of 0.0001 between two arcs were outside. |
| `occt-check`, `shell.rs`, `has_more_sets_than_one` | Where the number of face sets that meet at edges of three or more faces depends on the first edge taken, every edge is tried and the shell is refused if one of them says so. | OCCT takes the edges in the order of their addresses in memory: the answer changes from run to run. |
| `occt-check`, `edge.rs`, `in_face` | An edge without a 3D curve and without a curve on a plane it bounds gets `NoCurveOnSurface`. | OCCT reads a null pointer. |
| `occt-check`, `solid.rs`, `ToolSolid` | An edge without a 3D curve is passed over when a point of a shell is looked for, and a shell that was not looked at is outside none. | OCCT reads a null pointer; both solids are invalid already. |
| `occt-bnd`, `geom_bnd_surface.rs`, `bezier_surface_box` | The box of a part of a Bezier surface is the box of the poles of that part. | OCCT takes points on a grid and adds nothing for what lies between them: the box is too small (OCCT #1799). |
| `occt-bndbase`, `geom_bnd_lib2d.rs`, `bspline2d_box` | A range that leaves the period of a closed B-spline curve is followed through it. | OCCT cuts the range off at the end of the period, and the box lacks the rest (OCCT #1915). |
| `occt-brepbnd`, `optimal.rs`, `adjust_face_box` | Where a surface sticks out beyond the edges of a face, the places farthest out are looked for and each is asked whether it lies inside the outline. | OCCT asks only for the place nearest to the side of the box. The box was too large when that place was at the other end (#124), and too small when another one was inside. |
| `occt-brepbnd`, `optimal.rs`, `can_use_edges` | The offset of a surface of straight lines is boxed by its own extreme points, unless it has straight lines too (plane, cylinder, cone, drawn curve). | OCCT boxes it by its edges, and the box lacks what bulges out between them (#123). |
| `occt-brepbnd`, `optimal.rs`, `within` | A face whose outline goes beyond the bounds of its surface is boxed as far as the outline goes. | OCCT stops at the bounds. Faces of STEP files on the offset of an arc go on beyond it (#123). |
| `occt-bop`, `build()` after `new()` | Does not run the boolean a second time. | OCCT does it again on arguments whose tolerances the first run raised. |
| `occt-inttools`, `bean_face.rs` | Each edge's boxes are widened by that edge's own tolerance. | OCCT keeps the first edge's. |
| `occt-bndbase`, `bndlib.rs`, `add_far_torus_points` | The box of a patch of a ring holds the patch, also when the ring leans. | OCCT's is too small by up to 8 % of the tube, and far more when the tube is thicker than the ring: a boolean of rounded pins then missed pairs of faces and lost the overlap without a word. |
| `occt-gprop`, `face.rs` | A face swept from a curve with many spans gets as many points as they need, and the variant with a tolerance refines in both directions. | OCCT takes 18 points whatever the curve (OCCT #1675). |
| `occt-extrema2`, `ext_elc.rs` | Circles about one axis in different planes are solved by their formula. | OCCT searches with 500,000 evaluations (OCCT #1859). |
| `occt-approx2`, SameParameter | The tolerance is measured at both ends too, and a number that is none is an error. | OCCT #1843. |
| `occt-geom`, trimmed curves | Bounds that are no numbers are an error. | OCCT #1872. |
| `occt-classify`, `brep_class3d.rs`, `face_bbox` | A line that misses the box of a face is not tried on the face. | Speed; the result is the same as long as the box holds the face. |
| `occt-mesh`, `range_splitter.rs` | The grid of a face of a torus is sized by its real distance from the axis. | A narrow patch beside the axis got 16 million steps. |
| `occt-parallel` | Booleans and meshing run on all cores with the same result; `OCCT_THREADS` sets a limit. | |
| `occt-gprop`, `gauss.rs`, `compute_adaptive` | The adaptive properties also split the face across its boundary curves, and their error counts it. | OCCT never does the splits (its test ends after the first round), so a sphere of splines had a volume wrong by 3e-6 while 5e-10 was reported (OCCT #1675). |
