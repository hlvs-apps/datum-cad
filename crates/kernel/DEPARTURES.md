# Where the kernel differs from OCCT 8.0.2 on purpose

| where | what | why |
|---|---|---|
| `occt-intss`, `intersection/seams.rs`, `close_seam_gaps` | A crossing line that ends on a seam is looked at from the seam's other side and walked on. | The kernel left out the short piece between the seams of two rings. The loop stayed open, and the boolean lost the overlap without a word (#66, #225). |
| `occt-intss`, `intersection/seams.rs`, `near_parallel_starts` | Two cylinders with axes up to 0.02 rad apart are walked along the line, from computed start points. | The method that goes round the cylinder in steps of its angle steps over such lines (#226). |
| `occt-intana`, `int_quad_quad.rs` | Any number of curves instead of 12; curves without length are left out. | Pairs of cones need 14 (#115); a curve without length made a boolean run for ever (#86). |
| `occt-hlr`, `hlralgo/projector.rs`, `project_2d` | A projected point is set from every view. | From the third of the standard views (`TrsfType` 0) OCCT computes the point and forgets to give it back, so all of the drawing lies in one point: a cylinder came out hidden where it is seen. |
| `occt-hlr`, `hlrbrep/edge_data.rs`, `FaceIterator` | A wire without edges, or with degenerated ones only, is passed over. | OCCT stops there and reads an edge that is not there. |
| `occt-bop`, `build()` after `new()` | Does not run the boolean a second time. | OCCT does it again on arguments whose tolerances the first run raised. |
| `occt-bopds`, `algo_tools_2d.rs`, `pcurve_through_points` | A curve on a surface that is more than 0.001 mm off is made again, through the nearest points on the surface. | OCCT's walk along the curve stops where a surface folds: a drum pushed 0.0001 degrees aslant into a plate of 800 mm3 left 815 mm3 where 672 are right, with a vertex tolerance of 7.5 mm. |
| `occt-inttools`, `bean_face.rs` | Each edge's boxes are widened by that edge's own tolerance. | OCCT keeps the first edge's. |
| `occt-bnd`, `bndlib.rs`, `add_far_torus_points` | The box of a patch of a ring holds the patch, also when the ring leans. | OCCT's is too small by up to 8 % of the tube, and far more when the tube is thicker than the ring: a boolean of rounded pins then missed pairs of faces and lost the overlap without a word. |
| `occt-bnd`, `geom_bnd_surface.rs`, `bezier_surface_box` | The box of a part of a Bezier surface comes from the poles of that part. | OCCT looks at points on a grid and may leave a bulge out (OCCT #1799). |
| `occt-bnd`, `geom_bnd_lib2d.rs` | The box of a periodic 2D spline holds the part beyond the end of the period. | OCCT leaves it out (OCCT #1915). |
| `occt-gprop`, `face.rs` | A face swept from a curve with many spans gets as many points as they need, and the variant with a tolerance refines in both directions. | OCCT takes 18 points whatever the curve (OCCT #1675). |
| `occt-extrema2`, `ext_elc.rs` | Circles about one axis in different planes are solved by their formula. | OCCT searches with 500,000 evaluations (OCCT #1859). |
| `occt-approx2`, SameParameter | The tolerance is measured at both ends too, and a number that is none is an error. | OCCT #1843. |
| `occt-geom`, trimmed curves | Bounds that are no numbers are an error. | OCCT #1872. |
| `occt-mesh`, `mesh_algo.rs`, `init_splitter` | A wire of edges inside of a face is no border of it. | OCCT takes two such edges that meet for an outline without area, all of the face lies outside of that, and it gets no nodes: half a ring that lies on a plate had 162 triangles (#159). |
| `occt-mesh`, `model_healer.rs`, `edges_to_amplify` | A closed edge that is a whole wire and has only one point between its ends, or none, is made finer, as OCCT does it with a wire of two edges. | With a deflection larger than a round hole in a spline face the face got no triangles (OCCT issue 1906). |
| `occt-mesh`, `range_splitter.rs` | The grid of a face of a torus is sized by its real distance from the axis. | A narrow patch beside the axis got 16 million steps. |
| `occt-topo`, `brep_tools/read.rs`, `bin_tools.rs` | A `.brep` file, text or binary, with a node number that its triangulation does not have is refused. | OCCT keeps the number and reads outside of the array later. |
| `occt-fillet2d`, `builder.rs`, `build_chamfer_edge` | A chamfer whose two ends are the same point is an error. | OCCT makes an edge whose direction is not a number and says that it is done. |
| `occt-gce` | Points that are the same, a point on the centre of a circle or an ellipse with a negative radius are errors. | OCCT leaves out gp's checks inside its library and answers with numbers that are none, or with a status it never wrote. |
| `occt-brepalgo`, `image.rs`, `image` | A shape without an image gives a list with that shape alone. | OCCT keeps one list for all such questions of the process and appends to it. |
| `occt-parallel` | Booleans and meshing run on all cores with the same result; `OCCT_THREADS` sets a limit. | |
