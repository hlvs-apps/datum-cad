# Where the kernel differs from OCCT 8.0.2 on purpose

| where | what | why |
|---|---|---|
| `occt-intss`, `intersection/seams.rs`, `close_seam_gaps` | A crossing line that ends on a seam is looked at from the seam's other side and walked on. | The kernel left out the short piece between the seams of two rings. The loop stayed open, and the boolean lost the overlap without a word (#66, #225). |
| `occt-intss`, `intersection/seams.rs`, `near_parallel_starts` | Two cylinders with axes up to 0.02 rad apart are walked along the line, from computed start points. | The method that goes round the cylinder in steps of its angle steps over such lines (#226). |
| `occt-intana`, `int_quad_quad.rs` | Any number of curves instead of 12; curves without length are left out. | Pairs of cones need 14 (#115); a curve without length made a boolean run for ever (#86). |
| `occt-bop`, `build()` after `new()` | Does not run the boolean a second time. | OCCT does it again on arguments whose tolerances the first run raised. |
| `occt-inttools`, `bean_face.rs` | Each edge's boxes are widened by that edge's own tolerance. | OCCT keeps the first edge's. |
| `occt-mesh`, `range_splitter.rs` | The grid of a face of a torus is sized by its real distance from the axis. | A narrow patch beside the axis got 16 million steps. |
| `occt-fillet2d`, `builder.rs`, `build_chamfer_edge` | A chamfer whose two ends are the same point is an error. | OCCT makes an edge whose direction is not a number and says that it is done. |
| `occt-gce` | Points that are the same, a point on the centre of a circle or an ellipse with a negative radius are errors. | OCCT leaves out gp's checks inside its library and answers with numbers that are none, or with a status it never wrote. |
| `occt-gcc`, `util.rs`, `Arr1` | The arrays of solutions grow, up to 64. | OCCT has room for a fixed number, writes past the end and breaks its memory; ordinary pairs of circles have more (`GccAna_Circ2d2TanOn`, `Circ2d3Tan`). |
| `occt-gcc`, `circ_circ_lin` and `circ_circ_curve` of `Circ2d2TanOn` | The array of radii has 4 entries; those that were never set are infinite and fit no qualifier. | OCCT has room for 2, and reads what lies behind them. |
| `occt-gcc`, `ana/circ2d_tan_on_rad.rs`, `circ_circ` | The one circle of a radius that just fits gets its qualifier and its point on the first circle. About a common centre it is an error. | OCCT writes the qualifier before the array and breaks its memory. |
| `occt-gcc`, `geom2d/functions.rs`, `FunctionTanCuCuOnCu` | With a circle, a curve and a centre on a circle the first argument is that circle. | OCCT marks it as a curve and evaluates one that was never set. |
| `occt-geom`, `adaptor2d_curve.rs`, `OffsetAdaptorCurve2d` | A range that holds no bound of the basis curve is one interval; a range that reaches past the bounds is an error. | OCCT looks for the bound outside its array. `Geom2dGcc_Circ2dTanOnRad` with two curves does so: it leaves the range of the second one empty, and like OCCT finds nothing there. |
| `occt-math`, `minimum_nd.rs`, `NewtonMinimum` | A second derivative without an eigenvalue that is a number is a function error. | OCCT reads before its vector. |
| `occt-parallel` | Booleans and meshing run on all cores with the same result; `OCCT_THREADS` sets a limit. | |
