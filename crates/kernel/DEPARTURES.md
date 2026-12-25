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
| `occt-shapeanalysis`, `occt-shapefix`, `occt-shapeupgrade`, `occt-shapeprocess` | An edge without vertices, a face without a surface or a curve that is missing is an `Err`. | OCCT throws in some places and crashes in others. |
| the same | Shapes that lie in a map are visited in the order in which they came into it. | OCCT goes by the addresses, so its result can change from run to run (`ShapeFix_FaceConnect`, `ShapeFix_EdgeConnect`). |
| the same | The messages of `ShapeExtend_MsgRegistrator` are not kept. | Nothing here reads them; the status of each tool tells the same. |
| `occt-shapefix`, `compose_shell.rs` | The cutting along the grid ends with an error after 1000 turns; the size of a patch beyond the grid is 0. | OCCT can turn for ever, and reads behind the array. |
| `occt-shapeupgrade`, `face_divide.rs`, `split_surface.rs` | A division by area ends with an error after 50 steps into each other or when it asks for more than a million patches. | OCCT runs out of stack or memory where the area does not go down. |
| `occt-shapeupgrade`, `split_curve.rs` | Behind the last knot the search for a kink ends; a piece without a curve is an error. | OCCT reads behind the array and leaves an empty curve in the edge. |
| `occt-shapeupgrade`, `split_surface.rs`, `Continuity` | The curve under an extrusion or a revolution is not changed in the surface of the input. | OCCT puts the cut curve into the surface that the input still holds. |
| `occt-shapeanalysis`, `shape_construct` | `ConvertSurfaceToBSpline` gives up when C0 fails too; `MakeTriangulation` cuts at most 1000 times. | OCCT tries again without end. |
| `occt-shapeanalysis`, `canonical_recognition.rs` | The curves and surfaces of a shape with a location stay where they are. | OCCT moves a curve or a surface that is analytical already inside the shape it was asked about. |
| `occt-shapeanalysis`, `check_small_face.rs` | The precision is -1 (that of the shape) until it is set. | OCCT does not set it to anything. |
