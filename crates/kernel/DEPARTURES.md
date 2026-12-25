# Where the kernel differs from OCCT 8.0.2 on purpose

| where | what | why |
|---|---|---|
| `occt-intss`, `intersection/seams.rs`, `close_seam_gaps` | A crossing line that ends on a seam is looked at from the seam's other side and walked on. | The kernel left out the short piece between the seams of two rings. The loop stayed open, and the boolean lost the overlap without a word (#66, #225). |
| `occt-intss`, `intersection/seams.rs`, `near_parallel_starts` | Two cylinders with axes up to 0.02 rad apart are walked along the line, from computed start points. | The method that goes round the cylinder in steps of its angle steps over such lines (#226). |
| `occt-intana`, `int_quad_quad.rs` | Any number of curves instead of 12; curves without length are left out. | Pairs of cones need 14 (#115); a curve without length made a boolean run for ever (#86). |
| `occt-bop`, `build()` after `new()` | Does not run the boolean a second time. | OCCT does it again on arguments whose tolerances the first run raised. |
| `occt-inttools`, `bean_face.rs` | Each edge's boxes are widened by that edge's own tolerance. | OCCT keeps the first edge's. |
| `occt-mesh`, `mesh_algo.rs`, `init_splitter` | A wire of edges inside of a face is no border of it. | OCCT takes two such edges that meet for an outline without area, all of the face lies outside of that, and it gets no nodes: half a ring that lies on a plate had 162 triangles (#159). |
| `occt-mesh`, `model_healer.rs`, `edges_to_amplify` | A closed edge that is a whole wire and has only one point between its ends, or none, is made finer, as OCCT does it with a wire of two edges. | With a deflection larger than a round hole in a spline face the face got no triangles (OCCT issue 1906). |
| `occt-mesh`, `range_splitter.rs` | The grid of a face of a torus is sized by its real distance from the axis. | A narrow patch beside the axis got 16 million steps. |
| `occt-topo`, `brep_tools.rs`, `read` | A `.brep` text with a node number that its triangulation does not have is refused. | OCCT keeps the number and reads outside of the array later. |
| `occt-parallel` | Booleans and meshing run on all cores with the same result; `OCCT_THREADS` sets a limit. | |
| `occt-step`, `step_file` | Strings longer than 16 kB and with a character 0 are read. | OCCT refuses the whole file at the first and gives up the entity at the second. |
| `occt-step`, `step_file`, `step_data` | A file larger than 2 GB, lists more than 200 deep in each other, and thousands of records with the same number are an error. | OCCT uses up the stack or runs for hours. |
| `occt-step`, `step_data`, grids | The normals of a tessellated face are read and written row by row, whatever the shape of the grid. | OCCT swaps rows and columns of some and reads beyond the end. |
| `occt-step`, `step_tidy` | Two points or directions are compared only if what their hashes are made of is the same. | OCCT also compares those whose hashes happen to fall into the same bucket, so it depends on the size of the table whether some that are nearly equal become one. |
| `occt-step`, `step_construct/assembly.rs`, `step_control/writer.rs` | The links of an assembly and the products without a name are counted from 1 on in each file. | OCCT counts on for as long as the program runs: the same input gives another file the second time. |
| `occt-step`, `topods_to_step/make_faceted_brep.rs` | A solid can be written as `FACETED_BREP`, with its triangles if it has any. | The test for the triangles is the wrong way round: OCCT crashes where there are none and forgets those that are there. |
| `occt-step`, `topods_to_step` | The shape that is written keeps its offset surfaces and gets no normals. | OCCT puts a surface of revolution below an offset surface of the shape itself, cut to the first face on it, and stores the normals it computes in the triangulation. |
| `occt-step`, `step_tidy` | A file from which duplicates were taken out names its own schema in the header. | OCCT makes a new model for it and forgets the settings, so an AP242 file says that it is AP214. |
