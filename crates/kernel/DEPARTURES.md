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
| `occt-step`, `step_construct/assembly.rs` | The links of an assembly are counted from 1 on in each file. | OCCT counts on for as long as the program runs: the same input gives another file the second time. |
| `occt-step`, `step_caf_control/writer.rs`, `comp_mdgpr` | The styles of the products stand in the file in the order in which the products were written. | OCCT takes them in the order of the addresses of their shapes: two runs give two files. |
| `occt-step`, `step_caf_control/writer.rs`, `transfer_extern_file` | A file for one product holds the styles of that product only. | OCCT keeps the styles of the products before it, and so writes these and all they refer to into its file, too. |
| `occt-step`, `step_caf_control/writer.rs`, `set_default_instance_color` | A hidden component without a colour, of a product without one, is written as white and hidden. | OCCT crashes. |
| `occt-step`, `step_construct/styles.rs`, `create_nauo_srd` | The style of a component that is scaled or mirrored refers to its transformation. | OCCT takes a transformation without scale for granted and crashes. |
| `occt-step`, `step_construct/extern_refs.rs`, `file_name` | Nobody looks whether another file is there, and none is opened. The product knows the name of its file, and whoever asks for its shape gets an error. | OCCT opens every file that a file names. |
| `occt-step`, `step_caf_control/reader.rs` | Styles that override each other in a ring, and usages of components that do, are followed once. | OCCT uses up the stack. |
