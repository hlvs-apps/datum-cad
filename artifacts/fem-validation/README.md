# Native FEM validation

The measurements below were collected on Linux with an Intel Core i7-13700K, an NVIDIA GeForce RTX 4070, and Gmsh 4.14. Release builds were used for the native acceptance runs.

## Sparse-infill beam

The existing `sparse_infill_box_beam_matches_thin_wall_theory` test passed in each of nine runs. The mesh contains 4,613 base and 19,835 refined tetrahedra. Three trials per backend ran in rotating order on the same host. The analysis-time column covers meshing, setup, solve, and postprocessing. [Raw timing data](sparse-infill-timings.tsv).

| Backend | Median wall time (s) | Median analysis (s) |
| --- | ---: | ---: |
| CalculiX with SPOOLES | 14.597 | 14.399 |
| Out-of-process FieldCraft and cuDSS prototype (CalculiX-format deck) | 6.101 | 6.062 |
| FieldCraft with direct cuDSS | 3.673 | 3.347 |

Direct cuDSS was 3.97× faster end to end than SPOOLES and 1.66× faster than the out-of-process prototype on this test. Analysis time improved 1.81× versus the prototype. Host load varied between trials. The measured comparison is from the solver integration before the shared-library mesher cutover.

## Leaf spring

The authored leaf-spring case passed both obligations with the historical CalculiX 2.22/SPOOLES reference and with release FieldCraft on CPU. Both reported 12.105 mm maximum deflection, a 2.30245 safety factor, and one excluded singular edge peak. The refined mesh had 66,320 nodes and 40,907 tetrahedra, with byte-identical coordinates and connectivity. Comparing the complete exported displacement and von Mises fields gave relative L2 differences of 1.07 × 10⁻⁷ and 1.17 × 10⁻⁷. The 25,393 nodes with a safety factor of 100 or lower in either solver agreed within 9.41 × 10⁻⁷ relative. The absolute safety factor is sensitive to floating-point rounding in near-zero-stress regions.

The native run used Gmsh 4.14 as a shared library. A mount sandbox masked both installed executables and set an empty search path. The process trace showed the embedded worker launching from a temporary file after the sandbox denied execution from a memory file descriptor. Both runs disabled the result cache. Observed wall time was 57.56 s for native CPU and 37.80 s for the historical reference, under different concurrent workloads. Auto solver mode also passed both obligations and exported the same fields within the stated numerical tolerance in 12.70 s. These runs verified parity under the observed workloads.

## Contact fields on the split strip

The separate contact comparison retained both mesh levels of each authored contact case. Reference and native meshes had 7,308 and 22,117 tetrahedra. Across both directions and mesh levels, maximum deflection agreed within 0.012%, initial and final screw loads within 0.18%, and maximum assembly gap within 0.19%. At the refined mesh level, the peak strip-interface pressure differed by 10.16% downward (33.34 to 29.96 MPa) and 13.27% upward (26.40 to 22.89 MPa). The largest slip difference was 1.95%, or about 0.00007 mm on that interface. Contact fields were compared before the shared-library mesher cutover.

## Six authored structural cases

The authored load cases and obligations ran unchanged on a local copy. The historical comparison used CalculiX 2.22 with PARDISO. The native comparison used the default `auto` solver policy with cuDSS available. Neither run read FEM results from the cache. Both returned exit 3 with one passing obligation, seven indeterminate obligations, and zero failed obligations. Native simulation exported a refined field for each case.

| Case | Reference / native convergence | Reference / native case time (s) |
| --- | --- | ---: |
| `ab_tied` | Stress refinement W0802 in both. Its accepted deflection envelope was 0.607921 / 0.608476 mm. | 156.76 / 128.51 |
| `ab` | Deflection refinement W0802 in both. Base to refined maximum deflection was 1.0414 → 1.2963 / 1.0414 → 1.2964 mm. | 514.95 / 52.43 |
| `auf` | Deflection refinement W0802 in both. Base to refined maximum deflection was 1.0083 → 1.2842 / 1.0084 → 1.2842 mm. | 544.26 / 57.88 |
| `ganz_ab` | Stress refinement W0802 in both. Base to refined von Mises stress was 15.3519 → 19.2239 MPa in both. | 4.39 / 5.53 |
| `ganz_fein` | Both reported 35.26 MPa von Mises, 1.441 safety factor, 1.112 mm deflection, and 208,166 refined tetrahedra. Both reported a mesh-limited von Mises upper bound and one excluded singular edge peak. | 229.75 / 46.31 |
| `ganz_auf` | Stress refinement W0802 in both. Base to refined von Mises stress was 15.3519 → 19.2239 MPa in both. | 5.55 / 5.21 |

The tied and fine monolith cases used two-level GPU PCG on both mesh levels. The tied case's refined mesh had 235,710 tetrahedra in both solvers, and the reported stress rose under refinement from 16.4887 to 25.9482 MPa in the native run versus 16.8152 to 26.0956 MPa in the reference. Its deflection obligation passed against the same 1.31049 mm limit. The final native wall time, including VTU output, was 296.69 s with 4.44 GiB peak resident memory. These single-run case timings reflect the concurrent load on the host.


Both masked-executable runs reproduced the first native run’s obligation verdicts and generated byte-identical VTU output for all six cases. The final leaf-spring run took 10.91 s in auto mode and reproduced the earlier auto-mode VTU byte for byte. The exec traces showed Datum and its embedded Gmsh worker.

The historical full run supports the fine cases’ scalar and convergence comparison. The supplemental fine monolith field export ended when the legacy solver process died, and the supplemental tied field export was stopped under host memory pressure. A complete legacy pointwise comparison is available for the leaf spring.

## Full assembly geometry

The separate full montage was run on its read-only inputs. It has 228 parts and no authored FEM load case. The static check cleared all 25,878 pairs, with zero collisions and zero indeterminate pairs. Geometry verification returned exit 3 because two guide slide-off directions for part 217 and motion of slide 0 remained indeterminate.

## Regression gates

The final release workspace run passed 2,651 tests with zero failures (8 marked ignored in that run). The normally ignored socket-link and CUDA hardware checks were exercised separately. The command was `cargo +stable test --release --locked --offline --workspace --no-fail-fast -- --test-threads=2` with automatic backend selection. Strict workspace Clippy also passed on the same final sources.

- Stable Rust 1.100.0. Strict workspace Clippy passed with `cargo +stable clippy --locked --offline --workspace --all-targets -- -D warnings`.
- Release tests passed for datum-fem (114, including one doc-test), FEM language (30), OCCT structural (21), and cuDSS (6, including three hardware tests).
- All 11 release FEM CLI tests passed in auto mode, including the ignored locked-socket test, with an empty executable search path. The locked-socket test also passed with the library mesher on CPU.
- The same release passed the printed-screw CLI split with `DATUM_FEM_SOLVER=cpu`, four FieldCraft threads, and the result cache off. The regression completed in 1,126.63 s with 2.06 GiB peak resident memory, reporting 2.446 mm for the one-piece comparator, 2.380 mm tied, and 2.596 mm in contact.
- The ride-link FEM regression and W7 stand-in end-to-end gate passed. W7 discharged its FEM obligation in 5.40 s.
- The Gmsh-free mesher trials and deployment constraints are documented in the [mesher feasibility note](mesher-feasibility.txt).
