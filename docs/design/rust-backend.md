# The backend for the Rust kernel

`datum-occt` talks to its geometry kernel through one flat bridge: a context that owns shapes, named by handles, and
some 160 functions. The C++ side of it is `crates/datum-occt/src/*.cpp` over OpenCASCADE 7.9. The Rust side is
`crates/datum-kernel` over `crates/kernel`. The cargo feature `rust-kernel` of `datum-occt` and `datum-cli` chooses the
Rust side. Everything above the bridge, and every test, is the same for both.

## Rules

1. The names and signatures are those of the C++ bridge (`mod ffi` in `lib.rs`, `mod bridge` in `viewer.rs`).
2. A function checks its input, calls the kernel and checks that there is a result. Where the kernel is wrong, the kernel
   is repaired, with a test there. Nothing in `datum-kernel` goes round one of its faults.
3. Code of the C++ side is kept only when it answers a question that the kernel does not answer.
4. `datum-kernel` is MIT and holds no code of the kernel, which is LGPL.
5. Every function runs in `error::called`. That is the only place where a panic of the kernel is caught.
6. The result depends neither on threads nor on the order of a hash map.
7. The shapes of the arena stay as they are. What writes into its input gets a private copy.

## What the C++ side has and Rust does not need

| C++ | why it is gone |
|---|---|
| `exchange_mutex`, `hlr_mutex`, `blend_mutex`, the warm-up in `new_ctx` | The kernel has no state of the process. |
| `settle_splines` (`splines.cpp`) | A spline keeps its cached value behind a `OnceLock`. |
| handlers of signals | A fault is a panic, not a signal. |
| `XcafDocument` | A document is a value and ends with the call. |
| `volumes_lock` | The volume of a shape is a `OnceLock` in its slot. |
| `moved_from`, `ShapeShares`, `FaceShares` | They made the check of a boolean's volume cheap. That check is gone. |
| `run_parallel` with its own handling of errors | `batch::side_by_side`; each piece of work catches its own failure. |
| `KernelParallel`, `inner_parallel` | The loops of the kernel share the cores among themselves. |

Still there, for another reason than in C++:

- **Private copies.** The kernel writes tolerances, curves on faces and triangles into the shapes it is given, as OpenCASCADE
  does. That is no data race in Rust. But the result of a later operation would depend on what ran before it.
- **`freeze_operands`.** Putting a shape into a compound marks it. The mark is atomic, so there is no race. But a batch that
  stops early leaves it to the threads which operands are marked, and the mark is part of the exact bytes that name a shape
  in the caches.
- **Copies in the memo.** Two instances must not share their parts: a STEP file writes what shares as one product.
- **Bundles.** A worker hands its shapes over and forgets them. The shapes could be shared, but nobody needs that.

## What becomes of the code that goes round OpenCASCADE

| C++ | lines | decision |
|---|---|---|
| `boolean.cpp`, `near_filler.cpp`, `cone_crossing.cpp` | 713 | Not translated. The kernel's own boolean. |
| `lost_lines.cpp`, `crossings.cpp`, `sheet.cpp`, `carriers.cpp`, `hulls.cpp` | 3097 | Not translated. The kernel has to find every crossing line and every nearest place itself. |
| `shim.cpp` 1865-3160: witnesses, volume checks, imprinted lines | 1300 | Not translated. |
| `shim.cpp` 8620-9380: the gap engine | 760 | Not translated. The kernel's `DistShapeShape`; what is slow is made fast there. |
| `overlap.cpp`, `triangle_bodies.cpp`, `doubts.cpp`, `shared_box.cpp` | 2193 | Not translated as checks of a boolean. `overlap.cpp` is not needed for bodies of many triangles: once the triangles of a flat wall are one face (`facets::without_seams`), two discs of 4000 long triangles take 5 s instead of 140. More than 5 million pairs of faces are an error. |
| `nested.cpp`, `facets.cpp`, `mesh_part.cpp`, `step_solids.cpp` | 1276 | Translated: which bodies a heap of triangles bounds is not asked of a kernel. |
| `rays.cpp` | 1167 | Not translated. The kernel's `curves_face::Intersector`, repaired where it loses a crossing (#53). |
| `bounds.cpp`, `shape_box.cpp`, `boxes.h`, `chords.cpp` | 1425 | Only what proves a box or a chord: for `loose_geometry` and the bands of the collision mesh. The kernel's boxes were repaired, but nothing proves them. |
| `measure.cpp` | 917 | Translated for its error bound. The kernel tells the largest estimate for one face, not how far a volume may be off, and does not close the gaps between faces. |
| `step_file.cpp`, the writing and the instancing of STEP in `shim.cpp` | 1600 | Not translated here: `occt_step::for_datum` has them already. |
| `meshed.cpp` | 223 | Translated: it says when a mesh has a hole. |

## Every function

Kind: **call** a plain call of the kernel, with the checks of its input. **own** datum's own logic, to be translated.
**bound** something the kernel does not prove, to be translated. **hook** for tests of the C++ side; goes away.
State: **done**. Three hooks for tests are only declared, see below.

### Context, history, batches: `context.rs`, `history.rs`, `batch.rs`, `error.rs`

| function | kind | state | |
|---|---|---|---|
| `new_ctx`, `occt_version` | own | done | `datum-occt` adds the hash of all sources to the version, so a changed kernel misses every cache. |
| `arena_len`, `arena_epoch`, `arena_mark_live`, `arena_truncate` | own | done | |
| `arena_export`, `arena_import` | own | done | |
| `memo_keep`, `memo_instance`, `freeze_operands` | own | done | |
| `face_total`, `face_history` | own | done | |

### Primitives and moves: `primitives.rs`, `transforms.rs`

| function | kind | state | |
|---|---|---|---|
| `cylinder`, `cone`, `box3`, `sphere`, `revolve` | call | done | `occt_prim::api`, `MakeRevol` |
| `translate`, `rotate`, `rotate_z`, `mirror` | call | done | `modifier::Transform` |
| `locate` | call | done | A location, no copy. |

### Profiles and surfaces: `profiles.rs`, `surfaces.rs`

| function | kind | state | |
|---|---|---|---|
| `profile`, `extrude` | call | done | `find_surface::make_face_wire`, `MakePrism` |
| `revolve_profile` | call | done | `MakeRevol`; the profile must not cross the axis. |
| `profile_outline`, `profile_area` | call | done | `occt_gce` for arcs, `MakeWire`, `MakeFace` |
| `profile_ellipse` | call | done | One edge, which begins at +X. |
| `profile_spline` | call | done | `GeomApiInterpolate`: closed, C1 at the first point and C2 at the others. `InterCurveCurve` finds where it crosses itself. |
| `offset_profile` | call | done | `MakeWireOffset` with round corners: one loop, or an error. |
| `fillet_profile` | call | done | `MakeFillet2d`. The holes of a face stay; the C++ side refuses such a face. |
| `face_surface_types` | call | done | |
| `surface_patch`, `trim_surface` | call | done | `MakeFace` |
| `stitch` | call | done | `occt_sewing`, `orient_closed_solid`, `primitives::sound_solid` |
| `thicken` | call | done | `MakeThickSolid`, the simple one, `primitives::sound_solid` |

### Booleans and compounds: `booleans.rs`

| function | kind | state | |
|---|---|---|---|
| `cut`, `fuse`, `fuse_many`, `intersect`, `construct` | call | done | `BooleanOperation`, non-destructive. `E0417` where the volume of the result is none that its operands allow, or the result is an open surface. |
| operands of several solids: `groups.rs` | own | done | See below. |
| `booleans`, `cut_measures`, `shape_measures` | own | done | |
| `compound`, `compound_children`, `solids_of` | call | done | |
| `prism_solid` | own | done | The body and the prisms of the faces that look ahead, in one fuse. `E0417` for a curved face that looks both ways. |
| `connected_pieces` | own | done | A fuse, then shells inside one another: `outer_shell`, `SolidClassifier`. |
| `valid_single_solid` | call | done | |

**Operands of several solids.** The kernel does not cross the solids within one argument. Where two of them overlap, it loses
one of them, or the whole cut (#92). Whether two may overlap is told by their boxes. Then:

- A fuse takes every solid as an argument of its own, also where they only touch: it welds them.
- A cut takes the solids of its tools so. The base is welded first where its solids overlap. If the tool misses, the base stays
  as it is.
- An intersect welds both sides first where their solids overlap.

Welded first, for in one boolean the outline of the one solid would stay as a line in a bore through the other. Solids that only
touch stay two bodies in a cut and an intersect, and go in as one argument: else the outline of the one would be drawn into the
face of the other. The C++ side says `E0417` for operands that overlap themselves.

### Fillets, chamfers, offsets, shells, regions: `blends.rs`, `regions.rs`

| function | kind | state | |
|---|---|---|---|
| `fillet`, `chamfer`, `fillet_edges`, `chamfer_edges` | call | done | `MakeFillet` / `MakeChamfer`. Every result is checked: closed, valid, as many solids, a volume the round can account for. |
| `round_in` | own | done | The choice of edges, and why a fillet failed, are datum's. Needs the stripe status and the faulty contours of the builder. |
| `offset_shape` | call | done | `MakeOffsetShape::perform_by_join`; `BRepOffset_MakeOffset::SelfInter` is not ported, OpenCASCADE does not call it from there. |
| `shell` | call | done | `MakeThickSolid::make_thick_solid_by_join` |
| `edges_in_region` | own | done | Crossings of an edge with the faces of a region: `occt_classify::inter` |
| `classify_points`, `faces_in_region` | own | done | `SolidClassifier` alone. |
| `region_overlap` | call | done | A common of a compound of faces with a solid, and its area. |
| `surface_curvature_near` | own | done | `SLProps`, projections on edges and faces |

### Sweeps, lofts, threads, gears: `sweeps.rs`, `sweeps/`

| function | kind | state | |
|---|---|---|---|
| `gear_prism`, `loft` | call | done | `ThruSections`; `primitives::sound_solid` for placed sections. An error where a wall goes through itself (`crossing_itself`); the C++ side takes it. |
| `sweep`, `analytic_sweep_sections` | own | done | `around.rs`: a circle or a helix in pieces, `MakePipeShell`, sewn. The arc of `sweep` is one pipe. |
| `sweep_point_path` | own | done | `along.rs`; stations, upward direction and profile in `spine.rs`, walls and sewing in `stretch.rs`. |
| `sweep_segment_path` | own | done | `segments.rs`: prisms, solids of revolution and pipes, sewn. |
| `sample_point_path_spine` | call | done | `occt_approx::GeomApiInterpolate` |

Whether a sweep runs into itself (`apart.rs`) is asked of `occt_brepextrema::nearest`. The C++ side asks `BRepExtrema_DistShapeShape` and
confirms each answer, for that finds a distance of 0 between bodies that are apart.

### Volumes, areas, boxes: `volumes.rs`, `bounds.rs`

| function | kind | state | |
|---|---|---|---|
| `volume`, `surface_area` | bound | done | `integral.rs`: from knot to knot, with the gaps between faces closed. The kernel's own integral is told only where a face lacks an edge, with an infinite error. |
| `volume_bounds` | own | done | Only what was measured already. |
| `volume_error` | bound | done | What a Kronrod rule and the Gauss rule inside it differ by, added up over all pieces, and what is open. |
| `volume_adds_up` | own | done | `operands.rs` finds the bodies of a mesh. |
| `open_surface` | own | done | |
| `centroid` | bound | done | From the same integral as the volume; refused when it may be off by more than 1e-4 mm. |
| `survey` | bound | done | Moments with their errors; `skins.rs` for a mesh that runs through itself. |
| `measure_bbox`, `measure_bbox_tight`, `bounding_extent` | call | done | `brep_bnd_lib::add`, `add_optimal` |
| `loose_geometry` | bound | done | A curve or a surface is turned into a spline, exactly, and lies within the box of its poles. No box for the parallel of a curve or a surface. |
| `measure_mate` | own | done | The largest cylinder or plane, and which of equal ones. |

### Pairs: `pairs.rs`, `operands.rs`, `skins.rs`

| function | kind | state | |
|---|---|---|---|
| `distance`, `separation`, `separation_exceeds` | call | done | `occt_brepextrema::nearest`: `nearest`, `within`. Not `DistShapeShape`, which starts from a coarse grid (#180). One in the other: a corner of each piece, `Body::holds`. |
| `common_volume` | own | done | Nothing where the surfaces are apart and none is in the other; else a boolean for every two solids, and one of all together for those of one side that overlap. An error where the boolean contradicts what is cheap to see: more than the smaller one has, less than a ball that lies in both, or nothing though the faces cross or lie along each other so long that this cannot be told (`crossing`). What the boolean took for one place is not looked at again. |
| `pair_query`, `exact_pairs` | own | done | On top of these. |
| `interference_within`, `volume_overlaps` | own | done | Every pair within a shape, with its centre and box. The bodies of a mesh come from `skins.rs`, as solids with their cavities: the C++ side refuses a mesh with a cavity. |
| `least_shared` | bound | done | The common itself. |
| `new_solid_facts` | own | done | Empty. What is known of a shape is kept by the context (`operands.rs`), without its place. |

### Bearings and rays: `contacts.rs`

| function | kind | state | |
|---|---|---|---|
| `planar_bearing`, `planar_bearing_measure` | own | done | Thin prisms of both flat faces and their common. |
| `cylindrical_spans`, `conical_spans` | own | done | |
| `ray_hits` | call | done | `CurvesFaceIntersector`. A free face is crossed by bounds on its pieces (`occt_classify::pieces`), and a line that touches one is asked again beside it. |

### Meshes: `meshes.rs`, `meshed.rs`, `mesh_bounds.rs`

| function | kind | state | |
|---|---|---|---|
| `triangulate`, `write_stl` | own | done | `IncrementalMesh`, then every triangle that is measured to be off is split (`MeshedFace::split_to`). The shape is meshed again, finer, only where the lines of the edges are off or a face has no triangles. An error for a deflection that is not reached and for a hole. The slot of the shape keeps the last triangles. |
| `collision_mesh`, `solids_collision_mesh` | bound | done | A proven band for each plane face. A curved face that the mesher says is off by more than 0.0125 mm is split until that is proven (`Curved`); a face without a proof keeps what the mesher says. |
| `collision_face_bounds` | hook | done | `mesh_samples.rs` holds those bounds against samples. |
| `face_counts` | own | done | |
| `mesh_triangles`, `all_solid` | own | done | |
| `missing_without_small_faces` | hook | done | For `faces_missing` in `meshed.rs`. |

What the C++ side does besides, and is not needed here: finer rounds of the mesher before triangles are split, the geometric bound
beside the parametric one (the latter is looked at in smaller pieces instead), settings of the mesher for sweeps alone.

### Exact bytes and descriptions: `brep.rs`, `describe.rs`

| function | kind | state | |
|---|---|---|---|
| `brep_check_valid`, `has_mesh`, `pairs_share` | call | done | |
| `brep_write`, `brep_bytes`, `brep_load` | call | done | `occt_topo::exact`. The formats of OpenCASCADE compute locations, directions and frames again when they are read; this one keeps every number. `brep_bytes` reads the bytes back and compares them all the same. |
| `shape_contents`, `mesh_keys` | own | done | On top of these bytes. |
| `describe_brep`, `brep_rebuild` | own | done | `describe.rs`, with the form of the record. |

### Files: `step.rs`, `import.rs`, `facets.rs`, `stl.rs`

| function | kind | state | |
|---|---|---|---|
| `write_step`, `write_step_named`, `write_step_assembly`, `step_contents` | call | done | `occt_step::for_datum` has them under the same names. |
| `import_step`, `import_assembly`, `import_step_product`, `import_step_product_with`, `inspect_step` | call | done | The same. `facets.rs` makes surfaces for bodies of triangles, with `nested.rs`. A product or all bodies are read together with the files that the file names; a whole file or its members are not, and a product that is in another file is an error there. What cannot be read of a body (a number, a face, a whole body) is an error that names the entity and its product; OpenCASCADE leaves it out without a word. |
| `import_stl` | own | done | `stl.rs` reads the triangles, `make_shape_on_mesh` makes a face of each. The reader of `occt-io` passes over what it cannot read; here that is an error. |
| `xcaf_open_documents` | hook | done | Always 0. |

### Drawings and sections: `drawings.rs`

| function | kind | state | |
|---|---|---|---|
| `project_hlr`, `project_hlr_bodies` | call | done | `occt_hlr`: the edges of the seen and hidden outlines |
| `swept_outline` | own | done | The outline of the hidden lines, `ConnectEdgesToWires`, a parallel (`OffsetWire`), a prism. |
| `section` | own | done | A common with a half space, and the outlines of the new faces. |
| `section_plane_on_face` | call | done | `add_optimal` |
| `section_curves` | call | done | `SectionApi` |
| `laser_profile` | own | done | `UnifySameDomain`, and that the part is a plate. |

### The viewer: `viewer/`

| function | kind | state | |
|---|---|---|---|
| `own_frame`, `turned_face_boxes` | call | done | |
| `new_display_model`, `face_keys`, `face_part`, `display_body` | own | done | The steps of the mesher one by one: `discretize_edges`, `heal_model`, `pre_process_model`, then `MeshAlgo` for each face by itself. |
| `closest_points` | own | done | `occt_brepextrema::nearest`; `viewer_closest.cpp` is not translated. |
| `point_on` | own | done | |

### Hooks for tests: `test_hooks.rs`

These look into the C++ side. A switch does nothing here and a counter is 0.

`set_gap_reference`, `gap_engine_queries`, `set_common_reference`, `set_imprint_crossings`, `set_crossing_looks`,
`outer_shells_known`, `boolean_witnesses`, `common_checks_skipped`, `common_pairs_left_out`, `separation_pairs_measured`,
`piece_looks`, `last_facts_shapes`, `cone_crossings_end` (true).

These are errors, and go: `check_boolean_volume`, `boolean_volume_allowed`, `overlap`, `face_crossings`, `nearer_than`.

`spline_outside` (`bounds.cpp`) and `beside_chord` (`chords.cpp`) are errors too: neither file is translated. `spline_counts` (how many
splines there are; none has anything left to write) is only declared.

## What the tests show of the kernel

The C++ side holds every boolean against its operands and says `E0417` when the kernel is wrong. Here the check is weaker:
it sees only a result that its operands cannot allow. **So a wrong boolean can be a wrong part without a word.** Each of
these has to be repaired in the kernel before anybody uses the feature for a part. 19 tests of `datum-occt` and one of
`datum-cli` fail with the Rust kernel.

A wrong number, and no error:

| file | test |
|---|---|
| `boolean_operands` | `a_fuse_of_a_bar_and_a_twisted_loft_keeps_both_over_every_overlap`, `a_fuse_of_three_operands_keeps_every_one`, `cut_and_intersect_of_the_same_pair_are_right_too` |
| `lost_overlaps` | `a_hollow_ball_and_a_post_are_one_solid`, `a_line_beside_an_edge_is_told_by_the_volume`, `a_result_whose_faces_do_not_meet_their_edges_is_wrong`, `two_bodies_in_one_place_share_their_volume`, `what_the_kernel_cannot_do_is_an_error` |
| `common_volume_overlap` | `a_common_with_a_part_wrong_is_not_believed` |
| `boolean_consistency` | `a_post_beside_a_swept_track_overlaps_only_by_its_pegs`: the whole post is taken for inside the track. |
| `discharge` | `what_the_kernel_loses_decides_no_volume_wrongly`: **a volume obligation passes that should not.** |
| `lost_overlaps` | `the_box_of_a_turned_body_is_no_larger_than_it_is`: 12.28 for 10.15. |
| `datum-cli`, `cli_collision_curved` | `two_equal_parts_in_one_place_collide`: no collision is told. |

An error where there is an answer:

| file | test |
|---|---|
| `boolean_operands` | `a_common_volume_the_kernel_loses_is_never_measured_as_clear`, `a_wrong_solid_of_a_banked_rail_is_still_an_error`, `two_pieces_of_a_lane_that_overlap_end_to_end_weld_into_one` |
| `lost_overlaps` | `a_plate_with_spline_walls_shares_what_it_shares`, `round_solids_that_overlap_share_what_they_share` |
| `common_volume_overlap` | `triangles_bound_what_curved_solids_share` |
| `section` | `a_ball_is_cut_a_hair_beside_its_middle` |

A panic of the kernel is an error, and Rust's own message about it does not reach stderr: a hook in `error.rs` keeps quiet while
the thread is in a call of the bridge or runs items of a loop of the kernel. Every other panic goes to the hook that was there before.
