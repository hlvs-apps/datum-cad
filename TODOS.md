# TODOS

## Security / Correctness

- **[P3] `base_box_extents` is not transform-aware; `pocket_to_fit` silently falls back to `(0,0,1000,1000)`**  
  **Priority:** P3  
  `base_box_extents` (geom.rs) walks an in-place-editor chain to the underlying `box` but is
  blind to `Translate`/`Rotate`, and its `pocket_to_fit` / `lower_insertion_channel` callers
  fall back to a conservative `(cx, cy, top_z, depth) = (0, 0, 1000, 1000)` (geom.rs `pocket_geometry`)
  for a non-box / transformed base — a SILENT wrong-placement pocket, the same class of bug the
  transform-aware readers (`datum_core::history`) just closed for `shape_height` /
  `strip_rigid_transforms`. Deferred from that change because it needs distinct
  position-vs-extent placement semantics and a pocket-fixture audit.  
  _Fix: peel `Translate` in `base_box_extents` (and reject a non-Z `Rotate`), and convert the
  silent `(0,0,1000,1000)` fallback to a localized **`E0466`** ("pocket base is not a box-derived
  solid / has been re-framed"), mirroring `E0465`. Audit the pocket fixtures first._  
  _Source: deferred from the transform-aware-readers change (`E0465` follow-up)._

- **[P3] Imported parts have no IR-readable axial height (`shape_height` → `None` → 0.0 in the stack)**  
  **Priority:** P3  
  `datum_core::history::shape_height` returns `None` for an `ImportedSolid` (a B-rep carries no
  symbolic height), so the assembly / insertion / accessibility stack readers treat a bought
  part as 0 mm tall (`unwrap_or(0.0)`) — a pre-existing limitation, not a regression. A backend
  `bounding_extent` measurement already exists (commit bc086fd) and could supply the real Z-extent.  
  _Fix: thread a backend `bounding_extent` measurement into the stack height readers for imported
  parts (architectural — the pure IR readers currently take no backend; needs a measured-height
  path alongside the symbolic one)._  
  _Source: deferred from the transform-aware-readers change._

- **[P3] The assembly / insertion / accessibility stack should use the exact `z_max` + an INDETERMINATE path for an unknowable member height**  
  **Priority:** P3  
  The stack-offset solvers read `datum_core::history::shape_height` (intrinsic height, position-
  independent) and then `unwrap_or(0.0)` a `None` — a latent **false-safe**: a `union`/transformed
  member with connectors would silently contribute 0 mm to the solved stack rather than failing
  loudly. Not reachable by any current example (no example stacks a union/transformed member on a
  connector), but it should be hardened. The new `shape_z_interval` gives the exact on-axis `z_max`
  the stack top actually needs (the intrinsic height under-counts a `+Z`-offset member, since
  `shape_height` deliberately drops a non-identity move).  
  _Fix: switch the stack tops to `shape_z_interval`'s `z_max` where position matters, and route a
  `None`/unknowable member height to the **INDETERMINATE** path (exit 3) instead of `unwrap_or(0.0)`._  
  _Sources: accessibility.rs `member_top_z` (~581), insertion.rs `retraction_offset` (~724),
  assembly.rs `member_height` (~522). Deferred from the `E0465` consolidated fix._

## Architecture

- **[P3] `PocketToFit` / `InsertionBevel` should lower to existing IR, not their own `ShapeKind` variants**  
  **Priority:** P3  
  The Pillar-5 design (`docs/design/pillar5-import-and-insertion-bevel.md` §4.3) specified
  `insertion_bevel` lowering to the existing `ShapeKind::ChamferEdges` node and `pocket_to_fit`
  to existing `BoreHole`/`cut` — "no parallel pipeline; the only genuinely new IR is the
  immutable-leaf `ImportedSolid`." The implementation instead added dedicated `PocketToFit` /
  `InsertionBevel` `ShapeKind` variants (`ir.rs`), which widens every downstream matcher. Not a
  correctness bug (all consumers handle them and tests pass), but a same-IR cleanliness gap.  
  _Fix: collapse the two builders into lowering onto the existing `ChamferEdges` / `BoreHole`
  nodes (computing the setback / pocket size during lowering), removing the two variants._  
  _Source: codex adversarial review at ship time. (`ImportedSolid` is a legitimate new leaf;
  the pattern variants are defensible like `Union`/`Gear` — this item is only the two
  bevel/pocket variants.)_

- **[P4] `prism_solid` shim op is now unused by the channel (kept as a general primitive)**  
  **Priority:** P4  
  `lower_insertion_channel` now builds its cutter with the EXACT swept-silhouette op
  `swept_outline` (HLR projection → outer wire → 2D clearance offset → prism), so a
  cylinder insert carves a ROUND channel and a spool its exact square — ONE projection +
  ONE prism, no boolean loop. `prism_solid` (the general solid-sweep primitive, `union`
  of start/end caps + boundary-face prisms) is no longer called by the channel but is kept
  as a tested general op. No action needed unless a future feature needs the full swept
  VOLUME (not just the silhouette).  
  _Source: M2 insertion-channel exact-silhouette build (autoplan night feature)._

- **[P3] `insertion_channel` v1 limits: box-axis-aligned entry faces + origin-seated insert**  
  **Priority:** P3  
  v1 derives the insertion axis only from an axis-aligned face of a **box** base (6
  orthogonal axes; angled/non-box faces → E0461), and seats the insert by its authored
  origin (+Z axis through origin), not a measured centroid — so an insert not authored
  corner/axis-at-origin is not face-centred. Correct for the committed fixtures; general
  inserts need a centroid/bbox-min backend op and a face-normal measurement for arbitrary
  faces.  
  _Fix: add a `face_normal`/`centroid` backend op; derive the axis from the measured
  entry-face normal and centre the insert on its cross-axis centroid._  
  _Source: M2 insertion-channel build._

## Infrastructure

- **[P2] Release pipeline missing for datum-cli binary**  
  **Priority:** P2  
  `crates/datum-cli` produces a CLI binary but there is no GitHub Actions release
  workflow to build and publish it. Users cannot download a prebuilt binary.  
  _Noticed on: hlvs-apps/cad-dsl-compiler. Detected by /ship._

## Hardening

- **[P3] Span arithmetic uses unchecked usize addition (`shift_span`)**  
  **Priority:** P3  
  `shift_span` in module.rs adds `s.start + base` / `s.end + base` without overflow
  check. Silent wrap on 32-bit targets (WASM) for large module trees.  
  _Fix: use `checked_add` and surface an error._

- **[P3] Each module file is parsed up to 4 times**  
  **Priority:** P3  
  `collect_imports`, `collect_exports`, `collect_aliases`, and `finish` each parse
  every module file independently. Cache the parse result per file.

- **[P3] OCCT shape arena grows unbounded — DoS via fuel limit**  
  **Priority:** P3  
  The fuel limit is 1 M steps; each can allocate an OCCT shape. 1 M shapes ≈ hundreds
  of MB. Add a shape-count cap to prevent runaway memory use on adversarial input.

- **[P3] `bore_hole` bore diameter + `cylinder` dimensions are not positivity-guarded on the backend-independent path**  
  **Priority:** P3  
  `lower_bore_hole` only `finite_param`-checks the bore diameter, and the plain `Cylinder`
  lowering has no positivity guard, so a non-positive `bore` / cylinder height is accepted on
  the `StubBackend` (`datum check`) path — `datum build` still rejects it (the OCCT shim guards
  positivity), so no wrong geometry is ever EXPORTED, but `check` should be the judge and reject
  what `build` will. Mirror the box (`E0422`) / fillet (`E0429`) positivity guards: reject a
  non-positive bore diameter and a non-positive cylinder dimension at lowering with a localized
  E-code so `check` and `build` agree.  
  _Source: codex adversarial review of the transform-aware-readers (`E0465`) change. Pre-existing;
  out of scope for that change (parameter positivity, not transform-awareness)._

## Completed

- **[P2] `bore_hole` cutter height fallback produced silent wrong geometry** — `lower_bore_hole`
  now sizes AND places its through-cutter from `datum_core::history::shape_z_interval` (the exact
  on-bore-axis `+Z` interval), so a non-cylinder/non-box blank, a union, an imported B-rep, an XY
  move off the bore axis, or a rotation off `+Z` is rejected with the new localized **`E0465`**
  instead of the former silent 2 mm shallow pocket; a pure-`+Z` move and a `+Z` rotation are
  followed correctly (the cutter spans `[z0-margin, z1+margin]`). (transform-aware-readers, 0.6.0.1)
- **[P2] Construction-history readers were not `move`/`rotate`-aware** — `shape_height` (deduped
  into `datum_core::history`, used by the assembly/insertion/accessibility stack) and the import
  readers `is_imported_solid` / `imported_solid_format` now peel rigid transforms by the right
  invariance class: a moved/rotated import resolves its `.mate_*` (no misleading `E0450`) and a
  moved STL still trips the `E0463` channel guard; `shape_height` is conservative (exact height for
  on-axis primitives, `None` — never an under-estimating guess — for unions/non-identity moves).
  (transform-aware-readers, 0.6.0.1)
- **[P3] Duplicate `assembly_root` + triplicated `shape_height`** — both deduped into the new
  `crates/datum-core/src/history.rs`; the geom.rs `assembly_root`'s dead Axis-skip block (an
  empty-bodied `if`) was dropped (behavior-identical). (transform-aware-readers, 0.6.0.1)

- **[P1] Path traversal in module import resolution** — `import` is now sandboxed to the
  project root (`crates/datum-core/src/module.rs`): a resolved canonical path that is not a
  descendant of the entry module's parent directory, an absolute path, or a symlink out of
  the tree is rejected with the new localized `E0389`. Sibling/subdir imports still work.
- **[P2] `emit` does not control what gets exported** — each `emit` records the deliverable's
  `ShapeId` (`crates/datum-core/src/eval.rs`); `datum build -o` exports the EMITTED shape via
  `geom::lower_shape_to`, not the design's last unconsumed shape. A trailing shape after the
  `emit` no longer hijacks the export; multiple emits + one `-o` is a usage error (exit 2).
- **[P2] Indeterminate obligation = `ExitCode::SUCCESS`** — `datum verify` / `datum build`
  now exit with a distinct code `3` for any `Indeterminate` obligation result, including the
  no-OCCT path (`crates/datum-cli/src/main.rs`). `0` = measured + passed, `1` = measured
  hard-FAIL / rejected, `2` = usage / I/O, `3` = unmeasured.
