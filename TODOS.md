# TODOS

## Security / Correctness

- **[P2] `bore_hole` cutter height fallback produces silent wrong geometry**  
  **Priority:** P2  
  `lower_bore_hole` uses `blank_height.unwrap_or(0.0)` — if the blank is not a plain
  cylinder, the cutter is only 2mm tall regardless of actual blank height. Produces a
  shallow pocket instead of a through-hole with no error or warning.  
  _Fix: walk the IR recursively to find blank height, or reject non-cylinder blanks._  
  _Source: adversarial review._

- **[P3] Duplicate `assembly_root` implementations in geom.rs and assembly.rs**  
  **Priority:** P3  
  Two separate `assembly_root` functions with identical logic — any divergence will place
  parts at wrong coordinates in exports while assembly diagnostics report them as correct.
  _Fix: deduplicate into one canonical function._  
  _Source: adversarial review._

- **[P2] Construction-history readers are not `move`/`rotate`-aware**  
  **Priority:** P2  
  The `Translate`/`Rotate` rigid transforms are opaque to the helpers that descend
  construction history: `blank_height`/`shape_height` (bore_hole + assembly/insertion/
  accessibility stack offsets), `measure_mate_feature` + `is_imported_solid` (`.mate_*` on a
  moved import → `E0450`), and `imported_solid_format` (a moved STL insert bypasses the
  `E0463` channel guard). Today the supported downstream of a transform is a boolean
  (`union`/`cut`) or `emit` (documented in LANGUAGE.md §8.1), so these compositions are
  out-of-scope rather than wrong-in-the-primary-flow — but they should be made transform-aware
  (peel `Translate`, reject `Rotate` where frame-dependent) or rejected with a clear E-code,
  not a misleading error or a stale-frame fallback.  
  _Source: codex cross-model review of the move/rotate change._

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

## Completed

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
