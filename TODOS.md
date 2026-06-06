# TODOS

## Security / Correctness

- **[P3] Duplicate `assembly_root` implementations in geom.rs and assembly.rs**  
  **Priority:** P3  
  Two separate `assembly_root` functions with identical logic — any divergence will place
  parts at wrong coordinates in exports while assembly diagnostics report them as correct.
  _Fix: deduplicate into one canonical function._  
  _Source: adversarial review._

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

- **[P1] Path traversal in module import resolution** — DONE (M13, E0550).  
  The module loader now rejects an absolute `import` path or a `../../…` escape above
  the entry module's directory (canonical descendant check against the project root),
  with a localized E0550, before any I/O. Legitimate one-`..` sibling / subdir imports
  still load. See `module.rs` (`project_root` / `Loader::import_within_root`).

- **[P2] `bore_hole` cutter height fallback produces silent wrong geometry** — DONE
  (M13, E0540).  
  `lower_bore_hole` now falls back to the blank's symbolic bounding-box Z-extent
  (`shape_aabb`) when `blank_height` is `None` (revolve / loft / union blanks), and
  emits a localized E0540 only when even that is unavailable — never a silent ~2mm
  pocket.

- **[P2] `emit` does not control what gets exported** — DONE (M13).  
  `EmittedDeliverable` now carries `shape: Option<ShapeId>` (M10), and `build -o`
  exports the FIRST emit's shape via `geom::lower_root`, falling back to `assembly_root`
  only when no emit shape is recorded. The `-o` extension is also validated up-front
  (E0560: must be `.stl` / `.step` / `.stp`).

- **[P2] Indeterminate obligation = `ExitCode::SUCCESS`** — DONE (M13).  
  Default stays exit 0 (a soft fail — the export succeeded); the new `build`/`verify`
  `--strict` flag escalates any INDETERMINATE obligation to exit 2, a distinct code from
  a hard FAIL's exit 1, so CI can gate on unmeasured obligations.
