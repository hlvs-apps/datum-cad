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
