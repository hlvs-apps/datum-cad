# TODOS

## Security / Correctness

- **[P1] Path traversal in module import resolution**  
  **Priority:** P1  
  `import` accepts arbitrary paths (absolute, `../../..`-relative, symlinks) with no
  restriction. Any accessible file can be read as a datum module. Fix: enforce that the
  resolved canonical path is a descendant of the project root. Reject absolute imports
  and paths that escape the root.  
  _Noticed on: hlvs-apps/cad-dsl-compiler. Source: adversarial review._

- **[P2] `bore_hole` cutter height fallback produces silent wrong geometry**  
  **Priority:** P2  
  `lower_bore_hole` uses `blank_height.unwrap_or(0.0)` — if the blank is not a plain
  cylinder, the cutter is only 2mm tall regardless of actual blank height. Produces a
  shallow pocket instead of a through-hole with no error or warning.  
  _Fix: walk the IR recursively to find blank height, or reject non-cylinder blanks._  
  _Source: adversarial review._

- **[P2] `emit` does not control what gets exported**  
  **Priority:** P2  
  `emitted` records only name/process/span, not the `ShapeId`. The CLI exports the
  whole `Design` root (last unconsumed shape). Multiple `emit`s or an extra shape after
  `emit` can write the wrong artifact silently.  
  _Source: adversarial review._

- **[P2] Indeterminate obligation = `ExitCode::SUCCESS`**  
  **Priority:** P2  
  When geometry build fails, obligations resolve to `Indeterminate` and the CLI exits 0.
  The no-OCCT path also exits 0. CI can green-light a design whose obligations were
  never actually measured.  
  _Fix: exit 1 (or a distinct exit code) for any `Indeterminate` obligation result._  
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

_Nothing completed yet._
