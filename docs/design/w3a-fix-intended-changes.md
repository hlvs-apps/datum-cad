# W3a review fix pass — intended changes

Fixes for the independent review of W3a (+ the W2 fix pass), range `19558d9..770051a`.
Regression tests: `crates/datum-core/tests/w3a_review_fixes.rs` (one or more per finding).

## Golden `datum check` snapshots

**All byte-identical** — `examples` 61/61, `positive` 7/7, `negative` 208/208. No fix
changed a diagnostic that a snapshot pins.

## Intended behaviour changes (reviewed, not in any snapshot)

| # | Finding | Change |
|---|---|---|
| 1 | list copies outside fuel (sandbox) | Reading a bound list copies it and spends one step per cell (all nesting levels) before the copy; `xs[i]`, `xs[i][j]`, `len(xs)` on a bound list read in place. `[xs for x in xs]` over 8000 elements is now `E0300` in ms (was ~3.6 GB). A comprehension never materializes its range. |
| 2 | quadratic resolver | none (performance only). |
| 3 | E0707 last-writer-by-name | E0707 when two BINDINGS (a `let` / parameter / loop-variable instance, not a name) write different values to one part's `.process`(+settings) / `.material`; one binding may re-assign only while no other binding has written that field. New E0707 cases: `a=petg; b=petg; b=pla`; two calls of one helper writing different values (message: "through another binding also named `p`"). |
| 4 | false E0707 on sub-assemblies | A part reached through several assemblies is judged by what it RESOLVES to; a sub-assembly whose parts assign their own is no longer E0707. A process assignment drops the settings layers of any other (outer) process. The E0707 names the assembly whose own assignment differs (else the outermost one), and a clash shared by a sub-assembly's parts is reported once. |
| 5 | union members inherited nothing | A `union(...)` passes on what it assigns or inherits (its members are the parts, as `leaf_members` counts them); a bare preview union still passes nothing. The W2 unit test asserting a union's own material reaches nobody now asserts it reaches its members. A union giving an assembly's part another material is E0707. |
| 6 | eager E0702 | The `layer_height <= line_width` rule runs eagerly only on the declared block and on a literal writing both fields; otherwise on each part's resolved settings after `main`. Post-main message: "this part's resolved FDM settings (the declared block, its assemblies' and its own) are unprintable: …" (was "(its own and its assemblies')"). |
| 7 | point-path IR within fuel | `point_path` / `closed_point_path` spend `1 + points + per-point ups` (was `1 + points/16`). |
