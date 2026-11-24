# W2 (process settings + materials) — golden `datum check` snapshot changes

Plan: *Final working plan → W2 — Process settings + materials* (decisions **D8**
settings on the process, **OV4** recoverable snap strain, **D9** golden-snapshot
regression contract; task **T5**).

## Discipline

The golden test (`crates/datum-cli/tests/golden_check.rs`) dumps the full IR `Design` of
every case that evaluates. W2 adds `Design::manufacturing`; to keep every existing
snapshot byte-identical, `Design`'s `Debug` (hand-written, exhaustive over the fields)
renders `manufacturing` **only** when the design uses the W2 syntax — a settings block
or a material (`Manufacturing::uses_settings_or_materials`). The value dump likewise
prints each part's resolved manufacturing (`Design::part_manufacturing`) only for such
designs. A design that only writes `process fdm;` / `part.process = cnc_mill;` still
records them (the resolution needs them) but dumps exactly as before.

## Result

| Group | Existing cases | Byte-identical after W2 | Changed | Added |
|---|---|---|---|---|
| `examples` | 61 | 61 | 0 | 0 |
| `positive` | 4 | 3 | 1 (W1-review fix, below) | 1 |
| `negative` | 162 | 162 | 0 | 15 |

No existing snapshot changed because of the W2 feature. No example uses the new syntax.

### Changed

1. `positive/units_derived_dimensions` — **not a W2 behaviour change**: the W1 review
   found that `kt` (`N·mm/rad`), `moment` (`Torque`) and `arm` reached only
   `require`/`ensure`, whose IR keeps the outcome and not the operand values, so no
   snapshot pinned them. The fixture now also routes them into the box dimensions
   (`x` +7.639…mm, `y` +4mm, `z` +2mm). Recorded in `units-v2-intended-changes.md`.

### Added (new cases, not changes)

- `positive/process_settings_materials` — a declared `process fdm { … }` block,
  per-part `fdm { … }` overrides, materials on a leaf and on an assembly (inherited by
  its members, a member's own material winning), a machined aluminium member, and the
  reads `fdm.<setting>` / `petg.<property>` routed into box dimensions. Its dump carries
  the `manufacturing` record and every part's resolved settings + material.
- `negative/w2__*` — one case per new code path: `E0700` (unknown setting; settings on a
  process that has none), `E0701` (wrong type), `E0702` (infill 2.0, perimeters 0,
  negative clearance), `E0703` (repeated setting), `E0704` (settings block not first),
  `E0705` (unknown material), `E0706` (unknown property; a metal's snap strain),
  `E0707` (one part, two processes), `E0708` (metal on an `fdm` part), `E0709` (reading
  an unset material).
- `negative/typeck__a_struct_named_like_a_built_in_type_is_e0120` — the W1-review
  `E0120` (a `struct` named like a built-in type).

## Behaviour notes no golden case covers

- `==` now uses a relative tolerance band (W1 review, `units::quantity_approx_eq`); no
  example or fixture changed.
- PETG joins the material table between PLA and aluminium (lightest-first). For every
  `datum optimize --material <grams>` budget the chosen material is unchanged: ABS is both
  the lightest and the cheapest, so it wins whenever anything fits, exactly as before.
  **Correction (W2 review):** the API-only `MaterialConstraint::MinDensityGCm3` stub
  strength proxy (not reachable from the CLI) DOES change — a minimum density in
  `(1.24, 1.27]` g/cm³ now admits PETG (1.27), which wins on mass and cost where before
  only aluminium/steel qualified. Pinned by
  `optimize::tests::material_selection_min_density_between_pla_and_petg_picks_petg`.
- Material idents (`pla`, `petg`, `abs`, `aluminium_6061`, `mild_steel`) are now names in
  every scope (a local binding shadows them, like the process idents); no example used
  them as names.
