# W4b (FEM integration, language half) — golden `datum check` snapshot changes

Plan: *Final working plan → W4 — FEM* (task **T8**: load cases, `safety_factor` /
`max_deflection` obligations, `datum simulate`, `--fem`; records R3 / D5, R8 / D10, R10 /
D12; findings A2 / A8 / Q4), plus the W3a-reported front-end gap `concat` (decision **D9**:
the golden snapshot is the regression contract).

## Discipline

Every existing snapshot is byte-identical. The FEM syntax only ADDS IR
(`Design::fem_cases`, rendered by `Design`'s `Debug` only when non-empty — exactly like the
W2 `manufacturing` record — and the `Metric::SafetyFactor` / `Metric::MaxDeflection`
variants, which no existing obligation uses), new builtins (`fixture`, `force`,
`load_case`, `safety_factor`, `max_deflection`, `concat`) and three annotatable types
(`Fixture`, `ForceLoad`, `LoadCase`). No existing message, value or exit code changed.

## Result

| Group | Existing cases | Byte-identical | Changed | Added |
|---|---|---|---|---|
| `examples` | 61 | 61 | 0 | 0 |
| `positive` | 7 | 7 | 0 | 2 |
| `negative` | 208 | 208 | 0 | 18 |

### Added (new cases, not changes)

- `positive/w4b_fem_load_cases` — a PETG cantilever (`process fdm { infill: 0.4,
  perimeters: 3 }`) with two load cases: `bend` (`fixture(root)`, `force(tip, (0N, 0N,
  -50N))`, automatic mesh) and an annotated `side: LoadCase` with two forces on one region
  (`0.02kN` → 20 N; the repeated region name becomes `tip-2`) and a `1.5mm` mesh size; three
  obligations (`safety_factor(body, bend) >= 2.0`, `max_deflection(body, bend) <= 1.5mm`,
  the flipped `2.5 <= safety_factor(body, side)` canonicalized to `>=`). The dump pins the
  cases (names, part, region shapes, force vectors in N, mesh size, spans) and the
  normalized predicates (`SafetyFactor(FemCaseId(0))`, `a == b == part`).
- `positive/w4b_concat` — `concat(a, [3mm], [i * 1mm for i in 4..6], [30mm])`; the box
  extents pin the joined values (5 mm, 6 mm, 31 mm).
- `negative/w4b__*` (14) — `E0800` a load case on an `assembly(...)`; `E0801` an empty
  fixture list; `E0802` a zero force; `E0803` a `-1mm` mesh size; `E0804` a loaded part with no
  material (the fix `part.material = petg;`); `E0805` × 2 (an obligation on another part than
  the case's, a metric inside arithmetic); `E0313` `safety_factor` bound to a `let`; `E0100` × 2
  (a force vector in mm, a safety-factor threshold with a unit); `concat`: `E0118` × 2 (a
  non-list argument, one argument), `E0114` (`[Length]` + `[Angle]`), `E0497` (120000
  elements).

### W4b review (false-PASS fixes) — added / changed W4b cases only

- `negative/w4b__e0805_max_deflection_bounded_from_below` (`>= 4.1mm`) and
  `negative/w4b__e0805_safety_factor_compared_with_equality` (`== 2.5`): only
  `safety_factor >=` / `max_deflection <=` are provable (finding 1).
- `negative/w4b__e0802_forces_cancelling_on_one_region` (±500 N on `tip`, finding 2).
- `negative/w4b__e0812_load_case_part_without_process` (no process: never a silent
  "100 % solid", finding 3).
- `negative/w4b__e0801_*`, `w4b__e0802_load_case_with_a_zero_force`, `w4b__e0803_*` gained
  `process fdm;` so each still reports exactly its own code (only spans moved).

## Not in the golden (needs the tools)

The FEM runs themselves (`datum simulate`, `--fem`, `E0806`–`E0810`, `W0800`–`W0805`) are
`crates/datum-cli/tests/cli_simulate.rs` (real gmsh + CalculiX; D10: fail, never skip) and
`crates/datum-core/tests/w4b_fem_language.rs` (the discharge lattice against a scripted
backend).
