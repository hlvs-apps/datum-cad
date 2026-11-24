# Units v2 (W1) — reviewed intended changes to the golden `datum check` snapshot

Plan: *Final working plan → W1 — General unit algebra* (decisions **D6** general unit
algebra, **D9** golden-snapshot regression contract; task **T4**).

The regression contract is `crates/datum-cli/tests/golden_check.rs`: `datum check`
exit code + stdout + stderr (byte-exact) for every example, every negative
units/typeck fixture and the positive value fixtures, **plus the evaluated values**
of every case that evaluates (each emit's parameter values, the full IR `Design`,
the kernel-free assembly solve — exact `f64` round-trip), added on the pre-W1
semantics in commit `1b79027` before any W1 code landed.

## Result

| Group | Cases | Byte-identical after W1 | Changed |
|---|---|---|---|
| `examples` | 61 | 61 (incl. every evaluated value) | 0 |
| `positive` (value fixtures) | 3 (+1 added by W1) | 3 (incl. every evaluated value) | 0 |
| `negative` | 162 | 159 | 3 (listed below) |

No evaluated value changed anywhere. Every change is a diagnostic in a case that
was already rejected and stays rejected (exit 1).

**Added (not a change):** `positive/units_derived_dimensions` — a new value fixture
that pins the W1 semantics for later waves: `N`/`kN`/`MPa`/`GPa` literals, `Area`,
`Stress` (`N/mm²`), `Torque`, `Stiffness`, a ratio and an anonymous `N·mm/rad`, each
flowing back into a `Length` that builds the box (so the numbers are in the dump).
*Correction (W1 review, fixed in W2):* as first committed, `kt` (`N·mm/rad`),
`moment` (`Torque`) and `arm` reached only `require`/`ensure`, whose IR record keeps
the outcome and source text but not the operand values — so no snapshot pinned a value
of those dimensions. The fixture now routes all three into the box dimensions too; its
snapshot changed accordingly (box `x` +7.639…mm, `y` +4mm, `z` +2mm), nothing else.

## The list

### 1. `negative/units__length_times_length_has_no_dimension`

Source: `let x = 2.0mm * 3.0mm; return box(x, x, x);`

- **Before:** 1 error — `` [E0100] incompatible dimensions for `*`: `Length` and
  `Length` `` at `2.0mm * 3.0mm`.
- **After:** 3 errors — `` [E0100] argument N of `box` expects `Length`, found
  `Area` `` at each of the three `box` arguments. Exit stays 1.
- **Why:** the known intended change of D6: `Length * Length` is now an `Area`, so
  the product is legal and the error moves to where an `Area` is used as a
  `Length`. The mirrored unit test `units::tests::length_times_length_has_no_dimension`
  is the ONE existing test whose body changed: it is renamed
  `length_times_length_is_an_area` and asserts `Area`, 6 mm². The fixture keeps its
  file name (so the snapshot name is stable); its header comment names the new test
  (same line count, outside the rendered excerpt).

### 2. `negative/typeck__trig_builtins_reject_wrong_dimensions_and_arity__4`

Source: `let x = sqrt(4.0mm);`

- **Before:** `` [E0100] argument 1 of `sqrt` expects `Dimensionless`, found `Length` ``.
- **After:** `` [E0100] argument 1 of `sqrt` expects `Dimensionless` or a dimension
  with a square root (e.g. `Area`), found `Length` ``. Same code, same span, exit 1.
- **Why:** `sqrt` is now dimension-polymorphic (it halves even exponents:
  `sqrt(Area) -> Length`, `sqrt(mm⁴) -> Area`, `sqrt(Count) -> Dimensionless`).
  `sqrt(Length)` is still rejected (no `mm^½` in datum), but the old wording would
  claim only `Dimensionless` is accepted — false, and it would steer the
  generate → check → repair loop away from the valid `sqrt(area)` fix.

### 3. `negative/units__trig_signature_errors_and_non_math_names__2`

Source: `let r = sqrt(4mm);` — the same message change as entry 2, same reason.

## Preserved rules (pinned by the unchanged snapshots and the unchanged tests)

- `2.0mm + 20deg` and every other cross-dimension `+`, `-`, comparison: E0100.
- `Count` preserves the other operand's dimension; `Count * Count`, `ratio * ratio`
  and `scalar / scalar` stay `Count`.
- `mm / mm` is `Dimensionless`, distinct from (but assignable to) `Count`.
- **Count coercion kept (decision):** `let n: Count = 4.0mm / 2.0mm;` and
  `for i in 0..(4mm / 2mm)` stay ACCEPTED (pinned by
  `positive/count_ratio_arithmetic`). Rejecting them would break accepted programs
  for no safety gain: the ratio is still unit-less and the `for` bound is still
  checked to be a whole, non-negative number at eval (E0394).
- Overflow → E0301/E0305 and division by zero → E0305, never `inf`/`NaN`.
- Every existing runtime value: `Debug` of a `Dimension` still prints `Length`,
  `Angle`, `Count`, `Dimensionless`, and the canonical magnitudes (mm, rad) are
  bit-identical (`deg` keeps its exact `value * π / 180` rounding).

## Behaviour changes no golden case covers (newly ACCEPTED programs)

These were errors before W1 and are the point of D6; they are covered by the new
table-driven tests (`crates/datum-core/tests/units_algebra.rs`, `units.rs`,
`lexer.rs`):

- dimensioned `*` / `/` dimensioned now yields a derived dimension
  (`mm * mm` Area, `50N / (10mm * 10mm)` = `0.5MPa`, `20N * 10mm` Torque,
  `Force / Length` Stiffness, `mm * deg` → `mm·rad`, `Length / Angle` → `mm/rad`);
- `Count / X` yields the inverse dimension (`1 / 4mm` → `1/mm`) — previously
  "no representable dimension";
- the literal suffixes `N`, `kN`, `MPa`, `GPa` (a source like `20N` used to lex as
  `20` followed by the identifier `N`, a parse error);
- the type names `Area`, `Volume`, `Mass`, `Time`, `Force`, `Stress`, `Torque`,
  `Stiffness`, `Density` (a user `struct` of a built-in type's name is now rejected
  with `E0120` — see *Review corrections* below; no example declares one);
- the only remaining `*` / `/` dimension error is an exponent beyond ±64
  (`` dimension out of range for `*` … ``, E0100 / E0305).

## Review corrections (W1 independent review, fixed during W2)

- **E0362 on derived-default params of every named dimension** — the declared-type
  fallback for an override's reference dimension knew only `Length`/`Angle`/`Count`, so
  a `Force`/`Stress`/`Dimensionless`/… parameter with a DERIVED default accepted a
  wrong-dimension `--set`/`optimize` override silently. It now reads
  `Dimension::from_type_name` (regression test in `eval.rs`).
- **E0120** — a `struct` named like a built-in type is rejected instead of being
  silently unreachable.
- **Value pinning** — see the correction note on `positive/units_derived_dimensions`.
- **`trim_float`** — rendered whole numbers via `v as i64` (saturating at
  `i64::MAX` for `1e11N * 1e11mm`); the integer form is now used only below 2^53.
- **`==` tolerance** — was an absolute `1e-6` canonical units in the evaluator, so
  every density (`t/mm³`, ~1e-9) compared equal. `==` (and the static signature
  checks) now share `units::quantity_approx_eq`: relative `1e-6 · max(|a|, |b|, floor)`
  with the familiar `1e-6` absolute floor for human-scale units (mass-free and
  force-based ones) and no floor for a bare mass factor (`Mass`, `Density`). No golden
  value or diagnostic changed.
