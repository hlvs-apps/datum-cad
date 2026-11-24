# W3a (modeling vocabulary, front-end) + W2 review — golden `datum check` snapshot changes

Plan: *Final working plan → W3 — Modeling vocabulary* (task **T6**; Section 2 finding
**Q3**: every degenerate input is a localized E-code), plus the eight W2-review findings
fixed on the same lane (decision **D9**: the golden snapshot is the regression contract).

## Discipline

Every existing `examples/` snapshot is byte-identical. The W3a vocabulary only ADDS IR
(`ShapeKind::Sphere`, `ShapeKind::RevolveProfile`, `ir::Path::Points` / `PointPathUp`) and
syntax (`Expr::ListComp`); no existing struct gained a field that every dump renders.
The changed existing snapshots below all come from the W2-review fixes and were reviewed
case by case.

## Result

| Group | Existing cases | Byte-identical | Changed | Added |
|---|---|---|---|---|
| `examples` | 61 | 61 | 0 | 0 |
| `positive` | 5 | 4 | 1 (W2 review) | 2 |
| `negative` | 177 | 174 | 3 (W2 review) | 31 |

### Changed (all W2-review fixes, no W3a behaviour change)

1. `positive/process_settings_materials` — (a) the manufacturing dump gains
   `assemblies: { ShapeId(2), ShapeId(5) }`, the set of `assembly(...)` compounds that now
   alone pass assignments on (review 1; a `union` passes nothing); (b) every `Material` dump
   gains `elongation_at_break_z` (review 5: PLA 0.0341 [derived], PETG 0.013, ABS 0.024,
   metals isotropic) and the PETG source strings carry `[unverified: datasheet link 404]`.
   Every resolved process / setting / material value is unchanged.
2. `negative/w2__one_part_two_processes_is_e0707` — message text only: `` this part's
   process is `the build default` here `` → `` this part's process is the build default
   `fdm` here `` (review 3 names the default it compares against).
3. `negative/w2__negative_clearance_is_e0702` — the rule text `must be >= 0mm` →
   `must be in [0mm, 5mm]` (review 7 added the upper bound).
4. `negative/w2__unknown_material_property_is_e0706` — the `expected one of …` list gains
   `elongation_at_break_z` (review 5).

### Added (new cases, not changes)

- `positive/w3a_modeling_vocabulary` — `sphere(12mm)`; `revolve(polygon_profile(ring),
  270deg)`; a torus `revolve(circle_profile(8mm), 360deg, 20mm)`; a closed elliptical track
  `sweep(rounded_rect_profile(…), closed_point_path([… for i in 0..12], (0, 0, 1)))`; an open
  climb with one `up` per point (both lists built by comprehensions); and a box whose
  dimensions route `hypot`/`max`/`asin`/`min`/`acos` over a comprehension-built list, so the
  value dump pins every number (x = √20 + 6 mm, y = 4.5 mm, z = 6 mm).
- `positive/w2_review_default_process_alias` — `process fdm; let b = a; b.process = fdm;
  emit a;` is accepted (review 3: it was a false E0707).
- `negative/w3a__*` (23) — `E0492` sphere Ø0; `E0428` profile revolve angle 0; `E0494` × 7
  (one point, a loop repeating its first point, a collinear loop, a zero `up`, an `up` count
  mismatch, `up`s 180° apart, 10001 points from a comprehension); `E0497` a 10⁶-element
  comprehension; `E0300` nested comprehensions outrunning the fuel; `E0485` `asin(1.5)`;
  `E0111` / `E0112` / `E0114` comprehension iterable / element shapes; `E0100` for
  `sphere(10deg)`, `revolve(profile, 10mm)`, a 4-argument profile revolve, a dimensioned
  `up`, a leaked comprehension variable, `hypot(3mm, 4deg)`, `max(solid, 2mm)`,
  `asin(0.5mm)`.
- `negative/w2__*` (8, W2 review) — a part in two assemblies made differently (`E0707`), a
  preview `union` that used to hide an assembly's metal (`E0708`), two names writing
  different settings / materials (`E0707` × 2), `1000000 == 1000001` false (`E0402`), a
  struct named `sla` (`E0120`), a 6 mm clearance and a layer thicker than the line
  (`E0702` × 2).

## Not covered by `datum check` (kernel-only — see the OCCT tests)

`E0493` (a profile crossing its revolve axis), `E0495` (a point path along `up`), `E0496`
(a fold / self-intersection / cusp) and the kernel `E0443` fallbacks are decided by the
kernel at build/verify/export, so `datum check` cannot snapshot them. They are pinned —
with their source spans — by `crates/datum-occt/tests/w3a_language.rs` (real OCCT, every
volume against a closed form) and the message→code mapping by `datum_core::modeling`'s unit
tests.
