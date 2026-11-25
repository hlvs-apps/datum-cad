# W7 language / CLI fixes (B4–B7) — golden `datum check` snapshot changes

Blockers from the conveyor build (`hardware/cube-conveyor-datum/CONTRACT.md` §9): B4 (a second
`emit` broke every `joint`), B5 (struct names across modules), B6 (struct field reads), B7 (a
per-part print orientation for the exported STLs and the FEM / joint build axis). Decision
**D9**: the golden snapshot is the regression contract.

## Discipline

Every existing snapshot is byte-identical. The fixes only ADD: per-deliverable joint scopes
(`Design::scope_root`, never set by the compiler and not rendered by `Debug` while `None`),
syntax and fields that no existing program uses.

| Group | Existing cases | Byte-identical | Changed | Added |
|---|---|---|---|---|
| `examples` | all | all | 0 | 0 |
| `positive` | all | all | 0 | 1 |
| `negative` | all | all | 0 | 1 |

### Added (new cases, not changes)

- `positive/w7_two_emits_joint` (B4) — the contract's repro: a jointed assembly `c` (its ball
  part modelled at the origin, placed by the joint) plus a second `emit`. Accepted with no
  diagnostic (it was `E0723`); the dump pins the IR.
- `negative/w7__e0723_features_in_two_deliverables` (B4) — the socket's part and the ball's
  part emitted SEPARATELY: no deliverable holds both, `E0723`.

## Outside the snapshot (tests)

- `crates/datum-core/src/joint.rs` unit tests — B4: the repro proves the same analytic verdict
  and solved placements as the single-emit design (the other deliverable emitted after, or
  before and after); a design scoped to an earlier deliverable has it as its root and graph;
  features in two separate deliverables stay `E0723`.
- `crates/datum-cli/tests/cli_joints.rs` — B4 with OCCT: `check` / `verify` / `assembly` /
  `export` exit 0 on the repro; the `verify` proof table is the single-emit design's line for
  line; every part (`plate`, `k`, `cylinder`) is exported.
