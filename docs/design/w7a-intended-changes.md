# W7a (the stand-in gate + joint-derived FEM loads) — golden `datum check` snapshot changes

Plan: *Final working plan → W7 — Stand-in fixture + the conveyor* (gate bullet; task **T14**;
record **R9** / decision **D11**: the gate runs an 8-link stand-in, not the full conveyor) and
*W4 — FEM* ("joint-derived loads (tension through joint a, fixed at joint b)"). Decision **D9**:
the golden snapshot is the regression contract.

## Discipline

Every existing snapshot is byte-identical. W7a only ADDS syntax (`joint_tension`, a FEM
builtin), two E-codes (`E0813`, `E0814`; `E0803` gains the non-positive tension) and a joint
helper (`joint::seat_top`) that the geometry builder now calls for the snap seat height — the
same expression, so every built socket / clip is bit-identical (the stand-in's dump, which pins
every shape, is unchanged).

| Group | Existing cases | Byte-identical | Changed | Added |
|---|---|---|---|---|
| `examples` | all | all | 0 | 1 |
| `positive` | all | all | 0 | 1 |
| `negative` | all | all | 0 | 3 |

### Added (new cases, not changes)

- `examples/stand_in_gate.datum` — the W7 GATE fixture: the stand-in chain
  (`examples/stand_in_chain.datum`: 8 links on the 215 mm stadium track, sliding idler as the
  tensioner) re-sized by FEM to carry a realistic chain tension — Ø14 mm snap balls, tilt ≤ 10°
  (Ø8.4 mm necks, 20.8 mm-deep sockets), each neck carried 1.6 mm into a deeper bar with a
  1.5 mm fillet, links printed solid, the idler's travel −6..+4 mm (the stand-in: ±4 mm — the
  chain is assembled open and shut by one snap at the slack end, and a Ø14 mm ball's 11.95 mm
  stroke needs more slack than −4 mm gives: `E0762`) — plus ONE load case on ball link `b1`:
  `joint_tension(b1, b1r, b1f, 42N)` with `safety_factor(b1, tension) >= 2`. Accepted; "1
  obligation deferred to post-build".
- `positive/w7a_joint_tension` — one ball link with a `joint_tension` case and its obligation
  (the dump pins the derived region shapes and the force vector).
- `negative/w7a__e0813_joint_tension_on_the_part_not_its_feature` — the part passed where its
  placed feature belongs (`E0813`).
- `negative/w7a__e0814_joint_tension_through_a_snap_opening` — two sockets stacked on their
  opening axis, the upper one pulled out through its hooks (`E0814`).
- `negative/w7a__e0803_joint_tension_non_positive` — a `0N` tension (`E0803`).

## Outside the snapshot (tests)

- `crates/datum-core/tests/w7a_joint_tension.rs` — kernel-free: the case is an ordinary
  `FemLoadCase` named after its joints with the force `T` along centre a → centre b; a socket
  bears on its far wall, a ball on its near side; a rotated joint frame carries its patch; keyed
  and hinge joints; `E0813` / `E0814` / `E0803` / typeck `E0100`; determinism.
- `crates/datum-occt/tests/joint_bearing.rs` — the derived regions against the kernel: non-empty,
  on the pressed side, below the seat rim, over the promised half-cap area.
- `crates/datum-cli/tests/cli_w7_gate.rs` — THE GATE on `examples/stand_in_gate.datum`: `check`
  exit 0; `assembly -o` exit 0 with 8 joints retained UNCONDITIONALLY (snap), the ride closed,
  no loose parts / collisions, the STEP written; `simulate --motion` exit 0 (period span, per-DOF
  table, clearance); `simulate` exit 0 with the link's FEM case PASSING; and the negative twin —
  the user's open cups (the sockets bored open like `chain.py`'s `_cup`) — refused by
  `assembly -o` with `E0735` + `E0736`, exit 1, nothing written. Each step's wall time is printed
  (not asserted, D12).
