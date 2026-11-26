# W5 (retained joints) — golden `datum check` snapshot changes

Plan: *Final working plan → W5 — Retained joints* (tasks **T9**, **T10**, **T11**; decisions
D13, D14; Outside Voice OV3, OV4; Section 1 finding A6). Decision **D9**: the golden snapshot
is the regression contract.

## Discipline

Every existing snapshot is byte-identical. W5 only ADDS IR (`Design::joints`, rendered only
when non-empty; `ConnectorKind::Ball` / `Hinge`), syntax (`ball_joint`, `hinge_joint`,
`joint`, the `Joint` type) and a check-phase pass that runs only when a design has joints.

| Group | Existing cases | Byte-identical | Changed | Added |
|---|---|---|---|---|
| `examples` | all | all | 0 | 0 |
| `positive` | all | all | 0 | 3 |
| `negative` | all | all | 0 | 12 |

### Added (new cases, not changes)

- `positive/w5_ball_snap_chain_link` — the user's hanging-ball chain link (a vertical neck,
  the ball hanging into the socket) joined by a retained `snap` ball joint (sized for `pla`);
  accepted with the `W0722` warning only (the hanging joint relies on the default 0.5 N
  hold, not derived from a load); the dump pins every derived fit (`JointDims`: cavity, opening, finger count /
  thickness / length, neck, attachment planes) and the sizing settings.
- `positive/w5_ball_keyed_conditional` — the same link with a `keyed` joint: accepted with the
  `W0720` conditional-retention warning naming the escape pose (twist 90° about the neck) and
  where retention is lost.
- `positive/w5_hinge_keyed_and_snap` — a keyed hinge and a snap hinge chained over three
  parts (`W0720` for the keyed one; `W0722` for the snap one — its pull-out axis is
  vertical and it relies on the default hold).
- `negative/w5__*` (12) — `E0720` (tilt out of range; a material on a keyed joint), `E0721`
  (unknown style), `E0722` (ball too small for the process; tilt too large — names the
  largest feasible tilt), `E0723` (joining the fused part instead of the placed feature),
  `E0724` (`j.pin` on a ball joint), `E0725` (no FDM process), `E0726` (snap fingers without
  a material; + `W0722`), `E0728` (+ `E0730`: fingers sized strain-limited — a 500 N hand-insertion limit — and the
  socket printed with ±0.35 mm), `E0731` (keyed ball with
  a full twist), `E0733` (+ `E0730`, the receiver printed with ±0.45 mm binds).
