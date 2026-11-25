# W5d (tongue snaps) — golden `datum check` snapshot changes

Wave W5d (conveyor B12): `tongue_joint(t, plate, snap_locked [, material [, hold [,
max_insert]]])` — a compact, rigid attachment of a flat-printed part (a paddle) to a plate (a
chain link), locked by its own geometry (LANGUAGE.md §9.3). Decision **D9**: the golden snapshot
is the regression contract.

## Discipline

Every existing snapshot is byte-identical. W5d only ADDS: the joint kind `JointKind::Tongue`,
`JointExt::tongue` (rendered only when present — every W5c `JointExt` dump reads as before),
the builder, its fields (`tongue`, `seat`, `slot`, `receiver_length`) and the checks that run
only on a tongue joint. It reuses the `Peg` connector (every DOF removed) and the existing joint
codes (`E0721`, `E0722`, `E0724`, `E0728`–`E0730`, `E0733`, `E0739`, `E0743`, `E0744`,
`W0721`, `W0725`, `E0813`).

| Group | Existing cases | Byte-identical | Changed | Added |
|---|---|---|---|---|
| `examples` | all | all | 0 | 0 |
| `positive` | all | all | 0 | 1 |
| `negative` | all | all | 0 | 4 |

### Added (new cases, not changes)

- `positive/w5d_tongue_paddle` — the B12 paddle on a 5 mm link base: `tongue_joint(5mm, 5mm,
  snap_locked, pla, 26N, 50N)`, the slot cut first, the paddle printed flat; accepted with the
  honest `W0725` (fit play ≤ 2.0° tilt, ±6.04° twist, 1.05 mm axial). The dump pins every derived
  fit (`JointDims` and the `TongueDims` of the seat, the arms, the hooks, the tongue).
- `negative/w5d__e0721_tongue_not_locked` — `snap` instead of `snap_locked` (`E0721`).
- `negative/w5d__e0722_tongue_too_thin` — a 1.5 mm tongue cannot take both hooks (`E0722`).
- `negative/w5d__e0724_tongue_has_no_lock` — `j.lock` on a tongue (`E0724`).
- `negative/w5d__e0743_tongue_seat_in_abs` — sized for PLA, the seat printed in ABS: the arms
  exceed ABS's strain (`E0728`) and break at 16.9 N < 1.25 × 26 N (`E0743`), with the `W0725`
  note.
