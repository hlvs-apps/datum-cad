# W5c (locked snap joints, rigid snap pegs) — golden `datum check` snapshot changes

Wave W5c (conveyor B11): `ball_joint(…, snap_locked, …)` (a soft snap locked by a captive
collar, retained by the hooks' strength) and `peg_joint(d, snap_locked, …)` (a rigid locked
snap peg). Decision **D9**: the golden snapshot is the regression contract.

## Discipline

Every existing snapshot is byte-identical. W5c only ADDS IR — `JointSpec::ext` (rendered in
the IR dump only when non-empty, so every elastic joint reads as before) and the connector
kinds `ConnectorKind::Peg` / `ConnectorKind::Lock` — syntax (`snap_locked`, `peg_joint`,
`j.lock`, `j.peg`, a third `joint` operand) and checks that run only on a locked joint. The
`E0721` style list in the existing message is unchanged (`snap_locked` is documented in
LANGUAGE.md §9.3; listing it would change the `w5__e0721_unknown_style` snapshot).

| Group | Existing cases | Byte-identical | Changed | Added |
|---|---|---|---|---|
| `examples` | all | all | 0 | 1 |
| `positive` | all | all | 0 | 2 |
| `negative` | all | all | 0 | 8 |

### Added (new cases, not changes)

- `examples/stand_in_locked_chain.datum` — the W5c twin of `stand_in_chain`: 8 locked Ø14
  PLA joints (23.8 N) with their collars on a closed ride at <= 50 N per snap; accepted with
  no diagnostic (`datum assembly` proves the open-chain sequence: snap, lock, …, close, lock).

- `positive/w5c_ball_locked_chain_joint` — the conveyor's chain joint: Ø14 PLA,
  `hold` 23.8 N, `max_insert` 50 N, `snap_locked`, joined with its collar
  (`joint(sock, ball, lock)`); accepted with no diagnostic. The dump pins every derived fit
  (`JointDims` and the `LockDims` of the collar, the pawls and the travel).
- `positive/w5c_snap_peg` — a paddle on a link through `peg_joint(14mm, snap_locked, pla,
  10N, 50N)`: accepted, the `Peg` connector holds all six DOF.
- `negative/w5c__e0721_locked_hinge` — `snap_locked` on a hinge (`E0721`).
- `negative/w5c__e0721_peg_not_locked` — a peg with `snap` (`E0721`).
- `negative/w5c__e0722_locked_ball_too_small` — Ø5 mm: the locked opening falls below the
  validated edge contact (`E0722`).
- `negative/w5c__e0722_locked_hold_beyond_strength` — 2000 N: the neck is the limit
  (`E0722`).
- `negative/w5c__e0723_collar_of_another_joint` — the collar of a second builder passed to
  `joint` (`E0723`).
- `negative/w5c__e0743_socket_in_a_weaker_material` — sized for PLA at 30 N, the socket printed
  in ABS: `E0743` (the finger roots break at 26.0 N by strength) + `E0744` (the pawls exceed
  ABS's strain).
- `negative/w5c__e0744_collar_printed_too_coarse` — the collar printed at ±0.35 mm: its band
  no longer fits between the bumps and the ledges (`E0744`) and the locked overhang drops
  below the margin (`E0730`).
- `negative/w5c__w0724_unlocked_collar` — joined WITHOUT its collar: `W0724` (unlocked) and
  `E0732` (the elastic 0.234 N cannot hold 23.8 N).
