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

## Review round (adversarial review of the locked retention) — W5c-only snapshot changes

Only the W5c cases above change (every other snapshot stays byte-identical): the builder now
derives different dimensions, and its IR has more nodes (rounded finger roots and slit ends,
the symmetric collar's lower pockets), so their dumps, shape ids and the numbers in their
messages move. The changes are intended:

- Strength: the finger roots are proven as the worse of a fixed finger and one PROPPED by the
  collar, with `K_t` at the rounded root (`stress_concentration`), every mode at the 70 %
  design allowable (`LOCK_ALLOWABLE`), against 1.25 × `hold` AT THE PROOF. The chain joint
  (Ø14 PLA, 23.8 N, 50 N) re-sizes to a 28.67 mm deep, 25.56 mm wide socket: insertion ≤
  38.0 N, locked ≥ 29.8 N, elastic ≥ 0.425 N (`w5c_ball_locked_chain_joint`,
  `stand_in_locked_chain` — still accepted with no diagnostic; `datum assembly` still proves
  the open-chain sequence).
- `j.mover_top` clears the collar up to the neck's physical tilt stop (25.6°), the collar
  rattled and ridden up; the moving body's and a peg's key fins' clearances are lock-proof
  checks.
- The detent holds ≥ 1.5 N (was 0.8 N); locking ≤ 0.6 × `max_insert`; a friction-walk bound;
  the stop ledges' flat ≤ 1.5 line widths on a 45° support; the collar symmetric about its
  band; the printability claim INDETERMINATE (`W0721`) for a socket / collar printed in
  another orientation.
- `w5c_snap_peg`: the peg's fins are close-fitted and its operating set is its fit play —
  the case now warns `W0725` (`up to 5.179° of tilt and ±4.785° of twist`), exit still 0.
- `w5c__e0722_locked_hold_beyond_strength`: the neck limit is now stated at the allowable
  against 1.25 × hold (`677.429N … less than the 2500N`).
- `w5c__e0743_socket_in_a_weaker_material`: `E0743` alone (`the finger roots … break at
  18.389N … less than 1.25 × the required 30N`); the ABS pawls now pass their strain, so the
  former `E0744` is gone.
- `w5c__e0744_collar_printed_too_coarse`: the same `E0744` (band does not fit) + `E0730`,
  new numbers.
- `w5c__w0724_unlocked_collar`: the elastic pull-out is now 0.425 N (was 0.234 N).

## The rounded socket (FEM convergence of a socket link) — W5c-only snapshot changes

The conveyor's socket-link FEM (`joint_tension` at 40 N) never converged (`W0802`): behind each
pawl the notch's floor lay inside the cavity's radius, leaving a sliver of cup tapering to a
KNIFE EDGE, and the socket's base disc met the link's plate in a re-entrant corner. The locked
socket now opens the notch onto the ball above the height where the sliver is a line width
thick, rounds the cup's rim (a line width), fillets the flange's corner with the core (a line
width, under the parked collar) and gives the base disc a FOOT — a concave fillet tangent to
the plate (`2 × shell − running_clearance`, capped so the flange it narrows still holds the
parked collar's bore by a line width: a new lock check). All exact radii (tori), no dimension
the author reads changes (`receiver_width`, `receiver_bottom`, `mover_top`). Only the W5c
cases' IR dumps change (`LockDims` gains `foot`, `fillet`, `rim`; the receiver's IR has the new
nodes); every diagnostic and exit code is byte-identical: `positive/w5c_ball_locked_chain_joint`,
`positive/w5c_snap_peg`, `examples/stand_in_locked_chain`,
`negative/w5c__e0743_socket_in_a_weaker_material`, `negative/w5c__e0744_collar_printed_too_coarse`,
`negative/w5c__w0724_unlocked_collar`.
