# W6 (kinematics: `ride` + `datum simulate --motion`) — golden `datum check` snapshot changes

Plan: *Final working plan → W6 — Kinematics* (task **T12**; Outside Voice **OV5** closure +
tensioner, **OV6** full circulation / proven period; Section 1 **A5**: the ride is a connector
solved in the assembly walk, `route.rs` only computes). Decision **D9**: the golden snapshot is
the regression contract.

## Discipline

Every existing snapshot is byte-identical. W6b only ADDS IR (`Design::rides`, rendered only when
non-empty; `ConnectorKind::Ride`), syntax (`ride`, `tensioner`, the `Tensioner` type) and a
check-phase pass that runs only when a design has rides. The assembly walk is unchanged for a
ride-free design (the ride-aware branch is taken only for ride links; placements are composed
exactly as before), and the joint kernel proofs only re-pose a joint that is ARTICULATED (a ride
link pair) — every existing joint coincides at neutral and is left untouched.

| Group | Existing cases | Byte-identical | Changed | Added |
|---|---|---|---|---|
| `examples` | all | all | 0 | 1 |
| `positive` | all | all | 0 | 0 |
| `negative` | all | all | 0 | 6 |

### Added (new cases, not changes)

- `examples/stand_in_chain.datum` — the W7 gate candidate: 8 links (4 cup links with a snap
  socket at each end, 4 ball links with a ball at each end; retained snap ball joints Ø10 mm,
  PLA, pitch 26 mm, tilt ≤ 15°, twist ±80°, hold 0.5 N, ≤ 80 N per snap — 62.8 N; the chain is snapped together open and
  closed by one snap at the tensioner's slack end, travel −6..4 mm: 12.3 mm of slack ≥ the 9.4 mm
  closing stroke) riding a 215 mm stadium track (straights
  29 mm, ends R 25 mm), the right-hand end + its idler post sliding ±4 mm as the tensioner.
  Accepted with no diagnostics; the dump pins every link placement (on the path, joint centres
  coincident), the solved tensioner travel (the idler's placement) and the `RideSpec` (its
  `assembly: LayIn` — the default way the open chain gets into the track; every ride snapshot
  carries that field).
- `negative/w6__e0750_open_path` — a ride on an open `point_path` (`E0750`).
- `negative/w6__e0750_two_links` — a ride of two links (`E0750`).
- `negative/w6__e0752_missing_joint` — one neighbour pair not joined (`E0752`).
- `negative/w6__e0753_pitch_mismatch` — one ball link a millimetre longer (`E0753`).
- `negative/w6__e0755_chain_too_long` — the track 27 mm shorter than the chain can take up
  (`E0755`, with the best residual and "too LONG").
- `negative/w6__e0756_twist_out_of_range` — a ±40° twist range on the stand-in's ~63° ends
  (`E0756`).
- `negative/w6__e0762_no_slack_to_close` — only 4 mm of travel toward the slack end: ~8 mm of
  slack < the 9.4 mm closing stroke (`E0762`).

## Outside the snapshot (tests)

- `crates/datum-core/tests/ride_connector.rs` — kernel-free: placement on the path, coincident
  joint centres, upright links, the idler moved by the solved travel, E0750–E0756, the
  joint-range sweep finding a tilt only reached mid-circulation (`check` passes), determinism.
- `crates/datum-cli/tests/cli_ride.rs` — with OCCT: `check` / `assembly` / `simulate --motion`
  green on the stand-in (deterministic report), `E0755` at check, `E0757` (a bump the build phase
  straddles) and `E0759` (paddles that hit a post only at some phase) from `simulate --motion`.
- `crates/datum-core/src/route.rs` unit tests — the joint-range measures against closed forms.
