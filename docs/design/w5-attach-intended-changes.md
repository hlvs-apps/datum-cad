# W5 attachment / soundness re-review fixes — intended golden and probe changes

Branch `conv/joint-attach` (re-review of the retained-joint proofs: attachment, insertion
verdict on the joint line, unjoined features, insertion-force sizing margin, free motion).
Decision **D9**: the golden snapshot is the regression contract — every existing snapshot is
byte-identical except the ones listed here, each an intended consequence of a fix.

| Group | Changed | Why |
|---|---|---|
| `examples` | 0 | — |
| `positive` | 2 | insertion-force sizing margin (dims only) |
| `negative` | 1 | insertion-force sizing margin (dims only) |

## Changed snapshots (`datum check`, `JointDims` / derived placements only)

The snap finger sizing now keeps worst-case insertion ≤ `SIZING_INSERT_MARGIN` (0.8) ×
`max_insert` (it used to size right up to the limit: a Ø10 mm PLA ball at 49.4 N of 50 N), and
may use fingers up to 6 × d + 10 mm long and 6 shells thick to reach it (was 4 × d + 10 mm, 4
shells). No diagnostic text changed in these snapshots — only the derived fit dimensions and
the placements that read them (`j.receiver_bottom`, `j.mover_top`, `j.receiver_width`):

- `positive/w5_ball_snap_chain_link` — Ø10 mm PLA snap ball: fingers 3.2 → 4.49 mm thick,
  37.3 → 54.8 mm long; `receiver_bottom` 36.09 → 53.57 mm, `receiver_width` 19.6 → 22.18 mm,
  `mover_top` 8.07 → 8.51 mm (worst-case insertion 49.4 N → 39.9 N).
- `positive/w5_hinge_keyed_and_snap` — the Ø10 mm × 12 mm PLA snap hinge's jaws (and the
  ~1e-14 float noise of a placement that reads its `receiver_bottom`).
- `negative/w5__e0726_snap_without_material` — the same Ø10 mm PLA ball as the chain link (the
  E0726 diagnostic itself is unchanged).

## Unchanged on purpose

- `negative/w5__e0722_tilt_too_large` (`ball_joint(10mm, 80deg, 30deg, snap)`, no material)
  stays byte-identical: the snap ball's neck / tilt check now runs BEFORE the finger sizing, so
  the clearer tilt message still wins over the (now also failing) unnamed-material sizing.

## Kernel / CLI behaviour (no golden snapshots — covered by tests)

- New kernel proof line `attached` (`E0740` a jointed part in several pieces, `E0741` a
  hairline interface) in the `datum assembly` / `verify` proof table and the gate.
- The `intact` line reports the lost volumes against the absolute allowance (a quarter of one
  extrusion voxel) instead of the relative one.
- The joint line / table carry the insertion verdict (`assembly` line; `E0737` → FAIL).
- `W0723` (unjoined builder feature): new message; INDETERMINATE for the exit code and the
  pre-write gate (exit 3, nothing written unless `--allow-indeterminate`).
- Snap joints sized with NO named material now use the stiffest filament for the insertion
  bound (they used the softest, so a PLA print of such a joint failed `E0729` at check); with
  the default `hold` / `max_insert` such a joint is `E0722` — name the material.
- `free bodies`: one certification per pending piece (best-first, branch and bound) and the
  mover's material above the receiver feature's analytic clear height checked against the
  receiver's rest only; an INDETERMINATE now names the undecided piece
  (`the free motion of the moving part's body (r–R mm from the joint centre) could not be
  certified within N poses …`).
- `crates/datum-cli/tests/cli_insertion_search.rs` (pruned vs exhaustive insertion search,
  from integration 03f29c9): its joint probes print the new proof-table lines (`attached`,
  `assembly`) and the re-sized snap dims, identically in both modes — the test compares the
  modes, so no probe needed changing.
