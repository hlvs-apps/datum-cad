# Assembly joints — poses that follow the parameters

Phase 6 of the parametric export (`datum-param`, [`MODEL.md`](MODEL.md) §3). Until now every
occurrence carried datum's SOLVED pose as a fixed transform; a parameter that moves a part
(`bolted_assembly`: `plate_height` 6 → 8 lifts plate `b` from z 6 to 8 and the screws from −28
to −24) left the target's part where it was (`W0920`). This note fixes the neutral
representation, the mapping of datum's connectors onto it, and where the frames' expressions
come from.

## 1. The neutral representation: one joint per placing connector

```text
Joint { kind, base: OccPath, placed: OccPath,
        frame_base: MateFrame, frame_placed: MateFrame,   // expressions, each in its own component frame
        angle, offset,                                    // the motion K at the model's pose (expressions)
        limits: Option<(lo, hi)>, connector: Option<usize>, note }

pose(placed) = pose(base) ∘ F_base ∘ K ∘ F_placed⁻¹        K = T(offset · a) · R(a, angle)
```

- `MateFrame` is the model's existing frame (origin, `z`, `x`; `y = z × x`). `a` is the joint
  kind's axis in the two frames (`+Z` unless a hinge turns about `+X`).
- `base` is already placed when `placed` is: the joints are listed in datum's SOLVE order —
  `assembly::solve`'s breadth-first walk from the ground member (member 0), the parent edge that
  placed each member. The ground's occurrence is placed by no joint (the target grounds it); so is
  every sub-assembly occurrence (`br`, the identity, as datum places a nested union).
- Every occurrence still carries its default pose as its `placement`: the target's initial
  placement. The POSE is computed: `ParamModel::evaluate` computes every occurrence's pose at any
  parameter point from the joints (`EvaluatedModel::poses`), so the replay and every target agree
  — a target uses native joints (Fusion) or writes the composed transform (a recomputing target).
- `kind`: `Rigid`, `Revolute { axis }`, `Slider { axis }`, `Cylindrical { axis }`,
  `Planar { normal }`, `Ball`. `angle` / `offset` are the joint's coordinates at the exported
  pose (a free DOF's value, or a rigid joint's fixed twist); `limits` the range datum declares for
  the free coordinate.
- A connector that closes a loop (`SolveResult::redundant_connectors`: the second bolt of a
  plate, a parallelogram's fourth pivot) places nothing and becomes no joint — it stays a
  connector (data). A loop that holds a FREE coordinate is reported (`W0940`): a target's tree of
  joints cannot keep it closed.

## 2. Mapping per datum connector kind

| datum | joint | frames (`F_base`, `F_placed`) | motion |
| --- | --- | --- | --- |
| `connect` coaxial seat (legacy, un-located) | rigid | identity, identity | — |
| `connect` face mate / `bolt` (legacy, un-located `+Z` stack) | rigid | `T(0, 0, h_base)` (the base member's axial height, its height slot's expression), identity | — |
| `bolt`, `glue`, `nest`, `panel_mount`, `screw`, `attach`, snap pegs / locks (located) | rigid | the two interfaces' mate frames (tracked, §3) | — |
| `connect` bayonet | rigid | located frames or identity | `angle` = ± the lock angle (its slot's expression) |
| gear `mesh` | revolute about `+Z` (the driven gear spins; the ratio is not coupled) | `T(cd, 0, 0)` with `cd = (m_a z_a + m_b z_b) / 2` (the interfaces' slots) or the explicit centre distance, identity | `angle` = the tooth phase (constant) |
| `pivot(axle, hub [, lo, hi [, at]])` | revolute about `+Z` | located frames | `angle` = the pose coordinate; `limits` = `lo, hi` |
| `slide(…)` / `rail(…)` | slider along `+Z` (a rail's spin is held; a round slide's spin is held by datum's other connectors) | located frames | `offset` = the pose; `limits` = `lo, hi` |
| `rest(support, part)` | planar about `+Z` | located frames (the in-plane pose folded into `F_base`) | `angle` = the pose turn |
| retained `ball_joint` / `hinge_joint` | ball / revolute about `+X` | located frames (the joint builder's) | — |
| ride link (`ride(…)`) | rigid at the solved chain's relative pose (constant frames) | — | — |
| a bolted screw and its optional head washer | one rigid joint per purchased part | The seat is the top of the legacy stack. A located bolt measures the highest clamped material along its axis, inside the washer's annular footprint when a washer is installed. The washer's base sits at the seat, with the screw head one washer thickness above it. A bare screw seats directly on the measured height. | — |
| a `panel_mount` nut | rigid to the panel member | the hole's frame moved `−t` along its `+Z` (`t` = the panel thickness, tracked from the signature), the nut's own frame at its top (measured) | — |

The joint kind follows datum's INTENDED freedoms (`Connector::intended_free`), never a residual
looseness: a nest, held only by the lid, is rigid. A combination no joint kind expresses
(two translations, a rotation about an axis that is not the frames') is exported RIGID at its
pose and reported (`W0941`).

Direction: datum's motion `K` maps the connector's FIRST operand's frame onto its second's. When
the solve placed the first operand from the second, the joint holds `K⁻¹` (`angle → −angle`,
`offset → −offset`, the limits negated and swapped), so `base` / `placed` always follow the
solve.

## 3. Where the frames' expressions come from

**Located interfaces.** `provide(face, sig, locator)` reads the frame from the locator's
construction history (`history::construction_frame`: every `move` / `rotate` on the way to its
primitive). That walk is a builtin computation, so the frame slots
(`Slot::Interface { FrameOrigin, FrameRotation }`) were bound UNTRACKED — the
`frame origin ← depth` `W0901`s. Phase 6 binds them TRACKED: `provide` replays the same walk on
the tracked numbers of the locator's `move` / `rotate` slots, operation for operation
(`Transform::compose`, `Transform::rotation`: the same products and sums in the same order, so the
expression's value is the stored number BIT FOR BIT — checked, else untracked as before). Exact
identities only are folded (`x · 1`, `x + 0`, `0 · x`). A locator whose `move` reads an untracked
value stays untracked (a `W0901` if it moves). A frame on a descendant shape of the member is
composed into the member's frame through the same `move` / `rotate` chain as expressions.

**Legacy stacks.** The `+Z` stack offset is `history::shape_height` of the base member — the
height / `dz` / width slot of its base primitive, read through `bore_hole`, identity moves and
`+Z` rotations: that slot's expression.

**Connector numbers.** The bayonet lock angle and an explicit gear centre distance are slots of
their own; the panel thickness is bound to the hole signature's `t` field.

**Mechanism coordinates.** A pivot's / slide's `at` and range are not IR slots: constants. A loop
solved by the mechanism solver is a numeric solution: constants.

**Gear meshes.** The centre distance is an expression; the driven gear's tooth PHASE is a
rounding of its tooth count (`assembly::gear_mesh_phase`), a constant — a tooth count moves
it (`W0920`; the involute gears themselves are frozen bodies, `W0910`).

**Measured frames — the fallback.** A located washer measures its seat on the portion of the clamped
part under its bearing ring. An empty footprint fails assembled STEP export (`E0504`). A located
bare screw uses the full clamped part's extent above the mating plane. The panel nut's top also
comes from geometry. The
lowering keeps them as constants at export, and the pose check reports the pose as soon as a
parameter moves it (`panel_mount_nut`: `nut_t` → `W0920` for `socket nut`). The designed
remedy — a joint origin on the part's GEOMETRY (the planar face at the measured extent, picked
once by key, which Fusion's topological naming then follows; the replay re-measuring the extent
the way datum does) — is NOT built in this phase: an open item. Where it would apply: a frame
derived from a measurement of a part (never from numbers), on a face that exists at every
parameter point.

**Every joint is checked.** `F_base`, `K` and `F_placed` at the default point must reproduce
datum's solved pose (the motion `K` is read from the solved poses when no closed form gives it —
`K = F_base⁻¹ ∘ P_base⁻¹ ∘ P_placed ∘ F_placed`; a twist outside the joint's form is folded into
`F_base` as a constant). Then the export re-runs the design with each free parameter moved (the
perturbation check's step), re-solves it and compares every occurrence's JOINT pose there with
datum's solved pose: only a pose that does not follow is `W0920` (the cases of §2 whose frames are
constants or measured, a mechanism driver, a loop solution, a ride). A joint never holds a
silently stale frame.

## 4. Fusion

Measured first (`fusion/spike/15-joint-origins.ts`, [`FUSION.md`](FUSION.md) §6.1): a joint makes
the two joint frames COINCIDE; `angle` / `offset` turn / move about / along the base frame's
+z; a joint origin's offsets act along its own (turned) axes; a revolute's motion value does
not survive a recompute. Hence:

- One `JointOrigin` per distinct frame of a component (shared by its occurrences: the proxy of
  each occurrence is jointed), at the component origin, turned onto the frame's axes (the
  construction axes or a construction sketch line; fixed at export) and moved by the origin's
  coordinates along those axes — expressions, so a user-parameter change moves it.
- `joints.createInput(placed origin, base origin)` in the root, nested parts through their
  proxies: `setAsRigidJointMotion`, `setAsRevoluteJointMotion(Z|X)`,
  `setAsSliderJointMotion(Z)`, `setAsCylindricalJointMotion(Z)`, `setAsPlanarJointMotion(Z)`,
  `setAsBallJointMotion`; the joint's `angle` / `offset` = the model's (expressions: a bayonet's
  lock follows its parameter); a revolute's / slider's `limits` relative to that exported pose.
- Every occurrence no joint places is grounded (the ground member; sub-assemblies at the
  identity).
- After `computeAll` the script checks every occurrence's `transform2` against the pose the model
  computes and fails loudly on a mismatch.

The acceptance in real Fusion and the replay table: [`MODEL.md`](MODEL.md) §3.2.
