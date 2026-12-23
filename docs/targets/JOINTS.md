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
  plate, a parallelogram's fourth pivot) places nothing. A loop that is all rigid stays a
  connector (data). A loop that holds a FREE coordinate is reported (`W0940`) and its connector
  becomes a LOOP JOINT (`ParamModel::loop_joints`): the same `Joint`, between its two members,
  its motion `K` read off the solved poses (so it holds at the model's pose by construction), no
  limits. It places nothing in the model's own evaluation (`EvaluatedModel::poses` follows the
  placing tree); a target that solves loops (Fusion) creates it and keeps the loop closed when
  the mechanism moves (§6). A loop joint between two members a placing joint already connects is
  left out (Fusion refuses a second joint on a pair).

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
| `rail_along(track, carriage, path, lo, hi [, at])` | rigid at its pose: no joint kind follows a path (`W0941`; also as a loop joint) | the path frame at the carriage's home `s`, the carriage's located frame | — |
| `rack_drive(rack, pinion)` | no joint of its own: the pinion's `pivot` is the revolute above, its turn not coupled to the travel | — | a spin of the `spur_gear` about its own `+Z` (its checked tooth phase) is held at its value by a guard (`rack drive tooth phase`) |
| `rest(support, part)` | planar about `+Z` | located frames (the in-plane pose folded into `F_base`) | `angle` = the pose turn |
| retained `ball_joint` / `hinge_joint` | ball / revolute about `+X` | located frames (the joint builder's) | — |
| ride link (`ride(…)`) | rigid at the solved chain's relative pose (constant frames) | — | — |
| `flexure_joint` (a printed living hinge) | rigid at the solved relative pose (constant frames, `W0920`: the hinge is frozen at its solved angle and curved translation) | — | — |
| an installed spring (LANGUAGE.md §9.6) | none: its frozen operating body ([`MODEL.md`](MODEL.md) §3.1) is placed at the solved seat pose and grounded | — | — |
| a bolted screw and its optional head washer | one rigid joint per purchased part | The seat is the top of the legacy stack. A located bolt measures the highest clamped material along its axis, inside the annular footprint of the washer, or of the head where there is none. The washer's base sits at the seat, with the screw head one washer thickness above it. A bare screw seats on the highest clamped material under its own head. | — |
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

**Measured frames.** A located washer measures its seat on the portion of the clamped
part under its bearing ring. An empty footprint fails assembled STEP export (`E0504`). A located
bare screw measures it under its own head in the same way; with no material there (a hole wider than
the head) it stays on the part's highest point. The panel nut's top also
comes from geometry. The lowering keeps them as constants at export, and the pose check reports
the pose as soon as a parameter moves it (`panel_mount_nut`: `nut_t` → `W0920` for `socket
nut`). In the DOCUMENTS export every joint frame — a measured one too — is ANCHORED on its
part's geometry (§5): the face at the measured extent (its height; in the plane the frame's
expressions), the rim of the hole, which Fusion's topological naming then follows when a
parameter moves it. The model's own evaluation (and so
`W0920`) still holds the measured number: the replay does not re-measure.

**Every joint is checked.** `F_base`, `K` and `F_placed` at the default point must reproduce
datum's solved pose (the motion `K` is read from the solved poses when no closed form gives it —
`K = F_base⁻¹ ∘ P_base⁻¹ ∘ P_placed ∘ F_placed`; a twist outside the joint's form is folded into
`F_base` as a constant). Then the export re-runs the design with each free parameter moved (the
perturbation check's step), re-solves it and compares every occurrence's JOINT pose there with
datum's solved pose: only a pose that does not follow is `W0920` (the cases of §2 whose frames are
constants or measured, a mechanism driver, a loop solution, a ride). A joint never holds a
silently stale frame.

## 4. Fusion (one timeline)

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

## 5. Joint origins on the part's geometry (the DOCUMENTS export)

In the DOCUMENTS export (`datum export --target fusion --documents`, every part its own Fusion
document, [`FUSION.md`](FUSION.md) §13) the joints live in the assembly document and attach to
named `JointOrigin`s that each PART document carries on its own B-rep:

- **Picked at export, on datum's build** (`lower::anchor`, `Joint::anchors`): for each joint
  frame (origin `o`, axis `z`) the lowering matches the part's exact B-rep (`describe_brep` of
  its root shape, in its modeling frame) — a CIRCULAR EDGE whose centre lies on the frame's axis
  (to 1e-5 mm) with its normal along `±z` (a hole's rim, a shoulder's end, a thread's entry; the
  nearest along the axis, then the larger), or a PLANAR FACE through `o` with its normal along
  `±z` (a contact face; `o` is the point the marker gives on it). A `rest` (planar joint)
  prefers the face, every other kind the circle. No match: the frame's numbers (below).
- **One `JointOrigin` per distinct frame of a part** (`documents::joint_sites`), created by the
  part script after its datum check, on the finished (upright) bodies, named after datum's
  SOURCE: `datum:<key>`, the key the face the frame's interface is provided on
  (`provide(kopf.auflage, …)` → `auflage`), with the interface's index among the interfaces of
  that face where it carries several (`provide(kopf.auflage, …, kt.auflagen[i])` in a loop →
  `auflage_0` … `auflage_15`; `l1.teil.bohrung0` → `bohrung0`), a printed screw's hole / thread
  `hole_1`, `hole_2`, … / `thread_1` in the part's joint order (its face name `screw<n>_hole`
  counts screws across the whole design), a fastener's own frame its
  connector kind (`bolted`), a panel nut's `<hole>_nut` / `nut` (`Joint::labels`, set by the
  lowering); a key another frame of the part already has gets the joint kind appended, then a
  counter. Stamped `datum` / `site` = the key (the STABLE identity: never another frame's when
  connectors are added or removed) and `datum` / `attach` = a note that it is datum's attach
  point — Fusion has no description on a joint origin (its API properties, measured: name,
  geometry, axes, flip, angle, offsets, attributes, light bulb, transform). A part changed in its
  existing document (`fusion-push` into a folder, FUSION.md §14) keeps these joint origins and
  re-points them by key — outside assemblies attach to them (FUSION.md §14.4). The script then reads the joint origin's `transform` back and fails (`E0926`) unless
  it is datum's frame to 1e-4 mm.
  - **On a rim**: Fusion's `JointGeometry.createByCurve(edge, CenterKeyPoint)`, then flipped /
    turned / offset so that its frame IS datum's (Fusion's frame of an entity: `z` = primary,
    `x` = secondary axis; `isFlipped` gives `(x, −y, −z)`, `angle` turns `x` toward `y` about
    that `z`, the offsets act along the turned axes — measured 2026-12-02). The offsets are
    constants (`0` on a rim at the marker): the RIM is what follows a parameter change, by
    Fusion's topological naming — its centre is the frame's axis.
  - **On a face**: a face fixes only the frame's height along its normal. Its centre (the
    `CenterKeyPoint`) does not move with the frame: a post plate's mount point moves with the
    post while the plate's top face stays where it is (the Verschalung's `pfostenplatte_b`,
    v4: 0.25 / 0.495 mm off at `c.tb` / `c.ll`). So the joint origin sits at the component
    origin PROJECTED onto the face (a sketch on the face, `project(originConstructionPoint)`:
    it follows the face along its normal, it stays on the normal through the component origin
    in the plane), its axes datum's (construction lines along `z`, `x`), its offsets in the
    plane the frame origin's coordinates along `x`, `y` as EXPRESSIONS in the part's parameters
    (`writer::axis_offsets`, the single-timeline `JO`'s), along the normal a constant (`0` on the
    face).
  - **On nothing** (no rim, no face): the component origin, the same axes, all three offsets
    the expressions.
- **Found in Fusion by geometry, not by datum's edge list**: Fusion merges coplanar faces an
  OCCT boolean leaves split, so an edge of datum's build can be gone (the head's Ø30 seam round a
  leg hole). The script takes datum's circle when Fusion has it, else any circular edge centred
  on the frame's axis (nearest along it, then the larger), else the planar face through the
  origin, else the component origin with construction-line axes and the origin's coordinates as
  offsets (expressions; named in the push output: `joint origins: … on the component origin
  (…)`).
- **The joints** (`documents::assembly_scripts`): the INSERT scripts place every occurrence as a
  referenced component at datum's solved pose (the ground — and every occurrence no joint
  places — grounded); the JOINTS scripts create every placing joint and then every loop joint
  between the occurrences' joint-origin proxies (`createForAssemblyContext`), the kind from §2
  (`rigid` / `revolute` / `slider` / `cylindrical` / `planar` / `ball`), the twist at the pose
  as the joint's `angle` / `offset` (numbers: the assembly document has no parameters), the
  limits relative to the exported pose; the CHECK scripts recompute and compare every
  occurrence's `transform2` with datum's pose (1e-4 mm, rotation entries 1e-6) and its bodies'
  box along the pose's axes with the part's box (1e-4 mm) — `E0926` on any difference.

| datum connector | Fusion joint | where its origin sits |
| --- | --- | --- |
| `pivot` | revolute (z) | the rim of the hole / the end of the shoulder on the pivot axis |
| `slide` | slider (z), limits `lo … hi` relative to the exported pose | the rim of the guide / bushing on the slide axis |
| `rail` | slider (z) with its limits | a rim on the rail axis, else the face |
| `rail_along` | rigid (`W0941`) | a rim on the frame's axis, else a face through its origin, else the frame's numbers |
| `rest` | planar (z) | the contact face through the marker (in the plane: the marker's expressions) |
| `screw` (printed thread) | rigid | the thread hole's / thread's rim on its axis |
| `panel_mount`, `attach`, located `bolt` / `glue` / `nest` | rigid | the hole's rim on the axis, else the contact face (in the plane: the marker's expressions) |
| a loop-closing connector of a moving loop (`W0940`) | its own kind, a LOOP joint | as above |

## 6. Loops and motion in Fusion (measured 2026-12-02)

Fusion's joint solver closes loops: a parallelogram (a slider driving two links pivoted on a
board that rests on a plane) built as placing joints plus two loop-closing revolutes moves
exactly when the slider's `slideValue` is set (the board's travel matched the analytic
`ll (cos θ₀ − cos θ)` to 1e-5 mm), and redundant but consistent loop joints between other
pairs (a second slider of the same carriage on a parallel guide, a second planar rest) are
accepted. Two facts shape the export:

- **A joint's motion value is not a parameter.** `computeAll` re-solves every joint from its
  ALIGNMENT (`angle`, `offset`) with the motion values reset: a slider whose `offset` is a user
  parameter inside a loop does not move (the loop holds the revolutes at their alignment and the
  slider's free motion absorbs the offset), and a locked slider is reset too. So the joints'
  alignments are datum's coordinates at the exported pose (every frame coincides there), and
  the mechanism is MOVED by its joint values — `slideValue` / `rotationValue`, Fusion's own
  "drive joints" — which Fusion solves at once (the loops follow) and which every recompute
  resets to the exported pose. A parameter that drives a mechanism in datum (the Verschalung's
  `hub`, the yoke's `slide(…, at)`) stays a datum parameter whose pose follows by `W0920`, not a
  Fusion parameter.
- **The MOTION check.** `datum export … --documents --motion hub=<value>` (repeatable) re-plans
  the design at that value (`export::lower`, `LowerOptions::motions`) and records a
  `MotionCheck`: the DRIVING joints — placing joints whose connector is a mechanism joint with
  its `at` (datum's driver) — and their motion values from the exported pose, and datum's solved
  pose of every occurrence there (`E0927` when that plan has another structure). A motion script
  (`<stem>.fusion.motion-NN.ts`, `//   MOTION k:` in the header; `datum fusion-push` runs it on
  the finished assembly before saving it) sets those values, compares EVERY occurrence's
  `transform2` with datum's solve (1e-4 mm, rotation entries 1e-6) and sets them back:
  `E0926 datum check: motion hub = … : n occurrence(s) are not where datum solves them` names
  every one that did not follow.

Measured on the Verschalung (`hardware/hochhaus-verschalung`, 2026-12-02, `Latest`): 198
occurrences, 233 joints (197 placing, 36 loop joints — the 32 link pivots of the 16
parallelograms, the yoke's slides on the two other legs, the bottom plate's rests); every joint
origin of every part on its geometry (the head: 5 on rims, 20 on contact faces; no fallback to a
component origin except `fadenfuehrung`'s screw seats); after the recompute every occurrence at
datum's pose (worst 7e-15 mm). Motion `hub = 9.278670439 mm` (the full `lift()`): the yoke's
slider moved alone, Fusion's solver carried all 16 boards, 32 links and 64 pivot screws along —
every one of the 198 occurrences within 5.3e-8 mm of datum's own solve (rotation entries
3.8e-9); `hub = 4.6 mm`: 3.6e-10 mm.
