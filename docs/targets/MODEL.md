# The neutral parametric model — contract and target capabilities

`crates/datum-param` (OCCT-free, depends on `datum-core` only) holds the layer between
datum's evaluator expressions and the CAD target writers:

```text
evaluator expressions (Phase 1)  →  an expression per IR number (Phase 2)
  →  ParamModel (this document)  →  ParamTarget writers (Fusion 360 first)
```

The model is TARGET-NEUTRAL: nothing in it is a Fusion-ism. A writer decides how to build
each construct, and a construct it cannot build is REPORTED (every one of them at once,
`EmitError::Unsupported`) so the caller can replace it by a `Frozen` body and emit again —
never dropped. Code: `src/model/` (types, `ModelBuilder`, `validate`, `evaluate`),
`src/target.rs` (the trait), `src/targets/fusion/` (the Fusion writer). The Fusion recipes
it follows: [`FUSION.md`](FUSION.md).

## 1. Parameters and expressions

- Every number of the model is an `ExprId` of the model's own `ExprArena` (datum's
  hash-consed expression graph): a constant, a parameter leaf, or an expression over the
  parameters (`+ − × ÷`, unary `−`, `sin cos tan asin acos sqrt min max`). The arena's
  recorded values are the **default point**.
- `Parameter { name, dim, default, role, structural, range, comment, description, group,
  declared_at }`:
  - `role` = `Free { leaf }` (a `Node::Param` of the arena) or `Derived { expr }` (an
    expression over EARLIER free parameters — `validate` enforces the order).
  - `structural`: it fixes HOW MUCH geometry there is (a loop bound, an index). No CAD
    parameter can follow it: a writer builds its value at export in and states it (Fusion:
    no user parameter, a header note, `set_parameters_script` refuses it).
  - `range`: the constant bounds of the guards of the form `parameter op constant`
    (`ParamModel::derive_ranges`, tightest bound kept).
  - `description`: the AUTHOR's description — the parameter's `///` doc comment (LANGUAGE.md
    §1.1), verbatim, in the author's language: for `w` its own; for a flattened `c.tb` the
    constructor parameter's, else the struct field's of the same name. `group`: of a flattened
    parameter, the struct parameter's / context's own description. `declared_at`: the source
    span of the declaration. Carried `ArgRow` (`datum_core::configure`) → `ParamDecl`
    (`Design::param`) → `Parameter`; every target shows it with the parameter (Fusion: the user
    parameter's comment with the documents it changes and its range, FUSION.md §3.4), and an
    exported parameter without one is `W0960`. `comment` is datum's own note (a value `fn main`
    computed), never the author's.
- Where the parameters come from (`datum_core::param::compile_parametric`): every number
  parameter of the exported function, and every FIELD of a struct parameter / module `context`
  flattened through its constructor call (LANGUAGE.md §3.7): `c.tb` free when its value is a
  constant (the default call's argument or the constructor's constant default), derived when the
  constructor computes it from its earlier parameters. A Fusion user parameter is `c_tb`
  (`targets::fusion::names`: the dot an underscore). `--param <name>` (`compile_parametric_only`,
  `export::prepare_only`) exports only the named parameters: every other one is held at its value
  — a constant of the model, never a parameter, never perturbed by the binding check.
- `guards: Vec<ModelGuard>`: every condition (`cond`, `outcome`) the parameters must
  satisfy for the model to describe the design (datum's `require`s and decisions).
  `evaluate` reports each as `Holds` / `Violated` / `Error`.
- `fixed: Vec<FixedNumber>`: numbers that DEPEND on parameters but are no expression
  (Phase 2's frozen numbers, `W0901`). They are constants in the model; every target
  states them as fixed at export.
- Value kinds: every expression slot is a `Length` (mm), an `Angle` (rad) or a dimensionless
  scalar (a count, a direction component) — `validate` checks each one.

## 2. Components, frames and the timeline

- **One `Component` per distinct part**, built in the part's OWN modeling frame — the frame
  `datum export` writes that part's STEP in. `role`: `Made`, `Purchased { designation }`
  (a standard part: its features are its simplified envelope, usually one `Frozen` body,
  or none — then it is only marked), `Reference` (environment geometry: placed, never
  fabricated) or `DeformedElement { depends_on }` (an installed spring: its exact operating
  body as one `Frozen` feature; `depends_on` the free parameters held at their export values).
- **Body slots** (`bodies`, by `BodyId`): named results the features create and modify. A
  slot is made once (`BodyOp::New`, `Primitive`, `Frozen`), then modified in place (join /
  cut / intersect, fillet, shell, move, mirror). A `Combine` CONSUMES its tool slots unless
  `keep_tools`; a body pattern turns its slot into a GROUP (the original and every copy).
  `validate` checks the def-use order. A recomputing target (Grasshopper) renames the
  slots SSA-style; a timeline target (Fusion) keeps the bodies.
- **Planes** (`SketchPlane`), each with a right-handed `(u, v)` frame, normal `u × v`:
  - `Base(XY)`: u = +X, v = +Y (normal +Z); `Base(XZ)`: u = +X, v = +Z (normal −Y) —
    datum's revolve section (u = radius, v = height); `Base(YZ)`: u = +Y, v = +Z (+X).
  - `Offset { base, distance }`: moved along the base normal; `Angled { base, axis, angle }`:
    turned right-handed about a coordinate axis in the base plane.
  - `PathStart { path }`: normal to a path sketch at its start; its in-plane axes are not
    defined, so it holds only a circle centred on (0, 0) (a pipe section).
- **Curves** (`Curve`), coordinates as expressions in the plane's `(u, v)`: `Circle`
  (centre + diameter), `Ellipse` (centre + full diameters along u and v), `Rect` (corner + width, height), `Polygon` (closed polyline),
  `Outline` (closed chain of `Line` / three-point `Arc` segments — an arc may carry its
  radius expression), `Chain` (open chain: a sweep path), `Spline` (open, through model
  points). A PROFILE sketch holds closed curves only; a PATH sketch exactly one open curve.
- **Areas**: a profile sketch fills one or more AREAS, each its outer boundary followed by the
  holes in it (`II` two areas, `8` one with two holes, `Ä` three with one hole);
  `Sketch::area_starts` holds where in `curves` each area after the first starts, empty for one
  area. Two areas are clear of each other, or one lies in a hole of the other to any depth (the
  ring and the letter of an `@`); their order says nothing. They hold lines, arcs and circles,
  no ellipse. An `Extrude` takes all areas in one feature (`New`: the slot then holds one body
  per area); every other feature takes a sketch of one area. `validate` refuses areas that touch
  or overlap at the defaults, `evaluate` at its point (`datum_core::areas::check_areas`).
- **Letters**: a profile sketch may hold the letters of a text instead of curves
  (`Sketch::letters`, a `datum_core::text::TextProfile`): every distinct shape once and where it
  stands, lines and arcs, in numbers no parameter moves. Every area of every letter is one of the
  sketch's; only an `Extrude` takes it. A target needs each shape once.
- **Features** (`FeatureKind`), in timeline order:

| Feature | Neutral meaning |
| --- | --- |
| `Sketch` | curves on a plane (above) |
| `Extrude` | the profile, all its areas, moved `distance` along (`Positive`) / against (`Negative`) the plane normal; `op` New / Join / Cut / Intersect a body slot |
| `Revolve` | about a coordinate axis by `angle`, right-handed (datum: CCW about +Z from the X-Z half-plane) |
| `Sweep` | profile along a path sketch |
| `Loft` | through 2+ profile sketches, in order |
| `Primitive` | kept as primitives in datum's frames: `Box` corner at the origin in +X+Y+Z; `Cylinder` / `Cone` base disc on XY centred, axis +Z (a cone's top may be 0); `Sphere` centred |
| `Fillet` / `Chamfer` | `EdgeSelection::All` or edge KEYS |
| `SurfacePatch` | rectangular control net with ordered UV trim windows and the exact boundary of the exported sheet |
| `Stitch` | consumes the input sheets and creates a single closed solid |
| `Thicken` | consumes one surface sheet and creates a solid at a signed thickness |
| `Shell` | inwards by `thickness`, the FACE KEYS open |
| `Combine` | tools merged into the target (Join / Cut / Intersect) |
| `Move` | `Translate { offset }` or `Rotate { axis, angle }` about an axis through the origin, right-handed |
| `Mirror` | the slot's body replaced by its reflection across the origin plane with `normal` (datum's mirror: the reflected copy only) |
| `Pattern` | `Bodies(slot)` or `Features([...])`; `Linear { direction, count, spacing }`: copy k at k·spacing along +axis; `Circular { axis, count, angle }`: copy k at k·angle/count (a full turn spaces evenly); counts are parametric integers |
| `Hole` | at `at` on `plane`, along −normal; `Blind(depth)` / `Through`; `Simple` / `Counterbore` / `Countersink`; `tip_angle` `None` = flat |
| `Frozen` | an exact fixed body: `FrozenRef { id, brep }` — the `BrepDesc` datum built (`GeometryBackend::describe_brep`, component frame, mm) — and the parameters it does NOT follow (`ignores`); without a B-rep a target reports it |

- **References**: `EdgeKey { point, direction }` (the edge through `point` whose tangent
  is parallel to `direction`) and `FaceKey { point, normal }` (the face through `point`
  with that OUTWARD normal), as expressions — a recomputing target can re-select them at
  every solve; a timeline target selects once on the default geometry and keeps its own
  topological naming.

## 3. Assemblies

- **Copies share one definition.** Identical copies of a part (datum `export`'s distinct
  print rule: identical geometry + `print_up` + process / settings + material) are ONE
  component with several `Occurrence`s, so a change of the definition reaches every copy.
- `Occurrence { name, component, placement }`: `placement` = rotate (`Identity`,
  `AxisAngle`, or `Basis { x, y, z }` — the images of the component's axes, the form a
  solved pose comes in), then translate: datum's SOLVED pose at export (what
  `datum assembly -o` writes) — the target's INITIAL placement. An occurrence a joint places
  takes its pose from the joint (below). `name` is the member name segment from
  `Design::member_names`.
- **Sub-assemblies** are components with child occurrences (`Component::occurrences`,
  placed in that component's frame): datum's `br/a` member nesting is the occurrence path
  `br` → `a`. `walk_occurrences` lists every occurrence depth-first with its `/`-joined
  member name and its index path (`OccPath`).
- **Connectors** stay in the model as data: `Connector { kind, a, b, frame_a, frame_b,
  free, note }` — datum's connector kind, the two occurrences (by `OccPath`), their mate
  frames in each occurrence's component frame, the degrees of freedom left free.
- **Joints** ([`JOINTS.md`](JOINTS.md)) place the occurrences: `Joint { name, kind, base,
  placed, frame_base, frame_placed, angle, offset, limits, connector, note }` —
  `pose(placed) = pose(base) ∘ F_base ∘ K ∘ F_placed⁻¹` with `K = T(offset · a) · R(a,
  angle)` (`a` the kind's axis). `kind` = `Rigid`, `Revolute { axis }`, `Slider { axis }`,
  `Cylindrical { axis }`, `Planar { normal }`, `Ball`; `angle` / `offset` the coordinates at
  the exported pose (expressions), `limits` the range of a revolute / slider coordinate.
  Listed base-first (datum's solve order); `validate` checks the order, one joint per
  placed occurrence, the slot kinds. An occurrence no joint places (the ground, a
  sub-assembly) sits at its placement.
- **Purchased / standard parts** are `Purchased` components (envelope as `Frozen`, or
  marked only); **environment geometry** is `Reference`. Neither is ever dropped.
- `EmitOptions.scope`: `Scope::Assembly` (every component and occurrence) or
  `Scope::Component(id)` (one part alone, built at the document origin in its own frame;
  its child occurrences, if any, under it).

### 3.1 How a datum deliverable maps (`lower::assembly`, `datum export --target`)

**Which run is exported** (`datum_core::param::compile_parametric`). The export builds what
`datum build` builds:

- The part function is `fn main`'s EMITTED deliverable (a top-level `emit f(…)`, or an emitted
  name or field an earlier top-level `let` binds to `f(…)` — `let z = f(…); emit z.part;`, the
  part of the returned struct then the root, `configure::emit_source_call`; `--fn f` or
  the first emit): `main` itself runs, exactly as the ordinary compile runs it — its `process …
  { … }` settings block, its other statements and emits — and the emitted call binds each
  parameter to its `--set` value (replacing the argument, as an optimizer override does), else
  the argument the call passes, else its constant default; a parameter with none of them follows
  its default formula (derived). A COMPUTED argument (`emit plate(2 * base)`) is exported as its
  value at export, and the model parameter's comment says so (`computed in fn main: ``2 * base``
  = 80mm at export`; the Fusion user parameter's comment carries it).
- Several top-level emits of the function (`emit plate(80mm); emit plate(100mm);`): the FIRST
  is exported; the others are other deliverables of the build (the CLI names them in a `note:`;
  `--set` moves the export to their values).
- A function `main` does not emit at its top level: it runs directly, pinned as `datum
  configure` pins it (every free parameter's constant default, `--set` over them), with the
  build default process and settings block `main` ends with.
- **The build check** (`check_against_build`, `E0924`): before anything is lowered, the
  parametric design is compared with datum's own build at the same values, computed without the
  parametric machinery — the ordinary entry compile (with `--set`: the same build, the pins as
  overrides of the exported call; for a function `main` does not emit: the same direct run
  untracked). Root, IR structure, every IR number bit for bit, the manufacturing record and the
  member names must agree; the first difference is the error, with the likely cause, and nothing
  is written. Every example's emitted deliverable passes it (`datum-core` `param::tests`).

The lowering of the part function's returned solid / part (`export::lower_design`; plan:
`lower::assembly::plan_deliverable`) uses datum's own assembly rules, never a second copy:

| datum | model |
| --- | --- |
| a single part (the graph's only member is the root) | ONE component named by the function, one occurrence at the identity (the writer builds it in the root) |
| the leaf members (`assembly::build_graph_for`) | one `Occurrence` each at `assembly::solve`'s pose — the pose the lowering places the member at, so exactly what `datum assembly -o` writes; named by `assembly::member_display_names` |
| a nested name `br/a` | sub-assembly component `br` (no features), placed at the identity (as the lowering places a nested union), holding `a` at its solved pose; deeper nests likewise |
| identical copies | ONE component (`part_plan::PrintKeys`: the same content digest + resolved manufacturing — `datum export`'s distinct-print rule — AND the same binding for every number of the subtree, so a parameter moves every copy alike), named by the first copy without group path and copy number (`part_plan::base_name`: `br/a` → `a`), filled by `lower::part::lower_part` from that copy, in its own modeling frame |
| copies made differently (another process / material / `print_up`) or following other parameters | separate components |
| a bolted fastener | a `Purchased { designation: "ISO 4762 M8x40" }` component (one per distinct standard part) whose envelope is a frozen body, one occurrence per bolt at `assembly_export::fastener_pose`, named like the assembled STEP (`assembly_export::hardware`: `ISO 4762 M8x40`, `-2`, …) |
| a `panel_mount` nut | a norm nut: `Purchased`; a custom nut solid: a made component (`<part> nut`); at `assembly_export::panel_nut_pose`, under its part's sub-assembly |
| `reference(…)` / an imported solid | a `Reference` component |
| an installed spring site (LANGUAGE.md §9.6: compression, extension, torsion, disc, wave spring, O-ring, a separate printed coil, a living hinge's web) | a `DeformedElement` component per site (`assembly_export::plan_springs`), its exact operating body FROZEN in its seat frame at the solved length / angle / squeeze (`W0910`), one occurrence at the solved seat pose, placed by no joint (grounded); every free parameter guarded at its export value (`guard_spring_parameters`: no coil or seat binding can follow a change — re-export) |
| a printed host with an integral leaf spring | a made component holding the host with its leaf deflected to the working pose, ONE frozen body (`W0910`), guarded like a spring |
| a `flexure_joint` (living hinge) between two members | a rigid `Joint` at the solved relative pose (`W0920`) |
| a connector between two members | a `Connector`: the kind, the two member occurrences, their mate frames in each member's frame (the located interfaces' frame slots — tracked through their locator's `move` / `rotate` — composed into the member's frame as expressions; an un-located connector has origin frames and says so in its note), the intended freedoms, a note (the fastener, the lock angle, the panel thickness) |
| the connector that placed a member in `assembly::solve_with_parents` | a `Joint` (`lower::joints`, JOINTS.md §2): its kind from the intended freedoms, its frames as expressions, its motion read off the solved poses, a mechanism joint's range as its limits; freedoms no joint kind holds, and a `rail_along`'s travel along a path, a RIGID joint at its pose (`W0941`; a `rail_along` loop joint is rigid too) |
| a bolted fastener / a panel nut | a rigid `Joint` on the member its head bears on / on the panel (the stack height, the hole frame moved by the panel thickness) |
| a connector that closes a loop that moves (`W0940`) | a LOOP joint (`ParamModel::loop_joints`, JOINTS.md §1, §6) |
| every joint frame | an `Anchor` on the part's own B-rep where one matches (a rim on the axis, a face through the origin; `lower::anchor`, JOINTS.md §5) |
| `--motion name=value` | a `MotionCheck`: the driving joints' values and datum's solved poses there (JOINTS.md §6) |
| a member with no path to ground | refused, `E0921` (no solved pose) |

**Poses follow the joints.** `export::lower` re-runs the design with each free,
non-structural parameter moved by the step its perturbation check took and re-plans it; the
model's JOINT poses at that point are compared with datum's re-solved poses
(`lower::joints::check_poses`; at the default point they are equal by construction, else an
internal error): an occurrence that does not follow is a `W0920` naming the parameters and a
`FixedNumber` (`occurrence <name>`), which the target states. A component the target reports
it cannot build (`EmitError::Unsupported`) is lowered again as ONE frozen body (`W0921`) and
emitted again (`export::emit`); `--strict` refuses any such fallback (`E0920`). Checked without
Fusion by the replay (`crates/datum-occt/tests/param_assembly.rs`, §3.2).

### 3.2 Joints in Fusion, and the checks

The Fusion recipe (`docs/targets/fusion/spike/15-joint-origins.ts`, engine `Latest` 2706):

- A `JointOrigin` per distinct frame of a component, at `JointGeometry.createByPoint(
  originConstructionPoint)`, turned onto the frame's axes (`zAxisEntity` / `xAxisEntity` =
  the component's construction axes or a construction sketch line, `isFlipped` for a negative
  z, `angle = 180 deg` for a negative x) and moved by `offsetX / offsetY / offsetZ` = the
  frame origin's coordinates ALONG THE ORIGIN'S OWN AXES (measured: the offsets act in the
  turned frame) — expressions, so a parameter change moves it.
- `root.joints.createInput(placedOrigin.createForAssemblyContext(placed),
  baseOrigin.createForAssemblyContext(base))`: the two frames COINCIDE (measured: no z
  opposition); `angle` turns the placed part about the base frame's +z right-handed, `offset`
  moves it along +z — the model's `K` exactly. A nested occurrence is jointed through its
  proxy (`occ.createForAssemblyContext(parentProxy)`).
- Motions `setAsRigid / Revolute / Slider / Cylindrical / Planar / BallJointMotion`. A free
  coordinate's motion VALUE does not survive `computeAll` (measured: it resets to 0), so the
  exported pose's coordinate is the joint's alignment `angle` / `offset` and the limits are
  set relative to it (`rotationLimits` / `slideLimits`, radians / cm). Asking a value beyond
  a limit leaves the joint where it was.
- Every occurrence no joint places is `isGrounded` (the ground member, the sub-assemblies at
  the identity); after the recompute `POSE(…)` checks every occurrence's `transform2` against
  the pose the model computes (1e-5) and throws otherwise.

**The replay** (`crates/datum-occt/tests/param_assembly.rs`, CI): every example whose
deliverable is an assembly and lowers (15, plus `pegboard` and the `hinge` acceptance
source), replayed at the default point and at each free Length / Angle parameter × 1.25, every
component, member occurrence and fastener / panel nut compared with datum's own build (the
fasteners and nuts against `assembly_export::place_hardware`, the assembled STEP's): at the
default point all equal (worst 1.6e-15 relative); at the moved points only the `W0920`
occurrences and the frozen components (and their occurrences) deviate.

| assembly | moved | deviates there | why |
| --- | --- | --- | --- |
| `bolted_assembly` | `plate_d`, `plate_height` | — | the stack height and the screws' seat follow |
| `sub_assembly`, `blocked_screw`, `bolt_circle` | every parameter | — | |
| `pegboard`, `hinge` | every parameter | — | located frames follow their locators; the pivot's frames follow `pin_x`, `plate_t` |
| `glued_assembly`, `bayonet_mount` | (no parameter) | — | |
| `panel_mount_nut` | `nut_t` | `socket nut` (`W0920`) | the nut's top is MEASURED on the nut solid |
| gears (`spaced_gears`, `colliding_gears`, `gear_chain`, `gear_train`, `interference_demo`, `indeterminate_obligation`, `optimize_clearance`, `bad_module`) | `module`, `pa` | the gears (frozen, `W0910`) and their occurrences | an involute gear has no parametric form (its centre distance is an expression); a tooth count moves the tooth phase (a rounding): `W0920` for the driven gear |

**Real Fusion** (engine `Latest`; `datum export --target fusion` scripts with comment lines
stripped, `MCP.IO` STEP into a new empty directory, `datum inspect` against `datum assembly
-o` at the same values — volume, area, centroid and tight box per body, 4 decimals):

| case | default | after the change | joints |
| --- | --- | --- | --- |
| `bolted_assembly` | 4 / 4 bodies identical | `plate_d` 40 → 50, `plate_height` 6 → 8: 4 / 4 identical — `b` at z 8..16, both screws −24..24 | 3 rigid (b on a's top; the screws on b's top, offset −40 mm); `a` grounded |
| `sub_assembly` | 7 / 7 identical (`br:1/a:1`, `br:1/a:2`, `a:3`, 4 screws) | `plate_d` 40 → 50: 7 / 7 identical (nothing reads it) | 6 rigid, nested through proxies; `br` and `br/a` grounded |
| `hinge` (acceptance source) | 3 / 3 identical (the base's top merged by Fusion: 9 faces vs datum's 12, same measures) | `pin_x` 10 → 12, `plate_t` 10 → 12: 3 / 3 identical; the lever's revolute joint driven to −45° = datum built with `at: 45deg`: 3 / 3 identical | lever: REVOLUTE about z, limits −60° … 30° (datum's −30° … 60°, reversed: the lever is the pivot's first operand); a value of 40° is refused by the limit; cap: rigid |
| `pegboard` (script check) | `POSE` checks pass | `w` 60 → 80, `t` 5 → 7: the pegs at x 20 / 60, z 7 | 2 rigid, origins `w / 4`, `3 w / 4`, `d / 2`, `t` |

## 4. Evaluation

`ParamModel::evaluate(&point) -> EvaluatedModel`: every number of every feature (`site`
`component/feature`, `path` like `curves[0].corner.u`), every occurrence placement, every
connector frame and every joint's numbers, plus every parameter's value, every guard's status
and every occurrence's POSE in the root's frame (`poses`: by its joint, else its placement
chain), with the FREE parameters at `point` (missing → default). Setting a derived parameter or an unknown
name is an `issue`, never a silent value, and so are areas of a sketch that touch there. Later phases compare it with datum's IR at
perturbed points.

## 5. Targets — `ParamTarget`

```rust
pub trait ParamTarget {
    fn name(&self) -> &'static str;
    fn capabilities(&self) -> Capabilities; // one row per Construct: Support + proven
    fn emit(&self, model: &ParamModel, options: &EmitOptions)
        -> Result<Vec<OutputFile>, EmitError>; // Invalid / Unsupported(all) / Options
}
```

Output is deterministic: the same model and options give the same bytes.

### Capability table

`P` parametric, `p` built with something fixed at export, `—` reported unsupported.
Fusion is PROVEN (spike + this crate's acceptance runs, §6); the other targets are what
their documented feature sets lead us to EXPECT — **unverified**, no writer exists.

| Construct | Fusion 360 (proven) | Grasshopper / Rhino 8 (expected, unverified) | CATIA V5 Part Design (expected, unverified) | Creo (expected, unverified) |
| --- | --- | --- | --- | --- |
| parameter / derived / range / description | P (the description, the documents it changes and the range as the comment; every guard checked by the scripts; structural built in) | P (number sliders + Expression) | P (parameters + formulas, ranges) | P (parameters + relations) |
| sketch: line / 3-pt arc / circle / ellipse / rect / polygon | P (fully dimensioned) | P (curve components, recomputed) | P (sketcher constraints) | P (sketcher) |
| sketch of several areas | P (one extrude; the areas found by the curves Fusion's profiles share, [FUSION.md §4.3](FUSION.md#43-several-filled-areas-in-one-sketch)) | unassessed | unassessed | unassessed |
| spline path | p (fixed points) | P | p | p |
| extrude | P | P | P (Pad / Pocket) | P |
| revolve | P | P | P (Shaft / Groove) | P |
| sweep | P (one line / arc; a chain of several checked by kernel replay, not yet run in Fusion), p (spline) | P (Sweep1) | P (Rib / Slot) | P |
| loft | P (Fusion's loft surface) | P | P (Multi-sections solid) | P (Blend) |
| primitive box / cylinder / cone / sphere | P (sketch + extrude / revolve) | P (native) | P (sketch-based) | P (sketch-based) |
| fillet / chamfer (keys) | p (picked once) | P (re-picked by key) | p | p |
| surface patch / rectangular UV trim | p (exact NURBS sheet with trimmed boundary in a base feature; changing the control net or a trim window requires re-export) | unassessed | unassessed | unassessed |
| stitch sheets | P (native Stitch, one solid from coincident sheet boundaries) | unassessed | unassessed | unassessed |
| thicken sheet | P (native signed thickness; changed in Fusion from +1 to +2 to −1 mm) | unassessed | unassessed | unassessed |
| shell (face keys) | p (picked once) | expected (Rhino 8 shell) | p | p |
| combine | P | P (solid booleans) | P (Boolean ops) | P (bodies, Creo 7+) |
| move / rotate | P / p (axis fixed) | P | P (Translate / Rotate) | P |
| mirror | p (origin planes only) | P | P (Symmetry) | P |
| pattern linear / circular | P (full turn only) | P (arrays) | P | P |
| hole | P | p (as a cut cylinder) | P | P |
| thread (a printed thread as the target's ISO thread, LANGUAGE.md §11.4) | p (ISO Metric profile `M<d>x<p>` 6g / 6H, modeled, full length of the plain cylinder / D1 bore; fixed at export; checked by its parameters, the body with it not modeled; not yet run in Fusion) | unassessed | unassessed | unassessed |
| frozen | p (exact `BRepBodyDefinition` in a base feature, `targets::fusion::brep`; follows no parameter) | P (internalised Brep) | P (isolated body) | P (imported) |
| component / occurrence | P / P (placed by its joint) | P / P (block definition / instances) | P (Product / instances) | P |
| sub-assembly | P (proven nesting, grounded at the identity) | P (nested blocks) | P | P |
| purchased | p (marked component; its envelope as a frozen body) | P | P | P |
| joint (rigid / revolute / slider / cylindrical / planar / ball) | P (documents: joint origins on the parts' own geometry, loop joints, motion checks; one timeline: joint origins with expression offsets, orientation fixed at export; limits) | P (the joint chain's transform, recomputed) | expected (assembly constraints / kinematic joints) | expected (component placement / mechanism connections) |

## 6. The Fusion writer

A laser-cut plate keeps its nominal feature history and its solved assembly joint.
Its component stores `process=laser_cut`, `kerf_mm` and `sheet_normal` as Fusion
attributes in the `datum` group, measured in the component frame at export.
[Laser-cut sheet parts](../../LANGUAGE.md#laser-cut-sheet-parts)

`FusionTarget` writes ONE inline TypeScript script for the Fusion MCP's
`MCP.ExecuteTypeScript` (and `set_parameters_script` writes the second script that sets
free parameters of the open document, recomputes and reports again). It follows
FUSION.md: `createByString` with a unit on every literal (cm / rad internal, `PI`, `;`
separators, two-argument `min` / `max`, no `atan2`, trig arguments angle-typed);
parameter names sanitized statically (`r` → `r_`) and resolved at run time (`name`,
`name_`, `name__`); every expression validated (`isValidExpression`, unitless: or
`evaluateExpression`) and every parameter's value checked against the writer's;
construction planes for offset / angled planes, whose orientation is CHECKED at run time;
every sketch's `(u, v)` frame mapped onto Fusion's sketch axes at run time; points drawn
slightly off target and pinned by signed dimensions; rectangular patterns with an
explicit second direction; mirror + remove source; `participantBodies` on every
join / cut / intersect / hole; no `fs`, no top-level `import` / `export` / `await`; a
health check of every timeline item; `adsk.result` = the parameters, every body (world)
and every component's own bodies. A single unplaced component is built in the root;
otherwise every distinct part is its own component (`addNewComponent` once,
`addExistingComponent` per further copy). `emit_calls` (`FusionCallsTarget`, what `datum export
--target fusion` uses) keeps the scripts under the size of one MCP call (~30 KB) where it can: a
larger one moves its frozen bodies' exact data into DATA scripts `<stem>.data-NN.ts` (the first
opens the document; each stores slices as design attributes, `brep::frozen_data_scripts`;
the main script's header lists them by name, in run order) and the parametric script reads
them back (`brep::frozen_body_reader`) in that active document; a file still over the limit is
`W0923`. The model's guards (datum's `require` / `ensure` / `if` decisions and ranges; a
`rack_drive` pinion's spin about its own Z held at its checked value, `rack drive tooth phase`) are a
table of Fusion expressions over the live Fusion parameters (a derived one named as itself) every
script checks after its recompute — the parameters script also BEFORE it assigns, with all the
new values substituted together (`subst`: every parameter of the export as its expression, the
set ones as their new values, resolved through each other); one Fusion cannot evaluate is
`W0922`. Two sides within datum's band (`1e-6 · max(|a|, |b|, floor)`, absolute when either side
is a count — `quantity_approx_eq`) are a tie that keeps the outcome recorded at export: Fusion
evaluates in centimetres and cannot decide a tie as datum's millimetres did. A failure after the
parameters script assigned (health or a condition after the recompute) restores every
parameter's previous expression and recomputes before it fails. The build script stamps the
design with the export's identity (`export_identity`: the file stem, the scope — `assembly` or
the `--part` component's unsanitized name and index — and a content hash of the model and
scope), which the parameters script requires; in a split export every data script also stores
`datum_data` / `part <k>` = `<identity> <k>/<n>` and the main script checks all `n` marks
(`checkData`) before it stamps or builds. Name maps in the scripts have no prototype (a
parameter named `constructor` is no inherited entry). The CLI writes every file with a first
MARK line (`// datum export <stem> <FNV-1a of the rest>`) and removes a stale file of an earlier
export only when its mark is intact.

### Freeform export acceptance in Fusion 2707.1.7

Generated TypeScript ran in a new cloud Fusion document through Autodesk MCP.
For the [trimmed patch fixture](../../crates/datum-param/tests/acceptance/trimmed_sheet.datum), the parameters script changed the signed thickness twice in
the same document. Fusion and `datum inspect` returned the following volumes.

| Operation | Fusion volume (mm³) | Datum volume (mm³) |
| --- | ---: | ---: |
| Trim a curved 2×3 patch to U=0.1…0.9, V=0.125…0.875, thicken +1 mm | 50.0008 | 50.0008 |
| Change its thickness to +2 mm | 101.7949 | 101.7949 |
| Change its thickness to −1 mm | 48.0995 | 48.0995 |
| Stitch six sheet faces into a 10 × 8 × 6 mm block | 480 | 480 |

The ellipse extrude (10 × 8 mm, height 2 mm) measured 125.6637 mm³ in Fusion.
A Y-major ellipse revolved 160° around an axis offset 23 mm measured 4590.4627 mm³.
Editing its two diameters from 13/7 to 15/8 mm produced 6053.3574 mm³.
A spline extrusion, a placed-section loft, and both open and closed variable-section
arc sweeps also rebuilt as fixed bodies. The closed sweep exercised split data scripts.

### Acceptance in real Fusion (engine `Latest` 2706)

Each golden script (`crates/datum-param/tests/golden/fusion/<case>.ts`, comment lines
stripped when sent) was run with `MCP.ExecuteTypeScript`, exported with
`MCP.IO {mode: export, format: step}`, downloaded into a new empty directory and measured
with `datum inspect` against datum's own STEP of the matching source
(`crates/datum-param/tests/acceptance/*.datum`, the probe:
`docs/targets/fusion/spike/probe.datum`); then `<case>.set.ts` changed the parameters in
the same document, and datum was built at the same values (`datum configure --headless
--set …` wrapper + `datum export`). Δ = Fusion vs datum.

| Case | default: volume Δ / area Δ | after the change: volume Δ / area Δ | notes |
| --- | --- | --- | --- |
| probe (sketch, keyed fillets, Hole, pocket cut) | 0 / 0 | 0 / 0 (w 72, r 5, hole 12, depth 4.5) | centroid, box, 16 faces (11 plane, 5 cyl), 39 edges identical |
| probe as primitives + move + combine | 0 / 0 | 0 / 0 | same body |
| revolve 270° | 0 / 0 | 0 / 0 (ro 20, h 8, a 180°) | turn sense matches datum (CCW about +Z) |
| sweep (arc path, pipe) | +0.161 % / +0.047 % | +0.161 % / +0.046 % (pipe 8, r 40, 120°) | measured while datum's `circle_profile` was the inscribed 64-gon (64 cone faces); Fusion = exact torus (π·r²·L). datum now builds the exact circle: the replay (§8) reproduces it within 1e-6 — not yet re-run in Fusion |
| loft rect → circle | +1.93 % / +0.19 % | +3.29 % / +0.28 % (lw 50, ld 20, h 35) | measured against datum's former 64-gon loft (65 B-spline faces, Fusion 4); OCCT's loft of the exact circle reproduced Fusion's numbers, and datum now lofts the exact circle (§8: within 1e-6) — not yet re-run in Fusion |
| shell (open top) | 0 / 0 | 0 / 0 (w 50, h 26, wall 3) | |
| bolt circle (feature pattern) | 0 / 0 | 0 / 0 (n 5 → 7, r 32) | the count follows |
| pegs (linear body pattern) | 0 / 0 (4 bodies) | 0 / 0 (n 4 → 6, pitch 7) | every copy's centroid / box identical |
| derived parameters | 0 / 0 | 0 / 0 (w 60: d, h follow) | `d = w / 2`, `h = w / 4 + 2 mm` live in Fusion |
| pegboard ASSEMBLY (2 parts, the peg twice) | 0 / 0 per component vs `datum export`; occurrences vs `datum assembly -o`: identical | bodies 0 / 0 (w 80, peg_h 15); poses FIXED: pegs stay at x 15 / 45, datum moves them to 20 / 60 | 2 components, 3 occurrences (`base:1`, `peg:1`, `peg:2`); both pegs follow the one definition |
| nested | structure | — | `bracket:1+plate:1/2`, `lid:1`, purchased `cap_screw_M8x40:1/2` with its part number |
| frozen block joined to a parametric plate (second session) | 0 / 0 | 0 / 0 (plate_t 3 → 6) | the frozen body sits in the timeline (`frozen_block`) and the join recomputes on the plate change |
| `label_ii`: `II`, two areas extruded as one tool, moved and cut | 0 / 0 | 0 / 0 (w 50, t 4, depth 1) | 2 profiles, 2 tool bodies |
| `label_8`: `8`, one area with two holes, engraved | 0 / 0 | 0 / 0 (w 50, t 4, depth 1) | 3 profiles |
| `label_ae`: `Ä`, three areas and one hole, raised | 0 / 0 | 0 / 0 (w 50, t 4, depth 1) | 4 profiles |
| `label_at`: areas nested like an `@`, raised | 0 / 0 | 0 / 0 (t 4, depth 1, ring 17) | 5 profiles, 3 of them filled |
| `label_text`: `OTTO Ä8` in the technical lettering, engraved | 0 / 0 | 0 / 0 (w 50, t 4, depth 1) | 6 letters of 4 shapes, 8 areas |

The label cases (cloud engine `Latest`, 2026-12-23) were checked in the script by the datum
check (FUSION.md §12) against datum's build of the source, and again after the changed
parameters: volume and area agree to 5e-11 mm³ and 1.2e-11 mm², where a surface 1e-4 mm off allows
about 0.2 mm³ and 0.05 mm². `cargo test -p datum-occt --test param_replay -- --ignored` writes these
scripts and datum's numbers into `$DATUM_FUSION_OUT`.

**`datum export --target fusion` (the lowered examples, third session, engine `Latest`).** The
CLI's own `<design>.fusion.ts` (comment lines stripped when sent), then `MCP.IO` STEP into a new
empty directory, `datum inspect` against `datum export`'s per-part STEPs (components, own frame)
and `datum assembly -o` (occurrences, solved poses); then the CLI's `<design>.fusion.params.ts`
with the changed values, against datum built from a copy of the source with those defaults.

| Case | default | after the change | notes |
| --- | --- | --- | --- |
| `box_plate` (single part) | 0 / 0 (12000 mm³, 5800 mm²; centroid, box, 6 faces, 12 edges identical) | width 60 → 80: 0 / 0 (16000 / 7600) | one component built in the root, three user parameters |
| `sub_assembly` (nested, copies, purchased) | all 7 bodies identical to `datum assembly -o` (volume, area, centroid, box, faces); component `a` = `datum export`'s `br_a` / `br_b` / `cover` | plate_d 40 → 50: unchanged on both sides (no part reads `plate_d`) | Fusion's tree `br:1/a:1`, `br:1/a:2`, `a:3` (ONE component `a`, 3 occurrences), `ISO 4762 M8x40:1…4` (purchased, part number set, envelope frozen) |
| `bolted_assembly` (purchased, copies made differently) | all 4 bodies identical to `datum assembly -o`; `a`, `b` = `datum export`'s | plate_d 40 → 50, plate_height 6 → 8: both components follow exactly (15305.8394 mm³, 5284.1588 mm², own frame = `datum export`); poses FIXED — `b` stays at z 6 (datum 8), the screws at −28 (datum −24): exactly the three `W0920` the export printed | two components (`a` machined, `b` printed: datum's distinct-print rule), one purchased with 2 occurrences |
| `sub_assembly` split (`DATUM_FUSION_CALL_BYTES=8000`) | `product.fusion.data-1.ts` then `product.fusion.ts` in the active document: every measure equal to the inline run | — | the frozen envelope read back from the design's attributes |

The "poses FIXED" entries above are the runs before the joints (Phase 6): with joints every pose
follows the parameters (§3.2, the same examples re-run).

**Report labels.** Fusion lists the occurrences `addNewComponent` made before those
`addExistingComponent` made (the root of `sub_assembly`: `br:1`, `ISO 4762 M8x40:1`, `a:3` =
`cover`, then screws 2–4), so index paths would label `bodies` entries with the wrong member.
Every occurrence the script places carries the script's own id instead — an attribute
(`datum` / `occurrence`) on the native occurrence, set by `tag(oK, K)` right where it is placed,
numbered in placement order (`writer::occurrence_ids`, the same map that names the `o<id>`
variables) — and `MEMBERS` holds the paths of those ids, which the prelude's `occAt` matches in
the build script and in the separate parameters script alike. Checked in real Fusion (fourth
session, engine `Latest`): `sub_assembly` and `bolted_assembly` label all 7 / 4 bodies with their
member, each equal to `datum assembly -o`'s STEP body of that name (volume, area, centroid,
box); after the parameters scripts (`plate_d` 50; `plate_d` 50, `plate_height` 8) the same
members are found by tag (`bolted_assembly`: 15305.8394 mm³ per plate as before).

## 7. The IR → model lowering (`datum_param::lower`)

A parametric compile of a part function (`datum_core::param::compile_parametric`) and its
perturbation check (`check_bindings`) are lowered onto a `ParamModel`. The PART half is
`lower::cx` (the state) + `lower::part` (one part's shape tree); the assembly half
(components per distinct part, occurrences, connectors, the CLI) builds on it.

### 7.1 `LowerCx` — parameters, numbers, frozen bodies

- **Parameters** (`LowerCx::new`): each `ParamRecord` parameter becomes a `Parameter` — a
  free one its own leaf (declared dimension, the run's value as default; a value `fn main`
  computed for the emitted call says so in its comment, §3.1), a derived one its
  formula's expression; `structural` = the record's flag OR the report's. One whose default
  reads no parameter is free, however the default is written (`five() + 2mm`). A derived
  parameter whose formula is untracked has no model parameter (`W0911`). Every recorded
  decision with a condition is a `ModelGuard` (`structural` for range bounds / indices;
  `finish` derives the ranges); decisions made by untracked values cannot be checked
  (`W0912`, once). A decision on a `text_width` holds the width as a constant
  (`Sym::WithLetters`): the model draws the letters as they are. A report of another function, or one with internal errors
  (`E0902` / `E0903`), is refused (`E0910`).
- **Numbers** (`slot_expr`): `Tracked` → datum's expression carried node by node into the
  model's arena (its value at the default point checked bit for bit); `Const` / an
  `Untracked` number that never moved → a constant; a FROZEN number (it moved with a
  parameter, no expression says how) → a constant + a `FixedNumber` (one per number) and a
  field of ONE `W0901` per IR object (`check::frozen_diagnostics`: a located interface's
  frame numbers are one warning listing the fields and the parameters each group depends on;
  raised at `finish` for the frozen numbers the model holds; the per-number list is the
  report's `frozen`).
- **Frozen bodies** (`freeze`): the subtree built by the backend in the part's own frame
  (`geom::lower_shape_to`), described exactly (`describe_brep`), added as a body slot made
  by a `Frozen` feature whose `ignores` lists every free parameter a number under it reads
  or moved with; `W0910` names them (and why the subtree is frozen). A subtree frozen at
  several places is built and described once. A frozen body costs ~0.3–0.6 KB of script
  per planar face and 2–3 KB per swept B-spline face (a gear or thread 90–900 KB): beyond
  one MCP call (~30 KB) a script must be split (`targets::fusion::brep::frozen_body_chunks`;
  the parametric writer splits with `emit_calls`, §6).

### 7.2 `lower_part` — shape kinds

Every kind mirrors `datum_core::geom`'s own decomposition, so the model builds datum's
geometry (checked: §7.3). A shared subtree is lowered once per use; a part past 10 000
features is one frozen body.

| datum | model | |
| --- | --- | --- |
| `box` / `cylinder` / `cone` / `sphere` | `Primitive` | parametric |
| `revolve(w, h, a)` | rectangle (0, 0, w, h) on XZ, `Revolve` about Z | parametric |
| `revolve(profile, a, off)` | the profile on XZ at u = x + off (turned half a turn when it lies on the −X side, like the kernel), `Revolve` about Z | parametric |
| `extrude` | profile on XY, `Extrude` +height | parametric |
| `extrude(text_profile(…), h)` | the letters on XY in one or more sketches (`Sketch::letters`; at most 10 000 characters of numbers each, all letters of one shape in one sketch), an `Extrude` +height per sketch | height and every `move` parametric, the letters as they are at export (`W0910` names what they depend on); letters of a font file (Bézier curves) and letters that touch → frozen |
| `loft` | section k on XY offset by `height · k / (n − 1)`, `Loft` | parametric; the loft surface is the target's (below); polygon sections whose vertices lie at different fractions of their outlines → frozen (`loft_skin_differs`: Fusion lofts by arc length, datum vertex to vertex, FUSION.md §13.1) |
| `sweep(profile, arc_path(r, a))` | profile on XY + the exact arc (0, 0) → (r(1 − cos a/2), r sin a/2) → (r(1 − cos a), r sin a) on XZ, `Sweep` | parametric |
| `sweep` along a helix — a printed thread's groove | sweep along the helix (fixed NURBS pieces) with a guide rail (FUSION.md §1) | the helix fixed at export |
| `sweep` along a `segment_path` without transitions | the path cut into planar RUNS — level ground (lines and turns) or one vertical plane (lines and bends) — each in its own frame, from the origin along +X: profile on YZ (u = left, v = up), the exact lines and three-point arcs as one chain on XY / XZ, `Sweep`, `Move` turned about Z by the run's heading, `Move` to its start; then one `Combine` join. GUARDS hold the form (each a hair before the limit itself: 1e-4 mm, 0.001°): every length and radius positive, every angle with the sign it has at export, a turn under 360°, a grade under 89°, level ground where a turn follows a bend. NOT guarded: a parameter change that makes the path cross itself. datum refuses that solid (`E0496`), the export joins the runs that cross: export with `--set name=value` first to have datum check new values | parametric (verified by kernel replay, not yet run in Fusion) |
| `sweep` along a `segment_path` with a transition (a clothoid; also one that is 0 now but follows a parameter), or whose coordinates are too long for one sketch of a script (10 000 characters per run) | — | frozen |
| `sweep` along a `point_path`, a `sub_path` stretch (of a `segment_path` too — `rack_along`'s band) / any other helix | — | frozen |
| `move` / `rotate` | `Move` translate / rotate (a zero constant motion is dropped) | parametric (Fusion: the rotation axis is fixed at export) |
| `mirror` across an origin plane | `Mirror` | parametric (normal fixed) |
| `mirror` with another normal | — | frozen |
| `fillet` / `chamfer` | all edges | parametric |
| `fillet_edges` / `chamfer_edges` | `EdgeKey`s from datum's own §3 resolution (`geom::resolve_box_edge_tag` / `_between`): the box edge's MIDPOINT and direction, as expressions of the box; `edge_all` of an import = all edges | parametric, keys picked once by a timeline target |
| `shell` | `FaceKey`s (`geom::resolve_box_face_tag`): the face CENTROID and outward normal | parametric |
| `bore_hole(blank, d)` | `Hole` from the cutter's top (`z1 + m`) down `(z1 − z0) + 2m`, flat bottom, `m = max(1 mm, 0.1 (z1 − z0))`, `[z0, z1]` datum's on-axis interval (`history::shape_z_interval`) as expressions | parametric |
| `union` | its members' bodies, separate | parametric; a member placed by a connector → the whole part is frozen |
| `fuse` / `cut` / `intersect` | `Combine` join / cut / intersect | parametric; a `fuse` joins its members to the first that is one body; an operand that must be one body but is a group (a pattern, a union, a text), or a `fuse` of groups alone → that shape is frozen |
| `cut_opt` | decided as datum decides it (`lower_cut_opt`: the tool's removed volume / common volume): a hit is a cut; a miss is the base alone + a `FixedNumber` note | parametric |
| `linear_pattern` / `circular_pattern` | body `Pattern` along +Z / about Z over a full turn (the circular base first moved +X by the radius); the count a parametric integer | parametric |
| `spur_gear` / `helical_gear`, `import_*`, `pocket_to_fit`, `insertion_bevel`, `insertion_channel`, `swept_volume`, `fillet_in` / `chamfer_in`, a joint's mover / receiver | — | frozen (`W0910` gives the reason; `--explain-frozen` too, also without an ignored parameter). A helix sweep that is no printed thread: Fusion's sweep along a helix misses a large section (FUSION.md §1, §13.1). A printed thread is built from its own IR (its helix sweep, Fusion's booleans — within the 1e-4 mm surface tolerance, FUSION.md §12) |

Profiles (closed sketch curves):

| datum | model |
| --- | --- |
| `rect_profile(w, h)` | `Rect` corner (−w/2, −h/2) |
| `ellipse_profile(w,h)` | `Ellipse` with its exact center and both driving diameters in the sketch frame; native in extrude, revolve, arc sweep and ordinary loft. Fusion fixes which axis is major when the sketch is created. |
| `circle_profile(d)` | the EXACT `Circle` — datum's kernel builds the same exact circle (two half-circle edges, `geom::circle_outline`) |
| `rounded_rect_profile(w, h, r)` | the exact `Outline` (four lines, four quarter arcs; a stadium drops the sides its arcs meet across) — datum's kernel builds the same exact outline (`geom::rounded_rect_outline`) |
| `regular_profile(n, af)` | `Polygon` with datum's vertices (vertex 0 at +Y, circumradius `af / 2 / cos(π/n)`); the side count is built in (`FixedNumber` when it reads a parameter) |
| `outline_profile`, `sector_profile` | `Outline` with line and three-point arc segments. Sector coordinates follow both radii and angles. |
| `polygon_profile` | `Polygon`, wound counter-clockwise like datum (vertex 0 kept) |
| a builder outline | `Outline`: its lines and exact three-point arcs |
| `fillet_profile` of a polygon / rect / regular | `Outline`: each rounded corner the 2D fillet's exact tangent arc (tangent points `r / tan(α/2)` along both edges, the mid point on the bisector pinning it); the rounded corners are checked against datum's `fillet_corners` |
| `offset_profile` of a polygon / rect / regular, or of a fillet of one | `Outline`: the MITRED offset polygon rounded with `r ± d` per corner (`|d|` where the moved edges part, none where a round is consumed) — exactly the kernel's `GeomAbs_Arc` offset; an edge that vanishes → frozen |
| `offset_profile` of a circle / rounded rect | the concentric circle / the grown rounded rectangle |
| an offset of a builder outline / of an offset | frozen |
| `text_profile` | `Sketch::letters` (§2), in an `extrude` only |

Not added to the model: an offset curve, a profile fillet and a regular polygon were
planned as model curves (FUSION.md §4.2 has the recipes). They are not needed: every one is
an exact `Polygon` / `Outline` of expressions, and Fusion's `sketch.offset` would mitre a
polygon's convex corners where datum's offset rounds them.

### 7.3 Equivalence (`crates/datum-occt/tests/param_lower.rs`)

Every configurable function of every example, accepted golden fixture and Fusion
acceptance source that builds a solid is lowered on the OCCT backend: 88 parts (64 fully
parametric), 271 features, 24 frozen bodies. The test holds:

- every IR number the model carries to the re-compiled IR at the default point and at
  every point `check_bindings` moved a parameter to (603 numbers, 1e-9);
- determinism (lowered twice: the same model and diagnostics) and that the Fusion writer
  emits every model;
- the REPLAYED model (`replay::check_against_datum`) against datum's build of the part at
  the default point and at a point moving every parameter the model follows: volume, area,
  tight box, centroid within 1e-6 relative (126 comparisons).

No construct has an allowance: a `circle_profile` is the exact circle and a
`rounded_rect_profile` its exact lines and quarter arcs in datum's kernel and in the model
alike, so their extrudes, sweeps, revolves and lofts (a loft through a circle section
included: `examples/loft_transition.datum`, `tests/acceptance/loft.datum`) agree within the
same 1e-6. No example uses a rounded rectangle parametrically, so
`a_rounded_rect_profile_lowers_to_the_exact_outline_datum_builds` checks it inline (an
extrude, a stadium, an offset, a revolve and an arc sweep; at the default and a moved point).
Nor does one sweep along a `segment_path`: `a_segment_path_sweep_replays_datums_solid` checks a
level, a right-turning, a vertical and a mixed path at the default and at a far point.

### 7.4 Real-Fusion acceptance of lowered examples (engine `Latest` 2706)

The lowered models of four examples (`param_lower.rs`
`write_the_lowered_fusion_acceptance_scripts`, `DATUM_FUSION_OUT=<dir>`, comment lines
stripped) were run with `MCP.ExecuteTypeScript`, exported with `MCP.IO` (STEP), downloaded
into a new empty directory and measured with `datum inspect` against datum's STEP of the
same part; then the `.set.ts` script changed parameters in the open document and datum was
built at the same values. Δ = Fusion vs datum (`datum inspect`'s 4 decimals).

| Case (example :: function) | Lowered features | default: volume / area | changed: volume / area | topology |
| --- | --- | --- | --- | --- |
| `bushing.datum :: bushing` | cylinder, `bore_hole` → Hole | 3166.7254 / 1583.3627: Δ 0 / 0 | outer_d 24, bore_d 10, height 15: Δ 0 / 0 | 4 faces (2 plane, 2 cylinder), 6 edges, equal |
| `circular_pattern.datum :: boss_circle` | cylinder, arm move, circular body pattern | 6 bodies, each Δ 0 / 0, centroids equal | count 6 → 8, radius 30: 8 bodies, Δ 0, centroids equal | equal |
| `fillet_edges_box.datum :: rounded_uprights` | box, fillet by 4 box edge keys | 29570.7963 / 5985.3982: Δ 0 / 0 | width 60, radius 4: Δ 0 / 0 | 10 faces (6 plane, 4 cylinder), 24 edges, equal |
| `profiles_trig_mirror.datum :: right_cleat` | polygon + `fillet_profile` outline, extrude, cylinder intersect, `offset_profile` of the fillet (rounds consumed → mitred polygon) cut, rotated bore cut, `cut_opt` notch | 19942.8023 / 6171.2647: Δ 0 / +1e-4 | lean 15°, r 4, depth 18: Δ −1e-4 / +1e-4 | 18 faces (14 plane, 4 cylinder), 45 edges, equal |

Two writer findings fixed on the way: a three-point arc dimensioned by its radius with its
two end points pinned left Fusion two arcs — it took the major arc of a 90° profile fillet
(the lowering's arcs now carry no radius: three pinned points); and `chain()` drew its
points 1 %·k off target, so with ~20 points an arc turned the other way and its pins
over-constrained the sketch — chains now draw 0.1 %·k off (`jitc`; the sweep golden still
builds the exact torus, re-run in the same session).

## 8. The replay check (CI, no CAD program)

`datum_param::replay::replay` builds a model through any `GeometryBackend` at a parameter
point — every component in its own frame, feature by feature, then every occurrence at its
composed pose — and `replay::compare_with_datum` checks it against datum's own build of the
source at the same pins (`compile_parametric` run as the build runs it, §3.1, the pins as
`--set`; the
mapping names each component's part-root `ShapeId`, optionally each occurrence's member):
volume, area, tight box and centroid within `1e-6` relative, on the same backend.
`crates/datum-occt/tests/param_replay.rs` runs it for every golden model at the default and
the acceptance's changed point: all reproduce datum (worst `1.3e-8`, the sweep's tight box;
every volume and area `5e-16`). A construct the backend cannot build is a `ReplayError::Feature` naming `component/feature` (a sweep along a
chain with a corner or a spline, a loft section with holes, a body op on a pattern's group). The
backend selects keyed edges / faces by centre of mass: an `EdgeKey.point` must be its edge's
midpoint, a `FaceKey.point` its face's centroid.

The sweep / loft deviations of §6 were datum's former `circle_profile`, not the kernels:
it was the inscribed 64-gon, the model's `Circle` an exact circle — replayed with exact
circles through OCCT itself, the golden sweep and loft deviated from that datum exactly as
Fusion did (+0.161 %; +1.934 % / +3.293 %). datum now builds the exact circle (the same two
half arcs the replay builds, `geom::circle_outline`), and the golden sweep and loft
reproduce it like every other case.
