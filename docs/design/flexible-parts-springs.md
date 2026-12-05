# Flexible parts: springs between located interfaces

Design proposal, 2026-12-01. Implementation order is compression and motion, then statics, then the
remaining metal springs and seals, then printed springs and flexures. This extends buildability
(VISION.md, Pillar 6) with force and strain proofs and puts spring specifications in the BOM (Pillar 3).
Vendor catalogs, cables, hoses, belts, dynamics, fatigue life and elastomer sealing pressure are outside
this design.

## 1. Surface language

A spring is an immutable specification. Each application creates one physical force element scoped to
the emitted assembly that contains its endpoints. Rigid connectors place the parts. Applying a spring
adds zero rigid constraints and never connects a disconnected graph. `flexure_joint` adds a kinematic
edge, an elastic element and a one-piece print group. Like panel nuts, the elements have independent
identities in export, collision, mounting and BOM. Emits and assembly members keep their existing
geometric types.

Use ordinary positional calls and `let`, `provide` and `emit` as in LANGUAGE.md §§0, 2.3 and 9. `Face`
operands must be the results of located `provide` or unambiguous references to those interfaces.
Signatures can be any existing record type. `Dir` below is shorthand in this document for `(Count,
Count, Count)`. All named scalar types use the existing mm–t–s units. Add `RotationalStiffness` (Torque
/ Angle, N·mm/rad) as a named dimension without a new literal suffix.

| Phase | Form and types | Result and meaning |
|---|---|---|
| 1 | `compression_spring(d: Length, D: Length, L0: Length, n: Count, wire: Material)` | `Spring`. Cold coiled, right hand, closed and ground ends. |
| 1 | `spring(a: Face, b: Face, s: Spring [, guide: SpringGuide])` | `SpringSite`. Axial compression in phase 1. Adds axial extension, disc, wave and printed-coil kinds in phase 3. |
| 1 | `wire_tensile_strength(wire: Material, d: Length)` | `Stress`. Tabulated design minimum for the two wire materials. |
| 1 | `spring_rod(guide: Face, max_play: Length)` / `spring_bore(guide: Face, max_play: Length)` | `SpringGuide`. Located cylindrical feature with a measured working span. `max_play` is a radial distance. |
| 1 | `spring_force(site: SpringSite)` | `Force`, axial or leaf load magnitude at each applicable emitted pose. Obligation-only. |
| 2 | `spring_stop(support: Face, hit: Face)` | `StopSite`. Unilateral frictionless contact. |
| 2 | `load(site: Face, f: (Force, Force, Force) [, m: (Torque, Torque, Torque)])` | `Unit`. Dead load at the located origin, vector components in the emit's ground axes. Optional couple about that origin. |
| 2 | `stop_reaction(site: StopSite)` | `Force`, compressive normal reaction. Zero at a certified open stop. Obligation-only. |
| 2 | `drive_force(a: Face, b: Face)` / `drive_torque(a: Face, b: Face)` | `Force` / `Torque`, signed effort to hold an existing `at` on the named rail/slide or pivot. Positive in the joint's positive direction. Obligation-only. |
| 3 | `extension_spring(d: Length, D: Length, n_body: Count, F0: Force, bend_r: Length, wire: Material)` | `Spring`. Close-wound body and two full machine hooks. Apply using `spring(a,b,s)` with pin-bearing seats. |
| 3 | `torsion_spring(d: Length, D: Length, n: Count, leg_a: Length, leg_b: Length, wire: Material)` | `Spring`. Round wire, tangential legs, loaded in its winding direction. |
| 3 | `torsion_on(axle: Face, hub: Face, leg_a: Face, leg_b: Face, s: Spring, wind0: Angle [, guide: SpringGuide])` | `SpringSite`. Uses the named existing pivot's signed coordinate. Leg ports identify measured retaining slots. |
| 3 | `spring_torque(site: SpringSite)` | `Torque`, magnitude of the torsion spring or hinge's elastic moment. Obligation-only. |
| 3 | `spring_strip(e: Stress, nu: Dimensionless, proof: Stress)` | `SpringStrip`. Disc/wave stock with `e>0`, `−1<nu<0.5` and positive minimum 0.2% proof stress of formed stock. |
| 3 | `disc_spring(od: Length, id: Length, t: Length, cone_h: Length, stock: SpringStrip)` | `Spring`. One constant-thickness disc without contact flats. |
| 3 | `wave_spring(D: Length, b: Length, t: Length, L0: Length, waves: Count, gap: Angle, stock: SpringStrip)` | `Spring`. Single-turn gap-type flat wire. |
| 3 | `o_ring(id: Length, cord: Length)` | `Spring`. Geometry-only seal. |
| 3 | `o_ring_gland(floor: Face, lid: Face, s: Spring, inner_wall_d: Length, width: Length, swell: Dimensionless)` | `SpringSite`. Static rectangular axial face gland. Swell is maximum fractional volume increase in service. |
| 3 | `printed_leaf(length: Length, width: Length, thickness: Length, root_overlap: Length, nose_r: Length)` | `Solid`. Relaxed cantilever with an embedded root and rounded tip. Place it with `move` / `rotate`, then fuse it into the host. |
| 3 | `leaf_between(placed_leaf: Solid, pad: Face)` | `SpringSite`. Binds the placed feature in its host to B’s located sliding contact pad. |
| 3 | `printed_coil(D: Length, b: Length, t: Length, L0: Length, n: Count, filament: Material, print_up: Dir)` | `Spring`. Rectangular wire and squared contact ends. Apply using `spring`. |
| 3 | `living_hinge(length: Length, width: Length, thickness: Length, filament: Material)` | `Spring`. Constant-section web builder whose root features are generated at the two hinge frames. |
| 3 | `spring_fem(site: SpringSite)` | `Unit`. Requests a linear FEM cross-check of a printed application. |
| 3 | `flexure_joint(a: Face, b: Face, s: Spring, lo: Angle, hi: Angle [, at: Angle])` | `SpringSite`. Adds a ranged one-angle joint and its elastic moment. Declares A, B and the web one print. |

`Spring` fields are read-only and kind-checked, following the retained-joint builder pattern.
Compression and printed coil expose `free_length`, `solid_length`, `min_length`, `outer_d`, `inner_d`
(Length), `rate` (Stiffness), and `active_coils` (Count). Extension exposes `free_length`, `outer_d`,
`inner_d`, `rate`, `active_coils`, and `initial_tension` (Force). Extension `active_coils` is `n_eff`.
Disc/wave expose the axial fields except `active_coils`. Disc `rate` is the tangent at zero deflection.
Torsion exposes `angular_rate` (RotationalStiffness), `inner_d`, `outer_d`, `active_coils`. Hinge
exposes `length` and `angular_rate`. Ring exposes `inner_d` (free ID) and `cord` (Length). Dimensions
here describe the relaxed body. `SpringGuide`, `SpringStrip`, `SpringSite` and `StopSite` are opaque. A
statically known wrong field uses the existing unknown-field diagnostic. If a function takes an abstract
`Spring`, check the concrete kind at evaluation before reading its fields or applying it.

The metrics keep `obligation(metric(site) >= threshold, process)` and its existing one-metric comparison
rules. Evaluate over matching emitted poses with the worst verdict. Print pose value, certified range
extrema, their coordinates or interval, and bearing/clearance/strength verdicts on the site row. A
motion-driving `at` remains exact at build time. Different load cases use separate emitted assemblies,
built through the same author function with different arguments.

### Phase 1: a captured coil under a fixed cap

```datum
struct Seat { d: Length }

fn main() {
    process fdm;
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin);
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let cap = cut(box(48mm, 24mm, 4mm), hole);
    let deck = move(cylinder(1mm, 1mm, datum_z()), 44mm, 12mm, 36mm);
    let top = move(cylinder(1mm, 1mm, datum_z()), 44mm, 12mm, 0mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, top));
    let a = provide(base.spring_seat, Seat { d: 18mm }, pin);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, hole);
    let rod = provide(base.spring_guide, Seat { d: 13mm }, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    let bias = spring(a, b, coil, spring_rod(rod, 0.7mm));
    obligation(spring_force(bias) >= 39N, fdm);
    emit assembly(base, cap);
}
```

### Phase 2: a plunger closing against a stop

```datum
struct Seat { d: Length }

fn plunger(press: Force) -> Part {
    let key = move(box(6mm, 6mm, 40mm), 37mm, 9mm, 4mm);
    let stop_lo = move(box(12mm, 12mm, 2mm), 34mm, 6mm, 30mm);
    let pin = move(cylinder(13mm, 42mm, datum_z()), 12mm, 12mm, 4mm);
    let base = fuse(box(50mm, 24mm, 4mm), key, stop_lo, pin);
    let way = move(box(7mm, 7mm, 4mm), 36.5mm, 8.5mm, 0mm);
    let clearance_hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let moving = cut(cut(box(50mm, 24mm, 4mm), way), clearance_hole);
    let cap = move(box(12mm, 12mm, 4mm), 34mm, 6mm, 0mm);
    let rail_origin = move(cylinder(13mm, 14mm, datum_z()), 12mm, 12mm, 32mm);
    let g = provide(base.way, Seat { d: 13mm }, rail_origin);
    let c = provide(moving.way, Seat { d: 13.6mm }, clearance_hole);
    rail(g, c, 0mm, 8mm);
    let cap_seat = move(cylinder(1mm, 1mm, datum_z()), 40mm, 12mm, 0mm);
    let key_end = move(cylinder(1mm, 1mm, datum_z()), 40mm, 12mm, 44mm);
    glue(provide(base.cap, Seat { d: 1mm }, key_end), provide(cap.mount, Seat { d: 1mm }, cap_seat));
    let lower = move(cylinder(1mm, 1mm, datum_z()), 35mm, 12mm, 32mm);
    let lower_hit = move(cylinder(1mm, 1mm, datum_z()), 35mm, 12mm, 0mm);
    spring_stop(provide(base.stop, Seat { d: 1mm }, lower), provide(moving.bottom, Seat { d: 1mm }, lower_hit));
    let upper = rotate(move(cylinder(1mm, 1mm, datum_z()), 35mm, 12mm, 0mm), 1, 0, 0, 180deg);
    let upper_face = move(upper, 0mm, 24mm, 0mm);
    let upper_hit = move(upper_face, 0mm, 0mm, 4mm);
    let stop = spring_stop(provide(cap.stop, Seat { d: 1mm }, upper_face), provide(moving.top, Seat { d: 1mm }, upper_hit));
    let a = provide(base.bias, Seat { d: 18mm }, pin);
    let b = provide(moving.bias, Seat { d: 18mm }, clearance_hole);
    let guide = provide(base.guide, Seat { d: 13mm }, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil, spring_rod(guide, 0.7mm));
    load(c, (0N, 0N, -press));
    obligation(stop_reaction(stop) >= 3N, fdm);
    return assembly(base, moving, cap);
}

fn main() {
    process fdm;
    emit plunger(10N);
}
```

At `10N` the stop carries 3.265 N. For an interior-equilibrium fixture use `20N` and an obligation for
zero stop reaction. The round pin and bore locate the rail and give the finished-geometry check
an axial engagement span. The square key keeps the carriage from rotating.

### Phase 3: an integral printed leaf under a sliding contact pad

```datum
struct Seat { d: Length }

fn main() {
    process fdm;
    let foot = box(8mm, 20mm, 6mm);
    let side = move(box(34mm, 4mm, 1mm), 8mm, 0mm, 0mm);
    let leaf = move(printed_leaf(30mm, 8mm, 1.2mm, 4mm, 1.5mm), 8mm, 10mm, 3mm);
    let base = fuse(foot, side, leaf);
    base.material = petg;
    base.print_up = (0, 0, 1);
    let arm = box(8mm, 14mm, 2mm);
    let stand = move(box(8mm, 4mm, 2.5mm), 0mm, 0mm, -2.5mm);
    let pad = fuse(arm, stand);
    let mount = move(cylinder(1mm, 1mm, datum_z()), 35mm, 2mm, 1mm);
    let shoe = move(cylinder(1mm, 1mm, datum_z()), 1mm, 2mm, -2.5mm);
    glue(provide(base.post, Seat { d: 1mm }, mount), provide(pad.post, Seat { d: 1mm }, shoe));
    let tip = move(cylinder(1mm, 1mm, datum_z()), 4mm, 10mm, 0mm);
    let bias = leaf_between(leaf, provide(pad.tip, Seat { d: 3mm }, tip));
    obligation(spring_force(bias) >= 0.1N, fdm);
    emit assembly(base, pad);
}
```

The pad face at world `Z=3.5 mm` bends the 1.5 mm tip crown down by 1 mm from the relaxed base print.

### Phase 3: a living hinge printed in one piece

```datum
struct WebEnd { w: Length }

fn main() {
    process fdm;
    let a = move(box(10mm, 10mm, 8mm), -10mm, -5mm, 0mm);
    let b = move(box(10mm, 10mm, 8mm), 0mm, -5mm, 0mm);
    a.material = petg;
    b.material = petg;
    let end = move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, 4mm);
    let web = living_hinge(12mm, 8mm, 1mm, petg);
    let joint = flexure_joint(provide(a.web, WebEnd { w: 8mm }, end),
                              provide(b.web, WebEnd { w: 8mm }, end), web, 0deg, 10deg, 10deg);
    obligation(spring_torque(joint) >= 14N * 1mm, fdm);
    emit assembly(a, b);
}
```

The assembly displays the 10° pose. The two rigid members and the straight web make one connected print
at 0°. `flexure_joint` is the print-group declaration.

## 2. IR and compiler hooks

Use typed IDs, append-only vectors and source spans. Numeric fields use canonical units. The forms use
existing call grammar and geometry primitives.

```rust
// datum-core/src/spring.rs, beside the mechanical model code
struct SpringId(usize);
struct SpringSiteId(usize);
struct StopSiteId(usize);
struct MaterialId(usize); // stable index into material::MATERIALS
struct PartFrame { interface: usize, span: Span }
enum SpringEnd { Located(PartFrame), Leaf(ShapeId) } // placed feature
struct LeafFeature { root: ShapeId, spring: SpringId, span: Span }
struct Wire { d: f64, mean_d: f64, material: MaterialId }
struct Strip { e: f64, nu: f64, rp02: f64 }
struct Print { material: MaterialId, print_up: [f64; 3] }
enum GuideKind { Rod, Bore }
struct SpringGuide { kind: GuideKind, frame: PartFrame, max_play: f64 }
struct SpringSpec { kind: SpringKind, span: Span }
enum SpringKind {
    Compression { wire: Wire, free: f64, active: f64 },
    Extension { wire: Wire, body_turns: f64, initial: f64, bend_r: f64 },
    Torsion { wire: Wire, active: f64, legs: [f64; 2] },
    Disc { od: f64, id: f64, t: f64, cone_h: f64, stock: Strip },
    Wave { mean_d: f64, width: f64, t: f64, free: f64, waves: u16, gap: f64, stock: Strip },
    Ring { id: f64, cord: f64 },
    Leaf { len: f64, width: f64, t: f64, root_overlap: f64, nose_r: f64 },
    PrintedCoil { mean_d: f64, width: f64, t: f64, free: f64, active: f64, print: Print },
    Hinge { len: f64, width: f64, t: f64, material: MaterialId },
}
struct SpringSite {
    spring: SpringId, a: SpringEnd, b: PartFrame, mount: SpringMount,
    print_practice: Option<FdmSettings>, span: Span,
}
enum SpringMount {
    Axial { guide: Option<SpringGuide> },
    Pivot { legs: [PartFrame; 2], wind_at_zero: f64, guide: Option<SpringGuide> },
    Leaf,
    Flexure { joint: usize },
    Gland { inner_wall_d: f64, width: f64, swell: f64 },
}
struct SpringStop { support: PartFrame, hit: PartFrame, span: Span }
struct AppliedLoad { site: PartFrame, force: [f64; 3], couple: [f64; 3], span: Span }
```

`Design` (`ir.rs`) gains `springs: Vec<SpringSpec>`, `spring_sites: Vec<SpringSite>`, `spring_stops:
Vec<SpringStop>`, `applied_loads: Vec<AppliedLoad>`, and in P3 `leaf_features: Vec<LeafFeature>` and
`fem_springs: Vec<SpringSiteId>`. Reuse actual resolved process record types from `process.rs`. Add
metric variants `SpringForce(id)`, `SpringTorque(id)`, `StopReaction(id)`, `DriveForce(a,b)`,
`DriveTorque(a,b)` to `Metric`. P3 adds `ConnectorKind::Flexure { joint: usize }` and `MechKind::Flexure
{ site: SpringSiteId }`, using one `Angle` coordinate, `range` and `at`. Resolve `SpringMount::Flexure`
to a print group of two member occurrences in each emit. Its site adds no second edge. Stable
kind/parameter equality uses numeric payloads with finite canonical zero, never display strings or
spans.

- **Parse → typeck → eval.** `pipeline::compile_path` uses the ordinary parse path. Extend
  `types::Type`, `typeck::builtin` / `check_call_args`, and opaque field typing. Extend `eval::Value`
  and `eval_call` with builder/application variants, metric extraction and validation. Charge table rows
  before append and geometry sampling before allocation. Spec construction validates dimensions, wire
  and material bounds and derived values before registration. `E0300` remains the fuel limit.
- **Check and placement.** `check::check_design` calls `mechanism::check_diagnostics` and the new site
  checker per emit. Resolve `assembly::build_graph_for` owners with `interface_owner` and
  `interface_member_frame`. Use `assembly::solve` / `walk_with` and `world_interface_frame` for poses.
  Each site resolves to distinct placed members, all guides and legs to the same emit, and each
  torsion/drive selector to one connector. For `Leaf`, trace the placed feature through its rigid
  transforms and material-in-host history, as `joint::placed_joint_frame` and `joint_tension` do for
  retained joints. Reject a tool-only, ambiguous or multiply applied feature. Reject an overlapping
  flexure print group or an emit containing only one of its members. Other elements may have a root
  holding only one endpoint if another root holds both. Every site needs a complete root. Reuse
  `Design::scoped_to`'s stable IDs and report a site once per complete root.
- **Pose result.** Add a derived `spring_pose.rs` module with `ElementPose { site, mount_frames,
  deformation, effort, local_wrenches, contacts, envelope, proof }`. `Deformation` is axial, angular,
  leaf or gland. `Effort` is `Force(f64)`, `Torque(f64)` or `GeometryOnly`. Each kind supplies its pose
  measure and derivative, force law, proof margins, bounds on change between samples, contact patches,
  and `pose_geometry` into existing shape/profile/path arenas. The motion certificates in §3 use the
  bounded local primitives in `envelope`. Both geometry outputs use the pose record in scoped scratch
  geometry ordered by site/member index.
- **Analysis.** Use `assembly::loose_parts` and `retention::prove_retention` for the usual rigid
  constraints plus the Phase 2 stop claims below. `motion_check::placements_at` and `check_motion`
  consume each pose's spring result. `assembly_collision::check_collisions_with` and
  `motion_check::check_pairs` receive spring–member, spring–hardware and spring–spring pairs. Keep
  independent element handles for checks, and use the rigid-only host view for an integral leaf.
  `discharge::discharge_with` uses the reconstructed working member for a clearance operand on A. Extend
  `insertion::solve_order_located_on` / `mounting::instructions` with verified hardware actions, using
  the same contact patches and force law.
- **Discharge and CLI.** `discharge::discharge_with` and `discharge_one` measure the new `Metric`s
  against their resolved scope and report normal `D0001`–`D0003`. CLI `assemble_deliverable` prints
  spring/stop/drive rows in source order after normal joint rows. `pre_write_gate` aggregates applicable
  spring verdicts even when `Design::joints` is empty.
  `run_build`/`run_verify`/`run_export`/`run_assembly` and Fusion's `param_export::run` share the
  per-root report. `run_bom` uses `Bom::of` and `run_simulate --motion` routes to the certified spring
  sweep. `check` is kernel-free and reports proven bad declared or posed inputs. The assembly and
  pre-write proof also require geometric and continuous-motion evidence. Hard failure exits 1 before
  writing, indeterminate exits 3 with the existing explicit override semantics. `--no-check-obligations`
  can skip author obligations only. `check` and `build` without an output keep their current static
  meaning.

`Design::Debug` emits the additions only when nonempty. Code paths fast-return for empty
spring/stop/load vectors. Include the fields in existing proof-cache keys and skip the new contribution
to the key on legacy designs. Review geometry compound cacheability, scoped lowering, and IR walkers
that enumerate `Metric` exhaustively. Use `Vec` and ordered maps, bounded loops, finite checks, and
localized diagnostics. No unchecked indexing, panic or unwrap on new production paths. Check the
original CLI, IR, STEP, BOM and Fusion snapshots byte for byte.

## 3. Seats, motion and mounting

- **Axial frames.** `u = a.+Z`, `r = p_b − p_a`, `L = dot(r,u)`, require `L > 0`, lateral error `|r −
  Lu| ≤ 0.025 mm` and `angle(a.+Z,b.+Z) ≤ 0.1°`. A points out of its material, B into its material, as
  in §9.1. Twist is immaterial for axisymmetric seat planes, but ground ends and hooks have a
  deterministic clocking from a's +X. Use these same explicit tolerances in the pose, guide and contact
  reports. They measure model alignment. Wire diameter tolerances and explicit running clearances apply
  separately. For compression require `L ≤ L0 − 0.025 mm` in operation so a zero-load spring cannot
  certify preload. `L0` itself is valid during installation.
- **Contact.** Measure each finished bearing plane within 0.025 mm of its locator. In Phase 1 the
  signed offsets are rigid in their respective seat members. The spring uses the finished planes for
  its working length, load, clearances, installation and exported geometry. Require material
  behind the plane and usable contact area (positive area for flat pads, verified contact locus for
  designed edges/round tips). For collision, mask only each intended local patch within a 0.025 mm plane
  slab, or the localized pin/hook or integral root interface. Test the rest of each seat's member. For
  an envelope rejection at a terminal slice, verify against the exact pose solid there before declaring
  a seat collision. Guide contacts never acquire a collision exemption. An unmeasurable support or
  clearance is indeterminate.
- **Guides.** Rod/bore locators identify actual finished coaxial cylindrical spans on one of the seats'
  rigid clusters. Measure radius/extent and interruptions on the finished body. For buckling credit the
  guide must cover the active coils throughout the operating range. Trace nominal locator size with
  `mechanism::locator_diameter` and `engaged_span`, then measure (a locator alone is a claim). Compute
  the minimum rod gap `(ID_min − rod_OD_max)/2` and bore gap `(bore_ID_min − OD_max)/2`, after
  subtracting axis drift and tilt over the overlap. Require process running clearance and upper-bound
  the largest gap by `max_play`. For guided buckling screening also limit `max_play ≤ d/2` [estimated].
  Inflate the opposite/free boundary of the tube by the allowed lateral drift. At a proven cylindrical
  guide, the guide-side bound may terminate at its actual surface if it is continuous and encloses the
  swept active span. Nominal fit still needs positive running clearance and intrusion by any other
  feature fails. Report guided axial screening with the assumed bow bound. The guide fit proof covers
  geometry. The force law omits side friction and local wire damage. Plain seats use preload and can add
  pocket capture when needed.
- **Continuous range.** Reuse `motion_check::placements_at`, `refine`, `interval_travel` and `certify`.
  The 17 starting samples, 0.25 mm refinement target and existing caps stay in place. Corner chords
  guide refinement. For certification, pose the midpoint and use `travel_bound`'s screw-arc correction.
  `interval_travel` compares the sum of those two half travels with the whole. `certify` bisects
  unresolved segments under the existing depth and sample budgets. A spring may use the result as a bound only
  where the kinematics justify it (e.g. a direct slide or pivot with other drivers fixed). A measured
  midpoint can miss multiple reversals. An untraced passive loop or equilibrium branch needs a
  conservative travel bound from its mechanism or gets `W0830`.
- **Propagate travel through the spring law.** Put the marker origin and axis in B's bounding box and
  bound their relative travel in A's frame. If `T` bounds B origin travel across the segment, the axial
  projection `L(q)` lies in `[min(L_a,L_b)−T,max(L_a,L_b)+T]`. A direct slide gives the exact endpoint
  extrema. The radial offset changes by at most `T`, and the angle between axes is bounded using
  certified rotation travel (or the travel of both ends of a unit axis marker). For compression, bound
  `F=k*(L0−L)` and corrected stress at the extremes, and bound `L` and the guide gaps with the same
  margins. Linear force varies by at most `k*T`. For angular and leaf springs apply the same bound to
  angle or pad height. For nonlinear laws, evaluate bounded extrema on the resulting scalar range,
  including any interior stationary points. A sample can prove failure, and a bound that straddles a
  limit triggers refinement.
- **Moving clearance.** In each pair's relative frame add travel of the spring's local frame to its
  envelope's change across the segment. For a compression tube that extra travel is at most `T +
  sup(|dD/dL|)*T/2` for fixed wire diameter and a fixed worst-case guide allowance. Sum both
  contributions for a spring–spring pair. The existing `x+y>travel` gap test applies when this is a
  cumulative travel bound. A single enclosing interval envelope may also prove separation against
  conservatively swept obstacles. Reuse contact splits only for a proven bearing or root interface. A
  deformed volume needs its own bound before using the rigid overlap-growth test.
- **Sweep coverage.** Existing single-driver sweeps can certify a spring margin or pair if the other
  coordinates are fixed, follow that driver with bounded travel, or provably cannot affect that
  measurement. Varying several independent coordinates in isolation leaves combined effects `W0830`
  unless a shared bound covers them. Sampled `moved_with` does not prove independence. An unswept free
  pivot or `ride` also needs a proof of invariance or a certified travel bound. Report `W0830` with the
  unresolved interaction and driver span when the existing sweep runs out of evidence or budget.
- **Mounting.** Insert a relaxed coil on the first seat while the closing member is absent or withdrawn,
  prove approach and guide entry, then close toward the second seat under compression. Use the actual
  mounting direction, free space and the final travel allowed by that insertion manoeuvre, independently
  of operational preload. Prove the transient geometry, force and strength/coil-bind limits. Release any
  temporary hold only after the closure is mechanically secured. Capture insertion location, compression
  stroke, applied effort, state of temporary holds and release in the verified order. Consider the
  spring during subsequent actions and obstacles including hardware. Hooks need a hook-on path, torsion
  springs a leg-capture/wind path, and a ring needs groove insertion followed by lid squeeze. A leaf
  arrives fused to its host. Check the host's approach with the relaxed leaf, then check bending during
  pad closure. A flexure group arrives pre-joined at θ=0. Move both halves as one incoming print through
  the insertion search, permitting a hinge bend through a verified manoeuvre. Sweep both halves and the
  web through that manoeuvre with strain checks. After seating, retain the two-member working graph.
  Check obstruction and achievable order with those paths. Fail a proved obstruction or return
  indeterminate when the planner cannot bound a transition. Hand force is a reported requirement, with
  tool choice outside scope.

## 4. Mechanics and numeric acceptance fixtures

Numbers below are canonical. Unless a published fixture is named, goldens use datum inputs and the
listed equations. Unit tests use the stated inputs and compare to the unrounded calculation with `1e-5`
relative tolerance (or half the last shown decimal if larger). `[derived]` means calculated from cited
inputs. `[estimated]` marks an approximation or datum's engineering limit. Strength screening covers
static/quasi-static operation at room temperature. It does not claim cycle life or adequacy at elevated
temperatures.

### 4.1 Round-wire compression (Phase 1)

- **Stock.** Add `spring_wire_dh` for EN 10270-1:2024 patented cold-drawn DH and `spring_wire_14310` for
  EN 10270-3:2011 1.4310 in the NS strength class. Store `E`, `G`, density and wire diameter-band minima
  `Rm(d)` and maximum diameter `d_max(d)` in `material.rs`. Use standard intervals (lower open, upper
  closed) with no regression fit or extrapolation. For DH use Table 3, for NS use Table 2 (strength) and
  Table 5 (diameter tolerance, coil/spool class T12). Confirm against the pinned editions when
  transcribing and test endpoints. Store measured/tabulated moduli separately from the table function
  (`material.shear_modulus: Stress` and `wire_tensile_strength(material,d): Stress` for these wires).
  For the proof use the tabulated minimum with zero credit for strengthening by processing. Keep the
  default optimizer material candidates and legacy diagnostic listings byte-stable. Only explicit wire
  selections use the new stock records. [DH standard, Table
  3](https://ecommerce.sist.si/catalog/standards/cen/bb953ab0-de83-4cae-be61-564db52cb8f8/en-10270-1-2024),
  [DH supplier strength data](https://stahlbecker.com/en/tabellenanzeige?TableId=4527), [DH supplier
  tolerances](https://stahlbecker.com/en/tabellenanzeige?TableId=4526), [1.4310 supplier strength
  data](https://stahlbecker.de/en/tabellenanzeige?TableId=4522), [EN 10270-3
  §4.10.1](https://www.iteh.eu/catalog/standards/cen/d2acca79-33ca-469a-aef3-7163ae76c3cc/en-10270-3-2011).
- **Parameters.** At 20 °C, use DH `E=206000`, `G=81500 MPa`, `ρ=7.85 g/cm³`. For 1.4310, use
  `E=185000`, `G=70000 MPa`, `ρ=7.9 g/cm³` (datasheet design values). Keep these separate from stock
  used for discs and wave springs. Require finite positive inputs, `d≤20`, supported diameter band,
  `n≥2` (fractional active turns allowed), `4≤w=D/d≤20` and a free length above the working minimum.
  Report spring index and each material source in MATERIALS.md. [EN 13906-1:2013, Table 1 and
  §§8–10](https://cdn.standards.iteh.ai/samples/38074/dc919140f4c049d693d94831cb248018/SIST-EN-13906-1-2014.pdf),
  [Gutekunst, design moduli](https://blog.federnshop.com/en/design-of-metal-springs-part-1-basics/),
  [SCHERDEL, 1.4310 NS
  density](https://federfibel.scherdel.com/English/50_Werkstoffe/D_1.4310NS_DIN.htm).
- **Rate, bind, strength.** `[derived]` `nt=n+2`, `Lc=nt*d_max`, `Sa=n*(0.0015*D²/d+0.1*d)`,
  `Lmin=Lc+Sa`, `k=G*d⁴/(8*D³*n)`, `x=L0−L`, `F=k*x`. Nominal free OD/ID are `D±d`. Force acts on B
  along `+u` and A along `−u`. `τ=8*F*D/(π*d³)`, `K=(w+0.5)/(w−0.75)`, `τcorr=K*τ`. Check corrected
  operating stress at maximum deflection against `0.45*Rm` for DH and `0.40*Rm` for NS [estimated
  conservative operating limits]. Separately check theoretical nominal solid stress `τ(k*(L0−Lc))`
  against the cold-coiled screening limit `0.56*Rm` or a smaller wire-specific limit documented for the
  selected wire condition. The operating correction and limits are datum's screening policy. EN §9.9
  specifies a larger gap allowance for dynamic applications. [EN 13906-1 §§7, 9.4–9.10,
  10](https://cdn.standards.iteh.ai/samples/38074/dc919140f4c049d693d94831cb248018/SIST-EN-13906-1-2014.pdf),
  [SCHERDEL, Compression Springs, pp.
  6–10](https://federfibel.scherdel.com/English/90_Druckversion/compression_springs.pdf).
- **Buckling.** `[derived]` `g=G/E`, `νseat=1` for the two flat bearing ends modeled here. Let
  `b=1−((1−g)/(0.5+g))*(π*D/(νseat*L0))²`. If `b<0` there is no real theoretical critical deflection.
  Otherwise `xK=L0*(1−sqrt(b))/(2*(1−g))` and require `1.1*x_max<xK` [estimated margin] without a guide.
  Credit smaller end coefficients only in a future model that can prove the requisite restraint.
- **Diameter under load.** Use the closed/ground `p=d+(L0−Lc)/n`, `ΔOD_solid=0.1*(p−d)*(p+0.2*d)/D`. For
  displayed pose geometry use `ΔD(L)=ΔOD_solid*(L0−L)/(L0−Lc)` [estimated interpolation]. For proof use
  minimum relaxed ID for rod clearance and largest solid-state OD for bore clearance, with `d_max` and
  axis-error padding. Use corresponding maximum ID/minimum OD for play. These are engineering bounds
  within the modeled wire/seat assumptions. [EN 13906-1 §§9.11, 9.14 and Fig.
  6](https://cdn.standards.iteh.ai/samples/38074/dc919140f4c049d693d94831cb248018/SIST-EN-13906-1-2014.pdf),
  [SCHERDEL, Compression Springs, pp.
  7–8](https://federfibel.scherdel.com/English/90_Druckversion/compression_springs.pdf).
- **Golden.** DH `d=2`, `D=16`, `n=6`, `L0=38`, `d_max=2.025`, `Rm=1980 MPa`. At the same diameter NS
  has `d_max=2.025`, `Rm=1700 MPa`. `k=6.632487 N/mm`, `Lc=16.2 mm`, `Sa=2.352 mm`, `Lmin=18.552 mm`,
  `ΔOD_solid=0.137007 mm`, `b=−0.180716`. At `L=32`, `F=39.794922 N`, `τcorr=237.617644 MPa`. At the
  short end `L=28`, `F=66.324870 N` and `τcorr=396.029407 MPa`. Nominal solid stress is `736.381738
  MPa`. Test below `Lmin`, at `L0` in operation, a bore that fits the free OD yet fails the loaded
  bound, and `n=20, L0=110, L=90` with theoretical `xK=6.654795 mm` (`E0836` without a guide).

### 4.2 Quasi-static equilibrium and retention (Phase 2)

Reuse `mechanism::solve_pose`, `FastWalk` and their cut/driver residuals `C(q)=0`. First solve geometric
closure, then balance on its tangent space. For each kind write elastic energy as the integral of effort
over its signed deformation `x(q)`. Generalized force is the negative gradient `−Jxᵀ effort`. Equivalent
point forces and couples act equally and oppositely on the seated bodies and obey virtual work.
Transport a load's wrench to whatever reference point is used in the Jacobian.

A stop uses `g=dot(p_hit−p_support, support.+Z)`. Both +Z axes point into the allowed half-space, as in
§9.1, and must agree within 0.1° at contact. `g≥0`, reaction `λ≥0`, `λ*g=0`. The force `+λu` acts on the
hit part. Check face overlap and rigid nonpenetration before accepting an active stop. No tangential
force is conferred. A seated `nest` may carry compression along its lift direction. The statics solve
rejects a seated pose when it cannot balance the nest without tension, since the current placement
presumes contact. It also rejects a `rest` that must carry a normal reaction or tipping moment, and
rejects unsupported free connector motions (`E0841`). Use a
rail or pivot with `spring_stop` where separation must be modeled. Explicit dead loads supply any
gravity force included in a solve. A dead couple is supported on one co-axial rotation (reject a coupled
spatial rotation with `E0841`). A coordinate range bounds the solution search but supplies no reaction.
A driven coordinate can supply signed reaction effort.

For passive directions solve `Qspring+Qload+Jgᵀλ+JCᵀμ+Jatᵀr=0` with closure, complementarity and exact
posed drivers. Use scaled damped Newton on the active set with the existing deterministic linear solve,
stable stop-index tie breaks, one continuation from modeled/previous certified pose, at most 32
continuation steps, 64 Newton iterations per step and 8 backtracks per iteration. Never accept a pose
solely because increments become small. Reuse closure tolerances, verify gaps and complementarity to a
solver tolerance of `1e-6 mm`, and project imbalance with force/torque tolerances of `1e-6` absolute or
`1e-6` of the largest term, whichever is greater. A kernel-free result for an active stop stays
provisional until its bearing is verified. Record each residual, active set and stability disposition.
Require a strict constrained local energy minimum for spring-coupled passive modes (positive second
variation on free directions and sign checks on separating modes). A rank-deficient or bifurcating
branch cannot certify a unique settled pose. Keep legacy defaults on decoupled neutral modes and report
any unswept influence. Non-unique multipliers can still give a unique pose. Only a unique or
independently bounded reaction can discharge a metric or prove retention. Scale rotations with the 1 mm
reference arm for rank and conditioning and report forces and torques in physical units. At motion
samples solve the same balance with the swept driver overridden. Use §3's travel bounds only if the
equilibrium branch and any stop transition give a conservative bound between those samples. A one-axis
linear spring and fixed stop can bound reaction from the force law and stop gap. Matching active sets or
convergence at the endpoints and midpoint alone leave branch travel and any dependent retention `W0830`.

For `loose_parts` count a verified active stop as preload-held in its restricted normal only if
separation has positive restoring work, the support is rigidly anchored to ground, and the hit member
is fixed in all six DOF to the spring-loaded member through bilateral connections. The same finished
pose must have a certified strictly positive lower reaction bound with every `load(...)` removed.
Operating reactions and obligations use the declared loads. A zero-reaction stop provides geometric
blocking on its material side only. A spring alone
contributes no row to the rigid rank and cannot replace pin/rail lift-out proofs. An intentional release
can open the stop during motion and must still satisfy ordinary retention. Nest lift-out and spin
claims still use the ordinary retention proof. FEM `force` is a different form. Keep external rigid
wrenches out of per-part FEM until explicitly mapped to physical regions.

For the fixture in §1, `L=28+q`, `q∈[0,8]`. At `P=10 N`, `q=8`, `λ=2k−10=3.264974 N`. At `P=20 N`,
`q=10−20/k=6.984540 mm`, both stops open, `Fspring=20 N`. At prescribed `q=4 mm` with `P=20 N`,
`drive_force=20−6k=−19.794922 N`. Test loss of the upper stop at `10 N`, overload into an undeclared
stop, disconnected/no-restoring mode, a redundant reaction with a unique pose, and combined driver
motion whose clearance has no certified bound (`W0830`).

### 4.3 Extension and torsion (Phase 3)

- **Extension.** Same round-wire scope, body index and corrected shear test as compression, using
  `F=F0+k*(L−L0)` for `L>L0`. Require positive extension by the 0.025 mm operating margin.
  `n_eff=n_body+G/E`, `k=G*d⁴/(8D³*n_eff)`, `L0=(n_body+1)*d+2*(D−d)` inside bearing point to inside
  bearing point for the full machine hooks. For A and B the force directions reverse from compression.
  The locator origins are load-bearing points on the pins. +Z at A points along the pull axis toward B,
  B +Z aligns with it, and +Y marks each pin axis. Require actual pin span, assembly entry and a throat
  that captures the pin through the declared motion. Both pin axes must agree within 0.1°. Use `r1=D/2`,
  authored `r2=bend_r>d/2` and `C1=2*r1/d`, `C2=2*r2/d`, `KA=(4*C1²−C1−1)/(4*C1*(C1−1))`,
  `KB=(4*C2−1)/(4*C2−4)`. Check `σA=F*(KA*16D/(πd³)+4/(πd²)) ≤ 0.50*Rm`, `τB=KB*8FD/(πd³) ≤ 0.35*Rm`
  [estimated hook screens], and `τ0=8F0D/(πd³) ≤ (0.075−0.00375*w)*Rm` for the automatic-coiling
  assumption. Model measured hook arcs at the two ends of the extended body, sized to `r1,r2`, via
  existing arc/point-path sweeps. Bound the mean radius from conserved body-wire length as axial pitch
  increases, giving `D(L)=sqrt(D²+(d²−(d+(L−L0)/n_body)²)/π²)` [estimated], and reject departure from
  close-coiled behavior (`pitch/(πD)>0.1`). Use the outer tube plus individual hook swept envelopes.
  Golden DH `d=2`, `D=16`, `n_body=6`, `F0=10 N`, `r2=4` gives `L0=42 mm`, `k=6.222204 N/mm`. At `45
  mm`, `F=28.666612 N`, `τcorr=171.169902 MPa`, `σA=331.102284 MPa`, `τB=182.497322 MPa`. [EN
  13906-2:2013 §§6–10 and Annex
  A](https://preview.sist.si/sist-preview/38075/f1d57deba4d047d09a1dca73ae6c1e68/SIST-EN-13906-2-2014.pdf),
  [SCHERDEL, Tension Springs, pp.
  3–4](https://federfibel.scherdel.com/English/90_Druckversion/tension_springs.pdf), [Shigley, 10th ed.,
  §10–11, pp. 535–537, equations 10–34 through
  10–40](https://www.mechfamily-ju.com/storage/images/files/file_1731443577xeDvd.pdf#page=558).
- **Torsion.** `α=wind0+q` in the closing direction. Require positive preload throughout. The pivot axis
  carries the coil. `leg_a`, `leg_b` are on the corresponding owners. Their origins are tangential leg
  bearing targets and locators define the capture slots (radial/axial travel, tangential bearing). Use
  `I=πd⁴/64`, `Cbody=64Dn/(Ed⁴)`, `Ri=sqrt((D/2)²+li²)`, `Ci=li³/(3EI*Ri²)` from cantilever tip
  compliance reflected to angle [estimated leg model], `kθ=1/(Cbody+C1+C2)` for the two leg compliances
  `C1,C2`. Then `M=kθ*α`. The spring opposes turn. Use body angle `α_body=M*Cbody` and mean diameter
  `D*n/(n+α_body/(2π))` to bound mandrel clearance, and include axial growth
  `(n+1.5+α_body/(2π))*d_max`. Check body `σcorr=((w+0.07)/(w−0.75))*32M/(πd³)` and leg-root
  `σleg=32*M*li/(π*d³*Ri)` against `0.70*Rm` for closing loads. Nominal coil uses that turn count,
  constant nominal pitch `d` (small positive kernel seam clearance), and tangential swept legs deflected
  by their cantilever law. Measure that each leg remains inside its slot and in bearing and run
  clearance including both legs. Use ground-frame signed pivot motion even if the free leg directions
  wrap by 2π. Golden DH `d=2`, `D=16`, `n=6`, both legs `5`, `α=30deg` gives `kθ=534.797992 N·mm/rad`,
  `M=280.019574 N·mm`, `σcorr=396.856993 MPa`, loaded `ID=13.781491 mm` and `σleg=188.961579 MPa`. [EN
  13906-3:2014 §§6, 9.2 and
  10](https://standards.iteh.ai/catalog/standards/cen/2600325c-431b-44e2-8193-bcfdbdcbf1ec/en-13906-3-2014),
  [SCHERDEL, Torsion Springs, pp.
  4–5](https://federfibel.scherdel.com/English/90_Druckversion/torsion_springs.pdf), [HEXAGON, Info 213,
  correction factor](https://www.hexagon.de/pdf/info213e.pdf).

### 4.4 Disc, wave and ring (Phase 3)

- **Disc.** Single unslotted disc with `0<t≤6`, `1.3≤r=De/Di≤3`, `0<h0/t≤1.3` [datum scope], `L0=h0+t`,
  `s=L0−L`, `0<s≤0.75*h0` and positive tangent. `K1=((r−1)/r)²/(π*((r+1)/(r−1)−2/ln(r)))`,
  `K2=(6/π)*((r−1)/ln(r)−1)/ln(r)`, `K3=3*(r−1)/(π*ln(r))`. With `a=h0/t`, `x=s/t`, `y=a−x/2`,
  `C=4E*t²/((1−ν²)*K1*De²)`, use `F=C*t²*x*(1+(a−x)*y)` and tangent `dF/ds=C*t*(1+a²−3a*x+1.5*x²)`.
  Nominal stresses at OM, I, II, III, IV are `−C*x` times `[3/π, K2*y+K3, K2*y−K3, ((K2−2K3)*y−K3)/r,
  ((K2−2K3)*y+K3)/r]`. Bound all of their extrema, including interior stationary points, against
  `0.8*Rp02` [estimated]. Model the constant axial-thickness section by revolving the annular cone
  section of height `h0−s`, with A loading the low outer rim and B the high inner rim. Use annular
  envelope and prove both rim seats. Golden `De=25`, `Di=12.5`, `t=1.25`, `h0=0.5`, `E=206000`,
  `ν=0.30`, `Rp02=1600` fixture input and `s=0.25` gives `K1=0.6943332`, `F=1079.975197 N`, tangent
  `3993.870542 N/mm`, `σI=−1136.936265 MPa`, `σII=659.715081 MPa`. [Christian Bauer, §2.4, pp. 2-7–2-8,
  DIN
  2092](https://www.bauersprings.com/fileadmin/user_upload/media/Home/CBNA_Website_Photos/Belleville_Design_Theory_and_Guidelines.pdf#page=7),
  [Mubea, §§3.4–3.6, EN 16984 calculation, EN 16983 quality and
  dimensions](https://tellerfedern-mubea.de/wp-content/uploads/2023/05/Mubea-Disc-Springs-Manual_2023_EN.pdf#page=16).
- **Wave.** Single-turn gap type, integer `N=2…10`, `D>b>0`, `t>0`, gap in `(0°,30°]`, active `s=L0−L`
  up to `0.60*(L0−t)` [estimated screening limit]. Check for seam closure and local interference. With
  radial width `b`, thickness `t`, `OD=D+b`, `ID=D−b`, use `k=E*b*t³*N⁴/(K*D³)*(OD/ID)`, `F=k*s`,
  `σ=3πFD/(4*b*t²*N²)≤0.8*Rp02` [estimated allowable]. `K` by integer wave count `2…4: 3.88`, `5…6:
  2.90`, `7…9: 2.30`, `10: 2.13`. Sweep a rectangular profile on an open sinusoidal path around the
  axis, `z=L/2+(L−t)*cos(Nθ)/2`, with the missing arc centered at a zero crossing. Preserve centerline
  length when solving for the loaded mean radius by bounded scalar bisection of the arc length integral.
  Envelope includes that radial expansion and spline error. Golden `D=20`, `b=3`, `t=0.6`, `N=3`,
  `gap=10deg`, `E=206000`, `L0=1.8`, `s=0.25` gives `k=471.285901 N/mm`, `F=117.821475 N`, `σ=571.214631
  MPa`. Independent manufacturer example SSB-0158 gives `s≈2.87 mm`, `σ≈1378 MPa` at `111.2 N` (force
  law only). [Smalley, single-turn design equations and
  factors](https://www.smalley.com/engineering-support/spring-design), [Smalley worked example, p.
  118](https://www.smalley.com/sites/default/files/pdfs/CCM2013.pdf#page=118).
- **O-ring.** Static axial internal-ID-retained gland only. `h=L` is measured floor to lid. Free
  `V=π²*(id+cord)*cord²/4`. Installed round section `c` solves `(wall+c)*c²=(id+cord)*cord²` by bounded
  scalar bisection [estimated incompressible model]. Stretch `(wall−id)/id`, squeeze `1−h/c`,
  swell-adjusted fill `V*(1+swell)/Vg` for `Vg=π*h*width*(wall+width)`. Screen `0…5%` stretch, `15…30%`
  squeeze and `≤85%` fill [estimated static design limits]. At every pose measure concentric gland
  walls, lid, width and spill space. Revolve ellipse (axial height `h`, radial width `v`) with inner
  edge at `wall/2`, where `(wall+v)*h*v=(id+cord)*cord²`. Bound swell by scaling the right-hand side by
  `1+swell` for the collision and fit envelope. Display the nominal section. The gland proof carries
  geometry only, with neither stiffness nor seal pressure inferred. Golden `id=20`, `cord=2`,
  `wall=20.5`, `width=3.1`, `h=1.55`, swell `0` gives `c=1.978594`, `v=2.471505`, `2.5%` stretch,
  `21.6616%` squeeze, `60.9491%` fill. [ISO 3601-2:2025, housing
  requirements](https://www.iso.org/cms/live/live/en/sites/isoorg/contents/data/standard/08/59/85921.html?browse=tc),
  [Parker ORD 5700 §§3.5–3.7 and 4, face
  seals](https://www.parker.com/content/dam/Parker-com/Literature/O-Ring-Division-Literature/ORD-5700.pdf).

### 4.5 Printed springs and flexures (Phase 3, after the general kinds)

Reuse `Material::snap_strain(true, across_layers)` and the orientation convention in
`joint::snap_numbers_with`. Classify load fibres in the printed, relaxed frame, using the across-layer
allowance when any critical direction crosses layers. For coil torsion, project the local stress tensor
onto the layer planes and bound normal and shear components over a full turn. Use the host’s
manufacturing for a leaf and the common manufacturing for a hinge print. A separate printed coil uses
its builder material and orientation and the FDM practice at application. Apply the existing printable
minimum wall for the selected practice. Layer strain, creep and relaxation are major uncertainties,
especially for sustained loaded PETG. Use the existing repeated allowable as a screening value.
[Existing material sources and Z knockdown](../MATERIALS.md).

- **Leaf.** In the placed feature frame, +X is the relaxed beam axis, +Y the width and +Z points toward
  the pad. The fixed root extends from `−root_overlap` to `0` and the flexible span from `0` to `len`.
  B's +Z must stay parallel within 0.1°. A spherical crown of radius `r≥t` is centered on the tip
  neutral axis. Pad height `h=dot(p_b−p_root,+Z)` gives deflection `δ=r−h` along `−Z`. B may slide
  tangentially. Its finished face must cover `(len,0,h)` with 0.025 mm edge margin and clear the rest of
  the beam. Resolve A's material, FDM settings and `print_up` through `Design::manufacturing_resolver`
  and transform the print direction into the relaxed feature frame. Layer orientation follows the
  material as the beam bends. For `I=b*t³/12`, `k=3EI/len³`, `F=k*δ`, `εroot=3tδ/(2len²)` and
  `w(x)=−δ*x²*(3len−x)/(2len³)`. Apply force to B along +Z at the tip contact, with the opposite wrench
  on A. Bound `0<δ≤0.1*len`, `len/t≥10` and repeated permissible strain. Build the span with the
  existing rectangular `sweep` and tip sphere. Approximate `w` with tangent-matched segments using the
  existing path IR, preserving the fixed root position and tangent. Bound geometric error against the
  analytic curve and include it in clearance. Over a segment with certified relative pad-height travel
  `T`, the curve shifts by at most `T`, and its section orientation travels by at most `1.5*T/len`
  radians from `w'`. Bound geometry travel by `T + 1.5*r_section*T/len`, where `r_section` is the
  maximum profile radius. The crown shifts by at most `T`. Golden PETG `len=30`, `b=8`, `t=1`, `r=1.5`,
  `δ=1`, `E=1500` gives `k=0.111111 N/mm`, `F=0.111111 N`, `εroot=0.00166667`, `w(len/2)=−0.3125 mm`.
  [MIT Solid Mechanics, end-loaded cantilever, p.
  2](https://ocw.mit.edu/courses/1-050-solid-mechanics-fall-2004/fd4eff39aec922b8c07660006f40686e_pset04_11.pdf#page=2).
- **Rectangular printed coil.** Radial width `b`, axial thickness `t`, `b/t` in `[1,10]`, `D/b≥6`,
  `L0/D≤2`, and free pitch/(πD) ≤ 0.1 [estimated limits]. `J=β*b*t³`, `G=E/(2*(1+ν))` [estimated
  effective modulus], `k=4GJ/(π*D³*n)` from `T=FD/2` and active length `πDn`. Use coefficients `α,β`
  from AF §1.5.2.1.2 Table 1-14, linear interpolation [estimated]. Check `τ_peak=(1+2b/D)*FD/(2αbt²)`
  [estimated curvature margin], `γ=τ_peak/G` against the equivalent elastic-strain limit (`γ/2` under
  pure shear), and the projected interlayer stresses against filament bond allowables. Use active `n≥2`,
  two inactive turns, `Lc=(n+2)*t`, and `Lmin=Lc+n*max(layer_height,0.1*t)` [estimated gap]. Use the
  same coil sweep with a rectangular wire section. Bound diameter using the centerline-length model at
  minimum axial pitch and include process running clearance. Default to positive guide capture. Golden
  PLA `D=20`, `b=3`, `t=1`, `n=5`, `L0=14`, `L=12`, `E=2200`, `ν=0.36` gives `J=0.789 mm⁴`, `k=0.0203133
  N/mm`, `F=0.0406266 N`, `τ_peak=0.659359 MPa`, `γ=0.000815207`. [USAF Stress Analysis Manual,
  §1.5.2.1.2, equations 1-57/58 and Table
  1-14](https://engineeringlibrary.org/reference/beam-torsion-air-force-stress-manual#rectangular-beams-in-torsion),
  [Shigley, 10th ed., §10–3, pp. 509–510, coil virtual
  work](https://www.mechfamily-ju.com/storage/images/files/file_1731443577xeDvd.pdf#page=533).
- **Living hinge.** The integral web joins two rigid members with one bounded angular coordinate like
  `pivot`. At zero, B is at `(len,0,0)` in A, with parallel axes. +Z is the hinge axis, web thickness
  lies along Y and width along Z. For `κ=θ/len` the B location is `(sin(θ)/κ, (1−cos(θ))/κ, 0)`, with
  continuous limit `(len,0,0)`. Include the translation and `Rz(θ)` rotation in the mechanism transform.
  `I=b*t³/12`, `M=EI*θ/len`, `ε=t*|θ|/(2len)` [derived for pure bending]. Screen `|θ|≤30°` and
  `len/t≥10` [estimated], repeated strain and both integral roots. Require matching FDM settings and the
  builder's filament on A and B. Check that their `print_up` directions agree in the relaxed A frame.
  Use the relaxed +X fibre for layer checks. A flat print builds through the web thickness (+Y) so
  the fibres run along the layers. Project two extrusion widths and two layer heights onto the section
  axes for the printable size screen. Build an arc sweep (straight at zero) with tangent
  extensions 0.1 mm into both halves for fusion in the print view. The centerline derivative with
  respect to θ has magnitude ≤`len/2` (integrate the turning tangent), so web/profile travel is bounded
  by `(len/2 + r_section + 0.1 mm)` times certified angular travel. Include B's curved translation in
  the rigid-half collision bounds. When transverse/axial reactions are present, bound their strain
  contributions with `|N|/(EA)+(t/2)*(|M|+len*|V|)/(EI)` and check interlayer stresses. Unsupported
  reaction paths need FEM evidence or an indeterminate verdict. Golden PETG `len=12`, `b=8`, `t=1`,
  `θ=10°`, `E=1500` gives `kθ=83.333333 N·mm/rad`, `M=14.544410 N·mm`, `ε=0.00727221`, B at
  `(11.939169,1.044542,0) mm`. [MIT Mechanics & Materials I, pure bending, lecture
  20](https://ocw.mit.edu/courses/2-001-mechanics-materials-i-fall-2006/1340543ced026dab5c8444a53fe92153_lec20.pdf).
- **FEM cross-check.** `spring_fem(site: SpringSite) -> Unit` requests a check of a printed application,
  using the same scope as its spring obligation. Derive a relaxed solid and analytical extrema, fixture
  the host behind the fused root or the appropriate end patch, and map the worst bounded forces and
  couples to end regions using `geom::FemCase` and `fem_run`. A couple uses a balanced force pair with
  the measured lever arm. Reuse `datum-fem` layer axes and allowables, with the analytic operating
  strain as the acceptance screen. `simulate` and the existing `--fem` paths run these cases. Add
  `assembly --fem` for spring proofs that require the cross-check before assembled STEP export. Report a
  missing result as indeterminate. If the geometry or required load is outside small linear
  displacement/strain, return indeterminate with a request for a validated model. Linear FEM cannot
  certify buckling, post-contact behavior, viscoelasticity or life.

## 5. Geometry, manufacturing list and exports

Use `spring_pose::pose_geometry` to populate existing IR arenas and `geom::lower_shape_to` to build the
shape. For the round coil, use three `Path::Helix` / `ShapeKind::Sweep` segments sharing one circular
section, translated by their radius to center the axis. End turns have rise `p_e=d+δ_seam` each,
`δ_seam=1e-4 mm` (kernel seam clearance), active pitch `(L−2*p_e)/n`. Rotate/rebase successive segments
to meet at the same section and fuse the shared section faces. Their centerline runs from z=0 to L.
Grind the end pads by subtracting slabs outside those planes. Verify the resulting single solid, genuine
flat bearing patches and actual occupied clearance. Store the loaded-radius recipe once. For the seal,
revolve an ellipse approximated with a bounded `Profile::Polygon`. Refine until chord error is ≤0.005 mm
and pad the envelope by that error. Disc uses `RevolveProfile`. Physical model error and kernel
tolerance remain separate from envelope inflation.

**Integral roots and working views.** Split a placed leaf at its recorded root plane. In a scoped
scratch copy substitute the fixed overlap for the full leaf in A's construction. Use the resulting rigid
remainder with the deflected span for collision, and fuse them for A's assembled STEP and exact
clearance/interference operands. Verify that the relaxed span is intact in the original A, that the
split reconstructs A in the relaxed pose, and that no other material enters the flexing span. A cut into
the gauge or a fused rib across the split fails `E0736`. Following `joint::feature_attached`, require
one connected solid (`E0740`) and a finite shared face of the fixed material and the leaf at the root
(`E0741`). Measure the localized interface by surface-area difference with the split pieces. Require the
complete designed root section `width*t` within kernel tolerance. Over the full overlap, the finished
host must back both broad bending faces. Measure the host material in a 0.01 mm layer immediately
outside each face, whose area is `root_overlap*width`. An end-face bond alone leaves a longer free span
and fails `E0741`. Use `W0831` when the check cannot be measured. For a hinge, use the same local
section and embedding requirements at both ends, prove the relaxed fusion yields one solid, and
measure non-root overlap with either half during motion. The working models use the two rigid halves
and the deformed web.

**Exports and counts.** `assembly_export::plan_assembly_export` and `write_assembly_step` /
`write_named_assembly` append stand-alone spring bodies, replace A's product with its working leaf
shape, or add the web to the working hinge assembly with both rigid members still addressable.
`part_plan::plan_parts` uses A's original relaxed fused part for an integral leaf. For a hinge,
resolve both member placements at θ=0 in A's modeling frame and fuse the relaxed web with them. Use
the halves' print keys, relaxed root frames and web specification to identify each STEP/STL
pair. Name it from the two members and replace both members' fabrication entries with the hinge.
Compare the hinge and rigid print keys and counts to recognize another pose of the same machine.
Distinct machines each contribute their full hinge quantities. The BOM uses the same plan and
identifies each hinge line by its file stem. An integral leaf adds no BOM line. Group
standalone spring specifications by relaxed dimensions, stock, end form and rating, and export a
separate relaxed print only for a separately printed kind. Working pose geometry remains scoped to the
assembled export, drawn view and pose measurements.

`datum-param` extends `lower::assembly::plan_deliverable` and `lower_deliverable` with named element
occurrences and the same spring pose and shape from datum. The neutral `DeformedElement` role describes
an occurrence and its pose dependencies. `lower::part::lower_part` handles supported subtrees and the
existing B-rep fallback for exact helical and point-path sweeps. P1 delivers exact frozen pose bodies
through `export::prepare` → `lower` → `emit` and Fusion `writer::emit_calls`, with `W0910` for frozen
geometry and `W0911` for any unexpressible derived binding. Strict export rejects these fallbacks with
`E0920`. If perturbing a parameter moves an endpoint or changes a frozen spring's shape, guard its
dependency closure before any `.params.ts` write and validate the seat frames after recompute. Where an
analytic dependency is unavailable, conservatively pin all free parameters for that element. Verify the
extracted swept B-rep (including spline tangent and trim data) with `datum-param::replay` to catch
exact-body target limitations. Re-export at new `--set` values rebuilds from datum and rechecks the full
proof. Test replay, parameter guards, and STEP/Fusion parity at two distinct emitted poses. The editable
Coil feature is a [follow-up in
TODOS.md](../../TODOS.md#editable-fusion-coil-for-round-wire-compression-springs).

## 6. Diagnostics

Reserve E0830–E0850 and W0830–W0834. A repository search of `docs/ERRORS.md` and `crates/` for every
E/W/D/N number in 0830–0879 found no uses. Report the site/builder span, measured and allowable values,
pose or interval, and label relevant locator and part spans. Use `E0100` and `E0313` for ordinary type
and obligation-context errors. Add each code to the catalog in the same package that emits it. Extend
the existing `E0736`, `E0740` and `E0741` entries to cover integral features.

| Code | Condition | Fix text |
|---|---|---|
| `E0830` | Invalid kind dimensions, wraps, material or stock input | Use the supported material and positive dimensions in the builder's documented range. |
| `E0831` | Wrong kind/field, ambiguous endpoint/guide, unresolved owner or incomplete/overlapping print group | Use located endpoints or a single fused leaf feature. Keep each hinge pair together in one print group. |
| `E0832` | Axes off tolerance, inverted gap, or bearing frames misaligned | Align the seat planes and correct the locator origins/axes. |
| `E0833` | Working or insertion length below minimum, self-interference or inadmissible disc/wave travel | Increase the seat gap, add a nearer stop, or resize the active section. |
| `E0834` | Operational slack or loss of pad/leg contact | Add preload or shorten the declared travel. |
| `E0835` | Corrected stress, local strain or interlayer stress exceeds its limit | Reduce the load/travel or change the spring section or material. |
| `E0836` | Buckling margin exhausted with no applicable guide | Add a full-span rod/bore or reduce the working compression/slenderness. |
| `E0837` | Guide interference, excessive play, or missing axial coverage proved | Enlarge a bore, resize a rod, or extend and align the guide. |
| `E0838` | Real contact patch is missing | Move the locator onto finished bearing material and provide usable bearing area. |
| `E0839` | Spring envelope collides outside its localized seat allowance | Add clearance to the named obstacle over the reported travel. |
| `E0840` | All supported mounting sequences have a witnessed obstruction or impossible stroke | Change the closure order/entry or provide room to install and preload the spring. |
| `E0841` | Invalid load/stop/driver binding, unsupported free connector motion, or a seated contact cannot carry the required reaction | Bind the sites to placed bearing faces and use connectors that model the allowed motion and reactions. |
| `E0842` | No admissible equilibrium or bounded solve fails to converge | Supply a physical stop/restoring load path, adjust the load or pose the driver explicitly. |
| `E0843` | Settled branch is ambiguous, neutral in a spring-coupled mode, or unstable | Stabilize the mechanism or prescribe the ambiguous driver. |
| `E0844` | Retention analysis needs a stop claim whose positive restoring preload is disproved | Increase preload or provide independent mechanical retention. |
| `E0845` | Declared pose geometry cannot be built as the required solid | Repair the named geometry or reduce the spring deformation. |
| `E0846` | Force/torque metric mismatches the site's kind or drive dimension | Use the matching force, torque or reaction metric. |
| `E0847` | Hook/leg cannot be captured or initial tension exceeds the coiling screen | Change the pin/slot or reduce initial tension and use feasible end radii. |
| `E0848` | Printed site violates the supported process, slenderness or print practice | Use FDM material/practice and dimensions in the analytic model's domain. |
| `E0849` | Gland exceeds stretch, squeeze or fill limits | Resize the gland/ring or revise the supported service swell. |
| `E0850` | Spring/body dimension or deformation exceeds the kind's analytical domain | Bring pitch, angle or section into the documented range. |
| `W0830` | A sweep segment, combined driver motion or moving pair lacks a certified bound | Constrain the unbounded driver or reduce the unresolved pose range. |
| `W0831` | Kernel cannot determine seat bearing, guide fit or clearance | Supply measurable seats/guides and retry with the geometry backend. |
| `W0832` | Mounting search exhausts its cap or cannot bound a transition | Supply a simpler entry/closure path. |
| `W0833` | Requested FEM or unique/bounded reaction is unavailable | Provide a resolvable load path, a measurable region, or the FEM backend as reported. |
| `W0834` | Applied load on a living hinge held at `at` | Provide an external hold that carries the reported drive torque, or omit `at` to solve the passive equilibrium. |

## 7. Implementation packages

Paths in the table are under `crates/datum-core/src` unless qualified. One integrator owns shared
registrations (`ir.rs`, `eval.rs`, `typeck.rs`, `types.rs`, `lib.rs`), CLI `main.rs` and public docs at
each numbered phase. Hand them off at the phase boundary. Parallel packages define narrow APIs in their
owned files and test those APIs directly. Integration adds the feature's end-to-end example only when
its proof and output paths are ready. `C/A` gives expected `datum check` / `datum assembly` exit codes
for the supplied fixture. Rejected fixture variants can live in CLI tests.

| Package and dependencies | Ownership and deliverable | Acceptance |
|---|---|---|
| **P1a** | Front-end/IR, `material.rs`, `spring.rs`, `check.rs` for typed specs, static site checks and analytic law. | Compression and both wire-table boundary goldens, no spring graph edge, missing/straddled site and short-length negatives C/A=1/1. |
| **P1b** ← P1a | `spring_pose.rs`, `motion_check.rs`, `assembly_collision.rs`, and OCCT tests for real geometry, contact, guides and spring travel bounds in the existing sweeps. | Bore that fits free OD only, seat occlusion outside patch, spring/spring collision, midpoint bind and a double reversal invisible at ends and midpoint (`W0830`). Scope-stable C/A=0/1 and 0/3 for kernel and unmeasured variants. |
| **P1c** ← P1b pose API | `insertion.rs`, `mounting.rs`, and `spring_mount.rs` for seating, compression, release order and force reporting. | Captured cap path succeeds, blocked entry C/A=0/1, unsupported transition C/A=0/3. |
| **P1d** ← P1b pose API | `assembly_export.rs`, `bom.rs`, `datum-cli/part_export.rs`, `datum-param` lower/replay/Fusion files. | Named single coil at two lengths, BOM counts once across views, Fusion guards/strict exit, exact replay parity and legacy bytes. Runs parallel with P1c. |
| **P1e** ← P1b–d | `discharge.rs`, CLI `main.rs`, `param_export.rs`, `gate_cache.rs`, public docs and CLI snapshots. | `examples/compression_spring.datum` and `compression_spring_travel.datum` C/A=0/0, force obligation matches §4.1, failure writes no file. Show per-root scoping and byte-identical old goldens. |
| **P2a** ← P1e | `mechanism.rs`, new `spring_statics.rs`, and phase-2 front end for closure, stops, loads, stability and driver effort. | Golden interior/active-stop/driver cases, nonconvergence E0842, spring-coupled ambiguity E0843 and reaction degeneracy. |
| **P2b** ← P2a | `assembly.rs`, `retention.rs`, `motion_check.rs`, then metrics/CLI/docs for settled motion and preload holding. | `examples/spring_plunger.datum` C/A=0/0, with active 3.265 N and open-stop variant, inaccurate bearing C/A=0/1, no release without other retention, unproven combined-driver clearance returns `W0830`. Certify preload only along a bounded equilibrium branch. |
| **P3a** ← P2b | `spring/wire_ends.rs` for extension and torsion math, geometry, hook/pivot mount. | §4.3 goldens and near-zero/limit cases, then `examples/extension_spring.datum` and `torsion_spring.datum` C/A=0/0, hook/leg escape C/A=0/1. |
| **P3b** ← P2b | `spring/strip.rs` for disc and wave math/geometry. | §4.4 goldens plus tangent extremes and wave seam limit. `examples/disc_spring.datum` and `wave_spring.datum` C/A=0/0, excessive travel C/A=1/1 for a fixed pose. |
| **P3c** ← P2b | `spring/seal.rs` for O-ring geometry and gland proof. | §4.4 golden, three independent gland failures and swell case. `examples/spring_o_ring.datum` C/A=0/0, oversized closure C/A=0/1 when obstruction is in geometry. |
| **P3d** ← P3a–c | Phase-3 integrator owns public forms, registration, diagnostics and the shared pose/mount/export/report files. P3a–c math can run in parallel in the listed files. | Run all general-kind examples above, verify STEP/Fusion scoped parity, unchanged rigid DOF and geometry-only ring. |
| **P3e** ← P3d | `spring/printed.rs`, joint attachment helper, `geom`/collision/clearance views, print and assembly export, `fem_run.rs`/`datum-fem`, then front end. | `examples/printed_leaf_spring.datum` with a fused leaf and `printed_coil_spring.datum` C/A=0/0. Check leaf and coil goldens, host `print_up`, detached or thin root, a blocker on the working span, and clearance plus assembled STEP at two poses against byte-identical relaxed A prints. |
| **P3f** ← P3e | `spring/flexure.rs`, `mechanism.rs`, `assembly.rs`, shared root proof, `part_plan.rs`, `part_export.rs`, `bom.rs`, insertion/mounting and Fusion handoff. | `examples/printed_living_hinge.datum` C/A=0/0. Check hinge golden, one connected relaxed STEP/STL and one BOM count across poses, pre-joined insertion, two working members, weak roots, incompatible print settings, strain failure C/A=1/1, and unbounded motion/load cases. |

Every package keeps `cargo test --workspace` and `cargo clippy --all-targets -- -D warnings` green. At
integration update `LANGUAGE.md`, `docs/AUTHORING.md`, `docs/ERRORS.md`, `docs/MATERIALS.md`, and
`CHANGELOG.md` for the exposed forms and properties. Keep negative diagnostic cases in their owning
package and review `golden_check` changes individually.

## 8. Decisions and open risks

- **P1a wire identity.** `WireMaterialId` selects a separate stock table so drawn-wire tensile minima stay out of bulk-material yield, cost and optimizer APIs.
- **P1a 1.4310 lower bound.** Require nominal diameter above 0.010 mm so Table 5's first T12 band guarantees a positive minimum wire diameter.
- **P1a rotational stiffness display.** The new type annotation is `RotationalStiffness`. Reports and IR dumps retain the existing `N·mm/rad` spelling.
- **P1b continuous certification.** The assembly's DOF and retention checks establish each rigid side, including tightened screws and separated bolts. A direct rail, pivot or round slide between those sides uses the rigid-pair travel bound and refinement. A round slide can use an independent spin restraint or certify a coaxial spring with its annular envelope covering the full roll. Unbounded passive loops, interacting drivers and free spin of off-axis springs still report `W0830` after checking sampled failures. Continuous bearing needs a supported enclosing annular band, and moving guides need bounded alignment.
- **P1c mounting certification.** The bounded search supports straight coaxial seating and closing with a fixed guide, one coil per closing member, and a completed bond or fastened path before release. L-shaped moves, moved clusters, keyed or elastic closing paths, and load holds spanning later steps remain indeterminate until their transient geometry and restraint can be bounded. Continuous bearing uses an enclosing annular band.

- **P1e rail mounting.** A single direct axial carriage can keep its preload hold through installation of a bonded planar end stop, then release along the checked stroke while still engaged and preloaded. This covers the travel fixture with the same relaxed-entry protocol; other later-step holds still need a separate proof.
- **P1e flattened fallback.** A frozen spring assembly pins its export parameters even as a flattened solid, because shape-slot dependencies alone omit the connector-driven movement of its members.
- **Phase 1 review corrections.** Static checks screen operating lengths over the combined locator
  uncertainty of ±0.05 mm. Kernel proofs require a single parallel bearing height per seat within
  the terminal annulus, then verify the exact ground pad at the measured plane. Multiple heights
  or a tilted bearing are indeterminate. If the kernel is unavailable, motion can still report
  uncertified locator estimates. Static clearance uses the wire-stock envelope at the measured
  length and verifies terminal-only overlap against the ground coil and its localized bearing mask.
  Mounting orders guide engagement by finished geometry along the closing stroke.

- **P2a dense solve.** Cap each root at 64 tree coordinates, 512 stop/closure rows and a fixed sampling budget to bound repeated differentiation on large input.
- **P2a stability and bounds.** Test the second variation on a conservative critical tangent space and probe local branch rank. Curved or singular branches that cannot be resolved get E0843. Report numerical uniqueness for general point reactions, with finite analytic point bounds for affine single-axis contacts. Bearing and continuous travel remain separate P2b proofs.
- **P2a joint ranges.** Clip tree-coordinate trials at their ranges and check dependent ranges at accepted continuation poses. A clipped endpoint carries reaction only through an actual stop or driver row.

- **P2b finished pose agreement.** Statics re-solves using measured spring planes. Stop locators must coincide with finished planes within the contact tolerance, and a corrected equilibrium that changes exported member placement beyond the pose tolerance is W0831 until the shared lowering path can carry kernel-derived poses.
- **P2b continuous effort.** A direct prescribed rail separating two rigid sides has affine gaps and monotone effort, so its endpoints bound effort. Coupled or unswept branches use existing motion samples and report W0830 when the branch has no conservative bound.
- **P2b plunger rail.** The executable example keeps the §1 spring dimensions, travel and loading. It locates the rail on the round pin and uses the square key for anti-rotation, so the existing finished guide-engagement proof can measure it.
- **Phase 2 review corrections.** A seated nest must balance with compressive lift reactions, and a rest cannot supply a normal reaction or tipping moment in statics. Unsupported free connector motions are rejected at the connector. Preload retention requires a positive certified reaction at the same finished pose with every declared load removed, plus independently rigid paths on the support and hit sides. Reported reactions and obligations still use the declared operating loads.

- **P3b line bearings and wave bounds.** Rim and crest contacts use narrow backed probes because the modeled contacts have zero area. Check wave spline containment at each modeled pose. A continuous wave clearance proof needs an independent interval bound on sweep approximation.
- **P3a wire-end geometry.** One circular point-path sweep joins the helix, hook blends and tangential leads into a solid. Nominally touching turns use a 0.2% wire-diameter allowance plus 0.0001 mm in normal separation for OCCT. The extension bearing points and the analytical dimensions stay fixed. Torsion's small-deflection leg model is limited to tip deflections of 10% of leg length.

- **P3d hook installation.** Certify the common-entry case with both pins in place. Stretch outside the assembly, slide both hooks on their parallel pin axes, then install the common removable keeper.
- **P3d spring motion.** Certify a single disc on a direct coaxial rail from the exact annular bound.
  On a direct torsion pivot, endpoint wind bounds torque, preload, stress, the minimum coil bore and
  axial growth. The helix fits a concentric annulus. Bound the leads separately in each obstacle's
  frame, including the hub's co-rotation, and verify that the swept tips stay inside backed slots
  and in bearing. An inclined slot can follow transverse motion during axial growth. Bound the
  circular wire sections in the slot's frame using the spline's local tangent and curvature.
  The flap example certifies 60° of travel. Passive loops, interacting drivers and
  geometry whose capture or clearance enclosure stays unresolved report W0830.
- **P3d torsion mounting.** Slide the relaxed coil onto the axle with leg A in its slot. Prove the
  in-place prewind and axial hub closure, or try axial hub entry at an allowed parked angle followed
  by winding and a checked turn. Rigidly bonded slot covers can follow the spring if their approach
  clears the mounted spring. The instructions specify the angle, torque and when to keep the hold.
  Report W0832 when the search cannot prove either installation.
- **P3d operating margins.** A disc or wave spring needs at least 0.025 mm of compression. A
  torsion spring needs winding of at least `0.025 mm / min(leg_a, leg_b)` radians. Each tangential
  leg's length is a lower bound on its tip radius, so both arcs are at least 0.025 mm. Installation
  can start relaxed. The finished mandrel and any optional guide use the owning part's process
  running clearance. The cylinder must match its locator and cover the coil at maximum wind.
- **P3d fixed-pose stock and capture.** Extension clearance uses the largest-stock wire on its
  working spine, with a measured pin mask at each accepted hook bearing. Torsion can use
  envelopes around its stock-sized sections when an enlarged sweep would overlap its own turns.
  A stock envelope that cannot establish clearance is indeterminate. The backed side and axial
  walls supply the slot capture evidence.
- **P3d static gland screen.** Reject a declared O-ring gland when even favorable locator and
  dimensional tolerances fail stretch, squeeze, fill or radial room. Assembly measures the actual
  walls, floor and lid.
- **P3d axial mounts.** Extension uses pin restraints and the strip springs use bearing-plane restraints. The optional axial rod/bore declaration remains available for compression coils. Strip and gland installation require a straight closing member and a secured closure.

- **P3e printed spring limits.** A printed coil requires explicit positive capture and supports up to 32 active turns to bound sweep work. The free/loaded geometry uses a single upright point-path sweep with smooth pitch transitions at the inactive ends, clipped to ground planes.
- **P3e working views.** Point-path fitting is checked on the finished working shapes at the measured poses. Direct single-site rail intervals use padded section enclosures for the analytic leaf family and an annular stock bound for the coil. Coupled drivers, interacting springs and unsupported mounting paths remain indeterminate.
- **P3e FEM.** The linear cross-check uses the worst certified operating load. For a leaf, clamp
  the finished relaxed host behind the root, excluding the leaf overlap, and spread the load over a
  symmetric spherical crown cap of height `0.35r`. Measure its area in the solid and check the loaded
  mesh facets on both levels. Measure axial displacement at quarter-thickness on either side of the neutral axis
  at `x=3t` and `5t`, across three width positions. Their difference gives outer-fibre bending
  strain. Extrapolate the midpoint strain to the nominal root using the cantilever moment arm.
  This keeps the gauge away from the root edge, where the relaxed example's pointwise stress
  grew under refinement. Locally target mesh size `t/3` and compare it with a second mesh at
  60% of that size. Require root strain to settle within 10%, deflection within 5%, and both
  quantities on both meshes to agree with the analytic model within 20%. Report the higher strain
  and check the repeated allowable. The whole-body safety factor is an observed mesh screen.
  Local corner strength remains a separate question. Missing coverage, non-convergence, or
  disagreement reports W0833. Use a separate FEM regression so the plain example stays fast.
  Linear displacement limits are 5% of span for a leaf and the smaller of 10% of free length and
  5% of mean diameter for a coil. The shipped printed coil compresses by 2 mm, beyond its 1 mm
  linear FEM limit. For coils, keep the general FEM peak-stress gate and require deflection to
  settle within 5% and agree with the analytical deflection within 20% on both meshes. The linear
  mesh leaves the end-turn gaps open. If the measured response disagrees with the inactive-turn
  model, the cross-check reports W0833.

- **Closed and ground ends, conservative operating stress screens.** A repeatable bearing model reduces
  ambiguity. Check the pinned wire tables, diameter classes and allowable values before transcribing the
  data.
- **A force element plus a unilateral stop.** This makes preload visible without treating a spring as a
  rigid constraint. Coupled loop/stop branch certification is the largest solver risk. Budget exhaustion
  has an explicit indeterminate path.
- **Insert relaxed, then close against load.** This is a verifiable initial mounting protocol.
  Captured-tool compression requires its own path proof later.
- **Frozen exact bodies in Fusion.** Phase 1 uses the existing B-rep fallback for each emitted pose.
  Track the editable Coil in `TODOS.md`.
- **Integral leaf and hinge.** The leaf inherits its host's manufacturing and changes shape in the
  working view. The hinge shares one relaxed print and moves as two members. Both rely on proving the
  actual printed roots and the separation between bonded and moving material.
- **Motion evidence.** The existing bounded sweeps avoid a second certification system. Complex passive
  paths or combined drivers may produce `W0830`. Creep/cyclic life and varying pad normals remain
  outside the operating models. Printed PETG data in `MATERIALS.md` remains provisional.

- **P3f direct operating sweeps.** Certify the hinge between two bilateral rigid sides with a
  kernel distance and the curved-translation Lipschitz bound. Require the finished halves to lie
  behind their root planes to close the zero-clearance root interval. Coupled modes and root
  clearances without an enclosure report W0830.
- **P3f pre-joined mounting.** Bend the relaxed print in free space and hold the checked pose while
  moving both halves and the web together along a bonded mate approach. Other closure strategies
  and unresolved approaches report W0832.
- **P3f load and FEM bounds.** A direct planar reaction path uses the resultant force magnitude as
  a conservative axial and transverse bound. The static check screens the operating angle and both
  range endpoints. An explicit `at` on a loaded hinge models an external hold that carries the
  drive torque (W0834). Other paths and requested hinge FEM report W0833
  until a validated 3D load and fixture model is available. The B-rep uses the straight limiting
  section below 10⁻⁸ rad with its positional error included in the sweep bound.

- **P3f integral root backing.** The leaf and both hinge roots share the embedded-root kernel
  proof. Orient each hinge root so the probes check host backing along the two broad bending
  faces across its full 0.1 mm overlap.
