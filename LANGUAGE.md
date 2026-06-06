# datum language — v2 surface specification

v2 replaces v1's top-level `param`/`target` header with a `main` entry point, function
arguments, Go-style modules, `pub` visibility, and a per-part `process` field. **v2 lowers
to the SAME IR as v1** — the geometry kernel, obligation discharge, norm parts, assembly
solver, and optimizer (M1–M5) are unchanged. v2 is a front-end + entrypoint + module-loader
+ process change only.

## Modules

- A **module is a directory** of `.datum` files. All files in the same directory share one
  scope — sibling files see each other's top-level items with no import (Go package model).
- `import "relative/path"` pulls in another module (directory). Imported **`pub`** names are
  used qualified with `::` — `drivetrain::gearbox(...)`.
- The **entry module** is the one containing `fn main`. The CLI accepts either a single
  `.datum` file or a directory (module).

## Visibility

- `pub fn` / `pub struct` are exported (visible to importing modules). Default is **private**
  (visible only within the module). No Go-style capitalization rules.

## Entry point

```rust
fn main() {
    process fdm;                              // sets the DEFAULT process for every part
    emit bushing(outer_d: 20.0mm);            // each `emit` is a build deliverable
}
```

- `fn main()` is the entry point (replaces v1's "last zero-arg fn" rule).
- `process <ident>;` at the top of `main` sets the **default** process for the whole build.
- `emit <expr>;` declares a deliverable (a `Solid` or `Part`); `main` may emit several.

## Functions

```rust
pub fn gear(module: Length, teeth: Count, pa: Angle = 20deg, bore: Length = 8.0mm) -> Solid {
    require(teeth >= 8);
    return bore_hole(cylinder(module * teeth, 6.0mm, datum_z()), bore, datum_z());
}
```

- `pub? fn name(arg: Type [= default], ...) -> RetType { ... }`.
- **Arguments may have default values** (replacing v1 `param` defaults); omitted at the call site.
- **Calls accept positional and/or named arguments**: `gear(module: 2.0mm, teeth: 17)` or
  `gear(2.0mm, 17)`. Named args may be reordered; defaults fill omitted args.
- Return types (implemented): `Solid`, `Part`, `StandardPart`, or a scalar (`Length`, `Count`,
  `Angle`, `Real`, ...). A `Solid` **auto-casts to `Part`** when a `Part` is expected (e.g.
  `-> Part { return some_solid; }`). The grammar parses only `type := ident`, so a return type is
  always a single named type.
- **PLANNED / not yet implemented** (a future milestone): a tuple return `(Solid, Solid)`, a
  `Map<K, V>` of solids/parts, and a function returning a *list* of parts. The grammar does not yet
  parse tuple or generic (`Map<…>`) types, so these forms are not available today.

## Parts and the per-part process

- `Solid` is one atomic b-rep. A `Part` is EITHER a single `Solid` (a `Solid` auto-casts to a
  `Part`) OR a **composition of sub-parts joined by connectors**.
- Build a composite part with **`assembly(a, b, ...) -> Part`**. Its members are sub-parts
  (a `Solid` auto-casts; a member may itself be a composite `Part` — **assemblies nest
  recursively**, and the solver flattens the nested connector graph to place every leaf);
  their relative positions are **DERIVED from the connector graph**
  (`connect` / `bolt` / `mesh` declared in the same scope), never written as coordinates. The
  result keeps each member a distinct sub-part — it is *not* fused. (Contrast `union`, which
  fuses solids into one anonymous `Solid`; `union` is **not** how parts are assembled.) A
  purchased norm part joins a composition through a connector (e.g. `bolt(a, b, screw)`), not as
  a direct `assembly(...)` member. The solver places the members from a ground sub-part, the
  no-loose-parts check flags any member with no connector path to ground, and `datum assembly`
  prints the derived positions.
- A composite `Part` **exposes its members' still-OPEN interfaces** by name: `sub.deck`
  resolves to a member interface named `deck` that the sub-assembly did NOT consume with
  an internal connector. This lets a sub-assembly built by one function be mated into a
  larger assembly by another — `bolt(sub.deck, lid.inner, screw)`. The name must be
  unambiguous (one open member interface) — else a localized error (E0316 none / E0317
  ambiguous); a consumed (internally-bolted) interface is not exposed.
- Every `Part` has a **`process` field**, `null` by default → resolves to `main`'s default.
- Override per part by assigning the field: `part.process = cnc_mill;`. Because a part may
  contain sub-parts with different processes, the process lives on each `Part` value, not on the
  function. (Assign it on a let-bound part before `emit`-ing/`assembly`-ing it.)
- Built-in process idents: `fdm`, `sla`, `cnc_mill`, `turning`, `casting` (their parameters —
  min wall, draft, tool radius — live in the Rust process table, replacing v1's `target ... {}`).

## Preserved from v1 (unchanged semantics, lower to the same IR)

- Builders: `cylinder`, `bore_hole`, `union`, `datum_z`, accessors `mesh` /
  `center_distance` / `clearance` / `interference`.
- **Gears (real involute teeth):** `spur_gear(module, teeth, pa, width) -> Solid` and
  `helical_gear(module, teeth, pa, width, helix) -> Solid` extrude the involute tooth
  profile (ISO 53 full-depth: addendum = module, dedendum = 1.25·module, tip radius =
  module·(teeth+2)/2) — NOT a plain disk. A non-zero helix angle twists the extrusion
  into helical teeth (twist = width·tan(helix)/pitch_radius; a meshing pair uses
  opposite hands). Drill the bore with `bore_hole`; the pitch diameter (module·teeth)
  is what `center_distance` / `mesh` read. A meshing pair's conjugate flanks contact
  (clearance ~0) without interpenetrating (`interference <= 0`). A gear CHAIN (an idler
  train — each gear meshing at most two neighbours in a line) places and meshes; a gear
  HUB (one gear meshing 3+ others) needs a per-branch bearing angle and is rejected (E0420).
- Contracts/interfaces: `require(...)`, `ensure(...)`, `obligation(pred, process)`,
  `provide(face, Signature{...})`, `connect(a, b)` (an optional 3rd argument
  `connect(a, b, distance)` sets an explicit gear-mesh centre distance, overriding the
  nominal `m·(z1+z2)/2` — places real gears apart for clearance or close for interference),
  and the M4 connectors (`bolt(...)`, etc.).
- `struct` interface-signature declarations; unit-suffix literals (`2.0mm`, `20deg`); dimensioned
  types `Length`/`Angle`/`Count`/`Real`; fit classes (`H7`); norm builders (`cap_screw`,
  `hex_nut`, `ball_bearing`).

## 2D sketches → 3D (extrude / revolve / loft)

Build a solid by sweeping a **2D profile**. A profile is either a full `circle(d)` or a
`sketch(...)` of head-to-tail segments.

**Segment builders** (each returns a `Segment`, consumed only inside `sketch(...)`). All
coordinates are **ABSOLUTE `(x, y)` Length** values in the profile's local plane:
- `start(x, y)` — the path's start point. A sketch **must begin with `start`**, and it may
  appear only once.
- `line(to_x, to_y)` — a straight line from the previous point to `(to_x, to_y)`.
- `arc(via_x, via_y, to_x, to_y)` — a 3-point circular arc from the previous point THROUGH
  `(via_x, via_y)` to `(to_x, to_y)`. The via point fixes the radius and turn direction; if
  the three points are collinear it is a hard error (it defines no circle).
- `spline(x1, y1, ..., xn, yn)` — a B-spline through each `(x, y)` point (>= 2 points; an odd
  coordinate count is rejected, E0435).

**Profile builders** (each returns a `Sketch`):
- `sketch(seg, ...)` — folds the ordered segments into a closed, CCW-canonical loop. The path
  is always treated as CLOSED: the last point is connected back to `start` automatically. The
  winding is normalized to CCW, so extrude/revolve/loft never receive an inside-out profile.
- `circle(d)` — a full circle of diameter `d`, centred at the origin.

**Section builder** (returns a `Section`, for `loft`):
- `section(profile, z)` — a `Sketch` placed at height `z`.

**Solid builders** (each returns a `Solid`):
- `extrude(profile, height [, twist])` — embeds the profile `(u, v) -> (X, Y)` and sweeps it
  `+Z` by `height` (a prism). `twist` is an **optional trailing positional `Angle`** arg
  (default `0deg`, capped at 45° to avoid self-intersecting sweeps, E0436); a non-zero twist
  spins the section as it rises (a twisted prism).
  **`extrude(circle(20mm), 12mm)` is exactly `cylinder(20mm, 12mm)`.**
- `revolve(profile, angle)` — embeds the profile `(u, v) -> (radius = u, height = v)` and
  revolves it about the `+Z` axis. Every `u` must be `>= 0` (it is a radius from the axis). A
  full `360deg` revolve may touch the axis (`u = 0`, e.g. a sphere); a **partial** revolve
  needs a strictly off-axis profile (`u > 0`) or it makes a degenerate zero-radius edge.
- `loft(section, ...)` — skins a solid through two or more `section`s. `loft` consumes
  `Section` values (each carries its own `z`), not bare sketches, and the section z-values
  must be **strictly increasing** in the order written.

The plane convention: extrude/loft embed `(u, v) -> (X, Y)` and sweep `+Z`; revolve embeds
`(u, v) -> (radius = u, height = v)` about `+Z`. A `Sketch`/`Section`/`Segment` is not a
`Solid`: passing one where a solid/part is required (to `union`, `emit`, ...) is rejected
(E0439).

Examples: `examples/sketch_extrude_bracket.datum` (a rounded bracket footprint extruded),
`examples/turned_profile.datum` (an off-axis L-profile revolved into a turned bushing),
`examples/lofted_transition.datum` (two circles lofted into a round-to-round reducer).

## Packaging / insertion bevels

Generate **packaging** for a part: an enclosing block with a cavity cut out, sized to receive
the part, plus an **insertion lead-in bevel** at the opening so the part guides itself in.

- `pocket(part, clearance)` — a plain box cavity. Returns a `Solid`.
- `pocket(part, clearance, bevel_depth, bevel_angle)` — with an insertion lead-in. The bevel
  depth (`Length`) and angle (`Angle`) are **optional trailing positionals**: supply **both or
  neither** (an arity-3 call is rejected).
- `packaging(part [, clearance [, bevel_depth [, bevel_angle]]])` — the high-level form with
  sensible **defaults** so `packaging(part)` works: `clearance = 0.3mm`, `bevel_depth = 3mm`,
  `bevel_angle = 30deg`. It always builds a beveled pocket.

The first argument must be a **part or solid** (a sketch/section is rejected, E0510).

**The cavity = the part's AXIS-ALIGNED BOUNDING BOX grown by `clearance` on every side** (a
rectangular box pocket) — a **LOCKED approximation**, NOT a true Minkowski offset of the part's
b-rep (an exact offset of an arbitrary b-rep is fragile around concave corners / gears / splines
and is out of scope). The part's bounding box is computed **symbolically** from the IR (no
kernel), so packaging lowers on both the dependency-free stub and the OCCT backend. The block
grows the cavity by a wall thickness (`wall = max(2mm, clearance·2)`).

**The lead-in bevel is a truncated-pyramid (frustum) CUT at the opening**, NOT a kernel chamfer:
at the cavity mouth (its `+Z` opening) a frustum whose bottom rectangle equals the cavity
cross-section and whose top is grown by `bevel_depth · tan(bevel_angle)` on each side is cut
away, over a height of `bevel_depth`. So the mouth flares **wider toward the top** — the lead-in
that guides the part in. It is built from existing primitives (two rectangle sketches + a `loft`
+ a `cut`); no FFI edge selection is involved.

The packaging is **3D-PRINTED** (a complex printed cavity): give it `process fdm`. It classifies
as a freeform part for manufacturing (additive prints it fine).

Error codes: **E0510** (target is not a part/solid), **E0511** (`bevel_angle` not strictly in
`(0°, 90°)`), **E0512** (`bevel_depth >= cavity depth`), **E0513** (the part's bounding box is
unavailable, so the cavity cannot be sized).

Example: `examples/packaging_pocket.datum` (a cylindrical part → a beveled insertion pocket,
3D-printed to a real STL).

## Manufacturability (`datum manufacture`)

`datum manufacture <FILE-or-DIR>` answers a single **static** question for each emitted
deliverable: *can this part be made by its effective process?* It is **kernel-free** — it reads
the parametric IR, the 2D sketch profiles, and the built-in process parameters only (no OCCT) —
and it **never fabricates a PASS**: an undecidable verdict is reported `INDETERMINATE`, not
silently passed (the same discipline the obligation discharge engine uses).

**Geometry classes** (keyed on the *construction* — the sketch profile, the revolve angle, and
axis-coincidence — never the top builder name alone):
- **Axisymmetric** — a solid of revolution about `+Z`: a `cylinder`, an `extrude(circle(...))`,
  a **full** `revolve(profile, 360deg)`, a coaxial `union` of those, a coaxial `bore_hole` of
  one. A **partial** revolve (a sector) is NOT a solid of revolution → classified Freeform.
- **Prismatic** — a constant cross-section prism with a planar `XY` base: an `extrude` of a
  polygon/arc profile (no twist), or a (spur) gear blank.
- **Freeform** — anything not *provably* axisymmetric or prismatic (a `loft`, a twisted
  `extrude`, a **helical** gear, a partial revolve). The conservative default.

A `spur_gear` blank is **Prismatic** (teeth need hobbing/milling — a gear is *not* a turned
feature); a `helical_gear` is **Freeform** (twisted teeth).

**Per-process verdict** (using each part's effective process):
- **fdm / sla** (additive) — **Manufacturable for any class** (additive prints anything).
- **turning** — Manufacturable **iff** Axisymmetric{full} **and** turning-chuckable (a
  cylindrical OD with grip length `>= 0.5·OD`). Else NOT MANUFACTURABLE: **E0500** (class
  mismatch — not a solid of revolution) or **E0501** (OD too short to grip).
- **cnc_mill** — Manufacturable **iff** (Prismatic or Axisymmetric) **and** mill-chuckable
  **and** the tool-reach pre-check does not fail. A freeform part is **E0502**; an authored
  concave fillet tighter than the tool radius is **E0503**; a true-3D-reach / enclosed-void
  question is `INDETERMINATE` (requires a kernel).
- **casting** — `INDETERMINATE` for any `extrude`/`union` (vertical extrude walls have **0°
  draft**, unprovable statically — **E0505**); a full `revolve` gets a best-effort re-entrant
  undercut check (via `min_u` monotonicity) but its draft is still unverifiable statically. We
  **never** fabricate a casting PASS.

**Honest approximations, called out in the report:**
- *Tool-reach* is a **conservative, sketch-level** pre-check: it walks a prism profile's
  authored `arc` segments and flags the smallest **concave** fillet radius `< tool_radius`. It
  catches **authored-arc fillets only** — it cannot see concavities formed by the boolean
  interaction of features (those are `INDETERMINATE`). It is a separate, clearly-labelled check
  from `datum assembly`'s 3D fastener-accessibility scan; it does not contradict it.
- *Chuckability* is a **dims approximation**, not a fixture simulation: a Prismatic extrude has
  a planar `XY` base *by construction* (we say so); a round part milled is a *warning* ("clamp
  on the OD in a collet / machine a flat first"), not a fail.

Every NOT line names the failing constraint **and** a concrete fix (e.g. "increase the fillet
radius to `>= 1mm`, or use fdm/sla"), with a source caret to the disqualifying builder. `datum
manufacture` exits nonzero **iff** any part is NOT MANUFACTURABLE; an `INDETERMINATE` is a soft
fail (reported loudly, exit 0). `datum build` / `datum verify` print the same block as a
**non-fatal report by default**; the opt-in `--fail-on-unmanufacturable` flag flips their exit
code to nonzero when any part is NOT MANUFACTURABLE.

Examples: `examples/turned_profile.datum` (a full revolve → MANUFACTURABLE for turning),
`examples/not_millable.datum` (a 0.5 mm concave fillet under a 1 mm `cnc_mill` tool → NOT
MANUFACTURABLE, E0503, with a fix).

## Multi-step manufacturing (process plans)

Some parts need **more than one process, in order** — a shaft is *turned* (the round body,
gripped by its OD) and then *milled* (the prismatic drive boss, clamped on the just-turned OD).
A part declares that **ordered routing** with `route(...)`:

```rust
let shaft = drive_shaft();
shaft.process = route(turning, cnc_mill);   // turn the body, then mill the boss
emit shaft;
```

`route(...)` is **variadic** (`>= 1` step; datum has no list literal, so it mirrors `union`'s
shape) — each argument is a built-in process ident. A **single** step still works:
`part.process = cnc_mill;` is the single-process path (a route of one). An empty `route()` is
**E0520**.

`datum manufacture` reports a routed deliverable as a **numbered routing** instead of the
single-process block:

```
Routing for shaft [turning -> cnc_mill]:
  1. turning: produce axisymmetric core (OD 20mm, chuck on OD) — OK
  2. cnc_mill: mill the prismatic feature (clamp on the turned OD 20mm) — OK
route: 2 step(s), all chuckable, OK
```

**The routing rule (honest scope).** The IR has *one* opaque construction graph per part — no
core-vs-features split — so the check proves only what the **top-level construction members**
show (exactly what the classifier descends): a `union`'s inputs are the candidate features; a
non-union is a single member. Each member is classified, then the steps, in order, must **cover**
them:
- a `turning` step covers an **Axisymmetric{full}** member (it grips the OD);
- a `cnc_mill` step covers a **Prismatic** member (it clamps a flat — on the *turned OD* if a
  turning step preceded it);
- an additive (`fdm`/`sla`) step covers **any** member.

A route is **MANUFACTURABLE** iff every member is covered by some step *and* no step is left with
nothing to produce. `route(turning, cnc_mill)` on a `union(coaxial-cylinder, prismatic-boss)` is
the canonical pass.

**Honest `INDETERMINATE` where undecomposable (we never rubber-stamp).** If the part is a single
monolithic body the steps cannot prove a member for — a single `loft`/freeform body, or members
no step covers — the route is **`INDETERMINATE`** (a loud **soft** fail, exit 0, *never* a
fabricated pass): *"route(...) cannot be verified: this part is not decomposable into [steps]
from its construction graph."* A step that genuinely cannot be produced for a **known-class**
part — e.g. `route(cnc_mill, turning)` where no member is axisymmetric for the turning step — is
the confident hard fail **E0521** (the first failing step is named; `datum manufacture` exits
nonzero). Intermediate work-in-progress geometry between steps is **not** modeled (out of scope).

Example: `examples/multi_step_part.datum` (a `union` of a coaxial cylinder + a prismatic boss
routed `route(turning, cnc_mill)` → a 2-step MANUFACTURABLE routing).

## Removed from v1

- Top-level `param NAME: T = v;` declarations → **function arguments with defaults**.
- Top-level `target NAME = PROCESS { ... };` declarations → **built-in process idents** + the
  `process` default in `main` + the per-part `process` field.

## Worked example — `examples/gear_pair/` (a module)

`examples/gear_pair/main.datum`:
```rust
fn main() {
    process fdm;
    emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
}
```

`examples/gear_pair/gears.datum` (same module — visible to `main.datum` with no import):
```rust
struct Bore     { d: Length, fit: FitClass }
struct GearMesh { module: Length, pa: Angle, teeth: Count }

pub fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Part {
    let g1 = gear(module, z1, pa, 8.0mm);
    let g2 = gear(module, z2, pa, 8.0mm);
    connect(mesh(g1), mesh(g2));        // unifies the meshes AND derives g2's position
    ensure(center_distance(g1, g2) == module * (z1 + z2) / 2);
    obligation(clearance(g1, g2) >= 0.2mm, fdm);
    return assembly(g1, g2);            // a composite Part: two placed gears, not a fused Solid
}

fn gear(module: Length, teeth: Count, pa: Angle = 20deg, bore: Length) -> Solid {
    require(teeth >= 8);
    let pitch_d: Length = module * teeth;
    require(bore < pitch_d - 4.0 * module);
    let axis: Axis = datum_z();
    let body = bore_hole(cylinder(pitch_d, 6.0mm, axis), bore, axis);
    provide(body.inner, Bore { d: bore, fit: H7 });
    provide(body.axis,  GearMesh { module: module, pa: pa, teeth: teeth });
    return body;
}
```

## CLI under v2

`datum build <FILE-or-DIR> -o out.stl`, `datum check`, `datum verify`, `datum assembly`,
`datum manufacture`, `datum optimize` all take a `.datum` file or a module directory; the
deliverable is whatever `main` emits (a single emit is the default deliverable; multiple emits
are named by index/fn). `datum manufacture` is kernel-free (it needs no OCCT); `datum build`/
`datum verify` accept `--fail-on-unmanufacturable` to gate on the static manufacturability
report.
