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
- Imports are **project-relative and sandboxed**: the resolved path must stay inside the
  project root (the entry module's parent directory). An **absolute** path, a `../..` that
  climbs out of the tree, or a symlink pointing outside is rejected with `E0389` — no file
  outside the project can be read as a module.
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
`datum optimize` all take a `.datum` file or a module directory; the deliverable is whatever
`main` emits (a single emit is the default deliverable; multiple emits are named by index/fn).
