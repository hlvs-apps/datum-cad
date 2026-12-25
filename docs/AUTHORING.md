# datum CAD — AI Author Guide (v2)

You are generating **datum** source: a small, deterministic, fully type-checked CAD
DSL. The compiler is the judge. Your job is to emit a program that passes
`datum check`, then (if asked) `datum build`/`datum verify`. This guide is the
single reference you read before generating. Every signature, rule, error code, and
example here was extracted from the Rust compiler at `crates/datum-core/src/` and
verified by compiling against the real `datum` binary (the default build, **with the
geometry kernel on**).

Treat your own output as **untrusted code the compiler will reject**. Generate, run
`datum check`, read the `[Exxxx]` code and its message, repair, repeat. Do not invent
syntax. If a form is not shown here, it does not exist.

---

## 1. Mental model

- **Deterministic & total.** Same source ⇒ same result, always. There is no I/O, no
  randomness, no unbounded loop. The only loop (`for`) is bounded and fuel-limited.
- **Dimensioned & type-checked.** Numbers carry units (`mm`, `deg`, `rad`, `N`, `kN`,
  `MPa`, `GPa`) and a dimension (Length / Angle / Count / Force / Stress / …). Products
  and quotients derive new dimensions (`mm * mm` is an `Area`, `N / mm²` is a
  `Stress`), but the checker rejects `Length + Angle`, `Force + Length`, assigning an
  `Area` to a `Length`, etc. You cannot "just add numbers" — the dimensions must work
  out.
- **Composition, not coordinates.** You build solids with builders, expose named
  faces as typed **interfaces** (`provide`), and join parts through **connectors**
  (`connect`, `bolt`). Part positions are *derived* from the connector graph; you
  never write absolute x/y/z coordinates.
- **Contracts.** `require`/`ensure` are checked at build time; `obligation(...)` is a
  measured post-build predicate (e.g. teeth don't interpenetrate) discharged against
  real geometry by `datum verify`/`datum build`.
- **The grammar is intentionally tiny.** No if-expression, no `while`, no maps, no
  user types beyond `struct`, no boolean operators. See §9 for the explicit
  not-supported list. Generating an unsupported form is the most common failure mode;
  avoid it up front.

---

## 2. Program skeleton

A program is a set of top-level **items**: `import`, `import_geometry`,
`import_assembly`, `import_font`, `struct`, `fn` and `context` (in any order, no top-level header). The entry
point is `fn main`, which:

- takes **no parameters** and returns unit;
- is the **only** function where `process <id>;` and `emit <expr>;` are allowed;
- **must `emit` at least one deliverable** (a `Solid` or `Part`), or you get `E0391`.

The minimal valid program:

```datum
fn main() {
    process fdm;                 // build default process (optional but recommended)
    emit bushing();              // at least one emit is REQUIRED
}

fn bushing(outer_d: Length = 20.0mm, bore_d: Length = 8.0mm, height: Length = 12.0mm) -> Solid {
    require(bore_d < outer_d);
    let axis: Axis = datum_z();
    let blank = cylinder(outer_d, height, axis);
    return bore_hole(blank, bore_d, axis);   // a non-unit fn MUST end with a top-level return
}
```

If there is **no `fn main`**, the entire program is rejected with `E0390` *before
any other check runs* — so always include `fn main` with an `emit`.

### Modules (Go-style directories)

A "program" given to the CLI is either a single `.datum` **file** or a **directory**
of `.datum` files. All files in one directory share one module scope (like a Go
package): sibling files see each other's top-level items with **no import**. Use
`pub` to expose an item to *other* modules; `import "subdir/name";` binds the alias
`name` (last path segment, `.datum` stripped) for `name::item` qualified access.

```
gear_pair/
  main.datum     # fn main lives here; calls gear_pair() with NO import (same module)
  gears.datum    # pub fn gear_pair(...), private helpers + structs
```

Pass the **directory** to the CLI: `datum check gear_pair`. Imports are sandboxed to
the project root: an absolute path, a `..` escape, or a symlink out is `E0389`; an
import cycle is `E0387`.

**Sharing helpers between single-file deliverables.** A single file is a module too:
`import "common.datum";` binds the alias `common`. Keep the shared builders in one file
(mark them `pub`) and import it from each deliverable:

```
brackets/
  left.datum     # import "common.datum";  fn main() { ... emit common::bracket(20.0mm); }
  right.datum    # import "common.datum";  fn main() { ... emit common::bracket(30.0mm); }
  common.datum   # pub fn bracket(w: Length) -> Solid { ... }   (no fn main)
```

`datum build brackets/left.datum -o left.step` builds one deliverable (a folder whose
files each declare `fn main` is a folder of scripts, so each compiles alone). A missing
or misspelled import is one `E0381` at the `import`; importing a non-`.datum` file is
`E0381` (use `import_geometry` for STEP/STL); a non-`pub` helper is `E0385`.

A deliverable can ALSO be the library: importing a file that has its own `fn main` is
fine — only the entry file's `main` runs (the imported one is inert), so `bracket.datum`
(`fn main` + `pub fn bracket`) builds on its own AND an assembly file can
`import "bracket.datum";` and call `bracket::bracket(...)`.

### Importing foreign geometry (`import_geometry`)

`import_geometry <name> "path";` references an external **STEP/STL** B-rep as an
**immutable** module-scoped `Solid` (Pillar 5) — a bought connector, a customer's
casting, a PCB you did not design and cannot edit. The bound name is a full
first-class `Solid`: **measurable**, a **boolean operand** (`union`/`bore_hole`/`cut`),
and a **connector endpoint** (placed by `connect`/`bolt`, never coordinates). The one
thing it is **not** is editable in place — see the E0449 note below.

```datum
import_geometry cube "vendor/cube.step";   // project-relative, SAME E0389 sandbox as `import`

fn main() {
    process cnc_mill;
    // Boolean it against geometry YOU built (the foreign cube is an ordinary operand);
    // editing the RESULT of the boolean is fine — that result is your derived solid.
    // bore_hole sizes its cutter from the blank's IR-known +Z extent, so drill the
    // heightable plate BEFORE fusing the foreign cube (a union containing a foreign
    // B-rep has no IR-knowable through-extent → E0465).
    let plate   = box(40.0mm, 40.0mm, 12.0mm);
    let drilled = bore_hole(plate, 6.0mm, datum_z());
    let part    = union(drilled, cube);
    emit part;
}
```

A `#name` after the path imports only that PRODUCT (or sub-assembly) of a STEP file, at its place
in the file — `import_geometry feld "vendor/ref.stp#spielfeld_asm v8";` (exact name; none of that
name is `E0498`).

You also place it like any part — a **connector**, never x/y/z:

```datum
struct Bore  { d: Length, fit: FitClass }
struct Shaft { d: Length, fit: FitClass }
import_geometry pin "vendor/cube.step";

fn main() {
    process cnc_mill;
    let sock = bore_hole(cylinder(40.0mm, 12.0mm, datum_z()), 8.0mm, datum_z());
    provide(sock.inner, Bore  { d: 8.0mm, fit: H7 });
    provide(pin.seat,   Shaft { d: 8.0mm, fit: g6 });
    connect(sock.inner, pin.seat);          // the pin's position is DERIVED, never authored
    emit assembly(sock, pin);               // flows through the DOF/collision/insertion solver
}
```

- **No in-place edit (`E0449`).** A bought part has no construction history, so you
  cannot `shell` it or run a **selective** `fillet_edges`/`chamfer_edges` against a
  named tag (`cube.face_top`, `cube.edge_vertical`) it never built — that is `E0449`.
  Booleans are fine (they make a *new* solid), and the **all-edges** `fillet`/`chamfer`
  (or `.edge_all`) rounds the *whole* foreign body. Design the tray/socket from a
  `box`/`cylinder` you *can* tag, then boolean or connect the imported part to it.

- The path is a string literal in this item (never a `Text` value) and the placement is
  **only** via connectors — both hard limits stay intact.
- The asset must live **inside the project tree** (the E0389 sandbox forbids an
  absolute path / a `..` climb / a symlink out). Commit small fixtures under e.g.
  `examples/vendor/`; you cannot import a file in `/tmp`.
- The file extension picks the format: `.step`/`.stp` → STEP, `.stl` → STL; anything
  else is `E0447`.
- **`datum check` reads NO file** — it only type-checks the binding. The asset is read
  once at `datum build`/`datum verify`. A missing file at build is `E0445`, a
  malformed one `E0446`. The bytes are pinned by a deterministic content hash so the
  *same file* always yields the *same geometry*.

#### Designing packaging against a bought part: `pocket_to_fit` + `insertion_bevel`

The headline Pillar-5 use case (Phase 3): size a **pocket** to a bought part's mating
feature and add an **insertion bevel** (lead-in chamfer) so it self-guides in — with the
fit **compiler-verified**, not hoped. You **never type the foreign part's size**: it is
**measured** off the part at build time.

- **Name the mate feature** with a `.mate_*` accessor on the imported solid — the
  dominant analytic feature, resolved by the same deterministic ε-tie-broken §3 rule the
  `.face_*`/`.edge_*` tags use (never kernel order):
  - `.mate_outer` — the dominant **outer cylinder** (a plug entering your pocket);
  - `.mate_bore` — the dominant **inner cylinder** (a hole a boss plugs into);
  - `.mate_face` — the planar **seating face** (the flat it rests on).
  A `.mate_*` that names nothing is `E0450`; an ambiguous one `E0451`; on an STL mesh
  (no clean analytic feature) it is `E0448`.
- **`pocket_to_fit(base, mate, fit)`** sizes a coaxial pocket in `base` from the part's
  **measured** mate Ø + the `fit`'s clearance band. The pocket is the `H7` datum hole;
  `fit` is a single **shaft** class — `g6`/`f7` (a running clearance), `k6` (transition),
  `p6`/`s6` (a press). An invalid fit (a *hole* where a shaft is wanted) is `E0452`; a
  pocket that would exceed the base wall is `E0456`.
- **`insertion_bevel(pocket, mouth, mate, clearance, lead_in, fit)`** ramps the pocket
  `mouth` edges so the part self-guides in; the chamfer setback is **derived** from
  `clearance` + `lead_in` (not an authored raw setback). A non-positive/too-deep
  `lead_in` is `E0453`; a non-positive/too-large `clearance` is `E0454`; a derived
  setback too large for the mouth edge is `E0455`. (Positional args; the
  `clearance:`/`lead_in:`/`fit:` spellings are documentation sugar only.)
- **The fit is VERIFIED.** Both builders **auto-emit** a `clearance(pocket, part) >= 0`
  and an `interference(pocket, part) <= 0` obligation, measured against the **real**
  imported B-rep at `datum verify`/`datum build`: a too-tight pocket **hard-fails**
  (exit 1) with a measured value, a near-tangent one is **INDETERMINATE** (exit 3). You
  may add a tighter explicit gap (`obligation(clearance(cradle, part) >= 0.1mm, fdm)`).

```datum
import_geometry plug "vendor/plug.step";          // a bought Ø12 cylindrical plug

fn main() {
    process fdm;
    let tray   = box(60.0mm, 40.0mm, 25.0mm);      // a solid cradle block
    let pocket = pocket_to_fit(tray, plug.mate_outer, g6);          // pocket Ø DERIVED from the measured plug
    let cradle = insertion_bevel(pocket, pocket.edge_top, plug.mate_outer,
                                 0.15mm, 3.0mm, g6);                 // a 3mm lead-in ramp
    emit assembly(cradle);                          // verifies the fit against the real B-rep
}
```

Change the part file and the pocket **re-sizes from the new measured mate Ø and
re-verifies** — that is "design packaging against a bought part," with the compiler as
the judge. (See `examples/packaging_tray.datum`.)

#### Carving a slide-in channel for a non-round insert: `insertion_channel`

When the bought part is **non-round** or **re-entrant** (a waisted spool, a stepped or
undercut body) and must **slide past** a body's path-blocking material, a plain pocket is
not enough: a `cut` at the seat leaves a mouth the insert's widest leading section cannot
pass, so the part is physically **trapped**. `insertion_channel` carves a **swept clearance
channel** — the union of the insert's silhouette along the whole travel — so the tunnel is at
least as wide as the widest section everywhere and the insert slides clean.

- **`insertion_channel(base, insert, entry_face, depth, clearance)`** carves the channel into
  a `box` `base` along `entry_face`'s **outward normal** (there is no raw `Axis` argument — you
  name a face, the axis follows), seating the insert `depth` deep with a radial running
  `clearance`. `entry_face` is a `.face_*` on the base (`base.face_top` / `face_xmax` / …).
- **The fit is verified by `datum assembly`** (not an emitted obligation): it sweeps the seated
  insert down the entry normal against the carved body and confirms a clean path + a ~0 seat
  overlap; a channel that does not clear its insert **hard-fails**.
- **Siblings:** `insertion_channel_fit(…, fit)` takes the clearance from an ISO **clearance**
  shaft class (round-dominant inserts); `insertion_channel_through(…)` lets the channel breach
  the far wall (an open-bottom channel). The insert must be **STEP**.

```datum
import_geometry widget "vendor/widget.step";          // a re-entrant spool a pocket would trap

fn main() {
    process fdm;
    let block  = box(60.0mm, 40.0mm, 30.0mm);
    let carved = insertion_channel(block, widget, block.face_top, 20.0mm, 0.3mm);  // axis = +Z
    emit assembly(carved);                              // datum assembly verifies the channel clears
}
```

**`insertion_channel` vs `pocket_to_fit`.** Use **`pocket_to_fit`** (+ `insertion_bevel`) for a
**round** part pressed/seated into a clearance/interference pocket — the fit is a diametral
press/running class. Use **`insertion_channel`** when the part is **non-round or re-entrant** and
the goal is to **slide it past path-blocking material** in a straight line — the channel clears
the swept envelope a pocket would trap. (See `examples/insertion_channel.datum`.)

### Importing a MULTI-BODY assembly (`import_assembly`) + inferring its motion

`import_assembly <name> "path.step";` is the **multi-body sibling of `import_geometry`**: it
references a STEP that contains **several solids** and binds them as **one immutable, module-scoped
`Part`** (not a single `Solid`). Same `Str` token, same E0389 project-root sandbox; there is **no
`as` alias**, and — being a `Part` (many bodies) — it **never casts back to a `Solid`**.

```datum
import_assembly bayonet "vendor/bayonet_assembly.step";   // a STEP holding two mounted bodies

fn main() {
    process cnc_mill;
    emit bayonet;             // the members are separated (non-fused) at build time
}
```

- **`datum check` reads no file and does not know the member count.** The members are separated
  only at build/`robot-plan` time, when the STEP's `TopAbs_SOLID`s are exploded into a **non-fused
  compound** (a `union` would weld them and destroy the inter-part clearance gap).
- **Deterministic member order** — sorted by **centroid, then volume**, so the same file always
  yields the same order across kernels and re-exports. Indistinguishable **symmetric twins** (equal
  centroid *and* volume) are refused, not guessed (`E0466`). An STL (or a solid-free STEP) has
  nothing to separate → `E0448`; so is a body that the file calls a solid and whose triangles make none.
- **Surfaces beside the solids are left out**, with the warning `W0448` that names their product: they
  are no members and no obstacle to any check. If one stands for a part, export that part as a solid.

**Why import a multi-body STEP: inferring the assembly motion.** Run

```sh
datum robot-plan design.datum -o out/ --infer
```

and the robot plan's motion is **recovered from the mounted geometry** — with **no declared
connector**. The two members are analysed as **(member-0 = ground, member-1 = moving)**; the moving
part gets the inferred `[Insert]` (a coaxial slip fit) or `[Insert, Twist(θ)]` (a bayonet, whose
unlock twist is found by a **bounded, deterministic** angular search). It reproduces the same
`plan.json` + per-part sheets the *declared* `bayonet(a, b, angle)` + `robot-plan` path emits, but
from geometry alone. Only the **two-body** slice is supported today. The heuristic is deliberately
**honest**: if the mating axis, the straight separation, or the unlock twist cannot be *confidently*
established it is **INDETERMINATE** (exit 3, no `plan.json`), never a fabricated plan —
`E0467`/`E0472`/`E0473`/`E0604`/`E0605`/`E0606` (see `docs/ERRORS.md`). Needs the `occt` feature;
without it, exit 3.

---

### Shared configuration: a module `context`

A module's dimensions live in ONE struct value that every function of the module reads — declare
it once as a **context** (LANGUAGE.md §3.7):

```datum
// lib/params.datum
pub struct Cfg { tb: Length, ll: Length }
pub fn cfg(tb: Length = 3mm, ll: Length = 14mm) -> Cfg { return Cfg { tb: tb, ll: ll }; }
context c: Cfg = cfg();
// lib/parts.datum — any function of `lib` reads `c` (no parameter, no `let c = cfg();`)
pub fn board(len: Length) -> Solid { return box(16mm, len, c.tb); }
```

- Inside the module `c` is passed down by itself; **never** write `f(c: …)` there (`E0123`) and
  never name a parameter / `let` / loop variable `c` (`E0122`).
- From OUTSIDE (`fn main`, a test file, a module without the declaration) set it by NAME where you
  enter the module, overriding only what differs through `cfg`'s default arguments:
  `lib::board(40mm, c: lib::cfg(tb: 4mm))`. Omitted, it is the default `cfg()`.
- `fn main` cannot read `c` itself (`E0127`); call a function of the module that returns what you
  need. A one-off variant inside the module is an ordinary parameter (`fn board(len: Length,
  t: Length = c.tb)`).
- `datum check` prints a note `N0002` at every call that enters the context.

### Describe every exported parameter (`///`)

A parameter someone may change outside datum — every argument of an exported part function and
every field of its `context` — needs a **description**: a `///` doc comment (LANGUAGE.md §1.1).
The parametric export carries it, verbatim, as the parameter's comment (Fusion: the comment column
of the parameter dialog, docs/targets/FUSION.md §3.4) — for someone with only the Fusion document
it is the only explanation there is. datum adds the documents the parameter changes and its range;
say what PHYSICALLY changes and what special values mean, short (one line, under 160 characters,
`W0961`), in the team's language:

```datum
pub struct Cfg {
    tb: Length,   /// Dicke der Schalbretter (radial, innen am Turm)
    ll: Length,   /// Länge der Lenker (Drehpunkt zu Drehpunkt)
}
pub fn maschine(
    /// Hub des Jochs: 0 = Führung, 9,28 mm = Freigabe
    hub: Length,
) -> Part { … }
```

- `///` above the item, or ONE `///` after it on its line (it describes the item that ends on
  that line); both at once is `E0960`. A struct field's `///` also describes the constructor
  parameter of the same name — describe a context's fields once, on the struct.
- A plain `//` is never exported — keep implementation notes there.
- An exported parameter without a description is `W0960` at export (it names the parameter and
  points at its declaration).

## 3. The type system (what is assignable to what)

Types you can write as an annotation: `Length`, `Angle`, `Count`, `Dimensionless`,
`Bool`, `Solid`, `Part`, `Axis`, `Profile`, `Path`, `Surface`, `FitClass`, `StandardPart`, `Material`,
`Spring`, `SpringGuide`, `SpringSite`, `StopSite`, any declared
**struct name** (an imported module's `pub struct` as `alias::Name`, e.g. `lib::Seat`), plus
list `[T]` and tuple `(T, U, …)` forms. A struct value is also a RECORD: read its fields with
`s.field` (typed as declared; an undeclared field is `E0121`), so shared configuration can be
one `pub struct` + one constructor instead of a `pub fn` per value. `Face`, `Target` (process)
and `ProcessSettings` (`fdm { … }`) exist but are **not** writable annotations — they only
arise from expressions.

Where a value of type `S` is usable where `E` is expected:

1. `S == E` (identical).
2. `Count` ⇄ `Dimensionless` are interchangeable (both unit-less). A bare integer
   `17` is `Count`; `Length/Length` is `Dimensionless`; either fits a slot wanting
   the other.
3. **`Solid → Part`** (auto-cast) and **`StandardPart → Part`** (auto-cast). So a
   `Solid` can be `emit`ted, returned `-> Part`, or passed to `assembly`.
4. Lists are covariant: `[Solid] → [Part]`, `[Count] → [Dimensionless]`.
5. Tuples are pointwise: `(Solid, Solid) → (Part, Part)`, same arity.

Hard consequences (each is a real type error, `E0100`):

- `Length` and `Angle` are **never** interchangeable.
- **`Part` does NOT cast back to `Solid`.** `assembly(...)` returns a `Part`; you
  cannot `return` it from a `-> Solid` function. (`union(...)` returns a `Solid`.)
  This is the difference between the two composers.
- A list is not its element type; a tuple is not a non-tuple.

### Dimensioned arithmetic (canonical units: mm, rad, N, MPa — the mm–t–s system)

Operators: `+ - * /`, comparisons `>= > <= < ==`, unary `-`. There is **no** `%`, no
exponent, no `!=`, no boolean operators.

| op | rule | result |
|---|---|---|
| `+`, `-` | both operands same dimension (Count/Dimensionless count as one group) | that dimension |
| `*` | scalar-like (`Count`/`Dimensionless`) preserves the other operand's dimension; two dimensioned operands ADD exponents | `Length*Count→Length`, `Count*Count→Count`, `Length*Length→Area`, `Force*Length→Torque` |
| `/` | `X/scalar→X`; `X/X→Dimensionless`; `scalar/scalar→Count`; otherwise exponents SUBTRACT | `Force/Area→Stress` (`50N/(10mm*10mm) == 0.5MPa`), `Force/Length→Stiffness`, `Count/Length→1/mm` |
| `== >= …` | operands same additive group; result is always `Bool` | `Bool` |

Errors (all `E0100`): `Length + Angle`, `Force + Length`, `Stress == Force`
(incompatible dimensions); assigning a derived dimension to the wrong annotation
(`let l: Length = 2mm * 3mm;` → found `Area`). Type names for annotations: `Length`,
`Angle`, `Count`, `Dimensionless`, `Area`, `Volume`, `Force`, `Stress`, `Torque`,
`Stiffness` (and `Mass`, `Time`, `Density`). Other derived dimensions show as their
unit (`N·mm/rad`) and cannot be annotated. See LANGUAGE.md §2.3. Booleans come **only** from comparisons —
there are no `true`/`false` literals.

`module * (z1 + z2) / 2` parses as `((module * (z1+z2)) / 2)` and is the canonical
gear centre-distance: `Length * Count / Count → Length`. ✓

Division by zero and overflow-to-non-finite are hard runtime errors (`E0305` /
`E0301`), never silent `inf`/`NaN`. The same holds for the math functions (§4.2): `tan` at
a pole, `sqrt` of a negative, `atan2(0mm, 0mm)` and `asin`/`acos` outside `[-1, 1]` are
`E0485`.

---

## 4. Builtin & stdlib catalog

All builtins take **positional arguments only** (a named arg is `E0100`), but for the options of
`text_profile` and `text_width` (`stroke:`, `font:`, `align:`). `Length`
parameters require `mm`-dimensioned values; `Angle` parameters require `deg`/`rad`.

### 4.1 Builders (return geometry)

| Signature | Returns | Use it like this |
|---|---|---|
| `datum_z() ` | `Axis` | `let axis: Axis = datum_z();` — the reference axis for every builder |
| `cylinder(diameter: Length, height: Length, axis: Axis)` | `Solid` | `cylinder(20.0mm, 12.0mm, datum_z())` — note **diameter**, not radius (both **positive**, else `E0422`) |
| `cone(base_diameter: Length, top_diameter: Length, height: Length, axis: Axis)` | `Solid` | `cone(8.0mm, 4.0mm, 3.0mm, datum_z())` — an **analytic** right-circular cone/frustum (smooth side, lean export — *not* a faceted loft): **base Ø** at the axis origin (`Z = 0`), **top Ø** at `height`. For a countersink use **base = shank Ø, top = head Ø**. One Ø may be `0` (a point-tipped cone) but not both, and the two Ø must **differ** (equal Ø is a cylinder — use `cylinder`); a degenerate case → `E0469` |
| `box(x: Length, y: Length, z: Length)` | `Solid` | `box(60.0mm, 40.0mm, 5.0mm)` — axis-aligned block, one corner at the origin (all extents **positive**, else `E0422`) |
| `sphere(diameter: Length)` | `Solid` | `sphere(12.0mm)` — a solid ball of **diameter** `d`, centred on the **origin** (place it with `move`). diameter **positive** else `E0492` |
| `revolve(profile: Profile, angle: Angle[, axis_offset: Length])` | `Solid` | `revolve(circle_profile(8.0mm), 360deg, 20.0mm)` (a torus) / `revolve(polygon_profile([(5mm, 0mm), (10mm, 0mm), (10mm, 4mm), (5mm, 4mm)]), 360deg)` (a ring) — the **general** revolve: spin any profile about the line parallel to its local `+Y` at `x = -axis_offset` (default `0mm`); the result's axis is `+Z`, profile `x + axis_offset` = radius, `y` = height. angle in `(0, 2π]` else `E0428`; a profile reaching **both** sides of the axis → `E0493` (centred builders need `axis_offset` ≥ half their width); kernel failure → `E0443` |
| `revolve(width: Length, height: Length, angle: Angle, axis: Axis)` | `Solid` | `revolve(20.0mm, 6.0mm, 360deg, axis)` — a **shaft/disc/cone**: a `width`x`height` rectangular section (inner edge on the axis) revolved by `angle` about `axis` (`+Z`). A full `360deg` is a solid disc of radius `width`, height `height`. width/height **positive** else `E0427`; angle in `(0, 2π]` else `E0428` |
| `bore_hole(blank: Solid, bore_diameter: Length, axis: Axis)` | `Solid` | `bore_hole(blank, 8.0mm, axis)` — drill a coaxial through-hole (diameter **positive**, else `E0422`) |
| `cut(base: Solid, tool: Solid)` | `Solid` | `cut(box(20.0mm, 20.0mm, 20.0mm), box(10.0mm, 10.0mm, 30.0mm))` — the **general boolean subtraction** `base − tool` (unlike `bore_hole`, which is a coaxial cylinder only). Off-centre holes, channels, counterbores, pockets: build overlapping `box`/`cylinder` tools and subtract. A cut that removes **nothing** (the tool misses the base) → `E0468`; one that removes **everything** (the tool swallows the base) → `E0467` |
| `fillet(solid: Solid, radius: Length)` | `Solid` | `fillet(box(50.0mm, 30.0mm, 20.0mm), 4.0mm)` — round **all** edges of `solid` at a uniform `radius` (result is smaller in volume). radius **positive** else `E0429`; too large for the smallest edge → `E0430` |
| `chamfer(solid: Solid, distance: Length)` | `Solid` | `chamfer(box(50.0mm, 30.0mm, 20.0mm), 4.0mm)` — bevel **all** edges of `solid` at a uniform setback `distance` (result is smaller in volume). distance **positive** else `E0432`; too large for the smallest edge → `E0433` |
| `move(solid: Solid, dx: Length, dy: Length, dz: Length)` | `Solid` | `move(widget, 0mm, 0mm, 10.0mm)` — rigidly **translate** `solid` by `(dx,dy,dz)` in its own frame (volume/shape preserved). Re-frame an imported B-rep, then `union`/`cut`/`emit` it. Any finite delta is valid (`0mm`/negative included); non-finite → `E0408`. **Transforms a `Solid`, not a part's assembly placement.** `.mate_*`/`pocket_to_fit` are invariant under `move`/`rotate`, so order is free there. `bore_hole` tolerates a **pure-`+Z`** move of its blank (the cutter follows it), but an **XY** move takes the blank off the `+Z` bore axis → `E0465`; for an off-axis bore, drill BEFORE the move. |
| `cut_opt(base: Solid, tool: Solid)` | `Solid` | `cut_opt(body, drain_hole)` — the **optional** cut: like `cut`, but a tool that **misses** the base leaves it unchanged with the warning `W0491` (the build still succeeds) instead of `E0468`. For a feature that only some parameter values reach. Swallowing the base is still `E0467` |
| `mirror(solid: Solid, nx, ny, nz)` | `Solid` | `mirror(bracket, 1, 0, 0)` — **reflect** `solid` across the plane through the **origin** with normal `(nx,ny,nz)` (bare numbers like `rotate`): the **opposite-hand** copy (`1,0,0` maps `x → −x`). A proper solid, usable in any boolean. Zero normal → `E0489`; compose with `move` to mirror across another plane |
| `intersect(a: Solid, b: Solid)` | `Solid` | `intersect(cylinder(10.0mm, 20.0mm, datum_z()), slab)` — keep only the material inside **both** (clip to an envelope; a tab = `box` ∩ `cylinder`). A `union` operand keeps each body's overlap. Disjoint / only-touching operands (empty result) → `E0490` |
| `rotate(solid: Solid, ax, ay, az, angle: Angle)` | `Solid` | `rotate(widget, 1, 0, 0, 90deg)` — rigidly **rotate** `solid` by `angle` about the direction `(ax,ay,az)` through the **origin** (bare numbers: `1,0,0`=`+X`, `0,0,1`=`+Z`; need not be unit length). Zero axis `(0,0,0)` → `E0464`; `angle == 0` is a valid identity; non-finite → `E0408`. Compose with `move` to rotate about another point. `bore_hole` tolerates a rotation **about `+Z`** of its blank (it commutes with the bore), but a rotation **off `+Z`** tilts the blank → `E0465`; rotate about `+Z`, or drill BEFORE the rotation. |
| `rect_profile(w: Length, h: Length)` | `Profile` | `rect_profile(40.0mm, 20.0mm)` — a closed 2D `w`x`h` rectangle centred on the origin. Dimensions **positive** else `E0439` |
| `circle_profile(d: Length)` | `Profile` | `circle_profile(12.0mm)` — a closed circle of **diameter** `d`, built as the **exact** circle (no polygon facets). `d` **positive** else `E0439` |
| `regular_profile(n: Count, across_flats: Length)` | `Profile` | `regular_profile(6, 18.0mm)` — a regular `n`-gon sized by its **across-flats** distance (the hex-bar spanner size). `n >= 3` else `E0439` |
| `rounded_rect_profile(w: Length, h: Length, r: Length)` | `Profile` | `rounded_rect_profile(40.0mm, 20.0mm, 5.0mm)` — a `w`x`h` rectangle with corner radius `r` (a slot): **exact** straight sides and true quarter-arc corners (`2r == h` is a stadium). dims **positive**, `2r <= w` and `2r <= h`, else `E0439` |
| `surface_patch(rows: [[(Length, Length, Length)]])` | `Surface` | Draw a 2×2 through 64×64 rectangular control net in the modeling frame. Columns run along u and rows along v. Each interior pole influences its local knot spans. A 2×2 net produces a bilinear face, a 4×4 net a bicubic Bézier face. Convert the face to a solid to emit it. |
| `ellipse_profile(width: Length, height: Length)` | `Profile` | `ellipse_profile(38mm, 22mm)` — an exact ellipse centered at the origin, full diameters along X and Y. Both positive (`E0439`). Fusion keeps both diameters editable in extrusions, revolutions, arc sweeps and ordinary lofts. Re-export if the major axis changes or the diameters become equal. |
| `spline_profile(points: [(Length, Length)])` | `Profile` | `spline_profile([(6mm,0mm),(2mm,4mm),(-5mm,2mm),(-4mm,-2mm),(0mm,-3mm)])` — smooth closed outline through 3–1024 ordered landmarks. Omit the repeated endpoint. A degenerate or crossed landmark polygon gives `E0486`, a self-crossing interpolant gives `E0443` on build. |
| `line_to(end)` / `arc_through(through, end)` | `[(Length, Length)]` | Each point is an `(x, y)` pair of lengths. The arc passes through the first point on its way to the second. |
| `outline_profile(segments)` | `Profile` | A closed loop of lines and circular arcs. The last endpoint connects to the first via the first segment. See [Round is round](#round-is-round). |
| `sector_profile(r0, r1, a0, a1)` | `Profile` | An annular sector between radii `0mm < r0 < r1`, counterclockwise from `a0` to `a1` through less than one turn. |
| `polygon_profile(points: [(Length, Length)])` | `Profile` | `polygon_profile([(0.0mm, 0.0mm), (40.0mm, 0.0mm), (40.0mm, 8.0mm), (0.0mm, 20.0mm)])` — an **arbitrary** closed outline through section-local points (either winding; do **not** repeat the first point). Vertices may be computed (`(w - h * tan(lean), h)`). < 3 / > 1024 points, a repeated point, zero area or a self-intersection → `E0486` at `datum check` |
| `offset_profile(p: Profile, d: Length)` | `Profile` | `offset_profile(outline, 0.4mm)` — grow `p` outward by `d` (round convex corners), shrink when `d < 0`. An inward offset that collapses/splits the outline → `E0487` |
| `fillet_profile(p: Profile, r: Length \| [Length])` | `Profile` | `fillet_profile(rect_profile(40.0mm, 20.0mm), 3.0mm)` rounds every sharp corner; `fillet_profile(poly, [0.0mm, 2.0mm, 2.0mm, 0.0mm])` one radius **per corner** in order (polygon: authored order; rect: CCW from lower-left; `0mm` = sharp). A radius that does not fit, a wrong count, or a round base → `E0488` |
| `text_profile(content: Text, height: Length[, stroke: Length \| font: Font][, align: left])` | `Profile` | `text_profile(label("M", 6), 5mm, stroke: 0.8mm)` — exact letters, centred, `height` = a capital's. `\n` = new line, `\t` = column; `align:` takes the bare word `left` / `center` / `right`. The options ONLY by name (`E0542`). Only `extrude` takes it (`E0545`) (§6.17) |
| `text_width(content: Text, height: Length[, stroke: Length \| font: Font])` | `Length` | `require(text_width(name, 5mm) <= w - 4mm)` — the ink of the widest line |
| `extrude(profile: Profile, height: Length, axis: Axis)` | `Solid` | `extrude(regular_profile(6, 12.0mm), 25.0mm, datum_z())` — drag a 2D `profile` straight along `axis` (`+Z`) for `height` (a prism). height **positive** else `E0441`; a kernel build failure → `E0443` |
| `arc_path(radius: Length, angle: Angle)` | `Path` | `arc_path(30.0mm, 90deg)` — a **circular-arc** sweep path of `radius` through `angle` (an elbow/bend). radius **positive**, angle in `(0, 2π]`, else `E0440` |
| `helix_path(radius: Length, pitch: Length, turns: Count)` | `Path` | `helix_path(20.0mm, 8.0mm, 5)` — a **helical** sweep path of `radius`, axial rise `pitch` per turn, for `turns` revolutions (a spring/thread). radius/pitch/turns **positive** (and not a runaway turn count) else `E0440`. `sweep` takes the profile as the helix's **axial section** (local `+X` radially outward, `+Y` along the axis, origin on the helix; the axis runs through `(-radius, 0, 0)`, a right-hand helix) — a V profile on a core is a screw thread; taller than `pitch` or reaching the axis → `E0443` |
| `segment_path(start, heading, segments)` | `Path` | `segment_path((0mm, 0mm, 0mm), 0deg, [path_turn(120mm, 90deg, 20mm), path_line(10mm), path_bend(100mm, 30deg, 15mm), path_line(200mm), path_bend(100mm, -30deg, 15mm)])` gives one upright path of exact lines and arcs. Turn left (+) or right (−) on level ground. Bend up (+) or down (−) in a vertical plane. The optional third argument blends each end with a transition (a clothoid) of that length. Use `path_length` to get the final station. See LANGUAGE.md §8.1 and `E0528`. |
| `point_path(points: [(Length, Length, Length)], up)` / `closed_point_path(points, up)` | `Path` | `closed_point_path([(30mm * cos(i * 15deg), 20mm * sin(i * 15deg), 0mm) for i in 0..24], (0, 0, 1))` — a **smooth 3D spine through the points** (open, or a closed loop — do not repeat the first point). `up` keeps a swept profile upright: one unit-less direction `(x, y, z)`, or a `[(x, y, z)]` with **one per point** (for a path that climbs vertically or banks). < 2 (closed: 3) or > 10000 points, a repeated point, a collinear loop, a zero `up`, a wrong `up` count, or `up`s > 90° apart → `E0494` |
| `sweep(profile: Profile, path: Path)` | `Solid` | `sweep(circle_profile(10.0mm), arc_path(30.0mm, 90deg))` — **drag** a 2D `profile` along a curved `path` (a pipe/elbow/spring). A degenerate profile → `E0439`; a degenerate path → `E0440`; a self-intersecting sweep (the path bends tighter than the section) → `E0443` |
| `trim_surface(s: Surface, u_min, u_max, v_min, v_max)` | `Surface` | `trim_surface(s, 0.25, 0.75, 0, 1)` keeps the middle half in U over the full V range. Bounds are dimensionless fractions of the input surface's UV domain. Each interval must satisfy `0 <= min < max <= 1` (E0515). |
| `sweep_sections(profiles: [Profile], path: Path)` | `Solid` | `sweep_sections([circle_profile(6mm), circle_profile(12mm)], arc_path(30mm,90deg))` builds a widening elbow. Give one profile per point of a point path, or 2–256 at equal angular intervals on an arc/helix. Closed paths wrap back to the first section. |
| `path_point(path, s[, offset])` | `(Length, Length, Length)` | `let (x, y, z) = path_point(p, path_length(p));` reads the end point. Include an optional offset in the moving frame to follow a feature. |
| `path_length(path: Path)` | `Length` | the spine's arc length `L`; every path query below measures `s` along it, `0` at the start |
| `sub_path(path: Path, from: Length, to: Length)` | `Path` | the stretch `from..to` of a POINT path — the same spine and `up` (not a re-fit), so `sweep` along it is exactly that stretch of the whole sweep. Arc/helix or a range off the path → `E0520` |
| `on_path(solid: Solid, path: Path, s: Length)` | `Solid` | `solid` (modelled as if the path ran along `+Z` through the origin, `+Y` up, `+X` left) set EXACTLY into the frame `sweep` gives a profile at `s` — it fits what is swept along the path. Off an open path → `E0520`; no upright frame → `E0521` |
| `trace_path(path: Path, (x, y, z), s0: Length, s1: Length)` | `Path` | the line the frame-fixed point traces (within 0.001 mm), per-point `up` = the frame's `+Y`: sweep a rail or groove beside the track along it |
| `path_stations(path: Path, (x, y, z), pitch: Length, s0: Length, s1: Length)` | `[Length]` | the `s` at which that point has moved `k · pitch` along ITS OWN line (inside of a bend: shorter than the spine) — spacing cleats, sleepers, teeth |
| `rolling_stations(path: Path, (x, y, z), pitch: Length, s0: Length, s1: Length)` | `[Length]` | the `s` at which a pinion carried in the frame with its pitch point there has ROLLED `k · pitch` (the point's motion along the frame's tangent — on a climbing turn shorter than its true line): the tooth stations of `rack_along`, where to put a carriage that carries a pinion |
| `rack_along(path, module, pressure_angle, width, (x, y[, z]), (dx, dy), s0, s1[, backing[, backlash]])` | `Solid` | a rack meshing with `spur_gear(module, …, pressure_angle, …)`: pitch line = the line of `(x, y, z)` (`z` along the tangent, default 0), teeth along `(dx, dy)`, a tooth centred at `s0` and one per `π·module` of ROLLING advance (`rolling_stations`) to `s1`; ONE swept band with all gaps cut in one boolean. `backlash` (default `0`, at most `π·module/4`, else `E0523`) widens every gap at the pitch line and thins the teeth as much; `rack_drive`'s phase check allows for it. Too tight a bend → `E0524` at that `s` |
| `loft(profiles: [Profile], height: Length, axis: Axis)` | `Solid` | `loft([rect_profile(40.0mm, 20.0mm), circle_profile(15.0mm)], 30.0mm, datum_z())` — **blend** between 2+ `profiles` placed evenly along `axis` (`+Z`) over `height` (a square-to-round transition). Fewer than 2 (or more than 256) profiles → `E0442`; height **positive** else `E0441`; incompatible sections → `E0443` |
| `stitch(patches: [Surface])` | `Solid` | Sew 2–256 patch faces into one closed solid. Share the boundary curves along a seam. A missing side, duplicate patch, or disconnected shell fails with `E0513`. |
| `thicken(patch: Surface, distance: Length)` | `Solid` | Offset one patch along its normal and close the sides. A negative length offsets the opposite way. A zero distance or failed solid is `E0514`. |
| `loft_sections([(profile, (x, y, z), (rx, ry, rz)), …])` | `Solid` | Blend 2–256 independently placed sections, in list order. Give each origin in lengths and each rotation in angles about fixed X, Y, Z in that order. For parallel horizontal sections use `(0deg, 0deg, 0deg)`. |
| `shell(solid: Solid, open: FaceSet \| [FaceSet], thickness: Length)` | `Solid` | `shell(b, b.face_top, 2.0mm)` — **hollow** `solid` to a uniform wall `thickness`, removing the named open faces (an open-top cup). The open faces are **face sets** from `.face_<tag>` on a `box`: `top` / `bottom` / `xmin` / `xmax` / `ymin` / `ymax` / `all`. A tag naming no face → `E0434`; thickness **positive** and under half the smallest extent else `E0437`; the open set non-empty and not all faces else `E0438` |
| `fillet_edges(edges: EdgeSet, radius: Length)` | `Solid` | `fillet_edges(b.edge_vertical, 5.0mm)` — round **only** the named edges of a solid at a uniform `radius` (the **selective** fillet). `edges` is an **edge set** from `.edge_<tag>` on a `box`: `top` (4 top-rim) / `bottom` (4 bottom-rim) / `vertical` (4 uprights) / `all` (12) — or an `edge_between(...)`. A tag naming no edge → `E0434`; radius **positive** else `E0435`; too large for the smallest selected edge → `E0436` |
| `chamfer_edges(edges: EdgeSet, distance: Length)` | `Solid` | `chamfer_edges(b.edge_top, 2.0mm)` — bevel **only** the named edges at a uniform setback `distance` (the **selective** chamfer). Same edge sets and error codes as `fillet_edges` |
| `fillet_in(solid: Solid, radius: Length, region: Solid)` | `Solid` | `fillet_in(carved, 2.0mm, move(box(74.0mm, 16.0mm, 4.0mm), 3.0mm, 12.0mm, 48.0mm))` — round **only the edges of `solid` lying entirely inside-or-on the `region` solid** (the **region-selected** fillet). Works on **any** solid — after `cut`/`fuse`, on imports — where `fillet_edges` (box tags) cannot. An edge is selected iff it is a sharp edge between two faces and lies entirely inside-or-on ONE region solid; partly-inside edges are left alone. radius **positive** else `E0429`; region selects nothing (or the round would propagate along a tangent chain past it) → `E0483`; kernel failure → `E0430` |
| `chamfer_in(solid: Solid, distance: Length, region: Solid)` | `Solid` | `chamfer_in(part, 1.0mm, rim_region)` — bevel **only** the edges inside `region` (the region-selected chamfer). Same selection rule; `E0432` / `E0483` / `E0433` |
| `edge_between(a: FaceSet, b: FaceSet)` | `EdgeSet` | `edge_between(b.face_top, b.face_xmin)` — the single edge **shared by two adjacent faces** (Approach C). The two faces must be **adjacent** and on the **same** solid (else `E0444`); pass the result to `fillet_edges`/`chamfer_edges` |
| `spur_gear(module: Length, teeth: Count, pressure_angle: Angle, width: Length)` | `Solid` | `spur_gear(2.0mm, 17, 20deg, 6.0mm)` — real involute teeth |
| `printed_thread(d: Length, pitch: Length, length: Length[, clearance: Length])` / `printed_thread_hole(d, pitch, depth[, clearance])` | `Solid` | `printed_thread(6mm, 1mm, 10mm)` — a **3D-printable (FDM only) metric thread pair** with tested clearances: the screw (M6+; M6 printed thinner, Ø5.4, plain ISO from M8; along `+Z` from 0, tip chamfered) and the solid to `cut` its threaded hole (45° entry chamfer at `z = 0`, depth along `+Z`). The optional `clearance` (default `0mm` = the tested thread) changes the FLANK GAP against the tested one for a printer that prints tighter or looser — `printed_thread_hole(6mm, 1mm, 6mm, 0.05mm)` is 0.05 mm looser, `printed_thread(6mm, 1mm, 10mm, -0.05mm)` 0.05 mm tighter; the profile shifts radially (diameters ≈ ±4 × clearance), so a looser one engages less (a looser printed M6 screw than the tested one does not engage → `E0499`; at most ±¼ pitch). Leave the clearance OUT when the printer is calibrated (LANGUAGE.md §11.4): a call without it takes the measured clearance of its size, piece and print orientation — never copy coupon values into calls. Never hand-build a printed thread from `helix_path`. Holes from M5. A thread in a part not made by `fdm` (`process fdm;` or `part.process = fdm;`), a screw below M6 or impossible dimensions → `E0499` |
| `helical_gear(module: Length, teeth: Count, pressure_angle: Angle, width: Length, helix_angle: Angle)` | `Solid` | `helical_gear(2.0mm, 17, 20deg, 6.0mm, 15deg)` |
| `union(a: Solid, …)` (variadic, min 1) | `Solid` | `union(a, b)` — **compound** of separable solids (many bodies, exported as many solids — not welded) |
| `fuse(a: Solid, b: Solid, …)` (variadic, min 2) | `Solid` | `fuse(shaft, lug, head)` — the **explicit variadic weld**: fold 2+ overlapping solids into ONE connected body (one solid); degenerate/empty → `E0480` |
| `cut(base: Solid, tool: Solid)` | `Solid` | `cut(plate, move(cylinder(8.0mm, 10.0mm, datum_z()), 10.0mm, 10.0mm, 0mm))` — general **boolean difference** `base − tool`. Unlike `bore_hole` (coaxial `+Z` only), the `tool` may be `move`d/`rotate`d, so it carves **off-center** holes, slots, and recesses anywhere. Result has **<** the base's volume (it must remove material). A `tool` that fully **contains** the base (empty result) → `E0467`; a `tool` that **misses** the base (no-op) → `E0468` |
| `linear_pattern(solid: Solid, count: Count, spacing: Length, axis: Axis)` | `Solid` | `linear_pattern(peg, 5, 10.0mm, axis)` — a **compound** of `count` copies spaced `spacing` apart along `axis` (`+Z`); `count >= 1` else `E0423`, spacing **positive** else `E0424` |
| `circular_pattern(solid: Solid, count: Count, radius: Length, axis: Axis)` | `Solid` | `circular_pattern(boss, 6, 25.0mm, axis)` — a **bolt circle**: a compound of `count` copies evenly spaced around a full circle of `radius` centred on `axis` (`+Z`); `count >= 1` else `E0425`, radius **positive** else `E0426` |
| `assembly(a: Part, …)` (variadic, min 1) | `Part` | `assembly(g1, g2)` — **compose** placed sub-parts (positions from connectors) |

`union` vs `fuse` vs `assembly`: use `fuse` to WELD overlapping pieces into ONE solid
(a single physical part — one body, one cuttable solid); use `union` to combine solids that
stay SEPARABLE (a compound — many bodies, exported as many solids, e.g. a multi-body
deliverable whose inter-part gap must survive); use `assembly` to keep distinct
sub-parts joined by connectors. `assembly` rejects a bare `StandardPart` member
(`E0314`) — a purchased part joins via `bolt`/`connect`, not as a direct member.
All three accept the `..list` spread in their variadic slot (§7).

### 4.2 Accessors (read the parametric model)

| Signature | Returns | Use it like this |
|---|---|---|
| `mesh(part: Solid)` | `Face` | `connect(mesh(g1), mesh(g2))` — the gear-mesh interface (needs a provided `GearMesh`; else `E0311`) |
| `center_distance(a: Solid, b: Solid)` | `Length` | `ensure(center_distance(g1, g2) == module*(z1+z2)/2)` |
| `spring_force(site: SpringSite)` | `Force` | compare the solved pose force in an obligation (§6.14) |
| `wire_tensile_strength(wire: Material, d: Length)` | `Stress` | tabulated tensile minimum for round spring wire |
| `clearance(a: Solid, b: Solid)` | `Length` | **only inside `obligation(...)`** — `obligation(clearance(a,b) >= 0.2mm, fdm)`. Direct use is `E0313` |
| `interference(a: Solid, b: Solid)` | `Count` | **only inside `obligation(...)`** — `obligation(interference(g1,g2) <= 0.0, fdm)`. Direct use is `E0313` |
| `interference(x: Solid)` | `Count` | **only inside `obligation(...)`** — the solids of `x` against EACH OTHER, every pair: `obligation(interference(layout) <= 0.0, fdm)` (§6.13). Direct use is `E0313` |
| `volume(part: Part)` / `mass(part: Part)` / `weight(part: Part)` | `Volume` / `Mass` / `Force` | **only inside `obligation(...)`** — `obligation(weight(link) <= 0.2N, fdm)`. What overlapping solids of one part (a `union`, a pattern, an import) share counts once; the parts of an `assembly` are added up (LANGUAGE.md §8.2). Direct use is `E0313` |

**Math functions** (pure numbers; usable in `let`, parameter defaults, `require`/`ensure`):

| Signature | Returns | Use it like this |
|---|---|---|
| `sin(a: Angle)` / `cos(a: Angle)` / `tan(a: Angle)` | `Dimensionless` | `inset: Length = depth * tan(draft)` — a factor, so `Length * tan(..)` is a `Length`. `tan` at a pole (`90deg`) → `E0485` |
| `atan2(y: Length, x: Length)` | `Angle` | `let lean = atan2(rise, run);` — all four quadrants; `atan2(0mm, 0mm)` → `E0485` |
| `sqrt(x: Dimensionless)` | `Dimensionless` | `let diag = side * sqrt(2);` — negative → `E0485`; no `sqrt` of a `Length` |
| `asin(x: Dimensionless)` / `acos(x: Dimensionless)` | `Angle` | `let tilt = acos(run / slope);` — `x` outside `[-1, 1]` → `E0485`; a `Length` argument is `E0100` |
| `hypot(a, b)` | `a`'s dimension | `let diag = hypot(w, h);` — both arguments of ONE dimension (`E0100` otherwise) |
| `min(a, b)` / `max(a, b)` | `a`'s dimension | `let wall = max(t, 1.2mm);` — both of ONE dimension (`E0100` otherwise) |

Never name your own `fn` like a builtin (`fn sin`, `fn cut`, `fn mirror`) — that is `E0100`.

### 4.3 Standard (purchased) parts — bare designation tokens

These take **bare norm tokens** (an identifier like `M8`, or an integer like `608`),
**not** expressions. They return `StandardPart`.

| Signature | Returns | Use it like this |
|---|---|---|
| `cap_screw(size, length)` | `StandardPart` | `cap_screw(M8, 20)` → ISO 4762 M8x20 (length is **required**) |
| `plain_washer(size)` | `StandardPart` | `plain_washer(M8)` → ISO 7089 plain washer for an M8 screw |
| `hex_nut(size)` | `StandardPart` | `hex_nut(M8)` → ISO 4032 (must **not** carry a length) |
| `ball_bearing(designation)` | `StandardPart` | `ball_bearing(608)` → ISO 15 / DIN 625 |

Modeled subsets — outside these ⇒ `E0343`:

- **Cap screws** sizes `M2 M2_5 M3 M4 M5 M6 M8 M10 M12`, each with a fixed list of
  standard lengths (e.g. M2 ∈ {3,4,5,6,8,10,12,16,20}, M2.5 ∈ {4,5,6,8,10,12,16,20,25},
  M8 ∈ {12,16,20,25,30,35,40,50,60,70,80}). **M2.5 is written `M2_5`** (`M2.5` is not one
  token) and designated `M2.5x8`. `cap_screw(M7, 20)` → E0343 (unmodeled size);
  `cap_screw(M8, 23)` → E0343 (non-standard length).
- **Plain washers** use the same nine sizes as cap screws. Read `nominal`, `bore`, `outer_diameter`, and `thickness`. For M8 these are 8, 8.4, 16, and 1.6 mm.
  At a located bolt, provide bearing material under the washer's ring and leave room for nearby hardware. Two M8 washers on the same flat face intersect at 14 mm centre spacing. Run `datum assembly` to check the seated parts.
- **Hex nuts** sizes `M2 M2_5 M3 M4 M5 M6 M8 M10 M12`.
- **Ball bearings** exactly `623 625 608 6000 6200 6201`.

A `StandardPart` exposes named nominal dimensions via field access, each a `Length`:
`screw.nominal`, `screw.length`, `screw.head_diameter`, `screw.head_height`,
`screw.key_size`, `screw.pitch`; `nut.width_across_flats`, `nut.thickness`,
`nut.pitch`, `nut.nominal`; `bearing.bore`, `bearing.outer_diameter`, `bearing.width`.

### 4.4 Contract forms (all return unit except `provide`, which returns the interface it registers; positional args only)

| Form | Meaning | Use it like this |
|---|---|---|
| `require(pred: Bool)` | build-time precondition | `require(bore_d < outer_d);` |
| `ensure(pred: Bool)` | build-time invariant (tolerance-band `==`) | `ensure(center_distance(g1,g2) == module*(z1+z2)/2);` |
| `obligation(pred: Bool, process)` | deferred measured predicate | `obligation(interference(g1,g2) <= 0.0, fdm);` |
| `obligation(safety_factor(part, case) >= x, process)` / `max_deflection(part, case) <= d` | FEM-measured predicate on a load case (idiom 6.10) | `obligation(safety_factor(body, bend) >= 2.0, fdm);` |
| `provide(face: Face, sig: struct)` | register an interface on a face | `provide(body.inner, Bore { d: 8.0mm, fit: H7 });` |
| `provide(face: Face, sig: struct, locator: Solid)` | a LOCATED interface: its mate frame is the locator's construction frame | `provide(body.coil_seat, Coil { d: 45.0mm }, pocket_cutter);` |
| `glue(a: Face, b: Face)` | adhesive bond of two located faces (all 6 DOF) | `glue(lid.pad_spot, pad.bottom);` |
| `nest(pocket: Face, part: Face)` | form-fit nest — located, NOT fastened; must be retained by a part closed over it | `nest(bin.coil_seat, coil.seat);` |
| `panel_mount(hole: Face, part: Face[, nut])` | bought part through a panel hole, clamped by its own nut (all 6 DOF); the optional `nut` (`hex_nut(M…)` or a nut `Solid`) is placed under the panel, exported and collision-checked — needs `t: Length` in the hole's signature | `panel_mount(bin.socket_hole, socket.flange, hex_nut(M8));` |
| `connect(a: Face, b: Face [, cd: Length])` | join two interfaces (opt. centre dist) | `connect(mesh(g1), mesh(g2));` or `connect(mesh(g1), mesh(g2), 48.0mm);` |
| `bolt(a: Face, b: Face, fastener: StandardPart[, washer: StandardPart])` | join two interfaces through a fastener, optionally seating a matching washer beneath a cap screw head | `bolt(plate_a.inner, plate_b.inner, cap_screw(M8, 20), plain_washer(M8));` |
| `bayonet(a: Face, b: Face, angle: Angle)` | join two interfaces with a coaxial seat LOCKED by a twist | `bayonet(sock.inner, pin.seat, 30deg);` |
| `joint(receiver: Solid, mover: Solid [, lock: Solid])` | a RETAINED joint between the PLACED features of one `ball_joint` / `hinge_joint` / `peg_joint` / `tongue_joint` (idiom 6.11); the third operand is a locked joint's placed collar | `joint(sock, ball);` / `joint(sock, ball, lock);` |
| `joint(socket: Solid, tail: Solid)` over a `dovetail_joint(neck, depth, height [, angle [, hold [, fit]]])` | a DOVETAIL: a split part's tail slid down into its socket onto a 45° stop; a screw / bolt must hold the slide back out (idiom 6.16) | `joint(move(d.socket, 0mm, 15mm, 0mm), move(d.tail, 0mm, 15mm, 0mm));` |
| `joint(socket: Solid, tail: Solid)` over a `lap_dovetail(neck, depth, height [, angle [, hold [, fit]]] [, supported])` | a STACKED LAP's dovetail: a plain tail (no ledge, no fillet) in one layer of the lap, its socket a pocket whose floor is the lap plane; screws through both layers hold the lift (idiom 6.16) | `joint(move(d.socket, 12mm, 0mm, 5mm), move(d.tail, 12mm, 0mm, 5mm));` |
| `ride(track: Solid, path: Path, links: [Solid], phase: Length [, t: Tensioner])` | a CLOSED chain of jointed links riding a closed track path, the loop closed by a `tensioner(points, (x, y, z), lo, hi [, idler])` (idiom 6.12) | `ride(track, path, [a0, b1, a2, b3], 0mm, slide);` |

Notes:
- `bayonet(a, b, angle)` seats the mated part coaxially and turns it by `angle` to lock. The twist
  locks the axial spin, so **one** bayonet fully constrains the part (all 6 DOF) — unlike a single
  `bolt`, which leaves the spin free and is flagged loose. `angle` is an `Angle` in `(0, 2π]` (a
  non-locking `0` or over-wound `> 2π` is `E0354`). Its insertion **order** reports `INDETERMINATE`
  (a straight `+Z` drop cannot express the insert-then-twist motion).
- A **face** is any `solid.fieldname` (the field name is arbitrary and symbolic —
  `body.inner`, `body.axis`, `seat.head` all yield a `Face`). It is not pre-declared.
- A face carries **at most one** interface; a second `provide` on the same face is
  `E0332` — except several LOCATED interfaces, each with its own locator (repeated seats:
  keep the value each `provide` returns, §6.13).
- A **`.face_<tag>`** access is special (Pillar 2): it names a deterministic **set
  of kernel faces** (a `FaceSet`), not a construction-history interface. On a `box`
  the tags are `top` / `bottom` / `xmin` / `xmax` / `ymin` / `ymax` / `all`
  (e.g. `b.face_top`). A `FaceSet` is consumed by `shell(...)`; the tag is resolved
  to the concrete kernel face by a canonical geometric rule owned by the compiler, so
  the **same source names the same face** across kernel versions. A tag that names no
  face is `E0434` (never a silent empty set).
- A **`.edge_<tag>`** access is the EDGE analogue (Pillar 2): it names a deterministic
  **set of kernel edges** (an `EdgeSet`). On a `box` the tags are `top` (4 top-rim) /
  `bottom` (4 bottom-rim) / `vertical` (4 uprights) / `all` (12). An `EdgeSet` is
  consumed by `fillet_edges(...)` / `chamfer_edges(...)`; a single edge can also be
  named compositionally as the one **shared by two adjacent faces** via
  `edge_between(b.face_top, b.face_xmin)`. The resolution is the same canonical,
  compiler-owned rule (the **same source names the same edges** across kernel versions);
  a tag naming no edge is `E0434`, and an `edge_between` that is not exactly one edge is
  `E0444`. These references are specified on **primitive `box` solids** (Phase 2), not
  post-boolean solids.
- The `==` in `ensure` is a **tolerance band**, never exact float equality: relative
  `1e-6 · max(|a|, |b|)`, with a `1e-6` absolute floor in the canonical unit (so
  `0.1mm + 0.2mm == 0.3mm` holds) except for a bare mass factor (`Mass`, `Density`),
  whose tiny canonical magnitudes (`t`, `t/mm³`) compare purely relatively. A `Count`
  compares in the absolute `1e-6` band only, so distinct whole counts never merge
  (`1000000 == 1000001` is false; `0.1 + 0.2 == 0.3` holds).
- An `obligation` predicate must compare a metric (`clearance`/`interference`/
  `center_distance`) to a **constant threshold** to be measurable; metric-vs-metric
  is well-typed but yields INDETERMINATE at verify time (exit 3). A FEM metric
  (`safety_factor`/`max_deflection`) that is not ONE call against a constant is `E0805` — and so is
  any direction but `safety_factor(…) >= x` / `max_deflection(…) <= y` (FEM bounds are one-sided).
- **FEM obligations run only in `datum simulate` and with `--fem`** (`build`/`verify`/`export`).
  A plain `build`/`verify` of a design that has them exits **3** with `FEM obligations not run
  (datum simulate or --fem)` (`W0800`) — that is the command, not the source: do not edit.

### 4.5 Processes, materials, fit classes

- **Processes** (bare idents): `fdm`, `sla`, `cnc_mill`, `turning`, `casting`, `laser_cut`. Use in
  `process fdm;`, `part.process = cnc_mill;`, and as the 2nd arg of `obligation`. Any
  other ident is `E0100` ("expected one of fdm, sla, cnc_mill, turning, casting, laser_cut").
  Declaring a process also enables **DFM (buildability) checks** — the compiler measures
  manufacturability off the IR and *rejects* a part its process cannot make (a hard
  `check`-phase error, not a deferred obligation). v1: the **minimum wall** of a bored
  cylinder, `(outer_d − bore_d)/2`, must be `>=` the process `min_wall` (`fdm` 1.2,
  `sla` 0.6, `cnc_mill`/`turning` 0.8, `casting` 3.0mm) or it is `E0500` at the
  `bore_hole(...)`. Example: `bore_hole(cylinder(10.0mm, 20.0mm, axis), 9.0mm, axis)`
  under `process fdm;` is rejected (0.5mm wall < 1.2mm) — widen the OD, shrink the bore,
  or pick `sla`. Fires only for a known process on a bore-in-a-plain-cylinder; a
  process-less program or a non-measurable shape is never falsely rejected.
- **Fit classes** (idents matching 1–2 letters + 1–2 digits): hole = uppercase lead
  (`H7`, `H6`), shaft = lowercase lead (`g6`, `f7`, `h6`, `k6`, `p6`, `s6`). Used as
  the `fit: FitClass` field of an interface struct: `Bore { d: 8.0mm, fit: H7 }`. A
  fit pair needs exactly one hole + one shaft; `H7/H7` (two holes) is invalid. An
  unmodeled symbol (`z9`) errors.
- **Laser cutting.** Use `process laser_cut { kerf: 0.16mm };` for sheet stock or
  set `panel.process = laser_cut;` in a mixed assembly. Model through holes in a
  constant-thickness solid. Run `datum verify <design>`, then `datum export <design> -o parts` for
  kerf-compensated SVG and DXF files. [Laser-cut sheet parts](../LANGUAGE.md#laser-cut-sheet-parts)
- **FDM settings**: `process fdm { infill: 0.2, perimeters: 3,
  running_clearance: 0.3mm };` as the FIRST statement of `fn main` declares the design's
  print settings; `part.process = fdm { infill: 1.0 };` overrides per part (unset fields
  inherit). Settings: `running_clearance`, `print_in_place_clearance`, `xy_tolerance`,
  `z_tolerance`, `line_width`, `layer_height` (Lengths), `perimeters`, `top_layers`,
  `bottom_layers` (whole Counts), `infill` (a FRACTION in (0, 1] — `0.2`, never `20`),
  `infill_stiffness_exponent`. Read one with `fdm.running_clearance`. Errors: unknown
  `E0700`, wrong type `E0701`, out of range `E0702`, repeated `E0703`, block not first in
  `main` `E0704`.
- **Which printer** (printed threads only, LANGUAGE.md §11.4): `fdm { printer: neu }` — a bare
  printer id of the project's `datum-printer.toml` — on a part, an assembly or the design's
  `process fdm { … }` block picks the printer whose measured thread fit its printed threads use;
  write it only when a part MUST be printed on that printer. Otherwise leave it out: the default
  printer (`--printer`, else `[printer] default` of datum.toml, else the file's only printer)
  prints it. Unknown printer `E0713`; several printers and none chosen `E0714`.
- **Materials** (`pla`, `petg`, `abs`, `aluminium_6061`, `mild_steel`): `part.material =
  petg;`. Properties read as typed values: `petg.youngs_modulus` (Stress),
  `petg.tensile_strength_z`, `petg.snap_strain_single` (ratio), `pla.density` (Density) —
  full list and sources in [`MATERIALS.md`](MATERIALS.md). An `fdm` part needs a filament
  (`pla`/`petg`/`abs`, else `E0708`); an unknown material is `E0705`. (The
  `datum optimize --material` selector uses the same table.)

---

## 5. Statements & control flow

A function body is a flat `{ stmt* }`. Statement forms:

```datum
let name: Type = expr;          // type annotation optional; initializer REQUIRED
let (a, b): (T, U) = expr;       // tuple destructuring (arity >= 2); annotation optional
return expr;                     // value required (no bare `return;`)
process fdm;                     // fn main only (`process fdm { infill: 0.2 };` = + settings, first stmt)
emit expr;                       // fn main only; expr must be Solid/Part/StandardPart
if cond { … } else { … }         // STATEMENT (no value); else optional
for v in lo..hi { … }            // bounded range loop (lo..hi half-open, Count bounds)
for v in list { … }              // list loop
part.process = cnc_mill;         // assignment: part.process / .material / .print_up / .name only
part.material = petg;
require(pred);  connect(a, b);   // bare expression statement
```

### The single most important rule: top-level `return`

A non-unit function (`-> Length`, `-> Solid`, `-> Part`, `-> (A,B)`, …) **must have a
`return` at the top level of its body**. A `return` that lives only inside an `if`,
`else`, or `for` block does **not** count — you get
`E0100: function declares return type … but has no return`.

```datum
// WRONG — return only inside the if-branches. E0100.
fn pick(n: Count) -> Length {
    if n > 5 { return 2.0mm; } else { return 1.0mm; }
}

// RIGHT — early return inside the branch, plus a top-level return as the fallthrough.
fn pick(n: Count) -> Length {
    if n > 5 { return 2.0mm; }
    return 1.0mm;
}
```

`if`/`for` are statements, so you **cannot** do `let x = if c {…} else {…};`. To pick
a value, either use the early-return-then-fallthrough pattern above, or assign a
default and overwrite inside an `if` (note: a block-local `let` does not leak out, so
assign the var *before* the `if` and mutate via the only assignable form is not
available for plain vars — prefer the return pattern).

### `if` / `for` details

- `if cond { … }`: `cond` must be `Bool` (`E0110`). No `else if` keyword — nest:
  `else { if … { … } else { … } }`.
- `for v in lo..hi`: half-open (`lo` inclusive, `hi` exclusive); both bounds must be
  `Count`. A dimensioned bound (e.g. `0..3.0mm`) is `E0111`; a non-integer real bound
  (e.g. `1.5..2.5`) is a runtime range error `E0394`. `len(list)` returns a `Count`
  usable as a bound: `for i in 1..len(gears)`.
- `for v in list`: iterates a list's elements in order.
- **List comprehension** — the expression form: `[i * 2.0mm for i in 0..n]`,
  `[d + 0.4mm for d in ds]`. Same iterable rules as `for` (`E0111` / `E0112` / `E0394`);
  the variable is visible in the element only; at most **100000** elements (`E0497`),
  each charged to fuel. Build point lists with it:
  `[(r * cos(i * 360deg / n), r * sin(i * 360deg / n), 0mm) for i in 0..n]`.
- A struct literal in an `if` condition or `for` iterable must be parenthesized (the
  bare `{` opens the loop/branch body): `if (Foo { x: 1 }).flag { … }`. You rarely
  need this.
- No `break`/`continue`, no `while`, no `loop`.

### Collections & tuples

```datum
let xs: [Solid] = [a, b, c];     // homogeneous list literal (elements must join to one type)
let n: Count = len(xs);          // length -> Count
let ys = concat(xs, [d, e]);     // join 2+ lists (bounded: at most 100000 elements, E0497)
let first = xs[0];               // index (index must be Count); lists only, not tuples
for x in xs { … }                // iterate

let t = (5.0mm, 17);             // tuple literal (arity >= 2)
let (d, teeth) = t;              // destructure
fn two() -> (Length, Count) { return (5.0mm, 17); }   // multi-value return
```

Rules: an **empty** list `[]` is `E0114` (no element type) — give a list a known
element type by writing at least one element or annotating; mixed-dimension lists
(`[1.0mm, 20deg]`) fail to join (`E0114`); a `Count` index is required (`E0116`);
tuples cannot be indexed (`E0117`) — destructure them; a 1-element tuple is just
grouping (`(a)` == `a`), and `()` is rejected (`E0114`). Tuple arity is always ≥ 2.

---

## 6. Idioms (every example below compiles — `datum check`, exit 0)

### 6.1 A parametric part

```datum
fn main() {
    process cnc_mill;
    emit spacer(outer_d: 24.0mm, bore_d: 8.0mm, height: 12.0mm);
}

fn spacer(outer_d: Length = 20.0mm, bore_d: Length = 8.0mm, height: Length = 10.0mm) -> Solid {
    require(bore_d < outer_d);                 // wall sanity: a tube, not a ring of air
    let axis: Axis = datum_z();
    let blank = cylinder(outer_d, height, axis);
    return bore_hole(blank, bore_d, axis);
}
```

### 6.1a Derived defaults — one driver, dependents follow

A parameter default may reference any parameter declared **before** it, so a single measured driver
computes the rest of a dimension chain (§3.3 of `LANGUAGE.md`). This is the `cabinet_hinge_mount`
width chain: you caliper the physical baseplate (`bp_width`), pick the running clearance, and the
channel width — "the bottom part" the baseplate slides into — plus the mouth gap, the rib, and the
plate all follow. Edit a driver and its dependents recompute; passing an explicit argument (or `datum
configure --set`) pins that node and cuts its incoming edge.

```datum
fn main() { process cnc_mill; emit channel(); }      // defaults drive the whole chain

fn channel(
    bp_width:   Length = 25.1mm,                     // measured — the physical baseplate
    side_clear: Length =  0.4mm,                     // lateral running clearance
    cav_w:      Length = bp_width + side_clear,      // ≈ 25.5 — the channel width
    lip_over:   Length =  3.0mm,                     // capture-lip overhang per side
    mouth_w:    Length = cav_w - 2 * lip_over,       // ≈ 19.5 — the gap between the lips
    side_wall:  Length =  2.75mm,
    rib_w:      Length = cav_w + 2 * side_wall,      // ≈ 31.0 — the rib containing the cavity
    wing:       Length = 12.5mm,
    plate_w:    Length = rib_w + 2 * wing,           // ≈ 56.0 — the full plate
) -> Solid {
    require(mouth_w < cav_w);                         // the mouth is narrower than the channel
    require(rib_w   > cav_w);                         // the rib contains the cavity
    require(plate_w > rib_w);                         // the wings extend the rib outward
    let axis: Axis = datum_z();
    return box(plate_w, plate_w, rib_w);             // (illustrative — real chain carves lips)
}
```

Keep the `require`s: a derived default is only as sound as its driver, and the guards still fire on a
pinned override that would break the geometry. Couple only what physically couples — in the hinge the
widths chain to widths, while `slide_clear` (the baseplate THICKNESS clearance, which sets cavity
HEIGHT) stays an independent driver.

### 6.2 A bored part exposing a provided interface

```datum
struct Bore { d: Length, fit: FitClass }

fn main() {
    process cnc_mill;
    emit flanged_bore(outer_d: 40.0mm, bore_d: 22.0mm, height: 10.0mm);
}

fn flanged_bore(outer_d: Length, bore_d: Length, height: Length) -> Solid {
    require(bore_d < outer_d);
    let axis: Axis = datum_z();
    let body = bore_hole(cylinder(outer_d, height, axis), bore_d, axis);
    provide(body.inner, Bore { d: bore_d, fit: H7 });   // the bore is an H7 interface
    return body;
}
```

### 6.3 A gear pair that meshes (with a measured obligation)

```datum
struct GearMesh { module: Length, pa: Angle, teeth: Count }

fn main() {
    process fdm;
    emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
}

pub fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Part {
    let g1 = gear(module, z1, pa);
    let g2 = gear(module, z2, pa);
    connect(mesh(g1), mesh(g2));                                  // meshes + positions g2
    ensure(center_distance(g1, g2) == module * (z1 + z2) / 2);   // tolerance-band ==
    obligation(interference(g1, g2) <= 0.0, fdm);                // teeth must not interpenetrate
    return assembly(g1, g2);                                      // a placed Part, not a fused Solid
}

fn gear(module: Length, teeth: Count, pa: Angle = 20deg) -> Solid {
    require(teeth >= 8);
    let axis: Axis = datum_z();
    let body = bore_hole(spur_gear(module, teeth, pa, 6.0mm), 8.0mm, axis);
    provide(body.axis, GearMesh { module: module, pa: pa, teeth: teeth });
    return body;
}
```

`datum verify` measures the built teeth: the obligation PASSES (exit 0).

### 6.4 A bolted two-plate assembly via connectors

```datum
struct Bore { d: Length, fit: FitClass }

fn main() {
    process cnc_mill;
    emit bolted(plate_d: 40.0mm, plate_height: 6.0mm);
}

pub fn bolted(plate_d: Length = 40.0mm, plate_height: Length = 6.0mm) -> Part {
    let a = plate(plate_d, plate_height);   // GROUND (identity frame)
    let b = plate(plate_d, plate_height);   // placed RELATIVE to a, through the bolts
    a.process = cnc_mill;                   // per-part process: base is machined
    b.process = fdm;                        //                   cover is 3D-printed

    let screw1 = cap_screw(M8, 40);
    let screw2 = cap_screw(M8, 40);
    bolt(a.inner, b.inner, screw1);         // two separated bolts fully locate plate b
    bolt(a.left,  b.left,  screw2);
    return assembly(a, b);
}

fn plate(plate_d: Length, plate_height: Length) -> Solid {
    let axis: Axis = datum_z();
    let body = bore_hole(cylinder(plate_d, plate_height, axis), 8.0mm, axis);
    provide(body.inner, Bore { d: 8.0mm, fit: H12 });
    provide(body.left,  Bore { d: 8.0mm, fit: H12 });
    return body;
}
```

`datum assembly bolted_dir` reports "no loose parts" and a collision-free insertion
order (exit 0).

### 6.4a Located connectors: nest + bolted cover + glue, and the assembled STEP

When parts do not simply stack on `+Z` — a coil in a pocket on a tilted face, a lid on three
separate screw holes — give every interface a **locator**: `provide(face, Sig { .. }, locator)`.
The connector then makes the two **mate frames** coincide. Rules of thumb:

- the frame origin sits **on the contact plane**; on the receiving part `+Z` points out of its
  material toward the mate, on the mating part `+Z` points into its own body;
- a **pocket**: pass the pocket cutter itself (built from the floor upward);
- a **part built standing on `Z = 0`**: pass the part itself;
- a **hole** (its cutter overshoots the surface): pass a marker,
  `move(cylinder(2.0mm, 1.0mm, datum_z()), x, y, z_of_the_contact_plane)`;
- a feature built in a tilted sub-frame: build the marker with the SAME `move`/`rotate` helper;
- provide on the part's FINAL solid (apply its final `rotate` to the locator as well);
- `nest` = located, not fastened: something constrained must close over it (`E0366` otherwise);
  `glue` = bonded (adhesive shows in `datum bom` as a consumable); `panel_mount` = a bought part
  clamped through a panel hole by its own nut — pass the nut as a 3rd argument
  (`panel_mount(hole, part, hex_nut(M8))` or a nut solid standing on `+Z`) and give the hole's
  signature the panel thickness `t` to have `datum assembly` place, export and collision-check it
  and find its way in (from behind, or through a side window of the nut room before the part). See
  `examples/panel_mount_nut.datum`.

```datum
struct Disc { d: Length }
struct Hole { d: Length }

fn hole_at(x: Length, y: Length, z: Length) -> Solid {
    return move(cylinder(2.0mm, 1.0mm, datum_z()), x, y, z);
}

fn main() {
    process fdm;
    emit boxed();
}

fn boxed() -> Part {
    let z: Axis = datum_z();
    let pocket = move(cylinder(20.4mm, 5.0mm, z), 20.0mm, 20.0mm, 9.0mm);   // floor at z = 9
    let tray = cut(box(40.0mm, 40.0mm, 12.0mm), pocket);
    provide(tray.disc_seat, Disc { d: 20.0mm }, pocket);
    provide(tray.h1, Hole { d: 2.0mm }, hole_at(4.0mm, 4.0mm, 12.0mm));
    provide(tray.h2, Hole { d: 2.0mm }, hole_at(36.0mm, 36.0mm, 12.0mm));
    let lid = box(40.0mm, 40.0mm, 2.0mm);
    provide(lid.h1, Hole { d: 2.0mm }, hole_at(4.0mm, 4.0mm, 0.0mm));
    provide(lid.h2, Hole { d: 2.0mm }, hole_at(36.0mm, 36.0mm, 0.0mm));
    let disc = cylinder(20.0mm, 2.5mm, z);
    provide(disc.seat, Disc { d: 20.0mm }, disc);
    nest(tray.disc_seat, disc.seat);              // retained by the lid
    bolt(tray.h1, lid.h1, cap_screw(M2, 6));
    bolt(tray.h2, lid.h2, cap_screw(M2, 6));
    return assembly(tray, disc, lid);
}
```

`datum assembly f.datum -o f.step` proves the disc retained (`RETAINED: … lift-out — retained by
part #2`, spin: axisymmetric) and writes ONE STEP with `tray`, `disc`, `lid` and two
`ISO 4762 M2x6` screws as named solids. See `examples/glued_assembly.datum` for the full version
(square board, glued pad, three screws).

### 6.5 A bolt circle via a `for` loop

```datum
struct BoltSeat { d: Length, fit: FitClass }

fn main() {
    process cnc_mill;
    emit bolt_circle(holes: 6, flange_d: 60.0mm);
}

fn bolt_circle(holes: Count = 6, flange_d: Length = 60.0mm) -> Part {
    let axis: Axis = datum_z();
    require(holes >= 2);
    require(holes <= 24);                        // keep the loop tiny
    let body = cylinder(flange_d, 8.0mm, axis);  // the GROUND flange

    for i in 0..holes {
        let screw = cap_screw(M8, 20);
        let seat = bore_hole(body, screw.nominal, axis);   // a fresh hole each iteration
        provide(seat.head, BoltSeat { d: screw.nominal, fit: H12 });
        provide(seat.land, BoltSeat { d: screw.nominal, fit: H12 });
        bolt(seat.head, seat.land, screw);                 // one fastener per iteration
    }
    return assembly(body);
}
```

### 6.6 A gear chain via a list + spread

```datum
struct GearMesh { module: Length, pa: Angle, teeth: Count }

fn main() {
    process fdm;
    emit gear_chain(module: 2.0mm, pa: 20deg);
}

fn gear_chain(module: Length = 2.0mm, pa: Angle = 20deg) -> Part {
    let gears: [Solid] = [
        gear(module, 23, pa),
        gear(module, 17, pa),
        gear(module, 23, pa),
    ];
    let n: Count = len(gears);

    for i in 1..n {                                              // mesh each gear to its predecessor
        connect(mesh(gears[i - 1]), mesh(gears[i]));
        obligation(interference(gears[i - 1], gears[i]) <= 0.0, fdm);
    }
    return assembly(..gears);                                    // spread the list into the variadic part
}

fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
    require(teeth >= 8);
    let axis: Axis = datum_z();
    let body = bore_hole(spur_gear(module, teeth, pa, 6.0mm), 8.0mm, axis);
    provide(body.axis, GearMesh { module: module, pa: pa, teeth: teeth });
    return body;
}
```

### 6.7 Multi-value return + destructuring

```datum
fn main() {
    process cnc_mill;
    let (d, h) = dims();
    emit cylinder(d, h, datum_z());
}

fn dims() -> (Length, Length) {
    return (24.0mm, 12.0mm);
}
```

### 6.8 Round the slot entry — `fillet_in` on a finished (cut) part

`fillet_edges` only names the edges of a *primitive* `box`; once you `cut` a slot the tags are gone
(`E0434`), and the all-edges `fillet` fails on a multi-cut part (`E0430`). Select the edges
**geometrically** instead: a thin `box` region hugging exactly the edges you want, passed to
`fillet_in` / `chamfer_in`. Only edges lying **entirely** inside the region are touched.

```datum
fn main() {
    process fdm;
    emit holder();
}

fn holder(slot_w: Length = 12.0mm, lead_in: Length = 2.0mm) -> Solid {
    let body = box(80.0mm, 40.0mm, 50.0mm);
    let slot = move(box(70.0mm, slot_w, 41.0mm), 5.0mm, 20.0mm - slot_w / 2.0, 10.0mm);
    let carved = cut(body, slot);
    // A 4mm-thick box around the slot opening at z = 50, 2mm past every mouth edge:
    // it holds the 4 mouth edges whole, but not the outer rim (x 0..80 pokes out) nor
    // the slot's vertical corners (they run down to z = 10).
    let mouth = move(box(74.0mm, slot_w + 4.0mm, 4.0mm), 3.0mm, 18.0mm - slot_w / 2.0, 48.0mm);
    return fillet_in(carved, lead_in, mouth);
}
```

Region tips: make the region **a couple of mm longer than each edge** (an edge poking out by any
amount is not selected); keep it **thin across** the edges so it doesn't swallow neighbours; a
`union(...)` of boxes selects edges inside any ONE of them; a hollow frame `cut(box, box)` selects a
rim. `E0483` means nothing qualified (or a rounded-end slot's tangent mouth loop runs out of the
region — cover the whole loop; the kernel cannot stop a round mid-loop). Read the edge list in the
message: `(x, y, z) L=…mm` is each edge's midpoint and length, so "2 sharp edge(s) cross the region's
boundary: [(20, 12, 20) L=20mm; …]" tells you exactly which edges to enclose, and an `E0430` names the
tangent chain that fails (shrink the radius for it, or split the region). Verify the result — and every internal feature — with a section
view: `datum draw part.datum -o part.png --section x=40 --section z=5` hatches the cut faces so the
slot, its rounded mouth and any hidden pocket are visible (§10).

---

### 6.9 A custom section — polygon + trig + rounded corners

Sketch the outline as a `polygon_profile` (section-local points, computed with trig where the
geometry is an angle), round it with `fillet_profile`, then `extrude` it. Every check
(self-intersection `E0486`, a radius that does not fit `E0488`) fires at `datum check`.

```datum
fn main() { process fdm; emit wedge_cleat(); }

pub fn wedge_cleat(len: Length = 40.0mm, h: Length = 20.0mm, lean: Angle = 15deg,
                   r: Length = 2.0mm) -> Solid {
    // A trapezoid whose back face leans by `lean`: the top is shorter by h·tan(lean).
    let outline = polygon_profile([(0.0mm, 0.0mm), (len, 0.0mm),
                                   (len - h * tan(lean), h), (0.0mm, h)]);
    // Round only the two top corners (authored order: 0 bottom-left, 1 bottom-right, ...).
    let section = fillet_profile(outline, [0.0mm, 0.0mm, r, r]);
    return extrude(section, 12.0mm, datum_z());
}
```

#### Round is round

Use `circle_profile(diameter)` for a circle, including the round end of a loft.
For a mix of straight and curved edges, use `outline_profile`. Each segment starts at
the previous endpoint. A leading `line_to` closes the loop with a straight edge.
Write each endpoint once. The middle point of an arc chooses which way around to go.

This rail has a 6 mm neck opening into a 10 mm round groove. The points `(±3, 4)`
lie on the 5 mm circle. Going through `(0, -5)` keeps the long arc around the groove.
The slot uses two semicircles. The annular sector runs from 350° through zero to 20°.

```datum
fn main() {
    process fdm;
    let wall = outline_profile([
        line_to((-8mm, -8mm)), line_to((8mm, -8mm)),
        line_to((8mm, 8mm)), line_to((3mm, 8mm)), line_to((3mm, 4mm)),
        arc_through((0mm, -5mm), (-3mm, 4mm)),
        line_to((-3mm, 8mm)), line_to((-8mm, 8mm))
    ]);
    let slot = outline_profile([
        line_to((6mm, -2mm)), arc_through((8mm, 0mm), (6mm, 2mm)),
        line_to((-6mm, 2mm)), arc_through((-8mm, 0mm), (-6mm, -2mm))
    ]);
    let band = sector_profile(15mm, 20mm, 350deg, 380deg);
    emit sweep(wall, arc_path(30mm, 90deg));
    emit extrude(slot, 3mm, datum_z());
    emit extrude(band, 3mm, datum_z());
}
```

For a centred slot you can also use `rounded_rect_profile(16mm, 4mm, 2mm)`.
`W0486` flags a run of polygon chords that looks circular. Keep the polygon if
you want flat faces. The warning leaves the geometry unchanged.

### 6.10 A load case gated by a safety factor (FEM)

A part carries a LOAD CASE: region solids (thin slabs flush with the faces) say where it is
clamped and where the force acts, in the part's own frame (`+Z` = build direction, unless the
part sets `p.print_up = (x, y, z);` — e.g. `(1, 0, 0)` printed standing on its end). The part
MUST have a material (`E0804` otherwise). `datum check` validates it; `datum simulate` (or
`build`/`verify --fem`) meshes and solves it with Gmsh + FieldCraft and gates the obligations.

```datum
fn main() {
    process fdm { infill: 1.0 };
    let b = beam();
    b.material = petg;
    emit b;
}

fn beam() -> Solid {
    let body = box(60mm, 10mm, 10mm);
    let root = move(box(1mm, 20mm, 20mm), -1mm, -5mm, -5mm);   // flush with the x = 0 end
    let tip = move(box(1mm, 20mm, 20mm), 60mm, -5mm, -5mm);    // flush with the x = 60 end
    let bend = load_case(body, [fixture(root)], [force(tip, (0N, 0N, -50N))]);
    obligation(safety_factor(body, bend) >= 1.2, fdm);
    obligation(max_deflection(body, bend) <= 5mm, fdm);
    return body;
}
```

A region that misses the part is `E0806` (never a ~0 MPa pass); `safety_factor` outside an
`obligation` is `E0313`. `INDETERMINATE` (exit 3) from `simulate` means "not measured" (tools
missing `W0801`, not converged `W0802` — fillet the corner it names, or, when its hint
names a small curved face, give the case the smaller mesh size it suggests (small fillets are
already refined automatically), element cap / timeout `W0803`), never "passed".

**Singular edges (`W0816`).** At a fixture's edge, a joint edge (assemblies) or a sharp
re-entrant edge (an unfilleted step, > 60°) the FE stress can grow without bound under mesh
refinement — a singularity of the model. Such a peak does NOT count in `safety_factor` (it is
evaluated away from it; the edge contributes its hot-spot stress, the field nearby extrapolated
to it) and is listed as `W0816` with its location, stress and the safety factor it would imply —
a warning, the exit code is unchanged. A peak there that SETTLES under refinement (a cantilever's
root at its clamp) is a real stress and counts. Read `W0816` on a support or joint edge as "the
idealization's edge"; on a sharp corner that carries load, fillet it — its finite peak then
counts (a sharp corner can read better than a filleted one, because its real peak is unknown).

A part loaded THROUGH its joints (a chain link: held by the link behind, pulled by the link
ahead) needs no hand-drawn regions: `joint_tension(link, rear, front, 42N)` takes the two PLACED
joint features of the link (the bindings you fused in — `let rear = move(j.ball, …)`), holds it
where the partner presses on `rear` and pulls it toward `front` where the partner presses on
`front` — the builder knows those bearing patches (a socket's far wall, a ball's near side, on the
rigid seat). Pull ACROSS the joints' opening axes (a snap joint's hooks hold only its `hold`:
`E0814` otherwise). Fillet where a neck meets its bar (`fillet_in`), or the sharp corner's peak
is an uncounted `W0816` (or `W0802` when its influence reaches past one mesh size); keep the fillet above `j.mover_top − 2 × running_clearance` so the joint proofs still
decide the bar analytically. The whole chain: `examples/stand_in_gate.datum`.

**Proving a SPLIT part is rigid** (a part too big for the printer, cut in two and joined by
dovetails + screws): give the ASSEMBLY the load case — never fuse the halves, never clamp
each half at the joint. The members are meshed separately; the faces that touch (a split plane,
dovetail flanks, a screw head on its plate) become CONTACT pairs found geometrically, a printed
`screw(hole, thread)` is tied in its thread and preloaded, a bought `bolt` is a preloaded
spring. Then state the three things "rigid" means — stiff, closed, strong — and compare with
the one-piece part under the SAME supports, loads and mesh size:

```datum
fn main() {
    process fdm { infill: 0.4 };
    let head = assembly(left, right, s1, s2);   // the halves + their printed screws, placed
    head.material = petg;                       // by the dovetail / screw connectors
    let kopf = whole();                          // the one-piece reference part
    kopf.material = petg;
    let base = move(box(300mm, 2mm, 300mm), -10mm, -2mm, -10mm);   // assembly frame
    let tip = move(box(300mm, 300mm, 2mm), -10mm, -10mm, 120mm);
    let split = load_case(head, [fixture(base)], [force(tip, (0N, 0N, -50N))], 4mm);
    let one = load_case(kopf, [fixture(base)], [force(tip, (0N, 0N, -50N))], 4mm);
    obligation(max_deflection(head, split) <= 1.2 * max_deflection(kopf, one), fdm);  // stiff
    obligation(joint_gap(head, split) <= 0.05mm, fdm);                                // closed
    obligation(safety_factor(head, split) >= 2, fdm);                                 // strong
    emit head;
}
```

The regions are in the assembly's frame (the ground member's own, where `datum assembly`
places everything). `datum simulate` prints per member the safety factor and deflection, per
joint the gap / slip / pressure, per screw the preload and the force under load. Iterate on
`tied()` first (`load_case(…, 4mm, tied())`: linear and fast, the stiffness UPPER bound — if
that fails, contact will too), then prove it with the default `contact()`. Contact is slow on
big parts (minutes to hours); a contact solve that finds no equilibrium is `W0807` (a member
held only by contact: add a screw). `joint_gap` belongs on the `contact()` case only (on a
`tied()` case it is `E0816`: a tied face never opens), and it measures faces that TOUCH in the
design — a joint modelled with only play measures nothing (`W0808`, never `0 mm`). A printed
screw through a thin plate needs a mesh size of at most twice its free shank, or the case is
`W0809` (no preload, so nothing of it is measured).

"Strong" is judged away from the joint's idealized edges: where a printed screw's tied thread
zone starts, where a contact pair (split plane, dovetail flank, screw head) ends, and at a
dovetail's sharp root, the FE stress is a singularity that grows with every mesh refinement — it
does NOT count in `safety_factor(head, split)` and is listed as `W0816` per member (location,
stress, the safety factor it would imply). So a split part's safety factor is no longer dragged
to ~0.5 by those edge values; read the `W0816` list to see where the real joint needs care
(a fillet at a loaded dovetail root, a longer thread engagement).

### 6.11 A joint that must never fall apart — `ball_joint` + `joint`

Two parts that move against each other (a chain link's ball, a lid's hinge) are joined ONLY
by a retained joint: the builder makes both features with fits from the process, the proofs
show it assembles, cannot come apart in its range and moves freely. Place the features with
`move` / `rotate` (nothing else), fuse each into its part, and join the PLACED features.

```datum
fn main() {
    process fdm;
    let j = ball_joint(10mm, 20deg, 360deg, snap, pla);   // Ø10 ball, tilt ≤ 20°, any twist
    let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
    let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock);
    cup.material = pla;                                   // the snap fingers' material
    let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
    let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
    hanger.material = pla;
    joint(sock, ball);
    emit assembly(cup, hanger);
}
```

Attach the mover's body at or above `j.mover_top` and the receiver's at or below
`-j.receiver_bottom` (both measured from the joint centre). `keyed` instead of `snap` needs no
material but is retained only inside its range (`W0720` names how it comes apart); a hinge is
`hinge_joint(d, width, lo, hi, style)` with features `j.pin` / `j.barrel`. Never model a ball
in an open cup — with `nest`/`connect` it is (rightly) loose or unretained.

**A joint that must survive handling** (a chain lifted by one link) needs more than an elastic
snap can prove (≈ 1 N for a Ø14 PLA ball): use `snap_locked` — the ball snaps in softly, then a
captive collar blocks the fingers and the hooks' STRENGTH holds it. The collar is its own part,
placed like the socket and joined as `joint`'s third operand:

```datum
    let j = ball_joint(14mm, 20deg, 90deg, snap_locked, pla, 23.8N, 50N);
    let sock = move(j.socket, 0mm, 0mm, 4mm + j.receiver_bottom);
    let ball = move(j.ball, 0mm, 0mm, 4mm + j.receiver_bottom);
    let lock = move(j.lock, 0mm, 0mm, 4mm + j.receiver_bottom);   // the collar, LOCKED
    lock.material = pla;
    joint(sock, ball, lock);
    emit assembly(cup, hanger, lock);
```

A paddle that must not swing is a rigid snap peg: `peg_joint(d, snap_locked, pla, hold)` with
`j.peg` / `j.socket` / `j.lock` (three key fins at 120° hold every rotation within a few degrees
of fit play, which `W0725` states). Keep the ring round the socket (to `j.receiver_width / 2`,
flange to collar top) free of other material (`E0742`), and attach the moving body at or above
`j.mover_top` — the builder sizes it to clear the collar up to the neck's tilt stop (a peg: its
play). Print the socket with the joint axis up and the collar on its end (the lock's
printability is claimed for that orientation); the collar works either way up.

Where no peg fits (a thin paddle under a narrow plate), use a TONGUE snap — rigid, locked by its
own geometry, no lock part. Cut its slot from the plate first, then fuse the seat; the tongue
goes on the paddle (printed lying flat), the paddle's body below the mounting face:

```datum
    let j = tongue_joint(5mm, 5mm, snap_locked, pla, 26N, 50N);   // tongue t, plate thickness
    let seat = move(j.seat, x0, 0mm, z_under);                      // z_under: the plate's underside
    let link = fuse(cut(plate, move(j.slot, x0, 0mm, z_under)), seat);
    let t = move(j.tongue, x0, 0mm, z_under);
    let paddle = fuse(stem_and_pusher, t);
    paddle.print_up = (1, 0, 0);                                    // lying flat
    joint(seat, t);
```

Keep the seat's envelope free (`|x| ≤ j.receiver_length / 2` plus the arms' flex, `|y| ≤
j.receiver_width / 2`, up to `j.receiver_bottom` above the underside); `W0725` states its few
degrees of play.

### 6.12 A chain that runs round a track — `ride` + `tensioner`

A closed chain is ONE connector: `ride(track, path, links, phase, tensioner)` puts every link's
joint centres on the track's closed path, one pitch apart, and closes the loop by sliding the
tensioner's path points (and the idler part) — never place the links yourself. Rules that
make it compile: (1) every consecutive pair of `links` AND the last→first pair is joined by
one `joint(...)`; (2) each link is modelled UPRIGHT on its own `+Z` with its two joint centres
one pitch apart side by side (the same pitch for every link); (3) the path is a
`closed_point_path` in the track solid's own frame, at joint-centre height; (4) the tensioner
lists the path point indices of the sliding end. `datum check` validates the build phase
(closure `E0755`, joint ranges `E0756`); `datum simulate --motion` runs a whole circulation
(joint ranges, tensioner, clearance). The complete worked example is
`examples/stand_in_chain.datum`:

```datum
// an EXCERPT of examples/stand_in_chain.datum (the full program compiles)
let path = closed_point_path(concat(right_end, left_end), (0, 0, 1));    // joint-centre line
let slide = tensioner([0, 1, 2, 3, 4, 5, 6, 7, 8], (1, 0, 0), -4mm, 4mm, post);   // the right end
ride(track, path, [a0, b1, a2, b3, a4, b5, a6, b7], 0mm, slide);
emit assembly(track, post, a0, b1, a2, b3, a4, b5, a6, b7);
```

Choose the joint range from the track: the twist on a bend of radius `R` is about
`2·asin(pitch / 2R)` per joint (≈ 63° for a 26 mm pitch on R 25), a climb or a bump tilts it.
If `E0755` says the chain is too long / short, change the track length or the link count, or
widen the tensioner travel.

`datum assembly` assembles the chain OPEN and lays it in from above. A channel the links cannot
be lowered into (a roof, lips over the links — `E0764`) is THREADED instead: add
`thread_from(entry)` as the last `ride` argument, with `entry` an arc length along the path
where the channel is open (each link goes in there) — the open chain is then pulled along the
path and certified clear of the structure (`E0765`) with every joint in range (`E0766`). A
track open on one side takes `drop_in((x, y, z))` (the direction the links move in).

For a threaded ride, assembly and geometry exports also require a passing circulation.
Use `datum simulate --motion` to inspect the certified clearance between the links and
fixed structure. A bound below 0.0002 mm gives `W0750` and exit 3. To write geometry
with an indeterminate verdict, pass `--allow-indeterminate`. The command still exits 3.

### 6.12a A carriage on a curved track — sweep the guide, place the carriage with `on_path`, `rack_along` for the rack

When a carriage rides a 3D path (it climbs and turns at once), build EVERYTHING in the path's own
frame from ONE `point_path`, never by hand (no finite-difference frames, no arc-length searches, no
teeth fused one by one): sweep the channel / guide along the path, model the carriage once as if
the path ran along `+Z` through the origin (`+Y` up, `+X` to the left of travel — the frame its
sections are drawn in) and set it at any `s` with `on_path`; it sits exactly where the sweep is.
The rack is `rack_along`: one band swept along the stretch it covers with every tooth gap cut in a
single boolean, a tooth every `π·module` of how far a pinion carried along it ROLLS. Keep its root line off the wall
face (let the band stand a little proud and reach back into the wall), then `fuse` it in. A complete
program along these lines is `examples/path_rail_track.datum` (it sweeps a guide groove into the
floor instead of the stop blocks and shows the carriage at three stations):

```datum
fn main() {
    process fdm;
    emit track();
}

fn smooth(t: Dimensionless) -> Dimensionless {
    return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
}

fn track() -> Solid {
    // 140 mm along +X, an S of 40 mm sideways and a 30 mm climb at once; `up` kept vertical
    let n = 56;
    let path = point_path([(140.0mm * i / n, 40.0mm * smooth(i / n), 30.0mm * smooth(i / n)) for i in 0..n + 1], (0, 0, 1));
    let channel = polygon_profile([
        (-20.0mm, -4.0mm), (20.0mm, -4.0mm), (20.0mm, 20.0mm), (14.0mm, 20.0mm),
        (14.0mm, 0.0mm), (-14.0mm, 0.0mm), (-14.0mm, 20.0mm), (-20.0mm, 20.0mm),
    ]);
    // the rack on the left wall (face x = 14): root 1 mm in front of it, teeth toward -x
    let rack = rack_along(path, 1.0mm, 20deg, 6.0mm, (11.75mm, 14.0mm), (-1, 0), 8.0mm, path_length(path) - 8.0mm);
    // a stop block every 25 mm along the right wall's top edge line
    let stops = [on_path(move(box(4.0mm, 3.0mm, 2.0mm), -18.0mm, 20.0mm, -1.0mm), path, s) for s in path_stations(path, (-16.0mm, 20.0mm, 0.0mm), 25.0mm, 10.0mm, 130.0mm)];
    return union(fuse(sweep(channel, path), rack), ..stops);
}
```

`trace_path(path, (x, y, z), s0, s1)` gives the line a carriage point runs along (to sweep a rail
or groove for a pin that sits off the centre line), `sub_path` a stretch of the path to sweep a
guide over part of it. A part placed with `on_path` at several `s` is still ONE part's geometry:
a carriage that MOVES is its own part in an `assembly` (§6.13).

**The carriage that travels: `rail_along` and `rack_drive`.** Never place the carriage at many `s`
by hand to check it (probe files, clearances measured one pose at a time): make it a part joined to
the track by `rail_along(track, carriage, path, lo, hi)` and `datum assembly` sweeps `s` over the
range (every pair certified clear between samples, contacts reported at their `s`), proves the
carriage is stopped before it runs off either end of the path and captured in its guide on the
way, and threads it in from an open end of the path when mounting. Its locator is a marker placed
with `on_path` at the carriage's home `s` (in the track's coordinates), the carriage built there
with `on_path` too. A pinion on the carriage that meshes a `rack_along` rack is a part on a free
`pivot`, then `rack_drive(rack, pinion)`: the travel turns it so it rolls on the rack, and its
real teeth are checked against the rack's in the sweep. Put the home at a tooth station
(`rolling_stations(path, (x, y, z), π·module, s0, s1)[k]`) and turn the gear half a tooth
(`180° / teeth`) so a gap faces the rack (`E0527` names the turn when it does not); its centre
`r + offset` from the pitch point along the teeth's direction (`offset` ≤ half a module: the
backlash). Capture the carriage in the groove (a round tenon on a narrower neck in a keyhole
groove) and close the ends: an end wall fused to the track at one end, a stop glued on at the
other AFTER the carriage is threaded in from it. What cannot be put on the carriage inside the track
(a pinion and its cap under a roof) is put on it on the bench, and the lot threaded in as one unit;
leave that unit room along the whole way in, its bolt heads, nuts and bought parts (imports,
`reference(…)`) included. The full program is `examples/path_rail_drive.datum`:

```datum
// (excerpt) the carriage at its home, a tooth station of the rack
let stations = rolling_stations(path, (11.75mm, 14.0mm, 0mm), 3.14159265358979mm, 20.0mm, path_length(path) - 20.0mm);
let home = stations[10];
let carriage = on_path(carriage_body(), path, home);
let frame = on_path(cylinder(0.1mm, 0.1mm, datum_z()), path, home);
rail_along(t.part, provide(carriage.rail, Seat { d: 4mm }, frame), path, 30.0mm, 80.0mm);
// the pinion (12 teeth, turned half a tooth: a gap faces the rack) on its post
pivot(provide(carriage.post, Seat { d: 3mm }, axle), provide(pinion.bore, Seat { d: 3.6mm }, hub));
rack_drive(t.rack, pinion);
```

**Printing a guide in sections.** Use one path for the full travel and give `rail_along` the
part carrying the start of the guide. Clamp the guide sections together with rigid connectors
such as `panel_mount`. Give the carriage two short pins spaced along the path so one still
rides the first groove when the other enters the next. The guide must hold the carriage at every
`s` it travels: an opening in the groove's walls that both pins fit into at once leaves the run-off
claim INDETERMINATE and the report names an `s` inside it; a hole that one pin is always past does
no harm. At each transfer, look for
`captured by both` in the assembly report. For a motor with a separate rotating shaft, fix
its solid to the pinion with `attach` and place the pivot between the pinion and the motor
bearing. The reference shaft must model real material inside the bearing.

### 6.13 A machine is an ASSEMBLY — never solids moved into place and `union`ed

A machine (a mechanism, a frame with screwed parts, anything that is MOUNTED) is written as
parts in their OWN frames joined by connectors and composed with `assembly(...)`. Datum then
places every part, proves it is held, proves the mechanism moves over its ranges, finds a
mounting order and writes the mounting instructions (`datum assembly`), and `datum export` writes
one global STEP (every part at its solved pose, real threads) plus one print file per distinct
part. A `union` of moved solids gets none of that — only the clearances someone thought to write
down. If a connector the machine needs does not exist, say so and extend datum; never fall back
to a union layout.

- printed screws: `screw(placed_hole_cutter, placed_thread)` — keep the placed features; the
  thread's part is the one that turns (checked at every angle). A NUT turned onto a fixed stud is
  `screw(hole, thread, turning(hole))`; `turning(hole, thread)` when either may turn (`W0772`
  hints at a nut on a held stud);
- turning / sliding / set-down parts: `pivot`, `slide`, `rail`, `rest` with LOCATED interfaces
  (a marker disc carries the frame; fuse it to a cylinder spanning the pin's / guide's length);
  a `rest`'s locators sit ON the touching faces — a part `datum assembly` measures more than
  0.025 mm off its support is loose (`E0786`);
- several identical seats on one part: keep the interface `provide` returns;
- the field, workpieces: `reference(…)`, `attach`ed to the ground part or set down with `rest`: no
  obstacle to the insertion order. A bought part, a plug's room: `reference(…)`, fixed to its part
  with `attach`, `glue`, `nest` or bolts (on the ground part not with `attach`): it goes in with that
  part, and every way is kept clear of it;
- poses: write the machine as a function of its drivers (`fn maschine(hub: Length)` with
  `slide(guide, bush, 0mm, travel, hub)`) and emit each pose to check;
- groups for obligations: `union(..boards)` of members is measured where the assembly puts them.

```datum
struct Axle { d: Length }

fn main() {
    process fdm;
    // a block with a printed M6 hole, a printed shoulder screw, a link turning on the shoulder
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let link = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(bolt.shoulder, Axle { d: 7mm }, shoulder), provide(link.bore, Axle { d: 7.4mm }, bore));
    let demo = assembly(block, bolt, link);
    emit demo;
}
```

`datum assembly` on it: the link is retained between block and screw head, and the order is
block, link (held by hand), screw (≈ 5 turns until it seats). It also prints `W0770` for the
0.2 mm radial play.

For a loose COLLECTION of solids that is not mounted (a print bed, a kit of separate pieces), a
`union` deliverable still exports as one named, grouped STEP, and `obligation(interference(x) <=
0.0, fdm)` checks every pair of its solids; `import_geometry feld "vendor/ref.stp#product"`
imports one product of a supplied STEP.

### 6.14 A spring-loaded part

Assemble the base and cap with a rigid connector. Locate the coil on two planar seats with
both locator +Z axes pointing toward the cap. The pin's finished surface guides the
spring. Its 0.7 mm limit is radial play. Tie the force requirement to the installed site
and check the assembly before exporting it.

```datum
struct Seat { d: Length }

fn spring_fixture(force_min: Force = 39N) -> Part {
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
    obligation(spring_force(bias) >= force_min, fdm);
    return assembly(base, cap);
}

fn main() { process fdm; emit spring_fixture(); }
```

Use `datum check` for alignment, stock and operating limits, then `datum assembly`
for finished bearings, clearance and relaxed insertion under preload. For travel, use a
real `rail` or `slide` range, place the assembly at each desired driver coordinate, and
read the certified bounds with `datum simulate --motion`. The two-pose
[plunger example](../examples/compression_spring_travel.datum) gives 39.794922 N at
32 mm and 66.324870 N at 28 mm. See [Springs](../LANGUAGE.md#96-springs).

#### A printed leaf spring in one piece with its part

Use `printed_leaf` to build the relaxed cantilever. Place it with `move` or
`rotate`, fuse its full embedded root into the host, and keep that placed
binding for `leaf_between`. Apply `process fdm` and assign the host filament and
`print_up`. The leaf's +X runs along the beam, +Y across its width and +Z
toward the pad.

- Keep the flexible span at least ten thicknesses long and meet the FDM minimum wall.
- Back both broad faces of the root overlap with host material over its full length and width.
- Locate the second part's finished pad with +Z toward the pad material. Leave
  0.025 mm edge margin around the crown contact throughout travel.
- Keep the leaf preloaded and the deflection at or below 30% of the span.
  Force and strain follow the large-deflection elastica. Check the repeated strain
  throughout travel. Printing with the beam axis in the layer plane gives the
  along-layer allowance.
- To push through a gap, give the leaf a rigid pin with the optional sixth
  argument: `printed_leaf(45mm, 6mm, 1.5mm, 10mm, 3mm, 21mm)` stands a Ø6 crown
  21 mm above the tip. The pin turns with the tip, so its crown slides outward on
  the pad (5.6 mm at 10.28 mm travel here). Size the pad for that slide. The
  pin's tilt also takes up part of the travel, so the leaf bends less.
  [Stemmed leaf example](../examples/printed_leaf_stem.datum).
- Keep the beam gauge and crown intact and leave space for the full bend.
  Provide a straight pad approach and retain the pad mechanically.

The [complete sliding-pad example](../examples/printed_leaf_spring.datum)
mounts the pad on a rail with a keeper. Run `datum check` and `datum assembly`
to verify the root, force and mounting order. `datum export` writes the relaxed
host for printing and the deflected host in the assembled STEP. Add
`spring_fem(site)` and run `datum assembly --fem` to request the linear cross-check
(bare leaf, travel at most 5% of the span).

#### A box with a printed living hinge

Model the box and lid as two members. Put a located root at each edge, with
both +Z axes along the intended hinge axis and relaxed +X pointing from the
box toward the lid. Reserve the full web's width and thickness at each root.
Put the box behind A's root plane and the lid beyond B's root plane, and leave
space for the web and lid to sweep. Use matching FDM settings and filament on
both parts.

Inside the design function, after defining the two located faces `ra` and `rb`,
add the web and hinge as follows.

```datum
let web = living_hinge(12mm, 8mm, 1mm, petg);
let hinge = flexure_joint(ra, rb, web, 0deg, 20deg, 10deg);
obligation(spring_torque(hinge) >= 14N * 1mm, fdm);
```

- Keep the flexible span at least ten times the thickness. For a flat print,
  use at least two layers of thickness and two extrusion widths of web width.
  When printing with the hinge axis vertical, use at least two extrusion
  widths of thickness and two layers of web width.
- Keep the full operating range within ±30°. A longer web reduces strain for
  the same angle within that range. The repeated strain limit can narrow the
  range further.
- For along-layer bending, keep both resolved build directions perpendicular
  to the relaxed web span. A build direction with a component along that span
  incurs the across-layer knockdown.
- Supplying `at` holds the angle externally. Under an applied load, the
  external hold must supply the drive torque reported by `datum assembly`
  (W0834). Omit `at` to solve for a passive equilibrium.
- Emit both members in one `assembly`. Verify with `datum check` and
  `datum assembly`. Use `datum export` for the one connected, straight print
  and the separate working assembly with the curved web.

The [complete clip example](../examples/printed_living_hinge.datum) uses the
same root and print layout. Its 10° pose requires 14.544410 N·mm of bending
moment, and assembly certifies the 0–20° operating range.

#### A pull spring on two pins

Place the pins with ordinary rigid connectors. Locate the bearing points with +Z along
the pull and +Y along both pins. Use `spring(a, b, pull)` and leave a common pin end
accessible until both hooks are seated. Install the backing keeper before releasing
the preload. [Extension fixture](../examples/extension_spring.datum)

#### A torsion-sprung lid

Reuse the axle and hub from a ranged `pivot`. Put one locator inside each slot
with +X across the slot and +Y perpendicular to the axle. Use `torsion_on` to
set the preload at the closed stop, then compare `spring_torque(site)` with a
`Torque` threshold. Allow the tip to move inside the backed slot as the spring
shrinks radially and grows axially. A sloped bearing wall can follow the leg's
transverse movement as it rises.

The example uses a 1.2 mm wire spring with a 6 mm mean diameter, eight active
turns, and 25 mm and 10 mm legs. Its 60° flap has a bore sized with
`fdm.running_clearance`. The cheek and covers leave an axial entry for the
relaxed coil and go on after the coil and flap. `datum assembly` certifies its
54–190 N·mm torque range and reports the winding angle and torque in the
verified mounting order. [Torsion-sprung flap](../examples/torsion_spring.datum)

#### A disc spring under a cap

Apply one `disc_spring` between the lower outer rim seat and the upper inner rim seat.
Make both planes continuous across their respective rims, and leave the full insertion
stroke before fastening the cap. Disc stacks and multi-turn wave springs are outside
the supported model. [Disc fixture](../examples/disc_spring.datum), [wave fixture](../examples/wave_spring.datum)

#### An O-ring face seal

Cut a rectangular groove with uninterrupted cylindrical walls in the floor member.
Locate the floor and lid on their finished planes. Use `o_ring_gland` with a fractional
service swell and allow straight lid closure from the open groove. The report checks
geometry and leaves sealing pressure unspecified. [Face seal fixture](../examples/spring_o_ring.datum)

### 6.15 A plunger held closed by its spring

Use a captive rail with a round guide and an anti-rotation key. Omit `at` so the
carriage settles under the coil force and the declared dead load. Put a located
bearing on the cap and another on the carriage. Point both stop axes into the
allowed half-space and use `spring_stop` on those faces. Bond the cap to the base
through its own connector so the supporting path reaches ground independently of
the carriage. Put the hit face on the spring-loaded body or on a member rigidly
fixed to it. Keep the rail mechanically captive if the load opens the stop.

Run `datum check examples/spring_plunger.datum`, then
`datum assembly examples/spring_plunger.datum`. The latter reports the measured
stop reaction and its bearing. With the 10 N load applied, the upper stop carries
3.265 N and passes the `>= 3N` obligation. Assembly credits preload only when
the stop has a certified positive lower reaction bound at the same pose with all
`load(...)` calls removed from the balance. To check a released plunger, use 20 N and compare
its upper reaction with `== 0N`. The carriage settles at about 6.985 mm. To check
the effort needed to hold a pose, prescribe `at` on the rail and use
`drive_force` on its two located interfaces. [Complete plunger example](../examples/spring_plunger.datum)

### 6.16 Splitting a part that is too big for the printer — `dovetail_joint`, `lap_dovetail`

Split the part at a seam plane into two halves (each fits the bed), join them with 2–3
DOVETAILS along the seam and ONE screw / bolt (the dovetails hold everything but the slide back
out; the screw holds that). Recipe:

1. Build each half in the SAME frame as the whole part, cut at the seam: the tail half ends on
   the seam plane, the socket half starts there. Put the seam on a plane you can name.
2. `let d = dovetail_joint(neck, depth, plate, 14deg, hold);` — `plate` = the thickness AT the
   seam (a raised rib: the rib's height there, or move the seam off the rib), `hold` = the
   pull-apart force ONE tail must carry. Leave the fit out: it comes from the process tolerance.
3. Place the builder frame on the seam: origin on the seam at the plate's BOTTOM, `+x` into the
   socket half, `+z` up through the plate (a seam along `y` needs no rotation; along `x`:
   `rotate(…, 0, 0, 1, 90deg)` first). Place `d.tail` and `d.socket` with the SAME `move` /
   `rotate` for each tail position; fuse every tail into the tail half; cut every socket from the
   socket half LAST.
4. `joint(socket_k, tail_k);` per tail; add the screw: a located `bolt(…)` across the seam (the
   socket half's far face takes the head) or a printed `screw(…)`.
5. Print both halves with the plate's normal along `print_up` (the default `+Z` when the plate
   lies flat in its frame).
6. `datum check` (undercut / fit / strength / printable, analytic); `datum assembly` (zero DOF,
   the measured proofs per tail, "Slide the 2 dovetail tails … moving down (−Z). Then bolt …").

`examples/dovetail_split_block.datum` is the complete program (two tails + one M3 cap screw).
Without the screw `datum assembly` reports the tail half loose (`E0366`, "not held in its
dovetail"); a fit looser than the process' running clearance is `E0796`; a neck too thin for
`hold` is `E0797` (the message names the width that carries it).

**The stacked lap — `lap_dovetail` (the stronger split, no ledges).** Along the seam half A keeps
the UPPER layer of the plate, half B the LOWER layer; the layers lie on each other (the lap) and
each layer carries tails that reach past the lap into the other half; screws go vertically
through BOTH layers (a clearance hole in A, the thread only in B). Recipe:

1. Pick the lap `x1 ≤ x ≤ x2` (wide enough for the screws: hole + 2 × wall) and the lap plane
   `zl`. Build A as the whole part ∩ (`x < x1`, all `z`) ∪ (`x1 ≤ x ≤ x2 − g`, `z ≥ zl`), B as the
   whole part ∩ (`x > x2`) ∪ (`x1 + g ≤ x ≤ x2`, `z < zl`) — `g` = the fit, so only the lap face,
   the flanks and the screws position the halves.
2. One `lap_dovetail(neck, depth, layer, angle, hold [, supported])` per layer (`layer` = that
   layer's thickness). UPPER tails (A's, into B): `move(d.tail, x2, y, zl)` /
   `move(d.socket, x2, y, zl)`. LOWER tails (B's, into A): the same turned 180° about `y` —
   `move(rotate(d.tail, 0, 1, 0, 180deg), x1, y, zl)`. Fuse the tails, cut the sockets LAST.
3. Keep every socket in B's upper half free of B material ABOVE it (anything of B over a socket
   traps A's tail — `datum assembly` then finds no insertion order).
4. `joint(socket_k, tail_k);` per tail; `screw(hole, thread)` per printed screw (its thread
   hole cut from B at the lap plane, its clearance hole from A, the head on A's top).
5. Print both halves plate down. The upper-layer half's tails and its layer look down above the
   bed: print it WITH SUPPORT there and say so with `supported` (else the measured printable
   proof is `E0798`) — or print it upside down if its top is flat.
6. `datum assembly`: zero DOF with the screws (loose without, `E0366`), "Lower `a` onto `b` (its
   tails into their sockets … and its sockets over the tails …) until it rests on the lap", then
   the screws; every dovetail proof per tail.

`examples/lap_dovetail_block.datum` is the complete program (one tail per layer, two M6 screws).

### 6.17 Labelled parts — `label`, `text_profile`

Parts that look alike say on themselves which one they are. Print the text from the numbers the part is
made from, so it is never wrong, and check that it fits.

```datum
fn main() {
    process fdm;
    let lengths = [40mm, 55mm, 70mm];
    emit union(..[move(post(i + 1, lengths[i]), 0mm, 20mm * i, 0mm) for i in 0..3]);
}

// A bar with its number and its length engraved in the top: "P2  55mm".
fn post(number: Count, length: Length) -> Solid {
    let size = 6mm;
    let words = label("P", number, "  ", length);
    require(text_width(words, size) <= length - 6mm);
    // 0.6 mm deep, and higher than the top so that the cut leaves no skin.
    let mark = extrude(text_profile(words, size), 2mm, datum_z());
    return cut(box(length, 12mm, 12mm), move(mark, length / 2, 6mm, 11.4mm));
}
```

- The profile is centred, so `move` it to where the middle of the label belongs. Labels of one size stand
  on one line, whatever their letters.
- Letters of a font file: `import_font brand "fonts/Brand.ttf";` at the top, then
  `text_profile(words, size, font: brand)` and the same `font:` in `text_width`.
- `cut` engraves, `fuse` raises: let a raised text start 0.4 mm inside the part.
- The letters are read from +Z. Turn the extruded text with `rotate`, never with `mirror`:
  `rotate(mark, 1, 0, 0, 90deg)` is read from the front (−Y), `rotate(mark, 1, 0, 0, 180deg)` from below.
- Several lines and columns: `label("Part\tLength", "\nRail\t", a, "\nPost\t", b)`, see
  `examples/text_label.datum`.

## 7. The `..` spread

`..list` is valid **only as a call argument**, and only into a **variadic** builtin
(`union`, `fuse`, `assembly`, `label`). It flattens the list's elements in order:

```datum
return assembly(..gears);     // OK
return union(..solids);       // OK
```

A spread of a non-list (`union(..1.0mm)`) or a wrong element type (`union(..[Count])`)
is `E0119`. A spread anywhere else (`let x = ..xs;`, `[..xs]`) is a parse error
`E0002`.

---

## 8. Per-part process, material & emit

- `part.process = <process_ident>;` (optionally with settings: `= fdm { infill: 1.0 };`),
  `part.material = <material>;`, `part.print_up = (x, y, z);` and `part.name = "<literal>";`
  (*Part names* below) are the **only** assignment forms. The base must be
  a `let`-bound `Solid`/`Part`; the value must be a process (`fdm`, `cnc_mill`, …) /
  a material (`petg`, …) / a direction / a name literal. Any other assignment target (e.g.
  `xs[0] = v;`) is rejected.
- A part's process, settings and material belong to its **geometry**: `let b = a;` makes
  `b` the same part (giving `a` and `b` different processes, settings or materials is
  `E0707` — and so is any part written differently by two bindings, e.g. two calls of a
  helper `fn`). Set them on an
  `assembly(...)` result and its members inherit them (a member's own setting wins; a
  `union(...)` passes on only what it assigns or inherits — a bare preview union passes
  nothing; one part in two assemblies that make it differently is
  `E0707`).
- `emit <expr>;` declares a deliverable; `<expr>` must be assignable to `Part` (a
  `Solid`, `Part`, or `StandardPart`). Emitting a list or tuple is `E0100`.
- **`emit` controls export.** Only emitted parts are exported by `datum build -o`. A
  single `emit` is exported to one `-o` file; multiple `emit`s with one `-o` is a
  usage error (split them). `datum export <path> -o <dir>` writes EVERY part — each
  emitted part and each member of an emitted assembly — as `<part>.step` + `<part>.stl`,
  plus one `<deliverable>.3mf` with all printed parts of each deliverable (copies included)
  for the slicer — a print shared between deliverables (a living hinge two machines share)
  only in the first one's, with all its copies, so the 3MFs together are the print list. A
  `<deliverable>.3mf` datum did not write (a slicer project saved into it) is never replaced:
  the export stops with `E0510`.

### Part names (LANGUAGE.md §7.5)

- `part.name = "3-BS-A-2001_Kopf";` — a STRING LITERAL, on a part, an `assembly(...)` or a list
  of parts, wherever the code holds that ONE distinct part: inside a builder that makes exactly
  one part (every call names its copy alike), or where the part is bound. Without a project file
  any 1–96 characters of `[A-Za-z0-9_-]` (`E0201`; umlauts as `ae`/`oe`/`ue`/`ss`).
- Name a separately fabricated coil with `coil.name = "3-BS-A-2001_Feder";` on its
  `printed_coil(...)` specification. A printed leaf fused into a host is integral to that host,
  so name the host. Export writes the relaxed geometry for fabrication.
- One name = one distinct part (same geometry, made and printed the same way): two different
  parts with one name `E0203`, copies named differently `E0202`. A builder that makes SEVERAL
  distinct parts (its parameters change the geometry) cannot name them with one literal — name
  each where it is bound: `let brett_a = [b1, b2]; brett_a.name = "…";`.
- A `datum.toml` above the design (LANGUAGE.md §7.5) adds the project's naming CONVENTION
  (`E0206` names the wrong field) and the name REGISTRY: a new name is `W0200` until `datum names
  register <path>` records it (the writing commands refuse it, `E0209`); a number already used or
  retired is `E0208` — pick a new one, never edit the registry by hand.
- Names show up as the export's file names, STEP products, Fusion documents, the BOM's `named
  parts`, and beside the member names in `datum assembly`.

---

## 9. NOT supported — never generate these

- **No if-expression.** `if` is a statement: `let x = if c {…} else {…};` ⇒ `E0002`.
- **No `while`, no `loop`, no `break`/`continue`.** Only the bounded `for` (and its
  expression twin, the list comprehension `[e for i in lo..hi]`).
- **No `else if` keyword.** Nest `else { if … {…} else {…} }`.
- **No return buried only in `if`/`for`.** A non-unit fn needs a **top-level**
  `return` (`E0100`). Use early-return-then-fallthrough.
- **No boolean operators** `&& || !`, no `!=`, no `%`, no exponent, no bitwise, no
  ternary. The full operator set is `+ - * / >= > <= < == =`. Booleans come only from
  comparisons; there are no `true`/`false` literals.
- **No maps/dicts/sets.** Only homogeneous lists `[T]` and fixed tuples `(T, U, …)`.
- **No user types beyond `struct`.** No enums, type aliases, unions, generics,
  function types, optionals.
- **No globals, no top-level `let` / parameters.** The only module-level value is a
  `context c: T = default;` (§2): read by the module's functions, set only by name
  where the module is entered from outside, never inside it (`E0123`).
- **No taking a `Text` apart.** `"M6"` and `label("M", 6, " x ", 20mm)` are `Text` values you
  bind, pass, return and keep in lists and structs (LANGUAGE.md §6.4). No `+`, no `==`
  (`E0110`), no `t[0]`, no `len(t)` (`E0118`). In a string only `\"`, `\\`, `\n` and `\t` start
  with a backslash (`E0541`).
- **No computed part name or import path.** `part.name = "3-BS-A-2001_Kopf";` (LANGUAGE.md
  §7.5) and `import "path";` take a string literal only (`E0200` / `E0002`).
- **No indexed assignment** (`xs[i] = v;` is rejected). The only assignable forms are
  `part.process = <process>;`, `part.material = <material>;`,
  `part.print_up = (x, y, z);` (the print orientation: the part-local direction that points
  up when printed — the FEM / snap-joint build axis; `datum export` writes the STL turned so
  it points `+Z`) and `part.name = "<literal>";` (see *Part names* below).
- **No absolute coordinates for *part placement*.** A `Part`'s position in an
  assembly derives from connectors (`connect`/`bolt`/`mesh`), never x/y/z. (You
  *may* rigidly `move`/`rotate` a **`Solid`** to re-frame its own geometry — e.g.
  to normalize an imported B-rep before booleans/connectors — but that transforms
  geometry, not a part's assembly placement.)
- **No `assembly` of a bare `StandardPart`** (`E0314`); join it with `bolt`/`connect`.
- **`Part` cannot be used where `Solid` is expected** (no cast back); `assembly`
  returns `Part`, `union` returns `Solid`.
- **No named arguments to builtins/contracts/standard-part builders** (positional
  only; named ⇒ `E0100`), but for the options of `text_profile` and `text_width` (`stroke:`, `font:`,
  `align:`). Named arguments to **your own** `fn`s are fine and
  encouraged (`gear_pair(module: 2.0mm, z1: 17, …)`).
- **Spring forms are the documented ones only:** purchased round-wire compression,
  extension and torsion springs, disc and wave springs, O-rings, and printed leaves,
  printed rectangular coils and living hinges (LANGUAGE.md). Use the dedicated wire or
  filament stock and position both seats with ordinary assembly connectors. Spring specs and installed sites
  are separate values. `spring_force(site)` is an obligation-only metric.
- **No block comments** (`/* */`); only `//` line comments.
- **Empty list `[]`, empty tuple `()`, 1-element tuple `(a)`** as a tuple — rejected
  / collapses. Tuple arity is always ≥ 2.

---

## 10. Compile → check → repair workflow

1. **Generate** the program (file or directory).
2. **Run `datum check <path>`.** Exit 0 + an `OK:` line = it compiles. Otherwise it
   prints one or more `[Exxxx] Error: <message>` lines with a source caret, and exits
   non-zero. (`check` is static only — it never runs geometry.)
3. **Read the code + message.** The message is precise and is your repair signal.
   Use the table in §11 to understand the code class.
4. **Repair the smallest thing** the caret points at, then re-run `datum check`.
5. When `check` is green and the design has obligations, run **`datum verify <path>`**
   (measures real geometry: PASS/FAIL/INDETERMINATE) or **`datum build <path> -o
   out.stl`** (also exports). For assemblies, run **`datum assembly <path>`** (loose
   parts / collisions / fastener access / insertion order). To order the design's
   purchasable parts, run **`datum bom <path>`** — a deterministic, counted, sorted
   bill of materials (`Qty | Norm | Designation | Kind`) of its standard parts (an
   empty BOM is still exit 0).
6. **Look at it.** `datum draw <path> -o part.png` renders the four outside views
   (third-angle: FRONT from `−Y`, TOP from above, RIGHT from `+X`, ISO from
   front-right-above — a top-face slot is solid in TOP, dashed only where material
   hides it; the title block's `overall` is the tight W×D×H); add
   `--section <axis>=<offset>` (repeatable: `--section x=40 --section z=5mm`) for hatched
   cut-plane views that show **internal** features (slots, pockets, channels, wall
   thickness) the outside views hide. Read the PNG back — don't design blind. A plane
   exactly on a face (a slot floor) is cut 0.01 mm past it, and the label says so; a
   plane outside the part or through empty space is `E0484`: move it. An assembly:
   `datum draw <path> -o x.pdf --exploded` pulls it apart on one sheet, with numbered balloons and a
   part list, for whoever puts it together.
7. **Measure it — or a part you were given.** `datum inspect <path>` reports, for a design's
   built deliverables or any `.step` / `.stp` / `.stl` file, each body's volume, box and
   topology; `--section y=0` lists the exact curves a plane cuts (lines with their angle, arcs
   with their radius), `--ray x,y,z:dx,dy,dz` where a line enters and leaves, and `--thread`
   the thread of each body (pitch, Ø, flank angles, hand, the ISO 68-1 profile it matches) plus
   the flank gap and axial play of every screw / hole pair of the same pitch and hand. An STL's
   bodies are its separate mesh pieces (a hollow part stays one body). A measurement the kernel
   cannot make is `E0792` on stderr and exit `3` — check the file, not the source. Analysing a
   supplier's or a tester's STEP is a `datum inspect` run — never a hand-written kernel or mesh
   script.
8. **Find the line that made something.** `datum lookup <path> --at x,y,z` names the part, the
   construction step and the source line of the surface at that point. `datum draw <path> -o
   part.png --color-by part` (or `feature`) paints each one in its own flat colour and prints which
   colour is what.
9. **Show it to the user.** With the `datum mcp` server registered, `open(design)` gives you a
   link for them; they click what they mean and you get the source line with their words. See
   [AGENTS.md → Viewer](../AGENTS.md#viewer).

CLI exit codes: `0` accepted (and all obligations measured + passing); `1` rejected
(hard errors) **or** a measured obligation/collision hard-FAILs; `2` usage/I/O (file
not found, bad output extension, ambiguous `-o`); `3` **INDETERMINATE** — an
obligation/collision/order could not be measured (e.g. a metric-vs-metric
obligation), so the design is *not verified*. Never treat exit 3 as a pass.

Repair-loop heuristics, most common first:

- **`E0390` "no fn main"** — add `fn main() { … emit …; }`. This fires before
  everything else, so a missing/misnamed `main` masks all other errors.
- **`E0391` "emits no deliverable"** — add `emit <part>;` in `main`.
- **`E0100` "… has no return"** — move/add a **top-level** `return` (not inside `if`).
- **`E0100` incompatible dimensions** — your units don't work out (`Length+Angle`,
  `Length*Length`, etc.). Fix the arithmetic or annotations.
- **`E0100` "does not take named arguments"** — a builtin/contract got a `name:`
  argument; make it positional. (Only `text_profile` and `text_width` have options with names.)
- **`E0100` type mismatch `expected Solid, found Part`** — you returned/used an
  `assembly(...)` where a `Solid` is wanted; use `union`, or change the return type
  to `Part`.
- **`E0313`** — `clearance`/`interference` used outside `obligation(...)`; wrap it.
- **`E0311`** — `mesh(...)` on a part with no `provide(...GearMesh...)`; add the
  `provide`.
- **`E0332`** — two `provide`s on the same face; use a distinct face name (several LOCATED
  interfaces on one face are allowed, each with its own locator: use the values `provide`
  returns instead of the face name).
- **`E0343`** — a standard part outside the modeled subset (bad screw size/length,
  bad bearing designation); pick a supported one (§4.3).
- **`E0114`/`E0116`/`E0117`** — collection misuse: empty/mixed list, non-`Count`
  index, or indexing a tuple (destructure instead).
- **`E0002`** — a syntax form that doesn't exist (if-expression, `else if`, `while`,
  spread outside a call). Replace with a supported form (§9).
- **`E0001`** — an illegal character/operator (`!`, `!=`, `%`, `@`). Remove it.

---

## 11. Error code reference (verified)

Front end: `E0001` lex (illegal char/operator), `E0004` lex (numeric overflow),
`E0002` parse (any unsupported syntax form), `E0960` an item described twice by `///`. `N0001` = advisory note (obligations
deferred — **not** an error).

Type checker: **`E0100`** is the catch-all (dimension mismatch, annotation mismatch,
unknown name/type, arg arity/type, named-arg-to-builtin, illegal assignment target,
`process`/`emit` misuse, missing top-level return, `emit` of a non-deliverable).
Collection/control-flow band is precise: `E0110` non-Bool `if` (or a `Text` compared or
calculated with), `E0111` dimensioned (non-Count) range bound, `E0112` `for` over
non-list/non-range, `E0113` destructuring arity/non-tuple, `E0114` bad list/tuple literal (empty list, `()`, mixed types),
`E0116` non-Count index, `E0117` indexing a tuple, `E0118` `len`/index misuse,
`E0119` bad spread (non-list or wrong element type). `E0118` also covers `concat` misuse.
Module contexts (§2 *Shared configuration*): `E0122`–`E0128`. Part names (§8 *Part names*,
LANGUAGE.md §7.5): `E0200`–`E0210`, warnings `W0200`–`W0202`.

Evaluator / static-compose (these need a valid `fn main` to be reached): `E0300` fuel
exhausted, `E0301` arithmetic overflow, `E0305` division by zero, `E0311` `mesh` with
no GearMesh, `E0312`/`E0313` accessor misuse (`E0313` = clearance/interference outside
`obligation`), `E0314` `assembly` of a standard part, `E0332` duplicate interface on a
face, `E0343` standard-part outside the modeled subset, `E0390` no `fn main`, `E0391`
`main` emits nothing, `E0394` non-integer `for` range bound, `E0403` an `ensure` that
does not hold, `E0485` a math-function domain error (`tan(90deg)`, `sqrt` of a negative,
`atan2(0mm, 0mm)`), `E0486` an invalid polygon, spline landmark loop, line/arc
outline or sector, `E0488` a `fillet_profile` radius that does not fit / is
mis-counted. Geometry: `E0487` an `offset_profile` that collapses the outline,
`E0489` a `mirror` with a zero normal, `E0490` an `intersect` that is empty; the
warning `W0491` (never fatal) a `cut_opt` whose tool missed the base. W3 modeling:
`E0492` a non-positive `sphere` diameter, `E0493` a `revolve(profile, …)` whose profile
crosses its axis, `E0494` a degenerate `point_path`, `E0495` a point-path sweep running
along `up` (give one `up` per point), `E0496` a point-path sweep that folds or
self-intersects, `E0497` a list comprehension past 100000 elements. Path frames (§6.12a, all at
`datum check`): `E0520` an arc length / range off the path (or a `sub_path` / `rack_along` of an
arc or helix), `E0521` no upright frame there, `E0522` a traced line that stalls or needs too
many points / stations, `E0523` a bad `rack_along` tooth parameter, `E0524` a curve too tight for
the rack (names the `s`), `E0525` a `rail_along` carriage off its path (how far, the nearest `s`)
or a range off the path, `E0526` a `rack_drive` that does not resolve or a pinion not on the
rack's pitch line, `E0527` a pinion meshing the rack out of phase (the turn that fixes it), `E0528` an invalid
`segment_path` (no segment or a non-finite heading, a non-positive length / radius, a zero or
over-360° angle, a transition longer than its arc, a `path_turn` off level ground, a grade
reaching ±89°, over 2500 pieces). Import sandbox: `E0387` cycle, `E0389` escape, `N`-notes for ambiguity.

Text (§6.17): `E0540` a text that cannot be set (too long, empty, a character without a letter, letters
that run both ways), `E0541` a wrong escape in a string, `E0542` an option of `text_profile` /
`text_width` written wrong, `E0543` a letter height or stroke that cannot be made, `E0544` a font file
that cannot be used, `E0545` a text where one closed outline is needed; the warnings `W0540` a text that
comes out mirrored, `W0541` letter centres that fall out (from the built part, not at `datum check`),
`W0542` a value that is not zero and prints as `0`.

Located connectors: `E0356` a locator whose frame cannot be derived (a `union`/pattern),
`E0358` located/un-located mix (or `glue`/`nest`/`panel_mount` without locators), `E0364` a frame
not carried into its member, `E0365` a redundant located connector that does not line up (a
mis-drilled hole pattern), `E0368` a connector to a shape in no emitted deliverable (a second
builder call fused into nothing, or a whole part left out of the `emit`), `E0366` (`datum assembly`) a nested part not retained,
`W0369` (`datum assembly`, a warning) a bolt that a later part covers, `E0367`
robot-plan on located connectors. Assembled export (`datum assembly -o`): `E0501` not `.step`,
`E0502` writer failure, `E0503` an unplaced member, `E0504` an unplaceable fastener. Per-part
export (`datum export -o <dir>`): `E0508` `-o` not a directory, `E0509` nothing to fabricate,
`E0510` a write failed (the export's files are removed) or a `<deliverable>.3mf` datum did not
write (a slicer project) is in the way, `E0512` invalid laser stock or cut path, `W0516` a printed
part's 3MF mesh is not one closed surface (written anyway). `E0518` (also `datum build -o`) a STEP, STL
or 3MF that would not hold the whole part: it is not written. Parametric export (`datum export
--target fusion -o <dir>`, §4e of ERRORS.md): `W0901` a value that moves with a parameter but no
expression records (exported frozen), `W0910` a subtree exported as a frozen body, `W0911` a
derived parameter no expression records, `W0912` a decision no expression records, `W0913` a
feature held in its form at export (a dropped `cut_opt`), `W0920` a fixed assembly pose that
moves with a parameter, `W0921` a component frozen because the target cannot build it, `W0922` a
condition on the parameters Fusion cannot check, `W0923` a script larger than one Fusion call,
`W0940` a connector closing a loop that moves, `W0941` a freedom no joint kind holds, `W0960` an
exported parameter without a `///` description, `W0961` a description over 160 characters,
`W0962` a parameter that changes no Fusion document, `E0920`
`--strict` refused a fallback, `E0921` an underivable pose, `E0922` the target cannot build the
model, `E0923` an unknown `--part`, `E0924` the parametric compile does not build what datum
builds (exit 1), `E0927` a `--motion` value where datum's plan has another structure; datum's own geometry build of the design at the exported values runs first
(its `E04xx`, exit 1, nothing written).

Dovetails (`dovetail_joint`, LANGUAGE.md §9.3): `E0793` a builder argument / field, `E0794` bad `joint(socket, tail)` operands or a dovetail joining nothing, `E0795` the tail pulls out across the seam, `E0796` the fit jams / is too loose / misses its ledge, `E0797` the tail too weak for `hold`, `E0798` not printable in `print_up`, `E0799` (`datum assembly`) the built halves lack the features (a tail not fused whole or not attached to its half, material left in the socket); `W0787` default hold, `W0788` never joined, `W0789` a measured proof undecided.

Retained joints (`ball_joint` / `hinge_joint` / `joint`, LANGUAGE.md §9.3): `E0720` a builder
argument, `E0721` an unknown style (`keyed` / `snap` / `snap_repeated`), `E0722` no printable
geometry (the message names the largest feasible tilt / range / size), `E0723` bad `joint`
operands (pass the PLACED features, fused into two emitted parts), `E0724` an unknown joint
field; proofs (`check`): `E0725` no FDM process, `E0726` snap fingers without a material
(`part.material = petg;`), `E0727` keyed not assembleable, `E0728` snap fingers over-strained,
`E0729` snap too stiff to press in by hand, `E0730` not retained (names the pose and margin),
`E0731` a keyed escape pose inside the range (use `snap`), `E0732` snap holds too weakly,
`E0733` not free (binding / neck hits the opening), `E0738` a mating pair built in but never
joined; kernel (before any write): `E0734` the parts collide inside the range, `E0735` the
real geometry lets the feature out (a later cut opened the joint), `E0736` a feature lost
material in its part, `E0739` other material in the joint's keep-out space (a collar around
the fingers, a post in the cavity), `E0740` a jointed part is not one piece (a socket / ball
floating off its body), `E0741` a joint feature barely attached (a hairline interface),
`E0737` the jointed parts cannot be put together.
Warnings: `W0720` keyed retention is conditional (names the escape pose), `W0721` a joint
proof is indeterminate (exit 3 before a write unless `--allow-indeterminate`), `W0722` a
hanging snap joint on the default hold, `W0723` a joint feature never joined.

Post-build discharge (only `datum verify`/`build`): `D0001` obligation FAIL (exit 1),
`D0002` INDETERMINATE (exit 3), `D0003` PASS (exit 0).

FEM (§6.10, `docs/ERRORS.md` §4c): check time `E0800` bad `fixture`/`force`/`load_case` argument,
`E0801` no fixture, `E0802` no nonzero force, `E0803` bad mesh size, `E0804` loaded part without
a material, `E0805` malformed FEM obligation (incl. `safety_factor <=`/`==`, `max_deflection >=`/`==`),
`E0812` loaded part without a process, `E0813` / `E0814` a bad `joint_tension` (not a placed joint
feature of the part / pulling a joint toward its opening), `E0815` a bad assembly load case /
joint model, `E0816` `joint_gap` on a single-part or `tied()` case; `simulate`/`--fem` `E0806` empty region, `E0807` bad
region, `E0808` force on a fixture, `E0809` unconstrained piece, `E0810` exclusion covers the part,
`E0811` `simulate -o` output, `E0817` an assembly fastener that cannot be modelled; INDETERMINATE
`W0800` not run (no `--fem`), `W0801` tools missing,
`W0802` not converged, `W0803` element cap / timeout, `W0804` pipeline failure, `W0805` FAIL on a
mesh-limited upper bound, `W0806` a region the mesh cannot resolve (smaller mesh size / wider
region), `W0807` an assembly's contact solve not converged, `W0808` a `joint_gap` that measured
nothing, `W0809` a fastener the mesh could not preload; `W0816` singular edge peaks not counted in
the safety factor (a warning, exit unchanged).

---

## 12. Quick checklist before emitting

- [ ] Exactly one `fn main()`, no params, with ≥ 1 `emit`.
- [ ] Every non-unit `fn` ends with a **top-level** `return`.
- [ ] No if-expression, `while`, `else if`, `!=`, `&&`, `%`, maps, or absolute
      coordinates.
- [ ] Units work out under §3 (no `Length+Angle`, no `Length*Length`).
- [ ] `clearance`/`interference` only inside `obligation(...)`.
- [ ] Builders/contracts called **positionally** (but the options of `text_profile` / `text_width`);
      your own fns may use named args.
- [ ] `assembly` (not `union`) when you mean a `Part`; don't return a `Part` as a
      `Solid`.
- [ ] Standard parts within the modeled subset; `cap_screw` has a length, `hex_nut`
      does not.
- [ ] Emit the whole spring application in one assembly with both seats, any guide and both torsion leg slots.
- [ ] Fuse each printed leaf by its full root and keep its span, travel (≤ 30% of the span) and layer strain within the limits above.
- [ ] Use `spring_force` for axial springs and leaves and `spring_torque` for torsion. Use geometry checks for O-rings.
- [ ] Keep hook-on, winding or groove entry accessible before installing the last keeper or lid.
- [ ] Put stop locators on finished bearing planes and use a support rigidly anchored to ground.
- [ ] Apply operating loads in the ground axes. Use a separate emitted pose for each load case.
- [ ] Keep pin and rail retention when a stop opens. Run `datum assembly` to verify it.
- [ ] Read the stop reaction or signed drive effort against the intended pose obligation.
      Check prescribed ranges with `datum simulate --motion` and resolve any W0830.
      Check preload through the full range and leave room for relaxed installation.
- [ ] Each face gets at most one `provide` (or several LOCATED ones, each with its own locator).
- [ ] Every parameter an export exposes (part-function arguments, `context` fields) has a `///`
      description of what it changes (`W0960`).

---

*Grounded in `crates/datum-core/src/{types,token,lexer,parser,ast,typeck,units,
eval,process,material,fit,norms,standard,module}.rs` and `crates/datum-cli/src/
main.rs`, and cross-checked by compiling every example here against the real
`datum` binary (default build, geometry kernel on).*
