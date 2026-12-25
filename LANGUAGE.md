# datum CAD DSL — Language Reference (v2)

This is the **authoritative specification** of the datum CAD DSL as implemented by the Rust
compiler in `crates/datum-core/`. Every signature, type rule, error code, and example below is
ground-truth: read from source (`token.rs`, `lexer.rs`, `ast.rs`, `parser.rs`, `typeck.rs`,
`types.rs`, `units.rs`, `eval.rs`, `process.rs`, `material.rs`, `fit.rs`, `norms.rs`,
`standard.rs`, `module.rs`) and cross-checked by compiling against the `datum` binary.

It is written for an author (human or AI) running a **generate → `datum check` → repair** loop.
If you generate a form this document marks as unsupported, the compiler rejects it — see
[§13 Error codes](#13-error-codes). When in doubt, prefer the patterns in the worked examples.

> **Quick orientation.** A datum program builds mechanical parts. You write a `fn main` that
> selects a fabrication `process` and `emit`s deliverables; helper functions build `Solid`
> geometry, declare interface `provide`s, join them with `connect`/`bolt`, and assert
> `require`/`ensure`/`obligation` contracts. Types are dimensioned (`Length`, `Angle`,
> `Count`, `Force`, `Stress`, … — a general dimensional algebra, §2.3) so unit errors are
> caught statically.

---

## 0. Limits — forms that DO NOT exist (read this first)

Generating any of these is a compile error. They are called out here so you never emit them.

- **No `if`-expression.** `if` is a **statement only**; it yields no value.
  `let x = if c { 1 } else { 2 };` does **not** parse (`E0002`). To choose a value, assign in
  both branches of an `if` statement to a variable that is `let`-bound *after* the `if`… no —
  there is no such pattern either, because `let` requires an initializer and bindings do not
  reassign. Compute the value with a helper function or arithmetic instead.
- **No `while`, no `loop`, no `match`, no `break`/`continue`.** The only loop is the bounded
  `for` over a range or a list ([§7.3](#73-for--bounded-loop)); its expression twin is the
  list comprehension `[e for i in lo..hi]` ([§6.1](#61-lists-t)). `while true {}` → `E0002`.
- **No boolean operators or extra arithmetic operators.** The complete operator set is
  `+  -  *  /  >=  >  <=  <  ==  =`. There is **no** `!=`, `&&`, `||`, `!`, `%`, exponent,
  bitwise op, or ternary. `1 != 2` fails to lex (`E0001`) because `!` is not a token.
  Booleans come **only** from the comparison operators `>= > <= < ==`.
- **No maps / dicts / sets.** The only collections are the homogeneous list `[T]` and the
  fixed tuple `(T, U, …)`.
- **No user-defined types beyond `struct`.** No enums, type aliases, unions, traits, generics,
  or function types.
- **A `Text` is not taken apart.** `"M6"` is a value of type `Text`
  ([§6.4](#64-texts-text)): bound, passed, returned, held in lists and structs, joined with
  `label(…)`. There is no comparing (`==`), no `+`, no indexing and no `len` of one (`E0110`,
  `E0118`). A part NAME (`part.name = "3-BS-A-2001_Kopf";`,
  [§7.5](#75-part-names-the-project-file-and-the-name-registry)) and the path of an `import` stay
  string literals, never a computed text (`E0200` / `E0002`).
- **No block comments** (`/* */`).
- **No boolean literals.** `true` / `false` are not keywords; they lex as identifiers and
  resolve to "unknown name" (`E0100`). Get a `Bool` from a comparison.
- **Tuple arity is ≥ 2.** `(a)` is grouping (collapses to `a`), not a 1-tuple. `()` parses but
  is rejected by typeck (`E0114`). Never write `()`.
- **`..` spread is only an argument.** `let x = ..xs;` and `[..xs]` are parse errors (`E0002`).
  A spread is legal only in a call's argument list, into a variadic builtin. (The `..` of a range
  `lo..hi` in a `for` or a list comprehension is not a spread.)
- **Assignment `=` is a statement, not an expression**, and the **only** assignable places are
  `part.process`, `part.material` and `part.print_up` ([§7.4](#74-process-emit-and-the-per-part-process))
  and `part.name` ([§7.5](#75-part-names-the-project-file-and-the-name-registry)).
  `xs[i] = v;` parses but is rejected.
- **`let` requires an initializer.** No uninitialized or top-level `let`.
- **No global variables and no top-level parameters.** The ONLY module-level value is a
  `context` ([§3.7](#37-context--a-module-context-parameter)): typed, with a default, read by the
  module's functions, passed down automatically, and set only where the module is entered from
  outside (`lib::maschine(0mm, c: lib::cfg(tb: 4mm))`). Inside its module it cannot be set
  (`E0123`), and no binding may reuse its name (`E0122`).
- **A non-unit function must contain a `return`.** Bodies are flat (no implicit
  last-expression return). A `fn` declaring a return type but with no `return` is `E0100`.
- **`fn main` takes no parameters and returns unit.** Only `main` may contain `process` and
  `emit` statements.

---

## 1. Program structure and lexical basics

A program is a sequence of **items** (in any order): `import`, `struct`, `fn`. There is no
top-level header and no top-level statements or `let`.

```ebnf
program := item*
item    := import | import_geometry | import_assembly | import_font | struct | fn | context
```

### 1.1 Whitespace and comments

Whitespace (space, tab, CR, LF, form-feed) separates tokens and is otherwise insignificant.
Line comments are `//` to end of line. **There are no block comments**: a `/* */` sequence
lexes `/` and `*` as the division and multiplication operators.

**Doc comments — describing a parameter.** A `///` comment (three slashes, not four) DESCRIBES
the function parameter, struct field or module `context` it belongs to. The description is
carried, verbatim, to every export target as that parameter's description — in Fusion the user
parameter's comment (docs/targets/FUSION.md §3.4), which is all someone who has only the Fusion
document sees. Two placements, one per item:

```datum
pub struct Cfg {
    tb: Length,   /// Dicke der Schalbretter (radial, innen am Turm)
    ty: Length,   // an ordinary note: never exported
}
pub fn cfg(
    /// Dicke der Schalbretter — overrides the field's own description
    tb: Length = 3mm,
    ty: Length = 3mm, /// Dicke des Jochs
) -> Cfg { return Cfg { tb: tb, ty: ty }; }
/// Maschinenkonfiguration (the group: shown for a field that has no description of its own)
context c: Cfg = cfg();
pub fn maschine(
    /// Hub des Jochs: 0 = Führung, 9,28 mm = Freigabe
    hub: Length,
) -> Part { … }
```

- **Leading:** the `///` lines directly above the item (only whitespace and comments between
  them and it), joined by single spaces.
- **Trailing:** a `///` on the same line right after the item, or after the `,` / `;` that ends
  it. It always describes the item that ENDS on its line, never the next one — so
  `a: Length, /// …` describes `a`.
- An item described both ways is `E0960`. A struct field's description also describes the
  constructor parameter of the same name (unless that parameter has its own), so a `context`'s
  flattened parameters (`c.tb`, §3.7) can be described once, on the struct.
- A plain `//` comment **never** describes anything — ordinary comments stay private notes and
  never reach an export. A `///` anywhere else (before a `fn`, a `struct`, a statement) is an
  ordinary comment.
- Write the description in the team's language and say what physically changes, with the meaning
  of special values (`0 = …`). datum adds only the documents the parameter changes and its range.
  An exported parameter without one is `W0960` at export.

Why `///` and not every trailing `//`: `///` is the doc-comment convention authors (and AI
authors) already know, it is unambiguous to write, and it keeps every ordinary comment — English
implementation notes, `≈ 25.5` reminders — out of a document a client or team mate reads.

### 1.2 Reserved words

These cannot be used as identifiers:

```
import   import_geometry   import_assembly   import_font   context
pub   struct   fn   let   return   process   emit   if   else   for   in
```

`process` is a **soft keyword**: it doubles as the field name in `part.process` (the only
keyword usable after `.`). No other reserved word may be a field name.

The contract callees `require`, `ensure`, `obligation`, `provide`, `connect`, `bolt`, `bayonet` and the
builders are **not** reserved — they are ordinary identifiers the checker interprets by name.

### 1.3 Identifiers

```ebnf
Ident := [A-Za-z_][A-Za-z0-9_]*
```

Identifiers name variables, parameters, functions, structs, types, fit classes (`H7`, `g6`),
process idents (`fdm`, `cnc_mill`), and material idents (`pla`, `petg`, `abs`,
`aluminium_6061`, `mild_steel`). A local binding of the same name shadows a process or
material ident.

### 1.4 Number literals and units

There are **two** numeric token kinds:

- **`Int`** — a bare integer with no dot and no unit: `17`, `0`, `608`. This is the `Count`
  literal form (`Type::Scalar(Count)`).
- **`Number`** — `[0-9]+(\.[0-9]+)?(mm|deg|rad|N|kN|MPa|GPa)?` lexed as one token: `2.0`,
  `2.0mm`, `0.2mm`, `20deg`, `1.5rad`, `20N`, `2.5kN`, `30MPa`, `2.1GPa`, `3.14`. A `Number`
  with **no dot and no unit** is reclassified to `Int`; otherwise it is a `Number`. A
  unit-less `Number` like `2.0` is a `Count`.

The **only** unit suffixes (case-sensitive, written directly after the digits, no space):

| Suffix | Dimension | Stored as (canonical unit) |
|---|---|---|
| `mm` | `Length` | mm |
| `deg` | `Angle` | rad (× π/180) |
| `rad` | `Angle` | rad |
| `N` | `Force` | N |
| `kN` | `Force` | N (× 1000) |
| `MPa` | `Stress` | MPa = N/mm² |
| `GPa` | `Stress` | MPa (× 1000) |

So: `17` is `Count`; `2.0` is `Count`; `2.0mm` is `Length`; `20deg` and `1.5rad` are `Angle`;
`20N` and `2.5kN` are `Force`; `30MPa` and `2.1GPa` are `Stress`. There is no `m`, `cm`,
`in`, `kg`, `s`, `Pa` or `Nmm` suffix: write a torque as `20N * 10mm`, an area as `2mm * 3mm`.

A literal whose magnitude overflows `f64` (`Number`) or `i64` (`Int`) — or whose conversion to
the canonical unit does (`kN`, `GPa` scale by 1000) — is a lex error `E0004`.

`0..3` lexes as `Int(0) .. Int(3)` (the `..` token wins; the fraction group after `0.` fails on
the second `.`). A float range `1.5..2.5` lexes fine and type-checks (a unit-less `Number` is a
`Count`), but is rejected at eval (`E0394`, a range bound must be a non-negative **whole** Count).
A **dimensioned** bound like `0mm..3mm` is the case typeck rejects (`E0111`, range bound must be
an integer Count).

### 1.5 String literals

```ebnf
Str := '"' ( [^"\\\n] | '\"' | '\\' | '\n' | '\t' )* '"'
```

Double-quoted, on one line. A backslash starts one of four **escapes**, the same in every string:

| written | stands for |
|---|---|
| `\"` | `"` |
| `\\` | `\` |
| `\n` | a new line |
| `\t` | a tab |

Any other character after a backslash is `E0541`. So the two-inch mark is `"2\""`, and a string that
ends in a backslash is `"a\\"`: in `"a\"` the quote is escaped and the string is not closed
(`E0541`; one without its closing quote is `E0001`). A string is a `Text` value
([§6.4](#64-texts-text)), a part name ([§7.5](#75-part-names-the-project-file-and-the-name-registry))
or the path of an `import` / `import_geometry` / `import_assembly` / `import_font`. A path is written
with `/`; a new line or a tab in it (`"lib\teil"`) is `E0541`, in a part name `E0201`.

### 1.6 Operators and punctuation (longest match)

```
{ } ( ) [ ]      ::  :  ;  ,  .  ..  ->
+  -  *  /        >=  >  <=  <  ==  =
```

Two-char tokens beat their prefixes: `::` > `:`, `..` > `.`, `>=` > `>`, `<=` > `<`,
`==` > `=`, and `->` is its own token. **No** `!=`, `&&`, `||`, `!`, `%`, `&`, `|`, `^`,
`<<`, `>>`, `=>`.

Any byte matching no rule (e.g. `@`, `!`) is lex error `E0001`; the lexer never panics.

---

## 2. Types

```ebnf
type := Ident                              ; a named type
      | Ident '::' Ident                   ; a `pub struct` of an imported module: lib::Seat
      | '[' type ']'                       ; homogeneous list, nestable: [Solid], [[Count]]
      | '(' type ( ',' type )+ ','? ')'    ; tuple, ARITY >= 2: (Solid, Solid)
```

### 2.1 The type table

| Type | Source spelling (as annotation) | Where it comes from |
|---|---|---|
| Length | `Length` | `2.0mm`; length arithmetic |
| Angle | `Angle` | `20deg`, `1.5rad` |
| Count | `Count` | bare int `17`; bare real `2.0` (no unit) |
| Dimensionless | `Dimensionless` | result of `Length/Length`, `Angle/Angle`, `Force/Force`, … |
| Area | `Area` | `Length * Length` (mm²) |
| Volume | `Volume` | `Length * Length * Length` (mm³) |
| Force | `Force` | `20N`, `2.5kN`; `Stress * Area` |
| Stress | `Stress` | `30MPa`, `2.1GPa`; `Force / Area` (N/mm² = MPa) |
| Torque | `Torque` | `Force * Length` (N·mm) |
| Stiffness | `Stiffness` | `Force / Length` (N/mm) |
| Mass | `Mass` | (no literal suffix; canonical unit tonne `t`) |
| Time | `Time` | (no literal suffix; canonical unit `s`) |
| Density | `Density` | `Mass / Volume` (t/mm³; no literal suffix) |
| RotationalStiffness | `RotationalStiffness` | `Torque / Angle` (N·mm/rad) |
| *(derived)* | *(shown as its unit)* | other products or quotients such as `1 / Length` |
| Text | `Text` | a string literal `"M6"`; `label(…)` ([§6.4](#64-texts-text)) |
| Bool | `Bool` | a comparison result; arg to `require`/`ensure`/`obligation` |
| Solid | `Solid` | geometry builders, `union`, fn returns |
| Part | `Part` | `assembly(...)`; or a `Solid`/`StandardPart` where `Part` is expected |
| Axis | `Axis` | `datum_z()` |
| Face | *(not writable as an annotation)* | field access on a Solid/Part (`body.inner`); `mesh(...)`; `provide(...)` (the interface it registers) |
| FaceSet | *(not writable as an annotation)* | a `.face_<tag>` access on a Solid/Part (`b.face_top`) — a deterministic set of faces |
| EdgeSet | *(not writable as an annotation)* | a `.edge_<tag>` access (`b.edge_vertical`) or `edge_between(...)` — a deterministic set of edges |
| Surface | `Surface` | a 3D patch built by `surface_patch` or `trim_surface`, finished with `stitch` or `thicken` |
| Profile | `Profile` | a `*_profile(...)` builtin (`rect_profile`, `circle_profile`, …) — an opaque closed 2D section |
| Path | `Path` | a `*_path(...)` builtin (`arc_path`, `helix_path`, `segment_path`, `point_path`, `closed_point_path`) — an opaque sweep path |
| FitClass | `FitClass` | a fit symbol ident (`H7`, `g6`) |
| Struct(Name) | the struct's name (e.g. `Bore`), or `alias::Name` for an imported module's `pub struct` | a struct literal |
| Target | *(not writable as an annotation)* | a process ident (`fdm`, `cnc_mill`, …) |
| ProcessSettings | *(not writable as an annotation)* | a process settings literal `fdm { infill: 1.0 }` ([§11.2](#112-process-settings-fdm)) — assignable to `part.process`, NOT an obligation target |
| Material | `Material` | a material ident (`pla`, `petg`, `abs`, `aluminium_6061`, `mild_steel`), or `part.material` ([§11.3](#113-materials)) |
| StandardPart | `StandardPart` | `cap_screw` / `hex_nut` / `ball_bearing` |
| Fixture | `Fixture` | `fixture(region)` — a FEM support ([§9.2](#92-fem-load-cases-and-structural-obligations)) |
| ForceLoad | `ForceLoad` | `force(region, (Fx, Fy, Fz))` — a FEM load (§9.2) |
| LoadCase | `LoadCase` | `load_case(part, fixtures, forces [, mesh_size])` (§9.2) |
| JointModel | `JointModel` | `contact()` / `contact(friction)` / `tied()` — how an assembly load case's touching faces behave (§9.2) |
| Joint | `Joint` | `ball_joint(…)` / `hinge_joint(…)` — a retained-joint spec; fields `ball`/`socket` or `pin`/`barrel` (`Solid`) and `mover_top`/`receiver_bottom`/`receiver_width` (`Length`) (§9.3) |
| Spring, SpringGuide, SpringSite | `Spring`, `SpringGuide`, `SpringSite` | spring specification, optional rod/bore guide, and installed application ([§9.6](#96-springs)) |
| SpringStrip | `SpringStrip` | stock properties for formed disc and wave springs ([§9.6](#96-springs)) |
| StopSite | `StopSite` | unilateral contact created by `spring_stop` ([§9.6](#96-springs)) |
| Font | `Font` | a font file bound by `import_font` ([§3.8](#38-import_font)) |
| Dovetail | `Dovetail` | `dovetail_joint(…)` / `lap_dovetail(…)` — a dovetail spec; fields `tail`/`socket` (`Solid`), its sizes (`Length`) and `angle` (§9.3) |
| List | `[T]` | a list literal `[ … ]` |
| Tuple | `(T1, T2, …)` | a tuple literal `( … )`; multi-value return |
| Unit | *(shown as `()` in diagnostics)* | statement / void fn; `connect`/`bolt`/`bayonet`/`require`/`ensure`/`obligation` all return Unit (`provide` returns the interface it registers, §9.5) |

**Writable annotation names** (anywhere a `type` is required — `let`, params, struct fields,
return position): `Length`, `Angle`, `Count`, `Dimensionless`, `Area`, `Volume`, `Force`,
`Stress`, `Torque`, `Stiffness`, `RotationalStiffness`, `Mass`, `Time`, `Density`, `Text`, `Bool`, `Solid`, `Part`, `Axis`,
`Profile`, `Path`, `FitClass`, `StandardPart`, `Material`, `Fixture`, `ForceLoad`, `LoadCase`,
`Spring`, `SpringGuide`, `SpringSite`, `StopSite`, `JointModel`, `Dovetail`, `Font`, any declared struct name, plus
`[T]` and `(T, U, …)` built from those. (A `struct` may not take a builtin type's name —
`struct Force { … }` is `E0120`, and so is a struct named like a process, `struct sla { … }`.) An anonymous derived dimension such as inverse length has no annotation. **`Face`, `FaceSet`, `EdgeSet`, and `Target` are NOT writable as
annotations** — they only arise from expressions (a `.face_*`/`.edge_*` access or a builtin).
`Profile` and `Path` *are* writable (like `Solid`), so a helper may declare
`fn cross_section() -> Profile` or `fn bend() -> Path`.

Tuple types require **≥ 2** elements; `(T)` is not a tuple type. List elements may nest:
`[[Count]]`. There are no generics, function types, optional/nullable types, or map types.

### 2.2 Assignability (`Type::assignable_to`)

A value of type `S` is usable where `E` is expected iff one of:

1. `S == E` (identical), or
2. both are scalar and both are **scalar-like** — i.e. `Count` ⇄ `Dimensionless` are mutually
   interchangeable (a bare count and a bare ratio are both unit-less), or
3. **`Solid → Part`** (auto-cast), or
4. **`StandardPart → Part`** (auto-cast), or
5. **lists are covariant**: `[S] → [E]` iff `S → E` (so `[Solid] → [Part]`,
   `[Count] → [Dimensionless]`), or
6. **tuples are pointwise**: `(S1,…,Sn) → (E1,…,En)` iff same arity and each `Si → Ei`.

Consequences:

- `Length` and `Angle` are **not** interchangeable. Assigning one to the other is an error.
  Likewise every dimensioned scalar must match exactly: an `Area` is not a `Length`, a
  `Stress` is not a `Force`.
- `Part` does **not** cast back to `Solid`. So `assembly(...)` (a `Part`) cannot be returned
  from a `-> Solid` function — this is what distinguishes `assembly` (composes a Part) from
  `union` (compounds separable Solids into a Solid).
- A list is not assignable to its element type; a tuple is not assignable to a non-tuple.

### 2.3 Dimensioned arithmetic (`units.rs`)

A dimension is an **exponent vector** over four base dimensions — mass, length, time, angle —
so products and quotients of dimensions are computed: `mm * mm` is an `Area`,
`50N / (10mm * 10mm)` **is** `0.5MPa`, `20N * 10mm` is a `Torque`. `Angle` is a base dimension
of its own (radians never silently drop out), so `Length + Angle` is still an error.

**Canonical units.** Every value is stored in the consistent mm–t–s system: Length = mm,
Mass = tonne (t), Time = s, Angle = rad (`deg` converts ×π/180). Hence Force = N
(1 t·mm/s² = 1 N), Stress = MPa (= N/mm²), Torque = N·mm, Stiffness = N/mm, Density = t/mm³.
Count/Dimensionless = the raw number. `kN` and `GPa` literals are converted (×1000) on read.

`Count` (a bare multiplier) preserves the other operand's dimension under `*` and `/`;
`Dimensionless` is the result of a dimension cancelling against itself. They form one additive
group and are mutually assignable (§2.2).

**Add / Sub (`+`, `-`)** — both operands must share a dimension (Count and Dimensionless count
as one group, collapsing to `Count`):

- `Length + Length → Length`; `Force + Force → Force`; `1kN - 250N → Force` (750 N);
  `Count + Dimensionless → Count`.
- `Length + Angle`, `Force + Length`, `Stress - Force`, `Area + Length`, `Force + Count` →
  **error** (`E0100`, "incompatible dimensions").

**Mul (`*`)** — a scalar-like operand preserves the other's dimension; two dimensioned
operands **add** exponents:

- `Length * Count → Length`; `Count * Angle → Angle`; `Count * Count → Count`.
- `Length * Length → Area`; `Area * Length → Volume`; `Force * Length → Torque`;
  `Stress * Area → Force`; `Length * Angle → mm·rad` (derived, no type name).

**Div (`/`)** — dividing by a scalar-like preserves the dimension; otherwise exponents
**subtract**:

- `X / Count → X` (e.g. `Length / Count → Length`); `Count / Count → Count`.
- `Length / Length → Dimensionless`; `Stress / Stress → Dimensionless` (a safety factor).
- `Force / Area → Stress`; `Force / Length → Stiffness`; `Area / Length → Length`;
  `Torque / Angle → N·mm/rad`; `Count / Length → 1/mm`.

The only `*` / `/` dimension error left is an exponent beyond ±64 (a pathological
`mm * mm * …` chain): `E0100` "dimension out of range".

**Comparisons (`>= > <= < ==`)** — operands must share an additive group (the `+` rule); the
result is always `Bool`. `==` is a tolerance band: relative `1e-6 · max(|a|, |b|)` with a
`1e-6` absolute floor for dimensioned values, but an absolute `1e-6` band only for a `Count`
(so distinct whole counts never compare equal: `1000000 == 1000001` is false).
`50N / (10mm * 10mm) == 0.5MPa` holds; `30MPa == 30N` is a dimension
error.

**Unary `-`** negates a scalar of any dimension (preserving it); negating a non-scalar is an
error. There is no unary `+`.

**How dimensions are named in diagnostics.** A dimension in the type table (§2.1) is shown by
its type name (`Length`, `Area`, `Force`, `Stress`, `Stiffness`, …). Any other dimension is
shown as its canonical unit, built from `N`, `t`, `mm`, `s`, `rad` (a force factor `N` is
pulled out first): products joined by `·`, exponents as superscripts, one `/` with the
denominator parenthesised when it has several factors — `N·mm/rad`, `1/mm`, `mm·rad`,
`mm/s²`, `1/(mm·rad)`, `N²`, `mm⁴`. E.g. `let l: Length = 20N * 1mm / 1rad;` →
`` expected `Length`, found `N·mm/rad` ``.

At eval time, division by zero and overflow to a non-finite value are hard errors
(`E0305` / `E0301`), never silent `inf`/`NaN`.

---

## 3. Items

### 3.1 `import`

```ebnf
import := 'import' Str ';'
```

```datum
import "gears/drivetrain";   // alias = drivetrain  → use as  drivetrain::gear_pair(...)
import "lib/parts.datum";    // alias = parts       (trailing .datum stripped)
```

The **alias** is the path's last `/`-segment with a trailing `.datum` stripped. Qualify
imported `pub` names with `::`. `import` binds nothing exportable (always private).

**Sandbox.** Imports are project-relative. A resolved path that leaves the project root — an
absolute path, a `../..` that climbs out, or a symlink pointing outside — is rejected with
`E0389`. Symlinks are followed behind a missing folder too (`gone/../link.step`). Import cycles are
`E0387`; an ambiguous alias is `E0388`.

**Modules are directories.** All `.datum` files in one directory share a scope (sibling files
see each other's top-level items with no import — the Go package model). The **entry module**
is the one containing `fn main`. The CLI accepts a single `.datum` file or a directory.
A local binding (`let`, a parameter, a loop or comprehension variable) shadows a top-level item
of the same name inside its block — identically whether the module is the entry or imported; a
call `ring(2mm)` always names the function.

**A single file is a module too.** `import "common.datum";` loads just that file (alias
`common`) — the way **several single-file deliverables share helpers**: in a folder of scripts
that each declare `fn main` (so each is compiled alone), every script imports the shared helper
file and calls its `pub` items as `common::plate(...)`. A private item is `E0385`. An imported
path that does not exist or cannot be read is **one** `E0381` at the `import` (carrying the I/O
reason); an imported file that is not a `.datum` source is `E0381` too (it is never read — a
STEP/STL asset belongs in `import_geometry`, §3.5).

**A deliverable file is importable.** Only the ENTRY file's `fn main` counts. An imported
file (or directory) may declare its own `fn main` — it is **inert** there: its `process` /
`emit` neither run nor error, it adds no deliverable, and `alias::main` names nothing. So one
file can be both a buildable part (`datum build bracket.datum`) and a library an assembly
reuses:

```datum
// bracket.datum — buildable on its own
fn main() { process fdm; emit bracket(); }
pub fn bracket(w: Length = 40.0mm) -> Solid { return box(w, 20.0mm, 3.0mm); }

// rig.datum — reuses it; only THIS main's emit is a deliverable
import "bracket.datum";
fn main() { process fdm; emit bracket::bracket(w: 60.0mm); }
```

### 3.2 `struct`

```ebnf
struct       := 'pub'? 'struct' Ident '{' struct_fields '}'
struct_fields:= ( struct_field ( ',' struct_field )* ','? )?
struct_field := Ident ':' type
```

```datum
struct Bore     { d: Length, fit: FitClass }
struct GearMesh { module: Length, pa: Angle, teeth: Count }
struct Empty    {}
```

Fields are comma-separated with an optional trailing comma; the list may be empty. A struct is
the **only** user-defined type form. Structs are used both as plain records and as **interface
signatures** passed to `provide(face, Signature { … })`.

**Records.** A struct value's fields are READ with `s.field` — typed as declared
(`seat.d` is a `Length` of `struct Seat { d: Length }`; any field type works, `Solid` and lists
included); a field the struct does not declare is `E0121`. So shared configuration travels as a
record instead of one `pub fn` per value:

```datum
pub struct Seat { d: Length, depth: Length, n: Count }
pub fn seat(k: Count) -> Seat { return Seat { d: 14mm, depth: 6mm + k * 1mm, n: k }; }
fn ring(s: Seat) -> Solid { return cylinder(s.d + 4mm, s.depth, datum_z()); }
```

**Across modules.** A `pub struct` is named `alias::Name` outside its module — in every type
position (`fn f(s: lib::Seat)`, `let s: lib::Seat = …`, `[lib::Seat]`, a field
`struct Holder { s: lib::Seat }`, a return type) and in struct literals
(`lib::Seat { d: 14mm, depth: 6mm, n: 2 }`). A private struct is `E0385`, a name the module
does not declare (or that is not a struct) `E0386`, an alias never imported `E0384`. A
struct may be named before it is declared (items are order-free).

### 3.3 `fn`

```ebnf
fn       := 'pub'? 'fn' Ident '(' fn_params ')' ( '->' type )? block
fn_params:= ( fn_param ( ',' fn_param )* ','? )?
fn_param := Ident ':' type ( '=' expr )?
```

```datum
pub fn gear(module: Length, teeth: Count, pa: Angle = 20deg, bore: Length) -> Solid {
    require(teeth >= 8);
    let axis: Axis = datum_z();
    return bore_hole(cylinder(module * teeth, 6.0mm, axis), bore, axis);
}
```

- A parameter may have a **default** (`= expr`); it may then be omitted at the call site. The
  default must be assignable to the parameter's type.
- A default **may reference any parameter declared _before_ it** in the same signature. Defaults
  evaluate at call-bind time, left-to-right, in the fueled evaluator; an explicit call argument
  **overrides** the default, and a later default sees the **final** value (passed or defaulted) of an
  earlier parameter. A **forward or self reference** is rejected as an unknown name (`E0100`). This is
  how one driver ripples through dependent dimensions:
  ```datum
  fn channel(bp_width: Length = 25.1mm,
             clear:    Length = 0.4mm,
             cav_w:    Length = bp_width + clear,   // ≈ 25.5 — follows bp_width + clear
             wall:     Length = 2.75mm,
             rib_w:    Length = cav_w + 2 * wall) -> Solid {   // ≈ 31.0 — follows cav_w
      // channel(bp_width: 26mm) => cav_w = 26.4, rib_w = 31.9, all recomputed.
      ...
  }
  ```
- **There is no "defaults last" rule** — because calls accept named arguments, a defaulted
  parameter may precede a required one (as `pa` precedes `bore` above).
- The return type is optional; absence means **unit**. It is a single named/list type **or** a
  tuple type.
- A non-unit function **must contain a `return`** (bodies are flat). Unit functions need none.
- `pub` exports the function to importing modules; the default is private (module-local).

### 3.4 Visibility and the entry point

`pub fn` / `pub struct` are exported. `fn main` is the entry point (detected by name). `main`
takes no parameters, returns unit, and is the **only** function that may contain `process` /
`emit` statements. Only the entry module's `main` runs; an imported module's `main` is inert
(§3.1).

### 3.5 `import_geometry` (Pillar 5)

```ebnf
import_geometry := 'import_geometry' Ident Str ( 'as' Ident )? ';'
```

```datum
import_geometry connector_x "vendor/connector_x.step";        // a bought part, project-relative
import_geometry bracket     "assets/bracket.stl" as bracket_ref;  // explicit alias optional
```

Bring an **externally-supplied B-rep** (STEP or STL) in as a **fixed, already-manufactured
reference solid** — a bought connector, a customer casting, a motor — that you design *around*
but cannot edit. The binding (`connector_x`, or the `as` alias) is a **module-scoped, immutable
`Solid`**. It reuses the same `Str` token and the same project-root **sandbox as `import`** (an
absolute path, a `../..` climb, or a symlink pointing outside the root is `E0389`); the extension
must be `.step`/`.stp`/`.stl` (else `E0447`).

**The imported solid is an immutable but full first-class `Solid`:**

- **Measurable** — the compiler measures it like any solid: it is a valid operand of the
  obligation metrics (`clearance`/`interference`, §8.2) and of the DFM / discharge machinery, and
  its mate Ø is measured by `pocket_to_fit` (§8.1). An STL (triangle faces, no solid) is
  measured as the solid its mesh bounds; a mesh that bounds none (open, non-manifold, running through
  itself, or with a closed surface inside another, such as a cavity) makes `interference` / `clearance`
  wherever it meets another body INDETERMINATE (exit `3`), never a pass. One that runs through itself
  has no volume either: some places are in it twice, or in it the wrong way round. What a body made of
  triangles (an STL, or a STEP of triangles only) shares with another is measured twice, by the kernel's
  boolean and on the faces alone. Where the two differ by more than they may be off, both `interference` and `clearance` are
  INDETERMINATE with the two numbers, and a `cut`, `fuse` or `intersect` with that body is `E0417`.
- **Boolean-able** — `union`/`bore_hole`/`cut` accept it as an operand; the foreign B-rep stays
  untouched and the *result* of the boolean is your own editable solid. An STL is a surface without a
  solid: a `cut` or `intersect` that meets it leaves the surface open, which is `E0417`. Bring a
  part you want to cut as STEP.
- **Triangles only** — a STEP may hold a tessellated body, triangles without surfaces. Each of them is
  read as a plane face, and the body is a solid like any other: it is moved, cut, measured, checked and
  assembled, and written as a STEP with plane faces. What was round is as round as its triangles, and
  has no cylinder to mate to. Where the file calls it a surface, it is one, as an STL is. Where it calls it
  a solid and the triangles make none, it is an open surface: they do not close, a surface runs through
  itself (a top drawn in below the bottom) or through another (a hollow that crosses the wall), or a part of
  it has no thickness (a sheet with a front and a back, a hollow that touches the wall). Such a body has
  no volume, and what it shares with another cannot be measured, but how far it is from one beside it
  can. By its name (`"file.stp#name"`) or as a member of an `import_assembly` such a solid is an error, as
  solids are asked for there.
- **Connectable** — it carries connectors and is placed by `connect`/`bolt` — by the connector
  graph, never x/y/z.
- **Reference-against-able** — its mating feature can be named (`.mate_*`, §8.3) so a pocket and
  insertion bevel can be derived against it (`pocket_to_fit`/`insertion_bevel`, §8.1) — see
  `examples/packaging_tray.datum` for the full verified-fit flow.
- **NOT in-place editable** — it has no construction history, so a `shell` or a *selective*
  `fillet_edges`/`chamfer_edges` naming a construction tag it never built is `E0449`. (Rounding
  its *whole* body via `.edge_all`, and all booleans, are fine.)

**No I/O at `check` time.** The evaluator never reads the file: it records the
(sandbox-validated) path on a leaf IR node and stops. The asset is read **only at lower time**
(`build`/`verify`) — the same phase that runs OCCT — gated on the reader's done-flag; a
missing/unreadable file is `E0445`, a malformed file / no solid is `E0446`. The file bytes are
pinned by a deterministic content hash each build (un-hashable ⇒ `E0457`), so *same source +
same bytes ⇒ same geometry*.

**One product of a STEP file: `"file.stp#name"`.** A `#` in the path selects a single PRODUCT or
sub-assembly of a STEP file by its name — the instance name or the product name as a CAD browser
shows it, matched exactly — and imports everything under it at its place in the file:

```datum
// the playing field of a customer's reference assembly, without the formwork it also holds
import_geometry feld "vendor/verschalungsreferenz.stp#spielfeld_asm v8";
```

The sandbox rule (`E0389`) applies to the file part; the first match in the file's assembly order
wins. A file with no product of that name is `E0498` (at build time, like `E0445`); a selector on an
STL asset or on `import_assembly` is `E0447`.

Which `#` is the selector is decided by what EXISTS on disk, never by extension, so a `#` in a
directory (`proj#2/`) or file name (`bracket#2.step`) stays part of the path: the whole written
path naming an existing file has no selector; otherwise the LAST `#` whose prefix names an
existing file splits it (`"a#b.step#gross"` with `a#b.step` present; `"asm.step#bracket.stp"`
selects product `bracket.stp` of `asm.step`); when nothing exists the FIRST `#` splits it, and the
`E0447` / `E0445` that follows names the selector.

### 3.6 `import_assembly` (assembly-motion inference M0)

```ebnf
import_assembly := 'import_assembly' Ident Str ';'
```

```datum
import_assembly bayonet "vendor/bayonet_assembly.step";   // a MULTI-BODY STEP, project-relative
```

The **multi-body sibling of `import_geometry`.** Where `import_geometry` brings a STEP/STL in as
**one** immutable `Solid`, `import_assembly` brings a **STEP that contains several solids** in as
a single immutable, module-scoped **`Part`** — its distinct members separated (never fused). It
reuses the same `Str` token and the same project-root **sandbox** (`E0389`) as `import` /
`import_geometry`. There is **no `as` alias** — the bound `Ident` is the only name. Because it is
a `Part` (many bodies), it **never casts back to a single `Solid`**.

- **No I/O at `check` time, and the member COUNT is unknown there.** The evaluator does no I/O, so
  it only records the sandbox-validated path on one opaque `ImportedAssembly` leaf; the STEP is
  opened **only at lower time** (`build`/`verify`/`robot-plan`), where its `TopAbs_SOLID`s are
  **exploded into N distinct members and grouped into a non-fused compound** — a boolean `union`
  would weld the parts and destroy the inter-part clearance gap the inference depends on.
- **Members are canonically ordered** — sorted by **centroid, then volume** as the tie-break — so
  the same file yields the same member order across OCCT versions and re-exports (never the
  kernel's raw explorer order). Two members whose centroid *and* volume coincide within tolerance
  are **symmetric twins** the sort cannot deterministically distinguish, so it refuses rather than
  guess (`E0466`).
- **Every solid of the file is a member.** One that is none, because its triangles do not make a solid
  (§3.5), is `E0448`, and the message names its product.
- **A surface is no member.** Files of other programs often hold surfaces left over from the
  construction. Such a surface beside the solids is left out, and no check sees it as an obstacle: the
  warning `W0448` names its product. `build -o`, `export`, `draw`, `inspect`, `lookup`, `assembly`,
  `robot-plan`, `verify` when it has something to measure, and the viewer show it. `optimize` and the
  pictures of `configure` leave the surface out without saying so, and `check` reads no file.
- **STEP-only in practice.** An STL mesh (no separable analytic solids) or a STEP with no solid is
  `E0448`; a missing/unreadable asset is `E0445`, a malformed read `E0446`, an un-hashable asset
  `E0457`, a build-time path escape `E0458`.

The point of a multi-body import is **assembly-motion inference**: `datum robot-plan … --infer`
(§14) recovers the insertion — and any lock twist — directly from the mounted geometry, with **no
declared connector**.

### 3.7 `context` — a module context parameter

```ebnf
context := 'context' Ident ':' type '=' expr ';'
```

A context is the module's shared configuration, declared ONCE, typed, with a default:

```datum
// lib/params.datum
pub struct Cfg { tb: Length, ty: Length, ll: Length }
pub fn cfg(tb: Length = 3mm, ty: Length = 3mm, ll: Length = 14mm) -> Cfg {
    return Cfg { tb: tb, ty: ty, ll: ll };
}
context c: Cfg = cfg();

// lib/parts.datum — same module: reads `c` without declaring it
pub fn board(len: Length) -> Solid { return box(16mm, len, c.tb); }
pub fn maschine(hub: Length) -> Part { … board(40mm) … }   // `c` passed on to `board`

// main.datum — OUTSIDE the module: set it by name where the module is entered
import "lib";
fn main() {
    process fdm;
    emit lib::maschine(0mm);                              // c = the default `cfg()`
    // emit lib::maschine(0mm, c: lib::cfg(tb: 4mm));     // c = cfg() with tb = 4 mm
}
```

The rules (each violation is a localized error, `docs/ERRORS.md` E0122–E0128):

1. **Read anywhere in the module.** Every function of the declaring module (all its files) reads
   `c` like a parameter — `c.tb`, `c` — including in its parameters' defaults
   (`fn board(t: Length = c.tb)`). A module that does not declare it never sees it (`E0100`
   `unknown name`).
2. **Passed down automatically** to every call into a function of a module that declares the same
   context — the same NAME and TYPE (`E0125` for the same name with another type) — the declaring
   module's own functions and those of imported modules alike.
3. **Never set inside the module.** `f(…, c: …)` from a function of a module that declares `c` is
   `E0123`. A one-off variant is an ordinary parameter of that function. No parameter, `let`, loop
   or comprehension variable, and no top-level item of the module may be named `c` (`E0122`).
4. **Set only where the module is entered from outside** — from `fn main`, from a function of a
   module that does not declare it, or from the `<part>_configured` wrapper `datum configure`
   generates (its file opens with `// GENERATED by \`datum configure\``) — by NAMED argument at
   that call: `lib::maschine(0mm, c: v)`.
   Omitted there, it is the declared default. A positional argument never sets it; setting it at a
   function that does not read it is `E0124`. `fn main` itself cannot read it (`E0127`).
5. **The default** is evaluated in the declaring module with no locals in scope, each time the
   module is entered without the context being set; it must have the declared type (`E0128`) and
   must not read a context of its own module (`E0126`).

Because `cfg` takes its values as DEFAULT ARGUMENTS, overriding only what differs needs no extra
syntax: `c: lib::cfg(tb: 4mm)`. That makes robustness checks a loop in a test file's `fn main`:

```datum
for tb in [2.5mm, 3mm, 4mm] {
    let m = lib::maschine(0mm, c: lib::cfg(tb: tb));
    …
}
```

**Who gets it.** Only the functions that read the context — directly, or through a call into a
function that reads it — receive it (inferred over the call graph, which is exact: there are no
function values). A function that reads no context keeps exactly the signature it was written
with. Every call from outside into a function that reads a context is reported by the note `N0002`
(`datum check` prints it): which context, which of its fields the function reads (through its
calls), and whether the call sets it or uses the default — the hidden dependency shown where the
module is entered.

**Lowering.** A context is sugar over ordinary parameters (the same IR): each reading function
gets a leading parameter `c: Cfg` whose default is the context's default, and each call between
functions of modules declaring it passes `c: c`. So `datum configure`, `--set` and the parametric
export (`datum export --target fusion`) see the context as an argument of the exported function —
see [§14](#14-cli-and-exit-codes) and `docs/targets/MODEL.md`.

**As parameters (configure / export).** A struct-typed context — or an ordinary struct argument —
whose default is a CONSTRUCTOR call (`cfg()`, `cfg(n: 4)`: a user function whose parameters are
all numbers of a named dimension or texts, called with constant arguments, in the function's own
module or the entry module, `pub` when imported) flattens into one parameter per number parameter of
the constructor (a `Text` keeps its value, [§6.4](#64-texts-text)), named `<context>.<parameter>` — `c.tb`, `c.ll`. A field whose value is a constant (an argument of
the default call, else the constructor's constant default) is FREE; one the constructor computes
from its earlier parameters (`half: Length = tb / 2.0`) is DERIVED and follows them. So `--set
c.tb=4mm` means `c: lib::cfg(tb: 4mm, …the default call's arguments…)`, the configure wrapper
writes exactly that call (a pinned field's value, else the default call's own argument), a call the
emitted `fn main` passes REPLACES the default call (a field it leaves out is the constructor's own
default, as in the ordinary build), and the Fusion export names the user parameter `c_tb`. What
cannot flatten is a usage error: `E0474` (the default is no constructor call, the call passes a
non-constant, the constructor lives in another module or is private, or the exported call passes
the context something other than a constructor call), `E0491` (a constructor parameter that is
neither a number of a named dimension nor a `Text`).

### 3.8 `import_font`

```ebnf
import_font := 'import_font' Ident Str ';'
```

```datum
import_font brand "fonts/Brand.ttf";     // a TrueType or OpenType font file
```

Bind a **font file of the project** as a module-scoped **`Font`**, for texts in its letters:
`text_profile("M6", 5mm, font: brand)`. The path is relative to the folder of the module that has the
`import_font`, and passes the same project-root sandbox (`E0389`) as `import`. datum never takes a font
of the system, and never another font for a letter this one lacks.

- **`.ttf` and `.otf`, up to 16 MiB each and 64 MiB together** for all fonts of a design. The
  outlines are the font's own Bézier curves, exact and without hinting; pieces that overlap are one
  letter. A variable font is used at its default. The text gets the font's kerning, ligatures and marks.
- **The file is read when the design is loaded**, like the sources, at `check` too. `E0544` says why
  a file cannot be used: it is missing, too large, cut off, no TrueType or OpenType font, a web font
  (`.woff`), a collection of fonts (`.ttc`), or it has no outlines (bitmap and colour fonts).
- **The height of a text is the height of the font's `H`.** A font without an `H` (an Arabic one) is
  scaled by the capital height it states. The distance between lines is the font's own, scaled with the
  letters.
- **A text runs one way.** Hebrew and Arabic letters stand from right to left, with their signs and
  brackets. datum does not mix the ways: a stretch between tabs and line breaks that also has other
  letters or digits is `E0540`. Make a text of its own for each and place them beside each other.
- A `Font` can be passed, returned and held in lists and structs like any opaque value (annotation
  `Font`). The binding is private to its module; two modules may use the same name.

---

## 4. Calls and arguments

```ebnf
call := callee '(' args ')'
args := ( arg ( ',' arg )* ','? )?
arg  := '..' expr            ; spread (only here)
      | Ident ':' expr       ; named argument
      | expr                 ; positional argument
```

- The **callee** is normally a bare identifier (`cylinder(...)`, `require(...)`) or a path
  (`drivetrain::gear(...)`).
- **User functions** accept positional and/or named arguments; defaults fill omitted ones.
  Named args may be reordered. **A positional argument may not follow a named one.**
  ```datum
  gear(2.0mm, 17)                       // positional
  gear(module: 2.0mm, teeth: 17)        // named, reorderable
  gear(2.0mm, teeth: 17, bore: 8.0mm)   // mixed (positional first)
  ```
- **Builtins and contract forms take positional arguments only**; a named argument to a builtin
  is an error. `text_profile` and `text_width` are the exception: their options go by name only
  ([§8.5](#85-text-on-parts)).
- A **spread** `..xs` is legal only here, only into a variadic builtin (`union`, `fuse`, `assembly`, `label`);
  see [§6.3](#63-the--spread).

---

## 5. Expressions

Precedence, lowest binding to tightest:

```ebnf
expr       := comparison
comparison := sum  ( ( '>=' | '>' | '<=' | '<' | '==' ) sum )*
sum        := product ( ( '+' | '-' ) product )*
product    := unary  ( ( '*' | '/' ) unary )*
unary      := '-'* postfix
postfix    := atom ( '.' field | '(' args ')' | '[' expr ']' )*
atom       := number | int | Str | list_lit | list_comp | paren_or_tuple | path | struct_lit | ident
```

So `module*(z1+z2)/2` parses as `((module*(z1+z2))/2)`. Comparisons fold left but chaining
(`a < b < c`) is meaningless and rejected by typeck. Unary `-` is the only prefix operator
(multiple allowed: `--x`). Postfix `.field`, `(args)`, `[index]` bind tightest and chain
left-to-right: `xs[i].field`, `f(xs)[0]`, `m[i][j]`, `body.inner`.

### 5.1 Atoms

| Form | Example | Notes |
|---|---|---|
| number | `2.0mm`, `20deg`, `3.14` | unit ∈ {``, `mm`, `deg`, `rad`} |
| int | `17` | a `Count` literal |
| text | `"M6"`, `"2\""` | a `Text` literal, see §1.5 and §6.4 |
| ident | `bore`, `H7`, `fdm`, `petg` | variable / fn / fit class / process ident / material ident |
| path | `drivetrain::gear` | qualified import reference (`lib::Seat { … }` is a struct literal, §5.2) |
| struct literal | `Bore { d: 8.0mm, fit: H7 }` | see §5.2 |
| list literal | `[a, b, c]`, `[]` | see §6.1 |
| list comprehension | `[i * 2.0mm for i in 0..n]`, `[d + 1mm for d in ds]` | see §6.1 |
| paren / tuple | `(a)` grouping, `(a, b)` tuple | see §5.3 |

### 5.2 Struct literals

```ebnf
struct_lit := ( Ident '::' )? Ident '{' ( field_init ( ',' field_init )* ','? )? '}'
field_init := Ident ':' expr
```

```datum
Bore { d: bore, fit: H7 }
GearMesh { module: module, pa: pa, teeth: teeth }
lib::Seat { d: 14mm, depth: 6mm, n: 2 }     // a `pub struct` of the imported module `lib`
```

Every declared field must be set exactly once with an assignable value; extra or mistyped fields
are errors (all `E0100`). **Struct literals are suppressed at the top level of an `if`-condition
or `for`-iterable** (so the trailing `{` opens the control-flow body); parenthesize to use one
there: `if (Foo { x: 1 }).flag { … }`.

### 5.3 Parentheses and tuples

```ebnf
paren_or_tuple := '(' ( expr ( ',' expr )* ','? )? ')'
```

- `(a)` → **grouping**, collapses to `a` (never a 1-tuple).
- `(a, b)` and longer → a **tuple literal** (`Expr::Tuple`), arity ≥ 2.
- `()` → parses to an empty tuple but is **rejected by typeck (`E0114`)**. Never generate it.

A tuple element must be a value; a `Unit`-typed element (e.g. `require(...)`) is rejected
(`E0114`).

### 5.4 Field access

```datum
body.inner        // a named Face on a Solid/Part
body.axis         // ditto
b.face_top        // a FaceSet — the tagged set of a solid's faces (Pillar 2)
b.edge_vertical   // an EdgeSet — the tagged set of a solid's edges (Pillar 2)
part.process      // the per-part process field (also assignable)
part.material     // the part's material (a Material; also assignable)
fdm.running_clearance   // a resolved process setting (Length) — §11.2
petg.youngs_modulus     // a material property (Stress) — §11.3
screw.nominal     // a named nominal dimension (Length) on a StandardPart
seat.d            // a struct value's field, typed as declared (§3.2)
```

Field access on a `Solid`/`Part`/`Face` yields a `Face` (an opaque construction-history name —
any name is accepted, resolved pre-kernel). Field access on a `StandardPart` yields a `Length`
(a named nominal dimension; the name is validated at eval against the norm tables). Field
access on a **struct** value yields that field's declared type (unknown field → `E0121`);
reading a bound struct copies it, its lists charged cell by cell like any list copy. `.process`
is the soft-keyword field used for the per-part process; `.material` on a `Solid`/`Part` is
the part's material (reading it before any `part.material = …;` is `E0709`). Field access on a
**process** (`fdm.infill`, `(fdm { infill: 1.0 }).infill`) reads a resolved setting
([§11.2](#112-process-settings-fdm); unknown → `E0700`), and on a **material**
(`petg.youngs_modulus`) a typed property ([§11.3](#113-materials); unknown → `E0706`).

**The `.face_<tag>` / `.edge_<tag>` sub-shape selectors (Pillar 2).** A field whose name begins
with `face_` yields a **`FaceSet`**, and one beginning with `edge_` yields an **`EdgeSet`** — a
deterministic *set* of the solid's kernel faces/edges named by a **construction tag** (never a
kernel index). Any tag *parses* (like `inner`); an unknown tag for that solid is a localized
**`E0434`** at lowering, never a silent empty set. The tag → concrete-sub-shape resolution is a
**canonical, ε-tie-broken geometric rule owned by `datum-core`** (sort candidates by
`(centroid.z, centroid.y, centroid.x, area)` for faces / `(midpoint.z, midpoint.y, midpoint.x,
length)` for edges, rounded to a fixed ε — *never* kernel/`TopExp` iteration order), so the same
source names the same sub-shapes across OCCT versions. A `FaceSet` feeds `shell(...)`; an
`EdgeSet` feeds `fillet_edges(...)` / `chamfer_edges(...)`. See §8.3 for the tag catalog. These
selectors are specified on **primitive / single-builder solids**; a reference into a
post-boolean solid (after `union`/`bore_hole`) is a clean `E0434` (boolean tag propagation is
deferred — a documented limitation, never a wrong pick).

---

## 6. Collections, tuples, and spread

### 6.1 Lists `[T]`

```ebnf
list_lit := '[' ( expr ( ',' expr )* ','? )? ']'
```

A list is **homogeneous**: all elements must **join** to one element type (using assignability,
so `[Solid, Part]` joins to `[Part]`). Rules:

- An **empty literal `[]` is rejected** (`E0114`) — it has no element type to infer. (A typed
  empty list is not expressible in v2; produce at least one element, or build the list from a
  function whose return type is `[T]`.)
- Elements that don't join (e.g. `[2.0mm, 20deg]`) → `E0114`.
- A `Unit` element (e.g. `[require(...)]`) → `E0114`.

```datum
let lengths: [Length] = [2.0mm, 3.0mm, 4.0mm];
let parts:   [Part]   = [a, b];          // a: Solid, b: Part  → joins to [Part]
```

**Indexing** `base[i]` requires `base : [T]` (→ `T`) and `i : Count`:

- index not `Count` → `E0116`; indexing a tuple → `E0117` (destructure instead); indexing a
  non-list → `E0118`. At eval, an out-of-bounds index is a bounds-checked error (`E0396`–`E0398`
  band); there is no silent wraparound.

**`len(list)`** takes exactly one positional list argument and returns `Count`. `len` is a
builtin and wins over any user `fn len`. Wrong arity or a non-list argument → `E0118`.

```datum
let n: Count = len(lengths);
let first: Length = lengths[0];
```

**`concat(xs, ys, …)`** joins two or more lists, in argument order, into one list whose element
type is the join of theirs (`concat([Solid], [Part])` is `[Part]`). Fewer than two arguments, a
named argument or a non-list → `E0118`; element types that do not join → `E0114`. Like a
comprehension it is **bounded**: every element spends fuel, and the result may hold at most
**100000** elements (`E0497`, checked before anything is copied). It is how point lists are
joined — e.g. a straight run followed by an arc for a `point_path`:

```datum
let run = [(i * 10mm, 0mm, 0mm) for i in 0..5];
let arc = [(40mm + 20mm * sin(i * 18deg), 20mm - 20mm * cos(i * 18deg), 0mm) for i in 1..11];
let track = concat(run, arc);                            // 15 points
```

**List comprehensions** build a list from a range or another list — the expression twin of
`for`:

```ebnf
list_comp := '[' expr 'for' Ident 'in' expr ( '..' expr )? ']'
```

- `[elem for i in lo..hi]` evaluates `elem` once per integer `i` of the half-open range
  (`lo` inclusive, `hi` exclusive), in order; `[elem for x in xs]` once per element of the list
  `xs`, in order. The result is `[T]` where `T` is `elem`'s type. The variable is visible in
  `elem` only (it does not leak).
- The iterable follows the `for` rules: range bounds must be whole `Count`s (`E0111`; at eval a
  negative / non-whole / > 2^53 bound is `E0394`), a non-list non-range is `E0112`. A `()`
  element (`[require(...) for …]`) is `E0114`. Exactly one element expression (`[a, b for …]` is
  `E0002`).
- **Bounded:** every element spends evaluation fuel (nested comprehensions that outrun the budget
  are `E0300`, never a hang), and one comprehension may produce at most **100000** elements —
  checked before any element is built (`E0497`). An empty range gives an empty list.
- **Copies cost fuel:** lists are values, so reading a list binding (`let ys = xs;`, passing `xs`
  to a function, `[xs for x in xs]`) copies it and spends one step per element copied (at every
  nesting level). `xs[i]`, `xs[i][j]` and `len(xs)` on a list binding read it IN PLACE — only the
  selected element is copied — so indexing in a loop stays linear. A program that copies big lists
  over and over runs out of fuel (`E0300`) instead of memory.
- It is the way to build point lists and per-point directions: `[(r * cos(i * 360deg / n),
  r * sin(i * 360deg / n), 0mm) for i in 0..n]` (a circle of `n` points for a
  `closed_point_path`, §8.1). Comprehensions nest: `[[i + j for i in 0..3] for j in 0..2]`.

```datum
let ds: [Length] = [i * 2.0mm for i in 1..4];        // [2mm, 4mm, 6mm]
let grown = [d + 0.4mm for d in ds];                 // [2.4mm, 4.4mm, 6.4mm]
```

### 6.2 Tuples and multi-value return

A tuple literal `(a, b, …)` (arity ≥ 2) has type `(T1, T2, …)`. Tuples are the multi-value
return mechanism. **Tuples cannot be indexed — destructure them.**

```datum
fn two_solids() -> (Solid, Solid) {
    let axis: Axis = datum_z();
    return (cylinder(4.0mm, 1.0mm, axis), cylinder(6.0mm, 1.0mm, axis));
}

fn use_it() {
    let (a, b) = two_solids();                  // destructuring
    let (c, d): (Solid, Solid) = two_solids();  // with optional tuple-type annotation
}
```

Destructuring rules (`let (a, b, …) = e;`):

- The pattern needs **≥ 2 names**. `let (a) = e;` is a targeted parse error `E0002`
  ("tuple destructuring needs at least two names; write `let a = ...` for one binding").
- `e` must be a tuple whose arity matches the pattern, else `E0113` (arity mismatch, or
  destructuring a non-tuple).
- An optional annotation `: (T, U, …)` must be a tuple type, else `E0113`.

### 6.3 The `..` spread

```ebnf
spread := '..' expr        ; ONLY inside a call's argument list
```

`..xs` flattens a list's elements into a **variadic** builtin's argument vector, in order. The
variadic builtins are `union` and `fuse` (over `Solid`), `assembly` (over `Part`) and `label`
(§6.4).

```datum
return union(..solids);      // solids : [Solid]
return assembly(..parts);    // parts  : [Part]
```

- A spread outside an argument list (`let x = ..xs;`, `[..xs]`) is a parse error `E0002`.
- A spread into a non-variadic builtin, or of a non-list, → `E0119` (typeck) / `E0395` (eval).
- The spread element type must be assignable to the variadic parameter, else `E0119`.

### 6.4 Texts (`Text`)

A string literal is a value of type `Text`. It goes wherever a value goes: a `let`, an argument and
its default, a `return`, a list, a tuple, a struct field, a `context`.

```datum
fn plate(w: Length = 40mm, name: Text = "A", size: Text = label(w)) -> Solid { … }

let marks: [Text] = [label("P", i + 1) for i in 0..3];   // P1, P2, P3
```

A text is made and passed on, never looked into. Comparing or calculating with one is `E0110`,
indexing it or taking its `len` is `E0118`: decide by a `Count` or a `Bool` and choose the text. It
has at most **256** characters (`E0540`). Reading a text copies it: one step of fuel per character.

**`label(a, b, …) -> Text`** joins one or more values into one text, without anything between them.
Positional arguments only; a list is spread (`label(..parts)`).

| Argument | Printed as | Example |
|---|---|---|
| `Text` | as it is | `label("M", 6)` → `M6` |
| `Count`, `Dimensionless` | the bare number | `label(3)` → `3`, `label(1 / 4)` → `0.25` |
| `Length` | in mm, with the unit | `label("Ø", 8mm)` → `Ø8mm` |
| `Angle` | in degrees, with `°` | `label(20deg)` → `20°` |

- Any other type is `E0110`. Divide a force by its unit: `label(f / 1N, "N")`.
- A number has at most **three decimals**, trailing zeros dropped, with a `.` as the point:
  `label(0.1 + 0.2)` is `0.3`. A half rounds away from zero (`0.0625` → `0.063`). `-0` prints `0`.
- **Another unit, or none**, is a division: `label("Ø", 8mm / 1mm)` → `Ø8`,
  `label(50.8mm / 25.4mm, "\"")` → `2"`, `label(1500mm / 1000mm, "m")` → `1.5m`.
- A value that is **not zero but prints as `0`** gives the warning `W0542` with the call that shows it,
  e.g. `label(a / 1mm * 1000, "µm")`. The text is made and the exit code stays the same.

Two warnings look at the text on the **finished part**; the exit code stays the same.

- **`W0540`**: it comes out mirrored, because there is an odd number of `mirror`s between the text and the
  part. Mirror the part first, then put the text on it. Turning a text never mirrors it, so
  `rotate(text, 1, 0, 0, 180deg)` is right for the underside. A `mirror` along the axis the letters are
  extruded on gives the same letters: it does not count before the text is on a part.
- **`W0541`**: it is cut right through, and the centres of letters like `O`, `A` or `8` fall out. Cut it
  less deep, or `fuse` a bar across the letters. This one needs the built part, so `datum check` does not
  give it (`build -o`, `export`, `draw`, `inspect`, the viewer and a `verify` with obligations do).

`datum configure`, `--set` and the parametric export set numbers only. A `Text` argument keeps its
value there: its default, or what the exported call passes. `--set name=…` on one is `E0477`, and one
without a value is `E0478`.

---

## 7. Statements

```ebnf
block := '{' stmt* '}'
stmt  := let_tuple | let | return | process | emit | if | for | expr_or_assign
```

`let (…)` (destructuring) is tried before `let name`; `if`/`for`/`return`/`process`/`emit` key
off their leading keyword; `expr_or_assign` is the fallthrough.

### 7.1 `let`, `return`

```ebnf
let       := 'let' Ident ( ':' type )? '=' expr ';'
let_tuple := 'let' '(' Ident ( ',' Ident )* ','? ')' ( ':' type )? '=' expr ';'
return    := 'return' expr ';'
```

`let` always has an initializer; the type annotation is optional. With an annotation, the
binding takes the **declared** type even if the value mismatched (so later uses see intent).
`return` always carries a value (no bare `return;`); for a tuple-returning function the value is
a tuple literal `(a, b)`.

### 7.2 `if` / `else` — a **statement**

```ebnf
if := 'if' cond block ( 'else' block )?
```

```datum
if teeth >= 8 {
    require(bore < pitch_d);
} else {
    require(teeth >= 4);
}
```

- `if` yields **no value** (there is no if-expression). The condition must be `Bool`
  (`E0110` typeck / `E0392` eval).
- `else` is optional and is followed by a **braced block** only. There is no `else if` chain;
  nest it: `else { if … { … } }`.
- The condition uses the **no-struct** grammar — a trailing `{` opens the THEN body, not a
  struct literal. Parenthesize a struct literal to use it there.
- Each branch is a child scope; block-local `let`s do not leak. `emit` / `process` are illegal
  inside a branch.

### 7.3 `for` — bounded loop

```ebnf
for      := 'for' Ident 'in' for_iter block
for_iter := expr ( '..' expr )?       ; (no-struct grammar)
```

Two forms:

- **Range** `lo..hi` — half-open (`lo` inclusive, `hi` exclusive); both bounds must be
  integer `Count` (`E0111` if not).
- **List** — a lone expression iterating a list's elements in order (`E0112` if it is neither a
  list nor a range).

```datum
for i in 0..n {
    require(i >= 0);
}
for d in [2.0mm, 3.0mm, 4.0mm] {
    require(d > 0.0mm);
}
```

The loop variable is visible in the body only. There is **no `while`/`loop`/`break`/`continue`**.
Loops are fuel-bounded at eval, so even a huge range terminates with `E0300` (fuel) rather than
hanging. A range bound that is negative, non-whole, or above 2^53 is `E0394` (a bound large
enough to outrun the loop's fuel surfaces as `E0300` first). Like `if`, `for` uses the no-struct
grammar for its bound(s)/iterable, and `emit`/`process` are illegal in the body.

### 7.4 `process`, `emit`, and the per-part process

```ebnf
process        := 'process' Ident ( '{' ( setting ( ',' setting )* ','? )? '}' )? ';'
setting        := Ident ':' expr
emit           := 'emit' expr ';'
expr_or_assign := expr ( '=' expr )? ';'
```

- **`process <ident>;`** sets the build's default process. Only valid in `fn main`; `<ident>`
  must be a builtin process (`fdm`, `sla`, `cnc_mill`, `turning`, `casting`, `laser_cut`).
- **`process fdm { infill: 0.2, perimeters: 3, running_clearance: 0.3mm };`** also declares
  the design's process **settings** ([§11.2](#112-process-settings-fdm)): every part made by
  that process inherits them, every unset field keeps its built-in default. A `process`
  statement with a settings block must be the **first** statement of `fn main` and the only
  `process` statement there (`E0704`) — so every part built and every `fdm.<setting>` read
  sees it; its values may not depend on `main`'s locals.
- **`emit <expr>;`** declares a deliverable. Only valid in `fn main`; `<expr>` must be
  assignable to `Part` (a `Solid`, `Part`, or `StandardPart`). Emitting a list or tuple is
  rejected. `main` may `emit` several times. **`emit` controls export** — only emitted parts are
  written to output.
- **Per-part process override** `part.process = <process_ident>;` or, with per-part
  settings, `part.process = fdm { infill: 1.0 };` (a settings literal: unset fields inherit
  the declared block, then the built-in defaults). The base must be `Solid`/`Part`; the value
  must be a builtin process (optionally with settings).
- **Per-part material** `part.material = <material>;` (`pla`, `petg`, `abs`,
  `aluminium_6061`, `mild_steel` — [§11.3](#113-materials)). A part whose effective process
  is `fdm` must use a filament (`pla`/`petg`/`abs`), else `E0708`.
- **Per-part print orientation** `part.print_up = (x, y, z);` — the direction, in the part's
  OWN modeling frame, that points UP (away from the bed) when it is printed: its BUILD
  direction (the layers are the planes normal to it). Default `+Z` (`(0, 0, 1)`): the part
  prints as modelled. A part modelled upright for the assembly but printed upside down is
  `(0, 0, -1)`; one printed standing on its `x = 0` end is `(1, 0, 0)`. Three unit-less
  numbers, normalized (`(0, 0, -2)` is `(0, 0, -1)`); a zero or non-finite direction, or a
  non-direction value (`(0mm, 0mm, 1mm)`), is `E0710`. Inherited from an enclosing assembly
  like the material (each member in its own frame). It is the build axis of everything that
  depends on the layers: the FEM print model (§9.2), the snap joints' across-layer strain
  (§9.3) — and every exported STL is WRITTEN IN PRINT ORIENTATION: `datum export` (and
  `build -o part.stl` of a single part) turns the part by the smallest rotation about its
  origin that brings `print_up` to `+Z` (`(0, 0, -1)`: half a turn about `+X`), so the STL
  needs no rotating in the slicer (which only drops it onto the bed). The STEP stays in the
  modeling frame — it is the B-rep CAD deliverable (`build -o part.step` writes the same
  file), not a print file.
- `part.process`, `part.material`, `part.print_up` and `part.name`
  ([§7.5](#75-part-names-the-project-file-and-the-name-registry)) are the **only** assignable
  forms; any other assignment target → `E0100`. Assign them on a `let`-bound part before `emit`-ing it.
- An `emit` captures the manufacturing settings of its members. A later `process`
  statement or part assignment applies to subsequent emits. If two emits include the
  same part with different manufacturing settings, the compiler reports `E0707` at
  the second emit and labels the first. Call the builder again for a separate part.
- **A part's process, settings, material and print orientation belong to its geometry.** Two
  names bound to the same geometry (`let b = a;`) are one part: an assignment through either
  applies to both; two BINDINGS that WRITE different processes, settings, materials or print
  orientations are `E0707` — a binding
  is one `let` / parameter / loop-variable instance, so two calls of one function writing
  different values are `E0707` whatever their parameters are called; one binding may
  re-assign its own value only while no other binding has written that field — and so is a
  name emitted or assembled with another process than the one assigned through the other
  name (a name that assigned nothing is made by the build default, which agrees with an
  assignment of that same process). An assignment on an **assembly** (the `assembly(...)` result) is inherited by
  its members that do not set their own (nearest assignment wins; FDM settings layer
  outermost-first, and only those of the process in force — a nearer assignment of ANOTHER
  process drops the outer settings). A `union(...)` groups geometry whose members stay the
  parts (as `datum export` lists them), so it passes on what it assigns itself or inherits
  from an enclosing assembly/union; a bare preview `union(a, b)` that assigns nothing and is in
  no assembly passes nothing (it never masks an assembly's assignments to `a`). A part reached through two assemblies (directly or via a
  shared sub-assembly) which make it differently (another process, other settings, another
  material) is `E0707` — judged by what the PART resolves to, so a sub-assembly whose parts
  assign their own is fine in both: assign it on the part itself, or build a separate part per
  assembly.

```datum
fn main() {
    process fdm { infill: 0.25 };        // build default + the design's FDM settings
    let plate = bracket();
    plate.process = cnc_mill;            // per-part override
    plate.material = aluminium_6061;
    let clip = clip_part();
    clip.process = fdm { infill: 1.0 };  // solid clip; other settings inherited
    clip.material = petg;
    emit plate;
    emit clip;
}
```

A bare expression statement is the fallthrough — this is how contract calls and connectors are
written as statements: `require(...);`, `connect(...);`, `provide(...);`, `bolt(...);`, `bayonet(...);`.

Statements nest arbitrarily: `if c { for i in 0..3 { … } }`.

### 7.5 Part names, the project file and the name registry

```ebnf
name_assign := Ident '.' 'name' '=' Str ';'
```

A part's identifier is its `let` binding / member name. Projects number their parts by a
convention an identifier cannot spell (`3-BS-A-2001_Kopf`: a leading digit, hyphens). A NAME is
set like the print orientation — an assignment on the part, wherever the code holds that one
distinct part: inside the function that builds exactly one part, or where the part is bound.

```datum
pub fn kopf_t() -> Solid {
    let teil = cut(body(), holes());
    teil.name = "3-BS-A-2001_Kopf";        // every copy kopf_t() builds is this part
    return teil;
}
fn main() {
    process fdm;
    let boards = [brett_t(0, 1), brett_t(1, 1)];   // one builder, two distinct parts:
    let brett_a = [boards[0]];                     // name each where it is bound —
    brett_a.name = "3-BS-A-2010_Brett_A";          // also a list of copies, every element
    let m = assembly(kopf_t(), ..brett_a);
    m.name = "1-BS-D-2000_Verschalung";            // an assembly is named too
    emit m;
}
```

- **The value is a string LITERAL**, never a `Text` that is bound or computed, so a name is always
  greppable in the source. Any other field given a string, or `.name` given anything else, is
  `E0200`. Without a project file a name is 1–96 characters of `[A-Za-z0-9_-]`, not starting
  with `-`, not a Windows device name (`E0201`): it is used UNCHANGED as a file name, a STEP
  product and a Fusion document name. Write umlauts as `ae` / `oe` / `ue` / `ss`.
- **The base** is a named part (`Solid` / `Part`), an `assembly(...)`, a `printed_coil(...)`, or
  a LIST of them (each element is named). A solid's name belongs to its geometry, like the
  material: a rigid copy (`move` / `rotate`) carries it; a mirror is another part.
- **One name = one distinct part.** Distinct is `datum export`'s DISTINCT-PRINT rule: the same
  geometry (content digest), made and printed the same way (resolved process + settings, material,
  `print_up`). An assembly is one distinct assembly when its leaf members — environment geometry
  (`reference(…)`, imports) aside — are the same distinct parts, as often (the same machine in
  another pose is one assembly). So: copies of a part share its name (calling the builder again names the new
  copy with the same literal — fine); two DIFFERENT distinct parts with one name, or two names that
  differ only in case, are `E0203`; one distinct part with two names (also: one shape named twice
  differently) is `E0202`. **A name does not make parts distinct**: it labels the part the way a
  drawing number labels a drawing — two identical prints are one item with one number and a count,
  and the export writes ONE file per distinct part, which carries one name. A function that builds
  several distinct parts (`brett_t(bld, um)` makes four) therefore names nothing with a single
  literal — name each where it is bound (or branch on the parameters with `if` around literals).
- **An unnamed part keeps today's behaviour** everywhere.

**Where a name appears.** `datum check`'s headline (`verschalung «1-BS-D-2000_Verschalung» [fdm]`);
`datum assembly`'s instructions and mounting steps beside the member name (`` part #3 `kopf`
«3-BS-A-2001_Kopf» ``, `` `hebel 12 «3-BS-A-2004_Hebel»` ``); the assembled STEP (`assembly -o`,
the export's global STEP): a named member's PRODUCT is its name, its instance the member name — the
top product the assembly's name; `datum export`: the files are `<name>.step` / `<name>.stl` (one
file per name with its copy count, the member name beside it: `` part `3-BS-A-2004_Hebel` (member
`hebel`) × 32 ``), the part's STEP product is its name; `datum bom`: a `named parts` list (qty,
name, kind, member); the parametric export (`--target fusion`): the component — with
`--documents` the Fusion DOCUMENT — of a named part is its name, a named root names the design
(its file stem `<name>.fusion.ts`, `fusion-push`'s document and folder).

**The project file `datum.toml`.** Found by walking up from the entry's directory, stopping after
the first directory that holds `.git` (the repository root) or at the file system root; without
one, names are only checked as above. TOML, read with byte spans: every error is an E-code with a
caret INTO the file (`E0204` syntax, `E0205` schema — unknown keys are refused). The convention is a
PATTERN of fields and literal separators (`[A-Za-z0-9_-]`):

```toml
[project]
name = "Hochhaus-Roboter"                 # optional

[naming]
pattern = "{rang}-{gruppe}-{verfahren}-{person}{nummer}_{beschreibung}"
key = ["person", "nummer"]                # the fields that identify a part (the number); default: the whole name
registry = "datum-names.toml"             # optional, relative to datum.toml (this is the default)

[field.rang]
title = "Rang"
choices = [
  { code = "0", meaning = "System", kind = "assembly" },
  { code = "3", meaning = "Einzelteil", kind = "part" },
]

[field.verfahren]
title = "Fertigungsverfahren"
choices = [
  { code = "A", meaning = "Additiv", processes = ["fdm", "sla"] },
  { code = "F", meaning = "Fischertechnik", processes = ["reference"] },
  { code = "D", meaning = "Divers" },     # no processes: anything
]

[field.nummer]
digits = 3                                # exactly n decimal digits

[field.beschreibung]
text = true                               # or { min = 1, max = 60 }; letters, digits, `_`; always last
```

A field is `choices` (codes of letters / digits, prefix-free; a bare `"EX"` or a table with
`meaning`, `kind` = `"assembly"` / `"part"`, `processes` = built-in process idents plus `reference`
— environment geometry — and `none`), `digits = n`, or `text` (the last piece). With a pattern every
name must match it, field by field; `E0206` puts the caret on the wrong field and says what it
allows (`` field `Gruppe` must be one of `EX`, `BS`, …; found `XX` ``). Two cross-checks WARN: a
choice's `kind` against what is named (`W0202`: a Rang-3 name on an `assembly(...)`, a Rang-0/1/2
name on a single part) and its `processes` against the part's resolved process (`W0201`; not for
assemblies).

**The name registry `datum-names.toml`** (checked in, next to the project file): every name the
project ever gave, with the IDENTITY of its part, sorted by name, written only by `datum names`:

```toml
[[name]]
name = "3-BS-A-2001_Kopf"
part = "hochhaus-verschalung/lib/maschine.datum:kopf_t:teil"
status = "active"                          # or "retired" (+ renamed_to = "…", note = "…")
registered_on = "2026-12-03"               # the day it was registered (+ retired_on = "…")
```

The identity of a part is its NAMING SITE `<file relative to the project>:<fn>:<binding>` — the
first `.name` assignment of that name in source order. It survives every geometry edit (the
numbers, the features, the file's line numbers); it changes only when the assignment moves
(another function, file or binding), and then deliberately: `datum names rebind <path> <NAME>`.
A name is judged by its KEY (`key` fields, else the whole name): its number held by another active
name, a retired name or number, or the name registered for another site are `E0208` (the label
points at the entry); a name not registered yet is `W0200` — the design is accepted, but `build
-o`, `export` (also `--target`) and `assembly -o` refuse it (`E0209`) until `datum names register
<path>` records it. Nothing is ever deleted: `datum names rename <path> OLD NEW` gives the part a
new name (OLD stays, `retired`, `renamed_to = NEW` — a same-number rename keeps the number, a new
number burns the old), `datum names retire <path> NAME [--note …]` retires a part's name for good
— a retired number is never given to another part. `datum fusion-push` never saves over a document
datum did not make (`E0928`), and a part's Fusion document carries its naming site as its identity:
after a rename the next push renames that document (a new version), never makes another
(docs/targets/FUSION.md §14).

`register`, `rename` and `retire` stamp the DAY of the action (`registered_on` on the new name,
`retired_on` on the retired one; UTC, or `SOURCE_DATE_EPOCH` when set). A registry written before
dates were kept has none — never invented: `datum names backfill <path> --registered 2026-12-03
[--retired …] [NAME …]` records a day you know for the entries that have none (it never overwrites
one; without names: every entry).

**The part list `[partlist]`.** `datum names csv <path> [--include-retired] [-o FILE]` writes the
project's PART LIST: one row per ACTIVE registered name (`--include-retired`: the retired ones too),
sorted by the number (the convention's `key`, then the name), as CSV for a German Excel — `;`,
UTF-8 with a BOM, CRLF, a cell quoted only when it holds the separator, a quote, a line break or an
edge blank. The registry is the list: a design is not compiled. The COLUMNS come from the project
file, so a team matches its own sheet (errors `E0965`, caret into the file):

```toml
[partlist]
columns = [                               # in this order; `value` is a template
  { title = "Nr", value = "{number}" },   # the key fields' values joined (`2001`); no key: the name
  { title = "Rang", value = "{rang}" },   # any convention field
  { title = "Status", value = "{status}" },
  { title = "Dateiname", value = "{name}" },
  { title = "Rev" },                      # no value: always empty
  { title = "Datum", value = "{date}" },  # registered_on, in date_format
  { title = "Quelle", value = "datum" },  # literal text: a constant
]
status = { active = "A", retired = "V" }  # default "active" / "retired"
date_format = "dd.mm.yyyy"                # yyyy / mm / dd and . - / blank; default yyyy-mm-dd
# separator = ";"                         # or "," / "\t"
# [partlist.creator]                      # optional: `{creator}` = the name of a field's code
# field = "person"
# names = { "2" = "…" }
```

Placeholders: the convention's field ids, `{name}`, `{number}`, `{status}`, `{date}`,
`{retired_date}`, `{note}`, `{renamed_to}`, `{part}` (the naming site), `{creator}`. Without
`[partlist]` the columns are the name, each field (by its title), the status and the date. A name
that does not follow the convention gets empty field cells (`W0965`); an entry without a date an
empty date cell (`W0966`).

**The folder tree `[tree]`.** Where `datum fusion-push --tree <root>` puts every document of a
documents export in a PDM folder tree (docs/targets/FUSION.md §15). No language feature: the layout
is RULES in the project file, next to the convention, read when the export is made (each document's
folder goes into its manifest). Errors are `E0950` with a caret into the file.

```toml
[tree]
subsystem = "{beschreibung}"              # the SUBSYSTEM folder of an export, from its root's name:
                                          # `{name}` (the default) or the convention's fields
retired   = "Verworfen"                   # a document whose name the registry retired goes here
reference = "Referenzsysteme"             # environment geometry (`reference(…)`, imports), if pushed
helpers   = "Subsysteme/{subsystem}"      # datum's parameters document (default: beside the assembly)
# unnamed = "Komponenten/{subsystem}"     # an unnamed part; without it the push refuses one (E0951)
# collapse = false                        # fixed folders (default true: see below)

[[tree.rule]]                             # first match wins
when = { rang = "3" }                     # convention fields → a code or a list of codes
path = "Komponenten/{subsystem}"          # below the tree root; `{subsystem}` and `{<field>}` filled in

[[tree.rule]]
when = { rang = ["1", "2"] }
kind = "assembly"                         # optional: only an assembly ("part": only a single part)
path = "Subsysteme/{subsystem}"

[[tree.rule]]
when = { rang = "0" }
path = "Systeme"

[tree.subsystems]                         # optional, per export root: its subsystem folder
"1-BS-D-2000_Verschalung" = "Verschalung"
```

- A NAMED document (a part, the export's root assembly) gets the first rule whose `when` fields
  hold (and whose `kind` fits); none: `W0950` at export, `E0951` at the push. An UNNAMED part goes to
  `unnamed`, environment geometry to `reference`, the parameters document to `helpers`, a document
  of the tree whose name the registry RETIRED (and that the export no longer has) to `retired`.
- The SUBSYSTEM is per export: `[tree.subsystems]`'s entry for the root's name, else `subsystem`
  filled from the root's name (`{beschreibung}` of `1-BS-D-2000_Verschalung` is `Verschalung`), else
  the design's name.
- Folder names: `/`-separated, no empty name, no blank at either end, none of `/ \ : * ? " < > |`.
- `collapse` (default `true`): a folder is made only where a document goes, and a SUBFOLDER (below
  a top-level folder) that would hold ONE document is not made — the document goes into its parent
  (`Systeme/Verschalung` with one document → `Systeme`). The push moves documents when such a folder
  grows to two or shrinks to one, and removes a folder it made that ends empty. `false`: every rule
  folder as written (still made only when a document goes there).

**The default printer `[printer]`.** `default = "<id>"` names the printer of the project's
`datum-printer.toml` that prints every part whose source names none (precedence and the file:
[§11.4](#114-printer-calibration-printed-threads)). A name the file does not hold, or a default
without a printer calibration above the design, is `E0713`.

```toml
[printer]
default = "neu"
```

---

## 8. Builders and accessors

All take **positional arguments only**.

### 8.1 Geometry builders

| Builtin | Signature | Returns |
|---|---|---|
| `compression_spring(d, D, L0, n, wire)` | `(Length, Length, Length, Count, Material)` | `Spring` (§9.6) |
| `spring_rod(face, max_play)` / `spring_bore(face, max_play)` | `(Face, Length)` | `SpringGuide` (§9.6) |
| `datum_z()` | `()` | `Axis` |
| `cylinder(diameter, height, axis)` | `(Length, Length, Axis)` | `Solid` |
| `cone(base_diameter, top_diameter, height, axis)` | `(Length, Length, Length, Axis)` | `Solid` |
| `box(x, y, z)` | `(Length, Length, Length)` | `Solid` |
| `revolve(width, height, angle, axis)` | `(Length, Length, Angle, Axis)` | `Solid` |
| `revolve(profile, angle)` / `revolve(profile, angle, axis_offset)` | `(Profile, Angle[, Length])` | `Solid` |
| `sphere(diameter)` | `(Length)` | `Solid` |
| `bore_hole(blank, bore_diameter, axis)` | `(Solid, Length, Axis)` | `Solid` |
| `cut(base, tool)` | `(Solid, Solid)` | `Solid` |
| `cut_opt(base, tool)` | `(Solid, Solid)` | `Solid` |
| `fillet(solid, radius)` | `(Solid, Length)` | `Solid` |
| `chamfer(solid, distance)` | `(Solid, Length)` | `Solid` |
| `move(solid, dx, dy, dz)` | `(Solid, Length, Length, Length)` | `Solid` |
| `rotate(solid, ax, ay, az, angle)` | `(Solid, Number, Number, Number, Angle)` | `Solid` |
| `mirror(solid, nx, ny, nz)` | `(Solid, Number, Number, Number)` | `Solid` |
| `intersect(a, b)` | `(Solid, Solid)` | `Solid` |
| `fillet_edges(edges, radius)` | `(EdgeSet, Length)` | `Solid` |
| `chamfer_edges(edges, distance)` | `(EdgeSet, Length)` | `Solid` |
| `fillet_in(solid, radius, region)` | `(Solid, Length, Solid)` | `Solid` |
| `chamfer_in(solid, distance, region)` | `(Solid, Length, Solid)` | `Solid` |
| `edge_between(a, b)` | `(FaceSet, FaceSet)` | `EdgeSet` |
| `shell(solid, open, thickness)` | `(Solid, FaceSet \| [FaceSet], Length)` | `Solid` |
| `surface_patch(rows)` | `([[(Length, Length, Length)]])` | `Surface` |
| `trim_surface(surface, u_min, u_max, v_min, v_max)` | `(Surface, Number, Number, Number, Number)` | `Surface` |
| `stitch(patches)` | `([Surface])` | `Solid` |
| `thicken(surface, distance)` | `(Surface, Length)` | `Solid` |
| `ellipse_profile(width, height)` | `(Length, Length)` | `Profile` |
| `spline_profile(points)` | `([(Length, Length)])` | `Profile` |
| `rect_profile(w, h)` | `(Length, Length)` | `Profile` |
| `circle_profile(diameter)` | `(Length)` | `Profile` |
| `regular_profile(sides, across_flats)` | `(Count, Length)` | `Profile` |
| `rounded_rect_profile(w, h, corner_radius)` | `(Length, Length, Length)` | `Profile` |
| `line_to(end)` | `((Length, Length))` | `[(Length, Length)]` |
| `arc_through(through, end)` | `((Length, Length), (Length, Length))` | `[(Length, Length)]` |
| `outline_profile(segments)` | `([[(Length, Length)]])` | `Profile` |
| `sector_profile(r0, r1, a0, a1)` | `(Length, Length, Angle, Angle)` | `Profile` |
| `polygon_profile(points)` | `([(Length, Length)])` | `Profile` |
| `offset_profile(profile, distance)` | `(Profile, Length)` | `Profile` |
| `fillet_profile(profile, radius)` | `(Profile, Length \| [Length])` | `Profile` |
| `text_profile(content, height[, stroke: \| font:][, align:])` | `(Text, Length[, Length \| Font][, left \| center \| right])` | `Profile` ([§8.5](#85-text-on-parts)) |
| `text_width(content, height[, stroke: \| font:])` | `(Text, Length[, Length \| Font])` | `Length` ([§8.5](#85-text-on-parts)) |
| `extrude(profile, height, axis)` | `(Profile, Length, Axis)` | `Solid` |
| `arc_path(radius, angle)` | `(Length, Angle)` | `Path` |
| `helix_path(radius, pitch, turns)` | `(Length, Length, Count)` | `Path` |
| `path_line(length)` | `(Length)` | `(Length, Angle, Angle, Length)` |
| `path_turn(radius, angle[, transition])` / `path_bend(radius, angle[, transition])` | `(Length, Angle[, Length])` | `(Length, Angle, Angle, Length)` |
| `segment_path(start, heading, segments)` | `((Length, Length, Length), Angle, [(Length, Angle, Angle, Length)])` | `Path` |
| `point_path(points, up)` | `([(Length, Length, Length)], (n, n, n) \| [(n, n, n)])` | `Path` |
| `closed_point_path(points, up)` | `([(Length, Length, Length)], (n, n, n) \| [(n, n, n)])` | `Path` |
| `sweep(profile, path)` | `(Profile, Path)` | `Solid` |
| `sweep_sections(profiles, path)` | `([Profile], Path)` | `Solid` |
| `path_point(path, s[, offset])` | `(Path, Length[, (Length, Length, Length)])` | `(Length, Length, Length)` |
| `path_length(path)` | `(Path)` | `Length` |
| `sub_path(path, from, to)` | `(Path, Length, Length)` | `Path` |
| `on_path(solid, path, s)` | `(Solid, Path, Length)` | `Solid` |
| `trace_path(path, (x, y, z), s0, s1)` | `(Path, (Length, Length, Length), Length, Length)` | `Path` |
| `path_stations(path, (x, y, z), pitch, s0, s1)` | `(Path, (Length, Length, Length), Length, Length, Length)` | `[Length]` |
| `rolling_stations(path, (x, y, z), pitch, s0, s1)` | `(Path, (Length, Length, Length), Length, Length, Length)` | `[Length]` |
| `rack_along(path, module, pressure_angle, width, (x, y[, z]), (dx, dy), s0, s1[, backing[, backlash]])` | `(Path, Length, Angle, Length, (Length, Length) \| (Length, Length, Length), (n, n), Length, Length[, Length[, Length]])` | `Solid` |
| `loft_sections(sections)` | `([(Profile, (Length, Length, Length), (Angle, Angle, Angle))])` | `Solid` |
| `loft(profiles, height, axis)` | `([Profile], Length, Axis)` | `Solid` |
| `linear_pattern(solid, count, spacing, axis)` | `(Solid, Count, Length, Axis)` | `Solid` |
| `circular_pattern(solid, count, radius, axis)` | `(Solid, Count, Length, Axis)` | `Solid` |
| `pocket_to_fit(base, mate, fit)` | `(Solid, FaceSet, FitClass)` | `Solid` |
| `insertion_bevel(pocket, mouth, mate, clearance, lead_in, fit)` | `(Solid, EdgeSet, FaceSet, Length, Length, FitClass)` | `Solid` |
| `insertion_channel(base, insert, entry_face, depth, clearance)` | `(Solid, Solid, FaceSet, Length, Length)` | `Solid` |
| `insertion_channel_fit(base, insert, entry_face, depth, fit)` | `(Solid, Solid, FaceSet, Length, FitClass)` | `Solid` |
| `insertion_channel_through(base, insert, entry_face, depth, clearance)` | `(Solid, Solid, FaceSet, Length, Length)` | `Solid` |
| `spur_gear(module, teeth, pressure_angle, width)` | `(Length, Count, Angle, Length)` | `Solid` |
| `helical_gear(module, teeth, pressure_angle, width, helix_angle)` | `(Length, Count, Angle, Length, Angle)` | `Solid` |
| `printed_thread(diameter, pitch, length[, clearance])` | `(Length, Length, Length[, Length])` | `Solid` |
| `printed_thread_hole(diameter, pitch, depth[, clearance])` | `(Length, Length, Length[, Length])` | `Solid` |
| `printed_thread_iso(diameter, pitch, length[, clearance])` | `(Length, Length, Length[, Length])` | `Solid` |
| `printed_thread_hole_iso(diameter, pitch, depth[, clearance])` | `(Length, Length, Length[, Length])` | `Solid` |
| `union(a, …)` | variadic `Solid`, **min 1** | `Solid` |
| `fuse(a, b, …)` | variadic `Solid`, **min 2** | `Solid` |
| `cut(base, tool)` | `(Solid, Solid)` | `Solid` |
| `assembly(a, …)` | variadic `Part`, **min 1** | `Part` |

- `cylinder`'s first argument is a **diameter**, not a radius. Diameter and height must be
  **positive**, and so must the diameter of a `bore_hole` (else `E0422`).
- `cone(base_diameter, top_diameter, height, axis)` builds an **analytic** right-circular
  cone/frustum about `axis` (`+Z`): **base Ø** at the axis origin (`Z = 0`), **top Ø** at
  `height`. Being analytic (it lowers to OCCT's `BRepPrimAPI_MakeCone`), its tapered side is a
  true smooth surface, so it renders smooth and exports lean — the analog of `cylinder` for a
  countersink (use **base = shank Ø, top = head Ø**). One Ø may be `0` (a point-tipped cone) but
  not both, `height` must be **positive**, and the two Ø must **differ** — an equal-Ø cone is a
  cylinder, so use `cylinder` instead; any degenerate case is `E0469`. Example:
  `cone(8.0mm, 4.0mm, 3.0mm, datum_z())`.
- `box(x, y, z)` is an axis-aligned block with one corner at the origin; every extent must be
  **positive** (else `E0422`). Example: `box(60.0mm, 40.0mm, 5.0mm)` — a rectangular plate.
- `revolve(width, height, angle, axis)` spins a `width`×`height` rectangular section (inner edge
  on the axis) about `axis` (`+Z`) by `angle` — a shaft/disc/cone primitive with **no sketch
  grammar**. A full `360deg` is a solid disc of radius `width`, height `height` (volume
  `π·width²·height`); a partial angle is a wedge. width/height must be **positive** (`E0427`);
  angle must be in `(0, 2π]` (`E0428`). Example: `revolve(20.0mm, 6.0mm, 360deg, axis)`.
- `revolve(profile, angle)` / `revolve(profile, angle, axis_offset)` is the **general** revolve:
  it spins any closed `Profile` (`polygon_profile`, `circle_profile`, `offset_profile`, …) about
  the line parallel to the profile's local `+Y` axis at `x = -axis_offset` — so the profile's
  origin sits `axis_offset` from the axis (default `0mm`: the profile's own `+Y` axis). The result
  is seated like the rectangular `revolve`: the revolve axis is `+Z` through the origin, profile
  `x + axis_offset` becomes the radius and profile `y` the height, and a partial `angle` starts in
  the X-Z half-plane turning counter-clockwise about `+Z`. Draw a section as `(x = radius,
  y = height)` with `polygon_profile`, or revolve a centred builder off-axis: `revolve(circle_profile(
  8.0mm), 360deg, 20.0mm)` is a torus of major radius 20 mm (Pappus: `V = angle · r̄ · A`).
  `angle` in `(0, 2π]`, else `E0428` (at the call). The profile must lie on **one side** of its axis
  (touching it is fine): one that reaches both sides would sweep through itself — `E0493` (found by
  the kernel at build/verify/export; every centred builder crosses the default axis, so give it an
  `axis_offset` of at least its half-width). Any other kernel failure is `E0443`. The rectangular
  4-argument form is unchanged.
- `sphere(diameter)` is a solid ball of **diameter** `diameter`, centred on the **origin** (unlike
  `cylinder`, a sphere has no base — place it with `move`). Volume `π·d³/6`. A non-positive
  diameter is `E0492` (at the call). Example: a ball socket
  `cut(block, move(sphere(10.0mm), 10.0mm, 10.0mm, 10.0mm))`.
- `fillet(solid, radius)` rounds **every** edge of `solid` with one uniform `radius`; the result
  has strictly **less** volume (material removed). radius must be **positive** (`E0429`); a radius
  too large for the smallest edge fails the kernel fillet and is reported as `E0430`. Example:
  `fillet(box(50.0mm, 30.0mm, 20.0mm), 4.0mm)`.
- `chamfer(solid, distance)` bevels **every** edge of `solid` with one uniform setback `distance`
  (the angled counterpart of `fillet`'s round); the result has strictly **less** volume (material
  removed). distance must be **positive** (`E0432`); a distance too large for the smallest edge fails
  the kernel chamfer and is reported as `E0433`. Example:
  `chamfer(box(50.0mm, 30.0mm, 20.0mm), 4.0mm)`.
- `cut(base, tool)` is the **general boolean subtraction** `base − tool`: the `tool` solid carved
  out of `base` (unlike `bore_hole`, which is a coaxial cylinder only). Use it for off-centre holes,
  channels, counterbores, and pockets — build overlapping `box`/`cylinder` tools and subtract them.
  A cut that removes **nothing** (the tool misses the base) is rejected with `E0468`, one that
  removes **everything** (the tool swallows the base) with `E0467`. An operand may be a group of
  separate solids; a group whose solids overlap each other has to be welded with `fuse` first
  (`E0417`). Example: `cut(box(20.0mm, 20.0mm, 20.0mm), box(10.0mm, 10.0mm, 30.0mm))` notches a
  10×10 corner column out of the block.
- `cut_opt(base, tool)` is the **optional** cut: exactly `cut`, except that a `tool` which
  genuinely **misses** the base (their measured common volume is zero — a parametric feature that
  only sometimes reaches, a drain hole a smaller variant does not need) leaves `base` **unchanged**
  and reports the non-fatal warning **`W0491`** (exit code unaffected) instead of `E0468`. A tool that
  overlaps the base yet removes nothing is still `E0468`, and one that swallows the base is still
  `E0467`. W0491 is printed whenever the geometry is built:
  `build -o`, `draw`, and `verify` (when it has obligations to measure). Prefer plain `cut` whenever
  the tool must always reach — a miss is then a hard error, which is what you want.
- `intersect(a, b)` is the **boolean intersection** `a ∩ b`: only the material inside **both**
  solids — clip a part to an envelope, or build a shape as the overlap of two simpler ones (a
  rounded-end tab = a `box` ∩ a `cylinder`). Either operand may be a `union` compound (each body's
  overlap is kept). An **empty** result — the solids are disjoint or only touch — is `E0490`, never a
  silent empty solid. Example: `intersect(cylinder(10.0mm, 20.0mm, datum_z()), move(box(20.0mm,
  20.0mm, 4.0mm), -10.0mm, -10.0mm, 3.0mm))` — a 4 mm disc.
- `fuse(a, b, …)` is the **boolean-weld** counterpart of `union`: it fuses 2+ overlapping solids into
  **ONE connected body** (a single welded solid), where `union` keeps its members as **separable**
  geometry in a **compound**. The distinction is real: a part built with `union` renders as *many*
  bodies (many colors on a shaded sheet); the same part built with `fuse` renders as *one* body (one
  color) and is a single solid for export. Reach for `fuse` when the pieces are meant to be one
  physical part (a shaft + lugs + head); reach for `union` (or `assembly`) when the pieces stay
  distinct. A fuse of fewer than two solids, or one whose boolean result collapses to nothing, is
  rejected with `E0469`. Example: `fuse(cylinder(24.0mm, 22.0mm, datum_z()), box(10.0mm, 6.0mm, 5.0mm))`.
- **A union deliverable exports as a NAMED, grouped STEP.** `datum build -o x.step` / `datum export`
  of a deliverable that is a `union` (seen through `move` / `rotate` / `mirror`) writes one
  sub-assembly per nested `union` and one named component per member, named the way the member was
  WRITTEN: a binding (`union(kopf, joch)` → `kopf`, `joch`), a call of your own function
  (`union(lib::head(0))` → `head`, seen through `move`/`rotate`/`mirror`; a builtin such as
  `box(…)` names nothing), a spread's elements (`..bein` → `bein 1`, `bein 2`, …;
  `..[brett(i) for i in 0..8]` → `brett 1` …); an unnamed member is `<parent> <i>`. Rigid copies
  among the members are ONE product placed several times (named after the part without its
  number), and every distinct product gets its own colour. So the names a CAD browser shows are the
  `let` names of the source — name the members you want to see. `datum export` writes PRINT parts:
  a bare `union` deliverable member by member (each member a part, named the same way), a placed
  one (`move(union(…), …)`) as one named STEP.

**Rigid-body transforms (re-frame an imported solid).** `move` and `rotate` apply a **rigid motion**
to a `Solid` — a translation or a rotation that preserves its volume and shape exactly, changing only
its position/orientation *in its own construction frame*. They take a `Solid` and return a `Solid`
(like `fillet`/`chamfer`), so they compose with booleans (`union`, `cut` via `bore_hole`) and chain
freely. The intended use is **normalizing foreign geometry**: an `import_geometry` B-rep (§3.5) arrives
in the vendor's coordinate frame, so you `rotate`/`move` it into a canonical pose, then **`union`/`cut`
it with your own geometry or `emit` it**. This transforms a **`Solid`'s geometry**; it does **not**
place a `Part` in an assembly — member positions still derive from the connector graph
(`connect`/`bolt`/`mesh`), never from a `move`/`rotate` (the absolute-coordinate ban on *part placement*
holds).

> **The construction-history readers are transform-aware (v0.6.0.1).** Re-framing a solid no longer
> silently breaks the ops that read its history or mate features. The imported-part fit/channel
> builders (`pocket_to_fit`, `insertion_channel`, `.mate_*`) resolve correctly **through** a
> `move`/`rotate` — an imported part's identity and on-disk format are invariant under rigid motion,
> so a `move`d plug still fits and a `move`d STL still trips the `E0463` mesh guard. `bore_hole`
> tolerates a **pure-`+Z`** move of its blank (the through-cutter follows it) and a **rotation about
> `+Z`** (which commutes with the `+Z` origin bore). What a `+Z` bore CANNOT see through is an **XY**
> move (off the bore axis) or a **tilt** (rotation off `+Z`) — those, plus boring a `union`/imported
> B-rep whose through-extent the IR cannot know, are a localized **`E0465`** (never a silent
> shallow/mispositioned pocket); drill *before* the transform for those. (The `pocket_to_fit` base
> placement reader (`base_box_extents`) is the one remaining non-transform-aware reader — a
> documented follow-up.)

- `move(solid, dx, dy, dz)` **translates** `solid` by the three `Length` deltas (`+X`/`+Y`/`+Z`). Any
  finite delta is valid — zero (`move(s, 0mm, 0mm, 0mm)`, an identity) and negative deltas included;
  only a non-finite delta is rejected (`E0408`). Example: `move(widget, 0mm, 0mm, 10.0mm)` lifts the
  part 10 mm.
- `rotate(solid, ax, ay, az, angle)` **rotates** `solid` by `angle` about the axis direction
  `(ax, ay, az)` passing through the **origin**. The direction is a **unitless ratio** — write bare
  numbers (`1, 0, 0` is `+X`, `0, 0, 1` is `+Z`); it need not be unit length (it is normalized), but it
  must be **non-zero** (`(0,0,0)` names no axis → `E0464`). `angle == 0` is a valid identity; a
  non-finite component/angle is `E0408`. To rotate about a point other than the origin, compose:
  `move(rotate(move(s, -cx, -cy, -cz), 1,0,0, 90deg), cx, cy, cz)`. Example:
  `rotate(widget, 1, 0, 0, 90deg)` stands the part upright (a quarter-turn about `+X`).
- `mirror(solid, nx, ny, nz)` **reflects** `solid` across the plane through the **origin** with
  normal `(nx, ny, nz)` (a unitless ratio like `rotate`'s axis; normalized) — the **opposite-hand**
  copy of a part (`mirror(s, 1, 0, 0)` maps `x → −x`). The result is a proper solid (positive volume,
  usable in any boolean). A zero normal names no plane → `E0489`; non-finite → `E0408`. To mirror
  across another plane, compose with `move` as for `rotate`. Example: `emit mirror(left_bracket(),
  1, 0, 0);` ships the right-hand bracket from the same source.
- **Face/edge tags do not pass through a transform.** A `box`'s `.face_top` / `.edge_vertical`
  selectors (§8.3) resolve only on the *primitive* `box`, not on a `move`/`rotate` of it (a
  rotation would change which face is "top"). Apply a tag-based op (`shell`, `fillet_edges`,
  `chamfer_edges`) to the box **before** moving/rotating; a tag on a transformed solid resolves to
  no faces (`E0434`), exactly as one on a non-box solid does — a clean error, never a wrong pick.

**Deep-modeling vocabulary (Pillar 2).** The next four operations name a *subset* of a solid's
faces/edges (`shell`, selective fillet/chamfer) or build from a 2D **`Profile`** dragged/blended
along an axis or **`Path`** (`extrude`, `sweep`, `loft`). A `Profile`/`Path` is **opaque and
inherently closed**. Polygon, spline and line/arc profiles use **section-local**
outline points — a 2D sketch in the profile's own plane, placed later by `extrude`/`sweep`/`loft`
along a datum — never a part's position in space (the absolute-coordinate ban on *part placement*
holds); see the tag catalog in §8.3.

- `fillet_edges(edges, radius)` / `chamfer_edges(edges, distance)` round/bevel **only** the named
  `EdgeSet` (the **selective** form, vs. `fillet`/`chamfer`'s all-edges). `edges` comes from a
  `.edge_<tag>` access or `edge_between(...)`. radius/distance **positive** (`E0435`); too large
  for the smallest *selected* edge → `E0436`; a tag naming no edge → `E0434`. Example:
  `fillet_edges(box(50.0mm, 30.0mm, 20.0mm).edge_vertical, 5.0mm)`.
- `fillet_in(solid, radius, region)` / `chamfer_in(solid, distance, region)` round/bevel **only the
  edges of `solid` that lie entirely inside-or-on the `region` solid** — the **region-selected** form.
  Unlike `fillet_edges` (construction tags of a primitive `box`, `E0434` after any boolean), the
  selection is **geometric**, so it works on **any** solid: after `cut`/`fuse`, on an import, through a
  `move`. The region is usually a thin `move(box(...), ...)` hugging the edges you mean; it may be any
  solid (a `union` of boxes, a hollow `cut(box, box)` frame). **Containment rule** (deterministic): an
  edge is selected iff (1) it is a **sharp manifold edge** — exactly two distinct adjacent faces that are
  not tangent along it (normals more than ~0.1 rad ≈ 5.7° apart; cylinder seams, already-rounded edges
  and very shallow ridges — which the kernel fillet would silently decline — are skipped), and (2) it
  lies inside-or-on **one** solid of the region (tolerance `1e-4` mm): 9 evenly spaced points for a
  straight edge, 33 for a curved one (endpoints included) classify inside, **and** so does every piece of
  the edge between its crossings with that solid's boundary (computed exactly), so an edge that pokes
  out of the region anywhere — even through a notch between two samples — is **not** selected. radius/distance **positive** (`E0429` / `E0432`); a region that
  selects **no** edge — or whose round the kernel would **propagate** along a tangent-continuous chain
  to edges outside the region, or that is not a valid closed solid — is `E0483`; a kernel failure
  (radius too large for the shortest selected edge or its faces) is `E0430` / `E0433`, naming the size
  and the selected-edge count. Every one of these messages **names the edges** by midpoint and length
  (`(20, 12, 20) L=20mm`, in a fixed geometric order, at most 8 listed): an empty selection lists the
  sharp edges that cross the region's boundary (the ones you probably meant), a tangent-chain escape
  says where the chain leaves the region, and a kernel failure names the failing tangent chain(s) and
  problem corner — or, for several chains, which one fails on its own, or that each rounds alone and
  they fail where they meet (then split the region into separate calls). **Limitation:** the kernel
  rounds a tangent-continuous chain as a whole — a round cannot stop part-way along a chain, so the
  region must cover the entire chain (e.g. the whole mouth loop of a rounded-end slot). Example — the
  lead-in round on a slot's mouth:
  `fillet_in(cut(body, slot), 2.0mm, move(box(74.0mm, 16.0mm, 4.0mm), 3.0mm, 12.0mm, 48.0mm))`.
- `edge_between(a, b)` (Approach C) names the **single edge shared by two adjacent faces** — pass
  it to `fillet_edges`/`chamfer_edges`. The faces must be adjacent and on the same solid, sharing
  exactly one edge (else `E0444`). Example: `edge_between(b.face_top, b.face_xmin)`.
- `shell(solid, open, thickness)` **hollows** `solid` to a uniform wall `thickness`, removing the
  faces in `open` (a `FaceSet` or `[FaceSet]` — the single form is sugar for a 1-element list). The
  result has *less* volume (a wall too thick that would not hollow is rejected, not silently
  no-op'd). thickness **positive** and under half the smallest extent (`E0437`); the open set
  non-empty and not *all* faces (`E0438`); a tag naming no face → `E0434`. Example:
  `shell(box(50.0mm, 30.0mm, 20.0mm), b.face_top, 2.0mm)` — an open-top cup.
- `rect_profile` / `circle_profile` / `regular_profile` / `rounded_rect_profile` build a closed 2D
  **`Profile`** centred on the local origin: a `w`×`h` rectangle, a circle of **diameter** `d`, a
  regular `n`-gon by **across-flats** distance (`n >= 3`), and a corner-radius slot (`2r <= w,h`).
  A non-positive/degenerate dimension → `E0439`. A circle is **exact**: the kernel builds two
  true half-circle edges, so an extrude is a real cylinder, a revolve a real torus, a sweep a
  real pipe (no polygon facets). A rounded rect is **exact** too: four straight sides and four
  true quarter-arc corners (`2r == h` drops the two sides the arcs meet across — a stadium;
  `2r == w == h` is the circle).
- `surface_patch(rows: [[(Length, Length, Length)]]) -> Surface` creates a tensor-product
  B-spline face from a rectangular net of control points in the part's modeling frame. Supply
  2–64 rows of 2–64 columns with finite length coordinates. Columns run along **u**, rows
  along **v**, and the face normal follows the cross product of those two tangents. In each
  direction with `n` poles the degree is `min(3, n - 1)`. The distinct knots are evenly
  spaced from 0 to 1, each end knot has multiplicity degree + 1 and every internal knot
  has multiplicity 1. Weights are all 1. The four corners interpolate the corner poles.
  Interior poles pull the surface over their local knot spans. A 4×4 net is one bicubic
  Bézier patch. A larger net has interior knots for localized edits. A function may return
  `Surface` or accept it in a list. A surface must be converted to a solid for fabrication.
  A ragged or oversized net, or a zero-area or invalid face on build, gives `E0512`.
  Fusion export puts the patch and any nested rectangular trims in one exact sheet
  base feature. Changing a parameter that drives its poles or trim bounds requires
  re-export (`W0910`); a constant sheet can feed a parametric thicken.
  Example of a bilinear patch:
  `surface_patch([[(0mm,0mm,0mm),(20mm,0mm,0mm)],[(0mm,10mm,0mm),(20mm,10mm,4mm)]])`.
- `ellipse_profile(width: Length, height: Length)` builds an exact ellipse centered at the origin.
  The arguments are the full diameters along local X and Y, in either size order. Both must be
  positive (`E0439`). Example: `extrude(ellipse_profile(36mm, 24mm), 4mm, datum_z())`.
  In native Fusion extrusions, revolutions, arc sweeps and ordinary lofts, the center and
  orientation are constrained and both radii follow the diameter expressions. An ellipse
  with equal diameters is exported as a circle. Re-export if an edit changes which
  diameter is longer, including entering or leaving the circular case.
- `spline_profile(points: [(Length, Length)])` builds a periodic interpolating B-spline through
  3–1024 section-local landmarks. List them in boundary order, clockwise or counterclockwise,
  and leave off the repeated endpoint. The landmark polygon must pass the same simplicity and
  area checks as `polygon_profile` (`E0486`). The smooth curve may extend beyond the landmarks.
  A curve that crosses itself between landmarks fails when built (`E0443`). For example,
  `spline_profile([(6mm, 0mm), (2mm, 4mm), (-5mm, 2mm), (-4mm, -2mm), (0mm, -3mm)])`.
  In Fusion export a closed spline uses the frozen-body fallback.
- `outline_profile(segments)` builds one closed loop of at least two segments in either
  winding. `line_to(end)` returns `[end]` and `arc_through(through, end)` returns
  `[through, end]`. Both use section-local `(Length, Length)` points. Each segment starts
  at the previous endpoint, including the first segment which starts at the last endpoint.
  For example, `outline_profile([line_to((0mm, -4mm)), arc_through((4mm, 0mm), (0mm, 4mm))])`
  is a half disc. A through point on the longer arc selects that arc. The three points
  must be distinct and noncollinear. The static loop check (`E0486`) samples each arc
  at 64 chords per turn, rounded up to at least two, with a limit of 1024 points for
  the whole check. The kernel builds exact circular edges. Fusion sketches use native
  three-point arcs with expressions for the endpoints and through points.
- `sector_profile(r0, r1, a0, a1)` builds an annular sector about the origin. Angles run
  counterclockwise from +X. Use `0mm < r0 < r1` and `0deg < a1 - a0 < 360deg` (`E0486`).
  For a sector spanning zero use e.g. `sector_profile(5mm, 10mm, 330deg, 390deg)`.
- `polygon_profile([(x, y), …])` builds an **arbitrary simple polygon** through section-local
  `(Length, Length)` points in authored order (either winding — it is normalized to CCW keeping
  point 0 first). The first point is **not** repeated at the end. Vertices may be computed
  (`(w - h * tan(lean), h)`). Validated by the evaluator, so plain `datum check` reports `E0486`
  for: fewer than 3 or more than **1024** points, two consecutive points that coincide (incl. a
  repeated closing point), zero area (collinear points), or a **self-intersection** (two edges
  that cross or touch, or a zero-width fold-back spike). The O(n²) check is charged to fuel.
  `W0486` suggests an exact builder for four or more consecutive points tracing a
  circular arc with short chords. This advisory leaves all vertices unchanged.
  Example: `polygon_profile([(0.0mm, 0.0mm), (40.0mm, 0.0mm), (40.0mm, 8.0mm), (0.0mm, 20.0mm)])`.
- `offset_profile(profile, distance)` grows a profile **outward** by `distance` (inward when
  negative) with **round joins** at convex corners (an exact arc of radius `distance`); an inward
  offset keeps convex corners sharp. `0mm` is the identity. An inward offset deeper than the
  outline's narrowest half-width — the outline **collapses** or **splits** into several loops — is
  `E0487` (lowering). Example: `offset_profile(outline, 0.4mm)` — a clearance pocket section.
  The offset of an ellipse or of a spline is exact in datum; a STEP file holds it as a spline within
  1e-4 mm.
- `fillet_profile(profile, radius)` rounds the profile's **sharp corners** with exact tangent arcs.
  `radius` is either one `Length` (**every** sharp corner; straight-through vertices are skipped)
  or a `[Length]` with **one radius per corner** in order — `polygon_profile`: authored point
  order; `rect_profile`: CCW from the lower-left corner; `regular_profile`: CCW from the `+Y`
  vertex — where `0mm` keeps that corner sharp. On a corner-addressable base the fit is exact and
  checked at `datum check`: a corner whose edges meet at angle `α` uses `r / tan(α/2)` of **both**
  its edges, and each edge must hold the setbacks of both its ends (the limit — e.g. `r = 5mm` on a
  `20×10` rect — is allowed and makes a stadium). `E0488` for: a non-positive radius (negative
  per-corner), all radii `0mm`, a radius list whose length is not the corner count, a positive
  radius on a straight-through vertex, a radius that does not fit, a `circle_profile` /
  `rounded_rect_profile` base (already round — also an `offset_profile` of one: an offset
  circle is a circle, an offset rounded rect keeps round corners unless an inward offset
  deeper than its radius made them sharp), a per-corner list on an `offset_profile` /
  `fillet_profile` result (not corner-addressable — give one radius), or such a result with no
  sharp vertex left. Example: `fillet_profile(rect_profile(40.0mm, 20.0mm), [3.0mm, 3.0mm, 0.0mm, 0.0mm])`.
  For `outline_profile` and `sector_profile`, give a single radius. The kernel checks
  the fit at each sharp corner when building the profile.
  Profile ops compose: `fillet_profile(offset_profile(outline, 1.0mm), 0.5mm)`.
- `extrude(profile, height, axis)` drags a `Profile` straight along `axis` (`+Z`) for `height`
  (a prism) — the degenerate, path-free sweep. height **positive** (`E0441`); a kernel build
  failure → `E0443`. Example: `extrude(regular_profile(6, 12.0mm), 25.0mm, datum_z())` — a hex post.
- `trim_surface(surface, u_min, u_max, v_min, v_max) -> Surface` takes the rectangular
  subdomain of a surface. U runs across control-net columns and V along rows.
  Each pair of dimensionless bounds must satisfy `0 <= min < max <= 1` (E0515).
  The retained face follows the original surface exactly. Another trim uses fractions
  of that retained domain. For example, `trim_surface(s, 0.5, 1, 0, 1)` keeps the
  second half in U. Use `thicken` or `stitch` to finish the face as a solid.
- `arc_path(radius, angle)` / `helix_path(radius, pitch, turns)` build a **`Path`**: a circular
  arc (an elbow/bend) or a helix (a spring/thread, axial rise `pitch` per turn). radius **positive**
  and the arc angle in `(0, 2π]` (else `E0440`); a runaway helix turn count is also `E0440`.
- `segment_path(start, heading, segments)` builds an open upright path with tangent joins.
  Start at a point in the part's own frame, heading in the XY plane (0° along +X, 90° along +Y).
  Supply at least one segment. Each picks up the direction left by the preceding segment.
  - `path_line(length)` follows the current direction for a positive distance measured **along**
    the slope.
  - `path_turn(radius, angle[, transition])` turns left for a positive angle, right for a negative
    one. Turns are allowed only at zero grade.
  - `path_bend(radius, angle[, transition])` increases the grade by the signed angle, keeping the
    heading. Grades must stay strictly between −89° and 89°. A bend up by 30° followed by a line
    and a bend down by 30° leaves the track level again.
  - Both curves take a positive radius R and a nonzero angle of at most 360° in magnitude. For
    an absolute angle a in radians, the default is a circular arc of length R·a. Giving a
    transition length t (0 ≤ t ≤ R·a) adds a clothoid at **each** end. Curvature grows linearly
    from zero to 1/R over the first t and falls to zero over the last t. The intervening arc
    has length R·a − t, for an overall length R·a + t and the same final direction. The end
    point moves when t changes.
  - The segment tuples contain length or radius, turn angle, bend angle and transition length.
    Invalid combinations are `E0528`.
  - Lines and arcs are **exact**: a sweep along them has true planes, cylinders and tori, in the
    STEP file too. Only a transition is approximated, by a cubic spline through points of the
    true clothoid (off by at most about 4e-7 of its radius). +Z is up all along. Reuse the same path for
    the sweep, rack and travel checks.

  ```datum
  let p = segment_path((10mm, 20mm, 30mm), -90deg, [
      path_line(25mm), path_turn(100mm, 90deg, 20mm), path_line(25mm),
      path_bend(120mm, 30deg, 15mm), path_line(200mm),
      path_bend(120mm, -30deg, 15mm), path_line(25mm)
  ]);
  ```
- `point_path(points, up)` / `closed_point_path(points, up)` build a **free 3D `Path`** — a smooth
  spine (a C2 cubic B-spline) that passes **exactly through** each authored `(x, y, z)` point, in
  order: open, or a closed loop whose last point joins the first smoothly (do **not** repeat the
  first point at the end). The points are FEATURE-LOCAL coordinates in the part's own modeling
  frame — like a `polygon_profile`'s outline or a `cut` tool's `move` — never a part's position in
  an assembly. Build them with a list comprehension (§6.1). `up` keeps a swept profile
  **upright**: one unit-less direction `(x, y, z)` for the whole path (`(0, 0, 1)` for a track in
  the XY plane), or a list with **one direction per point** (same count and order), blended
  smoothly between the points — for a path that turns **vertical** (a tower climb) or banks. A
  direction need not be unit length; bare numbers are fine (`(0, 0, 1)`, `(-sin(a), 0, cos(a))`).
  Validated at the call (`datum check`), `E0494` for: fewer than 2 points (closed: 3) or more than
  **10000**; two consecutive points closer than 1e-4 mm (incl. a loop repeating its first point);
  a closed loop whose points are all collinear; a zero `up`; a per-point `up` list whose length
  differs from the point count; two consecutive `up`s more than 90° apart. Each call spends one
  step of fuel per point (and per-point `up`) it stores, so a loop of big paths ends in `E0300`.
- `sweep(profile, path)` **drags** a `Profile` along a curved `Path` — a pipe/elbow/spring. The arc
  is a true circular-arc edge (Pappus-correct swept volume). A self-intersecting sweep (the path
  bends tighter than the section) → `E0443`. Example:
  `sweep(circle_profile(3.0mm), helix_path(20.0mm, 8.0mm, 5))` — a spring.
  - **Along a helix** the profile is the helix's **axial section**, drawn like a `revolve_profile`
    section or a thread profile on a drawing: its local `+X` points radially **outward** from the
    helix axis, its local `+Y` along the axis (`+Z`), its origin ON the helix. The helix runs about
    the axis through `(-radius, 0, 0)` parallel to `+Z`, starts at the origin (so local `+X` is world
    `+X` there) and turns counter-clockwise seen from above while rising — a RIGHT-hand thread. Every
    section stays in the plane through the axis, so the solid is the profile screwed along the axis:
    its volume is exactly area × 2π · (centroid radius) × turns. The spine is an exact helix, so a
    thread exports lean and booleans on it stay fast. A screw thread is a V profile on a core:
    `fuse(core, move(sweep(polygon_profile([(0mm, -0.45mm), (0.6mm, -0.06mm), (0.6mm, 0.06mm),
    (0mm, 0.45mm)]), helix_path(2.4mm, 1mm, 8)), 2.4mm, 0mm, 0mm))` — the `move` puts the axis on
    `Z`; cut the same ridge (+ the core hole) from a part for the internal thread. A profile that
    reaches the axis (local `x ≤ -radius`) or is taller along the axis than one `pitch` (each turn
    would run into the next) → `E0443`.
  - **Along a point path or a `segment_path`** (its `up` is `(0, 0, 1)`) the frame is NOT Frenet: the profile's origin rides the spine, its local
    `+Z` along the tangent (each section is perpendicular to the path) and its local `+Y` along the
    `up` in force there (minus its along-path part); local `+X` is `Y × Z` (to the LEFT of travel for
    an upward `up`). It never twists or flips at inflections or on straights. A closed path gives a
    closed tube (no end caps); for a section centred on the spine the volume is `A·L` (Pappus). The
    kernel rejects, with the place named: the path running (within 1°) **along `up`** — a fixed
    `(0, 0, 1)` cannot frame a vertical climb; give one `up` per point turning with it — or a
    per-point `up` blend that collapses (`E0495`); the sweep **folding** on itself (a bend tighter
    than the profile reaches), two stretches **touching / overlapping**, or a spine **cusp** (the
    points double back) (`E0496`); any other kernel failure `E0443`. These fire at
    build/verify/export, not `check`. Example — the conveyor's closed track:

    ```datum
    fn track() -> Solid {
        let n = 48;
        let pts = [(60.0mm * cos(i * 360deg / n), 30.0mm * sin(i * 360deg / n), 0.0mm) for i in 0..n];
        return sweep(rounded_rect_profile(8.0mm, 4.0mm, 1.0mm), closed_point_path(pts, (0, 0, 1)));
    }
    ```
- **Path frames** — placing parts ALONG a path so they fit what is swept along it. The **path
  frame** at arc length `s` (mm along the spine, `0` at its start) is EXACTLY the frame `sweep`
  seats a profile in there: on a point path or a `segment_path` its origin is on the spine, local `+Z` along the
  tangent, local `+Y` along the `up` in force there (minus its along-path part), local `+X =
  Y × Z`; on an `arc_path` the same (the section turns about the arc's `+Y` axis); on a
  `helix_path` the helix's axial section (local `+X` radially out, `+Y` along the axis). A part
  placed in it coincides with a sweep of the same section at that `s` (measured: the swept wall
  lies within the kernel's 1e-4 mm sweep tolerance of the frame-placed section,
  `datum-occt/tests/path_frame.rs`), so a carriage placed with `on_path` fits the guide swept
  along the same path by construction. Computed WITHOUT the kernel (the same spine and `up`
  blend as the sweep), so these work in `datum check`. A query outside the path is `E0520`, a
  path whose upright frame is undefined there `E0521`.
  - `path_point(path, s[, offset])` returns the spine point at arc length `s` as three lengths.
    An optional local `(x, y, z)` offset follows the same frame as `on_path`. For example,
    `let (x, y, rise) = path_point(p, path_length(p));` gives the end position and total rise
    of a path that starts at z = 0.
  - `path_length(path) -> Length` — the spine's arc length (point paths: within 1e-7 mm).
  - `sub_path(path, from, to) -> Path` — the stretch `from ≤ s ≤ to` of a point path or a `segment_path`: the SAME
    spine and `up` field (not a re-fitted curve), so `sweep(profile, sub_path(p, a, b))` is
    exactly that stretch of `sweep(profile, p)` (capped at both ends) and its frames are the
    base's (its own `s` starts at `0` at `from`). On a closed path `from` wraps and `to` may run
    up to one lap past it, across the seam (a stretch of such a stretch too). An arc / helix (build the angle or turns you need),
    a range off the path or shorter than 0.001 mm is `E0520`. Sweep it with `sweep` only
    (`sweep_sections` along it is `E0520`). Its frames are the base's, built once: a `sub_path`
    costs one step of fuel however many points its base has.
  - `on_path(solid, path, s) -> Solid` — `solid` rigidly placed with ITS OWN frame (origin, `X`,
    `Y`, `Z`) onto the path frame at `s`: build the part as if the path ran along `+Z` through the
    origin with `+Y` up, and `on_path` puts it there (a `rotate` + `move`). An open path needs `0
    ≤ s ≤ path_length(path)` (`E0520`); a closed one wraps any `s`.
  - `trace_path(path, (x, y, z), s0, s1) -> Path` — the line the frame-fixed point `(x, y, z)`
    (`x`, `y` in the profile plane, `z` along the tangent) traces as the frame runs from `s0` to
    `s1`, as an open point path through points ON that line, dense enough (at most 10000 points)
    that its spline stays within 0.001 mm of the true line. Its per-point `up` is the moving
    frame's `+Y`, so a profile swept along it stays upright the same way (a rail, a groove or a
    cable run beside the track). A point the frame turns about (its line stalls) or a line that
    needs more than 10000 points is `E0522`.
  - `path_stations(path, (x, y, z), pitch, s0, s1) -> [Length]` — the spine arc lengths `s_k`,
    from `s_0 = s0` up to `s1`, at which the frame-fixed point has advanced EXACTLY `k · pitch`
    along its own line (its true arc length — not the chord, not the spine length): on a curve a
    point on the inside of the bend runs shorter than the spine, on the outside longer. Space
    cleats or sleepers by where they actually stand: `[on_path(cleat, p, s) for s in
    path_stations(p, (0mm, 12mm, 0mm), 25mm, 0mm, path_length(p))]`. A non-positive pitch is
    `E0520`; more than 10000 stations or a stalling line `E0522`. FUEL: one step per station (per
    stored point of a `trace_path`), plus one per 32 frames a query evaluates (about one more per
    station); the first query of a path pays one step per point of it (its frames are built
    once per path; a `segment_path` pays for its own at the call, one step per line and arc and
    one per point of a transition). A `rack_along` costs about ten steps per tooth, an `on_path` a few.
  - `rolling_stations(path, (x, y, z), pitch, s0, s1) -> [Length]` — the same, spaced by the
    point's ROLLING ADVANCE `λ(s) = ∫ (dq/ds · z(s)) ds`: its velocity projected on the frame's
    own `+Z` (the frame-fixed tangential direction there). That is how far a gear CARRIED in the
    frame (its axis and its line of centres in the profile plane, its pitch point at `(x, y,
    z)`) rolls without slipping on a rack laid along the point's line — not the line's true
    length: on a climbing turn with a fixed `up` the frame twists, and the point picks up
    sideways and axial motion that does not roll the gear (on a ramp the true length runs
    0.6 %, locally 8 %, ahead: more than half a tooth over its length). The tooth stations of
    `rack_along`; put a carriage that carries a pinion at one of them (with a gap of the pinion
    facing the rack) and it meshes. Same limits and fuel as `path_stations`.
  - `rack_along(path, module, pressure_angle, width, (x, y[, z]), (dx, dy), s0, s1[, backing[, backlash]])
    -> Solid` — a toothed rack along the path that meshes with `spur_gear(module, teeth,
    pressure_angle, width)` (the same ISO 53 basic rack: addendum `module`, dedendum `1.25 ·
    module`, tooth thickness `π · module / 2` on the pitch line, flanks at the pressure angle,
    no backlash unless `backlash` is given: every gap that much wider at the pitch line, the teeth as much thinner, centred on their stations — `0` … `π · module / 4`, else `E0523`; `rack_drive`'s phase check allows it). Its PITCH LINE is the line of the frame-fixed point `(x, y, z)` (`z`, default
    `0`, along the frame's tangent: a pinion carried `z` ahead of the carriage's reference
    station; its band is then the profile-plane band swept `z` further along — exact on a
    straight stretch, and where the frame turns too much over `z` for the band to hold every
    gap (a gap off it, or turned from it, by more than three quarters of the 0.1 · module the
    gaps reach past it) the rack is `E0524` at that `s`: keep `z = 0` there, the carriage's
    reference station at the pinion); its teeth point along the profile-plane direction `(dx, dy)` and
    its face `width` runs across it (the in-plane perpendicular). A tooth is centred at `s0`,
    the next ones at `rolling_stations(path, (x, y, z), π · module, s0, s1)` — spaced by how far
    a pinion carried in the moving frame ROLLS, so a `rack_drive` pinion stays in phase over
    the whole path — each tooth and gap set in the moving frame at its station. Built ROBUSTLY: one band (from `backing` behind the root line to the
    tip line, default `1.25 · module + 2mm`) swept along the `sub_path` the rack covers — from
    the middle of the gap before the first tooth to the middle of the gap after the last (an open
    path's end cuts it short; that end gap is carried straight on) — and every tooth GAP cut
    from it in ONE boolean (disjoint gap prisms reaching past the tip line and both width faces,
    so no face is coplanar; a rack all round a loop that closes within 0.001 mm is one ring, its
    first and last gap the same; one that closes with more room keeps its band's two ends in that
    gap, and each end gap cuts its own side of it). Fuse the band into a wall it sits in. Not along an `arc_path` or
    `helix_path` (`E0520`); a bad module, pressure angle (`0° … 32.1°`), width, direction or
    backing is `E0523`; a curve too tight for the tooth form — two gaps leaving less than
    `0.1 · module` of tooth between them, or the band reaching past a bend's centre — is
    `E0524` naming the `s` where it happens.

    ```datum
    // the carriage rides the channel swept along `path`; the rack on its left wall
    let wall = sweep(channel_section(), path);
    let rack = rack_along(path, 1.0mm, 20deg, 5.0mm, (-20.75mm, 34.0mm), (1, 0), 5.0mm, 280.0mm);
    let carriage = on_path(carriage_block(), path, 120.0mm);
    ```
- `loft(profiles, height, axis)` **blends** between 2+ `Profile`s placed evenly along `axis` (`+Z`)
  over `height` — a square-to-round transition. Fewer than 2 (or more than the **256**-section cap,
  the runaway guard) → `E0442`; height **positive** (`E0441`); incompatible sections → `E0443`.
  Sections are blended outline-to-outline; sections with the **same corner structure** (the same
  point count / builder, the same ops) blend corner-to-corner in order, so author them starting
  from the corresponding corner. Mixed structures are matched by the kernel (may twist).
  Example: `loft([rect_profile(40.0mm, 20.0mm), circle_profile(15.0mm)], 30.0mm, datum_z())`.
- `stitch(patches: [Surface]) -> Solid` sews 2–256 patches along coincident boundary
  curves (1e-6 mm sewing tolerance), closes their shell, and orients it outward. Shared
  edges can meet at a deliberate crease. The result must contain every supplied patch,
  form one closed manifold shell, and pass the kernel's solid and self-intersection
  checks. An open seam, extra patch, or disconnected shell is `E0513`. Fusion export
  sews the sheet bodies with a native Stitch feature at the same tolerance.
  For a smooth join between two bicubic Bézier patches, give them the same four
  boundary poles in corresponding order. For each boundary pole B, choose the
  adjacent control poles A and C on opposite sides so that C − B = B − A.
  This matches the cross-boundary derivatives as well as positions. Stitching
  alone also accepts a crease.
- `thicken(patch: Surface, distance: Length) -> Solid` offsets a patch by a signed distance
  along its normal and closes the perimeter to form a solid. The positive normal is
  the cross product of increasing column and row directions. A negative length grows
  material on the other side. Zero distance or an invalid result is `E0514`.
  For example, `thicken(surface_patch([[(0mm,0mm,0mm), (10mm,0mm,0mm)],
  [(0mm,8mm,0mm), (10mm,8mm,0mm)]]), 2mm)` makes a 10 × 8 × 2 mm slab above XY.
  Fusion export emits a native one-sided Thicken feature with a signed thickness expression.
- `sweep_sections(profiles: [Profile], path: Path) -> Solid` sweeps between successive
  sections along the spine (not along a `segment_path`, which has no points: `E0442`). Supply 2–256 compatible closed profiles. On a point path, profile
  `i` lies at point `i` in its tangent/up frame, including a per-point bank. On an arc or
  helix the stations are equally spaced in angle. A partial arc and a helix include both
  endpoints. A full-turn arc with `n` sections puts them at `360deg * i / n`. Closed paths
  join the final section back to the first. Each span uses a separate guided pipe so a
  change in taper can form a crease at a station. A helix uses the same radial/axial frame
  and section clearance rules as `sweep`. On a point path, both endpoint profiles must
  clear the inside bend throughout their span. This conservative check can reject a taper
  that would fit at its local width. Add a smaller station near the bend or increase its
  radius. Fusion exports the result as a frozen body.
  Example: `sweep_sections([circle_profile(8mm), ellipse_profile(12mm, 6mm),
  circle_profile(5mm)], arc_path(40mm, 90deg))`.
- `loft_sections([(profile, (x, y, z), (rx, ry, rz)), …]) -> Solid` blends profiles through
  independently placed section planes in list order. Each profile starts in XY. The angles turn
  the outline about the fixed part-local X axis, then Y, then Z, through the origin. The three
  lengths then translate it to the section origin. Sections may tilt and be spaced unevenly.
  The fit between stations is at most cubic. When every outline has the same number of
  edges, the loft preserves their order. For spline sections, start at corresponding
  landmarks and keep their winding consistent. With unequal edge counts the kernel
  subdivides and matches the outlines.
  For example, an offset transition ending on a tilted plane:
  `loft_sections([(rect_profile(24mm, 12mm), (0mm, 0mm, 0mm), (0deg, 0deg, 0deg)), (circle_profile(14mm), (8mm, 0mm, 30mm), (0deg, 15deg, 0deg))])`.
  Supply 2–256 sections (`E0442`). Incompatible sections, invalid solids and detected
  self-intersections fail during geometry build (`E0443`). Parametric Fusion export uses
  a frozen body for this operation.
- `linear_pattern(solid, count, spacing, axis)` makes a **compound** of `count` copies of `solid`,
  copy `k` translated `k·spacing` along `axis` (`+Z`) — a row. It is a compound (never a boolean
  fuse), robust even when copies touch; `count == 1` is just the base. `count >= 1` (`E0423`),
  `spacing` **positive** (`E0424`). Example: `linear_pattern(peg, 5, 10.0mm, axis)`.
- `circular_pattern(solid, count, radius, axis)` makes a **bolt circle**: a compound of `count`
  copies of `solid` spaced evenly around a full circle of `radius` centred on `axis` (`+Z`), copy
  `k` at angle `k·2π/count`. `count >= 1` (`E0425`), `radius` **positive** (`E0426`). Example:
  `circular_pattern(boss, 6, 25.0mm, axis)`.
- Both patterns cap the copy count at **10000** (`E0431`): the fuel limiter bounds evaluation
  steps, not the un-fuelled geometry lowering, so a runaway count is rejected before the loop.

**Boolean composition.** `union` **groups** solids into a separable compound; `fuse`
**welds** them into one solid; `cut` **subtracts** one from another.

- `union(a, …)` (variadic, **min 1**) groups 1+ `Solid`s into one anonymous `Solid` **compound** (members stay separable — use `fuse` to weld them into one body).
- `cut(base, tool)` is the general **boolean difference** `base − tool`: the `Solid` `base` with the
  `Solid` `tool` removed. Unlike `bore_hole` (a coaxial round hole on the `+Z` axis at the origin),
  the `tool` may be **`move`d** or **`rotate`d** anywhere, so `cut` carves **off-center** holes, slots,
  and recesses — `cut(plate, move(cylinder(8.0mm, 10.0mm, datum_z()), 10.0mm, 10.0mm, 0mm))` drills a
  hole at `(10, 10)`, which `bore_hole` cannot do (an off-axis blank is `E0465`). The result has
  **<** the base's volume (it must remove material). A `tool` that fully **contains** the `base`
  removes everything, leaving a null body — a hard error `E0467` (never a silent empty solid); a `tool`
  that **misses** the `base` removes nothing — a hard error `E0468` (never a silent no-op), told by what
  the two share, so a small hole in a large base is a cut like any other. Example:
  `cut(box(60.0mm, 40.0mm, 10.0mm), move(box(40.0mm, 12.0mm, 6.0mm), 10.0mm, 14.0mm, 4.0mm))` — a
  slotted plate (see `examples/cut_slot.datum`).

**Design-around-bought-parts (Pillar 5).** The next two builders size and ramp a pocket to an
**imported** part's *measured* mate feature (§8.3, `.mate_*`) — you design *packaging* (a tray,
socket, fixture) that accepts a foreign part with a **compiler-verified** fit, never typing the
foreign part's size (it is a fact of the file). They reuse the existing chamfer + cut + fit-class
+ obligation machinery — no new kernel op.

- `pocket_to_fit(base, mate, fit)` cuts a pocket in `base`, sized from the imported part's
  **measured** mate Ø (resolved off `mate`, a `.mate_*` FaceSet) plus the ISO `fit` class's
  clearance band (`fit.rs`). The pocket is the **`H7` datum hole**; you name a **shaft** class
  (`g6`/`f7` running clearance, `k6` transition, `p6`/`s6` press) — a second hole is `E0452`. A
  pocket past the base wall is `E0456`. `pocket_to_fit` **auto-emits** an `interference(pocket,
  part) <= 0` gate + a `clearance(pocket, part) >= 0` companion, so the fit is *measured* against
  the real B-rep at `verify`/`build`, never hoped.
- `insertion_bevel(pocket, mouth, mate, clearance, lead_in, fit)` adds a **lead-in chamfer** on
  the pocket `mouth` edge (pass `pocket.edge_top`; the circular rim is synthesized from the pocket
  geometry, §8.3) so the part self-guides on insertion. The chamfer
  **setback is derived** from `clearance` + `lead_in` (not authored raw) and lowers to the
  existing `chamfer_edges` node. `lead_in` **positive** and shorter than the engagement depth
  (`E0453`); `clearance` **positive** and under `lead_in` (`E0454`); a derived setback too large
  for the mouth → `E0455`. Example (the full §3.5 packaging flow):

  ```datum
  import_geometry plug "vendor/plug.step";          // a bought Ø12 cylindrical plug
  fn main() {
      process fdm;
      let tray   = box(60.0mm, 40.0mm, 25.0mm);                          // a solid cradle block
      let pocket = pocket_to_fit(tray, plug.mate_outer, g6);             // Ø DERIVED from the measured plug
      let cradle = insertion_bevel(pocket, pocket.edge_top, plug.mate_outer,
                                   0.15mm, 3.0mm, g6);                    // a 3mm lead-in ramp
      emit assembly(cradle);   // auto-emits clearance/interference; verified against the real B-rep
  }
  ```
- `insertion_channel(base, insert, entry_face, depth, clearance)` carves a **swept clearance channel** into
  `base` so a complex foreign `insert` can SLIDE along the entry face's outward normal to its seated `depth`,
  clearing any of the base's material that lies in its straight-line path. Use it (not `pocket_to_fit`) when
  the insert is **non-round** or **re-entrant** (a waisted spool, a stepped/undercut body) and must
  **slide past** path-blocking material: a plain pocket leaves a mouth the insert's widest leading section
  cannot pass — it is **trapped** — whereas the channel carves the union of the insert's silhouette along the
  whole travel, a tunnel at least as wide as the widest section everywhere.
  - **The insertion axis is DERIVED, never an argument.** `entry_face` is a `.face_*` FaceSet **on the base**;
    the axis is that face's outward normal. There is **no raw `Axis` argument** — you name a face, the
    direction follows. v1 derives the axis from an **axis-aligned box face** only: a non-box base (or angled
    face) is `E0461`, an unknown tag is `E0460`.
  - **Direct clearance is primary.** `clearance` is a `Length` — the radial running gap carved around the
    seated insert (a few tenths of a mm). A non-positive/degenerate clearance, or a kernel offset/sweep/cut
    failure, is `E0459`.
  - **The fit form is round-only.** `insertion_channel_fit(base, insert, entry_face, depth, fit)` reads the
    radial clearance from an ISO **`fit` class** (against the insert's measured `Outer` mate Ø) instead of a
    raw length — for a **round-dominant** insert. An interference/transition fit (no positive clearance) is
    `E0463`; name a clearance shaft class (`g6`/`f7`).
  - **The through variant** `insertion_channel_through(…)` is identical but allows the channel to **breach the
    far wall** (an intentional open-bottom channel); the plain form rejects a seat deeper than the body along
    the entry normal as `E0462`.
  - **The insert must be STEP** (analytic) — an STL mesh has no reliable offset/sweep and is `E0463`.
  - **Compiler-verified, not hoped.** Unlike `pocket_to_fit`/`insertion_bevel` (which emit obligations), the
    channel is verified **directly by `datum assembly`**: it rebuilds the carved channel (the same derivation
    the lowering uses), sweeps the seated insert down the entry normal against the carved body, and confirms a
    clean path + a ~0 seat overlap. A channel that does not clear its insert HARD-FAILS (`datum assembly`
    exits nonzero); an unmeasured one (no kernel) is a soft fail, never a silent pass. v1 limits: box base /
    axis-aligned entry face / STEP insert; clearing a non-box body's undercut and centroid-seating are
    documented follow-ups.
  ```datum
  import_geometry widget "vendor/widget.step";       // a re-entrant spool a pocket would trap
  fn main() {
      process fdm;
      let block  = box(60.0mm, 40.0mm, 30.0mm);
      let carved = insertion_channel(block, widget, block.face_top, 20.0mm, 0.3mm);  // axis = +Z (top normal)
      emit assembly(carved);   // datum assembly sweeps + verifies the channel clears the spool
  }
  ```
- `spur_gear`/`helical_gear` extrude a real involute tooth profile (ISO 53 full-depth:
  addendum = module, dedendum = 1.25·module, tip radius = module·(teeth+2)/2). A non-zero helix
  angle twists the extrusion. Drill the bore with `bore_hole`; the pitch diameter (module·teeth)
  is what `center_distance`/`mesh` read.
- `printed_thread(d, pitch, length)` / `printed_thread_hole(d, pitch, depth)` build a **3D-printed
  (FDM) metric thread pair** with clearances taken from tested printable threads (M5×0.8 … M12×1.75).
  Both are the ISO 68-1 external profile (crest flat P/8, root radius H/6, minor d3) scaled
  radially. The hole cutter by a factor that falls with the size: 1.100 (M5), 1.083 (M6), 1.075
  (M10) and 1.070 (M12) — the tested cutters — linear in between (M8: 1.079), 1.07 above M12. (The
  tested M8 cutter, 1.060, is tighter than both neighbours and not used.) The screw: ISO × 0.9 (Ø5.4) for M6 and M7 (the
  tested printed screw), the plain ISO profile from M8 on. Flank gap (measured with `datum inspect
  --thread`, the screw centred): 0.24 mm (printed M6 screw), 0.13 mm (M8), 0.16 mm (M10), 0.18 mm
  (M12), 0.24 mm (M16). A screw below M6 is not printable and a hole below M5 untested (`E0499`);
  a design whose process is not `fdm` gets `E0499` too. Because the hole cutter scales the WHOLE
  radius, a FINE pitch opens the hole's minor bore past the screw crest: both builders require a
  radial engagement — the crest of the screw it may meet minus the hole's minor bore — of at least
  0.1 mm, else `E0499` naming the engagement and suggesting only pitches that engage (the ISO coarse
  pitch where it does). `printed_thread` judges its own crest (M6×1 +0.115 mm and M8×1 +0.346 mm
  pass; M6×0.75 −0.051, M7×1 +0.030, M16×1 +0.096, M20×1 −0.044 and M30×1.5 −0.065 are refused);
  `printed_thread_hole` alone a bought ISO screw (crest `d/2`: M7×1 +0.380 and M6×0.75 +0.249
  pass, M6×0.5 +0.083 and from M8 the same sizes as the screw are refused); `screw(hole, thread)`
  judges the printed pair with the printed crest again. A `printed_thread_hole` shallower than its
  own entry chamfer (major minus minor radius: 0.664 mm at M6×1) is `E0499` too. Both run along `+Z` from `z = 0`: the screw to `length`, its end chamfered 45° so the
  thread fades in; the hole cutter to `depth` (flat bottom) with a 45° entry chamfer from its major
  diameter to its minor bore at `z = 0` (it never widens the hole, so a shoulder still bears on the face) and its thread continued one pitch outside the entry. `cut` the hole cutter from a part
  (`move`/`rotate` it into place; a depth past the far face makes a through hole). A screw placed at
  its hole cutter's origin sits centred in the hole (same helix phase). Right-hand only; give the
  ISO pitch (coarse: M3 0.5, M4 0.7, M5 0.8, M6 1, M8 1.25, M10 1.5, M12 1.75). Impossible
  dimensions are `E0499`. Example: `cut(block, move(printed_thread_hole(6mm, 1mm, 6mm), 0mm, 0mm,
  -1mm))` and `fuse(head, move(printed_thread(6mm, 1mm, 10mm), 0mm, 0mm, 4mm))`.
  **Clearance (optional 4th argument, a `Length`, default `0mm`).** The tested clearances come from
  one printer; `printed_thread(d, pitch, length, c)` / `printed_thread_hole(d, pitch, depth, c)`
  changes the FLANK GAP against the tested thread for another printer (or print orientation):
  this piece's flanks move `c` along their normal away from the partner — positive looser, negative
  tighter; a screw with `a` and a hole with `b` have a flank gap about `a + b` wider than the tested
  pair (measured with `datum inspect --thread`, M6 × 1: the tested printed pair 0.243 mm; the screw
  at −0.05 mm 0.193 mm; the hole at −0.05 / +0.05 mm 0.186 / 0.300 mm). The whole profile is
  shifted RADIALLY (the screw inward, the hole outward, by `c / sin α` with α the flank's angle to
  the radial — `2c` for the plain ISO flank; the diameters change by about `4c`), like an ISO 965
  tolerance position; the groove's shape, the helix phase and the chamfers stay. So a looser piece
  also ENGAGES less, and the engagement rule above judges the shifted radii: a piece alone against
  the tested partner (the printed M6 screw engages the tested hole by only 0.115 mm, so it cannot
  be looser than +0.008 mm; an M6 hole alone, judged with a bought screw, up to +0.148 mm), and
  `screw(hole, thread)` the pair with both clearances (`E0499` names the largest clearance that
  still engages). `|c|` is at most a quarter of the pitch (`E0499`). `0mm` (or no 4th argument) is
  the tested thread, bit for bit. Example: a hole 0.05 mm tighter for a print where the tested one
  came out loose: `printed_thread_hole(6mm, 1mm, 6mm, -0.05mm)`.
  **Printer calibration.** A design built with a printer calibration ([§11.4](#114-printer-calibration-printed-threads))
  gives every call WITHOUT the 4th argument the clearance measured for its size, piece and print
  orientation; a written 4th argument (also `0mm`) always wins.
  **ISO basis: `printed_thread_iso(d, pitch, length[, c])` / `printed_thread_hole_iso(d, pitch,
  depth[, c])`.** The same builders on the ISO 68-1 BASIC thread instead of the tested one: the
  screw the basic external profile at scale 1 (crest `d`, root rounded down to `d3`), the hole cut
  by the basic profile at scale 1 (root `D = d`, its crest FLAT on the minor diameter `D1 = d −
  1.0825 P`, where the flank meets the screw's root arc) — a screw and a hole of clearance 0 have
  NO flank gap. `c` (default `0mm`) moves each piece's flanks `c` along their normal exactly as
  above (`2c` radially). The size, pitch, `|c| ≤ P/4` and engagement rules are the same (`E0499`,
  the engagement of an ISO pair of clearance 0 is `5/8 H`). These calls name their basis and are
  never calibrated (a printer calibrated on the ISO basis builds the plain calls on it,
  [§11.4](#114-printer-calibration-printed-threads)); a coupon of an ISO-basis printer uses them.
  Example: `printed_thread_iso(6mm, 1mm, 10mm, 0.05mm)`.
  **CAD exchange files.** Whatever the source says, a STEP (`build -o x.step`, every STEP of
  `export`, `assembly -o`) and the Fusion export carry the ISO basic thread of clearance 0 by
  default — the printer's fit is not the part's, and a STEP may be machined — STL and 3MF always
  the printed geometry; `--printed-threads` writes the printed geometry into STEP / Fusion too
  ([§11.4](#114-printer-calibration-printed-threads)). Every check runs on the printed geometry.
- **`union` combines** solids into one anonymous `Solid` as a **compound** of separable members
  (they stay distinct — many bodies, many colors); **`fuse` welds** solids into ONE connected body
  (one solid, one color). **`assembly` composes** members into a hierarchical `Part` whose member
  positions are **derived from the connector graph** (`connect`/`bolt`/`mesh` declared in the same
  scope), never written as coordinates. Members of an `assembly` stay distinct. A purchased
  `StandardPart` joins via `bolt`/`connect`, not as a direct `assembly` member (a direct
  `StandardPart` member is `E0314`).
- `union`, `fuse`, and `assembly` all accept the `..list` spread for their variadic slot.

### 8.2 Measurement / interface accessors

| Builtin | Signature | Returns | Notes |
|---|---|---|---|
| `mesh(part)` | `(Solid)` | `Face` | the `GearMesh` interface on the part (`E0311` if none provided) |
| `center_distance(a, b)` | `(Solid, Solid)` | `Length` | `E0312` if no derivable pitch diameter |
| `clearance(a, b)` | `(Solid, Solid)` | `Length` | **only inside `obligation(...)`** — direct use is `E0313` |
| `interference(a, b)` | `(Solid, Solid)` | `Count` | the volume (mm³) `a` and `b` share — solid by solid for compounds; same restriction as `clearance` (`E0313`) |
| `interference(x)` | `(Solid)` | `Count` | the volume (mm³) the distinct SOLIDS of `x` (an STL member: the solid its mesh bounds, §3.5) share with ONE ANOTHER, every pair checked (a touching contact shares none): `obligation(interference(machine) <= 0.0, fdm)` proves no two parts of an assembled layout interpenetrate. A failing verdict names the largest overlapping pairs by their union member names (`schrauben/schraubensatz 3/gelenkschraube_2 <-> joch: 0.8mm³ at (x, y, z)`). Same restriction as `clearance` (`E0313`) |
| `volume(part)` | `(Part)` | `Volume` | the EXACT kernel volume (mm³), what the solids of one part share counted once; an assembly sums its parts — same restriction as `clearance` (`E0313`) |
| `mass(part)` | `(Part)` | `Mass` | Σ density × volume over the leaf members, each with its RESOLVED material (none → `E0709`; datum never assumes one), what the solids of one part share counted once (below) — `E0313` outside an obligation |
| `weight(part)` | `(Part)` | `Force` | `mass(part) × standard_gravity()`, in N — `E0313` outside an obligation |
| `spring_force(site)` | `(SpringSite)` | `Force` | axial force at the applicable emitted poses, inside `obligation` (§9.6) |
| `wire_tensile_strength(wire, d)` | `(Material, Length)` | `Stress` | tabulated tensile minimum for round spring wire (§9.6) |
| `standard_gravity()` | `()` | `mm/s²` | the constant g₀ = 9.80665 m/s² (exact) = 9806.65 mm/s²; usable anywhere (`mass × g₀` is a `Force`) |

`mesh`'s `Face` result is what `connect` consumes.

**Physical properties (`volume` / `mass` / `weight`).** The evaluator has no geometry kernel, so,
like `clearance`, they are MEASURED on the built geometry: write them in an obligation, which
`build` / `verify` / `export` discharge against the exact kernel volume of every leaf member of
the part (lowered on its own; structurally identical members are measured once). The predicate
is ONE metric call — optionally scaled by a constant (`2 * weight(chain)`,
`2 * standard_gravity() * mass(chain)`, `volume(a) / 2`) — compared with a constant (any
expression that evaluates to a number, e.g. `core::chain_hold()`):

```datum
let hold = 26N;                                     // the joint's required hold
obligation(2 * weight(chain) <= hold, fdm);         // PROVEN: the hold carries twice the chain
obligation(weight(link) <= 0.2N, fdm);              // a link of at most ≈ 20 g
```

A sum of separate parts is one `assembly(...)` of them: each keeps its whole volume. A solid the
assembly names twice is one part and counts once. To these metrics a `union(...)` is ONE part, and so is an import or a pattern: where
its solids overlap, what they share counts once, and the report names the pairs. Members that
connectors place stand as in the emitted deliverables that hold ALL of them in one union, or, if none
does, as the measured part itself places them; where two deliverables place them differently, both
count. The part, or each member of a `union(...)` that nobody emits, has to be emitted, as for a
`clearance` (§9): of a blank an upper bound can only pass and a lower one only fail, and the `mass` or
`weight` of a part that nobody emits is INDETERMINATE. Where a deliverable sets the members of such a union apart, only what is
so whatever they share is told.

Whatever the solids share, they hold together no more than all of them added up, and no less than
the largest one. An obligation that both of these decide alike needs no more, and the report gives the
two (`whatever its solids share`). Else what each two of them share is measured. That gives one
number, except where

- three solids may share one place, or two of different materials overlap;
- two overlap by less than 0.001 mm;
- the kernel gets it wrong, which solids nearly in one place or two rings above each other can make
  it do. Its answer is held against a second measurement, made without a boolean, and what is shared
  is taken to lie between the two;
- the kernel would take minutes: a round mesh whose end faces are thousands of long triangles, where it
  meets a body with a curved face. What they share is told by the triangles of both then, give or take
  what lies between those and the curved faces (some hundredths of a mm³ for a pin of 12 mm);
- what two share cannot be measured at all: a mesh with a cavity that a body with a curved face touches
  or enters (one in the cavity, or beside the mesh, shares nothing). Supply it as STEP then.

Then the volume lies between two bounds, both reported, and an obligation that they do not decide is
INDETERMINATE. `interference`, `clearance` and the collision, insertion and motion checks do not measure
twice, but the kernel's answer has to agree with the places where the faces of the two cross, which are
found without it. Where it cannot be made to, what they share lies between two values as well: `interference`
and `datum assembly` pass or fail only where both of them do, and name the two (an `==` passes where the whole
range meets it). Where one of the two solids is made of triangles
(§3.5) or of plane faces as small, like the flanks of a gear, the answer also has to be what is measured on those
faces; else it is INDETERMINATE. (Solids that enter each other by less than about 0.001 mm may count as touching.)

Without the kernel (the dependency-free stub) every such obligation is INDETERMINATE (exit `3`),
never a number; so is one on

- a part that holds a union below a `move`, whose members connectors place in one emitted deliverable
  and not, or elsewhere, in another;
- an import with an open surface (a sheet, a mesh with a hole), which encloses no volume;
- a mesh with a surface that runs through itself (§3.5);
- a mesh with a surface that faces inwards and is no cavity, or with bodies that overlap beside a
  cavity or at an edge they share (bodies that only touch there are told apart): export them apart,
  or as STEP.

A solid whose surface passes through itself is not noticed: where it does, the volume counts twice.
The determinism band is RELATIVE (one part in a million of the threshold). The mass is that
of the SOLID part: an FDM part printed with sparse infill (`infill < 1`) weighs less, and how much less
datum does not know. It weighs something between what the members of an assembly without sparse infill
hold and that. So an upper bound (`<=` / `<`) passes where the solid part meets it, a lower bound (`>=` /
`>`) FAILS where not even the solid part does, and either is decided where the members without sparse
infill decide it alone. All else is INDETERMINATE (named in the report), never a pass on an overstated
value. Masses report in grams, weights in N.

`reference(…)` geometry (§9.5) in the measured part is not made, also where it is moved, mirrored or copied
after it was marked, and in a design with printed screws or mechanism joints an import is not either. Whether the obligation means it (a carriage has to carry its
workpiece) or not (the field a machine stands on), datum does not know. So `volume`, `mass` and `weight`
are measured without it and with it, the report gives both and names it, and the obligation passes or
fails only where both do; else it is INDETERMINATE. To decide it, ask for the part without its
reference geometry, or for each by itself: a part that is nothing but reference geometry is measured as
any other.

`datum optimize` (`--material`, `--minimize mass`) and the size of a part in the viewer count what solids
share in the same way. Where the volume lies between two bounds, the viewer gives both, and
`optimize` chooses only what holds at either of them; else it says so and ends with exit `3`. So it
does where a part is printed with sparse infill and only its solid mass is over the budget of
`--material`. `--minimize mass` compares the solid parts, whatever their infill. A budget that equals the
mass, to the one part in a million of an `==`, is kept; one that is negative or no finite number is a
usage error (exit `2`).

`--minimize mass` and `--maximize mass` weigh the design at 16 evenly spaced values of the range, those of
them that are feasible, and at both ends of the feasible part of it, and then closer and closer beside the
best of these, to 0.0001 mm or until the mass is the same to one part in a million. If an end is the best,
it is the answer, unless the design is lighter a sixteenth of the way to the next value. The output says at
how many values the design was weighed: a lighter place that lies between two of the 16, neither of them the
best one, is not found, nor is one nearer than that to an end. Where the masses are known only between
two bounds, a value inside the range is the answer only if it is the best wherever between its bounds each
mass lies. An end has to be that against the other end; against the values between them it is enough that it
is the best at either bound.

Two solids that enter each other by less than 0.001 mm share something between nothing and that. Where the
best value is the one at which they just touch, it is the answer although a value beside it might be better
by up to one part in ten thousand.

A value is feasible if `datum verify` passes the design with that value written in: every obligation, joint,
spring and laser-cut plate. Besides, all that it emits can be built. `best known` instead of `optimal`, and
a line `not known: …`, say that a value is INDETERMINATE that would be better, or could be: a mass there may
be known only between two bounds. (Within 0.01 mm of the answer this is not said where nothing but an
obligation too near to its threshold leaves it open.) Where the compiler rejects each of the 16 values that are tried, `optimize`
shows the errors at the lower end of the range; a value between two of them may still compile.

`optimize` checks and weighs what the design emits, and nothing else: all deliverables together, with a
part that several of them hold once. A machine emitted in several poses counts once, as in the export
and the bill of materials, and a bought part (a screw, a nut) only where the design emits nothing else.
`reference(…)` geometry (§9.5) is not printed and never counts, nor does an import in a design with printed
screws or mechanism joints; a design that emits nothing else has no mass (exit `3`). Where there are
several deliverables, or reference geometry, the output names what was weighed and what was not.

### 8.3 Sub-shape tag catalog (Pillar 2)

A `.face_<tag>` / `.edge_<tag>` access (§5.4) names a deterministic set of a solid's faces/edges
by a **construction tag**. The tag set is **finite and per-builder** — defined below. A tag not in
this catalog for the given solid is a localized **`E0434`** at lowering. The universal `all` tag
names every face / every edge.

| Builder | Face tags (`.face_<tag>`) | Edge tags (`.edge_<tag>`) |
|---|---|---|
| `box(x, y, z)` | `top` `bottom` `xmin` `xmax` `ymin` `ymax` `all` | `top` (4 top-rim) `bottom` (4 bottom-rim) `vertical` (4 uprights) `all` (12) |
| `pocket_to_fit(…)` | (inherits the base solid's face tags, e.g. `top` `all`) | `top` — pass it as `insertion_bevel`'s `mouth`; the builder synthesizes the circular pocket-rim edge from the pocket geometry, so any rim tag (`edge_top`) resolves to it `all` |
| `insertion_channel(…)` (+ `_fit` / `_through`) | (inherits the **box base's** face tags: `top` `bottom` `xmin` `xmax` `ymin` `ymax` `all`) — the carved channel adds no new tags; the channel MOUTH is the opening where the swept tunnel meets the named `entry_face` | (inherits the box base's edge tags) |
| any solid | `all` | `all` |

- The face tags name the six planar faces of a box by their outward normal (`top`/`bottom` = ±Z,
  `xmin`/`xmax` = ∓X, `ymin`/`ymax` = ∓Y); the edge tags group its twelve edges into the four
  top-rim, four bottom-rim, and four vertical uprights.
- `edge_between(face_a, face_b)` derives a **single** edge from two adjacent face tags (Approach C)
  — the robust way to name one edge without enumerating an edge tag.
- The catalog currently covers the **box** primitive (and `all` on any solid); it grows per builder
  as deeper modeling lands. Tags surviving a boolean (`union`/`bore_hole`) — *boolean tag
  propagation* — is **deferred**: a reference into a post-boolean solid is a clean `E0434`, a
  documented limitation, never a silent wrong pick.

**Mate-feature tags on an imported solid (`.mate_*`, Pillar 5).** A `.mate_<tag>` access on an
`import_geometry` part (§3.5) names its **mating feature** so a pocket/bevel can be derived
against it. The imported part has no construction history, so these are resolved by a
**deterministic geometric rule** in `datum-core` (max feature area, ε-tie-broken by a canonical
centroid key — never kernel iteration order), so the same part names the same feature across OCCT
versions. The characteristic dimension (plug Ø, across-flats) is **measured** off the resolved
feature at build time — never typed.

| Mate tag | Resolves to | Returns |
|---|---|---|
| `.mate_outer` | the dominant outer cylindrical/prismatic mating envelope (a part that plugs *into* our pocket) | `FaceSet` |
| `.mate_bore` | the dominant inner cylindrical face (a hole the part exposes) | `FaceSet` |
| `.mate_face` | the planar seating face (the flat the part rests on) | `FaceSet` |

A `.mate_*` that names **zero** features is `E0450` (the import analogue of `E0434`); an
**ambiguous** one (two equally-dominant features at the same place) is `E0451`; a `.mate_*` on a
mesh with no clean analytic feature (an **STL** import) is `E0448`. These reuse the same
`SubShapeRef` mechanism as the construction tags above — no new IR type.

### 8.4 Math functions

Pure functions over numbers (no geometry). They work everywhere an expression does — `let`,
parameter **defaults** (`inset: Length = h * tan(draft)`), `require`/`ensure`, loop bodies.

| Builtin | Signature | Returns | Notes |
|---|---|---|---|
| `sin(a)` / `cos(a)` / `tan(a)` | `(Angle)` | `Dimensionless` | `w * sin(7deg)` is a `Length`. `tan` at a pole (`90deg + k·180deg`, `|cos| < 1e-12`) is `E0485` |
| `atan2(y, x)` | `(Length, Length)` | `Angle` | the direction of the vector `(x, y)`, all four quadrants (`atan2(1.0mm, -1.0mm) == 135deg`). `atan2(0mm, 0mm)` is `E0485` |
| `sqrt(x)` | any dimension whose exponents are all even, or a scalar | half the exponents | `sqrt(2)` and `sqrt(ratio)` are `Dimensionless`; `sqrt(Area) → Length` (`sqrt(9mm * 4mm) == 6mm`); `sqrt(mm⁴) → Area`. An odd exponent (`sqrt(4mm)`, `sqrt(20N)`) is `E0100`; a negative argument is `E0485` |
| `asin(x)` / `acos(x)` | `(Dimensionless)` | `Angle` | the inverse of `sin`/`cos`: `acos(3.0mm / 5.0mm)` is an `Angle`. `x` outside `[-1, 1]` is `E0485` (a computed ratio within 1e-12 of ±1 reads as exactly ±1); a dimensioned argument (`asin(1.0mm)`) is `E0100` |
| `hypot(a, b)` | two values of one dimension | that dimension | `sqrt(a² + b²)` without overflow: `hypot(3.0mm, 4.0mm) == 5.0mm` |
| `min(a, b)` / `max(a, b)` | two values of one dimension | that dimension | the smaller / larger: `max(wall, 1.2mm)`. Mixed dimensions (`min(1mm, 2deg)`, `max(1mm, 2)`) are `E0100`; a `Count` and a ratio share the unit-less group (result `Count`, as for `+`) |
| `label(a, b, …)` | `Text`, number, `Length` or `Angle`, one or more | `Text` | the values as one text, numbers with their unit: `label("M", 6, " x ", 20mm)` is `M6 x 20mm` ([§6.4](#64-texts-text)) |

Results are plain `f64` std-library math (deterministic). A wrong dimension or arity is `E0100`.
A user `fn` may **not** reuse a builtin's name (`fn sin(...)`, `fn mirror(...)`) — `E0100` "shadows
the builtin": the builtin always wins at the call site, so such a function could never run.
The exception is the forms added after user programs existed — `label`, `text_profile`, `text_width`, `screw`, `turning`, `pivot`, `slide`,
`rail`, `rest`, `attach`, `reference`, `line_to`, `arc_through`, `outline_profile` and
`sector_profile`. A user function of one of those names takes precedence
over the builtin, inside the module that declares it only (an imported module's own calls stay
the builtin).

### 8.5 Text on parts

`text_profile` sets a text ([§6.4](#64-texts-text)) as a `Profile` of real letters with exact curves.
`extrude` it, then `cut` it into a part (engraved) or `fuse` it onto one (raised).

```datum
let mark = extrude(text_profile("M6", 5mm), 1mm, datum_z());
return cut(box(40mm, 20mm, 4mm), move(mark, 20mm, 10mm, 3.4mm));   // 0.6 mm deep
```

**`text_profile(content, height, …options) -> Profile`** and **`text_width(content, height,
…options) -> Length`** take the text and the letter height by position, everything else by name, in
any order:

| Option | Value | Without it |
|---|---|---|
| `stroke:` | `Length`, the width of the strokes | `height / 7` |
| `font:` | `Font`, a font file of the project ([§3.8](#38-import_font)); not with `stroke:` | the technical lettering |
| `align:` | the word `left`, `center` or `right` (`text_width` has no `align`) | `left` |

An unknown option, one given twice, `font:` with `stroke:`, one without its name
(`text_profile("M6", 5mm, 0.8mm)`) or another word behind `align:` is `E0542`. The word is no name: a
variable called `center` changes nothing.

- **Letters.** The technical lettering has one stroke width and round ends, and the characters `A–Z a–z
  0–9 Ä Ö Ü ä ö ü ß`, every other printable ASCII character and `× ± ° Ø µ`. A font has what its file
  has: `text_profile("M6", 5mm, font: brand)`. A character without a letter is `E0540`, which names it
  and its place; no other font stands in. A text that is empty or has only blanks is `E0540` too, and
  so is `"אב 25"`, whose letters and digits run opposite ways ([§3.8](#38-import_font)).
- **Size.** `height` is the height of a capital letter, 0.1 mm to 10 m. The stroke is a thousandth of the
  height at least, and 0.001 mm; at most a fifth, and a little less for the letters whose openings close
  first (`e` 0.19, `s` 0.18, `@` 0.17). Otherwise `E0543`, which names the limits for this text.
- **Place.** The profile is centred: x on the ink, y on half the height of a capital. A letter below the
  line (`g`) does not move the others, so labels of one size stand on one line. All letters are
  upright in the profile's own plane, read from +Z.
- **Lines.** `\n` starts a new line, 1.75 × `height` below, with a font as far below as the font says. An
  empty line counts, also the last one. The block is centred as a whole: y halfway between the top of
  the first line's capitals and the last baseline.
- **`align`** places the lines of a block. With `left` all lines start flush, with their first letter's
  ink; `center` puts the middles of their ink below each other, `right` the ends. One line is the
  same with all three.
- **Tabs.** `\t` goes on to the next column. A column starts at the same place in every line: at the first
  multiple of 4 × `height` after the longest text before it, counted from where the lines start. A line
  that ends before the column does not count, however long it is. So columns stand below each other with
  `left`, however long the words are; `center` and `right` move each line as a whole.
- **Blanks.** Spaces and tabs before the first letter indent a line with `left`. For `center` and
  `right`, and at the end of a line, they do not count.
- **`text_width`** is the width of the ink of the widest line: exactly the width of the profile. It is
  the same with every `align`, but where blanks indent the widest line: that counts here, and the profile
  is narrower with `center` and `right`. `require(text_width(name, 5mm) <= w - 4mm)` makes sure that a
  label fits.

A text has one outline or more for each letter, so only `extrude` takes it. `offset_profile`,
`fillet_profile`, `revolve`, `sweep`, `sweep_sections`, `loft` and `loft_sections` need one closed
outline and refuse it (`E0545`). The extruded text is a group of separate solids, which every boolean
takes. Every letter costs evaluation fuel, more where letters overlap (`E0300`).

What a text looks like on the finished part is checked: `W0540` where it comes out mirrored, `W0541`
where the centres of its letters fall out ([§6.4](#64-texts-text)). A number that `label` prints as `0`
though it is not zero is `W0542`.

**In the parametric export** the letters stay as they are at export, because no expression drives their
outlines; the place and the depth of a text follow the parameters. Where a parameter is behind a number in
the text, its height or its stroke, `W0910` names it: a change needs a re-export. The same holds for a
size made from a `text_width`. A `require` that compares a width goes into the export with the width the
letters have there.

See `examples/text_label.datum`.

---

## 9. Contracts and connectors

Reserved callee names, parsed as ordinary calls; **positional args only**; all return `Unit`
(so they are written as statements) except `provide`, which returns the interface it registers
(`let seat = provide(...);`, §9.5) and may still be written as a statement.

| Form | Arity | Argument types | Notes |
|---|---|---|---|
| `require(pred)` | 1 | `Bool` | build-time precondition (recorded as a requirement) |
| `ensure(pred)` | 1 | `Bool` | build-time invariant; `==` uses tolerance-band equality (relative `1e-6`, `1e-6` absolute floor except for `Mass`/`Density`) |
| `obligation(pred, process)` | 2 | `Bool`, process ident | a **post-build measured** predicate, checked under `process`: ONE measurement call (`clearance`, `interference`, `volume` / `mass` / `weight` — optionally scaled by constants —, `safety_factor`, `max_deflection`, `joint_gap`, `spring_force`) compared, on either side, with ANY expression that evaluates to a number (or, for a stiffness comparison, `k * max_deflection(other, case)`, §9.2) — a literal, a bound name, arithmetic, a call of a function or a module-qualified call (`<= core::chain_hold()`), evaluated exactly as if it were bound first |
| `provide(face, signature [, locator])` | 2 or 3 | `Face`, `Struct(_)`, optional `Solid` | registers an interface on a face and returns it (one per face, duplicate → `E0332` — except several LOCATED interfaces, each with its own locator, §9.5); the optional `locator` makes it a **located** interface (its mate frame = the locator's construction frame, `E0356` if underivable) |
| `connect(a, b [, center_distance])` | 2 or 3 | `Face`, `Face`, optional `Length` | joins two **provided** interfaces; 3rd arg overrides the nominal gear-mesh center distance |
| `bolt(a, b, fastener[, washer])` | 3–4 | `Face`, `Face`, `StandardPart`[, `StandardPart`] | joins two provided interfaces. With four arguments, use a cap screw and matching plain washer. |
| `bayonet(a, b, angle)` | 3 | `Face`, `Face`, `Angle` | joins two **provided** interfaces with a coaxial seat LOCKED by a twist of `angle`; `angle` must be in `(0, 2π]` (else `E0354`) |
| `joint(receiver, mover)` | 2 | `Solid`, `Solid` (the PLACED features of one `ball_joint` / `hinge_joint` / `tongue_joint`; a locked joint's collar as a third — or a `dovetail_joint`'s / `lap_dovetail`'s `socket` and `tail`) | a RETAINED JOINT (§9.3): a ball held in its socket / a pin in its barrel, free to move inside its operating range and PROVEN unable to come apart (`E0723` for bad operands); a DOVETAIL: a split part's tail slid into its socket onto a 45° stop, or a `lap_dovetail`'s tail onto its floor in the lap plane (§9.3, `E0794`) |
| `ride(track, path, links, phase [, tensioner])` | 4–5 | `Solid`, `Path` (a `closed_point_path`), `[Solid]`, `Length`, optional `Tensioner` | a CLOSED CHAIN of `links` riding the track path, its loop closed by the tensioner (§9.4) — the links' poses are SOLVED, never stated |
| `glue(a, b)` | 2 | `Face`, `Face` (both **located**) | an ADHESIVE BOND: the mating faces coincide and are bonded — removes all 6 DOF; adhesive is a BOM consumable |
| `nest(pocket, part)` | 2 | `Face`, `Face` (both **located**) | a FORM-FIT NEST: the part sits in its pocket, located in-plane and in tilt, NOT fastened — its lift-out and spin must be PROVEN retained by geometry (else `E0366`) |
| `panel_mount(hole, part)` / `panel_mount(hole, part, nut)` | 2–3 | `Face`, `Face` (both **located**), optional nut: `StandardPart` (`hex_nut(M…)`) or `Solid` | a bought part seated on its flange through a panel hole and clamped by its OWN panel nut — removes all 6 DOF; the optional 3rd argument MODELS that nut |
| `screw(hole, thread [, turning(…)])` | 2–3 | `Solid`, `Solid` (the PLACED `printed_thread_hole` cutter and `printed_thread`, either order), optional `Turning` | a PRINTED screw in a printed thread: the builder frames coincide (seated); removes all 6 DOF; the optional `turning(hole)` / `turning(hole, thread)` names the part that turns (§9.5) |
| `pivot(axle, hub [, lo, hi [, at]])` | 2, 4, 5 | `Face`, `Face` (both **located**), `Angle`s | the hub turns on the axle's `+Z` — a joint COORDINATE (§9.5) |
| `slide(guide, carriage, lo, hi [, at])` / `rail(…)` | 4–5 | `Face`, `Face` (both **located**), `Length`s | the carriage travels along the guide's `+Z`; a `slide` is round (spin free), a `rail` keyed (§9.5) |
| `rail_along(track, carriage, path, lo, hi [, at])` | 5–6 | `Solid` (the solid the path is drawn in), `Face` (**located**), `Path`, `Length`s (arc lengths) | a KEYED carriage that travels ALONG A PATH: its frame is the path frame at the arc length `s ∈ [lo, hi]` — climbing and turning with it (§9.5) |
| `rack_drive(rack, pinion)` | 2 | `Solid`, `Solid` (holding one `rack_along` / one `spur_gear`) | the pinion's free `pivot` is turned by the `rail_along` on the rack's path so it ROLLS on the rack (§9.5) |
| `rest(support, part)` | 2 | `Face`, `Face` (both **located**) | SET DOWN, held by gravity: no sinking, no tilt; in-plane free (§9.5) |
| `attach(part, reference)` | 2 | `Face`, `Face` (both **located**; the second on a `reference(…)` solid) | environment / space-claim geometry fixed to a part (a plug's room, a placeholder) — rigid, never mounted (§9.5) |
| `spring(a, b, coil [, guide])` | 3–4 | `Face`, `Face`, `Spring`, optional `SpringGuide` | installs a spring between two located interfaces and returns its `SpringSite` (§9.6) |

Key semantics:

- `obligation`'s predicate is a comparison whose LHS or RHS is a metric call
  (`clearance`/`interference`/`center_distance`) against a constant threshold, e.g.
  `obligation(clearance(g1, g2) >= 0.2mm, fdm)`. The 2nd argument names the process the
  obligation is checked under. This is the **only** legal context for `clearance`/`interference`.
  `clearance(a, b)` is the measured gap between the two solids — `0` when they touch, overlap
  or one lies wholly INSIDE the other (a pin buried in a block has no clearance, though its
  surface is apart from the block's).
  An obligation speaks about what is emitted, and nothing else that stands in the source changes a
  verdict. An operand is measured where the emitted deliverables place it, and how much that says depends on
  what they hold of it:
  - **All of it**: a member, a piece of a `fuse`, a `union(...)` of such that need not be emitted itself, a
    piece that is cut out of one of these to measure it ("Measuring shapes" below), or any of them below a
    `move` / `rotate` / `mirror` of the deliverable. So is the tool of a `cut`:
    `clearance(hole_1, hole_2) >= 3mm` is the distance of two holes, and `volume(hole_1)` that of the tool.
    Every verdict is decided.
  - **A part of it**: a body that a `cut` or an `intersect` takes something from on the way to the
    deliverable, such as the blank of a part, or both parts of a section view `cut(union(a, b), half)`. It is
    measured as it was before the cut. What is emitted is no nearer to anything than that, shares no more with it
    and holds no more. So `clearance >= x`, `interference <= x`, and `volume`, `mass` or `weight <= x` pass
    where they hold for the blank, and `clearance <= x`, `interference >= x`, and `volume`, `mass` or
    `weight >= x` fail where they do not; so does an `==` that the blank misses on that side. The report says so.
    Everything else is INDETERMINATE. To decide it, name what is emitted: with `let a2 = cut(a, …)` and
    `emit assembly(a2, b)` ask for `clearance(a2, b)`.
    A `mass` or a `weight` is INDETERMINATE where what is emitted of the operand is of another material. A copy
    that has none of its own is of that of the operand; the infill is that of what is emitted (§8.2).
  - **Something else that was made from it**: a copy that is moved, rounded or hollowed out and not emitted, or
    a body that is emitted with a `fillet`, a `chamfer`, a `shell`, … The obligation is INDETERMINATE, and the
    report says what to name instead.

  **Measuring shapes.** To ask something of one region of a part, cut the region out and name it; nobody has to
  emit it. All that `intersect(x, …)` and `cut(x, …)` leave of a part `x` that a deliverable holds is in the
  deliverable. So it is measured where that has `x`, and every verdict is decided:

  ```datum
  let left = leg(30mm);
  let sole = intersect(left, box(100mm, 100mm, 0.1mm));     // the lowest 0.1 mm of it: what it stands on
  obligation(volume(sole) >= 80 * 1mm * 1mm * 1mm, fdm);   // at least 800 mm²
  obligation(clearance(sole, plate) >= 20mm, fdm);
  emit assembly(left, plate);
  ```

  `x` may be a `union` or `fuse` of several parts, a piece itself, or what a second call of the same function with
  the same numbers makes. Where the deliverable moves `x`, or a connector does, only its volume and another piece
  of it can be measured: to decide the rest, cut the region out of what was moved. A piece of a blank says as much
  as the blank.
  The `volume` of a shape that no deliverable holds, and that nothing emitted is made from, is that of the shape
  itself, and the report says so ("of `x`, which no deliverable holds").

  Of several deliverables each is measured by itself, never a part of one against a part of another: the
  obligation is measured in every one that holds both operands, or something made from them, and the
  worst verdict is reported. So it FAILS where one deliverable violates it, whatever another one
  leaves open. With `emit assembly(plate, bolt)` and `emit assembly(plate, move(bolt, …))` the second one
  leaves `clearance(plate, bolt)` open. Of a deliverable that holds only some members of a union (`emit
  machine; emit unit;` with a subassembly of the machine) only what these violate counts: `clearance >= x`
  or `interference <= x` FAILS where two of them are too near or share too much there, and is INDETERMINATE
  where their places are not known. Else such a deliverable, or one with a single member of the union, says
  nothing, and the one that holds all of them decides. In a design without connectors every shape stays
  where it was built, so parts of different deliverables are measured there, unless they are moved
  differently. With connectors two parts that only different deliverables hold are INDETERMINATE, and so is
  a piece, a blank or a hole of a part that a connector puts elsewhere than it was built, or that turns in a
  `screw`, except against another one of the same part.
  Both operands have to be moved alike: one that a `move` / `rotate` / `mirror` / pattern of the
  deliverable places differently from the other (`emit union(move(a, …), b)` with `clearance(a, b)`)
  leaves the obligation INDETERMINATE, and so do the members of a union that nobody emits. A part and
  its copy are two parts: with `let b = move(a, …)` and `emit union(a, b)`, `a` is the one that was not
  moved, and so is a piece, the blank or a hole of it. Of a `linear_pattern` that is the first one; a
  `circular_pattern` moves all of them. (A pass says so where there is one more copy that no operand names.)
  A body that no deliverable has anything to do with, such as a keep-out room, is measured where it was
  built if the design has neither connectors nor an `assembly`; else it is INDETERMINATE (a mechanism
  design: §9.5).
  The part that a `pocket_to_fit` or its bevel is made for is where each deliverable has it: one that has the
  pocket and not the part has the part seated in its pocket, where it puts the pocket, in every copy of it; one
  that has the part has it where it puts it; one that has neither says nothing about it. (One that is only cut
  with it, a jig, does not have it.) So with `emit tray; emit plug;` the plug is seated in the tray, and `emit
  assembly(tray, move(plug, …))` fails where it stands in the wall. The pocket is measured as what is emitted of
  it, with its bevel, its rounded edges and the holes in the tray. Where something else was fused to it before
  that, it is measured as it was: what fails there FAILS, and of what holds only what is so the more the less
  there is of it passes (name the tray, `clearance(tray, plug)`, to have all of it measured). Several copies of
  the tray or the part are measured together, and only what is so for each is decided. (Where a connector
  places something, nothing says how a seated part stands to another body.)
  A deliverable that cannot be built leaves the obligations on it INDETERMINATE, on a `volume`, `mass` or
  `weight` as well, unless another one violates them, and the design not verified (exit `3`), whatever the
  obligations on the others come to.
- The two `connect`/`bolt`/`bayonet` operands must each be a **face with a `provide`d interface**
  (typically `mesh(part)` or a `provide`d `part.field`). A face with no provided interface is
  rejected at eval. The optional 3rd arg of `connect` is a positive `Length` center distance
  (a non-Length there is rejected; a non-positive value is `E0331`).
- `bayonet(a, b, angle)` is a coaxial seat LOCKED by a twist: the mated part is seated on the
  shared axis and turned by `angle` to lock. The twist locks the axial spin, so a **single**
  bayonet fully constrains the part (removes all 6 DOF — unlike a single `bolt`, which leaves the
  spin free and is flagged loose). The 3rd arg is an `Angle` (a non-Angle is a dimension error);
  its value must lie in `(0, 2π]` radians (a non-locking `0` or an over-wound `> 2π` is `E0354`).
  A bayonet's `+Z` insertion **order** is reported `INDETERMINATE` — a straight `+Z` drop cannot
  express the insert-then-twist motion (that compound path is the robot-plan module's job).
- `require`/`ensure` predicates are `Bool` — i.e. comparison expressions
  (`teeth >= 8`, `center_distance(g1,g2) == module*(z1+z2)/2`).

### 9.1 Located interfaces and frame-mated connectors

Without a locator, connectors place parts by `+Z` closed forms (a bolted/face-mated part stacks on
top of its mate by the mate's height; a coaxial/bayonet seat is coincident at the origin). That
cannot put a coil in a pocket on a tilted face or a lid on three separate screw holes. A **located**
interface carries a **mate frame**, and every connector joining two located interfaces places the
part so the two frames **COINCIDE** (a bayonet adds its `Rz(angle)` twist).

- **The mate frame is the locator's construction frame**: the frame its base primitive was built
  in, carried through every `move`/`rotate` applied to it; frame-preserving ops (`cut`, `fuse`,
  `fillet`, `bore_hole`, `shell`, …) are followed through their **first** operand. Primitive frames:
  `cylinder`/`cone`/`revolve`/`extrude`/gears — **base centre on the axis, `+Z` = axis**; `box` — its
  **min corner**, `+Z` up; an import — the vendor origin. A `union` / pattern on that chain is `E0356`.
- **Convention.** The origin lies **on the contact plane**. On the RECEIVING part (pocket, hole, the
  face a lid sits on) `+Z` points **out of its material toward the mate**; on the MATING part `+Z`
  points **into its own body** from its contact face. So: a pocket cutter built from the pocket floor
  upward is its own locator; a part built standing on `Z = 0` is its own locator; a hole uses a small
  marker solid on the contact plane (a hole cutter usually overshoots the surface).
- **Part positions are still never coordinates.** The locator is a FEATURE location inside the
  part's own construction (exactly like a `cut` tool); the part itself is placed only by connectors.
- **Pairing rule (`E0358`).** Both interfaces of a connector are located, or neither. `glue`, `nest`
  and `panel_mount` require both. A gear mesh is never located. A part may not mix located and
  un-located connectors.
- **Consistency (`E0364`, `E0365`, checked by `datum check`).** A frame must be carried into its
  assembly member (provide on the member's final solid); a REDUNDANT located connector — the 2nd and
  3rd bolt of a lid — must line up with the pose the first one derived (a mis-drilled hole pattern is
  `E0365`, with the offset).
- **Operands in the deliverable (`E0368`, checked by `datum check`, every connector kind).** A
  connector from a part of an emitted assembly must join a shape inside an emitted deliverable: a
  second call of a builder (`screw(hole, th())` beside the `th()` fused into the bolt) is a NEW
  shape, material of nothing, and is rejected instead of silently leaving its part unplaced. A
  whole part left out of the `emit` looks the same, so the message names both causes and both
  repairs (bind the feature once with `let`, or emit the part with the assembly).
- **DOF (no-loose-parts).** A part held by located connectors is analysed in WORLD coordinates (the
  removed DOF of every connector become constraints on the 6D rigid motion at its frame; the part is
  fixed iff they have rank 6) — so two bolts at different holes fix the spin and two through one hole
  do not. A connector only counts if its partner reaches ground WITHOUT the part (a cover glued only
  to a nested disc rides out with it).
- **`nest` retention.** A nest removes the in-plane translations, the tilts and the into-pocket
  direction; its **lift-out** and **spin** are claims `datum assembly` proves with real geometry: the
  part swept out along the nest axis must hit a member anchored to ground without it (never the
  pocket's own body); and it must be axisymmetric about the axis (a round coil — turning it changes
  nothing) or form-locked by its pocket (a square board jams when turned ±10°). A disproven claim is
  LOOSE with `E0366` naming the free direction; an unmeasured one (no kernel) is indeterminate, exit 3.
- **`panel_mount`** — the flange + the part's own panel nut clamp the panel; the spin about the part's
  own axis is preload-held and does not move an axisymmetric (or keyed) body, so it removes all 6 DOF.
  It is distinct from `bolt`, whose 3rd arg is an ISO fastener through both parts.
- **`panel_mount(hole, part, nut)`** — the optional 3rd argument models the part's own panel nut: a
  nut standard part (`hex_nut(M8)`) or a custom nut `Solid` modelled standing on its local `+Z`
  (e.g. `cut(extrude(regular_profile(6, 32.0mm), 5.0mm, z), bore)`); anything else is `E0505`. The
  nut needs the PANEL THICKNESS it clamps: the `t: Length` field of the hole's interface signature
  (else the part's), e.g. `Panel { d: 27.8mm, t: 1.8mm }` — missing / not positive is `E0506`. The
  nut is NOT an assembly member: `datum assembly` places it coaxially on the panel's far side (its
  top, local max `Z`, on the plane `−t` of the hole's mate frame), exports it in the assembled STEP
  as its own named solid (`ISO 4032 M8`, or `<part> nut` for a solid), collision-checks it against
  every member except its own part (the nut–part overlap is the intended thread engagement, like a
  screw in its hole; the panel's nut room must clear it), sweeps it with its panel in the motion
  check (a carriage that passes the nut mid-stroke collides with the panel's body), and finds its
  way in: onto the part's thread from behind, or, where only a side window leads to the nut room,
  through that and up against the panel before the part comes in. In the lid of a closed box panel,
  part and nut are put together first and go in as one. No way in is no insertion order. A nut that
  cannot be placed in the export is `E0507`. A standard nut is listed by `datum bom`.
- **`glue`** has no glue-line gap argument (arity 2): an intentional standoff is expressed exactly by
  the locator position.
- **Insertion order** — each located part inserts along a mate axis (not `+Z`). A part held only by
  `glue` / `nest` / `bolt` / `panel_mount` (or a located face-mate / coaxial seat) may go in along
  EITHER direction of ANY of its connectors' mate axes — whichever is clear of the parts already
  there — so neither the order of a connector's arguments (`glue(a, b)` = `glue(b, a)`) nor which
  connector is written first changes the verdict; a retained joint's partner moves the joint's way.
  The search is a disassembly greedy, so "seat the nested parts, then close the cover" is found
  whatever order the members were written in. When no part leaves along a mate axis, a bounded
  search looks for a path with turns: a part or a group fastened together, with up to two ranged
  pivots, slides or rails opened meanwhile and closed again (none in a design with springs). The
  mounting instructions list its poses; finding none leaves the verdict as it was (trapped:
  exit `1`; not certified: exit `3`).
- **Bolts and nuts in the order** — every bolt with its washer, and every panel nut, goes in as soon
  as the parts it holds together are in, and later only where it would be in the way of another part.
  It has a way of its own, along its axis or, once it is off its thread, sideways, past everything
  that is in, its own two parts included: it needs its hole, deep enough for its length, and a
  straight way for the tool over its head. From then on it is in the way of the parts that come later.
  A bolt that can never go in is `OBSTRUCTED` (exit `1`); one that a later part covers is accepted
  with a warning (`W0369`). A bolt that ends before the part it is screwed into begins, from where its
  head comes to rest (in its seat, on a wall beside it, on its washer), is `OBSTRUCTED` as well: the
  report names its length and the length it needs. Its thread is that part's material within the
  bolt's own width, all round it at one height: a lip on one side of a recess is none, nor are two
  ribs that face each other (no gap may be half a turn wide, nor any two together three quarters of
  one), nor is a stretch where the thread is cut away. A washer lies on the outermost face it meets; where
  only the head gets through an opening over it and the bolt is too short from there, it lies under
  that roof. Bolt and washer are tried as one piece: where that does not fit, but the washer alone
  gets under the roof from the side and the bolt alone after it, the result is INDETERMINATE.
  A hole wider than the thread may hold a nut or an insert that is not modelled, so there the bolt
  only has to get into the hole. Where it ends in such a stretch and a hole of its own width begins
  farther in, the result is INDETERMINATE; also where the hole is wider than its head (a nut trap) and
  no thread follows. (Where one does, the wide stretch is a recess, and the bolt too short.) A bolt
  that stands beside that part, all of it on one side, is `OBSTRUCTED`, however near it is, also where
  its thread touches the wall; and so is one that points away from it (the part with the thread comes
  first in `bolt`; the `+Z` of the markers points to the head). A lip that reaches into the thread's
  width in a recess of a part that is round the bolt leaves it INDETERMINATE where nothing else holds
  it. A reach that is not known hides nothing else that is wrong with a bolt: its hole and the room for its
  tool are judged all the same. Parts that are put together on their own first get the bolts between
  them there, and those to what they go onto once they are on it. Not so a bolt into a `reference(…)`,
  which is not mounted: it goes in when the part it holds is where it stays, past the reference as
  well. (A bolt between two references that have no step of their own, "Reference geometry in the
  insertion order", is a piece of them: nobody puts it in, and its length is not asked.) The mounting
  instructions list the bolts with size and count: "Put in 4 x ISO 4762 M4x12 and tighten". A bolt
  between un-located interfaces stands on the stack's `+Z` axis; only its tool room, its head and its
  length are checked, never its hole or other bolts. Its head is on the part that lies over the other
  one where the bolt is, whichever comes first in `bolt`, and whatever else that part has farther down
  (a skirt round the other, pins into it). Its length is measured in the round holes along
  `+Z` that both parts have for it, on that axis or beside it: those of its own width in the lower
  part, or, where there is none, any that lets it in (so a bore for a cable in the middle is not taken
  for its hole). One that lets the head through and not its washer is a hole for it too. Where that is
  the axis alone, the bolt is drawn with its head in its seat there, else on top of the stack. Where
  the parts have no such hole, it is long enough, or too short, when it is so wherever its hole is:
  also at the bottom of a recess of the lower part. Else, and where one of several holes would do and
  another not, the result is INDETERMINATE: a locator says where the hole is. The same where one of
  the holes that were not looked at may not do: of more than 64 only so many are, and an STL lists
  none. Under a part that is no STL its round holes are read off its facets, not those with a draft or of
  few facets (fewer than about 9): under those and under slots the bolt may be left undecided. So
  two STLs mostly leave it open, and so does one on top of a part that has no thread for the
  bolt and is open somewhere under it, in a bore wider than its head, a slot or a window. A hole beside
  the other part is no place for the bolt.
  `robot-plan` does not yet plan located connectors (`E0367`).

```datum
struct Coil { d: Length }
fn bin() -> Solid {
    let pocket = move(cylinder(45.0mm, 6.0mm, datum_z()), 20.0mm, 30.0mm, 4.0mm);  // floor at z = 4
    let body = cut(box(80.0mm, 60.0mm, 10.0mm), pocket);
    provide(body.coil_seat, Coil { d: 45.0mm }, pocket);   // the cutter IS the locator
    return body;
}
fn main() {
    let b = bin();
    let coil = cylinder(43.0mm, 2.5mm, datum_z());           // bought part, standing on z = 0
    provide(coil.seat, Coil { d: 45.0mm }, coil);
    glue(b.coil_seat, coil.seat);                            // or nest(...) + a cover over it
    emit assembly(b, coil);
}
```

### 9.2 FEM load cases and structural obligations

A part can carry **load cases**: where it is held, where it is pushed, and how hard. They are
measured by a finite-element analysis (gmsh meshes the part, FieldCraft solves it; the print-aware
two-zone model reads the part's FDM settings and material) — and they gate the design through two
**single-part obligation metrics**.

| Form | Arguments | Result |
|---|---|---|
| `fixture(region)` | `Solid` | `Fixture` — the part's surface inside `region` is clamped (every DOF) |
| `force(region, (Fx, Fy, Fz))` | `Solid`, `(Force, Force, Force)` | `ForceLoad` — the TOTAL force, spread evenly over the part's surface inside `region` |
| `load_case(part, fixtures, forces)` / `load_case(part, fixtures, forces, mesh_size)` | `Part` (one solid), `[Fixture]`, `[ForceLoad]`, optional `Length` | `LoadCase`, recorded on the design |
| `load_case(assembly, fixtures, forces [, mesh_size] [, joints])` | an `assembly(...)`, …, optional `Length`, optional `JointModel` (`contact(…)` / `tied()`, last) | `LoadCase` on the ASSEMBLY: members meshed separately, joined by contact / ties / fasteners (*Assemblies* below) |
| `contact()` / `contact(friction)` / `tied()` | optional plain number `>= 0` | `JointModel` — how an assembly case's touching faces behave (default `contact()`, friction 0.3) |
| `joint_tension(part, a, b, tension)` / `joint_tension(part, a, b, tension, mesh_size)` | `Part` (one solid), `Solid`, `Solid` (two placed joint features of the part, §9.3), `Force`, optional `Length` | `LoadCase` — a chain tension through the part's two joints (below) |
| `safety_factor(part, case)` | `Part`, `LoadCase` | `Dimensionless` — **only inside `obligation(...)`** |
| `max_deflection(part, case)` | `Part`, `LoadCase` | `Length` — **only inside `obligation(...)`** |
| `joint_gap(assembly, case)` | `Part` (the assembly), `LoadCase` (an assembly `contact()` case) | `Length` — the largest opening of faces that touch in the design; **only inside `obligation(...)`** |

```datum
fn beam() -> Solid {
    let body = box(60mm, 10mm, 10mm);                                // x 0..60, y 0..10, z 0..10
    let root = move(box(1mm, 20mm, 20mm), -1mm, -5mm, -5mm);        // slab flush with x = 0
    let tip  = move(box(1mm, 20mm, 20mm), 60mm, -5mm, -5mm);        // slab flush with x = 60
    let bend = load_case(body, [fixture(root)], [force(tip, (0N, 0N, -50N))]);
    obligation(safety_factor(body, bend) >= 1.2, fdm);
    obligation(max_deflection(body, bend) <= 5mm, fdm);
    return body;
}
fn main() {
    process fdm { infill: 1.0 };
    let b = beam();
    b.material = petg;        // REQUIRED: FEM never assumes a material (E0804)
    emit b;
}
```

- **Regions are solids.** A fixture or force names a REGION SOLID — usually a thin `move(box(…),
  …)` slab around the face you mean, or a `cylinder` around a bore. Whether it touches the part is
  decided on the EXACT geometry before anything runs: the part's surface area inside-or-on the
  region (a region flush with a face touches it). Zero area is `E0806` — never a load on nothing
  reported as a ~0 MPa pass. On the mesh, a surface triangle is selected when its centroid or all
  three corners lie inside-or-on the region (so a sleeve flush with a curved face selects it); a
  narrow region gets a locally finer mesh, and one the mesh still cannot resolve (nothing
  selected, or the selected area off the exact area by more than 50 %) is INDETERMINATE `W0806`
  (a smaller mesh size or a wider region fixes it). `datum simulate` notes both areas.
- **One frame.** The part, every region and every force vector are in the part's OWN modeling frame
  (the frame its function built it in, before any connector places it). The **build direction is
  the part's print orientation** `part.print_up` (§7.4; default its `+Z`, the layers the XY
  planes): the interlayer check reads the stress on the planes normal to it, so printing a part
  on its side can flip which strength (XY or across-layer Z) governs.
- **Forces** are `Force` vectors — `(0N, 0N, -50N)`, `(2kN, 0N, 0N)`; at least one must be nonzero,
  and the forces on ONE region solid must not cancel (`E0802`; opposite forces on different regions
  are fine). At least one fixture is required (`E0801`). A force region overlapping a fixture is
  `E0808`; a piece of the part with no fixture is `E0809`.
- **The part** is ONE solid — or an `assembly(...)`, analysed as an assembly (*Assemblies*
  below; `joint_tension` stays single-part, `E0800`). Its
  **material is required** — `part.material = petg;` on the part or an enclosing assembly
  (`E0804`) — and so is its **process** — `process fdm;` in `fn main` or `part.process = fdm;`
  (`E0812`): FEM assumes neither. An `fdm` part's print model is its resolved `fdm { … }`
  settings (perimeters × line width of solid shell, the rest infill of stiffness `E · infill^k`);
  a part made by any other declared process (`cnc_mill`, `casting`, …) is analysed as fully solid.
- **Mesh size.** Omitted, it is automatic (about two quadratic elements through the thinnest wall,
  capped at 1,000,000 tetrahedra); `load_case(…, 0.8mm)` sets the base size (`> 0`, else
  `E0803`). Every case is solved at `h` and `0.6 h`; a quantity that GROWS under refinement away
  from the edges below (a point load, an unresolved concentration) is NOT CONVERGED (INDETERMINATE
  `W0802`, the location named); one that shrinks is reported at its larger value, flagged as a
  **mesh-limited upper bound**.
  **Small fillets are refined automatically:** a curved face of radius `R` (a fillet, a hole, a
  round) gets elements of about `2πR / 12` (12 per full turn — three across a quarter-round
  fillet), never larger than `h` and never smaller than `h / 4`; the refined solve uses 20 per
  turn and `0.6 h / 4`, so every size shrinks by the same `0.6` and the convergence check still
  tests the fillet. A 1.4 mm fillet at `h = 2 mm` is meshed at ≈ 0.73 mm, so normal printed parts
  need no hand-tuned `mesh_size`. A face below the floor (`R` under about `0.48 h`) is meshed at
  `h / 4` only; if its stress then grows, the `W0802` hint names the face's radius and the mesh
  size that lets the refinement reach it.
- **Singular edges — peaks that keep rising never govern.** Some edges are stress singularities
  of the MODEL: there the FE stress grows without bound as the mesh is refined, so its value is
  the mesh's, not the part's. datum knows three kinds: a **fixture's edge** (an idealized all-DOF
  clamp), an assembly's **joint edge** (where a contact / tied face, a screw's tied thread zone
  or a head's bearing ends) and a **sharp re-entrant edge** (a concave edge whose faces turn by
  more than 60°: an unfilleted step, a dovetail root — a meshed fillet never turns that much
  between two elements, so a fillet is never one). The nodes within ONE base mesh size `h` of
  such an edge form its **edge zone** — a re-entrant edge's zone `√2 ×` the print shell depth
  (`perimeters × line_width`) wider when the part has a softer infill: the print model's stiff
  shell follows both faces, so the shell / infill boundary has a re-entrant corner of its own one
  shell depth inside both faces, a singularity of the MODEL (not of the print); the convergence check judges only the stresses outside
  the zones, and each EDGE's zone is then judged on its own by the same rule — each fixture's
  edge, each side of a joint face, each corner (edges closer than `h` count as one), matched
  between the two meshes by where it lies — only when each mesh's zone is the other's closest
  match and most of each lies within `h` of the other; a zone without such a match (found on
  only one mesh, a neighbouring rim's, a further piece of an edge found in pieces) counts with
  its own peak — does its peak GROW from `h` to `0.6 h` by more than the 10 % stress tolerance?
  (So a singular clamp edge never hides a real stress next to another fixture or corner, and
  another edge's zone never makes a settled stress look singular.)
  - **No (it settles):** a finite stress next to the edge — a cantilever's root bending stress at
    its clamp. It counts like any stress, flagged `governed at a fixture edge (its peak settled
    under mesh refinement)`.
  - **Yes (it grows): a singular peak.** It does NOT count in `safety_factor` (the usual
    engineering practice of evaluating stresses away from singularities). In its place the zone
    contributes its **hot-spot stress**: the stress field one to three zone widths away,
    linearly extrapolated back to the edge (as in the IIW structural hot-spot method), so the
    nominal stress gradient toward the edge still counts and only the singular rise is dropped
    (flagged `governed at a … edge (hot-spot stress …)` when it governs). The peak never
    vanishes: when the safety factor it implies is below the governing one it is reported as
    warning **`W0816`** with the member, location, stress and the safety factor it would imply
    — a warning only: it never changes a verdict or the exit code.

  So a sharp re-entrant corner is no longer NOT CONVERGED: its singular peak is a `W0816`, the
  part is judged by the stresses around it. Its real peak depends on the corner's actual
  radius, which the model does not know — a sharp corner can read BETTER than the same corner
  filleted (the fillet's finite concentration counts). Fillet a corner that carries load and
  read `W0816` as "this edge has an unquantified peak". `load_case` regions far from edges, and
  a fillet that the mesh resolves, are judged exactly as before.
- **Names.** A load case is named by the first `let` that binds it (`let bend = load_case(…)` →
  `bend`; else `case-<n>`); a fixture / force by its region's binding (`fixture(root)` → `root`;
  else `fixture-<k>` / `force-<k>`). The names appear in every report.
- **Obligations.** `safety_factor(part, case)` is the governing (minimum) safety factor:
  `min(S_xy / σ_vonMises, S_z / σ_interlayer)`, where the interlayer stress `√(max(σn, 0)² + 3τ²)`
  on the layer plane is checked against the across-layer strength. `max_deflection(part, case)` is
  the largest displacement magnitude. Write `obligation(safety_factor(body, bend) >= 2.0, fdm);` —
  ONE metric call compared with a constant, the part and case bound to names, the part being the
  case's own part, and pointing the PROVABLE way (else `E0805`): every FEM value is a safe-side
  envelope — a LOWER bound of the safety factor, an UPPER bound of the deflection — so only
  `safety_factor(…) >= x` (`>`) and `max_deflection(…) <= y` (`<`) can be proven, never `<=` /
  `==` on a safety factor or `>=` / `==` on a deflection. Outside `obligation(...)` both are `E0313`. The `fdm` target is
  a label as for every obligation; the material and print model always come from the part.
- **When they run (decision D5).** FEM takes seconds to minutes per case, so FEM obligations are
  measured only by **`datum simulate`** and by `build` / `verify` / `export` **with `--fem`**. A
  plain `build` / `verify` of a design with FEM obligations reports each INDETERMINATE —
  `FEM obligations not run (datum simulate or --fem)` (`W0800`) — and exits **3**, never 0. A
  FAIL whose value is a mesh-limited bound is INDETERMINATE (`W0805`: refine the mesh), a
  `max_deflection <=` obligation whose case only failed to converge in a STRESS is decided on the
  deflection alone — the envelope of both mesh levels, which must itself have converged (it grows
  ≤ 5 %, else `W0802`) — and says no safety factor is claimed, a numerically
  zero response under a nonzero load is INDETERMINATE (`W0804`, never a pass), a governing
  stress next to an edge says so (`; governed at a fixture edge (…)`), and singular edge peaks
  that were not counted are `W0816` (`; 1 singular edge peak not counted (W0816), the lowest
  implying 0.56` on the obligation, the full list as the warning).
- **Joint-derived loads — `joint_tension(part, a, b, tension)`.** A chain link is loaded
  THROUGH its joints: the link behind holds it at one joint, the link ahead pulls it at the
  other. `a` and `b` are the PLACED joint features fused into `part` (`let rear =
  move(j.socket, …)` — a `ball` / `socket` / `pin` / `barrel` moved or rotated into place, in
  the part's own frame); the case holds the part at `a`'s BEARING PATCH (the fixture, named
  after `a`) and pulls it with `tension` along the line from `a`'s joint centre to `b`'s at
  `b`'s bearing patch (the force, named after `b`). It is an ordinary load case — the same IR
  as `load_case(part, [fixture(ra)], [force(rb, T · u)])` — so names, obligations and every
  check above apply. **The patches are derived from the joint builder, never drawn:** where
  the partner presses — a socket / barrel on its cavity wall on the FAR side (the ball is
  pulled outward against it), a ball / pin on its NEAR side (the partner's wall pulls it by
  the side facing the other joint) — the contact surface (the cavity sphere / bore of the
  builder's `cavity_d`, or the ball / pin of `d`) within **45°** of that direction (a uniform
  patch with the resultant of the classic cosine bearing pressure, through the same point),
  and only on the receiver's rigid SEAT: a snap socket's cup / a snap clip's cradle (up to
  the height the builder cut it, the ball's equator for most joints), a keyed housing below
  its slot. Above the seat a snap joint has elastic hooks that hold only the snap pull-out
  force (`hold`) and a keyed one has its slot, so a tension that pulls a feature toward its
  OPENING has no bearing surface: `E0814` (a hinge pulled along its axis too — cheeks are no
  thrust bearing). Orient the joints so the chain pulls ACROSS their opening axes — a chain
  of hanging balls (opening up, pull horizontal) does. A feature that is not a placed builder
  feature, is not material of the part (reached only through a later `move` / `rotate`, or a
  cut's tool), or shares its centre with the other: `E0813`. A tension `<= 0`: `E0803`.
  `datum simulate` reports each patch's selected vs exact area (a 45° patch on a Ø14 mm ball:
  ≈ 47 mm²) and the applied force vector. Worked example: `examples/stand_in_gate.datum`.

  ```datum
  // an EXCERPT of examples/stand_in_gate.datum (the full program compiles)
  let (b1, b1r, b1f) = ball_link(j, pitch);          // the link + its two placed balls
  let tension = joint_tension(b1, b1r, b1f, 42N);     // held at b1r, pulled toward b1f
  obligation(safety_factor(b1, tension) >= 2, fdm);
  ```
- **Assemblies — joints under load.** `load_case(assembly, fixtures, forces [, mesh_size]
  [, joints])` analyses the members of an `assembly(...)` TOGETHER, each meshed on its own and
  joined the way the real parts are — never fused, never clamped at the joint. Regions and
  forces are in the ASSEMBLY's frame (its ground member's own frame: where `datum assembly`
  places everything) and act on every member's surface inside them — each member's share of a
  region is checked against its exact overlap like a whole region's (a share the mesh misses,
  say a narrow strip of one member next to a large face of another, is `W0806` naming the
  member, never a load or support silently dropped); every member needs its
  material and process (`E0804` / `E0812` name the member; set them on the assembly to cover
  all); `reference(…)` members are environment and are left out (fewer than two structural
  members: `E0815`).

  ```datum
  let head = assembly(left, right, s1, s2);
  head.material = petg;
  let bend  = load_case(head, [fixture(base)], [force(tip, (0N, 0N, -50N))], 4mm);            // contact()
  let upper = load_case(head, [fixture(base)], [force(tip, (0N, 0N, -50N))], 4mm, tied());
  let whole = load_case(kopf, [fixture(base)], [force(tip, (0N, 0N, -50N))], 4mm);            // the one-piece part
  obligation(max_deflection(head, bend) <= 1.2 * max_deflection(kopf, whole), fdm);           // stiffness
  obligation(joint_gap(head, bend) <= 0.05mm, fdm);                                            // stays closed
  obligation(safety_factor(head, bend) >= 2, fdm);                                             // every member
  ```

  *Which faces are joints* is found geometrically, whatever connector placed the parts: every
  pair of member faces that face each other (normals opposed within ~45°) closer than the
  CONTACT DISTANCE — 1.5 × the members' largest `running_clearance` (0.45 mm with the FDM
  defaults; 0.05 mm without an FDM member) — is an interface. A dovetail's flanks, a split
  plane, a screw head on its plate, a part resting on another are all just that. The initial
  gap is the MODELLED gap (builders model the process's fit play in the geometry: a printed
  thread, a dovetail).

  *The joint model* (the last argument):
  - `contact()` (the default) / `contact(friction)`: surface contact —
    compression only, faces may open and slide; Coulomb friction 0.3 by default (printed PLA /
    PETG on itself is 0.3–0.5: the lower value slips more, the compliant side), `contact(0)`
    frictionless. Penalty stiffness `10 · E / h`.
  - `tied()`: every interface bonded — the stiffness UPPER bound (the halves act as one
    piece). A tied split part matches the one-piece part (the datum-fem test: 0.002 %).
  - `glue(…)` / `panel_mount(…)` pairs are always tied; `attach(…)` references are not
    analysed.

  *Fasteners* — what geometry cannot show comes from the connector:
  - `screw(hole, thread)` (a PRINTED screw, a member of its own): its thread zone (the
    `printed_thread`'s engaged length, the hole's radius) is TIED to the hole's thread over the
    engaged length; its head contacts the clamped member like any interface. Preload (contact
    only): the free shank (between the head's bearing face and the hole entry) is pre-strained
    thermally in a first step — a target of 15 % of the screw core's tensile capacity
    (`min(S_xy, S_z) · π/4 · d3²`, hand-tight after creep, ≈ 0.15 · 30 MPa · 15 mm² ≈ 65 N for
    a PETG M6); the force actually reached is MEASURED (the shank's axial stress integrated
    over its volume / length) and reported.
  - `bolt(a, b, cap_screw(…))` (bought, located, §9.1): not meshed — an axial spring of the
    steel bolt's stiffness (`E · A_s / (grip + 0.4 d)`) between the mean of the clamped
    member's face under the head and the mean of the base member's hole wall along the shank.
    Preload (contact only): exactly the target in a first step (the bolt's length node is
    loaded, then frozen) — 25 % of the clamped member's in-plane strength over the head's
    bearing ring (the plastic under the head, not the steel, limits a bolt in a printed
    part). The force under load is `preload + k · elongation`.
  - A fastener the mesh cannot place (no thread surface in the zone, an un-located bolt, no
    face under a bolt's head, a printed screw that touches no other member at or before its
    hole entry — it floats and clamps nothing) is `E0817`, in every joint model. A preload the
    mesh cannot apply makes the whole case INDETERMINATE (`W0809`) under `contact()` — never a
    safety factor, deflection or gap of a joint analysed without its clamping: a printed screw
    with no FLAT head face bearing on a member ahead of the hole entry (a conical /
    countersunk head, a shoulder seated on the receiver AT the hole entry, a headless stud —
    no free shank to pre-strain; analyse it with `tied()`), a free shank between head and hole
    shorter than half an element on either mesh level (an M6 through a 2 mm plate at
    `h >= 3.2 mm`: give `load_case` a mesh size of at most twice the free shank), or a
    fastener force not measured. `tied()` applies no preload by design: such a screw is
    analysed tied, its force unmeasured (a note).

  *Results* (the `datum simulate` notes, the obligations): per member the safety factor,
  max von Mises and deflection; per joint its area (and the part touching in the design), the
  largest GAP opening, slip and contact pressure; per fastener the preload reached and the force
  under load. The headline row is the assembly's: the GOVERNING member's safety factor, the
  whole's max deflection — the deflection the LOAD causes (after the preload step: preloading
  squeezes the parts but is no deflection). `safety_factor(assembly, case)` is the minimum over
  the members, `max_deflection(assembly, case)` the whole's, `joint_gap(assembly, case)` the
  largest opening (mm) over every CONTACT interface of faces that TOUCH in the design (modelled
  play of at most 0.1 mm, or a third of the contact distance when less; a larger play is no
  opening) — `joint_gap` only on an assembly `contact()` case (`E0816` on a single part, and on
  a `tied()` case: a tied face never opens, so its gap is zero by the model, not a
  measurement), and only `<=` / `<` (an upper bound). When no contact joint has faces that touch
  in the design on both mesh levels (all play, nothing within the contact distance, every joint
  glued) the gap measured nothing: `W0808` (INDETERMINATE), never `0 mm`. The joint rims (where an interface, a tied
  thread zone or a head's bearing ends) and each member's sharp re-entrant edges are edge zones
  like a fixture's rim (above): a singular peak there (the start of a thread's tie, a contact
  pair's boundary, a dovetail root, a screw head's edge) does not count in the member's safety
  factor and is a `W0816` naming the member.
  Both mesh levels are solved; each member is gated like a part, the joint gap on its OWN
  scale: its change between the levels relative to the larger gap (at least 0.05 mm, half the
  touching play — or the assembly's own deflection when that is smaller) within the 5 %
  deflection tolerance, else `W0802` — a gap doubling from 0.02 to 0.04 mm is no settled value
  however compliant the assembly, and on a stiff one deflecting 0.02 mm a gap growing from
  0.010 to 0.012 mm (a tenth of the deflection) is not either.

  *Stiffness comparison:* a FEM obligation may compare two deflections —
  `max_deflection(a, c) <= k * max_deflection(b, d)` (`k > 0`, a plain number; each part its own
  case's; anything else `E0805`). The compared side is its envelope (upper bound), the
  reference its SMALLER mesh level (a lower estimate), so a pass is never the mesh's doing.
  Give both cases the same supports, loads and mesh size.

  *Cost:* nonlinear contact uses Newton iterations at each load increment. Give a
  large part an explicit mesh size (3–5 mm) and compare against `tied()` first.
  `DATUM_FEM_TIMEOUT` sets the deadline for each mesh or solve in seconds (default 600).
  Datum kills the Gmsh worker at its deadline. The native solver cancels at computation
  checkpoints and waits for an active library call to return. Exceeding a deadline reports
  `W0803`. A contact solve that cannot find equilibrium reports `W0807`. The cache key covers every
  member's geometry and pose, material and print model, the joint model, the fasteners and the
  contact distance.
- **Tools.** Install the Gmsh shared library (`apt install libgmsh-dev`). Set `DATUM_GMSH_LIBRARY`
  to select a library file or `DATUM_GMSH` to opt into a legacy executable. The structural solver
  is built into datum.
  `DATUM_FEM_SOLVER=cpu|auto|cuda` selects CPU execution, automatic selection (the default),
  or explicit NVIDIA cuDSS. The GPU path solves eligible symmetric positive-definite systems
  in double precision. `DATUM_CUDSS_LIBRARY` selects a cuDSS shared library and
  `DATUM_CUDART_LIBRARY` selects its CUDA runtime. A missing mesher is INDETERMINATE `W0801`
  with the install hint, exit 3. Results are cached by content (`DATUM_FEM_CACHE`, `off` disables;
  capped at `DATUM_FEM_CACHE_MAX_MB`, default 256 MiB, least recently used evicted), so an unchanged
  rerun is instant and gives identical numbers; a result that cannot be cached is only a note.

### 9.3 Retained joints — `ball_joint`, `hinge_joint`, `joint`

A joint that is MEANT to move (a chain link's ball, a lid's hinge) is the only legal way to
leave a rotational freedom between two printed parts — and datum proves it cannot fall apart.
A builder makes BOTH mating features from a small spec, sizing every fit from the print
process; `joint(...)` joins the parts they are fused into.

| Builder | Signature | Returns |
|---|---|---|
| `ball_joint(d, tilt, twist, style [, material [, hold [, max_insert]]])` | `(Length, Angle, Angle, style[, Material[, Force[, Force]]])` | `Joint` |
| `hinge_joint(d, width, lo, hi, style [, material [, hold [, max_insert]]])` | `(Length, Length, Angle, Angle, style[, Material[, Force[, Force]]])` | `Joint` |

- `d` — the ball / pin diameter; `width` — the hinge barrel length.
- **Operating range.** A ball's neck tilts up to `tilt` (`[0°, 90°)`) from the socket axis in
  ANY direction and twists up to `twist` (`[0°, 360°]`; `180°` or more = unlimited) either way
  about itself. A hinge turns from `lo` to `hi` (`lo < hi`, at most a full turn) about its axis.
- **`style`** is a bare word: `keyed` — the feature has two FLATS and passes the receiver's
  SLOT only at an assembly pose OUTSIDE the range (a ball twisted 90° about its neck; a pin
  turned 90° from the middle of its range); `snap` — a round feature passes the receiver's
  narrower opening by spreading elastic FINGERS (ring-segment cantilevers in a ball socket,
  rectangular jaws in a hinge clip), assembled once; `snap_repeated` — the same, sized for
  repeated assembly. Anything else is `E0721`.
- `material` (snap only) — size the fingers for this filament instead of the most demanding
  one; `hold` (snap only) — the required pull-out force (default `0.5N`, which is NOT derived
  from any load — the proof table says so; set it from the real load); `max_insert` (snap only)
  — the largest force the joint may need to press together by hand (default `50N`). A keyed
  joint takes none of them (`E0720`). `d` ≤ 500 mm, forces ≤ 10 kN (`E0720`); sizing is a
  bounded, fuel-metered search (`E0300` if the budget runs out).
- **Snap sizing** keeps margins: worst-case finger strain ≤ 0.8 × the permissible strain,
  proven pull-out ≥ 1.25 × `hold` and worst-case insertion force ≤ 0.8 × `max_insert` (40 N of
  the default 50 N). The finger model is a constant-section cantilever loaded at the hook edge,
  which sits inside the finger's centreline — its axial load's moment and friction (μ ≤ 0.6 on
  insertion; none credited on pull-out) are included. Without a named `material` the fingers
  must hold with the softest filament AND press in with the stiffest — with the default `hold`
  and `max_insert` no snap joint sizes that way (`E0722`): name the material. With the defaults
  and `pla` fingers a snap ball sizes from about `d = 9.5mm`, a snap hinge from about
  `d = 9mm` (else `E0722` with the limiting numbers); expect long fingers (≈ 5–6 × `d`: the
  pull-out lower bound is far below the insertion upper bound at worst-case tolerances).
- **Fits come from the process** (`process fdm { … }`, read when the builder runs): cavity /
  bore = `d + 2 × running_clearance`; gaps inside one part (finger slits, finger-to-seat) ≥
  `print_in_place_clearance`; the opening is `d − 2 × tolerance − margin` (tolerance = the
  larger of `xy_tolerance` / `z_tolerance`, ± on a size; margin = `2 × line_width`); walls and
  fingers are at least the shell depth (`perimeters × line_width`). A keyed joint's slot and
  flats are solved together so the full width stays across the slot over the range. A request
  with no printable geometry is `E0722` naming the limit (e.g. the largest feasible tilt).

**Fields of a `Joint`** (`j.<field>`, `E0724` otherwise): the features `ball` + `socket`
(ball joint) / `pin` + `barrel` (hinge) / `peg` + `socket` (peg) — plus `lock` for a locked
joint — `Solid`s modelled in the **joint frame** — and the
`Length`s `mover_top` (the mover's attachment plane above the joint centre), `receiver_bottom`
(the receiver feature's bottom, below the centre) and `receiver_width` (its outer width).

**The joint frame.** Origin = the joint centre (ball centre; a point on the hinge axis midway
along the barrel); `+Z` = the OPENING axis — the mover comes in along `−Z` and would come out
along `+Z`; the mover's body attaches on the `+Z` side (at `z ≥ mover_top`), the receiver's on
the `−Z` side (at `z ≤ −receiver_bottom`); a hinge turns about `+X`. Place each feature with
`move` / `rotate` (only — that is how `joint` traces it back to its builder), fuse it into its
part, and pass the PLACED features: `joint(receiver_feature, mover_feature)` (order is free).
It provides a located interface on each (mate frame = the placed joint frame) and places the
parts with their joint frames coincident (the NEUTRAL pose). A `Ball` joint removes the three
translations and leaves the rotations INTENTIONALLY free; a `Hinge` leaves only the turn about
`+X`. Both features must end up in two different members of ONE emitted deliverable
(`E0723`). A program may `emit` several deliverables (a jointed assembly next to a loose pin,
a calibration coupon): every joint is proven inside the deliverable that holds both of its
parts — against that deliverable's own connector solve and geometry, exactly as if it were
emitted alone — at `check`, before every write, in `verify` and in `assembly`'s proof table.
A joint whose two parts are emitted as two SEPARATE deliverables joins nothing (`E0723`). The
located-frame checks (`E0364` / `E0365`) run in every deliverable too.
(`datum assembly` analyses each emitted assembly on its own — §14.)

```datum
fn main() {
    process fdm;
    let j = ball_joint(10mm, 20deg, 360deg, snap, pla);              // fingers sized for PLA
    let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);   // socket on the cup's bar
    let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock);
    cup.material = pla;                                               // snap fingers need one
    let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);      // ball hangs into it
    let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
    hanger.material = pla;
    joint(sock, ball);
    emit assembly(cup, hanger);
}
```

**Proofs** (every size at its worst within each part's RESOLVED tolerance — a part printed
less accurately than the joint was sized for is caught):

| proof | keyed | snap |
|---|---|---|
| assembleable | at the assembly pose the flats / ball / neck pass the slot (`E0727`) | finger strain ≤ the material's permissible RECOVERABLE snap strain — across layers (× Z knockdown) unless the joint axis lies in the receiver's layer plane (normal to its build direction, the receiving part's `print_up` — default its `+Z`) (`E0728`); insertion force ≤ 50 N (`E0729`) |
| retained | over the WHOLE operating set the width across the slot beats the opening by the margin — Lipschitz-certified sampling, so no dip hides between samples (`E0730`); an escape pose inside the range is `E0731` | the feature overhangs the opening by the margin (`E0730`); the proven pull-out force ≥ `hold` (`E0732`) |
| free | no binding in the cavity / between the cheeks; the neck clears the opening over the tilt cone (`E0733`) | the same, plus clearance under the hooks |
| kernel | both placed features survive INTACT in their parts (a later cut that removes more than a quarter of one extrusion voxel of them is `E0736`) and no other material of the parts enters the joint's keep-out space — finger flex room, cavity / bore, slot, insertion path (`E0739`); either voids the analytic verdicts; both features are ATTACHED — each jointed part is one piece of material (`E0740`) and each feature is fused to the rest of its part over at least `max((2 × shell)², 2 × max(max_insert, hold) / σ_z)` (capped at the builder's attachment face; `E0741`); the bodies never collide over the operating set (`E0734`; the mover's material above the receiver feature's analytic clear height — `2 × running_clearance` below `j.mover_top` — is checked against the receiving part's rest only); a pull along the opening axis at the operating poses and in 26 directions at the neutral pose is blocked — disagreement with the analytic proof is `E0735`; the joints' assembly motion is free (insertion order; `E0737` before a write) | same |

**Reachable poses.** Retention is required wherever the joint can be moved WITHOUT force: a
ball's neck can tilt until it meets the socket rim (the physical stop, worst case), so
retention is certified up to that stop, not only over the operating tilt (a snap ball's sphere
is retained alike at every tilt; prying the neck past the stop is a force case the proof does
not claim). The proof table prints the stop (`reach`) and, for snap joints, the PROVEN pull-out
force next to the required hold — marked "(default, not derived from loads)" when `hold` was
not given; a snap joint pulled apart along gravity on the default hold is `W0722`. A builder
feature fused into a part but never joined is `W0723` (`E0738` when both mating features are):
its joint is not proven in this design, so for the exit code and the pre-write gate it counts as
INDETERMINATE (exit `3`, nothing written unless `--allow-indeterminate`).

The analytic proofs run in `datum check`; the kernel ones before any file is written. A keyed
joint that passes is still **CONDITIONAL** (`W0720`): it names the escape pose and how far it
lies beyond the range ("comes apart if twisted 90° about the neck") — only `snap` (or a proven
retaining part) is unconditional. An undecidable proof is `W0721` (INDETERMINATE).

**Enforcement (D13).** `build -o`, `export` and `assembly -o` run every joint's proofs BEFORE
writing (the proofs and the insertion order of an UNCHANGED design are reused from the
gate-verdict cache, `DATUM_GATE_CACHE` — AGENTS.md; `note: gate verdict reused from cache`): a FAIL writes nothing (exit `1`); an INDETERMINATE writes nothing (exit `3`) unless
`--allow-indeterminate`. `verify` runs them too; `assembly` prints a per-joint proof table.
Insertion: a keyed joint is assembled by turning to its assembly pose, then a straight push
(the turn itself is swept); a snap joint passes its partner's hooks through a CERTIFIED
interference region (the proven finger deflection, hook rim only, along the joint axis) —
every other overlap or obstacle is still a collision.

#### Locked snaps and pegs — `snap_locked`, `peg_joint` (W5c)

An elastic snap's proven pull-out is a small fraction of its insertion force (a Ø14 mm PLA
snap ball reaches about 1 N at ≤ 80 N of insertion), so it cannot survive handling loads (a
chain lifted by one link). A **locked** snap snaps in softly, then a LOCK COLLAR blocks the
fingers: the ball is retained by the hooks' STRENGTH, not their stiffness.

| Builder | Signature | Returns |
|---|---|---|
| `ball_joint(d, tilt, twist, snap_locked [, material [, hold [, max_insert]]])` | as `ball_joint` | `Joint` with `j.ball`, `j.socket`, `j.lock` |
| `peg_joint(d, snap_locked [, material [, hold [, max_insert]]])` | `(Length, style[, Material[, Force[, Force]]])` | `Joint` with `j.peg`, `j.socket`, `j.lock` |

- **The socket** is the snap socket with a smaller hook opening (the ball still overhangs it
  by the margin with the fingers pushed out to the collar's worst-case gap), every third
  finger position a DETENT PAWL (no hook — it never touches the ball; bonded to the seat
  below and free above, the seat notched behind it) carrying a detent bump (30° lead-in
  under, a 40° hold face on top) and a STOP LEDGE (a flat bearing underside at most 1.5 line
  widths wide on a 45° support — self-supporting, rigid from below — and a 30° lead-in on
  top), and a base FLANGE under the collar. The hook fingers' outer tops rise above the
  hook edge (the collar's reaction there balances the hook's eccentric pull), and their roots
  and the slit ends are rounded (radius `min(slit / 2, print_in_place_clearance)`). No sharp
  re-entrant corner or knife edge lies on the tension's load path (a socket link's
  `joint_tension` FEM converges): the socket's FOOT is a concave fillet round its base disc,
  tangent to the plate it is fused to (`2 × shell − running_clearance`, at most what keeps the
  flange — that much narrower than the collar — under the parked collar's bore by a line
  width); the flange's corner with the core is filleted (a line width, under the parked
  collar); the cup's rim is rounded by a line width; and where the notch behind a pawl would
  leave the cup thinner than a line width, it opens onto the ball.
- **The lock** (`j.lock`) is its OWN part (give it a material): a ring — printed flat, no
  overhang, its hoop in the layer plane — whose bore fits over the finger tips with the
  running clearance, with a pocket over each pawl. It is SYMMETRIC about its mid-height (the
  same wall and pockets above and below its band), so it works either way up. It is CAPTIVE
  once parked: before the ball
  it is pushed down over the finger tips (only the pawls flex) onto the flange; it can then
  neither come back up (the flat ledges) nor fall off (the flange). After the snap it is slid
  up `travel` until its bottom band clicks over the detent bumps and stops at the ledges.
  Locked, the fingers' outer top corners bear on the bore's cylinder — a radial contact, so
  the fingers' push makes no force along the axis.
- **A peg** is the same locked socket with three special positions left EMPTY as key slots
  and three radial KEY FINS on the peg (at 120°): every rotation is held, so `joint(sock,
  peg, lock)` removes all six DOF (a rigid, retained snap — for paddles on chain links). The
  fins slide in their slots with a close fit (0.05 mm per side over the tolerance), so the
  peg is held within its FIT PLAY — a few degrees of tilt and twist at worst case, reported
  as `W0725`; that play is its operating set (the free motion, the collar's and the moving
  body's clearances are all checked over it).
- **Joining**: `joint(sock, ball, lock)` (the collar is the THIRD operand, placed with the
  same `move`/`rotate`s as the socket: `move(j.lock, …)` is the LOCKED position). It records
  the joint connector plus a `Lock` connector that locates the collar on the socket. Joined
  with only two operands, the joint is UNLOCKED — the elastic snap — and `W0724` says so (its
  retention then needs the elastic pull-out ≥ `hold`).
- **Sizing** (from the design-level `process fdm`): the hook fingers' thickness and length
  together — the shortest finger whose insertion strain and force pass (≤ 0.8 × the
  permissible strain, ≤ 0.8 × `max_insert`; only the hook fingers bear) and whose LOCKED
  strength proves 1.25 × `hold` (at the 70 % design allowable, `K_t`, the worse of a fixed
  and a propped finger) — the pawls from the detent (hold ≥ 1.25 × the 1.5 N incidental
  load), the collar wall from its hoop, the parked position low enough that the spreading
  fingers clear it, and `j.mover_top` so that the moving body clears the collar up to the
  neck's physical tilt stop at the socket rim (a peg: over its fit play). A Ø14 mm PLA ball
  sizes for `hold` 23.8 N at `max_insert` 50 N with a 28.67 mm deep, 25.56 mm wide socket
  (insertion ≤ 38.0 N per snap, locked pull-out ≥ 29.8 N proven ≥ 1.25 × 23.8 N, elastic ≥
  0.42 N, detent ≥ 1.87 N). Infeasible: `E0722` (also a process whose tolerance makes the stop
  ledges' flat wider than 1.5 line widths). `snap_locked` on a hinge, or a peg without it, is
  `E0721`.

**Locked proofs** (worst case, each part's resolved tolerance, material and print
orientation; the table prints a `lock` row and the locked hold):

| proof | what is shown | code |
|---|---|---|
| assembleable | the hook fingers' elastic snap, as `snap` (strain, insertion force) | `E0728` / `E0729` |
| retained (locked) | the ball overhangs the opening with the fingers out to the collar (gap + tolerances + the collar's hoop growth) by the margin; the LOCKED pull-out by strength ≥ 1.25 × `hold`, every mode at 70 % of the tabulated strength: the finger roots (tension + bending across layers; the worse of a finger fixed at the collar and one propped by it, `K_t` at the rounded root and the hook's transition), the hook ledges (interlayer shear), the collar's hoop, the neck — the pull shared by at least half the hook fingers | `E0730` / `E0743` |
| lock | the parked collar clears the spreading fingers while the ball snaps in; the collar's band fits between the bumps and the ledges (it reaches its locked position); the detent holds ≥ 1.5 N; locking needs ≤ 0.6 × `max_insert`, parking ≤ `max_insert`; the pawls' strain ≤ the permissible snap strain and their flexed faces clear the ball and the seat; the ledges and the flange overlap the band by a line width (rigid stop, captive); the bore covers the finger tops at every rattle position (no axial unlock force); the moving part's body (and a peg's key fins) clears the collar at every reachable tilt (up to the neck's stop; a peg: its fit play); no friction walk (the detent's hold face is not self-locking, so no load cycle ratchets the collar down, and the finger tips' axial travel under load — stretch + tilt swing — stays below the bump ramp's height); printable (the stop ledges' flat ≤ 1.5 line widths; claimed for a socket printed joint-axis up and a collar on its end, else INDETERMINATE `W0721`); the collar clears the neck up to its tilt stop | `E0744` |
| free (peg) | the key fins clear their slots (all rotations held within the fit play, `W0725`) | `E0733` |
| kernel | the collar is intact in its part (`E0736`) and its part one piece (`E0740`); its travel path — the ring it slides in, flange to top — holds no other material of either jointed part (`E0742`); the free motion is checked with the collar in place, over every reachable pose (a ball up to its neck's stop at the rim, a peg over its fit play) | `E0742` / `E0734` |
| assembly | the collar withdraws only down to its parked position through its certified detent, and while it is locked neither jointed part can be withdrawn: the order is the socket, the ball, then the lock. In a ride's OPEN-chain assembly (§9.4) every collar is parked when its link joins the chain and locked right after its own joint's snap, before the next link (the chain is handled locked); the closing joint's collar stays parked through the lay-in and the closing snap (its `E0767` room sweep) and locks last, after it — each lock a checked step (the collar's slide through its detent) | `E0737` / `E0742` |

#### Tongue snaps — `tongue_joint` (W5d)

A compact, RIGID attachment of a flat-printed part (a paddle) to a plate (a chain link) that
no elastic snap or peg fits: a flat TONGUE pushed up through a slot into a SEAT, LOCKED by its
own geometry — there is no lock part.

| Builder | Signature | Returns |
|---|---|---|
| `tongue_joint(t, plate, snap_locked [, material [, hold [, max_insert]]])` | `(Length, Length, style[, Material[, Force[, Force]]])` | `Joint` with `j.tongue`, `j.seat`, `j.slot` |

The features are modelled in their natural frame: origin on the MOUNTING face (the underside
of the receiving plate), `+z` up into the seat, `x` the tongue's thickness `t`, `y` its width;
`plate` is the receiving plate's thickness.

- **The tongue** (`j.tongue`, the moving part's feature): a plate `t` × `width` from the
  mounting face up, with one through-hole (along `x`) near its top. Attach the moving part's
  body below the mounting face (`j.mover_top` = 0) and inside the slot's footprint where it
  meets it (a body wider than the slot stays clear of the plate's underside — `E0734`
  otherwise). Print it lying flat (`x` its build direction).
- **The seat** (`j.seat`, the receiving part's): a base block `plate` thick with a close-fitting
  slot; two ARMS at ±x standing on it, each with an inward HOOK at its top (a 30° lead-in below,
  a flat top flush with the arm's); two POSTS at ±y whose C-grooves guide the tongue's edges
  and whose 45° CEILINGS stop it from above. Print it `+z` up. Its envelope: `|x| ≤
  j.receiver_length / 2` (plus the arms' outward flex room while the tongue passes — keep it
  free), `|y| ≤ j.receiver_width / 2`, `0 ≤ z ≤ j.receiver_bottom`.
- **The slot** (`j.slot`): the passage through the receiving plate — cut it FIRST, then fuse
  the seat: `let link = fuse(cut(plate, j.slot), j.seat);` (a plate left in the passage is
  `E0739`).
- **Joining**: `joint(seat, tongue)` (two operands) records a `Peg` connector — every DOF
  removed. Assembly: push the tongue straight up until both hooks click into its hole.
- **Why it is locked**: a pull presses the hole's top on the hooks' flat tops — the arms carry
  it in compression and the hooks' inboard load bends them INTO the hole (against the tongue),
  never outward; nothing the joint carries opens an arm, so it is retained by STRENGTH. Pushed
  up it stops on the ceilings; sideways and in every rotation in the grooves — its FIT PLAY,
  reported as `W0725` and covered by every proof.
- **Sizing** (from the design-level `process fdm`): the hooks from the retention margin and the
  fits, the arms' width / thickness / length from the locked strength (`1.25 × hold` on ONE
  hook — the tongue may sit against one arm — at the 70 % design allowable with `K_t`, the arms
  propped by the tongue only as far as the worst-case gap closes) and the insertion strain and
  push (≤ 0.8 × the permissible strain across the seat's layers, ≤ 0.8 × `max_insert`), the
  tongue's bars and the posts; of all that pass, the most compact seat (the smallest circle
  round its footprint). A 5 mm PLA tongue on a 5 mm plate sizes for `hold` 26 N at `max_insert`
  50 N with a seat `|x| ≤ 4.95` (6.3 with the arms' flex room), `|y| ≤ 5.95`, 29.1 mm tall:
  insertion ≤ 27.9 N, locked ≥ 32.6 N, play 2° tilt / ±6° twist / 1.05 mm axial. Infeasible:
  `E0722`; a style other than `snap_locked`: `E0721`.

**Tongue proofs** (worst case, each part's resolved tolerance, material and print
orientation):

| proof | what is shown | code |
|---|---|---|
| assembleable | the arms' strain (across the seat's layers) and the snap push | `E0728` / `E0729` |
| retained (locked) | the deeper hook overlaps the hole's top by a line width; the locked pull-out by strength ≥ 1.25 × `hold`, one hook bearing, 70 % of the tabulated strength with `K_t`: the arms (compression + bending, propped), the hooks (interlayer shear, bending), the tongue's bar over the hole and its side bars, the bearing | `E0730` / `E0743` |
| free | rigid within its fit play (the slot and the grooves; the axial play to the ceilings); the hooks clear the hole's sides and each other over it | `E0733` |
| lock | locked by its own geometry; the hooks click in with room under the ceilings, which stop an upward push before the hole's edge reaches the hooks' lead-ins; printable (seat `+z` up, tongue flat — else INDETERMINATE `W0721`) | `E0744` |
| kernel | the features intact, nothing in the passage / the arms' flex room / above the mounting face (`E0739`), both attached, extraction blocked, the bodies free over the fit play; the order: the receiving part, then the tongue's | `E0736`–`E0741` / `E0734` / `E0737` |

#### Dovetails — `dovetail_joint` (a split part joined again)

A part too big for the printer is split in two and joined again RIGIDLY: TAILS on one half
slide into SOCKETS of the other, onto a printable 45° stop, and a screw / bolt between the
halves holds the one direction a dovetail leaves free. Several tails along one seam are the
same builder placed several times.

| Builder | Signature | Returns |
|---|---|---|
| `dovetail_joint(neck, depth, height [, angle [, hold [, fit]]])` | `(Length, Length, Length[, Angle[, Force[, Length]]])` | `Dovetail` |

- `neck` — the tail's width at the seam; `depth` — how far it reaches across the seam;
  `height` — the plate's thickness at the seam (the tail is that tall); `angle` — each flank's
  angle from the seam normal, `[5°, 30°]`, default **14° ≈ 1:4** (an FDM tail 8–12 mm deep
  undercuts by 2–3 mm per side, far beyond the printed tolerances, while the wedge force on the
  flanks stays `hold / (2 sin 14°) ≈ 2.1 × hold`; the woodworker's 1:6–1:8 needs fits a printer
  does not hold); `hold` — the pull-apart force ONE tail must carry (default `50N`, NOT derived
  from any load: `W0787` says so); `fit` — the per-side sliding fit, default the design-level
  size tolerance + 0.05 mm (`max(xy_tolerance, z_tolerance)`; 0.25 mm with the defaults). Bad
  arguments, a plate lower than 3 × its stop ledge or a tail too short for a straight flank:
  `E0793`. Positional only.
- **The builder frame** (`d.tail` / `d.socket` are modelled in it; place both with the SAME
  `move` / `rotate`): origin on the SEAM at the plate's BOTTOM, `+x` across the seam into the
  socket half (the tail sticks out along `+x`), `y` along the seam, `+z` up through the plate.
  The tail goes in along `−z` and comes out along `+z`. Put the two halves' seam faces on
  `x = 0` and the plate's bottom on `z = 0`.
- **`d.tail`** — fuse it into the tail half: the trapezoid (root fillets at the neck, reaching
  1 mm back into the half), its bottom edge along both flanks and the tip chamfered 45° by the
  ledge size (`d.ledge` = tolerance + 2 line widths, ≥ 1 mm).
- **`d.socket`** — cut it from the other half, LAST: the tail grown by the fit (exact on the
  fillets, mitred at the tip), through the plate, minus a 45° LEDGE along both flanks and the end
  at the bottom — the STOP the chamfer lands on. Both 45° faces print without support with the
  halves `+z` up (or down).
- **Fields** (`E0793` otherwise): `tail`, `socket` (`Solid`); `neck`, `tip`, `depth`, `height`,
  `fit`, `ledge`, `root_radius`, `root_width` (`Length`); `angle`.
- **Joining**: `joint(socket, tail)` with the PLACED features (either order; `E0794` for two
  tails, features of different dovetails, or a socket / tail that is not in two different
  members of one emitted assembly). It records a located `dovetail` connector: the frames
  coincide, the tail SEATED on the ledge.
- **DOF**: a dovetail holds the pull apart across the seam (`x`), the slide along it (`y`), both
  tilts and the spin, and the push further in — everything but the slide back OUT along `+z`.
  A screw or bolt between the halves (`bolt(…)` / `screw(…)`, any axis) removes that one, so
  the DOF check finds zero; without one the tail half is pending a lift-out proof like a nest's
  (`E0366` "not held in its dovetail" when nothing else holds it). The insertion search slides
  the tail half in along `−z`; the mounting instructions read "Slide the 2 dovetail tails of
  `a` into their sockets in `b` until they sit on the stop ledges, moving down (−Z). Then bolt
  `a` to `b`".

```datum
// examples/dovetail_split_block.datum (excerpt): two tails + one M3 screw across the seam.
let d = dovetail_joint(10mm, 9mm, 10mm, 14deg, 80N);
let t1 = move(d.tail, 0mm, -15mm, 0mm);
let s1 = move(d.socket, 0mm, -15mm, 0mm);
let t2 = move(d.tail, 0mm, 15mm, 0mm);
let s2 = move(d.socket, 0mm, 15mm, 0mm);
let tail_half = fuse(cut(move(box(30mm, 60mm, 10mm), -30mm, -30mm, 0mm), pilot), t1, t2);
let socket_half = cut(cut(cut(move(box(14mm, 60mm, 10mm), 0mm, -30mm, 0mm), clear), s1), s2);
joint(s1, t1);
joint(s2, t2);
bolt(tail_half.screw_hole, socket_half.screw_hole, cap_screw(M3, 20));
emit assembly(socket_half, tail_half);
```

**Dovetail proofs** (worst case, each half's resolved tolerance `tm` / `tr`, material and
`print_up`; analytic in `datum check`, measured on the built halves in `datum assembly`):

| proof | what is shown | code |
|---|---|---|
| retained | the tip (−`tm`) overlaps the socket's narrowest section (where the root relief ends, +`tr`, + the fit) by the retention margin (2 line widths) per side — it cannot be pulled out across the seam; MEASURED: the tail pulled apart past its worst-case play meets the socket half | `E0795` |
| fit | tightest gap `fit − (tm + tr)/2 ≥ 0.05 mm` (not jammed); the fit at most the process' `running_clearance` (its own sliding fit — not loose beyond it); the chamfer overlaps the ledge by a line width (it cannot drop past its stop); reports the play before the screws (apart / along the seam / twist, one tail alone); MEASURED: seated it clears, lifted off the ledge it slides 0.8 × fit sideways freely, pushed half a ledge further it meets the ledge | `E0796` |
| strength | the pull-apart `hold` at `1.25 ×`, 70 % of the tabulated strength (the joints' rule): the neck in tension with the root fillet's `K_t` (in the layer plane when the pull is, else across layers), the ears in interlayer shear, the flanks' bearing under the wedge force | `E0797` |
| printable | in each half's `print_up` no face of the tail / socket overhangs beyond the process' `max_overhang` (45° FDM: the chamfer and the ledge are exactly at it); a flat face looking down only on the bed — MEASURED: at the part's lowest point along `print_up` | `E0798` |
| intact | MEASURED: the tail is material of its half AND attached to it — the half is one piece and the tail shares a face with the rest of it over at least its neck section `neck × (height − ledge)` (a tail fused in across a gap is wholly material of the half, yet falls off); nothing of the socket half is left in the socket | `E0799` |

The fixture's numbers (PLA, defaults): undercut 1.48 mm ≥ 0.9 mm; gap 0.05–0.45 mm; play
before the screw 1.86 mm apart, ±0.46 mm along the seam, ±6.4° twist per tail; capacity 1224 N
(the flanks' bearing; neck 1495 N with `K_t` 2.12) ≥ 1.25 × 80 N; measured: pulled 4.4 mm apart
the tail overlaps the socket half by 70.9 mm³, pushed 0.55 mm further it meets the ledge.
`datum assembly` prints a table of every dovetail; a measured FAIL is exit 1, an unmeasured
proof (no kernel) `W0789` and exit 3. A dovetail built but never joined is `W0788`. The
measured proofs run in `datum assembly` only (like a nest's retention), not in the pre-write
gate of `build -o` / `export`.

#### Stacked laps — `lap_dovetail` (opposed dovetails in two layers)

The stronger split: along the seam the two halves OVERLAP. Half A keeps the UPPER layer of the
plate there, half B the LOWER layer, and the layers lie on each other (the LAP) over the whole
seam. Each layer carries dovetail tails that reach past the lap into the other half's
full-thickness region — A's upper tails into sockets in B's upper half, B's lower tails the other
way into sockets in A's lower half — and printed screws go vertically through BOTH layers (a
clearance hole in A, the thread only in B). A is lowered onto B: its tails drop into B's sockets,
its sockets over B's tails, until its layer rests on B's — the LAP FACE is the stop. No ledge, no
chamfer, no fillet.

| Builder | Signature | Returns |
|---|---|---|
| `lap_dovetail(neck, depth, height [, angle [, hold [, fit]]] [, supported])` | `(Length, Length, Length[, Angle[, Force[, Length]]][, supported])` | `Dovetail` |

- The arguments are `dovetail_joint`'s; `height` is the LAYER's thickness (the tail is that tall).
  `depth`, `height` ≥ 1 mm (`E0793`). The optional last bare word `supported` says the halves are
  printed WITH SUPPORT under the features' faces that look down above the bed (below).
- **The builder frame**: origin on the SOCKET half's seam face at the LAP PLANE, `+x` into the
  socket half, `y` along the seam, `+z` up through the layer. `d.tail` is the plain trapezoid
  `0 ≤ z ≤ height` (reaching 1 mm back into its layer, its neck corners SHARP); `d.socket` the tail
  grown by the fit (mitred at the tip), a POCKET from `z = 0` (its floor = the lap plane, the stop)
  up through `z = height + 1`. Fields as `dovetail_joint` (`ledge` and `root_radius` are 0).
- **The two layers**: an UPPER dovetail (A's tail into B) is placed with `move(d.tail, x2, y, zl)`
  (`x2` = B's step, the lap's end); a LOWER dovetail (B's tail into A) is the SAME features turned
  180° about the seam's `y`, `move(rotate(d.tail, 0, 1, 0, 180deg), x1, y, zl)` (`x1` = A's step):
  its tail points the other way and hangs below the lap plane, its socket opens downward. Use one
  `lap_dovetail` per layer thickness. Keep the vertical faces between the halves a fit apart
  (A's layer ends at `x2 − fit`, B's starts at `x1 + fit`), so only the lap face, the flanks and
  the screws position them.
- **Joining** and **DOF**: `joint(socket, tail)` per tail (a `dovetail` connector, as above).
  Both opposed dovetails hold everything but the SAME motion — A lifting off B; the screws hold
  it (their heads on A), so the DOF check finds zero, and without them A is loose (`E0366`). The
  mounting instructions read "Lower `a` onto `b` (its 3 dovetail tails into their sockets in `b`
  and its 3 dovetail sockets over the tails of `b`) until it rests on the lap, moving down (−Z)",
  then the screws.
- **Proofs** (per tail, as above): retained (the tip overlaps the socket's mouth by the margin —
  no fillet relief), fit (the sliding fit; the stop is the floor, no ledge overlap; MEASURED:
  lifted 0.1 mm off its floor it slides 0.8 × the fit sideways freely, pushed 0.5 mm into its
  floor it meets it), strength (the neck with the stress concentration of a SHARP printed corner
  — the notch formula's cap, `K_t` ≈ 6 — the ears, the flanks over the whole layer), printable
  (walls vertical; a flat face looking down — an upper tail's lap face, a lower socket's lap face
  — on the bed, else `E0798`, or with `supported` "printed ON SUPPORT"), intact.
- **Printing a lap.** In an upright upper-layer half its layer, its upper tails and the ceilings
  of its lower sockets look DOWN above the bed: a stacked lap needs support under the upper
  layer unless that half prints upside down (a flat top). B, the lower-layer half, prints
  without support.
- **Insertion.** Nothing of B may lie ABOVE a socket in B's upper half (a tube or boss over the
  socket traps A's tail: no insertion order).

```datum
// examples/lap_dovetail_block.datum (excerpt): one dovetail per layer, two printed M6 screws.
let d = lap_dovetail(10mm, 6mm, 5mm, 14deg, 60N, supported);
let tail_o = move(d.tail, 12mm, 0mm, 5mm);                          // upper: A into B
let sock_o = move(d.socket, 12mm, 0mm, 5mm);
let tail_u = move(rotate(d.tail, 0, 1, 0, 180deg), 0mm, 0mm, 5mm);  // lower: B into A
let sock_u = move(rotate(d.socket, 0, 1, 0, 180deg), 0mm, 0mm, 5mm);
…
joint(sock_o, tail_o);
joint(sock_u, tail_u);
screw(loch1, s1.gewinde);
screw(loch2, s2.gewinde);
emit assembly(lower_half, upper_half, schraube_1, schraube_2);
```

---

### 9.4 Rides — a closed chain on a track (`ride`, `tensioner`)

A chain of links that runs round a track (a conveyor belt, a bicycle-style chain) is ONE
connector: `ride(...)` puts every link on the track at once and closes the loop — the links
are never placed one by one, and never by a coordinate.

| Form | Signature | Returns |
|---|---|---|
| `tensioner(points, direction, lo, hi [, idler])` | `([Count], (n, n, n), Length, Length [, Solid])` | `Tensioner` |
| `wheel(part, center, axis, pitch_radius)` | `(Solid, (Length, Length, Length), (n, n, n), Length)` | `Wheel` |
| `ride(track, path, links, phase [, tensioner] [, wheels])` | `(Solid, Path, [Solid], Length [, Tensioner] [, [Wheel]])` | `()` (a statement) |

- **`track`** — the solid the path is DRAWN IN: the track part, or a feature it is built from
  (a channel cutter, a rail) — the path's points are FEATURE-LOCAL coordinates in its modelling
  frame, carried into its assembly member like a locator.
- **`path`** — a `closed_point_path(...)` (an open path, an arc or a helix is `E0750`): the line
  the links' JOINT CENTRES ride on (usually the channel's centre line at joint height — the same
  point list the channel is swept along, or an offset copy). Its `up` is the links' up.
- **`links`** — the links in CHAIN ORDER (the direction of travel = increasing arc length along
  the path), at least 3, each its own member of the emitted assembly. Every CONSECUTIVE pair —
  and the last link back to the first — must be joined by exactly one retained joint (§9.3:
  `joint(socket, ball)`), else `E0752`. Joint `k` is the one between link `k-1` and link `k`.
- **`phase`** — the BUILD PHASE: the arc length (from the path's first point) of link 0's REAR
  joint centre (the joint it shares with the last link). The assembled pose, the STEP export and
  every static check use it.
- **`tensioner(points, direction, lo, hi [, idler])`** — the path points (0-based indices) that
  slide rigidly by `t · direction` for a travel `t ∈ [lo, hi]` — a sliding idler end; the loop is
  closed by solving `t` (it cannot be stated). `direction` is three bare numbers in the track's
  frame. The optional `idler` (a part, or a feature of one) is MOVED by the same `t · direction`,
  together with every part placed through it — give it a seat connector (a `glue` / `bolt` …) at
  its `t = 0` position. Without a tensioner the loop must close on the bare path at every phase,
  which a real (polygon-effect) loop never does.
- **`wheel(part, center, axis, pitch_radius)`** — a part the chain TURNS as it passes (a
  sprocket, an idler roller): it rotates about the axis through `center` (both in the track's
  frame, like the path) by one TOOTH ANGLE `2·asin(pitch / 2R)` per pitch of chain passing its
  pitch circle (radius `R` = `pitch_radius`) — exactly how a sprocket turns when the path's wrap
  is its pitch circle, chordal action included; the sense follows the chain. Model it at its
  build-phase angle (teeth between the links there). It turns on its BEARING: exactly ONE
  connector of the wheel part to what carries it (the structure, or the tensioner's idler — a
  wheel on the idler's carriage also slides with it); the parts that hang on the wheel (attached
  to it and to nothing else: a crank arm, a knob) turn with it, whatever the connectors'
  argument order; a part attached between the frame and the wheel is frame (the wheel turns on
  its connector to it — to make such a part turn too, name IT in `wheel(...)`). A second
  connector between the wheel's parts and the structure LOCKS it (it would jam the chain):
  `E0760`, as is a wheel with none. The tensioner's idler likewise slides on exactly ONE seat
  connector. A pitch circle the path does not meet is `E0751`
  (`R` must be the radius the path wraps the wheel at); bad arguments are `E0750`. The wheels go
  after the tensioner: `ride(track, path, links, phase, tensioner, [wheel(…)])` or, without a
  tensioner, `ride(track, path, links, phase, [wheel(…)])`.

  **Modelling a hand crank (what turns with a wheel).** The DECLARED CONNECTOR GRAPH is the
  truth, never the order the connectors are written in or their argument order: a part
  connected to the frame IS frame; only the parts that hang SOLELY on the wheel (reach the rest
  of the design through the wheel alone) turn with it; the part named in `wheel(...)` is the
  explicit override — it turns, on its one connector to the frame, with everything hanging on
  it.

  ```datum
  // (excerpts; `rl` a roller, `cr` a crank arm, the roller's axis at (-l / 2, 0, 0))
  // 1. The crank TURNS with the roller: the roller sits on the frame (its bearing) and the
  //    crank hangs on the roller alone. `glue(cr.seat, rl.arm_seat)` is the same thing.
  glue(track.left_seat, rl.seat);     // the roller's bearing
  glue(rl.arm_seat, cr.seat);         // the crank, on the roller only
  ride(track, path, links, 0mm, slide, [wheel(rl, (-l / 2, 0mm, 0mm), (0, 0, 1), r)]);

  // 2. The crank is FRAME: it is glued to the frame, and the roller turns on its glue to the
  //    crank (a bracket / an axle) — the crank stays put.
  glue(track.left_seat, cr.seat);
  glue(cr.roller_seat, rl.seat);      // the roller's bearing
  ride(track, path, links, 0mm, slide, [wheel(rl, (-l / 2, 0mm, 0mm), (0, 0, 1), r)]);

  // 3. The same connectors as 2, but the crank should turn (a crank hub that carries the
  //    roller): name the CRANK as the wheel — it turns on its glue to the frame, and the
  //    roller, hanging on it alone, turns with it.
  ride(track, path, links, 0mm, slide, [wheel(cr, (-l / 2, 0mm, 0mm), (0, 0, 1), r)]);
  ```

  A hand crank on a drive sprocket is case 1: `glue(frame.bearing, sprocket.axis)`,
  `glue(sprocket.crank, arm.hub)`, `glue(arm.knob, knob.axle)` — sprocket, arm and knob turn
  together; the frame part the sprocket's bearing sits in does not. Gluing the arm (or the
  knob) to the frame as well would LOCK the wheel (`E0760`).
- **The assembly** (last, optional) — how the open chain gets INTO the track (below): by
  default every link is laid in from above (along its `up`); `drop_in(direction)` lowers every
  link along ONE direction (three bare numbers, the track's frame: the way the links move IN)
  for a track open on that side; `thread_from(entry [, direction])` THREADS it through an
  enclosed channel from the ENTRY station (an arc length along the path, like the phase), each
  link put in there along `direction` (default: its own `up`, from above). The optional
  arguments come in this order, each at most once:
  `ride(track, path, links, phase[, tensioner][, [wheels]][, assembly])`; a wrong one is
  `E0750`.

**How the links are placed (derived, never stated).** Each link's LINK FRAME comes from its own
two joints: origin = its rear joint centre, `+X` toward its front joint centre, `+Z` = the
link's own modelling `+Z` made perpendicular to `+X` — so **model every link upright** (its
`+Z` toward the track's `up`; joint centres side by side, not stacked: `E0753`). The distance
between the two centres is the link's PITCH, the same for every link of the ride (`E0753`
otherwise). The solve puts joint 0 at the phase on the path and every next joint at the first
point ahead exactly one pitch away (chord), then finds the tensioner travel that makes the last
link's front joint land on joint 0 (`E0755` when no `t` in `[lo, hi]` closes it, with the best
residual: chain too long / too short). Link `k` is placed so its link frame coincides with
`(joint k → joint k+1, path up)`. The joints between consecutive links are then ARTICULATED
(their joint centres coincide by construction, their frames turn with the track): instead of
`E0365`, their relative rotation is checked against each joint's OPERATING RANGE in the joint's
own frame — a ball's tilt and twist, a hinge's turn and its off-axis bend (at most the pin's
play) — at the build phase by `datum check` (`E0756`), over the whole circulation by
`datum simulate --motion` (below). A ride link is placed ONLY by its ride; other connectors to
it (a paddle glued on) are placed from it, and a genuinely redundant connector is still `E0365`.

```datum
// an EXCERPT of examples/stand_in_chain.datum (the full program compiles)
let path = closed_point_path(concat(right_end, left_end), (0, 0, 1));
let slide = tensioner([0, 1, 2, 3, 4, 5, 6, 7, 8], (1, 0, 0), -4mm, 4mm, idler_post);
ride(track, path, [a0, b1, a2, b3, a4, b5, a6, b7], 0mm, slide);
```

The whole worked example (8 retained snap-ball links, a stadium track, a sliding idler) is
`examples/stand_in_chain.datum`.

**The motion check — `datum simulate --motion`.** The chain is moved over
a COMPLETE CIRCULATION — or over the link pattern's period when that is a proven period: the
links fall into KINDS by their exact construction (geometry, link frame, joints, every part
they carry — the lock collars, a paddle — with its placement composed along its connectors, so
links carrying identical, distinct collar parts ARE one kind; never an approximate match), and
when the kind sequence repeats with a period that divides the link count, one
period visits every configuration (the same kinds at the same places, the tensioner at the same
travel) — never a single pitch. It reports, per kind pair, each joint DOF's worst sampled angle
and a CERTIFIED bound over the whole span (a Lipschitz bound between samples from proven rates
— no monotone motion assumed): a sampled angle outside the range is `E0757` (naming the link
pair, the DOF, the phase, the angle vs the range). It reports the tensioner's closing travel
(certified envelope + the travel left), each kind's chord-vs-path deviation, and the
CLEARANCE of every moving body (each link and every part it — or the idler — carries) against
the track and the rest of the structure and against the other links (a joint's own parts — its
two links and its lock collar — are the joint proofs' business: the free-motion proof certifies
them clear over the joint's whole operating range, which this check certifies the joint stays
in; directly mated parts touch by design): distance lower bounds at sample phases, certified
between them by the bodies' proven motion bounds — the bodies' boxes (axis-aligned and, in each
part's own frame, oriented: a separating-axis gap) when they are at least 1 mm apart, the
kernel separation when they come closer (`0` also for a body wholly inside another) — a contact or overlap at some phase is `E0759`. A WHEEL turns with the chain in this check. Over
a pattern period, datum checks each wheel part for symmetry under the period's turn
(`m` tooth angles) by measuring its overlap with a rotated copy. It can certify an
asymmetric part by a cylinder around its core plus its symmetric outer body, or by the
envelope of all its turns. When those bounds cannot prove clearance, every pair involving
that part is checked over the complete circulation with its actual geometry. A wheel whose teeth hit the links (a
wrong tooth count, a pitch radius that makes it turn at the wrong rate) is `E0759`. The idler on its
slide seat and each wheel on its bearing are DESIGNED CONTACTS (they slide / turn on that one
connector's partner): checked by interference volume (above the kernel's 0.001 mm³ round-off: the nominal geometry
must not rub) at samples ≤ 0.05 mm of sliding / 0.5 mm of turning apart
(an idler that runs into an end stop is `E0759`). Every other connector between two parts that
move differently along the ride (two links glued, a paddle on two links, a link fixed to the
track) is `E0760` at `datum check`; a second `ride(...)` is `E0761` (one chain per design for
now). The tensioner's certified envelope must stay inside its travel (else INDETERMINATE). A loop that cannot close somewhere in the circulation is
`E0758`. An undecided bound gives `W0750` (exit 3). Use `datum build --motion` or
`datum verify --motion` to request the circulation report. For a laid-in or dropped-in ride,
`build -o … --motion` checks motion after writing the file.

A **threaded ride** needs a passing circulation for assembly. Both `datum assembly` and the
write commands (`build -o`, `export -o`, including `--target fusion`, and `assembly -o`) check each emitted assembly that
contains the ride, using that assembly's geometry.
The same prerequisite applies when `verify` uses that assembly's insertion order to prove
its retained joints. These commands can reuse the circulation verdict from `DATUM_GATE_CACHE`.
The certified clearance between links (including the parts they carry) and fixed structure
must reach **0.0002 mm**.
A failed circulation gives exit 1. An undecided circulation or insufficient certified
clearance gives `W0750` and exit 3. Either verdict blocks the write. As with retained joints,
`--allow-indeterminate` permits a write when the verdict is indeterminate. The command
still exits 3.

**How the chain is assembled (always, for a ride).** A closed chain is never put together
in its closed pose (there every link sits in two snaps at once). It is snapped together OPEN,
one joint at a time, laid onto the track, and shut by ONE snap with the tensioner at the
slack end of its travel — and `datum assembly` (and every write) proves exactly that:

1. **Open chain** — what a link carries is put onto it first, part by part and with room for the
   tool of each bolt, with nothing but that link there (straight on along its mates or where the
   faces round it lead it, those of the link, of what else is on it and its own; or with turns, also
   two parts fastened together as one); a part that finds no way onto its link is no order.
   Then link 0, and each next link added by the single snap of its joint onto
   the free end, in the straight layout (every joint at its neutral pose): it approaches along
   the joint's axis and passes the receiver's certified interference region only, clear of the
   links already on the chain (blocked = `E0763`). Each snap's force is that joint's own (its
   proof: `≤ max_insert`) — no double press.
2. **Into the track**, by the ride's assembly argument:
   - *laid in* (the default) — every link (with the parts it carries), at its final pose,
     lowered along its own `up` into the track, clear of the structure (the track, idler,
     wheels, everything else; blocked = `E0764`, which points at `thread_from` for an enclosed
     channel);
   - *dropped in* (`drop_in(direction)`) — the same along one declared direction (`E0764`);
   - *threaded* (`thread_from(entry [, direction])`, an ENCLOSED channel) — the tensioner held
     at its slack end, the open chain is fed in at the entry head first (the head is the last
     link's free front end) and PULLED ALONG THE PATH until the head is back at the entry. The
     links on the path sit exactly as the chord walk puts them (the closed ride's walk, nothing
     closing it). Checked: each link put in at the entry (its rear joint at the entry station,
     along `direction` / its `up`) clear of the structure (`E0764`); every link, from when it is
     in the track, certified clear of the structure all the way (the motion check's certified
     clearance over the open chain's motion: kernel distances at samples, proven motion bounds
     between them — `E0765`; on fixed spans, the circulation supplies the proof against static
     parts wherever the link pose and its travel between samples are certified to match
     within tolerance; the idler sits at the held travel; a wheel engages where the
     path comes onto its pitch circle — its WRAP, found geometrically, so the result does not
     depend on where the path's points start — turns with the head along the wrap and then
     with the chain on it; an entry on a wheel's wrap is not modelled, INDETERMINATE); every joint between two links within its operating range all the way
     (certified — `E0766`). Only the HEAD-MOST link of each kind is swept (it goes farthest; the
     links of a kind are congruent), per chain position modulo the wheels' symmetry STEP: the
     fewest teeth (up to the link pattern's period) each wheel part is symmetric under, checked
     with the kernel — a drive with a lug every other pitch is a 2-tooth step; a part symmetric
     only OUTSIDE a core about its axis (a cross-pin hole in its shaft) is checked outside it and
     its core by the core's cylinder. A wheel part symmetric under no such step (a crank arm, a
     knob) is set apart: every link's entry is checked against it at its real turn, and along
     the path the representatives against its TURNING ENVELOPE (a stepped solid of revolution
     holding every turn of it) — or every link against the real part when that envelope is not
     clear. A blocked entry names the part in the way (a crank
     knob turning over the entry with the chain on the drive is a real obstruction: put the
     entry beyond its reach, or thread from the side). The entries are checked FIRST: while one
     is blocked the pull along the path is not run (the summary says it waits for a clear
     entry). The path's samples (closure solves; a long chain pulled round a whole loop needs
     tens of thousands) are streamed in chunks, at most 200 000 — past that the rest of the
     path is INDETERMINATE. Link-against-link clearance is the circulation's
     (`datum simulate --motion`): on the path the threaded links sit as they do there.
     ```datum
     // an enclosed channel (a roof over the top run), threaded from the bottom run
     ride(track, path, links, 0mm, slide, thread_from(200mm));
     ```
3. **Closing snap** — at the tensioner's SLACK end (the end of its travel where the loop is
   shortest) the chain is longer than the loop by the SLACK; closing the last joint lifts its
   mover out by the joint's insertion stroke (lip top + ball radius): the slack must give at
   least that (`E0762` at `datum check`, with the travel it would take) — and there must be
   ROOM for it: at the closing station (the threading entry, else the build phase), the chain
   closed there and the idler at the slack end, the closing joint's mover is swept back along
   the receiver's snap axis by the stroke, clear of the structure and the chain (the receiver
   carved by the snap's certified region, the mover's other joint partner left out: that joint
   tilts as the end is lifted) — blocked = `E0767`.

The insertion-order search orders the rest of the assembly (the structure) and puts the
chain in LAST. A part pressed into SEVERAL snap joints at once elsewhere (a plate with two
balls onto two sockets) still has their insertion forces summed against the smallest
`max_insert`.

**Limits.** A HINGE chain may bend off its pin axis by the pin's play
(`atan((bore − pin − 2·tol) / length)`) in the motion check, but the hinge's own proofs (free
motion, retention) cover the turn about its axis only, and neighbouring links are not
clearance-checked against each other (the joint proofs' business) — keep hinge chains planar
(their axes perpendicular to the track's plane). Retention of the chain IN the track (a link
lifting out of its channel) is not proven — check it with the clearance (a channel with a lip) or keep the links captive by
geometry. Insertion: a closed chain's closing link snaps through two joints at once; the
insertion search passes every coaxial snap joint's certified region (a keyed closed chain has no
single straight insertion) — a ride's chain is instead assembled open (above). Rides of OPEN chains are not supported (`E0750`).
Threading pulls the chain in one piece (the tensioner held); the links OUTSIDE the track (the
tail not yet fed in) are not modelled — the entry check is where they go in. The threaded
links are checked against the structure, not against each other.

---

### 9.5 Mechanism assemblies — printed screws, pivots, slides, rests, poses

A MACHINE is written as parts in their own frames joined by connectors and composed with
`assembly(...)` — never as solids moved into place and `union`ed (that only gets the clearances
someone thought to write down). `datum assembly` then places every part, proves it held, proves
the mechanism moves, proves it can be mounted and writes the mounting instructions; `datum export`
writes one global STEP per emitted assembly and one print file per distinct part.

**`screw(hole, thread [, turning(…)])`** — a PRINTED screw in a printed thread. The operands are the PLACED
features: the `printed_thread_hole(d, p, depth)` cutter that was cut from the receiving part and
the `printed_thread(d, p, length)` fused into the screwed part (move / rotate only, like `joint`).
Their builder frames coincide (the thread's `z = 0` on the hole's entry, the same helix phase):
the seated pose. Tightened, the thread holds all six DOF. Kernel-free proofs: one hole and one
screw thread (`E0770`), the same size and pitch (`E0771`), the printed screw's crest at least
0.1 mm past the hole's minor bore (`E0499`, naming both), at least three turns engaged,
`min(length, depth) ≥ 3 × pitch` — the engaged length also bounded by the material the part the
hole is cut into holds along the thread (its primitives' axial extent; a 6 mm cutter through a
2 mm plate engages 2 mm) (`E0772`). The collision check lets the two parts overlap ONLY
inside the thread zone (the screw's major diameter, one pitch outside the entry to the depth): a
shoulder too long for its cheek, a head sunk into the part or a thread running past a blind hole
is a collision. Inside the zone only the screw's THREAD may meet the hole's thread: the zone
is forgiven without the thread's core (the hole's minor bore) and without wherever the screw's
OTHER material stands or passes on its way in, bounded from the IR the same way as a turn
envelope — so a collar fused onto the thread or a groove filled up is still a collision there,
and material left in the hole's bore too. A screwed part's final angle is not controlled: every
check of it against OTHER
parts uses its TURN ENVELOPE (traced from the IR — coaxial cylinders / cones exactly, a regular
prism by its circumradius, anything else by the box of its corners; an `intersect` by its first
operand clipped to the axial span and radius each other operand holds (the result lies inside
every operand, so a body cut out of a tall helper is bounded where it really is); a
`printed_thread_hole` cut on the axis keeps its minor bore empty; untraceable: `W0771`).

Which part TURNS is the thread's part unless the third argument says otherwise:
`screw(hole, thread, turning(hole))` turns the hole's part (a NUT turned onto a fixed stud — the
stud's part then stays at its modeled angle), `turning(hole, thread)` turns both (either may turn,
or it does not matter which: both are checked at every angle), `turning(thread)` states the
default. `turning(…)` names the screw's own operands (the same variables), each once (`E0770`).
When the default turns a part that is HELD — the ground part (the assembly's first member), or fixed to it through connectors
that each hold all six DOF (a panel mount, a bond, …; no screw) — while the hole's part is not,
`check` prints the hint `W0772` (a nut on a stud?); `turning(thread)` silences it. So does
`turning(hole)` on a HELD hole part while the thread's part is free (the part that really turns is
then never swept); `turning(hole, thread)` silences that one.

**`pivot(axle, hub [, lo, hi [, at]])`** — the hub's part turns about the axle frame's `+Z`. At
angle 0 the two frames coincide (the MODELED pose). Without a range it turns freely; `lo, hi`
limit it. **`slide(guide, carriage, lo, hi [, at])`** — the carriage travels `s ∈ [lo, hi]` along
the guide's `+Z`; a ROUND guide in a bore (the spin stays free unless other connectors hold it —
three legs do). **`rail(…)`** — the same, keyed (a dovetail, a groove: no spin). **`rest(support,
part)`** — the part is set down on the support: its frame's `+Z` points up out of the support
(within 45° of the ground's `+Z`, else `E0775`); no sinking, no tilting; sliding in the plane and
turning about the normal stay free unless other connectors hold them (reported as set down, not
loose). The weight is assumed to keep the contact closed (forces are not analysed). The frames
coinciding is not enough: `datum assembly` measures that the solved part TOUCHES its support —
more than 0.025 mm apart it floats and is loose (`E0786`); a contact that cannot be measured is
`W0786` (exit 3). A part whose contact is not proven holds nothing, nor does a part fixed to it
(unless that body is fixed to ground): it is no stop
for another part's retention (a claim only it would hold FAILs beside `E0786`, is INDETERMINATE
beside `W0786` or when that claim could not be measured everywhere). A hub on a pin of such a part
is still held on that pin.

**`rail_along(track, carriage, path, lo, hi [, at])`** — a KEYED carriage that travels ALONG A
PATH (a carriage on a ramp that climbs and turns at once). `track` is the solid the path is drawn
in (the track part, or a feature of it — the path's points are its coordinates, as for `ride`);
`carriage` is the carriage's LOCATED interface, whose frame at its modeled pose lies ON the path
frame (§ *Path frames*: origin on the spine, `+Z` along it, `+Y` its up — place the locator with
`on_path(marker, path, s)`; off the path is `E0525`, naming how far and the nearest `s`). That
`s` is the HOME: the modeled pose. The joint's coordinate is the ARC LENGTH `s` (absolute along
the path; reports show it as `s`): at `s` the carriage's frame is the path frame there — it
climbs, turns and banks with the path, exactly where `sweep` puts a section, so a carriage on
`on_path` fits a channel swept along the same path at every `s`. `lo < hi` (on an open path
inside it, `E0525`), the home inside the range unless `at` gives the pose (`E0773`); `at` makes
it a DRIVER like a slide's. It removes all but the travel (keyed: no spin). Past an open path's
end the frame runs straight on along the end tangent (the carriage leaving its guide). Loops
through it are solved like any joint's (the frame is smooth along the spine).

**`rack_drive(rack, pinion)`** — a pinion on the carriage DRIVEN by the travel: the pinion's
`pivot` (free: no `at`; written before the `rack_drive`) turns so that it ROLLS on the rack. `rack`
holds exactly one `rack_along` rack (the rack itself, or the part it is fused into), `pinion`
exactly one `spur_gear` (the gear, or the pinion part) with the rack's module and pressure angle;
the `rail_along` is the one on the rack's path. As the carriage goes from its home `s_h` to `s`,
the pivot turns by `±(λ(s) − λ(s_h)) / r` — `λ` the ROLLING ADVANCE of the rack's pitch point
(`rolling_stations`: the pitch point's velocity projected on the frame's tangent, how far a
pinion carried in the frame rolls without slip on the rack standing still; the rack's teeth are
spaced by it), `r = module · teeth / 2` — in the sense that rolls it (read from the assembled
pose). Proven on the assembled pose (`datum check`): the gear's axis lies along the rack's face
width, on its pivot's axis, its centre at the pitch point's `s` — each within 0.001 mm, an angle
by what it moves at the gear's farthest point — and `r` (plus at most half a
module of backlash offset; closer only as far as the rack's own `backlash` keeps the flanks
apart, and at most a quarter of the module) from the pitch line along the teeth's direction, its face over the
rack's (`E0526`); over the `rail_along`'s whole range the pinion stays on the rack's teeth, at
most half a tooth pitch past its first and last tooth,
and the `rail_along` and the `pivot` are in one emitted assembly (both `E0526`); and its teeth mesh the rack's IN PHASE — a rack tooth facing a pinion gap
within the backlash the centre offset and the rack's own `backlash` leave, else `E0527` (a tooth on a tooth), naming the turn
that fixes it. On a closed path the rack's teeth are read in the rack's own lap, which may cross
the path's seam. A rack all round the loop closes with its last tooth a pitch before its first:
size the loop so its pitch line rolls a whole number of pitches a lap (within 0.001 mm the rack is
one ring; a little more is a wider last gap). Whatever the lap is off by shifts the rack's teeth by
that much against the pinion's every lap, so the range may cross the closure only as often as
the shift stays within the backlash (`E0526`). Model the pinion at the carriage's home with a gap facing the rack at a tooth
station: put the home at `rolling_stations(path, (x, y, z), π · module, s0, s1)[k]` and turn the
`spur_gear` (tooth 0 on its `+X`) half a tooth so a gap points at the rack. In the motion sweep the
pinion turns with the travel, so its real teeth are checked against the rack's at every sample.
In parametric exports, an angle used to spin the spur gear directly about its local Z axis
is held at its checked value. Re-export after changing tooth phase so datum checks engagement again.

- **Coordinates and poses.** Each joint has coordinates (a pivot's turn, a slide's / rail's
  travel, a `rail_along`'s arc length, a rest's in-plane `x, y, turn`); 0 is the modeled pose
  (a `rail_along`: its home `s`, and its range, pose and reports are absolute `s`). `at` fixes a coordinate — a
  DRIVER: write the machine as a function of its pose (`fn maschine(hub: Length)` with
  `slide(guide, bush, 0mm, travel, hub)`) and emit each pose you want checked. A range must
  hold the pose: `lo < hi`, `at` inside, the modeled pose inside when there is no `at`; a pivot
  range is at most one turn (`E0773`).
- **Loops are solved.** Joint coordinates inside a closed loop (a parallelogram linkage) are
  solved so every loop-closing connector closes: damped Gauss-Newton from the modeled pose, the
  drivers ramped in steps, bounded, deterministic. A loop that cannot close is `E0776` (naming the
  connector and its residual); a ranged joint the drivers push past its range is `E0777`.
- **Fits.** Interface diameters come from the signature's `d: Length` field (else the locator
  cylinders): a hub / carriage bore not larger than its pin / guide is `E0774`; a radial play
  below the process `running_clearance` is `W0770`.
- **Held (no loose parts).** A pivot's hub and a slide's / rail's carriage must be STOPPED along
  ±axis before it leaves its pin / guide: the part moves with everything rigidly fixed to it
  (screwed, glued, attached) and only its partner's rigid body counts as a stop. The ENGAGED
  LENGTH is the extent of the two interfaces' locators along the axis — a pin's / guide's locator
  spans the length a hub / carriage rides on (fuse the marker disc that carries the frame to a
  cylinder of that length), bounded by the finished geometry: a pin inside the hub's bore, a rod
  inside the carriage's bore, or the carriage's tenon held in a groove (a rail: measured in the
  section across the axis wherever the frame sits, not from the interfaces' `d` — the tenon must
  span the groove's neck, e.g. a Ø4 tenon in a Ø4.5 groove with a 3.4 mm neck). On a pivot
  the pin can include a separate shaft modelled as a reference and directly joined to the pin
  member by `attach`. Its solid must reach into the bearing at the declared axis. A stop that lies
  inside the locators' length where that guide cannot be measured is INDETERMINATE. A groove
  capture is certified in measured sections only, so its length is a LOWER bound: a stop within it
  holds the carriage; a stop met beyond it, before the carriage is clear of its guide, is
  INDETERMINATE; nothing in the way at all is still a slide-off. A part that can slide off
  is LOOSE (`E0366`). A `rail_along` carriage must be stopped before it RUNS OFF either end of
  its path: driven on from the end of its range along the path (and past its end, straight on,
  until its box is clear of the track's rigid body), it — with what is rigidly fixed to it — must
  run into that body while its frame is still on the path (the run certified like the motion
  sweep; a stop met only past the end is INDETERMINATE, none is `E0366`); a closed path has no end, so no stop is needed there,
  but nothing stops the carriage at its range's ends either: it may travel the whole loop, so
  the capture below is required over one whole lap (from the range's start). And it must be
  CAPTURED in its guide across the path on the way — its tenon held in the groove's section, the
  same certificate a `rail`'s groove gets, at stations every 25 mm of its range and on to each
  stop, each in the path frame's section and in the sections through the carriage's material on
  the frame's `+Z` line (short pins either side of the frame). On a split guide the members
  must be rigidly joined. At each change of member between stations, datum also searches for a
  pose where **both** members independently capture the carriage. A missing capture, a transfer
  without such a pose, or a range or overrun requiring more than 128 stations leaves the claim
  INDETERMINATE. Between two stations the walls that hold the carriage are FOLLOWED through the
  guide, so it is captured at every `s` on the way, not only at the stations: exact rays along the
  path show that the guide goes on where the walls must be, within a drift bounded by the path's own
  turning. An opening the carriage fits through is INDETERMINATE wherever it lies, and the report
  names an `s` inside it; one it bridges (a screw hole, a gap one of its two pins has passed) does no
  harm. Openings within about 0.5 mm of what the carriage bridges may read INDETERMINATE too. What
  is shown is the capture of a carriage ON its path: in a groove that widens into a second one
  beside it (a siding), nothing is said of a carriage that has left the path for the other.
  Where the carriage holds without its track (it is fixed to the base and the TRACK travels over it),
  it is the track that must not run off, and it gets the same proof: the same run and the same
  capture, as the track sees them, from the end of the range until the two rigid bodies are clear of
  each other. Its stops are what the carriage's rigid body puts in its way, the base the carriage is
  fixed to included, and a track moving one way brings its carriage to the path's other end. It
  hangs on that carriage alone, so it is retained only where the carriage is: over one whose own
  retention is not proven it is INDETERMINATE.
- **Motion.** Every ranged coordinate is swept over its range, the loops solved at every sample
  (refined until no part moves more than 0.25 mm between samples); every pair whose relative pose
  changes is measured (certified clear when the separation covers the travel between samples),
  every ranged joint checked against its range. Independent motions are each swept with the
  others at their pose. A `rail_along` is swept over its arc lengths (the carriage at the path
  frame of every sample, a `rack_drive`n pinion turning with it, so its real teeth meet the
  rack's real teeth at every sample: a phase error is a collision at the `s` it happens); its
  contacts and samples are reported as `s`. The samples start at most 45° of the path's turning
  apart (every bend and bank on the way added up): a path that turns further can bring the
  carriage back to one pose between two samples — whole laps of a loop, or an open path that
  traces one circle again and again. A range that turns too often for that within 400 samples is
  INDETERMINATE. Between two samples the parts on the track's side and those on the carriage's
  (with a `rack_drive`n pinion) are bounded by the path itself — its length there and everything it
  turns through, times how far the part reaches from it — so a fine ripple whose waves fall in
  step with the samples hides nothing. A part that a loop ties to the carriage (a link it tows), or
  a spring, is only seen at the samples: where the path bends to and fro between two of them by
  more than a sample resolves (0.25 mm, or a quarter of what the two show) it is INDETERMINATE.
- **Mounting.** A `rail_along` carriage captured in its guide (a round tenon in a keyhole
  groove) cannot come out along any straight axis: when the straight search is stuck, a
  carriage with no connector left but its `rail_along` (a `rest` on the parts that stay holds
  nothing) is THREADED out along its path — from its pose to the nearer open end of the path and on, straight
  along the end tangent, until it is free — its box clear of every other part still in (a guide
  that runs on past the path's end holds it until then); a run whose free end cannot be shown is
  INDETERMINATE, never threaded — certified against every part still in
  like a motion sweep (refined samples, every interval certified). A run that is blocked is never a
  proof that there is no order (`NO-ORDER` / `E0737`), it is INDETERMINATE and says what is in the way
  and what was not searched: a part of its own (an end stop, the base the track is fixed to) could be
  mounted after the threading, and a carriage whose track itself closes both ends (or whose path is
  closed, a ring) may go in between them, through a loading pocket or an open top. The instructions
  read
  "Thread `carriage` onto its guide on `track` …, in at the start of its path (s = 0mm) and along
  the path to its seat at s = …": an end stop that closes that end goes in after it. A track with no
  connector left but the `rail_along` to a carriage still in leaves the same way, off its
  carriage: "Thread `track` over `carriage` as its track …, the start of its path (s = 0mm) first,
  until `carriage` is at its seat at s = …". A part that rides several (a track over two shoes, a
  carriage between two tracks) is led along the path of each in turn, until one run comes clear
  of everything. While one is threaded the other parts stand still (but for a pinion its rack
  turns), also those whose holder is out already, whatever a loop of connectors would move; the
  bolts, washers and nuts that are in are obstacles too. One that would be in the way goes in after
  the threading, where its tool still reaches it then. A
  closed path has no end: its carriage is never threaded, nor its track.
- **Mounting a loaded carriage.** What still hangs on the carriage (or the track) and cannot come
  off it first — a pinion and its cap under a roof on the track — is threaded out TOGETHER with
  it, as one unit: every part joined to it that nothing else holds, by whatever connector, a second
  carriage on a track of its own included. Each of them is swept against every part that stays, over
  the whole run, with the bolts and nuts that fasten them to each other; a pinion of the unit turns
  as its rack rolls it, and is also swept against the rest of the unit. The unit must go together on
  its own first, with only its own parts there and the carriage in place: each part, and each bolt
  with room for its tool. The instructions then
  pre-assemble it on the bench and thread it in: "Thread `carriage`, `pinion` and `cap` as one unit
  onto its guide on `track` …", naming what nothing in the unit fastens and has to be kept in place
  on the way. (A bolt of the unit that meets something on the run is put in after it, if its tool
  reaches it there; until then the part is held by hand.) A carriage glued, bolted (with a bolt that
  has to be in by then) or otherwise joined to the standing parts by more than
  `rail_along`s and `rest`s is not threaded; where that is a connector it can move in (a `slide` on a
  rod beside the track, a `rail`, a `pivot`) the result is INDETERMINATE and names it. INDETERMINATE,
  saying so, is also a unit that cannot be shown
  to go together on the bench (a snap or a keyed joint in it, a part that has no way on, straight,
  round one corner or along a `rail_along` of the unit, a
  joint drawn without clearance: a sleeve glued on size on size, a printed screw whose shank is drawn
  into the face it seats on), a
  pinion whose turn is tied to what does not turn with it (a gear train, a second rack, its own
  carriage), and every
  unit that is blocked by a carried part, fastened or not: that part could go on at another place
  along the path, be held a little higher on the way, or be fastened later, and none of that is
  searched. A carriage that comes out bare is threaded bare: a second carriage on it, whose own path
  lets it out from under, is left standing and has to be held by hand (the instructions say so); if
  that one is then stuck, the result is INDETERMINATE: going in together was not searched. A
  bolt put in on the bench only needs its tool there; one the finished machine covers is warned
  about (`W0369`).
- **Reference geometry on a carriage.** `reference(…)` geometry and imports are never mounted
  (below), so no step says when they go on. On a run ALONG A PATH (the steps "in at the start of
  its path" above) what hangs on the carriage, track or unit that is run — by any connector but a
  `rest`, directly or through other parts — goes along, with the bolts that hold it. In the way is
  what hangs on a carriage that stands, and what is RIGIDLY fixed (glue, `attach`, a bolt, a screw)
  to any other part that is in (not the place the machine stands in, below). One that does
  not pass is INDETERMINATE and named; one on the carriage or the unit that does pass has to be on
  before, and the instructions say so ("The way in was checked with `servo` in place: put it there
  first"). Ignored is what only RESTS on a part (a workpiece: it is put on once the machine
  stands). (A bushing of the carriage on a rod of the track goes along.) What is on a unit is also
  in the way of the unit's own parts and bolts that go on after it on the bench. The bolts that
  hold it there are swept with it, and go in when the unit is in its place (a bolt into a reference
  always does, §9.1).
- **Mounting.** The insertion search also uses L-shaped paths (out along a mate or world axis by
  the part's own extent + 2 mm, then along a world axis) and MANEUVERS: a free rigid cluster (a
  board with its hanging screw on its rest, a carriage on its slides, a part joined to nothing
  any more) moved along its free direction so a part can come out. The mounting instructions are
  written from the VERIFIED order: per step the motion, the action (screw in N turns until it
  seats, lay on its pin, slide onto its guide, set down), parts held by hand until a later step,
  parts that go in displaced and the step that moves them home.
- **Reference geometry.** `reference(solid)` marks environment geometry (the field, workpieces,
  a plug's room, a bought servo); in a design with printed screws or mechanism joints, imports are
  references by default (elsewhere an import is mounted and is an obstacle in the insertion order).
  References are assembled and checked like every part, shown in the global STEP, never printed,
  never mounted. So is a reference that is moved, mirrored or copied, and a `union` of nothing else. A
  `union(part, field)` that is moved as a whole is printed without the field; a hole that is cut with a
  reference is there. `attach(part, reference)` fixes one to a part (`E0782` when the second operand is
  not a reference).
- **Reference geometry in the insertion order.** What stays where it is on a part (glue, `attach`, a
  bolt, a `panel_mount`, a printed screw, a dovetail, a `nest`, whichever of the two has the pocket;
  directly or through other reference geometry) is on that part from the start: it goes where the part
  goes, on every way the search tries, and is in the way of every part and bolt that comes later — a
  sled with a servo on it does not go under a portal that is too low for the servo. Fixed to several parts, it
  is on the one nearest to the ground part, and the others go onto it; between parts that are held
  without it (a bridge over two walls) it is a part like the others, with a step of its own. How it
  gets onto its own part is not asked. Where nothing gets in that way, the search takes it for a
  part like the others: the servo is put on when the sled is through, and the order and the
  instructions have a step for it. (With what is fixed to it; and where that is not enough, for each
  body by itself: a part between two bought ones goes in between, and the bolts that hold the two
  together are put in after it, so they have to reach their thread.) Else the instructions name it in
  the step of its part, as the way in was checked with it in place (not what is only `attach`ed, which
  may be the room a plug needs). Left out is what does not stay on a part (what only rests somewhere, turns or slides: a
  workpiece) and the place the machine stands in, with what is drawn there for one pose (the field,
  a string): what is `attach`ed to the GROUND part (the first one), or what that part goes through
  like through a panel (`panel_mount(plate, base)`). **A bought part ON the ground part is therefore
  glued, nested or bolted to it to be counted**, also where the ground part is a reference itself.
  What the ground part is screwed to (`bolt(motor, base)`: the first one has the thread) or sits in
  (`nest(table, base)`) counts too: it may be a motor with tapped holes, or a table under the machine.
  Where the machine goes together
  only without it, the order is INDETERMINATE and names it: `attach` it if it is the place. A design
  with springs also leaves out what is fixed between parts that are held without it (a plate the
  machine's legs stand on). Reference geometry fixed to a part that is screwed in by turning is not
  followed round: the order is INDETERMINATE, unless it can go on later.
- **Repeated interfaces.** `provide(...)` returns the interface it registers. A face may carry
  several LOCATED interfaces, each with its own locator (sixteen seats on one head: `let seat =
  provide(kopf.auflage, Seat { d: 1mm }, marker_i);`); naming such a face is then ambiguous and the
  returned values are used (`E0332`).
- **Check geometry.** The assembly checks and a mechanism design's conservative obligations (a
  lower bound on a clearance, an upper bound on a pair's or a layout's interference) run on a
  CHECK VIEW: printed threads as their envelope cylinders, screwed parts (the part of each `screw`
  that turns) as their turn envelopes
  (as members and inside every union that holds them, the emitted root included) — supersets,
  so every collision / clearance verdict is conservative; the retention proofs on the SUBSET
  view (threads thinner, holes wider, screwed parts their turn cores). A `screw`'s two parts
  overlap on the view by construction, so there the screwed part counts only OUTSIDE the
  screw's thread zone, as in the collision check (the engaged thread is the connector's own
  proof); a clearance between them is also measured on the real parts (the thread's own gap),
  the worse verdict reported. Every other obligation is measured on the real parts. Exports
  always use the real geometry.
- **Obligations** of a mechanism design are measured as in every design (§9) within ONE emitted
  pose, never a member of one pose against a member of another. An operand stands in every pose
  that holds it as it is (a member or a `union(...)` of members, measured as the compound of their
  solved geometry); a shape that belongs to no assembly stands where it was built, in every pose. The
  obligation is measured in each pose that holds its operands and the worst verdict is
  reported; two operands that only different poses hold are INDETERMINATE.

```datum
struct Axle { d: Length }

fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let screw_part = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let link = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(screw_part.shoulder, Axle { d: 7mm }, shoulder), provide(link.bore, Axle { d: 7.4mm }, bore));
    let demo = assembly(block, screw_part, link);
    emit demo;
}
```

### 9.6 Springs

`compression_spring` describes a right-hand, cold-coiled round-wire spring with closed and ground
ends. Install it between two located interfaces on distinct members of an emitted assembly.
Position and constrain those members with their own connectors. The spring contributes axial
force. It supplies no rigid constraint and leaves every declared driver pose `at` exact.

| Form | Argument types | Result |
|---|---|---|
| `compression_spring(d, D, L0, n, wire)` | `Length`, `Length`, `Length`, `Count`, `Material` | `Spring` from nominal wire diameter, mean coil diameter, free length, active turns and wire stock |
| `spring(a, b, coil [, guide])` | `Face`, `Face`, `Spring`, optional `SpringGuide` | `SpringSite`, one physical application |
| `spring_rod(face, max_play)` | `Face`, `Length` | `SpringGuide` inside the coil |
| `spring_bore(face, max_play)` | `Face`, `Length` | `SpringGuide` outside the coil |
| `wire_tensile_strength(wire, d)` | `Material`, `Length` | `Stress`, tabulated minimum tensile strength at the nominal diameter |
| `spring_force(site)` | `SpringSite` | `Force`, axial load magnitude for use in an obligation |
| `spring_stop(support, hit)` | two located `Face` values | `StopSite`, a unilateral frictionless contact |
| `load(site, f [, m])` | located `Face`, `(Force, Force, Force)`, optional `(Torque, Torque, Torque)` | `Unit`, a dead force at the located origin and an optional couple about it, expressed in the ground axes |
| `stop_reaction(site)` | `StopSite` | `Force`, compressive normal reaction for use in an obligation |
| `drive_force(a, b)` | the two `Face` values of a rail or slide with an explicit `at` | `Force`, signed effort to hold the driver for use in an obligation |
| `drive_torque(a, b)` | the two `Face` values of a pivot with an explicit `at` | `Torque`, signed effort to hold the driver for use in an obligation |

`Spring` has read-only fields `free_length`, `solid_length`, `min_length`, `inner_d`, and
`outer_d` (all `Length`), `rate` (`Stiffness`), and `active_coils` (`Count`). The two
diameters describe the relaxed spring. `SpringGuide`, `SpringSite` and `StopSite` are opaque.

- **Stock and working range.** Use `spring_wire_dh` or `spring_wire_14310`. Both expose
  `density`, `youngs_modulus` and `shear_modulus`. Lengths must be finite and positive,
  the wire diameter must be in the stock's table and at most 20 mm, `4 ≤ D/d ≤ 20`, and
  `n ≥ 2` (fractional turns are accepted). The free length must exceed the working
  minimum. The spring rate uses the EN 13906-1 round-wire law
  `G d⁴ / (8 D³ n)`. At seat gap `L` the force is the spring rate times `L0 − L`.
  The working gap must be at least `min_length` and at most `free_length − 0.025 mm`.
  The strength screen uses corrected operating shear stress and a separate nominal-solid
  limit. The buckling screen allows credit for a measured guide. See [wire tables and
  material limits](docs/MATERIALS.md#round-spring-wire).
- **Seats and guides.** Use `provide(face, signature, locator)` for each seat. Both +Z
  axes point from A to B, out of A's material and into B's material. The gap is measured
  along A's +Z, with at most 0.025 mm lateral offset and 0.1° axis tilt. Align each
  locator origin to its finished bearing plane. The kernel measures one parallel bearing plane
  within 0.025 mm of each locator and uses the finished gap. The ground end needs positive
  planar contact area there. A guide's locator identifies a finished
  cylindrical rod or bore on a rigid side of either seat. The guide proof checks alignment,
  working span, radial running clearance, and the declared positive radial `max_play`.
  For buckling credit, `max_play` must be at most half the nominal wire diameter.
- **Scope and obligations.** A site applies to each emitted root containing both seats.
  Every site must apply to at least one root, and a complete root must include the
  declared guide. Compare one plain `spring_force(site)` call with a constant `Force`
  expression using `>=`, `>`, `<=`, `<` or `==`. Both comparison orders are
  supported. An obligation takes the worst result across applicable emitted poses
  (D0001–D0003). The travel certificate reports the force range independently of the
  author's pose threshold.
- **Proofs and output.** `check` screens the specification, bindings and modeled
  poses without the kernel, allowing for the unknown seat offsets. `assembly` and
  `verify` measure finished bearings and any guide, check clearance and strength,
  certify motion, and verify the preload mounting
  sequence. A spring row gives the operating length, force, bearing, clearance and
  strength verdicts. For a ranged driver it gives the force bounds and corresponding
  driver coordinates or intervals. `simulate --motion` runs the operating proofs and
  sweep without mounting. Keep the relaxed coil accessible and provide room to close
  the second seat under load. A bounded installation can close under a completed bond
  or fastened path, or hold a single ground-mounted axial rail carriage until a bonded
  planar end stop accepts the load at the opening end of the range. A closing member that
  cannot pass the guides of its printed coils (nor they it) can be CARRIED: held one stroke
  short with the coils relaxed under it (with any parts fastened to it, pre-assembled), each
  guide (with any parts fastened to it, pre-assembled too) pushed in through it until the
  guide's stop meets it, then all home together through the stroke. It needs each guide to reach into its coil's turns over the whole stroke
  (`E0840` when refused); a guide that does not touch the closing member or that the closing
  member is not measured bearing on, a guide that is a bore round the coil (only rods are
  measured), a square shoulder or any other face of a guide toward the first seat moving into
  the loaded turns (a full coaxial lead-in up to 45° is allowed: the instructions then ask for
  the coils to be kept centred within 0.1 mm), hardware in a guide's threading path, or a carry
  not tried in a state (a relaxed leaf standing, hardware between two of the carried units or
  to a part outside them) leaves it unproven (`W0832`), as does anything else not proven either
  way. A machine emitted OFF the stops its springs press it onto (a yoke lifted to check the
  clearances there) is put together on them: as another emitted pose of the same machine (the
  same parts, joints and springs) whose driven slide or rail reaches this pose inside its
  range, else with its own driven slide or rail set back to its end stop. The report names that
  pose, and the mounting instructions end with the move from it. The motion check of the pose the
  parts go together in sweeps that move, with the `reference(…)` parts as that pose draws them;
  one drawn differently here is named as not checked on the way. General coupled travel and unsupported assembly paths can remain indeterminate.
- **Writes.** `build -o`, `assembly -o`, `export` and Fusion export gate on the
  spring and statics proofs and their obligations. A failure exits 1 before writing. An undecided
  check exits 3 and writes only with `--allow-indeterminate`, still exiting 3.
  `--no-check-obligations` on build and export skips these comparisons while keeping
  the spring and statics proofs. Assembled STEP, build and drawing views include the operating coil.
  Per-part export writes an assembled STEP and fabricated-member files. The coil is bought
  stock, grouped by specification in `datum bom`. Fusion uses frozen exact geometry at
  the exported pose (W0910/W0911, E0920 in strict mode for a fallback).

This fixture installs a DH coil with a 32 mm working gap. The pose force is 39.794922 N.
The [plunger travel example](examples/compression_spring_travel.datum) emits the ends of a
4 mm rail stroke and certifies 39.794922–66.324870 N.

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

#### General spring kinds and seals

The force elements share the same assembly scope and write gates. Extension and strip springs
use `spring(a, b, s)`. A torsion spring uses an existing pivot. An O-ring occupies a measured
gland and supplies geometry only. All five leave the rigid connector graph unchanged.

| Form | Argument types in order | Result |
|---|---|---|
| `extension_spring(d, D, n_body, F0, bend_r, wire)` | `Length`, `Length`, `Count`, `Force`, `Length`, `Material` | `Spring` with a close-wound body and two full machine hooks |
| `torsion_spring(d, D, n, leg_a, leg_b, wire)` | `Length`, `Length`, `Count`, `Length`, `Length`, `Material` | `Spring` with tangential legs |
| `torsion_on(axle, hub, leg_a, leg_b, s, wind0 [, guide])` | four located `Face` values, `Spring`, `Angle`, optional `SpringGuide` | `SpringSite` on the existing pivot |
| `spring_torque(site)` | `SpringSite` | `Torque` magnitude for use in an obligation |
| `spring_strip(e, nu, proof)` | `Stress`, `Dimensionless`, `Stress` | opaque `SpringStrip` for formed strip stock |
| `disc_spring(od, id, t, cone_h, stock)` | four `Length` values, `SpringStrip` | `Spring` from one constant-thickness conical disc |
| `wave_spring(D, b, t, L0, waves, gap, stock)` | four `Length` values, `Count`, `Angle`, `SpringStrip` | `Spring` from one gapped turn of flat wire |
| `o_ring(id, cord)` | two `Length` values | geometry-only `Spring` |
| `o_ring_gland(floor, lid, s, inner_wall_d, width, swell)` | two located `Face` values, `Spring`, two `Length` values, `Dimensionless` | `SpringSite` in a rectangular axial face gland |

| Kind | Read-only fields |
|---|---|
| Extension | `free_length`, `inner_d`, `outer_d` (Length), `rate` (Stiffness), `active_coils` (effective Count), `initial_tension` (Force) |
| Torsion | `inner_d`, `outer_d` (Length), `active_coils` (Count), `angular_rate` (RotationalStiffness) |
| Disc and wave | `free_length`, `solid_length`, `min_length`, `inner_d`, `outer_d` (Length), `rate` (Stiffness) |
| O-ring | `inner_d`, `cord` (Length) |

`RotationalStiffness` is torque per angle in N·mm/rad. Multiply it by an `Angle` to obtain
`Torque`. The disc `rate` is its initial tangent stiffness. Field access on an inferred spring
kind is checked with E0121. A function accepting a general `Spring` checks the field's concrete
kind during evaluation (E0831). Use `spring_force` for extension, compression, disc and wave.
Use `spring_torque` for torsion. A mismatched metric, including either metric on an O-ring, is E0846.

- **Extension.** Use bearing-point locators with +Z along the pull axis and +Y along both pins.
  Use a cylindrical marker with the pin diameter. The kernel measures the pin, its uninterrupted
  span, the backed axial restraints and the hook opening. Provide parallel accessible pin ends
  with a common removable keeper for the supported hook-on path. E0847 covers insufficient
  capture and excessive initial tension.
- **Torsion.** Pass the two interfaces of a `pivot` in axle-to-hub order. The spring winds by
  `wind0 + q` using the signed pivot coordinate. Put a locator inside each finished slot at the
  nominal tip position, with +X across the slot and +Y perpendicular to the axle. Use +Z along
  the axle for a straight slot, or tilt the slot about +Y so its bearing wall follows the leg as
  the coil grows. Keep +Z pointing toward the hub. Back both side walls and both axial walls, and keep the
  loaded side wall within the contact tolerance along the travel. A cover rigidly attached to the
  same side can complete a slot after installation. Operating wind must produce at least 0.025 mm
  of tip arc on the shorter rated arm. The axle and any guide need a finished cylindrical span
  matching its locator and the owning part's running clearance through the highest wind.
  A direct pivot between two rigid sides can certify continuous torque, strength, capture and clearance. Unbounded motion reports W0830.
  Provide an axial entry for the relaxed coil, then room for prewinding and axial hub closure or
  for winding with the hub parked and turning it into position. An unresolved installation reports W0832.
- **Strip springs.** Put seat A below the disc outer rim or wave troughs, and seat B above the
  disc inner rim or wave crests. Both seat axes follow the same axial convention as compression.
  The kernel measures backed line contacts and the finished gap. Use `e > 0`, `−1 < nu < 0.5`
  and a positive minimum formed-stock proof stress. Disc travel is limited to 75% of cone height,
  with positive tangent stiffness. The wave supports 2–10 whole waves and a gap in `(0°, 30°]`,
  with travel at most 60% of the free rise, subject to seam, fold and stress screens.
  The application supports a single disc or a single-turn wave. Both require at least 0.025 mm
  of operating compression.
- **O-ring.** Locate the floor and lid on the finished planes with both +Z axes toward the lid.
  Provide both uninterrupted groove walls in the floor member. `swell` is maximum fractional
  volume growth in service. The kernel measures stretch, squeeze, fill and radial room, and
  checks the cavity for intrusions. Static checking rejects gland limits that fail throughout
  the locator and dimensional tolerances. E0849 identifies a failed gland limit. Provide axial entry
  to the open groove and room to squeeze the ring as the lid closes.

The following snippets demonstrate the relaxed builders and typed fields. The linked assemblies
show the corresponding installed applications.

[Pull spring on two pins](examples/extension_spring.datum)

```datum
fn main() {
    let pull = extension_spring(2mm, 16mm, 6, 10N, 4mm, spring_wire_dh);
    require(pull.initial_tension >= 10N);
    emit cylinder(pull.outer_d, 1mm, datum_z());
}
```

[Torsion-sprung lid](examples/torsion_spring.datum)

```datum
fn main() {
    let coil = torsion_spring(2mm, 16mm, 6, 5mm, 5mm, spring_wire_dh);
    let rate: RotationalStiffness = coil.angular_rate;
    require(rate * 30deg >= 280N * 1mm);
    emit cylinder(coil.outer_d, 1mm, datum_z());
}
```

[Single disc spring](examples/disc_spring.datum)

```datum
fn main() {
    let stock = spring_strip(206000MPa, 0.30, 1600MPa);
    let disc = disc_spring(25mm, 12.5mm, 1.25mm, 0.5mm, stock);
    emit cut(cylinder(disc.outer_d, disc.free_length, datum_z()),
             cylinder(disc.inner_d, disc.free_length, datum_z()));
}
```

[Single-turn wave spring](examples/wave_spring.datum)

```datum
fn main() {
    let stock = spring_strip(206000MPa, 0.30, 1600MPa);
    let wave = wave_spring(20mm, 3mm, 0.6mm, 1.8mm, 3, 10deg, stock);
    emit cylinder(wave.outer_d, wave.free_length, datum_z());
}
```

[O-ring face seal](examples/spring_o_ring.datum)

```datum
fn main() {
    let ring = o_ring(20mm, 2mm);
    emit cylinder(ring.inner_d + 2 * ring.cord, ring.cord, datum_z());
}
```

#### Settled poses, stops and loads

Leave `at` off a passive joint to solve its coordinate from spring effort, applied loads,
and stop reactions. Its range limits the admissible positions. A physical stop supplies
a reaction at contact. Add dead loads explicitly, including any weight needed by the solve.
A dead couple is supported for a coaxial rotation. Use a rail or pivot and `spring_stop`
for a separating contact. Statics rejects an equilibrium that requires a `nest` to pull
along its lift axis or a `rest` to carry a normal reaction or tipping moment (`E0841`).
A dovetail may slide along its insertion axis and a single bolt may spin.
Statics checks whether the other connectors can balance the load while leaving
those directions free. An equilibrium that needs an unsupported reaction
produces `E0841`.

Use located interfaces with both stop +Z axes pointing into the allowed half-space.
The gap is the projection from the support plane to the hit plane along the support's
+Z. The two axes must agree within 0.1° at contact. Place the origins on the finished
bearing planes. The kernel checks the planar patch and nonpenetration before certifying
contact. An open stop has zero reaction. An active stop supports preload along its normal
only when its support is independently rigidly anchored to ground, its hit member is
fixed in all six DOF to the spring-loaded body, and the certified lower reaction bound
stays strictly positive at the same finished pose with every `load(...)` removed.
Reported reactions and `stop_reaction` obligations include the declared loads.
Pin and rail slide-off and nest retention are checked independently.

Each emit with both operands gets its own check. Use separate emits for separate loads,
typically by passing a load parameter to the same assembly function. An explicit `at`
holds a driver at its prescribed coordinate. The effort is positive in the joint's
positive direction, including when the metric's face operands are reversed.
Compare any one effort metric with a constant of the matching dimension. The worst
applicable pose controls D0001–D0003. An open-stop zero can be compared with `== 0N`.
If the equilibrium only determines a reaction interval, a comparison has to hold
across the interval to pass.

`assembly` reports each spring, stop and drive in declaration order within its kind.
A prescribed ranged driver is swept with the passive coordinates settled at each sample.
Continuous clearance and effort ranges require a conservative bound between samples.
Unresolved interactions or branches report W0830. Unmeasured bearing reports W0831,
and an obligation without a unique effort or decisive reaction bound reports W0833.

The [settled plunger](examples/spring_plunger.datum) uses a captive rail, coil spring,
and two stops. A 10 N closing load gives a 3.264974 N reaction at the upper stop.
With 20 N and an obligation for zero reaction, the carriage settles inside the range
at about 6.985 mm, with both stops open.

#### Printed leaf and rectangular coil springs

| Form | Argument types in order | Result |
|---|---|---|
| `printed_leaf(length, width, thickness, root_overlap, nose_r [, stem])` | five or six `Length` values | relaxed integral leaf `Solid` |
| `leaf_between(placed_leaf, pad)` | `Solid` placed with `move` or `rotate`, located `Face` | `SpringSite` |
| `printed_coil(D, b, t, L0, n, filament, print_up)` | four `Length` values, `Count`, `Material`, three-component direction | rectangular compression `Spring` |
| `spring(a, b, coil, guide)` | two located `Face` values, `Spring`, `SpringGuide` | `SpringSite` with finished rod or bore capture |
| `spring_fem(site)` | printed `SpringSite` | `Unit`, requests a linear FEM cross-check |

The leaf's relaxed frame has +X along the beam, +Y along its width and +Z toward
the pad. Embed the section from `−root_overlap` to `0` in the host with `fuse`.
The host must back both broad faces of the overlap for its full length and width.
The flexible span runs to `length`. Its spherical crown of radius `nose_r` is centered
on the tip neutral axis, or on the end of the optional rigid `stem`. The stem is a
`2·nose_r` cylinder from the tip neutral axis along +Z and turns with the tip. Use
`length/thickness ≥ 10`, `thickness ≤ nose_r < length` and either no stem or
`thickness ≤ stem ≤ length`. The pad's +Z must be parallel within 0.1°. At the
crown the finished bearing plane needs 0.025 mm edge margin. The crown can slide
tangentially while the pad covers its whole sliding footprint. The deflection is
the crown travel, `stem + nose_r` minus the measured pad height above the root. Keep
it positive and at most 30% of the span across the operating range.

Force, root strain and the working shape come from the large-deflection elastica
of an inextensible clamped beam. The pad force is frictionless and acts along −Z
through the crown center. With a stem, its lever grows as the tip turns, and its
tilt also lowers the crown by `stem·(1 − cos ψ)`. The solve is deterministic and
uses fixed-node Gauss–Legendre quadrature and bounded root finding. Below about
2% of the span it matches the linear law `3EI·δ/L³` and strain `1.5·t·δ/L²`. At
larger travel the bare leaf stiffens: a 45 × 6 × 1.5 mm PLA span at 22.8% gives
1.328 N, where the linear law gives 1.256 N. A 21 mm stem lowers that force to
0.950 N. The builder samples the load–travel curve to screen for a unique branch
with positive stiffness up to 35% of the span (E0851). Root strain is checked
against the host filament's repeated limit in its resolved `print_up`.

The rectangular wire has radial width `b`, axial thickness `t` and relaxed mean
diameter `D`. Use `1 ≤ b/t ≤ 10`, `D/b ≥ 6`, `L0/D ≤ 2`,
`(L0 − 2t)/(n π D) ≤ 0.1` and 2–32 active turns. There are two inactive turns.
The printed coil requires a design-level FDM process and a supported filament.
Its two ground ends share the axial seat convention used for round-wire coils.
Provide a measured rod or bore with running clearance over the operating
diameter range. Keep the operating length below `L0` and at least
`(n + 2)t + n × max(layer_height, 0.1t)`. The `min_length` specification
field always uses the DEFAULT FDM layer height: a field is read while `main`
runs, before the design-level `process fdm { … }` settings are final (and
`datum configure` runs the function without `main`). The application check uses the design's
process settings, so with a custom `layer_height` above the default the
enforced minimum can exceed `min_length` — compare against the formula with
your layer height. Other fields are `free_length`, `solid_length`, `inner_d`, `outer_d`,
`rate` and `active_coils`. The operating check uses rectangular-section torsion
and screens repeated strain and interlayer normal and shear stresses.

Use `spring_force(site)` for the force magnitude of either printed kind.
Both sections must meet the FDM minimum wall. E0848 covers unsupported print
practice, geometry or leaf travel. E0851 covers a leaf without a unique converged
large-deflection equilibrium. E0835 covers excessive strain or interlayer
stress. E0736 covers a damaged or obstructed integral gauge. E0740 and E0741
cover disconnected material and insufficient root attachment. The finished
geometry also participates in the bearing, clearance, retention and mounting
proofs. For a pad on two parallel round slides, their axis spacing constrains its roll.
Datum checks every printed spring over the resulting translation, including its
clearance from the other moving springs. A screw-retained dovetail can move with
its host once its retention has been proven. An interval whose clearance or
motion cannot be bounded reports W0830.

`datum assembly -o`, drawing, clearance and assembled export use the finished
working leaf fused to its host. The exported host STEP/STL for fabrication
uses its relaxed fused shape. To fabricate a leaf as a separate replacement part,
give it its own root block, fuse the leaf into that block, assign the resulting
member its material, print orientation and registered `.name`, and connect the
member to the assembly. Pass the original placed leaf to `leaf_between`. The
named member then exports as one relaxed print and appears in the assembly in
its working shape. An integral leaf adds no separate BOM line. A separate
printed coil has a relaxed STEP/STL pair and an FDM BOM line. Use
`coil.name = "3-BS-A-2001_Feder";` on its specification to register and name it
like an ordinary fabricated part ([§7.5](#75-part-names-the-project-file-and-the-name-registry)).
Each distinct named coil installed in the emitted assemblies gets one relaxed
STEP/STL pair under its name. Repeated views of the same installation count once,
and so does the same machine emitted in several poses: the coil is printed at its
free length, one print in every pose, so a mechanism emit with the same prints,
hinges and coils as an earlier one (another pose of it) adds no copies, while a
different machine adds its own. The coils are part of that comparison: two emits
whose rigid prints match but whose printed coils differ (another spring) are two
machines, so each also writes its own rigid part files, under stems of its own.
The assembled STEP product and Fusion component carry the name of the installed
coil at its working length. Fusion freezes these operating bodies and guards
their free parameters.

Run a requested cross-check with `datum simulate` or `--fem` on
`assembly`, `verify`, `build -o` or `export`. Missing or inconclusive evidence
gives W0833 and an indeterminate verdict. For a leaf, two meshes corroborate
the nominal root bending strain from displacement gauges in the straight span
and compare the deflection with the cantilever law. Local corner strength,
long-term creep and fatigue require separate models. The linear leaf cross-check
supports only travel up to 5% of the span without a stem. A stemmed leaf, or a
larger travel, reports W0833.

For a coil, compression must stay within the smaller of 10% of free length and
5% of mean diameter. The two mesh deflections must settle within 5% and each
agree with the analytic value within 20%. The linked coil assembly compresses
by 2 mm and has a 1 mm linear FEM limit.

[Integral leaf and captive sliding pad](examples/printed_leaf_spring.datum) ·
[Stemmed leaf over a 22.8% travel range](examples/printed_leaf_stem.datum) ·
[Printed coil between a floor and a lid](examples/printed_coil_spring.datum)

```datum
fn main() {
    process fdm;
    let foot = box(8mm, 12mm, 4mm);
    let cantilever = move(printed_leaf(30mm, 8mm, 1.2mm, 4mm, 1.5mm), 8mm, 6mm, 2mm);
    let part = fuse(foot, cantilever);
    part.material = petg;
    part.print_up = (0, 0, 1);
    emit part;
}
```

```datum
fn main() {
    let coil = printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1));
    require(coil.free_length > coil.min_length);
    emit cylinder(coil.outer_d, 1mm, datum_z());
}
```

#### Printed living hinges

| Form | Argument types in order | Result |
|---|---|---|
| `living_hinge(length, width, thickness, filament)` | three `Length` values and `Material` | `Spring` with `free_length` and `angular_rate` |
| `flexure_joint(a, b, web, lo, hi [, at])` | two located `Face` values, `Spring`, two or three `Angle` values | `SpringSite` and one ranged angular joint |

The two root locators have +Z along the hinge axis, +X along the relaxed span
and +Y through the thickness. Width runs along Z. Put A's material on the −X
side of its root and B's on +X in its own root frame. At zero angle B is one
web length along A's +X with parallel axes. At angle θ, B rotates by `Rz(θ)`
and its origin follows `(sin(θ)/κ, (1−cos(θ))/κ, 0)` with `κ = θ/length`.
Loop closure uses both the translation and the rotation. Omit `at` for a
passive coordinate that can settle under `load`. Supplying `at` models an
external hold that must carry the reported drive torque. A load on the moving
side of a held hinge reports W0834. Use `spring_torque(site)` to compare the
signed elastic moment at the solved pose with a `Torque`.

Keep the span at least ten thicknesses long and each end of the range within
±30° (E0848). Minimum web dimensions follow the relaxed print direction.
A flat print needs two layers through the thickness and two extrusion widths
across the width. Printing along the hinge axis reverses those requirements.
For inclined directions, the two minimum dimensions are projected onto the
thickness and width axes. Use the same filament, resolved
settings and relaxed print direction on both members. Every emitted pose must
include both halves together, and each half can belong to only one hinge print
group in a deliverable (E0831). A conflicting loop closure is E0776.

With `I = width × thickness³ / 12`, the elastic moment is `EIθ/length` and
the pure-bending strain is `thickness × |θ| / (2 × length)`. The repeated
strain screen classifies the +X fibres in the relaxed frame. A flat print
builds through the thickness so the fibres run along the layers. A build
direction with a component along +X crosses layers and uses the reduced
allowance. `datum check` screens the solved angle and both range endpoints,
including the combined strain whenever a planar reaction bound is available
(E0835). Unbounded reactions or an unsupported FEM cross-check
report W0833. Assembly verifies each complete root section and host backing
on both broad faces of its overlap (E0740, E0741), plus operating clearance
(E0839, W0830). A direct hinge
can certify the continuous range when its two sides are rigid and its halves
stay behind their respective root planes.

`datum export` writes one relaxed fused STEP/STL pair per distinct hinge print.
`datum bom` counts the same copies by file stem. Poses of one machine share
its print counts. Different machines each contribute their hinge copies.
In assembled STEP the two rigid
members and bent web have distinct product names. Fusion exports the exact
working web and fixes the connector at the solved pose.

```datum
struct WebEnd { w: Length }

fn hinged_clip() -> Part {
    let a = move(box(10mm, 10mm, 8mm), -10mm, -5mm, 0mm);
    let b = move(box(10mm, 10mm, 8mm), 0mm, -5mm, 0mm);
    a.material = petg;
    b.material = petg;
    let root = move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, 4mm);
    let ra = provide(a.web, WebEnd { w: 8mm }, root);
    let rb = provide(b.web, WebEnd { w: 8mm }, root);
    let web = living_hinge(12mm, 8mm, 1mm, petg);
    let hinge = flexure_joint(ra, rb, web, 0deg, 20deg, 10deg);
    obligation(spring_torque(hinge) >= 14N * 1mm, fdm);
    return assembly(a, b);
}

fn main() { process fdm; emit hinged_clip(); }
```

[Printed living-hinge clip](examples/printed_living_hinge.datum)

## 10. Standard (norm) parts

Four builders take **bare norm-designation tokens** (an identifier like `M8`, or an integer
like `608` / `20`) — **not** ordinary expressions. A dimensioned number, an expression, or a
fractional/negative number is rejected (`E0344`/`E0345`). They return `StandardPart`.

| Builder | Arity | Example | Norm |
|---|---|---|---|
| `cap_screw(size, length)` | 2 | `cap_screw(M8, 20)` → M8×20 | ISO 4762 socket-head cap screw |
| `plain_washer(size)` | 1 | `plain_washer(M8)` | ISO 7089 normal-series plain washer |
| `hex_nut(size)` | 1 | `hex_nut(M8)` | ISO 4032 hex nut |
| `ball_bearing(designation)` | 1 | `ball_bearing(608)` | ISO 15 / DIN 625 deep-groove bearing |

Only the modeled subsets exist; outside them is `E0343` at eval/check.

- **Cap screws (ISO 4762), M2–M12.** Each size has a stocked set of standard lengths; an
  unlisted length is rejected (e.g. `M8x20` is valid, `M8x23` is not). `cap_screw` requires a
  length. **M2.5 is spelled `M2_5`** in source (`M2.5` is not a single token; the underscore is
  the decimal separator, like DIN's `M2,5`) — `cap_screw(M2_5, 6)` is designated `M2.5x6`.
  Sizes and standard lengths (mm):

  | M | dk | k | s | pitch | standard lengths |
  |---|---|---|---|---|---|
  | 2 | 3.8 | 2 | 1.5 | 0.4 | 3,4,5,6,8,10,12,16,20 |
  | 2.5 (`M2_5`) | 4.5 | 2.5 | 2.0 | 0.45 | 4,5,6,8,10,12,16,20,25 |
  | 3 | 5.5 | 3 | 2.5 | 0.5 | 6,8,10,12,16,20,25,30 |
  | 4 | 7.0 | 4 | 3.0 | 0.7 | 6,8,10,12,16,20,25,30,35,40 |
  | 5 | 8.5 | 5 | 4.0 | 0.8 | 8,10,12,16,20,25,30,35,40,50 |
  | 6 | 10.0 | 6 | 5.0 | 1.0 | 10,12,16,20,25,30,35,40,50,60 |
  | 8 | 13.0 | 8 | 6.0 | 1.25 | 12,16,20,25,30,35,40,50,60,70,80 |
  | 10 | 16.0 | 10 | 8.0 | 1.5 | 16,20,25,30,35,40,50,60,70,80,100 |
  | 12 | 18.0 | 12 | 10.0 | 1.75 | 20,25,30,35,40,50,60,70,80,100,120 |

- **Plain washers (ISO 7089)** cover the same nine screw sizes. The washer exposes
  `nominal`, `bore`, `outer_diameter`, and `thickness` as lengths. For example,
  `plain_washer(M8)` gives an 8.4 mm bore, 16 mm outer diameter, and 1.6 mm thickness.
  In `bolt(base.hole, cover.hole, cap_screw(M8, 20), plain_washer(M8))` the washer sits
  against the cover and raises the screw head one washer thickness along the bolt axis.
  At a located bolt the washer seats on the highest cover material under its annular
  footprint. A footprint with no bearing material fails assembled STEP export (`E0504`).
  A screw without a washer bears on the highest cover material under its own head. With none there (a
  hole wider than the head) there is no error: the head is drawn on the cover's highest point.
  On a cover from an STL both are read off its triangles, so a head sits in its counterbore as on the
  STEP of that part. (Its round walls are chords: one that stands up to 0.02 mm under the rim of the
  head or washer carries nothing.)
  Both appear in the assembly export and BOM. The BOM counts each installed screw and washer
  even if several bolts reuse a catalog binding. Assembly measures each washer's overlap with
  every assembly member and with the screws and washers at other bolt stations, using the
  usual collision allowance. A size or family mismatch is `E0351`.
  [Westfield Fasteners ISO 7089 dimension table](https://www.nutbolt.org/Datasheets/Washer_ISO7089_M.pdf)

- **Hex nuts (ISO 4032), M2–M12.** A nut must **not** carry a length.

  | M | s (AF) | m (thickness) | pitch |
  |---|---|---|---|
  | 2 | 4.0 | 1.6 | 0.4 |
  | 2.5 (`M2_5`) | 5.0 | 2.0 | 0.45 |
  | 3 | 5.5 | 2.4 | 0.5 |
  | 4 | 7.0 | 3.2 | 0.7 |
  | 5 | 8.0 | 4.7 | 0.8 |
  | 6 | 10.0 | 5.2 | 1.0 |
  | 8 | 13.0 | 6.8 | 1.25 |
  | 10 | 16.0 | 8.4 | 1.5 |
  | 12 | 18.0 | 10.8 | 1.75 |

- **Ball bearings (ISO 15 / DIN 625) — exact designations only:** `623`, `625`, `608`, `6000`,
  `6200`, `6201` (bore × OD × width):

  | desig | bore | OD | width |
  |---|---|---|---|
  | 623 | 3 | 10 | 4 |
  | 625 | 5 | 16 | 5 |
  | 608 | 8 | 22 | 7 |
  | 6000 | 10 | 26 | 8 |
  | 6200 | 10 | 30 | 9 |
  | 6201 | 12 | 32 | 10 |

A `StandardPart` exposes its nominal dimensions via field access as a `Length`: a cap screw
exposes `nominal`, `length`, `head_diameter`, `head_height`, `key_size`, `pitch`; a nut exposes
`nominal`, `width_across_flats`, `thickness`, `pitch`; a bearing exposes `bore`,
`outer_diameter`, `width`.

Each norm part carries its own mounting interface requirements (a cap screw provides a `clamp`
and requires an H12 clearance hole; a nut provides a `thread`; a bearing provides `rotation` and
requires a k6 shaft seat + H7 housing bore). These are joined with `bolt`/`connect`.

---

## 11. Processes

Six built-in process idents (plain identifiers). Used in `process <id>;`,
`part.process = <id>;`, and as the 2nd arg of `obligation(pred, <id>)`. Fixed parameters use mm and radians. FDM and laser cutting also have tunable settings.

| ident | kind | parameters |
|---|---|---|
| `fdm` | FDM | min_wall = 1.2mm, max_overhang = 45deg |
| `sla` | SLA | min_wall = 0.6mm, max_overhang = 30deg |
| `cnc_mill` | CNC_MILL | min_wall = 0.8mm, tool_radius = 1.0mm |
| `turning` | TURNING | min_wall = 0.8mm, tool_radius = 0.4mm |
| `casting` | CASTING | min_wall = 3.0mm, draft = 2deg |
| `laser_cut` | LASER_CUT | sheet thickness from geometry, adjustable `kerf` |

Any other ident in a `process` statement is rejected ("expected one of fdm, sla, cnc_mill,
turning, casting, laser_cut").

### Laser-cut sheet parts

Declare `process laser_cut { kerf: 0.16mm };` in `fn main`, or assign
`plate.process = laser_cut { kerf: 0.16mm };` to a part or assembly. Settings
inherit through enclosing assemblies. Read the build default with `laser_cut.kerf`.
Kerf is the **full measured width of the cut** for the material, sheet thickness
and machine settings. It accepts a Length from 0 to 5 mm. The default of 0 mm
exports nominal contours for compensation in the cutter software.

Model each plate at its finished dimensions, with its sheet normal along local
+Z or the part's `print_up`. The stock thickness comes from the solid. `datum verify`
builds each plate and compares it in both directions against an extrusion of
its end face. For a flat `surface_patch` perpendicular to the sheet normal,
`thicken(patch, 2mm)` and `thicken(patch, -2mm)` both yield 2 mm stock.
A warped patch, blind pocket, taper, enclosed cavity or disconnected body
fails the through-cut check with `E0512`.

`datum export <design> -o parts` writes one SVG and one ASCII DXF per laser plate
alongside its STEP and STL. For one emitted plate, `datum build <design> -o panel.svg`
or `-o panel.dxf` writes just the chosen cutter file. Both use closed centerlines at
1:1 scale in millimetres, with holes before the outer contour. Datum offsets into
the waste by half the kerf, so additional CAM compensation should be zero when
using an already compensated file.

A round beam leaves material in a sharp inside corner of a cut. It stops
`(1 / sin(angle / 2) - 1) / 2` kerf widths before the tip: 0.2 at 90°, 0.5 at 60°,
1.4 at 30°, 3.3 at 15°. Every corner of 15° or more is accepted and stays rounded like
this, in the outline and in a hole. Where a mating part needs the tip, give the
corner a relief hole. Away from such corners the nominal boundary must lie within one
full kerf of the cutter centerline, so a shallower detail can disappear. A slot
narrower than the kerf, also one at the tip of a corner, and a corner sharper than 15° fail with
`E0512`. The message names the place in the coordinates of the DXF file.

Lines and circular arcs remain vector primitives.
Other smooth curves use chords at 0.001 mm deflection before compensation. SVG
carries physical dimensions and DXF uses closed R2000 lightweight polylines with
arc bulges. Each file records the measured stock thickness and the applied kerf
(SVG attributes `data-stock-mm` and `data-kerf-mm`, a DXF group 999 comment).
The cutter operator chooses machine power, feed and sheet layout.

Use the ordinary connectors to assemble sheet parts with one another or with
parts made by other processes. `datum assembly <design> -o stack.step` gives the solved
3D assembly. `datum export <design> --target fusion -o fusion` builds the parametric nominal parts
and joints, and stamps each plate component with `datum` attributes `process`,
`kerf_mm` and `sheet_normal` at the exported values. Re-export cutter files after
changing dimensions. The [bonded window assembly](examples/laser_plate_stack.datum)
uses stacked sheets. The [tab-and-slot stand](examples/laser_slot_stand.datum)
seats an upright in a through slot and sizes the fit allowance independently of kerf.

### 11.1 Design-for-manufacture (DFM) checks

A part's declared process is not only metadata — the compiler **measures manufacturability
obligations off the IR and rejects a part its process cannot make**, the same way it rejects a
malformed one. DFM checks run in the `check` phase (so `datum check` and `datum build` both honor
them); unlike an `obligation(...)` (which is *deferred* and measured against built geometry), a DFM
violation is a **hard compile error** (exit `1`).

DFM checks each assembly member against its resolved process, including any settings it inherits
from an enclosing assembly. For example, an FDM ring in a laser-cut assembly must meet the FDM
minimum wall. Laser-cut members have no process-wide minimum wall. Each rule requires a process
that declares its threshold and a shape that the rule can measure. The CLI summarizes DFM
coverage for emitted deliverables with a declared minimum-wall process.

| code | rule (v1) |
|---|---|
| `E0500` | **minimum wall.** A `bore_hole(cylinder(outer_d, …), bore_d, …)` whose remaining wall `(outer_d − bore_d)/2` is below the process `min_wall` (see the table above). A wall exactly at the threshold passes (`>=`). Only a bore drilled into a **plain cylinder** is measured — a gear-blank bore or a compound is conservatively skipped. **Fix:** widen the outer diameter, shrink the bore, or pick a finer process (e.g. `sla`). Localizes to the `bore_hole(...)` call. |

### 11.2 Process settings (FDM)

`fdm` carries tunable print settings. They are declared once for the design (`process fdm { … };`, first statement
of `fn main`) and overridden per part (`part.process = fdm { … };`); a part's resolved settings
are the built-in defaults ← the declared block ← its enclosing assemblies' then its own
`fdm { … }` fields. Joint auto-fits and the print-aware FEM read them; `fdm.<setting>` reads the
design-level value in source (e.g. `bore = pin + 2 * fdm.running_clearance`).

| setting | type | default | valid (else `E0702`) | meaning |
|---|---|---|---|---|
| `running_clearance` | Length | `0.3mm` [estimated] | `[0mm, 5mm]` | per-side gap for separately printed parts that slide/rotate |
| `print_in_place_clearance` | Length | `0.4mm` [estimated] | `[0mm, 5mm]` | per-side gap between parts printed already assembled |
| `xy_tolerance` | Length | `0.2mm` | `[0mm, 5mm]` | ± in-plane dimensional deviation |
| `z_tolerance` | Length | `0.1mm` [estimated] | `[0mm, 5mm]` | ± vertical dimensional deviation |
| `line_width` | Length | `0.45mm` | `(0mm, 5mm]` | extrusion width |
| `layer_height` | Length | `0.2mm` | `(0mm, 5mm]` and `<= line_width` | layer height |
| `perimeters` | Count | `2` | whole `>= 1` | wall lines (shell depth = `perimeters × line_width`) |
| `top_layers` | Count | `5` | whole `>= 0` | solid top layers |
| `bottom_layers` | Count | `4` | whole `>= 0` | solid bottom layers |
| `infill` | ratio | `0.2` | `(0, 1]` | infill density as a FRACTION (`1` = solid; not a percentage) |
| `infill_stiffness_exponent` | ratio | `2.0` | `[1, 4]` | `k` in the infill stiffness `E · infill^k` |
| `printer` | printer id | the default printer | a printer of `datum-printer.toml` (else `E0713`) | the PRINTER whose calibration its printed threads use ([§11.4](#114-printer-calibration-printed-threads)) — written bare, `printer: neu`; not readable as `fdm.printer` |

The `5mm` bounds catch a unit slip (`5` meaning `0.5`), not a printer limit. `layer_height <=
line_width` (a layer thicker than the line is wide does not bond) is checked where it is
final: on the declared block (over the defaults), on a literal that writes BOTH fields, and
otherwise on each part's RESOLVED settings after `main` — so `p.process = fdm { line_width:
0.35mm };` under a `layer_height: 0.4mm` block is fine when an enclosing assembly sets
`layer_height: 0.2mm`.

A wrong type is `E0701` (`running_clearance: 0.3` needs `0.3mm`), an unknown setting `E0700`,
a repeated one `E0703`. The build direction is the part's print orientation — its own **+Z**
unless `part.print_up` says otherwise (§7.4). Sources for every default:
[`docs/MATERIALS.md`](docs/MATERIALS.md).

### 11.3 Materials

`part.material = <ident>;` with `<ident>` one of `pla`, `petg`, `abs` (FDM filaments) and
`aluminium_6061`, `mild_steel` (metals). An `fdm` part needs a filament (`E0708`). A material is a
value of type `Material` (`fn link(m: Material = petg)`), and its properties read as typed
values — `petg.youngs_modulus` is a `Stress` (`1500MPa`):

| property | type | |
|---|---|---|
| `density` | Density | t/mm³ (1 g/cm³ = 1e-9) |
| `youngs_modulus` | Stress | of printed (solid) material |
| `poisson_ratio` | ratio | |
| `tensile_strength_xy` | Stress | in the layer plane (metals: yield) |
| `tensile_strength_z` | Stress | across layers (build +Z) |
| `interlayer_shear_strength` | Stress | along the layer plane (`tensile_strength_z / √3`) |
| `elongation_at_break` | ratio | a FRACTURE strain (in the layer plane) — not a design allowable |
| `elongation_at_break_z` | ratio | the fracture strain ACROSS layers (build +Z) |
| `snap_strain_single` | ratio | permissible (recoverable) snap strain in the layer plane, assembled once (filaments only; `E0706` on a metal) |
| `snap_strain_repeated` | ratio | the same for repeated assembly (60 % of single) |
| `z_knockdown` | ratio | factor on an XY allowable for fibres crossing layers |

A snap finger whose bending strain runs ACROSS layers is sized against
`snap_strain_* × z_knockdown`, capped so the single-snap value is at most half of
`elongation_at_break_z` (the repeated value keeps its 60 %).

The values and their sources: [`docs/MATERIALS.md`](docs/MATERIALS.md).

### 11.4 Printer calibration (printed threads)

datum's printed-thread clearances ([§8.1](#81-geometry-builders), `printed_thread` /
`printed_thread_hole`) come from thread sets tested on ONE printer. Another printer prints them
tighter or looser, and only a printed coupon tells by how much. A PRINTER CALIBRATION records what a
coupon measured, so every printed thread of a design uses it without a 4th argument on each call.

- **Where it lives.** `datum-printer.toml`, checked in with the designs: a design uses the NEAREST
  one found walking up from its file (or module directory), stopping at the repository root (the
  first directory holding `.git`). It holds one or more named PRINTERS (`[printer.<id>]`).
- **Which printer prints a part** — the first of (most specific first):
  1. the `printer:` of the part's resolved `fdm` settings
     ([§11.2](#112-process-settings-fdm)): its own `part.process = fdm { printer: neu };`, else
     the nearest enclosing assembly's, else the design's `process fdm { printer: neu };`;
  2. `--printer <id>` on the command line (every command that compiles a design);
  3. `[printer] default = "<id>"` in the project's `datum.toml`
     ([§7.5](#75-part-names-the-project-file-and-the-name-registry));
  4. the file's only printer, when it holds exactly one.

  Steps 2–4 choose the DEFAULT printer: the source's choice always wins, so a part that must be
  printed on one machine says so and `--printer` re-targets everything else. A printer id is a
  datum identifier (`neu`, `prusa_mk4`) and is written bare: `printer: neu`. A name the file does
  not hold — in source, in `datum.toml` — or a printer named while no `datum-printer.toml` is found
  is `E0713` (a bad `--printer` is a usage error, exit `2`). With several printers and no default,
  a printed thread (without the 4th argument) in a part that names none is `E0714`. A file with no
  printer at all calibrates nothing.
- **What it holds.** Per printer, per thread SIZE (nominal diameter AND pitch: `M6 x 1`), per PIECE (the screw
  `printed_thread`, the hole `printed_thread_hole`) and per PRINT ORIENTATION (STANDING: the thread
  axis within 45° of the build direction — every layer cuts the thread across; LYING: further from
  it), the CLEARANCE: the change of the flank gap against datum's tested thread — exactly the 4th
  argument (positive looser). A piece may be measured in one orientation only (screws are usually
  printed standing only).
- **How a thread gets its clearance.** A call WITH the 4th argument keeps it (a coupon, a deliberate
  fit). A call without it takes the value of the printer that prints its part, for its size and
  piece, in the orientation it PRINTS in: after `main`, each deliverable part holding the thread is
  followed down to it (`move`, `rotate`, `mirror`, `circular_pattern` copies) and its axis compared
  with the part's resolved `print_up` (§7.4 — the same one the exported STL is turned by). Because
  the builder runs before the thread is placed and before `print_up` / `process` are assigned, a
  thread found printed by another printer or in another orientation than it was first built for
  (the default printer, standing) is built again: the whole evaluation runs a second time with
  what was found (deterministic — the same calls in the same order). A size or piece the printer
  never measured is datum's tested thread (`W0711`, once per printer and size; nothing is
  interpolated between sizes); a piece measured in the other orientation only takes that value
  (`W0712`); one thread solid printed in two parts with different clearances (standing in one and
  lying in the other, or by two printers) is `E0712` (call the builder once per part); a placement
  that cannot be traced keeps the standing value (`W0713`). The pair check of `screw(hole, thread)`
  (§9.5) judges a calibrated pair after `main`, with the clearances the two pieces are printed
  with, and says so in its `E0499`.
- **Without a calibration** (no `datum-printer.toml` above the design) every printed thread is
  datum's tested thread, exactly as before.
- **The basis** of a printer: `basis = "pretuned"` (also when the key is missing — every
  calibration written before it keeps its meaning, byte for byte) — its clearances change datum's
  tested thread, the 4th argument of `printed_thread`; or `basis = "iso"` — they change the ISO
  68-1 BASIC thread (`printed_thread_iso`, [§8.1](#81-geometry-builders): clearance 0 has no flank
  gap), and a plain call it calibrates is built on the ISO basis. A size it never measured stays
  datum's tested thread (`W0711`). Another word is `E0711`. One printer holds one basis: its values
  are judged on it (`E0711` for a value its builders refuse), and a coupon is only recorded into a
  printer of its own basis.
- **CAD exchange files carry the ISO thread.** The calibration (and datum's pretuned scaling)
  belongs to a printer, not to the part: a STEP — `datum build -o x.step`, every STEP of `datum
  export` (each part's and each assembled machine's), `datum assembly -o` — carries every printed
  thread as the ISO 68-1 basic thread of clearance 0, and the Fusion export (`datum export
  --target fusion`) as Fusion's own ISO thread: the plain cylinder on `d` (a screw) or bore on `D1`
  (a hole) with a modeled `ThreadFeature` (ISO Metric profile, `M<d>x<p>`, class 6g / 6H, the
  face's full length; size and class editable in Fusion). The Fusion check measures each body with
  its threads NOT modeled against datum's plain build and checks every thread's designation, class
  and count (a modeled thread is compared by its parameters, never by its helix). A thread under a
  `mirror` (left-hand) or whose place cannot be traced keeps its plain cylinder / bore (`W0914`).
  STL and 3MF — what is printed — always carry the printed geometry, byte for byte as before, and
  every check (obligations, assembly, mechanism) runs on it. `--printed-threads` (`build`,
  `export`, `assembly`, `fusion-push`) writes the PRINTED geometry (pretuned + calibration) into
  STEP and Fusion instead — Fusion then builds the printed helix solid, no thread feature, checked
  by geometry; `datum fusion-push` refuses an export made the other way (exit `2`). Each STEP's
  report line says which (`ISO 68-1 threads` / `printed threads`).
- **The file** (TOML, every error `E0711` with a caret into it; written by datum, sorted by printer
  and size):

```toml
[printer.neu]                                # the printer's id: `fdm { printer: neu }`
name = "Neuer Drucker"                       # optional, shown in messages

[[printer.neu.thread]]
size = "M6 x 1"                              # `M6` alone = the ISO coarse pitch
screw = { standing = "-0.1mm" }              # clearances are strings with their unit
hole = { standing = "-0.1mm", lying = "-0.1mm" }
measured_on = "2026-12-08"                   # optional
note = "best pair: screw 1 groove, nut 1 groove, no play"   # optional

[printer.alt]                                # a second printer
[[printer.alt.thread]]
size = "M8 x 1.25"
hole = { standing = "0.05mm" }
```

```toml
# datum.toml (the project file): the printer of every part whose source names none
[printer]
default = "neu"
```

  Every value must be one the builders accept (`|c|` at most a quarter pitch, a printed screw from
  M6, a hole from M5, engaging the tested partner — the `E0499` rules), so a calibration never makes
  every thread call of a design fail.
- **The coupon.** `datum calibrate coupon -o coupon.datum --size M8 --size M12 [--center <mm>]
  [--step <mm>] [--steps 1|3|5|7]` writes the marked TEST COUPON of those sizes as an ordinary design:
  per size a row of screws printed standing (head on the bed), a row of nuts printed standing (axis
  vertical) and a row printed lying (axis horizontal), one piece per step of the clearance LADDER
  `center + (k − mid) × step` (default `0mm`, `0.05mm`, 5 steps: −0.10 … +0.10 mm). Every piece
  carries its clearance as the 4th argument, so no calibration moves a coupon. Marks (the same on
  every piece): the step `k` = the number of GROOVES across one side face (1 = the tightest), the
  print orientation = the number of DOTS on one end face (1 standing, 2 lying). A step the builders
  refuse is left out with a `note:` (a printed M6 screw looser than +0.008 mm does not engage the
  tested hole). The legend is printed and heads the file, with one machine-readable line per size,
  piece and orientation (`// datum-coupon M8x1.25 hole lying basis=pretuned 1=-0.1mm 2=-0.05mm …`;
  a line without `basis=` is pretuned). `--basis iso|pretuned` chooses what the clearances change
  (default: the basis of the default printer of the calibration above the coupon, else
  `pretuned`); an ISO coupon calls `printed_thread_iso` / `printed_thread_hole_iso` and its
  default center is `+0.05mm` (its clearance 0 has no flank gap). Print it with
  `datum build coupon.datum -o coupon.stl` (every piece in its print orientation; the coupon proves
  no two pieces touch) or `datum export coupon.datum -o dir` (each piece alone). `-o` must be a
  `.datum` file and is only overwritten when it is a coupon datum wrote (first line `// datum
  calibrate coupon`); anything else, a bad size or ladder is refused, exit `2`. Then screw every
  screw into the nuts of its size and note the screw and the standing and lying nut of the best pair
  (no play, no force). A best piece at the END of the ladder means the right value may lie beyond
  it: print a coupon centred there (`--center -0.1mm`). `--steps 1` tries ONE fit at a time: per
  size one screw and one nut each way, all at `--center`, 1 groove; it fits → record it, else print
  the next centre (`--center -0.05mm` looser, `-0.15mm` tighter) — a few pieces per try.
- **Recording.** `datum calibrate record --coupon coupon.datum --size M6 [--screw <grooves>]
  [--nut-standing <grooves>] [--nut-lying <grooves>] [--printer <id>] [--name <text>] [--file
  <path>] [--date YYYY-MM-DD] [--note <text>]` reads the best pair's marks (the grooves on the best
  screw, the best nut printed standing and lying — at least one) through the COUPON'S OWN ladder
  lines and records the clearances into a printer of the calibration file: only the values measured
  change, a new size or printer is added (`(new)` / `(was …)` per value), `measured_on` (default
  today) and `note` (default the marks) are set. The file is `--file`, else the nearest
  `datum-printer.toml` walking up from the working directory, else a new one beside the project's
  `datum.toml` (else in the working directory). The printer is `--printer`, else `[printer] default`
  of datum.toml, else the file's only printer; with several and none named it is refused. A coupon
  is recorded only into a printer of its own basis (a new printer, or one without a measured
  size, takes the coupon's); another basis is refused, exit `2`. The file
  is rewritten sorted (comments are not kept) and only when it reads back; marks the coupon does not
  have, a broken file or a bad id are refused, exit `2`, the file unchanged. A best piece at a
  ladder's end prints a `note:` (the right value may lie beyond it). One size per call:

```sh
datum calibrate coupon -o cal/coupon.datum --size M6 --size M8 --size M12
datum build cal/coupon.datum -o cal/coupon.stl          # print it, screw every screw into its nuts
# per size: the grooves on the best screw / standing nut / lying nut (example marks)
datum calibrate record --coupon cal/coupon.datum --printer neu --name "Neuer Drucker" \
    --size M6 --screw 1 --nut-standing 1 --nut-lying 1
datum calibrate record --coupon cal/coupon.datum --printer neu --size M8 --screw 2 --nut-standing 3 --nut-lying 3
datum calibrate record --coupon cal/coupon.datum --printer neu --size M12 --screw 3 --nut-standing 3 --nut-lying 4
```


---

## 12. ISO fit classes

A fit-class ident lexes as a normal identifier and resolves to `FitClass` when it is not a bound
name. The recognizer accepts 1–2 ASCII letters then 1–2 digits (length 2–4). An **uppercase**
leading letter is a hole; **lowercase** is a shaft. Modeled symbols (reference band >6..10 mm),
with (lower, upper) deviation in µm:

| symbol | role | (lower, upper) µm |
|---|---|---|
| `H7` | hole | (0, +15) |
| `H6` | hole | (0, +9) |
| `g6` | shaft | (−14, −5) |
| `f7` | shaft | (−28, −13) |
| `h6` | shaft | (−9, 0) |
| `k6` | shaft | (+1, +10) |
| `p6` | shaft | (+15, +24) |
| `s6` | shaft | (+19, +32) |

A fit pair classifies as Interference / Clearance / Transition from exactly one hole + one
shaft. Two holes or two shafts (e.g. `H7/H7`) is **Invalid**. An unmodeled symbol (`z9`) is
"unknown fit class". A fit class is used as the `fit: FitClass` field of a `Bore`/`Shaft`
interface struct, e.g. `Bore { d: 8.0mm, fit: H7 }`.

---

## 13. Error codes

**Front-end.** `E0001` lex (illegal character, e.g. `!`, `@`, or a string that is not closed);
`E0541` lex (a wrong escape in a string, §1.5); `E0004` lex (numeric literal out
of range); `E0002` parse (generic syntax error, plus targeted messages like the one-name
`let (a)`); `E0960` a parameter / field / context described twice by `///` doc comments (§1.1).
`N0001` is an advisory note (obligations deferred — not an error). At export, `W0960` names an
exported parameter without a description, `W0961` a description over 160 characters, `W0962`
an exported parameter that changes no document of the export.

**Type checker.** The generic catch-all is **`E0100`** (dimension mismatch, annotation mismatch,
unknown name/type, struct/field errors, argument arity/type, illegal assignment target). The
collection / control-flow band carries precise codes:

| code | meaning |
|---|---|
| `E0110` | non-`Bool` `if` condition; comparing or calculating with a `Text`, or a type `label` does not print (§6.4) |
| `E0111` | non-`Count` range bound |
| `E0112` | `for` over a non-list / non-range |
| `E0113` | destructuring arity mismatch / non-tuple value or annotation |
| `E0114` | bad list/tuple literal (empty list, `Unit` element, non-joining, arity < 2, `()`) |
| `E0116` | non-`Count` index |
| `E0117` | indexing a tuple (destructure instead) |
| `E0118` | `len` / `concat` misuse / indexing a non-list |
| `E0119` | bad spread (non-variadic target, non-list, or outside arg position) |
| `E0120` | a struct named like a built-in type or process |
| `E0121` | a struct field read names a field the struct does not declare (§3.2) |
| `E0122` | a module context's name reused in its module (binding, item, second `context`) (§3.7) |
| `E0123` | a module context set (`c: …`) inside a module that declares it (§3.7) |
| `E0124` | a context set at a call whose function does not read it (§3.7) |
| `E0125` | the same context name with another type across modules (§3.7) |
| `E0126` | a context default reads a context of its own module (§3.7) |
| `E0127` | `fn main` reads a context (§3.7) |
| `E0128` | a context default of the wrong type (§3.7) |

**Part names and the project file (`E0200`–`E0210`, `W0200`–`W0202`, §7.5)** — `E0200` a string
literal assigned to anything but a part name (or a `.name` given no literal), `E0201` not a plain part name,
`E0202` one distinct part with two names, `E0203` one name on two distinct parts (or two names
that differ only in case), `E0204` / `E0205` the project file `datum.toml` is no TOML / breaks its
schema (its `[tree]`: `E0950`, its `[partlist]`: `E0965`), `E0206` a name off the convention,
`E0207` a broken registry, `E0208` a name in conflict with the registry, `E0209` a writing command
refusing an unregistered name, `E0210` `datum names` refused; `W0200` a name not registered yet,
`W0201` the Verfahren code vs the part's process, `W0202` the Rang code vs what is named;
`datum names csv` warns `W0965` (a name off the convention) and `W0966` (an entry without a date).

**Evaluator (`E03xx`)** — notable: `E0300` fuel exhausted, `E0301` arithmetic, `E0302` unbound
name, `E0305` division by zero, `E0310` unknown function, `E0311`–`E0314` builder/accessor,
`E0315` recursion depth, `E0316`–`E0332` contract forms, `E0331` non-positive center distance,
`E0332` duplicate interface on a face, `E0340`–`E0345` standard-part builders (`E0343` =
unknown size/designation), `E0350`/`E0351` `bolt`, `E0352`–`E0354` `bayonet`, `E0356` locator
frame not derivable, `E0357` `glue`/`nest`/`panel_mount` arity, `E0358` located/un-located mix,
`E0505`/`E0506` a `panel_mount` nut that is not a nut / has no panel thickness,
`E0364` frame not carried into its member, `E0365` redundant located connector misaligned, `E0368` connector to a shape in no emitted
deliverable, `E0366`
nested part not retained (`datum assembly`), `W0369` a bolt that a later part covers
(`datum assembly`, a warning), `E0367` robot-plan on located connectors,
`E0372`–`E0378` assignment / named-arg,
`E0387` import cycle, `E0388` ambiguous import alias, `E0389` import sandbox escape, `E0544` a font file that cannot be used, `E0390` no
`fn main`, `E0391` `main` emits nothing, `E0392`/`E0393`/`E0394` `if`/`for` eval,
`E0395` bad spread, `E0396`–`E0398` index/list eval, `E0399` empty tuple.

**Geometry-builder guards (`E04xx`)** — every degenerate input to a deep-modeling builder gets a
localized code at the kernel boundary (each is also documented inline at its builder in §8.1):
`E0422` non-positive `box` extent, `cylinder` diameter or height, or `bore_hole` diameter, `E0423`/`E0424` empty `linear_pattern` count / non-positive
spacing, `E0425`/`E0426` empty `circular_pattern` count / non-positive radius, `E0427`/`E0428`
degenerate `revolve` width-or-height / angle outside `(0, 2π]`, `E0429`/`E0430` non-positive
`fillet` radius / radius too large for the smallest edge, `E0432`/`E0433` non-positive `chamfer`
distance / distance too large for the smallest edge, `E0431` pattern count over the 10000-copy cap.

The Pillar-2 deep-modeling band continues contiguously: `E0434` a `.face_*`/`.edge_*` tag names no
sub-shape (a zero-match selector, never a silent empty set), `E0435`/`E0436` non-positive selective
`fillet_edges`/`chamfer_edges` size / size too large for the smallest selected edge, `E0437`/`E0438`
degenerate `shell` thickness / open-face set, `E0439` degenerate profile dimension,
`E0440` degenerate-or-runaway `arc_path`/`helix_path`, `E0441` non-positive `extrude`/`loft` height,
`E0442` a `loft` with fewer than 2 (or more than the 256-section cap) profiles, `E0443` an
`extrude`/`sweep`/`loft` kernel build failure (self-intersecting sweep, incompatible loft sections),
`E0444` an `edge_between(...)` that does not name exactly one shared edge, `E0483` a
`fillet_in`/`chamfer_in` region that selects no edge (or whose round would propagate past it, or that
is not a valid closed solid). (The drawing verb's `--section` plane errors are `E0484`, §14.)
`E0485` (eval) a math-function **domain** error: `tan` at a pole, `sqrt` of a negative,
`atan2(0mm, 0mm)` (§8.4). `E0486` (eval) an invalid polygon, spline landmark loop, line/arc outline or sector, `E0487` an
`offset_profile` that collapses/splits the outline, `E0488` a `fillet_profile` radius that is
non-positive, mis-counted or does not fit (§8.1), `E0489` a `mirror` with a zero plane
normal, `E0490` an `intersect` whose operands do not overlap (empty result). `W0491` (a
**warning**, never fatal) a `cut_opt` whose tool missed the base, which is used unchanged.
The W3 modeling vocabulary (§8.1): `E0492` a `sphere` with a non-positive diameter (eval),
`E0493` a `revolve(profile, …)` whose profile crosses its axis (kernel), `E0494` a degenerate
`point_path` / `closed_point_path` (eval), `E0495` a point-path sweep whose path runs along `up`
(kernel), `E0496` a point-path sweep that folds / self-intersects (kernel), `E0497` a list
comprehension (or `concat`) longer than 100000 elements (eval, §6.1). Texts (§6.4): `E0540` a
`Text` over 256 characters, or one that cannot be set on a part: empty, a character without a letter, or
letters that run both ways.
On parts (§8.5): `E0542` an option of `text_profile` / `text_width` written wrong (typeck), `E0543` a letter
height or stroke that cannot be made, `E0545` a text where one closed outline is needed, and the
**warnings** `W0540` a text that comes out mirrored, `W0541` centres of letters that fall out of a part,
`W0542` a value that is not zero and prints as `0`. `E0485` also covers
`asin`/`acos` outside `[-1, 1]`.

The **Pillar-5 import + design-around-bought-parts band** continues in the same `E04xx` range:
`E0445` an `import_geometry` asset missing/unreadable at build, `E0446` a malformed file / no
solid (the reader's done-flag gate), `E0447` an unsupported asset extension (caught in eval, so
even `check` reports it), `E0448` a `.mate_*` on a mesh with no clean analytic feature (an STL), or an
`import_assembly` of a file without a solid or with a solid that is none (the warning `W0448`: with
surfaces beside its solids),
`E0449` an illegal in-place edit of an imported solid (no construction history — `shell` /
selective `fillet_edges`/`chamfer_edges` of a bought part), `E0450`/`E0451` a `.mate_*` that
names zero / ambiguous mate features, `E0452` an invalid `pocket_to_fit`/`insertion_bevel` fit
class (a second hole where a shaft is wanted), `E0453`/`E0454` a degenerate `insertion_bevel`
lead-in / clearance, `E0455` a derived bevel setback too large for the mouth, `E0456` a
`pocket_to_fit` pocket that exceeds the base wall, `E0457` an imported asset whose content hash
could not be computed (a determinism guard), `E0458` an imported asset that resolves outside the
project root at build time (a TOCTOU sandbox guard), `E0459` an `insertion_channel` kernel
offset/sweep/cut failure or non-positive clearance, `E0460`/`E0461` an `insertion_channel` entry
face tag naming no base face / a non-box base, `E0462` an `insertion_channel` far-wall breach
without `insertion_channel_through`, `E0463` an `insertion_channel` STL insert / an
`insertion_channel_fit` interference fit with no positive clearance, `E0464` a `rotate` whose axis
direction `(ax, ay, az)` is zero (no rotation axis).

**Buildability / DFM (`E05xx`)** — a hard manufacturability rejection in the `check` phase (see
§11.1): `E0500` minimum wall below the declared process `min_wall`.

**Retained joints (`E0720`–`E0735`, `W0720`/`W0721`, §9.3)** — builder / `joint` operand errors
`E0720`–`E0724` at eval; the analytic proofs at check (`E0725` no FDM, `E0726` snap without a
material, `E0727`–`E0729` not assembleable, `E0730`–`E0732` not retained / too weak, `E0733` not
free); the kernel proofs before any write (`E0734` collision in range, `E0735` the real geometry
lets the feature out). `W0720`: keyed retention is conditional; `W0721`: indeterminate.

**Dovetails (`E0793`–`E0799`, `W0787`–`W0789`, §9.3)** — `E0793` a bad `dovetail_joint` /
`lap_dovetail` argument or field, `E0794` bad `joint(socket, tail)` operands / a dovetail that joins nothing; the proofs
(analytic at check, measured in `datum assembly`): `E0795` the tail can be pulled out across the
seam, `E0796` the fit jams / is too loose / cannot stop on its ledge, `E0797` the tail is too
weak for its `hold`, `E0798` a half does not print in its `print_up` (a lap's face looking down
above the bed without `supported`), `E0799` the built halves
do not carry the features (tail not fused whole, a tail not attached to its half, material left
in the socket). `W0787` proven
on the default hold, `W0788` never joined, `W0789` a measured proof not decided.

**Rides (`E0750`–`E0767`, `W0750`, §9.4)** — `E0750` a bad `ride` / `tensioner` / `wheel` argument (eval /
typeck); at check: `E0751` a ride's members (track, links, idler) are not usable, `E0752`
consecutive links not joined by exactly one retained joint, `E0753` a link's joint centres (pitch
mismatch, coincident, along its `+Z`), `E0754` the track path / chain cannot be solved, `E0755` no
closure inside the tensioner travel at the build phase (with the best residual), `E0756` a joint
outside its operating range at the build phase; from `datum simulate --motion` / `--motion`:
`E0757` a joint outside its range at some phase of the circulation, `E0758` the loop cannot close
somewhere in it, `E0759` a body collides at some phase; `W0750` a motion / clearance bound that
could not be certified (exit 3); at check also `E0760` a connector between parts that move differently along the ride, `E0761` a second ride, `E0762` not enough slack for the closing snap; at `datum assembly` the chain's open assembly: `E0763` a snap onto the open chain blocked, `E0764` a link that cannot get into the track (laid in / dropped in / at the threading entry), `E0765` a threaded link colliding along the path, `E0766` a joint out of range while threaded, `E0767` no room for the closing snap's stroke.

**FEM load cases (`E08xx` / `W08xx`, §9.2)** — at check time: `E0800` a bad
`fixture`/`force`/`load_case` argument, `E0801` no fixture, `E0802` no nonzero force, `E0803` an
out-of-range number (mesh size), `E0804` a loaded part without a material, `E0805` a malformed FEM
obligation (one on another part than its case, or an unprovable direction), `E0812` a loaded part
without a process, `E0813` a `joint_tension` feature that is not a placed joint feature of the
part, `E0814` a `joint_tension` pulling a joint toward its opening (or a hinge along its axis).
From `datum simulate` / `--fem`: `E0806` a
region that selects no surface, `E0807` a region that is not a usable solid, `E0808` a force on a
fixture, `E0809` an unconstrained piece, `E0810` the fixture exclusion covering the part, `E0811` a
`simulate -o` output problem, `E0817` an assembly fastener that cannot be modelled (at check
time `E0815` a bad joint model, `E0816` `joint_gap` on a single-part or `tied()` case);
INDETERMINATE (exit 3): `W0800` FEM not run (no `--fem`), `W0801`
tools / kernel missing, `W0802` not converged, `W0803` element cap / timeout, `W0804` pipeline
failure, `W0805` a FAIL on a mesh-limited upper bound, `W0806` a region (or an assembly member's
share of it) the mesh cannot resolve, `W0807` an assembly's contact solve not converged,
`W0808` a `joint_gap` that measured nothing (no faces touching in the design), `W0809` a
fastener the mesh could not preload; a warning that changes no verdict and no exit code: `W0816`
singular edge peaks not counted in the safety factor. Full entries: `docs/ERRORS.md` §4c.

**Springs (E0830–E0851, W0830–W0834, §9.6)** — `E0830` stock or dimensions,
`E0831` binding or accessor, `E0832` alignment, `E0833` below the minimum working
length, `E0834` loss of preload, `E0835` strength, `E0836` buckling, `E0837` guide
coverage or fit, `E0838` no bearing patch, `E0839` collision, `E0840` blocked mounting,
`E0841` statics binding, `E0842` no admissible equilibrium, `E0843` ambiguous or unstable equilibrium,
`E0844` missing restoring preload, `E0845` working geometry, `E0846` drive dimension,
`E0848` printed-spring practice or domain, `E0851` printed-leaf equilibrium screen
or nonconvergent operating solve.
`W0830` unresolved travel, `W0831` unmeasured geometry, `W0832` unproven mounting,
`W0833` unresolved effort or requested FEM, `W0834` external hold on a loaded
living hinge. See [the spring diagnostic catalog](docs/ERRORS.md#4f-springs--the-e083x-band).

---

## 14. CLI and exit codes

Subcommands (each accepts a `.datum` file or a module directory):

- `--printer <id>` (every subcommand) — the DEFAULT printer of the design's `datum-printer.toml`
  (§11.4): it prints every part whose source names no printer, over `[printer] default` of
  datum.toml. Every compiling command builds with the nearest `datum-printer.toml` walking up from
  the design; one that does not hold `<id>` (or none found) is exit `2`.

- `datum check FILE` — compile + static checks (runs typeck and eval; no output written).
- `datum build FILE -o out.stl|.step [--fem]` — compile, lower, export, discharge obligations.
  (An `.stl` of a single part is written in its print orientation, §7.4.) A STEP or STL that would not
  hold the whole part is not written: `E0518` (`export`: below an `E0510`; `assembly -o`: `E0502`).
- `datum export FILE -o DIR` — one `<part>.step` (modeling frame) + `<part>.stl` (IN PRINT
  ORIENTATION: turned so the part's `print_up` points `+Z`, §7.4) per fabricated part, plus ONE
  `<deliverable>.3mf` per deliverable with 3-D printed parts: every printed part of it (not a
  laser-cut plate, a `cnc_mill` / `turning` / `casting` part or `reference(…)` geometry; no
  process named counts as printed) as one object in print orientation, resting on the bed, with
  one build item per copy — load it in the slicer and let it arrange the beds. Named by the
  deliverable's `part.name`, else its `emit`. A print the plan shares between deliverables (a
  living hinge two machines share, the same machine emitted in another pose) is in the 3MF of
  the FIRST deliverable that plans it, with all its copies — like its STL — so the 3MFs together
  are exactly the print list (a later deliverable's 3MF lacks it); deliverables of the same
  name share one 3MF. A slicer saves its project (supports, plates) into the 3MF it opened, so
  an existing `<deliverable>.3mf` that datum did not write (its own three parts, `datum` as
  the model's `Application`) is never replaced — checked before meshing and again right before
  the files are moved into place: the export stops with `E0510` and writes nothing — move or
  rename the project. Imported assemblies (`import_assembly`) are environment geometry too.
  Every mesh (STL, 3MF; also `build -o x.stl`) lies within `--deflection` of the exact surface
  — default 0.01 mm, measured on every triangle (its centre and edge midpoints against the
  surface) and refined until it holds.
- `datum export FILE --target fusion -o DIR [--fn <part>] [--set name=value]… [--param name]…
  [--part <name>] [--strict]` — PARAMETRIC export to Autodesk Fusion: the part function (default
  the first `emit`), pinned like `datum configure` (its defaults, `--set`; a struct argument or
  module context through its constructor's fields, `--set c.tb=4mm`; `--param` exports only the
  named parameters, every other one a constant; with `--documents` the free parameters live in
  ONE parameters document every part document derives, and `--param-check name=value` writes a
  check `datum fusion-push` runs: the parameter changed there, every part and occurrence against
  datum's build and solve at that value — `docs/targets/FUSION.md` §13.6), as `<design>.fusion.ts` (a
  script that rebuilds it with the parameters as Fusion user parameters) +
  `<design>.fusion.params.ts`. An assembly becomes one component per distinct part, its copies
  occurrences at the solved poses, each placed by a joint that follows the parameters
  (`docs/targets/JOINTS.md`), nested `br/a` sub-assemblies, fasteners and
  panel nuts as purchased parts. The joint proofs and the obligations run before anything is
  written; `--strict` refuses any frozen / fixed / structural fallback (`E0920`). Codes
  `W0901`, `W0910`–`W0913`, `W0920`–`W0923`, `W0940`, `W0941`, `W0950`, `W0960`–`W0962`,
  `E0920`–`E0924`, `E0927` (`docs/ERRORS.md` §4e).
- `datum fusion-push DESIGN.fusion.ts [--project NAME] …` — runs an export's scripts in cloud
  Fusion over the Fusion MCP server and saves the result into a project; a `--documents` export
  is pushed as an update of a folder (an existing one with `--folder` / `--into`, else a new one
  in the project; with `--tree` a folder TREE by `datum.toml`'s `[tree]` rules, §7.5), and every
  build script ends with the datum check against datum's own build. Codes `E0925`, `E0926`, `E0928`–`E0930`, `E0951`–`E0953`, `E0955`, `E0956`
  (`docs/ERRORS.md` §4e); every flag: `AGENTS.md`; the whole flow: `docs/targets/FUSION.md` §14–§15.
- `datum names list|register|rename|retire|rebind|csv|backfill PATH …` — the design's part names
  and the project's name registry (§7.5): `list` (every named part, the identity of its part, its
  registry status), `register` (record every unregistered name; the design must be accepted),
  `rename PATH OLD NEW` (OLD stays retired, `renamed_to = NEW`), `retire PATH NAME [--note …]`,
  `rebind PATH NAME` (the `.name` assignment moved), `csv PATH [--include-retired] [-o FILE]` (the
  part list, `[partlist]`), `backfill PATH [--registered DATE] [--retired DATE] [NAME …]` (at least
  one date; a known date where the registry has none). Exit `0`, `1` a rejected design, `2`
  refused (`E0210`).
- `datum verify FILE [--fem]` — compile + measure obligations (no export). FEM obligations
  (§9.2) are measured only with `--fem`; without it they are INDETERMINATE (`W0800`, exit 3).
- `datum simulate FILE --motion [--fem]` — the MOTION check of every `ride(...)` (§9.4): per ride
  the kinds and the span (complete circulation or the proven pattern period), a per-kind-pair
  per-DOF joint-range table (range, worst sampled + joint + phase, certified bound, verdict), the
  tensioner envelope + slack, the chord deviation per kind and the clearance summary, then the
  `E0757`–`E0759` / `W0750` diagnostics and LAST the timings. `--fem` runs the FEM cases too.
  Exit `1` on a violation, `3` on an undecided bound, else `0`. `build` / `verify` accept
  `--motion` for the same report. A geometry write for a threaded ride checks circulation
  before writing (§9.4).
- `datum simulate FILE [-o DIR]` — run every FEM load case (§9.2): a deterministic table (part,
  case, material, max von Mises, max interlayer stress + its mode, safety factor + its check, max
  deflection, mesh, status: settled / mesh-limited upper bound / `edge` or `hot spot` when the
  safety factor governs next to an edge / `N edge peak(s) W0816`), per-case notes, the FEM
  obligations' PASS / FAIL / INDETERMINATE, one `<part>-<case>.vtu` per case into `DIR` (ParaView),
  and LAST a `timings` block with wall-clock times, cache status, and solver work. Exit `1` on a
  defective case / failed FEM obligation, `3` when something could not be measured, else `0`.
- `datum assembly FILE [-o out.step]` — solve the EMITTED assembly (with several `emit`s: each
  emitted assembly in turn, under an `== assembly <name> ==` header; never a shape that is
  built but not emitted; `-o` with several is a usage error, exit `2`): instructions, no-loose-parts (DOF +
  the `nest` retention proof), collision, insertion order with every bolt and panel nut in it (a tool
  has to reach a bolt when it goes in). With `-o` it also writes
  ONE **assembled STEP** (`.step`/`.stp`, else `E0501`, exit 2): every member at its solved pose as a
  separate named, coloured solid (product names from the `assembly(a, b, …)` bindings, nested as
  `br/a`; fallback `part-<i>`) plus every bolted fastener's norm envelope (`ISO 4762 M2x6`, `-2`, …)
  under a top assembly product named after the emitted function — byte-deterministic (pinned header,
  canonical style block). The file is written even when a check fails; the exit code reports the
  checks. Refusals: `E0503` an unplaced member, `E0504` an unplaceable fastener, `E0502` a writer
  failure.
- `datum draw FILE -o out.{svg|pdf|png}` — compile a part (the same path as `build`), select the
  single emitted deliverable (an assembly drawn as BUILT: every member at its solved pose), and write a **deterministic 2D engineering drawing** (M11). The
  emitted solid is HLR-projected from the OCCT B-rep into the **four** standard views —
  **front, top, right, iso** — and laid out in a fixed 2×2 grid on a 297×210 (A4) sheet, with
  view labels and a **title block** (part name, measured overall W×D×H mm, scale, units, the
  projection method, `datum cad v<VERSION>`, sheet 1/1). The sheet is a **third-angle projection**
  (stated in the title block): every view is the part seen **from** the side it is named after —
  **FRONT** from `−Y` (`+X` right, `+Z` up), **TOP** from **above** (`+Z`; `+X` right, `+Y` up, so
  the part's front edge is the view's bottom edge, next to FRONT), **RIGHT** from `+X` (`+Y` right,
  `+Z` up, front edge on the left, next to FRONT), and **ISO** from front-right-above (`+X −Y +Z`),
  showing those same three faces. A feature on the top face is therefore **solid** in TOP, not dashed.
  The **overall** W×D×H is the part's **tight** bounding box (OCCT `BRepBndLib::AddOptimal`, exact
  geometry, no tolerance inflation), so a filleted or tilted part reports its true size (the fast
  conservative box the solver uses internally for sweep / insertion / grasp bounds can be millimetres
  larger). The **output format is chosen by the extension**:
  - **`.svg`** — the Phase-1 deterministic SVG vector sheet.
  - **`.pdf`** — a deterministic, dependency-free **vector PDF 1.4** (A4 landscape, base-14
    Helvetica) — the literal Pillar-1 "vector PDF drawing" (validated with `qpdf --check`).
  - **`.png`** — a deterministic, dependency-free **8-bit grayscale raster** (1188×840 @ 4 px/mm) —
    the AI-readback format (vision models consume raster, not SVG/PDF markup).

  All three render the **same** projected drawing through one shared `SheetLayout`, so they can never
  disagree; each is **deterministic** (two runs byte-identical on a fixed platform — coordinates
  quantized to 1e-4 mm, segments canonical-sorted, floats via the same formatter the rest of the
  compiler uses; the PDF/PNG writers are hand-rolled, no new dependencies). Like `build`, this verb
  needs the **`occt` feature** (the default); a `--no-default-features` binary prints a clean
  "built without OCCT" error. Exit codes follow the table below: **0** drawing written, **1**
  rejected program or a degenerate solid that projects no visible edges (**`E0470`**), **2** usage /
  I/O (missing file, an extension that is not `.svg`/`.pdf`/`.png`, or multiple emits + one `-o`).
  A view that fails to project while ≥1 other view succeeds is **not** an error — the drawing is
  still written and the dropped view is surfaced as a `note:` line, never silently.

  **`--section <axis>=<offset>` — section views (see internal features).** Repeatable (at most 8;
  `axis` is `x`/`y`/`z`, `offset` a number of mm with an optional `mm` suffix: `x=0`, `y=12.5mm`,
  `z=-30mm`). Each adds a view labeled `SECTION X=0` below the four standard views (the sheet grows
  90 mm taller per row of two): the part **cut by the plane `p[axis] = offset`**, the half nearer the
  viewer removed, seen **face-on**, with the **cut faces hatched** (45° lines at a fixed 1.5 mm sheet
  pitch, even-odd filled so holes/pockets stay clear) and the remaining **visible** edges drawn as in the
  standard views (hidden edges are omitted, the drafting convention for sections). Orientation: `X`
  sections are seen from `+X` (`+Y` right, `+Z` up); `Y` sections from `−Y` like the FRONT view (`+X`
  right, `+Z` up); `Z` sections from `+Z`, a plan view looking down (`+X` right, `+Y` up). Sections share
  the four-view scale unless one would not fit its slot (then one smaller shared scale, named in each
  label). The line drawing stays **byte-deterministic** in all three formats, and a sheet **without**
  `--section` is byte-for-byte unchanged. A plane lying exactly **on a planar face** (a pocket floor, a
  step) is cut **0.01 mm past it** instead — `+axis` first, then `−axis` — and the view is labeled
  `SECTION Z=10 (CUT AT Z=10.01: PLANE ON A FACE)` with a `note:` on stdout (the section keeps its requested
  identity, e.g. SVG `data-section="SECTION Z=10"`). A plane outside the part's extent, cutting no material,
  or on a face where neither nudge sections the part is **`E0484`** (exit **1**, never a blank view); a malformed spec or more than 8
  sections is a usage error (exit **2**). On a `--color` sheet, sections stay line views.

  **Hidden (dashed) lines.** A feature occluded behind material — e.g. a through-bore in an edge-on
  (front/right) view, or where it is hidden in the iso — is drawn as **dashed** hidden lines, the
  engineering convention (visible edges stay solid). All three formats dash them deterministically (a
  fixed dash length); a segment visible in any view never also draws dashed.

  **`--color` — shaded render.** Pass `--color` to render each view as a proper **shaded 3D
  solid**, drawn by the renderer of the viewer (orthographic, white background) — **not** colored
  face fills. It needs a graphics device but no screen: a graphics card, or without one Mesa's
  software driver (package `mesa-vulkan-drivers`). Without either it is `E0471`. You get real
  shading, correct **hidden-surface removal**, and **holes that are real holes** (a through-bore reads
  as an actual hole, not a black edge over a solid fill). Each SOLID is drawn in its own per-part
  palette color, so the two gears of a pair read as distinct parts while surfaces *within* a part read
  by **shading**, not noise; visible edges stay crisp and black, and the borders of a fillet, where
  the surface goes on without a corner, are faint. Each view is at the scale of the sheet. This is
  **opt-in** — the default output stays a clean black-on-white line drawing. All three formats
  **embed the RGB raster**: the PNG blits it (8-bit RGB, the default PNG is grayscale), SVG carries
  it as `<image href="data:image/png;base64,…">`, PDF as an image XObject.

  Because this is a **GPU render**, its output is deterministic **per-machine** but is **not** part of
  the cross-platform byte-identity guarantee (its tests assert *structure* — an embedded image / RGB
  PNG — never bytes). The default line drawing keeps the full determinism guarantee. (Where many edges
  lie closer together than a few pixels, as on the teeth of a gear seen from the side, they get
  fainter instead of running together into a black bar.)

  ```sh
  datum draw examples/box_plate.datum -o /tmp/box_plate.svg
  datum draw examples/box_plate.datum -o /tmp/box_plate.pdf
  datum draw examples/box_plate.datum -o /tmp/box_plate.png
  datum draw examples/bushing.datum   -o /tmp/bushing.png  --color   # RGB, shaded render
  datum draw examples/section_and_fillet_in.datum -o /tmp/dock.png --section x=40 --section z=5
  ```

  **Phase 2 limits (see `VISION.md` / `TODOS.md`):** hidden (dashed) lines and colored surfaces now
  ship, but there are still no fit/GD&T tolerance callouts, no per-feature dimension witness/extension
  lines, no `drawing { view … }` declaration grammar, and no detail (zoom) views; section views are
  axis-aligned planes only (`--section`).
- `datum draw FILE -o out.png --color-by part|feature [--legend out.json] [--section <axis>=<offset>]`
  — a picture to look things up in instead of a drawing: every part (or every construction step) in
  one flat, named colour, and a legend with each one's source line. `--section` removes the near
  side in every view; at most one, and a plane that misses the design is `E0484`. PNG only.
- `datum draw FILE -o out.{svg|pdf|png} --exploded[=groups]` — the emitted assembly pulled apart in
  one large view: every part and bolt moved out along the way it goes in, a dashed line back to its
  seat, numbered balloons and a part list with counts. `=groups` moves the groups of the source
  apart and keeps each together. The title block says whether the mounting order is proven. Not with
  `--section`, `--color` or `--color-by`. Exit `1` for a design of one part (`E0785`), `3` when it
  cannot tell that the order is that of the drawn parts (`E0792`; nothing is written).
- `datum lookup FILE --at x,y,z [--json]` — what lies at a point (mm, the coordinates of the
  exported STEP): the part, the construction step that made the surface, its source line, the calls
  that led there and the exact surface. Exit `1` rejected or nothing emitted, `3` not measurable
  (`E0792`).
- `datum configure FILE -o out.gen.datum [--fn <part>] [--set name=value]…` — try the arguments of a
  part function in the browser: the viewer with a parameter panel, until Ctrl+C. Save writes
  `fn <part>_configured()`, which pins the values, to `-o`. `--headless` writes the same file from
  the defaults and `--set` and opens nothing; `--render DIR` writes pictures of the part and its
  dimensioned plans instead. `--bind ADDR:PORT` serves the viewer to another machine. Usage errors
  (exit `2`, only `E0476` exit `1`): `docs/ERRORS.md` §6, `E0473`–`E0479`, `E0491`.
  Only numbers are set: a `Text` argument keeps its default ([§6.4](#64-texts-text)).
- `datum mcp [--bind ADDR:PORT] [--build-timeout SECONDS]` — the viewer for an AI agent: an
  MCP server on stdin / stdout, started by the agent's client (`AGENTS.md`, "Viewer").
- `datum robot-plan FILE -o DIR` — plan a **robot assembly** of the design. Solves the connector graph
  (the same path as `assembly`), then writes a plan FOLDER: **`plan.json`** — a deterministic per-part
  manifest (each part's declared feeder `pick_pose`, solved `seat` pose, the measured **grasp** — grip
  point, jaw-close axis, jaw width — and the pick→seat **motion path**: Approach → Insert, plus a
  **`Twist`** for a bayonet-locked part) — plus **one shaded four-view sheet per part**, each rendered
  **in the part's own feeder frame** (not its assembled seat) with the **grip point + jaw-close
  direction** drawn on. `-o` names a **directory** (created if missing). `plan.json` is
  **byte-deterministic** (a `Vec`-ordered, finiteness-gated manifest); the sheets are per-machine GPU
  renders (like `draw --color`). Needs the **`occt` feature** to MEASURE grasps — without it every
  grasp is INDETERMINATE and the command exits **3** (never a fabricated plan); an ungraspable or
  disconnected part is a localized `E060x` (exit **1**).
- `datum robot-plan FILE -o DIR --infer` — same output as above, but the motion is **INFERRED from
  geometry** instead of read from declared connectors. The deliverable must be a single multi-body
  `import_assembly` (§3.6); its members are exploded in canonical order and the `(member-0,
  member-1)` pair is analysed — **member-0 is ground** (seated first, `[Insert]`), **member-1 is
  the moving part**, carrying the recovered `[Insert]` (a coaxial slip fit) or `[Insert, Twist(θ)]`
  (a bayonet whose lock twist is recovered by a **bounded, deterministic** angular search). Only the
  two-body vertical slice is supported. The heuristic is deliberately **honest**: an assembly whose
  mating axis, straight separation, or unlock twist cannot be *confidently* established is
  **INDETERMINATE** (exit **3**, no `plan.json` written) — never a fabricated plan — via a localized
  `E0466`/`E0467`/`E0472`/`E0473`/`E0604`/`E0605`/`E0606` (see `docs/ERRORS.md`). Needs the `occt`
  feature (the explode + measurement are build-time); without it, exit **3**.
- `datum lex FILE` — token dump.

Exit codes:

- **`0`** — accepted (and every dischargeable obligation measured with no hard fail).
- **`1`** — rejected with hard errors, **or** a measured obligation hard-fails against the built
  geometry.
- **`2`** — usage / I/O (file not found, bad output extension).
- **`3`** — **indeterminate**: an obligation/collision/accessibility result could not be measured
  (geometry build failed, or the kernel-free path cannot measure it), or the design has FEM
  obligations and the command ran without `--fem` (`W0800`, §9.2). Distinct from `1` so CI
  never green-lights an unverified design.

Malformed input never panics — it is always rendered as diagnostics.

---

## 15. Worked examples (each is a complete, compiling program)

### 15.1 Canonical gear pair (`datum check` → exit 0)

```datum
struct Bore     { d: Length, fit: FitClass }
struct GearMesh { module: Length, pa: Angle, teeth: Count }

fn main() {
    process fdm;
    emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
}

pub fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Solid {
    let g1 = gear(module, z1, pa, 8.0mm);
    let g2 = gear(module, z2, pa, 8.0mm);
    connect(mesh(g1), mesh(g2));
    ensure(center_distance(g1, g2) == module*(z1+z2)/2);
    obligation(clearance(g1, g2) >= 0.2mm, fdm);
    return union(g1, g2);
}

fn gear(module: Length, teeth: Count, pa: Angle = 20deg, bore: Length) -> Solid {
    require(teeth >= 8);
    let pitch_d: Length = module * teeth;
    require(bore < pitch_d - 4.0*module);
    let axis: Axis = datum_z();
    let blank = cylinder(pitch_d, 6.0mm, axis);
    let body  = bore_hole(blank, bore, axis);
    provide(body.inner, Bore { d: bore, fit: H7 });
    provide(body.axis,  GearMesh { module: module, pa: pa, teeth: teeth });
    return body;
}
```

Note the named call args (`module: 2.0mm`), the defaulted parameter (`pa: Angle = 20deg`) that
precedes a required one, the `connect` deriving `g2`'s position, the tolerance-band `ensure`,
and the deferred `obligation`.

### 15.2 Control flow, lists, tuples, and spread (`datum check` → exit 0)

```datum
fn main() {
    process fdm;
    emit stack(3);
}

fn stack(n: Count) -> Solid {
    let axis: Axis = datum_z();

    // if/else as a STATEMENT (no value)
    if n >= 3 {
        require(n >= 1);
    } else {
        require(n >= 0);
    }

    // bounded for over a range
    for i in 0..3 {
        require(i >= 0);
    }
    // bounded for over a list
    for d in [2.0mm, 3.0mm] {
        require(d > 0.0mm);
    }

    // list, len, indexing
    let parts: [Solid] = make(axis);
    let count: Count   = len(parts);
    let first: Solid   = parts[0];

    // multi-value return + destructuring
    let (a, b) = two(axis);

    // spread a list into the variadic union
    return union(..make(axis));
}

fn make(axis: Axis) -> [Solid] {
    return [cylinder(10.0mm, 1.0mm, axis), cylinder(8.0mm, 1.0mm, axis)];
}

fn two(axis: Axis) -> (Solid, Solid) {
    return (cylinder(4.0mm, 1.0mm, axis), cylinder(6.0mm, 1.0mm, axis));
}
```

### 15.3 Standard parts, per-part process, and `bolt` (`datum check` → exit 0)

```datum
struct Bore  { d: Length, fit: FitClass }
struct Clamp { d: Length }

fn main() {
    process fdm;
    let plate = bracket();
    plate.process = cnc_mill;     // per-part override (assignable: .process / .material)
    emit plate;
}

fn bracket() -> Part {
    let axis: Axis = datum_z();
    let blank = cylinder(30.0mm, 5.0mm, axis);
    let body  = bore_hole(blank, 8.0mm, axis);

    // both bolt operands must be faces with a provided interface
    provide(body.inner, Bore  { d: 8.0mm, fit: H12 });
    provide(body.axis,  Clamp { d: 8.0mm });

    let screw = cap_screw(M8, 20);     // a StandardPart (bare M8, integer 20)
    bolt(body.inner, body.axis, screw);

    return assembly(body);
}
```

### 15.4 Multi-file module

`gearbox/main.datum`:

```datum
fn main() {
    process fdm;
    emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
}
```

`gearbox/gears.datum` (same directory — visible to `main.datum` with no import):

```datum
struct GearMesh { module: Length, pa: Angle, teeth: Count }

pub fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Solid {
    let g1 = mk(module, z1, pa);
    let g2 = mk(module, z2, pa);
    connect(mesh(g1), mesh(g2));
    return union(g1, g2);
}

fn mk(module: Length, teeth: Count, pa: Angle) -> Solid {
    let axis: Axis = datum_z();
    let body = cylinder(module * teeth, 6.0mm, axis);
    provide(body.axis, GearMesh { module: module, pa: pa, teeth: teeth });
    return body;
}
```

Build the whole module with `datum check gearbox` or `datum build gearbox -o out.stl`.
