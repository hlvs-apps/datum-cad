# datum CAD — Diagnostic Reference (AI generate→check→repair loop)

This is the **primary diagnostic reference** for an AI author generating datum source in a
`generate → compile-check → repair` loop. Every code, message, and exit code below was read
directly from the compiler source under `crates/datum-core/src/` and `crates/datum-cli/src/`,
and **every snippet was run against the real `datum` binary** to confirm the code it fires.

The binary used for verification was built **with the `occt` feature** (the default), so
geometry actually lowers and obligations are actually measured. Notes call out where a
`--no-default-features` (no-OCCT) build would differ.

---

## 0. How to read a diagnostic (read this first)

A diagnostic is printed as `[CODE] Severity: message` with a source caret. To repair, **read the
message text, not just the code.** Three rules govern the whole catalog:

1. **The pipeline short-circuits per phase.** Order is `lex → parse → typeck → eval → check`.
   A phase only runs if every earlier phase produced **zero** error-severity diagnostics. So a
   program with a type error never reaches evaluation, and a program with an eval error never
   reaches the static composition check. **You almost always see the *earliest* failure first.**

2. **The type checker (`E0100`) front-runs many runtime checks.** A large set of conditions that
   *also* have a dedicated evaluator code (`E03xx`) are caught earlier by typeck and reported as
   the generic **`E0100`**. Examples confirmed by running the compiler: an unbound name
   (`E0302` site) → `E0100 unknown name`; a bad `process` ident (`E0370` site) → `E0100 ... is not
   a built-in process`; a wrong-arity contract/builtin call (`E0316`/`E0340` sites) → `E0100 ...
   takes N argument(s)`; a non-deliverable `emit` (`E0371` site) → `E0100 ... expects a deliverable`.
   **When you generate ordinary source, expect `E0100` for these — the `E03xx` form only surfaces
   for code that is type-clean but fails at run time.** Each entry below marks whether typeck
   pre-empts it (`typeck pre-empts → E0100`) or it genuinely fires.

3. **The `E04xx` code space is overloaded across three phases** (`check`, `geom-lower`, CLI export).
   The same number means different things in different phases. **For any `E04xx`, the message text
   is authoritative, not the number.** See §6.

Severity legend: **E** error (rejects the program), **W** warning (non-fatal), **N** note
(informational), **D** discharge result (attached by the CLI when measuring obligations).

---

## 1. Phase: lex (`lexer.rs`)

### E0001 — unexpected character
A byte/slice matches no lexer rule. The operator set is exactly `+ - * / >= > <= < == =` plus
`( ) { } [ ] , : ; . ..` — anything else (`! % & | ^ ~ @ # ? $ \`) is illegal.
Message: `` unexpected character `X` ``. A string without its closing quote on the same line is this
code too: `` the string is not closed: … ``, marked at its opening quote.

Fires:
```
fn main() { let x = 1 != 2; emit x; }   // the `!` is not a token → [E0001]
```
**Fix:** there is no `!=`, `&&`, `||`, `!`, `%`. The only equality is `==` (a tolerance band, never
exact). Booleans come only from comparisons. Rewrite the predicate using `== > >= < <=`. For "not
equal" you must restructure the logic (e.g. assert the equality you want with `ensure(a == b)`).

### E0541 — a wrong escape in a string
In a string a backslash starts one of four escapes: `\"` (a quote), `\\` (a backslash), `\n` (a new
line), `\t` (a tab). The caret is on the backslash of
- any other pair: `` `\q` is no escape: in a string only … ``;
- a `\n` or `\t` in the path of an `import`, `import_geometry`, `import_assembly` or `import_font`:
  `` `\t` is a tab here, and a path has none: write paths with `/` ``;
- a quote that was meant to close the string: `"a\"` reads as an open string that holds `a"`.
```
import "lib\teil";                // [E0541] — write "lib/teil"
fn main() { let s = "it\'s"; }    // [E0541] — write "it's"
fn main() { let s = "a\"; }       // [E0541] — a backslash at the end is written "a\\"
```
**Fix:** write a backslash as `\\` and a path with `/`.

### E0004 — numeric literal out of range
A `Number` magnitude overflows `f64` — or its conversion to the canonical unit does (`kN` and
`GPa` scale by 1000, so a ~307-digit `kN` literal) — or an integer literal overflows `i64`.
Message: `` numeric literal `X` is out of range `` / `` integer literal `X` is out of range ``.
**Fix:** use a representable magnitude. Real-world CAD dimensions never approach this; if you hit
it, a value was generated with far too many digits.

---

## 2. Phase: parse (`parser.rs`)

### E0002 — parse error
**Every** parse failure carries `E0002`. The message is either chumsky's `expected A or B, found C` /
`unexpected C`, or a custom validated message. This is the code you get for any unsupported syntactic
form. Confirmed-firing examples and the form they forbid:

```
fn main() { let x = if true {1} else {2}; emit x; }   // [E0002] — NO if-expression
```
```
fn main() { while true {} emit datum_z(); }           // [E0002] — NO while/loop/match
```
```
fn main() { let (a) = foo(); emit a; }
// [E0002] tuple destructuring needs at least two names; write `let a = ...` for one binding
```

**Fix — the grammar is intentionally small. Do NOT generate any of these:**
- No `if`-expression. `if` is a **statement** only; `let x = if c {..} else {..};` does not parse.
  Compute both candidate values, or restructure so the value is produced inside each branch via a
  side effect you can observe (but note `let`s inside a branch do not leak out). In practice, push
  the conditional into a helper `fn` that `return`s, and call it.
- No `while`, `loop`, `match`. The only loop is the bounded `for` (§5).
- No maps/dicts/sets. Collections are homogeneous lists `[T]` and fixed tuples `(T, U, …)`.
- No user types beyond `struct`. No enums, type aliases, or generics.
- No comparing, adding, indexing or measuring of a `Text`; join texts with `label(a, b)`.
  A part name and an `import "…";` path are string literals, never a text that is computed.
- No `true`/`false` literals (they lex as identifiers → "unknown name"). Booleans come from `==
  > >= < <=` only.
- `let (a) = …` needs ≥ 2 names; for one binding write `let a = …`.

### E0005 — source nested too deeply
The source nests deeper than the parser accepts (`parser::MAX_PARSE_NESTING` = 1024, four times
the type checker's expression-depth limit), measured conservatively on the token stream: the
token counts of a run between `,` / `;` and of every bracket level enclosing it are summed.
The count starts over after a top-level closing brace. Adding independent functions or structs
does not increase the depth of an existing declaration.
Thousands of nested terms (`1mm + 1mm + …`, `-(-(-…))`, `((((…))))`, deeply nested `if` blocks)
are refused here, before any AST is built — a clean rejection (exit 1), never a stack overflow.
Message: `` source nested too deeply: about N levels of nesting here (the limit is 1024) … ``.
**Fix:** split the expression or block into `let` bindings / helper functions. (Anything nested
past 256 levels is already rejected by the type checker — `E0100 expression nested too deeply` —
so no program that could compile is affected.)

---

## 3. Phase: typeck (`typeck.rs`)

The type checker has one **generic catch-all, `E0100`**, plus a precise band `E0110`–`E0120` for
control-flow, collections and declarations. `E0100` covers: dimension mismatch, annotation mismatch, unknown
name/type, unknown function, struct/field errors, argument arity/type/name mismatches for user fns
and builtins, named-arg-to-positional-callee, illegal assignment target, `emit`/`process` outside
`fn main`, bad `process` ident, non-deliverable `emit`, field access on a non-shape, and "expression
nested too deeply". **Read the message** to know which.

### E0100 — type error (generic, catch-all)
Message varies by site. High-frequency cases you will hit, each verified to fire `E0100`:

| Generated mistake | Message (verbatim) | Fix |
|---|---|---|
| `1mm + 20deg` | `... incompatible dimensions` | `Length` and `Angle` never mix. Keep dimensions consistent. |
| `20N + 2mm`, `30MPa == 30N` | `` incompatible dimensions for `+`: `Force` and `Length` `` | Only equal dimensions add/compare. A stress check compares `Stress` to `Stress` (`f / (w * t) <= 30MPa`). |
| `let l: Length = 2mm * 3mm;` | `` type mismatch in let binding: expected `Length`, found `Area` `` | `mm * mm` is an `Area` (general unit algebra). Divide back by a `Length`, take `sqrt(area)`, or annotate `Area`. A derived dimension without a type name shows as its unit (`` found `N·mm/rad` ``, `` found `1/mm` ``). |
| `sqrt(4mm)`, `sqrt(20N)` | `` argument 1 of `sqrt` expects `Dimensionless` or a dimension with a square root (e.g. `Area`), found `Length` `` | `sqrt` halves exponents, so its argument needs even ones: `sqrt(w * w)` is a `Length`. |
| a 65-factor `mm * mm * …` | `` dimension out of range for `*`: … `` | A dimension exponent is bounded at ±64. Real formulas never get close — restructure the expression. |
| `emit datum_z()` (an `Axis`) | `` `emit` expects a deliverable (a Solid or Part), found `Axis` `` | `emit` only a `Solid`, `Part`, or `StandardPart`. |
| `process laser;` | `` `laser` is not a built-in process (expected one of fdm, sla, cnc_mill, turning, casting, laser_cut) `` | Use one of the six processes (§ language ref). |
| `p.color = red;` | `` the only assignable fields are a part's `process`, `material` and `print_up` … `` | Only `part.process = …;`, `part.material = …;` and `part.print_up = (x, y, z);` are assignable. |
| `emit nope;` (undeclared) | `` unknown name `nope` `` | Declare/bind the name, or call a real `fn`/builtin. |
| `require()` | `` `require` takes 1 argument(s), found 0 `` | Give the exact arity (see contract table §lang). |
| `cap_screw(M8)` | `` `cap_screw` takes 2 argument(s), found 1 `` | `cap_screw(size, length)` needs both. |
| `cylinder(d: 2mm, ...)` | `` built-in `cylinder` does not take named arguments `` | Builtins/contracts are **positional only**. Drop the names. |
| `x.inner` where `x: Length` | `` cannot access a field of `Length` `` | Only a `Solid`/`Part`/`StandardPart` has fields. |
| `emit`/`process` inside `if`/`for` | `` `emit`/`process` may only declare a deliverable inside `fn main` `` | `emit` and `process` are **only** valid at the top level of `fn main` — not inside any `for` or `if` block, and not in other functions. Move them out. |
| user `fn` arg type/arity/name wrong | `` `f` takes N argument(s)… `` / `` `f` has no parameter `x` `` / type-mismatch text | Match the declared signature; use named args to disambiguate. |
| `fn part(a: Length = b + 1mm, b: Length = 2mm)` | `` unknown name `b` `` | A parameter default may only reference parameters declared **before** it. Reorder so `b` precedes `a`. |

Example (dimension mismatch):
```
fn main() { let x = 1mm + 20deg; emit datum_z(); }   // [E0100] incompatible dimensions
```
**General fix strategy:** the message names the offending value, type, and expectation. Make the
value's type match the expectation per the assignability rules: scalars only add/compare within one
dimension (`*` and `/` derive a new one: `Force / Area` is a `Stress`); `Length`↔`Angle` never mix;
`Count`↔`Dimensionless` are interchangeable;
`Solid`→`Part` and `StandardPart`→`Part` auto-cast but **not** the reverse (so an `assembly(...)`
`Part` cannot be returned from a `-> Solid` fn).

### E0110 — a value that is no `Bool`, or a `Text` that is no number
**An `if` condition** must type as `Bool` (i.e. be a comparison).
Message: `` `if` condition must be a Bool, found `T` ``.
```
fn main() { if 1mm { } emit datum_z(); }   // [E0110]
```
**Fix:** make the condition a comparison: `if 1mm > 0mm { }`. There are no boolean literals or
boolean variables other than comparison results.

**A `Text` is neither compared nor calculated with** (LANGUAGE.md §6.4). Messages: `` `+` does not join
texts: write `label(a, b)` ``, `a Text cannot be compared: …`, `a Text is not a number: …`.
```
fn f(t: Text) -> Text { return t + "!"; }                       // [E0110]
fn g(t: Text) -> Text { if t == "A" { return "B"; } return t; } // [E0110]
```
**Fix:** join with `label(t, "!")`. To decide, pass a `Count` or a `Bool` and choose the text by it.

**`label` prints** a `Text`, a number (`Count`, `Dimensionless`), a `Length` and an `Angle`. Message:
`` `label` cannot print `Force`: divide it by its unit and name the unit, `label(x / 1N, "N")` ``.
**Fix:** divide by the unit; spread a list, `label(..xs)`.

### E0111 — `for` range bound is not an integer `Count`
A `for` range `lo..hi` requires both bounds to be `Count` (a bare integer).
Message: `` range bound must be an integer Count, found `T` ``.
```
fn main() { for i in 0mm..3mm { } emit datum_z(); }   // [E0111]
```
**Fix:** use bare integers for range bounds: `for i in 0..3 { }`. Dimensioned values cannot be range
bounds. To iterate dimensioned values, build a `[Length]` list and iterate that (`for x in xs`).

### E0112 — `for` iterates something that is neither a list nor a range
`for x in <e>` requires `<e>` to be a list `[T]` or an integer range `lo..hi`.
Message: `` `for` can only iterate a list or an integer range, found `T` ``.
```
fn main() { for i in 5 { } emit datum_z(); }   // [E0112] — `5` is a scalar, not a range/list
```
**Fix:** iterate a real list (`for x in [a, b, c]`) or a range (`for i in 0..5`).

### E0113 — tuple destructuring error
`let (a, b) = e;` where the annotation isn't a tuple type, the arity doesn't match, or `e` is not a
tuple. Messages: `destructuring annotation must be a tuple type…` / `tuple destructuring arity
mismatch: pattern binds N name(s) but value is a M-tuple` / `` cannot destructure a non-tuple value
of type `T` ``.
```
fn pair() -> (Length, Length) { return (1.0mm, 2.0mm); }
fn main() { let (a, b, c) = pair(); emit cylinder(a, b, datum_z()); }   // [E0113] arity
```
**Fix:** bind exactly as many names as the tuple has elements. `let (a, b) = pair();` for a 2-tuple.
Only destructure values whose type is actually a tuple.

### E0114 — list/tuple literal error
Bad list or tuple literal. Messages: `` a tuple element must be a value, found `()` `` / `a tuple
needs at least two elements` / `` a list element must be a value, found `()` `` / `empty list
literal has no element type; bind it with an annotation or give at least one element` / `` list
elements disagree: `A` vs `B` ``.
```
fn main() { let xs = [1mm, 20deg]; emit datum_z(); }   // [E0114] elements disagree
fn main() { let xs = []; emit datum_z(); }             // [E0114] empty list, no element type
```
The same code fires when `concat(xs, ys, …)` joins lists whose element types do not join:
`` `concat` joins lists of one element type: argument 2 is `[Angle]`, but the lists before it
are `[Length]` ``.

**Fix:** lists are homogeneous — all elements must join to one type (`[Solid, Part]` joins to
`[Part]` by covariance; `[Length, Angle]` does not join). A tuple needs ≥ 2 elements and no
`()`-typed element (so never put a `connect(...)`/`require(...)` call, which returns `()`, in a
list/tuple). For an empty list, give a type annotation: `let xs: [Solid] = [];`.

### E0116 — index is not a `Count`
`base[idx]` where `idx` doesn't type as `Count`.
Message: `` index must be a Count, found `T` ``.
```
fn main() { let xs = [1mm]; let y = xs[1mm]; emit datum_z(); }   // [E0116]
```
**Fix:** index with a bare integer: `xs[0]`.

### E0117 — indexing a tuple
Tuples are heterogeneous and cannot be indexed.
Message: `` a tuple cannot be indexed; destructure it with `let (a, b) = ...` ``.
```
fn pair() -> (Length, Length) { return (1.0mm, 2.0mm); }
fn main() { let t = pair(); let x = t[0]; emit cylinder(1.0mm, 2.0mm, datum_z()); }   // [E0117]
```
**Fix:** destructure: `let (a, b) = pair();` then use `a`/`b`.

### E0118 — indexing a non-list, or `len` / `concat` misuse
Indexing a non-list base, OR calling `len` other than with exactly one positional list argument,
OR calling `concat` with fewer than two arguments, a named argument or a non-list argument.
Messages: `` cannot index a value of type `T` `` / `` `len` takes exactly one positional list
argument `` / `` `len` expects a list, found `T` `` / `` `concat` joins two or more lists
(`concat(xs, ys)`), found 1 argument `` / `` argument 2 of `concat` must be a list, found `Length` ``.
```
fn main() { let x = len(5); emit cylinder(1.0mm, 2.0mm, datum_z()); }   // [E0118]
fn main() { let xs = concat([1mm], 2mm); emit box(1mm, 1mm, 1mm); }     // [E0118]
```
**Fix:** `len(xs)` / `concat(xs, ys)` where `xs`, `ys` are lists (wrap a single value: `[2mm]`);
index only lists. `len` and `concat` are builtins and win over any user `fn len` / `fn concat`.

### E0119 — bad `..` spread
A spread used wrongly. Messages: `` `..` spread is only valid for a variadic builtin `` / `` spread
element `E` not assignable to variadic param `P` `` / `` `..` can only spread a list, found `T` `` /
`` `..` spread is only valid in a call-argument position ``.
```
fn main() { let x = cylinder(..[1.0mm], 2.0mm, datum_z()); emit x; }   // [E0119] cylinder is not variadic
```
**Fix:** `..list` is valid **only** in a call-argument slot of a **variadic** builtin — that means
`union(..solids)`, `fuse(first, ..solids)`, `assembly(..parts)` or `label(..values)` only. The spread
element type must match the variadic param (`[Solid]` for `union` and `fuse`, `[Part]` for `assembly`;
`label` takes what it prints, else `E0110`). Spreading into a fixed-arity builtin (`cylinder`,
`bore_hole`, etc.) is illegal.

### E0120 — a struct named like a built-in type or process
A `struct` declaration takes the name of a built-in type (`Length`, `Angle`, `Count`,
`Dimensionless`, `Area`, `Volume`, `Mass`, `Time`, `Force`, `Stress`, `Torque`, `Stiffness`,
`Density`, `Bool`, `Solid`, `Part`, `Axis`, `Profile`, `Path`, `FitClass`, `StandardPart`,
`Material`) or of a built-in process (`fdm`, `sla`, `cnc_mill`, `turning`, `casting`, `laser_cut`).
Annotations resolve built-ins first, and `sla { … }` is a process settings literal, so such a
struct could never be named. Message: `` struct `Time` has the name of a built-in type; rename
the struct … `` / `` struct `sla` has the name of a built-in process; rename the struct … ``.
```
struct Area { w: Length, h: Length }   // [E0120]
struct sla { w: Length }               // [E0120]
```
**Fix:** rename the struct (`struct Footprint { w: Length, h: Length }`).

### E0121 — a struct or spring has no such field (typeck / eval)
A field read `s.f` on a struct value whose struct does not declare `f`. Message:
`` struct `Seat` has no field `width` (its fields: d, depth, n) ``.
```
struct Seat { d: Length }
fn w(s: Seat) -> Length { return s.width; }   // [E0121]
```
A field unavailable on the supported spring kind also triggers this error at type check.

**Fix:** read a declared field, or add it to the struct (and to every literal of it).

### Module contexts — `E0122`–`E0128` (`context.rs`, LANGUAGE.md §3.7)

`context c: Cfg = cfg();` declares a module CONTEXT: every function of the module reads `c`
without declaring it; it is passed down to every call into a function of a module that declares
the same context; it is set only where the module is entered from outside (`fn main`, or a module
that does not declare it) by named argument `c: …`, else it is the default. These codes come from
lowering the contexts (before typeck), so they arrive together and before any `E0100`.

### E0122 — the context's name is reused in its module
A parameter, `let` / tuple `let`, `for` variable or comprehension variable named like the
module's context, a top-level item (`fn`, `struct`, `import_geometry`) of that name, or the same
`context` declared twice in one module. Inside the module the name always means the context.
Messages: `` `c` is this module's context; a parameter or local binding cannot reuse its name ``,
`` context `board` has the name of a top-level item of this module ``,
`` context `c` is declared more than once in this module ``.
```
context c: Cfg = cfg();
fn board(c: Length) -> Solid { … }       // [E0122]
fn f() -> Length { let c = 2mm; … }      // [E0122]
```
**Fix:** rename the binding (or the context); the old `let c = cfg();` line goes — `c` is there.

### E0123 — a context set inside a module that declares it
A named argument `c: …` at a call from a function of a module that declares context `c` into a
function that reads it (or of a module that declares it). Inside, the context is passed down as it
is — it is never overridden. (The `<part>_configured` wrapper `datum configure` generates —
its file opens with `// GENERATED by \`datum configure\`` — enters the module from outside like
`fn main`, so its call may set `c`.) Message: `` the context `c` cannot be set inside a module that
declares it: it is passed down to `board` as it is … ``.
```
fn two() -> Solid { return board(c: cfg(tb: 5mm)); }   // [E0123]
```
**Fix:** for a one-off variant give that function an ORDINARY parameter (`fn board(t: Length =
c.tb)`) and pass it; to vary the context for the whole module, set it where the module is entered
(`lib::maschine(0mm, c: lib::cfg(tb: 4mm))` in `fn main`).

### E0124 — a context set at a call whose function does not read it
`f(…, c: …)` from outside where `f`'s module declares context `c` but neither `f` nor any
function it calls reads it — the value would be ignored. Message: `` `lib::plain` does not read
the context `c` of lib (neither it nor a function it calls reads `c`), so it cannot be set here ``.
**Fix:** drop the `c: …` argument (or call the function that reads it).

### E0125 — the same context name with another type across modules
A function of a module that declares `context c: A` calls a function of another module that reads
its `context c: B`, `A` ≠ `B`. A context passes down only between modules that declare it with the
same name AND type. Message: `` `lib::board` reads the context `c` of lib as `Cfg`, but this module
declares `c` as `Other` … ``.
**Fix:** declare the context with the other module's type (`context c: lib::Cfg = lib::cfg();`),
or rename one of the two contexts (then the call ENTERS the other module: its context is its
default or set there by `c: …`).

### E0126 — a context default reads a context of its own module
The default expression (directly, or through a function it calls) reads a context of the same
module — it would need itself. Message: `` the default of context `c` reads the context `c` of the
same module (directly or through a call) … ``.
```
context c: Cfg = grow();
fn grow() -> Cfg { return Cfg { tb: c.tb + 1mm }; }   // [E0126] at `grow()`
```
**Fix:** compute the default from constants and context-free functions (`cfg()` with default
arguments).

### E0127 — `fn main` reads a context
`fn main` is outside every module's context (it has no parameters), so it cannot read one, even in
a module that declares it. The same holds for a `<part>_configured` wrapper `datum configure`
generated (an entry like `fn main`, see E0123). Message: `` `fn main` cannot read the context `c`:
`main` is outside every module's context … ``.
**Fix:** read it in a function of the module (`fn thickness() -> Length { return c.tb; }`) and call
that; set it at the call (`thickness(c: cfg(tb: 4mm))`).

### E0128 — a context default of the wrong type
The default expression's type is not assignable to the declared type. Message: `` the default of
context `c` is `Length`, but the context is declared `Cfg` ``.
**Fix:** make the default produce the declared type (`context c: Cfg = cfg();`).

Not new codes: an unknown field `c.x` is `E0121`; a module WITHOUT the declaration reading `c` is
`E0100` `` unknown name `c`: `c` is a context of lib … `` (pass it as an ordinary argument); a value
of the wrong type at `c: …` is `E0100` (argument type); a POSITIONAL argument never binds a context
(`E0100` `` `lib::board` takes 0 argument(s), but more were given (its context `c` is set by name
only …) ``); a `context` without `= default` is the parse error `E0002`.

### Part names, the project file and the name registry — `E0200`–`E0210`, `W0200`–`W0202` (LANGUAGE.md §7.5)

`part.name = "3-BS-A-2001_Kopf";` names a part (or an assembly, or every part of a list). The
codes below come from typeck / eval (`E0200`–`E0202`), from the naming checks after evaluation
(`E0202`, `E0203`, `E0206`, `E0208`, `W0200`–`W0202`, `crates/datum-core/src/naming.rs`), from the
project files (`E0204`, `E0205`, `E0207` — their caret points INTO `datum.toml` /
`datum-names.toml`) and from the CLI (`E0209`, `E0210`).

### E0200 — a string literal where only a part name takes one
A string literal assigned to anything but `x.name` (`part.process = "fdm";`), or `x.name`
assigned a non-literal (`part.name = other;`, `part.name = label("Kopf_", 1);`). Messages: `` a
string is assigned only to a part's name (`part.name = "…";`): `part.process` does not take a
string ``, `` `part.name` must be a string literal ``. **Fix:** a part name is a literal written at
the assignment, not a `Text` that is bound or computed; every other field takes its own kind of value.

### E0201 — not a plain part name
The literal is empty, longer than 96 characters, holds a character outside `[A-Za-z0-9_-]`
(a space, an umlaut, `/`, `.`, a `\n`), starts with `-`, or is a Windows device name (`con`, `nul`, …).
The name is used unchanged as a file name, a STEP product and a Fusion document name. Message:
`` a part name may hold only letters A-Z / a-z, digits, `_` and `-` (…), found `ü` (write umlauts
as ae, oe, ue, ss) ``. **Fix:** `Fadenfuehrung`, words joined by `_`.

### E0202 — one part, two names
The same part's geometry named twice differently (two bindings / two statements), or two COPIES of
one distinct part (the same geometry, made and printed the same way — `datum export`'s
distinct-print rule) named differently. Messages: `` this part is named `B` here, but the same part
was already named `A` ``; `` this part is named `B`, but an identical part (the same geometry, made
and printed the same way) is named `A`; copies of one part share its name ``. **Fix:** give the
copies one name — or make them really different parts (geometry, process, material, `print_up`).

### E0203 — one name, two parts
Two DIFFERENT distinct parts (or assemblies whose parts differ) carry the same name, or two names
differ only in case (their files would collide on a case-insensitive file system). Message:
`` the name `X` is already given to a different part — a name names one distinct part ``. A
function that builds several distinct parts (`brett_t(bld, um)`) cannot name them with one literal:
name each where it is bound (`brett_a.name = "…";`, also on a list of its copies). **Fix:** one name
per distinct part.

### E0204 — the project file is not valid TOML (or unreadable)
`datum.toml` (found walking up from the entry) does not parse. The caret points into the file.
**Fix:** repair the TOML syntax.

### E0205 — the project file breaks its schema
An unknown key (`digit = 4` for `digits`), a field without exactly one of `choices` / `digits` /
`text`, a pattern that names an undefined field or leaves a defined one unused, a `text` field that
is not the last piece, codes that are not prefix-free (`A` and `AB`), an unknown process in
`processes`, a separator outside `[A-Za-z0-9_-]`, a `key` naming a text field. The caret points at
the key or value in `datum.toml`. **Fix:** as the message says (LANGUAGE.md §7.5 lists the format).

### E0206 — a name does not follow the project's convention
With a `[naming]` pattern every name must match it field by field. The caret points at the WRONG
FIELD inside the literal and the message names it, what it allows and what was written:
`` `3-XX-A-2001_Kopf` does not follow the project's naming convention: field `Gruppe` must be one
of `EX`, `ZF`, `ST`, `AZ`, `BS`, `SK`; found `XX` ``, `` … field `Teilnummer` must be 3 digits;
found `0x1` ``, `` … expected `_` after `Teilnummer` ``. **Fix:** write the field as allowed (or
extend the list in `datum.toml` when the project agrees).

### E0207 — the name registry is broken
`datum-names.toml` (or the file `[naming] registry` names) does not parse, misses `name` / `part` /
`status`, has a `status` other than `active` / `retired`, a `registered_on` / `retired_on` that is
no calendar day `YYYY-MM-DD`, or lists one name twice. **Fix:** repair it
(it is written by `datum names`; edit it by hand only to resolve a merge).

### E0208 — the name conflicts with the registry
The registry keeps every name ever given with its part's identity (its naming site
`<file>:<fn>:<binding>`). Fires when: the name's NUMBER (the convention's `key` fields, else the
whole name) belongs to another active name (`` the number `2001` belongs to `3-BS-A-2001_Kopf`
(the part named at `lib/maschine.datum:kopf_t:teil`) ``); the name or its number is retired (a
retired number is never given again); the name is registered for another site (the `.name`
assignment moved). The secondary label points at the registry entry. **Fix:** pick a new number; a
deliberate change is a registry command — `datum names rename <path> OLD NEW` (same part, new
name), `datum names rebind <path> NAME` (the assignment moved).

### E0209 — a writing command refuses an unregistered name
`build -o`, `export` (also `--target fusion`) and `assembly -o` write no file while a name is not
in the registry yet (`W0200`). Exit 1, nothing written. **Fix:** `datum names register <path>`.

### E0210 — `datum names` refused
No project file governs the path, the project file or registry is broken, the name is not
registered / already retired, the new name of a `rename` breaks the convention or its number is
taken, the registry (or the part list of `csv -o`) could not be written, `csv -o` names the name
registry, the project file `datum.toml` or the design itself (resolved: also through `..` or a
symlink — `` `datum-names.toml` is the name registry (…) — the part list is never written over it
``; nothing is written), or `backfill` got no `--registered` / `--retired`, a date that is not
`YYYY-MM-DD`, or a name the registry does not hold. Exit 2. **Fix:** as the message says (for
`csv -o`: another file name).

### W0200 — a name is not in the registry yet
The design is accepted (exit 0), but the writing commands refuse the name (`E0209`) until it is
recorded. **Fix:** `datum names register <path>` (and commit `datum-names.toml`).

### W0201 — the Verfahren code does not match the part's process
A convention choice lists the `processes` that make it (`A` Additiv: `fdm`, `sla`) and the named
part resolves to another (`made by laser_cut`), or is environment geometry (`reference`).
Message: `` `3-BS-M-2002_Platte`: Fertigungsverfahren `M` (MDF) is made by laser_cut, but this part
is made by `fdm` ``. Not checked for assemblies. **Fix:** the right code, or the right
`part.process`.

### W0202 — the Rang code does not match what is named
A convention choice names a `kind` (`assembly` for Rang 0/1/2, `part` for Rang 3) and the name is on
the other kind: a single part named `1-…`, or an `assembly(...)` named `3-…`. **Fix:** the right
code.

---

## 4. Phase: eval (`eval.rs`) — the `E03xx` band

These fire only for **type-clean** programs that fail at evaluation. Many `E03xx` conditions are
**pre-empted by typeck → `E0100`** (see §0 rule 2); those are marked. The ones that genuinely surface
are the runtime-semantic ones typeck cannot see.

### Budget / arithmetic / names

#### E0300 — evaluation budget exceeded (genuinely fires)
Fuel ran out (per-step + per-`for`-iteration + one step per list element COPIED — reading a list
binding or passing it to a function copies it; `xs[i]` / `len(xs)` read in place). Even a huge
`for` range terminates here rather than hanging, and repeatedly copying a big list stops here
rather than exhausting memory. Message: `evaluation budget exceeded: the design did not reduce within the step limit`.
```
fn main() { for i in 0..1000000000 { } emit cylinder(2.0mm, 3.0mm, datum_z()); }   // [E0300]
```
**Fix:** shrink the loop bound / nesting. A design should not need billions of iterations; if you
generated a giant range, reduce it to the count you actually need. Index a big list (`xs[i]`)
instead of copying it per element.

#### E0301 — bad numeric literal at eval
`quantity_from_literal` failed (e.g. an impossible unit conversion). Message comes from the units
layer. **Fix:** use a valid unit suffix (`mm`, `deg`, `rad`, `N`, `kN`, `MPa`, `GPa`) or a bare
number.

#### E0302 — unbound name *(typeck pre-empts → `E0100 unknown name`)*
An identifier resolves to no binding/process/fit class. You will almost always see `E0100`.
**Fix:** declare the binding, import the module, or use a real builtin.

#### E0376 — unresolved `module::name` at eval *(the module loader pre-empts → `E0381`/`E0384`–`E0386`)*
A qualified reference, call or struct literal (`m::n`, `m::Seat { … }`) reached the evaluator
without being resolved. Message:
`` unresolved module reference `m::n` `` or `` unresolved module call `m::n` (cross-module calls need
the module loader) ``. Every CLI command loads its entry through the module loader (§5), which
rewrites `m::n` to the imported item or rejects it first (`E0381` cannot load, `E0384` unknown alias,
`E0385` private, `E0386` no such item) — so you see `E0376` only when a single source STRING with an
`import` is compiled without the loader (the library `compile(src)` entry, e.g. an embedding tool).
**Fix:** compile the file or module directory (`datum check <path>`) so the `import` resolves; then
fix whatever loader error it reports.

#### E0303 — cannot negate a non-number
Unary `-` on a non-scalar. Message: `cannot negate a T`. **Fix:** only negate scalars.

#### E0304 — non-numeric binary operands *(usually typeck `E0100` first)*
`a OP b` where a side isn't a Number. **Fix:** operate on scalars.

#### E0305 — arithmetic dimension error / division by zero (genuinely fires)
`checked_add/sub/mul/div` failed: incompatible dimensions (`+`/`-`), a dimension exponent beyond
±64 (`*`/`/`), overflow to non-finite, or division by zero. Message from the units layer (e.g.
`division by zero`, `cannot add Length and Angle: incompatible dimensions`). Typeck reports the
dimension cases first (`E0100`).
```
fn main() { let x = 1.0mm / 0.0; emit cylinder(x, 3.0mm, datum_z()); }   // [E0305] division by zero
```
**Fix:** never divide by a literal/derived zero; keep dimensions compatible. Division by zero and
overflow are hard errors, never silent `inf`/`NaN`.

#### E0306 — incompatible comparison *(usually typeck `E0100` first)*
Comparing two incompatible dimensions. **Fix:** compare same-dimension values.

### Faces / structs / calls

#### E0307 — cannot take a face *(typeck pre-empts → `E0100 cannot access a field`)*
Field/face access on a value that isn't a shape/part/face/standard-part. You will see `E0100`.
**Fix:** only access fields on a `Solid`/`Part`/`StandardPart`.

#### E0308 — struct-literal field error (genuinely fires)
A struct literal has a missing field, or a field of the wrong kind (number vs fit class). Messages:
`` field `k` must be a number, found T `` / `` field `k` must be a fit class, found T `` / ``
missing field `k` ``.
**Fix:** supply every declared field with the right kind. A `fit: FitClass` field needs a fit symbol
(`H7`, `g6`), a `Length` field needs a dimensioned number.

#### E0309 — expression is not callable
Calling a non-ident/non-path expression. **Fix:** call a named function/builtin only.

#### E0310 — unknown function *(typeck pre-empts → `E0100 unknown function`)*
**Fix:** call a real builtin/contract/user-fn/module item.

### Accessors and metrics

#### E0311 — `mesh()` finds no GearMesh interface (genuinely fires)
`mesh(part)` where no `GearMesh` interface was `provide`d on that part **before** the `mesh` call.
Message: `mesh(...): no GearMesh interface is provided on this part`.
```
fn main() { let g = spur_gear(2.0mm, 17, 20deg, 8.0mm); connect(mesh(g), mesh(g)); emit g; }  // [E0311]
```
**Fix:** a gear blank does **not** auto-provide a mesh. You must `provide(g.axis, GearMesh{ … })`
first, then call `mesh(g)`. Note: `provide(mesh(g), …)` does **not** work — `mesh()` runs before the
provide and finds nothing. Provide on a **named face** like `g.axis`, then connect via `mesh`:
```
struct GearMesh { module: Length, pa: Angle, teeth: Count }
fn main() {
  let a = spur_gear(2.0mm, 17, 20deg, 8.0mm);
  let b = spur_gear(2.0mm, 31, 20deg, 8.0mm);
  provide(a.axis, GearMesh{ module: 2.0mm, pa: 20deg, teeth: 17 });
  provide(b.axis, GearMesh{ module: 2.0mm, pa: 20deg, teeth: 31 });
  connect(mesh(a), mesh(b));
  emit union(a, b);
}
```

#### E0312 — `center_distance()` has no derivable pitch diameter
`center_distance(a, b)` where neither part carries a derivable pitch diameter.
Message: `center_distance(...): the parts have no derivable pitch diameter`. (Inside an
`obligation(...)` this is deferred to post-build, so `check` may still pass.)
**Fix:** call `center_distance` only on parts that are gears (carry a `GearMesh`), or whose pitch is
derivable.

#### E0313 — a metric used outside `obligation`, malformed spring force predicate, or empty `assembly`
`clearance(...)`/`interference(...)`, the physical properties `volume(...)`/`mass(...)`/`weight(...)`
(B14: measured on the built geometry's exact kernel volume) and the FEM metrics
`safety_factor(...)`/`max_deflection(...)` are **measurement-only**: they may appear **only inside
the predicate of `obligation(...)`** (`` weight(...) is measured on the built geometry (the exact
kernel volume); it may only appear inside obligation(...) … ``). Also covers `assembly()` with no members. Messages: `assembly(...)
needs at least one part to compose` / `clearance(...) cannot be evaluated without geometry; it may
only appear inside obligation(...)` / `interference(...) …` / `safety_factor(...) is a FEM
measurement; it may only appear inside obligation(...) …`.
A spring force predicate must compare one `spring_force(site)` directly with a constant
Force threshold, for example `obligation(spring_force(bias) >= 39N, fdm);`.
```
fn main() { let g = cylinder(2.0mm, 3.0mm, datum_z()); let c = clearance(g, g); emit g; }   // [E0313]
```
**Fix:** wrap the metric in an obligation: `obligation(clearance(a, b) >= 0.2mm, fdm);`. Never bind
`clearance`/`interference` to a `let` or use them anywhere else.

### `assembly` membership and recursion

#### E0314 — bad `assembly` member / user-fn call binding (genuinely fires for the assembly case)
A `StandardPart` passed as a **direct** `assembly` member, OR user-fn call binding errors (positional
after named, too many args, given twice, no such param, missing). Messages: `argument N of `assembly`
is a standard (purchased) part; a standard part joins an assembly through a connector (e.g. `bolt(a,
b, screw)`), not as a direct member` / `a positional argument cannot follow a named argument` / `` `f`
takes N argument(s), but more were given `` / `` argument `x` is given more than once `` / `` `f` has
no parameter `x` `` / `` `f` is missing argument `x` ``.
```
fn main() { let s = cap_screw(M8, 20); let a = cylinder(2.0mm, 3.0mm, datum_z()); emit assembly(a, s); }  // [E0314]
```
**Fix:** never put a purchased part directly in `assembly(...)`. Join it with `bolt(face_a, face_b,
screw)` (or `connect`). For user-fn calls, supply each parameter once, put positional args before
named, and don't exceed the declared arity.

#### E0315 — recursion too deep
User-fn call depth exceeded the limit. Message: `recursion too deep: call depth limit exceeded`.
**Fix:** there is no real recursion in this language's intended use — remove the self-recursive call;
use a bounded `for` loop instead.

### Contract forms (`require`/`ensure`/`obligation`/`provide`/`connect`/`bolt`)

Most arity/type errors on these are **typeck-pre-empted → `E0100`** (e.g. `require()` → `E0100 …
takes 1 argument(s)`). The eval codes below are the authoritative semantics; you will usually see
`E0100` for the arity/type cases and the listed `E03xx` only for the runtime-semantic cases.

| Code | Form | Condition | Typeck pre-empts? |
|---|---|---|---|
| E0316 | `require` | 0 args, or assembly exposes no such open interface | arity → `E0100` |
| E0317 | `require` | argument is not `Bool` | usually `E0100` |
| E0318 | `ensure` | 0 args | arity → `E0100` |
| E0319 | `ensure` | argument is not `Bool` | usually `E0100` |
| E0320 | `obligation` | not exactly 2 args | arity → `E0100` |
| E0321 | `obligation` | 2nd arg is not a process | usually `E0100` |
| E0322 | `provide` | not 2 or 3 args (the optional 3rd is a locator solid) | arity → `E0100` |
| E0323 | `provide` | 1st arg is not a named face | usually `E0100` |
| E0324 | `provide` | 2nd arg is not an interface signature (struct literal) | usually `E0100` |
| E0325 | `connect` | not 2 or 3 args | arity → `E0100` |
| E0326 | `connect` | 3rd arg not a `Length`; OR an operand names a face with no provided interface | mixed |
| E0327 | `connect`/`bolt` | an operand is not a provided interface (and not a `Face`) | mixed |
| E0331 | `connect` | explicit center distance `<= 0` or non-finite — **genuinely fires** | no |
| E0332 | `provide` | the face already has an interface (provided twice), or a located repeat with the same locator / a frame coinciding with an earlier one on that face — **genuinely fires** | no |

**`E0331` example (genuinely fires):**
```
struct GearMesh { module: Length, pa: Angle, teeth: Count }
fn main() {
  let a = spur_gear(2.0mm, 17, 20deg, 8.0mm);
  let b = spur_gear(2.0mm, 31, 20deg, 8.0mm);
  provide(a.axis, GearMesh{ module: 2.0mm, pa: 20deg, teeth: 17 });
  provide(b.axis, GearMesh{ module: 2.0mm, pa: 20deg, teeth: 31 });
  connect(mesh(a), mesh(b), -1.0mm);   // [E0331] center distance must be positive
  emit union(a, b);
}
```
**Fix (E0331):** an explicit `connect` center distance must be a **positive** `Length`. Drop the 3rd
arg to use the nominal `m·(z1+z2)/2`, or supply a positive value.

**`E0332` example (genuinely fires):**
```
struct I { d: Length, fit: FitClass }
fn main() {
  let a = cylinder(2.0mm, 3.0mm, datum_z());
  provide(a.top, I{ d: 2.0mm, fit: H7 });
  provide(a.top, I{ d: 2.0mm, fit: H7 });   // [E0332] face already has an interface
  emit a;
}
```
**Fix (E0332):** a physical face carries **at most one** interface. Provide each face once; use a
different face for a second interface.

A REPEATED feature may carry several **located** interfaces on one face (`let seat = provide(face,
sig, locator)`, one locator each); E0332 then fires for naming that face (ambiguous — use the value
`provide` returned), for a repeat with the SAME locator solid, and for a repeat whose locator's frame
COINCIDES with an earlier interface's on that face (every rotation entry and origin coordinate
within 1e-9 — a second `move(cylinder(…), 10mm, 5mm, 3mm)` at the same place is a new solid but the
same seat; a connector consuming one would leave its twin exposed). **Fix:** give each repeated
interface its own place.

**General contract fixes:** `require(pred)` / `ensure(pred)` take exactly one `Bool`.
`obligation(pred, process)` takes a comparison predicate and a process ident.
`provide(face, Struct{…})` takes a named face and a struct-literal signature.
`connect(a, b[, cd])` joins two provided interfaces (3rd arg optional positive `Length`).
`bolt(a, b, fastener)` joins two interfaces through a `StandardPart`. All are **positional only**.

#### E0328 / E0329 — builtin argument is not a number / not a shape *(usually typeck `E0100` first)*
`arg_number`/`arg_shape` failed, or an `assembly` member is neither solid nor part. **Fix:** pass the
declared type for each positional argument.

#### E0330 — expression nested too deeply *(typeck pre-empts → `E0100`)*
**Fix:** break a giant nested expression into intermediate `let` bindings.

### Standard-part builders

Arity and designation-token errors here are **typeck-pre-empted → `E0100`**; only the
**build-failure `E0343`** genuinely surfaces (it depends on the modeled subset, which typeck doesn't
know).

#### E0343 — standard part build failure (genuinely fires)
The norm factory rejected the designation: an unknown/unmodeled size, an unstocked length, a nut
given a length, etc. Message comes from the standard-part layer, e.g. `cap screw size M7 is not in the
modeled ISO 4762 subset (M2..M12)`.
```
fn main() { let s = cap_screw(M7, 20); emit s; }   // [E0343] M7 not in the modeled subset
```
**Fix:** stay inside the modeled subsets:
- **`cap_screw(size, length)`** — sizes **M2–M12**, and `length` must be a **stocked** standard
  length for that size (e.g. `M8x20` valid; `M8x23` rejected). A cap screw **requires** a length.
- **`plain_washer(size)`** — same nine metric sizes as the cap screws, without a length.
- **`hex_nut(size)`** — sizes **M2–M12**, **no** length.
- **`ball_bearing(designation)`** — exactly one of `623 625 608 6000 6200 6201`.

Other standard-part codes (`E0340` `cap_screw` arity, `E0341` `hex_nut` arity, `E0342`
`ball_bearing` arity, `E0344` bad designation length, `E0345` bad designation token, `E0346`
internal, `E0347` no such dimension) are mostly typeck-pre-empted to `E0100`. Designation tokens must
be a bare identifier (`M8`) or a bare integer (`608`, `20`) — never a dimensioned number (`8.0mm`),
expression, or fraction.

#### E0350 / E0351 — bolt argument count or incompatible hardware
Use `bolt(face_a, face_b, fastener)` or `bolt(face_a, face_b, cap_screw(M8, 20), plain_washer(M8))`.
Type checking catches arity and argument type errors as `E0100`. A washer in the fastener slot,
a fourth argument of the wrong part family, or a screw/washer nominal size mismatch gives `E0351`.

#### E0352 / E0353 — `bayonet` arity / 3rd arg not an angle *(typeck pre-empts → `E0100`)*
`bayonet(a, b, angle)` takes exactly 3 args; the 3rd is the locking twist, an `Angle`. Arity
(`E0352`) and the wrong-dimension case (`E0353`) are caught earlier by typeck as `E0100` (a `Length`
in the angle slot is a static dimension error). **Fix:** `bayonet(face_a, face_b, 30deg)` — two
provided interfaces and an `Angle` twist.

#### E0354 — `bayonet` lock angle out of range `(0, 2π]` (genuinely fires)
The locking twist must lie in `(0, 2π]` radians: `0` (or a non-finite value) does not lock, and more
than a full turn (`> 2π`) over-winds. This is the runtime range guard (mirroring revolve's `E0428`);
the dimension of the argument is enforced earlier by typeck.
```
struct Bore { d: Length, fit: FitClass }
fn plate() -> Solid {
  let body = bore_hole(cylinder(24.0mm, 6.0mm, datum_z()), 8.0mm, datum_z());
  provide(body.inner, Bore { d: 8.0mm, fit: H12 });
  return body;
}
fn main() {
  let a = plate();
  let b = plate();
  bayonet(a.inner, b.inner, 0deg);   // [E0354] lock angle must be in (0, 2π]
  emit union(a, b);
}
```
**Fix (E0354):** give a locking twist strictly greater than `0` and at most a full turn (`2π`,
i.e. `360deg`), e.g. `30deg`.

> **Insertion order for a bayonet is `INDETERMINATE` by design.** A locked bayonet seats the mated
> part with a real `Rz(lock_angle)` twist, and `datum assembly`'s `+Z` insertion-**order** solver
> only models straight axial drops — it soundly degrades to `INDETERMINATE` rather than claim a
> straight `+Z` insertion exists. This is expected (not a source bug); the compound insert-then-twist
> path is produced by the robot-plan module, not the insertion-order solver.

### Located interfaces and the frame-mated connectors (`glue` / `nest` / `panel_mount`)

A **located** interface is `provide(face, Sig { .. }, locator)` — the locator solid's construction
frame (its primitive's frame carried through `move`/`rotate`) is the interface's **mate frame**. A
connector joining two located interfaces places the part so the two frames **coincide**.

#### E0356 — a locator's mate frame cannot be derived (genuinely fires)
The 3rd argument of `provide` must be a solid built from ONE primitive by `move`/`rotate` (and
frame-preserving ops — `cut`, `fuse`, `fillet`, … — on its first operand). A `union`, a
`linear_pattern`/`circular_pattern`, or an `import_assembly` on that chain has no single frame; a
`mirror` has no RIGID frame (the reflection flips handedness).
```
provide(disc.seat, Seat { d: 20.0mm }, union(disc, move(disc, 1.0mm, 0.0mm, 0.0mm)));  // [E0356]
```
**Fix:** pass the pocket cutter itself, the part itself (built standing on `Z = 0`), or a small
marker solid moved/rotated with the same helpers that built the feature, e.g.
`move(cylinder(2.0mm, 1.0mm, datum_z()), x, y, z)` — its frame is its base centre, `+Z` up.

#### E0357 — `glue` / `nest` / `panel_mount` arity *(typeck pre-empts → `E0100`)*
**Fix:** exactly two provided interfaces: the RECEIVING one first (pocket, hole, bond spot), then
the mating part's — plus, for `panel_mount` only, an optional third argument: the part's panel nut.

#### E0505 — a `panel_mount` nut that is not a nut (genuinely fires)
The optional 3rd argument of `panel_mount(hole, part, nut)` must be a nut standard part
(`hex_nut(M…)`) or a nut `Solid`. A cap screw / bearing, a number, a profile or an axis is rejected
(typeck reports a non-`StandardPart`/`Solid` type with this code too).
```
panel_mount(bin.socket_hole, socket.flange, cap_screw(M8, 20));   // [E0505] a cap screw is not a nut
```
**Fix:** pass `hex_nut(M8)` (the norm nut) or the nut solid itself, modelled standing on its local
`+Z` (e.g. `cut(extrude(regular_profile(6, 32.0mm), 5.0mm, z), bore)`).

#### E0506 — a `panel_mount` nut without a panel thickness (genuinely fires)
The nut is placed on the panel's far side, `t` below the hole's mate frame, so the joint needs the
panel thickness: the `t: Length` field of the hole interface's signature (else the part's). Fires
when neither signature has a `t` of dimension Length, or it is not finite and positive.
```
struct Hole { d: Length }
provide(plate.hole, Hole { d: 8.4mm }, marker);
panel_mount(plate.hole, stud.flange, hex_nut(M8));               // [E0506] no `t`
```
**Fix:** `struct Panel { d: Length, t: Length }` and `provide(plate.hole, Panel { d: 8.4mm, t:
2.0mm }, marker)`.

#### E0358 — located / un-located interfaces mixed (genuinely fires)
Fires when (a) `glue`/`nest`/`panel_mount` names an interface with no locator — these joints are
defined by their mating faces, so there is no `+Z` fallback; (b) any connector joins a located and an
un-located interface; (c) a gear mesh is located (it is placed by its center distance); or (d) a part
is held by both located and un-located connectors (no coherent pose or DOF frame).
```
provide(tray.pocket, Seat { d: 20.0mm });           // no locator
nest(tray.pocket, disc.seat);                        // [E0358] `pocket` has no locator
```
**Fix:** give every interface of the joint (and of the part) a locator — or none, for the legacy
`+Z` stack.

#### E0364 — a mate frame cannot be carried into its assembly member (genuinely fires, `check`)
The interface was provided on a shape inside a pattern or a `mirror` of the member, or on a
shape reached through two operands with different transforms. **Fix:** provide the interface on the member's
FINAL solid, with the locator transformed the same way (e.g. apply the part's final `rotate` to the
locator too).

#### E0365 — a redundant located connector does not line up (genuinely fires, `check`)
A part already placed by an earlier connector is joined by another located connector whose two mate
frames are NOT coincident in the solved pose — a mis-drilled hole in a bolt pattern, a pocket that
does not meet its part. Origins must agree within 1 µm and the mate axes within 1e-6 rad (for `glue`
the full orientation); the spin about the axis of a hole is not compared. The message prints the
offset and angle.
```
bolt(base.h1, lid.h1, cap_screw(M3, 10));
bolt(base.h2, lid.h2, cap_screw(M3, 10));   // [E0365] `h2` / `h2` … 0.5000mm apart
```
**Fix:** move the feature (or its locator) so the mates coincide.

#### E0368 — a connector joins a shape that is in no emitted deliverable (genuinely fires, `check`)
A connector (`screw`, `bolt`, `connect`, `attach`, …) joins a part of an emitted ASSEMBLY to a
shape that is not inside ANY emitted deliverable — fused into / cut from nothing that is emitted.
Such a connector cannot join two members, so without this error the assembly would be solved
without it: the part it was to hold stays where it was built (LOOSE, colliding with its copies,
no build pose). The usual cause is a second call of a builder function: each call makes a NEW
shape, so `th()` fused into the bolt and another `th()` passed to `screw` are two different
threads, and the screwed one is material of nothing. The caret is on the connector call; a
second label marks where the orphaned shape was built (and the `provide` of its interface, when
that is elsewhere). The message says when the shape belongs to a part that is not emitted (it
is built into one); a shape fused into / cut from nothing may be a separate copy or a whole part
left out of the `emit` — the two look alike, so the message names both and both repairs.
```
fn th() -> Solid { return printed_thread(6mm, 1mm, 5mm); }
…
let bolt = fuse(head, th());   // the thread IN the bolt
screw(hole, th());             // [E0368] a second, separate thread: fused into nothing
emit assembly(block, bolt);
```
Not reported: a connector whose two sides are both in emitted deliverables (also when they are
emitted separately), a connector wholly on geometry that is not emitted (it touches no
deliverable), and a connector to a part emitted on its own (a lone part is placed by no
connector). A joint or dovetail that joins nothing keeps its own `E0723` / `E0794`.
**Fix:** bind the feature once (`let thread = th();`), fuse / cut that binding into the part and
pass the same binding to the connector — or, if the other side is a whole part, emit it with
the assembly.

#### E0366 — a nested part is not retained, or a part can slide off its pin / guide (genuinely fires, `datum assembly`)
`nest(pocket, part)` does not hold the part against lifting OUT of its pocket or spinning in it.
`datum assembly` proves both with real geometry: the part, swept out along the nest axis, must hit a
member that is ground or anchored to ground WITHOUT the part (never the pocket's own body); and it
must be axisymmetric about the axis (a round coil) or form-locked by its pocket (a square board).
The diagnostic names the free motion in world terms, e.g. `part #1 is not retained in its nest: it
is free against lifting out along (0.000, 0.000, 1.000) — nothing blocks it from lifting out`.
A part in the way whose OWN claim is not proven (a carriage whose stop lies past its path's end)
holds nothing, but does not leave the nested part loose either: that claim is `INDETERMINATE`,
naming the part, until the other one is decided.

Likewise a `pivot` / `slide` / `rail` does not hold its parts along the axis: each part on it — the
hub / carriage, and equally a part that carries the PIN turning in a bore of the base or of a part
held to it — must be stopped in BOTH directions along the axis before it leaves its pin / guide, by
the pin's / guide's own part (a screw head, a shoulder) or by a member held independently of it.
This diagnostic names the connector, its partner and the direction, e.g. ``part #2 can slide off
its pin / guide: its `pivot` with part #1 leaves it free to slide along (0.000, 0.000, 1.000) —
nothing stops it from sliding off its pin / guide this way`` (the `LOOSE:` line reads `free to slide
off its pin / guide`).

A `rail_along` carriage must be stopped before it runs off EITHER end of its path: from the end of
its range it — with what is rigidly fixed to it — is driven on along the path (and past its end,
straight on, until its box is clear of its track's rigid body; certified like the motion sweep)
until something of that body is in the way; a stop met while its frame is still on the path holds
it, one met only past the path's end (a guide that carries on past the path to a wall further
out) is `INDETERMINATE`, none at all is this error (``part #1 can run off the
end of its path: its `rail_along` with part #0 leaves it free to travel on along …``; the `LOOSE:` line
reads `free to slide off its pin / guide`). It must also be CAPTURED in its guide across the path
(exact rays in the path frame's sections — through the frame and through the carriage's material
on the frame's +Z line — every 25 mm of the range and on to the stop) and everywhere between two
stations, where the walls that hold it are followed through the guide from one to the next. A
station without that certificate leaves the claim `INDETERMINATE` (``its capture in its guide across
the path is not shown at s = …``), and so does an opening between two stations that the carriage fits
through: the line names an `s` inside it, or the stretch (`between s = … and …`)
whose walls do not carry on. Close the opening there, or give the carriage a second pin that is still
held while the first one crosses. A closed path has no end, so it needs no stop, but nothing stops it at its range's
ends either, so its capture is shown over one whole lap of the loop. A TRACK that travels over a
carriage holding without it (fixed to the base) owes the same: it runs off its carriage where nothing
of the carriage's rigid body — the base it is fixed to included — is in its way before the
carriage's frame leaves the path (``nothing stops it from running off its carriage this way …``, the
direction the track's own). It is retained only where that carriage is: stopped and captured on one
that is not proven held itself, it is `INDETERMINATE`. **Fix:** an end wall or a stop on the track,
mounted after the two are threaded together.

A rail carriage's tenon in a groove is proven held only as far as its capture is certified in
measured sections; that length is a lower bound. A stop within it holds the carriage. A stop met
beyond it, before the carriage is clear of its guide, is `INDETERMINATE` (unproven, never a
pass), not this error. With nothing in the way at all, the carriage slides off (`E0366`).

Exit `1`. (Without OCCT the proof is `INDETERMINATE` — exit `3`, never a pass.)
**Fix:** a nest — close something constrained over it (a bolted cover), key a non-round part, or
bond it with `glue(...)`. A pin / guide — stop it on the named side: a head, shoulder or collar on
the pin / guide, or a member held independently of it (a cap fixed to the frame).

#### W0369 — a bolt is covered by a part that goes in later (warning; `datum assembly`)
`datum assembly` puts every bolt (with its washer) and every panel nut into the mounting order: it
goes in as soon as the parts it holds together are in, and later only where it would be in the way
of another part. Tool access counts at that moment. So a bolt under a cover is fine as long as it
goes in before the cover: the design is accepted, exit `0`, and this warning names the bolts and the
part that covers them in the finished machine. To loosen those bolts later, that part has to come
off first. The warning says so, too, when the bolts go in on the bench, before their parts are moved
to their final place, or under a `reference(…)` the machine is set up in.
```
warning[W0369]: the 2 bolts `M4x12` are covered by `cover` (part #2), which goes in later: you can
put them in, but to loosen them you have to take `cover` (part #2) off first
```
**Fix:** nothing, when that is meant. To reach the bolts at any time, give the cover holes over
their heads (at least as wide as the head + 2 mm for the tool), or move them out from under it.

A bolt that can never go in is no warning: it is `OBSTRUCTED`, the order is `NO-ORDER`, and the
command exits `1`. The report names the part in the way of the bolt or of its tool. That can be one
of the two parts it holds: a roof over its head, a hole that is missing or too short for the shank,
or one in the part under the head that is narrower than the bolt (only the part it is screwed into
may have a core hole).

So is a bolt that is too short: one that ends before the part it is screwed into begins, from where its
head really comes to rest (on a wall beside its seat, say, or on a washer). No tool and no order helps
there. The report names both lengths:
```
`ISO 4762 M3x12` does not reach its thread: it is 12 mm long, and its head comes to rest on `lid`
(part #1) 16 mm from where `base` (part #0) begins
```
**Fix:** a longer bolt, a deeper seat for its head, or a wider one when the head sits on its rim. A bolt
that ends in a wide stretch of its hole, before the stretch of its own width, or in a hole wider than its
head with no thread farther in, is INDETERMINATE (exit `3`): an insert or a nut may hold it there or
nothing. (Only what is all round the bolt at one height is a hole: a lip on one side at its mouth is not
where the thread begins, nor are two thin ribs that face each other.) So is a bolt without a locator when
one of the places it may stand in would do and another not: a round or square hole, a window, any place
along a slot that is over a thread, or, where there is none, over any opening of the other part. (What is
under the corner of a window, where the head falls through right beside it, is none.) Nor is it ordered,
or told to be too short, where it is so at every place that was found, but not shown to be so at all
others there may be: right beside a wall it can be too close to call, very many walls end the proof at
its limit, and of a face that is hard to bound nobody knows how far its triangles are from it. And where
not all places could be looked at, the report says why in brackets: two STLs, an STL on top and the other
part open somewhere under it with no thread, a hole of few facets in an STL, or, for a bolt that is too
short at those that were, more than 64 places that differ, some where it seemed to be long enough and of
which only one was measured, or so many walls that the search for openings ended at its limit. Give both
its interfaces a locator. Bolt and washer are tried as one piece. Where only the one after the other gets
in (the washer from the side under a roof, then the bolt through a hole in that) the report says so, and
the result is INDETERMINATE. One that stands beside the part it is screwed into is `OBSTRUCTED`: move the
interface to where the hole is. So is one that points away from that part: name the part with the thread
first in `bolt`, and let the `+Z` of both markers point to the head.

A bolt that holds a part to a `reference(…)` (the field, a bought servo) goes in where
that part stands in the end: the reference is not mounted, so the bolt never goes in on the bench,
nor while the part is moved aside, and its way and its tool have to pass the reference too. (One that
nothing else holds is taken to be on the part and to come in with it.) With no
room there it is `OBSTRUCTED`, however well one could reach it before.
**Fix:** open the way (the bolt's length, or room beside the head to bring it in sideways, and a
straight way for the tool), widen the hole, or use a shorter bolt.

#### E0367 — `robot-plan` on located connectors (genuinely fires)
The robot planner's motions are straight `−Z` inserts (+ a bayonet twist); a located connector seats
its part along its own mate axis, which the planner does not model yet. **Fix:** use
`datum assembly` for the insertion order and the assembled STEP.

### Overrides / processes / emit / assignment (optimizer + main-body rules)

| Code | Condition | Message / fix |
|---|---|---|
| E0360 | optimizer/CLI override names no argument of `main`'s emitted calls | match an override name to a real argument |
| E0362 | override dimension incompatible with the argument it replaces | give a same-dimension override value |
| E0363 | override value is non-finite | give a finite value |
| E0370 | `process <id>;` where `id` is not a built-in process *(typeck → `E0100`)* | use `fdm`/`sla`/`cnc_mill`/`turning`/`casting`/`laser_cut` |
| E0371 | `emit <e>;` where `e` is not a Solid/Part/StandardPart *(typeck → `E0100`)* | emit only a deliverable |
| E0372 | assignment target is not `part.process` / `part.material` / `part.print_up` *(typeck → `E0100`)* | the only assignable places are `part.process`, `part.material` and `part.print_up` |
| E0373 | `part.process = …` / `part.material = …` LHS base isn't a bare name | name the part on the left |
| E0374 | RHS of `part.process = …` isn't a process (`fdm`) or process settings (`fdm { … }`) | assign a built-in process ident, optionally with settings |
| E0375 | `.process` / `.material` assigned on a non-part, or `.name` assigned on a value that cannot be named | assign manufacturing fields on made parts, and `.name` on parts, assemblies, printed coils or lists of those |
| E0377 | reading `.process` of a non-shape/part | only parts have `.process` |
| E0378 | a named arg passed to a positional callee *(typeck → `E0100`)* | builtins/contracts are positional only |

#### E0390 — entry declares no `fn main` (genuinely fires)
The entry module has no `fn main`. Message: `entry module declares no `fn main`: a `.datum` entry …
must declare `fn main` and `emit` at least one deliverable`.
```
fn helper() -> Solid { return cylinder(2.0mm, 3.0mm, datum_z()); }   // [E0390] no fn main
```
**Fix:** add `fn main() { … emit …; }`.

#### E0391 — `fn main` emits nothing (genuinely fires)
`fn main` runs but never `emit`s. Message: `` `fn main` emits no deliverable: add at least one `emit
<expr>;` ``.
```
fn main() { process fdm; }   // [E0391]
```
**Fix:** add at least one `emit <deliverable>;` to `fn main`.

#### E0392 / E0393 / E0394 — defensive `if`/`for`/range checks at eval
Mirror the typeck `E0110`/`E0112`/`E0111` checks; you'll normally see the typeck code first. `E0394`:
a range bound exceeding 2^53, negative, or non-whole. **Fix:** keep ranges as small non-negative
whole `Count`s.

### Collections at eval

#### E0395 — bad `..` spread at eval *(usually typeck `E0119` first)*
Spread of a non-list, or a stray spread. **Fix:** spread only a list into a variadic builtin.

#### E0396 — non-`Count` list index at eval *(usually typeck `E0116` first)*
**Fix:** index with a non-negative whole `Count`.

#### E0397 — index/`len`/`concat` on a non-list at eval *(usually typeck `E0118` first)*
**Fix:** index/`len`/`concat` only lists.

#### E0398 — list index out of bounds (genuinely fires — runtime-only)
`list[i]` with `i >= len`. Typeck cannot know the index value, so this is a genuine runtime error.
Message: `index N out of bounds (length L)`.
```
fn main() { let xs = [cylinder(2.0mm, 3.0mm, datum_z())]; emit xs[5]; }   // [E0398] index 5 out of bounds (length 1)
```
**Fix:** index within `0..len(xs)`. Guard the index, or iterate with `for x in xs` instead of manual
indexing.

#### E0399 — tuple destructuring/arity at eval *(usually typeck `E0113`/`E0114` first)*
**Fix:** destructure tuples with the matching arity.

#### E0497 — list comprehension too long (genuinely fires — runtime-only)
A list comprehension `[elem for i in lo..hi]` / `[elem for x in xs]` would produce more than
**100000** elements. Checked BEFORE any element is built (a `0..10^12` range never allocates);
like a `for` loop every element also spends fuel, so nested comprehensions that outrun the
budget are `E0300`. The iterable follows the `for` rules: a range bound that is not a whole
`Count` is `E0111` (typeck) / `E0394` (eval); a non-list, non-range iterable is `E0112` /
`E0393`; a `()` element is `E0114`. Message: `` a list comprehension may produce at most 100000
elements, but this one would produce … ``. The same cap applies to `concat(xs, ys, …)` (checked
before anything is copied; every element spends fuel): `` a list may hold at most 100000 elements,
but this `concat` would produce … ``.
```
let xs = [i * 1.0mm for i in 0..1000000];   // [E0497]
```
**Fix:** sample more coarsely (a point path takes at most 10000 points anyway), or build the
list in parts.

---

## 4b. Process settings and materials — the `E07xx` band (W2)

`process fdm { … };` (the design's settings block, first statement of `fn main`),
`part.process = fdm { … };` (per-part settings), `part.material = petg;`, and the reads
`fdm.<setting>` / `petg.<property>` / `part.material`. Typeck reports the static cases;
evaluation reports value ranges and the part-level checks. Settings, their defaults and
the material table: [`docs/MATERIALS.md`](MATERIALS.md).

#### E0700 — unknown process setting
A settings block names a field the process does not have, or gives settings to a process
that has none (settings are available on `fdm` and `laser_cut`). Also a read of an unknown setting
(`fdm.infil`). Messages: `` `infil` is not a setting of `fdm` (expected one of
running_clearance, print_in_place_clearance, xy_tolerance, z_tolerance, line_width,
layer_height, perimeters, top_layers, bottom_layers, infill, infill_stiffness_exponent) `` /
`` process `cnc_mill` takes no settings, found `infill` ``.
```
fn main() { process fdm { infil: 0.2 }; emit box(1mm, 1mm, 1mm); }   // [E0700]
```
**Fix:** spell the setting as listed; write settings on `fdm` or `laser_cut`.

#### E0701 — process setting has the wrong type
Clearances, tolerances, `line_width` and `layer_height` are `Length`s; `perimeters`,
`top_layers`, `bottom_layers` are whole `Count`s; `infill` and
`infill_stiffness_exponent` are unit-less numbers. Message: `` setting `perimeters` of
`fdm` expects a whole `Count` (e.g. `3`), found `Length` ``.
```
fn main() { process fdm { running_clearance: 0.3 }; emit box(1mm, 1mm, 1mm); }   // [E0701] needs 0.3mm
```
**Fix:** give the value its unit (`0.3mm`) or drop it (`perimeters: 3`, `infill: 0.2`).

#### E0702 — process setting out of range (eval)
`infill` must be in `(0, 1]` (a fraction, `1` = solid — not a percentage); `perimeters` a
whole number `>= 1`; `top_layers` / `bottom_layers` whole `>= 0`; clearances and
tolerances in `[0mm, 5mm]`; `line_width` / `layer_height` in `(0mm, 5mm]`;
`infill_stiffness_exponent` in `[1, 4]`. Message: `` setting `infill` of `fdm` must be in
(0, 1] (1 = solid), got 2 ``. The cross-field rule `layer_height <= line_width` is checked
where it is FINAL: on the declared `process fdm { … };` block (over the defaults) and on a
literal that writes both fields itself — `` `layer_height` (0.5mm) must not exceed `line_width`
(0.45mm) … `` at the field — and otherwise on each part's RESOLVED settings (defaults ← the
declared block ← its assemblies' ← its own), reported after `main` at the part: `` this part's
resolved FDM settings (the declared block, its assemblies' and its own) are unprintable: … ``.
(A part literal writing one of the two fields is not judged alone: an enclosing assembly may
supply the other.)
```
fn main() { process fdm { infill: 20 }; emit box(1mm, 1mm, 1mm); }   // [E0702] 20 % is 0.2
fn main() { process fdm { layer_height: 0.5mm }; emit box(1mm, 1mm, 1mm); }   // [E0702] > line_width
```
**Fix:** write the value in range (`infill: 0.2`, `perimeters: 3`, `running_clearance: 0.3mm`).

#### E0703 — process setting given twice
One block names the same setting twice. Message: `` setting `perimeters` is given more
than once ``. **Fix:** keep one.

#### E0704 — misplaced `process` settings block
A `process … { … };` statement with settings must be the FIRST statement of `fn main`,
and `fn main` may then contain no other `process` statement — every part built and every
`fdm.<setting>` read during evaluation must see the declared settings. Messages: `` a
`process` statement with a settings block must be the first statement of `fn main` … `` /
`` `fn main` declares a `process` settings block, so it may contain no other `process`
statement … ``.
```
fn main() { let p = box(1mm, 1mm, 1mm); process fdm { infill: 0.3 }; emit p; }   // [E0704]
```
**Fix:** move the `process` statement to the top of `fn main` (its values may not depend
on `main`'s locals — write them as literals or compute them in a helper `fn`).

#### E0705 — not a material
`part.material = …` names something that is not a tabulated material. Messages: ``
unknown material `nylon` (expected one of abs, pla, petg, aluminium_6061, mild_steel) `` /
`` `part.material` must be a material (…), found `Target` ``.
```
fn main() { process fdm; let p = box(1mm, 1mm, 1mm); p.material = nylon; emit p; }   // [E0705]
```
**Fix:** use one of `pla`, `petg`, `abs`, `aluminium_6061`, `mild_steel`.

#### E0706 — unknown or untabulated material property
`petg.<name>` names no material property (typeck), or a property the material does not
tabulate — no permissible snap strain is published for the metals (eval). Messages: ``
a material has no property `E` (expected one of density, youngs_modulus, …) `` / ``
material `mild_steel` tabulates no `snap_strain_single` … ``. **Fix:** use a property
from [`docs/MATERIALS.md`](MATERIALS.md); snap strains exist for `pla`, `petg`, `abs` only.

#### E0707 — one part, two processes / settings / materials / print orientations (eval)
A part's process, settings, material and print orientation (`print_up`, W7) belong to its
GEOMETRY. Two names bound to the same geometry disagree (for a print orientation: `` this part
is printed up (1, 0, 0) here, but the same part (bound to `a`) was assigned up (0, 0, -1) … ``;
through two assemblies the description names `printed up (…)`):
- one name is emitted or assembled while the other was assigned a different process (a name
  that assigned nothing is made by the build default — which agrees with an assignment of
  that same process). Message: `` this part's process is the build default `fdm` here, but
  the same part (another name bound to the same geometry) was assigned `cnc_mill` … ``;
- two BINDINGS WRITE different values: another process or other settings
  (`` this part's process is `fdm { infill: 0.1 }` here, but the same part (bound to `a`) was
  assigned `fdm { infill: 1.0 }` … ``), or another material
  (`` this part's material is `pla` here, but the same part (bound to `a`) was assigned
  `petg` … ``). A binding is one `let`, parameter or loop variable INSTANCE, not a name: two
  calls of one function (or two loop iterations) are two bindings even when they use the same
  name (`` … (through another binding also named `p`) … ``). Every binding that writes a field
  must write the same value — once a second binding wrote it, any differing write is the
  error, whichever binding makes it. Re-assigning through the SAME binding is a plain update
  only while no other binding has written that field.
```
fn main() { process fdm; let a = box(1mm, 1mm, 1mm); let b = a; b.process = cnc_mill; emit a; }   // [E0707]
fn main() { let a = box(1mm, 1mm, 1mm); let b = a; a.material = petg; b.material = pla; emit a; }   // [E0707]
fn main() { let a = box(1mm, 1mm, 1mm); let b = a; a.material = petg; b.material = petg;
            b.material = pla; emit a; }                                    // [E0707] `a` said petg
```
**Fix:** build a separate part (call the builder again) for each process.

Two emits of the same geometry must also agree on its resolved process, settings, material
and print orientation. When they differ, the diagnostic labels the earlier emit. Build
a separate instance if both manufacturing specifications are intended.

The same code fires when ONE part is reached through two `assembly(...)`s (directly, or
through a shared sub-assembly) that make it differently — another process, other settings,
or another material — so it would otherwise silently follow whichever assembly came first.
What counts is what the PART resolves to: a sub-assembly placed in two differently-assigned
assemblies is fine when its parts' own assignments win in both. Message: `` this assembly
makes a member part [fdm, aluminium_6061], but another assembly containing the same part makes
it [cnc_mill, aluminium_6061] … `` — at the assembly whose own assignment differs (else the
outermost assembly that way came down from), with the other one labelled; one clash shared by
the parts of a sub-assembly is reported once. A `union(...)` passes on what it assigns or
inherits (its members are the parts, as in `datum export`); a bare preview union that assigns
nothing and sits in no assembly passes nothing — so a union that gives one of an assembly's
parts another material is this clash too.
```
fn main() { let b = box(2mm, 2mm, 2mm); b.material = aluminium_6061;
            let s1 = assembly(b); s1.process = cnc_mill;
            let s2 = assembly(b); s2.process = fdm;            // [E0707]
            emit s1; emit s2; }
```
**Fix:** assign the process/material on the part itself (it then wins in every assembly), make
both assemblies agree, or build a separate part for each assembly.

#### E0708 — an FDM part with a non-filament material (eval)
A part whose effective process is `fdm` (its own, an enclosing assembly's, or the build
default) has a material that is not an FDM filament (`aluminium_6061`, `mild_steel`).
Message: `` material `aluminium_6061` cannot be printed by `fdm` … ``.
```
fn main() { process fdm; let p = box(1mm, 1mm, 1mm); p.material = aluminium_6061; emit p; }   // [E0708]
```
**Fix:** use `pla`/`petg`/`abs`, or give the part a process that makes metal
(`p.process = cnc_mill;`).

#### E0709 — reading the material of a part that has none (eval)
`part.material` was read before any `part.material = …;` assignment on that part.
Message: `` this part has no material: assign one first (`part.material = petg;`) ``.
Also (B14, after `main`): a `mass(...)` / `weight(...)` obligation measures a part — or an
assembly member — that resolves to no material: `` part `link` has no material, and a mass is
never computed from an assumed one: give it (or the name it is emitted / assembled as) a
material: `part.material = pla;` ``. (`volume(...)` needs none.)
**Fix:** assign the material first, or read the material ident directly (`petg.…`).

#### E0710 — not a print orientation (typeck / eval)
`part.print_up = …;` (W7) takes a DIRECTION: three unit-less numbers `(x, y, z)` in the part's
own frame — the way that points up when the part is printed. A value of another type
(`(0mm, 0mm, 1mm)`, a single number) is rejected by typeck: `` `part.print_up` must be a
direction `(x, y, z)` of three unit-less numbers (e.g. `(0, 0, -1)`), found `(Length, Length,
Length)` ``; a zero or non-finite direction at eval: `` `part.print_up` must be a non-zero,
finite direction … ``.
```
b.print_up = (0, 0, 0);          // [E0710] no direction
b.print_up = (0mm, 0mm, -1mm);   // [E0710] lengths, not a direction
```
**Fix:** `b.print_up = (0, 0, -1);` to print it upside down, `(1, 0, 0)` standing on its `x = 0`
end; omit it to print as modelled (`+Z` up).

### Printer calibration (LANGUAGE.md §11.4)

#### E0711 — the printer calibration file is broken
The printer calibration `datum-printer.toml` (the measured thread fit of each printer: per size,
piece and print orientation the clearance against datum's tested thread) is TOML read with byte
spans; every error has a caret into the file. Messages: `` the printer calibration is not valid
TOML: … `` / `` printer calibration: unknown key `thread` in the printer calibration (known:
printer) — every measured size belongs to a printer: `[[printer.<id>.thread]]` under
`[printer.<id>]` `` / `` printer calibration: `neuer drucker` is not a printer id … `` /
`` printer calibration: unknown key `flat` in `hole` (known: standing, lying) `` /
`` printer calibration: a thread entry needs `size` (e.g. `size = "M6 x 1"`) `` /
`` printer calibration: `M6 x 1mm` is not a thread size … `` / `` … the M6 x 1 screw clearance
"0.05mm" cannot be built: `printed_thread`: a printed M6 x 1 screw (clearance 0.05 mm) in its
printed hole does not engage … `` / `` … the size M6 x 1 is listed twice for printer `neu` `` /
`` … the M6 x 1 entry measures nothing: give `screw` and / or `hole` `` / `` … `measured_on` must
be a date `YYYY-MM-DD` … `` / `` [printer.neu] basis must be "pretuned" (…) or "iso" (…), found
"metric" `` / `` cannot read the printer calibration `…` ``. A printer's `basis` (missing:
`pretuned`) says what its clearances change — datum's tested thread or the ISO 68-1 basic thread
(LANGUAGE.md §11.4) — and its values are judged on that basis. A printer id is a datum
identifier (`neu`, `prusa_mk4`); a clearance is a STRING with its unit (`"-0.1mm"`), and every
value must be one the thread builders accept (at most a quarter pitch, a printed screw from M6, a
hole from M5, and engaging the tested partner — the `E0499` rules), so a calibration never makes
every thread call of a design fail. A broken file rejects every design below it (as a broken
`datum.toml` does).
```toml
[printer.neu]
[[printer.neu.thread]]
size = "M6 x 1"
screw = { standing = "0.05mm" }   # [E0711] a printed M6 screw looser than +0.008 mm does not engage
```
**Fix:** write the entry as the file's header describes (`[printer.neu]`, then per size
`[[printer.neu.thread]]` with `size = "M6 x 1"`, `screw = { standing = "-0.1mm" }`, `hole = {
standing = "-0.1mm", lying = "-0.1mm" }`), or let `datum calibrate record` write it; for a value the
builders refuse, re-run the coupon: the best pair on a datum coupon is always buildable.

#### E0712 — a calibrated printed thread has no single clearance (eval)
With a printer calibration, a `printed_thread` / `printed_thread_hole` call WITHOUT a clearance
argument takes the calibrated clearance of the printer that prints its part and of the orientation it
PRINTS in — its axis in the part against the part's `print_up`: standing within 45°, else lying. It
is judged after `main`, in every deliverable part that holds the thread. Three cases have no answer:
(1) ONE thread solid (one call's value) ends up standing in one part and lying in another, and the
printer gives the two orientations different clearances — `` this printed M8 x 1.25 hole prints
standing in one part and lying in another, and the calibration of printer `neu` … gives the two
orientations different clearances: it is one solid, so build it once per part (call
`printed_thread_hole` for each), or give its clearance as the 4th argument `` (labels: each part);
(2) it is in parts printed by two printers whose values differ — `` this printed M8 x 1.25 hole is
printed by printer `neu` and printer `alt` in different parts, whose calibrations give it different
clearances … `` (labels: each part, its printer and value); (3) built for the printer and orientation
it was found with, the design changed so that the thread is printed with yet another one — `` the
printer or print orientation of this printed thread did not settle … ``.
```
let h = printed_thread_hole(8mm, 1.25mm, 18mm);
let up = cut(box(16mm, 16mm, 16mm), move(h, 8mm, 8mm, -1mm));
let flat = move(cut(box(16mm, 16mm, 16mm), move(h, 8mm, 8mm, -1mm)), 20mm, 0mm, 0mm);
flat.print_up = (1, 0, 0);              // [E0712] when M8 holes differ standing / lying
```
**Fix:** call the builder once per part (each call is its own thread, built for its own
orientation and printer), or write the clearance as the 4th argument.

#### E0713 — a printer that the printer calibration does not hold (eval / project)
A printer is named by its id: in source (`fdm { printer: neu }`, LANGUAGE.md §11.2), or as the
project's default (`[printer] default = "neu"` in `datum.toml`). The name must be a printer of the
nearest `datum-printer.toml` walking up from the design (to the repository root). Messages:
`` `printer: prusa`: `datum-printer.toml` has no printer `prusa` (it has `alt`, `neu`) `` (caret
on the id) / `` `printer: neu` names a printer, but no printer calibration (`datum-printer.toml`)
governs this design … `` / `` `[printer] default`: `datum-printer.toml` has no printer `alt` (it has
`neu`) — name one of them `` (caret into datum.toml) / `` `datum.toml` names the default printer
`neu`, but no printer calibration `datum-printer.toml` was found … ``. (`--printer <id>` naming no
printer is a usage error, exit `2`. A viewer that was started with one shows it as this error at a design
that does not have the printer, or no longer.)
```
let b = cut(box(16mm, 16mm, 16mm), move(printed_thread_hole(8mm, 1.25mm, 18mm), 8mm, 8mm, -1mm));
b.process = fdm { printer: prusa };   // [E0713] when datum-printer.toml has only `neu`, `alt`
```
**Fix:** name one of the file's printers, record the printer first (`datum calibrate record
--printer prusa …`), or put `datum-printer.toml` next to the design or above it.

#### E0714 — which printer prints this part is not said (eval)
`datum-printer.toml` holds several printers and none is the DEFAULT (no `--printer`, no `[printer]
default` in datum.toml), and a printed thread WITHOUT a clearance argument is in a part whose
source names no printer either (its own `fdm { printer: … }`, an enclosing assembly's, the design's
`process fdm { printer: … };`). Message: `` which printer prints this printed M8 x 1.25 hole? Its
part names none, and `datum-printer.toml` holds several (`alt`, `neu`) with no default: … `` (label:
the part). **Fix:** name the printer in the part or the design, pass `--printer <id>`, or set
`[printer] default = "<id>"` in datum.toml.

#### W0711 — a printed thread size is not in the printer calibration (warning)
A printed thread call without a clearance argument whose size (diameter AND pitch) or piece (screw /
hole) the printer that prints its part never measured is datum's tested thread (clearance 0, as
without a calibration) — nothing is interpolated between sizes. Once per printer, size and piece:
`` this printed M10 x 1.5 hole is not in the calibration of printer `neu` (`datum-printer.toml`)
(its holes: M6 x 1, M8 x 1.25): it is datum's tested
thread — measure the size on a coupon (`datum calibrate coupon --size M10x1.5`) to print it with this
printer's fit ``. Exit code unaffected. **Fix:** print a coupon of that size and record it, or give
the clearance as the 4th argument.

#### W0712 — a calibrated printed thread prints in an orientation that was not measured (warning)
The calibration measured this piece of this size in ONE orientation only (screws are usually
measured standing only), and the thread prints in the other one: it takes the measured value. Once
per call, orientation and printer, labelled with the part: `` this printed M6 x 1 screw prints
lying, but the calibration of printer `neu` … measured M6 x 1 screws standing only: it takes that
clearance (-0.1 mm) —
measure lying screws on a coupon to be sure ``. Exit code unaffected. **Fix:** print that piece in
the measured orientation, or measure the other one and record it.

#### W0713 — the print orientation of a calibrated printed thread cannot be traced (warning)
The calibration gives this piece different clearances standing and lying, but the thread's placement
in its part cannot be followed (a `rotate` about a zero axis, a `mirror` with a zero normal, or a
construction so large that the orientation walk's budget of 1 000 000 steps ran out): it keeps the
clearance it was built with (standing). `` cannot tell how this printed M8 x 1.25 hole lies on the
bed (its placement in the part cannot be traced): it takes the standing clearance (-0.05 mm) of …, the
lying one is +0.05 mm — give the clearance as the 4th argument to choose ``. Exit code unaffected.
**Fix:** give the clearance as the 4th argument.

## 4c. Retained joints — the `E072x`/`E073x` band (W5)

`ball_joint(d, tilt, twist, style [, material [, hold]])` /
`hinge_joint(d, width, lo, hi, style [, material [, hold]])` build BOTH mating features of a
joint, sized from the print process; `joint(receiver_feature, mover_feature)` joins the two
parts they are fused into. See LANGUAGE.md §9.3. The builder and connector codes fire at
eval (`datum check`).

#### E0720 — a joint builder argument is wrong (eval / typeck)
An argument of `ball_joint` / `hinge_joint` has the wrong type, arity or range: a
non-positive diameter or hinge width, a tilt outside `[0°, 90°)`, a twist outside
`[0°, 360°]`, a hinge range with `lo >= hi` or wider than 360°, a non-positive hold force, a
sizing material that is not an FDM filament, or a material / hold given to a `keyed` joint
(keyed joints are sized by geometry alone). Message names the value, e.g.
`` the ball tilt must be in [0°, 90°), found 95° ``.
```
fn main() { process fdm; let j = ball_joint(10mm, 95deg, 30deg, snap); emit j.socket; }   // [E0720]
```
**Fix:** pass the documented argument kinds in order; drop `material`/`hold` for `keyed`.

#### E0721 — unknown joint style (typeck / eval)
The style slot is a bare word: `keyed`, `snap` (assembled once) or `snap_repeated`
(assembled repeatedly). Message: `` the joint style must be one of keyed, snap,
snap_repeated (a bare word), found `clip` ``.
**Fix:** write one of the three style words (not a string, not a variable).
`snap_locked` is a fourth (W5c/W5d): for `ball_joint` and `peg_joint`, and the ONLY style of a
`peg_joint` / `tongue_joint` — any other style there is `E0721` too (`a tongue snap is LOCKED
by its own geometry: its style is snap_locked`), as is `snap_locked` on a hinge.

#### E0722 — no printable joint geometry for this request (eval)
The joint cannot be sized for the process: the retaining opening would be thinner than two
extrusion lines (the ball / pin is too small for the tolerance + margin), a keyed pin keeps
too little across its flats, or a ball's tilt leaves no neck of at least
`max(0.3 × d, 2 × shell depth)`, or no snap finger (up to 6 × d + 10 mm long, 6 shells thick)
keeps the sizing margins — strain ≤ 0.8 × permissible, pull-out ≥ 1.25 × `hold`, insertion
≤ 0.8 × `max_insert` (with no named material: holding with the softest filament, pressing in
with the stiffest). The message names the limiting value and the largest tilt / smallest size
that works, e.g. `` a tilt of 70° leaves a Ø10mm ball only a Ø1.2mm neck (needs at least Ø3mm):
reduce the tilt to at most 41.3° or use a larger ball ``.
**Fix:** as the message says — a smaller tilt, a larger ball / pin, a finer process; for snap
sizing a lower `hold`, a higher `max_insert`, or name the fingers' material (`…, snap, pla)`).

#### E0723 — `joint(...)` operands are not one joint's placed features (eval)
`joint(receiver, mover)` takes the two features of ONE `ball_joint` / `hinge_joint`
(`j.socket` + `j.ball`, or `j.barrel` + `j.pin`), each placed with `move` / `rotate` only.
Fires for a wrong arity, a non-solid operand, a solid that is not a joint feature (e.g. the
part the feature was fused into), features of two different builders, two features of the
same side, a feature that is already joined, a placement whose frame cannot be derived, or
(at `check`) features that are not fused into two different members of ONE emitted
deliverable. With several `emit`s each joint is proven in the deliverable that holds both its
parts; features fused into two parts that are emitted SEPARATELY (`emit plate; emit k;`) join
nothing — emit them together (`emit assembly(plate, k);`).
```
let j = ball_joint(10mm, 20deg, 30deg, keyed);
let cup = fuse(base, move(j.socket, 0mm, 0mm, 8mm));
joint(cup, move(j.ball, 0mm, 0mm, 8mm));   // [E0723] pass the placed FEATURE, not `cup`
```
**Fix:** bind each placed feature (`let sock = move(j.socket, …);`), fuse it into its part,
and pass the bound features: `joint(sock, ball);`.

#### E0724 — a joint has no such field (typeck / eval)
A ball joint has `ball` and `socket`; a hinge has `pin` and `barrel`; all have the
attachment dimensions `mover_top`, `receiver_bottom` and `receiver_width` (`Length`s). A
locked joint adds `lock`, a peg has `peg` / `socket` / `lock`, and a tongue snap (W5d) has
`tongue`, `seat`, `slot` and `receiver_length` (no `lock`: it has no lock part).
**Fix:** use one of the listed fields.

### The joint proofs (`check` — analytic; `build`/`export`/`assembly`/`verify` — kernel)

Every `joint(...)` is PROVEN with every size at its worst within each part's resolved
`xy_tolerance` / `z_tolerance` (the larger, ± on a size): ASSEMBLEABLE, RETAINED (the
retaining width beats the opening by 2 × `line_width` over the whole operating set —
Lipschitz-certified sampling, so no thin dip hides between samples) and FREE. The analytic
proofs run in `datum check`; each message names the part, the margin (actual vs required)
and a fix.

#### E0725 — a jointed part has no FDM process (check)
A joint's fits come from the FDM settings; one of the two parts resolves no `fdm` process.
**Fix:** `process fdm;` (optionally with settings) as the first statement of `fn main`, or
`part.process = fdm;`.

#### E0726 — a snap joint's finger part has no material (check)
The snap fingers are on the RECEIVING part (socket / clip); their recoverable strain and
forces depend on its material, and datum never assumes one.
**Fix:** `part.material = petg;` (or `pla` / `abs`) on that part.

#### E0727 — a keyed joint cannot be assembled (check)
At the assembly pose (a ball twisted 90° about its neck, a pin turned 90° from its range's
middle) the flats / ball / neck do not pass the slot at worst-case tolerances — the parts
are printed less accurately than the joint was sized for.
**Fix:** lower the parts' tolerances, or size the joint with the same settings.

#### E0728 — snap fingers over-strained (check)
While the ball / pin passes, the fingers (ring segments) / jaws (rectangles) bend more than
the material's permissible RECOVERABLE snap strain (single or repeated assembly; scaled by
the Z knockdown when the finger axis crosses layers — the receiver part's `+Z` is its build
direction). Message: `` the 12 ring-segment fingers of `cup` bend 0.9% … more than the
0.652% permissible recoverable strain of petg (across layers, assembled once) ``.
**Fix:** print that part with the joint axis in the layer plane, size the joint for the
material (`ball_joint(…, snap, petg)`), a larger joint, `snap` instead of `snap_repeated`,
or `keyed`.

#### E0729 — snap joint too stiff to press together by hand (check)
The worst-case insertion force (fingers' tip force × friction / lead-in factor) exceeds the
joint's `max_insert` (default 50 N). The builder sizes to at most 0.8 × `max_insert`, so this
fires when a part is printed stiffer or less accurately than the joint was sized for.
**Fix:** a softer material, a larger joint (longer fingers), or `keyed`.

#### E0730 — a joint is not retained (check)
Somewhere in the operating set the retaining width does not beat the opening by the margin
(keyed: the flatted ball / pin turns its narrow side across the slot; snap: the printed
feature is too small for its opening). The message names the pose and the numbers, e.g.
`` at tilt 0° toward 0°, twist 51.5° the ball's width across the slot is 9.1mm, only
0.2mm over the 8.9mm opening — needs ≥ 0.9mm ``.
**Fix:** as the message says — a smaller range, tighter tolerances, or `snap`.

#### E0731 — a keyed joint's escape pose is inside its operating range (check)
A keyed joint passes its slot at one pose (twist 90°, or a pin turned 90°); an operating
range that reaches it (a ball twist of ±90° or more, e.g. `360deg`; a hinge range of 180° or
more) lets the joint fall apart in normal use.
**Fix:** use `snap` (or a retaining part) for a joint that must turn that far, or limit the
range.

#### E0732 — snap joint holds too weakly (check)
The proven lower bound of the pull-out force (secant stiffness, frictionless edge contact)
is below the required hold force (the builder's last argument; default 10 N).
**Fix:** a larger joint, a stiffer material, or a lower required hold.

#### E0733 — a joint is not free (check)
At worst-case tolerances the ball / pin binds in its cavity, the hinge cheeks bind on the
barrel, the seated feature touches its hooks, or the neck hits the opening within the tilt
range. **Fix:** raise `running_clearance`, lower the parts' tolerances, or reduce the tilt.

#### E0734 — the parts collide inside the joint's operating range (kernel)
`build -o` / `export` / `assembly` / `verify`: with the real geometry, the moving part's
body (or its joint feature) overlaps the other part at some pose of the operating set
(certified over the WHOLE set: a swept-envelope test, else Lipschitz-bounded kernel
distances — one certification per piece of the body, searched best-first so a collision is
found within the pose budget rather than after everything before it). The parts' collision
meshes can prove an envelope clear, and so most of the body without cutting it into pieces; a
collision is only ever the kernel's finding. The builder's own
mating pair is decided analytically: the moving part's material above the receiver feature's
clear height (`j.mover_top` sits `2 × running_clearance` above it — the designed clearance
between the mover's body and the socket rim / barrel) cannot meet the receiver feature at any
pose, so it is checked against the rest of the receiving part only. Message names the pose, e.g. `` at tilt 20° toward 0°, twist 0° the moving
part's body collides with the other part (3.2mm³ overlap) inside the operating range ``.
**Fix:** move the bodies further from the joint centre (attach the mover's body at or
above `j.mover_top`, the receiver's at or below `-j.receiver_bottom`), or reduce the range.

#### E0735 — the kernel cross-check disagrees with the retention proof (kernel)
The analytic proof says retained, but with the real geometry the moving feature pulls
straight out — along the opening axis at an operating pose, or in one of 26 directions
(faces, edges, corners of a cube) at the neutral pose — something in the built part (a
later `cut`, a fused body over the socket) opened the joint. Neither side is trusted
silently. The parts' collision meshes can prove a pull BLOCKED; that one is not blocked is only
ever the kernel's finding. **Fix:** do not cut or fuse over the placed joint features; keep the builder's
socket / barrel intact around its opening.

#### E0736 — a joint feature is not intact in its part (kernel)

An integral printed leaf also fails here if a cut removes material from the flexible gauge, if host material enters that gauge, or if the split and recombination cannot reproduce the relaxed host.
A placed joint feature (ball, socket — its fingers and lips —, pin, barrel) lost material in
its final part: a later `cut` or trim removed part of it, so the analytic proofs (which read
the builder's geometry) no longer describe the part. The message names the feature, the
missing volume and where it was lost (a boolean difference, measured — never a comparison
of volumes). The allowance is ABSOLUTE and comes from the part's process: a quarter of one
extrusion voxel (`layer_height × line_width²`, 0.01 mm³ with the defaults) — so a slice one
layer thick through even one line width of a finger or a hook is caught at ANY joint size
(an allowance relative to the feature's volume grew with `d³` and hid such a slice from
`d ≈ 60 mm` on). An altered feature VOIDS the joint's analytic verdicts (`assembleable`,
`retained`, `free` report FAIL with this code, the `hold` line says NOT PROVEN) and its snap
push gets no certified interference. **Fix:** keep cuts and trims clear of the placed joint
features.

#### E0739 — material added into a joint's keep-out space (kernel)
The other direction of `E0736`: nothing of the feature was removed, but OTHER material of a
jointed part lies in the space the joint needs — the snap fingers' flex room (out to their
worst-case deflection), their slits, the cavity / bore, the slot, or the insertion path
above the opening on the receiver; the receiver's hull (with the flex room) on the mover. A
tongue snap's (W5d) receiving plate left in the tongue's passage — the plate not cut with
`j.slot` before the seat was fused (`fuse(cut(plate, j.slot), j.seat)`) — is `E0739` too, as is
material in its arms' outward flex room, or the moving part's body above the mounting face.
A collar fused around the fingers braces them; a post in the cavity blocks the ball. The
beam model, the retention proofs and the certified insertion interference no longer describe
the part, so — as for `E0736` — the analytic verdicts are voided and the push gets no
certified interference. The message names the side and where the material sits. **Fix:**
keep the part's other material out of the joint's space (do not fuse collars, posts or
bodies into the socket / barrel or the room its fingers flex into).

#### E0740 — a jointed part is not one piece (kernel)

For an integral leaf, the relaxed host and leaf must print as one connected solid.
`build -o` / `export` / `assembly` / `verify`: a part that carries a joint feature is two or
more separate pieces of material — typically the socket / ball placed so it does not meet
the part's body (`move(j.socket, …, 5mm + j.receiver_bottom)` over a 4 mm plate leaves a
1 mm gap). Every other proof can pass (the feature pair itself is retained), yet printed the
feature and whatever hangs on it come off the part with zero force. Pieces that overlap or
share a face count as one; pieces touching only along an edge or at a point do not. The
message names the part and how many pieces it is.
```
let sock = move(j.socket, 10mm, 0mm, 5mm + j.receiver_bottom);   // base 1 mm above the plate
let cup = fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock);  // [E0740] 2 pieces
```
**Fix:** place the feature so its attachment face meets the body — the socket's base at
`z = −j.receiver_bottom` below the joint centre on (or into) the body, the ball's neck top at
`z = j.mover_top` above it — or remove the stray piece.

For a living hinge this diagnostic also covers either finished half or the complete
relaxed fabrication group failing to form one connected solid.

#### E0741 — a joint feature is barely attached to its part (kernel)

For an integral leaf, keep the full root overlap intact, back both broad faces of
the overlap with host material, and fuse the complete designed beam section at
the start of the flexible span. A root fused by its far end face leaves the
overlap free to bend and fails this check.
The part is one piece, but a joint feature shares only a hairline interface with the rest of
it (a thin stem, a sliver of overlap). The contact area is measured exactly —
`(A(feature) + A(rest) − A(part)) / 2` from the kernel's face areas — and must reach the
larger of two floors, capped at the builder's own attachment face (a feature fused over its
whole designed face is attached as well as the joint can be):
- **print**: `(2 × shell)²` (`shell = perimeters × line_width`, 3.24 mm² with the defaults) —
  a section narrower than two shells each way is perimeter lines with no solid core;
- **load**: `2 × max(max_insert, hold) / σ_z` — the joint's design hand force (50 N by
  default) at half the part material's ACROSS-LAYER tensile strength (the interface is often
  a layer boundary; the weakest filament, abs at 25.4 MPa, when the part has no material:
  3.94 mm²).

The floor rules out hairline / edge / point contact; it is not a strength proof of the part
(model that with a `load_case`, LANGUAGE.md §9.2). The message names the feature, the
measured contact and the floor.
**Fix:** fuse the feature onto the part's body over its attachment face (or embed it
deeper).

A living hinge checks the full designed `width × thickness` section at each
root with at least 0.1 mm of overlap into the rigid half. Leave finished host
material backing both broad faces throughout that overlap.

#### E0737 — a jointed assembly cannot be put together (before a write)
The joints' assembly motion — a snap joint's straight push through its hooks, a keyed joint's
turn to its assembly pose and push — is blocked by other geometry (a bridge over the socket,
a post in the turn's way), so `build -o` / `export` / `assembly -o` write nothing. The message
carries the insertion-order detail (the trapped parts). The verdict is part of each affected
joint's own verdict: its line in the gate (`joint #0 … : FAIL`) and the `assembly` line of the
proof table never read PASS while the write is refused. A ride's chain that cannot be put
together is reported by its OWN code instead (`E0763`–`E0767`, §4d), in the gate and on the
joints' proof lines alike. **Fix:** clear the joint's assembly path, or reorder / split the
parts.

#### E0770 — `screw` operands are not a printed screw and its hole (eval)
`screw(hole, thread)` takes the PLACED `printed_thread_hole(…)` cutter (the one cut from the
receiving part) and the PLACED `printed_thread(…)` (the one fused into the screwed part), moved /
rotated only; two holes, two threads, a part instead of its feature, a feature joined twice or a
wrong arity is `E0770`. So is a third argument that is not `turning(…)`, and a `turning(…)` with
no or more than two arguments, naming anything but the screw's own two operands, or one of them
twice. **Fix:** keep the placed features in variables and pass those — to `turning(…)` too
(`screw(hole, thread, turning(hole))`).

#### E0771 — the screw thread does not fit its hole (eval)
Size or pitch of the two printed threads differ (`M6 x 1` into `M8 x 1.25`). **Fix:** build both
with the same `d` and pitch.

#### E0772 — too little thread engaged (eval)
`min(thread length, hole depth) < 3 × pitch`: a printed thread needs three turns to hold. The
engaged length is also bounded by the part the hole is cut into: after `main` (and after the
configured function of `datum configure`), the material that part can hold along the thread axis
within that length is bounded from its construction (the axial extent of its primitives, kernel-free
— a 6 mm cutter through a 2 mm plate engages at most 2 mm); the screw's engaged length (and the turns
of its mounting instructions) is that bound, and below three turns it is `E0772` too, labelling the
part and the hole. A part whose construction the bound cannot trace (a sweep, a loft, an import, a
pattern, a mirror) keeps `min(length, depth)`. **Fix:** a longer screw thread or a deeper hole — in a
part thick enough around it.

#### E0773 — bad mechanism-joint range or pose (eval)
`pivot` / `slide` / `rail` / `rail_along` / `rest` / `flexure_joint` got the wrong arity (a `rail_along` with the wrong arity is `E0525`), a range with `lo ≥ hi`, a pivot range
over one turn, a pose `at` outside its range, a number of the wrong dimension, a range that
does not hold the modeled pose (coordinate 0) while no `at` is given, or a `rail_along` pose so
many laps round its closed path that the rounded arc length puts the carriage more than 0.001 mm
from where it is modeled. **Fix:** give `lo < hi` around the pose, or the pose as `at`; count a
loop's range from a lap near the path's start.

#### E0774 — a bore is not larger than its pin / guide (eval)
The hub / carriage interface's diameter (its signature's `d`, else its locator cylinder) is not
larger than the axle / guide's: the joint would bind. **Fix:** give the bore running clearance.

#### E0775 — a `rest` support does not face up (check)
The support's frame `+Z` points more than 45° away from the ground's `+Z`: nothing keeps a part
that is only set down on it. **Fix:** fasten the part, or turn the support locator so its `+Z`
points up out of the support.

#### E0776 — a loop does not close (check)
A loop-closing printed screw or mechanism joint is apart (offset / angle in the directions it
holds) after the loop solver: the poses (`at`) or the feature positions are inconsistent, or the
linkage cannot reach that pose. **Fix:** check the feature positions and the drivers' values.

#### E0777 — a joint is pushed out of its range (check)
In the solved pose a ranged joint the drivers move through its loop lies outside its range.
A passive living hinge can also reach the limit of its range as the applied load increases.
The declared range supplies no reaction torque.

**Fix:** widen the range within the hinge's strain limit, change the drivers or load,
or model a physical hold.

#### E0782 — `attach` to something that is not a reference (eval)
`attach(part, reference)` fixes ENVIRONMENT geometry to a part; its second operand must be an
interface on a `reference(…)` solid. **Fix:** join made parts with a real connector.

#### E0786 — a `rest` does not set its part down on its support (assembly)
`datum assembly` measures the kernel separation of the solved support and the part set down on
it: more than 0.025 mm apart, the part floats (the locators' frames coincide, the solids do
not) — it is loose. Measured on the retention view, a gap that only a thinned printed thread or
screwed part could cause is measured again on the check view (threads at their major cylinders,
screwed parts as their turn envelopes): a gap there is a real one. A floating part holds nothing,
nor does a part fixed to it (unless that body is fixed to ground): it is no stop for another
part's retention claim (a disc in a nest
under a floating lid is `E0366`), even when its own slide-off claims hold. A hub on a pin of the
floating part is still held on that pin. **Fix:** put the support's
locator on the support's face (its `+Z` out of it) and the part's on the face it stands on.

#### E0792 — a requested `datum inspect` measurement failed (CLI)
The kernel could not measure something `datum inspect` was asked for: a body's table (e.g. an
STL sliver facet the kernel reads as flat, so it has no extent), a `--section`, a `--ray` (its crossings, or which
stretches of the line are in material), or a `--thread` (a kernel ray query failed: `thread: not measured (E0792)`; or a
flank the sampled profile does not resolve, e.g. a square thread's step: `flanks not measured (E0792)`, the rest of the
thread still reported). A body without a thread is no failure (`thread: none — <why>`). The line on stderr names the input, the body and the
option (`` [E0792] Error: `part.stl` body 2 `part #2`: --ray 0,0,0:1,0,0: … ``); the report on
stdout marks the place `not measured (E0792)` and goes on; the exit is `3`. **Not a source bug.**
**Fix:** check the geometry file (repair or drop the degenerate facets), or measure the body
with another option; select the bodies that can be measured with `--body`.
`datum lookup` reports it the same way when the kernel cannot tell the distance from the point to a
surface: nothing on stdout, exit `3`.
`datum draw --exploded` too, when it cannot tell that the mounting order is that of the drawn parts: the
design or an imported file changed before the search for that order had ended (draw it again), or a STEP
file names the file of a component in a way datum cannot read for certain (rename that file with plain
characters in the CAD system and export it again). Nothing is written.

#### W0770 — radial play below the running clearance (warning)
A pivot's / slide's bore is larger than its pin / guide by less than twice the process
`running_clearance`: printed, it may bind. **Fix:** open the bore, or calibrate the clearance.

#### W0771 — a screwed part's turn envelope cannot be bounded (warning; exit 3)
A screwed part's final angle is not controlled, so the assembly checks turn it: the check view
grows it to its TURN ENVELOPE, the retention view thins it to its TURN CORE. The part contains
geometry the tracer cannot bound (a sweep, a loft, an import, a pattern — a `circular_pattern`
knurl fused onto its head, or grooves cut into it), or its thread's frame cannot be derived: it
stays at its modeled angle, and nothing that rests on it passes. On the check view its collision
pairs, its moving pairs, the insertion order (also the pre-write gate's of `build -o` / `export`),
the fastener accesses and the obligations measured there that read it are INDETERMINATE (a
moving pair too when its boxes at the modeled angle are apart over the whole sweep); on the
retention view it is no stop, and a slide-off / lift claim it would hold is INDETERMINATE.
Printed by `datum assembly`, by the gate, and with the obligations of `verify` / `build -o` /
`export`; the command exits `3`. **Fix:** build the screwed part from coaxial primitives
(cylinders, a regular-profile head, cuts of those).

The same bound decides where a printed screw's thread may engage: the thread zone is forgiven
without the thread's core and without wherever the screw's other material stands or passes
(LANGUAGE.md §9.5), so a loose bound of that material can swallow the whole zone and report a
seated pair as a collision of exactly its engagement annulus. An `intersect` is therefore
bounded by its first operand clipped to the axial span and radius every other operand holds
(the intersection lies inside each of them): a body cut out of a tall helper body is bounded
where it really is, not over the helper's whole length — even when it sits far from the thread.

#### W0772 — the part a `screw` turns looks held (warning)
A `screw` without `turning(…)` turns its THREAD's part, but that part is the ground part or fixed
to it through connectors that each hold all six DOF (a panel mount, a bond, a lock, an attached
reference — never a screw), while the HOLE's part is not held against turning: a nut screwed onto
a fixed stud. The assembly checks then sweep the stud's part through every angle (false
collisions) and check the nut at its modeled angle only. Printed by `check` (and every command
that compiles); a hint only — the exit code is unchanged. **Fix:** `screw(hole, thread,
turning(hole))` when the hole's part turns, `turning(hole, thread)` when either may;
`turning(thread)` confirms the default and silences the hint. The mirror case gets the same hint:
`turning(hole)` on a hole part that is held while the thread's part is free (a bolt into a fixed
block), so the part that really turns is never swept. **Fix:** drop `turning(hole)`, or write
`turning(hole, thread)` (which silences it).

#### W0786 — a `rest`'s contact is not proven (warning; exit 3)
The separation of a `rest`'s support and part could not be measured (no kernel, an unbuilt part),
or a gap was measured only on geometry the views thin and not confirmed on the real-or-larger
one: the part is not shown to be set down, so it counts as not proven constrained (exit `3`),
and a retention claim only it would hold is INDETERMINATE.
Not a source bug when the kernel is missing; otherwise check that the part touches its support.

#### W0720 — keyed retention is conditional (warning)
Every keyed joint that passes (or cannot decide) its proofs is retained only INSIDE its
operating range; the warning names the escape pose and how far it lies beyond the range
(decision D14). A ball's retention is also checked at every REACHABLE tilt up to the physical
stop (the neck meets the rim); a reachable pose where it comes apart is a second `W0720`
(`… nothing stops the neck before that pose`):
`` retention is CONDITIONAL — it comes apart if twisted 90° about the neck (retention is
lost beyond ±51.5° twist, 21.5° past the … operating range) ``. Only a `snap` joint (or a
proven retaining part) is unconditional. Not an error.

#### W0722 — a hanging snap joint relies on the default hold (warning)
A snap joint whose pull-out axis is within 30° of the vertical in the solved assembly (it
is pulled apart along gravity — a hanging chain) and whose required hold is the bare
default `0.5N` (not derived from any load). **Fix:** pass `hold` (the builder's 6th
argument) from the real load — the weight hanging below the joint, with a safety factor.

#### W0723 — a joint feature is built in but never joined (warning; exit 3 before a write)
A `j.ball` / `j.socket` / `j.pin` / `j.barrel` is fused (or cut) into a part but never passed
to `joint(...)`, so the joint is not proven in this design (a chain link emitted on its own:
its socket and ball are never joined). `check` warns; for the exit code and the pre-write gate
it counts as an INDETERMINATE proof: `build -o` / `export` / `assembly -o` write nothing and
exit `3` unless `--allow-indeterminate` (then they write and still exit `3`), `verify` exits
`3`; the gate and the proof table print `unjoined `socket` of a ball snap Ø10mm:
INDETERMINATE`. **Fix:** join it (emit the parts it joins together), or drop the feature.

#### E0738 — a joint's mating pair is built in but never joined (check)
Both the moving and the receiving feature of one builder are built into parts without
`joint(...)` — a mating pair that is never proven and could fall apart. **Fix:**
`joint(receiver_feature, mover_feature);` with the placed features.

#### W0721 — a joint proof is indeterminate (warning; exit 3 before a write)
A proof could not be decided: a material with no tabulated permissible snap strain (a
metal), the Lipschitz certifier's budget, a locked socket / collar printed in an orientation
its lock's printability claim does not cover (`E0744`'s note), or (kernel) no OCCT /
`DATUM_JOINT_KERNEL=off` / an unmeasurable geometry / a free motion that cannot be certified
within its pose budget.
`build -o` / `export` / `assembly -o` then write nothing and exit `3` unless
`--allow-indeterminate`. A pull of the cross-check that the kernel cannot measure is still decided
where the parts' collision meshes prove it blocked.
**Fix:** the remedy named in the message (a filament material, a slightly smaller range, the
locked socket printed with its joint axis up).

### Locked snaps and pegs (W5c) — `snap_locked`, `peg_joint`

A `snap_locked` ball joint / a `peg_joint` (LANGUAGE.md §9.3) is proven like a snap joint
(its hook fingers' `assembleable`, the `free` proof, every kernel proof) plus a LOCK proof and
a LOCKED retention by strength. Sizing failures are `E0722` (no locked socket for this ball:
too small for the process, the neck too weak, the hooks unable to hold `hold` by strength, no
detent that both holds and stays within the strain), a wrong style is `E0721` (`snap_locked`
on a hinge; a peg without it), and a bad collar operand of `joint(sock, ball, lock)` is
`E0723` (not a placed `j.lock`, the collar of another builder, or a collar that is not its
own member of the emitted assembly). A collar part without a process / material is `E0725` /
`E0726`.

#### E0742 — the lock collar's travel path is blocked (kernel)
Other material of a jointed part (not its joint feature) lies in the ring the collar slides
in — from its parked position on the socket's flange up to its locked position over the finger
tips, out to the collar's outer radius plus the running clearance: a rib, a wall or a body
around the socket. The collar could not be parked or locked (and material there would brace
the fingers). The message names the side and where the material sits.
```
let cup = fuse(plate, sock, move(cylinder(30mm, 6mm), 0mm, 0mm, 4mm));   // a boss around the socket
joint(sock, ball, lk);                                                     // [E0742]
```
In a ride's OPEN-chain assembly (LANGUAGE.md §9.4) each collar is locked right after its own
joint's snap and the closing joint's collar last, after the closing snap: a collar whose slide
into its lock collides with the open chain (or, for the closing one, with the closed chain and
the structure at the closing station) is `E0742` too, naming the link.
**Fix:** keep the part's other material out of the ring around the socket (radius up to
`j.receiver_width / 2` + the running clearance, from the flange to the collar's top).

#### E0743 — a locked joint holds too weakly by strength (check)
With the collar locked the ball is retained by the hooks' STRENGTH; the proven lower bound
— the smallest of the finger roots (tension + bending, across layers when the joint axis is
the receiver's build direction, the pull shared by half the hook fingers; the worse of a
finger fixed at the collar and one PROPPED by it, with the stress-concentration factor `K_t`
of the rounded root and of the hook's transition), the hook ledges' interlayer shear, the
collar's hoop and the neck, each at the design allowable (70 % of the tabulated mean
strength) — is below 1.25 × the required `hold` (the safety factor is applied at the proof,
not only at sizing). The message names the first mode to break, e.g. `` LOCKED HOLD TOO
WEAK: the finger roots (bending + tension) break at 19.2N (proven lower bound, by strength at
70% of the tabulated strength, K_t included), less than 1.25 × the required 23.8N ``.
Typically the socket's part is printed in a weaker material than the joint was sized for.
**Fix:** a stronger material, a larger joint, a lower `hold`, or print the socket with its
joint axis in the layer plane.

#### E0744 — the lock collar is not proven (check)
One of the lock's own proofs fails (worst case, the parts' resolved tolerances): the PARKED
collar touches the spreading hook fingers while the ball snaps in; the collar's band does not
fit between the pawls' detent bumps and stop ledges (it cannot reach its locked position);
the bumps / ledges overlap the band by less than a line width; the flange (narrowed by the
socket's foot fillet) overlaps the parked collar's bore by less than a line width; the detent
holds less than the
1.5 N incidental load (a part brushing past the collar); the pawls bend beyond the permissible
snap strain; locking needs more than 0.6 × `max_insert` (or parking more than `max_insert`); a
flexed pawl reaches the ball or the seat; the bore no longer covers the finger tops at every
rattle position (the fingers' push could then slide the collar off); the moving part's BODY
reaches the collar at a reachable tilt (up to the neck's physical stop at the socket rim — a
peg: over its fit play), where it would load the collar toward unlocking; a peg's key fins
reach the collar's bore over its fit play (they would press it and drag it down); friction could WALK
the collar out of its lock (the finger tips' axial travel under load — their stretch at the
locked capacity plus their top corners' swing — is not below the height of the detent bump's
ramp: the hold face is not self-locking, so no load cycle ratchets the collar down, but one
cycle's excursion must stay inside the ramp); the stop ledges' flat bearing band is wider than 1.5 line widths (an
unsupported flat that would sag into a ramp); or the neck reaches the collar before the socket
rim stops it. The message names which. A socket not printed with its joint axis as its
`print_up`, or a collar not printed on its end, makes the line INDETERMINATE (`W0721`): the
printability claim covers those orientations only.
**Fix:** as the message says — usually the parts are printed less accurately than the joint
was sized for (lower their tolerances, or size the joint with the same settings), or a softer /
stiffer socket material.

#### W0724 — a locked joint is joined without its collar (warning)
`joint(sock, ball)` on a `snap_locked` / peg joint: the collar is not joined, so the joint is
only the elastic snap — its retention is the elastic pull-out (which must then reach `hold`,
`E0732` otherwise), not the locked hold. The proof table says `UNLOCKED`.
**Fix:** place the collar (`let lock = move(j.lock, …);`, the same placement as the socket,
with a material) and pass it as the third operand: `joint(sock, ball, lock);`.

#### W0725 — a peg is held within its fit play (warning)
A `peg_joint` removes all six DOF, but its key fins sit in their slots with a close sliding
fit, not a clamp: at worst-case tolerances the peg can tilt and twist by a few degrees (the
message gives both, e.g. `` up to 4.1° of tilt and ±3.3° of twist ``). That play is the
peg's operating set — the free motion, the collar's clearance and the moving body's
clearance are all checked over it — so nothing collides; the warning says a paddle on the peg
can rock by that much.
**Fix:** nothing to fix when that rocking is acceptable; for less, print the socket and the peg
more accurately (a smaller tolerance tightens the fins), or use a fused joint.
A `tongue_joint` (W5d) says the same of its tongue — its slot and grooves, the hooks and the
ceilings stop it within a few degrees of tilt and twist and about a millimetre along its axis
(`` up to 2.003° of tilt, ±6.04° of twist and 1.05mm along its axis ``).

### Tongue snaps (W5d) — `tongue_joint`

A `tongue_joint(t, plate, snap_locked, …)` (LANGUAGE.md §9.3) is a rigid attachment LOCKED by
its own geometry (the arms carry a pull in compression and bend INTO the tongue's hole). Its
proofs reuse the joint codes, with these meanings:

- `E0722` — no seat sizes: the tongue too thin for its two hooks, the plate thinner than a
  shell, or no arm (up to 14 shells wide, 6 thick, 80 mm long) that both passes the insertion
  strain / push and proves `1.25 × hold` by strength (the message names the limit);
- `E0721` — any style but `snap_locked`; `E0724` — a field it has not (it has `tongue`, `seat`,
  `slot`, `receiver_length`, and the attachment dimensions);
- `E0728` / `E0729` — the arms bend past the permissible strain / the snap push exceeds
  `max_insert` (a stiffer or less accurate seat than it was sized for);
- `E0730` — the deeper hook overlaps the hole's top by less than a line width (worst case);
- `E0743` — `LOCKED HOLD TOO WEAK`: the arms (compression + the hooks' inboard bending,
  propped by the tongue only as far as the worst-case gap closes), the hooks (interlayer
  shear, bending), the tongue's bar over the hole and side bars, or the bearing break below
  `1.25 × hold` — one hook bearing, 70 % of the tabulated strength, `K_t` included;
- `E0733` — the hooks reach the hole's sides within the fit play, or their tips meet inside it;
- `E0744` — the ceilings stop the tongue before the hooks can click in, or an upward push to
  the ceilings brings the hole's edge onto the hooks' lead-ins;
- `W0721` — the printability claim (lead-ins 60°, ceilings 45° from the bed, no flat overhang)
  needs the seat printed `+z` up and the tongue lying flat; another orientation is
  INDETERMINATE;
- `W0725` — the fit play (above); `E0739` — the plate not cut with `j.slot`, or material in the
  arms' flex room / the moving body above the mounting face;
- `E0813` — `joint_tension` on a tongue's feature (it is no chain joint).

### Dovetails — `dovetail_joint`, `lap_dovetail` (`E0793`–`E0799`, `W0787`–`W0789`)

A `dovetail_joint(neck, depth, height [, angle [, hold [, fit]]])` joins the two halves of a
split part: its tail slides down into the socket onto a 45° stop ledge, a screw / bolt holds the
slide back out (LANGUAGE.md §9.3, "Dovetails"). A `lap_dovetail(neck, depth, height [, angle [,
hold [, fit]]] [, supported])` is the dovetail of a STACKED LAP: a plain tail (no ledge, no
fillet, sharp corners) in one layer, its socket a pocket whose floor is the lap plane (the stop);
screws through both layers hold the lift (LANGUAGE.md §9.3, "Stacked laps"). Both report the same
codes. The analytic proofs run in `datum check` (each
half's resolved tolerance, material and `print_up`); the measured ones on the built halves in
`datum assembly`, which prints a proof table per dovetail.

#### E0793 — a bad `dovetail_joint` argument or field

A wrong number / kind of arguments (`neck`, `depth`, `height` lengths, `angle` an angle,
`hold` a force, `fit` a length; positional only), a value out of range (lengths in
`(0, 500mm]`, the angle in `[5°, 30°]`, `hold` in `(0, 10kN]`, `fit` in `[0, 2mm]`), a plate
lower than 3 × the stop ledge (`d.ledge` ≈ tolerance + 2 line widths), a tail too short for a
straight flank after its root fillets, or a field a dovetail does not have (it has `tail`,
`socket`, `neck`, `tip`, `depth`, `height`, `angle`, `fit`, `ledge`, `root_radius`,
`root_width`). A `lap_dovetail` has no ledge and no fillet: its `depth` and `height` must be at
least 1 mm, and anything after the 6th argument other than the bare word `supported` is refused.
**Fix:** what the message names.

#### E0794 — bad `joint(socket, tail)` operands, or a dovetail that joins nothing

`joint` of a dovetail takes exactly its two PLACED features (`move` / `rotate` of `d.socket` and
`d.tail`): two tails, two sockets, features of different `dovetail_joint`s, an operand that is
not one of them, a placed feature joined twice — or (at check) a socket / tail that is not in
two DIFFERENT members of one emitted assembly (the socket never cut from a part, both in one
part, the halves emitted separately). **Fix:** fuse the placed tail into one half, cut the
placed socket from the other, join them, emit both in one `assembly(…)`.

#### E0795 — the tail can be pulled out across the seam

At worst case (tail −`tm`, socket +`tr`, the fit) the tail's tip overlaps the socket's narrowest
section (where the root relief ends) by less than the retention margin (2 line widths) per side;
or MEASURED: pulled apart past its worst-case play, the placed tail meets no material of the
socket half (the socket not inside the half's material). **Fix:** a deeper tail or a steeper
flank angle (the message names the depth that passes); keep the socket's flanks in material.

#### E0796 — the fit jams, is too loose, or the tail cannot stop on its ledge

The tightest gap `fit − (tm + tr)/2` is below 0.05 mm (JAMS); the fit exceeds the process'
`running_clearance` (TOO LOOSE — a printer whose tolerance needs more than that cannot make the
fit at all: tighten `xy_tolerance` / `z_tolerance` or raise `running_clearance`); the chamfer
overlaps the stop ledge by less than a line width at worst case (DROPS PAST its stop). MEASURED:
seated the tail overlaps the socket half (jams), lifted off the ledge it cannot slide 0.8 × the
fit sideways, or pushed past its seat it meets no ledge (the half's bottom not on the builder's
`z = 0`; a `lap_dovetail`: lifted 0.1 mm off its floor it cannot slide, pushed 0.5 mm into its
floor it meets nothing — the socket half's lower layer missing under the socket). **Fix:** leave `fit` out (it is derived from the process) or use the range the message
names; cut the socket from the half with the same dovetail at the tail's place.

#### E0797 — the tail is too weak for its pull-apart `hold`

The governing capacity — the neck in tension (root fillet `K_t`; a `lap_dovetail`'s SHARP printed
neck corner at the notch formula's cap, `K_t` ≈ 6), the ears in interlayer shear,
the flanks' bearing under `hold / (2 sin angle)` — at 70 % of the half's tabulated strength is
below `1.25 × hold`. **Fix:** a wider neck (the message names the width that carries it), a
taller plate, more tails (each carries its own `hold`) or a stronger material.

#### E0798 — a half does not print in its stated orientation

In the half's `print_up` a face of the tail / socket overhangs more than the process'
`max_overhang` (45° for FDM: the chamfer and the ledge sit exactly at it, every flank and wall is
vertical when the dovetail's `+z` is along `print_up`); or MEASURED: a flat face looking straight
down (the tail's bottom; a `lap_dovetail`'s tail lap face or socket lap face) is not on the bed —
above the part's lowest point along `print_up`. **Fix:** print both halves with the plate's
normal (the builder's `z`) along `print_up`, either way up; put the plate's bottom on the
builder's `z = 0`. A stacked lap's upper-layer half has such a face by construction: print it
upside down if its top is flat, else print it with support under the lap and say so —
`lap_dovetail(…, supported)` (the proof then names the faces "printed ON SUPPORT").

#### E0799 — the built halves do not carry the dovetail's features (`datum assembly`)

MEASURED: part of the placed tail is not material of its half (not fused whole, or cut away
later); or the tail is NOT ATTACHED to its half — it lies in the half but shares no face with
the rest of it (fused in across a gap: the half is a compound of separate solids, and printed
the tail falls off), the half is several separate pieces of material, or the tail is fused to
the rest over less than its neck section `neck × (height − ledge)` (the section the strength
proof loads); or material of the socket half is left inside the socket (something fused over it
after the cut). **Fix:** fuse `d.tail` into the tail half with the half's seam face on the
builder's `x = 0` plane, its material meeting the tail's whole root (the root reaches 1 mm back
over the seam into it); cut `d.socket` from the socket half LAST.

#### W0787 — a dovetail proven on the default pull-apart force

`hold` was not given, so the strength proof used 50 N, which is not derived from any load.
**Fix:** pass the real force one tail must carry (5th argument).

#### W0788 — a dovetail never joined

A `dovetail_joint` whose features no `joint(socket, tail)` joins: none of its proofs run.
**Fix:** join each placed tail with its placed socket.

#### W0789 — a measured dovetail proof not decided (`datum assembly`; exit 3)

The kernel could not build or measure the halves / features (or no kernel: the stub backend).
Never a pass. **Fix:** the detail names what was not measured.

---

## 4c. FEM load cases and obligations — the `E08xx` / `W08xx` band (W4b)

`fixture(region)`, `force(region, (Fx, Fy, Fz))`, `load_case(part, fixtures, forces
[, mesh_size])` and the obligation metrics `safety_factor(part, case)` /
`max_deflection(part, case)` (LANGUAGE.md §9.2). Three moments report them:

- **`datum check`** (no tools run): `E0800`–`E0805`, `E0812`–`E0816` — the source is rejected (exit 1).
- **`datum simulate` / `--fem`**: a defective case is `E0806`–`E0810`, `E0817` (exit 1, at the
  region or `load_case` to fix — never a ~0 MPa pass); `E0806` / `E0807` are decided on the exact
  geometry before any tool runs, the others on the mesh. A case that cannot be measured is
  `W0801`–`W0807` or `W0809`, a `joint_gap` obligation that measured nothing `W0808` (exit 3,
  INDETERMINATE). A MEASURED case can also carry `W0816` (singular edge peaks not counted in the
  safety factor) — a warning only, no exit-code change.
- **plain `build` / `verify` / `export`**: every FEM obligation is `W0800` (exit 3) — FEM runs
  only in `datum simulate` and with `--fem` (decision D5).

`W0800`–`W0809` are INDETERMINATE results, not defects of the design: exit 3 means "not measured".
`W0816` is the exception: the case IS measured, the warning only shows what was left out.
Only `W0802` / `W0803` / `W0805` / `W0806` / `W0808` / `W0809` suggest a source change (a fillet,
a coarser or finer mesh, a larger region, joint faces that touch).

#### E0800 — bad `fixture` / `force` / `load_case` argument (eval)
The part of a `joint_tension` is an assembly (it analyses ONE solid — a `load_case` takes an
assembly, LANGUAGE.md §9.2), a region is not a solid, the
force vector is not three forces, a list holds the wrong kind of value, or the mesh size is not
a `Length` (most shape errors are pre-empted by typeck `E0100`). Messages: `` FEM analyses ONE
solid part, but this is an assembly; give each member its own `joint_tension(member, …)` `` / `` the
force vector of `force` takes three forces `(Fx, Fy, Fz)` like `(0N, 0N, -50N)`; component 3 is a
Length ``.
```
let c = joint_tension(assembly(a, b), a, b, 10N);   // [E0800]
```
**Fix:** one `joint_tension` per solid part; regions are solids (`move(box(…), …)`); forces are
`(Fx, Fy, Fz)` with `N` / `kN` units.

#### E0801 — load case without a fixture
The fixtures list is empty (e.g. an empty comprehension): an unsupported part moves as a rigid
body. Also reported by the analysis. Message: `` load case `bend`: the load case has no fixture:
an unsupported part moves as a rigid body ``. **Fix:** add `fixture(region)` on the supported face.

#### E0802 — load case without a net load
No force, every force is `(0N, 0N, 0N)`, or the forces on ONE region solid cancel (their net is
zero within a relative `1e-9`): the part would be unloaded and the stress trivially zero (a
false pass, A8). Opposite forces on DIFFERENT regions are legal (a self-equilibrated squeeze).
Messages: `` load case `bend`: the load case has no nonzero force: the stress would be trivially
zero `` / `` load case `bend`: the forces `tip` + `tip-2` act on ONE region and cancel (net zero)
… ``. (Cancelling loads on two coincident but different region solids are caught after the
analysis instead: `W0804`, never a pass.)
```
let c = load_case(body, [fixture(root)], [force(tip, (0N, 0N, 0N))]);   // [E0802]
let c = load_case(body, [fixture(root)], [force(tip, (0N, 0N, -500N)), force(tip, (0N, 0N, 500N))]);   // [E0802]
```
**Fix:** give the region its net force vector (one `force` per region is usual).

#### E0803 — FEM input out of range
A number of the case is out of range: the mesh size `<= 0mm`, a `joint_tension` tension `<= 0N`
(a chain only pulls), a material / print value outside its range, or (from the analysis) a part
with no volume. Message: `` load case `c`: invalid FEM
input: mesh size must be > 0 mm, got -1 ``. **Fix:** a positive mesh size (or omit it: automatic).

#### E0804 — a loaded part without a material
The part of a load case resolves to no material (its own `part.material`, nor an enclosing
assembly's). FEM never assumes one. Message: `` load case `bend`: part `body` has no material,
and FEM never assumes one; give the part (or the name it is emitted / assembled as) a material:
`part.material = petg;` ``.
```
fn main() { process fdm; let b = beam(); emit b; }   // beam() has a load case → [E0804]
```
**Fix:** `b.material = petg;` (or `pla`, `abs`, `aluminium_6061`, `mild_steel`) on the part.

#### E0805 — malformed FEM obligation
A FEM obligation must compare ONE `safety_factor(part, case)` / `max_deflection(part, case)` with a
constant, the part and the case bound to names; `part` must be the part the case was defined on;
and the comparison must point the PROVABLE way: `safety_factor(…) >= x` (or `>`) and
`max_deflection(…) <= y` (or `<`), either way round (`2.0 <= safety_factor(…)` is fine). FEM
reports safe-side envelopes — a stress upper bound, so a safety-factor LOWER bound, and a
deflection UPPER bound — which can prove only those directions: `max_deflection >= 4.1mm` could
PASS on a 4.22 mm bound whose true (refined) value is 3.97 mm, and `==` is never provable.
Messages: `` a FEM obligation must compare ONE `safety_factor(part, case)` or
`max_deflection(part, case)` call against a constant … `` / `` this obligation measures another part
than its load case: load case `bend` is defined on part `body` … `` / `` `max_deflection(…) >= …`
cannot be proven by FEM: the analysis reports an UPPER bound of the deflection, so only
`max_deflection(part, case) <= y` (or `<`) can be proven … ``.
```
obligation(safety_factor(other, bend) >= 2.0, fdm);       // [E0805] bend is on `body`
obligation(2.0 * safety_factor(body, bend) >= 4.0, fdm);  // [E0805] not a plain comparison
obligation(max_deflection(body, bend) >= 4.1mm, fdm);     // [E0805] unprovable direction
obligation(safety_factor(body, bend) == 2.5, fdm);        // [E0805] unprovable direction
```
**Fix:** `let bend = load_case(body, …); obligation(safety_factor(body, bend) >= 2.0, fdm);` — a
minimum safety factor, a maximum deflection.

#### E0806 — a region does not touch the part's surface (`simulate` / `--fem`)
The exact area of the part's surface inside-or-on a fixture or force region solid is zero — a
load on nothing would read as a false ~0 MPa pass (A8). Decided on the exact geometry (a
boolean common; a part face lying ON the region's boundary counts, so a region flush with a face
touches it) BEFORE any tool runs — never on a mesh. Message: `` force region `tip` does not touch
the part's surface (a load case on nothing would report a false ~0 MPa); move the region solid
onto the face it should load ``. A region that DOES touch the part but that the mesh cannot
resolve is `W0806`, not this.
**Fix:** move / enlarge the region solid so it overlaps the face (in the part's OWN frame).

#### E0807 — a region is not a usable solid (`simulate` / `--fem`)
The region solid is open, inverted or has no volume. **Fix:** build the region from a closed
primitive (`box`, `cylinder`, `sphere`) and `move` it.

#### E0808 — a force region sits on a fixture (`simulate` / `--fem`)
More than 5 % of a force's load lands on clamped nodes. Message: `` force region `tip` overlaps a
fixture: 40.0 % of its load would sit on clamped nodes … ``. **Fix:** separate the force region
from every fixture region.

#### E0809 — an unconstrained piece (`simulate` / `--fem`)
A connected piece of the mesh has no fixture (e.g. a `union` of disjoint solids, one of them
unsupported): it would move as a rigid body. **Fix:** fix every piece, or analyse each solid
separately.

#### E0810 — the edge zones cover the whole part (`simulate` / `--fem`)
The convergence check judges stresses at least one mesh size away from a fixture's edge, a joint
edge (assemblies) or a sharp re-entrant edge (LANGUAGE.md §9.2, singular edges); the mesh is so
coarse that these zones cover every node of the part (or of an assembly member). **Fix:** give
`load_case` a smaller mesh size.

#### E0812 — a loaded part without a process
The part of a load case resolves to NO process (no `process …;` in `fn main`, no
`part.process = …` on it or an enclosing assembly). FEM never assumes one: a silent "fully solid"
model would overstate a sparse-infill print (the review probe: SF 1.32 instead of 0.87). A
resolved non-FDM process (`cnc_mill`, `casting`, …) is fine and analysed as fully solid. Message:
`` load case `bend`: part `body` has no process, and FEM never assumes one …; declare the build's
process in `fn main` (`process fdm;`) or give the part one (`part.process = fdm;`) ``.
```
fn main() { let b = beam(); b.material = petg; emit b; }   // beam() has a load case → [E0812]
```
**Fix:** `process fdm;` (with its settings, `process fdm { infill: 0.2 };`) as the first statement
of `fn main`, or `b.process = fdm;` on the part.

#### E0813 — a `joint_tension` feature is not a placed joint feature of the part
`joint_tension(part, a, b, tension)` derives its regions from two joint FEATURES of the part:
each must be a builder feature (`j.ball` / `j.socket` / `j.pin` / `j.barrel`) placed with `move` /
`rotate` only, and MATERIAL of the part in its own frame (fused in — a feature reached only
through a later `move` / `rotate` of the part, or used as a cut's tool, does not count); the two
must have different joint centres. Messages: `` `cup` is not a joint feature: pass the PLACED
feature of a `ball_joint` / `hinge_joint` … `` / `` `br` is not material of the loaded part … `` /
`` `cf` and `cf` share one joint centre … ``.
```
let rear = move(j.socket, 0mm, 0mm, zc);
let link = fuse(fuse(bar, rear), front);
let c = joint_tension(link, link, front, 40N);   // [E0813] pass the placed feature `rear`
```
**Fix:** bind each placed feature (`let rear = move(j.socket, …);`), fuse it into the part, and
pass the bindings: `joint_tension(link, rear, front, 40N)`.

#### E0814 — a `joint_tension` pulls a joint toward its opening
A joint carries a chain tension only where its partner presses on the RIGID SEAT (a snap
socket's cup, a snap clip's cradle, a keyed housing below its slot). A tension whose contact lies
above the seat rim pulls the feature out through the OPENING: a snap joint's elastic hooks hold
only the snap pull-out force (`hold`), a keyed joint's top is its slot — no bearing surface, so no
honest load case. A hinge pulled along its axis is the same (its cheeks are no thrust bearing).
Message: `` the tension pulls the socket `high` toward its joint's OPENING: the contact lies 90°
above the rim of the ball seat … ``.
```
let low = move(j.socket, 0mm, 0mm, zc);
let high = move(j.socket, 0mm, 0mm, zc + 60mm);             // stacked on the opening axis
let up = joint_tension(column, low, high, 40N);              // [E0814] pulls `high` out
```
**Fix:** orient the joints so the chain pulls ACROSS their opening axes (a chain of hanging balls:
openings up, the pull horizontal — `examples/stand_in_gate.datum`), or into the seat.

#### E0815 — a bad assembly load case / joint model
`contact(…)` / `tied()` model the joints between an ASSEMBLY's members (LANGUAGE.md §9.2,
*Assemblies*): the friction of `contact(mu)` must be a plain number `>= 0` (`0` = frictionless),
`tied()` takes no argument, and the joint model goes LAST in `load_case` — only on an assembly.
An assembly load case needs at least two structural members (`reference(…)` members are
environment and never analysed). Messages: `` the friction coefficient of `contact` must be >= 0
… `` / `` `contact(…)` / `tied()` model the joints between an ASSEMBLY's members; this load case is
on one part … `` / `` an assembly load case needs at least two structural members … ``.
```
let c = load_case(body, [fixture(root)], [force(tip, (0N, 0N, -5N))], tied());   // [E0815] one part
let d = load_case(head, [fixture(root)], [force(tip, (0N, 0N, -5N))], contact(-0.2)); // [E0815]
```
**Fix:** pass the assembly (`load_case(head, …, contact(0.3))`), drop the joint model for a single
part, or give `contact` a friction `>= 0`.

#### E0816 — `joint_gap` on a single-part or a `tied()` load case
`joint_gap(assembly, case)` measures how far the faces of an ASSEMBLY's members that touch in the
design open under the load; a single-part load case has no joint, and a `tied()` case bonds every
joint — a tied face never opens, so its gap is zero by the MODEL, not a measurement (it would
pass any threshold on nothing). Messages: `` `joint_gap(…)` measures the joints of an ASSEMBLY
load case, but load case `bend` is on the single part `body` … `` / `` `joint_gap(…)` measures how
far an assembly's joints OPEN, but load case `upper` is `tied()`: every joint is bonded and never
opens … ``.
```
let bend = load_case(body, [fixture(root)], [force(tip, (0N, 0N, -5N))]);
obligation(joint_gap(body, bend) <= 0.05mm, fdm);   // [E0816]
let upper = load_case(head, [fixture(root)], [force(tip, (0N, 0N, -5N))], tied());
obligation(joint_gap(head, upper) <= 0.05mm, fdm);  // [E0816]
```
**Fix:** give `load_case` the assembly (`load_case(head, …)`) and measure the gap on a
`contact()` case (the default).

#### E0817 — a fastener of an assembly load case cannot be modelled (`simulate` / `--fem`)
A `screw(hole, thread)` / `bolt(a, b, fastener)` of the assembly becomes a fastener model
(LANGUAGE.md §9.2, *Assemblies*): a printed screw's thread zone must hold the screw's and the
hole's thread surfaces (the screw sits in its hole where the connector says) and the screw must
touch another member at or before its hole entry (some face of its head, shoulder or shank
outside the thread zone within the contact distance of a member — a screw that touches nothing
there floats: it clamps nothing); a bolt needs its mate frame (an un-located bolt has none), the
clamped member's face under its head and the base member's hole wall along its shank. This holds
in every joint model (`contact()` and `tied()`). A printed screw that does touch a member but has
no FLAT head face bearing on one ahead of the hole entry (a conical / countersunk head, a
shoulder seated on the receiver at the hole entry, a headless stud) is no defect: under `tied()`
it is analysed (its force unmeasured, a note), under a preloaded `contact()` it is `W0809`.
Exit 1, at the `load_case(...)`. Messages: `` fastener `screw-1` cannot be modelled: its thread
zone holds no hole surface … `` / `` fastener `screw-1` cannot be modelled: the screw touches no
other member: no face of it at or before the hole entry … `` / `` fastener `bolt-1` cannot be
modelled: an un-located bolt has no mate frame … `` / `` … no head-bearing (the clamped part's
face under the head) surface found ``. **Fix:** locate the bolt's interfaces (§9.1), make the head
bear on the clamped member and the shank reach into the base member, or seat the printed screw in
its hole with its head on the clamped member.

#### W0807 — an assembly's contact solve did not converge
The contact solver could not reach equilibrium: a member held only
by contact can slide or lift off (a frictionless face, a gap that never closes, a load that pulls
a joint apart with nothing holding it), so there is no static answer. Exit 3, INDETERMINATE at the
`load_case(...)` — never a number. A run that only takes long is `W0803` (the timeout).
**Fix:** hold every member by a screw / bolt or a bond, check the contact faces' fit play (they
are found within 1.5 × the process's `running_clearance`), or analyse the stiffness upper bound
with `tied()`.

#### W0808 — a `joint_gap` that measured nothing
`joint_gap(assembly, case)` is the largest opening of faces that TOUCH in the design (a modelled
play of at most 0.1 mm, or a third of the contact distance when less) of the case's CONTACT
joints, on both mesh levels. When there are none — every joint's faces have more play, no faces
of two members lie within the contact distance (no joint at all), or every joint is tied (glue /
panel mounts; a tied face never opens) — there is no opening to measure, and a `0 mm` would pass
any threshold on nothing. The obligation is INDETERMINATE (exit 3); the case's other obligations
are unaffected. `datum simulate` notes `joint gap not measured (W0808)` and, per contact joint
with only play, `gap not measured (nothing touches in the design)`. Message: `` load case `bend`:
no joint gap was measured — no face of its 1 contact joint touches in the design on both mesh
levels (every face pair has more play) … ``. **Fix:** model the joint's faces touching (a seat,
a rest, a dovetail flank modelled without play), or drop the `joint_gap` obligation if the parts
are not meant to touch.

#### W0809 — a fastener the mesh could not preload (`simulate` / `--fem`)
Under `contact()` every printed screw / bolt is preloaded in a first step (LANGUAGE.md §9.2,
*Fasteners*). A printed screw's preload is a pre-strain of its FREE SHANK (between the head's
FLAT bearing face — facing along the screw's axis, on a member ahead of the hole entry — and the
hole entry). When there is none — the screw touches a member, but with a conical / countersunk
head, a shoulder seated on the receiver AT the hole entry or no head at all (a stud) — or the
mesh cannot resolve it — shorter than half an element on either mesh level (a printed M6 through
a 2 mm plate at an automatic `h` of 3.2 mm or more), or no element in it — or a fastener's force
was not measured, the joint would be analysed without its clamping. The whole case is then
INDETERMINATE (exit 3, at the `load_case(...)`) — its safety factor, deflection and joint gap
alike, never numbers without the preload. (A screw that touches no member at all is `E0817`.)
Messages: `` load case `bend`: fastener `screw-1` got no preload at h = 4.000 mm: the free shank
(1.600 mm between the head and the hole) is shorter than half an element, so it cannot be
pre-strained (no preload) and its force is not measured; give the load case a mesh size of at
most 3.200 mm (twice the free shank) … `` / `` … no flat head-bearing face found ahead of the
hole entry (…: a conical / countersunk head, a shoulder seated at the hole entry, a headless
stud), so there is no free shank to pre-strain (no preload) … ``. **Fix:** give `load_case` a
smaller mesh size (at most twice the free shank), or clamp a thicker part; for a screw without a
flat head on the clamped member, seat a flat head ahead of the hole entry or analyse the case
with `tied()`. (`tied()` applies no preload by design — it changes nothing tied — and is not
affected: such a screw is analysed with its force unmeasured.)

#### E0811 — `datum simulate -o` output problem
`-o` names an existing non-directory (exit 2, before anything runs), or a VTU file could not be
written (exit 1; the analysis and the obligations still stand). A printed spring's FEM
cross-check (`spring_fem`) writes its field the same way and fails the same way, at the spring.
**Fix:** pass a writable directory.

#### W0800 — FEM obligations not run (plain `build` / `verify` / `export`)
The design has FEM obligations and the command ran without `--fem`. Each is INDETERMINATE with
`FEM obligations not run (datum simulate or --fem)`; exit 3 — never a pass. **Fix (the command,
not the source):** `datum simulate <PATH>`, or add `--fem`.

#### W0801 — FEM cannot run here (tools / kernel)
The Gmsh library or explicitly selected executable could not be found or failed
its version probe, or datum was built without the OCCT geometry kernel. Exit 3.
Install the library with `apt install libgmsh-dev` or correct the
`DATUM_GMSH_LIBRARY` file path or `DATUM_GMSH` executable override.

#### W0802 — FEM not converged (a stress singularity or an unresolved small face)
A quantity GREW under mesh refinement beyond its tolerance OUTSIDE the edge zones (a point-like
load, a corner sharper than a fillet but turning less than 60°, or a concentration the mesh does
not resolve): no number is reported. A peak that grows within one mesh size of a fixture's edge,
a joint edge or a sharp re-entrant edge (> 60°; for a part with a softer infill `√2 ×` the print shell
depth further — the shell / infill boundary's own corner) is no `W0802` but a `W0816` (the case is
measured; LANGUAGE.md §9.2) — unless its influence reaches beyond that zone. The message names the
quantity, both values and the location. A `max_deflection <=` obligation on such a case is still
decided when only a STRESS grew and the deflection converged (≤ 5 %): on the envelope of both mesh
levels, its detail naming both and saying no safety factor is claimed (the same rule as the
reference of a stiffness comparison); a deflection that grows is this warning. Small curved faces are already refined automatically
(about 12 elements per turn, never below `h / 4`; LANGUAGE.md §9.2), and the hint reads the exact
geometry within one refined element of the peak:
- a sharp re-entrant edge there, or only flat faces: `` … (a stress singularity): fillet the sharp
  corner or spread the load there `` — **Fix:** fillet the corner, or spread the load over a larger
  region;
- a curved face of radius `R` below `4 h` and no sharp corner: `` … on a curved face of radius
  1.400 mm the mesh did not resolve (elements of about 0.733 mm there after the automatic curvature
  refinement, h = 2.000 mm): give the load case a smaller mesh size (… e.g. 0.367 mm) … `` — **Fix:**
  pass a smaller mesh size as the last argument of `load_case` / `joint_tension`; when the face is
  below the refinement's floor the hint says so and gives the largest mesh size that reaches it
  (`` … too small for the automatic curvature refinement at this mesh size (h = 2.000 mm: its
  elements stop at 0.500 mm): give the load case a mesh size of at most 0.838 mm … ``), or enlarge
  the radius.

Exit 3.

#### W0803 — FEM resource limit (element cap / timeout)
The mesh would exceed the element cap (1,000,000 tetrahedra), or a mesh or solve exceeded its
deadline (600 s by default). Datum kills the Gmsh worker at the deadline. The native solver
cancels at computation checkpoints and waits for an active library call to return. Exit 3. **Fix:** give `load_case` a larger mesh size.

#### W0804 — FEM pipeline failure (or a numerically zero response)
gmsh could not mesh the part, the structural solver failed, a part / region did not build, or another pipeline
step failed. A region whose exact area the kernel cannot measure to a part in a million is one, too (`` … an
area could not be measured closely enough … ``): the mesh's selection could not be checked against it. Also a MEASURED case whose stresses are numerically zero (below a millionth of the
largest applied traction `|F| / area`) under a nonzero load — loads that cancel each other in a
way `E0802` cannot see, e.g. opposite forces on two coincident region solids: `` … the stress is
numerically zero … the loads cancel each other … never a measurement ``. Exit 3, never a pass.
**Fix:** check the part is ONE valid closed solid; try another mesh size; for a zero response,
give each region its net force; if it persists, report the case.

#### W0806 — a region the mesh cannot resolve
The region overlaps the part (positive exact area), but on a mesh level no surface facet was
selected in it, or the selected area is off the exact overlap by more than 50 % — the mesh is too
coarse for the region (a region narrower than about three elements already gets a local mesh
size; this is what remains). Facets are selected when their centroid or all three corners lie
inside-or-on the region. On an ASSEMBLY case this holds for the sum over the members AND for
every member's own share: a region on one member's large face and a narrow strip of another
member whose strip the mesh misses is this warning naming that member (its share of the load or
support would be silently dropped). Exit 3, at the region's `fixture(...)` / `force(...)`.
Message: `` force region `tip`: the mesh (h = 2.500 mm) selects 20.000 mm² for an exact overlap
of 100.000 mm² (off by more than 50 %) `` / `` … covers 4.000 mm² of the part but the mesh (h =
…) has no surface facet in it `` / `` force region `tip` covers 0.060 mm² of member `up` but the
mesh (h = 5.000 mm) has no surface facet in it `` + the fix. **Fix:** give `load_case` a mesh size
below about a third of the region's width (on that member), or enlarge the region (or keep it
off the member it only grazes).

#### W0805 — a FAIL on a mesh-limited bound
The measured value violates the threshold, but it is a mesh-limited bound: a quantity shrank
under refinement, so the larger base-mesh value was reported — for `max_deflection` an UPPER
bound, for `safety_factor` (computed from an upper-bound stress) a LOWER bound. Safe for a PASS,
not proof of a FAIL. Message: `` measured safety factor 1.8 is a mesh-limited LOWER bound (its
stress shrank under mesh refinement, so the larger base-mesh value was used) that violates the
required >= 2 … ``. Exit 3. **Fix:** give `load_case` a smaller mesh size so the value settles.

#### W0816 — singular edge peaks not counted in the safety factor (`simulate` / `--fem`)
A MEASURED case (single part or assembly) has stress peaks at singular edges — a fixture's edge
(an idealized all-DOF clamp), a joint edge (where a contact / tied face, a screw's tied thread
zone or a head's bearing ends) or a sharp re-entrant edge (an unfilleted step, a dovetail root)
— that GREW under mesh refinement (beyond the 10 % stress tolerance from `h` to `0.6 h`): a
singularity of the model, whose value is the mesh's, not the part's. Following the usual
engineering practice they do NOT govern `safety_factor`: it is evaluated away from them (the
edge's zone contributes its hot-spot stress — the field one to three mesh sizes away
extrapolated back to the edge; LANGUAGE.md §9.2). Each peak whose implied safety factor is below
the governing one is listed, never hidden. A warning only: the verdicts and the exit code are
unchanged. Message (on the load case):

```text
[W0816] Warning: load case `bend` (part `joint`): 1 singular edge peak not counted in the safety
factor 1.84 (it is evaluated away from them): member `low`: joint edge at (40.000, 0.000,
10.000) mm, 89.3 MPa vs 50 MPa (xy check), implies safety factor 0.56 (grew 27 % under mesh
refinement) — the stress at such an edge grows without bound as the mesh is refined, …
```

`datum simulate` also prints each peak as a note (`note: joint / bend: singular edge peak (W0816,
not counted): …`) and the status column says `N edge peak(s) W0816`; a FEM obligation's line
ends `; 1 singular edge peak not counted (W0816), the lowest implying 0.56`. **Fix:** none needed
for an idealized support or joint edge (check the real support / joint there). A sharp corner that
carries load: fillet it — the fillet's finite peak then counts (a sharp corner's real peak
depends on its actual radius, which the model does not know).

---

## 4d. Rides — the `E075x` / `W0750` band (W6b)

`tensioner(points, direction, lo, hi [, idler])` and `ride(track, path, links, phase
[, tensioner])` put a CLOSED chain of links on a closed track path (LANGUAGE.md §9.4). Three
moments report them:

- **eval / typeck** (`datum check`): `E0750` — a bad argument.
- **check** (`datum check`, and every lowering): `E0751`–`E0756` — the ride cannot be resolved,
  its loop does not close inside the tensioner travel at the BUILD phase, or a joint is out of
  its operating range there.
- **`datum simulate --motion`** (and `build` / `verify` with `--motion`): `E0757`–`E0759` over the
  whole circulation, `W0750` (exit 3) when a bound could not be certified.
- **`datum assembly`** (and every write): the chain's open assembly — `E0763` a snap onto the
  open chain blocked, `E0764` a link that cannot get into the track, `E0767` no room for the
  closing snap's stroke, `E0765` / `E0766` a threaded
  chain colliding / over-bending along the path.

#### E0750 — bad `ride` / `tensioner` argument (typeck / eval)
Wrong arity or type, a path that is not a `closed_point_path` (`` a ride's chain is a closed loop,
so its path must be CLOSED ``), fewer than 3 links, a link given twice or equal to the track, a
non-finite phase, tensioner point indices that are not distinct non-negative whole numbers or lie
past the path's last point, a zero direction, `lo > hi`, a tensioner that moves EVERY point, an
idler that is not a solid; for `wheel(part, center, axis, pitch_radius)`: a non-solid part, a
centre that is not three lengths, a zero axis, a pitch radius that is not a positive length, a
wheel that is a link or the track, the same part twice.
```
ride(track, point_path(pts, (0, 0, 1)), links, 0mm);   // [E0750] the path must be closed
```
**Fix:** `closed_point_path(...)`, ≥ 3 distinct link solids, `tensioner([i, …], (x, y, z), lo, hi)`.

#### E0751 — a ride's members are not usable (check)
A link is not its own member of the emitted assembly (or is part of the track's member), two
links are the same member, a link rides two tracks, the track solid's frame cannot be carried
into its member (it is not in the member's construction), or the tensioner's idler is not a
member / is the track, a link or the ground part; a WHEEL that is not its own member (or is the
ground part), a pitch radius below half the chain pitch, or a pitch circle the path does not meet
(`` the wheel's pitch circle (radius 22 mm about its axis) does not meet the ride's path: the
nearest path point is 3.837 mm off the circle ``).
**Fix:** `emit assembly(track, idler, ..links)` with every link its own member; pass the track
part (or a feature it is built from) as the ride's first argument; the idler is its own part with
a seat connector.

#### E0752 — consecutive links are not joined by exactly one retained joint (check)
Every consecutive pair of the ride's links — and the last link back to the first — must share
exactly ONE `joint(...)` (§9.3). Also fires for a joint between two links of the ride that are
not consecutive in the list (the list is not in chain order). Message: `` links 3 and 4 (b3 / a4)
are consecutive in this ride but not joined ``.
**Fix:** list the links in chain order and join each neighbour pair once (`joint(socket, ball)`).

#### E0753 — a link's joint centres do not make a link (check)
A link's two joint centres (its rear and front joints) coincide, lie along the link's own `+Z`
(no up: the link is not modelled upright), or are a different distance apart than link 0's —
every link of a ride has the same PITCH. Message: `` link 5 (b5) has its joint centres 25.5 mm
apart but link 0 has 26 mm ``.
**Fix:** place both joint features of every link one pitch apart, side by side, on a link
modelled upright on its `+Z`.

#### E0754 — the ride's path or chain cannot be solved (check)
The track path is degenerate for a chain (a cusp, the path running along `up`, an `up` blend that
collapses, too complex), the pitch exceeds the loop, or placing a joint does not converge.
**Fix:** as the message says — smooth the path, give per-point `up`s on a climb, shorten the
pitch.

#### E0755 — the loop cannot close inside the tensioner travel (check; plan OV5)
At the build phase no tensioner travel `t ∈ [lo, hi]` makes the last link's front joint land on
link 0's rear joint. The message gives the best residual and its `t`, and the residual at both
ends of the travel (`> 0`: the chain is too LONG for the track, `< 0`: too SHORT), e.g. `` the
chain loop cannot close inside the tensioner travel at the build phase (-4 mm..4 mm): best
residual 21.6 mm at t = 4 mm … the chain is too LONG for the track even at the tensioner's
extreme ``.
**Fix:** remove / add a link, lengthen / shorten the track, or extend the tensioner travel.

#### E0756 — a joint is outside its operating range at the build phase (check)
With the chain closed at the build phase, the relative rotation of a joint between consecutive
links — measured in the JOINT's own frame: a ball's tilt / twist, a hinge's turn / off-axis bend
(a hinge only allows its pin's play off its axis) — lies outside the joint's operating range.
Message names the link pair, the DOF, the angle and the range.
**Fix:** widen the joint's range (if its proofs still hold), shorten the pitch, or ease the bend.

#### E0757 — a joint leaves its operating range during the circulation (`simulate --motion`)
Over the complete circulation (or the proven pattern period) a SAMPLED joint angle lies outside
its range — e.g. only when a joint passes a tight bend or a bump that the build phase straddles.
Message: `` the joint between links 3 and 4 (b3 / a4) reaches tilt 21.4° at phase 93.1 mm of the
circulation, outside its operating range (tilt ≤ 15°) ``.
**Fix:** as for `E0756` — at the place the phase names.

#### E0758 — the loop cannot close somewhere in the circulation (`simulate --motion`)
At some phase of the circulation no tensioner travel closes the loop (the polygon effect needs
more travel than `[lo, hi]`), the closure jumps (a joint switching branches), the motion is
irregular (a link at 90° to the track — the chain would jam) or the span is not a period. The
message names the phase and the best residual.
**Fix:** extend the tensioner travel, ease the track, or change the pitch.

#### E0759 — a body collides at some phase (`simulate --motion`)
A moving body — a link, or a part a link or the idler carries — touches or overlaps the track /
structure or another (non-neighbouring) link at a SAMPLED phase of the circulation, e.g. a paddle
that passes a post only when its link reaches it, or a WHEEL whose teeth hit the links (a wrong
tooth count; a pitch radius that turns it at the wrong rate — the message then adds `` a wheel
must MESH the chain: its pitch radius (…) is the radius the path wraps it at, and its teeth sit
one tooth angle apart, 2·asin(pitch / 2R) = 60° ``). Message: `` a0 hits track at phase 160.4 mm
of the circulation (distance 0 mm) ``.
A DESIGNED CONTACT — the tensioner's idler (or a wheel) against the part its seat connector
joins it to — is checked by its interference volume instead (they touch by design and slide /
turn against each other): more than 0.001 mm³ of overlap at a sample (the kernel's round-off for
bodies that only touch — the check is on the nominal geometry, and the print tolerance is no
licence for a rub: 1 mm³ is a Ø14 post pressed 0.1 mm into a stop) is `E0759` (`` post runs into
track at phase 12.3 mm … the part slides (tensioner) / turns (wheel) on its seat and meets the
rest of its support there ``). Those samples are at most 0.05 mm of sliding (0.5 mm of turning)
apart, like the insertion sweep — a feature thinner than that could slip between them.
**Fix:** move the obstacle out of the swept path or reshape the part; give a sliding idler room
for its whole travel.

#### E0760 — a connector between parts that move differently along the ride (check)
Two members joined by a connector (other than the ride's own and the joints between consecutive
links) MOVE DIFFERENTLY as the chain runs — two links glued together, a paddle glued to two
links, a link bolted to the track. The connector agrees at the build phase only; everywhere else
it would stop the chain (review W6-2). Exempt: the ONE slide seat of the tensioner's idler and
the ONE bearing of each wheel — the single connector each has to what carries it (their designed
sliding / turning contact, checked along the motion — `E0759`); what hangs on a wheel (a crank
arm) turns with it, whatever the connectors' argument order, and a part attached between the
frame and a wheel is frame. A wheel or the idler held by TWO connectors to the structure is
locked (it would jam the chain), one held by none floats: both `E0760` too. Messages: `` a0
(moving with link 0) and b1 (moving with link 1) are joined by a adhesive bond connector, but
they move differently as the chain runs `` / `` the wheel rl is held by 2 connectors (…): a
wheel turns on exactly ONE connector to the structure (or to the tensioner's idler) — its
BEARING; the others LOCK it … ``.
**Fix:** join neighbouring links only by their joints; fix a part to ONE link (or to the track);
give a wheel / the idler exactly one connector to the structure and attach everything else to
the wheel itself or to the structure.

#### E0762 — not enough slack to close the chain (check)
A ride's chain is snapped together open and shut by ONE snap (joint 0, between the last link
and link 0) with the tensioner at the slack end of its travel. There the chain is longer than
the loop by the SLACK; the closing joint's mover must be lifted out by its insertion stroke (lip
top + ball / pin radius) — the slack must be at least that. Message: `` … there (t = -4 mm) the
chain is only 8.33 mm longer than the loop — less than that joint's insertion stroke of 9.378 mm …
extend the tensioner's travel toward the slack end (to about t = -4.6 mm) ``.
**Fix:** a longer travel toward the slack end (or a ride without a closing snap problem: a
smaller ball, a shallower socket).

#### E0763 — a link cannot be snapped onto the open chain (`datum assembly`, before writes)
In the straight open layout (every joint neutral), the new link's straight approach along its
joint's axis onto the free end collides with the chain beyond the snap's certified
interference region.
**Fix:** give the links room around their joints (the neighbour's bar over the socket), or a
different joint orientation.

#### E0764 — a link cannot be laid / dropped / put into the track (`datum assembly`, before writes)
By the ride's assembly argument: a link (with the parts it carries) lowered along its own `up`
into its final place (the default), or along the declared `drop_in(direction)`, collides with
the structure (a channel lip, a roof, a post, a wheel) on the way in — the default's message
points at `thread_from(entry)` for an enclosed channel; or, THREADED (`thread_from(entry [,
direction])`), the head-most link of a kind put in at the entry station (its rear joint there,
along the declared direction or its `up`) collides: the channel is not open at the entry.
**Fix:** open the channel from above / that side, thread an enclosed channel
(`thread_from(entry)`), or put the entry where the channel is open.

#### E0765 — a threaded link collides along the path (`datum assembly`, before writes)
`thread_from(entry)`: the open chain is pulled along the path from the entry, head first, until
the head is back at the entry, the tensioner held at its slack end; a link (the head-most of its
kind — or every link when a wheel is not symmetric under one tooth) or a part it carries comes
into contact with the structure (the track, a roof, the idler, a wheel turning with the chain)
somewhere on the way — certified between samples like the motion check's clearance (run once
every entry is clear: a blocked entry is `E0764` first). Where the open chain follows the
fixed path, its proof against static structure can reuse the circulation. A collision detected
during circulation is `E0759`. Message:
`` threaded along the path from the entry (s = 200 mm, tensioner at -6 mm), link 7's b7 runs
into cover (joint 0 at phase 59.921 mm) … ``.
**Fix:** give the links room in the channel (lower the links, raise the roof), or thread from
another entry.

#### E0766 — a joint out of its range while threaded (`datum assembly`, before writes)
The open chain on the path with the tensioner at its slack end bends a joint (every joint but
the chain's two free ends) past its operating range somewhere along the threading (certified,
like `E0757`).
**Fix:** a wider joint range, a shorter pitch, or an easier bend (a larger radius near the
tensioner).

#### E0767 — no room to close the chain (`datum assembly`, before writes)
The chain is shut by ONE snap (joint 0) at the closing station — the threading entry when the
chain is threaded, else the build phase — with the tensioner at its slack end. The slack gives
the mover its insertion stroke (`E0762`); this is the ROOM for it: the chain closed there, the
closing joint's mover (with the parts it carries) swept back along the receiver's snap axis by
the stroke (lip top + ball / pin radius) collides with the structure (a roof, a lip) or with
the chain (the receiver carved by the snap's certified region; the mover's other joint partner
is left out — that joint tilts as the end is lifted). Message: `` closing the chain at s = 93 mm
(the tensioner at its slack end), joint 0's mover (link 7) cannot rise its 9.378 mm insertion
stroke along the snap axis: it runs into cover … ``.
**Fix:** leave room above the closing station (an opening in the roof there), or close the chain
where the channel is open (thread from such an entry).

#### E0761 — more than one ride (check)
The motion check moves one chain at a time: a second `ride(...)` would see the first chain's
links as fixed structure (and vice versa), so a design has at most one ride for now.
**Fix:** one `ride(...)` per design (several chains on one structure are not supported yet).

#### W0750 — a motion bound could not be certified (`simulate --motion` / a chain's assembly; INDETERMINATE)
Every sample is inside its limits but the certified bound between samples is not (refinement
capped), the tensioner's certified closing-travel envelope reaches past an end of its travel
between samples (the loop might not close there — the verdict is INDETERMINATE, exit 3; a sample
past it would have been `E0758`), or a
clearance could not be measured / certified (no kernel, a pair closer than the motion bounds
resolve); or, at `datum assembly`, a step of a ride chain's assembly (a snap path, a lay-in /
entry, a threaded clearance or joint range) could not be shown. A threaded ride also needs
the circulation to certify at least 0.0002 mm of clearance between each link body and static
structure. A smaller or unmeasured margin blocks `assembly` and geometry writes with exit 3.
The diagnostic reports the margin. With `--allow-indeterminate`, the command can write and still exits 3.
**Fix:** usually more margin (a wider range, more clearance, more travel); with no kernel, run in
an OCCT build.

## 4e. Parametric tracking — the `E09xx` band (parametric export)

A PARAMETRIC compile (`datum_core::param::compile_parametric`, the engine of the
parametric CAD export, `datum export --target`) runs one part function AS THE BUILD RUNS IT —
`fn main`'s emitted deliverable through `main` itself (its `process` settings block, the emitted
call's arguments as the parameters' values; with several emits of the function, the first); a
function `main` does not emit directly, pinned as `datum configure` pins it, with the build's
process; `--set` overriding either — and records, for every number, the expression over the
parameters it is (`Design::param`). Its usage errors are the `datum configure` codes: `E0473` (no
such part function), `E0475` (a parameter that is not a number of a named dimension), `E0477` (a
pinned value that names no parameter, has the wrong dimension or is not finite) and `E0478` (a
required parameter with no value) — see §6. An ordinary compile (`check` / `build` / …) never
tracks and never reports an `E09xx` code.

#### E0901 — parametric expression too large
Tracking the design's numbers over its parameters needed more than **100000** expression nodes,
or recorded more than **100000** parameter-dependent decisions (guards). Every node and guard
also costs one step of evaluation fuel, so a runaway is bounded either way; this cap keeps the
parametric record itself small. Typical cause: a large comprehension whose every element is a
fresh expression of a parameter.
```datum
fn probe(w: Length = 1mm) -> Count {
    let xs = [w + i * 1mm for i in 0..90000];   // [E0901] two nodes per element
    return len(xs);
}
```
**Fix:** compute the repeated values from fewer parameter-dependent terms (build the list from
constants and add the parameter once where the list is used), or use fewer elements.

### The perturbation check (`datum_core::param::check_bindings`)

Every geometry-defining number of the IR (a shape's dimensions, a profile's points, a path's
spine, a gear mesh's module, a located interface's frame, …) is BOUND to its tracking: an
expression over the parameters, a constant, or untracked. The check re-runs the evaluator with
each free parameter moved by a small step that keeps every decision of the run, and holds each
binding against the re-run.

#### W0901 — a value depends on a parameter but is not expressible (warning)
A number moved when parameter `p` moved, but no expression over the parameters records how: the
builtin that stored it DERIVES it (a `center_distance` placement, an `atan2` / `hypot` result, a
printed thread's or a joint's sized features, a located interface's mate frame read from its
locator, a panel mount's panel thickness), or it was computed from such a value. A parametric
export can only carry it as a FROZEN number (right at the checked parameter values, stale once
`p` changes). ONE warning per IR object (a shape, a profile, a path, an interface, a connector, a
standard part): a located interface whose mate frame follows parameters is one warning listing
its frozen fields, grouped by the parameters they depend on — the full per-number list stays in
the perturbation check's `DependencyReport::frozen` (and the model's fixed numbers). Messages:
``value translate #2 dx (= 48mm) depends on parameter `m` but is not expressible: …`` (one
field); ``5 values of interface #0 depend on parameters `h`, `a` but are not expressible: frame
origin z (= 5mm) on `h`; frame rotation [1][1] (= 0.866), … on `a` — …`` (several).
```datum
fn main() { process fdm; emit probe(); }
fn probe(w: Length = 30mm) -> Solid {
    let diag = hypot(w, 40mm);                // derived: no expression records it
    return box(diag, 10mm, 5mm);              // [W0901] the box's dx
}
```
(`datum export probe.datum --target fusion -o out` warns ``value box #0 dx (= 50mm) depends on
parameter `w` but is not expressible: …`` and writes the box at 50 mm.)
**Fix:** none needed to build. To keep the value parametric, compute it in the source from the
parameters (`sqrt(w * w + 40mm * 40mm)` instead of `hypot(w, 40mm)`, `sin` / `cos` / `sqrt`
instead of `atan2`, a gear pair's `m * (17 + 31) / 2` instead of `center_distance`).

#### E0902 — a parametric expression did not predict the re-run (internal error)
A number's recorded expression, evaluated with parameter `p` moved, differs from what the
evaluator computed there (beyond `1e-9` relative). The tracker must never record a wrong
expression, so this is a compiler bug, never a source error. **Fix:** report it with the source.

#### E0903 — an IR number without exactly one parametric binding (internal error)
An IR number has no binding, is bound twice, or a binding names a number the IR does not hold —
a builtin did not record what it stored. A compiler bug, never a source error. **Fix:** report it
with the source.

### The lowering to the parametric model (`datum_param::lower`)

The parametric export LOWERS a checked parametric compile to the target-neutral parametric
model (`docs/targets/MODEL.md`): the part function's parameters become the model's, every IR
number its expression, every shape the features of the same meaning. What cannot follow the
parameters is stated, never dropped.

#### W0910 — a subtree is exported as a frozen body (warning)
A shape (and everything it is built from) has no parametric feature form — a gear, an imported
solid, a `pocket_to_fit`, an insertion bevel or channel, a joint's generated geometry, or a
construct the target cannot express — so it is exported as its EXACT geometry at export (a
frozen B-rep body). It does not follow the named parameters: changing one in the target CAD
program leaves the body as it was. Message: ``gear #4 is exported as a FROZEN body (its exact
geometry at export): it does not follow parameters `m`, `w` — a change of them needs a
re-export``. **Fix:** none needed to export. Re-export after changing those parameters, or build
the shape from parametric constructs (boxes, profiles, extrudes, cuts …).

A text says the same of its letters: no expression drives them, whatever they are made from (a
number printed by `label`, the height, the stroke). Where the text stands and how deep it is follow
the parameters. Message: ``the text "Ø8mm" is exported with the letters it has now: they do not follow
parameter `d` — a change of it needs a re-export``. It comes also where rounding hides a small change
(`label(d / 25.4mm, "in")`). A text in the letters of a font file, or whose letters touch, is a frozen
body.

A number made from a `text_width` is held at its value in the same way, because it measures the same
letters: ``value box #0 dx (= 26.9mm) holds the width of a text with the letters it has now: it does not
follow parameter `d` — a change of it needs a re-export``. A width that only a `require` compares is no
number of the part: the condition is exported with the width the letters have there, which is right as
long as they are the same (`W0912` where nothing else says that a parameter changes the text).

Every installed spring element always emits `W0910`: a purchased spring of any form
(compression, extension, torsion, disc, wave, O-ring), a separate printed coil and a
living-hinge web are each frozen at their operating pose (length, angle or squeeze) and
seat pose, and a printed host whose integral leaf is deflected is frozen as one exact
body. The Fusion parameter script requires the free parameters to stay at their export
values while the model contains such a frozen spring body. Re-export with `--set` to
change those values.

#### W0911 — a derived parameter is not expressible (warning)
A parameter's default formula reads other parameters but is computed by something no expression
records (an `atan2`, a builtin's derived value). The exported model has no such parameter; the
numbers computed from it are held at their values at export (each a `W0901`). **Fix:** compute
the default from the parameters with `+ - * /`, `sin` / `cos` / `tan` / `asin` / `acos` /
`sqrt` / `min` / `max`, or give it a value (`--set`): it is then a parameter of its own. A formula
that reads no parameter (`five() + 2mm`, the `text_width` of a fixed text) makes one of its own too.

#### W0912 — decisions the model cannot check (warning)
An `if`, a range bound, an index or a `require` / `ensure` was decided by a value no expression
over the parameters records. The exported model describes the design only where those
decisions stay the same, and cannot test that at another parameter point: a change that flips
one needs a re-export. **Fix:** decide on values computed from the parameters with tracked
operations (see `W0911`).

A condition on the `text_width` of a text is exported, with the width at export: the letters stay the
same there. Where a parameter changes the text, its `W0910` says so. Only when no such text is on the part
(and no size is made from it), nothing would say that the condition is an old one: ``a condition compares
the width of a text, which is fixed at the export: it does not follow parameter `d` — a change of it needs
a re-export``.

#### W0913 — a feature is exported in its form at export (warning)
The lowering holds a FEATURE as it is at the export values although it depends on a parameter:
a `cut_opt` whose tool misses the base (datum keeps the base unchanged, `W0491`; the cut is not
exported, so moving the tool onto the base in the target cuts nothing), an `offset_profile` by
zero (not applied, so a nonzero offset in the target changes nothing), a `regular_profile`'s
side count (built in: it fixes how many vertices the outline has). Each is a fixed number of
the model, stated in the script's header. Message: ``cut_opt #3 is exported in its form at
export although it depends on parameter `off`: its tool misses the base at export, so it is not
applied (a change that makes it reach the base needs a re-export)``. **Fix:** none needed to
export; re-export after changing those parameters, or build the feature unconditionally (`cut`
with a tool that reaches the base).

#### W0914 — a printed thread is exported without Fusion's thread feature (warning)
Without `--printed-threads` the Fusion export turns every printed thread into its plain cylinder
(a screw, on `d`) or bore (a hole, on `D1`) with Fusion's own ISO thread feature on it (LANGUAGE.md
§11.4). A thread the lowering cannot place in its part — under a `mirror` (a mirrored right-hand
thread is left-hand, which an ISO metric thread feature is not), or past the placement walk's
budget — keeps its plain cylinder / bore with no thread feature. Message: ``this printed M6 x 1
thread is exported as its plain bore without a thread feature: it lies under a `mirror` …``.
**Fix:** build the mirrored part's thread after the mirror (call the builder in the mirrored
frame), or export with `--printed-threads` to get the printed thread solid.

#### E0910 — internal error in the parametric lowering
The lowering could not carry an expression or a binding over into the model, or produced a model
that breaks one of its rules. A compiler bug, never a source error. **Fix:** report it with the
source.

### The parametric export of a deliverable (`datum export <PATH> --target fusion`)

The export lowers the part function's returned solid or part (`--fn`, else the first `emit` of
`fn main`), run as the build runs it (above; `--set` overrides a value) and held against datum's
own build at the same values (`E0924`), into the model's component tree: one
component per distinct part (`datum export`'s distinct-print rule plus equal parametric
bindings), identical copies its occurrences at the SOLVED poses `datum assembly -o` writes,
nested `br/a` sub-assemblies, fasteners and panel nuts placed and named like the assembled STEP's,
every occurrence placed by a JOINT (the connector that placed it in datum's solve, its frames as
expressions — `docs/targets/JOINTS.md`), the other connectors as data. The joint proofs and the obligations run on the EXPORTED design before
anything is lowered or written (a FAIL → exit 1, INDETERMINATE → exit 3, nothing written). Its
other usage codes are `datum configure`'s (`E0473`, `E0475`, `E0477`, `E0478`, §6) and the
per-part export's (`E0508`, `E0509`, `E0510`, §6b) — exit 2 / 2 / 1 as there. Before anything is
lowered or written the export also runs datum's OWN geometry build of every deliverable at the
exported values (the lowering `datum build` runs) — with `--part`, of the parts it covers, after
the name is resolved (a bogus name is `E0923`, exit 2, before any geometry is built): a value the
compile accepts but the kernel cannot build (`--set width=0mm` on a box → `E0422`) is that
build's error, exit 1, nothing written.

The written scripts carry the design's CONDITIONS on the parameters (its `require` / `ensure`
predicates, `if` decisions and range bounds — every guard of the model a parameter Fusion can
move reaches) as a table of Fusion expressions over the LIVE Fusion parameters the geometry
follows (a derived parameter as itself, so a direct edit of it is checked too): the build
script checks them after its recompute; the parameters script (`<design>.fusion.params.ts`)
checks them with ALL the new values substituted together (a value or a derived parameter that
refers to another parameter sees its new value) BEFORE it assigns any, and again after its
recompute — a value that decides one otherwise than at export changes nothing and names the
condition (re-export from datum at those values); a failure after the assignment (the
recompute's health or a condition) puts every parameter back to its previous expression and
recomputes before it fails. Two sides within datum's tolerance band (`1e-6 · max(|a|, |b|, 1)`,
absolute when either side is a count) are a TIE: `==` holds and an order keeps the outcome
recorded at export (Fusion's centimetre floats cannot decide `1 + 2 <= 3` mm as datum did);
only a clear difference flips a condition. The build script also stamps the design with the
export's IDENTITY (the file stem, the scope — the assembly, or the `--part` component by its
unsanitized name — and a content hash of the model and scope); the parameters script refuses
any other design, and assigns nothing unless every parameter it sets exists. A split export's
data scripts each store a mark with that identity and their index / count, and the main script
checks every one before it stamps or builds anything (data an older export stored under the
same body names is refused). Every written file starts with the export's MARK line, `// datum
export <stem> <hash of the rest>`: a re-export into the same `-o` removes an earlier export's
files of the same stem it no longer writes (`<design>.fusion.params.ts`, a data script
`<design>.fusion.data-NN.ts`) in the same transaction — only a file whose mark is intact (it
wrote it, nobody edited it since); a file merely NAMED like one (yours, a hand-edited
parameters script, one from before the mark) is kept and reported (`note: kept …`). Nothing
else is touched.

#### W0920 — an assembly pose depends on a parameter but its joint does not follow it (warning)
Every occurrence is placed by a JOINT (`docs/targets/JOINTS.md`): the connector that placed it in
datum's solve, its two mate frames and its motion as expressions. The export re-runs the design
with every free parameter moved (the perturbation check's step), re-solves the assembly and
compares each occurrence's pose there with the pose its joints give: this occurrence (a member, a
fastener or a panel nut) does not follow — a frame or a motion of its joint is computed or
measured, not an expression (a fastener's seat measured on the clamped part, a panel nut's top, a
mechanism driver `at`, a loop solved by the mechanism solver, a ride's chain, a locator moved by an
untracked value). It is exported at its pose at export relative to its joint's base; the model
records it as a fixed number (`FixedNumber`), the target states it. Message: ``the pose of `nut`
depends on parameter `nut_t` but its joint does not follow it (…): it is exported at its solved
pose at export relative to `block` — a change of it does not move it like datum: re-export``.
**Fix:** none needed to export; re-export after changing those parameters, or compute the frame
from the parameters (a locator built by `move` / `rotate` of tracked numbers follows them).

#### W0921 — a component is frozen because the target cannot build it (warning)
The target reported constructs of this component it cannot build (`EmitError::Unsupported`: a
mirror across a non-axis plane in Fusion, …); the export lowered the component again as ONE exact
frozen body and emitted again — nothing is dropped, but the component follows no parameter.
Message: ``component `bracket` is exported as ONE frozen body (its exact geometry at export): the
fusion target cannot build bracket/mirror_2 (mirror): …``. **Fix:** none needed; express the part
with constructs the target supports (the capability table in `docs/targets/MODEL.md`).

#### W0922 — a condition on the parameters Fusion cannot check (warning)
A guard of the model (a `require` / `ensure`, an `if` decision, a range bound) that a parameter
Fusion can move reaches cannot be written as a Fusion check: its sides have a dimension Fusion
has no unit for (a torque, a stiffness, …) or an expression too long to print. The scripts
check every other condition; this one is stated in their headers as NOT checked. A parameter
change in Fusion that decides it otherwise builds geometry datum would not build. Message:
``the design's condition `require: w * 2N > 10N·mm` (no Fusion unit for a Torque) is not checked
in Fusion: …``, its caret on the `require` / `if` that decided it. **Fix:** none needed to export; check such values in datum and re-export, or
state the condition over lengths / angles / counts (`require(w > 5mm)`).

#### W0923 — a script is larger than one Fusion call (warning)
A written file is larger than one `MCP.ExecuteTypeScript` call carries (~30 KB, or
`DATUM_FUSION_CALL_BYTES`): a script with no frozen data to move out, a split main script that
is still over the limit, or a parameters script. It is written, but may not run as one call. (A
`….resume.ts` of a documents export is no call: `datum fusion-push` cuts it.)
Message: ``` `glued_assembly.fusion.ts` is 34403 bytes, more than one Fusion MCP call carries
(30000 bytes; `DATUM_FUSION_CALL_BYTES`): … ```. **Fix:** none needed to export; run the script
another way (a larger transport limit) or export parts of the design (`--part`).

#### E0920 — `--strict`: the export is not fully parametric
`--strict` refuses an export with any FALLBACK — a frozen number (`W0901`), a frozen body that does
not follow its parameters (`W0910`), a derived parameter (`W0911`) or a decision (`W0912`) no
expression records, a feature exported in its form at export (`W0913`: a dropped `cut_opt`, …), a
pose its joint does not follow (`W0920`), a component the target could not build (`W0921`), a
condition Fusion cannot check (`W0922`), a file over the size of one call (`W0923`), a loop the
joints keep closed only in a target that solves loops (`W0940`), a freedom exported rigid (`W0941`), or a STRUCTURAL parameter
(built in at export). The message lists every
one; nothing is written, exit 1. **Fix:** remove the fallbacks (each warning names its fix), or
export without `--strict`.

#### E0921 — an assembly pose cannot be derived
A member has no connector path to ground (no solved pose), or a fastener / panel nut cannot be
placed (its mate frame or the clamped part's extent cannot be derived) — the cases `datum assembly
-o` refuses with `E0503` / `E0504` / `E0507`. Nothing is written, exit 1. **Fix:** connect the
member (`datum assembly` names the loose part); see `E0503` – `E0507`.

#### E0922 — the target cannot build the exported model
The target refused the model even after freezing every component it reported (a construct outside
any component — an occurrence, a parameter — it cannot build), the model broke one of the target's
rules (an internal error), or its parameters script could not be written. Nothing is written, exit
1. **Fix:** the message names the construct; report an internal error with the source.

#### W0940 — a connector closes a loop that moves; it is a LOOP joint (warning)
A connector that closes a loop of the connector graph (datum's solve reaches its second part by
another path first: a parallelogram's fourth pivot, a second bearing) places nothing: the
export's PLACING joints form a tree. Where the loop holds a FREE motion (a revolute / slider / …
joint on it, or the connector's own intended freedom), the connector is exported as a LOOP joint
(`ParamModel::loop_joints`, docs/targets/JOINTS.md §1, §6) at datum's solved pose: Fusion
creates it and closes the loop when the mechanism moves (measured: the Verschalung's 16
parallelograms follow the yoke's slider to 5e-8 mm); a target that does not solve loops opens it.
A loop of rigid joints (the second bolt of a plate) is not reported: nothing in it moves. A loop
joint between two members a placing joint already connects is left out (Fusion refuses a second
joint on a pair). Message: ``the `pivot` connector between `k2` and `koppel` closes a loop that
moves (revolute joints): it places no part — the target's placing joints form a tree — and is
exported as a LOOP joint at its solved pose; a target that does not solve loops opens the loop
when it moves``. **Fix:** none needed; check the moved mechanism with `--motion name=value`
(docs/targets/JOINTS.md §6).

#### W0941 — a connector's freedom has no joint kind (warning)
The connector leaves a motion free on purpose (`Connector::intended_free`) that no joint kind of the
model expresses — rigid, revolute, slider, cylindrical, planar, ball — e.g. two translations
without the turn, or a turn and a travel about different axes, or a `rail_along`'s travel along its
path (no target joint follows a path). The connector is exported as a RIGID joint at its
pose. Message: ``the `connect` connector between `a` and `b` leaves a motion
free that no joint kind expresses (free: Tx Ty): it is exported as a RIGID joint at its pose``.
**Fix:** none needed to export; declare freedoms one joint kind holds (a turn, a travel, both about
one axis, a plane's two travels and its turn, three turns).

#### E0923 — `--part` names no component
`--part <name>` must name a component of the exported model (`datum export --target` lists them:
``component `plate` (made): …``; a sub-assembly `br` is one) or a member (`br/a`, whose component
is emitted). It is resolved before datum's geometry build, so a bogus name is this usage error
even at values the kernel refuses. Exit 2. **Fix:** pass one of the listed names.

#### E0924 — the parametric compile does not build what datum builds
Before anything is lowered or written, the parametric compile's design is held against datum's
OWN build at the same values, computed without the parametric machinery: for `fn main`'s emitted
deliverable the ordinary compile (`datum build` / `datum export`), with `--set` the same build
with those values as overrides of the exported call; for a function `main` does not emit, the
same direct run untracked. Compared: the deliverable root, the IR structure (every shape,
profile, path, interface, connector, standard part and part), every IR number bit for bit, the
manufacturing record (the build default process, its settings block, every part's assignments)
and the member names. The FIRST difference is the error — it names the object or the number and
the likely cause — and nothing is written, exit 1. Message: ``the parametric export of `plate`
does not build what datum builds: box #0 dx is 60mm in the export but 80mm in datum's build —
likely cause: it follows parameter `w` = 60mm, which the export binds otherwise than datum's
build (the emitted call's argument, a `--set`); nothing is written``. When datum's build itself
does not evaluate at the `--set` values, its errors come first. **Fix:** a cause naming a
parameter or `fn main`'s settings is an export that runs the design otherwise than `datum
build` — report it with the source (as any other cause: an internal error).

#### E0925 — `datum fusion-push` could not run the export in Fusion
`datum fusion-push <design>.fusion.ts` sends a `datum export --target fusion` export's scripts
(the data and stage scripts the main script's header lists, then the main script) to cloud Fusion
over the Fusion MCP server, and with `--project` saves the result. It stops at the first problem,
exit 1, with one line naming it: the file is no export script (its first line is not the
`// datum export` mark) or a listed script is missing or cannot be read (every one is read
before Fusion is reached), or the next export was written there while they were read (`the export was
written anew while it was read; push again`); no login (`DATUM_FUSION_TOKEN` unset) or
the server refused it (HTTP 401 / 403: expired, or for another server); the server answered
another HTTP error or no reply; a tool call failed; a script reported a failure in Fusion (its
error and logs are printed — `Ran out of stack space trying to match the regular expression` at
stage `transport` is a script over the Fusion MCP's ~30 KB per call: re-export with the default
`DATUM_FUSION_CALL_BYTES`); the project could not be found or created; the engine start stayed
queued for 15 minutes (`the Fusion engine start is still queued after 15 minutes …`: no engine
became free — run it again later); a parameter-check script whose placeholder is no string
literal of its own (`` … its placeholder `@datum-parameters-doc@` is not a string literal of its
own — re-export with this datum ``, before any step runs). `--start-at <k>` (with
`--session`) resumes a single export at the `k`-th script after a failure (a documents export:
run the same command again with `--folder` / `--into` — it skips what is up to date); `--only <part>` (repeatable) builds and
saves only those parts of a documents export, and no assembly; `--only` on another export, or
naming no part of it, is this error. `--dry-run` where it would write is this error, refused
before Fusion is reached: on a single-document export (`--dry-run prints the plan of a documents
export's update …`: it would be built and saved) and with `--checks-only` (`--dry-run goes
without --checks-only …`: the checks save versions). A parameter-check step that fails after
its parameter's `set` took effect first runs that parameter's `reset` and `back` steps
(best-effort); the message ends either `… the documents were set back to the exported values …`
or `` … these documents may still hold c.tb=4mm (…): `<name> parameters`, `<part>` — set them
back with the same command and `--checks-only --start-at <k>` ``. A session the command started is
stopped again unless `--keep-session`. **Fix:** the one the message names; a fresh token for an
expired login.

#### E0926 — the Fusion build does not match datum's geometry
`datum fusion-push` ran an export's scripts and Fusion built them, but a part is not what datum
builds: every build script ends with the datum check (docs/targets/FUSION.md §12) — each part's
bodies against datum's own exact build of it, recorded at export, to a SURFACE TOLERANCE of
1e-4 mm (solids equal; tight box to 1e-4 mm; volume within 1e-4 mm × area; area within 1e-4 mm ×
the surface's turning — the bounds a surface within 1e-4 mm of datum's satisfies, in Fusion's
Y-up frame) — every joint origin a part script puts on its geometry must be datum's joint frame
to 1e-4 mm (`joint origin … is not datum's frame`, `no circular edge / planar face at …`), every
DOCUMENTS assembly checks after the recompute that each occurrence — placed by its joints — is
where datum's solved pose puts it (its transform to 1e-4 mm, rotation entries to 1e-6, and its
box along the pose's axes to 1e-4 mm), and every MOTION script that, with its driving joints
moved, each occurrence is where datum's solve at that parameter value puts it. A difference
stops the run, exit 1, and nothing more of that part or assembly is saved — with `--keep-going`
a part that differs is saved anyway (left as it is where the folder holds that very build already), the
run goes on, and it ends with this code naming every such part (`… part(s) do not match datum's
geometry (saved anyway, --keep-going): <parts>`).
Message: ``fusion-push: `<script>` failed in Fusion: … datum check: part joch does not match
datum's geometry: 42 solid(s) in 42 bodies, datum built 1; volume … mm3, datum … mm3 (within …)
— its bodies: joch (…), box_877 (1) (…), …``. **Fix:** the export (or Fusion) built other
geometry than datum — a writer bug: report it with the message; the extra bodies' names point to
the construct. A motion mismatch names the occurrences that did not follow: a loop Fusion did not
close (docs/targets/JOINTS.md §6).

#### E0927 — a motion check cannot be stated
`datum export --target fusion --motion <param>=<value>` re-plans the deliverable at that value to
check the exported mechanism against datum's own solve there (docs/targets/JOINTS.md §6), but
datum's plan at that value has another structure (other parts, another component tree) or does
not solve. Nothing is written, exit 1. Message: `` the motion check at `hub = 9mm` cannot be
stated: datum's plan there is another structure (or fails) — pick a value inside the mechanism's
range ``. **Fix:** pick a value inside the driving joint's range (`slide(…, lo, hi, at)`), where the
design builds the same parts.

#### E0928 — `fusion-push` would save over a document datum did not make
Before saving into an existing folder (`--folder`, or a single document into a `--project`'s root
folder), `datum fusion-push` opens every document of that folder named like one it would save (a
part, the assembly, `<name> parameters`) and checks for datum's stamp (the design attribute
`datum` / `export` or `datum` / `parameters`). A document without it is someone else's: the push
stops before saving anything, exit 1. Message: `` name taken: the target folder already holds a
document not made by datum: `3-BS-A-2001_Kopf` … ``. **Fix:** rename or move that document in
Fusion, or push into another folder (a push without `--folder` makes a new one).

#### E0929 — `fusion-push` will not update the folder as it is
`datum fusion-push` of a documents export into an EXISTING folder (`--folder <id>` / `--into
<name>`, docs/targets/FUSION.md §14) first reads every document there and plans what to do; it
refuses before changing anything (exit 1) when:
- a document datum saved was EDITED in Fusion since: its signature now — its timeline items, its
  user and model parameters' expressions, its counts — is not the one datum stamped when it saved
  it (`` `kopf` was edited in Fusion since datum saved it (its timeline or parameters differ) … ``).
  datum never overwrites someone's work silently;
- two documents carry the same datum identity (`` 2 documents carry the datum identity
  `name:lib/m.datum:kopf_t:teil` … ``: a copy made in Fusion), or several documents of an older
  export could be the same part (`` 2 documents of an older datum export could be `kopf` … ``);
- a NEW part's name is that of a datum document of another part (one the design no longer has);
- a wanted name is that of a document of ANOTHER datum export (`` `rig` is the name of a
  document of another datum export (`zeug.fusion`, in `/`) … ``): only documents that provably
  belong to this export — the same tree scope, or an export stamp (`datum` / `export`, `datum` /
  `parameters`) naming this export — are ever matched; another export's, flat-pushed or
  tree-pushed, is never matched, renamed or rebuilt (docs/targets/FUSION.md §14.2), also not with
  `--force`;
- a datum document carries a wanted identity or name but no export stamp naming any export (``
  `rig` carries the datum identity `assembly` but no export stamp naming this export … pass
  --force to adopt it … ``);
- a document of the folder — or one the parameter checks open by name — is open in the session
  with unsaved changes (`` document `3-BS-A-2001_Kopf` has unsaved changes in Fusion — save or
  close it first ``) — datum never closes it (that would discard the changes); also in a dry run.
  Only datum's OWN unfinished copy is closed unsaved instead — one a run in this (reused,
  `--session` / `--keep-session`) session left when it stopped while changing it (a part wiped for
  its rebuild, an update or a check step that failed), recognised by the `datum` / `work` (or
  `datum` / `rebuild`) stamp naming its file's latest version (`note: closed datum's own
  unfinished copy of … unsaved`); a stamp saved into a version names an older one, so a later
  edit of that document is never taken for datum's;
- during the push, this export's open PARAMETERS document has someone's unsaved changes (`` this
  export's document `rig parameters` is open in the session with unsaved changes — save or close
  it in Fusion, then run the same command again … ``): datum closes it to let the parts read its
  saved version, but never discards changes; what the run saved so far stays. Another export's
  parameters document open in the session is never touched;
- the export was written by a datum of v0.36.0.0 or older, whose edit in place compares no face, and an
  existing part needs that comparison: nobody ever compared it, or it was changed (`` the export was
  written by an older datum, whose edit in place of `kopf`, `joch` compares no face … ``). Built anew
  instead, the part would lose every face that a joint outside datum holds. Where the update of a
  part does not follow, that is known only then: the push stops there, and the part stays as it is;
- the FINAL step (docs/targets/FUSION.md §15.7 — also of `--checks-only`) would bring a document
  edited in Fusion up to date (its references, its sketches): it is left as it is — never
  re-signed as datum's work — and the assembly waits for it (`` `kopf` was edited in Fusion since
  datum saved it — the final step left it as it is … ``); the other documents are done.

**Fix:** an edit: undo it in Fusion (restore the version datum saved — the version history has it),
or pass `--force` — the document is rebuilt from the export and the edit stays in its version
history. Duplicates: keep one document per identity (move or rename the copies out of the folder).
Another export's document: push into another folder, or rename one of them. A document without
an export stamp that IS this export's: `--force` adopts it. An export of an older datum: export the
design again with this one and push that (`--force` builds the parts anew). Unsaved changes: save
the document (or close it, discarding them yourself) in Fusion — after a stopped run in a reused session,
close (do not save) a half-done copy datum did not recognise as its own. `--dry-run` prints the
plan without changing anything (it does close datum's own unfinished copies: the plan reads the
saved versions).

#### E0930 — the Fusion login expired
`datum fusion-push` got HTTP 401 from the Fusion MCP server and could not get a fresh login: no
`DATUM_FUSION_TOKEN_CMD` is set, it printed no new token within 15 minutes, or the server refused
3 fresh tokens of it in a row for one call (`` … the server refused 3 fresh tokens of
`DATUM_FUSION_TOKEN_CMD` in a row (a token for another server?) … ``). Exit 1; what was saved
stays saved. **Fix:** log in to the Fusion MCP server again (an MCP client's call to it
refreshes the login), set `DATUM_FUSION_TOKEN` to the fresh token — or `DATUM_FUSION_TOKEN_CMD` to
a command that prints it, then the push refreshes it itself — and run the same command again:
an update into a folder (every documents push is one) skips what is already up to date and goes
on where it stopped.

### The PART LIST — `E0965`, `W0965`, `W0966` (`[partlist]` of datum.toml, `datum names csv`, LANGUAGE.md §7.5)

#### E0965 — the project file's `[partlist]` breaks its schema
The `[partlist]` table of `datum.toml` is read with byte spans like the rest of the project file;
the caret points INTO the file: an unknown key (`` unknown key `farbe` in [partlist] ``), no
`columns` or an empty list, a column without `title`, a value with an unknown placeholder
(`` unknown placeholder `{stufe}` `` — known: `{name}`, `{number}`, `{status}`, `{date}`,
`{retired_date}`, `{note}`, `{renamed_to}`, `{part}`, `{creator}` and the convention's field ids),
a `{` without its `}`, a placeholder that is both built-in and a field id, `{creator}` without
`[partlist.creator]`, a creator `field` the convention does not have or a `names` key that is no
code of it, a `date_format` other than `yyyy` / `mm` / `dd` (each once) and `.` `-` `/` blanks, a
`separator` other than `;` `,` tab. Like `E0205` it rejects every compile under that project file
(exit 1). **Fix:** the file at the caret.

#### W0965 — a registry name does not follow the convention (warning, `datum names csv`)
A name in the registry (hand-edited, or from before the pattern) does not match the `[naming]`
pattern, so its field cells (`{rang}`, `{number}`, …) are empty. The row is written. **Fix:**
`datum names rename` it to a name that follows the convention.

#### W0966 — a registry entry has no date (warning, `datum names csv`)
A column shows `{date}` and the entry has no `registered_on` (a registry written before dates were
kept). The cell is empty — a date is never invented. **Fix:** `datum names backfill <path>
--registered YYYY-MM-DD [--retired YYYY-MM-DD] [NAME …]` with the day you know (it never overwrites
a recorded date).

### The folder TREE — `E0950`–`E0953`, `W0950` (`[tree]` of datum.toml, docs/targets/FUSION.md §15)

#### E0950 — the project file's `[tree]` breaks its schema
The `[tree]` table of `datum.toml` (LANGUAGE.md §7.5) is read with byte spans like the rest of the
project file; every error points INTO the file: an unknown key (`` unknown key `ordner` in [tree]
``), no rule (`[tree] needs at least one rule`), a `[[tree.rule]]` without `path`, a `when` field
the convention does not have (`` no field `stufe` ``) or a code it does not list (`` `7` is no code of
the field `rang` ``), a path with an empty folder name (`K//x`), a blank at a folder name's end, a
character no folder name may hold (`/ \ : * ? " < > |`), an unknown placeholder (rules: `{subsystem}`
and the convention's fields; `retired` / `reference` / `helpers` / `unnamed`: only `{subsystem}`;
`subsystem`: `{name}` and the fields), `collapse` not a boolean, a `[tree.subsystems]` key that is no
part name. Like `E0205`, it rejects every compile under that project file (exit 1). **Fix:** the
file at the caret.

#### W0950 — the folder rules place a document nowhere (warning, `datum export --documents`)
A documents export under a project file with `[tree]` computes each document's folder: an unnamed
part without an `unnamed` folder, a named document no `[[tree.rule]]` matches, unnamed environment
geometry without a `reference` folder. The export is written (a flat `fusion-push` does not need
folders); `fusion-push --tree` refuses it (`E0951`). The caret is on `[tree]`. **Fix:** name the part,
add a rule or an `unnamed = "…"` folder, or leave the environment out (`--no-references`).

#### E0951 — `fusion-push --tree`: a document has no folder
The export's manifests (`// DATUM-DOC … "folder_error"`) say the folder rules place a document
nowhere (`W0950` at export). Refused before Fusion is touched, exit 1. **Fix:** as `W0950`, then
export again.

#### E0952 — `fusion-push --tree` of an export made without folder rules
The main script has no `// DATUM-TREE` line: the project file had no `[tree]` when the export was
made (or no project file governs the design). Refused before Fusion is touched, exit 1. **Fix:** add
`[tree]` to `datum.toml` (LANGUAGE.md §7.5) and export again — or push into one folder (`--into` /
`--folder`).

#### E0953 — `fusion-push --tree`: the tree is ambiguous
Refused before anything changes, exit 1: the project has two folders named like the tree root;
two folders of one name sit in one parent on a path a document needs (`` the tree has 2 folders
`Komponenten` ``); or two documents of one name would end in one folder (`` 2 documents named
`3-BS-A-2001_Kopf` would lie in `Komponenten/Verschalung` ``). **Fix:** rename (or merge) the folders
in Fusion, rename or move the document.

### The hub — `E0955`, `E0956` (`fusion-push --hub`, docs/targets/FUSION.md §15)

#### E0955 — `fusion-push --hub`: no hub of that name
No hub the login can reach has that name; the message lists the hubs there are. Nothing changed,
exit 1. **Fix:** pass one of the listed names.

#### E0956 — `fusion-push --hub`: the hub has no such project
`--project` names no project of that hub. With `--hub` a project is never created (without it a
missing project is made in the active hub — only by a push that writes: `--project` alone or
`--tree`, never by `--dry-run`). Also: `--into` names a folder of a project the active hub does not
have (`` the active hub has no project `X` — --into names a folder of an existing project (a lookup
never makes one) ``) — a lookup never makes the project. Nothing changed, exit 1. **Fix:** the
project's exact name, or make it in Fusion first.

### Parameter descriptions — `E0960`, `W0960`–`W0962` (`///` doc comments, LANGUAGE.md §1.1, docs/targets/FUSION.md §3.4)

#### E0960 — a parameter, field or context is described twice (parse)
A `///` doc comment DESCRIBES the function parameter, struct field or module `context` it stands
on the line(s) before, or the one it ends the line of (`tb: Length = 3mm, /// …`). An item with
both — `///` lines above it AND a `///` after it on its line — has two descriptions (`` `tb` is
described twice … ``); the caret is on the trailing one. Rejects the compile (exit 1). **Fix:** keep
one of them (merge the text into the `///` lines above, or into the one trailing comment).

```datum
pub fn cfg(
    /// Dicke der Schalbretter
    tb: Length = 3mm, /// Brettdicke     // [E0960] described twice
) -> Length { return tb; }
```

#### W0960 — an exported parameter has no description (warning, `datum export --target fusion`)
Every parameter the parametric export makes a user parameter should say what it changes: its
Fusion comment is the description (the `///` doc comment of the function parameter, of the
constructor parameter of a flattened struct / context field, or of the struct field of the same
name), the documents it changes and its range. Without one the comment shows only the datum name
(`c.tb`, with the context's own description in parentheses when it has one) and the documents. The
caret is on the parameter's declaration (for `c.tb` the constructor parameter `tb`). The export is
written; the exit code is unchanged. A plain `//` comment never counts — ordinary comments stay
private notes. **Fix:** write a `///` doc comment on the declaration (or on the struct field) saying
what the parameter physically changes, in the team's language, short; e.g. `ty: Length, /// Dicke
von Joch, Unterjoch und Pfostenplatte`.

#### W0961 — a parameter's description is long (warning, `datum export --target fusion`)
The description is over 160 characters. Fusion stores it whole (measured: 20 000 characters
survive), but its parameter dialog shows the comment on one line, so the end is not read. The
export is written whole; the exit code is unchanged. **Fix:** shorten it to what the parameter
changes; put background in an ordinary `//` comment.

#### W0962 — an exported parameter changes no Fusion document (warning, `datum export --target fusion`)
No part's features or joint origins and no occurrence placement or joint of the export reads the
parameter: everything it drives is held at its value at export — a pose its joint does not follow
(`W0920`), a number no expression records (`W0901`), the letters of a text (`W0910`). Set in Fusion
it moves nothing; its comment
ends `→ –` to say so. The caret is on its declaration. The export is written; the exit code is
unchanged. (The Verschalung's `hub`: the yoke's lift poses are solved, not expressions — the
motion checks `--motion hub=…` show the lifted machine instead.) **Fix:** re-export at the value
you need (`--set`), or leave the parameter out of the export (`--param` the others).

## 4f. Springs — the `E083x` band

#### E0830 — invalid spring dimensions or wire stock

`compression_spring` needs finite positive lengths, wire diameter at most 20 mm, at
least two active turns, `4 ≤ D/d ≤ 20`, and a free length above the working minimum.
`compression_spring` and `wire_tensile_strength` need supported wire stock and a nominal
diameter in its [tabulated range](MATERIALS.md#round-spring-wire). Guide maximum radial
play must be finite and positive.

**Fix:** use the dimensions and stock limits above, and specify a positive guide play.

#### E0831 — spring field, seat, guide, or deliverable binding does not resolve

A spring needs two located `provide(face, signature, locator)` interfaces on distinct,
unambiguous members placed by the connector graph in at least one emitted deliverable.
A complete root also needs the guide's located interface on one of the seats' rigid
clusters. A field accessed through a `Spring` parameter must belong to its concrete kind.
A living hinge also requires that each emit containing either half contains both, with
one group per member, matching FDM settings, the builder filament and compatible print
directions in the relaxed root frames.

**Fix:** emit an assembly containing both seats and the guide, connect the members with
positioning connectors, and use the accessor for the spring's kind.

#### E0832 — spring seat frames misaligned

The signed axial separation must be positive, the lateral offset at most 0.025 mm, and
the tilt between the two +Z axes at most 0.1°. Twist about the axis is unrestricted.

**Fix:** place the locators on a common axis, with both +Z axes pointing from seat A to
seat B, and place B above A along that axis.

#### E0833 — spring is shorter than its minimum working length

The finished seat gap is below `min_length`, which includes both the theoretical solid length and
the static gap allowance. At `check`, even the longest gap allowed by the locator tolerances is too short.

**Fix:** increase the working gap or use a spring with a shorter minimum length.

#### E0834 — spring lacks operating preload

A compression, disc or wave spring needs at least 0.025 mm of compression. An extension spring
needs at least 0.025 mm of extension. A torsion spring needs closing wind of at least
`0.025 mm / min(leg_a, leg_b)` radians. Finished wire-end bearings must also maintain contact.
Static axial checks allow for the seat locator tolerances.

**Fix:** increase the operating deflection or wind, or correct the bearing surfaces.

#### E0835 — spring exceeds its shear stress screen

The theoretical nominal solid stress exceeds `0.56 * Rm`, or the corrected stress at the
modeled or sampled operating length exceeds the [wire-specific limit](MATERIALS.md#round-spring-wire).
A printed leaf, printed coil or living hinge exceeds its repeated strain or interlayer
stress limits, or its material has no tabulated repeated strain limit for the loaded
layer direction (the message names the material and the direction).

**Fix:** reduce the travel or change the wire and coil dimensions, turn count, or material.

#### E0836 — unguided spring exceeds its buckling margin

At an operating pose, `1.1 * (free_length - length)` reaches the theoretical flat-seat
critical deflection, with no eligible guide. A candidate guide must declare a maximum
radial play at most half the nominal wire diameter. Its finished coverage and fit require
geometry evidence.

**Fix:** reduce compression or slenderness, or declare an aligned full-span rod or bore
with sufficient running clearance and bounded radial play.

#### E0837 — finished spring guide cannot maintain its fit

The measured rod or bore does not continuously cover the active coils, its axis
drifts outside the guide tolerance, or its radial gap is outside the running
clearance and declared maximum play. The gap includes stock diameter tolerance
and compression-induced diameter growth. Torsion mandrel checks also bound diameter
contraction and axial growth during winding. The finished torsion mandrel and any optional guide
must match their cylindrical locators and supply the running clearance of their owning parts.

**Fix:** align and extend the finished guide, resize the rod or bore, or reduce
the spring's required lateral clearance.

#### E0838 — spring or stop has no finished bearing patch

The kernel finds no correctly facing planar seat within 0.025 mm of its locator,
or the ground end has no positive-area contact at the finished plane. A stop
locator can miss the measured plane by more than the 0.000001 mm contact tolerance.
An active stop also fails when the finished faces lack overlap at the contact
point or the two finished solids interpenetrate. For strip springs the rim or crest must
have backed line contact. An extension hook needs a measurable finished pin bearing. Both
gland walls and lid coverage must be measurable for an O-ring.

**Fix:** put the locators on the finished bearing planes and provide material
under the grounded coil end or at the stop contact.

#### E0839 — spring interferes with another body

The posed stock-tolerance envelope overlaps a member, fastener, nut or other spring.
An overlap confined to a seat's terminal slice is checked against the exact ground coil
and its verified local bearing allowance. An obstruction can also enter the verified guide's
active-turn bow envelope.

**Fix:** remove the intrusion or increase clearance throughout the working travel.

#### E0840 — spring mounting is obstructed

Every supported installation order has a witnessed obstruction or impossible
stroke. The diagnostic identifies the spring and the blocked action.

It is also the verdict of a proven GUIDE CONFLICT ("no mounting order among datum's
moves: … may compress printed coil spring #n only with its guide … already fastened to
the first seat …, but with … in, … cannot go in"): a printed coil whose guide is a third
part, where the closing member must compress the coil with the guide already fastened to
the first seat, yet every straight path of the closing member to its seat is a witnessed
collision with the guide, a first seat it closes or a fixed part — and its guides cannot
CARRY it in either. The search is not run: no order of its moves exists. The message names
the part met in each direction and why the carry is refused. It is a statement about
datum's moves, not a proof that no person could assemble the design.

The CARRY is datum's move for such a closing member: it is held one stroke short of its
place with its coils standing relaxed under it; each guide goes in through it and its coil
until the guide's stop (a shoulder, a head) meets it; then all of them go home together
through the closing stroke, the coils compressing on the guides. The closing member and
each guide can bring their own pre-assembled group. The search verifies the bench assembly
and sweeps the groups and their hardware. For a full coaxial lead-in up to 45° from the
guide axis, datum can verify a centered carry. The instructions require keeping the coils
within 0.1 mm radially of their axes and the sweep checks the widened coil envelopes.
The carry is refused, with a witness and
so NO-ORDER, only when a guide is too short to reach into the coil's turns at the start of the
stroke ("… short of spring #N's active turns …: the loaded turns there would ride on no
guide"). Everything else it cannot prove leaves it unproven (`W0832`, INDETERMINATE), with the
reason: a guide that does not touch the closing member in the finished assembly ("does not
touch … (X mm apart)": it is no stop, though it might still go in on its own through the held
member, a carry datum does not plan); a guide the closing member is not measured bearing on
along the push ("is not measured bearing on …": pushing it is not proven to carry the member
home); an end stop of the closing member that guides none of the coils it closes ("guides none
of the coils it closes"); a guide that is a bore round the coil (the carry is measured for rods
only); a stroke of more than 256 half-wire slabs (CAPTIVITY probes at most 256); a square
shoulder of a guide moving into the loaded
turns that sat on a thinner section below it, where a turn more off-centre than the bore's
clearance on the wider section would catch under load ("ends in a square shoulder … mm from
the first seat"; where the turns sit inside their play is not measured, even with a seat
recess centring the coil's end); any other face of a guide toward the first seat inside the
loaded turns (a key, a flat, a polygon or cone section, an off-axis collar); a sweep of the
carry not certified clear (including a guide threading past hardware the closing member's
group carries in); and a carry open to the closing member but not tried in a state ("the carry
of … is not tried here: …": hardware between units or between a unit and a stationary
member, a relaxed leaf standing, no hold). Continuing the wider section past the loaded turns removes the
shoulder reason. The finished-state guide
rule (active turns within t/2 of radial play, E0837) is not asked of the stroke: what the
carry needs there is CAPTIVITY, guide material inside the coil's bore over every wire
thickness the turns pass.

**Fix:** clear the relaxed entry, change the closure order, or provide enough
travel to preload the spring. For a guide conflict: give the coil a guide that is in
before the closing member compresses it (a guide on the first seat itself, or a guide part
the closing member can still pass on its way in).

#### E0841 — invalid spring statics binding or contact model

A load or stop needs unambiguous located, placed operands in an emitted assembly.
A drive metric must select one joint with an explicit `at`. Active stop normals
must agree within 0.1°. A dead couple needs a coaxial rotation. A seated
`nest` must balance without tension along its lift axis, and a `rest` cannot
carry a normal reaction or tipping moment. A round slide or bolt cannot supply
a spin reaction, and a dovetail cannot supply a withdrawal-axis reaction.
Other constraints can carry these reactions through a closed load path.
Statics also rejects connectors whose free motion it cannot represent.

**Fix:** use placed bearing sites and a named driver. Provide an independent
load path or model separating contact with a rail or pivot and a separate
`spring_stop`.

#### E0842 — no admissible spring equilibrium

The geometric loop failed to close, the bounded statics solve failed its
residual or workspace limits, or the equilibrium lies outside a coordinate
range. Range endpoints supply no reactions.

**Fix:** provide a physical stop or restoring load path, adjust the load or
range, simplify the mechanism, or prescribe the driver.

#### E0843 — ambiguous or unstable spring equilibrium

The closure rank changes along the settled branch, or a passive coupled mode
has negative or unresolved restoring curvature at the equilibrium.

**Fix:** stabilize the mechanism or prescribe the ambiguous driver.

#### E0844 — a stop supplies no restoring preload for an otherwise loose member

A member lacks independent retention and its declared stop is open or has a
certified zero reaction. A released stop supplies no preload-held normal.

**Fix:** restore positive preload for the holding pose or provide independent
mechanical retention through the released pose.

#### E0845 — spring geometry cannot form a valid solid

The pose or installation length is outside the coil construction domain, the
helical sweep or grinding operation failed, the result is not one valid solid, or
the exact operating coil could not be extracted as a B-rep for parametric export.

**Fix:** adjust the coil dimensions, pitch or travel within the construction limits.

#### E0846 — metric has the wrong effort dimension

The selected joint is a pivot for `drive_force`, or a rail or slide for
`drive_torque`. A force or torque obligation can also select the wrong kind of spring.
An O-ring application has no effort metric.

**Fix:** use `drive_torque` for a pivot and `drive_force` for axial drivers. Use
`spring_torque` for torsion and `spring_force` for axial springs.

#### E0847 — wire end cannot be captured or coiled

An extension spring exceeds the automatic-coiling initial-tension screen, a
finished pin does not fit or cannot retain its hook, or a finished torsion slot
does not retain its leg.

**Fix:** reduce initial tension, or resize the pin, retainer or slot so the wire
end can engage and stay captured through travel.

#### E0848 — printed spring outside its print or analytical domain

The leaf or rectangular coil has dimensions outside its documented ratios,
the selected material or process lacks the FDM filament settings, the section
is below the FDM minimum wall, or a leaf's crown travel exceeds 30% of its span.
A leaf stem must be zero or between the leaf thickness and its span.
A living hinge requires a span of at least ten thicknesses, travel within
±30°, and web dimensions large enough for the two-extrusion-width and
two-layer minima projected into the relaxed print orientation.
`spring_fem` also requires a printed application.

**Fix:** assign a supported filament and manufacturing process, resize the
section and working range, or request FEM on a printed spring site.

#### E0849 — O-ring gland exceeds its geometry limits

The ring ID stretches outside 0–5%, its installed cord squeezes outside
15–30%, the maximum swell fills more than 85% of the gland volume, or the
swell-inflated section exceeds the measured radial width. Static checking rejects these
limits when even favorable dimensional and locator tolerances fail.

**Fix:** resize the ring or gland, or use the supported swell for the service conditions.

#### E0850 — spring or seal dimensions exceed the analytical domain

The dimensions or deformation are outside the model of the spring kind:

- **extension / torsion spring** — the deformation or interval is outside the
  stated domain of the spring law, including excessive pitch relative to the
  coil diameter.
- **disc / wave spring** — the diameter or height ratio, count, gap angle, or
  wave slope is outside the supported model; derived dimensions and stiffness
  must be representable, and length intervals must be finite and ordered.
- **O-ring** — the positive dimensions or service swell exceed the range in
  which the ring volume, section solve or gland ratios can be represented.

**Fix:** use positive stock properties and bring the specified dimensions,
travel or service swell into the supported range of the kind.

#### E0851 — printed leaf has no unique large-deflection equilibrium

The elastica of a `printed_leaf` (with or without a stem) has no unique
equilibrium with positive stiffness up to 35% of its span, or the bounded solve
did not converge at an operating pad height. Under that condition a pad height
could match several bent shapes, or none. The same message reports a working
shape that cannot be solved at a pose.

**Fix:** shorten the stem relative to the span if the builder rejects the
equilibrium screen. Reduce the operating travel if the solver cannot converge
at the installed pad height.

#### W0830 — spring motion interval could not be certified

A passive loop, unswept or combined driver, or an unresolved bearing/guide/obstacle
interaction prevented a conservative bound between samples. A sampled failure
still rejects the operating range. A successful force or torque calculation alone cannot
certify hook or leg capture, wave sweep containment, or clearance over a changing gland.
When the settled-spring check view cannot be built at all, W0830 carries the reason: on
the first posed spring, else the first declared spring, else the first `spring_stop`, load or
drive obligation.

A settled sweep whose equilibrium is the kinematic one at every sample and midpoint (no
`spring_stop`, and every direction the loops and drivers leave free is a decoupled neutral
mode — a part set down on a `rest`, say) moves as its loops do: its travel is certified like
any loop's, and only a stop reaction or driver effort asked for can still lack a bound. A
printed spring's clearance from a linkage the driver moves (a part on neither of the two
translating sides) is then bounded by where that linkage really goes: its sampled poses,
each grown by its certified travel to the next sample. Where that box still meets the
printed coil's swept box, the linkage's own solid is measured against the coil's swept tube:
clear when, in every sample interval, its separation at one end exceeds that interval's travel.
A part every coupling of which to the moving side (connectors, spring seats and guides,
`spring_stop`s) runs through the ground's rigid side, and that is held there only by `rest`s
and fixing connectors — a part set down on the frame — does not move in the sweep: its own
box and solid bound it (one on a free pivot, slide or rail is still bounded by its whole free
travel). Each sweep holds every other driver
at its pose (its `at`), so a joint of such a driver counts as fixed in that sweep: a coil whose
two seats then sit on one rigid side keeps its shape, and a part the driver carries across the
coil's axis is clear when its separation from the coil's tube at an end of the travel exceeds
the whole travel.

**Fix:** bound or constrain the driver, simplify the spring seats or guides, or
increase moving clearance over the reported interval.

#### W0831 — finished spring proof could not be measured

The geometry backend could not validate the coil or measure the finished bearing,
guide, or clearance against an obstacle at the reported pose. A tilted bearing or
several candidate bearing heights also prevent measurement of a single finished gap.
A measured gap that shifts the settled placement beyond the pose tolerance also remains
indeterminate. Align the bearing locators to the finished planes in that case.
A printed leaf stays unmeasured, too, where solids of its host overlap and their volume is known only
between two bounds (LANGUAGE.md §8.2) that leave open whether the leaf and the rest make up the host.

**Fix:** provide measurable finished solids and run with a geometry backend.

#### W0832 — spring mounting path could not be certified

The bounded mounting search could not establish clearance or a supported
transition, prove that the closure can hold preload, or finish within its cap.
For a stalled search, the diagnostic gives the number of verified withdrawals
at the deepest state it reached and describes the candidate it could not use.
Other mounting orders can remain open for verification. Environment geometry
(`reference(…)`, imports) is not mounted. What is fixed to one part or nested with it goes along with that
part and is in the way like it. The rest is neither ordered nor avoided: the place the machine stands in
(`attach`ed to the ground part, or a panel that goes through), a workpiece, a plate that several parts
stand on; but a spring that bears on it keeps it there, and a bolt or panel nut that goes into it has to
pass it.

For a turning screw, the search can back it out until its thread clears (plus 1 mm),
then exit sideways. When translations fail, it also searches for a tilted exit and
checks clearance continuously against the full solids after disengagement. The
mounting instructions give the poses to follow in reverse. A part witnessed blocking
a spring carry and the fasteners holding it are tried earlier in the backward search.
When the cheaper candidates stall, a bounded search translates and rotates a single part or
a pre-assembled group in three dimensions, and the mounting instructions list the verified
poses. It only adds ways in: when it finds none, the stall it started from is reported
unchanged.
The search takes a group of parts fastened only to each other out as one unit (put together
on its own, then inserted whole, with the bolts and panel nuts fastening it swept along), and
lets one closing
member of a printed coil or strip be HELD until the parts that take its push are in:
every `slide` / `rail` of it runs along the push, sits at its end stop, is measured
engaged on its finished guide, ends on a part fastened to the first seat, and together
they lock its spin (a keyed rail or two round slides on distinct axes); it bears
measurably on one of them. The mounting instructions then say to HOLD the member until
the last of those parts is in (naming its step), and one release step after it says to let
any adhesive joint carrying the push cure first. A member that closes several springs is let
go once, when the last of them has its push taken (a spring on a loose stand waits for the
part that fastens the stand; a printed leaf whose pad is stopped only by its finished rail
stop waits for the last part of the order). The coil's guide
must be fastened to the first seat before the closing member compresses the coil, held or
not ("printed coil guide must be fixed to the first seat during installation"); when the
closing member provably cannot go in once that guide is in, the verdict is the determinate
`E0840` guide conflict instead of a search stall, unless its guides can CARRY it in (see
`E0840`); the carry is planned in the instructions ("Bring `lid` in … to 2 mm short of its
place … Push `rod1` in … until its stop meets `lid`. Then push … together 2 mm further").
W0832 names a carry that is not proven (the full list is under `E0840`): a guide that touches
the closing member but is no measured end stop of it or that it is not measured bearing on, a
bore guide, a guide section ending inside the loaded turns in a lead-in datum does
not measure, a coil not kept captive, a carrier group with an unverified bench assembly,
a carry not tried in a state (hardware outside a unit, a relaxed leaf standing), a carry
stroke or approach that collides
("the carry stroke of … collides with …"), or a coil envelope met while the parts move. W0832 also names a hold that
breaks these rules ("more than 1 closing member would have to be held at once", "printed
coil guide must be fixed to the first seat when the held closing member is released").

A deliverable emitted OFF its end stops (a yoke lifted to check the clearances there) is not
judged in that pose alone. When the search finds no order there, datum looks for the pose it is
put together in, one `slide` / `rail` with an `at` away:

- another `emit` of the same machine: the same parts made the same way, the same joints at the
  same places and the same springs, whose slide or rail reaches this pose inside its range.
  Parts marked `reference(…)` may look different, since they are drawn for one pose; imported
  parts may not;
- else this deliverable with its own slide or rail set back to the end its springs push it to,
  inside its range (for a printed coil that another part guides).

The order is verified in that pose and the report says so ("put together as emitted pose #1, the
same machine, …; then #1 moves 1 mm down (−Z) along its guides into this pose"; poses are numbered
like the report's `Springs in emitted pose #N` lines, in `emit` order without purchased parts).
The motion check of that pose sweeps the move, so a collision there still fails the run. It meets
the reference parts as that pose draws them. When this pose draws one differently and its own
slide range does not cover the move, the report names it ("NOT checked on the way: the reference
geometry #4, …"): look at that part yourself.

A W0832 that says a guide "does not touch" the closing member of a pose off its stops means
neither pose was found or proven: the slide's range may end before the stops, as it does in a
pose whose reference geometry is drawn for one height.

**Fix:** provide a straight coaxial entry and enough room for the relaxed coil,
and secure the closing member before releasing the preload hold — or, for a held
closing member, give it end stops that bear on it in the finished pose. For a pose off its stops,
let the slide's range reach them, or `emit` the machine resting on them in the same program. For a supported axial
carriage, provide a bonded stop with a finished contact face at the opening end of
the rail and install it while holding preload. Hook-on requires a common removable keeper
and an unobstructed slide. Strip and O-ring closure require a straight axial path. A
torsion winding transition without a swept clearance certificate remains indeterminate.

#### W0833 — settled effort or requested spring FEM is unresolved

The equilibrium leaves multiple allocations of the contact reactions or driver
efforts, and the certified bounds cannot decide the comparison. A requested
printed-spring FEM check also reports W0833 when it was skipped, the operating
load or mesh could not be resolved, or the available linear result did not
corroborate the model. A living hinge reports W0833 if its root forces
cannot be bounded by a direct planar load path or requested FEM has no
validated load and fixture model.

**Fix:** use a determinate load path or a requirement decided by the full
certified interval. For FEM, use `--fem` or `datum simulate` with the Gmsh shared library
installed and keep the case within the small-displacement domain.

#### W0834 — loaded living hinge requires an external hold

A load acts on a living hinge whose angle is prescribed by `at`. The external
hold must carry the drive torque reported by the statics solve.

**Fix:** provide a hold sized for the reported torque, or omit `at` to solve
for a passive equilibrium within the operating range.

## 5. Phase: module loader (`module.rs`) — imports & the sandbox

These fire when resolving `import "…";` and `module::name` references. Note: a **missing _entry_
file** (the `<PATH>` you pass on the command line) is caught BEFORE the loader by a shared
`missing_file_guard` and is a usage / I/O error — **exit `2`** — uniformly across every
file-consuming subcommand (`check`/`build`/`verify`/`assembly`/`bom`/`lex`). `E0380` below is for a
missing/unreadable module reached _from inside_ a loadable design (a broken `import`, or a directory
member that vanished) — a genuine compile rejection (exit `1`). See §8.

### E0380 — I/O error reading the entry module
Cannot read the ENTRY file/dir (metadata/read/read_dir error) or one of an entry directory's member
files. (A missing top-level `<PATH>` never reaches here; the CLI's `missing_file_guard` returns
exit `2` first — §8.) A broken `import "…";` is reported as `E0381` at the `import` instead.
Message: `` cannot read module `P`: E `` / `` cannot read `P`: E `` /
`` cannot read module directory `P`: E ``.
**Fix:** make the entry (and its directory's `.datum` files) readable.

### E0381 — cannot load an imported module
An `import "…";` names a path that does not exist or cannot be read, or a FILE that is not a
`.datum` source (refused before it is read). ONE diagnostic, with its caret on the `import`.
Message: `` cannot load imported module `X`: <reason> `` — e.g.
```
$ datum check part.datum
[E0381] cannot load imported module `comon.datum`: cannot read module `./comon.datum`: No such file or directory (os error 2)
```
**Fix:** point the `import` at a real `.datum` file or module directory (check the spelling and that
the path is relative to the importing file); import STEP/STL assets with `import_geometry`.

### E0382 — empty module directory
A directory module has no `.datum` files. Message: `` module directory `P` contains no `.datum`
files ``. **Fix:** put at least one `.datum` file in the directory, or import a different path.

### E0383 — duplicate declaration
A name is declared more than once across a module's sibling files. Message: `` `X` is declared more
than once in this module `` (with a "first declared here" label). **Fix:** rename or remove one of the
duplicate `fn`/`struct` declarations.

### E0384 — unknown module alias
`m::n` where `m` was never imported. Message: `` unknown module `m` (did you forget to `import`
it?) ``.
```
fn main() { let x = nomod::thing(); emit x; }   // [E0384]
```
**Fix:** add `import "…";` so the alias `m` resolves, or fix the alias.

### E0385 — private cross-module item
`m::n` where `n` exists but isn't `pub`. Message: `` `n` is private to module `m`; only `pub` items
are visible across a module boundary `` — for a qualified struct TYPE or struct LITERAL
(`m::Seat`, `m::Seat { … }`): `` struct `Seat` is private to module `m`; only a `pub struct` is
visible across a module boundary ``. **Fix:** mark the item `pub` in its module, or stop
referencing it across the boundary.

### E0386 — no such cross-module item
`m::n` where `n` doesn't exist in `m`. Message: `` module `m` has no item named `n` ``. A
qualified struct type / literal names a struct: `` module `m` has no struct named `Seat` ``, or
`` `m::seat` is not a struct: only a `pub struct` names a type or a struct literal `` (a `fn`).
**Fix:** reference an item that exists in that module (a type: a `pub struct`).

### E0387 — cyclic import graph
A back-edge in the import DFS. Message: `cyclic `import` graph: this import closes a module cycle (a
module cannot transitively import itself)`. **Fix:** break the cycle — restructure so imports form a
DAG.

### E0388 — ambiguous import alias
Two imports resolve to the same alias but different modules. Message: `` ambiguous import alias `a`:
two imports resolve to this same alias but DIFFERENT modules; rename one import path's last segment
… ``. **Fix:** rename one of the import paths so its last segment (the alias) is unique.

### E0389 — import escapes the project root (the SANDBOX)
An import resolves outside the project tree — an absolute path, a `..` that climbs out, or a symlink
out. The module is **not** loaded and the edge is **not** recorded. Message: `` import `X` escapes the
project root: imports must resolve to a file or directory INSIDE the project tree (no absolute paths,
no `..` that climbs out, no symlink out of the tree) ``. The file of an `import_geometry`,
`import_assembly` or `import_font` is held to the same rule at `datum check`, also when it is missing.
Symlinks are followed behind a missing folder too: `"gone/../link.step"` is `link.step`.
```
import "../outside";
fn main() { emit cylinder(2.0mm, 3.0mm, datum_z()); }   // [E0389]
```
**Fix:** import only paths **inside** the project tree. Use a relative path that stays within the
project; never an absolute path or `..` that escapes the root.

---

## 6. Phase: check / geom-lower / CLI export — the overloaded `E04xx` band

**The number alone is NOT unique here.** `E0400`–`E0413` + `E0420`/`E0421` are reused by the static
composition **`check`** phase, the geometry **`geom-lower`** phase, and the CLI **export** path, with
different meanings. **Always repair by the message text.** These fire only on programs that already
pass lex/parse/typeck/eval, so an AI generating sensible source rarely hits them — but here is the
disambiguation.

| code | meaning in **check** | meaning in **geom-lower** / **CLI export** |
|---|---|---|
| E0400 | `shape #a references non-existent shape #b` (dangling ref) | `no geometry to build: the design produced no solid shape`; (parameter panel) `` `f` builds no solid to show `` |
| E0401 | `construction-history graph contains a cycle` | `the design's root shape is a construction datum, not a solid` |
| E0402 | `requirement `X` does not hold` (a `require(...)` is false); `datum configure --render` and the parameter panel's view say `requirement does not hold: X` (`--headless` and the panel's Save use the check's wording) | internal: emitted deliverable references an unbuilt shape / `dangling shape id N` |
| E0403 | `ensure `X` does not hold (checked with approx_eq)` | (geom) `cannot build geometry for an opaque shape (no kernel lowering defined)`; (CLI export) `nothing to export: the emitted deliverable has no buildable geometry` |
| E0404 | `cannot connect a `A` interface to a `B` interface: their signatures do not unify`; or a degenerate gear, as when it is lowered | a gear has `< 1` tooth / module or width `<= 0` / pressure angle not in (0°, 85°) / `bore_hole has no blank to drill into` |
| E0405 | gear meshes don't unify: `module A ≠ B` | `bore_hole's blank is a construction datum, not a solid` |
| E0406 | gear meshes don't unify: pressure angle `A ≠ B` | `union has no members to combine` |
| E0407 | press fit doesn't unify: nominal diameter `A ≠ B` | `union member is a construction datum, not a solid` |
| E0408 | ISO fit pair has no defined interference (e.g. `H7/H7`) | `non-finite <what> (V); cannot build geometry` |
| E0409 | `cannot connect `A` to `B`: different interfaces` | `non-finite assembly placement transform; cannot build geometry` |
| E0410 | generic-interface field mismatch, of a number or a `Text`: `field `f` is `A` ≠ `B`` / field missing on one side | a non-rigid (non-orthonormal) placement matrix — general 3D rotations ARE applied; OR (stub) `distance() is unmeasurable without a real kernel (built without OCCT)` |
| E0411 | — | (stub) `common_volume() is unmeasurable without a real kernel` |
| E0412 | — | (stub) `volume() is unmeasurable without a real kernel` |
| E0413 | — | (stub) `bounding_extent() is unmeasurable without a real kernel` |
| E0414 | — | (stub) `project_hlr() is unmeasurable without a real kernel` (the default `datum draw` HLR op on a no-OCCT build) |
| E0415 | — | *(retired)* was the old `project_faces()` painter's-fill stub; the op was removed when `datum draw --color` became an OCCT shaded render — the code is now unused |
| E0416 | — | (stub) `render_shaded() is unrenderable without a real kernel` (the `datum draw --color` OCCT shaded-render op on a no-OCCT build) |
| E0417 | — | `the geometry kernel returned a wrong solid: …` — the result of a `cut`, `fuse` or `intersect` **contradicts its operands** (its volume, a face that is missing or should not be there, or a line in which two faces cross that was lost) |
| E0420 | (assembly) a gear member meshes with 3+ others — a gear **hub** needs an explicit bearing angle per branch; a gear **chain** is supported | — |
| E0421 | `a gear's helix angle must be at most 45°` | the same |
| E0422 | `a box's x, y and z extents must all be positive` / `a cylinder's diameter and height must both be positive` / `a bore_hole's diameter must be positive` | the same |
| E0423 | — | `a linear_pattern needs a count of at least 1` |
| E0424 | — | `a linear_pattern's spacing must be positive` |
| E0425 | — | `a circular_pattern needs a count of at least 1` |
| E0426 | — | `a circular_pattern's radius must be positive` |
| E0427 | `a revolve's width and height must both be positive` | the same |
| E0428 | `a revolve's angle must be greater than 0 and at most 2π (a full turn)` | the same; for the profile form `revolve(profile, angle[, axis_offset])` the evaluator reports it at the call: `invalid revolve: the revolve angle must be greater than 0 and at most 2π (got … rad)` |
| E0429 | — | `a fillet's radius must be positive` / `fillet_in's radius must be positive` |
| E0430 | — | `could not fillet all edges at radius … — the radius is likely too large for the smallest edge` / `could not fillet the region-selected edges at radius …` (`fillet_in`; the kernel message names the selected-edge count) |
| E0431 | — | `a linear_pattern's / circular_pattern's count (…) exceeds the maximum of 10000 copies` |
| E0432 | — | `a chamfer's distance must be positive` / `chamfer_in's distance must be positive` |
| E0433 | — | `could not chamfer all edges at distance … — the distance is likely too large for the smallest edge` / `could not chamfer the region-selected edges at distance …` (`chamfer_in`) |
| E0434 | — | `.face_… / .edge_… names no faces/edges on this solid` (a zero-match face/edge tag) |
| E0435 | — | `a fillet's radius must be positive` / `a chamfer's distance must be positive` (selective `fillet_edges`/`chamfer_edges`) |
| E0436 | — | `could not fillet/chamfer the selected edges … — the radius/distance is likely too large for the smallest selected edge` |
| E0437 | — | `a shell's wall thickness must be positive` / `… must be less than half the solid's smallest extent` / `could not shell the solid …` |
| E0438 | — | `a shell must leave at least one face open` / `a shell cannot leave ALL faces open` |
| E0439 | — | `a profile's … must be positive` / `a regular_profile needs at least 3 sides` |
| E0440 | — | `a path's … must be positive` / `an arc_path's angle must be greater than 0 and at most 2π` / `a helix_path's segment count exceeds the maximum` (a degenerate or runaway sweep path) |
| E0441 | — | `an extrude's height must be positive` / `a loft's height must be positive` |
| E0442 | — | `a loft needs at least 2 profiles to blend between` / `a loft's section count … exceeds the maximum of 256` |
| E0443 | — | `could not build the extrude profile face` / `could not extrude the profile to a solid` / `could not sweep the profile along the path` / `could not loft the sections into a solid` / `could not revolve the profile to a solid` / `could not sweep the profile along the point path` / `… segment path` (any kernel failure not covered by `E0493`/`E0495`/`E0496`) / `could not build the letter "Ä" of the text "…" (…)` |
| E0444 | — | `edge_between(.face_…, .face_…) does not name exactly one edge` (two faces share zero or >1 edge, or are on different solids) |
| E0445 | — | `cannot read imported geometry … : the asset file is missing or unreadable at build time` (an `import_geometry` whose resolved, sandbox-OK path has no readable file) |
| E0446 | — | `could not read imported geometry … : the file is malformed or contains no solid` (the reader fails the IsDone/TransferRoots gate, or yields no/null solid) |
| E0447 | — | `import_geometry asset … has an unsupported format` (the extension is not `.step`/`.stp`/`.stl`), or a `#product` selector on an STL asset / on `import_assembly` — caught in the evaluator before any file read |
| E0448 | — | `.mate_…` on an imported solid with no clean analytic mate feature (chiefly an STL mesh — a facet soup has no nameable cylindrical/planar mate); or an `import_assembly` of an STL, of a STEP without a solid, or of one with a body that it calls a solid and that is none |
| E0449 | — | `.face_…/.edge_… names a construction face/edge of an IMPORTED solid` (a tagged in-place edit — `shell`, selective `fillet_edges`/`chamfer_edges` — of a bought part with no construction history; `union`/`bore_hole`/`cut` and the all-edges `fillet`/`chamfer` via `.edge_all` are fine) |
| E0450 | — | `.mate_outer/.mate_bore/.mate_face` resolves to **zero** mate features on the imported solid (the import analogue of E0434) |
| E0451 | — | `.mate_*` is **ambiguous** — two equally-dominant mate features at the same place tie after the canonical resolution (never a silent pick) |
| E0452 | — | `pocket_to_fit`/`insertion_bevel` fit class is **invalid** (no defined interference against the implicit `H7` datum hole — chiefly a second hole where a shaft is wanted) |
| E0453 | — | `insertion_bevel` **lead-in** is non-positive, or ≥ the part's measured engagement depth (the bevel would consume the whole insertion) |
| E0454 | — | `insertion_bevel` **clearance** is non-positive, or ≥ the lead-in (too large to form a valid ramp) |
| E0455 | — | the **derived bevel setback** (from clearance + lead-in) is too large for the pocket-mouth edge — the kernel chamfer fails to converge (delegates to the E0436 guard) |
| E0456 | — | `pocket_to_fit` derived pocket Ø **exceeds the base wall** (no material left around the pocket, or a non-positive pocket) |
| E0457 | — | `could not compute a content hash for imported geometry …` (the asset's bytes are not reproducibly pinned — a determinism guard) |
| E0458 | — | imported geometry **resolves outside the project root at build time** — re-canonicalized at the build-time read, the asset's real target escaped the sandbox (a symlink swapped in after the load-time E0389 check — a TOCTOU escape), or canonicalization failed; the read is refused |
| E0459 | — | `insertion_channel` **kernel offset/sweep/cut failed**, or its clearance is **non-positive/degenerate**, or its swept cutter exceeds the copy cap (the offset/prism/cut could not be built, or the base is implausibly large for the entry normal) |
| E0460 | — | `insertion_channel` **entry face tag names no base face** (`base.face_top`/`face_xmax`/… expected; a typo'd or unknown tag) |
| E0461 | — | `insertion_channel`'s **base is not a box** (or the entry face is not an axis-aligned box face) — the v1 insertion axis is derived from a box face's outward normal only |
| E0462 | — | `insertion_channel` **breaches the far wall** of the base (the seat depth ≥ the body extent along the entry normal) without `insertion_channel_through` |
| E0463 | — | `insertion_channel`'s **insert is an STL mesh** (no reliable analytic offset/sweep — supply a STEP solid), or its `insertion_channel_fit` class has **no positive clearance** (an interference/transition fit — use a clearance shaft class g6/f7) |
| E0468 | — | `cut removed no material` — the tool **misses** the base, or the kernel handed the base back unchanged (measured with the real kernel); also a cut whose effect cannot be measured |
| E0483 | — | a `fillet_in`/`chamfer_in` **region is unusable**: it selects **no** edge of the solid (no sharp edge lies entirely inside-or-on one region solid), or the round would **propagate** along a tangent chain to edges outside it, or the region is not a valid closed solid |
| E0484 | — | (draw) a `datum draw --section <axis>=<offset>` plane is **unusable**: it lies **outside** (or on the boundary of) the part's extent along its axis, **cuts no material** (passes through a gap between bodies), or lies **on a planar face** and neither 0.01 mm nudge sections it — never a blank section view |
| E0785 | — | (draw) `datum draw --exploded` has **nothing to pull apart**: the emitted deliverable is one part (or one print, or one part beside `reference(…)` geometry) |
| E0485 | — | (eval) a **math-function domain error**: `tan(θ)` at a pole (`θ = 90° + k·180°`), `sqrt(x)` of a negative `x`, `atan2(0mm, 0mm)` (a zero vector has no direction), or `asin(x)`/`acos(x)` with `x` outside `[-1, 1]` — never a silent `inf`/`NaN` |
| E0486 | — | Invalid polygon, spline landmark loop, line/arc outline or annular sector. Check for duplicate points, crossed edges, zero area, degenerate arcs and invalid sector bounds. |
| W0486 | — | A `polygon_profile` traces a circular arc with chords. Use `circle_profile` or `outline_profile` for exact curves. |
| E0487 | — | `offset_profile by <d>mm failed`: an **inward offset collapses** the outline (deeper than its narrowest half-width) or **splits** it into several loops, or the kernel offset failed |
| E0488 | — | a **`fillet_profile` radius is unusable**: non-positive (negative per-corner), all `0mm`, a per-corner list whose length ≠ the corner count, a positive radius on a straight-through vertex, a radius that **does not fit** its edges, an already-round base (`circle_profile`/`rounded_rect_profile`), a per-corner list on an offset/fillet result, no sharp corner left, or the kernel fillet failed |
| E0489 | — | a **`mirror` plane normal is zero** — `(0, 0, 0)` names no mirror plane |
| E0490 | — | `intersect is empty`: the two solids **do not overlap** (disjoint, or only touching), so no material is inside both |
| E0492 | — | (eval / geom) `a sphere's diameter must be positive (got …)` — a `sphere(d)` with `d <= 0` (or a kernel sphere failure) |
| E0493 | — | (geom) `cannot revolve the profile: the profile crosses the revolve axis …` — a `revolve(profile, angle[, axis_offset])` whose profile reaches **both sides** of its axis (it would sweep through itself); also a non-finite `axis_offset` |
| E0494 | — | (eval) `invalid point_path: …` / `invalid closed_point_path: …` — a **degenerate point path**: too few points (open 2, closed 3) or more than 10000, two consecutive points coincide (incl. a loop repeating its first point), a closed loop whose points are all collinear, a zero/non-finite `up`, a per-point `up` list whose length ≠ the point count, or two consecutive `up`s more than 90° apart |
| E0495 | — | (geom) `cannot sweep the profile along the point path: the path runs parallel to `up` near (x, y, z) …` / `… the `up` directions turn too fast near …` — the sweep frame degenerates where the path runs along `up` |
| E0496 | — | (geom) `cannot sweep the profile along the point path` (or `segment path`)`: the sweep folds on itself near …` / `… the swept solid intersects itself near …` / `… the spine has a cusp …` — the swept solid would self-intersect |
| E0497 | — | (eval) `a list comprehension may produce at most 100000 elements …` — see §4 *Collections at eval* |
| E0498 | — | `imported geometry … has no product named …` — an `import_geometry` `"file.stp#name"` selector names no product or sub-assembly of the STEP file (build time) |
| E0499 | — | (eval) `` `printed_thread` builds a 3D-printed (FDM) thread, but the part it ends up in is made by … `` / `` … but this design's process is … `` / `… is too small to print …` / `no tested printed thread below M5 …` / `… needs a positive diameter, pitch and length …` / `… a pitch of … mm is too coarse …` / `… screw in its printed hole does not engage …` / `… screw in this printed hole does not engage …` / `` `screw`: the printed … screw … in the printed … hole … does not engage … `` / `… is shallower than … its 45 deg entry chamfer …` / `… a length of … mm is too short …` / `… more than 2000 turns` / `… a clearance of … mm is more than a quarter of the … mm pitch …` / `… (clearance … mm) … does not engage … with the tested clearances it engages by … mm: give the … a clearance of at most … mm` — a `printed_thread` / `printed_thread_hole` outside its FDM use, its tested sizes or with impossible dimensions, a clearance (4th argument) past a quarter pitch, or a printed pair that does not engage |
| W0491 | — | (**warning**) `cut_opt removed no material`: the tool does not reach the base, so the base is used **unchanged** — the build still succeeds (exit code unaffected). Printed by `build -o`, `draw` and `verify` |
| W0448 | — | (**warning**) `the imported assembly … holds surfaces that are no part of a solid, in …` — the STEP file of an `import_assembly` has surfaces beside its solids: they are left out, and no check sees them as an obstacle (exit code unaffected) |
| E0469 | the same | **degenerate `cone`** — its `height` is non-positive, a diameter is negative, both diameters are zero (no volume), or the two diameters are **equal** (an equal-Ø cone is a cylinder — use `cylinder`) |

**The most common real `E04xx` you'll trigger and how to fix it:**

- **`E0402` (check): a `require(...)` is false.** A build-time predicate did not hold. **Fix:** make
  the design satisfy the requirement (e.g. if `require(teeth >= 8)` fires, give the gear ≥ 8 teeth).
- **`E0403` (check): an `ensure(...)` is false.** A build-time invariant (tolerance-band `==`) did
  not hold. **Fix:** correct the values so the equality holds (e.g. `ensure(center_distance(a,b) ==
  module*(z1+z2)/2)` requires consistent module/teeth).
- **`E0404` (check): two connected interfaces don't unify.** You connected interfaces whose
  signatures disagree. **Fix:** connect matching interface kinds (a `GearMesh` to a `GearMesh`, a
  `Bore` to the mating `Shaft`, etc.) with consistent parameters.
- **`E0405`/`E0406` (check): gear meshes disagree on module / pressure angle.** **Fix:** mating
  gears must share the same `module` and pressure angle.
- **`E0408` (check): an ISO fit pair is invalid.** A fit pair like `H7/H7` (two holes) or `g6/g6`
  (two shafts) has no defined interference. **Fix:** pair exactly one hole (uppercase, e.g. `H7`)
  with one shaft (lowercase, e.g. `g6`/`p6`/`s6`).
- **`E0404` (check / geom): degenerate gear.** A gear with `< 1` tooth, non-positive module/width, or a
  pressure angle outside `(0°, 85°)`. **Fix:** give a real tooth count (≥ 1; ≥ 8 is the usual
  `require`), positive module/width, and a pressure angle like `20deg`.
- **`E0421` (check / geom): helix angle too steep.** A helical gear's helix angle exceeds 45°. **Fix:** keep
  the helix angle ≤ 45°.
- **`E0422` (check / geom): degenerate box, cylinder or bore.** A `box(x, y, z)` with a zero or negative
  extent, a `cylinder(diameter, height, axis)` with a zero or negative diameter or height, or a
  `bore_hole(blank, diameter, axis)` with a zero or negative diameter (a zero-volume or inverted solid).
  **Fix:** give every one of them a positive length.

  `datum check` judges the primitives (`box`, `cylinder`, `bore_hole`, `cone`, `revolve`, the gears) by the
  same rules as the build, without a kernel: `E0422`, `E0427`, `E0428`, `E0469`, and `E0404` / `E0421` for a
  gear. It judges those an emitted deliverable is built from; one that the design computes and leaves out may
  be degenerate.
- **`E0423` (geom): empty linear pattern.** A `linear_pattern(solid, count, spacing, axis)` with a
  `count` below 1 (a pattern with no copies). **Fix:** give a count of at least 1 (a count of exactly 1
  is the base solid placed once).
- **`E0424` (geom): degenerate pattern spacing.** A `linear_pattern(...)` with a zero or negative
  `spacing` (every copy would coincide or march backwards). **Fix:** give a positive spacing length
  (typically larger than the solid's footprint so the copies do not overlap).
- **`E0425` (geom): empty circular pattern.** A `circular_pattern(solid, count, radius, axis)` with a
  `count` below 1 (a bolt circle with no copies). **Fix:** give a count of at least 1 (a count of
  exactly 1 is a single copy placed on the circle).
- **`E0426` (geom): degenerate pattern radius.** A `circular_pattern(...)` with a zero or negative
  `radius` (every copy would collapse onto the axis). **Fix:** give a positive radius (typically larger
  than the solid's footprint so the copies do not overlap).
- **`E0427` (check / geom): degenerate revolve section.** A `revolve(width, height, angle, axis)` with a zero or
  negative `width` or `height` (a zero-area, no-volume section). **Fix:** give both a positive length.
- **`E0428` (check / geom / eval): degenerate revolve angle.** A `revolve(...)` with an `angle` of zero or less,
  or greater than `2π` (a full turn, where the section would self-overlap). The profile form
  `revolve(profile, angle[, axis_offset])` is checked at the call, so `datum check` reports it. **Fix:** give an angle in
  `(0, 2π]` — e.g. `360deg` for a full disc, `90deg` for a quarter wedge.
- **`E0429` (geom): degenerate fillet radius.** A `fillet(solid, radius)` with a zero or negative
  `radius` (rounds nothing / inverts). **Fix:** give a positive radius length.
- **`E0430` (geom): fillet radius too large.** A `fillet(...)` whose `radius` exceeds what the
  smallest edge can accommodate, so the kernel fillet fails to converge. **Fix:** reduce the radius
  (a safe upper bound is well under half the solid's smallest extent / edge length).
- **`E0431` (geom): pattern count too large.** A `linear_pattern(...)` or `circular_pattern(...)` with a
  `count` above the 10000-copy maximum. The evaluator's fuel limiter bounds evaluation *steps*, not the
  (un-fuelled) geometry lowering, so a huge pattern count is capped here to keep the build bounded
  instead of looping for a very long time. **Fix:** reduce the count to 10000 or fewer copies (a real
  bolt circle / row is far smaller); if you genuinely need more, emit several patterns.
- **`E0432` (geom): degenerate chamfer distance.** A `chamfer(solid, distance)` with a zero or negative
  `distance` (bevels nothing / inverts). **Fix:** give a positive distance length.
- **`E0433` (geom): chamfer distance too large.** A `chamfer(...)` whose `distance` exceeds what the
  smallest edge can accommodate, so the kernel chamfer fails to converge. **Fix:** reduce the distance
  (a safe upper bound is well under half the solid's smallest extent / edge length).
- **`E0434` (geom): a face/edge tag names nothing.** A `.face_<tag>` or `.edge_<tag>` that resolves to
  **zero** sub-shapes on this solid — e.g. `.face_top` of a non-box, or a typo'd tag. The tag scheme is a
  finite, per-builder catalog; for a `box` the FACE tags are `top` / `bottom` / `xmin` / `xmax` / `ymin`
  / `ymax` / `all`, and the EDGE tags are `top` (4 top-rim) / `bottom` (4 bottom-rim) / `vertical`
  (4 uprights) / `all` (all 12). **Fix:** use a tag the builder defines, and reference faces/edges on a
  primitive `box` (Phases 1–2 support the reference scheme on primitives, not post-boolean solids).
- **`E0435` (geom): degenerate selective fillet/chamfer.** A `fillet_edges(edges, radius)` or
  `chamfer_edges(edges, distance)` with a zero or negative radius/distance (rounds/bevels nothing or
  inverts) — the selective analogue of E0429/E0432. **Fix:** give a positive radius/distance length.
- **`E0436` (geom): selective fillet/chamfer radius/distance too large.** A `fillet_edges(...)` /
  `chamfer_edges(...)` whose radius/distance exceeds what the **smallest SELECTED edge** can accommodate,
  so the kernel fillet/chamfer fails to converge — the selective analogue of E0430/E0433. **Fix:** reduce
  the radius/distance (a safe upper bound is well under half the shortest selected edge's length).
- **`E0437` (geom): degenerate shell thickness.** A `shell(solid, open_faces, thickness)` with a zero or
  negative `thickness`, a `thickness` ≥ half the solid's smallest extent (which would consume the whole
  wall), or a thickness the kernel could not offset. **Fix:** give a positive thickness well under half
  the solid's smallest extent.
- **`E0438` (geom): degenerate shell open-face set.** A `shell(...)` whose open-face set is **empty**
  (nothing to hollow into) or covers **ALL** the solid's faces (no closed wall left to hollow against).
  **Fix:** open at least one face, but leave at least one face closed (e.g. open just `.face_top` for a
  cup).
- **`E0439` (geom/eval): degenerate profile.** For `ellipse_profile` use two positive full diameters. A profile builder with a non-positive/degenerate dimension
  (`rect_profile(0mm, 20mm)`), a `regular_profile(2, …)` (a polygon needs at least 3 sides), a
  `regular_profile` with an implausibly large side count (use `circle_profile` instead), or a
  `rounded_rect_profile` whose corner radius is too large for its width/height. **Fix:** give positive
  dimensions, at least 3 sides, and a corner radius under half the smallest extent.
- **`E0440` (geom): degenerate or runaway sweep path.** An `arc_path(radius, angle)` with a non-positive
  `radius` or an `angle` outside `(0, 2π]`, or a `helix_path(radius, pitch, turns)` with a non-positive
  `radius`/`pitch`/`turns` (a path that sweeps nothing), OR a helix with so many `turns` that its
  fixed-resolution sampling would exceed the 100 000-segment cap (the runaway guard). **Fix:** give the arc
  a positive radius and an angle in `(0, 2π]`; give the helix positive radius/pitch/turns; split or shorten
  a giant helix.
- **`E0441` (geom): degenerate extrude/loft height.** An `extrude(profile, height, axis)` or
  `loft(profiles, height, axis)` with a zero or negative `height` (a zero-volume solid). **Fix:** give a
  positive height length.
- **`E0442` (geom): too few or too many loft profiles.** A `loft(profiles, …)` or `loft_sections(sections)` with fewer than 2 profiles
  (nothing to blend between) or more than 256 (the runaway guard — the section list is an untrusted input
  that drives a non-fuel-limited lowering loop). For `sweep_sections`, the section count must also match the number of authored points on
  a point path; a `segment_path` has no points to put sections at. **Fix:** pass 2 to 256 profiles and use one per point for a point-path
  sweep; in place of a `segment_path`, a `point_path` through the stations you want (`path_point(p, s)`).
- **`E0443` (geom): extrude/sweep/loft kernel build failed.** The profile face, prism, swept pipe, or
  lofted solid could not be formed by the kernel (e.g. a self-touching profile wire, a sweep whose path
  bends tighter than the section, a `helix_path` sweep whose profile reaches the helix axis or is taller
  along the axis than one pitch, incompatible loft sections, or a placed loft folding through itself). **Fix:** simplify the profile / widen the
  bend relative to the section / keep a helix profile within `x > -radius` and under one pitch tall /
  make the loft sections compatible so the kernel can build a clean solid.
  For a text, `could not build the letter "Ä" of the text "…"` names the letters: an outline that encloses
  nothing, outlines that touch or cross in a way that leaves no closed one, or too many edges close to each
  other. **Fix:** another font or another character; for two letters, a little more or less space between them.
- **`E0444` (geom): `edge_between` does not name exactly one edge.** An `edge_between(a, b)` whose two
  FACE sets share **zero** edges (they are opposite faces, e.g. `top` + `bottom`) or **more than one**, or
  whose two faces are on **different solids**. An edge is the intersection of exactly two ADJACENT faces.
  **Fix:** name two adjacent faces of the SAME box (e.g. `edge_between(b.face_top, b.face_xmin)`), or use a
  `.edge_<tag>` group selector (`b.edge_vertical`) when you want several edges.
- **`E0445` (geom): imported geometry is missing or unreadable.** An `import_geometry <name> "path";`
  (Pillar 5) whose path resolved and passed the project-root sandbox, but the asset **file** is missing or
  unreadable at **build** time. This fires at `build`/`verify` (which read the asset), never at `check`
  (which reads nothing — the no-I/O-in-eval rule). **Fix:** make sure the asset exists at the
  project-relative path (commit it inside the repo, e.g. under `examples/vendor/`), or fix the path.
- **`E0446` (geom): imported geometry is malformed or has no solid.** The asset file is present but the
  kernel reader rejects it (a malformed STEP — the `IsDone`/`TransferRoots` gate fails — a read that
  yields no/null solid, a STEP with nothing but curves or points, or a body of triangles that are all
  smaller than 1e-6 mm or have corners nowhere; with `"file.stp#name"` also a product with a body whose
  triangles make no solid). **Fix:** re-export the asset from
  its source CAD as a clean STEP/STL; a truncated or corrupt file cannot be imported. A STEP whose product tree is deeper than 64 levels, contains a
  product inside itself, or expands to more than 100000 product instances (a product instanced again
  and again — counted before the kernel transfers the file, which would expand every instance) is
  refused with the same code, the kernel message naming the bound (`datum inspect` of such a file is a
  `cannot read … as STEP` error naming it; a `#name` search walks each shared product once). Export
  only the sub-assembly you need from its CAD.
- **`E0447` (geom): unsupported asset format.** The `import_geometry` path's extension is not
  `.step`/`.stp` (STEP) or `.stl` (STL). This is caught in the evaluator (a pure path-string check, no file
  read), so even `datum check` reports it. **Fix:** export the part as STEP (preferred — a true B-rep with
  nameable features) or STL (a mesh; measure/boolean only), and give the file the matching extension.
  The same code rejects a `#product` selector (`"file.stl#name"`) on an STL asset or on `import_assembly`:
  a selector picks a product of a STEP file and only `import_geometry` of a `.step`/`.stp` takes one.
  The selector is split off with the filesystem: a written path that names an existing file has none
  (a `#` in `proj#2/` or `bracket#2.step` is part of the name), else the last `#` whose prefix names
  an existing file splits it, else the first `#`. So a MISSING `bracket#2.step` reads as file
  `bracket` + product `2.step` and the message says so — fix the path (or create the file).
- **`E0498` (geom): the STEP file has no product of that name.** An `import_geometry x "file.stp#name";`
  selector is matched EXACTLY against every instance and product name of the file's assembly tree (in
  the file's order); none is `name`. Raised at build time, when the file is read. **Fix:** copy the name
  from the CAD browser's assembly tree (it includes suffixes such as ` v8` or ` (1)`), or drop the
  `#name` to import the whole file. A product that exists but holds no solid is `E0446`, and so is one
  with a body whose triangles make none (the message names it and says why).
- **`E0499` (eval): a printed thread that cannot be built.** `printed_thread(d, pitch, length)` /
  `printed_thread_hole(d, pitch, depth)` ends up in a part not made by `fdm` (judged once the parts are
  known: the part's own `.process`, its assembly's, else the build default — a `process` statement
  anywhere in `main`, which `datum configure` reads too (configure runs the function without `main`: when the program
  assigns a `.process` anywhere, a part the configured function names no process for is not judged there,
  since that assignment may make it `fdm`); a thread in no deliverable part by the build
  default; the label marks the part); asked for a
  printed screw below M6 (not printable) or a hole below M5 (nothing tested); or got a non-positive or
  non-finite value, a pitch coarser than a quarter of the diameter, a pitch so FINE that the threads do
  not engage (the screw crest reaches less than 0.1 mm past the printed hole's minor bore: the hole
  cutter scales the whole radius, so a fine pitch opens the bore past the crest). Each builder judges the
  screw it may meet: a `printed_thread` its own crest (ISO x 0.9 at M6 / M7, so M6 x 0.75 and the ISO
  coarse M7 x 1 are refused), a `printed_thread_hole` alone a bought ISO screw (crest `d/2`, so the
  M7 x 1 and M6 x 0.75 holes pass, M6 x 0.5, M16 x 1, M20 x 1, M30 x 1.5 do not); `screw(hole, thread)`
  judges the printed pair again with the printed crest (the message names both). The message names the
  engagement and suggests only pitches that engage: the ISO coarse pitch where it does, else the finest
  pitch that does, and for the printed M6 / M7 screw a bought ISO coarse screw in the printed hole. A
  hole shallower than its own 45 deg entry chamfer (0.664 mm at M6 x 1), a screw shorter than its 45 deg
  tip chamfer plus 1 mm, or more than 2000 turns is E0499 too. With a CLEARANCE (the optional 4th
  argument, LANGUAGE.md §8.1): more than a quarter of the pitch is E0499, and the engagement is judged on
  the radially shifted profile — a looser piece engages less, so a printed M6 screw looser than
  +0.008 mm (alone, in the tested hole), an M6 hole looser than +0.148 mm (alone, with a bought screw) or
  a `screw(hole, thread)` pair whose clearances together leave less than 0.1 mm is E0499; the message
  names the engagement at the tested clearances and the largest clearance that still engages. With a
  PRINTER CALIBRATION (LANGUAGE.md §11.4) a pair whose screw or hole took its clearance from it is
  judged after `main`, with the clearances of the orientations the pieces print in, and the message
  adds `(the printed clearances come from the printer calibration …)`. Raised in the evaluator, so
  `datum check` reports it.
  **Fix:** make the part that holds the thread by `fdm` (`process fdm;`, or `part.process = fdm;`); for
  M5 and smaller put a bought screw into a
  `printed_thread_hole` (from M5); pass the nominal diameter and the ISO coarse pitch
  (`printed_thread(6mm, 1mm, 10mm)` for M6; coarse pitches: M5 0.8, M6 1, M8 1.25, M10 1.5, M12 1.75,
  M16 2, M20 2.5, M30 3.5 — a printed M7 screw needs at least 1.11 mm, or put a bought M7 x 1 screw into
  the printed M7 x 1 hole) and a length / depth of a few pitches. For a clearance: stay within the
  largest clearance the message names, or loosen the other piece of the pair instead (an M6 hole takes
  far more than the printed M6 screw), or make the partner tighter.
- **`E0448` (geom): no clean analytic feature to separate (an STL mesh / a solid-free STEP).** Two cases,
  same root cause — a facet mesh has no analytic geometry to name. (1) A `.mate_outer`/`.mate_bore` was used
  on an imported solid that has **no analytic cylindrical face** — chiefly an **STL** mesh, a triangle soup
  of facet planes with no clean cylinder (Pillar 5 §2.2). (2) `import_assembly` (assembly-motion inference
  M0) was pointed at an **STL** mesh (no separable `TopAbs_SOLID`s to explode into distinct members) or at a
  STEP that reads but contains **no solid**, or one with a body that it calls a solid and that is none: its
  triangles do not close, its surface runs through itself or through another one of it, or a part of it has no
  thickness (the message names the product and says which). It would be missing among the members. (A
  surface beside the solids is only left out, `W0448`.)
  **Fix:** mend or leave out such a body in the program it comes from; import the part as a **STEP** B-rep
  (with real solids) when you need a named mate feature or separable assembly members; STL is import +
  measure + boolean only.
- **`W0448` (geom, warning): surfaces of an imported assembly are left out.** The STEP file of an
  `import_assembly` holds surfaces that are no part of a solid, usually left over from the construction in the
  program it comes from. The message names their products (the first five). They are no members of the
  assembly, and **no check sees them as an obstacle**: a collision with one is not found. The exit code is
  unaffected. Printed by `build -o`, `export`, `draw`, `inspect`, `lookup`, `assembly`, `robot-plan` and
  `verify` with obligations to measure, and shown in the viewer and the answers of `datum mcp`. `optimize`
  and the pictures of `configure` leave the surfaces out without the warning; `check` reads no file.
  **Fix:** nothing, if they are left over; if one stands for a part (a sheet, a
  membrane), export that part as a solid with its thickness.
- **`E0449` (geom): illegal in-place edit of an imported solid.** An `import_geometry` part is a **foreign,
  already-manufactured B-rep** with no construction history, so you cannot edit it in place — a `shell` or a
  **selective** `fillet_edges`/`chamfer_edges` that references a named construction tag (`.face_top`,
  `.edge_vertical`, …) it never built is rejected here, never a wrong geometric pick (Pillar 5 §2.1). The
  imported solid is still a full first-class `Solid`: **Fix:** derive a NEW solid instead — boolean it
  (`union`/`bore_hole`/`cut`; editing the *result* of the boolean is fine, it is *your* solid), or round its
  *whole* body with the all-edges `fillet`/`chamfer` (or `.edge_all`). Build the tray/socket/fixture from a
  `box`/`cylinder` you can tag, then boolean or connect the foreign part against it.
- **`E0450` (geom): a `.mate_*` names no mate feature.** A `.mate_outer`/`.mate_bore`/`.mate_face` (Pillar 5
  Phase 3) resolved to **zero** features on the imported solid — there is no dominant outer cylinder / inner
  bore / planar seating face of the requested kind (or the operand is not an `import_geometry` part: a mate
  is only defined on a foreign solid). The import analogue of E0434. **Fix:** name a mate feature the part
  actually has (a cylindrical plug exposes `.mate_outer`; a flat exposes `.mate_face`), or fall back to the
  boolean-and-measure workflow (Phase 2).
- **`E0451` (geom): a `.mate_*` is ambiguous.** Two equally-dominant mate features **at the same place** tie
  after the §3 canonical resolution — the part has no single dominant mating envelope, so naming one would be
  a silent guess. **Fix:** the part has no unambiguous mate of that kind; design against a specific feature
  with a boolean/connector instead, or pick a part whose mating envelope is unambiguous.
- **`E0452` (geom): invalid pocket fit class.** A `pocket_to_fit`/`insertion_bevel` fit class has **no defined
  interference** against the implicit `H7` datum hole — chiefly a *second hole* (`H7`) where a SHAFT is
  wanted. The builder analogue of the connect-time E0408. **Fix:** name a SHAFT class — `g6`/`f7` (clearance,
  a running fit), `k6` (transition), `p6`/`s6` (interference, a press) — not a hole.
- **`E0453` (geom): degenerate insertion-bevel lead-in.** An `insertion_bevel` whose `lead_in` is non-positive,
  OR ≥ the part's measured engagement depth (the bevel would consume the whole insertion). **Fix:** give a
  positive lead-in shorter than how deep the part inserts (a few mm of ramp).
- **`E0454` (geom): degenerate insertion-bevel clearance.** An `insertion_bevel` whose `clearance` is
  non-positive, OR ≥ the `lead_in` (too large to form a ramp — it would be a step steeper than 45°, not a
  lead-in chamfer). **Fix:** give a positive clearance smaller than the lead-in distance.
- **`E0455` (geom): derived bevel setback too large for the mouth.** The chamfer setback DERIVED from the
  clearance + lead-in is too large for the pocket-mouth edge (the kernel chamfer fails to converge) —
  delegates to the same kernel guard as E0436. **Fix:** reduce the `lead_in` (which sets the setback), or
  size a larger pocket so the mouth edge can take the ramp.
- **`E0456` (geom): pocket would exceed the base wall.** A `pocket_to_fit` whose derived pocket Ø (the part's
  measured mate Ø + the fit band) is at least the base solid's smallest footprint — there is no wall left
  around the pocket (or the fit band exceeds the measured mate Ø, giving a non-positive pocket). **Fix:**
  start from a larger base block, or choose a tighter fit / a smaller part.
- **`E0457` (geom): imported geometry's content hash could not be computed.** The asset was read but its
  bytes could not be hashed into the build fingerprint (an I/O error after the read, or an empty hash) — a
  **determinism guard** so a build can never silently depend on un-pinned external bytes. **Fix:** ensure
  the asset file is stable and readable for the whole build (do not edit/replace it mid-build).
- **`E0458` (geom): imported geometry resolves outside the project root at build time.** A **TOCTOU
  sandbox guard.** An `import_geometry` asset is sandbox-validated (E0389) at module-LOAD time, but — by the
  no-I/O-in-eval rule — the file is only READ at BUILD time, so the filesystem may have changed in between.
  If a then-MISSING in-tree intermediate directory is replaced by a **symlink pointing outside the project
  root** before the build, the build-time read would follow it out of the tree. To close that window the
  lowerer **re-canonicalizes the now-existing asset** (resolving every symlink in every component to its
  real target) and re-checks it against the project root **right before reading** — a real target that
  escapes the root, or a canonicalization that fails, is E0458 and the read is **refused**. **Fix:** keep
  the asset a genuine in-tree file; do not interpose a symlink out of the project tree between `datum check`
  and `datum build`.
- **`E0459` (geom): insertion-channel kernel/clearance failure.** An `insertion_channel`/`_fit`/`_through`
  whose clearance offset, swept cutter (the union of overlapping copies of the offset insert), or final cut
  could not be built by the kernel; OR whose clearance distance is **non-positive** (a zero/negative gap
  carves no running channel); OR whose swept cutter would need more than the copy cap (the base is
  implausibly large for the entry normal). **Fix:** reduce the `clearance` to a small positive gap (a few
  tenths of a mm); supply a simpler (clean STEP) insert if the offset/sweep fails; or reduce the base extent
  / seat depth if the copy cap is hit.
- **`E0460` (geom): insertion-channel entry tag names no face.** An `insertion_channel(base, insert, entry,
  …)` whose `entry` FaceSet tag is not one of the base box's faces — a typo'd or unknown tag. **Fix:** pass an
  axis-aligned box face of the base: `base.face_top` / `face_bottom` / `face_xmin` / `face_xmax` / `face_ymin`
  / `face_ymax` (the insertion axis is that face's outward normal).
- **`E0461` (geom): insertion-channel base is not a box.** The v1 `insertion_channel` derives its insertion
  axis from an **axis-aligned box face's** outward normal, so the base must be a `box` (a cylinder / lofted /
  imported base, or an angled face, is rejected). **Fix:** carve the channel into a `box` base (build the
  tray/fixture from a box you can tag, then boolean/connect the foreign part against it); clearing a non-box
  body's undercut is a documented follow-up.
- **`E0462` (geom): insertion-channel breaches the far wall.** The seat `depth` is ≥ the base's extent along
  the entry normal, so the channel would punch through the opposite wall — rejected for the plain
  `insertion_channel` (which carves a blind channel). **Fix:** reduce the `depth` below the body's extent
  along that face, OR use `insertion_channel_through(…)` when an intentional open-bottom (through) channel is
  what you want.
- **`E0463` (geom): insertion-channel insert/fit has no usable clearance.** Either the `insert` is an **STL
  mesh** — a triangle soup with no reliable analytic offset/sweep — or an `insertion_channel_fit` was given an
  **interference/transition fit** class (e.g. `p6`/`s6`/`k6`), which leaves **no positive radial clearance**
  for the channel to slide through. **Fix:** supply a **STEP** solid as the insert; and for the fit form name
  a **clearance shaft class** (`g6`/`f7` running clearance) — or pass a direct clearance `Length` with plain
  `insertion_channel`.
- **`E0464` (geom): rotate axis direction is zero.** A `rotate(solid, ax, ay, az, angle)` whose direction
  `(ax, ay, az)` is `(0, 0, 0)` (or vanishingly short) — a zero vector names **no rotation axis**, so the
  rotation is undefined. **Fix:** give a non-zero direction — a bare unit-ish vector picks the axis: `1, 0, 0`
  for `+X`, `0, 1, 0` for `+Y`, `0, 0, 1` for `+Z` (the direction need not be unit length; it is normalized).
  (A non-finite component or angle is `E0408`, not `E0464`; `angle == 0` is a valid identity, not an error.)
- **`E0465` (geom): bore_hole blank has no IR-knowable `+Z` extent on the bore axis.** `bore_hole` drills a
  fixed `+Z` hole at the origin and sizes AND places its cutter from the blank's symbolic `+Z` interval. The
  interval is exact for a cylinder/box/gear-derived solid sitting on the `+Z` axis at the origin; a `+Z`
  `move` is fine (the cutter follows it) and a rotation **about `+Z`** is fine (it commutes with the bore).
  But an **XY move** (off the bore axis), a **rotation off `+Z`**, a **`union`**, or an **imported B-rep**
  has no IR-knowable through-extent → E0465. Note: every rotation in a chain must individually be about `+Z`
  — composed off-`+Z` rotations that net to a `+Z` rotation are still rejected (by design, the reader is
  conservative). Replaces a former silent shallow / mispositioned pocket. **Fix:** bore a single heightable
  blank (you may `move` it along `+Z` and `rotate` it about `+Z`), or bore the plate **BEFORE** you
  `union`/`import` (drill the geometry whose height the IR knows, then fuse the foreign part onto it).
- **`E0466` (geom): an imported assembly has un-orderable symmetric twins.** `import_assembly` (assembly-motion
  inference M0) separates a multi-body STEP into distinct members in a **stable canonical order** — sorted by
  centroid, then volume as the tie-break — so the SAME file yields the SAME member order across OCCT versions
  and re-exports (never the kernel's `TopExp` order). Two members whose canonical keys (**both** centroid AND
  volume) coincide within tolerance are **symmetric twins** the sort cannot deterministically distinguish, so
  it refuses rather than pick an arbitrary order (mirroring the `.mate_*` ambiguity guard `E0451`). **Fix:**
  the two bodies are geometrically indistinguishable at the same location — give them a distinguishing feature,
  separate their positions, or model the assembly so each member has a unique centroid/volume; a genuinely
  symmetric pair has no canonical "first", so the ambiguity is a real modeling decision, not a tool bug.
- **`E0467` (geom): cut removed all material (empty result).** A `cut(base, tool)` whose `tool` **fully
  contains** the `base`, or lies nearly in one place with an equal one (closer than about 0.001 mm), removes
  everything, leaving a null/empty solid. `lower_cut` MEASURES the finished
  body with the real kernel and rejects a zero-volume result rather than emit a silent empty body (the
  no-silent-failures invariant — mirroring the shim's `BRepAlgoAPI_Cut` `IsDone()` guard). **Fix:** shrink
  the `tool`, or `move`/`rotate` it so it only overlaps the part of the `base` you mean to remove. (A `tool`
  that **misses** the `base` entirely — a no-op cut — is the hard error `E0468`, not `E0467`.)
  This guard needs a real kernel to measure, so it fires under the default `occt` build, not the stub.
- **`E0468` (geom): cut removed NO material (no-op cut).** A `cut(base, tool)` that leaves the `base`
  unchanged is a hard error (the no-silent-failures invariant), never a success on a cut that did
  nothing. It is MEASURED with the real kernel: the volume of the base before and after, and, where the
  difference is less than a millionth of the base, the volume that tool and base share. So a small hole in
  a large base is cut (Ø10 mm, 10 mm deep, in a 1 m block), however little of the base it is. The message
  names the cause:
  - `the tool does not reach the base`: they share no volume; touching is not enough. **Fix:** `move` /
    `rotate` the tool so that it overlaps the material you mean to remove, or use `cut_opt` where a miss is
    fine.
  - `the tool overlaps the base: the kernel handed the base back unchanged`. **Fix:** weld an operand that is
    a group of solids (a `union`, a pattern) into one with `fuse` first, or cut one solid at a time.
  - `whether the tool reaches the base cannot be told`: the kernel could not measure one of these volumes.
    **Fix:** change how the two solids meet, or cut in simpler steps.

  A `tool` that fully **contains** the base (an empty result) is `E0467`, not this. This guard needs a real
  kernel to measure, so it fires under the default `occt` build, not the stub. An operand whose solids
  overlap *each other* is `E0417`.
- **`E0469` (check / geom): degenerate cone.** A `cone(base_diameter, top_diameter, height, axis)` whose dimensions
  cannot build a valid frustum. Rejected before any geometry is built (the no-silent-failures
  invariant) is any of: a non-positive `height`; a **negative** diameter; **both** diameters zero (a
  zero-radius "cone" is a line with no volume); or the two diameters **equal** — an equal-Ø cone is just a
  cylinder, so it is rejected so authors reach for `cylinder` instead. Exactly **one** diameter `0` is
  **valid** — that is a true point-tipped cone (e.g. a 90° countersink tip). **Fix:** make the two diameters
  differ and positive (or set exactly one to `0`), and give a positive `height`; for a straight bore use
  `cylinder`. `datum check` reports it too, and so does a build without OCCT (it needs no kernel).
- **`E0470` (draw): drawing projection produced no visible edges.** Fired by `datum draw` (`project_drawing`)
  when the emitted deliverable HLR-projects **zero** visible edges in **every** one of the four standard
  views — a degenerate or empty solid. A no-silent-failure guard: a blank SVG is never written. (A drawing
  with ≥1 non-empty view is written normally; a single dropped view is surfaced as a `note:` line, not an
  error.) **Fix:** this is not a normal source bug for a real part — emit a non-degenerate solid (the same
  deliverable `build -o part.step` would export). It can only fire on a solid that projects nothing at all.
  `datum draw --exploded` has one view, so there it also fires when the kernel cannot project it, with the
  kernel's reason.
- **`E0471` (draw): `--color` shaded render failed for every view.** Fired by `datum draw --color`
  (`project_drawing_with`, shaded mode) when not **one** of the four views produced a shaded raster —
  typically no kernel / no GL in a headless run. A no-silent-failure guard: rather than silently degrade to
  a grayscale line drawing while reporting success, it errors, and the message carries the first
  shaded-render warning so you can see why. (A PARTIAL failure — ≥1 view rendered — is allowed; the dropped
  views surface as `note:` lines.) **Fix:** on Linux / FreeBSD the OCCT renderer is GLX (it renders offscreen into an FBO, but needs an X server):
  with `DISPLAY` unset datum starts its own private Xvfb, so install it (`sudo apt install xvfb`), point
  `DATUM_XVFB` at an Xvfb executable, or set `DISPLAY` — or drop `--color` to emit the wireframe line
  drawing. (macOS renders through its own OpenGL and needs neither `DISPLAY` nor Xvfb; there the message
  names the GL failure itself.)
  Also, in the viewer and in `datum draw --color-by`: **`` `<part>` cannot be shown: … ``** — the part was
  built, but the kernel could not mesh it, so the picture is without it. A warning as long as anything else
  is shown. **Fix:** change the step that made the bad faces (often a fillet almost as big as the part is
  thick).
- **`E0484` (draw): a `--section` plane cannot produce a section view.** Fired by `datum draw --section
  <axis>=<offset>` (localized at the drawn part's `emit`), never a blank or silently-wrong view, when the plane
  `p[axis] = offset` (a) lies **outside** — or exactly on the boundary of — the part's measured extent along
  that axis (the message names the extent, e.g. `its X extent is 0..80 mm`); (b) **cuts no material** (it
  passes through a gap between separate bodies of a `union`); or (c) lies **on a planar face** of the part
  (e.g. `z=10` on a slot floor at `z = 10`) **and** neither nudged plane works. An on-face plane is normally
  NOT an error: the drawing cuts 0.01 mm past the face instead — first toward `+axis`, then `−axis` — labels
  the view `SECTION Z=10 (CUT AT Z=10.01: PLANE ON A FACE)` and prints a `note:`. Only when both nudges fail
  (each is outside the part, also on a face, or cuts nothing) is it `E0484`, listing every plane tried and
  why. More than 8 sections on one sheet is also `E0484` from the API (the CLI rejects it earlier as a usage
  error, exit `2`, like a malformed spec such as `q=1`, `x=inf` or `x=3cm`). **Fix:** pick an offset strictly
  inside the extent and clearly inside the material, or move it onto a body. `datum draw --color-by` gives
  `E0484` too, exit `1` and without a source line, when its one `--section` plane misses the whole design.
- **`E0785` (draw): there is nothing to pull apart.** Fired by `datum draw --exploded` (localized at the
  `emit`) when the emitted deliverable is a single part. `reference(…)` geometry is not mounted, so one part
  beside it is still one part; a living hinge is one print, its two halves are no two parts. Nothing is
  written. **Fix:** draw it without `--exploded`, or emit the assembly it belongs to.
- **`E0472` (geom): a mounted part pair interpenetrates — an impossible start (assembly-motion inference M1).**
  Before inferring an assembly motion (`robot-plan --infer`), the two solids' as-imported "mounted" poses are
  checked for interference: a `common_volume` **above the tolerance budget** means the parts already overlap in
  the supposedly-assembled state, which is physically impossible — so it is a **hard rejection of the input**,
  never a plan built on an impossible pose (distinct from the unmeasurable `E0481` Indeterminate). **Fix:** the
  imported bodies are modeled overlapping — separate them into their true mounted (touching, not overlapping)
  poses before inferring, or fix the source geometry so the assembled state has only surface contact.
- **`E0473`/`E0474`/`E0475`/`E0476`/`E0477`/`E0478`/`E0479`/`E0491` (configure): usage errors of `datum configure` (exit `2`, only `E0476` exit `1`).** These
  are CLI-side invocation errors (like the `draw` extension guard), reported before the viewer starts — the
  evaluator never sees a malformed `configure` call. **`E0473`**: the part function could not be
  determined — pass `--fn <name>` (`--fn <alias>::<name>` for a `pub fn` of an imported module; a private or unknown one is `E0473` too), or ensure the **first** `emit` in `fn main` emits a user function's result (local or `alias::name`): `emit f(…)`, `emit x` after `let x = f(…)`, or a field of such a result (`let k = f(…); emit k.part;` / `emit k.part`), each name traced to its LAST earlier top-level `let` (a name bound by `let (a, b) = …` is not traced; an `emit` that traces to no call is skipped). **`E0475`**:
  the chosen function has a parameter that is not a number of a **named dimension** (`Length`, `Angle`,
  `Count`, `Dimensionless`, `Area`, `Volume`, `Mass`, `Time`, `Force`, `Stress`, `Torque`, `Stiffness`,
  `Density` are all tunable) — a `Solid`/`Profile`/`Axis`/`Bool` arg, a list, a tuple or a struct the parameter panel
  cannot tune. `configure` pins **every** argument to a value, so such a parameter makes the function
  non-configurable. (A `Text` argument does not: it keeps its default and is not offered.) **`E0476`**: the generated wrapper does not compile against the original — the
  Go-style private sibling needs the part to live in a clean **single-module directory** so sibling
  visibility resolves it; move the part into its own folder. **`E0477`**: a malformed `--set name=value`
  override (unknown argument, a `Text` argument, which is written in the source, a value whose unit does not match the argument's dimension, or a
  **non-finite** value such as `inf`/`nan`). The units of each dimension: `mm` (or a bare number) for a
  `Length`, `deg`/`rad`, a bare number for a `Count`/ratio, `N`/`kN`, `MPa`/`GPa`, `mm²`, `mm³`,
  `N·mm`/`N·m`, `N/mm`, `kg`/`g`/`t`, `s`/`ms`, `g/cm³`/`kg/m³`/`t/mm³` (`²`/`³`/`·` also as `2`/`3`/`*`);
  e.g. `--set f=20mm` for a `Force` reports ``error: [E0477] `f` is a Force — use N or kN (got `mm`)``. The viewer reports it
  too, for a value tried on a whole design (`c.tb`), at the number in the source the value was meant for. **`E0478`**: a
  **required** parameter (one with **no default** at all — not a derived default, which computes itself) has no
  value at generate time, so the wrapper would have nothing to write for it (the old silent-`0mm` hole).
  **Fix:** pass `--set <name>=<value>` or set it in the parameter panel. For example, a part `fn tiny(w: Length) -> Solid`
  with no default for `w`, run headless with no `--set`, reports
  `error: [E0478] required parameter `w` of `tiny` has no value — pass `--set w=<value>` or set it in the parameter panel`.
  A `Text` parameter without a default is `E0478` too, and only the source can give it one.
  **`E0474`**: a STRUCT parameter or module `context` (LANGUAGE.md §3.7) is tunable only through
  its default CONSTRUCTOR call — `c: Cfg = cfg()` with `pub fn cfg(tb: Length = 3mm, …) -> Cfg` —
  flattened into one row per constructor parameter (`c.tb`); `E0474` names why this one cannot:
  it has no default, its default is not a call of a user function (a struct literal, a variable),
  the default call passes a non-constant argument, the constructor lives in another module than
  the function (or is private to an imported one), or — at export — the emitted call passes it a
  value that is not a call of its constructor. **Fix:** give the struct a constructor with number
  parameters and default arguments and use `cfg(…)` as the default (and as the value passed).
  **`E0491`**: the constructor of such a parameter takes a parameter that is neither a `Text` nor a
  number of a named dimension (`b: Solid`, a list, a struct) — message `` `c.b` cannot be a parameter: the
  constructor `mk` of `c` takes `b: Solid` … ``. **Fix:** build that value INSIDE the constructor
  from number parameters. (Both are configure / export usage errors, exit `2`.)
  **`E0479`**: the file at `-o` already exists and holds what a Save in the panel (or `--headless`) would
  destroy, so `configure` refuses and leaves it as it is. Either it is **not** one of our generated wrappers: it
  does not open with the ``// GENERATED by `datum configure` `` header, or it holds anything `configure` would not
  have written, such as a parameter of the wrapper, a comment, a second function, or a value that is not a plain
  number (another number is fine, it is taken over). Or it is the wrapper of **another function that is still
  there**, in this design, in another one of the same folder or in one beside the file at `-o`: the file is the
  only record of that function's values. The message names the function. It is refused too when the function **may**
  still be there, and the message says why: a design in one of the two folders has errors, or no design lies beside
  the file. And so is a wrapper with a text that `configure` would not write there: `--set` and the panel set only numbers,
  so somebody wrote it into the file, or the source has another text since. **Fix:** write the text you want in the
  source and take it out of the file. (The existing wrapper of the *same* function is instead re-read to
  re-seed the panel's pins, so a returning user's tuned values survive. Any other edit of the source never blocks: values
  the part has no parameter for any more are dropped with a note, and the wrapper of a function that is certainly
  gone, one that was renamed for example, is replaced with a note that names its texts. While the wrapper of another function is in the way the
  viewer still shows the part; only Save is refused, and the panel says why.) **Fix:** point `-o` at a fresh path or the previously-generated
  wrapper, or rename or move the file that is in the way. **Fix (all):** correct the invocation; none of these is a source bug. (While the viewer is open, a
  part function that is renamed or gets an untunable parameter is an edit like any other: the build is rejected with
  `E0473` / `E0475` / `E0474` / `E0491`, and the last good one stays on screen. A generated wrapper that fails to
  *recompile* for a genuine source reason surfaces the normal source E-code, exit `1`, with the file kept. In
  particular a parameter **default that fails to evaluate** — a divide-by-zero or unit mismatch inside a
  derived default — is that source case: it surfaces its real spanned E-code at exit `1`, not a usage code.)
- **`E0480` (geom): a `fuse` was degenerate (fewer than two solids, or an empty weld).** `fuse(a, b, …)`
  boolean-welds 2+ solids into ONE connected body. The lowering rejects it when there are **fewer than two**
  real solids to weld (a fuse of a single body is meaningless), or when the boolean union **collapses to an
  empty solid**. A no-silent-failure guard, mirroring the degenerate-`cut` guard (`E0468`). **Fix:** pass two
  or more **non-degenerate** solids that overlap (or touch) so the weld produces a single connected body; if
  you only have one body, use it directly (no `fuse`).
- **`E0481` (geom): a mounted part pair has no single mating axis (assembly-motion inference M1).** When
  `robot-plan --infer` recovers the assembly MOTION from mounted geometry, a part PAIR mates only if their
  dominant-cylinder axes are **coaxial** (colinear within tolerance) AND the parts are **in contact** AND the
  extraction sign is **decidable** (the two centroids have an axial offset to orient it). This fires when none
  of those hold: the axes are offset-parallel/skew (the biggest cylinder is a housing/roundover, not the mate),
  a measurable clearance gap separates the parts (no mate to reverse), or the centroids project to the same
  point on the axis (an undecidable `+θ`/`−θ`). An **honest Indeterminate**, never a confident wrong axis. (No
  dominant cylinder at all, or an ambiguous one, is caught earlier as `E0450`/`E0451`.) **Fix:** this is not a
  source bug in the datum sense — the imported bodies simply do not present a single recognizable coaxial mate;
  give the parts a clear shared mating cylinder in contact, or declare the connector explicitly (the authored
  `bayonet`/`connect` path) instead of inferring it.
- **`E0482` (geom): a mounted pair's straight separation is undecidable (assembly-motion inference M2).** After
  M1 recovers the mating axis, M2 asks whether a **straight pull** along it separates the moving part from the
  statics — a CONSERVATIVELY-sampled clearance sweep (the inter-sample step bounded by the **measured** feature
  size, not a flat 2 mm, so a thin trapping feature cannot hide between two samples). This fires when that pull
  can be neither confidently cleared nor confidently blocked: a **near-contact / unmeasured sample** (e.g. no
  kernel — the no-OCCT `check` path), or **no safe sampling step establishable within the bounded cap**. An
  honest Indeterminate — never a silent "slips apart" (a clear pull is a slip mate `[Insert]`; a confident
  collision is a *trapped* joint handed to the M3 twist search, not this error). **Fix:** not a source bug in
  the datum sense — measure on a real kernel, or give the parts a cleaner mating feature so a straight
  separation is unambiguous; a genuinely trapped bayonet is expected to be *Trapped*, not `E0482`.
- **`E0483` (geom): a `fillet_in` / `chamfer_in` region selects no usable edge set.** The region-selected
  round/bevel only touches edges that lie **entirely** inside-or-on **one** solid of the `region` (9 — or, for a
  curved edge, 33 — evenly spaced samples, endpoints included, plus every piece of the edge between its exact
  crossings with that solid's boundary, within `1e-4` mm) **and** are sharp edges between two distinct faces
  (cylinder seams, already-smooth edges such as an earlier fillet's boundary, and ridges shallower than ~5.7°
  are skipped). It fires when (a) **no** edge qualifies — the region misses the
  part, is too small to enclose a whole edge, or straddles the edge's ends; (b) the kernel would **propagate**
  the round along a **tangent-continuous chain** (a rounded-end slot's mouth: line → arc → line) to edges
  **outside** the region — never rounded silently — or would silently **decline** a selected edge as too
  smooth; or (c) the region is not a valid closed solid (no volume,
  inverted, or unclassifiable). **Fix:** (a) enlarge/move the region box so it fully encloses the edges you
  mean (a thin box hugging them, a couple of mm past each end, is the idiom), e.g.
  `move(box(74.0mm, 16.0mm, 4.0mm), 3.0mm, 12.0mm, 48.0mm)` around a 70×12 slot mouth at `z = 50`; (b)
  enlarge the region to cover the **whole** tangent chain (the entire mouth loop); (c) build the region from
  `box`/`cylinder` solids. The message names the edges involved by midpoint and length (e.g.
  `(20, 12, 20) L=20mm`, fixed geometric order, at most 8): for (a) the sharp edges that **cross** the region's
  boundary — the edges to cover — or "no sharp edge of the solid even touches the region"; for (b) the edge
  where the chain **leaves** the region plus the edges outside it, or the declined edges. The kernel cannot
  end a round part-way along a tangent chain, so (b) is fixed by covering the chain, never by shrinking it.
  A kernel failure on a non-empty selection is `E0430` (fillet) / `E0433` (chamfer), not `E0483` — its message
  lists the selected edges and diagnoses the failure: the fillet kernel's failing tangent chain(s) (with
  status, e.g. `no start solution`) and problem corners, or — when the kernel names none and there are several
  chains — which chain fails on its own, or that each rounds alone and they fail where they meet (split the
  region into one call per chain). Reduce the size for the chain named; a non-positive size is `E0429` /
  `E0432`.
- **`E0485` (eval): a math function was called outside its domain.** Fired by the evaluator (so plain
  `datum check` reports it, at the call) for `tan(θ)` with `|cos θ| < 1e-12` (a pole: `tan(90deg)`,
  `tan(-270deg)` — in f64 `cos(π/2)` is `6e-17`, so an exact-zero test would silently return `1.6e16`),
  `sqrt(x)` with `x < 0`, `atan2(0mm, 0mm)`, and `asin(x)`/`acos(x)` with `x` outside `[-1, 1]`
  (a computed ratio within 1e-12 of ±1 is read as exactly ±1). **Fix:** the angle/argument is usually a derived value
  that crossed a limit — guard it with a `require(...)` on the driver (`require(draft < 89deg);`) or
  restate the geometry (`atan2(rise, run)` instead of `tan` when the run can be zero). A wrong argument
  *dimension* (`sin(1.0mm)`, `sqrt(4.0mm)` — `sqrt` needs even exponents, e.g. an `Area`) is typeck
  `E0100`, not `E0485`.
- **`E0486` (eval) flags an invalid profile at its call.** For a `polygon_profile`
  or `spline_profile` landmark loop, the message names the 0-based point or
  edge indices (`edges 0–1 and 2–3 … cross or touch`). **Fix:** list each corner ONCE (do not close the loop
  by repeating point 0); keep the outline a single simple loop — no figure-eight, no vertex resting on
  another edge, no spike that doubles back along itself; ≤ 1024 points.
  For `outline_profile`, use two or more segments, each a `line_to(end)` or
  `arc_through(through, end)`. Avoid collinear arc points. The sampled loop must
  be simple and fit the same 1024-point limit (64 chords per turn, rounded up,
  minimum two per arc). For `sector_profile`, use increasing positive radii and
  an end angle strictly between the start angle and one turn beyond it.
- **`W0486` (eval, advisory)** reports the centre, radius and span of a circular run
  in `polygon_profile` once per call site, including loft sections. At least four successive points
  must follow the circle in one direction, with radial error at most `1e-8` times the radius,
  stepping at most 60° at a time. Full loops with fewer than eight vertices are
  exempt. Use `circle_profile(diameter)` for a centred circle or `outline_profile`
  with `arc_through` for a curved edge. Ignore this warning for intentional facets.
- **`E0487` (geom): an `offset_profile` collapses or splits the outline.** An inward (negative) offset
  deeper than the outline's narrowest half-width leaves no loop, or pinches a waist into several loops.
  **Fix:** reduce `|distance|`, or offset a wider outline. (An outward offset never collapses.)
- **`E0488` (eval / geom): a `fillet_profile` radius is unusable.** On a corner-addressable base
  (`polygon_profile`, `rect_profile`, `regular_profile`) the fit is exact and checked at the call: a
  corner whose edges meet at angle `α` consumes `r / tan(α/2)` of both edges (`r` at a 90° corner), and
  each edge must hold the setbacks of both its ends — the message names the two corners and the edge
  length. Per-corner lists go in authored point order (rect: CCW from the lower-left; regular: CCW from
  the `+Y` vertex), `0mm` keeps a corner sharp. **Fix:** reduce the radius (or round only some corners);
  give exactly one radius per corner. Use a single radius for `outline_profile`, `sector_profile`,
  `offset_profile` and `fillet_profile` results.
  Don't fillet a `circle_profile`/`rounded_rect_profile`.
- **`E0489` (geom): a `mirror` with a zero plane normal.** `mirror(s, nx, ny, nz)` reflects across the
  plane through the origin whose normal is `(nx, ny, nz)`; `(0, 0, 0)` has no direction. **Fix:** name
  the normal of the mirror plane — `1, 0, 0` mirrors `x → −x` (across the YZ plane), `0, 0, 1` mirrors
  `z → −z`.
- **`E0490` (geom): an `intersect` is empty.** The two operands are disjoint or only share a face/edge,
  so their common volume is zero — never returned as an empty solid. **Fix:** move the operands so they
  overlap (check the `move` offsets — a common slip is offsetting by the full size instead of half).
- **`E0492` (eval / geom): a sphere with a non-positive diameter.** `sphere(d)` builds a ball of
  DIAMETER `d` centred on the origin; `d <= 0` has no volume. Reported at the call (plain `datum check`
  catches it); a kernel failure building the sphere carries the same code. **Fix:** give a positive
  diameter (`sphere(12.0mm)`; note it is a diameter, not a radius).
- **`E0493` (geom): a revolved profile crosses its axis.** `revolve(profile, angle[, axis_offset])` spins
  the profile about the line parallel to its local `+Y` axis at `x = -axis_offset` (the profile's own
  `+Y` axis when the offset is omitted). A profile reaching more than 1e-6 mm to BOTH sides of that axis
  would sweep through itself; the message gives how far it reaches on each side. The kernel decides
  this, so it fires at `build`/`verify`/`export`, not `check`. `rect_profile`/`circle_profile`/… are
  centred on their origin, so they always cross the default axis. **Fix:** pass an `axis_offset` of at
  least the profile's half-width (`revolve(circle_profile(4.0mm), 360deg, 20.0mm)` — a torus of major
  radius 20 mm), or draw the section with `polygon_profile` at `x >= 0` (`x` = radius, `y` = height).
  A non-finite `axis_offset` (only reachable through an overflowed computation) is also `E0493`.
- **`E0494` (eval): a degenerate point path.** Fired at the call (plain `datum check` reports it) by
  `point_path(points, up)` / `closed_point_path(points, up)` for: fewer than 2 points (a closed path
  needs 3) or more than **10000**; two consecutive points closer than 1e-4 mm (a repeated point — for a
  `closed_point_path` this includes repeating the first point at the end: a loop closes by itself); a
  closed path whose points all lie on one line; an `up` that is zero (`(0, 0, 0)`); a per-point `up`
  list whose length differs from the point count; or two consecutive per-point `up`s more than 90° apart
  (a loop's last and first included). The message names the point/direction indices and the fix.
  **Fix:** as the message says — drop the duplicate, add an off-line point, give one `up` per point,
  or insert intermediate points where `up` turns.
- **`E0495` (geom): the point-path sweep frame degenerates.** The profile's local `+Y` follows `up` with
  its along-path part removed, so the path must never run (within 1°) along the `up` in force there:
  `the path runs parallel to `up` near (x, y, z)`. A single fixed `(0, 0, 1)` therefore cannot frame a
  path that climbs VERTICALLY (a tower); `the `up` directions turn too fast near …` is a per-point blend
  that collapses between two points. Fires at `build`/`verify`/`export`. **Fix:** give `up` one direction
  PER POINT that turns with the path — e.g. on a climb at angle φ in the X-Z plane use
  `(-sin(φ), 0, cos(φ))`, so `up` stays perpendicular to the travel — and add points where it turns.
- **`E0496` (geom): the sweep along a point path or `segment_path` would self-intersect.** `the sweep folds on itself near
  (x, y, z): the path bends at radius R mm there but the profile reaches E mm toward the bend` (a bend
  tighter than the section), `the swept solid intersects itself near …` (two non-adjacent stretches of
  the sweep touch or overlap — a figure-eight, a coil whose turns are closer than the section), or `the
  spine has a cusp …` (the points double back). Fires at `build`/`verify`/`export`. **Fix:** widen the
  bend (spread the points, a larger radius), shrink the profile, or route the stretches farther apart.
- **`W0491` (geom, warning): a `cut_opt` removed nothing.** `cut_opt(base, tool)` is the optional cut:
  when the tool's measured overlap with the base is zero it returns the base unchanged and warns
  instead of failing. **Fix:** nothing, if the miss is intended (that is what `cut_opt` is for);
  otherwise move the tool so it reaches the base — and use plain `cut` to make a miss the hard `E0468`.
  A `cut_opt` that overlaps the base yet removes nothing is still `E0468`; with an operand whose solids overlap
  each other it is `E0417`.
- **`E0420` (assembly): gear hub unsupported.** A gear that meshes with 3+ gears. **Fix:** restructure
  as a gear **chain** (each gear meshes with at most two neighbours), which is supported.
- **`E0417` (geom): the geometry kernel returned a wrong solid.** A `cut`, `fuse` or `intersect` ran without
  reporting a failure, and its result contradicts its operands. Every boolean is compared with them:
  - **Volume.** `cut(a, b)`: between a − b and a. `fuse`: between the largest operand and the sum.
    `intersect`: at most the smallest operand. Allowed error: 1e-6 of the operands' volumes together, and
    whatever the measured volumes may be off by (normally less than 1e-9 of them, on a banked sweep
    too). A result whose volumes are not known closely enough to tell is an error without a code:
    `the result cannot be compared with its operands: …`. An operand with an open surface beside its solids
    (a sheet in an imported STEP file) has no volume to compare; the faces of its solids are still checked.
  - **Faces.** The kernel splits the operands' faces where they meet and keeps or drops each piece. A piece
    outside the other operands has to bound a `fuse`, a piece inside them has to bound an `intersect`, and
    so on. One point of every piece is compared with the other operands. Where it lies within 0.001 mm of
    their surface, two points 0.005 mm beside the piece are looked up in the operands and in the result. At
    an edge that the boolean made, the faces have to meet: a way from the one to the other that leads more
    than 0.1 mm away from them is a gap.
  - **Lines.** Where two faces cross, one line has to cut both, and of the pieces on either side of it one
    bounds the result. The places are found without the kernel. What two faces hold between them beside a
    lost line counts from 0.002 mm; a line may run up to 0.1 mm beside the place. Where faces come so close
    in so many places that not all could be looked at, where a line runs along an edge of a face and points
    beside it do not tell, and where edges were drawn (below), the volume of the result has to be the one that
    the operands' surfaces give without a boolean.

  - **What the operands share**, where one of them is made of triangles (a tessellated STEP) or of as small
    plane faces (a gear). It is measured on the faces, without a boolean, and the volume of the result has to
    be what follows from it.

  A result that is an open surface is no solid either, unless an operand was one.

  A boolean that fails one of the first three tests is made again with edges drawn across the faces
  where they cross, up to 7 times (fewer where hundreds of faces come near each other). It is an error only
  when none of them is right.

  The message names the boolean and the volume, the operand and a point on the face, or a point on the line.
  It has four causes:
  - **An operand is a group of solids that overlap each other**, a `union` or a pattern whose copies run into
    each other. The kernel never splits the solids of one operand against each other: a `fuse` with such a
    group returned without it. The message then says so and names the operand. **Fix:** weld the group with
    `fuse` first. A group of separate solids is fine.
  - **An operand is an STL mesh.** It is a surface without a solid. The kernel removes the triangles inside
    the tool and closes nothing. **Fix:** import the part as STEP.
  - **An operand is made of triangles.** Of two such bodies that lie nearly in one place the kernel can lose
    all that they share. The message gives both volumes. **Fix:** bring the part as a STEP file with surfaces.
  - **The kernel failed.** OpenCASCADE can lose a section line where two curved or twisted walls nearly
    coincide, or pass each other by a few thousandths of a millimetre. **Fix:** change how the operands
    meet, so that their walls no longer run almost into each other: let them overlap further, end one at the other's end face instead of a little inside it, or make
    the walls in the overlap truly the same.

  A collision check that meets it is INDETERMINATE, never clear. So are `interference` and `clearance`
  where what they find is not what the faces of a body made of triangles enclose.
- **`E0410`/`E0411`/`E0412`/`E0413`/`E0414`/`E0416` (geom, stub): unmeasurable/unrenderable without OCCT.**
  These appear only on a build **without** the `occt` feature
  (`distance`/`common_volume`/`volume`/`bounding_extent`/`project_hlr`/`render_shaded` — the last is the
  `datum draw --color` OCCT shaded-render op). **`E0415` is retired** — it was the old `project_faces`
  painter's-fill stub, removed when `--color` became a shaded render. **They are not source bugs** — see
  §8's invariant.

---

## 6b. Phase: check / DFM — the buildability `E05xx` band

Design-for-manufacture (DFM) checks are the buildability pillar (VISION.md Pillar 6): the compiler
MEASURES a manufacturability obligation directly off the symbolic IR and **REJECTS** a part its
**declared** fabrication process cannot make. They run in the `check` phase (so `datum check` and
`datum build` both honor them) and produce localized `E05xx` codes. Unlike the obligation engine, a
DFM violation is a **hard compile error** — an unmanufacturable part is not shipped.

A DFM rule fires **only** when the emitted deliverable names a known built-in process that declares
the relevant threshold, and only on the robust symbolic pattern it measures — so a process-less
program (or a shape the rule cannot unambiguously measure) is never falsely rejected.

| code | meaning in **check** (DFM) |
|---|---|
| E0500 | `minimum wall …mm is below <process> min_wall …mm` (a bored cylinder's wall is too thin for its process) |

- **`E0500` (check, DFM): minimum wall too thin.** A `bore_hole(cylinder(outer_d, …), bore_d, …)`
  whose remaining wall `(outer_d − bore_d) / 2` is below the declared process's `min_wall`
  (`fdm` 1.2mm, `sla` 0.6mm, `cnc_mill`/`turning` 0.8mm, `casting` 3.0mm). The part cannot be made on
  that process. **Fix:** widen the outer diameter, shrink the bore, or choose a finer process (e.g.
  `sla`). The error localizes to the `bore_hole(...)` call. A wall exactly at the threshold passes
  (`>=` semantics). Only a bore drilled into a **plain cylinder** is measured — a gear-blank bore or a
  compound has no single wall and is conservatively skipped.

### E0515 — invalid surface trim

Each UV interval of `trim_surface` needs increasing dimensionless bounds between 0
and 1, inclusive. For nested trims, express the bounds as fractions of the current
face's domain. A kernel failure to construct the bounded face also reports E0515.

### Path frames — `E0520`–`E0528` (`segment_path`, `path_length`, `path_point`, `sub_path`, `on_path`, `trace_path`, `path_stations`, `rolling_stations`, `rack_along`, `rail_along`, `rack_drive`; LANGUAGE.md *Path frames*, §9.5)

All of these fire in plain `datum check` (the frames are computed without the kernel), with the
span on the call or the offending argument; `E0525` / `E0526`'s operand checks at the call,
`E0526`'s geometry and `E0527` on the assembled pose of every deliverable that holds the drive.

### E0520 — a path range or station is unusable

An arc length `s` off an open path (`on_path` needs `0 <= s <= path_length(path)`; only a
closed path wraps), a range `[s0, s1]` that does not lie on the path (`0 <= s0 <= s1 <= length`;
on a closed path `s1` at most one lap past `s0`), `trace_path` with `s1 <= s0` or a frame-fixed
point that moves less than 0.001 mm, a non-positive `path_stations` pitch, a `sub_path` shorter
than 0.001 mm, a `sub_path` / `rack_along` of an `arc_path` / `helix_path` (only a point path or a
`segment_path` has stretches: build the arc with the angle you need), `sweep_sections` along a `sub_path` (lowering), or a
`rack_along` tooth range longer than its closed loop. **Fix:** keep the arc lengths inside
`[0, path_length(path)]`, give `s1 > s0` and a positive pitch, or use a point path.

### E0521 — the path frame is undefined

A path query needs the upright frame at every arc length it reads, and the frame is undefined
where the path runs (within 1°) along the `up` in force, where a per-point `up` blend collapses,
or at a cusp — the same conditions that make the sweep `E0495` / `E0496` at build time, found
here at `datum check`. Also a `sub_path` sweep whose base path has such a defect (lowering).
**Fix:** give `up` one direction per point that turns with the path (see `E0495`), or remove the
cusp.

### E0522 — a traced line stalls or needs too much

`trace_path` / `path_stations` / `rack_along` follow the line of a frame-fixed point; it STALLS
where the point sits on the axis the frame turns about (its speed drops below 1/1000 of the
spine's: no spacing along it is defined), `path_stations` (also `rolling_stations` / `rack_along`, however small the pitch) would return more than 10000 stations,
a `trace_path` cannot follow the line within 0.001 mm with at most 10000 points, or the line's
arc-length table needs more than 2 000 000 pieces. **Fix:** trace a point off that axis, use a
larger pitch or a shorter range.

### E0523 — a `rack_along` tooth parameter is unusable

A non-positive module or face width, a negative backing, a `backlash` outside `0 … π · module / 4`
(half the tooth's thickness), a pressure angle outside `(0°,
32.14°)` (steeper flanks of the ISO 53 rack meet before the root: `π/4 − 1.25·tan α` must stay
positive), a non-finite pitch point, or a zero tooth direction `(dx, dy)`. **Fix:** the
`spur_gear` values the rack meshes with (e.g. `1.0mm, 20deg`), a positive width, a `backlash` of
at most `π · module / 4`, a non-zero direction in the profile plane.

### E0524 — the path is too tight for the rack

`rack_along` sets each tooth gap in the moving frame at its station; in a bend too tight for the
tooth form two neighbouring gaps leave less than `0.1 · module` of tooth between them (or
overlap), or the band's section reaches past the centre of a bend (it would fold). The message
names the arc length `s` and both gap stations. **Fix:** widen the bend there, use a smaller
module, or put the pitch line (and the teeth) on the outside of the bend.

With a pitch point OFF the profile plane (`(x, y, z)`, `z ≠ 0`) the band is the profile-plane
band swept `z` further along; where the path's frame turns over `z` (a curve, a climbing turn
with a fixed `up`) that band stands off the gaps set in the frame at their stations — a gap off
it along the teeth or across the face width, or turned from it, by more than three quarters of
what the gaps reach past it would cut a shallow pocket or nothing. The message names the `s`
and how far off it is. So does a band that ends outside the rack's first or last gap (a pitch
point far off the path as well): it would cut the end tooth short. **Fix:** keep `z = 0` (put the carriage's reference station at the
pinion's pitch point), or keep the offset rack to straight stretches.

### E0525 — a `rail_along` carriage is not on its path, or its range leaves the path

`rail_along(track, carriage, path, lo, hi [, at])` takes the track SOLID the path is drawn in,
the carriage's LOCATED interface, the path and arc lengths along it (5 or 6 arguments). At its
modeled pose the carriage's located frame must coincide with the path frame at some arc length
— its origin within 0.001 mm of the spine point, its axes within 0.0057° of the path frame's
(`+Z` along the path, `+Y` its up), compared in the coordinates the track's path is drawn in. The
message gives how far off it is and the nearest `s` (e.g. `its origin is 2.0000mm from the path
frame at the nearest arc length s = 77.6092mm`). On an open path the range `lo .. hi` must lie
on it (`0 <= lo < hi <= path_length(path)`). **Fix:** place the carriage's locator with
`on_path(marker, path, s)` (and model the carriage in the same frame, e.g. with `on_path` too);
keep the range on the path. (A range with `lo >= hi`, an `at` outside it, or a modeled `s`
outside it without `at` is `E0773`.)

### E0526 — a `rack_drive` that does not resolve, or a pinion not on the rack's pitch line

`rack_drive(rack, pinion)`: the rack must hold exactly one `rack_along` rack, the pinion exactly
one `spur_gear` (a helical gear is refused) with the rack's module and pressure angle; exactly
one `rail_along` must travel along the rack's path (the same path value), and exactly one
`pivot` written BEFORE the `rack_drive` must have the gear's part on one side — a free pivot
(no `at`) that no other `rack_drive` drives. On the assembled pose: the rack is part of the
track's part and moved with the `rail_along`'s track solid (it is laid along the path the
carriage travels); the gear's axis lies along the rack's face width, on its pivot's axis, its
centre at the pitch point's `s` along the path — each within 0.001 mm, an angle counted by how far
it moves the gear's farthest point (the tip circle over the face width: 0.008° on a 6 mm tip
radius, 4 mm wide) — and the pitch radius `m·z/2` from the pitch line along the teeth's direction,
at most half a module outward (that is backlash) or a quarter of the module inward (the room
between tips and roots), an inward offset taking `2 · offset · tan α` of the rack's own backlash:
`the pinion is pressed into the rack` past either; its face
overlaps the rack's. Over the
`rail_along`'s whole range the pinion's contact (the rack's pitch point at the carriage's `s`)
stays on the rack's teeth, within half a tooth pitch (π·m/2) of its first and last tooth, measured
by the rolling advance, on a loop in the rack's own lap (it may cross the path's seam). A rack
all round a loop whose last tooth stands one pitch before its first holds any range; if it stands
further off (`its teeth do not close`), every lap shifts the rack's teeth by the excess against the
pinion's, and the range may cross the closure as long as they stay within half the backlash
(`E0527`'s limit, read at the pitch line; `datum assembly`'s motion sweep checks the real teeth
over the closure) in every lap it touches — an excess over the whole backlash, or a missing tooth,
is the rack's end. The drive's `rail_along` and
`pivot` must be in one emitted assembly: a deliverable holding only one of them is refused unless
another assembly holds both. **Fix:** what the message names — extend `rack_along`'s `s0 .. s1`
or shorten the `rail_along` range; for a rack round a loop, size the loop so its pitch line rolls a
whole number of tooth pitches a lap, or give the mesh more backlash; emit the track, the carriage and the pinion in one
`assembly(..)`; for a misplaced pinion, place it with `on_path` at the carriage's `s`, its centre at
`(x, y) + (r + offset)·(dx, dy)` of the rack's pitch point, its axis across the rack.

### E0527 — the pinion meshes the rack out of phase (a tooth on a tooth)

On the assembled pose the rack tooth nearest the pitch point sits further off the middle of the
pinion's gap than half the backlash (`2 · offset · tan α` from the centre offset plus
`rack_along`'s own `backlash`, shared by both flanks): the teeth would collide, at worst tooth
on tooth. On a loop that is the tooth of the rack's own lap, also past the path's seam. The rack's teeth are spaced by the pitch line's rolling advance from `s0`, the
pinion's by its pitch; the message gives the error along the pitch line, as a fraction of a tooth pitch, and the turn of the pinion about its own axis (or
the move of the rack's first tooth) that fixes it. **Fix:** turn the pinion by the stated angle
(a half-tooth turn is `180° / teeth`), or put the carriage's home at a tooth station
(`rolling_stations(path, (x, y, z), π·module, s0, s1)`) with a gap of the pinion facing the rack.

### E0528 — invalid segment path

Give `segment_path` a finite heading and at least one segment. Segment indices start at zero.
Use a positive length for `path_line` and a positive radius with a nonzero signed angle up to
360° for `path_turn` and `path_bend`. The optional transition length may range from zero to
the radius times the absolute angle in radians. A turn must be level. Use `path_bend` to bring
the grade back to zero before turning, keeping it strictly between −89° and 89° throughout.
No line or arc may be shorter than 0.0001 mm, no transition shorter than 0.0004 mm; where the
transitions leave a shorter arc between them, make them take up the whole curve. Shorten the segment list if it has over
2,500 lines, arcs and transitions, or transitions of over 10,000 points in all.

### Text on parts (`text_profile`, `label`, `import_font`)

### E0540 — a text that cannot be set

- **Too long.** A `Text` has at most **256** characters: `a text has at most 256 characters, this one has
  N`. **Fix:** a part takes several short texts; shorten this one or split it.
- **Nothing to set.** `the text is empty: it needs at least one letter`, or `the text has only blanks: …`.
  **Fix:** leave the text away where there is nothing to write: `if` around the `cut`.
- **A character without a letter.** `` the technical lettering has no letter for `€` (U+20AC), character 4
  of "M6 €" ``. It has the letters and digits, `ÄÖÜäöüß`, printable ASCII and `×±°Øµ`
  ([LANGUAGE §8.5](../LANGUAGE.md#85-text-on-parts)). With `font:` the message names the font file, and
  why a letter it has cannot be used. **Fix:** write it another way (`EUR`), or take a font that has it.
- **A mark of its own.** Some keyboards and files hold `ü` as a `u` and a mark: `… no letter for U+0308,
  character 3 of "Tu\u{308}r": it is a mark over the letter before it, type `ü` as one character`.
- **Letters that run both ways.** `` the letters of "אב 25" run from right to left, but `25` in it from left
  to right: datum sets a text one way only ``. With `font:`, a stretch between tabs and line breaks has
  Hebrew or Arabic letters, or Latin ones and digits, not both; signs and brackets go with either.
  **Fix:** a text of its own for each, placed beside each other with `text_width`.

### E0542 — an option of `text_profile` or `text_width` written wrong

The text and the letter height come first, without names. Everything else goes by name: `stroke:`,
`font:`, and for `text_profile` `align:` with one of the words `left`, `center`, `right`.
```
text_profile("M6", 5mm, 0.8mm)                     // [E0542] — write text_profile("M6", 5mm, stroke: 0.8mm)
text_profile("M6", height: 5mm)                    // [E0542] — the height has no name
text_profile("M6", 5mm, size: 1mm)                 // [E0542] — no such option
text_profile("M6", 5mm, stroke: 1mm, stroke: 2mm)  // [E0542] — twice
text_profile("M6", 5mm, align: middle)             // [E0542] — left, center or right
text_width("M6", 5mm, align: center)               // [E0542] — the width is the same with every align
```
`font` with `stroke` is refused as well, because the letters of a font have their own stroke. **Fix:** take
the call from the message where it shows one.

### E0543 — a letter height or stroke that cannot be made

- `letters are 0.1mm to 10000mm high, not 0mm`: the height is not positive, or absurdly small or large.
- `a stroke of 1.5mm is too wide: the openings of the letters close. For this text 5mm high it is 0.005mm
  to 1mm`. The largest stroke depends on the letters: a fifth of the height, less for `e`, `s` and `@`.
- `a stroke of 0.001mm is too thin: the dots of the letters get lost. …`: under a thousandth of the
  height, or under 0.001 mm.

**Fix:** take a stroke between the two numbers, or none: `height / 7` fits every text.

### W0540 — a text comes out mirrored (warning, non-fatal)

Between the text and the finished part there is an odd number of `mirror`s, so its letters cannot be
read. Message: `the text "LEFT" comes out mirrored: put it on the part after the mirror, or mirror the
text once more`; a second caret shows the `mirror`. It is told by `datum check` and by every command
that compiles the design, once for each text, also where the same text is in another part the right way
round. Turning a text, onto the underside too, does not mirror it, and two mirrors cancel out. A mirror
along the axis the letters are extruded on, `mirror(text, 0, 0, 1)`, gives the same letters and does not
count before the text is on a part. The exit code stays the same: a stamp or a mould wants its text
mirrored. In a design with over a million places to look at, one `W0540` names the part from which on it is
not known.

```datum
fn tag(t: Text) -> Solid { … }                      // a plate with the text t on it
let left = mirror(tag("LEFT"), 1, 0, 0);            // [W0540]
```

**Fix:** mirror the part first and put the text on the result.

### W0541 — the centres of letters fall out (warning, non-fatal)

A text is cut right through a part, and the centres of letters such as `O`, `A` or `8` are loose pieces.
Message: ``the centres of `O`, `A` fall out of part `tag`: the text "OK A" is cut right through it. Cut
the text less deep, or leave a bar across these letters``; a second caret shows the part. The finished
part is measured, from a cache too: a blind pocket, a centre that something holds again, a part that was
in several pieces before, and a raised text or an inlay give no warning. It comes from every command that
builds the part and prints the warnings of the build (`build -o`, `export`, `draw`, `inspect`, the viewer,
`verify` when it has obligations), not from `check`. The exit code stays the same. A laser-cut plate is refused with `E0512`
instead. **Fix:** a depth less than the thickness, or a bar put back across the letters:
`fuse(cut(plate, text), bar)`.

### W0542 — a value that is not zero prints as `0` (warning, non-fatal)

`label` shows three decimals, so `0.0002mm` prints as `0mm`. The text is made, the exit code stays the
same. Message: `` 0.0002mm is not zero, but a label shows it as `0mm` (three decimals): print it in a
smaller unit, `label(a / 1mm * 1000, "µm")` ``. It comes once for each argument, also in a loop. An
exact zero gives no warning. **Fix:** take the call from the message. Where the argument is divided by a
name or in several steps (`label(d / inch, "in")`), the message cannot tell the unit and shows only how
such a call looks. A value like `5.55112e-17mm` is what floating-point arithmetic leaves of a sum that
should be zero: print the zero itself.

### E0544 — a font file that cannot be used

The file of an `import_font` was read and refused. Message: `` cannot use the font `X`: … ``, then the
reason:

| reason | fix |
|---|---|
| there is no such file | the path is relative to the file with the `import_font` |
| it is not a file, or the file cannot be read | the path names a folder, or a file you may not read |
| the file was replaced by a link while the design was loaded | run the command again |
| it is larger than 16 MiB | make a subset of the font with the characters you need |
| with it the font files of this design are larger than 64 MiB together | import fewer fonts, or subsets of them; every file counts, also a copy or a second name (hard link) of one |
| the file is cut off | copy or download it again |
| it is not a TrueType or OpenType font | use the `.ttf` or `.otf` file of the font |
| it is a web font (WOFF) | convert it to `.ttf` or `.otf`, or take that file of the font |
| it is a collection of fonts | save the font you want as a file of its own |
| its letters have no outlines | a bitmap or colour font (emoji) has none: take another font |
| it does not say which character each letter shows, or how wide its letters are; it has no `H` and states no capital height, or states no distance between lines | the font lacks data that a text needs: take another font |

A path outside the project is `E0389`. "This source came without one" means that the source was
compiled as a bare string: a font is read when a design file or folder is loaded.

### E0545 — a text where one closed outline is needed

`offset_profile`, `fillet_profile`, `revolve`, `sweep`, `sweep_sections`, `loft` and `loft_sections`
need one closed outline. A `text_profile` has one or more for each letter. **Fix:**
`extrude` the text first and go on with the solid: `extrude(text_profile("M6", 5mm), 1mm, datum_z())`.

### The assembled-STEP export band (`datum assembly <path> -o out.step`)

| code | meaning | exit |
|---|---|---|
| E0501 | `-o` is not a `.step` / `.stp` path (the assembled export is STEP only) | 2 |
| E0502 | the STEP writer failed (kernel / XCAF / file-system error), the file would not hold every body of the assembly (as E0518), or this backend cannot write one | 1 |
| E0503 | a member has no derived pose (no connector path to ground) or did not build — the file is NOT written | 1 |
| E0504 | a bolted fastener's envelope could not be placed. Check the mate frame and the clamped part's extent along the bolt axis. A located washer needs bearing material under its annular footprint. | 1 |
| E0507 | a `panel_mount(hole, part, nut)` nut could not be placed (the hole's mate frame, or the nut's own extent, is unmeasurable / the nut solid did not build) | 1 |

**Fix (E0503):** connect every member (see `LOOSE: … no path to ground`). **Fix (E0501):** name the
output `*.step`. The STEP is still written when a CHECK fails (it pictures the solved assembly); the
exit code reports the checks.

### The per-part export band (`datum export <path> -o <dir>`)

`datum export` writes every fabricated part — each single-part deliverable, each leaf member of an
assembly deliverable — as its own `<part>.step` + `<part>.stl` in the `-o` directory. Each laser-cut plate also gets a cutter SVG and DXF, and each deliverable with 3-D printed parts one `<deliverable>.3mf` holding them all for the slicer. Every part is
built BEFORE anything is written (a part that does not build prints its own `E04xx` diagnostics and
"geometry build failed for part … — nothing was written", exit **1**), so a refused export never leaves
a partial directory.

| code | meaning | exit |
|---|---|---|
| E0517 | a STEP should carry the ISO 68-1 basic thread (LANGUAGE.md §11.4) but a printed thread's recorded construction is not its builder's, so it cannot be rewritten in place (a compiler bug, never a source error) — nothing is written (`build -o`, `export`, `assembly -o`). **Fix:** write the printed geometry with `--printed-threads`, and report it | 1 |
| E0518 | a STEP, an STL or the mesh of a 3MF (`build -o`; under `export` below an E0510) could not be written whole: the part has no face or no triangle, the kernel left out a solid, a face or an outline of one (the message counts what the file would hold of what the part has), a curve has no spline within 1e-4 mm, a face could not be meshed, or the file system refused. No file is written, and one that was there before is unchanged | 1 |
| E0508 | `-o` exists and is NOT a directory (e.g. the source file itself, or a previous single-file export) — refused before compiling, the file is untouched; a new `-o` path ends in `.stl`, `.step`, `.stp`, `.svg` or `.dxf` (that is `datum build -o`) or `.3mf` (the export writes each deliverable's `.3mf` inside its directory); or the directory cannot be created | 2 |
| E0509 | nothing to export: every emitted deliverable is a purchased standard part (each one is also named in a `note:`) — or, with `--target`, the part function returns no solid or part — nothing is written | 2 |
| E0510 | writing a part's STEP, STL, SVG or DXF, or a deliverable's 3MF (its parts' print meshes could not be built, or the package would exceed 4 GiB), into the export's uniquely named staging directory failed (file-system or kernel writer error), a target is in the way (e.g. a directory named `<part>.stl` — refused before anything is moved; or a `<deliverable>.3mf` datum did not write, such as a slicer project saved into it — refused before anything is written), or moving the staged files into place failed (rolled back). Nothing from this export is kept, the directory's PREVIOUS files are left — or put back — unchanged, and a directory the export created is removed again if left empty | 1 |
| W0516 | a printed part's 3MF mesh is not ONE closed, consistently wound surface after its per-face kernel mesh is welded (vertices that round to the same 1e-6 mm grid point): the message counts the edges not shared by exactly two triangles, one each way (a hole, a non-manifold edge where two bodies of a union only touch, an inward face). The 3MF is still written, the mesh as it is; slicers usually repair it | 0 |
| E0512 | A laser-cut part has no valid through-cut profile along its sheet normal, or its kerf loses a cut feature: an opening or slot narrower than the kerf (also a slot at the tip of a corner), or a corner sharper than 15° (a wider one is accepted and stays rounded by the beam, LANGUAGE.md “Laser-cut sheet parts”). The message names the place in the coordinates of the DXF file. A single-file cutter build also requires one emitted laser-cut plate. Use `datum export` for an assembly. Model a single constant-thickness plate, set `print_up` normal to its stock and check the measured kerf against its smallest openings. | 1 |

**Fix (E0508):** pass a directory path (it is created if missing). **Fix (E0509):** a purchased part
is ordered, not fabricated — see `datum bom`; `datum build -o x.step` still writes its envelope.
**Fix (E0510):** make the directory writable / remove what blocks the named output file, then
re-run; an E0518 above it says what is wrong with the part itself. **Fix (E0518):** for a face that
could not be meshed, try another `--deflection`. For one left out of a STEP, rebuild it another way
(`datum inspect <design>` lists the faces by kind), or report it. Where the file system refused, create the
folder or make it writable. **Fix (W0516):** make the part one valid solid — `fuse` touching bodies instead of
`union`, close open shells; a finer `--deflection` does not repair an invalid solid. A bad `--deflection` (not a positive, finite mm value) is a usage error (exit 2) before
anything runs. Obligations are discharged after the export exactly as for `build` (D0001 → 1, D0002 →
3); like `build -o`, the parts stay written when an obligation fails.

### Surface finishing

| code | condition | fix |
|---|---|---|
| E0512 | `surface_patch` received a ragged, oversized, or undersized control net, non-finite coordinates, or the kernel could not build a valid face with positive area. | Supply 2–64 equal-length rows of 2–64 control points. Use finite length coordinates and spread them to give the face measurable area and a valid boundary. |
| E0513 | `stitch` received fewer than 2 or more than 256 patches, or the kernel could not sew every patch into one closed, orientable solid with positive volume. The kernel checks for open seams, deleted faces, non-manifold edges, disconnected shells and self-intersections. | Supply every side once, match adjoining edge curves within the 1e-6 mm sewing tolerance, and remove overlaps or internal faces. |
| E0514 | `thicken` needs a finite, nonzero signed distance; its offset or the side faces could not form a valid solid. | Use a smaller offset where the patch bends tightly, or change its sign to offset toward the other side. |

### The parametric-export band (frozen bodies)

A parametric export to another CAD program (`docs/targets/FUSION.md`) carries geometry that cannot
be parametric — gears, printed threads, helix and point-path sweeps, imported parts — as a FROZEN
body: the exact B-rep the kernel built, described as plain data (`GeometryBackend::describe_brep`)
and rebuilt by the target.

| code | meaning | exit |
|---|---|---|
| E0511 | a built shape has no exact kernel-neutral B-rep description: a face lies on a surface kind with no exact plane / cylinder / cone / sphere / torus / B-spline form (an offset of a B-spline surface, a foreign kind), an edge or pcurve on a curve with no exact line / conic / B-spline form (an offset curve), an internal / external face or edge, an edge without a 3D curve or end vertices, a face without a surface (a mesh-only face) — the message names the kind; or the target's writer cannot express a described kind exactly (Fusion: a periodic B-spline surface) or the description is malformed (a dropped seam leaving an open loop) | 1 |

- **`E0511` (export): no exact B-rep description.** datum never approximates a frozen body silently:
  every surface and curve is described exactly (a trimmed surface by its basis, a Bézier as a B-spline,
  an offset of a plane / cylinder / cone / sphere / torus as that surface, a surface of extrusion or
  revolution as its exact rational B-spline), and any other kind is refused with its name (also by a
  target writer, e.g. `datum-param`'s Fusion writer, for a kind its target cannot take). **Fix:**
  build the part without the named construction (an `offset_shape` of a swept / lofted B-spline body
  makes an offset B-spline surface), or re-export an imported part from its source CAD program with
  plain B-spline surfaces.

---

## 6c. Phase: robot-plan — the assembly-plan `E06xx` band

The SYMBOLIC ROBOT-ASSEMBLY plan builder (`robot_plan.rs`) turns a solved assembly into a
serializable pick→seat manifest (per-part poses, an own-frame measured grasp, a motion path). It is
NOT part of `check`/`build`; it is driven by the robot-plan CLI surface. Every failure is a localized
`E06xx` — a bad plan is refused, never silently serialized.

| code | meaning in **robot-plan** |
|---|---|
| E0600 | `part #N is UNGRASPABLE: its smallest bounding-box extent is …mm, wider than the …mm jaw span` |
| E0601 | `robot plan for \`part-N\` contains a non-finite value (NaN/∞); refusing to emit a corrupt manifest` |
| E0602 | grasp geometry for a part could not be lowered / measured (`measure_bbox` unavailable) |
| E0603 | `part #N has no solved placement (disconnected from the assembly); cannot plan its motion` |
| E0604 | a TRAPPED mounted pair has **no collision-free unlocking twist** (assembly-motion inference M3) |
| E0605 | a trapped pair has **multiple distinct valid unlocking twists** (a symmetric joint) — ambiguous |
| E0606 | the M3 twist search **could not be established / decided** (no kernel, unmeasurable radius, near-contact taint, or the pose is not actually trapped) |

- **`E0600` (robot-plan): ungraspable part.** The gripper closes across the SMALLEST own-frame AABB
  extent; if even that smallest extent exceeds the jaw span (default 80mm) no axis can be grasped.
  **Fix:** the part is too big for the declared gripper — split it, or plan with a wider jaw.
- **`E0601` (robot-plan): non-finite plan value.** An explicit `is_finite()` gate runs over EVERY
  float of a part's plan before serialization (it does NOT rely on `format_value`, which prints
  `NaN`). A non-finite pose/grip/motion coordinate — e.g. from a degenerate grasp measurement —
  refuses the manifest rather than emitting corrupt JSON.
- **`E0602` (robot-plan): grasp geometry unavailable.** The part's own-frame geometry could not be
  built or its bounding box could not be measured (`measure_bbox`). No fabricated grasp is emitted.
- **`E0603` (robot-plan): disconnected part.** A sub-part with no connector path to ground has no
  solved seat pose, so its motion cannot be planned. **Fix:** connect it (the no-loose-parts check
  flags the same gap).
- **`E0604` (motion-infer M3): no unlocking twist.** After M2 finds a mounted pair is *trapped* (a
  straight pull along the mating axis collides), M3 searches a FIXED, bounded grid of candidate
  twists in `(0, 2π]` for one that realigns the moving part so a straight pull separates — proving,
  for each candidate window's canonical twist, that the intermediate rotation is itself
  collision-free (a lug that clears at θ but **jams mid-twist** is rejected) and that the reverse
  motion re-seats to the mounted pose. This fires when the search confidently finds NONE — no twist
  unlocks a straight extraction (including windows rejected for a mid-twist jam). An honest
  Indeterminate, never a fabricated twist. **Fix:** not a source bug in the datum sense — the parts
  as mounted may not be a twist-to-unlock joint (e.g. a threaded/snap fit, deferred), or the
  geometry has no clean unlock; model the real mating feature.
- **`E0605` (motion-infer M3): ambiguous unlocking twist.** The search found **more than one**
  distinct valid unlocking twist (a symmetric joint — e.g. a twin-lug bayonet with two entry slots).
  The tool refuses to silently pick the first; it reports the ambiguity so the intended motion is
  not guessed. **Fix:** the pair is genuinely symmetric — the disassembly is non-unique; declare the
  intended connector, or key the geometry to break the symmetry.
- **`E0606` (motion-infer M3): twist search undecidable.** The M3 search could not be *run to a
  confident conclusion*: no kernel (the no-OCCT `check` path), an unmeasurable moving-part radius
  (so no conservative angular step could be established), a near-contact / unmeasured sample that
  left the outcome undecidable, or the "mounted" pose is not actually trapped (a straight pull
  already extracts it, so there is no distinct unlock twist). Distinct from the confident-empty
  `E0604`. **Fix:** measure on a real kernel; ensure the pair is genuinely trapped before invoking
  the twist search.

---

## 7. Notes, warnings, and discharge results

### N0001 — obligations deferred (informational, NOT an error)
A note printed when obligations were recorded for post-build discharge. Message: `N obligation(s)
deferred to post-build`. **This does not affect the exit code of `check`** — a `check` that prints
`N0001` still exits 0. Do not treat it as a failure.

### N0002 — a call that enters a module context (informational, NOT an error)
A note at every call from OUTSIDE a module (from `fn main`, or from a module that does not declare
the context) into a function that reads a module `context`: which function, which context and
type, the fields it reads (through its calls), and whether the call sets it (`c: …`) or runs with
the declared default. Message: `` `lib::maschine` reads the context `c: Cfg` of lib (26 of its
fields): not set here, so it is the default `cfg()` ``. It makes the hidden dependency visible
where the module is entered. **Exit code unchanged** — not a failure.

### W0420 — gear chain tilted off-axis (warning, non-fatal)
A solved gear member sits off the mesh axis (an even-tooth driven-gear phase tilt). The meshes stay
interference-free; only the pose is bent. Message: `gear part #N is placed Xmm off the mesh axis …`.
**Fix (optional):** adjust tooth counts to avoid the even-driven phase tilt if a perfectly on-axis
layout matters; otherwise it's safe to ship.

_(`W0421` was retired: a no-op cut — the tool removes no material — is now the hard error `E0468`, not a
collected warning. See `E0468` above.)_

### D0001 / D0002 / D0003 — obligation discharge results (attached by the CLI)
After geometry is built, the CLI measures each `obligation(...)` and attaches a discharge diagnostic:
- **D0001** (error) — the obligation **FAILED** against built geometry. Message is the obligation
  detail, e.g. `measured clearance 0mm violates required >= 0.2mm`. Drives exit **1**.
- **D0002** (warning) — the obligation was **INDETERMINATE** (could not be measured). Drives exit
  **3**. An "unsupported obligation predicate" is one that is not ONE measurement call compared
  with a number (its constant side may be any expression that evaluates to one — a call, a
  module-qualified call, arithmetic): e.g. a sum of two measurements, or a measurement on both
  sides.
- **D0003** (note) — the obligation **PASSED**.

A FEM obligation (`safety_factor` / `max_deflection`) that is defective or unmeasured carries its
specific code instead (§4c): `E0801`–`E0810` for a FAIL caused by a defective load case,
`W0800`–`W0809` for an INDETERMINATE one.

A `spring_force(site)`, `stop_reaction(site)`, `drive_force(a,b)`, or
`drive_torque(a,b)` obligation uses the verified effort at the applicable emitted poses.
The report gives the worst pose verdict. A failed spring-force obligation blocks geometry
writes before any files are committed. Fix a force failure by changing the installed gap,
coil rate, or justified requirement. For an undecided result, resolve the seat poses and
check whether the comparison is too close to the determinism band.

**Fix for D0001:** the design genuinely violates the obligation as built. Change the design so the
measured predicate holds (e.g. increase the gap so `clearance >= 0.2mm`). A `D0001` is a real,
measured failure — not a false alarm.

---

## 8. CLI exit codes (verified by running the binary)

| exit | constant | meaning |
|---|---|---|
| **0** | `ExitCode::SUCCESS` | Accepted / verified: compiled, and (for verify/build/assembly) every obligation/check was **measured and PASSED**. |
| **1** | `ExitCode::FAILURE` | Rejected (**any** compile diagnostic of severity Error), OR a measured **hard FAIL**: a failed obligation discharge (D0001), a loose part / collision / obstructed fastener / no insertion order, OR a geometry build failure (including an unsupported `-o` extension). |
| **2** | `ExitCode::from(2)` | Usage / I/O error in the **invocation itself**: a **missing entry `<PATH>`** (caught uniformly by `missing_file_guard` for `check`/`build`/`verify`/`assembly`/`export`/`bom`, and by `read_source` for `lex`, BEFORE the loader); the internal "no IR" guard; multiple `emit`s with a single `-o` (cannot disambiguate which deliverable to write — `datum export -o <dir>` writes them all; for `datum assembly -o`: several emitted assemblies); `export -o` not a directory (`E0508`) or nothing to fabricate (`E0509`); optimizer argument-parsing errors. (clap argument errors also exit 2.) |
| **3** | `EXIT_INDETERMINATE` | **INDETERMINATE — unmeasured**: no hard fail, but one or more obligations/checks could not be confidently measured (geometry build failed to measure, a kernel-free build, or a near-boundary result). Distinct from 1 so CI never green-lights an unmeasured design. |

### Per-command behavior (verified)

- **A missing _entry_ `<PATH>`** is exit **2** UNIFORMLY across `check`/`build`/`verify`/`assembly`/
  `bom` (a shared `missing_file_guard` runs before the loader) and `lex` (`read_source`). It is a
  usage / I/O error ("you typed a bad path"), never conflated with a **rejection** (exit 1, "your
  design is broken"). `E0380` (exit 1) is reserved for a module reached _from inside_ a loadable
  design — a dangling `import`, a vanished directory member.
- **`datum check FILE`** — compile + static checks, no output. **0** accepted, **1** rejected. The
  `N0001` deferral note does not change a 0.
- **`datum lex FILE`** — token dump. **0** no lex errors, **1** lex errors present.
- **`datum bom FILE`** — print a deterministic bill of materials of the design's purchasable standard
  parts (no file written). **0** on success — INCLUDING an empty BOM (a design with no standard parts
  prints the empty-BOM line, not an error); **1** if the design is rejected at compile time.
- **`datum build FILE -o out.stl|.step|.stp|.svg|.dxf`** — compile + lower + export + discharge.
  - With **no** `-o`: behaves exactly like `check` (0/1).
  - Rejected program → **1**. No-IR internal guard → **2**. Multiple `emit`s + one `-o` → **2**
    (ambiguous: "one output path cannot name which deliverable to write").
  - Export failure — including an **unsupported `-o` extension** (`.xyz`) — prints "geometry build
    failed" → exit **1** (verified; *not* 2).
  - After a successful export it discharges obligations (unless `--no-check-obligations`): **0** all
    pass, **1** any hard fail (D0001), **3** any indeterminate (D0002). Without the `occt` feature, a
    design **with** obligations cannot be measured → **3**; with none → **0**.
- **`datum export FILE -o DIR`** — compile + lower every fabricated part + write `<part>.step` +
  `<part>.stl` per part into `DIR`, plus `<part>.svg` and `<part>.dxf` for each laser-cut plate, plus one `<deliverable>.3mf` per deliverable with 3-D printed parts, then discharge (as `build`).
  - Missing entry → **2**. `-o` an existing non-directory → **2** (`E0508`, checked before
    compiling). Bad `--deflection` → **2** (clap). Rejected program → **1** (nothing written).
  - Only purchased deliverables → **2** (`E0509`). A part that does not build → **1**, nothing
    written. A failed write / move → **1** (`E0510`; nothing from the export is kept, previous files are untouched or restored).
    A `<deliverable>.3mf` in `DIR` that datum did not write (e.g. a slicer project saved into it) → **1**
    (`E0510`, nothing written).
  - After a successful export: **0** all obligations pass (or none), **1** a hard fail (D0001; files
    kept), **3** indeterminate (D0002).
- **`datum export FILE --target fusion -o DIR`** — the PARAMETRIC export (§4e): the joint proofs
  and the obligations run BEFORE anything is written — **1** a FAIL, **3** INDETERMINATE (unless
  `--allow-indeterminate` for a joint proof; then written, still exit **3**), nothing written.
  Usage → **2** (missing entry, `E0508`, `E0509`, `E0473`/`E0474`/`E0475`/`E0477`/`E0478`/`E0491`, `E0923`); a
  rejected program, a parametric compile that does not build what datum builds (`E0924`),
  datum's own geometry build failing at the exported values (its `E04xx`, e.g. `E0422`), an
  underivable pose (`E0921`), a target that cannot build the model (`E0922`), `--strict` refused
  (`E0920`) or a failed write (`E0510`) → **1**, nothing written; else **0**. Warnings (`W0901`,
  `W0910`–`W0914`, `W0920`–`W0923`, `W0940`, `W0941`) never change the exit code — under
  `--strict` each is an `E0920` refusal. `W0960`–`W0962` (parameter descriptions) are warnings only,
  `--strict` included.
- **`datum fusion-push SCRIPT`** — runs an export's scripts in cloud Fusion: **0** every script ran
  (and, with `--project`, the document was saved; a documents export: the folder is up to date),
  **1** the first failure (`E0925`; a build that does not match datum's geometry: `E0926`; a
  foreign document under a wanted name `E0928`; a datum document edited in Fusion, another
  export's document under a wanted name, a document with unsaved changes in the session or an
  ambiguous folder `E0929`; an expired login `E0930`; `--tree`: a document without a folder
  `E0951`, an export without `[tree]` rules `E0952`, an ambiguous tree `E0953`; `--hub`: no such
  hub `E0955`, no such project in it `E0956`).
- **`datum verify FILE`** — compile + measure obligations, no export. Rejected → **1**; then
  discharge → **0** all-pass, **1** any hard fail, **3** any indeterminate. A design with **no**
  obligations verifies at **0**.
- **FEM obligations** (`safety_factor` / `max_deflection`) are measured only by `datum simulate`
  and by `build` / `verify` / `export` **with `--fem`**. Without `--fem` each is `W0800` and the
  command exits **3** ("FEM obligations not run (datum simulate or --fem)") — never a pass.
- **`datum simulate FILE [-o DIR]`** — compile, run every FEM load case (Gmsh + FieldCraft), print
  the table, discharge the FEM obligations, write one VTU per case into `DIR`. **1** rejected, a
  defective load case (`E0806`–`E0810`, a fastener that cannot be modelled `E0817`) or a FAILED FEM obligation (or a VTU write failure,
  `E0811`); **3** a case / obligation not measured (`W0801`–`W0809`); **0** otherwise (also with
  no load case). `-o` an existing non-directory → **2** (`E0811`). A result that could not be
  stored in the result cache is a `note:` on stderr, never a failure.
- **`datum export … --fem` / `build -o … --fem`** write their files FIRST and then run the FEM
  obligations, exactly as the geometric obligations are discharged after the write: a FEM FAIL
  exits 1 with the files already written (the exit code, not the absence of files, is the
  verdict).
- **`datum names …`** — the part-name registry and part list: **0** done, **1** a design that is
  rejected or a name the registry refuses, **2** a usage error (`E0210`: no project file, an
  unknown name, `csv -o` onto its own sources).
- **`datum assembly FILE`** — solve the assembly. **1** if rejected, or any loose part / collision /
  a bolt that can never go in / no insertion order; **3** if none hard-fail but collision/accessibility/order
  is indeterminate; **0** only when fully measured and all-clear.
- **`datum lookup FILE --at x,y,z`** — **0** something was found, **1** a rejected design or one that
  emits nothing, **2** a usage error, **3** the kernel could not measure it (`E0792`).
- **`datum mcp`** — **0** when its client closes the connection, **2** when it cannot start. Errors in a
  design are in the answers of its tools, never in the exit code.
- **`datum optimize …`** — **0** a value or a material was found; **2** on argument-spec errors; **3** when
  the answer is not known: no value of the range is feasible for sure and some were INDETERMINATE (an
  obligation that could not be decided, a design that could not be built), or the best value or material
  cannot be told, because a mass is known only between two bounds or up to an unknown infill
  (LANGUAGE.md §8.2) or could not be measured; **1** when no value or material does (every value of the
  range violates an obligation, every material is over the budget), for a design that is rejected or, with
  `--material`, cannot be built, for a `--var` that names no argument, and for a range whose first number is
  the larger one.
- **`datum configure FILE [--fn N] [--set k=v]… [--headless|--render DIR] -o out.datum`** — resolve a
  part function, discover its tunable args, and serve the viewer with a panel for them (until Ctrl+C,
  then **0**), write a Go-style pinned wrapper (`--headless`) or pictures (`--render`).
  **2** on a usage error (`E0473` no part fn, `E0475` a non-tunable param, `E0477` a bad `--set`, `E0478` a **required** param with no value,
  `E0479` a file at `-o` that is no generated wrapper, one with a text changed by hand, or the one of another function that is or may be still there) or a `--bind` address it cannot listen on;
  **1** if the source is rejected, a parameter **default fails to evaluate** (its real spanned E-code),
  the part fails its own checks at the given values with `--headless` or the viewer's Save (a
  `require`: `E0402`, an `ensure`: `E0403`, a primitive's dimension such as `E0422`, a connection — each
  with its real spanned E-code, judged
  with the process settings `fn main` declares; no wrapper written; `--render` refuses only a broken
  `require`),
  the wrapper does not compile against the original (`E0476`) or, with `--render`, the part cannot be built; **0** on a written wrapper. In the viewer a build that
  fails never ends the command: the page shows the errors and keeps the last good build. A **derived** default (one that references an earlier param) is left
  live/unpinned in the wrapper unless the user pins it via `--set`, so editing a driver keeps its
  dependents following.

### Key invariant for the repair loop

**Source-level repair targets are the E-codes (compile time) and exit 1 (measured failures).** An
**INDETERMINATE** result (exit 3 / D0002 / the stub `E0410`–`E0414` + `E0416` "unmeasurable" messages) is
**not** a source bug — it means the binary was built without OCCT or the geometry could not be
measured. Do **not** rewrite the source in response to an exit-3/indeterminate result. Exit **2**
means a **malformed CLI invocation**, not malformed datum source — fix the command, not the file.

Concretely, when you observe a measured hard fail under the default OCCT build (e.g.
`[D0001] measured clearance 0mm violates required >= 0.2mm`, exit 1), that **is** a source target:
change the design so the obligation's measured predicate holds.

---

## 9. Non-codes and gaps (do NOT document these as emittable)

The compiler never emits the codes in this table. `cargo test -p datum-core errors_doc_sync`
keeps this file in sync with the compiler: it fails if a code listed here is emitted, if an emitted
code has no entry elsewhere in this file, or if a code documented elsewhere is never emitted and not
listed here (retire a code by moving it into this table). Only the FIRST column is read; a range
`Ennnn`–`Emmmm` there means every code in it.

| unused code(s) | why |
|---|---|
| `E0007` | not a real code — it appears only in a doc-comment example in `diag.rs` |
| `E0115` | gap in the `E011x` typeck band |
| `E0333`–`E0339` | gap in the contract-forms band |
| `E0348`, `E0349` | gap in the standard-part band |
| `E0355`, `E0359` | gaps around the connector codes (the `bayonet` codes and the located-interface codes sit between them) |
| `E0361` | gap in the override band |
| `E0379` | gap |
| `E0415` | retired — was the old `project_faces()` painter's-fill stub (see §6) |
| `W0421` | retired — a no-op cut is now the hard error `E0468` (see §7) |

`discharge.rs` produces a `Status` (Pass/Fail/Indeterminate) that the CLI renders as the
discharge results of §7; the only codes it attaches are the FEM ones of §4c.

---

## 10. One-line repair cheatsheet (most frequent generation mistakes)

| You generated | Code | One-line fix |
|---|---|---|
| `a != b`, `a && b`, `!x`, `a % b` | E0001 | only `+ - * / >= > <= < == =` exist; restructure with `==`/comparisons |
| `let x = if c {…} else {…};` | E0002 | `if` is a statement; move the value into a helper `fn` that `return`s |
| `while …`, `match …` | E0002 | only the bounded `for` loop exists |
| `let (a) = …` | E0002 | one binding is `let a = …`; tuples need ≥ 2 names |
| `true` / `false` | E0100 (unknown name) | booleans come only from comparisons |
| `1mm + 20deg` | E0100 | never mix `Length` and `Angle` |
| `cylinder(d: 2mm, …)` | E0100 | builtins are positional-only; drop arg names |
| `emit datum_z()` | E0100 | `emit` only a Solid/Part/StandardPart |
| `emit`/`process` inside `if`/`for` | E0100 | only at the top level of `fn main` |
| `if 1mm { }` | E0110 | condition must be a comparison: `if 1mm > 0mm` |
| `for i in 0mm..3mm` | E0111 | range bounds are bare integers: `for i in 0..3` |
| `for i in 5` | E0112 | iterate a list or a range only |
| `let (a,b,c) = pair()` (2-tuple) | E0113 | bind exactly the tuple's arity |
| `[1mm, 20deg]` / `[]` | E0114 | lists are homogeneous; annotate empty lists |
| `xs[1mm]` | E0116 | index with a bare integer |
| `tuple[0]` | E0117 | destructure: `let (a,b) = tuple;` |
| `len(5)` | E0118 | `len` takes a list |
| `cylinder(..xs, …)` | E0119 | spread only into `union`/`fuse`/`assembly`/`label` |
| `"M" + "6"`, `t == "A"` | E0110 | join with `label("M", 6)`; decide by a `Count` or a `Bool` |
| `import "lib\teil";`, `"it\'s"` | E0541 | paths with `/`; only `\"` `\\` `\n` `\t` follow a backslash |
| `mesh(g)` with no provided GearMesh | E0311 | `provide(g.axis, GearMesh{…})` first |
| `clearance(a,b)` bound to a `let` | E0313 | use it only inside `obligation(pred, proc)` |
| `assembly(a, screw)` | E0314 | join purchased parts via `bolt(…)`, not directly |
| `provide(f, …)` twice on the same face | E0332 | one interface per face |
| `cap_screw(M7, 20)` / `M8x23` | E0343 | use the modeled subset (M2–M12; stocked lengths) |
| `nest(…)` / `glue(…)` on an interface with no locator | E0358 | `provide(face, Sig { … }, locator)` on both sides |
| 2nd bolt of a located lid "do not line up" | E0365 | move the hole (or its locator) so the mates coincide |
| `datum assembly`: "not retained in its nest" | E0366 | close a constrained cover over it, or `glue` it |
| `datum assembly`: "can slide off its pin / guide" | E0366 | stop it on that side: a head / shoulder on the pin, or a cap held independently of it |
| `datum assembly -o x.stl` | E0501 | the assembled export is `.step` / `.stp` |
| `datum export f.datum -o f.datum` / `-o part.stl` | E0508 | `export -o` names a DIRECTORY (created if missing) |
| `process fdm { infill: 20 };` | E0702 | `infill` is a fraction in (0, 1]: `infill: 0.2` |
| `process fdm { running_clearance: 0.3 };` | E0701 | clearances are lengths: `0.3mm` |
| `process fdm { … };` after other statements | E0704 | make it the first statement of `fn main` |
| `p.material = nylon;` | E0705 | `pla`, `petg`, `abs`, `aluminium_6061`, `mild_steel` |
| `p.material = aluminium_6061;` on an `fdm` part | E0708 | a printed part needs `pla`/`petg`/`abs`, or `p.process = cnc_mill;` |
| no `fn main` | E0390 | add `fn main() { … emit …; }` |
| `fn main` with no `emit` | E0391 | add at least one `emit <deliverable>;` |
| `import "../x"` / absolute path | E0389 | import only inside the project tree |
| `import_font f "f.woff2";` / a missing file | E0544 | a `.ttf` or `.otf` file of the project |
| `require(teeth >= 8)` with too few teeth | E0402 (check) | satisfy the requirement |
| `ensure(a == b)` that doesn't hold | E0403 (check) | make the equality hold |
| connect mismatched interfaces | E0404 (check) | connect matching interface kinds/params |
| `H7/H7` fit pair | E0408 (check) | pair one hole (UPPER) with one shaft (lower) |
| measured `clearance 0mm` vs `>= 0.2mm` | D0001 / exit 1 | widen the gap so the obligation holds |
| `let s = safety_factor(b, c);` | E0313 | only inside `obligation(safety_factor(b, c) >= 2.0, fdm);` |
| a load case on a part with no material | E0804 | `part.material = petg;` |
| `obligation(safety_factor(other, c) >= 2, fdm)` | E0805 | name the case's own part |
| `max_deflection(b, c) >= 1mm` / `safety_factor(b, c) == 2` | E0805 | only `safety_factor >=` and `max_deflection <=` are provable |
| a load case on a part with no `process` | E0812 | `process fdm;` in `fn main` (or `part.process = fdm;`) |
| `[force(tip, (0N,0N,-5N)), force(tip, (0N,0N,5N))]` | E0802 | one net force per region |
| `force(region, …)` region off the part | E0806 | move the region solid onto the face it loads (part frame) |
| a thin region the mesh misses | W0806 | `load_case(…, smaller_mesh_size)` or a wider region |
| `datum build` exits 3, "FEM obligations not run" | W0800 | `datum simulate` or `--fem` (not a source bug) |
| `concat(xs, 2mm)` | E0118 | `concat(xs, [2mm])` |
