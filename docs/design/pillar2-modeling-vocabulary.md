# Design: edge/face + profile/path vocabulary for deep modeling (Pillar 2)

> **Status (updated 2026-06-07):** **Phases 0–3 are DONE** (shipped green as M11 —
> `Profile`+`extrude` `0334b91`, face-tags+`shell` `55cb1fb`, selective
> `fillet_edges`/`chamfer_edges`+edge-tags `4ca6de9`, `sweep`+`loft`+`Path`
> `e8007ca`, review-fix `ac0d747`). The reserved `E0434`–`E0444` band is fully
> used. **Phase 4 (boolean tag propagation) remains DEFERRED** as designed — a
> reference into a post-boolean solid is a clean `E0434`. The text below is the
> original design (preserved as the rationale of record).
>
> It scopes the *next* layer of Pillar 2 (deep 3D modeling): **selective
> fillet/chamfer**, **sweep**, **loft**, and **shell**. These four were correctly
> deferred from M10 because datum lacks the *vocabulary* to express them, not
> because the kernel can't build them. This document proposes that vocabulary, holds
> the four invariants, and lays out a phased implementation an engineer can execute.
>
> Read first: [`VISION.md`](../../VISION.md) Pillar 2; [`LANGUAGE.md`](../../LANGUAGE.md)
> §0 (limits), §2 (types), §5.4 (field access); the fillet vertical slice
> (`git show 4ae1dd7`) — the canonical template every builder here follows.

---

## 1. The problem, and why M10 deferred it

M10 shipped the geometry builders that need **no new references and no 2D
input**: `box`, `revolve`, `linear_pattern`, `circular_pattern`, `fillet`,
`chamfer`. Crucially, M10's `fillet`/`chamfer` round/bevel **ALL** edges of a
solid at one uniform radius. That is a real, useful operation — and it is exactly
the one that *dodges the hard question*: it never has to name **which** edges.

The next four operations cannot dodge it:

| Operation | What it fundamentally needs that datum lacks |
|---|---|
| **selective fillet/chamfer** | a way to name a **subset of edges** (round *these* edges, not all) |
| **shell** (hollow a solid, leave one or more faces open) | a way to name a **subset of faces** (the open faces) |
| **sweep** (drag a 2D section along a path) | a **closed 2D profile** + a **path** |
| **loft** (blend between 2+ 2D sections) | **two or more closed 2D profiles** in different places |

So there are exactly **two missing vocabularies**:

1. **An edge/face reference scheme.** Today the *only* sub-shape reference is the
   symbolic `FaceRef { shape: ShapeId, name: String }` (`body.inner`, `g.axis`) —
   a **construction-history tag**, author-chosen, accepted as any identifier, and
   resolved *pre-kernel* (`eval.rs::eval_field`, `ir.rs::FaceRef`). There is **no
   edge concept at all**, and no way to name a *subset* of a solid's
   kernel-generated faces/edges. `mesh(g)` returns a `Face` but it is likewise a
   symbolic datum, not a kernel face.
2. **A 2D profile + path scheme.** datum has **no sketch, no 2D-profile, no
   point/coordinate** surface concept whatsoever (the language forbids absolute
   coordinates by design — positions derive from connectors). `revolve` sidesteps
   this by hard-coding its section as a `width × height` rectangle. Sweep and loft
   cannot: their whole point is an *arbitrary* section dragged/blended along a
   path.

The reason this is genuinely hard — and the reason it was right to defer — is the
collision between two of datum's invariants:

- **Determinism** says any edge/face name must be **stable under re-evaluation and
  across kernel versions**. The naive CAD approach — "fillet edges `[3, 7, 12]`"
  by positional index into OCCT's edge list — is **forbidden**: OCCT does not
  promise a stable edge order across versions or even across boolean re-runs, so
  the *same source* could fillet *different edges* after an OCCT upgrade. That is
  the classic "topological naming problem," and it is precisely the bug
  determinism exists to outlaw.
- **The tiny-grammar discipline** (§0 of `LANGUAGE.md`) says we get **no maps, no
  `while`, no if-expression, no general strings, no user types beyond `struct`, no
  absolute coordinates**. A full parametric sketch sublanguage (points,
  constraints, an `xy` plane, arcs) would blow straight through this. Whatever we
  add must fit inside lists, tuples, structs, and dimensioned scalars.

This document picks a path through that collision.

---

## 2. Edge/face references — three approaches

We need to name a **deterministic, re-evaluation-stable subset** of a solid's
edges or faces, *without* positional kernel indices. Three candidate schemes:

### Approach A — reference-by-construction-tag (extend the existing `FaceRef`)

**Idea.** Generalize the symbolic name datum *already has*. A builder that creates
a solid also **declares the tag set its construction implies** — names that map to
a deterministic predicate over the result's topology. A `box(x, y, z)` always has
the same six faces in the same construction sense, so it can expose
`.face_top`, `.face_bottom`, `.face_xmin`, … and the twelve edges as
`.edge_top` (the 4 top-rim edges), `.edge_vertical`, etc. The author writes:

```datum
let b = box(50.0mm, 30.0mm, 20.0mm);
let rounded = fillet_edges(b.edge_top, 4.0mm);   // round the 4 top edges only
let hollow  = shell(b, b.face_top, 2.0mm);       // open the top face, 2mm wall
```

`b.edge_top` is an `EdgeSet`; `b.face_top` is a `FaceSet`. Each is a *symbolic
selector* carried in the IR as `(ShapeId, tag-name)`; the **backend** resolves the
tag to concrete kernel edges/faces at lowering time using a deterministic
geometric rule (e.g. "the edges whose midpoint has the maximal Z," "the planar
face whose outward normal is `+Z`"). The resolution rule lives in *our* code, is
versioned with *our* repo, and is identical across OCCT versions.

- **Pros.** Reuses the exact model the language already has (§5.4 field access,
  `eval_field`) — minimal new grammar; the author writes a field access, which
  already parses and type-checks. Determinism is **structural**: the tag → rule
  map is ours, so re-eval and OCCT upgrades cannot change which edges are picked.
  Tiny-grammar-clean: no new literals, no strings (tags are identifiers, exactly
  like `inner`/`axis` today).
- **Cons.** The tag vocabulary is **per-builder and finite** — we must hand-define
  the tags for each primitive (`box`, `revolve`, `cylinder`, …). It does not
  compose automatically through booleans: after `union(a, b)` or `bore_hole`, the
  child tags must be *propagated* (the union of `a`'s top edges may no longer be
  the result's top edges). That propagation is the hard part, and is where naive
  topological naming usually breaks.

### Approach B — reference-by-geometric-predicate (a query sublanguage)

**Idea.** Don't tag at construction; *query* the finished solid. The author
describes the subset by a deterministic geometric predicate:

```datum
let rounded = fillet_edges(edges_where(b, normal_z_max), 4.0mm);
```

where `edges_where`/`faces_where` takes a solid and a **named, builtin predicate**
(`normal_z_max`, `parallel_to_axis`, `length_gt(...)`, `planar`). The backend
evaluates the predicate over every edge/face and selects the matching set.

- **Pros.** Composes through booleans for free — the query runs on the *final*
  solid, so it doesn't care how the solid was built. Very expressive.
- **Cons.** **Determinism is fragile in a different way:** a predicate like
  "edges longer than 10mm" silently changes its *selected set* when a parameter
  nudges an edge across the threshold — the *source is the same* but the *result
  topology changes*, which is a determinism-of-intent hazard even though it is
  technically reproducible. Worse, predicates that tie (two faces with equal-max
  Z) need a deterministic **tie-break**, and the obvious tie-break (kernel order)
  re-introduces exactly the OCCT-order non-determinism we are trying to avoid.
  Predicates also fight the tiny grammar: a rich predicate language wants
  booleans (`&&`), comparisons-as-values, and lambdas — all forbidden (§0). We
  can only afford a *closed enum of named predicates*, which ends up about as
  finite as Approach A's tags but far less legible ("which edges does
  `normal_z_max` pick on a *cone*?").

### Approach C — reference-by-bounding-faces (name an edge by the faces it borders)

**Idea.** An edge is the intersection of exactly two faces. Name the edge by its
**two bounding faces' tags**: `edge_between(b.face_top, b.face_xmin)`. A face is
named by Approach A's construction tag; an edge is *derived* from two of them.

- **Pros.** Edges become a *derived* concept — we only have to give stable names
  to **faces** (fewer things to tag), and edges fall out compositionally. This is
  the scheme several robust kernels use internally, and it degrades gracefully
  through booleans (a face tag survives a boolean even when edge counts change).
- **Cons.** More verbose for the common case ("round all top edges" becomes four
  `edge_between(...)` calls unless we also keep edge-group tags). Needs face
  tagging to be solid first, so it is really a *layer on top of* Approach A, not a
  competitor. A `FaceSet` × `FaceSet` → `EdgeSet` operator is one more builtin.

### Recommendation — **A as the foundation, with C as the edge-naming refinement; reject B as a first-class scheme**

Adopt **construction-tag faces/edges (A)** as the reference model, because it is a
*direct generalization of the `FaceRef` datum already has* — same grammar (field
access), same determinism story (the tag→rule map is ours, versioned, OCCT-stable),
same tiny-grammar footprint (identifiers, no strings/maps). Layer **C** on top so
edges can be named compositionally as "the edge between two tagged faces," which is
the robust, boolean-survivable way to name edges and keeps the *face* tag set (not
the edge tag set) as the single source of truth.

**Reject B** as a first-class authoring scheme: a free geometric-predicate query
is both a tiny-grammar hazard (wants booleans/lambdas) and a determinism-of-intent
hazard (a parameter nudge silently re-selects). We *do* use predicate-style
resolution **internally** — a construction tag like `edge_top` is *implemented* as
a deterministic predicate in our backend — but it is never exposed as an
open-ended query the author composes. The author names *intent* (`edge_top`); we
own the *rule*.

**The determinism contract (the load-bearing rule).** Every tag resolves through a
**total, deterministic, tie-broken** rule that lives in `datum-core` (not OCCT):

1. Compute a geometric key per candidate face/edge (e.g. outward normal, centroid,
   Z-extent) from the *kernel* geometry.
2. Select by the tag's rule (e.g. "planar face, normal within ε of `+Z`").
3. **Tie-break by a canonical geometric ordering** — lexicographic on
   `(centroid.z, centroid.y, centroid.x, area)` rounded to a fixed ε — **never by
   kernel/`TopExp` iteration order.** This is the single line that makes the whole
   scheme OCCT-version-stable: two OCCT builds that emit the same faces in a
   different order still sort to the same canonical sequence, so the *same source
   names the same faces*.
4. If a tag resolves to **zero** matching faces/edges on a given solid (e.g.
   `.face_top` of a sphere), that is a **localized E-code**, never a silent
   empty-set no-op (invariant 3). See §6.

This contract is the heart of the design: the reference is symbolic and
author-facing; the resolution is geometric, ours, and canonically ordered.

---

## 3. Profile + path — the smallest sketch we can get away with

Sweep and loft need a **closed 2D profile** and (for sweep) a **path**. datum has
no 2D anything, and `LANGUAGE.md` §0 forbids the obvious sketch primitives
(absolute coordinates are banned; no maps; no general strings for named planes).
We want the *minimum* addition.

### What we will NOT build

- **No constraint solver, no sketch entities, no `xy`/`xz` plane keyword, no
  arcs/splines as authored geometry, no points-as-a-type.** A full parametric
  sketcher is a whole pillar of its own and would shatter the tiny grammar.

### The minimal scheme: profiles are **builtins that return a `Profile`**, composed from dimensioned scalars

Treat a 2D profile the way datum already treats a 3D solid: **you never write
coordinates; you call a parameterized builder.** A `Profile` is a new opaque type
(like `Solid`/`Axis`/`Face`) produced *only* by profile-builder builtins, each
taking dimensioned `Length`/`Count`/`Angle` arguments — exactly the vocabulary the
language already has:

```datum
let sect:  Profile = rect_profile(40.0mm, 20.0mm);          // centred rectangle
let round: Profile = circle_profile(12.0mm);                // diameter
let ngon:  Profile = regular_profile(6, 18.0mm);            // hex, across-flats
let slot:  Profile = rounded_rect_profile(40.0mm, 20.0mm, 5.0mm);  // corner radius
```

A `Profile` is **inherently closed and 2D** (it lives in its own local section
plane, `Z = 0`, centred on the local origin) — so "closed" is guaranteed by
construction, never something the author can get wrong. This is the same trick
`revolve` already uses (its section is a builtin-fixed rectangle); we are
**promoting that fixed section into a first-class, reusable, parameterized value.**
Indeed `revolve`'s hard-coded rectangle becomes, in hindsight, `revolve_profile`
of a `rect_profile` — the schemes unify.

### The path: reuse connectors/axes; do not invent free 3D curves

A sweep needs a path. The tiny-grammar-honest options, smallest first:

- **`extrude(profile, height, axis)`** — the degenerate sweep: drag the section
  straight along an `Axis` (`datum_z()`) for `height`. This is *already
  expressible kernel-side* (it is what `gear_prism` does) and needs **no path
  type at all** — the path is the existing `Axis`. **This is the wedge** (see §7).
- **`sweep(profile, path)`** with a **`Path` built the same way profiles are** —
  by path-builder builtins from dimensioned scalars, e.g.
  `arc_path(radius, angle)` (sweep around a circular arc) or
  `helix_path(radius, pitch, turns)` (a helical sweep — threads, springs!). A
  `Path`, like a `Profile`, is opaque, produced only by builtins, and carries no
  authored coordinates.

We explicitly **defer free polyline/spline paths** (they would want a coordinate
list, which is the absolute-position ban). Arc + helix + straight cover the
overwhelming majority of real swept features (pipes, springs, threads, O-ring
grooves) and stay inside the grammar.

### Loft: a list of profiles plus a spacing

```datum
let body: Solid = loft([rect_profile(40.0mm, 20.0mm),
                        circle_profile(15.0mm)],
                       30.0mm, axis);   // blend rect→circle over 30mm along +Z
```

`loft` takes a `[Profile]` (a homogeneous list — already a first-class collection)
and a stack height/axis; the sections are placed evenly along the axis and blended.
A 2-profile loft is the common case; the list generalizes it. The list is bounded
the same way patterns are (a `MAX_PROFILE_SECTIONS` cap + E-code, §6) so an
untrusted huge list cannot make lowering run away (invariant 2).

### Why this is the right size

It adds **two opaque types** (`Profile`, `Path`) and a handful of builders, all
shaped like the builders that already exist (dimensioned-scalar in, opaque-handle
out). It needs **zero** new syntax: no coordinate literals, no plane keyword, no
maps, no strings. It is a *vocabulary* addition, not a *grammar* addition — which
is exactly the bar §2 of this doc set for itself.

---

## 4. Proposed additions — grammar, IR, typeck, E-codes

### 4.1 Concrete syntax (all of it is existing grammar)

```datum
// --- selective fillet/chamfer (Approach A + C) ---
let b       = box(50.0mm, 30.0mm, 20.0mm);
let r1      = fillet_edges(b.edge_top, 4.0mm);                  // EdgeSet, radius
let r2      = chamfer_edges(b.edge_vertical, 2.0mm);            // EdgeSet, setback
let e       = edge_between(b.face_top, b.face_xmin);            // one edge (C)
let r3      = fillet_edges(e, 3.0mm);

// --- shell ---
let cup     = shell(b, b.face_top, 2.0mm);                      // open top, 2mm wall
let tray    = shell(b, [b.face_top, b.face_xmin], 1.5mm);       // open 2 faces

// --- profiles, sweep, loft, extrude ---
let sect    = rect_profile(40.0mm, 20.0mm);
let pipe    = sweep(circle_profile(10.0mm), arc_path(30.0mm, 90deg));
let post    = extrude(regular_profile(6, 12.0mm), 25.0mm, datum_z());
let horn    = loft([rect_profile(40.0mm, 20.0mm), circle_profile(15.0mm)],
                   30.0mm, datum_z());
let spring  = sweep(circle_profile(3.0mm), helix_path(20.0mm, 8.0mm, 5));
```

Every line above is a call expression, a field access, a list, or a `let` — all
already in the grammar. **No new tokens, no new statement forms.**

### 4.2 New types (`types.rs`) — two opaque markers, like `Face`/`Axis`

| Type | Produced by | Notes |
|---|---|---|
| `EdgeSet` | `s.edge_*` field access; `edge_between(FaceSet, FaceSet)` | a deterministic set of edges on one solid; not writable as an annotation (like `Face`) |
| `FaceSet` | `s.face_*` field access | a deterministic set of faces on one solid; not writable as an annotation |
| `Profile` | `*_profile(...)` builtins | opaque closed 2D section; writable as an annotation (like `Solid`) so helpers can return one |
| `Path`    | `*_path(...)` builtins | opaque sweep path; writable as an annotation |

`EdgeSet`/`FaceSet` follow the **`Face` precedent exactly**: they arise only from
field access / a builtin, and are **not writable as a type annotation** (§2.1 of
`LANGUAGE.md` already does this for `Face`/`Target`). `Profile`/`Path` follow the
**`Solid` precedent**: first-class, returnable, annotatable, so an author can
write `fn cross_section() -> Profile`. Reuse `Type::Face`'s existing field-access
plumbing in `typeck::infer_field` — a `.edge_*`/`.face_*` access on a
`Solid`/`Part` yields `EdgeSet`/`FaceSet` by name prefix.

### 4.3 IR additions (`ir.rs`) — minimal, same-IR

**A new sub-shape reference type**, sibling to `FaceRef`, carrying the symbolic tag
(NOT a kernel index), so it is deterministic and serializable:

```rust
/// A deterministic, re-eval-stable reference to a SUBSET of a solid's edges or
/// faces, named by a construction TAG (never a kernel index). Resolved to concrete
/// kernel sub-shapes at lowering by a canonical, tie-broken geometric rule owned by
/// datum-core (§3 determinism contract), so the same source names the same
/// sub-shapes across OCCT versions.
pub struct SubShapeRef {
    pub shape: ShapeId,
    pub kind: SubShapeKind,   // Edge | Face
    pub tag: String,          // "top", "vertical", "xmin", ... (author-facing)
}
```

**New `ShapeKind` variants** (all lower to the *same* `GeometryBackend` trait —
invariant 4):

```rust
ShapeKind::FilletEdges  { edges: SubShapeRef, radius: Quantity },
ShapeKind::ChamferEdges { edges: SubShapeRef, distance: Quantity },
ShapeKind::Shell        { open: Vec<SubShapeRef>, thickness: Quantity },
ShapeKind::Extrude      { profile: ProfileId, height: Quantity },        // inputs[1]=axis
ShapeKind::Sweep        { profile: ProfileId, path: PathId },
ShapeKind::Loft         { profiles: Vec<ProfileId>, height: Quantity },  // inputs[last]=axis
```

`inputs[0]` is the base solid (for fillet/chamfer/shell) exactly like `bore_hole`
and `fillet` today; the axis is a datum input exactly like `revolve`. **Profiles
and paths get their own tiny arenas** on `Design` (`profiles: Vec<Profile>`,
`paths: Vec<Path>`, indexed by `ProfileId`/`PathId`), mirroring how `shapes`,
`connectors`, and `standard_parts` are arenas — insertion-ordered, deterministic,
`Vec` not `HashMap`. A `Profile`/`Path` IR node is a small enum of its builder
parameters (e.g. `Profile::Rect { w, h }`, `Path::Arc { radius, angle }`), the
same shape `Envelope` already takes.

### 4.4 New `GeometryBackend` trait methods (`geom.rs`) — defaulted to `Err`

Following the **defaulted-method precedent** (`revolve`, `fillet`, `chamfer`,
`rotate_z`, `gear_prism` all default to a clean `Err` so a focused mock need not
implement them):

```rust
fn fillet_edges(&mut self, h: Handle, edges: &[EdgeKey], radius: f64)   -> GeometryResult<Handle> { … default Err … }
fn chamfer_edges(&mut self, h: Handle, edges: &[EdgeKey], dist: f64)    -> GeometryResult<Handle> { … }
fn shell(&mut self, h: Handle, open_faces: &[FaceKey], thickness: f64)  -> GeometryResult<Handle> { … }
fn profile(&mut self, p: &ProfileSpec)                                  -> GeometryResult<Handle> { … }  // a planar face/wire
fn extrude(&mut self, profile: Handle, height: f64)                     -> GeometryResult<Handle> { … }
fn sweep(&mut self, profile: Handle, path: &PathSpec)                   -> GeometryResult<Handle> { … }
fn loft(&mut self, sections: &[Handle])                                 -> GeometryResult<Handle> { … }
```

`EdgeKey`/`FaceKey` are **resolved by the lowerer, not the backend**: `geom::lower`
resolves a `SubShapeRef` tag → a deterministic, canonically-ordered list of
sub-shape keys (the §3 contract) *before* calling the backend, so the
determinism-critical selection lives in `datum-core` and the backend just consumes
keys. The `StubBackend` mirrors each with a `StubNode` variant (records the call,
records the resolved key count) so `datum-core` keeps building/testing with **no
OCCT** — exactly as the fillet slice does.

The OCCT shim (`shim.cpp`/`shim.h`) implements:
`BRepFilletAPI_MakeFillet`/`MakeChamfer` adding **only the keyed edges** (the
selective version of the M10 all-edges call — same OCCT API, a subset of edges);
`BRepOffsetAPI_MakeThickSolid` for `shell` (the open faces removed); a
`BRepBuilderAPI_MakeFace`/`Wire` for `profile`; `BRepPrimAPI_MakePrism` for
`extrude`; `BRepOffsetAPI_MakePipe`/`MakePipeShell` for `sweep`; and
`BRepOffsetAPI_ThruSections` for `loft`. Each REQUIRES `IsDone()` before returning
(map a kernel failure → a clean E-code, never a half-built shape — the fillet
slice's discipline). `TKOffset`/`TKBO` join `TKFillet` in `build.rs` `TK_LIBS`.

### 4.5 typeck rules (`typeck.rs`)

- `.edge_<tag>` / `.face_<tag>` field access on a `Solid`/`Part` → `EdgeSet` /
  `FaceSet` (extend `infer_field`'s existing `Solid | Part | Face => Face` arm to
  branch on the `edge_`/`face_` name prefix). Any tag name is *accepted* at typeck
  (like `inner`/`axis` today); an **unknown tag for that builder is caught at
  lowering** with an E-code, because typeck does not know which solid produced the
  base. (Open question O1 below: tighten to typeck if we thread shape→builder.)
- New builtins in the `builtin(name)` table:
  - `fillet_edges(EdgeSet, Length) -> Solid`, `chamfer_edges(EdgeSet, Length) -> Solid`
  - `edge_between(FaceSet, FaceSet) -> EdgeSet`
  - `shell(Solid, FaceSet, Length) -> Solid` *and* `shell(Solid, [FaceSet], Length) -> Solid`
    (a list-or-single open-face spec; the single form is sugar for a 1-element list)
  - `rect_profile(Length, Length) -> Profile`, `circle_profile(Length) -> Profile`,
    `regular_profile(Count, Length) -> Profile`,
    `rounded_rect_profile(Length, Length, Length) -> Profile`
  - `extrude(Profile, Length, Axis) -> Solid`
  - `arc_path(Length, Angle) -> Path`, `helix_path(Length, Length, Count) -> Path`
  - `sweep(Profile, Path) -> Solid`
  - `loft([Profile], Length, Axis) -> Solid`
- All argument **dimensions are checked by the existing dimensioned-type checker**
  — a `circle_profile(20deg)` (Angle where Length wanted) is the *same* E-code an
  author already gets for `box(20deg, …)`. No new typeck machinery; just table rows.

### 4.6 New E-codes (continue from the current max E0433)

Degenerate-input and reference-resolution failures, each localized with a span,
mirroring the M10 positivity guards (E0422–E0433):

| Code | Fires when | Layer |
|---|---|---|
| `E0434` | a `.edge_*`/`.face_*` tag resolves to **zero** sub-shapes on this solid (e.g. `.face_top` of a non-prismatic blank) — never a silent empty set | geom (lowering) |
| `E0435` | a `fillet_edges`/`chamfer_edges` radius/distance is non-positive (the selective analogue of E0429/E0432) | geom |
| `E0436` | a selective fillet/chamfer radius too large for the smallest *selected* edge (kernel fails to converge) — the selective analogue of E0430/E0433 | geom |
| `E0437` | `shell` thickness non-positive, OR ≥ the solid's smallest half-extent (would consume the whole wall) | geom |
| `E0438` | `shell` open-face set is empty, OR equals **all** faces (nothing left to hollow) | geom |
| `E0439` | a profile builder dimension is non-positive/degenerate (e.g. `rect_profile(0mm, 20mm)`, `regular_profile(2, …)` — a polygon needs ≥ 3 sides) | geom |
| `E0440` | a `Path` builder is degenerate (`arc_path` radius ≤ 0 or angle outside `(0, 2π]`; `helix_path` non-positive pitch/turns) — mirrors revolve's E0427/E0428 | geom |
| `E0441` | `extrude`/`loft` height non-positive | geom |
| `E0442` | `loft` has fewer than 2 profiles, OR more than `MAX_PROFILE_SECTIONS` (the runaway guard, analogue of E0431) | geom |
| `E0443` | `sweep`/`loft`/`extrude` kernel build failed (self-intersecting sweep, non-coplanar loft sections) — mapped from `IsDone()==false`, never a raw kernel message | geom |
| `E0444` | `edge_between(a, b)` names two faces that **do not share an edge** (or share more than one) — an ambiguous/empty edge | geom |

(Confirm the live max in `docs/ERRORS.md` before assigning — assign the next free
numbers; the table above is contiguous from the current E0433.)

### 4.7 Invariant audit

- **Determinism (1).** No `HashMap`; the new arenas are `Vec`. Sub-shape selection
  is the §3 canonical-tie-break rule (geometric, ours, OCCT-stable) — *never*
  kernel iteration order. Same source ⇒ same selected edges/faces ⇒ same geometry.
- **Total, fuel-limited (2).** `loft`'s profile list and `shell`'s open-face list
  are bounded by deterministic const caps (`MAX_PROFILE_SECTIONS`, and the
  existing edge/face counts are bounded by the solid) + E-codes (E0442) — the same
  pattern as `MAX_PATTERN_COPIES`/E0431, since lowering is *not* fuel-limited.
- **No silent failures (3).** Every degenerate/empty/over-large case is one of the
  new E0434–E0444 codes with a span; a zero-match tag is E0434, never an empty
  no-op; a kernel non-convergence is E0436/E0443, never a panic.
- **Same IR (4).** Every new form lowers to the **existing** `GeometryBackend`
  trait (new defaulted methods, both backends implement them) and the existing
  `Design`/`ShapeKind` graph the discharge/optimize/assembly layers already
  consume. `Profile`/`Path` are small parameter enums in new arenas, exactly like
  `Envelope`/`Connector` — no parallel pipeline.

---

## 5. The construction-tag catalog (what tags each builder exposes)

To make Approach A concrete, here is the **initial, finite, hand-defined** tag set.
This is the contract a backend resolution rule must honor. Tags are deliberately
few and obviously-named; we grow the catalog per builder as needed.

| Builder | Face tags | Edge tags |
|---|---|---|
| `box(x,y,z)` | `top` `bottom` `xmin` `xmax` `ymin` `ymax` | `top` (4 top-rim) `bottom` `vertical` (4 uprights) `all` |
| `cylinder(d,h)` | `top` `bottom` `side` (the lateral face) | `top_rim` `bottom_rim` |
| `revolve(...)` (full) | `top` `bottom` `outer` `inner` | `top_rim` `bottom_rim` |
| `extrude(profile,h)` | `cap_top` `cap_bottom` `side` | `top_rim` `bottom_rim` |
| any solid | `all` | `all` |

The universal `all` tag (every face / every edge) makes M10's *all-edges*
`fillet`/`chamfer` a **special case** of the selective ones —
`fillet(s, r) ≡ fillet_edges(s.edge_all, r)` — unifying the M10 builders with this
layer (we keep the M10 spelling as sugar; they lower identically once `edge_all`
exists). Tags propagate through `bore_hole`/`union` by a documented rule (a child's
surviving faces keep their tags; new faces created by the boolean get the boolean's
own tags, e.g. `bore_hole` exposes `.face_bore`); full boolean propagation is the
hardest sub-problem and is **explicitly phased last** (§7, Phase 4).

---

## 6. Key risks

1. **Boolean tag propagation (the topological-naming core).** Naming faces on a
   *primitive* is easy; keeping a tag meaningful after `union`/`cut` is the crux of
   the whole field. **Mitigation:** phase it. Phases 1–3 below operate on
   *primitives and single solids* (where tags are trivially stable); only Phase 4
   tackles tags surviving a boolean, and it does so with an explicit, tested
   propagation rule and a hard fail (E0434) when a tag becomes ambiguous — never a
   silent wrong pick.
2. **Canonical tie-break correctness.** The determinism contract rests entirely on
   the §3 tie-break being *total and ε-stable*. **Mitigation:** a dedicated test
   suite that builds the same solid via two different construction orders and
   asserts the resolved edge/face key lists are identical; an ε chosen well above
   OCCT's meshing jitter.
3. **OCCT kernel fragility** (self-intersecting sweeps, non-coplanar lofts,
   `MakeThickSolid` failing on thin walls). **Mitigation:** every shim call gates
   on `IsDone()` and maps failure to E0436/E0437/E0443 (the fillet slice's exact
   discipline) — a hard part is *rejected with a fixable code*, never half-built.
4. **Scope creep into a full sketcher.** The temptation to add coordinates/arcs as
   authored geometry. **Mitigation:** the §3 rule — profiles/paths are *builtins
   from dimensioned scalars only*; free coordinate input stays banned. If a profile
   the builtins can't express is needed, that is a *new builtin*, reviewed against
   the grammar, not a new syntax.
5. **Relink cost / build economics.** Each shim edit forces an OCCT relink (slow).
   **Mitigation:** land all shim methods for a phase in *one* slice so the relink
   is paid once per phase, not per builder (the night-run economics note).

---

## 7. Phased implementation plan (smallest safe slice first)

Each phase is a green-gate-passing vertical slice on the **fillet template**
(`git show 4ae1dd7`): typeck signature → `eval` dispatch → `ir.rs` variant →
`geom.rs` lower → `GeometryBackend` trait method + `StubBackend` mirror → OCCT shim
→ example `.datum` → tests → E-codes + `docs/ERRORS.md` + `docs/AUTHORING.md`.

**Phase 0 — `Profile` + `extrude` (the wedge; smallest, no references at all). ✅ DONE (`0334b91`).**
Add the `Profile` type, the four `*_profile` builtins, and `extrude(Profile,
Length, Axis)`. This needs **no edge/face reference scheme** (it only *produces*
solids) and **no path type** (the path is the existing `Axis`). It proves the
profile arena, the new type, and the `MakePrism` shim in isolation. *Smallest safe
slice; lands first.* Example: a hex post via `extrude(regular_profile(6, 12mm),
25mm, datum_z())`.

**Phase 1 — `shell`. ✅ DONE (`55cb1fb`).** Add `FaceSet`, the `.face_*` field access + the **box
face-tag catalog** (§5), and `shell(Solid, FaceSet, Length)`. Introduces the
construction-tag scheme and the §3 canonical-resolution rule on the *easiest*
target (a box's 6 planar faces — trivial tie-break), plus the `MakeThickSolid`
shim. First real use of the reference scheme, on a primitive only.

**Phase 2 — selective `fillet_edges`/`chamfer_edges`. ✅ DONE (`4ca6de9`).** Add `EdgeSet`, the
`.edge_*` field access + edge-tag catalog, `edge_between(FaceSet, FaceSet)` (the
Approach-C operator), and the selective fillet/chamfer (a *subset* of edges into
the same OCCT `MakeFillet`/`MakeChamfer` the M10 all-edges builder already uses —
the smallest possible kernel delta). Redefine M10's `fillet`/`chamfer` as sugar for
`edge_all`. Highest user value (selective rounding is the most-requested deep-model
op) and reuses the most existing kernel code.

**Phase 3 — `sweep` + `loft`. ✅ DONE (`e8007ca`).** Add `Path`, `arc_path`/`helix_path`,
`sweep(Profile, Path)`, and `loft([Profile], Length, Axis)` (the `MakePipeShell` /
`ThruSections` shims, the `MAX_PROFILE_SECTIONS` cap + E0442). Depends on Phase 0's
`Profile`. Unlocks threads/springs (helix sweep) and blended transitions — the
showcase deep-modeling features.

**Phase 4 — boolean tag propagation (the hard part, deferred deliberately). ⏸ DEFERRED (not yet started).** Make
`.face_*`/`.edge_*` tags survive `union`/`bore_hole`/`cut` with a documented,
tested propagation rule and E0434 on ambiguity. Only attempt this once Phases 1–2
have proven the reference scheme on primitives. Until Phase 4 lands, selective
references are **specified to work on primitive/single-builder solids**, and a
reference into a post-boolean solid is a clean E0434 — a *documented limitation
with a fixable code*, never a silent wrong result (invariant 3 holds throughout).

**Recommended first slice to implement: Phase 0 (`Profile` + `extrude`).** It is
the smallest thing that moves Pillar 2 forward, touches the fewest invariants
(no reference scheme, no path), establishes the `Profile` type + arena that Phase 3
also needs, and is a clean template-following vertical slice with one shim method.

---

## 8. One-paragraph recommendation (the TL;DR)

Build the edge/face reference scheme by **generalizing the construction-tag
`FaceRef` datum already has** (Approach A) into deterministic `EdgeSet`/`FaceSet`
selectors named by author-facing tags (`b.face_top`, `b.edge_vertical`), with edges
also nameable compositionally as the edge *between two tagged faces* (Approach C);
**reject open geometric-predicate queries** (Approach B) as both a tiny-grammar and
a determinism-of-intent hazard. The determinism guarantee comes from resolving
every tag through a **canonical, ε-tie-broken geometric rule owned by `datum-core`,
never kernel iteration order** — so the same source names the same sub-shapes
across OCCT versions. For sweep/loft, **do not build a sketcher**: add two opaque
types, `Profile` and `Path`, produced *only* by dimensioned-scalar builtins
(`rect_profile`, `circle_profile`, `arc_path`, `helix_path`, …), keeping the
absolute-coordinate ban and the tiny grammar intact — a *vocabulary* addition, not
a *grammar* addition. Everything lowers to the **same** `GeometryBackend` trait
(new defaulted methods, mirrored in `StubBackend`) and the **same** `Design`/IR the
discharge/optimize/assembly layers consume, with a fresh contiguous block of
localized E-codes (E0434–E0444) for every degenerate/empty/over-large/ambiguous
case. Ship it in five phases, smallest first: **`Profile`+`extrude` → `shell` →
selective `fillet_edges`/`chamfer_edges` → `sweep`+`loft` → boolean tag
propagation**, deferring the genuinely hard topological-naming-through-booleans
problem to last while keeping every earlier phase fully invariant-holding and
green.
