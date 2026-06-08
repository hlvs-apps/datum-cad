# Design: importing foreign geometry + the insertion-bevel builder (Pillar 5)

> **Status (2026-06-08):** **Phases 1–3 SHIPPED (M12), green + committed**
> (`e2153d8` import + measure + export, `ca5e75e` boolean + connect, `35899a8`
> insertion-bevel + pocket-to-fit + verified fit, `069a2b3` adversarial-review fix;
> 789 workspace tests, clippy clean). **Phase 4 (the asset manifest, Approach C) is
> DEFERRED to M13/BOM.** This scopes Pillar 5 (VISION.md): accept an
> externally-supplied B-rep (STEP/STL) as a **fixed, already-manufactured**
> reference solid, and **derive new features against it** — chiefly an **insertion
> bevel / lead-in chamfer** parameterized by clearance, lead-in distance, and a
> fit class, so an author can design *packaging* (trays, fixtures, sockets) that
> accepts the foreign part with a **compiler-verified** fit. It is the rationale of
> record for the M12 slice; see `NIGHT_LOG.md` (M12) for what landed.
>
> Read first: [`VISION.md`](../../VISION.md) Pillar 5; [`LANGUAGE.md`](../../LANGUAGE.md)
> §0 (limits), §3.1 (`import "path"`), §11–12 (interfaces + fit classes);
> [`docs/design/pillar2-modeling-vocabulary.md`](pillar2-modeling-vocabulary.md)
> (the house style, the construction-tag/edge-tag scheme, and the §3 determinism
> contract this doc reuses verbatim); `fit.rs` (fit-class arithmetic);
> `discharge.rs` + `ir.rs::{Obligation, ObligationPredicate, Metric}` (the
> clearance/interference machinery that *verifies* the derived fit). The fillet
> vertical slice (`git show 4ae1dd7`) is still the canonical builder template.

---

## 1. The problem, and what already exists to build on

### 1.1 The use case (the user's words)

> "import other parts, accept them as already-manufactured geometry, but for
> example be able to generate an insertion bevel (with configurable tolerance,
> distance, etc.) for them — so we can design packaging."

Concretely: a bought connector, a customer's casting, a PCB, a motor — geometry
we did **not** design and cannot edit. We design *around* it: a tray that cradles
it, a socket it plugs into, a fixture that holds it for machining. The single
highest-value derived feature is the **insertion bevel** (lead-in chamfer): the
ramp on the *mouth* of a pocket that guides the foreign part in, absorbs
misalignment, and sets the running clearance. Get the bevel's geometry and
clearance wrong and the part either won't seat or rattles — exactly the thing a
fit-class + obligation system should be able to *prove* right.

### 1.2 What datum already has that this leans on

This pillar is unusually well-supported by existing machinery — it is mostly a
*new input source* plus *new builders*, not new compiler theory:

| Capability | Where it lives | What Pillar 5 reuses it for |
|---|---|---|
| The `import "path"` lexer token + the **E0389 project-root sandbox** | `token.rs::Str`, `module.rs::import_within_root` (canonicalize → reject escapes) | the *same* string-path mechanism and the *same* sandbox to reference an external **asset** file (§2) |
| The construction-**tag** edge/face scheme + the §3 canonical ε-tie-broken resolution rule | `ir.rs::SubShapeRef`, `geom::lower` resolves tags → kernel keys in `datum-core` | naming the foreign part's **mating feature** so the bevel can be derived against it (§3) |
| Selective `chamfer_edges` / `fillet_edges` + `edge_between` | `ShapeKind::ChamferEdges`, `lower_chamfer_edges` | the insertion bevel **is** a chamfer applied to a pocket's mouth edge (§3.3) |
| ISO **fit-class arithmetic** (`H7/g6` → clearance/transition/interference, min/max in µm) | `fit.rs::{FitResult, classify}` | turning a fit class into a *numeric clearance band* the bevel + pocket are sized to (§3.2) |
| `clearance` / `interference` **obligations**, measured against real geometry, discharged Pass/Fail/Indeterminate | `ir.rs::{Obligation, ObligationPredicate, Metric}`, `discharge.rs` (`backend.distance` / `backend.common_volume`) | **verifying** the derived fit: `clearance(pocket, part) >= gap` is compiler-checked, not hoped (§3.4) |
| STEP/STL **export** through OCCT | `datum-occt/src/lib.rs::{write_step, write_stl}` | the symmetric **read** path: `STEPControl_Reader` / `RWStl` are the inverse of the writers already linked (§4.4) |
| Connectors place solids without coordinates | `assembly.rs`, `connect`/`bolt`/`mesh` | placing the imported solid relative to our packaging via a **connector**, never x/y/z (§2.4) |

The gap is therefore narrow and well-bounded: **(a)** a way to *name + place* an
external file inside the tiny grammar and the sandbox; **(b)** an *immutable
reference solid* in the IR that is nonetheless measurable / boolean-able /
connectable; **(c)** the *insertion-bevel builder* that composes with the existing
chamfer + edge-tag + fit + obligation stack; and **(d)** an *invariant audit* that
keeps an external B-rep from breaking determinism or the no-I/O-in-evaluator rule.

---

## 2. The grammar question (the crux): how does an author reference + place an external file?

This is the genuinely hard part, and it collides head-on with two §0 limits:

- **No general strings.** The *only* string literal in the language is the
  `import "path"` path (`token.rs` comment: "Used by `import \"relative/path\"`").
  We cannot add a `load_step("part.step")` builtin without inventing a general
  string value — straight through the grammar wall.
- **No absolute coordinates.** Positions derive from connectors (`connect`,
  `bolt`, `mesh`), never x/y/z. So *placing* the imported solid cannot be
  `at(10mm, 0mm, 5mm)` either.

We need an authored reference to a *file* and an authored *placement*, both inside
that box. Three approaches.

### Approach A — a dedicated `import_geometry` ITEM that reuses the `import`-path lexer token + the E0389 sandbox, binding a named immutable `Solid`

**Idea.** Add a top-level *item* (sibling to `import` / `struct` / `fn`, §3 of
`LANGUAGE.md`) whose path uses the **same `Str` token** `import` already uses, and
which goes through the **same `module.rs` sandbox** (`import_within_root` →
`canonicalize` → reject anything that escapes the project root). It binds a single
module-scoped, **immutable** name of type `Solid`:

```datum
import_geometry connector_x "vendor/connector_x.step";   // a bought part, project-relative, sandboxed
import_geometry bracket     "assets/bracket.stl" as bracket_ref;   // explicit alias optional

fn main() {
    // `connector_x` is a Solid: measurable, boolean-able, connectable — but NOT editable.
    let tray = make_tray();
    emit assembly(place(tray), place_against(connector_x, tray.socket));
}
```

- **Pros.**
  - **Zero new lexer surface.** It reuses `Token::Str` (the *only* legal string)
    and the *exact* E0389 sandbox + `canonicalize` traversal-hardening that
    `import` already enforces — an attacker-supplied `import_geometry x "/etc/..."`
    or `"../../secret.step"` is rejected by the *same* code path, no new security
    review surface.
  - It is an **item**, so the binding is established once, at module load, with a
    stable name — exactly the shape a "this is a fixed input" declaration should
    have, and parallel to how `import` brings in a module.
  - The bound name is an ordinary `Solid` *handle* into a new IR arena (§4.3), so
    everything downstream (`measure`, `union`, `clearance`, connectors) sees a
    normal `Solid` with **no special-casing** — same-IR (invariant 4).
  - Placement reuses **connectors** (§2.4) — no coordinate grammar needed.
- **Cons.**
  - One new item keyword (`import_geometry`) + one parse rule. Small, but it *is*
    grammar growth (mitigated: it is the *minimum* — an item, not an expression
    sublanguage).
  - The binding is global/module-scoped (like an `import`), not a local `let`.
    That is actually correct for "a fixed external asset," but it means a helper
    `fn` cannot *return* a freshly-imported solid — import is a declaration, not a
    runtime value. (Acceptable: a bought part is a fixed fact about the project,
    not a computed value.)

### Approach B — a path-literal *type* + a `load_solid(path: Path?)` builtin (a runtime value)

**Idea.** Promote the path string to a first-class (but heavily-restricted) value
type, so `let p = "vendor/connector_x.step";` is legal and `load_solid(p)` returns
a `Solid` like any other builder.

- **Pros.** Uniform with other builders (`cylinder`, `box`): import is "just a
  builtin." A helper `fn` could compute which file to load.
- **Cons.**
  - **Breaks the no-general-strings limit head-on.** The moment a string is a
    *value* (assignable, passable, returnable), the language has general strings —
    every argument against them in §0 reapplies (string ops creep in; the lexer
    "only quotes for `import`" invariant is gone).
  - The sandbox check now has to happen at **eval time** on a possibly-computed
    string — but the evaluator is **total and I/O-free** (invariant 2); it must not
    touch the filesystem to `canonicalize`. So either the check moves out of eval
    (then why is the path a runtime value?) or eval does I/O (forbidden). The whole
    appeal of a runtime value collapses against the sandbox + no-I/O rules.
  - "Compute which file to load" is a *non-determinism magnet*: a path derived from
    a parameter means the *same source* can reference *different files*. Determinism
    of intent (the §2 hazard pillar2 already rejected for query predicates) is
    violated.

### Approach C — a build-time asset *registry* (a manifest file lists assets; source references them by a bare identifier)

**Idea.** A project-level `assets.datum` (or a manifest) declares the external
files and content hashes; source refers to them by a plain identifier
(`asset::connector_x`) with **no string in the source at all**.

- **Pros.** Source contains *no* path string (purest tiny-grammar story); the
  manifest is the single audited place where external files + hashes live (great
  for the determinism/content-addressing story, §4.2); maps cleanly onto a future
  procurement/BOM layer (an asset is a thing with a hash and provenance).
- **Cons.**
  - Two files to keep in sync (the manifest + the source) for the *common* one-off
    case — heavier than A for "I just want to drop in one STEP file."
  - The manifest needs *its own* tiny grammar (it lists paths → it needs the
    string mechanism *somewhere*), so it doesn't actually *remove* the path string,
    it *relocates* it — and now in a second grammar.
  - It is really a **layer on top of A** (A's `import_geometry` *is* a one-line
    inline registry entry); the manifest is the scaled-up version, valuable later
    when there are dozens of assets + procurement metadata, not for the first
    slice.

### Recommendation — **Approach A** (the dedicated `import_geometry` item), with **C** as the future scale-up; reject **B**

Adopt **A**: a dedicated `import_geometry <name> "path" [as <alias>];` item that
reuses the **`Str` token** and the **E0389 sandbox** verbatim, binding an
**immutable** module-scoped `Solid`. It is the smallest grammar delta that keeps
*both* hard limits intact:

- **No-general-strings** survives: the path is still *only* a string in an
  `import`-family item, never a value (you cannot assign, pass, slice, or compute
  it) — the exact carve-out the language already makes for `import`.
- **No-absolute-coordinates** survives: the imported solid carries **no authored
  position**; it is placed by a **connector** (§2.4), like every other part.
- The **sandbox is free**: same `canonicalize`-and-reject-escapes path as E0389,
  so the security posture is identical and already reviewed.

**Reject B** (path-as-value) because it breaks no-general-strings *and* forces a
choice between eval-time I/O (violates invariant 2) and determinism-of-intent
hazards. **Defer C** (manifest registry) to the procurement/BOM milestone (M13),
where an asset *should* grow a hash + provenance + SKU — at which point the
manifest is the right home and A's `import_geometry` becomes its inline shorthand.

### 2.1 The imported solid is an IMMUTABLE reference — but a full first-class `Solid`

The binding is **read-only**: there is no operation that mutates the imported
B-rep in place (you cannot `fillet` *into* it, re-tag its faces freely, or edit its
topology — it is a bought part). The IR enforces this structurally: the
`ImportedSolid` node has **no solid inputs** (it is a *leaf*, like `box`/`cylinder`)
and is never the target of an in-place edit. But it is otherwise a **complete
`Solid`**:

- **Measurable** — `measure(connector_x)` (bbox/volume) works through the normal
  `GeometryBackend` measurement methods.
- **Boolean-able** — `union(tray, connector_x)`, `bore_hole`/`cut` against it work;
  the imported solid is a normal operand. (Editing the *result* is fine — that
  result is *our* derived solid; the *foreign* solid stays untouched.)
- **Connectable** — it can carry connectors and be placed by `connect`/`bolt`
  (§2.4), so packaging positions itself relative to it.
- **Reference-against-able** — its mating feature can be *named* (§3.1) and a bevel
  derived against it.

The immutability is a *typeck + IR* property (no node consumes it as an editable
base for `fillet`/`shell`/`chamfer` — those produce a *new* solid and the M10.5
rule already requires their base be one we built with tags; a bare imported solid
has only the universal `all` tag and the §3.1 mate-feature tags). It is **not** a
new *type* — it is a `Solid`, so no downstream code special-cases it.

### 2.2 Why STEP and STL differ (and why the type must not)

A **STEP** import yields a true B-rep (exact faces/edges → measurable, boolean-able,
its mate features nameable by §3.1). An **STL** import yields a *mesh* (triangle
soup → measurable by bbox, usable as a boolean operand after a mesh→solid heal, but
its faces are facets, not nameable analytic features). The type is `Solid` for
both; the **capability difference is enforced at lowering with an E-code** (§3.1):
deriving a bevel against an STL mate feature that the kernel cannot identify as a
clean cylindrical/planar face is a localized `E0451`, never a wrong guess. (First
slice: STEP is the primary path; STL is import-and-measure-and-boolean only.)

### 2.3 Failure of the file itself is build-time, localized, and clean

The path resolves and the file is *read at build/lower time* (§4.1), never in the
evaluator. A missing file, an unreadable file, a malformed STEP, or a reader that
produces zero solids is a localized **E0445/E0446** (§4.6) pinned to the
`import_geometry` item's span — never a panic, never a half-built shape (the OCCT
shim gates on `reader.TransferRoots()` / `IsDone()` exactly as the writers gate on
`IsDone()`).

### 2.4 Placement: a connector on the imported solid (no coordinates)

The author places the imported part the way every part is placed — a connector:

```datum
// The imported solid exposes a mate feature we TAG (§3.1); packaging connects to it.
let tray = make_tray();                       // we designed this
connect(tray.socket, connector_x.mate_pin);   // position derived, never x/y/z
emit assembly(place(tray), place(connector_x));
```

This reuses the assembly solver wholesale: DOF / collision / insertion-order /
tool-access all already run over a connector graph, and an imported solid is just
another node in it.

---

## 3. The insertion-bevel builder

The insertion bevel is a **lead-in chamfer on the mouth of a pocket**, sized so the
foreign part enters with a known clearance. It is the composition of three things
datum already has — a *named edge* (the pocket mouth), a *chamfer* (the bevel
geometry), and a *fit/clearance* (the gap) — plus one new builder that ties them
together and **emits the obligation that verifies the result**.

### 3.1 Naming the foreign part's mating feature

To derive a bevel *against* the foreign part, we must name its **mating feature**
(the cylindrical boss, the rectangular plug, the rim that enters our pocket). This
reuses the §3 (pillar2) construction-tag scheme — but the imported solid was not
built by *our* builders, so it has no construction history to tag. Instead we tag
it by a **deterministic geometric mate-feature rule** owned by `datum-core`,
exposed as a small, finite set of mate tags resolved exactly like §3's face tags
(canonical ε-tie-broken geometric ordering, never kernel iteration order):

| Mate tag on an imported `Solid` | Resolves to | Used for |
|---|---|---|
| `.mate_outer` | the dominant outer mating envelope (the largest analytic cylindrical or prismatic outer face set) | a part that plugs *into* our pocket |
| `.mate_bore` | the dominant inner cylindrical face (a hole the part exposes) | a part our boss plugs *into* |
| `.mate_face` | the planar seating face (the flat the part rests on) | the datum plane the lead-in measures from |

These are **the same `SubShapeRef` mechanism** (`FaceSet`/`EdgeSet`, §4.2 of
pillar2), so the resolution code, the canonical tie-break, and the zero-match
E-code (E0434 → here specialized E0450) are reused, not reinvented. A mate tag that
the kernel cannot resolve to a clean analytic feature (the STL case, or a part with
no obvious mating envelope) is a localized **E0450/E0451**, never a guess.

The *characteristic dimension* the bevel and pocket are sized to (the plug
diameter, or the across-flats of a prism) is **measured** off the resolved mate
feature at build time — the author never types the foreign part's size (it is a
fact of the file, and typing it would let source and file silently disagree).

### 3.2 From fit class → numeric clearance band (reuse `fit.rs`)

The bevel is parameterized by **clearance**, **lead-in distance**, and a **fit
class** — exactly the user's "configurable tolerance, distance, etc." The fit class
is the existing `FitClass` ident (`H7/g6`, §12 of `LANGUAGE.md`); `fit.rs` already
turns a hole/shaft pair into a min/max interference band in µm. The insertion-bevel
builder consults `fit::classify` to derive the **pocket nominal size** from the
foreign part's *measured* mate dimension plus the fit's clearance band:

```
measured mate Ø (from §3.1)  ──fit.rs(H7/g6 at that size band)──▶  pocket nominal Ø + clearance band
```

So `H7/g6` produces a guaranteed-gap pocket (running clearance), `H7/p6` a press —
the *same* fit arithmetic the compiler already uses, now sizing a pocket instead of
classifying a bore. The explicit `clearance` argument (a `Length`) is the **minimum
gap the bevel mouth opens to**; the fit class governs the *body* of the pocket.
(Both forms supported: a bare `clearance` length for a one-off, or a `FitClass` for
a standards-traceable fit — mirroring how a `Bore` carries `fit: FitClass`.)

### 3.3 The builder, composed from chamfer + edge tags

```datum
let tray   = box(60.0mm, 40.0mm, 25.0mm);
let mouth  = tray.edge_top;                          // §3 edge tag — the pocket-rim edges
// pocket sized to the foreign part with a running clearance + a 3mm lead-in ramp:
let pocket = pocket_to_fit(tray, connector_x.mate_outer, H7/g6);   // pocket nominal from fit
let leadin = insertion_bevel(pocket, mouth, connector_x.mate_outer,
                             clearance: 0.15mm, lead_in: 3.0mm, fit: H7/g6);
```

`insertion_bevel` **lowers to a `ChamferEdges` node** (the §4 pillar2 selective
chamfer) on the pocket-mouth edges, with the chamfer's setback **derived** from the
clearance + lead-in geometry (the bevel angle and depth are computed from
`lead_in` and the clearance band, not authored as a raw setback). It is, in IR
terms, "a chamfer whose distance is computed from the fit," so it reuses
`BRepFilletAPI_MakeChamfer` and the entire E0435/E0436 degenerate/over-large guard
machinery — **no new kernel op**. The novelty is purely the *parameterization*
(fit + clearance + lead-in → setback) and the *emitted obligation* (§3.4).

### 3.4 The fit is VERIFIED, not hoped (reuse `discharge.rs`)

The whole point of doing this in datum and not Fusion: the derived fit is
**compiler-checked**. `insertion_bevel` / `pocket_to_fit` **emit a clearance and an
interference obligation** against the imported solid, exactly the existing
`ir.rs::Obligation` + `ObligationPredicate` (`Metric::Clearance` →
`backend.distance`; `Metric::Interference` → `backend.common_volume`):

```datum
// emitted implicitly by pocket_to_fit / insertion_bevel (the author may also write them):
obligation(clearance(pocket, connector_x) >= 0.10mm, fdm);   // the part fits with the min gap
obligation(interference(pocket, connector_x) <= 0.0, fdm);   // and does not interpenetrate
```

At `datum verify` / `datum build`, `discharge.rs` **measures** the real distance and
common-volume between the *built* pocket geometry and the *imported* B-rep and
returns Pass / hard-Fail (D0001) / Indeterminate — the same engine, now with one
operand being foreign geometry. If the bevel + pocket are mis-sized, the clearance
obligation **hard-fails (exit 1)** with a measured value ("measured clearance
0.02mm < required 0.10mm"); if they interpenetrate, the interference obligation
fails. **The bevel's fit is a compiler gate, not a hope.** The near-tangent
indeterminate band (`discharge.rs`'s ε-clamp) applies unchanged, so a measurement
that cannot confidently pass is exit 3 (INDETERMINATE), never a silent pass.

### 3.5 The packaging example (concrete, end-to-end)

A tray pocket that accepts the imported `connector_x` with a known lead-in +
clearance, fully verified:

```datum
import_geometry connector_x "vendor/connector_x.step";

fn make_tray() -> Solid {
    let blank  = box(60.0mm, 40.0mm, 25.0mm);
    // hollow the blank into a tray, open top, 2mm wall (M10.5 shell):
    let tray   = shell(blank, blank.face_top, 2.0mm);
    return tray;
}

fn main() {
    let tray   = make_tray();
    // size the pocket to the foreign part with a running clearance fit:
    let pocket = pocket_to_fit(tray, connector_x.mate_outer, H7/g6);
    // a 3mm lead-in ramp on the pocket mouth so the part self-guides on insertion:
    let cradle = insertion_bevel(pocket, pocket.edge_pocket_mouth, connector_x.mate_outer,
                                 clearance: 0.15mm, lead_in: 3.0mm, fit: H7/g6);
    // place the foreign part against the cradle via a connector (no coordinates):
    connect(cradle.pocket_seat, connector_x.mate_face);
    // the fit is verified against the real imported B-rep:
    obligation(clearance(cradle, connector_x) >= 0.10mm, fdm);
    obligation(interference(cradle, connector_x) <= 0.0, fdm);
    emit assembly(place(cradle), place(connector_x));
}
```

`datum build packaging.datum -o tray.step` then: reads the STEP at build time,
builds the tray + pocket + bevel, **measures** clearance and interference against
the imported B-rep, and exits 0 only if the part demonstrably fits with the
lead-in. Change the part file → the pocket re-sizes from the new measured mate Ø
and re-verifies. *That* is "design packaging against a bought part," with the
compiler as the judge.

---

## 4. Proposed additions

### 4.1 The architectural rule that protects every invariant: import happens at LOWER time, not in the evaluator

This is the load-bearing decision. The pipeline is
`lex → parse → typeck → evaluate → IR → static check → (build) lower → OCCT`
(`pipeline.rs`). The **evaluator is total, fuel-limited, and I/O-free** (invariant
2). Therefore:

- The evaluator **never reads the file.** It records the *path* (already
  sandbox-validated at module-load by the E0389 machinery, which runs before eval)
  as a string field on an `ImportedSolid` IR node, and treats the node as an opaque
  leaf `Solid` — like `box`, but with provenance instead of dimensions. No I/O, no
  fuel concern, no unbounded work in eval.
- The **file is read in `geom::lower`** (build/lower time), which is *already* the
  only place that touches OCCT and is *not* fuel-limited (it is the same phase that
  calls `box3`/`fuse`/`write_step`). `lower_imported_solid` calls a new
  `backend.import_step(path)` / `import_stl(path)`, gates on the reader's
  `IsDone()`/`TransferRoots()`, and maps failure to E0445/E0446 — exactly the
  discipline `write_step` uses for `IsDone()`.
- `datum check` (static, no geometry) therefore **does not read the asset** — it
  validates the path against the sandbox and type-checks the binding, nothing more.
  An author's `check` loop stays fast and I/O-light; the file is only read when
  geometry is actually built (`build`/`verify`).

### 4.2 Determinism + content-addressing of an external input

An imported B-rep is **external input** — the one thing that could break "same
source ⇒ same result." Two rules close that:

1. **Content hash recorded in the IR.** At lower time, before transferring the
   B-rep, the backend computes a content hash (e.g. SHA-256) of the *file bytes*
   and the lowerer records it on the IR node. The hash is part of the build's
   deterministic fingerprint: the *same file* ⇒ same hash ⇒ same geometry; a
   *changed file* ⇒ different hash, so a stale build cannot masquerade as current.
   (This is the seed of the Approach-C manifest: the hash is exactly what a future
   `assets` manifest pins.) The hash is computed at lower time (I/O), never in eval.
2. **Deterministic kernel transfer + canonical sub-shape resolution.** OCCT's
   `STEPControl_Reader` is deterministic for a fixed file (same shape, same topology
   order *for that file*); and crucially, every *sub-shape name* we expose
   (`.mate_outer`, `.edge_pocket_mouth`) resolves through the **§3 canonical
   ε-tie-broken geometric rule in `datum-core`**, never OCCT iteration order — so
   even if a future OCCT version reorders the read shape's faces, the *same mate
   feature* is named. This is the identical guarantee pillar2 already proved for
   built solids, extended to read solids.

Determinism is therefore: *same source* + *same asset bytes* (pinned by hash) ⇒
*same geometry* + *same named features* (pinned by the canonical rule). The asset
bytes are part of the source-of-truth, made explicit by the hash.

### 4.3 IR additions (`ir.rs`) — one leaf node + a small arena, same-IR

A new `ShapeKind` leaf (no solid inputs — like `Box`/`Cylinder`), plus a tiny
arena for the import descriptors (mirroring `profiles`/`paths`):

```rust
/// A FOREIGN, already-manufactured B-rep brought in by `import_geometry`. An
/// IMMUTABLE leaf Solid (no solid inputs — like `Box`): measurable, boolean-able,
/// connectable, but never edited in place. The file is read at LOWER time (not in
/// the fuel-limited evaluator); the recorded `asset` indexes a deterministic
/// descriptor (path + format + content hash) so the same bytes ⇒ same geometry.
ShapeKind::ImportedSolid { asset: AssetId },

/// A deterministic descriptor of an imported asset, in a `Vec` arena on `Design`
/// (insertion-ordered, never a `HashMap`), indexed by `AssetId` — exactly like
/// `Design::profiles`/`paths`.
pub struct ImportedAsset {
    pub path: String,          // project-relative, ALREADY sandbox-validated (E0389) at module load
    pub format: AssetFormat,   // Step | Stl (from the file extension, validated at lower)
    pub content_hash: Option<String>, // SHA-256 of the file bytes; filled at lower time, None pre-build
    pub span: Span,            // the `import_geometry` item's span, for localized E-codes
}
pub enum AssetFormat { Step, Stl }
```

The mate-feature tags (`.mate_outer`/`.mate_bore`/`.mate_face`) and the pocket-mouth
edge tag reuse the **existing `SubShapeRef`** (no new IR type). `insertion_bevel`
lowers to an **existing `ShapeKind::ChamferEdges`** whose `distance` is computed
from the fit/clearance/lead-in; `pocket_to_fit` lowers to an existing
`BoreHole`/`cut` sized from the measured mate Ø + fit band. **No parallel pipeline**
— the only genuinely new IR is the immutable-leaf `ImportedSolid` + its descriptor
arena.

### 4.4 New `GeometryBackend` trait methods (`geom.rs`) — defaulted to `Err`, mirrored in the stub

Following the defaulted-method precedent (`revolve`/`fillet`/`shell` all default to
a clean `Err`), and symmetric with the existing `write_step`/`write_stl`:

```rust
fn import_step(&mut self, path: &Path) -> GeometryResult<(Handle, String)> { … default Err … }  // (solid, content_hash)
fn import_stl (&mut self, path: &Path) -> GeometryResult<(Handle, String)> { … default Err … }
```

The OCCT shim implements `import_step` via **`STEPControl_Reader`** (`ReadFile` →
gate on `IFSelect_RetDone` → `TransferRoots` → `OneShape`, REQUIRE a non-null solid
else E0446) and `import_stl` via **`RWStl::ReadFile`** → a `TopoDS_Shape`
(optionally healed to a solid for boolean use). `STEPControl_Reader`/`RWStl` live in
`TKSTEP`/`TKXSCAF` / `TKSTL`, joining the export libs already in `build.rs`
`TK_LIBS`. Each gates on the reader's done-flag before returning (the
`write_step`-style `IsDone()` discipline) — a malformed file is a clean E-code,
never a half-built or null shape.

The `StubBackend` mirrors both with a `StubNode::Imported { path, hash }` variant
that records the call and synthesizes a **deterministic placeholder bbox** (so
`datum-core` keeps building/testing with **no OCCT**, exactly as every other
builder's stub does — the import surface stays testable kernel-free).

### 4.5 typeck rules (`typeck.rs`)

- `import_geometry <name> "path" [as <alias>];` binds `<name>` (or `<alias>`) at
  module scope with type **`Solid`** — *immutable* (not re-assignable; not a valid
  base for in-place editors beyond the universal tags). The path is the `Str`
  token; the sandbox check is the existing E0389 path (module load), not typeck.
- `.mate_outer` / `.mate_bore` / `.mate_face` field access on a `Solid` →
  `FaceSet` (the existing `infer_field` `Solid|Part|Face => Face` arm extended to
  branch on the `mate_` prefix, exactly as it branches on `face_`/`edge_`).
- New builtins in the `builtin(name)` table:
  - `pocket_to_fit(Solid, FaceSet, FitClass) -> Solid` — size a pocket in the base
    solid to the mate feature with the fit's clearance band.
  - `insertion_bevel(Solid, EdgeSet, FaceSet, clearance: Length, lead_in: Length, fit: FitClass) -> Solid`
    — the lead-in chamfer on the pocket mouth, derived against the mate feature.
    (Named arguments are *not* a grammar feature today; the first slice uses
    **positional** args `insertion_bevel(pocket, mouth, mate, clearance, lead_in,
    fit)` — the `name:` spellings above are documentation sugar. A `Bevel { … }`
    *struct* argument is the tiny-grammar-clean way to name them, mirroring
    `Bore { d, fit }`; chosen in Phase 3.)
- All dimensions checked by the **existing dimensioned-type checker** — an
  `insertion_bevel(..., 3.0mm, 5deg, ...)` (Angle where a `lead_in` Length is
  wanted) is the *same* dimension E-code an author already gets for `box(20deg,…)`.
  No new typeck machinery; just table rows.

### 4.6 New E-codes (continue from the live max — confirmed below)

**Confirmed against `docs/ERRORS.md` (2026-06-07):** the geom band's live max is
**`E0444`** (`edge_between` ambiguity); the DFM band starts at **`E0500`**. So
`E0445`–`E0457` are free and contiguous in the geom band, below E0500. (Re-confirm
`grep -nE 'E04[0-9][0-9]|E0500' docs/ERRORS.md` before assigning — take the next
free numbers if anything landed since.)

| Code | Fires when | Layer |
|---|---|---|
| `E0445` | `import_geometry` file is **missing / unreadable** at build (resolved, sandbox-OK, but no readable file) | geom (lower) |
| `E0446` | the file is present but the **reader fails / yields no solid** (malformed STEP, `IFSelect_RetDone` false, null `OneShape`) | geom |
| `E0447` | **unsupported asset format** — the extension is not `.step`/`.stp`/`.stl` (the read-side analogue of the export bad-extension rule) | geom |
| `E0448` | an **STL** import is used where a **clean analytic mate feature** is required (a facet mesh has no nameable cylindrical/planar mate) | geom |
| `E0449` | the imported solid is used as a base for an **in-place editor that requires construction tags** it does not have (you cannot `fillet`/`shell` a bought part's history) | typeck/geom |
| `E0450` | a `.mate_*` tag resolves to **zero** mate features on the imported solid (no dominant outer/bore/seating face) — the import analogue of E0434 | geom |
| `E0451` | a `.mate_*` tag is **ambiguous** (two equally-dominant mate envelopes after the §3 tie-break) — never a silent pick | geom |
| `E0452` | `pocket_to_fit` / `insertion_bevel` fit class is **`Invalid`** (e.g. `H7/H7`, no defined interference) — reuses `fit.rs::FitClassKind::Invalid`, the E0408 analogue at a builder | geom |
| `E0453` | `insertion_bevel` **lead-in distance** non-positive, OR ≥ the pocket depth (the bevel would consume the whole wall) | geom |
| `E0454` | `insertion_bevel` **clearance** non-positive, OR so large the lead-in cannot form a valid ramp | geom |
| `E0455` | the derived bevel **chamfer setback** is too large for the pocket-mouth edge (kernel chamfer fails to converge) — delegates to the existing E0436 reason, surfaced here | geom |
| `E0456` | `pocket_to_fit` cannot size a pocket — the measured mate Ø + fit band would **exceed the base solid's wall** (no material left) | geom |
| `E0457` | the imported solid's **content hash could not be computed** (the file changed mid-build / I/O error after the read) — a determinism guard, never a silent skip | geom |

These mirror the M10/M10.5 positivity-and-resolution guard style (E0422–E0444):
every degenerate / missing / ambiguous / over-large case is a localized E-code with
a span, never a panic, empty no-op, or silent wrong pick.

### 4.7 Invariant audit

- **Determinism (1).** No `HashMap`; the asset arena is a `Vec` (`AssetId`), like
  `profiles`/`paths`. External input is pinned by a **content hash** (§4.2) so the
  same bytes ⇒ same geometry; every sub-shape name resolves by the §3 **canonical
  ε-tie-broken geometric rule in `datum-core`**, never OCCT iteration order, so the
  same source names the same mate feature across OCCT versions. *Same source +
  same asset bytes ⇒ same result.*
- **Total, fuel-limited evaluator (2).** The evaluator **never does I/O**: it
  records the (already-sandbox-validated) path on a leaf IR node and stops. The
  file read, hash, and B-rep transfer happen at **lower time** (the non-fuel-limited
  build phase that already calls OCCT) — so an arbitrarily large STEP cannot make
  *eval* run away; lowering's work is bounded by the file the kernel reads, and
  reader failure is E0445/E0446, not a hang.
- **No silent failures (3).** Missing/unreadable/malformed file (E0445/E0446),
  unsupported format (E0447), STL-mate-not-analytic (E0448), illegal in-place edit
  (E0449), zero/ambiguous mate (E0450/E0451), invalid fit (E0452), degenerate
  lead-in/clearance (E0453/E0454/E0455/E0456), un-hashable asset (E0457) — each is a
  localized E-code with a span. And the *fit itself* is gated by the existing
  clearance/interference obligations (Pass/Fail/Indeterminate), so a mis-sized bevel
  hard-fails (exit 1) or is INDETERMINATE (exit 3), **never a silent geometric
  near-miss** (§3.4).
- **Same IR (4).** The only new IR is the immutable-leaf `ImportedSolid` + its
  descriptor arena; `insertion_bevel` lowers to the **existing** `ChamferEdges`
  node, `pocket_to_fit` to existing `BoreHole`/`cut`, the mate tags to the existing
  `SubShapeRef`, and the verification to the existing `Obligation`/`discharge`
  engine. The import is a new **input source** and a new **leaf**, consumed by the
  *same* lowering / measurement / discharge / assembly machinery — no parallel
  pipeline. Connectors place it; the assembly solver sees an ordinary node.

---

## 5. The sandbox/security audit (an external B-rep is untrusted input)

Pillar 5 is the first feature that lets source name a *file outside the source
itself*, so the threat model is explicit:

- **Path traversal / arbitrary read** is closed by **reusing E0389 verbatim**: the
  `import_geometry` path goes through the *same* `module.rs::import_within_root`
  → `canonicalize` → reject-if-escapes-root logic (`canonicalize` resolves symlinks,
  so a symlink pointing outside the tree is rejected by its real target). An
  absolute path or a `../..` climb is rejected before any read — no new attack
  surface beyond what `import` already hardened.
- **Malicious/huge file (DoS)** cannot hang the *evaluator* (it never reads the
  file — invariant 2). At lower time the reader gates on `IsDone()`/`TransferRoots`
  and a null/failed transfer is E0446; a pathological file fails to transfer rather
  than running unbounded work in the total evaluator. (A future hard cap on file
  size / triangle count is a clean E-code extension, noted as a risk in §7.)
- **Determinism tampering** (swapping the asset under a green build) is caught by
  the **content hash** (§4.2): the build's fingerprint includes the bytes, so a
  changed asset is a changed build, never a stale pass.

---

## 6. Phased implementation plan (smallest safe slice first)

Each phase is a green-gate vertical slice on the **fillet template** (`git show
4ae1dd7`): typeck signature → `eval` dispatch → `ir.rs` node → `geom.rs` lower →
`GeometryBackend` method + `StubBackend` mirror → OCCT shim → example `.datum` →
tests → E-codes + `docs/ERRORS.md` + `docs/AUTHORING.md`.

**Phase 1 — `import_geometry` as an immutable reference Solid: import + MEASURE + EXPORT it. (smallest safe slice; lands first.) ✅ DONE (`e2153d8`).**
Add the `import_geometry` item (reusing `Str` + the E0389 sandbox), the
`ImportedSolid` leaf + `ImportedAsset` arena, the `import_step`/`import_stl` backend
methods + `STEPControl_Reader`/`RWStl` shim, the content hash, and the
missing/malformed/format E-codes (E0445–E0447, E0457). Acceptance: import a STEP,
`measure` it, re-`emit`/export it unchanged, and prove `datum check` does **no I/O**
while `datum build` reads the file once. *This proves the input source, the leaf
node, the sandbox reuse, and the no-I/O-in-eval rule in isolation, against zero new
math.*

**Phase 2 — boolean + connect the imported solid. ✅ DONE (`ca5e75e`).** Allow the imported `Solid` as
an operand of `union`/`bore_hole`/`cut` and as a connector endpoint; add the
illegal-in-place-edit guard (E0449) and the STL-not-boolean-clean path. Acceptance:
`union(tray, connector_x)` builds; `connect(tray.socket, connector_x.mate_face)`
places it; the assembly solver runs over the mixed graph. *Proves the imported
solid is a full first-class operand without special-casing downstream.*

**Phase 3 — the insertion bevel + pocket-to-fit + verified fit (the headline). ✅ DONE (`35899a8`).**
Add the `.mate_*` tags + their canonical resolution (E0450/E0451), `pocket_to_fit`
(fit-band sizing via `fit.rs`, E0452/E0456), `insertion_bevel` (lowering to
`ChamferEdges`, E0453/E0454/E0455), and the **auto-emitted clearance/interference
obligations** so the fit is discharged against the imported B-rep. Acceptance: the
§3.5 packaging example builds, **verifies** the lead-in fit (exit 0), and
**hard-fails (exit 1)** when the clearance is set too tight — the fit is
compiler-checked, not hoped. *Depends on Phases 1–2; this is the use case.*

**Phase 4 — scale-up: the asset manifest (Approach C) + procurement metadata.
⏸ DEFERRED to M13 (BOM) — not yet started.** Promote the inline `import_geometry` into a project
`assets` manifest with hashes, provenance, and a SKU, feeding the BOM layer. Only
once Phases 1–3 prove the single-asset path; until then the inline item is the
documented, sufficient form.

**Recommended first slice: Phase 1 (`import_geometry` + measure + export).** It is
the smallest thing that moves Pillar 5 forward, touches the fewest invariants (no
new math — it reuses the `Str` token, the E0389 sandbox, and the OCCT readers that
mirror the existing writers), and establishes the `ImportedSolid` leaf + asset arena
+ no-I/O-in-eval rule that every later phase builds on.

---

## 7. Key risks

1. **The mate-feature resolution rule (the topological-naming-on-foreign-geometry
   core).** Naming a mate feature on a part we did *not* build is harder than on our
   own primitives — a STEP file's faces have no construction history. **Mitigation:**
   keep the mate-tag catalog tiny and obviously-defined (`mate_outer`/`bore`/`face`),
   resolved by the §3 canonical ε-tie-broken geometric rule, with a **hard E0450/E0451
   on zero/ambiguous** — never a silent guess. A part the rule cannot disambiguate is
   *rejected with a fixable code*, and the author falls back to a boolean-and-measure
   workflow (Phase 2) instead of a named mate.
2. **STL has no analytic features.** A facet mesh cannot expose a clean cylindrical
   mate. **Mitigation:** STEP is the primary mate-feature path; STL is import +
   measure + boolean only, and a `.mate_*` on an STL solid is E0448 — a documented
   limitation with a code, not a wrong bevel.
3. **External-input determinism.** A swapped/edited asset could silently change the
   build. **Mitigation:** the content hash (§4.2) pins the bytes into the build
   fingerprint; a changed file is a changed build (and E0457 if the hash can't be
   taken). The canonical sub-shape rule pins names across OCCT versions.
4. **OCCT reader fragility / huge files.** `STEPControl_Reader`/`RWStl` can fail or
   choke on a pathological file. **Mitigation:** every read gates on
   `IsDone()`/`TransferRoots`→E0445/E0446 (the `write_step` discipline); the read is
   at lower time so it cannot hang the *evaluator*; a future file-size / triangle cap
   is a clean E-code extension (noted, not first-slice).
5. **Relink cost / build economics.** Each shim edit forces an OCCT relink (slow).
   **Mitigation:** land both reader methods (`import_step` + `import_stl`) in **one**
   Phase-1 slice so the relink is paid once (the night-run economics note).
6. **Scope creep into a general string / coordinate grammar.** The temptation to
   make the path a value (Approach B) or to place the part with coordinates.
   **Mitigation:** the §2 recommendation — the path is *only* an `import`-family
   item string (never a value), placement is *only* via connectors. If a placement
   the connectors can't express is needed, that is a *new connector*, reviewed
   against the grammar, not a coordinate literal.

---

## 8. One-paragraph recommendation (the TL;DR)

Reference a foreign B-rep with a **dedicated `import_geometry <name> "path"` item**
that **reuses the `import` `Str` token and the E0389 project-root sandbox
verbatim** (Approach A) — the smallest grammar delta that keeps *both* the
no-general-strings and no-absolute-coordinates limits intact (the path is never a
value; placement is via a **connector**, never x/y/z). It binds an **immutable leaf
`Solid`** (`ShapeKind::ImportedSolid`, no solid inputs) that is nonetheless a full
first-class solid — measurable, boolean-able, connectable — so nothing downstream
special-cases it (same-IR). The file is **read at lower time, never in the
fuel-limited I/O-free evaluator**, and pinned by a **content hash** so *same source
+ same bytes ⇒ same geometry*; every named mate feature (`.mate_outer`/`bore`/`face`)
resolves through the **§3 canonical ε-tie-broken geometric rule in `datum-core`**,
never OCCT iteration order. The **insertion bevel** is then *composed*, not
invented: `pocket_to_fit` sizes a pocket from the foreign part's **measured** mate
Ø through the existing **`fit.rs` band**, and `insertion_bevel` lowers to the
existing **`ChamferEdges`** node with a setback derived from clearance + lead-in,
while **auto-emitting `clearance`/`interference` obligations** so the derived fit is
**measured and gated by the existing `discharge.rs` engine — compiler-checked, not
hoped** (a too-tight pocket hard-fails exit 1; a near-tangent one is INDETERMINATE
exit 3). Reject the path-as-value approach (B) — it breaks no-general-strings and
forces eval-time I/O — and defer the asset-manifest scale-up (C) to the BOM
milestone. Ship it in three phases, smallest first: **import-as-reference (measure +
export) → boolean + connect → the verified insertion bevel + pocket-to-fit**, with a
fresh contiguous block of localized E-codes **E0445–E0457** (the live geom max is
E0444; DFM starts at E0500) for every missing/malformed/ambiguous/degenerate case.
