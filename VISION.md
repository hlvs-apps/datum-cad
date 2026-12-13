# VISION.md — what datum cad is becoming

> This is the **north-star document**. It is deliberately bigger than any one
> milestone: it records *where datum cad is going* so every night's work can be
> judged by whether it moves us toward it. `README.md` records what already
> ships (M0→M9); `TODOS.md` records near-term fixes; `NIGHT_LOG.md` records how
> we got here. **This file records the destination.**

## The one-sentence destination

**A human (or an AI) describes a part or a machine in plain text — or hands over a
photo of a napkin sketch — and datum produces not just the 3D geometry but
everything needed to *make it for real*: toleranced drawings, a bill of
purchasable standard parts, machine-ready manufacturing instructions, and a
robot-executable assembly plan — with no human in the loop except the person who
loads stock into the machines.**

Everything below is the road to that sentence.

## Why this is possible *here* and not in a normal CAD package

datum is not a GUI with a script console bolted on. It is a **compiler**, and the
compiler's three invariants (see `CLAUDE.md` / `AGENTS.md`) are exactly the
properties an autonomous, AI-driven manufacturing pipeline needs:

- **Determinism** — same source ⇒ same geometry, same drawing, same toolpath,
  same BOM. A factory cannot run on "it usually comes out the same." This is what
  lets a build be reproduced, audited, and trusted by a machine.
- **Total, fuel-limited evaluation** — untrusted input (including AI-generated
  source) can never hang or run away; a runaway is the compile error `E0300`. This
  is the sandbox property that makes it safe to let an AI write the source.
- **No silent failures** — every rejection is a localized `E####` with a span.
  The compiler is *the judge*. An AI can generate → `datum check` → read the
  E-code → repair, with no human adjudicating. That loop is the whole game.

Because design intent lives as **text checked by a compiler**, every downstream
artifact (drawing, manufacturing plan, assembly plan) can be *derived and
verified* rather than drawn by hand and hoped to be correct.

---

## The seven pillars

Each pillar lists the **vision**, **where we are today**, and the **gap to
close**. They are roughly ordered from "nearest" to "furthest," but Pillar 6
(Buildability) is the prime directive — everything else exists to feed it.

### Pillar 1 — Technical drawings / PDF export (toleranced, plain, complete)

**Vision.** From the same source, export a proper engineering drawing as a PDF: a
**plan** with orthographic and section/detail views, fully dimensioned, with
**tolerances and GD&T** (datums, feature control frames, surface finish,
fits), a title block, a revision table, and a parts/BOM table. All of it is
specified in **text** — no mouse-placed dimensions. The drawing is a *derived
view of the model plus its declared tolerances*, so it can never silently
disagree with the geometry.

**Today.** STL/STEP export from OCCT exists, and **the drafting layer has shipped
through Phase 2a**: `datum draw -o out.{svg|pdf|png}` HLR-projects the emitted part
into the four standard orthographic/pictorial views (front/top/right/iso) and
writes a **deterministic** sheet with a measured title block, via the new
`project_hlr` backend op (generalizing the M12.5 `swept_outline` HLR machinery).
The output format is picked by the extension, all three rendered from one shared
`SheetLayout`: SVG (Phase 1), a deterministic **vector PDF 1.4** (Phase 2a — the
literal Pillar-1 deliverable, `qpdf --check`-validated; the PDF box is now
*partially* ticked), and a deterministic **grayscale PNG raster** (Phase 2a — the
raster an AI's vision front-end can read back). The language already carries the
seeds of tolerance semantics: ISO fit classes (`H7/g6`, `fit.rs`), dimensioned
quantities, `obligation(...)` predicates measured against real geometry, and
norm-part interfaces. The sheet now also draws **hidden (dashed) lines** (an
occluded bore shows dashed in its edge-on views, via the `HCompound` channel of
`project_hlr`) and an opt-in **`--color`** mode that is a real **OpenCascade shaded
render** (offscreen `V3d_View::ToPixMap`): correct shading, hidden-surface removal,
and **real holes** (a bore is an actual hole, not a black edge over a fill), each
solid in its own per-part color — embedded as a raster in all three formats. (It is
a GPU render, deterministic per-machine but not cross-platform byte-stable; the
default line drawing keeps the full byte-identity guarantee.) What ships is still
**orthographic views + a title block**
— there are **no dimension/GD&T callouts, no tolerances on the drawing, no
view-declaration grammar, and no section/detail views yet** — those are the rest
of Phase 2; a full toleranced/GD&T drawing is still ahead.

**Gap.** A drafting layer: deterministic orthographic projection from the OCCT
B-rep (HLR — hidden-line removal is in OCCT), a text-driven view/dimension/GD&T
declaration grammar, and a vector PDF writer. Tolerances should flow from the
*same* fit/obligation system the compiler already checks, so a callout on the
drawing is the literal thing the compiler verified.

### Pillar 2 — Deep 3D modeling (Rhino / Fusion / SolidWorks parity, as text)

**Vision.** Any complex geometry an engineer can build in Fusion or SolidWorks
should be expressible in datum **as text**: sketches and constraints,
extrude/revolve/sweep/loft, fillets and chamfers, shells, draft, ribs, patterns
(linear/circular/mirror), boolean ops, lofts and NURBS surfaces, threads,
helices, variable-radius blends, and parametric feature trees. Complex shapes
should be *easy*, not a fight against a tiny grammar.

**Today.** The geometry surface is intentionally small (primitives, `union`,
`bore_hole`, real involute spur/helical gears) and the language is deliberately
tiny (no maps, no `while`, no if-expression). This was the right call for M0–M9
(prove the compiler discipline first) but is the main thing standing between
datum and "represent any part."

**Gap.** Grow the **geometry builder set** (sweep, loft, fillet/chamfer, shell,
pattern, revolve, surfaces) behind the existing `GeometryBackend` trait, and
grow the **language** enough to express feature trees comfortably — *without*
breaking the three invariants or the same-IR rule (new surface forms must lower
to the same IR the backend already consumes). This is the largest single pillar.

### Pillar 3 — A huge norm-based standard library (insert, buy, manufacture)

**Vision.** A vast catalog of standardized parts keyed to **norms** (ISO, DIN,
EN, ANSI, …): fasteners, nuts, washers, bearings, seals, retaining rings,
extruded profiles (e.g. aluminium T-slot, structural sections), gears, springs,
bushings, connectors, electronics/enclosure hardware. Each part is **insertable
in one line**, carries its **mounting interfaces** (so it positions itself via
connectors), and carries **procurement metadata** — norm designation, supplier,
order number, and cost — so a design's BOM is purchasable and/or manufacturable
straight out of the compiler.

**Today.** `standard.rs` / `norms.rs` seed ISO/DIN parts (cap screws, hex nuts,
ball bearings) with real mounting interfaces, plus a material library
(`material.rs`) and fit arithmetic (`fit.rs`). The mechanism is proven; the
catalog is small.

**Gap.** Breadth (orders of magnitude more norm parts, ideally generated from
norm tables rather than hand-written), and a **procurement/BOM layer**: every
standard part resolves to a real, orderable SKU with cost, and `datum` can emit a
bill of materials.

### Pillar 4 — Interactive 3D viewer (inspect, hide, fast recompile, edit)

**Vision.** Engineers must *see* what they're building. A 3D viewer that: renders
the model, lets you **hide / isolate / section** elements, measure, and walk the
assembly tree — and **recompiles fast** so editing the text updates the view
near-instantly. The text and the geometry stay in lockstep; clicking a face can
point you back to the source span that produced it.

**Today.** The viewer exists: a Rust app compiled to wasm, contained in the
`datum` binary and opened in the browser by an agent (`datum mcp`) or by `datum
configure`. It shows the assembly as a tree, hides and isolates parts, cuts the
model with a plane and measures exactly, with the kernel. A click selects a
part, a construction step (one bore of a plate) or a face and names the source
line that made it, with the calls and loop passes that led there. The parameter
panel rebuilds a part while you change its arguments. A rebuild reuses cached
geometry that did not change; the source is evaluated again as a whole.

**Gap.** The viewer does not edit text and does not watch files: a build starts
when the agent or the user asks for one. Evaluation is **not incremental**, and
a big assembly still takes seconds to minutes. Some faces know only the
operation they came through, not the exact step. It shows geometry only: no
motion, no FEM results, no verdicts of the assembly checks.

### Pillar 5 — Import foreign geometry & derive features against it

**Vision.** Accept externally-supplied geometry (STEP/IGES/STL) as
**already-manufactured, fixed** input — a bought part, a customer's component, a
thing we are designing *around*. Then **derive new features against it**: most
importantly, generate an **insertion bevel / lead-in chamfer** with a
**configurable tolerance, clearance, and lead-in distance** so we can design
*packaging*, fixtures, trays, and mating parts that accept the foreign part with
a known fit.

**Today.** Export only; no import path. But the fit-class and clearance/
interference machinery needed to *reason about* a foreign part's fit already
exists.

**Gap.** A STEP/STL **import** path that brings a foreign B-rep into the IR as an
immutable reference solid, plus **feature-against-reference** builders (offset
shell, lead-in bevel, pocket-to-fit) parameterized by the existing tolerance/fit
system. Obligations (`clearance`, `interference`) then verify the derived fit
against the imported geometry.

### Pillar 6 — Buildability (the prime directive)

**Vision — in the user's words, refined.** In the far future, datum produces
*everything* with **no human interference except loading the machines** — exactly
what a machinist does today, but the machinist is the design itself. Concretely:

- **Subtractive — CNC milling & turning.** From the model + its tolerances,
  derive stock, fixturing/work-holding, tool selection, and toolpaths; output
  machine-ready instructions. The drawing's tolerances are the acceptance spec.
- **Additive — FDM (then beyond).** Orientation, supports, and slicing derived
  from the model; `process fdm` already exists as an annotation — grow it into a
  real, parameterized additive plan.
- **Casting.** Start with **sand casting using a plastic core for one-way
  (single-use) molds**; design the mold and core, gating, risers, draft angles,
  and shrinkage allowance from the part. Later, once the workflow is proven,
  **permanent-mold casting.**
- **Process selection & DFM.** Each part already carries a `process` (`fdm`,
  `cnc_mill`, …). Grow this into real **design-for-manufacture checks** per
  process (minimum wall, draft for casting, tool reach for milling, overhang for
  FDM) that *reject* an unmanufacturable part the same way the compiler rejects a
  malformed one.
- **Robotic assembly.** Robots assemble the individual parts — **clicking,
  screwing, welding, riveting**, etc. The assembly solver already computes
  no-loose-parts (DOF), collision-free **insertion order**, and fastener
  **tool-accessibility** — exactly the substrate a robot plan needs. Grow it into
  robot-executable steps (approach poses, grips, fastening operations, force/torque).

**Today.** This is where datum is unusually far ahead of "a CAD scripting tool":
the assembly layer already reasons about *human/robot assemblability* (DOF,
collision, insertion order, tool access), and `process` annotations exist. What's
missing is the leap from *checks* to *machine-emitted instructions*.

**Gap.** Turn the existing manufacturability *analysis* into manufacturing
*output*: per-process plan generators (toolpath, slice, mold+core, assembly
sequence) that are as deterministic and verifiable as the geometry. The bar:
**a plan a machine can execute without a human deciding anything.**

### Pillar 7 — AI-native authoring (the closing loop)

**Vision — the most important thing.** The end state: feed in a **photo of a
drawing** of a part idea, *or* a **textual description**, and an **AI system
generates the 3D part with no human interference.** For that the AI needs **tools
to see what it has built** — to render the model to an image, measure it, and
check it against the request — so it can self-correct in a closed loop.

**Today.** The single most important enabler already exists: **the compiler is a
machine-readable judge.** `datum check` → `[E####]` → `docs/ERRORS.md` → repair
is a loop an AI runs *today* with no human. The determinism + total-evaluator +
no-silent-failure invariants are precisely what make AI authorship safe. An
agent can also look at what it built: the tools of `datum mcp` (and `datum
lookup`, `inspect`, `draw --color-by`) measure, cut, find the source line at a
point and draw pictures whose legend names every colour. And a human can point:
what they click in the viewer reaches the agent as a source line with their
words.

**Gap.** (a) A **comparison against the request**: the agent can see and measure,
but nothing tells it whether the part is what was asked for; (b) a **vision
front-end** that turns a drawing photo into candidate datum
source; (c) the self-correction harness that closes generate → build → render →
critique → repair. Pillars 1–6 give the AI the vocabulary; Pillar 7 gives it
eyes and a loop.

---

## How the pillars stack

```
              ┌─────────────────────────────────────────────┐
   Pillar 7   │   AI authoring loop (text/photo → part)      │  ← the goal
              │   needs eyes (P4 render) + vocabulary (P1–6)  │
              └─────────────────────────────────────────────┘
                                  ▲
   Pillar 6   ║  BUILDABILITY: CNC · FDM · casting · robot assembly  ║  ← prime directive
                                  ▲
   P1  P2  P3  P4  P5   drawings · deep modeling · norm library · viewer · import+fit
                                  ▲
              ┌─────────────────────────────────────────────┐
   Foundation │  the compiler: determinism · total eval ·     │  ← already shipped (M0–M9)
              │  no silent failure · compiler-as-judge        │
              └─────────────────────────────────────────────┘
```

Read top-down it's the dream; read bottom-up it's the build order. The compiler
foundation is done. Every pillar above is a way of turning *checked design
intent* into *something a machine can make* — and Pillar 7 is what happens when
the author is also a machine.

---

## Phased roadmap (indicative — M10+)

These extend the M0–M9 chain in `README.md`. Order is a suggestion, not a
contract; each phase must hold all three invariants and the same-IR rule.

| Phase | Theme | Headline deliverable |
|------|-------|----------------------|
| **M10** | **Deep modeling I** (Pillar 2) | sweep / revolve / loft / fillet / chamfer / shell / pattern behind `GeometryBackend`; language depth to express feature trees |
| **M10.5** | **Deep modeling vocabulary** (Pillar 2) | edge/face references + profile/path for selective fillet/chamfer, sweep, loft, shell — design: [`docs/design/pillar2-modeling-vocabulary.md`](docs/design/pillar2-modeling-vocabulary.md) |
| **M11** | **Drawings & PDF** (Pillar 1) — *Phase 1 + 2 (partial) shipped* | **Shipped:** `datum draw -o out.{svg\|pdf\|png}` — deterministic orthographic views (front/top/right/iso, HLR-projected) + a measured title block, via the new `project_hlr` backend op, in **three formats from one shared `SheetLayout`**: SVG (Phase 1) plus a **deterministic vector PDF 1.4** (`qpdf`-validated, the Pillar-1 PDF box now *partially* ticked) and a **deterministic grayscale PNG raster** (the AI-readback format), both hand-rolled + dependency-free. **Phase 2:** occluded features now draw as **dashed hidden lines** (the `HCompound` channel of `project_hlr`), and opt-in **`--color`** fills surfaces with distinct colors (a `project_faces` op + painter's-algorithm fills under the wireframe) for differentiability. **Still ahead:** tolerances/**GD&T** callouts fed by the fit/obligation system, the text-driven `drawing { view … }` declaration grammar, per-feature dimension lines, and section/detail views (a full toleranced/GD&T drawing) |
| **M12** | **Import + fit-to-foreign** (Pillar 5) | STEP/STL **import** as immutable reference solid; **insertion-bevel / lead-in** builder parameterized by tolerance + clearance + distance (packaging) — design: [`docs/design/pillar5-import-and-insertion-bevel.md`](docs/design/pillar5-import-and-insertion-bevel.md) |
| **M12.5** | **Insertion channels** (Pillar 5) | exact swept-silhouette clearance channel (`swept_outline`, OCCT HLR projection) so a complex **non-round** STEP insert slides past a body's path-blocking material along a box-face axis (off the `+Z`-only assumption via a general `rotate`); `insertion_channel` / `_fit` / `_through`, verified by `datum assembly` |
| **M13** | **Norm library + BOM** (Pillar 3) | large norm-part catalog (generated from tables) with procurement metadata; `datum bom` emits a purchasable bill of materials |
| **M14** | **Viewer + incremental recompile** (Pillar 4) — *viewer shipped* | **Shipped:** the browser viewer (`datum mcp`, `datum configure`): hide / isolate / section / measure, a click names the source line that made the face, messages to an agent, a parameter panel. **Still ahead:** incremental evaluation; today only unchanged geometry is reused |
| **M15** | **Manufacturing output I** (Pillar 6) | per-process plans: FDM slice/orientation, then CNC mill/turn toolpaths; DFM checks that *reject* unmanufacturable parts |
| **M16** | **Casting + robotic assembly** (Pillar 6) | sand-cast mold+core (one-way, plastic core) generation with draft/shrink/gating; assembly solver → robot-executable sequence (approach, grip, screw/click/weld/rivet) |
| **M17** | **AI loop** (Pillar 7) — *tools shipped* | **Shipped:** render-to-image, measure, section and lookup tools for an AI (`datum mcp`). **Still ahead:** drawing-photo → candidate source; closed generate→build→render→critique→repair harness |

---

## The bar every pillar must clear

A feature is not "done" because it produces geometry. It is done when its output
is **deterministic, compiler-verified, and machine-trustworthy** — because the
whole point is to remove the human from the loop without removing the guarantees.
A drawing must match the model it came from. A toolpath must make the part the
drawing specifies. A BOM must be orderable. An AI-authored part must be checkable
by the same compiler that a human's would be. *No silent failures* is not just a
code invariant here — it is the product promise.
