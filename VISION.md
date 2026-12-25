# VISION.md — what datum cad is becoming

> This is the **north-star document**. It is deliberately bigger than any one
> milestone: it records *where datum cad is going* so every night's work can be
> judged by whether it moves us toward it. [What has shipped](#what-has-shipped) records
> the milestones so far; `TODOS.md` records near-term fixes; `NIGHT_LOG.md` records how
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

These extend the M0–M9 chain in [What has shipped](#what-has-shipped). Order is a suggestion, not a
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

---

## What has shipped

| Milestone | What it delivers |
|-----------|-----------------|
| **M0** | Compiler front-end: lex → parse → typeck → fuel-limited eval → IR → **static rejection** of malformed composition before any geometry |
| **M1** | OpenCASCADE backend + **STL/STEP export** — `datum build -o part.stl` |
| **M2** | Obligation discharge against real geometry (clearance, interference) with Pass/Fail/**Indeterminate** lattice |
| **M3** | ISO/DIN norm std-lib: cap screws, hex nuts, ball bearings — purchased parts with mounting interfaces; `datum bom` emits a deterministic, counted bill of materials of them |
| **M4** | Assembly: connector-derived positioning, no-loose-parts DOF check, collision, assembly instructions |
| **M4-checks** | Human assemblability: fastener tool-accessibility + collision-free insertion-order |
| **M5** | Optimizers: constraint-driven parameter + material selection, using obligation-discharge as the feasibility oracle |
| **M6** | Language v2: `fn main()` entry point, Go-style modules, `pub` visibility, per-part `process` |
| **M7** | Composite **`Part`** via `assembly(...)` — sub-parts joined by connectors, positions derived (no `union` for parts) |
| **M8** | **Real involute gears** — `spur_gear` / `helical_gear` extrude the involute tooth profile (teeth, not disks) |
| **D** | **Hardening: no silent CI green-lights.** Exit code **`3`** for indeterminate (unmeasured) results; project-relative `import` **sandbox** (**`E0389`**, path traversal rejected); `emit` controls what `build -o` exports |
| **M9** | **Language depth (front-end only, no IR change):** control flow (`if`/`else`, bounded `for` over a range or list), collections (`[T]` lists, literals, indexing, `len`, iteration), multi-value returns (`(T, U)` tuples, `let (a, b) = …` destructuring), and the `..` spread into variadic builtins — the std-lib (bolt circles, gear chains) is now writable in datum itself |
| **M10** | **Deep-modeling primitives:** `box` (axis-aligned block), `revolve` (rectangular section → shaft/disc/cone, no sketch grammar), `fillet` (round all edges of a solid), `chamfer` (bevel all edges of a solid), and `linear_pattern` / `circular_pattern` (compound of spaced / bolt-circle copies) — each a single IR node lowering to the same `GeometryBackend`, with localized positivity guards (`E0422`–`E0433`) for every degenerate input |
| **M10.5** | **Buildability (DFM) v1:** the compiler measures a manufacturability obligation off the IR and **rejects** a part its declared process cannot make — minimum-wall of a bored cylinder vs. the process `min_wall` (**`E0500`**), a hard `check`-phase error, false-positive-free by construction |
| **M11** | **Deep-modeling vocabulary (Pillar 2):** opaque 2D `Profile` + `Path` types (from dimensioned-scalar builtins only — no sketcher, no coordinates) feeding `extrude` / `sweep` / `loft`; a deterministic `.face_*`/`.edge_*` sub-shape reference scheme (`EdgeSet`/`FaceSet`, tag-resolved by a canonical ε-tie-broken geometric rule in `datum-core`, OCCT-version-stable) feeding `shell` and **selective** `fillet_edges` / `chamfer_edges` + `edge_between` — a contiguous `E0434`–`E0444` guard band; boolean tag propagation deferred |
| **M12** | **Pillar 5 — import + design around bought parts:** `import_geometry <name> "path"` references an external **STEP/STL** B-rep as an **immutable, measurable, boolean-able, connectable** `Solid` (reusing the `import` `Str` token + the **E0389** sandbox; read at **lower** time, never in the I/O-free evaluator; bytes pinned by a deterministic FNV-1a content hash). `pocket_to_fit` sizes a pocket to the part's **measured** `.mate_*` Ø through the `fit.rs` band and `insertion_bevel` ramps the mouth (lowering to the existing `chamfer_edges`), both **auto-emitting `clearance`/`interference` obligations** so the lead-in fit is **discharge-verified, not hoped** (a too-tight pocket hard-fails exit 1) — a contiguous `E0445`–`E0457` guard band; the asset manifest (Approach C) deferred to M13 |
| **M12.5** | **Insertion channels (Pillar 5):** `insertion_channel(base, insert, entry_face, depth, clearance)` carves an **exact swept-silhouette** clearance channel — an OCCT **HLR** projection of the insert along the entry-face normal → outer outline → 2D clearance offset → prism (`swept_outline`) — so a complex **non-round** STEP insert slides past a body's path-blocking material (a **cylinder** carves a true round channel, not a bounding-box square). Off the `+Z`-only assumption via a general `rotate` + `align_z_to`; siblings `insertion_channel_fit` (ISO clearance class) / `insertion_channel_through`; **verified by `datum assembly`** (`channel::check_channels` sweeps the seated insert against the carved body — it clears, or hard-fails) — a contiguous `E0459`–`E0463` guard band |
| **M12.6** | **Rigid-body transforms:** `move(solid, dx, dy, dz)` (translate) and `rotate(solid, ax, ay, az, angle)` (rotate about a general direction through the origin) re-frame a foreign `import_geometry` B-rep into a canonical pose before a boolean/`emit` — volume- and shape-preserving single IR nodes (`Translate`/`Rotate`) lowering to the OCCT `gp_Trsf`, with a zero-axis guard (**`E0464`**). Transforms a `Solid`'s geometry, never a `Part`'s connector-derived placement |
| **M11.1** | **Pillar 1, Phase 1 — deterministic 2D drawings:** `datum draw FILE -o out.svg` compiles a part (the `build` path), selects the emitted deliverable, and HLR-projects it into the **four** standard views (front / top / right / iso) from the OCCT B-rep — generalizing the M12.5 `swept_outline` HLR machinery via the new `project_hlr` backend op — then writes a **deterministic** SVG (projected visible edges in a 2×2 A4 layout + a title block: part name, measured overall W×D×H mm, scale, `datum cad v<VERSION>`). Determinism: coords quantized to 1e-4 mm, segments canonical-sorted, no `HashMap` — two runs byte-identical per platform. An all-views-empty projection is the hard **`E0470`** (never a blank sheet); the no-OCCT stub is **`E0414`** |
| **M11.2** | **Pillar 1, Phase 2a — PDF + PNG (image) export:** `datum draw FILE -o out.{svg\|pdf\|png}` now writes three formats, picked by extension — the same projected drawing rendered through **one shared `SheetLayout`** (so they can never disagree). **`.pdf`** is a deterministic, dependency-free **vector PDF 1.4** (A4 landscape, base-14 Helvetica) — the literal Pillar-1 "vector PDF drawing", validated with `qpdf --check`. **`.png`** is a deterministic, dependency-free **8-bit grayscale raster** (1188×840 @ 4 px/mm, hand-rolled CRC-32 / Adler-32 / stored-DEFLATE + an embedded 5×7 bitmap font) — the Pillar-7 AI-readback format (vision models consume raster). Both hand-rolled (no new crates), both byte-identical per platform. Remaining Phase-2: fit/GD&T callouts, hidden lines, `drawing{}` grammar, per-feature dimensions, section/detail views |
| **M11.3** | **Pillar 1, Phase 2 — hidden lines + an OCCT shaded `--color` render:** occluded features (e.g. a through-bore in an edge-on view) now render as **dashed hidden lines** — `project_hlr` also returns the `HCompound`/`OutLineHCompound` edges, tagged via `EdgeKind {Visible,Hidden}`, dashed deterministically in all three formats (plus a one-char fix for upside-down PNG text). Opt-in **`datum draw … --color`** is now a real **OpenCascade shaded render** (offscreen `V3d_View::ToPixMap`): correct shading, **hidden-surface removal**, and **real holes** (a bore is an actual hole, not a black edge over a fill), each SOLID in its own per-part color; all three formats embed the RGB raster (PNG blit, SVG `<image data:…>`, PDF image XObject). It replaced the old per-face painter's fill (which was noise and could not cut holes); `bounding_extent` now boxes exact geometry so the title-block dims are clean (Ø20 → 20, not 20.0761). The shaded render is a **GPU render** — deterministic per-machine, *not* cross-platform byte-stable; the default line drawing keeps the full guarantee. Remaining Phase-2: fit/GD&T callouts, `drawing{}` grammar, per-feature dimensions, section/detail views |
| **M11.4** | **Robotic assembly — `datum robot-plan FILE -o DIR`:** solve the connector graph, then write a plan FOLDER — **`plan.json`**, a **deterministic** per-part manifest (declared feeder `pick_pose`, solved `seat`, a **measured grasp** — grip point / jaw-close axis / jaw width, computed on the part's OWN-frame AABB — and the pick→seat **motion path**: Approach → Insert, plus a **`Twist`** for a bayonet-locked part), plus **one shaded four-view sheet per part** rendered **in its own feeder frame** with the **grip point + jaw-close direction** drawn on (a red crosshair + inward jaw arrows, projected consistently into all four views). The symbolic planner (`datum_core::robot_plan`) is pure/kernel-free and finiteness-gated (`E060x`); the CLI lowers each member SEPARATELY for its own-frame image. `plan.json` is byte-deterministic; the sheets are per-machine GPU renders. Needs the `occt` feature to measure grasps — without it every grasp is INDETERMINATE and the command exits **3** |
| **Compression springs** | Model a purchased round-wire coil between located seats. Check preload, stress, bearings, guides, clearance and installation, certify force over declared travel, and include each operating coil in assembled STEP and the BOM. [Language reference](LANGUAGE.md#96-springs) · [Fixed cap](examples/compression_spring.datum) · [Rail travel](examples/compression_spring_travel.datum) |
| **More springs and flexible printed parts** | Pull springs on measured pins, torsion springs on pivots, disc and wave springs, geometry-only O-ring face glands, printed leaf springs fused into their host, separate printed coils and one-piece living hinges (`living_hinge` / `flexure_joint`). Check force or torque, capture, fit, root attachment, repeated strain, clearance and mounting; settle passive mechanisms under `load` and `spring_stop`. The working shapes appear in assembled STEP and Fusion export, bought springs and separate prints in the BOM. [Language reference](LANGUAGE.md#96-springs) · [Extension](examples/extension_spring.datum) · [Torsion](examples/torsion_spring.datum) · [Disc](examples/disc_spring.datum) · [Wave](examples/wave_spring.datum) · [O-ring](examples/spring_o_ring.datum) · [Printed leaf](examples/printed_leaf_spring.datum) · [Stemmed leaf](examples/printed_leaf_stem.datum) · [Printed coil](examples/printed_coil_spring.datum) · [Living hinge](examples/printed_living_hinge.datum) · [Settled plunger](examples/spring_plunger.datum) |
| **Carriages along a path** | Place parts in a path's own frame (`on_path`, `path_point`, `sub_path`, `path_stations`, `trace_path`), write a track as lines, level turns and climbs with clothoid transitions (`segment_path`), and cut an ISO 53 rack along it (`rack_along`). A carriage joined by `rail_along` travels the path, and a `rack_drive` pinion rolls on the rack: `datum assembly` sweeps the travel, proves the end stops and the capture in the guide, checks the mesh phase and threads the carriage in. [Language reference](LANGUAGE.md#81-geometry-builders) · [Authoring guide](docs/AUTHORING.md) · [Track](examples/path_rail_track.datum) · [Drive](examples/path_rail_drive.datum) |
| **Text on parts** | `text_profile` sets a text in datum's technical lettering or in a font file of the project (`import_font`) as a profile with exact curves: extrude it, then cut it in or fuse it on. `label` writes numbers and lengths of the design into the text, `text_width` tells how wide it gets. datum warns about letters that come out mirrored (at `datum check`) and about centres that fall out (when the part is built). [Language reference](LANGUAGE.md#85-text-on-parts) · [Example](examples/text_label.datum) |
