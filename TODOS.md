# TODOS

## Security / Correctness

- **[P3] `base_box_extents` is not transform-aware; `pocket_to_fit` silently falls back to `(0,0,1000,1000)`**  
  **Priority:** P3  
  `base_box_extents` (geom.rs) walks an in-place-editor chain to the underlying `box` but is
  blind to `Translate`/`Rotate`, and its `pocket_to_fit` / `lower_insertion_channel` callers
  fall back to a conservative `(cx, cy, top_z, depth) = (0, 0, 1000, 1000)` (geom.rs `pocket_geometry`)
  for a non-box / transformed base — a SILENT wrong-placement pocket, the same class of bug the
  transform-aware readers (`datum_core::history`) just closed for `shape_height` /
  `strip_rigid_transforms`. Deferred from that change because it needs distinct
  position-vs-extent placement semantics and a pocket-fixture audit.  
  _Fix: peel `Translate` in `base_box_extents` (and reject a non-Z `Rotate`), and convert the
  silent `(0,0,1000,1000)` fallback to a localized **`E0466`** ("pocket base is not a box-derived
  solid / has been re-framed"), mirroring `E0465`. Audit the pocket fixtures first._  
  _Source: deferred from the transform-aware-readers change (`E0465` follow-up)._

- **[P3] Imported parts have no IR-readable axial height (`shape_height` → `None` → 0.0 in the stack)**  
  **Priority:** P3  
  `datum_core::history::shape_height` returns `None` for an `ImportedSolid` (a B-rep carries no
  symbolic height), so the assembly / insertion / accessibility stack readers treat a bought
  part as 0 mm tall (`unwrap_or(0.0)`) — a pre-existing limitation, not a regression. A backend
  `bounding_extent` measurement already exists (commit bc086fd) and could supply the real Z-extent.  
  _Fix: thread a backend `bounding_extent` measurement into the stack height readers for imported
  parts (architectural — the pure IR readers currently take no backend; needs a measured-height
  path alongside the symbolic one)._  
  _Source: deferred from the transform-aware-readers change._

- **[P3] The assembly / insertion / accessibility stack should use the exact `z_max` + an INDETERMINATE path for an unknowable member height**  
  **Priority:** P3  
  The stack-offset solvers read `datum_core::history::shape_height` (intrinsic height, position-
  independent) and then `unwrap_or(0.0)` a `None` — a latent **false-safe**: a `union`/transformed
  member with connectors would silently contribute 0 mm to the solved stack rather than failing
  loudly. Not reachable by any current example (no example stacks a union/transformed member on a
  connector), but it should be hardened. The new `shape_z_interval` gives the exact on-axis `z_max`
  the stack top actually needs (the intrinsic height under-counts a `+Z`-offset member, since
  `shape_height` deliberately drops a non-identity move).  
  _Fix: switch the stack tops to `shape_z_interval`'s `z_max` where position matters, and route a
  `None`/unknowable member height to the **INDETERMINATE** path (exit 3) instead of `unwrap_or(0.0)`._  
  _Sources: accessibility.rs `member_top_z` (~581), insertion.rs `retraction_offset` (~724),
  assembly.rs `member_height` (~522). Deferred from the `E0465` consolidated fix._

## Architecture

- **[P3] Language-level `color:` attribute on parts (viewer, STEP, 3MF, Fusion)**  
  **Priority:** P3  
  **What:** Let the author write `color: <name|rgb>` on a part and carry it through IR, the web
  viewer, STEP/3MF colors and `datum fusion-push`.  
  **Why:** The viewer's automatic ID palette + legend gives agents distinct colors, but those
  colors don't survive export; a chosen color would match across viewer, STEP and Fusion.  
  **Pros:** stable, author-chosen colors everywhere. **Cons:** language surface (parser, typeck,
  IR, three exporters) for a cosmetic gain.  
  **Context:** Deferred by the owner in the web-viewer CEO review 2026-12-12 (decision D3). The
  lookup command and automatic color-by-part/feature render with a legend JSON shipped instead.
  Start at LANGUAGE.md §7.5 (part names) and `assembly_export` product colors.  
  **Effort:** human M / CC+gstack S. **Depends on:** the web viewer (color-by modes).

- **[P3] `PocketToFit` / `InsertionBevel` should lower to existing IR, not their own `ShapeKind` variants**  
  **Priority:** P3  
  The Pillar-5 design (`docs/design/pillar5-import-and-insertion-bevel.md` §4.3) specified
  `insertion_bevel` lowering to the existing `ShapeKind::ChamferEdges` node and `pocket_to_fit`
  to existing `BoreHole`/`cut` — "no parallel pipeline; the only genuinely new IR is the
  immutable-leaf `ImportedSolid`." The implementation instead added dedicated `PocketToFit` /
  `InsertionBevel` `ShapeKind` variants (`ir.rs`), which widens every downstream matcher. Not a
  correctness bug (all consumers handle them and tests pass), but a same-IR cleanliness gap.  
  _Fix: collapse the two builders into lowering onto the existing `ChamferEdges` / `BoreHole`
  nodes (computing the setback / pocket size during lowering), removing the two variants._  
  _Source: codex adversarial review at ship time. (`ImportedSolid` is a legitimate new leaf;
  the pattern variants are defensible like `Union`/`Gear` — this item is only the two
  bevel/pocket variants.)_

- **[P4] `prism_solid` shim op is now unused by the channel (kept as a general primitive)**  
  **Priority:** P4  
  `lower_insertion_channel` now builds its cutter with the EXACT swept-silhouette op
  `swept_outline` (HLR projection → outer wire → 2D clearance offset → prism), so a
  cylinder insert carves a ROUND channel and a spool its exact square — ONE projection +
  ONE prism, no boolean loop. `prism_solid` (the general solid-sweep primitive, `union`
  of start/end caps + boundary-face prisms) is no longer called by the channel but is kept
  as a tested general op. No action needed unless a future feature needs the full swept
  VOLUME (not just the silhouette).  
  _Source: M2 insertion-channel exact-silhouette build (autoplan night feature)._

- **[P3] `insertion_channel` v1 limits: box-axis-aligned entry faces + origin-seated insert**  
  **Priority:** P3  
  v1 derives the insertion axis only from an axis-aligned face of a **box** base (6
  orthogonal axes; angled/non-box faces → E0461), and seats the insert by its authored
  origin (+Z axis through origin), not a measured centroid — so an insert not authored
  corner/axis-at-origin is not face-centred. Correct for the committed fixtures; general
  inserts need a centroid/bbox-min backend op and a face-normal measurement for arbitrary
  faces.  
  _Fix: add a `face_normal`/`centroid` backend op; derive the axis from the measured
  entry-face normal and centre the insert on its cross-axis centroid._  
  _Source: M2 insertion-channel build._

## Infrastructure

- **[P2] Release pipeline missing for datum-cli binary**  
  **Priority:** P2  
  `crates/datum-cli` produces a CLI binary but there is no GitHub Actions release
  workflow to build and publish it. Users cannot download a prebuilt binary.  
  _Noticed on: hlvs-apps/cad-dsl-compiler. Detected by /ship._


## Hardening

- **[P3] Span arithmetic uses unchecked usize addition (`shift_span`)**  
  **Priority:** P3  
  `shift_span` in module.rs adds `s.start + base` / `s.end + base` without overflow
  check. Silent wrap on 32-bit targets (WASM) for large module trees.  
  _Fix: use `checked_add` and surface an error._

- **[P3] Each module file is parsed up to 4 times**  
  **Priority:** P3  
  `collect_imports`, `collect_exports`, `collect_aliases`, and `finish` each parse
  every module file independently. Cache the parse result per file.

- **[P3] OCCT shape arena grows unbounded — DoS via fuel limit**  
  **Priority:** P3  
  The fuel limit is 1 M steps; each can allocate an OCCT shape. 1 M shapes ≈ hundreds
  of MB. Add a shape-count cap to prevent runaway memory use on adversarial input.

- **[P3] `bore_hole` bore diameter + `cylinder` dimensions are not positivity-guarded on the backend-independent path**  
  **Priority:** P3  
  `lower_bore_hole` only `finite_param`-checks the bore diameter, and the plain `Cylinder`
  lowering has no positivity guard, so a non-positive `bore` / cylinder height is accepted on
  the `StubBackend` (`datum check`) path — `datum build` still rejects it (the OCCT shim guards
  positivity), so no wrong geometry is ever EXPORTED, but `check` should be the judge and reject
  what `build` will. Mirror the box (`E0422`) / fillet (`E0429`) positivity guards: reject a
  non-positive bore diameter and a non-positive cylinder dimension at lowering with a localized
  E-code so `check` and `build` agree.  
  _Source: codex adversarial review of the transform-aware-readers (`E0465`) change. Pre-existing;
  out of scope for that change (parameter positivity, not transform-awareness)._

## Drawings (Pillar 1, Phase 2)

These extend the M11 `datum draw` slice (deterministic 4 HLR views + title block). **Phase 2a
shipped:** `datum draw -o out.{svg|pdf|png}` — PDF + PNG (image) export alongside SVG (one shared
`SheetLayout`, all three byte-deterministic). **Phase 2 (cont.) shipped:** **hidden (dashed) lines**
and an opt-in **OCCT shaded `--color` render** (real holes / shading / HSR). **Remaining Phase-2:** fit/GD&T callouts, the
`drawing { view … }` grammar, per-feature dimension lines, and section/detail views. Each is derived
from the drawings spec §7 (`.context/m11-drawings-spec.md`).

- **[P2] Fit / GD&T tolerance callouts on the drawing, derived from `fit::classify_pair`**  
  **Priority:** P2  
  The differentiator: a drawing callout should be the **literal** thing the compiler verified, not a
  hand-typed number. Phase 1 draws geometry only. Annotate toleranced features (a `pocket_to_fit`
  pocket, a connected `H7/g6` bore/shaft, a press fit) with their fit band / GD&T frame computed by
  the **same** `fit::classify_pair` the `check` phase already runs — so the drawing can never silently
  disagree with the model. This is the highest-value Phase-2 item (it is what makes a datum drawing a
  *toleranced* drawing).  
  _Fix: walk the emitted deliverable's connectors / fit-carrying interfaces; for each, render the fit
  band (`fit::classify_pair`) and a feature-control-frame callout near the projected feature in
  `draw.rs`; deterministic placement (no iteration-order dependence)._  
  _Effort: human ~1 wk → CC a focused session (the fit math + projection seam already exist; the work
  is feature↔projected-edge association + deterministic callout layout)._  
  _Source: M11 drawings spec §7 / §1._

- **[P3] `drawing { view … }` declaration grammar (text-driven views)**  
  **Priority:** P3  
  Phase 1 hard-codes the four standard views. Phase 2 adds a front-end `drawing { view front; view
  section A-A; … }` block so an author selects/labels views (and later, dimensions) in source. The
  understanding doc maps the full front-end path (lexer token → parser block → typeck → an IR drawing
  spec consumed by `draw.rs`), so this is mostly plumbing, not new geometry.  
  _Fix: add the `drawing`/`view` keywords + a parsed `DrawingSpec` (reference the M11 understanding doc
  for the mapped lexer/parser/typeck/IR path); `draw.rs` consumes the spec instead of `PHASE1_VIEWS`._  
  _Effort: human ~1 wk → CC a session (front-end-only, no IR-geometry change; mirrors the M9 grammar work)._  
  _Source: M11 drawings spec §7(a)._

- **[DONE — Phase 2] Hidden-line (dashed) edges via `HCompound` / `OutLineHCompound`** — ✅ `1b1f822`  
  Occluded edges now draw as **dashed** hidden lines (engineering convention) — a through-bore appears
  in the views where it is hidden behind material (edge-on front/right, parts of the iso), not dropped.
  `project_hlr` now also returns the `HCompound()`/`OutLineHCompound()` edges, tagged via a new
  `EdgeKind {Visible, Hidden}` on every `Segment2D` (5-stride FFI buffer); `canonicalize_segments`
  dedups **visible-over-hidden**; all three renderers dash hidden edges deterministically (a fixed dash
  length — SVG `stroke-dasharray`, PDF dash pattern, PNG dashed Bresenham). Shipped alongside a one-char
  fix for upside-down PNG text (the 5×7 font packs bit 0 = top row; `draw_text` read bit `6−r`).
  _Source: M11 drawings spec §7(c) / `.context/m11-hidden-lines-spec.md`._

- **[DONE — Phase 2] OCCT shaded render (`datum draw --color`)** — ✅ `64febc4` (superseded `1813a24`)  
  _2026-11-10: it now runs under Xvfb (`xvfb-run -a …`): the view was bound to an
  `Aspect_NeutralWindow` with no native handle, which this GLX-only OCCT build rejects
  (`BadWindow (X_GetWindowAttributes)`) even on a virtual display; it now creates a hidden
  (virtual) `Xw_Window` after initializing the driver (so the window gets the GLX visual). All 15
  display-dependent tests pass under `xvfb-run`. Rendering with NO X server at all would need an
  EGL-built OCCT (pbuffer surface) — not available in the `datum-tight` image._  
  Opt-in `--color` is now a real **OpenCascade shaded render** — not face fills. Each view is rendered
  offscreen by the V3d / OpenGl engine (`V3d_View::ToPixMap`, orthographic, white bg) via the new
  `render_shaded` op: real shading, correct **hidden-surface removal**, **real holes** (a bore is an
  actual hole, not a black edge over a solid fill), crisp edges. Each SOLID is shaded in its own
  per-part palette color (the two gears of a pair differ; surfaces *within* a part read by shading,
  not per-face noise). All three formats embed the RGB raster — PNG blits it (8-bit RGB), SVG carries
  `<image data:image/png;base64,…>`, PDF an image XObject. The default (no-`--color`) line drawing is
  unchanged. This **replaced** the `1813a24` per-face painter's fill (every face a palette color = noise,
  and only outer wires were projected so a bore filled solid and survived only as a black edge); the
  whole painter's path was removed (`Face2D`, `FACE_PALETTE`, `canonicalize_faces`, scanline fills,
  `project_faces`). Also fixed: `bounding_extent` now boxes the **exact geometry**
  (`BRepBndLib::Add`, `useTriangulation=false`) — a shaded render meshes the shape, and the old default
  boxed the coarse mesh and inflated the title-block dims (Ø20 read 20.0761 → clean 20 × 20 × 12).
  **Determinism caveat:** the shaded render is a **GPU render** — deterministic per-machine but **not**
  cross-platform byte-identical (its tests assert structure: embedded `<image>` / image XObject / RGB
  PNG); the default line drawing keeps the full byte-identity guarantee. (An edge-on view of a
  many-toothed gear is still a dense bar — a faithful render, not a bug.)
  _Source: M11 drawings spec §7 / user request ("use OCCT rendering")._

- **[P3] `--color` shaded-render hardening (pre-landing review follow-ups)**  
  **Priority:** P3  
  Non-blocking findings from the `/ship` adversarial review of the `render_shaded` (`--color`) path
  (the default line drawing is clean). All on the GPU-render path:  
  • **Honor `Image_PixMap::IsTopDown()`** — `render_shaded` reads `PixelColor(x,y)` top-down; if a
  future OCCT hands back a bottom-up buffer the shaded view flips silently (visually upright today).
  Assert/flip on the flag. _(viewer_render.cpp, the pixel readback.)_  
  • **GL-context lifecycle** — a driver/viewer/view/context is created per view per call (relying on
  `Handle` destruction). Fine for the CLI one-shot; confirm no leak / reuse the context if `draw
  --color` is ever called in a long-lived/loop process. _(viewer_render.cpp `render_shaded`.)_  
  • **Dimension cap** — `render_shaded(w,hgt)` accepts arbitrary `u32`; `w*hgt*3` has no overflow
  guard (the CLI only passes bounded A4 sizes). Reject sizes above a sane max. _(viewer_render.cpp / the
  OcctBackend wrapper.)_  
  _Source: M11 `/ship` pre-landing review (Claude + Codex)._

- **[P3] The no-OCCT CLI prints uncoded errors**  
  **Priority:** P3  
  `datum draw` (and the other kernel commands) of a `--no-default-features` build prints an **uncoded**
  "built without OCCT" error + exit 1, so the documented stub codes `E0414`/`E0416` are unreachable
  via the CLI (they only fire when datum-core's StubBackend is driven directly). Align the docs or
  surface the code from the CLI no-OCCT path.  
  _Source: M11 `/ship` pre-landing review (Codex)._

- **[P3] Per-feature dimension witness / extension lines**  
  **Priority:** P3  
  A drawing needs **dimensioned** features — witness/extension lines with measured values — not just
  the projected outline. This pairs with the fit/GD&T callouts and the `drawing{}` grammar (which view
  carries which dimension).  
  _Fix: derive each measured dimension from the projected view's 2D bbox / named feature edges and
  render extension + dimension lines deterministically in `draw.rs`._  
  _Effort: human ~1 wk → CC a session (deterministic 2D dimension-line layout is the bulk of it)._  
  _Source: M11 drawings spec §7(d)._

- **[DONE] The standard TOP and RIGHT views are seen from the WRONG side (BOTTOM / LEFT)**  
  _Done: `ViewDir::Top` is now `dir = (0,0,1), up = (0,1,0)` (seen from above), `ViewDir::Right`
  `dir = (1,0,0), up = (0,0,1)` (seen from +X), and the ISO moved from `(1,1,1)` (back-right-top) to
  `(1,-1,1)` (front-right-top) so it shows the same three faces. The title block now states
  `3rd-angle projection`; the frozen-sheet fixture was re-baselined for that text row (its 2D
  segments are fixed data, so the flip itself does not move it; the CLI determinism tests compare
  two runs, not goldens). New OCCT test `drawing_views.rs` pins TOP/RIGHT pocket mouths as VISIBLE.
  The `configure --render` plans and robot-plan sheets follow automatically (same `ViewDir`)._  
  Found while building `--section`: the HLR projector's eye sits on the `+dir` side of
  `project_hlr`'s view direction (verified: `dir = (0,0,1)` sees a top blind hole as 35 visible /
  0 hidden segments, `dir = (0,0,-1)` as 4 visible / 31 hidden). `ViewDir::Top` uses
  `dir = (0,0,-1)` and `ViewDir::Right` `dir = (-1,0,0)`, so "TOP" is really a bottom view and
  "RIGHT" a left view: features on the top face (a slot, a pocket opening) draw DASHED (hidden) in
  the TOP view. FRONT (`dir = (0,-1,0)`, eye at −Y) is correct. Section views use the correct
  convention (`draw::SectionAxis`).  
  _Fix: flip `ViewDir::Top` to `dir = (0,0,1), up = (0,1,0)` and `ViewDir::Right` to
  `dir = (1,0,0), up = (0,0,1)` (keeping page-X/page-up so third-angle alignment holds), update the
  ViewDir doc, and re-baseline the drawing goldens (`default_sheet_bytes_are_frozen` and the CLI
  byte-identity tests) in the same commit — it intentionally changes every default sheet._  
  _Source: `--section` work (eye-side probe), 2026-11-08._

- **[P3] Detail views (section views shipped: `datum draw --section`)**  
  **Priority:** P3  
  _Update: axis-aligned SECTION views shipped as `--section <axis>=<offset>` (hatched cut faces,
  E0484). What remains here is the DETAIL (zoomed sub-region) view and surfacing both through the
  `drawing{}` grammar._  
  Phase 1 has the four orthographic/pictorial views only. Phase 2 adds **section** (cut-plane) and
  **detail** (zoomed) views — each a new projection mode through the same `project_hlr` seam plus a
  cut/clip step, surfaced via the `drawing{}` grammar.  
  _Fix: add a section cut-plane (clip the solid against a plane before projecting) and a detail
  (scaled sub-region) view kind; both flow through `project_hlr` + the view-declaration grammar._  
  _Effort: human ~1-2 wk → CC a session (depends on the `drawing{}` grammar landing first)._  
  _Source: M11 drawings spec §7(f)._

- **[DONE — Phase 2a] PDF wrapper (vector PDF output)** — ✅ `a72a5a5`  
  The Pillar 1 north star is a vector **PDF** drawing. Shipped: `datum draw -o out.pdf` writes a
  deterministic, dependency-free **vector PDF 1.4** (A4 landscape, base-14 Helvetica/WinAnsi) — the
  same four views + title block, serialized from the shared `SheetLayout`. Hand-rolled (no converter,
  no new crate), so it keeps the no-deps / byte-determinism invariants; structure validated with
  `qpdf --check`. _Source: M11 drawings spec §7(e)._

- **[DONE — Phase 2a] PNG (raster image) output** — ✅ `9c77a82`  
  The Pillar-7 "the AI must *see* what it built" format (vision models consume raster, not SVG/PDF
  markup). Shipped: `datum draw -o out.png` writes a deterministic, dependency-free **8-bit grayscale
  raster** (1188×840 @ 4 px/mm) from the same `SheetLayout` — Bresenham lines + an embedded 5×7 bitmap
  font, with hand-rolled CRC-32 / Adler-32 / stored-DEFLATE (no compression crate). Byte-identical per
  platform. (`df980fd` wired the `.svg`/`.pdf`/`.png` CLI format dispatch.)

- **[P4] Wire Cargo's package version to the `VERSION` file (`datum --version` reports `0.0.0`)**  
  **Priority:** P4  
  The workspace Cargo version is a `0.0.0` placeholder, so `datum --version` reports `0.0.0`. The
  **real** version lives in the `VERSION` file (now embedded in the drawing title block via
  `include_str!`, e.g. `datum cad v0.7.0.0`). The two should agree.  
  _Fix: drive Cargo's `[package] version` (or a `clap` version string) from the `VERSION` file at
  build time (a `build.rs` that re-exports it, or a workspace version sync) so `datum --version` and
  the title block both read `VERSION`._  
  _Effort: human ~1-2 hrs → CC a quick task (one `build.rs` / version-sync change)._  
  _Source: noticed wiring the title-block version in the M11 `datum draw` build._

## Assembly-motion inference (deferred from the /plan-eng-review, 2026-07-07)

The first cut of automatic assembly-motion inference (`datum robot-plan --infer`) ships the
2-body slip/bayonet vertical slice with conservative sampling. These were consciously deferred
during the plan review; the design brief is `docs/design/assembly-motion-inference.md`.

- **[P3] Full swept-solid continuous clearance (replace conservative sampling)**  
  **Priority:** P3  
  The first cut proves the separation motion with CONSERVATIVE SAMPLING (interval bounded by the
  measured clearance/feature size, intermediate twist poses sampled, Indeterminate when the safe
  step can't be established). This closes the tunnelling hole for realistic parts but is still a
  sampled proof, not a continuous one. The sound-but-heavy alternative is a real swept-solid: build
  the volume the moving part sweeps along the axis (and through the twist) and boolean-test it
  against the statics — no inter-sample gap to tunnel through.  
  _Fix: add a swept-solid clearance path and prefer it over sampling where memory allows. WARNING:
  swept booleans are exactly what blew up memory on the camera-cutter work (see the memory-bounded
  clip-sew notes); gate it and keep the sampled path as the bounded fallback._  
  _Source: codex plan-review hole #2 (point-sampled pull can tunnel); user chose conservative
  sampling first, swept-solid deferred here._

- **[P3] N-body (3+ part) assembly SEQUENCING for twist joints**  
  **Priority:** P3  
  `import_assembly` (M0) already splits a STEP into any number of parts, and the inference is
  2-body-complete (one moving part vs the static/ground). For N≥3 with twist joints the feature
  needs an assembly ORDER as well as per-pair motion; the existing insertion-order solver is +Z
  straight-line only (`insertion.rs:282` degrades any rotation to Indeterminate), so a 3+ part
  assembly that requires a twist step routes to Indeterminate rather than emitting a confident wrong
  sequence. That is the correct conservative behavior, but full N-body twist sequencing is unbuilt.  
  _Fix: a bounded, deterministic disassembly-sequence search (assembly-by-disassembly / NDBG-style)
  that orders N parts and infers each part's motion against the already-removed subassembly, holding
  the fuel-limited + Indeterminate-over-wrong invariants._  
  _Source: plan-review scope boundary (test case is the 2-body bayonet)._

- **[P4] Threaded + snap-fit joint inference**  
  **Priority:** P4  
  The "rotate-then-straight-pull" motion model can express slip and bayonet only. A thread is a
  coupled helical unscrew over many turns; a snap needs elastic deformation. Both are physically
  outside the model, so they return honest `Indeterminate` today.  
  _Fix: a helical-motion primitive (coupled rotate+translate over the pitch) for threads, and a
  deformation/clearance-relaxation model for snaps — each a real motion-model extension, not a
  parameter tweak._  
  _Source: plan-review NOT-in-scope; motion-model constraint._

## Located connectors + assembled STEP (deferred, 2026-11-10)

- **[P2] `robot-plan` does not plan located connectors (`E0367`)**  
  The planner's motions are straight `−Z` inserts; a located part seats along its mate axis.
  _Fix: take the Insert axis from `assembly::located_withdrawal_axis` and re-derive the feeder-frame
  grasp for a tilted seat._
- **[P3] Fastener envelopes are not in the collision / retention / insertion checks**  
  They are written to the assembled STEP (head on the clamped part's outer face along the bolt axis,
  measured in the mate frame — a raised boss near the hole can make the head float), but the checks
  only see members. _Fix: add placed envelopes as statics in collision + insertion (excluding their
  own clamped pair)._
- **[P3] Thread-forming screws for plastics (DIN 7981 / ISO 7049, or a generic
  `thread_forming(M2, 6)`)** — not modeled; `cap_screw(M2, 6)` into a pilot hole stands in.
- **[P3] Legacy (un-located) bolts all export on the `+Z` stack axis** — two legacy bolts on
  `a.inner` / `a.left` coincide in the assembled STEP (the legacy model carries no hole position).
  _Fix: give those interfaces locators._
- **[P3] Assembled STEP is a flat assembly of placed solids** — no shared prototypes / instance
  transforms for repeated parts (three identical screws are three products).

## Deferred from the v0.18.0.0 ship review (2026-12-04)

- **[P2] `fusion-push`: an explicit `--adopt <stem>` for a renamed export root**  
  **Priority:** P2  
  A flat-pushed export is identified by its root part's name (the `export` stamp's stem). After the
  root is renamed, the folder's documents count as another export's and a re-push is refused where
  names collide (tree pushes match by scope and are unaffected). Today only `--force` adopts. Two
  unrelated designs whose roots share a name (both an unnamed `fn main`) still count as one export
  in a flat folder.  
  _Fix: stamp flat pushes with the root's naming-site identity (as `scope` does for tree pushes), keep the stem as a fallback for older documents, and add `--adopt <old stem>` for a rename._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] `datum names register`: lock the registry across read, check and write**  
  **Priority:** P3  
  Two concurrent `datum names register` runs governed by the same `datum.toml` can both read the old
  registry and the last writer drops the other's registration (`names.rs`, atomic replace only).  
  _Fix: take an advisory file lock on `datum-names.toml` (or a sibling `.lock`) for the whole command._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] `fusion-push`: resume stage files beside the export can overwrite a user file**  
  **Priority:** P3  
  A resumed rebuild writes `<design>.<part>.fusion.resume-NN.ts` next to the export with a
  predictable name (`fusion_push.rs`, `std::fs::write`).  
  _Fix: write resume stages into a unique temporary directory._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] `fusion-push --keep-going`: a part saved after a failed check is stamped up to date**  
  **Priority:** P3  
  The part gets the export's fingerprint, so the next push plans it `unchanged` and the `E0926`
  is reported only once.  
  _Fix: stamp a marker fingerprint (`failed:<fp>`) so the next push rebuilds and re-checks it._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] `fusion-push`: a flat push's rename is not checked against other document names**  
  **Priority:** P3  
  `plan_scoped` renames a matched document without checking the folder for a foreign document of
  the new name; the assembly's name lookup can then insert the wrong one.  
  _Fix: refuse the rename (`E0928` / `E0929`) when another untaken document has the new name._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] `fusion-push --hub` is applied only through `project_folder`**  
  **Priority:** P3  
  With `--folder <id> --hub H` (and `--checks-only`) a fresh session stays in the default hub, so
  other-hub documents fail to open and are misreported as foreign (`E0928`).  
  _Fix: switch the active hub right after `start` on every path when `--hub` is given._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] Name registry compares names case-sensitively**  
  **Priority:** P3  
  `naming.rs` `judge` finds an existing entry only by exact name; `Teil_Kopf` and `teil_kopf` from
  two entry files both register, and their exports collide on a case-insensitive file system.  
  _Fix: treat a case-insensitive name or key match as `E0208`, as `check_design` does._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P4] `///` attach is quadratic in file size**  
  **Priority:** P4  
  `doc.rs` `attach` scans all tokens and comments per parameter (no fuel limit in the parse phase).  
  _Fix: use `partition_point` on the sorted tokens / comments._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] FEM: hot-spot allowance next to a singular clamp edge**  
  **Priority:** P3  
  `short_cantilever_never_under_reports_the_root_stress` now allows the reported root stress 5 %
  under beam theory (`slack 0.95`), so `safety_factor` can be ~5 % unconservative there, while
  `datum-fem/src/lib.rs` still says "never on the unsafe side". Documented in the CHANGELOG.  
  _Fix: make the hot spot conservative (band-1 peak at its own edge's spacing) and restore 0.97, or document the allowance next to `W0816`._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] FEM: `smooth_threads` can leave screw and receiver overlapping**  
  **Priority:** P3  
  `fem_run.rs` fills the screw to its major radius before probing the receiver; when `reach <= 0`
  (thin wall beyond the thread) the receiver keeps its threads and the two solids interpenetrate.  
  _Fix: probe first and fill the screw only over `[0, reach]`, or `E0817` when `reach < engaged`._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P4] Tests: a few assertions the branch loosened or left uncovered**  
  **Priority:** P4  
  `fold::plan` merged / frozen paths have no test; the frozen-data key assertion in
  `cli_param_export.rs` (`data.contains("|")`) is near-vacuous; no test asserts the singularity
  hint text any more (`structural.rs`); the negative golden `w4b__e0800_load_case_on_an_assembly`
  is misnamed (it now tests `joint_tension`).  
  _Fix: add the unit tests, assert the real key, and rename the golden._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P2] `fusion-push`: an interior change of a FROZEN body can pass the edit-in-place path**  
  **Priority:** P2  
  A rebuild first edits a changed part in place; for a frozen body the edit path compares only
  volume, area and the tight box, and the final check sees the same scalars. Moving an interior
  through-hole of a frozen plate keeps all of them, so the old hole position is stamped current.  
  _Fix: rebuild a changed frozen feature (never edit it in place), or compare its full geometry against the scratch build._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] `datum names csv -o` can still overwrite a sibling module file**  
  **Priority:** P3  
  The guard protects the entry file, `datum.toml` and the registry, not the other files of the
  design's module graph (`datum names csv main.datum -o parts.datum`).  
  _Fix: refuse every source file the design loads._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] FEM: `joint_gap` convergence can compare two different joints**  
  **Priority:** P3  
  The aggregate gap takes each level's maximum; if only joint A–B closes on the coarse mesh and
  only B–C on the refined one, the two maxima belong to different joints.  
  _Fix: match interfaces by member pair before gating and aggregating their gaps._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] `fusion-push`: a parameter-check `set` whose reply is lost can leave the check value saved**  
  **Priority:** P3  
  If Fusion saves the `set` and the engine dies before replying, the step counts as failed, the
  group is never recorded and its reset is skipped without naming the held value.  
  _Fix: record the pending group before sending `set` and report an ambiguous save._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] `E0123` can be bypassed by a forged `datum configure` header**  
  **Priority:** P3  
  A file starting with the GENERATED header comment turns every `*_configured` function into a
  module entry, which may then set its own module's context.  
  _Fix: recognise the wrapper by its shape too (one `return <part>(…)` with constant named arguments, as `parse_generated_wrapper` checks) and refuse calls to it from inside its module._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P4] Dovetail attachment slack scales with the whole part's surface area**  
  **Priority:** P4  
  The zero-contact tolerance of the `intact` proof grows with both parts' total area; for a
  20 m plate it exceeds a tail's whole surface and a fused tail reads detached (`E0799`).  
  _Fix: measure the shared interface locally around the tail's root._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P2] FEM: the `W0809` repair hint always says "use a smaller mesh size"**  
  **Priority:** P2  
  `W0809` now also covers a screw with no flat head-bearing face (countersunk, a shoulder seated
  at the entry, a headless stud) under preloaded `contact()`, where no mesh size helps; the
  `fix:` text (`geom/fem.rs` hint) still sends a repair loop to ever smaller meshes.  
  _Fix: give the hint the cause: "seat a flat head on the clamped member ahead of the hole entry, or analyse with `tied()`"._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P2] FEM: joint-gap convergence on a stiff assembly reads micrometre noise**  
  **Priority:** P2  
  The scale is `max(gc, gr, min(0.05 mm, max(deflection, gc, gr)))`; under 0.05 mm deflection a
  µm of penalty-contact noise counts against the 5 % tolerance and the whole case becomes `W0802`,
  even with no `joint_gap` obligation (bolted lap: 0.0086 → 0.0095 mm).  
  _Fix: keep an absolute noise floor of a few µm, or gate the gap only when a `joint_gap` obligation exists._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] FEM: an edge found whole on one mesh level and in pieces on the other may match nothing**  
  **Priority:** P3  
  Pairing needs more than half of each trace near the other; three or more pieces (or two with a
  wide gap) leave the whole zone unmatched, so its raw singular peak counts as a stress.  
  _Fix: let several pieces of one level pair with one zone of the other when each piece lies close to it._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

- **[P3] `fusion-push`: a never-saved parameters copy datum made itself is refused**  
  **Priority:** P3  
  `close_marked_js` refuses every never-saved copy stamped `datum/parameters`; a retried create
  whose reply was lost leaves one, and the rerun stops with `E0929`.  
  _Fix: stamp `datum/work = 0` on creation and treat such a copy as datum's leftover, or close the copy before retrying the create._  
  _Source: v0.18.0.0 /ship pre-landing review (2026-12-04)._

## Deferred from the 3MF export ship review (2026-12-08)

- **[P2] Export meshing: a tolerance-aware deviation bound and a refinement cap**  
  **Priority:** P2  
  `mesh_for_export` (shim.cpp) measures each triangle's parametric centre and edge midpoints
  against the exact surface and refines up to 8 rounds (down to 0.25^8 of the step) before it
  throws. A face whose edge tolerance exceeds `--deflection` (default now 0.01 mm; a loosely
  toleranced imported STEP) may never reach the bound: the whole shape is re-meshed ever finer
  (memory, time), then the build fails. `triangulate` shares the path, so
  `datum-param` turning (`cx.rs`, where `.ok()?` then silently drops the Fusion-vs-datum geometry
  expectation) inherit it. No current example reaches it (fillets, booleans, imports mesh in ~1 s).  
  _Fix: subtract the face / edge tolerance from boundary samples (or sample interiors only),
  refine only the faces over the bound, cap the triangle count with a localized E-code, and
  report a `triangulate` failure in `cx.rs` as a diagnostic. Add an OCCT test on a high-tolerance
  shape._  
  _Source: 3MF export /ship pre-landing review, red-team + testing specialists (2026-12-08)._

- **[P3] 3MF writer: stream the model, keep the other files when one 3MF cannot be written**  
  **Priority:** P3  
  `threemf::package` builds each deliverable's whole model XML in memory, compresses it into a
  second buffer and refuses past 4 GiB (no ZIP64); every printed part's welded mesh is kept for
  the whole export. One oversized print set then fails the WHOLE export (E0510: no STEP / STL
  either), and memory peaks before the size check.  
  _Fix: write the XML straight into the `DeflateEncoder` (CRC as it goes), add ZIP64 or turn an
  oversized 3MF into a warning that commits the other files._  
  _Source: 3MF export /ship pre-landing review, Claude adversarial + Codex (2026-12-08)._

- **[P3] 3MF mesh checks: non-manifold vertices, grid-straddling welds, coil prints**  
  **Priority:** P3  
  `PrintMesh::defects` counts edges only: two solids `fuse`d at one corner weld into a
  non-manifold VERTEX with zero edge defects (no W0516). The weld rounds to a 1e-6 mm grid, so
  two copies of a node 1e-14 mm apart that straddle a rounding boundary stay separate (a
  hairline crack, a spurious W0516). No test puts a printed coil into a 3MF. A mesh failure or
  a package failure reaches E0510 as text without the part's span.  
  _Fix: count vertex fans per welded vertex; merge neighbouring grid cells; add a coil row to the
  print-set tests; carry the part's span into the E0510 diagnostic._  
  _Source: 3MF export /ship pre-landing review, Codex + specialists (2026-12-08)._

## Deferred from the issue #28 assembly-speed ship review (2026-12-09)

- **[P3] Spring approach check: a long near-contact counts as blocked**  
  **Priority:** P3  
  `approach_meets` (`spring_mount/general.rs`) certifies the stretches between the sampled
  sweep's samples (`approach_gaps_meet`: measured separations must cover each stretch, else it
  is split). A member that slides along a spring with almost no clearance needs many splits;
  past `GAP_PROBES` (64) offsets the stretch is left unproven and counts as meeting the spring,
  so a withdrawal that is really clear can be blocked and the mounting order not found (safe,
  but conservative). Confirming on the exact swept solid (`prism_solid`) was tried and
  dropped: OCCT cannot build that prism for a Verschalung member ("could not union a swept side
  wall"), which turned 185/216 verified withdrawals into 176/216.  
  _Fix: a sweep-volume proof that does not need the full prism (the member's faces swept one by
  one), or a budget scaled to the stretch; keep the Verschalung oracle byte-identical._  
  _Source: issue #28 /ship pre-landing review, Codex + Claude adversarial (2026-12-09)._

- **[P3] Repeated poses: prints without a digest are compared by count only**  
  **Priority:** P3  
  `same_machine` (`part_plan.rs`) compares digested prints, hinges, coils, purchased items and
  glued joints exactly, but prints without a content digest (imports, `pocket_to_fit`, bevels,
  channels, opaque shapes) only by how many there are. Two different machines that differ only
  in such a print count as two poses of one. The export still plans the print again, but the
  BOM and the named-parts list drop the second machine's screws, nuts, springs and bonds.  
  _Fix: give those prints a digest (their exact B-rep bytes after lowering), or treat a machine
  with undigested prints as never the same — the owner decides between an over-count and the
  rare under-count._  
  _Source: issue #28 /ship pre-landing review, Claude adversarial (2026-12-09)._

- **[P3] Parallel work: failure paths and budgets**  
  **Priority:** P3  
  Time and CPU only, no verdict changes: parallel lowering (`geom/parallel.rs` `with_jobs`)
  waits for every worker's current job after the walk fails, and rebuilds a failed job itself,
  so an E-code can take as long as another part's build; a mesh refusal that always repeats
  ("no triangles") is not remembered (`collision_instance`), so each waiter re-meshes and fails
  again; `spring_statics::parallel` / `parallel_by_key` give every task the whole remaining
  budget, so total work is bounded by tasks × budget; the sparse projection's equivalence test
  (`spring_statics/numeric.rs`) compares against a sparse reference, not the dense one.  
  _Fix: cancel the workers on the first error, cache refusals by key, split the budget across
  tasks, and compare against the dense projection._  
  _Source: issue #28 /ship pre-landing review, Claude adversarial (2026-12-09)._

- **[P3] Hardening notes from the same review**  
  **Priority:** P3  
  A panic in the parallel lowering walk (`geom/parallel.rs` `with_jobs`) skips `release`, so its
  `ACTIVE_WORKERS` slots stay taken and every later lowering in a process that caught the panic
  runs serially; `exact_pairs` / `cut_measures` (`shim.cpp`) start their workers without
  `freeze_operands`, so `TopoDS_Builder::Add` clears a shared operand's `Free` flag from several
  threads (a formal race on one flag, benign in practice); `FinishedStatics::settle` keys its
  cache by the ADDRESSES of the design and the graph (safe for today's callers, a stale hit for
  a future caller passing a temporary); the verdict cache's checksum is not a signature, so a
  cache directory others can write (a shared `DATUM_GATE_CACHE`, a cache restored from another
  CI job) can plant a PASS.  
  _Fix: drop guards that release the slots and cancel the workers; freeze the pair operands
  first, as `booleans` does; key the settle cache by content or document the contract; say in
  AGENTS.md that the cache directory is trusted. A prepared patch passed the Verschalung oracle._  
  _Source: issue #28 /ship pre-landing review, Claude adversarial (2026-12-09)._

- **[P3] Verdict cache: an imported file swapped during the run**  
  **Priority:** P3  
  `asset_digest` (`datum-cli/src/verdict_cache.rs`) checks an imported file's type and place,
  then opens it again to read it, so a file swapped in between (for a FIFO, which can block the
  read, or a link out of the project) is read anyway. A lookup does not re-check the files'
  stamps either: a file replaced after its digest was taken can still replay the cached PASS
  while the export writes the replacement (storing already refuses then).  
  _Fix: read through the one opened handle (`O_NOFOLLOW`, `fstat` on it), and re-stamp the
  assets before a replayed verdict is used._  
  _Source: issue #28 /ship final review, Codex (2026-12-10); shipped as owner-ruled notes._

- **[P3] STEP import: the other selected products are buffered without a bound**  
  **Priority:** P3  
  `import_step_products` (`datum-occt/src/shim.cpp`) keeps the B-rep bytes of every other
  selected product (`other_bytes`) in memory before the first cache write. Memory only, no
  verdict changes; a cold import of a large multi-product STEP can peak high.  
  _Fix: write each product to the cache as it is transferred, or bound the buffer and fall back
  to transferring again._  
  _Source: issue #28 /ship final review, Codex (2026-12-10); shipped as an owner-ruled note._

- **[P2] Cache eviction can still delete a foreign file that looks like an entry**  
  **Priority:** P2  
  Not fully fixed. Eviction in a configured cache directory (`datum-cli/src/gate_cache.rs`,
  `is_entry_name` / `holds_entry`) now only deletes files named as 64 lowercase hex digits
  with `.json` or `.verdict` whose first bytes match a datum entry (a `.json` entry starts with
  `{"format":` and holds the key material, a `.verdict` entry starts with its magic line). A
  file from another tool that happens to look like that is still deleted once the store passes
  its size cap. Only data loss in a shared directory; no verdict changes.  
  _Fix: evict only entries this cache recorded writing (an index, or a marker written with
  each entry), never by the file's name and contents alone._  
  _Source: issue #28 /ship re-review of the round-1 fixes, Codex (2026-12-10); not fully
  fixed, shipped as a disclosed note._

- **[P2] Memory headroom misses a cgroup limit outside the visible tree**  
  **Priority:** P2  
  Not fully fixed. `datum-cli/src/memory.rs` takes the smallest headroom of the process's
  cgroup and every ancestor it can see through the mounts in `/proc/self/mountinfo`, v2 and v1.
  A limit set on a parent outside that view (a cgroup namespace, or a container that mounts
  only its own unlimited subtree) cannot be read, so the schedulers fall back to the host's
  MemAvailable and can start more parallel jobs than fit. The result is an out-of-memory kill,
  never a wrong verdict.  
  _Fix: also react to the visible cgroup's `memory.events` / memory pressure (PSI) while jobs
  run, or accept an explicit limit from the environment._  
  _Source: issue #28 /ship re-review of the round-1 fixes, Codex (2026-12-10); not fully
  fixed, shipped as a disclosed note._

- **[P2] Gate-verdict cache: a STEP file that loads other files is keyed by its own bytes**  
  **Priority:** P2  
  The verdict cache stands down when an imported STEP file references other files
  (`DOCUMENT_FILE`, `DCMFL`, `PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS`, `PDWAD`). The
  older gate-verdict cache does not: `gate_cache::key_of` hashes each asset's own bytes with a
  plain read, so the export's joint-proof and insertion-order verdicts, and a ride's
  circulation verdict, can be replayed after a referenced file changed. It also reads the asset
  without the import guard (pre-existing on main, deferred in this ship's review).  
  _Fix: key assets through `verdict_cache::asset_digest` (the import guard and the
  file-reference stand-down) instead of a plain read._  
  _Source: issue #28 /ship documentation re-audit (2026-12-10)._

## Deferred from the issue #28 verdicts ship review (2026-12-11)

- **[P2] The carry's remaining gaps**
  **Priority:** P2
  The carry mounts a closing member held one stroke short while its guides thread through
  the relaxed coils, then moves them home together. The closing member and guides can each
  bring a pre-assembled group. A full coaxial lead-in up to 45° can use a measured centered
  path whose instructions specify the allowed radial offset. Remaining gaps:
  - a D-shaped, keyed, polygon or cone guide section, or an off-axis collar, with a face
    toward the first seat inside the loaded turns is W0832 when the guide has no supported
    lead-in opening a centered path;
  - a guide that stands off the closing member is no carrier, but it might still go in on its
    own through the held member before the others carry it home: that carry is not planned
    (W0832);
  - a carry with another spring installed or a relaxed leaf standing, with a guide that is no
    measured end stop of the closing member or that it does not measurably bear on, a stop
    that guides no coil, hardware connecting separate units, or a bore guide,
    or not tried in a state for another reason, is W0832;
  - outside the centered path, the relaxed coils have no catch proof while guides thread in;
  - a closing member that is also a seat of another spring is never carried
    (`carry_rule`), even where that spring is installed later (completeness only);
  - CAPTIVITY probes at most 256 half-wire slabs; a longer stroke is W0832.  
  bb0016e itself ends INDETERMINATE (W0832, exit 3) by the shoulder rule: the leg's Ø18
  section ends in a square shoulder at z 343.5, 0.5 mm under the recess floor, and moves from
  5.5 mm to 0.5 mm into turns that sat on the Ø16 spigot (1.7 mm play in the Ø19.4 bore); a
  turn more than 0.7 mm off-centre would catch on it, and the Ø29.1 recess lets the coil's end
  (Ø27.1) float 1 mm. Where the turns sit inside that play is not measured, so the carry is
  unproven. A guide whose chamfer supports the centered path can proceed to the sweeps.
  On the chamfered design (msup df33998), the centered path reaches the carry search.
  With the bottom plate and legs fastened together, the 5 mm closing stroke brings
  `pfosten_mitte_1` into `hebel 5`. Bringing that lever in with the closer makes it
  intersect the plate during the carrier's approach. Datum now finds a complete
  order for that revision. It installs the two middle levers after the carry and
  certifies tilted insertion paths for their pivot screws.
  _Remaining work: support other guide profiles and groups that cannot be found by following
  fastenings._
  _Source: issue #28, the carry (2026-12-11)._

- **[P2] A straight withdrawal does not meet the bolts already in**  
  **Priority:** P2  
  The located insertion search sweeps a part against the other parts, not against bolts,
  washers and panel nuts. A cover with a 9.4 mm hole is ORDERED sliding in over an M3 head
  (5.5 mm) that stands in its way, also before the path search was added. The path search
  itself and its bench steps do count them (`insertion/advanced.rs`, `bench_bolt.datum`), and
  so do the spring search's groups.  
  _Fix: sweep every straight candidate against the hardware whose two parts are in._  
  _Source: path search /ship review, second pass (2026-12-14)._

- **[P2] A rail stop is found on the centred axial path only**  
  **Priority:** P2  
  `retention.rs` `axial_sweep` (code from main) treats a hit on the centred axial path as a
  stop. A carriage with radial play can pass a stop that overlaps it by less than that play
  (Codex: two tabs overlapping by 0.15 mm, 0.25 mm groove play, both ends RETAINED).  
  _Fix: prove that the stop blocks every lateral position within the play, or report the
  direction INDETERMINATE._  
  _Source: issue #28 verdicts /ship review, Codex structured review (2026-12-11)._

- **[P2] Withdrawal sweeps are sampled, not continuous, for single parts and L-shaped legs**  
  **Priority:** P2  
  `sweep_pair_from` (code from main) checks single parts and both legs of an L-shaped
  withdrawal at samples up to 2 mm apart (only the first step is refined); the module docs
  accept this as an approximation. A 0.2 mm rib between two samples can be missed. Members of
  a pre-assembled group are now certified continuously (`continuous_slide_status`).  
  _Fix: reuse `continuous_slide_status` for single-part sweeps and the corner leg, and time
  the Verschalung._  
  _Source: issue #28 verdicts /ship review, Codex outside voice (2026-12-11)._

- **[P3] Known limits of the issue #28 verdict fixes**  
  **Priority:** P3  
  - An interface provided on a `union` group inside an emitted assembly is still dropped
    silently (`fahrweg_bild` / `feder_bild` in `bild_systemplatte`, `vorschau`; `montage` is
    unaffected).
  - `rail` connectors are trusted as keyed (the DOF model removes Rz): a round pin declared
    `rail` passes the end-stop spin lock. The two-slide spin lock counts any axis spacing
    over 1e-3 mm.
  - Group and single-part withdrawals are not swept against installed hardware (bolt heads,
    nuts) on parts that stay.
  - A tenon narrower than a keyhole neck ends INDETERMINATE, not FAIL.
  - A long close-clearance slide of a group member can run out of the 4,096-pose budget
    and end INDETERMINATE; each such pose runs up to three exact kernel queries.
  - `passive_swept_clear` uses `interval_travel`'s three-pose travel bound (code from main).
  - One dense `PairMemo` per group axis (n² entries).
  - `enable_holds` keys its memo without `axial_compression`; a group's line does not say
    how long it must be held; group trials share the 256-state search budget.
  - The panel-mount line names socket and panel the wrong way round when the socket is a
    group's base ("Mount `plate` through `socket`").  
  _Fix: each item on its own; none certifies an unproven verdict today except where noted
  as trusted declarations._  
  _Source: issue #28 verdicts /ship review (2026-12-11)._

- **[P1] Two springs on one held closer: the first release step comes too early**  
  **Priority:** P1  
  `hold_transition` (`spring_mount/hold.rs`) releases each spring site on its own, and the
  renderer (`mounting.rs`, the `released` set keyed by `(closer, releasing member)`) prints a
  "Release the hold on `closer`" step for each releasing member. When two springs share a held
  closer and their end stops come in at different steps, the first release line tells the
  assembler to let go while the other spring still needs the hold. The search itself keeps the
  closer held until every spring is released; only the instructions are wrong.  
  _Fix: render one release per closer, at the latest releasing member's step, and test two
  springs with different end-stop parts._  
  _Source: issue #28 verdicts /ship review, Codex read-only final review (2026-12-11);
  found at the review cap, not fixed in this PR._

- **[P2] The groove escape sweep is sampled and has no budget**  
  **Priority:** P2  
  When a groove capture's proven length runs out with nothing in the way, `retention.rs`
  (~1903) keeps sweeping until the carriage's box clears the guide's, in steps of up to
  0.5 mm, with no sample budget. A stop thinner than a step can fall between samples and give a
  false `E0366` (a false failure, never a false pass), and a very long guide costs one kernel
  query per step.  
  _Fix: bound the samples and require a continuous clearance (`continuous_slide_status`) before
  reporting a slide-off; otherwise INDETERMINATE._  
  _Source: issue #28 verdicts /ship review, Codex read-only final review (2026-12-11);
  found at the review cap, not fixed in this PR._

- **[P3] Smaller notes from the read-only final review**  
  **Priority:** P3  
  - `retention.rs` ~1902: the lower-bound sweep includes untraced screwed riders, so a rider
    that hits a stop within the proven length gets the "beyond the length its tenon is proven
    held" reason instead of the rider explanation (W0771). The verdict is still INDETERMINATE.
  - `insertion.rs` `SLIDE_SLAB_MIN_MM` (1e-7 mm) equals OCCT's `Precision::Confusion`; a cut
    that snaps onto a coplanar face could leave up to about tolerance × area unaccounted
    (about 0.05 mm³ for a 700 mm plate).
  - `pipeline.rs` ~322 drops E0368 whenever any error shares the connector's span, not only
    E0723 / E0794 as its comment says; the design is still rejected, but no test pins it.
  - `passive_swept_clear` solves the midpoint pose before its cheap box test, with a per-call
    memo.  
  _Source: issue #28 verdicts /ship review, Claude adversarial (2026-12-11)._

- **[P3] Notes from the carry's read-only final review**  
  **Priority:** P3  
  - `insertion.rs` ~1999: the carry refusal that replaces a stall's diagnostic is the deepest
    one recorded on any branch, not tied to the stall's own state; it only weakens a verdict
    (every refusal is `W0832`), but its reason can come from another state.
  - The Gemini review's carry fixes without an end-to-end test (each only turns a certified
    order into W0832): the relaxed-leaf, bore-guide and 256-slab checks
    (`carry_ready`, `carry_coil_rule`) and the guide-fastening check of a closing member
    released (not held) at the carry, which `closer_group` already makes unreachable (every
    `secured` path from the closer is `binds` fastening, so it reaches the first seat, a
    spring seat, or a carrier, and the carry is skipped).
  - `insertion.rs` `binds` counts a `Peg` as fastening, so a pegged pair goes in as one rigid
    group although a peg is a pivot.
  - `mounting.rs` ~315: a carry's guide lines name only connectors to parts placed before the
    closer's group; a slide or rail from a guide to a member of that group is not written.
  - `collide.rs` `contact_plane` excludes earlier cut planes within 1e-3 mm, but a group slide
    cut sits ε (up to ~0.04 mm) off its face, so it can be picked again (only more
    INDETERMINATE, never a pass).
  - E0368 now rejects a connector to a shape outside every emitted construction tree; run
    `datum check` on the real designs before the release.  
  _Source: issue #28 verdicts /ship re-run review, Claude adversarial and red team
  (2026-12-11)._

## Deferred from the MSUP push of the Verschalung (2026-12-16)

- **[P2] `fusion-push`: decide "edit in place" before building the part, not after**  
  **Priority:** P2  
  An update push tries every changed part as an EDIT IN PLACE first (`fusion_push.rs`, the
  scratch build before `not editable in place: … — rebuilt`): it builds the whole new part in a
  scratch document, runs the edit script, and only then learns that the saved document's timeline
  no longer matches the new build (`the timeline has 199 items, the new build 216`). It then wipes
  the document and builds the part a SECOND time. On the MSUP push of the Verschalung
  (2026-12-15/16) this happened 34 times; each base plate cost about 9 extra minutes, about an hour
  of the push's two hours of Fusion script time. The scripts' own `ran … (N s)` lines measure it.  
  _Fix: decide before the scratch build. The saved document's stamp and the export both carry the
  part's `structure` signature and its build-group marks (`DATUM-DOC`, `datum` / `marks`); when
  they show the timeline cannot be edited in place (a changed structure, another item count), go
  straight to the resume / wipe rebuild. Measure the push before and after on a design whose parts
  changed (benchmark first)._  
  _Source: the 2026-12-16 MSUP push of `1-BS-D-2000_Verschalung` (PR #36)._

## Deferred from the path rails ship review (2026-12-21)

### Exact lines and arcs in `segment_path`

**What:** Build `segment_path`'s lines and untransitioned turns/bends as exact geometry (lines, circular arcs) and sample only the clothoid transitions, instead of interpolating the whole path as one C2 spline through samples.

**Why:** Round is round: a plain `path_turn` today is a spline approximating an arc, so STEP and Fusion get a spline where the design asked for a circle.

**Context:** `crates/datum-core/src/eval/segments.rs` samples every segment into one `Path::Points`. Needs a composite exact path in the IR (line / arc / clothoid pieces), a kernel wire of those edges for `sweep`, `path_frame::Rail` frames across the pieces (tangent and up continuity), and the Fusion export of the composite spine. Clothoids have no exact kernel curve, so they stay sampled. Owner decision 2026-12-21: ship the sampled version now, build this as its own feature.

**Effort:** L
**Issue:** #40
**Priority:** P1
**Depends on:** None

### A lighter `rail_along` case in the kernel-vs-mesh collision equivalence test

**What:** Add a small `rail_along` + `rack_drive` example (short path, few teeth) to `cli_mesh_collision.rs`'s kernel-only equivalence list.

**Why:** `path_rail_drive` is skipped there (`KERNEL_ONLY_TOO_HEAVY`: about 11 000 CPU-s kernel-only), so nothing compares the new curved-face mesh bound and the windowed kernel clips with the exact kernel on path-rail geometry end to end.

**Context:** Owner kept the skip on 2026-12-21. `cli_path_rail.rs` pins the mesh verdicts only.

**Effort:** S
**Issue:** #41
**Priority:** P2
**Depends on:** None

### Prove the run-off of a track that travels over a fixed carriage

**What:** Drive a `rail_along` from the track's side when the carriage holds without it (carriage fixed to the base, track moving), and prove the track is stopped and captured.

**Why:** Such a design is now honestly INDETERMINATE (`retention/travel.rs`: "it is the track of a `rail_along` whose carriage holds without it"); it cannot pass yet.

**Context:** `probe_travel` and `insertion/threading.rs` assume the carriage is the moving side; the claim is now made from the moving side (`assembly.rs`, like a rail's `bore_side_proves`).

**Effort:** M
**Issue:** #42
**Priority:** P2
**Depends on:** None

### Certify a carriage's capture between stations of one guide member

**What:** Prove the capture between the 25 mm stations of one guide member, not only at them.

**Why:** A side slot shorter than the station spacing, lying between two stations, still reads "captured in its guide on the way". Documented as section tests at measured stations, but a PASS on a stretch never measured. Collisions are already certified continuously (the motion sweep); only the capture (can it lift out sideways) is sampled.

**Context:** `retention/travel.rs` bisects only at a change of guide member. Denser stations alone cannot prove it (an opening just as long as the tenon can fall between any grid); the sound fix certifies that the guide's walls continue between stations, as `groove_engagement` does with exact rays along a straight `rail`. Owner decision 2026-12-21: ship the sampled proof, fix as its own feature.

**Effort:** M
**Issue:** #43
**Priority:** P1
**Depends on:** None

### Kernel volume bounds on twisted B-spline sweeps

**What:** Make the kernel's 1e-6 relative volume checks (cut/fuse measures) robust to OCCT's fixed-order quadrature error on twisted (banked) B-spline sweeps.

**Why:** On a banked rail the fixed-order volume is off by 5–30 mm³: a `fuse` of a rail and a separate part fails lowering with a spurious `E0417`, a cut that measures too large is INDETERMINATE without trying the dovetail's local clip, and some clips still miss the bound.

**Context:** Found while testing the dovetail local-clip fallback (`crates/datum-occt/tests/dovetail.rs`). The Fusion exchange check already uses adaptive integration (`sweep_exchange_measures`); the kernel's own boolean checks do not.

**Effort:** M
**Issue:** #44
**Priority:** P2
**Depends on:** None

### Smaller path-rail follow-ups from the ship review

**What:** (1) Reset `thread_unsure` per disassembly state in `insertion.rs` (a stale Unsure turns a later Blocked into INDETERMINATE). (2) A `prove_retention` test of the track-side `rail_along` guard (today only the claim is tested). (3) A part nested on a track that travels over a fixed carriage reads E0366 instead of INDETERMINATE (the track's claims are INDETERMINATE, so it never counts as a retained blocker). (4) A `sub_path` / `rack_along` band starting past the seam of a closed base is refused by the kernel with a misleading error; wrap `from` into `[0, L)`. (5) The rack phase check on a loop can be off by a lap when the rack crosses the seam. (6) `rack_drive`'s E0526 placement checks accept 0.01 mm (10× the 1e-3 mm maximum); tighten or justify. (7) `configure`'s default target now follows `let` bindings, so `let a = g(); emit a; emit f();` defaults to `g`; confirm no existing design relied on the old default. (8) An open path's run-off search ends one carriage length past the path's end: a guide that carries on past the path to a stop further out reads as a run-off (`E0366`), a false failure (never a false pass). (9) The motion sweep skips a pair whose samples all land on one pose: an OPEN path that repeats its own geometry (e.g. a point path tracing the same circle 16 times) can still alias its samples like whole laps did. (10) A closed path's whole-lap capture computes `lo + L` in home-relative coordinates: an absurd range (`0mm..1e20mm`) loses the precision to separate the stations; compute lap-local. (11) An undersampled closed-path sweep adds an INDETERMINATE pair even to an emitted assembly that holds no such joint. (12) A rack all round a loop counts as all round only within 1e-6 mm, and a partial rack on a loop shifted by a lap can be refused (false E0526); use the backlash allowance and the rack's own lap. (13) Threading's run past the path end now goes on to clear every part's box; a collision on that extra stretch (a guide ending in a loading pocket) becomes E0737, though only that straight run is blocked; return Unsure there.

**Why:** Each is a small correctness or diagnostic gap found by the ship review of the path rails; none passes an unproven claim.

**Context:** Review notes 2026-12-21 (pass 2 and Step 11), all below the blocking floor.

**Effort:** S each
**Issue:** #45
**Priority:** P3
**Depends on:** None

## Completed
- **[P2] A lid with an unproven rest must not certify another part** — **Completed:** v0.13.1.0 (2026-11-30). A part whose `rest` contact is not proven, and any part fixed to it (unless that body is fixed to ground), is no stop for a lift or spin retention claim and is never re-admitted by the fixpoint (`retention.rs`); the claim it alone would hold FAILs beside `E0786`, is INDETERMINATE beside `W0786` or when the probe could not be measured everywhere. An axial claim on its pin still holds.
- **[P2] Motion: untraced screwed parts must not be box-skipped** — **Completed:** v0.13.1.0 (2026-11-30). A moving pair with a `W0771` part whose boxes are apart over the whole sweep is listed INDETERMINATE (`motion_check.rs` `check_pairs`), so the motion line is no PASS.
- **[P2] Slides and rails: bound the slide-off limit by the real guide** — **Completed:** v0.13.0.0 (2026-11-29). A rod inside the carriage's bore and a tenon held in a groove bound the limit; an unmeasurable guide makes a stop inside the locators INDETERMINATE.
- **[P2] Screw-pair obligations at every angle** — **Completed:** v0.13.0.0 (2026-11-29) for `interference(x) <= v` and the screw pair's own obligations (turn envelopes, the engaged thread exempt).
- **[P3] The shaded-render tests need an X server (`xvfb-run`)** — **Completed:** v0.13.0.0 (2026-11-29). With no `DISPLAY`, datum starts its own private Xvfb (`datum-occt/src/display.rs`: `-displayfd`, `-nolisten tcp`, the cookie through a stdin pipe), so a plain `cargo test --workspace` renders headless.


- **Assemblies with bonds, form-fit nests and panel mounts, exported as one STEP** — located
  interfaces (`provide(face, sig, locator)`), `glue` / `nest` / `panel_mount`, world-frame DOF, the
  `nest` retention proof (`E0366`), general-axis insertion order + located bolt access, ISO 4762 /
  ISO 4032 M2 / M2.5, and `datum assembly -o out.step` (named, coloured, byte-deterministic).
  (2026-11-10)

- **[P2] `bore_hole` cutter height fallback produced silent wrong geometry** — `lower_bore_hole`
  now sizes AND places its through-cutter from `datum_core::history::shape_z_interval` (the exact
  on-bore-axis `+Z` interval), so a non-cylinder/non-box blank, a union, an imported B-rep, an XY
  move off the bore axis, or a rotation off `+Z` is rejected with the new localized **`E0465`**
  instead of the former silent 2 mm shallow pocket; a pure-`+Z` move and a `+Z` rotation are
  followed correctly (the cutter spans `[z0-margin, z1+margin]`). (transform-aware-readers, 0.6.0.1)
- **[P2] Construction-history readers were not `move`/`rotate`-aware** — `shape_height` (deduped
  into `datum_core::history`, used by the assembly/insertion/accessibility stack) and the import
  readers `is_imported_solid` / `imported_solid_format` now peel rigid transforms by the right
  invariance class: a moved/rotated import resolves its `.mate_*` (no misleading `E0450`) and a
  moved STL still trips the `E0463` channel guard; `shape_height` is conservative (exact height for
  on-axis primitives, `None` — never an under-estimating guess — for unions/non-identity moves).
  (transform-aware-readers, 0.6.0.1)
- **[P3] Duplicate `assembly_root` + triplicated `shape_height`** — both deduped into the new
  `crates/datum-core/src/history.rs`; the geom.rs `assembly_root`'s dead Axis-skip block (an
  empty-bodied `if`) was dropped (behavior-identical). (transform-aware-readers, 0.6.0.1)

- **[P1] Path traversal in module import resolution** — `import` is now sandboxed to the
  project root (`crates/datum-core/src/module.rs`): a resolved canonical path that is not a
  descendant of the entry module's parent directory, an absolute path, or a symlink out of
  the tree is rejected with the new localized `E0389`. Sibling/subdir imports still work.
- **[P2] `emit` does not control what gets exported** — each `emit` records the deliverable's
  `ShapeId` (`crates/datum-core/src/eval.rs`); `datum build -o` exports the EMITTED shape via
  `geom::lower_shape_to`, not the design's last unconsumed shape. A trailing shape after the
  `emit` no longer hijacks the export; multiple emits + one `-o` is a usage error (exit 2).
- **[P2] Indeterminate obligation = `ExitCode::SUCCESS`** — `datum verify` / `datum build`
  now exit with a distinct code `3` for any `Indeterminate` obligation result, including the
  no-OCCT path (`crates/datum-cli/src/main.rs`). `0` = measured + passed, `1` = measured
  hard-FAIL / rejected, `2` = usage / I/O, `3` = unmeasured.

## Deferred from the `cut` builtin (eng-review 2026-06-26, branch hlvs-apps/cabinet-hinge-mount)

- **[P3] `sphere(diameter)` primitive for an ideal round detent**
  **Priority:** P3
  The cabinet-hinge mount's slide-in detent is currently a `chamfer`ed small cylinder
  `union`'d onto the channel floor (a frustum bump that rides over). A true round dome
  rides over more smoothly but needs a `sphere`/hemisphere primitive — `revolve` only
  revolves a rectangle (disc/washer, never a dome). Defer: the chamfered-cylinder detent
  is functionally adequate.
  _Fix: add `sphere(d: Length) -> Solid` (`BRepPrimAPI_MakeSphere`, one shim include) on
  the same 7-step vertical-slice pattern as box/revolve._
  _Source: `cut` extension eng-review (NOT-in-scope)._

- **[P3] DFM min-wall does not check `cut` walls / channel lips**
  **Priority:** P3
  `dfm.rs`'s `E0500` min-wall check fires only on `bore_hole(cylinder(...))`. A `cut`
  that leaves a wall/lip thinner than the process `min_wall` (e.g. a 3mm channel lip under
  `fdm` 1.2mm is fine, but a thinner one is not caught) ships unflagged. This is the
  roadmap's "F (DFM)" follow-on, now that real subtractive geometry exists.
  _Fix: extend the DFM measure to `Cut` results (min remaining wall between the cut tool
  and the base boundary), reusing the backend measurement path._
  _Source: `cut` extension eng-review (NOT-in-scope)._

- **[DONE] No selective chamfer/fillet on the edges of a post-boolean (cut/union) solid** —
  resolved by the REGION-SELECTED `fillet_in(solid, r, region)` / `chamfer_in(solid, d, region)`
  builtins: they round/bevel exactly the sharp edges lying entirely inside-or-on a `region` solid
  (containment per region solid: samples + exact boundary crossings; tangent-chain escape and
  kernel-declined seeds refused as `E0483`), so a
  finished, multiply-cut part's hole rims / channel mouth can be treated after the cuts. The
  tag-tracking fix below (edge identity through booleans) remains a possible future refinement but
  is no longer blocking. Every E0483/E0430/E0433 now names the edges (midpoint + length) and, for a
  kernel failure, the failing tangent chain(s) / corner (2026-11-10).
  _Known limitation (not planned):_ `BRepFilletAPI_MakeFillet` always rounds a whole tangent chain;
  the public API has no way to END a round at an interior vertex of a chain (only whole-contour
  removal or variable radius > 0), so a region covering part of a rounded-end slot's mouth stays an
  `E0483` (cover the whole loop). A sequential per-chain retry was considered and rejected in review:
  it would not fix a single-chain failure, and its corner geometry would depend on the order.
  Original entry:
  **Priority:** P2 (was)
  `chamfer(solid, d)` / `fillet(solid, d)` are ALL-edges only, and on a finished part
  (many cuts) the all-edges op fails at ANY size (`E0433`) because cut/lip-retract slivers
  leave un-chamferable edges. The SELECTIVE `chamfer_edges`/`fillet_edges` only resolve
  `.edge_*` tags / `edge_between` on a PRIMITIVE `box` (Phase 2), NOT on a cut/union
  result. So you cannot chamfer e.g. the screw-hole rims (a lead-in) or the channel mouth
  of a real part — only the outer block edges, by chamfering BEFORE the cuts (which is the
  workaround used in `examples/cabinet_hinge_mount.datum`).
  _Fix: extend the deterministic `.edge_*` / `edge_between` tag resolution to post-boolean
  solids — track edges through `cut`/`union`/`loft` via the construction history (the same
  canonical, OCCT-version-stable rule the box tags use) so `chamfer_edges`/`fillet_edges`
  can select specific edges of a finished part. This is the missing-feature the
  cabinet-hinge mount hit twice (couldn't bevel hole rims or the channel)._
  _Source: cabinet-hinge-mount — user-requested; the edges are a real ergonomic gap._

- **[DONE] `datum draw` needs a SECTION (cut-plane) view** — shipped as
  `datum draw --section <axis>=<offset>` (repeatable, ≤ 8): each section is the part cut by an
  axis-aligned plane, seen face-on, cut faces hatched (45°, even-odd), visible edges via the same
  HLR path, byte-deterministic in svg/pdf/png; a plane outside the part / on a face / through a gap
  is `E0484`. Still open: dimensioning the section, non-axis-aligned (datum) planes, cutting-plane
  indicator lines on the standard views, shaded (`--color`) sections. Original entry:
  **Priority:** P2 (was)
  `datum draw` renders four fixed *outside* views (top/front/right/iso). Internal
  features — a slide-channel undercut, a captured cavity, a counterbore floor — are
  invisible or ambiguous in all of them. Designing the cabinet-hinge mount blind to its
  own cross-section cost ~15 round-trips: I could not see that the lips/undercut were or
  weren't forming, so I guessed. (Workaround used: `cut` the part with a knife box and
  read the exposed face — but that's manual and fragile.)
  _Fix: add `datum draw --section <plane>` (e.g. `--section x=30` or a named datum plane):
  clip the solid against the plane before HLR projection, render the cut face hatched, and
  dimension it. This is the Phase-2 section item already noted in the drawing TODO; promote
  it — internal-feature verification is a prerequisite for AI one-shotting real parts._
  _Source: cabinet-hinge-mount design marathon (designing-blind was the #2 time sink)._

- **[RESOLVED] No-op `cut` is now a hard error (`E0468`)**
  A no-op `cut` (the tool removes no material — a mis-positioned cutter, or a compound
  operand OCCT silently no-ops on) is now the **hard error `E0468`**, not a collected
  warning. This makes it a real compiler gate (the no-silent-failures invariant), so no
  lowering-time warnings channel is needed — the `Lowerer.warnings` sink was removed.

## Deferred from the configure dims/viewer/derived-params eng-review (2026-07-02, branch hlvs-apps/cabinet-hinge-mount)

- **[P3] The plans of `configure --render` cannot prefer the *visible* instance of a reused arg**
  **Priority:** P3
  `one_per_argument` (datum-cli `plan_view.rs`) dedupes one drawn dimension per arg name by
  "longest projected segment, deterministic tie-break". When an arg is reused verbatim on
  several primitives (`screw_d` on 8 pilot cylinders AND 8 countersink cone bases — all
  ties), the pick is arbitrary-but-deterministic, and can label a feature that is hidden
  in that view. Choosing the *visible* instance needs per-view visibility data (HLR
  visible/hidden classification per anchor) that the layout layer doesn't have. Related:
  dims anchored on cut TOOLS inherit the tool's overshoot extents (e.g. `chan_len + 1mm`)
  — same future fix: snap witness endpoints to visible projected edges.
  _Fix: thread the HLR visible-segment set into `one_per_argument`'s ranking (prefer instances
  whose projected anchors lie on visible edges), or snap dim endpoints to the nearest
  visible edge within tolerance._
  _Source: dims/viewer/derived-params eng-review (outside-voice V8, NOT-in-scope)._

## Deferred from the configure ship pre-landing review (2026-07-06, branch hlvs-apps/cabinet-hinge-mount)

- **[DONE] [P2] `datum configure` bypasses the module loader (single-file only)**
  **Priority:** P2
  _Done (FIX-3, gap G3): `run_configure` loads through `module::load`, resolves
  `--fn alias::name` / a qualified emit target, writes the one `import` the wrapper needs, and
  compile-checks the wrapper as a real sibling (`pipeline::compile_path_with_sibling`)._
  `run_configure` reads the input with `std::fs::read_to_string` and parses only that
  text, then compile-checks the wrapper by concatenating `src + wrapper`. So a part that
  lives in a multi-file module DIRECTORY (Go-style, siblings + `import`) is rejected as an
  I/O error, and `main.datum` in such a module loses its sibling functions — the advertised
  private-sibling flow only works for a single self-contained `.datum` file. It also skips
  the loader's deterministic flattening/sandbox checks.
  _Fix: route `configure` through `pipeline::compile_path` / the module loader like `build`
  and `check`, then run arg discovery on the flattened program; drop the `src + wrapper`
  string concat in favor of adding the wrapper as a sibling in the loaded module._
  _Source: configure ship review (codex #2, INVESTIGATE) — NOT-in-scope for this ship._

- **[P3] `cut` no-op tolerance (E0468) scales its false-positive with base volume**
  **Priority:** P3
  `lower_cut`'s no-op guard is `tol = NOOP_ABS.max(vb.abs() * NOOP_REL)` with
  `NOOP_REL = 1e-6`. On a very large base the relative term dominates: a 1 m³ base
  (1e9 mm³) gives `tol = 1000 mm³`, so a real Ø10×10 mm hole (~785 mm³) is wrongly
  rejected as "removed no material" (E0468). Datum parts are mm-scale today so this is
  latent, but the threshold should track the tool's expected removed volume, not the
  base's.
  _Fix: drop the relative term, or compute the no-op tolerance from the tool's bounding
  volume rather than the base's; keep `NOOP_ABS` as the kernel-noise floor._
  _Source: configure ship review (adversarial, INVESTIGATE) — NOT-in-scope for this ship._

- **[P3] `union` pairwise-`fuse` on coincident/face-mated members**
  **Priority:** P3
  `lower_union` now pairwise-`fuse`s its members (so `union` is one cuttable solid).
  Disjoint members return a compound (fine), but truly tangent / coincident-face stacks
  now route through `BRepAlgoAPI_Fuse`, which can fail where the old compound never did.
  The fuse boundary is now hardened (this ship) so a failure surfaces as a clean error
  rather than a fault or a null shape — but a face-mated union that *should* succeed may
  still need a healed/glued fuse. Not exercised by the current tests (all unions are
  disjoint).
  _Fix: add a coincident-face union OCCT test; if it fails, glue/heal before the fuse
  (`BRepAlgoAPI_Fuse::SetGlue` / a sew pass) for face-mated members._
  _Source: configure ship review (adversarial, INVESTIGATE) — NOT-in-scope for this ship._

## Deferred from FIX-1 (profiles / trig / mirror / intersect / cut_opt / single-file import, 2026-11)

- **[P3] Inverse trig and `Length²` math**
  **Priority:** P3
  `sin`/`cos`/`tan`/`atan2`/`sqrt` shipped (E0485). There is no `asin`/`acos`/`atan(ratio)` and no
  `hypot`/`sqrt` of a `Length` (datum has no `Length²` dimension), so a diagonal is written
  `side * sqrt(2)` or `atan2` + `cos`. _Fix: add the inverse functions to `units::MATH_BUILTINS`
  (domain `|x| ≤ 1` → E0485) and a `hypot(Length, Length) -> Length` builtin._
- **[P3] Per-corner `fillet_profile` on an offset/fillet result**
  **Priority:** P3
  Per-corner radii need a corner-addressable base (`polygon_profile`/`rect_profile`/
  `regular_profile`); on an `offset_profile`/`fillet_profile` result only a uniform radius is
  accepted (E0488), because the kernel's vertex order is not an authored order. _Fix: carry the
  authored corner ids through the offset (the convex corners become arcs, the concave ones keep
  their index) so a list can address them._
- **[P3] `W0491` is not surfaced by every consumer**
  **Priority:** P3
  `build -o`, `draw` and `verify` (when it has obligations) print a no-op `cut_opt`'s W0491;
  `robot-plan`, `assembly` and `configure --render` lower through the warning-dropping entry points
  (the geometry is the intended base, so nothing is wrong — but the author is not told).
  _Fix: switch those callers to `geom::lower_shape_to_with_warnings` and render the warnings._

## Deferred from FIX-3 (located-assembly phase-2 gaps, 2026-11-10)

- **[P3] Two-segment (dog-leg) withdrawal for nested parts**
  **Priority:** P3
  `panel_mount(hole, part, nut)` now models a panel nut without making it a member (placed,
  exported, collision-checked, excluded from the insertion sweep — it is threaded on from behind),
  which covers a panel socket's nut. A part that really is a separate member and only leaves along an
  L-shaped path (sideways out of a window, then up out of a well) is still reported trapped: the
  insertion search is straight-line per part.
  _Fix: allow a 2-segment withdrawal (axis A to a clearance point, then axis B) in
  `insertion.rs`'s located search, with both sweeps collision-checked._
  _Source: phase-2 gap G4 (stretch goal, not done)._

- **[P3] Panel-nut collision coverage**
  **Priority:** P3
  A `panel_mount(hole, part, nut)` nut is measured against every MEMBER except its own part. It
  is not measured against other panel nuts or bolted fastener envelopes, and nothing proves the
  part's body actually reaches through the nut (a too-short body passes, because the nut–part
  overlap is skipped as thread engagement).
  _Fix: add nut–nut / nut–fastener rows in `assembly_collision::check_panel_nuts`; flag a nut with
  NO overlap with its own part (or no body inside its bore) as INDETERMINATE._
  _Source: FIX-3 post-implementation review._

## Retained joints / FEM / kinematics (deferred, 2026-11-24, eng-review on design-hand-cranked-conveyor-belt)

### Remove the remaining Gmsh meshing dependency

**What:** Replace the Gmsh shared library once a mesher can reproduce datum's Tet10 sizing,
curvature refinement and structural test results.

**Why:** The structural solve now runs in Rust using FieldCraft, with optional cuDSS acceleration.
Meshing still requires a separately installed native library.

**Context:** The Gmsh-free FieldCraft trial meshed a split contact assembly but failed its existing
safety-factor regression. The socket-link trial exceeded its deadline. Keep these cases alongside
the analytical beam tests when qualifying a replacement.
[Mesher trials](artifacts/fem-validation/mesher-feasibility.txt)

**Effort:** L
**Priority:** P4
**Depends on:** W4 (`datum-fem` crate and its benchmark tests)

### Discharge FEM obligations in every build once it is fast

**What:** Make `datum build` / `datum verify` discharge FEM obligations by default, not only `datum simulate` and `--fem`.

**Why:** A plain green build would then mean the stress checks passed too, with no flag to remember.

**Context:** For speed, FEM is simulate-only for now: a plain build/verify of a design with FEM obligations exits 3 "FEM obligations not run". Flip the default once the content-addressed FEM cache exists and the timings measured in REPORT.md / the simulate table show uncached cases are comfortably fast (aim ≤ 60 s uncached, ≤ 1 s cached). Cons: slower builds when the cache misses. User: "when its fast enough later we can have it everywhere".

**Effort:** S
**Priority:** P3
**Depends on:** W4 FEM + the FEM result cache

### Mechanism animation and stress plots

**What:** Render the ride/kinematic simulation as an animation (frame sequence, GIF or MP4) and FEM results as colour stress plots, beyond the VTU export.

**Why:** Seeing the chain run and the stress hot spots builds trust before printing, without opening ParaView.

**Context:** W6 produces per-phase link poses and W4 writes VTU. Reuse the shaded offscreen renderer behind `datum draw --color` to render one frame per phase. These are per-machine GPU renders and not byte-deterministic, so keep them out of golden tests. The user ranked the visual side as the least important part of simulation.

**Effort:** M
**Priority:** P3
**Depends on:** W4 (VTU results), W6 (ride poses)

### Slicer-exact print structure for FEM

**What:** Model the real printed structure in FEM: infill pattern geometry, perimeter paths and layer bonding, from datum's own slicing or from slicer output.

**Why:** The approximate two-zone model (a solid shell over a core with infill-scaled stiffness, plus a layer-normal Z-strength check) can misjudge thin or bending-loaded parts.

**Context:** W4 ships the two-zone approximation driven by `process fdm { infill, perimeters, ... }`. Before investing, compare it against printed test coupons. Cons: very large effort; datum would have to own or drive slicing and use toolpath-anisotropic materials. User: "not outright practiable right now".

**Effort:** XL
**Priority:** P4
**Depends on:** W4 FEM; measured test-coupon results

### A positively latched lock collar (twist-lock / print-in-place)

**What:** Give `snap_locked` / `peg_joint` a collar that cannot leave its lock without a deliberate unlatching motion: a twist-lock (a bayonet quarter-turn into a pocket behind the stop ledges), or a collar printed in place on the socket and freed by breakaway tabs.

**Why:** Today's collar is held in its lock by an elastic detent (≥ 1.5 N proven against a brushing part) plus the friction-walk proof under load. That is enough for the conveyor, but it is not a positive latch: a deliberate ≈ 2 N push still unlocks it.

**Context:** W5c review (2026-11-25). A loose collar parked from ABOVE must cross every latch both ways, so this architecture cannot have a rigid up-and-down latch. A twist-lock needs the stop ledges to become a helical pocket, and a proof that the twist cannot back out under the fingers' radial push and friction. Print-in-place needs the joint's export to emit the receiver and its parked collar as one print, plus breakaway tabs and a proof that the tabs break below `max_insert`. Accepted as a documented limitation for B11.

**Effort:** M
**Priority:** P3
**Depends on:** W5c (`joint_lock.rs`)

### A parking detent for the lock collar

**What:** Hold a PARKED collar on its flange (a light detent), so it cannot slide up and brace the fingers while the ball snaps in.

**Why:** The parked collar is proven clear of the spreading fingers (0.02 mm worst case), but only gravity keeps it parked. It can slide ≈ 18 mm up to the bumps, so the assembly procedure must keep the link upright.

**Context:** W5c review. A bump that low on a pawl is (L / s)³ ≈ 30× stiffer than the lock bump, so a printable interference is far below the ±0.2 mm tolerance; a press ring on the flange fails the same way against the stiff collar. Candidates: a flexible tab on the flange, or a collar with its own small flexure. Accepted as a documented limitation (procedure: keep the link upright while the collar is parked).

**Effort:** S–M
**Priority:** P3
**Depends on:** W5c (`joint_lock.rs`)

### More than one `ride` per design (`E0761`)

**What:** Allow several `ride(...)` chains in one design (two conveyors on one frame, a chain
next to a timing belt).

**Why:** A second `ride` is `E0761` today, so a machine with two chains must be split into
separate designs, and nothing checks the two chains against each other.

**Context:** The motion check moves one chain at a time; a second ride would see the first
chain's links as fixed structure (and vice versa). Needs per-ride closure (each its own
tensioner), a combined circulation (the chains' phases are independent unless geared together:
clearance between them over the product of both phases, or over a common period when they are
coupled), and an assembly order between the chains (each assembled open, one closed before the
other is threaded).

**Effort:** M–L
**Priority:** P3
**Depends on:** W6 (`ride_motion.rs`, `ride_assembly.rs`)

### Rides of open (non-closed) chains

**What:** A `ride` over an OPEN path: a chain with two free ends (a cable carrier / drag chain,
a chain hoist, a run of links pushed along a rail), not only a `closed_point_path`.

**Why:** An open path is `E0750` today (`` a ride's chain is a closed loop ``), so these
mechanisms cannot be placed or motion-checked by a ride.

**Context:** The ride solve chord-walks the joints from the phase and closes the loop by solving
the tensioner travel; an open chain has no closure but needs its ends stated (an anchored end, a
driven end, a hanging end) and a STROKE (a phase range) instead of a circulation period. The
open-chain walk already exists for threading (W6b `thread_from`: the open chain pulled along the
path) and can be reused for placement and the motion check.

**Effort:** M
**Priority:** P3
**Depends on:** W6 / W6b (`route.rs`, `ride_motion.rs`)

### Hinge play in a ride's joint operating set

**What:** Make a `hinge_joint`'s own proofs (free motion, retention) cover the off-axis bend the
ride motion check already lets a hinge chain use — its pin's play,
`atan((bore − pin − 2·tol) / length)` — and clearance-check neighbouring hinge links against each
other over that play.

**Why:** Today the hinge proofs cover the turn about the pin axis only, and neighbouring links are
left to the joint proofs, so a hinge chain whose axes are not perpendicular to the track's plane
(a twisted or climbing path) is not fully proven. Documented limitation (LANGUAGE.md §9.4
*Limits*): keep hinge chains planar.

**Context:** The peg is the model: its fit play (`W0725`) IS its operating set for every proof
(free motion, collar and body clearances). Do the same for the hinge — sweep the pin-play tilt
envelope in the free-motion and retention proofs, and add the link-pair clearance over it.

**Effort:** M
**Priority:** P3
**Depends on:** W5 (`hinge_joint` proofs), W6 (ride motion check)

### A tighter `peg_joint` fit play (sector-shaped key fins)

**What:** Shape the peg's three key fins as SECTORS that follow their wedge-shaped key slots
(a constant angular clearance) instead of flat radial plates as thick as the slot's narrowest
width.

**Why:** In a slot that widens with the radius, a flat fin's clearance grows outward, so at
worst-case tolerances the peg rocks by ≈ 5° of tilt and twist (`W0725`) — a paddle on a chain
link visibly wobbles. A sector fin keeps the close fit at every radius and should roughly halve
the play.

**Context:** `joint_lock.rs` sizes the fin (`LockDims::fin`, `LockDims::play`: the loosest slot
at its innermost bearing radius). The play is the peg's operating set for every proof, so a
smaller play also eases the collar and body clearances; recheck the fin's reach to the collar's
bore (`fin_reach`) and the slot's printability. Accepted as a documented limitation for the
conveyor (peg ≈ 5° play).

**Effort:** S–M
**Priority:** P3
**Depends on:** W5c (`joint_lock.rs`)

### Measure cold assembly on the complete conveyor after its entry is clear

On `conv/w7b-conveyor` at `b1ff075`, the track notch misses one segment and the
idler cap has a zero-width extension. Even with both corrected in a scratch copy,
link 60 hits track segment 1 during entry, before the pull starts. Once the hardware
clears entry, time a cold and warm `datum assembly` on that design. Profile the
remaining nearby idler-to-link circulation checks separately from the pull.
The 72-link enclosed test track passes both checks. **Priority:** P2.

### Test wheel symmetry spatially

The circulation and threading checks compare a wheel part's volume with its overlap after
a tooth rotation. A narrow protrusion can fall within the volume tolerance yet extend far
enough to hit a link. Bound the spatial difference between the two poses and add a regression
with a thin protrusion. **Priority:** P3.

### Stream the complete circulation for asymmetric wheel parts

When the turning envelope cannot certify clearance, the real wheel part needs a full lap.
The full-lap partition caps refinement at 20,000 samples. Stream certified intervals in
chunks as the threading check does, so a long chain can finish the proof with bounded
memory. **Priority:** P3.

### The socket link's FEM test is `#[ignore]`d for its run time (≈ 8.5 min)

**What:** Un-ignore `a_locked_socket_links_joint_tension_fem_is_measured` (`cli_simulate`): the
Ø18 locked socket link under `joint_tension(…, 40N, 2mm)`.

**Why:** It CONVERGES now (`datum-fem`'s curvature refinement: 12 elements per turn on small
curved faces, floor h / 4, scaled with the gate's 0.6 h step): settled, max von Mises 28.49 MPa,
safety factor 1.461 layer-shear, 80 738 + 241 154 tets — it was `W0802` (+10.7 % on the 1.4 mm
foot fillet, 48 405 + 129 702 tets, 217 s). The historical CalculiX debug run took ≈ 506 s, including ≈ 350 s in its refined SPOOLES solve.

**Context:** The FieldCraft release test passes on CPU and CUDA. It is still explicitly ignored
in the default suite. Evaluate a smaller fixture or a separate release-profile FEM test lane.

**Effort:** S (smaller fixture) / M (solver)
**Priority:** P3
**Depends on:** W5c (`joint_lock.rs`), W7a (`joint_tension`)

## Mechanism assemblies, inspect and caches (deferred from the 0.13.0.0 pre-landing review, 2026-11-29)

### Obligations with an upper-bound clearance or a lower-bound interference at every screw angle
**What:** `clearance <= x`, `interference >= v` and `==` obligations are still measured on the real parts with screwed parts at their modeled angle (`discharge.rs`).
**Why:** The final angle of a screwed part is not controlled, so such a bound can hold at the modeled angle only.
**Context:** 0.13.0.0 reads `interference(x) <= v` and screw-pair obligations on turn envelopes (the engaged thread exempt); the opposite bounds were left.
**Effort:** M
**Priority:** P3
**Depends on:** None

### Per-face mesh deviation for the collision judge
**What:** Carry a deviation bound per face (or triangle) with each collision mesh instead of one worst-face figure.
**Why:** Since the sound Apart / estimate rules of 0.13.0.0, a flat contact of a part with any curved face goes to the kernel; the owner's machine went from 1:27 to 2:31 for `datum assembly`. On a curved face the deviation is still the larger of BRepMesh's figure and four surface samples per triangle (`shim.cpp` ~8892), which is not a proven bound: a gap of a few micrometres there can read as Apart. A per-face bound should be a real one (an exact chord bound from the curvature of cylinders, cones, spheres and tori; a safety factor or the kernel for B-spline faces).
**Context:** Needs an FFI change (`shim.h`, `datum-occt/src/lib.rs`); planar faces already get a proven bound (`perf(occt): a planar face's collision-mesh deviation is proven`).
**Effort:** L
**Priority:** P3
**Depends on:** None

### Smaller soundness and robustness items from the review
**What:** (1) `collide.rs` ~1445: `MAX_CROSSINGS` truncation can credit a whole contained volume; ~252: NaN on an axis-aligned ray on a box plane reports a miss; ~1626: a wholly contained sliver component is not in the overlap bound. (2) `mechanism.rs` ~134: a signature's `d:` overrides the measured bore. (3) `insertion.rs` ~3495: the exhaustive reference search ignores `hole_cut` and L-paths; the test-only `solve_order_with_unseeded_trials` hook exists only for a test. (4) `accessibility.rs` ~521: panel nuts are not scanned as tool obstructions; the W0771 fold for fastener access has no test. (5) `motion_check.rs` ~1198: the capped-interval INDETERMINATE path has no end-to-end test. (6) W0786 and the rest-gap re-measure on the check view have no test.
**Why:** Each can make a verdict, a test or a report less exact in an edge case; none was found to affect a real design.
**Context:** Deferred from the 0.13.0.0 reviews (native adversarial, pass-4 readers, the final targeted reader).
**Effort:** M
**Priority:** P3
**Depends on:** None

### datum inspect and the OCCT shim: remaining edge cases
**What:** A hollow externally threaded part reads "thread: none"; 7-11-start right-hand threads read left-hand; the `--section` E0792 path is untested; inspect drops loose faces; a BRepExtrema non-convergence makes a measurement INDETERMINATE; non-copy STEP products may share a name.
**Why:** Wrong or missing measurements / reports in rare inputs.
**Context:** Deferred from the 0.13.0.0 reviews.
**Effort:** M
**Priority:** P3
**Depends on:** None

### Geometry cache housekeeping
**What:** Evict temporary files a killed process left behind, avoid rescanning the whole cache directory on every store, and remove old flat-layout entries from before `datum-geom-cache-v1/`; an edit to `fem.rs` still recompiles the C++ shim (FEM hash).
**Why:** The cache can grow past its cap with orphans; build-time cost.
**Context:** The cache moved into its own subdirectory in 0.13.0.0.
**Effort:** S
**Priority:** P4
**Depends on:** None

### Follow-ups from the last 0.13.0.0 fix round
**What:** (1) A printed screw's engagement bound is traced from the hole part's construction: a hole part built by a sweep, import, pattern or mirror keeps `min(length, depth)`, and a slot cut through the thread is not seen; a kernel proof belongs in `assembly_collision.rs`. (2) A rail whose locators sit off the groove axis (the formwork's motor rail, 17 mm above its T-slot), or a T-slot whose neck fails the 16-ray rule, cannot be measured, so its closed-end stop is INDETERMINATE; measure grooves directly. (3) `named_tree` past 200,000 nodes collapses the rest of a union into one named leaf without a note. (4) The STEP instance pre-count does not see MAPPED_ITEM nesting inside one product (only the walk budget bounds it); the macOS render path is untested on macOS; a write through a symlink names the link in the STEP header. (5) `datum export` skips a standalone reference without a note line, and E0509's wording is wrong when a mechanism's only emitted deliverable is a reference. (6) The ISO 261 table lacks the fine-pitch-only sizes (M25, M26, M28, M32, M35, M38, M40, M50, M55, M58, M62); `--help` for `export` and `inspect` does not mention the new behavior. (7) The motion line's "clear at every sample" count is always 0 now (every interval is certified or INDETERMINATE); drop it from `print_motion` (`datum-cli/src/main.rs`). The midpoint travel bound assumes the samples resolve the motion (a body reversing twice within half an interval could escape).
**Why:** Each is a limit of a fix that landed in 0.13.0.0; none changes a verdict on the owner's designs beyond the motor rail's INDETERMINATE.
**Context:** Round-7 fix agents (2026-11-29).
**Effort:** M
**Priority:** P3
**Depends on:** None

### STL body split and multi-pose export: edge cases left by the last fixes
**What:** (1) `inspect.rs` ~1518: the STL split welds corners within 1e-6 and drops zero-area facets "as the kernel does", but OCCT 7.9.2's STL reader merges only exactly equal nodes — weld exactly, or make the kernel sew to match; (2) ~1776: one undecided box-nested pair fails the whole split (the file is then measured as one body) — treat it as not contained and note it; (3) ~1743: closedness ignores zero-area filler facets at T-junctions, so such a hollow part reads as 2 bodies; (4) ~1794: a negatively wound component with no container can host a "cavity". (5) `part_export.rs` ~102: two machines that differ only in an undigested print (a `pocket_to_fit` clearance) are matched as two poses of one machine and under-counted — compare undigested prints by a structural fingerprint.
**Why:** Wrong body lists / print counts in rare inputs.
**Context:** Found by the fix-check of the last two regression fixes in 0.13.0.0.
**Effort:** S
**Priority:** P2
**Depends on:** None

## Parametric Fusion export (deferred from the 0.15.0.0 pre-landing review, 2026-11-30)

### Two exports into the same output directory at once
**What:** Serialize `datum export --target fusion` runs that write the same `<stem>` into one `-o` directory (a lock file next to the staged commit in `crates/datum-cli/src/part_export.rs` ~825).
**Why:** Two concurrent runs can interleave their staged renames and stale-file cleanup, leaving a main script from one export beside data scripts of the other. The data scripts now carry the export identity, so the build script refuses such a mix, but the files on disk are still mixed.
**Context:** Raised by the outside voice in both review rounds; deferred as a rare manual-use case.
**Effort:** S
**Priority:** P3
**Depends on:** None

### Load the source once per export
**What:** `crates/datum-param/src/export.rs` (~125) recompiles the `.datum` file from disk for the binding check, every perturbation step, `moved_plans` and each re-freeze; the CLI loads it separately too. Load the module once and pass the loaded program on.
**Why:** A file saved mid-export (editor autosave) can make the report and moved poses describe another program than the one written; it is also redundant compile time.
**Context:** Red Team, review round 1.
**Effort:** M
**Priority:** P3
**Depends on:** None

### Exporter cost on large frozen designs
**What:** Memoize `arena.reads(e)` per expression in `crates/datum-param/src/lower/cx.rs` (~484) and walk occurrences once into a map in the writer's `header` (`writer.rs` ~1812).
**Why:** Both are quadratic and run after evaluation, outside the fuel limit; a design with many tracked numbers and frozen gears can stall the export.
**Context:** Native adversarial reader, review round 1.
**Effort:** S
**Priority:** P3
**Depends on:** None

### Smaller export edge cases from the review
**What:** (1) `component_of_site` (`crates/datum-param/src/export.rs` ~299) splits a site on the first `/`, so a component name containing `/` maps wrongly (E0922 instead of a freeze). (2) No geometric replay of the lowered ParamModel at export time: E0924 and the new geometry build gate prove datum's side, but a lowering bug on a design the goldens do not cover still writes a wrong Fusion model (the OCCT replay runs in CI only). (3) Changing a parameter in Fusion's own dialog is not checked against datum's conditions until the parameters script runs. (4) `cargo check -p datum-cli --no-default-features` fails (`file_size` missing in `main.rs`); check whether main has the same failure.
**Why:** Each can give a wrong or missing result in an edge case; none was found on a real design.
**Context:** Review rounds 1 and 2 of the 0.15.0.0 ship.
**Effort:** M
**Priority:** P3
**Depends on:** None

### Editable Fusion Coil for round-wire compression springs

Add an editable Fusion Coil feature for round-wire compression springs after Phase 1. The initial
export supplies a frozen exact B-rep at the selected pose. Require geometric parity with datum’s
closed and ground coil before exposing editable spring parameters.
[Flexible parts design](docs/design/flexible-parts-springs.md#5-geometry-manufacturing-list-and-exports).
