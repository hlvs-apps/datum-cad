# datum cad

> **Early, work in progress.** The language, the commands and the output formats can still change.

**A compiler-style CAD DSL.** Geometry is described as deterministic source code
in a small, C/Rust-flavored language. A real compiler front end **parses,
type-checks composition, and statically *rejects* malformed designs with
localized errors** — the way `rustc` rejects code that won't compile — before any
geometry is built.

This repository contains the **complete M0→M12 pipeline**:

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

Real artifacts: `artifacts/bushing.stl`, `artifacts/gear_pair.step`

---

Laser-cut parts use `process laser_cut { kerf: 0.16mm };`. To try it,
run `cargo run -p datum-cli -- export examples/laser_plate_stack.datum -o parts`.
Each plate gets a millimetre-scale SVG and DXF with compensated cut paths.
[Laser cutting and plate assemblies](LANGUAGE.md#laser-cut-sheet-parts)

## Quick start

```sh
# Build a clean parametric solid and export STL (add .step for STEP):
cargo run -p datum-cli -- build examples/bushing.datum -o /tmp/bushing.stl

# Build a meshing pair of REAL involute gears (a directory module) and export it:
cargo run -p datum-cli -- build examples/gear_pair -o /tmp/gear_pair.stl

# Build a helical gear (involute teeth cut along a helix):
cargo run -p datum-cli -- build examples/helical_gear.datum -o /tmp/helical.stl

# Generate assembly instructions for a bolted assembly:
cargo run -p datum-cli -- assembly examples/bolted_assembly

# Rejected at compile time: mismatched gear modules / H7/H7 fit class (two holes):
cargo run -p datum-cli -- check examples/bad_module.datum
cargo run -p datum-cli -- check examples/bad_fit.datum

# Try a part's arguments in the browser (Save writes tuned.gen.datum, Ctrl+C ends it):
mkdir -p /tmp/hinge && cp examples/cabinet_hinge_mount.datum /tmp/hinge/
cargo run -p datum-cli -- configure /tmp/hinge/cabinet_hinge_mount.datum -o /tmp/hinge/tuned.gen.datum

# Run all tests:
cargo test
```

> A **module is a directory** of `.datum` files that share one scope (the Go
> package model). You may pass either the directory (`examples/gear_pair`) or its
> entry file (`examples/gear_pair/main.datum`) — both load the whole module, so
> sibling files see each other with no `import`. Single-file examples
> (`examples/bushing.datum`) are self-contained modules passed as the file.

### The viewer

`datum` contains a 3D viewer that runs in the browser, for working on a design together with an
AI agent. You click a part, a bore or a single face, write "make this 2 mm bigger", and the agent
gets your words together with the source line that made what you clicked. It edits the source,
builds again, and the page shows the result. You can also hide parts, cut the model open,
measure exactly, from any point to any other, pull an assembly apart and watch how it is put
together. The viewer never changes source itself.

**Parameters**, next to **Parts**, lists the numbers of the design: those of its contexts, and what
its parts are called with. Drag one or type another value, and the model follows: already while you
drag if the faster of the last two builds took no longer than 2 seconds, otherwise when you let go or
hold still. Below each number stands where the source sets it. The values are only on the screen, and
the bar says "values not in the source". **Send to agent** hands those you changed to the agent, which
writes them there.

| To | Mouse | Touchpad |
| --- | --- | --- |
| turn the model freely, as in Rhino: about the axes of the screen, around the middle of the picture. It can be tilted and turned upside down | drag with the right button | two fingers pressed and dragged |
| turn it as in Fusion: around the point under the pointer, and Z stays up. A tilted model stands up again | Shift and drag with the right button (not in Firefox, which opens its own menu then) | Shift and two fingers |
| move it | drag with the middle button, or Shift and drag | two fingers |
| zoom to the pointer | wheel | pinch |
| move the cut (S opens one) | drag its arrow, with Shift finely | the same |
| go one step back (deselect, stop measuring, put a dragged cut back) | Esc or Backspace | the same |
| fill the screen | the button with the two arrows, or Shift + F | the same |
| see the model only, without panels and bars | the button beside it, or O | the same |
| show or hide the parts, the details | P, D | the same |

Otherwise dragging with the left button alone does nothing.

After F, a standard view or a zoom to a part, the middle that the right button turns around is the
middle of what was framed. It stays the same point while you only turn. Once you have moved or
zoomed, it is what lies in the middle of the picture then.

**On a phone or a tablet** (open the same link; `--bind`, see [AGENTS.md → Viewer](AGENTS.md#viewer))
everything one can touch is as large as a fingertip:

| To | Fingers |
| --- | --- |
| turn the model around the point under the finger | one finger |
| move it and zoom | two fingers |
| select | tap; hold for one more ("align this with that"); tap beside the model for nothing |
| zoom to a part | tap it twice |
| hide a part, show only it, select it as well | hold its name in the list |
| go one step back while measuring | the button beside the hint |

On a phone held upright the parts and the details lie under the model, one at a time; pull their
edge to make them larger, or down to close them. What does not fit into the bar is behind **⋮**.
Held sideways, or while the keyboard is out, the conversation is folded away behind the arrow before
the message box, which counts the answers you did not read.

Some finer points of measuring still need a keyboard: keeping a direction or an axis, going straight
up from the grid, and switching the snaps off for a moment.

**Measuring** (M) works as `Distance` does in Rhino: click a point, then another one. The line and
its length follow the pointer, and between the two clicks you can turn, move and zoom.

| While measuring | |
| --- | --- |
| the pointer near a corner, an edge, a circle | snaps to it: End, Mid, Center, Quad, Int, Perp, Tan, Edge, each with a switch. Center also from the rim and from the wall of a bore |
| on a face or a cut surface | the point right under the pointer |
| beside the model | the point on the grid. The grid takes the plane that faces you best (or Top, Front, Right, …), and can be put through a point or on a face |
| hold Alt (⌥) | no snapping |
| hold Shift | along X, Y or Z from the last point |
| Tab | keep the direction; a corner far away then gives only the length |
| Ctrl + click (⌘ + click) | start on the grid and go straight up from it; the next click is the height |
| C, A | go on from the last point and add up the lengths; an angle between three points |
| Esc | one step back, then out. The results stay until you remove them |

Every result says whether it is exact, can be copied, and can be added to your message ("make this
10 mm"). **Things** next to **Points** measures between whole faces, edges and parts instead: the
smallest distance, the distance of two axes, the angle of two faces.

**Explode** (E) pulls the parts of an assembly apart, with a slider from together to apart. It works
at once, along the connectors, with the note "Not checked yet"; when datum has found the mounting
order the parts glide to where the checked ways lead and the note goes. If there is no order, or a
part goes in another way than it leaves here, the card says "Not proven" and why. What is put
together before it goes in comes apart around its first part and stays beside it. **Groups** moves
the groups of the source apart first and then opens them. Hidden parts do not count: show only one
group, and only that opens.

**Mounting** (B) plays the mounting step by step, once the order is found: Space plays and pauses,
← and → go one step back and on, and the list jumps to any step. Parts that are not in yet are
hidden, those of the step are marked. What is not mounted (`reference(…)`: the field, a bought
servo) is there from the first step that fixes something to it, else after the last one. The card
says what datum has checked and what it has not. For a design without a proven order there are no
steps; the card names the parts that are stuck, and why.
While parts are away from their places, nothing can be measured or cut. On a phone both are behind
one button.

The page finds out by itself whether you scroll with a wheel or with two fingers. Where it is wrong
(a Magic Mouse is a touchpad to macOS), say so under **View → Scrolling**.

**Model only** gives the whole window to the model. The tools are small and faint until the pointer
comes near; the parts and the details slide in over the model when the pointer rests at the left or
right edge, and can be pinned; what you select is said on a small card; `/` opens a line to write to
the agent, and its answers come as cards. An answer you did not read stays marked at the message
button, and what else was said is behind the dot in the corner. It can be combined with full screen,
in any order.

**Full screen** takes away the bars of the browser and of the system, nothing else. Browsers end it
on Esc. Where they let the page have the key, a short Esc goes one step back and holding it leaves
full screen: Firefox from 151, Safari from 26.4, and Chrome or Edge for pages over https or from the
same computer. In Chrome over plain http, Esc only ends full screen, and the key for a step back is
Backspace. The list of keys in the viewer names the one that works.

Chrome and a page from another machine over plain http (`--bind 0.0.0.0:8123`, see AGENTS.md):

| To | Do this once | Checked |
| --- | --- | --- |
| have Esc work in full screen | enter the page's address (`http://10.0.0.5:8123`) at `chrome://flags/#unsafely-treat-insecure-origin-as-secure` and enable it; Chrome then trusts this one address | Chrome 159 on Linux |
| have a window without any browser bars | start it with `--app=http://10.0.0.5:8123/`, on a Mac `open -na "Google Chrome" --args --app=http://10.0.0.5:8123/`. The system's own full screen (F11, Ctrl + Cmd + F) then shows the viewer alone, and Esc does not end it | Chrome 159 on Linux, not on a Mac |
| have it as an app | ⋮ → Cast, save and share → Install page as app. Over http the window keeps a bar that says "Not secure", unless the address is trusted as above | Chrome 159 on Linux |

In Safari from macOS 14, File → Add to Dock makes such an app (not checked).

The agent starts it. Register it once, then ask the agent to show you a design:

```sh
rustup target add wasm32-unknown-unknown
cargo build --release -p datum-cli
claude mcp add datum -- "$PWD/target/release/datum" mcp     # Claude Code, in this project
codex mcp add datum -- "$PWD/target/release/datum" mcp      # Codex
```

The tools, how your messages reach the agent and what to do when something is wrong:
[AGENTS.md → Viewer](AGENTS.md#viewer). Without an agent, `datum configure` opens the same
viewer to try the arguments of one part, and Save writes them into a file.

### The CLI (`datum`)

Each command takes a `.datum` FILE or a module DIRECTORY (`<PATH>`).

| Command                          | What it does                                                                          |
| -------------------------------- | ------------------------------------------------------------------------------------- |
| `datum check <PATH>`             | Parse, type-check, and check composition. Exit `0` accepted, `1` rejected.        |
| `datum build <PATH> [-o <out>]`  | Full pipeline: compile + OCCT build + obligation discharge. With `-o` it writes STL, STEP, or a cutter SVG or DXF for a single laser-cut plate. With no `-o` it behaves like `check`. Exit `3` if an obligation could not be MEASURED (indeterminate). With a single `emit`, `-o` exports the EMITTED shape; with multiple `emit`s, `-o` is a usage error (exit `2`) — disambiguate. |
| `datum verify <PATH>`            | Compile and discharge obligations against built geometry (no export). Nonzero if any obligation hard-FAILs; exit `3` if any obligation could not be MEASURED (indeterminate). |
| `datum assembly <PATH>`          | Solve the connector graph: assembly instructions, no-loose-parts, collision, fastener tool-accessibility, and a collision-free insertion order (when no part leaves along a mate axis, a bounded search for a path with turns). Exit `1` on a loose/colliding/obstructed part or no insertion order; exit `3` if a collision / accessibility / insertion result could not be MEASURED (indeterminate). |
| `datum optimize <PATH> ...`      | Choose a design parameter (`--var`/`--range`/`--minimize`/`--maximize`) or a material (`--material <g>`) from declared constraints. |
| `datum bom <PATH>`               | Emit a deterministic **bill of materials** of the design's purchasable standard parts and springs — identical parts grouped into counted, sorted line items (`Qty \| Norm \| Designation \| Kind`) with a total. A design with no standard parts prints an empty-BOM line (still exit `0`); exit `1` if rejected at compile time, `2` on a missing file. |
| `datum inspect <PATH>`           | Measure a `.step` / `.stp` / `.stl` file or a design's built deliverables: per-body volume, box, topology; `--section` curves, `--ray` crossings, `--thread` fits (pitch, diameters, matching ISO 68-1 profile) and screw / hole pairs (flank gap, axial play, engagement). See `AGENTS.md`. |
| `datum draw <PATH> -o <out>`     | Engineering drawing as `.svg` / `.pdf` / `.png`: four views with overall dimensions, `--section <axis>=<offset>` for cut views, `--color` for shaded ones. `--color-by part\|feature` (`.png`) instead paints every part or construction step in one flat, named colour and says which is what (`--legend <json>` for data). `--exploded` draws an assembly pulled apart, with numbered balloons, lines to the seats and a part list; `--exploded=groups` moves its groups apart. |
| `datum lookup <PATH> --at x,y,z`  | What lies at a point: the part, the construction step that made the surface, its source line and call chain, the exact surface (`--json` for data). |
| `datum configure <PATH> -o <out.gen.datum>` | Try the arguments of a part function in the browser and save them as a wrapper function. `--headless` writes the wrapper from `--set name=value` alone, `--render <dir>` writes pictures of the part and its dimensioned plans. |
| `datum mcp`                      | The viewer for an AI agent: an MCP server its client starts. See [AGENTS.md → Viewer](AGENTS.md#viewer). |
| `datum export <PATH> -o <dir>`   | Write one `<part>.step` + `<part>.stl` per fabricated part into a directory, plus SVG and DXF for each laser-cut plate, plus one `<deliverable>.3mf` per deliverable holding all its 3-D printed parts (in print orientation, one build item per copy) for the slicer to arrange. With `--target fusion [--fn <part>] [--set name=value]… [--part <name>] [--strict] [--no-references]` it is instead a **parametric** export to Autodesk Fusion: a TypeScript script (`<design>.fusion.ts`, plus `<design>.fusion.params.ts`) that rebuilds the design with its parameters as Fusion user parameters, assemblies as components placed by joints (`--no-references` leaves playing fields and other environment geometry out). Joint proofs, spring proofs and obligations run before anything is written. `datum fusion-push <design>.fusion.ts [--project <name>]` then runs it in cloud Fusion over the Fusion MCP server and saves it into a project. See [`docs/targets/FUSION.md`](docs/targets/FUSION.md). |
| `datum names list\|register\|rename\|retire\|rebind\|csv\|backfill <PATH> …` | Part names (`part.name = "…";`) and the project's name registry `datum-names.toml`: list the named parts, register new names, rename / retire / rebind one, write the part list as CSV for Excel (`csv`) or record a known registry date (`backfill`). The naming convention lives in `datum.toml`. See [`LANGUAGE.md` §7.5](LANGUAGE.md#75-part-names-the-project-file-and-the-name-registry). |
| `datum calibrate coupon -o <coupon.datum> --size M8 …` | Printer calibration: write the marked printed-thread test coupon of those sizes (screws standing, nuts standing and lying, one per clearance step) as a design to print with `datum build`. See [`LANGUAGE.md` §11.4](LANGUAGE.md#114-printer-calibration-printed-threads). |
| `datum calibrate record --coupon <coupon.datum> --size M8 --screw N --nut-standing N --nut-lying N [--printer <id>]` | Printer calibration: record the coupon's best pair into a printer of the project's `datum-printer.toml`; every design below it then prints its threads with that fit (`--printer` / `fdm { printer: … }` / datum.toml's `[printer] default` choose the printer). |
| `datum lex <PATH>`               | Print the token stream (front-end debugging).                                         |

Exit codes:

| Code | Meaning |
| ---- | ------- |
| `0`  | Accepted — and, where obligations are discharged, every one was MEASURED and passed. |
| `1`  | Rejected with hard errors, a hard-FAILing obligation (a measured violation), a loose/colliding/obstructed assembly, or a geometry build failure (including an unsupported `-o` extension). |
| `2`  | Usage / I/O error in the invocation: a **missing entry file** (uniform across `check`/`build`/`verify`/`assembly`/`bom`/`lex`), ambiguous `-o` over multiple emits, or optimizer argument errors. |
| `3`  | INDETERMINATE — a check could not be MEASURED (geometry build failed, or this `datum` was built without OCCT), so the design was never verified. Distinct from `1` so CI never green-lights an unmeasured design and can tell a violation (`1`) apart from an unmeasured result (`3`). Applies to `verify`, `build` (obligations), `assembly` (collision / accessibility / insertion) and `optimize` (which value or material is the best is not known). |

---

## The language (v2)

**Documentation set:**

| Doc | For |
| --- | --- |
| [`LANGUAGE.md`](LANGUAGE.md) | The complete surface-language reference: grammar, types, every builtin signature. |
| [`docs/AUTHORING.md`](docs/AUTHORING.md) | A guide for authoring datum source in a generate → compile-check → repair loop: idioms, the grammar's hard limits, and patterns that compile. |
| [`docs/ERRORS.md`](docs/ERRORS.md) | Every diagnostic code (`E0xxx` / `W0xxx`) the compiler emits, with the condition that fires it and the fix. |
| [`docs/targets/MODEL.md`](docs/targets/MODEL.md) | The neutral parametric model behind `datum export --target`: its contract and the per-target capability table. |
| [`docs/targets/FUSION.md`](docs/targets/FUSION.md) | The Autodesk Fusion target (`--target fusion`): the proven Fusion TypeScript recipes the writer uses, with runnable spike scripts. |
| [`docs/targets/JOINTS.md`](docs/targets/JOINTS.md) | How an exported assembly's occurrences are placed by joints. |

The short version:

```rust
// examples/gear_pair/main.datum — the entry file of a directory module.
fn main() {
    process fdm;                              // default process for all parts
    emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
}
```

```rust
// examples/gear_pair/gears.datum — a SIBLING file in the same module.
// No import: files in one directory share scope (the Go package model).
pub fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Part {
    let g1 = gear(module, z1, pa, 8.0mm);
    let g2 = gear(module, z2, pa, 8.0mm);
    connect(mesh(g1), mesh(g2));              // type-checks iff module & pressure angle unify;
                                              // also DERIVES g2's position from the mesh
    obligation(clearance(g1, g2) >= 0.2mm, fdm);   // discharged post-build (2 args: pred, process)
    return assembly(g1, g2);                  // a composite Part — placed sub-parts, not a fused Solid
}
```

> A **`Part`** is either a single solid (with an optional fabrication `process`) or a
> *composition of sub-parts joined by connectors*, built with **`assembly(...)`**.
> Sub-part positions are **derived from the connector graph** (`connect`, `bolt`,
> `mesh`, …) — never absolute coordinates. `union` is for fusing one solid; it is
> *not* how parts are assembled. Each part may set its own process
> (`part.process = cnc_mill;`); `datum assembly` prints the derived positions.

### Language depth (M9): control flow, collections, tuples, spread

The std-lib is now writable in datum itself — a bolt circle is a `for`-loop, a gear
chain is a `[Solid]` list spread into `assembly(..gears)`. These are front-end
constructs only: a loop emits the same flat IR as the hand-unrolled calls.

```rust
// examples/gear_chain.datum — a list + indexing + a bounded loop + the `..` spread.
let gears: [Solid] = [gear(m, 23, pa), gear(m, 17, pa), gear(m, 23, pa)];
let n: Count = len(gears);
for i in 1..n {                               // bounded for over a range (i64, ascending)
    connect(mesh(gears[i - 1]), mesh(gears[i]));   // [T] indexing with `[..]`
    obligation(interference(gears[i - 1], gears[i]) <= 0.0, fdm);
}
return assembly(..gears);                     // spread a list into a variadic builtin
```

- **Control flow** — `if cond { … } else { … }` and `for x in <range|list> { … }`. `if`
  is a **statement, not an expression** (`for` likewise): there is **no** `let x = if …`.
- **Collections** — `[T]` lists, list literals `[a, b, c]`, indexing `xs[i]`, `len(xs)`,
  and iteration via `for`. There are **no maps**.
- **Multi-value returns** — a function may return a tuple `(T, U)`; bind it with
  `let (a, b) = f();`. A return type is a single named type **or** a tuple.
- **Spread** — `..xs` flattens a list into a variadic builtin (`assembly`, `union`, …).
- **Hard limits (so you never generate unsupported forms):** no `if`-expression, no
  `while`, no maps, and no user-defined types beyond `struct` interface-signatures.
  See [`docs/AUTHORING.md`](docs/AUTHORING.md) for the full grammar boundary.

**Built-in checks the compiler runs:**

1. **Dimensional consistency** — `Length + Angle` is a type error, localized to the operation.
2. **Fuel-limited total evaluation** — the evaluator is bounded; a runaway is a compile error (not an infinite loop).
3. **`require(expr)`** — statically checked from compile-time constants.
4. **`connect(a, b[, distance])`** — interface signature unification: `GearMesh` pairs unify only if module and pressure angle match; the optional third argument overrides the nominal mesh centre distance.
5. **Fit-class arithmetic** — ISO fit table lookup: `H7/g6` is valid; `H7/H7` is rejected.
6. **`obligation(pred, process)`** — deferred to post-build discharge against real OCCT geometry.
7. **Assembly invariants** — no loose parts (DOF), no collisions, human-assemblable (tool access + insertion order).

---

## Workspace layout

```
crates/datum-core/    library: the whole compiler (no OCCT dependency)
  src/
    token.rs lexer.rs        logos lexer → tokens
    ast.rs parser.rs         chumsky parser → AST
    units.rs types.rs        dimensions (f64 + Dimension enum) and the type lattice
    typeck.rs                dimensioned type checker
    ir.rs eval.rs            fuel-limited evaluator → normalized design IR
    module.rs                Go-style module loader (import, pub visibility)
    geom.rs geom_stub.rs     geometry backend trait + OCCT stub
    assembly.rs              connector-pair graph solver
    assembly_collision.rs    collision detection
    insertion.rs             insertion-order solver
    accessibility.rs         tool-accessibility checker
    discharge.rs             obligation discharge (Pass/Fail/Indeterminate)
    optimize.rs              parameter + material optimizer
    standard.rs norms.rs     ISO/DIN norm parts
    material.rs fit.rs       material library + fit-class arithmetic
    check.rs diag.rs         static checks + ariadne diagnostics
    dfm.rs                   design-for-manufacture (buildability) checks
    pipeline.rs process.rs   end-to-end driver + process annotations
  (src/ unit tests)          541 unit tests across the modules above
  tests/integration.rs       55 end-to-end integration tests
crates/datum-cli/     binary `datum`: CLI driver, viewer server and MCP server (src/serve/, src/mcp/)
  tests/cli_build.rs         49 CLI pipeline tests
crates/datum-view/    the viewer: an egui + wgpu app, compiled to wasm and embedded in `datum`
crates/datum-view-proto/  what the viewer and its server say to each other
crates/datum-occt/    OpenCASCADE FFI (C++ shim + Rust bindings)
  tests/                     82 discharge, export, optimize, assembly tests
crates/datum-param/   parametric export to other CAD programs (Autodesk Fusion)
crates/datum-fem/     Gmsh meshing and print-aware structural analysis with FieldCraft
crates/datum-cudss/   optional NVIDIA cuDSS acceleration for structural solves
crates/kernel/        geometry kernel in Rust (a port of OpenCASCADE, LGPL 2.1), a cargo workspace of its own; not used by datum yet
examples/             73 example programs (69 single-file + 4 directory modules; 75 .datum files)
artifacts/            built STL + STEP outputs committed for reference
```

---

## Building and testing

`datum` builds natively against an installed **OpenCASCADE ≥ 7.9** (the
`datum-occt` crate). The full test suite also needs the **Gmsh shared library** for FEM and **Xvfb**
for shaded renders (`draw --color`, robot-plan sheets). OCCT's
renderer is GLX, so with no `DISPLAY` datum starts a private Xvfb by itself (no `xvfb-run`
needed; without Xvfb those renders are `E0471`). `datum-core` builds with zero OCCT — the
geometry kernel stays behind a trait.

The browser viewer is compiled along with `datum` and needs Rust's wasm target, which makes the
first build take longer:

```sh
rustup target add wasm32-unknown-unknown
```

- **Ubuntu 26.04** (OCCT 7.9.2 from apt — found automatically under `/usr`):
  `sudo apt install 'libocct-*-dev' libgmsh-dev xvfb`
- **macOS**: `brew install opencascade` (found via `brew --prefix opencascade`).
- **Any other install**: `DATUM_OCCT_PREFIX=<prefix>` (the directory holding
  `include/opencascade`); `DATUM_OCCT_LIBDIR=<dir>` when the libraries are not in
  `<prefix>/lib`, `<prefix>/lib/<multiarch>` or `<prefix>/lib64`. A lib dir outside
  the dynamic loader's search path also needs `LD_LIBRARY_PATH=<dir>` to run
  `datum`. The full lookup order is in `crates/datum-occt/build.rs`.

`datum simulate` loads the Gmsh shared library to mesh the geometry and uses an embedded
FieldCraft solver to compute displacements and stresses. Set
`DATUM_GMSH_LIBRARY` to select a specific shared library file. Set
`DATUM_GMSH` to opt into a legacy Gmsh executable and override library selection.

Set `DATUM_FEM_SOLVER=cpu` to force CPU execution. The default `auto` can accelerate larger eligible systems
when the NVIDIA CUDA runtime and cuDSS 1.x shared libraries are available.
`DATUM_FEM_SOLVER=cuda` requests GPU factorization explicitly.
`DATUM_CUDSS_LIBRARY` can point to the installed cuDSS shared library, and
`DATUM_CUDART_LIBRARY` can select its matching CUDA runtime. On Linux with
a working NVIDIA driver and CUDA 12 runtime, cuBLAS and NVRTC installed,
datum also discovers this user-local installation:

```sh
python3 -m pip install --no-deps --target "${XDG_DATA_HOME:-$HOME/.local/share}/datum/cuda" nvidia-cudss-cu12==1.0.0.35
```

See the [FEM validation results](artifacts/fem-validation/README.md) for solver
comparisons and regression runs. The [solver study archive](artifacts/fem-solver-study.zip)
contains prototype reproduction instructions for datum revision `a7f6105`.

```sh
cargo build --workspace
cargo test --workspace     # headless is fine: datum starts its own Xvfb for the renders
cargo clippy --all-targets -- -D warnings
cargo clippy -p datum-view --target wasm32-unknown-unknown -- -D warnings
```

[`docker/datum-tight-fem.Dockerfile`](docker/datum-tight-fem.Dockerfile) is an
optional containerised gate for CI only — see
[AGENTS.md → Build / test / lint](AGENTS.md#build--test--lint).

---

## Where this is going

See [`VISION.md`](VISION.md) for the north-star: the seven pillars (toleranced
PDF drawings, deep 3D modeling, a norm-based standard library, an interactive 3D
viewer, foreign-geometry import with fit-to-part bevels, **buildability** —
CNC/FDM/casting/robotic assembly — and the AI-native authoring loop) and the
M10+ roadmap toward producing real parts with no human in the loop.

## Open items

See [`TODOS.md`](TODOS.md) for known issues and planned improvements.

License: [MIT](LICENSE); the geometry kernel in [`crates/kernel`](crates/kernel) is derived from Open CASCADE Technology and is under the [LGPL 2.1 with its exception](crates/kernel/NOTICE).
