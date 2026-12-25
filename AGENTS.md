# AGENTS.md — datum CAD agent guide

datum CAD is a **compiler-style CAD DSL**: geometry is described as deterministic
source code in a small, C/Rust-flavored language, and a real compiler front end
parses, type-checks composition, and statically *rejects* malformed designs with
localized errors — the way `rustc` rejects code that won't compile — before any
geometry is built. The Rust workspace lives under `crates/`.

There are **two** ways an agent works in this repo, and they need different docs.
Pick your section:

- **You are writing `.datum` source** (the common case — generate, compile-check,
  repair): read **[Writing datum source](#writing-datum-source)**. You want the
  Markdown language docs and the `datum check` feedback loop. **Do not** read the
  Rust API docs — they are compiler internals and irrelevant to authoring. To show
  the user what you built and hear what they say about it: **[Viewer](#viewer)**.
- **You are changing the compiler** (Rust contributor): read
  **[Working on the compiler](#working-on-the-compiler)**.

## Doc index

| Doc | For |
| --- | --- |
| [`VISION.md`](VISION.md) | **North-star** — where datum cad is going (7 pillars → buildability → AI-authored parts) and the M10+ roadmap. Read for *destination*, not current state. |
| [`README.md`](README.md) | What datum is and what it can do, for somebody who sees it for the first time. |
| [`docs/BUILDING.md`](docs/BUILDING.md) | Building datum from source, and connecting it to an agent. |
| [`docs/VIEWER.md`](docs/VIEWER.md) | The viewer for the person in front of it: mouse, touch, measuring, exploding, mounting steps. For agents: [Viewer](#viewer). |
| [`docs/GRIPPER.md`](docs/GRIPPER.md) | How an LLM built `examples/gripper.datum`: what datum caught, what the user saw in the viewer, what neither did. |
| [`docs/AUTHORING.md`](docs/AUTHORING.md) | **Author entry doc** — how to write datum in a generate → check → repair loop: idioms, hard limits, patterns that compile. |
| [`LANGUAGE.md`](LANGUAGE.md) | Full surface-language reference: grammar, types, every builtin signature. |
| [`docs/ERRORS.md`](docs/ERRORS.md) | **Diagnostic catalog** — every `E0xxx` / `W0xxx` / `D000x` code, the condition that fires it, and the fix. |
| [`docs/MATERIALS.md`](docs/MATERIALS.md) | Material properties (`part.material = petg;`, `petg.youngs_modulus`) and FDM process-setting defaults (`process fdm { … }`), each with its source. |
| [`docs/targets/MODEL.md`](docs/targets/MODEL.md) | The neutral parametric model behind `datum export --target`: its contract and the per-target capability table. |
| [`docs/targets/FUSION.md`](docs/targets/FUSION.md) | The Autodesk Fusion target (`--target fusion`) and `datum fusion-push`: the proven Fusion TypeScript recipes (with runnable spike scripts), the datum check (§12), updating a pushed folder (§14) and the folder tree (§15). |
| [`docs/targets/JOINTS.md`](docs/targets/JOINTS.md) | How an exported assembly's occurrences are placed by joints. |
| [`docs/design/flexible-parts-springs.md`](docs/design/flexible-parts-springs.md) | Design of springs and flexible printed parts: the spring kinds and their laws, seats, motion, mounting, statics, printed springs and living hinges, exports and the implementation phases. The authoring reference is [`LANGUAGE.md` §9.6](LANGUAGE.md#96-springs). |
| [`CHANGELOG.md`](CHANGELOG.md) | Release history. |
| [`TODOS.md`](TODOS.md) | Known issues and planned work. |

---

## Writing datum source

You are generating datum source. **The compiler is the judge.** Treat your own
output as untrusted code the compiler will reject: generate, run `datum check`,
read the `[Exxxx]` code, look it up, repair, repeat. Do not invent syntax — if a
form is not in the docs, it does not exist.

### Where to read (in order)

1. **[`docs/AUTHORING.md`](docs/AUTHORING.md)** — read this first. It is the
   single author reference: the program skeleton (`fn main` + `emit`), the type
   system, the builtin/stdlib catalog, statements/control-flow, copy-paste idioms
   that compile, and the explicit not-supported list.
2. **[`LANGUAGE.md`](LANGUAGE.md)** — the full reference when you need a precise
   grammar rule or builtin signature.
3. **[`docs/ERRORS.md`](docs/ERRORS.md)** — your repair lookup table. Every
   diagnostic code with the exact condition and fix.

> **Do NOT use the Rust API docs (rustdoc) for authoring datum.** They document
> compiler internals (the AST, the evaluator, the IR) and are irrelevant to
> writing `.datum`. The Markdown docs above plus `datum check` are your entire
> interface.

### The repair loop (this IS the ground-truth signal)

```
write .datum  →  datum check <path>  →  exit 0?  →  done
                                     →  nonzero?  →  read the [Exxxx] on stderr
                                                  →  look it up in docs/ERRORS.md
                                                  →  repair the smallest thing
                                                  →  re-run datum check
```

`datum check` is static only (it never runs geometry). On success it exits `0`
and prints an `OK:` line; on failure it prints one or more `[Exxxx] Error:
<message>` lines with a source caret and exits nonzero. The **E-code on stderr
plus the message text** is your repair signal — `docs/ERRORS.md` maps each code
to its fix. Once `check` is green and the design has obligations, run `datum
verify` (measures real geometry) or `datum build <path> -o out.stl` (also
exports); for assemblies run `datum assembly <path>`.

> **Invocation.** There is no `datum` on `PATH`; the docs write `datum check
> <path>` as shorthand. The literal runnable command is
> `cargo run -p datum-cli -- check <path>` (swap `check` for any subcommand).
> Build the binary once with `cargo build -p datum-cli` — that needs
> OpenCASCADE 7.9+ and Rust's wasm32 target installed (see [Working on the compiler](#working-on-the-compiler)).

A program is a single `.datum` **file** or a **directory** of `.datum` files that
share one module scope (the Go package model — sibling files see each other with
no `import`). Pass either the directory or its entry file to any command.

### CLI commands

Each command takes a `.datum` FILE or a module DIRECTORY (`<PATH>`). Verified
against `datum --help`.

| Command | What it does |
| --- | --- |
| `datum check <PATH>` | Parse, type-check, compose-check. On success prints an `OK:` line. Exit `0` accepted, `1` rejected. |
| `datum build <PATH> [-o <out>] [--printed-threads]` | Full pipeline: compile + OCCT build + obligation discharge. With `-o` it writes STL, STEP, or a cutter SVG or DXF for a single laser-cut plate. With no `-o` it behaves like `check`. A single `emit` exports the emitted shape; multiple `emit`s with one `-o` is a usage error (exit `2`). A design with retained joints (`joint(...)`) runs every joint proof BEFORE writing: a FAIL writes nothing (exit `1`), an INDETERMINATE writes nothing (exit `3`) unless `--allow-indeterminate` (same for `export` and `assembly -o`). A builder feature built into a part but never joined (`W0723`) counts as INDETERMINATE. With several `emit`s every joint is proven inside the deliverable that holds both its parts (`Design::scoped_to` / `joint::report_for`). A design with SPRINGS (LANGUAGE.md §9.6) gates every write (`build -o`, `assembly -o`, `export`, `export --target fusion`) on its spring and statics proofs the same way: a FAIL exits `1` and writes nothing, an INDETERMINATE exits `3` and writes only with `--allow-indeterminate` (`src/spring_report.rs`). |
| `datum verify <PATH> [--fem]` | Compile and discharge obligations against built geometry (no export). FEM obligations (`safety_factor` / `max_deflection`) are measured only with `--fem` (also on `build` / `export`); without it a design that has any exits `3`: `FEM obligations not run (datum simulate or --fem)` (`W0800`). `build -o … --fem` / `export … --fem` write their files FIRST, then run the FEM obligations (like the geometric ones): a FEM FAIL is exit `1` with the files already written. |
| `datum simulate <PATH> [-o <dir>]` | Run every FEM LOAD CASE (`load_case(part, [fixture(r)], [force(r, (Fx, Fy, Fz))])`, or a chain tension through two joints `joint_tension(part, a, b, T)`, or an ASSEMBLY case `load_case(assembly, …[, mesh_size][, contact(mu) | tied()])` — members meshed separately, joined by geometric contact / tied interfaces, printed screws tied in their thread and preloaded, bolts as preloaded springs; per-member / per-joint (gap, slip, pressure) / per-fastener (preload, force) notes; `joint_gap(assembly, case)` and `max_deflection(a, c) <= k * max_deflection(b, d)` obligations; `E0815`–`E0817`, `W0807` contact not converged, `W0808` a `joint_gap` that measured nothing, `W0809` a fastener the mesh could not preload; LANGUAGE.md §9.2) with Gmsh + FieldCraft and discharge the FEM obligations: a deterministic table (part, case, material, max von Mises, max interlayer stress + mode, safety factor + check, max deflection, mesh h base/refined + tets, status: `settled` / mesh-limited `upper bound (…)` / `edge` or `hot spot` = the safety factor governs next to an edge / `N edge peak(s) W0816` = singular edge peaks not counted in the safety factor, listed as notes and a `W0816` warning that changes no exit code), per-case notes, `PASS`/`FAIL`/`INDETERMINATE` lines, then LAST a `timings` block (wall-clock times, cache status and solver work). `-o` writes `<part>-<case>.vtu` per case into the directory (an existing non-directory is `E0811`, exit `2`). Exit `1` on a defective case (`E0806`–`E0810`) or a FAILED FEM obligation, `3` when something could not be measured (`W0801` tools missing, `W0802` not converged, `W0803` cap/timeout, `W0804` failure, `W0805` FAIL on a mesh-limited upper bound, `W0806` a region the mesh cannot resolve), else `0`. The notes show each region's selected vs exact overlap area; a result the cache (`DATUM_FEM_CACHE`, capped at `DATUM_FEM_CACHE_MAX_MB` MiB, default 256) could not store is a `note:` on stderr, never a failure. |
| `datum simulate <PATH> --motion [--fem]` | The MOTION check of every `ride(...)` (LANGUAGE.md §9.4) — FEM cases only with `--fem` too. Per ride: the link kinds and the span (a complete circulation, or the kind pattern's period where it is a proven period), a per-kind-pair per-DOF table of each joint's tilt / twist (turn / off-axis) in its own frame vs its operating range (worst sampled + joint + phase, CERTIFIED bound between samples, verdict), the tensioner's closing-travel envelope + slack, the chord deviation per kind and the kernel clearance of every moving body vs the track / structure / other links (certified between samples). Then `E0757` (joint out of range at a phase), `E0758` (no closure mid-circulation), `E0759` (collision at a phase), `W0750` (undecided, exit 3), and LAST the timings. `build` / `verify` take `--motion` too (the verdict folds into their exit code; for a laid-in or dropped-in ride, `build -o … --motion` writes before the motion check). A threaded ride requires a passing circulation for `assembly` and before `build -o`, `export -o` (including `--target fusion`) or `assembly -o` writes. The circulation must certify at least 0.0002 mm between every link body and static structure (thin or unmeasured clearance: `W0750`, exit 3; `--allow-indeterminate` permits the write). Plain static checks validate the build phase (`check`: `E0751`–`E0756`, `E0760` a connector between parts that move differently, `E0761` a second ride). Wheels (`wheel(part, center, axis, pitch_radius)`) turn with the chain; the idler / wheel seats are designed contacts (interference-checked). `datum assembly` assembles a ride's chain OPEN (one snap per joint in the straight layout, `E0763`), gets it into the track by the ride's assembly argument — laid in along each link's up (default) / `drop_in(direction)` (`E0764`), or `thread_from(entry [, direction])`: put in at the entry (`E0764`) and pulled along the path with the tensioner at its slack end, certified clear of the structure (`E0765`) with every joint in range (`E0766`) — and closes it with ONE snap at the tensioner's slack end (slack ≥ the closing stroke, `E0762` at check; room for the stroke at the closing station, `E0767`); the insertion order puts the chain last. |
| `datum export <PATH> -o <dir> [--deflection <mm>] [--no-check-obligations] [--printed-threads]` | PER-PART export: write every fabricated part as its own `<part>.step` (the B-rep solid) + `<part>.stl` (for printing; every mesh — STL and 3MF — within `--deflection` of the exact surface, default 0.01 mm) into the `-o` DIRECTORY (created if missing), plus ONE `<deliverable>.3mf` per emitted deliverable with 3-D printed parts (`PlannedPart::printed`: not a laser-cut plate, not `cnc_mill` / `turning` / `casting`, not `reference(…)` / imported geometry; no process named counts as printed; a printed coil or living hinge always) — each print file one object named like it, its STL's mesh welded into one closed surface (`W0516` warns when it is not), in print orientation resting on `z = 0`, one build item per copy, the copies laid out apart for the slicer to arrange; named by the deliverable's `part.name`, else its `emit` (`src/threemf.rs`). A part is each single-part deliverable (named by its `emit`) and each leaf member of an assembly deliverable (named by its `assembly(a, b, …)` binding; nested `br/a` → `br_a`; a member of a bare `union` deliverable by the name it was written as in the `union(…)`; an unbound member is `part-<i>` — the same names as the assembled STEP's products), plus each custom nut SOLID of a `panel_mount(hole, part, nut)` (`<part> nut`; one nut shape shared by several mounts is one file counted once per mount), lowered in its OWN modeling frame (the assembled pose is `datum assembly -o`); every STL is written IN PRINT ORIENTATION — turned so the part's `print_up` (`part.print_up = (0, 0, -1);`, default `+Z`) points `+Z` (the STEP stays in the modeling frame; `build -o part.stl` of a single part does the same). Names keep only `[A-Za-z0-9_-]` and are de-duplicated case-insensitively in part order (`-2`, `-3`, …) — deterministic. A NAMED part (`part.name = "…";`, LANGUAGE.md §7.5) is ONE file named exactly by its name holding every copy (``part `3-BS-A-2004_Hebel` (member `hebel`) × 32 …``), its STEP product the name; a named mechanism assembly's global STEP is named by it; an unregistered name refuses the whole export (`E0209`). Files are byte-deterministic (a part's STEP equals `datum build -o <part>.step`). A MECHANISM design (printed screws or mechanism joints, LANGUAGE.md §9.5) writes one file per DISTINCT print instead of one per member: identical geometry made and printed the same way (`print_up`, process + settings, material) is one file named by its source name without the copy number, its count on its line (``part `hebel` × 32 …``); `reference(…)` / imported environment geometry is not printed (an assembly member or an `emit` of its own), and a second pose of the same machine adds only its prints without a content digest; plus ONE global STEP per emitted assembly (every part at its solved pose, real threads, fasteners and panel nuts), named by the `emit` (`<emit>_assembly` when a part has that name). A part that is a `union` (e.g. `move(union(…))`: an assembled layout) is written as a NAMED, grouped STEP — one sub-assembly per nested union, one component per member named as written in the source, rigid copies one coloured product (LANGUAGE.md §8.1). A purchased deliverable is skipped with a note. Every part is built before anything is written; files are staged in a unique temporary directory and moved into place only when all are written (an existing `<part>.*` is replaced, a `<deliverable>.3mf` only when datum wrote it, nothing else in the directory is touched); a failure keeps nothing from the export and never loses the directory's previous files. Then discharges obligations like `build` (`0`/`1`/`3`). `-o` an existing non-directory or a new path ending in `.stl`, `.step`, `.stp`, `.svg`, `.dxf` or `.3mf` is `E0508` (exit `2`); nothing to fabricate is `E0509` (exit `2`); a failed write, or a `<deliverable>.3mf` datum did not write (a slicer project saved into it) in the way, is `E0510` (exit `1`, nothing written). |
| `datum export <PATH> --target fusion -o <dir> [--fn <part>] [--set name=value]… [--param <name>]… [--part <name>] [--strict] [--no-references] [--documents [--motion name=value]… [--param-check name=value]…] [--explain-frozen] [--readable] [--no-check-obligations] [--fem] [--allow-indeterminate] [--printed-threads]` | PARAMETRIC export to Autodesk Fusion (`datum-param`, `docs/targets/MODEL.md`): the part function (`--fn`, `name` or `alias::name`; else the first `emit` of `fn main`) compiled with its parameters pinned like `datum configure` (constant defaults, overlaid with `--set` in configure's value syntax — a module `context` / struct argument flattened into its constructor's fields `c.tb`, LANGUAGE.md §3.7; `E0473`/`E0474`/`E0475`/`E0477`/`E0478`/`E0491`, exit `2`; `--param <name>` (repeatable) exports ONLY those parameters, every other one a constant at its value, unknown `E0477`) becomes `<design>.fusion.ts` — a TypeScript script for the Fusion MCP's `MCP.ExecuteTypeScript` that rebuilds it with the parameters as Fusion user parameters — plus `<design>.fusion.params.ts` (sets the free parameters of the OPEN document; written with the export values, edit and run it; it refuses a design that is not this export — the identity the build script stamps — or a missing parameter, and checks datum's conditions on the parameters (`require` / `ensure` / `if` / ranges, as Fusion expressions) with the new values BEFORE it assigns any; both scripts check them again after the recompute). A single part is one component; an ASSEMBLY becomes its component tree by datum's own rules: one component per distinct part (`datum export`'s distinct-print rule: same geometry, `print_up`, process + settings, material — and the same parametric bindings), identical copies occurrences of it at the SOLVED poses `datum assembly -o` writes, named by `Design::member_names` (`br/a` → sub-assembly `br` holding `a`), bolted fasteners and `panel_mount` nuts placed and named like the assembled STEP's (fasteners / norm nuts `Purchased` components with their envelope frozen, custom nut solids made), `reference(…)` / imports `Reference` components. Every occurrence is placed by a JOINT (docs/targets/JOINTS.md): the connector that placed it in datum's solve (ground = member 0), its two mate frames and its motion as expressions — Fusion joint origins whose offsets follow the parameters, rigid / revolute / slider / cylindrical / planar / ball joints (a `pivot` / `slide` limited to its range), fasteners on the plate their head bears on, panel nuts on their panel, the ground and sub-assemblies grounded; the script checks every pose after the recompute. A pose its joint does not follow at a moved parameter (re-solved at the perturbation step: a measured seat, a driver `at`, a solved loop) is `W0920`, a loop that moves `W0940`, a freedom no joint kind holds `W0941`; the other connectors stay data. The joint proofs (`pre_write_gate`) and, unless `--no-check-obligations`, the obligations run on the EXPORTED design BEFORE anything is lowered or written: FAIL → exit `1`, INDETERMINATE → exit `3` (`--allow-indeterminate`: written, still `3`), nothing written; then datum's own geometry build of every deliverable at the exported values (a kernel refusal such as `E0422` → exit `1`, nothing written). Warnings (`W0901`, `W0910`–`W0913`, `W0920`–`W0923`, `W0940`, `W0941`, `W0960` an exported parameter without a `///` description, `W0961` a description over 160 characters, `W0962` a parameter that changes no Fusion document — its comment ends `→ –`) on stderr; every user parameter's COMMENT is its `///` description (LANGUAGE.md §1.1), the documents it changes and its range — `Dicke der Schalbretter … → 1-BS-A-2001_Unterjoch, … (+12) [≥ 1 mm]` — and its datum name the attribute `datum` / `name` (docs/targets/FUSION.md §3.4); `--strict` refuses any fallback (a frozen number / body, a fixed pose, a structural parameter, …: `E0920`, exit `1`, nothing written). `--part <name>` emits one component alone (a component or member name; `<design>.<part>.fusion.ts`; unknown `E0923`, exit `2`). A script over one MCP call (~30 KB, `DATUM_FUSION_CALL_BYTES` overrides) moves its frozen bodies' exact data into `<design>.fusion.data-NN.ts`, to run FIRST in the order the main script's header lists (the first opens the document); a main script still over the limit is split into STAGE scripts `<design>.fusion.stage-NN.ts` (whole sections — the parameters, one occurrence's timeline, the joints, the pose checks — per call; a later stage finds an earlier one's occurrences again by their script id and checks it runs in this export's document after the stage before), listed after the data scripts; a file still over the limit is `W0923`. `--documents` writes one Fusion DOCUMENT per distinct part instead (each built alone like `--part`, `<design>.<part>.fusion*.ts`, split for one call) plus assembly scripts (`targets::fusion::documents`): INSERT (the saved parts as referenced components at the solved poses; the ground — and every part no joint places — grounded), JOINTS (every placing joint, then every LOOP joint of a moving loop, `W0940`, between named `JointOrigin`s `datum:<k>` that each part script creates ON ITS OWN GEOMETRY — the circular edge on the frame's axis / the planar face through its origin picked at export on datum's B-rep, `lower::anchor`, and found again in Fusion by geometry, flipped / turned / offset onto datum's frame and checked to 1e-4 mm; docs/targets/JOINTS.md §5) and CHECK (after the recompute every occurrence's transform and box against datum's pose to 1e-4 mm); with free parameters, a PARAMETERS document `<design>.fusion.parameters.ts` (every free parameter a favourite user parameter, stamped `datum` / `parameters`) that every part DERIVES (`deriveParams`: each free parameter of a part is `<name>` = `<name>_Ref`, `paramRef`) — one place to change a parameter several part documents use (docs/targets/FUSION.md §13.6); `--param-check name=value` (repeatable) lowers the design again at that value and writes its steps `<design>.fusion.pcheck-KK-SS.ts`, listed in the parameters script's header (`//   PCHECK k name=value <step>: <file>`): set it in the parameters document, update + check every part datum builds differently there (`checkPart` against datum's build at that value, and a frozen body datum builds differently there by its stamp, `checkFrozen`), update + check every assembly occurrence against datum's solve there, reset, the same back (the assembly saved at the exported value); `--motion name=value` (repeatable, `E0927` when datum's plan there is another structure) re-plans the design there and writes `<design>.fusion.motion-NN.ts`: the mechanism's driving joints (a `slide` / `pivot` / `rail` with its `at`) moved by their joint values, Fusion's solver closing the loops, every occurrence against datum's solve there (JOINTS.md §6); every distinct frozen body's data goes ONCE into `LIBRARY` scripts `<design>.fusion.lib-NN.ts` (a library document the part scripts read, open for the session, docs/targets/FUSION.md §13); the main script's header lists `LIBRARY`, `PART`, `ASSEMBLY` and `MOTION` scripts for `datum fusion-push`, which saves every part into one new folder of `--project` (or `--folder`). Every script is minified (oxc: whitespace and comments only, types kept — Fusion type-checks it); `--readable` writes them as generated. Constant moves are folded (a box / cylinder built at its final pose, a frozen body read at its pose, a run of moves one move) and frozen data is packed (`targets::fusion::brep::pack`, rigid copies of NURBS curves / surfaces stored once). `--explain-frozen` prints, per frozen body, why it has no parametric form and its faces and bytes (`note:` lines). `--no-references` leaves the environment out: every `reference(…)` / imported member and its connectors and joints (`ParamModel::drop_references`); a part a dropped member placed stays at its solved pose, grounded. Same `-o` rules (`E0508`, also for `.ts` and `.js`), staging and atomic move as the per-part export (`E0510`) — an earlier export's `<design>.fusion.*` files this one does not write are removed in the same transaction — only a file whose first line is its intact `// datum export <stem> <hash>` mark (a file merely named like one is kept, `note: kept …`); `--part` is resolved before the geometry build, which builds only the parts it covers; byte-deterministic. Underivable pose `E0921`, target cannot build the model `E0922` (exit `1`). Without `--target` `datum export` is unchanged (`--fn`/`--set`/`--part`/`--strict` need it). |
| `datum fusion-push <design>.fusion.ts [--local] [--session <id> [--start-at <k>]] [--project <name> [--name <doc>] [--hub <name>]] [--folder <id> \| --into <folder> \| --tree <root>] [--force] [--dry-run] [--only <part>]… [--keep-going] [--keep-session] [--checks-only] [--printed-threads]` | Runs an export's scripts in CLOUD Fusion — or, with `--local`, in the Fusion running on this machine (its own MCP server, no login; `DATUM_FUSION_LOCAL_URL`, docs/targets/FUSION.md §13.7) — over the Fusion MCP server (`src/fusion_push.rs`, MCP Streamable HTTP via `ureq`): a documents export's `LIBRARY` scripts first (its library document stays open, unsaved, until the end), its `PARAMETERS` script (saved as `<name> parameters` into the folder, open while the parts build, closed before the assembly), then the data and stage scripts the main script's header lists, in order, then the main script, each one `invoke_fusion` → `MCP.ExecuteTypeScript` call (a long one collected with `fusion_call_result`); a script reporting a failure stops the run; `--start-at <k>` (with `--session`) resumes a single export at the `k`-th script (a documents export resumes by running the same command again). The Fusion MCP's transport fails on a script over ~30 KB (`Ran out of stack space trying to match the regular expression`), so keep the default `DATUM_FUSION_CALL_BYTES`. A DOCUMENTS export is always pushed as an UPDATE of a folder (docs/targets/FUSION.md §14, `src/fusion_sync.rs`): `--folder <id>` / `--into <folder name>` (in `--project`'s root) an existing one, else a new folder in `--project` (every document new). It reads every document there (its datum attributes: identity `key` — a named part's naming site, else its member path —, fingerprint `fp`, `structure`, signature `sig`) and plans per document: `unchanged` (no new version; renamed when the name changed), `update` (only values moved or a rename: references refreshed, recomputed, checked, a new version of the same file), `rebuild` (the SAME document, a new version: a part EDITED in place when its timeline keeps its structure, else RESUMED after its last unchanged group, else wiped except its joint origins, which are re-pointed so outside joints on `datum:<k>` survive — docs/targets/FUSION.md §14.3; the assembly's joints and occurrences deleted and inserted again), `new`; a part that is not known to have every face where datum's build has it (an older datum saved it, or its check failed) is compared with a new build once, and rebuilt whole only where a face lies elsewhere; a datum document the export no longer has is never deleted (a `note:`); one edited in Fusion since datum saved it is refused `E0929` unless `--force` (rebuilt), and so is an export by datum v0.36.0.0 or older where a part needs that comparison; documents of an older export (no identity yet) are adopted by their component name, checked and stamped; `--dry-run` prints the plan only. `--tree <root>` (with `--project`; the root a folder of its root folder, made when missing) places every document into a folder TREE by the `[tree]` rules of `datum.toml` the export was made with (LANGUAGE.md §7.5, docs/targets/FUSION.md §15, `fusion_sync::plan_tree`): each document found ANYWHERE in the tree by its identity and MOVED (`DataFile.move`: the same file, no new version, references kept) when its rule gives another folder — a rename into another Rang, a retired name (→ `retired`), a subfolder grown to two or shrunk to one (`collapse`, default on: a subfolder below a top-level folder never holds a single document); folders made only where a document goes, an empty folder datum made (its ledger, `datum` / `folders` of the assembly) removed; another export's documents (`datum` / `scope`) and documents datum did not make never touched (their names protected, `E0928`); a document without a folder `E0951`, an export without `[tree]` `E0952`, an ambiguous tree `E0953`; `--tree /` places the tree at the project's root folder. `--hub <name>` (with `--project`) looks the project up in that hub and makes it the session's active hub (`E0955` no such hub, `E0956` no such project there — never created). Transient failures (`An API Object refers to a deleted Object`, cloud `InternalValidationError` opening a document, a dropped connection, a lost engine) are repeated up to 3 times with idempotent steps (a save counts by the file's version, a new document by its name); an expired login without a fresh token from `DATUM_FUSION_TOKEN_CMD` is `E0930` — run the same command again, it goes on where it stopped. `--project` saves the built document (`--name`, default the design name — a named root's part name, LANGUAGE.md §7.5) into the root folder of that project of the active hub, created when missing. Before saving into an EXISTING folder (`--folder`, or `--project`'s root folder for one document) it refuses a name a document NOT made by datum already has there (no `datum` / `export` or `parameters` stamp; `E0928`, nothing saved). Login `DATUM_FUSION_TOKEN` (a bearer token for the Fusion MCP server, e.g. an MCP client's login for it), server `DATUM_FUSION_MCP_URL` (default Autodesk's). A session it started (no `--session`) is stopped at the end unless `--keep-session`. `--only <part>` (repeatable) builds and saves only those parts of a `--documents` export, and no assembly. `--keep-going`: a part whose datum check fails is saved anyway (the assembly needs every document) and the run goes on, ending `E0926` naming it. A session the command started that gets stuck (a call over 240 s, a lost engine) is replaced (library and parameters document opened again) and the step repeated. Every build script ends with the DATUM CHECK (docs/targets/FUSION.md §12): each part's bodies against datum's own exact build of it to a 1e-4 mm SURFACE tolerance (solids equal, tight box to 1e-4 mm, volume within 1e-4 mm × area, area within 1e-4 mm × the surface's turning — bounds computed at export, `PartExpect::tolerances`; in Fusion's Y-up frame — every part is turned datum +Z → Fusion +Y at the end of its timeline), each part's joint origins against datum's joint frames, each documents-assembly occurrence (placed by its joints) against datum's solved pose, and — after the assembly, before it is saved — each `MOTION` script's moved mechanism against datum's solve there; after the assembly is saved, every `PCHECK` step on the saved documents (the folder and the parameters / assembly document names put in; a part whose derived parameter has not caught up yet is tried again after 10 s, up to 12 times), each printed with its numbers (`followed`, the part checks, the assembly's worst offset), every step run even when one did not follow — then `E0926` names the steps that did not (`--checks-only --folder <id> --name <doc> [--start-at k]` runs only the checks of an export saved there, from the `k`-th step); a passing part prints `check `<part>`: OK — …` and where its joint origins sit (`joint origins: n on a circular edge, m on a planar face, k on the component origin`), a mismatch is `E0926` (exit `1`) naming the part, the values and its bodies. Any other failure `E0925`, exit `1`. |
| `datum assembly <PATH> [-o <out.step>] [--printed-threads]` | Analyses the EMITTED assembly — with several `emit`s each emitted assembly in turn (an `== assembly <name> ==` header per section, exit = the worst), never a shape built but not emitted; `-o` with several emitted assemblies is a usage error (exit `2`). Solve the connector graph: assembly instructions, no-loose-parts (DOF, incl. the geometric retention proof of every `nest` — `E0366`), collision, collision-free insertion order with every bolt and panel nut in it, each reached by its tool when it goes in (one a later part covers is a `W0369`, exit `0`; one that can never go in exits `1`) (a keyed joint turns to its assembly pose, a snap joint passes its hooks through the certified interference only; with located connectors, when no part leaves along a mate axis, a bounded search for a path with turns, whose poses are printed as mounting instructions — finding none leaves the verdict as it was), and a per-joint PROOF TABLE for retained joints (assembleable / retained / free / intact / attached — each jointed part one piece, each feature fused over a real interface / kernel cross-check / free bodies / assembly — the insertion verdict, keyed retention CONDITIONAL). A MECHANISM design (printed screws, `pivot` / `slide` / `rail` / `rail_along` / `rest`, LANGUAGE.md §9.5) also gets its loops solved, the motion sweep over every ranged coordinate (a `rail_along` over its arc lengths `s`, a `rack_drive`n pinion turning with it), the slide-off proof of every pivot / slide / rail and the run-off proof of every `rail_along` — a stop before either end of its path, its capture in the guide on the way (`RETAINED: part #1 along its path run-off — stopped by part #0 at s = …`; `E0366`), the contact of every `rest` (`E0786`; unmeasured `W0786`, exit `3`) and mounting instructions written from the verified insertion order (incl. maneuvers, and a `rail_along` carriage threaded in along its path). A design with DOVETAILS (`dovetail_joint` / `lap_dovetail`, LANGUAGE.md §9.3) gets a per-dovetail PROOF TABLE (retained / fit / strength / printable / intact — the analytic proofs again and the measured ones on the built halves: `E0795`–`E0799`, unmeasured `W0789`, exit `3`) and mounting instructions too ("Slide the 2 dovetail tails … Then bolt …"). A design with BOLTS or panel nuts gets mounting instructions too ("Put in 4 x ISO 4762 M4x12 and tighten …"). A design with SPRINGS (LANGUAGE.md §9.6) gets a row per spring (operating length / angle / deflection, force or torque, bearing, clearance and strength verdicts; the force bounds over a ranged driver), the settled statics where `load` / `spring_stop` apply, and the preload mounting sequence in the insertion order (`E0840` obstructed, `W0832` not certified, exit `3`). `-o` also writes ONE assembled STEP (every member at its solved pose + bolted fastener envelopes + `panel_mount` nuts + each spring's operating body as named, coloured solids; byte-deterministic; a non-`.step` path is `E0501`, exit `2`). |
| `datum optimize <PATH> ...` | Choose a design parameter (`--var <p> --range <lo>..<hi> --minimize\|--maximize <param\|mass>`) or a material (`--material <grams>`) from declared constraints. A mass is measured at 16 values of the range and closer beside the best one (LANGUAGE.md §8.2). |
| `datum bom <PATH>` | Emit a deterministic BILL OF MATERIALS of the design's purchasable standard parts and installed springs (LANGUAGE.md §9.6: a line per spring specification — compression, extension, torsion, disc, wave spring, O-ring, printed coil (`FDM`); every installed spring site counts; an integral printed leaf adds no line, a living hinge print is one line by its file stem) — identical parts grouped into counted, sorted line items (`Qty \| Norm \| Designation \| Kind`) with a total. Counted per MACHINE like the per-part export: a mechanism emitted in several poses is bought once — an emit that is another pose of a machine an earlier emit planned (`part_plan::RepeatedPose`) adds none of the screws, washers, norm panel nuts, springs and glued joints it installs. A design with no standard parts prints an empty-BOM line (still exit `0`). A design with part NAMES (LANGUAGE.md §7.5) adds a `named parts` list (`Qty \| Name \| Kind \| Member`, sorted by name: the named parts and assemblies the emitted deliverables hold, counted per machine too). |
| `datum names list\|register\|rename\|retire\|rebind\|csv\|backfill <PATH> …` | PART NAMES and the project's name REGISTRY (LANGUAGE.md §7.5, `src/names.rs`, `datum_core::naming`). `part.name = "3-BS-A-2001_Kopf";` names a part, assembly, printed-coil specification, or list of those (a string LITERAL, never a computed `Text`); one name = one distinct part (the export's distinct-print rule; `E0202` / `E0203`); `datum.toml` (nearest one walking up to the repo root) holds the naming CONVENTION (a pattern of `choices` / `digits` / `text` fields; `E0204` / `E0205` with a caret into the file; a mismatch `E0206` names the wrong field; `W0201` the Verfahren code vs the part's process, `W0202` the Rang code vs assembly / single part) and names the registry `datum-names.toml` (every name ever given with its part's identity, the naming site `<file>:<fn>:<binding>`; a number of another part, retired, or another site `E0208`; not registered yet `W0200`, and `build -o` / `export` / `assembly -o` refuse it, `E0209`). `list` — every named part, its copies in the design (`×n`: a machine built once per emitted pose counts once per pose — `datum bom` and `datum export` count per machine), its identity and registry status; `register` — record every unregistered name of an accepted design; `rename <PATH> OLD NEW` — OLD stays `retired` with `renamed_to`; `retire <PATH> NAME [--note …]` — never given again; `rebind <PATH> NAME` — the `.name` assignment moved; `csv <PATH> [--include-retired] [-o FILE]` — the PART LIST (one row per active registered name, columns from `[partlist]` of `datum.toml`, `E0965`; `;`, UTF-8 BOM, CRLF, sorted by number; `W0965` a name off the convention, `W0966` no date); `backfill <PATH> [--registered D] [--retired D] [NAME …]` (at least one date) — record a known date where the registry has none. `register` / `rename` / `retire` stamp `registered_on` / `retired_on` (UTC; `SOURCE_DATE_EPOCH` if set). Atomic, byte-deterministic registry writes. Exit `0`, `1` a rejected design, `2` refused (`E0210`). |
| `datum draw <PATH> -o <out>` | Export an engineering drawing of the emitted deliverable (an assembly drawn SOLVED — every member at its connector-derived pose, as `datum assembly -o` writes it — also when another shape is built after the `emit`): HLR-projected third-angle four-view sheet (FRONT seen from −Y, TOP from above, RIGHT from +X, ISO from front-right-above) to `.svg` / `.pdf` / `.png` (format by extension), with the tight measured overall W×D×H + title block; occluded features show as dashed hidden lines. `--color` renders shaded views (real holes/shading, per-part colors). `--section <axis>=<offset>` (repeatable, e.g. `--section x=0 --section z=12.5mm`) adds hatched SECTION views below the four views — the way to SEE internal slots/pockets/channels; a plane exactly on a face is cut 0.01 mm past it (labelled `CUT AT …`, plus a `note:`); a plane outside the part or cutting nothing is `E0484`. The default line drawing is byte-deterministic (with or without sections); `--color` is a per-machine GPU render. A non-`.svg/.pdf/.png` extension is a usage error (exit `2`). |
| `datum draw <PATH> -o <out> --exploded[=groups]` | The sheet for the workbench, `.svg` / `.pdf` / `.png`: the emitted assembly PULLED APART in one large iso view, every part and bolt moved out along the way it goes in, a dashed line back to its seat, numbered balloons and a part list with counts (`src/display/sheet.rs`). Identical parts share a number by the rules of the export and `datum bom`, bolts and springs carry their BOM line; the numbers follow the mounting order. The ways are those of the viewer's Explode: the title block says `mounting order proven: …`, or `not proven: …` and why (exit `0`); bolts without a position stand on the stack axis, and a line under a proven order says that their holes are not checked. Without an order the parts stand along their connectors, and the reason is on stderr; a part that goes in along a way of more than two legs or with turns stands where its way leads. `=groups` moves the groups of the source (an assembly inside the emitted one) apart and keeps each together, as one row that says what is in it; without a group a usage error. The gaps grow until every numbered part can be seen; one that still cannot is `(hidden)` in the list and named on stderr. `reference(…)` geometry is drawn in place, thin and without a number. The sheet is A4 and grows with the number of parts, for the balloons to A0 at most. Same source, same bytes. When the design, or a file it imports or that STEP file loads, changes before the search for the mounting order has ended, or nobody can say which files a STEP import loads, nothing is written and the exit is `3`. A later change is no error: the parts and the proof on the sheet are both of the state before it. One part only is `E0785`; with `--section`, `--color` or `--color-by` a usage error (exit `2`). |
| `datum draw <PATH> -o x.png --color-by part\|feature [--legend x.json] [--section <axis>=<offset>]` | A PICTURE to look things up in, instead of a drawing: every part (or every construction step) in ONE flat colour with a plain name (`red`, `teal`), seen from the top, iso, front and right, an assembly as assembled, all `emit`s together. The legend says what each colour is: name, path, source line, call chain, exact pixel count. With more things than the 14 colours some are used twice; the legend then says which (`same_color_as`), and `not_visible` lists the parts nobody can see, or that could not be meshed (`E0471`). `--section`, at most one here, takes the near side away in every view; a plane that misses the design is `E0484`. |
| `datum inspect <PATH> [--section <axis>=<offset>]… [--ray x,y,z:dx,dy,dz]… [--thread [--axis x,y,z:dx,dy,dz]] [--body <n>]… [--points]` | MEASURE what a geometry file or a design contains — use it instead of writing an OCCT / mesh script to analyse a supplied part. `<PATH>` is a `.step` / `.stp` (every solid at its place, named by its product path, `part #2` for a product's second solid; the surfaces beside the solids of a product are one more body), an `.stl` (each connected mesh piece is a body, `<stem> #2` for the second; a cavity shell inside a piece, a hollow part, stays in that body; zero-area facets belong to none), or a `.datum` design (its emitted deliverables, built). Per body: volume, area, centroid, tight box, solids / shells / faces / edges and faces per surface kind (a body that bounds no volume reads `volume none — <why>`; numbers the kernel does not know closely are followed by `not measured closely: …`, how far they may be off). `--section`: the curves the plane cuts from each body in the plane's coordinates (`x=c` → (y, z), `y=c` → (x, z), `z=c` → (x, y)) — `line` / `arc` exact from the kernel, `line≈` / `arc≈` a sampled curve within 0.1 µm of one, else `curve` with its end points (`--points` lists every sample). `--ray`: every crossing of that line with each body and the spans inside material; a tangency to a plane, cylinder, cone, sphere or torus is a `touch`, while a line that only touches a free-form face is read as one some 1e-6 mm beside it (no hit there, or two crossings close together). `--thread`: per body its thread, read from exact radial rays (no mesh) — axis (the body's symmetry axis of inertia, or `--axis`, re-centred on the crest in position AND direction), external / internal, its hand (`right-hand` / `left-hand`), pitch, major / minor Ø, both flank angles, roundness, and the ISO 68-1 external profile it matches (the scale from the crest and the PITCH DIAMETER — never the root rounding; a fit within 2 % of an ISO 261 size reported as that size, scale = major ÷ nominal, the free fit on the next line; rms / max deviation, `NOT this profile` past 1 % of the pitch) — then every SCREW / HOLE pair of one pitch and hand (bodies compared coaxially, the screw centred axially): flank gap (smallest distance between the profiles), axial play, engagement, crest and root gap (radial); sizes that fit with different hands are `not a pair`. A body without a thread is a `thread: none — <why>` line (a failed ray query is `thread: not measured (E0792)`, a flank the profile does not resolve `flanks not measured (E0792)`). Deterministic text; 10–30 s per threaded body (about 3000 exact rays). Exit `0` read, `1` a rejected design / unreadable file, `2` usage (also a `--ray` / `--axis` point more than 10 km out), `3` no OCCT or a requested measurement failed (`E0792` on stderr naming the body and the option; the report marks the place `not measured (E0792)`). |
| `datum lookup <PATH> --at x,y,z [--json]` | What lies at a point: the distance to the nearest surface, the part, the construction step that MADE that surface (`bore (cylinder)`), where its builder stands in the source, the calls and loop passes that led there, and the exact surface (a bore's diameter and axis). Coordinates are those of `datum inspect` and the exported STEP, an assembly as assembled. A point on an edge lies on two surfaces and prints both. Of a chain of more than 33 steps the middle is left out (`… 29 more steps`). Use it to turn a coordinate into a source line. Exit `1`: rejected, or nothing is emitted; `3`: the kernel could not measure it (`E0792`). |
| `datum robot-plan <PATH> -o <dir>` | Plan a ROBOT assembly: solve the connector graph, then write a plan FOLDER — `plan.json` (a deterministic per-part manifest: pick pose, seat pose, measured grasp, pick→seat motion incl. a bayonet `Twist`) plus one shaded four-view sheet per part rendered IN ITS OWN FEEDER FRAME with the grip point + jaw-close direction drawn on. `-o` is a directory (created if missing). `plan.json` is byte-deterministic; the sheets are per-machine GPU renders. Needs the `occt` feature to MEASURE grasps — without it every grasp is INDETERMINATE and the command exits `3`. An ungraspable / disconnected part is a localized `E060x` (exit `1`). |
| `datum mcp [--bind <addr:port>] [--build-timeout <s>]` | The viewer for an agent: an MCP server on stdin / stdout that shows a design in the user's browser and brings back what they say about it. Started by the agent's client, not by hand. See [Viewer](#viewer). |
| `datum configure <PATH> -o <out.gen.datum>` | Try the arguments of a part function in the browser: opens the [viewer](#viewer) with a parameter panel (no agent), rebuilds the part after every change, runs until Ctrl+C. `--bind <addr:port>` serves it to another machine. **Save** writes a **Go-style private-sibling** `fn <part>_configured()` pinning the values (no `pub` / `fn main`; no `import` unless the part lives in an imported module — then exactly the one `import` its `alias::part` call needs), so other files in the module folder call it. The entry is loaded like `build` loads it, imported modules included. `--headless` opens nothing and writes the same wrapper from the defaults + `--set name=value`. `--render <dir>` opens nothing and writes four PNGs: the shaded part (`view3d.png`) and its `front` / `top` / `right` plans with the arguments on them as dimensions. `--fn <name>` / `--fn <alias>::<name>` (a `pub fn` of an imported module) picks the function (else the FIRST `emit` in `fn main` of a call's result — `emit f(…)`, or a name or field an earlier top-level `let` bound to it, `let k = f(…); emit k.part;` — local or `alias::name` — or `E0473`); every parameter must be a number of a **named dimension** — `Length`, `Angle`, `Count`, `Dimensionless`, `Area`, `Volume`, `Mass`, `Time`, `Force`, `Stress`, `Torque`, `Stiffness`, `Density` (else `E0475`: geometry, lists, tuples) — a `Text`, which keeps its default (`--set` on it is `E0477`) — or a STRUCT argument / module `context` whose default is a CONSTRUCTOR call (`c: Cfg = cfg()`, `pub fn cfg(tb: Length = 3mm, …)`), flattened into one row per constructor parameter `c.tb` (free when constant, derived when the constructor computes it; `--set c.tb=4mm`; the wrapper writes `c: lib::cfg(tb: 4mm, …)`; LANGUAGE.md §3.7; what cannot flatten is `E0474`, a non-number constructor parameter `E0491`). `--set` takes a unit of the argument's dimension (`w=62.5mm`, `a=90deg`, `n=4`, `r=0.35`, `f=20N`/`2.5kN`, `s=30MPa`, `ar=12mm²`, `tq=1.5N·m`, `k=5N/mm`, `m=2kg`, `t=250ms`, `rho=1.24g/cm³`; a wrong one is `E0477`), the panel edits each in its unit, and the wrapper writes an exact source spelling (`20N`, `30MPa`, `12mm * 1mm`, `0.002 * (9806.65N / standard_gravity())`). A parameter is **free** (a constant default — a literal or a name-free constant expression such as `6mm * 1mm` — seeded/pinned, written to the wrapper), **derived** (a default that references an earlier param — shown live/read-only, recomputed off its drivers, OMITTED from the wrapper until you pin it with `--set`), or **required** (no default — you must supply a value or it is `E0478`). The wrapper writes exactly the pinned set, so editing a driver keeps its dependents following. |
| `datum calibrate coupon -o <coupon.datum> --size M8 [--size M12 …] [--center <mm>] [--step <mm>] [--steps 1\|3\|5\|7] [--basis iso\|pretuned]` | PRINTER CALIBRATION (LANGUAGE.md §11.4): write the marked printed-thread TEST COUPON of those sizes as a design on a BASIS (`pretuned`: datum's tested thread, `printed_thread(…, c)`; `iso`: the ISO 68-1 basic thread, `printed_thread_iso(…, c)`, default center `0.05mm`; default: the basis of the default printer of the calibration above the coupon, else pretuned; every ladder line records `basis=…`, a line without it is pretuned) (`src/calibrate.rs`, `datum_core::calibration::coupon`): per size screws standing, nuts standing and lying, one per step of the clearance ladder `center + (k − mid) × step` (default `0mm`, `0.05mm`, 5 steps), each piece's clearance written as the 4th argument; marks: grooves = the step `k`, dots = the orientation (1 standing, 2 lying); a step the builders refuse is left out (`note:`). Prints the legend (also the file's header, with machine-readable `// datum-coupon …` ladder lines). Print it with `datum build <coupon.datum> -o coupon.stl`. Only a coupon datum wrote is overwritten; a bad size / ladder / `-o` is exit `2`. The result goes into the project's `datum-printer.toml` (below: `--printer`). |
| `datum calibrate record --coupon <coupon.datum> --size M6 [--screw N] [--nut-standing N] [--nut-lying N] [--printer <id>] [--name <text>] [--file <path>] [--date YYYY-MM-DD] [--note <text>]` | PRINTER CALIBRATION: record a printed coupon's BEST PAIR (the grooves on the best screw / nut standing / nut lying) through the coupon's own ladder lines (`coupon::fit_from_marks`) into a printer of `datum-printer.toml` (`ThreadCalibration::record`: only the measured values change; prints each `(new)` / `(was …)`). File: `--file`, else the nearest one walking up from the working directory, else a new one beside datum.toml. Printer: `--printer`, else datum.toml's `[printer] default`, else the only one. A coupon is recorded only into a printer of its own basis (`basis = "iso"` in the file; missing = `pretuned`; a new printer or one without a measured size takes the coupon's), else exit `2`, unchanged. Rewritten sorted, atomically, only when it reads back; bad marks / a broken file / no printer named: exit `2`, unchanged. |
| `datum lex <PATH>` | Print the token stream (front-end debugging). |

**`--printed-threads` (`build`, `export` incl. `--target fusion`, `assembly`, `fusion-push`).**
CAD exchange files carry every printed thread as the ISO 68-1 BASIC thread of clearance 0 by
default (LANGUAGE.md §11.4, `printed_thread::iso_export_view` / `plain_view`): every STEP (`build -o
x.step`, each part's and each assembled machine's STEP of `export`, `assembly -o`) is lowered from
the export view (threaded parts a second time; a pretuned M8+ screw of clearance 0 already is that
thread, its STEP unchanged), and the Fusion export builds the plain cylinder (`d`) / bore (`D1`)
with Fusion's own modeled `ThreadFeature` (ISO Metric profile, `M<d>x<p>`, 6g / 6H; `lower/threads.rs`;
checked by `checkThreads`: type / designation / class / count, the body measured with the threads
not modeled). STL and 3MF are always the printed geometry (byte-identical), and every check runs
on it. Each STEP's report line names its threads (`ISO 68-1 threads` / `printed threads`); the main
Fusion script's header says `// threads: iso|printed`. `--printed-threads` writes the PRINTED
geometry (pretuned + calibration) into STEP / Fusion instead (Fusion: the helix solid, no thread
feature, checked by geometry); `fusion-push` refuses (exit `2`) an export whose `// threads:` line
its flag does not match. A thread the view cannot rewrite is `E0517` (nothing written); one the
Fusion lowering cannot place (under a `mirror`) keeps its plain cylinder / bore, `W0914`.

**`--printer <id>` (every command).** Every command that compiles a design builds it with its
PRINTER CALIBRATION (LANGUAGE.md §11.4, `src/main.rs` `load_calibration` →
`datum_core::calibration::discover`): the nearest `datum-printer.toml` walking up from the design
to the repository root. `--printer <id>` picks the DEFAULT printer — the one that prints every part
whose source names none (`fdm { printer: … }` always wins) — over `[printer] default` of datum.toml
over the file's only printer. A `--printer` the file does not hold (or with no file) is exit `2`; a
broken file (`E0711`) or project default (`E0713`) rejects the design, exit `1`. Every compiling
command reads it — `export --target fusion` (its reference build too), `optimize`, `configure` and
`mcp` included. The viewer passes it on to the child processes that compile the design
(`serve/child.rs` `datum`, the one place that starts their command lines); a design without that
printer is rejected there (`E0713`).

For laser-cut parts, `datum export` also writes a compensated SVG and DXF per plate.
Use `datum build <design> -o plate.svg` or `-o plate.dxf` for a single emitted plate. See
[Laser-cut sheet parts](LANGUAGE.md#laser-cut-sheet-parts) for kerf, sheet orientation,
plate verification and Fusion component attributes.

### Exit codes

| Code | Meaning |
| --- | --- |
| `0` | Accepted — and, where obligations are discharged, every one was MEASURED and passed. |
| `1` | Rejected (any Error-severity diagnostic), a measured hard-FAIL obligation (`D0001`), or a loose / colliding / obstructed assembly / geometry build failure. **This is a source target — fix the design.** |
| `2` | Usage / I/O error in the invocation itself: a **missing entry file** (uniform across `check`/`build`/`verify`/`assembly`/`export`/`bom`/`lex`), ambiguous `-o` over multiple emits (use `datum export -o <dir>` to write every part), an `export -o` that is not a directory (`E0508`) or a design with nothing to fabricate (`E0509`), optimizer arg errors. **Fix the command, not the file.** (Note: a *bad output extension* — e.g. `.xyz` — prints "geometry build failed" and is exit `1`, not 2.) |
| `3` | INDETERMINATE — a check could not be MEASURED (geometry build failed to measure, or this `datum` was built without OCCT), or FEM obligations were not run (`build`/`verify` without `--fem`, `W0800`). The design was never verified, so CI never green-lights it. **Not a source bug — do not rewrite source in response to exit 3.** |

(Note: a missing _entry_ file is caught uniformly by `missing_file_guard` → exit
`2` for `check`/`build`/`verify`/`assembly`/`export`/`bom` (and `read_source` for `lex`),
BEFORE the loader. The compile diagnostic `E0380` → exit `1` is reserved for a
broken `import` / vanished member reached _from inside_ a loadable design. See
`docs/ERRORS.md` §8 for the full per-command table.)

### Language hard limits (never generate these)

The grammar is intentionally tiny. The most common failure mode is emitting an
unsupported form — avoid it up front. From `docs/AUTHORING.md` / `LANGUAGE.md`:

- **No if-expression.** `if` is a *statement*, not an expression — there is no
  `let x = if … { … } else { … };`. (`for` is likewise a statement.)
- **No `while`, no `loop`, no `break`/`continue`, no `match`.** The only loop is
  the bounded `for` (over an integer range `lo..hi` or a list), plus its expression
  twin, the fuel-metered list comprehension `[e for i in lo..hi]`.
- **No `else if` keyword** — nest `else { if … { … } else { … } }`.
- **A non-unit `fn` needs a top-level `return`.** A `return` only inside an
  `if`/`for` block does not count — use early-return-then-fallthrough.
- **No maps / dicts / sets.** Only homogeneous lists `[T]` and fixed tuples
  `(T, U, …)`. **Tuple arity is always ≥ 2** (`(a)` collapses, `()` is rejected).
- **The spread `..xs` is valid only in a call-argument position**, and only into
  a variadic builtin (`union`, `fuse`, `assembly`, `label`).
- **A return type is a single named/list type OR a tuple** (e.g. `-> Length`,
  `-> [Solid]`, or `-> (Length, Count)`).
- **No boolean operators** (`&& || !`), no `!=`, no `%`, no exponent, no bitwise,
  no ternary. The operator set is exactly `+ - * / >= > <= < == =`. Booleans come
  only from comparisons — there are no `true`/`false` literals.
- **No globals.** The only module-level value is a `context c: Cfg = cfg();`
  (LANGUAGE.md §3.7): every function of the module reads `c`; it is passed down
  automatically, set only by name where the module is entered from outside
  (`lib::f(…, c: lib::cfg(tb: 4mm))`), never inside it (`E0123`), and no
  binding there may be named `c` (`E0122`).
- **No user types beyond `struct`** (interface signatures and records: fields read as
  `s.field`, typed as declared, `E0121` for an undeclared one; an imported module's
  `pub struct` is `alias::Name` in types and literals). No enums, type
  aliases, generics, optionals.
- **No taking a `Text` apart** — `"M6"` and `label("M", 6)` are values (LANGUAGE.md §6.4), but
  there is no `+`, `==` (`E0110`), indexing or `len` (`E0118`) of one. A part name
  `part.name = "3-BS-A-2001_Kopf";` (§7.5) and an `import "path";` stay string literals (`E0200` / `E0002`).
- **No absolute coordinates** — part positions derive from connectors
  (`connect`, `bolt`, `mesh`, `glue`, `nest`, `panel_mount`), never x/y/z. A
  located interface's locator (`provide(face, sig, locator)`) is a FEATURE
  location inside the part (like a `cut` tool), not a part position. `assembly(...)` composes placed
  sub-parts (returns `Part`); `union(...)` compounds separable solids (returns `Solid`),
  while `fuse(...)` welds them into one; a
  `Part` does **not** cast back to `Solid`.

---

## Viewer

`datum mcp` shows a design to the user in the browser and brings you what they say about it.
The user clicks a bore and writes "2 mm bigger"; you get the text together with the source line
that made the bore. You change the source, the viewer never does.

### Set it up (once)

```sh
rustup target add wasm32-unknown-unknown
cargo build --release -p datum-cli                             # → target/release/datum
claude mcp add datum -- /abs/path/target/release/datum mcp     # Claude Code, in this project (-s user: in all)
codex mcp add datum -- /abs/path/target/release/datum mcp      # Codex
```

Any other client: a stdio MCP server, command `/abs/path/target/release/datum`, argument `mcp`.
The client starts it and ends it with the session. One server shows one design at a time.

### The loop

1. `open(design)` builds the design and returns a link. Give the link to the user.
2. Get their message: from `inbox`, or it arrives by itself ([below](#how-messages-reach-you)).
3. Edit the `.datum` source at the line the message names.
4. `show()` builds what you edited. On `REJECTED`, fix the errors it prints and call it again.
   The viewer does not notice edits by itself.
5. `reply(message_id, text)`: what you changed, in a sentence or two. Answer every message.

`show` only builds. It proves no clearance, joint or strength: run `datum verify` /
`datum assembly` before you call a design right.

### Which tool for what

| You want | Tool | Without the server |
| --- | --- | --- |
| the source line and the face at a coordinate | `lookup` | `datum lookup <PATH> --at x,y,z` |
| a gap, diameter, angle, length | `measure` | `datum inspect <PATH> --ray …` |
| wall thickness, depth, what is inside | `section` | `datum inspect <PATH> --section x=0` |
| an overview of a design you do not know | `render` | `datum draw <PATH> -o x.png --color-by part` |
| what the user saw when they clicked | `user_view` | |
| the user to look at something | `layout` (hide, highlight, camera, cut) | |
| to show how it goes together | `layout` (`explode`, `step`) | `datum assembly <PATH>` prints the verified order, with the steps of a mechanism, bolts or springs; `datum draw <PATH> -o x.pdf --exploded` is a sheet of it |

Measure instead of judging a picture. `render` gives every part one flat colour and a legend with
names and source lines; sizes and gaps are not to be read off it.

The volume `measure` gives for a part counts what its solids share once. Where they overlap, that can take
minutes (printed threads), at most the `--build-timeout`. A client that gives up waiting does not stop it:
call `measure` again later. Where the volume is known only between two bounds, or could not be measured in
time, the answer says so; the area and the box are there all the same. An answer without a word about the
volume is about something that has none to tell: an open surface, or a mesh that does not say what is inside.

A build can warn that a part cannot be shown (`E0471`), or that an assembly is shown without its
bolts, nuts and springs. `measure` then refuses that part and every group it belongs to and names
what is missing, because the numbers would be those of the rest. Measure the other parts one by one.
`lookup` and `section` answer about the rest and start with `Without …`, which names what is missing: it
may lie right there.

`user_view(message_id)` gives one picture per thing the user selected, in the order of the clicks,
each from their camera at that click and with their cut; for a message without a selection one
picture of their view. What they measured on a build that none of these shows has a picture of its
own. Use it when the words and the facts in the message do not settle what they
mean. The first pick is red, the second blue, in every picture; the other steps of their parts are
light, cut material is dark gray, a ring with a cross marks the click, and the text before each
picture says what every colour is. Only the parts something was selected in are drawn;
`others = true` draws everything the user saw. The pictures are of the build the user clicked on,
also after `show`, and can be had until you `reply`. One answer has at most 8 of them; it says
what is left out, and `first = 9` gets the next.

`layout(explode = 0.6)` pulls the parts of an assembly apart, each along the way it goes in; with
`explode_by = "groups"` the groups the source makes come apart first and then open.
`layout(step = 3)` shows step 3 of the mounting and tells you its text and how many there are; when
the design emits several assemblies, `step_of` names the one you mean. Give `explode` or `step`, not
both, and no `section` with either. A step is shown until the next build, which begins with all parts
in place. The first `step` after a build waits for the search for the mounting order, which takes
minutes for a big assembly and is stopped after six times the `--build-timeout` (30 minutes without
the option). A client that gives up waiting does not stop it: call `layout` again later. `show` never
searches, and `explode` does not wait: it starts along the connectors and takes over the proven ways
when they are known. When there is no order the answer names the stuck parts, and only `explode`
works; with values the user tries that is said of the model with those, and the source was not
judged. A message from such a view says so: which step and its text, or how far exploded and whether
the ways are proven, or still those of an earlier build. Its positions are those of the assembled
design, not where the user saw them, while `user_view` draws the parts where the user saw them.

Name things by part (`cover`), construction step (`blank`), source line (`plates.datum:16`) or id.
An id carries its build: `face:7@1` is face 7 of build 1. Ids change with every build and an old
one is refused, so get a new one with `lookup`. In a `layout` a face stands for the whole step that
made it, and what an id named stays hidden or marked over rebuilds.

A message can carry measurements the user attached ("make this 10 mm"): `Measured:` with the
number, dx dy dz, whether it is exact, and for both ends the coordinates and what they lie on (part,
step, source line) like a pick. It is called exact only when the geometry gave both places. When the
user chose one by eye, also on a face or an edge, or on a cut they moved with the mouse, it says
"not exact": the number is right for the two places, but nobody meant them to 0.01 mm. A point "in
free space" lies on nothing: its plane and its height above that are said instead, or what it is
level with. `user_view` draws the line black with a white rim.

An answer that starts with `STALE` is about older source: a file of the design (an import, a STEP
file and `datum.toml` count too) is not the one the last build read, also when an older version was
put back, a `.datum` file was added to a module folder, or the last build failed and it is not
certain that only [values the user tries](#values-the-user-tries) are why. A file that was only
touched or saved again as it was is no change, nor is a new design with a `fn main` of its own beside a
design that is one file. Call `show` first if that matters.

### Values the user tries

The user has a panel with the parameters of the design: those of its contexts (`c.tb`), the
defaulted parameters of the functions `fn main` emits, and the numbers in those calls. They drag a
slider or type a number and see the model with it, while they drag if builds are quick. No source
changes by that, and there is no button for it: you write the values they want to keep. You see:

- **A message with values**, when the user presses "Send to agent". It names for each value the
  place (`plate.datum:3:21`), the expression there, the old and the new value, and says when a
  formula stands there: a number in its place follows the other values no more. In the data they
  are `parameters`. Write them into the source, call `show`, then `reply`.
- **`TRIED VALUES: build 7 was made with …`** at the start of an answer (`tried` in the data): the
  build has values the source does not have. The numbers are right for what the user sees, and not
  for the source. `show`, `lookup`, `measure`, `section`, `render`, `user_view`, and `layout` with
  `explode` or `step` say it, and a message says it of the builds it is about: what the user
  selected, and what they looked at when they sent it. "This plate is too thick" may be about a
  thickness the source does not have. Do not write such values into the source unasked. To see the
  source alone, ask the user to press "Reset all".
- **`TRIED VALUES FAIL: build 8 failed with …`** at the start of an answer
  (`tried_and_failed` in the data): the last good build was made from the source as it is now, and
  only the values the user tries break it. There is nothing for you to fix. The answer names them,
  and the build it is about.
- **`NOT IN THE SOURCE: the user sent you …`** at the start of an answer to `show`
  (`not_in_the_source` in the data). Values you have got are over with your next `show`: from then
  on the viewer has the source's. This names those the source does not have. Put them in, or tell
  the user why not. Values the user has not sent you stay on their screen.
- **`REJECTED` with `TRIED VALUES` before it**, or `STALE` with them: the source is another one too
  since the last good build, so it may be that or these values. `datum check` looks at the source
  alone.

With several calls of a function in `fn main`, a parameter has the number of its call in its name
(`plate@2.w`), or the name of the `let` it is bound to (`plate@left.w`). A number means another call
as soon as one is added before it. So when you change those calls and it is not certain that the name
still means the same one, a value the user holds there is dropped, their page tells them, and
`NOT IN THE SOURCE` does not mention it. With a `let` for each call that does not happen.

`open(design, function)` shows one part function alone, with a panel for its parameters. The user
can send you the values there too, or save them. Save writes `<function>.gen.datum` next to the
design (`alias-part.gen.datum` for `alias::part`, and `<file>.<function>.gen.datum` in a folder of
designs with a `fn main` each, where another one can have a part of that name); the answer says
which file. Take the values over into the source. If a second design with such a part came later,
the values in `<function>.gen.datum` are not taken over, since they may be of either, and the answer
says so. An earlier file of that kind gives the panel its values back; those the part has no
parameter for any more are dropped, and the answer says which. Save never replaces a file that
somebody has changed by hand, nor the values of another part that is still there, or may be: a
design beside the file has errors, for example. Other numbers in the file are no such change: the
panel takes them over. A text written into it is one: write it in the source instead.

### How messages reach you

**`inbox`** works in every client. Call it when you would otherwise end your turn. It waits 50 s
(`wait_seconds`, at most 1500); empty is normal, call again. Nothing is lost between two calls.
Claude Code moves a long call to the background and wakes you with its result, so there one
`inbox(wait_seconds = 1500)` is enough.

**Push** works only in Claude Code and only in a session started like this (a research preview;
`datum` is the name given to `claude mcp add`):

```sh
claude --dangerously-load-development-channels server:datum
```

It asks for a confirmation at every start, and `claude -p` ignores it. The first message comes as a
notice that asks you to call `inbox` with a `push_code`. Do that once: it proves that pushes
arrive, and from then on every message comes in full by itself.

### When something is wrong

| What you see | What to do |
| --- | --- |
| "message 3 has not been read yet" | `reply` before `inbox`. Read it first; it is still in the queue. |
| `CRASHED` | A bug in datum or the kernel, not in your source. The answer and the log have the last lines it wrote. Run `datum build <PATH>`: if that fails too, undo or simplify the last change. |
| `TIMED OUT` | The build took longer than 300 s. Show one part with `open(design, function)`, or register the server with `--build-timeout 900`. |
| "the search for the mounting order was stopped" | It may take six times as long as a build, 1800 s without the option: a larger `--build-timeout`. `layout(explode = …)` works without it. |
| The user wrote, the agent got nothing | The page says "Agent is not listening": the message waits, tell the agent to call `inbox`. `claude mcp list` must say `Connected`. For push, the session must have been started with the flag above. |
| "The server sent something this page could not read" | The page has asked for it once more already, in vain. The next build brings what is missing. If the note comes again, the log says what was wrong. |
| "This page is out of date" | The page is from another version of datum than the server. Reload it. |
| "Connection lost", "datum does not answer" | The agent's session has ended and the server with it. `open` in a new session gives a new link. |
| "cannot listen on …" | Another viewer has that `--bind` port. Take another one, or leave `--bind` out: it then takes a free port. |
| "cannot make a folder for the builds' files" | `$TMPDIR` (or `/tmp`) is missing, full or not writable. |
| You built datum again | A running server stays the old version. Start a new session. |

The log is `~/.local/state/datum/mcp-<pid>.log` (`$XDG_STATE_HOME/datum/` when that is set);
`datum configure` writes `configure-<pid>.log` there. It holds the conversation, so only you can read
it. Every start deletes the logs there that nobody has written to for 7 days and whose server has
ended.

**From another machine:** register the server with an address others can reach, and open
`http://<this machine>:8123/` there. There is no password, whoever reaches the port can use it.

```sh
claude mcp add datum -- /abs/path/target/release/datum mcp --bind 0.0.0.0:8123
```

---

## Working on the compiler

You are modifying the Rust compiler. The whole compiler is `datum-core` (no
OpenCASCADE dependency); `datum-occt` is the geometry FFI; `datum-cli` is the
`datum` binary.

### Workspace module map

```
crates/datum-core/    library: the whole compiler (no OCCT dependency)
  src/
    token.rs lexer.rs        logos lexer → tokens (+ every `//` comment, recorded)
    string_lit.rs            the escapes of a string literal, read (E0541) and written back (`quote`)
    doc.rs                   `///` doc comments attached to fn parameters / struct fields / contexts: a parameter's DESCRIPTION (E0960)
    ast.rs parser.rs         chumsky parser → AST (ast/walk.rs: every expression below a node)
    units.rs types.rs        dimensions (f64 + exponent-vector Dimension, unit suffixes) and the type lattice
    typeck.rs                dimensioned type checker (typeck/text.rs: what `label` prints, what a `Text` is not)
    ir.rs eval.rs            fuel-limited evaluator → normalized design IR
    eval/segments.rs         `segment_path` (`path_line` / `path_turn` / `path_bend`, optional clothoid transitions) kept as authored in `Path::Segments` (E0528)
    eval/params.rs           the parameters of the exported function in a parametric run: free, or derived by a default formula
    eval/call_texts.rs       the texts the calls of a function pass, by value (which emits differ in more than numbers)
    eval/text.rs             `Text` values: literals, `label`, the numbers printed in a text and their tracking (`ParamRecord::texts`)
    eval/font.rs             the fonts a module binds with `import_font`, read by module.rs (E0544)
    param/ (mod.rs expr.rs)  parametric export, phase 1: the hash-consed expression graph over a part fn's parameters + the evaluator's symbolic shadow of every number, guards, structural params (`Design::param`, `compile_parametric`, E0901); text_widths.rs: which numbers hold the width of a text, found by moving the width
    gear.rs                  involute gear geometry helpers
    module.rs                Go-style module loader (import, pub visibility)
    naming.rs                part names (`part.name = "…"`): plain-name rule, distinct-part checks, the project file `datum.toml` (convention; `[tree]` folder rules, E0950), the name registry (E0200–E0210, W0200–W0202)
    partlist.rs              the part list `datum names csv`: `[partlist]` columns of datum.toml (E0965), rows, CSV for Excel, registry dates (W0965, W0966)
    part_list.rs             the part list of the exploded sheet: what every body of one assembly is called and which are the same thing, by the names and rules of the bill of materials and the print plan
    context.rs               module `context` parameters: lowered to leading fn parameters + passing at calls (E0122–E0128, N0002)
    text/                    label.rs: a number as `label` prints it (W0542); the letters of a `text_profile` as exact areas (outline.rs: loops of lines, arcs and Bézier curves, their box and area; union.rs: areas that overlap become one outline, in the plane and exact; lettering.rs: the technical lettering, a table of centre lines per character, its spacing and widest strokes, golden outlines in lettering/snapshots/; stroke.rs: the outline of a round pen along lines and arcs; font.rs: a font file (`import_font`), its letters and kerning; direction.rs: letters that run to the left, and no text both ways (E0540); call.rs: the arguments of `text_profile` / `text_width`, options by name (E0542); content.rs, size.rs: which texts, heights and strokes can be set (E0540, E0543); layout.rs: lines, tabs, `align`, what a text costs in fuel; kept.rs: each technical letter made once per evaluation; solid.rs: `extrude`, one group of separate solids, each shape built once; kernel tests datum-occt/tests/text.rs; mirrored.rs: a text that comes out mirrored, W0540; centres.rs: the centres of letters that fall out of the finished part, W0541, tests datum-occt/tests/text_centres.rs)
    tune.rs                  the numbers of a whole design that can be tried out without a file: which expression sets each (`discover`), other values in the loaded program (`apply`), what every formula comes to (`resolve`)
    geom.rs geom_stub.rs     geometry backend trait + OCCT-free stub
    geom/fem.rs              FEM contract: FemCase → GeometryBackend::structural → FemOutcome
    geom/memo.rs             backend geometry memo (P2): structural key → one kernel build, private copies
    geom/display.rs          what a backend gives the viewer: PlacedMesh (a body's DisplayMesh — triangles by face, exact face / edge facts — in its own frame with a key, and where it stands), closest points, single closest points, single exact points (GeometryBackend::display_meshes, closest_points, point_on, …)
    geom/origin.rs           face origins: which construction node made each face of a lowered shape (GeometryBackend::face_history per kernel operation → OriginTable, relative, kept with memo slots / cache entries / worker bundles → face_origins)
    geom/parallel.rs         parallel lowering: closed member sub-trees lowered on worker backends, adopted in walk order
    geom/brep.rs             BrepDesc: a built shape's exact B-rep as kernel-neutral data (GeometryBackend::describe_brep) — the frozen bodies of a parametric export
    tree_walk.rs             the walk down the tree of a part that knows where each shape stands, through `move`, `rotate`, `mirror` and patterns (printed threads, texts)
    assembly.rs              connector-pair graph solver
    assembly_collision.rs    collision detection
    retention.rs             nest retention + pin / guide slide-off proofs on the solved geometry (E0366); retention/groove.rs: a rail tenon's capture in its groove, a plane certificate on exact rays; retention/travel.rs: the run-off proof of a `rail_along` carriage, or of the track over a fixed one (a stop before either end of its path, its capture in the path's sections); retention/follow.rs: that capture between two sections, the guide's walls followed along the path by exact rays
    insertion.rs             insertion-order solver (keyed-joint turn + snap certified interference); its pairs judged on meshes in parallel
    insertion/hardware.rs    bolts (with washer) and panel nuts as items of the order: their places (`Hardware`, shared with the spring search), ways, tool room, threads; `HardwareStep`, `StuckHardware`
    insertion/dismantle.rs   the state of a located assembly taken apart: verdicts (`Judge`), what has left in which order (`Dismantling`), hardware moved to its earliest place
    insertion/reach.rs       whether a bolt gets as far as the part it is screwed into, from where its head sits (`Reach`): the one rule of all three searches, asked before any of them
    insertion/stack.rs       bolts without a position (on the `+Z` stack axis) brought into the order of an un-located assembly
    insertion/aboard.rs      `reference(…)` geometry fixed to a part or nested with it goes along with it and is in the way wherever that is (`Aboard`; one rule for every search: ask `with_hardware` / `along` what moves, `present` what is in the way); set apart, with a step of its own, where nothing gets in otherwise. `LocatedGeom::reload` is the one place that changes what goes along: it brings ways, hardware and memos up to date
    insertion/bench.rs       a group put together on its own before it goes in as one unit: how each part and each bolt comes off it there, past what else is on it (bought parts included)
    insertion/links.rs       a link of a ride's chain put together with what it carries, on the bench, along its mates or where the faces round a part lead it (`Leads`)
    insertion/threading.rs   a `rail_along` carriage threaded out along its path to an open end, or the track off its carriage(s), alone or as one unit with what it still carries (put together on the bench first), the bolts between and the environment geometry on them included; only what leaves moves, posed without the solver (certified by motion_check::travel_clearance); `Replay`, the same run for the mounting steps
    insertion/pieces.rs      pieces of a body without a collision mesh (an import with a face the mesher cannot follow), cut out once for all sweeps in one place
    insertion/rigid_path.rs  the last resort of a stalled order: a bounded search for a path with turns, certified over every interval (work counted in mesh judgements)
    insertion/advanced.rs    that search on an assembly state: single parts, pre-assembled groups, and up to two ranged joints opened and closed again within the step
    insertion/fastener_path.rs  a printed screw tilted out after its threads are clear
    collide.rs               mesh collision for the sweeps: per-part meshes with a measured deviation, BVH distance / crossing / penetration queries, overlap proofs and volume estimates; three certificates for the joint proofs (`proves_overlap`, `clear_of_region`, `starts_outside`)
    joint.rs                 retained joints: ball_joint/hinge_joint sizing, proofs, kernel cross-check, attachment
    joint/surface.rs         the free motion of a joint's mover proven from its body's surface mesh, cell by cell; the kernel cuts the body only where that proves nothing, so small detail far from the joint costs next to nothing
    joint_lock.rs            W5c locked snaps (snap_locked) + rigid snap pegs (peg_joint): collar/pawl sizing, strength + lock proofs
    joint_tongue.rs          W5d tongue snaps (tongue_joint): a rigid attachment locked by its own geometry — sizing, seat/tongue geometry, strength + play proofs, kernel keep-out
    dovetail.rs              dovetails (dovetail_joint / lap_dovetail + joint(socket, tail)): a split part's tail on a 45° stop ledge, or the opposed tails of a stacked lap (stop = the lap face; `supported`) — geometry, the analytic undercut / fit / strength / printable proofs (check) and the measured ones (`datum assembly`, its dovetail table), E0793–E0799, W0787–W0789
    route.rs                 W6 kinematics math: kernel-exact point-path spine, proven arc length, chain closure + tensioner, certified motion sweep (+ joint ranges in each joint's frame)
    areas.rs                 filled areas of a flat drawing (a sketch of letters, a laser contour): each a loop of lines and arcs with holes, apart from each other or nested in a hole (`check_areas`)
    laser.rs                 the cut paths of a laser plate: the contours moved by half the kerf, the proof that the beam reaches every edge (corners down to 15°, no slot narrower than the kerf, E0512), SVG and DXF
    segment_path.rs          the exact spine of a `segment_path`: lines, arcs and spline-sampled clothoids in arc length, their upright frames, and the pieces the kernel sweeps (`GeometryBackend::sweep_segment_path`: prisms, solids of revolution, guided pipes)
    path_frame.rs            PATH FRAMES (pure Rust, kernel-free): `Rail::frame(s)` = exactly the frame `sweep` seats a profile in at arc length s (point paths via `route`, segment paths via `segment_path`, arcs, helices, `sub_path` windows), the locus of a frame-fixed point (true arc length), stations along it, a dense trace, the sweep fold test, `rack_layout` (`on_path`, `trace_path`, `path_stations`, `sub_path`, `rack_along`; E0520–E0524; kernel cross-check datum-occt/tests/path_frame.rs)
    path_rail.rs             `rail_along` (a keyed carriage travelling along a path: the joint's frames, motion `F(s_h)⁻¹·F(s_h+u)`, the coordinate read back by projection, straight on past an open end) and `rack_drive` (a pinion's pivot turned by the travel: the rolling advance over the pitch radius; the mesh's geometry and phase on a pose, E0525–E0527)
    ride.rs                  W6b `ride(...)`: chain resolved against the graph (link frames from the joints), closed at the build phase, link + idler placement (assembly::solve_walk), E0751–E0756
    ride_motion.rs           W6b `simulate --motion`: link kinds + proven pattern period, the joint-range/tensioner/deviation sweep, certified kernel clearance (E0757–E0759, W0750)
    ride_assembly.rs         W6b how a ride's chain is assembled: open chain one snap per joint (E0763), laid / dropped in (E0764) or threaded from an entry (ride_motion::check_threading: E0764 entry, E0765 along the path, E0766 joint range; route::Ride::threading = the open chain's certified motion); the closing-slack check is ride.rs (E0762)
    bearing.rs               what a bolt meets of a part: what its head or washer bears on (`bears`, `bearing_face`, also under a roof), how high the material round its line reaches (`highest`) and whether the part is round it or beside it (`lies`); bearing/along.rs: at what heights it closes round the line (`along`), so where the thread is; a solid is asked by the kernel, an STL is read off its triangles
    stacked_bolt.rs          a bolt without a position: the holes both parts have for it (`places`) and whether there may be others (`elsewhere`), and where its head sits when that is on the stack axis (`head_over`), for its reach, its tool and its drawing alike; which of the two parts is the upper one there (`upper_and_lower`, `orders`: rays, not boxes); stacked_bolt/cells.rs: the piece of a part that is measured at each hole; stacked_bolt/mesh_hole.rs: the round holes of an STL, read off its facets
    accessibility.rs         tool access of the finished machine, read by the mounting order (`judge_in_order`: a bolt covered later W0369), and a bolt's tool room (`ToolRoom`)
    discharge.rs             obligation discharge (Pass/Fail/Indeterminate; FEM obligations via fem_run.rs)
    fem_run.rs               FEM load case (IR) → FemCase → GeometryBackend::structural (simulate + --fem)
    fem_run/springs.rs       the requested printed-spring FEM cross-check (`spring_fem`: deflection and root strain against the analytic law)
    optimize.rs              parameter + material optimizer
    optimize/emitted.rs      what the optimizer checks, builds and weighs: every deliverable the compiler recorded, together
    optimize/mass.rs         the value of a range at which that weighs least or most
    standard.rs norms.rs     ISO/DIN norm parts
    material.rs fit.rs       material library + fit-class arithmetic
    check.rs diag.rs         static checks + ariadne diagnostics
    dfm.rs                   design-for-manufacture checks (min wall) — buildability pillar
    pipeline.rs process.rs   end-to-end driver + process annotations
    step_count.rs            what a STEP file holds, counted in its text (solids, shells, faces, outlines; every placed copy): each STEP is checked by it before it gets its name
    step_names.rs            the named product tree of a union deliverable (its STEP, `interference(x)` reports)
    shapes.rs                `Shapes`, a design's shape list with an identity: a kept `ShapeId` is read only against the list it was for
    build_chain.rs           `Design::build_chain`: the calls and loop passes each shape was built in
    inspect.rs               `datum inspect` analysis: body survey, section-curve fits, ray reports, thread fit (axis, pitch, ISO 68-1 match) + screw/hole pairs
    printed_thread.rs        `printed_thread` / `printed_thread_hole` (+ `_iso`): FDM thread clearances from tested sets, the ISO basis (`Basis`), the ISO export view of STEPs (`iso_export_view`, rewritten in place) and the plain view of the Fusion export (`plain_view`)
    calibration.rs           printer calibration (LANGUAGE.md §11.4): named printers (`Printers`, the default one's precedence `choose_default`), each a measured thread fit per size / piece / print orientation, the `datum-printer.toml` file (E0711), recording a coupon's result; the evaluator applies it to thread calls without a clearance, per part by its `fdm { printer: … }` (eval.rs `eval_printer_setting` E0713, `settle_thread_orientations`: E0712, E0714, W0711–W0713)
    calibration/coupon.rs    the marked thread test coupon as datum source (`datum calibrate coupon`), its machine-readable ladder lines and a best pair read by its marks (`fit_from_marks`)
    calibration/discover.rs  the only I/O: the nearest `datum-printer.toml` walking up from a design (to the repo root), the default printer from `--printer` / datum.toml `[printer] default` / the only printer (E0713), diagnostics with their own source map
    mechanism.rs             pivot / slide / rail / `rail_along` / rest joint coordinates, the loop solver (LM), closure residuals, the check / retention views, turn envelopes / cores, thread zones; a `rack_drive`'s checks on each deliverable's pose (E0526, E0527)
    motion_check.rs          the motion sweep: every ranged coordinate swept, moving pairs certified; `travel_clearance`: a `rail_along` carriage's run along its path, certified the same way (the run-off stop, threading)
    motion_check/            along.rs: what a `rail_along`'s path bounds between two samples, and where the samples leave it open; springs.rs: spring certificates on the sweep's samples and subdivision frontier; statics.rs: where the settled statics is certified continuously
    spring.rs                kernel-free spring specifications and applications (`SpringSite`: a force element between located interfaces, no connector edge of its own; a flexure shares its site with one mechanism joint) + the round-wire compression law
    spring/                  the other kinds: wire_ends.rs (EN 13906-2 / -3 extension and torsion springs and their end forms), strip.rs (disc and wave springs), seal.rs (O-ring face glands, geometry only), printed.rs (printed leaf and rectangular-wire coil), elastica.rs (the leaf's large-deflection solve with an optional rigid stem), flexure.rs + flexure/ (the integral living hinge: its one-print mounting, its continuous clearance)
    spring_pose.rs           per-deliverable spring poses on the finished seats, one shape recipe for the proofs and the exports (spring_pose/: general.rs the other kinds, printed.rs printed springs' bearings and roots)
    spring_mount.rs          installing a spring in the insertion order: a compression coil seated, loaded and released along straight withdrawal paths (spring_mount/general.rs: the other kinds' bounded candidates; spring_mount/hold.rs: a closing member HELD by hand until the parts that take its push are in; spring_mount/carry.rs: a closing member CARRIED home on its guides)
    spring_statics.rs        kernel-free quasi-static equilibrium of an emitted assembly: spring energy, `load`s, unilateral `spring_stop` reactions, driver effort (spring_statics/: finished.rs the measured bearing planes, numeric.rs the active-set linear algebra)
    mounting.rs              mounting instructions written from the verified insertion order (incl. maneuvers, the poses of paths with turns, and the bolts with size and count): mounting/write.rs + write/ every step's words and what moves in it (write/references.rs: which step a `reference(…)` is there from), mounting/motions.rs reads the motions off the same order (moves.rs: what they are made of; motions/chain.rs: a chain out of its line beside the machine into its track)
    mounting_pose.rs         where a spring machine emitted off its end stops is put together: another emitted pose of the same machine, or its own set back onto them, one driven slide / rail away
    profile.rs               wall + process CPU time of a phase for the `DATUM_ASSEMBLY_PROFILE` lines (`Stamp`)
    span.rs lib.rs           source spans + crate root
  tests/integration.rs       end-to-end integration tests
  tests/build_chain.rs       the calls and loop passes of `Design::build_chain`
crates/datum-cli/     binary `datum`: CLI driver (src/names.rs: `datum names`; src/calibrate.rs: `datum calibrate coupon` / `record`; src/simulate.rs: `datum simulate`; src/motion.rs: `--motion`; src/inspect.rs: `datum inspect`; src/display/: the viewer's display build, exact queries and pictures (hidden `__display-*` children, `protocol.rs`), mounting.rs: how the scene's assemblies are mounted, searched by a child of its own that compiles the same source again, `datum lookup`, `draw --color-by`, sheet.rs: `draw --exploded` (sheet/paper.rs: scale, part list and sheet size, sheet/balloons.rs: where the balloons go, sheet/sight.rs: how far apart the parts are drawn); src/display/ways.rs: which way every body comes off, read off the connectors without the kernel (`Scene::assemblies`), and the scene node of everything a deliverable has (`Placed`); src/display/user_view.rs + raster.rs: the pictures of what the user saw at a click, drawn from the scene's own triangles without the kernel, with same.rs to find a step or face of one build in another (display/tests.rs holds them against the viewer's own picking, compiled in from datum-view); src/serve/: the viewer's server: one session per design (builds in a child process, the last good scene, the files of older builds that a message without an answer or an open tab refers to, the message queue, panel.rs: the numbers of the design (`datum_core::tune`) or of one part function, and the values the user tries), the page and its WebSocket, numbers.rs: the check of every number in a message from a page; src/mcp/: `datum mcp`, the agent's tools on that session and the push of messages; src/configure.rs + src/serve/host.rs: `datum configure`; build_viewer.rs + src/web_assets.rs: the viewer compiled to wasm by the build script and embedded; src/plan_view.rs: the plans of `datum configure --render`, the tunable arguments on them as dimensions; src/mounting_pose.rs: the insertion order of every emitted deliverable, searched once per run and settled on its mounting pose; src/part_export.rs: `datum export -o` (the per-part files, staged and committed at once); src/threemf.rs: its 3MF print file per deliverable (welded print meshes, copies as build items, a deterministic ZIP); src/param_export.rs: `datum export --target fusion`; src/fusion_push.rs: `datum fusion-push` (files.rs: the export, each file read once); src/fusion_sync.rs: its update plan for an existing folder and the `--tree` moves; src/spring_report.rs: the spring proofs' report and write verdict per emitted root; src/phases.rs: `datum assembly`'s independent checks side by side, `DATUM_CONCURRENT_PHASES`, as many lanes as the memory holds, `DATUM_ASSEMBLY_LANES`; src/verdict_cache.rs: the verdict cache of the assembly checks, their printed reports replayed on an unchanged design (`DATUM_GATE_CACHE`); src/sources.rs: what a build was made from, every input that can change a shape or a verdict in one table (files, printer calibration, program, switches), for the viewer's "changed since", the mounting search and the cache keys; src/memory.rs: the available memory (`MemAvailable`, cgroup limits) that bounds the lanes and the concurrent spring roots)
  tests/cli_build.rs         CLI pipeline tests
  tests/cli_iso_threads.rs   the thread geometry of STEP / Fusion files (ISO by default, `--printed-threads`)
  tests/cli_display.rs       the viewer's builds, exact queries and pictures against the real kernel
  tests/cli_mounting.rs      the viewer's search for the mounting order against the real kernel
  tests/cli_mounting_steps.rs  every step the viewer shows, over all examples and fixtures, and its motions against the kernel: nothing goes through anything
  tests/cli_mcp.rs           `datum mcp` over stdio as a client sees it; tests/cli_viewer.rs: `datum configure` over the socket; tests/cli_configure_render.rs: `--render`
  tests/cli_export_bytes_golden.rs  the bytes of every file `datum export` writes for every example
crates/datum-view/    the viewer itself, an egui + wgpu app (wasm in the browser, native in its tests)
  src/viewport/              the 3D view, drawn by datum-render: what the pointer does, picking, the arrow that moves the cut, dimensions; snap.rs: the point one measures from (what is near the pointer, what is in sight, which goes first), border.rs: where a face ends and only its surface goes on, live.rs: measurements as they are drawn; `Viewport::set_arrangement`: bodies away from their places, picked in their own frames
  src/scroll.rs              what scrolling does: tells two fingers on a touchpad from a mouse wheel, per gesture, and what browsers send for each
  src/buttons.rs             the releases of buttons that a browser does not report
  src/app/                   everything around it: tree, inspector, messages, parameter panel, connection; measure/: the measuring tool (points.rs from point to point, things.rs between whole faces and parts, board.rs which construction plane, card.rs its panel); model_only.rs + panels.rs: the same things over the model instead of beside it; screen.rs: full screen and the keys that go one step back; unsent.rs: what the page keeps of a message when it has to start anew; long.rs: the questions that take minutes, taken back when nobody waits for them any more
  src/web.rs                 the browser's entry, compiled only for wasm32; web/touch.rs + keyboard.rs: fingers or a mouse, and the keyboard of a phone
  tests/, examples/viewport/ the view drawn without a window; `cargo run -p datum-view --example viewport` opens one with a made-up scene
crates/datum-render/  the renderer behind everything datum shows (wgpu, no egui): the viewer draws its scene with it, the command line its pictures
  src/model.rs               what is derived from a scene once: triangles, edges and bodies, and the search trees picking needs (bvh.rs); section.rs: where the cut plane goes through material; marks.rs + palette.rs: the colour and flags of every face, edge and cap; camera.rs, plane.rs (the construction plane), math.rs
  src/exact.rs               points of the exact curves and surfaces of a scene in closed form (`Solved::Ask`: the kernel has to, `Query::Point`; datum-cli/tests/cli_display.rs holds the two against each other, also in random views)
  src/render.rs, shaders.wgsl  the passes; bodies away from their places are moved in the vertex shader by a texture of poses; `draw_flat`: one pass in whole numbers, every pixel exactly a given colour
  src/offscreen.rs           (feature `offscreen`) the one graphics device of a process without a window, and a texture read back; no device is an error that names mesa-vulkan-drivers
  src/pictures.rs            (feature `pictures`) `Painter`: pictures of a backend's shapes from its display meshes, meshed as finely as the picture shows: `render_view` / `render_shaded` a colour per solid, `render_ids` a colour per face; kernel.rs: a display mesh as a scene has it (tests/pictures.rs, on real shapes)
crates/datum-view-proto/  what the server and the page say to each other: scene, picks, messages, queries (src/codec.rs: the binary scene frame)
  src/mounting.rs            how the assemblies of a scene go together (`Mounting`: steps, tracks, the way of every body) and the one home of the maths of it: `pose_at` a moment of a step, mounting/explode.rs `Explosion` pulled apart, mounting/pose.rs rigid motions, mounting/check.rs what is refused when it arrives
crates/datum-occt/    OpenCASCADE FFI (C++ shim + Rust bindings)
  src/fem.rs                 structural(): part/region STEP + facet-centroid region classification → datum-fem
  src/brep.rs                the describe_brep / brep_rebuild flat record ↔ BrepDesc (tests/brep_desc.rs: the rebuild self-check)
  src/pair_batch.rs          GeometryBackend::pair_queries(_until): many INDEPENDENT distance / separation / common-volume queries (operands placed like `locate`) answered concurrently on one context through the const OcctCtx::pair_query, in input order, bit-identical to the serial calls (geom::pair_query_serial; tests/pair_batch.rs)
  src/measure_batch.rs       GeometryBackend::measure_chains: independent chains of volume / common-volume / guide-span / planar-bearing measurements answered concurrently on one context, each chain on one worker, in input order, bit-identical to the serial calls (geom::measure_job_serial; tests/measure_batch.rs)
  src/cone_crossing.cpp      the crossing of two cones without the pieces that have no length, along which OCCT walks for ever: a constructor of the kernel, which its libraries take from the program instead (only OCCT 7.9 on ELF systems, not on macOS; tests/cone_crossing.rs)
  src/splines.cpp            the value every OCCT spline writes into itself when it is first used, without a lock: computed for each shape on its way into the arena (`OcctCtx::push`) and for each copy meshed on several threads (tests/splines.rs)
  src/viewer.rs              what the viewer asks of the kernel (geom/display.rs), with a cxx bridge of its own: viewer_faces.cpp the display meshes (the edges of a body discretised together, then triangles and exact facts face by face, on a private copy so an export's bytes never change), viewer_mesh.cpp the triangles of one face with its exact normals, viewer_closest.cpp `closest_points` (found on coarse meshes, polished on the exact surfaces, every place that may be closer followed up), viewer_point.cpp `point_on` (the exact point of a free-form edge or face that a point of the mesh stands for: middle, crossing with a plane or an edge, foot of a perpendicular)
  src/display_meshes.rs      GeometryBackend::display_meshes: a body meshed in its own frame (the shape before the assembly placed it) and kept in the geometry cache with its faces; a changed body meshes only the faces it does not find in the bodies kept before, bit for bit the mesh made from nothing
  src/measure.cpp            every volume and area, with the centre of mass and the inertia: each face integrated by Green's theorem from knot to knot (Gauss-Kronrod, halved until both rules agree) and each gap between a face and its edges closed, so that a volume does not depend on the point it is taken about; returned with its error; volume(), surface_area(), centroid(), survey(), common_volume(), the areas of FEM regions and spring bearings, and the check of every boolean read it (only the sort key of `import_assembly`'s members is still OCCT's fixed rule: other last digits would renumber them)
  src/shape_box.cpp          the box of a shape, one that holds it and is hardly larger (`tight_face_box` in bounds.cpp): the kernel's own ends too soon round a torus that stands askew, a pin rounded by more than half its radius, a surface of revolution. Everything that skips what lies outside a box uses this one, the kernel's booleans too (`NearFiller`, `FillIn3DParts` in boolean.cpp)
  src/crossings.cpp          where the faces of two shapes cross and where they or their edges come nearest, without the kernel's intersections: every face and edge as Bezier patches and curves in the hulls of their poles, cut until a pair is apart (`src/hulls.cpp`), touches or crosses in one line. What booleans, commons and distances are held against
  src/sheet.cpp              one face or edge as such pieces: an exact patch of a plane, cylinder, cone, sphere or torus, the polynomials of rays.cpp for any other surface, and whether a place on a piece lies on the face
  src/carriers.cpp           how far apart the whole surfaces are that two faces or edges lie on, by formula, where they run about one axis or along one direction: a disc in its ring has the same gap everywhere, and the search of crossings.cpp could leave no pair of pieces out
  src/chords.cpp             a curve as Bezier spans (an offset curve by the spline of step_file.cpp), and how far it lies beside its chords at most, by the hull of its poles and never by a few places on it: where a face ends in the parameters of its surface (sheet.cpp), and whether an edge leaves a region (tests/chords.rs)
  src/lost_lines.cpp         the lines a boolean lost: places where faces cross and no line cuts both of them, or the pieces on both sides of it go the same way, and pieces missing from a face; and the edges drawn there (or the poles of a ball turned away) before the boolean is made again
  src/written.rs             the one way a STEP or STL is written: staged, counted against the shape (`step_count`; triangles), then named (E0518)
  src/step_file.cpp          splines in the place of what the kernel's STEP writer has no word for (offset curves and what is swept from them), measured within 1e-4 mm
  src/meshed.cpp             the triangles of an STL or 3MF: a face without any is an error, not a hole, unless its edges fall together
  src/facets.cpp             a body that a STEP file holds as triangles only gets a plane face for each of them where the file is read: the kernel passes over a face without a surface without a word, so none may get into the arena. What the file calls a solid and is none keeps its faces without a common edge: no measurement takes them for a closed surface (tests/facets.rs, tests/facets_bodies.rs)
  src/nested.cpp             how closed surfaces of triangles stand to one another (apart, one inside the other, through one another), and whether one runs through itself: what is a hollow, what a body of its own, and what is no solid; for a tessellated STEP and for an STL (tests/facets_bodies.rs)
  src/doubts.cpp             which triangles of a closed surface may not have the body on the one side and nothing on the other, told patch by patch: where nested.cpp need not ask how often the surface goes round a place (boxes.h: which triangles are near one another, or above a place)
  src/step_solids.cpp        what a STEP file calls a solid is a body of the design, or an error that names its product: every way to read one asks here after `Facets`; and the products with surfaces beside the solids, which `import_assembly` leaves out (W0448)
  src/mesh_part.cpp          the triangles of a mesh part (an STL), corner by corner (`mesh_triangles`)
  src/overlap.cpp            what two shapes share, measured on their triangles and with its error, without a boolean: what the kernel's answer is held against where a volume, mass or weight counts what solids share once (volume_overlaps()), and the answer itself for two large meshes without a curved face; and what two solids share whose faces cross where no boolean of them is right; `shared_bounds`: between which volumes it lies, where a large round mesh meets a curved face
  src/shared_box.cpp         the box of what two bodies without a curved face share, tight: three bars that overlap in pairs share nothing at all three
  src/triangle_bodies.cpp    a body made of triangles (or of plane faces as small: a gear) is held against overlap.cpp wherever the kernel says what it shares: distance, separation and common volume (made again with lines drawn in, or measured, then an error where they still differ), cut, fuse and intersect (E0417; of many operands only those whose boxes meet are looked at); tests/triangle_bodies.rs
  src/rays.cpp               where rays cross a shape (`ray_hits`): plane, cylinder, cone, sphere and torus faces by OCCT's closed forms, every other face by a complete search on its polynomial spans (halved until a piece is clear of the ray or provably crossed once), so no opening is too narrow for it; a ray along a face or through the unclosed tip of one is moved a few 1e-6 mm aside, one that still cannot be told is an error. Every test on which side of a solid with such a face a point lies goes by these rays (`SolidSide` in shim.cpp): `classify_points`, the checks after a boolean, whether a body lies in another (`separation`), the edges and faces of a region (`fillet_in`, FEM)
  src/bounds.cpp             boxes proven to hold a vertex, an edge, a face, or a piece of one (`Pieces`: halved, first at the knots, until all pieces are clear of the other shape or two are near each other). `LongShapes` spares the kernel pairs that are apart, of a shape and a longer free-form one, with a limit on its looks tied to the pairs it leaves to the kernel: what the separation and `near_filler.cpp` leave out rests on it (tests/separation_local.rs, tests/near_pairs.rs). Compiled optimised in a debug build too (`build.rs`)
  src/near_filler.cpp        the intersection step of every boolean, with boxes that hold the faces; and for a common volume without the pairs of faces, edges and corners that `LongShapes` proves apart: small faces on a part that lies on a long swept face cost next to nothing. The same bits as with every pair (tests/near_pairs.rs, also against exact answers)
  src/shared_meshes.rs       the process-wide collision-mesh share: each meshing built once per process, keyed by every input (exact shape bytes, deflection, acceptance bound); measured refusals remembered across runs in the geometry cache (`DATUM_SHARED_MESHES`)
  tests/                     discharge, export, optimize, assembly, structural (FEM), viewer (viewer.rs) and face origin (face_origins.rs) tests
crates/datum-fem/     approximate print-aware FEM: Gmsh meshing and native FieldCraft analysis (no datum-core dependency)
  src/assembly.rs            FEM of an ASSEMBLY: members meshed separately, interfaces found geometrically (contact pairs / ties), fasteners (printed screw: tied thread + thermal preload; bolt: spring + length-node preload), two steps (preload, load), per-member gate + joint gap
crates/datum-cudss/   optional NVIDIA cuDSS acceleration for structural solves
crates/kernel/        geometry kernel in Rust, a port of OpenCASCADE 8.0.2 under the LGPL 2.1; a cargo workspace of its own (`cd crates/kernel; python3 test_all.py`), used only with the cargo feature `rust-kernel`. Rules for changing it: crates/kernel/PORTING.md
crates/datum-kernel/  the bridge of datum-occt over that kernel: the functions of `shim.h` under the same names, one module per group. Empty without its feature `kernel`. docs/design/rust-backend.md: every function, how it is made, what is still missing
crates/datum-param/   parametric export to other CAD programs (no OCCT; depends on datum-core only): the neutral ParamModel (src/model/: parameters, components, features, occurrences, connectors, evaluate), the ParamTarget trait (src/target.rs) and the writers; contract + capability table in docs/targets/MODEL.md
  src/export.rs              the pipeline of `datum export --target`: prepare (compile_parametric + check_bindings) → lower → emit (a component the target cannot build re-lowered frozen, W0921)
  src/model/loops.rs         a profile sketch's closed loops as numbers at a point, and the check that its filled areas are clear of each other (datum_core::areas)
  src/model/prune.rs         `--no-references`: the environment dropped from a model (`ParamModel::drop_references`)
  src/lower/                 the IR → ParamModel lowering: cx.rs (LowerCx: parameters, guards, every IR number's expression, frozen bodies), part.rs (lower_part: one part's shape tree as features, mirroring geom.rs) — MODEL.md §7; corpus check crates/datum-occt/tests/param_lower.rs
  src/lower/part/letters.rs  `extrude(text_profile(…))` as sketches of letters (`Sketch::letters`), frozen where a sketch cannot hold them (FUSION.md §4.3)
  src/lower/threads.rs       printed threads as the target's own ISO thread: each thread placed in its part (move / rotate / patterns walked; under a mirror `W0914`), one `FeatureKind::Thread` per copy at the end of the component
  src/lower/anchor.rs        joint anchors: the circular edge / planar face of a part's own B-rep a joint frame sits on (picked at export; Fusion's joint origins go there, JOINTS.md §5)
  src/lower/assembly.rs      a deliverable as the component tree: distinct parts (datum_core::part_plan's print rule + equal bindings), occurrences at the solved poses, br/a sub-assemblies, fasteners / panel nuts (assembly_export::hardware), installed springs as frozen operating bodies (`DeformedElement`, W0910), connectors as data, the pose check (W0920)
  src/targets/fusion/writer.rs  the Fusion 360 writer: a ParamModel as one parametric TypeScript script (runtime in prelude.rs); `emit_calls` splits it for the size of one MCP call (frozen data in `<stem>.data-NN.ts`); every component ends turned Y-up (`up`) and checked against datum's own build (`PartExpect`, `checkPart`; docs/targets/FUSION.md §12, `E0926`)
  src/targets/fusion/describe.rs  a user parameter's comment: the `///` description, the documents it changes, its range (FUSION.md §3.4, W0960/W0961)
  src/targets/fusion/documents.rs  `--documents`: one Fusion document per distinct part (`part_documents`), the INSERT / JOINTS / CHECK assembly scripts, the `--motion` scripts, the shared PARAMETERS document and the `--param-check` steps (FUSION.md §13.6, JOINTS.md §5–§6)
  src/targets/fusion/stages.rs  a main script over one MCP call split into STAGE scripts `<stem>.stage-NN.ts` (`split_stages`)
  src/targets/fusion/sync.rs  the export's side of an incremental `fusion-push`: each document's `// DATUM-DOC` manifest (identity, fingerprint, structure) and the in-place update scripts (FUSION.md §14)
  src/targets/fusion/fold.rs  constant moves folded: a box / cylinder / frozen body built at its final pose, a run of moves one move (FUSION.md §13.3)
  src/targets/fusion/letters.rs  the letters of a text in the script: every shape once, named by its content (FUSION.md §4.3)
  src/targets/fusion/minify.rs  every emitted script minified (oxc: comments and whitespace only, types kept; FUSION.md §13.4)
  src/targets/fusion/brep.rs  Fusion frozen bodies: a BrepDesc as BRepBodyDefinition TypeScript (docs/targets/FUSION.md §7.1)
  tests/fusion_golden.rs     byte-exact golden scripts (tests/golden/fusion/) of the hand-built models (tests/models/), matching .datum sources in tests/acceptance/
  tests/fusion_frozen_edit.rs  a frozen body in a saved document (FUSION.md §14.3): its stamp, the marks after it; `-- --ignored` runs the edit and update scripts against a fake Fusion (tests/js/frozen_edit.mjs, needs node)
  tests/fusion_areas.rs      a sketch of several filled areas (FUSION.md §4.3): the extrude, the structure, refusals; `-- --ignored` runs `areasOf` against a fake sketch (tests/js/areas.mjs, needs node)
  src/replay/                a model built through a GeometryBackend at a point + compare_with_datum, the CI check against datum's own build (datum-occt/tests/param_replay.rs; MODEL.md §8)
examples/             example programs (single-file + directory modules)
artifacts/            built STL + STEP outputs committed for reference
```

### Build / test / lint

`datum-core` builds with **zero OCCT** — the geometry kernel stays behind a
trait. The `datum-occt` crate (and therefore the full workspace test suite)
requires **OpenCASCADE 7.9+** installed. The FEM tests additionally require
the **Gmsh shared library**. A missing library fails the FEM gate with an install
hint (decision D10). Whatever draws (`draw --color`, `--color-by`, `configure --render`, the
robot-plan sheets, the viewer's tests) needs a graphics device but no screen and no X server:
a graphics card, or without one Mesa's software Vulkan driver (`mesa-vulkan-drivers`). Without
either those pictures are `E0471`, which names the package. `WGPU_ADAPTER_NAME=llvmpipe` draws
with the software driver, which is what CI has, where there is a card too.

Two threads that write to the same thing INSIDE the kernel show only in a kernel that was
built with ThreadSanitizer: build OCCT 7.9 with `-fsanitize=thread`, point
`DATUM_OCCT_PREFIX` / `DATUM_OCCT_LIBDIR` at it, build with `CXXFLAGS=-fsanitize=thread` and
`RUSTFLAGS="-C link-arg=-ltsan -C link-arg=-fuse-ld=bfd"` into a target folder of its own, and run
with `LD_PRELOAD=libtsan.so.2 setarch -R`. The Rust code is not instrumented, so a report counts only
where both sides are kernel frames.

`datum-cli` contains the browser viewer, compiled by its build script, so it needs Rust's
wasm target: `rustup target add wasm32-unknown-unknown` (the build says so when it is
missing). A clean build takes longer because of it; later builds compile the viewer again
only when it changed. It is compiled in `viewer-wasm/` in the target folder, in a folder of
its own for each checkout, also where several share a target folder.

Everything builds and tests **natively** — no container:

- **Ubuntu 26.04** (the dev box; OCCT 7.9.2 from apt):
  `sudo apt install 'libocct-*-dev' libgmsh-dev mesa-vulkan-drivers`. `build.rs` finds the
  headers in `/usr/include/opencascade` and the libraries in the multiarch dir
  (`/usr/lib/x86_64-linux-gnu`) on its own.
- **macOS**: `brew install opencascade` (found via `brew --prefix opencascade`).
  A boolean of two cones that are parallel along one line can still run for ever there
  (`datum-occt/src/cone_crossing.cpp`).
- **Anything else**: `DATUM_OCCT_PREFIX=<prefix>` (holds `include/opencascade`;
  `OPENCASCADE_ROOT` works too) and, when the libraries are not in `<prefix>/lib`,
  `<prefix>/lib/<multiarch>` or `<prefix>/lib64`, `DATUM_OCCT_LIBDIR=<dir>`. A lib
  dir outside the loader's search path also needs `LD_LIBRARY_PATH=<dir>` at run
  time (the rpath reaches only `datum-occt`'s own test binaries). Lookup order:
  `crates/datum-occt/build.rs` module docs.

**The Rust kernel.** The feature `rust-kernel` of `datum-occt` and `datum-cli` puts `crates/datum-kernel` over
`crates/kernel` in the place of OpenCASCADE. No C++ of datum is compiled (the crate `cxx` still brings a small file of
its own), and nothing of OpenCASCADE has to be installed. Without the feature nothing of the two crates is built. The
tests are the same for both kernels; many fail with the Rust one as long as functions are only declared
(`docs/design/rust-backend.md`).

```sh
export CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0 CARGO_INCREMENTAL=0   # as CI does: or the target folder grows to 90 GB
cargo test -p datum-occt --features rust-kernel --test measure_batch   # one test file of datum-occt with the Rust kernel
cargo test -p datum-kernel --features kernel                       # the bridge's own tests
cargo clippy -p datum-kernel --features kernel --all-targets -- -D warnings
cargo clippy -p datum-occt --features rust-kernel --all-targets -- -D warnings
cargo build -p datum-cli --features rust-kernel                    # the `datum` command
```

Every test program links the whole kernel. So build and run single test files, not all of them at once. Both builds fit
into one target folder. Only `target/debug/datum` is the one that was built last.

FEM runtime knobs (read by the OCCT backend's `structural`, never by the
evaluator): datum discovers the Gmsh shared library through the system loader.
`DATUM_GMSH_LIBRARY` selects a specific shared library file. `DATUM_GMSH` opts
into the legacy executable and takes priority over library selection. A failed
lookup returns INDETERMINATE with the install hint. `DATUM_FEM_CACHE` is the result
cache directory (`off` disables it; default `$XDG_CACHE_HOME/datum/fem` or
`~/.cache/datum/fem` — never the source tree), capped at `DATUM_FEM_CACHE_MAX_MB`
MiB (default 256, least recently used entries evicted). Entries hold the reported
numbers only (per-node fields only when a VTU is requested); a cache that cannot be
written is a warning on the result, never a lost result. `DATUM_FEM_TIMEOUT` (seconds, read by the
CLI) sets the deadline for each mesh or solve (default 600 s — an assembly's
contact solve on a big part can need more). The Gmsh worker is killed at its deadline. The native solver cancels at computation checkpoints and waits for an active library call to return; `DATUM_FEM_KEEP=1` keeps the scratch
directories (the Gmsh meshes and logs) for debugging.

Gate-verdict cache (read by the CLI only): the D13 pre-write gate's verdict — every
retained joint's kernel proofs and each jointed deliverable's insertion order, the slow part
of `datum assembly` / `verify` / `build -o` / `export` on a jointed design — is cached in
`DATUM_GATE_CACHE` (`off` / empty disables it; default `$XDG_CACHE_HOME/datum/gate` or
`~/.cache/datum/gate`), capped at `DATUM_GATE_CACHE_MAX_MB` MiB (default 256, least recently
used evicted), so a command on an UNCHANGED design (an export after an assembly, a re-run)
reuses it and says so on stderr: `note: gate verdict reused from cache (key …)`. The trust
model is the FEM cache's — the key is the exact IR (+ its manufacturing record and member-name tables), the
deliverable roots, the imported assets' contents, every proof switch (`DATUM_JOINT_KERNEL`,
`DATUM_JOINT_MEMO`, `DATUM_INSERTION_EXHAUSTIVE`, `DATUM_GEOM_MEMO`, `DATUM_MESH_COLLISION`, `DATUM_LOWERING_MEMO`, `DATUM_GEOM_CACHE`, `DATUM_PARALLEL_LOWERING`, `DATUM_SHARED_MESHES`) and every variable OpenCascade reads itself (`CSF_…`), a build-time SHA-256
of the compiler sources (`datum-core/src`, the `datum-occt` shim, `datum-cli/src`, plus the
workspace `Cargo.lock` and the crates' manifests — `crates/datum-cli/build.rs`), the OpenCascade version and the datum version; anything else
is a miss. For a design that imports a STEP which names other files it is off, as the verdict
cache below is (`crates/datum-cli/src/imported_files.rs`). FAIL and INDETERMINATE verdicts are cached too (`--allow-indeterminate` only
changes the write decision). A threaded ride also uses this cache for the circulation verdict
of the emitted assembly, including its certified link-to-structure clearance, motion report
and diagnostics. The same verdict is required when `verify` uses the ride's insertion order
to prove retained joints. The analytic proofs always re-run; a corrupt or foreign entry
is a miss; a failed store is a `note:`. Code: `crates/datum-cli/src/gate_cache.rs`, tests
`crates/datum-cli/tests/cli_gate_cache.rs`.

Verdict cache of the assembly checks (same directory, switch and cap — `DATUM_GATE_CACHE`;
`crates/datum-cli/src/verdict_cache.rs`): a command on an UNCHANGED design prints the stored
REPORTS of the slow checks instead of measuring again — each deliverable's whole `datum
assembly` report (settled motion, retention, collision, motion, accessibility, insertion order
and mounting instructions, joints, dovetails, springs, channels; not with `-o`) and the spring
checks of each emitted root (`spring_report::check_roots`: `datum verify`, the pre-write gate
of `export` / `build -o`), plus `datum assembly`'s laser plate verification. `datum assembly` also stores the spring check of every deliverable it
checked, built from its own measurements where each value is PROVABLY what `check_roots` would
measure (the same calls on the same inputs, or an equal value: `spring_report::prefill_from_assembly`),
so an export after an assembly reuses it. An entry holds the exact bytes the unit printed on
stdout and stderr and its exit code / status; they are recorded while it runs by pointing
descriptors 1 and 2 at pipes whose readers copy everything on live (Unix only). When both
streams reach ONE destination (a terminal, `2>&1`, one pipe) both descriptors point at ONE
pipe, so the combined output keeps the program's write order cold and warm (replayed to
stdout; not stored while a profile switch is set); with two destinations each stream is
recorded on its own; when neither can be proven (one file through two descriptions, two
terminals that may be one) nothing is cached. `[assembly-profile]` / `[export-profile]` lines
and the gate cache's notes on its own state (`note: motion verdict reused from cache …`) are
shown, never stored. Only a WHOLE transcript is stored: a capture that cannot start (no
descriptor or thread left) runs a live unit uncaptured and skips a silent one (the stored
spring check) instead of letting it print; a failed reader or a closed destination (`| head`:
the unit's next write then fails as without the cache) stores nothing, and output that never
reached its destination (a full disk) fails the command as `print!` would. A fatal abort while a
unit is captured (stack overflow, out of memory, a C++ `std::terminate`) can lose the last
lines, the abort message among them: rerun with `DATUM_GATE_CACHE=off` to see them. The key is the gate
cache's trust model plus everything a report reads: the datum version, the source hash (with
the workspace `Cargo.lock` and the crates' manifests: ariadne renders the diagnostics), the
build (debug / release, the `occt` feature), how the output is recorded (one destination or
two), the OpenCascade version, the exact IR with every field its `Debug`
omits, the imported assets' contents (read through the import's guard: a regular file inside
the project root; a STEP that names other files — the keyword `DOCUMENT_FILE` / `DCMFL` or
`PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS` / `PDWAD` in any case, the forms OpenCascade's
import follows to read another file — turns the cache off for the run; a unit is not stored
once an asset's file was replaced or rewritten since it was read), the SOURCE MAP (paths and
texts: diagnostics quote them),
the unit's inputs (root, name, joint rows, gate orders, force / FEM status, root index) and every
switch in the gate's list. `DATUM_CONCURRENT_PHASES`, `DATUM_ASSEMBLY_LANES`, `DATUM_SPRING_ROOT_THREADS`,
`RAYON_NUM_THREADS` and the profile switches change no printed byte and are not in the key; a run
with a trace switch (`DATUM_MESH_DEBUG`, `DATUM_INSERTION_DEBUG`, `DATUM_JOINT_PROFILE`,
`DATUM_MOTION_PROFILE`, `DATUM_INFER_DEBUG`) neither reads nor writes it. Every entry ends in the
SHA-256 of its bytes: a truncated or corrupt entry is a miss. A reuse or a failed store is said
only in the profile (`[assembly-profile] verdict cache: … reused (key …)`), so a repeat run's
output is byte-identical to a fresh one — which also means a profile of a hit shows no check
phases: measure the checks with `DATUM_GATE_CACHE=off`. A debug build caches only in a
directory `DATUM_GATE_CACHE` names (the CLI tests never fill the default cache). Tests
`crates/datum-cli/tests/cli_verdict_cache.rs` and `cli_verdict_cache_external_refs.rs` (each
STEP form that loads another file, the referenced part changed between two cached runs).

Export knob (read by the CLI only): `DATUM_EXPORT_PROFILE=1` prints, on stderr, how long
`datum export` spent compiling, lowering each part, in the pre-write gate (the joint proofs +
insertion order — run ONCE per export, and the bulk of the time on a jointed design), and
writing each STEP / STL. For a Fusion export it reports compilation, geometry validation,
the gate, obligation discharge, model lowering, each parameter check and script generation.
`datum export` lowers each structurally IDENTICAL construction once
(`joint::Canon`) and writes every copy from that solid — the files are byte-identical to
separate builds. (`DATUM_ASSEMBLY_PROFILE=1` lists the joint proofs on a line of their own — how
many joints, how many of them proven in the kernel, how many equal ones reused, and their time;
`DATUM_JOINT_PROFILE=1` times their phases.) The spring checks
of several emitted roots (`spring_report::check_roots`: spring poses, motion, mounting order,
settled retention — per emitted root, e.g. each pose of a machine; `build`, `verify`,
`simulate` and the export gate) are MEASURED by a bounded pool, a thread and kernel backend
per worker (a root's results are a function of that root alone, a fresh backend's), then
PRINTED one after another in root order: the output is byte-identical whatever the scheduling.
A thread drops its check backend before it measures another root (`release_previous_root`:
the last root's view, meshes and probes, nothing the next scoped design could reuse). Every
concurrent root holds a whole machine's kernel state at once (the 228-part Verschalung export,
two poses, side by side on a 24-core box: in turn gate 1416 s, peak 10.5 GiB — the whole
export 8.8 GiB once the previous root's state is dropped; at once gate 1008 s, peak 11.8 GiB),
so the pool is bounded by MEMORY (`memory::concurrent_jobs`): a job is assumed to hold
`memory::job_bytes` = 64 MiB per leaf member (at least 1 GiB; one Verschalung pose grew by
7.1 GiB, ≈ 32 MiB per member), the largest jobs must fit together into three quarters of
`MemAvailable` (at most what the process's cgroups still allow: a container's or a CI job's
memory limit — its own cgroup and each ancestor its mount in `/proc/self/mountinfo` shows, v2
and v1; a limit set outside that view is not seen, TODOS.md — `memory::Memory::now`), at most one job per four cores; memory that cannot be read means one at a
time. On a 16 GB laptop the roots run one after another. Knob (CLI only):
`DATUM_SPRING_ROOT_THREADS=<n>` measures at most `n` roots at once (`1`: in turn, each
reported before the next is measured); unset / `auto` is the memory bound. A measured root with
a mounting order to search searches it on its own lane (a thread with its OWN backend, beside
the root's motion check; the same order) unless `DATUM_CONCURRENT_PHASES=off` — the least
memory is `DATUM_SPRING_ROOT_THREADS=1` together with `DATUM_CONCURRENT_PHASES=off`.
With roots running at once, the process-wide `[assembly-profile]` counters (settles, mesh
judge, kernel probes) add up every concurrent root's work; their per-root lines interleave.
Once the gate admitted the design the export drops the gate's check backend
(`release_check_backend`), then a mechanism's global assembly STEPs are PLANNED (members
lowered at their solved poses, a fresh backend each, under the same memory bound) on worker
threads while the parts are staged, and WRITTEN into the staging directory after them
(`part_export::AssemblySteps`); a refusal never starts them. The shim's `exchange_mutex`
serializes the STEP transfers, so only the planning runs in parallel.
`DATUM_FUSION_CALL_BYTES=<n>` (read by the CLI only) is the size of one script call for
`datum export --target fusion` (default 30000, the Fusion MCP's limit): a larger script moves its
frozen bodies' data into `<design>.fusion.data-NN.ts` (`datum-param` `emit_calls`).

Retained-joint knob (read by the CLI only): `DATUM_JOINT_KERNEL=off` runs the joint proofs'
kernel half on the stub backend — those proofs read INDETERMINATE (exit 3 before any write,
unless `--allow-indeterminate`), never a pass. Used by the D13 enforcement tests.

Mesh collision (`crates/datum-core/src/collide.rs`): the SWEEPS of `datum assembly` — the
insertion-order search and its maneuvers, a keyed joint's turn, the retention lift probes, the
motion check — and the collision check's apart pairs are judged on triangle meshes instead of a
kernel boolean per sample. Each part is meshed once (a private copy at 0.005 mm, its deviation
MEASURED against the surface; over 0.0125 mm it is meshed again at a quarter of that deflection,
and only a part still over keeps the kernel — the ladder below). A curved face whose BRepMesh
figure is over the bound takes a PROVEN two-sided bound when that is smaller (second-derivative
bounds from B-spline control nets, closed form for cylinder, cone, sphere and torus; a face it
cannot prove keeps the figure), and on a swept wall (a B-spline face of degree ≥ 4) a triangle
still over it has only its interior edges split (boundary polygons and UV seams keep their
nodes, so adjacent faces still mate) before the finer retry (`datum-occt/tests/mesh_bounds.rs`). A pose is apart (with
a certified gap), a contact within 0.025 mm, a PROVEN overlap above the allowance (disjoint balls
inside both meshes), decided by an ESTIMATED overlap volume that clears the allowance twice over,
or left to the kernel boolean exactly as before. Disagreement with the boolean is only possible
within the deviation band — below any printable clearance. The insertion search judges a
member's pairs in parallel (rayon) and replays the reference search's decisions in its order;
an undecided sample is measured by the kernel only when no proven collision decides its sweep.
The joint proofs take certificates from the same meshes, never an estimate: a lifted ball or pin
that provably overlaps its receiver (`collide::proves_overlap`: a blocked probe of the cross-check), a
part provably clear of a swept envelope (`collide::clear_of_region`), and, where the envelopes of a
body's whole surface are clear, that the part does not start inside the body
(`collide::starts_outside`, see `joint/surface.rs`); that a joint opens (`E0735`)
or that bodies collide (`E0734`) is only ever the kernel's finding.
`DATUM_MESH_COLLISION=off` (or `0` / `false` / `no`) measures every sample with the kernel as
before; `DATUM_MESH_DEBUG=1` prints rejected meshes and every sample left to the kernel;
`DATUM_ASSEMBLY_PROFILE=1` adds the judge counts; `DATUM_INSERTION_DEBUG=1` prints, per stalled
pass, every candidate withdrawal of each stuck part with all its blockers, and the maneuvers
tried and applied. `datum assembly`'s checks on the main thread (the motion check, retention,
accessibility) share one backend,
so a view lowered once (the lowering memo, `geom::LoweringMemo`) and its meshes are reused.
`DATUM_LOWERING_MEMO=off` (or `0` / `false` / `no`) lowers every view again — same report (`cli_lowering_memo.rs`).
The checks that read no other check's result — the collision check, the insertion-order search
and the dovetail proofs — run side by side with them, each on its own thread with its OWN
backend (`crates/datum-cli/src/phases.rs`); the report waits for each where it prints it, so
stdout, stderr and the exit code are those of the sequential run (`cli_every_design.rs`
compares both on every example and fixture). The motion check itself runs in two
halves (`motion_check::check_motion_on_lanes`): its RIGID half (samples, midpoints, pairs) on
the main thread, its SPRING half (the spring scene, each sweep's spring checks and statics
bounds, a living hinge's certification) on a side lane with its own backend, started once the
main thread has lowered the views (a cold run's side lane reads them back from the geometry
cache). The side lane takes each sweep's samples as they are solved and the main thread's
content-keyed memo answers (`GeomMemo::answers`: the spring fits), hands its scene's retention
memo back (`retention::adopt_thread_memo`), and the halves are merged in sweep order
(`datum-occt/tests/motion_lanes.rs`). Each lane runs its parallel batches on a rayon pool of
its own: rayon's workers take a job injected from outside their pool only once no worker has
stealable work left, so a lane sharing the global pool would wait for the motion sweep's
batches. It costs one lowered view per running lane in memory (2 - 3 GB more for the side
lane on the 228-part Verschalung; warm, on a busy 24-core box, before refusals were
remembered: every lane 109 - 119 s, peak 10.6 - 11.3 GB; the insertion lane only 113 - 120 s,
9.5 GB; none 162 - 187 s, 8.5 - 9.1 GB), so `datum assembly` runs as many lanes as the
available memory holds (`phases::plan`, `memory::lanes_that_fit`: the checks assumed to hold
`CHECKS_BYTES_PER_PART` per part, each lane `LANE_BYTES_PER_PART` more, all within three
quarters of `MemAvailable`, bounded by the cgroup limits as above; memory that cannot be read
keeps every lane). The insertion search's
lane is given up last, the spring half's first; a check without a lane runs on the main thread
at its place. `DATUM_ASSEMBLY_LANES=<0-3>` (read by the CLI only) sets the count (`auto` /
unset: the memory bound); the report is the same for every count. The backends share their
collision MESHES (`datum-occt/src/shared_meshes.rs`). A part's collision mesh is a LADDER of
meshings (`OcctBackend::obtain_meshes`: at 0.005 mm, then — no collision mesh — at a quarter of
it), and each MESHING has a key of its own holding every input it depends on
(`shared_meshes::mesh_key`): the SHA-256 of its shape's exact bytes without its location
(`exact_brep_write`, the geometry cache's serializer), what of the shape is meshed
(`shared_meshes::MeshOf`: the whole shape, or its solids alone — the solids-only mesh of a part
with loose geometry, `GeometryBackend::solids_collision_mesh`, built along the same ladder from
a private copy), the deflection and the acceptance bound (`MAX_MESH_DEVIATION_MM`) by bit
pattern — so a mesh or a refusal at one deflection, or of the whole shape, never stands for
another. The pose is no input (the triangles are in the shape's own frame): each handle
places the shared mesh at its own location. A meshing is built once per process by whichever
backend claims its key first — the others build their own claims first and then wait for it —
and handed to every backend (an `Arc`, held weakly by the share: it never keeps a mesh alive
by itself). A backend NEVER waits while holding a claim: a claim that passes to it while it
waits (the builder released it) is built and settled before its next wait
(`shared_meshes::wait_each`; `wait` releases any claim still held), and a ladder's next step
is claimed only in the next round, once every claim of the round is settled — so no two
backends wait on each other. Only an outcome that is a function of the key is shared (the
mesh, or a measured refusal); a kernel failure releases the claim (the Verschalung: 290 meshes
built instead of 770 - 840, about 8 % less CPU). A measured REFUSAL (a deviation above the bound,
or triangles that make no collision mesh) is also recorded in the persistent geometry cache,
one record per meshing (under `shared_meshes::refusal_key` of its key, behind the cache's salt
of every source and version; only for a shape whose bytes read back exactly), and a later run
settles that meshing as refused without meshing: on the Verschalung one B-spline part was meshed
at two deflections, both above the bound, in every run (about 19 s of meshing and a 3.5 GB
transient), and a tapered part refused at the coarse deflection goes straight to the fine one;
warm, the meshing drops from 25 s to under 5 s and the peak with every lane from 10.9 - 11.6 GB
to 9.0 - 9.8 GB (in sequence 8.9 GB to 5.8 GB). A lane gives the memory its finished checks freed back to the system
(`memory::give_back_freed`, glibc `malloc_trim`), so the checks still running do not grow on
top of it (the insertion search's plateau: 5.1 GB instead of 7.4 GB). `DATUM_SHARED_MESHES=off`
(or `0` / `false` / `no`; in the gate key) has every backend mesh its own parts; the refusal
records follow the geometry cache alone (`DATUM_GEOM_CACHE=off` too: none is read or written)
(`datum-occt` `shared_meshes_are_exactly_the_meshes_each_backend_builds`,
`refusals_are_remembered_across_runs_through_the_geometry_cache`,
`a_remembered_refusal_skips_the_meshing`, `one_shape_meshed_three_ways_has_three_keys_and_three_meshes`;
`tests/separation_local.rs`).
`DATUM_CONCURRENT_PHASES=off` (or `0` / `false` / `no`)
runs every check on the main thread in report order (also the way to get a debug trace —
`DATUM_MESH_DEBUG`, `DATUM_INSERTION_DEBUG` — that is not interleaved with the other
checks'); it also makes the spring checks of the export / verify / build gate search each
root's mounting order after the root's motion check, on the root's own backend, instead of on
a lane with a backend of its own. `DATUM_ASSEMBLY_PROFILE=1` prints each
phase's wall time AND the process CPU time over it (`12.345 s (cpu 45.6 s)`,
`datum_core::profile::Stamp`); with concurrent checks a phase's CPU includes the others' over
the same window — `DATUM_CONCURRENT_PHASES=off` gives the exact per-phase split.

Geometry memo (P2, `crates/datum-core/src/geom/memo.rs`): the lowering builds each
STRUCTURALLY identical unplaced subtree (same builder kind, bit-identical parameters,
same profiles/paths, same inputs' structure; a closed subtree of pure-geometry kinds —
never `union` / `fuse` / `cut_opt` / imports) ONCE per backend and hands every other
instance a private deep copy kept OUTSIDE the truncatable shape arena. The IR, shape
ids, assembly membership, connectors and placements are untouched — 128 identical links
stay 128 members. On by default for the OCCT backend; `DATUM_GEOM_MEMO=off` (or `0` /
`false` / `no`) turns it off. Results are identical either way (the
`datum-occt/tests/build_ways.rs` gate compares both modes on every example, byte for byte;
`geom_memo.rs` and `datum-cli/tests/cli_geom_memo.rs` on many identical parts), only the kernel
time differs. The same switch
covers the spring checks' reuse: a lowered spring body's single-solid check by content digest,
a printed coil's fit (end planes, radial envelope) by content digest plus every bit of its
placement and envelope (`GeomMemo::measured`; the key must carry every input of the kernel
calls), and a motion sweep's finished-pose spring measurement reused where only members the
springs' proofs never reach moved (`motion_check/springs.rs` `MeasureRecord`; gate
`datum-cli/tests/spring_sweep_reuse.rs`).

Geometry cache (P4, `crates/datum-occt/src/geom_cache.rs`): built shapes are kept ON DISK
across processes, so a re-run of `check` → `verify` → `export` on a design whose parts did not
change reads them back instead of building them (the yoke of `hardware/hochhaus-verschalung`:
31.9 s → 0.8 s; a second identical thread cut in one run is read back too). The lowering
computes a CONTENT DIGEST of every cacheable shape (`memo::content_digests`: the memo's pure
kinds without its closed-subtree rule, plus `fuse` / `union` in a design without connectors,
assemblies, joints, rides or FEM cases whose members no obligation measures —
`geom::cacheable_compound`; plus imports and what is built on or measures one, keyed by the
imported file's content, below), asks the cache BEFORE building one (a hit skips the subtree) and
stores every shape that took ≥ 40 ms, with the origins of its faces in front of it
(`geom::origin::OriginTable`: which construction node made each face, for the viewer's picks;
every build records them, and a table that does not fit its shape is dropped, never the shape).
`DATUM_GEOM_CACHE` is the directory (`off` / empty
disables it; default `$XDG_CACHE_HOME/datum/geom` or `~/.cache/datum/geom`; entries live in its own subdirectory `<dir>/datum-geom-cache-v1/`, nothing else there is read or deleted), capped at
`DATUM_GEOM_CACHE_MAX_MB` MiB (default 1024, least recently used evicted; counted at a process's first store and after every 64th of the cap). It also holds small
AUXILIARY records about shapes, not counted in its statistics, each kind under its own key
domain (`GeomCache::load_aux` / `store_aux` / `store_aux_many`): the collision meshings'
measured refusals (`shared_meshes`, above) and the collision phase's EXACT PAIRS
(`OcctBackend::exact_pairs_on`: the separation / common volume of two placed shapes, keyed by
both shapes' exact bytes with their locations, the operand order, whether the separation was
asked and `eps`; only pairs whose shapes carry no mesh, share no TShape and read back exactly,
only successful measurements; `datum-occt/tests/separation_local.rs`) — and the viewer's DISPLAY
MESHES (`src/display_meshes.rs`: a body's triangles and exact facts by its shape's bytes and the
deflection, the boxes of a turned body's faces, and an index of which body has which face;
`datum-occt/tests/viewer.rs`). The results are the same either way. Trust model: the
entry name hashes the digest with a build-time SHA-256 of `datum-core/src` + `datum-occt/src`
(`geom_cache::geom_source_hash()`; a `datum-core` edit never recompiles the C++ shim), the OpenCascade and the datum version; an entry carries its
length and SHA-256 (a damaged or foreign file is a miss); the booleans never modify their
operands (`SetNonDestructive`). Entries are EXACT: the shim writes the binary BRep plus the
exact location transforms, analytic frames and pcurve end points the BRep reader would
re-derive (`exact_brep_write`), and a shape is served only when it writes the bytes again that it
was read from: the first reader of an entry checks that and marks the file (`ShapeEntry`), since
most of what a changed value builds is never read — so outputs are byte-identical hit or miss
(`datum-occt/tests/build_ways.rs` compares off / cold / warm on every example).

Imports (`crates/datum-core/src/geom/asset.rs`): the digest of an `import_geometry` /
`import_assembly` holds the SHA-256 of the file's bytes, its format and the `#product`, never
the path, so an edited file is a miss and the same file elsewhere a hit. A lowering with the
cache on reads every imported file once, before it walks the design (kept per process by the
file's stamp), and opens no STEP reader for a part that is read back. An import returns the hash
of the bytes it built from; when the file was replaced after the digests were made, nothing
built on it is stored (`Lowerer::note_import`). A shape that carries triangles (a
STEP with a mesh beside its surfaces) is not stored either. The backend stores a named product itself, under the digest its
import has, and only from a self-contained STEP of up to 64 MiB: a STEP with external
references is read by path on every build, and nothing built on it is kept. A miss transfers the file ONCE for every product the design imports from it
(`GeometryBackend::import_step_product_among`): the other products are kept as their own
imports would read them, one transfer at a time per process, so a check lane or a lowering
worker that misses the same product reads it back instead of transferring the file again.

Parallel lowering (`crates/datum-core/src/geom/parallel.rs`): at an assembly's top-level
`union`, every member sub-tree that nothing else reads (closed, of kinds that read only their
inputs, worth a kernel call) is a JOB; worker threads, each with its own backend
(`GeometryBackend::lowering_fork`), lower the jobs while the walk goes on, and the walk ADOPTS
each job where it reaches it — the worker's shapes move into its arena (`arena_export` /
`arena_import`) and its placements, warnings and marks land where the walk would have recorded
them. Jobs with the same content go to one worker in walk order (its memo serves the repeats).
Workers of all lowerings together stay within rayon's thread count. Results are identical to
the serial walk (`datum-occt/tests/build_ways.rs`: every example; `parallel_lowering.rs`:
worker counts, cache cold / warm); `DATUM_PARALLEL_LOWERING=off` (or `0` / `false` / `no`) lowers serially. With
concurrent checks and the cache on, `datum assembly` lowers the check view once on the main
thread BEFORE the lanes start (`phases::lower_check_view_ahead`), so each lane lowers it from
the cache instead of three lanes building it side by side.

Inside assemblies, the lowering can also reuse the result of a `fuse`, `cut` or
`intersect` after building its operands and recording their placements. The disk
cache supports operands containing nested fuses or unions whose members have identity
transforms. A connector that moves one of those members excludes the affected result
from reuse. This saves repeated kernel booleans during Fusion parameter checks.

Kernel booleans: `fuse(a, b, c, …)` is ONE n-ary General Fuse (`GeometryBackend::fuse_many`),
not a fold of binary fuses — folding re-intersected the growing body (every thread flank of
every earlier operand) against each later one. The faces and the volume of every result are
compared with its operands (`E0417`; `require_faces`, `require_volume` in `shim.cpp`, and `require_shared`
in `triangle_bodies.cpp`), and so are the
lines in which its operands' faces cross (`LineSearch`, `src/lost_lines.cpp`): OCCT loses one that
meets no edge, says nothing, and keeps or drops too much of both faces. Where they cross is found
without it (`Crosser`, `src/crossings.cpp`), once, on the operands as they are given. There one line has to
cut both faces, and of the pieces on either side of it one bounds the result. A boolean that lost a line,
or a piece of a face, is made again with an edge drawn across the faces there, up to 7 times and the fewer
the more faces come near each other; only then it is `E0417`. A face that lies on another one, and a line
that runs close by an edge of a face, say nothing by themselves: there points beside them are looked up in the
operands and in the result (`require_points`). Two faces that do not meet at a new edge are wrong
(`require_ends`). Where the search could not look everywhere, or edges had to be drawn,
the volume has to agree with `Overlap` (`require_told`). (`datum-occt/tests/lost_overlaps.rs`, against
known answers.) The kernel looks only at faces whose boxes meet, and its boxes can be too small:
`SolidBoolean` gives it those of `src/shape_box.cpp`, so a boolean of solids must not go through
`BRepAlgoAPI_*` itself. The booleans a part is BUILT with (`GeometryBackend::construct`) only bound the
volumes (`volume_from`: the shares of the single faces, those of a face taken over from an operand reused)
and measure them where the bounds do not settle the check; `volume` measures when it is asked and
returns the full integral, bit for bit (`datum-occt/tests/volume_bounds.rs`). They also skip what
the kernel does in vain or whose answer the volumes give (`src/boolean.cpp`, `SolidBoolean`): the
point classifier that tells the outside of a solid from a hole (it meshes every curved face first)
and the tolerance pass over faces no tool came near. The result is the kernel's own byte for byte, where
its boxes hold the faces (`datum-occt/tests/solid_boolean.rs`); where a volume does not settle it, the
kernel decides. The volumes are integrated from knot to knot (`src/measure.cpp`): OCCT's fixed-order rule was
up to 300 mm³ off on a banked rail, against the 1e-6 of the operands the check allows. They are
those of a CLOSED surface: faces meet only to within their edges' tolerances, and the flux through the
faces alone changed by twice that bound when a part beside a curved rail moved. A
boolean is only as right as its operands' declared TOLERANCES, so every builder whose faces
approximate the exact shape must declare that error. `BRepOffsetAPI_MakePipeShell` (every
`sweep`) builds B-spline faces up to ~3e-5 mm off the exact sweep but leaves them at 1e-7;
the shim's `declare_pipe_error` raises each swept solid's curved faces to its
`ErrorOnSurface()`. Without it a countersink cone whose top circle lies on a thread ridge's
inner face fused to 0 mm³ (binary and n-ary alike) — regression
`datum-occt/tests/fuse_many.rs`.

Insertion-order search (`crates/datum-core/src/insertion.rs`, module docs "The pruned
search"): `datum assembly`'s order search memoizes each (moving, other) pair's sweep
verdict across passes, skips samples whose shifted bounding boxes are provably apart
(the collision prefilter's test and margin; the candidate samples come from an analytic
window, so the kernel work no longer grows with the assembly's extent), and stops each
pass at the first clear preferred part. With located connectors a part held only by straight mates
(`glue` / `nest` / `bolt` / `panel_mount`) is tried along both directions of every one of its
connectors' mate axes (module docs "Located connectors: every mate axis, both ways"), so the
verdict depends neither on a connector's operand order nor on which connector is declared first;
each such candidate also sweeps its first step 8× finer (a thin pair cannot tunnel through a
partner it touches). When nothing leaves straight and no maneuver frees a part, both searches
look for a path with turns (`insertion/advanced.rs`, module docs "A path with turns, when every
straight way is blocked"; `datum-cli/tests/cli_rigid_paths.rs`): its limit counts work, never
time, and finding none leaves the verdict as it was. `DATUM_INSERTION_EXHAUSTIVE=1` (or `true` / `on`
/ `yes`) runs the original exhaustive search instead (`OrderSearch::Exhaustive`). The
only allowed differences: an unmeasurable sample on provably separated geometry is a
proven clear sample (the collision prefilter's rule), and the reference takes a part out along
straight ways only, never round a corner. `datum-cli/tests/cli_every_design.rs`
compares both modes' `datum assembly` output and exit code on every example (but `path_rail_drive`,
too long for it: two short path rails with the same joints stand in), the W5
goldens, every fixture (machines with bolts and nuts, chains, threaded units among them), the link
chain/stair fixtures and the glue frame/corner/shim fixtures (every operand and
declaration order; `crates/datum-occt/tests/fixtures/glue_*.datum`); `cli_insertion_search.rs`
checks those orders agree, and bounds a 64-link assembly at 60 s. The
accessibility fastener scan has the same bounding-box prefilter
(`check_accessibility_with(.., PairFilter::Exhaustive)` is its reference).

```sh
cargo build --workspace
cargo test --workspace               # needs OCCT (datum-occt) + Gmsh (FEM) + Vulkan (pictures)
cargo clippy --all-targets -- -D warnings
cargo clippy -p datum-view --target wasm32-unknown-unknown -- -D warnings   # src/web.rs, which the line above never compiles
```

The test run and both clippy runs are gates — they must pass before you land a change.
**CI runs all of them on every pull request** (`.github/workflows/ci.yml`, about 20 min; the
check `passed` is green only if every gate is). Do not run the full suite locally: run the tests
of what you changed (`cargo test -p datum-cli --test cli_ride`), push, and let CI run the rest.
A test that spends its time in datum-core runs 4 to 8 times faster locally with CI's switch
`cargo --config 'profile.dev.package.datum-core.opt-level=2' test …` (the first build is slower).
CI spreads the tests over its machines by `.github/test-times.json`; when they get uneven, rewrite
that file from one run: `gh run view RUN --log > run.log`, then
`python3 .github/scripts/shard_tests.py times run.log`. A test with a tight time limit belongs in
`ALONE` of that script. No gate may read the root documents `ci.yml` lists as `UNREAD` (this file,
the changelog, …): CI deletes them first. A push to main whose files a green run has tested runs
no test again (lint and build run only when main has no cache of theirs yet). A check that loops
over every example belongs in parts (`check_in_parts!`, `crates/datum-cli/tests/in_parts/mod.rs`),
so that it can be spread too; `DATUM_TEST_ONLY=<part of a path>` runs only those designs of it.
Before adding such a loop, see whether an existing one already computes what it needs:
`datum-cli/tests/cli_every_design.rs` holds the report of every design against ONE reference run
with every shortcut off (a new switch of `datum assembly` that must not change the report is one
more entry of its `SHORTCUTS`), `datum-occt/tests/build_ways.rs` does the same for the geometry.

Use the default `./target` dir. The gate-verdict and FEM
caches (`~/.cache/datum/{gate,fem}`) persist between runs on the host, so a test
that asserts what a proof or a solve PRINTS must set `DATUM_GATE_CACHE=off` /
`DATUM_FEM_CACHE=off` (or its own directory) — a warm cache skips that output.

**Formatting.** The tree is formatted: run `cargo fmt --all` before you commit.

**Interference volumes (`common_volume`, B16).** Every collision / interference /
insertion check measures OCCT's boolean common. A common holding at least half of the
smaller operand is VERIFIED against the point classifier (interior points of the result
must lie in both operands): OCCT's exact boolean can return a whole operand as "inside"
when B-spline faces meet in a hard configuration (a post's pegs entering a swept track).
An inconsistent common is recomputed with a fuzzy value of 1e-5 / 1e-4 mm and verified
again; still inconsistent is an error (INDETERMINATE), never a confident collision.
A common that lost a line in which two faces cross, or a piece of a face, is made again like any other
boolean (above); where the first ones are not right, what the two share is measured without a boolean (`Overlap`,
`src/overlap.cpp`), or it is an error. So is a common whose volume is not known, which is none of 0. Such a measurement is two values it lies between
(`GeometryError::between`, `SolidOverlap::error`), never one: a verdict stands where it is the same for both and all between them
(`discharge::decided`, `verdict_between`), else it is INDETERMINATE, and a report names the two, never their middle. No answer of the kernel that two bodies are apart or how far is
believed on its own either (`distance`, `separation`, `separation_exceeds`, `provably_apart`): its extrema
find no gap of 0 between faces that cross in a ring within both, and between two rings or balls, or where
one body is nearest at an edge, they can
settle for a place that is not the nearest. `Crosser` looks for both: crossings, and nearer places.
Where a `volume`, `mass` or `weight` counts what solids share once (`volume_overlaps`), the kernel's
answer, an empty common too, is held against `Overlap` as well. Where the two
disagree, the shared volume is a range that holds both. Where one of the two is made of triangles, or of
plane faces as small, every question holds the answer against it (`TriangleCheck`, `src/triangle_bodies.cpp`):
what the measurement contradicts along each of three directions does not count, and is an error (INDETERMINATE)
where nothing better is found. Along one direction alone the measurement is no judge of small gaps (header
of `overlap.cpp`).
Regression: `datum-occt/tests/boolean_consistency.rs`, `common_volume_overlap.rs`, `lost_overlaps.rs`,
`triangle_bodies.rs`.

**Volumes.** `GeometryBackend::volume` adds the solids of a shape up, also where they overlap (a
`union` below a `move`, an import). A volume that is held against another measurement, or shown, comes
from `discharge::body_volume` (a body that is built already) or `discharge::part_volume` (a part of the design):
two bounds, which are one number unless three solids may share a place or the kernel gets wrong what two
share. They refuse what `volume` counts wrongly: an open surface, a mesh that runs through itself, and one
that faces inwards, which it takes off the rest. A check that lies
between the bounds is undecided. Whether a body still fills its own place after a motion, `discharge::fills_own_place`
says. What solids share can take minutes to measure (printed threads): the viewer has a child of its own
for that (`Query::Volume`), so that nobody who measures something else waits. Tests:
`datum-occt/tests/shared_volume.rs`.

**Kernel threads.** `cargo test` runs a binary's tests on parallel threads, each with
its own `OcctBackend`, so every OCCT entry point that touches process-global kernel
state is serialized in the shim (`exchange_mutex` STEP/XCAF, `hlr_mutex` HLR,
`blend_mutex` fillets/chamfers) and the kernel's lazily-created
globals are built once in `new_ctx()`. A new shim op on such a path takes the SAME
lock — never a fresh function-local mutex, which only serializes the op against
itself.

#### Optional: the containerised gate (`datum-tight-fem`, CI only)

[`docker/datum-tight-fem.Dockerfile`](docker/datum-tight-fem.Dockerfile) packages the
same gates for a CI runner without the native packages: Ubuntu 24.04, OCCT 7.9.3
built from source into `/usr/local`, Rust + clippy + rustfmt + the wasm32 target, Mesa's
software Vulkan driver, and the Gmsh shared library (`libgmsh4.12t64`). It derives from the local
`datum-tight` image, whose recipe is not in this repository. Not needed for local work.

```sh
docker build -t datum-tight-fem -f docker/datum-tight-fem.Dockerfile docker
docker run --rm --entrypoint bash datum-tight-fem -c 'ldconfig -p | grep -F libgmsh.so'

# The gates: checkout at /datum, target dir on a roomy disk (never under / or $HOME).
docker run --rm --network host --init \
  -v "$PWD":/datum -w /datum \
  -v /srv/ci/<your-target-dir>:/target -e CARGO_TARGET_DIR=/target \
  --entrypoint bash datum-tight-fem -c '
    cargo test --workspace &&
    cargo clippy --all-targets -- -D warnings &&
    cargo clippy -p datum-view --target wasm32-unknown-unknown -- -D warnings;
    rc=$?; chown -R 1000:1000 /datum /target; exit $rc'
```

`--entrypoint bash` replaces the base image's `datum` entrypoint; the trailing
`chown` hands the root-owned build files back to the host user (use your uid). Do
not bind-mount the host's `~/.cargo/registry`: the container extracts crates into it
as root, and a crate whose tarball has `0640` files (e.g. `fnv`) then breaks the
native build with "permission denied".

#### Regression contracts (they fail loudly — read the message)

- **`datum check` golden snapshot** —
  `crates/datum-cli/tests/golden_check.rs` pins `datum check`'s exit code,
  stdout and stderr for every example under `examples/` (each file, and each
  sub-directory as a module) and for every negative units/typeck fixture in
  `crates/datum-cli/tests/golden/negative/`, plus small accepted VALUE
  fixtures in `crates/datum-cli/tests/golden/positive/` (every unit suffix,
  Count/ratio arithmetic, derived defaults), one insta snapshot per case in
  `crates/datum-cli/tests/golden/snapshots/`. Byte-exact (each stream's raw
  length + SHA-256) with an ANSI-stripped copy for readable per-case diffs.
  Because a successful `datum check` prints only a headline, every case that
  EVALUATES also snapshots its computed VALUES: each emit's parameter values,
  the full IR `Design` and the kernel-free assembly solve, rendered with
  `{:#?}` (exact round-trip `f64`), so a change that shifts any number fails
  even when no message changes. A new example fails until its snapshot is
  blessed. After an INTENDED change:

  ```sh
  INSTA_UPDATE=always cargo test -p datum-cli --test golden_check   # bless (also deletes stale snapshots)
  git diff crates/datum-cli/tests/golden/                             # review EVERY changed case
  ```

  Never bless blindly: this is the regression contract for the units-algebra
  rewrite — it must stay byte-identical except a reviewed intended-change list.
- **Export bytes golden** — `crates/datum-cli/tests/cli_export_bytes_golden.rs` pins the
  SHA-256 of every file `datum export` writes for every example, with the geometry cache
  empty and filled. The bytes depend on the kernel, so there is one snapshot per
  OpenCASCADE version (`golden/snapshots/export_bytes_occt_<version>.snap`; recorded: 7.9.2).
  With any other version (the containerised gate's 7.9.3) the test only compares the two
  runs, passes, and prints `NOT CHECKED` with the command that records a snapshot. After an
  INTENDED change:

  ```sh
  INSTA_UPDATE=always cargo test -p datum-cli --test cli_export_bytes_golden
  git diff crates/datum-cli/tests/golden/snapshots/export_bytes_occt_7.9.2.snap
  ```
- **`docs/ERRORS.md` sync** — `cargo test -p datum-core errors_doc_sync` (see
  the *Every emitted code is documented* invariant below).

### Rust API docs (rustdoc)

```sh
cargo doc -p datum-core --no-deps    # → target/doc/datum_core/index.html
```

These are **build-on-demand, not committed and not hosted** (`/target` is
gitignored). You can also read the `//!` and `///` doc-comments directly in
`crates/datum-core/src/`. (As of this writing the doc build emits a few intra-doc
link warnings but succeeds.)

### Project invariants

These hold across the codebase; preserve them in any change:

- **Determinism.** Same source ⇒ same result, always. Iteration uses `Vec` /
  `BTreeMap`, **never** `HashMap` — never introduce a hash-ordered iteration into
  output or IR.
- **Total, fuel-limited evaluator.** There is no I/O, no randomness, no unbounded
  loop. The evaluator is bounded by fuel; a runaway is the compile error `E0300`,
  never a hang. This is the untrusted-AI sandbox property — keep it total. Work AND
  memory are bounded by fuel: whatever is super-linear or materializes data is charged
  BEFORE it happens — every list cell built (a step per literal / comprehension
  element) or COPIED (`charge_copy` on every read of a bound list; `xs[i]` / `len(xs)`
  read in place), and every point a builtin stores in the IR.
- **No silent failures.** Every error is a localized E-code with a source span,
  never a panic / `unwrap` on a production path. Add a new E-code (see
  `diag.rs` / `docs/ERRORS.md`) rather than failing silently.
- **Every emitted code is documented.** A new `E`/`W`/`D`/`N` code needs an entry in
  `docs/ERRORS.md` (the condition that fires it and the fix) in the same change.
  `cargo test -p datum-core errors_doc_sync` enforces it: it scans every string
  literal of the production sources (`crates/*/src`, comments / doc comments /
  `#[cfg(test)]` items excluded) and fails when an emitted code is undocumented, is
  listed in the §9 unused-codes table, or when a documented code is never emitted
  (retire a code by moving it into that table). A production string that only
  *mentions* a code goes in the test's `MENTIONED_NOT_EMITTED` allow-list.
- **Same IR.** Surface-language / front-end features lower to the **same** IR.
  Adding language sugar must not change `ir.rs`, assembly, discharge, optimize,
  geom, or the OCCT backend — a new front-end form should emit existing IR.
