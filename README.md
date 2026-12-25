# datum

**CAD for LLMs.** The model writes code. The compiler checks the design and says what to fix.

![A user clicks a screw in the viewer and tells the agent what is wrong with the mounting order](docs/images/viewer.png)

> **Early, work in progress.** The language, the commands and the output formats can still change.
>
> **New kernel on the way.** datum is being moved from OpenCASCADE (C++) to a [CAD kernel in Rust](crates/kernel), a
> port of OpenCASCADE with our own repairs. Until it is ready, datum still uses OpenCASCADE.

An LLM cannot see whether two parts collide or a wall is too thin to print. datum can. A design is
source code, and mistakes come back like compiler errors: a code, the line, and what to change.

## Write, check, repair

An agent makes a [robot gripper](examples/gripper.datum) open 20 mm wider. That is one number:

```rust
fn main() {
    process fdm;
    emit gripper(opening: 30mm, g: size(widest: 80mm));
}
```

Where it is drawn, no two parts touch. But `datum assembly` moves it through its whole stroke:

```
  FAIL: `left/push_link` / `cover` — `left/push_link` and `cover` collide at driver 5.2315 (0.0330mm³ overlap)
  FAIL: `right/push_link` / `cover` — `right/push_link` and `cover` collide at driver 5.2315 (0.0330mm³ overlap)
```

`cover` is the lid. The agent sees that the link takes hold of the arm at a fixed 26 mm while the arm has grown, ties
the two together, and the check passes.

| Jaws at 30 mm: clear | Fully open: the link cuts into the lid | Repaired |
| --- | --- | --- |
| ![The link passes the sleeve of the lid](docs/images/gripper-link-30mm.png) | ![The link overlaps the sleeve of the lid](docs/images/gripper-link-open.png) | ![The link clears the sleeve again](docs/images/gripper-link-fixed.png) |

## What it checks

| Check | What it looks at |
| --- | --- |
| **Fits and gears** | ISO fits that match, gears with the same module, connectors that belong together |
| **Printability** | walls too thin for the process |
| **Assembly** | every part held, no two parts in the same place, positions worked out from the connectors |
| **Motion** | slides, pivots and linkages over their whole travel |
| **Mounting** | an order in which every part and screw goes in, with room for the tool |
| **Strength** | stress and deflection of printed parts, layer direction included |

What cannot be measured is reported as *indeterminate*, never as a pass. datum still has bugs, also some where a wrong
design passes: see the [open issues](https://github.com/hlvs-apps/datum-cad/issues).

## See it and talk about it

The viewer runs in the browser, next to your agent. In the picture above, a user plays the mounting steps, clicks a
screw and says what is wrong. The agent gets the words together with the source line, `housing.datum:100`, and
changes the design. [What came out of it](docs/GRIPPER.md)

- **Click a bore, write "2 mm bigger".** The agent gets your words with the source line that made it.
- **Drag a parameter** and watch the model follow.
- **Measure** between any two points, or **cut** the model open.
- **Explode** an assembly, or play how it is put together, step by step.
- Works on a **phone** too. [All about the viewer](docs/VIEWER.md)

## What it can model

- **Shapes:** extrude, revolve, sweep, loft, shell, fillets, text, and STEP or STL files you import
- **Machine parts:** involute gears, racks along a path, springs, printed threads, snap joints, dovetails, living hinges
- **Bought parts:** ISO/DIN screws, nuts, washers and bearings, with a bill of materials
- **Output:** STEP, STL, 3MF, SVG and DXF for laser cutting, PDF drawings, editable Autodesk Fusion models

<!--
## Install

Open Claude Code or Codex and say:

```text
Install datum from https://github.com/hlvs-apps/datum-cad
```

Needs Rust and OpenCASCADE 7.9 or newer. [Install details](docs/BUILDING.md)
-->

## Docs

[Writing datum](docs/AUTHORING.md) · [Language](LANGUAGE.md) · [Error codes](docs/ERRORS.md) ·
[For agents](AGENTS.md) · [Building](docs/BUILDING.md) · [Fusion export](docs/targets/FUSION.md) · [Vision](VISION.md) · [Changelog](CHANGELOG.md)

License: [MIT](LICENSE); the geometry kernel in [`crates/kernel`](crates/kernel) is derived from Open CASCADE Technology and is under the [LGPL 2.1 with its exception](crates/kernel/NOTICE).
