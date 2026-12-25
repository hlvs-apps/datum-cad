# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [0.44.2.0] - 2026-12-25

### Fixed

- **An obligation is measured on what is emitted, and on nothing else.** `clearance`, `interference`, `volume`, `mass` and
  `weight` took a shape that no deliverable holds (a copy that was moved and never emitted, the blank before a cut), or
  one where it stood before a connector moved its part, and could pass on it. Now one place in the program says for each
  deliverable which pieces of an operand it holds and where they stand, and only those are measured. Holes and pieces of
  a part are measured as before, and so are slices and regions that are cut out of a part only to ask something about
  them. Of a blank only what is sure is told: `clearance(blank, b) >= 5mm` can pass, because a
  cut only takes away. Everything else is INDETERMINATE, and the report names what to ask for instead (#145, #146).
- **Several deliverables no longer hide each other.** Each one is judged by itself, and the worst verdict counts. An
  unused shape after the `emit`, or a part that is emitted once more by itself, leaves nothing open any more, and one
  that cannot be built is told (exit 3).
- **`datum optimize` and `datum verify` say the same.** A value is feasible if `datum verify` passes the design with it.
  Before, `optimize` looked at the obligations alone, so joints, springs, laser-cut plates and parts that cannot be
  built were missed (#144). Where a better value is only not known, the answer is `best known` and not `optimal`, and the
  value is named (#147). A gap beside the best mass is found (#174), two solids that just touch are an answer (#175), and
  a source that does not compile shows its errors (#99).
- **Reference geometry has no mass and is not printed, wherever it stands.** One that was moved, mirrored, copied or in a
  group with a part counted as made, in obligations, in `optimize` and in the STL and 3MF. An obligation on a group with
  a `reference(…)` in it is measured without it and with it, and is decided where both say the same (#177).
- **A pocket and the part it is made for** are measured where the deliverable has them. A plug that the design itself puts
  into the wall of its tray passed in some designs with connectors or a moved pocket.
- **`weight(part) >= x` fails** where not even the solid part is as heavy as that (#102).

### Changed

- Some obligations that passed or failed before are INDETERMINATE now (exit 3), because they name a shape that is not
  emitted. The report says which shape to name.

## [0.44.1.0] - 2026-12-25

### Fixed

- **Helical gears have the right size.** Where the teeth turn by more than about a third of a tooth from one section to the
  next, the corners of the two sections were matched wrongly, and the gear came out too large without a word: the gear
  of `examples/helical_gear.datum` by 1.3 % of its volume. Gears that were exported or printed before may be affected.

### Internal

- **The Rust kernel in `crates/kernel` is a full port now.** Fillets and chamfers, shells and offsets, STEP with names,
  colours and assemblies, hidden lines, sweeps, shape repair and the checks of a body follow OpenCASCADE 8.0.2 class by
  class, where stand-ins were before. datum does not use it yet. `crates/kernel/DEPARTURES.md` lists where it is right
  and OpenCASCADE is not.

## [0.44.0.0] - 2026-12-25

### Changed

- **All pictures come from the viewer's own renderer.** `datum draw --color`, `datum configure --render`, the sheets of
  `datum robot-plan` and the viewer's pictures for agents were drawn by OpenCASCADE's OpenGL renderer. They are clearer
  now: faces seen from the front are shaded instead of white, the flanks of gears are no longer black with lines, the
  edges of fillets are faint, and the seam of a cylinder is gone. Views stand on the sheet exactly where the line drawing
  has them, so grip marks and axes of robot-plan sheets lie on the part.
- **No X server any more.** datum does not start Xvfb and does not read `DISPLAY` or `DATUM_XVFB`. A machine without a
  graphics card needs Mesa's software Vulkan driver (`sudo apt install mesa-vulkan-drivers`); without any device `--color`
  ends with E0471, which names the package.

## [0.43.3.1] - 2026-12-25

### Added

- **`examples/gripper.datum`**, a robot gripper with parallel jaws: a stepper motor, a pinion and a rack, bought screws
  and a robot flange to ISO 9409-1-50-4-M6. `datum assembly` moves it through its whole stroke and finds a mounting
  order. [How an LLM built it](docs/GRIPPER.md) shows what datum caught on the way and what it did not.

### Changed

- **A new README**: short, with pictures, for somebody who sees datum for the first time. What it held before has moved:
  the viewer's manual to [docs/VIEWER.md](docs/VIEWER.md), building from source to
  [docs/BUILDING.md](docs/BUILDING.md), the milestones to [VISION.md](VISION.md#what-has-shipped). The commands and the
  language are in [AGENTS.md](AGENTS.md) and [LANGUAGE.md](LANGUAGE.md), as before.

## [0.43.3.0] - 2026-12-25

### Fixed

- **What curved solids share is no longer lost.** The kernel can lose the line in which two curved faces cross, and says
  nothing: two rings that share 311 mm³ read "no collision", and a `fuse` of a hollow ball and a post kept their overlap
  twice. datum now finds the places where faces cross by itself and holds every `interference`, `clearance`, collision,
  insertion and motion check, and every `cut`, `fuse` and `intersect` against them. A result that lost something is made
  again with the lost line drawn in. Where that does not help, a boolean is E0417, and a check gives the range in which
  the shared volume lies, or is INDETERMINATE (#66).
- **`clearance` finds the nearest place on curved faces and edges.** A cone and a cylinder read 9.01 mm where 8.93 mm are
  right, so an obligation could pass falsely (#180).
- Two equal curved parts in one place no longer read as 0 mm³ shared.
- **Parts with a few flat faces at small angles are no longer left undecided.** Since v0.43.1.0 a collision check of two
  such parts was INDETERMINATE where their large curved faces could not be measured closely enough.
- **`fillet_in`, `chamfer_in` and FEM regions** no longer take an edge or a face through a narrow notch in a region with a
  free-form face (#63).
- A `fillet_in` that the kernel gives up on is an error (E0430) and no longer a crash.
- `volume` gives one number for three round STL bars that overlap only in pairs, instead of a range (#75).

### Changed

- Where only a range is known, `interference` and `datum assembly` pass or fail if both of its ends do, and the report
  shows the range.
- Some booleans of rings that cross at a small angle are still refused. That takes some seconds now, up from 0.1 s (#225).
- Some plain pairs of rings that were built before are refused (E0417), because the kernel leaves two faces that do not
  meet; a later cut of such a solid could silently do nothing (#235).
- An obligation with `==` passes where the whole range of the value lies within its tolerance.

## [0.43.2.0] - 2026-12-24

### Fixed

- **A bought part goes along with what it is fixed to.** `datum assembly` led a sled with a bought servo on it through
  a portal too low for the servo and said ORDERED. `reference(…)` parts and imports that are glued, bolted, nested or
  otherwise fixed to a part now move with it and are in the way wherever it stands, in every step of the order. The
  place the machine stands in is still left out: what the ground part is bolted or attached to, or goes through (#67).
- **A bolt has to reach its thread.** `cap_screw(M3, 12)` through a 16 mm lid ended inside the lid and was ORDERED. The
  bolt is now measured from where its head or washer really sits to where the material closes round it, height by
  height. One that ends before is NO-ORDER and names the lengths. Without locators, every place where the holes of
  the two parts lie in line is looked at; where they disagree, or one cannot be seen, the order is INDETERMINATE and
  asks for a locator (#72).
- **A part has to get onto the chain link that carries it.** One that the link closes in on all sides was ORDERED. What
  sits on a link is now led onto it, alone or as a group with its bolts, and the steps say how (#76).
- **An STL under a bolt is treated like the STEP of the same part.** A washer on one was refused (E0504), and a bare head
  sat on the highest point instead of in its counterbore (#71).
- `volume`, `mass` and `weight` have close bounds where a round STL with long triangles meets a curved face; they were
  INDETERMINATE (#71).
- A bolt without a locator sits in its counterbore in the STEP, the check for tool access and the Fusion export alike.
- A step of the mounting instructions no longer names a part as standing there that comes later (#75).
- The turns a bolt makes in the mounting animation are counted from where its thread begins.

### Changed

- Some designs that were ORDERED are refused or INDETERMINATE now: a bolt that is too short, a part shut in with what is
  bought, a bolt without a locator whose hole cannot be told. The message says what is missing. A washer that has to be
  slid in from the side before its bolt is INDETERMINATE (#217).

## [0.43.1.0] - 2026-12-24

### Fixed

- **A STEP file holds what the design is, or datum says so.** An extruded offset of an ellipse or a spline was
  written without its walls, or without any solid, while `datum build` said OK. Such curves and surfaces are now
  written as splines, to 1e-4 mm or better. Every STEP and STL is read again and counted before it gets its name, and
  a 3MF needs triangles on every face. What is missing is the error E0518 (E0502 from `assembly -o`), and an older
  file stays as it was. A face the mesher gave up on is meshed again, finer, before it is an error (#64).
- **A STEP import that has only triangles is a real body.** `move`, `rotate` and `mirror` did nothing to it, so every
  check looked at the wrong place. Each triangle has a plane face now, and flat neighbours are one face: such a
  part can be moved, cut, measured, checked for collisions, shown and drawn (#70, #135, #136).
- **No body of an imported file is left out without a word.** Where the triangles of a solid do not close, cross each
  other or have no thickness, `import_assembly` and `file.step#name` end with an error that names it; a whole-file
  `import_geometry` keeps it as an open surface, and what is measured on it is INDETERMINATE. `import_assembly` still
  leaves out loose surfaces beside the solids, but says so (W0448). A STEP with only curves or points is E0446.
- **What bodies made of many small plane faces share is measured twice.** The kernel can lose all that two nearly equal
  meshes share, so `interference(a, b) <= 1` passed for two balls almost in one place. Where a second measurement
  contradicts the kernel, or cannot be made, a check is INDETERMINATE and a boolean ends with E0417. This holds for STL
  parts and gear flanks, too; other curved solids are still open (#66).
- **An STL whose surface runs through itself has no volume.** It gave a number that meant nothing. `volume` and
  `interference` on it are INDETERMINATE now, and `datum inspect` says why.
- **A cut, fuse or intersect of two turned cones comes back.** Many plain pairs of cones never ended. The fix needs
  OpenCASCADE 7.9 and does not reach macOS (#86).
- **Splines are safe to use on several threads.** The kernel wrote a value into them on first use, without a lock (#85).

### Changed

- `datum inspect` lists a surface beside the solids of a product as a body of its own.
- A STEP with many triangles takes longer to read, and what is written from it is much larger, because its faces are
  real now: 100,000 triangles take about 7 s, and 7 MB of triangles become a file of 244 MB (#186).

## [0.42.0.0] - 2026-12-24

### Added

- **Text on parts.** `text_profile("M6", 5mm)` gives the letters as a profile: `extrude` it, then `cut` it into a
  part or `fuse` it on. The built-in technical lettering looks like engraved machine labels, drawn from exact
  lines and arcs, with `ä ö ü ß Ø µ ± × °` and every keyboard character. `stroke:` sets the width of the
  lines, `align:` places several lines (`\n`) `left`, `center` or `right`, and `\t` makes columns.
- **Your own fonts.** `import_font brand "fonts/Brand.ttf";` loads a TrueType or OpenType font of the project, used
  as `text_profile("ACME", 8mm, font: brand)`. datum never takes a font of the system and never swaps one in.
- **Text is a value.** A `Text` can be stored, passed to functions and kept in lists and structs, so one
  function labels ten parts. `label("Ø", d, " x ", 20mm)` joins text and numbers: lengths with `mm`,
  angles with `°`, at most three decimals. `text_width(…)` tells how wide a text is, for a `require`.
- **Three warnings for texts.** `W0540`: the letters come out mirrored. `W0541`: a text is cut right through and
  the centres of its `O` or `A` fall out. `W0542` says when a number in a label prints as `0` but is not.
- **Labels in Fusion.** The technical lettering arrives as sketches of exact lines and arcs; place and depth
  follow the parameters. `W0910` names the parameters a text was made from: a new text needs a new push.
  Letters of a font file arrive as a fixed body.

### Changed

- **Escapes in strings.** `\"`, `\\`, `\n` and `\t` work in every string; any other character after a backslash is
  `E0541`. Write paths with `/`.
- `Text` and `Font` are names of the language now: a struct cannot be called that any more. `import_font` is a reserved word.
- **`datum configure` never overwrites a text you changed in its file** (`E0479`).
- **Checks of jointed machines are a little faster.** Pairs of faces and edges that are proven apart stay out of the
  kernel's intersection, and a joint's free motion is proven from the mesh first. `stand_in_chain` takes 10 % less
  CPU time, `bolted_chain` 11 %; all 133 example and test designs together 1.7 % less, none clearly more. A label of
  12 letters costs some 0.5 to 0.8 s per part in the assembly check.

### Fixed

- **Fusion: a size with a calculated default moves everything made from it.** With `h: Length = five() + 2mm` only
  some uses followed `h` in Fusion and the others kept the exported number, without a warning.
- **`--documents --strict` no longer refuses a part** because of a file that `fusion-push` cuts up itself (`W0923`).
- `fuse(a, b)` stays a native feature in Fusion when only `b` is a single solid.
- **STL and 3MF of large curved walls.** An extruded ellipse, spline or font letter of some 100 mm could end in `E0510`
  or run for minutes. It now takes a few seconds; files that worked before keep their bytes.
- **Laser plates take sharp corners.** A cut-out with a corner under 60°, a triangle for one, was refused as "kerf collapses
  … a cut feature" (`E0512`). The corner stays rounded by the beam, as every corner does.
- **No import leaves the project behind a missing folder.** `import_geometry a "gone/../link.step"`, with `link.step` a
  link out of the project, passed `datum check` and was refused only by the build. It is `E0389` now. A file inside
  the project is found on such a path also when the design is given by a relative path.
- **The viewer sees when a link of an import leads to another file.** The picture stayed "current" before.
- **`datum configure --headless` says which values it drops** because the part has no parameter for them any more.

## [0.41.1.0] - 2026-12-24

### Fixed

- **A Fusion push finds parts that an older datum changed wrongly.** Up to v0.36.0.0 an edit in place could
  leave a face at its old place, and every later push called that part `unchanged`. Every part is now compared
  with a new build once, face by face, and mended where a face lies elsewhere. The first push after the update
  therefore takes longer and saves a new version of every part. Push the unchanged design once before you
  change it (#62).
- **A push never wipes a part it cannot compare.** An export written by an older datum ends the push with E0929
  before anything is touched: export again, then push. `--force` still rebuilds.
- `datum fusion-push --keep-going` goes on past a part whose check fails, in every push, and names it at the end.
- A push reads every file of the export once, at the start, so an export written meanwhile cannot mix into it.
- **What the solids of a part share counts once everywhere.** `datum optimize`, the size of a part in the viewer,
  the spin check of a nested part and the way a plug is seated added overlapping solids up, as `volume`, `mass` and
  `weight` did before v0.37.0.0 (#69).
- **A volume that cannot be told is no longer told.** A mesh whose faces point inwards took its volume off the part
  beside it, so `volume <= x` could pass falsely. Such a part is INDETERMINATE now, and the viewer shows no
  volume for it.
- **A limit on the weight of a print with sparse infill is INDETERMINATE** where only the solid part would break it; it
  was a FAIL.
- **`datum optimize` weighs and checks what the design emits, all of it.** It took the last shape of the source, so a
  budget could pass for one of two parts, and a value could be called optimal although the part cannot be built
  there (#93).
- **`datum optimize --minimize mass` and `--maximize mass` look between the ends of the range, too.** Only the two ends
  were compared, so a lighter design in the middle was missed. The search weighs up to 17 values and more beside the
  best one, so it takes longer; it says how many (#97).
- `datum optimize --material` accepts a budget that is exactly the mass (#100), refuses one that is negative or no
  number, and does not count `reference(…)` geometry. A search ends with exit 3, not 1, where the answer is not known
  (#107).
- **`datum configure --printer x` shows the threads of printer x**, as `datum export --printer x` writes them. A printer
  that is taken out of `datum.toml` while the viewer runs rejects the design with a message and no longer ends the
  viewer (#78).

### Changed

- The viewer shows the size and area of a part at once and its volume as soon as it is measured; nothing else waits
  for it. A viewer page that was open before the update asks to be reloaded.

## [0.40.0.1] - 2026-12-23

### Fixed

- **A part pushed to Fusion through the cloud keeps its link to the parameters.** A part that
  `datum fusion-push` edited in place lost the link without a word: a parameter changed in Fusion no
  longer reached it. The cloud push now opens the part first, as `--local` already did (#60).
- **A push repairs parts that lost the link earlier.** Every push, cloud and `--local`, looks for a
  lost link and rebuilds such a part, also when nothing in it changed; `--dry-run` names it. The
  first push opens every document once to look.

## [0.40.0.0] - 2026-12-23

### Added

- **Change the parameters of any design in the viewer.** Every opened design has a panel with its
  numbers: those of its contexts, the defaults of the functions `fn main` calls, and the numbers in
  those calls. Drag a slider or type, and the model follows, while you drag if the design builds
  quickly. Each number says where the source sets it. The source is never touched.
- **"Send to agent"** hands the values you like to the agent in one click, each with its place in the
  source, the old and the new value. The agent edits the source; there is no button that does.
- The agent is told when a build has values that are not in the source: `show`, `measure`, `lookup`,
  `section`, `render`, `user_view` and an exploded `layout` start with `TRIED VALUES`.
  `TRIED VALUES FAIL` says that such a value fails and not the source, and `NOT IN THE SOURCE` names a
  value you sent that is still missing.
- New parts appear in the viewer while the build still runs. In an exploded view the parts stay on
  their ways while you try values; the mounting order is worked out again when you stop.

### Changed

- **A changed value is on screen much sooner.** From the new value to the finished picture, over a
  50 Mbit/s link and on a busy computer: a machine of 231 parts took 41 to 49 s and takes 15 to 17 s,
  one of 21 parts took 37 s and takes 8 to 12 s. On a calm computer the build itself takes 5 to 8 s.
  The geometry is the same to the byte.
  - Parts built on an imported STEP or STL are kept between builds.
  - A cut looks only at the faces it changes, where the kernel used to look at all of them.
  - Meshes are kept per part and per face. A part that only moved is not meshed again.
  - The browser gets only the parts it does not have, compressed: about 2 MB instead of 99 MB.

  The first two also make `datum build`, `verify`, `assembly` and `export` faster.
- The faces of a part are meshed one by one for the viewer. Exported STL and 3MF files are as before.

## [0.39.0.0] - 2026-12-23

### Added

- **Pull an assembly apart in the viewer.** Explode, next to Section and Measure (key E), has a slider
  from assembled to exploded. It works at once, along the connectors, and says "not checked yet";
  when datum has found the mounting order, the parts glide to the ways they really go in. With groups
  in the design you choose whether single parts or whole groups come apart. Hidden parts do not
  count, so "Show only this" and Explode open one group.
- **Play the mounting step by step.** Mounting (key B) shows how the machine goes together: play and
  pause, one step back or on, a list of all steps to jump to, and what to do in each. It plays the
  ways datum has checked, turns of a screw and tilted ways included, and says what it has not
  checked. `reference(…)` parts appear with the first step that fixes something to them. A design
  without a proven order gets no tutorial; the card names the parts that are stuck.
- **Draw it exploded.** `datum draw <design> -o sheet.pdf --exploded` writes one large view with
  numbered parts, lines to their places and a part list with counts, as SVG, PDF or PNG.
  `--exploded=groups` pulls whole groups apart. The title says whether the mounting order is proven.
- **The agent can use both.** `layout` takes an explosion or a step, your message says which one you
  were looking at, and the agent's picture shows the parts where you saw them.

### Changed

- **Bolts, washers and panel nuts are part of the mounting order.** Each goes in on a way of its own,
  is in the way of what comes later, and gets its step: "Put in 4 x ISO 4762 M4x12 and tighten".
  `datum assembly` prints the mounting steps for every design with bolts.
- **A bolt that a later part covers is fine, with a warning.** Whether a tool reaches a bolt is judged
  when the bolt goes in, also on the bench. `W0369` names the part you have to take off again to
  loosen it.
- A bolt's head sits in its counterbore in the assembled STEP and in Fusion. It used to stand on the
  outermost face of the part.
- A bolt into `reference(…)` geometry goes in only when its part stands in its final place, so a tool
  has to reach it there.
- A design with joints that imports a STEP file which loads other files is proven anew on every run,
  since a change of those files used to go unnoticed.

### Fixed

- **Bolts that cannot be put in are no longer accepted.** An M3x12 with 5 mm of room above its head, a
  bolt through a part without a hole or with one too narrow for it, a part sliding in through a bolt's
  head, a bolt head in the channel of a chain: `datum assembly` said OK to each of them.
- A bolt put in on the bench no longer counts as out of reach because a part of the finished machine
  covers it.
- A step no longer tells you to hang a part on one that is not mounted yet.
- `datum assembly` could take a mounting order from its cache after a file that an imported STEP
  loads had changed.

## [0.38.0.0] - 2026-12-23

### Changed

- **Check a chain of snap joints in a fraction of the time.** `datum assembly` proves a chain of eight
  locked snaps with 81 CPU seconds instead of 288, a gate of cup links with 14 instead of 111. The
  reports stay the same: 158 designs read byte for byte as before, but for the next point.
- A snap joint that used to read INDETERMINATE with "cross-check unmeasured", because the geometry
  kernel failed on one overlap, can now be decided. The parts' meshes prove the same overlap.
- **FEM of a part with printed screws is five to six times faster.** A bent lap joint with one screw took
  142 CPU seconds and takes 27. The refined mesh of a single part is made while the first one is
  solved. The printed results are the same; the last digits in the VTU fields can differ from those of
  an older version.
- `DATUM_ASSEMBLY_PROFILE=1` has a line of its own for the joint proofs. It says how many were proven,
  how many equal ones were reused, and the time.

### For contributors

- **CI takes about 20 minutes instead of 44**, with 10 test machines instead of 16 and a third of the CPU
  time. The machines keep all their cores busy, every design is computed once per way instead of up to
  eleven times, clippy has a cache, and datum-core is optimised for the tests that only run it.
- A push to main whose files a green run has already tested does not test them again.
- Third-party code and the FEM engine are optimised in development builds. The FEM tests no longer run
  into their time limit on a developer's machine. The first build after this update compiles them anew.

## [0.37.0.0] - 2026-12-23

### Added

- **Mount a carriage together with what it carries.** When a roof over the track keeps the pinion or
  the cap on a `rail_along` carriage, `datum assembly` puts them together on the bench first and
  threads the whole unit in along the path. The same goes for a track over its carriage. The steps
  name the loose parts to hold on the way and the bought parts that have to be on before. Such a
  machine used to be refused with "no insertion order".

### Changed

- **`volume`, `mass` and `weight` count what overlapping solids share once.** Two 10 mm boxes in a
  `union` that overlap by half hold 1500 mm³. They used to read 2000 mm³, so `volume(u) >= 1900 mm³`
  passed. The same goes for patterns and for STEP and STL imports whose bodies overlap. Where the
  verdict depends on it, the report names the overlapping pairs. Where it can only give a range and
  the range does not decide, the result is INDETERMINATE. This holds for curved solids too, where the geometry kernel can miss an
  overlap: the volume is checked against a second measurement. A round STL of many thousand triangles
  that meets a curved body is INDETERMINATE: supply it as STEP (#71).
- **A carriage that is blocked on its way in is INDETERMINATE** (exit 3) instead of "no insertion
  order" (exit 1). The report says what is in the way and what was not tried.
- A run along a path is also checked against the machine's screws and nuts, and against bought parts
  on what goes in and on a carriage that stands. So are the steps that put a unit
  together. A machine that passed can now be INDETERMINATE for one of them. A bought part on a track
  that stands is still not checked.

### Fixed

- **A screw head sits where it really bears.** A screw in a counterbore, or on a low foot beside a
  wall, was placed on the highest point of the part. That also corrects the assembled STEP, the
  Fusion export and the FEM of a bolted joint.
- **Centroids, inertia and the areas of single faces are exact** on parts with many spline spans.
  The centroid of a coil spring was off by 0.09 mm, the centre of one of its faces by 0.34 mm.
  `datum inspect` says so when it could not measure something closely. No load on a FEM part was
  wrong: the shown area of its region could be.
- `datum robot-plan --infer` picks the same corner on a tub and its lid at any angle. Some pairs
  were refused with E0481.
- A `fuse` whose members a connector moves no longer reports the volume of the same part unmoved.

## [0.36.1.0] - 2026-12-23

### Fixed

- **A part in Fusion no longer keeps an old hole or fillet without a word.** `datum fusion-push` edits
  a changed part in place where it can, so that your joints on its faces stay. It judged the result by
  volume, area and size. A hole moved inside an imported plate, or a fillet moved to an equal corner,
  keeps all three: the push said OK and the part stayed as it was. Now every face must be where the new
  design has it, otherwise the part is built again. Checked in a real Fusion.
- After this update the first push of a design with imported or otherwise fixed bodies compares each of
  them once, and repairs one that an earlier push left wrong. That push takes longer. A part WITHOUT
  such a body that an earlier push left wrong still counts as unchanged. Change something in it, or
  push into a new folder, and it is built again.
- **An opening in a long curved wall is always found.** The search for where a line meets a free-form
  face could step over a narrow opening. A carriage on a straight `rail` was then reported as held,
  although it can fall out of the opening. This was seen with an imported STEP file. `datum inspect
  --ray` now shows such an opening as open too.
- **A pin, its hub and the groove of a rail made of several solids are read right.** Where two solids of
  one part touch, empty space could count as material, and a pin was reported as held that is not.
- **The mounting instructions no longer let go of a spring too early.** When one part closes over two
  springs, or over a spring and a leaf, there is now one release step, after the last part that any of
  them waits for. Every "HOLD" line names that same step.
- **`datum check` finds impossible sizes.** A cylinder, bore, box, cone, revolve or gear with a size of
  zero or less passed `check` and failed only in `build`, a cylinder and a bore even without an error
  code. Both commands now give the same error at the same place.
- **`cut` drills a small hole into a very large block.** A 10 mm hole in a block of 1 m was refused as
  "removed no material".

## [0.36.0.0] - 2026-12-22

### Added

- **Use the viewer on a phone or a tablet.** Open the same link. Everything you can touch is as
  large as a fingertip, and in a narrow window the parts and the details lie under the model, where
  you can pull them larger or shut. Tap to select, hold for one more, tap twice to zoom to a part,
  hold a part's name to hide it or show only it. The page makes room for the keyboard, so the model
  and the message box stay in sight. Tested with an emulated phone, not on a real one yet.

### Changed

- **The right button turns the model freely, as in Rhino.** A drag with the right button, or with two
  fingers pressed on a touchpad, turns it about the axes of the screen and around the middle of the
  picture. It can be tilted and turned upside down. It used to turn around the point under the
  pointer and to stop at the top.
- Shift and two fingers still turn around the point under the pointer, with Z up. A model that was
  left tilted stands up again on the way, and so it does when you drag the view cube.
- In a low window the conversation is folded away behind an arrow, which counts the replies you did
  not read.

### Fixed

- The buttons in the bar at the top no longer lie over each other in a narrow window, and neither do
  the tools and the view cube.
- A click on Save straight from a number field saves what you just typed there. It used to save the
  value from before.
- A long message is scrolled in its box. It used to push the model out of the window.

## [0.35.0.0] - 2026-12-22

### Added

- **Push a design through the Fusion on your own computer.** `datum fusion-push --local` sends the
  export to the desktop Fusion that is open instead of a cloud session, without a login and without
  the cloud's quota. Turn on "Fusion MCP Server" first, in Fusion's preferences under General and
  API. When Fusion shows another address than `http://127.0.0.1:27182/mcp`, set it as
  `DATUM_FUSION_LOCAL_URL`. You can look at other documents while it works. A document with your
  unsaved changes is refused (`E0929`) and never closed.

### Changed

- **An update takes a fraction of the time.** The same change to a machine with 14 parts took 32
  minutes through the cloud and takes 3 to 4 with `--local`, every body and every placement
  checked as before. A part that cannot be edited in place is no longer built twice to find that
  out, in the cloud too.
- **Shorter timelines in Fusion.** A block, a cylinder or a drawn outline is built where it ends
  up instead of being moved there step by step, and equal ones in a pattern are one feature. That
  machine went from 941 timeline steps to 499. The first push with this version rebuilds the parts
  this concerns, in their own documents.
- `fusion-push` remembers what it saved (`~/.cache/datum/fusion`), so the next push opens only the
  documents that changed since. `DATUM_FUSION_SCAN_CACHE=off` turns that off.

### Fixed

- The parameter checks of a documents export (`--param-check`) run again. `fusion-push` stopped
  before the first one with "its placeholder is not a string literal of its own".

## [0.33.1.0] - 2026-12-22

### Fixed

- **A carriage is now held everywhere on its way, not only at the checked places.** `datum assembly`
  looked every 25 mm at whether the guide of a `rail_along` carriage holds it sideways. An
  opening between two of those places went unnoticed, and the machine passed although the
  carriage falls out there. The guide is now followed all the way. An opening the carriage fits
  through leaves the claim INDETERMINATE and the report names an `s` inside it; a screw hole, a
  joint or a gap that one of its two pins has already passed does no harm.
- A track or carriage made of several solids (an imported STEP file, a moved `union`) is read as the
  material it is, also where the solids overlap or touch.

### Changed

- A design that passed only because nobody looked between two places can now read INDETERMINATE
  (exit `3`). Close the opening named in the report, or give the carriage a second pin that is
  still held while the first one crosses.

## [0.33.0.0] - 2026-12-22

### Added

- **Change a track in Fusion.** A sweep along a `segment_path` without transitions is exported as
  real, parameter-driven sweeps: change a length, a radius or an angle in Fusion and the track
  follows. The scripts refuse a value that would make it another shape (a turn the other way, a
  climb that does not end level). A path with transitions stays a fixed body. Checked by building
  the exported model again in datum's own kernel, not yet run in Fusion.

### Changed

- **Lines and turns of a `segment_path` are exact.** A sweep along them has true planes, cylinders
  and tori, in the STEP file too, where one fitted spline used to follow the whole path. Only a
  transition is still a spline. A test track with a groove builds in a fraction of the time, and
  its STEP file is an eighth of the size.
- `sub_path` and `rack_along` along a `segment_path` cut its exact lines and arcs.
- `sweep_sections` along a `segment_path` is an error (`E0442`): the path has no points to put
  sections at. Sweep along a `point_path` through the stations you want instead.
- A `segment_path` may have at most 2,500 lines, arcs and transitions, none shorter than
  0.0001 mm (`E0528`).

### Fixed

- A pattern or union of helix sweeps (springs, threads) can be fused with a body it enters. It
  was refused as a wrong solid (`E0417`).
- A sweep whose round outline reaches a little past the centre of a bend is refused (`E0496`). It
  could fold by a few hundredths of a millimetre without a word.
- In a Fusion export, a point that lies on an axis only by rounding no longer jumps to the other
  side when a parameter changes.

## [0.32.0.0] - 2026-12-22

### Added

- **Let the track travel over a fixed carriage.** Fix the carriage to the base and move the
  `rail_along` track over it: `datum assembly` now proves that the track is stopped before it
  runs off either end and stays captured on the way, and tells you how to thread it over the
  carriage. A track over several fixed shoes, or a carriage between two tracks, can be mounted
  too. Before, such a machine was left undecided or refused.
- **Close a rack on its loop.** A `rack_along` whose teeth go all the way round builds as one ring
  when the loop fits a whole number of teeth, and `rack_drive` lets the pinion cross the joint as
  often as the backlash covers.

### Changed

- **Volumes and areas are exact on curved and twisted parts.** They were off by up to 5.5 % on
  imported threads and by up to 300 mm³ on a banked rail. A `volume`, `mass` or `weight`
  obligation close to its limit can now decide differently, and the numbers in a Fusion export
  change in their last digits.
- A volume that means nothing decides nothing: `volume`, `mass` and `weight` obligations on an
  import with an open surface, or on a STEP file made of triangles only, are INDETERMINATE.
- Cutting an imported STL is an error (`E0417`). It used to write an open, unprintable shape as
  if all were well. Import the part as STEP instead.
- `rack_drive` places the pinion to 0.001 mm instead of 0.01 mm, and refuses one pressed deeper
  into the rack than its backlash or its tip clearance allows (`E0526`).
- A `rail_along` range that turns too often to be sampled (about 45 full turns, a very long
  helix) is INDETERMINATE.

### Fixed

- **Designs that passed and should not have.** `datum assembly` missed a collision on a path that
  traces the same circle again and again, or ripples in step with the check's samples; it read a
  guide as closed where only the track had moved; and a part could slide through a loose surface
  of an import unnoticed. All of these are found or left undecided now.
- Mounting steps move only the part that is being mounted. A part whose holder was already out
  was carried along, so a way that was blocked could look free.
- `fuse` and `cut` of a banked rail no longer fail with "the geometry kernel returned a wrong
  solid" (`E0417`) although the result was right, and a small dovetail on such a rail is proven.
- A part held only by another part that is itself unproven is INDETERMINATE, not loose (`E0366`),
  and so is a carriage whose guide leads it on to a stop past the end of its path.
- A `sub_path` or rack that starts past the seam of a closed path builds, and the pinion is
  checked against the tooth that really stands there.
- A `rack_along` with a pitch point far off the path no longer loses part of its end tooth without
  a word (`E0524`).

## [0.31.0.0] - 2026-12-21

### Added

- **Build a carriage that travels along any path.** `rail_along(track, carriage, path, lo, hi)`
  makes a part ride a curved, climbing or closed path between two arc lengths, and
  `rack_drive(rack, pinion)` turns a pinion on the carriage as it rolls along a `rack_along`.
  `datum assembly` sweeps the motion over the whole travel, proves the carriage is stopped
  before it runs off either end of its path and stays captured in its guide on the way (on a
  closed path too), checks the pinion is on the rack's pitch line, in phase and on the rack's teeth over the
  whole travel (`E0526`, `E0527`), and threads the carriage onto its guide in the mounting
  order.
- **Place and measure things along a path.** `on_path(solid, path, s)` seats a part in the
  path's frame at arc length `s`; `path_length`, `sub_path`, `path_stations`, `trace_path` and
  `path_point` read lengths, stretches, evenly spaced stations and points along it.
  `rack_along` cuts ISO 53 rack teeth along a path, with an optional backlash allowance.
- **Write a track as lines, turns and climbs.** `segment_path(start, heading, [...])` joins
  `path_line`, level `path_turn` and grade-changing `path_bend` segments tangentially, with
  optional clothoid transitions so a climb out of a turn has no curvature jump (`E0528`).
- **Print a guide in sections.** A `rail_along` guide made of rigidly joined pieces is proven
  at every transfer: datum looks for a pose where both pieces capture the carriage. A pinion on
  a motor's separate shaft (`attach`ed reference) is proven seated in its bearing.
- **Dovetails on tilted prints.** The dovetail bed proof measures a part printed at any
  `print_up`, and a small tail on a long swept part is measured locally instead of left
  undecided.

### Changed

- **Faster checks on long swept parts.** Collision meshes of swept walls refine only the
  triangles their deviation proof rejects (one ramp section: about 381 000 triangles at the
  first attempt instead of 1.37 million on retry), cones are meshed to their bound, and motion
  checks along long paths clip the still parts per window.

### Fixed

- A module of many small functions no longer hits the nesting limit (`E0005`), while a deeply
  chained top-level `context` default is still refused.
- `fusion-push` measures parts swept along point paths with adaptive integration, so banked
  sweeps pass Fusion's part check; a parametric export keeps a rack-driven pinion's checked
  tooth phase.
- A design whose `main` binds the builder's result with `let` (or takes a part of a returned
  struct) before emitting it exports to Fusion.
- A polygon loft that Fusion would skin differently is frozen with its reason; a resumed
  rebuild that keeps nothing builds the part in its own document; a tree push never moves
  another export's retired document out of the retired folder.

## [0.30.0.0] - 2026-12-17

### Added

- **Draw exact circular arcs alongside straight edges.** Use `outline_profile`
  with `line_to` and `arc_through` for shapes such as keyhole grooves, or
  `sector_profile` for an annular sector. Fusion exports keep the sketch
  arcs editable.
- **Spot faceted curves before building.** `datum check` suggests exact
  alternatives when consecutive points in `polygon_profile` trace a circle.
  The advisory warning `W0486` leaves intentional flat faces unchanged.

## [0.29.0.0] - 2026-12-15

### Added

- **Calibrate printed threads to your printer.** A `datum-printer.toml` next to
  the design names your printers and records, per thread size, the clearance of
  the screw, the standing nut and the lying nut. Every command builds the
  design with it: `check`, `build`, `verify`, `export` (also for Fusion),
  `assembly`, `configure`, `optimize`, `names`, `inspect` and the viewer. `--printer` picks
  the default printer, and a part's own `fdm { printer: … }` overrides it. A
  size that is printed but not calibrated is the warning `W0711`.
- `printed_thread` and `printed_thread_hole` take an optional clearance as the
  4th argument.
- `datum calibrate coupon` writes a marked test coupon: screws standing, nuts
  standing and lying, one per step of a clearance ladder. Grooves mark the
  step and dots mark how the piece was printed. `--steps 1` prints a single
  fit, so you can try one size at one value before printing a whole ladder.
- `datum calibrate record` writes the best printed pair of a coupon into
  `datum-printer.toml` and prints each value it changed.
- A printer can measure its clearances from the plain ISO 68-1 thread
  (`basis = "iso"`) or from datum's tested print thread (`basis = "pretuned"`,
  the default). `printed_thread_iso` and `printed_thread_hole_iso` always build
  on ISO. `datum calibrate coupon --basis iso` writes an ISO coupon, and
  `record` refuses a coupon whose basis does not match the printer.
- `--printed-threads` on `build`, `export` (also `--target fusion`), `assembly`
  and `fusion-push` puts the printed thread into STEP and Fusion files.

### Changed

- STEP files now carry every printed thread as the ISO 68-1 basic thread, not
  the printer-tuned one: a STEP may be machined, and one printer's fit is not
  the part's. STL and 3MF stay byte for byte the same, and every check still
  runs on the printed geometry. Each STEP's report line says which thread it
  carries.
- The Fusion export turns a printed thread into Fusion's own ISO Metric thread
  feature (class 6g / 6H, size and class editable in Fusion).

### Fixed

- Springs of one spec at the same gap are one part in the exported assembly: one Fusion
  document placed at each seat, not one document per spring (`Druckfeder`, `Druckfeder_2`,
  …) that `fusion-push --tree` refused as unnamed parts.
- `fusion-push` rebuilds a part whose joint origin moved from a face onto a circular edge.
  The rebuild used to fail in Fusion (`InternalValidationError : entity`), and the outside joints
  on that joint origin are kept.
- A printed nut on its printed stud is no longer reported as a collision. An
  intersect is now bounded where its operands meet, not by its first operand.

## [0.28.2.0] - 2026-12-15

### Fixed

- `datum configure --headless` no longer writes a wrapper with values the part itself rejects.
  With `require(mouth <= 180mm)` in the part, `--set mouth=500mm` wrote the wrapper and
  reported OK. Now the part's `require`, `ensure` and connection checks run at the given
  values, with the process settings `fn main` declares. A broken one is shown with its code
  and place, nothing is written, and the exit code is 1. The viewer's "Save wrapper" goes
  through the same check.

## [0.28.1.0] - 2026-12-15

### Added

- Every `cut`, `fuse` and `intersect` is compared with its operands: its volume, and for each
  piece of their faces whether it belongs in the result. A solid from the kernel that
  contradicts them is the new error `E0417` at the expression that asked for it. Before, it was
  passed on as a success.

### Changed

- An operand that is a `union` whose parts overlap each other is now `E0417`, and the message
  names the operand to weld with `fuse` first. Before, `cut` reported it as `E0468`, `intersect`
  as `E0490`, and `fuse` returned a solid without that operand and no error.
- The spring mounting search no longer trusts a swept body that lost walls. The kernel gets the
  sweep of a curved body along a slanted direction wrong (a 10 x 10 mm cylinder measured 1267 mm³
  for 1539), and clearances were measured on it. Such a move now counts as not proven.

### Fixed

- `fuse`, `cut` and `intersect` of two lofts that overlap end to end no longer lose one of them.
  Where a twisted wall of one starts in a flat wall of the other, OpenCASCADE loses a line in
  which the two cross, and then drops the solids it cannot close: a lane piece of 74367 mm³
  fused with the next one of 27564 mm³ came back as 27564 mm³. datum now draws that line into
  the twisted wall first. Collision checks had the same gap and could measure such an overlap
  as zero.

## [0.28.0.0] - 2026-12-14

### Added

- A 3D viewer in the browser, contained in the `datum` binary, for working on a
  design together with an AI agent. You click a part, one bore of a plate or a
  single face and write what should change. The agent gets your words together
  with the source line that made what you clicked, the calls and loop passes
  that led there and its exact size. It edits the source and builds again, and
  the page shows the new model with the agent's answer under your message.
- `datum mcp` gives the agent the tools of the viewer. It can open a design, set
  the view, read your messages, reply, look up a point, measure, cut and draw
  pictures in named colours. `user_view` shows the agent what you saw at each click. Claude
  Code can get messages pushed, every other client fetches them. See "Viewer" in
  `AGENTS.md`.
- Free measuring as in Rhino, from any point to any other, on the model, on a
  cut surface or on a grid beside it, with snaps to ends, middles, centres,
  quadrants, crossings and perpendiculars. Each result says whether it is exact
  or placed by eye, and can go into your message.
- A cut view with filled faces. "Face" cuts into the part you clicked, parallel
  to that face, and an arrow in the model moves the cut.
- Touchpad gestures, full screen, and a "model only" mode without panels.
- `datum lookup FILE --at x,y,z` says what lies at a point: the part, the source
  line and calls that made the surface, and the exact surface.
- `datum draw --color-by part|feature` draws every part or construction step in
  one flat, named colour, with a legend of their source lines.

### Changed

- `datum configure` opens in the browser, with sliders and value fields for the
  arguments of a part. `--headless` works as before. `--render` draws with the
  geometry kernel, so its pictures look different. An earlier output file of a
  part that no longer exists is replaced with a note; one you edited by hand, or
  that belongs to another part, is still refused (`E0479`).
- Building `datum` needs Rust's wasm target once:
  `rustup target add wasm32-unknown-unknown`. A missing target is an error that
  names this command.

### Fixed

- `datum build` and `datum draw` of a design that emits several purchased parts
  now give the part each `emit` names. Before, it could be the last purchased
  part of the design, such as a screw instead of the bearing.

### Removed

- The old `datum configure` window (`datum-gui`), and with it the 2D plans whose
  dimensions could be dragged.

## [0.27.0.0] - 2026-12-14

### Added

- `datum assembly` now finds ways in that need a turn. When no part can leave
  along a mate axis, it looks for a path with turns and bends for a single part
  or for a group fastened together. A pivot, slide or rail in the way may be
  opened meanwhile and closed again. Every stretch of the path is proven clear,
  not only sampled, and the mounting instructions list the poses to follow.
- A printed screw that cannot leave straight or sideways may lean over once its
  thread is clear. The instructions give the poses.
- The carry, which brings a closing member home on its guides, now accepts
  guides that are fastened together or have parts resting on them, such as two
  legs with a bottom plate. They go in as one pre-assembled unit.
- A guide that narrows inside a loaded coil through a full lead-in of up to 45°
  can now be proven, with the coils kept centered within 0.1 mm of their axes.
  The instructions say so. The 228-part Hochhaus-Verschalung with chamfered
  legs now gets a complete verified order (exit 0). With square steps it stays
  INDETERMINATE.
- A spring machine can be emitted off its end stops, such as a yoke lifted to
  check the clearances there, and still be proven mountable. datum verifies the
  order where the parts really go together: in another emitted pose of the same
  machine, or with the slide set back to its stop. The report names that pose and
  the instructions end with the move from it. A `reference(…)` part drawn
  differently for the two poses is named when nothing checks the move past it.
  Before, `datum verify` ended with exit 3 and `datum export` wrote nothing
  without `--allow-indeterminate`.

### Changed

- A part that can slide or turn out is no longer reported as trapped. A part
  with no way out still fails with NO-ORDER (exit 1), and the message says
  whether the search for a path found nothing or reached its work limit. That
  search adds a few seconds to a design with a trapped part, up to about half a
  minute for parts with many curved faces.

## [0.26.0.0] - 2026-12-11

### Added

- The spring mounting search now finds more real assembly orders. A
  fastener can first back out of its thread and then move aside. A screwed
  group, such as a plate with its panel nut, can go in pre-assembled, with its
  bolts and nuts checked along the whole path. A closing member, such as a lid
  pushing on springs, may be held by hand until parts that stop it on engaged,
  keyed guides take the push. Before releasing that hold, the instructions now
  say to let any glued joint that carries the push cure first.
- A rail tenon that sits in a groove of its guide is now proven captured from
  its measured cross-sections. A motor on a rail can be RETAINED instead of
  LOOSE.
- The spring mounting search can now CARRY a closing member home on its
  guides. It holds the member one stroke short with its coils relaxed
  underneath. Each guide is pushed in through it until the guide's shoulder
  meets it, then all of them go home together and compress the coils. A member
  with parts fastened to it goes in as a pre-assembled group. The instructions
  say this step by step.

### Changed

- A held closing member compresses a printed coil only when the coil's guide
  is already in, the same as without a hold. On a design whose coils are only
  guided after the closing member goes in, `datum assembly` no longer certifies
  an order that compresses unguided coils. When the closing member provably
  cannot go in once the guide is in, the check says so up front and names the
  closing member, the guide and the part met in each direction. If its guides
  cannot carry it either, it reports NO-ORDER (E0840, exit 1) only when that is
  witnessed: a guide too short to reach into its coil at the start of the
  stroke. Anything else the carry cannot prove makes it INDETERMINATE (W0832,
  exit 3) with the reason: a guide that does not touch the member or that the
  member does not measurably bear on, a bore guide, a square
  shoulder or another face of a guide (a key, a flat) that moves into the loaded
  turns and could catch one, hardware on the member's group in a guide's way,
  guides fastened to each other, or a carry that could not be tried. The Hochhaus-Verschalung (bb0016e) ends
  INDETERMINATE where its legs step square from Ø18 down to Ø16.
- Retention through a groove is reported honestly where the proof runs out.
  A stop that lies beyond the length the tenon is proven held is INDETERMINATE,
  not NOT RETAINED. A part with nothing in its way is still NOT RETAINED
  (`E0366`).

### Fixed

- A printed nut seated on its printed stud is no longer reported as a collision
  because of a feature elsewhere in the stud's part. The thread zone is forgiven
  without the places the screw's material besides the thread stands, and those
  were bounded by the FIRST operand of an `intersect` alone. A part whose body
  is cut out of a tall helper body with `intersect` was therefore bounded over
  the helper's whole length, which swallowed the zone and left the engaged
  thread reported as a hard collision of exactly its engagement annulus. An
  `intersect` is now bounded where its operands meet — its first operand clipped
  to the span and radius each other operand holds — in the thread zone and in
  every turn envelope. Material really fused onto a thread, filling its grooves
  or left in a hole's bore is still a collision. On the Hochhaus-Verschalung the
  ten M8 post nuts (`3-BS-A-2049_Pfostenmutter_M8`, 48.1312 mm³ each, from a
  guide block 100 mm below the stud) now read "screwed in".
- A connector to a shape that belongs to no emitted part is now one clear
  `E0368` error that names both causes, a second call of a builder function
  or a whole part left out of the `emit`. Before, the connector was dropped
  silently, which could leave parts at the origin and produce thousands of
  misleading lines.
- Sliding contacts are split at the plane the moving body lies flush in, so a
  head or board that slides flat on its guide is certified.
- Printed-coil travel is certified past obstacles that stand still, move
  passively or are held by their driver. Both `W0830` warnings on the
  228-part formwork are gone, and its coil force ranges are certified.
- The sideways leg of a bent withdrawal is checked against the whole parts,
  not against the hole part with its thread zone cut away.
- Pre-assembled group members are checked continuously along their path, not
  only at samples, so a thin rib between two samples is no longer missed.

## [0.25.0.0] - 2026-12-10

### Changed

- Check large assemblies many times faster. On a 228-part assembly with
  springs, `datum assembly` fell from 41m 56s to 58 s with a filled geometry
  cache (1m 26s from empty caches). CPU time fell from 10,260 s to 393 s. The
  report is byte for byte the same as before.
- Ask again in under a second: `datum assembly` and `datum export` keep each
  design's verdicts on disk and replay them when nothing they depend on has
  changed (the design, imported files, the datum build and every setting that
  affects a result). An export right after an assembly check no longer redoes
  the checks. `DATUM_GATE_CACHE=off` turns the cache off. When an imported
  STEP file references other files, no assembly verdict is stored or replayed
  (the export's joint-proof and insertion-order verdicts are still keyed by the
  STEP file alone, see TODOS.md). A verdict is not stored when an imported file
  changed during the run, and clearing old entries only deletes files named and
  shaped like cache entries.
- Independent checks (collision, mounting order, dovetails, the spring
  checks) run side by side, each on its own kernel lane, as many as the free
  memory allows (inside a container or CI job, the memory limit it can see). Set
  `DATUM_CONCURRENT_PHASES=off` to run them one after another with less
  memory (5.5 GB instead of 9 GB on the 228-part assembly).
- `DATUM_ASSEMBLY_PROFILE=1` now also shows the CPU time of each phase.
- Fewer spring warnings on real machines. A mechanism whose springs do not
  decide where any part sits is now checked like a plain linkage: its moving
  parts are certified clear instead of getting `W0830`. A printed coil beside
  a linkage the driver moves is cleared from the linkage's sampled travel. A
  carriage that rides flush on two faces of its guide is certified. A
  reference drawn over the machine, such as a string, no longer blocks the
  spring mounting order (`W0832`).

### Fixed

- The bill of materials and the export count a machine emitted in several
  poses once: printed coils, rigid prints, screws and glue are no longer
  counted once per pose (a two-pose machine listed 64 levers instead of 32
  and 6 printed springs instead of 3). Two machines that differ only in what
  their glue joins, or in how many glued joints they have, are still counted
  as two.
- The mounting-order check no longer lets a thin part slip through an
  installed spring's wire between two of the positions it samples; a path it
  cannot prove clear counts as blocked.
- Collision checks now catch contacts on curved walls that the old distance
  check missed (a bar pressed 0.16 mm into an elliptical wall used to pass).
  A design that passed before can now fail with a real collision.

## [0.24.0.0] - 2026-12-08

### Added

- Load a whole print set into the slicer at once: `datum export` now also
  writes one `<deliverable>.3mf` with every 3-D printed part of the
  deliverable. Each print is one object in print orientation, resting on the
  bed, with one copy per part to print. Laser-cut plates, milled, turned and
  cast parts, reference geometry and imported assemblies stay out.
- Warn with `W0516` when a printed part's mesh is not one closed surface (for
  example two bodies that only touch along an edge). The 3MF is still written.

### Changed

- Exported meshes (STL and 3MF, also `datum build -o x.stl`) now stay within
  `--deflection` of the exact surface, checked on every triangle and refined
  until they do. The default deflection is now 0.01 mm (was 0.1 mm), so
  curved parts print without visible facets; their STL files are larger.
- A re-export never replaces a `<deliverable>.3mf` that datum did not write,
  such as a slicer project saved into it. The export stops with `E0510`
  and writes nothing until the file is moved or renamed.
- `datum export -o x.3mf` is refused with `E0508` (the export writes a
  directory).

## [0.23.0.0] - 2026-12-06

### Added

- Give printed coils registered part names for fabrication exports, assembly
  products and the bill of materials.
- Add a rigid tip stem to a printed leaf and check travel up to 30% of its
  span. The large-deflection beam model determines force, strain and the
  working shape. [Stemmed leaf example](examples/printed_leaf_stem.datum)

### Changed

- Check spring statics through screw-retained dovetails and closed connector
  loops. Parallel guides can certify the travel and release of a shared
  spring-loaded pad.
- Search mounting orders in assemblies with more than 32 members. Check
  two-leg withdrawals past loaded springs and report the deepest verified
  state if the search stalls.
- Reuse solved assembly placements during geometry construction. Leaf-force
  obligations measure the finished roots and pads directly.

## [0.22.0.0] - 2026-12-05

### Changed

- Large assemblies export to Fusion faster. On a 228-part assembly with two motion checks and four parameter checks, a cold export fell from 34m 40s to 5m 14s. A repeat export took 1m 40s. Both runs produced the same 398 files as the baseline. The exporter reuses imported STEP products and unchanged part measurements across checks.
- Set `DATUM_EXPORT_PROFILE=1` to see how long compilation, geometry validation, proof checks, each parameter check and Fusion script generation take.

## [0.21.0.0] - 2026-12-05

### Changed

- Threaded chain assemblies can reuse circulation clearance along fixed sections of the
  track. Assembly, geometry export and Fusion script export now require a passing circulation for
  the emitted threaded ride, with at least 0.0002 mm of certified link-to-structure clearance.
  The gate caches the motion report. A failed circulation blocks export. An undecided result
  requires `--allow-indeterminate` to write. On a 72-link test track with a roof and a smooth
  idler, the entry and pull checks took 166 kernel calls, down from 632, over the same
  16,833 samples. Both versions passed.
- The circulation check tests asymmetric wheel parts individually. A crank whose entire
  turning envelope clears its neighbors can be certified over the link pattern's period.
  Oversized contact intervals are subdivided to respect the slide and rotation sampling limits.

## [0.20.0.0] - 2026-12-05

### Changed

- **Run structural simulations without installing CalculiX.** Single parts and assemblies now use the embedded FieldCraft solver. Datum meshes each part using the Gmsh shared library through a bundled worker. Existing FEM source files and obligations use the new backend automatically.

### Added

- **Accelerate larger structural solves on NVIDIA GPUs.** The default backend selects CPU or double-precision cuDSS. Set `DATUM_FEM_SOLVER=cpu` or `cuda` to choose explicitly. Large systems can use a two-level iterative solver that checks the residual of the original equations. The timings report which backend did the work.

### Fixed

- **Measure assemblies even at very small loads.** The solver checks equilibrium relative to the applied load so small forces remain visible to the convergence test.

## [0.19.0.0] - 2026-12-05

### Added

- Define a round-wire compression spring between two located seats using DH or
  1.4310 wire. Check operating preload and stress, measure bearings and guide fit,
  certify clearance and force over declared motion, and verify installation under
  preload before writing geometry. Use `spring_force` obligations to check the
  emitted poses.
- Show the operating coil in assembled CAD and drawings, list its purchase
  specification in the BOM, and export the solved coil as an exact frozen body
  to Fusion. See the [fixed-cap example](examples/compression_spring.datum) and
  [two-pose plunger](examples/compression_spring_travel.datum).

- Add pull springs on measured pins, torsion springs on pivots, single-disc and
  single-turn wave springs, and geometry-only O-ring face glands. Check
  kind-specific force, torque, capture and fit, and include the working shapes in
  assembled STEP, Fusion export and the BOM.
- Fuse a printed leaf spring into its host or apply a separate rectangular printed
  coil. Check finished root attachment, installed clearance, repeated strain and
  layer orientation, and request a linear cross-check with `spring_fem`. Assembled
  STEP shows the working shape. Fabrication STEP/STL preserves the relaxed print.
  [Integral leaf](examples/printed_leaf_spring.datum) · [Printed coil](examples/printed_coil_spring.datum)
- Use `living_hinge` and `flexure_joint` for a one-piece FDM hinge with curved
  working poses. Verify both finished roots, repeated strain and clearance over
  the supported range, and measure its moment with `spring_torque`. Export one
  relaxed STEP/STL print and the bent assembly. [Example](examples/printed_living_hinge.datum)
- Settle passive spring mechanisms under `load` and unilateral `spring_stop` contact.
  Assembly verifies finished stop bearings and reports preload-held contact, reaction
  and signed holding effort. Use `stop_reaction`, `drive_force` and `drive_torque`
  obligations to check emitted poses before writing geometry.
  [Settled plunger example](examples/spring_plunger.datum)

## [0.18.0.0] - 2026-12-04

### Added

- **Push a design into cloud Fusion and keep it in sync.** `datum export --target fusion --documents`
  writes one Fusion document per part, a shared parameters document and an assembly with real
  Fusion joints. `datum fusion-push` builds them in a live Fusion session and checks every part
  against datum's own build. A later push edits a changed part in place and keeps its joint origins
  and face references. It rebuilds only what changed, and it refuses to overwrite a document someone
  edited in Fusion (`E0929`) or one datum did not make (`E0928`). `--tree <root>` files every
  document into a folder tree by the `[tree]` rules in `datum.toml` (`--tree /` is the project
  root), `--hub <name>` picks the hub, and `--only`, `--keep-going`, `--checks-only` and `--dry-run`
  narrow a push. `--param-check` moves a parameter and proves that every document that reads it
  follows.
- **Name your parts and keep a part list.** `part.name = "…";` gives a part its project name. The
  naming convention in `datum.toml` checks it (`E0200`–`E0210`), and the registry `datum-names.toml`
  keeps every name unique with its number and dates. `datum names list | register | rename | retire
  | rebind | backfill` manage it, and `datum names csv` writes the part list as a CSV for Excel,
  with the columns you define in `[partlist]`.
- **Split a part too big for the printer.** `dovetail_joint(...)` with `joint(socket, tail)`, and the
  stacked `lap_dovetail(...)`, join two printed halves rigidly. `datum check` proves the undercut,
  the sliding fit, the neck strength and that it prints (`E0793`–`E0798`). `datum assembly` measures
  the built joint: pulled apart, seated, lifted, pushed, and each tail attached and intact
  (`E0799`). The mounting instructions say to slide the tails in, then bolt.
- **Run FEM on an assembly.** `load_case(assembly, …, contact(mu) | tied())` analyses the members
  together, joined the way the real parts are. Touching faces are in contact or tied, printed
  screws carry their preload, and bolts are springs. Two new obligations are `joint_gap(a, c)` and the stiffness comparison
  `max_deflection(a, c) <= k * max_deflection(b, d)`.
- **Share one configuration across a module.** `context c: Cfg = cfg();` makes a configuration
  available to every function of a module without passing it along. `datum configure` and the
  parametric export flatten a struct argument or a context into its fields.
- **Describe a parameter with a `///` doc comment.** Write `///` above a function parameter,
  struct field or module `context`, or once after it on its line (`tb: Length = 3mm, /// …`).
  The parametric export carries the description verbatim. A Fusion user parameter's comment is
  now the description, the documents the parameter changes and its range
  (`Dicke der Schalbretter … → 1-BS-A-2001_Unterjoch, … (+12) [≥ 1 mm]`) instead of
  `datum: c.tb`. Plain `//` comments are never exported. An item described twice is `E0960`; an
  exported parameter without a description is `W0960`, a description over 160 characters `W0961`,
  a parameter that changes no exported document `W0962` (its comment ends `→ –`).
- Fusion user parameters are recognised by a `datum` / `name` attribute instead of their comment.
  `datum fusion-push` updates a changed description in place (an `update`, never a rebuild) and
  stamps documents of older exports on their next update.

### Changed

- **A stress peak at an idealised sharp edge no longer decides `safety_factor`.** A peak at a
  fixture edge, a joint rim or a sharp inner corner that keeps growing as the mesh is refined is a
  singularity of the model. It is replaced by the hot-spot stress from the field around it and
  listed as warning `W0816`. Each edge is judged on its own, so a peak that settles still counts.
  Next to a singular clamp edge, `safety_factor` may read up to about 5 % above beam theory.
- One named assembly exported in several poses writes `<name>_<pose>.step`, not `<name>-2.step`.
- Fusion scripts are minified by default (`--readable` writes the long form), and large exports
  are split into staged calls.
- `fusion-push` now also rebuilds a document when its constant geometry or its joints change, and
  renaming a part rebuilds its assembly. A parameter change is still an update in place. On the
  first push with this release, a document pushed by an older datum whose content changed is
  rebuilt once, edited in place first so its faces and joint origins stay.

### Fixed

- `fusion-push` never closes a Fusion document with unsaved changes. It never takes over another
  export's documents, never re-signs a document edited in Fusion, and sets a parameter back when its
  check fails part-way. `--dry-run` changes nothing in Fusion. Rerunning a stopped push in the same
  session closes datum's own unfinished copies.
- `fusion-push` rebuilds a part whose constant geometry or joints changed. Before, it reported the
  part as up to date.
- Assembly FEM no longer passes what it did not measure. An unmeasured joint gap is now `W0808`, a
  screw preload the mesh cannot apply is `W0809`, and a missed share of a load region is `W0806`.
  `joint_gap` on a `tied()` case is `E0816`.
- A dovetail tail that is not attached to its half fails `E0799`.
- A part that reads a module context builds the same in `datum configure`, the parametric export
  and the plain build. A configure wrapper for a context declared in the entry module compiles.
- `datum assembly --help` shows its own description again.

## [0.17.0.0] - 2026-12-01

### Added

- **Cut sheet parts from a datum assembly.** Select `laser_cut` to export one millimetre-scale SVG and DXF per plate alongside its STEP and STL. Set `kerf` to the measured cut width, or leave it at zero for compensation in CAM.
- Verify sheet thickness, through cuts and cutter reach on the built solid. The tab-and-slot stand and bonded window examples show how flat cutter paths correspond to solved 3D assemblies. Fusion exports retain parametric plates and joints and record each plate's kerf and sheet normal.

### Fixed

- Each emitted part keeps its manufacturing settings. Later assignments cannot change its cutter files, wall check, or material diagnostic. Conflicting manufacturing settings for a shared part report both uses.

## [0.16.0.0] - 2026-12-01

### Added

- `ellipse_profile(width, height)` constructs an ellipse from its full diameters.
  `spline_profile(points)` interpolates a closed outline through ordered 2D landmarks.
  Both can be extruded, revolved, swept, or used as loft sections. Fusion exports
  ellipses in native sketch features with driving dimensions for both radii.
- `loft_sections([(profile, origin, rotation), …])` blends profiles at independently
  positioned and rotated stations. Fusion exports these features as frozen geometry.
- `surface_patch(rows)` constructs a tensor-product B-spline face from a 3D control net.
  Move an interior control point to reshape its local knot spans. `trim_surface` retains
  a rectangular UV region. `thicken` gives a face signed thickness, and `stitch`
  sews faces sharing their boundaries into a closed solid. Fusion exports the trimmed
  sheet as an exact base feature followed by native Thicken or Stitch. Thickness can
  be edited in Fusion. Control-net and trim edits require re-export from Datum.
- `sweep_sections(profiles, path)` varies the section along open or closed point paths,
  circular arcs, and helices. Each section is pinned to its path station.
- `plain_washer(M8)` and the optional fourth argument of `bolt` add an ISO 7089
  head-side washer. Its thickness shifts the screw, and the assembly export and bill
  of materials include the installed washer.

## [0.15.0.0] - 2026-11-30

### Added

- **Parametric export to Autodesk Fusion: `datum export <PATH> --target fusion -o <dir>`.** The
  part function (`--fn`, else the first `emit`) becomes `<design>.fusion.ts`, a script for the
  Fusion MCP that rebuilds it with its parameters as Fusion user parameters, plus
  `<design>.fusion.params.ts` to change them in the open document.
  - It exports what `datum build` builds. For the deliverable `fn main` emits, the values are
    the emitted call's arguments (`emit plate(80mm)` is an 80 mm plate, a computed argument by
    its value, said in the parameter's comment) and `main`'s `process … { … }` settings apply;
    `--set name=value` overrides a value. With several emits of the function the first is
    exported (a note names the others). Before anything is written the export is compared with
    datum's own build at the same values; any difference is `E0924`, naming the first
    differing number and the likely cause.
  - An assembly keeps its parts, with one Fusion component per distinct part (datum export's
    distinct-print rule, and the same parameters), identical copies occurrences of it at the
    solved poses `datum assembly -o` writes, `br/a` members inside a sub-assembly `br`,
    fasteners and norm panel nuts as purchased components (part number, envelope), custom nut
    solids as parts, `reference(…)` geometry as reference components.
  - **Poses follow the parameters: every part is placed by a Fusion joint.** The connector that
    placed a part in datum's solve becomes a joint — its two mate frames and its motion as
    expressions of the parameters (`docs/targets/JOINTS.md`): glued, nested, bolted and
    panel-mounted parts and screws are rigid joints, a `pivot` is a revolute joint limited to
    its range, a `slide` / `rail` a slider, a `rest` a planar joint, a gear mesh a revolute
    joint at its centre distance, a ball / hinge joint a ball / revolute joint; fasteners ride
    on the plate their head bears on, panel nuts on their panel. Change `plate_height` of the
    `bolted_assembly` in Fusion and plate `b` and both screws move with it.
  - A located interface's mate frame (`provide(face, sig, locator)`) now follows its locator's
    `move` / `rotate` numbers (no more `W0901` for `frame origin ← …`), and a panel mount's
    panel thickness follows the signature's `t`.
  - A pose its joint cannot follow — a fastener's seat or a panel nut's top measured on
    geometry, a mechanism driver `at`, a solved loop, a ride, a gear's tooth phase — is
    reported (`W0920`); a loop that moves (`W0940`) and a freedom no joint kind holds (`W0941`)
    too. A component Fusion cannot build is exported as one exact frozen body (`W0921`).
    A value that follows a parameter but cannot stay parametric is one `W0901` per object, not
    one per number.
  - The joint proofs and the obligations run on the exported design before anything is
    written, with `datum export`'s exit codes. `--strict` refuses any frozen, fixed or
    structural fallback (`E0920`); `--part <name>` exports one component.
  - A script too large for one MCP call (~30 KB) moves its frozen bodies' data into
    `<design>.fusion.data-01.ts`, `-02`, … (a fixed two-digit width), run first in the order
    the main script's header lists by name; a file still over the limit is warned (`W0923`).
    Every data script stores a mark with the export's identity, and the main script checks
    them all before it builds, so data an older export left in the document under the same body
    names is refused, never built.
  - **datum's conditions are checked in Fusion.** The design's `require` / `ensure`
    predicates, `if` decisions and ranges are written as Fusion expressions over the same live
    parameters the geometry follows (editing a derived parameter directly is checked too): the
    parameters script checks them with ALL the new values together (a value that refers to
    another parameter sees its new value) BEFORE it changes any parameter and refuses (naming
    the condition) a value datum would decide otherwise; both scripts check them again after
    the recompute, and a failure there puts every parameter back before the script fails. A
    condition that is a tie at export (`require(a + b <= c)` at 1 + 2 = 3 mm, which Fusion's
    centimetres evaluate as 0.30000000000000004 > 0.3) keeps its outcome; only a clear
    difference counts. A comparison with a count on either side is exact, as in datum. A
    parameter named `constructor` works. A condition Fusion cannot evaluate is warned
    (`W0922`, pointing at its `require` / `if`).
  - The parameters script only changes its own export. The build script stamps the design
    with the export's identity (its file name, its scope — the assembly or the `--part`
    component — and a hash of the model); the parameters script refuses another open design
    and changes nothing unless every parameter it sets exists.
  - **The export builds the design first.** datum's own geometry build of the design at the
    exported values runs before anything is written: `--set width=0mm` on a box is `E0422`,
    exit 1, nothing written. With `--part` the name is checked first (a wrong one is `E0923`,
    exit 2) and only the parts it exports are built.
  - **A re-export cleans up after the previous one.** Files of an earlier export of the same
    design into the same directory that this export no longer writes (an old data script, a
    parameters script) are removed in the same transaction — only files the export wrote and
    nobody edited since: every file starts with a `// datum export <name> <hash>` line. A file
    that is only named like one (your own, an edited parameters script) is kept and reported.
  - `--strict` also refuses a feature held in its form at export (`W0913`: a `cut_opt` whose
    tool misses — also a fixed tool beside a plate whose size is a parameter —, a zero offset), a condition Fusion cannot check (`W0922`) and a file over the
    size of one call (`W0923`); without `--strict` each is a warning.
  - A `pivot` whose range does not contain the principal angle of its pose (limits
    250° … 290° at 270°) is limited to −20° … 20° about the exported pose, not 340° … 380°.
    A pivot is exported at the turn datum placed it at, so a full-turn pivot at its upper stop
    (`at = 360°`, range 0° … 360°) turns −360° … 0° from there, and a turn already inside a
    range wider than a turn stays where it is.
  - Checked in Fusion: a plate, the `sub_assembly` and the `bolted_assembly` examples and a
    hinge match datum's STEPs body for body, before and after a parameter change — the moved
    plate, the screws and the lever where datum puts them, the hinge's revolute joint limited
    to datum's range and turned to a pose datum builds the same way.
    The script's report names every body by the member that holds it, whatever order Fusion
    lists the occurrences in.

### Changed

- **`circle_profile(d)` is an exact circle.** It used to be the inscribed 64-gon, so an
  extrude was a 64-sided prism, a revolve a band of 64 cones and a sweep a faceted pipe. The
  kernel now builds two true half-circle edges for every consumer — `extrude`, `revolve`,
  `sweep` (arc, helix and point paths), `loft` and `offset_profile` — so the faces are real
  cylinders, tori and pipes. Existing designs change slightly, because a solid built from a circle
  grows by the 64-gon's missing area (+0.161 % in volume for an extrude, sweep or revolve of
  a circle, e.g. `examples/sweep_pipe.datum` 3695.1591 → 3701.1017 mm³); a loft through a
  circle blends different surfaces (`examples/loft_transition.datum` about +0.7 %). The
  parametric export's equivalence checks no longer carry a 64-gon allowance: datum and the
  exported model agree within 1e-6 for circles too, lofts included.
- **`rounded_rect_profile(w, h, r)` builds exact corner arcs.** Each corner used to be a
  16-segment polygon (the whole outline a 68-gon); the kernel now builds four straight sides
  and four true quarter arcs for every consumer (`2r == h` is a stadium, `2r == w == h` the
  circle), so the corners are real cylinder / torus faces. A small geometry change: a solid
  built from a rounded rect grows by the polygon's missing corner area, e.g.
  `extrude(rounded_rect_profile(40mm, 20mm, 9mm), 10mm)` 7300.60 → 7304.69 mm³ (the exact
  `(w·h − (4−π)·r²)·height`, +0.056 %). The parametric export's rounded rectangle now
  matches datum within 1e-6.
- **A `fillet_profile` of an offset round profile says "already round" again.**
  `fillet_profile(offset_profile(circle_profile(d), -1mm), 0.5mm)` built before the circle
  became exact (the offset 64-gon had corners) and then failed in the kernel with a vague
  "no sharp corner to round". `datum check` now rejects it with the `E0488` "base is already
  round" message — likewise an offset of a `rounded_rect_profile` whose corners stay round;
  an inward offset deeper than the corner radius leaves sharp corners, which a fillet rounds
  as before. An offset that collapses the profile (`offset_profile(circle_profile(10mm),
  -6mm)`) is not called round: its own `E0487` is reported. The chain walk of this check is
  charged to the evaluation fuel.
- **A rounded rect whose side is shorter than 1e-7 mm builds.** A side of `rounded_rect_profile`
  between 1e-9 and 1e-7 mm long (`w − 2r = 5e-8 mm`) was kept as an edge the kernel refuses
  (`E0443`); it is dropped like a stadium's, in datum and in the parametric export.

## [0.14.0.0] - 2026-11-30

### Added

- **Say which part of a printed screw turns.** `screw(hole, thread, turning(hole))` turns the
  hole's part: a nut screwed onto a fixed stud is checked at every angle, and the stud's part
  (a bracket keyed in its hole) stays at its modeled angle instead of being swept round its stud
  into false collisions. `turning(hole, thread)` turns both, for when either may turn or it does
  not matter which. Without the argument the thread's part turns, as before. A swept nut keeps
  its threaded bore empty, so the stud inside it is no collision. `turning(…)` names the screw's
  own operands, each once (`E0770`).
- `W0772`: a hint at `check` when a `screw` turns a part that is held (the ground part, or fixed
  to it by a panel mount, a bond, …) while its hole's part is free; `turning(thread)` silences
  it. The same hint flags `turning(hole)` on a held hole part while the thread's part is free;
  `turning(hole, thread)` silences that one.

## [0.13.1.0] - 2026-11-30

### Fixed

- **A part that floats on its `rest` holds nothing down.** A hinged lid whose `rest` contact is
  not proven (`E0786`, or `W0786` when it cannot be measured) was let back in as a stop once its
  own slide-off claims held, and then retained a part nested under it. It is now no stop for
  another part, and neither is a part fixed to it (unless that body is fixed to ground). The
  nested part is `E0366` beside an `E0786`, and INDETERMINATE beside a `W0786`. A part turning
  on a pin of the lid is still held on that pin.
- **A far moving pair of an untraced screwed part is not passed.** A moving pair with a screwed
  part the view cannot turn (`W0771`) was dropped unlisted when its boxes at the modeled angle
  were apart over the whole sweep, so that motion's line read PASS. It is now listed
  INDETERMINATE, and so is the motion.

## [0.13.0.0] - 2026-11-29

### Added

- **Machines with moving parts.** Write a machine as parts, connectors and `assembly(...)`, and
  datum proves that it mounts, that every part is held and that it moves freely. New connectors:
  - `screw(hole, thread)` puts a printed screw in a printed thread, placed by the two builders'
    frames, with the same size and pitch and at least 3 turns engaged (`E0770`–`E0772`). The
    screw may overlap its hole part only with its thread, and since its final angle is not
    controlled it is checked at every angle at once.
  - `pivot(axle, hub [, lo, hi [, at]])`, `slide(guide, carriage, lo, hi [, at])`, `rail(…)` and
    `rest(support, part)` are joints with coordinates. Datum checks the bore fits (`E0774`,
    `W0770`), the ranges and poses (`E0773`), that a rest's support faces up (`E0775`) and that
    the part really sits on it (`E0786`, or `W0786` when the contact cannot be measured).
  - `reference(solid)` and `attach(part, reference)` add environment and space-claim geometry
    (`E0782` when the target is no reference).
  - A function of your own with one of these names replaces the connector only in the module
    that declares it, never inside an imported library.

  What datum now does with them:
  - **Loops:** closed loops (parallelogram linkages) are solved at each pose. A loop that does
    not close, or a driven joint whose `at` its loop cannot reach, is `E0776`, and a joint pushed
    out of its range is `E0777`.
  - **Held:** every hub and carriage is proven captive within its engaged length, together with
    whatever is rigidly fixed to it. A pin that turns in a bore of the base, or of a part held to
    the base, is proven against sliding off too, and a pivot's engagement is measured on the
    finished pin and bore. A part that can come off is `E0366`, which for these joints says it
    "can slide off its pin / guide".
  - **Motion:** `datum assembly` sweeps every declared range and checks every moving pair, panel
    nuts included. Where the samples lie far apart it proves the gap between them or adds
    samples, and a pair it still cannot certify, or a part it cannot measure, is INDETERMINATE,
    never a pass. A free pivot that no sweep turns gets a note.
  - **Mounting:** the insertion search also tries L-shaped paths, whose second leg may run along
    a horizontal diagonal, and maneuvers (lift a part off its rest, move a carriage within what
    is left of its range), also to free a different part. On a 141-part formwork machine, five
    screws under two overhanging walls get clear only at 45°, and they, their boards and the
    yoke now mount in a verified order. The mounting instructions are written from that order,
    with each move (`moving diagonally toward +X −Y`), the action, the parts held by hand and the
    moves back home. A maneuver datum cannot apply leaves the order INDETERMINATE.
  - **Parts datum cannot turn:** a screwed part with a pattern, sweep, loft or import in it
    cannot be checked at every angle (`W0771`). Its pairs, the insertion order and the claims and
    obligations that read it are INDETERMINATE (exit 3), never passed at the modeled angle.
  - **Obligations:** the checks run on a fast view (threads as plain cylinders, screwed parts at
    every angle), so the 141-part machine checks in minutes. There, only
    `clearance(a, b) >= x` and `interference(a, b) <= v` between two parts that are not one
    screw's pair are measured, since extra material can only make those fail. FEM, volume and
    mass, `clearance <=`, `interference >=`, a whole layout's `interference(x)` and any
    obligation on a screw's own two parts are measured on the real parts, as `datum simulate`
    sees them.
  - **Export:** `datum export` of a mechanism writes one assembled STEP per `emit` (real threads,
    references, fasteners and panel nuts included) and one print file per distinct print with its
    own count. Parts share a print file only when they have the same geometry, print
    orientation, process and material, and a second machine in the same file gets its own files.
    The assembled STEP is written together with the parts, so a failed write keeps the previous
    files.
  - **Interfaces:** `provide` returns its interface, and a face may carry several located
    interfaces. One at the same place as an earlier one on that face is `E0332`.

  None of these checks apply to a design without these connectors, and its mounting search makes
  no maneuvers.

- **`printed_thread(d, pitch, length)` and `printed_thread_hole(d, pitch, depth)`: 3D-printable
  metric threads, FDM only.** The clearances come from tested printable threads (M5×0.8 to
  M12×1.75). Both parts are the ISO 68-1 external profile scaled radially. The hole cutter's
  factor falls with the size through the tested cutters (1.100 for M5, 1.083 for M6, 1.075 for
  M10, 1.070 for M12; linear in between, 1.07 above). M8 is interpolated (1.079), since its
  tested cutter (1.060) was tighter than both neighbours. The screw is the tested M6 printed
  screw (ISO × 0.9, Ø5.4) for M6 and M7, and the plain ISO profile from M8 on. Both reproduce the
  tested bodies to 0.002 mm. The screw's tip is chamfered and the hole's entry is chamfered down
  to its minor bore, so the screw finds the hole. A screw and its hole must engage by at least
  0.1 mm radially, or `E0499` suggests a pitch that does. A hole on its own is judged with a
  bought ISO screw, so an ISO coarse M7 hole passes. Impossible dimensions, a hole shallower than
  its entry chamfer and a thread in a part not made by `fdm` are `E0499` too. The process is read
  from the part the thread ends up in, so `.process = fdm` and `datum configure` work.
- **Shaded renders work without a display.** `datum draw --color` and the `datum robot-plan`
  sheets render through OpenCascade, whose GL driver needs an X server. When `DISPLAY` is not
  set, datum now starts its own private Xvfb and stops it when the process ends, however it
  ends, so a headless machine or CI only needs Xvfb installed. No `xvfb-run` wrapper is needed,
  and `cargo test --workspace` passes headless. The server listens on no network port and admits
  only datum, which hands it its key through a pipe, never a file. Without Xvfb the render is
  `E0471`, whose message names the install, and a server that does not start within 10 s is
  stopped with `E0471` too. `DATUM_XVFB=<path>` names a different Xvfb executable.
- **`datum inspect <PATH>` measures a geometry file or a design.** It reads a STEP file (every
  solid, named by its product path), an STL (each separate piece of the mesh is its own body; a hollow part stays one body)
  or a datum design, and reports each body's volume, area, centroid, box and topology. A body
  whose faces bound no volume says so instead of printing 0, `--body N` picks one body, and a
  design also prints its build notes and warnings. `--section x=0` lists the exact curves a plane
  cuts, with each line's angle, each arc's radius, and fitted lines and arcs for B-spline curves.
  `--ray` shows where a line enters and leaves each body and reports a tangency as a touch.
  `--thread` measures each body's thread from exact rays (axis, pitch, diameters, flank angles,
  handedness and the ISO 68-1 profile it matches, with nominal size and radial scale). It then
  lists every screw / hole pair of the same hand with its flank gap, axial play and engagement.
  On the tested M6 thread set this gives pitch 1.0000, majors Ø5.4000 / Ø6.0000 / Ø6.4980 and a
  flank gap of 0.24 mm for the printed screw in its cutter. A requested measurement that fails
  is `E0792` (exit 3), and a `--ray` / `--axis` point beyond 10 km is a usage error (exit 2).
  Measuring a supplied part no longer needs a hand-written OCCT or mesh script.
- **Built shapes are cached on disk across runs.** Datum now keeps every shape that took at
  least 40 ms to build, keyed by a content hash of what built it, in its own
  `datum-geom-cache-v1/` folder under `~/.cache/datum/geom` (or `$XDG_CACHE_HOME/datum/geom`). A
  re-run reads unchanged parts back instead of rebuilding them, and a repeated construction in
  one run is read back too, such as the same thread cut into twelve identical fork cheeks. On a
  formwork machine with printed M6/M12 threads, the threaded yoke reads back in 0.8 s when
  unchanged, and re-running `datum export` on the unchanged design takes about 9 s instead of
  79 s. Results are byte-identical whether a shape comes from the cache or is built, since no
  boolean, fillet, chamfer or shell changes the shape it is given. A shape is stored only if it
  reads back exactly, a damaged or foreign entry is rebuilt, never served, and the cache never
  deletes a file it did not create. `DATUM_GEOM_CACHE=off` switches the cache off;
  `DATUM_GEOM_CACHE=<dir>` and `DATUM_GEOM_CACHE_MAX_MB` (default 1024) move and cap it.
- **A union deliverable exports as a named, grouped STEP.** Each nested `union` becomes a
  sub-assembly, and each member is a component named the way it was written in the source: the
  `let` binding, the called function, or `name 1`, `name 2`, … for a spread. Identical parts are
  one product placed several times, and each distinct part gets its own colour. An assembled
  layout opens in a CAD program with readable names, with no extra combining tool. `datum export`
  also names the members of a bare `union` deliverable this way instead of `part-<i>`, and each
  file is byte-identical to the one a separate `datum build -o` writes.
- **`interference(x)` checks every pair of parts.** `obligation(interference(layout) <= 0.0,
  fdm)` measures the volume that the solids of `layout` share with each other, pair by pair. A
  failure names the largest overlapping pairs and where they meet, for example
  `schrauben/schraubensatz 3/gelenkschraube_2 <-> joch: 0.8mm³ at (x, y, z)`. It checks the 136
  solids of a machine in about 7 s.
- **`import_geometry` can import one product of a STEP file.** Writing
  `import_geometry feld "ref.stp#spielfeld_asm v8";` reads only the product or sub-assembly with
  that name, at its position in the file. This takes a customer's playing field without the old
  formwork that the same file holds. A name the file does not contain is `E0498`, and a selector
  on an STL or on `import_assembly` is `E0447`. A `#` that is part of a folder or file name
  (`proj#2/`) still reads as part of the path, and product names with non-ASCII letters match as
  written.

### Changed

- **`datum assembly` is about 17 times faster on a big machine.** On a 141-part formwork machine
  it takes about 2.5 minutes instead of about 43. The sweeps (insertion order, maneuvers, keyed
  turns, retention lifts, the motion check) are judged on triangle meshes whose distance from
  the real surface is measured, at most 0.0125 mm (a part whose mesh is farther off keeps the
  exact kernel). A sample counts as apart only when the meshes' gap is wider than both
  deviations, as a contact (within 0.025 mm) only when a proven bound keeps the real overlap
  within the allowance, and as a collision when the overlap is proven or estimated well above
  it. Every other sample goes to the exact boolean, on bodies clipped to where they can meet. A
  member's pairs are judged in parallel, and the checks build each view of the design once and
  share it. The report is the same with the meshes switched off (`DATUM_MESH_COLLISION=off`) and
  with the shared views switched off (`DATUM_LOWERING_MEMO=off`). `DATUM_MESH_DEBUG=1` lists what
  the meshes leave to the kernel, and `DATUM_INSERTION_DEBUG=1` lists each stuck part's candidate
  withdrawals with their blockers and the maneuvers tried and applied.
- **Repeated parts are written once in STEP.** When several members of an exported shape are
  rigid copies of each other (a union of moved copies, 32 identical levers, 80 screws), the STEP
  file stores the geometry once and places each copy. A machine layout dropped from 31 MB to
  15 MB. A part counts as a copy only when its topology and every curve and surface match the
  first one under one rigid transform, cylinders included; anything else is written in full, as
  before. Reading the file back gives the same solids in the same order.
- **`fuse(a, b, c, …)` runs as one boolean.** Before, datum fused the operands one at a time, so
  every later operand was intersected again against all the thread flanks already fused in. A
  yoke with 32 threaded cheeks now builds in 15 s instead of 32 s without the cache, and a head
  with four M12 threads in 7 s instead of 15 s. The one boolean is exact, so there is no
  step-by-step fallback.
- **`interference(a, b)` between two compounds works solid by solid.** Each pair of solids whose
  bounding boxes overlap is tested, and a pair that is provably apart is skipped without a
  boolean. 80 screws against a yoke used to run out of memory and now takes seconds. Where two
  solids of one side overlap each other, their shared volume is counted once.
- **An obligation can measure a shape that is not a member of the emitted union**, provided the
  design has no connectors. Such a shape is measured on its own geometry, where it was built,
  instead of being reported INDETERMINATE. When the emitted deliverable moves the two operands
  differently (`emit union(move(a, …), b)` with `clearance(a, b)`), the obligation is
  INDETERMINATE instead of measuring a distance the deliverable does not have.

### Fixed

- **`helix_path` sweeps build real springs and threads.** The profile used to stay flat in the
  plane the helix starts along, so `sweep(circle_profile(3mm), helix_path(20mm, 8mm, 3))` came
  out as a flat ribbon of 169 mm³ instead of a 2660 mm³ spring. The profile is now the helix's
  axial section, with local `+X` pointing radially outward and `+Y` along the axis. The spine is
  an exact helix, so a V profile on a core is a true screw thread whose volume matches Pappus. A
  profile that reaches the axis, or is taller than one pitch, is now `E0443`. An M6 thread now
  builds in about 0.07 s (a hand-sampled `point_path` took 7 s) and writes about a third of the
  STEP size.
- **Booleans with swept solids keep all their material.** A `sweep` (helical, along a point path
  or an arc) is built of B-spline faces that lie up to about 3e-5 mm off the exact sweep, but
  OCCT left them claiming 1e-7 mm. A shape built to touch the exact sweep, such as a countersink
  cone whose top circle lies on a thread ridge's inner face, then made every boolean with it drop
  material. The ridge fused with that cone measured 0 mm³, and the fuse of a ridge, its core and
  the cone came back as the bare core. Each swept solid now carries its real surface error as
  its face tolerance, and those fuses come out whole.
- **`clearance` no longer takes minutes against swept bodies.** Measuring a swept B-spline body
  (a 2 mm cord routed through a machine) against a large compound took 11 minutes and 2.5 GB,
  because OCCT tested every vertex of the compound for lying inside the sweep. Datum already
  settles nesting with one probe per piece, so that per-vertex pass is skipped. The same check
  now takes seconds, and a 16-obligation `datum verify` went from 28 minutes to 34 seconds. The
  measured values are unchanged. The speedup also applies to assembly collisions, insertion
  sweeps and the joint proofs.
- **A failed write never deletes the file already at the output path.** When a STEP write
  failed, `datum build -o`, `datum export` and `datum assembly -o` deleted the file at the output
  path, even a read-only one, and the STL and assembled-STEP writers cut it short before they
  could fail. Each file is now written beside its target and moved into place only once it is
  complete. A target you cannot write is refused before anything is written, and an existing
  file keeps its permissions.
- **A FEM region made of overlapping or touching solids is measured correctly.** The part's
  surface inside two of the region's solids was counted once per solid, so `datum simulate`
  could report a false `W0806` (a region the mesh cannot resolve) and leave the case
  INDETERMINATE.
- **An imported STL is measured as the solid it bounds.** An STL reads as triangle faces with
  no solid. `interference(layout)` and the solid-by-solid `interference(a, b)` skipped it, so a
  500 mm³ overlap with an STL member measured 0 and `interference(layout) <= 0` PASSED, and an
  assembly collision of an STL member with a member of several solids passed the same way.
  Against a single solid, a boolean of the faces measured 411.76 mm³ for that overlap and 0 for
  a body wholly inside the mesh, and `clearance` read the 1 mm gap to the faces for that body.
  The mesh is now closed into the solid it bounds and measured like any solid. A mesh that
  bounds none (open, non-manifold, or with a closed surface inside another, such as a cavity)
  makes every check where it meets another body INDETERMINATE, never a pass.
- **The motion check proves the travel between samples.** A part's travel between two samples is
  bounded through a solved midpoint, not by the chord between the end poses, so a slider
  reversing at a dead point or a coupler moved round a circle is no longer certified clear
  through a stop between samples. An interval where the parts touch at both ends is split at the
  plane they rest on and certified on both sides, so a narrow stop between two samples of a
  carriage on its guide is found; an interval leaving a contact is certified only on a proven
  bound, otherwise it is INDETERMINATE. A kernel common volume that is NaN, infinite, negative or
  on the allowance leaves the sample unmeasured.
- **The mesh judge no longer calls a flush overlap a contact, and never meshes an open surface.**
  An overlap whose surfaces meet only flush or edge-on (a T-slot slider driven past its slot's
  end) collides. A mesh whose edges do not all pair up is not built, so the kernel measures that
  part and its contents are never judged apart.
- **Retention proofs stand on the finished parts.** A slide's or rail's slide-off stop is bounded
  by the finished guide (a rod inside the carriage's bore, or its tenon held in a groove); a stop
  where the guide cannot be measured is INDETERMINATE. A printed screw withdrawn deeper through
  its hole gets that way's thread exemption. A screwed part the view cannot turn (W0771) that
  rides with a hub or carriage proves no stop (INDETERMINATE) and shows no `rest` contact
  (W0786). The retention view drops a printed screw's tip chamfer and cuts the hole's entry
  countersink, so it stays a subset of the real parts. A placement whose rotation is not a proper
  rotation is an error, never the identity. A located design without printed screws or mechanism
  joints mounts its imports again.
- **Obligations read screwed parts at every angle, within one deliverable.** `interference(x) <= v`
  and obligations between a screw's two parts, including one on an emitted root or any union of
  members, read screwed parts as turn envelopes with the engaged thread exempt, like `datum
  assembly`. `datum verify` measures an obligation within one emitted deliverable, never a member
  of one pose against a member of another. A printed screw's engaged length (its three-turn
  check, E0772, and its mounting turns) is bounded by the material its hole part holds along the
  thread. `interference(x)` on a union of members names each overlapping solid by its members.
- **No input can stall a check or exhaust memory.** The printed-thread process check after `main`
  is linear; the named product tree of a union deliverable is bounded; a STEP whose shared
  products expand to more than 100,000 instances, nest deeper than 64 levels, or contain
  themselves is refused at once (E0446 on import). A failed STEP read or write no longer leaks its
  XCAF document. `datum configure` no longer reports an E0499 that `datum build` does not.
- **Exports keep the file's access and links.** Replacing an export keeps its ACL and extended
  attributes, writes through a symlink (also a dangling one), keeps hard links, and overwrites a
  writable file in a read-only directory; a failed write still never touches the existing file.
  On macOS, `datum draw --color` and the robot-plan sheets no longer need `DISPLAY` or Xvfb.
- **`datum export` and `datum inspect --thread` count and measure right.** A custom `panel_mount`
  nut shared by several mounts is counted once per mount, and a mechanism design no longer writes
  a STEP and STL for a standalone `reference(…)`. `--thread` searches the ISO phase over the whole
  pitch (a flat root no longer reads `NOT this profile`), reports an unresolved flank or a failed
  ray as `not measured (E0792)` with exit 3 instead of `NaN°` or `thread: none`, and knows M45,
  M52, M56 and M60.

## [0.12.0.0] - 2026-11-25

### Added

- **Joints that cannot fall apart.** `ball_joint(...)` and `hinge_joint(...)` build both mating
  features from one spec, size the fit from your print settings, and prove before any file is
  written that the joint assembles, stays retained over its whole reachable motion and moves
  freely, at worst-case print tolerance. Styles: `keyed` (reported as conditional, naming the
  pose where it comes apart), `snap`, `snap_repeated` and `snap_locked` (a printed collar locks
  the fingers after the snap, so retention comes from the hooks' strength). Plus `peg_joint`
  (rigid, locked) and `tongue_joint` (a compact locked tongue snap). Datum also checks that every
  joint feature survives intact and attached in its finished part and that nothing intrudes
  into its flex room. `datum assembly` prints a per-joint proof table.
- **FEM for printed parts.** `load_case(part, [fixture(region)], [force(region, (Fx, Fy, Fz))])`,
  `joint_tension(part, a, b, T)`, and the obligations `safety_factor(part, case) >= x` and
  `max_deflection(part, case) <= y`. `datum simulate` meshes with gmsh and solves with CalculiX
  using a print-aware material (solid perimeters, infill-scaled interior, weaker bonding and
  shear between layers). It refuses a number where the stress does not settle (a sharp corner),
  refines small fillets on its own and writes VTU files. `build`, `verify` and `export` take
  `--fem`; without it FEM obligations report "not run".
- **Chain motion.** `ride(track, path, links, phase, tensioner(...), wheel(...))` puts a chain
  on a closed track, closes the loop through the tensioner and turns sprockets with the chain.
  `datum simulate --motion` checks joint ranges, tensioner travel and clearance over a full
  circulation with certified bounds. Ride chains are proven to assemble open (one snap per
  joint), to thread into an enclosed channel (`thread_from`, `drop_in`) and to close with one
  snap at slack.
- **Forces and stresses in the language.** `N`, `kN`, `MPa`, `GPa`, and derived types such as
  `Force`, `Stress`, `Area`, `Volume`, `Torque`, `Stiffness`, `Mass` and `Density`; `N/mm²` is
  `MPa`. `datum configure` and `--set` tune every named unit type.
- **Print settings and materials.** `process fdm { infill: 0.2, perimeters: 3, running_clearance: 0.3mm };`,
  per-part `part.process = fdm { ... }`, `part.material = petg;` and `part.print_up = (0, 0, -1);`.
  PLA, PETG and ABS carry stiffness, XY and Z strength, interlayer shear and a recoverable snap
  strain (see `docs/MATERIALS.md`). New `volume`, `mass` and `weight` obligations and
  `standard_gravity()`.
- **Modeling.** `sphere(d)`, `revolve(profile, angle[, axis_offset])`, `point_path` and
  `closed_point_path` sweeps that keep the profile upright along an `up` direction, list
  comprehensions, `concat`, `asin`, `acos`, `hypot`, `min`, `max`, struct names across modules
  and struct field reads.
- **`datum export -o <dir>`** writes every part as a STEP solid plus an STL already turned into
  its print orientation.

### Changed

- Files are only written for proven designs: `build -o`, `export` and `assembly -o` write
  nothing when a joint proof fails (exit 1) or cannot be decided (exit 3, unless
  `--allow-indeterminate`).
- `datum assembly` analyses exactly the assemblies you emit, and its insertion order no longer
  depends on the order of a glue's arguments.
- Big assemblies are much faster. Identical geometry is built once, the insertion search reuses
  pair results and skips parts that are far apart, and proof verdicts are cached between
  `assembly` and `export`.
- Builds natively on Ubuntu 26.04 against the packaged OpenCASCADE 7.9 (`libocct-*-dev`), gmsh
  and CalculiX. The Docker image is now only needed for CI.

### Fixed

- A solid sitting entirely inside another is no longer reported as clear by the collision,
  clearance and joint checks.
- OpenCASCADE crashes when hidden-line removal or fillets ran on several threads, and a fault
  handler that could hang the process. Ctrl-C stops a build again.
- Parts carved around a curved insert export to STEP again.
- Deeply nested expressions give the error `E0005` instead of a stack overflow.
- A failed `datum export` never deletes files that were already in the output folder.

## [0.11.0.0] - 2026-11-15

### Added

- **`panel_mount(hole, part, nut)`** — the optional 3rd argument models the part's own panel nut
  (`hex_nut(M…)` or a nut `Solid`). `datum assembly` places it coaxially under the panel (thickness
  from the hole signature's `t`), exports it as its own named solid in the assembled STEP,
  collision-checks it against every member but its own part (thread engagement), and keeps it out of
  the insertion sweep. `E0505` not a nut, `E0506` no panel thickness, `E0507` unplaceable in the
  export. New `examples/panel_mount_nut.datum`.
- **Small fasteners: ISO 4762 M2 / M2.5 cap screws and ISO 4032 M2 / M2.5 nuts.** `cap_screw(M2, 6)`,
  `cap_screw(M2_5, 8)` (M2.5 is spelled `M2_5` — `M2.5` is not one token — and designated `M2.5x8`),
  `hex_nut(M2)`; M2 lengths 3–20, M2.5 lengths 4–25.
- **Located interfaces.** `provide(face, Sig { .. }, locator)` gives an interface a mate frame (the
  locator solid's construction frame); connectors joining located interfaces make the frames
  coincide, so parts land in tilted pockets and on multi-hole bolt patterns exactly. A misaligned
  redundant mate (a mis-drilled hole) is `E0365`; mixing located and un-located is `E0358`.
- **`glue(a, b)`** — an adhesive bond (all 6 DOF); `datum bom` adds a `consumables:` adhesive line.
- **`nest(pocket, part)`** — a form-fit nest that `datum assembly` PROVES retained with real
  geometry (lift-out blocked by a constrained member, spin axisymmetric or form-locked); otherwise the
  part is LOOSE with `E0366` naming the free direction.
- **`panel_mount(hole, part)`** — a bought part clamped through a panel hole by its own nut.
- **World-frame DOF + general-axis insertion order.** Located parts are checked by the rank of their
  constraints in world coordinates and insert along their own mate axis (disassembly search, so
  "nest first, then close the cover" is found in any member order); located bolts check tool access
  along their axis.
- **`datum assembly <path> -o out.step`** — ONE assembled STEP: every member at its solved pose as a
  named, coloured solid (names from the `assembly(a, b, …)` bindings) plus every bolted fastener's
  envelope, byte-deterministic (`E0501`–`E0504`). Instructions now name members by their binding.
- **`examples/glued_assembly.datum`** — tray + nested disc and board retained by a lid bolted with
  3 × M2x6, plus a glued pad.
- **Math functions** `sin`/`cos`/`tan(Angle) -> Dimensionless`, `atan2(Length, Length) -> Angle`,
  `sqrt(Dimensionless)` — usable in `let`, parameter defaults (`inset: Length = h * tan(draft)`,
  shown live in `datum configure`) and `require`/`ensure`. Domain errors (`tan` at a pole, `sqrt` of
  a negative, `atan2(0, 0)`) are `E0485`. A user `fn` named like a builtin is now `E0100` (it could
  never be called — builtins win at the call site).
- **Custom 2D sections**: `polygon_profile([(x, y), …])` (an arbitrary simple outline, validated at
  `datum check` — `E0486`), `offset_profile(p, d)` (round-join grow / shrink — collapse is `E0487`)
  and `fillet_profile(p, r | [r, …])` (exact tangent-arc corners, uniform or per corner; the fit is
  checked exactly — `E0488`). They compose and feed `extrude`/`sweep`/`loft` unchanged.
- **`mirror(solid, nx, ny, nz)`** — the opposite-hand copy (reflection across the plane through the
  origin; zero normal `E0489`) — and **`intersect(a, b)`** — the boolean common volume (an empty
  result is `E0490`, never a silent empty solid).
- **`cut_opt(base, tool)`** — the optional cut: a tool that misses the base leaves it unchanged with the
  non-fatal warning `W0491` (printed by `build -o`, `draw`, `verify`) instead of `E0468`. Lowering now
  carries non-fatal warnings (`geom::lower_shape_to_with_warnings`, `DischargeReport::warnings`).
- **`examples/profiles_trig_mirror.datum`** — a sketched shelf cleat using all of the above (a
  `tan`-computed polygon section, per-corner fillets, an inward-offset recess, an `intersect` heel,
  an optional `cut_opt` notch) and emitted as the `mirror`ed left-hand part.

### Changed

- **`datum draw` views are now seen from the correct side (third-angle) — intentional
  default-output change.** TOP was really seen from below and RIGHT from the left, so top-face
  slots/pockets drew dashed. TOP is now seen from above (`+Y` up), RIGHT from `+X` (`+Y` right),
  ISO from front-right-above (was back-right-above), FRONT unchanged; the title block states
  `3rd-angle projection`. Every default sheet (svg/pdf/png), the configure GUI plans and the
  robot-plan sheets change accordingly; still byte-deterministic.

### Fixed

- **Pre-landing review fixes.** Naming the members of a nested `assembly()` walks each sub-part
  once and is fuel-bounded (a doubling chain of reused sub-assemblies no longer exhausts memory;
  a runaway is `E0300`). `cut_opt` keeps a real small cut in a large body instead of reporting a
  `W0491` miss. Two nested parts joined only to each other no longer count each other as fixed,
  so they stay pending retention instead of passing as "no loose parts". A member with no
  retention probes is never counted as retained or as a blocker. A located bayonet is
  `Indeterminate` until its twist motion is checked, instead of `Ordered` after a straight
  withdrawal alone.
- **Part STEP exports are byte-deterministic.** `datum build -o part.step` pins the FILE_NAME header
  (name = the output file name, time stamp `1970-01-01T00:00:00`, author/organisation `datum`) with
  the same helper the assembled export uses, and names the PRODUCT after the file stem (OCCT's default
  carried a per-process counter), so re-exports no longer differ.
- **Intermittent SIGSEGV in the parallel `datum-occt` tests (~3 % of runs).** Two threads building
  their first STEP reader/writer at once raced OCCT's unlocked `STEPControl_Controller::Init()`
  registry insert (`XSControl_Controller::Record`, caught under gdb). The STEP/XCAF registries are
  now initialized once inside `new_ctx()`'s mutex and every STEP/XCAF entry point runs under one
  process-wide lock. A barrier-synchronized 16-thread STEP write+read regression test, run alone 100×:
  15 crashes on the old shim, 0 on the fixed one; the whole lib suite: 0 crashes in 150 runs.
- **`datum configure` goes through the module loader.** A part that calls into an imported module
  no longer fails with `E0376`; `emit alias::part()` and `--fn alias::part` are accepted (no
  `E0473`), and the wrapper then carries the one `import` it needs, so `datum configure
  entry.datum --headless -o x.gen.datum --set case_t=10.8mm` works on an entry that only emits
  an imported part.
- **A file with `fn main` is importable.** Only the entry file's `main` counts; an imported
  module's `fn main` is inert (its `process` / `emit` neither run nor raise `E0100`), so a part file
  is both a buildable deliverable and a library an assembly reuses (LANGUAGE §3.1).
- **`require` / `ensure` messages keep the source's parentheses.** One precedence-aware printer
  (`datum_core::pretty`) renders predicates and `configure` formulas: `require((a + b) * 2 <= 5mm)`
  now reports `(a + b) * 2 <= 5mm`, not `a + b * 2 <= 5mm`.
- **Diagnostics from imported files name that file and its own line.** A module compile renders
  each caret through a source map (one entry per loaded file), so an error / warning (`W0491`) /
  failed `require` inside an imported helper shows `helpers/lib.datum:3:12`, not a line past the
  end of the entry file — under `check`, `build`, `draw`, `verify`, `assembly`, `configure`. So do
  the loader's own `import` errors (`E0381`/`E0382`/`E0387`/`E0389`) raised in an imported file.
- **Drawing title-block `overall` is the TIGHT bounding box** (new backend op
  `measure_bbox_tight`, OCCT `BRepBndLib::AddOptimal`, no tolerance inflation): a 59.5 mm
  tall part now reads 59.53 mm instead of 66.5 mm. The `--section` extent check uses it too.
  Internal safety bounds (sweep/insertion/retraction lengths, grasp boxes) keep the fast
  conservative box.
- **`datum draw --section` on a face no longer fails:** a plane lying exactly on a planar face
  (a pocket floor, a step) is cut 0.01 mm past it (`+axis` first, then `−axis`), labelled
  `SECTION Z=10 (CUT AT Z=10.01: PLANE ON A FACE)` with a `note:`; `E0484` only when neither
  nudge sections the part (the message lists each plane tried).
- **`fillet_in` / `chamfer_in` errors name the edges:** every E0483 / E0430 / E0433 lists the
  edges by midpoint + length (geometric order): an empty selection names the sharp edges crossing
  the region's boundary, a tangent-chain escape says where the chain leaves the region, a kernel
  failure names the failing tangent chain(s) and corners (fillet: the kernel's fault report;
  chamfer / several chains: each chain tried alone, diagnostic only).
- **Robot-plan grasp uses the tight box** (the grip point sits on the part, not on a loose
  box above a curved top); configure-GUI dimension projection uses the projector's page-Y.
- **`--color` / robot-plan shaded renders work under Xvfb:** the offscreen view was bound to a
  native-handle-less `Aspect_NeutralWindow`, which OCCT's GLX path rejects (`BadWindow`) even on
  a virtual display; it now uses a hidden `Xw_Window`, so `xvfb-run` makes the 15 display tests
  (and `datum draw --color` on a headless box) pass.
- **Clippy gate:** two `collapsible_match` errors from the newer clippy in `history.rs`.
- **Single-file imports** (`import "common.datum";`, the way single-file deliverables share
  helpers): a missing/unreadable import is now ONE `E0381` at the `import` with the I/O reason
  (it was a mislocated `E0380` at line 1 plus a reasonless `E0381`), and importing a non-`.datum`
  file is refused with `E0381` before its bytes are read or parsed.
- A bare relative entry (`cd part && datum check main.datum`) had an empty parent directory: a
  missing import there was misreported as the sandbox escape `E0389`, and the file was never
  promoted to its module directory (siblings were unknown). Both now behave like the absolute path.

## [0.9.0.0] - 2026-07-07

This release brings the whole **robot-assembly** line of work onto `main`: the declared
assembly path (`bayonet(a, b, angle)` connector, `fuse()` weld, `cut`/`measure_bbox` builtins,
and `datum robot-plan` with grasp + build-step + grab images), and — new this release — **inferring
the assembly motion from mounted geometry** (`import_assembly` + `robot-plan --infer`).

### Added

**Multi-body import (`import_assembly`) + INFERRED assembly motion (`datum robot-plan
--infer`).** You can now hand `datum` a STEP that already contains **several mounted solids** and
have it **recover the assembly instructions from the geometry alone** — no declared connector, no
authored twist. This reproduces the exact `plan.json` + per-part sheets the *declared*
`bayonet(a, b, angle)` + `robot-plan` path emits, but reverses the disassembly out of the mounted
B-reps instead of reading it off a connector.

- **`import_assembly <name> "path.step";`** — a new top-level item, the **multi-body sibling of
  `import_geometry`**. Where `import_geometry` binds one immutable `Solid`, `import_assembly` binds
  an immutable, module-scoped **`Part`** whose members are **separated (never fused)**. Same `Str`
  token, same E0389 project-root sandbox; **no `as` alias**, and it **never casts back to a
  `Solid`**. The evaluator does no I/O, so the member COUNT is unknown at `check` time; the STEP's
  `TopAbs_SOLID`s are exploded into a **non-fused compound** only at build/`robot-plan` time (a
  `union` would weld the parts and destroy the inter-part clearance gap the inference needs).
  Members are ordered by a **canonical geometric sort** — centroid, then volume — so the same file
  yields the same order across OCCT versions and re-exports; indistinguishable **symmetric twins**
  are refused (`E0466`), not guessed. An STL (or a solid-free STEP) has nothing to separate
  (`E0448`). Commit `895c51b`.
- **`datum robot-plan FILE -o DIR --infer`** — a new opt-in flag. The deliverable must be a single
  `import_assembly`; its two members are analysed as **(member-0 = ground, member-1 = moving)**, and
  the moving part carries the recovered motion: `[Insert]` for a coaxial **slip** fit, or
  `[Insert, Twist(θ)]` for a **bayonet** whose unlock twist is found by a **bounded, deterministic**
  angular search. The recovery is reduced to the canonical `+Z` frame and fed through the *existing*
  pose/standoff/grip + rendering code, so the manifest and sheets come for free. The declared-path
  `robot-plan` output is unchanged. Commits `f9d5635` (M1 axis + contact), `dcfce57` (M2
  straight-separation slip/trap), `91ca19e` (M3 twist search), `7c681a3` (M4 emit).
- **The inference is deliberately HONEST — never confidently wrong.** Clearance is proved by
  **conservative sampling** (the step is bounded by the *measured* feature size, not a flat 2 mm),
  the **intermediate** twist rotations are sampled (a lug that clears at θ but jams mid-twist is
  rejected), and the mounted start pose is validated for interpenetration first. Anything that
  cannot be *confidently* established — the mating axis (`E0481`), an impossible interpenetrating
  start (`E0472`), an undecidable straight separation (`E0482`), or the unlock twist
  (`E0604` none / `E0605` ambiguous / `E0606` undecidable) — is a **localized Indeterminate**
  (exit 3, no `plan.json` written), never a fabricated plan. Without the `occt` feature the whole
  inference is Indeterminate (the explode + measurement are build-time).

### Fixed

- **Imported-part retraction standoff now measured, not assumed 0.** `retraction_offset` read an
  imported solid's height as `None → 0.0` — under-counting the retraction in the UNSAFE direction.
  It now threads the `bounding_extent` measurement into the imported-part height (a genuinely
  unknowable height routes to Indeterminate, not 0.0). Commit `dd50484`.

### Changed

- **`union` is a separable COMPOUND; `fuse()` is the weld.** `union(a, b, …)` groups its members
  as *separable* bodies (the assembly / multi-body-STEP path needs the inter-part gap), and the new
  **`fuse(a, b, …)`** boolean-welds them into one cuttable solid. `cut` on a `union` compound is a
  loud **`E0468`** ("fuse it first"), never a silent no-op. (Supersedes the interim `union`-fuses
  behaviour while integrating `main`; `main`'s examples were already migrated off `union`.)
- **E-code integration renumber.** Merging `main`'s `cut`/`cone`/`configure` work, whose
  `E0467`/`E0469`/`E0473` collided with this line's codes, moved the assembly-inference codes to
  free numbers: mating-axis Indeterminate `E0467 → E0481`, degenerate `fuse` `E0469 → E0480`,
  straight-separation Indeterminate `E0473 → E0482`. `main`'s `E0467` (empty cut), `E0469` (cone),
  and `E0473` (`configure`) keep their numbers.

## [0.8.0.0] - 2026-07-06

### Added

- **`datum configure` — parametric configuration + a native GUI.** `datum configure
  part.datum --fn <name>` discovers a part function's tunable arguments (Length / Angle /
  Count) and generates a **Go-style private-sibling wrapper** `fn <part>_configured() ->
  Solid` that pins the chosen values — dropped beside the part in its own module
  directory it resolves without `pub`/`import` (**E0476** if it can't). `--headless`
  writes the wrapper directly; without it an interactive **egui** window (new `datum-gui`
  crate) opens the part in 3D + driven 2D plans. `--set name=value` pins any argument
  from the CLI; `--render <dir>` writes PNGs of the views and exits.
  - **Arg→dimension provenance.** The evaluator records which tunable argument drives
    each geometric dimension, so a 2D dimension that is exactly one argument is
    **editable in place** — drag its witness line (or type a new value) and the part
    re-runs with the new arg. Ordinary compiles are byte-for-byte unchanged (the
    provenance sidecar is only recorded in configure mode).
  - **Derived parameters + pin model.** Parameter defaults may reference earlier
    parameters; a *derived* row stays live (follows its formula) while *free* rows are
    pinned, so pinning a driver (e.g. the channel width) keeps its dependents following.
    The wrapper is pinned-only and round-trips: reopening an existing `-o` re-seeds the
    GUI from it.
  - **Driven 2D drawing.** Laddered, decluttered dimensions attached to their lines,
    technical-drawing arrowheads, a full-width plan with a view selector, live in-place
    scrub editing, and a drag-tier z-buffered software raster for smooth interaction.
  - New usage codes: **E0473** (no `--fn` and no emit target), **E0475** (non-tunable
    parameter), **E0476** (wrapper does not compile against the part), **E0477** (bad
    `--set`), **E0478** (a required parameter has no value), **E0479** (refusing to
    overwrite a hand-written `-o`).

- **`cut(base, tool)` — boolean difference (subtraction).** Real subtractive geometry:
  slots, pockets, undercuts. A `cut` that removes **no** material is the hard error
  **E0468** (no silent no-ops); a cut that removes **everything** is **E0467**. To weld
  overlapping solids into a single cuttable body, use `fuse` (`union` stays a separable
  compound — see the Unreleased `fuse` builtin).

- **`cone(base_d, top_d, height, axis)` — analytic cone/frustum primitive**
  (`BRepPrimAPI_MakeCone`). One end may taper to a point; equal or both-zero diameters,
  or a non-positive height, are rejected with **E0469** (reach for `cylinder`).

- **New examples.** `cabinet_hinge_mount` — a DFM-real 4mm-wall cabinet-hinge slide-in
  mount (slide-aligned screw slots, full-length channel lips, countersunk wood-screw
  holes, chamfered edges), built with `box` + `cut`. `cut_slot` — a minimal `cut` demo.

### Fixed

- **The OCCT `fuse` (union) boundary is hardened like `cut`.** It now checks
  `Build()`/`IsDone()`/`IsNull()` and surfaces a failed or null union as a clean error
  instead of pushing a half-built shape into the arena that faults far from the source.
- **`datum configure --headless -o <file>` refuses to overwrite a non-generated file**
  (**E0479**) — it can no longer clobber the input source (`--headless -o part.datum`)
  with the wrapper text.
- **`--set` rejects non-finite values** (`inf`, `nan`) with **E0477** instead of writing
  a bogus `NaNmm` literal into the wrapper.
- **The GUI dimensioning walk is bounded** — a global frame budget plus an O(log n)
  visited set, so pathologically nested patterns can no longer hang the configure window.
- **`datum configure --render` errors keep their `[Exxxx]` code**, matching every other
  configure path.

## [0.7.3.0] - 2026-06-14

### Changed

**`datum draw --color` is now a real OpenCascade SHADED render** — not the hand-rolled
painter's-fill it shipped as in `0.7.2.0`. The old `--color` colored every face a different
palette color (noise, not information) and could not cut holes: only the outer wires were
projected and filled solid, so a through-bore survived merely as a black edge, never an actual
hole. The new path hands the part to OCCT's actual renderer. Each view is rendered offscreen by
the V3d / OpenGl engine (`V3d_View::ToPixMap`, orthographic, white background) → real shading,
correct **hidden-surface removal**, **holes that are real holes**, crisp edges. Each SOLID gets
its own color from a per-part palette (so the two gears in a pair read as distinct parts, but
surfaces *within* a part read by **shading**, not per-face noise). All three formats embed the
RGB raster: PNG blits it (8-bit RGB, `color_type 2`), SVG carries it as
`<image href="data:image/png;base64,…">`, PDF as an image XObject. Commit `64febc4`.

- **Painter's-fill path removed.** The whole `0.7.2.0` colored-surface machinery is gone —
  `Face2D`, `FACE_PALETTE`, `canonicalize_faces`, the scanline/polygon fills, the `project_faces`
  OCCT op. `--color` now drives `render_shaded` instead.
- **Title-block overall dims fixed.** `bounding_extent` now boxes the **exact geometry**
  (`BRepBndLib::Add`, `useTriangulation=false`; STL export still falls back to the mesh). A shaded
  render meshes the shape, and the previous default boxed that coarse mesh and inflated the dims
  (a Ø20 bushing read **20.0761**); the dims are clean — **20 × 20 × 12** — and order-independent
  again.

### Notes

- **The shaded render is a GPU render: it is deterministic per-machine but is NOT part of the
  cross-platform byte-identity guarantee** (its tests assert *structure* — an embedded `<image>` /
  image XObject / RGB PNG — never bytes). The **default** (no-`--color`) line drawing is unchanged
  and keeps the full determinism guarantee: two runs are byte-identical on a fixed platform, and
  the geometry is the same across kernels.
- An edge-on view of a many-toothed gear is still a dense bar — that is a **faithful** render of a
  lot of coincident geometry, not a bug.
- On a `--no-default-features` (no-OCCT) build the `--color` render is the coded stub error
  **`E0416`** ("unrenderable without a real kernel"); the default line drawing's stub stays
  **`E0414`**.

## [0.7.2.1] - 2026-06-13

### Fixed

**`datum draw` now produces a properly laid-out engineering drawing.** The previous output
looked amateurish — views floated in the corners of their grid cells with large empty gaps,
the view labels were stranded in the middle of the sheet (you couldn't tell which view they
labelled), there was no orthographic alignment, the sheet was poorly used, and the FRONT view
came out rotated 90° (its long axis vertical) so it couldn't sit under the TOP view.

- **Proper third-angle layout** — TOP directly above FRONT, RIGHT beside FRONT, ISO upper-right,
  all on ONE shared scale maximised to FILL the sheet, the view block centred, each view
  centred and aligned in its slot (FRONT/TOP share their centre-x, FRONT/RIGHT their centre-y),
  and a sheet **border frame**.
- **Labels directly under each view** (no longer stranded at a cell corner).
- **Correct view orientation** — `project_hlr`/`project_faces` now take a per-view UP vector and
  the projector is built as `gp_Ax2(origin, dir, Vx = up × dir)`, so each view's page-X/page-up
  are defined (previously OCCT's default x-reference rotated the FRONT view). A `box3(30,20,10)`
  front view now reads X horizontal / Z vertical.
- **Muted colour palette** for `--color` (the previous palette was garish) so surfaces differ
  clearly while the sheet stays calm.

box/bushing/gear now render as clean, recognisable engineering drawings (a through-bore shows as
dashed hidden lines in the edge-on and iso views). Commit `cc2c3e6`. (An edge-on view of a
many-toothed gear is still dense — that is geometrically faithful HLR, not a layout bug.)

## [0.7.2.0] - 2026-06-13

`datum draw` learns to show what it **can't** see. Two reported drawing bugs and one feature request,
all on the same projection seam: **occluded features now render as dashed hidden lines** (a through-bore
finally appears in the views where it is hidden behind material), the PNG **text is upright** again, and
a new opt-in **`datum draw --color`** fills each surface so they are easy to tell apart. The default
output is unchanged — a clean black-on-white engineering drawing — so `--color` is the only new
opt-in behavior.

### Added

**`datum draw <file> -o out.{svg|pdf|png}` — hidden (dashed) lines (M11)**
- `project_hlr` now also returns the **HIDDEN** edges (`HCompound` + `OutLineHCompound`), tagged via a
  new `EdgeKind {Visible, Hidden}` carried on every `Segment2D` (a 5-stride FFI buffer); all three
  renderers draw hidden edges **DASHED** — SVG `stroke-dasharray`, PDF dash pattern, PNG dashed
  Bresenham, each with a **fixed** dash constant (deterministic). This fixes "inner holes don't display
  correctly": a through-bore is occluded in the edge-on views (front/right) and in parts of the iso, and
  is now shown as the engineering-convention dashed lines there, not dropped. `canonicalize_segments`
  dedups **visible-over-hidden** (a segment that is visible in any view set never also draws dashed).

**`datum draw <file> -o out.png` — upright PNG text (M11)**
- The 5×7 bitmap font packs **bit 0 = top row**, but `draw_text` read bit `(6 − r)`, flipping every
  glyph vertically (upside-down labels + title block). One-character fix: read bit `r`. (SVG/PDF text
  was never affected.)

**`datum draw <file> -o out.{svg|pdf|png} --color` — colored surface fills (M11)**
- A new opt-in flag so different surfaces are differentiable (especially in the iso view). A new OCCT op
  **`project_faces`** projects each **front-facing** face to a 2D polygon + a representative depth + a
  **stable per-face palette color**; the renderers fill them **back-to-front (painter's algorithm)**
  UNDER the wireframe, so you get colored regions with crisp black visible outlines + dashed hidden
  lines on top. Back-face culling is pinned by box face-count tests (a front view keeps **1** face, an
  iso view keeps **3**). The PNG switches to **8-bit RGB** (`color_type 2`) in color mode; SVG emits
  `<polygon>` fills, PDF `rg`/`f` fills. **Without `--color` the output is byte-for-byte unchanged** —
  a clean grayscale PNG / fill-free vector sheet.

### Notes

- **Painter's algorithm is an approximation** — it sorts whole faces by a representative depth with **no
  per-pixel depth test**, so it is clean for convex parts (e.g. the bushing) and acceptably readable but
  not pixel-exact for complex non-convex parts where faces interpenetrate in the view. It is meant to
  *differentiate surfaces*, not to be a rendered solid; the black wireframe on top remains the precise
  geometry.
- Determinism holds for both milestones: fixed dash constants, a stable per-face index → palette color,
  total-order painter's sort (`f64::total_cmp`, never a `partial_cmp().unwrap()`), no `HashMap` — two
  runs of every format (with or without `--color`) are byte-identical on a fixed platform.
- **Still Phase 2** (see `TODOS.md` / `VISION.md`): hidden lines + colored surfaces now ship, but
  fit/GD&T tolerance callouts (the differentiator), the `drawing { view … }` declaration grammar,
  per-feature dimension witness/extension lines, and section/detail views all remain.
- Commits: `1b1f822` (hidden-line dashed edges + the upright-PNG-text font fix), `1813a24` (the
  `--color` colored-surface fills — `project_faces` + painter's algorithm + RGB PNG).

## [0.7.1.0] - 2026-06-13

`datum draw` now draws in **three formats** — the output extension picks one. Phase 1 shipped SVG;
this phase adds a **vector PDF** (the literal Pillar-1 "vector PDF drawing" deliverable) and a
**raster PNG** (the Pillar-7 "the AI must *see* what it built" format — vision models consume raster,
not SVG/PDF markup). All three render the **same** projected drawing through **one shared
`SheetLayout`**, so they can never disagree. Both new writers are **hand-rolled and dependency-free**
(no new crates) and **byte-identical across runs** on a fixed platform.

### Added

**`datum draw <file.datum> -o out.{svg|pdf|png}` — PDF + PNG export (M11 Phase 2a)**
- **PDF** — a deterministic, dependency-free **vector PDF 1.4** (A4 landscape, base-14
  Helvetica/WinAnsi): the same four views + title block as the SVG, emitted as the PDF content
  stream. Structure validated with **`qpdf --check`** (no syntax/stream errors, v1.4, 1 page). The
  content stream is built as a `Vec<u8>`, not a `String` (a `String` silently re-encodes a raw
  `0xD7` byte to UTF-8 and corrupts the file); a **total** `winansi_byte` map handles arbitrary
  source text (never `char as u8`); rectangles draw as four explicit edges (no `re` corner trap); the
  xref offsets are byte-exact from the live write cursor; no `/CreationDate`, no `/ID`, no timestamps.
- **PNG** — a deterministic, dependency-free **8-bit grayscale raster** (1188×840 @ 4 px/mm): the
  views drawn as crisp 1 px integer-Bresenham lines + an embedded **5×7 ASCII bitmap font** for the
  labels and title block. The encoder is hand-rolled — hand-written **CRC-32** (per chunk) and
  **Adler-32** (over the filtered scanlines), a zlib stream of **stored (uncompressed) DEFLATE**
  blocks (no compressor → no nondeterminism). Byte-format hardening from the review is in: every
  plotted pixel is bounds-guarded (no out-of-bounds panic at the sheet edge), Adler is reduced inside
  the loop (the ~1 M-byte raster would otherwise overflow), stored blocks split by exhaustion with
  exactly one `BFINAL=1` block (+ an empty-raster guard), and the font index is panic-proof with
  Unicode transliteration (`×`→`x`, `—`→`-`, anything outside `0x20–0x7E` → `?`).
- **Format dispatch** — `run_draw`'s extension guard now accepts `svg|pdf|png` (any other extension is
  a usage error, **exit 2**, before any build); the `draw` verb dispatches on the output extension to
  `render_svg` / `render_pdf` / `render_png` and writes text or bytes accordingly. The success line
  reports the format label and byte size (`OK: wrote … (PDF, N bytes)`); the per-view `note:` warnings
  and the `E0470` all-views-empty guard are unchanged (shared via `project_drawing`).
- **One shared `SheetLayout`** — the placement math (scale fold, 2×2 cell origins, per-view Y-flip,
  title-block rows) was extracted from `render()` into a format-agnostic `SheetLayout` of `LineP` /
  `RectP` / `TextP` in millimetres (top-left origin, Y-down). SVG, PDF, and PNG each serialize that one
  layout, so the three formats are derived from the **same** projection and can never disagree
  (same-IR / DRY). The renderers are pure `datum-core` — they take the layout and return bytes; the CLI
  writes the file. Both build with **no OCCT** (`--no-default-features`).

### Notes

- Determinism holds for **all three** formats: two runs of each are byte-identical. Coordinates are
  already quantized to 1e-4 mm and canonical-ordered by the backend; the PDF omits all timestamps/IDs
  and uses byte-exact xref offsets; the PNG fixes its raster size, filter, and uses stored DEFLATE with
  correct CRC/Adler.
- **Still Phase 2, still ahead** (see `TODOS.md` / `VISION.md`): this is orthographic views + a title
  block in three formats — **not** a full toleranced drawing. Fit/GD&T tolerance callouts (the
  differentiator), hidden (dashed) lines, the `drawing { view … }` declaration grammar, per-feature
  dimension witness/extension lines, and section/detail views all remain.
- Commits: `a72a5a5` (shared `SheetLayout` refactor + the deterministic vector PDF renderer),
  `9c77a82` (the deterministic grayscale PNG raster renderer), `df980fd` (the `.pdf`/`.png` CLI format
  dispatch + tests).

## [0.7.0.0] - 2026-06-13

datum learns to **draw what it built**: from the same source `build` consumes, `datum draw`
HLR-projects the emitted part into the four standard engineering views and writes a
**deterministic SVG** — the first slice of Pillar 1 (toleranced drawings) and the cheapest path
to Pillar 7's "the AI must see what it built" (an orthographic vector projection an AI can read
back to verify intent, far cheaper than the M14 viewer). It generalizes the existing
`swept_outline` HLR machinery rather than duplicating it.

### Added

**`datum draw <file.datum> -o out.svg` — deterministic 2D engineering-drawing export (M11 Phase 1)**
- A new CLI verb that compiles a part on the **same path as `build`** (`compile_input → Design +
  emits`), selects the single emitted deliverable (reusing `select_export_target`), lowers it to
  the OCCT B-rep, HLR-projects it into **four** standard views — **front, top, right, iso** — and
  writes an SVG: the projected **visible** edges of each view laid out in a fixed 2×2 grid on a
  297×210 (A4) sheet, with view labels and a **title block** (part name, measured overall
  W×D×H mm, scale, units, `datum cad v<VERSION>`, sheet 1/1). Needs the `occt` feature (like
  `build`); a `--no-default-features` binary prints the same clean "built without OCCT" error as
  `export`. Output must end in `.svg` (a non-`.svg` `-o` is a usage error, exit 2, before any
  build).
- **`GeometryBackend::project_hlr`** — a new backend op: HLR-project a solid along a view
  direction and return its **visible** edges as 2D `Segment2D`s in the projector's XY plane
  (hidden edges are not returned in Phase 1). Lines come back as exact 2-point segments; curved
  edges are tessellated with a **fixed point count** (`DRAW_ARC_POINTS = 32`) for cross-kernel-
  stable output. It is a post-lower query (a drawing is derived metadata — no new `ShapeKind`, no
  IR-geometry node, no change to the lowering walk). The trait method is defaulted-`Err` so the
  focused test mocks need not implement it; the `StubBackend` mirror returns a coded `Err`.
- **Determinism** — same source ⇒ byte-identical SVG on a fixed platform. The C++ shim emits raw
  segments in any order; **all** canonicalization lives in the Rust `OcctBackend` wrapper and is
  unit-testable: every coordinate is **quantized** to 1e-4 mm (`−0.0 → 0.0`), each segment is
  oriented `a ≤ b`, the list is **canonical-sorted** (`f64::total_cmp`) and deduped. Floats are
  serialized via `ir::format_value`; iteration is `Vec`/`BTreeMap` only, never `HashMap`. The
  measured overall dims in the title block run through the same quantize (so it reads
  `60 × 40 × 5 mm`, not kernel noise like `60.0000002 …`).

### Notes

- **No silent failures.** A degenerate or empty solid that projects **zero** edges in **every**
  view is the hard error **`E0470`** ("drawing projection produced no visible edges …") — a blank
  SVG is never written. Projection is **per-view resilient**: if one view fails to project (≥1
  other view non-empty), the drawing is still written and each dropped view is surfaced as a
  `note:` line, never silently. The new `StubBackend` (no-OCCT) `project_hlr` returns the coded
  **`E0414`** ("unmeasurable without a real kernel"); like `E0410`–`E0413` it is an indeterminate
  build property, not a source bug.
- **Phase 1 is a vertical slice, not the full Pillar 1.** Deferred to Phase 2 (see `TODOS.md`): the
  `drawing { view … }` declaration grammar, fit/GD&T tolerance callouts via `fit::classify_pair`,
  hidden-line (dashed) edges, per-feature dimension witness/extension lines, a PDF wrapper, and
  section/detail views. Projection runs in the backend (lower/build phase), never in the
  fuel-limited evaluator (`datum check` does no projection and no I/O).
- Commits: `d8b66bd` (datum-core drawings layer — `Segment2D`, the `project_hlr` trait seam,
  the deterministic SVG writer), `e18621b` (OCCT `project_hlr` HLR backend op), `6190b23`
  (quantize the measured title-block dims), `45c3e2d` (the `datum draw` CLI verb).

## [0.6.0.1] - 2026-06-13

A correctness follow-up to the 0.6.0.0 rigid transforms: the construction-history READERS that
descend a solid's `inputs[0]` are now **transform-aware**, so `move`/`rotate` no longer silently
produces wrong geometry where the IR can know the answer exactly — and where it cannot, the result
is a localized error, never a guess. The readers are deduped into one `datum_core::history` module
so the geometry lowerer and the assembly / insertion / accessibility solvers all agree.

### Fixed

- **`bore_hole` now sizes AND places its through-cutter from the blank's symbolic `+Z` interval.**
  `bore_hole` drills a fixed `+Z` hole at the origin; it now reads the blank's exact on-axis
  `(z_min, z_max)` and builds a cutter that spans it. A **pure-`+Z` move** of the blank is followed
  (the cutter shifts with it — fixing a hole-less solid), and a rotation **about `+Z`** is tolerated
  (it commutes with the bore). A blank with no IR-knowable through-extent — an imported B-rep, a
  `union` (the fused operands' extents are unknown to the IR), an **XY move** off the bore axis, or a
  rotation **off `+Z`** — is now the localized **`E0465`** instead of a silently shallow /
  mispositioned pocket. (`box` blanks are borable: a box's `dz` is read as its axial extent.)
- **`examples/import_boolean.datum` now drills the plate BEFORE fusing the foreign cube.** The old
  `bore_hole(union(plate, cube), …)` bored a blind pocket (the union ignored the fused cube's true
  Z-extent); the pattern is now `union(bore_hole(plate, …), cube)` — drill the heightable solid you
  built, then fuse the bought part onto it.
- **`.mate_*` on a `move`d / `rotate`d import resolves** instead of a misleading `E0450` ("not an
  imported solid"): imported-solid identity is invariant under rigid motion, so the reader peels the
  transform to the leaf. The mate Ø is measured on the (correctly transformed) handle.
- **A `move`d / `rotate`d STL insert still trips the `E0463` STL guard** in `insertion_channel`
  instead of silently bypassing it: the on-disk asset format is read through the transform, so an
  STL mesh can never be offset/swept.

### Internal

- New `datum_core::history` module holds the shared, backend-independent IR readers: `shape_height`
  (conservative intrinsic axial height — exact for an on-axis primitive, `None` otherwise),
  `shape_z_interval` (the exact on-bore-axis `+Z` interval used by `bore_hole`), `strip_rigid_transforms`,
  and `assembly_root`. Removes the triplicated `shape_height` (assembly / insertion / accessibility)
  and the duplicated `assembly_root` (geom / assembly). The assembly / insertion / accessibility
  solvers' deeper use of the exact `z_max` is a tracked follow-up (see `TODOS.md`) — this release
  does **not** close every silent fallback (the `base_box_extents` / pocket fallback is still
  deferred to a future `E0466`).

## [0.6.0.0] - 2026-06-09

datum learns to **re-frame geometry**: foreign B-reps and authored solids can be rigidly moved
and rotated into a canonical pose before you build with them — so an `import_geometry` part that
arrives in the vendor's coordinate frame can be stood up, dropped onto a plate, and fused, all in
source.

### Added

**Rigid-body transforms — re-frame a solid before using it**
- `move(solid, dx, dy, dz)` and `rotate(solid, ax, ay, az, angle)` apply a **rigid motion**
  (translation / rotation about the origin) to a `Solid`, returning a `Solid` — the same
  `Solid -> Solid` shape as `fillet`/`chamfer`, so they compose with booleans and chain freely.
  The intended use is **normalizing foreign geometry**: an `import_geometry` B-rep arrives in the
  vendor's coordinate frame, so you `rotate`/`move` it into a canonical pose, then `union`/`cut`/`emit`
  it. Both are volume- and shape-preserving (verified end to end against the real OCCT kernel); they
  transform a **`Solid`'s geometry**, never a `Part`'s assembly placement (member positions still
  derive from the connector graph — the absolute-coordinate ban on *part placement* holds). `rotate`'s
  axis direction is a unitless ratio (bare numbers: `1,0,0` = `+X`); it must be **non-zero** (a
  `(0,0,0)` axis is rejected at lowering with the new **`E0464`**). A `(0,0,0)` move and an
  `angle == 0` rotation are valid identities; a non-finite parameter is `E0408`.
- New example `examples/import_move_rotate.datum` — rotate + move the imported cube, then union it
  onto a base plate.

### Notes

- A transform makes a solid an opaque, already-posed B-rep: frame-dependent ops (`bore_hole`,
  `pocket_to_fit`/`.mate_*`, `insertion_channel`, using a solid as an `assembly` member) expect their
  input in its native, axis-aligned frame and should be applied *before* `move`/`rotate`. Face/edge
  tags likewise resolve only on a primitive `box`, not through a transform (a clean `E0434`, never a
  wrong-face pick). Making the full construction-history system transform-aware is a tracked follow-up
  (see `TODOS.md`).

## [0.5.0.0] - 2026-06-09

datum learns to **design around the SHAPE of a bought part**, not just its diameter: carve a
swept clearance channel so a complex, non-round foreign insert slides past a body's
path-blocking material — with the fit, as always, **compiler-verified rather than hoped**.

### Added

**General-axis insertion foundation (M1)**
- A general-axis **rotate** geometry primitive and the `align_z_to(normal)` shortest-arc
  helper — an insert authored on `+Z` is seated onto an arbitrary entry-face normal, off the
  `+Z`-only assumption.
- A reusable **straight-line path-clearance** primitive (`insertion::straight_path_is_clear`):
  the bounded-step sweep that powers the insertion-order check, lifted into a standalone,
  assembly-graph-free check a carved channel can be verified against.

**Insertion channels — slide a non-round insert past path-blocking material (M2)**
- `insertion_channel(base, insert, entry_face, depth, clearance)` carves a **swept clearance
  channel** into a `box` base along an entry face's outward normal, so a foreign STEP insert
  slides to its seated depth clearing any material in its straight-line path. The cutter is the
  seated insert grown by `clearance` and swept along the derived axis (no raw `Axis` argument —
  the direction follows the named face). Siblings `insertion_channel_fit(…, fit)` (round-only,
  the clearance from an ISO clearance shaft class) and `insertion_channel_through(…)` (an
  intentional far-wall breach).
- **The fit is verified by `datum assembly`** (`channel::check_channels`): it rebuilds the
  carved channel with the same derivation the lowering uses, sweeps the seated insert down the
  entry normal against the carved body, and confirms a clean path + a ~0 seat overlap — a
  channel that does not clear its insert **hard-fails**, an unmeasured one (no kernel) is a soft
  fail, never a silent pass. This is "verified, not hoped" for SHAPE, the way `pocket_to_fit`
  obligations are for diameter.
- The swept cutter is the insert's **exact swept silhouette** (`swept_outline` backend op):
  an EXACT hidden-line projection of the insert along the entry normal, grown by the
  clearance with a 2D arc-offset, then prismed — so a **cylinder** insert carves a true ROUND
  channel and a **re-entrant / tapered spool** its exact widest-section square. ONE projection
  + ONE prism (no boolean loop), so a complex imported B-rep carves in tens of milliseconds.
- Localized guards `E0459`–`E0463`: kernel offset/sweep/cut or non-positive clearance, an entry
  tag naming no base face, a non-box base, a far-wall breach without `_through`, and an STL
  insert / an interference-fit class with no positive clearance.
- `examples/insertion_channel.datum` + the committed re-entrant-spool fixture
  `examples/vendor/widget.step` (a wide→narrow→wide loft); an end-to-end **killer test**
  proving a naive pocket TRAPS the spool while the swept channel CLEARS it.

## [0.4.0.0] - 2026-06-08

datum stops being "tubes, discs, and gears" and becomes a language you can model
**real parts** in. This release lands the deep-modeling pillar (M10 → M11), the first
**buildability** checks and a purchasable bill of materials, and the ability to **design
around bought parts** by importing foreign geometry and deriving a verified insertion
fit against it. Every new builder lowers to the same `GeometryBackend` trait and the same
IR the assembly / discharge / optimize layers already consume; every degenerate input is
a localized E-code; and the new face/edge and foreign-geometry features resolve through a
canonical, OCCT-version-stable geometric rule (never kernel iteration order), so the same
source always names the same sub-shapes. The long-range product vision is now written down
in [`VISION.md`](VISION.md), with two implementation design docs under `docs/design/`.

### Added

**Deep-modeling primitives (M10)**
- `box(x, y, z)` — an axis-aligned block (plates, brackets), wired to the OCCT box primitive.
- `revolve(width, height, angle, axis)` — a rectangular section spun into a shaft / disc /
  cone (no sketch grammar required).
- `fillet(solid, radius)` and `chamfer(solid, distance)` — round / bevel **all** edges of a solid.
- `linear_pattern` / `circular_pattern` — a compound of evenly spaced / bolt-circle copies,
  with the copy count bounded by a deterministic cap (`E0431`) so lowering can never run away.
- Localized positivity guards `E0422`–`E0433` for every degenerate input.

**Deep-modeling vocabulary (M11, Pillar 2)**
- Opaque 2D `Profile` and `Path` values, built only from dimensioned-scalar builtins
  (`rect_profile`, `circle_profile`, `regular_profile`, `rounded_rect_profile`,
  `arc_path`, `helix_path`) — no sketcher, no coordinates, the tiny grammar intact.
- `extrude(profile, height, axis)`, `sweep(profile, path)` (threads / springs / pipes via a
  helical or arc path), and `loft([profile], height, axis)` (blended transitions, with the
  section list bounded by a cap + `E0442`).
- A deterministic sub-shape **reference scheme**: `solid.face_top` / `solid.edge_vertical`
  (`FaceSet` / `EdgeSet`) and `edge_between(faceA, faceB)`, every tag resolved by a canonical
  ε-tie-broken geometric rule in `datum-core` (OCCT-version-stable, never kernel order).
- `shell(solid, faces, thickness)` (hollow with chosen open faces) and **selective**
  `fillet_edges` / `chamfer_edges`. Guard band `E0434`–`E0444`.

**Buildability — DFM v1 (M10.5)**
- The compiler now **measures a manufacturability obligation off the IR and rejects a part
  its declared process cannot make** — the minimum wall of a bored cylinder versus the
  process `min_wall`, a hard `check`-phase error (`E0500`), false-positive-free by construction.

**Bill of materials**
- `datum bom <PATH>` emits a deterministic, counted bill of the design's purchasable standard
  parts — identical parts grouped into sorted line items (`Qty | Norm | Designation | Kind`)
  with a total. Byte-identical across runs; empty designs print an empty BOM and still exit `0`.

**Foreign geometry & insertion fit (Pillar 5)**
- `import_geometry <name> "path";` brings a foreign **STEP/STL** file in as an **immutable,
  first-class `Solid`** — measurable, exportable, boolean-able, and connector-placeable —
  reusing the existing project-root import sandbox (`E0389`). The file is read **only at
  build time, never in the fuel-limited evaluator**, and pinned by a deterministic content
  hash, so the same source plus the same bytes yields the same geometry.
- `pocket_to_fit(solid, mate, fit_class)` sizes a pocket from the foreign part's **measured**
  mate feature (`.mate_outer` / `.mate_bore` / `.mate_face`) plus an ISO fit band, and
  `insertion_bevel(...)` adds a lead-in chamfer with configurable clearance + lead-in distance.
  The derived fit is **auto-verified** against the imported B-rep by the obligation/discharge
  engine, so a too-tight pocket hard-fails (exit `1`), never a silent near-miss. Guard band
  `E0445`–`E0457`.

**Docs**
- [`VISION.md`](VISION.md) — the north-star: seven pillars → buildability → AI-authored parts.
- `docs/design/pillar2-modeling-vocabulary.md` and `docs/design/pillar5-import-and-insertion-bevel.md`
  — the reviewed designs behind the vocabulary and import work.

### Changed
- README milestone table extended through **M0 → M12**; `LANGUAGE.md`, `docs/AUTHORING.md`,
  `docs/ERRORS.md`, and `AGENTS.md` updated for every new builder, type, and E-code.

### Fixed
- Hardened the foreign-geometry import path against a symlinked-subdirectory sandbox escape on
  the missing-asset path (`canonicalize_existing_prefix` resolves the deepest existing ancestor
  before the project-root boundary check).
- Closed an unbounded pattern-lowering loop (lowering is not fuel-limited): pattern copy counts
  are clamped by `MAX_PATTERN_COPIES` with a localized `E0431`.

## [0.3.0.0] - 2026-06-06

This release pairs a **hardening pass (D)** — closing three silent CI-green-light leaks
and sandboxing module imports — with a **language-depth pass (M9)** that adds control
flow, collections, tuples, and the `..` spread, all as a front-end change
with **no IR change** (a loop emits byte-for-byte the same flat IR as the hand-unrolled
calls). The std-lib is now writable in datum itself.

### Added

**Language depth (M9) — control flow, collections, tuples, spread**
- **Control flow.** `if cond { … } else { … }` and bounded `for x in <range|list> { … }`.
  Both are **statements, not expressions** (no `let x = if …`). A range is `a..b`
  (`i64`, ascending, half-open); a `for` body may `return`, propagating the function
  return. Loops are governed by the existing fuel limit, so a runaway is a compile error
  (`E0300`), not an infinite loop.
- **Collections.** `[T]` list types, list literals `[a, b, c]`, indexing `xs[i]`,
  `len(xs)`, and iteration via `for`. Lists are eval-time values only — they never reach
  the IR; a `[Solid]` is just a vector of shapes whose ids are already in the design.
- **Multi-value returns.** A function may return a tuple `(T, U)`; bind it with
  `let (a, b) = f();`. A return type is a single named type **or** a tuple.
- **Spread.** `..xs` flattens a list into a variadic builtin (`assembly(..gears)`,
  `union(..solids)`, …).
- **Std-lib-in-datum proof.** Two new examples prove the std-lib is now authorable in
  datum: `examples/bolt_circle.datum` (a `for i in 0..holes` loop fastening N ISO 4762
  cap screws round a flange) and `examples/gear_chain.datum` (a `[Solid]` list + `len` +
  `for i in 1..n` indexed meshing + `assembly(..gears)` spread — the loop analogue of the
  hand-unrolled `gear_train.datum`, lowering to the same two connectors and the same
  derived centre distances).

### Changed
- New language docs: `docs/AUTHORING.md` (authoring datum source in a generate →
  compile-check → repair loop, with the grammar's hard limits) and `docs/ERRORS.md`
  (every diagnostic code with its trigger and fix), linked from the README. The README
  pipeline table gains milestones **D** (hardening) and **M9** (language depth); test
  counts updated to 528.

### Security

- **Module import sandbox (path traversal, P1).** `import` is now project-relative and
  sandboxed: the resolved canonical path must stay inside the project root (the entry
  module's parent directory). An **absolute** import, a `../..` path that climbs out of
  the tree, or a symlink pointing outside is rejected with the new localized **`E0389`** —
  no file outside the project can be read as a datum module. A normal sibling/subdir
  import is unaffected. (`crates/datum-core/src/module.rs`.)

### Fixed

- **Indeterminate obligations no longer exit `0` (CI silent-pass, BUG D1).** `datum verify`
  and `datum build` now exit with a DISTINCT code **`3`** when an obligation could not be
  MEASURED (the geometry build failed, or this `datum` was built without OCCT), instead of
  reporting success. Exit codes are now: `0` accepted + measured + passed, `1` rejected /
  measured hard-FAIL, `2` usage / I/O, `3` indeterminate (unmeasured). CI can now tell an
  unmeasured design (`3`) apart from a violated one (`1`) and green-light neither.
- **`emit` now controls what `-o` exports (BUG D2).** Each `emit` records the `ShapeId` of
  the geometry it declared; `build -o` exports EXACTLY the emitted shape, not the design's
  "last unconsumed shape". A trailing shape built after the `emit` can no longer silently
  hijack the exported artifact. With **multiple** emits and a single `-o`, the build is a
  usage error (exit `2`) telling the user to disambiguate — it never silently picks one.
- **`datum assembly` no longer exits `0` on an indeterminate result (same silent-pass
  class as BUG D1).** A collision / accessibility / insertion-order result that could not be
  confidently MEASURED (e.g. without OCCT) now exits **`3`** instead of printing the
  affirmative "no collisions … collision-free insertion order" line and exiting `0`. The
  same indeterminate-is-not-a-pass discipline that `verify`/`build` use for obligations now
  governs the assembly checks, so CI never green-lights an un-measured assembly.

## [0.2.0.0] - 2026-06-05

### Added

**Real involute gears (M8)**
- `spur_gear(module, teeth, pa, width)` and `helical_gear(module, teeth, pa, width, helix)`
  build REAL involute gear teeth (ISO 53 full-depth profile), not plain disks. A new
  kernel-agnostic `gear` module generates the tooth profile; the OCCT backend extrudes it
  (a straight prism for spur, a lofted progressively-rotated sweep for helical teeth).
- New `examples/helical_gear.datum`; `gear_pair`/`gearbox` now build real toothed gears
  whose conjugate flanks mesh without interfering (`interference(g1, g2) <= 0` passes).
- Gear meshing is correctly **phased** (the driven gear is rotated so a tooth seats into
  the mate's gap) — meshing works for ANY tooth count, not just fortuitous parities. This
  added backend Z-rotation (`GeometryBackend::rotate_z` + OCCT shim). Guards: gear module/
  width positivity (E0404), helix angle capped at 45° (E0421), bounded helical loft.

**Gear trains (idler chains)**
- A gear CHAIN — each gear meshing at most two neighbours, in a line — now places and
  meshes (the E0420 rejection now fires only on a HUB: one gear meshing 3+ others, which
  needs a per-branch bearing angle). New `examples/gear_train.datum` (input → idler →
  output, all meshes interference-free). With odd-tooth driven gears the train is straight;
  an even driven gear meshes but acquires a half-tooth phase rotation that tilts the layout
  (documented limitation; designer-chosen bearing angles are future work).

**Real teeth in every gear example**
- `connect(a, b, distance)` takes an optional 3rd argument: an explicit gear-mesh centre
  distance overriding the nominal `m·(z1+z2)/2`. This lets a fixed-geometry real gear pair
  sit apart (clearance) or close (interference). `spaced_gears`, `interference_demo`, and
  `colliding_gears` now use REAL involute gears placed at a chosen distance (was cylinder
  blanks). `optimize_clearance` keeps cylinder blanks deliberately — the optimizer rebuilds
  geometry per probe and a toothed b-rep each time is slow; it demonstrates the search, not
  the tooth form.

**Cross-function sub-assemblies**
- A composite `Part` exposes its members' still-open (unconnected) interfaces by name, so a
  sub-assembly built by one function can be mated into a larger assembly by another:
  `bolt(sub.deck, lid.inner, screw)`. Errors on an unexposed (E0316) or ambiguous (E0317)
  name. New `examples/sub_assembly.datum` (a bracket sub-assembly with a lid bolted on).

**Nested / recursive assemblies (M-D)**
- `assembly(...)` members may themselves be composite `Part`s (a nested assembly). The
  positioning solver recursively flattens nested `union` trees to leaf members, so the
  inner connectors place correctly and a nested assembly stacks identically to its flat
  equivalent. `Design::parts` records the true recursive hierarchy. (Lifts the former
  E0315 nested-assembly rejection.)

**Composite parts (M7)**
- `assembly(a, b, ...) -> Part`: composes sub-parts joined by connectors into a real
  composite `Part` with positions **derived from the connector graph** — distinct from
  `union` (single-solid fusion). Makes the `Part`/assembly IR a first-class, exercised value.
- Per-part `process` is now demonstrated end to end (`part.process = cnc_mill;`), reported
  per deliverable, and recorded on the part's IR; new `examples/per_part_process.datum`.
- Every assembly example now returns `assembly(...)` instead of `union(...)`; the CLI
  annotates a composite deliverable with its make-up (parts + connectors).

### Changed
- A multi-file module can be entered via its **entry file** (`datum <cmd> foo/main.datum`),
  not only its directory — sibling files resolve (was `E0100 unknown function`).

### Fixed
- **Adversarial-review fixes (cross-function / cd-override / gear chains).** A multi-lens
  review of the three features above surfaced (and these fix) five real defects:
  - *Dimension-blind center distance.* `connect(a, b, <3rd>)` accepted ANY scalar and used
    its base magnitude as millimetres, so `connect(a, b, 30deg)` silently placed the gears at
    0.5236 mm (the radian value). The 3rd argument is now required to be a **Length** (rejected
    at type-check; eval re-checks as defense-in-depth), and a non-positive center distance is
    rejected (**E0331**) — a negative value used to pass clearance against `|distance|`.
  - *Duplicate `provide` of one face.* Providing the same physical face twice created two
    interface entries with an identical `FaceRef`; since exposure/consumption are tracked by
    interface index, that produced a spurious-and-false `E0317` ambiguity AND (worse) left an
    internally-consumed interface silently EXPOSED. A face now carries at most one interface —
    a duplicate `provide` is rejected at the source (**E0332**), keeping the index⇔face map 1:1.
    The `E0317` message now counts open interfaces, not "members".
  - *Silently-tilted gear chain.* An even-tooth driven gear takes a half-tooth mesh phase that,
    mid-chain, tilts the closed-form layout off-axis. `build`/`verify` exported that bent train
    with no indication (only `datum assembly` hinted at it). They now emit a **W0420** warning
    naming the off-axis offset; the meshes remain interference-free (this is a pose, not a mesh,
    limitation — the real fix is to decouple the tooth phase from the layout transform).
  - *Example honesty.* `sub_assembly.datum`'s header claimed `datum assembly` exits 0; it exits
    1 because the lid, stacked coaxially over the bracket, obstructs the tool reaching the
    bracket's inner bolts (a correct accessibility finding). The header now documents this.
- **Diagnostic carets now land on the right source.** Spans are byte offsets but ariadne
  indexes by character, so any multibyte char (e.g. an `—` em-dash in a comment) before a
  span shifted the underline one column per extra UTF-8 byte and made it bleed past its end.
  `Diagnostic::render` now converts byte → char offsets. Carets/labels are exact.
- Documentation honesty pass: README/LANGUAGE/CHANGELOG and every example comment now match
  the implemented language and run with their stated exit codes. Removed references to
  non-existent builtins (`box`, `assemble`), a never-implemented `#[test]` feature, and an
  invalid `cap_screw(M6, 20mm)` form; corrected the CLI table, test counts, and the
  `bushing`-as-norm-part miscategorization.

## [0.1.0.0] - 2026-06-02

### Added

**Compiler front-end (M0)**
- Lexer, parser, AST, and type checker for the Datum CAD DSL
- Static composition rejection: impossible assemblies fail at compile time, before any geometry is built
- `datum build` CLI with structured diagnostics (errors, warnings, spans)

**OpenCASCADE geometry backend + export (M1)**
- Full OCCT integration via Rust/C++ FFI (`datum-occt` crate)
- STL and STEP export from compiled designs
- Geometry builders callable from the language: cylinder, bore hole (through-cut), union/compound
- Backend envelope primitives (box, annular ring, stacked cylinders) used to lower standard-part envelopes

**Obligation discharge against real geometry (M2)**
- Clearance, interference, and fit obligations verified against built OCCT geometry
- Near-boundary indeterminate detection — borderline results surface as warnings, not silent passes
- Discharge is deterministic within a tolerance band

**Standard-library seed — ISO/DIN norm-referenced purchased parts (M3)**
- Cap screws (ISO 4762), hex nuts (ISO 4032), ball bearings (ISO 15)
- Parts are parameterized by norm designation (e.g. `cap_screw(M8, 20)` — metric size + length as bare tokens) with norm-correct geometry
- Fit classes (H7/f7, etc.) resolved automatically from the standard

**Assembly: connector-derived positioning, no-loose-parts, collision, instructions (M4)**
- Connector-pair graph solved to absolute part poses — no manual coordinate input
- No-loose-parts check: every part must be reachable from a fixed ground
- Collision detection between all part pairs using OCCT boolean intersection
- Step-by-step assembly instruction generation with tool specifications

**Human assemblability checks (M4-checks)**
- Tool-accessibility analysis: flags parts that cannot be reached with the required tool
- Insertion-order verification: detects parts that block the insertion path of later parts

**Optimizers: constraint-driven parameter + material selection (M5)**
- Clearance optimizer: bisects the feasible region to find the tightest passing value
- Mass optimizer: minimizes material volume subject to clearance constraints
- Material selector: picks the lightest material from the library that satisfies the budget

**Language v2: main function + modules + per-part process (M6)**
- Killed the `param`/`target` header — designs are now plain functions with `fn main()`
- Go-style module system: a directory of `.datum` files is one module (sibling files share scope); `import "path"` + `::` for cross-module references; explicit `pub` visibility
- Per-part `process` field: `part.process = cnc_mill;` overrides `main`'s default process for that deliverable
- v2 language fixes: `no-main` error, per-part-process visibility, module resolution

### Changed
- N/A (initial release)

### Fixed
- N/A (initial release)
