# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [0.59.0.1] - 2027-01-02

### Fixed

- **Every copy of a part in a STEP assembly is read where it stands, also when the part has no shape definition of its own** (#713). When its body came only
  from a later relationship, `datum inspect` and `import_geometry` read one copy, without its placement, and left the others out without a word. If the
  relationship stood earlier in the file, none was found. By @facelessdevhack (#726).

## [0.59.0.0] - 2027-01-01

### Added

- **`link`: a joint of your own.** You name the directions that may move, and datum holds the rest. It pushes the
  finished parts both ways in every held direction and reports the joint as TESTED with the play it measured. For
  example `link(slot, pin, slide_x(-3mm, 0mm), turn_z());` keeps a pin in a slot. `links::pin_slot` from
  `std/links` is a ready-made one.
- **`assume`: a hold you take on trust,** with a reason that every report repeats. For example
  `assume(link(seat, lid), "a magnet holds it");`. It cannot turn a measured failure into a pass.
- **`couple`: one motion follows another,** by a ratio, a table of points or a function. For example
  `couple(turn, travel, 8mm / 360deg);` moves a rail 8 mm per turn; `links::leadscrew(turn, travel, 8mm)` is the
  same. The motion itself is reported as ASSUMED. Loads and drive torque act through couples, gears and racks.
- **`--proven`** on `check`, `verify`, `assembly`, `build`, `draw` and `export` refuses every open point (tested,
  assumed, not checked) with exit 3 before a file is written. `proven = true` under `[check]` in `datum.toml` does
  the same for a project.
- Joints return values. `let j = rail(…);` gives `j.slide_z` to `couple`, and both `JointRef` and `MotionRef` can be
  passed to your functions. Joints also take the placed solids themselves, as `pivot(shaft, bore, -30deg, 30deg)`.
- Examples: `scissor_lift.datum`, `cam_follower.datum`, `geneva.datum`.

### Changed

- Reports end with their open points. A design with only open points still exits 0. In `--json` they are `open`
  records, and the final record counts `tested`, `assumed` and `not_checked`.
- A mechanism sweep rejects a half-turn that reverses a direction held by a joint, and checks positions in between
  even when a turn ends where it started.
- A pinion driven by a rack whose travel through a linkage loop is unknown is INDETERMINATE.

## [0.58.0.0] - 2027-01-01

### Added

- You can put spring sites and the full list of a ride's links in an assembly's steps.
- Springs under one lid share a hold until the last fastening takes the load.
- A chain can go in before its cover. Later parts must clear the closed chain.
- The order found by datum assembly now includes named spring sites and link lists.
- Datum explains when a bench group would have to carry a loaded spring or a chain whose movement it cannot check.
- Spring checks include the seating order and the hold needed while a bolt goes in; with `steps:` also the support under the first seat.

## [0.57.0.0] - 2027-01-01

### Added

- **Springs, loads and drive torque act through gears and racks.** An assembly with a `gear_drive`, or a `rack_drive` beside a
  `rail` or `slide`, was refused with `E0841`. Now `drive_torque` and `drive_force` give the holding effort through gear trains,
  planetary gears, worms, bevel gears and racks, and a machine with springs comes to rest where all parts of the train are
  in balance. A 20-tooth gear holding a 60-tooth gear against 300 N·mm needs 100 N·mm. Friction is not counted, and a worm
  gets no credit for holding itself.
- Still refused with `E0841`: a linkage loop that holds a joint of the train, and a second hold on a following shaft.

### Changed

- **The shape of every gear changes.** `spur_gear` and `helical_gear` have smooth involute flanks, circular tips and the
  rounded root that the ISO 53 rack (corner radius 0.38 modules at 20°) cuts, in place of polygons. Tip and root radius
  stay. Below about 17 teeth at 20° the root is now undercut, and the contact ratio counts only the flank that is left.
  The teeth of a helical gear follow a true screw sweep: tip diameter and play are the same over the whole width, and
  the limit on how far they turn is gone (#702, #707). STEP files of gears are much smaller.
- **Ring gears have shorter tips**, so that the rounded root of a planet clears them: 60 teeth at 20° now end 0.87
  modules inside the pitch circle, not 1. Gaps and measured numbers of machines with gears or racks differ.
- Racks have rounded gaps, straight bevel teeth follow the spherical involute on their cones, and the assembly check
  reads the flanks that are left on the finished parts.
- **If you have printed gears already:** module, tooth count, pressure angle, tip and root radius of outer gears are
  unchanged. Ring tips printed before stand 0.13 modules farther in (60 teeth) than the new design; a new planet
  beside an old ring was not checked. Print both again.

### Fixed

- **A load on the pinion of a rack is no longer lost** (#699): it moves the carriage.
- A spring or stop result that differs between poses is printed in full each time, not shortened to the first one.
- A gear whose flanks are cut off along their curve (by a turned-down tip, for example) is a valid body again where
  datum passes the exact shape on: bodies for Fusion and the Python B-rep. The edges of such a face did not fit its surface.

## [0.56.0.0] - 2027-01-01

### Added

- `Face` can be written as the type of a parameter, a result, a struct field and a list element, so you can pass located interfaces to your own functions.
- `import "std/links";` gives `links::hinge_pin`. The module is part of the program; a `std/links` of your own project comes first.
- `datum help std/links` prints the helpers. `datum help` also answers for mechanisms that have no builtin, such as cam, belt, leadscrew or scissor lift.
- The Python `AssemblyReport` has `joints`, `bodies`, `motions`, `held` and `poses(n)`, with the same records as `datum assembly --json`.

### Fixed

- A file in an imported folder that points outside the project is refused with `E0389` before it is read.
- In Python, the assembly checks and `datum assembly` check the same single parts of a moved group.

## [0.55.0.0] - 2027-01-01

### Added

- An `obligation` can calculate with several measurements of clearance, interference, volume, mass and weight,
  for example `volume(a) / volume(b) >= 1.5`. Each measurement keeps its own error band, and `--json` lists them
  with the bounds of the result.
- `always(…)` asks a requirement over the whole motion, also against fixed `reference(…)` walls outside the
  machine. The report says whether the gap is proven or only tested at the positions, and names the combinations
  of drives that were not covered.

## [0.54.0.0] - 2027-01-01

### Added

- You can give `assembly` a mounting order with `steps: [...]` and describe a route with `way(...)`. datum checks the route from outside and names the step and leg of a measured obstruction.
- Bench groups carry their fastenings with them. A printed screw starts its approach at the thread entry angle.
- `datum assembly --no-order`: the search is skipped, and skipped checks stay visible even if another check fails.

### Changed

- `datum assembly` still searches by default. After an order it found, it prints a `steps: [...]` line you can paste. A function you wrote called `way` keeps its meaning.

## [0.52.0.0] - 2026-12-31

### Added

- **Bevel gears.** `bevel_gear(module, teeth, pressure_angle, width, cone_angle [, backlash])` is a gear with straight
  teeth for shafts that meet, its cone's tip at the origin. `gear_drive` takes two of them: `datum check` compares apex,
  cone distance, module, pressure angle, the two cone angles and the phase, and `datum assembly` looks at the finished
  teeth, sweeps them and finds the mounting order. A stop counts only while the teeth hold each other with either gear
  anywhere its shaft lets it slide: give both shafts stops on both sides, or the result is INDETERMINATE. New example `bevel_differential.datum`: an open differential of four gears.
- Bevel gears need a contact ratio of at least 1 (spur pairs may lag a little below that, bevel gears are not shown to).

### Changed

- **Machines with gears are swept faster, with the same report.** Between two poses the motion check now uses how the
  two gears roll, instead of the farthest corner of their boxes. A part that touches its stop is found on the collision
  meshes first.

## [0.51.0.0] - 2026-12-31

### Added

- **A rack on a plain rail.** `rack_drive` works with a straight rack beside a `rail`, or a `slide` that a second guide keeps from turning. Either part may
  move: the pinion past the rack, or the rack past the pinion.
- **A pinion can pull its rack, and one pinion can drive two.** Give the pinion's `pivot` a range and the rack's carriage follows it, on straight and bent
  paths. One call per rack with the same pinion makes a parallel gripper: new example `rack_gripper.datum`. A follower's range limits how far the driver may
  turn (`E0777`), and two racks on one carriage have to agree on its travel (`E0529`).
- **Carriages tied by gears, and gears that slide along their shafts.** A `rail` or `slide` parallel to the shafts may carry a turning gear. The faces have to
  overlap over the whole stroke, and a helical gear turns by what the slide adds.
- **The teeth of a rack and its pinion are looked at on the finished parts.** `datum assembly` told a machine right whose pinion was turned smooth, or whose
  rack had lost its teeth. Now the flanks that touch have to be there over the whole way, on straight and bent racks:
  `PASS: rack ... the finished teeth hold each other over the whole way ...: contact ratio 1.20`, or `E0526` with the place where they let go. The outlines are
  rolled past each other too: the report says how far tips touch before the flanks do, and `E0526` where the teeth go into each other or a tip comes on
  something end on, with the distance or the `backlash` that is enough.

### Changed

- **Low tips pass where they work, for gears and racks.** A pair with a contact ratio below 1 was refused. datum now works out how much the driven part lags
  while the edge of a tip pushes on: up to 0.02 modules pass and are told, more is `E0526`. A missing tooth stays an error. On crossed shafts the ratio has to
  be 1 at least, as before.
- **A pinion or gear has to be held where its pin and its guide let it get.** A stop counts only as long as the teeth hold each other with the part anywhere
  along its pin and its carriage anywhere on its guide. A short bearing lets a gear beside it lean: play at its teeth is many times that of the bore. A pinion
  on a carriage that nothing guides is INDETERMINATE.

### Fixed

- `rack_drive` is read in each assembly: a machine that is built twice is no error any more, two carriages may run on one rack, each with its own pinion, the
  pinion may be glued to its shaft, and the order of the calls does not matter.
- A pinion that can lift out of its rack is not held by a stop above it, which `datum assembly` told retained. The same for a gear that lifts out of its mate
  on a short way (v0.49.0.0).
- The play of a pin in its bore is measured close to the wall: a pin of 3 mm in a bore of 3.2 mm counted 0.5 mm of play to each side instead of 0.1 mm.
- Two stages made from the same rack and gear, each with its own parts and `rack_drive`, are two machines.

## [0.50.1.0] - 2026-12-31

### Added

- Experimental Python module.

## [0.50.0.1] - 2026-12-31

### Fixed

- `swept_volume` with clearance can now follow more directions past the steep edges of a scan. The sweep keeps
  tapered walls and closed folds, follows the trimmed side of a loose seam and draws a wall edge up to its
  projected height. Some directions take longer and can now report a local repair (`W0967`).

## [0.50.0.0] - 2026-12-31

### Added

- **`gear_drive` on shafts that cross: worm drives and crossed helical gears.** `gear_drive(worm, wheel)` turns the wheel by starts over teeth, the right way
  round for either hand; you type no ratio. `datum check` compares the teeth where they touch (module and pressure angle ACROSS the teeth, which two helix
  angles make different numbers in the two gears) and names the numbers, the hand, the angle of the shafts, the distance or the turn that is
  right. Two worms, a worm with a ring gear and a worm on a parallel shaft are refused by name (`E0526`).
- `worm(module, starts, pressure_angle, length, lead_angle [, backlash])`: the screw that turns a `helical_gear` of the same numbers.
- `datum assembly` looks at the finished teeth of crossed gears and worm drives, too: every point at which the teeth touch on the way that the ranges allow has to
  be on the finished flanks of both, so a worm that is cut too short, threads that are turned down too far or a tooth that the wheel lacks are `E0526` with the
  tooth, the radius and the height. A sector of a wheel passes when it has the teeth for its way. The teeth have to touch wherever the stops let the two gears slide to (a short worm
  with much end float is INDETERMINATE), and the finished tips have to pass the finished mate beside its flanks: a worm jams on a wheel of 8 teeth, and on one
  of 10 teeth the report says by how much the drive is uneven.
- **A worm is screwed into its wheel in the mounting order.** `datum assembly` finds the way in of a worm along its thread, of its wheel along its own axis or from
  the side, and the instructions say how a person does it: ``Hold `screw` turned back from its seat by 135.17° counterclockwise, seen the way it goes, and slide it toward −X to 20.62 mm before
  its seat … Then screw it in, 4 turns and 135.17° clockwise, while it slides on for 20.62 mm``.
- Example `worm_drive.datum`: a small winch with a crank, 30 : 1, printed, every part held and mounted.

### Changed

- The motion check looks at the poses of one pair of parts side by side: a machine whose time goes into one pair (gears, threads) is swept several times faster. What
  it reports is the same.

## [0.49.0.0] - 2026-12-31

### Added

- **A mounting order for machines with helical gears.** A helical gear comes out of its mate only when it turns while it slides. datum tries that way along
  the teeth for a part and for the parts fastened to it, judges every body on the whole of it, and the instructions say how the part is held when the teeth
  begin to meet, how far it is turned and which way round: ``Hold `planet` turned back from its seat by 9.27° counterclockwise, seen the way it goes, and slide
  it down (−Z) until its teeth begin to meet the others. Then turn it 9.27° clockwise, while it slides on for 4.00 mm``. Such machines were INDETERMINATE
  before, after minutes of search.
- Example `planetary_gearbox.datum`: two planetary stages in one ring gear, 12.25 : 1, to print and turn by hand. `datum assembly` shows it held, in mesh,
  clear while it turns, and names a mounting order.

### Changed

- **Gearboxes with high ratios are decided over their whole range.** Two parts that only turn with a train of gears stand to each other as before after a
  number of turns that follows from the teeth. datum looks at that stretch of the range and not at every repetition of it. The gearbox of the example over a
  whole turn of its output, which had not ended after nine minutes, takes one. A pair gets samples for every turn that the gears between its parts make, up to
  24, also where a rack drives them.
- A pair that is left open names the limit that ended the search: `after 16 halvings`, or `after the 20000 samples that the pair may add`. It always spoke of
  halvings.

### Fixed

- **A helical gear that slides on its pin turns, and the teeth for that are asked for.** The way between two stops was not counted: a gear with only some of its
  teeth, driven by a helical one, passed though 2 mm of way brought it 5° past its last tooth. Where a gear lacks teeth, datum measures now how far the parts
  get on their pins; what is not shown is INDETERMINATE and says how far the gear turns. Whole gears are judged as before.
- The viewer draws a gear on the way that it turns (#640). A gear that turned more than half a turn between two answers of a drag, as those of a gearbox do
  when its slow side is pulled fast, was drawn turning backwards, or not at all after a whole turn.
- The viewer leaves a train without a range where it was let go. Its first gear was numbered within half a turn, and the gears behind it jumped: with 24 teeth
  on 18, pulled by 370° and let go, the second one by 120°. A typed angle past half a turn is kept with all its digits as well.

## [0.48.0.0] - 2026-12-31

### Added

- **`gear_drive(a, b)`: gears turn each other.** Name two gears that mesh, and datum reads teeth, distance, direction and phase from the gears themselves and
  works out how the whole machine turns: gear trains, idlers, two gears on one shaft, planets on a carrier that turns, a differential with two drives, gears
  behind a `rack_drive`. No ratio is typed. It takes spur gears, helical gears on parallel shafts and ring gears.
  - `datum check` says what does not fit, with the number that repairs it: module, angles, distance, play (`E0526`), a tooth on a tooth (`E0527`), a planet at a
    place where no turn of it fits both mates (with the two nearest places), a train that locks itself (`E0529`).
  - `datum assembly` asks the finished parts for their teeth over the whole way of the machine: a bore through a flank, a missing tooth or a sector that is too
    short is found, also between the poses that are looked at. The motion is swept with the real teeth. The report has the contact ratio, the play and the
    turns of every gear for one turn of the drive.
  - The outlines of the finished gears are rolled on each other: tips that go into the roots of a gear with few teeth and find no room in the play, and a ring
    gear with too few teeth more than the gear in it, are refused with the numbers that repair it. Tips that only touch before the flanks do (10 teeth on 20) are told.
  - A train without a range is swept until every gear stands as before, at most 24 turns of the fastest gear.
  - Parts that gears turn are held, mounted and drawn with them, also a carriage that goes in with a gear train on it. A gear counts as held by its train
    only while its finished teeth are in those of its mate, and the play of every pair on the way is counted.
  - Springs, stops, loads and wanted drive forces in one assembly with a `gear_drive` are refused for now (`E0841`).
- **`ring_gear(module, teeth, pressure_angle, width, outer_d[, helix_angle[, backlash]])`**: an internal gear with room at the tips. `connect` and
  `center_distance` know it.
- **`backlash`**, a last argument of `spur_gear`, `helical_gear` and `ring_gear`: every tooth that much thinner. `rack_drive` counts it too.
- Example `gear_differential.datum`: a differential of spur gears to print and turn by hand.

### Changed

- An outer gear whose teeth overlap at their roots (many teeth at a pressure angle over about 34°) is `E0404` (#706); its outline crossed itself without a
  word.

### Fixed

- A helical gear whose teeth turn by more than about 440° over its width was built too thin, without a word (#702): `helical_gear(1mm, 10, 20deg, 150mm, 45deg)`
  had 10,765 mm³ instead of 11,140. It gets as many turned copies of its outline as it needs. Past 440° (with fewer than 80 teeth: 35200° / teeth) it is `E0404`.
- `connect` of two gears compares the numbers of a `GearMesh` with the gear that is drawn (#700), `E0405`, and the helix angles of two drawn gears with each
  other, mirror images included (`E0404`).
- A gear with a part of a tooth, `spur_gear(1mm, 30.49, …)` or `teeth: 30.49` in a `GearMesh`, is `E0404`. It was drawn with 30 teeth and placed as one of 30.49.
- `center_distance` of a part with a drawn gear counts its teeth, not a flange that is wider than they are, also where an `intersect` has faced the gear down.
- `check` and `assembly` say `W0420` (a gear train by `connect` that is bent) as `verify` does.
- The pinion of a `rack_drive` is counted over whole turns: where its `pivot` has a range, a carriage that rolls it past that range is `E0777`. Before, a pinion that
  came round to an allowed angle again passed.

## [0.47.2.2] - 2026-12-30

### Fixed

- **`swept_volume` of a scan with clearance comes out in more directions**: with `0.3mm` a scan of 15,917 faces did in 34 of 37 directions tried. Borders
  no longer cross beside a loosely cut flat face, a border does not run past its corner and back, and the two borders of a wall are compared at the same
  place of it.
- A patch that does not go on at one of its corners no longer refuses the volume with a fault near "NaN NaN NaN".

## [0.47.2.1] - 2026-12-30

### Fixed

- **Parts that only hold each other are not held** (#677). Two nested parts whose glued arms reach over each other lift out together, and were told as held,
  exit 0. What counts as a stop is built up from the ground now: a part counts where all its own claims hold. A rivet of two halves or a strap over a peg,
  which hold each other and cannot leave as one, stay held. The answer is the same in every order of the parts.
- A stop that is only undecided no longer lets a part "come off" (E0366): the answer is `INDETERMINATE`. A part whose own spin fails is no stop.

## [0.47.2.0] - 2026-12-30

### Changed

- **What holds a part on its pin, slide or rail or in its pocket is one question now.** The checks looked at the finished geometry with several readers, each
  with samples of its own. Now there is one room: all places to which the play lets the part move, shifted and turned, from stop to stop. The part is held if
  the edge of that room is shut everywhere.
- The answer names the side on which a part can leave ("moved up (+Z) … nothing of `rail` is seen in its way", #578). `--json` has `room_mm`, `room_deg` and
  `open_towards` for each claim.

### Fixed

- A part is held only while it is still on its guide: what is caught by the walls of a housing after it has left its pin, its groove or its pocket is
  undecided, as LANGUAGE.md says.
- Held parts that were refused or undecided: #469, #478, #510, #511, #566.
- Parts that count as held and are not: two rings of thin prongs (#479), #508, #509.
- A guide and a carriage with thousands of ribs take a third of the time and a quarter less memory (#567).
- With many loose parts over a nested one, the answer no longer depends on the order of the list (#668). By @facelessdevhack (#674).
- STEP units: a conversion is followed through further units to the SI unit (a foot of twelve inches), a length defined by an angle and two lengths in one
  context are errors, and a damaged unit that no product uses does not stop an import (#636 to #639). By @facelessdevhack (#680).

## [0.47.1.2] - 2026-12-30

### Added

- The check for pull requests from outside can be started by hand, with the number of the pull request (Actions > outside).

## [0.47.1.1] - 2026-12-30

### Added

- **Pull requests from outside are tested by themselves**, once a check that always comes from `main` (`guard`) has found the
  files that decide how the tests run untouched. If one of them is changed, the tests wait for a maintainer.
- [Contributing](CONTRIBUTING.md), a [security policy](SECURITY.md), a [code of conduct](CODE_OF_CONDUCT.md) and a template
  for pull requests.

## [0.47.1.0] - 2026-12-30

### Fixed

- **The viewer refuses connections that another website opens in the user's browser.** Until now any website the user visited
  could connect to the viewer of `datum mcp` and `datum configure`, see the design and write to the agent in the user's name.
  Now the page must come from the address and port it connects to. The link works as before by IP address, as `localhost`, and
  by a computer name that has no dot or ends in `.local`; under a full domain name the page says why it is refused. Programs
  that are no browser connect as before. What is refused is in the server's log.

### Added

- **`--any-origin`** for `datum mcp` and `datum configure`, or `DATUM_VIEWER_ANY_ORIGIN=1`, lets in every website and every
  host name, for example behind a proxy with a domain name of its own.

## [0.47.0.0] - 2026-12-29

### Added

- **`swept_volume(solid, dx, dy, dz, travel[, clearance])`** is the volume a part passes through on a straight move. Cut it
  from a block, and the part slides in along that line and fits, undercuts and all. It keeps the part's own surfaces: a spline
  face stays that spline face, nothing becomes a mesh. With a `clearance` the part gets that much play on every side. Every
  result is held against the part, and a block is cut with it once, before it is returned. What does not pass, or leaves a
  gap of the part open, is refused with the reason and the place (`E0967`).
- **Single places that do not come out are mended, and told** (`W0967`): at how many places, how far (at most 0.002 mm outside
  of the exact volume) and where. The geometry cache keeps the warning with the result.
- Known limits: a part whose faces are more than about 0.00001 mm apart along their edges often does not come out; with a
  clearance some shapes cannot be grown (narrow tubes, sharp kinks); a part ten times as large comes out less often; a scan
  does not come out in every direction with a clearance (11 of 19 tried).

### Fixed

- **A wall over a spline curve is cut by a plane in closed form.** For a wall of some hundred spans that was cut askew the
  boolean was refused.
- The parallel of a plane, a cylinder and their like with a left-handed frame lies on the right side.
- A cut is no longer refused (E0417) where two faces of the tool cross a wall in one and the same edge, in and out again.
- A face could stay whole though a line goes across it, where an edge leaves its corner slowly.

## [0.46.57.0] - 2026-12-30

### Added

- **Pictures from a direction of one's own choice** (#659). The tool `render` of the MCP server takes `camera_from: [1, 1, -1]`, or a whole `camera` as `layout`
  does, and `frame: ["saddle"]`, which fills the picture with the named parts. `datum draw --color-by` takes `--from 1,1,-1` and `--frame saddle`. So an agent
  can look at an underside, a groove or a hook without turning the view of the person at the viewer.

- **Pictures as the person at the viewer sees them**: `render` with `"color_by": "viewer"`, `datum draw --color-by viewer`. Soft colours, shading and edges of
  the viewer in place of one loud colour for each part, from any direction, also in perspective. The coloured pictures stay the default.

### Changed

- `layout` and `render` accept a camera that looks straight up or down without an `up`.
- With a section, the framing of `render`, of `datum draw` and of the viewer goes by what is left after the cut.

## [0.46.56.0] - 2026-12-30

### Fixed

- **The words `rail` and `nest` no longer prove that a part is held; the finished geometry has to show it.** A carriage on a round rail was taken as kept from
  turning, so a stop held it that it passes turned (#546, #564, #565). Now a stop has to hold at every angle that the guide and the rest of the machine leave
  the carriage. A nested part was held by a lid that catches it by less than its play (#653), by one far above a shallow pocket (#654), and without any pocket
  (#655). Now it is held only where its pocket keeps it until its stop. Otherwise the answer is `INDETERMINATE` or, where a way out is shown, E0366.
- **A printed screw with a conical head holds what is under it** (#628).
- A nested part is held whichever of the two parts is named first.

### Changed

- A held carriage on a rail whose guide does not stop its turn says so: "nothing shows that its guide stops its turn".

## [0.46.55.0] - 2026-12-30

### Fixed

- **What is fastened to the machine's place from its far side goes in when the machine stands there.** With `place(table)` the whole machine was taken as put
  together outside of the table and then set into it. A disc under a closed table, held by a screw from below, was ORDERED although nobody gets it there
  (#460), and so was a plate that only bolts through the table hold (#618). Now `datum assembly` asks what comes out of the place as one with the machine. The
  rest has steps of its own: the machine is set into its place, then the disc and its screw go in from below; a washer that no longer gets there by then lies
  there first. Where there is no way, the answer is `INDETERMINATE: no way found`. A place that nothing goes into (a field, a tower) comes last.

## [0.46.54.0] - 2026-12-29

### Fixed

- **A gear stays on its shaft while its carriage is dragged in the viewer** (#573). Between two answers of the server every body was interpolated on
  its own, and a pinion on a moving carriage jumped off its shaft: 31.8 mm in the middle of a 6 mm drag. A body now glides in the frame of the part it
  is jointed to, and a coil spring goes with the part its first seat is on.

## [0.46.52.0] - 2026-12-29

### Fixed

- **What is fixed to a part with a printed screw thread turns with it, in every check.** Nobody knows at which angle such a part ends when it is tight, so the
  checks take it at every angle; what is glued, bolted or snapped to it stayed where it was drawn. A lever that hits the tag on a knob passed (#597), and a cap
  bolted to a knob found no hole (#592). Now the part and all that is fixed to it, with its screws, washers and nuts, are one unit: inside of it bodies stand
  as drawn, to everything else they are what they take up in a turn. What is held at a second place does not turn. Collision, motion, springs, retention, tool
  access, the order and `verify` ask the same question.
- **STEP files with units written in another way are read** (#616): degrees with `NAMED_UNIT(*)`, as Creo writes them, and the parts of the steradian in
  another order. A unit that cannot be read is an error now; before, a damaged prefix could make a body a thousand times too large. By @facelessdevhack (#619).

## [0.46.51.0] - 2026-12-29

### Fixed

- **The collision mesh of an imported body with a crease in a spline face is as near to it as it says.** The deviation was measured at a few points and
  proven from second derivatives, which say nothing across a crease: a fin 0.1 mm wide and 3 mm high could be missing from the mesh, told as "deviation 0",
  and a part that ran into it passed. The jump of the slope counts now, and triangles end at the crease; where nothing can be proven, the check is
  `INDETERMINATE` or asks the exact geometry.
- **A sound STEP body whose edges have a loose tolerance gets a collision mesh again.** The tolerance of the worst face at an edge was added to faces that fit
  the edge exactly, and the whole body was refused a mesh. Everything past such a body was measured exactly: one foot of a machine on such a plate took over 25 minutes,
  now about a minute.

## [0.46.50.0] - 2026-12-29

### Fixed

- **Every check looks inside of a moved group.** A member of an assembly like `move(union(a, b), …)` was one part for most checks. That `b` slides off its pin
  (#447), goes through `a` (#529), hits something when its joint moves (#550) or cannot be put in at all (#551) was not seen, exit 0. Now the parts of a group
  that occurs once are members of the machine, with everything that joins them, for `check`, `assembly`, `verify`, `optimize`, `export`, `bom` and `draw`, and
  the answer is the one for the same parts written as a list. Rests, nests and bolts in a group are proven and get their steps (#448, #449, #436); load cases on
  a group work (#556).

### Changed

- **A group that datum does not look into says so**, exit 3, if anything but glue joins its parts: copies by a pattern or the same group twice, mirrored groups,
  and turned groups with a connector without a locator. `simulate`, `robot-plan`, the viewer and the Fusion export say that they do not look into groups yet.
- **Each part of a moved group has a print file of its own**, as in a list; a group that is emitted by itself stays one print.
- Errors about the connectors and names of a part (E0336, E0338, E0339, E0358, E0368, E0499, E0500, E0707, E0782, E0783) are asked of the parts of a group, too.

## [0.46.49.0] - 2026-12-29

### Changed

- **`NO-ORDER` only with a proof.** Where `datum assembly` finds no way in for a part, it said "no order" and exit 1, as if that were proven. Now it says
  `INDETERMINATE: no way found for …`, exit 3: how far the part comes out of its place, in which direction, what is in its way there, what was tried, and
  whether the search ended at its limit of work (#517, #574). The same holds for joints (W0721 instead of E0737), springs (W0832 instead of E0840) and chains
  (W0750 instead of E0763 to E0767) without a proof. Every fault that is proven keeps exit 1. In scripts, exit 3 means "not verified", never "passed".
- New proofs: a bolt or washer that stands in a part that it does not hold, more bolts than places for them, a coil's own seat in its closing stroke, a chain
  whose way in runs into its own track.

### Fixed

- `datum help NO-ORDER` explains the verdict and its proofs.

## [0.46.48.0] - 2026-12-29

### Fixed

- **A moving part that meets a screw fails.** `datum assembly` sweeps every bolt with its washer and its nut as a body that moves with its part, and names what
  is hit: `` `lever` and the head of `ISO 4762 M3x10` on `lid` collide at driver -22.15° ``. Before, a lever could go through the head of a bolt and the motion
  passed (#512). A bolt without a locator collides where it is hit in every hole that it may be in, or where bolts that are alike cannot all keep out of the
  way; else it is undecided. A screw or washer that something passes nearer than 1 mm has a `gap:` line, and `near_hardware` in the record of the motion.
- **A bolt and its nut are measured against the parts that they do not hold.** A nut that stands inside another part, or in the nut beside it, is a collision
  or undecided; it may be turned as it fits, so a hexagonal room or a wall beside its flats is right (#543). A cover that sits on the heads of screws is told
  as a collision, too, beside `OBSTRUCTED`.
- **Springs see the nuts of bolts**: a coil that stands in one has no clearance (#596). `datum simulate --motion` sees them on a chain and on what it passes.
- Of several collisions of two parts in a motion the first one is told, in whatever order the design declares them.

## [0.46.47.0] - 2026-12-29

### Added

- **`NO-ORDER` says why there can be no order, where that is proven** ("proven: …"): a bolt is too short, has no hole or no room for its tool; a joint or a chain
  runs into its own parts; two parts collide where they stand; a spring is refused for what it is; or no motion can part two bodies, because one is closed in or
  threaded through the other. No verdict changes. Where nothing is proven, the way was only not found; the next step will say so (#517).

## [0.46.46.0] - 2026-12-29

### Changed

- **The screws, washers, nuts and inserts of a machine are listed in one place** (`fitted.rs`): the assembled STEP, the viewer, the mounting steps, tool access,
  the motion check, springs, `bom`, print files and the part list read one list instead of gathering them each in a way of its own. No answer changes; it is the
  base for a motion check that sees every screw (#512, #532, #543).
- `datum check` of a machine with thousands of parts and panel nuts takes about half the time: the names of the parts are numbered in one pass.

## [0.46.45.0] - 2026-12-29

### Fixed

- **A machine whose parts collide or are stuck is told so soon again.** Since v0.46.42.0 every such part was searched for a way out for up to minutes. A part
  that overlaps another one where it stands is not searched at all now, and `datum assembly` names the two that collide in the line on the order. All stuck
  parts of a machine share one limit of work, whatever stands beside them (#572).

## [0.46.44.0] - 2026-12-28

### Changed

- **The bodies of a machine are listed in one place** (`taken_apart.rs`): a moved, turned, copied or nested group is taken apart once, and the check for loose
  parts, `datum bom` and the price of bought groups read that list instead of walking through the groups each in a way of its own. No answer changes; it is the
  first step towards every check seeing the parts inside of a moved group (#436, #447, #450).

### Fixed

- An assembly is refused with E0359 as too large by the work it takes to list its bodies, not only by their number: groups that are nested or copied very often
  can no longer use up the memory.

## [0.46.43.0] - 2026-12-28

### Changed

- **A carriage on a `rail` is held only by a stop that its play cannot carry it past.** datum asked the stop as the parts are drawn, and said RETAINED
  although the carriage can move aside or turn a little in its groove and slip past it (#470). Now it reads how far the guide lets the carriage move
  and turn, and the stop has to be in the way of all of that. What is not shown is INDETERMINATE.
- **A `rail` whose guide stops the turn only far from where the carriage is drawn (past about 32 degrees) is INDETERMINATE.** That a `rail` does not
  turn was taken at its word there. The word counts only where nothing of both parts is in the way of a full turn, up to the stop.

### Fixed

- Either side of a `rail` may be named first, and its marker may sit anywhere: the same machine was held or not proven depending on that (#489).
- A keep-out beside the frame, or a carriage that is wide and thin, no longer costs the proof (#518, #519).

## [0.46.42.0] - 2026-12-28

### Fixed

- **A part that slides along its groove and is then lifted out finds its way**, also if something stands closer than the part is long. The way "out
  along an axis, then aside" was tried with one length only, the size of the part + 2 mm. Now it is measured where the part comes free, also in
  diagonal directions; the mounting steps say the real length (#501).
- A lid that has to be shifted by a few millimetres and is then lifted out of an opening is found the same way (#461).
- `place(…)` is no longer advised for a part that slides or turns on the machine: it would take the part out of the check.

## [0.46.41.0] - 2026-12-28

### Changed

- **A bolt without a locator is checked at every hole it may be in.** datum looked at the axis between the holes, where no hole is, and could say
  ORDERED although a cover stands over every hole (#327). Free at every place: the order holds. Free at none: it is refused, with the part named. Free
  at some: undecided, with the places; give the bolt a locator.
- **Two bolts never share a hole.** Two or more bolts without a locator could all be put into the same one (#333). Now each needs a place of its own.
- The examples `bolted_assembly`, `blocked_screw` and `sub_assembly` had several bolts in one bore. Each bolt has its own hole and a locator now.

### Fixed

- The shank of such a bolt that meets a third part is seen, and the viewer turns it about its own axis.

## [0.46.40.0] - 2026-12-28

### Fixed

- **A part that finds no way in no longer makes the search for the order grow.** The search tried the other parts in every other order, so the work
  doubled with each further part; since v0.46.4.0 one drawn cord without `place(…)` was enough. A large machine took more than three times as long as
  before. Such a part is known after one search now and named, with what is in its way and, for a bought part, with `place(…)` (#452).
- `datum verify` prints that reason, too; only `datum assembly` did.

## [0.46.39.0] - 2026-12-28

### Changed

- **A connector that joins nothing in the machine is told, not dropped.** Every call of a builder function makes a new shape. A design that calls
  `hole()` once in the `cut` and again in the `bolt(…)` line has a bolt between two shapes that are in no part; `datum assembly` left it out and said
  "all fasteners reachable". It is `E0368` now, with the part that has the equal shape and the repair: bind the shape once with `let` (#490).
- A connector on a shape that no part has and that equals none is the warning `W0368`, and `datum bom` lists nothing for it.
- `datum assembly` and `datum verify` say how many connectors join parts that the file does not emit; these are not checked.

## [0.46.38.0] - 2026-12-28

### Fixed

- **Bolted plates with a label, a notch, a pocket or a boss stand on each other, not in each other.** The height of a plate was read from its
  construction, which knows no `cut`; such a plate counted as 0 mm high. Now it is measured: the next part comes to lie where flat faces meet over at
  least 1 mm² (#148).
- **A plate that is drawn off Z = 0 no longer floats above the one below it**, with an assembly that says OK (#496).
- Groups that are moved as a whole, stacks of three and more, and `optimize` get the same heights.

### Added

- `E0369`: the height of a plate cannot be told (a slope, an edge). `datum assembly` and `datum verify` end undecided and name the parts, `build` and
  `export` write nothing; `datum check` warns with `W0370`. Give the bolt a locator then.

## [0.46.37.0] - 2026-12-28

### Changed

- **`datum simulate` calls a result settled only where the second mesh was really finer at the place that governs.** Three kinds of parts passed that
  break: a plate with a very small hole (2.30, by hand 1.69, now 1.78, #402), a thin web beside a clamp (2.46, by hand 0.41, now 0.39, #406), and a pad
  of infill under a wall (8.49, by hand 1.3, now 1.25 and undecided, #407). Small holes and inner roundings get a finer mesh, webs and infill behind a
  wall are solved once more. What does not settle within the limits is `W0802`, with the place and the mesh size that is needed.
- Such parts take longer, up to about 20 s more, and up to 1.6 GB of memory. Other parts take the same time.
- Some parts that passed are undecided or fail now. An inner rounding of 0.5 mm on a long part, for example, needs a smaller mesh size.
- `DATUM_FEM_ELEMENTS` raises the number of elements a case may have; the hint of `W0802` names it where it helps.

### Fixed

- A proven failure of `datum simulate` is no longer lost where another value still grows, and the order of the parts does not change the answer.
- An answer that came about by the time limit is not stored any more.

## [0.46.36.0] - 2026-12-28

### Changed

- **The guide for machines (`datum help mechanisms`) starts with a whole machine.** It shows the requirements, the one command that checks all of it,
  and the command that hands its poses and STL files to another program. It also says what datum does not check, for example two drives moved together.
- `datum help` for a connector, a load or a requirement answers with the signature, what holds the part, the mistake made most often and an example.
  `--all` still prints everything.
- `datum help records` is new: the fields of `datum assembly --json`.

### Fixed

- With `--json`, a moving pair that no sample shows nearer than 2 mm no longer says `gap_at_least_mm: 2` where it may come nearer between two
  samples (#507).

## [0.46.35.0] - 2026-12-28

### Fixed

- **A machine with a load, a spring or a stop is swept to the exact end of each joint's range.** For some ranges, for example -30° to 60°, the last
  sample could land one rounding step above the upper limit, and the machine failed with `E0842` (#487).
- An `at` that is computed and meets the end of the range apart from rounding (`0.1deg * 3` with a limit of `0.3deg`) is put on that end.

## [0.46.34.0] - 2026-12-28

### Changed

- **A `clearance` requirement tells the smallest gap on the way in one line.** Under it stands how near its parts come while the machine moves: the
  nearest pair, the place in the travel, and of how many pairs. Before, every pair had a line of its own, and a requirement between two groups names
  thousands of them. Verdicts and measurements are the same. In a report, the pairs that no requirement names still stand under their motion.
- With `--json`, the `check` of such a requirement has `on_the_way` with the same facts (`docs/CLI.md`). Stored reports of an older version are not
  read, the next run measures them again.

## [0.46.33.0] - 2026-12-28

### Fixed

- **`datum bom` counts a spring in a copied pair once for each copy**, like the screws since v0.46.27.0 (#451).
- **Two poses of one machine are bought once, also with a copied pair in it.** Since v0.46.27.0 its screws and adhesive were listed twice (#483).
- A joint or a spring that is written again on a copy counts once (#484), and two springs at one site count as two at every copy.
- `E0359` (too many copies to count) now looks at a whole deliverable: more than two million places in all.

## [0.46.32.0] - 2026-12-28

### Changed

- **What goes on after a bolt into the place has to pass the place.** A machine stands in a `place(…)` and is bolted to it. If a part covers that bolt,
  the part goes on afterwards, inside of the place, and `datum assembly` did not check it against the place: a lid could go through the roof of a
  closed case. Now it is checked with its way and its tool. If it does not fit, there is no order, and the bolt, the part and the place are named
  (#375).
- The mounting steps say when the machine is set into its place.

## [0.46.31.0] - 2026-12-28

### Changed

- **Every part of a group that is moved as a whole has to be held.** `datum assembly` knew only the whole group, so one connector on any part of it
  held all of them, and a printed part that nothing fastens passed as "no loose parts". Now moved, turned, mirrored and patterned groups are taken
  apart, and each part gets the answer that it gets when it is listed by itself (#433). `attach` holds only what is bought, never a printed part that
  is moved together with it (#424).
- **A part that only lies in a `nest` inside of a moved group is told as not proven** (exit 3). It passed without a check (#439). List the parts one by
  one in `assembly(…)` to have it proven.
- Whether an assembly is held no longer depends on the order in which its parts are listed.

## [0.46.30.0] - 2026-12-28

### Fixed

- **A command no longer refuses its own new file when a source was replaced while it ran.** An editor that saves by a rename frees the number of the
  old file; on ext4 and xfs the next new file gets it, and datum said `E0510` ("is read by the design"). No file was lost (#471).

## [0.46.29.0] - 2026-12-28

### Changed

- **`datum assembly` measures the requirements (`obligation(…)`) of the design too, as `datum verify` does.** Its exit code can change by it: `1` if one
  fails, `3` if one is not measured, which includes simulation requirements without `--fem`.
- A file of `-o` that cannot be written no longer ends the report. It is told beside the verdict, and a machine that failed a check keeps exit `1`.

### Added

- **`datum assembly --json` hands out the machine as records:** what can move and what drives it, every joint, the parts that move as one, every motion
  with the smallest gap of each pair, what holds each part, and the value and limit of each requirement about a place. `docs/CLI.md` lists the fields.
- **`--poses N`** says where every body stands at N evenly spaced values of each drive. Such a pose counts for the verdict of its motion.
- **`--bodies DIR`** writes one STL for each body, where it stands in the machine: all files or none. It replaces and removes only files that it
  wrote for this design and that nobody changed. Any other file in the way is the error `E0510`. With `-o` as well, both are written or neither.
- The text has a line on what can move, for example `can move: 1 degree of freedom, driven by pivot #0; nothing else is free`.

## [0.46.28.0] - 2026-12-28

### Fixed

- **No command writes over a file that the design is made from.** `datum export -o .` and `datum build -o tray.stl` replaced an imported `tray.stl` or
  `tray.step` of the same name, with OK and exit 0; the original was lost. Now `export`, `build`, `assembly`, `draw`, `simulate`, `names`, `configure`
  and the viewer refuse with `E0510`, name the file and write nothing. This holds for the `.datum` files, imports, fonts, `datum.toml` and the
  printer calibration, also through links and folders that do not exist yet (#445).

## [0.46.27.0] - 2026-12-28

### Fixed

- **`datum bom` counts the hardware of a joined pair once for each copy.** A bolted pair copied by a pattern or a mirror (#435), or standing beside a
  moved copy of itself (#440), had its screws, washers, nuts and adhesive listed once.
- A nut that two panel mounts share as one binding (`let n = hex_nut(…)`) is listed once for each mount.
- More than about a million places of one connector are the error `E0359`; `datum bom` printed a wrong number.

## [0.46.26.0] - 2026-12-28

### Added

- **`W0776`: a linkage that is drawn apart and can still move.** datum moves its parts to the nearest pose that closes the loop. It did so without a
  word; now it says which loop, how far a part was moved, and gives the position to paste (`at`) (#302).
- **`W0773` for a linkage that is built with `at` past a pose it can leave in two ways.** It can stand parallel or folded over there, and datum took
  one of the two without a word. The warning names the value where the ways part (#428).

No pose, verdict or exit code changes by these warnings.

## [0.46.25.0] - 2026-12-28

### Fixed

- **A stop holds a part on its pin or guide only if it is in the way at every angle the part can turn to, and wherever its play lets it be** (#374).
  A lever under a tab that covers only part of its turn is now `E0366`, and the message names an angle at which it comes off.
- A stop that reaches over a part by less than the play of its fit no longer counts. A real stop behind one that can be passed does, and a slotted
  spring pin holds like a whole one.
- Where datum cannot decide this, the claim is undecided and the line says why and what to change (`docs/ERRORS.md`, `E0366`).

## [0.46.24.0] - 2026-12-28

### Added

- **A design can require where a part is**, in an `obligation`: `point_distance` (a place on a part, at one drive position or over the whole motion),
  `frame_angle` (a part never turns) and `backtrack` (a part only ever goes one way). It is proven over the whole motion, not sampled, and assumes joints
  without play. A failure says how far off the place is, in which direction and where the drive stands. What cannot be shown is undecided, never a pass
  (`LANGUAGE.md` §9.8).
- `datum check` decides them without geometry; `verify` and `assembly` say the same line. A broken one also stops `build -o`, `export` and
  `assembly -o` before anything is written, unless `--no-check-obligations` is given (`build`, `export`).
- New errors E0787 (no place or no direction), E0788 (no joint that drives) and E0789 (drive position outside its range).

## [0.46.23.0] - 2026-12-28

### Fixed

- **Two placed copies of a glued or bolted pair are accepted** (`assembly(move(pair, …), move(pair, …))`). They were refused with E0336, although
  the connector joins the two parts inside each copy. E0336 stays where one of several parts has to be chosen (#372).
- `datum bom` lists the screws, nuts and adhesive of such a pair once for each copy.

## [0.46.22.0] - 2026-12-28

### Changed

- **`datum simulate` finds every joint of an assembly, also one that is smaller than an element.** Such a joint was missed without a word: the part
  under it had 0 MPa, and the assembly passed. Now every overlap counts, a narrow joint gets a finer mesh, and a joint that is still not found is
  undecided (`W0810`). Joints have their whole area, so safety factors and contact pressures of joined parts can change (#411).
- A part of an assembly that the load does not reach is named (`W0817`).

### Fixed

- **`joint_gap` compares each place of a joint with itself.** It compared the largest gap of each mesh, whichever joint it came from. A place that
  touches and was not measured on both meshes can no longer pass (`W0808`) (#416).
- The result of an assembly no longer depends on which part is named first. Pins of 12 mm bent 10 to 15 % differently.

## [0.46.21.0] - 2026-12-28

### Changed

- **A limit on `drive_force`, `drive_torque` or `stop_reaction <= x` is judged over the travel of every drive**, not only where the machine is built. So a
  design that passed before may now fail or be undecided. A pose that breaks the limit is named.
- **A machine in which one joint gets farther only if another makes way for it** (two carriages with a shorter rail between them) is `INDETERMINATE` until
  each joint that drives it has an `at`; the line says so. Before, the order of the source lines decided.
- A turning joint is told in degrees, with the unit, in collisions and gaps (#304).

### Added

- **`datum assembly` tells the smallest gap it has seen for moving pairs, and where.** What it has not measured says `gap not measured`.
- **A `clearance` result on a machine with joints says in which position it was measured**, and `datum verify` names the motions it did not check and the
  command that checks them.

### Fixed

- A sweep lists only the joints of the assembly it reports.
- A rigid machine beside one with forces is named as not checked.

## [0.46.20.0] - 2026-12-28

### Changed

- **`datum assembly` no longer lets a thin part through a thin wall.** Up to 1 mm³ of common volume on the way counted as nothing. Now two parts may
  keep what they share at their place (a contact, a tight seat), and more than 0.01 mm³ beyond that is a collision, for parts, chain links, bolts
  and washers (#322). Designs that were ORDERED only because of it are NO-ORDER now.
- **A bolt that is too long for its hole is refused from about 0.05 mm on**, not only from 0.2 mm (#218).

### Fixed

- A part that shares a film with its seat and leaves on a path with turns finds its way out.
- **A bolt on a chain link that stands in the track is refused.** It had the excuse of the plate it holds (#322).

## [0.46.19.0] - 2026-12-28

### Fixed

- **A round that ends where another edge stays sharp follows the ball, or is an error.** The inner edge of a corner and one of the two edges on top of it:
  a third of 400 random corners were off by more than 0.01 mm, up to 2.2 mm, without a word. They are measured now, and nearly all are built right, whichever
  round comes first (#367). OpenCASCADE has the same fault.
- **An edge that ends at the pole or the seam of a ball can be rounded**; one took 116 s to be refused and is built in 0.2 s now (#368).

**Whoever exported a body with such a corner should look at the file again.** Some that were right change by up to 0.02 mm.

## [0.46.18.0] - 2026-12-28

### Fixed

- **`datum export` prints no bought part any more** when it is moved together with a printed one (#264). A part that is fused from a printed and a bought one
  is one body and is printed whole; the new warning W0492 says so.
- **The parts of `reference(union(a, b))` are bought parts**: an `attach` on the group fixes each of them, and they are no longer LOOSE (#378).
- **The mounting steps say how a part is fastened to a bought one**, for example "Bond `horn` to `servo` with adhesive" instead of "Put `horn` in place" (#199).

## [0.46.17.0] - 2026-12-28

### Fixed

- **A machine with closed loops gets the same motion check wherever in its range it is drawn** (a parallelogram, a slider-crank, a carrier on cranks). datum
  follows the linkage from the drawn pose in steps that it checks, and no longer takes eight equal jumps. Some sweeps that did not end are checked in seconds.
- **A linkage no longer passes on the wrong branch.** Where it can go two ways, or datum cannot show that it gets to a position, the sweep is `INDETERMINATE`
  and says at which driver value. A position where no closed pose is found, or only one with a joint out of its range, is still a failure. A range on a passive
  joint now decides which way a linkage goes out of a dead centre. Known exceptions that start exactly in a dead centre are left to a later change.
- **A force balance says why a pose was not reached** (W0830 or E0842) before it says that there is none.

## [0.46.16.0] - 2026-12-28

### Fixed

- **A keyed ball joint is checked as far as its neck can really tilt.** The stop was taken toward the two sides of the slot; toward the slot's corner the
  neck tilts farther (46.6° and not 38.2° for `ball_joint(40mm, 0deg, 60deg, keyed)`), and nothing was checked there.

### Internal

- Comments in `joint.rs` and `datum-fem` say what a caller must know; claims that matter for safety became tests, or were corrected where they were false
  (#402, #406, #407, #411 are the faults that this found; they are open). `AGENTS.md` has the rule.
- Clippy refuses `HashMap` and `HashSet` in the datum crates, because their order changes from run to run.

## [0.46.15.0] - 2026-12-28

### Fixed

- **`connect` compares every field of two interfaces** (E0410): lists element by element, `Bool` fields, fit classes, materials, the fields of a struct one by one, and a field
  that only one side has. They were passed over, so `[1mm, 2mm]` was connected to `[3mm]` (#149).
- **A small lug on a large wheel is seen when the wheel turns.** A millionth of the volume of the whole wheel counted as nothing, more than a lug of
  0.4 mm on a wheel of 100 mm (#344).
- **The viewer shows the area of the outside of a part.** Where solids overlap, the faces inside were counted, too; where the area cannot be told, it says why (#98).

## [0.46.14.0] - 2026-12-28

### Fixed

- **Tests of the viewer and of the evaluator no longer fail on a loaded machine**: time limits are reached by a clock that the test moves, or count the
  processor time of the test itself, and one test no longer waits for ever when two tabs ask the same question.

## [0.46.13.0] - 2026-12-28

### Fixed

- **`datum assembly` calls a hub or carriage loose only when it really comes off its pin or guide, and no longer misses a thin stop** (#363). It judges
  the finished shape: a guide glued together from several parts counts whole, a hub with a counterbore is no longer called loose, and how long the
  locators are no longer decides anything.
- **A part is no longer called held** where only a thin end of the pin is left in a hub with a slot, or where the play lets it move past its stop. What
  cannot be shown is `INDETERMINATE` (exit 3, the part's line starts with `UNPROVEN`) and says why.

## [0.46.12.0] - 2026-12-28

### Changed

- **The assembly document in Fusion says which parameter checks have passed**, instead of which are owed. A check counts only for the state of the parts it
  ran on and for the values it asked for; everything else is owed, also a check that was added to a design that is already pushed (#331, #337). **Every
  pushed design with `--param-check` runs its checks once more with the first push after this update.**

### Fixed

- **`datum fusion-push` never tells to delete a document that may be in use.** Where two documents could be the same part it names both and says that it
  cannot tell them apart (#370).
- **A part whose held value changed is updated, not rebuilt** (#330).

## [0.46.11.0] - 2026-12-28

### Fixed

- **A test of the viewer's log no longer fails now and then** (#401). It turned pull requests red that had nothing to do with it.

## [0.46.10.0] - 2026-12-28

### Changed

- **`datum configure --headless` refuses to replace a number in the file that no `--set` names** (E0479, with the line and what is in it). It put the
  default back without a word, also over a number that was changed by hand (#150).

### Fixed

- **`datum assembly` prints the warnings of the build**, for example W0491 for a cut that removes nothing (#182).
- **`datum inspect` of a design lists the surfaces that stand beside its solids** as a body of their own (#183).
- **`datum optimize` and the pictures of `datum configure` say that surfaces of an imported file are left out** (W0448, #207).
- **`datum … | head` ends quietly** (exit code 141) instead of with a panic; servers go on when nobody reads their log any more (#381).

## [0.46.9.0] - 2026-12-28

### Changed

- `datum build` and `datum export` write smaller binary STL files by default. When rounding to 32-bit
  coordinates would lose detail, datum writes the affected file in ASCII and reports `W0517`.
  Use `--ascii-stl` to request text files explicitly.

## [0.46.8.0] - 2026-12-28

### Fixed

- **Many right bodies that were refused with E0417 are built**: cylinders that touch along a line, balls that touch a wall or whose pole lies on an
  edge, two bodies that hold the same sphere and cylinder, and a turned pocket with round ends and a slot (#329, #332). Of 1200 random bodies of
  these kinds 1196 are built instead of 1040.
- **A cylinder cut by one that nearly touches it has the right wall.** `cut(cylinder(12mm, 9mm, …), move(cylinder(7mm, 6mm, …), 2.50000025mm, 0mm, 0mm))`
  came out with 622.82 instead of 697.43 mm² of surface, without an error.
- **A cut or common that loses the whole overlap of two nearly flush bodies is an error** (E0417), no longer a wrong body (part of #295).

## [0.46.7.0] - 2026-12-28

### Added

- **Section views of an assembly**: `emit cut(union(base, lid), half);` shows the parts in their seats, in any order of the `emit` lines, also without the
  assembly (#323). A group inside a part (`union`, `fuse`) is placed by its own connectors: the first part stays, the others stand in their seats.

### Fixed

- **A fused body stays one body.** When the assembly moved one of the parts it was made from, the STEP had it torn in two, and datum said OK (#320).
- **The fit of a bought part in its pocket is right wherever the part stands in its STEP file.** A press fit that does not go in passed with "64 mm of
  clearance". A mate face that is flat gives no seat, so its fit is INDETERMINATE now; it passed before (#310).
- **A connector with both sides on the same part is an error** (E0339, #311). It did nothing.
- **A part that is made from itself and a moved copy can be seated**: `cut(lid, move(lid, …))` was refused with E0364 (#321).
- **`pocket_to_fit` goes in the middle of what a `bore_hole` has left** (#313).
- **Measures of a named group see its parts in their seats**: `volume(pair)` of a group that is moved or cut later. Groups can lie in each other up to 128
  deep; more is E0335.

## [0.46.6.0] - 2026-12-28

### Fixed

- **The bytes of a shape no longer depend on how many threads were free.** Eight equal parts gave another file with one worker than with two, so
  the geometry cache could hold two results for one design (#133).
- **A volume that two bodies share and that cannot be told exactly is told as a range that certainly holds it**, so an obligation can pass or fail
  on it instead of staying open. Two balls of triangles in nearly one place: "between 7057.27 and 7176.94 mm³" (#181, #238).
- **Two nearly equal meshes are compared in 34 s instead of more than 15 minutes** (#181), and a ring of 30,000 triangles in its exact ring in 160 s
  of CPU instead of 735 s (#238).
- **Every kernel operation ends.** The limit of work grew with the number of faces, up to an hour for bodies of thousands of faces; it stops at 3 to 10
  minutes now, about five times what the largest body tried so far needs (#129). One pair that is stopped no longer ends the check of all others.

## [0.46.5.0] - 2026-12-28

### Fixed

- **Splines of a degree above 14 are where they should be.** Their points were off by up to 0.02 mm at degree 25, and a body of 12,000 mm³ was measured
  0.19 mm³ wrong and stated as exact. Up to degree 14 nothing changes, not a bit (#162).
- **The area that a part and a FEM region share is no longer 0 where the two cross in rings that are nearly parallel.** What cannot be told is an error
  now; a part that only touches the region has the area 0 (#229).
- **The centre of mass counts a place that several solids hold once**, in any order of the solids (#105).
- **`surface_area` of a face without its seam is an error**; it said 100 mm² for 360.
- **The viewer measures the length of an ellipse right**; it was off by up to 2 %.

## [0.46.4.0] - 2026-12-28

### Added

- **`place(x);` says what a machine stands in** (a field, a base plate, a rack; #189). It is left out of the search for the order of assembly. The
  finished machine is checked against it as before, and so are the bolts that go into it.

### Changed

- **Every other bought part is an obstacle now**, also one that is attached to the ground part, that the ground part goes through, or that stands
  between two parts beside springs. They were left out without a word, so parts were led through them (#189, #190). A bought part that nothing fixes gets
  a step of its own.
- **Designs that stand in something need the new word.** Without it the order can be NO-ORDER or take longer; the message names the part and the
  line to write, `place(<name>);`.

### Fixed

- **A bolt into the place is checked against all of it**: one with a beam of the place over its head was called reachable.
- **The wire of a spring that lies wholly inside an obstacle is no longer called clear** (#233).
- **The messages about parts that keep a machine apart name the ones that are really in the way** (#201, #202).

## [0.46.3.0] - 2026-12-27

### Fixed

- **The fit of a part in a pocket is measured against every copy.** With a pattern of trays and parts, or moved copies of such a group, only the
  first pair was looked at, so a plug that stood in the wall of the next tray passed (#305).
- **A pocket that is moved and then cut is measured as it is left.** A right design failed on a wall that the cut takes away (#306).
- **`datum fusion-push --only <part>` no longer tells to delete the parts it leaves out.** Only parts that are gone from the design are named (#336).

## [0.46.2.0] - 2026-12-27

### Fixed

- **A corner where several rounds meet is right, or an error.** It could be up to 0.8 mm beside the ball, and nothing said so: of 345
  random bodies that were built seven were off, and 20 of 37 that were fused on one ground. The surface at such a corner is measured against the balls that may stand there now, and more than 0.01 mm off is
  E0430. Most of these corners are made as a piece of the ball itself (#317).
- **More rounds can be built**: rounds whose lines nearly meet, and rounds in a hollow of bodies that are fused on one ground. Of 500 random
  bodies 392 are built instead of 345, of 195 fused ones 101 instead of 37 (#317).

**Whoever exported a body with such a corner should look at the file again.**

## [0.46.1.0] - 2026-12-27

### Added

- **Parts of a machine can be moved by hand in the viewer.** Drag one with the left mouse button: everything connected to it
  follows, as far as the joints allow, and the value stands at the pointer (`hub 4.64 mm`). Let go, and datum gives the numbers to
  the parameters and builds the exact model; Esc puts the part back. Coil springs are squeezed while you drag, and what has another
  shape in the new pose, such as a string, turns pale until the build shows it. Every other mouse action is as before.
- **The sliders under Parameters move the parts at once**, where a parameter sets the position of a joint.
- **A joint that no parameter sets has a row of its own under Joints**, in the viewer only. The agent gets its value with the next
  message and is told where in the source it belongs.
- `examples/robot_arm.datum`: a robot arm with six joints, to try it on.

### Fixed

- **A pinion on a `rail_along` whose carriage also has a crank, a link and a slider closes.** It was refused with E0776.

### Changed

- The page and the server of the viewer speak a new version of their protocol: reload a page that is still open from before.

## [0.45.31.0] - 2026-12-27

### Fixed

- **`datum assembly` of machines with swept ramps takes about half the time.** Some swept bodies had no collision mesh, so the kernel cut and
  measured them each time: one machine went from 19 to 9 minutes, with the same report (#342).
- **The mounting steps of a chain are checked in the state in which they are done.** Parts and bolts on the links were checked with their link
  alone, but the steps put them onto the snapped chain. Each is now checked past the other links; where that does not work, the link is
  loaded first and then snapped on ("Take `b5` on its own"), and where neither can be shown the answer is INDETERMINATE (#191).
- **`datum robot-plan` plans what is emitted**, not the last shape of the source, and refuses a design that emits several assemblies (#326).
- **The bracket behind "INDETERMINATE" says that only the rest of the assembly orders** (#200).

## [0.45.30.0] - 2026-12-27

### Fixed

- **The viewer draws curved faces of placed parts where they are.** Long spikes shot out of parts of an imported STEP assembly, and out of some
  printed springs: the points inside of a curved face were drawn where the part would be without its place. Pictures of `datum render` come from
  the same meshes, so they are right, too (#351).
- **Whether a round wall is a bore or a pin is told rightly for such parts**, where the wall goes less than all round (#351).

## [0.45.29.0] - 2026-12-27

### Changed

- **`datum inspect` of an STL takes longer where two walls of a mesh lie in one plane**, about one file in five, because only the kernel can
  tell whether they lie back to back: the worst of 179 files went from 1.6 to 8.8 s, all together take about twice as long.

### Fixed

- **A closed part is no longer read as "open" because corners in the STL differ in the last digits.** They are joined where that closes the
  surface: up to 1e-5 mm, or 1e-6 of the largest coordinate. Everything else in the file stays as it is (#134).
- **`datum inspect` states no volume that it does not know.** Bodies in one STL that touch, overlap or lie in one another are listed one by
  one; a cube and a body on its edge were "one body of 1045 mm³". Where the material cannot be told, for example with all triangles there
  twice, it says so and why, as `datum verify` does (#210, #212, #213).
- **Whether an STL runs through itself no longer depends on the order of its triangles** (#214).
- **STL files of large parts and of very thin walls keep their digits**: the coordinates had only seven, so a wall of 0.00008 mm far out was gone
  when it was read back (#137).
- **A binary STL whose first bytes look like text is read as binary** in `datum inspect`.
- **`datum inspect` of a file with many bodies, or with many corners in nearly one place, ends in time.** 50,000 bodies were split in time that grows with
  the square of their number, and a damaged file of 1.5 MB took 3.5 GB of memory.

## [0.45.28.0] - 2026-12-27

### Fixed

- **A design gives the same answer whether its shapes were built or read back from the cache.** Two shapes made from one body shared
  its faces when they were built, and did not when they were read back, and the kernel joined them in another way. What was kept
  depended on the load of the machine, so files and proofs could change from run to run (#94).
- **A joint is not proven over material whose volume nobody knows.** With a mesh that faces inwards in the room of the fingers, `intact`
  and `free bodies` were PASS; both are INDETERMINATE now (#108).
- **A dovetail or joint on a part whose solids only touch, or run through each other, is INDETERMINATE, with the advice to weld them
  with `fuse`.** It was refused with an error that was not true (#95).
- **A joint on a very large part is not proven over a hairline.** What counts as nothing was taken from the size of the whole part, so a stem of
  0.25 mm² on a part of 700 mm passed as fused over the 3.24 mm² that it needs. It is held against the feature now, for contacts, for what a cut
  leaves and for a part that must not spin (#95, #106).
- **A disc is no longer free to spin, or held, because of a difference that is smaller than what the kernel can tell** (#106).

## [0.45.27.0] - 2026-12-27

### Fixed

- **A thin part no longer goes through a thin wall.** `datum assembly` looked at a straight way every 2 mm at most, so a sheet of
  1 mm that is shut in below a wall of 0.8 mm could be ORDERED. Between two looks it now finds where the bodies meet and
  looks there as well (#188). What cannot be cleared is INDETERMINATE.
- **Parts that stand askew find their way in.** Where nothing else gets a part out, it is tried along the faces round it, also in the
  search with turns. A plain pocket that was turned by 30 degrees was NO-ORDER (#192, #193).
- **A measurement that failed is no longer taken for a collision.** The answer is INDETERMINATE and names the two bodies (#170).

## [0.45.26.0] - 2026-12-27

### Fixed

- **`datum fusion-push` leaves a part alone when a parameter changes that the part does not read.** The fingerprint of every part had the
  values of all parameters in it, so each change made a new version of every part (#96). **The first push after this update still
  updates every part of an export with parameters once.** After that only the parts that read the changed value are updated.
- **Parameter checks that a push left out are made up for.** When a part failed, the checks (`--param-check`) were skipped, and the next
  push did not know that they were still to be done. The assembly document now names the checks that are owed, from before the first step
  until each of them has passed itself, and pushes fail until then. `--dry-run` says what is owed (#109).

## [0.45.25.0] - 2026-12-27

### Added

- **`datum optimize` varies a `Count`** (teeth, ribs, bolts) over the whole numbers of the range. Up to 56 of them are all tried, and the
  best one is exact; a longer range is searched in whole numbers and answers `best known`. A dimensionless number can be varied, too. Any
  other dimension is refused by its name (#251).

### Fixed

- **A tilted gear train is warned about (W0420) whatever follows the `emit`.** A shape after it that nobody uses took the warning away (#252).
- **`--range -30..60` works**, and so does a leading minus in the other arguments that take a number (#250).
- **An obligation on a shape written in place says what to do**: `clearance(union(a, b), c)` was only "unsupported"; the message now has the
  `let` that makes it measured (#268).
- **The CLI compiles without a kernel again** (`--no-default-features`), and CI checks it (#253).

## [0.45.24.0] - 2026-12-27

### Fixed

- **A rail in a banked groove, and a dovetail whose upper face lies nearly flush with its block, fuse.** Where two faces
  cross at a very flat angle, their crossing line lost its end at the border of a face, and the bodies were refused with E0417
  (#227).
- **A flat film between two bodies that are nearly flush is no longer lost.** Where a body leaned over another one by some hundredths
  of a degree, `fuse` could leave out what stood above it by up to 0.001 mm, without an error.

## [0.45.23.0] - 2026-12-27

### Added

- **`bolt` takes a nut or a thread insert**: `bolt(a, b, cap_screw(M3, 12), hex_nut(M3))` or `thread_insert(M3, 5.7mm)`, beside the
  washer and in any order. It is in the parts list and in the mounting step, and the length of the bolt is measured
  with it (#204).
- **Warning W0560 for a bolt that hardly holds**: nothing that is modelled holds it (its hole is wider than its thread, and no
  nut or insert is stated, #204), or less than its diameter is in the thread (#219). It changes no exit code; equal bolts
  are told once.

### Fixed

- **`datum assembly` refuses a bolt that cannot hold**, and says why: its head falls through every opening of the upper part
  (#256), its shank does not get through both parts (#300, also where no holes are modelled), it meets a ledge or the floor
  of its hole before its head is down (#257), another part covers its head, or less than one turn is in the thread (#219).
  All of them were ORDERED. Where a bolt could go into several holes, its nut or insert has to hold at each of them.
- **The length that a message recommends is one that can be bought and that holds.** It was a plain subtraction ("14.5 mm long
  at least"). Where no length helps, because the hole is too shallow, the message says so.
- **The head of a bolt without a locator is drawn where the bolt goes in**, not inside a lid that has a hole. The STEP, the
  collision check and the FEM take the same place (#259).

## [0.45.22.0] - 2026-12-27

### Fixed

- **A connector seats the part it names, wherever that stands in the assembly.** With a moved copy, a pattern or a jig that was
  cut with the part listed before it, the connector took that one: the STEP and the print files had the wrong part in the
  seat, and datum said OK. The order of the members no longer decides anything (#262).
- **A connector that cannot do what it says is an error, and the message says what to write.** Until now it was dropped without
  a word, and `datum assembly` could say "no collisions" of parts inside each other. E0336: two members are meant in the same
  way. E0337: a connector on a `union` in an assembly would have to move a group (#263). E0338: the parts are moved, cut or
  fused as one group, as in `emit move(union(base, lid), …)` or a section view, and would stay where they were built;
  or nothing joins them to the first part (#267). Where all parts stand in their seats already, nothing changes.
- **`pocket_to_fit` cuts the pocket in the middle of its base**, also when the base is moved, turned, drilled or no box. It was
  cut at the origin, and the fit gate passed with "957 mm" of clearance (#265). The gate also passed falsely where a
  connector places the pocket or where the bought part is moved in the source. A pocket that removes nothing is E0456, and
  so is one that cuts its base in pieces.

**Whoever exported a design of one of these kinds should look at the files again.**

## [0.45.21.0] - 2026-12-27

### Fixed

- **A round whose surface lies more than 0.01 mm beside the rolling ball, or that sticks out over the next face at its end, is
  refused (E0430)** with the place, instead of giving a wrong body. Of 2000 random round ends 32 were built wrong without an
  error, by up to 1.6 mm; now none is (#282).
- **A plain `fillet()` that is refused says why and where**, as `fillet_in` does, not only that the radius is likely too large.

## [0.45.20.0] - 2026-12-27

### Fixed

- **`attach` takes a group that is marked `reference(…)` as a whole again.** v0.45.18.0 and v0.45.19.0 refused a right design with
  E0782 when the reference was a `union`.

## [0.45.19.0] - 2026-12-27

### Fixed

- **A fine mesh is no longer refused by the limit of work.** An STL or a check with a small `--deflection` could end with E0519,
  although the mesh was only large. A body may have 10 million triangles now. One that needs more, or more than some 2 million on
  one face, ends with E0519, which names the deflection (#290).
- Meshes of large faces take a third less memory, those of a long cone two thirds of the computing time. The triangles are the
  same.

## [0.45.18.0] - 2026-12-27

### Fixed

- **An obligation is measured on what is emitted, and on nothing else.** `clearance`, `interference`, `volume`, `mass` and
  `weight` took a shape that no deliverable holds (a copy that was moved and never emitted, the blank before a cut), or
  one where it stood before a connector moved its part, and could pass on it. Now one place in the program says for each
  deliverable which pieces of an operand it holds and where they stand, and only those are measured. Holes and pieces of a
  part are measured as before, and so are slices and regions that are cut out of an emitted part only to ask something
  about them, where that part is emitted whole and stands where it was built. Of a blank only what is sure is told:
  `clearance(blank, b) >= 5mm` can pass, because a cut only takes away. Everything else is INDETERMINATE, and the report
  names what to ask for instead (#145, #146).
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
  a `reference(…)` in it is measured without it and with it, and is decided where both say the same (#176, #177).
- **A pocket and the part it is made for** are measured where the deliverable has them. A plug that the design itself puts
  into the wall of its tray passed in some designs with connectors or a moved pocket.
- **`weight(part) >= x` fails** where not even the solid part is as heavy as that (#102).

### Changed

- Some obligations that passed or failed before are INDETERMINATE now (exit 3), because they name a shape that is not
  emitted. The report says which shape to name.

## [0.45.17.0] - 2026-12-27

### Fixed

- **A bolt without a locator is only ordered when no other place for it would fail.** Only round holes counted as places. A
  square hole, a slot, a window or a hole in an STL part, where the bolt is too short or falls into a wide bore, was not
  looked at, and `datum assembly` said ORDERED. Openings of every shape are places now (#187, #215), also where the kernel
  cannot measure or mesh a piece (#216, #221). Before a bolt is ordered, a second step that uses nothing of the search
  goes over the whole plane and shows that no place was missed; before one is told to be too short, too. Where that cannot
  be shown the result is INDETERMINATE, and the report says why.

### Changed

- Adjustable brackets, crossing slots, square holes and lids with many vents are ordered now where they were INDETERMINATE.
- Some bolts that were ordered are INDETERMINATE now, because another place may exist that does not hold them. State where
  the hole is with a locator.
- Bolts through countersunk holes without a thread take up to three times the time in `datum assembly`.

## [0.45.16.0] - 2026-12-27

### Fixed

- **A boolean with a loft no longer ends in "where two faces cross is not known"** where a flat face meets a wall of the loft. The
  search for the crossing line cut the flat face into ever thinner strips, for a number that was only rounding, until it gave
  up.
- **The error for a join with a group that holds an imported mesh beside a solid counts that group**: "1 of the 2 bodies", not
  "0 of the 2" (E0446).

## [0.45.15.1] - 2026-12-27

### Fixed

- **A body gets its STL where a hole of a face touches the outline of the face in a point.** Two rings that cross, the middle of
  one as high as the top of the other, ended with E0519 after more than a minute of work, although `datum inspect` built the
  body (#281).

## [0.45.15.0] - 2026-12-27

### Added

- **`--brief`** on `check`, `build`, `verify`, `assembly` and `export`: datum's own checks that passed are counted instead of listed,
  and the assembly and mounting instructions are left out. Failures, whatever could not be measured, warnings and the design's own
  requirements with their measured values stay.
- **`--json`** on the same commands: JSON Lines, one object per diagnostic, check or line, the last one with the exit code.
- **`datum help <name>`**: the passages of the manuals about one builtin, error code or section (`datum help compression_spring`, `E0422`,
  `9.6`), out of the program itself. `datum help quickstart` and `datum help mechanisms` print two new short guides.
- `docs/QUICKSTART.md` and `docs/MECHANISMS.md`: what an agent needs to write a part or a machine, instead of the long manuals.

### Changed

- **Diagnostics are drawn only for a person at a terminal.** In a pipe, a log or CI, and where an agent runs the command, the same facts come
  as plain lines: the message, `at file:line:column-column` and the source line. It is found out, there is nothing to set. The viewer's tools
  give an agent the plain text too. **A script that reads the box drawing from a pipe has to read the `at` line now**; the first line,
  `[E0422] Error: …`, is as it was.
- `AGENTS.md` is a short entry (6 KB instead of 170). The rest is in `docs/CLI.md`, `docs/COMPILER.md`, `docs/VIEWER_AGENT.md` and
  `docs/FILING_ISSUES.md`.

### Fixed

- **`NO_COLOR` works.** It changed nothing before.
- `drop_in`, `thread_from` and `reference` have their signature in the language reference.

## [0.45.12.0] - 2026-12-27

### Fixed

- **A round whose end can only be closed with a surface more than 0.01 mm beside the rolling ball is refused (E0430)** with the
  place, instead of giving a wrong body (#282, in part).

## [0.45.11.0] - 2026-12-27

### Fixed

- **`interference` finds solids that lie in each other also after something was cut from their group.** Since v0.45.0.0 a `cut` or
  an `intersect` of a `union` or a pattern welded those of its solids that overlap into one body, so the check passed with
  0 mm³. **Whoever checked such a group with v0.45.0.0 to v0.45.10.0 should run `datum verify` again.** Each solid of a group is
  cut by itself now and stays a body of its own, as the language says.

## [0.45.10.1] - 2026-12-27

### Added

- **Forms for bugs and features on GitHub.** A bug needs a small, complete source that shows it, the exact command and output,
  what should come out, and the version. `AGENTS.md` ("Filing an issue") has the same for agents, which never see the forms.
- **Labels for issues**: area, kind and priority (`.github/issue-labels.json`). Agents set them when they file. An issue that
  comes without is sorted by Claude Sonnet, which has no tools and can only pick from the list.

### Fixed

- **`datum --version` prints the version** instead of `0.0.0`. The viewer's server, `datum mcp` and `datum fusion-push` name
  themselves with it too.

## [0.45.10.0] - 2026-12-26

### Fixed

- **A round that runs into a hole or a hollow beside the edge is refused (E0430, E0436)**, and the message says where. It gave
  a wrong body without an error, with OpenCASCADE too. Make the radius smaller, or cut the hole after the round.
- **A round that ends on a cut face follows the rolling ball up to that face** in more cases. It could be up to 0.85 mm off
  there without an error (#282, in part).

## [0.45.9.0] - 2026-12-26

### Fixed

- **A cylinder that touches a chamfered box along a line can be fused with it**, and so can other bodies that touch along a line
  that ends inside both faces. The kernel took them for one shell and refused the result (E0417).
- **No operation of the kernel writes into a body that other threads may read.** Four places did, each time with the number that
  was there already. Debug builds, and so all tests, check every body for it now.

## [0.45.8.0] - 2026-12-26

### Changed

- **Rounds follow the ball that rolls between the two faces.** On cones, cylinders and balls the kernel, like OpenCASCADE, had
  taken a circle straight across the edge, which is not that ball: random test bodies were 0.02 to 0.2 mm off in the middle,
  and some corners by several millimetres. Nearly all are within 0.00001 mm now, and a corner of three rounds is a part of
  a ball. Rounded parts with such faces change a little in shape and volume; rounds between flat faces stay as they were.

### Fixed

- A round whose faces do not meet is no longer given back: the better of two ways is taken, and a body that cannot be meshed
  is refused (E0430).

## [0.45.7.0] - 2026-12-26

### Fixed

- **A loft from a U, a hook or a similar outline to a turned or scaled copy with more points** joins the corners that belong
  together. The walls could run askew without an error, with OpenCASCADE too: 11 % of the volume of a U was missing.

## [0.45.6.0] - 2026-12-26

### Fixed

- **A bore that meets the wall of a hole exactly on the seam of that wall** is cut rightly. Such a plate with a tapped hole and a
  cross bore was refused with E0417, and in some places of the bore a damaged solid came out without an error (5 of 56
  holes from M3 to M12). OpenCASCADE has the same fault.

## [0.45.5.0] - 2026-12-26

### Fixed

- **Two rings that cross can be fused**, and **a ring can be cut out of a disc of which it reaches the bottom exactly.** Both
  were refused with E0417, with OpenCASCADE as well.
- **A boolean with a `union` of solids that only touch** is no longer refused now and then.
- **The STL and 3MF of a part that touches itself** along a circle or a line are closed. Where the mesh cannot be closed,
  `build` ends with E0518 instead of writing a file with holes.
- An error of the kernel in `mirror` has a code now (E0443).

## [0.45.4.0] - 2026-12-26

### Added

- **Lofts between sections with different numbers of corners also work where an outline cannot be seen whole from its centre**
  (an L, a star, a hook), and where two corners lie close together. OpenCASCADE gives no loft there. Corners are paired first,
  and a corner without a partner gets its place in proportion between two pairs, so every corner stays a corner. What was
  built before stays as it was.

## [0.45.3.0] - 2026-12-26

### Fixed

- **A loft whose walls run through each other, fold over or turn inside out is refused (E0443)**, and the message says
  between which sections and at which height. It was built before, with a wrong volume and without a word; OpenCASCADE
  does the same. Lofts that were built before may be refused now: turn the sections less, or put sections between them.
- A helical gear whose layers would turn by half a turn from one to the next is refused.

## [0.45.2.0] - 2026-12-26

### Fixed

- **`clearance` and `interference` of a part with many seats** (100 ring grooves in one plate) are told again, in under a second.
  With the new kernel they had ended INDETERMINATE.
- **An imported mesh with a wall without thickness** (a hole that is closed by a face lying on the outside of the body) is
  measured and cut rightly. A box that came through such a wall was INDETERMINATE, and one that filled the hole exactly
  shared 48 mm³ with the body, without a word, where nothing is shared.
- **`fuse`, `cut` or `intersect` with a surface that is no solid**, as an imported STL can be, ends with E0446 and says so. It
  had no code before.

## [0.45.1.0] - 2026-12-26

### Changed

- **Large machines take about half the memory.** `datum verify` of a machine of 228 parts takes 9.6 GB instead of 21 GB,
  `datum assembly` of it 5.3 GB instead of 11.8 GB, and both are a little quicker.
- **`datum draw` computes the views of a sheet side by side**, and passes over edges that a face cannot hide: the sheet of a
  machine of 229 parts takes 4 minutes instead of 13. The files are the same.

### Fixed

- **Bodies that touch or cross are exactly 0 mm apart.** The kernel in Rust answered some 1e-14 mm, and the search for a way
  out of an assembly asked twelve times as many questions for it. A gap of 1e-9 mm is no longer taken for a touch.

## [0.45.0.0] - 2026-12-26

### Changed

- **datum's geometry kernel is in Rust now**: `crates/kernel`, a port of OpenCASCADE 8.0.2 with our own repairs. Nothing of
  OpenCASCADE has to be installed any more, and no C++ is compiled. Designs take about half the computing time. The first
  build of datum takes longer, because the kernel is compiled with it.
- **Designs that OpenCASCADE got wrong build now**: of 2,500 generated designs, 67 that ended with E0417 ("wrong solid") are
  built, and none that OpenCASCADE builds right is refused. Bounding boxes and the clearances between them are tight,
  and the corners of three rounds between flat sides are exact.
- **The numbers of a design can differ in the last digits**, a body can have fewer faces (what lies in one plane is one
  face; touching solids of a union become one), and STL files have other triangles.
- **New refusals**: E0519 for an operation that does not come to an end; E0430/E0433 for a round or chamfer larger than the
  surface beside it allows, where OpenCASCADE gave a damaged body; a helix of more than 10,000 turns.

### Added

- **`cargo build --release -p datum-cli --features opencascade`** builds datum over an installed OpenCASCADE (7.9 or newer)
  as before. It is there for comparison, and will be removed.

### Internal

- CI needs no OpenCASCADE for its tests. Only `lint` installs it, to compile the C++ side. The compiled kernel is kept in
  the cache as long as no file of `crates/kernel` changes.
- The kernel is under the LGPL 2.1 with the Open CASCADE exception; the rest of datum stays under the MIT licence.

## [0.44.3.0] - 2026-12-26

### Fixed

- **A sweep along an arc whose section reaches across the axis of the arc is refused (E0443).** It gave a body that goes
  through itself, called it valid, and counted a part of its volume as negative. A section that only touches the axis is
  swept as before.
- **A loft that goes through itself so that its volume comes out negative is refused (E0443).** Its volume counted as 0.

### Internal

- **All tests of datum pass on the Rust kernel** (feature `rust-kernel`, still off by default). The kernel now looks for every
  place where two faces cross and says so when it cannot tell. OpenCASCADE loses some of these places without a word.

## [0.44.2.0] - 2026-12-25

### Fixed

- **The simulation of a printed screw meshes a plain cylinder in place of the thread.** The crests of the thread had left
  their edges on that cylinder, and the mesh followed a helix that was no longer there. Results of such joints change a
  little.
- **A leaf spring whose host is not one valid solid is refused with E0845**, which says so. The leaf was measured wrongly
  before.

### Internal

- **datum can be built on the Rust kernel**: `cargo build -p datum-cli --features rust-kernel`. No OpenCASCADE is needed
  then. It is off by default, because some booleans still come out wrong or are refused;
  `docs/design/rust-backend.md` names the tests that fail.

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
