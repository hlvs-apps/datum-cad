# Fusion 360 target — proven TypeScript recipes (Phase 0 spike)

For the agent who implements the Rust → Fusion TypeScript writer. Every recipe here was
RUN against real Fusion (cloud/headless, Fusion MCP `MCP.ExecuteTypeScript`, engine build
**2706.1.14** = `Latest`, plus **2705.1.5** for the import check), and measured. The
runnable scripts are in [`fusion/spike/`](fusion/spike/) — one standalone script per
feature kind; copy from them, do not re-derive. Each script creates its own document,
builds, MEASURES, changes user parameters, recomputes and measures again; its
`adsk.result` JSON is the proof.

The writer is implemented: `crates/datum-param/src/targets/fusion/` (the neutral model it
reads and the writer's acceptance results: [`MODEL.md`](MODEL.md)).

| Script | Proves |
| --- | --- |
| `01-parameters.ts` | user parameters, expressions, the function table, units, names, `createByString` vs `createByReal` |
| `02-sketches.ts` | sketches on XY / offset / angled planes, lines, 3-point arc, circle, dimensions = expressions, polygon with expression vertices, negative dimensions |
| `03-extrude-revolve-sweep-loft.ts` | extrude new/join/cut/intersect, revolve by angle, sweep along an arc and along a 3D fitted spline, loft |
| `04-primitives.ts` | box / cylinder / cone / point cone / sphere as sketch + extrude / revolve |
| `05-fillet-chamfer.ts` | fillet / chamfer on edges picked by geometric key, all-edges fillet, fillet on cut-born edges, recompute |
| `06-shell.ts` | shell with open faces picked by face key |
| `07-combine-move-mirror.ts` | combine cut/join/intersect, move (translate, rotate about Z, rotate about an arbitrary direction, free move), mirror + remove |
| `08-patterns.ts` | rectangular / circular body patterns and a circular FEATURE pattern, counts and spacing as expressions |
| `09-holes.ts` | hole feature: simple blind (flat bottom), counterbore through all, countersink |
| `10-components-joints.ts` | components, occurrences, transforms, rigid + revolute joints with expression offset/angle |
| `15-joint-origins.ts` | joint origins with EXPRESSION offsets, the joint conventions the writer's joints rely on (frames coincide, angle / offset sense, offsets in the origin's own axes, axis entities, flips), revolute / slider values and limits, a joint between nested occurrences (§6.1) |
| `11-frozen-body.ts` | frozen geometry: exact B-rep built in the script (`BRepBodyDefinition`) in a base feature, mesh body; file import status |
| `12-roundtrip.ts` + `probe.datum` | the acceptance round trip against datum (item 12) |
| `14-profile-extras.ts` | `fillet_profile`, `offset_profile`, `regular_profile`, coil probe |
| `frozen.datum` | the tiny STEP source used for the import checks |
| `crates/datum-occt/tests/fusion_frozen_acceptance.rs` | (`#[ignore]`, `DATUM_FUSION_OUT=<dir>`) the frozen-body acceptance scripts of §7.1 and datum's own STEPs of the same bodies |

## 1. Status per feature kind

| datum construct | Fusion recipe | Status |
| --- | --- | --- |
| named `Length`/`Angle`/`Count`/`Dimensionless` arguments | `userParameters.add(name, createByString(expr), unit, comment)` | **works** (names: §3.3) |
| derived defaults (`a = b * 2 + 3mm`) | expression user parameter | **works**, dependents follow |
| `box` | rectangle sketch on XY + extrude | **works**, exact |
| `cylinder` | circle on XY + extrude | **works**, exact |
| `cone` (frustum and point-tipped) | half-section on XZ + revolve 360° | **works**, exact |
| `sphere` | half disc on XZ + revolve 360° | **works**, exact |
| `extrude(profile, h, z)` | sketch + `extrudeFeatures` | **works** |
| `revolve(profile, angle[, offset])` / `revolve(w, h, angle, axis)` | sketch on XZ + `revolveFeatures` about `zConstructionAxis` | **works** |
| `sweep(profile, arc_path)` | path sketch + profile on `setByDistanceOnPath` plane + `sweepFeatures` | **works** |
| `sweep(profile, point_path)` | 3D `sketchFittedSplines` path | **works** in the spike (spline through the points; not expression-driven); the writer **freezes** every point-path sweep (also along a `sub_path`, e.g. `rack_along`'s band): the fitted spline is another curve than datum's (§13.1) |
| `sweep(profile, segment_path)` | one path sketch of lines and three-point arcs per planar run (level or vertical), the path through its whole chain (`createPath` of the collection, in order), the profile on the YZ plane; each run turned about Z and moved into place, then one combine join ([MODEL.md §7.2](MODEL.md)) | parametric without transitions: **verified by kernel replay, not yet run in Fusion**; a path with a transition **freezes** (§13.1) |
| `sweep(…, helix_path)` | the profile on XZ (the helix's axial section) swept along the helix as fixed NURBS curves (one per half turn, degree-9 Bézier pieces of the exact helix) with a GUIDE RAIL (a helix through the profile's box centre), `PerpendicularOrientationType` | **works for a printed thread's groove** (a 10-turn M6 groove 113.40553877 mm³ vs Pappus 113.40553869, area to 1e-11); every other helix sweep **freezes**: a large, steep section comes out WRONG (the funnel ramp, 11.6 × 21 mm at 76 mm pitch: 9120 vs 13469 mm³; measured 2026-12-02). A rail through a profile vertex fails (`ASM_SWEEP_INTERNAL_ERROR`); `coilFeatures.createInput` makes circle / square / triangle sections only. The helix is fixed at export (its radius, pitch and turns do not follow) |
| `loft([profiles], h, z)` | profiles on offset planes + `loftFeatures` | **works**; polygon sections whose vertices lie at different fractions of their outlines **freeze** (Fusion lofts by arc length, datum vertex to vertex, §13.1) |
| `ellipse_profile(w,h)` | pinned center, axis-aligned major-axis construction line, two driving radius dimensions; equal diameters give a circle | live revolve and parameter update verified on Fusion 2707.1.7; extrude, revolve, arc sweep and ordinary loft verified by kernel replay |
| a sketch of several filled areas | one extrude of all of them, found by `areasOf` (§4.3) | **works**, exact |
| `extrude(text_profile(…), h)` | the letters drawn as they are at export, without dimensions, in one or more sketches (§4.3) | **works**, exact; place and depth parametric, the letters not (`W0910`); a font file's letters **freeze** |
| `rect/circle/polygon_profile` | sketch lines/circles pinned by dimensions | **works** (pinning recipe §4.2 — with the perturbation caveat) |
| `regular_profile(n, af)` | `addScribedPolygon` + construction circle Ø `af` | **works**, `n` fixed at export (not a parameter) |
| `rounded_rect_profile` / `fillet_profile` | sketch `addFillet` + radial dimension | **works** |
| `offset_profile` | `sketch.offset` + its auto dimension, source → construction | **works** |
| `cut` / `fuse` / `intersect` | `combineFeatures` (or an extrude with Cut/Join/Intersect operation); the result is EVERY body the feature leaves (a join of bodies that do not touch is several bodies, §11 item 15) | **works** |
| `union` | separate bodies (NewBody); a union / pattern / disjoint fuse used as a tool or moved acts as all its bodies | **works** |
| `move` | `moveFeatures` `defineAsTranslateXYZ` with expressions | **works**, parametric |
| `rotate(s, ax, ay, az, a)` | `defineAsRotate(axis, expr)`; arbitrary axis = construction axis through origin + a SKETCH point; in a component other than the root the axis must be the proxy of an occurrence of it (`createForAssemblyContext`), else `Invalid entity` (measured 2026-12-01; the turn still acts in the component's frame) | **works**, angle parametric (axis direction fixed) |
| `mirror(s, nx, ny, nz)` | `mirrorFeatures` + `removeFeatures` on the source | **works-with-caveat**: proven on the origin planes; another normal needs a construction plane through the origin (e.g. `setByThreePoints` on sketch points — untested) |
| `fillet` (all edges) | all `body.edges` into one constant-radius edge set | **works** |
| `fillet_edges` / `chamfer_edges` / `fillet_in` / `chamfer_in` / `edge_between` | edges picked by geometric key (§5) | **works**, survives recompute |
| `shell(s, faces, t)` | `shellFeatures` with faces picked by key | **works** |
| `bore_hole` / through holes | `holeFeatures` at a pinned sketch point | **works** (`tipAngle = 180 deg` for flat bottoms) |
| `linear_pattern` / `circular_pattern` | `rectangularPatternFeatures` / `circularPatternFeatures` on bodies | **works-with-caveat** (rect pattern needs an explicit direction two) |
| `assembly` + connectors | components + occurrences + joints on joint origins (rigid / revolute / slider / cylindrical / planar / ball) | **works** — the writer's joints (§6.1, `docs/targets/JOINTS.md`): poses follow the parameters, limits from datum's ranges |
| `printed_thread*` | its own IR: a groove swept along the exact helix (above), cut / fused by Fusion | **works** — within the 1e-4 mm surface tolerance of the check (§12, §13.1) |
| `spur_gear`, `helical_gear`, `import_geometry` | — | **freeze** (§7) |
| installed springs (LANGUAGE.md §9.6), a host with an integral printed leaf, a living hinge | — | **freeze** at the solved working pose; the free parameters are held at their export values (§13.1) |
| frozen geometry | exact `BRepBodyDefinition` in a `BaseFeature` (`datum-param` `targets::fusion::brep`) | **works** for every surface kind datum builds — plane, cylinder, cone, sphere, torus, NURBS — round trip exact (§7.1); STEP file import: **not possible on 2706** (§7) |

An ellipse binds its full X and Y diameters to the corresponding major and minor
radius dimensions divided by two. The generated parameter script checks the axis
ordering before assigning edited values. Re-export at values that interchange the
axes or transition between a circle and an ellipse.
[Ellipse creation](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_SketchEllipses_add.htm),
[major-axis construction line](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_SketchEllipse_majorAxisLine.htm),
[driving radius dimensions](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_SketchDimensions.htm).

## 2. The script contract (MCP.ExecuteTypeScript, inline)

- **No top-level `import`/`export`, no top-level `await`** (compile error: "not a module").
  `adsk` is ambient. Types: `type Design = import('@adsk/fusion').adsk.fusion.Design;`.
- Wrap the work in `function run() { … } run();`. Return data with
  `adsk.result = JSON.stringify(...)` and progress with `adsk.log(...)` — the capture
  is a TEXTUAL rewrite of exactly those spellings (no aliasing).
- **`const` enums cannot be aliased**: `const OP = adsk.fusion.FeatureOperations;` is a
  compile error. Write `adsk.fusion.FeatureOperations.CutFeatureOperation` in full
  (enum MEMBER values may be stored: `const H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation;`).
- Out-parameters come back as tuples: `const [ok, s, e] = edge.evaluator.getParameterExtents();`.
- Start every script with `app.documents.add(FusionDesignDocumentType)` and
  `design.designType = adsk.fusion.DesignTypes.ParametricDesignType` (the default
  in the cloud session is already parametric, `designType == 1`).
- **Never touch `fs`.** The runtime exposes a global `fs` with only `fs.promises`; ANY
  call (`writeFile` to `/tmp` or `.`) hung the engine — "Fusion crashed or hangs", the
  session went to `error` (reproduced twice; relaunch ≈ 1–2 min). There is no `require`.
  A script is a pure, synchronous API program — which also matches datum's sandbox
  stance.
- Construction geometry from fixed coordinates is **direct-modeling only** ("Environment
  is not supported" in a parametric design): `constructionAxes … setByLine(InfiniteLine3D)`,
  `constructionPoints … setByPoint(Point3D)`. Use a SKETCH point/line instead (sketch
  points may have any z: a sketch on XY accepts `Point3D(x, y, z)`).
- After a body goes through `baseFeature.startEdit() / bRepBodies.add / finishEdit()`
  the returned `BRepBody` is STALE (a later Combine fails
  `ALL_TOOL_BODY_REFERENCE_LOST`): re-read `baseFeature.bodies` after `finishEdit()`.
- Check health after `design.computeAll()`: every `design.timeline.item(i).healthState`
  must be `HealthyFeatureHealthState`; warnings do not throw (a fractional pattern count
  only WARNS and rounds). `12-roundtrip.ts` `checkHealth` throws with the item name.
- Calls that outlive ~40 s come back `status='working'` + `callId` → collect with
  `fusion_call_result`, never re-send.

## 3. Parameters, units, expressions

### 3.1 Units

- API internal units: **length cm, angle rad** (volume cm³, area cm², force
  kg·cm/s² = 0.01 N, stress → `30 MPa` evaluates to 300000). `Point3D`, `value`,
  `radius`, `BRepBody.volume`, physical properties: all internal. Multiply by 10 / 100 /
  1000 for mm / mm² / mm³. The design's display unit is `mm`.
- `ValueInput.createByString('…')` — the expression is kept **verbatim, full
  precision** (`12.345678901234567 mm` → `12.345678901234569 mm`, value exact). A bare
  number takes the PARAMETER's unit (`'4'` with unit `mm` → `4 mm`; `'w * 2 + 3'` →
  `w * 2 + 3 mm`; in an angle context bare numbers are DEGREES).
- `ValueInput.createByReal(x)` — `x` is internal (cm/rad) and the stored expression
  AND value are **rounded to display precision**: `createByReal(1/3)` → `3.3333333 mm`,
  value `0.33333333000000004`; `param.value = x` rounds the same way.
  **The writer emits `createByString` only**, with a unit on every literal.
- Trig functions take an ANGLE: a unitless argument is read as **degrees**
  (`sin(30)` → `sin(30 deg)`, `cos(PI / 3)` → `cos((PI / 3) * 1 deg)`). datum works in
  rad: emit `sin(x * 1 rad)` for a bare number, or keep the argument angle-typed.
- `Length * Angle` is a unit error (`w * lean` invalid); arc lengths need
  `w * lean / 1 rad`. `lean / 1 rad` / `lean / 1 deg` give unitless numbers.
- `floor/ceil/round` of a LENGTH work on the internal cm value (`floor(40 mm)` = 4 cm =
  40 mm, but `floor(42 mm)` = 4 cm): emit `floor(x / 1 mm) * 1 mm`.
- `asin(1 mm)` is ACCEPTED (uses the cm number 0.1): the writer must only pass
  dimensionless arguments to `asin/acos/atan`.

### 3.2 Expression support (measured, `01-parameters.ts`)

Argument separator is **`;`**, never `,`.

| Expression | Result |
| --- | --- |
| `sin cos tan` | yes (angle argument) |
| `asin acos atan` | yes, return an angle |
| `atan2(y; x)` | **no** (invalid) → `if(x > 0 mm; atan(y / x); if(x < 0 mm; atan(y / x) + 180 deg; 90 deg))` was validated (correct mod 360°); datum's (−180°, 180°] range needs a `y` sign branch inside — same constructs, not run separately |
| `sqrt` | yes; `sqrt(w * w)` with unit mm ok, `sqrt(w)` invalid |
| `abs` | yes |
| `min(a; b)` / `max(a; b)` | yes, **2 arguments only** (nest for more), same dimension |
| `floor ceil round` | yes (`round(2.5)` = 3); see the cm caveat |
| `hypot` | **no** → `sqrt(a * a + b * b)` |
| `PI` | yes; `pi` **no** |
| `E`, `exp`, `ln`, `log` (base 10), `pow(a; b)`, `a ^ b` | yes |
| `sign` | **broken**: `sign(-2)` = 0 — never emit |
| `%` | modulo, yes (`mod` no) |
| `if(cond; a; b)` with `> >= < <= ==` | yes (`?:`, `iff` no) |
| unit mixing | `in + mm` ok, `deg + rad` ok, `mm + deg` invalid, `mm * mm` needs unit `mm^2` |
| `1e-9 mm`, `1.5e-1 mm` | yes (rewritten `1E-09 mm`) |
| `um` | **no** — `micron` yes |
| `w * tan(90 deg)` | evaluates to 6.5e16 (no error) |
| `w / 0`, `sqrt(-1)` | invalid |

**Silent zero:** for a UNITLESS parameter (`units ''`) an invalid expression (`pi`,
`hypot(…)`, `sqrt(-1)`, `sin(1 mm)`, `?:`) is ACCEPTED with value 0 — no error. Length/
angle parameters throw `Invalid expression`. The writer validates every expression with
`design.unitsManager.isValidExpression(expr, unit)` before `add` (done in
`12-roundtrip.ts` `param`).

**`isValidExpression` rejects a BARE unitless parameter** (found by the writer's
bolt-circle acceptance run, 2706): with a user parameter `n = 5` (unit `''`),
`isValidExpression('n', '')` is `false` while `evaluateExpression('n', '')` is `5` and
`'n * 1'`, `'5 * n'` are valid. Invalid unitless text (`pi`, `sqrt(-1)`, an unknown
name) makes `evaluateExpression` throw. So a unitless expression is valid when
`isValidExpression` says so OR `evaluateExpression` does not throw — the writer's `X()`
(`crates/datum-param/src/targets/fusion/prelude.rs`).

### 3.3 Parameter names

Rejected with `param name is not valid` (from `01-parameters.ts`): unit names and
symbols (`c f g l m r s A C F H J K N R S T V W pl cd in ft yd mi mil nm mm cm km dm
rad deg grad min hr kg Pa psi bar atm kN MPa GPa J ml gal pt qt dl`), functions and
constants (`cos sin tan sqrt abs floor ceil round PI E if`), `and or not`, and dotted
names. Accepted: `w d h t x y z n a b ch fr px pd pw dd hole_d pocket_depth w_2 _x r_
true false sec rev hz` and non-ASCII. The unit table is Fusion's, so the writer must not
hard-code it: **resolve names at run time** — try the datum name, on `param name is not
valid` retry `name_`, `name__` — and build every expression from a lookup `N('<datum
name>')` (`12-roundtrip.ts`: datum `r` became `r_`). The datum name is the parameter's
`datum` / `name` ATTRIBUTE (§3.4); the comment is for people.

A driver change re-evaluates dependents at once (`w` 40 → 50 mm: `dd = w * 2 + 3 mm`
8.3 → 10.3 cm). Dimension parameters created by features are model parameters
(`d8`, `d9`, …) whose `.expression` the writer sets to user-parameter expressions.

### 3.4 Parameter comments: the description (built 2026-12-04)

Someone who has only the Fusion document sees a user parameter's name, value and COMMENT. Every
user parameter datum writes — in the PARAMETERS document, as each part document's local
`<name>` (its derived `<name>_Ref` shows the parameters document's comment), in a single-document
export — carries one comment line (`targets::fusion::describe`):

```text
<the author's description> → <the documents it changes> [<its range>]
Dicke der Schalbretter (radial, innen am Turm) – … → 1-BS-A-2001_Unterjoch, 3-BS-A-2003_Bodenplatte, … (+12)
```

- the DESCRIPTION is the parameter's `///` doc comment (LANGUAGE.md §1.1), verbatim — the
  author's words in the author's language; without one, the datum name (`c.tb`, with its context's
  description in parentheses when it has one) and `W0960` at export;
- `→` the documents it changes: every part whose features or joint origins read it (directly or
  through a derived parameter), in component order, then the assembly when it moves an occurrence
  or a joint; cut to 240 characters with `… (+n)` (never the description: at least the first
  document is named); `→ –` when it changes none of them — everything it drives is held at its
  value at export (`W0962`: the Verschalung's `hub`, whose lift poses are solved, not
  expressions);
- `[…]` the constant range datum's conditions give it: `[2 mm … 5 mm]`, an excluded end `> 0 mm`,
  one side `[≥ 0 mm]`; then datum's own note (` · computed in fn main: …`) when there is one.

datum adds symbols and names only — no words of its own, so no language of its own. Line breaks
and tabs of the description become spaces.

**Measured** (2026-12-04, `Latest`, a scratch folder of the project, deleted afterwards):
`userParameters.add(…, comment)` and `comment = …` keep 20 000 characters (no limit found); 4 070
characters, umlauts (`äöüßÄÖÜ`), `– → … ≤ ≥ ± ° × · µ`, quotes, `; # & < >` and an emoji survive save
and reopen unchanged; `\n` and `\t` are stored raw (datum writes one line). A derived `<name>_Ref`
copies the source's comment (read-only: `parameter is read only`) and shows a changed one after
`updateAllReferences()` of the part — a part's local `<name>` does not (the update sets it, §14.2).
A comment-only change marks the document modified (`save` makes a version). The limit that
matters is the dialog's single comment column: datum keeps the comment to about 240 characters and
a description over 160 is `W0961`.

**Recognised by an attribute, not the comment.** Each user parameter carries `datum` / `name` =
its datum name (`UserParameter.attributes`, measured: kept through save and reopen; a derived
parameter has none of its own). Every script that looks a parameter up — a later stage of a split
build, a resumed or edited rebuild, the parameters script `<design>.fusion.params.ts`, the
parameter check's `set`, the incremental updates — reads it with `datumName(p)`: the attribute,
else the `datum: <name>` comment an export before descriptions wrote (so documents pushed before
are found, and stamped on their next update).

## 4. Sketches

### 4.1 Planes and the sketch frame

- `root.xYConstructionPlane` — sketch x/y = model X/Y.
- `root.xZConstructionPlane` — **sketch +y = model −Z** (`sketch.transform` rows
  `[1,0,0,0] [0,0,1,0] [0,-1,0,0]`): a revolve profile at height h is drawn at sketch
  y = −h, and a path drawn at sketch y > 0 goes to model z < 0.
- Offset plane: `constructionPlanes.createInput().setByOffset(root.xYConstructionPlane,
  createByString('off * 2'))` — parametric.
- Angled plane: `setByAngle(root.xConstructionAxis, createByString('ang'),
  root.xYConstructionPlane)` — rotation about +X, normal (0, −sin a, cos a).
- Plane normal to a path start: `setByDistanceOnPath(path, createByString('0'))`
  (proportional 0…1).
- Sketch on a construction plane, not on a face: faces are topology, planes are
  parameters (all recipes here do that).

### 4.2 Pinning geometry to expressions

- **Point at (xExpr, yExpr):** horizontal + vertical distance dimensions from
  `sketch.originPoint`. The dimension value is SIGNED RELATIVE TO THE SIDE THE POINT IS
  DRAWN ON (a horizontal dimension set to `-(5 mm)` moved the end from x = +5 to −5).
  So draw the point at its evaluated position and write `sign(default) × expr`:
  `x > 0 ? xExpr : '-(' + xExpr + ')'`; that stays correct when a parameter change
  carries the coordinate through 0. A STRUCTURALLY zero coordinate is
  `addVerticalPoints(origin, p)` / `addHorizontalPoints(origin, p)` (a dimension that
  merely evaluates to 0 is accepted too).
- **Perturbation gotcha:** drawn EXACTLY at the target, a polygon whose two vertices
  share an x (or y) fails the next origin dimension with
  `VCS_SKETCH_OVER_CONSTRAINTS` (a 30×20 rectangle of lines: the second x-dimension).
  Draw each vertex slightly off (`04-primitives.ts` `jit`: `c * (1 + 0.01 k)` per vertex
  and axis, zeros at `0.1 k`), add the constraints, and the solver lands exactly on the
  target (volumes exact to 1e-12).
- **Rectangle:** `addTwoPointRectangle` + `addHorizontal`/`addVertical` on its four lines
  + the min corner pinned + one horizontal and one vertical size dimension on the
  corner's two lines (`03`, `05`, `12` `rect`). Drawn exactly is fine here.
- Circle: `addByCenterRadius` + centre pinned + `addDiameterDimension(c, textPt)
  .parameter.expression = 'dia'`.
- Three-point arc: `sketchArcs.addByThreePoints(p1, p2, p3)`; radius by
  `addRadialDimension`. A D-shape (chord + arc, centre on the origin) is fully
  constrained by centre coincident + radius + horizontal chord + origin ON the chord
  (`addCoincident(origin, chord)`; `addMidPoint` there is over-constrained).
- `fillet_profile`: `sketchArcs.addFillet(l0, l0.end, l1, l1.start, r)` +
  `addRadialDimension(arc).parameter.expression = 'pr'` (fully constrained).
- `offset_profile`: `sketch.offset(ObjectCollection([curves]), directionPoint, d)`
  creates ONE `SketchOffsetCurvesDimension`: set its expression; make the source curves
  `isConstruction = true` so only the offset loop is a profile.
- `regular_profile(n, af)`: `sketchLines.addScribedPolygon(centre, n, angle, r, false)`
  makes the lines + a `PolygonConstraint` (no dimension). Pin `PolygonConstraint
  .centerPoint`, add a construction circle on that centre with diameter `af`, tangent to
  one edge, that edge horizontal → fully constrained, across-flats parametric. `n` is
  baked in at export (changing the count needs a re-export).
- `sketch.isFullyConstrained` is readable — assert it in debug output.
- Profiles: `sketch.profiles.item(i)`; `profile.areaProperties()` for checks.

### 4.3 Several filled areas in one sketch

Fusion makes a profile of the inside of EVERY closed loop, what lies in it cut out: an `Ä` gives
four (the letter, its two dots, and the inside of the letter's hole), and lists them in an order
of its own. For one area the writer takes the largest profile with its number of loops
(`profileOf`); for a sketch of several (MODEL.md §2) that would drop letters or fill holes, so
`areasOf(s, [loops of each area])` reads which profile lies in which: a loop is the OUTER one of
the profile inside it (`ProfileLoop.isOuter`) and an inner one of the profile round it, and both
name the same sketch curve (`ProfileCurve.sketchEntity`, compared by `entityToken`). The filled
profiles are an even number of loops deep. Their loops must be the ones the model has, else the
script stops. All of them go into one `ObjectCollection` for `extrudeFeatures.createInput`: a new
body per area, or one join / cut.

The loops per area are part of the document's structure (§14.1): a hole that goes to another area
is a rebuild, a letter that only moves an update. The parameters script is not written for values
at which areas touch.

**Letters** (`extrude(text_profile(…), h)` in the technical lettering, MODEL.md §2): no parameter moves a
letter's points, so `letters(s, rows, stamp)` draws them AT their places, without dimensions. A shape
is a constant of the script named by the hash of its outline (`G_…`), sent once, and a row gives the
places of all its letters. A long text is several sketches (at most 10 000 characters of numbers
each), all on the base plane: a sketch with its extrude is one step of a script split over calls (§7.1),
where one on an offset plane would keep every step that uses the plane in one call. The extrude starts
where a move by constants (along the plane's normal also by a parameter) takes the letters; a move in
the plane by a parameter is one `Move` of all of them. One combine then cuts or joins them. Letters of
a font file are Bézier curves and stay a frozen body (§7).

**Measured** (cloud `Latest`, 2026-12-23): `II`, `8`, `Ä`, an `@`-like nesting and `OTTO Ä8` equal datum's
build before and after a change of parameters (MODEL.md §6). `examples/text_label.datum` likewise: the
plate (volume and area to the 1e-6 the report prints, at `w` 50 → 60, `t` 4 → 5 too) and the tag. A plate
with 256 letters of 79 shapes comes in 3 calls and is exact too, also at another place and depth:

| 256 letters of 79 shapes, 5 sketches | ms |
| --- | --- |
| drawn from end point to end point (a sketch point of its own per vertex: 11 400; each shape once and then `Sketch.copy`: 38 000) | 5200 |
| the 5 extrudes | 3900 |
| named, moved and cut | 3400 |
| the datum check and the report | 5800 |
| three parameters changed, recomputed and measured | 14 400 |

A `chain`, which pins every point by dimensions (12 for an `I`), took 90 s for 55 letters.

A text changed in datum and pushed into the saved documents (`datum push test`) is a new version of the
part: the timeline is kept up to the group that draws the letters (§14.3, 2.). A changed depth is an
update of the parameters.

`cargo test -p datum-param --test fusion_areas -- --ignored` (needs node) runs `areasOf` against
2000 random nestings, listed in random order.

## 5. References by geometric key

The writer resolves datum's selections (edge sets, `fillet_in` regions, face tags) on
its OWN geometry at export time and emits KEYS — a point on the entity plus a
direction / normal. In the script:

- **Edge** (`05`, `12` `edgeByKey`): scan `body.edges`; keep edges whose tangent at the
  parameter midpoint is parallel to the key direction (|dot| > 0.9999); take the one
  whose midpoint is nearest the key point; fail loudly when the distance is > 1e-3 cm.
  `component.findBRepUsingPoint(point, BRepEdgeEntityType, 1e-4, false)` + the direction
  filter returned the SAME edges (4/4) — either works.
- **Face** (`06`): `findBRepUsingPoint(point, BRepFaceEntityType, 1e-4, false)`, keep the
  face whose `face.evaluator.getNormalAtPoint(point)` matches the key's OUTWARD normal
  (the face evaluator honours face orientation).
- Keys are evaluated ONCE, on the default geometry, while the script builds. After
  that Fusion's own topological naming carries the selection: in `05` the vertical-edge
  fillet stayed on the four corners after `w` 40 → 60, `h` 20 → 25, `fr` 3 → 4 (fillet
  cylinders moved to (56, 4) / (56, 26) …), and the fillet on the four edges of a CUT
  pocket followed the pocket when its position and size changed; volumes matched the
  analytic values to 1e-11 relative. Not tested: a change that splits/merges the keyed
  edge (topology change) — expect a timeline error there, not a silent re-pick.
- Each key carries, as its last argument, the EXPRESSIONS its point follows
  (`edgeByKey(b0_0, [60, 0, 4], [0, 0, 1], ['{w}', '', '{h} / 2'])`, `''` a structural zero,
  a number where an expression does not print). The helper ignores them; the STRUCTURE of an
  incremental push reads them (§14.1): a parameter that moves the keyed edge or face changes the
  numbers only — an update in place —, another edge or face picked (another expression, the
  other side of a symmetric box) is a rebuild.

## 6. Feature recipes (all expression-driven, all measured)

| Feature | Recipe (see the script) | Measured |
| --- | --- | --- |
| Extrude new body | `extrudeFeatures.createInput(profile, NewBody)`, `setDistanceExtent(false, V('t'))` | plate 40×30×10 → 50×30×12 exact |
| Extrude join / cut / intersect | same with Join / Cut / Intersect, `input.participantBodies = [body]`; downward cut: `setOneSideExtent(DistanceExtentDefinition.create(V('pocket')), NegativeExtentDirection)`; `addSimple(profile, V('-4 mm'), …)` also extrudes downward | exact |
| Revolve | `revolveFeatures.createInput(profile, root.zConstructionAxis, NewBody)`, `setAngleExtent(false, V('ang'))` | 270° → 180° exact |
| Sweep | `F.createPath(sketchCurve)`; profile on `setByDistanceOnPath(path, V('0'))` plane, centre = `modelToSketchSpace(start.worldGeometry)`; `sweepFeatures.createInput(profile, path, NewBody)` | π·r²·L exact, before and after `bend_r`/`pipe_d` change |
| Sweep along points | `sketchFittedSplines.add(ObjectCollection of Point3D with z)` as the path | works (not parametric) |
| Loft | `loftFeatures.createInput(NewBody)`, `loftSections.add(profile)` ×2 | works, height parametric |
| box / cylinder / cone / sphere | `04` `box` / `cylinder` / `cone` / `sphere` | volumes exact (6000, 2827.4334, 1828.4069, 1206.3716, 1436.7550 mm³) before and after |
| Fillet | `filletFeatures.createInput()`, `edgeSetInputs.addConstantRadiusEdgeSet(edges, V('fr'), tangentChain)` | exact |
| Chamfer | `chamferFeatures.createInput2()`, `chamferEdgeSets.addEqualDistanceChamferEdgeSet(edges, V('ch'), false)` | exact |
| Shell | `shellFeatures.createInput([faces], false)`, `insideThickness = V('wall')` | exact (open top; open top + x-min) |
| Combine | `combineFeatures.createInput(target, ObjectCollection([tool]))`, `operation = Cut/Join/Intersect`, `isKeepToolBodies = false` | exact |
| Move translate | `moveFeatures.createInput2([body])`, `defineAsTranslateXYZ(V('mx'), V('0 mm'), V('mz'), true)` | parametric: moved with the parameters |
| Move rotate | `defineAsRotate(root.zConstructionAxis, V('rot'))`; arbitrary direction: `constructionAxes … setByTwoPoints(root.originConstructionPoint, sketchPoint)` | parametric angle (30° → 60° centroid exact) |
| Free move | `defineAsFreeMove(Matrix3D)` | works, NOT parametric |
| Mirror | `mirrorFeatures.createInput([body], root.yZConstructionPlane)` then `removeFeatures.add(source)` | mirrored copy follows the source's parameters. The mirror feature's `bodies` lists the SOURCE bodies too: take the copies (by `entityToken`, not a source's) from `bRepBodies` again after the removal, else a later feature on a removed source loses its reference on recompute (measured 2026-12-02) |
| Rectangular pattern | `rectangularPatternFeatures.createInput([body], axis, V('n'), V('pitch'), SpacingPatternDistanceType)` **+ `setDirectionTwo(otherAxis, V('1'), V('0 mm'))`** | 4 → 6 copies, pitch 10 → 7 mm |
| Circular pattern | `circularPatternFeatures.createInput([body or feature], root.zConstructionAxis)`, `quantity = V('n')`, `totalAngle = V('360 deg')`, `isSymmetric = false` | 6 → 8 bodies; feature pattern of a cut 5 → 7 holes, volume exact |
| Hole | `holeFeatures.createSimpleInput(V('hole_d'))` / `createCounterboreInput(d, cb_d, cb_depth)` / `createCountersinkInput(d, cs_d, cs_angle)`; `setPositionBySketchPoint(p)` (point on a construction plane at the top, pinned); `setDistanceExtent(V('depth'))` or `setAllExtent(PositiveExtentDirection)`; `tipAngle = V('180 deg')` for a flat bottom (default 118° drill point); `participantBodies` | all three exact before and after |
| Thread | `threadFeatures.createThreadInfo(isInternal, 'ISO Metric profile', 'M6x1', '6g' / '6H')`; `threadFeatures.createInput(cylindricalFace, info)`, `isModeled = true`, `isFullLength = true`; the face picked by radius, axis and overlap with the thread zone (prelude `thread`); `checkThreads` checks type / designation / class / modeled and measures the body with `isModeled = false` (LANGUAGE.md §11.4) | not yet run in Fusion (API per the 2026 type index) |
| Components | `root.occurrences.addNewComponent(Matrix3D)`, geometry in `occ.component`; second instance `addExistingComponent(comp, matrix)`; user parameters are design-wide | works |
| Joints | `JointGeometry.createByPlanarFace(proxyFace, null, CenterKeyPoint)` on the occurrences' body faces; `joints.createInput(g1, g2)`; `setAsRigidJointMotion()` or `setAsRevoluteJointMotion(ZAxisJointDirection)`; `offset = V('gap')`, `angle = V('swing')` | rigid: cap at z = base_h + gap, followed 12 → 20 mm; revolute: angle 30° → 45° followed |

Notes:
- `participantBodies` on every Cut/Join/Intersect and hole — otherwise Fusion picks the
  bodies it touches.
- Rectangular pattern without an explicit direction two made a SECOND direction of 3
  coincident copies (12 bodies for n = 4) — always call `setDirectionTwo(…, V('1'), …)`.
- A non-integer count only warns ("does not evaluate to an exact integer value") and
  rounds — health check.
- Pattern copies get renumbered names on recompute (`lin (12)`): never key bodies by
  pattern-copy name.
- Occurrence `transform` is a fixed matrix (not parametric); joints are the parametric
  placement. `occ.transform2` reads the solved pose.

### 6.1 Joint origins and joints (measured, `15-joint-origins.ts`)

| Question | Measured answer |
| --- | --- |
| a joint origin with expression offsets | `jointOrigins.createInput(JointGeometry.createByPoint(c.originConstructionPoint))`, `offsetX/Y/Z = V(expr)`: a user-parameter change moves the jointed occurrence (`px` 10 → 15 mm: the part follows, nested ones too) |
| where do the offsets act | along the joint origin's OWN axes after `zAxisEntity` / `xAxisEntity` / `isFlipped` / `angle` (z on +X, offsets (10, 0, 5) → origin (5, 0, 10)) |
| orientation | `zAxisEntity` = a construction axis or a construction SKETCH line (any direction), `xAxisEntity` likewise; `isFlipped` negates z (x kept), `angle` turns x about z right-handed |
| what a joint does with the two frames | `joints.createInput(one, two)`: occurrence one moves so its frame COINCIDES with two's (z axes the same way, not opposed) |
| rigid `angle` / `offset` | about / along the frame of `two`'s +z, right-handed (30° → the moved part turned +30° about z; 3 mm → 3 mm up) |
| a revolute / cylindrical motion value | `rotationValue` moves the part at once but `computeAll` resets it to 0 — keep the exported pose in `angle`, set `rotationLimits` relative to it (radians); a value beyond a limit is refused (the joint stays) |
| a slider value | `slideValue` (cm) moves along +z |
| `XAxisJointDirection` | the revolute turns about the frames' x |
| planar / ball / cylindrical | `setAsPlanarJointMotion(Z)`, `setAsBallJointMotion(Z, X)`, `setAsCylindricalJointMotion(Z)` create fine |
| nested occurrences | `occ.createForAssemblyContext(parentOcc)` gives the proxy; a root joint between proxies places a nested part (its native `transform2` stays the identity, the proxy's is the pose) |
| grounding | `isGrounded` on the root occurrence and on a nested proxy |
| health | joints never leave an unhealthy timeline item in these runs |
- datum's primitive frames (matching datum, checked by the round trip): `box` corner at
  the origin; `cylinder`/`cone` base on XY at z = 0, axis +Z; `sphere` centred on the
  origin; `circular_pattern` = the solid moved +X by the radius, then patterned about Z.

## 7. Frozen bodies (geometry that cannot be parametric)

What was tried, in order:

1. **MCP.IO `mode=import`** (download a STEP from an http(s) URL, into the current
   design). On **2706.1.14 (`Latest`) it fails for every URL** — even a signed URL of
   Fusion's own STEP export — with `UNKNOWN: Invalid path, access restricted to . path.`
   (the worker cannot write the download). `data:` URLs are refused (`downloadUrl must be
   an http(s) URL`). **On 2705.1.5 (`version: 2705_00`) it works**: the STEP becomes a new
   occurrence (component named after the STEP product) holding a Base Feature with the
   body, grouped in the timeline (`Group1`). Needs a public http(s) URL for datum's STEP
   — nothing in the MCP tool set uploads a local file.
2. **A temp file + `TemporaryBRepManager.createFromFile` / `importManager`** — impossible:
   the only file API is `fs.promises`, and calling it crashes the engine (§2).
3. **Exact B-rep in the script — WORKS (`11-frozen-body.ts`)**:
   `BRepBodyDefinition.create()` → `lumpDefinitions.add().shellDefinitions.add()`;
   `createVertexDefinition(Point3D)`; `createEdgeDefinitionByCurve(v0, v1, Line3D |
   Circle3D | …)` (a closed circle: `v0 == v1`); `faceDefinitions.add(Plane | Cylinder
   | …, isParamReversed)`; per loop `bRepCoEdgeDefinitions.add(edge, isOpposedToEdge)`;
   `doFullHealing = true`; `createBody()`. Then
   `const bf = root.features.baseFeatures.add(); bf.startEdit();
   root.bRepBodies.add(body, bf); bf.finishEdit();` and re-read `bf.bodies`. A 12×8×5
   box (volume 480, area 392) and a Ø6×5 cylinder (141.3717 mm³, 3 faces: two planes
   with one circular edge each + a periodic cylinder face bounded by both circles) came
   out solid and exact; a Combine Join of the frozen block onto a parametric plate
   recomputed correctly when the plate thickness changed (2280 → 4080 mm³). No file, no
   network, deterministic.
4. **Mesh body**: `root.meshBodies.addByTriangleMeshData(coords_cm, indices, [], [])`
   inside a base feature — works (12 triangles); a mesh cannot take part in B-rep
   booleans.

**Plan impact:** the frozen-body fallback is route 3 — the writer must walk datum's OCCT
B-rep (vertices, edges with their exact curves, faces with their exact surfaces,
loops/coedges with orientation) and emit `BRepBodyDefinition` code. Route 1 is a
fallback only with engine 2705 pinned plus a host for the STEP. **Built and proven: §7.1.**

### 7.1 The frozen-body path as built (all kinds proven, round-trip measured)

**Pipeline.** `GeometryBackend::describe_brep(h)` (OCCT backend, shim op `describe_brep`)
→ `datum_core::geom::BrepDesc` (kernel-neutral plain data, `geom/brep.rs`: solids → shells
→ face uses with their exact surface and orientation → loops of coedges with pcurves →
shared edges with their exact curve and range → shared vertices; mm / rad) →
`datum_param::targets::fusion::brep` → TypeScript. `RUNTIME` is the interpreter
`datumFrozenBody(root, name, data)` (emit once per script); `frozen_body_ts(desc, name)` is
one body as `function datumFrozen_<name>(root)` over ONE flat numeric array (cm);
`frozen_body_script` wraps it into a standalone acceptance script; `frozen_body_chunks`
splits it for size (below). Every refusal is `E0511` naming the kind
(`docs/ERRORS.md`). The script builds the body in its own base feature `frozen_<name>`,
stamps that feature with the body's exact geometry (`datum` / `frozen`, §14.1) and returns the
body re-read (the stale-body gotcha, §2).

**Completeness self-check without Fusion.** `OcctBackend::brep_rebuild(&desc)` builds a
shape from nothing but the description (shared topology, seams with both pcurves,
tolerances); `tests/brep_desc.rs` compares it with the original on every surface kind,
left-handed (mirrored) frames, printed threads, a helix sweep, an STL import and EVERY
example that builds (gears, point-path sweeps, imported STEP): volume and area within
1e-6 relative (measured worst: 1.6e-16), centroid, tight box, solid/shell/face/edge
counts and face kinds equal, `BRepCheck_Analyzer` valid. Every description also goes
through the Fusion writer, byte-deterministically.

**Conversions (OCCT → description).** Exact or refused, never approximated:

| kind | description |
| --- | --- |
| plane / cylinder / cone / sphere / torus | exact, with their full frame (`x`, `y`, `z`: a mirrored, left-handed frame keeps its handedness) |
| B-spline surface | exact (poles u-major, weights, knots + multiplicities, periodic flags) |
| Bézier surface | exact B-spline (same parameters) |
| rectangular-trimmed surface | its basis |
| offset of plane / cylinder / cone / sphere / torus | the equivalent elementary surface (OCCT `Geom_OffsetSurface::Surface`) |
| surface of linear extrusion / revolution | exact rational B-spline over the face's box; pcurves dropped when the parameters change (revolution, extrusion of a conic) — the OCCT rebuild re-projects them, Fusion computes its own |
| offset of a B-spline surface, other kinds | **E0511** |
| line / circle / ellipse / hyperbola / parabola edge | exact |
| B-spline / Bézier edge | exact B-spline, segmented to the edge's range (exact knot insertion, parameters unchanged) |
| offset curve, edge without 3D curve | **E0511** |
| pcurves | line / circle / ellipse / hyperbola / parabola / B-spline exact, offset **E0511** |

Kinds met in datum's own geometry (every example + primitives): plane, cylinder, cone,
sphere, torus, B-spline (non-periodic, non-rational: sweeps, lofts, helical gears,
threads), one surface of extrusion (`insertion_channel`, converted); edges line, circle,
ellipse, hyperbola (plane ∩ cone, `stand_in_*`), B-spline, degenerate. No periodic or
rational B-spline occurs.

**Authored surface patches.** A `surface_patch` and its nested `trim_surface` calls lower to
one sheet feature. The neutral model records the control-net expressions and the trim
windows from inner to outer. Kernel replay evaluates those at the requested parameters.
Fusion builds a one-face sheet at the export values in a base feature, using the same
exact B-rep data encoder as solids. The trimmed edge curves and sheet share the original
B-spline geometry. A driven pole or trim bound raises `W0910` naming the parameters that
require re-export. The generated parameter script checks the exported sheets' fixed drivers,
including live derived parameters, before assigning any proposed edit. Wall thickness in a
following `ThickenFeature` can still be driven.
The generated script checks the body has one face and is a sheet before using it.
[Autodesk BRepBodyDefinition example](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/BRepBodyDefinition_Sample.htm)

**Fusion conventions (probed on 2706.1.14).** `NurbsCurve3D` takes the FULL knot vector
(n + degree + 1); `NurbsSurface.create(du, dv, nu, nv, poles, …)` takes poles U-MAJOR (pole
(i, j) at `i·nv + j`, `u` the first index), its natural normal is `∂S/∂u × ∂S/∂v` (as
OCCT's), `[]` weights for a polynomial surface, properties `OpenNurbsSurface (1) |
RationalNurbsSurface (8)`; `Cylinder` / `Sphere` / `Torus` natural normals point away from
the axis / centre; `Cone.create(origin, axis, r, halfAngle)` widens along `axis` (the apex
lies at `−r/sin a` along it), natural normal outward; `Arc3D` angles run from the
reference vector counter-clockwise about the normal. A FULL sphere face with NO loops is a
valid solid (1 face, 0 edges). An invalid NURBS knot vector (n + degree − 1 entries)
crashed the engine — the writer only emits validated descriptions.

**Writer rules.** Fusion needs no seams and no degenerate edges: both are dropped and a
loop is split at its seams — runs that end where another starts are re-joined, so a slot
crossing a full cylinder's seam line is ONE loop. A plane gets the face's outward
normal (`isParamReversed = false`); a cylinder / cone / sphere / torus gets its axis, a cone
the widening direction and `|semi-angle|`, `isParamReversed` = the face points towards its
axis / centre (= `reversed == right-handed frame`); a NURBS face `isParamReversed = reversed`.
A circle edge is a `Circle3D` (full) or `Arc3D` (angles shifted into [0, 2π)); an ellipse,
hyperbola or parabola its exact rational quadratic NURBS (weights cos(Δ/2) / cosh(Δ/2) per
≤ 90° / ≤ 1 segment; checked on the curve to 1e-12); a line runs between its two
vertices. A multi-solid shape (a `union`) becomes ONE body with one lump per solid (STEP
export splits it into its solids). Periodic B-spline surfaces are refused (E0511; none
occur in datum geometry).

**Round trip in Fusion** (engine 2706.1.14; script measured with
`getPhysicalProperties(VeryHigh)`, then `MCP.IO` STEP → `datum inspect` both STEPs: equal
to the printed 4 decimals in every case, same faces; Fusion's STEP drops OCCT seams, so
edges differ by them):

| body | surface kinds | faces | dV rel | dA rel | data | build in Fusion |
| --- | --- | --- | --- | --- | --- | --- |
| box 12×8×5 | plane | 6 | 1e-16 | 1e-16 | 7.6 KB script | 136 ms (first call) |
| plate with corner bore | plane, cylinder (concave) | 7 | 1e-16 | 2e-16 | 7.9 KB | 43 ms |
| frustum + point cone | plane, cone (apex: degenerate edge dropped) | 3 | 4e-16 | 2e-16 | 7.4 KB | 40 ms |
| sphere (no loops) | sphere | 1 | 4e-16 | 2e-16 | 7.0 KB | 40 ms |
| filleted cylinder | plane, cylinder, torus | 5 | 3e-16 | 2e-16 | 7.5 KB | 45 ms |
| mirrored cone + sphere | plane, cone, sphere — left-handed frames | 3 | 4e-10 | 3e-12 | 7.7 KB | 43 ms |
| vendor `widget.step` (import) | plane, NURBS | 6 | 7e-16 | 3e-9 | 8.8 KB | 57 ms |
| `packaging_tray` with imported plug | plane, cylinder, cone | 8 | 5e-15 | 0 | 8.0 KB | 49 ms |
| helix-swept thread ridge (1 turn) | plane, degree-8 NURBS | 10 | 0 | 0 | 24 KB | 61 ms |
| `bayonet_mount` (2 solids, slot across a seam) | plane, cylinder | 40 | 4e-15 | 0 | 18 KB | 71 ms |
| `spur_gear(1mm, 8, 20°, 2mm)` in 4 parts | plane | 298 | 0 | 6e-16 | 92 KB in 4 calls ≤ 31 KB | 233 ms |

**Size and the split.** The script carries the exact geometry, ~18 significant digits per
number: about 0.3–0.6 KB per planar face and 2–3 KB per B-spline face of a sweep. Measured
(compact format: lines from their vertices, knots with multiplicities): the
`helical_gear` example 1705 faces → 925 KB, the `gear_pair` 1782 faces → 526 KB,
`printed_thread(6mm, 1mm, 12mm)` 162 faces → 429 KB, the shortest printed M6 thread
(4 mm, 58 faces) → 157 KB. Fusion itself is not the limit (building ran at ≈ 0.8 ms per
planar face; the design attributes take ≥ 100 KB per value — `maxAttributeBytes` 2 MB);
the limit is the call that carries the code (measured 2026-12-01 on `Latest` with `datum fusion-push`, which sends files programmatically: a script of ~40 KB or more — even one that is nothing but comments — fails at stage `transport` with `Ran out of stack space trying to match the regular expression`; 30 KB runs; a source over 120 000 characters is refused outright; so ~30 KB is the transport's limit, not only an agent's — a large build is split into STAGE scripts, `targets::fusion::stages`). Every call here was ≤ 31 KB; the bodies over
~30 KB were not run whole because the script text of an MCP call has to be produced by
the caller (an agent cannot retype hundreds of KB). **Split strategy
(`frozen_body_chunks(desc, name, max_bytes)`):** part 1 opens a new parametric design,
parts 1…n−1 each store a slice of the data as text in the design's attributes (group
`datum_frozen`, `<name>#k`; attributes persist across calls), part n (runtime + the last
slice) reads them back, deletes them and builds the body — proven on the spur gear
above. A client that sends files programmatically (or desktop Fusion running a `.ts`
file) needs no split. The parametric export's split (`emit_calls`) stores the data the same
way, and each of its data scripts also stores a MARK (`datum_data` / `part <k>` =
`<export identity> <k>/<n>`): the main script checks all `n` marks (`checkData`) before it
stamps the design or builds, so data an older export left under the same body names in the
same document is refused, never read. Not run in Fusion: the mark check (the same attribute
calls as the slices). Not run in Fusion: a whole `printed_thread` body and the example
gears (sizes above) — their kinds (degree-8 sweep NURBS, planes, cylinders, cones) are
all proven by the rows above, and the OCCT self-check covers them in full.

## 8. Round trip vs datum (item 12 — the acceptance method)

1. `probe.datum` (plate 60×40×8, 4 vertical edges rounded r = 4, Ø10 through hole at
   (w/4, d/2), 18×20×3 pocket at x = w/2) — `datum check` OK.
2. `cargo run -p datum-cli -- export docs/targets/fusion/spike/probe.datum -o <dir>`.
3. `12-roundtrip.ts` in Fusion → `MCP.IO {mode: export, format: step}` → `curl` the
   signed URL into a NEW EMPTY directory (the body is BASE64 text: `base64 -d`) →
   `datum inspect` both.
4. Change user parameters in the SAME Fusion design (`w = 72 mm`, `r_ = 5 mm`,
   `hole_d = 12 mm`, `pocket_depth = 4.5 mm`; `computeAll`; health check), export again;
   datum side: `datum configure probe.datum --headless --set w=72mm --set r=5mm --set
   hole_d=12mm --set pocket_depth=4.5mm -o probe.gen.datum` next to a copy of the probe
   whose `main` emits `probe_plate_configured()`, then `datum export <that dir> -o <dir>`.

| | datum | Fusion | deviation |
| --- | --- | --- | --- |
| defaults: volume | 17381.8053 mm³ | 17381.8053 mm³ | 0 (< 5e-5) |
| area | 6639.8407 mm² | 6639.8407 mm² | 0 |
| centroid | (29.9830, 20.0000, 3.8447) | (29.9830, 20.0000, 3.8447) | 0 |
| box | 60 × 40 × 8 | 60 × 40 × 8 | 0 |
| topology | 16 faces (11 plane, 5 cyl), 39 edges | 16 faces (11 plane, 5 cyl), 39 edges | same |
| changed: volume | 20343.5398 mm³ | 20343.5398 mm³ | 0 |
| area | 7857.8053 mm² | 7857.8053 mm² | 0 |
| centroid | (36.0839, 20.0000, 3.8606) | (36.0839, 20.0000, 3.8606) | 0 |
| box | 72 × 40 × 8 | 72 × 40 × 8 | 0 |

Fusion's own measurement in the script agrees too (17381.8053 / 20343.53984648406 mm³).
Inside Fusion the body has 38 edges (no seam on the hole cylinder); its exported STEP
reads 39 in `datum inspect`, like datum's. The exported product/body is named after the
document (`(Unsaved)`) — name components (and save) if names must survive.

## 9. Desktop Fusion

What the shipped API declarations (`@adsk/fusion` d.ts in `fusion_api_index`) say:
`adsk.core.ProgrammingLanguages` = `PythonProgrammingLanguage`, `CPPProgramminglanguage`,
**`TypeScriptProgrammingLanguage`** — "the various languages supported for Fusion scripts
and add-ins" — and `adsk.core.Scripts` ("equivalent functionality of the Scripts and
Add-Ins dialog") has `createScriptInput(name, programmingLanguage, isAddIn)`, with
`OperatingSystems` Windows / Mac. So the 2706 API itself lists TypeScript as a
script/add-in language of the Scripts and Add-Ins machinery. UI classes are tagged
`@permissions ui` (e.g. `Command`, `TableCommandInput`). The curated samples carry a
classification `standalone` / `fixture-required` / `desktop-only`; every sample read here
was `standalone` and the index returned no `desktop-only` sample for the query.

What is NOT shown: that desktop Fusion runs THESE files unchanged. The inline contract is
MCP-specific — `adsk.result` / `adsk.log` are captured by a textual rewrite of the MCP
wrapper, and the samples' header says the scripts are written for "the MCP.ExecuteTypeScript
capture wrapper". A desktop TypeScript script presumably needs Fusion's script project
layout (manifest, `run` entry) and would ignore `adsk.result`. No desktop was available to
test. Recommendation: keep the generated script a pure `run()` over the API with output
behind one tiny `report(json)` function, so a desktop wrapper (or a Python port) can be
added once a desktop run is verified.

## 10. Timings (cloud, engine 2706)

- `start_fusion`: ~10 s (fresh); relaunch after a crash ≈ 1–2 min.
- One `MCP.ExecuteTypeScript` round trip: a few seconds end to end (MCP + compile). Time
  inside Fusion (`Date.now()` in the script): build 0.1–0.6 s, recompute after a
  parameter change 0.03–0.33 s for the spike designs (03: 515 / 254 ms, 05: 356 / 323 ms,
  07: 568 / 285 ms, 12: 383 ms build, 117 ms change).
- `MCP.IO` STEP export: a few seconds; the download is base64 text.

## 11. Gotchas (checklist for the writer)

0. Never take an API method detached (`const V = adsk.core.ValueInput.createByString; V('3 mm')`):
   the `Latest` engine throws `TypeError: Illegal invocation` (2026-12-03 — it broke every joint
   origin on a rim: the prelude's `make`). Wrap it: `(t) => adsk.core.ValueInput.createByString(t)`.
1. Units: internal cm/rad. Use `createByString` with explicit units for final parameter
   values. Thicken seeds the operation with the evaluated internal length before assigning
   its final expression to the feature parameter. Unitless trig arguments are degrees.
2. Names: resolve at run time (`r`, `pl`, `cd`, `m`, `s`, `T`, … are rejected).
3. Validate every expression with `isValidExpression` — unitless invalid → silent 0.
4. `;` separates function arguments; no `atan2`, `hypot`, `pi`; `sign` is broken;
   `min/max` take two arguments.
5. XZ sketch: +y is model −Z.
6. Pinned points: sign relative to the drawn side; perturb vertices that share a
   coordinate; zeros are point constraints.
7. Never alias a `const enum`; no top-level `await`; never call `fs`.
8. Fixed-coordinate construction points/axes/lines are direct-modeling only — use
   sketch points.
9. Base-feature bodies are stale after `finishEdit()` — re-read `bf.bodies`.
10. `participantBodies` on every Cut/Join/Intersect/Hole; `setDirectionTwo` on every
    rectangular pattern; `tipAngle = 180 deg` for flat holes.
11. Health-check after `computeAll()` — warnings (fractional counts) do not throw.
12. Coil / helix sweeps are not creatable; gears, threads, imported geometry: freeze
    (exact `BRepBodyDefinition`, §7.1). Never emit an unvalidated NURBS knot vector (a
    short one crashed the engine); a body over ~30 KB of script goes in parts
    (`frozen_body_chunks`).
13. MCP.IO import is broken on `Latest` (2706.1.14); works on 2705_00.
14. Joints: the two joint frames coincide; joint-origin offsets act in the origin's own (turned)
    axes; a revolute's `rotationValue` does not survive `computeAll` — put the pose in the joint's
    `angle`, the limits relative to it (§6.1).
15. A Combine JOIN of bodies that do not touch leaves SEVERAL bodies, not one body with several
    lumps: target `A` joined with two separate boxes gives `A`, `A (1)`, `A (2)`; the target's
    `BRepBody` is only the first (measured 2026-12-02, `Latest`); the feature's `bodies` lists
    all of them (and, with `isKeepToolBodies`, the kept tools too). A cut can split its target
    the same way. The writer's `combine` returns every body the feature leaves (no kept tool)
    and the slot takes them all, named `n` / `n (1)`, `n (2)`, … (`named`) — what a later
    stage takes back (`BN`: the exact name and the numbered ones). Before this, a fused group
    of cutters lost every member but the first: the members stayed loose bodies, unmoved by
    the group's later moves, and were never cut away (the `joch`, `kopf`, `fadenfuehrung`, the
    posts of the Verschalung).
17. Fusion's own BOOLEANS on helical (helicoid) faces are ~1e-5 off: an exactly swept groove
    cut from a rod measured 92.24913 mm³ against the exact 92.24610 (`body.volume` and
    `getPhysicalProperties` even disagree by 1e-3 mm³; every accuracy level gives the same).
    That is far inside the check's 1e-4 mm surface tolerance (§12): threads are built, not
    frozen (§13.1).
18. The script is TYPE-CHECKED with the full `@adsk/fusion` declarations (a type error is a
    compile failure; implicit `any` is allowed): never strip types, never alias a `const enum`.
    There is no `eval` / `Function`, and nothing defined in one call (a global, a function) is
    there in the next: every script carries its own helpers. `atob`, `Uint8Array` and
    `Float64Array` exist. Documents opened by one call stay open for the next.
16. A chain's / polygon's vertices are drawn a FIXED tiny offset (0.1 µm · k) off their targets,
    never an offset that grows with the coordinate and the index: `c · (1 + 0.001 k)` drew the
    35th vertex of a 66 mm arc 5 mm off while its neighbours were 1.4 mm apart, and the solver
    met the unsigned distance pins with every other vertex on the MIRRORED side (the `joch`
    ear). After pinning, every vertex is checked at its target (`solvedAt`).
19. The ORDER of a chain's / polygon's pins matters to Fusion's solver (measured 2026-12-04, the
    lap dovetail of `3-BS-A-2030_Kopf_B`: the closed profile (-1, -5) (0, -5) (6, -6.496)
    (6, 6.496) (0, 5) (-1, 5)). Pinned point by point (each vertex's x, then its y), the vertical
    pin of (6, 6.496) — right after its x pin put it straight above (6, -6.496) — failed
    `VCS_SKETCH_SOLVING_FAILED … INVALID_SKETCH_DIMENSION`, the solver having taken the vertex to
    the MIRRORED side (y = -6.4955, onto its neighbour); every x pin first, then every y pin,
    solves it (fully constrained, every vertex at its target, the extrusion 473.855 mm³ = area ×
    6 mm) — as does every y pin first. A failed solve leaves the vertices wherever it left them,
    so pinning again in the same sketch fails too (`VCS_SKETCH_OVER_CONSTRAINTS`). So `chain`
    and `poly` try the orders point by point, all x then all y, all y then all x (`PIN_ORDERS`):
    a solve that fails, or a vertex that does not end at its target (`solvedAt`), deletes what
    this chain drew and draws it again in the next order; only when every order fails is the
    error reported. The check is the same — every vertex at its target to 1e-6 mm.


### Signed sheet thickness

A Datum `thicken(patch, distance)` emits a one-sided Fusion Thicken timeline feature.
Its signed value expression references the exported user parameters. Fusion receives
the exact source sheet, creates a new solid, and removes any remaining construction
sheet in the timeline. This also handles curved patches whose thickened B-rep would
contain offset surfaces. The generated recipe follows Autodesk’s
[Thicken API sample](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/thickenFeatures_add_Sample.htm).

## 12. Up is up, and every part is checked against datum (the export boundary)

**Orientation.** datum is Z-up; Fusion shows Y-up (its headless "Z up" preference does not
change the view of a saved document — measured 2026-12-02). The export applies ONE rigid turn
`U` at the boundary: datum `+X` stays `+X`, `+Z` becomes `+Y`, `+Y` becomes `−Z`
(`(x, y, z) ↦ (x, z, −y)`, a −90° turn about X; `writer::up`). Every component's timeline is
built in datum's frame, exactly as before (sketches, parameters and expressions unchanged), and
ends with ONE Move feature `datum Z up` that turns all its bodies by `U` (`upright`). So a part
document opened alone stands upright, and everything placed in Fusion is placed in the turned
frame: an occurrence's transform is `U · T · Uᵀ` (rotation conjugated, translation `U · t`),
the joint origins' axes are `U · z`, `U · x` (their offsets along those axes are unchanged), the
pose checks and the DOCUMENTS assembly's insert matrices are conjugated the same way. Only
placement changes; no parameter expression does. A body pattern whose count a parameter
changes later adds copies after the turn's body list was fixed: re-export (already so for a
combine that takes the copies).

**The datum check.** The export records, per part, datum's OWN build of it from its exact
B-rep (`PartExpect`, measured by the OCCT backend when the model is lowered): the number of
solids, the volume, the area, the tight bounding box and the surface's TURNING (below), in the
part's own frame (volume and area integrated from knot to knot, `datum-occt/src/measure.cpp`:
OCCT's default rule missed spans of a banked ramp's trimmed B-spline faces, 23.27 mm³ off Fusion
against a 9.54 mm³ bound). Each build script, after the recompute, the health check and the guards,
compares every component's bodies with it in Fusion's frame (`checkPart`, a row of 11 numbers
per part) to a SURFACE TOLERANCE `ε = 1e-4 mm` (`model::SURFACE_TOL_MM`; 0.1 µm — far below
anything that can be fabricated, and above the ~1e-5 mm Fusion's own booleans on helical faces
come out off, §11 item 17):

- the solids (lumps over all bodies; a body that is not a solid is a mismatch) — equal;
- the tight box (each body's box along the world axes from `measureManager.getOrientedBoundingBox`,
  tight on cylinders and arcs) — every side to `ε`: a surface within `ε` moves no extreme
  further;
- the VOLUME — `|ΔV| ≤ ε · A` (+ 1e-6 mm³ + 1e-9 relative for the measurement's round-off): two
  solids whose surfaces lie within `ε` of each other differ only inside the shell of thickness
  `ε` round the surface, whose volume is `ε · A` to first order;
- the AREA — `|ΔA| ≤ ε · T` (+ 1e-6 mm² + 1e-9 relative), `T` the surface's total absolute
  TURNING `∫ |κ₁ + κ₂| dA + Σ ℓ · |θ|` (mm; `θ` the angle between the faces' normals at a sharp
  edge of length `ℓ`): a surface moved along its normal by `h`, `|h| ≤ ε`, changes its area by
  `∫ 2H h dA` plus `ℓ θ h` at each sharp edge (Steiner's formula of an offset body). `T` is
  measured at export on a mesh of datum's build (0.01 mm deflection; `model::mesh_turning`:
  `Σ ℓ θ` over the mesh's edges — exact for a polyhedron, `2πL` for a cylinder of length `L` at
  any resolution). A 10 mm cube: `T = 12 · 10 · π/2`, so `|ΔA| ≤ 0.019 mm²`; the Verschalung's M6 plate
  screw (527 mm², `T` ≈ 680 mm): `|ΔV| ≤ 0.053 mm³`, `|ΔA| ≤ 0.068 mm²` — its Fusion build
  (threads swept and cut by Fusion) is 0.024 mm³ and 0.0009 mm² off.

The two bounds are computed at export (`PartExpect::tolerances`, rounded UP to 4 digits) and
carried in the row; on a mismatch the script throws `datum check: part <name> does not match
datum's geometry: <what differs, actual and datum's values (within the bound)> — its bodies:
<name (volume)>, …`; `datum fusion-push` stops with **`E0926`** (`docs/ERRORS.md`) and saves
nothing of that part (with `--keep-going` it saves the part, goes on and ends `E0926` naming
every such part, §13.5). A passing check is printed per part (`check `<part>`: OK — …`, the
measured values next to datum's) and reported in the script's result (`checks`). A component
the export has no measurement of (a backend that cannot measure) is not checked — the script's
header says so. The one-timeline writer's pose check (`POSE`) compares every occurrence's
transform to the same tolerance: positions to 1e-4 mm, rotation entries to 1e-6 (0.1 µm at
100 mm).

The DOCUMENTS assembly places every occurrence by JOINTS on the parts' own geometry
([`JOINTS.md`](JOINTS.md) §5) and its CHECK scripts recompute and check every occurrence: its
`transform2` must be datum's solved pose (positions to 1e-4 mm, rotation entries to 1e-6) and its
bodies, boxed along the axes of that pose (`getOrientedBoundingBox` with the pose's x and y),
must be the part's own box moved by the pose, to 1e-4 mm (exact for any rotation, no world-box
approximation) — so a joint that lands elsewhere and a wrong part are both caught; else `datum
check: assembly: … occurrence(s) are not where datum places them: <member> (<part>): transform …
/ box … in its pose frame, datum …` (`E0926`). The MOTION scripts check the moved mechanism the
same way (JOINTS.md §6).

Measured in Fusion (`Latest`, 2026-12-02), the Verschalung parts that were wrong before, each
pushed alone (`fusion-push --only`) and checked:

| part | solids | volume Fusion / datum (mm³) | rel. |
| --- | --- | --- | --- |
| `joch` | 1 / 1 | 66207.585042 / 66207.585261 | 3e-9 |
| `fadenfuehrung` | 1 / 1 | 5015.323053 / 5015.324648 | 3e-7 |
| `pfosten_a_doppel` | 1 / 1 | 24599.533858 / 24599.529199 | 2e-7 |
| `bein` | 1 / 1 | 131433.234570 / 131433.235185 | 5e-9 |
| `kopf` | 1 / 1 | 302749.099233 / 302749.121411 | 7e-8 |

Areas agreed to ≤ 1e-7 relative, the boxes to the 1e-7 mm of OCCT's tight box. The same
check passed on `examples/sub_assembly`, `glued_assembly` and `laser_plate_stack` (one script
with joints: every part checked, every pose check passed in the turned frame) and on the
DOCUMENTS assemblies of `glued_assembly` and `sub_assembly`; the Verschalung's own assembly
rows of those five parts (two at 45°) passed, and the same rows with one translation moved
0.01 mm failed with `E0926` naming the occurrence.

## 13. Fewer, smaller scripts (measured 2026-12-02)

The Verschalung (`hardware/hochhaus-verschalung`, 27 part documents + assembly) went from
**656 scripts / 18.3 MB to 66 scripts / 1.55 MB** (`--documents --no-references`). Where the
bytes went before: 90 % frozen B-rep data — every printed thread hole of every part carried
datum's exact B-rep again (an M6 × 6 hole cutter: 14 278 numbers, 222 KB of text; a post with
seven of them 1.7 MB) — and 10 KB of helpers in every one of ~650 calls.

| step | scripts | bytes |
| --- | --- | --- |
| before | 656 | 18.3 MB |
| (threads built by Fusion instead — rejected, §13.1) | (83) | (2.1 MB) |
| frozen data packed, equal data once, once per SESSION in a library document (§13.2) | 111 | 2.8 MB |
| constant moves folded, operation codes, minified (§13.3, §13.4) | 81 | 1.97 MB |
| rigidly moved NURBS copies, straight degree-1 edges as lines (§13.2) | 64 | 1.5 MB |
| helix sweeps and three small threaded parts frozen again (§13.1) | **66** | **1.55 MB** |

The full push (2026-12-02, folder `Hochhaus-Verschalung v2`): 20 library scripts, 26 of 27
parts check OK (volume and area within 4e-7, boxes to 1e-7 mm), the assembly inserted and
checked every occurrence (`checked 46`, no `invalid argument transform`). `einsatzmutter` (the
M10 nut, frozen whole: datum's exact B-rep) measures 729.078168 mm³ in Fusion against datum's
729.082167 (5.5e-6): Fusion's own volume of that B-rep — its STEP export measures 729.0829 in
datum (`datum inspect`), the same body as datum's to 1e-6. The same nut cut alone reproduces
it; `doFullHealing` off changes nothing; an M8 nut of the same make passes. Saved with
`fusion-push --keep-going`.

`datum export … --target fusion --explain-frozen` prints, per frozen body, why it is frozen
and its faces and bytes.

### 13.1 What stays frozen, and why

Since the check compares at a 1e-4 mm SURFACE tolerance (§12), nothing is frozen any more for
being 1e-5 off. Measured 2026-12-02 (Verschalung, `Latest`): every printed thread is built by
Fusion — its groove swept along the exact helix (§1) and cut / fused by Fusion's own booleans —
and every part checks:

| part | ΔV Fusion − datum (mm³) | bound `ε·A` | ΔA (mm²) | bound `ε·T` |
| --- | --- | --- | --- | --- |
| `plattenschraube` (M6 screw, through its flange — the closest) | +0.0239 | 0.0527 | −0.0009 | 0.068 |
| `einsatzmutter` (M10 nut, through-threaded; failed at 1e-6 before) | −0.0086 | 0.0821 | +0.0041 | 0.081 |
| `einsatz` | −0.0064 | 0.0926 | +0.0017 | 0.101 |
| `fadenfuehrung` | −0.0516 | 0.361 | +0.00002 | 0.252 |
| `pfosten_mitte_1` | −0.0679 | 1.634 | +0.0068 | 0.910 |
| `bein` | +0.0606 | 2.468 | +0.0076 | 0.401 |
| `kopf` (the head, 25 threads) | +0.0844 | 11.65 | +0.0648 | 3.629 |

What stays frozen:

- **Helix sweeps that are no printed thread** (`helix_path`): Fusion's sweep along a helix is
  right only for a small section (§1); the funnel's ramps came out 32 % short — a real shape
  error, not a tolerance. Only the sweeps inside a printed thread's subtree are built
  (`lower::part`). In the Verschalung: the four ramps of `trichter`.
- **Point-path sweeps** (`point_path`, a `sub_path` stretch — `rack_along`'s band): Fusion's
  fitted spline is another curve than datum's (`trichter`).
- **`segment_path` sweeps with a transition**: a clothoid is no sketch curve, and a fitted spline
  is another curve. A transition that is 0 at export but follows a parameter freezes too: moving
  the parameter would add curves. So does a `sub_path` of a segment path (which lines and arcs it
  holds changes with the parameters), and a path whose coordinates print more than 10 000 characters in one sketch: the
  script would not fit one call. Every other `segment_path` sweep is native (§1).
- **Lofts of polygon sections whose vertices lie at different fractions of their outlines**:
  Fusion's loft joins the sections by arc length, datum's vertex to vertex — another skin
  (measured 2026-12-17, the Zentrifuge funnel, a 96-gon lofted to a square of 96 points on the
  same rays: datum 568938 mm³, Fusion 572830 mm³). A scaled outline stays a loft
  (`lower::part` `loft_skin_differs`).
- Gears, imports, `pocket_to_fit`, insertion bevels / channels, `fillet_in`, joint geometry (§1).
- **Springs and flexible printed parts** (LANGUAGE.md §9.6): every installed spring — compression,
  extension, torsion, disc, wave spring, O-ring, a separate printed coil, a living hinge's web — is
  its own component (`DeformedElement`, MODEL.md §3.1) holding its exact operating body at the
  solved length, angle or squeeze, its occurrence at the solved seat pose (grounded, no joint); a
  host with an integral printed leaf is one frozen body with the leaf deflected; a living hinge is a
  rigid joint at its solved pose (`W0920`). Each body is `W0910`. No coil or seat binding follows a
  parameter, so the scripts guard every free parameter at its export value: the parameters script
  refuses a change (`frozen spring pose requires … at its export value; re-export to change it`) —
  re-export with `--set`. `--strict` refuses such an export (`E0920`).

`datum export … --target fusion --explain-frozen` lists exactly these (the Verschalung: the
eight `trichter` sweeps).

### 13.2 The frozen-data LIBRARY and packed data

A documents export writes `<design>.fusion.lib-NN.ts`: the first opens a library document
(attribute `datum` / `library` = the export's identity), each stores slices of the distinct
frozen data as attributes (`datum_lib`, `<key>#k`, `<key>#n` the count). The main script's
header lists them as `//   LIBRARY k: <file>`; `datum fusion-push` runs them FIRST, keeps the
document open (unsaved) while it builds the parts and closes it at the end. A part's
`D_<key>()` reads its data from there (`datumLib`) — an M6 hole cutter is shipped once for the
16 parts that cut it. Without the library (a single export), equal data is still carried once
per script and read by every body that uses it.

PACKED data (`brep::pack`, read by `datumUnpack`): `<tokens>|<base64>` — a number whose
shortest decimal form is at most 10 characters is that token, every other one an empty token
and its little-endian float64 in the base64 blob (exact both ways). The layout starts with a
table of rigid motions: a NURBS curve or surface whose poles are an earlier one's moved
rigidly (1e-9 mm, equal weights, multiplicities and normalized knots — a thread's turns) is
`(5 | 7, original, motion)`; a degree-1 two-pole curve between its own vertices is a line.
The M6 cutter: 14 278 numbers → 6 053 (68 of 75 NURBS faces and 32 of 77 NURBS edges copies);
what remains is mostly the intersection curves of the groove with the rod, which are not
congruent. Built in Fusion: a frozen M6 hole cut into a block, volume 1.3e-7, area 3e-7.

### 13.3 Fewer, larger features (`targets::fusion::fold`)

datum builds a placed body at its origin and then one move per `move` / `rotate` of the source.
The writer builds it where it ends up. A run of moves is read as one constant turn and then
one offset, each component a constant plus expressions — so a move by a parameter is folded
too, and the feature follows the parameter (a turn BY a parameter ends the run):

- a `box` / `cylinder` with a fixed footprint whose moves keep its axis vertical is ONE sketch
  at the final footprint and ONE extrude from the final bottom (`prismAt`; the start an
  `OffsetStartDefinition`, an expression when a parameter drives it);
- any other `box` / `cylinder` and a new extrude take the offset into their sketch's
  coordinates (dimensioned) and the extrude's start; a turn that takes the sketch plane to
  another coordinate plane puts the sketch there. Its axes are written beside the frame
  (`'+x-z'`): the frame's numbers are no structure (§14.2). A polygon of over 16 fixed
  vertices, an outline or an ellipse is not moved in its plane by a parameter (its move stays);
- a new revolve likewise, moved along its axis only;
- a frozen body is read at its final pose (`datumFrozenBody(…, m)`: every point and direction
  of the data moved, the copy motions conjugated);
- what is left of a run is one free move (`moveM`) and, when a parameter drives it, one
  translation.

A start along a sketch's normal counts in Fusion along ITS normal, whichever way the extrude
goes (measured on all three planes); a start of 0 that a parameter drives is fine.

Tools of a boolean: a chain of joins (or of cuts) of one body is ONE combine with every tool, at
the last one's place. Not of intersections: with several tools Fusion keeps what lies in any
of them. Upright boxes and cylinders with fixed footprints that are tools of the same join or
cut, have the same bottom and height and lie apart (their footprints' boxes, 1e-3 mm) are ONE
sketch and ONE extrude with a body each (`prismsAt`, which checks that Fusion found one profile
and one body per footprint). Touching footprints are not: their edges would cut each other's
profiles.

NOT folded: a tool into a cut extrude. A cut that misses its target is healthy as a combine and
a warning ("no target body") as an extrude, so a parameter that moves the tool off the part
would break the timeline's health (measured 2026-12-22).

A feature is taken only across features that touch none of its bodies, never across a thread or
a feature pattern (either may lie on any body). Operations are codes (`OP(k)`: 0 new, 1 join,
2 cut, 3 intersect), so the `const enum` member is spelled once.

### 13.4 Minified

Every written script is minified with oxc (`oxc_parser` + `oxc_codegen`, whitespace and
comments only — nothing is renamed and no type is stripped, §11 item 18); the leading `//`
lines (the mark, the run order) stay. The split into stages measures the MINIFIED size.
`--readable` writes the scripts as generated, for debugging (they may need more calls).

### 13.5 Pushing 66 scripts

`datum fusion-push` runs the library first, then every part in its own document (saved,
closed), then the assembly; ~2 s per call, the whole Verschalung in ~15 minutes. Twice a
call hung inside Fusion (a frozen body that builds in 2 s in a fresh session ran past 250 s
late in a long one); a session the command started and that gets stuck (a call over 240 s, a
lost engine) is replaced — a fresh session, the library (and the parameters document) open
again, the step from its start (§14.5). The MCP transport drops long polls now and then (`io: Peer
disconnected`); the wait is retried. `--keep-going` saves a part whose datum check fails (the
assembly needs every document) and ends `E0926` naming it. Since §14 every documents push runs
as an update of its folder (a new folder: every document new), so a push that stopped is resumed
by running the same command with `--folder <id>` / `--into <name>`: what is saved already is
skipped.

The v3 push (2026-12-02, folder `Hochhaus-Verschalung v3`, `--motion` at `lift()` and 4.6 mm):
59 scripts (1 library, 27 parts, 3 assembly, 2 motion), every part's check OK (the closest:
`plattenschraube`, 45 % of its volume bound), 150 joint origins (91 on rims, 56 on contact faces,
3 on a component origin: `fadenfuehrung`, whose B-rep datum cannot describe — an internal edge),
198 occurrences placed by 233 joints at datum's poses (worst 7e-15 mm) and both motion checks
within 5.3e-8 mm of datum's solve.

### 13.6 One parameter for several part documents (built 2026-12-03)

With one document per part, a parameter several parts use must be changeable in ONE place.
Fusion has no expression across documents; the headless way that works is a PARAMETERS document
the part documents DERIVE from:

1. `<design>.fusion.parameters.ts` (a documents export with free parameters,
   `documents::parameters_script`) opens a document stamped `datum` / `parameters` = the export's
   identity and adds every free, non-structural parameter as a FAVOURITE user parameter (the
   writer's Fusion name: `c.tb` → `c_tb`, attribute `datum` / `name` = `c.tb`, its comment the
   description, §3.4). `datum fusion-push` runs it
   after the library, saves it as `<name> parameters` into the folder and keeps it open while
   the parts build; it closes it before the assembly.
2. Every part script derives it first (`deriveParams(identity)`: `deriveFeatures.createInput(
   paramsDesign)`, `isIncludeFavoriteParameters = true`) — each favourite appears as a
   `DerivedParameter` `<name>_Ref` — and declares each free parameter as `<name>` = `<name>_Ref`
   (`paramRef`; `EmitOptions::parameters`). The part's own expressions read `<name>` as before.
3. A change: set the parameter in the parameters document, save and CLOSE it (a part reads a
   derived value only from the saved version, and only while the source is not open — measured:
   with the parameters document still open `updateAllReferences()` keeps `3 mm`, after closing it
   the part reads `4 mm`); open each part document, `updateAllReferences()`, `computeAll()`, save;
   then the assembly: bring every reference to its latest version ONE BY ONE
   (`documentReferences.item(i).getLatestVersion()` — the assembly's `updateAllReferences()`
   throws `An API Object refers to a deleted Object` once a referenced part was reloaded), take
   the document and its design again, `computeAll()`; the joints, which sit on the parts'
   geometry, carry every occurrence along.

**The parameter check** (`datum export … --documents --param-check name=value`, repeatable,
`documents::parameter_check_scripts`): datum lowers the design again at that value (its own
build of every part and its solve of every occurrence there) and writes the steps — `set`, `part
<name>` for every part that reads the parameter (a feature's or a joint origin's expression —
a part whose holes only MOVE keeps its volume and box, but its rims carry joints) or that datum
builds differently there, by its measurements or in a frozen body (`checkPart` against datum's
build at the value, 1e-4 mm surface tolerance; `checkFrozen` against the `frozen` stamps (§14.1) of
the bodies datum builds there when one is another, `checkLetters` against the `letters` stamps (§14.3)
of the texts: no parameter moves a frozen body or a letter, so such a part is reported not to follow,
also when it measures the same — a hole moved inside a frozen plate, only a cutting tool that got
longer, a label "21" for "12"; a part whose derived parameter has not caught up yet is
`datum: reference not updated` and retried by the runner), `assembly` (every occurrence against
datum's solve, 1e-4 mm / rotation entries 1e-6; not saved), `reset`, the parts `back`,
`assembly back` (saved at the exported value). The steps are listed in the parameters script's
header (`//   PCHECK k name=value <step>: <file>`; the main script's call has no room). `datum
fusion-push` runs them after the assembly is saved; `--checks-only --folder <id> --name <doc>
[--start-at k]` runs them (again) on a saved export. The runner puts the folder ids and the
document names into the steps' placeholders (`'@datum-parameters-doc@'`, …) as COMPLETE escaped
string literals (a document named `O'Brien` neither ends the string nor injects code; a
placeholder that is no literal of its own is refused before any step runs). Each step closes an
open copy of what it opens by name: a document of those names open with unsaved changes is
refused first (`E0929`), never discarded. Every step runs even when one does not follow; the run
then ends `E0926` naming the steps that did not. A step that FAILS sets its parameter back first
(§14.5).

**Measured: the Verschalung v4 push** (2026-12-03, folder `Hochhaus-Verschalung v4`, `Latest`):
`datum export montage.datum --target fusion --documents --no-references --fn lib::maschine --set
hub=0mm --param hub --param c.tb --param c.ty --param c.ll --param c.travel --motion
hub=9.278670439mm --motion hub=4.6mm --param-check c.tb=3.5mm --param-check c.ty=4mm
--param-check c.ll=15mm --param-check c.travel=6mm` — `c` is `lib`'s module context
(LANGUAGE.md §3.7), every other field of it a constant. 27 parts, every one saved and checked,
the assembly 198 occurrences / 233 joints at datum's poses (worst 7e-15 mm), the motion checks
`hub = 9.278670439mm` (5.3e-8 mm) and `4.6mm` (3.6e-10 mm) as in v3. The parameter checks:

| parameter | parts updated | every part = datum's build there (worst ΔV, of its bound) | assembly at the value | back |
| --- | --- | --- | --- | --- |
| `c.tb` 3 → 3.5 mm (board thickness) | 15 | yes (0.069 mm³, 4 %; boxes 4e-7 mm) | 197 of 198 at datum's solve; `pfostenplatte_b` 0.25 mm off | yes, 7e-15 mm |
| `c.ty` 3 → 4 mm (yoke plate) | 14 | yes (0.068 mm³, 59 %; 5e-7 mm) | all 198 (worst 5.2e-10 mm) | yes |
| `c.ll` 14 → 15 mm (link length) | 16 | yes (0.054 mm³, 4 %; 5e-7 mm) | 197 of 198; `pfostenplatte_b` 0.495 mm off | yes |
| `c.travel` 5.5 → 6 mm (board travel) | 16 | yes (0.084 mm³, 4 %; 4e-7 mm) | all 198 (datum's guide pose does not change) | yes |

`pfostenplatte_b` (the building-B post plate) is the one occurrence whose joint did not follow
a change of the post pivot radius `r_pp` (`c.tb`, `c.ll`). Its placing joint (a `panel_mount` to
`pfosten_mitte_1`) sat on contact FACES — the plate's top face, the post's collar — at each
face's centre key point plus constant offsets. The frames are constant in their parts, but the
plate face's outline is not: its openings for the posts 6..9 move with `r_pp`, so the face's
centre moved and took the joint origin along (datum's own model had it right: no `W0920`
for `c.tb` / `c.ll`). Fixed in the exporter (JOINTS.md §5): a joint origin on a face now sits at
the component origin projected onto the face, its in-plane offsets the frame's expressions. Each
check took 8–11 minutes (one engine restart, resumed with `--checks-only --start-at`).

**Measured: the Verschalung v5 push** (2026-12-03, folder `Hochhaus-Verschalung v5`, `Latest`,
the same export command, every part built fresh by the current exporter): 27 parts, every one
saved and checked (all 27 part checks printed; the closest `kopf`, 0.084 mm³), 150 joint origins
(91 on rims, 56 on faces, 3 on the component origin: `fadenfuehrung`), the assembly 198
occurrences / 233 joints at datum's poses (worst 7e-15 mm), the motion checks `hub =
9.278670439mm` (5.3e-8 mm) and `4.6mm` (3.6e-10 mm). The parameter checks — every occurrence
at datum's solve at the value, and back:

| parameter | parts updated | worst part ΔV (of its bound) | assembly at the value | back |
| --- | --- | --- | --- | --- |
| `c.tb` 3 → 3.5 mm | 15 | 0.069 mm³ (4 %) | all 198 (worst 6.8e-13 mm) | all 198, 7e-15 mm |
| `c.ty` 3 → 4 mm | 14 | 0.032 mm³ (59 %) | all 198 (5.2e-10 mm) | all 198, 7e-15 mm |
| `c.ll` 14 → 15 mm | 16 | 0.068 mm³ (4 %) | all 198 (2.6e-10 mm) | all 198, 7e-15 mm |
| `c.travel` 5.5 → 6 mm | 16 | 0.068 mm³ (4 %) | all 198 (7e-15 mm) | all 198, 7e-15 mm |

Five runs needed `--checks-only --start-at` again: the first part step after a `set` / `reset`
twice failed `An API Object refers to a deleted Object`, twice `openDoc` failed
`InternalValidationError : status.isOk() && files` (cloud data), once the transport dropped
(`io: Peer disconnected`) — each step passed when run again.

### 13.7 A Fusion on this machine: `--local` (built 2026-12-22)

`datum fusion-push --local` runs the same push through the MCP server of a desktop Fusion
instead of a cloud engine: no login, no engine to start, no cloud quota. Turn it on in Fusion
under Preferences → General → API → Fusion MCP Server. It listens on
`http://127.0.0.1:27182/mcp`; Fusion may take another port (62379 after a restart, seen
2026-12-22). `DATUM_FUSION_LOCAL_URL` gives another address, also for a port forwarded from a
virtual machine. The Autodesk token is never sent to it.

The generated scripts are the same. What differs, measured with Fusion 2707.1.38
(`fusion_push/desktop.rs`):

- A script is run by the tool `fusion_mcp_execute`; it must import `adsk` itself, and the
  reply is `{ success, message, result | error }`. One of 500 KB runs, one of 2 MB is refused
  (HTTP 413).
- The server closes a connection after 5 requests, so every request gets its own.
- A call costs about 0.5 s before the script starts (the TypeScript check), so a part is
  stamped, saved and closed in ONE call, and the stages the export cut for the cloud's 30 KB
  are one again: the push sends the part's whole build (its RESUME script, minified, in a
  temporary folder) when that is at most 200 KB (`DATUM_FUSION_CALL_BYTES`). The
  centrifuge's largest part is one script of 79 KB.
- `save()` / `saveAs()` return at once and Fusion uploads in the background, also of a
  document closed meanwhile. A new file has a local path as its id until then. The push goes
  on building and waits for every upload where something needs the documents: after the
  parameters document, before the assembly, before the final step. An upload that never
  arrives is an error naming the document. Meanwhile a folder lists the local copy as well (a
  path for its id), for a while beside the uploaded file: a scan drops it then, and waits for
  one that has no uploaded file yet.
- Closing AND opening a document in one script can crash Fusion. An unknown
  `executeTextCommand` opens a dialog, and no script runs until somebody closes it.
- An insert into an assembly, a new or a cleared one, now and then fails with
  `InternalValidationError : group` and works a moment later: the step is run again after 2 s,
  at most 10 times.
- A script that lets Fusion handle its events (`adsk.doEvents()`) can have the NEXT script run
  inside it; one that closed the documents it was working on crashed Fusion. No script of a
  push waits: uploads are asked for in short calls, 0.3 s apart.
- It is the user's own Fusion: it is never stopped or replaced, and a document with someone's
  unsaved changes is refused, never closed (§14.5) — also one that somebody changes while the
  push runs. You can look at other documents meanwhile: every step first makes ITS document the
  active one (a new one by the mark `datum` / `run` it gets as it is made) and stops when
  that is not open any more. A push of a documents export that fails closes what it left unfinished: designs this very
  run made and never saved, and its own changed copies of saved documents.
- **A part can lose its link to the parameters document.** Opened while that document is open
  in the session and then saved, a part that was not saved again since its build keeps its
  derived parameters, but its derive feature says `reference not found` from then on: no update
  reaches it any more, and Fusion says nothing (measured with a part of three boxes, eight
  orders of opening, building and saving). The part opened FIRST keeps the link, also when the
  parameters document is opened after it. The cloud does the same (measured 2026-12-23, below).
  So with both an edit in place (§14.3), whose scratch build holds the parameters document open,
  opens the part before it; a resumed rebuild closes the parameters document first; and the scan
  of a push (§14.2) finds a part whose link is lost already and rebuilds it whole, which derives
  anew. Right after opening, `documentReferences` is empty also for a part whose link is whole,
  and `documentReference` of its derive feature says `InternalValidationError : doc`; only
  `reference not found` is a lost link.
- A German Fusion spells a number with an exponent `-2.35E-10 mm` while the document is open and
  `-2,35E-10 mm` after it was closed and opened again. The signature that tells whether somebody
  edited a document (§14.1) reads both as the same.
- A part whose save went through but whose reply was lost is found in its folder, not made a
  second time. The parameter checks wait for the upload of what a step saved before the next one
  reads it, and every step closes what it opens in a call of its own first.

**The lost link in the cloud**, measured 2026-12-23 (cloud `Latest`, a design of two parts and one
parameter `s` = 30 mm; read in a call of its own after opening the saved part, then `s` set to
36 mm in the parameters document, saved, and the part's references updated):

| the part | `documentReference` of its derive | after `s` = 36 mm |
| --- | --- | --- |
| as built, never saved again | `InternalValidationError : doc` | follows (36 mm, 6480 → 7680 mm³) |
| edited in place, the parameters document opened first (the order of v0.39.0.0) | `reference not found` | stays (30 mm, 6560 mm³), also after `updateAllReferences()` |
| edited in place, the part opened first | `InternalValidationError : doc` | follows (36 mm, 6560 → 7760 mm³) |
| edited in place twice, then a resumed rebuild | `InternalValidationError : doc` after each | follows (36 mm, 6512 → 7712 mm³) |
| resumed right after its build, after another part's whole rebuild | `InternalValidationError : doc` | follows (36 mm, 2816 → 3392 mm³) |
| lost, then pushed again with nothing changed | `InternalValidationError : doc` | follows (36 mm, 6560 → 7760 mm³) |

**What a change costs.** Every call that changes a design takes longer the larger the design
is: a dimension 5–9 ms in an empty document, 65–100 ms at 240 timeline items (rolled-back ones
included). The number of parameters, hidden bodies or another document in front make no
difference (400 user parameters and no timeline: 5 ms). So:

- a body is built where it ends up instead of being moved there, and blocks alike are one
  feature (§13.3): the MSUP centrifuge's 14 parts went from 941 timeline items to 499;
- the dimensions of a sketch are set in one `Design.modifyParameters` call with the solver
  held (20 of them: 5 ms each instead of 55 ms); the result is checked, and a sketch that did
  not end where it should is drawn again pin by pin; the offsets of a joint origin likewise;
- a part is cleared for its rebuild by deleting its timeline as ONE group (143 items: 0.5 s
  instead of 8.7 s), its joint origins kept;
- parts that will be wiped anyway are cleared before the first one is built, so the
  parameters document is opened once and not once per part.

**What asks Autodesk's server.** `DataFile.hasOutofDateChildReferences` (0.3 s per document)
and `Data.findFileById` (0.25 s) do, every time; a folder's listing gives every file's version
at once. So a saved document's record (§14.2) holds the versions of the documents it uses, and
the scan takes a document as known when the listing shows it and all of those at these versions
— the rest it opens as before. Opening a document takes 2–4 s, whatever is in it.

## 14. Updating a pushed folder: incremental `fusion-push` (built 2026-12-03)

For a larger project where only part of the machine is designed in datum and other documents in
Fusion insert datum's parts: when the datum source changes, the SAME Fusion documents are brought
up to date — never deleted and pushed again — so an assembly outside datum that inserts one keeps
its reference and just shows "a newer version is available".

```sh
datum export montage.datum --target fusion --documents … -o export/
datum fusion-push export/<design>.fusion.ts --project "<project>" --into "<folder>"   # by name
datum fusion-push export/<design>.fusion.ts --folder <folder id>                       # by id
datum fusion-push … --dry-run      # print the plan, change nothing
datum fusion-push … --force        # rebuild what is refused otherwise (E0929): edited in Fusion, an old export
```

Every documents push is such an update: without `--folder` / `--into` it makes a new folder in
`--project` and every document is new. A push that stopped (an error, a lost engine, an expired
login) is resumed by running the same command again — what is saved and stamped already is
`unchanged` the second time. (`--start-at` applies only to `--checks-only`.)

The files of the export are read once, all of them before Fusion is asked for anything
(`fusion_push/files.rs`); one that cannot be read ends the push there (`E0925`). So does one that is no
longer what was read when all of them have been: the next export was being written there, and what was
read would be a mix of two (`the export was written anew while it was read; push again`). Once Fusion is
asked, the next export may be written into the same folder: the push goes on with the files it checked, and
stamps each document with what it was built from. The push after it brings the new export.

`--dry-run` changes nothing in Fusion: it makes no project, no folder, no tree root and saves
nothing (a missing `--project` of a `--tree` dry run is reported, the plan then all `new`). It
is refused (`E0925`, before Fusion is reached) where it has no plan to print: a single-document
export (it would be built and saved) and `--checks-only` (the checks save versions). `--into`
only LOOKS UP its project — a missing one is `E0956`, never made; only a push that really
writes (`--project` alone, `--tree`) makes a missing project in the active hub.

### 14.1 Identity and fingerprints

The export writes one manifest line per document into its main script's header
(`// DATUM-DOC {json}`, `targets::fusion::sync::manifest_line`), and `fusion-push` stamps the same
values as design attributes (group `datum`) on every document it saves:

| attribute | what |
| --- | --- |
| `key` | the datum IDENTITY: a named part's naming site `name:<file>:<fn>:<binding>` (LANGUAGE.md §7.5 — a rename via `datum names rename` keeps it), else its first occurrence's member path `member:<path>`; `parameters`; `assembly` |
| `fp` | the FINGERPRINT: FNV-1a 64 of the document's scripts in run order, comment lines and the export identities left out (they hash the whole model), the values every parameter is declared with masked (its user-parameter COMMENT, §3.4, is kept: a changed description changes `fp`) — plus `name=value` of the parameters the part actually reads (a feature's or a joint origin's expression) |
| `structure` | what the scripts BUILD, read as a syntax tree (`sync::structure_masking`): every top-level statement but datum's helpers (a declaration of a name the prelude or the frozen-body runtime declares: a datum upgrade that changes a helper is an update, checked) — the build, each frozen body and its data key, every data table (the assembly's insert / joint / check rows, the member table); the part's own name, the joint origins' names and keys and the group marks (`TLM(…)`, §14.3) left out. A number is masked only where an explicit ALLOW-LIST says an update of the parameters changes it or only a check reads it: a declared value, expected value and comment (`paramRef`, `param`), a sketch's default coordinates and sizes beside their expressions (`rect`, `circle`, `ellipse`, `poly`, `chain`, `halfDisc`, `hole`, `pathCircle`), a sketch frame and an angled plane's normal, an edge's or face's KEY point beside the expressions it follows (`edgeByKey`, `faceByKey`, §5 — picked once on the default geometry, then Fusion's topology naming carries the entity through a parameter change), a joint origin's ANCHOR (its rim or face point, normal and radius — the entity it sits on, picked like a key) and its frame at the export values (origin, z, x — every update checks each joint origin is at datum's frame to 1e-4 mm), datum's measured build (`checkPart`), an occurrence's pose in the insert / check / motion rows and a part's box (every update checks them). Every other number is structure — a constant box placed by `prismAt`, a fixed polygon (`polyAt`), a merged move (`moveM`), a frozen body's pose, a helix, a spline, a key's expressions, direction and normal (another edge or face picked, also the mirror one of a symmetric box), a key without its expressions (an older script), a joint origin's anchor KIND (rim, face, component origin) and offset expressions, a joint's rows, document, kind, axis, twist and limits, a helper added later: a constant moved in datum, a joint changed, a part renamed or replaced in the assembly → `rebuild`. A keyed edge or face, or a joint origin's entity, that a change makes ANOTHER entity while the structure stays the same is caught on the update: `checkPart` (solids, volume, area, box to 1e-4 mm) and the joint-origin check fail, and the part is rebuilt. The rows of a table cut between scripts count as one run (where the cut falls is no structure; where a part's BUILD is cut between stage scripts is — a parameter that grows a part's script past the size of one call is a rebuild). Equal while only VALUES or DESCRIPTIONS moved. Stamped with its RECIPE: `s2:<hash>` (`sync::STRUCTURE_RECIPE`); a stored structure by another recipe — an older datum's, untagged — or none is not compared: such a document stays `unchanged` while its scripts are (a part: `fp` equal, and its faces compared, `parts` below; the assembly: `fp` and `parts` equal, no reference out of date), else it is planned as a `rebuild` and stamped `s2:` — a part edited in place first (§14.3, keeping its faces and joint origins), the assembly's joints and occurrences deleted and inserted again (§14.2). An update's checks cannot see every change (a hole moved inside a plate keeps solids, volume, area and box), so such a document is never only updated. |
| `sig` | the document's SIGNATURE when datum saved it, `2:<hash>`: its timeline items (name, kind, suppressed; a derive and an occurrence by kind only — their names carry the referenced document's name and version, which a rename or a new version of a part changes), its user and model parameters' expressions, its counts — the hand-edit check; a signature by another recipe (`2:` is the version) is not compared |
| `parts` | the assembly: the hash of every part's and the parameters document's `fp` it was saved with. A part: what is known of its faces. Its `fp`: every face lies where datum's build has it, because datum built the part whole and its check passed, or held each face against a new build (§14.3). `failed <fp>`: datum built it whole, and `--keep-going` saved it although its check failed. Anything but `fp`, and the part is compared once more, whatever else is equal. (The name is the assembly's because every datum before this stamp removes `parts` from a part it saves, so the stamp never outlives a push that did not compare.) |
| `frozen` | NOT on the design: on the base feature of each frozen body and surface sheet, the STAMP of its exact geometry, `f1:<hash>` (`brep::frozen_stamp`): FNV-1a 64 over every number of its data and of the pose it is built at (§13.3), written by the build that makes the body. An update, an edit in place and a parameter check compare it (§14.2, §14.3, §13.6): a hole moved inside a frozen plate keeps solids, volume, area and box, so no measurement tells it. |

Each joint origin is named after datum's SOURCE (`documents::joint_sites`, JOINTS.md §5):
`datum:<key>`, the key the face its interface is provided on — `provide(kopf.auflage, …)` →
`auflage` — with the interface's index among the interfaces of that face where the face carries
several (a loop's `provide(kopf.auflage, …, kt.auflagen[i])` → `auflage_0` … `auflage_15`), a
printed screw's hole / thread `hole_1`, `thread_1`, … (numbered within the part), a
fastener's own frame the connector kind (`bolted`), a panel nut's `<hole>_nut` / `nut`; a key
another frame of the same part already has gets the joint kind appended (`sitz_revolute`), then
a counter. The joint origin carries `datum` / `site` = that key and `datum` / `attach` = a note
that it is datum's stable attach point. Every update and rebuild finds the joint origin by its
key — so its NAME never moves to another frame when connectors are added or removed (with
`datum:<k>` it did: the entity stayed, the counter shifted). A document pushed before (keys
`<joint>#base` / `<joint>#placed`, names `datum:<k>`) is found by that older key, else by the
older name, and renamed in place (§14.4).

### 14.2 What happens to each document

`fusion-push` lists the folder, checks open documents for unsaved changes and
reads the saved versions. It opens designs invisibly in batches to read datum
attributes, compare signatures and check references. It then prints the plan
from `fusion_sync.rs`. Before reading the designs, the runner refuses any
document open in the session with UNSAVED changes
(`E0929`: `document <name> has unsaved changes in Fusion — save or close it first`, also in a
dry run) — datum never closes it, which would discard the changes, nor plans from an unsaved
copy. Only datum's OWN unfinished copy is closed unsaved instead (also in a dry run: the plan
reads the saved version; and only when nothing is refused): every datum script that changes a
saved document — an update, an edit in place, the wipe of a rebuild, a resumed rebuild, the
assembly's update, the parameters document's update, a parameter-check step, the stamp before a
save — first stamps it `datum` / `work` = the version it opened (`sync::WORK_FN`; the wipe's
`datum` / `rebuild` likewise), right after opening it and again once its references are up to date. A run in a reused session
(`--session`, `--keep-session`) that stopped while changing a document (`E0930`, a lost engine,
a failed check) leaves such a copy; the next run recognises it by that stamp naming its file's
LATEST version (`sync::LEFTOVER_FN`) and closes it (`note: closed datum's own unfinished copy of
… unsaved`) — running the same command again goes on. A stamp saved into a version names an
older version than the one it is in, so a later edit of that document — a user's — is never
taken for datum's.

The parameters document is CLOSED before the updates and after the rebuilds (a part reads a
derived value only from the saved version of a closed source, §13.6): only THIS export's — by
the ids the plan matched, else its stamp `<stem>.<tag> (…)`, in a tree its scope — and only
without unsaved changes, or when datum opened it itself in this run, or datum's own unfinished
copy. Another export's parameters document open in the session is never touched; one of this
export's with someone's unsaved changes stops the push (`E0929`: `this export's document … is
open in the session with unsaved changes — save or close it in Fusion, then run the same
command again`; what the run saved stays).

Only THIS export's documents are candidates (`fusion_sync::owner`): the identities `assembly`,
`parameters` and `member:<path>` are the same in every export, so a document is this export's
only when its tree scope (`datum` / `scope`, §15.3) is this export's or — without a scope (a
flat push, an older export) — its export stamp names this export: `datum` / `export` (the
parameters document's `datum` / `parameters`) is `<stem>.<tag> (…) <hash>` or
`<stem>.<part>.<tag> (…) <hash>`, and `<stem>.<tag>` must be this export's. Another export's
document — of another design pushed flat into the same folder, or found by a `--tree /` scan
over a flat push — is never matched, renamed, rebuilt or reported; a wanted name that is one of
its names is refused (`E0929`). A datum document without a readable export stamp is adopted
only with `--force` (refused, `E0929`, when it carries a wanted identity or name). The `<stem>`
is the export's model name — the root's part name, else its function's name — so a FLAT folder
whose root was renamed since holds another export's documents for the push (refused where the
names meet); a tree push finds them by their scope (the root's naming site, which a rename
keeps):

| the folder holds … | action | Fusion |
| --- | --- | --- |
| the document, `fp` equal | `unchanged` | untouched — no new version (renamed when its name changed: `DataFile.name`, no version) |
| a part, `fp` or `structure` equal, but not known to have every face in place (its `parts` stamp is not its `fp`: a datum before this check saved it, or its own check failed) | `rebuild` | ONCE: held against a scratch build (§14.3). Every face the same: stamped and saved as a new version (`compared face by face`), the assembly then updated. Else rebuilt whole. The scratch build fails the part's check: the push stops, `E0926`; with `--keep-going` the part is rebuilt whole, saved and named at the end, or left as it is when it holds that very build already (`failed <fp>`) |
| a part that is to be rebuilt and could be edited in place or compared, and the export has no EDIT script that compares its faces (an export by datum v0.36.0.0 or older) | refused | `E0929` before anything changes, naming the parts: export again. `--force`: resumed or rebuilt whole. A part whose update turns out not to follow stops the push there, itself untouched |
| a part, `structure` equal, `fp` not (parameter values it reads, a parameter's description — §3.4 —, or a rename) | `update` | its references brought to the latest PARAMETERS document (its `<name>_Ref` take the new comments with them), every declared user parameter's comment set (`setComments`, also stamping `datum` / `name` on a document of an older export), recomputed, checked (`checkPart` 1e-4 mm, every frozen body's `frozen` and every text's `letters` stamp the export's, every joint origin at datum's frame), stamped, renamed, saved: a NEW VERSION, timeline untouched. Does not follow (a check or a stale reference) → `rebuild` (`part … does not follow by an update (…) — rebuilt`: edited in place first, §14.3); a rebuild whose check fails stops the push, `E0926` (`--keep-going`: saved with `parts` = `failed <fp>` and named at the end; the next push compares it again) |
| a part, `structure` differs (its geometry changed) — or stamped by an older datum (another recipe, §14.1: not compared), `fp` not | `rebuild` | the SAME document, a NEW VERSION, in the first of these that follows (§14.3): EDITED in place (the same timeline structure: the new values set), else RESUMED (the timeline kept up to the first group of the build that changed), else rebuilt whole |
| a part whose link to the parameters document is lost (§13.7), whatever else is equal | `rebuild` | rebuilt whole (§14.3, 3.), the only way to a new link: no edit in place, no resumed rebuild, no waiting for a value that never comes. `--dry-run` names it (`its link to the parameters document is lost`). A joint outside datum on a raw face of it breaks, one on a `datum:<name>` joint origin stays (§14.4) |
| the parameters document, `fp` differs | `update` | every free parameter — found by its `datum` / `name` attribute, else an older export's `datum: <name>` comment — set to its value and its COMMENT (§3.4) and stamped with the attribute (a new one added; one the export no longer has kept and reported), stamped, saved: a new version |
| the assembly, `fp` and `parts` equal, no reference out of date | `unchanged` | untouched |
| the assembly, `structure` equal | `update` | references to the latest versions one by one, recomputed, its CHECK and MOTION scripts run on it (every occurrence at datum's pose), saved; a check that fails → `rebuild` (a rebuild whose check fails: `E0926`) |
| the assembly, `structure` differs (parts added / removed, other joints) — or stamped by an older datum (§14.1: not compared), its `fp` or `parts` changed or a reference out of date | `rebuild` | every joint and occurrence deleted, the INSERT / JOINTS / CHECK / MOTION scripts run in it, saved: a new version |
| no document of that identity | `new` | a new document (its name must be free, else `E0928` / `E0929`) |
| a document of this export the export no longer has | — | NEVER deleted: a `note:` names it |
| a document that does not open in the scan (an outside assembly whose references cannot load, a file still uploading: `invalid id`) | — | a `note:`; treated as a document outside datum (never changed; its name is taken) |
| a datum document whose signature differs from the stamped one | refused | `E0929` (nothing changed) — `--force`: rebuilt, the edit stays in its version history |
| a document of an older export (no `key`) | `update` | adopted: matched by its stamp (`datum` / `export` = `<stem>.<comp>.fusion (component #<i> <comp>) …` with this export's `<stem>`, the component name the export gave before part names — `legacy` in the manifest), checked, stamped, renamed; does not follow → `rebuild`. The next push compares its faces, as in the second row |
| a document of ANOTHER export (another scope, or an export stamp naming another export) | — | untouched, not reported; its name taken (`E0929`) — also with `--force` |
| a datum document without an export stamp | refused | `E0929` when it carries a wanted identity or name — `--force`: adopted as this export's |
| a document open in the session with unsaved changes | refused | `E0929` before anything is read — never closed (that would discard the changes); datum's own unfinished copy (stamped `datum` / `work` or `rebuild` at its file's latest version) is closed unsaved instead |

Order: the parameters document; the updates (the parameters document CLOSED — a part reads a
derived value only from the saved version of a closed source, §13.6); the rebuilds and new parts
(the parameters document open for the derive); the assembly; the parameter checks of the export
(§13.6) when the parameters document or a part changed. (A part that was only compared did not, nor did an
assembly that only took new versions.) A run ends `new versions: n — <documents>` or `up to date: no
document changed`.

#### Measuring push time and reusing a folder scan

The `fusion-push elapsed` line on stderr measures the command from connecting
through final checks and session shutdown, including retries, waiting for Fusion,
document transfers and saves. Compare the same starting versions, script options
and session policy. A second push into an already updated folder measures a
different workload. The individual `ran` lines omit much of that time.

A clean scan stores one metadata record per file under
`$XDG_CACHE_HOME/datum/fusion` (default `~/.cache/datum/fusion`). Set
`DATUM_FUSION_SCAN_CACHE` to another directory or `off`. Custom MCP endpoints
require an explicit directory to enable reuse. A hit requires the same file ID,
name, version number, Fusion version and cloud version ID, the file closed and at
its latest version, and every document it uses listed in the folder at the version
it uses (read from the saved file where the open document lists none, §13.7). A changed version, an unreadable record, a visible sketch, a signature
mismatch, a lost link or a record that does not say whether the link is lost (a datum before that
check wrote it) requires a fresh scan. An assembly's record is kept only when datum itself
saved it; one that a scan read is walked again. The cache holds no geometry or login
data. The unsaved-change check always reads the open documents, and the final check
asks Fusion itself: about every document when the push saved one in its final step,
else about the assembly, which uses them all.

The runner sends the frozen-body library only when a part being built reads it
or lacks a readable build script. New sketches batch polygon drawing and try
solving point dimensions together. The script restores computation before
checking vertex positions and retains the incremental pin orders as fallbacks.

### 14.3 Rebuilding a part in its own document

Before opening a scratch document, the runner compares the number of saved
build groups with the readable part script and compares the sequence of
extrudes (including `prismAt`), revolves, sweeps, lofts and threads seen while
reading the timeline signature. A mismatch goes straight to the resumed or
whole rebuild. A group can contain several timeline items. A matching sequence
and group count allow a checked edit even when a literal dimension changed
the `structure` fingerprint. With incomplete evidence, a difference between
comparable structure stamps skips the scratch build. The plan reports this in
`--dry-run`. These comparisons never approve an edit or an update by themselves.

A changed part keeps as much of its timeline as follows datum's new build — every face a kept
feature makes stays the ENTITY an outside joint on that raw face holds (§14.4: a rebuild that
wipes the timeline makes every face new, even one datum did not change). `fusion-push` tries, in
this order:

**1. EDIT in place** (`<part>.edit.ts`, `sync::part_edit_script`; `edited in place`): the part's
scripts build it afresh in a SCRATCH document (stamped `datum` / `scratch`, never saved), the part
itself opened before the parameters document (else it loses its link to it, §13.7); then —
the parameters document closed — the edit script compares the two timelines up to the `datum Z
up` move: the same kinds of items, sketches with the same numbers of points, curves,
constraints, dimensions and profiles, features with the same bodies and dimensions (by owner
and role). The same structure: it sets in the existing document every user parameter's and
dimension's expression, moves every sketch point to the new build's position, sets every
circle's radius and every free move's transform that differ, renames sketches and bodies as the
new build names them, recomputes and checks that every sketch point followed and that every face
of the finished bodies lies where the new build has it (kind, area and centroid, to 1e-4 mm;
`datum: not editable: …` otherwise: what a fillet, a chamfer or a shell takes is no value the edit
sets, and moved to an equal corner it keeps solids, volume, area and box — v0.36.0.0 stamped such a
part current with the fillet at the old corner, measured 2026-12-23);
then the datum check (§12); every joint origin the edit carried to datum's frame (1e-4 mm) is
renamed and stamped by its key, only one missing or elsewhere re-pointed (each re-point rolls the
timeline twice: 25 joint origins re-pointed on the Verschalung's head ran over the 240 s a call
may take); the build's group marks copied from the scratch build; saved. Fusion
carries every face along, as for a parameter change: a dimension or a constant changed in datum
(a tab 12 → 14 mm, a hole moved) keeps EVERY face — measured, §14.4. Anything else (another
structure, a check that fails, an error) closes the document unsaved and goes on with 2.

A FROZEN body has no values to set, so before anything is set its exact geometry must be the new
build's already: the `frozen` stamp (§14.1) of each base feature equal in both timelines, else
`datum: not editable: frozen body … changed`. An unchanged one does not stop the edit of another
feature. Nor have the letters of a text (§4.3): the sketch that holds them is stamped with their
hash (`datum` / `letters`), and other letters, or the same ones elsewhere, are
`datum: not editable: the letters of sketch … changed`. The part is then rebuilt from the group that
draws them on (2.).

A document saved by datum v0.36.0.0 or older has no such stamp, and its frozen bodies may be old
ones although the document is stamped current (the edit compared their volume and area only). An
update of it stops with `datum check: part … was saved by a datum that did not stamp the exact geometry
of its frozen body …`, and the part is compared with a new build ONCE, as every part of such a datum is
(below): the bodies its base features
hold (`BaseFeature.sourceBodies`) with the new build's, by the numbers that DEFINE every face (a
plane's normal, a cylinder's, cone's, sphere's or torus's place, axis and radii, a NURBS surface's
poles, weights and knots; beside its area, centroid and side) and every edge (a circle's or arc's,
a NURBS curve's; beside its length and ends), points to 1e-5 mm, directions, weights and knots to
1e-9. Measures alone do not do: a free-form face and its mirror image can share area, centroid and
edges. The same: edited in place, every face kept, and stamped (`frozen_compared` in the reply). Not
the same, or Fusion does not give one of these: rebuilt. Parts without a frozen body are not touched
by this.

**Measured** in a desktop Fusion (`--local`, 2026-12-23) with a frozen plate, an imported STEP with a
block fused on, whose hole moves by 16 mm (solids, volume, area and box stay): v0.36.0.0 edited it in
place and stamped it current with the hole at the old place. Now it is rebuilt with the hole at the new
place, also the document v0.36.0.0 had saved wrong (`… changed (saved without a stamp: compared face
by face)`). A change of the block alone is an edit in place, for a stamped document as for one of
v0.36.0.0, there also with a plate of spline faces and edges. So `attributes` of a `BaseFeature`,
[`BaseFeature.sourceBodies`](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_BaseFeature_sourceBodies.htm)
and `getData()` of a
[`NurbsSurface`](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/core_NurbsSurface_getData.htm)
and a [`NurbsCurve3D`](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/core_NurbsCurve3D_getData.htm)
do what the script expects. Offline only, against a fake of the objects used
(`cargo test -p datum-param --test fusion_frozen_edit -- --ignored`, needs node): a parameter check
that finds another frozen body, and a resumed rebuild past one.

**A part saved before every face was compared.** Datum v0.36.0.0 and older edited parts in place without
the comparison of the finished faces: a fillet could stay at its old corner, and the part was stamped
current, group marks included. No number of the scan tells such a part from a right one, so each part
document says itself that it was compared (`parts`, §14.1). One that does not is held against a scratch
build once, also when nothing changed in datum. That costs one build per part and makes a new version of
it, which carries the stamp. A part with the wrong face is rebuilt whole, not resumed: the marks before the
face are those of the right build. For the same reason a CHANGED part without the stamp is rebuilt whole
when its edit in place does not follow, and an outside joint on a raw face of it breaks (one on a
`datum:<name>` joint origin stays). To avoid that, push the export the folder holds once before you change the
design. The comparison is that of 1., in the EDIT script of an export by datum v0.36.1.0 or later. An
older export cannot compare: where a part of the folder needs it, the push ends with `E0929` before
anything changes, and the design has to be exported again (§14.2). A new folder, a part that was
compared and is unchanged, and new values need no comparison and take an older export too.
(`datum-cli/tests/cli_fusion_push.rs` shows the plan and the stamps against a stand-in; the comparison
itself was measured in a desktop Fusion on 2026-12-23, below 1.)

**2. RESUMED rebuild** (`<part>.resume.ts`, `stages::with_marks` / `resume_stages`;
`resumed at mark g of n`): every part script carries a MARK statement
`TLM(g, 'hash')` (with a third argument `true` for the last mark of a call) before each group of statements a stage boundary may fall between (the
splitter's groups, §13) that builds something (calls a function on a component): at run time it
records the hash of the build BEFORE it — the setup with the declared parameter values, the
export identities and the body-slot declarations left out, then every statement, a frozen body's
with the key of its data — and the timeline position where it stands (`datum` / `marks`,
`[g, hash, markerPosition]`). Each stage writes
the accumulated marks once at its last mark. A resumed stage replaces the
old suffix starting at its first mark. Body names used to recover slots are
read once per component at the beginning of a stage. If the first hash already
differs in the scan, the runner skips opening the document to search for a
prefix. A forced rebuild after a manual edit keeps no prefix. Otherwise it
compares the document's marks with the export's hashes: the timeline is kept up to the last
mark whose hash did not change (the joint origins
detached), everything after it deleted, the marker set there, the document stamped with the
export identity and `datum` / `stage` = `1`, and the build's remaining groups run as STAGE
scripts (the push makes them, names them `<part>.resume-NN.ts` and writes them nowhere) that take back what they need of the
kept groups from the document — the body slots by their bodies' names, the parameter names from
their `datum` / `name` attributes (an older document's `datum: <name>` comments) — exactly as a
later stage of a split build does. (The parameters are declared in the first group, comments
included: a changed description changes its hash, so such a rebuild is the EDIT above, which
copies every user parameter's comment from the new build, or a whole one.) A feature added at the end, a
hole added, a feature removed or inserted: every face of the groups before the change stays.
Not possible (the first group changed, no marks — a document saved before them —, the rest does
not split, a part whose frozen bodies need data scripts): 3. An UPDATE that follows rewrites the
marks' hashes to the export's (the same structure: the same groups). Marks saved by datum v0.36.0.0
or older leave the frozen data out, so no group after a frozen body is kept by them: push the
unchanged design once after the upgrade, which renews them (the comparison above).

**3. Rebuilt whole** — it keeps the JointOrigin ENTITIES, so every outside joint on a
`datum:<key>` survives (measured, §14.4):

1. the document opened; its references brought up to date (with the parameters document closed);
   every joint origin detached — rolled to, its geometry set to the component origin, axes,
   flip, angle and offsets cleared — and every other timeline item deleted (one call);
2. every parameter deleted — in a call of its own: the derive's parameters turn into plain
   parameters only after the call that deleted the derive, and a copy left behind takes the name
   `<p>_Ref` the new derive needs (the derive then makes `<p>_Ref1` and the part follows a
   constant: found by the update check, 2026-12-03); datum's data attributes removed, the
   timeline marker to the START, the design stamped `datum` / `rebuild` (= its file's version:
   a run that stops before the build leaves datum's own copy, closed unsaved by the next run,
   §14.2);
3. the part's scripts run with their `app.documents.add(…)` replaced by `sync::IN_PLACE` (the
   stamp must be there, it is consumed): everything is built BEFORE the kept joint origins;
4. `jointOrigins` (the prelude) re-points each kept joint origin found by its site key (an older
   document's by its older key, else its name — §14.4): rolled to just before it, the helper sketches made there, its
   geometry (rim, the projected component origin on a face, or the component origin), axes,
   flip, angle and offsets set, rolled past it and checked to 1e-4 mm; a new frame gets a new
   joint origin; a joint origin no frame uses any more is deleted and reported (`joint origins
   kept (re-pointed): n; removed …`);
5. the datum check (§12), stamped, saved with `MCP.Documents save` — a NEW VERSION of the same
   file.

Measured Fusion facts this rests on (cloud `Latest`, 2026-12-03): a `JointOrigin`'s `geometry`,
`xAxisEntity`, `zAxisEntity` and `isFlipped` are settable, its angle and offsets are model
parameters; it can only be edited with the timeline rolled to just before it
(`timelineObject.rollTo(true)`, "Cannot be edited before rolling back" otherwise); a rolled-back
entity cannot be read (`entityToken` throws), and an API object held across a roll goes stale
(`InternalValidationError : entity`) — so the kept joint origins are renamed `datum-kept <i>` and
looked up again by name after every roll, and every `JointGeometry` is made right where it is
assigned; assigning a sketch point on a face can report `InternalValidationError : entity` although
it took — what the joint origin then holds decides, and the frame check catches anything else;
`checkHealth` skips rolled-back items. `doc.save()` returns `true` at once and a version can be
lost when the document is closed soon after (two of three saves of the probe never became
versions) — `fusion-push` saves with `MCP.Documents save`, which waits, and then checks the
file's `latestVersionNumber`. Closing a document and opening (or adding) one in the SAME script
call hung or crashed the engine three times — every close is a call of its own.
`DataFile.name` is settable (a rename makes no version); `attributes.add` of an existing name
replaces its value.

### 14.4 Attach outside parts to `datum:<name>` joint origins

**For users: in an assembly OUTSIDE datum that inserts datum's part documents, joint your parts
preferably to the part's named joint origins — `datum:auflage_3`, `datum:trichtersitz_2`,
`datum:bohrung0`, named after the face of datum's source their interface is provided on
(§14.1, JOINTS.md §5).** They are datum's documented attach points (the frames of its
connectors, on the part's own geometry; `datum` / `attach` says so — Fusion has no description
on a joint origin), and `fusion-push` keeps them through EVERY update: the entity is kept and
re-pointed by its key, so neither the joint nor the name moves to another frame. A joint on a
raw FACE survives every update that keeps the feature making that face (§14.3: an edit in
place keeps every face; a resumed rebuild every face of the groups before the change) — a face
made by a feature at or after a structural change in datum is new.

**Root cause of the raw-face breakage, measured 2026-12-03** (fixture: a plate `base` = a box,
a tab fused on (`box(tab, …)`), a pocket cut, a small pocket cut on top; an outside assembly
inserting `base` and `pin`, four probe components each joined RIGID by its origin to a raw face
of `base` — the box's side face `x = 0` (the first feature, untouched by every change), the
tab's end face, the pocket's floor, the box's bottom face — and the pin joined to
`datum:sitz`; a new outside assembly per change, made on the version before it, then opened
afresh, every reference to its latest version, recomputed): before, a part whose `structure`
changed was rebuilt by WIPING its timeline (§14.3, 3.) and replaying every feature — every face
a new entity, so every raw-face joint failed ("Face missing", `Failed to evaluate the direction
due to the invalid input`, cached position), even on the face of the very first feature that
datum did not change. Two hand probes in the same document showed what keeps a face: moving
the tab sketch's two end points 2 mm in place (saved) kept all four
raw-face joints, the tab's end face followed; deleting every feature after the tab and making
them again kept the joints on the box's and the tab's faces and broke only the one on the
pocket's floor (a face of a re-made feature). Hence the edit in place and the resumed rebuild
(§14.3, 1. and 2.):

| change in datum (part `base`) | before: action | before: raw-face joints | after: action | box side (untouched) | tab end | pocket floor | box bottom | `datum:sitz` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| a constant (tab 14 → 16 mm) | wiped, rebuilt | all 4 broken (measured, 12 → 14 mm) | EDITED (2 sketch points moved) | kept | kept, FOLLOWED (end at x = 76) | kept | kept | kept |
| a feature added at the end (a second top pocket) | wiped, rebuilt | all 4 broken (measured) | RESUMED after 11 of 18 groups | kept | kept | kept | kept | kept |
| a feature added in the middle (a cut before the pocket) | wiped, rebuilt | all broken (the same wipe) | RESUMED after 5 of 21 groups | kept | kept | broken (re-made after the change) | kept | kept |
| that feature removed again | wiped, rebuilt | all broken (the same wipe) | RESUMED after 5 of 18 groups | kept | kept | broken (re-made after the change) | kept | kept |
| a hole through the box (topology, at the end) | wiped, rebuilt | all broken (the same wipe) | RESUMED after 14 of 21 groups | kept | kept | kept | kept (the face now has the hole) | kept |

Every push of the series passed every datum check (each part's `checkPart` 1e-4 mm and joint
origins 1e-4 mm, the assembly's pose check: worst 0 mm). The datum joint origin survived every
change before and after. The pin and the block — unchanged in datum — were rebuilt too before,
only because the names of their sketches and bodies counted shapes across the WHOLE design
(`cylinder_17` became `cylinder_8` when the plate lost a shape): names are now numbered per part
and per kind (`box_1`, `cylinder_2`, `lower::part`), so another part's change leaves a part
`unchanged` / `updated`.

**Migration of documents pushed with `datum:<k>`**: the next push finds every joint origin by
the key it was stamped with (`<joint>#base`), else by its old name `datum:<k>`, and RENAMES it
(`datum:9` → `datum:auflage_1`), stamping the new key — the entity kept, so
outside joints on it survive. The names and keys are no part of the structure: a push that only
renames is an update.

The first measurement (2026-12-03, before the edit and the resumed rebuild; fixture `rig`: a plate with a pocket, a pin glued into it, a block glued on
top; an outside assembly `Outside` in the same folder inserting the three parts, the pin joined
REVOLUTE joint origin to joint origin — pin `datum:0` on plate `datum:0`, the pocket's rim — and
the block joined RIGID by its raw bottom face to the plate's raw top face; after each push the
outside assembly opened afresh, every reference brought to its latest version, recomputed):

| change in datum | plate document | reference | joint on `datum:0` | joint on a raw face |
| --- | --- | --- | --- | --- |
| a dimension (plate 30 → 34 mm deep: a constant) | rebuilt, v1 → v2 | kept | kept, healthy | broken ("Face missing", cached position) |
| parameter values only (`hx` 25 → 35 mm, `w` 60 → 70 mm) | updated, v4 → v5; parameters v3 → v4 | kept | kept, the pin FOLLOWED the rim to x = 35 mm | kept, the block followed the face centre (25 → 30 mm) |
| topology (a second hole through the plate) | rebuilt, v5 → v6 (pin and block rebuilt too: new datum) | kept | kept, healthy | broken |
| a part added (`top` on the block) | unchanged; block rebuilt (it got a joint origin), `top` new | kept | kept | — |
| a part removed (`top` again) | unchanged; `top` reported, kept in Fusion; the block's unused joint origin deleted | kept | kept | — |
| a rename (`datum names rename P-001_Plate P-002_Plate`) | the SAME document renamed and updated, v7 → v8 | kept (the outside assembly shows `P-002_Plate v8`) | kept | (a rename is an update: as for values) |

The same probe, done by hand before the implementation (an outside joint on a joint origin, the
part rebuilt by wiping its timeline but keeping the joint origin and re-pointing it): the joint
followed the moved hole to its new place; a joint on a raw face lost its reference. A JOINT ORIGIN
deleted and made again under the same name is a NEW entity — an outside joint on it would break;
that is why the rebuild keeps the entity. A raw-face joint survives only an UPDATE (values that
move geometry along, the timeline untouched); a WIPED rebuild makes new faces (fixed since: the
edit in place and the resumed rebuild, above).

Each push of the series also ran datum's own checks: every rebuilt or updated part's
`checkPart` (1e-4 mm surface tolerance) and joint origins (1e-4 mm), and the datum assembly's
pose check (every occurrence at datum's solved pose: worst 3.6e-15 mm). A hand edit (the block's
height in Fusion 8 → 9 mm, saved) was refused with `E0929` naming only `cube`; `--force` rebuilt it
(v8 → v9) and the next push brought the assembly's reference up to it.

### 14.5 Retries and the login

`fusion-push` repeats a step that failed for a transient reason — at most 3 more times, 5 / 20 /
45 s apart: `An API Object refers to a deleted Object`, cloud data `InternalValidationError :
status.isOk() && files` when opening a document, a dropped connection (`Peer disconnected`,
transport errors, HTTP 5xx / 429, no reply), a lost engine (a call over 240 s, `engine exited`) —
a session the command started is then replaced (a fresh one, the library and the parameters
document open again). Every step is idempotent: it opens what it works on afresh (an open copy
closed in a call of its own), a rebuild starts from the wipe; a save counts by the file's version
(a reply lost after the version was made is no failure, a lost save is sent again), a new
document by its name in the folder (`saveAs` whose reply was lost makes no duplicate). A save whose
reply the transport lost may still be RUNNING (measured 2026-12-04: the next call was refused,
`Fusion is still running an earlier call … MCP.Documents, running for 54s`): that is transient
too, the version check then waits up to 3 minutes, and a new document's result is read only once
the session takes calls again — never a second `saveAs` beside the first. A parameter-check step
that fails for one of these reasons — in the script or in the transport — is run again the same
way (each opens what it checks afresh; a lost engine of a session the command started is
replaced). When a check step still fails after its parameter's `set` saved the PARAMETERS
document at the check value, that parameter's `reset` and `… back` steps run first, best-effort
(`fusion_push::check_steps`; the assembly's `back` step only once every part is back) — the
team's documents do not stay at the check value, where the next push would refuse them as edited
in Fusion (`E0929`: the parameter's expression is part of the signature). The error then says
either that the documents were set back, or which documents may still hold the value (the
parameters document, the parts saved at it) and the `--checks-only --start-at <k>` (`k` = the
parameter's `reset` step) that sets them back. A datum check failure (`E0926`), a refusal and a
lost login are never repeated. The login: an HTTP 401 runs `DATUM_FUSION_TOKEN_CMD` for a fresh
token (waiting up to 15 minutes, 20 s steps, while it still prints the old one — the MCP client's
token refreshes only when the client uses the server again; at most 3 fresh tokens for one call:
a command that keeps printing tokens the server refuses does not loop); without it, or when none
comes, `E0930` says what to do — then the same command again goes on where it stopped. A queued
engine start (`start_fusion` → `queued`) is waited for at most 15 minutes (`E0925` then).

### 14.6 The Verschalung: v5 adopted, one parameter changed and back (2026-12-03)

The folder `Hochhaus-Verschalung v5` (§13.6, pushed before identities and part names) was
adopted — no fresh push: `datum export montage.datum --target fusion --documents
--no-references --fn lib::maschine --set hub=0mm --param hub --param c.tb --param c.ty --param c.ll
--param c.travel --motion hub=9.278670439mm --motion hub=4.6mm` (the design now with its part names,
LANGUAGE.md §7.5), then `fusion-push … --project "datum Hochhaus-Verschalung" --into
"Hochhaus-Verschalung v5"`. Every v5 document was recognised by its stamp and component name and
RENAMED to its part name (`kopf` → `3-BS-A-2001_Kopf`, …; the assembly `Hochhaus-Verschalung v5`
→ `1-BS-D-2000_Verschalung`, its parameters document → `1-BS-D-2000_Verschalung parameters`) —
no duplicate, no new document:

| push | parameters | parts updated | parts rebuilt | parts untouched | assembly | checks |
| --- | --- | --- | --- | --- | --- | --- |
| adoption (same values) | update (stamped, renamed) | 27 (checked, stamped, renamed) | 0 | 0 | update: 27 references, 198 occurrences at datum's poses (worst 7e-15 mm), motion `hub = 9.278670439mm` 5.3e-8 mm, `4.6mm` 3.6e-10 mm | 27 part checks OK (closest `kopf`, ΔV 0.084 mm³) |
| `--set c.tb=3.5mm` (board thickness) | update | 7: `Bodenplatte`, `Unterjoch`, `Pfostenplatte_B`, the four boards | 8: the posts (`Pfosten_*`) | 12 | update: 15 references, 198 at datum's solve there (worst 6.8e-13 mm), both motion checks | 15 part checks OK (closest `Pfosten_Mitte_2`, ΔV 0.071 mm³) |
| the original values back | update | the same 7 | the same 8 | 12 | update, 198 at datum's poses (7e-15 mm), both motion checks | 15 OK |
| again, `--dry-run` | — | — | — | all 29 `unchanged` | `unchanged` | — |

The 15 parts that read `c.tb` are the ones the v5 parameter check updated (§13.6); the other 12
got no new version. The posts are REBUILT, not updated: their joint origins' in-plane offsets are
numbers datum held at their export value (`-(-11.136247037618013 mm)` at 3 mm, `-(-10.636…)` at
3.5 mm — a frame no parameter expression follows), so their structure differs and a parameter
update alone would leave the joint origins behind. Every rebuilt post kept its joint origins (5–9
each, re-pointed); the assembly's 233 joints, which sit on them, held every occurrence at datum's
pose. Transient failures met on the way and absorbed: dropped polls (`io: Peer disconnected`,
waited again) in every run, one expired login (refreshed by `DATUM_FUSION_TOKEN_CMD` once the MCP
client's token was renewed).


## 15. A folder TREE: `fusion-push --tree` (built 2026-12-04)

A team project is organised in FOLDERS (the robot team's: `Komponenten` — single parts, a
subfolder per subsystem —, `Subsysteme` — assemblies Rang 1/2, a subfolder per subsystem —,
`Systeme`, `Referenzsysteme`, `Verworfen`). `--tree <root>` places every document of a documents
export into such a tree, by RULES in the project file (`[tree]`, LANGUAGE.md §7.5) — no language
feature, and generic: the rules read the naming convention's fields, every path is a template.

```sh
datum export montage.datum --target fusion --documents --no-references … -o export/
datum fusion-push export/<design>.fusion.ts --project "<project>" --tree "<root>" [--dry-run] [--force]
```

`<root>` is a folder of the project's root folder, made when missing (two of that name: `E0953`).
`--tree /` is the project's root folder itself (a team project whose top-level folders ARE the
tree). `--hub <name>` finds `--project` in that hub instead of the active one — never created
there (`E0955` no such hub, `E0956` no such project) — and makes it the session's active hub (a
document of another hub does not open otherwise: `Design is located in another team`); the
active hub is per engine session (measured: a fresh session starts in the default hub again), a
replaced session is switched again. The robot team's tree: `--hub Backverbot --project MSUP
--tree /` (2026-12-04: the Verschalung's 33 documents `new` into `Komponenten/Verschalung` and
`Subsysteme/Verschalung`, nothing else touched; a dry run afterwards: all 33 `unchanged`).
`--tree` goes with neither `--folder`, `--into`, `--only` nor `--checks-only`.

### 15.1 Where a document goes

The EXPORT decides (it has the design, the convention and the registry) and writes each
document's folder into its manifest (`// DATUM-DOC … "folder":"Komponenten/Verschalung"`), plus one
export-wide line `// DATUM-TREE {"scope", "subsystem", "retired", "collapse", "discarded"}`:

| document | folder |
| --- | --- |
| a named part, the named root assembly | the first `[[tree.rule]]` whose `when` fields (and `kind`) hold — e.g. Rang 3 → `Komponenten/{subsystem}`, Rang 1/2 → `Subsysteme/{subsystem}`, Rang 0 → `Systeme` |
| an unnamed part | `unnamed`; none set: no folder (`W0950` at export, the push refuses: `E0951`) |
| environment geometry (`reference(…)`, imports) | `reference` (`Referenzsysteme`) — only when pushed: `--no-references` leaves it out (the Verschalung's Fischertechnik motor and plug room) |
| the PARAMETERS document | `helpers` (`Subsysteme/{subsystem}`), default beside the assembly |
| the frozen-data LIBRARY document | nowhere: it is never saved (open only while the parts build, §13.2) |
| a datum document of the tree the export no longer has, whose name the registry RETIRED (`discarded`: no active name of the same part) | `retired` (`Verworfen`) |

`{subsystem}` is per export: `[tree.subsystems]`'s entry for the root's name, else the `subsystem`
template on the root's name (`{beschreibung}`: `1-BS-D-2000_Verschalung` → `Verschalung`), else the
design's name.

### 15.2 Folders: made where a document goes, a single document not in a subfolder

- A folder is made only when a document goes into it: `Systeme`, `Verworfen`, `Referenzsysteme`
  appear only once something lands there.
- `collapse = true` (the default; `false` = fixed folders): a SUBFOLDER below a top-level folder
  that would hold ONE document is not used — the document goes into its parent (`Subsysteme/Probe`
  with only the assembly → `Subsysteme`). Counted over the folder's whole subtree, after the plan,
  with every file in it — another export's documents, someone else's, a drawing; deepest folders
  first. So a push MOVES documents when a subfolder GROWS TO TWO (the folder made, the first
  document moved in beside the new one) or SHRINKS TO ONE (the last document moved up into the
  parent).
- A folder datum MADE that ends empty — no file, no folder in it — is removed. Fusion folders have
  no attributes, so datum keeps a LEDGER: the ids of the folders it made, as the attribute `datum` /
  `folders` of the export's assembly document (recorded when the push saves it — a run that made a
  folder saves the assembly for that alone); a folder in no ledger is never removed, nor one that is
  not empty when the push gets there.

### 15.3 Found by identity, moved — never copied, never deleted

The push reads the WHOLE tree (every folder by path, every design opened invisibly, a few per
call) and finds each document by its datum IDENTITY wherever it lies (§14.1) — the plan is §14's
(`unchanged` / `update` / `rebuild` / `new`), plus a FOLDER per document:

- a document whose folder changed — a rename into another Rang, a retired name, a subfolder grown to
  two or shrunk to one, an edited rule — is MOVED (`DataFile.move`), never copied or made again;
- a datum document of the tree that another export made (`datum` / `scope` = that export's root
  identity, stamped by every tree push with `datum` / `folder` = its rule's folder) is never
  matched, updated or reported — it counts for the collapse at its rule's folder and moves with it,
  except one in the retired folder (its own export retired it there; a move makes no new version,
  so its stamped rule folder is still the old one): it stays there;
  a new part named like one of them is refused (`E0929`: a named part belongs to one export);
- a datum document WITHOUT a scope (a flat `--folder` / `--into` push, an older export — e.g. in
  another folder of the project a `--tree /` reads) is this export's only when its export stamp
  names this export (§14.2); else it is another export's: never matched — its generic `assembly`
  / `parameters` / `member:` identities are not this export's —, never moved (it has no rule
  folder; this export's retired names never move it either), never reported, its name taken
  (`E0929`);
- a document datum did not make stays where it is, untouched; its name stays protected (`E0928`
  when the export would make one of that name anywhere in the tree);
- nothing is ever deleted (a removed, not retired, part is reported and stays).

The plan is printed first (`--dry-run` stops there): each document's action and folder, every
`move` with its reason, every `folder +` and `folder -`. Then: the moves, the §14 run (new documents
saved into their folders, made on demand), the assembly (its insert and check scripts find the parts
by name in every folder the export's documents lie in — the runner puts their ids in, space-separated,
for `@datum-target-folder@`), the ledger, the empty datum-made folders removed. A run that stops is
resumed by running the same command again: the plan is made afresh from what the tree holds.

**Measured (cloud `Latest`, 2026-12-04, probe in our own project):** `DataFile.move(folder)` works
headless: 0.35 s, `true`, the SAME file — its id and its version number unchanged (no new version)
— and an assembly in another folder that inserts the moved part opens afresh with its reference
resolved (`isOutOfDate` false, the body there); a file open in the session (the active assembly)
moves too. `DataFolder.deleteMe()` removes an empty folder — and a NON-empty one with everything in
it (measured when the probe tree was cleaned up: a folder holding a subfolder with a part went,
part and all) — so datum checks a folder is empty right before it removes it, never relying on
the plan alone. A `DataFolder` has no attributes (hence the ledger). A string value with `\"` in a
script arrived as `\` (the ledger's first form, a JSON list, came back broken): the ledger is
space-separated ids.

### 15.4 Measured: the fixture tree (2026-12-04)

A scratch tree `datum-tree-fixture` in our project (`datum Hochhaus-Verschalung`; deleted
afterwards), the rules above with the team's convention (`{rang}-{gruppe}-{verfahren}-{person}
{laufnummer}_{beschreibung}`, `subsystem = "{beschreibung}"`), two exports of one design: the
SYSTEM `1-TB-D-1000_Probe` (a plate with three blocks glued on: `3-TB-A-1001_Platte`, `…1002_Stift`,
`…1003_Deckel`, `…1004_Knopf`) and the GROUP `2-TB-A-1100_Gruppe` (`3-TB-A-1102_Sockel`,
`3-TB-A-1101_Bolzen`), no free parameters (so no parameters document). Every part check and every
assembly pose check passed (worst 0 mm).

| step | what changed | plan / moves | the tree afterwards |
| --- | --- | --- | --- |
| 1 | system, first push | 5 `new`; folders `Komponenten`, `Subsysteme`, `Komponenten/Probe` — the assembly alone in `Subsysteme/Probe`: into `Subsysteme` | `Komponenten/Probe/` 4 parts; `Subsysteme/1-TB-D-1000_Probe`. No `Systeme`, `Verworfen`, `Referenzsysteme` |
| 2 | group, first push (another export, the same tree) | 3 `new`; `Komponenten/Gruppe` made; its assembly alone → `Subsysteme`; the system's documents neither matched nor reported | + `Komponenten/Gruppe/` 2 parts, `Subsysteme/2-TB-A-1100_Gruppe` |
| — | a team document `Fremdteil_Team` saved into `Subsysteme` by hand; the system again, `--dry-run` | all 5 `unchanged`, no move | — |
| 3 | system: `Deckel` → `3-TB-A-1003_Abdeckung` (`datum names rename`), `Knopf` → `2-TB-A-1004_Knopf` (Rang 3 → 2), `Stift` out of the design and retired | `Abdeckung` renamed in place (same folder); MOVED `Knopf` `Komponenten/Probe` → `Subsysteme/Probe` (made: it GREW TO TWO) with the assembly `Subsysteme` → `Subsysteme/Probe`; MOVED `Stift` → `Verworfen` (made); 3 parts edited in place (v2), the assembly rebuilt (v2) | `Komponenten/Probe/` Platte, Abdeckung; `Subsysteme/Probe/` assembly, Knopf; `Subsysteme/` Gruppe, Fremdteil_Team (untouched); `Verworfen/` Stift v1 |
| 4 | system: `Abdeckung` out of the design and retired | MOVED `Abdeckung` → `Verworfen`; `Komponenten/Probe` SHRANK TO ONE: `Platte` MOVED up into `Komponenten`; `Komponenten/Probe` (in the ledger, empty) REMOVED | `Komponenten/` Platte v3 + `Gruppe/`; `Subsysteme/Probe/` assembly v3 (its references: Platte in `Komponenten`, Knopf in `Probe`, both latest) + Knopf; `Verworfen/` Stift, Abdeckung |
| 5 | the same export again, `--dry-run` | all 3 `unchanged`, no move, no note | — |

A moved document kept its file (the same id, the version it had: `Stift v1` in `Verworfen`), and
the assembly's references followed every move. The assembly's ledger after step 4: `Komponenten`,
`Subsysteme`, `Subsysteme/Probe`, `Verworfen` (the removed folder dropped). Observed on the way
(§14, not the tree): with a part REMOVED the assembly's `structure` is still equal (the removed
occurrence's row is numbers only), so it is planned `update`; its pose check then fails and it is
rebuilt — right, one step later than needed.

### 15.5 Sub-assembly documents: not yet

A documents export flattens every sub-assembly into its leaf occurrences (`part_documents`, one
assembly document per export). A named sub-assembly (Rang 2, `2-BS-A-2001_Kopf`) as its OWN
document inserted into the parent needs: an assembly document per named sub-assembly component
(its own INSERT / JOINTS / CHECK scripts in its own frame, its manifest `kind: "assembly"` with its
naming site as key), the parent inserting it as ONE occurrence, every joint between a part inside
and one outside made in the parent through the nested occurrence (`createForAssemblyContext` two
levels down), the pose check walking nested occurrences, and §14's planner handling several
assemblies in order (children before parents; today it assumes one, the last document). The
folder rules already place such a document (Rang 2 → `Subsysteme/{subsystem}`).

### 15.6 The split Verschalung: v5 updated, then pushed into a tree (2026-12-04)

The final design (head and bottom plate each split in two halves joined by a stacked lap with
lap dovetails, hex-head screws `3-BS-A-2035_Sechskantschraube_M8` × 3 and `…2036_…_M12` × 2, the
names registered, the flange screws 2031 / 2034 retired), exported as in §14.6 (`--documents
--no-references --fn lib::maschine --set hub=0mm`, the parameters `hub`, `c.tb`, `c.ty`, `c.ll`,
`c.travel`, `--motion hub=9.278670439mm --motion hub=4.6mm`, four `--param-check`s): 31 parts, 205
occurrences, 240 joints.

**`--into "Hochhaus-Verschalung v5"`** (the folder of §14.6). The plan: the parameters document
`unchanged`; 6 parts `new` (`Kopf_A`, `Kopf_B`, `Bodenplatte_A`, `Bodenplatte_B`, both hex-head
screws); the other 25 `rebuild` — every one EDITED IN PLACE (§14.3, the same timeline
structure); the assembly rebuilt in its document (v8 → v9); the old one-piece `3-BS-A-2001_Kopf` /
`3-BS-A-2004_Bodenplatte` reported (`no longer part of the export`), never deleted — their
numbers now name the Rang-2 subgroups, which are no documents (§15.5). Three exporter faults
came up on the way, each fixed in datum (not by loosening a check): a lap-dovetail profile the
solver mirrored (§11 item 19), three rigid loop joints between the two bottom-plate halves
(Fusion refuses a second joint on a pair — a loop joint is now skipped when a placing or an
earlier loop joint connects the pair), and the yoke's DRIVING slide having become a loop joint
once the split head changed the placing tree (the motion checks had no driving joint; loop
joints now drive too). Results: 31 part checks OK (the closest `Kopf_B`, ΔV 0.089 mm³ of
172 310 mm³), the assembly 205 occurrences / 240 joints at datum's poses (worst 7e-15 mm), the
motion checks `hub = 9.278670439mm` 5.3e-8 mm and `4.6mm` 3.6e-10 mm, every parameter check
followed:

| parameter | parts updated | worst part ΔV (of its bound) | assembly at the value | back |
| --- | --- | --- | --- | --- |
| `c.tb` 3 → 3.5 mm | 16 | 0.069 mm³ (4 %) | all 205 (6.8e-13 mm) | all 205, 7e-15 mm |
| `c.ty` 3 → 4 mm | 14 | 0.032 mm³ (59 %) | all 205 (5.2e-10 mm) | all 205, 7e-15 mm |
| `c.ll` 14 → 15 mm | 17 | 0.068 mm³ (4 %) | all 205 (2.6e-10 mm) | all 205, 7e-15 mm |
| `c.travel` 5.5 → 6 mm | 18 | 0.068 mm³ (4 %) | all 205 (7e-15 mm) | all 205, 7e-15 mm |

A `--dry-run` afterwards: all 33 `unchanged`.

**`--tree MSUP-Test`** in our project (a new tree root; the team's MSUP untouched), the same export
with the project's rules (§15.1): the dry run planned 33 `new` documents and the folders
`Komponenten`, `Subsysteme`, `Komponenten/Verschalung`, `Subsysteme/Verschalung`; the push put
all 31 parts into `Komponenten/Verschalung` and the assembly with its parameters document (two
documents: no collapse) into `Subsysteme/Verschalung` — no `Systeme`, `Verworfen` or
`Referenzsysteme`. The same checks as above, the same numbers (31 parts OK; 158 joint origins
on rims / faces, 3 on a component origin — `Fadenfuehrung`; motion 5.3e-8 / 3.6e-10 mm; the four
parameter checks as in the table). A `--dry-run` afterwards: all 33 `unchanged`.

Transient failures absorbed on the way: dropped polls (`io: Peer disconnected`), two expired
logins (fresh tokens from `DATUM_FUSION_TOKEN_CMD` once the MCP client renewed its login), a
save whose reply the transport lost while it still ran (now waited for, §14.5), `An API Object
refers to a deleted Object` on the first part after a `set` (parameter-check steps are now
repeated), and twice a lost engine during the parameter checks (resumed with `--checks-only
--start-at`).

### 15.7 The last step of every push: references current, sketches hidden (2026-12-04)

Two things the user saw opening the pushed assembly, both measured and fixed:

- **"References out of date."** Fusion pins every reference to a VERSION. The parameter checks
  (§13.6) save the parameters document twice per parameter (`set`, `reset`) and update only the
  parts that read that parameter; every other part keeps deriving an older version. After the
  four checks of §15.6 the parameters document was at v20 while 13 parts derived v12, v16 or v18
  (`DataFile.childReferences`, `DataFile.hasOutofDateChildReferences` — readable without
  opening a document; the assembly's own `documentReferences` were all current, it is the
  nested derive that Fusion reports). A ROLLBACK does not help: `DataFile.promote()` works
  headless but makes the old content a NEW version (measured: v1 promoted on a file at v2 →
  v3 with v1's values), newer again than what the parts derive. So every push now ENDS with a
  final step (`fusion_push::finalize`): the export's documents read afresh; every part whose
  references are out of date run through its UPDATE script (references to the latest
  parameters document, recomputed, `checkPart` against datum's build, stamped) and saved; then
  the ASSEMBLY, last — every reference to its latest version, its pose and motion checks,
  saved; a document already current gets no new version. Then every document is read again: one
  still out of date fails the push (`E0926`). `--dry-run` lists what it will bring up to date
  (`final     references out of date: …`). `--checks-only` ends with the same step (a folder;
  for a tree, the next `--tree` push does it).
- **Translucent blue fills and small glyphs.** Visible SKETCHES of the part documents: Fusion
  hides a sketch whose profile a feature consumes, but not a loft's section sketches, the
  helper sketches joint origins are re-pointed on, or a sketch only part of whose profiles a
  feature took (measured: `Kopf_B` 20 visible sketches, `Joch` 14, the posts 5–11). Every
  document datum saves is now stamped with every sketch's light bulb off (`stamp_with`, no
  feature and no timeline item changes, the signature unchanged), and the final step hides
  them in a document saved before (one new version, `datum: sketches hidden`).

A push therefore gives a document a new version for a real change, a part one when it is compared for
the first time (§14.3), plus — when parameter checks ran — the parts the checks left behind, brought
to the parameters document's latest
version: Fusion has no way to keep an older version current.

The final step never re-signs a hand edit. Stamping re-writes `datum` / `sig` (§14.1) — on a
document EDITED in Fusion since datum saved it, that would make the edit look like datum's own
work, and the next push would overwrite it silently. A push refuses such a document anyway
(`E0929`) before it changes anything, but `--checks-only` reaches the final step without that
plan (and an edit can happen during a push): so the final step plans with the push's own
`--force` (`fusion_push::final_plan`) and, without it, leaves every edited document it would
tidy as it is — no update, no hidden sketches, no stamp — and the assembly too (its pose check
would judge the edit); the push ends `E0929` naming them. With `--force` they are brought up to
date as datum's (the edit stays in the version history).
