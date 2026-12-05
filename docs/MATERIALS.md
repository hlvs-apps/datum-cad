# Materials and FDM process settings — values and sources

The data behind `part.material = petg;`, `petg.<property>` and `process fdm { … };`
(LANGUAGE.md §11.2–§11.3). The tables live in Rust (`crates/datum-core/src/material.rs`,
`crates/datum-core/src/process.rs`); this page is their cited reference. Values marked
**[estimated]** are engineering judgement, not a measurement; **[derived]** values are
computed from cited ones by the stated rule.

These are **typical values of the cited data sheets, not design minima.** FDM strength
varies a lot between brands, printers and settings — e.g. Polymaker PolyLite PETG TDS
V5.2 reports 13.4 MPa across layers where Prusament PETG reports 30 MPa. Use a safety
factor that covers this, and calibrate critical parts with printed test coupons.

## Materials

Canonical units: stresses in MPa, strains as fractions (`0.052` = 5.2 %), density in
g/cm³ here (the language reads `Density` in t/mm³: 1 g/cm³ = 1e-9 t/mm³).

| ident | density g/cm³ | E MPa | ν | σ XY MPa | σ Z MPa | τ interlayer MPa | ε break XY | ε break Z | snap ε single | snap ε repeated | Z knockdown | snap ε single across layers |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `pla` | 1.24 | 2200 | 0.36 [est.] | 50.8 | 37.6 | 21.7 [derived] | 0.052 | 0.0341 [derived] | 0.0203 [derived] | 0.0122 [derived] | 0.655 [derived] | 0.0133 [derived] |
| `petg` | 1.27 [unverified] | 1500 | 0.38 [est.] | 47.0 [unverified] | 30.0 [unverified] | 17.3 [derived] | 0.068 | 0.013 | 0.0357 [derived] | 0.0214 [derived] | 0.490 [derived] | 0.0065 [derived, capped] |
| `abs` | 1.04 | 2174 | 0.35 [est.] | 33.3 | 25.4 | 14.7 [derived] | 0.027 | 0.024 | 0.0135 [derived] | 0.0081 [derived] | 0.763 [derived] | 0.0103 [derived] |
| `aluminium_6061` | 2.70 | 68 900 | 0.33 | 276 (yield) | 276 | 159 [derived] | 0.12 | 0.12 | — | — | 1 | — |
| `mild_steel` | 7.85 | 205 000 | 0.29 | 370 (yield) | 370 | 214 [derived] | 0.15 | 0.15 | — | — | 1 | — |

**[unverified]** — the Prusament PETG data sheet these come from (Prusa Polymers 2020) is no
longer reachable at its published link (HTTP 404) and no saved copy exists in this
repository, so the PETG density, the XY/Z yield strengths and the 5.1 % / 2.5 % yield strains
(which drive the PETG snap strain and Z knockdown) could not be re-verified. Treat them as
provisional; PolyLite PETG V5.2 (13.4 MPa across layers) shows how wide the spread is.

Language property names: `density`, `youngs_modulus`, `poisson_ratio`,
`tensile_strength_xy`, `tensile_strength_z`, `interlayer_shear_strength`,
`elongation_at_break`, `elongation_at_break_z`, `snap_strain_single`, `snap_strain_repeated`,
`z_knockdown`.
`fdm` parts need a filament (`pla`, `petg`, `abs`) — a metal on an `fdm` part is `E0708`.

### Sources

- **PLA** — Prusa Polymers, *Technical Data Sheet: Prusament PLA*, v1.0 (2018-09-20),
  printed specimens (ISO 527-1; Original Prusa i3 MK3, 0.20 mm FAST, 100 % rectilinear):
  horizontal E 2.2 GPa, tensile yield 50.8 MPa, yield strain 2.9 %; vertical Z yield
  37.6 MPa, yield strain 1.9 %. Elongation at break 5.2 %: Ultimaker, *PLA Technical
  Data Sheet* v3.006 (ISO 527, printed XY). Neither sheet gives a Z break strain: it is
  derived as `0.052 × z_knockdown` = 0.0341 [derived]. Density 1.24 g/cm³: NatureWorks
  Ingeo 3D850 TDS (unchanged pre-W2 value).
- **PETG** — Prusa Polymers, *Technical Data Sheet: Prusament PETG* (2020), printed
  specimens (ISO 527-1): horizontal E 1.5 GPa, tensile yield 47 MPa, yield strain 5.1 %;
  vertical Z yield 30 MPa, yield strain 2.5 %; specific gravity 1.27 (ISO 1183) —
  **[unverified – datasheet link 404]** (see above). Elongation at break 6.8 % (X-Y) and
  1.3 % (Z): Polymaker, *PolyLite PETG TDS* V5.2 (ISO 527).
- **ABS** — Polymaker, *PolyLite ABS TDS* V5.2 (ISO 527, printed X-Y / Z): E 2174 MPa,
  tensile strength 33.3 / 25.4 MPa, elongation at break 2.7 % / 2.4 %. (The sheet gives
  no yield point.) Density 1.04 g/cm³: MatWeb *Overview of materials for ABS* (unchanged
  pre-W2 value; the PolyLite sheet lists 1.12).
- **Aluminium 6061-T6** — ASM Aerospace Specification Metals / MatWeb: E 68.9 GPa,
  ν 0.33, yield 276 MPa, elongation at break 12 %, density 2.70 g/cm³.
- **Mild steel (AISI 1018, cold drawn)** — MatWeb: E 205 GPa, ν 0.29, yield 370 MPa,
  elongation at break 15 %, density 7.85 g/cm³ (textbook round figure; MatWeb 7.87).
- **Poisson's ratio of the filaments** [estimated] — the data sheets do not state it;
  typical handbook values for the bulk amorphous thermoplastics (0.35–0.40). FEM stresses
  and deflections are insensitive to ν within this range.
- **Cost factor** (relative, PLA = 1; unchanged for the pre-W2 materials): PETG 1.0 —
  Prusament PLA and PETG list at the same price per kg.

### Derivations

- **Interlayer shear strength** [derived] — no consistent published value exists for
  these filaments, so it is derived conservatively as `τ = σ_Z / √3`, the von Mises
  shear-to-tension ratio applied to the layer bond. It is below the brittle-bond
  maximum-principal-stress estimate `τ = σ_Z`, so it errs on the safe side, and it is the
  same criterion the FEM engine applies (`√(σn² + 3τ²) ≤ σ_Z` on the layer plane). For the
  metals the column is the von Mises shear yield `σ_y / √3` (no layers).
- **Permissible snap strain** [derived] (OV4 — an ELASTIC-limit value, never the
  elongation at break). Bayer MaterialScience, *Snap-Fit Joints for Plastics — A Design
  Guide* (2005), p. 11: "during a single, brief snap-fitting operation, partially
  crystalline materials may be stressed almost to the yield point, amorphous ones up to
  about 70 % of the yield strain"; materials without a distinct yield point: "about half
  the elongation at break"; Table 2: "for frequent separation and rejoining, use about
  60 % of these values". Hence PLA and PETG (amorphous as printed): `0.7 × ε_yield`
  (horizontal); ABS (no yield point in its sheet): `0.5 × ε_break`; repeated = `0.6 ×`
  single. No value for the metals (snap sizing on a metal is Indeterminate).
- **Z knockdown** [derived] — the factor applied to an XY allowable (strength or strain)
  when the loaded fibres cross layers: the SMALLER of the Z/XY strength ratio and the Z/XY
  strain ratio from the same sheet, so it is safe for both stress and strain checks. PLA:
  min(37.6/50.8, 1.9/2.9) = 0.655; PETG: min(30/47, 2.5/5.1) = 0.490; ABS: min(25.4/33.3,
  2.4/2.7 break strains) = 0.763. Metals: 1. A snap finger whose bending strain runs across
  layers is sized against `snap_strain_* × z_knockdown`, **capped** so the single-snap value
  is at most `0.5 × ε break Z` (the Bayer guide's "about half the elongation at break" — a
  layer bond has no yield point); the repeated value keeps its 60 %. Only PETG reaches the
  cap: `0.0357 × 0.490 = 1.75 %` would exceed its 1.3 % Z break strain, so it is 0.65 %
  (repeated 0.39 %). For every material the permissible strain is below the break strain in
  the same direction (a unit test enforces it).

Printed leaf and rectangular coil springs reuse the repeated snap-fit strain
data, including the across-layer knockdown and cap. The leaf uses its host's
resolved filament and print direction. The coil uses its specified filament and
print direction and also screens the projected interlayer stresses. These data
screen recoverable elastic deformation. PETG inputs are provisional as
described above, and creep and fatigue life require separate data.


## Formed spring strip

Use `spring_strip(E, nu, Rp02)` for a disc or wave spring. Specify Young's
modulus, Poisson's ratio and the minimum 0.2% proof stress of the finished
stock. The screen allows up to 80% of that proof stress in operation. The
BOM records all three stock properties with the spring dimensions. Use
formed-stock data for the chosen sheet or flat wire and its treatment.
[Strip spring forms and limits](../LANGUAGE.md#general-spring-kinds-and-seals)

## Round spring wire

Select these stock materials explicitly in `compression_spring`, `extension_spring`, or
`torsion_spring`. Their language properties
are `density`, `youngs_modulus`, and `shear_modulus`. `wire_tensile_strength(wire, d)` reads
the minimum tensile strength of the drawing grade at the selected nominal diameter. The
stock records are separate from bulk fabrication materials and optimizer candidates.
Installed springs appear in the BOM with their wire grade, geometry and axial rating.
See [Springs](../LANGUAGE.md#96-springs) for the builder and the operating proofs.

| ident | grade and condition | E MPa | G MPa | density g/cm³ | corrected static operating limit |
|---|---|---:|---:|---:|---|
| `spring_wire_dh` | EN 10270-1:2024 DH, patented cold drawn | 206000 | 81500 | 7.85 | `0.45 * Rm` [estimated] |
| `spring_wire_14310` | EN 10270-3:2011 1.4310 NS, cold drawn, coiled/spooled T12 | 185000 | 70000 | 7.90 | `0.40 * Rm` [estimated] |

- **DH stock** uses EN 10270-1:2024 Table 3 column 7 for minimum tensile strength and
  column 2 for coiled-stock diameter deviation. Verified across 0.05–20 mm against the
  pinned table. At 2 mm the minimum is 1980 MPa and the deviation is ±0.025 mm. The
  older supplier excerpt has different tolerance boundaries, so the 2024 edition controls.
  [EN 10270-1:2024 Table 3](https://www.china-gauges.com/Uploads/download/67e9eb0c25aa2.pdf#page=10)
  · [Stahl-Becker strength excerpt](https://stahlbecker.de/en/tabellenanzeige?TableId=4527)
  · [Stahl-Becker tolerance excerpt](https://stahlbecker.de/en/tabellenanzeige?TableId=4526)
- **1.4310 NS stock** uses EN 10270-3:2011 Table 2 for the minimum drawn strength and
  Table 5 for coiled/spooled class T12 diameter deviation. At 2 mm the minimum is 1700 MPa
  and the deviation is ±0.025 mm. The upper limit is 10 mm. The first T12 tolerance is
  ±0.010 mm, so a supported nominal diameter must exceed 0.010 mm to give a positive lower bound.
  [EN 10270-3:2011 Table 2](https://cdn.standards.iteh.ai/samples/30610/31b68f42283b43fea884746f7a6a080f/SIST-EN-10270-3-2012.pdf#page=9)
  · [EN 10270-3:2011 Table 5, p. 11](https://www.scribd.com/document/689077342/BS-EN-10270-3-2011-1-092808)
  · [Stahl-Becker strength excerpt](https://stahlbecker.de/en/tabellenanzeige?TableId=4522)
- **Room-temperature design moduli and densities.** Gutekunst gives both E and G pairs.
  SCHERDEL supplies density and independently lists the same DH moduli. SCHERDEL lists
  G = 73000 MPa for 1.4310 NS and notes that G varies with condition and temperature.
  Datum uses Gutekunst's G = 70000 MPa for this model.
  [Gutekunst design moduli](https://blog.federnshop.com/en/design-of-metal-springs-part-1-basics/)
  · [SCHERDEL DH](https://federfibel.scherdel.com/English/50_Werkstoffe/D_DH_DIN.htm)
  · [SCHERDEL 1.4310 NS](https://federfibel.scherdel.com/English/50_Werkstoffe/D_1.4310NS_DIN.htm)
- **Compression model.** `d_max` and `d_min` are nominal diameter plus and minus the
  tabulated deviation [derived]. Each diameter interval is lower-open and upper-closed,
  with 0.05 mm included for DH. The spring index `D/d` is limited to 4–20. Datum uses
  EN 13906-1's nominal solid screen `0.56 * Rm` and the corrected operating screens
  above. Both use the drawn-stock minimum `Rm` with zero strengthening credit. The
  buckling deflection multiplier of 1.1, the guided maximum radial play of `d/2`, and
  the linear interpolation of diameter growth between free and solid are [estimated].
  [EN 13906-1:2013, §§7–10](https://cdn.standards.iteh.ai/samples/38074/dc919140f4c049d693d94831cb248018/SIST-EN-13906-1-2014.pdf)
  · [SCHERDEL Compression Springs, pp. 6–10](https://federfibel.scherdel.com/English/90_Druckversion/compression_springs.pdf)

Living hinges use the filament's tabulated Young's modulus for the web's
rotational stiffness and its repeated snap-strain limit for the bending
screen. Classify the fibres along +X in the relaxed web frame. A flat print
builds through the web thickness (+Y), so bending runs along the layers.
Building along the hinge axis (+Z) also keeps those fibres along the layers.
Use the across-layer allowance when the build direction has a component
along the relaxed span. Both printed halves must resolve to the same
filament, relaxed print direction and FDM settings.

## FDM process settings

`process fdm { … };` (first statement of `fn main`) and `part.process = fdm { … };`. A part's
resolved settings: built-in default ← the declared block ← enclosing assemblies' then its own
`fdm { … }` fields.

| setting | type | default | valid | source |
|---|---|---|---|---|
| `running_clearance` | Length | 0.3 mm | [0, 5 mm] | [estimated] per-side gap for separately printed parts that slide/rotate — the reviewed plan's value; ≥ the ~0.2 mm printer accuracy below plus margin. Calibrate with a clearance-ladder coupon. |
| `print_in_place_clearance` | Length | 0.4 mm | [0, 5 mm] | [estimated] per-side gap between parts printed already assembled (adjacent extrusions must not fuse), larger than `running_clearance`. |
| `xy_tolerance` | Length | 0.2 mm | [0, 5 mm] | ± in-plane deviation: "an Original Prusa will be accurate to at least 0.2 mm" — Prusa Knowledge Base, *Modeling with 3D printing in mind*. |
| `z_tolerance` | Length | 0.1 mm | [0, 5 mm] | [estimated] ± vertical deviation: half of the default 0.2 mm layer (a feature edge snaps to the nearest layer boundary). |
| `line_width` | Length | 0.45 mm | (0, 5 mm] | PrusaSlicer 2.6.0 `resources/profiles/PrusaResearch.ini`, `[print:*common*]` `extrusion_width = 0.45` (0.4 mm nozzle). |
| `layer_height` | Length | 0.2 mm | (0, 5 mm], ≤ `line_width` | PrusaSlicer 2.6.0, `[print:*0.20mm*]` `layer_height = 0.2`. |
| `perimeters` | Count | 2 | whole ≥ 1 | PrusaSlicer 2.6.0, `[print:*common*]` `perimeters = 2`. |
| `top_layers` | Count | 5 | whole ≥ 0 | PrusaSlicer 2.6.0, `[print:*0.20mm*]` `top_solid_layers = 5`. |
| `bottom_layers` | Count | 4 | whole ≥ 0 | PrusaSlicer 2.6.0, `[print:*0.20mm*]` `bottom_solid_layers = 4`. |
| `infill` | ratio | 0.2 | 0 < x ≤ 1 | PrusaSlicer 2.6.0, `[print:*common*]` `fill_density = 20%`. A FRACTION, `1` = solid. |
| `infill_stiffness_exponent` | ratio | 2.0 | [1, 4] | `k` in the infill stiffness `E · infill^k`: L. J. Gibson & M. F. Ashby, *Cellular Solids*, 2nd ed. (CUP 1997), ch. 5 — bending-dominated `E*/E_s ≈ (ρ*/ρ_s)²`, the conservative (more compliant) choice; the same default as `datum_fem::DEFAULT_INFILL_STIFFNESS_EXPONENT`. |

The build direction is the part's own **+Z** (its modeling frame is its print frame). The
two-zone FEM model's shell depth is `perimeters × line_width` (0.9 mm by default).

## For compiler work: reading a part's resolved values

```rust
let pm = design.part_manufacturing(part_shape);   // datum_core::ir::PartManufacturing
pm.process        // Option<process::BuiltinProcess>
pm.fdm            // Option<process::FdmSettings> (typed Quantities; .fem_print_inputs())
pm.material       // Option<&'static material::Material> (.mechanical, .fem_inputs())
design.default_manufacturing()                    // the design-level view (no part)
```

`FdmSettings::fem_print_inputs()` and `Material::fem_inputs()` map field for field onto
`datum_fem::PrintModel` and `datum_fem::Material` (MPa, mm, build axis `[0, 0, 1]`).
