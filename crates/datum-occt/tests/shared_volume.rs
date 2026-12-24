//! What the solids of one part share counts once wherever a volume is used, not only in a `volume`
//! obligation: the optimizer, the check that a part spins without a change, the one that a part comes
//! back to its seat. Held against unions of boxes on a grid, whose volume is a count of cells.

use std::collections::BTreeSet;

use datum_core::assembly::{build_graph, loose_parts, solve, ClaimKind};
use datum_core::discharge::{body_volume, discharge, Status};
use datum_core::geom::{GeometryBackend, Handle};
use datum_core::material::MATERIALS;
use datum_core::motion_infer::{twist_to_unlock, MatingAxis, TwistUnlock};
use datum_core::optimize::{
    optimize, select_material, Direction, MaterialConstraint, MaterialObjective, MaterialOutcome,
    NoFeasibleReason, NoMaterialReason, Objective, ObjectiveKind, OptimizeConfig, OptimizeOutcome,
};
use datum_core::pipeline::CompileInput;
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;

mod common;
use common::{quads_of_boxes, scratch, stl_of_quads};

/// Random numbers, the same ones in every run (xorshift64*).
struct Dice(u64);

impl Dice {
    fn of(seed: u64) -> Self {
        Dice(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }

    /// One of `0..n`.
    fn roll(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) % n
    }
}

/// A box on the 1 mm grid: its least corner and its size.
type Block = ([u64; 3], [u64; 3]);

/// Two to five boxes in a space of 14 mm: some apart, some that touch, some that overlap.
fn blocks(seed: u64) -> Vec<Block> {
    let mut d = Dice::of(seed);
    let count = 2 + d.roll(4);
    let one = |d: &mut Dice| {
        (
            [0; 3].map(|_: u64| d.roll(9)),
            [0; 3].map(|_: u64| 1 + d.roll(6)),
        )
    };
    (0..count).map(|_| one(&mut d)).collect()
}

fn cells((at, size): &Block) -> impl Iterator<Item = [u64; 3]> {
    let (at, size) = (*at, *size);
    let count = size.iter().product();
    (0..count).map(move |i: u64| {
        let [x, y] = [size[0], size[1]];
        [at[0] + i % x, at[1] + i / x % y, at[2] + i / x / y]
    })
}

/// What the boxes hold together (mm³), and whether some place is in three of them.
fn held(blocks: &[Block]) -> (f64, bool) {
    let mut times = std::collections::BTreeMap::new();
    for cell in blocks.iter().flat_map(cells) {
        *times.entry(cell).or_insert(0) += 1;
    }
    (times.len() as f64, times.values().any(|n| *n > 2))
}

/// The boxes as one part; `union` or `fuse`.
fn joined(blocks: &[Block], join: &str) -> String {
    let parts: Vec<String> = blocks
        .iter()
        .map(|([x, y, z], [a, b, c])| {
            format!("move(box({a}mm, {b}mm, {c}mm), {x}mm, {y}mm, {z}mm)")
        })
        .collect();
    format!("{join}({})", parts.join(", "))
}

/// The boxes as a design.
fn source(blocks: &[Block], join: &str) -> String {
    let part = joined(blocks, join);
    format!("fn main() {{ let part = {part}; emit part; }}")
}

fn solids(b: &mut OcctBackend, blocks: &[Block]) -> Vec<Handle> {
    blocks
        .iter()
        .map(|(at, size)| {
            let [a, b_, c] = size.map(|v| v as f64);
            let block = b.box3(a, b_, c).unwrap();
            b.translate(block, at[0] as f64, at[1] as f64, at[2] as f64)
                .unwrap()
        })
        .collect()
}

fn compound(b: &mut OcctBackend, blocks: &[Block]) -> Handle {
    let parts = solids(b, blocks);
    b.compound(&parts).unwrap()
}

/// How many random unions the two tests below look at.
fn rounds() -> u64 {
    let more = std::env::var("DATUM_VOLUME_ROUNDS").ok();
    more.and_then(|n| n.parse().ok()).unwrap_or(60)
}

// Value: protects=the bounds of what overlapping solids hold together contain the true volume, and are
// one number where no three of them share a place; fails_when=the volumes are added up, an overlap is
// taken off twice, or a contact counts as one; why_new=the obligation tests hold a dozen fixed unions
// against their volume; seam=body_volume; no_claim=curved solids (discharge.rs)
#[test]
fn the_volume_of_a_body_is_what_its_solids_hold_together() {
    let (mut one, mut two) = (0, 0);
    for seed in 0..rounds() {
        let blocks = blocks(seed);
        let (exact, three) = held(&blocks);
        let mut b = OcctBackend::new();
        let body = compound(&mut b, &blocks);
        let (low, high) = body_volume(&mut b, body).unwrap();
        let near = 1e-6 * exact;
        assert!(
            low <= exact + near && exact <= high + near,
            "{seed}: {low} {exact} {high}"
        );
        if !three {
            assert!(high - low <= near, "{seed}: {low} to {high}");
        }
        (one, two) = (one + usize::from(high - low <= near), two + 1);
    }
    assert!(one * 3 > two, "{one} of {two} are one number");
}

// Value: protects=a mesh whose faces point inwards has no volume, whatever stands beside it, in its own
// mesh or as a solid: the volume of the body is not known, and never less than its solids hold;
// fails_when=the kernel's sum, which takes such a mesh off the others, is refused only where nothing
// is left of it (a box of 5 x 8 x 2 beside one of 60 mm³ measured 20 mm³); why_new=the meshes tested
// before stand alone; seam=body_volume, volume_adds_up, counts_once; no_claim=which overlaps of
// meshes are measured (common_volume_overlap.rs)
#[test]
fn a_mesh_that_faces_inwards_gives_its_body_no_volume() {
    let dir = scratch("inwards");
    let mut b = OcctBackend::new();
    for seed in 0..rounds() {
        let blocks = blocks(seed);
        let inwards = seed % 2 == 0;
        let [at, size] = [blocks[0].0, blocks[0].1].map(|v| v.map(|c| c as f64));
        // Beside another box in the mesh now and then, which it cannot be a cavity of.
        let apart = ([40.0; 3], [9.0; 3], false);
        let mesh = [
            vec![(at, size, inwards)],
            vec![apart; seed as usize / 2 % 2],
        ]
        .concat();
        let path = dir.join(format!("{seed}.stl"));
        std::fs::write(&path, stl_of_quads(&quads_of_boxes(&mesh))).unwrap();
        let mark = b.arena_mark();
        let mut parts = vec![b.import_stl(&path).unwrap().0];
        parts.extend(solids(&mut b, &blocks[1..]));
        let body = b.compound(&parts).unwrap();
        match body_volume(&mut b, body) {
            Err(e) => assert!(
                inwards && e.message.contains("faces inwards"),
                "{seed}: {e:?}"
            ),
            Ok((low, high)) => {
                assert!(!inwards, "{seed}: {low} to {high}");
                let exact = held(&blocks).0 + 729.0 * (mesh.len() - 1) as f64;
                assert!(
                    low <= exact * (1.0 + 1e-6) && exact * (1.0 - 1e-6) <= high,
                    "{seed}: {low} {exact} {high}"
                );
            }
        }
        assert_eq!(b.volume_adds_up(body).is_err(), inwards, "{seed}");
        b.arena_truncate(mark).unwrap();
    }
}

// Value: protects=an upper bound on the volume of a part, and a mass budget, are left open where a mesh in
// it faces inwards; fails_when=the mesh is taken off the solids beside it, and a part of 140 mm³ keeps
// to 139 (`measured volume 20mm³`); why_new=the test above asks for the volume of one shape; seam=
// measure_leaf, design_volume; no_claim=the viewer (datum-cli cli_display.rs)
#[test]
fn an_upper_bound_is_open_where_a_mesh_faces_inwards() {
    let path = scratch("bound").join("part.datum");
    let source = "import_geometry c \"c.stl\";
        fn main() {
            process fdm { infill: 1.0 };
            let part = move(union(c, move(box(5mm, 8mm, 2mm), 4mm, 9mm, 9mm)), 1mm, 2mm, 3mm);
            obligation(volume(part) <= 139 * 1mm * 1mm * 1mm, fdm);
            emit part;
        }";
    std::fs::write(&path, source).unwrap();
    for inwards in [false, true] {
        let mesh = quads_of_boxes(&[([0.0; 3], [3.0, 4.0, 5.0], inwards)]);
        std::fs::write(path.with_file_name("c.stl"), stl_of_quads(&mesh)).unwrap();
        let design = datum_core::pipeline::compile_path(&path).design.unwrap();
        let bound = discharge(&design, &mut OcctBackend::new())
            .results
            .remove(0);
        // (Less than the lightest material makes of 140 mm³.)
        let chosen = select_material(
            CompileInput::Path(&path),
            MaterialConstraint::MassBudgetGrams(0.14),
            MaterialObjective::MinCost,
            &mut OcctBackend::new(),
        );
        let MaterialOutcome::None(no) = chosen else {
            panic!("{chosen:?}");
        };
        if inwards {
            assert_eq!(bound.status, Status::Indeterminate, "{bound:?}");
            assert!(bound.detail.contains("faces inwards"), "{bound:?}");
            assert!(
                matches!(&no, NoMaterialReason::Undecided(why) if why.contains("faces inwards")),
                "{no:?}"
            );
        } else {
            assert_eq!(bound.status, Status::Fail, "{bound:?}");
            assert!((bound.measured.unwrap() - 140.0).abs() < 1e-4, "{bound:?}");
            assert!(
                matches!(no, NoMaterialReason::NoneMeetsConstraint(_)),
                "{no:?}"
            );
        }
    }
}

// Value: protects=a material is chosen only when the part surely keeps to the budget, and none is
// refused that does (issue #69); where the bounds do not tell the answer is that it is not known;
// fails_when=the volumes of the solids are added up (every overlapping union was too heavy), or one
// bound stands for the volume; why_new=the other tests choose for one solid; seam=select_material,
// part_volume; no_claim=the material table
#[test]
fn a_mass_budget_is_held_against_what_the_part_holds() {
    let abs = MATERIALS.iter().find(|m| m.name == "ABS").unwrap();
    let (mut chosen, mut refused, mut open) = (0, 0, 0);
    for seed in 0..rounds() {
        let blocks = blocks(seed);
        let (exact, _) = held(&blocks);
        let source = source(&blocks, "union");
        // ABS is the lightest and the cheapest.
        let mass = abs.mass_grams(exact).unwrap();
        for (budget, fits) in [(mass * 1.001, true), (mass * 0.999, false)] {
            let outcome = select_material(
                CompileInput::Source(&source),
                MaterialConstraint::MassBudgetGrams(budget),
                MaterialObjective::MinCost,
                &mut OcctBackend::new(),
            );
            match outcome {
                MaterialOutcome::Chosen(c) => {
                    assert!(fits && c.material.name == "ABS", "{seed}: {c:?}\n{source}");
                    if let Some(m) = c.mass_grams {
                        assert!((m - mass).abs() < 1e-6 * mass, "{seed}: {m} for {mass}");
                    }
                    chosen += 1;
                }
                MaterialOutcome::None(NoMaterialReason::NoneMeetsConstraint(_)) => {
                    assert!(!fits, "{seed}: refused at {budget} g\n{source}");
                    refused += 1;
                }
                MaterialOutcome::None(NoMaterialReason::Undecided(why)) => {
                    assert!(why.contains("ABS") && why.contains("between"), "{why}");
                    assert!(
                        held(&blocks).1,
                        "{seed}: undecided with no place in three\n{source}"
                    );
                    open += 1;
                }
                other => panic!("{seed}: {other:?}\n{source}"),
            }
        }
    }
    assert!(
        chosen * 3 > open && refused * 3 > open,
        "{chosen} {refused} {open}"
    );
}

// Value: protects=each of the two bounds of a mass is held against the budget, also where they are so near
// to each other that the mass is shown as one number: a budget that is alike (within a millionth) with
// the low one alone is open; fails_when=their middle stands for the mass (ABS was chosen for
// 1000000.3 mm³, and the part holds 1000001.4); why_new=the bounds of the unions above are far apart;
// seam=Emitted::volume, select_material; no_claim=as above
#[test]
fn a_budget_between_two_near_bounds_is_open() {
    let abs = MATERIALS.iter().find(|m| m.name == "ABS").unwrap();
    // Three cubes in one place hold 1.4 mm³, and that it is 1 to 1.4 is known. A big one stands apart.
    let source = "fn main() {
        let part = union(box(100mm, 100mm, 100mm), move(box(1mm, 1mm, 1mm), 200mm, 0mm, 0mm),
            move(box(1mm, 1mm, 1mm), 200.2mm, 0mm, 0mm), move(box(1mm, 1mm, 1mm), 200.4mm, 0mm, 0mm));
        emit part;
    }";
    let select = |volume: f64| {
        select_material(
            CompileInput::Source(source),
            MaterialConstraint::MassBudgetGrams(abs.mass_grams(volume).unwrap()),
            MaterialObjective::MinCost,
            &mut OcctBackend::new(),
        )
    };
    // (A millionth is 1 mm³ here.)
    let refused = select(999_999.9);
    assert!(
        matches!(
            refused,
            MaterialOutcome::None(NoMaterialReason::NoneMeetsConstraint(_))
        ),
        "{refused:?}"
    );
    for volume in [1_000_000.1, 1_000_000.3] {
        match select(volume) {
            MaterialOutcome::None(NoMaterialReason::Undecided(why)) => {
                assert!(why.contains("ABS") && why.contains("between"), "{why}");
            }
            other => panic!("{volume}: {other:?}"),
        }
    }
    let chosen = select(1_000_000.5);
    let choice = chosen.choice().unwrap_or_else(|| panic!("{chosen:?}"));
    assert_eq!(choice.material.name, "ABS");
    let mass = choice.mass_grams.expect("shown as one number");
    assert!((mass - 1040.0).abs() < 0.01, "{mass}");
}

// Value: protects=where a solid member of a union overlaps one that is printed with sparse infill, the
// least the part can weigh is the solid one without the place they share, for an obligation and for a
// budget; fails_when=that place counts as solid (0.019 N, which the part may keep, was a hard FAIL), or
// the solid member counts for nothing and 0.018 N is left open; why_new=the sparse prints tested
// before share nothing; seam=PartSolids::bounds, counted_twice; no_claim=how much a printed part weighs
#[test]
fn a_place_shared_with_a_sparse_print_counts_for_nothing() {
    // 2000 mm³ solid and 1000 mm³ sparse, 500 of them in both: 2500 mm³ if all were solid, and at
    // least 1500. Of PLA that is 0.0304 N and 0.01824 N.
    let source = "fn main() {
        process fdm { infill: 0.2 };
        let a = box(20mm, 10mm, 10mm);
        a.process = fdm { infill: 1.0 };
        a.material = pla;
        let b = move(box(10mm, 10mm, 10mm), 15mm, 0mm, 0mm);
        b.material = pla;
        let part = union(a, b);
        obligation(weight(part) <= 0.031N, fdm);
        obligation(weight(part) <= 0.030N, fdm);
        obligation(weight(part) <= 0.019N, fdm);
        obligation(weight(part) <= 0.018N, fdm);
        emit part;
    }";
    let compiled = datum_core::pipeline::compile(source);
    let design = compiled
        .design
        .unwrap_or_else(|| panic!("{:?}", compiled.diagnostics));
    let report = discharge(&design, &mut OcctBackend::new());
    let status: Vec<Status> = report.results.iter().map(|r| r.status).collect();
    use Status::{Fail, Indeterminate, Pass};
    let want = [Pass, Indeterminate, Indeterminate, Fail];
    assert_eq!(status, want, "{:#?}", report.results);

    let abs = MATERIALS.iter().find(|m| m.name == "ABS").unwrap();
    let select = |volume: f64| {
        select_material(
            CompileInput::Source(source),
            MaterialConstraint::MassBudgetGrams(abs.mass_grams(volume).unwrap()),
            MaterialObjective::MinCost,
            &mut OcctBackend::new(),
        )
    };
    assert!(select(2501.0).is_chosen());
    for volume in [2499.0, 1501.0] {
        match select(volume) {
            MaterialOutcome::None(NoMaterialReason::Undecided(why)) => {
                assert!(
                    why.contains("SOLID") && why.contains("20 % infill"),
                    "{why}"
                );
            }
            other => panic!("{volume}: {other:?}"),
        }
    }
    let refused = select(1499.0);
    assert!(
        matches!(
            refused,
            MaterialOutcome::None(NoMaterialReason::NoneMeetsConstraint(_))
        ),
        "{refused:?}"
    );
}

// Value: protects=a design weighs what all of its deliverables hold together, each part once however often
// it is emitted, and nothing that nobody emits, wherever that stands in the source; fails_when=the last
// shape of the source is weighed (issue #93), one of several emits, or a part of an emitted assembly
// twice; why_new=the other designs emit one part; seam=optimize::emitted, part_volume; no_claim=the
// poses of a machine (below)
#[test]
fn what_a_design_emits_is_weighed_together() {
    let mut kinds = BTreeSet::new();
    for seed in 0..rounds() {
        let mut d = Dice::of(seed + 9000);
        let (mut early, mut late) = (String::new(), String::new());
        let (mut exact, mut three, mut emits, mut unused) = (0.0, false, 0, 0);
        let mut before: Option<usize> = None;
        for i in 0..(1 + d.roll(4) as usize) {
            let part = blocks(1000 + 10 * seed + i as u64);
            early += &format!("let p{i} = {};\n", joined(&part, "union"));
            let what = match (d.roll(6), before) {
                (0 | 1, _) if i > 0 => {
                    unused += 1;
                    continue;
                }
                (2, _) => format!("emit p{i}; emit p{i};"),
                (3, Some(b)) => format!("emit assembly(p{i}, p{b});"),
                (4, _) => format!("emit assembly(p{i}, p{i}); emit p{i};"),
                _ => format!("emit p{i};"),
            };
            before = Some(i);
            emits += what.matches("emit").count();
            // Right after the part or at the end of the source.
            [&mut early, &mut late][d.roll(2) as usize].push_str(&what);
            let (holds, any) = held(&part);
            (exact, three) = (exact + holds, three || any);
        }
        kinds.insert((emits > 1, unused > 0, three));
        let source = format!("fn main() {{ {early}{late} }}");
        let outcome = select_material(
            CompileInput::Source(&source),
            MaterialConstraint::MassBudgetGrams(1e9),
            MaterialObjective::MinMass,
            &mut OcctBackend::new(),
        );
        let choice = outcome
            .choice()
            .unwrap_or_else(|| panic!("{outcome:?}\n{source}"));
        assert_eq!(choice.weighed.is_some(), emits > 1, "{source}");
        let mass = choice.material.mass_grams(exact).unwrap();
        let told = (choice.mass_between).or(choice.mass_grams.map(|m| (m, m)));
        let (low, high) = told.unwrap();
        let near = 1e-6 * mass;
        assert!(
            low <= mass + near && mass <= high + near,
            "{mass} is not between {low} and {high}\n{source}"
        );
        assert!(three || high - low <= near, "{low} to {high}\n{source}");
    }
    assert!(kinds.len() > 5, "{kinds:?}");
}

// Value: protects=a machine that is emitted in two poses weighs as much as in one, as it is bought and
// printed once, and that is said; two machines weigh both; fails_when=each pose counts, or the second
// machine counts as a pose; why_new=the parts above have no connectors; seam=optimize::emitted,
// RepeatedPose; no_claim=when two machines are the same one (part_plan.rs)
#[test]
fn a_machine_in_two_poses_weighs_once() {
    let poses = include_str!("../../../examples/compression_spring_travel.datum");
    let mass = |source: &str| {
        let outcome = select_material(
            CompileInput::Source(source),
            MaterialConstraint::MassBudgetGrams(1e6),
            MaterialObjective::MinMass,
            &mut OcctBackend::new(),
        );
        let choice = outcome.choice().unwrap_or_else(|| panic!("{outcome:?}"));
        (choice.mass_grams.unwrap(), choice.weighed.clone())
    };
    let [pose, emit] = ["let pressed = plunger_fixture(28mm);", "emit pressed;"];
    assert!(poses.contains(pose) && poses.contains(emit));
    let single = poses.replace(pose, "").replace(emit, "");
    let (one, said) = mass(&single);
    assert_eq!(said, None);
    let (both, said) = mass(poses);
    assert!((both - one).abs() < 1e-6 * one, "{both} {one}");
    let said = said.unwrap();
    assert!(
        said.contains("not weighed: `pressed` (the same machine in another pose)"),
        "{said}"
    );
    let block = "emit extended;\n let other = box(10mm, 10mm, 10mm); emit other;";
    let (more, said) = mass(&single.replace("emit extended;", block));
    assert!((more - one - 1.04).abs() < 1e-6 * one, "{more} {one}");
    assert!(said.unwrap().ends_with(", `other`"));
}

/// The mass of `part(w: 10mm)` made smallest over `w` from 6 mm to 20 mm.
fn lightest(part: &str) -> OptimizeOutcome {
    let source = format!(
        "fn part(w: Length) -> Solid {{ return {part}; }}\nfn main() {{ emit part(w: 10mm); }}"
    );
    let kind = ObjectiveKind::Mass(MATERIALS[0]);
    let direction = Direction::Minimize;
    let config = OptimizeConfig::new(&source, "w", 6.0, 20.0, Objective { direction, kind });
    optimize(&config, &mut OcctBackend::new)
}

// Value: protects=the lightest feasible value is found by what the part holds, with its true mass, and
// not at all where the bounds of the two ends overlap; fails_when=the mass objective adds up the
// solids (the wider one seems heavier when its boxes overlap more: 6 mm was the answer below), or a
// range is compared by one of its ends; why_new=the other mass test varies one solid; seam=
// optimize::mass; no_claim=a mass that is not monotone in the parameter (cli_optimize.rs)
#[test]
fn the_lightest_value_is_found_by_what_the_part_holds() {
    // A box of 30 x 10 x 10 in which another one of width `w` hides, and a third that shrinks as `w`
    // grows by half as much.
    let part = "union(box(30mm, 10mm, 10mm), box(w, 10mm, 10mm), \
                move(box(20mm - w / 2, 10mm, 10mm), 40mm, 0mm, 0mm))";
    let outcome = lightest(part);
    let point = outcome.point().unwrap_or_else(|| panic!("{outcome:?}"));
    assert_eq!(point.value, 20.0);
    let mass = MATERIALS[0].mass_grams(4000.0).unwrap();
    assert!(
        (point.objective.unwrap() - mass).abs() < 1e-6 * mass,
        "{point:?}"
    );

    // Three boxes in one place: between which bounds the mass lies is known, not where.
    let part = "union(box(20mm, 10mm, 10mm), move(box(20mm, 10mm, 10mm), 5mm, 0mm, 0mm), \
                move(box(16mm + w / 10, 10mm, 10mm), 10mm, 0mm, 0mm))";
    match lightest(part) {
        OptimizeOutcome::NoFeasible(NoFeasibleReason::Undecided(why)) => {
            assert!(why.contains("between"), "{why}");
        }
        other => panic!("{other:?}"),
    }
}

// Value: protects=two masses that are each known within a millionth are compared by their bounds, and
// the lower value is the answer where `w` changes no mass; fails_when=the middles of the bounds are
// compared, or the rounding of the kernel leaves open which of two equal masses is less; why_new=the
// bounds above are far apart, and there every end has another mass; seam=optimize::mass, Figure::is_like;
// no_claim=as above
#[test]
fn near_bounds_are_compared_as_bounds() {
    // Three cubes in one place: 0.9 mm³ of them are not known. The box adds 0.3 to 1 mm³.
    let cubes = "box(1.31mm, 1.31mm, 1.31mm)";
    let part = format!(
        "union(box(100mm, 100mm, 100mm), move(box(w / 20, 1mm, 1mm), 150mm, 0mm, 0mm), \
         move({cubes}, 200mm, 0mm, 0mm), move({cubes}, 200.262mm, 0mm, 0mm), \
         move({cubes}, 200.524mm, 0mm, 0mm))"
    );
    match lightest(&part) {
        OptimizeOutcome::NoFeasible(NoFeasibleReason::Undecided(why)) => {
            assert!(why.contains("between"), "{why}");
        }
        other => panic!("{other:?}"),
    }
    // A rib that moves along the plate it stands in.
    let part = "union(box(40mm, 10mm, 3mm), move(cylinder(4mm, 9mm, datum_z()), w, 5mm, 0mm))";
    let outcome = lightest(part);
    let point = outcome.point().unwrap_or_else(|| panic!("{outcome:?}"));
    assert_eq!(point.value, 6.0);
}

// Value: protects=a value at which the part cannot be built is no answer, with or without obligations, and
// the mass at the other values is still compared; fails_when=a design without obligations, or with some on
// another part, counts as feasible unbuilt (`optimal r = 0mm [FEASIBLE]` where nothing is left of the
// part), or the mass there, which nobody can measure, leaves the best value open; why_new=the parts of the
// other searches can always be built; seam=feasibility_at; no_claim=how close to the bound it gets
#[test]
fn a_value_that_cannot_be_built_is_no_answer() {
    let block = "box(10mm, 10mm, 10mm)";
    // The tool takes all but the first `r` of the block.
    let left = format!("cut({block}, move(box(10mm, 10mm, 12mm), r, 0mm, -1mm))");
    let other = format!(
        "let stop = move({block}, 30mm, 0mm, 0mm);
         obligation(volume(stop) >= 900 * 1mm * 1mm * 1mm, fdm);
         return assembly({left}, stop);"
    );
    for body in [format!("return {left};"), other] {
        let source = format!(
            "fn main() {{ process fdm; emit part(r: 1mm); }}
             fn part(r: Length) -> Part {{ {body} }}"
        );
        let best = |objective: Objective| {
            let config = OptimizeConfig::new(&source, "r", 0.0, 8.0, objective);
            let outcome = optimize(&config, &mut OcctBackend::new);
            let point = outcome.point().unwrap_or_else(|| panic!("{outcome:?}"));
            point.value
        };
        let heaviest = Objective {
            direction: Direction::Maximize,
            kind: ObjectiveKind::Mass(MATERIALS[0]),
        };
        assert_eq!(best(heaviest), 8.0, "{source}");
        for least in [
            Objective::minimize_param(),
            Objective::minimize_mass(MATERIALS[0]),
        ] {
            let r = best(least);
            assert!(r > 0.0 && r < 0.01, "{r}\n{source}");
        }
    }
}

// Value: protects=whether a value is feasible is asked of what the design emits, of every deliverable, and
// of nothing else; fails_when=a shape after the `emit` that can be built hides that the emitted part
// cannot (`FEASIBLE` for a part with nothing left), or one that cannot be built takes every value away;
// why_new=the test above builds nothing else; seam=Emitted::build, Emitted::discharge; no_claim=as above
#[test]
fn a_shape_nobody_emits_decides_nothing() {
    let block = "box(10mm, 10mm, 10mm)";
    let left = format!("cut({block}, move(box(10mm, 10mm, 12mm), r, 0mm, -1mm))");
    let nothing = "let _ = cut(box(1mm, 1mm, 1mm), box(9mm, 9mm, 9mm));";
    let search = |main: &str, part: &str, objective: Objective| {
        let source = format!(
            "struct Bond {{ w: Length }}
             fn main() {{ process fdm; {main} }}
             fn part(r: Length) -> {part}"
        );
        let config = OptimizeConfig::new(&source, "r", 0.0, 8.0, objective);
        let outcome = optimize(&config, &mut OcctBackend::new);
        let point = outcome
            .point()
            .unwrap_or_else(|| panic!("{outcome:?}\n{source}"));
        point.value
    };
    let least = [
        Objective::minimize_param(),
        Objective::minimize_mass(MATERIALS[0]),
    ];
    for main in [
        format!("emit part(r: 1mm); let _ = {block};"),
        format!("emit part(r: 1mm); let other = {block}; emit other;"),
    ] {
        for objective in least {
            let r = search(&main, &format!("Solid {{ return {left}; }}"), objective);
            assert!(r > 0.0 && r < 0.01, "{r}\n{main}");
        }
    }
    // The gap is 9 mm less `r`: 5 mm at `r` = 4.
    let gap = format!(
        "Part {{ let a = {block}; let b = move({block}, 19mm - r, 0mm, 0mm);
         obligation(clearance(a, b) >= 5mm, fdm); {nothing} return assembly(a, b); }}"
    );
    let main = format!("emit part(r: 1mm); {nothing}");
    let r = search(&main, &gap, Objective::maximize_param());
    assert!((r - 4.0).abs() < 0.01, "{r}");
    // A post that stands beside the plate, 5 mm less `r` away, as an assembly has it that is emitted
    // before the plate.
    let main = format!(
        "let plate = part(r: 1mm); let post = {block}; let pin = box(1mm, 1mm, 1mm);
         glue(provide(plate.top, Bond {{ w: 5mm }}, move(pin, 5mm, 0mm, 0mm)),
             provide(post.foot, Bond {{ w: 5mm }}, pin));
         obligation(clearance(plate, post) <= 1mm, fdm);
         emit assembly(plate, post); emit plate;"
    );
    let plate = "Solid { return box(r, 10mm, 10mm); }";
    let r = search(&main, plate, Objective::minimize_param());
    assert!((r - 4.0).abs() < 0.01, "{r}");
}

// Value: protects=a mass that the kernel cannot measure leaves open which value is the best, and says why;
// fails_when=that ends as a wrong configuration (exit 1, "build without OCCT") or the volume of an open
// mesh counts; why_new=the other mass objectives can be measured; seam=mass_at, no_mass; no_claim=the
// exit code (datum-cli cli_optimize.rs)
#[test]
fn a_mass_that_cannot_be_measured_leaves_the_best_value_open() {
    let dir = tempfile::tempdir().unwrap();
    // One triangle: a mesh that is open.
    let sheet =
        "solid s\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 9 0 0\nvertex 0 9 0\n\
                 endloop\nendfacet\nendsolid s\n";
    std::fs::write(dir.path().join("sheet.stl"), sheet).unwrap();
    let path = dir.path().join("part.datum");
    let source = "import_geometry c \"sheet.stl\";
        fn part(w: Length) -> Solid { return union(c, move(box(w, 10mm, 10mm), 20mm, 0mm, 0mm)); }
        fn main() { emit part(w: 10mm); }";
    std::fs::write(&path, source).unwrap();
    let input = CompileInput::Path(&path);
    let objective = Objective::minimize_mass(MATERIALS[0]);
    let config = OptimizeConfig::from_input(input, "w", 5.0, 20.0, objective);
    match optimize(&config, &mut OcctBackend::new) {
        OptimizeOutcome::NoFeasible(NoFeasibleReason::Undecided(why)) => assert!(
            why.contains("at w = 5 the mass could not be measured") && why.contains("open surface"),
            "{why}"
        ),
        other => panic!("{other:?}"),
    }
}

/// A turntable made of these solids about its axis, in a round pocket.
fn turntable(solids: &str) -> String {
    format!(
        "struct Seat {{ d: Length }}
         fn main() {{
             process fdm;
             let hole = move(cylinder(20mm, 10mm, datum_z()), 25mm, 20mm, 7mm);
             let tray = cut(box(50mm, 40mm, 10mm), hole);
             provide(tray.pocket, Seat {{ d: 20mm }}, hole);
             let disc = move(union({solids}), 0mm, 0mm, 0mm);
             provide(disc.seat, Seat {{ d: 20mm }}, cylinder(1mm, 1mm, datum_z()));
             nest(tray.pocket, disc.seat);
             emit assembly(tray, disc);
         }}"
    )
}

/// Whether the disc is proven to look the same when it turns, on a thread of its own (the proofs of a
/// thread are remembered).
fn spin(source: String) -> Status {
    let dir = scratch("spin");
    for (name, inwards) in [("outwards", false), ("inwards", true)] {
        let lug = [([4.0, -2.0, 3.0], [4.0, 4.0, 2.0], inwards)];
        let stl = stl_of_quads(&quads_of_boxes(&lug));
        std::fs::write(dir.join(format!("{name}.stl")), stl).unwrap();
    }
    let path = dir.join("part.datum");
    std::fs::write(&path, source).unwrap();
    let prove = move || {
        let compiled = datum_core::pipeline::compile_path(&path);
        let design = compiled
            .design
            .unwrap_or_else(|| panic!("{:?}", compiled.diagnostics));
        let graph = build_graph(&design);
        let solved = solve(&design, &graph);
        let loose = loose_parts(&design, &graph, &solved);
        let report = prove_retention(&design, &graph, &solved, &loose, &mut OcctBackend::new());
        let spin = report
            .results
            .iter()
            .find(|r| r.claim.kind == ClaimKind::Spin);
        spin.expect("a spin claim").status
    };
    std::thread::spawn(prove).join().unwrap()
}

// Value: protects=a round part made of solids that overlap is round: turned about its axis it fills its
// own place; fails_when=its volume is added up, so that no copy seems to fill it (a false `free to
// spin`, issue #69), or a part that is not round passes; why_new=the other nests hold one solid;
// seam=probe_spin, body_volume; no_claim=what holds a part that is not round
#[test]
fn a_round_part_of_overlapping_solids_is_round() {
    let round = "cylinder(19mm, 2mm, datum_z()), cylinder(12mm, 4mm, datum_z())";
    assert_eq!(spin(turntable(round)), Status::Pass);
    let lug = format!("{round}, move(box(4mm, 4mm, 2mm), 4mm, -2mm, 3mm)");
    assert_eq!(spin(turntable(&lug)), Status::Fail);
    // Three in one place: between which bounds the volume lies is known, so whether the turned copy
    // fills it is not, unless it shares less than the disc shares with itself.
    let lug = format!(
        "{round}, cylinder(16mm, 3mm, datum_z()), move(box(3mm, 2mm, 2mm), 1mm, -1mm, 3mm)"
    );
    assert_eq!(spin(turntable(&lug)), Status::Fail);
    let three =
        "cylinder(19mm, 2mm, datum_z()), move(cylinder(12mm, 4mm, datum_z()), 0mm, 0mm, 1mm),
                 move(cylinder(16mm, 1.5mm, datum_z()), 0mm, 0mm, 1.5mm)";
    assert_eq!(spin(turntable(three)), Status::Indeterminate);
}

// Value: protects=a round disc with a lug from a mesh is not round, whichever way the mesh faces;
// fails_when=a mesh that faces inwards takes its volume off the disc's, so that the turned copy seems to
// fill it (a false `turning it changes nothing`); why_new=the lugs above are solids; seam=probe_spin,
// fills_own_place, volume_adds_up; no_claim=as above
#[test]
fn a_lug_from_a_mesh_is_seen_whichever_way_it_faces() {
    let with = |name: &str| {
        let disc = turntable(&format!("cylinder(19mm, 3.5mm, datum_z()), {name}"));
        spin(format!("import_geometry {name} \"{name}.stl\";\n{disc}"))
    };
    assert_eq!(with("outwards"), Status::Fail);
    assert_eq!(with("inwards"), Status::Indeterminate);
}

// Value: protects=the twist that frees a bayonet is found for a plug of solids that overlap;
// fails_when=the plug's added-up volume says that it does not come back to its seat, and the search
// ends without a twist; why_new=the other plugs are one solid; seam=reverse_reseats, body_volume;
// no_claim=the twist itself (motion_infer.rs)
#[test]
fn a_plug_of_overlapping_solids_comes_back_to_its_seat() {
    let mut b = OcctBackend::new();
    // The roof with one notch at 30 degrees, and the plug below it, of motion_infer.rs.
    let blank = b.cylinder(40.0, 6.0).unwrap();
    let blank = b.translate(blank, 0.0, 0.0, 15.0).unwrap();
    let hole = b.cylinder(26.0, 8.0).unwrap();
    let hole = b.translate(hole, 0.0, 0.0, 14.0).unwrap();
    let ring = b.cut(blank, hole).unwrap();
    let notch = b.box3(12.0, 14.0, 10.0).unwrap();
    let notch = b.translate(notch, 11.0, -7.0, 13.0).unwrap();
    let notch = b.rotate(notch, 0.0, 0.0, 1.0, 30f64.to_radians()).unwrap();
    let roof = b.cut(ring, notch).unwrap();
    let lug = b.box3(10.0, 6.0, 5.0).unwrap();
    let lug = b.translate(lug, 10.0, -3.0, 9.0).unwrap();
    let shaft = b.cylinder(24.0, 30.0).unwrap();
    let core = b.box3(14.0, 14.0, 20.0).unwrap();
    let core = b.translate(core, -7.0, -7.0, 5.0).unwrap();
    let plug = b.compound(&[shaft, core, lug]).unwrap();
    let axis = MatingAxis {
        dir: [0.0, 0.0, 1.0],
        loc: [0.0; 3],
    };
    let out = twist_to_unlock(&mut b, plug, &[roof], axis, 28.0, 2.0, 20.3);
    assert!(matches!(out, TwistUnlock::Unlocked { .. }), "{out:?}");
}

/// (The generator makes every kind of union.)
#[test]
fn the_random_unions_are_of_every_kind() {
    let kinds: BTreeSet<(bool, bool)> = (0..60)
        .map(|seed| {
            let blocks = blocks(seed);
            let sum: u64 = blocks.iter().map(|b| b.1.iter().product::<u64>()).sum();
            let (exact, three) = held(&blocks);
            (sum as f64 > exact, three)
        })
        .collect();
    assert_eq!(
        kinds.len(),
        3,
        "apart, overlapping two by two, three in one place"
    );
}
