//! The VERDICT CACHE (`DATUM_GATE_CACHE`, `src/verdict_cache.rs`) and STEP files that load
//! ANOTHER file. A verdict is keyed on the bytes of every imported asset; a STEP assembly whose
//! component is an external reference makes OpenCASCADE read the referenced file too, and no key
//! holds its bytes — so the cache stands down for the run. OCCT 7.9 follows such a reference
//! through a `DOCUMENT_FILE` (short `DCMFL`) or a `PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS`
//! (short `PDWAD`) naming a plain `DOCUMENT`; each form is written here, the referenced part
//! grown into a collision between two cached runs, and the second run must report what a fresh
//! run reports. Requires the default `occt` feature. Each `datum` run is its own process.

use std::path::{Path, PathBuf};
use std::process::Command;

fn tmp(stem: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!(
        "cli_verdict_cache_external_refs_{stem}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create the test dir");
    dir
}

/// One run: exit code, stdout, stderr without the profile lines, and the profile lines.
#[derive(Debug)]
struct Run {
    code: Option<i32>,
    stdout: String,
    stderr: String,
    profile: String,
}

impl Run {
    fn cache_lines(&self, what: &str) -> usize {
        self.profile
            .lines()
            .filter(|l| l.contains("] verdict cache: ") && l.contains(what))
            .count()
    }
}

/// `datum <args>` in `dir` with the verdict cache at `cache` (`None`: `off`), the profile on (it
/// says what the cache did), the geometry cache off (the user's is never filled) and every
/// switch the key reads cleared.
fn datum(dir: &Path, args: &[&str], cache: Option<&Path>) -> Run {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.args(args)
        .current_dir(dir)
        .env("DATUM_ASSEMBLY_PROFILE", "1")
        .env("DATUM_GEOM_CACHE", "off");
    for v in [
        "DATUM_MESH_DEBUG",
        "DATUM_INSERTION_DEBUG",
        "DATUM_JOINT_PROFILE",
        "DATUM_MOTION_PROFILE",
        "DATUM_INFER_DEBUG",
        "DATUM_GEOM_MEMO",
        "DATUM_MESH_COLLISION",
        "DATUM_LOWERING_MEMO",
        "DATUM_CONCURRENT_PHASES",
        "DATUM_ASSEMBLY_LANES",
        "DATUM_SHARED_MESHES",
    ] {
        c.env_remove(v);
    }
    match cache {
        Some(dir) => c.env("DATUM_GATE_CACHE", dir),
        None => c.env("DATUM_GATE_CACHE", "off"),
    };
    let out = c.output().expect("run datum");
    let stderr = String::from_utf8_lossy(&out.stderr);
    let (profile, rest): (Vec<&str>, Vec<&str>) = stderr
        .split_inclusive('\n')
        .partition(|l| l.starts_with("[assembly-profile]"));
    Run {
        code: out.status.code(),
        stdout: String::from_utf8_lossy(&out.stdout).into_owned(),
        stderr: rest.concat(),
        profile: profile.concat(),
    }
}

/// The assembly `asm` as OpenCASCADE writes it with an external reference, without the
/// reference itself: one component `part` (its product definition `#27`, an empty shape
/// representation) placed at x = 1 mm.
const ASSEMBLY: &str = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Open CASCADE Model'),'2;1');
FILE_NAME('Open CASCADE Shape Model','2026-12-10T15:39:37',('Author'),(
    'Open CASCADE'),'Open CASCADE STEP processor 7.9','Open CASCADE 7.9'
  ,'Unknown');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
#1 = APPLICATION_PROTOCOL_DEFINITION('international standard',
  'automotive_design',2000,#2);
#2 = APPLICATION_CONTEXT(
  'core data for automotive mechanical design processes');
#3 = SHAPE_DEFINITION_REPRESENTATION(#4,#10);
#4 = PRODUCT_DEFINITION_SHAPE('','',#5);
#5 = PRODUCT_DEFINITION('design','',#6,#9);
#6 = PRODUCT_DEFINITION_FORMATION('','',#7);
#7 = PRODUCT('asm','asm','',(#8));
#8 = PRODUCT_CONTEXT('',#2,'mechanical');
#9 = PRODUCT_DEFINITION_CONTEXT('part definition',#2,'design');
#10 = SHAPE_REPRESENTATION('',(#11,#15),#19);
#11 = AXIS2_PLACEMENT_3D('',#12,#13,#14);
#12 = CARTESIAN_POINT('',(0.,0.,0.));
#13 = DIRECTION('',(0.,0.,1.));
#14 = DIRECTION('',(1.,0.,-0.));
#15 = AXIS2_PLACEMENT_3D('',#16,#17,#18);
#16 = CARTESIAN_POINT('',(1.,0.,0.));
#17 = DIRECTION('',(0.,0.,1.));
#18 = DIRECTION('',(1.,0.,-0.));
#19 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3)
GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#23)) GLOBAL_UNIT_ASSIGNED_CONTEXT(
(#20,#21,#22)) REPRESENTATION_CONTEXT('Context #1',
  '3D Context with UNIT and UNCERTAINTY') );
#20 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#21 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#22 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );
#23 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#20,
  'distance_accuracy_value','confusion accuracy');
#24 = PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#7));
#25 = SHAPE_DEFINITION_REPRESENTATION(#26,#32);
#26 = PRODUCT_DEFINITION_SHAPE('','',#27);
#27 = PRODUCT_DEFINITION('design','',#28,#31);
#28 = PRODUCT_DEFINITION_FORMATION('','',#29);
#29 = PRODUCT('part','part','',(#30));
#30 = PRODUCT_CONTEXT('',#2,'mechanical');
#31 = PRODUCT_DEFINITION_CONTEXT('part definition',#2,'design');
#32 = SHAPE_REPRESENTATION('',(#11),#33);
#33 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3)
GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#37)) GLOBAL_UNIT_ASSIGNED_CONTEXT(
(#34,#35,#36)) REPRESENTATION_CONTEXT('Context #1',
  '3D Context with UNIT and UNCERTAINTY') );
#34 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#35 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#36 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );
#37 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#34,
  'distance_accuracy_value','confusion accuracy');
#38 = CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#39,#41);
#39 = ( REPRESENTATION_RELATIONSHIP('','',#32,#10)
REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#40)
SHAPE_REPRESENTATION_RELATIONSHIP() );
#40 = ITEM_DEFINED_TRANSFORMATION('','',#11,#15);
#41 = PRODUCT_DEFINITION_SHAPE('Placement','Placement of an item',#42);
#42 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#5,#27,$);
#43 = PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#29));
";

/// The external reference to `extpart.stp` exactly as OpenCASCADE writes it (AP214: the
/// component's document through a product definition with associated documents), its
/// document file spelled `KEYWORD`.
const OCCT_REFERENCE: &str = "#44 = DOCUMENT_PRODUCT_EQUIVALENCE('equivalence',$,#45,#47);
#45 = DOCUMENT('','',$,#46);
#46 = DOCUMENT_TYPE('configuration controlled document version');
#47 = PRODUCT_DEFINITION_FORMATION('1','',#48);
#48 = PRODUCT('20001','extpart.stp-Doc','',(#49));
#49 = PRODUCT_CONTEXT('',#50,'');
#50 = APPLICATION_CONTEXT('');
#51 = PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS('1','',#47,#52,(#53)
  );
#52 = PRODUCT_DEFINITION_CONTEXT('digital document definition',#50,'');
#53 = KEYWORD('extpart.stp','',$,#54,'',$);
#54 = DOCUMENT_TYPE('');
#55 = APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT('extpart.stp',#56,#57,(
    #53));
#56 = IDENTIFICATION_ROLE('external document id and location',$);
#57 = EXTERNAL_SOURCE(IDENTIFIER('extpart.stp'));
#58 = ROLE_ASSOCIATION(#59,#60);
#59 = OBJECT_ROLE('mandatory',$);
#60 = APPLIED_DOCUMENT_REFERENCE(#45,'',(#27));
#61 = PROPERTY_DEFINITION_REPRESENTATION(#62,#63);
#62 = PROPERTY_DEFINITION('document property','',#53);
#63 = REPRESENTATION('document format',(#64),#65);
#64 = DESCRIPTIVE_REPRESENTATION_ITEM('data format','STEP AP214');
#65 = REPRESENTATION_CONTEXT('','document parameters');
#66 = DOCUMENT_REPRESENTATION_TYPE('digital',#53);
#67 = APPLICATION_PROTOCOL_DEFINITION('version 1.1','pdm_schema',1999,
  #50);
#68 = PRODUCT_RELATED_PRODUCT_CATEGORY('document',$,(#48));
";

/// A document reference straight to its document file (no product definition with associated
/// documents anywhere), the file spelled `KEYWORD`.
const DIRECT_REFERENCE: &str = "#53 = KEYWORD('extpart.stp','',$,#54,'',$);
#54 = DOCUMENT_TYPE('');
#55 = APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT('extpart.stp',#56,#57,(#53));
#56 = IDENTIFICATION_ROLE('external document id and location',$);
#57 = EXTERNAL_SOURCE(IDENTIFIER('extpart.stp'));
#58 = ROLE_ASSOCIATION(#59,#60);
#59 = OBJECT_ROLE('mandatory',$);
#60 = APPLIED_DOCUMENT_REFERENCE(#53,'',(#27));
";

/// The STEP assembly whose component loads `extpart.stp` through `form`.
fn assembly_step(form: &str) -> String {
    let tail = "ENDSEC;\nEND-ISO-10303-21;\n";
    match form {
        // What OpenCASCADE writes, and the reviewer's edit of it (one keyword).
        "document_file" => {
            ASSEMBLY.to_string() + &OCCT_REFERENCE.replace("KEYWORD", "DOCUMENT_FILE") + tail
        }
        "occt_dcmfl" => ASSEMBLY.to_string() + &OCCT_REFERENCE.replace("KEYWORD", "DCMFL") + tail,
        // Only the short document file name names the file.
        "dcmfl" => ASSEMBLY.to_string() + &DIRECT_REFERENCE.replace("KEYWORD", "DCMFL") + tail,
        // AP203: the component's own product definition names a plain DOCUMENT — no document
        // file anywhere.
        "pdwad_long" | "pdwad_short" => {
            let keyword = if form == "pdwad_long" {
                "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS"
            } else {
                "PDWAD"
            };
            ASSEMBLY.replace(
                "#27 = PRODUCT_DEFINITION('design','',#28,#31);",
                &format!("#27 = {keyword}('design','',#28,#31,(#45));"),
            ) + "#45 = DOCUMENT('','extpart.stp',$,#46);\n\
                 #46 = DOCUMENT_TYPE('configuration controlled document version');\n"
                + tail
        }
        other => panic!("no form {other}"),
    }
}

/// `extpart.stp` in `dir`: a block `length` × 10 × 10 mm with a corner at the origin, written by
/// `datum build`, moved into place in one rename (the cache sees a replaced file).
fn write_part(dir: &Path, length_mm: u32) {
    let work = dir.join(format!("part{length_mm}"));
    std::fs::create_dir_all(&work).expect("part dir");
    let source = work.join("part.datum");
    std::fs::write(
        &source,
        format!("fn main() {{\n    process fdm;\n    emit box({length_mm}mm, 10mm, 10mm);\n}}\n"),
    )
    .expect("write the part");
    let step = work.join("extpart.stp");
    let source = source.to_string_lossy().into_owned();
    let out = step.to_string_lossy().into_owned();
    let built = datum(&work, &["build", &source, "-o", &out], None);
    assert_eq!(built.code, Some(0), "build the part: {built:?}");
    std::fs::rename(&step, dir.join("extpart.stp")).expect("replace the part");
}

/// A cached `datum assembly` on a STEP assembly whose component loads `extpart.stp` through
/// `form`: the referenced part changes between two cached runs (the assembly file does not),
/// and each cached run reports exactly what a fresh run (cache off) reports, the cache standing
/// down for the run. The fresh runs must differ — the kernel follows the reference — or the
/// check would pass vacuously.
fn a_changed_referenced_file_is_never_stale(form: &str) {
    let dir = tmp(form);
    let cache = dir.join("cache");
    std::fs::write(dir.join("main.stp"), assembly_step(form)).expect("write the assembly");
    let design = dir.join("pick.datum");
    std::fs::write(
        &design,
        "import_geometry g \"main.stp#asm\";\n\
         fn main() {\n    process fdm;\n    \
         let block = move(box(5mm, 5mm, 5mm), 20mm, 0mm, 0mm);\n    \
         let u = union(g, block);\n    emit u;\n}\n",
    )
    .expect("write the design");
    let design = design.to_string_lossy().into_owned();
    let args = ["assembly", design.as_str()];

    // The referenced part 10 mm long (x 1..11 mm): clear of the block (x 20..25 mm).
    write_part(&dir, 10);
    let fresh_clear = datum(&dir, &args, None);
    let warm_cache = datum(&dir, &args, Some(&cache));
    // Grown to 30 mm (x 1..31 mm): it collides with the block. main.stp is unchanged.
    write_part(&dir, 30);
    let fresh_collides = datum(&dir, &args, None);
    let after = datum(&dir, &args, Some(&cache));

    assert!(
        fresh_collides.stdout.contains("parts collide")
            && !fresh_clear.stdout.contains("parts collide"),
        "{form}: OCCT follows the reference (the grown part collides)\nclear: {}\ngrown: {}",
        fresh_clear.stdout,
        fresh_collides.stdout
    );
    assert_eq!(
        (&after.code, &after.stdout, &after.stderr),
        (
            &fresh_collides.code,
            &fresh_collides.stdout,
            &fresh_collides.stderr
        ),
        "{form}: the cached run after the referenced file changed reports what a fresh run \
         reports\nprofile: {}",
        after.profile
    );
    assert_eq!(
        (&warm_cache.code, &warm_cache.stdout, &warm_cache.stderr),
        (&fresh_clear.code, &fresh_clear.stdout, &fresh_clear.stderr),
        "{form}: the first cached run reports what a fresh run reports"
    );
    for run in [&warm_cache, &after] {
        assert!(
            run.cache_lines("off for this run") >= 1
                && run.profile.contains("references other files"),
            "{form}: the cache stands down for the run\n{}",
            run.profile
        );
        assert_eq!(
            (
                run.cache_lines(" stored ("),
                run.cache_lines(" reused (key ")
            ),
            (0, 0),
            "{form}: nothing stored or reused\n{}",
            run.profile
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a cached assembly on a STEP file referencing another through a
// DOCUMENT_FILE (what OpenCASCADE writes) reports the referenced file's change; fails_when=the
// asset key holds only the assembly file's bytes and the cache does not stand down (the warm
// run replays the stale PASS over a collision); why_new=the scan's keyword set grew;
// seam=none; no_claim=references inside the referenced file (never read unless the main file
// names one).
#[test]
fn a_document_file_reference_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("document_file");
}

// Value: protects=the reviewer's end-to-end case: the file OpenCASCADE writes, its
// DOCUMENT_FILE keyword spelled with the AP214 short name DCMFL; fails_when=only
// DOCUMENT_FILE is scanned (the warm run reused `assembly `u`` and printed PASS where a fresh
// run reports 125 mm³ of collision); why_new=review finding p1/outside-voice#3; seam=none;
// no_claim=references inside the referenced file.
#[test]
fn the_reviewers_dcmfl_reference_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("occt_dcmfl");
}

// Value: protects=a document reference straight to a DCMFL file, no product definition with
// associated documents anywhere, stands the cache down; fails_when=DCMFL is not scanned (no
// other keyword is in this file, unlike the OCCT-written one); why_new=review finding
// p1/outside-voice#3; seam=none; no_claim=references inside the referenced file.
#[test]
fn a_dcmfl_reference_alone_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("dcmfl");
}

// Value: protects=an AP203 reference — the component's product definition WITH ASSOCIATED
// DOCUMENTS naming a plain DOCUMENT, no document file anywhere — stands the cache down;
// fails_when=only document-file keywords are scanned; why_new=review finding
// p1/outside-voice#3; seam=none; no_claim=references inside the referenced file.
#[test]
fn a_product_definition_with_associated_documents_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("pdwad_long");
}

// Value: protects=the same reference through the short name PDWAD stands the cache down;
// fails_when=only the long keyword is scanned; why_new=review finding p1/outside-voice#3;
// seam=none; no_claim=references inside the referenced file.
#[test]
fn a_pdwad_reference_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("pdwad_short");
}
