//! A STEP assembly whose component is in a file of its own, `extpart.stp`, in every form in which
//! OpenCASCADE 7.9 follows such a reference.

use std::path::Path;
use std::process::Command;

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
pub fn assembly_step(form: &str) -> String {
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
/// `datum build`, moved into place in one rename (whoever watches it sees a replaced file).
pub fn write_part(dir: &Path, length_mm: u32) {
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
    let built = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &source, "-o", &out])
        .env("DATUM_GEOM_CACHE", "off")
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    assert!(built.status.success(), "build the part: {built:?}");
    std::fs::rename(&step, dir.join("extpart.stp")).expect("replace the part");
}
