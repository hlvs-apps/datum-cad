//! Assemblies whose parts are in files of their own. The assembly is one that OCCT 7.9 wrote, with a part at x = 1; the part is
//! a box, so everything about the result is known.

use std::collections::BTreeMap;
use std::io;
use std::rc::Rc;

use occt_step::for_datum::{import_step, write_step, StepTree};
use occt_step::step_caf_control::{path_beside, Files};
use occt_step::Result;
use occt_topo::Shape;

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

const REFERENCE: &str = "#44 = DOCUMENT_PRODUCT_EQUIVALENCE('equivalence',$,#45,#47);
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

/// An assembly `asm` with one component `part`, which is in the file `file`.
fn assembly(file: &str) -> Vec<u8> {
    let reference = REFERENCE.replace("KEYWORD", "DOCUMENT_FILE").replace("extpart.stp", file);
    format!("{ASSEMBLY}{reference}ENDSEC;\nEND-ISO-10303-21;\n").into_bytes()
}

fn part(length: f64) -> Vec<u8> {
    let shape = occt_prim::api::MakeBox::new(length, 10., 10.).solid().unwrap().into_shape();
    write_step(&shape, "part.stp").unwrap()
}

struct Folder(BTreeMap<String, Vec<u8>>);

impl Files for Folder {
    fn exists(&self, path: &str) -> bool {
        self.0.contains_key(path)
    }
    fn read(&self, path: &str) -> io::Result<Vec<u8>> {
        self.0.get(path).cloned().ok_or_else(|| io::ErrorKind::NotFound.into())
    }
}

fn as_it_is(s: &Shape, _: &occt_step::step_control::WorkSession) -> Result<Shape> {
    Ok(s.clone())
}

/// The bodies of `/a/b/main.stp` in a folder with these files: name, volume, ten times where the centre is in x. (The
/// component has no name, only the number 1.)
fn bodies(files: &[(&str, Vec<u8>)]) -> Result<Vec<(String, i64, i64)>> {
    let folder = Folder(files.iter().map(|(n, b)| (n.to_string(), b.clone())).collect());
    let main = folder.0["/a/b/main.stp"].clone();
    let tree = StepTree::new("/a/b/main.stp", main, Some(Rc::new(folder)))?;
    let bodies = tree.bodies(&mut as_it_is)?;
    let measured = bodies.into_iter().map(|(s, name)| {
        let props = occt_gprop::volume_properties(&s, false, false).unwrap();
        (name, props.mass().round() as i64, (10. * props.centre_of_mass().x()).round() as i64)
    });
    Ok(measured.collect())
}

#[test]
fn a_part_is_read_out_of_its_own_file() {
    let main = |file: &str| ("/a/b/main.stp", assembly(file));
    let one = vec![("asm/1".to_string(), 1000, 60)];
    for (written, path) in [
        ("extpart.stp", "/a/b/extpart.stp"),
        // The ways to write a letter that is not in ASCII, and an apostrophe.
        ("./teile/Geh\\X2\\00E4\\X0\\use.stp", "/a/b/./teile/Geh\u{e4}use.stp"),
        ("teile\\Geh\\X\\E4use.stp", "/a/b/teile/Geh\u{e4}use.stp"),
        ("teile\\\\Geh\\X4\\000000E4\\X0\\use.stp", "/a/b/teile/Geh\u{e4}use.stp"),
        ("teile//Geh\\S\\duse.stp", "/a/b/teile/Geh\u{e4}use.stp"),
        ("teile/Geh\u{e4}use.stp", "/a/b/teile/Geh\u{e4}use.stp"),
        ("\\PB\\\\S\\c.stp", "/a/b/\u{103}.stp"),
        ("it''s.stp", "/a/b/it's.stp"),
        ("../../pa\nrt", "/part"),
        ("../../part", "/part"),
        ("/else/where.stp", "/else/where.stp"),
    ] {
        assert_eq!(bodies(&[main(written), (path, part(10.))]).unwrap(), one, "{written}");
    }
    // A file in a file: each places what it holds 1 mm further.
    let nested = bodies(&[main("sub/two.stp"), ("/a/b/sub/two.stp", assembly("p.stp")), ("/a/b/sub/p.stp", part(20.))]);
    assert_eq!(nested.unwrap(), [("asm/1/1".to_string(), 2000, 120)]);
}

#[test]
fn a_part_that_cannot_be_read_is_an_error_with_its_name() {
    let main = || ("/a/b/main.stp", assembly("p.stp"));
    let said = |files: &[(&str, Vec<u8>)]| bodies(files).unwrap_err().to_string();
    for (files, why) in [
        (vec![main()], "entity not found"),
        (vec![main(), ("/a/b/p.stp", b"no STEP file".to_vec())], "not a STEP file"),
        (vec![main(), ("/a/b/p.stp", assembly("p.stp"))], "the file itself"),
        (vec![main(), ("/a/b/p.stp", assembly("main.stp"))], "component of itself"),
    ] {
        let said = said(&files);
        assert!(said.contains("`part`") && said.contains(".stp`") && said.contains(why), "{said}");
    }
    // The reader of a whole file follows no name.
    let whole = import_step("/a/b/main.stp", assembly("p.stp"), &mut as_it_is).unwrap_err().to_string();
    assert!(whole.contains("`part` is in another file, `p.stp`"), "{whole}");
}

/// A drawing is a document of a product, and says nothing about its shape.
#[test]
fn other_documents_are_no_shapes() {
    let text = String::from_utf8(assembly("drawing.pdf")).unwrap();
    let text = text.replace("'STEP AP214'", "'PDF'").into_bytes();
    let tree = StepTree::new("/main.stp", text.clone(), None).unwrap();
    assert!(tree.reader.files.values().all(|f| f.is_document));
    assert_eq!(tree.bodies(&mut as_it_is).unwrap_err().to_string(), "the STEP file holds no solid and no face");
    assert_eq!(import_step("/main.stp", text, &mut as_it_is).unwrap_err().to_string(), "the STEP file holds no solid and no face");
}

#[test]
fn paths_beside_a_file() {
    assert_eq!(path_beside("/a/b/m.stp", "../c\\\\d//e.stp"), "/a/c/d/e.stp");
    assert_eq!(path_beside("/m.stp", "e.stp"), "/e.stp");
    assert_eq!(path_beside("m.stp", "e.stp"), "e.stp");
    assert_eq!(path_beside("/m.stp", "C:\\e.stp"), "C:\\e.stp");
}
