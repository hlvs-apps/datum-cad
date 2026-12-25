//! STEP files of bodies that are triangles only, as other programs write them.

use std::fmt::Write;

use datum_core::geom::{GeometryBackend, Handle};
use datum_occt::OcctBackend;

/// Triangles by their corners.
#[derive(Clone, Debug, Default)]
pub struct Triangles {
    pub corners: Vec<[f64; 3]>,
    /// The faces, each a group of triangles, counterclockwise seen from outside.
    pub faces: Vec<Vec<[u32; 3]>>,
}

impl Triangles {
    /// The box from `lo` to `hi`, a face for each side.
    pub fn cuboid(lo: [f64; 3], hi: [f64; 3]) -> Triangles {
        let corner = |k: usize| [0, 1, 2].map(|axis| [lo, hi][k >> axis & 1][axis]);
        let sides = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        Triangles {
            corners: (0..8).map(corner).collect(),
            faces: sides
                .map(|[a, b, c, d]| vec![[a, b, c], [a, c, d]])
                .to_vec(),
        }
    }

    /// Both together, `other` after this.
    pub fn and(mut self, other: &Triangles) -> Triangles {
        let first = self.corners.len() as u32;
        self.corners.extend(&other.corners);
        let moved = |f: &Vec<[u32; 3]>| f.iter().map(|t| t.map(|i| i + first)).collect();
        self.faces.extend(other.faces.iter().map(moved));
        self
    }

    /// The same with the front at the back.
    pub fn turned(mut self) -> Triangles {
        self.faces.iter_mut().flatten().for_each(|t| t.swap(1, 2));
        self
    }

    /// The volume in the closed surface.
    pub fn volume(&self) -> f64 {
        let of = |t: &[u32; 3]| {
            let [a, b, c] = t.map(|i| self.corners[i as usize]);
            a[0] * (b[1] * c[2] - b[2] * c[1])
                + a[1] * (b[2] * c[0] - b[0] * c[2])
                + a[2] * (b[0] * c[1] - b[1] * c[0])
        };
        self.faces.iter().flatten().map(of).sum::<f64>() / 6.0
    }
}

/// An STL file of `body`.
pub fn stl(body: &Triangles) -> String {
    let mut out = String::from("solid body\n");
    for t in body.faces.iter().flatten() {
        out += "facet normal 0 0 0\nouter loop\n";
        for i in t {
            let [x, y, z] = body.corners[*i as usize].map(real);
            writeln!(out, "vertex {x} {y} {z}").expect("write");
        }
        out += "endloop\nendfacet\n";
    }
    out + "endsolid body\n"
}

/// A STEP file of `bodies`: the name of the product, what the file calls the body
/// (`TESSELLATED_SOLID`, `TESSELLATED_SHELL`), and its triangles. Those of one name that follow one
/// another are one product.
pub fn step(bodies: &[(&str, &str, &Triangles)]) -> String {
    let mut out = String::from(STEP_HEAD);
    let mut id = 100;
    for product in bodies.chunk_by(|a, b| a.0 == b.0) {
        let (p, name) = (id, product[0].0);
        id += 10;
        let mut items = Vec::new();
        for (_, kind, body) in product {
            let (item, first) = (id, id + 1);
            items.push(format!("#{item}"));
            id = first + 2 * body.faces.len();
            let faces: Vec<String> = (0..body.faces.len())
                .map(|k| format!("#{}", first + 2 * k))
                .collect();
            writeln!(out, "#{item} = {kind}('',({}),$);", faces.join(",")).expect("write");
            for (k, face) in body.faces.iter().enumerate() {
                write_face(&mut out, first + 2 * k, &body.corners, face);
            }
        }
        out += &step_product(p, name, &items);
    }
    out + STEP_END
}

/// What a STEP file with bodies in mm begins with, up to #14, and how it ends.
pub const STEP_HEAD: &str = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('bodies'),'2;1');
FILE_NAME('bodies','2026-12-24T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('automotive design');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#3 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#4 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#8))
  GLOBAL_UNIT_ASSIGNED_CONTEXT((#5,#6,#7)) REPRESENTATION_CONTEXT('','') );
#5 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#6 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#7 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );
#8 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#5,'','');
#11 = AXIS2_PLACEMENT_3D('',#12,#13,#14);
#12 = CARTESIAN_POINT('',(0.,0.,0.));
#13 = DIRECTION('',(0.,0.,1.));
#14 = DIRECTION('',(1.,0.,0.));
";
pub const STEP_END: &str = "ENDSEC;\nEND-ISO-10303-21;\n";

/// The product `name` with the bodies `items` (`#N`), as the entities from `#p` to `#p + 5`.
pub fn step_product(p: usize, name: &str, items: &[String]) -> String {
    let [formation, definition, shape, holds, items_of] = [1, 2, 3, 4, 5].map(|k| p + k);
    format!(
        "#{p} = PRODUCT('{name}','{name}','',(#2));
#{formation} = PRODUCT_DEFINITION_FORMATION('','',#{p});
#{definition} = PRODUCT_DEFINITION('design','',#{formation},#3);
#{shape} = PRODUCT_DEFINITION_SHAPE('','',#{definition});
#{holds} = SHAPE_DEFINITION_REPRESENTATION(#{shape},#{items_of});
#{items_of} = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#11,{}),#4);
",
        items.join(","),
    )
}

fn write_face(out: &mut String, id: usize, corners: &[[f64; 3]], face: &[[u32; 3]]) {
    let mut used: Vec<u32> = face.iter().flatten().copied().collect();
    used.sort_unstable();
    used.dedup();
    let number = |i: u32| used.binary_search(&i).expect("a corner of it") + 1;
    let points: Vec<String> = (used.iter())
        .map(|&i| corners[i as usize].map(real).join(","))
        .collect();
    let turns: Vec<String> = (face.iter())
        .map(|t| t.map(|i| number(i).to_string()).join(","))
        .collect();
    let all: Vec<String> = (1..=used.len()).map(|n| n.to_string()).collect();
    let n = used.len();
    writeln!(
        out,
        "#{id} = TRIANGULATED_FACE('',#{},{n},((0.,0.,1.)),$,({}),(({})));\n\
         #{} = COORDINATES_LIST('',{n},(({})));",
        id + 1,
        all.join(","),
        turns.join("),("),
        id + 1,
        points.join("),("),
    )
    .expect("write");
}

/// To seven places, as other programs write a coordinate.
fn real(x: f64) -> String {
    if x.abs() < 1e9 {
        format!("{x:.7}")
    } else {
        format!("{x:E}").replacen('E', ".E", usize::from(!format!("{x:E}").contains('.')))
    }
}

/// The body of the STEP or STL file `text`.
pub fn read(b: &mut OcctBackend, text: &str) -> Handle {
    let dir = tempfile::tempdir().expect("a directory");
    let step = text.starts_with("ISO");
    let file = dir.path().join(if step { "body.step" } else { "body.stl" });
    std::fs::write(&file, text).expect("write");
    let read = match step {
        true => b.import_step(&file),
        false => b.import_stl(&file),
    };
    read.expect("import").0
}
