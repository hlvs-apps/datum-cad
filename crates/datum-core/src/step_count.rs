//! What a STEP file holds, counted in the file itself.
//!
//! The kernel's writer leaves out a face, an outline or a whole solid it cannot write, with a
//! warning in a list of its own, and calls the file written. So every STEP datum writes is read
//! again as text and compared with the shape ([`Contents`]) before it gets its name: the product
//! tree is followed from its roots to the bodies, every placed copy counted, without a kernel that
//! could make the same mistake twice.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

/// How much there is of a shape, or in a file. Copies count one by one, and what is shared counts
/// wherever it is used.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Contents {
    /// Solids.
    pub solids: u64,
    /// The shells of solids that have surfaces: the outside, and one for every hollow. (A solid of
    /// triangles only is written without its shells.)
    pub shells: u64,
    /// Faces, of solids and of open sheets.
    pub faces: u64,
    /// The outlines of faces that have a surface: the outer one, and one for every hole.
    pub outlines: u64,
}

impl Contents {
    /// Counts `other` as well.
    pub fn add(&mut self, other: Contents) {
        self.solids = self.solids.saturating_add(other.solids);
        self.shells = self.shells.saturating_add(other.shells);
        self.faces = self.faces.saturating_add(other.faces);
        self.outlines = self.outlines.saturating_add(other.outlines);
    }

    fn each(&self) -> [(&'static str, u64); 4] {
        [
            ("solids", self.solids),
            ("shells", self.shells),
            ("faces", self.faces),
            ("outlines of faces", self.outlines),
        ]
    }

    /// `Err` for a shape without a face: there is nothing to write.
    pub fn not_empty(&self) -> Result<(), String> {
        if self.faces == 0 {
            return Err("the shape has no face, so there is nothing to write".into());
        }
        Ok(())
    }

    /// `Err` (what is missing) unless `written`, counted in a file, is what this shape has.
    pub fn all_in(&self, written: Contents) -> Result<(), String> {
        self.not_empty()?;
        if *self == written {
            return Ok(());
        }
        let wrong: Vec<String> = (self.each().into_iter().zip(written.each()))
            .filter(|((_, has), (_, holds))| has != holds)
            .map(|((what, has), (_, holds))| format!("{holds} of {has} {what}"))
            .collect();
        Err(format!(
            "the kernel left something out: the file would hold {}",
            wrong.join(", ")
        ))
    }
}

/// Why a text is no whole STEP file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Broken(&'static str);

impl fmt::Display for Broken {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "the written file is no whole STEP file: {}", self.0)
    }
}

/// What an entity adds to the count.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Solid,
    Shell,
    Face,
    Outline,
    /// Sheets, whose shells are no solid's.
    Sheets,
    /// Only leads to others: a representation, a shell turned inside out.
    Way,
}

impl Kind {
    fn of(keyword: &[u8]) -> Option<Kind> {
        Some(match keyword {
            b"MANIFOLD_SOLID_BREP"
            | b"BREP_WITH_VOIDS"
            | b"FACETED_BREP"
            | b"TESSELLATED_SOLID" => Kind::Solid,
            b"CLOSED_SHELL" | b"OPEN_SHELL" => Kind::Shell,
            b"ADVANCED_FACE"
            | b"FACE_SURFACE"
            | b"TRIANGULATED_FACE"
            | b"COMPLEX_TRIANGULATED_FACE"
            | b"TRIANGULATED_SURFACE_SET"
            | b"COMPLEX_TRIANGULATED_SURFACE_SET" => Kind::Face,
            b"FACE_BOUND" | b"FACE_OUTER_BOUND" => Kind::Outline,
            b"SHELL_BASED_SURFACE_MODEL" => Kind::Sheets,
            b"ORIENTED_CLOSED_SHELL" | b"TESSELLATED_SHELL" => Kind::Way,
            _ if keyword.ends_with(b"SHAPE_REPRESENTATION") => Kind::Way,
            _ => return None,
        })
    }
}

/// One `#id = KEYWORD(inside);` of the data section.
struct Record<'a> {
    id: u64,
    /// Empty for an entity of several types, `( A(…) B(…) )`.
    keyword: &'a [u8],
    inside: &'a [u8],
}

/// The records of the data section, one after the other.
struct Records<'a> {
    rest: &'a [u8],
}

/// Where the first `;` of `text` stands that is not in quotes.
fn end_of_record(text: &[u8]) -> Option<usize> {
    let mut quoted = false;
    text.iter().position(|&b| {
        quoted ^= b == b'\'';
        b == b';' && !quoted
    })
}

fn trimmed(text: &[u8]) -> &[u8] {
    text.trim_ascii_start()
}

fn number(text: &[u8]) -> Option<(u64, &[u8])> {
    let digits = text.iter().take_while(|b| b.is_ascii_digit()).count();
    let value = text[..digits].iter().try_fold(0u64, |n, d| {
        n.checked_mul(10)?.checked_add(u64::from(d - b'0'))
    })?;
    (digits > 0).then(|| (value, &text[digits..]))
}

impl<'a> Records<'a> {
    fn of(text: &'a [u8]) -> Result<Self, Broken> {
        // Record by record: a name in the header may hold `DATA;`, also at the start of a line.
        let mut rest = text;
        loop {
            let end = end_of_record(rest).ok_or(Broken("it has no data section"))?;
            let record = rest[..end].trim_ascii();
            rest = &rest[end + 1..];
            if record == b"DATA" {
                return Ok(Records { rest });
            }
        }
    }

    /// `None` at the end of the section, which has to be the end of the file.
    fn next(&mut self) -> Result<Option<Record<'a>>, Broken> {
        const ODD: Broken = Broken("a record of it cannot be read");
        let text = trimmed(self.rest);
        if let Some(rest) = text.strip_prefix(b"ENDSEC;") {
            let whole = trimmed(rest).starts_with(b"END-ISO-10303-21;");
            return if whole {
                Ok(None)
            } else {
                Err(Broken("its end is missing"))
            };
        }
        let text = text.strip_prefix(b"#").ok_or(Broken("it breaks off"))?;
        let (id, text) = number(text).ok_or(ODD)?;
        let text = trimmed(trimmed(text).strip_prefix(b"=").ok_or(ODD)?);
        let end = end_of_record(text).ok_or(Broken("it breaks off"))?;
        self.rest = &text[end + 1..];
        let word = text
            .iter()
            .take_while(|&&b| b.is_ascii_alphanumeric() || b == b'_');
        let (keyword, inside) = text[..end].split_at(word.count());
        Ok(Some(Record {
            id,
            keyword,
            inside,
        }))
    }
}

/// The `#n` a piece of STEP text refers to, in order, but not what stands in quotes.
pub fn references(text: &[u8]) -> Vec<u64> {
    let mut found = Vec::new();
    let mut quoted = false;
    let mut rest = text;
    while let [first, after @ ..] = rest {
        rest = after;
        quoted ^= *first == b'\'';
        if *first == b'#' && !quoted {
            if let Some((id, after)) = number(after) {
                found.push(id);
                rest = after;
            }
        }
    }
    found
}

/// What the file has that leads from a product to its bodies.
#[derive(Default)]
struct File {
    entities: BTreeMap<u64, (Kind, Vec<u64>)>,
    /// The products (their definitions), in the order of the file.
    products: Vec<u64>,
    /// The definition of each product shape.
    shapes: BTreeMap<u64, u64>,
    /// Product shape and representation.
    represented: Vec<(u64, u64)>,
    /// Product and the product placed in it, once for every place.
    placed: Vec<(u64, u64)>,
}

/// How deep a file is followed. Those the kernel writes are about ten deep below a product, and it
/// reads no product tree of over 64 levels.
const DEEPEST: usize = 80;

impl File {
    fn read(text: &[u8]) -> Result<File, Broken> {
        let mut file = File::default();
        let mut records = Records::of(text)?;
        while let Some(record) = records.next()? {
            if let Some(kind) = Kind::of(record.keyword) {
                let to = match kind {
                    Kind::Outline => Vec::new(),
                    _ => references(record.inside),
                };
                file.entities.insert(record.id, (kind, to));
                continue;
            }
            let known: &[&[u8]] = &[
                b"PRODUCT_DEFINITION",
                b"PRODUCT_DEFINITION_SHAPE",
                b"SHAPE_DEFINITION_REPRESENTATION",
                b"NEXT_ASSEMBLY_USAGE_OCCURRENCE",
            ];
            if !known.contains(&record.keyword) {
                continue;
            }
            match (record.keyword, references(record.inside).as_slice()) {
                (b"PRODUCT_DEFINITION", _) => file.products.push(record.id),
                (b"PRODUCT_DEFINITION_SHAPE", [definition]) => {
                    file.shapes.insert(record.id, *definition);
                }
                (b"SHAPE_DEFINITION_REPRESENTATION", [shape, representation]) => {
                    file.represented.push((*shape, *representation));
                }
                (b"NEXT_ASSEMBLY_USAGE_OCCURRENCE", [parent, child, ..]) => {
                    file.placed.push((*parent, *child));
                }
                _ => {}
            }
        }
        Ok(file)
    }

    /// What `id` and everything it leads to add.
    fn below(
        &self,
        id: u64,
        known: &mut BTreeMap<u64, Contents>,
        depth: usize,
    ) -> Result<Contents, Broken> {
        if let Some(contents) = known.get(&id) {
            return Ok(*contents);
        }
        let Some((kind, to)) = self.entities.get(&id) else {
            return Ok(Contents::default());
        };
        if depth > DEEPEST {
            return Err(Broken("it is nested too deep"));
        }
        let mut sum = Contents::default();
        for &next in to {
            sum.add(self.below(next, known, depth + 1)?);
        }
        match kind {
            Kind::Solid => sum.solids += 1,
            Kind::Shell => sum.shells += 1,
            Kind::Face => sum.faces += 1,
            Kind::Outline => sum.outlines += 1,
            Kind::Sheets => sum.shells = 0,
            Kind::Way => {}
        }
        known.insert(id, sum);
        Ok(sum)
    }

    /// One `product` with everything that is placed in it.
    fn product(
        &self,
        product: u64,
        own: &BTreeMap<u64, Contents>,
        children: &BTreeMap<u64, Vec<u64>>,
        known: &mut BTreeMap<u64, Contents>,
        depth: usize,
    ) -> Result<Contents, Broken> {
        if let Some(contents) = known.get(&product) {
            return Ok(*contents);
        }
        if depth > DEEPEST {
            return Err(Broken("its products are nested too deep"));
        }
        let mut sum = own.get(&product).copied().unwrap_or_default();
        for &child in children.get(&product).into_iter().flatten() {
            sum.add(self.product(child, own, children, known, depth + 1)?);
        }
        known.insert(product, sum);
        Ok(sum)
    }
}

/// What the STEP file `text` holds, over its whole product tree. `Err` when it is no whole file.
pub fn contents(text: &[u8]) -> Result<Contents, Broken> {
    let file = File::read(text)?;
    let mut known = BTreeMap::new();
    let mut own: BTreeMap<u64, Contents> = BTreeMap::new();
    for (shape, representation) in &file.represented {
        if let Some(product) = file.shapes.get(shape) {
            let held = file.below(*representation, &mut known, 0)?;
            own.entry(*product).or_default().add(held);
        }
    }
    let mut children: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut inner = BTreeSet::new();
    for (parent, child) in &file.placed {
        children.entry(*parent).or_default().push(*child);
        inner.insert(*child);
    }
    let mut known = BTreeMap::new();
    let mut sum = Contents::default();
    for &product in file.products.iter().filter(|p| !inner.contains(p)) {
        sum.add(file.product(product, &own, &children, &mut known, 0)?);
    }
    Ok(sum)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn file(records: &str) -> String {
        format!(
            "ISO-10303-21;\nHEADER;\nFILE_NAME('a;\''DATA;\nDATA; b;','it''s');\nENDSEC;\nDATA;\n{records}ENDSEC;\nEND-ISO-10303-21;\n"
        )
    }

    fn held(records: &str) -> Contents {
        contents(file(records).as_bytes()).expect("a whole file")
    }

    /// One product `#1` that is represented by `#10`.
    const PART: &str = "#1 = PRODUCT_DEFINITION('design','',#90,#91);\n\
        #2 = PRODUCT_DEFINITION_SHAPE('','',#1);\n\
        #3 = SHAPE_DEFINITION_REPRESENTATION(#2,#10);\n";
    /// A solid of two faces, one of them with a hole, over several lines like the kernel writes it.
    const SOLID: &str = "#10 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#92,#11),#93);\n\
        #11 = MANIFOLD_SOLID_BREP('one; #99',#12);\n#12 = CLOSED_SHELL('',(#13,\n    #14));\n\
        #13 = ADVANCED_FACE('',(#15,\n#16),#94,.T.);\n#14 = ADVANCED_FACE('',(#17),#94,.F.);\n\
        #15 = FACE_BOUND('',#95,.T.);\n#16 = FACE_BOUND('',#96,.T.);\n#17 = FACE_BOUND('',#97,.T.);\n";

    // Value: protects=a copy counts wherever it is placed, and only what the products lead to counts; fails_when=an instance is counted once, or a face no product has is counted; why_new=the kernel leaves things out of a file without an error; seam=none; no_claim=where a copy stands.
    #[test]
    fn every_placed_copy_counts() {
        let one = Contents {
            solids: 1,
            shells: 1,
            faces: 2,
            outlines: 3,
        };
        assert_eq!(held(&format!("{PART}{SOLID}")), one);
        assert_eq!(
            held(&format!(
                "{PART}{SOLID}#80 = ADVANCED_FACE('',(#15),#94,.T.);\n"
            )),
            one
        );
        // The part twice in a group, and the group three times in the machine.
        let machine = "#60 = PRODUCT_DEFINITION('design','',#90,#91);\n\
            #61 = PRODUCT_DEFINITION('design','',#90,#91);\n\
            #62 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','a','',#60,#1,$);\n\
            #63 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','b','',#60,#1,$);\n\
            #64 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('3','a','',#61,#60,$);\n\
            #65 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('4','b','',#61,#60,$);\n\
            #66 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('5','c','',#61,#60,$);\n";
        let six = Contents {
            solids: 6,
            shells: 6,
            faces: 12,
            outlines: 18,
        };
        assert_eq!(held(&format!("{PART}{SOLID}{machine}")), six);
    }

    // Value: protects=hollows, sheets and bodies of triangles count as what they are; fails_when=the shell of a hollow is missed, a sheet passes for a solid, or triangles are not counted; why_new=the kernel writes each in its own way; seam=none; no_claim=entities the kernel's writer does not use.
    #[test]
    fn hollows_sheets_and_triangles_are_told_apart() {
        let hollow = "#10 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#11),#93);\n\
            #11 = BREP_WITH_VOIDS('',#12,(#13));\n#12 = CLOSED_SHELL('',(#15));\n\
            #13 = ORIENTED_CLOSED_SHELL('',*,#14,.F.);\n#14 = CLOSED_SHELL('',(#15,#15));\n\
            #15 = ADVANCED_FACE('',(#16),#94,.T.);\n#16 = FACE_OUTER_BOUND('',#95,.T.);\n";
        let two = Contents {
            solids: 1,
            shells: 2,
            faces: 3,
            outlines: 3,
        };
        assert_eq!(held(&format!("{PART}{hollow}")), two);
        let sheet = "#10 = MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#11),#93);\n\
            #11 = SHELL_BASED_SURFACE_MODEL('',(#12));\n#12 = OPEN_SHELL('',(#15));\n\
            #15 = ADVANCED_FACE('',(#16),#94,.T.);\n#16 = FACE_BOUND('',#95,.T.);\n";
        let faces = Contents {
            faces: 1,
            outlines: 1,
            ..Contents::default()
        };
        assert_eq!(held(&format!("{PART}{sheet}")), faces);
        let triangles = "#10 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#11),#93);\n\
            #11 = TESSELLATED_SOLID('',(#12,#13),$);\n#12 = TRIANGULATED_FACE('',#94,4,$);\n\
            #13 = TRIANGULATED_FACE('',#94,4,$);\n";
        let two = Contents {
            solids: 1,
            faces: 2,
            ..Contents::default()
        };
        assert_eq!(held(&format!("{PART}{triangles}")), two);
        assert_eq!(held(PART), Contents::default());
    }

    // Value: protects=a file that breaks off, or a product inside itself, is an error; fails_when=half a file passes or the count never ends; why_new=a full disk cuts a file short; seam=none; no_claim=whether each record is right.
    #[test]
    fn half_a_file_is_none() {
        let whole = file(&format!("{PART}{SOLID}"));
        let data = whole.find("\nDATA;").expect("the data section");
        let end = whole.trim_end().len();
        assert!(contents(whole.as_bytes()).is_ok());
        for cut in (0..end).filter(|&cut| cut < data || cut % 7 == 0 || cut + 20 > end) {
            assert!(contents(&whole.as_bytes()[..cut]).is_err(), "cut at {cut}");
        }
        let ring = "#1 = PRODUCT_DEFINITION('design','',#90,#91);\n\
            #2 = PRODUCT_DEFINITION('design','',#90,#91);\n\
            #3 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#1,#2,$);\n\
            #4 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','','',#2,#2,$);\n";
        assert!(contents(file(ring).as_bytes()).is_err());
    }

    // Value: protects=whatever is missing is named, and nothing at all is an error; fails_when=a file with fewer faces, or an empty shape, passes; why_new=a file without a solid was reported OK; seam=none; no_claim=the wording.
    #[test]
    fn what_is_missing_is_said() {
        let shape = Contents {
            solids: 1,
            shells: 1,
            faces: 4,
            outlines: 6,
        };
        assert_eq!(shape.all_in(shape), Ok(()));
        let one = Contents {
            faces: 1,
            outlines: 2,
            ..shape
        };
        let missing = shape.all_in(one).expect_err("three faces are missing");
        assert!(
            missing.contains("1 of 4 faces, 2 of 6 outlines"),
            "{missing}"
        );
        assert!(!missing.contains("solids"), "{missing}");
        assert!(shape.all_in(Contents::default()).is_err());
        assert!(Contents::default().all_in(Contents::default()).is_err());
    }
}
