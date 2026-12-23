//! What a STEP file calls the files of its components, as OpenCASCADE 7.9 takes it in
//! (`StepFile/step.lex`, `STEPConstruct_ExternRefs::FileName`).
//!
//! ```text
//!  APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT('name', …) ─┬─► EXTERNAL_SOURCE(IDENTIFIER('name'))
//!                                                         └─► DOCUMENT_FILE('name', 'name', …)
//!  PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS(…, (·)) ────► any DOCUMENT('…', 'name', …)
//! ```
//!
//! The kernel tries the names of one reference after another until a file is there, and leaves some
//! references out. Here all of them count: a name too many is a file watched for nothing, but a
//! lost one is a proof about a part that has changed since. So whatever is not written the way
//! exporters write it makes the whole answer [unsure](References::unsure).

use std::collections::{BTreeMap, BTreeSet};
use std::io::{self, BufRead};

/// No name and no entity that names a file is longer, in bytes or in tokens.
const LONGEST: usize = 1 << 16;

#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct References {
    pub names: BTreeSet<String>,
    /// What the file does that these may not be all of them, as the rest of a sentence about it.
    pub unsure: Option<String>,
}

impl References {
    pub fn read(file: impl BufRead) -> io::Result<Self> {
        let mut tokens = Tokens {
            file,
            again: None,
            broken_off: false,
        };
        let mut records = Records::default();
        let mut record = Vec::new();
        while let Some(token) = tokens.next()? {
            match token {
                Lexeme::Mark(b';') => {
                    records.add(&record);
                    record.clear();
                }
                // `END-ISO-10303-21;`: the kernel skips what comes after it.
                Lexeme::Word(Word::End) if record.is_empty() => break,
                token if record.len() < 3 || is_of_interest(&record) && record.len() <= LONGEST => {
                    record.push(token);
                }
                Lexeme::Word(word) if word.refers() => records.unusual(),
                _ => {}
            }
        }
        if tokens.broken_off || !record.is_empty() {
            records.unsure("breaks off".to_string());
        }
        Ok(records.references())
    }
}

/// What the scan looks for among the entities, by their long and their short names in AP214.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Word {
    DocumentFile,
    Document,
    WithDocuments,
    Identified,
    Source,
    End,
    Other,
}

impl Word {
    /// The kernel knows them in capitals only. A reader that takes others too loads what this finds.
    fn of(written: &[u8]) -> Self {
        match written.to_ascii_uppercase().as_slice() {
            b"DOCUMENT_FILE" | b"DCMFL" => Word::DocumentFile,
            b"DOCUMENT" | b"DCMNT" | b"DIGITAL_DOCUMENT" => Word::Document,
            b"PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS" | b"PDWAD" => Word::WithDocuments,
            b"APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT" | b"AEIA" => Word::Identified,
            b"EXTERNAL_SOURCE" | b"EXTSRC" => Word::Source,
            b"END" => Word::End,
            _ => Word::Other,
        }
    }

    /// Whether it leads to the name of a file by itself. A document does only when it is referred
    /// to.
    fn refers(self) -> bool {
        !matches!(self, Word::Document | Word::End | Word::Other)
    }
}

/// The bytes between two apostrophes; `None`: more than [`LONGEST`].
type Text = Option<Vec<u8>>;

#[derive(Clone, Debug, PartialEq)]
enum Lexeme {
    /// `#12`; `None`: a number the kernel has no room for.
    Id(Option<i32>),
    Word(Word),
    Text(Text),
    Mark(u8),
}

struct Tokens<R> {
    file: R,
    /// Read already, and not part of the last token.
    again: Option<u8>,
    /// The file ended in the middle of a string or a comment.
    broken_off: bool,
}

impl<R: BufRead> Tokens<R> {
    fn byte(&mut self) -> io::Result<Option<u8>> {
        if let Some(byte) = self.again.take() {
            return Ok(Some(byte));
        }
        let byte = self.file.fill_buf()?.first().copied();
        self.file.consume(usize::from(byte.is_some()));
        Ok(byte)
    }

    fn next(&mut self) -> io::Result<Option<Lexeme>> {
        while let Some(byte) = self.byte()? {
            return Ok(Some(match byte {
                b' ' | b'\t' | b'\r' | b'\n' | 0 => continue,
                b'/' => {
                    self.again = self.byte()?;
                    if self.again != Some(b'*') {
                        return Ok(Some(Lexeme::Mark(byte)));
                    }
                    self.again = None;
                    self.comment()?;
                    continue;
                }
                b'\'' => match self.text()? {
                    Some(text) => Lexeme::Text(text),
                    None => return Ok(None),
                },
                b'#' => {
                    let digits = self.run(Vec::new(), |b| b.is_ascii_digit())?;
                    let digits = std::str::from_utf8(&digits).ok();
                    Lexeme::Id(digits.and_then(|d| d.parse().ok()))
                }
                b if is_word(b) => Lexeme::Word(Word::of(&self.run(vec![b], is_word)?)),
                mark => Lexeme::Mark(mark),
            }));
        }
        Ok(None)
    }

    fn run(&mut self, mut run: Vec<u8>, belongs: fn(u8) -> bool) -> io::Result<Vec<u8>> {
        loop {
            match self.byte()? {
                Some(byte) if belongs(byte) => {
                    if run.len() < LONGEST {
                        run.push(byte);
                    }
                }
                next => {
                    self.again = next;
                    return Ok(run);
                }
            }
        }
    }

    fn comment(&mut self) -> io::Result<()> {
        let mut before = 0;
        while let Some(byte) = self.byte()? {
            if (before, byte) == (b'*', b'/') {
                return Ok(());
            }
            before = byte;
        }
        self.broken_off = true;
        Ok(())
    }

    /// The rest of a string. It ends at the first apostrophe before a comma or a closing bracket,
    /// with nothing but blanks between them, so `'it's.stp'` is one too.
    fn text(&mut self) -> io::Result<Option<Text>> {
        let mut said = Vec::new();
        let mut length = 0;
        // Where it ends if nothing but blanks follows.
        let mut end = None;
        while let Some(byte) = self.byte()? {
            match (byte, end) {
                (b',' | b')', Some(end)) => {
                    said.truncate(end);
                    self.again = Some(byte);
                    return Ok(Some((end <= LONGEST).then_some(said)));
                }
                (b'\'', _) => end = Some(length),
                (b' ' | b'"' | b'\r' | b'\n', _) => {}
                _ => end = None,
            }
            length += 1;
            if said.len() < LONGEST {
                said.push(byte);
            }
        }
        self.broken_off = true;
        Ok(None)
    }
}

fn is_word(byte: u8) -> bool {
    byte.is_ascii_alphanumeric() || byte == b'_'
}

/// `#12 = DOCUMENT_FILE …`
fn is_of_interest(record: &[Lexeme]) -> bool {
    matches!(record, [Lexeme::Id(_), Lexeme::Mark(b'='), Lexeme::Word(word), ..]
        if word.refers() || *word == Word::Document)
}

/// The texts of the entities by their number. A number that is there twice has those of both.
type Texts = BTreeMap<i32, Vec<Text>>;

/// The entities that can lead to a name.
#[derive(Default)]
struct Records {
    /// What they are called when a product definition refers to them.
    documents: Texts,
    /// Of these also the id counts, and always.
    document_files: Texts,
    /// The documents of the product definitions.
    referred: Vec<i32>,
    identified: Vec<Identified>,
    sources: Texts,
    unsure: Option<String>,
}

/// It counts when one of the `items` is a document file.
struct Identified {
    names: Vec<Text>,
    source: Vec<i32>,
    items: Vec<i32>,
}

impl Records {
    fn unsure(&mut self, why: String) {
        self.unsure.get_or_insert(why);
    }

    fn unusual(&mut self) {
        self.unsure("names the files of its components in an unusual way".to_string());
    }

    /// The tokens up to a `;`.
    fn add(&mut self, record: &[Lexeme]) {
        let refers = |t: &Lexeme| matches!(t, Lexeme::Word(word) if word.refers());
        let added = match record {
            [Lexeme::Id(Some(id)), Lexeme::Mark(b'='), Lexeme::Word(word), inside @ ..]
                if is_of_interest(record) && !inside.iter().any(refers) =>
            {
                self.add_entity(*id, *word, inside)
            }
            _ => (!record.iter().any(refers)).then_some(()),
        };
        if added.is_none() || record.len() > LONGEST {
            self.unusual();
        }
    }

    fn add_entity(&mut self, id: i32, word: Word, inside: &[Lexeme]) -> Option<()> {
        let parameters = parameters(inside)?;
        let parameter = |i: usize| parameters.get(i).copied().unwrap_or_default();
        match word {
            Word::DocumentFile => {
                let of = self.document_files.entry(id).or_default();
                of.extend(texts(parameter(0)));
                of.extend(texts(parameter(1)));
                self.documents.entry(id).or_default();
            }
            Word::Document => {
                let of = self.documents.entry(id).or_default();
                of.extend(texts(parameter(1)));
            }
            Word::WithDocuments => self.referred.extend(ids(parameter(4))?),
            Word::Identified => self.identified.push(Identified {
                names: texts(parameter(0)),
                source: ids(parameter(2))?,
                items: ids(parameter(3))?,
            }),
            Word::Source => self.sources.entry(id).or_default().extend(texts(inside)),
            Word::End | Word::Other => {}
        }
        Some(())
    }

    fn references(mut self) -> References {
        let is_file = |id: &i32| self.document_files.contains_key(id);
        let of_files = |i: &&Identified| i.items.iter().any(is_file);
        let identified: Vec<&Identified> = self.identified.iter().filter(of_files).collect();
        let sources = identified.iter().flat_map(|i| &i.source);
        let referred = (self.referred.iter().map(|id| self.documents.get(id)))
            .chain(sources.map(|id| self.sources.get(id)));
        // One that is not among them is an entity of another kind.
        let referred: Option<Vec<&Vec<Text>>> = referred.collect();
        let lost = referred.is_none();
        let all: Vec<Text> = (self.document_files.values())
            .chain(identified.iter().map(|i| &i.names))
            .chain(referred.unwrap_or_default())
            .flatten()
            .cloned()
            .collect();
        if lost {
            self.unusual();
        }
        let mut names = BTreeSet::new();
        for text in all {
            let Some(raw) = text else {
                self.unusual();
                continue;
            };
            let name = decoded(&String::from_utf8_lossy(&raw));
            if name.contains(|c: char| c == char::REPLACEMENT_CHARACTER || c.is_control()) {
                self.unsure(format!(
                    "names the file of a component in characters datum cannot tell for certain \
                     (`{name}`)"
                ));
            } else if !name.is_empty() {
                names.insert(name);
            }
        }
        References {
            names,
            unsure: self.unsure,
        }
    }
}

/// What stands between the commas of `(…)`.
fn parameters(inside: &[Lexeme]) -> Option<Vec<&[Lexeme]>> {
    let [Lexeme::Mark(b'('), inside @ .., Lexeme::Mark(b')')] = inside else {
        return None;
    };
    let mut depth = 0;
    let mut closed_early = false;
    let parameters = inside.split(|token| {
        match token {
            Lexeme::Mark(b'(') => depth += 1,
            Lexeme::Mark(b')') => depth -= 1,
            _ => {}
        }
        closed_early |= depth < 0;
        depth == 0 && *token == Lexeme::Mark(b',')
    });
    let parameters = parameters.collect();
    (depth == 0 && !closed_early).then_some(parameters)
}

/// The strings in it, none for a `$`: the kernel then has no name either.
fn texts(tokens: &[Lexeme]) -> Vec<Text> {
    let text = |token: &Lexeme| match token {
        Lexeme::Text(text) => Some(text.clone()),
        _ => None,
    };
    tokens.iter().filter_map(text).collect()
}

/// The numbers of a reference or of a list of them; `None` when there is anything else in it.
fn ids(tokens: &[Lexeme]) -> Option<Vec<i32>> {
    let mut ids = Vec::new();
    for token in tokens {
        match token {
            Lexeme::Id(id) => ids.push((*id)?),
            Lexeme::Mark(b'(' | b')' | b',' | b'$') => {}
            _ => return None,
        }
    }
    Some(ids)
}

/// What a string of a STEP file says (ISO 10303-21, 6.4.3), as `StepData_StepReaderData::cleanText`
/// reads it: `Geh\X2\00E4\X0\use.stp` is `Gehäuse.stp`. Whatever that may read otherwise is a
/// [`char::REPLACEMENT_CHARACTER`]. Of the code pages that `\S\` can mean only the first one,
/// Latin-1, is read here.
pub(super) fn decoded(raw: &str) -> String {
    const UNSURE: u32 = char::REPLACEMENT_CHARACTER as u32;
    let code = |digits: &[u8], width: usize| {
        let whole = digits.len() == width && digits.iter().all(u8::is_ascii_hexdigit);
        let digits = std::str::from_utf8(digits).ok().filter(|_| whole);
        let code = digits.and_then(|d| u32::from_str_radix(d, 16).ok());
        code.unwrap_or(UNSURE)
    };
    let mut said: Vec<u16> = Vec::new();
    let mut say = |code: u32| match u16::try_from(code) {
        // Also half of a pair, whose other half is the next one.
        Ok(unit) => said.push(unit),
        Err(_) => {
            let c = char::from_u32(code).unwrap_or(char::REPLACEMENT_CHARACTER);
            said.extend_from_slice(c.encode_utf16(&mut [0; 2]));
        }
    };
    // The kernel leaves out where a line breaks, but only after it has looked for pairs there.
    let breaks = |c: char| matches!(c, '\r' | '\n');
    let plain = !raw.contains(['\\', '\'']);
    let mut latin_1 = true;
    let mut rest = raw;
    while let Some(c) = rest.chars().next() {
        let bytes = rest.as_bytes();
        let mut length = match bytes {
            [b'\\', b'X', width @ (b'2' | b'4'), b'\\', ..] => {
                let width = if *width == b'2' { 4 } else { 8 };
                match rest[4..].find(r"\X0\") {
                    Some(0) | None => {
                        say(UNSURE);
                        rest.len()
                    }
                    Some(digits) => {
                        let digits = bytes[4..4 + digits].chunks(width);
                        let length: usize = digits.clone().map(<[u8]>::len).sum();
                        digits.map(|d| code(d, width)).for_each(&mut say);
                        4 + length + 4
                    }
                }
            }
            [b'\\', b'X', b'\\', digits @ ..] => {
                say(code(digits.get(..2).unwrap_or_default(), 2));
                5
            }
            [b'\\', b'S', b'\\', low, ..] => {
                let known = latin_1 && low.is_ascii();
                say(if known { u32::from(low | 0x80) } else { UNSURE });
                4
            }
            [b'\\', b'P', page, b'\\', ..] => {
                latin_1 = page.eq_ignore_ascii_case(&b'A');
                4
            }
            // `\X0\` alone, and a line break or a tab.
            [b'\\', b'X', _, b'\\', ..] | [b'\\', b'N' | b'T', b'\\', ..] => {
                say(UNSURE);
                3
            }
            _ if breaks(c) && plain => 1,
            _ => {
                say(if breaks(c) { UNSURE } else { u32::from(c) });
                // Either is written twice.
                let twice = matches!(bytes, [b'\'', b'\'', ..] | [b'\\', b'\\', ..]);
                c.len_utf8() * (1 + usize::from(twice))
            }
        };
        while !rest.is_char_boundary(length.min(rest.len())) {
            length += 1;
        }
        rest = &rest[length.min(rest.len())..];
    }
    String::from_utf16_lossy(&said)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(records: &str) -> References {
        References::read(records.as_bytes()).unwrap()
    }

    fn sure(records: &str) -> Vec<String> {
        let read = read(records);
        assert_eq!(read.unsure, None, "{records}");
        read.names.into_iter().collect()
    }

    /// Only what the kernel takes a name from: a product may be called like any file of the disk.
    #[test]
    fn the_names_are_those_of_the_references() {
        let file = "#5=DOCUMENT_FILE('id.stp','a name.stp','no name',#6,'nor this',$);";
        assert_eq!(sure(file), ["a name.stp", "id.stp"]);
        assert_eq!(sure("#5 = DCMFL ( '' , $ , * ) ;"), [""; 0]);
        for other in [
            "#1=PRODUCT('/etc/passwd','x.stp','',(#2));",
            "#1=DOCUMENT('x.stp','x.stp',$,#2);",
            "#1=EXTERNAL_SOURCE(IDENTIFIER('x.stp'));",
            "#1=(NAMED_UNIT(*)DOCUMENT('x.stp')SI_UNIT($,.STERADIAN.));",
            "#1=APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT('x.stp',#2,#3,(#4));",
            "/* #1=DCMFL('x.stp'); */#1=PRODUCT('#1=DCMFL(''x.stp'');','');",
            "ENDSEC;END-ISO-10303-21;#1=DCMFL('x.stp','",
        ] {
            assert_eq!(sure(other), [""; 0], "{other}");
        }

        // Through a definition of a product, before or after its document.
        let documents = "#4=DOCUMENT('no','a.stp',$,#9);#5=DCMFL('b.stp','c.stp',$,#9,'',$);";
        let of = |list: &str| format!("#1=PDWAD('no','no',#2,#3,{list});");
        for list in ["(#4,#5)", "( #0005 , #4 )"] {
            let names = ["a.stp", "b.stp", "c.stp"];
            assert_eq!(sure(&(of(list) + documents)), names);
            assert_eq!(sure(&(documents.to_string() + &of(list))), names);
        }
        assert_eq!(sure(&of("()")), [""; 0]);
        assert_eq!(sure(&of("$")), [""; 0]);

        // Through the assignment of the file, and its source.
        let assigned = "#5=DCMFL('','',$,#9,'',$);#7=EXTSRC(IDENTIFIER('source.stp'));\
                        #6=AEIA('id.stp',#8,#7,(#4,#5));";
        assert_eq!(sure(assigned), ["id.stp", "source.stp"]);
        assert_eq!(sure(&assigned.replace(",#7,", ",$,")), ["id.stp"]);
    }

    /// A name that is lost is a component nobody watches.
    #[test]
    fn whatever_is_not_certain_is_said() {
        let known = "#1=DCMFL('known.stp','',$,#2,'',$);";
        for (records, why) in [
            // Another code page, or none; broken digits; a folder that is a directive.
            (r"#5=DCMFL('\PB\\S\c.stp','',$);", "characters"),
            (r"#5=DCMFL('\X2\00E\X0\.stp','',$);", "characters"),
            (r"#5=DCMFL('\X2\00+4\X0\.stp','',$);", "characters"),
            (r"#5=DCMFL('\X2\00E4.stp','',$);", "characters"),
            (r"#5=DCMFL('C:\X\part.stp','',$);", "characters"),
            (r"#5=DCMFL('parts\N\a.stp','',$);", "characters"),
            ("#5=DCMFL('it''s\n.stp','',$);", "characters"),
            ("#5=DCMFL('\0.stp','',$);", "characters"),
            // An entity of several types, one inside another, one of a scope.
            ("#5=(DCMFL('a.stp','')DOCUMENT());", "unusual"),
            ("#5=PRODUCT(DCMFL('a.stp',''));", "unusual"),
            ("#5=&SCOPE #6=DCMFL('a.stp','',$);", "unusual"),
            ("#5=DCMFL('a.stp','',$;", "unusual"),
            ("#5=DCMFL('a.stp'),('');", "unusual"),
            ("#99999999999=DCMFL('a.stp','',$);", "unusual"),
            // What it refers to is not there, or something else.
            ("#5=PDWAD('','',#2,#3,(#9));", "unusual"),
            ("#5=PDWAD('','',#2,#3,('a.stp'));", "unusual"),
            ("#5=AEIA('a.stp',#2,#9,(#1));", "unusual"),
            ("#5=DCMFL('a.stp", "breaks off"),
            ("#5=DCMFL(/* 'a.stp','',$);", "breaks off"),
            ("#5=DCMFL('a.stp','',$)", "breaks off"),
        ] {
            let read = read(&format!("{known}{records}"));
            let said = read.unsure.expect(records);
            assert!(said.contains(why), "{records}: {said}");
            assert!(read.names.contains("known.stp"), "{records}");
        }
        let long = format!("#5=DCMFL('{}','',$);", "a".repeat(LONGEST + 1));
        assert!(read(&long).unsure.is_some());
        assert_eq!(sure(&long.replacen('a', "", 1))[0].len(), LONGEST);
        // In Shift-JIS, which is no UTF-8.
        let read = References::read(&b"#5=DCMFL('\x95\x94\x95i.stp','',$);"[..]).unwrap();
        assert!(read.unsure.is_some());
    }

    /// The kernel joins a name that is written over two lines.
    #[test]
    fn a_name_over_two_lines_is_one() {
        assert_eq!(sure("#5=DCMFL('part-\r\n1.stp','',$);"), ["part-1.stp"]);
    }

    #[test]
    fn a_string_that_breaks_off_is_no_panic() {
        assert_eq!(decoded(r"\X2\D83DDE00\X0\"), "\u{1F600}");
        let whole = r"ä\X2\00E4\X0\\X4\0001F600\X0\\X\E4\S\d\PA\''\\ä";
        assert_eq!(decoded(whole), "ää\u{1F600}ää'\\ä");
        for (at, _) in whole.char_indices() {
            decoded(&whole[..at]);
            decoded(&whole[at..]);
        }
        for odd in [
            r"\X2\X0\",
            r"\X\ä",
            r"\X\aä",
            r"\S\ä",
            r"\Pä\",
            r"\X2\00Ä4\X0\",
        ] {
            decoded(odd);
        }
    }
}
