//! `import_font`: a font file of the project as a value, from the module loader to the evaluator.
//! The letters of a font are tested beside the code that reads them (`src/text/font.rs`).

use datum_core::ast::Item;
use datum_core::pipeline::{compile, compile_path, CompileResult};
use datum_core::text::Font;
use std::path::{Path, PathBuf};

const TTF: &[u8] = include_bytes!("fixtures/fonts/NotoSans-subset.ttf");
const OTF: &[u8] = include_bytes!("fixtures/fonts/NotoSans-subset.otf");

/// A project folder that is removed at the end, with the design in `design/`.
struct Project(PathBuf);

impl Project {
    fn new(name: &str) -> Project {
        let dir = std::env::temp_dir().join(format!("import_font-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("design/fonts")).expect("a folder");
        std::fs::create_dir_all(dir.join("lib")).expect("a folder");
        Project(dir)
    }

    fn put(&self, name: &str, bytes: &[u8]) {
        std::fs::write(self.0.join(name), bytes).expect(name);
    }

    fn compile(&self, source: &str) -> CompileResult {
        self.put("design/main.datum", source.as_bytes());
        compile_path(&self.0.join("design/main.datum"))
    }
}

impl Drop for Project {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// The codes and messages of a design that is refused.
fn refused(r: &CompileResult) -> Vec<(String, String)> {
    assert!(!r.accepted(), "accepted");
    r.diagnostics
        .iter()
        .map(|d| (d.code.clone().unwrap_or_default(), d.message.clone()))
        .collect()
}

/// The fonts of a loaded design, by name.
fn fonts(r: &CompileResult) -> Vec<(String, Option<Font>)> {
    r.program
        .iter()
        .filter_map(|item| match item {
            Item::ImportFont(d) => Some((d.name.node.clone(), d.font.clone())),
            _ => None,
        })
        .collect()
}

// Value: protects=a font is a value like any other: annotated, passed, returned, a default, in a
// list, a tuple, a struct and a context, and each module has its own under the same name;
// fails_when=the name is not bound, is not mangled per module, or the type cannot be written;
// why_new=the item is new; no_claim=what a text makes of it
#[test]
fn a_font_is_a_value_of_its_module() {
    let p = Project::new("value");
    p.put("design/fonts/a.ttf", TTF);
    p.put("lib/b.otf", OTF);
    p.put(
        "lib/lib.datum",
        b"import_font brand \"b.otf\";\npub fn own() -> Font { return brand; }\n",
    );
    let r = p.compile(
        "import \"../lib\";\n\
         import_font brand \"fonts/a.ttf\";\n\
         context marks: Font = brand;\n\
         struct Style { font: Font, height: Length }\n\
         fn pick(all: [Font], i: Count) -> Font { return all[i]; }\n\
         fn plate(font: Font = brand) -> Solid {\n    \
             let s = Style { font: font, height: 5mm };\n    \
             let (one, height) = (s.font, s.height);\n    \
             let again: Font = pick([one, marks, lib::own()], 2);\n    \
             return box(height, height, 1mm);\n}\n\
         fn main() { process fdm; emit plate(); emit plate(font: lib::own()); }\n",
    );
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let found = fonts(&r);
    assert_eq!(found.len(), 2);
    let sha = |name: &str| {
        let (_, font) = found.iter().find(|f| f.0 == name).expect(name);
        font.as_ref().expect("read").sha256()
    };
    let read = |bytes: &[u8]| Font::new("", bytes.to_vec()).expect("a font").sha256();
    assert_eq!(sha("brand"), read(TTF));
    let other = &found
        .iter()
        .find(|f| f.0 != "brand")
        .expect("the module's")
        .0;
    assert!(other.ends_with("·brand"), "{other}");
    assert_eq!(sha(other), read(OTF));

    let wrong = p.compile(
        "import_font brand \"fonts/a.ttf\";\nfn main() { process fdm; let w: Length = brand; \
         emit box(w, w, w); }\n",
    );
    let said = refused(&wrong);
    assert!(
        said[0].0 == "E0100" && said[0].1.contains("Font"),
        "{said:?}"
    );
}

// Value: protects=the path rule of `import`: a font is only read inside the project, a link out of
// it included; fails_when=the font item has a check of its own, or none; why_new=the item opens a
// file at check; no_claim=a link that changes while the file is read
#[test]
fn a_font_outside_the_project_is_not_read() {
    let p = Project::new("outside");
    let outside = std::env::temp_dir().join(format!("import_font-out-{}.ttf", std::process::id()));
    std::fs::write(&outside, TTF).expect("a font outside");
    let mut paths = vec![
        outside.display().to_string(),
        format!(
            "../../{}",
            outside.file_name().expect("a name").to_string_lossy()
        ),
    ];
    #[cfg(unix)]
    {
        let link = p.0.join("design/fonts/link.ttf");
        std::os::unix::fs::symlink(&outside, link).expect("a link");
        paths.push("fonts/link.ttf".into());
    }
    for path in paths {
        let r = p.compile(&format!(
            "import_font brand \"{path}\";\nfn main() {{ process fdm; emit box(1mm, 1mm, 1mm); }}\n"
        ));
        let said = refused(&r);
        assert_eq!(said.len(), 1, "{said:?}");
        assert!(
            said[0].0 == "E0389" && said[0].1.contains(&path),
            "{said:?}"
        );
        assert!(fonts(&r).is_empty());
    }
    let _ = std::fs::remove_file(outside);
}

// Value: protects=a file that cannot be used is one E0544 at its path with the reason, also when
// nothing uses the font, and a file that is no file or far too large is not read; fails_when=a pipe
// blocks the check, a huge file is read whole, or the evaluator reports the font again; why_new=
// the loader reads a binary file for the first time; no_claim=the reasons one by one (font.rs)
#[test]
fn a_font_file_that_cannot_be_used_is_e0544_at_the_path() {
    let p = Project::new("unusable");
    p.put("design/fonts/cut.ttf", &TTF[..TTF.len() / 2]);
    p.put("design/fonts/text.ttf", b"no font");
    // Sparse: nothing is written, and reading all of it would take a while.
    let huge = std::fs::File::create(p.0.join("design/fonts/huge.ttf")).expect("a file");
    huge.set_len(1 << 40).expect("a large file");
    let mut cases = vec![
        ("fonts/gone.ttf", "no such file"),
        ("fonts", "not a file"),
        ("fonts/cut.ttf", "cut off"),
        ("fonts/text.ttf", "not a TrueType or OpenType font"),
        ("fonts/huge.ttf", "larger than 16 MiB"),
    ];
    #[cfg(unix)]
    {
        let pipe = p.0.join("design/fonts/pipe.ttf");
        let made = std::process::Command::new("mkfifo").arg(pipe).status();
        if made.is_ok_and(|s| s.success()) {
            cases.push(("fonts/pipe.ttf", "not a file"));
        }
    }
    for (path, why) in cases {
        let r = p.compile(&format!(
            "import_font brand \"{path}\";\nfn main() {{ process fdm; emit box(1mm, 1mm, 1mm); }}\n"
        ));
        let said = refused(&r);
        assert_eq!(said.len(), 1, "{said:?}");
        assert_eq!(said[0].0, "E0544");
        assert!(
            said[0].1.contains(path) && said[0].1.contains(why),
            "{said:?}"
        );
        let span = r.diagnostics[0].span;
        assert_eq!(&r.source[span.start..span.end], format!("\"{path}\""));
        // The design still says which file it depends on.
        let (_, font) = &fonts(&r)[0];
        assert!(font.is_none());
    }
    // A source without a folder has no fonts either.
    let r = compile(
        "import_font brand \"a.ttf\";\nfn main() { process fdm; emit box(1mm, 1mm, 1mm); }",
    );
    let said = refused(&r);
    assert_eq!((said.len(), said[0].0.as_str()), (1, "E0544"), "{said:?}");
}

// Value: protects=another file under the same name is another font: the loaded program differs, so
// no cache that compares it takes the old one; fails_when=fonts are compared by path; why_new=no
// other import holds what its file contained; no_claim=the caches (datum-cli)
#[test]
fn a_replaced_file_is_another_font() {
    let p = Project::new("replaced");
    let load = |bytes: &[u8]| {
        p.put("design/fonts/a.ttf", bytes);
        let r = p.compile("import_font brand \"fonts/a.ttf\";\nfn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        assert!(r.accepted(), "{:?}", r.diagnostics);
        r.program
    };
    let (first, second, again) = (load(TTF), load(OTF), load(TTF));
    assert!(first != second && first == again);
    assert_ne!(format!("{first:?}"), format!("{second:?}"));
    assert!(Path::new(&p.0).is_dir());
}
