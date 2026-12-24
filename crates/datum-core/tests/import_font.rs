//! `import_font`: a font file of the project as a value, from the module loader to the evaluator.
//! The letters of a font are tested beside the code that reads them (`src/text/font.rs`).

use datum_core::ast::Item;
use datum_core::ir::{Profile, ShapeKind};
use datum_core::pipeline::{compile, compile_path, CompileResult};
use datum_core::text::{Font, MAX_ALL_FONTS_BYTES, MAX_FONT_BYTES};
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

// Value: protects=no import reaches a file outside the project through a link that stands behind a
// folder that is missing, and a file inside is found on the same way, however the design is named;
// fails_when=the missing folder hides the link, or a relative design path is judged differently;
// why_new=`gone/..` was cleaned as text and the result not looked at again; no_claim=a link that
// changes while the design is loaded (module.rs)
#[cfg(unix)]
#[test]
fn a_missing_folder_does_not_hide_a_link_out_of_the_project() {
    let outside = Project::new("hidden-outside");
    outside.put("lib/file", TTF);
    let p = Project::new("hidden");
    p.put("design/fonts/real.ttf", TTF);
    for link in ["link.ttf", "link.step", "link.datum"] {
        let link = p.0.join("design/fonts").join(link);
        std::os::unix::fs::symlink(outside.0.join("lib/file"), link).expect("a link");
    }
    let design = p.0.join("design/main.datum");
    // The same file from the working directory, by way of the root.
    let here = std::env::current_dir().expect("a working directory");
    let real = design
        .parent()
        .and_then(|d| d.canonicalize().ok())
        .expect("a folder");
    let mut relative: PathBuf = here.components().skip(1).map(|_| "..").collect();
    relative.extend(real.join("main.datum").components().skip(1));
    assert!(relative.is_relative());

    for entry in [&design, &relative] {
        for import in [
            "import_font f \"fonts/gone/../link.ttf\";",
            "import_geometry f \"fonts/gone/../link.step\";",
            "import_assembly f \"fonts/gone/../link.step\";",
            "import \"fonts/gone/../link.datum\";",
            "import_font f \"gone/../fonts/./gone/deep/../../link.ttf\";",
        ] {
            let source =
                format!("{import}\nfn main() {{ process fdm; emit box(1mm, 1mm, 1mm); }}\n");
            p.put("design/main.datum", source.as_bytes());
            let said = refused(&compile_path(entry));
            assert_eq!(
                (said.len(), said[0].0.as_str()),
                (1, "E0389"),
                "{import} {said:?}"
            );
        }
        p.put(
            "design/main.datum",
            b"import_font f \"fonts/gone/../real.ttf\";\n\
              fn main() { process fdm; emit box(1mm, 1mm, 1mm); }\n",
        );
        let r = compile_path(entry);
        assert!(r.accepted(), "{entry:?}: {:?}", r.diagnostics);
    }
}

// Value: protects=the fonts of a design together take a bounded share of the memory, whatever the
// files are called; fails_when=each file has only a limit of its own, or a file that is refused
// anyway is read for nothing; why_new=a font stays in memory from the load on, before any fuel is
// spent; no_claim=the memory of the letters
#[test]
fn all_fonts_of_a_design_together_have_a_limit() {
    let p = Project::new("many");
    // A font of the largest size, under six names.
    p.put("design/fonts/0.ttf", TTF);
    let first = p.0.join("design/fonts/0.ttf");
    let file = std::fs::File::options()
        .write(true)
        .open(&first)
        .expect("the font");
    file.set_len(MAX_FONT_BYTES).expect("a large font");
    for i in 1..6 {
        std::fs::hard_link(&first, p.0.join(format!("design/fonts/{i}.ttf"))).expect("a name");
    }
    let import = |i: usize| format!("import_font f{i} \"fonts/{i}.ttf\";\n");
    let main = "fn main() { process fdm; emit box(1mm, 1mm, 1mm); }\n";
    let whole = (MAX_ALL_FONTS_BYTES / MAX_FONT_BYTES) as usize;
    let source = |n: usize| (0..n).map(import).collect::<String>() + main;
    let r = p.compile(&source(whole));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    // One name again is no new file.
    let again = p.compile(&format!(
        "import_font again \"fonts/0.ttf\";\n{}",
        source(whole)
    ));
    assert!(again.accepted(), "{:?}", again.diagnostics);
    let said = refused(&p.compile(&source(6)));
    assert_eq!(said.len(), 6 - whole, "{said:?}");
    for (i, (code, message)) in said.iter().enumerate() {
        assert_eq!(code, "E0544");
        let name = format!("fonts/{}.ttf", whole + i);
        assert!(
            message.contains(&name) && message.contains("larger than 64 MiB together"),
            "{message}"
        );
    }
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

// Value: protects=a text in the letters of a font: as high as asked for, on lines the font's own
// distance apart, with columns, and as wide as `text_width` says; fails_when=`font:` is ignored, the
// letters are scaled by the em, or lines take the distance of the technical lettering; why_new=the
// builtins read fonts by a path of their own; no_claim=the outlines (src/text/font.rs)
#[test]
fn a_text_is_set_in_a_font() {
    let p = Project::new("text");
    p.put("design/fonts/a.ttf", TTF);
    let made = |text: &str, options: &str| {
        let args = format!("(\"{text}\", 5mm, font: brand");
        let r = p.compile(&format!(
            "import_font brand \"fonts/a.ttf\";
             fn part() -> Solid {{ return extrude(text_profile{args}{options}), 1mm, datum_z()); }}
             fn main() {{ process fdm; emit part(); emit box(text_width{args}), 1mm, 1mm); }}"
        ));
        assert!(
            r.accepted() && r.diagnostics.is_empty(),
            "{:?}",
            r.diagnostics
        );
        let d = r.design.expect("a design");
        let Some(Profile::Text(t)) = d.profiles.first() else {
            panic!("{:?}", d.profiles)
        };
        let width = d.shapes.iter().find_map(|s| match &s.kind {
            ShapeKind::Box { dx, .. } => Some(dx.value),
            _ => None,
        });
        let all = t.bounds().expect("ink");
        let width = width.expect("the box");
        assert!((width - (all.max.0 - all.min.0)).abs() < 1e-12, "{text}");
        assert!((all.max.0 + all.min.0).abs() < 1e-12, "{text}");
        t.letters
            .iter()
            .map(|l| {
                let b = t.shape_of(l).and_then(|s| s.bounds()).expect("ink");
                (b.moved(l.at), b.min.0)
            })
            .collect::<Vec<_>>()
    };
    let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} {b}");
    // A capital of the font is 714 units high, its lines 1362 units apart.
    let line = 5.0 * 1362.0 / 714.0;
    let found = made("B8\\nV", ", align: right");
    let [(b, _), (eight, _), (v, _)] = found[..] else {
        panic!("{found:?}")
    };
    near(b.max.1 - b.min.1, 5.0);
    near(b.min.1 - v.min.1, line);
    near(b.min.1, 0.5 * (line - 5.0));
    near(eight.max.0, v.max.0);
    let found = made("A\\tV", "");
    let [(a, _), (v, side)] = found[..] else {
        panic!("{found:?}")
    };
    near(v.min.0 - a.min.0, 20.0 + side);
}

// Value: protects=what `font:` does not take, and a character the font lacks named with the font;
// fails_when=another letter or an empty box stands in for it; why_new=the lettering's refusals are
// golden, but a golden design has no font beside it; no_claim=files that cannot be read
#[test]
fn a_text_the_font_cannot_set_is_refused() {
    let p = Project::new("refused");
    p.put("design/fonts/a.ttf", TTF);
    for (call, code, words) in [
        (
            "text_profile(\"A€\", 5mm, font: brand)",
            "E0540",
            "the font `fonts/a.ttf` has no letter for `€` (U+20AC), character 2 of \"A€\"",
        ),
        (
            "text_profile(\"אב 25\", 5mm, font: brand)",
            "E0540",
            "the letters of \"אב 25\" run from right to left, but `25` in it from left to right",
        ),
        (
            "text_profile(\"M6 אבג\", 5mm, font: brand)",
            "E0540",
            "Make a text of its own for each",
        ),
        // The lettering has no such letters, and says that.
        (
            "text_profile(\"אב 25\", 5mm)",
            "E0540",
            "the technical lettering has no letter for `א`",
        ),
        (
            "text_profile(\"\\n\", 5mm, font: brand)",
            "E0540",
            "only blanks",
        ),
        (
            "text_profile(\"A\", 5mm, brand)",
            "E0542",
            "write `text_profile(\"A\", 5mm, font: brand)`",
        ),
        (
            "text_profile(\"A\", 5mm, font: 5mm)",
            "E0100",
            "`font:` of `text_profile` expects `Font`, found `Length`",
        ),
        (
            "text_profile(\"A\", 5mm, stroke: 1mm, font: brand)",
            "E0542",
            "exclude each other",
        ),
        (
            "text_profile(\"A\", 0.01mm, font: brand)",
            "E0543",
            "letters are 0.1mm",
        ),
    ] {
        let r = p.compile(&format!(
            "import_font brand \"fonts/a.ttf\";
             fn main() {{ process fdm; emit extrude({call}, 1mm, datum_z()); }}"
        ));
        let said = refused(&r);
        assert!(
            said.len() == 1 && said[0].0 == code && said[0].1.contains(words),
            "{call}: {said:?}"
        );
    }
}
