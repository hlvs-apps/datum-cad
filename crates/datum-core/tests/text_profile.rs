//! `text_profile` and `text_width` as `datum check` sees them.

use datum_core::ir::{Design, Profile};
use datum_core::pipeline::{compile, compile_path, CompileResult};
use datum_core::text::TextProfile;

fn codes(r: &CompileResult) -> Vec<&str> {
    r.diagnostics
        .iter()
        .filter_map(|d| d.code.as_deref())
        .collect()
}

/// The texts of a design that is accepted without a word.
fn texts(r: CompileResult) -> Vec<TextProfile> {
    assert!(r.diagnostics.is_empty(), "{:?}", r.diagnostics);
    let design: Design = r.design.expect("a design");
    let texts = design.profiles.iter().filter_map(|p| match p {
        Profile::Text(t) => Some(t.as_ref().clone()),
        _ => None,
    });
    texts.collect()
}

/// The part made by `body`, in a program of its own.
fn part(body: &str) -> CompileResult {
    compile(&format!(
        "fn part() -> Solid {{ {body} }} fn main() {{ process fdm; emit part(); }}"
    ))
}

/// A call of every builtin that takes a profile but needs one closed outline; `text` is the profile.
const OUTLINE_BUILTINS: [(&str, &str); 7] = [
    (
        "offset_profile",
        "extrude(offset_profile(text, 1mm), 1mm, datum_z())",
    ),
    (
        "fillet_profile",
        "extrude(fillet_profile(text, 0.1mm), 1mm, datum_z())",
    ),
    ("revolve", "revolve(text, 90deg, 20mm)"),
    ("sweep", "sweep(text, arc_path(20mm, 90deg))"),
    (
        "sweep_sections",
        "sweep_sections([rect_profile(1mm, 1mm), text], arc_path(20mm, 90deg))",
    ),
    (
        "loft",
        "loft([rect_profile(1mm, 1mm), text], 5mm, datum_z())",
    ),
    (
        "loft_sections",
        "loft_sections([(rect_profile(1mm, 1mm), (0mm, 0mm, 0mm), (0deg, 0deg, 0deg)),
                        (text, (0mm, 0mm, 5mm), (0deg, 0deg, 0deg))])",
    ),
];

// Value: protects=`datum check` refuses a text wherever one outline is needed, and the table names
// every such builtin; fails_when=a builtin only fails in the kernel, or a new one that takes a
// profile is not in the table; why_new=the kernel's refusal comes at `build`; no_claim=the wording
// (golden)
#[test]
fn a_text_is_refused_where_one_outline_is_needed() {
    let with = |profile: &str, call: &str| part(&format!("let text = {profile}; return {call};"));
    for (name, call) in OUTLINE_BUILTINS {
        let refused = with("text_profile(\"M6\", 5mm)", call);
        assert_eq!(
            codes(&refused),
            ["E0545"],
            "{name}: {:?}",
            refused.diagnostics
        );
        assert!(refused.diagnostics[0].message.starts_with(name));
        let taken = with("rect_profile(2mm, 2mm)", call);
        assert!(taken.accepted(), "{name}: {:?}", taken.diagnostics);
    }
    let raised = with("text_profile(\"M6\", 5mm)", "extrude(text, 1mm, datum_z())");
    assert!(raised.accepted(), "{:?}", raised.diagnostics);

    // The builtins of the reference with a `Profile` among their arguments.
    let language = include_str!("../../../LANGUAGE.md");
    let mut taking: Vec<&str> = language
        .lines()
        .filter_map(|line| {
            let mut cells = line.strip_prefix("| `")?.split(" | ");
            let name = cells.next()?.split('(').next()?;
            cells.next()?.contains("Profile").then_some(name)
        })
        .collect();
    taking.dedup();
    let mut known: Vec<&str> = OUTLINE_BUILTINS.iter().map(|b| b.0).collect();
    known.push("extrude");
    taking.sort_unstable();
    known.sort_unstable();
    assert_eq!(taking, known);
}

// Value: protects=the word behind `align:` is a word in every module and in every scope; fails_when=
// the module loader renames it, or a context of that name becomes a parameter of the function;
// why_new=both happen before the type check, in other files; no_claim=variables (golden)
#[test]
fn the_word_of_align_is_no_name() {
    let dir = std::env::temp_dir().join(format!("datum_align_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a folder");
    let (lib, entry) = (dir.join("lib.datum"), dir.join("main.datum"));
    std::fs::write(
        &lib,
        "fn right() -> Length { return 5mm; }
         pub fn mark() -> Profile { return text_profile(\"MM\\nI\", right(), align: right); }",
    )
    .expect("the library");
    std::fs::write(
        &entry,
        "import \"lib.datum\";
         fn main() { process fdm; emit extrude(lib::mark(), 1mm, datum_z()); }",
    )
    .expect("the entry");
    let made = texts(compile_path(&entry));
    for file in [lib, entry] {
        std::fs::remove_file(file).expect("clean up");
    }
    std::fs::remove_dir(&dir).expect("clean up");
    // The I ends where the line above ends.
    let (t, right) = (&made[0], made[0].bounds().expect("ink").max.0);
    let i = t.letters.last().expect("three letters");
    let ends = t.shape_of(i).and_then(|s| s.bounds()).expect("ink").max.0 + i.at.0;
    assert!((ends - right).abs() < 1e-12, "{ends} {right}");

    // A function that read the context would get it as a parameter, with a note at its call.
    let mark = "fn mark() -> Profile { return text_profile(\"M\", 5mm, align: center); }
                fn main() { process fdm; emit extrude(mark(), 1mm, datum_z()); }";
    texts(compile(&format!("context center: Length = 1mm; {mark}")));
}

// Value: protects=a program that has a function of that name goes on to use its own; fails_when=the
// builtin wins; why_new=named arguments of these two are read by code of their own; no_claim=other
// builtins (module_yielding_builtins.rs)
#[test]
fn a_users_own_text_width_wins() {
    let r = compile(
        "fn text_width(content: Text, chars: Count, align: Length) -> Length { return align * chars; }
         fn main() {
             process fdm;
             let center = 2mm;
             require(text_width(\"M6\", 2, align: center) == 4mm);
             emit box(1mm, 1mm, 1mm);
         }",
    );
    assert!(
        r.accepted() && r.diagnostics.is_empty(),
        "{:?}",
        r.diagnostics
    );
}

// Value: protects=the evaluator's bound: long lists of labels end in E0300 before the work is done;
// fails_when=making letters costs no fuel; why_new=one step of fuel for a call makes 256 letters;
// no_claim=how long the kernel takes
#[test]
fn many_labels_run_out_of_fuel() {
    let long = "Wg@8%&ÄßB3".repeat(25);
    for call in [
        format!("text_profile(\"{long}\", 5mm)"),
        format!("text_width(\"{long}\", 5mm)"),
    ] {
        let labels = |n: usize| {
            part(&format!(
                "let all = [{call} for i in 0..{n}]; return box(1mm, 1mm, 1mm);"
            ))
        };
        assert_eq!(codes(&labels(10_000)), ["E0300"]);
        assert!(labels(10).accepted());
    }
}

// Value: protects=the same source gives the same letters, whole sizes of them, and the options work
// in any order; fails_when=an order leaks into the shapes, or an option is dropped; why_new=no
// other test compares two runs; no_claim=the kernel (datum-occt/tests/text.rs)
#[test]
fn two_runs_and_every_order_of_the_options_are_equal() {
    let made = |options: &str| {
        let call = format!("text_profile(\"Größe\\n\\tØ 8\", 4mm{options})");
        texts(part(&format!("return extrude({call}, 1mm, datum_z());")))
    };
    let one = made(", stroke: 0.4mm, align: center");
    assert_eq!(one, made(", align: center, stroke: 0.4mm"));
    assert_ne!(one, made(", align: center"));
    assert_ne!(one, made(", stroke: 0.4mm"));
    assert_eq!(made(""), made(", align: left"));
    assert_ne!(made(""), made(", align: right"));
}

// Value: protects=a spread list in a `label` is looked at once, however deep labels stand in each
// other's lists; fails_when=the type check doubles its time with every level, so 30 levels take
// minutes; why_new=`label` checks the elements of its lists itself; no_claim=how long one level takes
#[test]
fn labels_in_the_lists_of_labels_are_checked_once() {
    for (open, close) in [
        ("label(..[", "])"),
        ("label(..concat([", "], [\"b\"]))"),
        ("label(..[text_width(", ", 1mm) / 1mm])"),
    ] {
        let nested = format!("{}\"a\"{}", open.repeat(40), close.repeat(40));
        let source = format!(
            "fn part() -> Solid {{ return box(text_width({nested}, 5mm), 1mm, 1mm); }}
             fn main() {{ process fdm; emit part(); }}"
        );
        // On a thread of its own, so that the test ends also when the check does not.
        let (done, result) = std::sync::mpsc::channel();
        std::thread::spawn(move || done.send(codes(&compile(&source)).join(" ")));
        let codes = result.recv_timeout(std::time::Duration::from_secs(60));
        assert_eq!(codes.as_deref(), Ok(""), "{open}");
    }
}
