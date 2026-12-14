//! The viewer's child processes and their two command-line faces, `datum lookup` and `datum
//! draw --color-by`: what a design looks like as a scene, what the exact queries answer about
//! it, and what the pictures' colours mean. Requires the default `occt` feature.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};

use datum_view_proto::{
    decode_scene, Answer, ChainStep, ColorBy, Curve, Diagnostic, Found, Measurement, NodeRole,
    Query, QueryError, Scene, SectionPlane, Surface, Target,
};

// The files the child processes exchange with their parent, as the server compiles them.
#[allow(dead_code)]
#[path = "../src/display/protocol.rs"]
mod protocol;
use protocol::{Ask, Legend, RenderSpec, Reply, Summary};

// The exact points the viewer works out in the browser, to hold against the kernel's.
#[allow(dead_code)]
#[path = "../../datum-view/src/viewport/exact.rs"]
mod exact;
#[allow(dead_code)]
#[path = "../../datum-view/src/viewport/math.rs"]
mod math;

struct Dir(PathBuf);

impl Dir {
    fn new(name: &str) -> Self {
        use std::sync::atomic::{AtomicU64, Ordering};
        static COUNT: AtomicU64 = AtomicU64::new(0);
        let n = COUNT.fetch_add(1, Ordering::Relaxed);
        // Not the system's temp folder: a design there belongs to whatever project file
        // (`datum.toml`) somebody left in it.
        let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("display_{name}_{}_{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("scratch dir");
        Dir(dir)
    }

    fn join(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }

    fn write(&self, name: &str, text: &str) -> PathBuf {
        let path = self.join(name);
        std::fs::write(&path, text).expect("write a file");
        path
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn datum(args: &[&str]) -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.args(args).env("DATUM_GEOM_CACHE", "off");
    c
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

fn run(args: &[&str]) -> Output {
    datum(args).output().expect("run datum")
}

/// `run`, with exit 0 and the stdout it printed.
fn ok(args: &[&str]) -> String {
    let out = run(args);
    assert_eq!(
        out.status.code(),
        Some(0),
        "{args:?}: {}",
        text(&out.stderr)
    );
    text(&out.stdout)
}

fn example(name: &str) -> String {
    format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"))
}

struct Shown {
    dir: Dir,
    scene: Scene,
    summary: Summary,
}

fn show(design: &str, more: &[&str]) -> Shown {
    let dir = Dir::new("show");
    let out = dir.0.to_string_lossy().into_owned();
    let mut args = vec!["__display-build", design, "--out", &out];
    args.extend(more);
    assert_eq!(ok(&args), "", "the display build prints nothing");
    let scene = decode_scene(&std::fs::read(dir.join("scene.bin")).expect("scene.bin"))
        .expect("a scene frame");
    let summary = std::fs::read(dir.join("summary.json")).expect("summary.json");
    Shown {
        scene,
        summary: serde_json::from_slice(&summary).expect("a summary"),
        dir,
    }
}

/// `show` of a design given as text.
fn show_source(source: &str) -> Shown {
    let dir = Dir::new("source");
    let path = dir.write("design.datum", source);
    show(&path.to_string_lossy(), &[])
}

impl Shown {
    /// Asks the query child; one answer per question, in order.
    fn ask(&self, queries: &[Query]) -> Vec<Result<Answer, QueryError>> {
        let mut child = datum(&["__display-query", &self.dir.0.to_string_lossy()])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("start the query child");
        let mut stdin = child.stdin.take().expect("its stdin");
        for (i, query) in queries.iter().enumerate() {
            let ask = Ask {
                request: 100 + i as u64,
                query: query.clone(),
            };
            let line = serde_json::to_string(&ask).expect("a question");
            writeln!(stdin, "{line}").expect("ask");
        }
        drop(stdin);
        let out = child.wait_with_output().expect("the query child ends");
        assert_eq!(out.status.code(), Some(0), "{}", text(&out.stderr));
        let replies: Vec<Reply> = text(&out.stdout)
            .lines()
            .map(|l| serde_json::from_str(l).unwrap_or_else(|e| panic!("{e}: {l}")))
            .collect();
        let numbers: Vec<u64> = replies.iter().map(|r| r.request).collect();
        assert_eq!(
            numbers,
            (100..100 + queries.len() as u64).collect::<Vec<_>>()
        );
        replies.into_iter().map(|r| r.result).collect()
    }

    fn measure(&self, a: Target, b: Option<Target>) -> Measurement {
        match self.ask(&[Query::Measure { a, b }]).pop() {
            Some(Ok(Answer::Measure(m))) => m,
            other => panic!("not a measurement: {other:?}"),
        }
    }

    fn lookup(&self, point: [f64; 3]) -> Found {
        match self.ask(&[Query::Lookup { point }]).pop() {
            Some(Ok(Answer::Lookup(found))) => found,
            other => panic!("nothing found: {other:?}"),
        }
    }

    fn node(&self, name: &str) -> u32 {
        let found: Vec<u32> = (self.scene.nodes.iter().zip(0..))
            .filter(|(n, _)| n.name == name)
            .map(|(_, i)| i)
            .collect();
        assert_eq!(found.len(), 1, "one `{name}` in {:?}", self.names());
        found[0]
    }

    fn names(&self) -> Vec<&str> {
        self.scene.nodes.iter().map(|n| n.name.as_str()).collect()
    }

    /// The one face for which `wanted` holds.
    fn face(&self, wanted: impl Fn(&datum_view_proto::Face) -> bool) -> u32 {
        let found: Vec<u32> = (self.scene.faces.iter().zip(0..))
            .filter(|(f, _)| wanted(f))
            .map(|(_, i)| i)
            .collect();
        assert_eq!(found.len(), 1, "one such face");
        found[0]
    }

    /// The scene holds together: parents first, one normal per vertex, every index in range.
    fn check(&self) {
        let s = &self.scene;
        for (i, n) in s.nodes.iter().enumerate() {
            assert!(n.parent.is_none_or(|p| (p as usize) < i), "{n:?}");
        }
        let mesh = &s.mesh;
        assert_eq!(mesh.positions.len(), mesh.normals.len());
        assert_eq!(mesh.triangles.len(), mesh.triangle_face.len());
        let vertices = mesh.positions.len() as u32;
        assert!(mesh.triangles.iter().flatten().all(|v| *v < vertices));
        assert!(mesh
            .triangle_face
            .iter()
            .all(|f| (*f as usize) < s.faces.len()));
        for e in &s.edges {
            assert!((e.points + e.count) as usize <= mesh.edge_points.len());
            assert!(e.faces.iter().all(|f| (*f as usize) < s.faces.len()));
        }
        assert_eq!(self.summary.faces, s.faces.len() as u64);
        assert_eq!(self.summary.triangles, mesh.triangles.len() as u64);
    }
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

fn all_near(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(b).all(|(x, y)| near(*x, y))
}

const PLATE: &str = "\
fn main() { process fdm; emit plate(); }

/// A plate with one bore, its own line for each step.
fn plate() -> Solid {
    let z = datum_z();
    let body = box(40mm, 20mm, 5mm);
    let bore = move(cylinder(6mm, 9mm, z), 10mm, 10mm, -2mm);
    return cut(body, bore);
}
";

#[test]
fn a_click_in_the_bore_means_the_bore() {
    let s = show_source(PLATE);
    s.check();
    let hit = s.lookup([13.0, 10.0, 2.0]);
    assert!(near(hit.distance, 0.0), "{hit:?}");
    let path: Vec<(&str, &str)> = (hit.pick.path.iter())
        .map(|n| (n.name.as_str(), n.kind.as_str()))
        .collect();
    assert_eq!(path, [("plate", "cut"), ("bore", "cylinder")]);
    let source = hit.pick.path[1].source.as_ref().expect("a source line");
    assert_eq!((source.file.as_str(), source.line), ("design.datum", 7));
    assert_eq!(
        source.excerpt,
        "move(cylinder(6mm, 9mm, z), 10mm, 10mm, -2mm)"
    );
    let face = hit.pick.face.expect("its face");
    assert!(face.exact, "the kernel's history names the bore");
    let Surface::Cylinder {
        radius, internal, ..
    } = face.surface
    else {
        panic!("a bore wall: {:?}", face.surface);
    };
    assert!(near(radius, 3.0) && internal);

    // The top of the plate is the box, not the cut.
    let top = s.lookup([30.0, 5.0, 5.0]);
    assert_eq!(top.pick.path.last().map(|n| n.name.as_str()), Some("body"));
}

#[test]
fn every_pass_of_a_loop_is_told_apart() {
    let s = show_source(
        "\
fn bolt_hole(x: Length) -> Solid {
    return move(cylinder(4mm, 9mm, datum_z()), x, 10mm, -2mm);
}
fn bar() -> Solid {
    let holes = [bolt_hole(10mm * (i + 1)) for i in 0..3];
    return cut(box(40mm, 20mm, 5mm), fuse(holes[0], holes[1], holes[2]));
}
fn main() { process fdm; emit bar(); }
",
    );
    s.check();
    // The second hole, at x = 20.
    let hit = s.lookup([22.0, 10.0, 2.0]);
    let hole = hit.pick.path.last().expect("a node");
    assert_eq!(hole.name, "holes 2");
    assert_eq!(hole.source.as_ref().map(|s| s.line), Some(2));
    let steps: Vec<String> = (hole.chain.iter())
        .map(|c| match c {
            ChainStep::Call { function, at } => format!("{function}:{}", at.line),
            ChainStep::Loop {
                var, pass, value, ..
            } => format!("{var}#{pass}={}", value.as_deref().unwrap_or("?")),
        })
        .collect();
    assert_eq!(steps, ["bar:8", "i#1=1", "bolt_hole:5"]);
}

#[test]
fn a_pattern_copy_has_its_own_node_and_volume() {
    let s = show(&example("linear_pattern.datum"), &[]);
    s.check();
    // Five pegs of Ø6 x 4, 10 mm apart: the third stands at z 20 to 24.
    let hit = s.lookup([3.0, 0.0, 22.0]);
    let peg = hit.pick.path.last().expect("a node");
    assert_eq!((peg.name.as_str(), peg.copy), ("peg", Some(2)));
    let node = s.scene.faces[hit.face as usize].node;
    let m = s.measure(Target::Node { node }, None);
    let volume = std::f64::consts::PI * 9.0 * 4.0;
    assert!(m.volume.is_some_and(|v| (v - volume).abs() < 1e-3), "{m:?}");
    let pegs = s.scene.nodes.iter().filter(|n| n.name == "peg").count();
    assert_eq!(pegs, 5);
}

#[test]
fn an_assembly_is_shown_assembled_with_its_screws() {
    let s = show(&example("bolted_assembly"), &[]);
    s.check();
    let nodes: Vec<(&str, NodeRole, &str)> = (s.scene.nodes.iter())
        .map(|n| (n.name.as_str(), n.role, n.kind.as_str()))
        .collect();
    use NodeRole::{Feature, Group, Part};
    assert_eq!(
        nodes,
        [
            ("bolted_assembly", Group, "assembly"),
            ("a", Part, "bore_hole"),
            ("blank", Feature, "cylinder"),
            ("b", Part, "bore_hole"),
            ("blank", Feature, "cylinder"),
            ("ISO 4762 M8x40", Part, "M8x40"),
            ("ISO 4762 M8x40-2", Part, "M8x40"),
        ]
    );
    // `b` lies on `a`, where the bolts put it; nothing in the source says 6 mm.
    let b = s.scene.nodes[3].bbox.expect("b's box");
    assert!(near(b.min[2], 6.0) && near(b.max[2], 12.0), "{b:?}");
    // Both plates are the same call of the same function; the bindings tell them apart.
    let m = s.measure(Target::Node { node: 1 }, Some(Target::Node { node: 3 }));
    assert!(m.distance.is_some_and(|d| near(d, 0.0)), "{m:?}");
    let screw = s.scene.nodes[5].source.as_ref().expect("the screw's line");
    assert_eq!(screw.excerpt, "cap_screw(M8, 40)");
}

#[test]
fn every_emit_is_a_root_and_a_builtin_is_one_step() {
    let s = show_source(
        "\
fn stud() -> Solid {
    let thread = printed_thread(6mm, 1mm, 10mm);
    return fuse(cylinder(13mm, 5mm, datum_z()), move(thread, 0mm, 0mm, 5mm));
}
fn main() {
    process fdm;
    let base = box(20mm, 20mm, 5mm);
    emit base;
    emit stud();
    emit union(base, move(stud(), 0mm, 0mm, 50mm));
}
",
    );
    s.check();
    let roots: Vec<&str> = (s.scene.nodes.iter())
        .filter(|n| n.parent.is_none())
        .map(|n| n.name.as_str())
        .collect();
    assert_eq!(roots, ["base", "stud", "union"]);
    // Parts are hidden by name, so the second `base` has its own.
    assert!(s.names().contains(&"base-2"), "{:?}", s.names());
    // `printed_thread` builds a sweep, cylinders and booleans; the source has one call.
    let thread = s
        .names()
        .iter()
        .position(|n| *n == "thread")
        .expect("the thread") as u32;
    assert_eq!(s.scene.nodes[thread as usize].kind, "printed_thread");
    assert!(s.scene.nodes.iter().all(|n| n.parent != Some(thread)));
    let flanks = s.scene.faces.iter().filter(|f| f.node == thread).count();
    assert!(flanks > 10, "its faces are its own: {flanks}");
}

#[test]
fn what_cannot_be_placed_or_drawn_is_said_and_the_rest_is_shown() {
    // Holes of 6 mm under washers of 5 mm: the bolts have nothing to sit on.
    let source = std::fs::read_to_string(example("glued_assembly.datum")).expect("the example");
    let loose = source
        .replace("cap_screw(M2, 6))", "cap_screw(M2, 6), plain_washer(M2))")
        .replace("2.4mm, 4.0mm", "6mm, 4.0mm");
    let s = show_source(&loose);
    s.check();
    let parts = s.scene.nodes.iter().filter(|n| n.role == NodeRole::Part);
    assert!(parts.clone().count() >= 2 && parts.clone().all(|n| !n.name.starts_with("ISO")));
    let why = (s.summary.warnings.iter())
        .find(|w| w.code.as_deref() == Some("E0504"))
        .expect("why the bolts are missing");
    assert!(!why.error && why.message.contains("washer"), "{why:?}");
    assert!(why
        .message
        .ends_with("shown without its bolts, nuts and springs"));

    // A fillet almost as big as the part is thick builds, but has faces no mesh can follow.
    let bad = "fillet(box(20mm, 20mm, 5mm), 4mm)";
    let s = show_source(&format!(
        "fn main() {{ process fdm; emit box(9mm, 9mm, 9mm); emit {bad}; }}\n"
    ));
    assert_eq!(s.summary.faces, 6);
    let why = s.summary.warnings.last().expect("why it is missing");
    assert!(why.message.contains("`fillet` cannot be shown"), "{why:?}");
    assert_eq!(why.source.as_ref().map(|s| s.excerpt.as_str()), Some(bad));
}

#[test]
fn files_are_named_from_the_opened_folder() {
    let s = show(&example("gearbox"), &[]);
    s.check();
    let g2 = &s.scene.nodes[s.node("g2") as usize];
    let source = g2.source.as_ref().expect("a source line");
    assert_eq!(source.file, "../drivetrain/gears.datum");
    // The mating gear stands at the centre distance 2 mm x (17 + 31) / 2, plus its radius.
    let b = g2.bbox.expect("its box");
    assert!((0.5 * (b.min[0] + b.max[0]) - 48.0).abs() < 0.5, "{b:?}");
}

#[test]
fn a_part_the_kernel_knows_nothing_about_is_marked_approximate() {
    let s = show(&example("import_boolean.datum"), &[]);
    s.check();
    let cube = s.node("cube");
    let faces = s.scene.faces.iter().filter(|f| f.node == cube);
    assert_eq!(faces.clone().count(), 6);
    assert!(faces.clone().all(|f| !f.exact));
    assert!(s.summary.faces_exact < s.summary.faces);
}

#[test]
fn a_rejected_source_leaves_its_diagnostics() {
    let dir = Dir::new("rejected");
    let path = dir.write(
        "bad.datum",
        "fn main() {\n    process fdm;\n    emit box(0mm, 1mm, 1mm);\n}\n",
    );
    let out = dir.join("out");
    let r = run(&[
        "__display-build",
        &path.to_string_lossy(),
        "--out",
        &out.to_string_lossy(),
    ]);
    assert_eq!(r.status.code(), Some(1), "{}", text(&r.stderr));
    assert!(r.stdout.is_empty());
    assert!(!out.join("scene.bin").exists());
    let all: Vec<Diagnostic> =
        serde_json::from_slice(&std::fs::read(out.join("diagnostics.json")).expect("the file"))
            .expect("diagnostics");
    let d = all.iter().find(|d| d.error).expect("an error");
    assert_eq!(d.code.as_deref(), Some("E0422"));
    let source = d.source.as_ref().expect("a place");
    assert_eq!(
        (source.file.as_str(), source.line, source.column),
        ("bad.datum", 3, 10)
    );
    // What `datum check` prints, without its colours.
    assert!(d.rendered.contains("E0422") && !d.rendered.contains('\u{1b}'));
}

#[test]
fn a_design_without_an_emit_is_empty_and_not_broken() {
    let s = show_source("fn main() { process fdm; }\n");
    assert!(s.summary.empty);
    assert!(s.scene.nodes.is_empty() && s.scene.faces.is_empty());
    let why = &s.summary.warnings[0];
    assert!(
        !why.error && why.message.contains("emits no deliverable"),
        "{why:?}"
    );
}

#[test]
fn the_parameter_panel_builds_one_part_with_its_values() {
    let dir = Dir::new("params");
    let path = dir.write(
        "bar.datum",
        "\
fn bar(length: Length = 20mm, width: Length = length / 2) -> Solid {
    require(length > 1mm);
    return box(length, width, 5mm);
}
fn main() { process fdm; emit bar(length: 99mm); }
",
    );
    let path = path.to_string_lossy().into_owned();
    // `fn main` says 99 mm; the panel builds the part itself, and `width` follows.
    let s = show(&path, &["--fn", "bar", "--set", "length=30mm"]);
    let b = s.scene.nodes[0].bbox.expect("a box");
    assert!(near(b.max[0], 30.0) && near(b.max[1], 15.0), "{b:?}");

    let out = dir.join("out").to_string_lossy().into_owned();
    let build = |more: &[&str]| {
        let mut args = vec!["__display-build", &path, "--out", &out, "--fn"];
        args.extend(more);
        let r = run(&args);
        (r.status.code(), text(&r.stderr))
    };
    // A value the part itself forbids is the design's error.
    let (code, err) = build(&["bar", "--set", "length=0.5mm"]);
    assert_eq!(code, Some(1), "{err}");

    // The panel checked the function and its pins before. What is wrong with them now is an
    // edit of the source, not a crash of ours.
    let rejected = |more: &[&str]| -> Diagnostic {
        let (code, err) = build(more);
        assert_eq!(code, Some(1), "{more:?}: {err}");
        let file = Path::new(&out).join("diagnostics.json");
        let mut all: Vec<Diagnostic> =
            serde_json::from_slice(&std::fs::read(file).expect("the file")).expect("diagnostics");
        assert_eq!(all.len(), 1, "{all:?}");
        all.remove(0)
    };
    let d = rejected(&["bar", "--set", "length=3kg"]);
    assert_eq!(d.code.as_deref(), Some("E0477"));
    assert_eq!(d.source.expect("the function").line, 1);
    let d = rejected(&["nobody"]);
    assert_eq!(d.code.as_deref(), Some("E0473"));
    // No line is to blame, so none is shown.
    assert!(
        d.source.is_none() && d.rendered.lines().count() == 1,
        "{}",
        d.rendered
    );
    let edited = std::fs::read_to_string(&path).expect("the source");
    dir.write(
        "bar.datum",
        &edited.replace("width: Length = length / 2", "solid: Solid"),
    );
    let d = rejected(&["bar"]);
    assert_eq!(d.code.as_deref(), Some("E0475"));
    assert_eq!(d.source.expect("the parameter").excerpt, "solid: Solid");
}

/// Which files make an answer old when they change: also an import that only holds numbers,
/// and a STEP file the compiler itself never opens. Listed however the build ends.
#[test]
fn a_build_lists_every_file_it_depends_on() {
    let dir = Dir::new("sources");
    let project = dir.join("project");
    for folder in ["main", "lib", "vendor", "other"] {
        std::fs::create_dir_all(project.join(folder)).expect("a folder");
    }
    let write = |name: &str, text: &str| std::fs::write(project.join(name), text).expect(name);
    std::fs::copy(
        example("vendor/cube.step"),
        project.join("vendor/cube.step"),
    )
    .expect("the cube");
    write("datum.toml", "");
    write(
        "lib/numbers.datum",
        "pub fn t() -> Length { return 5mm; }\n",
    );
    write("other/unused.datum", "fn unused() {}\n");
    write(
        "main/helper.datum",
        "fn plate() -> Solid { return box(9mm, 9mm, lib::t()); }\nimport \"../lib\";\n",
    );
    let main = "import_geometry cube \"../vendor/cube.step\";\n\
                fn main() { process fdm; emit plate(); emit cube; }\n";
    write("main/main.datum", main);
    // What a panel saved earlier, for a function that has another name by now.
    write(
        "main/plate.gen.datum",
        "// GENERATED by `datum configure` — do not edit by hand.\nimport \"../gone\";\n\
         fn old_configured() -> Solid { return gone::old(); }\n",
    );
    let design = project.join("main/main.datum");
    let sources = |more: &[&str], code: i32| -> Vec<String> {
        let out = dir.join("out");
        let _ = std::fs::remove_file(out.join("sources.json"));
        let mut args = vec!["__display-build", design.to_str().expect("UTF-8"), "--out"];
        args.push(out.to_str().expect("UTF-8"));
        args.extend(more);
        let r = run(&args);
        assert_eq!(r.status.code(), Some(code), "{}", text(&r.stderr));
        let files = std::fs::read(out.join("sources.json")).expect("sources.json");
        let files: Vec<PathBuf> = serde_json::from_slice(&files).expect("paths");
        let project = project.canonicalize().expect("the project");
        let short = |f: &PathBuf| {
            assert!(f.is_absolute(), "{}", f.display());
            let f = f.canonicalize().expect("a file that is there");
            let f = f.strip_prefix(&project).expect("a file of the project");
            f.display().to_string()
        };
        files.iter().map(short).collect()
    };
    let wrapper = project.join("main/plate.gen.datum");
    let panel = [
        "--wrapper",
        wrapper.to_str().expect("UTF-8"),
        "--fn",
        "plate",
    ];
    let compiled = [
        "lib/numbers.datum",
        "main/helper.datum",
        "main/main.datum",
        "vendor/cube.step",
    ];
    // The panel's own file is no part of the design and cannot break it.
    assert_eq!(sources(&panel, 0), compiled);
    std::fs::remove_file(&wrapper).expect("the wrapper");
    let all = [&["datum.toml"], &compiled[..]].concat();
    assert_eq!(sources(&[], 0), all);
    write("main/main.datum", &main.replace("plate()", "plate(1mm)"));
    assert_eq!(sources(&[], 1), all);
}

#[test]
fn two_processes_write_the_same_scene() {
    for design in ["gearbox", "panel_mount_nut.datum", "circular_pattern.datum"] {
        let bytes = || {
            let s = show(&example(design), &[]);
            std::fs::read(s.dir.join("scene.bin")).expect("scene.bin")
        };
        assert!(bytes() == bytes(), "{design}");
    }
}

/// The numbers of a report line after `key`.
fn numbers(report: &str, key: &str) -> Vec<f64> {
    let line = (report.lines())
        .find(|l| l.contains(key))
        .unwrap_or_else(|| panic!("`{key}` in:\n{report}"));
    let rest = &line[line.find(key).map_or(0, |i| i + key.len())..];
    rest.split(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-')))
        .filter_map(|t| t.replace("..", " ").trim_matches('.').parse().ok())
        .collect()
}

#[test]
fn queries_say_what_datum_inspect_says() {
    let dir = Dir::new("inspect");
    let path = dir.write("plate.datum", PLATE);
    let path = path.to_string_lossy().into_owned();
    let s = show(&path, &[]);
    let report = ok(&["inspect", &path, "--section", "z=2", "--section", "x=10"]);

    let m = s.measure(Target::Node { node: 0 }, None);
    let written = |v: Option<f64>| format!("{:.4}", v.expect("a value"));
    let first = report
        .lines()
        .find(|l| l.contains("volume"))
        .expect("a body");
    assert!(
        first.contains(&format!("volume {} mm³", written(m.volume))),
        "{first}"
    );
    assert!(
        first.contains(&format!("area {} mm²", written(m.area))),
        "{first}"
    );
    let b = m.bbox.expect("a box");
    let size: Vec<String> = (0..3)
        .map(|i| format!("{:.4}", b.max[i] - b.min[i]))
        .collect();
    assert!(
        report.contains(&format!("({})", size.join(" × "))),
        "{report}"
    );

    let section = |normal: [f64; 3], offset: f64| {
        let plane = SectionPlane { normal, offset };
        match s.ask(&[Query::Section { plane }]).pop() {
            Some(Ok(Answer::Section(o))) => o.curves,
            other => panic!("not a section: {other:?}"),
        }
    };
    // z = 2: the plate's four sides and the bore, with inspect's centre and radius.
    let curves = section([0.0, 0.0, 1.0], 2.0);
    assert!(curves.iter().all(|c| c.part == 0));
    let lines = curves
        .iter()
        .filter(|c| matches!(c.curve, Curve::Line { .. }));
    assert_eq!(lines.count(), 4);
    let circle = curves
        .iter()
        .find_map(|c| match c.curve {
            Curve::Circle {
                center,
                radius,
                full,
                ..
            } => Some((center, radius, full)),
            _ => None,
        })
        .expect("the bore");
    let arc = numbers(&report, "arc ");
    assert!(
        near(circle.0[0], arc[0]) && near(circle.0[1], arc[1]),
        "{circle:?} {arc:?}"
    );
    assert!(near(circle.0[2], 2.0) && circle.2, "{circle:?}");
    // The same plane the other way round cuts the same curves.
    assert_eq!(section([0.0, 0.0, -1.0], -2.0).len(), curves.len());
    // x = 10 through the bore's axis: two pieces of material, eight lines, as inspect says.
    let through = section([1.0, 0.0, 0.0], 10.0);
    assert!(
        report.contains(&format!("{} curves", through.len())),
        "{report}"
    );

    // A plane in no axis direction: through the bore's axis at 45 degrees.
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let tilted = section([h, -h, 0.0], 0.0);
    assert!(!tilted.is_empty());
    for p in tilted.iter().flat_map(|c| &c.points) {
        assert!((p[0] - p[1]).abs() < 1e-6, "{p:?} lies in the plane");
    }
    assert!(section([0.0, 0.0, 1.0], 50.0).is_empty());
}

#[test]
fn every_kind_of_body_has_the_size_datum_inspect_gives_it() {
    for design in [
        "shell_box",
        "sweep_pipe",
        "loft_transition",
        "fillet_box",
        "import_demo",
    ] {
        let path = example(&format!("{design}.datum"));
        let report = ok(&["inspect", &path]);
        let m = show(&path, &[]).measure(Target::Node { node: 0 }, None);
        let says = |key: &str, v: Option<f64>| {
            let v = v.unwrap_or_else(|| panic!("{design} has a {key}"));
            assert!(
                (numbers(&report, key)[0] - v).abs() < 2e-4,
                "{design}: {key} {v}\n{report}"
            );
        };
        says("volume ", m.volume);
        says("area ", m.area);
        let b = m.bbox.expect("a box");
        for (axis, key) in ["box x ", "  y ", "  z "].iter().enumerate() {
            let line = report
                .lines()
                .find(|l| l.contains("box x"))
                .expect("the box");
            let at = line.find(key).expect("the axis") + key.len();
            let (low, high) = line[at..].split_once("..").expect("a range");
            let high = high.split_whitespace().next().expect("its end");
            for (said, is) in [(low, b.min[axis]), (high, b.max[axis])] {
                let said: f64 = said.parse().expect("a number");
                assert!((said - is).abs() < 2e-4, "{design}: {key}{said} {is}");
            }
        }
    }
}

const TWO_BORES: &str = "\
fn main() { process fdm; emit plate(); }
fn plate() -> Solid {
    let z = datum_z();
    let body = box(40mm, 20mm, 5mm);
    let left = move(cylinder(6mm, 9mm, z), 10mm, 10mm, -2mm);
    let right = move(cylinder(4mm, 9mm, z), 30mm, 10mm, -2mm);
    let across = move(rotate(cylinder(2mm, 30mm, z), 1, 0, 0, 90deg), 20mm, 25mm, 2.5mm);
    return cut(cut(cut(body, left), right), across);
}
";

#[test]
fn a_measurement_fills_what_has_a_meaning() {
    let s = show_source(TWO_BORES);
    let plane_at = |axis: usize, sign: f64| {
        s.face(|f| matches!(f.surface, Surface::Plane { normal, .. } if near(normal[axis], sign)))
    };
    let bore = |r: f64| {
        s.face(|f| matches!(f.surface, Surface::Cylinder { radius, .. } if near(radius, r)))
    };
    let face = |face: u32| Target::Face { face };
    let some = |v: Option<f64>, want: f64| v.is_some_and(|v| near(v, want));

    let (top, bottom) = (plane_at(2, 1.0), plane_at(2, -1.0));
    let m = s.measure(face(top), Some(face(bottom)));
    assert!(
        some(m.plane_distance, 5.0) && some(m.distance, 5.0),
        "{m:?}"
    );
    assert!(some(m.angle_deg, 0.0) && m.axis_distance.is_none(), "{m:?}");

    let (left, right) = (bore(3.0), bore(2.0));
    let m = s.measure(face(left), Some(face(right)));
    assert!(
        some(m.axis_distance, 20.0) && some(m.distance, 15.0),
        "{m:?}"
    );
    let [a, b] = m.points.expect("where");
    assert!(near(a[0], 13.0) && near(b[0], 28.0), "{m:?}");
    assert!(
        all_near(m.delta.expect("the way"), [15.0, 0.0, b[2] - a[2]]),
        "{m:?}"
    );

    // The cross bore runs along Y: square to the others, so no axis distance.
    let m = s.measure(face(left), Some(face(bore(1.0))));
    assert!(
        some(m.angle_deg, 90.0) && m.axis_distance.is_none(),
        "{m:?}"
    );
    // A bore along Z and a side of the plate are parallel.
    let m = s.measure(face(left), Some(face(plane_at(0, -1.0))));
    assert!(
        some(m.axis_distance, 10.0) && some(m.angle_deg, 0.0),
        "{m:?}"
    );

    // One click selects the bore's node; it knows its diameter and its depth.
    let m = s.measure(
        Target::Node {
            node: s.node("left"),
        },
        None,
    );
    assert!(some(m.diameter, 6.0) && some(m.length, 5.0), "{m:?}");
    assert!(m.volume.is_none(), "a hole has no volume: {m:?}");
    // `body` is a step: what is left of it has an area, but is not a solid.
    let m = s.measure(
        Target::Node {
            node: s.node("body"),
        },
        None,
    );
    assert!(
        m.volume.is_none() && m.area.is_some_and(|a| a > 0.0),
        "{m:?}"
    );

    // An edge: the rim of the left bore.
    let rim = (s.scene.edges.iter().zip(0..))
        .find(|(e, _)| matches!(e.curve, Curve::Circle { radius, .. } if near(radius, 3.0)))
        .map(|(_, i)| i)
        .expect("a rim");
    let m = s.measure(Target::Edge { edge: rim }, None);
    assert!(
        some(m.diameter, 6.0) && some(m.length, 6.0 * std::f64::consts::PI),
        "{m:?}"
    );
    let m = s.measure(
        Target::Edge { edge: rim },
        Some(Target::Point {
            at: [10.0, 10.0, 99.0],
        }),
    );
    assert!(
        m.distance.is_some_and(|d| d > 90.0) && m.angle_deg.is_none(),
        "{m:?}"
    );
}

#[test]
fn a_question_that_cannot_be_answered_is_answered_so() {
    let s = show_source(PLATE);
    let point = |v: f64| Target::Point { at: [v, 0.0, 0.0] };
    let answers = s.ask(&[
        Query::Measure {
            a: Target::Face { face: 999 },
            b: None,
        },
        Query::Measure {
            a: Target::Node { node: 999 },
            b: Some(point(0.0)),
        },
        Query::Section {
            plane: SectionPlane {
                normal: [0.0; 3],
                offset: 1.0,
            },
        },
        // So far out that the kernel's search would not end.
        Query::Lookup {
            point: [1e300, 0.0, 0.0],
        },
        // The child is still there and well.
        Query::Measure {
            a: point(0.0),
            b: Some(point(7.0)),
        },
    ]);
    for a in &answers[..4] {
        assert!(matches!(a, Err(QueryError::Kernel { .. })), "{a:?}");
    }
    let Ok(Answer::Measure(m)) = &answers[4] else {
        panic!("{:?}", answers[4]);
    };
    assert!(m.distance.is_some_and(|d| near(d, 7.0)), "{m:?}");
}

#[test]
fn lookup_prints_the_part_the_step_and_the_line() {
    let dir = Dir::new("lookup");
    let path = dir.write("plate.datum", PLATE);
    let path = path.to_string_lossy().into_owned();
    let said = ok(&["lookup", &path, "--at", "13,10,2"]);
    for line in [
        "part     plate",
        "feature  bore (cylinder)",
        "source   plate.datum:7:16  move(cylinder(6mm, 9mm, z), 10mm, 10mm, -2mm)",
        "called   plate.datum:1:31  plate()",
        "surface  cylinder Ø6.0000 (hole)",
    ] {
        assert!(said.contains(line), "`{line}` in:\n{said}");
    }
    let json: serde_json::Value =
        serde_json::from_str(&ok(&["lookup", &path, "--at", "13,10,2", "--json"])).expect("JSON");
    assert_eq!(json["found"][0]["pick"]["path"][1]["name"], "bore");
    // A negative coordinate is a coordinate, not an option; the point is off the part.
    let off = ok(&["lookup", &path, "--at", "-1,5,2"]);
    assert!(
        off.contains("distance 1.0000 mm, to (0.0000, 5.0000, 2.0000)"),
        "{off}"
    );
    let inside = ok(&["lookup", &path, "--at", "20,10,2"]);
    assert!(inside.contains("in the material of `plate`"), "{inside}");

    for (args, code) in [
        (["lookup", &path, "--at", "1,2"], 2),
        (["lookup", "no-such.datum", "--at", "1,2,3"], 2),
    ] {
        assert_eq!(run(&args).status.code(), Some(code), "{args:?}");
    }
    let empty = dir.write("empty.datum", "fn main() { process fdm; }\n");
    let r = run(&["lookup", &empty.to_string_lossy(), "--at", "0,0,0"]);
    assert_eq!(r.status.code(), Some(1));
    assert!(r.stdout.is_empty() && text(&r.stderr).contains("emits nothing"));
}

/// An RGB PNG as this compiler writes it: no interlace, filter 0 on every row.
fn pixels(path: &Path) -> (usize, usize, Vec<[u8; 3]>) {
    use std::io::Read;
    let bytes = std::fs::read(path).expect("the picture");
    let word = |i: usize| u32::from_be_bytes(bytes[i..i + 4].try_into().expect("4 bytes")) as usize;
    assert_eq!(&bytes[1..4], b"PNG");
    let (w, h) = (word(16), word(20));
    let mut at = 8;
    let mut data = Vec::new();
    while at < bytes.len() {
        let n = word(at);
        if &bytes[at + 4..at + 8] == b"IDAT" {
            data.extend_from_slice(&bytes[at + 8..at + 8 + n]);
        }
        at += n + 12;
    }
    let mut raw = Vec::new();
    flate2::read::ZlibDecoder::new(data.as_slice())
        .read_to_end(&mut raw)
        .expect("a zlib stream");
    let rows = raw.chunks(1 + 3 * w);
    let out: Vec<[u8; 3]> = rows
        .flat_map(|row| row[1..].chunks(3).map(|p| [p[0], p[1], p[2]]))
        .collect();
    assert_eq!(out.len(), w * h);
    (w, h, out)
}

fn rgb(hex: &str) -> [u8; 3] {
    let n = u32::from_str_radix(&hex[1..], 16).expect("a hex colour");
    [(n >> 16) as u8, (n >> 8) as u8, n as u8]
}

#[test]
fn the_legend_says_what_every_colour_is() {
    let dir = Dir::new("colours");
    let (png, legend) = (dir.join("x.png"), dir.join("x.json"));
    let said = ok(&[
        "draw",
        &example("bolted_assembly"),
        "--color-by",
        "part",
        "-o",
        &png.to_string_lossy(),
        "--legend",
        &legend.to_string_lossy(),
    ]);
    assert!(said.contains("OK: wrote"), "{said}");
    let legend: Legend =
        serde_json::from_slice(&std::fs::read(&legend).expect("the legend")).expect("a legend");
    assert!(!legend.ambiguous);
    let (w, _, picture) = pixels(&png);
    for e in &legend.entries {
        let seen = picture.iter().filter(|p| **p == rgb(&e.hex)).count() as u64;
        assert_eq!(seen, e.pixels, "{} ({})", e.name, e.color);
    }
    // Besides the legend's colours there is only the background and the black lines.
    let known: Vec<[u8; 3]> = (legend.entries.iter().map(|e| rgb(&e.hex)))
        .chain([rgb(&legend.background), [0, 0, 0]])
        .collect();
    assert!(picture.iter().all(|p| known.contains(p)));
    // A plane beside the design shows nothing of it, and says so.
    let r = run(&[
        "draw",
        &example("bolted_assembly"),
        "--color-by",
        "part",
        "-o",
        &png.to_string_lossy(),
        "--section",
        "x=500",
    ]);
    assert_eq!(r.status.code(), Some(1));
    assert!(text(&r.stderr).contains("E0484"));
    // In the front view the cover `b` lies above the base `a`.
    let front = legend
        .views
        .iter()
        .find(|v| v.name == "front")
        .expect("a view");
    let first_row = |name: &str| {
        let e = legend.entries.iter().find(|e| e.name == name).expect(name);
        (0..front.height as usize)
            .find(|r| {
                let start = (front.y as usize + r) * w + front.x as usize;
                picture[start..start + front.width as usize].contains(&rgb(&e.hex))
            })
            .expect("it is in the view")
    };
    assert!(first_row("b") < first_row("a"));
}

#[test]
fn colours_used_twice_are_said_to_be() {
    let dir = Dir::new("many");
    let path = dir.write(
        "pegs.datum",
        "\
fn main() {
    process fdm;
    let pegs = [move(box(4mm, 4mm, 4mm), 8mm * i, 0mm, 0mm) for i in 0..20];
    emit union(..pegs);
}
",
    );
    let s = show(&path.to_string_lossy(), &[]);
    let spec = RenderSpec {
        width: 400,
        height: 300,
        cameras: vec![datum_view_proto::CameraSpec::Named {
            name: datum_view_proto::NamedView::Front,
            fit: Vec::new(),
        }],
        color_by: ColorBy::Part,
        section: None,
        hidden: vec![s.node("pegs 7")],
    };
    let (png, legend) = (s.dir.join("p.png"), s.dir.join("p.json"));
    let mut child = datum(&[
        "__display-render",
        &s.dir.0.to_string_lossy(),
        "--out",
        &png.to_string_lossy(),
        "--legend",
        &legend.to_string_lossy(),
    ])
    .stdin(Stdio::piped())
    .stdout(Stdio::piped())
    .spawn()
    .expect("start the render child");
    let stdin = child.stdin.take().expect("its stdin");
    serde_json::to_writer(stdin, &spec).expect("ask");
    let out = child.wait_with_output().expect("the render child ends");
    assert!(out.status.success() && out.stdout.is_empty());
    let legend: Legend =
        serde_json::from_slice(&std::fs::read(&legend).expect("the legend")).expect("a legend");
    assert_eq!(legend.entries.len(), 19);
    assert_eq!(legend.not_visible, ["pegs 7"]);
    assert!(legend.ambiguous);
    for e in &legend.entries {
        let same: Vec<&str> = (legend.entries.iter())
            .filter(|o| o.hex == e.hex && o.name != e.name)
            .map(|o| o.name.as_str())
            .collect();
        assert_eq!(e.same_color_as.len(), same.len(), "{e:?}");
        assert!(same
            .iter()
            .all(|n| e.same_color_as.iter().any(|p| p.ends_with(n))));
    }
}

/// The viewer works out points of lines, circles and simple surfaces itself, so that they are
/// exact while the pointer moves. The kernel must say the same of every edge and face, however
/// the part stands, whoever made it.
#[test]
fn the_viewers_points_are_the_kernels() {
    use datum_view_proto::{PointOn, PointRule};
    use exact::{solve, Solved};
    use math::{along, cross, dot, length, sub, unit, wide};

    let turned = "fn main() {\n    process fdm;\n    \
        let base = fillet(box(30.0mm, 20.0mm, 12.0mm), 2.0mm);\n    \
        let hole = move(cone(8.0mm, 5.0mm, 30.0mm, datum_z()), 15.0mm, 10.0mm, -4.0mm);\n    \
        let ball = move(sphere(9.0mm), 4.0mm, 10.0mm, 12.0mm);\n    \
        let rod = rotate(cylinder(6.0mm, 40.0mm, datum_z()), 0, 1, 0, 90deg);\n    \
        let part = cut(cut(cut(base, hole), ball), move(rod, -5.0mm, 6.0mm, 5.0mm));\n    \
        emit move(rotate(part, 3, -5, 8, 25deg), 2000.0mm, -700.0mm, 350.0mm);\n}\n";
    let dir = Dir::new("bought");
    let cube = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/vendor/widget.step");
    std::fs::copy(cube, dir.0.join("bought.step")).expect("the bought part");
    let bought = dir.write(
        "design.datum",
        "import_geometry bought \"bought.step\";\nfn main() {\n    process fdm;\n    \
         let bore = cylinder(5.0mm, 60.0mm, datum_z());\n    \
         emit rotate(cut(bought, bore), 1, 2, 3, 40deg);\n}\n",
    );
    for shown in [show_source(turned), show(&bought.to_string_lossy(), &[])] {
        let scene = &shown.scene;
        let mut asked: Vec<PointOn> = Vec::new();
        let normal = unit([0.35, -0.8, 0.48]).expect("a direction");
        let mut about = |on: Target, near: [f64; 3], edge: Option<&Curve>| {
            let plane = SectionPlane {
                normal,
                offset: dot(normal, near),
            };
            let from = along(near, [3.0, 4.0, -2.0], 1.0);
            let mut rules = vec![
                PointRule::Nearest,
                PointRule::OnPlane { plane },
                PointRule::Foot { from },
            ];
            match edge {
                None => rules.push(PointRule::FootOnPlane { from, plane }),
                // A whole circle has no middle.
                Some(Curve::Circle { full: true, .. }) => {}
                Some(_) => rules.push(PointRule::Middle),
            }
            asked.extend(rules.into_iter().map(|rule| PointOn { on, rule, near }));
        };
        for (e, i) in scene.edges.iter().zip(0..) {
            for k in (0..e.count.saturating_sub(1)).step_by(7) {
                let at = (e.points + k) as usize;
                let [a, b] = [at, at + 1].map(|i| wide(scene.mesh.edge_points[i]));
                let near = along(a, sub(b, a), 0.4);
                about(Target::Edge { edge: i }, near, Some(&e.curve));
            }
        }
        for (t, f) in (scene.mesh.triangles.iter().zip(&scene.mesh.triangle_face)).step_by(23) {
            let [a, b, c] = t.map(|v| wide(scene.mesh.positions[v as usize]));
            let near = along(along(a, sub(b, a), 0.3), sub(c, a), 0.3);
            about(Target::Face { face: *f }, near, None);
        }
        // Of the feet of perpendiculars the one near the pointer is meant, so it is asked for near
        // that, as far off as the mesh is.
        for p in &mut asked {
            let foot = matches!(
                p.rule,
                PointRule::Foot { .. } | PointRule::FootOnPlane { .. }
            );
            if let (true, Solved::At(at)) = (foot, solve(scene, p)) {
                p.near = along(at, [0.02, -0.03, 0.01], 1.0);
            }
        }
        let queries: Vec<Query> = asked.iter().map(|p| Query::Point(*p)).collect();
        let (mut same, mut free, mut beside) = (0, 0, 0);
        for (p, answer) in asked.iter().zip(shown.ask(&queries)) {
            match (solve(scene, p), answer) {
                (Solved::At(mine), Ok(Answer::Point { at })) => {
                    let d = length(sub(mine, at));
                    // The surface goes on beyond the face, and there the viewer's foot is. The
                    // kernel stays on the face and finds another one, if there is any.
                    if matches!(p.rule, PointRule::Foot { .. }) && length(sub(at, p.near)) > 0.1 {
                        beside += 1;
                        continue;
                    }
                    assert!(d < 1e-6, "{p:?}: {d:.2e} apart, {mine:?} and {at:?}");
                    same += 1;
                }
                (Solved::Ask, _) => free += 1,
                // The kernel also looks whether the foot is on the face; the viewer sees that.
                (Solved::At(_), Err(_)) if matches!(p.on, Target::Face { .. }) => beside += 1,
                (Solved::Nowhere, Err(_)) => {}
                (mine, kernel) => panic!("{p:?}: {mine:?} but {kernel:?}"),
            }
        }
        assert!(same > 40 && beside < same, "{same} {free} {beside}");
        // An arc of a circle goes counter-clockwise about its axis, from its first end.
        for (e, ends) in scene.edges.iter().zip(&scene.mesh.edge_ends) {
            if let Curve::Circle {
                center,
                axis,
                radius,
                full: false,
            } = &e.curve
            {
                let [a, b] = ends.map(|p| sub(p, *center));
                let turn = dot(cross(a, b), *axis).atan2(dot(a, b));
                let turn = turn.rem_euclid(std::f64::consts::TAU);
                assert!((turn - e.length / radius).abs() < 1e-6);
            }
        }
    }
}
