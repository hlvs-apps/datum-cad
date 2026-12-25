//! The viewer's child processes and their two command-line faces, `datum lookup` and `datum
//! draw --color-by`: what a design looks like as a scene, what the exact queries answer about
//! it, and what the pictures' colours mean. Requires the default `occt` feature.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};

use datum_render::{camera, exact, math, model, plane, render, section};
use datum_view_proto::{
    decode_scene, Answer, Body, ChainStep, ChunkId, ColorBy, Curve, Diagnostic, Early, Explosion,
    Found, Measurement, NodeRole, Pieces, Placement, Query, QueryError, Scene, SectionPlane,
    Surface, Target, Units,
};

// The files the child processes exchange with their parent, as the server compiles them.
#[allow(dead_code)]
#[path = "../src/display/protocol.rs"]
mod protocol;
use protocol::{Ask, Legend, RenderSpec, Reply, Summary};
#[cfg(unix)]
mod external_step;

// The points the viewer finds in the browser, to hold against the kernel's.
#[allow(dead_code)]
#[path = "../../datum-view/src/viewport/border.rs"]
mod border;
#[allow(dead_code)]
#[path = "../../datum-view/src/viewport/pick.rs"]
mod pick;
#[allow(dead_code)]
#[path = "../../datum-view/src/viewport/snap.rs"]
mod snap;

/// As in `viewport/mod.rs`, for `pick.rs`.
#[allow(dead_code)]
pub struct Hit {
    pub face: u32,
    pub node: u32,
    pub point: [f64; 3],
    pub snap: Snap,
    pub cut: bool,
}

#[allow(dead_code)]
pub enum Snap {
    Corner([f64; 3]),
    Edge(u32),
    Face(u32),
}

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

/// A body that is built, but that no mesh can follow: so far from the origin there is one number every 0.125 mm.
const TOO_FAR: &str = "move(cylinder(20mm, 5mm, datum_z()), 1000000000000000mm, 0mm, 0mm)";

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
        // At the same time: the answers to many questions fill the pipe.
        let out = std::thread::scope(|s| {
            s.spawn(move || {
                for (query, i) in queries.iter().zip(100..) {
                    let ask = Ask {
                        request: i,
                        query: query.clone(),
                    };
                    let line = serde_json::to_string(&ask).expect("a question");
                    writeln!(stdin, "{line}").expect("ask");
                }
            });
            child.wait_with_output().expect("the query child ends")
        });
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

    /// `ask` for thousands of questions, by several children.
    fn ask_many(&self, queries: &[Query]) -> Vec<Result<Answer, QueryError>> {
        let lanes = std::thread::available_parallelism().map_or(1, |n| n.get());
        let share = queries.len().div_ceil(lanes).max(200);
        std::thread::scope(|s| {
            let all: Vec<_> = (queries.chunks(share))
                .map(|some| s.spawn(|| self.ask(some)))
                .collect();
            let answers = all.into_iter().flat_map(|a| a.join().expect("answers"));
            answers.collect()
        })
    }

    /// With the volume of a node also where that takes longer, as the viewer asks for it.
    fn measure(&self, a: Target, b: Option<Target>) -> Measurement {
        let mut asked = vec![Query::Measure { a, b }];
        if let (Target::Node { node }, None) = (a, b) {
            asked.push(Query::Volume { node });
        }
        let said: Vec<Measurement> = (self.ask(&asked).into_iter())
            .map(|said| match said {
                Ok(Answer::Measure(m)) => m,
                other => panic!("not a measurement: {other:?}"),
            })
            .collect();
        match &said[..] {
            [at_once, m] if !at_once.volume_open => assert_eq!(at_once, m),
            _ => {}
        }
        said.last().expect("an answer").clone()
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

// Value: protects=the size of a node is what its solids hold together, as `datum verify` counts a
// `volume`: what the members of a `union` or the solids of one part share is there once, the parts of
// an `assembly` keep their own; fails_when=the solids are added up (issue #69: 2000 mm³ for the two
// boxes below), an assembly loses what its parts share, or one bound stands for a volume that is
// known only between two; why_new=every other node measured here holds solids that are apart;
// seam=the real build and query children; no_claim=curved solids (datum-occt discharge.rs)
#[test]
fn what_the_solids_of_a_part_share_is_measured_once() {
    let of = |parts: &str| {
        let s = show_source(&format!(
            "fn main() {{
                 let a = box(10mm, 10mm, 10mm);
                 let b = move(box(10mm, 10mm, 10mm), 5mm, 0mm, 0mm);
                 let c = move(box(10mm, 10mm, 10mm), 2mm, 0mm, 5mm);
                 let all = {parts};
                 emit all;
             }}"
        ));
        s.check();
        let whole = s.measure(Target::Node { node: 0 }, None);
        (s, whole)
    };
    let holds = |m: &Measurement, volume: f64| {
        let told = m.volume.is_some_and(|v| (v - volume).abs() < 1e-3);
        assert!(told && m.volume_between.is_none(), "{volume}: {m:?}");
    };
    let (s, whole) = of("union(a, b)");
    holds(&whole, 1500.0);
    // Each of them is a part of its own in the tree, and has its own size.
    for name in ["a", "b"] {
        let node = s.node(name);
        holds(&s.measure(Target::Node { node }, None), 1000.0);
    }
    // One part of two solids, and that part in an assembly.
    holds(&of("move(union(a, b), 0mm, 0mm, 3mm)").1, 1500.0);
    holds(&of("assembly(a, b)").1, 2000.0);
    holds(&of("assembly(union(a, b), c)").1, 2500.0);
    // Three in one place.
    let three = of("union(a, b, c)").1;
    let [low, high] = three.volume_between.expect("two bounds");
    assert!(
        three.volume.is_none() && low < 2050.0 && 2050.0 < high,
        "{three:?}"
    );
}

// Value: protects=a click on a part is answered at once: where its solids may overlap the volume is left
// open, is measured when it is asked for, and then known; a mesh whose faces point inwards has no
// volume, and not 0; fails_when=the area waits for what the solids share (11 s to minutes with
// printed threads), the same volume is measured for every question, or solids that are apart cost a
// second question; why_new=the test above asks for the volumes; seam=the real build and query
// children; no_claim=how long the kernel takes
#[test]
fn a_volume_that_takes_longer_is_left_open() {
    let ask = |s: &Shown, queries: &[Query]| -> Vec<Measurement> {
        let said = s.ask(queries).into_iter().map(|m| match m {
            Ok(Answer::Measure(m)) => m,
            other => panic!("{other:?}"),
        });
        said.collect()
    };
    let a = Target::Node { node: 0 };
    let (size, volume) = (Query::Measure { a, b: None }, Query::Volume { node: 0 });
    let two = |second: &str| {
        show_source(&format!(
            "fn main() {{ let u = move(union(box(10mm, 10mm, 10mm), {second}), 0mm, 0mm, 3mm); emit u; }}"
        ))
    };
    let s = two("move(box(10mm, 10mm, 10mm), 5mm, 0mm, 0mm)");
    let [open, whole, known] = &ask(&s, &[size.clone(), volume.clone(), size.clone()])[..] else {
        panic!("three answers");
    };
    assert!(open.volume_open && open.volume.is_none() && open.volume_between.is_none());
    assert_eq!((open.area, open.bbox), (whole.area, whole.bbox));
    assert!(open.area.is_some() && open.bbox.is_some());
    assert!(near(whole.volume.expect("a volume"), 1500.0), "{whole:?}");
    assert_eq!(known, whole);

    let apart = two("move(box(10mm, 10mm, 10mm), 12mm, 0mm, 0mm)");
    let at_once = &ask(&apart, std::slice::from_ref(&size))[0];
    assert!(near(at_once.volume.expect("a volume"), 2000.0));

    // A cube of 10 mm as a mesh, once with its faces outwards and once inwards.
    let dir = Dir::new("inwards");
    for (name, outwards) in [("out", true), ("in", false)] {
        dir.write(&format!("{name}.stl"), &cube_mesh(outwards));
        let source = format!("import_geometry c \"{name}.stl\";\nfn main() {{ emit c; }}");
        let path = dir.write(&format!("{name}.datum"), &source);
        let s = show(&path.to_string_lossy(), &[]);
        let said = ask(&s, &[size.clone(), volume.clone()]);
        assert!(said[0].volume_open, "{said:?}");
        let m = &said[1];
        assert!(!m.volume_open && m.volume_between.is_none(), "{m:?}");
        match outwards {
            true => assert!(near(m.volume.expect("a volume"), 1000.0), "{m:?}"),
            false => assert_eq!(m.volume, None),
        }
    }
    // The mesh beside a solid it reaches into, and the one that faces inwards beside one that is larger.
    for (name, solid, held) in [
        ("out", "box(10mm, 10mm, 5mm)", Some(1000.0)),
        ("in", "move(box(20mm, 10mm, 10mm), 11mm, 0mm, 0mm)", None),
    ] {
        let source = format!(
            "import_geometry c \"{name}.stl\";
            fn main() {{ let u = move(union({solid}, c), 0mm, 0mm, 3mm); emit u; }}"
        );
        let path = dir.write(&format!("{name}_beside.datum"), &source);
        let said = ask(
            &show(&path.to_string_lossy(), &[]),
            &[size.clone(), volume.clone()],
        );
        assert!(said[0].volume_open && !said[1].volume_open, "{said:?}");
        assert_eq!(said[1].volume.is_some(), held.is_some(), "{said:?}");
        assert!(said[1].volume.zip(held).is_none_or(|(v, w)| near(v, w)));
        assert_eq!(said[1].volume_between, None);
    }
}

/// A cube of 10 mm as the text of an STL file.
fn cube_mesh(outwards: bool) -> String {
    let mut out = "solid cube\n".to_string();
    for axis in 0..3 {
        for far in [0.0, 10.0] {
            let corner = |a: f64, b: f64| {
                let mut p = [0.0; 3];
                (p[axis], p[(axis + 1) % 3], p[(axis + 2) % 3]) = (far, a, b);
                format!("vertex {} {} {}\n", p[0], p[1], p[2])
            };
            let mut square = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
            if (far > 0.0) != outwards {
                square.reverse();
            }
            for [a, b, c] in [[0, 1, 2], [0, 2, 3]] {
                let [a, b, c] = [square[a], square[b], square[c]].map(|(a, b)| corner(a, b));
                out += &format!("facet normal 0 0 0\nouter loop\n{a}{b}{c}endloop\nendfacet\n");
            }
        }
    }
    out + "endsolid cube\n"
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
fn every_purchased_emit_is_shown_as_itself() {
    let s = show_source(
        "\
fn bearing() -> StandardPart { return ball_bearing(608); }
fn screw() -> StandardPart { return cap_screw(M8, 20); }
fn main() {
    process fdm;
    emit bearing();
    emit screw();
    let unused = plain_washer(M8);
}
",
    );
    s.check();
    let shown: Vec<(&str, u32, f64)> = (s.scene.nodes.iter())
        .map(|n| {
            let b = n.bbox.expect("its box");
            let line = n.source.as_ref().expect("its line").line;
            (n.kind.as_str(), line, (b.max[0] - b.min[0]).round())
        })
        .collect();
    assert_eq!(shown, [("608", 1, 22.0), ("M8x20", 2, 13.0)]);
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

    let bad = TOO_FAR;
    let s = show_source(&format!(
        "fn main() {{ process fdm; emit box(9mm, 9mm, 9mm); emit {bad}; }}\n"
    ));
    assert_eq!(s.summary.faces, 6);
    let why = s.summary.warnings.last().expect("why it is missing");
    assert!(why.message.contains("`move` cannot be shown"), "{why:?}");
    assert_eq!(why.code.as_deref(), Some("E0471"));
    assert_eq!(why.source.as_ref().map(|s| s.excerpt.as_str()), Some(bad));
}

/// The numbers of a group are the whole group's or none: what could not be shown is in none of
/// its faces.
#[test]
fn a_group_that_lacks_something_is_not_measured_as_if_it_were_whole() {
    let refused = |s: &Shown, a: &str, b: Option<&str>| -> String {
        let node = |name: &str| Target::Node { node: s.node(name) };
        let (a, b) = (node(a), b.map(node));
        match s.ask(&[Query::Measure { a, b }]).remove(0) {
            Err(QueryError::Kernel { why }) => why,
            other => panic!("{other:?}"),
        }
    };
    let dir = Dir::new("lacking");
    let path = dir.write(
        "lacking.datum",
        &format!(
            "\
fn pair() -> Solid {{
    let post = box(9mm, 9mm, 9mm);
    let bad = {TOO_FAR};
    return union(post, bad);
}}
fn main() {{ process fdm; emit pair(); let cube = box(1mm, 1mm, 1mm); emit cube; }}
"
        ),
    );
    let path = path.to_string_lossy().into_owned();
    let s = show(&path, &[]);
    for other in [None, Some("post"), Some("cube")] {
        let why = refused(&s, "pair", other);
        assert!(why.contains("`pair`") && why.contains("`bad`"), "{why}");
    }
    let why = refused(&s, "cube", Some("bad"));
    assert!(why.starts_with("`bad` was built but"), "{why}");
    // What is whole is measured as ever.
    let post = Target::Node {
        node: s.node("post"),
    };
    let size = s.measure(post, None);
    assert!(size.volume.is_some_and(|v| near(v, 729.0)), "{size:?}");

    // A picture is without it too.
    let (png, legend) = (dir.join("p.png"), dir.join("p.json"));
    let [png, legend] = [png, legend].map(|p| p.to_string_lossy().into_owned());
    ok(&[
        "draw",
        &path,
        "--color-by",
        "part",
        "-o",
        &png,
        "--legend",
        &legend,
    ]);
    let legend: Legend =
        serde_json::from_slice(&std::fs::read(&legend).expect("the legend")).expect("a legend");
    assert_eq!(legend.not_visible, ["bad"]);

    // The bolts have nothing to sit on, so the machine is shown without them.
    let source = std::fs::read_to_string(example("glued_assembly.datum")).expect("the example");
    let s = show_source(
        &source
            .replace("cap_screw(M2, 6))", "cap_screw(M2, 6), plain_washer(M2))")
            .replace("2.4mm, 4.0mm", "6mm, 4.0mm"),
    );
    let machine = s.scene.nodes[0].name.clone();
    let why = refused(&s, &machine, None);
    assert!(why.contains("bolts, nuts and springs"), "{why}");
    let part = (s.scene.nodes.iter().zip(0u32..))
        .find(|(n, _)| n.role == NodeRole::Part)
        .map(|(_, node)| Target::Node { node })
        .expect("a part");
    assert!(s.measure(part, None).volume.is_some());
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
    // A value the part itself forbids is the design's error, with the code of `datum check`.
    let d = rejected(&["bar", "--set", "length=0.5mm"]);
    assert_eq!(d.code.as_deref(), Some("E0402"));
    assert_eq!(d.source.expect("the require").line, 2);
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
        &format!("{edited}fn bought() -> StandardPart {{ return cap_screw(M8, 20); }}\n"),
    );
    let d = rejected(&["bought"]);
    assert_eq!(d.code.as_deref(), Some("E0400"));
    dir.write(
        "bar.datum",
        &edited.replace("width: Length = length / 2", "solid: Solid"),
    );
    let d = rejected(&["bar"]);
    assert_eq!(d.code.as_deref(), Some("E0475"));
    assert_eq!(d.source.expect("the parameter").excerpt, "solid: Solid");
}

/// The diagnostics of a display build that is rejected.
fn refused(design: &str, more: &[&str]) -> Vec<Diagnostic> {
    let dir = Dir::new("refused");
    let out = dir.0.to_string_lossy().into_owned();
    let r = run(&[&["__display-build", design, "--out", &out], more].concat());
    assert_eq!(r.status.code(), Some(1), "{more:?}: {}", text(&r.stderr));
    let file = std::fs::read(dir.join("diagnostics.json")).expect("the file");
    let mut all: Vec<Diagnostic> = serde_json::from_slice(&file).expect("diagnostics");
    all.retain(|d| d.error);
    all
}

/// A design in two folders: `fn main` passes one number, the module's context holds others.
fn shelf(dir: &Dir) -> String {
    for folder in ["lib", "main"] {
        std::fs::create_dir_all(dir.join(folder)).expect("a folder");
    }
    dir.write(
        "lib/shelf.datum",
        "\
pub struct Cfg { t: Length, bore: Length }
pub fn cfg(t: Length = 3.0mm, bore: Length = t + 2mm) -> Cfg {
    require(t > 1mm);
    return Cfg { t: t, bore: bore };
}
context c: Cfg = cfg();
pub fn shelf(w: Length) -> Solid {
    let board = fillet(box(w, 30mm, c.t), 0.5mm);
    return cut(board, move(cylinder(c.bore, 20mm, datum_z()), 15mm, 15mm, -5mm));
}
",
    );
    dir.write(
        "main/main.datum",
        "import \"../lib\";\nfn main() { process fdm; emit lib::shelf(40.0mm); }\n",
    );
    dir.join("main").to_string_lossy().into_owned()
}

// Value: protects=what the viewer shows for a tried value is what the edited source gives, to
// the byte, and the files it depends on are those on disk; fails_when=a value reaches the build
// another way than the source does, or the build of tried values lists other files.
#[test]
fn a_tried_value_builds_what_the_edited_source_builds() {
    let dir = Dir::new("tried");
    let design = shelf(&dir);
    let build = |more: &[&str]| {
        let shown = show(&design, more);
        let sources = std::fs::read(shown.dir.join("sources.json")).expect("sources.json");
        (shown.scene.clone(), sources)
    };
    let names = ["lib/shelf.datum", "main/main.datum"];
    let written = names.map(|name| std::fs::read_to_string(dir.join(name)).expect(name));
    let (plain, on_disk) = build(&[]);
    let set = ["--set", "c.t=4.5mm", "--set", "lib::shelf.w=52.5mm"];
    let (mut tried, read) = build(&set);
    assert!(tried != plain);
    assert_eq!(text(&read), text(&on_disk));
    for (name, before) in names.iter().zip(&written) {
        let now = std::fs::read_to_string(dir.join(name)).expect(name);
        assert_eq!(now, *before, "{name} is not touched");
    }

    // The edit is as long as what it replaces, so every place in the scene is the same too.
    // Only the lines it quotes are those on disk.
    dir.write(names[0], &written[0].replace("3.0mm", "4.5mm"));
    dir.write(names[1], &written[1].replace("40.0mm", "52.5mm"));
    let (edited, _) = build(&[]);
    let nodes = |scene: &Scene| serde_json::to_string(&scene.nodes).expect("the nodes");
    let (old, new) = ("lib::shelf(40.0mm)", "lib::shelf(52.5mm)");
    let quoted = nodes(&tried);
    assert!(quoted.contains(old) && !quoted.contains(new));
    assert_eq!(quoted.replace(old, new), nodes(&edited));
    // The rest, the names of the bodies' geometry included, which are made of its bytes.
    tried.nodes = edited.nodes.clone();
    assert!(tried == edited);
}

// Value: protects=a value the design forbids is the design's own error at its own line, and one
// that fits nothing is E0477 at the number it was meant for; fails_when=a bad value is dropped
// without a word, hides the next one, or points at a place that is not on disk.
#[test]
fn a_tried_value_that_does_not_fit_is_an_error_in_the_source() {
    let dir = Dir::new("misfit");
    let design = shelf(&dir);
    let place = |d: &Diagnostic| {
        let s = d.source.as_ref().expect("a place");
        (s.file.clone(), s.line, s.excerpt.clone())
    };

    let all = refused(&design, &["--set", "c.t=0.5mm"]);
    assert_eq!(all.len(), 1, "{all:?}");
    assert_eq!(all[0].code.as_deref(), Some("E0402"));
    let (file, line, _) = place(&all[0]);
    assert_eq!((file.as_str(), line), ("../lib/shelf.datum", 3));

    let sets = ["c.t=3kg", "c.gone=1mm", "lib::shelf.w", "lib::shelf.w=x"];
    let sets: Vec<&str> = sets.iter().flat_map(|set| ["--set", set]).collect();
    let all = refused(&design, &sets);
    assert!(
        all.iter().all(|d| d.code.as_deref() == Some("E0477")),
        "{all:?}"
    );
    let about = |what: &str| {
        let found = all.iter().find(|d| d.message.contains(what));
        found.unwrap_or_else(|| panic!("`{what}` in {all:?}"))
    };
    let shelf = |line, text: &str| ("../lib/shelf.datum".to_string(), line, text.to_string());
    assert_eq!(place(about("`c.t` is a Length")), shelf(2, "3.0mm"));
    assert_eq!(place(about("`x` is not a number")).2, "40.0mm");
    assert!(about("no parameter `c.gone`").source.is_none());
    assert!(about("must be `name=value`").source.is_none());
    assert_eq!(all.len(), 4);

    // A design that does not load says why, not that it has no such parameter.
    dir.write("main/main.datum", "import \"../gone\";\nfn main() {}\n");
    let all = refused(&design, &["--set", "c.t=4mm"]);
    assert_eq!(all[0].code.as_deref(), Some("E0381"), "{all:?}");
}

/// Which files make an answer old when they change: also an import that only holds numbers, a
/// font, and a STEP file the compiler itself never opens. Listed however the build ends.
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
    let font = |name: &str| {
        let fonts =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../datum-core/tests/fixtures/fonts");
        std::fs::copy(fonts.join(name), project.join("vendor/brand.ttf")).expect("the font");
    };
    font("NotoSans-subset.ttf");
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
                import_font brand \"../vendor/brand.ttf\";\n\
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
        let sources = std::fs::read(out.join("sources.json")).expect("sources.json");
        let sources: serde_json::Value = serde_json::from_slice(&sources).expect("sources");
        let project = project.canonicalize().expect("the project");
        let short = |f: &serde_json::Value| {
            let f = Path::new(f["path"].as_str().expect("a path"));
            assert!(f.is_absolute(), "{}", f.display());
            let f = f.canonicalize().expect("a file that is there");
            let f = f.strip_prefix(&project).expect("a file of the project");
            f.display().to_string()
        };
        let all = |key: &str| sources[key].as_array().expect("a list").clone();
        assert!(all("files").iter().all(|f| f["stamp"].is_object()));
        let folders: Vec<String> = all("folders").iter().map(short).collect();
        assert_eq!(folders, ["lib", "main"]);
        all("files").iter().map(short).collect()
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
        "vendor/brand.ttf",
        "vendor/cube.step",
    ];
    // The panel's own file is no part of the design and cannot break it.
    assert_eq!(sources(&panel, 0), compiled);
    std::fs::remove_file(&wrapper).expect("the wrapper");
    let all = [&["datum.toml"], &compiled[..]].concat();
    assert_eq!(sources(&[], 0), all);
    write("main/main.datum", &main.replace("plate()", "plate(1mm)"));
    assert_eq!(sources(&[], 1), all);
    // A font that cannot be used ends the build before the project file is read.
    write("main/main.datum", main);
    write("vendor/brand.ttf", "no font");
    assert_eq!(sources(&[], 1), compiled);
}

// Value: protects=a font that the loader refused for its size is not read for the list of sources
// either; fails_when=its content is hashed, which has no end for a large enough file; why_new=the
// other files are of a size that somebody accepted; seam=Source::unread; no_claim=when it counts as
// changed (serve/tests/builds.rs)
#[test]
fn a_font_that_was_refused_is_not_read_again() {
    let dir = Dir::new("refused-font");
    let huge = std::fs::File::create(dir.join("huge.ttf")).expect("a file");
    huge.set_len(17 << 20).expect("a large file");
    let design = dir.write(
        "main.datum",
        "import_font brand \"huge.ttf\";\nfn main() { process fdm; emit box(1mm, 1mm, 1mm); }\n",
    );
    let out = dir.join("out");
    let design = design.to_string_lossy().into_owned();
    let r = run(&["__display-build", &design, "--out", &out.to_string_lossy()]);
    assert_eq!(r.status.code(), Some(1), "{}", text(&r.stderr));
    let sources = std::fs::read(out.join("sources.json")).expect("sources.json");
    let sources: serde_json::Value = serde_json::from_slice(&sources).expect("sources");
    let files = sources["files"].as_array().expect("a list");
    let font = files
        .iter()
        .find(|f| f["path"].to_string().contains("huge.ttf"));
    let font = font.expect("the font is a source");
    assert_eq!(font["stamp"]["size"], 17 << 20);
    assert!(font["content"].is_null(), "{font}");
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

// Value: protects=a display build that finds its meshes in the cache writes the scene it wrote
// without them, and after an edit meshes only what the edit changed; fails_when=a kept mesh differs
// from a new one in the scene, or a part that was only moved is meshed again;
// why_new=every display build meshed everything; seam=display/build.rs add_bodies,
// OcctBackend::display_meshes; no_claim=how long a build takes
#[test]
fn a_build_meshes_only_what_an_edit_changed() {
    let dir = Dir::new("kept");
    let source = |base: &str| {
        format!(
            "struct Bore {{ d: Length, fit: FitClass }}
             fn plate(h: Length) -> Solid {{
                 let body = bore_hole(cylinder(40mm, h, datum_z()), 8mm, datum_z());
                 provide(body.inner, Bore {{ d: 8mm, fit: H12 }});
                 provide(body.left, Bore {{ d: 8mm, fit: H12 }});
                 return body;
             }}
             fn stack(base: Length) -> Part {{
                 let a = plate(base);
                 let b = plate(6mm);
                 bolt(a.inner, b.inner, cap_screw(M8, 40));
                 bolt(a.left, b.left, cap_screw(M8, 40));
                 return assembly(a, b);
             }}
             fn main() {{ process fdm; emit stack({base}); }}"
        )
    };
    let build = |base: &str, cache: &Path| {
        let design = dir.write("design.datum", &source(base));
        let out = dir.join("out");
        let args = ["__display-build", &design.to_string_lossy(), "--out"];
        let done = datum(&args)
            .arg(&out)
            .env("DATUM_GEOM_CACHE", cache)
            .env("DATUM_ASSEMBLY_PROFILE", "1")
            .output()
            .expect("run datum");
        let said = text(&done.stderr);
        assert_eq!(done.status.code(), Some(0), "{said}");
        let counts = numbers(&said, "mesh every body (");
        let scene = std::fs::read(out.join("scene.bin")).expect("scene.bin");
        (scene, counts[0], counts[1])
    };
    let kept = dir.join("cache");
    // Two plates and a screw that is there twice.
    let (first, made, found) = build("5mm", &kept);
    assert_eq!((made, found), (3.0, 0.0));
    assert_eq!(build("5mm", &kept), (first.clone(), 0.0, 3.0));
    // A thicker base lifts the other plate and the screws.
    let (thicker, made, found) = build("5.3mm", &kept);
    assert_eq!((made, found), (1.0, 2.0));
    let (anew, made, _) = build("5.3mm", &dir.join("other"));
    assert!(thicker == anew && made == 3.0, "{made} meshes made");
    assert!(thicker != first);
    assert!(build("5mm", &kept).0 == first);
}

// Value: protects=a part that an edit only moves or turns is sent as a new place and nothing else,
// and stands there with the right boxes; fails_when=the shape is taken where the body stands (each
// of the three is then a chunk of its own, and every edit makes new ones), a box is left in the
// part's own frame or turned with it, or a quarter turn is not told as one;
// why_new=bodies were meshed where they stood; seam=display/build.rs Meshed, Packing::add;
// no_claim=what the server does with it (serve/tests), points and distances on such bodies
// (the_viewers_points_are_the_kernels, what_random_views_catch_is_where_the_kernel_says)
#[test]
fn a_part_that_only_moved_is_the_same_chunk_in_another_place() {
    let build = |h: f64, tilt: f64| {
        let shown = show_source(&stand(h, tilt));
        let file = std::fs::read(shown.dir.join("scene.bin")).expect("scene.bin");
        let chunks = Pieces::of_file(&file).expect("a scene file").chunks.len();
        let body = |name: &str| {
            let node = shown.node(name);
            let found = shown.scene.bodies.iter().find(|b| b.node == node);
            found.expect("a body").clone()
        };
        let bodies = ["foot", "upright", "sideways", "odd"].map(body);
        (shown, chunks, bodies)
    };
    let (shown, chunks, [foot, upright, sideways, odd]) = build(6.0, 25.0);
    // The table, the foot, and one arm for all three.
    assert_eq!(chunks, 3);
    assert_eq!((upright.chunk, sideways.chunk), (odd.chunk, odd.chunk));
    let straight = [&foot, &upright, &sideways, &odd].map(|b| b.placement.keeps_boxes());
    assert_eq!(straight, [true, true, true, false]);

    // The box of a face is as tight around its triangles as those are fine.
    let scene = &shown.scene;
    let mut around = vec![[[f64::MAX; 3], [f64::MIN; 3]]; scene.faces.len()];
    for (t, f) in scene.mesh.triangles.iter().zip(&scene.mesh.triangle_face) {
        let [min, max] = &mut around[*f as usize];
        for p in t.map(|v| scene.mesh.positions[v as usize].map(f64::from)) {
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }
    }
    for (f, [min, max]) in scene.faces.iter().zip(&around) {
        for k in 0..3 {
            let beside = [min[k] - f.bbox.min[k], f.bbox.max[k] - max[k]];
            assert!(
                beside.iter().all(|d| (-1e-4..0.06).contains(d)),
                "{f:?}: {min:?} {max:?}"
            );
        }
    }
    // The kernel measures the shapes where the assembly put them.
    for name in ["upright", "sideways", "odd"] {
        let m = shown.measure(
            Target::Node {
                node: shown.node(name),
            },
            Some(Target::Node {
                node: shown.node("foot"),
            }),
        );
        assert!(m.distance.is_some_and(|d| near(d, 0.0)), "{name}: {m:?}");
    }

    let (_, chunks, after) = build(6.5, 31.0);
    assert_eq!(chunks, 3);
    assert_ne!(after[0].chunk, foot.chunk);
    for (now, before) in after[1..].iter().zip([&upright, &sideways, &odd]) {
        assert_eq!(now.chunk, before.chunk);
        assert_ne!(now.placement, before.placement);
    }
}

/// With `--early` every body is there on its own as soon as it is finished, and the scene is the
/// same to the last byte.
// Value: protects=a changed part can be shown while the rest is built; fails_when=a body is not
// told of, is another one than in the scene, or telling changes what is built.
#[test]
fn finished_bodies_are_told_of_before_the_scene() {
    let design = example("gearbox");
    let plain = show(&design, &[]);
    let dir = Dir::new("early");
    let out = dir.0.to_string_lossy().into_owned();
    let said = ok(&["__display-build", &design, "--out", &out, "--early"]);
    let file = std::fs::read(dir.join("scene.bin")).expect("scene.bin");
    assert!(file == std::fs::read(plain.dir.join("scene.bin")).expect("scene.bin"));

    let mut told: Vec<(String, ChunkId, Placement)> = (said.lines())
        .map(|line| serde_json::from_str::<Early>(line).expect("an early body"))
        .map(|body| (body.part, body.chunk, body.placement))
        .collect();
    let part = |b: &Body| {
        let name = plain.scene.nodes[b.node as usize].name.clone();
        (name, b.chunk, b.placement)
    };
    let mut bodies: Vec<_> = plain.scene.bodies.iter().map(part).collect();
    for list in [&mut told, &mut bodies] {
        list.sort_by_key(|(name, chunk, at)| (name.clone(), *chunk, at.shift.map(f64::to_bits)));
    }
    assert!(bodies.len() > 1);
    assert_eq!(told, bodies);
    let pieces = Pieces::of_file(&file).expect("a scene file");
    for (_, chunk, _) in told {
        let alone = std::fs::read(dir.join(&format!("{chunk}.chunk"))).expect("its chunk");
        assert_eq!(alone, pieces.chunks[&chunk]);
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
    // It narrows along its axis, for which the kernel has a negative angle.
    let taper = "fn main() { process fdm; emit cone(8mm, 3mm, 12mm, datum_z()); }\n";
    let taper = dir.write("taper.datum", taper);
    let said = ok(&["lookup", &taper.to_string_lossy(), "--at", "2.75,0,6"]);
    assert!(said.contains("cone, half angle 11.7683°"), "{said}");

    // A recursion: most of a long way there is left out, and that is said.
    let deep = dir.write(
        "deep.datum",
        "fn deep(k: Count) -> Solid {\n    if k == 0 { return box(9mm, 9mm, 9mm); }\n    \
         return deep(k - 1);\n}\nfn main() { process fdm; emit deep(99); }\n",
    );
    let said = ok(&["lookup", &deep.to_string_lossy(), "--at", "3,3,9"]);
    assert!(said.contains("\n           … 68 more steps\n"), "{said}");
    assert_eq!(said.matches("called ").count(), 32, "{said}");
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

/// The same bytes from two processes, in every format, and what they say.
#[test]
fn an_exploded_sheet_is_the_same_twice() {
    let dir = Dir::new("sheet");
    let of = |by: &'static str, name: String| {
        let path = dir.join(&name);
        let said = run(&[
            "draw",
            &example("sub_assembly.datum"),
            by,
            "-o",
            &path.to_string_lossy(),
        ]);
        assert_eq!(said.status.code(), Some(0), "{}", text(&said.stderr));
        let said = text(&said.stdout);
        assert!(said.starts_with("OK: wrote"), "{said}");
        (said, std::fs::read(path).expect("the sheet"))
    };
    std::thread::scope(|s| {
        for ext in ["svg", "pdf", "png"] {
            let twice = [0, 1].map(|i| s.spawn(move || of("--exploded", format!("{i}.{ext}"))));
            let [a, b] = twice.map(|t| t.join().expect("a sheet"));
            assert!(a.1 == b.1, "{ext}");
            assert!(a.0.contains("7 bodies, 2 different parts"), "{}", a.0);
            if ext == "svg" {
                let svg = text(&a.1);
                for part in ["data-view=\"EXPLODED\"", "data-balloon=\"2\"", "<circle"] {
                    assert!(svg.contains(part), "{part}");
                }
                assert!(svg.contains(">cap screw ISO 4762 M8x40<"), "{svg}");
                let (_, parts) = of("--exploded=parts", "parts.svg".to_string());
                assert!(parts == a.1);
                let (said, groups) = of("--exploded=groups", "groups.svg".to_string());
                assert!(groups != a.1);
                assert!(said.contains("3 different parts"), "{said}");
            }
        }
    });
}

/// The kernel takes minutes for the lines of a large machine: they are not drawn again for every
/// gap that is tried.
#[test]
fn an_exploded_sheet_is_projected_once() {
    let dir = Dir::new("sheet-once");
    // Its nut is hidden behind the tub with the first gap.
    let gland = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/hardware/gland_in_a_lid.datum"
    );
    let sheet = dir.join("sheet.svg");
    let said = datum(&["draw", gland, "--exploded", "-o", &sheet.to_string_lossy()])
        .env("DATUM_ASSEMBLY_PROFILE", "1")
        .output()
        .expect("run datum");
    assert_eq!(said.status.code(), Some(0), "{}", text(&said.stderr));
    let times = text(&said.stderr);
    assert_eq!(times.matches("hidden lines").count(), 1, "{times}");
}

// Value: protects=a design without a mounting order still gets its sheet, which says in its title
// that it is not proven; stderr says why; fails_when=the command stops at the missing order, or
// its sheet looks like one that was proven; why_new=no test drew such a design with the command;
// seam=none; no_claim=how its parts are laid out.
#[test]
fn a_design_without_an_order_has_a_sheet_that_says_so() {
    let dir = Dir::new("sheet-unproven");
    let sheet = dir.join("sheet.svg");
    let said = run(&[
        "draw",
        &example("infer_bayonet_assembly.datum"),
        "--exploded",
        "-o",
        &sheet.to_string_lossy(),
    ]);
    let why = text(&said.stderr);
    assert_eq!(said.status.code(), Some(0), "{why}");
    assert!(
        why.contains("note: the ways out are not proven: datum found no order"),
        "{why}"
    );
    let svg = std::fs::read_to_string(sheet).expect("the sheet");
    assert!(svg.contains("not proven: no mounting order found"), "{svg}");
}

/// The kernel reads an imported file for the picture, and minutes later once more for the order.
#[cfg(unix)]
#[test]
fn a_sheet_of_a_file_that_changed_meanwhile_is_not_written() {
    let dir = Dir::new("sheet-changed");
    let (main, part) = (dir.join("main.stp"), dir.join("extpart.stp"));
    let assembly = external_step::assembly_step("document_file");
    std::fs::write(&main, &assembly).expect("the assembly");
    let design = dir.write(
        "design.datum",
        "import_geometry g \"main.stp#asm\";\n\
         fn main() { process fdm; emit union(g, move(box(5mm, 5mm, 5mm), 40mm, 0mm, 0mm)); }\n",
    );
    let design = design.to_string_lossy();
    let sheet = dir.join("sheet.svg");
    let draw = || {
        run(&[
            "draw",
            &design,
            "--exploded",
            "-o",
            &sheet.to_string_lossy(),
        ])
    };
    external_step::write_part(&dir.join(""), 10);
    let small = std::fs::read(&part).expect("the part");
    let said = draw();
    assert_eq!(said.status.code(), Some(0), "{}", text(&said.stderr));
    std::fs::remove_file(&sheet).expect("the sheet");

    external_step::write_part(&dir.join(""), 30);
    let real = dir.join("real.stp");
    std::fs::rename(&part, &real).expect("the longer part");
    // The kernel waits at the component until somebody writes it: the picture gets the short one.
    let pipe = Command::new("mkfifo").arg(&part).status().expect("mkfifo");
    assert!(pipe.success());
    let swap = std::thread::spawn(move || {
        let mut pipe = std::fs::File::options()
            .write(true)
            .open(&part)
            .expect("a reader");
        std::fs::rename(&real, &part).expect("the longer part");
        pipe.write_all(&small).expect("the short part");
    });
    let said = draw();
    swap.join().expect("the kernel has read the pipe");
    let why = text(&said.stderr);
    assert_eq!(said.status.code(), Some(3), "{why}");
    assert!(why.contains("changed while"), "{why}");
    assert!(!sheet.exists());

    // `ă.stp` in ISO 8859-2, which datum cannot read: it cannot watch that file either.
    std::fs::rename(dir.join("extpart.stp"), dir.join("ă.stp")).expect("the part");
    let assembly = assembly.replace("extpart.stp", r"\PB\\S\c.stp");
    std::fs::write(&main, assembly).expect("the assembly");
    let said = draw();
    let why = text(&said.stderr);
    assert_eq!(said.status.code(), Some(3), "{why}");
    assert!(why.contains("`main.stp` names"), "{why}");
    assert!(!sheet.exists());
}

#[test]
fn what_cannot_be_pulled_apart_writes_nothing() {
    let dir = Dir::new("no-sheet");
    let write = |name: &str, text: &str| dir.write(name, text).to_string_lossy().into_owned();
    let two = write(
        "two.datum",
        "\
fn main() {
    process fdm;
    emit box(10mm, 10mm, 5mm);
    emit box(10mm, 10mm, 6mm);
}
",
    );
    let screw = write(
        "screw.datum",
        "\
fn screw() -> StandardPart { return cap_screw(M8, 20); }
fn main() { process fdm; emit screw(); }
",
    );
    let broken = write("broken.datum", "fn main() { process fdm; emit nothing; }\n");
    let out = dir.join("out.svg").to_string_lossy().into_owned();
    let stack = example("bolted_assembly");
    let single = example("bushing.datum");
    let cases: &[(&[&str], i32, &str)] = &[
        (&[&stack, "--exploded", "--section", "x=0"], 2, "--section"),
        (&[&stack, "--exploded", "--color"], 2, "--color"),
        (
            &[&stack, "--exploded", "--color-by", "part"],
            2,
            "--color-by",
        ),
        (&[&stack, "--exploded=halves"], 2, "halves"),
        (
            &[&stack, "--exploded=groups"],
            2,
            "has no groups to move apart",
        ),
        (&[&stack, "--exploded", "--legend", "x.json"], 2, "--legend"),
        (&[&two, "--exploded"], 2, "2 `emit`s"),
        (&["missing.datum", "--exploded"], 2, "cannot read"),
        (&[&single, "--exploded"], 1, "E0785"),
        (&[&screw, "--exploded"], 1, "E0785"),
        (&[&broken, "--exploded"], 1, "rejected"),
    ];
    for (args, code, why) in cases {
        let args = [&["draw", "-o", &out], *args].concat();
        let r = run(&args);
        let said = text(&r.stderr);
        assert_eq!(r.status.code(), Some(*code), "{args:?}: {said}");
        assert!(said.contains(why), "{args:?}: {said}");
        assert!(!Path::new(&out).exists(), "{args:?}");
    }
    // The place in the source that emits the one part.
    let said = text(&run(&["draw", "-o", &out, &single, "--exploded"]).stderr);
    assert!(said.contains("bushing.datum:"), "{said}");
    let r = run(&[
        "draw",
        "-o",
        &dir.join("x.jpg").to_string_lossy(),
        &stack,
        "--exploded",
    ]);
    assert_eq!(r.status.code(), Some(2));
    assert!(text(&r.stderr).contains(".svg, .pdf, or .png"));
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

    let dir = Dir::new("bought");
    let bought = bought(&dir);
    for shown in [
        show_source(TURNED),
        show_source(&stand(6.0, 25.0)),
        show(&bought.to_string_lossy(), &[]),
    ] {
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
        for (t, f) in (scene.mesh.triangles.iter().zip(&scene.mesh.triangle_face)).step_by(11) {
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
        let mut elsewhere = Vec::new();
        for (p, answer) in asked.iter().zip(shown.ask(&queries)) {
            match (solve(scene, p), answer) {
                (Solved::At(mine), Ok(Answer::Point { at })) => {
                    let d = length(sub(mine, at));
                    // The surface goes on beyond the face, and there the viewer's foot is. The
                    // kernel stays on the face and finds another one, if there is any.
                    let foot = matches!(
                        p.rule,
                        PointRule::Foot { .. } | PointRule::FootOnPlane { .. }
                    );
                    if foot && length(sub(at, p.near)) > 0.1 {
                        // (A perpendicular in space may be another one on the face too: the walk
                        // of the kernel does not always stay with the nearest.)
                        if matches!(p.rule, PointRule::FootOnPlane { .. }) {
                            elsewhere.push((*p, mine));
                        }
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
        for (p, foot) in elsewhere {
            let off = shown.measure(p.on, Some(Target::Point { at: foot }));
            let off = off.distance.expect("a distance");
            assert!(off > 1e-3, "{p:?}: {foot:?} is on it");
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

// ---- random views --------------------------------------------------------------------------

/// Numbers that look random and are the same every time (splitmix64).
struct Dice(u64);

impl Dice {
    /// From 0 to 1.
    fn share(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn below(&mut self, n: usize) -> usize {
        ((self.share() * n as f64) as usize).min(n - 1)
    }

    fn direction(&mut self) -> [f64; 3] {
        loop {
            let v = [0; 3].map(|_| 2.0 * self.share() - 1.0);
            if math::length(v) <= 1.0 {
                if let Some(u) = math::unit(v) {
                    return u;
                }
            }
        }
    }
}

/// What the viewer caught somewhere, the plane of the cut there, and how far (mm) it is beside the
/// line of sight.
type Caught = (snap::Caught, Option<SectionPlane>, f64);

/// What is caught in `views` random views of a scene: from near and far, cut and whole, with and
/// without a point to begin at.
fn caught_at_random(scene: &Scene, views: usize) -> Vec<Caught> {
    use datum_view_proto::{NamedView, SnapKind};
    use math::{along, cross, dot, length, lerp, plane_axes, sub, wide};
    const SIZE: [f64; 2] = [1200.0, 800.0];
    let kinds = [
        SnapKind::End,
        SnapKind::Intersection,
        SnapKind::Mid,
        SnapKind::Quad,
        SnapKind::Center,
        SnapKind::Perpendicular,
        SnapKind::Tangent,
        SnapKind::Edge,
    ];
    let model = model::Model::new(std::sync::Arc::new(scene.clone()));
    let mut dice = Dice(7);
    let mut out = Vec::new();
    let mut before = None;
    for _ in 0..views {
        // A face, not a triangle: else it is all threads and fillets.
        let face = loop {
            let f = dice.below(scene.faces.len()) as u32;
            if !model.face_triangles(f).is_empty() {
                break f;
            }
        };
        let on_it = |dice: &mut Dice| {
            let t = model.face_triangles(face);
            let [a, b, c] = model.corners(t.start + dice.below(t.len()) as u32);
            let (s, t) = (dice.share(), dice.share());
            lerp(lerp(a, b, s), c, t)
        };
        let edges = model.edges_of(face);
        let target = on_it(&mut dice);
        let from = dice.direction();
        let around = model.face_box[face as usize].diagonal().max(0.1);
        let view = camera::View {
            target,
            height: 0.2 * around * (20.0_f64).powf(dice.share()),
            perspective: dice.share() < 0.5,
            ..Default::default()
        }
        .looking_from(from);
        let axis = match &scene.faces[face as usize].surface {
            Surface::Cylinder { axis, .. } | Surface::Cone { axis, .. } => Some(*axis),
            _ => None,
        };
        let cut = (dice.share() < 0.5).then(|| {
            let k = dice.below(3);
            let mut normal = match axis.filter(|_| dice.share() < 0.6) {
                Some(axis) => axis,
                None if dice.share() < 0.6 => {
                    std::array::from_fn(|i| if i == k { 1.0 } else { 0.0 })
                }
                None => dice.direction(),
            };
            if dot(normal, from) < 0.0 {
                normal = normal.map(|x| 0.0 - x);
            }
            // Through what one looks at, or a little beside it.
            let beside = 0.6 * around * (dice.share() - 0.5) * f64::from(dice.below(2) as u32);
            SectionPlane {
                normal,
                offset: dot(normal, target) + 1e-3 + beside,
            }
        });
        let shown = model::Shown::new(&model, &Default::default(), cut.as_ref());
        let section = section::Section::new(&model, &shown);
        let picker = pick::Picker {
            model: &model,
            shown: &shown,
            section: section.as_ref(),
            view: &view,
            size: SIZE,
        };
        for _ in 0..8 {
            // Near something that can be caught: the round border of the face or of its cut, any
            // border, or just anywhere on it.
            let edge = (!edges.is_empty()).then(|| edges[dice.below(edges.len())]);
            let circle = match &cut {
                Some(cut) if dice.share() < 0.7 => {
                    exact::cut_circle(&scene.faces[face as usize].surface, cut)
                }
                _ => edge.and_then(|e| exact::circle_of(scene, e)),
            };
            let mut start = match dice.below(3) {
                0 => before,
                1 => Some(on_it(&mut dice)),
                _ => Some(along(target, dice.direction(), around * dice.share())),
            };
            let near = match (circle, edge) {
                (Some(c), _) if dice.share() < 0.6 => {
                    let (u, v) = plane_axes(c.axis);
                    let [rim, beside] = [c.radius, 2.5 * c.radius].map(|far| {
                        let (s, w) = (std::f64::consts::TAU * dice.share()).sin_cos();
                        along(along(c.center, u, far * w), v, far * s)
                    });
                    // From the plane of the circle, or there would be no tangents.
                    start = Some(beside);
                    let there = [vec![rim], c.quadrants(), c.tangents(beside)].concat();
                    there[dice.below(there.len())]
                }
                (_, Some(e)) if dice.share() < 0.5 && scene.edges[e as usize].count > 1 => {
                    let e = &scene.edges[e as usize];
                    let at = e.points as usize + dice.below(e.count as usize - 1);
                    let [a, b] = [at, at + 1].map(|i| wide(scene.mesh.edge_points[i]));
                    lerp(a, b, dice.share())
                }
                _ => on_it(&mut dice),
            };
            let aim = snap::Aim {
                snaps: match dice.share() < 0.4 {
                    true => snap::Snaps::of(&kinds),
                    false => snap::Snaps::of(&[kinds[dice.below(kinds.len())]]),
                },
                from: start,
                line: None,
                plane: plane::Plane::of_view(NamedView::Top, [0.0; 3]).expect("a plane"),
            };
            let mut look = |at: Option<[f64; 2]>| {
                let found = at.map(|at| picker.spot(at, &aim, snap::Keys::default()));
                let spot = found
                    .and_then(|f| f.spot)
                    .filter(|s| s.caught.face.is_some());
                if let (Some(s), Some(at)) = (spot, at) {
                    before = Some(s.at);
                    let ray = view.ray(at, SIZE);
                    let d = sub(s.at, ray.origin);
                    out.push((s.caught, cut, length(cross(d, ray.dir))));
                }
                found.and_then(|f| f.foot)
            };
            let foot = look(view.project(near, SIZE));
            // The foot that is shown from afar is one, too.
            look(foot.and_then(|f| view.project(f, SIZE)));
        }
    }
    out
}

/// A filleted block with a cone, a ball and a rod cut out of it, far out and askew.
const TURNED: &str = "fn main() {\n    process fdm;\n    \
    let base = fillet(box(30.0mm, 20.0mm, 12.0mm), 2.0mm);\n    \
    let hole = move(cone(8.0mm, 5.0mm, 30.0mm, datum_z()), 15.0mm, 10.0mm, -4.0mm);\n    \
    let ball = move(sphere(9.0mm), 4.0mm, 10.0mm, 12.0mm);\n    \
    let rod = rotate(cylinder(6.0mm, 40.0mm, datum_z()), 0, 1, 0, 90deg);\n    \
    let part = cut(cut(cut(base, hole), ball), move(rod, -5.0mm, 6.0mm, 5.0mm));\n    \
    emit move(rotate(part, 3, -5, 8, 25deg), 2000.0mm, -700.0mm, 350.0mm);\n}\n";

/// One part three times on a base of `h` mm, by its mates: upside down, on its side, and at `tilt`
/// degrees.
fn stand(h: f64, tilt: f64) -> String {
    format!(
        "struct Seat {{ d: Length }}
fn mark(tilt: Angle, x: Length, y: Length, z: Length) -> Solid {{
    return move(rotate(cylinder(4mm, 0.2mm, datum_z()), 0, 1, 0, tilt), x, y, z);
}}
fn base(h: Length, tilt: Angle) -> Solid {{
    let bore = move(cylinder(6mm, 30mm, datum_z()), 30mm, 15mm, -5mm);
    let body = cut(box(60mm, 30mm, h), bore);
    provide(body.low, Seat {{ d: 4mm }}, mark(0deg, 10mm, 15mm, h));
    provide(body.side, Seat {{ d: 4mm }}, mark(90deg, 60mm, 15mm, h / 2));
    provide(body.odd, Seat {{ d: 4mm }}, mark(tilt, 45mm, 15mm, h));
    return body;
}}
fn arm() -> Solid {{
    let tip = move(cone(8mm, 3mm, 9mm, datum_z()), 6mm, 4mm, 20mm);
    let across = move(rotate(cylinder(5mm, 20mm, datum_z()), 1, 0, 0, 90deg), 6mm, 14mm, 9mm);
    let body = cut(fuse(box(12mm, 8mm, 20mm), tip), across);
    let under = rotate(cylinder(4mm, 0.2mm, datum_z()), 1, 0, 0, 180deg);
    provide(body.foot, Seat {{ d: 4mm }}, move(under, 6mm, 4mm, 0mm));
    return body;
}}
fn stand(h: Length, tilt: Angle) -> Part {{
    let foot = base(h, tilt);
    let upright = arm();
    let sideways = arm();
    let odd = arm();
    glue(foot.low, upright.foot);
    glue(foot.side, sideways.foot);
    glue(foot.odd, odd.foot);
    return assembly(foot, upright, sideways, odd);
}}
fn main() {{ process fdm; emit stand({h}mm, {tilt}deg); }}
"
    )
}

/// A bought part with a bore through it.
fn bought(dir: &Dir) -> PathBuf {
    let cube = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/vendor/widget.step");
    std::fs::copy(cube, dir.join("bought.step")).expect("the bought part");
    dir.write(
        "bought.datum",
        "import_geometry bought \"bought.step\";\nfn main() {\n    process fdm;\n    \
         let bore = cylinder(5.0mm, 60.0mm, datum_z());\n    \
         emit rotate(cut(bought, bore), 1, 2, 3, 40deg);\n}\n",
    )
}

/// Whatever the pointer catches, the kernel says that it is there: on the edge or the face, and
/// not where only the surface goes on. For more views, and other designs:
///
/// ```sh
/// DATUM_SNAP_VIEWS=5000 DATUM_SNAP_DESIGNS=a.datum:b.datum \
///     cargo test --release -p datum-cli --test cli_display random_views -- --nocapture
/// ```
#[test]
fn what_random_views_catch_is_where_the_kernel_says() {
    use datum_view_proto::SnapKind;
    use std::collections::BTreeMap;
    let views = std::env::var("DATUM_SNAP_VIEWS").map_or(100, |n| n.parse().expect("a number"));
    let dir = Dir::new("random");
    let designs: Vec<String> = match std::env::var("DATUM_SNAP_DESIGNS") {
        Ok(list) => list.split(':').map(str::to_owned).collect(),
        Err(_) => vec![
            example("gearbox/main.datum"),
            example("bayonet_mount.datum"),
            dir.write("turned.datum", TURNED)
                .to_string_lossy()
                .into_owned(),
            dir.write("stand.datum", &stand(6.0, 25.0))
                .to_string_lossy()
                .into_owned(),
            bought(&dir).to_string_lossy().into_owned(),
        ],
    };
    let mut wrong = Vec::new();
    for design in &designs {
        let shown = show(design, &[]);
        let scene = &shown.scene;
        let caught = caught_at_random(scene, views);
        // First the points only the kernel knows.
        let open: Vec<usize> = (0..caught.len()).filter(|i| caught[*i].0.asks).collect();
        let questions: Vec<Query> = (open.iter())
            .map(|i| match caught[*i].0.find {
                Some(snap::Find::On(on)) => Query::Point(on),
                other => panic!("{other:?} cannot be asked"),
            })
            .collect();
        let mut at: Vec<Option<[f64; 3]>> = caught.iter().map(|c| Some(c.0.at)).collect();
        for (i, answer) in open.iter().zip(shown.ask_many(&questions)) {
            at[*i] = match answer {
                Ok(Answer::Point { at }) => Some(at),
                _ => None,
            };
        }
        // Then how far each is from what it is said to be on.
        let known: Vec<(usize, [f64; 3])> = (0..caught.len())
            .filter_map(|i| Some((i, at[i]?)))
            .collect();
        let questions: Vec<Query> = (known.iter())
            .map(|(i, at)| Query::Measure {
                a: Target::Point { at: *at },
                b: Some(match (caught[*i].0.edge, caught[*i].0.face) {
                    (Some(edge), _) => Target::Edge { edge },
                    (_, face) => Target::Face {
                        face: face.expect("a face"),
                    },
                }),
            })
            .collect();
        let mut counts: BTreeMap<SnapKind, [usize; 4]> = BTreeMap::new();
        for ((c, ..), at) in caught.iter().zip(&at) {
            let n = counts.entry(c.snap).or_default();
            n[0] += 1;
            n[1] += usize::from(c.asks);
            n[2] += usize::from(at.is_none());
        }
        for ((i, at), answer) in known.iter().zip(shown.ask_many(&questions)) {
            let (c, cut, beside) = &caught[*i];
            let Ok(Answer::Measure(Measurement {
                distance: Some(d), ..
            })) = answer
            else {
                panic!("{c:?}: {answer:?}");
            };
            let off = match (c.snap, c.edge, c.face) {
                // It lies on no face.
                (SnapKind::Cut, ..) => 0.0,
                // The middle of a circle is as far from it as it is wide.
                (SnapKind::Center, Some(edge), _) => {
                    let circle = exact::circle_of(scene, edge).expect("a circle");
                    (d - circle.radius).abs()
                }
                (SnapKind::Center, None, Some(face)) => {
                    let face = &scene.faces[face as usize].surface;
                    let circle = cut.as_ref().and_then(|c| exact::cut_circle(face, c));
                    let off = d - circle.expect("a circle").radius;
                    match face {
                        Surface::Cylinder { .. } => off.abs(),
                        // Somewhere else the wall may be nearer.
                        _ => off.max(0.0),
                    }
                }
                _ => d,
            };
            // Nothing is caught that the cut took away, but for the middle of half a circle. The mesh
            // is cut, so as far as that is off. The foot on a free curve can be a good way from where
            // the mesh has it, and so behind the cut.
            let cut = cut.filter(|_| c.snap != SnapKind::Center && !c.asks);
            let gone = cut.map_or(0.0, |p| math::dot(p.normal, *at) - p.offset);
            // Where no point was near, it is right under the pointer.
            let here = !matches!(c.snap, SnapKind::Face | SnapKind::Cut) || *beside < 0.3;
            if off > 1e-4 || gone > 0.06 || !here {
                counts.entry(c.snap).or_default()[3] += 1;
                wrong.push((
                    off,
                    format!(
                        "{design}: {off:.1e} mm off, {gone:.1e} gone, {beside:.1e} beside: {c:?}"
                    ),
                ));
            }
        }
        let (faces, edges) = (scene.faces.len(), scene.edges.len());
        println!("{design}: {faces} faces, {edges} edges");
        for (kind, [all, asked, refused, wrong]) in counts {
            println!("  {kind:?}: {all}, {asked} asked, {refused} refused, {wrong} wrong");
        }
    }
    wrong.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (_, w) in wrong.iter().take(40) {
        println!("{w}");
    }
    assert!(wrong.is_empty(), "{} points are not there", wrong.len());
}

/// The ways of an assembly in words: body, what it goes onto, and which way it comes off.
fn ways(shown: &Shown, assembly: usize) -> Vec<String> {
    let name = |n: u32| shown.scene.nodes[n as usize].name.as_str();
    let direction = |out: [f64; 3]| {
        let k = (0..3).find(|k| out[*k].abs() > 1.0 - 1e-9);
        let sign = |k: usize| if out[k] > 0.0 { "+" } else { "-" };
        k.map_or(format!("{out:.2?}"), |k| {
            sign(k).to_string() + ["x", "y", "z"][k]
        })
    };
    let ways = shown.scene.assemblies[assembly].ways.iter();
    ways.map(|w| {
        assert!(
            !w.checked && w.first == [0.0; 3],
            "read off the connectors only"
        );
        let onto = w.onto.map_or("-", name);
        let out = w.out.map_or("-".into(), direction);
        format!("{} | {onto} | {out}", name(w.node))
    })
    .collect()
}

#[test]
fn the_scene_says_which_way_every_body_comes_off() {
    // The bolts of the bracket belong to it, and are in before the cover goes over them.
    let nested = show(&example("sub_assembly.datum"), &[]);
    assert_eq!(
        ways(&nested, 0),
        [
            "br/a | - | -",
            "br/b | br/a | +z",
            "ISO 4762 M8x40 | br/b | +z",
            "ISO 4762 M8x40-2 | br/b | +z",
            "cover | br/b | +z",
            "ISO 4762 M8x40-3 | cover | +z",
            "ISO 4762 M8x40-4 | cover | +z",
        ]
    );
    let name = |n: u32| nested.scene.nodes[n as usize].name.as_str();
    let [group] = &nested.scene.assemblies[0].groups[..] else {
        panic!("{:?}", nested.scene.assemblies[0].groups);
    };
    let bodies: Vec<&str> = group.bodies.iter().map(|b| name(*b)).collect();
    let own = ["br/a", "br/b", "ISO 4762 M8x40", "ISO 4762 M8x40-2"];
    assert_eq!((name(group.node), &bodies[..]), ("br", &own[..]));

    let nut = show(&example("panel_mount_nut.datum"), &[]);
    let wanted = [
        "block | - | -",
        "socket | block | +z",
        "socket nut | block | -z",
    ];
    assert_eq!(ways(&nut, 0), wanted);
    assert_eq!(nut.scene.assemblies[0].groups, []);

    // A spring goes onto its seat before the part that closes it. Each emit is an assembly.
    let two = show(&example("compression_spring_travel.datum"), &[]);
    assert_eq!(two.scene.assemblies.len(), 2);
    let wanted = [
        "base | - | -",
        "spring-1 | base | +z",
        "plunger | base | +z",
    ];
    assert_eq!(ways(&two, 0)[..3], wanted);

    // The halves of a living hinge and the web between them are one print.
    let hinge = show(&example("printed_living_hinge.datum"), &[]);
    let wanted = [
        "base | - | -",
        "living-hinge-web-1 | base | -",
        "lid | base | -",
    ];
    assert_eq!(ways(&hinge, 0), wanted);
    let whole = Explosion::new(&hinge.scene, None, Units::Parts, 1.0, &|_| true);
    assert!(!whole.at(1.0).displaces());

    // One part alone cannot be taken apart.
    let single = show(&example("bushing.datum"), &[]);
    assert_eq!(single.scene.assemblies, []);
}

#[test]
fn a_washer_is_under_its_bolt_and_a_reference_stays() {
    let s = show_source(
        "struct Hole { d: Length }
        fn plate(w: Length) -> Solid {
            let body = bore_hole(cylinder(w, 6mm, datum_z()), 9mm, datum_z());
            provide(body.inner, Hole { d: 9mm });
            return body;
        }
        fn stack() -> Part {
            let base = plate(60mm);
            let cover = plate(40mm);
            let table = reference(move(box(400mm, 400mm, 20mm), -200mm, -200mm, -20mm));
            bolt(base.inner, cover.inner, cap_screw(M8, 20), plain_washer(M8));
            return assembly(base, cover, table);
        }
        fn main() { process fdm; emit stack(); }",
    );
    let wanted = [
        "base | - | -",
        "cover | base | +z",
        "ISO 7089 M8 | cover | +z",
        "ISO 4762 M8x20 | ISO 7089 M8 | +z",
    ];
    assert_eq!(ways(&s, 0), wanted);
    let references = s.scene.assemblies[0].references.iter();
    let names: Vec<&str> = references
        .map(|n| s.scene.nodes[*n as usize].name.as_str())
        .collect();
    assert_eq!(names, ["table"]);
}

/// Nothing is left within something else.
#[test]
fn a_design_comes_all_apart_along_its_connectors() {
    let check = |design: &str| {
        let scene = show(&example(design), &[]).scene;
        for by in [Units::Parts, Units::Groups] {
            let apart = Explosion::new(&scene, None, by, 1.0, &|_| true).at(1.0);
            assert!(apart.displaces(), "{design}");
            let bodies = scene.assemblies.iter().flat_map(|a| &a.ways);
            let place = |w: &datum_view_proto::Way| {
                let b = scene.nodes[w.node as usize].bbox.expect("a box");
                (w.node, apart.pose(w.node).map_or(b, |p| p.boxed(&b)))
            };
            let boxes: Vec<_> = bodies.map(place).collect();
            for (i, (a, p)) in boxes.iter().enumerate() {
                for (b, q) in &boxes[i + 1..] {
                    let into = |k: usize| p.max[k].min(q.max[k]) - p.min[k].max(q.min[k]);
                    let deep = (0..3).map(into).fold(f64::INFINITY, f64::min);
                    assert!(deep < 2e-3, "{design} {by:?}: {a} is {deep} mm in {b}");
                }
            }
        }
    };
    std::thread::scope(|s| {
        for design in [
            "sub_assembly.datum",
            "blocked_screw.datum",
            "glued_assembly.datum",
            "panel_mount_nut.datum",
            "path_rail_drive.datum",
            "spring_plunger.datum",
            "torsion_spring.datum",
            // Without a connector between them.
            "import_move_rotate.datum",
        ] {
            s.spawn(move || check(design));
        }
    });
}

// Value: protects=the viewer says what the commands say about a text: that it is mirrored, and that
// centres fall out; fails_when=the display build drops the warnings of its lowering or of the
// evaluation; why_new=W0540 and W0541 are new; no_claim=how the page draws them
#[test]
fn a_mirrored_text_and_its_loose_centres_are_told() {
    let s = show_source(
        "\
fn main() {
    process fdm;
    let letters = move(extrude(text_profile(\"OK\", 10mm), 5mm, datum_z()), 0mm, 0mm, -1mm);
    let tag = cut(move(box(40mm, 20mm, 3mm), -20mm, -10mm, 0mm), mirror(letters, 1, 0, 0));
    tag.name = \"tag\";
    emit tag;
}
",
    );
    s.check();
    for (code, says) in [
        ("W0540", "the text \"OK\" comes out mirrored"),
        ("W0541", "the centre of `O` falls out of part `tag`"),
    ] {
        let told: Vec<_> = (s.summary.warnings.iter())
            .filter(|w| w.code.as_deref() == Some(code))
            .collect();
        assert!(
            told.len() == 1 && told[0].message.contains(says),
            "{told:?}"
        );
    }
}
