//! The viewer's search for the mounting order as the server starts it: a display build, then the
//! child that compiles the same source once more and says how it is mounted. Requires the default
//! `occt` feature.
#![cfg(feature = "occt")]

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use datum_view_proto::{decode_scene, Answer, Mountings, Query, QueryError, Scene, Target};

// The files and lines the child processes exchange with their parent, as the server compiles them.
#[expect(dead_code, reason = "only some of them are needed here")]
#[path = "../src/display/protocol.rs"]
mod protocol;
use protocol::{Ask, Reply, DESIGN_FILE, MEMBERS_FILE, SOURCES_FILE};
mod external_step;

/// A design and what its display build left.
struct Built {
    /// Its own project file, so one further up is not looked for.
    folder: tempfile::TempDir,
    scene: Scene,
}

fn datum(args: &[&str]) -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.args(args).env("DATUM_GEOM_CACHE", "off");
    c
}

fn example(name: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    std::fs::read_to_string(path.join(name)).unwrap()
}

impl Built {
    fn new(source: &str, more: &[&str]) -> Self {
        Self::beside(|_| {}, source, more)
    }

    /// `files`: puts what the source imports into the folder.
    fn beside(files: impl FnOnce(&Path), source: &str, more: &[&str]) -> Self {
        let folder = tempfile::tempdir_in(env!("CARGO_TARGET_TMPDIR")).unwrap();
        std::fs::write(folder.path().join("datum.toml"), "").unwrap();
        files(folder.path());
        let mut built = Built {
            folder,
            scene: Scene::default(),
        };
        std::fs::write(built.design(), source).unwrap();
        let (design, out) = (built.design(), built.out());
        let command = [
            "__display-build",
            design.to_str().unwrap(),
            "--out",
            out.to_str().unwrap(),
        ];
        let done = datum(&[&command[..], more].concat()).output().unwrap();
        assert!(
            done.status.success(),
            "{}",
            String::from_utf8_lossy(&done.stderr)
        );
        built.scene = decode_scene(&std::fs::read(out.join("scene.bin")).unwrap()).unwrap();
        built
    }

    fn design(&self) -> PathBuf {
        self.folder.path().join("design.datum")
    }

    fn out(&self) -> PathBuf {
        self.folder.path().join("out")
    }

    fn ask(&self, query: Query) -> Result<Answer, QueryError> {
        self.ask_with(query, &[])
    }

    fn ask_with(&self, query: Query, env: &[(&str, &str)]) -> Result<Answer, QueryError> {
        let mut child = datum(&["__display-mounting", self.out().to_str().unwrap()])
            .envs(env.iter().copied())
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let ask = serde_json::to_string(&Ask { request: 7, query }).unwrap();
        writeln!(child.stdin.take().unwrap(), "{ask}").unwrap();
        let done = child.wait_with_output().unwrap();
        let said = String::from_utf8_lossy(&done.stderr);
        assert!(done.status.success(), "{said}");
        let reply: Reply = serde_json::from_slice(&done.stdout).unwrap_or_else(|e| {
            let out = String::from_utf8_lossy(&done.stdout);
            panic!("not one answer: {e}\n{out}\n{said}")
        });
        assert_eq!(reply.request, 7);
        reply.result
    }

    fn mountings(&self) -> Mountings {
        match self.ask(Query::Mounting) {
            Ok(Answer::Mounting(found)) => found,
            other => panic!("{other:?}"),
        }
    }

    fn named(&self, node: u32) -> &str {
        &self.scene.nodes[node as usize].name
    }
}

/// Every assembly of the scene has an answer of its own, whichever way it ended, and none of the
/// shapes the measuring needs is loaded for it.
#[test]
fn every_assembly_is_answered_from_the_source_alone() {
    let two = "\
fn plate() -> Solid { return box(20mm, 20mm, 5mm); }
fn post(x: Length) -> Solid { return move(box(5mm, 5mm, 9mm), x, 5mm, 5mm); }
fn main() {
    process fdm;
    emit union(plate(), post(5mm));
    emit box(1mm, 1mm, 1mm);
    emit union(plate(), post(5mm), post(14mm));
}
";
    let built = Built::new(two, &[]);
    for file in std::fs::read_dir(built.out()).unwrap() {
        let path = file.unwrap().path();
        if path.extension().is_some_and(|e| e == "shape") {
            std::fs::remove_file(path).unwrap();
        }
    }
    let found = built.mountings();
    assert_eq!(found.nodes as usize, built.scene.nodes.len());
    let nodes = |s: &Scene| s.assemblies.iter().map(|a| a.node).collect::<Vec<_>>();
    let answered: Vec<u32> = found.assemblies.iter().map(|m| m.assembly).collect();
    assert_eq!((answered.len(), &answered), (2, &nodes(&built.scene)));
    // Nothing is in the way of a post on a plate.
    for m in &found.assemblies {
        let stuck = m.no_order.as_ref().map_or(0, |n| n.stuck.len());
        assert_eq!(stuck, 0, "{:?}", m.no_order);
    }
}

/// The same verdict as `datum assembly`, with the names of the parts.
#[test]
fn without_an_order_the_stuck_part_is_named() {
    let built = Built::new(&example("infer_bayonet_assembly.datum"), &[]);
    let found = built.mountings();
    let none = found.assemblies[0].no_order.as_ref().unwrap();
    let stuck: Vec<&str> = none.stuck.iter().map(|n| built.named(*n)).collect();
    assert_eq!(stuck, ["plug"]);
    assert!(
        none.why.starts_with("datum found no order") && !none.why.contains('#'),
        "{}",
        none.why
    );
    let out = datum(&["assembly", built.design().to_str().unwrap()])
        .output()
        .unwrap();
    assert!(String::from_utf8_lossy(&out.stdout).contains("NO-ORDER"));
}

// Value: protects=a model whose bolts could not be placed is not the assembly somebody would
// mount: it has no order and says why, with no part to blame; fails_when=the search is asked all
// the same, and its order or its stuck parts are shown; why_new=no test reached that answer;
// seam=none; no_claim=what the scene shows of them.
#[test]
fn what_could_not_be_placed_has_no_order() {
    // Holes of 6 mm under washers of 5 mm: the bolts have nothing to sit on.
    let edits = [
        ("cap_screw(M2, 6))", "cap_screw(M2, 6), plain_washer(M2))"),
        ("2.4mm, 4.0mm", "6mm, 4.0mm"),
    ];
    let loose = edits
        .iter()
        .fold(example("glued_assembly.datum"), |source, (from, to)| {
            assert!(source.contains(from), "the example changed: {from}");
            source.replace(from, to)
        });
    let found = Built::new(&loose, &[]).mountings();
    let [m] = &found.assemblies[..] else {
        panic!("{found:?}")
    };
    let none = m.no_order.as_ref().expect("no order");
    let why = "its bolts, nuts and springs could not be placed";
    assert!(none.why.contains(why), "{}", none.why);
    assert!(none.stuck.is_empty() && m.steps.is_empty(), "{m:?}");
}

/// Bolts and nuts are bodies of the scene; the search must find the same ones.
#[test]
fn an_assembly_with_bolts_is_recognised() {
    let built = Built::new(&example("panel_mount_nut.datum"), &[]);
    let found = built.mountings();
    assert_eq!(found.assemblies[0].assembly, built.scene.assemblies[0].node);
}

#[test]
fn one_part_is_not_mounted() {
    let built = Built::new("fn main() { process fdm; emit box(9mm, 9mm, 9mm); }\n", &[]);
    assert_eq!(built.ask(Query::Mounting), Err(QueryError::OnePart));
}

/// A part function with values is built as the panel builds it, not as `fn main` does.
#[test]
fn the_parameter_panel_has_its_own_design() {
    let source = "\
fn stack(h: Length = 5mm) -> Solid {
    return union(box(20mm, 20mm, h), move(box(5mm, 5mm, 9mm), 5mm, 5mm, h));
}
fn main() { process fdm; emit box(1mm, 1mm, 1mm); }
";
    let built = Built::new(source, &["--fn", "stack", "--set", "h=7mm"]);
    assert_eq!(built.scene.assemblies.len(), 1);
    assert_eq!(built.mountings().assemblies.len(), 1);
}

#[test]
fn an_edited_source_is_not_searched() {
    let built = Built::new(&example("infer_bayonet_assembly.datum"), &[]);
    let edited =
        example("infer_bayonet_assembly.datum").replace("24.0mm, 26.0mm", "22.0mm, 26.0mm");
    std::fs::write(built.design(), edited).unwrap();
    assert_eq!(built.ask(Query::Mounting), Err(QueryError::SourceChanged));
}

/// A calibration opens or closes the printed threads, and nothing in the source tells.
#[test]
fn another_printer_calibration_is_not_searched() {
    let source = "\
fn nut(w: Length = 20mm) -> Solid {
    let hole = move(printed_thread_hole(8mm, 1.25mm, 14mm), w / 2, w / 2, -1mm);
    return union(cut(box(w, w, 12mm), hole), move(box(9mm, 9mm, 9mm), 0mm, 0mm, 30mm));
}
fn main() { process fdm; emit nut(); }
";
    let printer = |id: &str, play: &str| {
        format!("[[printer.{id}.thread]]\nsize = \"M8\"\nhole = {{ standing = \"{play}\" }}\n")
    };
    let printers = |play: &str| printer("alt", play) + &printer("neu", "0mm");
    let default = |id: &str| format!("[printer]\ndefault = \"{id}\"\n");
    // The parameter panel builds a part function without looking at the names of the project.
    for more in [&[][..], &["--fn", "nut"]] {
        let files = |folder: &Path| {
            std::fs::write(folder.join("datum-printer.toml"), printers("0.05mm")).unwrap();
            std::fs::write(folder.join("datum.toml"), default("alt")).unwrap();
        };
        let built = Built::beside(files, source, more);
        let put = |name: &str, text: String| {
            std::fs::write(built.folder.path().join(name), text).unwrap();
        };
        put("datum-printer.toml", printers("-0.05mm"));
        let found = built.ask(Query::Mounting);
        assert_eq!(found, Err(QueryError::SourceChanged), "{more:?}");
        put("datum-printer.toml", printers("0.05mm"));
        put("datum.toml", default("neu"));
        let found = built.ask(Query::Mounting);
        assert_eq!(found, Err(QueryError::SourceChanged), "{more:?}");
        put("datum.toml", default("alt"));
        assert_eq!(built.mountings().assemblies.len(), 1, "{more:?}");

        // There was none on the whole way up.
        let built = Built::new(source, more);
        let file = built.folder.path().join("datum-printer.toml");
        std::fs::write(file, printer("alt", "0.05mm")).unwrap();
        let found = built.ask(Query::Mounting);
        assert_eq!(found, Err(QueryError::SourceChanged), "{more:?}");
    }
}

/// The same files make another model there: datum was updated under a running server, a switch
/// changes how something is computed, or the kernel takes another mesher.
#[test]
fn another_program_than_the_builds_is_not_searched() {
    let built = Built::new(&example("infer_bayonet_assembly.datum"), &[]);
    let refused = |env: &[(&str, &str)]| match built.ask_with(Query::Mounting, env) {
        Err(QueryError::Kernel { why }) => assert!(why.contains("datum was updated"), "{why}"),
        other => panic!("{env:?}: {other:?}"),
    };
    refused(&[("DATUM_MESH_COLLISION", "off")]);
    refused(&[("CSF_MeshAlgo", "delabella")]);
    let list = built.out().join(SOURCES_FILE);
    let text = std::fs::read_to_string(&list).unwrap();
    let mut sources: serde_json::Value = serde_json::from_str(&text).unwrap();
    sources["made_by"]["source_hash"] = "0".into();
    std::fs::write(&list, sources.to_string()).unwrap();
    refused(&[]);
    std::fs::write(&list, text).unwrap();
    assert_eq!(built.mountings().assemblies.len(), 1);
}

/// The source and the file it imports are what they were; the kernel reads a third one with it.
#[test]
fn a_changed_component_of_an_imported_assembly_is_not_searched() {
    let source = "\
import_geometry g \"main.stp#asm\";
fn main() { process fdm; emit union(g, move(box(5mm, 5mm, 5mm), 20mm, 0mm, 0mm)); }
";
    for form in ["document_file", "pdwad_short"] {
        let assembly = external_step::assembly_step(form);
        let files = |folder: &Path| {
            std::fs::write(folder.join("main.stp"), assembly).unwrap();
            external_step::write_part(folder, 10);
        };
        let built = Built::beside(files, source, &[]);
        assert_eq!(built.mountings().assemblies.len(), 1, "{form}");
        // Longer now, and in the way of the block.
        external_step::write_part(built.folder.path(), 30);
        let found = built.ask(Query::Mounting);
        assert_eq!(found, Err(QueryError::SourceChanged), "{form}");
    }
}

/// However a STEP file writes the name of a component, the kernel and the list of sources mean the
/// same file: without it the design would not build.
#[test]
fn the_component_the_kernel_loads_is_listed() {
    let outside = tempfile::tempdir_in(env!("CARGO_TARGET_TMPDIR")).unwrap();
    let outside = outside.path().canonicalize().unwrap().join("part.stp");
    let absolute = outside.to_str().unwrap();
    for (written, file) in [
        (
            "./teile/Geh\\X2\\00E4\\X0\\use.stp",
            "asm/teile/Gehäuse.stp",
        ),
        ("teile\\Geh\\X\\E4use.stp", "asm/teile/Gehäuse.stp"),
        (
            "teile\\\\Geh\\X4\\000000E4\\X0\\use.stp",
            "asm/teile/Gehäuse.stp",
        ),
        ("teile//Geh\\S\\duse.stp", "asm/teile/Gehäuse.stp"),
        ("teile/Gehäuse.stp", "asm/teile/Gehäuse.stp"),
        ("teile/../it''s.stp", "asm/it's.stp"),
        ("../pa\nrt", "part"),
        (absolute, absolute),
    ] {
        let assembly = external_step::assembly_step("document_file");
        let files = |folder: &Path| {
            std::fs::create_dir_all(folder.join("asm/teile")).unwrap();
            let assembly = assembly.replace("extpart.stp", written);
            std::fs::write(folder.join("asm/main.stp"), assembly).unwrap();
            external_step::write_part(folder, 10);
            std::fs::rename(folder.join("extpart.stp"), folder.join(file)).unwrap();
        };
        let source =
            "import_geometry g \"asm/main.stp#asm\";\nfn main() { process fdm; emit g; }\n";
        let built = Built::beside(files, source, &[]);
        let listed = std::fs::read(built.out().join(SOURCES_FILE)).unwrap();
        let listed: serde_json::Value = serde_json::from_slice(&listed).unwrap();
        let file = built.folder.path().canonicalize().unwrap().join(file);
        let listed = listed["files"].as_array().unwrap().iter();
        let component = listed.clone().find(|f| f["path"] == file.to_str().unwrap());
        let component = component.unwrap_or_else(|| panic!("{written}: {listed:?}"));
        assert!(component["content"].is_string(), "{written}: {component}");
        assert!(
            listed.clone().all(|f| f["unfollowed"].is_null()),
            "{written}"
        );
    }
}

/// The kernel knows a code page that datum does not, and loads the component: which file that is,
/// and whether it is still the same one, nobody can say.
#[test]
fn a_component_whose_name_cannot_be_read_is_not_searched() {
    let source = "\
import_geometry g \"main.stp#asm\";
fn main() { process fdm; emit union(g, move(box(5mm, 5mm, 5mm), 20mm, 0mm, 0mm)); }
";
    // `ă.stp` in ISO 8859-2.
    let assembly =
        external_step::assembly_step("document_file").replace("extpart.stp", r"\PB\\S\c.stp");
    let part = |folder: &Path, length: u32| {
        external_step::write_part(folder, length);
        std::fs::rename(folder.join("extpart.stp"), folder.join("ă.stp")).unwrap();
    };
    let files = |folder: &Path| {
        std::fs::write(folder.join("main.stp"), assembly).unwrap();
        part(folder, 10);
    };
    let built = Built::beside(files, source, &[]);
    // As long as the part, so the kernel has found it.
    let size = built.scene.nodes[built.scene.assemblies[0].node as usize].bbox;
    assert!(size.unwrap().max[0] > 24.9, "{size:?}");
    part(built.folder.path(), 30);
    match built.ask(Query::Mounting) {
        Err(QueryError::Kernel { why }) => {
            assert!(why.contains("main.stp") && why.contains("name"), "{why}");
        }
        other => panic!("{other:?}"),
    }
}

/// The reader of a whole file follows none of the names in it, whatever they are.
#[test]
fn a_name_that_the_kernel_does_not_follow_is_no_reason() {
    let ask = |product: &str| {
        let files = |folder: &Path| {
            external_step::write_part(folder, 10);
            let part = folder.join("extpart.stp");
            let step = std::fs::read_to_string(&part).unwrap();
            let step = step.replacen(
                "DATA;",
                "DATA;\n#9001=DOCUMENT_TYPE('');\n\
                 #9002=DOCUMENT_FILE('\\PB\\\\S\\c.stp','',$,#9001,'',$);",
                1,
            );
            std::fs::write(part, step).unwrap();
        };
        let source = format!(
            "import_geometry g \"extpart.stp{product}\";\n\
             fn main() {{ process fdm; emit union(g, move(box(5mm, 5mm, 5mm), 20mm, 0mm, 0mm)); }}\n"
        );
        Built::beside(files, &source, &[]).ask(Query::Mounting)
    };
    assert!(ask("").is_ok());
    let by_product = ask("#extpart");
    assert!(
        matches!(by_product, Err(QueryError::Kernel { .. })),
        "{by_product:?}"
    );
}

/// The build lists what a file holds, and only then the kernel reads it.
#[cfg(unix)]
#[test]
fn a_file_written_while_the_kernel_reads_counts_as_changed() {
    let files = |folder: &Path| {
        let (main, part) = (folder.join("main.stp"), folder.join("extpart.stp"));
        let assembly = external_step::assembly_step("document_file");
        std::fs::write(&main, &assembly).unwrap();
        external_step::write_part(folder, 10);
        let real = folder.join("real.stp");
        std::fs::rename(&part, &real).unwrap();
        // The kernel waits at the component until somebody writes it.
        let pipe = Command::new("mkfifo").arg(&part).status().unwrap();
        assert!(pipe.success());
        std::thread::spawn(move || {
            let mut pipe = std::fs::File::options().write(true).open(&part).unwrap();
            std::fs::write(&main, &assembly).unwrap();
            let bytes = std::fs::read(&real).unwrap();
            std::fs::rename(&real, &part).unwrap();
            pipe.write_all(&bytes).unwrap();
        });
    };
    let source = "import_geometry g \"main.stp#asm\";\nfn main() { process fdm; emit g; }\n";
    let built = Built::beside(files, source, &[]);
    let listed = std::fs::read(built.out().join(SOURCES_FILE)).unwrap();
    let listed: serde_json::Value = serde_json::from_slice(&listed).unwrap();
    let mut listed = listed["files"].as_array().unwrap().iter();
    let main = listed.find(|f| f["path"].as_str().unwrap().ends_with("main.stp"));
    assert_eq!(main.unwrap()["content"], "", "nobody knows what was read");
}

/// Measuring has its own process, and what is missing is said.
#[test]
fn other_questions_and_lost_files_are_errors() {
    let built = Built::new(&example("infer_bayonet_assembly.datum"), &[]);
    let measure = Query::Measure {
        a: Target::Face { face: 0 },
        b: None,
    };
    let why = |asked: Result<Answer, QueryError>| match asked {
        Err(QueryError::Kernel { why }) => why,
        other => panic!("{other:?}"),
    };
    assert!(why(built.ask(measure)).contains("knows only how things are mounted"));
    for file in [MEMBERS_FILE, DESIGN_FILE] {
        std::fs::remove_file(built.out().join(file)).unwrap();
        assert!(why(built.ask(Query::Mounting)).contains(file));
    }
}
