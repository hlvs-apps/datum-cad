//! `datum export` writes ONE 3MF per deliverable holding its 3-D printed parts: one object per
//! print file (named like it, in print orientation, resting on `z = 0`) with one build item
//! per copy — never a laser-cut plate, a milled part or environment geometry. Requires the
//! default `occt` feature.

use std::collections::BTreeMap;
use std::io::Read as _;
use std::path::{Path, PathBuf};
use std::process::Command;

fn scratch(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_export_3mf_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn export(src: &Path, out: &Path) -> (Option<i32>, String, String) {
    let o = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "export",
            src.to_str().expect("utf-8"),
            "-o",
            out.to_str().expect("utf-8"),
        ])
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    (
        o.status.code(),
        String::from_utf8_lossy(&o.stdout).into_owned(),
        String::from_utf8_lossy(&o.stderr).into_owned(),
    )
}

/// The entries of a ZIP archive (name → inflated bytes), read through its central directory
/// with every CRC checked.
fn unzip(bytes: &[u8]) -> BTreeMap<String, Vec<u8>> {
    let u16_at = |o: usize| u16::from_le_bytes([bytes[o], bytes[o + 1]]) as usize;
    let u32_at = |o: usize| u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap()) as usize;
    let end = bytes.len() - 22;
    assert_eq!(u32_at(end), 0x0605_4b50, "end of central directory");
    let (count, mut cd) = (u16_at(end + 10), u32_at(end + 16));
    let mut out = BTreeMap::new();
    for _ in 0..count {
        assert_eq!(u32_at(cd), 0x0201_4b50, "central directory entry");
        let (crc, csize) = (u32_at(cd + 16), u32_at(cd + 20));
        let name_len = u16_at(cd + 28);
        let local = u32_at(cd + 42);
        let name = String::from_utf8(bytes[cd + 46..cd + 46 + name_len].to_vec()).unwrap();
        let data = local + 30 + u16_at(local + 26) + u16_at(local + 28);
        let mut inflated = Vec::new();
        flate2::read::DeflateDecoder::new(&bytes[data..data + csize])
            .read_to_end(&mut inflated)
            .unwrap();
        let mut c = flate2::Crc::new();
        c.update(&inflated);
        assert_eq!(c.sum() as usize, crc, "{name}");
        out.insert(name, inflated);
        cd += 46 + name_len;
    }
    out
}

/// One 3MF object as read back: its name, vertices, triangles.
struct Object {
    name: String,
    vertices: Vec<[f64; 3]>,
    triangles: Vec<[usize; 3]>,
}

/// The value of attribute `key` in the XML element text `el`.
fn attr<'a>(el: &'a str, key: &str) -> &'a str {
    let at = el
        .find(&format!(" {key}=\""))
        .unwrap_or_else(|| panic!("{key} in {el}"));
    let rest = &el[at + key.len() + 3..];
    &rest[..rest.find('"').unwrap()]
}

/// The objects (in id order) and the build items (object ids) of a 3MF model part.
fn read_model(model: &str) -> (Vec<Object>, Vec<usize>) {
    let mut objects: Vec<Object> = Vec::new();
    let mut items = Vec::new();
    for el in model.split('<').map(|e| e.trim_end()) {
        if el.starts_with("object ") {
            assert_eq!(attr(el, "id"), (objects.len() + 1).to_string());
            objects.push(Object {
                name: attr(el, "name").to_string(),
                vertices: Vec::new(),
                triangles: Vec::new(),
            });
        } else if el.starts_with("vertex ") {
            let v = ["x", "y", "z"].map(|k| attr(el, k).parse::<f64>().unwrap());
            objects.last_mut().unwrap().vertices.push(v);
        } else if el.starts_with("triangle ") {
            let t = ["v1", "v2", "v3"].map(|k| attr(el, k).parse::<usize>().unwrap());
            objects.last_mut().unwrap().triangles.push(t);
        } else if el.starts_with("item ") {
            items.push(attr(el, "objectid").parse::<usize>().unwrap());
        }
    }
    (objects, items)
}

impl Object {
    /// Whether every edge is used exactly once in each direction (a closed, oriented
    /// surface — what 3MF requires).
    fn closed(&self) -> bool {
        let mut edges: BTreeMap<(usize, usize), i32> = BTreeMap::new();
        for t in &self.triangles {
            for k in 0..3 {
                *edges.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
            }
        }
        edges
            .iter()
            .all(|(&(a, b), &n)| n == 1 && edges.get(&(b, a)) == Some(&1))
    }

    /// The enclosed volume (positive when wound outward).
    fn volume(&self) -> f64 {
        let v = &self.vertices;
        self.triangles
            .iter()
            .map(|t| {
                let (a, b, c) = (v[t[0]], v[t[1]], v[t[2]]);
                a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                    + a[2] * (b[0] * c[1] - b[1] * c[0])
            })
            .sum::<f64>()
            / 6.0
    }

    /// The extent along X, Y, Z and the lowest Z.
    fn extent(&self) -> ([f64; 3], f64) {
        let lo: [f64; 3] =
            std::array::from_fn(|k| self.vertices.iter().map(|v| v[k]).fold(f64::MAX, f64::min));
        let hi: [f64; 3] =
            std::array::from_fn(|k| self.vertices.iter().map(|v| v[k]).fold(f64::MIN, f64::max));
        (std::array::from_fn(|k| hi[k] - lo[k]), lo[2])
    }
}

/// A mechanism (a `rest` joint) printed in FDM: a table, a LASER-CUT plate, a MILLED block,
/// a REFERENCE envelope, a peg printed lying (`print_up` +X), two identical boards and a
/// longer one; then a second deliverable, a single printed knob.
const RIG: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let z: Axis = datum_z();
    let table = box(100.0mm, 100.0mm, 5.0mm);
    let plate = box(30.0mm, 30.0mm, 3.0mm);
    plate.process = laser_cut { kerf: 0.2mm };
    rest(provide(table.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(plate.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
    let block = box(12.0mm, 12.0mm, 12.0mm);
    block.process = cnc_mill;
    let room = reference(move(box(20.0mm, 20.0mm, 20.0mm), 200.0mm, 0.0mm, 0.0mm));
    let peg = cylinder(6mm, 20mm, z);
    peg.print_up = (1, 0, 0);
    let brett = [box(30.0mm, 10.0mm, 2.0mm), box(30.0mm, 10.0mm, 2.0mm), box(40.0mm, 10.0mm, 2.0mm)];
    emit assembly(table, plate, block, room, peg, ..brett);
    let knob = sphere(8mm);
    emit knob;
}
"#;

// Value: protects=each deliverable's 3MF holds exactly its printed parts — one closed,
// outward-wound object per print file named like the file, in print orientation on z = 0,
// one build item per copy — and leaves out laser plates, milled parts and references; the
// bytes are deterministic; fails_when=a non-printed part lands in the slicer file, copies
// become separate objects or are lost, the per-face kernel mesh is not welded (open edges), a
// part keeps its modeling orientation, or a rerun writes different bytes; why_new=the 3MF
// print file is new; seam=part_export::stage_and_commit + threemf::package;
// no_claim=how a particular slicer arranges the copies.
#[test]
fn each_deliverable_gets_one_3mf_of_its_printed_parts_with_a_copy_per_item() {
    let dir = scratch("rig");
    let src = dir.join("rig.datum");
    std::fs::write(&src, RIG).expect("write source");
    let out = dir.join("out");
    let (code, stdout, stderr) = export(&src, &out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains(&format!(
            "3MF `assembly`: {} (4 prints, 5 copies, ",
            out.join("assembly.3mf").display()
        )),
        "{stdout}"
    );
    assert!(
        stdout.contains(&format!(
            "3MF `knob`: {} (1 print, 1 copy, ",
            out.join("knob.3mf").display()
        )),
        "{stdout}"
    );
    assert!(stdout.contains("+ 2 3MF)"), "{stdout}");

    let bytes = std::fs::read(out.join("assembly.3mf")).expect("assembly.3mf");
    let entries = unzip(&bytes);
    assert_eq!(
        entries.keys().map(String::as_str).collect::<Vec<_>>(),
        ["3D/3dmodel.model", "[Content_Types].xml", "_rels/.rels"]
    );
    let model = String::from_utf8(entries["3D/3dmodel.model"].clone()).unwrap();
    assert!(model.contains("unit=\"millimeter\""), "{model:.400}");
    let (objects, items) = read_model(&model);
    let names: Vec<&str> = objects.iter().map(|o| o.name.as_str()).collect();
    assert_eq!(names, ["table", "peg", "brett", "brett-2"], "{model:.400}");
    let copies = |id: usize| items.iter().filter(|&&i| i == id).count();
    assert_eq!(
        (1..=4).map(copies).collect::<Vec<_>>(),
        [1, 1, 2, 1],
        "the two identical boards are ONE object printed twice"
    );
    for o in &objects {
        assert!(o.closed(), "`{}` is not one closed surface", o.name);
        assert!(o.volume() > 0.0, "`{}` is wound inward", o.name);
        let (_, z0) = o.extent();
        assert!(z0.abs() < 1e-9, "`{}` does not rest on z = 0: {z0}", o.name);
    }
    // The peg is printed LYING: its 20 mm axis along the bed, 6 mm high — the mesh inscribed
    // in its circle, so short of it by at most the deflection (0.01 mm) on either side.
    let (peg, _) = objects[1].extent();
    assert!(
        peg[2] <= 6.0 + 1e-9 && peg[2] >= 6.0 - 0.02,
        "peg height {peg:?}"
    );
    assert!((peg[0].max(peg[1]) - 20.0).abs() < 1e-3, "peg {peg:?}");
    assert!((objects[0].volume() - 100.0 * 100.0 * 5.0).abs() < 1e-6);

    let knob = String::from_utf8(
        unzip(&std::fs::read(out.join("knob.3mf")).unwrap())["3D/3dmodel.model"].clone(),
    )
    .unwrap();
    let (objects, items) = read_model(&knob);
    assert_eq!(objects.len(), 1);
    assert_eq!(items, [1]);
    assert!(objects[0].closed(), "the sphere's poles weld shut");

    // Deterministic: a second export writes the same bytes.
    let again = dir.join("again");
    let (code, stdout, stderr) = export(&src, &again);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert_eq!(std::fs::read(again.join("assembly.3mf")).unwrap(), bytes);
}

// Value: protects=reference geometry that is moved or mirrored after it was marked, or moved with a part in one
// group, is not printed, as it is not weighed; fails_when=the print file has a body for the field, or the field
// in the body of the part; why_new=the reference above is moved before it is marked; seam=
// Design::is_reference, groups_as_made; no_claim=the STEP, which shows it
#[test]
fn moved_reference_geometry_is_not_printed() {
    let dir = scratch("moved_reference");
    for (i, all) in [
        "assembly(a, move(room, 60mm, 0mm, 5mm), mirror(room, 1, 0, 0))",
        "assembly(a, move(union(b, room), 0mm, 30mm, 0mm))",
    ]
    .into_iter()
    .enumerate()
    {
        let src = dir.join(format!("moved{i}.datum"));
        let source = format!(
            "fn main() {{
                process fdm;
                let a = box(10mm, 10mm, 10mm);
                let b = box(12mm, 10mm, 10mm);
                let room = reference(move(box(10mm, 10mm, 10mm), 50mm, 0mm, 0mm));
                emit {all};
            }}"
        );
        std::fs::write(&src, source).expect("write source");
        let out = dir.join(format!("out{i}"));
        let (code, stdout, stderr) = export(&src, &out);
        assert_eq!(code, Some(0), "{stdout}\n{stderr}");
        let bytes = std::fs::read(out.join("assembly.3mf")).expect("assembly.3mf");
        let model = String::from_utf8(unzip(&bytes)["3D/3dmodel.model"].clone()).unwrap();
        let (objects, _) = read_model(&model);
        let volumes: Vec<f64> = objects.iter().map(|o| o.volume().round()).collect();
        assert_eq!(volumes, [&[1000.0][..], &[1000.0, 1200.0]][i], "{all}");
    }
}

// Value: protects=what is printed of a part differs from its STEP by the reference geometry alone: a hole that is
// made with a group which holds some stays, also where that group is moved beside the part, and a moved group of
// nothing else is not printed; fails_when=the group is changed for all that is made with it, or only the marked
// shapes themselves are asked for; why_new=no reference was in a tool, and none grouped with nothing else; seam=
// groups_as_made, Design::is_reference; no_claim=the kernel's cut
#[test]
fn a_print_differs_from_its_step_by_the_reference_geometry_alone() {
    let dir = scratch("reference_tool");
    let shapes = "let plate = box(60mm, 20mm, 5mm);
        let pin = move(box(4mm, 4mm, 30mm), 10mm, 8mm, -10mm);
        let field = reference(move(box(6mm, 6mm, 30mm), 40mm, 7mm, -10mm));
        let tools = union(pin, field);
        let moved = move(tools, 0mm, 60mm, 0mm);";
    // The plate without its two holes, and the pin; the field alone would hold 1080 mm³.
    let (plate, pin) = (6000.0 - 80.0 - 180.0, 480.0);
    let cases: [(&str, &[f64], f64); 4] = [
        (
            "move(union(cut(plate, tools), moved), 0mm, 0mm, 5mm)",
            &[plate + pin],
            1080.0,
        ),
        (
            "move(union(cut(plate, move(moved, 0mm, -60mm, 0mm)), moved), 0mm, 0mm, 5mm)",
            &[plate + pin],
            1080.0,
        ),
        ("assembly(cut(plate, tools), moved)", &[plate, pin], 1080.0),
        (
            "assembly(plate, move(union(field, move(field, 0mm, 40mm, 0mm)), 0mm, 0mm, 5mm))",
            &[6000.0],
            0.0,
        ),
    ];
    for (i, (emit, printed, field)) in cases.into_iter().enumerate() {
        let src = dir.join(format!("tool{i}.datum"));
        let source = format!("fn main() {{ process fdm; {shapes} emit {emit}; }}");
        std::fs::write(&src, source).expect("write source");
        let out = dir.join(format!("out{i}"));
        let (code, stdout, stderr) = export(&src, &out);
        assert_eq!(code, Some(0), "{stdout}\n{stderr}");
        let file = |ending: &str| -> Vec<PathBuf> {
            let files = std::fs::read_dir(&out).unwrap().map(|f| f.unwrap().path());
            let mut files: Vec<_> = files
                .filter(|f| f.to_str().unwrap().ends_with(ending))
                .collect();
            files.sort();
            files
        };
        let bytes = std::fs::read(&file(".3mf")[0]).unwrap();
        let model = String::from_utf8(unzip(&bytes)["3D/3dmodel.model"].clone()).unwrap();
        let volumes: Vec<f64> = read_model(&model)
            .0
            .iter()
            .map(|o| o.volume().round())
            .collect();
        assert_eq!(volumes, printed, "{emit}");
        if field > 0.0 {
            let inspect = |file: &Path| {
                let mut datum = Command::new(env!("CARGO_BIN_EXE_datum"));
                let said = datum.arg("inspect").arg(file).output().unwrap().stdout;
                let said = String::from_utf8(said).unwrap();
                let volumes = said.split("volume ").skip(1);
                volumes
                    .map(|v| v.split(' ').next().unwrap().parse::<f64>().unwrap())
                    .sum::<f64>()
            };
            let all = |files: Vec<PathBuf>| files.iter().map(|f| inspect(f)).sum::<f64>().round();
            assert_eq!(all(file(".step")), plate + pin + field, "{emit}");
            assert_eq!(all(file(".stl")), plate + pin, "{emit}");
        }
    }
}

// Value: protects=two parts of a mechanism that are alike but for what of them is reference geometry are two prints;
// fails_when=they are one file with two copies, both with the marked body or both without it; why_new=no two parts of
// one geometry differed in that; seam=PrintKeys; no_claim=parts of other designs, of which each is a file of its own
#[test]
fn parts_that_differ_in_their_reference_geometry_are_two_prints() {
    let dir = scratch("reference_twins");
    for (i, order) in ["made, shown, made2", "shown, made, made2"]
        .into_iter()
        .enumerate()
    {
        let src = dir.join(format!("twins{i}.datum"));
        let source = format!(
            "struct S {{ d: Length }}
            fn arm() -> Solid {{ return box(10mm, 10mm, 10mm); }}
            fn cap() -> Solid {{ return move(box(5mm, 10mm, 10mm), 20mm, 0mm, 0mm); }}
            fn main() {{
                process fdm;
                let z: Axis = datum_z();
                let table = box(100mm, 100mm, 5mm);
                let plate = box(30mm, 30mm, 3mm);
                rest(provide(table.top, S {{ d: 1mm }}, move(cylinder(1mm, 0.2mm, z), 10mm, 30mm, 5mm)),
                    provide(plate.foot, S {{ d: 1mm }}, cylinder(1mm, 0.2mm, z)));
                let made = move(union(arm(), cap()), 0mm, 0mm, 50mm);
                let made2 = move(union(arm(), cap()), 0mm, 0mm, 50mm);
                let shown = move(union(arm(), reference(cap())), 0mm, 0mm, 50mm);
                emit assembly(table, plate, {order});
            }}"
        );
        std::fs::write(&src, source).expect("write source");
        let out = dir.join(format!("out{i}"));
        let (code, stdout, stderr) = export(&src, &out);
        assert_eq!(code, Some(0), "{stdout}\n{stderr}");
        let bytes = std::fs::read(out.join("assembly.3mf")).expect("assembly.3mf");
        let model = String::from_utf8(unzip(&bytes)["3D/3dmodel.model"].clone()).unwrap();
        let (objects, items) = read_model(&model);
        let copies = |at: usize| items.iter().filter(|item| **item == at + 1).count();
        let prints = objects.iter().enumerate().skip(2);
        let mut prints: Vec<(f64, usize)> = prints
            .map(|(at, object)| (object.volume().round(), copies(at)))
            .collect();
        prints.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert_eq!(prints, [(1000.0, 1), (1500.0, 2)], "{order}\n{stdout}");
    }
}

// Value: protects=reference geometry that cannot be built, or that is built with a warning, is told also where it is
// moved with a part in one group; fails_when=the export ends with exit 0 and a STEP without it; why_new=no
// reference geometry failed to build; seam=export_parts; no_claim=-
#[test]
fn reference_geometry_that_cannot_be_built_stops_the_export() {
    let dir = scratch("broken_reference");
    for (tool, code, told) in [
        (
            "move(box(9mm, 9mm, 9mm), 28mm, -2mm, -2mm)",
            Some(1),
            "E0467",
        ),
        (
            "move(box(9mm, 9mm, 9mm), 80mm, -2mm, -2mm)",
            Some(0),
            "W0491",
        ),
    ] {
        let src = dir.join("broken.datum");
        let source = format!(
            "fn main() {{
                process fdm;
                let room = cut_opt(move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm), {tool});
                emit move(union(box(10mm, 10mm, 10mm), reference(room)), 5mm, 0mm, 0mm);
            }}"
        );
        std::fs::write(&src, source).expect("write source");
        let out = dir.join(told);
        let (exit, stdout, stderr) = export(&src, &out);
        assert_eq!(exit, code, "{stdout}\n{stderr}");
        assert_eq!(stderr.matches(told).count(), 1, "{stdout}\n{stderr}");
        assert_eq!(out.join("move.step").exists(), code == Some(0), "{stdout}");
    }
}

// Value: protects=`export -o x.3mf` is refused like the other single-file names (it writes a
// DIRECTORY, which would be named like a file); fails_when=a directory `x.3mf` is created;
// why_new=`.3mf` joined the export's file kinds; seam=run_export's E0508 guard.
#[test]
fn an_export_into_a_3mf_path_is_refused() {
    let dir = scratch("path");
    let src = dir.join("rig.datum");
    std::fs::write(&src, RIG).expect("write source");
    let (code, _, stderr) = export(&src, &dir.join("rig.3mf"));
    assert_eq!(code, Some(2), "{stderr}");
    assert!(stderr.contains("[E0508]"), "{stderr}");
    // `build -o` writes no 3MF, so the hint must not send the user there.
    assert!(!stderr.contains("datum build"), "{stderr}");
    assert!(!dir.join("rig.3mf").exists());
}

// Value: protects=a printed part whose mesh is not one closed surface (two bodies `fuse`d
// that only touch along an edge) is still exported — the 3MF written, exit 0 — with a W0516
// warning naming the part; fails_when=the defect count is dropped (silent invalid slicer
// file), the warning is not rendered, or a defective mesh aborts the export; why_new=the
// existing 3MF test only exports valid solids, so W0516 is never emitted by any test;
// seam=none (the real CLI); no_claim=the exact defect count or how a slicer repairs it.
#[test]
fn a_print_mesh_that_is_not_one_closed_surface_is_written_with_w0516() {
    let dir = scratch("w0516");
    let src = dir.join("edge.datum");
    std::fs::write(
        &src,
        r#"
fn main() {
    process fdm;
    let a = box(10.0mm, 10.0mm, 10.0mm);
    let b = move(box(10.0mm, 10.0mm, 10.0mm), 10.0mm, 10.0mm, 0.0mm);
    let pair = fuse(a, b);
    emit pair;
}
"#,
    )
    .expect("write source");
    let out = dir.join("out");
    let (code, stdout, stderr) = export(&src, &out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    let all = format!("{stdout}\n{stderr}");
    assert!(all.contains("W0516"), "{all}");
    assert!(all.contains("not one closed surface"), "{all}");
    assert!(out.join("pair.3mf").is_file(), "{all}");
}

// Value: protects=a re-export replaces only a 3MF datum wrote: a slicer project saved into
// `<deliverable>.3mf` (supports, plates) is never overwritten — the export is refused with
// E0510 and the project kept byte for byte, nothing else written; fails_when=any file at the
// 3MF's path is replaced (the user's project lost) or datum's own 3MF is refused on re-export;
// why_new=outside review: slicers save projects into the 3MF they opened; seam=none (the CLI);
// no_claim=which slicers write their own Application metadata.
#[test]
fn a_reexport_replaces_its_own_3mf_but_never_a_slicer_project() {
    let dir = scratch("owner");
    let src = dir.join("knob.datum");
    std::fs::write(
        &src,
        "fn main() { process fdm; let knob = sphere(8mm); emit knob; }\n",
    )
    .expect("write source");
    let out = dir.join("out");
    let (code, stdout, stderr) = export(&src, &out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    let first = std::fs::read(out.join("knob.3mf")).expect("knob.3mf");
    // Datum's own 3MF is replaced (the same bytes again: deterministic).
    let (code, stdout, stderr) = export(&src, &out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert_eq!(std::fs::read(out.join("knob.3mf")).unwrap(), first);
    // A slicer saved its project into the file: the next export refuses to replace it.
    std::fs::write(out.join("knob.3mf"), b"PK slicer project").expect("project");
    std::fs::write(out.join("knob.stl"), b"OLD-STL").expect("old stl");
    let (code, stdout, stderr) = export(&src, &out);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stderr.contains("[E0510]"), "{stderr}");
    assert!(stderr.contains("not written by datum"), "{stderr}");
    assert_eq!(
        std::fs::read(out.join("knob.3mf")).unwrap(),
        b"PK slicer project"
    );
    assert_eq!(std::fs::read(out.join("knob.stl")).unwrap(), b"OLD-STL");
    // A symbolic link in its place (even a dangling one) is not datum's file either.
    #[cfg(unix)]
    {
        std::fs::remove_file(out.join("knob.3mf")).unwrap();
        std::os::unix::fs::symlink(dir.join("gone.3mf"), out.join("knob.3mf")).unwrap();
        let (code, stdout, stderr) = export(&src, &out);
        assert_eq!(code, Some(1), "{stdout}\n{stderr}");
        assert!(stderr.contains("not written by datum"), "{stderr}");
        assert!(std::fs::symlink_metadata(out.join("knob.3mf"))
            .unwrap()
            .file_type()
            .is_symlink());
    }
}
