//! `datum configure --render <dir>`: a shaded picture of the part and its three plans with
//! the tunable arguments on them.

use std::collections::BTreeMap;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

const HINGE: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../examples/cabinet_hinge_mount.datum"
);
const FILES: [&str; 4] = ["front.png", "right.png", "top.png", "view3d.png"];

fn configure(dir: &Path, sets: &[&str]) -> Output {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_datum"));
    cmd.args(["configure", HINGE, "-o"])
        .arg(dir.join("tuned.gen.datum"))
        .arg("--render")
        .arg(dir.join("pictures"));
    for s in sets {
        cmd.args(["--set", s]);
    }
    cmd.output().expect("datum runs")
}

type Rgb = [u8; 3];

struct Picture {
    width: usize,
    pixels: Vec<Rgb>,
}

impl Picture {
    fn count(&self, want: impl Fn(&Rgb) -> bool) -> usize {
        self.pixels.iter().filter(|p| want(p)).count()
    }

    /// Width and height of the box around the pixels `want` takes.
    fn extent(&self, want: impl Fn(&Rgb) -> bool) -> (usize, usize) {
        let at = |i: usize| (i % self.width, i / self.width);
        let hits: Vec<_> = (0..self.pixels.len())
            .filter(|i| want(&self.pixels[*i]))
            .map(at)
            .collect();
        let range = |v: Vec<usize>| match (v.iter().min(), v.iter().max()) {
            (Some(a), Some(b)) => b - a + 1,
            _ => 0,
        };
        (
            range(hits.iter().map(|p| p.0).collect()),
            range(hits.iter().map(|p| p.1).collect()),
        )
    }
}

/// Read an 8-bit RGB PNG whose rows are stored unfiltered, checking its chunks on the way.
fn read_png(path: &Path) -> Picture {
    let bytes = std::fs::read(path).expect("the PNG");
    let mut rest = bytes
        .strip_prefix(b"\x89PNG\r\n\x1a\n")
        .expect("a PNG signature");
    let mut chunks: BTreeMap<Vec<u8>, Vec<u8>> = BTreeMap::new();
    while !rest.is_empty() {
        let len = u32::from_be_bytes(rest[..4].try_into().expect("length")) as usize;
        let mut crc = flate2::Crc::new();
        crc.update(&rest[4..8 + len]);
        assert_eq!(rest[8 + len..12 + len], crc.sum().to_be_bytes());
        chunks
            .entry(rest[4..8].to_vec())
            .or_default()
            .extend(&rest[8..8 + len]);
        rest = &rest[12 + len..];
    }
    let head = &chunks[b"IHDR".as_slice()];
    let number = |i: usize| u32::from_be_bytes(head[i..i + 4].try_into().expect("size")) as usize;
    let (width, height) = (number(0), number(4));
    assert_eq!(head[8..], [8, 2, 0, 0, 0], "8-bit RGB");
    assert!(chunks.contains_key(b"IEND".as_slice()));
    let mut raw = Vec::new();
    flate2::read::ZlibDecoder::new(chunks[b"IDAT".as_slice()].as_slice())
        .read_to_end(&mut raw)
        .expect("image data");
    let rows = raw.chunks_exact(1 + 3 * width);
    assert_eq!(rows.len(), height);
    let pixels = rows
        .flat_map(|row| {
            assert_eq!(row[0], 0, "unfiltered");
            row[1..].as_chunks::<3>().0.iter().copied()
        })
        .collect();
    Picture { width, pixels }
}

fn pictures(dir: &Path, sets: &[&str]) -> BTreeMap<&'static str, Picture> {
    let out = configure(dir, sets);
    let (said, err) = (
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    );
    assert_eq!(out.status.code(), Some(0), "{err}");
    let folder = dir.join("pictures");
    let mut written: Vec<PathBuf> = std::fs::read_dir(&folder)
        .expect("a folder")
        .map(|e| e.expect("entry").path())
        .collect();
    written.sort();
    assert_eq!(written, FILES.map(|f| folder.join(f)));
    for f in &written {
        assert!(said.contains(&format!("wrote {}", f.display())), "{said}");
    }
    FILES.map(|f| (f, read_png(&folder.join(f)))).into()
}

fn is_dimension(p: &Rgb) -> bool {
    p[2] > 140 && p[0] < 20
}
fn is_outline(p: &Rgb) -> bool {
    *p == [40, 40, 40]
}

#[test]
fn the_hinge_is_drawn_with_its_arguments() {
    let dir = tempfile::tempdir().expect("tempdir");
    let at_default = pictures(dir.path(), &[]);

    // The part fills the shaded picture and has light and black borders.
    let solid = &at_default["view3d.png"];
    let total = solid.pixels.len();
    let drawn = total - solid.count(|p| *p == [255, 255, 255]);
    assert!(
        drawn * 4 > total && drawn < total,
        "{drawn} of {total} drawn"
    );
    let shades: std::collections::BTreeSet<_> = solid.pixels.iter().collect();
    assert!(shades.len() > 20, "{} colours", shades.len());
    assert!(solid.count(|p| *p == [0, 0, 0]) > 1000);

    // The plate is 60 x 56 x 7 mm.
    for (name, width, height) in [
        ("top.png", 60.0, 56.0),
        ("front.png", 60.0, 7.0),
        ("right.png", 56.0, 7.0),
    ] {
        let plan = &at_default[name];
        let (w, h) = plan.extent(is_outline);
        let (want, got) = (width / height, w as f64 / h as f64);
        assert!(
            (got / want - 1.0).abs() < 0.05,
            "{name}: the outline is {w} x {h} pixels"
        );
        assert!(w >= 300, "{name}: the part is {w} pixels wide");
        assert!(plan.count(is_dimension) > 500, "{name} has no dimensions");
    }

    // A longer plate is a longer picture of the plate.
    let longer = pictures(dir.path(), &["plate_len=90mm"]);
    let (w, h) = longer["top.png"].extent(is_outline);
    assert!(
        (w as f64 / h as f64 - 90.0 / 56.0).abs() < 0.05,
        "{w} x {h}"
    );
}

/// `--render` never writes the wrapper, and a part that cannot be built no pictures.
#[test]
fn values_the_part_forbids_draw_nothing() {
    let dir = tempfile::tempdir().expect("tempdir");
    let out = configure(dir.path(), &["base_thick=20mm"]);
    let err = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(1), "{err}");
    assert!(
        err.contains("requirement does not hold: base_thick < channel_thick"),
        "{err}"
    );
    assert!(err.contains("E0402"), "{err}");
    assert!(err.contains("cabinet_hinge_mount.datum:"), "{err}");
    assert_eq!(
        std::fs::read_dir(dir.path()).expect("folder").count(),
        0,
        "nothing is written"
    );
}
