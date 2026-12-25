// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The binary `.brep` format and the text writer against goldens/topo_bintools.json (oracle/topo_bintools.cpp): a
//! shape with every kind of geometry and some solids with and without a mesh, in every version of the format. The bytes
//! must be OCCT's.
use occt_testkit::golden;
use occt_topo::bin_tools::{self, FormatVersion};
use occt_topo::brep_tools;

/// FNV-1a, 64 bit, as the oracle prints it.
fn hash(b: &[u8]) -> String {
    let h = b.iter().fold(14695981039346656037u64, |h, c| (h ^ u64::from(*c)).wrapping_mul(1099511628211));
    h.to_string()
}

fn compare(name: &str) {
    let mut n = 0;
    for c in &golden(name) {
        let what = c["name"].as_str().unwrap();
        let s = brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
        let mesh = c["mesh"].as_bool().unwrap();
        let text = |s: &occt_topo::Shape| hash(brep_tools::write_with(s, mesh, mesh).as_bytes());
        assert_eq!(text(&s), c["text"].as_str().unwrap(), "{what}: the text, mesh {mesh}");
        let versions = [FormatVersion::V1, FormatVersion::V2, FormatVersion::V3, FormatVersion::V4];
        for (v, g) in versions.into_iter().zip(c["versions"].as_array().unwrap()) {
            let b = bin_tools::write(&s, mesh, mesh, v);
            assert_eq!(b.len() as u64, g[0].as_u64().unwrap(), "{what} {v:?}: the number of bytes");
            assert_eq!(hash(&b), g[1].as_str().unwrap(), "{what} {v:?}: the bytes");
            // What is read is what OCCT reads. The faces of the first version need BRepTools::Update.
            match bin_tools::read(&b) {
                Err(occt_topo::Error::NotImplemented(_)) if v == FormatVersion::V1 => {}
                r => assert_eq!(text(&r.unwrap()), g[2].as_str().unwrap(), "{what} {v:?}: read"),
            }
            // A file that ends too early is an error, wherever it ends.
            for end in (0..b.len()).step_by(b.len() / 40 + 1) {
                assert!(bin_tools::read(&b[..end]).is_err(), "{what} {v:?}: cut at {end}");
            }
            n += 1;
        }
    }
    eprintln!("{name}: {n} files, all bytes equal");
}

#[test]
fn topo_bintools() {
    compare("topo_bintools");
}

/// Primitives, parts of them, and prisms and revolutions of plates with holes.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn topo_bintools_bodies() {
    compare("topo_bintools_bodies");
}
