//! The files a design imports (STEP, STL), as a cached verdict knows them again.
//!
//! What was proven with such a file holds for its bytes. A STEP file may name other files, and
//! then the kernel reads those too ([`names_other_files`]): the bytes of the file alone do not say
//! what was proven, so a cache stands down for the run ([`fingerprints`]).

use datum_core::ir::Design;

use crate::gate_cache::sha_hex;

/// The imported files of a design: what the key of a cached verdict holds of them.
#[derive(Clone, Debug, Default)]
pub(crate) struct Fingerprints {
    /// The path of each and the SHA-256 of what is in it.
    pub contents: Vec<(String, String)>,
    /// Each file as it was then: a verdict is not stored when one changed since
    /// ([`changed_asset`]).
    pub stamps: Vec<(String, FileStamp)>,
}

/// `Err` (which file, and why) when one cannot be fingerprinted whole ([`asset_digest`]): no
/// verdict about this design may be stored or reused.
pub(crate) fn fingerprints(design: &Design) -> Result<Fingerprints, String> {
    let mut all = Fingerprints::default();
    for a in &design.imported_assets {
        let (content, stamp) =
            asset_digest(a).map_err(|why| format!("the imported `{}` {why}", a.path))?;
        all.contents.push((a.path.clone(), content));
        all.stamps.push((a.path.clone(), stamp));
    }
    Ok(all)
}

/// The content digest of an imported asset, read through the import's own guard (`datum_core`'s
/// build-time asset gate): a regular file (a FIFO or a device is never opened: the read could
/// block), inside the project root the loader recorded (a symlink swapped in since cannot
/// point the read elsewhere). `Err` (why) when the asset cannot be fingerprinted WHOLE: the
/// guard refuses it, it cannot be read, it changed while it was read, or it is a STEP file
/// that names other files ([`names_other_files`]: the kernel's import reads those too, and no
/// key holds their bytes). With the digest, the file's [`FileStamp`] from before the read.
fn asset_digest(asset: &datum_core::ir::ImportedAsset) -> Result<(String, FileStamp), String> {
    let path = std::path::Path::new(&asset.path);
    let meta = std::fs::metadata(path).map_err(|e| format!("cannot be read: {e}"))?;
    if !meta.is_file() {
        return Err("is not a regular file".into());
    }
    let stamp = FileStamp::of(&meta);
    if let Some(root) = &asset.root {
        let real = std::fs::canonicalize(path).map_err(|e| format!("cannot be resolved: {e}"))?;
        if datum_core::module::asset_escapes_root(std::path::Path::new(root), &real) {
            return Err("resolves outside the project root".into());
        }
    }
    let bytes = std::fs::read(path).map_err(|e| format!("cannot be read: {e}"))?;
    if FileStamp::now(path).as_ref() != Some(&stamp) {
        return Err("changed while it was read".into());
    }
    if asset.format == datum_core::ir::AssetFormat::Step && names_other_files(&bytes) {
        return Err("references other files (STEP external references)".into());
    }
    Ok((sha_hex(&bytes), stamp))
}

/// What an imported asset's file looked like: its size, its modification time and (unix)
/// its device, inode and status-change time. A file replaced (renamed over) or rewritten
/// since differs — the run's geometry may then have read other bytes than its key holds.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct FileStamp {
    len: u64,
    modified: Option<std::time::SystemTime>,
    #[cfg(unix)]
    node: (u64, u64, i64, i64),
}

impl FileStamp {
    fn of(meta: &std::fs::Metadata) -> FileStamp {
        #[cfg(unix)]
        use std::os::unix::fs::MetadataExt as _;
        FileStamp {
            len: meta.len(),
            modified: meta.modified().ok(),
            #[cfg(unix)]
            node: (meta.dev(), meta.ino(), meta.ctime(), meta.ctime_nsec()),
        }
    }

    /// The stamp of `path` now; `None` when it cannot be read.
    fn now(path: &std::path::Path) -> Option<FileStamp> {
        std::fs::metadata(path).ok().map(|m| FileStamp::of(&m))
    }
}

/// The first asset of `stamps` whose file is no longer as it was fingerprinted.
pub(crate) fn changed_asset(stamps: &[(String, FileStamp)]) -> Option<&str> {
    stamps
        .iter()
        .find(|(path, stamp)| FileStamp::now(std::path::Path::new(path)).as_ref() != Some(stamp))
        .map(|(path, _)| path.as_str())
}

/// The STEP entity keywords through which OpenCASCADE's STEP reader loads ANOTHER file
/// (OCCT 7.9, `STEPConstruct_ExternRefs::LoadExternRefs`, followed by
/// `STEPCAFControl_Reader::Transfer`; the plain `STEPControl_Reader` follows none). Every
/// external reference it resolves goes through an entity of one of two types:
///
/// - `StepBasic_DocumentFile` — `DOCUMENT_FILE`, AP214 short name `DCMFL` — the file an
///   `APPLIED_DOCUMENT_REFERENCE` names (directly, or through the product definition below);
///   the type has no subtypes;
/// - `StepBasic_ProductDefinitionWithAssociatedDocuments` —
///   `PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS`, short name `PDWAD` — whose documents'
///   names are file names (any `DOCUMENT`, not only a `DOCUMENT_FILE`).
///
/// The reader knows an entity only by its keyword (`RWStepAP214_ReadWriteModule::CaseStep`,
/// long or short name, no complex instance maps to either type), and its lexer takes a keyword
/// as one unbroken run of letters, digits and `_` — so a file that loads another holds one of
/// these words verbatim. OCCT 7.9 matches keywords case-sensitively (a lowercase spelling loads
/// nothing); the scan still ignores case, so a reader that folds it cannot slip past.
const FILE_REFERENCE_KEYWORDS: [&[u8]; 4] = [
    b"DOCUMENT_FILE",
    b"DCMFL",
    b"PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS",
    b"PDWAD",
];

/// Whether STEP `bytes` may load another file: they hold one of the
/// [`FILE_REFERENCE_KEYWORDS`] in any case, anywhere in the file (a match in a name, a string
/// or a comment only turns the caches off for the run). One pass over the bytes: only a `D` or
/// a `P` is compared further.
fn names_other_files(bytes: &[u8]) -> bool {
    bytes.iter().enumerate().any(|(i, b)| {
        let first = b.to_ascii_uppercase();
        (first == b'D' || first == b'P')
            && FILE_REFERENCE_KEYWORDS.iter().any(|k| {
                k[0] == first
                    && bytes
                        .get(i..i + k.len())
                        .is_some_and(|w| w.eq_ignore_ascii_case(k))
            })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An imported asset at `path` (a descriptor as the rooted loader leaves it).
    fn asset(path: &std::path::Path, root: &std::path::Path) -> datum_core::ir::ImportedAsset {
        datum_core::ir::ImportedAsset {
            path: path.to_string_lossy().into_owned(),
            format: datum_core::ir::AssetFormat::Step,
            content_hash: None,
            root: Some(root.to_string_lossy().into_owned()),
            span: datum_core::Span::new(0, 1),
        }
    }

    // Value: protects=the verdict key's asset fingerprint covers EVERYTHING the import reads,
    // read only through the import's own guard: a STEP that names other files, a FIFO and a
    // symlink out of the project root stand the cache down instead of being keyed, and a file
    // replaced since it was fingerprinted stores nothing; fails_when=a STEP with external
    // references is keyed by its own bytes only (a changed referenced component serves a
    // stale PASS), the digest opens a FIFO (the command blocks) or follows a symlink out of
    // the root, or a verdict on a file replaced mid-run is stored under the old revision's
    // key; why_new=reviews found the digest reading assets unguarded, blind to STEP external
    // references and to a replacement during the run; seam=none; no_claim=the import's own
    // handling of those files (geom.rs's E0445 / E0458, the kernel's ExternRefs), and a file
    // replaced before the digest is taken.
    #[cfg(unix)]
    #[test]
    fn an_asset_is_fingerprinted_whole_through_the_import_guard() {
        let dir = tempfile::tempdir().expect("dir");
        let root = std::fs::canonicalize(dir.path()).expect("root");
        let plain = root.join("plain.step");
        std::fs::write(
            &plain,
            "ISO-10303-21;\nDATA;\n#1=PRODUCT('a','a','',());\nENDSEC;\n",
        )
        .expect("write");
        let (digest, stamp) = asset_digest(&asset(&plain, &root)).expect("a plain STEP is keyed");
        assert_eq!(digest, sha_hex(&std::fs::read(&plain).expect("read")));
        // Replaced since it was fingerprinted (another revision renamed over it, the same
        // size): its verdict is not stored.
        let stamps = [(plain.to_string_lossy().into_owned(), stamp)];
        assert_eq!(changed_asset(&stamps), None, "unchanged");
        let next = root.join("next.step");
        std::fs::write(
            &next,
            "ISO-10303-21;\nDATA;\n#1=PRODUCT('b','b','',());\nENDSEC;\n",
        )
        .expect("write");
        std::fs::rename(&next, &plain).expect("replace");
        assert_eq!(changed_asset(&stamps), Some(stamps[0].0.as_str()));

        let external = root.join("external.step");
        std::fs::write(
            &external,
            "ISO-10303-21;\nDATA;\n#7=Document_File('part.stp','',#8,#9,'',());\nENDSEC;\n",
        )
        .expect("write");
        let why = asset_digest(&asset(&external, &root)).expect_err("names another file");
        assert!(why.contains("references other files"), "{why}");

        let fifo = root.join("fifo.step");
        let c = std::ffi::CString::new(fifo.to_string_lossy().as_bytes()).expect("path");
        // SAFETY: a plain system call on a NUL-terminated path this test owns.
        assert_eq!(unsafe { libc::mkfifo(c.as_ptr(), 0o600) }, 0, "mkfifo");
        let why = asset_digest(&asset(&fifo, &root)).expect_err("a FIFO is never opened");
        assert!(why.contains("not a regular file"), "{why}");

        let outside = tempfile::tempdir().expect("dir");
        let target = outside.path().join("secret.step");
        std::fs::write(&target, "ISO-10303-21;").expect("write");
        let link = root.join("link.step");
        std::os::unix::fs::symlink(&target, &link).expect("symlink");
        let why = asset_digest(&asset(&link, &root)).expect_err("outside the root");
        assert!(why.contains("outside the project root"), "{why}");
    }

    /// A minimal STEP file whose DATA section holds `records`.
    fn step_with(records: &str) -> Vec<u8> {
        format!(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #7=PRODUCT('part','part','',(#8));\n{records}\nENDSEC;\nEND-ISO-10303-21;\n"
        )
        .into_bytes()
    }

    /// Whether the STEP file of `records(keyword)` names other files, for `keyword` in upper,
    /// lower and mixed case — one verdict per spelling.
    fn named_in_every_case(keyword: &str, records: impl Fn(&str) -> String) -> Vec<bool> {
        let mixed: String = keyword
            .chars()
            .enumerate()
            .map(|(i, c)| {
                if i % 2 == 0 {
                    c.to_ascii_lowercase()
                } else {
                    c
                }
            })
            .collect();
        [keyword.to_string(), keyword.to_ascii_lowercase(), mixed]
            .iter()
            .map(|k| names_other_files(&step_with(&records(k))))
            .collect()
    }

    // Value: protects=a STEP whose APPLIED_DOCUMENT_REFERENCE names a `DOCUMENT_FILE` (the
    // reference OCCT writes) stands the verdict cache down, in any case; fails_when=the scan
    // misses the long keyword (a changed referenced file serves a stale verdict);
    // why_new=the scan's keyword set grew (DCMFL, PDWAD); seam=none; no_claim=OCCT's
    // resolution of the reference (cli_verdict_cache_external_refs.rs runs it).
    #[test]
    fn a_document_file_names_another_file() {
        let found = named_in_every_case("DOCUMENT_FILE", |k| {
            format!(
                "#53={k}('extpart.stp','',$,#54,'',$);\n\
                 #60=APPLIED_DOCUMENT_REFERENCE(#53,'',(#27));"
            )
        });
        assert_eq!(found, [true; 3]);
    }

    // Value: protects=the AP214 SHORT name of a document file, `DCMFL`, stands the cache down
    // like `DOCUMENT_FILE` (OCCT resolves it alike); fails_when=only the long keyword is
    // scanned (the reviewer's stale PASS: main.stp unchanged, its referenced part grown into
    // a collision); why_new=review finding p1/outside-voice#3; seam=none; no_claim=OCCT's
    // resolution of the reference (cli_verdict_cache_external_refs.rs runs it).
    #[test]
    fn the_short_name_dcmfl_names_another_file() {
        let found = named_in_every_case("DCMFL", |k| {
            format!(
                "#53={k}('extpart.stp','',$,#54,'',$);\n\
                 #60=APPLIED_DOCUMENT_REFERENCE(#53,'',(#27));"
            )
        });
        assert_eq!(found, [true; 3]);
    }

    // Value: protects=a product definition WITH ASSOCIATED DOCUMENTS (AP203: its documents'
    // names are file names OCCT loads, a plain DOCUMENT, no DOCUMENT_FILE anywhere) stands the
    // cache down; fails_when=only document-file keywords are scanned; why_new=review finding
    // p1/outside-voice#3; seam=none; no_claim=OCCT's resolution of the reference
    // (cli_verdict_cache_external_refs.rs runs it).
    #[test]
    fn a_product_definition_with_associated_documents_names_another_file() {
        let found = named_in_every_case("PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS", |k| {
            format!(
                "#27={k}('design','',#28,#31,(#45));\n\
                 #45=DOCUMENT('','extpart.stp',$,#46);"
            )
        });
        assert_eq!(found, [true; 3]);
    }

    // Value: protects=the short name `PDWAD` of that product definition stands the cache down
    // too; fails_when=only its long keyword is scanned; why_new=review finding
    // p1/outside-voice#3; seam=none; no_claim=OCCT's resolution of the reference
    // (cli_verdict_cache_external_refs.rs runs it).
    #[test]
    fn the_short_name_pdwad_names_another_file() {
        let found = named_in_every_case("PDWAD", |k| {
            format!(
                "#27={k}('design','',#28,#31,(#45));\n\
                 #45=DOCUMENT('','extpart.stp',$,#46);"
            )
        });
        assert_eq!(found, [true; 3]);
    }

    // Value: protects=a self-contained STEP keeps its verdicts cached (documents, document
    // types and document references that name no file are not references), and a keyword is
    // found at either end of the bytes but not as a cut-off prefix; fails_when=the scan
    // widens to every document entity (the cache stands down for files OCCT reads alone) or
    // reads past the end; why_new=the hand-written one-pass scan; seam=none; no_claim=none.
    #[test]
    fn a_self_contained_step_names_no_other_file() {
        let alone = step_with(
            "#27=PRODUCT_DEFINITION('design','',#28,#31);\n#45=DOCUMENT('','spec',$,#46);\n\
             #46=DOCUMENT_TYPE('');\n#60=APPLIED_DOCUMENT_REFERENCE(#45,'',(#27));\n\
             #61=PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENT('x');",
        );
        assert!(!names_other_files(&alone));
        for bytes in [&b"PDWAD"[..], b"(DCMFL", b"x document_file", b"Pdwad("] {
            assert!(
                names_other_files(bytes),
                "{:?}",
                String::from_utf8_lossy(bytes)
            );
        }
        for bytes in [&b"PDWA"[..], b"DCMF", b"DOCUMENT_FIL", b"", b"D", b"P"] {
            assert!(
                !names_other_files(bytes),
                "{:?}",
                String::from_utf8_lossy(bytes)
            );
        }
    }
}
