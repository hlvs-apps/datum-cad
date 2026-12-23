//! What is told about a text on a part (`W0540` mirrored, `W0541` loose centres), by every command
//! that builds geometry, with the caches on.
#![cfg(feature = "occt")]

use std::path::Path;
use std::process::Command;

/// Run `datum` in `dir` with its caches there: the exit code, stdout and stderr.
fn datum(dir: &Path, args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .current_dir(dir)
        .args(args)
        .env("DATUM_GEOM_CACHE", dir.join("geometry"))
        .env("DATUM_GATE_CACHE", dir.join("verdicts"))
        .output()
        .expect("run datum");
    let text = |bytes: &[u8]| String::from_utf8_lossy(bytes).into_owned();
    (out.status.code(), text(&out.stdout), text(&out.stderr))
}

fn project(source: &str) -> tempfile::TempDir {
    let dir = tempfile::tempdir().expect("a folder");
    std::fs::write(dir.path().join("tag.datum"), source).expect("the design");
    dir
}

/// A tag with a long text cut right through it, and its mirrored twin.
const TAGS: &str = "
    fn tag() -> Solid {
        let letters = extrude(text_profile(\"MOTOR 0815\", 10mm), 5mm, datum_z());
        return cut(box(110mm, 20mm, 3mm), move(letters, 55mm, 10mm, -1mm));
    }
    fn main() {
        process fdm;
        let right = tag();
        let left = mirror(tag(), 1, 0, 0);
        right.name = \"right\";
        left.name = \"left\";
        obligation(volume(right) > 1mm * 1mm * 1mm, fdm);
        emit assembly(right, left);
    }";

// Value: protects=a text that cannot be read or that loses its centres is told by every command that
// builds the part, the second time from the caches as the first time, and never fails it;
// fails_when=a command drops the warnings of the build, or a result from a cache is not measured;
// why_new=W0540 and W0541 are new; no_claim=`assembly` and `robot-plan`, which drop build warnings
#[test]
fn every_command_warns_the_first_time_and_from_the_cache() {
    let dir = project(TAGS);
    let dir = dir.path();
    let (code, _, err) = datum(dir, &["check", "tag.datum"]);
    assert_eq!(code, Some(0), "{err}");
    let count = |err: &str, code: &str| err.matches(code).count();
    assert_eq!(
        (count(&err, "W0540"), count(&err, "W0541")),
        (1, 0),
        "{err}"
    );
    assert!(
        err.contains("the text \"MOTOR 0815\" comes out mirrored"),
        "{err}"
    );
    for args in [
        &["build", "tag.datum", "-o", "tag.step"][..],
        &["verify", "tag.datum"],
        &["draw", "tag.datum", "-o", "tag.svg"],
        &["export", "tag.datum", "-o", "parts"],
        &["inspect", "tag.datum"],
    ] {
        let first = datum(dir, args);
        assert_eq!(first.0, Some(0), "{args:?}: {}", first.2);
        assert_eq!(count(&first.2, "W0540"), 1, "{args:?}: {}", first.2);
        for part in ["right", "left"] {
            let told = format!(
                "the centres of `O`, `R`, `0`, `8` fall out of part `{part}`: the text \
                 \"MOTOR 0815\" is cut right through it"
            );
            assert!(first.2.contains(&told), "{args:?}: {}", first.2);
        }
        assert_eq!(count(&first.2, "W0541"), 2, "{args:?}: {}", first.2);
        assert_eq!(datum(dir, args), first, "{args:?}");
    }
    let kept = std::fs::read_dir(dir.join("geometry")).expect("the cache");
    assert!(kept.count() > 0);
}

// Value: protects=a laser plate that would lose a centre is refused once, not refused and warned;
// fails_when=the plate is built and warned about before it is judged; why_new=W0541 is new;
// no_claim=`draw`, which refuses no plate and so warns
#[test]
fn a_laser_plate_is_refused_and_not_warned() {
    let plate = |text: &str| {
        format!(
            "fn main() {{ process laser_cut {{ kerf: 0.1mm }};
                 let letters = extrude(text_profile(\"{text}\", 10mm), 5mm, datum_z());
                 emit cut(box(60mm, 20mm, 3mm), move(letters, 30mm, 10mm, -1mm)); }}"
        )
    };
    for (text, code) in [("IT", 0), ("OK", 1)] {
        let dir = project(&plate(text));
        for args in [
            &["build", "tag.datum", "-o", "tag.dxf"][..],
            &["verify", "tag.datum"],
            &["export", "tag.datum", "-o", "parts"],
        ] {
            let (exit, _, err) = datum(dir.path(), args);
            assert_eq!(exit, Some(code), "{text} {args:?}: {err}");
            assert_eq!(err.contains("E0512"), code == 1, "{text} {args:?}: {err}");
            assert!(!err.contains("W0541"), "{text} {args:?}: {err}");
        }
    }
}
