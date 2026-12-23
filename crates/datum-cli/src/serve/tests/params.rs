//! The parameter panel: pins reach the build, and Save writes what `--headless` writes.

use super::*;
use datum_view_proto::{ParamRow, Params};

impl Bench {
    pub(super) async fn open_panel(
        &self,
        pins: BTreeMap<String, String>,
    ) -> Result<(), SessionError> {
        let panel = Panel {
            function: None,
            output: self.path("tuned.gen.datum"),
            pins,
        };
        let open = Open {
            panel: Some(panel),
            ..self.plain()
        };
        self.session.open(open).await.map(|_| ())
    }

    async fn params(&self) -> Params {
        self.session.status().await.unwrap().params.unwrap()
    }

    async fn row(&self, name: &str) -> ParamRow {
        let params = self.params().await;
        params.rows.into_iter().find(|r| r.name == name).unwrap()
    }

    pub(super) fn last_call(&self) -> String {
        self.read("calls").lines().last().unwrap().to_string()
    }
}

/// `datum configure --headless` with these `--set`s, as `run_configure` does it.
fn headless(bench: &Bench, sets: &[(&str, &str)]) -> String {
    let (file, output) = (bench.path("design.datum"), bench.path("tuned.gen.datum"));
    std::fs::remove_file(&output).unwrap();
    let target = crate::configure::load(&file, None, &output)
        .unwrap_or_else(|fail| panic!("{}", fail.report));
    let sets = sets
        .iter()
        .map(|(name, value)| crate::parse_set(&format!("{name}={value}"), &target.model).unwrap())
        .collect();
    crate::configure::write_wrapper(&file, &output, &target, &sets)
        .unwrap_or_else(|fail| panic!("{}", fail.report));
    bench.read("tuned.gen.datum")
}

#[tokio::test]
async fn pins_reach_the_build_and_the_rows_show_the_result() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.show().await;
    assert!(
        bench.last_call().ends_with("--fn plate"),
        "{}",
        bench.last_call()
    );
    let h = bench.row("h").await;
    assert_eq!((h.value, h.formula.as_deref()), (Some(10.0), Some("w / 2")));
    assert_eq!(bench.row("turn").await.value, Some(90.0));

    let generation = bench
        .session
        .set_params(pins(&[("w", "30mm")]), false)
        .await
        .unwrap();
    // An agent's `show` keeps the user's pins.
    let shown = bench.show().await;
    assert!(shown.asked > generation);
    assert!(
        bench.last_call().ends_with("--fn plate --set w=30mm"),
        "{}",
        bench.last_call()
    );
    let w = bench.row("w").await;
    assert_eq!(
        (w.value, w.pin.as_deref(), w.range),
        (Some(30.0), Some("30mm"), Some([0.0, 40.0]))
    );
    assert_eq!(bench.row("h").await.value, Some(15.0));
}

#[tokio::test]
async fn a_wrong_pin_refuses_the_whole_change() {
    let bench = Bench::new().await;
    assert!(bench.open_panel(pins(&[("w", "3N")])).await.is_err());
    bench.open_panel(pins(&[("w", "30mm")])).await.unwrap();
    let generation = bench.show().await.status.generation;

    let change = pins(&[("w", "40mm"), ("turn", "5mm")]);
    assert!(bench.session.set_params(change, false).await.is_err());
    let status = bench.session.status().await.unwrap().build;
    assert_eq!(status.generation, generation);
    let turn = bench.row("turn").await;
    assert_eq!(turn.pin.as_deref(), Some("5mm"));
    assert!(turn.error.unwrap().contains("`turn` is an Angle"));
    assert_eq!(bench.row("w").await.error, None);
    // What is on screen cannot be saved, and the pins in force are still the old ones.
    assert!(bench.session.save_params().await.is_err());
    bench.show().await;
    assert!(
        bench.last_call().ends_with("--set w=30mm"),
        "{}",
        bench.last_call()
    );
}

#[tokio::test]
async fn save_writes_what_headless_writes_and_the_next_panel_takes_it_over() {
    let bench = Bench::new().await;
    for sets in [
        &[][..],
        &[("w", "30mm"), ("h", "7.5mm"), ("turn", "12.3deg")],
    ] {
        let _ = std::fs::remove_file(bench.path("tuned.gen.datum"));
        bench.open_panel(pins(sets)).await.unwrap();
        let path = soon(bench.session.save_params()).await.unwrap();
        assert_eq!(path, bench.path("tuned.gen.datum"));
        let saved = bench.read("tuned.gen.datum");
        assert_eq!(saved, headless(&bench, sets));

        // Opened again: the pins that differ from the defaults come back as pins.
        bench.open_panel(BTreeMap::new()).await.unwrap();
        let kept: BTreeMap<_, _> = bench
            .params()
            .await
            .rows
            .into_iter()
            .filter_map(|row| Some((row.name, row.pin?)))
            .collect();
        assert_eq!(kept, pins(sets));
    }
}

/// The wrapper is generated, so a source that moved on must not make it an obstacle: what still
/// fits comes back, the rest is named, and Save writes the file anew.
#[tokio::test]
async fn a_wrapper_from_before_an_edit_is_taken_over_as_far_as_it_fits() {
    let bench = Bench::new().await;
    bench
        .open_panel(pins(&[("w", "30mm"), ("turn", "45deg"), ("h", "7.5mm")]))
        .await
        .unwrap();
    soon(bench.session.save_params()).await.unwrap();
    bench.put(
        "design.datum",
        DESIGN
            .replace("w: Length", "width: Length")
            .replace("= w / 2", "= width / 2")
            .replace("box(w, w, h)", "box(width, width, h)")
            .as_bytes(),
    );
    let panel = Panel {
        function: Some("plate".into()),
        output: bench.path("tuned.gen.datum"),
        pins: BTreeMap::new(),
    };
    let open = Open {
        panel: Some(panel.clone()),
        ..bench.plain()
    };
    let lost = bench.session.open(open).await.unwrap().unwrap();
    assert!(lost.contains("dropped: w = 30mm"), "{lost}");
    let kept: Vec<_> = bench
        .params()
        .await
        .rows
        .into_iter()
        .filter_map(|row| Some((row.name, row.pin?)))
        .collect();
    let pin = |name: &str, value: &str| (name.to_string(), value.to_string());
    assert_eq!(kept, [pin("turn", "45deg"), pin("h", "7.5mm")]);
    // Left out of the build too, where its call would be wrong.
    bench.show().await;
    assert!(
        bench.last_call().contains("--wrapper"),
        "{}",
        bench.last_call()
    );
    soon(bench.session.save_params()).await.unwrap();
    assert!(bench.read("tuned.gen.datum").contains("turn: 45deg"));
    assert!(!bench.read("tuned.gen.datum").contains("w: 30mm"));

    // Somebody wrote into it: no longer ours.
    let more = format!("{}fn mine() {{}}\n", bench.read("tuned.gen.datum"));
    bench.put("tuned.gen.datum", more.as_bytes());
    let open = Open {
        panel: Some(panel),
        ..bench.plain()
    };
    match bench.session.open(open).await {
        Err(SessionError::Refused(why)) => {
            assert!(why.starts_with("[E0479]") && !why.contains("-o"), "{why}");
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(bench.read("tuned.gen.datum"), more);
}

/// The file holds the values of another part: the part can be shown and tuned, and only Save is
/// refused, until that other part is gone.
#[tokio::test]
async fn the_wrapper_of_another_part_is_replaced_only_when_that_is_gone() {
    let bench = Bench::new().await;
    let two = |other: &str| {
        let other = format!("fn {other}(w: Length = 20mm) -> Solid {{ return box(w, w, w); }}\n");
        bench.put("design.datum", format!("{DESIGN}{other}").as_bytes());
    };
    two("bracket");
    let panel = |function: &str, pins| Open {
        panel: Some(Panel {
            function: Some(function.into()),
            output: bench.path("tuned.gen.datum"),
            pins,
        }),
        ..bench.plain()
    };
    let session = &bench.session;
    let bracket = panel("bracket", pins(&[("w", "42mm")]));
    session.open(bracket).await.unwrap();
    soon(session.save_params()).await.unwrap();
    let tuned = bench.read("tuned.gen.datum");

    let plate = || panel("plate", BTreeMap::new());
    let lost = session.open(plate()).await.unwrap().unwrap();
    assert!(
        lost.contains("`bracket`") && lost.contains("refused"),
        "{lost}"
    );
    // Its `w` is not this part's.
    bench.show().await;
    assert_eq!(bench.row("w").await.pin, None);
    match soon(session.save_params()).await {
        Err(SessionError::Refused(why)) => assert!(
            why.starts_with("[E0479]") && why.contains("`bracket`") && !why.contains("-o"),
            "{why}"
        ),
        other => panic!("{other:?}"),
    }
    assert_eq!(bench.read("tuned.gen.datum"), tuned);

    // Gone from this design, but nobody can say what is in one that is being edited.
    two("angle");
    bench.put("other.datum", b"fn main() {}\nfn bracket(w: Length = 2");
    let lost = session.open(plate()).await.unwrap().unwrap();
    assert!(
        lost.contains("(`other.datum` has errors), so Save is refused"),
        "{lost}"
    );
    match soon(session.save_params()).await {
        Err(SessionError::Refused(why)) => assert!(
            why.starts_with("[E0479]") && why.contains("`other.datum` has errors"),
            "{why}"
        ),
        other => panic!("{other:?}"),
    }
    assert_eq!(bench.read("tuned.gen.datum"), tuned);

    std::fs::remove_file(bench.path("other.datum")).unwrap();
    let lost = session.open(plate()).await.unwrap().unwrap();
    assert!(lost.contains("Save replaces them"), "{lost}");
    soon(session.save_params()).await.unwrap();
    assert!(bench
        .read("tuned.gen.datum")
        .contains("fn plate_configured"));
}

#[tokio::test]
async fn a_file_of_the_user_is_never_overwritten() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.put("tuned.gen.datum", b"fn mine() {}\n");
    match soon(bench.session.save_params()).await {
        Err(SessionError::Refused(why)) => {
            assert!(
                why.starts_with("[E0479]") && !why.contains('\u{1b}'),
                "{why}"
            );
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(bench.read("tuned.gen.datum"), "fn mine() {}\n");
}

// Value: protects=the panel's Save writes no wrapper for pins that break the part's own require;
// fails_when=the check moves out of write_wrapper into the headless caller only, or is dropped;
// why_new=cli_build.rs covers only `--headless`; seam=none; no_claim=ensure/connect codes (cli_build)
/// Save is refused for values the part rejects, as `--headless` refuses them; values it accepts
/// still save.
#[tokio::test]
async fn save_is_refused_for_values_the_part_rejects() {
    let bench = Bench::new().await;
    let guarded = DESIGN.replace("    return box", "    require(w <= 40mm);\n    return box");
    bench.put("design.datum", guarded.as_bytes());
    bench.open_panel(pins(&[("w", "50mm")])).await.unwrap();
    match soon(bench.session.save_params()).await {
        Err(SessionError::Refused(why)) => assert!(
            why.contains("E0402")
                && why.contains("no wrapper was written")
                && !why.contains('\u{1b}'),
            "{why}"
        ),
        other => panic!("{other:?}"),
    }
    assert!(!bench.path("tuned.gen.datum").exists());

    bench.open_panel(pins(&[("w", "30mm")])).await.unwrap();
    soon(bench.session.save_params()).await.unwrap();
    assert!(bench.read("tuned.gen.datum").contains("w: 30mm"));
}

/// Nothing stops the compiler in the middle of a slow design, so a quick slider must not start it
/// again and again beside itself: the values that were overtaken are never read, the last are.
#[tokio::test]
async fn while_the_compiler_reads_only_the_newest_values_wait() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    // The compiler looks for an earlier wrapper before anything else, and is held there.
    let reading = bench.pause_point("tuned.gen.datum");
    let set = |w: &'static str| {
        bench
            .session
            .set_params([("w".into(), w.into())].into(), false)
    };
    set("30mm").await.unwrap();
    let first = reading.reached().await;
    for w in ["31mm", "32mm", "33mm"] {
        set(w).await.unwrap();
    }
    // Time for a compiler that should not be there to get as far as the first one.
    tokio::time::sleep(Duration::from_millis(50)).await;
    #[cfg(target_os = "linux")]
    {
        let pipe = bench.path("tuned.gen.datum");
        let open = std::fs::read_dir("/proc/self/fd").unwrap().flatten();
        let open = open.filter(|fd| std::fs::read_link(fd.path()).is_ok_and(|to| to == pipe));
        assert_eq!(open.count(), 2, "this test's end and that of one compiler");
    }
    // Another pipe for the next one: the first compiler may have its end open a little longer.
    std::fs::remove_file(bench.path("tuned.gen.datum")).unwrap();
    let reading = bench.pause_point("tuned.gen.datum");
    first.release();
    reading.reached().await.release();
    soon(async {
        while bench.session.scene().await.is_none() {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await;
    let calls = bench.read("calls");
    assert_eq!(calls.lines().count(), 1, "{calls}");
    assert!(calls.trim_end().ends_with("--set w=33mm"), "{calls}");
}

/// The limit of a build is for all of it, the reading of its parameters too.
#[tokio::test]
async fn a_build_that_hangs_while_the_compiler_reads_is_given_up() {
    let bench = Bench::with(|cfg| cfg.build_timeout = Duration::from_secs(2)).await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    let reading = bench.pause_point("tuned.gen.datum");
    let state = bench.state();
    let (state, held) = tokio::join!(state, reading.reached());
    assert_eq!(state, BuildState::TimedOut { seconds: 2.0 });
    held.release();
    std::fs::remove_file(bench.path("tuned.gen.datum")).unwrap();
    bench.show().await;
}

#[tokio::test]
async fn a_pin_whose_parameter_is_gone_is_dropped() {
    let bench = Bench::new().await;
    bench
        .open_panel(pins(&[("turn", "45deg"), ("w", "30mm")]))
        .await
        .unwrap();
    bench.put(
        "design.datum",
        DESIGN.replace("turn: Angle = 90deg, ", "").as_bytes(),
    );
    bench.show().await;
    assert!(
        bench.last_call().ends_with("--fn plate --set w=30mm"),
        "{}",
        bench.last_call()
    );
    let names: Vec<_> = bench
        .params()
        .await
        .rows
        .into_iter()
        .map(|r| r.name)
        .collect();
    assert_eq!(names, ["w", "h"]);
}
