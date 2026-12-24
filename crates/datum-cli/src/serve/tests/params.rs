//! The parameter panel: pins reach the build, and Save writes what `--headless` writes.

use super::tabs::Browser;
use super::*;
use datum_view_proto::{ClientMsg, ParamChange, ParamRow, Params, ParamsOf, ServerMsg, Trigger};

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

    /// What the build on screen has and the source has not.
    async fn tried(&self) -> Vec<(String, Option<String>, String)> {
        let build = self.session.status().await.unwrap().build;
        let said = |c: ParamChange| (c.name, c.from, c.to);
        build.tried.into_iter().map(said).collect()
    }

    /// Wait until no build runs, and none waits.
    async fn at_rest(&self) -> u64 {
        soon(async {
            loop {
                let build = self.session.status().await.unwrap().build;
                if !matches!(build.state, BuildState::Running { .. }) {
                    return build.generation;
                }
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
        })
        .await
    }

    async fn set(&self, w: &str, live: bool) -> u64 {
        let pins = pins(&[("w", w)]);
        self.session.set_params(pins, live).await.unwrap()
    }

    /// The user sends these values from the panel, and the agent gets them.
    async fn ask_for(&self, id: &str, values: &[(&str, &str)]) {
        let parameters = values.iter().map(|(name, to)| ParamChange {
            name: name.to_string(),
            source: None,
            from: None,
            to: to.to_string(),
            formula: None,
        });
        let message = ViewerMessage {
            text: String::new(),
            picks: vec![],
            parameters: parameters.collect(),
            ..message(id, 0)
        };
        self.session.send_message(message).await.unwrap();
        let claim = self.session.inbox(Duration::ZERO).await.unwrap();
        assert_eq!(claim.confirm().len(), 1);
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
            assert!(why.starts_with("[E0479]") && !why.contains(" -o"), "{why}");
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
            why.starts_with("[E0479]") && why.contains("`bracket`") && !why.contains(" -o"),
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

    // Nor is a text that somebody changed in a wrapper, though the numbers around it are taken over.
    let part = "struct Tag { t: Length, mark: Text }\n\
                fn tag(t: Length = 2mm, mark: Text = \"-\") -> Tag { return Tag { t: t, mark: mark }; }\n\
                fn plate(w: Length = 9mm, c: Tag = tag(mark: \"A\")) -> Solid { return box(w, w, c.t); }\n\
                fn main() { process fdm; emit plate(); }\n";
    bench.put("design.datum", part.as_bytes());
    std::fs::remove_file(bench.path("tuned.gen.datum")).unwrap();
    bench.open_panel(BTreeMap::new()).await.unwrap();
    soon(bench.session.save_params()).await.unwrap();
    let edited = bench.read("tuned.gen.datum").replace("\"A\"", "\"B\"");
    assert!(edited.contains("mark: \"B\""), "{edited}");
    bench.put("tuned.gen.datum", edited.as_bytes());
    let saved = soon(bench.session.save_params()).await.map(|_| ());
    let opened = bench.open_panel(BTreeMap::new()).await;
    for refused in [saved, opened] {
        match refused {
            Err(SessionError::Refused(why)) => assert!(
                why.starts_with("[E0479]") && why.contains("`c.mark = \"B\"`"),
                "{why}"
            ),
            other => panic!("{other:?}"),
        }
    }
    assert_eq!(bench.read("tuned.gen.datum"), edited);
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

/// A design of two calls and a context, the way real ones are written.
const MACHINE: &str = "\
struct Cfg { wall: Length }
/// Of the walls.
context c: Cfg = cfg();
fn cfg(tb: Length = 3mm) -> Cfg { return Cfg { wall: tb }; }
fn main() { process fdm; emit plate(30mm); }
fn plate(w: Length = 20mm, h: Length = w / 2) -> Solid {
    return box(w, w, h + c.wall);
}
";

// Value: protects=opening a design gives a panel with the rows of all of it, their headings, places
// and values, its pins reach the build under the row's key, and a design without rows has none;
// fails_when=`open` without a function brings no rows or the build gets `--fn`; why_new=there was
// no panel for a whole design; seam=fake child; no_claim=which rows there are (datum-core tune)
#[tokio::test]
async fn a_whole_design_has_a_panel_when_it_has_parameters() {
    let bench = Bench::new().await;
    bench.put("design.datum", MACHINE.as_bytes());
    bench.show().await;
    assert!(!bench.last_call().contains("--fn") && !bench.last_call().contains("--set"));
    let params = bench.params().await;
    assert_eq!(params.of, ParamsOf::Design);
    let tb = bench.row("c.tb").await;
    let (heading, name) = tb.group.unwrap();
    assert!(heading.contains('c') && name == "tb", "{heading}: {name}");
    assert_eq!((tb.value, tb.own), (Some(3.0), Some(3.0)));
    let at = tb.source.unwrap();
    assert_eq!(
        (at.file.as_str(), at.line, at.excerpt.as_str()),
        ("design.datum", 4, "3mm")
    );
    let w = bench.row("plate.w").await;
    assert_eq!(w.source.unwrap().excerpt, "30mm");
    assert_eq!(bench.row("plate.h").await.value, Some(15.0));

    let tried = pins(&[("c.tb", "4mm"), ("plate.w", "40mm")]);
    bench.session.set_params(tried, false).await.unwrap();
    bench.at_rest().await;
    let call = bench.last_call();
    assert!(
        call.ends_with("--set c.tb=4mm --set plate.w=40mm"),
        "{call}"
    );
    let h = bench.row("plate.h").await;
    assert_eq!((h.value, h.own), (Some(20.0), Some(15.0)), "it follows w");
    let mut said = bench.tried().await;
    said.sort();
    let change = |name: &str, from: &str, to: &str| (name.into(), Some(from.into()), to.into());
    assert_eq!(
        said,
        [
            change("c.tb", "3mm", "4mm"),
            change("plate.w", "30mm", "40mm")
        ]
    );
    // Nothing of a whole design can be saved into a file.
    assert!(bench.session.save_params().await.is_err());

    // The same design opened again keeps what the user tries; another one has its own.
    bench.session.open(bench.plain()).await.unwrap();
    bench.show().await;
    assert_eq!(bench.tried().await.len(), 2);
    bench.put(
        "other.datum",
        b"fn main() { process fdm; emit box(1mm, 1mm, 1mm); }\n",
    );
    let other = Open {
        design: bench.path("other.datum"),
        panel: None,
    };
    bench.session.open(other).await.unwrap();
    bench.show().await;
    let status = bench.session.status().await.unwrap();
    assert_eq!((status.params, status.build.tried), (None, vec![]));
    let nothing = bench.session.set_params(pins(&[("w", "1mm")]), false).await;
    assert!(nothing.is_err());
}

// Value: protects=pins sent while dragging end no build, wait for the one that runs, and of
// several only the newest are built; fails_when=a live change kills the child, or each is built;
// why_new=new behaviour; seam=fake child at a pause point; no_claim=when the page sends them
#[tokio::test]
async fn live_pins_wait_for_the_build_that_runs_and_only_the_newest_are_built() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.show().await;
    let point = bench.pause_point("point");
    bench.build("meet point; good");
    let first = bench.set("30mm", true).await;
    let held = point.reached().await;
    let pid = bench.build_pid();
    for w in ["31mm", "32mm", "33mm"] {
        assert_eq!(bench.set(w, true).await, first + 1);
    }
    assert!(alive(pid));
    // The agent waits for a build of its own, asked for in the middle of the drag.
    bench.build("good");
    held.release();
    assert_eq!(bench.at_rest().await, first + 1);
    let calls = bench.read("calls");
    let sets: Vec<&str> = calls
        .lines()
        .filter_map(|l| l.split("--set ").nth(1))
        .collect();
    assert_eq!(sets, ["w=30mm", "w=33mm"]);
    assert_eq!(bench.tried().await[0].2, "33mm");
}

// Value: protects=the picture of an older value says which value it has while a newer one is in
// force; fails_when=`tried` is taken from the pins of now; why_new=new behaviour; seam=fake child;
// no_claim=that a tab never gets the end of the older build alone (a tab's outbox hides that here)
#[tokio::test]
async fn a_picture_says_the_values_it_was_built_with() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.show().await;
    let points = [bench.pause_point("one"), bench.pause_point("two")];
    bench.build("meet one; good");
    let first = bench.set("30mm", true).await;
    let one = points[0].reached().await;
    bench.build("meet two; good");
    bench.set("35mm", true).await;
    one.release();
    let two = points[1].reached().await;
    let build = bench.session.status().await.unwrap().build;
    assert_eq!((build.generation, build.shown), (first + 1, Some(first)));
    let trigger = Trigger::Params;
    assert_eq!(build.state, BuildState::Running { trigger });
    assert_eq!(build.tried[0].to, "30mm");
    assert_eq!(bench.row("w").await.pin.as_deref(), Some("35mm"));
    two.release();
    bench.at_rest().await;
    assert_eq!(bench.tried().await[0].2, "35mm");
}

// Value: protects=letting go, typing and Reset end the build that runs, but not when it is the one
// for these very values, and values on screen are not built again; fails_when=the same pins start
// a new build or other ones wait; why_new=live pins wait; seam=fake child; no_claim=the page
#[tokio::test]
async fn letting_go_ends_a_build_of_other_values_only() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.show().await;
    let point = bench.pause_point("point");
    bench.build("meet point; good");
    let first = bench.set("30mm", true).await;
    let held = point.reached().await;
    let pid = bench.build_pid();
    bench.set("31mm", true).await;
    // Back to where that build is: it goes on, and nothing waits any more.
    assert_eq!(bench.set("30mm", false).await, first);
    assert!(alive(pid));
    bench.build("good");
    assert_eq!(bench.set("32mm", false).await, first + 1);
    drop(held);
    assert_eq!(bench.at_rest().await, first + 1);
    assert!(!alive(pid));
    let calls = bench.read("calls").lines().count();
    assert_eq!(bench.set("32mm", false).await, first + 1);
    assert_eq!(bench.read("calls").lines().count(), calls);
    assert_eq!(bench.tried().await[0].2, "32mm");
}

// Value: protects=a value that fails is no end of a drag: what waits is built after it, and the
// picture keeps saying which values it has; fails_when=only a good end starts what waits, or
// `tried` follows a failed build; why_new=new behaviour; seam=fake child; no_claim=the errors
#[tokio::test]
async fn after_a_value_that_fails_the_next_one_is_built() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.show().await;
    bench.set("30mm", false).await;
    bench.at_rest().await;
    let points = [bench.pause_point("one"), bench.pause_point("two")];
    bench.build("meet one; echo '[]' > \"$out/diagnostics.json\"; exit 1");
    let failing = bench.set("90mm", true).await;
    let one = points[0].reached().await;
    bench.build("meet two; good");
    bench.set("31mm", true).await;
    one.release();
    let two = points[1].reached().await;
    let build = bench.session.status().await.unwrap().build;
    assert_eq!(build.finished, Some(failing));
    assert!(build.stale());
    assert_eq!(build.tried[0].to, "30mm");
    two.release();
    bench.at_rest().await;
    assert_eq!(bench.tried().await[0].2, "31mm");
}

// Value: protects=the agent's `show` in the middle of a drag has the newest values, answers with
// what it was built with, and nothing is built twice after it; fails_when=pins that waited are
// built once more or are missing in the answer; why_new=new behaviour; seam=fake child;
// no_claim=the words of the answer (cli_mcp.rs)
#[tokio::test]
async fn a_show_takes_the_waiting_values_along() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.show().await;
    let point = bench.pause_point("point");
    bench.build("meet point; good");
    let first = bench.set("30mm", true).await;
    let _held = point.reached().await;
    bench.set("33mm", true).await;
    bench.build("good");
    let shown = bench.show().await;
    assert_eq!(shown.status.generation, first + 1);
    assert_eq!(shown.made_with[0].to, "33mm");
    assert_eq!(shown.made_with, shown.status.tried);
    assert_eq!(bench.at_rest().await, first + 1);
}

// Value: protects=what the agent has got is over at its next `show`, and the answer names what the
// source does not have then, once, also when builds failed in between; what was never sent stays;
// fails_when=received pins live on, unsent ones go, or a failed build uses the note up;
// why_new=new behaviour; seam=fake child, real reading of the source; no_claim=the words
#[tokio::test]
async fn sent_values_go_at_the_next_show_and_what_is_missing_is_named() {
    let bench = Bench::new().await;
    bench.put("design.datum", MACHINE.as_bytes());
    bench.show().await;
    let all = pins(&[("c.tb", "4mm"), ("plate.w", "40mm"), ("plate.h", "9mm")]);
    bench.session.set_params(all, false).await.unwrap();
    bench.at_rest().await;
    bench
        .ask_for("a", &[("c.tb", "4mm"), ("plate.w", "40mm")])
        .await;
    // Got, and still on screen: the source is as it was.
    assert_eq!(bench.tried().await.len(), 3);

    let edited = MACHINE.replace("tb: Length = 3mm", "tb: Length = 4.0mm");
    bench.put("design.datum", edited.as_bytes());
    bench.build("echo '[]' > \"$out/diagnostics.json\"; exit 1");
    let failed = soon(bench.session.show()).await.unwrap();
    assert!(failed.not_taken.is_empty(), "nobody has read the source");
    assert_eq!(failed.made_with.len(), 1);
    bench.build("good");
    let shown = bench.show().await;
    let [missing] = &shown.not_taken[..] else {
        panic!("{:?}", shown.not_taken)
    };
    assert_eq!(
        (
            missing.name.as_str(),
            missing.wanted.as_str(),
            missing.has.as_deref(),
            missing.gone
        ),
        ("plate.w", "40mm", Some("30mm"), false)
    );
    assert_eq!(missing.source.as_ref().unwrap().excerpt, "30mm");
    let left = bench.tried().await;
    assert_eq!((left.len(), left[0].0.as_str()), (1, "plate.h"));
    assert!(bench.last_call().ends_with("--set plate.h=9mm"));
    assert!(bench.show().await.not_taken.is_empty(), "said once");

    // One whose parameter is gone.
    bench
        .session
        .set_params(pins(&[("c.tb", "5mm")]), false)
        .await
        .unwrap();
    bench.at_rest().await;
    bench.ask_for("b", &[("c.tb", "5mm")]).await;
    bench.put("design.datum", edited.replace("tb", "wall_t").as_bytes());
    let shown = bench.show().await;
    assert!(shown.not_taken[0].gone, "{:?}", shown.not_taken);
}

// Value: protects=a pin counts as received only with exactly the value that was sent and only
// while the agent has the message, so a value the user went on to is not dropped;
// fails_when=names alone are compared or a cancelled answer counts; why_new=new behaviour;
// seam=fake child; no_claim=which calls are cancelled (cli_mcp.rs)
#[tokio::test]
async fn a_value_the_user_went_on_to_is_not_what_the_agent_got() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.show().await;
    bench.set("30mm", false).await;
    bench.ask_for("a", &[("w", "30mm")]).await;
    bench.set("35mm", false).await;
    bench.show().await;
    assert_eq!(bench.tried().await[0].2, "35mm");

    bench.ask_for("b", &[("w", "35mm")]).await;
    bench.session.requeue(vec![2]);
    bench.show().await;
    assert_eq!(
        bench.tried().await[0].2,
        "35mm",
        "it has not arrived after all"
    );
    let again = bench.session.inbox(Duration::ZERO).await.unwrap().confirm();
    assert_eq!(again.len(), 1);
    let shown = bench.show().await;
    assert_eq!(shown.not_taken[0].wanted, "35mm");
    assert!(bench.tried().await.is_empty());
}

// Value: protects=a pin goes quietly once the source gives its value itself, by a number or by a
// new formula, and a number that holds a formula where it stands stays; fails_when=such a pin
// stays on screen as "tried", or holding a formula is taken for no change; why_new=new behaviour;
// seam=fake child, real reading; no_claim=units other than mm
#[tokio::test]
async fn a_pin_the_source_has_itself_goes_away() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.show().await;
    // At what the source says there is nothing to hold, but for a formula there is.
    let held = pins(&[("w", "20mm"), ("h", "10mm")]);
    bench.session.set_params(held, false).await.unwrap();
    bench.at_rest().await;
    assert_eq!(bench.row("w").await.pin, None);
    assert_eq!(bench.row("h").await.pin.as_deref(), Some("10mm"));
    assert_eq!(bench.tried().await.len(), 1);

    let tried = pins(&[("w", "30mm"), ("h", "12mm")]);
    bench.session.set_params(tried, false).await.unwrap();
    bench.at_rest().await;
    let edited = DESIGN.replace("w: Length = 20mm", "w: Length = 30mm");
    bench.put("design.datum", edited.as_bytes());
    bench.session.reload().await.unwrap();
    bench.at_rest().await;
    assert_eq!(bench.row("w").await.pin, None);
    assert_eq!(bench.row("h").await.pin.as_deref(), Some("12mm"));
    bench.put(
        "design.datum",
        edited.replace("w / 2", "w - 18mm").as_bytes(),
    );
    bench.session.reload().await.unwrap();
    bench.at_rest().await;
    assert_eq!(bench.row("h").await.pin, None);
}

// Value: protects=neither opening a design nor dragging takes longer because its rows are read: the
// build child is started while the source is still being read here, and only after an edit the
// pins are checked first; fails_when=the rows are read first, or not after an edit;
// why_new=opening a design read nothing here before; seam=fake child, a named pipe in the place of
// an earlier wrapper holds the reading; no_claim=how long reading takes
#[tokio::test]
async fn the_build_does_not_wait_for_the_rows() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    // The compiler looks for an earlier wrapper before anything else, and is held there.
    let reading = bench.pause_point("tuned.gen.datum");
    let point = bench.pause_point("point");
    bench.build("meet point; good");
    let show = tokio::spawn({
        let session = bench.session.clone();
        async move { session.show().await }
    });
    let child = point.reached().await;
    reading.reached().await.release();
    child.release();
    soon(show).await.unwrap().unwrap();

    // The same source: with a value it is no other.
    bench.set("30mm", true).await;
    let child = point.reached().await;
    reading.reached().await.release();
    child.release();
    bench.at_rest().await;
    assert_eq!(bench.tried().await[0].2, "30mm");

    let edited = DESIGN
        .replace("w: L", "width: L")
        .replace("w, w, h", "width, width, h");
    bench.put(
        "design.datum",
        edited.replace("= w / 2", "= width / 2").as_bytes(),
    );
    std::fs::remove_file(bench.path("tuned.gen.datum")).unwrap();
    bench.build("good");
    bench.set("31mm", false).await;
    bench.at_rest().await;
    assert!(
        bench.last_call().ends_with("--fn plate"),
        "{}",
        bench.last_call()
    );
}

/// What a page sends: every pin it shows, and of these the ones the user has just set, in the rows
/// of build `since`.
fn change(all: &[(&str, &str)], edited: &[&str], since: u64) -> ClientMsg {
    let edited = edited.iter().map(|name| (name.to_string(), since));
    ClientMsg::SetParams {
        pins: pins(all),
        live: false,
        edited: Some(edited.collect()),
    }
}

/// The pins the next rows of this tab show, and the reasons of those that are refused. `heard`: the
/// first rows that have so many changes of it.
async fn shown(tab: &mut Browser, heard: u64) -> (BTreeMap<String, String>, Vec<String>) {
    let rows = |msg| match msg {
        ServerMsg::Params { params: Some(p) } if p.heard >= heard => Some(p.rows),
        _ => None,
    };
    let rows = tab.until(rows).await;
    let refused = rows.iter().filter(|r| r.error.is_some());
    let refused = refused.map(|r| r.name.clone()).collect();
    let pin = |r: ParamRow| Some((r.name, r.pin?));
    (rows.into_iter().filter_map(pin).collect(), refused)
}

// Value: protects=after the agent's `show` a value it had got is over in every tab: beside one that
// was refused, from a page that has not heard of the `show`, and in the next build; and a value
// that is set anew stays, whatever it is; fails_when=what was typed and refused, or what a page
// repeats, brings it back, or a value is known by its number alone; why_new=seen in a review;
// seam=real sockets, fake child; no_claim=what the page sends (datum-view, parameters.rs)
#[tokio::test]
async fn a_value_the_agent_has_got_is_over_with_its_show_in_every_tab() {
    let bench = Bench::new().await;
    bench.put("design.datum", MACHINE.as_bytes());
    bench.show().await;
    let mut tab = Browser::connect(&bench).await;
    let mut late = Browser::connect(&bench).await;
    let tb = ("c.tb", "5mm");
    tab.say(&change(&[tb], &["c.tb"], 1)).await;
    shown(&mut tab, 1).await;
    bench.at_rest().await;
    bench.ask_for("a", &[tb]).await;
    // Something else is typed, and wrong.
    tab.say(&change(&[tb, ("plate.w", "abc")], &["plate.w"], 1))
        .await;
    let (pins_shown, refused) = shown(&mut tab, 2).await;
    assert_eq!(pins_shown, pins(&[tb, ("plate.w", "abc")]));
    assert_eq!(refused, ["plate.w"]);

    let shown_then = bench.show().await;
    assert_eq!(shown_then.not_taken[0].name, "c.tb");
    assert_eq!(
        bench.row("c.tb").await.pin,
        None,
        "it stands beside the refused one no more"
    );
    assert_eq!(bench.row("plate.w").await.pin.as_deref(), Some("abc"));
    // The page corrects that before it hears of the `show`, and another one changes something.
    tab.say(&change(&[tb, ("plate.w", "31mm")], &["plate.w"], 1))
        .await;
    assert_eq!(shown(&mut tab, 3).await.0, pins(&[("plate.w", "31mm")]));
    late.say(&change(&[tb, ("plate.h", "9mm")], &["plate.h"], 1))
        .await;
    let both = pins(&[("plate.h", "9mm"), ("plate.w", "31mm")]);
    assert_eq!(shown(&mut late, 1).await.0, both);
    bench.at_rest().await;
    let calls = bench.read("calls");
    let last = calls.lines().last().unwrap();
    assert!(
        last.ends_with("--set plate.h=9mm --set plate.w=31mm"),
        "{last}"
    );

    // The same number, but set after it: that is a new one, and the agent has not got it.
    tab.say(&change(&[tb], &["c.tb"], 1)).await;
    let all = pins(&[tb, ("plate.h", "9mm"), ("plate.w", "31mm")]);
    assert_eq!(shown(&mut tab, 4).await.0, all);
    bench.at_rest().await;
    assert!(bench.show().await.not_taken.is_empty());
    assert_eq!(bench.row("c.tb").await.pin.as_deref(), Some("5mm"));
    // Taken back.
    tab.say(&change(&[], &["c.tb", "plate.h"], 1)).await;
    assert_eq!(shown(&mut tab, 5).await.0, pins(&[("plate.w", "31mm")]));
}

/// A design of these calls in `fn main`.
fn plates(calls: &str) -> String {
    let plate = "fn plate(w: Length) -> Solid { return box(w, 10mm, 5mm); }\n";
    format!("fn main() {{ process fdm; {calls} }}\n{plate}")
}

// Value: protects=a held value never goes to another number: when `fn main` gets one more call the
// pin on a counted key goes from the panel, from the build and from what the page sends later, the
// user is told, and the agent hears nothing of a guess; and it stays where the call is certain;
// fails_when=a key alone says which number is meant; why_new=seen in a review; seam=real reading of
// the source, fake child; no_claim=which calls are certain (datum-core, tune.rs)
#[tokio::test]
async fn a_held_value_does_not_go_to_another_call() {
    let bench = Bench::new().await;
    let write = |calls: &str| bench.put("design.datum", plates(calls).as_bytes());
    write("emit plate(30mm); emit plate(40mm);");
    bench.show().await;
    let mut tab = Browser::connect(&bench).await;
    let two = ("plate@2.w", "45mm");
    tab.say(&change(&[two], &["plate@2.w"], 1)).await;
    bench.at_rest().await;
    shown(&mut tab, 1).await;

    // An edit that leaves the calls as they are, and one behind them.
    write("emit plate(31mm); emit plate(40mm); emit plate(50mm);");
    bench.show().await;
    let tried = |to: &str| vec![("plate@2.w".to_string(), Some("40mm".to_string()), to.into())];
    assert_eq!(bench.tried().await, tried("45mm"));

    // The agent writes the value there, and one more call before all of them.
    bench.ask_for("a", &[two]).await;
    write("emit plate(20mm); emit plate(31mm); emit plate(45mm); emit plate(50mm);");
    let shown_then = bench.show().await;
    assert_eq!(shown_then.not_taken, [], "nobody can tell");
    assert!(bench.tried().await.is_empty());
    // It changes only the numbers it was asked for: then it can be told.
    let since = shown_then.status.generation;
    tab.say(&change(
        &[("plate@1.w", "21mm"), ("plate@2.w", "32mm")],
        &["plate@1.w", "plate@2.w"],
        since,
    ))
    .await;
    shown(&mut tab, 2).await;
    bench.at_rest().await;
    bench
        .ask_for("b", &[("plate@1.w", "21mm"), ("plate@2.w", "32mm")])
        .await;
    write("emit plate(21mm); emit plate(33mm); emit plate(45mm); emit plate(50mm);");
    let not_taken = bench.show().await.not_taken;
    let [missing] = &not_taken[..] else {
        panic!("{not_taken:?}")
    };
    assert_eq!(
        (&*missing.name, missing.has.as_deref()),
        ("plate@2.w", Some("33mm"))
    );

    // One the user still holds.
    tab.say(&change(&[("plate@2.w", "46mm")], &["plate@2.w"], since))
        .await;
    shown(&mut tab, 3).await;
    bench.at_rest().await;
    write("emit plate(10mm); emit plate(21mm); emit plate(33mm); emit plate(45mm);");
    let now = bench.show().await;
    assert!(
        now.made_with.is_empty() && now.not_taken.is_empty(),
        "{now:?}"
    );
    assert!(
        !bench.last_call().contains("--set"),
        "{}",
        bench.last_call()
    );
    let dropped = |msg| match msg {
        ServerMsg::Failed { what, why } => Some((what, why)),
        _ => None,
    };
    let (what, why) = tab.until(dropped).await;
    assert_eq!(what, "parameter");
    assert!(why.contains("`plate@2.w` may mean another one"), "{why}");
    assert_eq!(bench.row("plate@2.w").await.pin, None);

    // What was set in the rows before that is on its way still.
    tab.say(&change(&[("plate@2.w", "47mm")], &["plate@2.w"], since))
        .await;
    let (_, why) = tab.until(dropped).await;
    assert!(why.contains("`plate@2.w` may mean another one"), "{why}");
    assert_eq!(bench.row("plate@2.w").await.pin, None);
    let since = bench.row("plate@2.w").await.since;
    assert_eq!(since, now.status.generation);
    tab.say(&change(&[("plate@2.w", "47mm")], &["plate@2.w"], since))
        .await;
    shown(&mut tab, 5).await;
    assert_eq!(bench.row("plate@2.w").await.pin.as_deref(), Some("47mm"));
}
