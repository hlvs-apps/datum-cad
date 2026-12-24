//! The build slot: one child, the newest build wins, every way to fail has its own state.

use super::*;
use crate::serve::build::{Built, Finished, Outcome};
use crate::serve::panel::PanelState;
use crate::serve::parcel::Parcel;
use crate::serve::session::{Cmd, Ended, Session};
use crate::serve::sources::{Folder, Source};
use crate::serve::workdir::Workdir;
use datum_view_proto::{Diagnostic, Trigger};

#[tokio::test]
async fn a_good_build_becomes_the_scene_of_its_generation() {
    let bench = Bench::with(|cfg| cfg.deflection = Some(0.25)).await;
    let summary = Summary {
        triangles: 12,
        faces: 6,
        faces_exact: 5,
        ..Summary::default()
    };
    bench.scene("first", &summary);
    let shown = bench.show().await;
    assert_eq!((shown.asked, shown.status.shown), (1, Some(1)));
    assert!(matches!(
        shown.status.state,
        BuildState::Done {
            triangles: 12,
            faces: 6,
            faces_exact: 5,
            empty: false,
            ..
        }
    ));
    bench.scene("second", &summary);
    bench.show().await;
    let scene = bench.session.scene().await.unwrap();
    assert_eq!((scene.generation, scene.title.as_str()), (2, "second"));
    assert!(bench.read("calls").contains(" --deflection 0.25"));
}

/// Both orders of a `show` and a Reload: the later one wins, the earlier child is dead before
/// the later one starts, and the `show` hears of the build that was really made.
#[tokio::test]
async fn a_newer_build_replaces_the_running_one() {
    for show_first in [true, false] {
        let bench = Bench::new().await;
        let gate = bench.pause_point("gate");
        bench.scene("old", &Summary::default());
        bench.build("meet gate; good");
        let early_show = show_first.then(|| {
            let session = bench.session.clone();
            tokio::spawn(async move { session.show().await })
        });
        if !show_first {
            bench.session.reload().await.unwrap();
        }
        let _held = gate.reached().await;
        let old = bench.build_pid();

        bench.scene("new", &Summary::default());
        // The new child checks that it is alone.
        bench.build(&format!("kill -0 {old} 2>/dev/null && exit 2; good"));
        let shown = match early_show {
            Some(show) => {
                bench.session.reload().await.unwrap();
                soon(show).await.unwrap().unwrap()
            }
            None => bench.show().await,
        };
        assert_eq!(shown.status.shown, Some(2), "{:?}", shown.status);
        assert_eq!(shown.asked, if show_first { 1 } else { 2 });
        assert!(!alive(old));
        assert_eq!(bench.session.scene().await.unwrap().title, "new");
    }
}

/// The other race: the old build had finished, its result was on its way when the newer one
/// was asked for.
#[tokio::test]
async fn a_result_that_comes_after_a_newer_request_is_dropped() {
    let bench = Bench::new().await;
    let (cmds, _queue) = tokio::sync::mpsc::unbounded_channel();
    let mut cfg = SessionConfig::new().unwrap();
    cfg.datum_exe = fake_datum();
    let mut session = Session::new(cfg, cmds).unwrap();
    let files = Workdir::create_in(bench.dir.path()).unwrap();
    let ask = |session: &mut Session, cmd: &dyn Fn(_) -> Cmd| {
        let (reply, mut answer) = tokio::sync::oneshot::channel();
        session.handle(cmd(reply));
        answer.try_recv().unwrap()
    };
    let (opened, _) = tokio::sync::oneshot::channel();
    session.handle(Cmd::Open {
        design: bench.path("design.datum"),
        panel: Box::new(PanelState::of_design()),
        reply: opened,
    });
    for _ in 0..2 {
        let (reply, _) = tokio::sync::oneshot::channel();
        session.handle(Cmd::Reload { reply });
    }
    let result = |generation| {
        Cmd::Ended(Box::new(Ended {
            generation,
            finished: Finished {
                outcome: Outcome::Done(Box::new(Built {
                    scene: std::sync::Arc::new(scene("late")),
                    parcel: std::sync::Arc::new(Parcel {
                        word: Default::default(),
                        chunks: vec![],
                    }),
                    summary: Summary::default(),
                    seconds: 0.0,
                    dir: std::sync::Arc::new(files.generation(generation).unwrap()),
                })),
                sources: Sources::default(),
            },
            reading: None,
        }))
    };
    session.handle(result(1));
    let status = ask(&mut session, &|reply| Cmd::Status { reply }).build;
    assert_eq!((status.generation, status.shown), (2, None));
    assert_eq!(
        status.state,
        BuildState::Running {
            trigger: Trigger::Reload
        }
    );
    session.handle(result(2));
    let status = ask(&mut session, &|reply| Cmd::Status { reply }).build;
    assert_eq!(status.shown, Some(2));
}

#[tokio::test]
async fn a_build_over_the_limit_is_killed() {
    let bench = Bench::with(|cfg| cfg.build_timeout = Duration::from_millis(250)).await;
    let _gate = bench.pause_point("gate");
    bench.build("meet gate");
    assert_eq!(bench.state().await, BuildState::TimedOut { seconds: 0.25 });
    // On a busy machine it is killed before it has written its id.
    let pid = std::fs::read_to_string(bench.path("build.pid")).unwrap_or_default();
    assert!(pid.trim().parse().is_ok_and(|pid| !alive(pid)) || pid.is_empty());
}

/// Every failure keeps the last good scene, marked as older, and the next build works.
#[tokio::test]
async fn a_failed_build_keeps_the_last_scene() {
    let bench = Bench::new().await;
    bench.show().await;
    let crashed = |status: &str, stderr: &str| BuildState::Crashed {
        status: status.into(),
        stderr_tail: stderr.into(),
    };
    let diagnostics = vec![Diagnostic {
        code: Some("E0402".into()),
        error: true,
        message: "too thin".into(),
        source: None,
        rendered: "[E0402] too thin".into(),
    }];
    bench.put("bad.json", &serde_json::to_vec(&diagnostics).unwrap());
    let cases = [
        (
            "cp \"$here/bad.json\" \"$out/diagnostics.json\"; exit 1",
            BuildState::Rejected { diagnostics },
        ),
        (
            "echo one >&2; echo two >&2; kill -ABRT $$",
            crashed("signal 6 (SIGABRT)", "one\ntwo"),
        ),
        (
            "echo no such file >&2; exit 2",
            crashed("exit code 2", "no such file"),
        ),
    ];
    for (script, state) in cases {
        bench.build(script);
        let status = soon(bench.session.show()).await.unwrap().status;
        assert_eq!(status.state, state);
        assert_eq!(status.shown, Some(1));
        assert!(status.stale());
    }
    for (script, said) in [
        ("exit 1", "exit code 1 without diagnostics"),
        ("exit 0", "unreadable: scene.bin"),
        (
            "good; echo broken > \"$out/scene.bin\"",
            "unreadable: scene.bin",
        ),
        ("good; rm \"$out/summary.json\"", "unreadable: summary.json"),
    ] {
        bench.build(script);
        match bench.state().await {
            BuildState::Crashed { status, .. } => assert!(status.contains(said), "{status}"),
            other => panic!("{script}: {other:?}"),
        }
    }
    assert_eq!(bench.session.scene().await.unwrap().generation, 1);
    bench.build("good");
    assert!(!bench.show().await.status.stale());
}

/// A failed build makes the scene old, and the next one does not make it new before it is done.
/// Every build knows what it was made from, also one that failed or never said.
#[tokio::test]
async fn the_scene_stays_old_while_the_build_after_a_failed_one_runs() {
    let bench = Bench::new().await;
    let design = bench.path("design.datum");
    let import = bench.path("import.datum");
    std::fs::write(&import, "").unwrap();
    let list = |files: &[&Path]| {
        let sources = Sources {
            files: files.iter().map(|f| Source::now(f)).collect(),
            ..Sources::default()
        };
        let sources = serde_json::to_string(&sources).unwrap();
        format!("echo '{sources}' > \"$out/sources.json\"; ")
    };
    let paths = |sources: &Sources| -> Vec<PathBuf> {
        sources.files.iter().map(|f| f.path.clone()).collect()
    };
    let fails = format!(
        "{}echo '[]' > \"$out/diagnostics.json\"; exit 1",
        list(&[&design])
    );
    bench.build(&format!("{}good", list(&[&design, &import])));
    bench.show().await;
    let status = || async { bench.session.status().await.unwrap() };
    let shown_from = status().await.shown_from.unwrap();
    assert_eq!(paths(&shown_from), [design.clone(), import]);
    assert_eq!(status().await.finished_from.unwrap(), shown_from);

    bench.build(&fails);
    assert_eq!(
        bench.state().await,
        BuildState::Rejected {
            diagnostics: vec![]
        }
    );
    let after = status().await;
    assert_eq!(after.shown_from.unwrap(), shown_from);
    let tried = after.finished_from.unwrap();
    assert_eq!(paths(&tried), [design]);

    let gate = bench.pause_point("gate");
    bench.build("meet gate; kill -SEGV $$");
    bench.session.reload().await.unwrap();
    let held = gate.reached().await;
    let running = status().await.build;
    assert!(matches!(running.state, BuildState::Running { .. }));
    assert_eq!((running.shown, running.finished), (Some(1), Some(2)));
    assert!(running.stale());
    held.release();
    // Replaces the crash or comes after it: either way this one is good.
    bench.build("good");
    assert!(!bench.show().await.status.stale());
}

/// Every way a file can become another one, the time going back included.
#[test]
fn a_change_of_a_source_is_seen_whatever_its_time_says() {
    let dir = tempfile::tempdir().unwrap();
    let file = |name: &str| dir.path().join(name);
    let put = |name: &str, text: &str| std::fs::write(file(name), text).unwrap();
    let aged = |name: &str| {
        let hour_ago = std::time::SystemTime::now() - Duration::from_secs(3600);
        let file = File::options().write(true).open(file(name)).unwrap();
        file.set_modified(hour_ago).unwrap();
    };
    put("a.datum", "w = 77mm");
    put("same.bak", "w = 77mm");
    aged("same.bak");
    put("a.bak", "w = 10mm");
    aged("a.bak");
    let read = || Sources {
        files: vec![Source::read_as(&file("a.datum"), "w = 77mm")],
        folders: vec![Folder {
            path: dir.path().to_path_buf(),
            known: vec!["a.datum".into(), "tuned.gen.datum".into()],
            alone: None,
        }],
        ..Sources::default()
    };
    let built = read();
    assert_eq!(built.changed(), None);
    // Neither the panel's own file nor one the loader would not take is a source.
    put("tuned.gen.datum", "");
    put("notes.txt", "");
    assert_eq!(built.changed(), None);
    put("b.datum", "");
    assert_eq!(built.changed(), Some(file("b.datum")));
    std::fs::remove_file(file("b.datum")).unwrap();

    // Touched, or saved again without a change: another time, another file, the same source.
    aged("a.datum");
    assert_eq!(built.changed(), None);
    std::fs::rename(file("same.bak"), file("a.datum")).unwrap();
    assert_eq!(built.changed(), None);
    std::fs::rename(file("a.bak"), file("a.datum")).unwrap();
    assert_eq!(built.changed(), Some(file("a.datum")));
    // Put back while the build was still reading: what it lists is not what it has read.
    assert_eq!(read().changed(), Some(file("a.datum")));
    std::fs::remove_file(file("a.datum")).unwrap();
    assert_eq!(built.changed(), Some(file("a.datum")));
}

/// A file that nobody read, as it was too large, counts as another one as soon as it is written.
#[cfg(feature = "occt")]
#[test]
fn an_unread_file_is_known_by_its_stamp() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("huge.ttf");
    let large = || File::create(&file).unwrap().set_len(1 << 40).unwrap();
    large();
    let built = Sources {
        files: vec![Source::unread(&file)],
        ..Sources::default()
    };
    assert_eq!(built.changed(), None);
    std::thread::sleep(Duration::from_millis(50));
    large();
    assert_eq!(built.changed(), Some(file));
}

/// The kernel reads the components of a STEP assembly from files of their own, and theirs too.
#[cfg(feature = "occt")]
#[test]
fn what_an_imported_file_loads_is_a_source_too() {
    let dir = tempfile::tempdir().unwrap();
    let file = |name: &str| dir.path().join(name);
    let put = |name: &str, names: &str| {
        let step = format!("#1=DOCUMENT_FILE('{names}','',$,#2,'',$);");
        std::fs::write(file(name), step).unwrap();
    };
    // Each names the next one, and the last one the first.
    put("main.step", "arm.stp");
    put("arm.stp", "hand.stp");
    put("hand.stp", "main.step");
    let read = || Sources {
        files: Source::imported(vec![file("main.step")]),
        ..Sources::default()
    };
    let built = read();
    assert_eq!((built.files.len(), built.changed()), (3, None));
    put("hand.stp", "finger.stp");
    assert_eq!(built.changed(), Some(file("hand.stp")));
    // Built without the finger, which nobody has drawn yet.
    let built = read();
    assert_eq!((built.files.len(), built.changed()), (4, None));
    put("finger.stp", "");
    assert_eq!(built.changed(), Some(file("finger.stp")));

    // Saved again without a change: the same source, unless the kernel was still reading.
    let mut built = read();
    assert!(!built.written_meanwhile());
    std::fs::copy(file("hand.stp"), file("copy")).unwrap();
    std::fs::rename(file("copy"), file("hand.stp")).unwrap();
    assert_eq!(built.changed(), None);
    assert!(built.written_meanwhile());
    assert_eq!(built.changed(), Some(file("hand.stp")));
}

/// The kernel asks no component for the ending of its name, and does without one that is not there.
#[cfg(feature = "occt")]
#[test]
fn a_component_that_comes_later_is_seen_whatever_it_is_called() {
    let dir = tempfile::tempdir().unwrap();
    let main = dir.path().join("main.step");
    for name in ["finger", "finger.prt", "Finger 2"] {
        std::fs::write(&main, format!("#1=DOCUMENT_FILE('{name}','',$,#2,'',$);")).unwrap();
        let built = Sources {
            files: Source::imported(vec![main.clone()]),
            ..Sources::default()
        };
        assert_eq!(built.changed(), None, "{name}");
        let component = dir.path().join(name);
        std::fs::write(&component, "").unwrap();
        assert_eq!(built.changed(), Some(component), "{name}");
    }
}

/// Another revision of the same length, copied into the file with the time of the old one: only
/// the disk still says that it was written.
#[cfg(all(feature = "occt", unix))]
#[test]
fn a_file_written_over_in_place_with_its_old_time_is_seen() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("part.step");
    std::fs::write(&file, "w = 77mm").unwrap();
    let time = std::fs::metadata(&file).unwrap().modified().unwrap();
    let mut built = Sources {
        files: vec![Source::by_kernel(&file)],
        ..Sources::default()
    };
    // The clock of a disk may go in steps of some milliseconds.
    std::thread::sleep(Duration::from_millis(50));
    std::fs::write(&file, "w = 10mm").unwrap();
    let written = File::options().write(true).open(&file).unwrap();
    written.set_modified(time).unwrap();
    assert_eq!(built.changed(), Some(file));
    assert!(built.written_meanwhile());
}

/// What a build child starts must not outlive it: not when the build is replaced, and not when
/// the child itself ends first.
#[tokio::test]
async fn a_process_the_build_child_started_dies_with_it() {
    let bench = Bench::new().await;
    let gate = bench.pause_point("gate");
    let start = "sleep 600 & echo \"$!\" > \"$here/grandchild\"; ";
    let gone = || async {
        let pid: i32 = bench.read("grandchild").trim().parse().unwrap();
        soon(async {
            while alive(pid) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await;
    };
    // Asked to end; and one that ignores that, so it must be killed.
    for first in ["", "trap '' TERM; "] {
        bench.build(&format!("{first}{start}good"));
        bench.show().await;
        gone().await;
    }

    bench.build(&format!("{start}meet gate"));
    bench.session.reload().await.unwrap();
    let _held = gate.reached().await;
    soon(bench.session.shutdown()).await;
    gone().await;
}

#[tokio::test]
async fn a_missing_binary_is_a_failed_build() {
    let bench = Bench::with(|cfg| cfg.datum_exe = "/nowhere/datum".into()).await;
    match bench.state().await {
        BuildState::Crashed { status, .. } => {
            assert!(
                status.contains("`/nowhere/datum` could not be started"),
                "{status}"
            );
        }
        other => panic!("{other:?}"),
    }
}

#[tokio::test]
async fn a_design_that_is_gone_is_said_so() {
    let bench = Bench::new().await;
    let design = bench.path("design.datum");
    let unopened = start(SessionConfig::new().unwrap()).await.unwrap();
    assert_eq!(unopened.show().await.unwrap_err(), SessionError::NoDesign);

    bench.show().await;
    std::fs::remove_file(&design).unwrap();
    let status = soon(bench.session.show()).await.unwrap().status;
    let path = design.display().to_string();
    assert_eq!(status.state, BuildState::SourceMissing { path });
    assert!(status.stale());
    assert!(bench.session.open(bench.plain()).await.is_err());
}

#[tokio::test]
async fn a_design_that_emits_nothing_is_a_scene_too() {
    let bench = Bench::new().await;
    bench.show().await;
    let empty = Summary {
        empty: true,
        ..Summary::default()
    };
    bench.scene("empty", &empty);
    let status = bench.show().await.status;
    assert!(matches!(status.state, BuildState::Done { empty: true, .. }));
    assert_eq!(status.shown, Some(2));
}

#[tokio::test]
async fn another_design_drops_the_scene_and_the_same_one_does_not() {
    let bench = Bench::new().await;
    bench.show().await;
    bench.session.open(bench.plain()).await.unwrap();
    assert!(bench.session.scene().await.is_some());

    let gate = bench.pause_point("gate");
    bench.build("meet gate; good");
    let session = bench.session.clone();
    let show = tokio::spawn(async move { session.show().await });
    let _held = gate.reached().await;
    let design = bench.path("other.datum");
    std::fs::write(&design, DESIGN).unwrap();
    let other = Open {
        design,
        panel: None,
    };
    bench.session.open(other).await.unwrap();
    // The build it waited for will never end.
    assert!(matches!(
        soon(show).await.unwrap(),
        Err(SessionError::Refused(_))
    ));
    assert!(bench.session.scene().await.is_none());
    let status = bench.session.status().await.unwrap().build;
    assert_eq!((status.state, status.shown), (BuildState::Idle, None));
}

/// The end of a session leaves no process and no file behind.
#[tokio::test]
async fn shutdown_leaves_nothing_behind() {
    let bench = Bench::new().await;
    bench.show().await;
    bench.session.query(Some(1), measure()).await.unwrap();
    let query: i32 = bench.read("query.pids").trim().parse().unwrap();
    let gate = bench.pause_point("gate");
    bench.build("echo \"$out\" > \"$here/out\"; meet gate");
    let session = bench.session.clone();
    let show = tokio::spawn(async move { session.show().await });
    let _held = gate.reached().await;
    let build = bench.build_pid();
    let out = bench.read("out");
    let workdir = Path::new(out.trim()).ancestors().nth(2).unwrap();
    assert!(workdir.exists() && alive(query) && alive(build));

    soon(bench.session.shutdown()).await;
    assert!(!alive(query) && !alive(build));
    assert!(!workdir.exists());
    assert_eq!(soon(show).await.unwrap().unwrap_err(), SessionError::Ended);
    assert_eq!(bench.session.reload().await, Err(SessionError::Ended));
}

/// A killed server removes nothing itself: the next session does, and only then.
#[test]
fn the_files_of_a_killed_session_are_swept() {
    let parent = tempfile::tempdir().unwrap();
    let living = Workdir::create_in(parent.path()).unwrap();
    let dead = parent.path().join("datum-viewer-dead");
    std::fs::create_dir(&dead).unwrap();
    std::fs::write(dead.join("lock"), "").unwrap();
    let stranger = parent.path().join("datum-viewer-without-lock");
    std::fs::create_dir(&stranger).unwrap();

    // Anybody can make such names in the temporary folder. A pipe would be waited for without
    // end, and what a link leads to is not ours to delete.
    let odd = |name: &str| parent.path().join(format!("datum-viewer-{name}"));
    let elsewhere = parent.path().join("elsewhere");
    for folder in [&odd("pipe"), &odd("link"), &elsewhere] {
        std::fs::create_dir(folder).unwrap();
    }
    std::fs::write(elsewhere.join("lock"), "").unwrap();
    let pipe = std::process::Command::new("mkfifo")
        .arg(odd("pipe").join("lock"))
        .status();
    assert!(pipe.unwrap().success());
    let link = |to: &Path, from: PathBuf| std::os::unix::fs::symlink(to, from).unwrap();
    link(&elsewhere.join("lock"), odd("link").join("lock"));
    link(&elsewhere, odd("folder"));

    let (done, swept) = std::sync::mpsc::channel();
    let folder = parent.path().to_path_buf();
    std::thread::spawn(move || done.send(Workdir::create_in(&folder).unwrap()));
    let _next = swept
        .recv_timeout(Duration::from_secs(60))
        .expect("it hangs at the pipe");
    assert!(!dead.exists());
    assert!(living.path().exists() && stranger.exists());
    assert!(odd("pipe").exists() && odd("link").exists() && elsewhere.join("lock").exists());
}

/// Only what is certainly an old log of ours goes.
#[test]
fn old_logs_are_removed_and_a_new_one_is_private() {
    use crate::serve::log::{create, remove_old};
    use std::os::unix::fs::PermissionsExt;
    let dir = tempfile::tempdir().unwrap();
    let file = |name: &str| dir.path().join(name);
    // A process with the same number left one that everybody can read.
    std::fs::write(file("mcp-3.log"), "old").unwrap();
    std::fs::set_permissions(file("mcp-3.log"), PermissionsExt::from_mode(0o644)).unwrap();
    let _runs = create(&file("mcp-3.log")).unwrap();
    assert_eq!(std::fs::read(file("mcp-3.log")).unwrap(), b"");
    let mode = std::fs::metadata(file("mcp-3.log"))
        .unwrap()
        .permissions()
        .mode();
    assert_eq!(mode & 0o777, 0o600);

    let others = [
        "mcp-1.log.bak",
        "mcp-.log",
        "mcp-a1.log",
        "notes-1.log",
        "mcp.log",
    ];
    for name in ["mcp-1.log", "configure-2.log"].iter().chain(&others) {
        std::fs::write(file(name), "").unwrap();
    }
    std::fs::create_dir(file("mcp-4.log")).unwrap();
    let there = || {
        let names = std::fs::read_dir(dir.path()).unwrap().flatten();
        let mut names: Vec<_> = names
            .map(|e| e.file_name().into_string().unwrap())
            .collect();
        names.sort();
        names
    };
    let all = there();
    let days = |n: u64| std::time::SystemTime::now() + Duration::from_secs(n * 24 * 60 * 60);
    remove_old(dir.path(), days(6));
    assert_eq!(there(), all);
    remove_old(dir.path(), days(8));
    let mut left = [&["mcp-3.log", "mcp-4.log"][..], &others].concat();
    left.sort();
    assert_eq!(there(), left);
}

/// What a SIGKILL of the server does to its children: the thread that started them ends.
#[cfg(target_os = "linux")]
#[tokio::test]
async fn a_child_dies_with_the_thread_that_started_it() {
    let spawner = crate::serve::child::Spawner::start().unwrap();
    let mut command = std::process::Command::new("cat");
    command.stdin(std::process::Stdio::piped());
    command.stdout(std::process::Stdio::piped());
    let mut child = spawner.spawn(command).await.unwrap();
    // Its stdin stays open, so only a signal can end it.
    let _pipes = child.take_pipes().unwrap();
    assert!(child.ended().is_none());
    drop(spawner);
    let status = soon(child.wait()).await.unwrap();
    assert_eq!(crate::serve::child::describe(status), "signal 9 (SIGKILL)");
}
