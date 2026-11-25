//! gmsh reads the user's `~/.gmshrc` and (after "save options" in its GUI)
//! `~/.gmsh-options` at startup, even in batch runs: datum's mesh must not
//! depend on them. One test per binary: it mutates the process environment.

mod common;

use std::path::Path;
use std::process::Command;
use std::time::Duration;

use common::{box_geo, tools};
use datum_fem::{mesh_geometry, MeshOptions, TetMesh};

const MARKER: &str = "DATUM_TEST_USER_GMSHRC_READ";

fn mesh_in(dir: &Path) -> (TetMesh, String) {
    std::fs::create_dir_all(dir).expect("work dir");
    let opts = MeshOptions {
        size: 2.5,
        local: Vec::new(),
        curvature: None,
        element_cap: 1_000_000,
        timeout: Duration::from_secs(120),
    };
    let mesh = mesh_geometry(&tools(), &box_geo(10.0, 5.0, 5.0), &opts, dir).expect("mesh");
    let log = std::fs::read_to_string(dir.join("gmsh.stdout")).expect("gmsh log");
    (mesh, log)
}

#[test]
fn user_gmsh_config_files_never_reach_the_mesh() {
    let root = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("datum-fem-gmsh-home-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    let home = root.join("home");
    std::fs::create_dir_all(&home).expect("fake home");
    // A user who once ticked "save options" in the gmsh GUI: halved sizes, HXT.
    std::fs::write(
        home.join(".gmshrc"),
        format!("General.SaveOptions = 1;\nPrintf(\"{MARKER}\");\n"),
    )
    .expect("write .gmshrc");
    std::fs::write(
        home.join(".gmsh-options"),
        "Mesh.MeshSizeFactor = 0.5;\nMesh.Algorithm3D = 10;\nMesh.MinimumCircleNodes = 40;\n",
    )
    .expect("write .gmsh-options");

    // The fake home is live: a plain gmsh run with it reads both files.
    std::fs::write(
        root.join("probe.geo"),
        "Printf(\"factor=%g\", Mesh.MeshSizeFactor);\n",
    )
    .expect("write probe");
    let probe = Command::new(&tools().gmsh.path)
        .arg("probe.geo")
        .arg("-")
        .current_dir(&root)
        .env("HOME", &home)
        .env_remove("GMSH_HOME")
        .output()
        .expect("run gmsh");
    let probe = String::from_utf8_lossy(&probe.stdout).into_owned();
    assert!(
        probe.contains(MARKER) && probe.contains("factor=0.5"),
        "{probe}"
    );

    let (clean, clean_log) = mesh_in(&root.join("clean"));
    // SAFETY: this binary has exactly one test, so no other thread reads the
    // environment concurrently.
    unsafe {
        std::env::set_var("HOME", &home);
        std::env::remove_var("GMSH_HOME");
    }
    let (user, user_log) = mesh_in(&root.join("user"));
    assert!(!clean_log.contains(MARKER), "{clean_log}");
    assert!(
        !user_log.contains(MARKER),
        "the user's .gmshrc was read:\n{user_log}"
    );
    assert_eq!(user.elements.len(), clean.elements.len());
    assert!(user == clean, "the user's gmsh options changed the mesh");
    let _ = std::fs::remove_dir_all(&root);
}
