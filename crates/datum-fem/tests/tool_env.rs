//! The real process-environment override (D10: the missing-tool path is
//! tested by pointing DATUM_GMSH at a nonexistent path). One test per binary:
//! it mutates the process environment.

use datum_fem::{FemError, ToolKind, Toolchain};

#[test]
fn datum_gmsh_env_var_pointing_nowhere() {
    let real = Toolchain::discover().unwrap_or_else(|e| {
        panic!("datum-fem tests need gmsh and CalculiX (D10: fail, never skip): {e}")
    });
    // SAFETY: this binary has exactly one test, so no other thread reads the
    // environment concurrently.
    unsafe { std::env::set_var("DATUM_GMSH", "/nonexistent/datum-test/gmsh") };
    let err = Toolchain::discover().unwrap_err();
    unsafe { std::env::set_var("DATUM_GMSH", &real.gmsh.path) };
    let pinned = Toolchain::discover().unwrap();
    unsafe { std::env::remove_var("DATUM_GMSH") };
    match &err {
        FemError::ToolNotFound { tool, searched, .. } => {
            assert_eq!(*tool, ToolKind::Gmsh);
            assert!(searched.contains("/nonexistent/datum-test/gmsh"));
        }
        other => panic!("expected ToolNotFound, got {other:?}"),
    }
    assert!(err.to_string().contains("apt install gmsh calculix-ccx"));
    assert_eq!(pinned.gmsh.path, real.gmsh.path);
}
