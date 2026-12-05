//! The real process-environment override (D10: the missing-tool path is
//! tested by pointing DATUM_GMSH at a nonexistent path). One test per binary:
//! it mutates the process environment.

use datum_fem::{FemError, ToolKind, Toolchain};

#[test]
fn datum_gmsh_env_var_pointing_nowhere() {
    let inherited_executable = std::env::var_os("DATUM_GMSH");
    // SAFETY: this binary has one test and no other thread reads the environment.
    unsafe { std::env::remove_var("DATUM_GMSH") };
    let real = Toolchain::discover()
        .unwrap_or_else(|e| panic!("datum-fem tests need Gmsh (D10: fail, never skip): {e}"));
    assert!(real.gmsh.shared_library);
    unsafe { std::env::set_var("DATUM_GMSH", "/nonexistent/datum-test/gmsh") };
    let err = Toolchain::discover().unwrap_err();
    unsafe { std::env::remove_var("DATUM_GMSH") };
    let recovered = Toolchain::discover().unwrap();
    match &err {
        FemError::ToolNotFound { tool, searched, .. } => {
            assert_eq!(*tool, ToolKind::Gmsh);
            assert!(searched.contains("/nonexistent/datum-test/gmsh"));
        }
        other => panic!("expected ToolNotFound, got {other:?}"),
    }
    assert!(err.to_string().contains("apt install libgmsh-dev"));
    assert_eq!(recovered.gmsh.path, real.gmsh.path);
    let absent_library = Toolchain::discover_with(|k| match k {
        "DATUM_GMSH_LIBRARY" => Some("/nonexistent/datum-test/libgmsh.so".into()),
        _ => None,
    })
    .unwrap_err();
    assert!(
        matches!(absent_library, FemError::ToolNotFound { searched, .. }
            if searched.contains("DATUM_GMSH_LIBRARY=/nonexistent/datum-test/libgmsh.so"))
    );
    if let Some(executable) = inherited_executable {
        unsafe { std::env::set_var("DATUM_GMSH", executable) };
    }
}
