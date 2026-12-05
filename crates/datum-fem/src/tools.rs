//! Locate and version-probe Gmsh, and identify the built-in structural solver.
//! Gmsh library versions and solver identities participate in result-cache keys.

use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Duration;

use crate::error::{FemError, Stage, ToolKind, INSTALL_HINT};
use crate::gmsh_worker::Worker;
use crate::process::{run_bounded, RunOutput};

/// Wall-clock limit for one version probe.
pub const PROBE_TIMEOUT: Duration = Duration::from_secs(30);

/// A resolved, version-probed mesher.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Tool {
    /// Which tool.
    pub kind: ToolKind,
    /// The library or executable selected for the meshing run.
    pub path: PathBuf,
    /// Reported version and, for the library worker, its backend identifier.
    pub version: String,
    /// Whether this path identifies a Gmsh shared library.
    pub shared_library: bool,
}

/// The mesher and the numerical backend used for cache identity.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Toolchain {
    /// The mesher.
    pub gmsh: Tool,
    /// Native solver revision, execution policy, and accelerator identity.
    pub solver_version: String,
}

impl Toolchain {
    /// Discover the Gmsh shared library and identify the numerical backend.
    ///
    /// `DATUM_GMSH_LIBRARY` pins a library file. `DATUM_GMSH` selects a
    /// legacy executable in preference to the library when explicitly set.
    pub fn discover() -> Result<Toolchain, FemError> {
        Toolchain::discover_with(|name| std::env::var_os(name))
    }

    /// Like [`Toolchain::discover`] but reading variables through `env`
    /// instead of the process environment (lets tests point an override at a
    /// nonexistent path without mutating global state).
    pub fn discover_with(env: impl Fn(&str) -> Option<OsString>) -> Result<Toolchain, FemError> {
        let kind = ToolKind::Gmsh;
        let gmsh = if env(kind.env_var()).is_some_and(|v| !v.is_empty()) {
            probe(kind, &locate(kind, &env)?)?
        } else {
            probe_library(env("DATUM_GMSH_LIBRARY").filter(|v| !v.is_empty()))?
        };
        Self::with_gmsh(gmsh)
    }

    /// Probe an explicitly selected legacy Gmsh executable.
    pub fn from_gmsh(gmsh: impl AsRef<Path>) -> Result<Self, FemError> {
        let path = resolve_exact(ToolKind::Gmsh, gmsh.as_ref())?;
        Self::with_gmsh(probe(ToolKind::Gmsh, &path)?)
    }

    fn with_gmsh(gmsh: Tool) -> Result<Self, FemError> {
        let backend =
            datum_cudss::cache_identity().map_err(|detail| FemError::SolverFailed { detail })?;
        Ok(Self {
            gmsh,
            solver_version: format!("FieldCraft 0.9.1 ({backend})"),
        })
    }
}

pub(crate) fn describe_work(work: datum_cudss::Usage) -> String {
    let mut parts = vec![format!("{} CPU solves", work.cpu_selections)];
    if work.cpu_iterative_solves > 0 {
        parts.push(format!(
            "{} CPU two-level PCG solves ({} iterations)",
            work.cpu_iterative_solves, work.cpu_iterations
        ));
    }
    if work.gpu_solves > 0 || work.fallbacks > 0 {
        parts.push(format!(
            "{} CUDA solves ({} symbolic analyses, {} numeric factorizations)",
            work.gpu_solves, work.symbolic_analyses, work.numeric_factorizations
        ));
        if work.gpu_iterative_solves > 0 {
            parts.push(format!(
                "{} CUDA two-level PCG solves ({} iterations)",
                work.gpu_iterative_solves, work.gpu_iterations
            ));
        }
        parts.push(format!("{} CPU fallbacks", work.fallbacks));
        if work.fallbacks > 0 {
            if let Some(reason) = datum_cudss::last_fallback_reason() {
                parts.push(format!("last CUDA failure: {reason}"));
            }
        }
    }
    parts.join(", ")
}

fn resolve_exact(kind: ToolKind, path: &Path) -> Result<PathBuf, FemError> {
    which::which(path).map_err(|_| FemError::ToolNotFound {
        tool: kind,
        searched: path.display().to_string(),
        hint: INSTALL_HINT,
    })
}

/// Resolve one tool's executable path (no version probe).
///
/// Reads `kind.env_var()` and `PATH` through `env`. A set, non-empty override
/// that does not resolve is [`FemError::ToolNotFound`] naming the variable.
pub fn locate(
    kind: ToolKind,
    env: &impl Fn(&str) -> Option<OsString>,
) -> Result<PathBuf, FemError> {
    let path_var = env("PATH");
    let cwd = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("/"));
    if let Some(over) = env(kind.env_var()).filter(|v| !v.is_empty()) {
        return which::which_in(&over, path_var.as_ref(), &cwd).map_err(|_| {
            FemError::ToolNotFound {
                tool: kind,
                searched: format!("{}={}", kind.env_var(), over.to_string_lossy()),
                hint: INSTALL_HINT,
            }
        });
    }
    which::which_in(kind.program(), path_var.as_ref(), &cwd).map_err(|_| FemError::ToolNotFound {
        tool: kind,
        searched: format!("PATH (and {} is unset)", kind.env_var()),
        hint: INSTALL_HINT,
    })
}

impl Tool {
    pub(crate) fn mesh(&self, work_dir: &Path, timeout: Duration) -> Result<RunOutput, FemError> {
        if self.shared_library {
            return Worker::new()
                .map_err(|e| FemError::io("prepare Gmsh library worker", e))?
                .run(Stage::Mesh, &self.path, work_dir, timeout);
        }
        let mut cmd = Command::new(&self.path);
        cmd.args(["driver.geo", "-nt", "1", "-"])
            .env("GMSH_HOME", ".");
        run_bounded(cmd, work_dir, "gmsh", Stage::Mesh, timeout).map_err(FemError::from)
    }
}

#[cfg(target_os = "linux")]
const LIBRARY_NAMES: &[&str] = &[
    "libgmsh.so",
    "libgmsh.so.4.15",
    "libgmsh.so.4.14",
    "libgmsh.so.4.13",
    "libgmsh.so.4.12",
];
#[cfg(target_os = "macos")]
const LIBRARY_NAMES: &[&str] = &[
    "libgmsh.dylib",
    "libgmsh.4.15.dylib",
    "libgmsh.4.14.dylib",
    "libgmsh.4.13.dylib",
    "libgmsh.4.12.dylib",
];
#[cfg(windows)]
const LIBRARY_NAMES: &[&str] = &[
    "gmsh.dll",
    "gmsh-4.15.dll",
    "gmsh-4.14.dll",
    "gmsh-4.13.dll",
    "gmsh-4.12.dll",
];
#[cfg(not(any(target_os = "linux", target_os = "macos", windows)))]
const LIBRARY_NAMES: &[&str] = &["libgmsh.so"];

fn probe_library(over: Option<OsString>) -> Result<Tool, FemError> {
    let kind = ToolKind::Gmsh;
    let missing = |searched| FemError::ToolNotFound {
        tool: kind,
        searched,
        hint: INSTALL_HINT,
    };
    let paths = if let Some(over) = &over {
        let path = PathBuf::from(over);
        vec![path
            .canonicalize()
            .map_err(|_| missing(format!("DATUM_GMSH_LIBRARY={}", path.display())))?]
    } else {
        LIBRARY_NAMES.iter().map(PathBuf::from).collect()
    };
    let work_dir =
        tempfile::tempdir().map_err(|e| FemError::io("create Gmsh probe directory", e))?;
    let worker = Worker::new().map_err(|e| FemError::io("prepare Gmsh library worker", e))?;
    let mut unusable = None;
    for path in paths {
        let output = worker
            .run(Stage::VersionProbe, &path, work_dir.path(), PROBE_TIMEOUT)
            .map_err(|error| probe_failure(error, kind, &path))?;
        if output.code == Some(2) && over.is_none() {
            continue;
        }
        let version = output
            .stdout
            .lines()
            .find_map(|line| line.strip_prefix("DATUM_GMSH_VERSION "))
            .filter(|v| looks_like_version(v));
        match version {
            Some(version) if output.code == Some(0) => {
                return Ok(Tool {
                    kind,
                    path,
                    version: format!("{version} (libgmsh)"),
                    shared_library: true,
                });
            }
            _ => {
                unusable = Some(FemError::ToolUnusable {
                    tool: kind,
                    path,
                    detail: probe_detail(&output),
                })
            }
        }
    }
    Err(unusable.unwrap_or_else(|| {
        missing(format!(
            "system shared-library paths for {}",
            LIBRARY_NAMES.join(", ")
        ))
    }))
}

fn probe_failure(error: FemError, kind: ToolKind, path: &Path) -> FemError {
    if matches!(error, FemError::Timeout { .. }) {
        error
    } else {
        FemError::ToolUnusable {
            tool: kind,
            path: path.to_path_buf(),
            detail: error.to_string(),
        }
    }
}

fn probe_detail(output: &RunOutput) -> String {
    format!(
        "version probe exited with {:?} (output: {:?})",
        output.code,
        format!("{}\n{}", output.stdout, output.stderr)
            .trim()
            .chars()
            .take(500)
            .collect::<String>()
    )
}

/// Run the version probe of an explicitly selected legacy executable.
pub fn probe(kind: ToolKind, path: &Path) -> Result<Tool, FemError> {
    let dir = tempfile::tempdir().map_err(|e| FemError::io("create Gmsh probe directory", e))?;
    let mut cmd = Command::new(path);
    cmd.arg("--version");
    let output = run_bounded(cmd, dir.path(), "probe", Stage::VersionProbe, PROBE_TIMEOUT)
        .map_err(|error| probe_failure(error.into(), kind, path))?;
    let version = output
        .stdout
        .split_whitespace()
        .chain(output.stderr.split_whitespace())
        .find(|t| looks_like_version(t));
    match version {
        Some(version) if output.code == Some(0) => Ok(Tool {
            kind,
            path: path.to_path_buf(),
            version: version.to_string(),
            shared_library: false,
        }),
        _ => Err(FemError::ToolUnusable {
            tool: kind,
            path: path.to_path_buf(),
            detail: probe_detail(&output),
        }),
    }
}

/// A version token: dotted digits (`4.12.1`, `2.21`), optionally followed by a
/// packaging suffix after `-` / `+` / `~` — Debian/Ubuntu's gmsh prints `4.14.0-git`.
/// The whole token (suffix included) is the reported version.
fn looks_like_version(t: &str) -> bool {
    let core = t.split(['-', '+', '~']).next().unwrap_or_default();
    core.contains('.')
        && core.chars().next().is_some_and(|c| c.is_ascii_digit())
        && core.chars().all(|c| c.is_ascii_digit() || c == '.')
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn version_shapes() {
        assert!(looks_like_version("4.12.1"));
        assert!(looks_like_version("2.21"));
        // Ubuntu 26.04's gmsh 4.14 (`gmsh --version` → `4.14.0-git`).
        assert!(looks_like_version("4.14.0-git"));
        assert!(looks_like_version("4.14.0+ds1"));
        assert!(!looks_like_version("Info"));
        assert!(!looks_like_version("4"));
        assert!(!looks_like_version("4-git"));
        assert!(!looks_like_version("-git"));
        assert!(!looks_like_version("v4.14"));
    }

    #[test]
    fn override_to_missing_path_is_tool_not_found() {
        let env = |k: &str| match k {
            "DATUM_GMSH" => Some(OsString::from("/nonexistent/gmsh")),
            "PATH" => std::env::var_os("PATH"),
            _ => None,
        };
        match locate(ToolKind::Gmsh, &env) {
            Err(FemError::ToolNotFound {
                tool,
                searched,
                hint,
            }) => {
                assert_eq!(tool, ToolKind::Gmsh);
                assert!(
                    searched.contains("DATUM_GMSH=/nonexistent/gmsh"),
                    "{searched}"
                );
                assert!(hint.contains("libgmsh"));
            }
            other => panic!("expected ToolNotFound, got {other:?}"),
        }
    }

    #[test]
    fn empty_path_is_tool_not_found() {
        let env = |k: &str| match k {
            "PATH" => Some(OsString::from("")),
            _ => None,
        };
        assert!(matches!(
            locate(ToolKind::Gmsh, &env),
            Err(FemError::ToolNotFound {
                tool: ToolKind::Gmsh,
                ..
            })
        ));
    }
}
