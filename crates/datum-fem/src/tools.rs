//! Locating and probing the external tools (`gmsh`, `ccx`).
//!
//! Lookup order per tool: the override variable (`DATUM_GMSH` / `DATUM_CCX`)
//! when set and non-empty — a path, or a bare program name searched on
//! `PATH` — else the plain program name on `PATH`. A set override that does
//! not resolve is an error naming the variable; it never silently falls back
//! to `PATH` (the override is how tests and users pin an exact build).
//!
//! Every resolved tool is version-probed (`gmsh --version`, `ccx -v`); the
//! version string is part of the result-cache key, so a tool upgrade
//! invalidates cached results.

use std::ffi::OsString;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::Duration;

use wait_timeout::ChildExt;

use crate::error::{FemError, Stage, ToolKind, INSTALL_HINT};

/// Wall-clock limit for one version probe.
pub const PROBE_TIMEOUT: Duration = Duration::from_secs(30);

/// A resolved, version-probed external tool.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Tool {
    /// Which tool.
    pub kind: ToolKind,
    /// The executable that will be run.
    pub path: PathBuf,
    /// The version the probe reported (e.g. `4.12.1` for gmsh, `2.21` for ccx).
    pub version: String,
}

/// Both tools the engine needs, resolved and probed.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Toolchain {
    /// The mesher.
    pub gmsh: Tool,
    /// The solver.
    pub ccx: Tool,
}

impl Toolchain {
    /// Resolve and probe both tools from the process environment
    /// (`DATUM_GMSH`, `DATUM_CCX`, `PATH`).
    ///
    /// Errors: [`FemError::ToolNotFound`] (with [`INSTALL_HINT`]) or
    /// [`FemError::ToolUnusable`]. gmsh is checked first.
    pub fn discover() -> Result<Toolchain, FemError> {
        Toolchain::discover_with(|name| std::env::var_os(name))
    }

    /// Like [`Toolchain::discover`] but reading variables through `env`
    /// instead of the process environment (lets tests point an override at a
    /// nonexistent path without mutating global state).
    pub fn discover_with(env: impl Fn(&str) -> Option<OsString>) -> Result<Toolchain, FemError> {
        let gmsh = probe(ToolKind::Gmsh, &locate(ToolKind::Gmsh, &env)?)?;
        let ccx = probe(ToolKind::Ccx, &locate(ToolKind::Ccx, &env)?)?;
        Ok(Toolchain { gmsh, ccx })
    }

    /// Probe two explicit executables (no environment lookup).
    pub fn from_paths(
        gmsh: impl AsRef<Path>,
        ccx: impl AsRef<Path>,
    ) -> Result<Toolchain, FemError> {
        let gmsh = resolve_exact(ToolKind::Gmsh, gmsh.as_ref())?;
        let ccx = resolve_exact(ToolKind::Ccx, ccx.as_ref())?;
        Ok(Toolchain {
            gmsh: probe(ToolKind::Gmsh, &gmsh)?,
            ccx: probe(ToolKind::Ccx, &ccx)?,
        })
    }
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

/// Run the version probe of `kind` at `path` and parse its version.
///
/// gmsh: `gmsh --version` prints the bare version; ccx: `ccx -v` prints
/// `This is Version 2.21` (and exits 201, so the exit code is ignored —
/// the parsed version string is the success criterion).
pub fn probe(kind: ToolKind, path: &Path) -> Result<Tool, FemError> {
    let arg = match kind {
        ToolKind::Gmsh => "--version",
        ToolKind::Ccx => "-v",
    };
    let unusable = |detail: String| FemError::ToolUnusable {
        tool: kind,
        path: path.to_path_buf(),
        detail,
    };
    let mut child = Command::new(path)
        .arg(arg)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| unusable(format!("cannot start it: {e}")))?;
    // Version output is a few bytes, far below the pipe buffer, so waiting
    // before draining cannot deadlock.
    let status = child
        .wait_timeout(PROBE_TIMEOUT)
        .map_err(|e| unusable(format!("wait failed: {e}")))?;
    if status.is_none() {
        let _ = child.kill();
        let _ = child.wait();
        return Err(FemError::Timeout {
            stage: Stage::VersionProbe,
            limit: PROBE_TIMEOUT,
        });
    }
    let mut text = String::new();
    if let Some(mut out) = child.stdout.take() {
        let _ = out.read_to_string(&mut text);
    }
    if let Some(mut err) = child.stderr.take() {
        let mut e = String::new();
        let _ = err.read_to_string(&mut e);
        text.push('\n');
        text.push_str(&e);
    }
    let version = match kind {
        ToolKind::Gmsh => text
            .split_whitespace()
            .find(|t| looks_like_version(t))
            .map(str::to_string),
        ToolKind::Ccx => text
            .split("Version")
            .nth(1)
            .and_then(|rest| rest.split_whitespace().next())
            .filter(|t| looks_like_version(t))
            .map(str::to_string),
    };
    match version {
        Some(version) => Ok(Tool {
            kind,
            path: path.to_path_buf(),
            version,
        }),
        None => Err(unusable(format!(
            "`{} {arg}` printed no version (output: {:?})",
            path.display(),
            text.trim().chars().take(200).collect::<String>()
        ))),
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
                assert!(hint.contains("apt install gmsh calculix-ccx"));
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
            locate(ToolKind::Ccx, &env),
            Err(FemError::ToolNotFound {
                tool: ToolKind::Ccx,
                ..
            })
        ));
    }
}
