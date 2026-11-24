//! CalculiX: `.inp` writer (C3D10, `*STATIC`, one element set per zone),
//! the bounded `ccx` run (one thread), and the `.dat` result parser.
//!
//! Results are read from the `.dat` file: nodal displacements (`*NODE
//! PRINT U`) and the six stress components at each of the four integration
//! points of every element (`*EL PRINT S`). Integration-point stresses are
//! extrapolated per element in [`crate::solve`], so no stress is averaged
//! across the shell/infill interface by the solver.

use std::fmt::Write as _;
use std::path::Path;
use std::process::Command;
use std::time::Duration;

use crate::case::ResolvedCase;
use crate::error::{FemError, Stage};
use crate::geom::Vec3;
use crate::material::{Material, PrintModel, Zone};
use crate::mesh::TetMesh;
use crate::process::run_bounded;
use crate::tools::Toolchain;

/// Raw CalculiX results.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct CcxResults {
    /// Per node displacement, mm.
    pub displacement: Vec<Vec3>,
    /// Per element, per integration point: `[sxx, syy, szz, sxy, sxz, syz]`, MPa.
    pub ip_stress: Vec<[[f64; 6]; 4]>,
}

/// Write a real for a CalculiX card.
///
/// ccx reads real fields with Fortran `(f20.0)` from the first 20 characters
/// of the field, so a longer literal is silently truncated (e.g.
/// `1.234567890123456e-10` would read as `…e-1`). `{:.12e}` has 13
/// significant digits and is at most 20 characters (`-1.234567890123e-308`).
fn num(out: &mut String, v: f64) {
    let _ = write!(out, "{}", ccx_real(v));
}

pub(crate) fn ccx_real(v: f64) -> String {
    format!("{v:.12e}")
}

/// Write the CalculiX input deck.
pub(crate) fn write_inp(
    mesh: &TetMesh,
    zones: &[Zone],
    case: &ResolvedCase,
    material: &Material,
    print: &PrintModel,
    title: &str,
) -> String {
    let mut s = String::with_capacity(mesh.nodes.len() * 64 + mesh.elements.len() * 80);
    s.push_str("*HEADING\n");
    // Heading text is free-form; keep it to safe characters.
    let safe: String = title
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == ' ' || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .take(70)
        .collect();
    let _ = writeln!(s, "datum-fem {safe}");
    s.push_str("*NODE, NSET=NALL\n");
    for (i, p) in mesh.nodes.iter().enumerate() {
        let _ = write!(s, "{}, ", i + 1);
        num(&mut s, p[0]);
        s.push_str(", ");
        num(&mut s, p[1]);
        s.push_str(", ");
        num(&mut s, p[2]);
        s.push('\n');
    }
    let mut used = [false; 2];
    for zone in Zone::ALL {
        let ids: Vec<usize> = (0..mesh.elements.len())
            .filter(|&e| zones[e] == zone)
            .collect();
        if ids.is_empty() {
            continue;
        }
        used[zone.index()] = true;
        let _ = writeln!(s, "*ELEMENT, TYPE=C3D10, ELSET={}", set_name(zone));
        for e in ids {
            let _ = write!(s, "{}", e + 1);
            for &n in &mesh.elements[e] {
                let _ = write!(s, ", {}", n + 1);
            }
            s.push('\n');
        }
    }
    s.push_str("*ELSET, ELSET=EALL\n");
    let names: Vec<&str> = Zone::ALL
        .iter()
        .filter(|z| used[z.index()])
        .map(|&z| set_name(z))
        .collect();
    let _ = writeln!(s, "{}", names.join(", "));
    let ratio = print.infill_ratio();
    for zone in Zone::ALL.iter().copied().filter(|z| used[z.index()]) {
        let e = match zone {
            Zone::Shell => material.youngs_modulus,
            Zone::Infill => material.youngs_modulus * ratio,
        };
        let _ = writeln!(s, "*MATERIAL, NAME=M{}", set_name(zone));
        s.push_str("*ELASTIC\n");
        num(&mut s, e);
        s.push_str(", ");
        num(&mut s, material.poisson_ratio);
        s.push('\n');
        let _ = writeln!(
            s,
            "*SOLID SECTION, ELSET={0}, MATERIAL=M{0}",
            set_name(zone)
        );
    }
    s.push_str("*NSET, NSET=NFIXED\n");
    let fixed: Vec<usize> = (0..case.fixed.len()).filter(|&n| case.fixed[n]).collect();
    for chunk in fixed.chunks(8) {
        let line: Vec<String> = chunk.iter().map(|n| (n + 1).to_string()).collect();
        let _ = writeln!(s, "{}", line.join(", "));
    }
    s.push_str("*BOUNDARY\nNFIXED, 1, 3\n");
    s.push_str("*STEP\n*STATIC, SOLVER=SPOOLES\n");
    if !case.nodal_forces.is_empty() {
        s.push_str("*CLOAD\n");
        for (n, f) in &case.nodal_forces {
            for (k, v) in f.iter().enumerate() {
                if *v != 0.0 {
                    let _ = write!(s, "{}, {}, ", n + 1, k + 1);
                    num(&mut s, *v);
                    s.push('\n');
                }
            }
        }
    }
    s.push_str("*NODE PRINT, NSET=NALL\nU\n*EL PRINT, ELSET=EALL\nS\n*END STEP\n");
    s
}

fn set_name(zone: Zone) -> &'static str {
    match zone {
        Zone::Shell => "SHELL",
        Zone::Infill => "INFILL",
    }
}

/// Run `ccx -i job` in `work_dir` (the deck must already be `job.inp`).
pub(crate) fn run_ccx(
    tools: &Toolchain,
    work_dir: &Path,
    timeout: Duration,
) -> Result<String, FemError> {
    let _ = std::fs::remove_file(work_dir.join("job.dat"));
    let mut cmd = Command::new(&tools.ccx.path);
    cmd.arg("-i").arg("job");
    let out = run_bounded(cmd, work_dir, "ccx", Stage::Solve, timeout)?;
    let log = format!("{}\n{}", out.stdout, out.stderr);
    let errors: Vec<String> = log
        .lines()
        .filter(|l| l.contains("*ERROR") || l.to_ascii_lowercase().contains("singular"))
        .map(|l| l.trim().to_string())
        .collect();
    if !errors.is_empty() {
        return Err(FemError::SolverFailed {
            detail: errors.join("; "),
        });
    }
    if !log.contains("Job finished") {
        return Err(FemError::SolverFailed {
            detail: format!(
                "ccx exited with {:?} without finishing (see {})",
                out.code,
                work_dir.join("ccx.stdout").display()
            ),
        });
    }
    let dat = work_dir.join("job.dat");
    std::fs::read_to_string(&dat).map_err(|e| FemError::io(format!("read {}", dat.display()), e))
}

fn parse_f(tok: &str, line: usize) -> Result<f64, FemError> {
    match tok.parse::<f64>() {
        Ok(v) if v.is_finite() => Ok(v),
        _ => Err(FemError::parse(
            "job.dat",
            format!("line {line}: expected a finite number, got {tok:?}"),
        )),
    }
}

fn parse_id(tok: &str, line: usize) -> Result<usize, FemError> {
    tok.parse::<usize>().map_err(|_| {
        FemError::parse(
            "job.dat",
            format!("line {line}: expected an id, got {tok:?}"),
        )
    })
}

/// Parse the `.dat` blocks written by [`write_inp`]'s print requests.
pub(crate) fn parse_dat(
    text: &str,
    n_nodes: usize,
    n_elements: usize,
) -> Result<CcxResults, FemError> {
    #[derive(PartialEq)]
    enum Block {
        None,
        Disp,
        Stress,
    }
    let mut block = Block::None;
    let mut disp: Vec<Option<Vec3>> = vec![None; n_nodes];
    let mut stress: Vec<[Option<[f64; 6]>; 4]> = vec![[None; 4]; n_elements];
    for (ln, line) in text.lines().enumerate() {
        let ln = ln + 1;
        let t = line.trim();
        if t.is_empty() {
            continue;
        }
        if t.starts_with("displacements") {
            block = Block::Disp;
            continue;
        }
        if t.starts_with("stresses") {
            block = Block::Stress;
            continue;
        }
        let first_is_digit = t.chars().next().is_some_and(|c| c.is_ascii_digit());
        if !first_is_digit {
            block = Block::None;
            continue;
        }
        let toks: Vec<&str> = t.split_whitespace().collect();
        match block {
            Block::Disp => {
                if toks.len() != 4 {
                    return Err(FemError::parse(
                        "job.dat",
                        format!("line {ln}: displacement row needs 4 fields"),
                    ));
                }
                let id = parse_id(toks[0], ln)?;
                if id == 0 || id > n_nodes {
                    return Err(FemError::parse(
                        "job.dat",
                        format!("line {ln}: node {id} out of range"),
                    ));
                }
                disp[id - 1] = Some([
                    parse_f(toks[1], ln)?,
                    parse_f(toks[2], ln)?,
                    parse_f(toks[3], ln)?,
                ]);
            }
            Block::Stress => {
                if toks.len() != 8 {
                    return Err(FemError::parse(
                        "job.dat",
                        format!("line {ln}: stress row needs 8 fields"),
                    ));
                }
                let id = parse_id(toks[0], ln)?;
                let ip = parse_id(toks[1], ln)?;
                if id == 0 || id > n_elements || ip == 0 || ip > 4 {
                    return Err(FemError::parse(
                        "job.dat",
                        format!("line {ln}: element {id} / integration point {ip} out of range"),
                    ));
                }
                let mut s = [0.0; 6];
                for (k, slot) in s.iter_mut().enumerate() {
                    *slot = parse_f(toks[2 + k], ln)?;
                }
                stress[id - 1][ip - 1] = Some(s);
            }
            Block::None => {}
        }
    }
    let displacement = disp
        .into_iter()
        .enumerate()
        .map(|(i, d)| {
            d.ok_or_else(|| {
                FemError::parse("job.dat", format!("no displacement for node {}", i + 1))
            })
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut ip_stress = Vec::with_capacity(n_elements);
    for (e, ips) in stress.into_iter().enumerate() {
        let mut out = [[0.0; 6]; 4];
        for (g, s) in ips.into_iter().enumerate() {
            out[g] = s.ok_or_else(|| {
                FemError::parse(
                    "job.dat",
                    format!(
                        "no stress for element {} integration point {}",
                        e + 1,
                        g + 1
                    ),
                )
            })?;
        }
        ip_stress.push(out);
    }
    Ok(CcxResults {
        displacement,
        ip_stress,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const DAT: &str = "
                        S T E P       1


                                INCREMENT     1


 displacements (vx,vy,vz) for set NALL and time  0.1000000E+01

         1  0.000000E+00  0.000000E+00  0.000000E+00
         2 -4.574050E-03 -1.932342E-02  1.759977E-03

 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  0.1000000E+01

         1   1 -1.776357E-14  7.568540E+00  2.912461E+01 -6.100737E-01 -7.339215E-15  1.337469E+00
         1   2  1.154632E-14 -1.333844E+00 -1.112461E+01  1.334403E-15 -1.334403E-15  2.001604E-15
         1   3  4.440892E-15 -4.506227E+00 -1.112461E+01  6.100737E-01  1.401123E-14 -1.337469E+00
         1   4 -5.329071E-15  6.136994E-01  2.912461E+01 -6.672013E-16 -1.067522E-14 -1.067522E-14
";

    #[test]
    fn reals_fit_the_ccx_field_width() {
        for v in [
            -1.234_567_890_123_456_7e-10,
            -f64::MAX,
            -f64::MIN_POSITIVE,
            -5e-324,
            -0.0,
            1.0 / 3.0,
            -100.0 / 3.0,
        ] {
            let s = ccx_real(v);
            assert!(s.len() <= 20, "{s} is {} chars", s.len());
            let back: f64 = s.parse().unwrap();
            assert!((back - v).abs() <= v.abs() * 1e-12, "{s}");
        }
    }

    #[test]
    fn parses_ccx_dat_blocks() {
        let r = parse_dat(DAT, 2, 1).unwrap();
        assert_eq!(
            r.displacement[1],
            [-4.574050E-03, -1.932342E-02, 1.759977E-03]
        );
        assert_eq!(r.ip_stress[0][0][2], 2.912461E+01);
        assert_eq!(r.ip_stress[0][3][1], 6.136994E-01);
    }

    #[test]
    fn missing_rows_are_parse_errors() {
        assert!(matches!(parse_dat(DAT, 3, 1), Err(FemError::Parse { .. })));
        assert!(matches!(parse_dat(DAT, 2, 2), Err(FemError::Parse { .. })));
    }
}
