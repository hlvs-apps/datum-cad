//! CalculiX: `.inp` writer (C3D10, `*STATIC`, one element set + material per
//! shell-fraction level),
//! the bounded `ccx` run (one thread), and the `.dat` result parser.
//!
//! Results are read from the `.dat` file: nodal displacements (`*NODE
//! PRINT U`) and the six stress components at each of the four integration
//! points of every element (`*EL PRINT S`). Integration-point stresses are
//! extrapolated per element in [`crate::solve`].

use std::fmt::Write as _;
use std::path::Path;
use std::process::Command;
use std::time::Duration;

use crate::case::ResolvedCase;
use crate::error::{FemError, Stage};
use crate::geom::Vec3;
use crate::material::{level_fraction, Material, PrintModel, SHELL_SAMPLES};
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
    levels: &[u8],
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
    // One element set (and material) per shell-fraction level k/64 in use.
    let mut by_level: Vec<Vec<usize>> = vec![Vec::new(); SHELL_SAMPLES + 1];
    for (e, &k) in levels.iter().enumerate() {
        by_level[k as usize].push(e);
    }
    let mut names = Vec::new();
    for (k, ids) in by_level.iter().enumerate() {
        if ids.is_empty() {
            continue;
        }
        let _ = writeln!(s, "*ELEMENT, TYPE=C3D10, ELSET=F{k}");
        for &e in ids {
            let _ = write!(s, "{}", e + 1);
            for &n in &mesh.elements[e] {
                let _ = write!(s, ", {}", n + 1);
            }
            s.push('\n');
        }
        names.push(format!("F{k}"));
    }
    s.push_str("*ELSET, ELSET=EALL\n");
    for chunk in names.chunks(8) {
        let _ = writeln!(s, "{}", chunk.join(", "));
    }
    for (k, ids) in by_level.iter().enumerate() {
        if ids.is_empty() {
            continue;
        }
        let e = material.youngs_modulus * print.stiffness_ratio(level_fraction(k as u8));
        let _ = writeln!(s, "*MATERIAL, NAME=MF{k}");
        s.push_str("*ELASTIC\n");
        num(&mut s, e);
        s.push_str(", ");
        num(&mut s, material.poisson_ratio);
        s.push('\n');
        let _ = writeln!(s, "*SOLID SECTION, ELSET=F{k}, MATERIAL=MF{k}");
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

/// The final increment's results of one `*STEP` of a multi-step (assembly) deck.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct StepResults {
    /// Per node displacement (total, from the undeformed state), mm.
    pub displacement: Vec<Vec3>,
    /// Per element, per integration point stress, MPa.
    pub ip_stress: Vec<[[f64; 6]; 4]>,
    /// Contact pressure per active slave integration point of the final increment:
    /// `(element id, face number, pressure MPa)`.
    pub contact: Vec<(u32, u8, f64)>,
}

/// Parse a `.dat` of `steps` `*STEP`s, each printing `U` for `n_nodes` nodes and `S`
/// for `n_elements` elements (and, optionally, `*CONTACT PRINT CSTR`). Within a step
/// every increment prints; the last one wins. Contact rows are those of each step's
/// LAST increment (an increment with no active contact prints no rows).
pub(crate) fn parse_dat_steps(
    text: &str,
    n_nodes: usize,
    n_elements: usize,
    steps: usize,
) -> Result<Vec<StepResults>, FemError> {
    #[derive(PartialEq)]
    enum Block {
        None,
        Disp,
        Stress,
        Contact,
    }
    struct Acc {
        disp: Vec<Option<Vec3>>,
        stress: Vec<[Option<[f64; 6]>; 4]>,
        contact: Vec<(u32, u8, f64)>,
    }
    let fresh = || Acc {
        disp: vec![None; n_nodes],
        stress: vec![[None; 4]; n_elements],
        contact: Vec::new(),
    };
    let mut accs: Vec<Acc> = Vec::new();
    let mut block = Block::None;
    for (ln, line) in text.lines().enumerate() {
        let ln = ln + 1;
        let t = line.trim();
        if t.is_empty() {
            continue;
        }
        if t.starts_with("S T E P") {
            accs.push(fresh());
            block = Block::None;
            continue;
        }
        if t.starts_with("displacements") {
            if accs.is_empty() {
                accs.push(fresh());
            }
            // A new increment: its contact rows replace the previous increment's.
            if let Some(a) = accs.last_mut() {
                a.contact.clear();
            }
            block = Block::Disp;
            continue;
        }
        if t.starts_with("stresses") {
            block = Block::Stress;
            continue;
        }
        if t.starts_with("contact stress") {
            block = Block::Contact;
            continue;
        }
        if !t.chars().next().is_some_and(|c| c.is_ascii_digit()) {
            block = Block::None;
            continue;
        }
        let Some(acc) = accs.last_mut() else {
            continue;
        };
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
                acc.disp[id - 1] = Some([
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
                    // Spring / other non-solid elements have no `S` rows of this form;
                    // a solid id out of range is a defect.
                    return Err(FemError::parse(
                        "job.dat",
                        format!("line {ln}: element {id} / integration point {ip} out of range"),
                    ));
                }
                let mut s = [0.0; 6];
                for (k, slot) in s.iter_mut().enumerate() {
                    *slot = parse_f(toks[2 + k], ln)?;
                }
                acc.stress[id - 1][ip - 1] = Some(s);
            }
            Block::Contact => {
                if toks.len() != 5 {
                    return Err(FemError::parse(
                        "job.dat",
                        format!("line {ln}: contact stress row needs 5 fields"),
                    ));
                }
                let id = parse_id(toks[0], ln)?;
                let face = parse_id(toks[1], ln)?;
                let press = parse_f(toks[2], ln)?;
                acc.contact
                    .push((id.min(u32::MAX as usize) as u32, face.min(9) as u8, press));
            }
            Block::None => {}
        }
    }
    if accs.len() != steps {
        return Err(FemError::parse(
            "job.dat",
            format!("expected {steps} step(s), found {}", accs.len()),
        ));
    }
    let mut out = Vec::with_capacity(steps);
    for (k, acc) in accs.into_iter().enumerate() {
        let step = k + 1;
        let displacement = acc
            .disp
            .into_iter()
            .enumerate()
            .map(|(i, d)| {
                d.ok_or_else(|| {
                    FemError::parse(
                        "job.dat",
                        format!("step {step}: no displacement for node {}", i + 1),
                    )
                })
            })
            .collect::<Result<Vec<_>, _>>()?;
        let mut ip_stress = Vec::with_capacity(n_elements);
        for (e, ips) in acc.stress.into_iter().enumerate() {
            let mut s = [[0.0; 6]; 4];
            for (g, v) in ips.into_iter().enumerate() {
                s[g] = v.ok_or_else(|| {
                    FemError::parse(
                        "job.dat",
                        format!(
                            "step {step}: no stress for element {} integration point {}",
                            e + 1,
                            g + 1
                        ),
                    )
                })?;
            }
            ip_stress.push(s);
        }
        out.push(StepResults {
            displacement,
            ip_stress,
            contact: acc.contact,
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_steps_and_the_last_increment() {
        let dat = "
                        S T E P       1
 displacements (vx,vy,vz) for set NALL and time  0.5
         1  1.0E+00  0.0E+00  0.0E+00
 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  0.5
         1   1  1.0 0 0 0 0 0
         1   2  1.0 0 0 0 0 0
         1   3  1.0 0 0 0 0 0
         1   4  1.0 0 0 0 0 0
 contact stress (slave element+face,press,tang1,tang2) for all contact elements and time 0.5
         1          2  9.0E+00  0.0 0.0
 displacements (vx,vy,vz) for set NALL and time  1.0
         1  2.0E+00  0.0E+00  0.0E+00
 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  1.0
         1   1  2.0 0 0 0 0 0
         1   2  2.0 0 0 0 0 0
         1   3  2.0 0 0 0 0 0
         1   4  2.0 0 0 0 0 0
                        S T E P       2
 displacements (vx,vy,vz) for set NALL and time  1.0
         1  3.0E+00  0.0E+00  0.0E+00
 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  1.0
         1   1  3.0 0 0 0 0 0
         1   2  3.0 0 0 0 0 0
         1   3  3.0 0 0 0 0 0
         1   4  3.0 0 0 0 0 0
 contact stress (slave element+face,press,tang1,tang2) for all contact elements and time 1.0
         1          2  4.5E+00  0.0 0.0
 relative contact displacement (slave element+face,normal,tang1,tang2) for all contact elements and time 1.0
         1          2 -4.5E-04  0.0 0.0
";
        let r = parse_dat_steps(dat, 1, 1, 2).unwrap();
        assert_eq!(r[0].displacement[0][0], 2.0);
        assert_eq!(r[0].ip_stress[0][3][0], 2.0);
        // The last increment of step 1 printed no contact rows.
        assert!(r[0].contact.is_empty());
        assert_eq!(r[1].displacement[0][0], 3.0);
        assert_eq!(r[1].contact, vec![(1, 2, 4.5)]);
        assert!(parse_dat_steps(dat, 1, 1, 1).is_err());
    }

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
