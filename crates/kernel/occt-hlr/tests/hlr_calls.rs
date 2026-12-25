// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Random sequences of calls on one algorithm (oracle/hlr_calls.cpp): every answer equal to OCCT's, to the last bit.
//! `HLR_CALLS=<file>` takes the cases from another file.

use occt_gp::{Ax2, Dir, Pnt, XYZ};
use occt_hlr::hlralgo::Projector;
use occt_hlr::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge as Kind};
use occt_testkit::{fa, fs};
use occt_prim::api::MakeBox;
use occt_topo::{Builder, Explorer, Shape, ShapeEnum};
use serde_json::Value;
use std::panic::{catch_unwind, AssertUnwindSafe};

const KINDS: [Kind; 5] = [Kind::IsoLine, Kind::OutLine, Kind::Rg1Line, Kind::RgNLine, Kind::Sharp];

fn sum(s: Option<&Shape>) -> String {
    let Some(s) = s else { return "0".into() };
    let sum = occt_topo::brep_tools::write(s).bytes().fold(0xcbf29ce484222325u64, |h, c| (h ^ c as u64).wrapping_mul(0x100000001b3));
    format!("{} {sum:016x}", Explorer::find(s, ShapeEnum::Edge).count())
}

fn play(c: &Value) -> Result<Vec<(usize, String)>, String> {
    let e = |e: occt_hlr::Error| e.to_string();
    let bodies: Vec<Shape> = c["bodies"].as_array().unwrap().iter().map(|t| occt_shapediff::read_text(t.as_str().unwrap()).unwrap()).collect();
    let views: Vec<[f64; 3]> = c["views"].as_array().unwrap().iter().map(fa).collect();
    let mut a = Algo::new();
    a.set_as_occt(true);
    let mut answers = Vec::new();
    for (n, call) in c["calls"].as_array().unwrap().iter().enumerate() {
        let call = fs(call);
        let (x, y) = (call[1] as usize, call[2] as usize);
        match call[0] as i32 {
            0 => a.add(&bodies[x], y as i32),
            1 => a.remove(x).map_err(e)?,
            2 => {
                let [u, v, w] = views[x];
                a.set_projector(Projector::from_ax2(&Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::from_xyz_unchecked(XYZ::new(u, v, w)))));
            }
            3 => a.update().map_err(e)?,
            4 => a.hide().map_err(e)?,
            5 => a.hide_by_itself(x).map_err(e)?,
            6 => a.hide_by(x, y).map_err(e)?,
            7 => a.partial_hide().map_err(e)?,
            8 | 9 => a.set_all_visible(call[0] == 8.0, None).map_err(e)?,
            10 | 11 => a.set_all_visible(call[0] == 10.0, Some(x)).map_err(e)?,
            12 => a.nullify_outlined_shapes(),
            13 => {
                let of = (call[1] >= 0.0).then(|| &bodies[x]);
                let mut all = String::new();
                for k in KINDS {
                    for (visible, in_3d) in [(true, false), (true, true), (false, false), (false, true)] {
                        all += &sum(compound_of_edges(&mut a, of, k, visible, in_3d).map_err(e)?.as_ref());
                        all.push(';');
                    }
                }
                answers.push((n, all));
            }
            _ => answers.push((n, a.index(&bodies[x]).to_string())),
        }
    }
    Ok(answers)
}

fn compare(name: &str) {
    let p = std::env::var("HLR_CALLS").map(Into::into).unwrap_or_else(|_| occt_testkit::golden_path(name));
    let text = std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()));
    let (mut cases, mut answers, mut wrong) = (0, 0, Vec::new());
    for l in text.lines().map(|l| l.trim_end_matches(',')).filter(|l| l.starts_with("{\"id\"")) {
        let c: Value = serde_json::from_str(l).expect("a case");
        cases += 1;
        let got = catch_unwind(AssertUnwindSafe(|| play(&c))).unwrap_or_else(|_| Err("PANIC".into()));
        let got = match got {
            Ok(g) => g,
            Err(e) => {
                wrong.push(format!("{}: {e}", c["id"]));
                continue;
            }
        };
        let want = c["answers"].as_array().unwrap();
        assert_eq!(got.len(), want.len());
        answers += want.len();
        // A compound without anything is the same as none.
        let plain = |s: &str| s.split(';').map(|p| if p.starts_with("0 ") { "0" } else { p }).collect::<Vec<_>>().join(";");
        if let Some(((n, g), w)) = got.iter().zip(want).find(|((_, g), w)| plain(g) != plain(w.as_str().unwrap())) {
            let first = g.split(';').zip(w.as_str().unwrap().split(';')).position(|(a, b)| a != b);
            wrong.push(format!("{}: call {n} {}, compound {first:?}: OCCT {w}, here {g}", c["id"], c["calls"][n]));
        }
    }
    println!("{cases} sequences of calls, {answers} answers, {} different", wrong.len());
    wrong.iter().for_each(|w| println!("WRONG {}", w.chars().take(500).collect::<String>()));
    assert!(wrong.is_empty(), "{} of {cases} different", wrong.len());
}

/// The list of what was passed over holds that of the last drawing only.
#[test]
fn failures_of_the_last_drawing() {
    // An edge without a curve cannot be loaded.
    let broken = Builder.make_edge(None, 1e-7).into_shape();
    let block = MakeBox::new(1.0, 2.0, 3.0).solid().unwrap().into_shape();
    let mut a = Algo::new();
    let draw = |a: &mut Algo| {
        a.set_projector(Projector::from_ax2(&Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::DZ)));
        a.update().unwrap();
        a.hide().unwrap();
        a.failures().len()
    };
    a.add(&block, 0);
    a.add(&broken, 0);
    assert_eq!([draw(&mut a), draw(&mut a)], [1, 1]);
    a.remove(2).unwrap();
    assert!(a.failures().is_empty());
    assert_eq!(draw(&mut a), 0);
}

#[test]
fn sequences_of_calls() {
    compare("hlr_calls_few");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_sequences_of_calls() {
    compare("hlr_calls");
}
