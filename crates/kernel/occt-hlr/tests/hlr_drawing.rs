// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! HLRBRep_Algo and HLRBRep_HLRToShape on the bodies of oracle/hlr_common.hxx, alone and several at once.

mod common;

use common::{bodies_and_cases, projector};
use occt_hlr::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge as Kind};
use occt_testkit::fs;
use occt_topo::{Explorer, Shape, ShapeEnum};
use serde_json::Value;

const KINDS: [Kind; 5] = [Kind::IsoLine, Kind::OutLine, Kind::Rg1Line, Kind::RgNLine, Kind::Sharp];

/// The first of the compounds that is different, with its first different line.
fn compare_lines(a: &mut Algo, s: Option<&Shape>, want: &Value) -> Option<String> {
    let mut want = want.as_array().unwrap().iter();
    for typ in KINDS {
        for (visible, in_3d) in [(true, false), (true, true), (false, false)] {
            if in_3d && s.is_some() {
                continue;
            }
            let at = format!("{typ:?} visible {visible} 3d {in_3d}");
            let want = want.next().unwrap().as_str().unwrap_or("");
            let got = match compound_of_edges(a, s, typ, visible, in_3d) {
                Err(e) => return Some(format!("{at}: {e}")),
                Ok(s) => s.map_or(String::new(), |s| occt_shapediff::brep_write::write(&s)),
            };
            if got != want {
                let i = want.lines().zip(got.lines()).position(|(a, b)| a != b).unwrap_or(0);
                let line = |t: &str| t.lines().nth(i).unwrap_or_default().to_string();
                return Some(format!("{at}: line {i}: OCCT {:?}, here {:?}", line(want), line(&got)));
            }
        }
    }
    None
}

fn parts(a: &Algo) -> Vec<Vec<f64>> {
    let part = |(p1, t1, p2, t2): (f64, f32, f64, f32)| [p1, t1 as f64, p2, t2 as f64];
    let edges = &a.data_structure().unwrap().edges;
    edges[1..].iter().map(|e| (1..=e.status.nb_visible_part()).flat_map(|k| part(e.status.visible_part(k))).collect()).collect()
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn drawings() {
    let (bodies, cases) = bodies_and_cases("hlr_drawing");
    let mut wrong = Vec::new();
    let mut edges = 0;
    for c in &cases {
        let on: Vec<&str> = c["on"].as_array().unwrap().iter().map(|n| n.as_str().unwrap()).collect();
        let at = format!("{} from {}", on.join("+"), c["view"].as_str().unwrap());
        let mut a = Algo::new();
        for n in &on {
            a.add(&bodies[*n], 0);
        }
        a.set_projector(projector(c));
        if let Err(e) = a.update().and_then(|_| a.hide()) {
            wrong.push(format!("{at}: {e}"));
            continue;
        }
        if c.get("throws").is_some() {
            wrong.push(format!("{at}: OCCT throws {}", c["throws"]));
            continue;
        }
        let got = parts(&a);
        let mut want = fs(&c["parts"]).into_iter();
        let want: Vec<Vec<f64>> = std::iter::from_fn(|| want.next().map(|n| (0..4 * n as usize).map(|_| want.next().unwrap()).collect())).collect();
        edges += got.len();
        if got != want {
            let i = want.iter().zip(&got).position(|(a, b)| a != b).unwrap_or(0);
            let bad = want.iter().zip(&got).filter(|(a, b)| a != b).count();
            wrong.push(format!("{at}: {bad} of {} edges, edge {}: OCCT {:?}, here {:?}", want.len(), i + 1, want[i], got.get(i)));
            continue;
        }
        let mut bad = compare_lines(&mut a, None, &c["lines"]);
        if let Some(by_shape) = c.get("by_shape") {
            for (n, want) in on.iter().zip(by_shape.as_array().unwrap()) {
                bad = bad.or_else(|| compare_lines(&mut a, Some(&bodies[*n]), want).map(|s| format!("of {n}: {s}")));
            }
            let face = Explorer::find(&bodies[on[0]], ShapeEnum::Face).current().clone();
            bad = bad.or_else(|| compare_lines(&mut a, Some(&face), &c["face"]).map(|s| format!("of a face: {s}")));
        }
        if let Some(b) = bad {
            wrong.push(format!("{at}: {b}"));
        }
    }
    println!("{} drawings with {edges} edges, {} different", cases.len(), wrong.len());
    let shown: Vec<_> = wrong.iter().map(|w| w.chars().take(400).collect::<String>()).take(40).collect();
    assert!(wrong.is_empty(), "{}", shown.join("\n"));
}
