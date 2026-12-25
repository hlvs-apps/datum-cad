// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMAT2d_BisectingLocus against goldens/mat2d_locus.json (oracle/mat2d_locus.cpp): the ring of elements, the arcs
//! with their bisectors and nodes, and the shapes the elements come from. And what the repairs do to them.

use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_mat2d::bisector::BisectorCurve;
use occt_mat2d::brep_mat2d::{BisectingLocus, Explorer, LinkTopoBilo};
use occt_mat2d::mat::Side;
use occt_mat2d::mat2d::Geometry;
use occt_mat2d::{JoinType, Result, Rules};
use occt_testkit::{fs, golden, ulps};
use occt_topo::top_exp::map_shapes_all;
use occt_topo::top_tools::IndexedMapOfShape;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{brep_tools, topods, Face, Orientation};
use serde_json::Value;

struct Locus {
    nb: Vec<f64>,
    elts: Vec<Vec<f64>>,
    arcs: Vec<Vec<f64>>,
}

fn kind(c: &Curve2d) -> f64 {
    match c {
        Curve2d::Line(_) => 0.,
        Curve2d::Circle(_) => 1.,
        Curve2d::Ellipse(_) => 2.,
        Curve2d::Hyperbola(_) => 3.,
        Curve2d::Parabola(_) => 4.,
        Curve2d::Bezier(_) => 5.,
        Curve2d::BSpline(_) => 6.,
        Curve2d::Offset(_) => 7.,
        _ => 8.,
    }
}

fn locus(f: &Face, open: bool, side: Side, join: JoinType, rules: Rules) -> Result<Option<Locus>> {
    let ex = Explorer::new(f)?;
    let bl = BisectingLocus::new(&ex, 1, side, join, open, rules)?;
    if !bl.is_done() {
        return Ok(None);
    }
    let link = LinkTopoBilo::new(&ex, &bl)?;
    let mut map = IndexedMapOfShape::new();
    map_shapes_all(ex.shape(), &mut map, true, true);
    let g = bl.graph();
    let nb = [g.number_of_arcs(), g.number_of_nodes(), g.number_of_basic_elts(), g.number_of_infinite_nodes()];
    let mut elts = Vec::new();
    for c in 1..=bl.number_of_contours() {
        for i in 1..=bl.number_of_elts(c)? {
            let e = bl.basic_elt(c, i)?;
            let mut v = vec![c as f64, g[e].index as f64, g[e].geom_index as f64];
            match bl.geom_elt(e)? {
                Geometry::Point(p) => v.extend([-1., p.x(), p.y()]),
                geo => {
                    let t = geo.trimmed()?;
                    let (a, b) = (t.start_point()?, t.end_point()?);
                    v.extend([kind(t.basis_curve()), t.first_parameter(), t.last_parameter(), a.x(), a.y(), b.x(), b.y()]);
                }
            }
            let s = link.generating_shape(e)?;
            v.push(map.find_index(s) as f64);
            v.push(match s.orientation() {
                Orientation::Forward => 0.,
                Orientation::Reversed => 1.,
                Orientation::Internal => 2.,
                Orientation::External => 3.,
            });
            elts.push(v);
        }
    }
    let mut arcs = Vec::new();
    for i in 1..=g.number_of_arcs() {
        let id = g.arc(i)?;
        let a = &g[id];
        let (b, rev) = bl.geom_bis(id)?;
        let t = b.value();
        let (n1, n2) = (a.first_node()?, a.second_node()?);
        let mut v = vec![
            a.geom_index as f64,
            g[a.first_element].index as f64,
            g[a.second_element].index as f64,
            g[n1].index as f64,
            g[n1].distance,
            g[n2].index as f64,
            g[n2].distance,
            rev as i32 as f64,
        ];
        for n in [n1, n2] {
            if !g[n].infinite() {
                let p = bl.geom_node(n)?;
                v.extend([p.x(), p.y()]);
            }
        }
        v.push(match BisectorCurve::of_trimmed(t)? {
            BisectorCurve::Ana(x) => kind(x.geom2d_curve()),
            BisectorCurve::CC(_) => 10.,
            BisectorCurve::PC(_) => 20.,
        });
        let (u1, u2) = (t.first_parameter(), t.last_parameter());
        v.extend([u1, u2]);
        let e = if u2 > 1e50 { u1 + 5. } else { u2 };
        for u in [u1, 0.7 * u1 + 0.3 * e, e] {
            let p = t.d0(u)?;
            v.extend([p.x(), p.y()]);
        }
        arcs.push(v);
    }
    Ok(Some(Locus { nb: nb.map(f64::from).to_vec(), elts, arcs }))
}

/// How the answers of OCCT and the port compare: the largest difference in a last place and as a number, or why they
/// are not alike.
fn compare(name: &str, want: &Value, got: &Result<Option<Locus>>) -> std::result::Result<(u64, f64), String> {
    let got = match (want, got) {
        (Value::String(_), Err(_)) => return Ok((0, 0.)),
        (Value::String(s), Ok(_)) if s == "crash" || s == "hang" => return Ok((0, 0.)),
        (Value::String(s), Ok(_)) => return Err(format!("{name}: OCCT {s}, the port has an answer")),
        (_, Err(e)) => return Err(format!("{name}: {e}")),
        (w, Ok(None)) => return if w["done"] == 0 { Ok((0, 0.)) } else { Err(format!("{name}: not done")) },
        (_, Ok(Some(l))) => l,
    };
    if want["done"] == 0 {
        return Err(format!("{name}: done, OCCT is not"));
    }
    let list = |v: &Value| -> Vec<Vec<f64>> { v.as_array().unwrap().iter().map(fs).collect() };
    let mut worst = (0, 0.);
    let nb = vec![fs(&want["nb"])];
    for (what, w, g) in [
        ("nb", &nb, &vec![got.nb.clone()]),
        ("elts", &list(&want["elts"]), &got.elts),
        ("arcs", &list(&want["arcs"]), &got.arcs),
    ] {
        if w.len() != g.len() {
            return Err(format!("{name}: {what}: {} of {}\n want {w:?}\n got  {g:?}", g.len(), w.len()));
        }
        for (i, (a, b)) in w.iter().zip(g).enumerate() {
            if a.len() != b.len() {
                return Err(format!("{name}: {what} {i}: {b:?}, OCCT {a:?}"));
            }
            for (x, y) in a.iter().zip(b) {
                let d = (x - y).abs();
                if d > 1e-9 * (1. + x.abs()) {
                    return Err(format!("{name}: {what} {i}:\n want {a:?}\n got  {b:?}"));
                }
                if ulps(*x, *y) > 0 && std::env::var_os("DIFFS").is_some() {
                    println!("{name}: {what} {i}: want {x:?} got {y:?} in {a:?}");
                }
                worst = (worst.0.max(ulps(*x, *y)), f64::max(worst.1, d));
            }
        }
    }
    Ok(worst)
}

/// The number of bisectors that do not run from the one node of their arc to the other. The entries of an arc are those
/// of `locus`.
fn astray(arcs: &[Vec<f64>]) -> usize {
    const INFINITE: f64 = 2e100;
    let is_astray = |v: &&Vec<f64>| {
        let mut p = v[8..].iter().copied();
        let mut node = |d: f64| if d < INFINITE { p.next().zip(p.next()) } else { None };
        let nodes = [node(v[4]), node(v[6])];
        let rest: Vec<f64> = p.collect();
        let (first, last) = ((rest[3], rest[4]), (rest[7], rest[8]));
        let (start, end) = if v[7] == 1. { (nodes[1], nodes[0]) } else { (nodes[0], nodes[1]) };
        let far = |a: Option<(f64, f64)>, b: (f64, f64)| a.is_some_and(|a| (a.0 - b.0).hypot(a.1 - b.1) > 1e-4);
        far(start, first) || far(end, last)
    };
    arcs.iter().filter(is_astray).count()
}

/// With sharp corners two contours of a face may have no common perpendicular. OCCT then joins them from their item 0, a
/// read out of range whose outcome cannot be ported.
fn may_differ(holes: bool, join: JoinType) -> bool {
    holes && join == JoinType::Intersection
}

fn run(golden_name: &str) {
    let only = std::env::var("CASE").ok();
    let (mut n, mut exact, mut out_of_range, mut mended, mut bad) = (0, 0, 0, 0, Vec::new());
    let mut inexact = Vec::new();
    for c in golden(golden_name) {
        let name = c["name"].as_str().unwrap();
        // The wires of hole15 cross.
        if only.as_ref().is_some_and(|o| o != name) || name == "hole15" {
            continue;
        }
        let shape = brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
        let f = topods::face(&shape).unwrap();
        let holes = TIterator::of(&f).count() > 1;
        let mut r = c["r"].as_array().unwrap().iter();
        for open in [false, true] {
            for side in [Side::Left, Side::Right] {
                for join in [JoinType::Arc, JoinType::Intersection] {
                    let Some(want) = r.next() else { break };
                    n += 1;
                    let label = format!("{name} open={open} {side:?} {join:?}");
                    let got = locus(&f, open, side, join, Rules::Occt);
                    match compare(&label, want, &got) {
                        Ok((0, _)) => exact += 1,
                        Ok((u, d)) => inexact.push(format!("{label}: {u} ulps, {d:e}")),
                        Err(_) if may_differ(holes, join) => out_of_range += 1,
                        Err(e) => bad.push(e),
                    }
                    if join == JoinType::Arc && side == Side::Left && !open {
                        // With the repairs no more bisectors go astray, and none is missing.
                        let stray = |l: &Result<Option<Locus>>| match l {
                            Ok(Some(l)) => astray(&l.arcs) + l.nb[3] as usize,
                            _ => usize::MAX,
                        };
                        let (before, after) = (stray(&got), stray(&locus(&f, open, side, join, Rules::Repaired)));
                        if after > before {
                            bad.push(format!("{label}: {after} bisectors go astray or to infinity, in OCCT {before}"));
                        }
                        mended += usize::from(after < before);
                    }
                }
            }
        }
    }
    println!(
        "{n} maps, {exact} equal to the last bit, {} within 1e-9, {} different, {out_of_range} read out of range by OCCT; {mended} are better with the repairs",
        inexact.len(),
        bad.len()
    );
    for e in inexact.iter().take(40) {
        println!("{e}");
    }
    for e in bad.iter().take(12) {
        println!("{e}");
    }
    for e in bad.iter().skip(12) {
        println!("{}", e.lines().next().unwrap());
    }
    assert!(n > 0 && bad.is_empty());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn bisecting_locus() {
    run("mat2d_locus");
}

#[test]
fn a_few_loci() {
    run("mat2d_locus_small");
}
