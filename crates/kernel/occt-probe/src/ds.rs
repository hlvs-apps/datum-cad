// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the pave filler and the boolean after it know, step by step, in the same lines as `oracle/gaps_ds.cpp`:
//! `occt-probe ds <common|fuse|cut|tuc|section|filler> <a.brep> <b.brep> [steps|last] [fuzzy value]`.
//! A file `.bin` is a binary one: the text has 15 digits of a point, and some faults need all of them.
use occt_bop::{BooleanOperation, Operation};
use occt_bopds::{PaveBlock, PaveBlockHandle, PaveFiller, SectionAttribute, DS};
use occt_inttools::CommonPrt;
use occt_topo::{brep::tool as bt, top_exp, Edge, Face, IndexedMapOfShape, Shape, ShapeEnum, Vertex};
use std::fmt::Write;

/// Errors as text: these are for reading.
type R<T> = Result<T, String>;
fn t<T, E: std::fmt::Display>(r: Result<T, E>) -> R<T> {
    r.map_err(|e| e.to_string())
}
fn d<T, E: std::fmt::Debug>(r: Result<T, E>) -> R<T> {
    r.map_err(|e| format!("{e:?}"))
}

fn list<'a>(o: &mut String, k: &str, v: impl IntoIterator<Item = &'a i32>) {
    let v: Vec<String> = v.into_iter().map(|i| i.to_string()).collect();
    let _ = write!(o, " {k}[{}]", v.join(" "));
}
/// The numbers of a map, sorted.
fn set(o: &mut String, k: &str, v: &occt_topo::nc_map::IntSet) {
    let mut v: Vec<&i32> = v.iter().collect();
    v.sort_unstable();
    list(o, k, v);
}
fn block(o: &mut String, p: &PaveBlock) {
    let (a, b) = (p.pave1(), p.pave2());
    let _ = write!(o, " (o{} e{} v{} {:?} v{} {:?}", p.original_edge(), p.edge(), a.index(), a.parameter(), b.index(), b.parameter());
    for x in p.ext_paves() {
        let _ = write!(o, " x{} {:?}", x.index(), x.parameter());
    }
    o.push(')');
}
fn blocks(o: &mut String, k: &str, v: &[PaveBlockHandle]) {
    let _ = write!(o, " {k}[");
    v.iter().for_each(|p| block(o, &p.borrow()));
    o.push(']');
}
fn part(o: &mut String, c: &CommonPrt) {
    let (a, b) = c.range1_bounds();
    let _ = write!(o, " part {} {a:?} {b:?}", c.shape_type() as i32);
    for r in c.ranges2() {
        let _ = write!(o, " {:?} {:?}", r.first(), r.last());
    }
    let _ = writeln!(o, " at {:?} {:?}", c.vertex_parameter1(), c.vertex_parameter2());
}
fn dump(step: &str, d: &DS, all: bool) -> R<()> {
    let mut o = String::new();
    let _ = writeln!(o, "== {step}");
    for i in if all { 0 } else { d.nb_source_shapes() }..d.nb_shapes() {
        let s = d.shape_info(i as i32);
        let Some(x) = s.shape().filter(|x| !x.is_null()) else {
            let _ = writeln!(o, "shape {i} null");
            continue;
        };
        let _ = write!(o, "shape {i} {} ref {} flag {}", s.shape_type() as i32, s.reference(), s.flag());
        match s.shape_type() {
            ShapeEnum::Vertex => {
                let v = t(Vertex::try_from(x.clone()))?;
                let p = bt::pnt(&v);
                let _ = write!(o, " at {:?} {:?} {:?} tol {:?}", p.x(), p.y(), p.z(), bt::tolerance_vertex(&v));
            }
            ShapeEnum::Edge => {
                let e = t(Edge::try_from(x.clone()))?;
                let (a, b) = bt::range(&e);
                let _ = write!(o, " from {a:?} to {b:?} tol {:?}", bt::tolerance_edge(&e));
            }
            ShapeEnum::Face => {
                let _ = write!(o, " tol {:?}", bt::tolerance_face(&t(Face::try_from(x.clone()))?));
            }
            _ => {}
        }
        if let Ok((a, b, c, e, f, g)) = s.bnd_box().get() {
            let _ = write!(o, " box {a:?} {b:?} {c:?} {e:?} {f:?} {g:?}");
        }
        list(&mut o, "of", s.sub_shapes());
        o.push('\n');
    }
    let mut same: Vec<_> = d.shapes_sd_ref().iter().collect();
    same.sort_unstable();
    for (a, b) in same {
        let _ = writeln!(o, "same {a} {b}");
    }
    for x in d.interf_vv() {
        let _ = writeln!(o, "vv {} {} new {}", x.index1(), x.index2(), x.get_index_new().unwrap_or(-1));
    }
    for x in d.interf_ve() {
        let _ = writeln!(o, "ve {} {} new {} at {:?}", x.index1(), x.index2(), x.get_index_new().unwrap_or(-1), x.parameter());
    }
    for x in d.interf_vf() {
        let _ = writeln!(o, "vf {} {} new {} at {:?} {:?}", x.index1(), x.index2(), x.get_index_new().unwrap_or(-1), x.uv().0, x.uv().1);
    }
    for x in d.interf_ee() {
        let _ = write!(o, "ee {} {} new {}", x.index1(), x.index2(), x.get_index_new().unwrap_or(-1));
        part(&mut o, x.common_part());
    }
    for x in d.interf_ef() {
        let _ = write!(o, "ef {} {} new {}", x.index1(), x.index2(), x.get_index_new().unwrap_or(-1));
        part(&mut o, x.common_part());
    }
    for x in d.interf_ff() {
        let _ = writeln!(o, "ff {} {} tangent {}", x.index1(), x.index2(), x.tangent_faces() as i32);
        for c in x.curves() {
            let k = c.curve();
            let _ = write!(o, "  curve {} range", self::d(k.curve_type())? as i32);
            if let Some((a, b, p, q)) = self::d(k.bounds())? {
                let _ = write!(o, " {a:?} {b:?} ends {:?} {:?} {:?} {:?} {:?} {:?}", p.x(), p.y(), p.z(), q.x(), q.y(), q.z());
            }
            let kind = |c: Option<&occt_geom::geom2d::HCurve2d>| {
                c.map_or(-1, |c| occt_geom::adaptor2d::Geom2dAdaptorCurve::new(c).map_or(-2, |a| a.get_type() as i32))
            };
            let _ = write!(o, " tol {:?} {:?} pc {} {}", c.tolerance(), c.tangential_tolerance(), kind(k.first_curve2d()), kind(k.second_curve2d()));
            if let Some(occt_geom::Curve::BSpline(b)) = k.curve().map(|c| basis(c)) {
                let _ = write!(o, " poles {}", b.nb_poles());
            }
            list(&mut o, "tv", c.techno_vertices());
            c.pave_blocks().iter().for_each(|p| block(&mut o, &p.borrow()));
            o.push('\n');
        }
        for p in x.points() {
            let _ = writeln!(o, "  point {:?} {:?} {:?} uv {:?} {:?} {:?} {:?} is {}", p.pnt().x(), p.pnt().y(), p.pnt().z(), p.pnt2d_1().x(), p.pnt2d_1().y(), p.pnt2d_2().x(), p.pnt2d_2().y(), p.index());
        }
    }
    for (n, l) in d.pave_blocks_pool().iter().enumerate() {
        let _ = write!(o, "pool {n}");
        for p in l {
            block(&mut o, &p.borrow());
            if p.borrow().has_shrunk_data() {
                let (a, b, _, s) = p.borrow().shrunk_data();
                let _ = write!(o, " shrunk {a:?} {b:?} {}", s as i32);
            }
            if let Some(c) = d.common_block(p) {
                let c = c.borrow();
                let _ = write!(o, " common{{tol {:?}", c.tolerance());
                list(&mut o, "faces", c.faces());
                c.pave_blocks().iter().for_each(|q| block(&mut o, &q.borrow()));
                o.push('}');
            }
        }
        o.push('\n');
    }
    for f in d.face_info_pool() {
        let _ = write!(o, "face {}", f.index());
        set(&mut o, "vin", f.vertices_in());
        set(&mut o, "von", f.vertices_on());
        set(&mut o, "vsc", f.vertices_sc());
        blocks(&mut o, "in", f.pave_blocks_in().as_slice());
        blocks(&mut o, "on", f.pave_blocks_on().as_slice());
        blocks(&mut o, "sc", f.pave_blocks_sc().as_slice());
        o.push('\n');
    }
    print!("{o}");
    Ok(())
}
fn basis(c: &occt_geom::Curve) -> &occt_geom::Curve {
    match c {
        occt_geom::Curve::Trimmed(t) => basis(t.basis_curve()),
        c => c,
    }
}
fn shape(s: &Shape) -> R<()> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    let (mut n, mut o) = ([0; 9], String::new());
    for x in m.iter() {
        n[x.shape_type() as usize] += 1;
        match x.shape_type() {
            ShapeEnum::Vertex => {
                let v = t(Vertex::try_from(x.clone()))?;
                let p = bt::pnt(&v);
                let _ = writeln!(o, "vertex at {:?} {:?} {:?} tol {:?}", p.x(), p.y(), p.z(), bt::tolerance_vertex(&v));
            }
            ShapeEnum::Edge => {
                let e = t(Edge::try_from(x.clone()))?;
                let (a, b) = bt::range(&e);
                let _ = writeln!(o, "edge from {a:?} to {b:?} tol {:?} o {}", bt::tolerance_edge(&e), x.orientation() as i32);
            }
            ShapeEnum::Face => {
                let _ = writeln!(o, "face tol {:?} o {}", bt::tolerance_face(&t(Face::try_from(x.clone()))?), x.orientation() as i32);
            }
            _ => {}
        }
    }
    println!("== result\ncount compsolid {} solid {} shell {} face {} wire {} edge {} vertex {}\n{o}volume {:?}\narea {:?}", n[1], n[2], n[3], n[4], n[5], n[6], n[7],
        t(occt_gprop::brep_gprop::volume_properties(s, false, false))?.mass(), t(occt_gprop::surface_properties(s, false))?.mass());
    let analyzer = occt_check::Analyzer::new(s, true);
    println!("valid {}", analyzer.as_ref().ok().and_then(|a| a.is_valid(s).ok()).map_or("unknown".into(), |v| (v as i32).to_string()));
    // What is wrong with which shape: the edges and vertices in the order of the list above.
    let Ok(analyzer) = analyzer else { return Ok(()) };
    let mut numbers = [0; 9];
    for x in m.iter() {
        numbers[x.shape_type() as usize] += 1;
        let Some(result) = analyzer.result(x) else { continue };
        let good = |s: &[occt_check::Status]| s.iter().all(|s| *s == occt_check::Status::NoError);
        for (on, status) in result.base().contexts().filter(|(_, status)| !good(status)) {
            println!("fault {:?} {} in {:?}: {status:?}", x.shape_type(), numbers[x.shape_type() as usize], on.shape_type());
        }
    }
    Ok(())
}
/// A file, or a shape as `pair` takes it. `name#2` is the second solid of a file.
pub fn operand(a: &str) -> R<Shape> {
    if let Some((file, number)) = a.rsplit_once('#') {
        let number: usize = number.parse().map_err(|_| format!("not the number of a solid: {number}"))?;
        let solid = crate::shapes::each(&operand(file)?, ShapeEnum::Solid).into_iter().nth(number.wrapping_sub(1));
        return solid.ok_or(format!("{file} has no solid {number}"));
    }
    match a {
        a if a.ends_with(".step") => t(crate::commands::read_step(a)),
        a if a.starts_with('(') => t(crate::shape_text::parse(a).map_err(Into::into).and_then(|n| crate::shapes::build(&n))),
        a if a.ends_with(".bin") => t(std::fs::read(a)).and_then(|bytes| t(occt_topo::bin_tools::read(&bytes))),
        a => Ok(occt_shapediff::read_file(a.as_ref())?),
    }
}
pub fn run(a: &[String]) -> R<()> {
    let [_, op, a, b, rest @ ..] = a else { return Err("ds <operation> <a.brep> <b.brep> [steps|last] [fuzzy value]".into()) };
    let (s, q) = (operand(a)?, operand(b)?);
    // "+": every sub-shape of the second file is a tool.
    let (op, tools) = match op.strip_suffix('+') {
        Some(op) => (op, occt_topo::topods::Iterator::new(&q, true, true).collect()),
        None => (op.as_str(), vec![q]),
    };
    let steps = rest.first().is_some_and(|w| w == "steps");
    let fuzzy: f64 = rest.get(1).map_or(Ok(0.0), |w| w.parse()).map_err(|e| format!("{e}"))?;
    let mut f = PaveFiller::new();
    f.set_arguments([&[s.clone()][..], &tools].concat());
    f.set_run_parallel(false);
    f.set_non_destructive(true);
    f.set_fuzzy_value(fuzzy);
    if op == "section" {
        f.set_section_attribute(SectionAttribute { approximation: true, pcurve_on_s1: true, pcurve_on_s2: true });
    }
    let mut bad = None;
    f.perform_watched(&mut |name, f| {
        if steps && name != "de" {
            if let Err(e) = dump(name, f.ds(), name == "init") {
                bad.get_or_insert(e);
            }
        }
    });
    if let Some(e) = bad {
        return Err(e);
    }
    let r = occt_bopds::Algo::options(&f).report();
    r.errors().iter().for_each(|e| println!("error {} {}", e.kind.as_str(), e.why.as_deref().unwrap_or_default()));
    if let Some(why) = f.failure() {
        eprintln!("{why}");
    }
    r.warnings().iter().for_each(|e| println!("warning {}", e.kind.as_str()));
    if f.has_errors() {
        return Ok(());
    }
    dump("last", f.ds(), true)?;
    let op = match op {
        "filler" => return Ok(()),
        "common" => Operation::Common,
        "fuse" => Operation::Fuse,
        "cut" => Operation::Cut,
        "tuc" => Operation::Cut21,
        _ => Operation::Section,
    };
    let mut o = BooleanOperation::new();
    o.set_operation(op);
    o.set_arguments(vec![s]);
    o.set_tools(tools);
    o.set_run_parallel(false);
    o.set_non_destructive(true);
    o.set_fuzzy_value(fuzzy);
    o.build_with_filler(f);
    o.report().errors().iter().for_each(|e| println!("error {} {}", e.kind.as_str(), e.why.as_deref().unwrap_or_default()));
    o.report().warnings().iter().for_each(|e| println!("warning {}", e.kind.as_str()));
    if o.has_errors() {
        return Ok(());
    }
    shape(o.shape())?;
    println!("exact {:.9}", t(occt_gprop::brep_gprop::volume_properties_eps(o.shape(), 1e-6, false, false))?.0.mass());
    if let Some(w) = std::env::var_os("RESULT") {
        t(std::fs::write(w, occt_topo::brep_tools::write(o.shape())))?;
    }
    Ok(())
}

