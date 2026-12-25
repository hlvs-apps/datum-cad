// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Inter3d`, `BRepOffset_Inter2d` and `BRepOffset_MakeLoops` against OCCT, step by step as
//! `BRepOffset_MakeOffset` calls them (`oracle/offset3d_chain.cpp`).
//!
//! The state before a chain of steps comes from OCCT. After each step the state is written as the oracle writes it.

mod offset3d;

use std::collections::BTreeMap;

use occt_brepalgo::{AsDes, HAsDes, Image};
use occt_offset::analyse::Analyse;
use occt_offset::inter3d::Inter3d;
use occt_offset::make_loops::MakeLoops;
use occt_offset::enums::OffsetStatus;
use occt_offset::offset::Offset;
use occt_offset::shape_maps::{
    DataMapOfShapeListOfShape, DataMapOfShapeOffset, DataMapOfShapeReal, DataMapOfShapeShape,
};
use occt_offset::{inter2d, tool};
use occt_testkit::{f, golden};
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{
    topods, DataMapOfShape, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, Shape, ShapeEnum, State,
};
use offset3d::{compound, dump, map, near, text, Tally};
use serde_json::{json, Value};

type Res<T> = Result<T, Box<dyn std::error::Error>>;
/// What a relation gives for a shape.
type Rel<'a> = Box<dyn Fn(&Shape) -> Option<Vec<Shape>> + 'a>;

/// All shapes of a state, each orientation of a shape on its own.
#[derive(Default)]
struct World {
    v: Vec<Shape>,
    at: [DataMapOfShape<i64>; 4],
}

impl World {
    fn of(&mut self, s: &Shape) -> i64 {
        if s.is_null() {
            return -1;
        }
        let o = s.orientation() as usize;
        if let Some(i) = self.at[o].seek(s) {
            return *i;
        }
        let i = self.v.len() as i64;
        self.at[o].bind(s, i);
        self.v.push(s.clone());
        // The edges of a chain, which is one compound.
        if s.shape_type() == ShapeEnum::Compound {
            for x in TIterator::of(s) {
                self.of(&x);
            }
        }
        i
    }
}

/// Lists of shapes, and relations that give a list for a shape, by the places of the shapes in a World.
#[derive(Default)]
struct Snap<'a> {
    w: World,
    lists: BTreeMap<String, Vec<i64>>,
    rels: Vec<(String, Rel<'a>)>,
}

impl<'a> Snap<'a> {
    fn list(&mut self, n: &str, l: &[Shape]) {
        let l = l.iter().map(|s| self.w.of(s)).collect();
        self.lists.insert(n.to_string(), l);
    }
    fn rel(&mut self, n: &str, f: impl Fn(&Shape) -> Option<Vec<Shape>> + 'a) {
        self.rels.push((n.to_string(), Box::new(f)));
    }
    fn as_des(&mut self, n: &str, d: &'a HAsDes) {
        self.rel(&format!("{n}.down"), |s| d.has_descendant(s).then(|| d.descendant(s)));
        self.rel(&format!("{n}.up"), |s| d.has_ascendant(s).then(|| d.ascendant(s)));
    }
    fn image(&mut self, n: &str, i: &'a Image) {
        self.list(&format!("{n}.roots"), i.roots());
        self.rel(&format!("{n}.down"), |s| i.has_image(s).then(|| i.image(s)));
        self.rel(&format!("{n}.up"), |s| i.is_image(s).then(|| vec![i.image_from(s).unwrap().clone()]));
    }
    fn map(&mut self, n: &str, m: &'a DataMapOfShapeShape) {
        self.rel(n, |s| m.seek(s).map(|x| vec![x.clone()]));
    }
    /// The parallel faces, and what is in them.
    fn offsets(&mut self, n: &str, m: &'a DataMapOfShapeOffset) {
        let mut sub = IndexedMapOfShape::new();
        for i in self.lists["comp"].iter().chain(&self.lists["added"]) {
            if let Some(o) = m.seek(&self.w.v[*i as usize]) {
                occt_topo::top_exp::map_shapes_all(o.face(), &mut sub, true, true);
            }
        }
        self.list(&format!("{n}.sub"), sub.keys());
        self.rel(n, |s| m.seek(s).map(|o| vec![o.face().as_shape().clone()]));
    }
    /// The faces, their edges and vertices, the closing faces, and the faces that BRepOffset_Analyse adds between tangent
    /// faces with different offsets.
    fn seeds(&mut self, comp: &Shape, caps: &IndexedMapOfShape, added: &[Shape]) {
        self.list("comp", &TIterator::of(comp).collect::<Vec<_>>());
        let mut m = map(comp, ShapeEnum::Edge);
        occt_topo::top_exp::map_shapes(comp, ShapeEnum::Vertex, &mut m);
        self.list("sub", m.keys());
        self.list("caps", caps.keys());
        self.list("added", added);
    }
    fn finish(mut self) -> (Value, String) {
        let mut done = vec![IndexedMapOfShape::new(); self.rels.len()];
        let mut r = vec![Vec::new(); self.rels.len()];
        let mut i = 0;
        while i < self.w.v.len() {
            let s = self.w.v[i].clone();
            for (k, (_, rel)) in self.rels.iter().enumerate() {
                if done[k].contains(&s) {
                    continue;
                }
                if let Some(l) = rel(&s) {
                    done[k].add(&s);
                    let mut x = vec![i as i64];
                    x.extend(l.iter().map(|s| self.w.of(s)));
                    r[k].push(x);
                }
            }
            i += 1;
        }
        let rels: BTreeMap<_, _> = self.rels.iter().map(|(n, _)| n.clone()).zip(r).collect();
        (json!({"lists": self.lists, "rels": rels}), text(&compound(&self.w.v)))
    }
}

/// A state as OCCT wrote it.
struct Before<'a> {
    v: &'a Value,
    shapes: Vec<Shape>,
}

impl<'a> Before<'a> {
    fn new(v: &'a Value) -> Self {
        Self { v, shapes: TIterator::of(&offset3d::read(&v["w"])).collect() }
    }
    fn get(&self, i: &Value) -> Shape {
        usize::try_from(i.as_i64().unwrap()).map_or(Shape::default(), |i| self.shapes[i].clone())
    }
    fn list(&self, n: &str) -> Vec<Shape> {
        self.v["lists"][n].as_array().unwrap().iter().map(|i| self.get(i)).collect()
    }
    fn map(&self, n: &str) -> IndexedMapOfShape {
        let mut m = IndexedMapOfShape::new();
        for s in self.list(n) {
            m.add(&s);
        }
        m
    }
    fn rel(&self, n: &str) -> Vec<(Shape, Vec<Shape>)> {
        let row = |r: &Value| {
            let r = r.as_array().unwrap();
            (self.get(&r[0]), r[1..].iter().map(|i| self.get(i)).collect())
        };
        self.v["rels"][n].as_array().unwrap().iter().map(row).collect()
    }
    fn list_map(&self, n: &str) -> DataMapOfShapeListOfShape {
        let mut m = DataMapOfShapeListOfShape::new();
        for (k, l) in self.rel(n) {
            m.bind(&k, l);
        }
        m
    }
    fn shape_map(&self, n: &str) -> DataMapOfShapeShape {
        let mut m = DataMapOfShapeShape::new();
        for (k, l) in self.rel(n) {
            m.bind(&k, l[0].clone());
        }
        m
    }
    fn offsets(&self, n: &str) -> DataMapOfShapeOffset {
        let mut m = DataMapOfShapeOffset::new();
        for (k, l) in self.rel(n) {
            m.bind(&k, Offset::from_parts(&k, OffsetStatus::Good, &topods::face(&l[0]).unwrap()));
        }
        m
    }
    /// The pairs in an order that both lists of a pair were made in.
    fn as_des(&self, n: &str) -> HAsDes {
        let d = AsDes::new();
        let mut down = self.rel(&format!("{n}.down"));
        for (s, _) in down.iter().filter(|(_, l)| l.is_empty()) {
            // A list from which all was taken.
            let x = compound(&[]);
            d.add(s, &x);
            d.remove(&x).unwrap();
        }
        let mut up: DataMapOfShapeListOfShape = self.list_map(&format!("{n}.up"));
        loop {
            let (mut left, mut moved) = (false, false);
            for (s, l) in &mut down {
                while let Some(x) = l.first().cloned() {
                    let u = up.change_seek(&x).unwrap();
                    if !u.first().is_some_and(|p| p.is_same(s)) {
                        left = true;
                        break;
                    }
                    d.add(&u[0], &x);
                    u.remove(0);
                    l.remove(0);
                    moved = true;
                }
            }
            if !left {
                return d;
            }
            assert!(moved, "{n}: no order gives both lists");
        }
    }
    fn image(&self, n: &str) -> Image {
        let mut i = Image::new();
        let up = self.list_map(&format!("{n}.up"));
        let origin = |x: &Shape| up.seek(x).map(|l| &l[0]);
        let mut rows = self.rel(&format!("{n}.down"));
        // The origin of an image of two shapes is the one it was bound to last.
        while !rows.is_empty() {
            let last = |k: usize, x: &Shape| {
                !origin(x).is_some_and(|o| o.is_same(&rows[k].0))
                    || !rows.iter().enumerate().any(|(j, r)| j != k && r.1.iter().any(|y| y.is_same(x)))
            };
            let k = (0..rows.len()).find(|&k| rows[k].1.iter().all(|x| last(k, x))).unwrap();
            let (old, new) = rows.remove(k);
            for x in &new {
                let from = origin(x).filter(|o| o.is_same(&old)).unwrap_or(&old);
                if i.has_image(from) {
                    i.add(from, x).unwrap();
                } else {
                    i.bind(from, x).unwrap();
                }
                // An image whose origin was removed with another root.
                if !up.is_bound(x) {
                    let other = compound(&[]);
                    i.bind(&other, x).unwrap();
                    i.set_root(&other);
                    i.remove_root(&other);
                }
            }
        }
        for r in self.list(&format!("{n}.roots")) {
            i.set_root(&r);
        }
        i
    }
}

struct Case<'a> {
    name: &'a str,
    off: f64,
    inter: bool,
    arc: bool,
    tol: f64,
    angle: f64,
    planar: bool,
    solid: bool,
    /// Faces with an offset of their own, by their place in the compound of faces.
    own: Vec<(usize, f64)>,
}

impl Case<'_> {
    fn analyse(&self, comp: &Shape) -> Res<Analyse> {
        let mut a = Analyse::new();
        if !self.arc && self.inter && self.planar {
            a.set_offset_value(self.off);
            let faces: Vec<Shape> = TIterator::of(comp).collect();
            let mut m = DataMapOfShapeReal::new();
            for (i, off) in &self.own {
                m.bind(&faces[*i], *off);
            }
            a.set_face_offset_map(&m);
        }
        a.perform(comp, self.angle)?;
        Ok(a)
    }
}

struct Check<'a> {
    c: &'a Case<'a>,
    steps: &'a Value,
    t: &'a mut BTreeMap<String, Tally>,
    n: &'a mut usize,
    good: bool,
}

impl Check<'_> {
    /// OCCT ended here as well, or not.
    fn end(&mut self, occt_too: bool) {
        self.t.entry("end".to_string()).or_default().check(format!("{} ends early", self.c.name), &json!(occt_too), &json!(true));
        self.good = false;
    }
    /// Compares a state; the text of the shapes, or its hash.
    fn step(&mut self, n: &str, s: Snap) {
        let occt = &self.steps[n];
        let (port, w) = s.finish();
        let t = self.t.entry(n.to_string()).or_default();
        let what = format!("{} {n}", self.c.name);
        if occt.is_null() {
            t.check(format!("{what}: OCCT did not get here"), &json!("done"), occt);
            self.good = false;
            return;
        }
        let maps = json!({"lists": occt["lists"], "rels": occt["rels"]});
        let hash = |s: &str| {
            s.bytes().fold(14695981039346656037u64, |h, c| (h ^ u64::from(c)).wrapping_mul(1099511628211))
        };
        let o = occt["w"].as_str().unwrap();
        let same = if o.len() == 16 { format!("{:016x}", hash(&w)) == o } else { w == o };
        // ProjLib_ProjectedCurve on an offset surface, as the pave filler asks for it: poles that are 0 but for 1e-15.
        let nearly = !same && self.c.name == "loft_ruled/19" && near(&w, o, 1e-14);
        if !same {
            *self.n += 1;
            dump(&format!("{:03}_{}", self.n, what.replace([' ', '/', ':'], "_")), &w, o);
        }
        if port != maps {
            for k in ["lists", "rels"] {
                for (n, l) in port[k].as_object().unwrap() {
                    if *l != maps[k][n] {
                        t.check(format!("{what} {n}"), l, &maps[k][n]);
                    }
                }
            }
            self.good = false;
        } else if nearly {
            t.near += 1;
        } else {
            t.check(format!("{what} shapes"), &json!(same), &json!(true));
            self.good &= same;
        }
    }
}

/// `BRepOffset_MakeOffset::BuildOffsetByInter` up to the cut faces.
fn by_inter(t: &mut Check) -> Res<()> {
    let c = t.c;
    let b = Before::new(&t.steps["before"]);
    let comp = compound(&b.list("comp"));
    let caps = b.map("caps");
    let mut sf = b.offsets("sf");
    let an = c.analyse(&comp)?;
    let (mut mes, mut build) = (DataMapOfShapeShape::new(), DataMapOfShapeShape::new());
    let (mut failed, mut faces) = (Vec::new(), b.list("comp"));
    // The added faces are made again.
    let added = an.new_faces().to_vec();
    for (new, old) in added.iter().zip(b.list("added")) {
        let o = sf.find(&old)?.face().clone();
        sf.unbind(&old);
        sf.bind(new, Offset::from_parts(new, OffsetStatus::Good, &o));
    }
    faces.extend(added.iter().cloned());
    let (d, d2) = (AsDes::new(), AsDes::new());
    let mut i3 = Inter3d::new(&d, State::In, c.tol);
    let mut vv = Image::new();
    let mut ee = DataMapOfShapeListOfShape::new();
    macro_rules! snap {
        ($n:expr) => {{
            let mut s = Snap::default();
            s.seeds(&comp, &caps, &added);
            s.offsets("sf", &sf);
            s.list("touched", i3.touched.keys());
            s.list("new", i3.new_edges.keys());
            s.list("failed", &failed);
            s.map("mes", &mes);
            s.map("build", &build);
            s.as_des("d", &d);
            s.as_des("d2", &d2);
            s.image("vv", &vv);
            s.rel("ee", |x| ee.seek(x).cloned());
            t.step($n, s);
            if !t.good {
                return Ok(());
            }
        }};
    }
    i3.connex_int_by_int(&comp, &sf, &an, &mut mes, &mut build, &mut failed, c.planar)?;
    snap!("connex_int");
    i3.context_int_by_int(&caps, c.off > 0.0, &sf, &an, &mut mes, &mut build, &mut failed, c.planar)?;
    snap!("context_int");
    let mut dmvv = IndexedDataMapOfShapeListOfShape::new();
    let mut fv = IndexedMapOfShape::new();
    for x in &faces {
        let x = topods::face(x)?;
        let (o, tol) = (sf.change_find(&x)?, bt::tolerance_face(&x));
        let done = inter2d::connex_int_by_int(
            &x, o, &mut mes, &build, &d, &d2, c.off, tol, &an, &mut fv, &mut vv, &mut ee, &mut dmvv,
        )?;
        if !done {
            t.end(t.steps["extent"] == json!(false));
            return Ok(());
        }
    }
    for x in fv.iter() {
        let x = topods::face(x)?;
        let (o, tol) = (sf.change_find(&x)?, bt::tolerance_face(&x));
        inter2d::connex_int_by_int_in_vert(&x, o, &mut mes, &build, &d, &d2, tol, &an, &mut dmvv)?;
    }
    snap!("connex_2d");
    let ok = inter2d::fuse_vertices(&dmvv, &d2, &mut vv)?;
    snap!(if ok { "fused_2d" } else { "not_fused_2d" });

    // The edges were cut by functions of BRepOffset_MakeOffset: the state after that.
    let trimmed = &t.steps["trimmed"];
    if trimmed.is_null() {
        return Ok(());
    }
    let b = Before::new(trimmed);
    let comp = compound(&b.list("comp"));
    let (caps, added, news, lfe) = (b.map("caps"), b.list("added"), b.map("new"), b.list("lfe"));
    let (sf, mes, d, ee) = (b.offsets("sf"), b.shape_map("mes"), b.as_des("d"), b.list_map("ee"));
    let (mut imoe, mut vv) = (b.image("imoe"), b.image("vv"));
    macro_rules! cut {
        ($n:expr) => {{
            let mut s = Snap::default();
            s.seeds(&comp, &caps, &added);
            s.list("new", news.keys());
            s.list("lfe", &lfe);
            s.offsets("sf", &sf);
            s.map("mes", &mes);
            s.as_des("d", &d);
            s.image("imoe", &imoe);
            s.image("vv", &vv);
            s.rel("ee", |x| ee.seek(x).cloned());
            t.step($n, s);
            if !t.good {
                return Ok(());
            }
        }};
    }
    let mut dmvv = IndexedDataMapOfShapeListOfShape::new();
    for x in lfe.iter().chain(caps.iter()) {
        let x = topods::face(x)?;
        inter2d::compute(&d, &x, &news, bt::tolerance_face(&x), &ee, &mut dmvv)?;
    }
    inter2d::fuse_vertices(&dmvv, &d, &mut vv)?;
    cut!("compute");
    if c.inter && c.planar {
        return Ok(());
    }
    MakeLoops::new().build(&lfe, &d, &mut imoe, &mut vv)?;
    cut!("build");
    Ok(())
}

/// `BRepOffset_MakeOffset::Intersection3D`, `Intersection2D`, `MakeLoops` and `MakeFaces`.
fn after(t: &mut Check) -> Res<()> {
    let c = t.c;
    let b = Before::new(&t.steps["before"]);
    if c.inter && !c.arc && c.planar && b.list("caps").is_empty() && c.solid {
        return Ok(());
    }
    let comp = compound(&b.list("comp"));
    let caps = b.map("caps");
    let an = c.analyse(&comp)?;
    let d = b.as_des("d");
    let (mut iof, mut ioe, mut img, mut vv) = (b.image("iof"), b.image("ioe"), b.image("img"), b.image("vv"));
    let ee = b.list_map("ee");
    let mut i3 = Inter3d::new(&d, if c.off < 0.0 { State::Out } else { State::In }, c.tol);
    macro_rules! snap {
        ($n:expr) => {{
            let mut s = Snap::default();
            s.seeds(&comp, &caps, &[]);
            s.list("touched", i3.touched.keys());
            s.list("new", i3.new_edges.keys());
            s.as_des("d", &d);
            s.image("iof", &iof);
            s.image("ioe", &ioe);
            s.image("img", &img);
            s.image("vv", &vv);
            t.step($n, s);
            if !t.good {
                return Ok(());
            }
        }};
    }
    // MakeList
    let mut faces = Vec::new();
    for r in iof.roots() {
        if !caps.contains(r) && iof.has_image(r) {
            faces.extend(iof.image(r));
        }
    }
    if !caps.is_empty() && c.arc {
        i3.context_int_by_arc(&caps, c.off < 0.0, &an, &iof, &mut ioe)?;
        snap!("context_arc");
    }
    if c.inter {
        i3.complet_int(&faces, &iof)?;
        snap!("complet");
        if !c.arc {
            tool::correct_orientation(&comp, &i3.new_edges, &d, &mut iof, c.off)?;
        }
    } else {
        i3.connex_int_by_arc(&faces, &comp, &an, &iof)?;
        snap!("connex_arc");
    }
    let modif = i3.touched.clone();
    let mut dmvv = IndexedDataMapOfShapeListOfShape::new();
    for x in modif.iter() {
        inter2d::compute(&d, &topods::face(x)?, &i3.new_edges, c.tol, &ee, &mut dmvv)?;
    }
    if !modif.is_empty() {
        inter2d::fuse_vertices(&dmvv, &d, &mut vv)?;
        snap!("inter2d");
    }
    if c.inter && !c.arc && c.planar {
        return Ok(());
    }
    let lf: Vec<Shape> = modif.iter().filter(|x| !caps.contains(x)).cloned().collect();
    let mut ml = MakeLoops::new();
    ml.build(&lf, &d, &mut img, &mut vv)?;
    snap!("loops");
    ml.build_on_context(caps.keys(), &an, &d, &mut img, c.off <= 0.0)?;
    snap!("context_loops");
    if modif.is_empty() {
        return Ok(());
    }
    let lof: Vec<Shape> = iof.roots().iter().map(|r| iof.image(r)[0].clone()).filter(|x| !img.has_image(x)).collect();
    ml.build_faces(&lof, &d, &mut img)?;
    snap!("faces");
    Ok(())
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn steps_after_the_parallel_faces() {
    run("after", after);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn steps_by_intersection() {
    run("by_inter", by_inter);
}

fn run(part: &str, steps: fn(&mut Check) -> Res<()>) {
    let mut t = BTreeMap::new();
    let mut n = 0;
    for v in &golden("offset3d_chain") {
        let r = &v["r"];
        if r[part].is_null() {
            continue;
        }
        let c = Case {
            name: v["name"].as_str().unwrap(),
            off: f(&v["off"]),
            inter: v["inter"] == json!(1),
            arc: v["arc"] == json!(1),
            tol: f(&r["tol"]),
            angle: f(&r["angle"]),
            planar: r["planar"] == json!(1),
            solid: r["solid"] == json!(1),
            own: r["own"].as_array().unwrap().iter().map(|o| (o[0].as_u64().unwrap() as usize, f(&o[1]))).collect(),
        };
        let mut k = Check { c: &c, steps: &r[part], t: &mut t, n: &mut n, good: true };
        let e = steps(&mut k);
        // A box of a face on which `occt-bnd` lacks a kind of pcurve. The steps before it count.
        if e.as_ref().is_err_and(|e| e.to_string().contains("not ported: BRepBndLib")) {
            println!("{part} {}: {}", c.name, e.unwrap_err());
            continue;
        }
        if k.good {
            let port = e.as_ref().err().map_or(String::new(), |e| format!(": {e}"));
            let end = t.entry("end".to_string()).or_default();
            end.check(format!("{} fails{port}", c.name), &json!(e.is_err()), &json!(!r[part]["x"].is_null()));
        }
    }
    for (n, t) in &t {
        println!("{part} {n}: {} agree, {} up to the last digits, {} differ", t.same, t.near, t.other.len());
    }
    let mut all = Tally::default();
    for (_, t) in t {
        all.same += t.same;
        all.near += t.near;
        all.other.extend(t.other);
    }
    all.finish(part);
}
