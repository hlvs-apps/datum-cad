//! `occt_topo::exact`: what is read back is what was written. Held against the shape itself, number by number, not
//! against the writer.
use occt_gp::{Ax1, Dir, Pnt, Trsf, Vec3};
use occt_testkit::golden;
use occt_topo::brep::{CurveRepresentation, PointRepresentation};
use occt_topo::topods::Iterator as Children;
use occt_topo::{bin_tools, brep_tools, exact, Builder, Location, Shape};

fn place(l: &Location) -> String {
    let parts: Vec<_> = l.items().map(|(d, p)| format!("{:?}^{p}", d.transformation())).collect();
    format!("{parts:?} = {:?}", l.transformation())
}

/// All that a shape holds, as text. `{:?}` tells every number so that it reads back, and -0 from 0. What is shared shows
/// in the number of times that a shape, counted by the order in which it is met, comes up.
fn all_of(s: &Shape) -> String {
    let (mut met, mut out) = (Vec::new(), String::new());
    walk(s, &mut met, &mut out);
    out
}

fn walk(s: &Shape, met: &mut Vec<usize>, out: &mut String) {
    let t = s.tshape().unwrap();
    let (at, known) = match met.iter().position(|a| *a == s.tshape_addr()) {
        Some(at) => (at, true),
        None => (met.len(), false),
    };
    out.push_str(&format!("{at} {:?} {}\n", s.orientation(), place(s.location())));
    if known {
        return;
    }
    met.push(s.tshape_addr());
    out.push_str(&format!("{:#x}", t.state_bits()));
    if let Some(v) = t.vertex_data() {
        out.push_str(&format!(" {:?} {:?}", v.pnt, v.tolerance));
        for p in &v.points {
            out.push_str(&format!(" {:?} {:?} {}", p.parameter(), p.parameter2(), place(p.location())));
            out.push_str(&match p {
                PointRepresentation::OnCurve { curve, .. } => format!("{curve:?}"),
                PointRepresentation::OnCurveOnSurface { pcurve, surface, .. } => format!("{pcurve:?} {surface:?}"),
                PointRepresentation::OnSurface { surface, .. } => format!("{surface:?}"),
            });
        }
    }
    if let Some(e) = t.edge_data() {
        let flags = (e.same_parameter(), e.same_range(), e.degenerated());
        out.push_str(&format!(" {:?} {flags:?}", e.tolerance));
        for c in &e.curves {
            let polygon = c.is_polygon3d() || c.is_polygon_on_surface() || c.is_polygon_on_triangulation();
            if polygon {
                continue;
            }
            let range = c.gcurve().map(|g| (g.first, g.last));
            out.push_str(&format!(" {range:?} {} {}", place(c.location()), place(c.location2())));
            out.push_str(&match c {
                CurveRepresentation::Curve3D { curve, .. } => format!("{curve:?}"),
                c => format!(
                    "{:?} {:?} {:?} {:?} {:?} {:?} {:?}",
                    c.pcurve(), c.pcurve2(), c.surface(), c.surface2(), c.continuity(), c.uv_points(), c.uv_points2()
                ),
            });
        }
    }
    if let Some(f) = t.face_data() {
        out.push_str(&format!(" {} {:?} {} {:?}", f.natural_restriction, f.tolerance, place(&f.location), f.surface));
        if f.surface.is_none() {
            out.push_str(&format!("{:?}", f.active_triangulation().map(|t| t.read().clone())));
        }
    }
    out.push('\n');
    for c in Children::new(s, false, false) {
        walk(&c, met, out);
    }
}

/// A shape with every kind of curve and surface, two placings of it that OCCT's format does not keep, and what
/// algorithms leave behind: a tolerance below the least one, flags, an edge that has only a range.
fn shapes() -> Vec<Shape> {
    let mut out = Vec::new();
    for c in &golden("topo_bintools") {
        let s = brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
        let axis = Ax1::new(Pnt::new(1.0, -2.0, 0.3), Dir::new(0.3, 0.5, 0.7).unwrap());
        let mut half_turn = Trsf::new();
        half_turn.set_mirror_ax1(&Ax1::new(Pnt::new(0.1, 0.0, 0.0), Dir::DZ));
        let (turn, up) = (Location::new(&Trsf::rotation(&axis, 0.7)), Location::new(&Trsf::translation(&Vec3::new(0.1, -0.0, 3.3))));
        let both = Builder.make_compound();
        for l in [&turn.multiplied(&up).multiplied(&turn.powered(-2)), &Location::new(&half_turn), &up] {
            Builder.add(&both, &s.moved(l)).unwrap();
        }
        let v = Builder.make_vertex(&Pnt::new(-0.0, 1.0, 2.0), 1e-12);
        let e = Builder.make_edge_empty();
        e.tshape().unwrap().edge_data_mut().unwrap().curves.push(CurveRepresentation::new_curve3d(None, Location::default()));
        Builder.add(&e, &v).unwrap();
        Builder.add(&both, &e).unwrap();
        v.set_free(true);
        e.set_locked(true);
        out.extend([s, both.into()]);
    }
    out
}

#[test]
fn a_shape_reads_back_as_it_was() {
    let shapes = shapes();
    assert!(shapes.len() >= 4);
    let mut lossy = 0;
    for s in &shapes {
        let bytes = exact::write(s).unwrap();
        let back = exact::read(&bytes).unwrap();
        let (was, is) = (all_of(s), all_of(&back));
        assert!(was == is, "{:?}", was.lines().zip(is.lines()).find(|(a, b)| a != b));
        assert!(exact::write(&back).unwrap() == bytes);
        assert_eq!(exact::write(s).unwrap(), bytes, "twice the same shape");
        let theirs = bin_tools::read(&bin_tools::write(s, false, false, bin_tools::FormatVersion::V3)).unwrap();
        lossy += usize::from(all_of(&theirs) != was);
    }
    assert!(lossy >= shapes.len() / 2, "OCCT's format keeps these shapes too: they show nothing");
}

/// Bytes that are cut off or changed are an error or another shape, and never a panic.
#[test]
fn damaged_bytes_are_no_shape() {
    let mut seed = 7u64;
    let mut random = |n: usize| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 33) as usize % n
    };
    for s in &shapes()[..4] {
        let bytes = exact::write(s).unwrap();
        for end in (0..bytes.len()).step_by(bytes.len() / 200 + 1) {
            assert!(exact::read(&bytes[..end]).is_err(), "cut at {end}");
        }
        assert!(exact::read(&[&bytes[..], b"x"].concat()).is_err());
        for _ in 0..3000 {
            let mut b = bytes.clone();
            for _ in 0..=random(3) {
                let at = random(b.len());
                b[at] = [0, 1, 0x7f, 0x80, 0xff, random(256) as u8][random(6)];
            }
            let _ = exact::read(&b);
        }
    }
    assert!(exact::write(&Shape::default()).is_err());
}
