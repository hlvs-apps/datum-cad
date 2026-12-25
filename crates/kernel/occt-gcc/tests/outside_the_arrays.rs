// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Figures on which OCCT writes outside its arrays and breaks its memory. The answers are checked by distances.

use occt_gcc::ana::{Circ2d2TanOn, Circ2d3Tan, Circ2dTanOnRad};
use occt_gcc::{Error, Position, QualifiedCirc, QualifiedLin};
use occt_gp::{Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d};

fn circ(x: f64, y: f64, r: f64) -> Circ2d {
    Circ2d::new(&Ax2d::new(Pnt2d::new(x, y), Dir2d::DX), r, true).unwrap()
}
fn lin(x: f64, y: f64, dx: f64, dy: f64) -> Lin2d {
    Lin2d::new(Pnt2d::new(x, y), Dir2d::new(dx, dy).unwrap())
}
fn any(c: Circ2d) -> QualifiedCirc {
    QualifiedCirc::new(c, Position::Unqualified)
}
fn any_lin(l: Lin2d) -> QualifiedLin {
    QualifiedLin::new(l, Position::Unqualified)
}
/// How far two circles are from touching.
fn gap(a: &Circ2d, b: &Circ2d) -> f64 {
    let d = a.location().distance(b.location());
    (d - (a.radius() - b.radius()).abs())
        .abs()
        .min((d - a.radius() - b.radius()).abs())
}
fn gap_lin(a: &Circ2d, l: &Lin2d) -> f64 {
    (l.distance(a.location()) - a.radius()).abs()
}
fn off(a: &Circ2d, on: &Circ2d) -> f64 {
    (a.location().distance(on.location()) - on.radius()).abs()
}

/// OCCT has room for 4 and 8 solutions; it finds some circles twice.
#[test]
fn more_circles_on_a_curve_than_there_is_room_for() {
    let (c1, c2) = (circ(2.5448122681845113, 3.0, 2.0), circ(-1.0, 2.0, 1.5));
    let on = lin(-1.0, 0.5, -0.7982822285583984, 0.6022835574443627);
    let s = Circ2d2TanOn::circ_circ_lin(&any(c1), &any(c2), &on, 1e-7).unwrap();
    assert_eq!(s.nb_solutions().unwrap(), 6);
    for i in 1..=6 {
        let c = s.this_solution(i).unwrap();
        assert!(
            gap(&c, &c1).max(gap(&c, &c2)).max(on.distance(c.location())) < 1e-7,
            "{c:?}"
        );
        s.which_qualifier(i).unwrap();
        assert!(c1.distance(&s.tangency1(i).unwrap().2) < 1e-7);
        assert!(c2.distance(&s.tangency2(i).unwrap().2) < 1e-7);
    }
    assert!(s.which_qualifier(7).is_err());

    let c1 = circ(-5.723853315380715, -6.5614946642231615, 4.781317098842211);
    let c2 = circ(-2.0, 0.8569260209147878, 8.300505337934972);
    let on = circ(-5.723853315380715, -6.5614946642231615, 8.300505337934972);
    let s = Circ2d2TanOn::circ_circ_circ(&any(c1), &any(c2), &on, 1e-7).unwrap();
    assert_eq!(s.nb_solutions().unwrap(), 10);
    for i in 1..=10 {
        let c = s.this_solution(i).unwrap();
        assert!(gap(&c, &c1).max(gap(&c, &c2)).max(off(&c, &on)) < 1e-7, "{c:?}");
    }
}

/// OCCT has room for 2 circles and one more point than that is read.
#[test]
fn more_circles_through_a_point_than_there_is_room_for() {
    let l1 = lin(-0.0015, -0.004, 1.0, 0.0);
    let l2 = lin(-0.0015002, -0.0041, -0.8320502943378437, -0.5547001962252291);
    let p = Pnt2d::new(-0.0019162251471689217, -0.004377350098112615);
    let s = Circ2d3Tan::lin_lin_pnt(&any_lin(l1), &any_lin(l2), &p, 1e-4).unwrap();
    assert_eq!(s.nb_solutions().unwrap(), 3);
    for i in 1..=3 {
        let c = s.this_solution(i).unwrap();
        assert!(
            gap_lin(&c, &l1).max(gap_lin(&c, &l2)).max(c.distance(&p)) < 1e-4,
            "{c:?}"
        );
        assert!(s.tangency3(i).unwrap().2.distance(&p) == 0.0);
    }
}

/// The circle whose centre is the point of the second circle nearest to the first one, or farthest from it. OCCT
/// writes its qualifier before the array.
#[test]
fn the_one_circle_of_a_radius_that_just_fits() {
    use Position::*;
    let on_rad = |c1: Circ2d, q: Position, on: Circ2d, r: f64| {
        Circ2dTanOnRad::circ_circ(&QualifiedCirc::new(c1, q), &on, r, 1e-7)
    };
    for (r1, r2, radius, given, x, touch, found) in [
        (2.0, 1.0, 2.0, Unqualified, 4.0, 2.0, Outside),
        (2.0, 1.0, 2.0, Outside, 4.0, 2.0, Outside),
        (10.0, 2.0, 3.0, Enclosed, 7.0, 10.0, Enclosed),
    ] {
        let s = on_rad(circ(0.0, 0.0, r1), given, circ(5.0, 0.0, r2), radius).unwrap();
        assert_eq!(s.nb_solutions().unwrap(), 1);
        let c = s.this_solution(1).unwrap();
        assert!(
            c.location().distance(&Pnt2d::new(x, 0.0)) < 1e-12 && c.radius() == radius,
            "{c:?}"
        );
        assert_eq!(s.which_qualifier(1).unwrap(), found);
        let point = s.tangency1(1).unwrap().2;
        assert!(point.distance(&Pnt2d::new(touch, 0.0)) < 1e-12, "{point:?}");
    }
    // About the same centre every point of the second circle will do.
    let same = on_rad(circ(0.0, 0.0, 5.0), Enclosed, circ(0.0, 0.0, 3.0), 2.0);
    assert_eq!(same.err(), Some(Error::Construction));
}

/// Circles that touch a line and have their centre on a circle which passes through the point the line starts from.
/// OCCT cuts the side of the line to a whole number, 0 for most centres: it gives the centre as the point of contact,
/// and the circles it looks for on the second side have their centres on the line. Where the centre is the point the
/// line starts from, the side is made from 0 / 0: OCCT's point of contact lies some 10^9 away, here the parameter on the
/// circle is no number.
#[test]
#[ignore = "fault of OCCT, kept: Circ2dTanOnRad of a line and a circle gives the centre as the point of contact, and circles whose centres lie on the line"]
fn circles_on_a_circle_that_touch_a_line() {
    let (l, on) = (lin(0.0, 0.0, 1.0, 0.0), circ(3.0, 4.0, 5.0));
    let s = Circ2dTanOnRad::lin_circ(&any_lin(l), &on, 0.5, 1e-7).unwrap();
    // The centres are where the circle has the height 0.5 and -0.5, two for each.
    assert_eq!(s.nb_solutions().unwrap(), 4);
    for i in 1..=4 {
        let c = s.this_solution(i).unwrap();
        let (on_solution, _, point) = s.tangency1(i).unwrap();
        assert!(gap_lin(&c, &l).max(off(&c, &on)) < 1e-6, "{c:?}");
        assert!(on_solution.is_finite() && l.distance(&point) < 1e-6, "{point:?}");
    }
}
