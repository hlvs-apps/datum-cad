// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Plate_Plate and its constraints against OCCT (oracle/plate_solve.cpp).

use occt_geomplate::plate::{FreeGtoCConstraint, GtoCConstraint, LinearScalarConstraint, LinearXYZConstraint, PinpointConstraint, Plate, D1, D2, D3};
use occt_geomplate::Result;
use occt_gp::{Dir, Lin, Pln, Pnt, XY, XYZ};
use occt_testkit::{fa, fs, golden, Agreement};
use serde_json::Value;

/// Reads the numbers of a constraint one after the other.
struct Reader(std::vec::IntoIter<f64>);

impl Reader {
    fn f(&mut self) -> f64 {
        self.0.next().unwrap()
    }
    fn i(&mut self) -> i32 {
        self.f() as i32
    }
    fn n(&mut self) -> usize {
        self.f() as usize
    }
    fn xy(&mut self) -> XY {
        let x = self.f();
        XY::new(x, self.f())
    }
    fn xyz(&mut self) -> XYZ {
        let (x, y) = (self.f(), self.f());
        XYZ::new(x, y, self.f())
    }
    fn pin(&mut self) -> PinpointConstraint {
        let (p, v, iu) = (self.xy(), self.xyz(), self.i());
        PinpointConstraint::new(p, v, iu, self.i())
    }
    fn rest<T>(&mut self, mut one: impl FnMut(&mut Self) -> T) -> Vec<T> {
        let mut all = vec![];
        while !self.0.as_slice().is_empty() {
            all.push(one(self));
        }
        all
    }
}

fn numbers(p: &PinpointConstraint, out: &mut Vec<f64>) {
    out.extend(p.pnt2d().to_array());
    out.extend(p.value().to_array());
    out.extend([f64::from(p.idu()), f64::from(p.idv())]);
}

/// Loads one constraint; what a GtoC constraint consists of goes to `made`.
fn load(plate: &mut Plate, c: &Value, made: &mut Vec<Vec<f64>>) -> Result<()> {
    let mut r = Reader(fs(c).into_iter());
    match r.i() {
        0 => plate.load(&r.pin()),
        t @ (1 | 2) => {
            let (rows, cols) = (r.n(), r.n());
            let ppc: Vec<_> = (0..cols).map(|_| r.pin()).collect();
            if t == 1 {
                plate.load(&LinearXYZConstraint::from_rows(&ppc, &r.rest(Reader::f), rows)?);
            } else {
                plate.load(&LinearScalarConstraint::from_rows(&ppc, &r.rest(Reader::xyz), rows)?);
            }
        }
        t @ (3 | 4) => {
            let (p, o, d) = (r.xy(), Pnt(r.xyz()), Dir::from_xyz(r.xyz())?);
            let (iu, iv) = (r.i(), r.i());
            if t == 3 {
                plate.load(&LinearScalarConstraint::line(p, &Lin::from_pnt_dir(o, d), iu, iv)?);
            } else {
                plate.load(&LinearScalarConstraint::plane(p, &Pln::from_pnt_dir(o, d), iu, iv)?);
            }
        }
        5 => {
            let n = r.n();
            plate.load(&LinearXYZConstraint::sampled_curve(&r.rest(Reader::pin), n)?);
        }
        6 => plate.load(&LinearXYZConstraint::global_translation(&r.rest(Reader::xy))?),
        t => {
            let (ord, with_n, inc, orient, p) = (r.i(), r.i(), r.f(), r.i(), r.xy());
            let d1 = [(); 2].map(|_| D1 { du: r.xyz(), dv: r.xyz() });
            let d2 = [(); 2].map(|_| D2 { duu: r.xyz(), duv: r.xyz(), dvv: r.xyz() });
            let d3 = [(); 2].map(|_| D3 { duuu: r.xyz(), duuv: r.xyz(), duvv: r.xyz(), dvvv: r.xyz() });
            let (d1, d2, d3) = (d1.into(), d2.into(), d3.into());
            let np = r.xyz();
            let np = (with_n == 1).then_some(np);
            let mut got = vec![];
            if t == 7 {
                let c = match ord {
                    1 => GtoCConstraint::g1(p, d1, np)?,
                    2 => GtoCConstraint::g2(p, d1, d2, np)?,
                    _ => GtoCConstraint::g3(p, d1, d2, d3)?,
                };
                c.ppc().iter().for_each(|c| numbers(c, &mut got));
                plate.load(&c);
            } else {
                let c = match ord {
                    1 => FreeGtoCConstraint::g1(p, d1, inc, orient)?,
                    2 => FreeGtoCConstraint::g2(p, d1, d2, inc, orient)?,
                    _ => FreeGtoCConstraint::g3(p, d1, d2, d3, inc, orient)?,
                };
                c.ppc().iter().for_each(|c| numbers(c, &mut got));
                for l in c.lsc() {
                    numbers(&l.ppc()[0], &mut got);
                    got.extend(l.row(0)[0].to_array());
                }
                plate.load(&c);
            }
            made.push(got);
        }
    }
    Ok(())
}

#[test]
fn some_plates() {
    compare("plate_solve_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn plates() {
    compare("plate_solve");
}

fn compare(name: &str) {
    let mut agr = Agreement::default();
    for (k, c) in golden(name).iter().enumerate() {
        let (mut plate, mut made) = (Plate::new(), vec![]);
        let loaded = c["c"].as_array().unwrap().iter().try_for_each(|c| load(&mut plate, c, &mut made));
        assert_eq!(loaded.is_err(), c.get("x").is_some(), "case {k}: {loaded:?}");
        if loaded.is_err() {
            continue;
        }
        for (g, w) in made.iter().zip(c["g"].as_array().unwrap()) {
            agr.check_all(&format!("case {k} GtoC"), g, &fs(w));
        }
        let [ord, ani] = fa(&c["p"]);
        plate.solve_ti(ord as i32, ani).unwrap();
        assert_eq!(plate.is_done(), c["done"] == 1, "case {k}");
        if !plate.is_done() {
            continue;
        }
        let (a, b, d, e) = plate.uv_box().unwrap();
        agr.check_all(&format!("case {k} box"), &[a, b, d, e, f64::from(plate.continuity())], &fs(&c["box"]));
        let co: Vec<f64> = plate.coef_pol().into_iter().flatten().flat_map(|x| x.to_array()).collect();
        agr.check_all(&format!("case {k} polynomial"), &co, &fs(&c["co"]));
        for ev in fs(&c["ev"]).chunks_exact(20) {
            let p = XY::new(ev[0], ev[1]);
            let got = plate.evaluate_derivatives(p, [(0, 0), (0, 1), (1, 0), (0, 2), (1, 1), (2, 0)]);
            agr.check_all(&format!("case {k} at {p:?}"), &got.map(|x| x.to_array()).concat(), &ev[2..]);
        }
    }
    agr.assert_within(name, 0);
}
