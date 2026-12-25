// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AdvApp2Var_ApproxAFunc2Var against OCCT (oracle/advapp2var_surf.cpp).

use occt_approx2::adv_approx::{Cutting, DichoCutting, PrefCutting};
use occt_approx2::advapp2var::{
    ApproxAFunc2Var, Context, Criterion, CriterionRepartition, CriterionType, EvalRequest, EvaluatorFunc2Var, IsoType, Patch, Tolerances,
};
use occt_approx2::Result;
use occt_geom::Shape;
use occt_testkit::{f, fa, fs, golden, Agreement};
use std::cell::Cell;

struct Waves {
    /// (coordinate, kind, amplitude, frequency in u and v, phase or place of the kink)
    waves: Vec<[f64; 6]>,
    calls: Cell<usize>,
}

impl Waves {
    fn value(&self, c: usize, u: f64, v: f64, du: usize, dv: usize) -> f64 {
        let mut s = 0.0;
        for &[coord, kind, a, wu, wv, p] in &self.waves {
            if coord as usize != c {
                continue;
            }
            if kind == 0.0 {
                let mut k = a;
                (0..du).for_each(|_| k *= wu);
                (0..dv).for_each(|_| k *= wv);
                let x = wu * u + wv * v + p;
                s += k * match (du + dv) % 4 {
                    0 => x.sin(),
                    1 => x.cos(),
                    2 => -x.sin(),
                    _ => -x.cos(),
                };
            } else {
                let (x, own, other) = if kind == 1.0 { (u - p, du, dv) } else { (v - p, dv, du) };
                match (other, own) {
                    (0, 0) => s += a * x.abs(),
                    (0, 1) => s += if x < 0.0 { -a } else { a },
                    _ => {}
                }
            }
        }
        s
    }
}

impl EvaluatorFunc2Var for Waves {
    fn evaluate(&self, r: &EvalRequest, result: &mut [f64]) -> Result<i32> {
        self.calls.set(self.calls.get() + 1);
        for (point, &par) in result.chunks_exact_mut(r.dimension).zip(r.parameters) {
            let (u, v) = if r.favor_iso == 1 { (r.const_param, par) } else { (par, r.const_param) };
            for (c, x) in point.iter_mut().enumerate() {
                *x = self.value(c, u, v, r.u_order, r.v_order);
            }
        }
        Ok(0)
    }
}

struct Area(f64, CriterionType, CriterionRepartition);

impl Criterion for Area {
    fn value(&self, p: &mut Patch, _: &Context) -> Result<()> {
        let ([u0, u1], [v0, v1]) = (p.u_range(), p.v_range());
        p.set_crit_value((u1 - u0) * (v1 - v0));
        Ok(())
    }
    fn is_satisfied(&self, p: &Patch) -> bool {
        p.crit_value() < self.0
    }
    fn max_value(&self) -> f64 {
        self.0
    }
    fn kind(&self) -> CriterionType {
        self.1
    }
    fn repartition(&self) -> CriterionRepartition {
        self.2
    }
}

#[test]
fn some_surfaces() {
    compare("advapp2var_surf_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn surfaces() {
    compare("advapp2var_surf");
}

fn compare(name: &str) {
    let (mut agr, mut failed) = (Agreement::default(), 0);
    for (k, c) in golden(name).iter().enumerate() {
        let [u0, u1, v0, v1, tol, tof, cmax, pu, pv] = fa::<9>(&c["in"]);
        let [cu, cv, prec, du, dv, np, fav, crit, cut] = fa::<9>(&c["prm"]).map(|x| x as usize);
        let waves = fs(&c["w"]).chunks_exact(6).map(|w| w.try_into().unwrap()).collect();
        let func = Waves { waves, calls: Cell::new(0) };
        let shapes = [Shape::C0, Shape::C1, Shape::C2];
        let (pref_u, pref_v) = (PrefCutting::new(&[pu]), PrefCutting::new(&[pv]));
        let (choice_u, choice_v): (&dyn Cutting, &dyn Cutting) = if cut == 1 { (&pref_u, &pref_v) } else { (&DichoCutting, &DichoCutting) };
        let area = Area(
            cmax,
            if crit <= 2 { CriterionType::Absolute } else { CriterionType::Relative },
            if crit % 2 == 1 { CriterionRepartition::Regular } else { CriterionRepartition::Incremental },
        );
        let approx = ApproxAFunc2Var::new(
            &Tolerances { nb_sub_spaces: [0, 0, 1], inside: [&[], &[], &[tol]], on_front: [&[], &[], &[[tof; 4]]] },
            [u0, v0],
            [u1, v1],
            if fav == 1 { IsoType::IsoU } else { IsoType::IsoV },
            [shapes[cu], shapes[cv]],
            prec as i32,
            [du, dv],
            np,
            &func,
            (crit > 0).then_some(&area),
            choice_u,
            choice_v,
        );
        let a = match (approx, c.get("x")) {
            (Err(_), Some(_)) => {
                failed += 1;
                assert_eq!(func.calls.get(), f(&c["calls"]) as usize, "case {k}: calls");
                continue;
            }
            (Err(e), None) => panic!("case {k}: {e}"),
            (Ok(_), Some(_)) => panic!("case {k}: OCCT throws"),
            (Ok(a), None) => a,
        };
        let b = a.surface(1).unwrap();
        let deg = [b.u_degree() as usize, b.v_degree() as usize, a.u_degree(), a.v_degree(), a.is_done() as usize, func.calls.get()];
        assert_eq!(deg.map(|x| x as f64), fa::<6>(&c["deg"]), "case {k}");
        let err = [a.max_error(3, 1), a.average_error(3, 1), a.u_front_error(3, 1), a.v_front_error(3, 1), a.crit_error(3, 1)];
        agr.check_all(&format!("case {k} errors"), &err.map(|e| e.unwrap()), &fs(&c["err"]));
        let knots = |k: &[f64], m: &[i32]| k.iter().zip(m).flat_map(|(k, m)| [*k, *m as f64]).collect::<Vec<_>>();
        agr.check_all(&format!("case {k} knots u"), &knots(b.u_knots(), b.u_multiplicities()), &fs(&c["ku"]));
        agr.check_all(&format!("case {k} knots v"), &knots(b.v_knots(), b.v_multiplicities()), &fs(&c["kv"]));
        let poles: Vec<f64> = b.poles().iter().flat_map(|p| [p.x(), p.y(), p.z()]).collect();
        agr.check_all(&format!("case {k} poles"), &poles, &fs(&c["po"]));
    }
    eprintln!("{failed} refused on both sides");
    agr.assert_within("advapp2var surfaces", 0);
}
