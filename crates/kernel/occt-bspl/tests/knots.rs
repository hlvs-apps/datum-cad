// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BSplCLib knot utilities against OCCT 8.0.2 (goldens/bspl_knots.json, oracle/bspl_knots.cpp).

mod common;
use common::*;
use occt_bspl::bsplclib as b;
use occt_testkit::{f, fs, golden, Agreement};

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn knot_utilities() {
    let mut miscounted = 0;
    let mut a = Agreement::default();
    let mut nint = 0usize;
    for case in golden("bspl_knots") {
        let c = curve(&case);
        let (d, per) = (c.deg, c.periodic);
        let (k, m) = (&c.knots[..], &c.mults[..]);
        let w = c.w.as_deref().unwrap();
        let flat = fs(&case["flat"]);
        let nk = k.len() as i32;
        let np = c.p3.len() as i32;
        let mut ints = vec![
            b::first_u_knot_index(d, m),
            b::last_u_knot_index(d, m),
            b::nb_poles(d, per, m),
            b::knot_sequence_length(m, d, per),
            b::knot_sequence_length(m, 0, per),
        ];
        for i in 1..=nk {
            ints.push(b::flat_index(d, i, m, per));
        }
        for i in 1..=nk {
            ints.push(b::pole_index(d, i, per, m));
        }
        ints.push(b::knot_form(k, 1, nk) as i32);
        ints.push(b::mult_form(m, 1, nk) as i32);
        let (kf, maxm) = b::knot_analysis(d, per, k, m);
        ints.push(kf as i32);
        ints.push(maxm);
        ints.push(b::max_knot_mult(m, 1, nk));
        ints.push(b::min_knot_mult(m, 1, nk));
        for i in 1..=np {
            for j in i..=np + 2 {
                ints.push(b::is_rational(w, i, j) as i32);
            }
        }
        ints.push(b::knots_length(&flat));
        if !per {
            for nd in d..=d + 3 {
                ints.push(b::increase_degree_count_knots(d, nd, per, m));
            }
        } else {
            let (x, y) = b::prepare_unperiodize(d, m);
            ints.push(x);
            ints.push(y);
        }
        assert_eq!(ints, ints_of(&case["ints"]), "ints");
        nint += ints.len();

        let mut fl = vec![0.0; flat.len()];
        b::knot_sequence(k, m, d, per, &mut fl);
        a.check_all("KnotSequence", &fl, &flat);
        let mut s0 = vec![0.0; b::knot_sequence_length(m, 0, false) as usize];
        b::knot_sequence0(k, m, &mut s0, false);
        a.check_all("KnotSequence deg 0", &s0, &fs(&case["seq0"]));
        let n = b::knots_length(&flat) as usize;
        let (mut kk, mut mm) = (vec![0.0; n], vec![0; n]);
        b::knots_from_sequence(&flat, &mut kk, &mut mm);
        a.check_all("Knots", &kk, &fs(&case["kk"]));
        assert_eq!(mm, ints_of(&case["mm"]));
        let mut rk = k.to_vec();
        b::reparametrize(f(&case["u1"]), f(&case["u2"]), &mut rk);
        a.check_all("Reparametrize", &rk, &fs(&case["rk"]));
        let mut rv = k.to_vec();
        b::reverse_knots(&mut rv);
        a.check_all("Reverse knots", &rv, &fs(&case["rv"]));
        let mut rm = m.to_vec();
        b::reverse_mults(&mut rm);
        assert_eq!(rm, ints_of(&case["rm"]));
        let mut rp = c.p3.clone();
        b::reverse_array(&mut rp, case["L"].as_i64().unwrap() as i32);
        a.check_all("Reverse poles", rp.as_flattened(), &fs(&case["rp"]));

        let (fi, li) = if per { (1, nk) } else { (b::first_u_knot_index(d, m), b::last_u_knot_index(d, m)) };
        let (mut loc, mut locu) = (vec![], vec![]);
        let nf = flat.len() as i32;
        for u in fs(&case["u"]) {
            for (ki, nu) in [
                b::locate_parameter_knots(k, u, per, 1, nk),
                b::locate_parameter_knots(k, u, per, fi, li),
                b::locate_parameter_flat(d, &flat, u, per, d + 1, nf - d),
                b::locate_parameter(d, k, Some(m), u, per, 0),
                b::locate_parameter(d, &flat, None, u, per, 0),
            ] {
                loc.push(ki);
                locu.push(nu);
            }
            loc.push(b::hunt(&flat, u));
        }
        assert_eq!(loc, ints_of(&case["loc"]), "LocateParameter indices");
        a.check_all("LocateParameter NewU", &locu, &fs(&case["locu"]));

        let mut bk = vec![];
        let (lo, hi) = if per { (1, nk - 1) } else { (fi, li - 1) };
        for i in lo..=hi {
            let mut lk = [0.0; 64];
            b::build_knots(d, i, per, k, Some(m), &mut lk);
            bk.extend_from_slice(&lk[..(2 * d) as usize]);
        }
        a.check_all("BuildKnots", &bk, &fs(&case["bk"]));

        let mut ak = fs(&case["ak"]);
        let t2 = ak.pop().unwrap();
        let t1 = ak.pop().unwrap();
        let am = ints_of(&case["am"]);
        let mut pik = vec![];
        for add in [false, true] {
            for flat_add in [false, true] {
                let r = b::prepare_insert_knots(d, per, k, m, &ak, if flat_add { None } else { Some(&am) }, 1e-9, add);
                match r {
                    Some((p, q)) => pik.extend([1, p, q]),
                    None => pik.extend([0, -1, -1]),
                }
            }
        }
        let (x, y) = b::prepare_trimming(d, per, k, m, t1, t2);
        pik.extend([x, y]);
        let expect = ints_of(&case["pik"]);
        // When PrepareInsertKnots fails OCCT leaves the outputs partly written; compare only the flag then.
        for i in 0..4 {
            let (got, occt) = (&pik[3 * i..3 * i + 3], &expect[3 * i..3 * i + 3]);
            assert_eq!(got[0], occt[0], "PrepareInsertKnots ok");
            if got[0] == 1 && got != occt {
                // OCCT counts otherwise than its InsertKnots writes (DEPARTURES.md): the right number is that of the new
                // multiplicities.
                let (am, add) = (if i % 2 == 1 { None } else { Some(&am[..]) }, i > 1);
                let (mut kk, mut mm) = (vec![0.0; got[2] as usize], vec![0; got[2] as usize]);
                let (old, mut new) = (vec![0.0; c.p3.len()], vec![0.0; got[1] as usize]);
                b::insert_knots(d, per, 1, &old, k, m, &ak, am, &mut new, &mut kk, &mut mm, 1e-9, add);
                let all: i32 = mm.iter().sum();
                assert_eq!(got[1], if per { all - mm[0] } else { all - d - 1 }, "{k:?} {m:?} {ak:?} {am:?}");
                assert!(per || ak.windows(2).any(|w| w[0] == w[1]), "{k:?} {m:?} {ak:?} {am:?}");
                miscounted += 1;
            }
        }
        assert_eq!(&pik[12..], &expect[12..], "PrepareTrimming");
    }
    eprintln!("integer results compared: {nint}, miscounted by OCCT: {miscounted}");
    a.assert_within("BSplCLib knot utilities", 0);
}

fn ints_of(v: &serde_json::Value) -> Vec<i32> {
    ints(v)
}

/// Four knots on each side of a period of one: more than one period of them. OCCT reads outside of its arrays there.
#[test]
fn a_periodic_sequence_goes_on_over_several_periods() {
    let (knots, mults, degree) = ([0.0, 1.0], [1, 1], 3);
    let mut flat = vec![0.0; b::knot_sequence_length(&mults, degree, true) as usize];
    b::knot_sequence(&knots, &mults, degree, true, &mut flat);
    assert_eq!(flat, [-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 4.0]);
}

#[test]
fn no_knots_give_no_poles() {
    assert_eq!([&[][..], &[4]].map(|mults| b::nb_poles(3, false, mults)), [0, 0]);
}

/// Too few knots, as a damaged file may have them, make no curve.
#[test]
fn no_poles_without_two_knots() {
    for mults in [&[][..], &[2], &[4]] {
        for periodic in [false, true] {
            assert_eq!(b::nb_poles(1, periodic, mults), 0);
        }
    }
    assert_eq!(b::nb_poles(1, false, &[2, 2]), 2);
}
