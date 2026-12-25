//! `TopOpeBRepDS_redu.cxx`.

use occt_gp::Pnt2d;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Orientation, ShapeEnum, State};

use super::export::idata;
use crate::ds::{
    fds_assign, fds_parameter, fun_ds_has_i2d, fun_select_s_kinterference, fun_select_traor_iinterference,
    fun_select_trash_ainterference, DataStructure, HInterference, Kind, Transition,
};
use crate::error::{Error, Result};
use crate::tool::{
    fun_tool_in_s, fun_tool_is_closing_e, fun_tool_par_e_with_tol, fun_tool_paron_ef_with_tol, MakeTransition,
};

/// `FUN_scanloi`, TopOpeBRepDS_redu.cxx line 35.
pub fn fun_scanloi(
    l_i: &[HInterference],
    l_for: &mut Vec<HInterference>,
    for_: &mut i32,
    l_rev: &mut Vec<HInterference>,
    rev: &mut i32,
    l_int: &mut Vec<HInterference>,
    int: &mut i32,
    l_ext: &mut Vec<HInterference>,
    ext: &mut i32,
) -> Result<()> {
    l_for.clear();
    l_rev.clear();
    l_int.clear();
    fds_assign(l_i, l_ext)?;
    *for_ = fun_select_traor_iinterference(l_ext, Orientation::Forward, l_for)?;
    *rev = fun_select_traor_iinterference(l_ext, Orientation::Reversed, l_rev)?;
    *int = fun_select_traor_iinterference(l_ext, Orientation::Internal, l_int)?;
    *ext = l_ext.len() as i32;
    Ok(())
}

/// `FUN_ds_redu2d1d`, TopOpeBRepDS_redu.cxx line 58.
///
/// Attached to the edge `ise`: `l1d = {I1d=(Tr1d(Esd),vG,Esd)}`, `i2d = (Tr2d(F),vG,E)`; vG is not a vertex of SE. It
/// makes `(newT2d(F),vG,E)` of `i2d`, where Esd is an edge of F, and says whether it set `new_t2d`.
pub fn fun_ds_redu2d1d(
    bds: &DataStructure,
    ise: i32,
    i2d: &HInterference,
    l1d: &[HInterference],
    new_t2d: &mut Transition,
) -> Result<bool> {
    let d2 = idata(i2d);
    let t2d = *i2d.get().transition();
    let o2 = t2d.orientation(State::In);
    new_t2d.set_index(d2.ib);
    new_t2d.set_orientation(o2);
    if d2.ib != d2.ia || d2.sb != ShapeEnum::Face || d2.gt != Kind::Vertex {
        return Ok(false);
    }

    let se = topods::edge(&bds.shape(ise, true))?;
    let f = topods::face(&bds.shape(d2.ib, true))?;
    let tol_f = brep_tool::tolerance_face(&f) * 1.0e2;
    let e = topods::edge(&bds.shape(d2.s, true))?;
    let tol_e = brep_tool::tolerance_edge(&e) * 1.0e2;
    if fun_tool_is_closing_e(&e, &f, &f)? {
        if t2d.before() == t2d.after() {
            return Ok(false);
        }
        let (pbef, paft, factor) = (0.0, 0.0, 1.0e-4);
        let par_se = fds_parameter(i2d)?;
        let mut par_e = 0.0;
        if !fun_tool_par_e_with_tol(&se, par_se, &e, &mut par_e, tol_e)? {
            return Ok(false);
        }
        let mut uv = Pnt2d::default();
        if !fun_tool_paron_ef_with_tol(&e, par_e, &f, &mut uv, tol_f)? {
            return Ok(false);
        }

        let mut mkt = MakeTransition::new();
        let (mut stb1, mut sta1) = (State::Unknown, State::Unknown);
        let ok = mkt.initialize(&se, pbef, paft, par_se, &f, &uv, factor)?
            && mkt.set_rest(&e, par_e)
            && mkt.mk_ton_e(&mut stb1, &mut sta1)?;
        if ok {
            new_t2d.set_state_before(stb1);
            new_t2d.set_state_after(sta1);
        }
        return Ok(ok);
    }

    let (mut before_in1d, mut after_in1d) = (false, false);
    for i1d in l1d {
        let d1 = idata(i1d);
        if d1.ib != d1.ia {
            continue;
        }
        let o1 = i1d.get().transition().orientation(State::In);
        let esd = topods::edge(&bds.shape(d1.ib, true))?;
        if !fun_tool_in_s(&esd, &f) {
            continue;
        }

        match o1 {
            // I1d INTERNAL -> NO I2d
            Orientation::Internal => return Ok(false),
            Orientation::Reversed => before_in1d = true,
            Orientation::Forward => after_in1d = true,
            Orientation::External => {}
        }
    }

    if before_in1d {
        new_t2d.set_state_before(State::In);
    }
    if after_in1d {
        new_t2d.set_state_after(State::In);
    }
    Ok(true)
}

/// The interferences of one dimension by orientation: what `FUN_scanloi` gives.
#[derive(Default)]
struct Scan {
    l_for: Vec<HInterference>,
    l_rev: Vec<HInterference>,
    l_int: Vec<HInterference>,
    l_ext: Vec<HInterference>,
}

impl Scan {
    fn of(l: &[HInterference]) -> Result<Self> {
        let mut s = Self::default();
        let (mut f, mut r, mut i, mut e) = (0, 0, 0, 0);
        fun_scanloi(
            l,
            &mut s.l_for,
            &mut f,
            &mut s.l_rev,
            &mut r,
            &mut s.l_int,
            &mut i,
            &mut s.l_ext,
            &mut e,
        )?;
        Ok(s)
    }
}

/// `FUN_ds_GetTr`, TopOpeBRepDS_redu.cxx line 181.
///
/// `lig = {I=(Tr,G,S)}` is attached to the edge `ise`. It gives the new transition
/// `(stb(isb,seb),sta(isa,sea))`, assuming IN1d > I2d > I3d and OUT3d > OUT2d > OUT1d.
pub fn fun_ds_get_tr(
    bds: &DataStructure,
    ise: i32,
    g: i32,
    lig: &[HInterference],
    stb: &mut State,
    isb: &mut i32,
    bdim: &mut i32,
    sta: &mut State,
    isa: &mut i32,
    adim: &mut i32,
) -> Result<bool> {
    let _ = (bds, g);
    let mut l3d = Vec::new();
    fun_select_s_kinterference(&mut lig.to_vec(), Kind::Face, &mut l3d)?;
    let mut l2d = Vec::new();
    fun_ds_has_i2d(ise, lig, &mut l2d)?;
    let mut l1d = Vec::new();
    fun_select_trash_ainterference(&mut lig.to_vec(), ShapeEnum::Edge, &mut l1d)?;
    let (s1, s2, s3) = (Scan::of(&l1d)?, Scan::of(&l2d)?, Scan::of(&l3d)?);

    type Lists<'a> = [(State, i32, &'a [HInterference], &'a [HInterference]); 6];
    // The first of the six that has an interference decides: its state, its dimension and its first transition.
    let first = |l: Lists| -> Option<(State, i32, Transition)> {
        l.iter().find_map(|(st, dim, a, b)| a.iter().chain(b.iter()).next().map(|i| (*st, *dim, *i.get().transition())))
    };

    // state before
    (*stb, *isb, *bdim) = (State::Unknown, 0, 0);
    if let Some((st, dim, t)) = first([
        (State::In, 1, &s1.l_rev, &s1.l_int),
        (State::In, 2, &s2.l_rev, &s2.l_int),
        (State::In, 3, &s3.l_rev, &s3.l_int),
        (State::Out, 3, &s3.l_for, &s3.l_ext),
        (State::Out, 2, &s2.l_for, &s2.l_ext),
        (State::Out, 1, &s1.l_for, &s1.l_ext),
    ]) {
        (*stb, *isb, *bdim) = (st, t.index_before(), dim);
    }

    // state after
    (*sta, *isa, *adim) = (State::Unknown, 0, 0);
    if let Some((st, dim, t)) = first([
        (State::In, 1, &s1.l_for, &s1.l_int),
        (State::In, 2, &s2.l_for, &s2.l_int),
        (State::In, 3, &s3.l_for, &s3.l_int),
        (State::Out, 3, &s3.l_rev, &s3.l_ext),
        (State::Out, 2, &s2.l_rev, &s2.l_ext),
        (State::Out, 1, &s1.l_rev, &s1.l_ext),
    ]) {
        (*sta, *isa, *adim) = (st, t.index_after(), dim);
    }
    Ok(true)
}
