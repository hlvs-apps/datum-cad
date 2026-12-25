// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopTrans_SurfaceTransition.{hxx,cxx}` of `TKGeomAlgo`, which only `TopOpeBRepDS_FaceInterferenceTool` uses here.

use occt_gp::{precision, sin_cos, Dir, XYZ};
use occt_topo::{Orientation, State};

use crate::error::Result;

/// The states before and after a curve on a reference surface, from the surfaces that meet at the curve.
#[derive(Clone, Debug)]
pub struct SurfaceTransition {
    tgt: Dir,
    norm: Dir,
    beafter: Dir,
    curv_ref: f64,
    ang: [[f64; 2]; 2],
    curv: [[f64; 2]; 2],
    ori: [[Orientation; 2]; 2],
    is_defined: bool,
    touch_flag: bool,
}

impl Default for SurfaceTransition {
    fn default() -> Self {
        Self::new()
    }
}

/// The value of an angle that was not set.
const NO_ANGLE: f64 = 100.0;

/// A place in the tables: `i` is 1, 2 for a cosine above, below 0; `j` for the sine.
#[derive(Clone, Copy)]
struct At {
    i: i32,
    j: i32,
}

impl At {
    fn is_opposite(self) -> bool {
        self.i != self.j
    }

    fn place(self) -> (usize, usize) {
        (usize::from(self.i == 2), usize::from(self.j == 2))
    }
}

/// `a ^ b`. OCCT's release build makes a direction of parallel ones too, whose coordinates are not numbers, and goes on:
/// a curve that stands on a surface has a transition nobody asks for.
fn cross(a: &Dir, b: &Dir) -> Dir {
    a.crossed(b).unwrap_or(Dir::from_xyz_unchecked(XYZ::new(f64::NAN, f64::NAN, f64::NAN)))
}

/// `FUN_nCinsideS`: the normal of a curve with the tangent `tg_c`, tangent to a surface with the normal `ng_s`, into the
/// surface.
fn fun_nc_inside_s(tg_c: &Dir, ng_s: &Dir) -> Dir {
    cross(ng_s, tg_c)
}

/// `FUN_OO`: the opposite place.
fn fun_oo(i: i32) -> i32 {
    match i {
        1 => 2,
        2 => 1,
        _ => 0,
    }
}

/// `FUN_Ang`.
fn fun_ang(beafter: &Dir, tg_c: &Dir, norm: &Dir, o: Orientation) -> f64 {
    let mut diron_f = fun_nc_inside_s(tg_c, norm);
    if o == Orientation::Reversed {
        diron_f.reverse();
    }
    beafter.angle_with_ref(&diron_f, tg_c)
}

/// `FUN_getSTA`: 0, 1, 2 for a cosine and a sine that are 0, above 0 and below 0.
fn fun_get_sta(ang: f64, tola: f64) -> (i32, i32) {
    let (sin, cos) = sin_cos(ang);
    let place = |x: f64| {
        if x.abs() < tola {
            0
        } else if x > 0.0 {
            1
        } else {
            2
        }
    };
    (place(cos), place(sin))
}

/// What `FUN_refnearest` finds for a new surface at a place in the tables.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Nearest {
    /// `M_Unknown`.
    Unknown,
    /// `M_noupdate`.
    Keep,
    /// `M_updateREF`.
    Update,
    /// `M_Ointernal`: takes the place, as INTERNAL.
    Internal,
}

/// Two surfaces on the same side with tangent normals: with opposite orientations the result is INTERNAL.
fn tangent(ori: Orientation, oriref: Orientation) -> Nearest {
    if ori.complement() == oriref {
        Nearest::Internal
    } else {
        Nearest::Unknown
    }
}

/// `FUN_refnearest(Angref, Oriref, Ang, Ori, tola)`: for flat surfaces.
fn fun_refnearest_flat(angref: f64, oriref: Orientation, ang: f64, ori: Orientation, tola: f64) -> Nearest {
    if angref == NO_ANGLE {
        return Nearest::Update;
    }
    let dcos = angref.cos().abs() - ang.cos().abs();
    if dcos.abs() < tola {
        tangent(ori, oriref)
    } else if dcos > 0.0 {
        Nearest::Keep
    } else {
        Nearest::Update
    }
}

/// `FUN_refnearest(i, j, CurvSref, Angref, Oriref, Curvref, Ang, Ori, Curv, tola, TouchFlag)`.
fn fun_refnearest(
    at: At,
    curv_sref: f64,
    angref: f64,
    oriref: Orientation,
    curvref: f64,
    ang: f64,
    ori: Orientation,
    curv: f64,
    tola: f64,
    touch_flag: &mut bool,
) -> Nearest {
    let iisj = !at.is_opposite();
    let j = at.j;
    let abscos = ang.cos().abs();
    let i0 = (1.0 - abscos).abs() < tola;
    let j0 = abscos < tola;
    let nullcurv = curv == 0.0;
    let curvpos = curv > tola;
    let curvneg = curv < -tola;
    let nullcsref = curv_sref == 0.0;

    if angref == NO_ANGLE {
        if i0 && ((iisj && curvneg) || (!iisj && curvpos)) {
            return Nearest::Keep;
        }
        if j0 {
            if !nullcsref && j == 1 && ((iisj && (curvpos || nullcurv)) || (!iisj && (curvneg || nullcurv))) {
                return Nearest::Update;
            }
            if (iisj && curvpos) || (!iisj && curvneg) {
                return Nearest::Keep;
            }
        }
        return Nearest::Update;
    }

    let dcos = angref.cos().abs() - ang.cos().abs();
    if dcos.abs() < tola {
        if (curvref - curv).abs() < 1.0e-4 {
            return tangent(ori, oriref);
        }

        if (iisj && curvref > curv) || (!iisj && curvref < curv) {
            return Nearest::Keep;
        }
        if j0 && !nullcsref {
            // check for (j==1) the face is ABOVE Sref
            // check for (j==2) the face is BELOW Sref
            if (j == 2 && curv.abs() < curv_sref) || (j == 1 && curv.abs() > curv_sref) {
                return Nearest::Keep;
            }
        }
        return Nearest::Update;
    }

    if oriref != ori {
        *touch_flag = true;
    }
    if dcos > 0.0 {
        Nearest::Keep
    } else {
        Nearest::Update
    }
}

/// Where the tables are looked at, and which state is asked for.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Side {
    Before,
    After,
}

impl SurfaceTransition {
    /// `TopTrans_SurfaceTransition()`.
    pub fn new() -> Self {
        Self {
            tgt: Dir::default(),
            norm: Dir::default(),
            beafter: Dir::default(),
            curv_ref: 0.0,
            ang: [[0.0; 2]; 2],
            curv: [[0.0; 2]; 2],
            ori: [[Orientation::Forward; 2]; 2],
            is_defined: false,
            touch_flag: false,
        }
    }

    /// `TopTrans_SurfaceTransition::Reset(Tgt, Norm, MaxD, MinD, MaxCurv, MinCurv)`: `norm` points out of the matter
    /// behind the surface. Without a principal direction normal to the curve the transition stays undefined.
    pub fn reset(
        &mut self,
        tgt: &Dir,
        norm: &Dir,
        max_d: &Dir,
        min_d: &Dir,
        max_curv: f64,
        min_curv: f64,
    ) -> Result<()> {
        self.is_defined = false;

        self.norm = *norm;
        self.tgt = *tgt;
        self.beafter = cross(norm, tgt);

        let tola = precision::angular();
        let curismax = max_d.dot(tgt).abs() < tola;
        let curismin = min_d.dot(tgt).abs() < tola;

        if max_curv.abs() < tola && min_curv.abs() < tola {
            return self.reset_flat(tgt, norm);
        }

        if !curismax && !curismin {
            // In the plane normal to <myTgt>, we see the boundary face as
            // a boundary curve.
            return Ok(());
        }

        if curismax {
            self.curv_ref = max_curv.abs();
        }
        if curismin {
            self.curv_ref = min_curv.abs();
        }
        if self.curv_ref < tola {
            self.curv_ref = 0.0;
        }

        self.ang = [[NO_ANGLE; 2]; 2];
        self.touch_flag = false;
        self.is_defined = true;
        Ok(())
    }

    /// `TopTrans_SurfaceTransition::Reset(Tgt, Norm)`: the reference surface is flat.
    pub fn reset_flat(&mut self, tgt: &Dir, norm: &Dir) -> Result<()> {
        self.is_defined = false;

        // beafter oriented (before, after) the intersection on the reference surface.
        self.norm = *norm;
        self.tgt = *tgt;
        self.beafter = cross(norm, tgt);
        self.ang = [[NO_ANGLE; 2]; 2];

        self.curv_ref = 0.0;
        self.touch_flag = false;
        self.is_defined = true;
        Ok(())
    }

    /// The loop of both `Compare`: gives a surface at the angle `ang` the places it is nearer in than what is there.
    fn compare_at(
        &mut self,
        ang: f64,
        curv: Option<f64>,
        tola: f64,
        s: Orientation,
        o: Orientation,
        mut nearest: impl FnMut(&mut Self, At, usize, usize) -> Nearest,
    ) {
        let (mut i, mut j) = fun_get_sta(ang, tola);
        let kmax = if o == Orientation::Internal { 2 } else { 1 };
        for k in 1..=kmax {
            if k == 2 {
                // get the opposite Ang
                i = fun_oo(i);
                j = fun_oo(j);
            }
            let (i0, j0) = (i == 0, j == 0);
            let nmax = if i0 || j0 { 2 } else { 1 };
            for n in 1..=nmax {
                if i0 {
                    i = n;
                }
                if j0 {
                    j = n;
                }
                let at = At { i, j };
                let (a, b) = at.place();
                let refn = nearest(self, at, a, b);
                match refn {
                    Nearest::Unknown => {
                        self.is_defined = false;
                        return;
                    }
                    Nearest::Keep => {}
                    Nearest::Update | Nearest::Internal => {
                        self.ang[a][b] = ang;
                        self.ori[a][b] = if refn == Nearest::Internal { Orientation::Internal } else { s };
                        if let Some(c) = curv {
                            self.curv[a][b] = c;
                        }
                    }
                }
            }
        }
    }

    /// `TopTrans_SurfaceTransition::Compare(Tole, Norm, MaxD, MinD, MaxCurv, MinCurv, S, O)`.
    pub fn compare(
        &mut self,
        tole: f64,
        norm: &Dir,
        max_d: &Dir,
        min_d: &Dir,
        max_curv: f64,
        min_curv: f64,
        s: Orientation,
        o: Orientation,
    ) -> Result<()> {
        if !self.is_defined {
            return Ok(());
        }

        let mut curv = 0.0;
        let tola = if tole > 0.0 { tole } else { precision::angular() };
        let curismax = max_d.dot(&self.tgt).abs() < tola;
        let curismin = min_d.dot(&self.tgt).abs() < tola;
        if !curismax && !curismin {
            // In the plane normal to <myTgt>, we see the boundary face as
            // a boundary curve.
            self.is_defined = false;
            return Ok(());
        }
        if curismax {
            curv = max_curv.abs();
        }
        if curismin {
            curv = min_curv.abs();
        }
        if self.curv_ref < tola {
            curv = 0.0;
        }
        let diron_f = fun_nc_inside_s(&self.tgt, norm);
        let prod = cross(&diron_f, norm).dot(&self.tgt);
        if prod < 0.0 {
            curv = -curv;
        }

        let ang = fun_ang(&self.beafter, &self.tgt, norm, o);
        self.compare_at(ang, Some(curv), tola, s, o, |t, at, a, b| {
            let (angref, oriref, curvref) = (t.ang[a][b], t.ori[a][b], t.curv[a][b]);
            fun_refnearest(at, t.curv_ref, angref, oriref, curvref, ang, s, curv, tola, &mut t.touch_flag)
        });
        Ok(())
    }

    /// `TopTrans_SurfaceTransition::Compare(Tole, Norm, S, O)`: the surface is flat.
    pub fn compare_flat(&mut self, tole: f64, norm: &Dir, s: Orientation, o: Orientation) -> Result<()> {
        if !self.is_defined {
            return Ok(());
        }
        // oriented Ang(beafter,dironF),
        // dironF normal to the curve, oriented INSIDE F, the added oriented support
        let ang = fun_ang(&self.beafter, &self.tgt, norm, o);
        let tola = if tole > 0.0 { tole } else { precision::angular() };
        self.compare_at(ang, None, tola, s, o, |t, _, a, b| {
            fun_refnearest_flat(t.ang[a][b], t.ori[a][b], ang, s, tola)
        });
        Ok(())
    }

    /// `FUN_getstate`: the state `index` of the surfaces on the side `sta`.
    fn state(&self, sta: Side, index: Side) -> State {
        let i = usize::from(sta == Side::Before);
        let (ang, ori) = (&self.ang[i], &self.ori[i]);
        let of = |o: Orientation| if index == Side::Before { Self::get_before(o) } else { Self::get_after(o) };
        match (ang[0] == NO_ANGLE, ang[1] == NO_ANGLE) {
            (true, true) => State::Unknown,
            (true, false) => of(ori[1]),
            (false, true) => of(ori[0]),
            (false, false) => {
                let (st1, st2) = (of(ori[0]), of(ori[1]));
                if st1 == st2 {
                    st1
                } else {
                    // Incoherent data
                    State::Unknown
                }
            }
        }
    }

    /// The state on the side `side`; where nothing says it, from the other side.
    fn state_on(&self, side: Side) -> State {
        if !self.is_defined {
            return State::Unknown;
        }
        let st = self.state(side, side);
        if st != State::Unknown {
            return st;
        }
        let other = if side == Side::Before { Side::After } else { Side::Before };
        match self.state(other, side) {
            State::Out if self.touch_flag => State::In,
            State::In if self.touch_flag => State::Out,
            st => st,
        }
    }

    /// `TopTrans_SurfaceTransition::StateBefore()`.
    pub fn state_before(&self) -> Result<State> {
        Ok(self.state_on(Side::Before))
    }

    /// `TopTrans_SurfaceTransition::StateAfter()`.
    pub fn state_after(&self) -> Result<State> {
        Ok(self.state_on(Side::After))
    }

    /// `TopTrans_SurfaceTransition::GetBefore(Tran)`.
    pub fn get_before(tran: Orientation) -> State {
        match tran {
            Orientation::Forward | Orientation::External => State::Out,
            Orientation::Reversed | Orientation::Internal => State::In,
        }
    }

    /// `TopTrans_SurfaceTransition::GetAfter(Tran)`.
    pub fn get_after(tran: Orientation) -> State {
        match tran {
            Orientation::Forward | Orientation::Internal => State::In,
            Orientation::Reversed | Orientation::External => State::Out,
        }
    }
}
