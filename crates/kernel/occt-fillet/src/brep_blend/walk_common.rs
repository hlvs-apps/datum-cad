// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! What the four walkers share: the transition of the blend line across a restriction.

use occt_blend::blend::BlendPoint;
use occt_blend::error::Result;
use occt_blend::linear::{dir_unchecked, linear2};
use occt_brepadaptor::SurfaceAdaptor;
use occt_gce::gce::MakePln;
use occt_geom::cslib::{normal_d1, normal_singular, NormalStatus, VecArray2};
use occt_gp::{Dir, Pnt, Pnt2d, Vec3};
use occt_intss::intsurf::transition::Transition;
use occt_intss::intsurf::util::make_transition;

use super::{BlendTool, HArc, Line};

/// The least step along the guide. A walk halves its step until it is smaller than this: with 0, which OCCT takes as it is,
/// that would never happen.
pub(super) fn guide_tolerance(tol_guide: f64) -> f64 {
    tol_guide.abs().max(f64::MIN_POSITIVE)
}

/// `BRepBlend_BlendTool::Inters` with its two results in the variables of the caller, which keep their values when there
/// is no crossing.
pub(super) fn inters_into(p1: Pnt2d, p2: Pnt2d, c: &HArc, param: &mut f64, dist: &mut f64) -> Result<bool> {
    match BlendTool::inters(p1, p2, c)? {
        Some((w, d)) => {
            *param = w;
            *dist = d;
            Ok(true)
        }
        None => Ok(false),
    }
}

/// The direction of the blend line at its last point on the first or second surface. Where the sections touch each
/// other the tangent is replaced by the chord to the section before; without one there is none.
pub(super) fn line_direction(previous: &BlendPoint, line: &Line, sens: f64, on_first: bool) -> Result<Option<Vec3>> {
    if previous.is_tangency_point() {
        let n = line.nb_points();
        if n < 2 {
            return Ok(None);
        }
        let before = line.point(if sens < 0.0 { 2 } else { n - 1 })?;
        return Ok(Some(if on_first {
            Vec3::from_points(&before.point_on_s1(), &previous.point_on_s1())
        } else {
            Vec3::from_points(&before.point_on_s2(), &previous.point_on_s2())
        }));
    }
    Ok(Some(if on_first {
        previous.tangent_on_s1()?
    } else {
        previous.tangent_on_s2()?
    }))
}

/// How the normal of the surface is found.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum NormalBy {
    /// The product of the first derivatives.
    Product,
    /// `CSLib::Normal`, which goes on to higher derivatives where the first ones are parallel.
    CSLib,
}

/// The transitions of the line and of the restriction at the parameter `param` of the arc.
pub(super) fn arc_transition(
    surf: &SurfaceAdaptor,
    arc: &HArc,
    param: f64,
    tgline: Vec3,
    by: NormalBy,
    t_line: &mut Transition,
    t_arc: &mut Transition,
) -> Result<()> {
    let at = arc.curve().d1(param)?;
    let (u, v) = (at.p.x(), at.p.y());
    let s = surf.d1(u, v)?;
    let tgrst = linear2(at.d1.x(), s.d1u, at.d1.y(), s.d1v);
    // At a pole the product has no length and no direction: the transition is undecided there, unless the line
    // touches the restriction.
    let normal = match by {
        NormalBy::Product => s.d1u.crossed(&s.d1v),
        NormalBy::CSLib => Vec3::from_dir(&normal_at(surf, u, v, s.d1u, s.d1v)?),
    };
    make_transition(&tgline, &tgrst, &dir_unchecked(normal), t_line, t_arc);
    Ok(())
}

fn normal_at(surf: &SurfaceAdaptor, u: f64, v: f64, d1u: Vec3, d1v: Vec3) -> Result<Dir> {
    if let (NormalStatus::Defined, Some(n)) = normal_d1(&d1u, &d1v, 1.0e-9) {
        return Ok(n);
    }
    let d = surf.d2(u, v)?;
    let mut der = VecArray2::new(3, 3);
    der.set(1, 0, d.d1u);
    der.set(0, 1, d.d1v);
    der.set(2, 0, d.d2u);
    der.set(0, 2, d.d2v);
    der.set(1, 1, d.d2uv);
    der.set(2, 1, surf.dn(u, v, 2, 1)?);
    der.set(1, 2, surf.dn(u, v, 1, 2)?);
    der.set(2, 2, surf.dn(u, v, 2, 2)?);
    let (_, normal, _, _) = normal_singular(
        2,
        &der,
        1.0e-9,
        u,
        v,
        surf.first_u_parameter(),
        surf.last_u_parameter(),
        surf.first_v_parameter(),
        surf.last_v_parameter(),
    );
    // Without a normal the C++ goes on with a `gp_Dir` that nobody set: the X axis.
    Ok(normal.unwrap_or(occt_gp::gp::DX))
}

/// `gce_MakePln(P1, P2, P3)`: the normal of the plane, `None` when the points lie on a line.
pub(super) fn plane_normal(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Option<Dir> {
    MakePln::pnt_pnt_pnt(p1, p2, p3).ok().map(|p| *p.axis().direction())
}

/// The step of a walk from `from` that is shorter than one which was too large and is halved already. The step that was cut at
/// the end `bound` of the range can be much longer than what is left. The C++ says that its half cannot go beyond the end,
/// but it does, and then the walk goes back and forth until the step is too small. `repaired` halves it until it stays inside.
pub(super) fn step_inside(mut step: f64, from: f64, sens: f64, bound: f64, tolgui: f64, repaired: bool) -> f64 {
    while repaired && step.abs() > tolgui && sens * (from + sens * step - bound) > -tolgui {
        step *= 0.5;
    }
    step
}
