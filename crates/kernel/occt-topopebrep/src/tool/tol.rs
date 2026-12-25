// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_tol.{hxx,cxx}`: the functions of the file that `HBuilder` reaches.

use occt_bnd::BndBox;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_topo::brep::tool as bt;
use occt_topo::Face;

use crate::error::Result;

/// The lengths of a box, if it is one without open sides.
fn box_lengths(b: &BndBox) -> Option<[f64; 3]> {
    let open_x = b.is_open_x_min() || b.is_open_x_max();
    let open_y = b.is_open_y_min() || b.is_open_y_max();
    let open_z = b.is_open_z_min() || b.is_open_z_max();
    if open_x || open_y || open_z {
        return None;
    }
    let (x0, y0, z0, x1, y1, z1) = b.get().ok()?;
    Some([x1 - x0, y1 - y0, z1 - z0])
}

/// `FTOL_FaceTolerances`: the tolerances, the deflection and the step for an intersection of two faces.
pub fn ftol_face_tolerances(
    b1: &BndBox,
    b2: &BndBox,
    my_face1: &Face,
    my_face2: &Face,
    _my_surface1: &BRepAdaptorSurface,
    _my_surface2: &BRepAdaptorSurface,
    my_tol1: &mut f64,
    my_tol2: &mut f64,
    deflection: &mut f64,
    max_uv: &mut f64,
) -> Result<()> {
    *my_tol1 = bt::tolerance_face(my_face1) + bt::tolerance_face(my_face2);
    *my_tol2 = *my_tol1;
    let lengths = match (box_lengths(b1), box_lengths(b2)) {
        (Some(l1), Some(l2)) => std::array::from_fn(|i| if l2[i] > l1[i] { l2[i] } else { l1[i] }),
        (Some(l), None) | (None, Some(l)) => l,
        (None, None) => [1.0; 3],
    };
    let [mut dx, dy, dz] = lengths;
    if dx < dy {
        dx = dy;
    }
    if dx < dz {
        dx = dz;
    }
    if dx > 1000000.0 {
        dx = 1000000.0;
    }
    // The C++ also looks up the largest tolerance of the edges and the smallest range of the parameters, and uses
    // neither.
    let d = 0.01 * dx;
    *deflection = if d < 1.0e-3 {
        1.0e-3
    } else if d > 0.1 {
        0.1
    } else {
        d
    };
    *max_uv = 0.01;
    Ok(())
}

/// `FTOL_FaceTolerances3d(F1, F2, Tol)`. The C++ looks up the boxes of the faces in a tool that all share; only
/// `TopOpeBRep_ShapeIntersector` puts boxes into it, so that here each face has the box from 0 to 1.
pub fn ftol_face_tolerances3d(my_face1: &Face, my_face2: &Face, tol: &mut f64) -> Result<()> {
    let mut b = BndBox::default();
    b.update(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    let surface1 = BRepAdaptorSurface::new(my_face1, true)?;
    let surface2 = BRepAdaptorSurface::new(my_face2, true)?;
    let (mut tol1, mut tol2, mut deflection, mut max_uv) = (0.0, 0.0, 0.01, 0.01);
    ftol_face_tolerances(
        &b, &b, my_face1, my_face2, &surface1, &surface2, &mut tol1, &mut tol2, &mut deflection, &mut max_uv,
    )?;
    tol1 = if tol1 > 1.0e-4 { 1.0e-4 } else { tol1 };
    tol2 = if tol2 > 1.0e-4 { 1.0e-4 } else { tol2 };
    *tol = tol1.max(tol2);
    Ok(())
}
