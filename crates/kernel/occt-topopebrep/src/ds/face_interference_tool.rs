// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_FaceInterferenceTool.{hxx,cxx}`.

use occt_brepadaptor::{BRepAdaptorSurface, SurfaceAdaptor};
use occt_geom::cslib;
use occt_geom::lprop::{curvatures as curvatures_from, Curvatures};
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::Surface;
use occt_gp::{precision, Dir, Pnt, Pnt2d, Vec3};
use occt_math::poly::epsilon;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Face, Orientation, Shape, ShapeEnum, State};

use crate::ds::{fds_config3d, Config, DataStructure, HInterference};
use crate::error::{Error, Result};
use crate::tool::{
    basis_surface_of_face, fun_tool_find_pin_e, fun_tool_nggeom_f, fun_tool_orient_e_in_f_forward, fun_tool_paron_ef,
    fun_tool_plane, fun_tool_proj_pon_f, tggeom_e,
};
use crate::top_trans::SurfaceTransition;

/// `FUN_RaiseError`.
const RAISE: Error = Error::Program("TopOpeBRepDS_FaceInterferenceTool");

/// Computes the transition of an edge on a face from the faces around the edge.
///
/// `isLine` of the C++, which would take the faces for flat, is never true and left out.
#[derive(Clone, Debug)]
pub struct FaceInterferenceTool<'a> {
    ds: &'a DataStructure,
    ref_def: bool,
    face_orientation: Orientation,
    face_oriented: i32,
    tool: SurfaceTransition,
    edge: Shape,
    pnt_on_ed: Pnt,
    par_on_ed: f64,
    on_ed_def: bool,
    tole: f64,
    /// `STATIC_TOREVERSE`: does the split edge run against the edge of the interferences? The C++ keeps it in a static
    /// variable, which each `Init` writes.
    to_reverse: bool,
}

impl<'a> FaceInterferenceTool<'a> {
    /// `TopOpeBRepDS_FaceInterferenceTool(P)`.
    pub fn new(ds: &'a DataStructure) -> Self {
        Self {
            ds,
            ref_def: false,
            face_orientation: Orientation::Forward,
            face_oriented: 0,
            tool: SurfaceTransition::new(),
            edge: Shape::default(),
            pnt_on_ed: Pnt::default(),
            par_on_ed: 0.0,
            on_ed_def: false,
            tole: 0.0,
            to_reverse: false,
        }
    }

    pub fn set_edge_pnt_par(&mut self, p: &Pnt, par: f64) {
        self.pnt_on_ed = *p;
        self.par_on_ed = par;
        self.on_ed_def = true;
    }

    /// `GetEdgePntPar(P, par)`: an error when it was not set.
    pub fn get_edge_pnt_par(&self) -> Result<(Pnt, f64)> {
        if !self.on_ed_def {
            return Err(Error::Program("TopOpeBRepDS_FaceInterferenceTool::GetEdgePntPar"));
        }
        Ok((self.pnt_on_ed, self.par_on_ed))
    }

    pub fn is_edge_pnt_par_def(&self) -> bool {
        self.on_ed_def
    }
}

/// `FUN_Parameters`, TopOpeBRepDS_FaceInterferenceTool.cxx line 46: the parameters of the projection of `pnt` on the
/// surface of `f`.
pub fn fun_parameters(pnt: &Pnt, f: &Shape, u: &mut f64, v: &mut f64) -> Result<bool> {
    let f = topods::face(f)?;
    let surf = BRepAdaptorSurface::new(&f, true)?;
    // Get 2d coord of the projection of <Pnt> on surface of <F>.
    let uvtol = surf.tolerance();
    let extps = ExtPS::with_bounds(
        pnt,
        &surf.to_surface(),
        surf.first_u_parameter(),
        surf.last_u_parameter(),
        surf.first_v_parameter(),
        surf.last_v_parameter(),
        uvtol,
        uvtol,
        ExtFlag::Min,
        ExtAlgo::Grad,
    )?;
    if !extps.is_done() || extps.nb_ext()? == 0 {
        return Ok(false);
    }
    (*u, *v) = extps.point(1)?.parameter();

    let d2 = extps.square_distance(1)?;
    let tol_f = brep_tool::tolerance_face(&f);
    Ok(d2 < tol_f * tol_f * 1.0e6)
}

/// `FUN_ComputeGeomData`, TopOpeBRepDS_FaceInterferenceTool.cxx line 72: the normal alone.
pub fn fun_compute_normal(f: &Shape, uv: &Pnt2d, norm: &mut Dir) -> Result<()> {
    *norm = Dir::from_vec(fun_tool_nggeom_f(uv, &topods::face(f)?)?)?;
    Ok(())
}

/// `FUN_sphere`, TopOpeBRepDS_FaceInterferenceTool.cxx line 79.
pub(crate) fn fun_sphere(f: &Shape) -> Result<bool> {
    let su = basis_surface_of_face(&topods::face(f)?).ok_or(Error::NullObject("FUN_sphere"))?;
    Ok(matches!(*su, Surface::Sphere(_)))
}

/// `BRepLProp_SLProps(surf, U, V, 2, Precision::Confusion())`: the curvatures, `None` where `IsCurvatureDefined` is
/// false.
fn curvatures(surf: &SurfaceAdaptor, u: f64, v: f64) -> Result<Option<Curvatures>> {
    let lin_tol = precision::confusion();
    let d = surf.d2(u, v)?;
    let (_, Some(normal)) = cslib::normal(&d.d1u, &d.d1v, lin_tol) else {
        return Ok(None);
    };
    // IsTangentUDefined, IsTangentVDefined: the first or the second derivative is not null.
    let tol_sq = lin_tol * lin_tol;
    let tangent = |d1: &Vec3, d2: &Vec3| d1.square_magnitude() > tol_sq || d2.square_magnitude() > tol_sq;
    if !tangent(&d.d1u, &d.d2u) || !tangent(&d.d1v, &d.d2v) {
        return Ok(None);
    }
    Ok(curvatures_from(&d, &normal))
}

/// `FUN_ComputeGeomData`, TopOpeBRepDS_FaceInterferenceTool.cxx line 87: the normal, the principal directions and the
/// curvatures.
pub fn fun_compute_geom_data(
    f: &Shape,
    uv: &Pnt2d,
    norm: &mut Dir,
    d1: &mut Dir,
    d2: &mut Dir,
    cur1: &mut f64,
    cur2: &mut f64,
) -> Result<()> {
    let face = topods::face(f)?;
    let surf = BRepAdaptorSurface::new(&face, true)?;
    let (uu, vv) = (uv.x(), uv.y());

    let sphere = fun_sphere(f)?;
    let mut plane = fun_tool_plane(f)?;

    let c = curvatures(&surf.to_surface(), uu, vv)?
        .ok_or(Error::Program("TopOpeBRepDS_FaceInterferenceTool::Init"))?;
    let umbilic = (c.max - c.min).abs() < epsilon(c.max).abs();
    if !umbilic {
        *cur1 = c.max;
        *cur2 = c.min;
        *d1 = c.dir_max;
        *d2 = c.dir_min;
        return fun_compute_normal(f, uv, norm);
    }

    *cur1 = c.mean;
    *cur2 = c.mean;

    let toll = 1.0e-8;
    plane = plane || cur1.abs() < toll;

    if plane {
        fun_compute_normal(f, uv, norm)?;
    } else if sphere {
        let center = *surf.sphere()?.location();
        let value = surf.d0(uu, vv)?;
        // recall : input data for TopTrans_SurfaceTransition describes "direct" geometry
        *norm = Dir::from_vec(Vec3::from_points(&center, &value))?;
    } else {
        return Err(Error::Failure("FUN_ComputeGeomData"));
    }

    *d1 = *norm;
    let (x, y, z) = d1.coord();
    let tol = precision::confusion();
    let (nullx, nully, nullz) = (x.abs() < tol, y.abs() < tol, z.abs() < tol);
    *d2 = if nullx && (nully || nullz) {
        Dir::DX
    } else if nully && nullz {
        Dir::DY
    } else {
        Dir::new(y * z, x * z, -2.0 * x * y)?
    };
    Ok(())
}

fn is_forward_or_reversed(o: Orientation) -> bool {
    matches!(o, Orientation::Forward | Orientation::Reversed)
}

impl FaceInterferenceTool<'_> {
    /// `FUN_ComputeGeomData` at the parameters `uv`.
    fn normal_and_curvatures(&self, f: &Face, uv: &Pnt2d) -> Result<(Dir, Dir, Dir, f64, f64)> {
        let (mut norm, mut d1, mut d2) = (Dir::default(), Dir::default(), Dir::default());
        let (mut cur1, mut cur2) = (0.0, 0.0);
        fun_compute_geom_data(f, uv, &mut norm, &mut d1, &mut d2, &mut cur1, &mut cur2)?;
        Ok((norm, d1, d2, cur1, cur2))
    }

    /// `TopOpeBRepDS_FaceInterferenceTool::Init`, TopOpeBRepDS_FaceInterferenceTool.cxx line 177: the reference data for
    /// the face / curve complex transition.
    pub fn init(&mut self, ffi: &Shape, ee: &Shape, e_eisnew: bool, iin: &HInterference) -> Result<()> {
        let i = iin.get();
        if i.as_shape_shape().is_none() {
            return Ok(());
        }
        let fi = topods::face(ffi)?;
        let e = topods::edge(ee)?;

        self.to_reverse = false;
        if e_eisnew {
            let eg = self.ds.shape(i.geometry(), true);
            let mut cf = Config::UnshGeometry;
            if !fds_config3d(&e, &eg, &mut cf)? {
                return Err(RAISE);
            }
            self.to_reverse = cf == Config::DiffOriented;
        }

        self.face_orientation = fi.orientation();
        self.face_oriented = i.support();

        self.edge = e.as_shape().clone();
        // Get a middle point on <E>
        // Geometric data is described locally around this point.

        let mut o_ein_fi = Orientation::External;
        let edonfa = fun_tool_orient_e_in_f_forward(&e, &fi, &mut o_ein_fi)?;

        if !self.on_ed_def && !fun_tool_find_pin_e(&e, &mut self.pnt_on_ed, &mut self.par_on_ed)? {
            return Err(RAISE);
        }

        self.tole = precision::angular();
        let mut uv = Pnt2d::default();
        let mut d = 0.0;
        let ok = if edonfa {
            fun_tool_paron_ef(&e, self.par_on_ed, &fi, &mut uv)?
        } else {
            fun_tool_proj_pon_f(&self.pnt_on_ed, &fi, &mut uv, &mut d, ExtFlag::MinMax, ExtAlgo::Grad)?
        };
        if !ok {
            return Err(RAISE);
        }

        let mut tmp = Vec3::default();
        if !tggeom_e(self.par_on_ed, &e, &mut tmp)? {
            return Err(RAISE);
        }
        let tgt = Dir::from_vec(tmp)?;
        let (norm, d1, d2, cur1, cur2) = self.normal_and_curvatures(&fi, &uv)?;
        self.tool.reset(&tgt, &norm, &d1, &d2, cur1, cur2)?;
        self.ref_def = true;
        Ok(())
    }

    /// `TopOpeBRepDS_FaceInterferenceTool::Add`, TopOpeBRepDS_FaceInterferenceTool.cxx line 277. The other `Add` of the
    /// C++, for a curve, does nothing.
    pub fn add(&mut self, ffi: &Shape, fft: &Shape, ee: &Shape, e_eisnew: bool, iin: &HInterference) -> Result<()> {
        let i = iin.get();
        if i.as_shape_shape().is_none() {
            return Ok(());
        }
        let fi = topods::face(ffi)?;
        let ft = topods::face(fft)?;
        let e = topods::edge(ee)?;
        if !e.is_same(&self.edge) {
            return Err(RAISE);
        }

        if !self.ref_def {
            // The first interference on an oriented face: Init
            return self.init(ffi, ee, e_eisnew, iin);
        }
        let eg = topods::edge(&self.ds.shape(i.geometry(), true))?;
        let same = !self.to_reverse;

        // Transitions on the face are given relative to the geometry of the edge of the interference. Where the split
        // edge runs against it, they are complemented.
        let mut oriloc = i.transition().orientation(State::In);
        if !same && is_forward_or_reversed(oriloc) {
            oriloc = oriloc.complement();
        }

        let (mut ori_eft, mut ori_efi) = (Orientation::External, Orientation::External);
        let egofft = fun_tool_orient_e_in_f_forward(&eg, &ft, &mut ori_eft)?;
        let egoffi = fun_tool_orient_e_in_f_forward(&eg, &fi, &mut ori_efi)?;
        let mut oritan = if egofft {
            ori_eft
        } else if egoffi {
            ori_efi
        } else {
            return Err(RAISE);
        };
        if e_eisnew && !same {
            oritan = oritan.complement();
        }

        let mut uv = Pnt2d::default();
        let mut ok = false;
        if egofft {
            ok = fun_tool_paron_ef(&e, self.par_on_ed, &ft, &mut uv)?;
        }
        if !ok {
            let mut d = 0.0;
            ok = fun_tool_proj_pon_f(&self.pnt_on_ed, &ft, &mut uv, &mut d, ExtFlag::MinMax, ExtAlgo::Grad)?;
        }
        if !ok {
            return Err(RAISE);
        }

        let (norm, d1, d2, cur1, cur2) = self.normal_and_curvatures(&ft, &uv)?;
        self.tool.compare(self.tole, &norm, &d1, &d2, cur1, cur2, oriloc, oritan)
    }

    /// `TopOpeBRepDS_FaceInterferenceTool::Transition`, TopOpeBRepDS_FaceInterferenceTool.cxx line 396.
    pub fn transition(&self, i: &HInterference) -> Result<()> {
        let (stb, sta) = match self.face_orientation {
            Orientation::Internal => (State::In, State::In),
            Orientation::External => (State::Out, State::Out),
            _ => (self.tool.state_before()?, self.tool.state_after()?),
        };
        i.change(|i| {
            i.change_transition().set(stb, sta, ShapeEnum::Face, ShapeEnum::Face);
            if is_forward_or_reversed(self.face_orientation) {
                i.set_support(self.face_oriented);
                let mut o = i.transition().orientation(State::In);
                if self.to_reverse && is_forward_or_reversed(o) {
                    o = o.complement();
                }
                i.change_transition().set_orientation(o);
            }
        });
        Ok(())
    }
}
