// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `BRepFill_Generator.{hxx, lxx, cxx}`.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

use std::sync::Arc;

use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_brepbuilder2::brep_lib::same_parameter::{same_parameter_shape, same_parameter_shape_reshaped};
use occt_brepbuilder2::reshape::ReShape;
use occt_geom::geom2d::{BezierCurve2d, Curve2d, HCurve2d, Line2d};
use occt_geom::{
    BezierCurve, ConicalSurface, Curve, CurveType, CylindricalSurface, GeomAdaptorCurve,
    GeomCurve, GeomSurface, HCurve, HSurface, Plane, RectangularTrimmedSurface, Surface,
};
use occt_geomfill::profiler::GeomFillGenerator;
use occt_gp::precision::{angular, confusion, p_confusion};
use occt_gp::{Ax1, Ax3, Dir, Dir2d, Pnt, Pnt2d, Vec3};
use occt_topo::brep::tool;
use occt_topo::top_abs::Orientation;
use occt_topo::top_exp;
use occt_topo::top_loc::Location;
use occt_topo::top_tools::{IndexedDataMapOfShape, IndexedMapOfShape};
use occt_topo::topods::{Builder, Edge, Shape, Shell, Vertex, Wire};

use crate::enums::ThruSectionErrorStatus;
use crate::helpers::{bind, children, curve_copy_trimmed, curve_reverse_inplace, curve_transform_inplace, point};
use crate::{Error, Result};

/// The direction of a vector without the check for a null one, as OCCT's libraries take it: no comparison with such a
/// direction holds, so two sections at one place are no particular case.
fn direction(v: &Vec3) -> Dir {
    Dir::new_nc(v.x(), v.y(), v.z())
}

/// Port of `DetectKPart` in `BRepFill_Generator.cxx`.
/// Returns: -1 null 3d curve error, 0 general, 1 cylinder, 2 cone, -2 cone (degen start), 4 plane.
fn detect_kpart(edge1: &Edge, edge2: &Edge) -> Result<i32> {
    let mut i_type;
    let mut first1 = 0.0_f64;
    let mut last1 = 0.0_f64;
    let mut pos1 = Pnt::new(0.0, 0.0, 0.0);
    let mut dist1 = 0.0_f64;
    let mut axe1 = Ax1::new(pos1, Dir::new(0.0, 0.0, 1.0)?);
    let mut adc1: Option<GeomAdaptorCurve> = None;

    let degen1 = tool::degenerated(edge1);
    if degen1 {
        i_type = -2;
        let (v1, _) = top_exp::vertices(edge1, false);
        pos1 = point(&v1)?;
    } else {
        let (c_opt, loc, f1, l1) = tool::curve(edge1);
        let Some(c_raw) = c_opt else {
            return Ok(-1);
        };
        let mut curv1 = c_raw.transformed(loc.transformation())?;
        let (ff, ll) = (f1, l1);
        first1 = f1;
        last1 = l1;
        if edge1.orientation() == Orientation::Reversed {
            curv1.reverse();
            first1 = curv1.reversed_parameter(ll);
            last1 = curv1.reversed_parameter(ff);
        }
        let h1: HCurve = Arc::new(curv1);
        let ac1 = GeomAdaptorCurve::new(&h1)?;
        match ac1.get_type() {
            CurveType::Circle => {
                i_type = 1;
                let circ = ac1.circle()?;
                pos1 = *circ.location();
                dist1 = circ.radius();
                axe1 = *circ.axis();
            }
            CurveType::Line => {
                i_type = 4;
                let lin = ac1.line()?;
                pos1 = *lin.location();
                let pf = ac1.d0(first1)?;
                let pl = ac1.d0(last1)?;
                dist1 = pf.distance(&pl);
                let vec = Vec3::from_points(&pf, &pl);
                let dir = direction(&vec);
                axe1 = Ax1::new(pf, dir);
            }
            _ => {
                i_type = 0;
            }
        }
        adc1 = Some(ac1);
    }

    if i_type != 0 {
        let degen2 = tool::degenerated(edge2);
        if degen2 {
            let (v1, _) = top_exp::vertices(edge2, false);
            let pos = point(&v1)?;
            if i_type == 1 {
                if pos.is_equal(&pos1, confusion()) {
                    i_type = 0;
                } else {
                    let vec = Vec3::from_points(&pos1, &pos);
                    let dir = direction(&vec);
                    let axe = Ax1::new(pos1, dir);
                    if axe.is_parallel(&axe1, angular()) {
                        i_type = 2;
                    } else {
                        i_type = 0;
                    }
                }
            } else if i_type != 4 {
                i_type = 0;
            }
        } else {
            let (c_opt, loc, mut first2, mut last2) = tool::curve(edge2);
            let Some(c_raw) = c_opt else {
                return Ok(-1);
            };
            let mut curv = c_raw.transformed(loc.transformation())?;
            let (ff, ll) = (first2, last2);
            if edge2.orientation() == Orientation::Reversed {
                curv.reverse();
                first2 = curv.reversed_parameter(ll);
                last2 = curv.reversed_parameter(ff);
            }
            let h2: HCurve = Arc::new(curv);
            let adc = GeomAdaptorCurve::new(&h2)?;

            if i_type > 0 && i_type < 4 {
                if adc.get_type() != CurveType::Circle {
                    i_type = 0;
                } else {
                    let circ2 = adc.circle()?;
                    if circ2.axis().is_coaxial(&axe1, angular(), confusion()) {
                        let ac1 = adc1.as_ref().unwrap();
                        let h1 = (last1 - first1).abs();
                        let h2_len = (last2 - first2).abs();
                        let same_param_len = (h1 - h2_len).abs() < p_confusion();
                        let m1 = (first1 + last1) / 2.0;
                        let m2 = (first2 + last2) / 2.0;
                        let d1 = ac1.d1(m1)?;
                        let p2 = adc.d0(m2)?;
                        let same = same_param_len
                            && direction(&Vec3::from_points(&d1.p, &p2)).is_normal(&direction(&d1.d1), angular());
                        if (circ2.radius() - dist1).abs() < confusion() {
                            i_type = if same { 1 } else { 0 };
                        } else {
                            i_type = if same { 2 } else { 0 };
                        }
                        if circ2.location().is_equal(&pos1, confusion()) {
                            i_type = 0;
                        }
                    } else if circ2.radius() == dist1 {
                        i_type = 3;
                    } else {
                        i_type = 0;
                    }
                }
            } else if i_type >= 4 {
                if adc.get_type() != CurveType::Line {
                    i_type = 0;
                } else {
                    let pf2 = adc.d0(first2)?;
                    let pl2 = adc.d0(last2)?;
                    let dist = pf2.distance(&pl2);
                    let vec = Vec3::from_points(&pf2, &pl2);
                    let a_dir = direction(&vec);
                    let axe = Ax1::new(pf2, a_dir);
                    if axe.is_parallel(&axe1, angular()) {
                        if (dist - dist1).abs() < confusion() {
                            let ac1 = adc1.as_ref().unwrap();
                            let dir = direction(&Vec3::from_points(&ac1.d0(first1)?, &pf2));
                            if dir.is_normal(&a_dir, angular()) {
                                i_type = 4;
                            } else {
                                i_type = 5;
                            }
                        } else {
                            i_type = 0;
                        }
                    } else {
                        i_type = 0;
                    }
                }
            } else if i_type == -2 {
                if adc.get_type() == CurveType::Line {
                    i_type = 4;
                } else if adc.get_type() == CurveType::Circle {
                    let circ2 = adc.circle()?;
                    let pos = *circ2.location();
                    let axe = *circ2.axis();
                    if pos1.is_equal(&pos, confusion()) {
                        i_type = 0;
                    } else {
                        let vec = Vec3::from_points(&pos1, &pos);
                        let dir = direction(&vec);
                        let axe1_c = Ax1::new(pos1, dir);
                        if axe.is_parallel(&axe1_c, angular()) {
                            i_type = -2;
                        } else {
                            i_type = 0;
                        }
                    }
                } else {
                    i_type = 0;
                }
            }
        }
    }

    if i_type == 3 || i_type == 5 {
        i_type = 0;
    }
    Ok(i_type)
}

/// Port of `CreateKPart` in `BRepFill_Generator.cxx`.
fn create_kpart(edge1: &Edge, edge2: &Edge, i_type: i32) -> Result<Option<HSurface>> {
    let mut aa = 0.0_f64;
    let mut bb = 0.0_f64;
    let (v1f, _v1l): (Vertex, Vertex);
    let (v2f, _v2l): (Vertex, Vertex);
    let degen1 = tool::degenerated(edge1);
    let c1_opt = if degen1 {
        let (a, b) = top_exp::vertices(edge1, false);
        v1f = a;
        _v1l = b;
        None
    } else {
        let (co, loc, a1, b1) = tool::curve(edge1);
        let Some(c_raw) = co else { return Ok(None); };
        let mut c1 = c_raw.transformed(loc.transformation())?;
        aa = a1;
        bb = b1;
        if edge1.orientation() == Orientation::Reversed {
            c1.reverse();
            aa = c1.reversed_parameter(b1);
            bb = c1.reversed_parameter(a1);
            let (vl, vf) = top_exp::vertices(edge1, false);
            v1f = vf;
            _v1l = vl;
        } else {
            let (vf, vl) = top_exp::vertices(edge1, false);
            v1f = vf;
            _v1l = vl;
        }
        Some(Arc::new(c1))
    };

    let degen2 = tool::degenerated(edge2);
    let c2_opt = if degen2 {
        let (a, b) = top_exp::vertices(edge2, false);
        v2f = a;
        _v2l = b;
        None
    } else {
        let (co, loc, a1, b1) = tool::curve(edge2);
        let Some(c_raw) = co else { return Ok(None); };
        let mut c2 = c_raw.transformed(loc.transformation())?;
        if edge2.orientation() == Orientation::Reversed {
            c2.reverse();
            if degen1 {
                aa = a1;
                bb = b1;
            }
            let (vl, vf) = top_exp::vertices(edge2, false);
            v2f = vf;
            _v2l = vl;
        } else {
            if degen1 {
                aa = a1;
                bb = b1;
            }
            let (vf, vl) = top_exp::vertices(edge2, false);
            v2f = vf;
            _v2l = vl;
        }
        Some(Arc::new(c2))
    };

    let ac1 = match &c1_opt {
        Some(c) => Some(GeomAdaptorCurve::new(c)?),
        None => None,
    };
    let ac2 = match &c2_opt {
        Some(c) => Some(GeomAdaptorCurve::new(c)?),
        None => None,
    };

    let surf: Option<HSurface> = match i_type {
        1 => {
            let c1 = ac1.as_ref().unwrap().circle()?;
            let c2 = ac2.as_ref().unwrap().circle()?;
            let mut ac1_ax = Ax3::from_ax2(c1.position());
            let mut v = Vec3::from_points(c1.location(), c2.location())
                .dot(&Vec3::from_dir(ac1_ax.direction()));
            if v < 0.0 {
                ac1_ax.z_reverse();
                v = -v;
            }
            let cyl: HSurface = Arc::new(Surface::Cylinder(CylindricalSurface::new(
                ac1_ax,
                c1.radius(),
            )?));
            Some(Arc::new(Surface::RectangularTrimmed(
                RectangularTrimmedSurface::new(cyl, aa, bb, v.min(0.0), v.max(0.0), true, true)?,
            )))
        }
        2 => {
            let k1 = ac1.as_ref().unwrap().circle()?;
            let mut ak1 = Ax3::from_ax2(k1.position());
            let (mut v, rad) = if degen2 {
                (
                    Vec3::from_points(k1.location(), &point(&v2f)?)
                        .dot(&Vec3::from_dir(ak1.direction())),
                    -k1.radius(),
                )
            } else {
                let k2 = ac2.as_ref().unwrap().circle()?;
                (
                    Vec3::from_points(k1.location(), k2.location())
                        .dot(&Vec3::from_dir(ak1.direction())),
                    k2.radius() - k1.radius(),
                )
            };
            if v < 0.0 {
                ak1.z_reverse();
                v = -v;
            }
            let ang = (rad / v).atan();
            let cone: HSurface = Arc::new(Surface::Cone(ConicalSurface::new(
                ak1,
                ang,
                k1.radius(),
            )?));
            v /= ang.cos();
            Some(Arc::new(Surface::RectangularTrimmed(
                RectangularTrimmedSurface::new(cone, aa, bb, v.min(0.0), v.max(0.0), true, true)?,
            )))
        }
        -2 => {
            let k2 = ac2.as_ref().unwrap().circle()?;
            let mut ak2 = Ax3::from_ax2(k2.position());
            let p1 = point(&v1f)?;
            ak2.set_location(p1);
            let mut v = Vec3::from_points(&p1, k2.location())
                .dot(&Vec3::from_dir(ak2.direction()));
            let rad = k2.radius();
            if v < 0.0 {
                ak2.z_reverse();
                v = -v;
            }
            let ang = (rad / v).atan();
            let cone: HSurface = Arc::new(Surface::Cone(ConicalSurface::new(ak2, ang, 0.0)?));
            v /= ang.cos();
            Some(Arc::new(Surface::RectangularTrimmed(
                RectangularTrimmedSurface::new(cone, aa, bb, v.min(0.0), v.max(0.0), true, true)?,
            )))
        }
        4 => {
            let a_line = if !degen2 {
                ac2.as_ref().unwrap().line()?
            } else {
                ac1.as_ref().unwrap().line()?
            };
            let p1 = if degen1 {
                point(&v1f)?
            } else {
                *ac1.as_ref().unwrap().line()?.location()
            };
            let p2 = if degen2 {
                point(&v2f)?
            } else {
                *ac2.as_ref().unwrap().line()?.location()
            };
            let p1p2 = Vec3::from_points(&p1, &p2);
            let d1 = *a_line.direction();
            let norm = d1.crossed(&Dir::from_vec(p1p2)?)?;
            let ax = Ax3::new(*a_line.location(), norm, d1)?;
            Some(Arc::new(Surface::Plane(Plane::new(ax))))
        }
        _ => None,
    };
    Ok(surf)
}

/// `CreateNewEdge`: a copy of an edge that must stay as it is.
fn create_new_edge(edge: &Edge, copied: &mut IndexedDataMapOfShape<Shape>, wire: &Wire, modified_wires: &mut IndexedMapOfShape) -> Result<Edge> {
    let copy = edge.empty_copied();
    for c in children(edge.as_shape()) {
        Builder.add(copy.as_shape(), &c)?;
    }
    bind(copied, edge.as_shape(), copy.as_shape().clone());
    modified_wires.add(wire.as_shape());
    Ok(copy)
}

/// Port of `BRepFill_Generator`.
pub struct Generator {
    my_wires: Vec<Wire>,
    my_shell: Shell,
    my_map: IndexedDataMapOfShape<Vec<Shape>>,
    my_old_new_shapes: IndexedDataMapOfShape<Shape>,
    my_reshaper: ReShape,
    my_mutable_input: bool,
    my_status: ThruSectionErrorStatus,
}

impl Default for Generator {
    fn default() -> Self {
        Self::new()
    }
}

impl Generator {
    pub fn new() -> Self {
        Self {
            my_wires: Vec::new(),
            my_shell: Shell::default(),
            my_map: IndexedDataMapOfShape::new(),
            my_old_new_shapes: IndexedDataMapOfShape::new(),
            my_reshaper: ReShape::new(),
            my_mutable_input: true,
            my_status: ThruSectionErrorStatus::NotDone,
        }
    }

    pub fn add_wire(&mut self, wire: &Wire) {
        self.my_wires.push(wire.clone());
    }

    pub fn set_mutable_input(&mut self, is_mutable: bool) {
        self.my_mutable_input = is_mutable;
    }

    pub fn is_mutable_input(&self) -> bool {
        self.my_mutable_input
    }

    pub fn shell(&self) -> &Shell {
        &self.my_shell
    }

    pub fn get_status(&self) -> ThruSectionErrorStatus {
        self.my_status
    }

    pub fn generated_shapes(&self, section: &Shape) -> &[Shape] {
        self.my_map.seek(section).map_or(&[], Vec::as_slice)
    }

    pub fn result_shape(&self, shape: &Shape) -> Shape {
        let mut a_new = self.my_old_new_shapes.seek(shape).unwrap_or(shape).clone();
        loop {
            occt_parallel::tick();
            let prev = a_new.clone();
            a_new = self.my_reshaper.value(&a_new);
            if a_new == prev {
                break;
            }
        }
        a_new
    }

    /// Port of `BRepFill_Generator::Perform`.
    pub fn perform(&mut self) -> Result<()> {
        self.my_status = ThruSectionErrorStatus::Done;
        let b = Builder;
        self.my_shell = b.make_shell();
        let nb = self.my_wires.len();
        if nb < 2 {
            return Ok(());
        }

        let mut modif_wires = IndexedMapOfShape::new();
        let mut a_first_wire = true;
        let mut u_closed = false;
        let mut degen_first = false;
        let mut degen_last = false;

        let dx = Dir2d::new(1.0, 0.0)?;
        let dnx = Dir2d::new(-1.0, 0.0)?;
        let dy = Dir2d::new(0.0, 1.0)?;

        for i in 0..(nb - 1) {
            let wire1 = self.my_wires[i].clone();
            let wire2 = self.my_wires[i + 1].clone();

            let mut w_point1 = false;
            if i == 0 {
                w_point1 = true;
                let mut ex1 = WireExplorer::new(&wire1)?;
                while ex1.more() {
                    occt_parallel::tick();
                    w_point1 = w_point1 && tool::degenerated(ex1.current());
                    ex1.next()?;
                }
                degen_first = w_point1;
                let (v1, v2) = top_exp::wire_vertices(&wire1);
                u_closed = v1.is_same(&v2);
            }

            let mut w_point2 = false;
            if i == nb - 2 {
                w_point2 = true;
                let mut ex2 = WireExplorer::new(&wire2)?;
                while ex2.more() {
                    occt_parallel::tick();
                    w_point2 = w_point2 && tool::degenerated(ex2.current());
                    ex2.next()?;
                }
                degen_last = w_point2;
            }

            let mut ex1 = WireExplorer::new(&wire1)?;
            let mut ex2 = WireExplorer::new(&wire2)?;
            // The long edges made for this pair of sections, by a vertex of the first.
            let mut map: IndexedDataMapOfShape<Edge> = IndexedDataMapOfShape::new();
            let mut tantque = ex1.more() && ex2.more();

            while tantque {
                occt_parallel::tick();
                let an_or_edge1 = ex1.current().clone();
                let an_or_edge2 = ex2.current().clone();
                let degen1 = tool::degenerated(&an_or_edge1);
                let degen2 = tool::degenerated(&an_or_edge2);

                let mut edge1 = if degen1 {
                    let e = an_or_edge1.empty_copied();
                    let (v1f, v1l) = top_exp::vertices(&an_or_edge1, false);
                    b.add(e.as_shape(), v1f.oriented(Orientation::Forward).as_shape())?;
                    b.add(e.as_shape(), v1l.oriented(Orientation::Reversed).as_shape())?;
                    b.range(&e, 0.0, 1.0, false)?;
                    bind(&mut self.my_old_new_shapes, an_or_edge1.as_shape(), e.as_shape().clone());
                    e
                } else {
                    an_or_edge1.clone()
                };

                let mut edge2 = if degen2 {
                    let e = an_or_edge2.empty_copied();
                    let (v2f, v2l) = top_exp::vertices(&an_or_edge2, false);
                    b.add(e.as_shape(), v2f.oriented(Orientation::Forward).as_shape())?;
                    b.add(e.as_shape(), v2l.oriented(Orientation::Reversed).as_shape())?;
                    b.range(&e, 0.0, 1.0, false)?;
                    bind(&mut self.my_old_new_shapes, an_or_edge2.as_shape(), e.as_shape().clone());
                    e
                } else {
                    an_or_edge2.clone()
                };

                let periodic = (tool::is_closed(edge1.as_shape()) || degen1)
                    && (tool::is_closed(edge2.as_shape()) || degen2);

                if !w_point1 {
                    ex1.next()?;
                }
                if !w_point2 {
                    ex2.next()?;
                }

                let (v1f, v1l) = if edge1.orientation() == Orientation::Reversed {
                    let (vl, vf) = top_exp::vertices(&edge1, false);
                    (vf, vl)
                } else {
                    top_exp::vertices(&edge1, false)
                };
                let (v2f, v2l) = if edge2.orientation() == Orientation::Reversed {
                    let (vl, vf) = top_exp::vertices(&edge2, false);
                    (vf, vl)
                } else {
                    top_exp::vertices(&edge2, false)
                };
                let (vf_to_map, vl_to_map) = if degen1 { (&v2f, &v2l) } else { (&v1f, &v1l) };

                let i_type = detect_kpart(&edge1, &edge2)?;
                if i_type == -1 {
                    self.my_status = ThruSectionErrorStatus::Null3DCurve;
                    return Ok(());
                }

                let surf: HSurface = if i_type == 0 {
                    let mut f1 = 0.0_f64;
                    let mut l1 = 1.0_f64;
                    let mut f2 = 0.0_f64;
                    let mut l2 = 1.0_f64;
                    let mut loc1 = Location::default();
                    let mut loc2 = Location::default();

                    let c1_raw: HCurve = if degen1 {
                        Arc::new(Curve::Bezier(BezierCurve::new(vec![
                            point(&v1f)?,
                            point(&v1l)?,
                        ])?))
                    } else {
                        let (co, lo, ff, ll) = tool::curve(&edge1);
                        let Some(c) = co else {
                            self.my_status = ThruSectionErrorStatus::Null3DCurve;
                            return Ok(());
                        };
                        loc1 = lo;
                        f1 = ff;
                        l1 = ll;
                        c
                    };

                    let c2_raw: HCurve = if degen2 {
                        Arc::new(Curve::Bezier(BezierCurve::new(vec![
                            point(&v2l)?,
                            point(&v2f)?,
                        ])?))
                    } else {
                        let (co, lo, ff, ll) = tool::curve(&edge2);
                        let Some(c) = co else {
                            self.my_status = ThruSectionErrorStatus::Null3DCurve;
                            return Ok(());
                        };
                        loc2 = lo;
                        f2 = ff;
                        l2 = ll;
                        c
                    };

                    let mut c1 = curve_copy_trimmed(&c1_raw, f1, l1)?;
                    // Also without a location, as in OCCT: this makes the axes of a conic anew, to the last digit.
                    curve_transform_inplace(&mut c1, loc1.transformation())?;
                    if edge1.orientation() == Orientation::Reversed {
                        curve_reverse_inplace(&mut c1);
                    }

                    let mut c2 = curve_copy_trimmed(&c2_raw, f2, l2)?;
                    curve_transform_inplace(&mut c2, loc2.transformation())?;
                    if edge2.orientation() == Orientation::Reversed {
                        curve_reverse_inplace(&mut c2);
                    }

                    let mut gen = GeomFillGenerator::new();
                    gen.add_curve(&c1)?;
                    gen.add_curve(&c2)?;
                    gen.perform(p_confusion())?;
                    let bs = gen
                        .into_surface()
                        .ok_or(Error::Failure("BRepFill_Generator: generator failed"))?;
                    Arc::new(Surface::BSpline(bs))
                } else {
                    match create_kpart(&edge1, &edge2, i_type)? {
                        Some(s) => s,
                        None => {
                            self.my_status = ThruSectionErrorStatus::Null3DCurve;
                            return Ok(());
                        }
                    }
                };

                let face = b.make_face(Some(Arc::clone(&surf)), confusion());
                let (sf1, sl1, sf2, sl2) = surf.bounds();
                let (first, last) = if i_type == 0 {
                    (sf2, sl2)
                } else {
                    (0.0, 1.0)
                };

                let edge3 = if let Some(prev_e) = map.seek(vf_to_map.as_shape()) {
                    prev_e.reversed()
                } else {
                    let e3 = if v1f.is_same(&v2f) {
                        let e = b.make_edge_empty();
                        b.degenerated(&e, true)?;
                        e
                    } else {
                        let cc: HCurve = if i_type == 0 {
                            Arc::new(surf.u_iso(sf1)?)
                        } else {
                            Arc::new(Curve::Bezier(BezierCurve::new(vec![
                                point(&v1f)?,
                                point(&v2f)?,
                            ])?))
                        };
                        b.make_edge(Some(cc), confusion())
                    };
                    b.add(e3.as_shape(), v1f.oriented(Orientation::Forward).as_shape())?;
                    b.add(e3.as_shape(), v2f.oriented(Orientation::Reversed).as_shape())?;
                    b.range(&e3, first, last, false)?;
                    let e3 = e3.reversed();
                    map.add(vf_to_map.as_shape(), e3.clone());
                    e3
                };

                let common = map.seek(vl_to_map.as_shape()).map(Edge::reversed).filter(|e| {
                    let (a, b) = top_exp::vertices(e, false);
                    a.is_same(&v1l) && b.is_same(&v2l)
                });
                let edge4 = if let Some(e) = common {
                    e
                } else {
                    let e4 = if v1l.is_same(&v2l) {
                        let e = b.make_edge_empty();
                        b.degenerated(&e, true)?;
                        e
                    } else {
                        let cc: HCurve = if i_type == 0 {
                            Arc::new(surf.u_iso(sl1)?)
                        } else {
                            Arc::new(Curve::Bezier(BezierCurve::new(vec![
                                point(&v1l)?,
                                point(&v2l)?,
                            ])?))
                        };
                        b.make_edge(Some(cc), confusion())
                    };
                    b.add(e4.as_shape(), v1l.oriented(Orientation::Forward).as_shape())?;
                    b.add(e4.as_shape(), v2l.oriented(Orientation::Reversed).as_shape())?;
                    b.range(&e4, first, last, false)?;
                    bind(&mut map, vl_to_map.as_shape(), e4.clone());
                    e4
                };

                if !self.my_mutable_input {
                    if !degen1 {
                        if let Some(existing) = self.my_old_new_shapes.seek(edge1.as_shape()) {
                            edge1 = occt_topo::topods::edge(existing)?;
                        } else if a_first_wire
                            && (i_type != 4
                                || tool::same_parameter(&edge1)
                                || tool::same_range(&edge1))
                        {
                            edge1 = create_new_edge(
                                &edge1,
                                &mut self.my_old_new_shapes,
                                &wire1,
                                &mut modif_wires,
                            )?;
                        }
                    }
                    if !degen2 {
                        if let Some(existing) = self.my_old_new_shapes.seek(edge2.as_shape()) {
                            edge2 = occt_topo::topods::edge(existing)?;
                        } else if i_type != 4
                            || tool::same_parameter(&edge2)
                            || tool::same_range(&edge2)
                        {
                            edge2 = create_new_edge(
                                &edge2,
                                &mut self.my_old_new_shapes,
                                &wire2,
                                &mut modif_wires,
                            )?;
                        }
                    }
                }

                let t = confusion();
                if i_type != 4 {
                    if edge1.orientation() == Orientation::Reversed {
                        let pc: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(
                            Pnt2d::new(0.0, sf2),
                            dnx,
                        )));
                        b.update_edge_pcurve_face(&edge1, Some(pc), &face, t)?;
                        b.range_face(&edge1, &face, -sl1, -sf1)?;
                    } else {
                        let pc: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(
                            Pnt2d::new(0.0, sf2),
                            dx,
                        )));
                        b.update_edge_pcurve_face(&edge1, Some(pc), &face, t)?;
                        b.range_face(&edge1, &face, sf1, sl1)?;
                    }

                    if edge2.orientation() == Orientation::Reversed {
                        let pc: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(
                            Pnt2d::new(0.0, sl2),
                            dnx,
                        )));
                        b.update_edge_pcurve_face(&edge2, Some(pc), &face, t)?;
                        b.range_face(&edge2, &face, -sl1, -sf1)?;
                    } else {
                        let pc: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(
                            Pnt2d::new(0.0, sl2),
                            dx,
                        )));
                        b.update_edge_pcurve_face(&edge2, Some(pc), &face, t)?;
                        b.range_face(&edge2, &face, sf1, sl1)?;
                    }
                }

                if i_type == 0 {
                    if periodic {
                        let pc1: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(
                            Pnt2d::new(sl1, 0.0),
                            dy,
                        )));
                        let pc2: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(
                            Pnt2d::new(sf1, 0.0),
                            dy,
                        )));
                        b.update_edge_pcurves_face(&edge3, Some(pc1), Some(pc2), &face, t)?;
                    } else {
                        let pc3: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(
                            Pnt2d::new(sf1, 0.0),
                            dy,
                        )));
                        let pc4: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(
                            Pnt2d::new(sl1, 0.0),
                            dy,
                        )));
                        b.update_edge_pcurve_face(&edge3, Some(pc3), &face, t)?;
                        b.update_edge_pcurve_face(&edge4, Some(pc4), &face, t)?;
                    }
                } else if periodic {
                    let bz1: HCurve2d = Arc::new(Curve2d::Bezier(BezierCurve2d::new(vec![
                        Pnt2d::new(sl1, sf2),
                        Pnt2d::new(sl1, sl2),
                    ])?));
                    let bz2: HCurve2d = Arc::new(Curve2d::Bezier(BezierCurve2d::new(vec![
                        Pnt2d::new(sf1, sf2),
                        Pnt2d::new(sf1, sl2),
                    ])?));
                    b.update_edge_pcurves_face(&edge3, Some(bz1), Some(bz2), &face, t)?;
                } else if i_type != 4 {
                    let bz2: HCurve2d = Arc::new(Curve2d::Bezier(BezierCurve2d::new(vec![
                        Pnt2d::new(sf1, sf2),
                        Pnt2d::new(sf1, sl2),
                    ])?));
                    let bz1: HCurve2d = Arc::new(Curve2d::Bezier(BezierCurve2d::new(vec![
                        Pnt2d::new(sl1, sf2),
                        Pnt2d::new(sl1, sl2),
                    ])?));
                    b.update_edge_pcurve_face(&edge3, Some(bz2), &face, t)?;
                    b.update_edge_pcurve_face(&edge4, Some(bz1), &face, t)?;
                }

                for e in [&edge1, &edge2, &edge3, &edge4] {
                    b.same_parameter(e, false)?;
                    b.same_range(e, false)?;
                }

                let a_wire = b.make_wire();
                if !degen1 || i_type != 4 {
                    b.add(a_wire.as_shape(), edge1.as_shape())?;
                }
                b.add(a_wire.as_shape(), edge4.as_shape())?;
                if !degen2 || i_type != 4 {
                    b.add(a_wire.as_shape(), edge2.reversed().as_shape())?;
                }
                b.add(a_wire.as_shape(), edge3.as_shape())?;

                b.add(face.as_shape(), a_wire.as_shape())?;
                b.add(self.my_shell.as_shape(), face.as_shape())?;

                if !degen1 || i_type != 4 {
                    let a_red = if degen1 { &edge1 } else { &an_or_edge1 };
                    let i = self.my_map.add(a_red.as_shape(), Vec::new());
                    self.my_map.change_from_index(i).push(face.as_shape().clone());
                }

                tantque = if w_point1 {
                    ex2.more()
                } else if w_point2 {
                    ex1.more()
                } else {
                    ex1.more() && ex2.more()
                };
            }
            a_first_wire = false;
        }

        if self.my_mutable_input {
            same_parameter_shape(self.my_shell.as_shape(), 1.0e-5, false)?;
        } else {
            for (old, new) in self.my_old_new_shapes.iter() {
                self.my_reshaper.replace(old, new);
            }
            same_parameter_shape_reshaped(self.my_shell.as_shape(), &mut self.my_reshaper, 1.0e-5, false)?;
            let applied = self.my_reshaper.apply(self.my_shell.as_shape(), occt_topo::top_abs::ShapeEnum::Shape)?;
            self.my_shell = occt_topo::topods::shell(&applied)?;
        }

        if u_closed && degen_first && degen_last {
            self.my_shell.set_closed(true);
        }

        for cur_wire in modif_wires.iter() {
            let new_wire = b.make_wire();
            for e in children(cur_wire) {
                b.add(new_wire.as_shape(), &self.result_shape(&e))?;
            }
            new_wire.set_free(cur_wire.free());
            new_wire.set_modified(cur_wire.modified());
            new_wire.set_checked(cur_wire.checked());
            new_wire.set_orientable(cur_wire.orientable());
            new_wire.set_closed(cur_wire.closed());
            new_wire.set_infinite(cur_wire.infinite());
            new_wire.set_convex(cur_wire.convex());
            bind(&mut self.my_old_new_shapes, cur_wire, new_wire.into_shape());
        }

        Ok(())
    }
}
