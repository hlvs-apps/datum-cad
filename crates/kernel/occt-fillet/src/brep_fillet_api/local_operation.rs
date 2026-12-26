// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `BRepFilletAPI_LocalOperation.hxx`, and what `BRepFilletAPI_MakeFillet.cxx` and `BRepFilletAPI_MakeChamfer.cxx` have
//! in common.

use std::rc::Rc;

use occt_blend::chfids::ChFiDSCircSection;
use occt_check::Analyzer;
use occt_gprop::brep_gprop;
use occt_topo::{Edge, Explorer, MapOfShape, Shape, ShapeEnum, State, Vertex};
use occt_topopebrep::HBuilder;

use crate::chfi3d::Builder;
use crate::error::{Error, Result};

/// The members of `BRepBuilderAPI_MakeShape` that the operations use, and their `myMap`.
#[derive(Clone, Default)]
pub struct MakeShape {
    done: bool,
    shape: Shape,
    /// The faces of the result.
    map: MapOfShape,
    /// Is `shape` damaged, though the body given was sound?
    damaged: bool,
}

/// Does `BRepCheck` find nothing wrong? A solid needs closed shells for that.
fn is_sound(s: &Shape) -> Result<bool> {
    Ok(Analyzer::new(s, true)?.is_valid(s)?)
}

/// The volume of the solids, with a bound for the error of each when `eps` is one, and the sum of the errors.
fn volume(s: &Shape, eps: Option<f64>) -> occt_gprop::Result<(f64, f64)> {
    let (mut sum, mut error) = (0.0, 0.0);
    for solid in Explorer::new(s, ShapeEnum::Solid, ShapeEnum::Shape) {
        match eps {
            None => sum += brep_gprop::volume_properties(&solid, false, false)?.mass(),
            Some(eps) => {
                let (v, e) = brep_gprop::volume_properties_eps(&solid, eps, false, false)?;
                sum += v.mass();
                error += e * v.mass().abs();
            }
        }
    }
    Ok((sum, error))
}

/// Has the operation taken away or added more than its surfaces enclose with the edges? `BRepCheck` does not see surfaces that
/// cross each other, or a body that is turned inside out by them. A body whose volume cannot be told is not refused.
fn changes_too_much(b: &Builder, made: &Shape) -> bool {
    let differs = |eps: Option<f64>, most: f64| -> occt_gprop::Result<bool> {
        let ((before, e1), (after, e2)) = (volume(b.given_shape(), eps)?, volume(made, eps)?);
        Ok((after - before).abs() > most + 1.0e-4 * before.abs() + e1 + e2)
    };
    let Ok(most) = b.largest_change() else { return false };
    // The plain sums can be a hundredth off beside faces that are splines.
    differs(None, 1.1 * most).unwrap_or(false) && differs(Some(1.0e-5), 1.1 * most).unwrap_or(false)
}

/// `BRepFilletAPI_LocalOperation`.
///
/// `IC` and `I` count contours from 1, `J` counts the edges of a contour from 1.
pub trait LocalOperation {
    /// `myBuilder`, as the base class.
    fn base(&self) -> &Builder;
    fn base_mut(&mut self) -> &mut Builder;
    fn make_shape(&self) -> &MakeShape;
    fn make_shape_mut(&mut self) -> &mut MakeShape;

    /// `Add(E)`: adds the contour of tangent edges that `E` belongs to.
    fn add(&mut self, e: &Edge) -> Result<()>;
    /// `ResetContour(IC)`.
    fn reset_contour(&mut self, ic: i32) -> Result<()>;
    /// `Simulate(IC)`.
    fn simulate(&mut self, ic: i32) -> Result<()>;
    /// `NbSurf(IC)`: the number of surfaces of a simulation.
    fn nb_surf(&self, ic: i32) -> Result<i32>;
    /// `Sect(IC, IS)`: the sections of a simulation.
    fn sect(&self, ic: i32, is: i32) -> Result<Option<Rc<Vec<ChFiDSCircSection>>>>;

    /// `NbContours()`.
    fn nb_contours(&self) -> i32 {
        self.base().nb_elements()
    }

    /// `Contour(E)`: the index of the contour that holds the edge, 0 when there is none.
    fn contour(&self, e: &Edge) -> i32 {
        self.base().contains(e)
    }

    /// `NbEdges(I)`.
    fn nb_edges(&self, i: i32) -> Result<i32> {
        Ok(self.base().value(i)?.get().nb_edges())
    }

    /// `Edge(I, J)`.
    fn edge(&self, i: i32, j: i32) -> Result<Edge> {
        Ok(self.base().value(i)?.get().edges(j)?.clone())
    }

    /// `Remove(E)`.
    fn remove(&mut self, e: &Edge) {
        self.base_mut().remove(e);
    }

    /// `Length(IC)`.
    fn length(&self, ic: i32) -> Result<f64> {
        self.base().length(ic)
    }

    /// `FirstVertex(IC)`.
    fn first_vertex(&self, ic: i32) -> Result<Vertex> {
        self.base().first_vertex(ic)
    }

    /// `LastVertex(IC)`.
    fn last_vertex(&self, ic: i32) -> Result<Vertex> {
        self.base().last_vertex(ic)
    }

    /// `Abscissa(IC, V)`.
    fn abscissa(&self, ic: i32, v: &Vertex) -> Result<f64> {
        self.base().abscissa(ic, v)
    }

    /// `RelativeAbscissa(IC, V)`.
    fn relative_abscissa(&self, ic: i32, v: &Vertex) -> Result<f64> {
        self.base().relative_abscissa(ic, v)
    }

    /// `ClosedAndTangent(IC)`.
    fn closed_and_tangent(&self, ic: i32) -> Result<bool> {
        self.base().closed_and_tangent(ic)
    }

    /// `Closed(IC)`.
    fn closed(&self, ic: i32) -> Result<bool> {
        self.base().closed(ic)
    }

    /// `Builder()`.
    fn builder(&self) -> &HBuilder {
        self.base().builder()
    }

    /// `Build()`. A size that does not fit gives a damaged body in OCCT, or one whose surfaces cross; here the operation is not
    /// done then, unless the body given was damaged before.
    fn build(&mut self) -> Result<()> {
        self.base_mut().compute()?;
        if self.base().is_done() {
            let shape = self.base().shape()?.clone();
            let mut map = MapOfShape::new();
            for f in Explorer::new(&shape, ShapeEnum::Face, ShapeEnum::Shape) {
                map.add(&f);
            }
            let given = self.base().given_shape();
            let damaged = if is_sound(&shape)? {
                self.base().is_repaired() && changes_too_much(self.base(), &shape) && is_sound(given)?
            } else {
                is_sound(given)?
            };
            *self.make_shape_mut() = MakeShape { done: !damaged, shape, map, damaged };
        }
        Ok(())
    }

    /// The body that was refused because it is damaged: what OCCT gives as its result.
    fn damaged_shape(&self) -> Option<&Shape> {
        let m = self.make_shape();
        m.damaged.then_some(&m.shape)
    }

    /// `IsDone()`.
    fn is_done(&self) -> bool {
        self.make_shape().done
    }

    /// `Shape()`: builds first when that has not been done.
    fn shape(&mut self) -> Result<Shape> {
        if !self.is_done() && !self.make_shape().damaged {
            self.build()?;
        }
        let m = self.make_shape();
        match (m.done, m.damaged) {
            (true, _) => Ok(m.shape.clone()),
            (_, true) => Err(Error::NotDone("BRepFilletAPI: the result is damaged, the size may not fit")),
            _ => Err(Error::NotDone("BRep_API: command not done")),
        }
    }

    /// `Reset()`: forgets the result, but not the contours.
    fn reset(&mut self) -> Result<()> {
        let m = self.make_shape_mut();
        m.done = false;
        m.damaged = false;
        m.map = MapOfShape::new();
        self.base_mut().reset()
    }

    /// `Generated(EorV)`: the new faces at an edge or a vertex.
    fn generated(&mut self, eor_v: &Shape) -> Result<Vec<Shape>> {
        self.base_mut().generated(eor_v)
    }

    /// `Modified(F)`: what the face became.
    fn modified(&self, f: &Shape) -> Vec<Shape> {
        let b = self.builder();
        let states = [State::Out, State::In, State::On];
        states.into_iter().filter(|s| b.is_split(f, *s)).flat_map(|s| b.splits(f, s).to_vec()).collect()
    }

    /// `IsDeleted(F)`.
    fn is_deleted(&self, f: &Shape) -> bool {
        let b = self.builder();
        let split = [State::Out, State::In, State::On].into_iter().any(|s| b.is_split(f, s));
        !(self.make_shape().map.contains(f) || split)
    }
}
