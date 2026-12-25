// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepIntCurveSurface_Inter (TKTopAlgo/BRepIntCurveSurface/BRepIntCurveSurface_Inter.cxx): where a curve meets the
//! faces of a shape, one point after another.

use occt_bnd::{brep_bnd_lib, geom_bnd_lib, BndBox};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_extrema2::int_cs::{HInter, IntersectionPoint};
use occt_geom::{Curve, CurveType, GeomAdaptorCurve, HCurve, Line};
use occt_gp::{precision, Lin, Pnt2d};
use occt_topo::{Explorer, Face, Shape, ShapeEnum, State};

use crate::curves_face::TopolTool;
use crate::{Error, Result};

/// BRepIntCurveSurface_Inter. The points come in the order of the faces of the shape, and on each face in that of
/// IntCurveSurface_HInter; they are not sorted along the curve.
pub struct Inter {
    faces: Vec<Face>,
    /// Made when a face is asked for the first time.
    boxes: Vec<Option<BndBox>>,
    tolerance: f64,
    curve: GeomAdaptorCurve,
    curve_box: BndBox,
    /// The points on the face now at hand, and how to tell which of them are on it.
    points: Vec<IntersectionPoint>,
    classifier: Option<TopolTool>,
    face: usize,
    point: usize,
    state: State,
}

impl Inter {
    /// Load(Shape, Tol), then Init(Curve)
    pub fn new(shape: &Shape, curve: &GeomAdaptorCurve, tol: f64) -> Result<Inter> {
        let faces: Vec<Face> = Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shape).map(Face::from_shape_unchecked).collect();
        let mut me = Inter {
            boxes: vec![None; faces.len()],
            faces,
            tolerance: tol,
            curve: curve.clone(),
            curve_box: BndBox::default(),
            points: Vec::new(),
            classifier: None,
            face: 0,
            point: 0,
            state: State::Unknown,
        };
        me.init(curve)?;
        Ok(me)
    }

    /// Init(Shape, Line, Tol)
    pub fn with_line(shape: &Shape, line: &Lin, tol: f64) -> Result<Inter> {
        let line: HCurve = HCurve::new(Curve::Line(Line::new(*line.position())));
        Inter::new(shape, &GeomAdaptorCurve::new(&line)?, tol)
    }

    /// Init(Curve): another curve and the same shape.
    pub fn init(&mut self, curve: &GeomAdaptorCurve) -> Result<()> {
        self.curve = curve.clone();
        self.curve_box = BndBox::default();
        if !precision::is_infinite(curve.first_parameter()) && !precision::is_infinite(curve.last_parameter()) {
            geom_bnd_lib::add_curve(curve, 0., &mut self.curve_box)?;
        }
        self.points.clear();
        self.classifier = None;
        (self.face, self.point) = (0, 0);
        self.find(0, 0)
    }

    /// More
    pub fn more(&self) -> bool {
        self.face < self.faces.len()
    }

    /// Next
    pub fn next(&mut self) -> Result<()> {
        self.find(self.face, self.point + 1)
    }

    /// Find: the first point from number `point` on `face`, or on a face after it.
    fn find(&mut self, face: usize, point: usize) -> Result<()> {
        if self.find_point(point)? {
            return Ok(());
        }
        let start = if self.classifier.is_some() { face + 1 } else { face };
        for i in start..self.faces.len() {
            if self.is_out(i)? {
                continue;
            }
            let surface = BRepAdaptorSurface::new(&self.faces[i], true)?.to_surface();
            self.points = HInter::perform(&self.curve, &surface)?.points;
            if self.points.is_empty() {
                continue;
            }
            self.classifier = Some(TopolTool::new(&self.faces[i]));
            self.face = i;
            if self.find_point(0)? {
                return Ok(());
            }
        }
        self.points.clear();
        self.classifier = None;
        self.face = self.faces.len();
        Ok(())
    }

    /// Whether the curve misses the box of the face.
    fn is_out(&mut self, i: usize) -> Result<bool> {
        let b = match &mut self.boxes[i] {
            Some(b) => b,
            none => {
                let mut b = BndBox::default();
                brep_bnd_lib::add(&self.faces[i], &mut b, true)?;
                b.set_gap(self.tolerance);
                none.insert(b)
            }
        };
        Ok(if self.curve.get_type() == CurveType::Line {
            b.is_out_lin(&self.curve.line()?)
        } else {
            !self.curve_box.is_void() && b.is_out(&self.curve_box)
        })
    }

    /// FindPoint: the next point that lies in the face or on its border.
    fn find_point(&mut self, from: usize) -> Result<bool> {
        let Some(classifier) = &mut self.classifier else { return Ok(false) };
        for (j, p) in self.points.iter().enumerate().skip(from) {
            let state = classifier.classify(&Pnt2d::new(p.u, p.v), self.tolerance)?;
            if state == State::On || state == State::In {
                (self.point, self.state) = (j, state);
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Point: with its parameters U and V on the face and W on the curve.
    pub fn point(&self) -> Result<&IntersectionPoint> {
        self.points.get(self.point).ok_or(Error::NotDone("BRepIntCurveSurface_Inter"))
    }

    /// State: in the face or on its border.
    pub fn state(&self) -> State {
        self.state
    }

    /// Face
    pub fn face(&self) -> Option<&Face> {
        self.faces.get(self.face)
    }
}
