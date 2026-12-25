// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgoAPI_BooleanOperation` and the operations made of it: `Fuse`, `Common`, `Cut` and `Section`. The dump of the
//! arguments to files (`CSF_DEBUG_BOP`) is not ported.

use std::ops::{Deref, DerefMut};

use occt_bopds::{PaveFiller, SectionAttribute};
use occt_brepbuilder2::brep_lib::make_face;
use occt_brepbuilder2::make_shell::make_shell;
use occt_geom::{GeomSurface, HSurface, Plane, Shape as Continuity, Surface};
use occt_gp::{precision, Pln};
use occt_topo::Shape;

use crate::bopalgo::{Bop, Operation, Section};
use crate::brepalgoapi::algo::Built;
use crate::brepalgoapi::builder_algo::{BuilderAlgo, Options};
use crate::error::{BopAlertKind, Error, Result};

/// An operation between a group of objects and a group of tools. The options and the result are those of `BuilderAlgo`.
pub struct BooleanOperation {
    base: BuilderAlgo,
    tools: Vec<Shape>,
    operation: Operation,
    attribute: SectionAttribute,
    built: Option<Built<(Options, Operation, SectionAttribute)>>,
}

impl Deref for BooleanOperation {
    type Target = BuilderAlgo;
    fn deref(&self) -> &BuilderAlgo {
        &self.base
    }
}

impl DerefMut for BooleanOperation {
    fn deref_mut(&mut self) -> &mut BuilderAlgo {
        &mut self.base
    }
}

impl Default for BooleanOperation {
    fn default() -> Self {
        Self::new()
    }
}

impl BooleanOperation {
    pub fn new() -> Self {
        Self {
            base: BuilderAlgo::new(),
            tools: Vec::new(),
            operation: Operation::Unknown,
            attribute: SectionAttribute::default(),
            built: None,
        }
    }

    pub fn with_shapes(s1: Shape, s2: Shape, op: Operation) -> Self {
        Self::with_multi(vec![s1], vec![s2], op)
    }

    /// An operation between groups; all shapes are intersected with one another at once.
    pub fn with_multi(objects: Vec<Shape>, tools: Vec<Shape>, op: Operation) -> Self {
        let mut me = Self::new();
        me.set_arguments(objects);
        me.tools = tools;
        me.operation = op;
        me
    }

    pub fn set_operation(&mut self, op: Operation) {
        self.operation = op;
    }

    pub fn operation(&self) -> Operation {
        self.operation
    }

    pub fn set_tools(&mut self, tools: Vec<Shape>) {
        self.tools = tools;
    }

    pub fn tools(&self) -> &[Shape] {
        &self.tools
    }

    pub fn shape1(&self) -> Option<&Shape> {
        self.arguments().first()
    }

    pub fn shape2(&self) -> Option<&Shape> {
        self.tools.first()
    }

    /// Runs the operation, unless the last `build` already ran it for these same shapes and options and nobody has
    /// changed them or the result since. Then the result stays as it is.
    ///
    /// `Cut::new`, `Fuse::new` and `Common::new` build at once, as OCCT's constructors do, and callers used to OCCT
    /// often ask for `build` after them. OCCT's `Build()` then does all the work a second time, on arguments whose
    /// tolerances the first time may have raised, so its result can differ from the first one.
    ///
    /// No other thread may change the arguments while it runs.
    pub fn build(&mut self) {
        let options = (self.options(), self.operation, self.attribute);
        if self.built.as_ref().is_some_and(|b| b.holds(self.arguments(), &self.tools, &options, self.shape())) {
            return;
        }
        // Forgotten first: a panic must not leave it behind.
        self.built = None;
        if self.start() {
            let args = self.arguments().iter().chain(&self.tools).cloned().collect();
            let attribute = (self.operation == Operation::Section).then_some(self.attribute);
            if let Some(pf) = self.base.intersect_shapes(args, attribute) {
                self.build_from(pf);
            }
        }
        self.built = Some(Built::from(self.arguments(), &self.tools, options));
    }

    /// The operation with intersections that were computed before.
    pub fn build_with_filler(&mut self, pf: PaveFiller) {
        self.built = None;
        if self.start() {
            self.build_from(pf);
        }
    }

    fn start(&mut self) -> bool {
        self.base.clear();
        if self.arguments().is_empty() || self.tools.is_empty() {
            self.report_mut().add_error(BopAlertKind::TooFewArguments);
        } else if self.operation == Operation::Unknown {
            self.report_mut().add_error(BopAlertKind::BopNotSet);
        }
        !self.has_errors()
    }

    fn build_from(&mut self, pf: PaveFiller) {
        if self.operation == Operation::Section {
            let mut s = Section::new();
            s.set_arguments(pf.arguments().to_vec());
            self.base.set_options_of(&mut s.builder);
            s.perform_with_filler(pf);
            self.base.take_result(&mut s.builder);
        } else {
            let mut b = Bop::new();
            b.set_operation(self.operation);
            b.set_arguments(self.arguments().to_vec());
            b.set_tools(self.tools.clone());
            self.base.set_options_of(&mut b.tp.builder);
            b.perform_with_filler(pf);
            self.base.take_result(&mut b.tp.builder);
        }
    }
}

macro_rules! operation {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        pub struct $name {
            inner: BooleanOperation,
        }

        impl $name {
            pub fn new(s1: Shape, s2: Shape) -> Self {
                Self::new_multi(vec![s1], vec![s2])
            }

            /// The operation between groups of shapes.
            pub fn new_multi(objects: Vec<Shape>, tools: Vec<Shape>) -> Self {
                let mut inner = BooleanOperation::with_multi(objects, tools, Operation::$name);
                inner.build();
                Self { inner }
            }

            pub fn empty() -> Self {
                Self { inner: BooleanOperation::with_multi(Vec::new(), Vec::new(), Operation::$name) }
            }

            pub fn inner(&self) -> &BooleanOperation {
                &self.inner
            }

            pub fn inner_mut(&mut self) -> &mut BooleanOperation {
                &mut self.inner
            }
        }

        impl Deref for $name {
            type Target = BooleanOperation;
            fn deref(&self) -> &BooleanOperation {
                &self.inner
            }
        }

        impl DerefMut for $name {
            fn deref_mut(&mut self) -> &mut BooleanOperation {
                &mut self.inner
            }
        }
    };
}

operation! {
    /// The union (`BRepAlgoAPI_Fuse`).
    Fuse
}
operation! {
    /// What the objects and the tools have in common (`BRepAlgoAPI_Common`).
    Common
}
operation! {
    /// The objects without the tools (`BRepAlgoAPI_Cut`).
    Cut
}

/// The edges and vertices in which two shapes meet (`BRepAlgoAPI_Section`).
pub struct SectionApi {
    inner: BooleanOperation,
}

impl Deref for SectionApi {
    type Target = BooleanOperation;
    fn deref(&self) -> &BooleanOperation {
        &self.inner
    }
}

impl DerefMut for SectionApi {
    fn deref_mut(&mut self) -> &mut BooleanOperation {
        &mut self.inner
    }
}

impl SectionApi {
    pub fn new(s1: Shape, s2: Shape, perform_now: bool) -> Self {
        let mut inner = BooleanOperation::with_shapes(s1, s2, Operation::Section);
        inner.attribute = SectionAttribute { approximation: false, pcurve_on_s1: false, pcurve_on_s2: false };
        if perform_now {
            inner.build();
        }
        Self { inner }
    }

    /// The section of a shape with a whole plane.
    pub fn with_plane(s: Shape, plane: &Pln, perform_now: bool) -> Result<Self> {
        Self::with_surface(s, &HSurface::new(Surface::Plane(Plane::from_pln(plane))), perform_now)
    }

    /// The section of a shape with a whole surface.
    pub fn with_surface(s: Shape, surface: &HSurface, perform_now: bool) -> Result<Self> {
        Ok(Self::new(s, shape_of_surface(surface)?, perform_now))
    }

    /// The section of two surfaces.
    pub fn with_surfaces(s1: &HSurface, s2: &HSurface, perform_now: bool) -> Result<Self> {
        Ok(Self::new(shape_of_surface(s1)?, shape_of_surface(s2)?, perform_now))
    }

    /// `Init1`: another first shape.
    pub fn init1(&mut self, s: Shape) {
        self.inner.set_arguments(vec![s]);
    }

    /// `Init2`: another second shape.
    pub fn init2(&mut self, s: Shape) {
        self.inner.set_tools(vec![s]);
    }

    /// Whether section curves are approximated by B-splines.
    pub fn set_approximation(&mut self, flag: bool) {
        self.inner.attribute.approximation = flag;
    }

    pub fn set_compute_pcurve_on1(&mut self, flag: bool) {
        self.inner.attribute.pcurve_on_s1 = flag;
    }

    pub fn set_compute_pcurve_on2(&mut self, flag: bool) {
        self.inner.attribute.pcurve_on_s2 = flag;
    }
}

/// `MakeShape`: a face with the whole surface, or a shell of faces between its kinks.
pub fn shape_of_surface(s: &HSurface) -> Result<Shape> {
    if s.continuity() >= Continuity::C2 {
        let made = make_face(s, precision::confusion())?;
        Ok(made.face_result()?.as_shape().clone())
    } else {
        let (_, shell) = make_shell(s, false)?;
        shell.map(|s| s.into_shape()).ok_or(Error::Failed("BRepLib_MakeShell"))
    }
}
