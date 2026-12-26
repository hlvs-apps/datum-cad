// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The alerts of `BOPAlgo_Alerts.hxx` and the report that collects them (`Message_Report`, as far as BOPAlgo uses it).

use occt_topo::{Builder, Shape};

macro_rules! alerts {
    ($($kind:ident $name:literal)*) => {
        /// What can go wrong, or not quite right.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum AlertKind {
            $($kind,)*
        }

        impl AlertKind {
            /// The name of the class in OCCT.
            pub fn as_str(&self) -> &'static str {
                match self {
                    $(AlertKind::$kind => $name,)*
                }
            }
        }
    };
}

alerts! {
    UserBreak "BOPAlgo_AlertUserBreak"
    TooFewArguments "BOPAlgo_AlertTooFewArguments"
    MultipleArguments "BOPAlgo_AlertMultipleArguments"
    NullInputShapes "BOPAlgo_AlertNullInputShapes"
    IntersectionFailed "BOPAlgo_AlertIntersectionFailed"
    IntersectionOfPairOfShapesFailed "BOPAlgo_AlertIntersectionOfPairOfShapesFailed"
    BuildingPCurveFailed "BOPAlgo_AlertBuildingPCurveFailed"
    TooSmallEdge "BOPAlgo_AlertTooSmallEdge"
    NotSplittableEdge "BOPAlgo_AlertNotSplittableEdge"
    BadPositioning "BOPAlgo_AlertBadPositioning"
    PostTreatFF "BOPAlgo_AlertPostTreatFF"
    SelfInterferingShape "BOPAlgo_AlertSelfInterferingShape"
    AcquiredSelfIntersection "BOPAlgo_AlertAcquiredSelfIntersection"
    NoFiller "BOPAlgo_AlertNoFiller"
    BuilderFailed "BOPAlgo_AlertBuilderFailed"
    BopNotSet "BOPAlgo_AlertBOPNotSet"
    BopNotAllowed "BOPAlgo_AlertBOPNotAllowed"
    SolidBuilderFailed "BOPAlgo_AlertSolidBuilderFailed"
    ShellSplitterFailed "BOPAlgo_AlertShellSplitterFailed"
    SolidBuilderUnusedFaces "BOPAlgo_AlertSolidBuilderUnusedFaces"
    FaceBuilderUnusedEdges "BOPAlgo_AlertFaceBuilderUnusedEdges"
    UnableToOrientTheShape "BOPAlgo_AlertUnableToOrientTheShape"
    UnableToMakeClosedEdgeOnFace "BOPAlgo_AlertUnableToMakeClosedEdgeOnFace"
    EmptyShape "BOPAlgo_AlertEmptyShape"
    UnknownShape "BOPAlgo_AlertUnknownShape"
    UnsupportedType "BOPAlgo_AlertUnsupportedType"
    RemovalOfIBForMDimShapes "BOPAlgo_AlertRemovalOfIBForMDimShapes"
    RemovalOfIBForFacesFailed "BOPAlgo_AlertRemovalOfIBForFacesFailed"
    RemovalOfIBForEdgesFailed "BOPAlgo_AlertRemovalOfIBForEdgesFailed"
    RemovalOfIBForSolidsFailed "BOPAlgo_AlertRemovalOfIBForSolidsFailed"
    NoFacesToRemove "BOPAlgo_AlertNoFacesToRemove"
    RemoveFeaturesFailed "BOPAlgo_AlertRemoveFeaturesFailed"
    UnableToRemoveTheFeature "BOPAlgo_AlertUnableToRemoveTheFeature"
    MultiDimensionalArguments "BOPAlgo_AlertMultiDimensionalArguments"
    UnableToTrim "BOPAlgo_AlertUnableToTrim"
    UnableToMakeIdentical "BOPAlgo_AlertUnableToMakeIdentical"
    UnableToRepeat "BOPAlgo_AlertUnableToRepeat"
    NoPeriodicityRequired "BOPAlgo_AlertNoPeriodicityRequired"
    UnableToGlue "BOPAlgo_AlertUnableToGlue"
    UnableToMakePeriodic "BOPAlgo_AlertUnableToMakePeriodic"
    ShapeIsNotPeriodic "BOPAlgo_AlertShapeIsNotPeriodic"
    // Not in OCCT: the pieces are not those of what was to be divided.
    WrongPieces "BOPAlgo_AlertWrongPieces"
}

/// An alert entry with optional associated shape (mirroring `TopoDS_AlertWithShape`).
#[derive(Debug, Clone)]
pub struct Alert {
    pub kind: AlertKind,
    pub shape: Option<Shape>,
    /// More about it, in words. Not in OCCT.
    pub why: Option<String>,
}

/// Report storing error and warning alerts (mirroring `Message_Report`).
#[derive(Debug, Clone, Default)]
pub struct Report {
    errors: Vec<Alert>,
    warnings: Vec<Alert>,
}

fn together(shapes: &[&Shape]) -> Shape {
    let c = Builder.make_compound().into_shape();
    for s in shapes {
        let _ = Builder.add(&c, s);
    }
    c
}

impl Report {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.errors.clear();
        self.warnings.clear();
    }

    pub fn clear_errors(&mut self) {
        self.errors.clear();
    }

    pub fn clear_warnings(&mut self) {
        self.warnings.clear();
    }

    pub fn add_error(&mut self, kind: AlertKind) {
        self.errors.push(Alert { kind, shape: None, why: None });
    }

    pub fn add_error_with_shape(&mut self, kind: AlertKind, shape: Shape) {
        self.errors.push(Alert {
            kind,
            shape: Some(shape),
            why: None,
        });
    }

    pub fn add_warning(&mut self, kind: AlertKind) {
        self.warnings.push(Alert { kind, shape: None, why: None });
    }

    pub fn add_warning_with_shape(&mut self, kind: AlertKind, shape: Shape) {
        self.warnings.push(Alert {
            kind,
            shape: Some(shape),
            why: None,
        });
    }

    /// A warning about shapes: `Add(compound, ..)` of all of them, as BOPAlgo hands them over.
    pub fn add_warning_with_shapes(&mut self, kind: AlertKind, shapes: &[&Shape]) {
        self.add_warning_with_shape(kind, together(shapes));
    }

    pub fn add_error_with_shapes(&mut self, kind: AlertKind, shapes: &[&Shape], why: String) {
        self.errors.push(Alert { kind, shape: Some(together(shapes)), why: Some(why) });
    }

    pub fn has_errors(&self) -> bool {
        !self.errors.is_empty()
    }

    pub fn has_warnings(&self) -> bool {
        !self.warnings.is_empty()
    }

    pub fn has_error(&self, kind: AlertKind) -> bool {
        self.errors.iter().any(|a| a.kind == kind)
    }

    pub fn has_warning(&self, kind: AlertKind) -> bool {
        self.warnings.iter().any(|a| a.kind == kind)
    }

    pub fn has_alert(&self, kind: AlertKind) -> bool {
        self.has_error(kind) || self.has_warning(kind)
    }

    pub fn errors(&self) -> &[Alert] {
        &self.errors
    }

    pub fn warnings(&self) -> &[Alert] {
        &self.warnings
    }

    pub fn merge(&mut self, other: &Report) {
        self.errors.extend(other.errors.iter().cloned());
        self.warnings.extend(other.warnings.iter().cloned());
    }
}
