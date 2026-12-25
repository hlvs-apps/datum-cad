// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeProcess: runs operators that heal or convert a shape one after the other, with parameters from resources.

mod context;
mod operators;

pub use context::{Resources, ShapeContext};
use occt_topo::Shape;

/// ShapeProcess::Operation, in the order in which they run.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Operation {
    DirectFaces,
    SameParameter,
    SetTolerance,
    SplitAngle,
    BSplineRestriction,
    ElementaryToRevolution,
    SweptToElementary,
    SurfaceToBSpline,
    ToBezier,
    SplitContinuity,
    SplitClosedFaces,
    FixWireGaps,
    FixFaceSize,
    DropSmallSolids,
    DropSmallEdges,
    FixShape,
    SplitClosedEdges,
    SplitCommonVertex,
}

impl Operation {
    pub const ALL: [Operation; 18] = [
        Operation::DirectFaces,
        Operation::SameParameter,
        Operation::SetTolerance,
        Operation::SplitAngle,
        Operation::BSplineRestriction,
        Operation::ElementaryToRevolution,
        Operation::SweptToElementary,
        Operation::SurfaceToBSpline,
        Operation::ToBezier,
        Operation::SplitContinuity,
        Operation::SplitClosedFaces,
        Operation::FixWireGaps,
        Operation::FixFaceSize,
        Operation::DropSmallSolids,
        Operation::DropSmallEdges,
        Operation::FixShape,
        Operation::SplitClosedEdges,
        Operation::SplitCommonVertex,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Operation::DirectFaces => "DirectFaces",
            Operation::SameParameter => "SameParameter",
            Operation::SetTolerance => "SetTolerance",
            Operation::SplitAngle => "SplitAngle",
            Operation::BSplineRestriction => "BSplineRestriction",
            Operation::ElementaryToRevolution => "ElementaryToRevolution",
            Operation::SweptToElementary => "SweptToElementary",
            Operation::SurfaceToBSpline => "SurfaceToBSpline",
            Operation::ToBezier => "ToBezier",
            Operation::SplitContinuity => "SplitContinuity",
            Operation::SplitClosedFaces => "SplitClosedFaces",
            Operation::FixWireGaps => "FixWireGaps",
            Operation::FixFaceSize => "FixFaceSize",
            Operation::DropSmallSolids => "DropSmallSolids",
            Operation::DropSmallEdges => "DropSmallEdges",
            Operation::FixShape => "FixShape",
            Operation::SplitClosedEdges => "SplitClosedEdges",
            Operation::SplitCommonVertex => "SplitCommonVertex",
        }
    }

    /// ToOperationFlag.
    pub fn from_name(name: &str) -> Option<Operation> {
        Self::ALL.into_iter().find(|o| o.name() == name)
    }
}

/// The parameters of an operator stand below its name. One that fails is passed over, and the context keeps its error.
fn run(ctx: &mut ShapeContext, op: Operation) -> bool {
    ctx.set_scope(op.name());
    let r = operators::perform(op, ctx);
    ctx.unset_scope();
    r.unwrap_or_else(|e| {
        ctx.failed.push((op, e));
        false
    })
}

/// Perform with a set of operations. True when at least one of them did its work.
pub fn perform(ctx: &mut ShapeContext, operations: &[Operation]) -> bool {
    let mut done = false;
    for op in Operation::ALL {
        if operations.contains(&op) {
            done |= run(ctx, op);
        }
    }
    done
}

/// Perform with a sequence that the resources define as `<sequence>.exec.op`; the parameters stand below its name.
/// Names that no operator has are passed over.
pub fn perform_sequence(ctx: &mut ShapeContext, sequence: &str) -> bool {
    ctx.set_scope(sequence);
    let names = ctx.string("exec.op").unwrap_or_default().to_string();
    let mut done = false;
    for op in names.split([' ', '\t', ',', ';']).filter_map(Operation::from_name) {
        done |= run(ctx, op);
    }
    ctx.unset_scope();
    done
}

/// ShapeProcessAPI_ApplySequence: a sequence for one shape after the other.
pub struct ApplySequence {
    pub context: ShapeContext,
    sequence: String,
}

impl ApplySequence {
    pub fn new(resources: Resources, sequence: &str) -> Self {
        let mut context = ShapeContext::new(&Shape::default());
        context.resources = resources;
        ApplySequence { context, sequence: sequence.to_string() }
    }

    /// PrepareShape.
    pub fn prepare_shape(&mut self, s: &Shape) -> Shape {
        if s.is_null() {
            return s.clone();
        }
        self.context.init(s);
        perform_sequence(&mut self.context, &self.sequence);
        self.context.result().clone()
    }
}
