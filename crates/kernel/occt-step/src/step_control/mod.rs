// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPControl`: from a file to its products and back.
//!
//! Left out: `STEPControl_Controller` and the registration of file formats (`XSControl_Controller`, `DE_Provider`).

mod actor_read;
mod actor_write;
mod other_side;
mod reader;
mod writer;

pub use actor_read::ActorRead;
pub use actor_write::ActorWrite;
pub use reader::Reader;
pub use writer::Writer;

use std::sync::Arc;

use crate::destep::Parameters;
use crate::interface::Graph;
use crate::step_data::StepModel;
use crate::transfer::{FinderProcess, TransientProcess};

/// `XSControl_WorkSession`: the model of a file and what became of its entities, or of the shapes that go into it.
#[derive(Default)]
pub struct WorkSession {
    pub model: StepModel,
    /// `TransferReader()->TransientProcess()`. Its graph is the graph of the model (`Graph()`).
    pub tp: TransientProcess,
    /// `TransferWriter()->FinderProcess()`.
    pub fp: FinderProcess,
    /// `LoadedFile`: the path of the file.
    pub loaded_file: String,
}

/// `IFSelect_ReturnStatus`. An exception and what cannot be read or written is an `Err`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ReturnStatus {
    /// Nothing was to be done.
    #[default]
    Void,
    Done,
    /// The input is wrong.
    Error,
    /// It could not be done.
    Fail,
}

impl WorkSession {
    pub fn new(parameters: Parameters) -> Self {
        Self::of_model(StepModel::new(parameters))
    }

    /// `SetModel` with `InitTransferReader`: nothing of the model is translated yet.
    pub fn of_model(model: StepModel) -> Self {
        let tp = TransientProcess::new(&model);
        Self { model, tp, ..Self::default() }
    }

    /// `ComputeGraph(true)`: to be called when entities came in or changed.
    pub fn compute_graph(&mut self) {
        self.tp.graph = Arc::new(Graph::new(&self.model));
    }
}
