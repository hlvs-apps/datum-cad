// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_FaceDiscret (ModelingAlgorithms/TKMesh/BRepMesh): meshes all faces of a model.

use crate::data::{EdgeData, ModelData, Parameters, STATUS_FAILURE, STATUS_REUSED};
use crate::mesh_algo::MeshAlgo;

/// BRepMesh_FaceDiscret::performInternal. A face reads the shared edges and what it gives is stored afterwards, in the order
/// of the faces, so the faces can be meshed at the same time with the same result.
pub fn discretize_faces(model: &mut ModelData, params: &Parameters) -> bool {
    let ModelData { faces, edges, .. } = model;
    let shared: &[EdgeData] = edges;
    let found = occt_parallel::map_mut(params.in_parallel, true, faces, &mut (), || (), |_, i, face| {
        if face.is_set(STATUS_FAILURE | STATUS_REUSED) {
            return None;
        }
        let Some(surface) = face.surface.as_ref() else {
            face.set_status(STATUS_FAILURE);
            return None;
        };
        Some(MeshAlgo::get_algo(surface.get_type(), params).perform(face, i, shared, params))
    });
    for (face, meshed) in faces.iter_mut().zip(found) {
        if let Some(meshed) = meshed {
            meshed.store(face, edges);
        }
    }
    true
}
