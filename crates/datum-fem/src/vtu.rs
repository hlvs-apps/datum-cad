//! VTU (VTK XML unstructured grid) export of a [`Solution`] for ParaView,
//! via the `vtkio` crate.
//!
//! Cells are `QUADRATIC_TETRA` (VTK type 24; same node order as CalculiX
//! C3D10). Point arrays: `displacement` (mm, vector), `von_mises` (MPa),
//! `layer_normal_stress`, `layer_shear_stress`, `interlayer_stress` (MPa),
//! `safety_factor` (capped at 1e9 for display),
//! `excluded` (1 inside the fixture exclusion zone). Cell arrays: `zone`
//! (0 shell, 1 infill) and `shell_fraction` (0..=1).

use std::path::Path;

use vtkio::model::{
    Attribute, Attributes, ByteOrder, CellType, Cells, DataSet, UnstructuredGridPiece, Version,
    VertexNumbers, Vtk,
};

use crate::error::FemError;
use crate::solve::Solution;

/// Largest safety factor written (an unstressed node has an infinite one,
/// which VTK readers do not display well).
pub const VTU_SAFETY_FACTOR_CAP: f64 = 1e9;

/// Write `solution`'s mesh and fields to `path` (must end in `.vtu`).
pub fn write_vtu(solution: &Solution, path: &Path) -> Result<(), FemError> {
    if path.extension().and_then(|e| e.to_str()) != Some("vtu") {
        return Err(FemError::Export {
            detail: format!("{} does not end in .vtu", path.display()),
        });
    }
    let f = &solution.field;
    let points: Vec<f64> = f
        .mesh
        .nodes
        .iter()
        .flat_map(|p| p.iter().copied())
        .collect();
    let connectivity: Vec<u64> = f
        .mesh
        .elements
        .iter()
        .flat_map(|el| el.iter().map(|&n| n as u64))
        .collect();
    let offsets: Vec<u64> = (1..=f.mesh.elements.len() as u64).map(|i| i * 10).collect();
    let displacement: Vec<f64> = f
        .displacement
        .iter()
        .flat_map(|u| u.iter().copied())
        .collect();
    let sf: Vec<f64> = f
        .safety_factor
        .iter()
        .map(|s| s.min(VTU_SAFETY_FACTOR_CAP))
        .collect();
    let layer: Vec<f64> = f
        .layer_normal
        .iter()
        .map(|s| if s.is_finite() { *s } else { 0.0 })
        .collect();
    let excluded: Vec<u8> = f.excluded.iter().map(|&x| u8::from(x)).collect();
    let zone: Vec<u8> = f.zones.iter().map(|z| z.index() as u8).collect();
    let shell_fraction: Vec<f64> = f
        .shell_level
        .iter()
        .map(|&k| crate::material::level_fraction(k))
        .collect();
    let vtk = Vtk {
        version: Version::new_xml(1, 0),
        title: String::from("datum-fem"),
        byte_order: ByteOrder::LittleEndian,
        file_path: None,
        data: DataSet::inline(UnstructuredGridPiece {
            points: points.into(),
            cells: Cells {
                cell_verts: VertexNumbers::XML {
                    connectivity,
                    offsets,
                },
                types: vec![CellType::QuadraticTetra; f.mesh.elements.len()],
            },
            data: Attributes {
                point: vec![
                    Attribute::vectors("displacement").with_data(displacement),
                    Attribute::scalars("von_mises", 1).with_data(f.von_mises.clone()),
                    Attribute::scalars("layer_normal_stress", 1).with_data(layer),
                    Attribute::scalars("layer_shear_stress", 1).with_data(f.layer_shear.clone()),
                    Attribute::scalars("interlayer_stress", 1).with_data(f.interlayer.clone()),
                    Attribute::scalars("safety_factor", 1).with_data(sf),
                    Attribute::scalars("excluded", 1).with_data(excluded),
                ],
                cell: vec![
                    Attribute::scalars("zone", 1).with_data(zone),
                    Attribute::scalars("shell_fraction", 1).with_data(shell_fraction),
                ],
            },
        }),
    };
    vtk.export(path).map_err(|e| FemError::Export {
        detail: format!("{}: {e}", path.display()),
    })
}
