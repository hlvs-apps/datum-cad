// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeTessellatedItem`: the triangulations of faces.

use super::Tool;
use crate::entities::step_shape::ConnectedFaceSet;
use crate::entities::step_visual as sv;
use crate::entities::{Grid, Handle, Ref, ToAny};
use crate::error::{OrNull, Result};
use crate::geom_to_step::item;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_gp::Dir;
use occt_topo::brep::tool as bt;
use occt_topo::poly::Triangulation;
use occt_topo::{topods, Explorer, Face, ShapeEnum, Shell};

fn tessellated_item() -> sv::TessellatedItem {
    sv::TessellatedItem { base: item() }
}

/// `TopoDSToStep_MakeTessellatedItem::Init(TopoDS_Face)`. The nodes are written as they stand in the triangulation, whatever
/// the location of the face is, as in OCCT. `None`: the face has no triangulation.
pub fn make_tessellated_face(
    model: &mut StepModel,
    face: &Face,
    tool: &Tool,
    fp: &mut FinderProcess,
    prefer_surface_set: bool,
    factors: &StepFactors,
) -> Result<Handle<sv::TessellatedItem>> {
    let Some(mesh) = bt::triangulation(face).0 else {
        fp.add_warning(face, " Face not mapped to TessellatedItem");
        return Ok(None);
    };
    let parts = init_triangulation(model, mesh.read().clone(), factors)?;
    let pnmax = parts.pnindex.len() as i32;
    let link = tool.find(model, face);
    if link.is_none() && prefer_surface_set {
        let entity = model.make(sv::TriangulatedSurfaceSet {
            base: sv::TessellatedSurfaceSet {
                base: tessellated_item(),
                coordinates: Some(parts.coordinates),
                pnmax,
                normals: parts.normals,
            },
            pnindex: parts.pnindex,
            triangles: parts.triangles,
        });
        return Ok(Some(entity.into()));
    }
    let entity = model.make(sv::TriangulatedFace {
        base: sv::TessellatedFace {
            base: sv::TessellatedStructuredItem { base: tessellated_item() },
            coordinates: Some(parts.coordinates),
            pnmax,
            normals: parts.normals,
            geometric_link: sv::FaceOrSurface(link.to_any()),
        },
        pnindex: parts.pnindex,
        triangles: parts.triangles,
    });
    Ok(Some(entity.into()))
}

/// `TopoDSToStep_MakeTessellatedItem::Init(TopoDS_Shell)`. `None`: no face has a triangulation.
pub fn make_tessellated_shell(
    model: &mut StepModel,
    shell: &Shell,
    tool: &Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<Handle<sv::TessellatedItem>> {
    let mut items = Vec::new();
    for face in Explorer::find(shell, ShapeEnum::Face) {
        if let Some(made) = make_tessellated_face(model, &topods::face(&face)?, tool, fp, false, factors)? {
            items.push(model.cast::<sv::TessellatedStructuredItem>(made));
        }
    }
    if items.is_empty() {
        return Ok(None);
    }
    let topological_link = model.cast::<ConnectedFaceSet>(tool.find(model, shell));
    Ok(Some(model.make(sv::TessellatedShell { base: tessellated_item(), items, topological_link }).into()))
}

struct Parts {
    coordinates: Ref<sv::CoordinatesList>,
    normals: Grid<f64>,
    pnindex: Vec<i32>,
    triangles: Grid<i32>,
}

/// `InitTriangulation`. Missing normals are computed. OCCT stores them in the triangulation of the shape, here it stays as
/// it is.
fn init_triangulation(model: &mut StepModel, mut mesh: Triangulation, factors: &StepFactors) -> Result<Parts> {
    let factor = factors.length_factor;
    let points = mesh.nodes.iter().map(|p| [p.x() / factor, p.y() / factor, p.z() / factor]).collect();
    if !mesh.has_normals() {
        mesh.compute_normals()?;
    }
    let mut normals = Vec::with_capacity(3 * mesh.nb_nodes());
    for i in 1..=mesh.nb_nodes() {
        let [x, y, z] = mesh.normal(i).or_null("a normal of a triangulation")?;
        let d = Dir::new(x.into(), y.into(), z.into())?;
        normals.extend([d.x(), d.y(), d.z()]);
    }
    Ok(Parts {
        coordinates: model.make(sv::CoordinatesList { base: tessellated_item(), points }),
        normals: Grid::new(3, normals),
        pnindex: (1..=mesh.nb_nodes() as i32).collect(),
        triangles: Grid::new(3, mesh.triangles.iter().flatten().map(|&n| n as i32).collect()),
    })
}
