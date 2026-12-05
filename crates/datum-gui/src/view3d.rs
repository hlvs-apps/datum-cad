//! The live 3D viewport. Renders the mesh with the z-buffer rasterizer ([`crate::raster`])
//! into an egui texture — gap-free, unlike a painter's-algorithm triangle sort — and
//! paints it. Orbit/zoom input is handled by the caller (`app`), which passes the camera
//! and a `dirty` flag so a still view doesn't re-rasterize every frame.

use crate::raster::{drag_divisor, render_mesh, Camera};
use datum_core::geom::TriMesh;
use egui::{Color32, ColorImage, Rect, TextureHandle, TextureOptions, Ui};

/// Render (when `dirty` or the size/texture changed) and paint the mesh into `rect`.
///
/// While `interacting` (the view is being actively orbited/zoomed) the mesh is
/// rasterized at a reduced `w/d × h/d` resolution and the `LINEAR` texture
/// bilinear-upscales to `rect`; on release the caller sets `dirty` so exactly one
/// full-res re-raster lands.
pub fn show(
    ui: &Ui,
    rect: Rect,
    mesh: &TriMesh,
    cam: &Camera,
    tex: &mut Option<TextureHandle>,
    dirty: bool,
    interacting: bool,
) {
    let w = (rect.width() as u32).max(16);
    let h = (rect.height() as u32).max(16);
    // Drag tier: render smaller while interacting, full-res otherwise.
    let (tw, th) = if interacting {
        let d = drag_divisor(w, h);
        ((w / d).max(1), (h / d).max(1))
    } else {
        (w, h)
    };
    // Re-render on an explicit `dirty` OR whenever the target size changed — so
    // switching between the drag tier and full-res forces exactly one re-raster.
    let need = dirty
        || tex
            .as_ref()
            .is_none_or(|t| t.size() != [tw as usize, th as usize]);
    if need {
        let img = render_mesh(mesh, cam, tw, th);
        let color = ColorImage::from_rgb([tw as usize, th as usize], &img.rgb);
        *tex = Some(
            ui.ctx()
                .load_texture("datum-view3d", color, TextureOptions::LINEAR),
        );
    }
    if let Some(t) = tex {
        ui.painter().image(
            t.id(),
            rect,
            Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
            Color32::WHITE,
        );
    }
}
