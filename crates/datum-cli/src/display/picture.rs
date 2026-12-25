//! Pictures an agent can read: every part (or construction step) in ONE flat colour with a
//! plain name, and a legend that says what each colour is.
//!
//! The renderer draws a colour per FACE, so every pixel says which face it shows. The
//! palette is put on afterwards: the biggest things on the picture get the colours that are
//! told apart best, faces stay separated by thin black lines, and pixel counts are exact
//! even where a colour had to be used twice.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::draw_png::font_glyph;
use datum_core::geom::{GeometryError, GeometryResult};
use datum_render::pictures::{IdColored, Painter, RenderView};
use datum_view_proto::{BBox, CameraSpec, ColorBy, NamedView, NodeRole, Scene, SectionPlane};

use super::math::{cross, dot, norm};
use super::paint::{hex, Canvas, Rgb, BACKGROUND, LINE, NOTHING, PALETTE};
use super::protocol::{Legend, LegendEntry, LegendView, Missing, RenderSpec};
use super::query::{Exact, Solid};

/// How many different colours a picture has.
pub(crate) fn colors() -> usize {
    PALETTE.len()
}

/// Everything, when nothing is told apart by colour.
const NEUTRAL: Rgb = [200, 200, 200];
/// A finished picture.
pub(crate) struct Picture {
    pub canvas: Canvas,
    pub legend: Legend,
}

/// Draw the scene as `spec` asks.
pub(crate) fn render(exact: &mut Exact, spec: &RenderSpec) -> GeometryResult<Picture> {
    let (width, height) = (spec.width, spec.height);
    if width == 0 || height == 0 || width > 8192 || height > 8192 {
        return Err(GeometryError::new(
            "a picture is 1 to 8192 pixels wide and high",
        ));
    }
    let started = datum_core::profile::Stamp::now();
    let drawn = Drawn::new(exact, &spec.hidden, spec.section)?;
    let tiles = tiles(spec);
    // Which face each pixel of the whole picture shows; numbers past the faces are the cut
    // surfaces of `drawn.items`.
    let mut shown = vec![NOTHING; width as usize * height as usize];
    if !drawn.items.is_empty() {
        let mut painter = Painter::new()?;
        for t in &tiles {
            let view = camera(&exact.scene, &t.camera, drawn.bbox, t, spec)?;
            let pixels = drawn.faces_seen(&mut painter, exact, &view, t.width, t.height)?;
            for (row, line) in pixels.chunks(t.width as usize).enumerate() {
                let start = (t.y as usize + row) * width as usize + t.x as usize;
                shown[start..start + line.len()].copy_from_slice(line);
            }
        }
    }

    datum_core::ride_assembly::note("display: draw every view", started);

    let owner = owners(&exact.scene, &drawn, spec.color_by);
    let mut counts: BTreeMap<u32, u64> = BTreeMap::new();
    for face in shown.iter().filter(|f| **f != NOTHING) {
        *counts.entry(owner[*face as usize]).or_default() += 1;
    }
    let mut ranked: Vec<(u32, u64)> = counts.into_iter().collect();
    ranked.sort_by_key(|(node, pixels)| (std::cmp::Reverse(*pixels), *node));
    let color_of: BTreeMap<u32, usize> = (ranked.iter().enumerate())
        .map(|(i, (node, _))| (*node, i % PALETTE.len()))
        .collect();

    let mut canvas = Canvas::new(width, height);
    let mut pixels: BTreeMap<u32, u64> = BTreeMap::new();
    for t in &tiles {
        let owner_of = |face: u32| owner.get(face as usize).copied();
        let color = |node: u32| match spec.color_by {
            ColorBy::Plain => NEUTRAL,
            _ => PALETTE[color_of[&node]].1,
        };
        let area = [t.x, t.y, t.width, t.height].map(|v| v as usize);
        for (node, n) in canvas.faces(area, &shown, owner_of, color, |_| false) {
            *pixels.entry(node).or_default() += n;
        }
        label(&mut canvas, t);
    }

    let legend = legend(exact, spec, &tiles, &ranked, &color_of, &pixels);
    Ok(Picture { canvas, legend })
}

/// The solids to draw: the renderer takes whole shapes, so a solid is left out when every
/// face of it is hidden.
struct Drawn {
    items: Vec<Solid>,
    bbox: Option<BBox>,
}

impl Drawn {
    fn new(
        exact: &mut Exact,
        hidden: &[u32],
        section: Option<SectionPlane>,
    ) -> GeometryResult<Self> {
        let hidden: BTreeSet<u32> = hidden.iter().copied().collect();
        let mut items = Vec::new();
        for i in 0..exact.body_count() {
            items.extend(exact.solids_of(i)?);
        }
        let scene = &exact.scene;
        if !hidden.is_empty() {
            let gone: Vec<bool> = (0..scene.nodes.len() as u32)
                .map(|n| scene.path(n).iter().any(|p| hidden.contains(p)))
                .collect();
            let is_gone = |f: u32| gone[scene.faces[f as usize].node as usize];
            items.retain(|s| !s.faces.clone().all(is_gone));
        }
        let bbox = (items.iter())
            .flat_map(|s| &scene.faces[s.faces.start as usize..s.faces.end as usize])
            .map(|f| f.bbox)
            .reduce(BBox::joined);
        let bbox = match (bbox, section) {
            (Some(b), Some(plane)) => Some(kept(b, plane)),
            _ => bbox,
        };
        Ok(Drawn { items, bbox })
    }

    /// The face every pixel of one view shows.
    fn faces_seen(
        &self,
        painter: &mut Painter,
        exact: &mut Exact,
        view: &RenderView,
        w: u32,
        h: u32,
    ) -> GeometryResult<Vec<u32>> {
        let faces = exact.scene.faces.len() as u32;
        let known = faces + self.items.len() as u32;
        // Colour `n` stands for number `n - 1`; the background is white, far above any of them.
        if known >= 0x00ff_ffff {
            return Err(GeometryError::new("too many faces for one picture"));
        }
        let color = |n: u32| [(n >> 16) as u8, (n >> 8) as u8, n as u8];
        let number = |p: &[u8; 3]| {
            let n = u32::from(p[0]) << 16 | u32::from(p[1]) << 8 | u32::from(p[2]);
            if (1..=known).contains(&n) {
                n - 1
            } else {
                NOTHING
            }
        };
        let items: Vec<IdColored> = (self.items.iter())
            .map(|s| IdColored {
                shape: s.handle,
                colors: s.faces.clone().map(|f| color(f + 1)).collect(),
            })
            .collect();
        let rgb = painter.render_ids(&mut exact.backend, &items, view, w, h)?;
        let mut seen: Vec<u32> = rgb.as_chunks().0.iter().map(number).collect();
        if view.clip.is_some() {
            // Where the plane cuts through material no face is seen. Drawn with one colour
            // per solid, the cut surface tells whose material it is.
            let items: Vec<IdColored> = (self.items.iter().zip(faces + 1..))
                .map(|(s, n)| IdColored {
                    shape: s.handle,
                    colors: vec![color(n)],
                })
                .collect();
            let whose = painter.render_ids(&mut exact.backend, &items, view, w, h)?;
            for (face, p) in seen.iter_mut().zip(whose.as_chunks().0) {
                if *face == NOTHING {
                    *face = number(p);
                }
            }
        }
        Ok(seen)
    }
}

/// The node each face is coloured as, and after the faces each cut surface: that of the
/// whole part, because no single step made it.
fn owners(scene: &Scene, drawn: &Drawn, by: ColorBy) -> Vec<u32> {
    let parts: Vec<u32> = (0..scene.nodes.len() as u32)
        .map(|n| scene.part_of(n).unwrap_or(n))
        .collect();
    let part = |f: &datum_view_proto::Face| parts[f.node as usize];
    let faces = scene.faces.iter().map(|f| match by {
        ColorBy::Feature => f.node,
        ColorBy::Part | ColorBy::Plain => part(f),
    });
    let cuts = drawn
        .items
        .iter()
        .map(|s| scene.faces.get(s.faces.start as usize).map_or(0, part));
    faces.chain(cuts).collect()
}

fn legend(
    exact: &Exact,
    spec: &RenderSpec,
    tiles: &[Tile],
    ranked: &[(u32, u64)],
    color_of: &BTreeMap<u32, usize>,
    pixels: &BTreeMap<u32, u64>,
) -> Legend {
    let scene = &exact.scene;
    let path = |node: u32| -> Vec<String> {
        (scene.path(node).iter())
            .map(|i| scene.nodes[*i as usize].name.clone())
            .collect()
    };
    // From the part down: a big machine repeats these names by the hundred.
    let short = |node: u32| {
        let above = scene.part_of(node).map_or(0, |p| scene.path(p).len() - 1);
        path(node)[above..].join(" > ")
    };
    let plain = spec.color_by == ColorBy::Plain;
    let entries: Vec<LegendEntry> = (ranked.iter().filter(|_| !plain))
        .map(|(node, _)| {
            let n = &scene.nodes[*node as usize];
            let color = color_of[node];
            LegendEntry {
                color: PALETTE[color].0.to_string(),
                hex: hex(PALETTE[color].1),
                name: n.name.clone(),
                part: scene
                    .part_of(*node)
                    .map(|p| scene.nodes[p as usize].name.clone()),
                node: *node,
                path: path(*node),
                source: n.source.clone(),
                chain: n.chain.clone(),
                pixels: pixels.get(node).copied().unwrap_or(0),
                same_color_as: (ranked.iter())
                    .filter(|(other, _)| other != node && color_of[other] == color)
                    .map(|(other, _)| short(*other))
                    .collect(),
            }
        })
        .collect();
    let seen: BTreeSet<u32> = (ranked.iter())
        .map(|(n, _)| scene.part_of(*n).unwrap_or(*n))
        .collect();
    Legend {
        color_by: spec.color_by,
        background: hex(BACKGROUND),
        views: tiles
            .iter()
            .map(|t| LegendView {
                name: t.name.to_string(),
                x: t.x,
                y: t.y,
                width: t.width,
                height: t.height,
            })
            .collect(),
        ambiguous: entries.iter().any(|e| !e.same_color_as.is_empty()),
        not_visible: (scene.nodes.iter().zip(0u32..))
            .filter(|(n, i)| {
                let there = n.bbox.is_some() || exact.missing.contains(&Missing::Part(*i));
                n.role == NodeRole::Part && there && !seen.contains(i)
            })
            .map(|(n, _)| n.name.clone())
            .collect(),
        entries,
    }
}

/// One view's place in the picture.
struct Tile {
    name: &'static str,
    camera: CameraSpec,
    x: u32,
    y: u32,
    width: u32,
    height: u32,
}

/// The four views of `datum draw`, laid out as it does: the front view with the top view
/// above it and the right view beside it.
const SHEET: [NamedView; 4] = [
    NamedView::Top,
    NamedView::Iso,
    NamedView::Front,
    NamedView::Right,
];

fn tiles(spec: &RenderSpec) -> Vec<Tile> {
    let cameras: Vec<CameraSpec> = if spec.cameras.is_empty() {
        SHEET
            .iter()
            .map(|name| CameraSpec::Named {
                name: *name,
                fit: Vec::new(),
            })
            .collect()
    } else {
        spec.cameras.clone()
    };
    let columns = (1..).find(|c| c * c >= cameras.len()).unwrap_or(1);
    let rows = cameras.len().div_ceil(columns);
    let (width, height) = (
        (spec.width / columns as u32).max(1),
        (spec.height / rows as u32).max(1),
    );
    cameras
        .into_iter()
        .enumerate()
        .map(|(i, camera)| Tile {
            name: match &camera {
                CameraSpec::Named { name, .. } => view_name(*name),
                CameraSpec::Exact { .. } => "given",
            },
            camera,
            x: (i % columns) as u32 * width,
            y: (i / columns) as u32 * height,
            width,
            height,
        })
        .collect()
}

fn view_name(v: NamedView) -> &'static str {
    match v {
        NamedView::Iso => "iso",
        NamedView::Front => "front",
        NamedView::Back => "back",
        NamedView::Left => "left",
        NamedView::Right => "right",
        NamedView::Top => "top",
        NamedView::Bottom => "bottom",
    }
}

/// The direction a named view looks along, and its page-up.
fn look(v: NamedView) -> ([f64; 3], [f64; 3]) {
    let z = [0.0, 0.0, 1.0];
    match v {
        NamedView::Iso => ([-1.0, 1.0, -1.0], z),
        NamedView::Front => ([0.0, 1.0, 0.0], z),
        NamedView::Back => ([0.0, -1.0, 0.0], z),
        NamedView::Left => ([1.0, 0.0, 0.0], z),
        NamedView::Right => ([-1.0, 0.0, 0.0], z),
        NamedView::Top => ([0.0, 0.0, -1.0], [0.0, 1.0, 0.0]),
        NamedView::Bottom => ([0.0, 0.0, 1.0], [0.0, -1.0, 0.0]),
    }
}

/// The kernel's view for one tile. Pictures are always parallel projections, so lengths can
/// be compared across them; a perspective camera keeps its direction and framing.
fn camera(
    scene: &Scene,
    spec: &CameraSpec,
    all: Option<BBox>,
    tile: &Tile,
    render: &RenderSpec,
) -> GeometryResult<RenderView> {
    let aspect = f64::from(tile.width) / f64::from(tile.height);
    let (direction, up, frame) = match spec {
        CameraSpec::Exact { camera } => {
            let direction = std::array::from_fn(|i| camera.target[i] - camera.eye[i]);
            (direction, camera.up, Some((camera.target, camera.height)))
        }
        CameraSpec::Named { name, fit } => {
            let (direction, up) = look(*name);
            let mut wanted = None;
            for node in fit {
                let n = scene.nodes.get(*node as usize).ok_or_else(|| {
                    GeometryError::new(format!("the scene has no node {node} to frame"))
                })?;
                wanted = n
                    .bbox
                    .map(|b| wanted.map_or(b, |a| BBox::joined(a, b)))
                    .or(wanted);
            }
            let frame = wanted.or(all).map(|b| frame(b, direction, up, aspect));
            (direction, up, frame)
        }
    };
    Ok(RenderView {
        direction,
        up,
        frame,
        clip: render.section.map(|s| (s.normal, s.offset)),
        flat: true,
    })
}

/// The box of what is left of `b` after the cut, so the rest fills the picture. All of `b`
/// where the plane misses it.
fn kept(b: BBox, plane: SectionPlane) -> BBox {
    let corner = |i: usize| -> [f64; 3] {
        std::array::from_fn(|k| if i >> k & 1 == 0 { b.min[k] } else { b.max[k] })
    };
    let side = |p: [f64; 3]| dot(plane.normal, p) - plane.offset;
    let mut left: Vec<[f64; 3]> = (0..8).map(corner).filter(|p| side(*p) <= 0.0).collect();
    for i in 0..8 {
        for k in (0..3).filter(|k| i >> k & 1 == 0) {
            let (p, q) = (corner(i), corner(i | 1 << k));
            let (s, t) = (side(p), side(q));
            if s * t < 0.0 {
                left.push(std::array::from_fn(|n| p[n] + (q[n] - p[n]) * s / (s - t)));
            }
        }
    }
    (left.into_iter())
        .map(|p| BBox { min: p, max: p })
        .reduce(BBox::joined)
        .unwrap_or(b)
}

/// The centre of `b` and the height of a picture that shows all of it with a margin.
fn frame(b: BBox, direction: [f64; 3], up: [f64; 3], aspect: f64) -> ([f64; 3], f64) {
    let unit = |v: [f64; 3]| {
        let n = norm(v);
        v.map(|c| c / n)
    };
    let right = unit(cross(direction, up));
    let page_up = unit(cross(right, direction));
    let size: [f64; 3] = std::array::from_fn(|i| b.max[i] - b.min[i]);
    let extent = |axis: [f64; 3]| dot(size, axis.map(f64::abs));
    let height = extent(page_up).max(extent(right) / aspect).max(1e-3);
    let center = std::array::from_fn(|i| 0.5 * (b.min[i] + b.max[i]));
    (center, 1.1 * height)
}

/// Writes the view's name into its corner.
fn label(canvas: &mut Canvas, t: &Tile) {
    const SCALE: usize = 2;
    let (left, top) = (t.x as usize + 6, t.y as usize + 6);
    for (i, ch) in t.name.to_uppercase().chars().enumerate() {
        for (column, bits) in font_glyph(ch).iter().enumerate() {
            for row in (0..7).filter(|r| bits >> r & 1 == 1) {
                for d in 0..SCALE * SCALE {
                    let x = left + (i * 6 + column) * SCALE + d % SCALE;
                    let y = top + row * SCALE + d / SCALE;
                    if x < (t.x + t.width) as usize && y < (t.y + t.height) as usize {
                        canvas.put(x, y, LINE);
                    }
                }
            }
        }
    }
}
