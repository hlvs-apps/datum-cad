//! Pictures an agent can read: every part (or construction step) in ONE flat colour with a
//! plain name, and a legend that says what each colour is.
//!
//! The renderer draws a colour per FACE, so every pixel says which face it shows. The
//! palette is put on afterwards: the biggest things on the picture get the colours that are
//! told apart best, faces stay separated by thin black lines, and pixel counts are exact
//! even where a colour had to be used twice.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::draw_png::font_glyph;
use datum_core::geom::display::{IdColored, RenderView};
use datum_core::geom::{GeometryBackend, GeometryError, GeometryResult};
use datum_view_proto::{BBox, CameraSpec, ColorBy, NamedView, NodeRole, Scene, SectionPlane};

use super::protocol::{Legend, LegendEntry, LegendView, RenderSpec};
use super::query::{cross, dot, norm, Exact, Solid};
use super::tree::joined;

type Rgb = [u8; 3];

/// Colours with the names people and vision models give them, the easiest to tell apart
/// first. White is the background and black the lines, so neither is here.
const PALETTE: [(&str, Rgb); 14] = [
    ("red", [224, 32, 32]),
    ("blue", [32, 80, 232]),
    ("green", [32, 152, 48]),
    ("yellow", [252, 220, 32]),
    ("orange", [252, 128, 16]),
    ("purple", [120, 40, 176]),
    ("cyan", [64, 208, 236]),
    ("pink", [252, 160, 200]),
    ("brown", [128, 76, 32]),
    ("magenta", [236, 32, 200]),
    ("lime", [168, 236, 48]),
    ("navy", [16, 24, 104]),
    ("teal", [0, 124, 124]),
    ("gray", [144, 144, 144]),
];

/// How many different colours a picture has.
pub(crate) fn colors() -> usize {
    PALETTE.len()
}

const BACKGROUND: Rgb = [255, 255, 255];
const LINE: Rgb = [0, 0, 0];
/// Everything, when nothing is told apart by colour.
const NEUTRAL: Rgb = [200, 200, 200];
/// Lines between the faces of one thing keep this distance, pixels.
const LINE_GAP: usize = 6;
/// A pixel that shows no face.
const NOTHING: u32 = u32::MAX;

/// A finished picture.
pub(crate) struct Picture {
    pub width: u32,
    pub height: u32,
    pub rgb: Vec<u8>,
    pub legend: Legend,
}

impl Picture {
    pub(crate) fn png(&self) -> std::io::Result<Vec<u8>> {
        png(self.width, self.height, &self.rgb)
    }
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
        for t in &tiles {
            let view = camera(&exact.scene, &t.camera, drawn.bbox, t, spec)?;
            let pixels = drawn.faces_seen(exact, &view, t.width, t.height)?;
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

    let mut rgb = vec![255u8; shown.len() * 3];
    let mut put = |x: usize, y: usize, c: Rgb| {
        let i = (y * width as usize + x) * 3;
        if let Some(p) = rgb.get_mut(i..i + 3) {
            p.copy_from_slice(&c);
        }
    };
    let face_at = |x: usize, y: usize| shown[y * width as usize + x];
    let owner_of = |face: u32| owner.get(face as usize).copied();
    let mut pixels: BTreeMap<u32, u64> = BTreeMap::new();
    for t in &tiles {
        let (right, bottom) = ((t.x + t.width) as usize, (t.y + t.height) as usize);
        // Where the last line inside a part was drawn, per column and in this row.
        let mut above = vec![0; t.width as usize];
        for y in t.y as usize..bottom {
            let mut before = 0;
            for x in t.x as usize..right {
                let face = face_at(x, y);
                let next = [
                    (x + 1 < right).then(|| face_at(x + 1, y)),
                    (y + 1 < bottom).then(|| face_at(x, y + 1)),
                ];
                let between = |i: usize| next[i].is_some_and(|n| n != face);
                let outline = (next.into_iter().flatten()).any(|n| owner_of(n) != owner_of(face));
                let column = &mut above[x - t.x as usize];
                // A tooth flank of fifty facets would be black with a line at each.
                let inner_x = between(0) && x >= before + LINE_GAP;
                let inner_y = between(1) && y >= *column + LINE_GAP;
                if inner_x {
                    before = x;
                }
                if inner_y {
                    *column = y;
                }
                if outline || inner_x || inner_y {
                    put(x, y, LINE);
                } else if let Some(node) = owner_of(face) {
                    *pixels.entry(node).or_default() += 1;
                    let plain = spec.color_by == ColorBy::Plain;
                    put(
                        x,
                        y,
                        if plain {
                            NEUTRAL
                        } else {
                            PALETTE[color_of[&node]].1
                        },
                    );
                }
            }
        }
        label(&mut put, t);
    }

    let legend = legend(&exact.scene, spec, &tiles, &ranked, &color_of, &pixels);
    Ok(Picture {
        width,
        height,
        rgb,
        legend,
    })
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
            .reduce(joined);
        let bbox = match (bbox, section) {
            (Some(b), Some(plane)) => Some(kept(b, plane)),
            _ => bbox,
        };
        Ok(Drawn { items, bbox })
    }

    /// The face every pixel of one view shows.
    fn faces_seen(
        &self,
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
        let rgb = exact.backend.render_ids(&items, view, w, h)?;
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
            let whose = exact.backend.render_ids(&items, view, w, h)?;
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
    scene: &Scene,
    spec: &RenderSpec,
    tiles: &[Tile],
    ranked: &[(u32, u64)],
    color_of: &BTreeMap<u32, usize>,
    pixels: &BTreeMap<u32, u64>,
) -> Legend {
    let hex = |c: Rgb| format!("#{:02x}{:02x}{:02x}", c[0], c[1], c[2]);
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
            .filter(|(n, i)| n.role == NodeRole::Part && n.bbox.is_some() && !seen.contains(i))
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
                    .map(|b| wanted.map_or(b, |a| joined(a, b)))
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
        .reduce(joined)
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
fn label(put: &mut impl FnMut(usize, usize, Rgb), t: &Tile) {
    const SCALE: usize = 2;
    let (left, top) = (t.x as usize + 6, t.y as usize + 6);
    for (i, ch) in t.name.to_uppercase().chars().enumerate() {
        for (column, bits) in font_glyph(ch).iter().enumerate() {
            for row in (0..7).filter(|r| bits >> r & 1 == 1) {
                for d in 0..SCALE * SCALE {
                    let x = left + (i * 6 + column) * SCALE + d % SCALE;
                    let y = top + row * SCALE + d / SCALE;
                    if x < (t.x + t.width) as usize && y < (t.y + t.height) as usize {
                        put(x, y, LINE);
                    }
                }
            }
        }
    }
}

/// An RGB image as a compressed PNG. The encoder in `datum_core::draw_png` stores pixels as
/// they are, 6 MB for such a picture; an agent receives this one as text.
fn png(width: u32, height: u32, rgb: &[u8]) -> std::io::Result<Vec<u8>> {
    use std::io::Write;
    fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
        out.extend_from_slice(&(data.len() as u32).to_be_bytes());
        let body = out.len();
        out.extend_from_slice(kind);
        out.extend_from_slice(data);
        let mut crc = flate2::Crc::new();
        crc.update(&out[body..]);
        out.extend_from_slice(&crc.sum().to_be_bytes());
    }
    let mut pixels = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
    for row in rgb.chunks_exact(width as usize * 3) {
        pixels.write_all(&[0])?;
        pixels.write_all(row)?;
    }
    let mut head = Vec::new();
    head.extend_from_slice(&width.to_be_bytes());
    head.extend_from_slice(&height.to_be_bytes());
    // 8 bits per channel, RGB, and the only compression, filter and interlace there is.
    head.extend_from_slice(&[8, 2, 0, 0, 0]);
    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    chunk(&mut out, b"IHDR", &head);
    chunk(&mut out, b"IDAT", &pixels.finish()?);
    chunk(&mut out, b"IEND", &[]);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// CIE L*a*b* of an sRGB colour, where distance is how different two colours look.
    fn lab(c: Rgb) -> [f64; 3] {
        let [r, g, b] = c.map(|v| {
            let v = f64::from(v) / 255.0;
            if v <= 0.04045 {
                v / 12.92
            } else {
                ((v + 0.055) / 1.055).powf(2.4)
            }
        });
        let f = |t: f64| {
            if t > 0.008856 {
                t.cbrt()
            } else {
                7.787 * t + 16.0 / 116.0
            }
        };
        let x = f((0.4124 * r + 0.3576 * g + 0.1805 * b) / 0.95047);
        let y = f(0.2126 * r + 0.7152 * g + 0.0722 * b);
        let z = f((0.0193 * r + 0.1192 * g + 0.9505 * b) / 1.08883);
        [116.0 * y - 16.0, 500.0 * (x - y), 200.0 * (y - z)]
    }

    #[test]
    fn every_two_colours_look_different() {
        let mut all = PALETTE.to_vec();
        all.extend([("white", BACKGROUND), ("black", LINE)]);
        for (i, (a, ca)) in all.iter().enumerate() {
            for (b, cb) in &all[i + 1..] {
                let (p, q) = (lab(*ca), lab(*cb));
                let d = norm(std::array::from_fn(|k| p[k] - q[k]));
                assert!(d > 25.0, "{a} and {b} are only {d:.0} apart");
            }
        }
    }
}
