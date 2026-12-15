//! The colours of parts and construction steps. No GPU code here, so the app can use it for
//! its swatches.

use std::collections::BTreeMap;

use datum_view_proto::{ColorBy, NodeRole, Scene};

/// The one colour of [`ColorBy::Plain`].
pub const PLAIN: [u8; 3] = [178, 186, 196];

/// The `index`-th colour. The first is a near-neutral steel, since most scenes have one
/// part; from there on the hue steps by the golden angle, so any run of neighbours is well
/// apart, and the lightness alternates to keep hues apart that come close later.
///
/// All are muted: the saturated blue of the selection and the orange of the agent's marks
/// stay readable on every one of them.
pub fn palette_color(index: usize) -> [u8; 3] {
    if index == 0 {
        return [166, 184, 203];
    }
    let i = index - 1;
    let lightness = [0.79, 0.66, 0.725][i % 3];
    let chroma = [0.092, 0.098, 0.088][i % 3];
    let hue = (74.0 + i as f64 * 137.507_764).rem_euclid(360.0);
    oklch(lightness, chroma, hue)
}

/// What the view paints each node in, by node index: the colour of a swatch next to it.
///
/// - [`ColorBy::Part`]: a colour per part, counted in node order. Parts with the same name
///   are the same design placed several times and share one. Steps inside a part have the
///   part's colour.
/// - [`ColorBy::Feature`]: a colour per construction step that made a face. Steps from the
///   same place in the source (the copies of a bore in a pattern) share one. A step none of
///   whose own faces are left has nothing to colour and gets [`PLAIN`].
pub fn node_colors(scene: &Scene, color_by: ColorBy) -> Vec<[u8; 3]> {
    let nodes = &scene.nodes;
    match color_by {
        ColorBy::Plain => vec![PLAIN; nodes.len()],
        ColorBy::Part => {
            let mut seen: BTreeMap<&str, [u8; 3]> = BTreeMap::new();
            let mut out: Vec<[u8; 3]> = Vec::with_capacity(nodes.len());
            for (i, n) in nodes.iter().enumerate() {
                let above = n
                    .parent
                    .and_then(|p| out.get(p as usize).copied().filter(|_| (p as usize) < i));
                let c = if n.role == NodeRole::Part {
                    let next = palette_color(seen.len());
                    *seen.entry(&n.name).or_insert(next)
                } else {
                    above.unwrap_or(PLAIN)
                };
                out.push(c);
            }
            out
        }
        ColorBy::Feature => {
            type Key<'a> = (&'a str, &'a str, Option<(&'a str, u32, u32)>);
            let mut seen: BTreeMap<Key<'_>, [u8; 3]> = BTreeMap::new();
            let mut colored = vec![false; nodes.len()];
            for f in &scene.faces {
                if let Some(c) = colored.get_mut(f.node as usize) {
                    *c = true;
                }
            }
            nodes
                .iter()
                .zip(colored)
                .map(|(n, colored)| {
                    if !colored {
                        return PLAIN;
                    }
                    let at = n.source.as_ref().map(|s| (&*s.file, s.line, s.column));
                    let next = palette_color(seen.len());
                    *seen.entry((&n.name, &n.kind, at)).or_insert(next)
                })
                .collect()
        }
    }
}

/// OKLCH to sRGB; out-of-gamut values are clipped.
fn oklch(l: f64, c: f64, hue_deg: f64) -> [u8; 3] {
    let (s, co) = hue_deg.to_radians().sin_cos();
    let (a, b) = (c * co, c * s);
    let l_ = (l + 0.396_337_777_4 * a + 0.215_803_757_3 * b).powi(3);
    let m_ = (l - 0.105_561_345_8 * a - 0.063_854_172_8 * b).powi(3);
    let s_ = (l - 0.089_484_177_5 * a - 1.291_485_548 * b).powi(3);
    [
        4.076_741_662_1 * l_ - 3.307_711_591_3 * m_ + 0.230_969_929_2 * s_,
        -1.268_438_004_6 * l_ + 2.609_757_401_1 * m_ - 0.341_319_396_5 * s_,
        -0.004_196_086_3 * l_ - 0.703_418_614_7 * m_ + 1.707_614_701 * s_,
    ]
    .map(|x| {
        let g = if x <= 0.003_130_8 {
            12.92 * x
        } else {
            1.055 * x.powf(1.0 / 2.4) - 0.055
        };
        (g.clamp(0.0, 1.0) * 255.0).round() as u8
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_view_proto::{BBox, Face, Node, SourceRef, Surface};

    /// Distance in OKLab; about 0.02 is just noticeable side by side.
    fn apart(a: [u8; 3], b: [u8; 3]) -> f64 {
        let lab = |c: [u8; 3]| {
            let [r, g, b] = c.map(|x| {
                let x = f64::from(x) / 255.0;
                if x <= 0.040_45 {
                    x / 12.92
                } else {
                    ((x + 0.055) / 1.055).powf(2.4)
                }
            });
            let l = (0.412_221_470_8 * r + 0.536_332_536_3 * g + 0.051_445_994_7 * b).cbrt();
            let m = (0.211_903_498_2 * r + 0.680_699_545_1 * g + 0.107_396_956_6 * b).cbrt();
            let s = (0.088_302_461_9 * r + 0.281_718_837_6 * g + 0.629_978_700_5 * b).cbrt();
            [
                0.210_454_255_3 * l + 0.793_617_785 * m - 0.004_072_046_8 * s,
                1.977_998_495_1 * l - 2.428_592_205 * m + 0.450_593_709_9 * s,
                0.025_904_037_1 * l + 0.782_771_766_2 * m - 0.808_675_766 * s,
            ]
        };
        let (a, b) = (lab(a), lab(b));
        (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
    }

    #[test]
    fn the_palette_keeps_neighbours_far_apart_and_the_first_sixteen_distinct() {
        for i in 0..200 {
            for d in 1..=2 {
                let x = apart(palette_color(i), palette_color(i + d));
                assert!(x > 0.08, "{i} and {}: {x:.3}", i + d);
            }
        }
        for i in 0..16 {
            for j in 0..i {
                let x = apart(palette_color(i), palette_color(j));
                assert!(x > 0.035, "{i} and {j}: {x:.3}");
            }
        }
    }

    fn node(parent: Option<u32>, role: NodeRole, name: &str, line: u32) -> Node {
        Node {
            parent,
            role,
            name: name.into(),
            kind: "cut".into(),
            source: Some(SourceRef {
                file: "a.datum".into(),
                line,
                ..Default::default()
            }),
            chain: vec![],
            copy: None,
            bbox: None,
        }
    }

    #[test]
    fn placed_copies_share_a_colour_and_different_parts_do_not() {
        let face = |node| Face {
            node,
            exact: true,
            surface: Surface::Other { name: "".into() },
            area: 1.0,
            centroid: [0.0; 3],
            bbox: BBox {
                min: [0.0; 3],
                max: [0.0; 3],
            },
        };
        let scene = Scene {
            faces: vec![face(1), face(2), face(3), face(4), face(5)],
            nodes: vec![
                node(None, NodeRole::Group, "machine", 1),
                node(Some(0), NodeRole::Part, "leg", 2),
                node(Some(1), NodeRole::Feature, "bore", 3),
                node(Some(0), NodeRole::Part, "plate", 4),
                node(Some(0), NodeRole::Part, "leg", 2),
                node(Some(4), NodeRole::Feature, "bore", 3),
            ],
            ..Default::default()
        };
        let part = node_colors(&scene, ColorBy::Part);
        assert_eq!(part[1], part[4]);
        assert_ne!(part[1], part[3]);
        assert_eq!(part[2], part[1], "a step has its part's colour");

        let step = node_colors(&scene, ColorBy::Feature);
        assert_eq!(step[2], step[5], "copies of one bore");
        assert_ne!(step[1], step[2]);
        assert_eq!(step[0], PLAIN, "made no face of its own");
        assert_eq!(step[1], palette_color(0), "so it takes no colour away");
    }
}
