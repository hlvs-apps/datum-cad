//! The colours of parts and steps. One place, so the swatch in the tree is the colour in the
//! 3D view.

use datum_view_proto::{ColorBy, NodeRole, Scene};

/// Distinct at a glance, readable on dark and on light ground.
const PARTS: [[u8; 3]; 12] = [
    [92, 139, 196],
    [217, 142, 74],
    [98, 168, 112],
    [186, 105, 158],
    [201, 178, 82],
    [84, 170, 178],
    [205, 104, 96],
    [139, 122, 198],
    [150, 160, 92],
    [171, 130, 104],
    [110, 154, 154],
    [196, 132, 156],
];

/// Everything in [`ColorBy::Plain`], and what belongs to no part.
pub const NEUTRAL: [u8; 3] = [158, 166, 176];

/// The colour of every node of `scene`: a node inside a part has the part's colour, or its
/// own in [`ColorBy::Feature`].
pub fn node_colors(scene: &Scene, color_by: ColorBy) -> Vec<[u8; 3]> {
    let mut parts = 0;
    let mut out: Vec<[u8; 3]> = Vec::with_capacity(scene.nodes.len());
    for (i, n) in scene.nodes.iter().enumerate() {
        out.push(match (color_by, n.role) {
            (ColorBy::Plain, _) => NEUTRAL,
            (ColorBy::Feature, _) => nth(i),
            (ColorBy::Part, NodeRole::Part) => {
                parts += 1;
                nth(parts - 1)
            }
            // Parents come first, so theirs is known.
            (ColorBy::Part, _) => n
                .parent
                .and_then(|p| out.get(p as usize).copied())
                .unwrap_or(NEUTRAL),
        });
    }
    out
}

/// The base colours in order, then the same ones lighter and darker.
fn nth(i: usize) -> [u8; 3] {
    let base = PARTS[i % PARTS.len()];
    match (i / PARTS.len()) % 3 {
        0 => base,
        1 => base.map(|c| c + (255 - c) / 3),
        _ => base.map(|c| c - c / 3),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_view_proto::Node;

    #[test]
    fn steps_take_their_parts_colour_and_parts_differ() {
        let node = |parent, role| Node {
            parent,
            role,
            name: String::new(),
            kind: String::new(),
            source: None,
            chain: vec![],
            copy: None,
            bbox: None,
        };
        let mut nodes = vec![node(None, NodeRole::Group)];
        for p in 0..36 {
            nodes.push(node(Some(0), NodeRole::Part));
            nodes.push(node(Some(2 * p + 1), NodeRole::Feature));
        }
        let scene = Scene {
            nodes,
            ..Default::default()
        };
        let c = node_colors(&scene, ColorBy::Part);
        assert_eq!(c[0], NEUTRAL);
        let mut parts: Vec<_> = c[1..].chunks(2).map(|p| p[0]).collect();
        assert!(c[1..].chunks(2).all(|p| p[0] == p[1]));
        parts.sort();
        parts.dedup();
        assert_eq!(parts.len(), 36, "the first 36 parts have 36 colours");
    }
}
