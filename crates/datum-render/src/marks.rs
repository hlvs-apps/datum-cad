//! The colour and the flags of every face, edge and cap, as the renderer uploads them.

use super::math::Aabb;
use super::model::{Model, Shown};
use super::palette::PLAIN;
use super::section::Section;

/// Bits of a face's or edge's state; the shader has the same.
pub mod flag {
    pub const HIDDEN: u8 = 1;
    /// Only for caps, which are never hidden.
    pub const FLIP: u8 = 1;
    pub const SELECTED: u8 = 2;
    pub const HOVERED: u8 = 4;
    pub const MARKED: u8 = 8;
    pub const SMOOTH: u8 = 16;
    pub const MOVING: u8 = 32;
    /// Only for edges: drawn in full, however little room there is around it.
    pub const OUTLINE: u8 = 64;
}

/// Colour and marks of every face and edge.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct States {
    /// Red, green, blue, [`flag`]s.
    pub faces: Vec<[u8; 4]>,
    pub edges: Vec<[u8; 4]>,
    /// Edges to draw again, thick and through material.
    pub marked_edges: Vec<u32>,
}

/// One body's cap colour and marks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CapColor {
    pub color: [u8; 3],
    /// [`flag`]s; [`flag::FLIP`] turns the hatch the other way, so neighbours with like
    /// colours stay apart.
    pub bits: u8,
}

/// What is marked, sorted by kind.
#[derive(Default)]
pub struct Marks<'a> {
    pub selected_nodes: &'a [u32],
    pub selected_faces: &'a [u32],
    pub selected_edges: &'a [u32],
    pub hovered_nodes: &'a [u32],
    pub hovered_faces: &'a [u32],
    pub hovered_edges: &'a [u32],
    pub marked_nodes: &'a [u32],
    /// What a step of the mounting is about.
    pub moving_nodes: &'a [u32],
}

/// Marks and colours from what the app asked for.
pub fn states(model: &Model, shown: &Shown, colors: &[[u8; 3]], marks: &Marks<'_>) -> States {
    let below = |nodes: &[u32]| model.at_or_below(|n| nodes.contains(&n));
    let selected = below(marks.selected_nodes);
    let hovered = below(marks.hovered_nodes);
    let marked = below(marks.marked_nodes);
    let moving = below(marks.moving_nodes);
    let faces = model
        .scene
        .faces
        .iter()
        .enumerate()
        .map(|(i, f)| {
            let n = f.node as usize;
            let [r, g, b] = colors.get(n).copied().unwrap_or(PLAIN);
            let on = |nodes: &[bool]| nodes.get(n).copied().unwrap_or(false);
            let id = i as u32;
            let mut bits = 0;
            if !shown.faces[i] {
                bits |= flag::HIDDEN;
            }
            if on(&selected) || marks.selected_faces.contains(&id) {
                bits |= flag::SELECTED;
            }
            if on(&hovered) || marks.hovered_faces.contains(&id) {
                bits |= flag::HOVERED;
            }
            if on(&marked) {
                bits |= flag::MARKED;
            }
            if on(&moving) {
                bits |= flag::MOVING;
            }
            [r, g, b, bits]
        })
        .collect();
    let mut edges: Vec<[u8; 4]> = model
        .scene
        .edges
        .iter()
        .zip(&shown.edges)
        .map(|(e, seen)| {
            let mut bits = 0;
            if !seen {
                bits |= flag::HIDDEN;
            }
            if e.smooth {
                bits |= flag::SMOOTH;
            }
            [0, 0, 0, bits]
        })
        .collect();
    let mut marked_edges = Vec::new();
    for (list, bit) in [
        (marks.hovered_edges, flag::HOVERED),
        (marks.selected_edges, flag::SELECTED),
    ] {
        for e in list {
            if let Some(s) = edges
                .get_mut(*e as usize)
                .filter(|s| s[3] & flag::HIDDEN == 0)
            {
                s[3] |= bit;
                marked_edges.push(*e);
            }
        }
    }
    marked_edges.sort_unstable();
    marked_edges.dedup();
    States {
        faces,
        edges,
        marked_edges,
    }
}

/// By node, for a node that is a body: whether its hatch turns the other way, [`flag::FLIP`].
pub fn flips(model: &Model) -> Vec<bool> {
    // Counted over all bodies, so the hatch does not turn while the plane moves.
    let mut rank = 0u32;
    let mut flip = |b: &Aabb| {
        rank += u32::from(!b.is_empty());
        rank.is_multiple_of(2)
    };
    model.body_box.iter().map(&mut flip).collect()
}

/// The cap of every body of `section`. `flips` as from [`flips`].
pub fn cap_colors(
    model: &Model,
    section: &Section,
    colors: &[[u8; 3]],
    flips: &[bool],
    marks: &Marks<'_>,
) -> Vec<CapColor> {
    let below = |nodes: &[u32]| model.at_or_below(|n| nodes.contains(&n));
    let marked = [
        (below(marks.selected_nodes), flag::SELECTED),
        (below(marks.hovered_nodes), flag::HOVERED),
        (below(marks.marked_nodes), flag::MARKED),
    ];
    section
        .bodies
        .iter()
        .map(|b| {
            let n = b.node as usize;
            let flip = flips.get(n) == Some(&true);
            let mut bits = if flip { flag::FLIP } else { 0 };
            for (nodes, bit) in &marked {
                if nodes[n] {
                    bits |= bit;
                }
            }
            CapColor {
                color: colors.get(n).copied().unwrap_or(PLAIN),
                bits,
            }
        })
        .collect()
}
