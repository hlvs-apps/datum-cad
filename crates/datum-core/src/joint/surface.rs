//! The free motion of a joint's mover proven from the SURFACE of its body: arithmetic on
//! collision meshes, no boolean. The kernel's way ([`super::free_bodies`]) cuts the body into
//! pieces, and every cut carries all faces along, also those of small detail far from the joint.
//! What is proven here needs no cut.
//!
//! ## What is proven
//!
//! At no pose of the operating set does the body meet the fixed part:
//!
//! 1. The surface never touches the part. It is covered by CELLS, the regions the kernel's way
//!    cuts the body with. What a cell holds of the surface has a box, the box has swept envelopes
//!    ([`Swept`]) that hold it at every pose, and the part's mesh proves the part clear of one of
//!    them ([`crate::collide::clear_of_region`]). A cell where that fails is left to the kernel,
//!    which looks at the body's piece in it.
//! 2. So over the whole (connected) operating set no point of the part passes through the
//!    surface: each connected piece of the part lies inside the body at every pose or at none.
//!    One pose tells which ([`crate::collide::starts_outside`]).
//!
//! The real surface lies about within the mesh's deviation of the mesh. That deviation is measured, not a
//! bound: four samples in each triangle and the figure of the mesher. What it can miss (seen: under
//! 0.0007 mm, on 1 of about 90 random curved bodies) is covered by [`TIGHT_BOX_INFLATE_MM`], 0.01 mm
//! more. A cell takes in the mesh that near to it, and its box is grown by as much. A proof that fails
//! says nothing.

use std::cell::Cell as Count;

use super::{
    clear_plane, halving_plane, reach_from, shell_radii, JointRange, JointSpec, Swept,
    ENVELOPE_SPLIT_DEPTH, TIGHT_BOX_INFLATE_MM,
};
use crate::assembly::Transform;
use crate::collide::MeshInstance;
use crate::geom::BBox;

/// A piece of a triangle smaller than this (mm) that crosses the border of a cell counts to the
/// cell as a whole.
const RESOLUTION_MM: f64 = 1.0e-3;

/// After this many pieces a cell takes every further one that crosses its border as a whole.
const MAX_CELL_PIECES: usize = 400_000;

/// At most this many looks at boxes and triangles of the fixed part for one cell: a cell that is
/// clear took up to 8,000 in every joint tried.
const MAX_CELL_LOOKS: usize = 20_000;

/// At most this many for all cells of a joint that are not proven clear: some 10 ms, where the
/// kernel's cuts take 200 ms and more.
const MAX_LOOKS_IN_VAIN: usize = 100_000;

/// A part of the body, by the receiver's clear height ([`clear_plane`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Side {
    Below,
    Above,
    /// The whole body, not split.
    Both,
}

/// The body of a joint's mover against a fixed part: which of its cells are clear of the part at
/// every pose of the operating set.
pub(super) struct SurfaceProof<'a> {
    spec: &'a JointSpec,
    /// The joint's twist frame.
    frame: &'a Transform,
    fixed: &'a MeshInstance,
    surface: Surface,
    /// How many more looks at the fixed part may be taken for cells that are not proven clear.
    in_vain: Count<usize>,
    /// The axis and the coordinate of the plane between the two sides, and whether the part
    /// above the clear height is the one with the larger coordinates.
    plane: Option<(usize, f64, bool)>,
}

impl<'a> SurfaceProof<'a> {
    /// The body meshed by `body` (at the neutral pose) against the part meshed by `fixed`; `w`:
    /// the joint's frame. `None` unless every connected piece of the part provably lies outside
    /// the body at one pose of the operating set.
    pub(super) fn of(
        spec: &'a JointSpec,
        w: &Transform,
        frame: &'a Transform,
        body: &MeshInstance,
        fixed: &'a MeshInstance,
    ) -> Option<SurfaceProof<'a>> {
        // (The neutral pose, when it is in the set.)
        let turn = match spec.range {
            JointRange::Ball { .. } => Transform::IDENTITY,
            JointRange::Hinge { lo, hi } => {
                Transform::rotation(1.0, 0.0, 0.0, 0.0_f64.max(lo).min(hi))?
            }
        };
        let posed = body.moved(&w.compose(&turn).compose(&w.inverse()));
        if !crate::collide::starts_outside(fixed, &posed) {
            return None;
        }
        // The joint's `Z` is an axis of the twist frame.
        let up = frame.inverse().apply_dir(w.z_axis());
        let axis = (0..3).fold(0, |k, i| if up[i].abs() > up[k].abs() { i } else { k });
        Some(SurfaceProof {
            spec,
            frame,
            fixed,
            surface: Surface::of(body, frame)?,
            in_vain: Count::new(MAX_LOOKS_IN_VAIN),
            plane: clear_plane(spec).map(|z| (axis, z * up[axis].signum(), up[axis] > 0.0)),
        })
    }

    /// The region of the twist frame a side fills; `None` when the body is not split.
    fn region(&self, side: Side) -> Option<BBox> {
        let everywhere = BBox {
            min: [f64::NEG_INFINITY; 3],
            max: [f64::INFINITY; 3],
        };
        match (side, self.plane) {
            (Side::Both, _) | (Side::Below, None) => Some(everywhere),
            (Side::Above, None) => None,
            (_, Some((axis, at, rising))) => {
                let [low, high] = halves(&everywhere, axis, at);
                Some(if (side == Side::Above) == rising {
                    high
                } else {
                    low
                })
            }
        }
    }

    /// Whether all of the surface on `side` is clear of the part, cut into the shells of its own
    /// reach (`r1`: the radius of the innermost).
    pub(super) fn side_clear(&self, side: Side, r1: f64) -> bool {
        let Some(bounds) = self.region(side) else {
            return true;
        };
        let mut all = self.surface.cell([0.0, f64::INFINITY], bounds);
        let Some(bb) = self.surface.box_in(&mut all) else {
            return true;
        };
        let radii = shell_radii(reach_from([0.0; 3], &bb), r1);
        (radii.windows(2))
            .all(|r| [false, true].map(|upper| self.clear(side, [r[0], r[1]], upper)) == [true; 2])
    }

    /// Whether what `side` holds of the surface between the radii `r` from the centre, above
    /// (`upper`) or below the plane through it across the twist axis, is clear of the part at
    /// every pose. `false` proves nothing.
    pub(super) fn clear(&self, side: Side, r: [f64; 2], upper: bool) -> bool {
        self.region(side).is_none_or(|bounds| {
            let half = halves(&bounds, 2, 0.0)[usize::from(upper)];
            self.cell_clear(self.surface.cell(r, half), 0)
        })
    }

    /// Whether what `cell` holds of the surface is clear of the part at every pose: its own
    /// envelopes prove it, or those of its halves (up to [`ENVELOPE_SPLIT_DEPTH`] times).
    fn cell_clear(&self, mut cell: Cell, depth: usize) -> bool {
        if self.in_vain.get() == 0 {
            return false;
        }
        let Some(bb) = self.surface.box_in(&mut cell) else {
            return true; // no surface in it
        };
        let swept = Swept::of(self.spec, cell.r, &bb);
        let most = self.in_vain.get().min(MAX_CELL_LOOKS);
        let looks = Count::new(most);
        let clear = swept.clear_by_mesh(self.frame, self.fixed, &looks);
        if !clear {
            self.in_vain.set(self.in_vain.get() - (most - looks.get()));
        }
        swept.note("surface cell", clear, clear);
        clear
            || depth < ENVELOPE_SPLIT_DEPTH
                && halving_plane(&bb).is_some_and(|(axis, at)| {
                    halves(&cell.bounds, axis, at).into_iter().all(|bounds| {
                        let half = Cell {
                            r: cell.r,
                            bounds,
                            tris: cell.tris.clone(),
                        };
                        self.cell_clear(half, depth + 1)
                    })
                })
    }
}

/// The surface of a body in the twist frame.
struct Surface {
    tris: Vec<[[f64; 3]; 3]>,
    /// The real surface is nearer than this (mm) to the triangles: the measured deviation and what it
    /// can miss.
    slack: f64,
}

/// A region of the twist frame: between two radii from the centre and within `bounds`.
struct Cell {
    r: [f64; 2],
    bounds: BBox,
    /// The triangles that may reach into it.
    tris: Vec<u32>,
}

impl Surface {
    /// `None` when a triangle is not finite.
    fn of(body: &MeshInstance, frame: &Transform) -> Option<Surface> {
        let tris = body.triangles(&frame.inverse());
        (tris.iter().flatten().flatten())
            .all(|x| x.is_finite())
            .then_some(Surface {
                tris,
                slack: body.mesh.deviation + TIGHT_BOX_INFLATE_MM,
            })
    }

    /// The cell between the radii `r` and within `bounds`, any triangle in it yet.
    fn cell(&self, r: [f64; 2], bounds: BBox) -> Cell {
        Cell {
            r,
            bounds,
            tris: (0..self.tris.len() as u32).collect(),
        }
    }

    /// A box that holds all of the REAL surface within `cell`; `None` when there is none. Drops
    /// the triangles that stay away from the cell.
    ///
    /// A triangle on the border of the cell is halved across its longest edge until its pieces
    /// lie on one side, lie within the box already, or are too small to matter.
    fn box_in(&self, cell: &mut Cell) -> Option<BBox> {
        let (near, far) = (cell.r[0] - self.slack, cell.r[1] + self.slack);
        let bounds = grown(&cell.bounds, self.slack);
        let mut held = BBox {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        };
        let mut taken = 0usize;
        let mut pieces = Vec::new();
        cell.tris.retain(|&t| {
            let mut reaches = false;
            pieces.push(self.tris[t as usize]);
            while let Some(piece) = pieces.pop() {
                taken += 1;
                let bb = box_of(&piece);
                let centre = [0, 1, 2].map(|k| (piece[0][k] + piece[1][k] + piece[2][k]) / 3.0);
                let size = piece
                    .map(|v| length(sub(v, centre)))
                    .into_iter()
                    .fold(0.0, f64::max);
                // The least and the largest distance of the piece from the centre of the joint.
                let nearest = length([0, 1, 2].map(|k| bb.min[k].max(-bb.max[k]).max(0.0)))
                    .max(length(centre) - size);
                let farthest = piece.map(length).into_iter().fold(0.0, f64::max);
                let part = common(&bb, &bounds);
                if nearest > far || farthest < near || (0..3).any(|k| part.min[k] > part.max[k]) {
                    continue;
                }
                reaches = true;
                if within(&part, &held) {
                    continue;
                }
                let whole = nearest >= near && farthest <= far && within(&bb, &bounds);
                if whole || size < RESOLUTION_MM || taken > MAX_CELL_PIECES {
                    for k in 0..3 {
                        held.min[k] = held.min[k].min(part.min[k]);
                        held.max[k] = held.max[k].max(part.max[k]);
                    }
                } else {
                    pieces.extend(crate::collide::halved(piece));
                }
            }
            reaches
        });
        (held.min[0] <= held.max[0]).then(|| common(&grown(&held, self.slack), &bounds))
    }
}

/// `b` cut by the plane where coordinate `axis` is `at`: below and above it.
fn halves(b: &BBox, axis: usize, at: f64) -> [BBox; 2] {
    let (mut below, mut above) = (*b, *b);
    below.max[axis] = below.max[axis].min(at);
    above.min[axis] = above.min[axis].max(at);
    [below, above]
}

fn grown(b: &BBox, by: f64) -> BBox {
    BBox {
        min: b.min.map(|x| x - by),
        max: b.max.map(|x| x + by),
    }
}

/// What `a` and `b` share (`min > max` along an axis when nothing).
fn common(a: &BBox, b: &BBox) -> BBox {
    BBox {
        min: [0, 1, 2].map(|k| a.min[k].max(b.min[k])),
        max: [0, 1, 2].map(|k| a.max[k].min(b.max[k])),
    }
}

/// Whether `a` lies in `b`.
fn within(a: &BBox, b: &BBox) -> bool {
    (0..3).all(|k| b.min[k] <= a.min[k] && a.max[k] <= b.max[k])
}

fn box_of(t: &[[f64; 3]; 3]) -> BBox {
    BBox {
        min: [0, 1, 2].map(|k| t[0][k].min(t[1][k]).min(t[2][k])),
        max: [0, 1, 2].map(|k| t[0][k].max(t[1][k]).max(t[2][k])),
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn length(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

#[cfg(test)]
mod tests {
    use super::super::tests::{ball_src, hinge_src, proof_of, Sampler};
    use super::super::{ball_pose, twist_frame, KERNEL_CONTACT_MM};
    use super::*;
    use crate::collide::{judge, CollisionMesh, Verdict};
    use std::f64::consts::{PI, TAU};

    fn vector(sampler: &mut Sampler, size: f64) -> [f64; 3] {
        [0, 1, 2].map(|_| sampler.within(-size, size))
    }

    fn turned(sampler: &mut Sampler) -> Transform {
        let [x, y, z] = vector(sampler, 1.0);
        Transform::rotation(x, y, z + 1.1, sampler.within(-PI, PI)).expect("a turn")
    }

    // Value: protects=the box of a cell holds every point of the REAL surface in the cell (what is not in it is in no envelope: a false pass), and is no larger than it has to be; fails_when=a piece of a triangle on the border of a shell or of the bounds is dropped, a triangle wholly round a shell is taken for one outside it, or the mesh's deviation is forgotten; why_new=joint/surface.rs is new; seam=none; no_claim=the envelopes of the box (joint.rs)
    #[test]
    fn a_cell_holds_the_real_surface_in_it() {
        let mut sampler = Sampler(0xce11);
        // How far the real surface is off the mesh; and how far the mesh says: as much, or nothing.
        let deviation = 0.05;
        let mut missed = [0usize; 2];
        let mut inside = 0usize;
        for case in 0..240 {
            let size = [0.3, 3.0, 30.0][case % 3];
            let (corners, tris, _) = blocks(&mut sampler, 1, 12.0, [0.1, size]);
            let mut frame = turned(&mut sampler);
            frame.trans = vector(&mut sampler, 50.0);
            let near = sampler.within(0.0, 14.0);
            let r = [near, near + sampler.within(0.2, 8.0)];
            let mut bounds = BBox {
                min: [f64::NEG_INFINITY; 3],
                max: [f64::INFINITY; 3],
            };
            for k in 0..3 {
                let at = sampler.within(-8.0, 8.0);
                match case / 3 % 4 {
                    0 => {}
                    1 => bounds.min[k] = at,
                    2 => bounds.max[k] = at,
                    _ => (bounds.min[k], bounds.max[k]) = (at, at + 6.0),
                }
            }
            for (k, said) in [deviation, 0.0].into_iter().enumerate() {
                let body = MeshInstance {
                    mesh: CollisionMesh::new(&corners, &tris, said)
                        .expect("blocks")
                        .into(),
                    pose: frame,
                };
                let surface = Surface::of(&body, &frame).expect("finite");
                let held = surface.box_in(&mut surface.cell(r, bounds));
                for t in tris.iter().map(|t| t.map(|i| corners[i as usize])) {
                    for _ in 0..60 {
                        // A point of the real surface: off the triangle by the deviation.
                        let (mut u, mut v) = (sampler.unit(), sampler.unit());
                        if u + v > 1.0 {
                            (u, v) = (1.0 - u, 1.0 - v);
                        }
                        let off = vector(&mut sampler, 1.0);
                        let far = deviation / length(off).max(1e-9);
                        let p = [0, 1, 2].map(|i| {
                            t[0][i]
                                + u * (t[1][i] - t[0][i])
                                + v * (t[2][i] - t[0][i])
                                + far * off[i]
                        });
                        let here = BBox { min: p, max: p };
                        if within(&here, &bounds) && (r[0]..=r[1]).contains(&length(p)) {
                            inside += 1;
                            missed[k] += usize::from(!held.is_some_and(|b| within(&here, &b)));
                        }
                    }
                }
            }
        }
        assert_eq!(missed[0], 0, "of {inside}");
        assert!(missed[1] > 20, "nothing would tell: {missed:?} of {inside}");

        // A square plate 5 mm above the centre, cut by the sphere of 13 mm: a disc of 12 mm.
        let corner = |x: f64, y: f64| [x, y, 5.0];
        let plate = Surface {
            tris: vec![
                [
                    corner(-20.0, -20.0),
                    corner(20.0, -20.0),
                    corner(20.0, 20.0),
                ],
                [
                    corner(-20.0, -20.0),
                    corner(20.0, 20.0),
                    corner(-20.0, 20.0),
                ],
            ],
            slack: 1e-9,
        };
        let everywhere = BBox {
            min: [f64::NEG_INFINITY; 3],
            max: [f64::INFINITY; 3],
        };
        let disc = plate.box_in(&mut plate.cell([0.0, 13.0], everywhere));
        let disc = disc.expect("a disc");
        for k in 0..2 {
            for (got, want) in [(disc.min[k], -12.0), (disc.max[k], 12.0)] {
                assert!((got - want).abs() < 3.0 * RESOLUTION_MM, "{disc:?}");
            }
        }
        let (mut far, mut low) = (plate.cell([30.0, 40.0], everywhere), everywhere);
        low.max[2] = 4.9;
        assert_eq!(plate.box_in(&mut far), None);
        assert_eq!(plate.box_in(&mut plate.cell([0.0, 40.0], low)), None);
    }

    /// `n` slanted blocks of half the `size` about places up to `spread` from the centre, each with
    /// four specks near it: their corners and triangles, and where the specks' triangles start.
    fn blocks(
        sampler: &mut Sampler,
        n: usize,
        spread: f64,
        size: [f64; 2],
    ) -> (Vec<[f64; 3]>, Vec<[u32; 3]>, usize) {
        let (mut corners, mut tris) = (Vec::new(), Vec::new());
        let mut add = |sampler: &mut Sampler, at: [f64; 3], half: [f64; 3]| {
            let turn = turned(sampler);
            let first = corners.len() as u32;
            for i in 0..8 {
                let p = [0, 1, 2].map(|k| if i >> k & 1 == 0 { -half[k] } else { half[k] });
                let p = turn.apply_dir(p);
                corners.push([0, 1, 2].map(|k| at[k] + p[k]));
            }
            for [a, b, c, d] in [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ] {
                tris.push([a, b, c].map(|i| first + i));
                tris.push([a, c, d].map(|i| first + i));
            }
        };
        let places: Vec<_> = (0..n).map(|_| vector(sampler, spread)).collect();
        for &at in &places {
            let half = [0, 1, 2].map(|_| sampler.within(size[0], size[1]));
            add(sampler, at, half);
        }
        for at in places.iter().cycle().take(4 * n) {
            let by = vector(sampler, 7.0);
            add(sampler, [0, 1, 2].map(|k| at[k] + by[k]), [0.2; 3]);
        }
        (corners, tris, 12 * n)
    }

    // Value: protects=a body proven free by its surface is apart from the part at every pose of the operating set (else E0734 is missed); fails_when=a wrong bound anywhere on the way: a cell or a detail left out, a range too small, or a part wholly inside the body taken for one outside (each of these is tried here, and the sampled poses find it out); why_new=joint/surface.rs is new; seam=none; no_claim=how many of the free bodies it proves
    #[test]
    fn a_body_proven_free_meets_the_part_at_no_pose() {
        let (_, ball) = proof_of(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let args = "8mm, 12mm, -30deg, 30deg, keyed";
        let (_, hinge) = proof_of(&hinge_src("process fdm;", args, ""));
        let mut sampler = Sampler(3);
        // How often each way claims "clear" and how often that is wrong. The first is the proof;
        // the others each miss something, and are only asked where the proof claims nothing.
        const WAYS: [&str; 4] = ["proof", "half the range", "no specks", "no look inside"];
        let (mut claims, mut wrong) = ([0usize; 4], [0usize; 4]);
        for case in 0..150 {
            let is_ball = case % 2 == 0;
            let range = if is_ball {
                JointRange::Ball {
                    tilt: sampler.within(0.0, 0.7),
                    twist: [0.0, 0.6, 1.8, TAU][case / 2 % 4],
                }
            } else {
                let lo = sampler.within(-2.0, 1.0);
                JointRange::Hinge {
                    lo,
                    hi: lo + sampler.within(0.1, 2.0),
                }
            };
            let of = |range| JointSpec {
                range,
                ..if is_ball { &ball } else { &hinge }.joints[0].clone()
            };
            let spec = of(range);
            let narrow = of(match range {
                JointRange::Ball { tilt, twist } => JointRange::Ball {
                    tilt: tilt / 2.0,
                    twist: twist / 2.0,
                },
                JointRange::Hinge { lo, hi } => JointRange::Hinge {
                    lo,
                    hi: (lo + hi) / 2.0,
                },
            });
            let mut w = turned(&mut sampler);
            w.trans = vector(&mut sampler, 50.0);
            let deviation = [0.0, 0.0125][case / 8 % 2];
            let placed = |corners: &[[f64; 3]], tris: &[[u32; 3]]| MeshInstance {
                mesh: CollisionMesh::new(corners, tris, deviation)
                    .expect("blocks")
                    .into(),
                pose: w,
            };
            // Two bodies side by side, or a big one round the centre with a small one in it.
            let nested = case % 5 == 0;
            let (n, spread, size) = if nested {
                (1, 1.0, [3.0, 5.0])
            } else {
                (1 + case % 3, 12.0, [0.3, 5.0])
            };
            let (corners, tris, specks) = blocks(&mut sampler, n, spread, size);
            let body = placed(&corners, &tris);
            let bare = placed(&corners, &tris[..specks]);
            let fixed = if nested {
                let (corners, tris, specks) = blocks(&mut sampler, 1, 1.0, [0.1, 0.3]);
                placed(&corners, &tris[..specks])
            } else {
                let (corners, tris, _) = blocks(&mut sampler, 1 + case / 3 % 2, 16.0, size);
                placed(&corners, &tris)
            };
            let frame = twist_frame(&spec, &w);
            let r1 = sampler.within(4.0, 10.0);
            let clear = |spec: &JointSpec, body: &MeshInstance| {
                SurfaceProof::of(spec, &w, &frame, body, &fixed).is_some_and(|proof| {
                    if case / 2 % 2 == 0 {
                        return proof.side_clear(Side::Below, r1)
                            && proof.side_clear(Side::Above, r1);
                    }
                    // Cut like the kernel's pieces of a body that is not split.
                    shell_radii(45.0, r1).windows(2).all(|r| {
                        proof.clear(Side::Both, [r[0], r[1]], false)
                            && proof.clear(Side::Both, [r[0], r[1]], true)
                    })
                })
            };
            let no_look = SurfaceProof {
                spec: &spec,
                frame: &frame,
                fixed: &fixed,
                surface: Surface::of(&body, &frame).expect("finite"),
                in_vain: Count::new(MAX_LOOKS_IN_VAIN),
                plane: None,
            };
            let proven = clear(&spec, &body);
            let claimed = [
                proven,
                !proven && clear(&narrow, &body),
                !proven && clear(&spec, &bare),
                !proven && no_look.side_clear(Side::Below, r1),
            ];
            let meets = claimed != [false; 4]
                && (0..60).any(|k| {
                    // The ends of the range first.
                    let mut at = |lo: f64, hi: f64| match k {
                        0..12 => [lo, hi][k % 2],
                        12..24 => [hi, lo][k / 2 % 2],
                        _ => sampler.within(lo, hi),
                    };
                    let rot = match range {
                        JointRange::Ball { tilt, twist } => {
                            let tw = twist.min(PI);
                            let (phi, tau) = (at(0.0, tilt), at(-tw, tw));
                            ball_pose(phi, k as f64 / 12.0 * TAU, tau)
                        }
                        JointRange::Hinge { lo, hi } => {
                            let turn = Transform::rotation(1.0, 0.0, 0.0, at(lo, hi));
                            turn.expect("a turn about the pin").rot
                        }
                    };
                    let turn = Transform {
                        rot,
                        trans: [0.0; 3],
                    };
                    let posed = body.moved(&w.compose(&turn).compose(&w.inverse()));
                    !matches!(judge(&posed, &fixed, 1e-9, 1.0),
                        Verdict::Apart(gap) if gap > KERNEL_CONTACT_MM)
                });
            for (k, claimed) in claimed.into_iter().enumerate() {
                claims[k] += usize::from(claimed);
                wrong[k] += usize::from(claimed && meets);
            }
        }
        let table: Vec<_> = (0..4).map(|k| (WAYS[k], claims[k], wrong[k])).collect();
        assert_eq!(wrong[0], 0, "(way, claimed, wrong): {table:?}");
        assert!(claims[0] > 40, "{table:?}");
        assert!(wrong[1..].iter().all(|&n| n > 0), "{table:?}");
    }
}
