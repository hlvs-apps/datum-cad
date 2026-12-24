//! Milestone 4 — the connector-derived ASSEMBLY layer.
//!
//! This module is the kernel-agnostic core of M4. It turns a [`Design`]'s
//! connector graph into:
//!
//!  1. a CONNECTOR-DERIVED POSITIONING SOLVE ([`solve`]): every sub-part's frame
//!     is DERIVED from connectors, never stated as an absolute coordinate. One
//!     sub-part is the GROUND (identity frame); every other is positioned RELATIVE
//!     to it by PROPAGATION outward through the connector graph, with a CLOSED-FORM
//!     transform per connector kind (no numeric solver);
//!  2. a NO-LOOSE-PARTS (DOF) check ([`loose_parts`]): per-connector removed-DOF
//!     bookkeeping, minus declared INTENTIONAL freedoms, flags any sub-part with
//!     residual UNDECLARED free DOF — or no path to ground — as "loose";
//!  3. a deterministic, human-readable ASSEMBLY INSTRUCTION sequence
//!     ([`instructions`]) in topological order outward from ground.
//!
//! ASSEMBLY COLLISION (pairwise common-volume in the solved positions) needs a
//! [`crate::geom::GeometryBackend`]; it lives in [`crate::assembly_collision`] so
//! THIS module stays free of any kernel dependency.
//!
//! ## How the part graph is derived (no part syntax yet)
//!
//! The current `.datum` surface has no first-class part/ground syntax (that is the
//! planned v2 redesign). So M4 SYNTHESIZES the sub-part graph from the constructs
//! the surface already has: the deliverable is a `union(a, b, ...)` whose members
//! are the top-level solids, and `connect(...)`/`bolt(...)` join interfaces that
//! live on those members (or on their construction-history descendants). Each
//! union member is one [`SubPart`]; each connector becomes an edge between the two
//! members that own its joined interfaces. The FIRST member (deterministic source
//! order) is the ground. A part with no connector path to ground has no derived
//! position — which the loose-part check reports.
//!
//! ## The DOF model is an engineering APPROXIMATION
//!
//! We tally the six rigid-body DOF a part has relative to ground by UNIONING the
//! [`crate::ir::DofSet`] each incident connector removes (in the connector's local
//! `+Z`-is-principal-axis frame), then subtracting the connectors' declared
//! intentional freedoms. This is the standard per-mate DOF tally used by assembly
//! CAD — NOT rigorous screw theory: it does not compose twist/wrench systems, and
//! two connectors removing overlapping DOF are merged by SET-UNION, not by rank.
//! It is deliberately a localized, explainable approximation. CRITICAL invariant:
//! it must never FALSE-PASS a genuinely loose part (report a rattling part as
//! constrained). The conservative direction — over-reporting looseness — is the
//! safe one, and a part with no ground path is ALWAYS loose.

use crate::diag::Diagnostic;
use crate::ir::{Connector, ConnectorKind, Design, Dof, DofSet, ShapeId, Signature, StandardPart};
use crate::span::Span;

/// A rigid-body transform: a 3×3 rotation matrix plus a translation vector, all in
/// millimetres / radians. This is an ENGINEERING CLOSED-FORM placement carrier,
/// not a general numeric solver — every transform here is produced by a per-kind
/// closed form ([`ConnectorKind`]). Stored row-major (`rot[r][c]`).
///
/// Determinism: every field is an `f64` produced by exact closed-form arithmetic
/// over IR quantities; no iteration, no floating search. Two solves of the same
/// design produce bit-identical transforms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    /// Row-major 3×3 rotation matrix.
    pub rot: [[f64; 3]; 3],
    /// Translation (mm).
    pub trans: [f64; 3],
}

impl Transform {
    /// The identity transform (the ground frame).
    pub const IDENTITY: Transform = Transform {
        rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        trans: [0.0, 0.0, 0.0],
    };

    /// A pure translation by `(dx, dy, dz)` mm.
    pub fn translation(dx: f64, dy: f64, dz: f64) -> Transform {
        Transform {
            rot: Transform::IDENTITY.rot,
            trans: [dx, dy, dz],
        }
    }

    /// Compose two transforms: `self ∘ other` applied as "first `other`, then
    /// `self`" — i.e. `self.apply(other.apply(p))`. Used to propagate a child's
    /// local placement through its parent's frame.
    pub fn compose(&self, other: &Transform) -> Transform {
        let mut rot = [[0.0; 3]; 3];
        for (r, rot_row) in rot.iter_mut().enumerate() {
            for (c, rot_rc) in rot_row.iter_mut().enumerate() {
                let mut sum = 0.0;
                for k in 0..3 {
                    sum += self.rot[r][k] * other.rot[k][c];
                }
                *rot_rc = sum;
            }
        }
        let mut trans = self.trans;
        for (r, t) in trans.iter_mut().enumerate() {
            let mut sum = self.trans[r];
            for (k, ok) in other.trans.iter().enumerate() {
                sum += self.rot[r][k] * ok;
            }
            *t = sum;
        }
        Transform { rot, trans }
    }

    /// Apply this transform to a point.
    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        let mut out = self.trans;
        for (r, o) in out.iter_mut().enumerate() {
            let mut sum = self.trans[r];
            for (k, pk) in p.iter().enumerate() {
                sum += self.rot[r][k] * pk;
            }
            *o = sum;
        }
        out
    }

    /// The rotation by `angle` radians about the axis direction `(ax, ay, az)`
    /// through the origin (right-hand rule; Rodrigues' formula) — the same rigid
    /// motion `rotate(solid, ax, ay, az, angle)` applies. `None` for a zero /
    /// non-finite axis.
    pub fn rotation(ax: f64, ay: f64, az: f64, angle: f64) -> Option<Transform> {
        let n = (ax * ax + ay * ay + az * az).sqrt();
        if !(n.is_finite() && n > 1e-12 && angle.is_finite()) {
            return None;
        }
        let (x, y, z) = (ax / n, ay / n, az / n);
        let (s, c) = angle.sin_cos();
        let t = 1.0 - c;
        Some(Transform {
            rot: [
                [c + x * x * t, x * y * t - z * s, x * z * t + y * s],
                [y * x * t + z * s, c + y * y * t, y * z * t - x * s],
                [z * x * t - y * s, z * y * t + x * s, c + z * z * t],
            ],
            trans: [0.0, 0.0, 0.0],
        })
    }

    /// The reflection in the plane through the origin with the normal `(nx, ny, nz)`, as
    /// `mirror(solid, nx, ny, nz)` applies it: no rigid motion, its matrix has the determinant −1.
    /// `None` for a zero / non-finite normal.
    pub fn mirror(nx: f64, ny: f64, nz: f64) -> Option<Transform> {
        let v = [nx, ny, nz];
        let len2 = v.iter().map(|c| c * c).sum::<f64>();
        if !(len2.is_finite() && len2 > 1e-24) {
            return None;
        }
        let mut rot = Transform::IDENTITY.rot;
        for (r, row) in rot.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                *cell -= 2.0 * v[r] * v[c] / len2;
            }
        }
        Some(Transform {
            rot,
            trans: [0.0; 3],
        })
    }

    /// The inverse rigid transform (`R^T`, `-R^T t`). Exact for an orthonormal `R`.
    pub fn inverse(&self) -> Transform {
        let mut rot = [[0.0; 3]; 3];
        for (r, row) in rot.iter_mut().enumerate() {
            for (c, v) in row.iter_mut().enumerate() {
                *v = self.rot[c][r];
            }
        }
        let mut trans = [0.0; 3];
        for (r, t) in trans.iter_mut().enumerate() {
            *t = -(0..3).map(|k| rot[r][k] * self.trans[k]).sum::<f64>();
        }
        Transform { rot, trans }
    }

    /// Rotate a direction vector (no translation).
    pub fn apply_dir(&self, v: [f64; 3]) -> [f64; 3] {
        let mut out = [0.0; 3];
        for (r, o) in out.iter_mut().enumerate() {
            *o = (0..3).map(|k| self.rot[r][k] * v[k]).sum();
        }
        out
    }

    /// The frame's `+Z` axis (the rotation's third column).
    pub fn z_axis(&self) -> [f64; 3] {
        [self.rot[0][2], self.rot[1][2], self.rot[2][2]]
    }

    /// This transform as a [`crate::ir::MateFrame`] (same rotation, origin = translation).
    pub fn to_frame(&self) -> crate::ir::MateFrame {
        crate::ir::MateFrame {
            rot: self.rot,
            origin: self.trans,
        }
    }

    /// The transform mapping a frame's local coordinates into its parent's.
    pub fn from_frame(f: &crate::ir::MateFrame) -> Transform {
        Transform {
            rot: f.rot,
            trans: f.origin,
        }
    }

    /// The rotation as an `(axis, angle)` pair for a backend `rotate` call, or `None`
    /// when the matrix is not a proper rotation (not orthonormal / det ≠ +1 / non-
    /// finite). An identity rotation yields angle `0`. Near `π` the axis is read from
    /// the diagonal (the skew part vanishes there). Deterministic closed form.
    pub fn axis_angle(&self) -> Option<([f64; 3], f64)> {
        let m = &self.rot;
        if !m.iter().flatten().all(|v| v.is_finite()) {
            return None;
        }
        // Orthonormality + right-handedness check (tolerant of float noise).
        const ORTHO_EPS: f64 = 1e-9;
        for i in 0..3 {
            for j in 0..3 {
                let dot: f64 = (0..3).map(|k| m[k][i] * m[k][j]).sum();
                let want = if i == j { 1.0 } else { 0.0 };
                if (dot - want).abs() > ORTHO_EPS {
                    return None;
                }
            }
        }
        let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        if (det - 1.0).abs() > ORTHO_EPS {
            return None;
        }
        let trace = m[0][0] + m[1][1] + m[2][2];
        let angle = ((trace - 1.0) / 2.0).clamp(-1.0, 1.0).acos();
        if angle < 1e-12 {
            return Some(([0.0, 0.0, 1.0], 0.0));
        }
        let skew = [m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1]];
        let skew_n = (skew[0] * skew[0] + skew[1] * skew[1] + skew[2] * skew[2]).sqrt();
        if skew_n > 1e-6 {
            return Some((
                [skew[0] / skew_n, skew[1] / skew_n, skew[2] / skew_n],
                angle,
            ));
        }
        // angle ≈ π: R = 2nnᵀ − I, so n_i² = (R_ii + 1)/2; pick the largest component
        // positive and read the others' signs from the symmetric off-diagonals.
        let d = [m[0][0], m[1][1], m[2][2]];
        let i = if d[0] >= d[1] && d[0] >= d[2] {
            0
        } else if d[1] >= d[2] {
            1
        } else {
            2
        };
        let ni = ((d[i] + 1.0) / 2.0).max(0.0).sqrt();
        if ni < 1e-12 {
            return None;
        }
        let mut n = [0.0; 3];
        n[i] = ni;
        for (j, nj) in n.iter_mut().enumerate() {
            if j != i {
                *nj = (m[i][j] + m[j][i]) / (4.0 * ni);
            }
        }
        Some((n, angle))
    }

    /// Whether the rotation is the identity within `eps` per entry.
    pub fn rot_is_identity_within(&self, eps: f64) -> bool {
        self.rot.iter().enumerate().all(|(r, row)| {
            row.iter()
                .enumerate()
                .all(|(c, &v)| (v - if r == c { 1.0 } else { 0.0 }).abs() <= eps)
        })
    }

    /// The translation magnitude (mm) from the origin — a handy scalar for tests
    /// and reports (e.g. "placed 48mm from ground").
    pub fn distance_from_origin(&self) -> f64 {
        let [x, y, z] = self.trans;
        (x * x + y * y + z * z).sqrt()
    }

    /// Whether every component of this transform is finite. A non-finite
    /// coordinate must NEVER reach a real kernel (it can FAULT OCCT), so the
    /// collision stage validates this before building geometry.
    pub fn is_finite(&self) -> bool {
        self.trans.iter().all(|v| v.is_finite()) && self.rot.iter().flatten().all(|v| v.is_finite())
    }

    /// Whether this transform's rotation is (within a tight tolerance) the
    /// identity — i.e. the placement is a PURE TRANSLATION. The connector solver
    /// emits pure-translation placements for most connectors; gear phasing uses a
    /// Z-axis rotation (`GeometryBackend::rotate_z`) for tooth seating, but general
    /// 3D rotations are still unsupported and rejected by the geometry lowering. The
    /// M4 ACCESSIBILITY and INSERTION-ORDER checks reason about a single straight
    /// `+Z` axis, which is only sound for a pure translation; they use this to
    /// degrade to `Indeterminate` (never a silent pass) if a placement carries a
    /// non-identity rotation. Tolerance, never exact float `==`.
    pub fn rotation_is_identity(&self) -> bool {
        const EPS: f64 = 1e-9;
        for (r, row) in self.rot.iter().enumerate() {
            for (c, &v) in row.iter().enumerate() {
                let expected = if r == c { 1.0 } else { 0.0 };
                if (v - expected).abs() > EPS {
                    return false;
                }
            }
        }
        true
    }
}

/// A synthesized sub-part of the top-level assembly: one member of the deliverable
/// `union(...)`, identified by the [`ShapeId`] it was built from. The same id the
/// geometry [`crate::geom::Placements`] map keys on, so a solved transform can be
/// applied to the right placed solid.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SubPart {
    /// The IR shape this sub-part is built from (the union member).
    pub shape: ShapeId,
    /// Its index in the assembly's deterministic member order (`0` = ground).
    pub index: usize,
}

/// An edge in the derived part graph: a connector joining two sub-parts (by their
/// member index), carrying the originating [`Connector`] index so the solver and
/// the instruction generator can read its kind / fastener.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AssemblyEdge {
    /// The first sub-part member index.
    pub a: usize,
    /// The second sub-part member index.
    pub b: usize,
    /// The index into [`Design::connectors`] this edge came from.
    pub connector: usize,
}

/// The synthesized assembly graph: the ordered sub-parts plus the connector edges
/// between them. Deterministic — members are in `union` source order, edges in
/// [`Design::connectors`] order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AssemblyGraph {
    /// The sub-parts, in deterministic member order. `parts[0]` is the ground.
    pub parts: Vec<SubPart>,
    /// The connector edges between sub-parts, in connector source order. A
    /// connector whose two interfaces resolve to the SAME member, or to a member
    /// that is not in `parts`, is dropped (it cannot position anything) — recorded
    /// in [`AssemblyGraph::dangling`] for diagnostics.
    pub edges: Vec<AssemblyEdge>,
    /// Connector indices that could not be mapped onto two distinct sub-parts
    /// (e.g. a self-loop, or an interface whose shape is not under any member).
    /// Kept for diagnostics; they constrain nothing.
    pub dangling: Vec<usize>,
}

impl AssemblyGraph {
    /// The number of sub-parts.
    pub fn len(&self) -> usize {
        self.parts.len()
    }

    /// Whether the graph has no sub-parts (e.g. a single-solid design with no
    /// `union`).
    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
    }

    /// The ground sub-part (member `0`), if any.
    pub fn ground(&self) -> Option<SubPart> {
        self.parts.first().copied()
    }
}

/// Build the synthesized [`AssemblyGraph`] from a [`Design`].
///
/// The deliverable's top-level members are taken from the assembly ROOT shape: a
/// `union(a, b, ...)` contributes its inputs as members (the canonical multi-part
/// assembly); any other single root is a one-member assembly. Each connector is
/// mapped to the two members that OWN its joined interfaces (an interface lives on
/// a shape; the owning member is the union member whose construction-history
/// subtree contains that shape).
///
/// Deterministic and kernel-free.
pub fn build_graph(design: &Design) -> AssemblyGraph {
    graph_over(design, top_level_members(design))
}

/// The connector graph of ONE deliverable: exactly [`build_graph`], but over the leaf
/// members under `root` (an `emit`'s shape, see [`leaf_members`]) instead of the
/// design's inferred assembly root. A design with several emitted assemblies gets one
/// graph per deliverable; connectors of the OTHER deliverables land in `dangling`. Used
/// by the per-part export so its members, names and panel nuts are the same ones the
/// assembled STEP uses.
pub fn build_graph_for(design: &Design, root: ShapeId) -> AssemblyGraph {
    graph_over(design, leaf_members(design, root))
}

/// The graph over a given member list (see [`build_graph`]).
fn graph_over(design: &Design, members: Vec<ShapeId>) -> AssemblyGraph {
    let parts: Vec<SubPart> = members
        .iter()
        .enumerate()
        .map(|(index, &shape)| SubPart { shape, index })
        .collect();

    // Map each member's full construction-history subtree to its member index, so
    // an interface on a descendant shape resolves to its owning member. Built once.
    let owner = member_owner_map(design, &members);

    let mut edges = Vec::new();
    let mut dangling = Vec::new();
    for (ci, conn) in design.connectors.iter().enumerate() {
        match (
            interface_member(design, conn.a, &owner),
            interface_member(design, conn.b, &owner),
        ) {
            (Some(a), Some(b)) if a != b => {
                edges.push(AssemblyEdge {
                    a,
                    b,
                    connector: ci,
                });
            }
            // A self-loop or an unmappable interface positions nothing.
            _ => dangling.push(ci),
        }
    }

    AssemblyGraph {
        parts,
        edges,
        dangling,
    }
}

/// The assembly's LEAF members, as shape ids in deterministic order.
///
/// If the design's deliverable root is a `union` (an `assembly(...)`), its inputs
/// are the members — and a member that is ITSELF a union (a NESTED `assembly(...)`)
/// is RECURSIVELY FLATTENED to its own leaf members, so the whole nested tree
/// reduces to a flat list of leaf shapes. The connector graph then maps every
/// connector (including the inner ones) onto these leaves via [`member_owner_map`],
/// so a nested assembly places correctly instead of collapsing one level. A single
/// non-union root (e.g. a lone `bushing`) is itself the only member; a design with
/// no shapes has no members.
fn top_level_members(design: &Design) -> Vec<ShapeId> {
    match crate::history::assembly_root(design) {
        Some(root) => leaf_members(design, root),
        None => Vec::new(),
    }
}

/// The LEAF members under `root`, in deterministic order: a `union` (what
/// `assembly(...)` builds) contributes its inputs, recursing into nested unions; any
/// other shape is a leaf (a non-union `root` is its own only member). A shape reached
/// twice counts once. The one flattening rule shared by [`build_graph`],
/// [`build_graph_for`] and the per-part export.
pub fn leaf_members(design: &Design, root: ShapeId) -> Vec<ShapeId> {
    parts_of(design, &[root])
}

/// The leaf members of all `roots`, each once.
pub fn parts_of(design: &Design, roots: &[ShapeId]) -> Vec<ShapeId> {
    let mut members = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    for &root in roots {
        flatten_union_members(design, root, &mut members, &mut seen);
    }
    members
}

/// Append the leaf members reachable from `shape`: a `union` contributes its inputs
/// (recursing into any nested `union`); any other shape is a leaf member. The
/// `seen` set guards against a cyclic IR (acyclic by construction, but this runs
/// before the checker's acyclicity guard) so it can never loop or stack-overflow.
fn flatten_union_members(
    design: &Design,
    shape: ShapeId,
    members: &mut Vec<ShapeId>,
    seen: &mut std::collections::BTreeSet<ShapeId>,
) {
    if !seen.insert(shape) {
        return;
    }
    match design.shapes.get(shape.0).map(|s| &s.kind) {
        Some(crate::ir::ShapeKind::Union) => {
            let inputs = design
                .shapes
                .get(shape.0)
                .map(|s| s.inputs.clone())
                .unwrap_or_default();
            for input in inputs {
                flatten_union_members(design, input, members, seen);
            }
        }
        _ => members.push(shape),
    }
}

/// A map from every shape id to the member index whose construction-history
/// subtree contains it, or `None` if it belongs to no member. Built by descending
/// each member's inputs. If a shape is reachable from several members (it should
/// not be in the surface's tree-shaped graphs), the FIRST member in order wins
/// (deterministic).
pub fn member_owner_map(design: &Design, members: &[ShapeId]) -> Vec<Option<usize>> {
    let mut owner = vec![None; design.shapes.len()];
    for (mi, &member) in members.iter().enumerate() {
        // Iterative DFS over the construction history; a shared node keeps its
        // first owner (we only set an unowned slot).
        let mut stack = vec![member];
        while let Some(id) = stack.pop() {
            let Some(slot) = owner.get_mut(id.0) else {
                continue;
            };
            if slot.is_some() {
                continue;
            }
            *slot = Some(mi);
            if let Some(shape) = design.shapes.get(id.0) {
                stack.extend(shape.inputs.iter().copied());
            }
        }
    }
    owner
}

/// The member index that owns the shape an interface lives on, via the precomputed
/// `owner` map. `None` if the interface index is out of range or its shape belongs
/// to no member.
fn interface_member(design: &Design, interface: usize, owner: &[Option<usize>]) -> Option<usize> {
    let iface = design.interfaces.get(interface)?;
    owner.get(iface.face.shape.0).copied().flatten()
}

/// `E0368`: a connector that joins a part of an emitted ASSEMBLY to a shape that is in
/// NO emitted deliverable (run by the `check` phase over the emitted roots and their
/// graphs, [`crate::joint::deliverable_graphs`]).
///
/// [`graph_over`] cannot map such a connector onto two members, so every graph puts it in
/// [`AssemblyGraph::dangling`] — the assembly silently loses that connection and the part
/// it was to hold stays where it was built (issue #28: a second call of a thread builder,
/// screwed but fused into nothing, left ten nuts at the origin). The rule, per connector:
///
/// - one interface lives on a member of an emitted deliverable with SEVERAL members (an
///   assembly — a lone emitted part is placed by no connector, so it loses nothing), and
/// - the other interface lives on a shape outside the construction tree of EVERY emitted
///   deliverable (fused / cut into nothing that is emitted).
///
/// Silent otherwise: a connector whose two sides are both in emitted deliverables (also
/// when they are emitted separately — it is dangling only in another emit's graph), a
/// self loop, and a connector wholly on geometry that is not emitted (it touches no
/// deliverable). The diagnostic points at the connector call, labels where the orphaned
/// shape was built, and says whether that shape is in a part that is not emitted (some
/// other shape is built from it) or is fused into / cut from nothing — then it names both
/// causes that look alike in the IR, a second builder call (a separate copy) and a whole
/// part left out of the `emit`, and both repairs.
///
/// Kernel-free and deterministic (connector order, `Vec` bitsets).
pub(crate) fn orphan_connector_diagnostics(
    design: &Design,
    roots: &[ShapeId],
    graphs: &[AssemblyGraph],
) -> Vec<Diagnostic> {
    let n = design.shapes.len();
    // `emitted[s]`: shape `s` is in the construction tree of an emitted deliverable.
    let mut emitted = vec![false; n];
    let mut stack: Vec<ShapeId> = roots.to_vec();
    while let Some(id) = stack.pop() {
        match emitted.get_mut(id.0) {
            Some(slot) if !*slot => *slot = true,
            _ => continue,
        }
        if let Some(shape) = design.shapes.get(id.0) {
            stack.extend(shape.inputs.iter().copied());
        }
    }
    // `in_assembly[s]`: `s` is in a member of an emitted deliverable with several members.
    let mut in_assembly = vec![false; n];
    for g in graphs.iter().filter(|g| g.parts.len() > 1) {
        let members: Vec<ShapeId> = g.parts.iter().map(|p| p.shape).collect();
        for (slot, owner) in in_assembly
            .iter_mut()
            .zip(member_owner_map(design, &members))
        {
            *slot |= owner.is_some();
        }
    }
    // `consumed[s]`: some other shape is built from `s` (fused, cut, moved, …).
    let mut consumed = vec![false; n];
    for s in &design.shapes {
        for input in &s.inputs {
            if let Some(slot) = consumed.get_mut(input.0) {
                *slot = true;
            }
        }
    }
    let shape_of = |iface: usize| design.interfaces.get(iface).map(|i| i.face.shape);
    let flag = |bits: &[bool], s: ShapeId| bits.get(s.0).copied().unwrap_or(false);
    let mut diags = Vec::new();
    for conn in &design.connectors {
        let (Some(sa), Some(sb)) = (shape_of(conn.a), shape_of(conn.b)) else {
            continue;
        };
        let (orphan, iface) = match (flag(&emitted, sa), flag(&emitted, sb)) {
            (true, false) if flag(&in_assembly, sa) => (sb, conn.b),
            (false, true) if flag(&in_assembly, sb) => (sa, conn.a),
            _ => continue,
        };
        let what = match conn.kind {
            ConnectorKind::Screw { .. } if iface == conn.b => {
                "its placed `printed_thread`".to_owned()
            }
            ConnectorKind::Screw { .. } => "its placed `printed_thread_hole` cutter".to_owned(),
            _ => match design.interfaces.get(iface) {
                Some(i) => format!("its interface `{}`", i.face.name),
                None => "one of its interfaces".to_owned(),
            },
        };
        let (why, fix) = if flag(&consumed, orphan) {
            (
                "is on a part that is in no emitted assembly",
                "emit that part with the assembly, or pass the shape you fused / cut into an \
                 emitted part",
            )
        } else {
            // Built into nothing: a second call of a builder function and a whole part left
            // out of the `emit` look alike here (an unconsumed shape in no emitted tree), so
            // both causes and both repairs are named.
            (
                "is fused into / cut from nothing — either a second call of a builder function \
                 (each call makes a NEW shape: a separate copy, not the feature in the part) \
                 or a whole part left out of the `emit`",
                "if it is a feature of a part, pass the shape you fused / cut into the part \
                 (bind it once with `let` and use that binding in both places); if it is a \
                 whole part, emit it with the assembly",
            )
        };
        let mut d = Diagnostic::error(
            format!(
                "this {} joins a shape that is material of no emitted part: {what} {why}, so \
                 the connector would hold nothing in place — {fix}",
                conn.kind.name()
            ),
            conn.span,
        )
        .with_code("E0368");
        if let Some(shape) = design.shapes.get(orphan.0) {
            d = d.with_label(crate::diag::Label::new(
                shape.span,
                "built here; in no emitted part",
            ));
        }
        if let Some(i) = design.interfaces.get(iface) {
            if i.span != conn.span {
                d = d.with_label(crate::diag::Label::new(
                    i.span,
                    "its interface is provided here",
                ));
            }
        }
        diags.push(d);
    }
    diags
}

// ---------------------------------------------------------------------------
// (1) The connector-derived positioning solver
// ---------------------------------------------------------------------------

/// The result of the positioning solve: each sub-part's DERIVED frame relative to
/// ground, plus any diagnostics about the connector graph. (`Debug` by hand: the mechanism
/// coordinates are rendered only when there are any, so every golden dump of a design
/// without mechanism joints is unchanged.)
#[derive(Clone, Default, PartialEq)]
pub struct SolveResult {
    /// `placements[i]` is `Some(transform)` for member `i` if it has a derived
    /// position (a connector path to ground), else `None` (disconnected — feeds the
    /// loose-part check). The ground (member `0`) is always `Some(IDENTITY)`.
    pub placements: Vec<Option<Transform>>,
    /// Members with NO connector path to ground (disconnected from the assembly).
    /// Their `placements` entry is `None`.
    pub disconnected: Vec<usize>,
    /// Whether the connector graph is OVER-CONSTRAINED / CYCLIC: a member reachable
    /// by two different connector paths (a loop in the spanning structure). Closed
    /// form cannot reconcile two derivations, so we keep the FIRST (deterministic,
    /// BFS order) and flag the redundant connectors here for a diagnostic — never
    /// loop.
    pub redundant_connectors: Vec<usize>,
    /// The MECHANISM joint coordinates the placement used, per [`Design::mech_joints`]
    /// entry (`crate::mechanism`): a driver's `at`, the loop solver's value, else `0`
    /// (the modeled pose). Empty for a design without mechanism joints.
    pub coords: Vec<Vec<f64>>,
}

impl std::fmt::Debug for SolveResult {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut d = f.debug_struct("SolveResult");
        d.field("placements", &self.placements)
            .field("disconnected", &self.disconnected)
            .field("redundant_connectors", &self.redundant_connectors);
        if !self.coords.is_empty() {
            d.field("coords", &self.coords);
        }
        d.finish()
    }
}

impl SolveResult {
    /// The derived transform of member `i`, if it has a position.
    pub fn placement(&self, i: usize) -> Option<Transform> {
        self.placements.get(i).copied().flatten()
    }
}

/// SOLVE the assembly: derive every sub-part's frame from the connector graph by
/// PROPAGATION from the ground (member `0`, identity frame).
///
/// Closed-form per connector kind — NO numeric solver, NO iteration to a fixed
/// point. We BFS outward from ground; the first connector to reach a member fixes
/// its frame via [`relative_transform`]; any later connector that reaches an
/// already-placed member is REDUNDANT (cyclic / over-constrained) and is recorded,
/// never re-solved (so the BFS always terminates). A member never reached is
/// DISCONNECTED.
///
/// The center distance for a gear mesh and the stack offset for a bolted/face mate
/// are read from the IR (gear module/teeth; the made parts' own dimensions), so
/// geometry placement and the static derivations agree by construction.
pub fn solve(design: &Design, graph: &AssemblyGraph) -> SolveResult {
    solve_walk(design, graph).0
}

/// [`solve`] plus each member's PARENT EDGE — the edge (index into `graph.edges`) whose
/// connector placed it in the walk (`None` for the ground and an unplaced member). The
/// same walk [`solve`] runs (rides, mechanism loops and tensioners included), so a
/// parametric export can map each placing connector onto a joint in datum's own order.
pub fn solve_with_parents(
    design: &Design,
    graph: &AssemblyGraph,
) -> (SolveResult, Vec<Option<usize>>) {
    solve_walk(design, graph)
}

/// [`solve`] plus each member's PARENT EDGE in the walk (index into `graph.edges`: the
/// edge that placed it; `None` for the ground and unplaced members).
///
/// RIDES (W6b, [`crate::ride`]): a ride's chain is solved as a whole before the walk (the
/// loop closed by the tensioner at the build phase), and a ride LINK is placed only by its
/// own ride connector — from the track member (or, if a link is reached first, the track
/// from it). Any other connector into a not-yet-placed link waits; it is revisited from
/// the link's side once the ride has placed it (then it is redundant, e.g. the joints
/// between consecutive links, which the ride resolves). After the walk the tensioner's
/// IDLER — with every member placed through it — is moved by the solved `t · direction`
/// (in the track's frame).
pub(crate) fn solve_walk(
    design: &Design,
    graph: &AssemblyGraph,
) -> (SolveResult, Vec<Option<usize>>) {
    if design.mech_joints.is_empty() {
        return walk_with(design, graph, &[]);
    }
    // A mechanism: its joint coordinates are solved first (drivers at their `at`, every
    // loop closed — `crate::mechanism::solve_pose`), then the walk places at them.
    let coords = crate::mechanism::solve_pose(design, graph, &[]).coords;
    walk_with(design, graph, &coords)
}

/// [`solve_walk`] at the given mechanism joint coordinates (`coords[j]` for
/// [`Design::mech_joints`]`[j]`; missing = the pose value).
pub(crate) fn walk_with(
    design: &Design,
    graph: &AssemblyGraph,
    coords: &[Vec<f64>],
) -> (SolveResult, Vec<Option<usize>>) {
    let n = graph.parts.len();
    let mut placements: Vec<Option<Transform>> = vec![None; n];
    let mut parent: Vec<Option<usize>> = vec![None; n];
    if n == 0 {
        return (SolveResult::default(), parent);
    }
    // Ground is the identity frame.
    placements[0] = Some(Transform::IDENTITY);

    // Rides: every chain solved at its build phase, and which member is whose link.
    let rides = if design.rides.is_empty() {
        Vec::new()
    } else {
        crate::ride::solve_rides(design, graph)
    };
    let ride_link = if design.rides.is_empty() {
        vec![None; n]
    } else {
        crate::ride::ride_links(design, graph)
    };

    // Adjacency: for each member, the incident edges (with the other endpoint).
    // Built deterministically from the edge list (connector source order).
    let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n]; // (other_member, edge_index)
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.a < n && e.b < n {
            adj[e.a].push((e.b, ei));
            adj[e.b].push((e.a, ei));
        }
    }

    let mut redundant = Vec::new();
    // BFS from ground. A simple FIFO queue keeps propagation order deterministic.
    let mut queue = std::collections::VecDeque::new();
    queue.push_back(0usize);
    let mut edge_used = vec![false; graph.edges.len()];
    while let Some(cur) = queue.pop_front() {
        let cur_tf = match placements[cur] {
            Some(tf) => tf,
            None => continue,
        };
        for &(other, ei) in &adj[cur] {
            if edge_used[ei] {
                continue;
            }
            if placements[other].is_some() {
                // `other` already has a frame; this edge is a redundant
                // (over-constrained) loop closure. Record it once, do not re-solve.
                edge_used[ei] = true;
                redundant.push(graph.edges[ei].connector);
                continue;
            }
            let edge = &graph.edges[ei];
            let ride_edge = design
                .connectors
                .get(edge.connector)
                .and_then(|c| c.kind.ride());
            // A ride link is placed by its own ride only (the chain is solved whole);
            // anything else into it waits until the ride has placed it.
            if let Some(r) = ride_link.get(other).copied().flatten() {
                if ride_edge.map(|(rr, _)| rr) != Some(r) {
                    continue;
                }
            }
            let rel = match ride_edge {
                Some((r, k)) => {
                    // Track → link `k` (or link → track when a link was reached first).
                    let Some(Some((_, placed))) = rides.get(r) else {
                        continue; // unsolved ride: its links stay unplaced (loose)
                    };
                    let Some(link_rel) = placed.links.get(k).copied() else {
                        continue;
                    };
                    if other == edge.b {
                        link_rel.also_finite()
                    } else {
                        link_rel.inverse().also_finite()
                    }
                }
                // The closed-form relative transform placing `other` w.r.t. `cur`.
                None => relative_transform(design, graph, edge, cur, other, coords),
            };
            edge_used[ei] = true;
            placements[other] = Some(cur_tf.compose(&rel));
            parent[other] = Some(ei);
            queue.push_back(other);
        }
    }

    // The tensioners' idlers: slide each (with everything placed through it) by `t · d`.
    for (setup, placed) in rides.iter().flatten() {
        let Some(idler) = setup.idler_member else {
            continue;
        };
        let (Some(track_tf), Some(_)) = (placements[setup.track_member], placements[idler]) else {
            continue;
        };
        // The members placed through the idler (its walk subtree). An idler that carries
        // the track is rejected by the ride diagnostics (E0751); leave it unmoved.
        let subtree = walk_subtree(graph, &parent, idler);
        if subtree.contains(&setup.track_member) {
            continue;
        }
        let d = track_tf.apply_dir(placed.idler_offset);
        let shift = Transform::translation(d[0], d[1], d[2]);
        for m in subtree {
            if let Some(tf) = placements[m] {
                placements[m] = Some(shift.compose(&tf));
            }
        }
    }

    let disconnected: Vec<usize> = (0..n).filter(|&i| placements[i].is_none()).collect();
    redundant.sort_unstable();
    redundant.dedup();
    (
        SolveResult {
            placements,
            disconnected,
            redundant_connectors: redundant,
            coords: if design.mech_joints.is_empty() {
                Vec::new()
            } else {
                crate::mechanism::full_coords(design, coords)
            },
        },
        parent,
    )
}

/// `root` and every member whose walk-parent chain passes through it, ascending.
pub(crate) fn walk_subtree(
    graph: &AssemblyGraph,
    parent: &[Option<usize>],
    root: usize,
) -> Vec<usize> {
    let n = graph.parts.len();
    let mut out = Vec::new();
    for m in 0..n {
        let mut cur = m;
        for _ in 0..=n {
            if cur == root {
                out.push(m);
                break;
            }
            let Some(ei) = parent.get(cur).copied().flatten() else {
                break;
            };
            let Some(e) = graph.edges.get(ei) else {
                break;
            };
            cur = if e.a == cur { e.b } else { e.a };
        }
    }
    out
}

/// The closed-form transform that places member `to` RELATIVE to member `from`,
/// for the connector on `edge`. This is the heart of the solver — one closed form
/// per [`ConnectorKind`], documented as engineering placement, not a general solve:
///
///  - GEAR MESH: center distance `module*(z_from + z_to)/2`, axes parallel. The two
///    gear axes are both `+Z` (the surface builds gears on `datum_z`), so the
///    placement is a pure translation along `+X` by the center distance — exactly
///    the value `center_distance(...)` reports and `ensure(...)` checks. This `+X`
///    placement is only correct for a SINGLE meshing PAIR: the IR carries no mesh
///    bearing ANGLE, so a part with more than one incident gear mesh (a 3+ gear
///    train) cannot be placed correctly here. [`gear_train_diagnostics`] DETECTS
///    that case up front and reports it, so the solver never silently mis-places a
///    multi-mesh train (each extra mesh would otherwise stack collinearly on `+X`).
///  - COAXIAL (shaft-in-bore / pin): the two axes coincide. With both parts built
///    on `+Z`, the canonical placement is the identity — the shaft slides INTO the
///    bore on the shared axis, and the remaining axial slide is an INTENDED freedom,
///    so identity (the seated/flush position) is a representative choice. NOTE /
///    LIMITATION: a coaxial mate is two solids sharing an axis (shaft inside bore),
///    so their solids LEGITIMATELY overlap — that overlap is the intended seat, not
///    a collision. The assembly-collision check therefore EXCLUDES directly-mated
///    pairs (see [`crate::assembly_collision`]) so an intended coaxial seat is never
///    a false interference. (Modeling the true axial seating offset would need the
///    bore depth / shaft shoulder, which the current IR does not carry — hence the
///    representative identity placement plus the connected-pair exclusion.)
///  - FACE-MATE: the two planar faces are made coincident — the mated part sits
///    flush ON TOP of the from-part along the shared `+Z` axis. We translate it by
///    the from-part's HEIGHT (read from the IR, like the bolted stack) so the FACES
///    are flush and the SOLIDS do not coincide. Identity here would place two
///    distinct solids fully overlapping (a false interference for every face mate),
///    which the `+Z` flush offset avoids.
///  - BOLTED: clearance holes coaxial + faces flush. Two stacked plates sit with
///    the second on top of the first along `+Z` by the first plate's height, so the
///    fastener passes through both — a pure `+Z` translation by the from-part's
///    height (read from the IR), the standard plate-stack placement.
///
/// All offsets are read from the IR (no absolute coordinates). A non-derivable
/// dimension falls back to a coincident (identity) placement rather than an error,
/// so the solver always produces a finite, deterministic frame; the collision /
/// DOF checks then catch a genuinely bad assembly.
pub(crate) fn relative_transform(
    design: &Design,
    graph: &AssemblyGraph,
    edge: &AssemblyEdge,
    from: usize,
    // `to` is the member being PLACED; for a gear mesh it is phase-rotated so a tooth
    // seats into the driver's gap (real conjugate meshing, not tip-to-tip).
    to: usize,
    // The mechanism joint coordinates (`SolveResult::coords`; empty = the pose values).
    coords: &[Vec<f64>],
) -> Transform {
    let Some(conn) = design.connectors.get(edge.connector) else {
        return Transform::IDENTITY;
    };
    // LOCATED interfaces (both sides carry a mate frame): the frames COINCIDE —
    // `rel = F_from ∘ K ∘ F_to⁻¹` — instead of the legacy `+Z` closed forms below.
    if let Some(rel) = located_relative(design, graph, edge, from, conn, coords) {
        return rel.also_finite();
    }
    match conn.kind {
        ConnectorKind::GearMesh => {
            // An explicit override (connect's 3rd arg) wins over the nominal meshing
            // distance — lets a demo place real gears apart (clearance) or close
            // (interference).
            let cd = conn
                .cd_override
                .unwrap_or_else(|| gear_center_distance(design, conn).unwrap_or(0.0));
            // Phase the placed gear so a tooth GAP faces the driver along the line of
            // centres (+X) — a tooth interleaves into the mate's gap (conjugate mesh).
            // Without this, only fortuitous tooth-count parities avoid a head-on tooth
            // collision; the phase makes ANY valid pair mesh (interference ~0).
            let phase = gear_mesh_phase(design, edge, to, conn);
            Transform {
                rot: rot_z(phase),
                trans: [cd, 0.0, 0.0],
            }
        }
        ConnectorKind::Bolted { .. } | ConnectorKind::BoltedWithWasher { .. } | ConnectorKind::FaceMate => {
            // Stack `to` flush ON TOP of `from` along +Z by the from-part's height.
            // For a BOLTED joint the fastener then passes through both flush faces;
            // for a FACE-MATE the two planar faces sit coincident with the SOLIDS
            // not overlapping (identity would place two distinct solids fully
            // coincident — a false interference for every face mate).
            let h = member_height(design, graph, from).unwrap_or(0.0);
            Transform::translation(0.0, 0.0, h)
        }
        // Coaxial: the two axes coincide; the shaft seats into the bore on the
        // shared +Z axis. The axial slide is an intended freedom, so identity (the
        // seated position) is a representative placement. The solids legitimately
        // overlap here (shaft inside bore) — the assembly-collision check excludes
        // directly-mated pairs so this intended seat is not a false interference.
        ConnectorKind::Coaxial => Transform::IDENTITY,
        // Bayonet: the COAXIAL seating pose (identity, like Coaxial) COMPOSED WITH a
        // twist Rz(lock_angle) about the connector axis — the mated part is dropped
        // in coaxially and turned to lock. The final pose MUST carry the real
        // Rz(lock_angle) rotation (it does NOT collapse to identity) so render /
        // collision / discharge see the locked orientation; the same `rot_z` helper
        // the gear-mesh arm uses builds it. (This non-identity solved rotation is why
        // the +Z insertion-ORDER solver soundly degrades to Indeterminate for a
        // bayonet — see the guard at `insertion.rs`.)
        ConnectorKind::Bayonet { lock_angle } => Transform {
            rot: rot_z(lock_angle),
            trans: [0.0, 0.0, 0.0],
        },
        // The frame-only connectors are ALWAYS located (eval rejects an un-located
        // operand with E0358), so they are placed by `located_relative` above; this
        // arm is unreachable in a well-formed design and stays a finite identity.
        ConnectorKind::Glued
        | ConnectorKind::Nested
        | ConnectorKind::PanelMount
        | ConnectorKind::Ball { .. }
        | ConnectorKind::Hinge { .. }
        | ConnectorKind::Peg { .. }
        | ConnectorKind::Lock { .. }
        // A ride link is placed from its ride's solved chain in `solve_walk`, never here.
        | ConnectorKind::Ride { .. }
        // The printed screw and the mechanism joints are always located (eval rejects
        // anything else), so `located_relative` places them.
        | ConnectorKind::Screw { .. }
        | ConnectorKind::Pivot { .. }
        | ConnectorKind::Flexure { .. }
        | ConnectorKind::Slide { .. }
        | ConnectorKind::Rail { .. }
        | ConnectorKind::PathRail { .. }
        | ConnectorKind::Rest { .. }
        | ConnectorKind::Attach
        // A dovetail's two features are always located (eval builds both frames).
        | ConnectorKind::Dovetail { .. } => Transform::IDENTITY,
    }
    .also_finite()
}

/// The row-major Z-rotation matrix for `angle` radians.
fn rot_z(angle: f64) -> [[f64; 3]; 3] {
    let (s, c) = angle.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

/// The angular phase (radians) to rotate the gear being PLACED (`to`) so a tooth
/// GAP faces the driver along the line of centres (+X) — i.e. a tooth seats into the
/// mate's gap (the real conjugate-mesh assembly position), not tip-to-tip. The driver
/// (ground) has a tooth centred on +X; the placed gear sitting at +X needs a gap
/// centred on its own −X (angle π). Gap centres are at `(k+0.5)·(2π/z)`; we rotate to
/// bring the nearest one to π — ≈0 for an odd tooth count, ±π/z for an even one.
/// Returns 0 when the placed gear's tooth count is not derivable.
fn gear_mesh_phase(design: &Design, edge: &AssemblyEdge, to: usize, conn: &Connector) -> f64 {
    use std::f64::consts::PI;
    // `edge.a` was built from `conn.a`, so the placed gear's interface is whichever
    // matches `to`.
    let to_iface = if edge.a == to { conn.a } else { conn.b };
    let Some(sig) = design.interfaces.get(to_iface).map(|i| &i.signature) else {
        return 0.0;
    };
    let Some((_module, z)) = gear_params(sig) else {
        return 0.0;
    };
    if z < 1.0 {
        return 0.0;
    }
    let pitch = 2.0 * PI / z;
    let k0 = (PI / pitch - 0.5).round();
    PI - (k0 + 0.5) * pitch
}

/// DETECT gear trains the closed-form solver cannot place correctly, returning one
/// localized [`Diagnostic`] per offending member (deterministic, member order).
///
/// The gear-mesh placement in [`relative_transform`] translates the mated gear
/// along `+X` by the center distance. That is exactly right for a single meshing
/// PAIR, but the IR carries NO mesh bearing ANGLE / direction — so a part with more
/// than one incident gear-mesh connector (a 3+ gear train: `g1—g2—g3`, or a gear
/// driving two others) cannot be placed without an angle. Rather than SILENTLY
/// stacking the extra gears collinearly along `+X` (geometrically wrong — it can
/// cause false collisions or hide real ones), we surface a clear diagnostic and let
/// the caller reject the build.
///
/// A member is flagged iff it has TWO OR MORE incident gear-mesh edges. A single
/// gear pair (`gear_pair`, `spaced_gears`, `colliding_gears`) has every gear at
/// gear-mesh degree <= 1, so it is never flagged and continues to work exactly as
/// before. Kernel-free and deterministic.
pub fn gear_train_diagnostics(design: &Design, graph: &AssemblyGraph) -> Vec<Diagnostic> {
    let n = graph.parts.len();
    let mut mesh_degree = vec![0u32; n];
    for e in &graph.edges {
        let is_mesh = design
            .connectors
            .get(e.connector)
            .map(|c| c.kind == ConnectorKind::GearMesh)
            .unwrap_or(false);
        if is_mesh {
            if e.a < n {
                mesh_degree[e.a] += 1;
            }
            if e.b < n {
                mesh_degree[e.b] += 1;
            }
        }
    }

    let mut diags = Vec::new();
    for (member, &degree) in mesh_degree.iter().enumerate() {
        // A CHAIN (idler train) — each gear meshing at most TWO neighbours, in a line
        // — places correctly: the solver puts each driven gear one center distance
        // along +X from its driver (the chain extends along the axis), and the per-mesh
        // tooth phase meshes each joint. Only a HUB — one gear meshing THREE OR MORE
        // others — needs an explicit bearing ANGLE per branch (the IR carries none), so
        // its branches would otherwise stack collinearly. Reject only that.
        if degree >= 3 {
            let shape = graph.parts[member].shape;
            // Localize on the shape's own span when available (the gear blank), else
            // a zero span — never panic.
            let span = design
                .shapes
                .get(shape.0)
                .map(|s| s.span)
                .unwrap_or(Span::new(0, 0));
            diags.push(
                Diagnostic::error(
                    format!(
                        "part #{member} meshes with {degree} gears, but a gear HUB (one gear \
                         meshing 3+ others) needs an explicit bearing angle per branch, which \
                         is not yet modeled. A gear CHAIN (each gear meshing at most two, in a \
                         line) is supported.",
                    ),
                    span,
                )
                .with_code("E0420"),
            );
        }
    }
    diags
}

/// WARN about a SOLVED gear-mesh layout that drifted OFF the mesh axis (one warning
/// per off-axis gear member, deterministic in member order).
///
/// The closed-form gear-mesh placement in [`relative_transform`] folds the meshing
/// tooth PHASE into the placement frame (a Z-rotation). An *even*-tooth driven gear
/// takes a half-tooth (±π/z) phase; when that gear is ALSO a driver further down the
/// chain, its rotated frame rotates the next gear's `+X` center offset and pushes it
/// off the axis (`dy ≠ 0`). The meshes stay interference-free (each pair keeps its
/// center distance), but the exported pose is a BENT train, not the intended straight
/// one. `build` and `verify` measure / emit that geometry, so without this warning
/// they would ship the tilt SILENTLY — only `datum assembly`'s insertion check
/// currently notices (it degrades to Indeterminate).
///
/// A single meshing PAIR's driven gear spins in place at `[cd,0,0]` (`dy = 0`), so it
/// is never flagged — the warning fires only on the genuine downstream tilt. The real
/// fix is to decouple the tooth phase from the layout transform (apply the phase as a
/// per-gear spin at lowering, keep the placement a pure `+X` translation); until then
/// this makes the limitation visible in EVERY command, not only `assembly`.
/// Kernel-free and deterministic.
pub fn layout_warnings(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
) -> Vec<Diagnostic> {
    // A member carrying a gear-mesh joint is laid out ALONG the mesh axis (the solver
    // extends a chain by `+X`, so `dy = dz = 0`). Any lateral offset beyond float
    // noise is the downstream tilt of an even-tooth driven gear.
    const OFF_AXIS_TOL: f64 = 1e-6;
    let n = graph.parts.len();
    let mut is_mesh_member = vec![false; n];
    for e in &graph.edges {
        let is_mesh = design
            .connectors
            .get(e.connector)
            .map(|c| c.kind == ConnectorKind::GearMesh)
            .unwrap_or(false);
        if is_mesh {
            if e.a < n {
                is_mesh_member[e.a] = true;
            }
            if e.b < n {
                is_mesh_member[e.b] = true;
            }
        }
    }
    let mut diags = Vec::new();
    for (member, &is_mesh) in is_mesh_member.iter().enumerate() {
        if !is_mesh {
            continue;
        }
        let Some(tf) = solved.placement(member) else {
            continue;
        };
        let [_dx, dy, dz] = tf.trans;
        if dy.abs() > OFF_AXIS_TOL || dz.abs() > OFF_AXIS_TOL {
            let shape = graph.parts[member].shape;
            let span = design
                .shapes
                .get(shape.0)
                .map(|s| s.span)
                .unwrap_or(Span::new(0, 0));
            diags.push(
                Diagnostic::warning(
                    format!(
                        "gear part #{member} is placed {dy:.3}mm off the mesh axis: an even-tooth \
                     driven gear earlier in the chain takes a half-tooth phase that tilts the \
                     closed-form layout downstream. The meshes are still interference-free, but \
                     the exported pose is a bent train, not a straight one — use odd-tooth driven \
                     gears, or await per-branch bearing angles."
                    ),
                    span,
                )
                .with_code("W0420"),
            );
        }
    }
    diags
}

/// Small extension to clamp a non-finite transform back to identity. A non-finite
/// IR dimension should be impossible (the units layer keeps values finite), but a
/// non-finite transform must NEVER propagate — it would FAULT OCCT in the collision
/// stage. Defense in depth.
trait AlsoFinite {
    fn also_finite(self) -> Self;
}
impl AlsoFinite for Transform {
    fn also_finite(self) -> Self {
        if self.is_finite() {
            self
        } else {
            Transform::IDENTITY
        }
    }
}

/// The gear-mesh center distance `module*(z_a + z_b)/2` from a [`Connector`]'s two
/// `GearMesh` interface signatures (mm). `None` if either side is not a gear mesh
/// with length-dimensioned module values.
fn gear_center_distance(design: &Design, conn: &Connector) -> Option<f64> {
    let sig_a = &design.interfaces.get(conn.a)?.signature;
    let sig_b = &design.interfaces.get(conn.b)?.signature;
    let (ma, za) = gear_params(sig_a)?;
    let (mb, zb) = gear_params(sig_b)?;
    Some((ma * za + mb * zb) / 2.0)
}

/// `(module_mm, teeth)` from a `GearMesh` signature whose module is a length.
fn gear_params(sig: &Signature) -> Option<(f64, f64)> {
    match sig {
        Signature::GearMesh { module, teeth, .. }
            if module.dim == crate::units::Dimension::Length =>
        {
            Some((module.value, teeth.value))
        }
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// Located interfaces (mate frames)
// ---------------------------------------------------------------------------

/// The transform `T` mapping the coordinates of `target` (a shape in `member`'s
/// construction history) into `member`'s coordinates, so a frame `F` expressed in
/// `target` is `T ∘ F` in the member. Composes every `move`/`rotate` on the way
/// down; frame-preserving ops pass through. Computed by a forward pass over shape
/// ids (an input always has a smaller id than its consumer), so it is iterative and
/// bounded. `Err` when `target` is reached only through a pattern (its copies sit at
/// different poses) or a `mirror` (it flips handedness), through two operands with
/// DIFFERENT transforms (ambiguous), or not at all.
pub(crate) fn path_transform(
    design: &Design,
    member: ShapeId,
    target: ShapeId,
) -> Result<Transform, String> {
    #[derive(Clone)]
    enum Reach {
        No,
        Yes(Transform),
        Bad(String),
    }
    if member == target {
        return Ok(Transform::IDENTITY);
    }
    if target.0 > member.0 || member.0 >= design.shapes.len() {
        return Err("the interface's shape is not part of this member's construction".into());
    }
    // Only this interval can lie on a path from target to member. In a large
    // assembly a late member often wraps an immediately preceding shape.
    let mut reach = vec![Reach::No; member.0 - target.0 + 1];
    reach[0] = Reach::Yes(Transform::IDENTITY);
    for id in (target.0 + 1)..=member.0 {
        let shape = &design.shapes[id];
        let mut found: Option<Transform> = None;
        let mut bad: Option<String> = None;
        for inp in &shape.inputs {
            match inp.0.checked_sub(target.0).and_then(|i| reach.get(i)) {
                Some(Reach::Yes(t)) => match found {
                    None => found = Some(*t),
                    Some(prev) if !transforms_agree(&prev, t) => {
                        bad = Some(
                            "the interface's shape is reached through two operands with \
                             different transforms, so its frame is ambiguous"
                                .into(),
                        )
                    }
                    Some(_) => {}
                },
                Some(Reach::Bad(e)) => bad = Some(e.clone()),
                _ => {}
            }
        }
        reach[id - target.0] = match (bad, found) {
            (Some(e), _) => Reach::Bad(e),
            (None, None) => Reach::No,
            (None, Some(t)) => match &shape.kind {
                crate::ir::ShapeKind::Translate { dx, dy, dz } => {
                    Reach::Yes(Transform::translation(dx.value, dy.value, dz.value).compose(&t))
                }
                crate::ir::ShapeKind::Rotate {
                    ax, ay, az, angle, ..
                } => match Transform::rotation(ax.value, ay.value, az.value, angle.value) {
                    Some(r) => Reach::Yes(r.compose(&t)),
                    None => Reach::Bad("a `rotate` on the way has a zero axis".into()),
                },
                // A pattern places COPIES of its input at several poses: no single frame.
                // (A `union` inside a member keeps each input where it is — like a `fuse` —
                // so it is transparent; a shape reached through two of its inputs at
                // different poses is caught by the `found` comparison above.)
                crate::ir::ShapeKind::LinearPattern { .. }
                | crate::ir::ShapeKind::CircularPattern { .. } => Reach::Bad(
                    "the interface's shape sits inside a pattern of this member, whose copies \
                     have no single frame"
                        .into(),
                ),
                crate::ir::ShapeKind::Mirror { .. } => Reach::Bad(
                    "the interface's shape sits inside a `mirror` of this member, whose \
                     reflection flips handedness, so it has no rigid mate frame"
                        .into(),
                ),
                _ => Reach::Yes(t),
            },
        };
    }
    match &reach[member.0 - target.0] {
        Reach::Yes(t) => Ok(*t),
        Reach::Bad(e) => Err(e.clone()),
        Reach::No => Err("the interface's shape is not part of this member's construction".into()),
    }
}

/// Whether two transforms agree within float noise (rotation entries 1e-9, offsets
/// 1e-6 mm).
fn transforms_agree(a: &Transform, b: &Transform) -> bool {
    a.rot
        .iter()
        .flatten()
        .zip(b.rot.iter().flatten())
        .all(|(x, y)| (x - y).abs() <= 1e-9)
        && a.trans
            .iter()
            .zip(b.trans.iter())
            .all(|(x, y)| (x - y).abs() <= 1e-6)
}

/// The mate frame of interface `iface` expressed in the coordinates of the member
/// whose root shape is `member_shape`: `path_transform(member, face.shape) ∘ F`.
/// `Ok(None)` for an un-located interface.
pub fn interface_member_frame(
    design: &Design,
    iface: usize,
    member_shape: ShapeId,
) -> Result<Option<Transform>, String> {
    let Some(i) = design.interfaces.get(iface) else {
        return Ok(None);
    };
    let Some(frame) = i.frame else {
        return Ok(None);
    };
    let path = path_transform(design, member_shape, i.face.shape)?;
    Ok(Some(path.compose(&Transform::from_frame(&frame))))
}

/// Whether a connector joins two LOCATED interfaces (both carry a mate frame) and
/// is a kind that places by frames (every kind but the gear mesh, which is placed
/// by its center distance — eval rejects a located gear mesh, `E0358`).
pub fn connector_is_located(design: &Design, conn: &Connector) -> bool {
    conn.kind != ConnectorKind::GearMesh
        && design
            .interfaces
            .get(conn.a)
            .is_some_and(|i| i.frame.is_some())
        && design
            .interfaces
            .get(conn.b)
            .is_some_and(|i| i.frame.is_some())
}

/// The connector's twist `K` between the two coincident frames, oriented a → b:
/// `Rz(lock)` for a bayonet, a mechanism joint's motion at its pose coordinate
/// ([`joint_motion`] at [`crate::mechanism::pose_value`]), the identity for every other
/// located kind.
pub(crate) fn located_twist(design: &Design, conn: &Connector, coords: &[Vec<f64>]) -> Transform {
    match conn.kind {
        ConnectorKind::Bayonet { lock_angle } => Transform {
            rot: rot_z(lock_angle),
            trans: [0.0, 0.0, 0.0],
        },
        k => match k.mech_joint() {
            Some(j) => match coords.get(j) {
                Some(q) => crate::mechanism::joint_motion(design, j, q),
                None => crate::mechanism::joint_motion(
                    design,
                    j,
                    &crate::mechanism::pose_value(design, j),
                ),
            },
            None => Transform::IDENTITY,
        },
    }
}

/// The two interfaces of `edge`'s connector as `(on_from, on_to)` — `edge.a` was
/// built from `conn.a`, so the side matching `from` decides the order — plus
/// whether `from` is the connector's FIRST (`a`) operand.
fn edge_sides(edge: &AssemblyEdge, from: usize, conn: &Connector) -> (usize, usize, bool) {
    if edge.a == from {
        (conn.a, conn.b, true)
    } else {
        (conn.b, conn.a, false)
    }
}

/// The located relative transform placing the `to` member w.r.t. `from` for a
/// connector joining two located interfaces: the frames COINCIDE (up to the
/// connector twist `K`). `W_b = W_a ∘ K` ⇒ `rel(a→b) = F_a ∘ K ∘ F_b⁻¹` and
/// `rel(b→a) = F_b ∘ K⁻¹ ∘ F_a⁻¹`. `None` when the connector is not located or a
/// frame cannot be derived (those are reported by [`frame_diagnostics`]; the
/// callers reject before geometry is built).
pub(crate) fn located_relative(
    design: &Design,
    graph: &AssemblyGraph,
    edge: &AssemblyEdge,
    from: usize,
    conn: &Connector,
    coords: &[Vec<f64>],
) -> Option<Transform> {
    if !connector_is_located(design, conn) {
        return None;
    }
    let to = if edge.a == from { edge.b } else { edge.a };
    let (i_from, i_to, from_is_a) = edge_sides(edge, from, conn);
    let f_from = interface_member_frame(design, i_from, graph.parts.get(from)?.shape).ok()??;
    let f_to = interface_member_frame(design, i_to, graph.parts.get(to)?.shape).ok()??;
    let k = located_twist(design, conn, coords);
    let k = if from_is_a { k } else { k.inverse() };
    Some(f_from.compose(&k).compose(&f_to.inverse()))
}

/// The WORLD-space mate frame of member `member`'s side of a located connector
/// (`placement ∘ F`), or `None` when un-located / unplaced / underivable.
pub fn world_interface_frame(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    iface: usize,
    member: usize,
) -> Option<Transform> {
    let place = solved.placement(member)?;
    let f = interface_member_frame(design, iface, graph.parts.get(member)?.shape).ok()??;
    Some(place.compose(&f))
}

/// The BFS parent EDGE (index into `graph.edges`) of each member, propagating from
/// ground exactly as [`solve`] does: the first edge to reach a member placed it.
/// `None` for the ground and for a disconnected member. Deterministic.
pub fn parent_edges(graph: &AssemblyGraph) -> Vec<Option<usize>> {
    let n = graph.parts.len();
    let mut parent = vec![None; n];
    if n == 0 {
        return parent;
    }
    let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.a < n && e.b < n {
            adj[e.a].push((e.b, ei));
            adj[e.b].push((e.a, ei));
        }
    }
    let mut placed = vec![false; n];
    placed[0] = true;
    let mut queue = std::collections::VecDeque::new();
    queue.push_back(0usize);
    while let Some(cur) = queue.pop_front() {
        for &(other, ei) in &adj[cur] {
            if placed[other] {
                continue;
            }
            placed[other] = true;
            parent[other] = Some(ei);
            queue.push_back(other);
        }
    }
    parent
}

/// The WORLD unit direction member `member` is WITHDRAWN along (the reverse of how
/// it is inserted), read from its BFS parent edge when that connector is LOCATED:
/// the part body lies on the mate frame's `+Z` side, so the connector's second
/// operand withdraws along `+Z`, its first along `−Z`. `None` for the ground, an
/// un-located parent edge, or an underivable frame.
pub fn located_withdrawal_axis(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    parents: &[Option<usize>],
    member: usize,
) -> Option<[f64; 3]> {
    let edge = graph.edges.get(parents.get(member).copied().flatten()?)?;
    let conn = design.connectors.get(edge.connector)?;
    if !connector_is_located(design, conn) {
        return None;
    }
    let (iface, is_b) = if edge.b == member {
        (conn.b, true)
    } else {
        (conn.a, false)
    };
    let z = world_interface_frame(design, graph, solved, iface, member)?.z_axis();
    Some(if is_b { z } else { [-z[0], -z[1], -z[2]] })
}

/// The WORLD frame of a frame `local` given in the modelling coordinates of `shape`,
/// carried through the member that owns `shape` and that member's solved placement —
/// `None` when the shape belongs to no member or the path / placement is underivable.
pub(crate) fn shape_world_frame(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    shape: ShapeId,
    local: &Transform,
) -> Option<Transform> {
    // The owner map of THIS graph's members (a per-deliverable graph,
    // [`build_graph_for`], has its own member indices; for [`build_graph`] it is the
    // design root's map).
    let members: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).collect();
    let owner = member_owner_map(design, &members);
    let m = owner.get(shape.0).copied().flatten()?;
    let member_shape = graph.parts.get(m)?.shape;
    let path = path_transform(design, member_shape, shape).ok()?;
    Some(solved.placement(m)?.compose(&path).compose(local))
}

/// The member index that owns interface `iface` in this graph (or `None`).
pub fn interface_owner(design: &Design, iface: usize) -> Option<usize> {
    let owner = member_owner_map(design, &top_level_members(design));
    interface_member(design, iface, &owner)
}

/// Kernel-free diagnostics for LOCATED connectors, in connector order:
///
///  - `E0364` — a located interface's frame cannot be carried into its member
///    (the interface sits inside a pattern or a `mirror` of the member, or is reached
///    through two operands with different transforms);
///  - `E0365` — a REDUNDANT (loop-closing) located connector does not agree with the
///    placement the first connector path derived: its two mate frames are not
///    coincident in the solved assembly (a mis-placed hole in a bolt pattern, a
///    pocket that does not line up). Origins must agree within 1 µm and the mate
///    axes within 1e-6 rad; the spin about the mate axis is NOT compared (a round
///    hole's locator X axis is arbitrary).
///
/// Never silent: either is a hard error the check phase and the lowering surface.
pub fn frame_diagnostics(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
) -> Vec<Diagnostic> {
    let mut diags = connector_frame_diagnostics(design, graph, solved);
    if crate::ride::ride_in_graph(design, graph).is_some() {
        diags.extend(crate::ride::ride_diagnostics(design, graph));
    }
    diags
}

/// Frame and range diagnostics for the connector graph. Entry compilation validates
/// rides separately, using the emitted deliverables as the scopes.
pub(crate) fn connector_frame_diagnostics(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
) -> Vec<Diagnostic> {
    let mut diags = Vec::new();
    let mut reported_iface: Vec<usize> = Vec::new();
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        // A ride's frames are the members' own (its placement is the solved chain's);
        // a ride that cannot be resolved is the ride diagnostics' E0751.
        if !connector_is_located(design, conn) || conn.kind.ride().is_some() {
            continue;
        }
        for (iface, member) in [(conn.a, e.a), (conn.b, e.b)] {
            let Some(part) = graph.parts.get(member) else {
                continue;
            };
            if let Err(why) = interface_member_frame(design, iface, part.shape) {
                if !reported_iface.contains(&iface) {
                    reported_iface.push(iface);
                    let i = &design.interfaces[iface];
                    diags.push(
                        Diagnostic::error(
                            format!(
                                "the mate frame of interface `{}` cannot be carried into its \
                                 assembly member: {why}. Provide the interface on the member's \
                                 final solid (with the locator transformed the same way)",
                                i.face.name
                            ),
                            i.span,
                        )
                        .with_code("E0364"),
                    );
                }
            }
        }
    }
    // A non-ground member held by BOTH located and un-located connectors has no
    // coherent placement (frames vs the legacy +Z stack) or DOF frame: reject.
    for member in 1..graph.parts.len() {
        let mut located = false;
        let mut legacy: Option<&Connector> = None;
        for e in graph
            .edges
            .iter()
            .filter(|e| e.a == member || e.b == member)
        {
            if let Some(c) = design.connectors.get(e.connector) {
                // A ride places its links from the solved chain (neither frames nor the
                // legacy stack), so it mixes with either kind.
                if c.kind.ride().is_some() {
                    continue;
                }
                if connector_is_located(design, c) {
                    located = true;
                } else if legacy.is_none() {
                    legacy = Some(c);
                }
            }
        }
        if let (true, Some(c)) = (located, legacy) {
            diags.push(
                Diagnostic::error(
                    format!(
                        "part #{member} is joined by both located (frame-mated) and un-located \
                         (legacy +Z stack) connectors; give every interface of this part a \
                         locator, or none"
                    ),
                    c.span,
                )
                .with_code("E0358"),
            );
        }
    }
    if !diags.is_empty() {
        return diags;
    }
    // The joints a ride resolves (consecutive links, both placed by the ride) are
    // articulated by design: checked by the ride (E0756 / `simulate --motion`), not here.
    let ride_joints = if design.rides.is_empty() {
        Vec::new()
    } else {
        crate::ride::ride_resolved_joints(design, graph)
    };
    for &ci in &solved.redundant_connectors {
        let Some(conn) = design.connectors.get(ci) else {
            continue;
        };
        if !connector_is_located(design, conn)
            || conn.kind.ride().is_some()
            || ride_joints.contains(&ci)
        {
            continue;
        }
        // A printed screw or a mechanism joint closing a loop: its constrained
        // directions only (a slide's travel, a pivot's turn, a rest's in-plane pose are
        // free) — the mechanism's loop closure, `E0776`.
        if conn.kind.screw().is_some() || conn.kind.mech_joint().is_some() {
            if let Some(d) = mechanism_closure_diagnostic(design, graph, solved, ci) {
                diags.push(d);
            }
            continue;
        }
        let Some(edge) = graph.edges.iter().find(|e| e.connector == ci) else {
            continue;
        };
        let (Some(wa), Some(wb)) = (
            world_interface_frame(design, graph, solved, conn.a, edge.a),
            world_interface_frame(design, graph, solved, conn.b, edge.b),
        ) else {
            continue;
        };
        let want = wa.compose(&located_twist(design, conn, &solved.coords));
        let d = [
            want.trans[0] - wb.trans[0],
            want.trans[1] - wb.trans[1],
            want.trans[2] - wb.trans[2],
        ];
        let off = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        let (za, zb) = (want.z_axis(), wb.z_axis());
        let dot = (za[0] * zb[0] + za[1] * zb[1] + za[2] * zb[2]).clamp(-1.0, 1.0);
        let mut tilt = dot.acos();
        // A BOND fixes the full orientation: compare the spin too (the relative
        // rotation angle), not just the axis.
        if conn.kind == ConnectorKind::Glued {
            if let Some((_, a)) = want.inverse().compose(&wb).axis_angle() {
                tilt = tilt.max(a);
            }
        }
        if off > 1e-3 || tilt > 1e-6 {
            let name = |i: usize| {
                design
                    .interfaces
                    .get(i)
                    .map(|x| x.face.name.clone())
                    .unwrap_or_default()
            };
            diags.push(
                Diagnostic::error(
                    format!(
                        "`{}` / `{}` do not line up in the assembled pose: this connector is \
                         redundant (the part is already placed by an earlier connector) and its \
                         two mate frames are {:.4}mm apart with axes {:.4}° apart. Move the \
                         feature (or its locator) so the mates coincide",
                        name(conn.a),
                        name(conn.b),
                        off,
                        tilt.to_degrees()
                    ),
                    conn.span,
                )
                .with_code("E0365"),
            );
        }
    }
    diags.extend(crate::mechanism::range_diagnostics(design, graph, solved));
    if !design.rack_drives.is_empty() {
        diags.extend(crate::mechanism::rack_drive_diagnostics(
            design, graph, solved,
        ));
    }
    diags
}

/// `E0776` for a loop-closing printed screw / mechanism joint that does not close in the
/// solved pose (see [`crate::mechanism::closure_residual`]); `None` when it closes within
/// 1 µm and 1e-6 rad.
fn mechanism_closure_diagnostic(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    ci: usize,
) -> Option<Diagnostic> {
    let conn = design.connectors.get(ci)?;
    let edge = graph.edges.iter().find(|e| e.connector == ci)?;
    let wa = world_interface_frame(design, graph, solved, conn.a, edge.a)?;
    let wb = world_interface_frame(design, graph, solved, conn.b, edge.b)?;
    let k = if let ConnectorKind::Flexure { joint } = conn.kind {
        let local = wa.inverse().compose(&wb);
        let measured = local.rot[1][0].atan2(local.rot[0][0]);
        let angle = design
            .mech_joints
            .get(joint)
            .and_then(|j| j.at)
            .unwrap_or(measured);
        crate::mechanism::joint_motion(design, joint, &[angle])
    } else if let ConnectorKind::PathRail { joint } = conn.kind {
        // The travel its frames show (or its driver): only the rest is a closure error.
        let spec = design.mech_joints.get(joint)?;
        let crate::ir::MechKind::PathRail { rail } = spec.kind else {
            return None;
        };
        let path = design.path_rails.get(rail)?;
        let e = wa.inverse().compose(&wb);
        let u = path.coordinate(&e, spec.at.unwrap_or(e.trans[2]));
        crate::mechanism::joint_motion(design, joint, &[u])
    } else {
        located_twist(design, conn, &solved.coords)
    };
    let want = wa.compose(&k);
    let (off, ang) = crate::mechanism::closure_residual(conn.kind, &want, &wb);
    let name = |i: usize| {
        design
            .interfaces
            .get(i)
            .map(|x| x.face.name.clone())
            .unwrap_or_default()
    };
    if off <= 1e-3 && ang <= 1e-6 {
        return driver_conflict_diagnostic(design, graph, solved, ci, &want, &wb);
    }
    Some(
        Diagnostic::error(
            format!(
                "this {} closes a loop that does not close: `{}` / `{}` are {:.4}mm and {:.4}° \
                 apart in the assembled pose, in the directions the connector holds. Check the \
                 poses (`at`) and the feature positions so the loop can close",
                conn.kind.name(),
                name(conn.a),
                name(conn.b),
                off,
                ang.to_degrees()
            ),
            conn.span,
        )
        .with_code("E0776"),
    )
}

/// `E0776` for a loop-closing pivot / slide / rail with a pose `at` (a DRIVER) that its
/// loop does not let it reach: the loop closes in the directions the joint holds, but the
/// joint sits at another coordinate than its `at` — the drivers conflict (two coaxial
/// pivots between the same parts at 0° and 45°), and the build would use a pose that
/// violates one of them. `want` = the first operand's frame turned / moved by the `at`,
/// `wb` = the second operand's frame as placed. Names the loop's other drivers (else the
/// connectors that place the loop). `None` when it sits at its `at` within 1 µm / 1e-6 rad.
fn driver_conflict_diagnostic(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    ci: usize,
    want: &Transform,
    wb: &Transform,
) -> Option<Diagnostic> {
    use crate::ir::MechKind;
    let conn = design.connectors.get(ci)?;
    let edge = graph.edges.iter().find(|e| e.connector == ci)?;
    let spec = design.mech_joints.get(conn.kind.mech_joint()?)?;
    let at = spec.at?;
    // The coordinate's error: `(W_a·K(at))⁻¹·W_b` is the joint's own motion past its `at`.
    let e = want.inverse().compose(wb);
    let (err, show): (f64, fn(f64) -> String) = match spec.kind {
        MechKind::Pivot | MechKind::Flexure { .. } => (e.rot[1][0].atan2(e.rot[0][0]), |v| {
            format!("{:.3}°", v.to_degrees())
        }),
        MechKind::Slide | MechKind::Rail => (e.trans[2], |v| format!("{v:.4}mm")),
        // `want` holds the travel at `at` already: what is left is the travel past it.
        MechKind::PathRail { rail } => {
            let r = design.path_rails.get(rail)?;
            let wa = world_interface_frame(design, graph, solved, conn.a, edge.a)?;
            let u = r.coordinate(&wa.inverse().compose(wb), at);
            let err = u - at;
            let _ = &e;
            let shown = r.shown(at);
            if !err.is_finite() || err.abs() <= 1e-3 {
                return None;
            }
            let name = |i: usize| {
                design
                    .interfaces
                    .get(i)
                    .map(|x| x.face.name.clone())
                    .unwrap_or_default()
            };
            return Some(
                Diagnostic::error(
                    format!(
                        "the pose (`at` s = {shown:.4}mm) of this rail_along `{}` / `{}` \
                         conflicts with its loop: the loop closes only with the carriage at s = \
                         {:.4}mm — a build at that pose would violate this driver. Give the \
                         drivers of one loop poses that agree, or drop one `at`",
                        name(conn.a),
                        name(conn.b),
                        shown + err
                    ),
                    conn.span,
                )
                .with_code("E0776"),
            );
        }
        // A rest's pose is not a driver.
        MechKind::Rest => return None,
    };
    let tol = if spec.kind.is_angular() { 1e-6 } else { 1e-3 };
    if !err.is_finite() || err.abs() <= tol {
        return None;
    }
    let name = |i: usize| {
        design
            .interfaces
            .get(i)
            .map(|x| x.face.name.clone())
            .unwrap_or_default()
    };
    // The loop: the walk's tree paths from both members to the ground, without their
    // common part.
    let (_, parent) = walk_with(design, graph, &solved.coords);
    let to_ground = |mut m: usize| -> Vec<usize> {
        let mut out = Vec::new();
        while let Some(ei) = parent.get(m).copied().flatten() {
            if out.contains(&ei) || out.len() > graph.edges.len() {
                break;
            }
            out.push(ei);
            let Some(pe) = graph.edges.get(ei) else { break };
            m = if pe.a == m { pe.b } else { pe.a };
        }
        out
    };
    let (pa, pb) = (to_ground(edge.a), to_ground(edge.b));
    let mut path: Vec<usize> = pa
        .iter()
        .filter(|x| !pb.contains(x))
        .chain(pb.iter().filter(|x| !pa.contains(x)))
        .filter_map(|&ei| graph.edges.get(ei).map(|pe| pe.connector))
        .collect();
    path.sort_unstable();
    path.dedup();
    let driver_of = |c: &Connector| {
        let s = design.mech_joints.get(c.kind.mech_joint()?)?;
        if s.kind == MechKind::Rest {
            return None;
        }
        s.at.map(|a| (s.kind, a))
    };
    let drivers: Vec<usize> = path
        .iter()
        .copied()
        .filter(|&c| design.connectors.get(c).and_then(driver_of).is_some())
        .collect();
    let others = if drivers.is_empty() { path } else { drivers };
    let others: Vec<&Connector> = others
        .iter()
        .filter_map(|&c| design.connectors.get(c))
        .take(3)
        .collect();
    let listed: Vec<String> = others
        .iter()
        .map(|c| match driver_of(c) {
            Some((k, a)) => format!(
                "the {} `{}` / `{}` (`at` {})",
                c.kind.name(),
                name(c.a),
                name(c.b),
                if k.is_angular() {
                    format!("{:.3}°", a.to_degrees())
                } else {
                    format!("{a:.4}mm")
                }
            ),
            None => format!("the {} `{}` / `{}`", c.kind.name(), name(c.a), name(c.b)),
        })
        .collect();
    let by = match listed.len() {
        0 => "the connectors of its loop place".to_string(),
        1 => format!("{} places", listed[0]),
        _ => format!("{} place", listed.join(", ")),
    };
    let mut d = Diagnostic::error(
        format!(
            "the pose (`at` {}) of this {} `{}` / `{}` conflicts with its loop: the loop closes \
             only with it at {}, as {by} it — a build at that pose would violate this driver. \
             Give the drivers of one loop poses that agree, or drop one `at`",
            show(at),
            conn.kind.name(),
            name(conn.a),
            name(conn.b),
            show(at + err),
        ),
        conn.span,
    )
    .with_code("E0776");
    for c in others {
        d = d.with_label(crate::diag::Label::new(
            c.span,
            format!("this {} fixes the loop's pose", c.kind.name()),
        ));
    }
    Some(d)
}

/// The intrinsic axial height (mm) of a member's solid, read from the IR — the stack
/// offset a bolted joint uses. Read via the CONSERVATIVE [`crate::history::shape_height`]
/// (a Z-rotated or identity-moved member reports its intrinsic height; a non-identity
/// `move` / `union` / import returns `None`). `None` if no height is readable.
fn member_height(design: &Design, graph: &AssemblyGraph, member: usize) -> Option<f64> {
    let part = graph.parts.get(member)?;
    crate::history::shape_height(design, part.shape)
}

// ---------------------------------------------------------------------------
// (2) The no-loose-parts (DOF) check
// ---------------------------------------------------------------------------

/// Why a sub-part is flagged loose.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LooseReason {
    /// The part has no connector at all / no path to ground — it floats free.
    NoGroundPath,
    /// The part is connected but retains residual UNDECLARED free DOF (the union of
    /// its connectors' removed DOF, minus declared intentional freedoms, leaves
    /// some of the six rigid-body DOF free).
    ResidualFreedom,
    /// The part is held by one or more `nest` connectors whose OUT-of-pocket lift
    /// and/or spin about the nest axis is the ONLY remaining freedom. That is not yet
    /// a pass: [`crate::retention::prove_retention`] must PROVE each
    /// [`RetentionClaim`] with real geometry. Until it does the part counts as loose
    /// (fail-safe: a caller that skips the proof never sees a false pass).
    PendingRetention,
    /// A `nest`'s lift or spin claim was DISPROVEN: nothing constrained blocks the
    /// part from lifting out (or turning) — `E0366`.
    Unretained,
    /// A `pivot`'s / `slide`'s / `rail`'s slide-off claim was DISPROVEN: nothing
    /// constrained stops the part sliding off its pin / guide along the axis — `E0366`.
    SlidesOff,
}

impl LooseReason {
    /// A short, stable label for reports.
    pub fn label(self) -> &'static str {
        match self {
            LooseReason::NoGroundPath => "no path to ground",
            LooseReason::ResidualFreedom => "residual free motion",
            LooseReason::PendingRetention => "nest retention not yet proven",
            LooseReason::Unretained => "not retained in its nest",
            LooseReason::SlidesOff => "free to slide off its pin / guide",
        }
    }
}

/// What a nest leaves free that geometry must rule out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClaimKind {
    /// Lifting OUT of the pocket along the (signed, world) extraction axis.
    Lift,
    /// Spinning about the nest axis through the frame origin.
    Spin,
    /// Sliding OFF a pin / guide along the (signed, world) joint axis: a `pivot`'s hub or
    /// a `slide` / `rail` carriage must be stopped in BOTH directions by constrained
    /// members (the pin's own part may stop it — a shoulder screw's head does).
    Axial,
    /// Running OFF THE END of its path: a `rail_along` carriage travelling past its range
    /// (`axis` the world tangent at its pose, the sense of travel: `+` toward `hi`) must
    /// be stopped by its track's body before it leaves the path, and held in its guide
    /// (captured across the path) on the way ([`crate::retention`]). Made by the TRACK when it
    /// travels over a carriage that holds without it: `axis` is then the way the track moves,
    /// so its carriage comes to the path's other end.
    Travel,
}

/// One retention obligation a `nest` leaves on a member: the motion that must be
/// shown BLOCKED by geometry (lift: another constrained member sits in the way;
/// spin: the part is axisymmetric about the axis or form-locked by its pocket).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RetentionClaim {
    /// The `nest` connector (index into [`Design::connectors`]).
    pub connector: usize,
    /// Lift or spin.
    pub kind: ClaimKind,
    /// The WORLD unit axis: for a lift, the direction the part would move OUT of its
    /// pocket; for a spin, the nest axis.
    pub axis: [f64; 3],
    /// The WORLD frame origin (a point on the spin axis / the pocket floor).
    pub point: [f64; 3],
    /// The nest partner member (the other side of the connector).
    pub partner: usize,
}

/// One flagged sub-part: which member, why, and the residual free DOF (for the
/// `ResidualFreedom` case; empty for `NoGroundPath`).
#[derive(Clone, Debug, PartialEq)]
pub struct LoosePart {
    /// The member index that is loose.
    pub member: usize,
    /// The shape the member was built from (for localizing a diagnostic).
    pub shape: ShapeId,
    /// Why it is loose.
    pub reason: LooseReason,
    /// The residual UNDECLARED free DOF, for `ResidualFreedom` (connector-local
    /// labels for a legacy member; for a LOCATED member the world-frame rank
    /// analysis reports `ALL` minus the rank and spells the motion in `detail`).
    pub residual: DofSet,
    /// A human detail line (located members: the free motion in world terms; nest
    /// claims: what must be / was not proven). `None` for the legacy reasons.
    pub detail: Option<String>,
    /// The nest retention claims left to PROVE ([`LooseReason::PendingRetention`]).
    pub claims: Vec<RetentionClaim>,
}

/// The outcome of the no-loose-parts check over an assembly.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LooseReport {
    /// The flagged sub-parts, in member order (deterministic).
    pub loose: Vec<LoosePart>,
}

impl LooseReport {
    /// Whether any sub-part is loose — INCLUDING a nest whose retention is still
    /// unproven (fail-safe). The CLI exits nonzero iff this holds.
    pub fn has_loose(&self) -> bool {
        !self.loose.is_empty()
    }

    /// Whether any sub-part is DEFINITELY loose (anything but a pending nest
    /// retention proof). Pending parts only are an INDETERMINATE result (exit 3).
    pub fn has_definite_loose(&self) -> bool {
        self.loose
            .iter()
            .any(|l| l.reason != LooseReason::PendingRetention)
    }

    /// Whether any part still waits for a retention proof.
    pub fn has_pending(&self) -> bool {
        self.loose
            .iter()
            .any(|l| l.reason == LooseReason::PendingRetention)
    }
}

/// The NO-LOOSE-PARTS check (an engineering DOF approximation — see the module
/// docs). For each NON-ground sub-part:
///
///  - if it has no connector path to ground ([`SolveResult::disconnected`]), it is
///    loose with reason [`LooseReason::NoGroundPath`];
///  - otherwise, aggregate the DOF its incident connectors REMOVE (set-union),
///    subtract the connectors' declared INTENTIONAL freedoms, and if any of the six
///    rigid-body DOF remain UNDECLARED-free, flag it [`LooseReason::ResidualFreedom`]
///    with that residual set.
///
/// CRITICAL safety direction: we never FALSE-PASS a genuinely loose part. A part
/// with a single coaxial mate (which removes only 4 of 6 DOF, leaving an
/// UNDECLARED axial slide + spin) IS flagged — that is correct: a pin free to slide
/// out and spin is loose unless those freedoms are declared intentional. A correctly
/// meshed gear (whose `GearMesh` connector declares its spin intentional) is NOT
/// flagged. The ground is never loose (it defines the frame).
pub fn loose_parts(design: &Design, graph: &AssemblyGraph, solved: &SolveResult) -> LooseReport {
    loose_parts_with_preload(design, graph, solved, &[])
}

/// Account for verified normal preload without altering connector connectivity
/// or the mandatory mechanical proofs for a pin or rail.
pub fn loose_parts_with_preload(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    stops: &[crate::spring_statics::VerifiedStop],
) -> LooseReport {
    let n = graph.parts.len();
    let mut loose = Vec::new();

    // Per-member aggregate of removed DOF and declared intentional freedoms, plus
    // the DISTINCT interface attachment LOCATIONS the member's connectors mate at
    // (NOT a raw edge count — see the anti-spin credit below).
    let mut removed = vec![DofSet::EMPTY; n];
    let mut intended = vec![DofSet::EMPTY; n];
    let mut edge_count = vec![0u32; n];
    // The set of distinct interface attachment locations per member, in member
    // order. A location is the `FaceRef` (owning shape + symbolic face name) the
    // connector mates to on THIS member's side — two connectors at the same
    // `FaceRef` are collinear (the same axis); two at different `FaceRef`s are
    // spatially separated. A `Vec` of `Vec`s (never a `HashMap`) for determinism.
    let mut attach_sites: Vec<Vec<crate::ir::FaceRef>> = vec![Vec::new(); n];
    // Reuse the same owner map `build_graph` uses, so the connector's two
    // interfaces can be attributed to the correct member side.
    let owner = member_owner_map(design, &top_level_members(design));
    for e in &graph.edges {
        if let Some(conn) = design.connectors.get(e.connector) {
            if e.a < n {
                removed[e.a] = removed[e.a].union(conn.removed_dof());
                intended[e.a] = intended[e.a].union(conn.intended_free);
                edge_count[e.a] += 1;
                if let Some(site) = connector_site_for_member(design, conn, e.a, &owner) {
                    record_attach_site(&mut attach_sites[e.a], site);
                }
            }
            if e.b < n {
                removed[e.b] = removed[e.b].union(conn.removed_dof());
                intended[e.b] = intended[e.b].union(conn.intended_free);
                edge_count[e.b] += 1;
                if let Some(site) = connector_site_for_member(design, conn, e.b, &owner) {
                    record_attach_site(&mut attach_sites[e.b], site);
                }
            }
        }
    }

    // Engineering approximation (documented): two or more SEPARATED mates pin the
    // residual axis-spin too — the standard "two pins fully locate" rule. A single
    // bolt/coaxial mate leaves spin about its own axis free; a SECOND mate AT A
    // SPATIALLY DISTINCT LOCATION removes that residual `Rz`. We credit `Rz` removal
    // ONLY when a part mates at two or more DISTINCT interface locations (different
    // `FaceRef`s — different faces/axes) AND its own connectors do not DECLARE the
    // spin intentional (a gear's spin stays intentional).
    //
    // CRITICAL: a raw edge count is NOT enough — two bolts on the SAME interface
    // pair (e.g. `bolt(a.inner, b.inner, ..)` twice, or two connectors mating the
    // same face) are COLLINEAR and leave the part free to spin about that shared
    // axis. Crediting `Rz` from the count alone would FALSE-PASS such a genuinely
    // loose (spinning) part — the one forbidden direction. We therefore require
    // genuine spatial separation (>= 2 distinct attachment sites). When the sites
    // cannot be resolved (a defensive `None`), we do NOT credit `Rz`: over-flagging
    // looseness is the safe direction; false-passing is forbidden.
    for member in 0..n {
        let distinct_sites = attach_sites[member].len();
        if distinct_sites >= 2 && !intended[member].contains(Dof::Rz) {
            removed[member] = removed[member].with(Dof::Rz);
        }
    }

    // Member 0 is the ground; it defines the frame and is never loose.
    for member in 1..n {
        let shape = graph.parts[member].shape;
        // No path to ground => loose, regardless of any local connectors.
        if solved.placement(member).is_none() {
            loose.push(LoosePart {
                member,
                shape,
                reason: LooseReason::NoGroundPath,
                residual: DofSet::EMPTY,
                detail: None,
                claims: Vec::new(),
            });
            continue;
        }
        // A member held by LOCATED connectors is analysed in WORLD coordinates (the
        // connector-local DOF labels of differently-oriented frames cannot be merged
        // by set-union without false passes) — see `located_dof`.
        if let Some(verdict) = located_dof(design, graph, solved, member, stops) {
            if let Some(lp) = verdict {
                loose.push(lp);
            }
            continue;
        }
        // A connected part with no incident edge cannot happen (it would be
        // disconnected, handled above), but stay defensive: treat it as fully free.
        let removed_dof = if edge_count[member] > 0 {
            removed[member]
        } else {
            DofSet::EMPTY
        };
        // Residual = all six − removed − intentionally-free.
        let residual = DofSet::ALL
            .difference(removed_dof)
            .difference(intended[member]);
        if !residual.is_empty() {
            loose.push(LoosePart {
                member,
                shape,
                reason: LooseReason::ResidualFreedom,
                residual,
                detail: None,
                claims: Vec::new(),
            });
        }
    }

    LooseReport { loose }
}

/// One constraint ROW over the 6D twist `(ω·L, v)` at the reference point (see
/// [`located_dof`]).
type TwistRow = [f64; 6];

/// The WORLD-FRAME DOF analysis of a member held by LOCATED connectors.
///
/// Returns `None` when the member has no located incident connector (the caller
/// then runs the legacy label tally, unchanged). Otherwise `Some(verdict)`, where
/// `verdict` is `None` (fully constrained) or the [`LoosePart`] to report.
///
/// Each located connector, at its world mate frame `(R, p)`, contributes one row per
/// DOF it removes: a removed translation along local axis `r = R·e_i` forbids
/// `r · (v + ω × (p − c))`, a removed rotation forbids `r · ω` (twist at the
/// reference point `c`, the first frame origin; `ω` scaled by the member's
/// characteristic length so every entry is O(1)). The member is fully constrained
/// iff those rows have rank 6 (deterministic Gaussian elimination, partial
/// pivoting, tolerance `1e-9`). Two bolts at distinct holes reach rank 6 by
/// geometry — no "distinct site" heuristic.
///
/// A `nest` contributes its four hard rows (in-plane translation, tilts) and two
/// CLAIMS (lift out along its axis, spin about it). If the hard rows plus all claim
/// rows reach rank 6 but the hard rows alone do not, the part is
/// [`LooseReason::PendingRetention`] with the claims whose removal drops the rank (the
/// ones geometry must prove), topped up greedily with redundant claims until the kept
/// ones complete the rank. If even the claims cannot reach rank 6, the
/// part is definitely loose ([`LooseReason::ResidualFreedom`]).
fn located_dof(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    member: usize,
    stops: &[crate::spring_statics::VerifiedStop],
) -> Option<Option<LoosePart>> {
    let located = located_edges(design, graph, member);
    if located.is_empty() {
        return None;
    }
    let shape = graph.parts[member].shape;
    let located = holding_edges(design, graph, member, located);
    if located.is_empty() {
        return Some(Some(LoosePart {
            member,
            shape,
            reason: LooseReason::ResidualFreedom,
            residual: DofSet::ALL,
            detail: Some(
                "it is only attached to parts that themselves hang on it (no independent \
                 path to ground)"
                    .into(),
            ),
            claims: Vec::new(),
        }));
    }
    located_dof_held(design, graph, solved, member, shape, located, stops)
}

/// The LOCATED connectors incident to `member` (both ends members of the graph), in edge
/// order.
fn located_edges<'g>(
    design: &Design,
    graph: &'g AssemblyGraph,
    member: usize,
) -> Vec<&'g AssemblyEdge> {
    let n = graph.parts.len();
    graph
        .edges
        .iter()
        .filter(|e| (e.a == member || e.b == member) && e.a < n && e.b < n)
        .filter(|e| {
            design
                .connectors
                .get(e.connector)
                .is_some_and(|c| connector_is_located(design, c))
        })
        .collect()
}

/// Of `member`'s located connectors ([`located_edges`]), the ones that HOLD it in
/// [`located_dof`]: those whose partner is anchored to ground independently of it.
fn holding_edges<'g>(
    design: &Design,
    graph: &'g AssemblyGraph,
    member: usize,
    located: Vec<&'g AssemblyEdge>,
) -> Vec<&'g AssemblyEdge> {
    // A connector only holds this member if its partner is anchored to ground
    // INDEPENDENTLY of it: a cover glued only to a nested disc rides out with the
    // disc, so it must not count as fixing the disc (the "neighbours are fixed" tally
    // would otherwise false-pass the pair).
    //
    // Nor may a partner anchored only THROUGH a nest (whose retention is unproven
    // here) fix a member that is itself nested: two parts each nested in the tray and
    // glued to each other would otherwise each count the other as fixed, neither
    // would stay pending, and the pair that lifts out together would pass with no
    // retention claim. Such a member keeps a non-nest connector only if its partner
    // reaches ground through non-nest connectors (or is the body of the member's own
    // nest, which it rides with), so it stays pending with its nest claims and
    // retention is actually probed. A member with no SUPPORTING nest of its own (none,
    // or only nests whose partner hangs on it) may still ride on a nested partner:
    // that partner stays pending and is probed itself.
    let is_nest = |e: &AssemblyEdge| {
        design.connectors.get(e.connector).is_some_and(|c| {
            matches!(
                c.kind,
                ConnectorKind::Nested | ConnectorKind::Dovetail { .. }
            )
        })
    };
    let reach = reach_avoiding(graph, member);
    let partner_of = |e: &AssemblyEdge| if e.a == member { e.b } else { e.a };
    let own_nest = located
        .iter()
        .any(|e| is_nest(e) && reach.get(partner_of(e)).copied().unwrap_or(false));
    let hard_reach = if own_nest {
        reach_avoiding_by(graph, member, |e| !is_nest(e))
    } else {
        reach.clone()
    };
    let nest_bodies: Vec<usize> = located
        .iter()
        .filter(|e| is_nest(e) && e.b == member)
        .map(|e| e.a)
        .collect();
    located
        .into_iter()
        .filter(|e| {
            let partner = partner_of(e);
            reach.get(partner).copied().unwrap_or(false)
                && (is_nest(e)
                    || hard_reach.get(partner).copied().unwrap_or(false)
                    || nest_bodies.contains(&partner))
        })
        .collect()
}

/// Whether a nest contributes ordinary retention claims for this member.
pub(crate) fn held_by_nest(design: &Design, graph: &AssemblyGraph, member: usize) -> bool {
    holding_edges(design, graph, member, located_edges(design, graph, member))
        .iter()
        .any(|e| {
            design
                .connectors
                .get(e.connector)
                .is_some_and(|c| c.kind == ConnectorKind::Nested)
        })
}

/// [`located_dof`] over the connectors that hold `member` ([`holding_edges`], not empty).
fn located_dof_held(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    member: usize,
    shape: ShapeId,
    located: Vec<&AssemblyEdge>,
    stops: &[crate::spring_statics::VerifiedStop],
) -> Option<Option<LoosePart>> {
    // Gather each located connector's world frame on THIS member's side.
    let mut frames: Vec<(usize, Transform, &Connector, usize, bool)> = Vec::new();
    for e in &located {
        let conn = &design.connectors[e.connector];
        let (iface, partner, member_is_b) = if e.b == member {
            (conn.b, e.a, true)
        } else {
            (conn.a, e.b, false)
        };
        let Some(w) = world_interface_frame(design, graph, solved, iface, member) else {
            // An underivable frame is reported by `frame_diagnostics` (E0364); here
            // the safe direction is to flag the member loose, never pass it.
            return Some(Some(LoosePart {
                member,
                shape,
                reason: LooseReason::ResidualFreedom,
                residual: DofSet::ALL,
                detail: Some("a located mate frame could not be derived".into()),
                claims: Vec::new(),
            }));
        };
        frames.push((e.connector, w, conn, partner, member_is_b));
    }
    let c = frames[0].1.trans;
    let scale = frames
        .iter()
        .map(|(_, w, ..)| {
            let d = [w.trans[0] - c[0], w.trans[1] - c[1], w.trans[2] - c[2]];
            (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
        })
        .fold(1.0_f64, f64::max);
    let row_t = |w: &Transform, axis: usize| -> TwistRow {
        let r = [w.rot[0][axis], w.rot[1][axis], w.rot[2][axis]];
        let p = [
            (w.trans[0] - c[0]) / scale,
            (w.trans[1] - c[1]) / scale,
            (w.trans[2] - c[2]) / scale,
        ];
        // r · (ω × p) = ω · (p × r)
        let pxr = [
            p[1] * r[2] - p[2] * r[1],
            p[2] * r[0] - p[0] * r[2],
            p[0] * r[1] - p[1] * r[0],
        ];
        [pxr[0], pxr[1], pxr[2], r[0], r[1], r[2]]
    };
    let row_r = |w: &Transform, axis: usize| -> TwistRow {
        [
            w.rot[0][axis],
            w.rot[1][axis],
            w.rot[2][axis],
            0.0,
            0.0,
            0.0,
        ]
    };
    let mut hard: Vec<TwistRow> = stops
        .iter()
        .filter_map(|s| {
            let [_, hit] = s.state.members;
            if !s.preload_held || hit != member {
                return None;
            }
            let [normal, point] = s.state.frames;
            Some(row_t(
                &Transform {
                    trans: point.trans,
                    ..normal
                },
                2,
            ))
        })
        .collect();
    let mut claims: Vec<(RetentionClaim, TwistRow)> = Vec::new();
    // A pivot's hub / a slide's or rail's carriage must be PROVEN unable to slide off its
    // pin / guide (both ways along the axis) — always, whatever the rank says. The proof
    // runs from ONE side of each joint (E0774: `a` = pin, `b` = bore): the hub / carriage
    // side whenever it holds on the pin / guide (every frame left after the filter has a
    // partner that reaches ground without this member), else the PIN side — a part whose
    // pin turns in a bore of the base or of a part held only through it (a bracket glued /
    // bolted / screwed to the base): that bore part's own frame to this member is filtered
    // out, so the claim is made here or nowhere. When both sides reach ground
    // independently (a link on two shoulder screws, a four-bar, a carriage on two bolted
    // rods) the bore side keeps its frame and proves the joint; a pin-side claim would
    // prove it twice (and give the fixed screw / rod an E0366 of its own).
    let mut mandatory: Vec<RetentionClaim> = Vec::new();
    for (ci, w, conn, partner, member_is_b) in &frames {
        let bore_side_proves = || {
            *partner != 0
                && holding_edges(
                    design,
                    graph,
                    *partner,
                    located_edges(design, graph, *partner),
                )
                .iter()
                .any(|e| e.connector == *ci)
        };
        // A carriage on a path: it must be stopped before it runs off either end of the
        // path (and stay captured in its guide on the way). Claimed from the side that moves,
        // like a rail's: the carriage, or the TRACK when the carriage holds without it (a
        // carriage fixed to the base, the track travelling over it) — never from neither.
        if matches!(conn.kind, ConnectorKind::PathRail { .. })
            && (*member_is_b || !bore_side_proves())
        {
            // (The way either moves is the tangent where the carriage IS: the track's own frame
            // is the path's at the modeled pose, which an `at` leaves.)
            let at = if *member_is_b {
                Some(*w)
            } else {
                world_interface_frame(design, graph, solved, conn.b, *partner)
            }
            .unwrap_or(*w);
            let z = at.z_axis();
            for axis in [z, [-z[0], -z[1], -z[2]]] {
                mandatory.push(RetentionClaim {
                    connector: *ci,
                    kind: ClaimKind::Travel,
                    axis,
                    point: at.trans,
                    partner: *partner,
                });
            }
        }
        if matches!(
            conn.kind,
            ConnectorKind::Pivot { .. } | ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }
        ) && (*member_is_b || !bore_side_proves())
        {
            let z = w.z_axis();
            for axis in [z, [-z[0], -z[1], -z[2]]] {
                mandatory.push(RetentionClaim {
                    connector: *ci,
                    kind: ClaimKind::Axial,
                    axis,
                    point: w.trans,
                    partner: *partner,
                });
            }
        }
        let removed = match conn.kind {
            ConnectorKind::Nested => DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rx, Dof::Ry]),
            k => k.removed_dof(),
        };
        for (axis, dof) in [(0, Dof::Tx), (1, Dof::Ty), (2, Dof::Tz)] {
            if removed.contains(dof) {
                hard.push(row_t(w, axis));
            }
        }
        for (axis, dof) in [(0, Dof::Rx), (1, Dof::Ry), (2, Dof::Rz)] {
            if removed.contains(dof) {
                hard.push(row_r(w, axis));
            }
        }
        // A retained joint's INTENDED rotations are declared, not loose: they count
        // like removed rows for the "fully accounted for" rank. (Their legitimacy is
        // the joint proofs' business — `crate::joint` — which run before any write.)
        if conn.kind.joint().is_some() {
            for (axis, dof) in [(0, Dof::Rx), (1, Dof::Ry), (2, Dof::Rz)] {
                if conn.intended_free.contains(dof) && !removed.contains(dof) {
                    hard.push(row_r(w, axis));
                }
            }
        }
        // A mechanism joint's coordinates (a pivot's turn, a slide's / rail's travel, a
        // rest's in-plane pose) are declared motion, accounted for like a joint's
        // rotations. Whether the mechanism as a whole has an UNDECLARED free motion is the
        // loop solver's mobility check (`E0778`); whether a hub / carriage can come off its
        // pin / guide is its retention proof (`E0780`).
        if conn.kind.mech_joint().is_some() {
            for (axis, dof) in [(0, Dof::Tx), (1, Dof::Ty), (2, Dof::Tz)] {
                if conn.intended_free.contains(dof) && !removed.contains(dof) {
                    hard.push(row_t(w, axis));
                }
            }
            for (axis, dof) in [(0, Dof::Rx), (1, Dof::Ry), (2, Dof::Rz)] {
                if conn.intended_free.contains(dof) && !removed.contains(dof) {
                    hard.push(row_r(w, axis));
                }
            }
        }
        if conn.kind == ConnectorKind::Nested {
            let z = w.z_axis();
            // The part body lies on the frame's +Z side; the RECEIVER (first operand)
            // on the −Z side. So the member lifts out along +Z if it is the part.
            let lift = if *member_is_b {
                z
            } else {
                [-z[0], -z[1], -z[2]]
            };
            claims.push((
                RetentionClaim {
                    connector: *ci,
                    kind: ClaimKind::Lift,
                    axis: lift,
                    point: w.trans,
                    partner: *partner,
                },
                row_t(w, 2),
            ));
            claims.push((
                RetentionClaim {
                    connector: *ci,
                    kind: ClaimKind::Spin,
                    axis: z,
                    point: w.trans,
                    partner: *partner,
                },
                row_r(w, 2),
            ));
        }
        // A dovetail holds everything but the slide back OUT along its +Z (the tail half,
        // its second operand, leaves along +Z): a lift-out claim, like a nest's.
        if matches!(conn.kind, ConnectorKind::Dovetail { .. }) {
            let z = w.z_axis();
            let lift = if *member_is_b {
                z
            } else {
                [-z[0], -z[1], -z[2]]
            };
            claims.push((
                RetentionClaim {
                    connector: *ci,
                    kind: ClaimKind::Lift,
                    axis: lift,
                    point: w.trans,
                    partner: *partner,
                },
                row_t(w, 2),
            ));
        }
    }
    let hard_rank = twist_rank(&hard);
    if hard_rank == 6 {
        if mandatory.is_empty() {
            return Some(None);
        }
        return Some(Some(LoosePart {
            member,
            shape,
            reason: LooseReason::PendingRetention,
            residual: DofSet::EMPTY,
            detail: Some(
                "held on its pin / guide; geometry must prove it cannot slide off either way"
                    .into(),
            ),
            claims: mandatory,
        }));
    }
    let mut all = hard.clone();
    all.extend(claims.iter().map(|(_, r)| *r));
    let full_rank = twist_rank(&all);
    let free = 6 - full_rank;
    if full_rank < 6 {
        return Some(Some(LoosePart {
            member,
            shape,
            reason: LooseReason::ResidualFreedom,
            residual: DofSet::ALL.difference(rank_label_set(full_rank)),
            detail: Some(format!(
                "{free} rigid-body freedom(s) are not removed by its located connectors \
                 (world-frame rank {full_rank}/6)"
            )),
            claims: Vec::new(),
        }));
    }
    // Only the nest claims stand between this part and full constraint: keep the
    // claims whose removal drops the rank (the ones geometry must prove).
    let mut keep: Vec<usize> = (0..claims.len())
        .filter(|&k| {
            let mut rows = hard.clone();
            rows.extend(
                claims
                    .iter()
                    .enumerate()
                    .filter(|(j, _)| *j != k)
                    .map(|(_, (_, r))| *r),
            );
            twist_rank(&rows) < 6
        })
        .collect();
    // Redundant claims (two parallel nests each duplicate the other's lift) are not
    // individually needed, yet proving none of them proves nothing: top the kept set
    // up greedily, in claim order, with every claim that still raises the rank, so the
    // kept claims alone (with the hard rows) reach rank 6.
    let mut rows = hard.clone();
    rows.extend(keep.iter().map(|&k| claims[k].1));
    let mut rank = twist_rank(&rows);
    for (k, (_, row)) in claims.iter().enumerate() {
        if rank >= 6 {
            break;
        }
        if keep.contains(&k) {
            continue;
        }
        rows.push(*row);
        let r = twist_rank(&rows);
        if r > rank {
            keep.push(k);
            rank = r;
        } else {
            rows.pop();
        }
    }
    keep.sort_unstable();
    let mut needed: Vec<RetentionClaim> = keep.iter().map(|&k| claims[k].0).collect();
    let mut what: Vec<&str> = needed
        .iter()
        .map(|c| match c.kind {
            ClaimKind::Lift if claim_is_dovetail(design, c) => {
                "sliding back out of its dovetail (no screw holds it)"
            }
            ClaimKind::Lift => "lifting out of its nest",
            ClaimKind::Spin => "spinning in its nest",
            ClaimKind::Axial => "sliding off its pin / guide",
            ClaimKind::Travel => "running off the end of its path",
        })
        .collect();
    if !mandatory.is_empty() {
        what.push("sliding off its pin / guide");
        needed.extend(mandatory);
    }
    let held_by = if needed.iter().all(|c| claim_is_dovetail(design, c)) {
        "held by a dovetail"
    } else {
        "held by a form-fit nest"
    };
    Some(Some(LoosePart {
        member,
        shape,
        reason: LooseReason::PendingRetention,
        residual: DofSet::EMPTY,
        detail: Some(format!(
            "{held_by}; geometry must prove it is retained against {}",
            what.join(" and ")
        )),
        claims: needed,
    }))
}

/// Whether a retention claim is a dovetail's slide back out (its connector a
/// [`ConnectorKind::Dovetail`]).
pub fn claim_is_dovetail(design: &Design, claim: &RetentionClaim) -> bool {
    design
        .connectors
        .get(claim.connector)
        .is_some_and(|c| matches!(c.kind, ConnectorKind::Dovetail { .. }))
}

/// Members reachable from ground (member 0) through the connector graph without
/// passing through `avoid` (`avoid == 0` yields only the ground). Deterministic DFS
/// over the edge list.
pub fn reach_avoiding(graph: &AssemblyGraph, avoid: usize) -> Vec<bool> {
    reach_avoiding_by(graph, avoid, |_| true)
}

/// [`reach_avoiding`] over only the edges `keep` accepts.
fn reach_avoiding_by(
    graph: &AssemblyGraph,
    avoid: usize,
    keep: impl Fn(&AssemblyEdge) -> bool,
) -> Vec<bool> {
    let n = graph.parts.len();
    let mut seen = vec![false; n];
    if n == 0 {
        return seen;
    }
    seen[0] = true;
    if avoid == 0 {
        return seen;
    }
    let mut stack = vec![0usize];
    while let Some(cur) = stack.pop() {
        for e in graph.edges.iter().filter(|e| keep(e)) {
            let other = if e.a == cur {
                e.b
            } else if e.b == cur {
                e.a
            } else {
                continue;
            };
            if other < n && other != avoid && !seen[other] {
                seen[other] = true;
                stack.push(other);
            }
        }
    }
    seen
}

/// A deterministic stand-in label set of size `rank` (the first `rank` DOF in
/// [`Dof::ALL`] order) so `residual.count()` reports `6 − rank` for a located member,
/// whose free motions are not axis-labelled.
fn rank_label_set(rank: usize) -> DofSet {
    DofSet::from_slice(&Dof::ALL[..rank.min(6)])
}

/// The numeric rank of a set of 6-column rows: Gaussian elimination with partial
/// pivoting, in row order (deterministic), pivot tolerance `1e-9`.
fn twist_rank(rows: &[TwistRow]) -> usize {
    let mut m: Vec<TwistRow> = rows.to_vec();
    let mut rank = 0;
    for col in 0..6 {
        let mut best = None;
        let mut best_abs = 1e-9;
        for (r, row) in m.iter().enumerate().skip(rank) {
            if row[col].abs() > best_abs {
                best_abs = row[col].abs();
                best = Some(r);
            }
        }
        let Some(p) = best else {
            continue;
        };
        m.swap(rank, p);
        let pivot = m[rank];
        for row in m.iter_mut().skip(rank + 1) {
            let f = row[col] / pivot[col];
            for k in col..6 {
                row[k] -= f * pivot[k];
            }
        }
        rank += 1;
        if rank == 6 {
            break;
        }
    }
    rank
}

/// The interface ATTACHMENT SITE a connector mates at ON `member`'s side: the
/// [`crate::ir::FaceRef`] (owning shape + symbolic face name) of whichever of the
/// connector's two interfaces lives on a shape OWNED by `member`. This is the
/// spatial discriminator the anti-spin credit uses — two connectors with the same
/// `FaceRef` are collinear (a shared axis), two with different `FaceRef`s are
/// separated.
///
/// Resolution is deterministic: we check interface `a` first, then `b`, returning
/// the first whose owning member is `member`. `None` if neither interface resolves
/// to this member (a self-loop or an unmappable interface — the caller then does
/// NOT credit `Rz`, the safe direction).
fn connector_site_for_member(
    design: &Design,
    conn: &Connector,
    member: usize,
    owner: &[Option<usize>],
) -> Option<crate::ir::FaceRef> {
    for &iface_idx in &[conn.a, conn.b] {
        let iface = match design.interfaces.get(iface_idx) {
            Some(i) => i,
            None => continue,
        };
        if owner.get(iface.face.shape.0).copied().flatten() == Some(member) {
            return Some(iface.face.clone());
        }
    }
    None
}

/// Record an attachment `site` into a member's distinct-site list IF it is not
/// already present (set-insertion semantics over a `Vec`, kept deterministic in
/// connector order; the list is tiny — a part has a handful of mates). Two sites
/// are the SAME location iff their `FaceRef`s are equal (same owning shape AND same
/// symbolic face name), so two bolts on `b.inner` collapse to one site while a bolt
/// on `b.inner` and one on `b.left` count as two.
fn record_attach_site(sites: &mut Vec<crate::ir::FaceRef>, site: crate::ir::FaceRef) {
    if !sites.contains(&site) {
        sites.push(site);
    }
}

// ---------------------------------------------------------------------------
// (4) Deterministic assembly instructions
// ---------------------------------------------------------------------------

/// A deterministic, human-readable ordered assembly sequence, derived from the
/// connector graph in topological order outward from ground. Each line is a step.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AssemblyInstructions {
    /// The ordered steps. `steps[0]` places the ground; each subsequent step mates
    /// one sub-part to an already-placed one via its connector.
    pub steps: Vec<String>,
}

impl AssemblyInstructions {
    /// Render the steps as a numbered, newline-separated block (1-based).
    pub fn render(&self) -> String {
        let mut out = String::new();
        for (i, step) in self.steps.iter().enumerate() {
            out.push_str(&format!("{}. {}\n", i + 1, step));
        }
        out
    }
}

/// Generate the deterministic assembly instruction sequence.
///
/// Topological order outward from ground: BFS over the connector graph from member
/// `0` (the same propagation the solver uses), so the order is reproducible (no
/// `HashMap`). Step 1 places the ground. Each later step names the sub-part being
/// mated, the connector KIND, the interface it mates to, and — for a bolted joint —
/// the ISO designation of the fastener. Disconnected parts are listed last as
/// explicit "not constrained" steps so the sequence is total.
pub fn instructions(design: &Design, graph: &AssemblyGraph) -> AssemblyInstructions {
    let n = graph.parts.len();
    let mut steps = Vec::new();
    if n == 0 {
        return AssemblyInstructions { steps };
    }

    steps.push(format!("Place {} (ground).", member_name(design, graph, 0)));

    // BFS from ground, recording each mate as it is first reached (topological,
    // deterministic). Mirrors `solve`'s propagation order.
    let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.a < n && e.b < n {
            adj[e.a].push((e.b, ei));
            adj[e.b].push((e.a, ei));
        }
    }
    let mut placed = vec![false; n];
    placed[0] = true;
    let mut queue = std::collections::VecDeque::new();
    queue.push_back(0usize);
    // A ride link is placed by its own ride (as in `solve_walk`).
    let ride_link = if design.rides.is_empty() {
        vec![None; n]
    } else {
        crate::ride::ride_links(design, graph)
    };
    while let Some(cur) = queue.pop_front() {
        for &(other, ei) in &adj[cur] {
            if placed[other] {
                continue;
            }
            if let Some(r) = ride_link.get(other).copied().flatten() {
                let own = design
                    .connectors
                    .get(graph.edges[ei].connector)
                    .and_then(|c| c.kind.ride())
                    .is_some_and(|(rr, _)| rr == r);
                if !own {
                    continue;
                }
            }
            placed[other] = true;
            steps.push(mate_step(design, graph, ei, other, cur));
            queue.push_back(other);
        }
    }

    // Any member never placed is disconnected; list it explicitly so the sequence
    // covers every sub-part (and the looseness is visible in the instructions too).
    for (member, &is_placed) in placed.iter().enumerate().skip(1) {
        if !is_placed {
            steps.push(format!(
                "{} is NOT constrained to the assembly (no connector path to ground).",
                member_name(design, graph, member)
            ));
        }
    }

    AssemblyInstructions { steps }
}

/// One mate step's human text: mate `member` to `onto` via the connector on
/// `edge_idx`, including the fastener designation for a bolted joint.
fn mate_step(
    design: &Design,
    graph: &AssemblyGraph,
    edge_idx: usize,
    member: usize,
    onto: usize,
) -> String {
    let edge = &graph.edges[edge_idx];
    let conn = design.connectors.get(edge.connector);
    let kind = conn.map(|c| c.kind).unwrap_or(ConnectorKind::FaceMate);
    let iface = conn
        .and_then(|c| {
            design
                .interfaces
                .get(c.b)
                .or_else(|| design.interfaces.get(c.a))
        })
        .map(|i| i.face.name.as_str())
        .unwrap_or("interface");
    let (who, onto_name) = (
        member_name(design, graph, member),
        member_name(design, graph, onto),
    );
    // The frame-only connectors read as the physical operation they are, named at the
    // RECEIVING interface (the pocket / hole / bond spot — the connector's first
    // operand).
    let iface = match kind {
        ConnectorKind::Glued | ConnectorKind::Nested | ConnectorKind::PanelMount => conn
            .and_then(|c| design.interfaces.get(c.a))
            .map(|i| i.face.name.as_str())
            .unwrap_or(iface),
        _ => iface,
    };
    match kind {
        ConnectorKind::Flexure { .. } => {
            return format!("Place {who} and {onto_name} together as one living-hinge print.");
        }
        ConnectorKind::Glued => {
            return format!(
                "Bond {who} to {onto_name} at `{iface}` with adhesive (adhesive bond — \
                 place, then let it cure)."
            )
        }
        ConnectorKind::Nested => {
            return format!(
                "Seat {who} in {onto_name} at `{iface}` (form-fit nest — not fastened; it \
                 must be retained by the parts fitted over it)."
            )
        }
        ConnectorKind::PanelMount => {
            // A modelled nut (`panel_mount(hole, part, nut)`) is named in the step.
            let nut = conn.and_then(|c| c.panel_nut).map(|n| match n.nut {
                crate::ir::NutRef::Standard(i) => design
                    .standard_parts
                    .get(i)
                    .map(|p| format!(" ({})", fastener_designation(p)))
                    .unwrap_or_default(),
                crate::ir::NutRef::Solid(_) => String::new(),
            });
            return match nut {
                Some(designation) => format!(
                    "Insert {who} through {onto_name} at `{iface}`, then thread its panel \
                     nut{designation} on from behind and tighten (panel mount)."
                ),
                None => format!(
                    "Insert {who} through {onto_name} at `{iface}` and tighten its panel nut \
                     from behind (panel mount)."
                ),
            };
        }
        ConnectorKind::Ball { joint }
        | ConnectorKind::Hinge { joint }
        | ConnectorKind::Peg { joint } => {
            if let Some(spec) = design.joints.get(joint) {
                return crate::joint::assembly_step_text(spec, &who, &onto_name);
            }
        }
        ConnectorKind::Lock { joint } => {
            if let Some(spec) = design.joints.get(joint) {
                return crate::joint::lock_step_text(spec, &who, &onto_name);
            }
        }
        ConnectorKind::Ride { ride, link } => {
            // A link is set on the track at its solved place; one placed FROM a link (a
            // ground link) is the track itself.
            return if edge.b == member {
                format!(
                    "Set {who} on {onto_name} as link {link} of ride #{ride} (its joint centres \
                     on the track path, one pitch apart)."
                )
            } else {
                format!("Lay {who} under link {link} of ride #{ride}, {onto_name} (the track).")
            };
        }
        _ => {}
    }
    let base = format!(
        "Mate {who} to {onto_name} via {} at `{iface}`.",
        kind.name()
    );
    // For a bolted joint, append the fastener's ISO designation.
    if let Some(fastener) = conn.and_then(|c| c.fastener()) {
        if let Some(part) = design.standard_parts.get(fastener) {
            if let Some(washer) = conn
                .and_then(|c| c.washer())
                .and_then(|i| design.standard_parts.get(i))
            {
                return format!(
                    "{base} Place the {} under the head of the {} and tighten.",
                    fastener_designation(washer),
                    fastener_designation(part)
                );
            }
            return format!("{} Fasten with {}.", base, fastener_designation(part));
        }
    }
    base
}

/// The human ISO designation of a fastener standard part, e.g.
/// `ISO 4762 M8x40 cap screw`.
fn fastener_designation(part: &StandardPart) -> String {
    format!(
        "{} {} {}",
        part.kind.norm_reference(),
        part.designation,
        part.kind.name()
    )
}

/// A stable, human name for member `i` (e.g. `part #0 \`coil\` (shape 7)`): the
/// member index (unambiguous, deterministic), plus its source binding name when the
/// `assembly(...)` call recorded one ([`member_display_name`]).
fn member_name(design: &Design, graph: &AssemblyGraph, i: usize) -> String {
    match graph.parts.get(i) {
        Some(p) => {
            // A named part (LANGUAGE.md §7.5) shows its name beside its member name.
            let named = design
                .part_name(p.shape)
                .map(|n| format!(" «{n}»"))
                .unwrap_or_default();
            match source_member_name(design, p.shape) {
                Some(name) => format!("part #{} `{}`{named} (shape {})", p.index, name, p.shape.0),
                None => format!("part #{}{named} (shape {})", p.index, p.shape.0),
            }
        }
        None => format!("part #{i}"),
    }
}

/// A member's display name with its part NAME beside it when it has one (LANGUAGE.md
/// §7.5): `hebel 12 «3-BS-A-2004_Hebel»` — the human-facing label of the mounting
/// instructions and reports. `display` is its [`member_display_names`] entry.
pub fn labelled(design: &Design, shape: ShapeId, display: &str) -> String {
    match design.part_name(shape) {
        Some(n) if n != display => format!("{display} «{n}»"),
        _ => display.to_string(),
    }
}

/// The STEP name of every member (the assembled STEP's products): its display name
/// ([`member_display_names`]), and for a NAMED part (LANGUAGE.md §7.5) `"<name>\t<display>"`
/// — the product is the part's name, its instance the member's display name.
pub fn member_step_names(design: &Design, graph: &AssemblyGraph) -> Vec<String> {
    member_display_names(design, graph)
        .into_iter()
        .zip(&graph.parts)
        .map(|(d, p)| match design.part_name(p.shape) {
            Some(n) => format!("{n}\t{d}"),
            None => d,
        })
        .collect()
}

/// The source name a `union(...)` gave `shape` as one of its members (the latest such
/// union — a deliverable's root is built after its members), if any.
fn union_member_name(design: &Design, shape: ShapeId) -> Option<String> {
    design.union_names.keys().rev().find_map(|&u| {
        let pos = design
            .shapes
            .get(u.0)?
            .inputs
            .iter()
            .position(|&i| i == shape)?;
        design.union_member_names(u)?.get(pos).cloned().flatten()
    })
}

/// The source binding name recorded for a member shape, if any.
fn source_member_name(design: &Design, shape: ShapeId) -> Option<&str> {
    design
        .member_names
        .iter()
        .rev()
        .find(|(s, _)| *s == shape)
        .map(|(_, n)| n.as_str())
}

/// Member `m` in the words of a report: its name of [`member_display_names`] and its number.
pub(crate) fn member_in_words(names: &[String], m: usize) -> String {
    match names.get(m) {
        Some(name) => format!("`{name}` (part #{m})"),
        None => format!("part #{m}"),
    }
}

/// The UNIQUE display name of every member, in member order: the source binding name
/// (`coil`, `br/a`), else the name a `union(...)` member was written as, else `part-<i>`,
/// de-duplicated deterministically by appending
/// `-2`, `-3`, … in member order. Used as the product name of the assembled STEP.
pub fn member_display_names(design: &Design, graph: &AssemblyGraph) -> Vec<String> {
    let mut out: Vec<String> = Vec::with_capacity(graph.parts.len());
    for p in &graph.parts {
        let base = source_member_name(design, p.shape)
            .map(str::to_string)
            .or_else(|| union_member_name(design, p.shape))
            .or_else(|| {
                // A mechanism design names spread members (`brett 3`).
                crate::mounting::applies(design)
                    .then(|| {
                        design
                            .spread_names
                            .iter()
                            .rev()
                            .find(|(s, _)| *s == p.shape)
                            .map(|(_, n)| n.clone())
                    })
                    .flatten()
            })
            .unwrap_or_else(|| format!("part-{}", p.index));
        let mut name = base.clone();
        let mut k = 2;
        while out.contains(&name) {
            name = format!("{base}-{k}");
            k += 1;
        }
        out.push(name);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::compile;

    /// Compile `src` (asserting a clean front end) and return its IR design.
    fn design_of(src: &str) -> Design {
        let result = compile(src);
        assert!(
            result.accepted(),
            "front end rejected the program: {:?}",
            result.diagnostics
        );
        result.design.expect("a compiled program yields an IR")
    }

    const GEAR_PAIR: &str = r#"
        struct GearMesh { module: Length, pa: Angle, teeth: Count }
        fn main() {
            process fdm;
            emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
        }
        fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(module * teeth, 6.0mm, axis);
            provide(blank.axis, GearMesh { module: module, pa: pa, teeth: teeth });
            return blank;
        }
        fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Solid {
            let g1 = gear(module, z1, pa);
            let g2 = gear(module, z2, pa);
            connect(mesh(g1), mesh(g2));
            return union(g1, g2);
        }
    "#;

    const BOLTED: &str = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() {
            process cnc_mill;
            emit bolted();
        }
        fn plate() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(24.0mm, 6.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H12 });
            return body;
        }
        fn bolted() -> Solid {
            let a = plate();
            let b = plate();
            let screw = cap_screw(M8, 40);
            bolt(a.inner, b.inner, screw);
            return union(a, b);
        }
    "#;

    const BAYONET: &str = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() {
            process cnc_mill;
            emit joined();
        }
        fn plate() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(24.0mm, 6.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H12 });
            return body;
        }
        fn joined() -> Solid {
            let a = plate();
            let b = plate();
            bayonet(a.inner, b.inner, 30deg);
            return union(a, b);
        }
    "#;

    // ---- Transform algebra -------------------------------------------------

    #[test]
    fn transform_compose_and_apply_are_consistent() {
        let t1 = Transform::translation(1.0, 2.0, 3.0);
        let t2 = Transform::translation(10.0, 0.0, 0.0);
        let c = t1.compose(&t2);
        // Pure translations add.
        assert_eq!(c.trans, [11.0, 2.0, 3.0]);
        // apply matches.
        assert_eq!(c.apply([0.0, 0.0, 0.0]), [11.0, 2.0, 3.0]);
        assert!(c.is_finite());
    }

    // ---- Graph synthesis ---------------------------------------------------

    #[test]
    fn gear_pair_graph_has_two_parts_one_edge() {
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        assert_eq!(g.len(), 2, "two gear members");
        assert_eq!(g.edges.len(), 1, "one gear-mesh edge");
        assert!(g.dangling.is_empty());
        // The edge connects member 0 and member 1.
        assert_eq!(g.edges[0].a.min(g.edges[0].b), 0);
        assert_eq!(g.edges[0].a.max(g.edges[0].b), 1);
    }

    // ---- The solver: gear pair center distance -----------------------------

    #[test]
    fn solver_places_second_gear_at_the_derived_center_distance() {
        // module 2mm, z1 17 -> 34, z2 31 -> 62 => center distance 48mm.
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        // Ground at identity.
        assert_eq!(s.placement(0), Some(Transform::IDENTITY));
        // Second gear translated by 48mm along +X.
        let t1 = s.placement(1).expect("gear 2 is positioned");
        assert!(
            (t1.trans[0] - 48.0).abs() < 1e-9,
            "center distance 48mm, got {}",
            t1.trans[0]
        );
        assert_eq!(t1.trans[1], 0.0);
        assert_eq!(t1.trans[2], 0.0);
        assert!(s.disconnected.is_empty());
        assert!(s.redundant_connectors.is_empty());
    }

    #[test]
    fn an_explicit_center_distance_overrides_the_nominal_gear_mesh() {
        // `connect(mesh(g1), mesh(g2), 56mm)` places g2 at the OVERRIDE distance (56mm),
        // not the nominal meshing distance m·(z1+z2)/2 = 48mm — what lets a real gear
        // pair sit apart (clearance) or close (interference).
        let src = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn gear(teeth: Count) -> Solid {
                let axis: Axis = datum_z();
                let b = spur_gear(2.0mm, teeth, 20deg, 6.0mm);
                provide(b.axis, GearMesh { module: 2.0mm, pa: 20deg, teeth: teeth });
                return b;
            }
            fn pair() -> Part {
                let g1 = gear(17);
                let g2 = gear(31);
                connect(mesh(g1), mesh(g2), 56.0mm);
                return assembly(g1, g2);
            }
            fn main() { process fdm; emit pair(); }
        "#;
        let d = design_of(src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let t1 = s.placement(1).expect("g2 is positioned");
        assert!(
            (t1.trans[0] - 56.0).abs() < 1e-9,
            "g2 must sit at the override distance 56mm, got {}",
            t1.trans[0]
        );
    }

    #[test]
    fn nested_assembly_flattens_to_leaf_members_and_stacks() {
        // `assembly(assembly(a, b), c)` with a-b and b-c bolted: the solver flattens
        // the nested union to THREE leaf members and stacks them along +Z (M-D). The
        // inner connector is no longer collapsed into a self-loop, so all three plates
        // get distinct placements (a at 0, b at +6, c at +12; 6mm plates).
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let body = bore_hole(cylinder(40.0mm, 6.0mm, axis), 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                provide(body.left,  Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn chain() -> Part {
                let a = plate();
                let b = plate();
                let c = plate();
                bolt(a.inner, b.inner, cap_screw(M8, 40));
                bolt(b.left,  c.inner, cap_screw(M8, 40));
                return assembly(assembly(a, b), c);
            }
            fn main() { process cnc_mill; emit chain(); }
        "#;
        let d = design_of(src);
        let g = build_graph(&d);
        assert_eq!(
            g.parts.len(),
            3,
            "the nested union flattens to 3 leaf members"
        );
        let s = solve(&d, &g);
        let mut zs: Vec<f64> = (0..3)
            .map(|i| s.placement(i).expect("each member is placed").trans[2])
            .collect();
        zs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!(
            (zs[0] - 0.0).abs() < 1e-9 && (zs[1] - 6.0).abs() < 1e-9 && (zs[2] - 12.0).abs() < 1e-9,
            "the three leaf plates stack at Z 0/6/12, got {zs:?}"
        );
        assert!(
            s.disconnected.is_empty(),
            "all three leaves are connected (none collapsed to the origin)"
        );
    }

    // ---- FIX 2: gear-train placement guard ---------------------------------

    #[test]
    fn a_single_gear_pair_is_not_flagged_as_an_unplaceable_train() {
        // A single meshing PAIR places correctly along +X; no diagnostic.
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        assert!(
            gear_train_diagnostics(&d, &g).is_empty(),
            "a single gear pair must place fine, no train diagnostic"
        );
    }

    #[test]
    fn a_gear_chain_is_placeable_but_a_hub_is_rejected() {
        // A CHAIN — g1—g2—g3, each gear meshing at most TWO neighbours in a line — is
        // PLACEABLE (the chain extends along +X, each joint phased), so it is NOT
        // flagged. A HUB — one gear meshing THREE+ others — needs a bearing angle per
        // branch (the IR has none) and IS flagged (E0420), never silently mis-placed.
        let chain = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn main() { emit train(); }
            fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(module * teeth, 6.0mm, axis);
                provide(blank.left,  GearMesh { module: module, pa: pa, teeth: teeth });
                provide(blank.right, GearMesh { module: module, pa: pa, teeth: teeth });
                return blank;
            }
            fn train(module: Length = 2.0mm, pa: Angle = 20deg) -> Part {
                let g1 = gear(module, 17, pa);
                let g2 = gear(module, 31, pa);
                let g3 = gear(module, 17, pa);
                connect(g1.left, g2.left);
                connect(g2.right, g3.left);
                return assembly(g1, g2, g3);
            }
        "#;
        let d = design_of(chain);
        let g = build_graph(&d);
        assert_eq!(g.len(), 3, "three gear members");
        assert_eq!(g.edges.len(), 2, "two gear-mesh edges (a chain)");
        assert!(
            gear_train_diagnostics(&d, &g).is_empty(),
            "a gear CHAIN (each gear meshing <= 2 in a line) is placeable, not flagged"
        );

        // A HUB: one gear meshing THREE others (degree 3) -> rejected with E0420.
        let hub = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn main() { emit train(); }
            fn hub3(module: Length, teeth: Count, pa: Angle) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(module * teeth, 6.0mm, axis);
                provide(blank.a, GearMesh { module: module, pa: pa, teeth: teeth });
                provide(blank.b, GearMesh { module: module, pa: pa, teeth: teeth });
                provide(blank.c, GearMesh { module: module, pa: pa, teeth: teeth });
                return blank;
            }
            fn planet(module: Length, teeth: Count, pa: Angle) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(module * teeth, 6.0mm, axis);
                provide(blank.m, GearMesh { module: module, pa: pa, teeth: teeth });
                return blank;
            }
            fn train(module: Length = 2.0mm, pa: Angle = 20deg) -> Part {
                let h  = hub3(module, 31, pa);
                let p1 = planet(module, 17, pa);
                let p2 = planet(module, 17, pa);
                let p3 = planet(module, 17, pa);
                connect(h.a, p1.m);
                connect(h.b, p2.m);
                connect(h.c, p3.m);
                return assembly(h, p1, p2, p3);
            }
        "#;
        let d = design_of(hub);
        let g = build_graph(&d);
        let diags = gear_train_diagnostics(&d, &g);
        assert!(
            diags.iter().any(|x| x.code.as_deref() == Some("E0420")),
            "a gear HUB (one gear meshing 3+) must be rejected with E0420"
        );
    }

    #[test]
    fn an_even_driven_gear_chain_warns_about_an_off_axis_layout() {
        // The closed-form gear-mesh placement folds the meshing tooth PHASE into the
        // placement frame. An ODD driven gear has ~zero phase, so a chain stays on the
        // +X axis and `layout_warnings` is silent. An EVEN driven gear that is ALSO a
        // driver (mid-chain) takes a half-tooth phase whose rotated frame pushes the
        // NEXT gear off-axis (dy != 0) — surfaced as W0420 so `build`/`verify` never
        // ship that tilt SILENTLY. (The real fix is to decouple the phase from the
        // layout transform; until then, warn. Kernel-free — the phase is read from the
        // teeth count, not the geometry.)
        let train = |z1: u32, z2: u32, z3: u32| -> String {
            format!(
                r#"
                struct GearMesh {{ module: Length, pa: Angle, teeth: Count }}
                fn main() {{ emit train(); }}
                fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {{
                    let axis: Axis = datum_z();
                    let blank = cylinder(module * teeth, 6.0mm, axis);
                    provide(blank.left,  GearMesh {{ module: module, pa: pa, teeth: teeth }});
                    provide(blank.right, GearMesh {{ module: module, pa: pa, teeth: teeth }});
                    return blank;
                }}
                fn train(module: Length = 2.0mm, pa: Angle = 20deg) -> Part {{
                    let g1 = gear(module, {z1}, pa);
                    let g2 = gear(module, {z2}, pa);
                    let g3 = gear(module, {z3}, pa);
                    connect(g1.left,  g2.left);
                    connect(g2.right, g3.left);
                    return assembly(g1, g2, g3);
                }}
            "#
            )
        };

        // ODD driven gears (g2=31, g3=17): ~zero phase, chain stays on-axis -> silent.
        let d = design_of(&train(17, 31, 17));
        let g = build_graph(&d);
        let s = solve(&d, &g);
        assert!(
            layout_warnings(&d, &g, &s).is_empty(),
            "an odd-driven chain stays on the mesh axis — no tilt warning"
        );

        // EVEN driven gears (g2=18, g3=24): g2's half-tooth phase tilts g3 off-axis.
        let d = design_of(&train(24, 18, 24));
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let warns = layout_warnings(&d, &g, &s);
        assert!(
            warns.iter().any(|w| w.code.as_deref() == Some("W0420")),
            "an even-driven chain tilts the layout off-axis -> W0420, got: {:?}",
            warns.iter().map(|w| &w.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_single_even_gear_pair_meshes_on_axis_without_a_tilt_warning() {
        // A single meshing PAIR's driven gear spins IN PLACE at [cd, 0, 0] (dy = 0)
        // even with an even tooth count — there is no downstream member to push
        // off-axis — so `layout_warnings` must NOT flag it (the tilt is a chain-only
        // artifact, not a property of an even gear per se).
        let src = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn main() { emit pair(); }
            fn gear(teeth: Count) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(2.0mm * teeth, 6.0mm, axis);
                provide(blank.axis, GearMesh { module: 2.0mm, pa: 20deg, teeth: teeth });
                return blank;
            }
            fn pair() -> Part {
                let g1 = gear(20);
                let g2 = gear(20);
                connect(mesh(g1), mesh(g2));
                return assembly(g1, g2);
            }
        "#;
        let d = design_of(src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        assert!(
            layout_warnings(&d, &g, &s).is_empty(),
            "a single even pair meshes on-axis (driven gear spins in place) — no warning"
        );
    }

    #[test]
    fn solver_places_bolted_part_relative_to_ground() {
        // Two 6mm-thick plates bolted: the second sits on top of the first along +Z
        // by the first plate's height (6mm) — a derived, relative placement.
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        assert_eq!(s.placement(0), Some(Transform::IDENTITY));
        let t1 = s.placement(1).expect("plate 2 positioned");
        assert!(
            (t1.trans[2] - 6.0).abs() < 1e-9,
            "stacked by plate height 6mm, got {}",
            t1.trans[2]
        );
        assert_eq!(t1.trans[0], 0.0);
        assert_eq!(t1.trans[1], 0.0);
    }

    // ---- DOF / loose-part check --------------------------------------------

    #[test]
    fn gear_pair_has_no_loose_parts_intentional_spin_not_flagged() {
        // The meshed gear's residual is exactly its intentional spin (Rz), declared
        // by the GearMesh connector — so it is NOT loose.
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        assert!(
            !report.has_loose(),
            "a correctly-meshed gear is not loose: {:?}",
            report.loose
        );
    }

    #[test]
    fn solver_places_bayonet_part_with_a_nonidentity_lock_twist() {
        // A bayonet seats coaxially (identity translation) and LOCKS with a twist:
        // the placed part carries a real Rz(30deg) rotation — NOT identity — so
        // downstream render/collision/discharge see the locked orientation.
        let d = design_of(BAYONET);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        assert_eq!(s.placement(0), Some(Transform::IDENTITY));
        let t1 = s.placement(1).expect("bayonet part positioned");
        // Coaxial seat: no translation.
        assert_eq!(t1.trans, [0.0, 0.0, 0.0]);
        // A genuine Rz(30deg) twist — the pose does NOT collapse to identity.
        assert!(
            !t1.rotation_is_identity(),
            "the lock twist must be non-identity"
        );
        let expected = rot_z(30.0_f64.to_radians());
        for (got_row, want_row) in t1.rot.iter().zip(expected.iter()) {
            for (got, want) in got_row.iter().zip(want_row.iter()) {
                assert!(
                    (got - want).abs() < 1e-9,
                    "rotation should match Rz(30deg): {got} vs {want}"
                );
            }
        }
    }

    #[test]
    fn a_single_bayonet_locks_all_dof_and_is_not_loose() {
        // Unlike a single bolt (which leaves the spin Rz free and is flagged loose),
        // one bayonet LOCKS the spin via its twist — it removes all 6 DOF, so the
        // mated part is fully constrained and NOT flagged loose.
        let d = design_of(BAYONET);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        assert!(
            !report.has_loose(),
            "a locked bayonet joint is not loose: {:?}",
            report.loose
        );
    }

    #[test]
    fn a_single_bolt_leaves_residual_spin_and_is_flagged_loose() {
        // A bolted joint removes 5 DOF, leaving spin about the bolt. With a SINGLE
        // bolt that residual spin is undeclared-free => the part IS flagged loose.
        // This documents the conservative (never false-pass) direction.
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        assert!(report.has_loose());
        assert_eq!(report.loose[0].reason, LooseReason::ResidualFreedom);
        assert!(report.loose[0].residual.contains(Dof::Rz));
    }

    #[test]
    fn two_bolts_fully_constrain_the_plate_no_loose_parts() {
        // Two separated bolts pin the residual spin too (the "two pins fully locate"
        // rule): a two-bolt plate is fully constrained — no loose parts.
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(40.0mm, 6.0mm, axis);
                let body = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                provide(body.left,  Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn main() { emit twin_bolted(); }
            fn twin_bolted() -> Solid {
                let a = plate();
                let b = plate();
                let s1 = cap_screw(M8, 40);
                let s2 = cap_screw(M8, 40);
                bolt(a.inner, b.inner, s1);
                bolt(a.left,  b.left,  s2);
                return union(a, b);
            }
        "#;
        let d = design_of(src);
        let g = build_graph(&d);
        assert_eq!(g.edges.len(), 2, "two bolt connectors");
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        assert!(
            !report.has_loose(),
            "two bolts fully constrain the plate, got loose: {:?}",
            report.loose
        );
    }

    #[test]
    fn two_bolts_on_the_same_interface_are_collinear_and_leave_the_part_loose() {
        // FIX 1 (the forbidden direction): two bolts on the SAME interface pair are
        // COLLINEAR — they share one axis, so the part is still free to SPIN about
        // that axis. The anti-spin credit must NOT fire from a raw edge count; it
        // requires two SPATIALLY DISTINCT attachment sites. Here both bolts mate
        // `a.inner <-> b.inner`, a single site, so the plate is genuinely loose
        // (residual Rz) and MUST be flagged — never false-passed as constrained.
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(40.0mm, 6.0mm, axis);
                let body = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn main() { emit twin_collinear(); }
            fn twin_collinear() -> Solid {
                let a = plate();
                let b = plate();
                let s1 = cap_screw(M8, 40);
                let s2 = cap_screw(M8, 40);
                // BOTH bolts on the same interface pair => collinear, one axis.
                bolt(a.inner, b.inner, s1);
                bolt(a.inner, b.inner, s2);
                return union(a, b);
            }
        "#;
        let d = design_of(src);
        let g = build_graph(&d);
        assert_eq!(g.edges.len(), 2, "two bolt connectors (same interface)");
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        assert!(
            report.has_loose(),
            "two COLLINEAR bolts must NOT constrain the spin — the part is loose"
        );
        let plate_b = report
            .loose
            .iter()
            .find(|l| l.member == 1)
            .expect("plate b (member 1) is loose");
        assert_eq!(plate_b.reason, LooseReason::ResidualFreedom);
        assert!(
            plate_b.residual.contains(Dof::Rz),
            "the residual freedom is the un-pinned axis spin (Rz), got {}",
            plate_b.residual.describe()
        );
    }

    #[test]
    fn two_bolts_on_distinct_interfaces_constrain_the_part() {
        // The companion to the collinear case: two bolts on DISTINCT interfaces
        // (`.inner` + `.left`) are at separated locations, so they DO pin the spin —
        // the part is fully constrained. Same shape as `bolted_assembly.datum`.
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(40.0mm, 6.0mm, axis);
                let body = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                provide(body.left,  Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn main() { emit twin_separated(); }
            fn twin_separated() -> Solid {
                let a = plate();
                let b = plate();
                let s1 = cap_screw(M8, 40);
                let s2 = cap_screw(M8, 40);
                bolt(a.inner, b.inner, s1);
                bolt(a.left,  b.left,  s2);
                return union(a, b);
            }
        "#;
        let d = design_of(src);
        let g = build_graph(&d);
        assert_eq!(
            g.edges.len(),
            2,
            "two bolt connectors (distinct interfaces)"
        );
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        assert!(
            !report.has_loose(),
            "two SEPARATED bolts fully constrain the plate, got loose: {:?}",
            report.loose
        );
    }

    #[test]
    fn a_floating_part_with_no_connectors_is_loose() {
        // Three solids unioned, only two connected: the third floats free.
        let src = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn main() { emit rig(); }
            fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(module * teeth, 6.0mm, axis);
                provide(blank.axis, GearMesh { module: module, pa: pa, teeth: teeth });
                return blank;
            }
            fn plain() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 6.0mm, axis);
            }
            fn rig(module: Length = 2.0mm, pa: Angle = 20deg) -> Solid {
                let g1 = gear(module, 17, pa);
                let g2 = gear(module, 31, pa);
                let f  = plain();
                connect(mesh(g1), mesh(g2));
                return union(g1, g2, f);
            }
        "#;
        let d = design_of(src);
        let g = build_graph(&d);
        assert_eq!(g.len(), 3, "three members");
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        assert!(report.has_loose(), "the floating part must be loose");
        let floating = report
            .loose
            .iter()
            .find(|l| l.member == 2)
            .expect("member 2 loose");
        assert_eq!(floating.reason, LooseReason::NoGroundPath);
        assert!(s.disconnected.contains(&2));
    }

    // ---- Instructions ------------------------------------------------------

    #[test]
    fn instructions_are_deterministic_and_ordered_from_ground() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let i1 = instructions(&d, &g);
        let i2 = instructions(&d, &g);
        assert_eq!(i1, i2, "instructions are reproducible");
        assert_eq!(i1.steps.len(), 2, "ground + one mate");
        assert!(i1.steps[0].contains("ground"));
        assert!(i1.steps[1].contains("bolted"));
        // The fastener designation is named.
        assert!(i1.steps[1].contains("ISO 4762"));
        assert!(i1.steps[1].contains("M8x40"));
    }

    #[test]
    fn gear_pair_instructions_name_the_mesh() {
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        let i = instructions(&d, &g);
        assert_eq!(i.steps.len(), 2);
        assert!(i.steps[1].contains("gear-mesh"));
    }

    // ---- Located interfaces (mate frames) -----------------------------------

    fn assert_vec_close(a: [f64; 3], b: [f64; 3], what: &str) {
        for k in 0..3 {
            assert!((a[k] - b[k]).abs() < 1e-9, "{what}: {a:?} vs {b:?}");
        }
    }

    #[test]
    fn transform_axis_angle_round_trips_general_and_half_turn_rotations() {
        for (axis, angle) in [
            ([1.0, 0.0, 0.0], 0.6),
            ([0.3, -0.5, 0.8], 2.2),
            ([0.0, 1.0, 0.0], std::f64::consts::PI),
            ([1.0, 1.0, 0.0], std::f64::consts::PI),
        ] {
            let r = Transform::rotation(axis[0], axis[1], axis[2], angle).expect("valid axis");
            let (n, a) = r.axis_angle().expect("a proper rotation");
            let back = Transform::rotation(n[0], n[1], n[2], a).expect("valid");
            for i in 0..3 {
                assert_vec_close(back.rot[i], r.rot[i], "rotation row");
            }
            // inverse ∘ self = identity
            let id = r.inverse().compose(&r);
            assert!(id.rotation_is_identity());
        }
        assert!(Transform::rotation(0.0, 0.0, 0.0, 1.0).is_none());
    }

    /// A tray (ground) with a TILTED pocket whose cutter is also its locator, and a
    /// disc located on its own base: the face mate makes the frames coincide, so the
    /// disc lands exactly on the pocket floor with the pocket's tilt.
    const LOCATED_TILTED: &str = r#"
        struct Seat { d: Length }
        fn main() { emit tray_and_disc(); }
        fn tray_and_disc() -> Part {
            let axis: Axis = datum_z();
            let cutter = move(rotate(cylinder(20.0mm, 30.0mm, axis), 1, 0, 0, 30deg), 25.0mm, 20.0mm, 4.0mm);
            let tray = cut(box(50.0mm, 40.0mm, 20.0mm), cutter);
            provide(tray.pocket, Seat { d: 20.0mm }, cutter);
            let disc = cylinder(18.0mm, 3.0mm, axis);
            provide(disc.seat, Seat { d: 20.0mm }, disc);
            connect(tray.pocket, disc.seat);
            return assembly(tray, disc);
        }
    "#;

    #[test]
    fn construction_frame_follows_move_and_rotate_through_cut() {
        let d = design_of(LOCATED_TILTED);
        let tray_iface = d
            .interfaces
            .iter()
            .find(|i| i.face.name == "pocket")
            .unwrap();
        let f = tray_iface.frame.expect("the tray interface is located");
        assert_vec_close(
            f.origin,
            [25.0, 20.0, 4.0],
            "frame origin = the cutter's move",
        );
        // +Z of the cutter rotated 30° about +X: (0, -sin30, cos30).
        let z = [f.rot[0][2], f.rot[1][2], f.rot[2][2]];
        assert_vec_close(z, [0.0, -0.5, 3f64.sqrt() / 2.0], "frame +Z");
        let disc_iface = d.interfaces.iter().find(|i| i.face.name == "seat").unwrap();
        let fd = disc_iface.frame.expect("disc located on itself");
        assert_vec_close(fd.origin, [0.0, 0.0, 0.0], "identity frame");
    }

    #[test]
    fn located_face_mate_places_the_part_on_the_tilted_pocket_floor() {
        let d = design_of(LOCATED_TILTED);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let p = s.placement(1).expect("the disc is placed");
        assert_vec_close(
            p.trans,
            [25.0, 20.0, 4.0],
            "disc origin on the pocket floor",
        );
        assert_vec_close(
            p.z_axis(),
            [0.0, -0.5, 3f64.sqrt() / 2.0],
            "disc axis = pocket axis",
        );
        assert!(
            !p.rotation_is_identity(),
            "a real 3D rotation, not a +Z stack"
        );
        assert!(frame_diagnostics(&d, &g, &s).is_empty());
    }

    #[test]
    fn located_placement_is_symmetric_when_the_receiver_is_placed_second() {
        // Same mate, but the DISC is the ground: the tray must then be placed so the
        // frames still coincide (rel(b→a) = F_b ∘ F_a⁻¹).
        let src = LOCATED_TILTED.replace("assembly(tray, disc)", "assembly(disc, tray)");
        let d = design_of(&src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let tray_place = s.placement(1).expect("tray placed");
        let tray_iface = d
            .interfaces
            .iter()
            .position(|i| i.face.name == "pocket")
            .unwrap();
        let w = world_interface_frame(&d, &g, &s, tray_iface, 1).expect("located");
        assert!(
            w.rotation_is_identity(),
            "the pocket frame lands on the disc's identity frame"
        );
        assert_vec_close(w.trans, [0.0, 0.0, 0.0], "pocket origin at the disc origin");
        assert!(!tray_place.rotation_is_identity());
    }

    #[test]
    fn mixed_located_and_unlocated_interfaces_are_e0358() {
        let src = LOCATED_TILTED.replace(
            "provide(disc.seat, Seat { d: 20.0mm }, disc);",
            "provide(disc.seat, Seat { d: 20.0mm });",
        );
        let r = compile(&src);
        assert!(!r.accepted());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0358")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_union_locator_is_e0356() {
        let src = LOCATED_TILTED.replace(
            "provide(disc.seat, Seat { d: 20.0mm }, disc);",
            "provide(disc.seat, Seat { d: 20.0mm }, union(disc, move(disc, 1.0mm, 0.0mm, 0.0mm)));",
        );
        let r = compile(&src);
        assert!(!r.accepted());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0356")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_mirror_locator_is_e0356() {
        // A reflection is not a rigid pose: refuse it loudly rather than drop it.
        let src = LOCATED_TILTED.replace(
            "provide(disc.seat, Seat { d: 20.0mm }, disc);",
            "provide(disc.seat, Seat { d: 20.0mm }, mirror(disc, 1.0, 0.0, 0.0));",
        );
        let r = compile(&src);
        assert!(!r.accepted());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0356")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_located_interface_inside_a_mirrored_member_is_e0364() {
        // The tray member is the MIRROR of the located cut: its pocket frame would be
        // reflected, so carrying it into the member must fail loudly, never silently
        // use the un-reflected frame.
        let src = LOCATED_TILTED.replace(
            "return assembly(tray, disc);",
            "return assembly(mirror(tray, 1.0, 0.0, 0.0), disc);",
        );
        let r = compile(&src);
        assert!(!r.accepted());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0364")),
            "{:?}",
            r.diagnostics
        );
    }

    /// Two plates joined by TWO located bolts. With matching hole positions the
    /// second (redundant) bolt agrees; with a mis-placed hole it is E0365.
    fn two_bolt_plates(second_hole_x: &str) -> String {
        format!(
            r#"
            struct Hole {{ d: Length }}
            fn main() {{ emit plates(); }}
            fn plates() -> Part {{
                let axis: Axis = datum_z();
                let base = box(60.0mm, 30.0mm, 6.0mm);
                let h1 = move(cylinder(3.0mm, 1.0mm, axis), 10.0mm, 15.0mm, 6.0mm);
                let h2 = move(cylinder(3.0mm, 1.0mm, axis), 50.0mm, 15.0mm, 6.0mm);
                provide(base.h1, Hole {{ d: 3.0mm }}, h1);
                provide(base.h2, Hole {{ d: 3.0mm }}, h2);
                let lid = box(60.0mm, 30.0mm, 2.0mm);
                let k1 = move(cylinder(3.0mm, 1.0mm, axis), 10.0mm, 15.0mm, 0.0mm);
                let k2 = move(cylinder(3.0mm, 1.0mm, axis), {second_hole_x}, 15.0mm, 0.0mm);
                provide(lid.h1, Hole {{ d: 3.0mm }}, k1);
                provide(lid.h2, Hole {{ d: 3.0mm }}, k2);
                bolt(base.h1, lid.h1, cap_screw(M3, 10));
                bolt(base.h2, lid.h2, cap_screw(M3, 10));
                return assembly(base, lid);
            }}
            "#
        )
    }

    #[test]
    fn located_bolts_stack_the_lid_on_the_base_and_agree() {
        let d = design_of(&two_bolt_plates("50.0mm"));
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let p = s.placement(1).expect("lid placed");
        assert_vec_close(p.trans, [0.0, 0.0, 6.0], "lid sits on the base top");
        assert!(p.rotation_is_identity());
        assert_eq!(s.redundant_connectors.len(), 1);
        assert!(frame_diagnostics(&d, &g, &s).is_empty());
        // Two distinct hole sites pin the spin: not loose.
        assert!(!loose_parts(&d, &g, &s).has_loose());
    }

    /// A tray (ground) with a round pocket on its top face; `JOIN` is replaced by the
    /// connector under test joining the pocket to a disc located on its own base.
    const NEST_TRAY: &str = r#"
        struct Seat { d: Length }
        fn main() { emit tray_and_disc(); }
        fn tray_and_disc() -> Part {
            let axis: Axis = datum_z();
            let pocket = move(cylinder(20.0mm, 10.0mm, axis), 25.0mm, 20.0mm, 7.0mm);
            let tray = cut(box(50.0mm, 40.0mm, 10.0mm), pocket);
            provide(tray.pocket, Seat { d: 20.0mm }, pocket);
            let disc = cylinder(19.0mm, 2.0mm, axis);
            provide(disc.seat, Seat { d: 20.0mm }, disc);
            JOIN;
            return assembly(tray, disc);
        }
    "#;

    fn nest_tray(join: &str) -> Design {
        design_of(&NEST_TRAY.replace("JOIN", join))
    }

    #[test]
    fn one_glue_fully_constrains_the_part() {
        let d = nest_tray("glue(tray.pocket, disc.seat)");
        assert_eq!(d.connectors[0].kind, ConnectorKind::Glued);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        assert_vec_close(
            s.placement(1).unwrap().trans,
            [25.0, 20.0, 7.0],
            "disc on the floor",
        );
        assert!(
            !loose_parts(&d, &g, &s).has_loose(),
            "a bond removes all 6 DOF"
        );
        let steps = instructions(&d, &g);
        assert!(
            steps.steps[1].contains("Bond part #1 `disc`"),
            "{:?}",
            steps.steps
        );
        assert!(steps.steps[1].contains("adhesive"));
        assert!(steps.steps[0].contains("`tray`"));
    }

    #[test]
    fn one_panel_mount_fully_constrains_the_part() {
        let d = nest_tray("panel_mount(tray.pocket, disc.seat)");
        let g = build_graph(&d);
        let s = solve(&d, &g);
        assert!(!loose_parts(&d, &g, &s).has_loose());
        assert!(instructions(&d, &g).steps[1].contains("panel nut"));
    }

    #[test]
    fn a_nest_alone_is_pending_lift_and_spin_retention_never_a_pass() {
        let d = nest_tray("nest(tray.pocket, disc.seat)");
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        assert!(report.has_loose(), "an unproven nest is fail-safe loose");
        assert!(
            !report.has_definite_loose(),
            "but only pending, not definite"
        );
        let lp = &report.loose[0];
        assert_eq!(lp.reason, LooseReason::PendingRetention);
        let kinds: Vec<ClaimKind> = lp.claims.iter().map(|c| c.kind).collect();
        assert_eq!(kinds, vec![ClaimKind::Lift, ClaimKind::Spin]);
        assert_vec_close(lp.claims[0].axis, [0.0, 0.0, 1.0], "lifts out along +Z");
        assert_vec_close(
            lp.claims[0].point,
            [25.0, 20.0, 7.0],
            "claim at the pocket floor",
        );
        assert_eq!(lp.claims[0].partner, 0);
        assert!(instructions(&d, &g).steps[1].contains("form-fit nest"));
    }

    #[test]
    fn a_nest_plus_a_bond_needs_no_retention_proof() {
        let src = NEST_TRAY
            .replace(
                "JOIN",
                "nest(tray.pocket, disc.seat); glue(tray.lip, disc.top)",
            )
            .replace(
                "provide(disc.seat, Seat { d: 20.0mm }, disc);",
                "provide(disc.seat, Seat { d: 20.0mm }, disc);
                 provide(tray.lip, Seat { d: 20.0mm }, move(pocket, 0.0mm, 0.0mm, 2.0mm));
                 provide(disc.top, Seat { d: 20.0mm }, move(disc, 0.0mm, 0.0mm, 2.0mm));",
            );
        let d = design_of(&src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        assert!(frame_diagnostics(&d, &g, &s).is_empty());
        assert!(!loose_parts(&d, &g, &s).has_loose());
    }

    #[test]
    fn a_part_glued_only_to_a_nested_part_does_not_fix_it() {
        // The cap is bonded to the DISC only: it rides out with the disc, so the bond
        // must not count as holding the disc (the disc stays pending retention).
        let src = NEST_TRAY
            .replace(
                "JOIN",
                "nest(tray.pocket, disc.seat); glue(disc.top, cap.under)",
            )
            .replace(
                "provide(disc.seat, Seat { d: 20.0mm }, disc);",
                "provide(disc.seat, Seat { d: 20.0mm }, disc);
                 provide(disc.top, Seat { d: 20.0mm }, move(disc, 0.0mm, 0.0mm, 2.0mm));
                 let cap = box(30.0mm, 30.0mm, 2.0mm);
                 provide(cap.under, Seat { d: 20.0mm }, cap);",
            )
            .replace("assembly(tray, disc)", "assembly(tray, disc, cap)");
        let d = design_of(&src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        let disc = report
            .loose
            .iter()
            .find(|l| l.member == 1)
            .expect("disc flagged");
        assert_eq!(disc.reason, LooseReason::PendingRetention);
        assert!(
            report.loose.iter().all(|l| l.member != 2),
            "the cap itself is held by the disc"
        );
    }

    #[test]
    fn two_nested_parts_glued_only_to_each_other_stay_pending_retention() {
        // The disc nests in the pocket, the cap in the lip; they are bonded only to
        // EACH OTHER. Each partner reaches ground only through its own unproven nest,
        // so the bond must not fix either: both stay pending with nest claims (the
        // pair lifts out together), never "fully constrained" with zero claims.
        let src = NEST_TRAY
            .replace(
                "JOIN",
                "nest(tray.pocket, disc.seat); nest(tray.lip, cap.seat); \
                 glue(disc.top, cap.under)",
            )
            .replace(
                "provide(disc.seat, Seat { d: 20.0mm }, disc);",
                "provide(disc.seat, Seat { d: 20.0mm }, disc);
                 provide(disc.top, Seat { d: 20.0mm }, move(disc, 0.0mm, 0.0mm, 2.0mm));
                 provide(tray.lip, Seat { d: 20.0mm }, move(pocket, 0.0mm, 0.0mm, 2.0mm));
                 let cap = box(30.0mm, 30.0mm, 2.0mm);
                 provide(cap.under, Seat { d: 20.0mm }, cap);
                 provide(cap.seat, Seat { d: 20.0mm }, cap);",
            )
            .replace("assembly(tray, disc)", "assembly(tray, disc, cap)");
        let d = design_of(&src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        assert!(frame_diagnostics(&d, &g, &s).is_empty());
        let report = loose_parts(&d, &g, &s);
        for m in [1, 2] {
            let lp = report
                .loose
                .iter()
                .find(|l| l.member == m)
                .unwrap_or_else(|| panic!("member {m} must stay flagged: {report:?}"));
            assert_eq!(lp.reason, LooseReason::PendingRetention, "{lp:?}");
            assert!(!lp.claims.is_empty(), "{lp:?}");
        }
    }

    #[test]
    fn two_parallel_nests_keep_a_rank_completing_claim() {
        // A board nested in TWO parallel pockets: each lift row duplicates the other,
        // so no claim is individually needed — yet the hard rows reach only rank 5.
        // The kept claims must still complete the rank (never an empty claim list).
        let src = r#"
            struct Seat { d: Length }
            fn main() { emit a(); }
            fn a() -> Part {
                let axis: Axis = datum_z();
                let p1 = move(cylinder(8.0mm, 10.0mm, axis), 15.0mm, 20.0mm, 7.0mm);
                let p2 = move(cylinder(8.0mm, 10.0mm, axis), 35.0mm, 20.0mm, 7.0mm);
                let tray = cut(cut(box(50.0mm, 40.0mm, 10.0mm), p1), p2);
                provide(tray.p1, Seat { d: 8.0mm }, p1);
                provide(tray.p2, Seat { d: 8.0mm }, p2);
                let board = box(30.0mm, 10.0mm, 2.0mm);
                provide(board.s1, Seat { d: 8.0mm }, cylinder(8.0mm, 1.0mm, axis));
                provide(board.s2, Seat { d: 8.0mm }, move(cylinder(8.0mm, 1.0mm, axis), 20.0mm, 0.0mm, 0.0mm));
                nest(tray.p1, board.s1);
                nest(tray.p2, board.s2);
                return assembly(tray, board);
            }
        "#;
        let d = design_of(src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        assert!(frame_diagnostics(&d, &g, &s).is_empty());
        let report = loose_parts(&d, &g, &s);
        let lp = report
            .loose
            .iter()
            .find(|l| l.member == 1)
            .expect("board flagged");
        assert_eq!(lp.reason, LooseReason::PendingRetention, "{lp:?}");
        let kinds: Vec<ClaimKind> = lp.claims.iter().map(|c| c.kind).collect();
        assert_eq!(kinds, vec![ClaimKind::Lift], "{lp:?}");
    }

    #[test]
    fn two_located_bolts_through_the_same_hole_leave_the_spin_free() {
        // Both bolts share ONE hole position (different interface names): the
        // world-frame rank is 5 (spin about the shared axis) — loose, never a pass.
        let src =
            two_bolt_plates("10.0mm").replace("50.0mm, 15.0mm, 6.0mm", "10.0mm, 15.0mm, 6.0mm");
        let d = design_of(&src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let report = loose_parts(&d, &g, &s);
        assert!(report.has_definite_loose(), "{report:?}");
        assert_eq!(report.loose[0].reason, LooseReason::ResidualFreedom);
    }

    #[test]
    fn frame_only_connectors_require_located_interfaces() {
        let src = NEST_TRAY
            .replace("JOIN", "nest(tray.pocket, disc.seat)")
            .replace(
                "provide(tray.pocket, Seat { d: 20.0mm }, pocket);",
                "provide(tray.pocket, Seat { d: 20.0mm });",
            );
        let r = compile(&src);
        assert!(!r.accepted());
        let e = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0358"))
            .unwrap_or_else(|| panic!("{:?}", r.diagnostics));
        assert!(
            e.message.contains("`pocket` has no locator"),
            "{}",
            e.message
        );
    }

    #[test]
    fn member_display_names_come_from_source_bindings_and_dedupe() {
        let d = nest_tray("glue(tray.pocket, disc.seat)");
        let g = build_graph(&d);
        assert_eq!(member_display_names(&d, &g), vec!["tray", "disc"]);
        // Nested sub-assemblies prefix their leaves.
        let nested = design_of(SUB_ASSEMBLY_SRC);
        let gn = build_graph(&nested);
        assert_eq!(
            member_display_names(&nested, &gn),
            vec!["br/a", "br/b", "cover"]
        );
    }

    const SUB_ASSEMBLY_SRC: &str = r#"
        struct Bore { d: Length, fit: FitClass }
        fn plate() -> Solid {
            let axis: Axis = datum_z();
            let body = bore_hole(cylinder(40.0mm, 6.0mm, axis), 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H12 });
            provide(body.left,  Bore { d: 8.0mm, fit: H12 });
            return body;
        }
        fn bracket() -> Part {
            let a = plate();
            let b = plate();
            bolt(a.inner, b.inner, cap_screw(M8, 40));
            bolt(a.left,  b.left,  cap_screw(M8, 40));
            provide(b.deck,  Bore { d: 8.0mm, fit: H12 });
            provide(b.mount, Bore { d: 8.0mm, fit: H12 });
            return assembly(a, b);
        }
        fn product() -> Part {
            let br = bracket();
            let cover = plate();
            bolt(br.deck,  cover.inner, cap_screw(M8, 40));
            bolt(br.mount, cover.left,  cap_screw(M8, 40));
            return assembly(br, cover);
        }
        fn main() { emit product(); }
    "#;

    #[test]
    fn a_misplaced_hole_in_a_located_bolt_pattern_is_e0365() {
        let r = compile(&two_bolt_plates("49.5mm"));
        assert!(
            !r.accepted(),
            "a 0.5mm hole-pattern mismatch must be rejected"
        );
        let d = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0365"))
            .unwrap_or_else(|| panic!("E0365 expected: {:?}", r.diagnostics));
        assert!(d.message.contains("0.5000mm"), "{}", d.message);
    }

    /// A printed screw joining a block and a bolt; `body` is spliced into `main` after the
    /// block (with its `hole`) is built. Issue #28 / `E0368`.
    fn screwed(body: &str) -> String {
        format!(
            r#"
        fn th() -> Solid {{ return printed_thread(6mm, 1mm, 5mm); }}
        fn hole_at() -> Solid {{
            return move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
        }}
        fn bolt_with(t: Solid) -> Solid {{
            let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
            return fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, t);
        }}
        fn main() {{
            process fdm;
            let hole = hole_at();
            let block = cut(box(20mm, 20mm, 12mm), hole);
{body}
        }}
    "#
        )
    }

    #[test]
    fn a_second_builder_call_screwed_but_fused_into_nothing_is_e0368() {
        // Issue #28: `th()` fused into the bolt and another `th()` passed to `screw` are two
        // shapes; the screwed one is in no part, so the graph dropped the screw silently.
        let src = screwed(
            "            let bolt = bolt_with(th());
            screw(hole, th());
            emit assembly(block, bolt);",
        );
        let r = compile(&src);
        assert!(!r.accepted(), "{:?}", r.diagnostics);
        let errors: Vec<_> = r
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .collect();
        assert_eq!(errors.len(), 1, "{errors:?}");
        let d = errors[0];
        assert_eq!(d.code.as_deref(), Some("E0368"));
        assert_eq!(&src[d.span.start..d.span.end], "screw(hole, th())");
        assert!(d.message.contains("printed screw"), "{}", d.message);
        assert!(
            d.message.contains("fused into / cut from nothing"),
            "{}",
            d.message
        );
        // The label points at where the orphaned thread was built (inside `th`).
        let built = &d.labels[0];
        assert_eq!(
            &src[built.span.start..built.span.end],
            "printed_thread(6mm, 1mm, 5mm)"
        );
    }

    #[test]
    fn the_bound_thread_fused_and_screwed_is_accepted() {
        let src = screwed(
            "            let thread = th();
            let bolt = bolt_with(thread);
            screw(hole, thread);
            emit assembly(block, bolt);",
        );
        let r = compile(&src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("an IR");
        let graph = build_graph(&design);
        assert_eq!(graph.edges.len(), 1);
        assert!(graph.dangling.is_empty());
    }

    #[test]
    fn a_screwed_part_left_out_of_the_emitted_assembly_is_e0368() {
        let src = screwed(
            "            let thread = th();
            let bolt = bolt_with(thread);
            screw(hole, thread);
            let spacer = move(box(5mm, 5mm, 5mm), 30mm, 0mm, 0mm);
            emit assembly(block, spacer);",
        );
        let r = compile(&src);
        let found: Vec<_> = r
            .diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("E0368"))
            .collect();
        assert_eq!(found.len(), 1, "{:?}", r.diagnostics);
        assert!(
            found[0]
                .message
                .contains("on a part that is in no emitted assembly"),
            "{}",
            found[0].message
        );
    }

    // Value: protects=E0368 on a WHOLE part left out of the `emit` (a box glued to an
    // emitted part, built into nothing) names that repair — emit it with the assembly —
    // besides the second-builder-call one; fails_when=an unconsumed orphan is only ever
    // called a separate copy of a builder call (review finding adversarial-native#1, QA
    // capture 002: "bind it once with `let`" for a forgotten part); why_new=the only part
    // case had its orphan built into a non-emitted part (`consumed`); seam=none;
    // no_claim=telling the two causes apart (they look alike in the IR, so both are named)
    #[test]
    fn a_whole_part_left_out_of_the_emit_is_told_to_be_emitted() {
        let src = r#"
            struct Sitz { d: Length }
            fn marke() -> Solid { return cylinder(1mm, 1mm, datum_z()); }
            fn main() {
                process fdm;
                let a = box(20mm, 20mm, 5mm);
                let b = move(box(20mm, 20mm, 5mm), 0mm, 0mm, 5mm);
                glue(provide(a.top, Sitz { d: 1mm }, move(marke(), 0mm, 0mm, 5mm)),
                     provide(b.bottom, Sitz { d: 1mm }, move(marke(), 0mm, 0mm, 5mm)));
                let spacer = move(box(5mm, 5mm, 5mm), 30mm, 0mm, 0mm);
                glue(provide(a.side, Sitz { d: 1mm }, marke()),
                     provide(spacer.foot, Sitz { d: 1mm }, marke()));
                emit assembly(a, b);
            }
        "#;
        let r = compile(src);
        let found: Vec<_> = r
            .diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("E0368"))
            .collect();
        assert_eq!(found.len(), 1, "{:?}", r.diagnostics);
        let m = &found[0].message;
        assert!(m.contains("emit it with the assembly"), "{m}");
        // The other cause it cannot be told apart from stays named.
        assert!(m.contains("bind it once with `let`"), "{m}");
    }

    #[test]
    fn e0368_stays_silent_where_no_emitted_assembly_loses_a_connector() {
        // A lone emitted part is placed by no connector.
        let lone = screwed(
            "            let bolt = bolt_with(th());
            screw(hole, th());
            emit block;",
        );
        // Both sides emitted, as separate deliverables (dangling only in each other's graph).
        let separate = screwed(
            "            let thread = th();
            let bolt = bolt_with(thread);
            screw(hole, thread);
            emit block;
            emit bolt;",
        );
        // A connector wholly on geometry that is not emitted touches no deliverable.
        let unemitted = screwed(
            "            let thread = th();
            let bolt = bolt_with(thread);
            screw(hole, thread);
            let h2 = hole_at();
            let b2 = cut(box(20mm, 20mm, 12mm), h2);
            let t2 = th();
            let bolt2 = bolt_with(t2);
            screw(h2, t2);
            emit assembly(block, bolt);",
        );
        for src in [lone, separate, unemitted] {
            let r = compile(&src);
            assert!(r.accepted(), "{src}\n{:?}", r.diagnostics);
        }
    }

    #[test]
    fn e0368_stays_silent_for_an_interface_on_a_group_inside_the_deliverable() {
        // An interface provided on a `union` group that is itself in the emitted assembly
        // (an environment picture, like issue #28's bb0016e `fahrweg_bild`): the shape IS
        // emitted, it only belongs to no single member. Not a copy fused into nothing, so
        // outside E0368's rule (the graph still cannot map it onto one member).
        let src = r#"
            struct Sitz { d: Length }
            fn marke() -> Solid { return cylinder(1mm, 1mm, datum_z()); }
            fn main() {
                process fdm;
                let a = box(20mm, 20mm, 5mm);
                let b = move(box(20mm, 20mm, 5mm), 0mm, 0mm, 5mm);
                glue(provide(a.top, Sitz { d: 1mm }, move(marke(), 0mm, 0mm, 5mm)),
                     provide(b.bottom, Sitz { d: 1mm }, move(marke(), 0mm, 0mm, 5mm)));
                let bild = union(move(box(5mm, 5mm, 1mm), 40mm, 0mm, 0mm),
                                 move(box(5mm, 5mm, 1mm), 50mm, 0mm, 0mm));
                glue(provide(a.bild, Sitz { d: 1mm }, marke()),
                     provide(bild.kopf, Sitz { d: 1mm }, marke()));
                emit assembly(a, b, bild);
            }
        "#;
        let r = compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("an IR");
        assert_eq!(build_graph(&design).dangling, vec![1]);
    }
}
