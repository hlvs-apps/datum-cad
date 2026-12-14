//! Printed cantilever and rectangular-wire coil models, in their relaxed print frames.

use std::f64::consts::{PI, TAU};

use crate::assembly::Transform;
use crate::ir::{Design, Path, PointPathUp, Profile, ShapeId, ShapeKind};
use crate::material::Material;
use crate::process::{BuiltinProcess, FdmSettings};
use crate::span::Span;
use crate::units::Quantity;

use super::elastica;

/// Largest crown travel of a printed leaf, as a fraction of its span.
pub const LEAF_TRAVEL_LIMIT: f64 = 0.3;

/// An integral printed cantilever in its relaxed frame: +X along the span, +Y
/// across the width, +Z toward the pad. The section is centred on the X axis.
/// An optional rigid stem of `stem` stands on the tip along +Z. The spherical
/// crown of radius `nose` is centred on the stem's end (on the tip's neutral
/// axis without a stem).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Leaf {
    pub length: f64,
    pub width: f64,
    pub thickness: f64,
    pub overlap: f64,
    pub nose: f64,
    pub stem: f64,
}

/// One solved operating state of a [`Leaf`], in its relaxed frame (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bend {
    /// Crown travel away from the pad, from the relaxed crown.
    pub travel: f64,
    /// Nondimensional load `F·L²/(E·I)`.
    pub load: f64,
    /// Tip (and stem) rotation in radians.
    pub tip_angle: f64,
    /// Tip of the neutral axis, `(x, z)`.
    pub tip: [f64; 2],
    /// Crown centre, `(x, z)`. The pad force acts through it along −Z.
    pub crown: [f64; 2],
    /// Pure-bending strain at the root, the most strained section.
    pub root_strain: f64,
    shape: elastica::Elastica,
}

impl Bend {
    /// Pad force magnitude (N) for the leaf's filament.
    pub fn force(&self, leaf: Leaf, material: &Material) -> f64 {
        self.load * leaf.rigidity(material) / (leaf.length * leaf.length)
    }

    /// The bent neutral axis at `segments + 1` equally spaced arc-length
    /// stations, as `(x, z)` in mm.
    pub fn centerline(&self, leaf: Leaf, segments: usize) -> Vec<[f64; 2]> {
        self.shape
            .centerline(segments)
            .into_iter()
            .map(|[x, w]| [x * leaf.length, -w * leaf.length])
            .collect()
    }
}

impl Leaf {
    /// Builder screen for `printed_leaf(length, width, thickness, root_overlap,
    /// nose_r [, stem])`. A zero stem is the crown on the tip's neutral axis.
    pub fn new([length, width, thickness, overlap, nose]: [f64; 5], stem: f64) -> Option<Self> {
        (dimensions([length, width, thickness, overlap, nose])
            && length / thickness >= 10.0
            && width >= thickness
            && nose >= thickness
            && nose < length
            && (stem == 0.0 || (stem >= thickness && stem <= length)))
            .then_some(Self {
                length,
                width,
                thickness,
                overlap,
                nose,
                stem,
            })
    }

    /// Whether the large-deflection equilibrium is unique over the supported
    /// travel. Load and crown travel must both rise with the tip angle.
    pub fn has_unique_equilibrium(self) -> bool {
        elastica::unique_up_to_screen(self.stem / self.length)
    }

    /// Relaxed crown height above the root axis along +Z: the pad height at
    /// first contact.
    pub fn free_height(self) -> f64 {
        self.stem + self.nose
    }

    /// Crown travel at pad height `height`. It is positive when preloaded.
    pub fn travel(self, height: f64) -> f64 {
        self.free_height() - height
    }

    /// Flexural rigidity `E·I` (N·mm²).
    pub fn rigidity(self, material: &Material) -> f64 {
        material.mechanical.youngs_modulus.value * self.width * self.thickness.powi(3) / 12.0
    }

    /// Initial (small-deflection) rate `3EI/L³` of a leaf without a stem.
    pub fn rate(self, material: &Material) -> f64 {
        3.0 * self.rigidity(material) / self.length.powi(3)
    }

    /// Linear-theory root strain at tip deflection `deflection`. The linear FEM
    /// cross-check uses it as its reference.
    pub fn strain(self, deflection: f64) -> f64 {
        1.5 * (self.thickness / self.length) * (deflection / self.length)
    }

    fn scaled(self, shape: elastica::Elastica) -> Bend {
        let l = self.length;
        Bend {
            travel: shape.travel * l,
            load: shape.load,
            tip_angle: shape.tip_angle,
            tip: [shape.tip[0] * l, -shape.tip[1] * l],
            crown: [shape.crown[0] * l, -shape.crown[1] * l],
            root_strain: shape.root_curvature * self.thickness / (2.0 * l),
            shape,
        }
    }

    /// The relaxed, unloaded leaf.
    pub fn relaxed_bend(self) -> Bend {
        self.scaled(elastica::Elastica::relaxed(self.stem / self.length))
    }

    /// The large-deflection equilibrium at pad height `height`. A pad at or
    /// above the free height leaves the leaf relaxed. It returns `None` if the
    /// travel is unreachable or the solve does not converge.
    pub fn bend(self, height: f64) -> Option<Bend> {
        elastica::at_travel(self.travel(height) / self.length, self.stem / self.length)
            .map(|shape| self.scaled(shape))
    }

    /// The largest solvable state, at [`elastica::MAX_TIP_ANGLE`].
    fn limit_bend(self) -> Option<Bend> {
        elastica::at_angle(elastica::MAX_TIP_ANGLE, self.stem / self.length)
            .map(|shape| self.scaled(shape))
    }

    /// Total state for force bookkeeping. Beyond the solvable range it is the
    /// largest solvable state. [`Self::limits`] reports that range as an error.
    pub fn state(self, height: f64) -> Bend {
        self.bend(height)
            .or_else(|| self.limit_bend())
            .unwrap_or_else(|| self.relaxed_bend())
    }

    /// Pad force (N) at pad height `height`: zero without preload, the elastica
    /// force in range, and continued at the initial rate beyond the solvable
    /// range so trial states in a statics solve stay monotone.
    pub fn force(self, material: &Material, height: f64) -> f64 {
        let travel = self.travel(height);
        if travel.is_nan() || travel <= 0.0 {
            return 0.0;
        }
        if let Some(bend) = self.bend(height) {
            return bend.force(self, material);
        }
        match self.limit_bend() {
            Some(top) => {
                top.force(self, material) + self.rate(material) * (travel - top.travel).max(0.0)
            }
            None => self.rate(material) * travel,
        }
    }

    /// A conservative local box for the flexible body at any operating height.
    /// The beam is inextensible; the terminal stem and crown rotate in XZ.
    pub(crate) fn flexible_bounds(self) -> crate::geom::BBox {
        let margin = self.nose.max(self.thickness);
        let half_width = (self.width / 2.0).max(self.nose);
        crate::geom::BBox {
            min: [-margin, -half_width, -self.length - margin],
            max: [
                self.length + self.stem + margin,
                half_width,
                self.stem + margin,
            ],
        }
    }

    /// The fixed overlap is the first child, so the relaxed builder can be
    /// substituted by its root when reconstructing the rigid member.
    pub fn relaxed(self, design: &mut Design, span: Span) -> ShapeId {
        let root = self.beam(design, -self.overlap, self.overlap, span);
        let work = self.working_span(design, &self.relaxed_bend(), span);
        design.add_shape(ShapeKind::Fuse, span, vec![root, work])
    }

    /// The flexible span, stem and crown in the state `bend`.
    pub fn working_span(self, design: &mut Design, bend: &Bend, span: Span) -> ShapeId {
        let beam = if bend.load == 0.0 {
            self.beam(design, 0.0, self.length, span)
        } else {
            let start = (self.length / 32.0).min(self.overlap / 2.0);
            let points = std::iter::once([-start, 0.0, 0.0]).chain(
                bend.centerline(self, 32)
                    .into_iter()
                    .map(|[x, z]| [x, 0.0, z]),
            );
            let bent = sweep(
                design,
                self.thickness,
                self.width,
                points,
                PointPathUp::Fixed(dir([0.0, 1.0, 0.0])),
                span,
            );
            let depth = bend.travel + 2.0 * self.thickness;
            let clip = box_at(
                design,
                [2.0 * start + self.thickness, 2.0 * self.width, 2.0 * depth],
                [-2.0 * start - self.thickness, -self.width, -depth],
                span,
            );
            design.add_shape(ShapeKind::Cut, span, vec![bent, clip])
        };
        let crown = design.add_shape(
            ShapeKind::Sphere {
                diameter: Quantity::mm(2.0 * self.nose),
            },
            span,
            vec![],
        );
        let crown = translate(design, crown, [bend.crown[0], 0.0, bend.crown[1]], span);
        let mut parts = vec![beam, crown];
        if self.stem > 0.0 {
            let axis = crate::geom_stub::datum_z(design, span);
            let stem = crate::geom_stub::cylinder(
                design,
                Quantity::mm(2.0 * self.nose),
                Quantity::mm(self.stem),
                axis,
                span,
            );
            let stem = design.add_shape(
                ShapeKind::Rotate {
                    ax: Quantity::ratio(0.0),
                    ay: Quantity::ratio(1.0),
                    az: Quantity::ratio(0.0),
                    angle: Quantity::new(bend.tip_angle, crate::units::Dimension::Angle),
                },
                span,
                vec![stem],
            );
            parts.push(translate(
                design,
                stem,
                [bend.tip[0], 0.0, bend.tip[1]],
                span,
            ));
        }
        design.add_shape(ShapeKind::Fuse, span, parts)
    }

    fn beam(self, design: &mut Design, start: f64, length: f64, span: Span) -> ShapeId {
        box_at(
            design,
            [length, self.width, self.thickness],
            [start, -self.width / 2.0, -self.thickness / 2.0],
            span,
        )
    }

    /// Operating screen at pad height `height`: positive preload, travel within
    /// [`LEAF_TRAVEL_LIMIT`], a converged equilibrium, and root strain within the
    /// filament's repeated limit for the resolved layer direction.
    /// It returns the strain and its allowance.
    pub fn limits(
        self,
        material: &Material,
        up: [f64; 3],
        height: f64,
    ) -> Result<(f64, f64), (&'static str, String)> {
        let delta = self.travel(height);
        if delta <= 0.0 {
            return Err((
                "E0834",
                format!("printed leaf has no preload at pad height {height:.6} mm"),
            ));
        }
        if delta > LEAF_TRAVEL_LIMIT * self.length {
            return Err((
                "E0848",
                format!(
                    "printed leaf deflection {delta:.6} mm exceeds {LEAF_TRAVEL_LIMIT} times its span"
                ),
            ));
        }
        let Some(bend) = self.bend(height) else {
            return Err((
                "E0851",
                format!(
                    "printed leaf has no converged large-deflection equilibrium at {delta:.6} mm travel"
                ),
            ));
        };
        let strain = bend.root_strain;
        let across = up[0].abs() > 1e-6;
        let layers = if across { "across" } else { "along" };
        let Some(allow) = material.snap_strain(true, across).map(|q| q.value) else {
            return Err((
                "E0835",
                format!(
                    "printed leaf material `{}` has no tabulated repeated strain limit {layers} layers",
                    material.ident
                ),
            ));
        };
        if !(strain.is_finite() && strain <= allow) {
            return Err(("E0835", format!("printed leaf root strain {strain:.6} exceeds the repeated limit {allow:.6} {layers} layers")));
        }
        Ok((strain, allow))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coil {
    pub diameter: f64,
    pub width: f64,
    pub thickness: f64,
    pub free: f64,
    pub turns: f64,
    pub material: &'static Material,
    pub print_up: [f64; 3],
}

impl Coil {
    pub fn new(
        [diameter, width, thickness, free, turns]: [f64; 5],
        material: &'static Material,
        print_up: [f64; 3],
    ) -> Option<Self> {
        let print_up = crate::process::normalize_up(print_up)?;
        let coil = Self {
            diameter,
            width,
            thickness,
            free,
            turns,
            material,
            print_up,
        };
        (dimensions([diameter, width, thickness, free, turns])
            && material.mechanical.fdm_filament
            && (2.0..=32.0).contains(&turns)
            && (1.0..=10.0).contains(&(width / thickness))
            && diameter / width >= 6.0
            && free / diameter <= 2.0
            && (free - 2.0 * thickness) / (turns * PI * diameter) <= 0.1
            && free > coil.solid_length() + turns * 0.1 * thickness
            && coil.rate().is_finite()
            && coil.rate() > 0.0)
            .then_some(coil)
    }

    pub fn solid_length(self) -> f64 {
        (self.turns + 2.0) * self.thickness
    }

    pub fn min_length(self, fdm: FdmSettings) -> f64 {
        self.solid_length() + self.turns * fdm.layer_height.value.max(0.1 * self.thickness)
    }

    pub fn shear_modulus(self) -> f64 {
        let m = self.material.mechanical;
        m.youngs_modulus.value / (2.0 * (1.0 + m.poisson_ratio.value))
    }

    pub fn torsion_constant(self) -> f64 {
        let [_, beta] = rectangular_coefficients(self.width / self.thickness);
        beta * self.width * self.thickness.powi(3)
    }

    pub fn rate(self) -> f64 {
        4.0 * self.shear_modulus() * self.torsion_constant()
            / (PI * self.diameter.powi(3) * self.turns)
    }

    pub fn force(self, length: f64) -> f64 {
        self.rate() * (self.free - length)
    }

    pub fn shear(self, length: f64) -> f64 {
        let [alpha, _] = rectangular_coefficients(self.width / self.thickness);
        (1.0 + 2.0 * self.width / self.diameter) * self.force(length) * self.diameter
            / (2.0 * alpha * self.width * self.thickness.powi(2))
    }

    pub fn radius(self, length: f64) -> f64 {
        let free_pitch = (self.free - 2.0 * self.thickness) / self.turns;
        let pitch = (length - 2.0 * self.thickness) / self.turns;
        ((PI * self.diameter).powi(2) + free_pitch.powi(2) - pitch.powi(2)).sqrt() / TAU
    }

    pub fn limits(
        self,
        fdm: FdmSettings,
        length: f64,
    ) -> Result<(f64, f64), (&'static str, String)> {
        let min = self.min_length(fdm);
        if length < min {
            return Err((
                "E0833",
                format!("printed coil length {length:.6} mm is below {min:.6} mm"),
            ));
        }
        if length >= self.free {
            return Err((
                "E0834",
                format!("printed coil has no preload at {length:.6} mm"),
            ));
        }
        let tau = self.shear(length);
        let strain = tau / (2.0 * self.shear_modulus());
        let Some(allow) = self.material.snap_strain(true, true).map(|q| q.value) else {
            return Err((
                "E0835",
                format!(
                    "printed coil material `{}` has no tabulated repeated strain limit across layers",
                    self.material.ident
                ),
            ));
        };
        // For S = tau * (u vᵀ + v uᵀ), u is the helix tangent and v
        // is any perpendicular section direction. Bound |n·u| over one
        // turn, then maximize |n·S n| and |(I - nnᵀ) S n|.
        let [x, y, z] = self.print_up;
        let max_slope = (self.free - 2.0 * self.thickness) / (self.turns * PI * self.diameter);
        let a = (x.hypot(y) + z.abs() * max_slope).min(std::f64::consts::FRAC_1_SQRT_2);
        let normal = 2.0 * tau * a * (1.0 - a * a).sqrt();
        let m = self.material.mechanical;
        if !(strain.is_finite()
            && strain <= allow
            && normal <= m.tensile_strength_z.value
            && tau <= m.interlayer_shear_strength.value)
        {
            return Err(("E0835", format!("printed coil strain {strain:.6} (limit {allow:.6}), interlayer normal {normal:.6} MPa (limit {:.6}) or shear {tau:.6} MPa (limit {:.6}) exceeds its limit", m.tensile_strength_z.value, m.interlayer_shear_strength.value)));
        }
        Ok((strain, allow))
    }

    pub fn geometry(self, design: &mut Design, length: f64, span: Span) -> ShapeId {
        let radius = self.radius(length);
        let turns = self.turns + 2.0;
        let end = self.thickness + 0.002 * self.thickness + 0.0001;
        let active_pitch = (length - 2.0 * end) / self.turns;
        // Smooth the pitch transitions symmetrically around the end of each
        // inactive turn. This keeps the centerline tangent continuous.
        let z = |turn: f64| {
            let ramp = |center: f64| {
                let u = (turn - center + 0.125).max(0.0);
                if u < 0.25 {
                    2.0 * u * u
                } else {
                    u - 0.125
                }
            };
            end * turn + (active_pitch - end) * (ramp(1.0) - ramp(turns - 1.0))
        };
        let segments = (turns * 32.0).ceil() as u32;
        let angles = (0..=segments + 2).map(|i| turns * (f64::from(i) - 1.0) / f64::from(segments));
        let points = angles.clone().map(|turn| {
            let (s, c) = (TAU * turn).sin_cos();
            [radius * c, radius * s, z(turn)]
        });
        let ups = angles
            .map(|turn| {
                let (s, c) = (TAU * turn).sin_cos();
                dir([c, s, 0.0])
            })
            .collect();
        let wire = sweep(
            design,
            self.thickness,
            self.width,
            points,
            PointPathUp::PerPoint(ups),
            span,
        );
        let reach = radius + self.width + self.thickness;
        let slab = 2.0 * self.thickness + end;
        let bottom = box_at(
            design,
            [2.0 * reach, 2.0 * reach, slab],
            [-reach, -reach, -slab],
            span,
        );
        let top = box_at(
            design,
            [2.0 * reach, 2.0 * reach, slab],
            [-reach, -reach, length],
            span,
        );
        let cut = design.add_shape(ShapeKind::Cut, span, vec![wire, bottom]);
        design.add_shape(ShapeKind::Cut, span, vec![cut, top])
    }
}

/// USAF Stress Analysis Manual, §1.5.2.1.2, Table 1-14.
fn rectangular_coefficients(ratio: f64) -> [f64; 2] {
    const TABLE: [(f64, [f64; 2]); 10] = [
        (1.00, [0.208, 0.141]),
        (1.50, [0.231, 0.196]),
        (1.75, [0.239, 0.214]),
        (2.00, [0.246, 0.229]),
        (2.50, [0.258, 0.249]),
        (3.00, [0.267, 0.263]),
        (4.00, [0.282, 0.281]),
        (6.00, [0.299, 0.299]),
        (8.00, [0.307, 0.307]),
        (10.0, [0.313, 0.313]),
    ];
    for ((a, lo), (b, hi)) in TABLE.into_iter().zip(TABLE.into_iter().skip(1)) {
        if ratio <= b {
            let u = ((ratio - a) / (b - a)).max(0.0);
            return std::array::from_fn(|i| lo[i] + u * (hi[i] - lo[i]));
        }
    }
    [0.313, 0.313]
}

pub fn printable_wall() -> f64 {
    BuiltinProcess::Fdm
        .min_wall()
        .map_or(f64::INFINITY, |q| q.value)
}

/// Trace the feature through only rigid authoring operations. The returned
/// transform maps its builder frame to the coordinates of the placed operand.
pub(crate) fn trace(design: &Design, placed: ShapeId) -> Option<(ShapeId, Leaf, Transform)> {
    let mut shape = placed;
    let mut tf = Transform::IDENTITY;
    for _ in 0..=design.shapes.len() {
        if let Some(leaf) = design.printed_leaves.get(&shape) {
            return Some((shape, *leaf, tf));
        }
        let node = design.shapes.get(shape.0)?;
        let step = match node.kind {
            ShapeKind::Translate { dx, dy, dz } => {
                Transform::translation(dx.value, dy.value, dz.value)
            }
            ShapeKind::Rotate {
                ax, ay, az, angle, ..
            } => Transform::rotation(ax.value, ay.value, az.value, angle.value)?,
            _ => return None,
        };
        tf = tf.compose(&step);
        shape = *node.inputs.first()?;
    }
    None
}

pub(crate) fn has_material(design: &Design, host: ShapeId, placed: ShapeId) -> bool {
    !material_path(design, host, placed).is_empty()
}

/// How the material of `placed` gets into `host`: the nodes from `placed` up to `host`, each an
/// input of the next. Empty when it does not.
pub(crate) fn material_path(design: &Design, host: ShapeId, placed: ShapeId) -> Vec<ShapeId> {
    use ShapeKind as K;
    // Every node met, with the one it is an input of (the host itself with itself).
    let mut above = std::collections::BTreeMap::new();
    let mut todo = vec![(host, host)];
    while let Some((id, from)) = todo.pop() {
        if above.contains_key(&id) {
            continue;
        }
        above.insert(id, from);
        if id == placed {
            let mut path = vec![placed];
            let mut at = placed;
            while at != host {
                at = above[&at];
                path.push(at);
            }
            return path;
        }
        let Some(node) = design.shapes.get(id.0) else {
            continue;
        };
        let mut todo = |inputs: &[ShapeId]| todo.extend(inputs.iter().map(|&i| (i, id)));
        match node.kind {
            K::Fuse | K::Union | K::Intersect => todo(&node.inputs),
            K::Cut
            | K::CutOpt
            | K::Translate { .. }
            | K::Rotate { .. }
            | K::Fillet { .. }
            | K::Chamfer { .. }
            | K::FilletIn { .. }
            | K::ChamferIn { .. }
            | K::FilletEdges { .. }
            | K::ChamferEdges { .. }
            | K::Shell { .. } => todo(&node.inputs[..node.inputs.len().min(1)]),
            _ => {}
        }
    }
    Vec::new()
}

fn dimensions<const N: usize>(values: [f64; N]) -> bool {
    values.into_iter().all(|v| (1e-4..=1e5).contains(&v))
}

fn dir([x, y, z]: [f64; 3]) -> (Quantity, Quantity, Quantity) {
    (Quantity::ratio(x), Quantity::ratio(y), Quantity::ratio(z))
}

fn sweep(
    design: &mut Design,
    w: f64,
    h: f64,
    points: impl Iterator<Item = [f64; 3]>,
    up: PointPathUp,
    span: Span,
) -> ShapeId {
    let profile = design.add_profile(Profile::Rect {
        w: Quantity::mm(w),
        h: Quantity::mm(h),
    });
    let path = design.add_path(Path::Points {
        points: points
            .map(|[x, y, z]| (Quantity::mm(x), Quantity::mm(y), Quantity::mm(z)))
            .collect(),
        closed: false,
        up,
    });
    design.add_shape(ShapeKind::Sweep { profile, path }, span, vec![])
}

pub(super) fn box_at(
    design: &mut Design,
    [x, y, z]: [f64; 3],
    at: [f64; 3],
    span: Span,
) -> ShapeId {
    let shape = design.add_shape(
        ShapeKind::Box {
            dx: Quantity::mm(x),
            dy: Quantity::mm(y),
            dz: Quantity::mm(z),
        },
        span,
        vec![],
    );
    translate(design, shape, at, span)
}

pub(super) fn translate(
    design: &mut Design,
    shape: ShapeId,
    [x, y, z]: [f64; 3],
    span: Span,
) -> ShapeId {
    design.add_shape(
        ShapeKind::Translate {
            dx: Quantity::mm(x),
            dy: Quantity::mm(y),
            dz: Quantity::mm(z),
        },
        span,
        vec![shape],
    )
}

pub(crate) fn join_section(
    backend: &mut impl crate::geom::GeometryBackend,
    a: crate::geom::Handle,
    b: crate::geom::Handle,
) -> crate::geom::GeometryResult<(crate::geom::Handle, f64)> {
    let joined = backend.fuse(a, b)?;
    let shared =
        (backend.surface_area(a)? + backend.surface_area(b)? - backend.surface_area(joined)?) / 2.0;
    Ok((joined, shared))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::material::material_by_ident;

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() <= 5e-7, "{actual} != {expected}");
    }

    #[test]
    fn cantilever_and_rectangular_torsion_goldens() {
        let petg = material_by_ident("petg").unwrap();
        let leaf = Leaf::new([30.0, 8.0, 1.0, 4.0, 1.5], 0.0).unwrap();
        close(leaf.rate(petg), 0.111_111);
        close(leaf.strain(1.0), 0.001_666_67);
        // 1.7% of span: the elastica stays within 0.03% of the linear law.
        let force = leaf.force(petg, leaf.nose - 0.5);
        assert!(
            force > 0.055_555_5 && force < 0.055_555_6 * 1.0003,
            "{force}"
        );
        let bend = leaf.bend(leaf.nose - 0.5).unwrap();
        assert!((bend.root_strain / leaf.strain(0.5) - 1.0).abs() < 3e-4);
        assert_eq!(leaf.force(petg, leaf.nose + 0.1), 0.0);

        let pla = material_by_ident("pla").unwrap();
        let coil = Coil::new([20.0, 3.0, 1.0, 14.0, 5.0], pla, [0.0, 0.0, 1.0]).unwrap();
        close(coil.torsion_constant(), 0.789);
        close(coil.rate(), 0.020_313_3);
        close(coil.force(12.0), 0.040_626_6);
        close(coil.shear(12.0), 0.659_359);
        close(coil.shear(12.0) / coil.shear_modulus(), 0.000_815_207);
    }

    #[test]
    fn a_material_without_a_strain_limit_says_so_instead_of_limit_zero() {
        let alu = material_by_ident("aluminium_6061").unwrap();
        let leaf = Leaf::new([30.0, 8.0, 1.0, 4.0, 1.5], 0.0).unwrap();
        let Err((code, message)) = leaf.limits(alu, [0.0, 0.0, 1.0], leaf.nose - 0.5) else {
            panic!("a material without a repeated strain limit is rejected");
        };
        assert_eq!(code, "E0835");
        assert!(
            message
                .contains("`aluminium_6061` has no tabulated repeated strain limit along layers")
                && !message.contains("0.000000"),
            "{message}"
        );
    }

    /// The Hochhaus-Verschalung leaf: PLA, 45 mm span, 6 × 1.5 mm section,
    /// Ø6 crown on a 21 mm stem, 1.0 … 10.28 mm crown travel. The reference
    /// values come from an independent Python solve of the same elastica, which
    /// integrates over `q = √(sin ψ_L − sin ψ)` with 128 panels. Linear theory
    /// gives 0.122222 … 1.256444 N and root strain 1.11e-3 … 1.142e-2.
    #[test]
    fn verschalung_leaf_with_and_without_its_stem() {
        let pla = material_by_ident("pla").unwrap();
        let near = |a: f64, b: f64| {
            assert!((a - b).abs() <= 1e-8 * b.abs(), "{a} != {b}");
        };
        let bare = Leaf::new([45.0, 6.0, 1.5, 10.0, 3.0], 0.0).unwrap();
        let pin = Leaf::new([45.0, 6.0, 1.5, 10.0, 3.0], 21.0).unwrap();
        assert!(bare.has_unique_equilibrium() && pin.has_unique_equilibrium());
        close(bare.rate(pla) * 10.28, 1.256_444);
        for (leaf, travel, force, strain, angle_deg, crown_x) in [
            (
                bare,
                1.0,
                0.122_284_339,
                1.111_346_368e-3,
                1.910_051,
                44.986_664,
            ),
            (
                bare,
                10.28,
                1.328_256_176,
                1.168_995_922e-2,
                19.847_286,
                43.564_863,
            ),
            (
                pin,
                1.0,
                0.118_122_268,
                1.090_161_762e-3,
                1.902_240,
                45.684_026,
            ),
            (
                pin,
                10.28,
                0.950_219_406,
                9.714_067_257e-3,
                18.775_761,
                50.603_716,
            ),
        ] {
            let height = leaf.free_height() - travel;
            let bend = leaf.bend(height).unwrap();
            near(bend.force(leaf, pla), force);
            near(bend.root_strain, strain);
            assert!((bend.tip_angle.to_degrees() - angle_deg).abs() < 1e-6);
            assert!((bend.crown[0] - crown_x).abs() < 1e-6);
            close(bend.crown[1], leaf.stem - travel);
            let (strain_ok, allow) = leaf.limits(pla, [0.0, 0.0, 1.0], height).unwrap();
            close(strain_ok, bend.root_strain);
            close(allow, 0.6 * 0.7 * 0.029);
        }
        // 13.6 mm is 30.2% of the span: outside the supported travel.
        let (code, _) = pin
            .limits(pla, [0.0, 0.0, 1.0], pin.free_height() - 13.6)
            .unwrap_err();
        assert_eq!(code, "E0848");
        // The bare leaf at 13.5 mm (30% of span) is within the travel limit but
        // exceeds PLA's repeated strain (about 1.56% > 1.218%).
        let (code, _) = bare
            .limits(pla, [0.0, 0.0, 1.0], bare.free_height() - 13.5)
            .unwrap_err();
        assert_eq!(code, "E0835");
    }

    #[test]
    fn the_stem_and_travel_domain_is_screened() {
        assert!(Leaf::new([45.0, 6.0, 1.5, 10.0, 3.0], 1.0).is_none());
        assert!(Leaf::new([45.0, 6.0, 1.5, 10.0, 3.0], 45.1).is_none());
        assert!(Leaf::new([45.0, 6.0, 1.5, 10.0, 3.0], f64::NAN).is_none());
        assert!(Leaf::new([45.0, 6.0, 1.5, 10.0, 3.0], 45.0).is_some());
        let pla = material_by_ident("pla").unwrap();
        let leaf = Leaf::new([45.0, 6.0, 1.5, 10.0, 3.0], 21.0).unwrap();
        // A statics trial point beyond the solvable range stays finite and monotone.
        let far = leaf.force(pla, leaf.free_height() - 60.0);
        let farther = leaf.force(pla, leaf.free_height() - 70.0);
        assert!(far.is_finite() && farther > far);
        assert!(leaf.bend(leaf.free_height() - 60.0).is_none());
    }
}
