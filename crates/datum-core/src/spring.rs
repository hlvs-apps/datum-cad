//! Kernel-free spring specifications, applications and round-wire compression law.
//!
//! A [`SpringSite`] is a force element between located interfaces. It has no
//! connector edge of its own. A flexure shares its site with one mechanism joint.
//! All lengths are in mm, forces in N and stresses in MPa.

pub mod wire_ends;

use std::f64::consts::PI;
use std::fmt;
use std::sync::OnceLock;

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::{Diagnostic, Label};
use crate::ir::{Design, ShapeId};
use crate::material::{WireMaterialId, WireStock};
use crate::span::Span;
use crate::units::{Dimension, Quantity};

pub mod elastica;
pub mod flexure;
pub mod printed;
pub mod seal;
pub mod strip;

/// Stable index into [`crate::ir::Design::springs`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct SpringId(pub usize);

/// Stable index into [`crate::ir::Design::spring_sites`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct SpringSiteId(pub usize);

/// A located interface and the source span where the spring binds it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PartFrame {
    /// Index into [`crate::ir::Design::interfaces`].
    pub interface: usize,
    /// The interface operand in the site or guide call.
    pub span: Span,
}

/// A spring's first end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpringEnd {
    /// A located bearing interface.
    Located(PartFrame),
}

/// The round wire of a coil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wire {
    /// Nominal wire diameter.
    pub d: f64,
    /// Mean coil diameter in the relaxed state.
    pub mean_d: f64,
    /// Explicit stock selection.
    pub material: WireMaterialId,
}

/// A guide's bearing surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GuideKind {
    /// An external cylinder through the coil's inside diameter.
    Rod,
    /// An internal cylinder surrounding the coil's outside diameter.
    Bore,
}

/// A declared guide. Coverage and fit refer to the finished geometry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringGuide {
    /// The bearing surface to measure.
    pub kind: GuideKind,
    /// Located cylindrical guide claim.
    pub frame: PartFrame,
    /// Maximum allowed radial play.
    pub max_play: f64,
}

/// Immutable relaxed specification shared by any number of applications.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringSpec {
    /// Numeric payload and stock identity, independent of source spans.
    pub kind: SpringKind,
    /// Builder call.
    pub span: Span,
}

/// Supported spring laws and relaxed dimensions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpringKind {
    /// Cold-coiled, right-hand round wire with closed and ground ends.
    Compression(Compression),
    Extension(wire_ends::Extension),
    Torsion(wire_ends::Torsion),
    Strip(strip::StripSpring),
    Ring(seal::Ring),
    Leaf(printed::Leaf),
    PrintedCoil(printed::Coil),
    Flexure(flexure::Hinge),
}

/// Kind information retained by inferred spring values in the type checker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpringFamily {
    Compression,
    Extension,
    Torsion,
    Strip,
    Ring,
    PrintedCoil,
    Flexure,
}

impl SpringFamily {
    pub(crate) fn has_property(self, field: &str) -> bool {
        match self {
            Self::Compression | Self::PrintedCoil => matches!(
                field,
                "free_length"
                    | "solid_length"
                    | "min_length"
                    | "outer_d"
                    | "inner_d"
                    | "rate"
                    | "active_coils"
            ),
            Self::Extension => matches!(
                field,
                "free_length" | "outer_d" | "inner_d" | "rate" | "active_coils" | "initial_tension"
            ),
            Self::Torsion => matches!(
                field,
                "outer_d" | "inner_d" | "angular_rate" | "active_coils"
            ),
            Self::Strip => matches!(
                field,
                "free_length" | "solid_length" | "min_length" | "outer_d" | "inner_d" | "rate"
            ),
            Self::Flexure => matches!(field, "free_length" | "angular_rate"),
            Self::Ring => matches!(field, "inner_d" | "cord"),
        }
    }
}

impl SpringKind {
    /// Read a relaxed, kind-specific property in its canonical dimension.
    pub fn property(self, field: &str) -> Option<Quantity> {
        let value = match self {
            Self::Strip(spring) => return spring.property(field),
            Self::Ring(ring) => match field {
                "inner_d" => ring.inner_d(),
                "cord" => ring.cord(),
                _ => return None,
            },
            Self::Extension(spring) => match field {
                "free_length" => spring.free_length(),
                "outer_d" => spring.outer_d(),
                "inner_d" => spring.inner_d(),
                "rate" => spring.rate(),
                "active_coils" => spring.active_coils(),
                "initial_tension" => spring.initial_tension(),
                _ => return None,
            },
            Self::Torsion(spring) => match field {
                "outer_d" => spring.outer_d(),
                "inner_d" => spring.inner_d(),
                "angular_rate" => spring.angular_rate(),
                "active_coils" => spring.active_coils(),
                _ => return None,
            },
            Self::Leaf(_) => return None,
            Self::Flexure(hinge) => match field {
                "free_length" => hinge.length,
                "angular_rate" => hinge.rate(),
                _ => return None,
            },
            Self::PrintedCoil(coil) => match field {
                "free_length" => coil.free,
                "solid_length" => coil.solid_length(),
                // The DEFAULT process on purpose: a field is read while `main` runs,
                // before the design-level FDM settings the application check uses are
                // final (`configure` never runs `main`). LANGUAGE.md documents it.
                "min_length" => coil.min_length(crate::process::FdmSettings::defaults()),
                "inner_d" => coil.diameter - coil.width,
                "outer_d" => coil.diameter + coil.width,
                "rate" => coil.rate(),
                "active_coils" => coil.turns,
                _ => return None,
            },
            Self::Compression(spring) => match field {
                "free_length" => spring.free_length(),
                "solid_length" => spring.solid_length(),
                "min_length" => spring.min_length(),
                "outer_d" => spring.outer_d(),
                "inner_d" => spring.inner_d(),
                "rate" => spring.rate(),
                "active_coils" => spring.active_coils(),
                _ => return None,
            },
        };
        Some(Quantity::new(value, property_dimension(field)?))
    }
}

/// Dimension of a spring property supported by the surface language.
pub(crate) fn property_dimension(field: &str) -> Option<Dimension> {
    Some(match field {
        "free_length" | "solid_length" | "min_length" | "outer_d" | "inner_d" | "cord" => {
            Dimension::Length
        }
        "rate" => Dimension::Stiffness,
        "initial_tension" => Dimension::Force,
        "angular_rate" => Dimension::RotationalStiffness,
        "active_coils" => Dimension::Count,
        _ => return None,
    })
}

/// One physical spring application, scoped by its bindings in each deliverable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringSite {
    /// The relaxed specification.
    pub spring: SpringId,
    /// First end, whose +Z points toward the other end for axial springs.
    pub a: SpringEnd,
    /// Second end, whose +Z points into its own bearing material.
    pub b: PartFrame,
    /// How the spring is supported.
    pub mount: SpringMount,
    /// The application call.
    pub span: Span,
}

/// Supported mount forms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpringMount {
    /// Two axial seats and an optional guide.
    Axial {
        /// The guide claim in the same deliverable as both seats.
        guide: Option<SpringGuide>,
    },
    /// A torsion coil and its two leg slots on an existing pivot.
    Pivot {
        legs: [PartFrame; 2],
        wind_at_zero: f64,
        guide: Option<SpringGuide>,
    },
    /// Geometry-only O-ring in a rectangular face gland.
    Gland(seal::Gland),
    /// A cantilever fused into the member that owns its first frame.
    Leaf,
    /// A living hinge and its own mechanism joint.
    Flexure { joint: usize },
}

impl SpringMount {
    pub(crate) fn guide(self) -> Option<SpringGuide> {
        match self {
            Self::Axial { guide } | Self::Pivot { guide, .. } => guide,
            Self::Gland(_) | Self::Leaf | Self::Flexure { .. } => None,
        }
    }
}

/// A rejected relaxed compression specification.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CompressionError {
    /// Invalid or unrepresentable wire/coil dimensions or turn count.
    Dimensions,
    /// Wire diameter has no applicable stock guarantee.
    Stock,
    /// Free length does not exceed the working minimum.
    FreeLength {
        /// Computed working minimum.
        minimum: f64,
    },
    /// The theoretical nominal solid stress exceeds the cold-coiled limit.
    SolidStress {
        /// Nominal solid stress, MPa.
        stress: f64,
        /// Screening limit, MPa.
        limit: f64,
    },
}

impl fmt::Display for CompressionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dimensions => f.write_str("require finite positive lengths, wire diameter at most 20 mm, at least two active turns and spring index D/d in 4..20 (inclusive)"),
            Self::Stock => f.write_str("wire diameter is outside the tabulated stock range"),
            Self::FreeLength { minimum } => write!(f, "free length must exceed the working minimum {minimum:.6} mm"),
            Self::SolidStress { stress, limit } => write!(f, "nominal solid stress {stress:.6} MPa exceeds the cold-coiled limit {limit:.6} MPa"),
        }
    }
}

/// The validated EN 13906-1 round-wire compression model and datum's operating
/// screens. Derived quantities are computed once from the relaxed specification.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Compression {
    wire: Wire,
    stock: WireStock,
    free: f64,
    active: f64,
    rate: f64,
    solid: f64,
    gap_allowance: f64,
    buckling_radicand: f64,
    solid_growth: f64,
}

/// Lateral alignment, bearing slab and operating preload distance in mm.
pub const SEAT_LINEAR_TOLERANCE: f64 = 0.025;
/// Maximum angle between same-direction seat axes, in radians (0.1°).
pub const SEAT_ANGLE_TOLERANCE: f64 = PI / 1800.0;
/// Multiplier on operating deflection for the unguided buckling screen.
pub const BUCKLING_MARGIN: f64 = 1.1;

impl Compression {
    /// Construct and screen a relaxed spring, including its nominal solid stress.
    /// Operating lengths, bearings and guide credit are checked per application.
    pub fn new(wire: Wire, free: f64, active: f64) -> Result<Self, CompressionError> {
        let Wire {
            d,
            mean_d,
            material,
        } = wire;
        let index = mean_d / d;
        if ![d, mean_d, free, active].into_iter().all(f64::is_finite)
            || d <= 0.0
            || d > 20.0
            || free <= 0.0
            || active < 2.0
            || !(4.0..=20.0).contains(&index)
        {
            return Err(CompressionError::Dimensions);
        }
        let material = material.material();
        let stock = material.stock(d).ok_or(CompressionError::Stock)?;
        let solid = (active + 2.0) * stock.diameter_max;
        let gap_allowance = active * (0.0015 * mean_d.powi(2) / d + 0.1 * d);
        let minimum = solid + gap_allowance;
        let rate = material.shear_modulus * d.powi(4) / (8.0 * mean_d.powi(3) * active);
        if !minimum.is_finite() || !rate.is_finite() || rate <= 0.0 {
            return Err(CompressionError::Dimensions);
        }
        if free <= minimum {
            return Err(CompressionError::FreeLength { minimum });
        }
        let solid_deflection = free - solid;
        let solid_stress = nominal_stress(wire, rate * solid_deflection);
        let solid_limit = 0.56 * stock.tensile_min;
        if !solid_stress.is_finite() || solid_stress > solid_limit {
            return Err(CompressionError::SolidStress {
                stress: solid_stress,
                limit: solid_limit,
            });
        }
        let g = material.shear_modulus / material.youngs_modulus;
        // Seat coefficient 1 for the two flat bearing ends.
        let buckling_radicand = 1.0 - (1.0 - g) / (0.5 + g) * (PI * mean_d / free).powi(2);
        let pitch_step = solid_deflection / active;
        let solid_growth = 0.1 * pitch_step * (pitch_step + 1.2 * d) / mean_d;
        if !buckling_radicand.is_finite() || !solid_growth.is_finite() {
            return Err(CompressionError::Dimensions);
        }
        Ok(Self {
            wire,
            stock,
            free,
            active,
            rate,
            solid,
            gap_allowance,
            buckling_radicand,
            solid_growth,
        })
    }

    /// Nominal wire and mean coil diameters, and stock identity.
    pub fn wire(self) -> Wire {
        self.wire
    }
    /// Minimum tensile strength and actual wire diameter limits.
    pub fn stock(self) -> WireStock {
        self.stock
    }
    /// Relaxed body length L0.
    pub fn free_length(self) -> f64 {
        self.free
    }
    /// Fractional active turn count n. Total turns are n + 2.
    pub fn active_coils(self) -> f64 {
        self.active
    }
    /// Theoretical solid length Lc at maximum wire diameter.
    pub fn solid_length(self) -> f64 {
        self.solid
    }
    /// Static gap allowance Sa above the solid length.
    pub fn gap_allowance(self) -> f64 {
        self.gap_allowance
    }
    /// Minimum working length Lmin, including the static gap allowance.
    pub fn min_length(self) -> f64 {
        self.solid + self.gap_allowance
    }
    /// Longest operating length with the required preload distance.
    pub fn max_operating_length(self) -> f64 {
        self.free - SEAT_LINEAR_TOLERANCE
    }
    /// Nominal relaxed outside diameter.
    pub fn outer_d(self) -> f64 {
        self.wire.mean_d + self.wire.d
    }
    /// Nominal relaxed inside diameter.
    pub fn inner_d(self) -> f64 {
        self.wire.mean_d - self.wire.d
    }
    /// Rate k in N/mm.
    pub fn rate(self) -> f64 {
        self.rate
    }
    /// Force at a length between the solid and free lengths.
    pub fn force(self, length: f64) -> f64 {
        self.rate * (self.free - length)
    }
    /// Nominal shear stress at a length between the solid and free lengths.
    pub fn nominal_stress(self, length: f64) -> f64 {
        nominal_stress(self.wire, self.force(length))
    }
    /// Corrected shear stress at a length between the solid and free lengths.
    pub fn corrected_stress(self, length: f64) -> f64 {
        let w = self.wire.mean_d / self.wire.d;
        (w + 0.5) / (w - 0.75) * self.nominal_stress(length)
    }
    /// Conservative corrected operating stress limit, MPa.
    pub fn operating_stress_limit(self) -> f64 {
        self.wire.material.material().operating_stress_ratio * self.stock.tensile_min
    }
    /// Radicand of the flat-seat buckling equation.
    pub fn buckling_radicand(self) -> f64 {
        self.buckling_radicand
    }
    /// Critical unguided deflection (mm), or `None` when there is no real root.
    pub fn critical_deflection(self) -> Option<f64> {
        if self.buckling_radicand < 0.0 {
            return None;
        }
        let m = self.wire.material.material();
        let g = m.shear_modulus / m.youngs_modulus;
        // Rationalize 1 - sqrt(b) to avoid cancellation for slender coils.
        let slenderness = PI * self.wire.mean_d / self.free;
        Some(
            (PI * self.wire.mean_d) * slenderness
                / (2.0 * (0.5 + g) * (1.0 + self.buckling_radicand.sqrt())),
        )
    }
    /// Solid-state growth of the mean and outside diameter, mm.
    pub fn solid_diameter_growth(self) -> f64 {
        self.solid_growth
    }
    /// Interpolated mean diameter for pose geometry between Lc and L0.
    pub fn loaded_mean_d(self, length: f64) -> f64 {
        self.wire.mean_d + self.solid_growth * ((self.free - length) / (self.free - self.solid))
    }
    /// Inside-diameter interval over compression from free to solid, with stock tolerance.
    pub fn inner_d_bounds(self) -> [f64; 2] {
        [
            self.wire.mean_d - self.stock.diameter_max,
            self.wire.mean_d + self.solid_growth - self.stock.diameter_min,
        ]
    }
    /// Outside-diameter interval over compression from free to solid, with stock tolerance.
    pub fn outer_d_bounds(self) -> [f64; 2] {
        [
            self.wire.mean_d + self.stock.diameter_min,
            self.wire.mean_d + self.solid_growth + self.stock.diameter_max,
        ]
    }
    /// Greatest declared radial play eligible for guided buckling credit.
    pub fn guided_play_limit(self) -> f64 {
        self.wire.d / 2.0
    }
}

fn nominal_stress(wire: Wire, force: f64) -> f64 {
    8.0 * force * wire.mean_d / (PI * wire.d.powi(3))
}

/// Axial projection, lateral displacement and relative tilt of two world seat frames.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxialGap {
    /// Signed length along A's +Z, in mm.
    pub length: f64,
    /// Perpendicular offset, in mm.
    pub lateral: f64,
    /// Angle between both +Z axes, in radians.
    pub tilt: f64,
}

impl AxialGap {
    /// Compute the gap at the supplied pose, ignoring spin about the seat axis.
    pub fn between(a: Transform, b: Transform) -> Self {
        let u = a.z_axis();
        let v = b.z_axis();
        let [ax, ay, az] = a.trans;
        let [bx, by, bz] = b.trans;
        let (x, y, z) = (bx - ax, by - ay, bz - az);
        let [ux, uy, uz] = u;
        let [vx, vy, vz] = v;
        let length = x * ux + y * uy + z * uz;
        let lateral = (x - length * ux)
            .hypot(y - length * uy)
            .hypot(z - length * uz);
        let cross = (uy * vz - uz * vy)
            .hypot(uz * vx - ux * vz)
            .hypot(ux * vy - uy * vx);
        let tilt = cross.atan2(ux * vx + uy * vy + uz * vz);
        Self {
            length,
            lateral,
            tilt,
        }
    }

    /// Whether the gap is positive and the seat axes meet the model tolerances.
    pub fn is_aligned(self) -> bool {
        self.length.is_finite()
            && self.length > 0.0
            && self.lateral <= SEAT_LINEAR_TOLERANCE
            && self.tilt <= SEAT_ANGLE_TOLERANCE
    }
}

/// The two seat members and optional guide member in one deliverable graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SpringMembers {
    /// A's member index in [`AssemblyGraph::parts`].
    pub a: usize,
    /// B's member index in [`AssemblyGraph::parts`].
    pub b: usize,
    /// Guide member index, if declared.
    pub guide: Option<usize>,
}

/// Membership and nominal frame resolution for spring sites in one emit.
/// Construct from [`crate::assembly::build_graph_for`], or from the graph of
/// a [`Design::scoped_to`] copy. Site and interface IDs remain global.
pub struct SpringBindings<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    owners: Vec<Owner>,
    clusters: OnceLock<Vec<usize>>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Owner {
    Missing,
    Member(usize),
    Ambiguous,
}

impl<'a> SpringBindings<'a> {
    /// Index the members that can own each seat. Like the connector graph this
    /// walks construction history, but shared descendants have ambiguous owners.
    pub fn new(design: &'a Design, graph: &'a AssemblyGraph) -> Self {
        let mut owners = vec![Owner::Missing; design.shapes.len()];
        for member in &graph.parts {
            let owner = Owner::Member(member.index);
            let mut work = vec![member.shape];
            while let Some(shape) = work.pop() {
                let Some(slot) = owners.get_mut(shape.0) else {
                    continue;
                };
                *slot = match *slot {
                    Owner::Missing => owner,
                    Owner::Member(_) if *slot != owner => Owner::Ambiguous,
                    _ => continue,
                };
                if let Some(node) = design.shapes.get(shape.0) {
                    work.extend(node.inputs.iter().copied());
                }
            }
        }
        Self {
            design,
            graph,
            owners,
            clusters: Default::default(),
        }
    }

    /// Resolve a site in this graph. `Ok(None)` means at least one of its seats
    /// is absent. Across all emitted roots a site must resolve at least once.
    /// A root containing both seats must also contain an unambiguous applicable guide.
    pub fn resolve(&self, site: &SpringSite) -> Result<Option<SpringMembers>, Diagnostic> {
        let SpringEnd::Located(a) = site.a;
        let b = site.b;
        let (owner_a, owner_b) = (self.owner(a), self.owner(b));
        if matches!(owner_a, Owner::Missing) || matches!(owner_b, Owner::Missing) {
            if matches!(site.mount, SpringMount::Flexure { .. }) && owner_a != owner_b {
                return Err(site.diagnostic(
                    self.design,
                    "an emitted living-hinge print must contain both halves",
                    "E0831",
                ));
            }
            return Ok(None);
        }
        let (Owner::Member(a_member), Owner::Member(b_member)) = (owner_a, owner_b) else {
            return Err(site.diagnostic(
                self.design,
                "a spring seat has more than one owning member in this deliverable",
                "E0831",
            ));
        };
        if a_member == b_member {
            return Err(site.diagnostic(
                self.design,
                "both spring seats belong to the same member",
                "E0831",
            ));
        }
        if site.mount == SpringMount::Leaf {
            let placed = self
                .design
                .interfaces
                .get(a.interface)
                .map(|i| i.face.shape);
            let host = self.graph.parts.get(a_member).map(|p| p.shape);
            if !host.zip(placed).is_some_and(|(host, placed)| {
                host != placed
                    && !self.design.is_reference(host)
                    && printed::has_material(self.design, host, placed)
            }) {
                return Err(site.diagnostic(
                    self.design,
                    "printed leaf must be a material feature fused into its host",
                    "E0831",
                ));
            }
        }
        if let SpringMount::Pivot { legs, .. } = site.mount {
            if legs.map(|leg| self.owner(leg)) != [owner_a, owner_b] {
                return Err(site.diagnostic(
                    self.design,
                    "each torsion leg slot must belong to its corresponding pivot member",
                    "E0831",
                ));
            }
            self.pivot(site)?;
        }
        let guide = site.mount.guide();
        let guide = if let Some(guide) = guide {
            let Owner::Member(guide_member) = self.owner(guide.frame) else {
                return Err(site.diagnostic(
                    self.design,
                    "the spring guide needs one owning member in this deliverable",
                    "E0831",
                ));
            };
            if guide_member != a_member && guide_member != b_member {
                let clusters = self
                    .clusters
                    .get_or_init(|| crate::retention::rigid_clusters(self.design, self.graph));
                let cluster = clusters.get(guide_member);
                if cluster != clusters.get(a_member) && cluster != clusters.get(b_member) {
                    return Err(site.diagnostic(
                        self.design,
                        "the spring guide must belong to a rigid cluster of one of the seats",
                        "E0831",
                    ));
                }
            }
            Some(guide_member)
        } else {
            None
        };
        Ok(Some(SpringMembers {
            a: a_member,
            b: b_member,
            guide,
        }))
    }

    pub(crate) fn member_shape(&self, member: usize) -> Option<ShapeId> {
        self.graph.parts.get(member).map(|part| part.shape)
    }

    pub(crate) fn torsion_slot_members(&self, members: SpringMembers) -> [Vec<usize>; 2] {
        let clusters = crate::retention::bilateral_clusters(self.design, self.graph);
        [members.a, members.b].map(|owner| {
            clusters
                .iter()
                .enumerate()
                .filter_map(|(i, cluster)| (Some(cluster) == clusters.get(owner)).then_some(i))
                .collect()
        })
    }

    /// Select the uniquely named pivot in its declared axle-to-hub direction.
    pub(crate) fn pivot(&self, site: &SpringSite) -> Result<usize, Diagnostic> {
        let SpringEnd::Located(a) = site.a;
        let mut pivots = self.graph.edges.iter().filter_map(|edge| {
            let connector = self.design.connectors.get(edge.connector)?;
            if (connector.a, connector.b) != (a.interface, site.b.interface) {
                return None;
            }
            let joint = connector.kind.mech_joint()?;
            (self.design.mech_joints.get(joint)?.kind == crate::ir::MechKind::Pivot)
                .then_some(joint)
        });
        if let Some(joint) = pivots.next() {
            if pivots.next().is_none() {
                return Ok(joint);
            }
        }
        Err(site.diagnostic(
            self.design,
            "torsion_on must name one existing pivot in its declared axle-to-hub order",
            "E0831",
        ))
    }

    /// Place one resolved interface in the selected pose. A disconnected member
    /// or ambiguous construction transform has no world frame.
    pub fn world_frame(
        &self,
        solved: &SolveResult,
        frame: PartFrame,
        member: usize,
    ) -> Option<Transform> {
        crate::assembly::world_interface_frame(
            self.design,
            self.graph,
            solved,
            frame.interface,
            member,
        )
    }

    pub(crate) fn owner(&self, frame: PartFrame) -> Owner {
        self.design
            .interfaces
            .get(frame.interface)
            .and_then(|i| self.owners.get(i.face.shape.0))
            .copied()
            .unwrap_or(Owner::Missing)
    }
}

impl SpringSite {
    /// Attach the site operands, `provide` calls, and locator/host spans to a diagnostic.
    pub fn diagnostic(
        &self,
        design: &Design,
        message: impl Into<String>,
        code: &str,
    ) -> Diagnostic {
        let SpringEnd::Located(a) = self.a;
        let guide = self.mount.guide();
        let legs = match self.mount {
            SpringMount::Pivot { legs: [a, b], .. } => Some([("first leg", a), ("second leg", b)]),
            _ => None,
        };
        let mut diagnostic = if code.starts_with('W') {
            Diagnostic::warning(message, self.span)
        } else {
            Diagnostic::error(message, self.span)
        }
        .with_code(code);
        let frames = [("first seat", a), ("second seat", self.b)]
            .into_iter()
            .chain(guide.map(|g| ("guide", g.frame)))
            .chain(legs.into_iter().flatten());
        for (role, frame) in frames {
            diagnostic = diagnostic.with_label(Label::new(frame.span, format!("spring {role}")));
            if let Some(interface) = design.interfaces.get(frame.interface) {
                diagnostic = diagnostic.with_label(Label::new(
                    interface.span,
                    format!("located {role} provided here"),
                ));
                if let Some(locator) = interface.locator.and_then(|id| design.shapes.get(id.0)) {
                    diagnostic =
                        diagnostic.with_label(Label::new(locator.span, format!("{role} locator")));
                }
                if let Some(host) = design.shapes.get(interface.face.shape.0) {
                    diagnostic = diagnostic
                        .with_label(Label::new(host.span, format!("{role} interface host")));
                }
            }
        }
        diagnostic
    }
}
