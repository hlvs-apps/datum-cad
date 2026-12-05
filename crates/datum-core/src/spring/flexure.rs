//! Constant-section, integral printed living hinge.

use crate::assembly::Transform;
use crate::diag::Diagnostic;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::{Design, Profile, ShapeId, ShapeKind};
use crate::material::Material;
use crate::mechanism::{place, rot_z_transform};
use crate::span::Span;
use crate::units::{Dimension, Quantity};

pub const ANGLE_LIMIT: f64 = std::f64::consts::PI / 6.0;
const EMBED: f64 = 0.1;
pub(crate) mod mount;
pub(crate) mod sweep;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hinge {
    pub length: f64,
    pub width: f64,
    pub thickness: f64,
    pub material: &'static Material,
}

impl Hinge {
    pub fn new([length, width, thickness]: [f64; 3], material: &'static Material) -> Option<Self> {
        ([length, width, thickness]
            .into_iter()
            .all(|v| (1e-4..=1e5).contains(&v))
            && length >= 10.0 * thickness
            && material.fdm_filament()
            && material.snap_strain(true, false).is_some())
        .then_some(Self {
            length,
            width,
            thickness,
            material,
        })
    }

    pub fn rigidity(self) -> f64 {
        self.material.mechanical.youngs_modulus.value * self.width * self.thickness.powi(3) / 12.0
    }

    pub fn rate(self) -> f64 {
        self.rigidity() / self.length
    }

    pub fn motion(self, angle: f64) -> Transform {
        // Half-angle form of the integrated tangent. It avoids subtracting
        // nearly equal cosines and has the exact straight limit.
        let half = angle / 2.0;
        let (s, c) = half.sin_cos();
        let chord = self.length * if half == 0.0 { 1.0 } else { s / half };
        Transform {
            trans: [chord * c, chord * s, 0.0],
            ..rot_z_transform(angle)
        }
    }

    pub(crate) fn travel_rate(self) -> f64 {
        self.length / 2.0 + self.thickness / 2.0
    }

    pub fn limits(
        self,
        angle: f64,
        up: [f64; 3],
        axial: f64,
        transverse: f64,
    ) -> Result<(f64, f64), (&'static str, String)> {
        if angle.abs() > ANGLE_LIMIT + 1e-9 {
            return Err((
                "E0848",
                format!(
                    "living hinge angle {:.6}° exceeds the 30° screen",
                    angle.to_degrees()
                ),
            ));
        }
        let m = self.material.mechanical;
        let ax = axial.abs();
        let tr = transverse.abs();
        let area = self.width * self.thickness;
        let bending = (self.rate() * angle.abs() + self.length * tr) * self.thickness
            / (2.0 * self.rigidity());
        let strain = ax / (m.youngs_modulus.value * area) + bending;
        // The layers turn with the web. Its load fibres run along +X in
        // the relaxed print, as for a printed leaf.
        let projection = up[0].abs().min(1.0);
        let across = projection > 1e-6;
        let Some(allowable) = self.material.snap_strain(true, across).map(|q| q.value) else {
            return Err((
                "E0835",
                format!(
                    "living hinge material `{}` has no tabulated repeated strain limit across layers (the web's layers turn across its bending fibres)",
                    self.material.ident
                ),
            ));
        };
        let longitudinal = m.youngs_modulus.value * strain;
        let shear = 1.5 * tr / area;
        let normal_z = longitudinal * projection.powi(2) + shear;
        let shear_z = longitudinal * projection.min(0.5) + shear;
        if !(strain.is_finite()
            && strain <= allowable
            && normal_z <= m.tensile_strength_z.value
            && shear_z <= m.interlayer_shear_strength.value)
        {
            return Err(("E0835", format!("living hinge strain {strain:.8} exceeds its repeated or interlayer limits (strain {allowable:.8}, normal {normal_z:.6} MPa, shear {shear_z:.6} MPa) at {:.6}°", angle.to_degrees())));
        }
        Ok((strain, allowable))
    }

    /// The free web. The terminal 0.1 mm extensions are already inside the
    /// rigid halves and are proved against those finished solids separately.
    pub(crate) fn geometry(self, design: &mut Design, angle: f64, span: Span) -> ShapeId {
        if angle.abs() < 1e-8 {
            return super::printed::box_at(
                design,
                [self.length, self.thickness, self.width],
                [0.0, -self.thickness / 2.0, -self.width / 2.0],
                span,
            );
        }
        let radius = self.length / angle.abs();
        let profile = design.add_profile(Profile::Rect {
            w: Quantity::mm(self.thickness),
            h: Quantity::mm(self.width),
        });
        let sector = design.add_shape(
            ShapeKind::RevolveProfile {
                profile,
                angle: Quantity::new(angle.abs(), Dimension::Angle),
                axis_offset: Quantity::mm(radius),
            },
            span,
            vec![],
        );
        let rotate = |design: &mut Design, shape, [ax, ay, az]: [f64; 3], angle| {
            design.add_shape(
                ShapeKind::Rotate {
                    ax: Quantity::ratio(ax),
                    ay: Quantity::ratio(ay),
                    az: Quantity::ratio(az),
                    angle: Quantity::new(angle, Dimension::Angle),
                },
                span,
                vec![shape],
            )
        };
        let sector = rotate(
            design,
            sector,
            [0.0, 0.0, 1.0],
            -std::f64::consts::FRAC_PI_2,
        );
        let web = super::printed::translate(design, sector, [0.0, radius, 0.0], span);
        if angle < 0.0 {
            rotate(design, web, [1.0, 0.0, 0.0], std::f64::consts::PI)
        } else {
            web
        }
    }

    /// Tangent overlap into the verified finished halves for relaxed fusion.
    pub(crate) fn relaxed_with_overlap(self, design: &mut Design, span: Span) -> ShapeId {
        super::printed::box_at(
            design,
            [self.length + 2.0 * EMBED, self.thickness, self.width],
            [-EMBED, -self.thickness / 2.0, -self.width / 2.0],
            span,
        )
    }

    pub(crate) fn prove_roots(
        self,
        site: &super::SpringSite,
        design: &Design,
        frames: [Transform; 2],
        web: Handle,
        halves: [Handle; 2],
        backend: &mut impl GeometryBackend,
    ) -> Result<(), Diagnostic> {
        for (end, (&frame, half)) in frames.iter().zip(halves).enumerate() {
            let label = if end == 0 { "A" } else { "B" };
            let fail = |why: String, code: &str| {
                site.diagnostic(design, format!("living hinge root {label} {why}"), code)
            };
            let measure = |e: crate::geom::GeometryError| fail(e.message, "W0831");
            if !backend.valid_single_solid(half).map_err(measure)? {
                return Err(fail("must belong to one connected solid".into(), "E0740"));
            }
            // The common proof expects the overlap along -X, width along Y
            // and thickness along Z. Root B embeds opposite root A along the
            // hinge's local X, with both roots backed across the hinge's Y.
            let outward = if end == 0 { 1.0 } else { -1.0 };
            let root_frame = frame.compose(&Transform {
                rot: [[outward, 0.0, 0.0], [0.0, 0.0, -outward], [0.0, 1.0, 0.0]],
                trans: [0.0; 3],
            });
            let embed = backend
                .box3(EMBED, self.width, self.thickness)
                .map_err(measure)?;
            let corner = root_frame.compose(&Transform::translation(
                -EMBED,
                -self.width / 2.0,
                -self.thickness / 2.0,
            ));
            let embed = place(backend, embed, &corner).map_err(measure)?;
            crate::spring_pose::printed::prove_integral_root(
                backend,
                half,
                embed,
                &root_frame,
                [EMBED, self.width, self.thickness],
                site.span,
            )
            .map_err(|d| {
                let code = d.code.as_deref().unwrap_or("W0831");
                fail(format!("failed embedment ({})", d.message), code)
            })?;
            let area = self.width * self.thickness;
            let (_, shared) = super::printed::join_section(backend, half, web).map_err(measure)?;
            if !shared.is_finite() || (shared - area).abs() > (1e-6 * area).max(1e-6) {
                return Err(fail(format!("shares {shared:.6} mm² and requires the complete {area:.6} mm² web section"), "E0741"));
            }
        }
        Ok(())
    }
}

/// The common print direction expressed in the relaxed web frame.
pub(crate) fn print_up(
    design: &Design,
    bindings: &super::SpringBindings<'_>,
    site: &super::SpringSite,
    members: super::SpringMembers,
    hinge: Hinge,
) -> Result<[f64; 3], Diagnostic> {
    let fail = |why| site.diagnostic(design, why, "E0831");
    let super::SpringEnd::Located(a) = site.a;
    let resolver = design.manufacturing_resolver();
    let mut halves = [None; 2];
    for (out, (member, end)) in halves.iter_mut().zip([(members.a, a), (members.b, site.b)]) {
        let shape = bindings
            .member_shape(member)
            .ok_or_else(|| fail("living-hinge member is missing"))?;
        if design.is_reference(shape) {
            return Err(fail("living-hinge halves must both be fabricated solids"));
        }
        let mfg = resolver.part(shape);
        if mfg.material != Some(hinge.material) || mfg.fdm.is_none() {
            return Err(fail(
                "both living-hinge halves must use FDM and the hinge filament",
            ));
        }
        let frame = crate::assembly::interface_member_frame(design, end.interface, shape)
            .ok()
            .flatten()
            .ok_or_else(|| fail("living-hinge root frame is ambiguous"))?;
        *out = Some((mfg.fdm, frame.inverse().apply_dir(mfg.print_up)));
    }
    let [Some((fa, up)), Some((fb, other))] = halves else {
        return Err(fail("living-hinge settings are unresolved"));
    };
    if fa != fb || up.iter().zip(other).any(|(x, y)| (x - y).abs() > 1e-8) {
        return Err(fail(
            "living-hinge halves require identical FDM settings and relaxed print directions",
        ));
    }
    let Some(fdm) = fa else {
        return Err(fail("living hinge requires FDM settings"));
    };
    let [x, y, z] = up;
    // Project the two-road, two-layer minimum onto each section dimension.
    let minimum = |in_plane, along_build: f64| {
        2.0 * (fdm.line_width.value * in_plane + fdm.layer_height.value * along_build.abs())
    };
    let min_thickness = minimum(x.hypot(z), y);
    let min_width = minimum(x.hypot(y), z);
    if hinge.thickness < min_thickness || hinge.width < min_width {
        return Err(site.diagnostic(
            design,
            format!("living-hinge print orientation requires at least {min_thickness:.6} mm thickness and {min_width:.6} mm width for two extrusion widths or layers projected onto the web"),
            "E0848",
        ));
    }
    Ok(up)
}

/// Cut the one direct flexure between bilateral rigid sides. This gives
/// a conservative load envelope over its rotation in the ground frame.
/// Mixed restraints, parallel reaction paths and off-plane loads have
/// no supported section model.
pub(crate) fn reaction_bound(
    design: &Design,
    bindings: &super::SpringBindings<'_>,
    site: &super::SpringSite,
    members: super::SpringMembers,
    frame: Transform,
    q: f64,
) -> Option<f64> {
    let graph = bindings.graph;
    let clusters = crate::retention::bilateral_clusters(design, graph);
    let [a, b] = [*clusters.get(members.a)?, *clusters.get(members.b)?];
    let other_spring = design.spring_sites.iter().any(|other| {
        !std::ptr::eq(other, site)
            && !matches!(other.mount, super::SpringMount::Gland(_))
            && !matches!(bindings.resolve(other), Ok(None))
    });
    let has_stop = design
        .spring_stops
        .iter()
        .any(|s| !matches!(bindings.owner(s.hit), super::Owner::Missing));
    let loads: Vec<_> = design
        .applied_loads
        .iter()
        .filter_map(|load| {
            if let super::Owner::Member(member) = bindings.owner(load.site) {
                Some((member, load))
            } else {
                None
            }
        })
        .collect();
    if loads.is_empty() && !other_spring && !has_stop && q.abs() < 1e-10 {
        return Some(0.0);
    }
    let super::SpringMount::Flexure { joint } = site.mount else {
        return None;
    };
    if a == b
        || other_spring
        || has_stop
        || clusters.iter().any(|&c| c != a && c != b)
        || graph.edges.iter().any(|e| {
            clusters.get(e.a) != clusters.get(e.b)
                && design
                    .connectors
                    .get(e.connector)
                    .and_then(|c| c.kind.mech_joint())
                    != Some(joint)
        })
    {
        return None;
    }
    let moving = if clusters.first() == Some(&a) { b } else { a };
    let mut force = [0.0; 3];
    for (_, load) in loads
        .into_iter()
        .filter(|(i, _)| clusters.get(*i) == Some(&moving))
    {
        let [fx, fy, fz] = frame.inverse().apply_dir(load.force);
        let [mx, my, _] = frame.inverse().apply_dir(load.couple);
        if fz.abs() > 1e-8 || mx.hypot(my) > 1e-8 {
            return None;
        }
        // Opposed forces can still apply an out-of-plane couple. A force
        // line offset along Z needs a separate 3D section proof.
        if fx.hypot(fy) > 1e-8 {
            let super::Owner::Member(member) = bindings.owner(load.site) else {
                return None;
            };
            if member != members.a && member != members.b {
                return None;
            }
            let root = if member == members.a {
                let super::SpringEnd::Located(a) = site.a;
                a
            } else {
                site.b
            };
            let shape = bindings.member_shape(member)?;
            let end =
                crate::assembly::interface_member_frame(design, root.interface, shape).ok()??;
            let load_frame =
                crate::assembly::interface_member_frame(design, load.site.interface, shape)
                    .ok()??;
            if end.inverse().apply(load_frame.trans)[2].abs() > 1e-8 {
                return None;
            }
        }
        for (sum, component) in force.iter_mut().zip([fx, fy, fz]) {
            *sum += component;
        }
    }
    Some(force[0].hypot(force[1]))
}

pub(crate) fn for_joint(design: &Design, joint: usize) -> Option<Hinge> {
    let crate::ir::MechKind::Flexure { site } = design.mech_joints.get(joint)?.kind else {
        return None;
    };
    let super::SpringKind::Flexure(hinge) = design
        .springs
        .get(design.spring_sites.get(site.0)?.spring.0)?
        .kind
    else {
        return None;
    };
    Some(hinge)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn golden_and_straight_limit() {
        let petg = crate::material::material_by_ident("petg").unwrap();
        let hinge = Hinge::new([12.0, 8.0, 1.0], petg).unwrap();
        let theta = 10_f64.to_radians();
        let close = |a: f64, b: f64| assert!((a - b).abs() < 5e-7, "{a} vs {b}");
        close(hinge.rate(), 83.333333);
        close(hinge.rate() * theta, 14.544410);
        close(
            hinge.limits(theta, [0.0, 0.0, 1.0], 0.0, 0.0).unwrap().0,
            0.00727221,
        );
        let [x, y, z] = hinge.motion(theta).trans;
        close(x, 11.939169);
        close(y, 1.044542);
        close(z, 0.0);
        assert_eq!(hinge.motion(0.0).trans, [12.0, 0.0, 0.0]);
        close(hinge.motion(-theta).trans[1], -y);
    }
}
