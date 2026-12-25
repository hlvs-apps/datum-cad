//! Finished bearings, printable roots and working views for printed springs.

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::geom::{
    lower_shape_to, GeometryBackend, GeometryError, Handle, MeasureAnswer, MeasureJob, Placements,
};
use crate::ir::{Design, ShapeId, ShapeKind};
use crate::material::Material;
use crate::mechanism::place;
use crate::process::FdmSettings;
use crate::span::Span;
use crate::spring::{
    printed::{self, Coil, Leaf},
    GuideKind, SpringBindings, SpringEnd, SpringMembers, SpringSite, SEAT_ANGLE_TOLERANCE,
    SEAT_LINEAR_TOLERANCE,
};
use crate::units::Quantity;

use super::{Effort, Envelope, GeneralPose, GuidePose};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct LeafPose {
    pub leaf: Leaf,
    pub host: ShapeId,
    pub placed: ShapeId,
    pub material: &'static Material,
    pub up: [f64; 3],
    pub fdm: FdmSettings,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CoilPose {
    pub coil: Coil,
    pub fdm: FdmSettings,
    pub guide: GuidePose,
}

impl LeafPose {
    pub(crate) fn new(
        design: &Design,
        solved: &SolveResult,
        bindings: &SpringBindings<'_>,
        site: &SpringSite,
        members: SpringMembers,
        frame: Transform,
        leaf: Leaf,
    ) -> Result<Self, Diagnostic> {
        let fail = |why| site.diagnostic(design, why, "E0848");
        let SpringEnd::Located(a) = site.a;
        let placed = design
            .interfaces
            .get(a.interface)
            .map(|i| i.face.shape)
            .ok_or_else(|| fail("printed leaf feature is missing"))?;
        let host = bindings
            .member_shape(members.a)
            .ok_or_else(|| fail("printed leaf host is missing"))?;
        let mfg = design.part_manufacturing(host);
        let (Some(material), Some(fdm), Some(host_frame)) =
            (mfg.material, mfg.fdm, solved.placement(members.a))
        else {
            return Err(fail(
                "printed leaf host needs FDM practice and an assigned filament",
            ));
        };
        if !material.mechanical.fdm_filament || leaf.thickness < printed::printable_wall() {
            return Err(fail("printed leaf host needs an FDM filament and the leaf must meet the FDM minimum wall"));
        }
        let up = frame
            .inverse()
            .apply_dir(host_frame.apply_dir(mfg.print_up));
        Ok(Self {
            leaf,
            host,
            placed,
            material,
            up,
            fdm,
        })
    }

    pub(crate) fn check(self, height: f64) -> Result<(f64, f64), (&'static str, String)> {
        self.leaf.limits(self.material, self.up, height)
    }

    pub(crate) fn effort(self, height: f64) -> Effort {
        Effort::Force(self.leaf.force(self.material, height))
    }

    pub(crate) fn pad_offset(
        self,
        design: &Design,
        p: &GeneralPose,
        pad: Handle,
        backend: &mut impl GeometryBackend,
    ) -> Result<f64, Diagnostic> {
        let tol = SEAT_LINEAR_TOLERANCE;
        let unmeasured = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        // A backed disk establishes the finished plane and the edge margin
        // around the zero-area crown contact.
        let mut frame = p.frames[1];
        frame.trans = p
            .frame
            .apply([self.leaf.state(p.length).crown[0], 0.0, p.length]);
        let disk = backend.cylinder(2.0 * tol, 2.0 * tol).map_err(unmeasured)?;
        let disk = place(
            backend,
            disk,
            &frame.compose(&Transform::translation(0.0, 0.0, -2.0 * tol)),
        )
        .map_err(unmeasured)?;
        let normal = frame.z_axis();
        let bearing = backend
            .planar_bearing(disk, pad, frame.trans, normal, normal, tol)
            .map_err(unmeasured)?;
        if let Some((area, _, depth)) = bearing {
            if area >= std::f64::consts::PI * tol * tol * (1.0 - 1e-5) && depth.is_finite() {
                return Ok(depth);
            }
        }
        Err(p.diagnostic(
            design,
            "finished pad does not cover the leaf crown with 0.025 mm edge margin",
            "E0838",
        ))
    }
}

impl CoilPose {
    pub(crate) fn new(
        design: &Design,
        solved: &SolveResult,
        bindings: &SpringBindings<'_>,
        site: &SpringSite,
        members: SpringMembers,
        coil: Coil,
    ) -> Result<Self, Diagnostic> {
        let Some(fdm) = design.default_manufacturing().fdm else {
            return Err(site.diagnostic(
                design,
                "printed coil needs a design-level FDM process",
                "E0848",
            ));
        };
        if coil.thickness < printed::printable_wall() || coil.free <= coil.min_length(fdm) {
            return Err(site.diagnostic(design, "printed coil needs the FDM minimum wall and a free length above the working minimum", "E0848"));
        }
        let guide = site
            .mount
            .guide()
            .zip(members.guide)
            .and_then(|(spec, member)| {
                Some(GuidePose {
                    spec,
                    member,
                    shape: bindings.member_shape(member)?,
                    frame: bindings.world_frame(solved, spec.frame, member)?,
                })
            })
            .ok_or_else(|| {
                site.diagnostic(
                    design,
                    "printed coil needs a located capture rod or bore",
                    "E0836",
                )
            })?;
        Ok(Self { coil, fdm, guide })
    }

    pub(crate) fn envelope(self, length: f64) -> Envelope {
        let max_r = self.coil.radius(self.coil.min_length(self.fdm));
        Envelope {
            inner_radius: self.coil.diameter / 2.0 - self.coil.width / 2.0 - 0.005,
            outer_radius: max_r + self.coil.width / 2.0 + 0.005,
            length,
        }
    }

    pub(crate) fn offsets(
        self,
        design: &Design,
        p: &GeneralPose,
        seats: [Handle; 2],
        backend: &mut impl GeometryBackend,
    ) -> Result<[f64; 2], Diagnostic> {
        let tol = SEAT_LINEAR_TOLERANCE;
        let band = self.envelope(2.0 * tol);
        let measure = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        let mut offsets = [0.0; 2];
        for (i, ((output, seat), frame)) in offsets.iter_mut().zip(seats).zip(p.frames).enumerate()
        {
            let sign = if i == 0 { -1.0 } else { 1.0 };
            let normal = frame.z_axis().map(|x| sign * x);
            let probe = if i == 0 {
                frame
            } else {
                frame.compose(&Transform::translation(0.0, 0.0, -band.length))
            };
            let probe = band.build(backend, &probe).map_err(measure)?;
            let Some((area, _, offset)) = backend
                .planar_bearing(probe, seat, frame.trans, normal, normal, tol)
                .map_err(measure)?
            else {
                return Err(p.diagnostic(
                    design,
                    "printed coil has no finished flat seat",
                    "E0838",
                ));
            };
            if area <= 0.0 || !offset.is_finite() {
                return Err(p.diagnostic(design, "printed coil bearing is unmeasured", "W0831"));
            }
            *output = if offset.abs() < 1e-10 {
                0.0
            } else {
                sign * offset
            };
        }
        Ok(offsets)
    }

    /// Compare the installed coil with its finished bearings, end planes, radial envelope and
    /// guide — one coil as a measurement batch of one ([`CoilBearings`] measures several at
    /// once with the same verdicts).
    pub(crate) fn bearing(
        self,
        design: &Design,
        p: &GeneralPose,
        body: Handle,
        seats: [Handle; 2],
        handles: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<(), Diagnostic> {
        let chain = self.end_jobs(p, body, seats);
        let ends = backend
            .measure_chains(&[chain], &end_misses)
            .pop()
            .unwrap_or_default();
        let mut jobs = Vec::new();
        let fit = self.prepare_fit(design, p, body, &ends, handles, backend, &mut jobs)?;
        let answers = crate::geom::measure_jobs(backend, &jobs);
        self.finish_fit(design, p, fit, &answers, backend)
    }

    /// The two ground-end bearings the bearing measures first, in order: one CHAIN of a
    /// measurement batch, stopped at the first end that misses ([`end_misses`]).
    pub(crate) fn end_jobs(
        self,
        p: &GeneralPose,
        body: Handle,
        seats: [Handle; 2],
    ) -> Vec<MeasureJob> {
        seats
            .into_iter()
            .zip(p.frames)
            .enumerate()
            .map(|(i, (seat, frame))| {
                let normal = frame.z_axis().map(|x| if i == 0 { -x } else { x });
                MeasureJob::PlanarBearing {
                    coil: body,
                    seat,
                    center: frame.trans,
                    coil_outward: normal,
                    seat_inward: normal,
                    tolerance: SEAT_LINEAR_TOLERANCE,
                }
            })
            .collect()
    }

    /// The bearing up to its fit: the ground ends' verdict from `ends` (the answers to
    /// [`Self::end_jobs`]), the end planes, and the jobs of the radial fit and the guide
    /// pushed onto `jobs` (none for a fit the geometry memo knows). The guide's job is
    /// asked before the fit is known: its answer is only read when the fit passes.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn prepare_fit(
        self,
        design: &Design,
        p: &GeneralPose,
        body: Handle,
        ends: &[MeasureAnswer],
        handles: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
        jobs: &mut Vec<MeasureJob>,
    ) -> Result<CoilFit, Diagnostic> {
        let measure = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        for i in 0..2 {
            match ends.get(i) {
                Some(MeasureAnswer::Bearing(Ok(bearing))) if end_bears(*bearing) => {}
                Some(MeasureAnswer::Bearing(Ok(_))) => {
                    return Err(p.diagnostic(
                        design,
                        "printed coil ground end misses its finished bearing",
                        "E0838",
                    ))
                }
                Some(MeasureAnswer::Bearing(Err(e))) => return Err(measure(e.clone())),
                _ => {
                    return Err(measure(GeometryError::new(
                        "a printed coil ground end was left unmeasured",
                    )))
                }
            }
        }
        let envelope = self.envelope(p.length);
        // The fit reads nothing but `body` (the solid `lower_world` built: `p`'s own solid,
        // by content digest, placed at `p.frame`), `p.frame` and the envelope, so the same
        // kernel calls on the same inputs are kept by the geometry memo under every bit of
        // them ([`measured_fit`]): a coil at one length and placement (one spring in each
        // check of a run) is measured once. The calls are unchanged.
        let digest = p.local_digest(design, backend);
        let mut key: Vec<u64> = p
            .frame
            .rot
            .iter()
            .flatten()
            .chain(&p.frame.trans)
            .map(|x| x.to_bits())
            .collect();
        let end_planes = measured_fit(backend, digest, "coil_end_planes", key.clone(), |b| {
            let local = place(b, body, &p.frame.inverse())?;
            let bounds = b.measure_bbox_tight(local)?;
            Ok([bounds.min[2], bounds.max[2]])
        })
        .map_err(measure)?;
        if end_planes[0] < -1e-5 || end_planes[1] > p.length + 1e-5 {
            return Err(p.diagnostic(
                design,
                "printed coil extends beyond its end planes",
                "E0845",
            ));
        }
        key.extend(
            [
                envelope.inner_radius,
                envelope.outer_radius,
                envelope.length,
            ]
            .map(f64::to_bits),
        );
        // `volume(body) - common_volume(body, band)` — kept by the memo as `measured_fit`
        // keeps it (looked up here, recorded by `finish_fit`).
        let known = digest.and_then(|d| {
            backend
                .geom_memo()
                .and_then(|memo| memo.measured(&d, OUTSIDE_ENVELOPE, &key))
                .and_then(|values| <[f64; 1]>::try_from(values).ok())
        });
        let outside = match known {
            Some([outside]) => {
                if outside > 1e-4 {
                    return Err(outside_envelope(design, p));
                }
                Outside::Known(outside)
            }
            None => {
                let band = envelope.build(backend, &p.frame).map_err(measure)?;
                jobs.push(MeasureJob::Volume(body));
                jobs.push(MeasureJob::CommonVolume(body, band));
                Outside::Measured {
                    volume: jobs.len() - 2,
                    common: jobs.len() - 1,
                }
            }
        };
        let guide = self.guide_probe(design, p, handles, backend).map(|probe| {
            jobs.push(MeasureJob::CylindricalSpans {
                member: probe.local,
                nominal_radius: probe.dia / 2.0,
                bore: probe.bore,
            });
            (probe, jobs.len() - 1)
        });
        Ok(CoilFit {
            digest,
            key,
            outside,
            guide,
        })
    }

    /// The bearing's verdict once a batch answered [`Self::prepare_fit`]'s jobs (`answers`,
    /// indexed as they were pushed): the radial fit (recorded in the geometry memo), then
    /// the guide.
    pub(crate) fn finish_fit(
        self,
        design: &Design,
        p: &GeneralPose,
        fit: CoilFit,
        answers: &[MeasureAnswer],
        backend: &mut impl GeometryBackend,
    ) -> Result<(), Diagnostic> {
        let measure = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        let outside = match fit.outside {
            Outside::Known(outside) => outside,
            Outside::Measured { volume, common } => {
                // `volume(body)? - common_volume(body, band)?`: the volume's error first.
                let outside = answer_value(answers.get(volume))
                    .and_then(|v| Ok(v - answer_value(answers.get(common))?))
                    .map_err(measure)?;
                if let (Some(digest), Some(memo)) = (fit.digest, backend.geom_memo()) {
                    memo.record_measured(digest, OUTSIDE_ENVELOPE, fit.key, vec![outside]);
                }
                outside
            }
        };
        if outside > 1e-4 {
            return Err(outside_envelope(design, p));
        }
        let (probe, spans) = fit.guide?;
        let spans = match answers.get(spans) {
            Some(MeasureAnswer::Spans(spans)) => spans.clone(),
            _ => Err(GeometryError::new(
                "a printed coil guide was left unmeasured",
            )),
        };
        self.guide_verdict(design, p, &probe, spans)
    }

    /// What the guide fit reads before its cylindrical spans, in its order: the locator's
    /// diameter, the guide solid placed in the locator frame, the coaxial check — or the
    /// first of them that fails.
    fn guide_probe(
        self,
        design: &Design,
        p: &GeneralPose,
        handles: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<GuideProbe, Diagnostic> {
        let guide = self.guide;
        let fail = |why| p.diagnostic(design, why, "E0837");
        let measure = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        let dia = crate::mechanism::locator_diameter(design, guide.spec.frame.interface)
            .ok_or_else(|| fail("printed coil guide needs a cylindrical locator"))?;
        let handle = handles
            .get(guide.member)
            .copied()
            .flatten()
            .ok_or_else(|| {
                p.diagnostic(design, "printed coil guide solid is unavailable", "W0831")
            })?;
        let local = place(backend, handle, &guide.frame.inverse()).map_err(measure)?;
        let bore = guide.spec.kind == GuideKind::Bore;
        let rel = p.frame.inverse().compose(&guide.frame);
        if rel.z_axis()[0].hypot(rel.z_axis()[1]) > 1e-7 {
            return Err(fail("printed coil capture guide is not coaxial"));
        }
        Ok(GuideProbe {
            local,
            dia,
            bore,
            rel,
        })
    }

    /// The guide fit's verdict from the guide's cylindrical spans.
    fn guide_verdict(
        self,
        design: &Design,
        p: &GeneralPose,
        probe: &GuideProbe,
        spans: crate::geom::GeometryResult<Vec<crate::geom::CylindricalSpan>>,
    ) -> Result<(), Diagnostic> {
        let guide = self.guide;
        let fail = |why| p.diagnostic(design, why, "E0837");
        let measure = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        let GuideProbe { bore, rel, .. } = *probe;
        let band = self.envelope(p.length);
        let end = self.coil.thickness + 0.002 * self.coil.thickness + 0.0001;
        let valid = spans.map_err(measure)?.into_iter().any(|span| {
            let axis = rel.apply_dir(span.axis);
            if axis[0].hypot(axis[1]) > 1e-7 {
                return false;
            }
            let origin = rel.apply(span.origin);
            let mut z = span.axial.map(|z| rel.apply([0.0, 0.0, z])[2]);
            z.sort_by(f64::total_cmp);
            let drift = origin[0].hypot(origin[1]);
            let ranges = if bore {
                [
                    span.radius - band.outer_radius,
                    span.radius - (self.coil.diameter + self.coil.width) / 2.0,
                ]
            } else {
                [
                    band.inner_radius - span.radius,
                    self.coil.radius(self.coil.min_length(self.fdm))
                        - self.coil.width / 2.0
                        - span.radius,
                ]
            };
            z[0] <= end + 1e-6
                && z[1] >= p.length - end - 1e-6
                && ranges[0] - drift >= self.fdm.running_clearance.value
                && ranges[1] + drift <= guide.spec.max_play.min(self.coil.thickness / 2.0)
        });
        if !valid {
            return Err(fail("finished guide does not cover the active turns within the required running clearance and maximum radial play"));
        }
        Ok(())
    }
}

/// The geometry memo's name of a coil's volume outside its radial envelope.
const OUTSIDE_ENVELOPE: &str = "coil_outside_envelope";

fn outside_envelope(design: &Design, p: &GeneralPose) -> Diagnostic {
    p.diagnostic(
        design,
        "printed coil does not fit its radial envelope",
        "E0845",
    )
}

/// Whether a ground end bears: a bearing with area within 1e-5 mm of its plane.
fn end_bears(bearing: Option<(f64, f64)>) -> bool {
    bearing.is_some_and(|(area, offset)| area > 0.0 && offset.abs() <= 1e-5)
}

/// Whether a ground end's answer ends the coil's bearing (an error, or no bearing): the stop
/// of its [`CoilPose::end_jobs`] chain.
pub(crate) fn end_misses(answer: &MeasureAnswer) -> bool {
    !matches!(answer, MeasureAnswer::Bearing(Ok(b)) if end_bears(*b))
}

/// A batch's value answer (a volume, a common volume).
fn answer_value(answer: Option<&MeasureAnswer>) -> crate::geom::GeometryResult<f64> {
    match answer {
        Some(MeasureAnswer::Value(v)) => v.clone(),
        _ => Err(GeometryError::new("a printed coil fit was left unmeasured")),
    }
}

/// A printed coil's bearing between its batches ([`CoilPose::prepare_fit`] →
/// [`CoilPose::finish_fit`]).
pub(crate) struct CoilFit {
    digest: Option<crate::geom::memo::GeomDigest>,
    /// The fit's memo key: the frame's and the envelope's bits.
    key: Vec<u64>,
    outside: Outside,
    /// The guide probe and the index of its spans job — or the probe's failure.
    guide: Result<(GuideProbe, usize), Diagnostic>,
}

/// The coil's volume outside its radial envelope: known to the memo, or the indices of the
/// volume and common-volume jobs.
enum Outside {
    Known(f64),
    Measured { volume: usize, common: usize },
}

/// The guide fit's inputs to its spans verdict ([`CoilPose::guide_probe`]).
#[derive(Clone, Copy)]
struct GuideProbe {
    local: Handle,
    dia: f64,
    bore: bool,
    rel: Transform,
}

/// The bearings of several printed coils at once — `GeneralPose::bearing` of each, the same
/// verdicts — their kernel measurements in two concurrent batches
/// ([`GeometryBackend::measure_chains`]): first every coil's two ground ends (one chain per
/// coil: a planar bearing extrudes the coil's own end faces, so nothing else may measure
/// that coil meanwhile), then every coil's radial fit and guide spans together with whatever
/// else the caller measures of the same bodies (their clearances). A pose that is not a
/// printed coil is left to the caller (measured serially, in its order).
pub(crate) struct CoilBearings<'p> {
    items: Vec<Pending<'p>>,
    /// The second batch's jobs so far.
    pub(crate) jobs: Vec<MeasureJob>,
}

enum Pending<'p> {
    /// Not a printed coil: the caller measures it.
    Serial,
    /// Decided before the second batch.
    Done(Result<(), Diagnostic>),
    /// Waiting for the second batch.
    Fit(&'p GeneralPose, Box<(CoilPose, CoilFit)>),
}

impl<'p> CoilBearings<'p> {
    /// Measure the ground ends of every printed coil of `items` (each pose with the solid
    /// `lower_world` built for it) and prepare their fits ([`Self::jobs`]).
    pub(crate) fn start(
        design: &Design,
        items: &[(&'p GeneralPose, Handle)],
        handles: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Self {
        let mut chains = Vec::new();
        let seats: Vec<Option<Result<[Handle; 2], Diagnostic>>> = items
            .iter()
            .map(|&(p, body)| {
                let super::general::Body::PrintedCoil(coil) = p.body else {
                    return None;
                };
                let seats = super::general::member_pair(design, p.site, p.members, handles);
                if let Ok(seats) = seats {
                    chains.push(coil.end_jobs(p, body, seats));
                }
                Some(seats)
            })
            .collect();
        let mut ends = if chains.is_empty() {
            Vec::new()
        } else {
            backend.measure_chains(&chains, &end_misses)
        }
        .into_iter();
        let mut jobs = Vec::new();
        let items = items
            .iter()
            .zip(seats)
            .map(|(&(p, body), seats)| {
                let (super::general::Body::PrintedCoil(coil), Some(seats)) = (&p.body, seats)
                else {
                    return Pending::Serial;
                };
                let coil = *coil;
                if let Err(d) = seats {
                    return Pending::Done(Err(d));
                }
                let ends = ends.next().unwrap_or_default();
                match coil.prepare_fit(design, p, body, &ends, handles, backend, &mut jobs) {
                    Ok(fit) => Pending::Fit(p, Box::new((coil, fit))),
                    Err(d) => Pending::Done(Err(d)),
                }
            })
            .collect();
        Self { items, jobs }
    }

    /// Every item's bearing verdict once a batch answered [`Self::jobs`] (`answers`, in their
    /// order): `None` for an item that is not a printed coil (the caller measures it).
    pub(crate) fn finish(
        self,
        design: &Design,
        answers: &[MeasureAnswer],
        backend: &mut impl GeometryBackend,
    ) -> Vec<Option<Result<(), Diagnostic>>> {
        self.items
            .into_iter()
            .map(|item| match item {
                Pending::Serial => None,
                Pending::Done(result) => Some(result),
                Pending::Fit(p, fit) => {
                    let (coil, fit) = *fit;
                    Some(coil.finish_fit(design, p, fit, answers, backend))
                }
            })
            .collect()
    }
}

/// The values `run` measures, kept by the geometry memo ([`crate::geom::GeomMemo::measured`])
/// under the content digest `digest` of the measured spring's own solid, the measurement's
/// name `what` and `key` — which must carry every other input of `run` by its bits (the
/// placement, any tool dimensions). A failed measurement is not kept (it runs again, and
/// fails the same way). Without a digest (the memo off) `run` always runs.
fn measured_fit<B: GeometryBackend, const N: usize>(
    backend: &mut B,
    digest: Option<crate::geom::memo::GeomDigest>,
    what: &'static str,
    key: Vec<u64>,
    run: impl FnOnce(&mut B) -> crate::geom::GeometryResult<[f64; N]>,
) -> crate::geom::GeometryResult<[f64; N]> {
    let Some(digest) = digest else {
        return run(backend);
    };
    let known = backend
        .geom_memo()
        .and_then(|memo| memo.measured(&digest, what, &key))
        .and_then(|values| <[f64; N]>::try_from(values).ok());
    if let Some(known) = known {
        return Ok(known);
    }
    let values = run(backend)?;
    if let Some(memo) = backend.geom_memo() {
        memo.record_measured(digest, what, key, values.to_vec());
    }
    Ok(values)
}

pub(crate) fn gap_check(
    site: &SpringSite,
    design: &Design,
    a: Transform,
    b: Transform,
    leaf: bool,
) -> Result<f64, Diagnostic> {
    let gap = crate::spring::AxialGap::between(a, b);
    if !gap.length.is_finite()
        || gap.tilt > SEAT_ANGLE_TOLERANCE
        || (!leaf && (gap.length <= 0.0 || gap.lateral > SEAT_LINEAR_TOLERANCE))
    {
        return Err(site.diagnostic(
            design,
            "printed spring bearing frames are misaligned",
            "E0832",
        ));
    }
    Ok(gap.length)
}

pub(crate) fn is_leaf(pose: &GeneralPose) -> bool {
    matches!(pose.body, super::general::Body::Leaf(_))
}

/// Verify an intact rectangular root extending from `-overlap` to zero in its
/// own frame, with host backing along both bending faces over the full overlap.
pub(crate) fn prove_integral_root(
    backend: &mut impl GeometryBackend,
    rigid: Handle,
    fixed: Handle,
    frame: &Transform,
    [overlap, width, thickness]: [f64; 3],
    span: Span,
) -> Result<(), Diagnostic> {
    let measure = |e: GeometryError| Diagnostic::warning(e.message, span).with_code("W0831");
    let fail = |why: String| Diagnostic::error(why, span).with_code("E0741");
    let volume = backend.volume(fixed).map_err(measure)?;
    let common = backend.common_volume(rigid, fixed).map_err(measure)?;
    if !(volume > 0.0 && common >= volume * (1.0 - 1e-6)) {
        return Err(fail("finished host cuts the embedded root".into()));
    }

    // Probe a thin layer of the host immediately outside each broad face. The
    // root itself and contact at its far end contribute no volume to either probe.
    let depth = 0.01;
    let backing = backend.box3(overlap, width, depth).map_err(measure)?;
    let area = overlap * width;
    for z in [-thickness / 2.0 - depth, thickness / 2.0] {
        let frame = frame.compose(&Transform::translation(-overlap, -width / 2.0, z));
        let face = place(backend, backing, &frame).map_err(measure)?;
        let backed = backend.common_volume(rigid, face).map_err(measure)? / depth;
        if !(backed.is_finite() && backed >= area * (1.0 - 1e-6)) {
            return Err(fail(format!(
                "root is not embedded: host backs {backed:.6} mm² and requires {area:.6} mm² on each broad face"
            )));
        }
    }
    Ok(())
}

#[derive(Clone, Copy)]
pub(crate) struct LeafView {
    pub member: usize,
    pub host: ShapeId,
    pub host_span: Span,
    pub rigid: Handle,
    pub working: Handle,
}

/// Split only the posed leaf features out of the host's construction. The
/// finished relaxed solid is the reference for the root and gauge checks.
pub(crate) fn leaf_views(
    design: &Design,
    frames: &[Option<Transform>],
    general: &[GeneralPose],
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<Vec<LeafView>, Diagnostic> {
    let mut groups = std::collections::BTreeMap::<_, Vec<_>>::new();
    for p in general {
        if let super::general::Body::Leaf(leaf) = p.body {
            groups.entry(p.members.a).or_default().push((p, leaf));
        }
    }
    let mut views = Vec::new();
    for (member, leaves) in groups {
        let Some(&(first, lf)) = leaves.first() else {
            continue;
        };
        let fail = |why, code| first.diagnostic(design, why, code);
        let measure = |e: GeometryError| fail(e.message, "W0831");
        let host_span = design
            .shapes
            .get(lf.host.0)
            .ok_or_else(|| fail("leaf host source is unavailable".into(), "E0831"))?
            .span;
        let host = members
            .get(member)
            .copied()
            .flatten()
            .ok_or_else(|| fail("finished leaf host is unavailable".into(), "W0831"))?;
        if backend.connected_pieces(host).map_err(measure)? != 1 {
            return Err(fail(
                "integral leaf host prints as separate pieces".into(),
                "E0740",
            ));
        }
        // (Below, the leaf is measured by the surface that a fuse with its host takes away. A fuse may also weld the solids
        // of the host, and what that takes away is not the leaf's.)
        if !backend.valid_single_solid(host).map_err(measure)? {
            return Err(fail("the leaf host is not one valid solid".into(), "E0845"));
        }
        let host_frame = frames
            .get(member)
            .copied()
            .flatten()
            .ok_or_else(|| fail("integral leaf host placement is missing".into(), "W0831"))?;
        let mut scratch = design.clone();
        // Which nodes of `design` the added ones stand for, so that a face of the result still
        // names its maker there.
        let mut stands_for = Vec::new();
        let mut ns = Vec::new();
        for &(pose, leaf) in &leaves {
            let (base, _, _) = printed::trace(design, leaf.placed).ok_or_else(|| {
                fail(
                    "printed leaf construction frame is unavailable".into(),
                    "E0831",
                )
            })?;
            let [root, flexible] = design
                .shapes
                .get(base.0)
                .map(|n| n.inputs.as_slice())
                .unwrap_or_default()
            else {
                return Err(fail("printed leaf split is unavailable".into(), "E0831"));
            };
            // Carry the original rigid placement steps onto the embedded root
            // while substituting only this particular placed feature.
            let mut steps = Vec::new();
            let mut at = leaf.placed;
            for _ in 0..=design.shapes.len() {
                if at == base {
                    break;
                }
                let step = design.shapes.get(at.0).ok_or_else(|| {
                    fail("printed leaf placement step is missing".into(), "E0831")
                })?;
                steps.push(step);
                at = *step.inputs.first().ok_or_else(|| {
                    fail("printed leaf placement input is missing".into(), "E0831")
                })?;
            }
            let mut shape = *root;
            stands_for.push((shape, base));
            let mut path = vec![*flexible, base];
            for step in steps.into_iter().rev() {
                shape = scratch.add_shape(step.kind.clone(), step.span, vec![shape]);
                stands_for.push((shape, step.id));
                path.push(step.id);
            }
            // The path has come to `leaf.placed`, where this one starts.
            let up = printed::material_path(design, lf.host, leaf.placed);
            path.extend(up.into_iter().skip(1));
            let node = scratch
                .shapes
                .get_mut(leaf.placed.0)
                .ok_or_else(|| fail("printed leaf builder is missing".into(), "E0831"))?;
            node.kind = ShapeKind::Translate {
                dx: Quantity::mm(0.0),
                dy: Quantity::mm(0.0),
                dz: Quantity::mm(0.0),
            };
            node.inputs = vec![shape];
            ns.push((pose, leaf, *root, *flexible, path, node.span));
        }
        for node in &mut scratch.shapes {
            if node.kind == ShapeKind::Cut {
                node.kind = ShapeKind::CutOpt;
            }
        }
        let local = lower_shape_to(&scratch, backend, lf.host)
            .map_err(|d| {
                fail(
                    d.first().map_or_else(
                        || "could not build the rigid leaf host".into(),
                        |d| d.message.clone(),
                    ),
                    "W0831",
                )
            })?
            .0;
        crate::geom::origin::carry_over(&scratch, design, backend, &stands_for);
        let rigid = place(backend, local, &host_frame).map_err(measure)?;
        let mut reconstructed = rigid;
        let mut working = rigid;
        for (pose, leaf, root, flexible, path, span) in ns {
            let lower = |backend: &mut _, shape| {
                lower_shape_to(design, backend, shape)
                    .map(|r| r.0)
                    .map_err(|d| {
                        pose.diagnostic(
                            design,
                            d.first()
                                .map_or("leaf section lowering failed", |d| &d.message),
                            "W0831",
                        )
                    })
            };
            let flexible = lower(backend, flexible)?;
            let relaxed = place(backend, flexible, &pose.frame).map_err(measure)?;
            let root = lower(backend, root)?;
            let fixed = place(backend, root, &pose.frame).map_err(measure)?;
            let v = backend.volume(relaxed).map_err(measure)?;
            let eps = (v * 1e-7).max(1e-6);
            if v - backend.common_volume(host, relaxed).map_err(measure)? > eps {
                return Err(pose.diagnostic(
                    design,
                    "finished host removes material from the flexible gauge",
                    "E0736",
                ));
            }
            if backend
                .common_volume(reconstructed, relaxed)
                .map_err(measure)?
                > eps
            {
                return Err(pose.diagnostic(
                    design,
                    "other host material enters the flexible gauge",
                    "E0736",
                ));
            }
            prove_integral_root(
                backend,
                rigid,
                fixed,
                &pose.frame,
                [leaf.leaf.overlap, leaf.leaf.width, leaf.leaf.thickness],
                span,
            )?;
            let root_area = leaf.leaf.width * leaf.leaf.thickness;
            let (joined, section) =
                printed::join_section(backend, reconstructed, relaxed).map_err(measure)?;
            let surface_eps = (root_area * 1e-6).max(1e-6);
            if !section.is_finite() || (section - root_area).abs() > surface_eps {
                return Err(pose.diagnostic(design, format!(
                    "leaf root plane has {section:.6} mm² of shared face and requires the complete {root_area:.6} mm² section"
                ), "E0741"));
            }
            reconstructed = joined;
            let moving = pose.lower_world(design, backend)?;
            crate::geom::origin::reshaped(design, backend, &path, moving);
            working = backend.fuse(working, moving).map_err(measure)?;
        }
        // (What solids of the host share counts once, as in the common volume.)
        let a = crate::discharge::body_volume(backend, host).map_err(measure)?;
        let b = crate::discharge::body_volume(backend, reconstructed).map_err(measure)?;
        let common = backend
            .common_volume(host, reconstructed)
            .map_err(measure)?;
        let more = |whole: f64| whole - common > (whole * 1e-7).max(1e-6);
        if more(a.0.max(b.0)) {
            return Err(fail(
                "the integral leaf split does not reconstruct the finished relaxed host".into(),
                "E0736",
            ));
        }
        if more(a.1.max(b.1)) {
            return Err(fail(
                "whether the integral leaf split reconstructs the finished relaxed host is not \
                 known: what the solids of the host hold together is known only between two bounds"
                    .into(),
                "W0831",
            ));
        }
        if !backend.valid_single_solid(working).map_err(measure)? {
            return Err(fail(
                "working leaf and rigid host do not form one solid".into(),
                "E0845",
            ));
        }
        views.push(LeafView {
            member,
            host: lf.host,
            host_span,
            rigid,
            working,
        });
    }
    Ok(views)
}

pub(crate) fn apply_working_members(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: &mut Placements,
    working: bool,
    backend: &mut impl GeometryBackend,
) -> Result<(), Diagnostic> {
    if design.printed_leaves.is_empty() {
        return Ok(());
    }
    let members: Vec<_> = graph
        .parts
        .iter()
        .map(|p| crate::geom::placement_of(placements, p.shape))
        .collect();
    let poses = super::resolve_finished_poses(design, graph, solved, &members, backend);
    if let Some(d) = poses.diagnostics.into_iter().next() {
        return Err(d);
    }
    let views = leaf_views(
        design,
        &solved.placements,
        &poses.general,
        &members,
        backend,
    )?;
    let relaxed = (working && !views.is_empty()).then(|| placements.clone());
    for view in views {
        for (_, handle) in placements.iter_mut().filter(|(id, _)| *id == view.host) {
            *handle = if working { view.working } else { view.rigid };
        }
    }
    if let Some(relaxed) = relaxed {
        crate::geom::recompose_placed_unions(design, backend, &relaxed, placements);
    }
    Ok(())
}

/// Sub-intervals of a leaf clearance interval. Correlated obstacle travel
/// against the leaf is bounded per sub-interval.
const LEAF_CLEAR_STEPS: usize = 32;

/// Arc-length strips of the leaf in a clearance proof.
const LEAF_CLEAR_STRIPS: usize = 16;

/// Range of `v(λ) + o(λ)` over one sub-interval. `v` is monotone and `o` is
/// affine. Equal-direction parts reach their extremes together at the ends. Otherwise
/// the parts are bounded separately (a Minkowski sum).
fn correlated(v: [f64; 2], o: [f64; 2]) -> [f64; 2] {
    if (v[1] - v[0]) * (o[1] - o[0]) >= 0.0 {
        let ends = [v[0] + o[0], v[1] + o[1]];
        [ends[0].min(ends[1]), ends[0].max(ends[1])]
    } else {
        [
            v[0].min(v[1]) + o[0].min(o[1]),
            v[0].max(v[1]) + o[0].max(o[1]),
        ]
    }
}

fn hull(into: &mut [[f64; 2]; 3], add: [[f64; 2]; 3]) {
    for (r, a) in into.iter_mut().zip(add) {
        r[0] = r[0].min(a[0]);
        r[1] = r[1].max(a[1]);
    }
}

/// Clearance of a direct affine interval. All relative frames have the same
/// rotation. Between the two ends, pad height and obstacle offset move together
/// along one parameter λ ∈ [0, 1]. Each elastica station moves monotonically
/// with crown travel (x inward, z away from the pad) and along the span (x
/// outward, z away from the pad). So a box over the corner states of each
/// sub-interval covers a section strip over the whole range. It includes the
/// section's half-thickness turned by the largest tip angle, and the fitted-sweep
/// allowance. The pad is tested separately under its verified planar footprint,
/// which covers the crown's whole sliding range.
pub(crate) fn leaf_clear(
    backend: &mut impl GeometryBackend,
    leaf: Leaf,
    heights: [f64; 2],
    frames: [Transform; 2],
    obstacle: Handle,
    pad: bool,
) -> crate::geom::GeometryResult<bool> {
    let relative = frames[0].inverse().compose(&frames[1]);
    if !relative.rotation_is_identity() {
        return Ok(false);
    }
    let travel = relative.trans;
    let obstacle = place(backend, obstacle, &frames[0].inverse())?;
    let bounds = backend.measure_bbox(obstacle)?;
    // Most members of a large assembly are nowhere near this leaf.
    // Enclose the entire beam and tip at both ends of the translation
    // before constructing its much tighter elastica strip envelopes.
    let local = leaf.flexible_bounds();
    if (0..3).any(|i| {
        local.max[i] + travel[i].max(0.0) < bounds.min[i]
            || local.min[i] + travel[i].min(0.0) > bounds.max[i]
    }) {
        return Ok(!pad);
    }
    let [h0, h1] = heights;
    let steps = if h0 == h1 { 1 } else { LEAF_CLEAR_STEPS };
    let mut states = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let lambda = k as f64 / steps as f64;
        // An unsolvable state cannot be certified clear.
        let Some(bend) = leaf.bend(h0 + lambda * (h1 - h0)) else {
            return Ok(false);
        };
        let line = bend.centerline(leaf, LEAF_CLEAR_STRIPS);
        states.push((lambda, bend, line));
    }
    let max_angle = states
        .iter()
        .map(|(_, b, _)| b.tip_angle)
        .fold(0.0_f64, f64::max);
    let eps = (0.001 * leaf.length).max(0.005);
    let section_dx = 0.5 * leaf.thickness * max_angle.sin() + eps;
    let section_dz = 0.5 * leaf.thickness + eps;
    let empty = [[f64::INFINITY, f64::NEG_INFINITY]; 3];
    let mut strips = [empty; LEAF_CLEAR_STRIPS];
    let mut crown = empty;
    let mut stem = empty;
    let mut crown_x = [f64::INFINITY, f64::NEG_INFINITY];
    for pair in states.windows(2) {
        let [(l0, b0, c0), (l1, b1, c1)] = pair else {
            continue;
        };
        let o: [[f64; 2]; 3] = std::array::from_fn(|i| [l0 * travel[i], l1 * travel[i]]);
        let y = |half: f64| [-half + o[1][0].min(o[1][1]), half + o[1][0].max(o[1][1])];
        for (i, strip) in strips.iter_mut().enumerate() {
            let [xa, za] = correlated_station(c0[i], c1[i], &o);
            let [xb, zb] = correlated_station(c0[i + 1], c1[i + 1], &o);
            hull(
                strip,
                [
                    // The root plane bounds the flexible span (the overlap is host).
                    [
                        (xa[0].min(xb[0]) - section_dx).max(o[0][0].min(o[0][1])),
                        xa[1].max(xb[1]) + section_dx,
                    ],
                    y(0.5 * leaf.width + eps),
                    [za[0].min(zb[0]) - section_dz, za[1].max(zb[1]) + section_dz],
                ],
            );
        }
        // Tip x moves monotonically. The crown adds stem·sin ψ, which rises with
        // travel. The crown height `stem − travel` is affine, so its offset sum is exact.
        let (s0, s1) = (b0.tip_angle.sin(), b1.tip_angle.sin());
        let tip_x = correlated([b0.tip[0], b1.tip[0]], o[0]);
        let lo_x = b0.tip[0].min(b1.tip[0]) + leaf.stem * s0.min(s1);
        let hi_x = b0.tip[0].max(b1.tip[0]) + leaf.stem * s0.max(s1);
        crown_x = [crown_x[0].min(lo_x), crown_x[1].max(hi_x)];
        let crown_x_off = [lo_x + o[0][0].min(o[0][1]), hi_x + o[0][0].max(o[0][1])];
        let crown_z = [b0.crown[1] + o[2][0], b1.crown[1] + o[2][1]];
        let crown_z = [crown_z[0].min(crown_z[1]), crown_z[0].max(crown_z[1])];
        // The tip sits stem·cos ψ below the crown.
        let (k0, k1) = (b0.tip_angle.cos(), b1.tip_angle.cos());
        let tip_z = [
            crown_z[0] - leaf.stem * k0.max(k1),
            crown_z[1] - leaf.stem * k0.min(k1),
        ];
        // The crown sphere, then the stem cylinder between tip and crown. A
        // cylinder of radius r along n = (sin ψ, 0, cos ψ) reaches r·cos ψ in x,
        // r in y and r·sin ψ in z beyond its axis segment.
        let r = leaf.nose;
        hull(
            &mut crown,
            [
                [crown_x_off[0] - r, crown_x_off[1] + r],
                y(r),
                [crown_z[0] - r, crown_z[1] + r],
            ],
        );
        let reach_x = r * k0.max(k1);
        let reach_z = r * s0.max(s1);
        hull(
            &mut stem,
            [
                [
                    tip_x[0].min(crown_x_off[0]) - reach_x,
                    tip_x[1].max(crown_x_off[1]) + reach_x,
                ],
                y(r),
                [tip_z[0] - reach_z, crown_z[1] + reach_z],
            ],
        );
    }
    let mut occupied = |r: [[f64; 2]; 3]| {
        if (0..3).any(|i| r[i][1] <= bounds.min[i] || r[i][0] >= bounds.max[i]) {
            return Ok(false);
        }
        let [x, y, z] = std::array::from_fn(|i| r[i][1] - r[i][0]);
        let h = backend.box3(x, y, z)?;
        let h = place(
            backend,
            h,
            &Transform {
                trans: std::array::from_fn(|i| r[i][0]),
                ..Transform::IDENTITY
            },
        )?;
        Ok::<_, GeometryError>(backend.common_volume(obstacle, h)? > 1e-6)
    };
    for strip in strips {
        if occupied(strip)? {
            return Ok(false);
        }
    }
    if occupied(crown)? || (leaf.stem > 0.0 && occupied(stem)?) {
        return Ok(false);
    }
    if !pad {
        return Ok(true);
    }
    if (h0 - h1 - travel[2]).abs() > 1e-8 {
        return Ok(false);
    }
    let tol = SEAT_LINEAR_TOLERANCE;
    let [dx, dy] = [
        crown_x[1] - crown_x[0] + 2.0 * tol + travel[0].abs(),
        2.0 * tol + travel[1].abs(),
    ];
    let backing = backend.box3(dx, dy, tol)?;
    let backing = place(
        backend,
        backing,
        &Transform::translation(
            crown_x[0] - tol + travel[0].min(0.0),
            -tol + travel[1].min(0.0),
            h0,
        ),
    )?;
    Ok(backend.common_volume(obstacle, backing)? >= dx * dy * tol * (1.0 - 1e-6))
}

/// The `(x, z)` ranges of one centerline station over a sub-interval, with the
/// obstacle offsets `o` (per axis, at both ends).
fn correlated_station(a: [f64; 2], b: [f64; 2], o: &[[f64; 2]; 3]) -> [[f64; 2]; 2] {
    [
        correlated([a[0], b[0]], o[0]),
        correlated([a[1], b[1]], o[2]),
    ]
}
