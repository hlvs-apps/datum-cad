//! [`compare_with_datum`]: datum's own build of a design vs the replay of its model, at a
//! list of parameter points, on the SAME backend.

use std::collections::BTreeMap;
use std::fmt;

use datum_core::geom::{lower_shape_to, placement_of, GeometryBackend, GeometryResult, Handle};
use datum_core::ir::{Design, ShapeId};
use datum_core::param::compile_parametric;
use datum_core::pipeline::CompileInput;

use super::{replay, Replayed};
use crate::model::{ComponentId, OccPath, ParamModel, Quantity};
use crate::target::Scope;

/// The relative tolerance of a replay check: a quantity agrees when it differs by at most
/// this fraction of its scale (see [`Measures::differences`]).
pub const REPLAY_TOLERANCE: f64 = 1e-6;

/// What a check compares of one shape (mm, mm², mm³).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measures {
    pub volume: f64,
    pub area: f64,
    /// The tight axis-aligned bounding box.
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    /// The volumetric centroid.
    pub centroid: [f64; 3],
}

/// The [`Measures`] of `h`: [`GeometryBackend::volume`], [`GeometryBackend::surface_area`],
/// [`GeometryBackend::measure_bbox_tight`] and [`GeometryBackend::centroid`].
pub fn measure<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    h: Handle,
) -> GeometryResult<Measures> {
    let bb = backend.measure_bbox_tight(h)?;
    Ok(Measures {
        volume: backend.volume(h)?,
        area: backend.surface_area(h)?,
        bbox_min: bb.min,
        bbox_max: bb.max,
        centroid: backend.centroid(h)?,
    })
}

const AXES: [&str; 3] = ["x", "y", "z"];
const QUANTITIES: [&str; 11] = [
    "volume",
    "area",
    "bbox.min.x",
    "bbox.min.y",
    "bbox.min.z",
    "bbox.max.x",
    "bbox.max.y",
    "bbox.max.z",
    "centroid.x",
    "centroid.y",
    "centroid.z",
];

impl Measures {
    /// The bounding box's diagonal (mm).
    pub fn diagonal(&self) -> f64 {
        (0..3)
            .map(|i| (self.bbox_max[i] - self.bbox_min[i]).powi(2))
            .sum::<f64>()
            .sqrt()
    }

    /// Every quantity of `replay` against `self` (datum's): `(name, datum, replay,
    /// relative difference)`. The volume and the area are relative to their own value, a
    /// coordinate (box, centroid) to datum's bounding-box diagonal — a centroid at 0 has
    /// no scale of its own.
    pub fn differences(&self, replay: &Measures) -> Vec<(&'static str, f64, f64, f64)> {
        let len = self.diagonal().max(1e-12);
        let rel = |d: f64, r: f64, s: f64| (r - d).abs() / s;
        let mut out = vec![
            (
                QUANTITIES[0],
                self.volume,
                replay.volume,
                rel(self.volume, replay.volume, self.volume.abs().max(1e-12)),
            ),
            (
                QUANTITIES[1],
                self.area,
                replay.area,
                rel(self.area, replay.area, self.area.abs().max(1e-12)),
            ),
        ];
        let coords = [
            (self.bbox_min, replay.bbox_min, 2),
            (self.bbox_max, replay.bbox_max, 5),
            (self.centroid, replay.centroid, 8),
        ];
        for (d, r, at) in coords {
            for i in 0..3 {
                debug_assert!(QUANTITIES[at + i].ends_with(AXES[i]));
                out.push((QUANTITIES[at + i], d[i], r[i], rel(d[i], r[i], len)));
            }
        }
        out
    }

    /// The largest relative difference of [`Self::differences`] — NaN when any quantity is
    /// not a number (a NaN measure is never a match: `f64::max` would drop it).
    pub fn max_difference(&self, replay: &Measures) -> f64 {
        self.differences(replay)
            .into_iter()
            .map(|(_, _, _, r)| r)
            .fold(0.0, |worst, r| {
                if r.is_nan() || worst.is_nan() {
                    f64::NAN
                } else {
                    worst.max(r)
                }
            })
    }
}

/// The datum design a model is checked against: the source and the part function (`None`:
/// the first `emit` of `fn main`), compiled with [`compile_parametric`] — the parameters
/// pinned exactly as `datum configure --set` pins them.
#[derive(Clone, Copy, Debug)]
pub struct DatumSource<'a> {
    pub input: CompileInput<'a>,
    pub function: Option<&'a str>,
}

/// Which datum shape each model component (and, optionally, occurrence) is.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DatumMapping {
    /// Component ↔ the IR shape of the part's root in its OWN modeling frame (what
    /// `datum export` writes): compared with the replayed component's shape.
    pub components: Vec<(ComponentId, ShapeId)>,
    /// Occurrence ↔ the IR member shape whose PLACED handle the lowering of the design's
    /// deliverable root records ([`datum_core::geom::Placements`]: datum's solved pose):
    /// compared with the replayed occurrence.
    pub occurrences: Vec<(OccPath, ShapeId)>,
    /// Occurrence ↔ the NAME of a hardware item of datum's assembled STEP (a bolted
    /// fastener's envelope, a panel nut, or an operating spring — the placement
    /// `datum assembly -o` writes): compared with the replayed occurrence.
    pub hardware: Vec<(OccPath, String)>,
}

/// One comparison: datum's and the replay's measures of one site at one point — or why
/// there are none.
#[derive(Clone, Debug, PartialEq)]
pub struct Comparison {
    /// The index into the points.
    pub point: usize,
    /// `component <name>`, `occurrence <member name>`, or the step that failed for the
    /// whole point (`datum`, `replay`).
    pub site: String,
    /// `(datum, replay)`.
    pub outcome: Result<(Measures, Measures), String>,
}

/// One disagreement of a check.
#[derive(Clone, Debug, PartialEq)]
pub enum Deviation {
    /// A quantity differs by more than [`REPLAY_TOLERANCE`].
    Differs {
        point: usize,
        site: String,
        quantity: &'static str,
        datum: f64,
        replay: f64,
        relative: f64,
    },
    /// Nothing could be compared: datum did not compile / lower, the replay failed, a
    /// measurement failed, or the mapping does not hold at the point.
    Failed {
        point: usize,
        site: String,
        message: String,
    },
}

impl fmt::Display for Deviation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Deviation::Differs {
                point,
                site,
                quantity,
                datum,
                replay,
                relative,
            } => write!(
                f,
                "point {point}, {site}: {quantity} datum {datum} vs replay {replay} \
                 (relative {relative:.3e})"
            ),
            Deviation::Failed {
                point,
                site,
                message,
            } => write!(f, "point {point}, {site}: {message}"),
        }
    }
}

fn diagnostics(ds: &[datum_core::diag::Diagnostic]) -> String {
    let l: Vec<String> = ds
        .iter()
        .filter(|d| d.severity == datum_core::diag::Severity::Error)
        .map(|d| match &d.code {
            Some(c) => format!("{c}: {}", d.message),
            None => d.message.clone(),
        })
        .collect();
    l.join("; ")
}

/// The structure the mapping was made for: the shape count and each mapped shape's kind.
fn structure(
    design: &Design,
    ids: &[ShapeId],
) -> (
    usize,
    Vec<Option<std::mem::Discriminant<datum_core::ir::ShapeKind>>>,
) {
    (
        design.shapes.len(),
        ids.iter()
            .map(|s| {
                design
                    .shapes
                    .get(s.0)
                    .map(|sh| std::mem::discriminant(&sh.kind))
            })
            .collect(),
    )
}

/// Every comparison of [`compare_with_datum`], whether it agrees or not.
pub fn check_against_datum<B: GeometryBackend>(
    model: &ParamModel,
    source: DatumSource<'_>,
    mapping: &DatumMapping,
    points: &[BTreeMap<String, Quantity>],
    backend: &mut B,
) -> Vec<Comparison> {
    let mut out = Vec::new();
    let failed = |point: usize, site: &str, message: String| Comparison {
        point,
        site: site.to_string(),
        outcome: Err(message),
    };
    let ids: Vec<ShapeId> = mapping
        .components
        .iter()
        .map(|(_, s)| *s)
        .chain(mapping.occurrences.iter().map(|(_, s)| *s))
        .collect();
    // The mapping names shapes of the DEFAULT point's IR: a point whose IR is built
    // differently (a structural change) cannot be compared through it.
    let reference = compile_parametric(source.input, source.function, &BTreeMap::new());
    let reference = reference.design.as_ref().map(|d| structure(d, &ids));
    for (pi, point) in points.iter().enumerate() {
        let pc = compile_parametric(source.input, source.function, point);
        let Some(design) = pc.design.as_ref() else {
            out.push(failed(
                pi,
                "datum",
                format!("does not compile here: {}", diagnostics(&pc.diagnostics)),
            ));
            continue;
        };
        if reference.as_ref() != Some(&structure(design, &ids)) {
            out.push(failed(
                pi,
                "datum",
                "the IR here is built differently from the default point's (a structural \
                 change): the mapping's shape ids do not hold"
                    .to_string(),
            ));
            continue;
        }
        // A model with the target's own ISO threads reproduces datum's PLAIN view (each
        // thread its plain cylinder / bore; the thread feature cuts nothing in a replay).
        let plain;
        let design = if model.threads == crate::model::ThreadMode::Iso {
            plain = datum_core::printed_thread::plain_view(design);
            &plain
        } else {
            design
        };
        let mark = backend.arena_mark();
        let replayed = replay(model, point, &Scope::Assembly, backend);
        match replayed {
            Err(e) => out.push(failed(pi, "replay", e.to_string())),
            Ok(r) => compare_point(model, design, pc.root, mapping, &r, pi, backend, &mut out),
        }
        // The measures are values: release every shape this point built.
        let _ = backend.arena_truncate(mark);
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn compare_point<B: GeometryBackend>(
    model: &ParamModel,
    design: &Design,
    root: Option<ShapeId>,
    mapping: &DatumMapping,
    replayed: &Replayed,
    point: usize,
    backend: &mut B,
    out: &mut Vec<Comparison>,
) {
    let mut both = |site: String,
                    datum: Result<Handle, String>,
                    rep: Result<Handle, String>,
                    backend: &mut B| {
        let outcome = datum.and_then(|d| {
            let r = rep?;
            let dm = measure(backend, d).map_err(|e| format!("measuring datum's shape: {e}"))?;
            let rm = measure(backend, r).map_err(|e| format!("measuring the replay: {e}"))?;
            Ok((dm, rm))
        });
        out.push(Comparison {
            point,
            site,
            outcome,
        });
    };
    for (cid, sid) in &mapping.components {
        let name = model
            .component(*cid)
            .map(|c| c.name.clone())
            .unwrap_or_else(|| format!("#{}", cid.0));
        let datum = lower_shape_to(design, backend, *sid)
            .map(|(h, _)| h)
            .map_err(|d| format!("datum does not lower shape #{}: {}", sid.0, diagnostics(&d)));
        let rep = replayed
            .component(*cid)
            .and_then(|c| c.shape)
            .ok_or_else(|| "the replayed component has no body".to_string());
        both(format!("component {name}"), datum, rep, backend);
    }
    if mapping.occurrences.is_empty() && mapping.hardware.is_empty() {
        return;
    }
    let placements = match root {
        Some(r) => lower_shape_to(design, backend, r)
            .map(|(_, p)| p)
            .map_err(|d| format!("datum does not lower its root: {}", diagnostics(&d))),
        None => Err("datum's design has no deliverable root".to_string()),
    };
    for (path, sid) in &mapping.occurrences {
        let occ = replayed.occurrence(path);
        let site = match occ {
            Some(o) => format!("occurrence {}", o.name),
            None => format!("occurrence {:?}", path.0),
        };
        let datum = placements.clone().and_then(|p| {
            placement_of(&p, *sid)
                .ok_or_else(|| format!("datum places no member built from shape #{}", sid.0))
        });
        let rep = occ
            .and_then(|o| o.placed)
            .ok_or_else(|| "the replay placed no body there".to_string());
        both(site, datum, rep, backend);
    }
    if mapping.hardware.is_empty() {
        return;
    }
    // datum's hardware at this point: every fastener and panel nut where the assembled STEP
    // puts it.
    let hardware = match (root, placements) {
        (Some(r), Ok(_)) if !design.spring_sites.is_empty() => {
            let scoped = design.scoped_to(r);
            let graph = datum_core::assembly::build_graph_for(&scoped, r);
            let solved = datum_core::assembly::solve(&scoped, &graph);
            datum_core::assembly_export::plan_assembly_export(&scoped, &graph, &solved, backend)
                .map(|p| {
                    p.items
                        .into_iter()
                        .skip(p.members)
                        .map(|i| (i.name, i.handle))
                        .collect()
                })
                .map_err(|d| format!("datum does not plan its assembly: {}", diagnostics(&d)))
        }
        (Some(r), Ok(p)) => {
            let graph = datum_core::assembly::build_graph_for(design, r);
            let solved = datum_core::assembly::solve(design, &graph);
            let names = datum_core::assembly::member_display_names(design, &graph);
            datum_core::assembly_export::place_hardware(design, &graph, &solved, &p, names, backend)
                .map(|(f, n)| {
                    f.into_iter()
                        .chain(n)
                        .map(|i| (i.name, i.handle))
                        .collect::<Vec<_>>()
                })
                .map_err(|d| format!("datum does not place its hardware: {}", diagnostics(&d)))
        }
        (_, Err(e)) => Err(e),
        (None, _) => Err("datum's design has no deliverable root".to_string()),
    };
    for (path, name) in &mapping.hardware {
        let occ = replayed.occurrence(path);
        let site = format!("occurrence {name}");
        let datum = hardware.clone().and_then(|h| {
            h.iter()
                .find(|(n, _)| n == name)
                .map(|(_, h)| *h)
                .ok_or_else(|| format!("datum's assembled STEP has no item `{name}`"))
        });
        let rep = occ
            .and_then(|o| o.placed)
            .ok_or_else(|| "the replay placed no body there".to_string());
        both(site, datum, rep, backend);
    }
}

/// Check `model` against datum's own build of `source` at every point (free parameters
/// by name; an empty point is the default): datum compiled with the parameters pinned
/// ([`compile_parametric`]) and each mapped shape lowered ([`lower_shape_to`]; an
/// occurrence: the placed member of the root's lowering), the model replayed
/// ([`replay`], [`Scope::Assembly`]) on the SAME backend, both measured ([`measure`]).
/// Returns every quantity off by more than [`REPLAY_TOLERANCE`] and every step that
/// failed — empty when the model reproduces datum. The shapes each point built are
/// released afterwards ([`GeometryBackend::arena_truncate`]).
pub fn compare_with_datum<B: GeometryBackend>(
    model: &ParamModel,
    source: DatumSource<'_>,
    mapping: &DatumMapping,
    points: &[BTreeMap<String, Quantity>],
    backend: &mut B,
) -> Vec<Deviation> {
    deviations(&check_against_datum(
        model, source, mapping, points, backend,
    ))
}

/// The [`Deviation`]s of a list of comparisons: every quantity off by more than
/// [`REPLAY_TOLERANCE`] and every comparison that failed.
pub fn deviations(comparisons: &[Comparison]) -> Vec<Deviation> {
    let mut out = Vec::new();
    for c in comparisons {
        match &c.outcome {
            Err(message) => out.push(Deviation::Failed {
                point: c.point,
                site: c.site.clone(),
                message: message.clone(),
            }),
            Ok((d, r)) => {
                for (quantity, datum, replay, relative) in d.differences(r) {
                    if relative.is_nan() || relative > REPLAY_TOLERANCE {
                        out.push(Deviation::Differs {
                            point: c.point,
                            site: c.site.clone(),
                            quantity,
                            datum,
                            replay,
                            relative,
                        });
                    }
                }
            }
        }
    }
    out
}
