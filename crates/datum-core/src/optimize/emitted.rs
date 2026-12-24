//! What a design emits: what the optimizer checks, builds and weighs. A shape that no `emit` names is no
//! part of it, even if it is the last one of the source.

use std::collections::BTreeSet;

use super::{DesignVolume, Figure, NoVolume};
use crate::assembly::{build_graph_for, member_display_names};
use crate::discharge::{
    body_volume, discharge_with, first_message, part_volume, DischargeOptions, DischargeReport,
    PartVolume,
};
use crate::eval::EmittedDeliverable;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::{Design, ShapeId};
use crate::part_plan::{base_name, plan_parts, reference_only};
use crate::pipeline::CompileResult;

/// Why a design that emits `reference(…)` geometry alone has no volume.
const ONLY_REFERENCES: &str = "all that is emitted is `reference(…)` geometry, which is not made";

pub(super) struct Emitted<'a> {
    design: &'a Design,
    emits: &'a [EmittedDeliverable],
}

/// What of it counts.
struct Counted {
    /// The deliverables that are made.
    parts: Vec<ShapeId>,
    /// The leaf members that are `reference(…)` geometry, which is not made.
    references: BTreeSet<ShapeId>,
    /// What was weighed and what was not, where that is not simply all of it.
    said: Option<String>,
}

impl<'a> Emitted<'a> {
    /// `None` where the source came to no design.
    pub fn of(result: &'a CompileResult) -> Option<Self> {
        Some(Emitted {
            design: result.design.as_ref()?,
            emits: &result.emits,
        })
    }

    pub fn has_obligations(&self) -> bool {
        !self.design.obligations.is_empty()
    }

    /// The obligations of the design, measured on what it emits. (Of several deliverables the one made
    /// last is the root, as `datum verify` has it: an assembly comes after its parts, whichever of them
    /// is emitted first.)
    pub fn discharge(&self, backend: &mut impl GeometryBackend) -> DischargeReport {
        let roots: Vec<ShapeId> = self.emits.iter().filter_map(|e| e.shape).collect();
        let scoped = roots.iter().max().map(|&last| self.design.scoped_to(last));
        let opts = DischargeOptions {
            roots,
            ..DischargeOptions::default()
        };
        discharge_with(scoped.as_ref().unwrap_or(self.design), backend, &opts)
    }

    /// Build every deliverable, as an export does. `Err` says what cannot be built, and why.
    pub fn build(&self, backend: &mut impl GeometryBackend) -> Result<Vec<Handle>, String> {
        let one = |emit: &EmittedDeliverable| {
            let built = match (emit.shape, emit.purchased(self.design)) {
                (Some(root), _) => {
                    crate::geom::lower(&self.design.scoped_to(root), backend).map_err(first_message)
                }
                (None, Some(bought)) => {
                    crate::geom::lower_standard_part(bought, backend).map_err(|e| e.message)
                }
                (None, None) => Err("it has no geometry".to_string()),
            };
            built.map_err(|why| match self.emits {
                [_] => why,
                _ => format!("`{}`: {why}", emit.name),
            })
        };
        self.emits.iter().map(one).collect()
    }

    /// What all of it holds together. A design that emits nothing that is made has the envelopes of its
    /// bought parts for it.
    pub fn volume(&self, backend: &mut impl GeometryBackend) -> Result<DesignVolume, NoVolume> {
        let built = self.build(backend).map_err(NoVolume::BuildFailed)?;
        let counted = self.counted();
        let measured = if counted.parts.is_empty() {
            let bought = self.emits.iter().zip(&built);
            let bought = bought.filter(|(emit, _)| emit.shape.is_none());
            let bought: Vec<Handle> = bought.map(|(_, &envelope)| envelope).collect();
            if bought.is_empty() {
                return Err(NoVolume::Unmeasured(ONLY_REFERENCES.to_string()));
            }
            envelopes(&bought, backend)
        } else {
            part_volume(self.design, &counted.parts, &counted.references, backend)
        };
        match measured {
            Ok(volume) => Ok(DesignVolume {
                solid: Figure {
                    low: volume.solid.0,
                    high: volume.solid.1,
                },
                least_made: volume.least_made,
                infill: volume.infill,
                weighed: counted.said,
            }),
            Err(why) if built.iter().any(|&h| backend.volume(h).is_ok()) => {
                Err(NoVolume::Unmeasured(why))
            }
            Err(_) => Err(NoVolume::Unavailable),
        }
    }

    /// What counts and, where that is not simply all of one deliverable, which things do and which do not.
    /// A machine in several poses counts once, by the rule of the export and the BOM
    /// ([`crate::part_plan::RepeatedPose`]). A bought part is of its own material: it counts no more than
    /// the screws of an assembly do. `reference(…)` geometry is not made.
    fn counted(&self) -> Counted {
        let plan = match self.emits {
            [_] => Default::default(),
            _ => plan_parts(self.design, self.emits),
        };
        let roots = self.emits.iter().filter_map(|emit| emit.shape);
        let references = reference_only(self.design, roots, |s| self.design.is_environment(s));
        let (mut parts, mut names) = (Vec::new(), Vec::new());
        let (mut bought, mut left) = (Vec::new(), Vec::new());
        for (i, emit) in self.emits.iter().enumerate() {
            let name = format!("`{}`", emit.name);
            match (emit.shape, plan.repeated_poses.iter().find(|p| p.emit == i)) {
                (None, _) => {
                    let name = format!("{name} (bought)");
                    bought.push(name.clone());
                    left.push(name);
                }
                (Some(root), None) => {
                    let (inside, all) = self.references_in(root, &references);
                    if all {
                        left.push(format!("{name} (reference geometry)"));
                        continue;
                    }
                    parts.push(root);
                    names.push(name);
                    for name in inside {
                        let name = format!("`{name}` (reference geometry)");
                        if !left.contains(&name) {
                            left.push(name);
                        }
                    }
                }
                (Some(_), Some(pose)) if pose.recounted.is_empty() => {
                    left.push(format!("{name} (the same machine in another pose)"));
                }
                (Some(_), Some(pose)) => {
                    parts.extend(&pose.recounted);
                    names.push(format!("the imported parts of {name}"));
                    left.push(format!(
                        "the rest of {name} (the same machine in another pose)"
                    ));
                }
            }
        }
        if parts.is_empty() {
            left.retain(|name| !bought.contains(name));
            names = bought;
        }
        let said = (self.emits.len() > 1 || !left.is_empty()).then(|| {
            let said = format!("weighed together: {}", names.join(", "));
            match left.is_empty() {
                true => said,
                false => format!("{said}; not weighed: {}", left.join(", ")),
            }
        });
        Counted {
            parts,
            references,
            said,
        }
    }

    /// The names of those of the `references` that the deliverable `root` holds, copies of one part under
    /// one name, and whether it holds nothing else.
    fn references_in(
        &self,
        root: ShapeId,
        references: &BTreeSet<ShapeId>,
    ) -> (BTreeSet<String>, bool) {
        if references.is_empty() {
            return (BTreeSet::new(), false);
        }
        let graph = build_graph_for(self.design, root);
        let names = member_display_names(self.design, &graph);
        let is_reference = |shape: ShapeId| references.contains(&shape);
        let inside = graph.parts.iter().zip(names);
        let inside = inside.filter(|(part, _)| is_reference(part.shape));
        (
            inside.map(|(_, name)| base_name(&name)).collect(),
            graph.parts.iter().all(|part| is_reference(part.shape)),
        )
    }
}

/// What the envelopes `built` hold, each on its own.
fn envelopes(built: &[Handle], backend: &mut impl GeometryBackend) -> Result<PartVolume, String> {
    let mut solid = (0.0, 0.0);
    for &envelope in built {
        let (low, high) = body_volume(backend, envelope).map_err(|e| e.message)?;
        solid = (solid.0 + low, solid.1 + high);
    }
    Ok(PartVolume {
        solid,
        least_made: solid.0,
        infill: None,
    })
}
