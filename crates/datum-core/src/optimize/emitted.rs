//! What a design emits: what the optimizer checks, builds and weighs. A shape that no `emit` names is no
//! part of it, even if it is the last one of the source.

use super::{DesignVolume, Figure, NoVolume};
use crate::discharge::{
    body_volume, discharge_with, first_message, part_volume, DischargeOptions, DischargeReport,
    PartVolume,
};
use crate::eval::EmittedDeliverable;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::{Design, ShapeId};
use crate::pipeline::CompileResult;

pub(super) struct Emitted<'a> {
    design: &'a Design,
    emits: &'a [EmittedDeliverable],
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

    /// What all of it holds together. A design that emits bought parts alone has their envelopes for it.
    pub fn volume(&self, backend: &mut impl GeometryBackend) -> Result<DesignVolume, NoVolume> {
        let built = self.build(backend).map_err(NoVolume::BuildFailed)?;
        let (parts, weighed) = self.weighed();
        let measured = if parts.is_empty() {
            envelopes(&built, backend)
        } else {
            part_volume(self.design, &parts, backend)
        };
        match measured {
            Ok(volume) => Ok(DesignVolume {
                solid: Figure {
                    low: volume.solid.0,
                    high: volume.solid.1,
                },
                least_made: volume.least_made,
                infill: volume.infill,
                weighed,
            }),
            Err(why) if built.iter().any(|&h| backend.volume(h).is_ok()) => {
                Err(NoVolume::Unmeasured(why))
            }
            Err(_) => Err(NoVolume::Unavailable),
        }
    }

    /// The parts that count and, where the design emits several things, which ones they are. A machine in
    /// several poses counts once, by the rule of the export and the BOM
    /// ([`crate::part_plan::RepeatedPose`]). A bought part is of its own material: it counts no more than
    /// the screws of an assembly do.
    fn weighed(&self) -> (Vec<ShapeId>, Option<String>) {
        let plan = match self.emits {
            [_] => Default::default(),
            _ => crate::part_plan::plan_parts(self.design, self.emits),
        };
        let (mut parts, mut names, mut left) = (Vec::new(), Vec::new(), Vec::new());
        for (i, emit) in self.emits.iter().enumerate() {
            let name = format!("`{}`", emit.name);
            match (emit.shape, plan.repeated_poses.iter().find(|p| p.emit == i)) {
                (None, _) => left.push(format!("{name} (bought)")),
                (Some(root), None) => {
                    parts.push(root);
                    names.push(name);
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
        if self.emits.len() < 2 {
            return (parts, None);
        }
        if parts.is_empty() {
            // (Bought parts alone.)
            std::mem::swap(&mut names, &mut left);
        }
        let mut said = format!("weighed together: {}", names.join(", "));
        if !left.is_empty() {
            said = format!("{said}; not weighed: {}", left.join(", "));
        }
        (parts, Some(said))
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
