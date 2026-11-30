//! [`ParamModel::evaluate`]: every number of the model at one parameter point.

use std::collections::BTreeMap;

use datum_core::param::ExprEval;

use super::*;

/// The numbers of one feature (or occurrence / connector) at the evaluated point.
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedFeature {
    /// `component/feature`, `occurrence <member name>` or `connector[i] <kind>`.
    pub site: String,
    pub construct: Construct,
    /// `(path, value)` per expression slot, in the model's walk order
    /// (`curves[0].corner.u`, `distance`, …).
    pub numbers: Vec<(String, Quantity)>,
}

/// Whether a guard holds at the evaluated point.
#[derive(Clone, Debug, PartialEq)]
pub enum GuardStatus {
    Holds,
    /// The point is outside the region the model describes (datum would decide
    /// differently there — re-export).
    Violated,
    /// The guard could not be evaluated there.
    Error(String),
}

/// A number that could not be evaluated, or a point entry that names no free parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct EvalIssue {
    pub site: String,
    pub error: String,
}

/// Every number of the model at one parameter point.
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedModel {
    /// Every parameter's value (free: given or default; derived: computed).
    pub params: BTreeMap<String, Quantity>,
    /// Per [`ParamModel::guards`] entry, index-aligned.
    pub guards: Vec<GuardStatus>,
    /// Every component's features (components in order, features in order), then every
    /// occurrence (depth-first) and every connector.
    pub features: Vec<EvaluatedFeature>,
    /// What could not be evaluated.
    pub issues: Vec<EvalIssue>,
}

impl EvaluatedModel {
    /// The value at `site` / `path`, if evaluated.
    pub fn number(&self, site: &str, path: &str) -> Option<Quantity> {
        self.features
            .iter()
            .find(|f| f.site == site)?
            .numbers
            .iter()
            .find(|(p, _)| p == path)
            .map(|(_, q)| *q)
    }

    /// Every number as `(site:path, value)`, in order.
    pub fn numbers(&self) -> impl Iterator<Item = (String, Quantity)> + '_ {
        self.features.iter().flat_map(|f| {
            f.numbers
                .iter()
                .map(move |(p, q)| (format!("{}:{p}", f.site), *q))
        })
    }

    /// Whether every guard holds and nothing failed to evaluate.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty() && self.guards.iter().all(|g| *g == GuardStatus::Holds)
    }
}

impl ParamModel {
    /// Every number of every feature, occurrence and connector with the FREE parameters
    /// bound to `point` (a missing one takes its default). An entry of `point` that names
    /// no free parameter — an unknown or a DERIVED one — is an issue (a derived
    /// parameter is computed, never set). Never panics: what fails is an issue.
    pub fn evaluate(&self, point: &BTreeMap<String, Quantity>) -> EvaluatedModel {
        let mut issues = Vec::new();
        let mut bound: BTreeMap<String, Quantity> = BTreeMap::new();
        for p in &self.params {
            if let ParamRole::Free { .. } = p.role {
                bound.insert(
                    p.name.clone(),
                    point.get(&p.name).copied().unwrap_or(p.default),
                );
            }
        }
        for name in point.keys() {
            if !bound.contains_key(name) {
                issues.push(EvalIssue {
                    site: format!("point {name}"),
                    error: match self.param(name) {
                        Some(_) => "a derived parameter is computed, not set".to_string(),
                        None => "names no parameter".to_string(),
                    },
                });
            }
        }
        let mut ev = ExprEval::new(&self.arena, &bound);
        let mut params = BTreeMap::new();
        for p in &self.params {
            let id = match p.role {
                ParamRole::Free { leaf } => leaf,
                ParamRole::Derived { expr } => expr,
            };
            match ev.value(id) {
                Ok(q) => {
                    params.insert(p.name.clone(), q);
                }
                Err(e) => issues.push(EvalIssue {
                    site: format!("parameter {}", p.name),
                    error: e.to_string(),
                }),
            }
        }
        let guards = self
            .guards
            .iter()
            .map(|g| match g.cond.evaluate(&mut ev) {
                Ok(b) if b == g.outcome => GuardStatus::Holds,
                Ok(_) => GuardStatus::Violated,
                Err(e) => GuardStatus::Error(e.to_string()),
            })
            .collect();
        let mut features = Vec::new();
        let mut record = |site: String,
                          construct: Construct,
                          exprs: Vec<(String, ExprId, ValueKind)>,
                          ev: &mut ExprEval<'_>,
                          issues: &mut Vec<EvalIssue>| {
            let mut numbers = Vec::with_capacity(exprs.len());
            for (path, id, _) in exprs {
                match ev.value(id) {
                    Ok(q) => numbers.push((path, q)),
                    Err(e) => issues.push(EvalIssue {
                        site: format!("{site}:{path}"),
                        error: e.to_string(),
                    }),
                }
            }
            features.push(EvaluatedFeature {
                site,
                construct,
                numbers,
            });
        };
        for c in &self.components {
            for f in &c.features {
                record(
                    format!("{}/{}", c.name, f.name),
                    f.kind.construct(),
                    feature_exprs(&f.kind),
                    &mut ev,
                    &mut issues,
                );
            }
        }
        for (_, name, occ) in walk_occurrences(self, MAX_OCCURRENCES) {
            record(
                format!("occurrence {name}"),
                Construct::Occurrence,
                placement_exprs(&occ.placement),
                &mut ev,
                &mut issues,
            );
        }
        for (i, c) in self.connectors.iter().enumerate() {
            record(
                format!("connector[{i}] {}", c.kind),
                Construct::Connector,
                connector_exprs(c),
                &mut ev,
                &mut issues,
            );
        }
        EvaluatedModel {
            params,
            guards,
            features,
            issues,
        }
    }
}
