//! Static assembly equilibrium in N, mm and MPa. FieldCraft integrates the quadratic
//! tetrahedra and eliminates the fixture and tie equations. Contact tractions and bolt
//! tensions act on the two bodies with equal, opposite consistent nodal forces.
use super::*;
use crate::case::ResolvedCase;
use fieldcraft_fem::{DofLayout, DofSet, Elasticity, Formulation, Solid, ThermalStrain};
use fieldcraft_model::ElementKind;
use fieldcraft_solver::constraints::{Budget, Reduction, Row, Source};
use fieldcraft_solver::ordering::{fill_reducing_order, nested_dissection};
use fieldcraft_solver::sparse::{add_block, Csr, NodeGraph};
use rayon::prelude::*;
use std::collections::BTreeSet;

mod contact;
mod tie;
use contact::{Bolt, ContactPoint, Interaction};

pub(super) struct StepResults {
    pub(super) displacement: Vec<Vec3>,
    pub(super) ip_stress: Vec<[[f64; 6]; 4]>,
    pub(super) contact: Vec<(u32, u8, f64)>,
    pub(super) bolt_force: Vec<Option<f64>>,
}

fn solver_error(error: impl std::fmt::Display) -> FemError {
    FemError::SolverFailed {
        detail: error.to_string(),
    }
}

/// A thermal strain is internal to the printed screw's free shank. Its nodal equivalent
/// enters equilibrium and the same strain is subtracted when recovering its stresses.
struct MaterialField {
    groups: Vec<Elasticity>,
    element_group: Vec<usize>,
    delta: Vec<Option<f64>>,
}

impl MaterialField {
    fn new(model: &Model, problem: &AssemblyProblem<'_>) -> Result<Self, FemError> {
        let mut groups = Vec::new();
        let mut element_group = Vec::with_capacity(model.mesh.elements.len());
        for (mesh, body) in model.bodies.iter().zip(&problem.bodies) {
            let mut used = BTreeMap::new();
            for level in mesh.levels.iter().copied() {
                let key = if let Some(&key) = used.get(&level) {
                    key
                } else {
                    let young = body.material.youngs_modulus
                        * body.print.stiffness_ratio(level_fraction(level));
                    let d = fieldcraft_fem::material::isotropic(young, body.material.poisson_ratio)
                        .map_err(solver_error)?;
                    let key = groups.len();
                    groups.push(d);
                    used.insert(level, key);
                    key
                };
                element_group.push(key);
            }
        }
        let mut delta = vec![None; model.mesh.elements.len()];
        for screw in &model.fasteners {
            for &el in &screw.shank {
                delta[el] = screw.delta_t;
            }
        }
        Ok(Self {
            groups,
            element_group,
            delta,
        })
    }

    fn thermal(&self, el: usize, fraction: f64) -> Option<ThermalStrain> {
        self.delta[el].map(|dt| ThermalStrain {
            alpha: [PRELOAD_ALPHA; 3],
            delta: vec![fraction * dt; 10],
        })
    }

    fn elasticity(&self, el: usize) -> &Elasticity {
        &self.groups[self.element_group[el]]
    }
}

fn tie_rows(
    model: &Model,
    problem: &AssemblyProblem<'_>,
    fixed: &[bool],
) -> Result<Vec<Row<'static>>, FemError> {
    // Keep one interpolation per secondary node, including nodes on a fixture.
    let mut bindings = BTreeMap::new();
    let mut bind = |slave: &[usize], master: &[usize], tolerance: f64| -> Result<(), FemError> {
        let surface = tie::Surface::new(model, master, tolerance);
        let nodes = slave
            .iter()
            .flat_map(|&k| model.facets[k].nodes)
            .collect::<BTreeSet<_>>();
        for (index, n) in nodes.into_iter().enumerate() {
            if index % 128 == 0 {
                fieldcraft_model::progress::check().map_err(solver_error)?;
            }
            if bindings.contains_key(&n) {
                continue;
            }
            if let Some(binding) = surface.project(model.mesh.nodes[n as usize]) {
                bindings.insert(n, binding);
            }
        }
        Ok(())
    };
    for i in model.interfaces.iter().filter(|i| i.tied) {
        bind(&i.slave, &i.master, 2.0 * problem.contact_distance)?;
    }
    for (f, p) in problem.fasteners.iter().zip(&model.fasteners) {
        if matches!(f.kind, FastenerKind::PrintedScrew { .. }) {
            bind(&p.zone_a, &p.zone_b, f.tie_tolerance)?;
        }
    }
    let mut rows = Vec::with_capacity(3 * bindings.len());
    // Eliminate free secondary translations first so they keep their intended
    // pivots. A fixed secondary still constrains the master interpolation.
    // FieldCraft pivots on a free master term or drops a redundant equation.
    let is_fixed = |n: u32| fixed[n as usize];
    let free = bindings.iter().filter(|(n, _)| !is_fixed(**n));
    let held = bindings.iter().filter(|(n, _)| is_fixed(**n));
    for (&n, &(master, w)) in free.chain(held) {
        for d in 0..3 {
            let pivot = n as usize * 3 + d;
            let mut terms = vec![(pivot, 1.0)];
            terms.extend(
                master
                    .iter()
                    .zip(w)
                    .filter(|(_, v)| v.abs() > 1e-14)
                    .map(|(&m, v)| (3 * m as usize + d, -v)),
            );
            rows.push(Row {
                terms,
                pivot,
                coupling: "assembly interface",
                source: Source::Tie,
            });
        }
    }
    Ok(rows)
}

struct System<'a> {
    model: &'a Model,
    field: MaterialField,
    /// Condensed elastic stiffness and loads, invariant across all increments.
    k: Csr,
    /// Full pattern on contact nodes only; its reduced entries index the full
    /// reduced stiffness matrix through `scatter` in the same fixed order.
    contact_pattern: Csr,
    scatter: Vec<usize>,
    external: Vec<f64>,
    thermal: Vec<f64>,
    reduce: Reduction,
    points: Vec<ContactPoint>,
    bolts: Vec<Bolt>,
    max_factor_entries: usize,
}

impl<'a> System<'a> {
    fn new(
        model: &'a Model,
        problem: &AssemblyProblem<'_>,
        resolved: &ResolvedCase,
        h: f64,
    ) -> Result<Self, FemError> {
        let field = MaterialField::new(model, problem)?;
        let mut points = contact::points(model, problem, h)?;
        let mut bolts = contact::bolts(model, problem)?;
        let n = model.mesh.nodes.len();
        let layout = DofLayout::uniform(0..n as u32, DofSet::TRANSLATIONS);
        let interactions = points
            .iter()
            .map(|p| p.map.nodes.as_ref())
            .chain(bolts.iter().map(|b| b.map.nodes.as_ref()))
            .collect::<BTreeSet<_>>();
        // A bolt's bearing and thread area create a dense low-rank nodal block.
        // Bound its size before allocating adjacency (quadratic in bearing nodes).
        let limits = fieldcraft_solver::Limits::default();
        if interactions.iter().any(|nodes| {
            nodes.len().saturating_mul(3).saturating_pow(2) > limits.max_factor_entries / 2
        }) {
            return Err(solver_error(
                "assembly coupling exceeds sparse stiffness storage limit",
            ));
        }
        let graph = NodeGraph::new(n, model.mesh.elements.iter().map(|e| e.map(|n| n as usize)))
            .with_blocks(interactions.iter().copied());
        let entries = graph.entries(&layout);
        if entries > limits.max_factor_entries / 2 {
            return Err(solver_error(format!(
                "assembly stiffness needs {entries} sparse entries"
            )));
        }
        let order = if datum_cudss::prefers_gpu(n.saturating_mul(3)) {
            nested_dissection(&model.mesh.nodes, &graph.adjacency)
        } else {
            fill_reducing_order(&model.mesh.nodes, &graph.adjacency)
        };
        let budget = Budget {
            max_bytes: limits.max_factor_entries.saturating_mul(8),
            pattern_entries: entries,
            matrices: 1,
        };
        let reduce = Reduction::new(
            &layout,
            std::iter::empty(),
            &order,
            &tie_rows(model, problem, &resolved.fixed)?,
            |_| {
                Ok(resolved
                    .fixed
                    .iter()
                    .flat_map(|fixed| [fixed.then_some(0.0); 3])
                    .collect())
            },
            budget,
        )
        .map_err(solver_error)?;
        let mut k = graph.zero_matrix(&layout);
        let mut thermal = vec![0.0; k.n];
        for (batch, elements) in model.mesh.elements.chunks(256).enumerate() {
            fieldcraft_model::progress::check().map_err(solver_error)?;
            let contributions: Result<Vec<_>, FemError> = elements
                .par_iter()
                .enumerate()
                .map(|(index, e)| {
                    let i = batch * 256 + index;
                    let xyz = e.map(|n| model.mesh.nodes[n as usize]);
                    let el = Solid::new(ElementKind::Tet10, &xyz, Formulation::Full)
                        .map_err(solver_error)?;
                    let d = field.elasticity(i);
                    let local = el.stiffness(d).map_err(solver_error)?;
                    let load = field
                        .thermal(i, 1.0)
                        .map(|t| el.thermal_load(d, &t))
                        .transpose()
                        .map_err(solver_error)?;
                    Ok((local, load))
                })
                .collect();
            for (e, (local, load)) in elements.iter().zip(contributions?) {
                let nodes = e.map(|n| n as usize);
                add_block(&mut k, &layout, &nodes, DofSet::TRANSLATIONS, &local.data)
                    .map_err(solver_error)?;
                if let Some(load) = load {
                    for (n, f) in nodes.into_iter().zip(load) {
                        for d in 0..3 {
                            thermal[3 * n + d] += f[d];
                        }
                    }
                }
            }
        }
        let mut external = vec![0.0; k.n];
        for &(n, f) in &resolved.nodal_forces {
            for d in 0..3 {
                external[3 * n as usize + d] += f[d];
            }
        }
        let contact_pattern = NodeGraph::new(n, interactions.iter().copied()).zero_matrix(&layout);
        drop(interactions);
        let mut offsets = BTreeMap::new();
        for m in points
            .iter_mut()
            .map(|p| &mut p.map)
            .chain(bolts.iter_mut().map(|b| &mut b.map))
        {
            m.prepare(&contact_pattern, &mut offsets)?;
        }
        let [base] = reduce.reduce([&k]).map_err(solver_error)?;
        drop(k);
        let [local] = reduce.reduce([&contact_pattern]).map_err(solver_error)?;
        let mut scatter = Vec::with_capacity(local.val.len());
        for r in 0..local.n {
            let base_cols = base.row(r).0;
            for c in local.row(r).0 {
                let col = base_cols
                    .binary_search(c)
                    .map_err(|_| solver_error("missing contact column in assembly stiffness"))?;
                scatter.push(base.ptr[r] + col);
            }
        }
        let external = reduce.restrict(&external);
        let thermal = reduce.restrict(&thermal);
        Ok(Self {
            model,
            field,
            k: base,
            contact_pattern,
            scatter,
            external,
            thermal,
            reduce,
            points,
            bolts,
            max_factor_entries: limits.max_factor_entries,
        })
    }

    fn result(
        &self,
        state: &State,
        stage: StageLoad,
        pre_length: &[f64],
        n_fasteners: usize,
    ) -> Result<StepResults, FemError> {
        let u = self.reduce.expand(&state.q, true);
        let displacement = u.as_chunks::<3>().0.to_vec();
        let mut ip_stress = Vec::with_capacity(self.model.mesh.elements.len());
        for (batch, elements) in self.model.mesh.elements.chunks(256).enumerate() {
            fieldcraft_model::progress::check().map_err(solver_error)?;
            let tensors: Result<Vec<_>, FemError> = elements
                .par_iter()
                .enumerate()
                .map(|(index, e)| {
                    let i = batch * 256 + index;
                    let xyz = e.map(|n| self.model.mesh.nodes[n as usize]);
                    let ue = e.map(|n| displacement[n as usize]);
                    let el = Solid::new(ElementKind::Tet10, &xyz, Formulation::Full)
                        .map_err(solver_error)?;
                    let points = el
                        .stresses_with(
                            self.field.elasticity(i),
                            &ue,
                            self.field.thermal(i, stage.thermal).as_ref(),
                        )
                        .map_err(solver_error)?;
                    let [a, b, c, d] = points.as_slice() else {
                        return Err(solver_error("Tet10 recovery requires four Gauss points"));
                    };
                    let stress = [a.stress, b.stress, c.stress, d.stress];
                    if stress.iter().flatten().any(|v| !v.is_finite()) {
                        return Err(solver_error("non-finite Tet10 integration-point stress"));
                    }
                    Ok(stress)
                })
                .collect();
            ip_stress.extend(tensors?);
        }
        let contact = self
            .points
            .iter()
            .map(|p| {
                let pressure = p.pressure(p.map.displacement(&u));
                (p.face.0, p.face.1, pressure)
            })
            .collect();
        let balance = (stage.preloading && self.bolts.iter().any(|b| b.preload > 0.0)).then(|| {
            self.residual(&state.q, stage, &state.slip, pre_length, None)
                .0
        });
        let mut bolt_force = vec![None; n_fasteners];
        for (i, b) in self.bolts.iter().enumerate() {
            // Report the same axial force law used in the equilibrium residual.
            bolt_force[b.fastener] = if stage.preloading && b.preload > 0.0 {
                // In the tightening step the length DOF is statically condensed:
                // recover the transmitted force from virtual work of all *other*
                // forces against a unit tension on this pair of bearing surfaces.
                balance.as_ref().and_then(|residual| {
                    let (applied, axis, _) = b.force(&u, true, stage.thermal, pre_length[i]);
                    let mut unit = vec![0.0; u.len()];
                    b.map
                        .scatter(&Interaction::axial(axis, 1.0, 0.0, 0.0), &mut unit, None);
                    let unit = self.reduce.restrict(&unit);
                    let weight = unit.iter().map(|g| g * g).sum::<f64>();
                    let other = unit
                        .iter()
                        .zip(residual)
                        .map(|(g, r)| g * (r - applied * g))
                        .sum::<f64>();
                    (weight > 0.0).then(|| -other / weight)
                })
            } else {
                Some(
                    b.force(&u, stage.preloading, stage.thermal, pre_length[i])
                        .0,
                )
            };
        }
        Ok(StepResults {
            displacement,
            ip_stress,
            contact,
            bolt_force,
        })
    }
}

#[derive(Clone, Copy)]
struct StageLoad {
    thermal: f64,
    external: f64,
    preloading: bool,
}

struct State {
    q: Vec<f64>,
    /// Committed irreversible tangential slip at the contact quadrature points.
    slip: Vec<Vec3>,
}

fn length(x: &[f64]) -> f64 {
    x.iter().map(|a| a * a).sum::<f64>().sqrt()
}

impl System<'_> {
    /// Residual in free DOFs, optional tangent and the trial friction state. The old
    /// slip stays fixed throughout Newton iterations and is committed only at equilibrium.
    fn residual(
        &self,
        q: &[f64],
        stage: StageLoad,
        old: &[Vec3],
        pre_length: &[f64],
        mut tangent: Option<&mut Csr>,
    ) -> (Vec<f64>, Vec<Vec3>, f64) {
        let u = self.reduce.expand(q, true);
        let mut r = vec![0.0; u.len()];
        let mut slip = Vec::with_capacity(self.points.len());
        for (p, &prior) in self.points.iter().zip(old) {
            let (law, history) = p.response(p.map.displacement(&u), prior);
            p.map.scatter(&law, &mut r, tangent.as_deref_mut());
            slip.push(history);
        }
        let mut bolt_roundoff = 0.0;
        for (j, b) in self.bolts.iter().enumerate() {
            let rest = pre_length[j];
            let (force, axis, l) = b.force(&u, stage.preloading, stage.thermal, rest);
            let k_axial = if stage.preloading && b.preload > 0.0 {
                0.0
            } else {
                b.stiffness
            };
            if tangent.is_some() && !b.linear {
                // Geometric bolt force subtracts two nearly equal lengths.
                bolt_roundoff += 4.0 * f64::EPSILON * k_axial * (l.abs() + rest.abs());
            }
            let geometric = if b.linear { 0.0 } else { (force / l).max(0.0) };
            let law = Interaction::axial(axis, force, k_axial, geometric);
            b.map.scatter(&law, &mut r, tangent.as_deref_mut());
        }
        let forces = self.reduce.restrict(&r);
        let mut r = vec![0.; q.len()];
        self.k.mul(q, &mut r);
        let mut force_scale_squared = 0.0;
        for (i, v) in r.iter_mut().enumerate() {
            let external = stage.external * self.external[i];
            let thermal = stage.thermal * self.thermal[i];
            if tangent.is_some() {
                let scale = v.abs() + forces[i].abs() + external.abs() + thermal.abs();
                force_scale_squared += scale * scale;
            }
            *v += forces[i] - external - thermal;
        }
        let roundoff = 64.0 * f64::EPSILON * force_scale_squared.sqrt() + bolt_roundoff;
        (r, slip, roundoff)
    }

    fn increment(
        &self,
        state: &State,
        stage: StageLoad,
        pre_length: &[f64],
    ) -> Result<State, FemError> {
        let mut q = state.q.clone();
        let mut reference = None;
        for _ in 0..40 {
            fieldcraft_model::progress::check().map_err(solver_error)?;
            let mut tangent = self.contact_pattern.clone();
            let (mut r, slip, roundoff) =
                self.residual(&q, stage, &state.slip, pre_length, Some(&mut tangent));
            let residual = length(&r);
            if !residual.is_finite() {
                return Err(solver_error("non-finite assembly force residual"));
            }
            let scale = *reference.get_or_insert(residual);
            // Use the roundoff floor once the current state carries deformation.
            // A passive bolt's length scale must not absorb a first nonzero load.
            if residual <= 1e-8 * scale
                || (roundoff.is_finite() && residual <= roundoff && q.iter().any(|&v| v != 0.0))
            {
                return Ok(State { q, slip });
            }
            let mut k = self.k.clone();
            if !self.scatter.is_empty() {
                let [contact] = self.reduce.reduce([&tangent]).map_err(solver_error)?;
                for (&index, value) in self.scatter.iter().zip(contact.val) {
                    k.val[index] += value;
                }
            }
            let original = r.clone();
            for v in &mut r {
                *v = -*v;
            }
            let kind = if self.points.is_empty() && self.bolts.is_empty() {
                datum_cudss::SolveKind::Single
            } else {
                datum_cudss::SolveKind::Repeated
            };
            crate::native::solve_spd(
                k,
                &mut r,
                self.max_factor_entries,
                kind,
                &self.model.mesh,
                &self.reduce.eq_dof,
            )?;
            let descent = -original.iter().zip(&r).map(|(f, dx)| f * dx).sum::<f64>();
            let mut alpha = 1.0;
            let mut accepted = false;
            for _ in 0..16 {
                let trial: Vec<_> = q.iter().zip(&r).map(|(x, dx)| x + alpha * dx).collect();
                let (rt, _, _) = self.residual(&trial, stage, &state.slip, pre_length, None);
                // Directional residual (work) admits steps that redistribute load
                // between contact points. The unweighted force norm can increase at
                // such a step even when its energy is descending.
                let trial_work = rt.iter().zip(&r).map(|(f, dx)| f * dx).sum::<f64>();
                let trial_norm = length(&rt);
                if trial_norm.is_finite() && (trial_norm < residual || trial_work <= 0.25 * descent)
                {
                    q = trial;
                    accepted = true;
                    break;
                }
                alpha *= 0.5;
            }
            if !accepted {
                return Err(FemError::ContactNotConverged {
                    detail: format!("contact line search stalled at residual {residual:.3e} N"),
                });
            }
        }
        Err(FemError::ContactNotConverged {
            detail: "contact exceeded 40 equilibrium iterations".into(),
        })
    }

    fn advance(
        &self,
        state: &mut State,
        preload: bool,
        pre_length: &[f64],
    ) -> Result<StageLoad, FemError> {
        let mut at = 0.0_f64;
        let mut dt = 1.0_f64;
        for _ in 0..MAX_INCREMENTS {
            let next = (at + dt).min(1.0);
            let stage = StageLoad {
                thermal: if preload { next } else { 1.0 },
                external: if preload { 0. } else { next },
                preloading: preload,
            };
            match self.increment(state, stage, pre_length) {
                Ok(new) => {
                    *state = new;
                    at = next;
                    if at == 1.0 {
                        return Ok(stage);
                    }
                    dt = (2.0 * dt).min(1.0 - at);
                }
                Err(FemError::ContactNotConverged { .. }) if dt > 1e-5 => {
                    dt *= 0.5;
                }
                Err(e) => return Err(e),
            }
        }
        Err(FemError::ContactNotConverged {
            detail: "contact increment limit exceeded".into(),
        })
    }
}

pub(super) fn solve(
    problem: &AssemblyProblem<'_>,
    model: &Model,
    resolved: &ResolvedCase,
    h: f64,
    steps: usize,
) -> Result<Vec<StepResults>, FemError> {
    let sys = System::new(model, problem, resolved, h)?;
    let mut state = State {
        q: vec![0.; sys.reduce.neq()],
        slip: vec![[0.; 3]; sys.points.len()],
    };
    let mut pre_length: Vec<_> = sys.bolts.iter().map(|b| norm(b.axis_vector)).collect();
    let mut result = Vec::with_capacity(steps);
    if steps == 2 {
        let stage = sys.advance(&mut state, true, &pre_length)?;
        result.push(sys.result(&state, stage, &pre_length, problem.fasteners.len())?);
        let u = sys.reduce.expand(&state.q, true);
        for (j, b) in sys.bolts.iter().enumerate() {
            // Lock in the bolt's achieved preload by its zero-force length at the
            // end of tightening. Service load may now increase or relax that tension.
            pre_length[j] = b.rest_after_tightening(&u, pre_length[j]);
        }
    }
    let stage = sys.advance(&mut state, false, &pre_length)?;
    result.push(sys.result(&state, stage, &pre_length, problem.fasteners.len())?);
    Ok(result)
}
