// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_CheckerSI.{hxx,cxx}` and `BOPAlgo_CheckerSI_1.cxx`:
//! which sub-shapes of a shape meet each other, or themselves, where the shape does not say so.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use std::collections::{BTreeSet, HashSet};

use occt_bopds::{AlertKind, InterfEZ, InterfFZ, InterfVZ, InterfZZ, Pair, PaveFiller, DS};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::SurfaceType;
use occt_gp::precision;
use occt_inttools::{Context, FaceFace};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Shape, ShapeEnum, State};

use crate::error::{Error, Result};
use crate::shape_ext::ShapeExt;
use crate::tools;

/// `BOPAlgo_CheckerSI`
pub struct CheckerSI {
    filler: PaveFiller,
    level_of_check: i32,
    failure: Option<String>,
}

impl Default for CheckerSI {
    fn default() -> Self {
        Self::new()
    }
}

impl CheckerSI {
    /// The check that also looks for the lines that OCCT's intersector loses.
    pub fn new() -> Self {
        Self::with(PaveFiller::new())
    }

    /// As OCCT does, without that search: see [`PaveFiller::as_occt`].
    pub fn as_occt() -> Self {
        Self::with(PaveFiller::as_occt())
    }

    fn with(mut filler: PaveFiller) -> Self {
        filler.set_non_destructive(true);
        filler.set_avoid_build_pcurve(true);
        CheckerSI { filler, level_of_check: DS::nb_interf_types() as i32 - 1, failure: None }
    }

    pub fn set_arguments(&mut self, arguments: Vec<Shape>) {
        self.filler.set_arguments(arguments);
    }
    pub fn set_run_parallel(&mut self, flag: bool) {
        self.filler.set_run_parallel(flag);
    }
    /// Pairs are also told apart by turned boxes.
    pub fn set_use_obb(&mut self, flag: bool) {
        self.filler.set_use_obb(flag);
    }
    pub fn set_fuzzy_value(&mut self, fuzz: f64) {
        self.filler.set_fuzzy_value(fuzz);
    }

    /// 0: V/V, 1: V/V and V/E, 2: + E/E, 3: + V/F, 4: + E/F, 5: + F/F, 6: + V/S, 7: + E/S, 8: + F/S, 9: + S/S, all.
    pub fn set_level_of_check(&mut self, level: i32) {
        if (0..DS::nb_interf_types() as i32).contains(&level) {
            self.level_of_check = level;
        }
    }

    pub fn has_errors(&self) -> bool {
        self.filler.has_errors()
    }
    pub fn errors(&self) -> Vec<AlertKind> {
        self.filler.errors()
    }
    /// Why the check failed (`BOPAlgo_AlertIntersectionFailed`), where that is known.
    pub fn failure(&self) -> Option<&str> {
        self.failure.as_deref().or(self.filler.failure())
    }

    /// `PDS()`: none when nothing was done.
    pub fn ds(&self) -> Option<&DS> {
        self.filler.ds_opt()
    }

    /// `PDS()->Interferences()` in the order of the indices.
    pub fn interferences(&self) -> Vec<(i32, i32)> {
        let pairs: BTreeSet<(i32, i32)> = self
            .ds()
            .into_iter()
            .flat_map(|ds| ds.interferences())
            .map(|p| {
                let (a, b) = p.indices();
                (a.min(b), a.max(b))
            })
            .collect();
        pairs.into_iter().collect()
    }

    /// `Perform()`
    pub fn perform(&mut self) {
        self.failure = None;
        if self.filler.arguments().len() != 1 {
            self.filler.add_error(AlertKind::MultipleArguments);
            return;
        }
        self.filler.set_self_check(self.level_of_check);
        self.filler.perform();
        if let Err(e) = self.perform_rest() {
            self.failure = Some(e.to_string());
            self.filler.add_error(AlertKind::IntersectionFailed);
        }
    }

    fn perform_rest(&mut self) -> Result<()> {
        self.check_face_self_intersection()?;
        type Step = fn(&mut CheckerSI) -> Result<()>;
        const STEPS: [Step; 5] = [
            CheckerSI::perform_vz,
            |me| me.perform_sz(ShapeEnum::Edge),
            |me| me.perform_sz(ShapeEnum::Face),
            CheckerSI::perform_zz,
            CheckerSI::post_treat,
        ];
        for step in STEPS {
            if self.has_errors() {
                return Ok(());
            }
            step(self)?;
        }
        Ok(())
    }

    fn state(&mut self) -> Result<(&mut DS, &mut Context)> {
        self.filler.ds_and_context().ok_or(Error::Failed("BOPAlgo_CheckerSI: no data structure"))
    }

    /// `CheckFaceSelfIntersection`: the faces whose surface can cross itself, each with itself.
    fn check_face_self_intersection(&mut self) -> Result<()> {
        if self.level_of_check < 5 {
            return Ok(());
        }
        let run_parallel = self.filler.run_parallel();
        let (ds, _) = self.state()?;
        ds.clear_interferences();
        let mut faces = Vec::new();
        for i in 0..ds.nb_source_shapes() as i32 {
            let Some(face) = ds.shape(i).as_face() else { continue };
            let surface = BRepAdaptorSurface::new(&face, false)?;
            match surface.get_type() {
                SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere => continue,
                SurfaceType::Torus => {
                    let torus = surface.torus()?;
                    if torus.major_radius() > torus.minor_radius() + precision::confusion() {
                        continue;
                    }
                }
                _ => {}
            }
            faces.push((i, face));
        }
        let meets = occt_parallel::map_mut(run_parallel, true, &mut faces, &mut (), || (), |_, _, (_, face)| -> Result<bool> {
            let mut ff = FaceFace::new();
            ff.perform(face, face, &mut Context::new())?;
            Ok(ff.is_done() && !(ff.lines()?.is_empty() && ff.points().is_empty()))
        });
        for ((i, _), meets) in faces.iter().zip(meets) {
            if meets? {
                ds.add_interference(*i, *i);
            }
        }
        Ok(())
    }

    /// `PerformVZ`: the vertices inside a solid.
    fn perform_vz(&mut self) -> Result<()> {
        let pairs = self.filler.pairs_of(ShapeEnum::Vertex, ShapeEnum::Solid);
        let (ds, ctx) = self.state()?;
        let mut seen: HashSet<Pair> = HashSet::new();
        let mut inside = Vec::new();
        for (nv, nz) in pairs {
            if ds.has_interf_shape_sub_shapes(nv, nz, true) {
                continue;
            }
            let nv_sd = ds.has_shape_sd(nv).unwrap_or(nv);
            if !seen.insert(Pair::from_indices(nv_sd, nz)) {
                continue;
            }
            let (Some(v), Some(z)) = (ds.shape(nv_sd).as_vertex(), ds.shape(nz).as_solid()) else { continue };
            let classifier = ctx.solid_classifier(&z)?;
            classifier.perform(&brep_tool::pnt(&v), brep_tool::tolerance_vertex(&v))?;
            if classifier.state() == State::In {
                inside.push((nv, nz));
            }
        }
        for (nv, nz) in inside {
            let mut vz = InterfVZ::default();
            vz.set_indices(nv, nz);
            ds.change_interf_vz().push(vz);
            ds.add_interf(nv, nz);
        }
        Ok(())
    }

    /// `PerformSZ`: the edges or faces that meet a solid. (`BOPAlgo_ShapeSolid::Perform`: where the shape meets a
    /// sub-shape of the solid, that pair says it already.)
    fn perform_sz(&mut self, kind: ShapeEnum) -> Result<()> {
        let pairs = self.filler.pairs_of(kind, ShapeEnum::Solid);
        let (ds, _) = self.state()?;
        let meets: Vec<(i32, i32)> = pairs
            .into_iter()
            .filter(|&(ns, nz)| {
                !ds.has_interf_shape_sub_shapes(ns, nz, true) && ds.has_interf_shape_sub_shapes(nz, ns, true)
            })
            .collect();
        for (ns, nz) in meets {
            if kind == ShapeEnum::Edge {
                let mut ez = InterfEZ::default();
                ez.set_indices(ns, nz);
                ds.change_interf_ez().push(ez);
            } else {
                let mut fz = InterfFZ::default();
                fz.set_indices(ns, nz);
                ds.change_interf_fz().push(fz);
            }
            ds.add_interf(ns, nz);
        }
        Ok(())
    }

    /// `PerformZZ`: the solids of which one meets every shell of the other.
    fn perform_zz(&mut self) -> Result<()> {
        let pairs = self.filler.pairs_of(ShapeEnum::Solid, ShapeEnum::Solid);
        let (ds, _) = self.state()?;
        let meets: Vec<(i32, i32)> = pairs
            .into_iter()
            .filter(|&(n1, n2)| {
                ds.has_interf_shape_sub_shapes(n2, n1, false) || ds.has_interf_shape_sub_shapes(n1, n2, false)
            })
            .collect();
        for (n1, n2) in meets {
            let mut zz = InterfZZ::default();
            zz.set_indices(n1, n2);
            ds.change_interf_zz().push(zz);
            ds.add_interf(n1, n2);
        }
        Ok(())
    }

    /// `PostTreat`: the pairs of source shapes from the results of every kind.
    fn post_treat(&mut self) -> Result<()> {
        let fuzz = self.filler.fuzzy_value();
        let (ds, ctx) = self.state()?;
        let mut found: Vec<(i32, i32)> = Vec::new();
        found.extend(ds.interf_vv().iter().map(|i| i.indices()));
        found.extend(ds.interf_ve().iter().map(|i| i.indices()));
        found.extend(ds.interf_ee().iter().map(|i| i.indices()));
        found.extend(ds.interf_vf().iter().map(|i| i.indices()));
        found.extend(
            ds.interf_ef().iter().filter(|i| i.common_part().shape_type() != ShapeEnum::Shape).map(|i| i.indices()),
        );
        found.extend(ds.interf_vz().iter().map(|i| i.indices()));
        found.retain(|&(a, b)| !ds.is_new_shape(a) && !ds.is_new_shape(b));
        for ff in ds.interf_ff() {
            let (n1, n2) = ff.indices();
            if ff.points().is_empty() && ff.curves().is_empty() && !ff.tangent_faces() {
                continue;
            }
            // Tangent faces must have a common part, others an edge between them.
            let meets = if n1 == n2 {
                true
            } else if ff.tangent_faces() {
                match (ds.shape(n1).as_face(), ds.shape(n2).as_face()) {
                    (Some(f1), Some(f2)) => tools::are_faces_same_domain(&f1, &f2, ctx, fuzz)?,
                    _ => false,
                }
            } else {
                ff.curves().iter().any(|c| !c.pave_blocks().is_empty())
            };
            if meets {
                found.push((n1, n2));
            }
        }
        found.extend(ds.interf_ez().iter().map(|i| i.indices()));
        found.extend(ds.interf_fz().iter().map(|i| i.indices()));
        found.extend(ds.interf_zz().iter().map(|i| i.indices()));
        for (a, b) in found {
            ds.add_interference(a, b);
        }
        Ok(())
    }
}
