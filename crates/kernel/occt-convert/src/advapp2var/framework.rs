// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AdvApp2Var_Node.cxx, AdvApp2Var_Iso.cxx, AdvApp2Var_Framework.cxx: the constraints on the corners and the borders of
//! the patches.
//!
//! Places in the framework count from 1, as in OCCT.

use super::approx_f2var::{mma2fnc, IsoTables};
use super::context::Context;
use super::EvaluatorFunc2Var;
use crate::{Error, Result};
use occt_gp::Pnt;

/// AdvApp2Var_Node: a corner of the patches with the derivatives there.
#[derive(Clone, Debug)]
pub struct Node {
    true_points: Vec<Pnt>,
    errors: Vec<f64>,
    coord: [f64; 2],
    ord: [usize; 2],
}

impl Node {
    /// AdvApp2Var_Node(UV, iu, iv).
    pub fn new(uv: [f64; 2], iu: usize, iv: usize) -> Node {
        let n = (iu + 1) * (iv + 1);
        Node { true_points: vec![Pnt::new(0., 0., 0.); n], errors: vec![0.0; n], coord: uv, ord: [iu, iv] }
    }
    pub fn coord(&self) -> [f64; 2] {
        self.coord
    }
    pub fn u_order(&self) -> usize {
        self.ord[0]
    }
    pub fn v_order(&self) -> usize {
        self.ord[1]
    }
    fn at(&self, iu: usize, iv: usize) -> usize {
        iu * (self.ord[1] + 1) + iv
    }
    pub fn set_point(&mut self, iu: usize, iv: usize, pt: Pnt) {
        let k = self.at(iu, iv);
        self.true_points[k] = pt;
    }
    pub fn point(&self, iu: usize, iv: usize) -> Pnt {
        self.true_points[self.at(iu, iv)]
    }
    pub fn set_error(&mut self, iu: usize, iv: usize, error: f64) {
        let k = self.at(iu, iv);
        self.errors[k] = error;
    }
    pub fn error(&self, iu: usize, iv: usize) -> f64 {
        self.errors[self.at(iu, iv)]
    }
}

/// GeomAbs_IsoType, without NoneIso: which parameter is constant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IsoType {
    IsoU,
    IsoV,
}

/// AdvApp2Var_Iso: a border of the patches, with the approximation of the function and of its derivatives across it.
#[derive(Clone, Debug)]
pub struct Iso {
    kind: IsoType,
    const_par: f64,
    u: [f64; 2],
    v: [f64; 2],
    /// 0: a cut; 1 to 4: the borders v0, v1, u0, u1.
    position: usize,
    extrem_order: usize,
    deriv_order: usize,
    nb_coeff: usize,
    appr_is_done: bool,
    has_result: bool,
    equation: Vec<f64>,
    /// One entry per derivative, for the only subspace.
    max_errors: Vec<Vec<f64>>,
    moy_errors: Vec<Vec<f64>>,
    som_tab: Vec<f64>,
    dif_tab: Vec<f64>,
}

impl Iso {
    /// AdvApp2Var_Iso(type, cte, Ufirst, Ulast, Vfirst, Vlast, pos, iu, iv).
    #[allow(clippy::too_many_arguments)]
    pub fn new(kind: IsoType, cte: f64, u: [f64; 2], v: [f64; 2], pos: usize, iu: usize, iv: usize) -> Iso {
        let (extrem_order, deriv_order) = if kind == IsoType::IsoU { (iv, iu) } else { (iu, iv) };
        Iso {
            kind,
            const_par: cte,
            u,
            v,
            position: pos,
            extrem_order,
            deriv_order,
            nb_coeff: 0,
            appr_is_done: false,
            has_result: false,
            equation: vec![],
            max_errors: vec![],
            moy_errors: vec![],
            som_tab: vec![],
            dif_tab: vec![],
        }
    }

    pub fn is_approximated(&self) -> bool {
        self.appr_is_done
    }
    pub fn has_result(&self) -> bool {
        self.has_result
    }

    /// MakeApprox: `u` and `v` are the domain of the whole grid. The derivatives at the two ends go to the nodes.
    pub fn make_approx(&mut self, conditions: &Context, u: [f64; 2], v: [f64; 2], func: &dyn EvaluatorFunc2Var, node_begin: &mut Node, node_end: &mut Node) -> Result<()> {
        let ndimen = conditions.total_dimension();
        let nbsesp = conditions.total_number_ssp();
        // OCCT: "works only in 3D".
        let ndimse = vec![3; nbsesp];
        let (iordre, ideriv) = (self.extrem_order, self.deriv_order);
        let (isofav, uvfonc, roots, ndgjac, ncflim) = match self.kind {
            IsoType::IsoV => (2, [self.u[0], self.u[1], v[0], v[1]], conditions.u_roots(), conditions.u_jac_deg(), conditions.u_limit()),
            IsoType::IsoU => (1, [u[0], u[1], self.v[0], self.v[1]], conditions.v_roots(), conditions.v_jac_deg(), conditions.v_limit()),
        };
        let epsapr: Vec<f64> = match self.position {
            0 => conditions.c_toler().iter().map(|t| t[0]).collect(),
            p => conditions.f_toler().iter().map(|t| t[p - 1]).collect(),
        };
        let szcrb = ndimen * ncflim;
        let sztab = (1 + roots.len() / 2) * ndimen;
        let mut courbe = vec![0.0; szcrb * (ideriv + 1)];
        let mut somtab = vec![0.0; sztab * (ideriv + 1)];
        let mut diftab = vec![0.0; sztab * (ideriv + 1)];
        let mut contr1 = vec![0.0; (iordre + 2) * ndimen];
        let mut contr2 = vec![0.0; (iordre + 2) * ndimen];
        let mut errmax = Vec::with_capacity(ideriv + 1);
        let mut errmoy = Vec::with_capacity(ideriv + 1);
        let mut precise = true;
        let mut ncoeff = 0;
        for iapp in 0..=ideriv {
            let mut out = IsoTables {
                courbe: &mut courbe[iapp * szcrb..(iapp + 1) * szcrb],
                somtab: &mut somtab[iapp * sztab..(iapp + 1) * sztab],
                diftab: &mut diftab[iapp * sztab..(iapp + 1) * sztab],
                contr1: &mut contr1,
                contr2: &mut contr2,
            };
            let res = mma2fnc(ndimen, &ndimse, &uvfonc, func, self.const_par, isofav, roots, iordre, iapp, ndgjac, ncflim, &epsapr, &mut out)?;
            let Ok(res) = res else {
                self.appr_is_done = false;
                self.has_result = false;
                return Ok(());
            };
            ncoeff = res.ncoeff.max(ncoeff);
            precise &= res.precise;
            for ider in 0..=iordre {
                let point = |c: &[f64]| Pnt::new(c[3 * ider], c[3 * ider + 1], c[3 * ider + 2]);
                let (iu, iv) = if isofav == 2 { (ider, iapp) } else { (iapp, ider) };
                node_begin.set_point(iu, iv, point(&contr1));
                node_end.set_point(iu, iv, point(&contr2));
            }
            errmax.push(res.errmax);
            errmoy.push(res.errmoy);
        }
        self.appr_is_done = precise;
        self.has_result = true;
        self.equation = courbe;
        self.nb_coeff = ncoeff;
        self.max_errors = errmax;
        self.moy_errors = errmoy;
        self.som_tab = somtab;
        self.dif_tab = diftab;
        Ok(())
    }

    /// ChangeDomain(a, b): along the iso.
    pub fn change_domain(&mut self, a: f64, b: f64) {
        if self.kind == IsoType::IsoU {
            self.v = [a, b];
        } else {
            self.u = [a, b];
        }
    }
    /// ChangeDomain(a, b, c, d).
    pub fn change_domain_uv(&mut self, u: [f64; 2], v: [f64; 2]) {
        self.u = u;
        self.v = v;
    }
    pub fn set_constante(&mut self, newcte: f64) {
        self.const_par = newcte;
    }
    pub fn set_position(&mut self, newpos: usize) {
        self.position = newpos;
    }
    pub fn reset_approx(&mut self) {
        self.appr_is_done = false;
        self.has_result = false;
    }
    pub fn overwrite_approx(&mut self) {
        if self.has_result {
            self.appr_is_done = true;
        }
    }
    pub fn kind(&self) -> IsoType {
        self.kind
    }
    pub fn constante(&self) -> f64 {
        self.const_par
    }
    pub fn t0(&self) -> f64 {
        if self.kind == IsoType::IsoU {
            self.v[0]
        } else {
            self.u[0]
        }
    }
    pub fn t1(&self) -> f64 {
        if self.kind == IsoType::IsoU {
            self.v[1]
        } else {
            self.u[1]
        }
    }
    pub fn u_range(&self) -> [f64; 2] {
        self.u
    }
    pub fn v_range(&self) -> [f64; 2] {
        self.v
    }
    pub fn u_order(&self) -> usize {
        if self.kind == IsoType::IsoU {
            self.deriv_order
        } else {
            self.extrem_order
        }
    }
    pub fn v_order(&self) -> usize {
        if self.kind == IsoType::IsoV {
            self.deriv_order
        } else {
            self.extrem_order
        }
    }
    pub fn position(&self) -> usize {
        self.position
    }
    pub fn nb_coeff(&self) -> usize {
        self.nb_coeff
    }
    /// The coefficients on (-1, 1): `(limit, dimension, derivative)`.
    pub fn polynom(&self) -> &[f64] {
        &self.equation
    }
    pub fn som_tab(&self) -> &[f64] {
        &self.som_tab
    }
    pub fn dif_tab(&self) -> &[f64] {
        &self.dif_tab
    }
    /// MaxErrors()->Value(iesp, ider + 1), both from 0 here.
    pub fn max_error(&self, iesp: usize, ider: usize) -> f64 {
        self.max_errors.get(ider).map_or(0.0, |e| e[iesp])
    }
    pub fn moy_error(&self, iesp: usize, ider: usize) -> f64 {
        self.moy_errors.get(ider).map_or(0.0, |e| e[iesp])
    }
}

/// The isos of one strip of patches.
type Strip = Vec<Iso>;

/// AdvApp2Var_Framework.
#[derive(Clone, Debug, Default)]
pub struct Framework {
    nodes: Vec<Node>,
    /// The strips in u, each with its isos of constant v.
    u_constraints: Vec<Strip>,
    /// The strips in v, each with its isos of constant u.
    v_constraints: Vec<Strip>,
}

fn out_of_range() -> Error {
    Error::OutOfRange("AdvApp2Var_Framework")
}

impl Framework {
    pub fn new(frame: Vec<Node>, u_frontier: Vec<Strip>, v_frontier: Vec<Strip>) -> Framework {
        Framework { nodes: frame, u_constraints: u_frontier, v_constraints: v_frontier }
    }

    /// FirstNotApprox: the type of the first iso without an approximation, its place and its strip.
    pub fn first_not_approx(&self) -> Option<(IsoType, usize, usize)> {
        for (kind, strips) in [(IsoType::IsoV, &self.u_constraints), (IsoType::IsoU, &self.v_constraints)] {
            for (i, strip) in strips.iter().enumerate() {
                if let Some(j) = strip.iter().position(|iso| !iso.is_approximated()) {
                    return Some((kind, j + 1, i + 1));
                }
            }
        }
        None
    }

    /// The iso at the place that [`Framework::first_not_approx`] gives.
    pub fn iso_mut(&mut self, kind: IsoType, index_iso: usize, index_strip: usize) -> &mut Iso {
        let strips = if kind == IsoType::IsoV { &mut self.u_constraints } else { &mut self.v_constraints };
        &mut strips[index_strip - 1][index_iso - 1]
    }

    pub fn first_node(&self, kind: IsoType, index_iso: usize, index_strip: usize) -> usize {
        let nb_iso_in_v = self.u_constraints.len() + 1;
        match kind {
            IsoType::IsoU => nb_iso_in_v * (index_strip - 1) + index_iso,
            IsoType::IsoV => nb_iso_in_v * (index_iso - 1) + index_strip,
        }
    }

    pub fn last_node(&self, kind: IsoType, index_iso: usize, index_strip: usize) -> usize {
        let nb_iso_in_v = self.u_constraints.len() + 1;
        match kind {
            IsoType::IsoU => nb_iso_in_v * index_strip + index_iso,
            IsoType::IsoV => nb_iso_in_v * (index_iso - 1) + index_strip + 1,
        }
    }

    /// Node(IndexNode).
    pub fn node(&self, index: usize) -> Result<&Node> {
        self.nodes.get(index.wrapping_sub(1)).ok_or_else(out_of_range)
    }
    pub fn set_node(&mut self, index: usize, node: Node) {
        self.nodes[index - 1] = node;
    }
    /// Node(U, V): the last node when none lies there.
    pub fn node_at(&self, u: f64, v: f64) -> Result<&Node> {
        self.nodes.iter().find(|n| n.coord() == [u, v]).or(self.nodes.last()).ok_or_else(out_of_range)
    }

    /// findStripByBounds and findIsoByConstant.
    fn find(strips: &[Strip], bounds: [f64; 2], nb_iso: usize, constant: f64) -> Result<&Iso> {
        let strip = strips.iter().find(|s| s.first().is_some_and(|i| i.t0() == bounds[0] && i.t1() == bounds[1]));
        let strip = strip.or(strips.last()).ok_or_else(out_of_range)?;
        let index = strip.iter().take(nb_iso).position(|i| i.constante() == constant).unwrap_or(nb_iso);
        strip.get(index).ok_or_else(out_of_range)
    }
    pub fn iso_u(&self, u: f64, v0: f64, v1: f64) -> Result<&Iso> {
        Self::find(&self.v_constraints, [v0, v1], self.u_constraints.len(), u)
    }
    pub fn iso_v(&self, u0: f64, u1: f64, v: f64) -> Result<&Iso> {
        Self::find(&self.u_constraints, [u0, u1], self.v_constraints.len(), v)
    }

    /// The upper half of an iso that is cut along its length: `u`, `v` is its domain.
    fn second_half(iso: &Iso, u: [f64; 2], v: [f64; 2]) -> Iso {
        Iso::new(iso.kind(), iso.constante(), u, v, 0, iso.u_order(), iso.v_order())
    }

    pub fn update_in_u(&mut self, cut: f64) -> Result<()> {
        let holds = |s: &Strip| s.first().is_some_and(|i| i.u_range()[0] <= cut && i.u_range()[1] >= cut);
        let i = self.u_constraints.iter().position(holds).ok_or_else(out_of_range)?;
        // The isos of constant v of that strip end at the cut, new ones go on from there.
        let [first, last] = self.u_constraints[i][0].u_range();
        let mut new_strip = Strip::with_capacity(self.u_constraints[i].len());
        for iso in &mut self.u_constraints[i] {
            iso.change_domain(first, cut);
            iso.reset_approx();
            new_strip.push(Self::second_half(iso, [cut, last], iso.v_range()));
        }
        self.u_constraints.insert(i + 1, new_strip);
        // A new iso u = cut in each strip in v.
        for strip in &mut self.v_constraints {
            if strip.len() < i + 2 {
                return Err(out_of_range());
            }
            let iso = &mut strip[i];
            iso.change_domain_uv([iso.u_range()[0], cut], iso.v_range());
            let new_iso = Iso::new(iso.kind(), cut, iso.u_range(), iso.v_range(), 0, iso.u_order(), iso.v_order());
            strip.insert(i + 1, new_iso);
            let iso = &mut strip[i + 2];
            iso.change_domain_uv([cut, iso.u_range()[1]], iso.v_range());
        }
        // The new nodes (cut, Vj).
        let mut k = 0;
        while k + 1 < self.nodes.len() {
            occt_parallel::tick();
            let (prev, next) = (&self.nodes[k], &self.nodes[k + 1]);
            if prev.coord()[0] < cut && next.coord()[0] > cut && prev.coord()[1] == next.coord()[1] {
                let new_node = Node::new([cut, prev.coord()[1]], prev.u_order(), prev.v_order());
                self.nodes.insert(k + 1, new_node);
                k += 1;
            }
            k += 1;
        }
        Ok(())
    }

    pub fn update_in_v(&mut self, cut: f64) -> Result<()> {
        let holds = |s: &Strip| s.first().is_some_and(|i| !(i.v_range()[0] > cut || i.v_range()[1] < cut));
        let j = self.v_constraints.iter().position(holds).ok_or_else(out_of_range)?;
        let [first, last] = self.v_constraints[j][0].v_range();
        let mut new_strip = Strip::with_capacity(self.v_constraints[j].len());
        for iso in &mut self.v_constraints[j] {
            iso.change_domain(first, cut);
            iso.reset_approx();
            new_strip.push(Self::second_half(iso, iso.u_range(), [cut, last]));
        }
        self.v_constraints.insert(j + 1, new_strip);
        // A new iso v = cut in each strip in u.
        for strip in &mut self.u_constraints {
            if strip.len() < j + 2 {
                return Err(out_of_range());
            }
            let iso = &mut strip[j];
            iso.change_domain_uv(iso.u_range(), [iso.v_range()[0], cut]);
            let new_iso = Iso::new(iso.kind(), cut, iso.u_range(), iso.v_range(), 0, iso.u_order(), iso.v_order());
            strip.insert(j + 1, new_iso);
            let iso = &mut strip[j + 2];
            iso.change_domain_uv(iso.u_range(), [cut, iso.v_range()[1]]);
        }
        // The new nodes (Ui, cut).
        let nb = self.u_constraints.len() + 1;
        let mut start = 0;
        while start < self.nodes.len() && self.nodes[start].coord()[1] < cut {
            occt_parallel::tick();
            start += nb;
        }
        for i in 0..nb {
            let node = self.nodes.get(i).ok_or_else(out_of_range)?;
            let new_node = Node::new([node.coord()[0], cut], node.u_order(), node.v_order());
            let at = (start + i).min(self.nodes.len());
            self.nodes.insert(at, new_node);
        }
        Ok(())
    }

    pub fn u_equation(&self, index_iso: usize, index_strip: usize) -> &[f64] {
        self.v_constraints[index_strip - 1][index_iso - 1].polynom()
    }
    pub fn v_equation(&self, index_iso: usize, index_strip: usize) -> &[f64] {
        self.u_constraints[index_strip - 1][index_iso - 1].polynom()
    }
}
