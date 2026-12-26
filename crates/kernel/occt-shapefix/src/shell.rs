// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_Shell: repairs the faces of a shell and turns them so that neighbours agree.
//!
//! Where the C++ walks through a map in the order of addresses, the order here is that of insertion.

use occt_bnd::BndBox;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisShell;
use occt_topo::{Compound, IndexedDataMapOfShapeListOfShape};

use crate::face::ShapeFixFace;
use crate::root::ShapeFixRoot;
use crate::Result;

const CLOSED_FLAG: &str = "FixAdvShell.FixClosedFlag.MSG0";

#[derive(Default)]
pub struct ShapeFixShell {
    pub root: ShapeFixRoot,
    pub fix_face_mode: i32,
    pub fix_orientation_mode: i32,
    fix_face: ShapeFixFace,
    shape: Shape,
    shell: Shell,
    err_faces: Compound,
    status: i32,
    nb_shells: usize,
    non_manifold: bool,
}

/// GetFreeEdges: the edges that bound the faces an odd number of times.
fn free_edges(s: &Shape) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    for f in Explorer::find(s, ShapeEnum::Face) {
        for e in Explorer::find(&f, ShapeEnum::Edge) {
            if !m.remove_key(&e) {
                m.add(&e);
            }
        }
    }
    m
}

/// GetConnectedFaceGroups: the faces that hang together over edges, the largest groups first.
fn connected_face_groups(faces: &[Shape], face_edges: &IndexedDataMapOfShapeListOfShape, edge_faces: &IndexedDataMapOfShapeListOfShape) -> Vec<Vec<Shape>> {
    let mut groups: Vec<Vec<Shape>> = Vec::new();
    let mut visited = MapOfShape::new();
    for start in faces {
        if !visited.add(start) {
            continue;
        }
        let mut group = Vec::new();
        let mut stack = vec![start.clone()];
        while let Some(face) = stack.pop() {
            occt_parallel::tick();
            for e in face_edges.seek(&face).into_iter().flatten() {
                for f in edge_faces.seek(e).into_iter().flatten() {
                    if visited.add(f) {
                        stack.push(f.clone());
                    }
                }
            }
            group.push(face);
        }
        let at = groups.iter().position(|g| group.len() > g.len()).unwrap_or(groups.len());
        groups.insert(at, group);
    }
    groups
}

/// In which directions an edge was used and still waits for a neighbour: forward, reversed.
type Used = (bool, bool);

/// GetShells: puts the faces into shells whose neighbours agree, turning faces where needed. Faces that agree with one
/// neighbour and not with another go to `err_faces`. What fits nowhere stays in `lfaces`.
fn get_shells(
    lfaces: &mut Vec<Shape>,
    multi_edges: &IndexedMapOfShape,
    seq_shells: &mut Vec<Shape>,
    map_face_shells: &mut IndexedDataMapOfShape<Shape>,
    err_faces: &mut Vec<Shape>,
) -> Result<bool> {
    let b = Builder;
    let mut done = false;
    if lfaces.is_empty() {
        return Ok(false);
    }
    let mut nshell = b.make_shell();
    let multi_connex = !multi_edges.is_empty();
    let mut faces_in_shell = 1;
    let mut unconnected: Vec<Shape> = Vec::new();

    let mut face_edges = IndexedDataMapOfShapeListOfShape::new();
    let mut edge_faces = IndexedDataMapOfShapeListOfShape::new();
    for f in lfaces.iter() {
        let edges: Vec<Shape> = Explorer::find(f, ShapeEnum::Edge).collect();
        for e in &edges {
            let l = bound_list(&mut edge_faces, e);
            if !l.iter().any(|x| x.is_same(f)) {
                l.push(f.clone());
            }
        }
        face_edges.add(f, edges);
    }
    let mut groups = connected_face_groups(face_edges.keys(), &face_edges, &edge_faces);
    if groups.is_empty() {
        return Ok(false);
    }

    // The largest group is worked on, the others wait for the next call.
    let mut processed: IndexedDataMapOfShape<Used> = IndexedDataMapOfShape::new();
    let mut processing = groups.remove(0);
    let mut at = 0;
    while at < processing.len() {
        occt_parallel::tick();
        let mut f1 = processing[at].clone();
        let mut temp: IndexedDataMapOfShape<Used> = IndexedDataMapOfShape::new();
        let (mut bad, mut good) = (0, 0);
        for e in face_edges.seek(&f1).into_iter().flatten() {
            if multi_connex && multi_edges.contains(e) {
                continue;
            }
            let fwd = e.orientation() == Orientation::Forward;
            let rev = e.orientation() == Orientation::Reversed;
            let Some(pair) = processed.change_seek(e) else {
                match temp.change_seek(e) {
                    None => {
                        temp.add(e, (fwd, rev));
                    }
                    Some(p) => {
                        p.0 = p.0 || fwd;
                        p.1 = p.1 || rev;
                    }
                }
                continue;
            };
            let (direct, reversed) = *pair;
            if (fwd && direct) || (rev && reversed) {
                bad += 1;
            } else if (fwd && reversed) || (rev && direct) {
                good += 1;
            }
            if direct {
                pair.0 = false;
            } else if reversed {
                pair.1 = false;
            }
            if !pair.0 && !pair.1 {
                let i = processed.find_index(e);
                processed.remove_from_index(i);
            }
        }
        if bad == 0 && good == 0 && temp.is_empty() {
            at += 1;
            continue;
        }
        if good != 0 && bad != 0 {
            // Agrees with one neighbour and not with another: a Moebius band.
            err_faces.push(f1);
            processing.remove(at);
            faces_in_shell += 1;
            at += 1;
            continue;
        }
        let mut restart = false;
        if good != 0 || bad != 0 || faces_in_shell == 1 {
            if bad != 0 {
                f1.set_orientation(f1.orientation().reverse());
                done = true;
            }
            for (e, &(d, r)) in temp.iter() {
                bind(&mut processed, e, if bad != 0 { (!d, !r) } else { (d, r) });
            }
            faces_in_shell += 1;
            b.add(&nshell, &f1)?;
            bind(map_face_shells, &f1, nshell.as_shape().clone());
            processing.remove(at);
            if multi_connex && bt::is_closed(&nshell) {
                nshell.set_closed(true);
                seq_shells.push(nshell.as_shape().clone());
                nshell = b.make_shell();
                faces_in_shell = 1;
            }
            restart = true;
        }
        // A shell of one face that nothing was found for: begin with another face.
        let at_last = if restart { processing.is_empty() } else { at + 1 == processing.len() };
        if !processing.is_empty() && at_last && faces_in_shell <= 2 {
            if let Some(f) = first_child(&nshell) {
                unbind(map_face_shells, &f);
                unconnected.push(f);
            }
            nshell = b.make_shell();
            restart = true;
            faces_in_shell = 1;
        }
        at = if restart { 0 } else { at + 1 };
    }

    if !seq_shells.iter().any(|s| nshell.is_same(s)) {
        let faces: Vec<Shape> = TIter::new(&nshell, false, true).collect();
        if faces.len() > 1 {
            if !multi_connex {
                nshell.set_closed(bt::is_closed(&nshell));
            }
            seq_shells.push(nshell.as_shape().clone());
        } else if let [face] = &faces[..] {
            unbind(map_face_shells, face);
            processing.push(face.clone());
        }
    }
    *lfaces = processing;
    lfaces.append(&mut unconnected);
    lfaces.extend(groups.into_iter().flatten());
    Ok(done)
}

/// AddMultiConexityFaces: faces, and shells of the faces left over, that close another shell over multiple edges are
/// added to it.
#[allow(clippy::too_many_arguments)]
fn add_multi_conexity_faces(
    lface: &mut Vec<Shape>,
    multi_edges: &IndexedMapOfShape,
    seq_shells: &mut Vec<Shape>,
    map_face_shells: &IndexedDataMapOfShape<Shape>,
    map_edge_faces: &IndexedDataMapOfShapeListOfShape,
    err_faces: &mut Vec<Shape>,
    non_manifold: bool,
) -> Result<bool> {
    let b = Builder;
    let mut done = false;
    let mut possible: Vec<Shape> = Vec::new();
    let mut add_shapes: Vec<Shape> = Vec::new();
    for s in lface.iter() {
        let mut nb_mult = 0;
        for w in TIter::new(s, false, true) {
            let mut nb_edges = 0;
            for e in TIter::new(&w, false, true) {
                nb_edges += 1;
                if multi_edges.contains(&e) {
                    nb_mult += 1;
                }
            }
            if nb_mult == 0 {
                continue;
            }
            if nb_mult == nb_edges {
                add_shapes.push(s.clone());
            } else {
                possible.push(s.clone());
            }
        }
    }

    if !possible.is_empty() {
        let mut tmp_shells = Vec::new();
        let ok = get_shells(&mut possible, &IndexedMapOfShape::new(), &mut tmp_shells, &mut IndexedDataMapOfShape::new(), &mut Vec::new())?;
        if ok {
            for sh in tmp_shells {
                let edges = free_edges(&sh);
                if !edges.is_empty() && edges.iter().all(|e| multi_edges.contains(e)) {
                    add_shapes.push(sh);
                }
            }
        }
    }

    for sh in &add_shapes {
        let mut other_shells: IndexedDataMapOfShape<bool> = IndexedDataMapOfShape::new();
        let edges = free_edges(sh);
        if edges.is_empty() {
            continue;
        }
        let (mut dire, mut reve) = (MapOfShape::new(), MapOfShape::new());
        let mut lfaces: Vec<Shape> = Vec::new();
        for e in edges.iter().filter(|e| multi_edges.contains(e)) {
            if e.orientation() == Orientation::Forward {
                dire.add(e);
            } else {
                reve.add(e);
            }
            lfaces.extend(map_edge_faces.seek(e).into_iter().flatten().cloned());
        }
        for f in &lfaces {
            let Some(other) = map_face_shells.seek(f) else { continue };
            if other_shells.contains(other) || (!non_manifold && bt::is_closed(other)) {
                continue;
            }
            let shell_edges = free_edges(other);
            if !edges.iter().all(|e| shell_edges.contains(e)) {
                continue;
            }
            let (mut nbdir, mut nbrev) = (0, 0);
            for e in shell_edges.iter().filter(|e| multi_edges.contains(e)) {
                let (fwd, rev) = (e.orientation() == Orientation::Forward, e.orientation() == Orientation::Reversed);
                if (fwd && dire.contains(e)) || (rev && reve.contains(e)) {
                    nbrev += 1;
                } else if (fwd && reve.contains(e)) || (rev && dire.contains(e)) {
                    nbdir += 1;
                }
            }
            if nbdir != 0 && nbrev != 0 {
                err_faces.push(sh.clone());
                continue;
            }
            if nbdir != 0 || nbrev != 0 {
                bind(&mut other_shells, other, nbrev != 0);
            }
        }
        if other_shells.is_empty() {
            continue;
        }
        done = true;
        let mut first: Option<(usize, bool)> = None;
        let mut l = 0;
        while l < seq_shells.len() {
            occt_parallel::tick();
            let Some(&is_rev) = other_shells.seek(&seq_shells[l]) else {
                l += 1;
                continue;
            };
            match first {
                Some((ind, first_rev)) if non_manifold => {
                    // The other shells at these edges become one with the first.
                    let shell = seq_shells.remove(l);
                    let reversed = is_rev != first_rev;
                    for f in TIter::new(&shell, false, true) {
                        b.add(&seq_shells[ind], &if reversed { f.reversed() } else { f })?;
                    }
                }
                _ => {
                    if first.is_none() {
                        first = Some((l, is_rev));
                    }
                    let s = if is_rev { sh.reversed() } else { sh.clone() };
                    for f in Explorer::find(&s, ShapeEnum::Face) {
                        b.add(&seq_shells[l], &f)?;
                    }
                    l += 1;
                }
            }
        }
        for f in Explorer::find(sh, ShapeEnum::Face) {
            lface.retain(|x| !f.is_same(x));
        }
    }
    Ok(done)
}

/// BoxIn: 1 when the first box lies in the second, 2 when the second lies in the first, else 0.
fn box_in(b1: &BndBox, b2: &BndBox) -> Result<i32> {
    let a = b1.get()?;
    let c = b2.get()?;
    let (lo1, hi1) = ([a.0, a.1, a.2], [a.3, a.4, a.5]);
    let (lo2, hi2) = ([c.0, c.1, c.2], [c.3, c.4, c.5]);
    let all = |f: &dyn Fn(usize) -> bool| (0..3).all(f);
    Ok(if all(&|i| lo1[i] == lo2[i] && hi1[i] == hi2[i]) {
        0
    } else if all(&|i| lo1[i] >= lo2[i] && hi1[i] <= hi2[i]) {
        1
    } else if all(&|i| lo1[i] <= lo2[i] && hi1[i] >= hi2[i]) {
        2
    } else {
        0
    })
}

/// GetClosedShells: the shells that have no other in them.
fn closed_shells(shells: &[Shape]) -> Result<Vec<Shape>> {
    let mut boxes = Vec::with_capacity(shells.len());
    for s in shells {
        let mut bx = BndBox::new();
        occt_bnd::brep_bnd_lib::add_close(s, &mut bx)?;
        boxes.push(bx);
    }
    let mut outer = vec![false; shells.len()];
    for j in 0..boxes.len() {
        for k in j + 1..boxes.len() {
            match box_in(&boxes[j], &boxes[k])? {
                1 => outer[k] = true,
                2 => outer[j] = true,
                _ => {}
            }
        }
    }
    Ok(shells.iter().zip(&outer).filter(|(_, &o)| !o).map(|(s, _)| s.clone()).collect())
}

/// GlueClosedCandidate: open shells that end at the same multiple edges are joined two by two to closed ones.
fn glue_closed_candidate(open: &mut Vec<Shape>, multi_edges: &IndexedMapOfShape) -> Result<Vec<Shape>> {
    let b = Builder;
    let mut new_shells = Vec::new();
    let mut i = 0;
    while i + 1 < open.len() {
        occt_parallel::tick();
        let edges1 = free_edges(&open[i]);
        let (mut dire, mut reve) = (MapOfShape::new(), MapOfShape::new());
        for e in edges1.iter() {
            if !multi_edges.contains(e) {
                break;
            }
            match e.orientation() {
                Orientation::Forward => {
                    dire.add(e);
                }
                Orientation::Reversed => {
                    reve.add(e);
                }
                _ => {}
            }
        }
        if edges1.is_empty() || edges1.extent() > dire.extent() + reve.extent() {
            i += 1;
            continue;
        }
        let same_way = |e: &Shape| {
            (e.orientation() == Orientation::Forward && dire.contains(e)) || (e.orientation() == Orientation::Reversed && reve.contains(e))
        };
        let mut others: IndexedDataMapOfShape<bool> = IndexedDataMapOfShape::new();
        for s2 in &open[i + 1..] {
            let edges2 = free_edges(s2);
            if edges2.is_empty() || !edges2.iter().all(|e| multi_edges.contains(e) && (dire.contains(e) || reve.contains(e))) {
                continue;
            }
            bind(&mut others, s2, edges2.iter().any(same_way));
        }
        if others.is_empty() {
            i += 1;
            continue;
        }
        let mut candidates = vec![open[i].clone()];
        candidates.extend(others.keys().iter().cloned());
        let rev_of = |k: usize| others.seek(&candidates[k]).copied().unwrap_or(false);
        let mut tmp = Vec::new();
        for k in 0..candidates.len() {
            for l in k + 1..candidates.len() {
                let sh = b.make_shell();
                for f in TIter::new(&candidates[k], false, true) {
                    b.add(&sh, &f)?;
                }
                let mut is_rev = rev_of(l);
                if k != 0 {
                    is_rev = is_rev == rev_of(k);
                }
                for f in Explorer::find(&candidates[l], ShapeEnum::Face) {
                    b.add(&sh, &if is_rev { f.reversed() } else { f })?;
                }
                tmp.push(sh.as_shape().clone());
            }
        }
        new_shells.append(&mut closed_shells(&tmp)?);
        let mut at = 0;
        open.retain(|s| {
            at += 1;
            at - 1 < i || (at - 1 > i && !others.contains(s))
        });
    }
    Ok(new_shells)
}

/// CreateNonManifoldShells: shells that share a multiple edge become one.
fn create_non_manifold_shells(seq_shells: &mut Vec<Shape>, multi_edges: &IndexedMapOfShape) -> Result<()> {
    let b = Builder;
    let mut map: IndexedDataMapOfShape<Vec<Shape>> = IndexedDataMapOfShape::new();
    for sh in seq_shells.iter() {
        let mut edges = IndexedMapOfShape::new();
        top_exp::map_shapes(sh, ShapeEnum::Edge, &mut edges);
        for e in multi_edges.iter().filter(|e| edges.contains(e)) {
            bound_list(&mut map, e).push(sh.clone());
        }
    }
    let mut merged_to: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
    // The shell that a shell has become, through all steps.
    fn last(m: &IndexedDataMapOfShape<Shape>, s: &Shape) -> Shape {
        let mut s = s.clone();
        while let Some(n) = m.seek(&s) {
            occt_parallel::tick();
            if n.is_same(&s) {
                break;
            }
            s = n.clone();
        }
        s
    }
    for shells in map.values() {
        let new_shell = b.make_shell();
        let mut merge = IndexedMapOfShape::new();
        let mut ismerged = false;
        for sh in shells {
            let from = if merged_to.contains(sh) {
                let r = last(&merged_to, sh);
                if merge.contains(&r) {
                    continue;
                }
                r
            } else {
                ismerged = true;
                sh.clone()
            };
            for f in Explorer::find(&from, ShapeEnum::Face) {
                b.add(&new_shell, &f)?;
            }
            merge.add(&from);
        }
        if merge.extent() > 1 || ismerged {
            for old in merge.iter() {
                merged_to.add(old, new_shell.as_shape().clone());
            }
        }
    }
    let mut new_shells = IndexedMapOfShape::new();
    seq_shells.retain(|s| {
        let changed = merged_to.contains(s);
        if changed {
            new_shells.add(&last(&merged_to, s));
        }
        !changed
    });
    seq_shells.extend(new_shells.iter().cloned());
    Ok(())
}

/// CreateClosedShell: open shells are joined over the multiple edges that both end at.
fn create_closed_shell(open: &mut Vec<Shape>, multi_edges: &IndexedMapOfShape) -> Result<()> {
    let b = Builder;
    let mut new_shells = glue_closed_candidate(open, multi_edges)?;
    let mut i = 0;
    while i + 1 < open.len() {
        occt_parallel::tick();
        let mut is_add = false;
        let mut is_reversed = false;
        let shell = open[i].clone();
        let mut j = i + 1;
        while j < open.len() {
            occt_parallel::tick();
            let (mut dire, mut reve) = (MapOfShape::new(), MapOfShape::new());
            for e in free_edges(&shell).iter().filter(|e| multi_edges.contains(e)) {
                match e.orientation() {
                    Orientation::Forward => {
                        dire.add(e);
                    }
                    Orientation::Reversed => {
                        reve.add(e);
                    }
                    _ => {}
                }
            }
            if dire.is_empty() && reve.is_empty() {
                break;
            }
            let edges2 = free_edges(&open[j]);
            if edges2.is_empty() {
                j += 1;
                continue;
            }
            for e in edges2.iter().filter(|e| multi_edges.contains(e) && (dire.contains(e) || reve.contains(e))) {
                is_add = true;
                if (e.orientation() == Orientation::Forward && dire.contains(e)) || (e.orientation() == Orientation::Reversed && reve.contains(e)) {
                    is_reversed = true;
                }
            }
            if !is_add {
                j += 1;
                continue;
            }
            let other = open.remove(j);
            for f in Explorer::find(&other, ShapeEnum::Face) {
                b.add(&shell, &if is_reversed { f.reversed() } else { f })?;
            }
        }
        i += 1;
    }
    open.append(&mut new_shells);
    Ok(())
}

/// Which faces of a shell are turned against the others, or have wires that run the wrong way round: two neighbours that
/// agree use the edge between them in opposite directions. Of two parts that do not agree it is the one with fewer faces, or
/// either.
fn faces_against_the_others(faces: &[Shape]) -> Vec<bool> {
    let mut uses: IndexedDataMapOfShape<Vec<(usize, Orientation)>> = IndexedDataMapOfShape::new();
    for (i, f) in faces.iter().enumerate() {
        for e in Explorer::find(f, ShapeEnum::Edge).filter(|e| !bt::degenerated(&as_e(e))) {
            let k = uses.add(&e, Vec::new());
            uses.change_from_index(k).push((i, e.orientation()));
        }
    }
    let mut ways: Vec<Vec<(usize, bool)>> = vec![Vec::new(); faces.len()];
    for (_, l) in uses.iter() {
        if let [(f, a), (g, b)] = l[..] {
            if f != g {
                ways[f].push((g, a == b));
                ways[g].push((f, a == b));
            }
        }
    }
    let mut against = vec![false; faces.len()];
    let mut part: Vec<Option<bool>> = vec![None; faces.len()];
    for start in 0..faces.len() {
        let mut open = vec![(start, false)];
        let mut found = Vec::new();
        while let Some((f, turned)) = open.pop() {
            occt_parallel::tick();
            if part[f].is_none() {
                part[f] = Some(turned);
                found.push((f, turned));
                open.extend(ways[f].iter().map(|&(g, not)| (g, turned != not)));
            }
        }
        let turned = found.iter().filter(|x| x.1).count();
        let others = found.len() - turned;
        for (f, t) in found {
            against[f] = turned > 0 && others > 0 && if t { turned <= others } else { others <= turned };
        }
    }
    against
}

impl ShapeFixShell {
    pub fn new() -> Self {
        ShapeFixShell { fix_face_mode: -1, fix_orientation_mode: -1, status: encode_status(Status::Ok), ..Default::default() }
    }
    pub fn from_shell(shell: &Shell) -> Self {
        let mut s = Self::new();
        s.init(shell);
        s
    }
    pub fn init(&mut self, shell: &Shell) {
        self.shape = shell.as_shape().clone();
        self.shell = shell.clone();
        self.nb_shells = 0;
    }
    pub fn set_context(&mut self, context: Option<HReShape>) {
        self.root.set_context(context);
    }
    pub fn context(&self) -> Option<HReShape> {
        self.root.context().cloned()
    }
    pub fn set_messages(&mut self, m: Option<HMessages>) {
        self.root.messages = m.clone();
        self.fix_face.set_messages(m);
    }
    pub fn set_precision(&mut self, preci: f64) {
        self.root.set_precision(preci);
        self.fix_face.set_precision(preci);
    }
    pub fn set_min_tolerance(&mut self, mintol: f64) {
        self.root.set_min_tolerance(mintol);
        self.fix_face.set_min_tolerance(mintol);
    }
    pub fn set_max_tolerance(&mut self, maxtol: f64) {
        self.root.set_max_tolerance(maxtol);
        self.fix_face.set_max_tolerance(maxtol);
    }
    pub fn fix_face_tool(&mut self) -> &mut ShapeFixFace {
        &mut self.fix_face
    }
    /// SetNonManifoldFlag: shells may meet in edges with more than two faces.
    pub fn set_non_manifold_flag(&mut self, v: bool) {
        self.non_manifold = v;
    }
    pub fn shell(&self) -> &Shell {
        &self.shell
    }
    /// Shape: the shell, or a compound when the faces make several shells.
    pub fn shape(&self) -> &Shape {
        &self.shape
    }
    pub fn nb_shells(&self) -> usize {
        self.nb_shells
    }
    /// ErrorFaces: the faces that no orientation fits.
    pub fn error_faces(&self) -> &Compound {
        &self.err_faces
    }
    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    /// Perform: repairs the faces, then their orientation.
    pub fn perform(&mut self) -> Result<bool> {
        let mut status = false;
        let ctx = self.root.context().cloned().unwrap_or_else(HReShape::new);
        self.root.set_context(Some(ctx.clone()));
        self.fix_face.set_context(Some(ctx.clone()));
        if ShapeFixRoot::need_fix(self.fix_face_mode, true) {
            let s = ctx.apply(&self.shell);
            let faces: Vec<Shape> = TIter::new(&s, true, true).collect();
            let doubtful = faces_against_the_others(&faces);
            for (f, doubtful) in faces.iter().zip(doubtful) {
                self.fix_face.init(&as_f(f))?;
                self.fix_face.doubtful = doubtful;
                if self.fix_face.perform()? {
                    status = true;
                    self.status |= encode_status(Status::Done1);
                }
            }
        }
        let newsh = ctx.apply(&self.shell);
        if ShapeFixRoot::need_fix(self.fix_orientation_mode, true) {
            self.fix_face_orientation(&as_shell(&newsh), true, self.non_manifold)?;
        }
        // Shells marked as closed that have free edges are open.
        let mut sas = ShapeAnalysisShell::new();
        for sh in Explorer::find(&ctx.apply(&newsh), ShapeEnum::Shell) {
            if sh.closed() {
                sas.load_shells(&sh);
                sas.check_oriented_shells(&sh, true, false);
                if sas.has_free_edges() {
                    sh.set_closed(false);
                    self.root.warn(&self.shape, CLOSED_FLAG);
                }
                sas.clear();
            }
        }
        if status {
            self.status |= encode_status(Status::Done1);
        }
        if self.status(Status::Done2) {
            status = true;
        }
        Ok(status)
    }

    /// FixFaceOrientation: turns the faces so that neighbours agree, and parts the shell where that needs it.
    pub fn fix_face_orientation(&mut self, shell: &Shell, account_multi_conex: bool, non_manifold: bool) -> Result<bool> {
        let b = Builder;
        let mut done = false;
        let mut seq_shells: Vec<Shape> = Vec::new();
        let mut err_faces: Vec<Shape> = Vec::new();
        let mut lface: Vec<Shape> = Vec::new();
        let mut map_face_shells: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
        self.shell = shell.clone();
        self.shape = shell.as_shape().clone();
        let mut added = MapOfShape::new();
        for f in TIter::new(shell, true, true) {
            if added.add(&f) {
                lface.push(f);
            } else {
                done = true;
            }
        }

        let mut map_edge_faces = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(&self.shell, ShapeEnum::Edge, ShapeEnum::Face, &mut map_edge_faces);
        let mut multi_edges = IndexedMapOfShape::new();
        let mut free_boundaries = false;
        for (e, faces) in map_edge_faces.iter() {
            if !free_boundaries && faces.len() == 1 {
                if !bt::degenerated(&as_e(e)) {
                    free_boundaries = true;
                }
            } else if account_multi_conex && faces.len() > 2 {
                multi_edges.add(e);
            }
        }
        if bt::is_closed(&self.shell) == free_boundaries {
            self.shell.set_closed(!free_boundaries);
            self.root.warn(&self.shape, CLOSED_FLAG);
        }

        while !lface.is_empty() {
            occt_parallel::tick();
            let mut tmp = Vec::new();
            if get_shells(&mut lface, &multi_edges, &mut tmp, &mut map_face_shells, &mut err_faces)? {
                done = true;
            }
            if tmp.is_empty() {
                break;
            }
            seq_shells.append(&mut tmp);
        }
        if !done {
            done = seq_shells.len() > 1;
        }
        let mut is_done = false;
        if !lface.is_empty() && !seq_shells.is_empty() {
            for f in &lface {
                unbind(&mut map_face_shells, f);
            }
            is_done =
                add_multi_conexity_faces(&mut lface, &multi_edges, &mut seq_shells, &map_face_shells, &map_edge_faces, &mut err_faces, non_manifold)?;
        }

        let nb_mult_shell = seq_shells.len();
        if !err_faces.is_empty() {
            self.err_faces = b.make_compound();
            for f in &err_faces {
                b.add(&self.err_faces, f)?;
            }
            if nb_mult_shell != 0 {
                let comp = b.make_compound();
                for s in &seq_shells {
                    b.add(&comp, s)?;
                }
                for f in &err_faces {
                    let sh = b.make_shell();
                    b.add(&sh, f)?;
                    b.add(&comp, &sh)?;
                }
                self.shape = comp.as_shape().clone();
            }
            self.status = encode_status(Status::Fail);
            self.root.warn(&self.shape, "FixAdvShell.FixOrientation.MSG20");
            return Ok(true);
        }

        if nb_mult_shell > 1 {
            let (closed, mut open): (Vec<Shape>, Vec<Shape>) = seq_shells.into_iter().partition(bt::is_closed);
            seq_shells = closed;
            if open.len() > 1 {
                create_closed_shell(&mut open, &multi_edges)?;
            }
            seq_shells.append(&mut open);
        }
        for f in &lface {
            let sh = b.make_shell();
            b.add(&sh, f)?;
            seq_shells.push(sh.as_shape().clone());
        }
        if non_manifold && seq_shells.len() > 1 {
            create_non_manifold_shells(&mut seq_shells, &multi_edges)?;
        }
        if !done {
            done = seq_shells.len() > 1 || is_done;
        }
        if let [one] = &seq_shells[..] {
            self.shell = as_shell(one);
            self.shape = one.clone();
        } else {
            let comp = b.make_compound();
            for s in &seq_shells {
                b.add(&comp, s)?;
            }
            self.shape = comp.as_shape().clone();
        }
        self.nb_shells = seq_shells.len();
        if done {
            self.status = encode_status(Status::Done2);
            if let Some(ctx) = self.root.context() {
                ctx.replace(shell, &self.shape);
            }
            self.root.warn(&self.shape, if self.nb_shells == 1 { "FixAdvShell.FixOrientation.MSG0" } else { "FixAdvShell.FixOrientation.MSG30" });
        }
        Ok(done)
    }
}
