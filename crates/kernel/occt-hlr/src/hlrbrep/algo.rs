// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_Algo`, `HLRBRep_InternalAlgo` and `HLRBRep_ShapeBounds`: the shapes of a drawing, and which of
//! them hides which.

use super::data::HlrData;
use super::edge_data::FaceIterator;
use super::{hider, shape_to_hlr};
use crate::brep_top_adaptor::MapOfShapeTool;
use crate::hlralgo::{add_min_max, decode_min_max, encode_min_max, MinMaxIndices, Projector};
use crate::hlrtopobrep::OutLiner;
use crate::{Error, Result};
use occt_geom::SurfaceType;
use occt_topo::top_abs::Orientation;
use occt_topo::Shape;

/// HLRBRep_ShapeBounds: a shape and the numbers of its vertices, edges and faces in the data of the drawing.
#[derive(Clone)]
pub struct ShapeBounds {
    shape: OutLiner,
    nb_iso: i32,
    pub vertices: (usize, usize),
    pub edges: (usize, usize),
    pub faces: (usize, usize),
    min_max: MinMaxIndices,
}

impl ShapeBounds {
    pub fn shape(&self) -> &OutLiner {
        &self.shape
    }
}

/// HLRBRep_Algo. Shapes are numbered from 1.
#[derive(Clone, Default)]
pub struct Algo {
    ds: Option<HlrData>,
    proj: Projector,
    shapes: Vec<ShapeBounds>,
    tools: MapOfShapeTool,
    failures: Vec<Error>,
    /// How many of them come from the last update.
    failures_of_update: usize,
    as_occt: bool,
}

impl Algo {
    pub fn new() -> Self {
        Self::default()
    }
    /// Draws to the last bit what OCCT draws, for comparing: bad approximations of outlines stay, and what is hidden is
    /// known by the count of the crossings alone. To be called before the shapes are added.
    pub fn set_as_occt(&mut self, on: bool) {
        self.as_occt = on;
    }
    /// Add(S, nbIso)
    pub fn add(&mut self, s: &Shape, nb_iso: i32) {
        self.load(OutLiner::new(s.clone()), nb_iso);
    }
    /// Load(S, nbIso)
    pub fn load(&mut self, mut shape: OutLiner, nb_iso: i32) {
        shape.set_as_occt(self.as_occt);
        self.shapes.push(ShapeBounds {
            shape,
            nb_iso,
            vertices: (0, 0),
            edges: (0, 0),
            faces: (0, 0),
            min_max: MinMaxIndices::default(),
        });
        self.forget_drawing();
    }
    fn forget_drawing(&mut self) {
        self.ds = None;
        self.failures.clear();
        self.failures_of_update = 0;
    }
    /// Remove(I)
    pub fn remove(&mut self, i: usize) -> Result<()> {
        self.shape_bounds(i)?;
        self.shapes.remove(i - 1);
        self.tools.clear();
        self.forget_drawing();
        Ok(())
    }
    /// Index(S): the number of the shape, given itself or with its outlines; 0 when it is not here.
    pub fn index(&self, s: &Shape) -> usize {
        let is = |b: &ShapeBounds| b.shape.original_shape().is_equal(s) || b.shape.outlined_shape().is_equal(s);
        self.shapes.iter().position(is).map_or(0, |i| i + 1)
    }
    pub fn nb_shapes(&self) -> usize {
        self.shapes.len()
    }
    pub fn shape_bounds(&self, i: usize) -> Result<&ShapeBounds> {
        i.checked_sub(1).and_then(|i| self.shapes.get(i)).ok_or(Error::OutOfRange("HLRBRep_InternalAlgo: unknown Shape"))
    }
    /// OutLinedShapeNullify()
    pub fn nullify_outlined_shapes(&mut self) {
        for s in &mut self.shapes {
            s.shape.nullify_outlined_shape();
        }
    }
    /// Projector(P)
    pub fn set_projector(&mut self, p: Projector) {
        self.proj = p;
    }
    pub fn projector(&self) -> &Projector {
        &self.proj
    }
    /// DataStructure()
    pub fn data_structure(&self) -> Option<&HlrData> {
        self.ds.as_ref()
    }
    pub(super) fn data_mut(&mut self) -> Option<&mut HlrData> {
        self.ds.as_mut()
    }
    /// What OCCT catches and passes over, of the last update and of the last hiding of everything with what was hidden
    /// since: a shape whose outlines cannot be found is left out of the drawing, an edge whose crossings with a face
    /// cannot be found keeps what was hidden of it before.
    pub fn failures(&self) -> &[Error] {
        &self.failures
    }

    /// Update(): finds the outlines of the shapes and sees everything with the projector.
    pub fn update(&mut self) -> Result<()> {
        if self.shapes.is_empty() {
            return Ok(());
        }
        self.failures.clear();
        let mut loaded = Vec::with_capacity(self.shapes.len());
        for sb in &mut self.shapes {
            let ds = match shape_to_hlr::load(&mut sb.shape, &self.proj, &mut self.tools, sb.nb_iso) {
                Ok(ds) => ds,
                Err(e) if e.is_not_implemented() => return Err(e),
                Err(e) => {
                    self.failures.push(e);
                    HlrData::new(0, 0, 0)
                }
            };
            sb.vertices = (1, ds.nb_vertices);
            sb.edges = (1, ds.nb_edges());
            sb.faces = (1, ds.nb_faces());
            loaded.push(ds);
        }
        self.failures_of_update = self.failures.len();
        let mut ds = if loaded.len() == 1 {
            loaded.remove(0)
        } else {
            let total = |n: fn(&HlrData) -> usize| loaded.iter().map(n).sum();
            let mut all = HlrData::new(total(|d| d.nb_vertices), total(|d| d.nb_edges()), total(|d| d.nb_faces()));
            let (mut nv, mut ne, mut nf) = (0, 0, 0);
            for (sb, d) in self.shapes.iter_mut().zip(loaded) {
                let sizes = (d.nb_vertices, d.nb_edges(), d.nb_faces());
                for (range, n) in [(&mut sb.vertices, nv), (&mut sb.edges, ne), (&mut sb.faces, nf)] {
                    range.0 += n;
                    range.1 += n;
                }
                all.write(d, nv, ne, nf);
                nv += sizes.0;
                ne += sizes.1;
                nf += sizes.2;
            }
            all
        };
        ds.update(&self.proj)?;
        for sb in &mut self.shapes {
            let mut shape_box: Option<(MinMaxIndices, MinMaxIndices)> = None;
            let mut add = |mm: &MinMaxIndices| {
                let (mut min, mut max) = (MinMaxIndices::default(), MinMaxIndices::default());
                decode_min_max(mm, &mut min, &mut max);
                match &mut shape_box {
                    None => shape_box = Some((min, max)),
                    Some(b) => add_min_max(&min, &max, &mut b.0, &mut b.1),
                }
            };
            for e in sb.edges.0..=sb.edges.1 {
                add(&ds.edges[e].min_max);
            }
            for f in sb.faces.0..=sb.faces.1 {
                add(&ds.face(f)?.wires.min_max);
            }
            let (min, max) = shape_box.unwrap_or_default();
            encode_min_max(&min, &max, &mut sb.min_max);
        }
        self.ds = Some(ds);
        Ok(())
    }

    /// InitEdgeStatus(): the edges of faces that look away start hidden, the others seen.
    fn init_edge_status(&mut self) {
        let Some(ds) = &mut self.ds else { return };
        let HlrData { edges, faces, .. } = ds;
        for ed in edges[1..].iter_mut().filter(|e| e.selected) {
            ed.status.show_all();
        }
        for fd in faces.iter().flatten().filter(|f| f.selected) {
            let mut it = FaceIterator::new(fd);
            while it.more_edge() {
                occt_parallel::tick();
                let ed = &mut edges[it.edge(fd)];
                if ed.selected {
                    ed.status.hide_all();
                }
                it.next_edge(fd);
            }
        }
        for fd in faces.iter().flatten() {
            let mut visible = true;
            if fd.selected && fd.closed {
                if fd.side {
                    visible = false;
                } else if !fd.with_out_l {
                    visible = match fd.orientation {
                        Orientation::Reversed => fd.back,
                        Orientation::Forward => !fd.back,
                        _ => true,
                    };
                }
            }
            if visible {
                let mut it = FaceIterator::new(fd);
                while it.more_edge() {
                    occt_parallel::tick();
                    let ed = &mut edges[it.edge(fd)];
                    if ed.selected && !ed.vertical {
                        ed.status.show_all();
                    }
                    it.next_edge(fd);
                }
            }
        }
    }

    /// Select()
    pub fn select_all(&mut self) {
        let Some(ds) = &mut self.ds else { return };
        ds.edges.iter_mut().for_each(|e| e.selected = true);
        ds.faces.iter_mut().flatten().for_each(|f| f.selected = true);
    }
    /// Select(I)
    pub fn select(&mut self, i: usize) -> Result<()> {
        self.select_edges(i)?;
        self.select_faces(i)
    }
    /// SelectEdge(I)
    pub fn select_edges(&mut self, i: usize) -> Result<()> {
        let (e1, e2) = self.shape_bounds(i)?.edges;
        if let Some(ds) = &mut self.ds {
            ds.edges.iter_mut().enumerate().for_each(|(e, ed)| ed.selected = e >= e1 && e <= e2);
        }
        Ok(())
    }
    /// SelectFace(I)
    pub fn select_faces(&mut self, i: usize) -> Result<()> {
        let (f1, f2) = self.shape_bounds(i)?.faces;
        if let Some(ds) = &mut self.ds {
            for (f, fd) in ds.faces.iter_mut().enumerate() {
                if let Some(fd) = fd {
                    fd.selected = f >= f1 && f <= f2;
                }
            }
        }
        Ok(())
    }

    /// ShowAll() and HideAll(), or with a shape ShowAll(I) and HideAll(I), which select it.
    pub fn set_all_visible(&mut self, visible: bool, shape: Option<usize>) -> Result<()> {
        if let Some(i) = shape {
            self.select(i)?;
        }
        let Some(ds) = &mut self.ds else { return Ok(()) };
        for ed in ds.edges[1..].iter_mut().filter(|e| shape.is_none() || e.selected) {
            if visible {
                ed.status.show_all();
            } else {
                ed.status.hide_all();
            }
        }
        Ok(())
    }

    /// PartialHide(): hides every shape by itself only.
    pub fn partial_hide(&mut self) -> Result<()> {
        self.failures.truncate(self.failures_of_update);
        for i in 1..=self.shapes.len() {
            self.hide_by_itself(i)?;
        }
        self.select_all();
        Ok(())
    }
    /// Hide(): hides every shape by itself and by the others.
    pub fn hide(&mut self) -> Result<()> {
        self.failures.truncate(self.failures_of_update);
        let n = self.shapes.len();
        for i in 1..=n {
            self.hide_by_itself(i)?;
        }
        for i in 1..=n {
            for j in (1..=n).filter(|j| *j != i) {
                self.hide_by(i, j)?;
            }
        }
        self.select_all();
        Ok(())
    }
    /// Hide(I)
    pub fn hide_by_itself(&mut self, i: usize) -> Result<()> {
        self.select(i)?;
        self.init_edge_status();
        self.hide_selected(i)
    }
    /// Hide(I, J): hides shape I by shape J.
    pub fn hide_by(&mut self, i: usize, j: usize) -> Result<()> {
        if i == j {
            return self.hide_by_itself(i);
        }
        let (bi, bj) = (self.shape_bounds(i)?.min_max, self.shape_bounds(j)?.min_max);
        if bj.meets(&bi) {
            self.select_edges(i)?;
            self.select_faces(j)?;
            self.hide_selected(i)?;
        }
        Ok(())
    }

    /// HideSelected(I, SideFace). HLRBRep_Hider::OwnHiding, for the faces seen from the side, is empty.
    fn hide_selected(&mut self, i: usize) -> Result<()> {
        let sb = self.shape_bounds(i)?;
        let (min_max, (e1, e2)) = (sb.min_max, sb.edges);
        let Some(ds) = &mut self.ds else { return Ok(()) };
        if e2 < e1 {
            return Ok(());
        }
        ds.init_bound_sort(&min_max, e1, e2);
        if ds.nb_faces() == 0 {
            return Ok(());
        }
        for f in hiding_order(ds)? {
            let fd = ds.face(f)?;
            if fd.selected && fd.hiding {
                hider::hide(ds, f, &mut self.tools, self.as_occt, &mut self.failures)?;
            }
        }
        Ok(())
    }
}

/// The faces in the order in which they hide: the simple kinds first, of one kind the big ones first. The sort is
/// OCCT's own heap sort, whose order of equal faces counts; two faces stay as they are.
fn hiding_order(ds: &HlrData) -> Result<Vec<usize>> {
    let nf = ds.nb_faces();
    let mut keys = vec![(0, 0.0)];
    for f in 1..=nf {
        let fd = ds.face(f)?;
        let mut val = match fd.geometry.get_type() {
            SurfaceType::Plane => 10,
            SurfaceType::Cylinder => 9,
            SurfaceType::Cone => 8,
            SurfaceType::Sphere => 7,
            SurfaceType::Torus => 6,
            _ => 0,
        };
        if fd.cut {
            val -= 10;
        }
        if fd.side {
            val -= 100;
        }
        if fd.with_out_l {
            val -= 20;
        }
        keys.push((val, fd.size));
    }
    let after = |a: usize, b: usize| keys[a].0 > keys[b].0 || (keys[a].0 == keys[b].0 && keys[a].1 > keys[b].1);
    let mut index: Vec<usize> = (0..=nf).collect();
    if nf > 2 {
        let mut l = (nf >> 1) + 1;
        let mut ir = nf;
        loop {
            occt_parallel::tick();
            let rra;
            if l > 1 {
                l -= 1;
                rra = index[l];
            } else {
                rra = index[ir];
                index[ir] = index[1];
                ir -= 1;
                if ir == 1 {
                    index[1] = rra;
                    break;
                }
            }
            let mut i = l;
            let mut k = l + l;
            while k <= ir {
                occt_parallel::tick();
                if k < ir && after(index[k], index[k + 1]) {
                    k += 1;
                }
                if after(rra, index[k]) {
                    index[i] = index[k];
                    i = k;
                    k <<= 1;
                } else {
                    k = ir + 1;
                }
            }
            index[i] = rra;
        }
    }
    index.remove(0);
    Ok(index)
}
