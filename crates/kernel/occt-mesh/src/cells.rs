// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! NCollection_CellFilter (FoundationClasses/TKernel/NCollection/NCollection_CellFilter.hxx) for numbered objects in the
//! plane: the only kind that BRepMesh has. The object that was put in last is the first one looked at in its cell.

use occt_parallel::work;
use occt_gp::XY;
use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// A hash for the number of a cell. Nothing iterates over the cells, so it decides about time only.
#[derive(Clone, Copy, Default)]
pub struct CellHasher(u64);

impl Hasher for CellHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_u64(b as u64);
        }
    }
    #[inline]
    fn write_u64(&mut self, v: u64) {
        let h = (self.0 ^ v).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        self.0 = h ^ (h >> 32);
    }
}

/// Sorts numbered objects into cells of equal size.
#[derive(Clone, Default)]
pub struct Cells {
    size: [f64; 2],
    /// The place of a cell in `lists`.
    at: HashMap<u64, u32, BuildHasherDefault<CellHasher>>,
    /// What is in each cell, the last one put in at the end.
    lists: Vec<Vec<u32>>,
    /// Lists of cells that got empty.
    unused: Vec<u32>,
}

/// The number of the cell along one axis: numbers that an int cannot hold are taken modulo its limit.
#[inline]
fn index(v: f64, size: f64) -> i32 {
    let v = v / size;
    let v = if v > (i32::MAX - 1) as f64 {
        v % i32::MAX as f64
    } else if v < (i32::MIN + 1) as f64 {
        v % i32::MIN as f64
    } else {
        v
    };
    v as i32
}

#[inline]
fn key(x: i32, y: i32) -> u64 {
    ((y as u32 as u64) << 32) | x as u32 as u64
}

impl Cells {
    pub fn new(size_x: f64, size_y: f64) -> Self {
        Cells { size: [size_x, size_y], ..Cells::default() }
    }
    fn cell(&self, p: &XY) -> [i32; 2] {
        [index(p.x(), self.size[0]), index(p.y(), self.size[1])]
    }
    fn for_each_cell(&self, min: &XY, max: &XY, mut act: impl FnMut(u64)) {
        let (a, b) = (self.cell(min), self.cell(max));
        for y in a[1]..=b[1] {
            for x in a[0]..=b[0] {
                act(key(x, y));
            }
        }
    }
    /// Add(Target, PntMin, PntMax): into every cell between the two points.
    pub fn add(&mut self, target: usize, min: &XY, max: &XY) {
        let (a, b) = (self.cell(min), self.cell(max));
        // Every cell keeps an entry, and a circle that is large for the cells has very many of them.
        let across = |i: usize| (b[i] as i64 - a[i] as i64 + 1).max(0) as usize;
        work::ticks(across(0).saturating_mul(across(1)).saturating_mul(4));
        for y in a[1]..=b[1] {
            for x in a[0]..=b[0] {
                let list = *self.at.entry(key(x, y)).or_insert_with(|| {
                    self.unused.pop().unwrap_or_else(|| {
                        self.lists.push(Vec::new());
                        self.lists.len() as u32 - 1
                    })
                });
                self.lists[list as usize].push(target as u32);
            }
        }
    }
    /// Remove(Target, PntMin, PntMax)
    pub fn remove(&mut self, target: usize, min: &XY, max: &XY) {
        let mut cells = Vec::new();
        self.for_each_cell(min, max, |k| cells.push(k));
        for k in cells {
            if let Some(&list) = self.at.get(&k) {
                self.lists[list as usize].retain(|&t| t != target as u32);
                self.drop_if_empty(k, list);
            }
        }
    }
    fn drop_if_empty(&mut self, k: u64, list: u32) {
        if self.lists[list as usize].is_empty() {
            self.at.remove(&k);
            self.unused.push(list);
        }
    }
    /// Inspect(Pnt): shows what is in the cell of `p`. Where `keep` answers false the object leaves that cell.
    pub fn inspect(&mut self, p: &XY, mut keep: impl FnMut(usize) -> bool) {
        let [x, y] = self.cell(p);
        let k = key(x, y);
        let Some(&at) = self.at.get(&k) else { return };
        let list = &mut self.lists[at as usize];
        // From the last to the first; what stays moves up to the end.
        let mut free = list.len();
        for i in (0..list.len()).rev() {
            let t = list[i];
            if keep(t as usize) {
                free -= 1;
                list[free] = t;
            }
        }
        if free > 0 {
            list.drain(..free);
            self.drop_if_empty(k, at);
        }
    }
}
