// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! TopTools maps keyed by shape identity: TopTools_ShapeMapHasher with NCollection_IndexedMap
//! (TopTools_IndexedMapOfShape), NCollection_IndexedDataMap (TopTools_IndexedDataMapOfShapeListOfShape),
//! NCollection_Map (TopTools_MapOfShape), NCollection_DataMap.
//!
//! Keys are compared with `Shape::is_same` (same TShape and location; the orientation is ignored), as
//! TopTools_ShapeMapHasher does. Indices are 1-based like OCCT's and follow insertion order, which is what
//! algorithms rely on. `MapOfShape` iterates in insertion order too; OCCT's NCollection_Map iterates in bucket order,
//! which depends on TShape addresses and so differs from run to run: no OCCT result can depend on it reproducibly.
//!
//! The table is open addressing with linear probing over 32-bit indices into a dense vector of keys, so lookups touch
//! one small array and the keys stay contiguous.

use crate::error::{Error, Result};
use crate::topods::Shape;

#[derive(Clone, Default)]
struct Table {
    /// 0 = empty, otherwise index + 1 into the dense key vector.
    slots: Vec<u32>,
    mask: usize,
}

impl Table {
    #[inline]
    fn find(&self, keys: &[Shape], k: &Shape, h: u64) -> Option<usize> {
        if self.slots.is_empty() {
            return None;
        }
        let mut i = (h as usize) & self.mask;
        // (No tick: how many steps it takes depends on addresses. It ends at a free place, and there always is one.)
        loop {
            let s = self.slots[i];
            if s == 0 {
                return None;
            }
            let idx = (s - 1) as usize;
            if keys[idx].is_same(k) {
                return Some(idx);
            }
            i = (i + 1) & self.mask;
        }
    }
    #[inline]
    fn slot_for_insert(&self, h: u64) -> usize {
        let mut i = (h as usize) & self.mask;
        while self.slots[i] != 0 {
            i = (i + 1) & self.mask;
        }
        i
    }
    fn grow_if_needed(&mut self, keys: &[Shape]) {
        let n = keys.len() + 1;
        if self.slots.is_empty() || n * 4 > self.slots.len() * 3 {
            let cap = (n * 2).next_power_of_two().max(16);
            self.slots = vec![0; cap];
            self.mask = cap - 1;
            for (idx, k) in keys.iter().enumerate() {
                let i = self.slot_for_insert(k.hash_code());
                self.slots[i] = idx as u32 + 1;
            }
        }
    }
    fn reserve(&mut self, keys: &[Shape], n: usize) {
        let need = (n * 4).div_ceil(3) + 1;
        if self.slots.len() < need {
            let cap = need.next_power_of_two().max(16);
            self.slots = vec![0; cap];
            self.mask = cap - 1;
            for (idx, k) in keys.iter().enumerate() {
                let i = self.slot_for_insert(k.hash_code());
                self.slots[i] = idx as u32 + 1;
            }
        }
    }
    /// The slot that holds the key of number `idx`.
    fn slot_of(&self, keys: &[Shape], idx: usize) -> usize {
        let mut i = (keys[idx].hash_code() as usize) & self.mask;
        while self.slots[i] != idx as u32 + 1 {
            i = (i + 1) & self.mask;
        }
        i
    }
    /// Takes the key of number `idx` out; the last one gets its number. `keys`: as they are before.
    fn remove(&mut self, keys: &[Shape], idx: usize) {
        let mut free = self.slot_of(keys, idx);
        let mut i = free;
        // What was put behind the free slot because that was taken moves up.
        loop {
            i = (i + 1) & self.mask;
            let s = self.slots[i];
            if s == 0 {
                break;
            }
            let wanted = (keys[(s - 1) as usize].hash_code() as usize) & self.mask;
            if (i.wrapping_sub(wanted) & self.mask) >= (i.wrapping_sub(free) & self.mask) {
                self.slots[free] = s;
                free = i;
            }
        }
        self.slots[free] = 0;
        let last = keys.len() - 1;
        if idx != last {
            let slot = self.slot_of(keys, last);
            self.slots[slot] = idx as u32 + 1;
        }
    }
}

/// NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> (TopTools_IndexedMapOfShape).
#[derive(Clone, Default)]
pub struct IndexedMapOfShape {
    keys: Vec<Shape>,
    table: Table,
}

impl IndexedMapOfShape {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn with_capacity(n: usize) -> Self {
        let mut m = Self { keys: Vec::with_capacity(n), table: Table::default() };
        m.table.reserve(&m.keys, n);
        m
    }
    /// NCollection_IndexedMap::Add: the 1-based index of the key, added at the end if new. A key already there keeps
    /// the shape first added (with its orientation).
    pub fn add(&mut self, k: &Shape) -> usize {
        let h = k.hash_code();
        if let Some(i) = self.table.find(&self.keys, k, h) {
            return i + 1;
        }
        self.table.grow_if_needed(&self.keys);
        let i = self.table.slot_for_insert(h);
        self.keys.push(k.clone());
        self.table.slots[i] = self.keys.len() as u32;
        self.keys.len()
    }
    /// NCollection_IndexedMap::FindIndex: 1-based, 0 when absent.
    #[inline]
    pub fn find_index(&self, k: &Shape) -> usize {
        self.table.find(&self.keys, k, k.hash_code()).map_or(0, |i| i + 1)
    }
    /// NCollection_IndexedMap::Contains
    #[inline]
    pub fn contains(&self, k: &Shape) -> bool {
        self.find_index(k) != 0
    }
    /// NCollection_IndexedMap::FindKey (1-based). Panics when out of range (OCCT: Standard_OutOfRange).
    #[inline]
    pub fn find_key(&self, i: usize) -> &Shape {
        &self.keys[i - 1]
    }
    /// NCollection_IndexedMap::Extent
    #[inline]
    pub fn extent(&self) -> usize {
        self.keys.len()
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }
    pub fn clear(&mut self) {
        self.keys.clear();
        self.table = Table::default();
    }
    /// NCollection_IndexedMap::RemoveLast
    pub fn remove_last(&mut self) {
        if !self.keys.is_empty() {
            self.remove_from_index(self.keys.len());
        }
    }
    /// NCollection_IndexedMap::RemoveFromIndex: the last key takes the removed key's index (OCCT's swap).
    pub fn remove_from_index(&mut self, i: usize) {
        let n = self.keys.len();
        assert!(i >= 1 && i <= n, "NCollection_IndexedMap::RemoveFromIndex");
        self.table.remove(&self.keys, i - 1);
        self.keys.swap_remove(i - 1);
    }
    /// NCollection_IndexedMap::RemoveKey
    pub fn remove_key(&mut self, k: &Shape) -> bool {
        let i = self.find_index(k);
        if i == 0 {
            return false;
        }
        self.remove_from_index(i);
        true
    }
    /// The keys in index order (index i is at position i - 1).
    #[inline]
    pub fn keys(&self) -> &[Shape] {
        &self.keys
    }
    pub fn iter(&self) -> std::slice::Iter<'_, Shape> {
        self.keys.iter()
    }
}

impl std::ops::Index<usize> for IndexedMapOfShape {
    type Output = Shape;
    /// 1-based, like OCCT's operator().
    fn index(&self, i: usize) -> &Shape {
        self.find_key(i)
    }
}

/// NCollection_IndexedDataMap<TopoDS_Shape, V, TopTools_ShapeMapHasher> (e.g.
/// TopTools_IndexedDataMapOfShapeListOfShape with `V = Vec<Shape>`).
#[derive(Clone)]
pub struct IndexedDataMapOfShape<V> {
    keys: Vec<Shape>,
    values: Vec<V>,
    table: Table,
}

impl<V> Default for IndexedDataMapOfShape<V> {
    fn default() -> Self {
        Self { keys: Vec::new(), values: Vec::new(), table: Table::default() }
    }
}

/// TopTools_IndexedDataMapOfShapeListOfShape.
pub type IndexedDataMapOfShapeListOfShape = IndexedDataMapOfShape<Vec<Shape>>;

impl<V> IndexedDataMapOfShape<V> {
    pub fn new() -> Self {
        Self::default()
    }
    /// NCollection_IndexedDataMap::Add: the 1-based index; an existing key keeps its value (`v` is dropped).
    pub fn add(&mut self, k: &Shape, v: V) -> usize {
        let h = k.hash_code();
        if let Some(i) = self.table.find(&self.keys, k, h) {
            return i + 1;
        }
        self.table.grow_if_needed(&self.keys);
        let i = self.table.slot_for_insert(h);
        self.keys.push(k.clone());
        self.values.push(v);
        self.table.slots[i] = self.keys.len() as u32;
        self.keys.len()
    }
    /// FindIndex: 1-based, 0 when absent.
    #[inline]
    pub fn find_index(&self, k: &Shape) -> usize {
        self.table.find(&self.keys, k, k.hash_code()).map_or(0, |i| i + 1)
    }
    #[inline]
    pub fn contains(&self, k: &Shape) -> bool {
        self.find_index(k) != 0
    }
    #[inline]
    pub fn extent(&self) -> usize {
        self.keys.len()
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }
    /// FindKey (1-based).
    #[inline]
    pub fn find_key(&self, i: usize) -> &Shape {
        &self.keys[i - 1]
    }
    /// FindFromIndex (1-based).
    #[inline]
    pub fn find_from_index(&self, i: usize) -> &V {
        &self.values[i - 1]
    }
    /// ChangeFromIndex (1-based).
    #[inline]
    pub fn change_from_index(&mut self, i: usize) -> &mut V {
        &mut self.values[i - 1]
    }
    /// FindFromKey / Seek.
    #[inline]
    pub fn seek(&self, k: &Shape) -> Option<&V> {
        self.table.find(&self.keys, k, k.hash_code()).map(|i| &self.values[i])
    }
    /// ChangeSeek.
    #[inline]
    pub fn change_seek(&mut self, k: &Shape) -> Option<&mut V> {
        self.table.find(&self.keys, k, k.hash_code()).map(|i| &mut self.values[i])
    }
    pub fn clear(&mut self) {
        self.keys.clear();
        self.values.clear();
        self.table = Table::default();
    }
    /// RemoveFromIndex: the last pair takes the removed index (OCCT's swap).
    pub fn remove_from_index(&mut self, i: usize) {
        let n = self.keys.len();
        assert!(i >= 1 && i <= n, "NCollection_IndexedDataMap::RemoveFromIndex");
        self.table.remove(&self.keys, i - 1);
        self.keys.swap_remove(i - 1);
        self.values.swap_remove(i - 1);
    }
    pub fn keys(&self) -> &[Shape] {
        &self.keys
    }
    pub fn values(&self) -> &[V] {
        &self.values
    }
    pub fn iter(&self) -> impl Iterator<Item = (&Shape, &V)> {
        self.keys.iter().zip(self.values.iter())
    }
}

/// NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> (TopTools_MapOfShape): a set by IsSame. Iteration is in
/// insertion order (see the module note).
#[derive(Clone, Default)]
pub struct MapOfShape {
    inner: IndexedMapOfShape,
}

impl MapOfShape {
    pub fn new() -> Self {
        Self::default()
    }
    /// NCollection_Map::Add: true when the key was not there.
    pub fn add(&mut self, k: &Shape) -> bool {
        let n = self.inner.extent();
        self.inner.add(k) > n
    }
    #[inline]
    pub fn contains(&self, k: &Shape) -> bool {
        self.inner.contains(k)
    }
    /// NCollection_Map::Remove: true when the key was there.
    pub fn remove(&mut self, k: &Shape) -> bool {
        self.inner.remove_key(k)
    }
    #[inline]
    pub fn extent(&self) -> usize {
        self.inner.extent()
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }
    pub fn clear(&mut self) {
        self.inner.clear()
    }
    pub fn iter(&self) -> std::slice::Iter<'_, Shape> {
        self.inner.iter()
    }
}

/// NCollection_DataMap<TopoDS_Shape, V, TopTools_ShapeMapHasher>. Iteration is in insertion order, except that the last
/// key takes the place of a removed one (see the module note).
#[derive(Clone)]
pub struct DataMapOfShape<V> {
    inner: IndexedDataMapOfShape<V>,
}

impl<V> Default for DataMapOfShape<V> {
    fn default() -> Self {
        Self { inner: IndexedDataMapOfShape::default() }
    }
}

impl<V> DataMapOfShape<V> {
    pub fn new() -> Self {
        Self::default()
    }
    /// NCollection_DataMap::Bind: true when the key was not there. The value of a key already there is replaced, the
    /// key itself stays.
    pub fn bind(&mut self, k: &Shape, v: V) -> bool {
        if let Some(old) = self.inner.change_seek(k) {
            *old = v;
            return false;
        }
        self.inner.add(k, v);
        true
    }
    /// NCollection_DataMap::Bound: binds as `bind` does and returns the bound value.
    pub fn bound(&mut self, k: &Shape, v: V) -> &mut V {
        let i = self.inner.find_index(k);
        if i != 0 {
            let old = self.inner.change_from_index(i);
            *old = v;
            return old;
        }
        let i = self.inner.add(k, v);
        self.inner.change_from_index(i)
    }
    /// The value of the key; when the key is not there it is bound to the default value first.
    pub fn bound_or_default(&mut self, k: &Shape) -> &mut V
    where
        V: Default,
    {
        let i = match self.inner.find_index(k) {
            0 => self.inner.add(k, V::default()),
            i => i,
        };
        self.inner.change_from_index(i)
    }
    /// NCollection_DataMap::IsBound
    #[inline]
    pub fn is_bound(&self, k: &Shape) -> bool {
        self.inner.contains(k)
    }
    /// NCollection_DataMap::UnBind: true when the key was there.
    pub fn unbind(&mut self, k: &Shape) -> bool {
        let i = self.inner.find_index(k);
        if i == 0 {
            return false;
        }
        self.inner.remove_from_index(i);
        true
    }
    /// NCollection_DataMap::Seek
    #[inline]
    pub fn seek(&self, k: &Shape) -> Option<&V> {
        self.inner.seek(k)
    }
    /// NCollection_DataMap::ChangeSeek
    #[inline]
    pub fn change_seek(&mut self, k: &Shape) -> Option<&mut V> {
        self.inner.change_seek(k)
    }
    /// NCollection_DataMap::Find and operator(): the key has to be there (OCCT: Standard_NoSuchObject).
    #[inline]
    pub fn find(&self, k: &Shape) -> Result<&V> {
        self.inner.seek(k).ok_or(Error::NoSuchObject("NCollection_DataMap::Find"))
    }
    /// NCollection_DataMap::ChangeFind and the changing operator(): the key has to be there.
    #[inline]
    pub fn change_find(&mut self, k: &Shape) -> Result<&mut V> {
        self.inner.change_seek(k).ok_or(Error::NoSuchObject("NCollection_DataMap::ChangeFind"))
    }
    /// NCollection_DataMap::Extent
    #[inline]
    pub fn extent(&self) -> usize {
        self.inner.extent()
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }
    pub fn clear(&mut self) {
        self.inner.clear()
    }
    pub fn keys(&self) -> &[Shape] {
        self.inner.keys()
    }
    pub fn iter(&self) -> impl Iterator<Item = (&Shape, &V)> {
        self.inner.iter()
    }
}
