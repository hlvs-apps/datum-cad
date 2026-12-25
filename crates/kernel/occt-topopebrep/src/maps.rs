// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Maps keyed by shapes with `TopoDS_Shape::IsEqual`, orientation included: `NCollection_IndexedMap<TopoDS_Shape>`
//! and `NCollection_IndexedDataMap<TopoDS_Shape, V>` without `TopTools_ShapeMapHasher`. The maps that leave the
//! orientation out are in `occt_topo`. And maps keyed by numbers, which go through their entries as the C++ does.

use std::collections::{BTreeMap, HashMap};

use occt_topo::Shape;

/// `NCollection_IndexedMap<TopoDS_Shape>`: indices start at 1 and follow the order of insertion.
#[derive(Clone, Debug, Default)]
pub struct IndexedMapOfOrientedShape {
    keys: Vec<Shape>,
    table: HashMap<u64, Vec<usize>>,
}

impl IndexedMapOfOrientedShape {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Add`: the index of the key, new or not.
    pub fn add(&mut self, k: &Shape) -> i32 {
        let i = self.find_index(k);
        if i != 0 {
            return i;
        }
        self.keys.push(k.clone());
        self.table.entry(k.hash_code()).or_default().push(self.keys.len());
        self.keys.len() as i32
    }

    /// `FindIndex`: 0 when the key is not there.
    pub fn find_index(&self, k: &Shape) -> i32 {
        self.table
            .get(&k.hash_code())
            .and_then(|l| l.iter().find(|&&i| self.keys.get(i - 1).is_some_and(|s| s.is_equal(k))))
            .map_or(0, |&i| i as i32)
    }

    pub fn contains(&self, k: &Shape) -> bool {
        self.find_index(k) != 0
    }

    /// `FindKey`.
    pub fn find_key(&self, i: i32) -> Option<&Shape> {
        usize::try_from(i).ok().and_then(|i| i.checked_sub(1)).and_then(|i| self.keys.get(i))
    }

    pub fn extent(&self) -> i32 {
        self.keys.len() as i32
    }

    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }

    pub fn clear(&mut self) {
        self.keys.clear();
        self.table.clear();
    }

    pub fn iter(&self) -> std::slice::Iter<'_, Shape> {
        self.keys.iter()
    }
}

/// `NCollection_DataMap<int, V>`.
///
/// It goes through its entries in the order of the C++: bucket by bucket, in a bucket the newest first. The bucket of a
/// key is the key modulo the number of buckets, so the order depends on nothing but the keys and when they came. The
/// functions of the data structure that go through such a map hand its order on to their results.
#[derive(Clone, Debug)]
pub struct DataMapOfInteger<V> {
    values: BTreeMap<i32, V>,
    buckets: Vec<Vec<i32>>,
}

impl<V> Default for DataMapOfInteger<V> {
    fn default() -> Self {
        Self::new()
    }
}

/// `NCollection_Primes::NextPrimeForMap`: the numbers of buckets.
const PRIMES: [usize; 24] = [
    101, 1009, 2003, 5003, 10007, 20011, 37003, 57037, 65003, 100019, 209953, 472393, 995329, 2359297, 4478977, 9437185,
    17915905, 35831809, 71663617, 150994945, 301989889, 573308929, 1019215873, 2038431745,
];

fn next_prime_for_map(n: usize) -> usize {
    PRIMES.iter().copied().find(|&p| p > n).unwrap_or(n + 1)
}

impl<V> DataMapOfInteger<V> {
    pub fn new() -> Self {
        Self { values: BTreeMap::new(), buckets: Vec::new() }
    }

    /// `myHasher(theKey) % theUpperBound`: the hash of a number is the number itself, as an unsigned one.
    fn bucket_of(k: i32, nb: usize) -> usize {
        (i64::from(k) as u64 % nb as u64) as usize
    }

    fn resize(&mut self, n: usize) {
        let nb = next_prime_for_map(n);
        if nb <= self.buckets.len() {
            return;
        }
        let mut new: Vec<Vec<i32>> = vec![Vec::new(); nb];
        for k in self.buckets.iter().flat_map(|b| b.iter().rev()) {
            if let Some(b) = new.get_mut(Self::bucket_of(*k, nb)) {
                b.push(*k);
            }
        }
        self.buckets = new;
    }

    /// `Bind`: `false` when the key was there, its value is then replaced.
    pub fn bind(&mut self, k: i32, v: V) -> bool {
        if self.values.is_empty() || self.values.len() > self.buckets.len() {
            self.resize(self.values.len());
        }
        if self.values.insert(k, v).is_some() {
            return false;
        }
        let i = Self::bucket_of(k, self.buckets.len());
        if let Some(b) = self.buckets.get_mut(i) {
            b.push(k);
        }
        true
    }

    /// `UnBind`.
    pub fn un_bind(&mut self, k: i32) -> bool {
        if self.values.remove(&k).is_none() {
            return false;
        }
        let i = Self::bucket_of(k, self.buckets.len());
        if let Some(b) = self.buckets.get_mut(i) {
            b.retain(|&x| x != k);
        }
        true
    }

    /// `IsBound`.
    pub fn is_bound(&self, k: i32) -> bool {
        self.values.contains_key(&k)
    }

    /// `Seek`.
    pub fn seek(&self, k: i32) -> Option<&V> {
        self.values.get(&k)
    }

    /// `ChangeSeek`.
    pub fn change_seek(&mut self, k: i32) -> Option<&mut V> {
        self.values.get_mut(&k)
    }

    pub fn extent(&self) -> i32 {
        self.values.len() as i32
    }

    /// `Clear()`: the number of buckets stays.
    pub fn clear(&mut self) {
        self.values.clear();
        self.buckets.iter_mut().for_each(Vec::clear);
    }

    /// The keys in the order of the C++ iterator.
    pub fn keys(&self) -> impl Iterator<Item = i32> + '_ {
        // A bucket holds its newest key last.
        self.buckets.iter().flat_map(|b| b.iter().rev().copied())
    }

    /// The key after `k` in that order; the first one for `None`.
    pub fn key_after(&self, k: Option<i32>) -> Option<i32> {
        let mut from = 0;
        if let Some(k) = k {
            if self.buckets.is_empty() {
                return None;
            }
            from = Self::bucket_of(k, self.buckets.len());
            let b = self.buckets.get(from)?;
            let at = b.iter().position(|&x| x == k)?;
            if at > 0 {
                return b.get(at - 1).copied();
            }
            from += 1;
        }
        self.buckets.iter().skip(from).find_map(|b| b.last().copied())
    }

    /// The keys and values in the order of the C++ iterator.
    pub fn iter(&self) -> impl Iterator<Item = (i32, &V)> {
        self.keys().filter_map(|k| self.values.get(&k).map(|v| (k, v)))
    }
}
