// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `NCollection_Map` and `NCollection_DataMap` for keys whose hash is a number (integers, pairs of integers).
//!
//! OCCT iterates over such maps bucket by bucket, and what it does in that order (which vertex is made first, in which
//! order parts are joined) shows in its results. This map has the same buckets, so the order is the same, on every
//! machine and in every run.

/// A key with the hash that OCCT's `std::hash` of it gives.
pub trait NcKey: Copy + PartialEq {
    fn nc_hash(&self) -> u64;
}

impl NcKey for i32 {
    #[inline]
    fn nc_hash(&self) -> u64 {
        *self as i64 as u64
    }
}

/// `opencascade::MurmurHash::MurmurHash64A` with OCCT's seed, of whole 64-bit words.
pub fn murmur_hash64a(words: &[u64]) -> u64 {
    const MUL: u64 = (0xc6a4_a793_u64 << 32) + 0x5bd1_e995;
    let mix = |v: u64| v ^ (v >> 47);
    let mut h = 0xA329_F1D3_A586_u64 ^ (words.len() as u64 * 8).wrapping_mul(MUL);
    for w in words {
        h = (h ^ mix(w.wrapping_mul(MUL)).wrapping_mul(MUL)).wrapping_mul(MUL);
    }
    mix(mix(h).wrapping_mul(MUL))
}

/// `NCollection_Primes::NextPrimeForMap`.
fn next_prime_for_map(n: usize) -> usize {
    const PRIMES: [usize; 24] = [
        101, 1009, 2003, 5003, 10007, 20011, 37003, 57037, 65003, 100019, 209953, 472393, 995329, 2359297, 4478977,
        9437185, 17915905, 35831809, 71663617, 150994945, 301989889, 573308929, 1019215873, 2038431745,
    ];
    PRIMES.into_iter().find(|&p| p > n).unwrap_or(n + 1)
}

const END: u32 = u32::MAX;

#[derive(Debug)]
struct Node<K, V> {
    key: K,
    value: V,
    next: u32,
}

/// `NCollection_DataMap<K, V>`.
#[derive(Debug)]
pub struct NcMap<K, V> {
    nb_buckets: usize,
    /// The first node of each bucket; empty until something is added.
    heads: Vec<u32>,
    nodes: Vec<Option<Node<K, V>>>,
    free: Vec<u32>,
    size: usize,
}

impl<K: NcKey, V> Default for NcMap<K, V> {
    fn default() -> Self {
        Self::new()
    }
}

impl<K: NcKey, V> NcMap<K, V> {
    pub fn new() -> Self {
        Self::with_buckets(1)
    }

    pub fn with_buckets(nb_buckets: usize) -> Self {
        Self { nb_buckets, heads: Vec::new(), nodes: Vec::new(), free: Vec::new(), size: 0 }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.size
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.size == 0
    }

    #[inline]
    fn bucket(key: &K, nb: usize) -> usize {
        (key.nc_hash() % nb as u64) as usize
    }

    /// `ReSize`.
    fn resize(&mut self, extent: usize) {
        let mut nb = next_prime_for_map(extent);
        if nb <= self.nb_buckets {
            if !self.heads.is_empty() {
                return;
            }
            nb = self.nb_buckets;
        }
        let old = std::mem::replace(&mut self.heads, vec![END; nb]);
        for mut at in old {
            while at != END {
                occt_parallel::tick();
                let Some(node) = self.nodes[at as usize].as_mut() else { break };
                let next = node.next;
                let head = &mut self.heads[Self::bucket(&node.key, nb)];
                node.next = *head;
                *head = at;
                at = next;
            }
        }
        self.nb_buckets = nb;
    }

    fn find(&self, key: &K) -> Option<u32> {
        if self.size == 0 {
            return None;
        }
        let mut at = self.heads[Self::bucket(key, self.nb_buckets)];
        while at != END {
            occt_parallel::tick();
            let node = self.nodes[at as usize].as_ref()?;
            if node.key == *key {
                return Some(at);
            }
            at = node.next;
        }
        None
    }

    /// `Bind`: the value that was there before, which is replaced.
    pub fn insert(&mut self, key: K, value: V) -> Option<V> {
        if self.size == 0 || self.size > self.nb_buckets {
            self.resize(self.size);
        }
        if let Some(at) = self.find(&key) {
            return self.nodes[at as usize].as_mut().map(|n| std::mem::replace(&mut n.value, value));
        }
        let head = &mut self.heads[Self::bucket(&key, self.nb_buckets)];
        let node = Some(Node { key, value, next: *head });
        *head = match self.free.pop() {
            Some(at) => {
                self.nodes[at as usize] = node;
                at
            }
            None => {
                self.nodes.push(node);
                (self.nodes.len() - 1) as u32
            }
        };
        self.size += 1;
        None
    }

    #[inline]
    pub fn contains_key(&self, key: &K) -> bool {
        self.find(key).is_some()
    }

    pub fn get(&self, key: &K) -> Option<&V> {
        self.nodes[self.find(key)? as usize].as_ref().map(|n| &n.value)
    }

    pub fn get_mut(&mut self, key: &K) -> Option<&mut V> {
        let at = self.find(key)? as usize;
        self.nodes[at].as_mut().map(|n| &mut n.value)
    }

    /// The value of the key, which is bound to `make()` if it has none.
    pub fn get_or_insert_with(&mut self, key: K, make: impl FnOnce() -> V) -> &mut V {
        let at = match self.find(&key) {
            Some(at) => at,
            None => {
                self.insert(key, make());
                self.heads[Self::bucket(&key, self.nb_buckets)]
            }
        };
        match &mut self.nodes[at as usize] {
            Some(node) => &mut node.value,
            None => unreachable!("a node that was just found or made"),
        }
    }

    /// The value of the key, which is bound to an empty one if it has none.
    pub fn or_default(&mut self, key: K) -> &mut V
    where
        V: Default,
    {
        self.get_or_insert_with(key, V::default)
    }

    /// `UnBind`.
    pub fn remove(&mut self, key: &K) -> Option<V> {
        let at = self.find(key)?;
        let node = self.nodes[at as usize].take()?;
        self.free.push(at);
        self.size -= 1;
        let bucket = Self::bucket(key, self.nb_buckets);
        if self.heads[bucket] == at {
            self.heads[bucket] = node.next;
        } else {
            let mut before = self.heads[bucket];
            while let Some(n) = self.nodes.get_mut(before as usize).and_then(Option::as_mut) {
                occt_parallel::tick();
                if n.next == at {
                    n.next = node.next;
                    break;
                }
                before = n.next;
            }
        }
        Some(node.value)
    }

    /// `Clear` without giving the buckets back.
    pub fn clear(&mut self) {
        self.heads.fill(END);
        self.nodes.clear();
        self.free.clear();
        self.size = 0;
    }

    /// The nodes in the order of OCCT's iterator.
    fn order(&self) -> impl Iterator<Item = &Node<K, V>> + '_ {
        let mut heads = self.heads.iter();
        let mut at = END;
        std::iter::from_fn(move || loop {
            occt_parallel::tick();
            if at != END {
                let node = self.nodes[at as usize].as_ref()?;
                at = node.next;
                return Some(node);
            }
            at = *heads.next()?;
        })
    }

    pub fn iter(&self) -> impl Iterator<Item = (&K, &V)> + '_ {
        self.order().map(|n| (&n.key, &n.value))
    }

    pub fn keys(&self) -> impl Iterator<Item = &K> + '_ {
        self.order().map(|n| &n.key)
    }

    pub fn values(&self) -> impl Iterator<Item = &V> + '_ {
        self.order().map(|n| &n.value)
    }
}

/// The copy constructor and `Assign`: the elements go one by one into a map with as many buckets.
impl<K: NcKey, V: Clone> Clone for NcMap<K, V> {
    fn clone(&self) -> Self {
        let mut m = Self::with_buckets(self.nb_buckets);
        self.iter().for_each(|(k, v)| {
            m.insert(*k, v.clone());
        });
        m
    }
}

impl<K: NcKey, V: PartialEq> PartialEq for NcMap<K, V> {
    fn eq(&self, other: &Self) -> bool {
        self.size == other.size && self.iter().all(|(k, v)| other.get(k) == Some(v))
    }
}

/// `NCollection_Map<K>`.
#[derive(Debug, Clone, PartialEq)]
pub struct NcSet<K: NcKey>(NcMap<K, ()>);

impl<K: NcKey> Default for NcSet<K> {
    fn default() -> Self {
        Self::new()
    }
}

impl<K: NcKey> NcSet<K> {
    pub fn new() -> Self {
        Self(NcMap::new())
    }

    /// `Add`: whether it is new.
    #[inline]
    pub fn insert(&mut self, key: K) -> bool {
        self.0.insert(key, ()).is_none()
    }

    #[inline]
    pub fn contains(&self, key: &K) -> bool {
        self.0.contains_key(key)
    }

    /// `Remove`: whether it was there.
    pub fn remove(&mut self, key: &K) -> bool {
        self.0.remove(key).is_some()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.0.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    pub fn clear(&mut self) {
        self.0.clear();
    }

    pub fn iter(&self) -> impl Iterator<Item = &K> + '_ {
        self.0.keys()
    }

    /// `Unite`: whether anything was added.
    pub fn unite(&mut self, other: &Self) -> bool {
        let before = self.len();
        self.extend(other.iter().copied());
        self.len() > before
    }

    /// `HasIntersection`.
    pub fn has_intersection(&self, other: &Self) -> bool {
        let (small, large) = if self.len() < other.len() { (self, other) } else { (other, self) };
        small.iter().any(|k| large.contains(k))
    }
}

impl<K: NcKey> Extend<K> for NcSet<K> {
    fn extend<I: IntoIterator<Item = K>>(&mut self, keys: I) {
        keys.into_iter().for_each(|k| {
            self.insert(k);
        });
    }
}

impl<K: NcKey> FromIterator<K> for NcSet<K> {
    fn from_iter<I: IntoIterator<Item = K>>(keys: I) -> Self {
        let mut s = Self::new();
        s.extend(keys);
        s
    }
}

impl<'a, K: NcKey> IntoIterator for &'a NcSet<K> {
    type Item = &'a K;
    type IntoIter = Box<dyn Iterator<Item = &'a K> + 'a>;
    fn into_iter(self) -> Self::IntoIter {
        Box::new(self.iter())
    }
}

impl<K: NcKey> IntoIterator for NcSet<K> {
    type Item = K;
    type IntoIter = std::vec::IntoIter<K>;
    fn into_iter(self) -> Self::IntoIter {
        self.iter().copied().collect::<Vec<_>>().into_iter()
    }
}

impl<'a, K: NcKey, V> IntoIterator for &'a NcMap<K, V> {
    type Item = (&'a K, &'a V);
    type IntoIter = Box<dyn Iterator<Item = (&'a K, &'a V)> + 'a>;
    fn into_iter(self) -> Self::IntoIter {
        Box::new(self.iter())
    }
}

/// `NCollection_Map<int>`.
pub type IntSet = NcSet<i32>;
/// `NCollection_DataMap<int, V>`.
pub type IntMap<V> = NcMap<i32, V>;

#[cfg(test)]
mod tests {
    use super::*;

    /// Buckets of 101, the newest first in each; at 102 elements 1009 buckets.
    #[test]
    fn order_of_the_buckets() {
        let mut s: IntSet = [205, 3, 104, 1, 100].into_iter().collect();
        assert_eq!(s.iter().copied().collect::<Vec<_>>(), [1, 104, 3, 205, 100]);
        assert_eq!(s.clone().iter().copied().collect::<Vec<_>>(), [1, 205, 3, 104, 100]);
        assert!(s.remove(&3) && !s.remove(&3) && !s.contains(&3) && s.contains(&104));
        s.extend(0..200);
        assert_eq!(s.iter().copied().take(6).collect::<Vec<_>>(), [0, 1, 2, 3, 4, 5]);
        assert_eq!(s.len(), 201);
        s.clear();
        assert!(s.is_empty() && s.iter().next().is_none() && s.insert(-1) && !s.insert(-1));
    }

    #[test]
    fn values_and_lookups_agree_with_a_plain_map() {
        let (mut a, mut b, mut x) = (IntMap::new(), std::collections::BTreeMap::new(), 1u64);
        for i in 0..20_000 {
            x = x.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let k = (x >> 40) as i32 % 3000;
            if x & 0x10000 == 0 {
                assert_eq!(a.insert(k, i), b.insert(k, i));
            } else {
                assert_eq!(a.remove(&k), b.remove(&k));
            }
        }
        assert_eq!(a.len(), b.len());
        let mut v: Vec<_> = a.iter().map(|(k, v)| (*k, *v)).collect();
        v.sort();
        assert_eq!(v, b.into_iter().collect::<Vec<_>>());
    }
}
