// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The integer containers of BRepMesh, with the order in which OCCT iterates over them: the numbers of the triangles
//! and links that the triangulation makes, and with them its tie-breaks, follow that order.
//!
//! | OCCT | Rust |
//! |---|---|
//! | TColStd_PackedMapOfInteger (NCollection_PackedMap<int>) | [`PackedMap`] |
//! | NCollection_DataMap<int, bool> | [`IntBoolMap`] |
//! | NCollection_List<int> in an NCollection_IncAllocator | [`Lists`] |
//! | std::make_heap + std::sort_heap | [`heap_sort`] |

const NONE: u32 = u32::MAX;

/// NCollection_Primes::NextPrimeForMap: the first of the listed primes above `n`.
fn next_prime(n: usize) -> usize {
    const PRIMES: [usize; 24] = [
        101, 1009, 2003, 5003, 10007, 20011, 37003, 57037, 65003, 100019, 209953, 472393, 995329, 2359297, 4478977,
        9437185, 17915905, 35831809, 71663617, 150994945, 301989889, 573308929, 1019215873, 2038431745,
    ];
    PRIMES.iter().copied().find(|&p| p > n).unwrap_or(n + 1)
}

#[inline]
fn bucket(key: u32, nb: usize) -> usize {
    let key = key as usize;
    if key < nb {
        key
    } else {
        key % nb
    }
}

#[derive(Clone, Copy, Debug)]
struct Block {
    next: u32,
    /// The number of the block: its integers are 32 * key .. 32 * key + 31.
    key: u32,
    bits: u32,
}

/// TColStd_PackedMapOfInteger: a set of integers, kept in blocks of 32. The blocks lie in the buckets of a hash table,
/// and iteration follows the buckets.
#[derive(Clone, Debug, Default)]
pub struct PackedMap {
    /// The first block of each bucket. Empty until the first integer comes.
    heads: Vec<u32>,
    blocks: Vec<Block>,
    /// Blocks taken out, to be used again.
    unused: Vec<u32>,
    nb_blocks: usize,
    extent: usize,
}

impl PackedMap {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn len(&self) -> usize {
        self.extent
    }
    pub fn is_empty(&self) -> bool {
        self.extent == 0
    }
    /// Clear: the number of buckets stays.
    pub fn clear(&mut self) {
        self.heads.fill(NONE);
        self.blocks.clear();
        self.unused.clear();
        self.nb_blocks = 0;
        self.extent = 0;
    }
    fn resize(&mut self, n: usize) {
        let nb = next_prime(n);
        if nb <= self.heads.len() {
            return;
        }
        let old = std::mem::replace(&mut self.heads, vec![NONE; nb]);
        for mut at in old {
            while at != NONE {
                occt_parallel::tick();
                let b = &mut self.blocks[at as usize];
                let next = b.next;
                let to = &mut self.heads[bucket(b.key, nb)];
                b.next = *to;
                *to = at;
                at = next;
            }
        }
    }
    #[inline]
    fn find(&self, key: u32) -> u32 {
        if self.heads.is_empty() {
            return NONE;
        }
        let mut at = self.heads[bucket(key, self.heads.len())];
        while at != NONE && self.blocks[at as usize].key != key {
            occt_parallel::tick();
            at = self.blocks[at as usize].next;
        }
        at
    }
    /// Add: false if it is in the map already.
    pub fn add(&mut self, v: usize) -> bool {
        // (A new map of OCCT has one bucket, and gets 101 with the first integer.)
        if self.nb_blocks == 0 || self.nb_blocks > self.heads.len() {
            self.resize(self.nb_blocks);
        }
        let (key, bit) = ((v >> 5) as u32, 1u32 << (v & 31));
        let at = self.find(key);
        if at != NONE {
            let bits = &mut self.blocks[at as usize].bits;
            let is_new = *bits & bit == 0;
            *bits |= bit;
            self.extent += is_new as usize;
            return is_new;
        }
        let nb = self.heads.len();
        let head = &mut self.heads[bucket(key, nb)];
        let block = Block { next: *head, key, bits: bit };
        *head = match self.unused.pop() {
            Some(i) => {
                self.blocks[i as usize] = block;
                i
            }
            None => {
                self.blocks.push(block);
                self.blocks.len() as u32 - 1
            }
        };
        self.nb_blocks += 1;
        self.extent += 1;
        true
    }
    #[inline]
    pub fn contains(&self, v: usize) -> bool {
        let at = self.find((v >> 5) as u32);
        at != NONE && self.blocks[at as usize].bits & (1 << (v & 31)) != 0
    }
    /// Remove: false if it is not in the map.
    pub fn remove(&mut self, v: usize) -> bool {
        let (key, bit) = ((v >> 5) as u32, 1u32 << (v & 31));
        let at = self.find(key);
        if at == NONE || self.blocks[at as usize].bits & bit == 0 {
            return false;
        }
        self.extent -= 1;
        let b = &mut self.blocks[at as usize];
        b.bits &= !bit;
        if b.bits == 0 {
            let next = b.next;
            let nb = self.heads.len();
            let mut q = self.heads[bucket(key, nb)];
            if q == at {
                self.heads[bucket(key, nb)] = next;
            } else {
                while self.blocks[q as usize].next != at {
                    occt_parallel::tick();
                    q = self.blocks[q as usize].next;
                }
                self.blocks[q as usize].next = next;
            }
            self.unused.push(at);
            self.nb_blocks -= 1;
        }
        true
    }
    /// The integers in OCCT's order.
    pub fn iter(&self) -> impl Iterator<Item = usize> + '_ {
        self.heads.iter().flat_map(move |&head| {
            std::iter::successors((head != NONE).then_some(head), move |&at| {
                let next = self.blocks[at as usize].next;
                (next != NONE).then_some(next)
            })
            .flat_map(move |at| {
                let Block { key, mut bits, .. } = self.blocks[at as usize];
                std::iter::from_fn(move || {
                    (bits != 0).then(|| {
                        let k = bits.trailing_zeros();
                        bits &= bits - 1;
                        ((key << 5) + k) as usize
                    })
                })
            })
        })
    }
}

#[derive(Clone, Copy, Debug)]
struct Bound {
    next: u32,
    key: u32,
    value: bool,
}

/// NCollection_DataMap<int, bool>: the last bound key comes first in its bucket.
#[derive(Clone, Debug)]
pub struct IntBoolMap {
    heads: Vec<u32>,
    /// One bit for each bucket that is not empty.
    used: Vec<u64>,
    nodes: Vec<Bound>,
    unused: Vec<u32>,
    size: usize,
}

impl Default for IntBoolMap {
    fn default() -> Self {
        Self::new()
    }
}

impl IntBoolMap {
    /// A map made for up to 101 buckets: OCCT gets 101 with the first key.
    pub fn new() -> Self {
        let nb = next_prime(0);
        IntBoolMap { heads: vec![NONE; nb], used: vec![0; nb.div_ceil(64)], nodes: Vec::new(), unused: Vec::new(), size: 0 }
    }
    /// As new, in the memory it has.
    pub fn reset(&mut self) {
        self.clear();
        let nb = next_prime(0);
        self.heads.truncate(nb);
        self.used.truncate(nb.div_ceil(64));
    }
    /// Clear: the number of buckets stays.
    pub fn clear(&mut self) {
        for (i, w) in self.used.iter_mut().enumerate() {
            while *w != 0 {
                occt_parallel::tick();
                self.heads[i * 64 + w.trailing_zeros() as usize] = NONE;
                *w &= *w - 1;
            }
        }
        self.nodes.clear();
        self.unused.clear();
        self.size = 0;
    }
    pub fn len(&self) -> usize {
        self.size
    }
    pub fn is_empty(&self) -> bool {
        self.size == 0
    }
    fn resize(&mut self) {
        let nb = next_prime(self.size);
        if nb <= self.heads.len() {
            return;
        }
        let old = std::mem::replace(&mut self.heads, vec![NONE; nb]);
        self.used = vec![0; nb.div_ceil(64)];
        for mut at in old {
            while at != NONE {
                occt_parallel::tick();
                let n = &mut self.nodes[at as usize];
                let next = n.next;
                let k = bucket(n.key, nb);
                n.next = self.heads[k];
                self.heads[k] = at;
                self.used[k / 64] |= 1 << (k % 64);
                at = next;
            }
        }
    }
    #[inline]
    fn find(&self, key: usize) -> u32 {
        let mut at = self.heads[bucket(key as u32, self.heads.len())];
        while at != NONE && self.nodes[at as usize].key != key as u32 {
            occt_parallel::tick();
            at = self.nodes[at as usize].next;
        }
        at
    }
    /// Bind: false if the key was bound, whose value is then replaced.
    pub fn bind(&mut self, key: usize, value: bool) -> bool {
        if self.size > self.heads.len() {
            self.resize();
        }
        let at = self.find(key);
        if at != NONE {
            self.nodes[at as usize].value = value;
            return false;
        }
        let k = bucket(key as u32, self.heads.len());
        let node = Bound { next: self.heads[k], key: key as u32, value };
        self.heads[k] = match self.unused.pop() {
            Some(i) => {
                self.nodes[i as usize] = node;
                i
            }
            None => {
                self.nodes.push(node);
                self.nodes.len() as u32 - 1
            }
        };
        self.used[k / 64] |= 1 << (k % 64);
        self.size += 1;
        true
    }
    #[inline]
    pub fn is_bound(&self, key: usize) -> bool {
        self.find(key) != NONE
    }
    /// Find
    pub fn get(&self, key: usize) -> Option<bool> {
        let at = self.find(key);
        (at != NONE).then(|| self.nodes[at as usize].value)
    }
    /// UnBind: false if the key was not bound.
    pub fn unbind(&mut self, key: usize) -> bool {
        let at = self.find(key);
        if at == NONE {
            return false;
        }
        let k = bucket(key as u32, self.heads.len());
        let next = self.nodes[at as usize].next;
        if self.heads[k] == at {
            self.heads[k] = next;
            if next == NONE {
                self.used[k / 64] &= !(1 << (k % 64));
            }
        } else {
            let mut q = self.heads[k];
            while self.nodes[q as usize].next != at {
                occt_parallel::tick();
                q = self.nodes[q as usize].next;
            }
            self.nodes[q as usize].next = next;
        }
        self.unused.push(at);
        self.size -= 1;
        true
    }
    /// The keys and values in OCCT's order.
    pub fn iter(&self) -> impl Iterator<Item = (usize, bool)> + '_ {
        self.used.iter().enumerate().flat_map(move |(i, &w)| {
            let mut w = w;
            std::iter::from_fn(move || {
                (w != 0).then(|| {
                    let k = i * 64 + w.trailing_zeros() as usize;
                    w &= w - 1;
                    k
                })
            })
            .flat_map(move |k| {
                let mut at = self.heads[k];
                std::iter::from_fn(move || {
                    (at != NONE).then(|| {
                        let n = self.nodes[at as usize];
                        at = n.next;
                        (n.key as usize, n.value)
                    })
                })
            })
        })
    }
    pub fn keys(&self) -> impl Iterator<Item = usize> + '_ {
        self.iter().map(|(k, _)| k)
    }
}

#[derive(Clone, Copy, Debug)]
struct Item {
    value: u32,
    next: u32,
}

/// The ends of one list in `Lists`.
#[derive(Clone, Copy, Debug)]
pub struct List {
    first: u32,
    last: u32,
    len: u32,
}

impl Default for List {
    fn default() -> Self {
        List { first: NONE, last: NONE, len: 0 }
    }
}

impl List {
    pub fn len(&self) -> usize {
        self.len as usize
    }
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// Lists of integers in memory that is not given back. An iterator that stands on an item which is taken out goes on
/// with what came after that item when it was taken out, as in OCCT, whose allocator leaves the item as it was.
#[derive(Clone, Debug, Default)]
pub struct Lists {
    items: Vec<Item>,
}

/// A place in a list.
#[derive(Clone, Copy, Debug)]
pub struct Cursor(u32);

impl Lists {
    /// Append
    pub fn append(&mut self, list: &mut List, value: usize) {
        let at = self.items.len() as u32;
        self.items.push(Item { value: value as u32, next: NONE });
        if list.last == NONE {
            list.first = at;
        } else {
            self.items[list.last as usize].next = at;
        }
        list.last = at;
        list.len += 1;
    }
    /// Takes out the first item with that value.
    pub fn remove(&mut self, list: &mut List, value: usize) -> bool {
        let (mut prev, mut at) = (NONE, list.first);
        while at != NONE {
            occt_parallel::tick();
            let Item { value: v, next } = self.items[at as usize];
            if v == value as u32 {
                if prev == NONE {
                    list.first = next;
                } else {
                    self.items[prev as usize].next = next;
                }
                if list.last == at {
                    list.last = prev;
                }
                list.len -= 1;
                return true;
            }
            (prev, at) = (at, next);
        }
        false
    }
    #[inline]
    pub fn start(&self, list: &List) -> Cursor {
        Cursor(list.first)
    }
    /// The value there.
    #[inline]
    pub fn value(&self, at: Cursor) -> Option<usize> {
        (at.0 != NONE).then(|| self.items[at.0 as usize].value as usize)
    }
    /// The place after it.
    #[inline]
    pub fn after(&self, at: Cursor) -> Cursor {
        Cursor(if at.0 == NONE { NONE } else { self.items[at.0 as usize].next })
    }
    pub fn iter(&self, list: &List) -> impl Iterator<Item = usize> + '_ {
        let mut at = self.start(list);
        std::iter::from_fn(move || {
            let v = self.value(at)?;
            at = self.after(at);
            Some(v)
        })
    }
}

/// A set of small integers that is emptied in one step. For sets that nothing iterates over.
#[derive(Clone, Debug, Default)]
pub struct Marks {
    /// The round in which each integer was added last.
    round_of: Vec<u32>,
    round: u32,
}

impl Marks {
    pub fn clear(&mut self) {
        if self.round == u32::MAX {
            self.round_of.clear();
            self.round = 0;
        }
        self.round += 1;
    }
    /// False if it is in the set already. (`clear` comes before the first one.)
    pub fn add(&mut self, v: usize) -> bool {
        if v >= self.round_of.len() {
            self.round_of.resize((v + 1).next_power_of_two(), 0);
        }
        std::mem::replace(&mut self.round_of[v], self.round) != self.round
    }
    #[inline]
    pub fn contains(&self, v: usize) -> bool {
        self.round_of.get(v) == Some(&self.round)
    }
    pub fn remove(&mut self, v: usize) {
        if let Some(r) = self.round_of.get_mut(v) {
            *r = 0;
        }
    }
}

/// std::__adjust_heap of libstdc++.
fn adjust_heap<T: Copy>(v: &mut [T], mut hole: usize, value: T, less: &impl Fn(&T, &T) -> bool) {
    let (top, len) = (hole, v.len());
    let mut child = hole;
    while len > 0 && child < (len - 1) / 2 {
        occt_parallel::tick();
        child = 2 * (child + 1);
        if less(&v[child], &v[child - 1]) {
            child -= 1;
        }
        v[hole] = v[child];
        hole = child;
    }
    if len >= 2 && len % 2 == 0 && child == (len - 2) / 2 {
        child = 2 * (child + 1);
        v[hole] = v[child - 1];
        hole = child - 1;
    }
    while hole > top {
        occt_parallel::tick();
        let parent = (hole - 1) / 2;
        if !less(&v[parent], &value) {
            break;
        }
        v[hole] = v[parent];
        hole = parent;
    }
    v[hole] = value;
}

/// std::make_heap and std::sort_heap of libstdc++: what is equal gets the same order as there.
pub fn heap_sort<T: Copy>(v: &mut [T], less: impl Fn(&T, &T) -> bool) {
    if v.len() < 2 {
        return;
    }
    for parent in (0..=(v.len() - 2) / 2).rev() {
        let value = v[parent];
        adjust_heap(v, parent, value, &less);
    }
    for last in (1..v.len()).rev() {
        let value = v[last];
        v[last] = v[0];
        adjust_heap(&mut v[..last], 0, value, &less);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_small_map_goes_by_the_buckets() {
        let mut m = IntBoolMap::new();
        for k in [5, 106, 3, 207, 4] {
            assert!(m.bind(k, k % 2 == 0));
        }
        // 106 and 207 share the bucket of 5: the last one comes first.
        assert_eq!(m.keys().collect::<Vec<_>>(), [3, 4, 207, 106, 5]);
        assert!(!m.bind(106, false) && m.get(106) == Some(false));
        assert!(m.unbind(106) && !m.unbind(106));
        assert_eq!(m.keys().collect::<Vec<_>>(), [3, 4, 207, 5]);
        // Above 101 there are 1009 buckets, and the order within one turns round.
        for k in 1000..1100 {
            m.bind(k, true);
        }
        assert_eq!(m.keys().take(4).collect::<Vec<_>>(), [1009, 1010, 1011, 3]);
        m.reset();
        assert!(m.is_empty() && m.iter().next().is_none());
    }

    #[test]
    fn a_packed_map_goes_by_the_buckets_of_its_blocks() {
        let mut m = PackedMap::new();
        for v in [101 * 32 + 1, 40, 41, 2, 7] {
            assert!(m.add(v));
        }
        assert!(!m.add(40) && m.len() == 5 && m.contains(41) && !m.contains(42));
        assert_eq!(m.iter().collect::<Vec<_>>(), [2, 7, 3233, 40, 41]);
        assert!(m.remove(2) && m.remove(7) && !m.remove(7) && !m.contains(7));
        assert_eq!(m.iter().collect::<Vec<_>>(), [3233, 40, 41]);
    }

    #[test]
    fn an_iterator_goes_on_from_an_item_that_was_taken_out() {
        let (mut lists, mut l) = (Lists::default(), List::default());
        for v in 1..=4 {
            lists.append(&mut l, v);
        }
        let second = lists.after(lists.start(&l));
        assert!(lists.remove(&mut l, 2) && lists.remove(&mut l, 3));
        // It still points to 3, which has gone since.
        assert_eq!(lists.value(lists.after(second)), Some(3));
        assert_eq!(lists.iter(&l).collect::<Vec<_>>(), [1, 4]);
    }

    #[test]
    fn heap_sort_sorts() {
        let mut v: Vec<(u32, usize)> = (0..50usize).map(|i| ((i as u32 * 7919) % 13, i)).collect();
        heap_sort(&mut v, |a, b| a.0 < b.0);
        assert!(v.windows(2).all(|w| w[0].0 <= w[1].0));
    }
}
