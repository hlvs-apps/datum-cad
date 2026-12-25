// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MAT_TList.gxx (MAT_ListOfBisector, MAT_ListOfEdge): a doubly linked list with a cursor, which `loop_` closes to a
//! ring. An item that was unlinked keeps its links, and the cursor stays on it, as in OCCT.

use crate::{Error, Result};

#[derive(Clone, Debug)]
struct Node<T> {
    item: T,
    previous: Option<usize>,
    next: Option<usize>,
}

/// MAT_TList. Nodes are never freed before the list is.
#[derive(Clone, Debug)]
pub struct TList<T> {
    nodes: Vec<Node<T>>,
    first: Option<usize>,
    last: Option<usize>,
    current: Option<usize>,
    index: i32,
    number: i32,
}

impl<T> Default for TList<T> {
    fn default() -> Self {
        TList { nodes: Vec::new(), first: None, last: None, current: None, index: 0, number: 0 }
    }
}

const NO_NODE: Error = Error::NoSuchObject("MAT_TList: no node");

impl<T: Copy + PartialEq> TList<T> {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn first(&mut self) {
        self.current = self.first;
        self.index = 1;
    }
    /// Init(anitem): the cursor goes to the item, or behind the end of a list that is not a ring. OCCT runs for ever
    /// in a ring without the item.
    pub fn init(&mut self, item: T) -> Result<()> {
        self.first();
        let mut steps = 0;
        while let Some(c) = self.current {
            occt_parallel::tick();
            if self.nodes[c].item == item {
                return Ok(());
            }
            self.next();
            steps += 1;
            if steps > self.nodes.len() {
                return Err(Error::Failure("MAT_TList::Init: the item is not in the ring"));
            }
        }
        Ok(())
    }
    pub fn next(&mut self) {
        if self.number != 0 {
            self.current = self.current.and_then(|c| self.nodes[c].next);
            self.index = (self.index % self.number) + 1;
        }
    }
    pub fn previous(&mut self) {
        if self.number != 0 {
            self.current = self.current.and_then(|c| self.nodes[c].previous);
            self.index = ((self.index + self.number - 2) % self.number) + 1;
        }
    }
    pub fn more(&self) -> bool {
        self.current.is_some()
    }
    fn cur(&self) -> Result<usize> {
        self.current.ok_or(NO_NODE)
    }
    fn item(&self, n: Option<usize>) -> Result<T> {
        n.map(|i| self.nodes[i].item).ok_or(NO_NODE)
    }
    pub fn current(&self) -> Result<T> {
        self.item(self.current)
    }
    pub fn first_item(&self) -> Result<T> {
        self.item(self.first)
    }
    pub fn last_item(&self) -> Result<T> {
        self.item(self.last)
    }
    pub fn previous_item(&self) -> Result<T> {
        self.item(self.nodes[self.cur()?].previous)
    }
    pub fn next_item(&self) -> Result<T> {
        self.item(self.nodes[self.cur()?].next)
    }
    pub fn number(&self) -> i32 {
        self.number
    }
    pub fn index(&self) -> i32 {
        self.index
    }
    pub fn is_empty(&self) -> bool {
        self.number == 0
    }
    /// Brackets(anindex): moves the cursor to the index.
    pub fn brackets(&mut self, index: i32) -> Result<T> {
        while self.index > index {
            occt_parallel::tick();
            self.index -= 1;
            self.current = self.nodes[self.cur()?].previous;
        }
        while self.index < index {
            occt_parallel::tick();
            self.index += 1;
            self.current = self.nodes[self.cur()?].next;
        }
        self.current()
    }
    /// Unlink: takes the current item out.
    pub fn unlink(&mut self) -> Result<()> {
        let c = self.cur()?;
        let (previous, next) = (self.nodes[c].previous, self.nodes[c].next);
        if self.index != 0 {
            if let Some(n) = next {
                self.nodes[n].previous = previous;
            }
            if let Some(p) = previous {
                self.nodes[p].next = next;
            }
            if self.index == 1 {
                self.first = next;
            } else if self.index == self.number {
                self.last = previous;
            }
        }
        self.number -= 1;
        self.index -= 1;
        Ok(())
    }
    fn push(&mut self, item: T) -> usize {
        self.nodes.push(Node { item, previous: None, next: None });
        self.nodes.len() - 1
    }
    /// LinkAfter: puts an item behind the current one.
    pub fn link_after(&mut self, item: T) -> Result<()> {
        let c = self.cur()?;
        self.number += 1;
        let node = self.push(item);
        if let Some(next) = self.nodes[c].next {
            self.nodes[next].previous = Some(node);
            self.nodes[node].next = Some(next);
        }
        if self.index + 1 == self.number {
            self.last = Some(node);
        }
        self.nodes[c].next = Some(node);
        self.nodes[node].previous = Some(c);
        Ok(())
    }
    pub fn back_add(&mut self, item: T) {
        self.number += 1;
        let node = self.push(item);
        if let Some(last) = self.last {
            self.nodes[last].next = Some(node);
            self.nodes[node].previous = Some(last);
        } else {
            self.first = Some(node);
        }
        self.last = Some(node);
    }
    /// Loop: closes the list to a ring.
    pub fn loop_(&mut self) -> Result<()> {
        let (Some(f), Some(l)) = (self.first, self.last) else { return Err(NO_NODE) };
        self.nodes[l].next = Some(f);
        self.nodes[f].previous = Some(l);
        Ok(())
    }
}
