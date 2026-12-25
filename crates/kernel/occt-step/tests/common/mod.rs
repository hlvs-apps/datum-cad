// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What several tests need.

use std::collections::HashMap;
use std::hash::{DefaultHasher, Hash, Hasher};

/// The entities of a file as a set, each with all that it uses written out as a hash: the order does not count.
pub fn entities(text: &str) -> Vec<u64> {
    let records: Vec<(&str, &str)> =
        text.split(";\n").filter_map(|r| r.trim_start().strip_prefix('#')?.split_once(" = ")).collect();
    let mut known: HashMap<&str, u64> = HashMap::new();
    let by_id: HashMap<&str, &str> = records.iter().copied().collect();
    fn hash<'a>(id: &'a str, by_id: &HashMap<&'a str, &'a str>, known: &mut HashMap<&'a str, u64>) -> u64 {
        if let Some(&h) = known.get(id) {
            return h;
        }
        known.insert(id, 0);
        let mut h = DefaultHasher::new();
        let mut in_string = false;
        let text = by_id.get(id).copied().unwrap_or("?");
        let mut at = 0;
        while let Some(c) = text[at..].chars().next() {
            in_string ^= c == '\'';
            if c == '#' && !in_string {
                let end = text[at + 1..].find(|c: char| !c.is_ascii_digit()).map_or(text.len(), |e| at + 1 + e);
                hash(&text[at + 1..end], by_id, known).hash(&mut h);
                at = end;
            } else {
                if !c.is_whitespace() {
                    c.hash(&mut h);
                }
                at += c.len_utf8();
            }
        }
        let h = h.finish();
        known.insert(id, h);
        h
    }
    let mut all: Vec<u64> = records.iter().map(|r| hash(r.0, &by_id, &mut known)).collect();
    all.sort_unstable();
    all
}
