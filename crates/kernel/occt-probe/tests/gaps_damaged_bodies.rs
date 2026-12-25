// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Booleans on bodies out of damaged B-rep texts: edges without curves, faces without surfaces, ranges and points that
//! are wrong. Each boolean gives a result or an error, and never stops the program.
use occt_bop::{BooleanOperation, Operation};
use occt_testkit::golden;
use occt_topo::{brep_tools, Shape};
use std::panic::catch_unwind;

struct Dice(u64);
impl Dice {
    fn roll(&mut self, n: usize) -> usize {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 33) as usize % n
    }
}

/// Changes one to three words of the text: another small number, a number with a changed digit, or a zero.
fn damaged(text: &str, dice: &mut Dice) -> String {
    let mut words: Vec<String> = text.split(' ').map(str::to_string).collect();
    for _ in 0..1 + dice.roll(3) {
        let i = dice.roll(words.len());
        words[i] = match dice.roll(4) {
            0 => "0".into(),
            1 => dice.roll(12).to_string(),
            2 => format!("-{}", words[i]),
            _ => words[i].replace(['1', '2', '3'], "7"),
        };
    }
    words.join(" ")
}

fn boolean(a: &Shape, b: &Shape, op: Operation) -> bool {
    let mut o = BooleanOperation::new();
    o.set_operation(op);
    o.set_arguments(vec![a.clone()]);
    o.set_tools(vec![b.clone()]);
    o.set_run_parallel(false);
    o.set_non_destructive(true);
    o.build();
    !o.has_errors()
}

#[test]
fn booleans_of_damaged_bodies_do_not_stop_the_program() {
    const N: usize = 60;
    let (mut dice, mut panics, mut read, mut done) = (Dice(11), vec![], 0, 0);
    for (k, c) in golden("gchk_booleans").iter().chain(&golden("gchk_booleans_bare")).enumerate() {
        let texts: Vec<&str> = c["brep"].as_array().unwrap().iter().map(|t| t.as_str().unwrap()).collect();
        let tool = brep_tools::read(texts[1]).unwrap().shape;
        for i in 0..N {
            let text = damaged(texts[0], &mut dice);
            let op = [Operation::Common, Operation::Fuse, Operation::Cut, Operation::Section][dice.roll(4)];
            let a = match catch_unwind(|| brep_tools::read(&text).map(|r| r.shape)) {
                Ok(Ok(a)) => a,
                Ok(Err(_)) => continue,
                Err(_) => {
                    panics.push(format!("{k}, {i}: reading"));
                    continue;
                }
            };
            read += 1;
            match catch_unwind(|| boolean(&a, &tool, op)) {
                Ok(ok) => done += ok as usize,
                Err(e) => panics.push(format!("{k}, {i}: {:?}", e.downcast_ref::<String>().cloned().or(e.downcast_ref::<&str>().map(|s| s.to_string())))),
            }
        }
    }
    eprintln!("{read} bodies, {done} booleans with a result, {} panics", panics.len());
    assert!(panics.is_empty(), "{}", panics[..panics.len().min(8)].join("\n"));
}
