//! What cannot be read in a file is an error, or it does not matter. The bodies are known: a block and a drum, written by
//! this crate, in which one record after the other is made unreadable. Whatever is read then has the volume it had.

use occt_step::for_datum::{import_step, write_step, StepTree};
use occt_step::step_control::WorkSession;
use occt_step::Result;
use occt_topo::{Builder, Shape};

fn as_it_is(s: &Shape, _: &WorkSession) -> Result<Shape> {
    Ok(s.clone())
}

/// A block and a drum beside it.
fn text() -> String {
    let block: Shape = occt_prim::api::MakeBox::new(10., 20., 5.).solid().unwrap().into();
    let mut at = occt_gp::Trsf::default();
    at.set_translation(&occt_gp::Vec3::new(40., 0., 0.));
    let drum = occt_prim::api::MakeOneAxis::cylinder(6., 7.).solid().unwrap().into_shape();
    let both: Shape = Builder.make_compound().into();
    Builder.add(&both, &block).unwrap();
    Builder.add(&both, &drum.moved(&occt_topo::Location::new(&at))).unwrap();
    String::from_utf8(write_step(&both, "main.stp").unwrap()).unwrap()
}

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties(s, false, false).unwrap().mass()
}

/// Reads a text in both ways. `None`: an error.
fn read(text: &str) -> [Option<f64>; 2] {
    let whole = import_step("main.stp", text.into(), &mut as_it_is).ok().map(|s| volume(&s));
    let tree = StepTree::new("main.stp", text.into(), None).and_then(|t| t.bodies(&mut as_it_is));
    [whole, tree.ok().map(|all| all.iter().map(|(s, _)| volume(s)).sum())]
}

#[test]
fn what_cannot_be_read_is_an_error_or_does_not_matter() {
    damage_one_in(11);
}

#[test]
#[ignore = "a minute in a release build"]
fn whatever_cannot_be_read_is_an_error_or_does_not_matter() {
    damage_one_in(1);
}

/// Of all ways to damage a record, one in `n`.
fn damage_one_in(n: usize) {
    let text = text();
    let right = 1000. + std::f64::consts::PI * 36. * 7.;
    for v in read(&text) {
        assert!((v.unwrap() - right).abs() < 1e-6 * right, "{v:?}");
    }
    let (head, data) = text.split_once("DATA;").unwrap();
    let records: Vec<&str> = data.split_inclusive(";\n").collect();
    let mut kinds = std::collections::BTreeMap::new();
    let (mut errors, mut harmless, mut wrong) = (0, 0, Vec::new());
    for (i, record) in records.iter().enumerate().filter(|(_, r)| r.trim_start().starts_with('#')) {
        let (number, rest) = record.split_once('=').unwrap();
        let first_of = |found: Option<usize>, with: &str| {
            let at = found?;
            let end = at + rest[at..].find([',', ')'])?;
            Some(format!("{number}={}{with}{}", &rest[..at], &rest[end..]))
        };
        let number_at = rest.find(|c: char| c.is_ascii_digit() && !rest.contains('#'));
        let reference = rest.find('#');
        let broken = [
            Some(String::new()),
            first_of(number_at, "INF"),
            first_of(number_at, "$"),
            first_of(number_at, "'a'"),
            first_of(reference, "#999999"),
            first_of(reference, "$"),
            Some(format!("{number}= NOBODY_KNOWS_THIS('');\n")),
            Some(record.replacen('(', "((", 1)),
        ];
        for (_, new) in broken.into_iter().flatten().enumerate().filter(|(k, _)| (i + k) % n == 0) {
            let body: String = records.iter().enumerate().map(|(k, r)| if k == i { &new } else { *r }).collect();
            for (way, v) in read(&format!("{head}DATA;{body}")).into_iter().enumerate() {
                match v {
                    None => errors += 1,
                    Some(v) if (v - right).abs() < 1e-6 * right => {
                        harmless += 1;
                        *kinds.entry(rest.split('(').next().unwrap().trim()).or_insert(0) += 1;
                    }
                    Some(v) => wrong.push(format!("{way} {v:.2}: {}  ->  {}", record.trim(), new.trim())),
                }
            }
        }
    }
    println!("without a consequence: {kinds:?}");
    println!("{errors} errors, {harmless} without a consequence, {} wrong", wrong.len());
    assert!(errors > 3000 / n && harmless > 50 / n);
    assert!(wrong.is_empty(), "{} are read wrong:\n{}", wrong.len(), wrong.join("\n"));
}
