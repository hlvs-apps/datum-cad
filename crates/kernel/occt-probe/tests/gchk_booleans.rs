// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Booleans on bodies as designs have them, against OCCT and against formulas (`oracle/gchk_bool.cpp`): bores, bosses
//! and ribs, round housings, threads, letters, hollow, mirrored, tiny and huge bodies, faces that touch or nearly lie in
//! each other, bodies that are no solids, tolerances of the user's, glued parts, results of booleans.
mod boolean_answers;
use boolean_answers::{occt, port, same_body, Said};
use occt_gp::Pnt;
use occt_testkit::golden;
use occt_topo::Shape;

/// How the port differs from OCCT where OCCT's result is not wrong itself. Where OCCT has none, the port only has to end.
/// `may_refuse`: where OCCT gets another operation of the pair wrong, its right one is luck, and an error is as good.
fn differences(name: &str, may_refuse: bool, check: impl Fn(&Said, &Said) -> Option<String>) -> Vec<String> {
    let mut bad = vec![];
    for c in &golden(name) {
        let read = |t: &serde_json::Value| occt_topo::brep_tools::read(t.as_str().unwrap()).unwrap().shape;
        let all: Vec<Shape> = c["brep"].as_array().unwrap().iter().map(read).collect();
        let points: Vec<(Pnt, bool, bool)> = c["pts"].as_str().unwrap().lines().map(|l| {
            let x: Vec<f64> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
            (Pnt::new(x[0], x[1], x[2]), x[3] != 0.0, x[4] != 0.0)
        }).collect();
        let mut lines = c["occt"].as_str().unwrap().lines();
        // "family <name> formula <0|1> fuzzy <value> glue <0|1|2>"
        let head: Vec<&str> = lines.next().unwrap().split(' ').collect();
        let may_refuse = may_refuse && lines.clone().filter_map(occt).any(|said| said.wrong > 0);
        for l in lines {
            let op = l.split(' ').next().unwrap();
            let at = format!("{} {} {op}", c["name"].as_str().unwrap(), head[1]);
            let Some(theirs) = occt(l) else {
                // Where OCCT ran for ever, its loops are not waited for here.
                if !l.ends_with(" hang") {
                    port(op, &all, head[5].parse().unwrap(), head[7], &points);
                }
                continue;
            };
            if theirs.wrong > 0 {
                continue;
            }
            match port(op, &all, head[5].parse().unwrap(), head[7], &points) {
                None if may_refuse => println!("{at}: refused, as OCCT is wrong with this pair"),
                None => bad.push(format!("{at}: refused")),
                Some(ours) => bad.extend(check(&ours, &theirs).map(|d| format!("{at}: {d}"))),
            }
        }
    }
    bad
}

#[test]
fn walls_a_hair_apart_keep_their_common_part() {
    let bad = differences("gchk_booleans", false, same_body);
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

/// OCCT follows null pointers with most of them.
#[test]
fn edges_without_a_curve_in_space_do_not_stop_the_program() {
    let bad = differences("gchk_booleans_bare", false, same_body);
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_edges_without_a_curve_in_space_do_not_stop_the_program() {
    let bad = differences("gchk_booleans_bare_many", false, same_body);
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

/// The two ways of intersecting that are not OCCT's (DEPARTURES.md: near_parallel_starts, close_seam_gaps) must not make
/// a result worse than OCCT's. Only what OCCT gets right is asked for here, and only the points. Two bodies that lie in one
/// place but for a hair may be refused, where OCCT gets some of their booleans wrong.
fn no_worse_than_occt(name: &str) {
    let bad = differences(name, true, |ours, theirs| {
        (ours.wrong > 0).then(|| format!("{} points wrong, valid {:?}; OCCT none, valid {:?}", ours.wrong, ours.valid, theirs.valid))
    });
    assert!(bad.is_empty(), "{} are worse:\n{}", bad.len(), bad.join("\n"));
}

#[test]
fn bodies_that_lean_a_little_are_no_worse_than_in_occt() {
    no_worse_than_occt("gchk_booleans_leaning");
}

/// Two equal rings about nearly one centre (4e-5 mm and 2e-6 mm off), about 15 degrees apart. They nearly touch in four
/// places. OCCT's fuse of the first pair is the two rings as they were, one in the other; of the second its common part
/// is empty, and the port's is right.
#[test]
fn two_equal_rings_about_one_centre_are_no_worse_than_in_occt() {
    no_worse_than_occt("gchk_booleans_rings");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_bodies_that_lean_a_little_are_no_worse_than_in_occt() {
    no_worse_than_occt("gchk_booleans_leaning_many");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn designs_come_out_as_in_occt() {
    let bad = differences("gchk_booleans_many", false, same_body);
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

/// The same and others, all of a design turned and moved so that no number is round (families from 100 on).
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn designs_in_crooked_places_come_out_as_in_occt() {
    let bad = differences("gchk_booleans_placed_many", false, same_body);
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

/// BRepAlgoAPI_BuilderAlgo::BuildResult merges the history of the builder into an empty one, and a shape that has
/// generated something is no longer removed in that.
#[test]
fn the_history_is_that_of_occt() {
    let bad = differences("gchk_booleans", false, |ours, theirs| {
        (ours.counts == theirs.counts && ours.history != theirs.history).then(|| format!("{}\n    OCCT {}", ours.history, theirs.history))
    });
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}
