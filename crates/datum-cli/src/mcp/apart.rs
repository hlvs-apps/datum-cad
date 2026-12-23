//! Parts that are apart: what the agent may ask for, and what it is told about a view in which
//! the user had them so.

use datum_view_proto::{
    Answer, Apart, ApartWhy, Explode, Mounting, Query, QueryError, Scene, Standing, Units,
};
use serde_json::{json, Value};

use super::args::{ExplodeBy, LayoutArgs};
use super::names::{self, node_id};
use super::text::num;
use crate::serve::{assembly_in, select, ApartRequest, SessionHandle, SEARCH_TIMES};

impl LayoutArgs {
    /// What it asks for, or what is wrong with that whatever design is open.
    pub fn apart(&self) -> Result<Option<ApartRequest>, String> {
        let with_cut = |what: &str| {
            Err(format!(
                "give `section` or `{what}`, not both: the viewer cuts nothing open while parts \
                 are apart"
            ))
        };
        match (self.explode, self.step) {
            (Some(_), Some(_)) => Err("give `explode` or `step`, not both".to_string()),
            (None, _) if self.explode_by.is_some() => {
                Err("`explode_by` says how to `explode`: give that too, from 0 to 1".to_string())
            }
            (_, None) if self.step_of.is_some() => {
                Err("`step_of` says of what to show the `step`: give that too".to_string())
            }
            (None, None) => Ok(None),
            (Some(amount), None) => {
                if !(0.0..=1.0).contains(&amount) {
                    return Err(format!(
                        "`explode` goes from 0 (assembled) to 1 (all apart); it cannot be {}",
                        num(amount)
                    ));
                }
                if self.section.is_some() && amount > 0.0 {
                    return with_cut("explode");
                }
                let by = match self.explode_by {
                    Some(ExplodeBy::Groups) => Units::Groups,
                    Some(ExplodeBy::Parts) | None => Units::Parts,
                };
                Ok(Some(ApartRequest::Explode(Explode { amount, by })))
            }
            (None, Some(step)) => {
                // Its number is one more, and that must fit too.
                let from_0 = step.checked_sub(1).and_then(|s| u32::try_from(s).ok());
                let Some(step) = from_0.filter(|s| *s < u32::MAX) else {
                    return Err(format!(
                        "the steps are counted from 1: there is no `step` {step} (at most {})",
                        u32::MAX
                    ));
                };
                if self.section.is_some() {
                    return with_cut("step");
                }
                Ok(Some(ApartRequest::Step {
                    of: self.step_of.clone(),
                    step,
                }))
            }
        }
    }
}

/// Step `step`, which counts from 0, as everybody reads it.
fn number(step: u32) -> u64 {
    u64::from(step) + 1
}

/// Whether `scene` has what is asked for: `Err` says what it has instead.
pub fn fits(request: &ApartRequest, scene: &Scene) -> Result<(), String> {
    let all = &scene.assemblies;
    if all.is_empty() {
        return Err(
            "nothing was changed: the design has no assembly of more than one part, so \
                    nothing comes apart"
                .to_string(),
        );
    }
    let listed = || {
        let names = all.iter().map(|a| {
            let name = &scene.nodes[a.node as usize].name;
            format!("{name} ({})", node_id(a.node, scene.generation))
        });
        names.collect::<Vec<_>>().join(", ")
    };
    match request {
        ApartRequest::Explode(explode) => {
            let groups = all.iter().any(|a| !a.groups.is_empty());
            if explode.by == Units::Groups && !groups {
                return Err(
                    "nothing was changed: the source makes no groups of parts, so there \
                            is only `explode_by` parts"
                        .to_string(),
                );
            }
        }
        ApartRequest::Step { of: None, .. } if all.len() > 1 => {
            return Err(format!(
                "nothing was changed: the design has {} assemblies, each with steps of its own. \
                 Say which with `step_of`: {}",
                all.len(),
                listed()
            ));
        }
        ApartRequest::Step { of: Some(name), .. } => {
            let meant = select(name, scene);
            let why = match all.iter().filter(|a| meant.contains(&a.node)).count() {
                1 => return Ok(()),
                0 if meant.is_empty() => names::hint(scene, name),
                0 => "that is no whole assembly".to_string(),
                n => format!("{n} assemblies are called that; give the id of the one you mean"),
            };
            return Err(format!(
                "nothing was changed: `step_of` `{name}`: {why}. The assemblies: {}",
                listed()
            ));
        }
        ApartRequest::Step { .. } => {}
    }
    Ok(())
}

fn assembly(scene: &Scene, of: Option<&str>) -> Option<u32> {
    let among = of.map(|name| select(name, scene));
    assembly_in(scene, among.as_deref())
}

/// A step that is there: its number from 1, of how many, and what is done in it.
pub struct Step {
    pub number: u64,
    pub of: usize,
    pub text: String,
}

/// The step that is asked for. The first question about a build waits for the search for the
/// mounting order; the viewer then gets the same answer at once. A client that gives up waiting ends
/// this call and not the search, or one that takes longer than the client waits would never end.
/// `tried`: the scene has values the user tries. `Err`: why there is none; nothing when another
/// build has replaced this one.
pub async fn step(
    handle: &SessionHandle,
    scene: &Scene,
    tried: bool,
    of: Option<&str>,
    step: u32,
) -> Result<Step, Option<String>> {
    let generation = scene.generation;
    let search = tokio::spawn(handle.query(Some(generation), Query::Mounting));
    let known = search.await.unwrap_or_else(|e| {
        let why = format!("internal: {e}");
        Err(QueryError::Kernel { why })
    });
    let mountings = match known.map(|a| a.answer) {
        // The viewer shows nothing of one that does not fit either.
        Ok(Answer::Mounting(mountings)) if mountings.fits(scene) => mountings,
        Ok(_) => {
            let why = "internal: the answer is about other parts than those on screen. Call show";
            return Err(Some(why.to_string()));
        }
        Err(QueryError::StaleRef { .. }) => return Err(None),
        Err(e) => return Err(Some(unknown(e, generation))),
    };
    let mounting = assembly(scene, of).and_then(|a| mountings.of(a));
    let Some(mounting) = mounting else {
        let why = "internal: nothing is known of this assembly. Call show";
        return Err(Some(why.to_string()));
    };
    pick(mounting, scene, tried, step).map_err(Some)
}

fn pick(mounting: &Mounting, scene: &Scene, tried: bool, step: u32) -> Result<Step, String> {
    if let Some(none) = &mounting.no_order {
        let stuck: Vec<&str> = (none.stuck.iter())
            .filter_map(|n| scene.nodes.get(*n as usize))
            .map(|n| n.name.as_str())
            .collect();
        let stuck = match stuck.is_empty() {
            true => String::new(),
            false => format!(" Stuck: {}.", stuck.join(", ")),
        };
        let source = match tried {
            true => {
                " This is about the model with the values the user tries. The source was not \
                 judged and may well have an order, so there is nothing to fix in it for this."
            }
            false => "",
        };
        return Err(format!(
            "nothing was changed: there are no steps to show. {}.{stuck}{source} `explode` works \
             without them",
            none.why.trim_end_matches('.')
        ));
    }
    let of = mounting.steps.len();
    match mounting.steps.get(step as usize) {
        Some(found) => Ok(Step {
            number: number(step),
            of,
            text: found.text.clone(),
        }),
        None => Err(format!(
            "nothing was changed: the mounting has {of} steps, so there is no `step` {}",
            number(step)
        )),
    }
}

fn unknown(e: QueryError, generation: u64) -> String {
    let why = match e {
        QueryError::SourceChanged => {
            format!(
                "the source is not the one of build {generation} any more, so the steps of that \
                 build cannot be worked out. Once show has built the new one, call layout again"
            )
        }
        QueryError::TimeLimit { .. } => format!(
            "the search for the mounting order was stopped: {e}. `explode` works without it; for \
             the steps ask the user to start this server with a larger --build-timeout (the \
             search may take {SEARCH_TIMES} times that)"
        ),
        e => format!("the mounting order is not known: {e}"),
    };
    format!("nothing was changed: {why}")
}

/// What is said of a layout that was applied.
pub fn applied(request: &ApartRequest, step: Option<&Step>) -> String {
    match (request, step) {
        (ApartRequest::Explode(explode), _) => format!("exploded {}", by_how_much(explode)),
        (ApartRequest::Step { .. }, Some(s)) => {
            format!(
                "step {} of {} of the mounting: \"{}\"",
                s.number, s.of, s.text
            )
        }
        (ApartRequest::Step { step, .. }, None) => format!(
            "step {} of the mounting, as soon as the viewer has worked out the order, which can \
             take minutes; the layout tool waits for it and says what the step is",
            number(*step)
        ),
    }
}

fn by_how_much(explode: &Explode) -> String {
    let by = match explode.by {
        Units::Parts => "part by part",
        Units::Groups => "groups first, then the parts in them",
    };
    format!(
        "by {} % ({by})",
        num((1000.0 * explode.amount).round() / 10.0)
    )
}

/// How the parts stood in the user's view.
pub fn text(apart: &Apart) -> String {
    match &apart.why {
        ApartWhy::Explode { explode, standing } => {
            let ways = match standing {
                Standing::NotChecked => {
                    "the ways they leave are read off the connectors and NOT CHECKED yet"
                }
                Standing::Earlier => {
                    "the ways they leave are those of an earlier build and NOT CHECKED for this one"
                }
                Standing::Proven => {
                    "proven: every part leaves the way it goes in when it is mounted"
                }
                Standing::NotProven => {
                    "NOT PROVEN: datum has no proof that they can go in along these ways"
                }
            };
            format!("exploded {}, {ways}", by_how_much(explode))
        }
        ApartWhy::Step {
            step,
            of,
            done,
            text,
            ..
        } => {
            let done = match *done < 1.0 {
                true => format!(" ({} % done)", num((100.0 * done).round())),
                false => String::new(),
            };
            format!(
                "showing step {} of {of} of the mounting{done}: \"{text}\", without the parts \
                 that come later",
                number(*step)
            )
        }
    }
}

/// Without where every part stood.
pub fn json(apart: &Apart, generation: u64) -> Value {
    match &apart.why {
        ApartWhy::Explode { explode, standing } => json!({
            "explode": explode.amount,
            "explode_by": explode.by,
            "ways": standing,
        }),
        ApartWhy::Step {
            assembly,
            step,
            of,
            done,
            text,
        } => json!({
            "step": number(*step),
            "of": of,
            "step_of": node_id(*assembly, generation),
            "done": done,
            "text": text,
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn step(step: i64) -> Result<Option<ApartRequest>, String> {
        LayoutArgs {
            step: Some(step),
            ..LayoutArgs::default()
        }
        .apart()
    }

    // Value: protects=ways that were found before the last change never pass for checked;
    // fails_when=the agent is told that they are proven, or read off the connectors; no_claim=when
    // the page shows them (datum-view app/tests/mounting.rs)
    #[test]
    fn ways_of_an_earlier_build_are_not_called_checked() {
        let apart = Apart {
            why: ApartWhy::Explode {
                explode: Explode::default(),
                standing: Standing::Earlier,
            },
            arrangement: Default::default(),
        };
        let said = text(&apart);
        assert!(
            said.contains("of an earlier build and NOT CHECKED for this one"),
            "{said}"
        );
        assert_eq!(json(&apart, 7)["ways"], "earlier");
    }

    /// `open` says which step comes before anybody knows how many there are.
    #[test]
    fn a_step_number_is_one_that_can_be_counted_to() {
        const LAST: i64 = u32::MAX as i64;
        for (number, said) in [(1, "step 1 of"), (LAST, "step 4294967295 of")] {
            let request = step(number).unwrap().unwrap();
            assert!(applied(&request, None).starts_with(said), "{number}");
        }
        for number in [LAST + 1, LAST + 2, i64::MAX, 0, i64::MIN] {
            let why = step(number).unwrap_err();
            let needed = format!("there is no `step` {number}");
            assert!(why.contains(&needed) && why.contains("4294967295"), "{why}");
        }
    }
}
