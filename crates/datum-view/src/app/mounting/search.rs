//! The question for the mounting order: asked once for a build, as long as somebody wants to know.

use datum_view_proto::{Answer, ClientMsg, Mountings, Query, QueryError, Scene};

#[derive(Debug, Default)]
pub struct Search {
    asked: Option<Asked>,
    found: Option<Result<Mountings, QueryError>>,
}

#[derive(Debug)]
struct Asked {
    request: u64,
    generation: u64,
    since: f64,
}

impl Search {
    pub fn known(&self) -> Option<&Mountings> {
        self.found.as_ref()?.as_ref().ok()
    }

    /// Why nothing will be known.
    pub fn failed(&self) -> Option<&QueryError> {
        self.found.as_ref()?.as_ref().err()
    }

    /// Since when the server works on it.
    pub fn since(&self) -> Option<f64> {
        Some(self.asked.as_ref()?.since)
    }

    /// What the server has to be told by now. `build`: the one somebody looks at who wants to
    /// know. `number`: gives the next question its number.
    pub fn say(
        &mut self,
        build: Option<u64>,
        now: f64,
        number: impl FnOnce() -> u64,
    ) -> Vec<ClientMsg> {
        let mut out = Vec::new();
        let vain = |a: &mut Asked| build != Some(a.generation);
        if let Some(Asked { request, .. }) = self.asked.take_if(vain) {
            out.push(ClientMsg::Cancel { request });
        }
        if build.is_none() {
            // Whoever comes back after it went wrong wants it tried again.
            self.found.take_if(|f| f.is_err());
        }
        if let (Some(generation), None, None) = (build, &self.asked, &self.found) {
            let request = number();
            self.asked = Some(Asked {
                request,
                generation,
                since: now,
            });
            out.push(ClientMsg::Query {
                request,
                generation,
                query: Query::Mounting,
            });
        }
        out
    }

    /// The connection was lost, and the question with it.
    pub fn forget_asked(&mut self) {
        self.asked = None;
    }

    /// Another build: what was found is about the last one.
    pub fn renew(&mut self) {
        self.found = None;
    }

    /// Whether this was the answer to it.
    pub fn answer(
        &mut self,
        scene: &Scene,
        request: u64,
        result: &Result<Answer, QueryError>,
    ) -> bool {
        let Some(asked) = self.asked.take_if(|a| a.request == request) else {
            return false;
        };
        if asked.generation != scene.generation {
            return true;
        }
        let about = |m: &Mountings| {
            let all = scene.assemblies.iter().all(|a| m.of(a.node).is_some());
            all && m.nodes as usize == scene.nodes.len()
        };
        self.found = Some(match result {
            Ok(Answer::Mounting(m)) if about(m) => Ok(m.clone()),
            Ok(_) => Err(QueryError::Kernel {
                why: "the server answered something else".into(),
            }),
            Err(e) => Err(e.clone()),
        });
        true
    }
}
