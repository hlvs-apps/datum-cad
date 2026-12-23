//! The question for the mounting order: asked once for a build, as long as somebody wants to know.

use datum_view_proto::{Answer, ClientMsg, Mountings, Query, QueryError, Scene};

#[derive(Debug, Default)]
pub struct Search {
    asked: Option<Asked>,
    found: Option<Result<Mountings, QueryError>>,
    /// The ways that were found for an earlier build, as far as they are for bodies of this one.
    earlier: Option<Mountings>,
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

    /// The ways the parts come off, as far as anybody knows; without the order of this build they
    /// are [those of an earlier one](Self::is_earlier).
    pub fn ways(&self) -> Option<&Mountings> {
        self.known().or(self.earlier.as_ref())
    }

    /// The ways are from before the last change, and nobody has checked them for this build.
    pub fn is_earlier(&self) -> bool {
        self.known().is_none() && self.earlier.is_some()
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
    /// know. `settled`: it is not about to be replaced, so it is worth asking. `number`: gives the
    /// next question its number.
    pub fn say(
        &mut self,
        build: Option<u64>,
        settled: bool,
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
        let build = build.filter(|_| settled);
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

    /// `now` is shown, and `before` was until then: what was found is about that one.
    pub fn renew(&mut self, before: Option<&Scene>, now: &Scene) {
        let found = self.found.take().and_then(Result::ok);
        let ways = found.or(self.earlier.take());
        self.earlier = ways.and_then(|w| w.carried(before?, now));
    }

    /// Another design comes.
    pub fn forget(&mut self) {
        self.found = None;
        self.earlier = None;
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
        self.found = Some(match result {
            Ok(Answer::Mounting(m)) if m.fits(scene) => Ok(m.clone()),
            Ok(_) => Err(QueryError::Kernel {
                why: "the server answered something else".into(),
            }),
            Err(e) => Err(e.clone()),
        });
        if self.known().is_some() {
            self.earlier = None;
        }
        true
    }
}
