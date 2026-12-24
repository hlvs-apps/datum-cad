//! Questions that keep the server at work for minutes. One that nobody waits for any more is taken
//! back: the server stops with it, and the next one need not wait.

use datum_view_proto::ClientMsg;

/// Those that are on their way, each with what the asker has to know of it.
#[derive(Debug)]
pub struct Long<T>(Vec<(u64, T)>);

impl<T> Default for Long<T> {
    fn default() -> Self {
        Long(Vec::new())
    }
}

impl<T> Long<T> {
    pub fn add(&mut self, request: u64, about: T) {
        self.0.push((request, about));
    }

    pub fn about(&self) -> impl Iterator<Item = &T> {
        self.0.iter().map(|(_, about)| about)
    }

    /// The answer to this one has come, if it was one of them.
    pub fn answered(&mut self, request: u64) -> Option<T> {
        let i = self.0.iter().position(|(r, _)| *r == request)?;
        Some(self.0.remove(i).1)
    }

    /// The connection was lost, and the questions with it.
    pub fn forget(&mut self) {
        self.0.clear();
    }

    /// Those that are not `wanted` any more: what the server has to be told.
    pub fn take_back(&mut self, wanted: impl Fn(u64, &T) -> bool) -> Vec<ClientMsg> {
        let mut out = Vec::new();
        self.0.retain(|(request, about)| {
            let stays = wanted(*request, about);
            if !stays {
                out.push(ClientMsg::Cancel { request: *request });
            }
            stays
        });
        out
    }
}
