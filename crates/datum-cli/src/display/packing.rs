//! Bodies on their way to the browser: each is packed as soon as it is meshed, on the thread that
//! meshed it, and with `--early` the server hears of it at once.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::Write;
use std::path::PathBuf;
use std::sync::{Mutex, PoisonError};

use datum_view_proto::{ChunkId, Early, Packed, Placement, Shape};

use super::protocol::chunk_file;

pub(crate) struct Packing {
    chunks: Mutex<BTreeMap<ChunkId, Vec<u8>>>,
    early: Option<Telling>,
}

/// Where finished bodies go, and where to say so.
struct Telling {
    dir: PathBuf,
    to: Mutex<File>,
}

impl Packing {
    /// `early`: the folder for finished bodies and the stdout to announce them on.
    pub(crate) fn new(early: Option<(PathBuf, File)>) -> Self {
        Packing {
            chunks: Mutex::default(),
            early: early.map(|(dir, to)| Telling {
                dir,
                to: Mutex::new(to),
            }),
        }
    }

    /// Pack the body of `part`, which stands at `placement`. The error is one line for people.
    pub(crate) fn add(
        &self,
        part: &str,
        shape: &Shape,
        placement: Placement,
    ) -> Result<ChunkId, String> {
        let Packed { id, bytes } = shape.pack().map_err(|e| e.to_string())?;
        if let Some(early) = &self.early {
            let body = Early {
                part: part.into(),
                chunk: id,
                placement,
            };
            early.tell(&body, &bytes);
        }
        let mut chunks = self.chunks.lock().unwrap_or_else(PoisonError::into_inner);
        chunks.insert(id, bytes);
        Ok(id)
    }

    pub(crate) fn into_chunks(self) -> BTreeMap<ChunkId, Vec<u8>> {
        self.chunks
            .into_inner()
            .unwrap_or_else(PoisonError::into_inner)
    }
}

impl Telling {
    /// Whatever goes wrong here is only noted: the scene has the body too, a little later.
    fn tell(&self, body: &Early, bytes: &[u8]) {
        let file = self.dir.join(chunk_file(body.chunk));
        let told = std::fs::write(file, bytes).and_then(|()| {
            let mut line = serde_json::to_vec(body)?;
            line.push(b'\n');
            let mut to = self.to.lock().unwrap_or_else(PoisonError::into_inner);
            to.write_all(&line)
        });
        if let Err(e) = told {
            let part = &body.part;
            eprintln!("note: `{part}` is not shown before the build is done: {e}");
        }
    }
}

#[cfg(test)]
mod tests {
    use datum_core::assembly::Transform;
    use datum_view_proto::Placement;

    // Value: protects=a body the browser moves is, to the bit, where the kernel's facts put it;
    // fails_when=one side sums a transform in another order than the other.
    #[test]
    fn the_browser_moves_a_body_as_the_compiler_does() {
        let mut state = 7u64;
        let mut random = || {
            state = (state.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
            (state >> 11) as f64 / (1u64 << 53) as f64 * 200.0 - 100.0
        };
        for _ in 0..2000 {
            let mut three = || [random(), random(), random()];
            let ([x, y, z], [angle, ..], shift, p) = (three(), three(), three(), three());
            let mut there = Transform::rotation(x, y, z, angle).unwrap();
            there.trans = shift;
            let here = Placement {
                turn: there.rot,
                shift,
            };
            assert_eq!(
                here.point(p).map(f64::to_bits),
                there.apply(p).map(f64::to_bits)
            );
            let (a, b) = (here.direction(p), there.apply_dir(p));
            assert_eq!(a.map(f64::to_bits), b.map(f64::to_bits));
        }
    }
}
