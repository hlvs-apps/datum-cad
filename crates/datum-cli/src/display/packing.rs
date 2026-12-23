//! Bodies on their way to the browser: each is packed as soon as it is meshed, on the thread that
//! meshed it, and with `--early` the server hears of it at once.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{self, Write};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use datum_view_proto::{ChunkId, Early, Packed, Placement, Shape};

use super::protocol::chunk_file;

pub(crate) struct Packing {
    done: Mutex<Done>,
    early: Option<Telling>,
}

#[derive(Default)]
struct Done {
    chunks: BTreeMap<ChunkId, Vec<u8>>,
    /// The chunk of every mesh, by the mesh's key: equal parts are packed once.
    of_mesh: BTreeMap<[u8; 32], ChunkId>,
}

/// Where finished bodies go, and where to say so.
struct Telling {
    dir: PathBuf,
    to: Mutex<File>,
    /// Two bodies finished at the same moment can be one chunk: the first writes its file, and the
    /// other one waits for that.
    files: Mutex<BTreeMap<ChunkId, Arc<Written>>>,
}

/// Set as soon as the file of a chunk is there, or why it is not.
type Written = OnceLock<Result<(), String>>;

impl Packing {
    /// `early`: the folder for finished bodies and the stdout to announce them on.
    pub(crate) fn new(early: Option<(PathBuf, File)>) -> Self {
        Packing {
            done: Mutex::default(),
            early: early.map(|(dir, to)| Telling {
                dir,
                to: Mutex::new(to),
                files: Mutex::default(),
            }),
        }
    }

    /// Pack the body of `part`, which stands at `placement`; `mesh` is the key of the mesh `shape`
    /// was made of. The error is one line for people.
    pub(crate) fn add(
        &self,
        part: &str,
        mesh: &[u8; 32],
        shape: &Shape,
        placement: Placement,
    ) -> Result<ChunkId, String> {
        let done = || self.done.lock().unwrap_or_else(PoisonError::into_inner);
        let known = done().of_mesh.get(mesh).copied();
        let (chunk, new) = match known {
            Some(chunk) => (chunk, None),
            None => {
                let Packed { id, bytes } = shape.pack().map_err(|e| e.to_string())?;
                (id, Some(bytes))
            }
        };
        if let Some(early) = &self.early {
            let body = Early {
                part: part.into(),
                chunk,
                placement,
            };
            early.tell(&body, new.as_deref());
        }
        if let Some(bytes) = new {
            let mut done = done();
            done.of_mesh.insert(*mesh, chunk);
            done.chunks.insert(chunk, bytes);
        }
        Ok(chunk)
    }

    pub(crate) fn into_chunks(self) -> BTreeMap<ChunkId, Vec<u8>> {
        let done = self.done.into_inner();
        done.unwrap_or_else(PoisonError::into_inner).chunks
    }
}

impl Telling {
    /// `bytes`: the chunk, unless an earlier body was the same. Whatever goes wrong here is only
    /// noted: the scene has the body too, a little later.
    fn tell(&self, body: &Early, bytes: Option<&[u8]>) {
        let file = {
            let mut files = self.files.lock().unwrap_or_else(PoisonError::into_inner);
            files.entry(body.chunk).or_default().clone()
        };
        let write = || match bytes {
            Some(bytes) => self.write(body.chunk, bytes).map_err(|e| e.to_string()),
            None => Err("its file was never written".to_string()),
        };
        let told = file.get_or_init(write).clone().and_then(|()| {
            let mut line = serde_json::to_vec(body).map_err(|e| e.to_string())?;
            line.push(b'\n');
            let mut to = self.to.lock().unwrap_or_else(PoisonError::into_inner);
            to.write_all(&line).map_err(|e| e.to_string())
        });
        if let Err(e) = told {
            let part = &body.part;
            eprintln!("note: `{part}` is not shown before the build is done: {e}");
        }
    }

    /// Under the name of the chunk there is nothing or all of it.
    fn write(&self, chunk: ChunkId, bytes: &[u8]) -> io::Result<()> {
        let half = self.dir.join(format!("{chunk}.part"));
        std::fs::write(&half, bytes)?;
        std::fs::rename(half, self.dir.join(chunk_file(chunk)))
    }
}

#[cfg(test)]
mod tests {
    use std::io::{BufRead, BufReader};
    use std::sync::Barrier;

    use datum_core::assembly::Transform;
    use datum_view_proto::{ChunkId, Early, Placement};

    use super::super::protocol::chunk_file;
    use super::Packing;

    // Value: protects=what the server is told is finished it can read, all of it, also when equal
    // bodies are finished at the same moment; fails_when=two of them write one file, or a line goes
    // out before the file is whole.
    #[test]
    fn a_body_that_is_told_of_has_all_of_its_file() {
        const TWINS: usize = 6;
        const ROUNDS: u8 = 40;
        // Not written in one go.
        let bytes = vec![7; 1 << 20];
        let dir = tempfile::tempdir().unwrap();
        let (told, tell) = std::io::pipe().unwrap();
        let out = std::fs::File::from(std::os::fd::OwnedFd::from(tell));
        let telling = Packing::new(Some((dir.path().to_path_buf(), out))).early;
        let telling = &telling.unwrap();
        let together = &Barrier::new(TWINS);
        std::thread::scope(|scope| {
            for twin in 0..TWINS {
                let bytes = &bytes;
                scope.spawn(move || {
                    for round in 0..ROUNDS {
                        let body = Early {
                            part: format!("part {twin}"),
                            chunk: ChunkId([round; 16]),
                            placement: Placement::HERE,
                        };
                        together.wait();
                        telling.tell(&body, Some(bytes));
                    }
                });
            }
            let lines = BufReader::new(told).lines();
            let whole = lines.take(TWINS * usize::from(ROUNDS)).map(|line| {
                let body: Early = serde_json::from_str(&line.unwrap()).unwrap();
                std::fs::read(dir.path().join(chunk_file(body.chunk))).unwrap() == bytes
            });
            let broken = whole.filter(|whole| !whole).count();
            assert_eq!(broken, 0);
        });
        let mut files = std::fs::read_dir(dir.path()).unwrap().flatten();
        assert!(files.all(|f| f.path().extension().is_some_and(|e| e == "chunk")));
    }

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
