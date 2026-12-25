# The geometry kernel

A Rust port of Open CASCADE Technology 8.0.2, changed for datum. LGPL 2.1 with the Open CASCADE exception
([NOTICE](NOTICE)); the rest of datum is MIT and stays outside this folder. datum uses it through `crates/datum-kernel`,
with the cargo feature `rust-kernel` only.

It is a cargo workspace of its own: run cargo in this folder.

| | |
|---|---|
| `python3 test_all.py [crate …]` | builds and runs all tests side by side, then the bench and `bench/determinism.py` |
| `bench/run.py` | 1241 small cases whose right answers do not come from a kernel; it fails when one got worse |
| `bench/determinism.py` | the same BREP text, STEP text and triangles in every process and with any number of threads (`--many`: more than a hundred cases) |
| `occt-*` | one crate per OCCT toolkit or part of one; each names the C++ files it was made from |
| [`PORTING.md`](PORTING.md) | how a piece of OCCT is ported and compared |
| [`DEPARTURES.md`](DEPARTURES.md) | where the result differs from OCCT on purpose |
| `oracle/` | C++ programs that write down what OCCT 8.0.2 answers; `make_goldens.py` runs them all |
| `goldens/` | the small ones of those answers; tests that need the others are `#[ignore]`d |

Whoever gives away a program that is linked with this kernel gives its users the licence texts of this folder and the
source it was built from (LGPL 2.1, section 6). A public repository does that.
