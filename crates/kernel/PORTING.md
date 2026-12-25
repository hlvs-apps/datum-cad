# How to port a piece of OCCT

The source is OCCT 8.0.2 (tag `V8_0_2`), the answer key a build of it. `OCCT_SOURCE` and `OCCT` name the two folders.

## Port, do not invent

- Class by class, function by function, branch by branch, in the order of the C++. Same operand order, same tolerances,
  same iteration limits, same tie-breaks. That is what makes the results equal to the last bit.
- **Never recognise a shape** ("is this a box, a plate with holes?") to give it a result of its own. The general algorithm
  is the port. If it fails where the C++ does not, the port has a fault: find it.
- Logic in headers (`.hxx`, `.lxx`) counts. `.gxx` templates become one generic.
- What is not ported returns `Err(NotImplemented)` with the name of the C++ function, never a guess. Say so in your report.
- A bug of OCCT is kept at first. It is repaired later, with a test whose right answer does not come from a kernel, and an
  entry in `DEPARTURES.md`.
- Undefined behaviour (memory that was never written, reads past the end) cannot be ported: choose what is safe.
- C++ exceptions are `Err`. No `unwrap`, `expect`, `panic!` or unchecked index on anything that depends on the input.
- Result order must not depend on the addresses of objects or on a random hash: iterate over `Vec`s and indexed maps.
  A `HashMap` is for looking things up.
- Loops that wait for convergence have a limit.
- Reuse what is there. Before writing a helper, search the crates for it; a helper that two crates need goes down to the
  lowest one.

## Compare

1. Write `oracle/<prefix>_<topic>.cpp`, which feeds OCCT many inputs (a fixed seed, plus the edge cases: tangency, seams,
   poles, coaxial, coincident, degenerate) and prints inputs and answers as JSON (`oracle.hxx`).
   `make -C oracle OCCT=<folder> bin/<name>`.
2. The test in `occt-<crate>/tests/` runs the port on the same inputs (`occt_testkit::golden`). Numbers: 0 ulps unless
   the reason is written down. Shapes: `occt_shapediff` against `BRepTools::Write`'s text.
3. Numbers made on another version of the C library differ in the last digits: its sine and cosine changed. Make them new.
4. Small answer files (up to 300 kB) go to `goldens/`. Tests that need a larger one are `#[ignore = "needs OCCT_GOLDENS"]`;
   `OCCT_GOLDENS` names the folder that holds all of them.
5. Equal to OCCT is not yet right. Check results also against what needs no kernel: a formula, points inside and outside.

## Traps

- GCC merges `sin(x)` and `cos(x)` of one argument into the C library's `sincos`, which differs in the last digit on some
  arguments: call `occt_gp::sin_cos` where OCCT's binary does.
- Never `mul_add`: OCCT is built without it. Some C++ compares in 80 bits (`long double`).
- OCCT's release build leaves out every `*_Raise_if` of its libraries (`No_Exception`), those in headers too: `gp_Dir2d` of
  a null vector is no number there, and `gp_Elips2d` takes a minor radius that is the longer one. A program that includes
  the headers has the checks. `throw` stays.
