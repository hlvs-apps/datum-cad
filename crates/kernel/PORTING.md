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
- Loops that wait for convergence have a limit, and every loop ticks (see below).
- Reuse what is there. Before writing a helper, search the crates for it; a helper that two crates need goes down to the
  lowest one.

## Work and its limit

No operation runs for ever (`occt_parallel::work`, not in OCCT). Work is counted in steps, so the answer is the same on
every computer and with any number of threads.

- The first line in the body of every `loop` and `while` is `occt_parallel::tick();`. A loop goes without it when its end
  is plain (over the degree of a spline, over knots) and a tick would cost too much, or when the number of its rounds
  depends on addresses (the chains of the maps): the same input would then not give the same count.
- The adaptors tick for every point they evaluate, the solvers for every step. Code that goes over `n` numbers in a `for`
  calls `ticks(n / 16)` or so: a step is 20 to 100 ns.
- What is made once and kept for others (a `Context`, a `OnceLock`) is made in `aside(|| ...)` or after
  `let _aside = Aside::begin();`. Who comes first depends on the threads, so it does not count for him.
- A table whose size comes from a file or from a ratio of lengths asks for `room::<T>(n)`.
- Beyond the limit a panic with the payload `TooMuchWork` unwinds to `limited`. So a value behind a lock is changed at the
  end, when it is complete, and nobody keeps the panic to himself.
- `OCCT_WORK=1 occt-probe ...` tells the steps, `OCCT_LIMIT=<n>` sets a limit, `OCCT_WHERE=1` tells where it was reached.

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
