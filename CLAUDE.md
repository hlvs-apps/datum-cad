# CLAUDE.md

**The canonical agent guide is [`AGENTS.md`](AGENTS.md). Read it first.**

It has two sections — *Writing datum source* (the generate → `datum check` →
read E-code → repair loop, the CLI/exit-code tables, and the language hard
limits) and *Working on the compiler* (module map, commands, rustdoc, invariants)
— plus the full doc index. Do not duplicate it here.

The most critical project gates, restated inline so they are never missed:

## Gates (must pass before landing)

```sh
cargo test --workspace                 # full test suite (needs OpenCASCADE 7.9+ for datum-occt)
cargo clippy --all-targets -- -D warnings
cargo clippy -p datum-view --target wasm32-unknown-unknown -- -D warnings   # browser-only viewer code
```

CI runs all of them on every pull request. Do not run the full suite locally: run the tests of
what you changed, push, and wait for the check `passed`.

## Invariants (preserve in every change)

- **Determinism** — same source ⇒ same result. Iteration uses `Vec` / `BTreeMap`,
  never `HashMap`.
- **Total, fuel-limited evaluator** — no I/O, no unbounded loop; a runaway is the
  compile error `E0300`, never a hang. This is the untrusted-AI sandbox property.
- **No silent failures** — every error is a localized E-code with a source span,
  never a panic / `unwrap` on a production path.

See `AGENTS.md` for the rest (including the same-IR invariant and how to build the
on-demand Rust API docs).
