# Building datum from source

**For AI agents asked to install datum:** clone the repository, install what is missing from the list
below (ask before `sudo`), then:

```sh
rustup target add wasm32-unknown-unknown
cargo build --release -p datum-cli
claude mcp add -s user datum -- /abs/path/target/release/datum mcp     # Claude Code
codex mcp add datum -- /abs/path/target/release/datum mcp              # Codex
```

Check that `claude mcp list` says `Connected`, and tell the user to restart their session. How to
write datum and use the viewer: [AGENTS.md](../AGENTS.md).

`datum` needs Rust. Its geometry kernel is in Rust too ([`crates/kernel`](../crates/kernel)) and is compiled with it:
no C++ is compiled and no OpenCASCADE is needed. The kernel is under the
[LGPL 2.1 with the Open CASCADE exception](../crates/kernel/NOTICE), the rest of datum under the MIT licence; a `datum`
binary contains the kernel. The full test suite also needs the **Gmsh shared library** for FEM and a
**graphics device** for the shaded pictures (`draw --color`, robot-plan sheets, the viewer): a
graphics card, or Mesa's software driver (`mesa-vulkan-drivers`). No screen is needed; without a
device those pictures are `E0471`. `datum-core` builds without a kernel, which stays behind a trait.

The browser viewer is compiled along with `datum` and needs Rust's wasm target, which makes the
first build take longer:

```sh
rustup target add wasm32-unknown-unknown
```

- **Ubuntu 26.04**: `sudo apt install libgmsh-dev mesa-vulkan-drivers`

### The C++ kernel

The cargo feature `opencascade` puts an installed **OpenCASCADE ≥ 7.9** in the place of the kernel in Rust, and
compiles datum's C++ shim against it:

```sh
cargo build --release -p datum-cli --features opencascade
```

- **Ubuntu 26.04** (OCCT 7.9.2 from apt, found under `/usr`): `sudo apt install 'libocct-*-dev'`
- **macOS**: `brew install opencascade` (found via `brew --prefix opencascade`).
- **Any other install**: `DATUM_OCCT_PREFIX=<prefix>` (the directory holding
  `include/opencascade`); `DATUM_OCCT_LIBDIR=<dir>` when the libraries are not in
  `<prefix>/lib`, `<prefix>/lib/<multiarch>` or `<prefix>/lib64`. A lib dir outside
  the dynamic loader's search path also needs `LD_LIBRARY_PATH=<dir>` to run
  `datum`. The full lookup order is in `crates/datum-occt/build.rs`.

`datum simulate` loads the Gmsh shared library to mesh the geometry and uses an embedded
FieldCraft solver to compute displacements and stresses. Set
`DATUM_GMSH_LIBRARY` to select a specific shared library file. Set
`DATUM_GMSH` to opt into a legacy Gmsh executable and override library selection.

Set `DATUM_FEM_SOLVER=cpu` to force CPU execution. The default `auto` can accelerate larger eligible systems
when the NVIDIA CUDA runtime and cuDSS 1.x shared libraries are available.
`DATUM_FEM_SOLVER=cuda` requests GPU factorization explicitly.
`DATUM_CUDSS_LIBRARY` can point to the installed cuDSS shared library, and
`DATUM_CUDART_LIBRARY` can select its matching CUDA runtime. On Linux with
a working NVIDIA driver and CUDA 12 runtime, cuBLAS and NVRTC installed,
datum also discovers this user-local installation:

```sh
python3 -m pip install --no-deps --target "${XDG_DATA_HOME:-$HOME/.local/share}/datum/cuda" nvidia-cudss-cu12==1.0.0.35
```

See the [FEM validation results](../artifacts/fem-validation/README.md) for solver
comparisons and regression runs. The [solver study archive](../artifacts/fem-solver-study.zip)
contains prototype reproduction instructions for datum revision `a7f6105`.

```sh
cargo build --workspace
cargo test --workspace     # headless is fine: pictures are drawn without a screen
cargo clippy --all-targets -- -D warnings
cargo clippy -p datum-view --target wasm32-unknown-unknown -- -D warnings
```

[`docker/datum-tight-fem.Dockerfile`](../docker/datum-tight-fem.Dockerfile) is an
optional containerised gate for CI only — see
[AGENTS.md → Build / test / lint](../AGENTS.md#build--test--lint).
