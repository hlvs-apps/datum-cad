# datum-tight-fem — the GATE image: everything `cargo test --workspace` and
# `cargo clippy --all-targets -- -D warnings` need on a host without OpenCASCADE.
#
#   datum-tight       Ubuntu 24.04 + OpenCASCADE 7.9.3 (built from source into /usr/local)
#                     + Rust via rustup (minimal profile) + a release `datum` (ENTRYPOINT)
#   datum-tight-xvfb  + xvfb, xauth, Mesa GL — the shaded-render tests need an X display
#   datum-tight-fem   + gmsh + CalculiX `ccx` — the FEM tests FAIL (never skip) without
#                       them (eng-review decision D10)
#                     + clippy + rustfmt — the minimal rustup profile ships neither
#
# The two base images are local builds; their recipes are not in this repository.
#
# Build (from the repository root):
#   docker build -t datum-tight-fem -f docker/datum-tight-fem.Dockerfile docker
# Check the FEM tools (`ccx -v` prints its version and exits non-zero by design):
#   docker run --rm --entrypoint bash datum-tight-fem -c 'gmsh --version; ccx -v'
# Run the gates: see AGENTS.md, "Build / test / lint".
FROM datum-tight-xvfb
RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends gmsh calculix-ccx \
 && rm -rf /var/lib/apt/lists/*
RUN rustup component add clippy rustfmt
