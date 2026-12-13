# datum-tight-fem — the GATE image: everything `cargo test --workspace` and
# `cargo clippy --all-targets -- -D warnings` need on a host without OpenCASCADE.
#
#   datum-tight       Ubuntu 24.04 + OpenCASCADE 7.9.3 (built from source into /usr/local)
#                     + Rust via rustup (minimal profile) + a release `datum` (ENTRYPOINT)
#   datum-tight-xvfb  + xvfb, xauth, Mesa GL — the shaded-render tests need an X display
#   datum-tight-fem   + Gmsh shared library for the FEM tests
#                     + clippy + rustfmt — the minimal rustup profile ships neither
#                     + the wasm32 target — `datum` embeds its browser viewer, compiled by
#                       crates/datum-cli/build.rs
#                     + Mesa's software Vulkan driver (lavapipe) — the viewer's render tests
#                       need a graphics adapter, and a container has no GPU
#
# The two base images are local builds; their recipes are not in this repository.
#
# Build (from the repository root):
#   docker build -t datum-tight-fem -f docker/datum-tight-fem.Dockerfile docker
# Check the mesher:
#   docker run --rm --entrypoint bash datum-tight-fem -c 'ldconfig -p | grep -F libgmsh.so'
# Check the Vulkan driver:
#   docker run --rm --entrypoint bash datum-tight-fem -c 'ls /usr/share/vulkan/icd.d/lvp_icd*'
# Run the gates: see AGENTS.md, "Build / test / lint".
FROM datum-tight-xvfb
RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      libgmsh4.12t64 libvulkan1 mesa-vulkan-drivers \
 && rm -rf /var/lib/apt/lists/*
RUN rustup component add clippy rustfmt \
 && rustup target add wasm32-unknown-unknown
