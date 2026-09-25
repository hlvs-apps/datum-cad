#!/usr/bin/env bash
# Limit the entire test/build process tree, including native geometry workers.
set -euo pipefail
if (( $# == 0 )); then
  echo 'usage: scripts/with-memory-limit.sh COMMAND [ARG ...]' >&2
  exit 2
fi
if ! command -v systemd-run >/dev/null || ! systemctl --user is-active default.target >/dev/null; then
  echo 'A running systemd user manager is required for the aggregate 20 GB limit.' >&2
  echo 'Alternatively use Docker with --memory=20000000000 --memory-swap=20000000000.' >&2
  exit 2
fi
exec systemd-run --user --scope --quiet \
  -p MemoryMax=20000000000 -p MemoryHigh=18000000000 \
  -p MemorySwapMax=0 -p TasksMax=512 \
  -p CPUQuota=400% -- bash -c '
    # Check from INSIDE the scope: systemd accepting properties is insufficient
    # when the user manager has no delegated memory controller.
    set -euo pipefail
    scope_path=
    while IFS=: read -r hierarchy controllers membership; do
      if [[ "$hierarchy" == 0 && -z "$controllers" ]]; then
        scope_path=$membership
        break
      fi
    done < /proc/self/cgroup
    if [[ "$scope_path" != /* ]]; then
      echo "Cannot verify a cgroup v2 memory limit; refusing to run command." >&2
      exit 2
    fi
    scope_dir=/sys/fs/cgroup$scope_path
    if ! read -r scope_memory_max < "$scope_dir/memory.max" ||
       ! read -r scope_swap_max < "$scope_dir/memory.swap.max"; then
      echo "Memory controller is not delegated to this scope; refusing to run command." >&2
      exit 2
    fi
    if [[ ! "$scope_memory_max" =~ ^[0-9]{1,11}$ ]] ||
       (( 10#$scope_memory_max == 0 || 10#$scope_memory_max > 20000000000 )) ||
       [[ "$scope_swap_max" != 0 ]]; then
      echo "Scope does not enforce at most 20 GB RAM and zero swap; refusing to run command." >&2
      exit 2
    fi
    export CARGO_BUILD_JOBS=${CARGO_BUILD_JOBS:-4}
    export RUST_TEST_THREADS=${RUST_TEST_THREADS:-4}
    exec "$@"
  ' datum-memory-guard "$@"
