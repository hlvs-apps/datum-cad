#!/usr/bin/env python3
"""Run the workspace's test binaries in shards, on machines that did not build them.

  shard_tests.py pack MESSAGES BUNDLE   MESSAGES = `cargo test --no-run --message-format=json` output;
                                        writes every built executable + the manifest to BUNDLE (tar.zst)
  shard_tests.py run INDEX COUNT        runs shard INDEX (0-based) of COUNT
  shard_tests.py times LOG...           rewrites .github/test-times.json from the job logs of one run
                                        (`gh run view RUN --log > LOG`)

.github/test-times.json holds [wall s, CPU s] of every test that takes LONG or more. Such a test
gets a process of its own; the others share one per binary, up to CHUNK of them, on parallel threads
as under `cargo test` (that is what runs the kernel's locks against each other, see "Kernel threads"
in AGENTS.md). No test may count on sharing a process with another one.

The processes go to the shard with the least CPU time so far, dearest first. A shard starts them
longest first, the next one as soon as a core is idle, so several run side by side; what stands in
ALONE runs with no neighbour. A stale or missing time makes the shards slower, never incomplete.
Doc tests are not covered: cargo runs those.
"""
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

MANIFEST = Path("target/ci-tests.json")
# Shared libraries the programs load: CI links the kernel as one, and Rust's std then is one too.
# A machine that runs tests has no Rust, so both go into the bundle.
LIBRARIES = Path("target/ci-lib")
TIMES = Path(".github/test-times.json")
CORES = 4  # of a runner
LONG = 2  # seconds
SHORT = (0.25, 0.4)  # wall and CPU seconds of a test that is not listed
CHUNK = 80  # tests that are not listed, in one process
FREE_MB = 5000  # with less memory available nothing more is started (the largest test takes 4300)
LIMIT = float(os.environ.get("TEST_LIMIT_S", 60 * 60))  # a process that runs longer hangs

# Tests with a time limit that neighbours could make them miss: a binary, or a binary and a test.
ALONE = {
    "datum-core/w3a_review_fixes": "limits of 0.5 to 5 s on what must not become quadratic again",
    "datum-cli/cli_insertion_search a_64_link_chain_and_stair_assemble_within_a_generous_bound":
        "the search must end within 60 s",
}

CASE = re.compile(r"^CASE ([\d.]+) s (.+)$", re.M)  # printed by crates/datum-cli/tests/in_parts
RESULT = re.compile(r"^test result: \w+\. (\d+) passed; (\d+) failed; (\d+) ignored", re.M)
TEST = re.compile(r"^test (\S+)(?: - should panic)? \.\.\. (ok|FAILED) <([\d.]+)s>$", re.M)
IGNORED = re.compile(r"^test (\S+)(?: - should panic)? \.\.\. ignored", re.M)
TIME = re.compile(r"^(?:.*Z )?TIME ([\d.]+) ([\d.]+) (\S+ \S+)$", re.M)


def find_libraries(root):
    """The programs started from here on find the libraries of the bundle."""
    if (root / LIBRARIES).is_dir():
        os.environ["LD_LIBRARY_PATH"] = str(root / LIBRARIES)


def pack(messages, bundle):
    root = Path.cwd()
    tests, files = [], {str(MANIFEST)}
    messages = [json.loads(line) for line in Path(messages).read_text().splitlines() if line.startswith("{")]
    libraries = {file for msg in messages if msg.get("reason") == "compiler-artifact"
                 and "dylib" in msg["target"]["crate_types"] and not msg["profile"]["test"]
                 for file in msg["filenames"] if file.endswith(".so")}
    if libraries:
        std = subprocess.run(["rustc", "--print", "target-libdir"], capture_output=True, text=True, check=True)
        libraries |= {str(path) for path in Path(std.stdout.strip()).glob("libstd-*.so")}
        LIBRARIES.mkdir(parents=True, exist_ok=True)
        files |= {str(Path(shutil.copy(library, LIBRARIES)).relative_to(".")) for library in libraries}
        find_libraries(root)
    for msg in messages:
        if msg.get("reason") != "compiler-artifact" or not msg.get("executable"):
            continue
        exe = str(Path(msg["executable"]).relative_to(root))
        files.add(exe)
        if msg["profile"]["test"]:
            package = Path(msg["manifest_path"]).parent
            listed = subprocess.run([root / exe, "--list", "--format", "terse"], cwd=package,
                                    capture_output=True, text=True, check=True).stdout
            tests.append({"exe": exe, "package": str(package.relative_to(root)),
                          "name": f"{package.name}/{msg['target']['name']}",
                          "tests": sorted(line[: -len(": test")] for line in listed.splitlines()
                                          if line.endswith(": test"))})
    if not tests:
        sys.exit("no test executables in the cargo messages")
    tests.sort(key=lambda t: (t["name"], t["exe"]))
    known = {t["name"] for t in tests} | {f"{t['name']} {test}" for t in tests for test in t["tests"]}
    if gone := sorted(set(ALONE) - known):
        sys.exit(f"ALONE in {sys.argv[0]} names tests that do not exist: {gone}")
    MANIFEST.write_text(json.dumps(tests, indent=1))
    listing = Path("target/ci-files.txt")
    listing.write_text("\n".join(sorted(files)) + "\n")
    subprocess.run(["tar", "--zstd", "-cf", bundle, "-T", str(listing)], check=True)
    raw = sum(os.path.getsize(f) for f in files)
    print(f"{sum(len(t['tests']) for t in tests)} tests in {len(tests)} binaries, {len(files)} files, "
          f"{raw / 1e9:.2f} GB raw, {os.path.getsize(bundle) / 1e9:.2f} GB packed")


class Job:
    """Tests of one binary that share a process, and what they are expected to take."""

    def __init__(self, binary, tests, times, alone=False):
        self.binary, self.tests, self.alone = binary, tests, alone
        self.name = binary["name"] + (f" {tests[0]}" if len(tests) == 1 else f": {len(tests)} tests")
        known = [times.get(f"{binary['name']} {test}", SHORT) for test in tests]
        self.wall = max(max(w for w, _ in known), sum(w for w, _ in known) / CORES)
        self.cpu = sum(c for _, c in known)
        self.cores = min(CORES, self.cpu / max(self.wall, 0.01))
        self.load = self.wall * CORES if alone else self.cpu  # what it takes from its shard
        self.ident = (binary["name"], binary["exe"], tests[0])


def split(manifest, times):
    """Every test of the manifest, once."""
    jobs = []
    for binary in manifest:
        alone, short = [], []
        for test in binary["tests"]:
            label = f"{binary['name']} {test}"
            if label in ALONE or binary["name"] in ALONE:
                alone.append(test)
            elif label in times:
                jobs.append(Job(binary, [test], times))
            else:
                short.append(test)
        if alone:
            jobs.append(Job(binary, alone, times, alone=True))
        jobs += [Job(binary, short[i:i + CHUNK], times) for i in range(0, len(short), CHUNK)]
    return jobs


def assign(jobs, count):
    """The jobs of each shard: the same on every machine."""
    load, shards = [0.0] * count, [[] for _ in range(count)]
    for job in sorted(jobs, key=lambda j: (-j.load, j.ident)):
        least = min(range(count), key=lambda i: (load[i], i))
        shards[least].append(job)
        load[least] += job.load
    return shards


def order(jobs):
    return sorted(jobs, key=lambda j: (not j.alone, -j.wall, j.ident))


def may_start(job, running):
    if not running:
        return True
    if job.alone or running[0].alone:
        return False
    return sum(j.cores for j in running) <= CORES - 0.5


def available_mb():
    return int(re.search(r"^MemAvailable:\s+(\d+)", Path("/proc/meminfo").read_text(), re.M)[1]) // 1024


class Process:
    def __init__(self, job, root):
        self.job, self.hung = job, False
        self.tmp = tempfile.mkdtemp(prefix="ci-")  # its own: no other process meets its fixed names
        self.out = tempfile.TemporaryFile()  # a file: a child that is left over cannot hold it open
        env = dict(os.environ, CARGO_MANIFEST_DIR=str(root / job.binary["package"]),
                   CARGO_PKG_NAME=Path(job.binary["package"]).name, INSTA_WORKSPACE_ROOT=str(root),
                   RUSTC_BOOTSTRAP="1",  # libtest reports a test's time only with this
                   TMPDIR=self.tmp)
        self.start = time.monotonic()
        self.proc = subprocess.Popen([root / job.binary["exe"], "-Zunstable-options", "--report-time",
                                      "--show-output", "--exact", *job.tests],
                                     cwd=root / job.binary["package"], env=env, stdin=subprocess.DEVNULL,
                                     stdout=self.out, stderr=subprocess.STDOUT, start_new_session=True)

    def seconds(self):
        return time.monotonic() - self.start

    def ended(self):
        if not self.hung and self.seconds() > LIMIT:
            self.hung = True
            self.kill()
        pid, status, usage = os.wait4(self.proc.pid, os.WNOHANG)
        if not pid:
            return False
        self.wall = self.seconds()
        self.kill()  # whatever it left behind
        self.code = self.proc.returncode = os.waitstatus_to_exitcode(status)
        self.cpu, self.mb = usage.ru_utime + usage.ru_stime, usage.ru_maxrss / 1024
        self.out.seek(0)
        self.output = self.out.read().decode(errors="replace")
        self.out.close()
        shutil.rmtree(self.tmp, ignore_errors=True)
        self.judge()
        return True

    def kill(self):
        try:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    def judge(self):
        """`failures`: what is wrong with this process, a line each."""
        tests = TEST.findall(self.output)
        self.seconds_of = {name: float(seconds) for name, _, seconds in tests}
        result = RESULT.findall(self.output)
        self.counts = tuple(map(int, result[-1])) if result else (0, 0, 0)
        name = self.job.binary["name"]
        self.failures = [f"{name} {test}" for test, verdict, _ in tests if verdict == "FAILED"]
        if self.hung:
            how = f"killed after {LIMIT:.0f} s"
        elif self.code < 0:
            how = f"killed by {signal.Signals(-self.code).name}"
        else:
            how = f"exit {self.code}"
        if sum(self.counts) != len(self.job.tests):
            silent = sorted(set(self.job.tests) - set(self.seconds_of) - set(IGNORED.findall(self.output)))
            shown = ", ".join(silent[:8]) + (f" and {len(silent) - 8} more" if len(silent) > 8 else "")
            self.failures.append(f"{name} ({how}): no result of {shown or 'the process'}")
        elif self.code != 0 and not self.failures:
            self.failures.append(f"{name} ({how}) though no test failed")


def run(index, count):
    root = Path.cwd()
    Path("target/tmp").mkdir(exist_ok=True)  # CARGO_TARGET_TMPDIR, which cargo creates
    manifest = json.loads(MANIFEST.read_text())
    find_libraries(root)
    times = json.loads(TIMES.read_text()) if TIMES.exists() else {}
    shards = assign(split(manifest, times), count)
    total = sum(len(binary["tests"]) for binary in manifest)
    if sorted((*j.ident[:2], t) for s in shards for j in s for t in j.tests) != sorted(
            (b["name"], b["exe"], t) for b in manifest for t in b["tests"]):
        sys.exit("the shards do not hold every test exactly once")
    print(f"suite: {total} tests; expected minutes per shard, with every core busy: "
          f"{[round(max(sum(j.load for j in s) / CORES, max((j.wall for j in s), default=0)) / 60, 1) for s in shards]}")
    model = re.search(r"^model name\s*: (.+)$", Path("/proc/cpuinfo").read_text(), re.M)
    print(f"{os.cpu_count()} cores, {model[1] if model else 'unknown'}", flush=True)
    queue, running, done = order(shards[index]), [], []
    start = said = time.monotonic()
    try:
        while queue or running:
            while queue and may_start(queue[0], [p.job for p in running]) and (
                    not running or available_mb() >= FREE_MB):
                running.append(Process(queue.pop(0), root))
            time.sleep(0.02)
            for p in [p for p in running if p.ended()]:
                running.remove(p)
                done.append(p)
                report(p)
            if time.monotonic() - said > 300:
                said = time.monotonic()
                print("running: " + "; ".join(f"{p.job.name} ({p.seconds():.0f} s)" for p in running), flush=True)
    finally:  # interrupted: each has a session of its own, so no signal reaches it
        for p in running:
            p.kill()
    wall = time.monotonic() - start
    failed = [p for p in done if p.failures]
    for p in failed:
        print(f"\n===== FAILED: {p.job.name}\n{p.output}")
        for f in p.failures:
            print(f"::error title=Test failed::{f}")
    summarise(index, count, total, wall, done, root)
    sys.exit(1 if failed or not done else 0)


def report(p):
    """The output of one process as a block of its own, folded in GitHub's log view."""
    print(f"::group::{'FAILED' if p.failures else 'ok'} {p.wall:.1f} s, {p.cpu / max(p.wall, 0.01):.1f} cores, "
          f"{p.mb:.0f} MB: {p.job.name}")
    print(p.output)
    whole = sum(p.seconds_of.values())
    for test, seconds in p.seconds_of.items():
        if seconds >= LONG:
            print(f"TIME {seconds:.1f} {p.cpu * seconds / whole:.1f} {p.job.binary['name']} {test}")
    print("::endgroup::", flush=True)


def summarise(index, count, total, wall, done, root):
    passed, failed, ignored = (sum(p.counts[k] for p in done) for k in range(3))
    cpu = sum(p.cpu for p in done)
    out = [f"### Shard {index} of {count}", "",
           f"{passed} passed, {failed} failed, {ignored} ignored; suite has {total} tests. "
           f"Wall {wall / 60:.1f} min, CPU {cpu / 60:.1f} min ({cpu / max(wall, 0.01):.1f} of {CORES} cores busy), "
           f"largest process {max((p.mb for p in done), default=0):.0f} MB.", ""]
    out += [f"- FAILED {f}" for p in done for f in p.failures]
    out += ["", "| wall s | CPU s | cores | MB | what |", "|--:|--:|--:|--:|---|"]
    out += [f"| {p.wall:.0f} | {p.cpu:.0f} | {p.cpu / max(p.wall, 0.01):.1f} | {p.mb:.0f} | {p.job.name} |"
            for p in sorted(done, key=lambda p: -p.wall)[:15]]
    cases = [(float(t), c.replace(f"{root}/", "")) for p in done for t, c in CASE.findall(p.output)]
    if cases:
        out += ["", "Slowest designs:", ""] + [f"- {t:.0f} s {c}" for t, c in sorted(cases, reverse=True)[:8]]
    print("\n".join(out))
    if summary := os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(summary, "a") as f:
            f.write("\n".join(out) + "\n")


def times(logs):
    found = {}
    for log in logs:
        for wall, cpu, label in TIME.findall(Path(log).read_text()):
            found[label] = max((round(float(wall)), round(float(cpu))), found.get(label, (0, 0)))
    if not found:
        sys.exit("no TIME lines in the logs")
    rows = [f" {json.dumps(label)}: [{wall}, {cpu}]" for label, (wall, cpu) in sorted(found.items())]
    TIMES.write_text("{\n" + ",\n".join(rows) + "\n}\n")
    print(f"{len(found)} tests, wall {sum(w for w, _ in found.values()) / 60:.0f} min, "
          f"CPU {sum(c for _, c in found.values()) / 60:.0f} min")


if __name__ == "__main__":
    args = sys.argv[1:]
    if len(args) == 3 and args[0] == "pack":
        pack(args[1], args[2])
    elif len(args) == 3 and args[0] == "run":
        run(int(args[1]), int(args[2]))
    elif len(args) > 1 and args[0] == "times":
        times(args[1:])
    else:
        sys.exit(__doc__)
