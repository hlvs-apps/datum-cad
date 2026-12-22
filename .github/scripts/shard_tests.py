#!/usr/bin/env python3
"""Run the workspace's test binaries in shards, on machines that did not build them.

  shard_tests.py pack MESSAGES BUNDLE   MESSAGES = `cargo test --no-run --message-format=json` output;
                                        writes every built executable + the manifest to BUNDLE (tar.zst)
  shard_tests.py run INDEX COUNT        runs shard INDEX (0-based) of COUNT
  shard_tests.py times LOG...           rewrites .github/test-times.json from the shards' job logs

A test goes to the shard with the least work so far, longest test first, by the times in
.github/test-times.json (a test that is not listed is short). A stale or missing time makes the
shards uneven, never incomplete. The tests a shard takes from one binary share one process, as
under `cargo test`. Doc tests are not covered: cargo runs those.
"""
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

MANIFEST = Path("target/ci-tests.json")
TIMES = Path(".github/test-times.json")
UNLISTED = 0.5  # seconds
LISTED_FROM = 5  # seconds
CASE = re.compile(r"^CASE ([\d.]+) s (.+)$", re.M)  # printed by crates/datum-cli/tests/in_parts
RESULT = re.compile(r"^test result: \w+\. (\d+) passed; (\d+) failed; (\d+) ignored", re.M)
TEST = re.compile(r"^test (\S+)(?: - should panic)? \.\.\. (ok|FAILED) <([\d.]+)s>$", re.M)


def pack(messages, bundle):
    root = Path.cwd()
    tests, files = [], {str(MANIFEST)}
    for line in Path(messages).read_text().splitlines():
        if not line.startswith("{"):
            continue
        msg = json.loads(line)
        if msg.get("reason") != "compiler-artifact" or not msg.get("executable"):
            continue
        exe = str(Path(msg["executable"]).relative_to(root))
        files.add(exe)
        if msg["profile"]["test"]:
            package = Path(msg["manifest_path"]).parent
            tests.append({"exe": exe, "package": str(package.relative_to(root)),
                          "name": f"{package.name}/{msg['target']['name']}"})
    if not tests:
        sys.exit("no test executables in the cargo messages")
    tests.sort(key=lambda t: (t["name"], t["exe"]))
    MANIFEST.write_text(json.dumps(tests, indent=1))
    listing = Path("target/ci-files.txt")
    listing.write_text("\n".join(sorted(files)) + "\n")
    subprocess.run(["tar", "--zstd", "-cf", bundle, "-T", str(listing)], check=True)
    raw = sum(os.path.getsize(f) for f in files)
    print(f"{len(tests)} test binaries, {len(files)} files, {raw / 1e9:.2f} GB raw, "
          f"{os.path.getsize(bundle) / 1e9:.2f} GB packed")


def assign(names, times, count):
    """The shard of each (binary index, test) in `names`: the same on every machine."""
    load, shard = [0.0] * count, {}
    for key, label in sorted(names.items(), key=lambda n: (-times.get(n[1], UNLISTED), n[1], n[0])):
        least = min(range(count), key=lambda i: (load[i], i))
        shard[key] = least
        load[least] += times.get(label, UNLISTED)
    return shard, load


def run(index, count):
    root = Path.cwd()
    Path("target/tmp").mkdir(exist_ok=True)  # CARGO_TARGET_TMPDIR, which cargo creates
    manifest = json.loads(MANIFEST.read_text())
    times = json.loads(TIMES.read_text()) if TIMES.exists() else {}
    names = {}
    for b, test in enumerate(manifest):
        test["env"] = dict(os.environ, CARGO_MANIFEST_DIR=str(root / test["package"]),
                           CARGO_PKG_NAME=Path(test["package"]).name, INSTA_WORKSPACE_ROOT=str(root),
                           RUSTC_BOOTSTRAP="1")  # libtest reports a test's time only with this
        listed = subprocess.run([root / test["exe"], "--list", "--format", "terse"],
                                cwd=root / test["package"], env=test["env"],
                                capture_output=True, text=True, check=True).stdout
        for line in listed.splitlines():
            if line.endswith(": test"):
                name = line[: -len(": test")]
                names[b, name] = f"{test['name']} {name}"
    shard, load = assign(names, times, count)
    print(f"suite: {len(names)} tests; expected work per shard, s: {[round(l) for l in load]}")
    rows, bad, missing, cases = [], [], [], []
    for b, test in enumerate(manifest):
        mine = sorted(name for (i, name), s in shard.items() if i == b and s == index)
        if not mine:
            continue
        print(f"\n===== {test['name']}: {len(mine)} tests", flush=True)
        usage = root / "target/ci-usage.txt"
        start = time.monotonic()
        proc = subprocess.run(["/usr/bin/time", "-o", usage, "-f", "%U %S %M", root / test["exe"],
                               "-Zunstable-options", "--report-time", "--show-output", "--exact", *mine],
                              cwd=root / test["package"], env=test["env"], stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, errors="replace")
        wall = time.monotonic() - start
        print(proc.stdout, flush=True)
        for name, _, seconds in TEST.findall(proc.stdout):
            if float(seconds) >= LISTED_FROM:
                print(f"TIME {seconds} {test['name']} {name}")
        user, system, rss = usage.read_text().splitlines()[-1].split()
        cases += [(float(t), c.replace(f"{root}/", "")) for t, c in CASE.findall(proc.stdout)]
        result = RESULT.findall(proc.stdout)
        passed, failed, ignored = map(int, result[-1]) if result else (0, 0, 0)
        rows.append((wall, float(user) + float(system), int(rss) / 1024, passed, failed, ignored, test["name"]))
        if passed + failed + ignored != len(mine):
            missing.append(f"{test['name']}: {len(mine)} tests asked, {passed + failed + ignored} reported")
        if proc.returncode != 0:
            failures = [name for name, result, _ in TEST.findall(proc.stdout) if result == "FAILED"]
            bad.append(f"{test['name']} (exit {proc.returncode}): {', '.join(failures) or 'no test named'}")
    rows.sort(reverse=True)
    total = [sum(r[k] for r in rows) for k in range(6)]
    out = [f"### Shard {index + 1} of {count}", "",
           f"{total[3]} passed, {total[4]} failed, {total[5]} ignored; suite has {len(names)} tests. "
           f"Wall {total[0] / 60:.1f} min, CPU {total[1] / 60:.1f} min, "
           f"largest process {max((r[2] for r in rows), default=0):.0f} MB.", ""]
    out += [f"- FAILED {b}" for b in bad] + [f"- INCOMPLETE {m}" for m in missing]
    out += ["", "| wall s | CPU s | MB | tests | binary |", "|--:|--:|--:|--:|---|"]
    out += [f"| {r[0]:.0f} | {r[1]:.0f} | {r[2]:.0f} | {r[3] + r[4]} | {r[6]} |" for r in rows[:15]]
    if cases:
        out += ["", "Slowest designs:", ""] + [f"- {t:.0f} s {c}" for t, c in sorted(cases, reverse=True)[:8]]
    print("\n".join(out))
    if summary := os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(summary, "a") as f:
            f.write("\n".join(out) + "\n")
    sys.exit(1 if bad or missing or not rows else 0)


def times(logs):
    found = {}
    for log in logs:
        for seconds, label in re.findall(r"^(?:\S+Z )?TIME ([\d.]+) (\S+ \S+)$", Path(log).read_text(), re.M):
            found[label] = max(round(float(seconds)), found.get(label, 0))
    if not found:
        sys.exit("no TIME lines in the logs")
    TIMES.write_text(json.dumps(found, indent=1, sort_keys=True) + "\n")
    print(f"{len(found)} tests, {sum(found.values()) / 60:.0f} min")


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
