#!/usr/bin/env python3
"""test_all.py [crate ...] [-- arguments of the test programs]: builds the tests, then runs the programs side by side,
and after them the bench (bench/run.py) and the comparison of the bytes of a handful of cases across processes and
thread counts (bench/determinism.py). "bench" among the crates asks for the bench only.

`cargo test` runs one program after the other. With OCCT_GOLDENS set, `-- --include-ignored` compares everything. Tests
that are ignored for a reason of their own, not for what they need, are run then too: what fails among them is known."""
import concurrent.futures as cf, os, pathlib, re, subprocess, sys, time

here = pathlib.Path(__file__).resolve().parent
args = sys.argv[1:]
crates, rest = (args[:args.index("--")], args[args.index("--") + 1:]) if "--" in args else (args, [])
with_bench = not crates or "bench" in crates


def bench():
    """The bench, then the same bytes on every run. Not 0 when either fails."""
    return sum(subprocess.run([sys.executable, here / "bench" / script]).returncode != 0
               for script in ("run.py", "determinism.py"))


if crates == ["bench"]:
    sys.exit(bench())
crates = [c for c in crates if c != "bench"]
build = subprocess.run(["cargo", "test", "--release", "--no-run", *(x for c in crates for x in ("-p", c))],
                       cwd=here, stderr=subprocess.PIPE, text=True)
if build.returncode:
    sys.exit(build.stderr)
programs = [here / m for m in re.findall(r"Executable .*\((\S+)\)", build.stderr)]


def crate_of(program):
    return next(p for p in program.parts if p.startswith("occt-") and (here / p).is_dir())


running = {}  # program: when it started


def run(program):
    start = running[program] = time.time()
    try:
        r = subprocess.run([str(program), *rest], cwd=here / crate_of(program), stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, text=True, errors="replace", timeout=7200 if rest else 1800)
        return time.time() - start, r.returncode, program, r.stdout
    except subprocess.TimeoutExpired as e:
        return time.time() - start, "hangs", program, (e.stdout or b"").decode(errors="replace")
    finally:
        del running[program]


def name(program):
    return f"{crate_of(program)}/{program.name.rsplit('-', 1)[0]}"


def known_faults():
    """The ignored tests that are known to fail: (crate, function) -> the reason that the test gives. A test that needs a
    variable of the environment fails where that is not set."""
    ignored = re.compile(r'#\[ignore = "([^"]*)"\]\s*(?:#\[[^\n]*\]\s*)*fn (\w+)')
    has_all = lambda reason: reason.startswith("needs ") and reason.removeprefix("needs ") in os.environ
    return {(source.relative_to(here).parts[0], function): reason for source in here.glob("occt-*/**/*.rs")
            for reason, function in ignored.findall(source.read_text()) if not has_all(reason)}


def failures(program, out):
    """The tests that a program names at its end: (crate, function)."""
    named = out.rpartition("\nfailures:\n")[2] if "test result: FAILED" in out else ""
    return [(crate_of(program), test.split("::")[-1]) for test in re.findall(r"^    (\S+)$", named, re.M)]


known, failed_as_known = known_faults(), []
results = []
with cf.ThreadPoolExecutor(max(2, (os.cpu_count() or 4) // 2)) as pool:
    waiting = {pool.submit(run, p) for p in programs}
    while waiting:
        done, waiting = cf.wait(waiting, timeout=60, return_when=cf.FIRST_COMPLETED)
        for seconds, code, program, out in (f.result() for f in done):
            tests = failures(program, out)
            new = [test for test in tests if test not in known]
            failed_as_known += [test for test in tests if test in known]
            if tests and not new:
                code = 0
            results.append((seconds, code, program, out))
            if code:
                print(f"NOT OK: {name(program)}: {', '.join(test for _, test in new) or code}", flush=True)
        if not done:  # nothing ended for a minute: say what it waits for
            slow = ", ".join(f"{name(p)} {time.time() - t:.0f} s" for p, t in sorted(running.items(), key=lambda x: x[1]))
            print(f"{len(waiting)} left, running: {slow}", flush=True)
results.sort(key=lambda r: -r[0])
passed = failed = ignored = 0
for seconds, code, program, out in results:
    for ok, bad, skipped in re.findall(r"^test result: \w+\. (\d+) passed; (\d+) failed; (\d+) ignored", out, re.M):
        passed, failed, ignored = passed + int(ok), failed + int(bad), ignored + int(skipped)
    if code:
        print(f"\n===== {name(program)}: {code}\n{out[-6000:]}")
bad = [r for r in results if r[1]]
for crate, test in failed_as_known:
    print(f"known to fail: {crate} {test}: {known[crate, test]}")
print(f"{len(programs)} programs, {len(bad)} not ok; {passed} tests passed, {failed} failed, {ignored} ignored")
print("slowest:", ", ".join(f"{name(p)} {s:.0f} s" for s, _, p, _ in results[:5]))
sys.stdout.flush()
worse = with_bench and bench()
sys.exit(1 if bad or worse or not programs else 0)
