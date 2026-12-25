#!/usr/bin/env python3
"""test_all.py [crate ...] [-- arguments of the test programs]: builds the tests, then runs the programs side by side,
and after them the bench (bench/run.py). "bench" among the crates asks for the bench only.

`cargo test` runs one program after the other. With OCCT_GOLDENS set, `-- --include-ignored` compares everything."""
import concurrent.futures as cf, os, pathlib, re, subprocess, sys, time

here = pathlib.Path(__file__).resolve().parent
args = sys.argv[1:]
crates, rest = (args[:args.index("--")], args[args.index("--") + 1:]) if "--" in args else (args, [])
with_bench = not crates or "bench" in crates
if crates == ["bench"]:
    sys.exit(subprocess.run([sys.executable, here / "bench" / "run.py"]).returncode)
crates = [c for c in crates if c != "bench"]
build = subprocess.run(["cargo", "test", "--release", "--no-run", *(x for c in crates for x in ("-p", c))],
                       cwd=here, stderr=subprocess.PIPE, text=True)
if build.returncode:
    sys.exit(build.stderr)
programs = [here / m for m in re.findall(r"Executable .*\((\S+)\)", build.stderr)]


def crate_of(program):
    return next(p for p in program.parts if p.startswith("occt-") and (here / p).is_dir())


def run(program):
    start = time.time()
    try:
        r = subprocess.run([str(program), *rest], cwd=here / crate_of(program), stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, text=True, errors="replace", timeout=1800)
        return time.time() - start, r.returncode, program, r.stdout
    except subprocess.TimeoutExpired as e:
        return time.time() - start, "hangs", program, (e.stdout or b"").decode(errors="replace")


with cf.ThreadPoolExecutor(max(2, (os.cpu_count() or 4) // 2)) as pool:
    results = sorted(pool.map(run, programs), key=lambda r: -r[0])
passed = failed = ignored = 0
for seconds, code, program, out in results:
    for ok, bad, skipped in re.findall(r"^test result: \w+\. (\d+) passed; (\d+) failed; (\d+) ignored", out, re.M):
        passed, failed, ignored = passed + int(ok), failed + int(bad), ignored + int(skipped)
    if code:
        print(f"\n===== {crate_of(program)} {program.name}: {code}\n{out[-6000:]}")
bad = [r for r in results if r[1]]
print(f"{len(programs)} programs, {len(bad)} not ok; {passed} tests passed, {failed} failed, {ignored} ignored")
print("slowest:", ", ".join(f"{crate_of(p)}/{p.name.rsplit('-', 1)[0]} {s:.0f} s" for s, _, p, _ in results[:5]))
sys.stdout.flush()
worse = with_bench and subprocess.run([sys.executable, here / "bench" / "run.py"]).returncode
sys.exit(1 if bad or worse or not programs else 0)
