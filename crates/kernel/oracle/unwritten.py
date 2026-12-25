"""unwritten.py <oracle program> <file> [arguments]: writes the program's answers to the file. The program runs twice on
memory filled in different ways: a number that differs was never written by OCCT and becomes "u"; a case whose answer
has another shape or that crashes once is "uninitialised" or "crash"."""
import os, re, subprocess, sys

program, target, args = sys.argv[1], sys.argv[2], sys.argv[3:]


def run(fill):
    env = dict(os.environ, MALLOC_PERTURB_=fill, GLIBC_TUNABLES="glibc.malloc.tcache_count=0")
    return subprocess.run([program, *args], capture_output=True, text=True, env=env).stdout.split("\n")


zeros, ones = run("255"), run("170")
assert len(zeros) == len(ones), (len(zeros), len(ones))
marked = 0
with open(target, "w") as f:
    for a, b in zip(zeros, ones):
        if a != b:
            marked += 1
            if '"crash"' in b and '"crash"' not in a:
                a = b
            elif '"crash"' not in a:
                x, y = (re.split(r"([,\[\]])", s) for s in (a, b))
                same = len(x) == len(y)
                a = "".join(p if p == q else '"u"' for p, q in zip(x, y)) if same else re.sub(r'"(r":.*\]|e":.*")', '"e":"uninitialised"', a)
        f.write(a + "\n")
print(len(zeros) - 3, "cases,", marked, "with unwritten memory")
