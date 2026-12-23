"""The shard runner never loses a test and never takes a broken process for a green one.

  python3 -B .github/scripts/test_shard_tests.py
"""
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import shard_tests as s  # noqa: E402

LINE = "test {} ... {} <0.010s>"
RESULT = "test result: ok. {} passed; {} failed; {} ignored; 0 measured"


class Runner(unittest.TestCase):
    def finished(self, script, tests=("a", "b")):
        """The process of a test binary that is this shell script."""
        with tempfile.TemporaryDirectory() as dir:
            exe = Path(dir) / "exe"
            exe.write_text("#!/bin/sh\n" + script)
            exe.chmod(0o755)
            binary = {"name": "crate/binary", "exe": "exe", "package": "."}
            process = s.Process(s.Job(binary, list(tests), {}), Path(dir))
            while not process.ended():
                time.sleep(0.01)
            return process

    def echo(self, *lines, end=""):
        return "".join(f"echo '{line}'\n" for line in lines) + end

    def test_a_green_process_has_no_failure(self):
        ok = self.echo(LINE.format("a", "ok"), LINE.format("b", "ok"), RESULT.format(2, 0, 0))
        self.assertEqual(self.finished(ok).failures, [])
        ignored = self.echo(LINE.format("a", "ok"), "test b ... ignored", RESULT.format(1, 0, 1))
        self.assertEqual(self.finished(ignored).failures, [])

    def test_every_way_to_break_is_a_failure_that_names_the_test(self):
        a = LINE.format("a", "ok")
        for script, named in {
            self.echo(a, LINE.format("b", "FAILED"), RESULT.format(1, 1, 0), end="exit 101"): "binary b",
            self.echo(a, end="kill -SEGV $$"): "SIGSEGV): no result of b",
            self.echo(a, end="exit 0"): "exit 0): no result of b",
            self.echo(a, RESULT.format(1, 0, 0)): "exit 0): no result of b",
            self.echo(a, LINE.format("b", "ok"), RESULT.format(2, 0, 0), end="exit 3"): "exit 3) though",
        }.items():
            failures = self.finished(script).failures
            self.assertEqual(len(failures), 1, script)
            self.assertIn(named, failures[0])

    def test_a_hanging_process_is_killed(self):
        limit, s.LIMIT = s.LIMIT, 0.3
        try:
            failures = self.finished(self.echo(LINE.format("a", "ok"), end="sleep 60")).failures
        finally:
            s.LIMIT = limit
        self.assertIn("killed after 0 s): no result of b", failures[0])

    def test_every_test_is_in_one_shard_whatever_the_times_say(self):
        alone, test = next(label for label in s.ALONE if " " in label).split()
        manifest = [{"name": f"c/{n}", "exe": f"e{n}", "tests": [f"t{i}" for i in range(97 * n)]}
                    for n in range(1, 5)] + [{"name": alone, "exe": "e", "tests": [test, "other"]}]
        everything = sorted((b["exe"], t) for b in manifest for t in b["tests"])
        listed = {f"c/2 t{i}": [i, 3 * i] for i in range(50)}
        for times in ({}, listed, {"gone/binary t": [9, 9]}):
            for count in (1, 3, 10):
                shards = s.assign(s.split(manifest, times), count)
                held = sorted((j.binary["exe"], t) for jobs in shards for j in jobs for t in j.tests)
                self.assertEqual(held, everything)
                self.assertEqual([j.tests for jobs in shards for j in jobs if j.alone], [[test]])


if __name__ == "__main__":
    unittest.main()
