"""Run the sample batch through the solver using its grading-style paths."""

import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
TESTS = ROOT / "tests"


def run_with(input_dir, output_dir):
    environment = os.environ.copy()
    environment["INPUT_DIR"] = str(input_dir)
    environment["OUTPUT_DIR"] = str(output_dir)
    return subprocess.run(
        [sys.executable, str(ROOT / "main.py")], env=environment, check=False
    )


def check_sample():
    with tempfile.TemporaryDirectory() as temporary:
        temporary_path = Path(temporary)
        input_dir = temporary_path / "input"
        output_dir = temporary_path / "output"
        input_dir.mkdir()
        output_dir.mkdir()
        shutil.copyfile(TESTS / "sample.in", input_dir / "sample.in")

        completed = run_with(input_dir, output_dir)
        actual_path = output_dir / "sample.out"
        actual = actual_path.read_text(encoding="ascii") if actual_path.exists() else ""
        expected = (TESTS / "sample.out").read_text(encoding="ascii")

    return completed.returncode == 0 and actual == expected


def bench(runs=5):
    with tempfile.TemporaryDirectory() as temporary:
        temporary_path = Path(temporary)
        input_dir = temporary_path / "input"
        output_dir = temporary_path / "output"
        input_dir.mkdir()
        output_dir.mkdir()
        shutil.copyfile(TESTS / "stress.in", input_dir / "stress.in")

        timings = []
        for _ in range(runs):
            started = time.perf_counter()
            completed = run_with(input_dir, output_dir)
            timings.append(time.perf_counter() - started)
            if completed.returncode != 0:
                print("BENCH FAIL")
                return 1

        produced = output_dir / "stress.out"
        lines = produced.read_text(encoding="ascii").count("\n")
        print(f"stress: {lines} answers")
        print("runs: " + ", ".join(f"{value:.3f}s" for value in timings))
        print(f"best {min(timings):.3f}s  median {sorted(timings)[len(timings) // 2]:.3f}s")
        return 0


def main():
    if not check_sample():
        print("FAIL")
        return 1
    print("PASS")
    if "bench" in sys.argv[1:]:
        return bench()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
