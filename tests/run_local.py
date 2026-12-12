"""Run the sample batch through the solver using its grading-style paths."""

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
TESTS = ROOT / "tests"


def main():
    with tempfile.TemporaryDirectory() as temporary:
        temporary_path = Path(temporary)
        input_dir = temporary_path / "input"
        output_dir = temporary_path / "output"
        input_dir.mkdir()
        output_dir.mkdir()
        shutil.copyfile(TESTS / "sample.in", input_dir / "sample.in")

        environment = os.environ.copy()
        environment["INPUT_DIR"] = str(input_dir)
        environment["OUTPUT_DIR"] = str(output_dir)
        completed = subprocess.run(
            [sys.executable, str(ROOT / "main.py")], env=environment, check=False
        )
        actual_path = output_dir / "sample.out"
        actual = actual_path.read_text(encoding="ascii") if actual_path.exists() else ""
        expected = (TESTS / "sample.out").read_text(encoding="ascii")

    if completed.returncode == 0 and actual == expected:
        print("PASS")
        return 0
    print("FAIL")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
