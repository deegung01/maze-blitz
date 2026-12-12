"""Create a deterministic 64-maze batch for local timing."""

from pathlib import Path
from random import Random


MAZES = 64
ROWS = 60
COLUMNS = 60
WALL_RATE = 0.30
RANDOM = Random(64)
OUTPUT = Path(__file__).with_name("stress.in")


def main():
    lines = [str(MAZES)]
    for _ in range(MAZES):
        lines.append(f"{ROWS} {COLUMNS}")
        for row in range(ROWS):
            cells = ["#" if RANDOM.random() < WALL_RATE else "." for _ in range(COLUMNS)]
            if row == 0:
                cells[0] = "S"
            if row == ROWS - 1:
                cells[-1] = "E"
            lines.append("".join(cells))
    OUTPUT.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")


if __name__ == "__main__":
    main()
