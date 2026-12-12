"""Solver for the 64-Maze Blitz batch format."""

import os
from collections import deque


def shortest_path(grid, rows, width, start, exit_):
    """Return the shortest four-neighbor path in one flat, row-major grid."""
    size = rows * width
    grid[start] = 35
    queue = deque((start,))
    append = queue.append
    popleft = queue.popleft
    distance = 0

    while queue:
        for _ in range(len(queue)):
            index = popleft()
            if index == exit_:
                return distance

            neighbor = index - width
            if neighbor >= 0 and grid[neighbor] != 35:
                grid[neighbor] = 35
                append(neighbor)

            neighbor = index + width
            if neighbor < size and grid[neighbor] != 35:
                grid[neighbor] = 35
                append(neighbor)

            column = index % width
            if column:
                neighbor = index - 1
                if grid[neighbor] != 35:
                    grid[neighbor] = 35
                    append(neighbor)

            if column != width - 1:
                neighbor = index + 1
                if grid[neighbor] != 35:
                    grid[neighbor] = 35
                    append(neighbor)

        distance += 1

    return -1


def solve(data):
    lines = data.splitlines()
    count = int(lines[0])
    line_index = 1
    answers = []

    for _ in range(count):
        header = lines[line_index]
        line_index += 1
        separator = header.find(b" ")
        rows = int(header[:separator])
        width = int(header[separator + 1 :])
        grid = bytearray(b"".join(lines[line_index : line_index + rows]))
        line_index += rows
        start = grid.find(b"S")
        exit_ = grid.find(b"E")
        answers.append(str(shortest_path(grid, rows, width, start, exit_)))

    return "\n".join(answers)


def main():
    input_dir = os.environ.get("INPUT_DIR", "/input")
    output_dir = os.environ.get("OUTPUT_DIR", "/output")
    input_name = next(name for name in os.listdir(input_dir) if name.endswith(".in"))
    input_path = os.path.join(input_dir, input_name)
    output_path = os.path.join(output_dir, input_name[:-3] + ".out")

    with open(input_path, "rb") as source:
        result = solve(source.read())
    with open(output_path, "w", encoding="ascii", newline="\n") as target:
        target.write(result + "\n")


if __name__ == "__main__":
    main()
