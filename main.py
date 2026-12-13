"""Solver for the 64-Maze Blitz batch format."""

import os
from collections import deque


def shortest_path(grid, width, start, exit_):
    """BFS over flat integer indices on a wall-padded grid; 35 marks visited."""
    grid[start] = 35
    queue = deque((start,))
    append = queue.append
    popleft = queue.popleft
    distance = 0
    remaining = 1

    while True:
        while remaining:
            index = popleft()
            remaining -= 1
            if index == exit_:
                return distance

            neighbor = index - width
            if grid[neighbor] != 35:
                grid[neighbor] = 35
                append(neighbor)

            neighbor = index + width
            if grid[neighbor] != 35:
                grid[neighbor] = 35
                append(neighbor)

            neighbor = index - 1
            if grid[neighbor] != 35:
                grid[neighbor] = 35
                append(neighbor)

            neighbor = index + 1
            if grid[neighbor] != 35:
                grid[neighbor] = 35
                append(neighbor)

        distance += 1
        remaining = len(queue)
        if not remaining:
            return -1


def solve(data):
    tokens = data.split()
    count = int(tokens[0])
    position = 1
    answers = []

    for _ in range(count):
        rows = int(tokens[position])
        width = int(tokens[position + 1])
        position += 2
        maze_rows = tokens[position : position + rows]
        position += rows
        padded_width = width + 2
        wall = b"#" * padded_width
        grid = bytearray(
            wall + b"".join(b"#" + row + b"#" for row in maze_rows) + wall
        )
        start = grid.find(b"S")
        exit_ = grid.find(b"E")
        answers.append(str(shortest_path(grid, padded_width, start, exit_)))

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
