"""Solver for the 64-Maze Blitz batch format."""

import os


def shortest_path(grid, width, start, exit_):
    """BFS over flat indices on a wall-padded grid; wall byte 35 marks visited."""
    grid[start] = 35
    queue = [start]
    head = 0
    append = queue.append
    up = -width
    down = width
    distance = 0
    remaining = 1

    while True:
        while remaining:
            index = queue[head]
            head += 1
            remaining -= 1
            if index == exit_:
                return distance

            neighbor = index + up
            if grid[neighbor] != 35:
                grid[neighbor] = 35
                append(neighbor)

            neighbor = index + down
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
        remaining = len(queue) - head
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
        padded_width = width + 2
        grid = bytearray(b"#" * (padded_width * (rows + 2)))

        offset = padded_width + 1
        end = position + rows
        while position < end:
            grid[offset : offset + width] = tokens[position]
            offset += padded_width
            position += 1

        start = grid.find(83)
        exit_ = grid.find(69)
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
