"""Solver for the 64-Maze Blitz batch format."""

import os
from array import array


def shortest_path(grid, width, start, exit_):
    """Bidirectional BFS over flat indices on a wall-padded grid.

    Two distance arrays hold the forward (from S) and backward (from E)
    distances; -1 means unvisited. The smaller frontier is expanded one
    full level at a time, and a crossing records the total path length.
    """
    if start == exit_:
        return 0

    size = len(grid)
    forward = array("i", [-1]) * size
    backward = array("i", [-1]) * size
    forward[start] = 0
    backward[exit_] = 0
    front = [start]
    back = [exit_]
    depth_front = 0
    depth_back = 0
    best = -1

    while front and back:
        if best >= 0 and depth_front + depth_back >= best:
            break

        if len(front) <= len(back):
            next_depth = depth_front + 1
            nxt = []
            push = nxt.append
            for index in front:
                neighbor = index - width
                if forward[neighbor] < 0 and grid[neighbor] != 35:
                    other = backward[neighbor]
                    if other >= 0:
                        candidate = next_depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                    else:
                        forward[neighbor] = next_depth
                        push(neighbor)

                neighbor = index + width
                if forward[neighbor] < 0 and grid[neighbor] != 35:
                    other = backward[neighbor]
                    if other >= 0:
                        candidate = next_depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                    else:
                        forward[neighbor] = next_depth
                        push(neighbor)

                neighbor = index - 1
                if forward[neighbor] < 0 and grid[neighbor] != 35:
                    other = backward[neighbor]
                    if other >= 0:
                        candidate = next_depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                    else:
                        forward[neighbor] = next_depth
                        push(neighbor)

                neighbor = index + 1
                if forward[neighbor] < 0 and grid[neighbor] != 35:
                    other = backward[neighbor]
                    if other >= 0:
                        candidate = next_depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                    else:
                        forward[neighbor] = next_depth
                        push(neighbor)

            depth_front = next_depth
            front = nxt
        else:
            next_depth = depth_back + 1
            nxt = []
            push = nxt.append
            for index in back:
                neighbor = index - width
                if backward[neighbor] < 0 and grid[neighbor] != 35:
                    other = forward[neighbor]
                    if other >= 0:
                        candidate = next_depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                    else:
                        backward[neighbor] = next_depth
                        push(neighbor)

                neighbor = index + width
                if backward[neighbor] < 0 and grid[neighbor] != 35:
                    other = forward[neighbor]
                    if other >= 0:
                        candidate = next_depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                    else:
                        backward[neighbor] = next_depth
                        push(neighbor)

                neighbor = index - 1
                if backward[neighbor] < 0 and grid[neighbor] != 35:
                    other = forward[neighbor]
                    if other >= 0:
                        candidate = next_depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                    else:
                        backward[neighbor] = next_depth
                        push(neighbor)

                neighbor = index + 1
                if backward[neighbor] < 0 and grid[neighbor] != 35:
                    other = forward[neighbor]
                    if other >= 0:
                        candidate = next_depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                    else:
                        backward[neighbor] = next_depth
                        push(neighbor)

            depth_back = next_depth
            back = nxt

    return best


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
