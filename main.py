"""Solver for the 64-Maze Blitz batch format."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

try:
    from fast import solve as _fast_solve
except Exception:
    _fast_solve = None


def _base_grid(grid):
    """Build a distance skeleton: open cells -1, walls -2 (fallback only)."""
    from array import array

    try:
        typecode = "h" if array("h").itemsize == 2 else "i"
    except (ValueError, OverflowError):
        typecode = "i"
    itemsize = array(typecode).itemsize
    table = bytearray([255]) * 256
    table[35] = 254
    table = bytes(table)

    size = len(grid)
    tagged = grid.translate(table)
    buffer = bytearray(size * itemsize)
    buffer[0::itemsize] = tagged
    for index in range(1, itemsize):
        buffer[index::itemsize] = b"\xff" * size
    base = array(typecode)
    base.frombytes(buffer)
    return base.tolist()



"""Solver: unidirectional bitboard BFS with a list fallback."""

import os


_BIT_TABLE = bytearray(b"1" * 256)
_BIT_TABLE[35] = 48
_BIT_TABLE = bytes(_BIT_TABLE)


def monotone(grid, width, start, exit_):
    """A Manhattan-length path is optimal; find one with a capped monotone DFS."""
    if start == exit_:
        return 0
    sr, sc = divmod(start, width)
    er, ec = divmod(exit_, width)
    dr = (er > sr) - (er < sr)
    dc = (ec > sc) - (ec < sc)
    if dr == 0 and dc == 0:
        return None
    man = abs(er - sr) + abs(ec - sc)
    seen = bytearray(len(grid))
    seen[start] = 1
    stack = [start]
    steps = 0
    while stack:
        index = stack.pop()
        if index == exit_:
            return man
        row, col = divmod(index, width)
        if dr and row != er:
            nxt = index + dr * width
            if grid[nxt] != 35 and not seen[nxt]:
                seen[nxt] = 1
                stack.append(nxt)
        if dc and col != ec:
            nxt = index + dc
            if grid[nxt] != 35 and not seen[nxt]:
                seen[nxt] = 1
                stack.append(nxt)
        steps += 1
        if steps > 320:
            return None
    return None


def bit_shortest(grid, width, start, exit_, limit):
    """One frontier, one big integer; exact distance by layer count."""
    if start == exit_:
        return 0
    size = len(grid)
    open_mask = int(grid.translate(_BIT_TABLE), 2)
    shift = size - 1
    exit_bit = 1 << (shift - exit_)
    front = 1 << (shift - start)
    seen = front
    avail = open_mask ^ front
    depth = 0
    wide = width + width
    while front:
        if front & exit_bit:
            return depth
        horizontal = (front | (front << 2)) >> 1
        vertical = (front | (front << wide)) >> width
        front = (horizontal | vertical) & avail
        avail ^= front
        depth += 1
        if front & exit_bit:
            return depth
        if depth >= limit:
            return None
        horizontal = (front | (front << 2)) >> 1
        vertical = (front | (front << wide)) >> width
        front = (horizontal | vertical) & avail
        avail ^= front
        depth += 1
        if depth > limit:
            return None
    return -1


def list_shortest(grid, width, start, exit_):
    """Bidirectional BFS over flat indices on a wall-padded grid.

    The distance skeleton marks open cells with -1 and walls with -2, so no
    separate wall lookup is needed. Two signed 16-bit arrays hold the forward
    and backward distances. The smaller frontier is expanded one full level at
    a time and any crossing records the total path length.
    """
    if start == exit_:
        return 0

    base = _base_grid(grid)
    forward = base.copy()
    backward = base.copy()
    forward[start] = 0
    backward[exit_] = 0
    front = [start]
    back = [exit_]
    depth_front = 0
    depth_back = 0
    best = -1

    f = forward
    b = backward
    step = width

    while front and back:
        if best >= 0 and depth_front + depth_back >= best:
            break

        if len(front) <= len(back):
            depth = depth_front + 1
            nxt = []
            push = nxt.append
            for index in front:
                neighbor = index - step
                value = f[neighbor]
                if value == -1:
                    other = b[neighbor]
                    if other >= 0:
                        candidate = depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                        f[neighbor] = depth
                    else:
                        f[neighbor] = depth
                        push(neighbor)

                neighbor = index + step
                value = f[neighbor]
                if value == -1:
                    other = b[neighbor]
                    if other >= 0:
                        candidate = depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                        f[neighbor] = depth
                    else:
                        f[neighbor] = depth
                        push(neighbor)

                neighbor = index - 1
                value = f[neighbor]
                if value == -1:
                    other = b[neighbor]
                    if other >= 0:
                        candidate = depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                        f[neighbor] = depth
                    else:
                        f[neighbor] = depth
                        push(neighbor)

                neighbor = index + 1
                value = f[neighbor]
                if value == -1:
                    other = b[neighbor]
                    if other >= 0:
                        candidate = depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                        f[neighbor] = depth
                    else:
                        f[neighbor] = depth
                        push(neighbor)

            depth_front = depth
            front = nxt
        else:
            depth = depth_back + 1
            nxt = []
            push = nxt.append
            for index in back:
                neighbor = index - step
                value = b[neighbor]
                if value == -1:
                    other = f[neighbor]
                    if other >= 0:
                        candidate = depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                        b[neighbor] = depth
                    else:
                        b[neighbor] = depth
                        push(neighbor)

                neighbor = index + step
                value = b[neighbor]
                if value == -1:
                    other = f[neighbor]
                    if other >= 0:
                        candidate = depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                        b[neighbor] = depth
                    else:
                        b[neighbor] = depth
                        push(neighbor)

                neighbor = index - 1
                value = b[neighbor]
                if value == -1:
                    other = f[neighbor]
                    if other >= 0:
                        candidate = depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                        b[neighbor] = depth
                    else:
                        b[neighbor] = depth
                        push(neighbor)

                neighbor = index + 1
                value = b[neighbor]
                if value == -1:
                    other = f[neighbor]
                    if other >= 0:
                        candidate = depth + other
                        if best < 0 or candidate < best:
                            best = candidate
                        b[neighbor] = depth
                    else:
                        b[neighbor] = depth
                        push(neighbor)

            depth_back = depth
            back = nxt

    return best




def solve(data):
    if _fast_solve is not None:
        try:
            return _fast_solve(data)
        except Exception:
            pass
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
        rows = len(grid) // padded_width - 2
        cols = padded_width - 2
        limit = rows + cols + 80
        answer = None
        if grid.count(35) * 5 <= len(grid):
            answer = monotone(grid, padded_width, start, exit_)
        if answer is None and start != exit_:
            answer = bit_shortest(grid, padded_width, start, exit_, limit)
        if answer is None:
            answer = list_shortest(grid, padded_width, start, exit_)
        answers.append(str(answer))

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
