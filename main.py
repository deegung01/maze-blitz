"""Solver for the 64-Maze Blitz batch format (bitboard BFS with a list fallback)."""

import os
from array import array

try:
    _TYPECODE = "h" if array("h").itemsize == 2 else "i"
except (ValueError, OverflowError):
    _TYPECODE = "i"

_ITEMSIZE = array(_TYPECODE).itemsize

_TABLE = bytearray([255]) * 256
_TABLE[35] = 254
_TABLE = bytes(_TABLE)

_BIT_TABLE = bytearray(b"1" * 256)
_BIT_TABLE[35] = 48
_BIT_TABLE = bytes(_BIT_TABLE)


def _base_grid(grid):
    """Build a distance skeleton: open cells -1, walls -2."""
    size = len(grid)
    bytes_per = _ITEMSIZE
    tagged = grid.translate(_TABLE)
    buffer = bytearray(size * bytes_per)
    buffer[0::bytes_per] = tagged
    for index in range(1, bytes_per):
        buffer[index::bytes_per] = bytes([255]) * size
    base = array(_TYPECODE)
    base.frombytes(buffer)
    return base.tolist()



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




def bit_shortest(grid, width, start, exit_, limit):
    """Bidirectional BFS over one padded big integer of open cells."""
    if start == exit_:
        return 0

    size = len(grid)
    open_mask = int(grid.translate(_BIT_TABLE), 2)
    shift = size - 1

    forward = 1 << (shift - start)
    backward = 1 << (shift - exit_)
    seen_f = forward
    seen_b = backward
    avail_f = open_mask ^ forward
    avail_b = open_mask ^ backward
    layers_f = [forward]
    layers_b = [backward]
    depth_f = 0
    depth_b = 0
    best = -1

    stall = 0
    while forward and backward:
        if best >= 0 and depth_f + depth_b >= best:
            break
        if depth_f + depth_b > limit or stall >= 24:
            return None

        if forward.bit_count() <= backward.bit_count():
            depth_f += 1
            nxt = ((forward << 1) | (forward >> 1) | (forward << width) | (forward >> width)) & avail_f
            hit = nxt & seen_b
            if hit:
                for d, layer in enumerate(layers_b):
                    if hit & layer:
                        candidate = depth_f + d
                        if best < 0 or candidate < best:
                            best = candidate
                        break
            seen_f |= nxt
            avail_f ^= nxt
            layers_f.append(nxt)
            forward = nxt
            stall = stall + 1 if max(nxt.bit_count(), backward.bit_count()) <= 3 else 0
        else:
            depth_b += 1
            nxt = ((backward << 1) | (backward >> 1) | (backward << width) | (backward >> width)) & avail_b
            hit = nxt & seen_f
            if hit:
                for d, layer in enumerate(layers_f):
                    if hit & layer:
                        candidate = depth_b + d
                        if best < 0 or candidate < best:
                            best = candidate
                        break
            seen_b |= nxt
            avail_b ^= nxt
            layers_b.append(nxt)
            backward = nxt
            stall = stall + 1 if max(nxt.bit_count(), forward.bit_count()) <= 3 else 0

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
        rows = len(grid) // padded_width - 2
        cols = padded_width - 2
        limit = rows + cols + 80
        answer = None
        if start != exit_:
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
