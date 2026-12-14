"""Solver for the 64-Maze Blitz batch format.

Layered exact BFS with four speed-ups:

* parity-packed bitboard BFS: even and odd flat indices live in two half-width
  integers; the padded row width is forced odd so every move flips the index
  parity and the frontier alternates between the two packed sets;
* a capped flood from the exit answers small enclosed pockets outright;
* a short frontier-growth probe hands long corridor mazes to the list BFS
  before the bitboard search can waste hundreds of layers;
* the list fallback is an exact adaptive bidirectional BFS that stores visited
  marks only (a contact while growing one ball from layer d to d+1 pins the
  distance at d + other depth + 1).
"""

import os


_BIT_TABLE = bytearray(b"1" * 256)
_BIT_TABLE[35] = 48
_BIT_TABLE = bytes(_BIT_TABLE)

_MARK = bytearray(256)
_MARK[35] = 1
_MARK = bytes(_MARK)

_EXTRA = 800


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


def pocket(bits, width, size, start, exit_, cap):
    """Flood the exit's component; -1 if it closes without the start."""
    seen = bytearray(size)
    seen[exit_] = 1
    front = [exit_]
    count = 1
    depth = 0
    while front:
        depth += 1
        nxt = []
        push = nxt.append
        for i in front:
            nb = i - width
            if bits[nb] == 49 and not seen[nb]:
                if nb == start:
                    return depth
                seen[nb] = 1
                push(nb)
            nb = i + width
            if bits[nb] == 49 and not seen[nb]:
                if nb == start:
                    return depth
                seen[nb] = 1
                push(nb)
            nb = i - 1
            if bits[nb] == 49 and not seen[nb]:
                if nb == start:
                    return depth
                seen[nb] = 1
                push(nb)
            nb = i + 1
            if bits[nb] == 49 and not seen[nb]:
                if nb == start:
                    return depth
                seen[nb] = 1
                push(nb)
        if not nxt:
            return -1
        count += len(nxt)
        if count > cap:
            return None
        front = nxt
    return -1


def bit_parity(bits, width, size, start, exit_, limit):
    """Parity-packed bitboard BFS (see module docstring).

    Returns the exact distance, -1 when the exit is unreachable, or None when
    the layer limit or a corridor probe asks the caller to fall back.
    """
    if start == exit_:
        return 0
    avail_even = int(bits[0::2][::-1], 2)
    avail_odd = int(bits[1::2][::-1], 2)
    probe = size > 8000
    m = width >> 1
    m1 = m + 1
    depth = 0
    if start & 1:
        exit_even = 0 if exit_ & 1 else 1 << (exit_ >> 1)
        exit_odd = 1 << (exit_ >> 1) if exit_ & 1 else 0
        front = 1 << (start >> 1)
        avail_odd ^= front
        while front:
            front = ((front | (front << 1)) | (front << m1) | (front >> m)) & avail_even
            depth += 1
            if front & exit_even:
                return depth
            if not front:
                return -1
            avail_even ^= front
            if depth >= limit:
                return None
            if probe and depth == 16 and front.bit_count() <= 2:
                return None
            front = ((front | (front >> 1)) | (front << m) | (front >> m1)) & avail_odd
            depth += 1
            if front & exit_odd:
                return depth
            if not front:
                return -1
            avail_odd ^= front
            if depth >= limit:
                return None
            if probe and depth == 48 and front.bit_count() <= 2:
                return None
    else:
        exit_even = 1 << (exit_ >> 1) if not exit_ & 1 else 0
        exit_odd = 0 if not exit_ & 1 else 1 << (exit_ >> 1)
        front = 1 << (start >> 1)
        avail_even ^= front
        while front:
            front = ((front | (front >> 1)) | (front << m) | (front >> m1)) & avail_odd
            depth += 1
            if front & exit_odd:
                return depth
            if not front:
                return -1
            avail_odd ^= front
            if depth >= limit:
                return None
            if probe and depth == 16 and front.bit_count() <= 2:
                return None
            front = ((front | (front << 1)) | (front << m1) | (front >> m)) & avail_even
            depth += 1
            if front & exit_even:
                return depth
            if not front:
                return -1
            avail_even ^= front
            if depth >= limit:
                return None
            if probe and depth == 48 and front.bit_count() <= 2:
                return None
    return -1


def list_adaptive(grid, width, start, exit_):
    """Exact adaptive bidirectional BFS using visited marks only.

    Walls are pre-marked in both visited arrays, so the inner loop needs one
    lookup per neighbour.  The two balls are disjoint before each expansion;
    a contact while growing one ball from layer d to d+1 therefore pins the
    distance at d + other_depth + 1.
    """
    if start == exit_:
        return 0
    marked = grid.translate(_MARK)
    sa = bytearray(marked)
    sb = bytearray(marked)
    sa[start] = 1
    sb[exit_] = 1
    front_a = [start]
    front_b = [exit_]
    da = 0
    db = 0
    w = width
    while True:
        if len(front_a) <= len(front_b):
            nxt = []
            push = nxt.append
            da += 1
            for i in front_a:
                nb = i - w
                if not sa[nb]:
                    if sb[nb]:
                        return da + db
                    sa[nb] = 1
                    push(nb)
                nb = i + w
                if not sa[nb]:
                    if sb[nb]:
                        return da + db
                    sa[nb] = 1
                    push(nb)
                nb = i - 1
                if not sa[nb]:
                    if sb[nb]:
                        return da + db
                    sa[nb] = 1
                    push(nb)
                nb = i + 1
                if not sa[nb]:
                    if sb[nb]:
                        return da + db
                    sa[nb] = 1
                    push(nb)
            if not nxt:
                return -1
            front_a = nxt
        else:
            nxt = []
            push = nxt.append
            db += 1
            for i in front_b:
                nb = i - w
                if not sb[nb]:
                    if sa[nb]:
                        return da + db
                    sb[nb] = 1
                    push(nb)
                nb = i + w
                if not sb[nb]:
                    if sa[nb]:
                        return da + db
                    sb[nb] = 1
                    push(nb)
                nb = i - 1
                if not sb[nb]:
                    if sa[nb]:
                        return da + db
                    sb[nb] = 1
                    push(nb)
                nb = i + 1
                if not sb[nb]:
                    if sa[nb]:
                        return da + db
                    sb[nb] = 1
                    push(nb)
            if not nxt:
                return -1
            front_b = nxt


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
        if padded_width & 1:
            grid = (
                b"#" * padded_width
                + b"#"
                + b"##".join(tokens[position : position + rows])
                + b"#"
                + b"#" * padded_width
            )
        else:
            padded_width += 1
            grid = (
                b"#" * padded_width
                + b"#"
                + b"###".join(tokens[position : position + rows])
                + b"##"
                + b"#" * padded_width
            )
        position += rows

        start = grid.find(83)
        exit_ = grid.find(69)
        limit = rows + padded_width + _EXTRA
        bits = grid.translate(_BIT_TABLE)
        answer = None
        if grid[start - 1] == 35 and grid[start + 1] == 35 and grid[start - padded_width] == 35 and grid[start + padded_width] == 35:
            answer = -1
        elif grid[exit_ - 1] == 35 and grid[exit_ + 1] == 35 and grid[exit_ - padded_width] == 35 and grid[exit_ + padded_width] == 35:
            answer = -1
        if answer is None:
            answer = pocket(bits, padded_width, len(grid), start, exit_, 64)
        if answer is None and grid.count(35) * 5 <= len(grid):
            answer = monotone(grid, padded_width, start, exit_)
        if answer is None and start != exit_:
            answer = bit_parity(bits, padded_width, len(grid), start, exit_, limit)
        if answer is None:
            answer = list_adaptive(grid, padded_width, start, exit_)
        answers.append(str(answer))

    return "\n".join(answers)
