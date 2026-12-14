"""Hybrid maze solver: zero-copy parse, greedy Manhattan, byte BiBFS with corridor zoom, big-int bitboard."""

import sys

_OPEN = bytes(49 if i in (46, 83, 69) else 48 for i in range(256))
_VISIT = bytes(49 if i == 46 else 48 for i in range(256))


def greedy(block, width, start, exit_):
    """Diagonal-first monotone walk; a Manhattan-length path is optimal."""
    sr, sc = divmod(start, width)
    er, ec = divmod(exit_, width)
    dr = er - sr
    dc = ec - sc
    ar = dr if dr >= 0 else -dr
    ac = dc if dc >= 0 else -dc
    if ar + ac == 0:
        return 0
    step_r = width if dr > 0 else -width
    step_c = 1 if dc > 0 else -1
    u = start
    rr, cc = ar, ac
    while rr or cc:
        if cc >= rr:
            if block[u + step_c] != 35:
                u += step_c
                cc -= 1
            elif rr and block[u + step_r] != 35:
                u += step_r
                rr -= 1
            else:
                return None
        else:
            if block[u + step_r] != 35:
                u += step_r
                rr -= 1
            elif cc and block[u + step_c] != 35:
                u += step_c
                cc -= 1
            else:
                return None
    return ar + ac


def corridor(g, q, marker, other, width, depth):
    """Follow a one-wide corridor from a single frontier cell."""
    u = q[0]
    steps = 0
    while steps < 256:
        nxt = -1
        count = 0
        for v in (u + 1, u - 1, u + width, u - width):
            value = g[v]
            if value == other:
                return depth + 1, u
            if value == 46:
                count += 1
                nxt = v
        if count != 1:
            break
        u = nxt
        g[u] = marker
        depth += 1
        steps += 1
    q[0] = u
    return None, depth


def bit_bibfs(g, width, h0, d, q1, q2):
    n = len(g)
    mask = int(g.translate(_VISIT), 2)
    f1 = 0
    for u in q1:
        f1 |= 1 << (n - 1 - u)
    f2 = 0
    for u in q2:
        f2 |= 1 << (n - 1 - u)
    wide = width + width

    def grow(f):
        return ((f | (f << 2)) >> 1) | ((f | (f << wide)) >> width)

    while d + 2 < h0:
        d += 2
        f1 = grow(f1) & mask
        if not f1:
            return -1
        mask ^= f1
        f2 = grow(f2) & mask
        if not f2:
            return -1
        mask ^= f2
    while True:
        d += 1
        f1 = grow(f1)
        if f1 & f2:
            return d
        f1 &= mask
        if not f1:
            return -1
        mask ^= f1
        d += 1
        f2 = grow(f2)
        if f2 & f1:
            return d
        f2 &= mask
        if not f2:
            return -1
        mask ^= f2


def solve_maze(rows, cols, block):
    width = cols + 1
    s0 = block.find(83)
    e0 = block.find(69)
    sr, sc = divmod(s0, width)
    er, ec = divmod(e0, width)
    h0 = abs(er - sr) + abs(ec - sc)
    if h0 == 1:
        return 1
    direct = greedy(block, width, s0, e0)
    if direct is not None:
        return direct

    pad = b"#" * width
    g = bytearray(pad)
    g += block
    g += pad
    s = s0 + width
    e = e0 + width
    g[s] = 101
    g[e] = 102
    q1 = [s]
    q2 = [e]
    d1 = 0
    d2 = 0

    while q1 and q2:

        if len(q1) + len(q2) > 18:
            return bit_bibfs(g, width, h0, d1 + d2, q1, q2)

        if len(q1) <= len(q2):
            d1 += 1
            nxt = []
            append = nxt.append
            for u in q1:
                v = u + 1
                value = g[v]
                if value == 46:
                    g[v] = 101
                    append(v)
                elif value == 102:
                    return d1 + d2
                v = u - 1
                value = g[v]
                if value == 46:
                    g[v] = 101
                    append(v)
                elif value == 102:
                    return d1 + d2
                v = u + width
                value = g[v]
                if value == 46:
                    g[v] = 101
                    append(v)
                elif value == 102:
                    return d1 + d2
                v = u - width
                value = g[v]
                if value == 46:
                    g[v] = 101
                    append(v)
                elif value == 102:
                    return d1 + d2
            q1 = nxt
        else:
            d2 += 1
            nxt = []
            append = nxt.append
            for u in q2:
                v = u + 1
                value = g[v]
                if value == 46:
                    g[v] = 102
                    append(v)
                elif value == 101:
                    return d1 + d2
                v = u - 1
                value = g[v]
                if value == 46:
                    g[v] = 102
                    append(v)
                elif value == 101:
                    return d1 + d2
                v = u + width
                value = g[v]
                if value == 46:
                    g[v] = 102
                    append(v)
                elif value == 101:
                    return d1 + d2
                v = u - width
                value = g[v]
                if value == 46:
                    g[v] = 102
                    append(v)
                elif value == 101:
                    return d1 + d2
            q2 = nxt
    return -1


def solve(data):
    if data.endswith(b"\r\n"):
        data = data.replace(b"\r", b"")
    if not data.endswith(b"\n"):
        data += b"\n"
    nl = data.find(b"\n")
    count = int(data[:nl])
    pos = nl + 1
    out = []
    for _ in range(count):
        nl = data.find(b"\n", pos)
        sp = data.find(b" ", pos, nl)
        rows = int(data[pos:sp])
        cols = int(data[sp + 1:nl])
        pos = nl + 1
        length = rows * (cols + 1)
        out.append(str(solve_maze(rows, cols, data[pos:pos + length])))
        pos += length
    return "\n".join(out)
