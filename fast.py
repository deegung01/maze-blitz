"""Solver for the 64-Maze Blitz batch format.

Bidirectional parity-packed bitboard BFS in batches of eight layers per side
("bi_cum8"), a one-step adjacency shortcut, and an exact list fallback.

* Cells at even and odd flat indices are packed into two integers of half the
  bit width.  The padded row width is odd, so every move (index +-1 or
  +-width) flips the index parity: the frontier alternates between the two
  packed sets and each expansion is three shifts, three ORs, one AND with the
  side's cumulative availability mask and one XOR to remove the new cells.
* Both frontiers are aligned to the even set first (a side whose start/exit
  index is odd is expanded one layer).  Then each round expands the start side
  eight layers and the end side eight layers, saving every intermediate layer.
  The two cumulative visited sets are intersected once per round; before the
  round they were disjoint, so a nonempty intersection proves the shortest
  path lies inside the round.
* When that happens, the saved layer sets are replayed in the exact
  alternating single-layer order (A1, B1, A2, B2, ...).  A contact while
  growing one side from layer d to d+1 pins the distance at
  (d + 1) + other_depth, because the two visited balls were disjoint before.
* Long corridor mazes are handed to the list BFS after two or six rounds when
  a frontier has at most two cells; the list fallback is an exact adaptive
  bidirectional BFS over visited marks only.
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


def _replay(a_s, b_s, sa_e, sa_o, sb_e, sb_o, da, db):
    """Exact alternating replay of one eight-layer round from saved layers.

    a_s[k] holds the start-side frontier at radius da + k + 1 and b_s[k] the
    end-side frontier at radius db + k + 1 (both live in the odd set for k
    even).  Contact while growing a side from layer d to d + 1 means the balls
    were disjoint before, so the distance is pinned exactly.
    """
    base = da + db
    for k in range(8):
        ai = a_s[k]
        if (k + 1) & 1:
            if ai & sb_o:
                return base + 2 * k + 1
            sa_o |= ai
        else:
            if ai & sb_e:
                return base + 2 * k + 1
            sa_e |= ai
        bi = b_s[k]
        if (k + 1) & 1:
            if bi & sa_o:
                return base + 2 * k + 2
            sb_o |= bi
        else:
            if bi & sa_e:
                return base + 2 * k + 2
            sb_e |= bi
    return None


def bit_bi8(grid, width, size, start, exit_, limit):
    """Exact distance or -1; None asks the caller to use the list fallback."""
    if start == exit_:
        return 0
    bits = grid.translate(_BIT_TABLE)
    me = int(bits[0::2][::-1], 2)
    mo = int(bits[1::2][::-1], 2)
    m = width >> 1
    m1 = m + 1
    sp = start & 1
    ep = exit_ & 1
    fa = 1 << (start >> 1)
    fb = 1 << (exit_ >> 1)
    if sp:
        aae = me
        aao = mo ^ fa
    else:
        aae = me ^ fa
        aao = mo
    if ep:
        abe = me
        abo = mo ^ fb
    else:
        abe = me ^ fb
        abo = mo
    da = 0
    db = 0
    if sp:
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & aae
        aae ^= fa
        da = 1
        if not fa:
            return -1
        if fa & (me ^ abe):
            return 1
    if ep:
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & abe
        abe ^= fb
        db = 1
        if not fb:
            return -1
        if fb & (me ^ aae):
            return da + 1
    probe = size > 8000
    batches = 0
    while True:
        aae0 = aae
        aao0 = aao
        abe0 = abe
        abo0 = abo
        fa = ((fa | (fa >> 1) | (fa >> m1)) | (fa << m)) & aao
        aao ^= fa
        s1 = fa
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & aae
        aae ^= fa
        s2 = fa
        fa = ((fa | (fa >> 1) | (fa >> m1)) | (fa << m)) & aao
        aao ^= fa
        s3 = fa
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & aae
        aae ^= fa
        s4 = fa
        fa = ((fa | (fa >> 1) | (fa >> m1)) | (fa << m)) & aao
        aao ^= fa
        s5 = fa
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & aae
        aae ^= fa
        s6 = fa
        fa = ((fa | (fa >> 1) | (fa >> m1)) | (fa << m)) & aao
        aao ^= fa
        s7 = fa
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & aae
        aae ^= fa
        s8 = fa
        fb = ((fb | (fb >> 1) | (fb >> m1)) | (fb << m)) & abo
        abo ^= fb
        e1 = fb
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & abe
        abe ^= fb
        e2 = fb
        fb = ((fb | (fb >> 1) | (fb >> m1)) | (fb << m)) & abo
        abo ^= fb
        e3 = fb
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & abe
        abe ^= fb
        e4 = fb
        fb = ((fb | (fb >> 1) | (fb >> m1)) | (fb << m)) & abo
        abo ^= fb
        e5 = fb
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & abe
        abe ^= fb
        e6 = fb
        fb = ((fb | (fb >> 1) | (fb >> m1)) | (fb << m)) & abo
        abo ^= fb
        e7 = fb
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & abe
        abe ^= fb
        e8 = fb
        sa_e = me ^ aae
        sa_o = mo ^ aao
        sb_e = me ^ abe
        sb_o = mo ^ abo
        if (sa_e & sb_e) | (sa_o & sb_o):
            found = _replay(
                (s1, s2, s3, s4, s5, s6, s7, s8),
                (e1, e2, e3, e4, e5, e6, e7, e8),
                me ^ aae0,
                mo ^ aao0,
                me ^ abe0,
                mo ^ abo0,
                da,
                db,
            )
            if found is not None:
                return found
            return None
        if not fa or not fb:
            return -1
        da += 8
        db += 8
        batches += 1
        if da + db >= limit:
            return None
        if probe and (batches == 2 or batches == 6):
            if fa.bit_count() <= 2 or fb.bit_count() <= 2:
                return None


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
        answer = None
        if exit_ == start - 1 or exit_ == start + 1 or exit_ == start - padded_width or exit_ == start + padded_width:
            answer = 1
        elif grid[start - 1] == 35 and grid[start + 1] == 35 and grid[start - padded_width] == 35 and grid[start + padded_width] == 35:
            answer = -1
        elif grid[exit_ - 1] == 35 and grid[exit_ + 1] == 35 and grid[exit_ - padded_width] == 35 and grid[exit_ + padded_width] == 35:
            answer = -1
        if answer is None and grid.count(35) * 5 <= len(grid):
            answer = monotone(grid, padded_width, start, exit_)
        if answer is None and start != exit_:
            answer = bit_bi8(grid, padded_width, len(grid), start, exit_, limit)
        if answer is None:
            answer = list_adaptive(grid, padded_width, start, exit_)
        answers.append(str(answer))

    return "\n".join(answers)
