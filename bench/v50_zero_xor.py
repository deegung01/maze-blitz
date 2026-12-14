"""Zero-XOR bidirectional parity-packed bitboard BFS in two-half rounds.

Style: cumulative masks (tilde), fast path: mono, probe: front.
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
        cae = 0
        cao = fa
    else:
        cae = fa
        cao = 0
    if ep:
        cbe = 0
        cbo = fb
    else:
        cbe = fb
        cbo = 0
    da = 0
    db = 0
    if sp:
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & me & ~cae
        cae |= fa
        da = 1
        if not fa:
            return -1
        if fa & cbe:
            return 1
    if ep:
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & me & ~cbe
        cbe |= fb
        db = 1
        if not fb:
            return -1
        if fb & cae:
            return da + 1
    probe = size > 8000
    rounds = 0
    d = da + db
    while True:
        pae = cae
        pao = cao
        fa = ((fa | (fa >> 1) | (fa >> m1)) | (fa << m)) & mo & ~cao
        cao |= fa
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & me & ~cae
        cae |= fa
        s2 = fa
        fa = ((fa | (fa >> 1) | (fa >> m1)) | (fa << m)) & mo & ~cao
        cao |= fa
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & me & ~cae
        cae |= fa
        s4 = fa
        fa = ((fa | (fa >> 1) | (fa >> m1)) | (fa << m)) & mo & ~cao
        cao |= fa
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & me & ~cae
        cae |= fa
        s6 = fa
        fa = ((fa | (fa >> 1) | (fa >> m1)) | (fa << m)) & mo & ~cao
        cao |= fa
        fa = ((fa | (fa << 1) | (fa >> m)) | (fa << m1)) & me & ~cae
        cae |= fa
        if (cae & cbe) | (cao & cbo):
            if s2 & cbe:
                return d + 2
            if s4 & cbe:
                return d + 4
            if s6 & cbe:
                return d + 6
            return d + 8
        if cae == pae and cao == pao:
            return -1
        d += 8
        pbe = cbe
        pbo = cbo
        fb = ((fb | (fb >> 1) | (fb >> m1)) | (fb << m)) & mo & ~cbo
        cbo |= fb
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & me & ~cbe
        cbe |= fb
        e2 = fb
        fb = ((fb | (fb >> 1) | (fb >> m1)) | (fb << m)) & mo & ~cbo
        cbo |= fb
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & me & ~cbe
        cbe |= fb
        e4 = fb
        fb = ((fb | (fb >> 1) | (fb >> m1)) | (fb << m)) & mo & ~cbo
        cbo |= fb
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & me & ~cbe
        cbe |= fb
        e6 = fb
        fb = ((fb | (fb >> 1) | (fb >> m1)) | (fb << m)) & mo & ~cbo
        cbo |= fb
        fb = ((fb | (fb << 1) | (fb >> m)) | (fb << m1)) & me & ~cbe
        cbe |= fb
        if (cae & cbe) | (cao & cbo):
            if e2 & cae:
                return d + 2
            if e4 & cae:
                return d + 4
            if e6 & cae:
                return d + 6
            return d + 8
        if cbe == pbe and cbo == pbo:
            return -1
        d += 8
        rounds += 1
        if d >= limit:
            return None
        if probe and (rounds == 2 or rounds == 6):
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
