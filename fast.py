"""Zero-XOR bidirectional parity-packed bitboard BFS (bi_cum8) + corridor-zoom fallback."""

_TRANS_BIT = bytes(49 if i in (46, 83, 69) else 48 for i in range(256))

_DOT64 = b"." * 64
_HASH64 = b"#" * 64
_S64 = bytes([101]) * 64
_E64 = bytes([102]) * 64
_DOT16 = b"." * 16
_HASH16 = b"#" * 16
_S16 = bytes([101]) * 16
_E16 = bytes([102]) * 16
_DOT4 = b"." * 4
_HASH4 = b"#" * 4
_S4 = bytes([101]) * 4
_E4 = bytes([102]) * 4
_WALLNORM = bytes(35 if i == 10 else i for i in range(256))


def _greedy_manhattan(block, w, s0, e0):
    """Zero-alloc diagonal-first Manhattan probe directly on raw bytes."""
    sr, sc = divmod(s0, w)
    er, ec = divmod(e0, w)
    dr = er - sr
    dc = ec - sc
    ar = dr if dr >= 0 else -dr
    ac = dc if dc >= 0 else -dc
    h0 = ar + ac
    if h0 <= 1:
        return h0
    step_r = w if dr > 0 else -w
    step_c = 1 if dc > 0 else -1
    u = s0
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
                return 0
        else:
            if block[u + step_r] != 35:
                u += step_r
                rr -= 1
            elif cc and block[u + step_c] != 35:
                u += step_c
                cc -= 1
            else:
                return 0
    return h0


def list_adaptive(block, w, s0, e0):
    """Exact adaptive bidirectional BFS with 128-step capped corridor zoom."""
    pad = b"#" * w
    g = bytearray(pad)
    g += block
    g += pad
    s = s0 + w
    e = e0 + w
    g[s] = 101
    g[e] = 102
    n = len(g)
    w64 = w * 64
    w65 = w * 65
    w63 = w * 63
    w16 = w * 16
    w17 = w * 17
    w15 = w * 15
    w4 = w * 4
    w5 = w * 5
    w3 = w * 3
    wall_view = bytes(g.translate(_WALLNORM))
    q1 = [s]
    q2 = [e]
    d = 0
    turn = 0
    while q1 and q2:
        l1 = len(q1)
        l2 = len(q2)
        if l1 == 1 and (l2 > 1 or turn == 0):
            turn = 1
            u = q1[0]
            steps_left = 128
            while steps_left:
                steps_left -= 1
                d += 1
                v1 = u + 1
                g1 = g[v1]
                v2 = u - 1
                g2 = g[v2]
                v3 = u + w
                g3 = g[v3]
                v4 = u - w
                g4 = g[v4]
                if g1 == 102 or g2 == 102 or g3 == 102 or g4 == 102:
                    return d
                nxt = 0
                cnt = 0
                step = 0
                if g1 == 46:
                    g[v1] = 101
                    nxt = v1
                    cnt = 1
                    step = 1
                if g2 == 46:
                    g[v2] = 101
                    if cnt:
                        q1 = [nxt, v2]
                        if g3 == 46:
                            g[v3] = 101
                            q1.append(v3)
                        if g4 == 46:
                            g[v4] = 101
                            q1.append(v4)
                        break
                    nxt = v2
                    cnt = 1
                    step = -1
                if g3 == 46:
                    g[v3] = 101
                    if cnt:
                        q1 = [nxt, v3]
                        if g4 == 46:
                            g[v4] = 101
                            q1.append(v4)
                        break
                    nxt = v3
                    cnt = 1
                    step = w
                if g4 == 46:
                    g[v4] = 101
                    if cnt:
                        q1 = [nxt, v4]
                        break
                    nxt = v4
                    cnt = 1
                    step = -w
                if cnt == 0:
                    return -1
                u = nxt
                if step == 1:
                    while g[u + 1:u + 65] == _DOT64 and wall_view[u - w:u + 64 - w] == _HASH64 and wall_view[u + w:u + 64 + w] == _HASH64:
                        g[u + 1:u + 65] = _S64
                        u += 64
                        d += 64
                    while g[u + 1:u + 17] == _DOT16 and wall_view[u - w:u + 16 - w] == _HASH16 and wall_view[u + w:u + 16 + w] == _HASH16:
                        g[u + 1:u + 17] = _S16
                        u += 16
                        d += 16
                    while g[u + 1:u + 5] == _DOT4 and wall_view[u - w:u + 4 - w] == _HASH4 and wall_view[u + w:u + 4 + w] == _HASH4:
                        g[u + 1:u + 5] = _S4
                        u += 4
                        d += 4
                    while g[u + 1] == 46 and g[u + w] < 46 and g[u - w] < 46:
                        u += 1
                        g[u] = 101
                        d += 1
                elif step == -1:
                    while u >= 64 + w and g[u - 64:u] == _DOT64 and wall_view[u - 63 - w:u + 1 - w] == _HASH64 and wall_view[u - 63 + w:u + 1 + w] == _HASH64:
                        g[u - 64:u] = _S64
                        u -= 64
                        d += 64
                    while u >= 16 + w and g[u - 16:u] == _DOT16 and wall_view[u - 15 - w:u + 1 - w] == _HASH16 and wall_view[u - 15 + w:u + 1 + w] == _HASH16:
                        g[u - 16:u] = _S16
                        u -= 16
                        d += 16
                    while u >= 4 + w and g[u - 4:u] == _DOT4 and wall_view[u - 3 - w:u + 1 - w] == _HASH4 and wall_view[u - 3 + w:u + 1 + w] == _HASH4:
                        g[u - 4:u] = _S4
                        u -= 4
                        d += 4
                    while g[u - 1] == 46 and g[u + w] < 46 and g[u - w] < 46:
                        u -= 1
                        g[u] = 101
                        d += 1
                elif step == w:
                    while u + w64 < n and g[u + w:u + w65:w] == _DOT64 and wall_view[u - 1:u + w64 - 1:w] == _HASH64 and wall_view[u + 1:u + w64 + 1:w] == _HASH64:
                        g[u + w:u + w65:w] = _S64
                        u += w64
                        d += 64
                    while u + w16 < n and g[u + w:u + w17:w] == _DOT16 and wall_view[u - 1:u + w16 - 1:w] == _HASH16 and wall_view[u + 1:u + w16 + 1:w] == _HASH16:
                        g[u + w:u + w17:w] = _S16
                        u += w16
                        d += 16
                    while u + w4 < n and g[u + w:u + w5:w] == _DOT4 and wall_view[u - 1:u + w4 - 1:w] == _HASH4 and wall_view[u + 1:u + w4 + 1:w] == _HASH4:
                        g[u + w:u + w5:w] = _S4
                        u += w4
                        d += 4
                    while g[u + w] == 46 and g[u + 1] < 46 and g[u - 1] < 46:
                        u += w
                        g[u] = 101
                        d += 1
                else:
                    while u >= w64 + 1 and g[u - w64:u:w] == _DOT64 and wall_view[u - w63 - 1:u + w - 1:w] == _HASH64 and wall_view[u - w63 + 1:u + w + 1:w] == _HASH64:
                        g[u - w64:u:w] = _S64
                        u -= w64
                        d += 64
                    while u >= w16 + 1 and g[u - w16:u:w] == _DOT16 and wall_view[u - w15 - 1:u + w - 1:w] == _HASH16 and wall_view[u - w15 + 1:u + w + 1:w] == _HASH16:
                        g[u - w16:u:w] = _S16
                        u -= w16
                        d += 16
                    while u >= w4 + 1 and g[u - w4:u:w] == _DOT4 and wall_view[u - w3 - 1:u + w - 1:w] == _HASH4 and wall_view[u - w3 + 1:u + w + 1:w] == _HASH4:
                        g[u - w4:u:w] = _S4
                        u -= w4
                        d += 4
                    while g[u - w] == 46 and g[u + 1] < 46 and g[u - 1] < 46:
                        u -= w
                        g[u] = 101
                        d += 1
            else:
                q1 = [u]
            continue

        if l2 == 1:
            turn = 0
            u = q2[0]
            steps_left = 128
            while steps_left:
                steps_left -= 1
                d += 1
                v1 = u + 1
                g1 = g[v1]
                v2 = u - 1
                g2 = g[v2]
                v3 = u + w
                g3 = g[v3]
                v4 = u - w
                g4 = g[v4]
                if g1 == 101 or g2 == 101 or g3 == 101 or g4 == 101:
                    return d
                nxt = 0
                cnt = 0
                step = 0
                if g1 == 46:
                    g[v1] = 102
                    nxt = v1
                    cnt = 1
                    step = 1
                if g2 == 46:
                    g[v2] = 102
                    if cnt:
                        q2 = [nxt, v2]
                        if g3 == 46:
                            g[v3] = 102
                            q2.append(v3)
                        if g4 == 46:
                            g[v4] = 102
                            q2.append(v4)
                        break
                    nxt = v2
                    cnt = 1
                    step = -1
                if g3 == 46:
                    g[v3] = 102
                    if cnt:
                        q2 = [nxt, v3]
                        if g4 == 46:
                            g[v4] = 102
                            q2.append(v4)
                        break
                    nxt = v3
                    cnt = 1
                    step = w
                if g4 == 46:
                    g[v4] = 102
                    if cnt:
                        q2 = [nxt, v4]
                        break
                    nxt = v4
                    cnt = 1
                    step = -w
                if cnt == 0:
                    return -1
                u = nxt
                if step == 1:
                    while g[u + 1:u + 65] == _DOT64 and wall_view[u - w:u + 64 - w] == _HASH64 and wall_view[u + w:u + 64 + w] == _HASH64:
                        g[u + 1:u + 65] = _E64
                        u += 64
                        d += 64
                    while g[u + 1:u + 17] == _DOT16 and wall_view[u - w:u + 16 - w] == _HASH16 and wall_view[u + w:u + 16 + w] == _HASH16:
                        g[u + 1:u + 17] = _E16
                        u += 16
                        d += 16
                    while g[u + 1:u + 5] == _DOT4 and wall_view[u - w:u + 4 - w] == _HASH4 and wall_view[u + w:u + 4 + w] == _HASH4:
                        g[u + 1:u + 5] = _E4
                        u += 4
                        d += 4
                    while g[u + 1] == 46 and g[u + w] < 46 and g[u - w] < 46:
                        u += 1
                        g[u] = 102
                        d += 1
                elif step == -1:
                    while u >= 64 + w and g[u - 64:u] == _DOT64 and wall_view[u - 63 - w:u + 1 - w] == _HASH64 and wall_view[u - 63 + w:u + 1 + w] == _HASH64:
                        g[u - 64:u] = _E64
                        u -= 64
                        d += 64
                    while u >= 16 + w and g[u - 16:u] == _DOT16 and wall_view[u - 15 - w:u + 1 - w] == _HASH16 and wall_view[u - 15 + w:u + 1 + w] == _HASH16:
                        g[u - 16:u] = _E16
                        u -= 16
                        d += 16
                    while u >= 4 + w and g[u - 4:u] == _DOT4 and wall_view[u - 3 - w:u + 1 - w] == _HASH4 and wall_view[u - 3 + w:u + 1 + w] == _HASH4:
                        g[u - 4:u] = _E4
                        u -= 4
                        d += 4
                    while g[u - 1] == 46 and g[u + w] < 46 and g[u - w] < 46:
                        u -= 1
                        g[u] = 102
                        d += 1
                elif step == w:
                    while u + w64 < n and g[u + w:u + w65:w] == _DOT64 and wall_view[u - 1:u + w64 - 1:w] == _HASH64 and wall_view[u + 1:u + w64 + 1:w] == _HASH64:
                        g[u + w:u + w65:w] = _E64
                        u += w64
                        d += 64
                    while u + w16 < n and g[u + w:u + w17:w] == _DOT16 and wall_view[u - 1:u + w16 - 1:w] == _HASH16 and wall_view[u + 1:u + w16 + 1:w] == _HASH16:
                        g[u + w:u + w17:w] = _E16
                        u += w16
                        d += 16
                    while u + w4 < n and g[u + w:u + w5:w] == _DOT4 and wall_view[u - 1:u + w4 - 1:w] == _HASH4 and wall_view[u + 1:u + w4 + 1:w] == _HASH4:
                        g[u + w:u + w5:w] = _E4
                        u += w4
                        d += 4
                    while g[u + w] == 46 and g[u + 1] < 46 and g[u - 1] < 46:
                        u += w
                        g[u] = 102
                        d += 1
                else:
                    while u >= w64 + 1 and g[u - w64:u:w] == _DOT64 and wall_view[u - w63 - 1:u + w - 1:w] == _HASH64 and wall_view[u - w63 + 1:u + w + 1:w] == _HASH64:
                        g[u - w64:u:w] = _E64
                        u -= w64
                        d += 64
                    while u >= w16 + 1 and g[u - w16:u:w] == _DOT16 and wall_view[u - w15 - 1:u + w - 1:w] == _HASH16 and wall_view[u - w15 + 1:u + w + 1:w] == _HASH16:
                        g[u - w16:u:w] = _E16
                        u -= w16
                        d += 16
                    while u >= w4 + 1 and g[u - w4:u:w] == _DOT4 and wall_view[u - w3 - 1:u + w - 1:w] == _HASH4 and wall_view[u - w3 + 1:u + w + 1:w] == _HASH4:
                        g[u - w4:u:w] = _E4
                        u -= w4
                        d += 4
                    while g[u - w] == 46 and g[u + 1] < 46 and g[u - 1] < 46:
                        u -= w
                        g[u] = 102
                        d += 1
            else:
                q2 = [u]
            continue

        if l1 <= l2:
            d += 1
            nq = []
            push = nq.append
            for u in q1:
                v = u + 1
                gv = g[v]
                if gv == 46:
                    g[v] = 101
                    push(v)
                elif gv == 102:
                    return d
                v = u - 1
                gv = g[v]
                if gv == 46:
                    g[v] = 101
                    push(v)
                elif gv == 102:
                    return d
                v = u + w
                gv = g[v]
                if gv == 46:
                    g[v] = 101
                    push(v)
                elif gv == 102:
                    return d
                v = u - w
                gv = g[v]
                if gv == 46:
                    g[v] = 101
                    push(v)
                elif gv == 102:
                    return d
            q1 = nq
        else:
            d += 1
            nq = []
            push = nq.append
            for u in q2:
                v = u + 1
                gv = g[v]
                if gv == 46:
                    g[v] = 102
                    push(v)
                elif gv == 101:
                    return d
                v = u - 1
                gv = g[v]
                if gv == 46:
                    g[v] = 102
                    push(v)
                elif gv == 101:
                    return d
                v = u + w
                gv = g[v]
                if gv == 46:
                    g[v] = 102
                    push(v)
                elif gv == 101:
                    return d
                v = u - w
                gv = g[v]
                if gv == 46:
                    g[v] = 102
                    push(v)
                elif gv == 101:
                    return d
            q2 = nq
    return -1


def bit_bi_cum8(block, r, c, s_raw, e_raw):
    """Zero-XOR bidirectional cumulative parity-packed 8-step BFS."""
    if (c + 1) & 1:
        b = block
        w = c + 1
        s0 = s_raw
        e0 = e_raw
    else:
        b = block.replace(b"\n", b"#\n")
        w = c + 2
        s0 = s_raw + s_raw // (c + 1)
        e0 = e_raw + e_raw // (c + 1)
    if len(b) & 1:
        b += b"#"

    half = len(b) >> 1
    m = w >> 1
    m1 = m + 1
    sp = s0 & 1
    ep = e0 & 1
    sb = 1 << (half - 1 - (s0 >> 1))
    eb = 1 << (half - 1 - (e0 >> 1))
    me = int(b[0::2].translate(_TRANS_BIT), 2)
    mo = int(b[1::2].translate(_TRANS_BIT), 2)

    if len(b) > 4000:
        v_cnt = me.bit_count() + mo.bit_count()
        e_cnt = (
            (me & mo).bit_count()
            + ((me << 1) & mo).bit_count()
            + ((me >> m) & mo).bit_count()
            + ((me << m1) & mo).bit_count()
        )
        if e_cnt < v_cnt:
            return -2

    d = 0
    if sp != ep:
        if sp == 0:
            sb = ((sb | (sb << 1) | (sb >> m)) | (sb << m1)) & mo
        else:
            sb = ((sb | (sb >> 1) | (sb >> m1)) | (sb << m)) & me
        if not sb:
            return -1
        if sb & eb:
            return 1
        d = 1
        sp = ep

    do_probe = len(b) > 4000
    batches = 0

    if sp == 0:
        while True:
            ps = sb
            o = ((sb | (sb << 1) | (sb >> m)) | (sb << m1)) & mo
            s2 = ((o | (o >> 1) | (o >> m1)) | (o << m)) & me
            o = ((s2 | (s2 << 1) | (s2 >> m)) | (s2 << m1)) & mo
            s4 = ((o | (o >> 1) | (o >> m1)) | (o << m)) & me
            o = ((s4 | (s4 << 1) | (s4 >> m)) | (s4 << m1)) & mo
            s6 = ((o | (o >> 1) | (o >> m1)) | (o << m)) & me
            o = ((s6 | (s6 << 1) | (s6 >> m)) | (s6 << m1)) & mo
            sb = ((o | (o >> 1) | (o >> m1)) | (o << m)) & me
            if sb & eb:
                if s4 & eb:
                    return d + 2 if (s2 & eb) else d + 4
                return d + 6 if (s6 & eb) else d + 8
            if sb == ps:
                return -1
            d += 8

            pe = eb
            o = ((eb | (eb << 1) | (eb >> m)) | (eb << m1)) & mo
            e2 = ((o | (o >> 1) | (o >> m1)) | (o << m)) & me
            o = ((e2 | (e2 << 1) | (e2 >> m)) | (e2 << m1)) & mo
            e4 = ((o | (o >> 1) | (o >> m1)) | (o << m)) & me
            o = ((e4 | (e4 << 1) | (e4 >> m)) | (e4 << m1)) & mo
            e6 = ((o | (o >> 1) | (o >> m1)) | (o << m)) & me
            o = ((e6 | (e6 << 1) | (e6 >> m)) | (e6 << m1)) & mo
            eb = ((o | (o >> 1) | (o >> m1)) | (o << m)) & me
            if sb & eb:
                if sb & e4:
                    return d + 2 if (sb & e2) else d + 4
                return d + 6 if (sb & e6) else d + 8
            if eb == pe:
                return -1
            d += 8

            batches += 1
            if do_probe and (batches == 2 or batches == 6):
                if (sb ^ ps).bit_count() <= 8 and (eb ^ pe).bit_count() <= 8:
                    return -2
    else:
        while True:
            ps = sb
            e = ((sb | (sb >> 1) | (sb >> m1)) | (sb << m)) & me
            s2 = ((e | (e << 1) | (e >> m)) | (e << m1)) & mo
            e = ((s2 | (s2 >> 1) | (s2 >> m1)) | (s2 << m)) & me
            s4 = ((e | (e << 1) | (e >> m)) | (e << m1)) & mo
            e = ((s4 | (s4 >> 1) | (s4 >> m1)) | (s4 << m)) & me
            s6 = ((e | (e << 1) | (e >> m)) | (e << m1)) & mo
            e = ((s6 | (s6 >> 1) | (s6 >> m1)) | (s6 << m)) & me
            sb = ((e | (e << 1) | (e >> m)) | (e << m1)) & mo
            if sb & eb:
                if s4 & eb:
                    return d + 2 if (s2 & eb) else d + 4
                return d + 6 if (s6 & eb) else d + 8
            if sb == ps:
                return -1
            d += 8

            pe = eb
            e = ((eb | (eb >> 1) | (eb >> m1)) | (eb << m)) & me
            e2 = ((e | (e << 1) | (e >> m)) | (e << m1)) & mo
            e = ((e2 | (e2 >> 1) | (e2 >> m1)) | (e2 << m)) & me
            e4 = ((e | (e << 1) | (e >> m)) | (e << m1)) & mo
            e = ((e4 | (e4 >> 1) | (e4 >> m1)) | (e4 << m)) & me
            e6 = ((e | (e << 1) | (e >> m)) | (e << m1)) & mo
            e = ((e6 | (e6 >> 1) | (e6 >> m1)) | (e6 << m)) & me
            eb = ((e | (e << 1) | (e >> m)) | (e << m1)) & mo
            if sb & eb:
                if sb & e4:
                    return d + 2 if (sb & e2) else d + 4
                return d + 6 if (sb & e6) else d + 8
            if eb == pe:
                return -1
            d += 8

            batches += 1
            if do_probe and (batches == 2 or batches == 6):
                if (sb ^ ps).bit_count() <= 8 and (eb ^ pe).bit_count() <= 8:
                    return -2


def solve(data):
    if b"\r" in data:
        data = data.replace(b"\r", b"")
    if not data.endswith(b"\n"):
        data += b"\n"

    nl = data.find(b"\n")
    count = int(data[:nl])
    pos = nl + 1
    out = []
    append = out.append

    for _ in range(count):
        nl = data.find(b"\n", pos)
        sp = data.find(b" ", pos, nl)
        r = int(data[pos:sp])
        c = int(data[sp + 1:nl])
        pos = nl + 1
        w = c + 1
        blen = r * w
        block = data[pos:pos + blen]
        pos += blen

        s0 = block.find(83)
        e0 = block.find(69)
        diff = e0 - s0
        if diff == 1 or diff == -1 or diff == w or diff == -w:
            append("1")
            continue

        gm = _greedy_manhattan(block, w, s0, e0)
        if gm:
            append(str(gm))
            continue

        ans = bit_bi_cum8(block, r, c, s0, e0)
        if ans == -2:
            ans = list_adaptive(block, w, s0, e0)
        append(str(ans))

    return "\n".join(out)
