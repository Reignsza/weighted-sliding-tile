"""Weighted Sliding Tile Blitz: least-cost exact solver.

Bucket A* over the weighted Manhattan heuristic.  Moving tile t costs
cost[t] and changes the heuristic by exactly +/-cost[t], so a child's
f is either the parent's f (tile moves toward home) or f + 2*cost[t].
Buckets are a list indexed by (f - h0) // 2: toward children stay on
the current bucket's stack, away children go to bucket i + cost[t],
and the scan pointer i only moves forward.  Buckets are reversed on
arrival (earliest generated pops first); large buckets are then
sorted by g, so the stack pops the lowest-h node of that f first.

Nodes carry code = blank | prev_blank << 4, and the neighbour row for
that code excludes the move back to prev_blank, so the duplicate
parent state is never generated.  Closed handling is lazy: buckets
drain in nondecreasing f, so the first pop of a state is at its least
possible f (hence least g); later duplicates are skipped at pop time.

State is packed 4 bits per cell into one int.  Each directed edge
blank<-nb has a table xt[t]: the xor mask that slides tile t into the
blank, positive when that move takes t toward home and complemented
(negative) when it takes t away, so one lookup gives both the child
state and the bucket choice.  Unsolvable boards use the parity rule.
Tile costs in this bounty are at most 1000, so bucket indices stay
dense enough for a list.
"""
import gc
import os
from operator import itemgetter

gc.disable()
_by_g = itemgetter(0)

_TAB = {}


def _rows(k):
    n = k * k
    # Toward masks: bit t set when tile t's home is in the given
    # half-plane, e.g. col_le[c] = tiles whose home column is <= c.
    # A tile sliding into the blank moves toward home exactly when
    # its home lies on the blank's side of the move.
    col_le = [0] * k
    col_ge = [0] * k
    row_le = [0] * k
    row_ge = [0] * k
    for t in range(1, n):
        hr, hc = divmod(t - 1, k)
        bit = 1 << t
        for c in range(k):
            if hc <= c:
                col_le[c] |= bit
            if hc >= c:
                col_ge[c] |= bit
            if hr <= c:
                row_le[c] |= bit
            if hr >= c:
                row_ge[c] |= bit
    rows = [None] * 256
    for blank in range(n):
        br, bc = divmod(blank, k)
        neigh = []
        if br:
            neigh.append(blank - k)
        if br < k - 1:
            neigh.append(blank + k)
        if bc:
            neigh.append(blank - 1)
        if bc < k - 1:
            neigh.append(blank + 1)
        entries = []
        for nb in neigh:
            if nb == blank - 1:
                mask = col_ge[bc]
            elif nb == blank + 1:
                mask = col_le[bc]
            elif nb == blank - k:
                mask = row_ge[br]
            else:
                mask = row_le[br]
            base = (1 << (nb << 2)) | (1 << (blank << 2))
            xt = tuple(t * base if mask >> t & 1 else ~(t * base)
                       for t in range(16))
            entries.append((nb, nb << 2, xt, nb | (blank << 4)))
        for prev in neigh + [blank]:
            rows[blank | (prev << 4)] = tuple(
                (nshift, xt, ccode)
                for nb, nshift, xt, ccode in entries if nb != prev)
    _TAB[k] = rows
    return rows


def solve_one(k, board, costs):
    """board: list of k*k ints (0=blank); costs[t-1] is tile t's cost."""
    inv = 0
    seen = 0
    blank = -1
    state = 0
    for c, t in enumerate(board):
        if t:
            inv += (seen >> (t + 1)).bit_count()
            seen |= 1 << t
            state |= t << (4 * c)
        else:
            blank = c
    if k == 4:
        if (inv + 4 - blank // 4) & 1 == 0:
            return -1
        goal = 0xFEDCBA987654321
    else:
        if inv & 1:
            return -1
        goal = 0x87654321
    if state == goal:
        return 0
    rows = _TAB.get(k)
    if rows is None:
        rows = _rows(k)
    cost = [0] + costs
    closed = set()
    closed_add = closed.add
    stack = [(0, state, blank | (blank << 4))]
    buckets = [None] * 256
    buckets[0] = stack
    i = 0
    while True:
        while not stack:
            i += 1
            stack = buckets[i]
            if stack:
                stack.reverse()
                if len(stack) >= 384:
                    stack.sort(key=_by_g)
        sapp = stack.append
        spop = stack.pop
        while stack:
            g, state, code = spop()
            if state in closed:
                continue
            closed_add(state)
            for nshift, xt, ccode in rows[code]:
                t = (state >> nshift) & 15
                m = xt[t]
                ct = cost[t]
                if m >= 0:
                    child = state ^ m
                    if child == goal:
                        return g + ct
                    sapp((g + ct, child, ccode))
                else:
                    j = i + ct
                    child = state ^ ~m
                    try:
                        b = buckets[j]
                    except IndexError:
                        buckets += [None] * (j - len(buckets) + 64)
                        b = None
                    if b is None:
                        buckets[j] = [(g + ct, child, ccode)]
                    else:
                        b.append((g + ct, child, ccode))


def solve_text(data):
    nums = list(map(int, data.split()))
    if not nums:
        return ""
    i = 1
    out = []
    for _ in range(nums[0]):
        k = nums[i]
        i += 1
        n = k * k
        out.append(str(solve_one(k, nums[i:i + n],
                                 nums[i + n:i + 2 * n - 1])))
        i += 2 * n - 1
    return "\n".join(out) + "\n"


def _read_fd(fd):
    data = os.read(fd, 65536)
    if len(data) < 65536:
        return data
    chunks = [data]
    while True:
        chunk = os.read(fd, 65536)
        if not chunk:
            return b"".join(chunks)
        chunks.append(chunk)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    try:
        names = [f for f in os.listdir(in_dir) if f.endswith(".in")]
    except OSError:
        names = []
    if not names:
        # No input file: fall back to stdin/stdout for local runs.
        # (The grader always mounts one .in file and closes stdin.)
        try:
            data = _read_fd(0)
        except OSError:
            return
        if data.strip():
            os.write(1, solve_text(data).encode())
        return
    for name in names:
        fd = os.open(in_dir + "/" + name, os.O_RDONLY)
        data = _read_fd(fd)
        os.close(fd)
        result = solve_text(data).encode()
        try:
            fd = os.open(out_dir + "/" + name[:-3] + ".out",
                         os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o666)
        except FileNotFoundError:
            os.makedirs(out_dir, exist_ok=True)
            fd = os.open(out_dir + "/" + name[:-3] + ".out",
                         os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o666)
        while result:
            result = result[os.write(fd, result):]
        os.close(fd)


if __name__ == "__main__":
    main()
