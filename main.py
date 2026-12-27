"""Weighted Sliding Tile Blitz: least-cost exact solver.

Bucket A* over the weighted Manhattan heuristic.  Moving tile t costs
cost[t] and changes the heuristic by exactly +/-cost[t], so a child's
f is either the parent's f (tile moves toward home) or f + 2*cost[t].
Buckets are a list indexed by (f - h0) // 2: toward children stay on
the current bucket's stack, away children go to bucket i + cost[t],
and the scan pointer i only moves forward.

Two prunings make the inner loop cheap:

- The node carries a code = blank | prev_blank << 4, and the neighbour
  row for that code already excludes the move back to prev_blank, so
  the guaranteed-duplicate parent state is never generated.
- Closed handling is lazy (no per-child closed/best-g check): buckets
  drain in nondecreasing f and every child is pushed at f >= its
  parent's f, so the first pop of a state is at its least possible f
  (hence least g, as h(state) is fixed); later duplicates are skipped
  at pop time via the closed set.

State is packed 4 bits per cell into one int (blank = 0 nibble).  Each
directed edge blank<-nb has a table xt[t]: the xor mask that slides
tile t into the blank, signed positive when that move takes t toward
home and bitwise-complemented (negative) when it takes t away, so one
table lookup gives both the child state and the bucket choice.
Unsolvable boards are answered by the parity rule.
"""
import gc
import os
import sys

gc.disable()

_TAB = {}


def _tables(k):
    n = k * k
    # dist[t][c]: Manhattan distance of tile t (home cell t-1) at cell c
    dist = [None]
    for t in range(1, n):
        hr, hc = divmod(t - 1, k)
        dist.append([abs(c // k - hr) + abs(c % k - hc) for c in range(n)])
    neigh = []
    for c in range(n):
        r, col = divmod(c, k)
        nb = []
        if r:
            nb.append(c - k)
        if r < k - 1:
            nb.append(c + k)
        if col:
            nb.append(c - 1)
        if col < k - 1:
            nb.append(c + 1)
        neigh.append(nb)
    # rows[code], code = blank | prev_blank << 4 (prev_blank = blank for
    # the start node, which excludes nothing): entries (neighbour shift, signed xor table, child code)
    # for every neighbour except prev_blank.  Only codes reachable in
    # search are filled.
    rows = [None] * 256
    for blank in range(n):
        entries = []
        for nb in neigh[blank]:
            base = (1 << (nb << 2)) | (1 << (blank << 2))
            xt = tuple(t * base if 0 < t < n
                       and dist[t][blank] < dist[t][nb]
                       else ~(t * base) for t in range(16))
            entries.append((nb, nb << 2, xt, nb | (blank << 4)))
        for prev in neigh[blank] + [blank]:
            rows[blank | (prev << 4)] = tuple(
                (nshift, xt, ccode)
                for nb, nshift, xt, ccode in entries if nb != prev)
    goal = 0
    for c in range(n - 1):
        goal |= (c + 1) << (4 * c)
    tab = (rows, goal)
    _TAB[k] = tab
    return tab


def solve_one(k, board, costs):
    """board: list of k*k ints (0=blank); costs[t-1] is tile t's move cost."""
    tab = _TAB.get(k)
    if tab is None:
        tab = _tables(k)
    rows, goal = tab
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
    elif inv & 1:
        return -1
    if state == goal:
        return 0

    cost = [0] + costs
    if max(costs) > 65536:
        # Bucket indices would be too sparse for a list; same search
        # with dict buckets.  (Brief costs are <= 1000.)
        return _solve_dict(rows, goal, state, blank, cost)
    closed = set()
    closed_add = closed.add
    stack = [(state, blank | (blank << 4), 0)]
    buckets = [None] * 256
    buckets[0] = stack
    i = 0
    while True:
        while not stack:
            i += 1
            stack = buckets[i]
        sapp = stack.append
        spop = stack.pop
        while stack:
            state, code, g = spop()
            if state in closed:
                continue
            closed_add(state)
            for nshift, xt, ccode in rows[code]:
                t = (state >> nshift) & 15
                m = xt[t]
                if m >= 0:
                    child = state ^ m
                    if child == goal:
                        return g + cost[t]
                    sapp((child, ccode, g + cost[t]))
                else:
                    child = state ^ ~m
                    ct = cost[t]
                    j = i + ct
                    try:
                        b = buckets[j]
                    except IndexError:
                        buckets += [None] * (j - len(buckets) + 64)
                        b = None
                    if b is None:
                        buckets[j] = [(child, ccode, g + ct)]
                    else:
                        b.append((child, ccode, g + ct))


def _solve_dict(rows, goal, state, blank, cost):
    closed = set()
    closed_add = closed.add
    stack = [(state, blank | (blank << 4), 0)]
    buckets = {0: stack}
    buckets_get = buckets.get
    i = 0
    while True:
        while not stack:
            buckets.pop(i, None)
            i = min(buckets)
            stack = buckets[i]
        sapp = stack.append
        spop = stack.pop
        while stack:
            state, code, g = spop()
            if state in closed:
                continue
            closed_add(state)
            for nshift, xt, ccode in rows[code]:
                t = (state >> nshift) & 15
                m = xt[t]
                if m >= 0:
                    child = state ^ m
                    if child == goal:
                        return g + cost[t]
                    sapp((child, ccode, g + cost[t]))
                else:
                    child = state ^ ~m
                    ct = cost[t]
                    j = i + ct
                    b = buckets_get(j)
                    if b is None:
                        buckets[j] = [(child, ccode, g + ct)]
                    else:
                        b.append((child, ccode, g + ct))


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


def main():
    data = sys.stdin.buffer.read()
    if data.strip():
        sys.stdout.write(solve_text(data))
        return
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    if os.path.isdir(in_dir):
        names = sorted(f for f in os.listdir(in_dir) if f.endswith(".in"))
        if names:
            os.makedirs(out_dir, exist_ok=True)
            for name in names:
                with open(os.path.join(in_dir, name), "rb") as fh:
                    result = solve_text(fh.read())
                with open(os.path.join(out_dir, name[:-3] + ".out"),
                          "w") as fh:
                    fh.write(result)


if __name__ == "__main__":
    main()
