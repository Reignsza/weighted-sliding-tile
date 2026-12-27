"""Weighted Sliding Tile Blitz: least-cost exact solver.

Bucket A* over the weighted Manhattan heuristic.  Moving tile t costs
cost[t] and changes the heuristic by exactly +/-cost[t], so a child's
f is either the parent's f (tile moves toward home) or f + 2*cost[t].
Same-f children stay on the current bucket's stack; other children go
to a dict of future buckets keyed by f.

Closed handling is lazy: buckets are drained in nondecreasing f, and
every child is pushed at f >= its parent's f, so the first time a
state is popped its f (hence its g, since h(state) is fixed) is the
least it will ever be pushed with.  Later duplicates are skipped via
the closed set, with no best-g dict to maintain per child.

State is packed 4 bits per cell into one int (blank = 0 nibble).
Unsolvable boards are answered by the parity rule.
"""
import os
import sys
from heapq import heappush, heappop


def _tables(k):
    n = k * k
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
    # dist[t][c]: Manhattan distance of tile t (home cell t-1) at cell c
    dist = [None]
    for t in range(1, n):
        hr, hc = divmod(t - 1, k)
        dist.append([abs(c // k - hr) + abs(c % k - hc) for c in range(n)])
    goal = 0
    for c in range(n - 1):
        goal |= (c + 1) << (4 * c)
    # per blank cell: (neighbour cell, its bit shift, mask of tiles that
    # move toward home when sliding from that neighbour into the blank)
    nbtab = []
    for blank in range(n):
        row = []
        for nb in neigh[blank]:
            mask = 0
            for t in range(1, n):
                if dist[t][blank] < dist[t][nb]:
                    mask |= 1 << t
            row.append((nb, nb << 2, mask))
        nbtab.append(tuple(row))
    return tuple(nbtab), dist, goal


_TAB = {3: _tables(3), 4: _tables(4)}


def solve_one(k, board, costs):
    """board: list of k*k ints (0=blank); costs[t-1] is tile t's move cost."""
    nbtab, dist, goal = _TAB[k]
    inv = 0
    seen = 0
    blank = -1
    state = 0
    h = 0
    for c, t in enumerate(board):
        if t:
            inv += (seen >> (t + 1)).bit_count()
            seen |= 1 << t
            state |= t << (4 * c)
            h += costs[t - 1] * dist[t][c]
        else:
            blank = c
    if k % 2 == 0:
        if (inv + k - blank // k) % 2 == 0:
            return -1
    elif inv % 2:
        return -1
    if state == goal:
        return 0

    cost = [0] + costs
    closed = set()
    closed_add = closed.add
    stack = [(state, blank, 0)]
    buckets = {h: stack}
    buckets_get = buckets.get
    keys = [h]
    f = h
    while True:
        while not stack:
            buckets.pop(f, None)
            f = heappop(keys)
            stack = buckets_get(f)
            if stack is None:
                stack = []
        state, blank, g = stack.pop()
        if state in closed:
            continue
        closed_add(state)
        if state == goal:
            return g
        bshift = blank << 2
        for nb, nshift, tmask in nbtab[blank]:
            t = (state >> nshift) & 15
            child = state ^ (t << nshift) ^ (t << bshift)
            if child in closed:
                continue
            ct = cost[t]
            ng = g + ct
            if (tmask >> t) & 1:
                if child == goal:
                    return ng
                stack.append((child, nb, ng))
            else:
                nf = f + ct + ct
                b = buckets_get(nf)
                if b is None:
                    buckets[nf] = [(child, nb, ng)]
                    heappush(keys, nf)
                else:
                    b.append((child, nb, ng))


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
        out.append(str(solve_one(k, nums[i:i + n], nums[i + n:i + 2 * n - 1])))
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
