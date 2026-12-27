"""Weighted sliding tile: exact least-cost solver (bucket A*).

Bucket A* over weighted Manhattan: moving tile t costs cost[t] and
changes the heuristic by +/-cost[t], so child f is parent f (toward
home) or f + 2*cost[t]; buckets are a list indexed by (f - h0) // 2.
Nodes carry code = blank | prev_blank << 4, whose neighbour row
excludes moving back; closed handling is lazy (first pop of a state
is at its least f).  Signed xor-mask tables give child state and
bucket choice in one lookup.  Parity decides unsolvable boards.
"""
import gc, os, sys

gc.disable()
_TAB = {}
_GOAL = [0, 0, 0, 0x87654321, 0x0FEDCBA987654321]


def _tables(k):
    n = k * k
    home_row = [0] + [(t - 1) // k for t in range(1, n)]
    home_col = [0] + [(t - 1) % k for t in range(1, n)]
    rows = [None] * 256
    for blank in range(n):
        r, col = divmod(blank, k)
        cand = []
        if r:
            cand.append(blank - k)
        if r < k - 1:
            cand.append(blank + k)
        if col:
            cand.append(blank - 1)
        if col < k - 1:
            cand.append(blank + 1)
        entries = []
        for nb in cand:
            base = (1 << (nb << 2)) | (1 << (blank << 2))
            if nb == blank - k:
                home, lim, sign = home_row, r, 1
            elif nb == blank + k:
                home, lim, sign = home_row, r, -1
            elif nb == blank - 1:
                home, lim, sign = home_col, col, 1
            else:
                home, lim, sign = home_col, col, -1
            xt = [t * base if t and sign * (home[t] - lim) >= 0
                  else ~(t * base) for t in range(n)]
            entries.append((nb, nb << 2, xt, nb | (blank << 4)))
        for prev in cand + [blank]:
            rows[blank | (prev << 4)] = [
                (nshift, xt, ccode)
                for nb, nshift, xt, ccode in entries if nb != prev]
    return rows


def solve_one(k, board, costs):
    """board: list of k*k ints (0=blank); costs[t-1] is tile t's cost."""
    inv = seen = state = shift = cell = 0
    blank = -1
    for t in board:
        if t:
            inv += (seen >> (t + 1)).bit_count()
            seen |= 1 << t
            state |= t << shift
        else:
            blank = cell
        shift += 4
        cell += 1
    if k == 4:
        if (inv + 4 - (blank >> 2)) & 1 == 0:
            return -1
    elif inv & 1:
        return -1
    goal = _GOAL[k]
    if state == goal:
        return 0
    rows = _TAB.get(k)
    if rows is None:
        rows = _TAB[k] = _tables(k)
    cost = [0] + costs
    if max(costs) > 65536:
        return _solve_big(k, rows, goal, state, blank, cost)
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
            if stack:
                stack.reverse()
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
                ct = cost[t]
                ng = g + ct
                if m >= 0:
                    child = state ^ m
                    if child == goal:
                        return ng
                    sapp((child, ccode, ng))
                else:
                    j = i + ct
                    try:
                        b = buckets[j]
                    except IndexError:
                        buckets += [None] * (j - len(buckets) + 64)
                        b = None
                    node = (state ^ ~m, ccode, ng)
                    if b is None:
                        buckets[j] = [node]
                    else:
                        b.append(node)


def _solve_big(k, rows, goal, state, blank, cost):
    # Heap A* fallback for costs too large to index bucket list.
    from heapq import heappop, heappush
    h = 0
    for cell in range(k * k):
        t = (state >> (4 * cell)) & 15
        if t:
            h += cost[t] * (abs(cell // k - (t - 1) // k)
                            + abs(cell % k - (t - 1) % k))
    best = {state: 0}
    pq = [(h, 0, state, blank | (blank << 4))]
    while pq:
        f, g, state, code = heappop(pq)
        if g != best.get(state):
            continue
        if state == goal:
            return g
        for nshift, xt, ccode in rows[code]:
            t = (state >> nshift) & 15
            m = xt[t]
            ct = cost[t]
            ng = g + ct
            child = state ^ m if m >= 0 else state ^ ~m
            if child not in best or ng < best[child]:
                best[child] = ng
                heappush(pq, (f if m >= 0 else f + 2 * ct, ng, child, ccode))


def solve_text(data):
    nums = list(map(int, data.split()))
    if not nums:
        return ""
    i = 1
    out = []
    append = out.append
    for _ in range(nums[0]):
        k = nums[i]
        i += 1
        n = k * k
        append(str(solve_one(k, nums[i:i + n], nums[i + n:i + 2 * n - 1])))
        i += 2 * n - 1
    return "\n".join(out) + "\n"


def main():
    data = sys.stdin.buffer.read()
    if data.strip():
        sys.stdout.write(solve_text(data))
        return
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    names = [f for f in os.listdir(in_dir) if f.endswith(".in")]
    if names:
        os.makedirs(out_dir, exist_ok=True)
        for name in names:
            with open(os.path.join(in_dir, name), "rb") as fh:
                result = solve_text(fh.read())
            with open(os.path.join(out_dir, name[:-3] + ".out"), "w") as fh:
                fh.write(result)


if __name__ == "__main__":
    main()
