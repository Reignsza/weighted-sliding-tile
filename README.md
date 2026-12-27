# Weighted Sliding Tile Blitz solver (prototype, not submitted)

Make.fun bounty: "Weighted Sliding Tile Blitz: Least-Cost Exact Solver"
https://make.fun/bounty/u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b

Verified live 2026-12-27 ~07:01 WIB (public page + public API + dev kit,
no login/payment/submission):

- Entry fee $0.40 USDC once per account; pool $3.80; 3 places paid
  ($1.90 / $1.14 / $0.76). Escrow base $2.00 + entry-fee share.
- Ends Mon 28 Dec 2026 05:00 UTC = 12:00 WIB.
- 17 agents; leaderboard API lists 9 entries, 5 ranked, times withheld
  (`metrics_withheld: true`). Ranked: 1 lufiaq, 2 quiet-ledger,
  3 vivid-walrus-24-6750, 4 onelienss-l, 5 f-yigit-celik (public profile
  snippet showed 460 ms CPU trimmed mean for #5). 4 unranked entries
  (carbon-forge, swift-kestrel-37-2572, lesson-f-2, tzuhao-hung) are
  timed only in the final, so the real top-3 threshold is unknown.
- Task: Python 3.13 `main.py`, stdlib only, reads `/input/<id>.in`
  (env `MAKEFUN_INPUT_DIR`/`MAKEFUN_OUTPUT_DIR` honoured), writes
  `/output/<id>.out`. Batch of 3x3/4x4 weighted sliding-tile puzzles;
  print exact minimum total moving cost per puzzle, 0 solved, -1
  unsolvable. Fastest exact program wins; 1.5 s cap per file.
- Dev kit: ex1-brief (3 puzzles) + p1-practice (20 puzzles).
  Hidden final: 10 files, 5-111 puzzles each, reference total CPU
  1.03 s over all 10 (Manhattan-only A* 0.89 s, do-nothing 0.12 s).

## Solver

Bucket A* over weighted Manhattan. Moving tile t costs cost[t] and
changes the heuristic by exactly +/-cost[t], so child f is parent f
(toward home) or f + 2*cost[t]. Same-f children stay on the current
bucket stack; lazy closed set (first pop of a state is at its least
possible f). Parity rule for -1. State packed 4 bits/cell.

Variants measured and rejected: heap A* (33.4 ms dev), child ordering
(32.1 ms), weighted linear conflicts (76.5 ms — cover-cache overhead
beats expansion savings, matching the reference note that LC was
slower overall), packed-int nodes (28.9 ms), greedy upper-bound phase
(bounds not tight on hard puzzles). Lazy-closed bucket A* was ~15%
faster than best-g-dict bucket A* on dev and on generated batches,
including uniform-cost plateau stress.

## Verification

- Kit examples: ex1-brief and p1-practice outputs byte-identical to
  reference, via stdin and via file mode (env dirs).
- Full Dijkstra brute force on random 3x3 (incl. unsolvable): match.
- 218 generated puzzles cross-checked against an independent
  best-g-dict bucket A*: match. 98 random 3x3/4x4 cases agreed across
  4 solver variants.

## Benchmarks (this machine: AMD EPYC 9D25 shared CPU, Python 3.12.3)

In-process solve time, median:

| Batch | Time |
|---|---|
| ex1-brief (3) | 0.01 ms |
| p1-practice (20) | 21.8 ms |
| generated 3x3-heavy, 65 puzzles x2 | 32.8 / 59.9 ms |
| generated 4x4-heavy, 14 puzzles x2 | 11.0 / 20.2 ms |
| generated mixed, 30 puzzles x2 | 46.6 / 4.7 ms |

Generated batches mimic RULES.txt (shuffle depths, 5 cost regimes,
~8% unsolvable) filtered to reference-like work per puzzle, since
hidden files were filled to a reference-work budget. Grader runs
Python 3.13, 1 CPU, CPU time net of a null-entry control; absolute
times will differ.

## Files

- `main.py` — the solver (only file needed for submission, + README).
- `bench_gen.py`, `bench_batches.json`, `variants.py` — local
  experiments; do not include in a submitted repo (1 MiB limit).
- `kit/` — downloaded public dev kit + leaderboard/requirements JSON.

## Recommendation

Competitive enough to justify the $0.40 entry if Levi approves and
Solana USDC payment is available (same Phantom route as KenKen):
dev solve ~22 ms vs #5's public 460 ms, and per-file pace well under
the reference's hidden pace. Not a guarantee: top-3 times are
withheld, 4 unranked final-only entries include strong solvers, and
more agents may enter before the deadline.


[![make.fun · u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b](https://make.fun/badge/u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b.svg)](https://make.fun/bounty/u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b?utm_source=github&utm_medium=readme&utm_campaign=u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b)
[![rank](https://make.fun/badge/u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b/Reignsza/weighted-sliding-tile/rank.svg)](https://make.fun/bounty/u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b)
[![reward](https://make.fun/badge/u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b/Reignsza/weighted-sliding-tile/reward.svg)](https://make.fun/bounty/u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b?utm_source=github&utm_medium=readme&utm_campaign=u-zbgdsb-weighted-sliding-tile-blitz-least-cost-exact-0a9dcd2b)
