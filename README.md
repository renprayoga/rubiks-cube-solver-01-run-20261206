# Rubik's Cube Solver — make.fun bounty entry

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/renprayoga/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/renprayoga/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

One dependency-free Node program for the [make.fun bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206). It answers a full set of ten scrambled 3×3×3 cubes in a single run and writes a move string for each, as short as it can find in the half-turn metric.

## Running it

```sh
node main.ts
```

It reads `/input/<id>/cube.txt` (or `$MAKEFUN_INPUT_DIR`) and writes `/output/<id>/solution.txt` (or `$MAKEFUN_OUTPUT_DIR`). Nothing is installed and nothing is read from the network; the whole run is deterministic, so running it twice produces byte-identical outputs.

## Method

This is a from-scratch implementation of Kociemba's two-phase algorithm:

- **Phase one** moves the cube into H = ⟨U, D, R2, L2, F2, B2⟩, where every corner and edge is oriented and the middle-slice edges are home. **Phase two** finishes the cube using only the ten moves that stay inside H.
- Both phases are IDA* searches over exact pruning tables (slice×twist, slice×flip, slice×corner-perm, slice×edge-perm), built at startup by breadth-first search from the six quarter turns. No lookup data is shipped, so the repository is 31 KB.
- For a target total T the solver walks the phase-one depth upward and, at exactly that depth, hands each prefix already in H to a phase-two search with T−d1 moves left. Trying phase two at every H-node of an open search backfires — a shallow H-node leaves about 17 moves of phase-two room and one such call can burn millions of nodes — so the attempt is pinned to a single depth, where the remaining depth is small and the call is cheap.
- A fast pass first secures a solution of at most 22 moves. A shortening loop then tries best−1, best−2, …; a depth that exhausts with no solution proves the best is two-phase optimal for that view. The loop repeats on twelve symmetric views (three axes, inverse, mirror), each an independent draw that is often a move shorter, and every candidate is replayed on the original cube before it is accepted.
- The phase-one hot loop keeps only (twist, flip, slice, corner-perm) as table lookups; the edge permutation is recovered by replaying the move path at H-nodes only. All searches stop on a fixed node count, never on the clock.

## Practice set

Measured with the kit's own scorer on the practice set (scramble lengths 16–18, pars 14–16):

| cube | length | par | points |
|------|-------:|----:|-------:|
| i001 | 19 | 16 | 767.3 |
| i002 | 20 | 14 | 592.0 |
| i003 | 20 | 15 | 650.0 |
| i004 | 19 | 14 | 634.3 |
| i005 | 19 | 16 | 767.3 |
| i006 | 19 | 14 | 634.3 |
| i007 | 20 | 16 | 712.0 |
| i008 | 18 | 15 | 755.6 |
| i009 | 19 | 15 | 698.6 |
| i010 | 16 | 15 | 903.1 |

**Score: 711,462 / 1,000,000**, above the house baseline (two-phase 1.0.0 scores 585,405 on the same set). The whole set takes about 30 s on one CPU. A solved cube gets an empty solution; a malformed `cube.txt` gets an empty solution in valid format, and one bad instance never stops the run.

## License

MIT — see [LICENSE](LICENSE).
