# Rubik's Cube Solver — make.fun bounty entry

A fast, deterministic 3×3 Rubik's Cube solver in a single TypeScript file,
written from first principles for the make.fun bounty
"Build the best Rubik's Cube solver, 6 December 2026"
(`rubiks-cube-solver-01-run-20261206`).

## How it runs

```
node /bot/main.ts
```

- Reads `/input/<id>/cube.txt` — a 54-letter facelet string in Kociemba
  order (U, R, F, D, L, B) — for every cube directory in `/input`.
- Writes `/output/<id>/solution.txt` — the moves, whitespace-separated,
  in half-turn metric (`U`, `U2`, `U'` each count as one move).
- Pure TypeScript/JavaScript, no dependencies, no network, no wall clock:
  every search budget is a counted number of nodes, so two runs write
  byte-identical output. One program solves 10 cubes in ~20 seconds
  locally (limit: 60 seconds, 1 CPU, 512 MB).

## Method

Kociemba two-phase search, implemented from scratch:

- **Phase 1** — IDA* over twist (3⁷), flip (2¹¹) and UD-slice (C(12,4)),
  each with its own breadth-first pruning table, reaching the subgroup G1
  (all pieces oriented, middle-layer edges in the middle layer).
- **Phase 2** — IDA* over corner permutation, UD-edge permutation and
  middle-edge permutation with the 10 moves U, D, R2, L2, F2, B2.
- For each phase-1 depth, several phase-1 solutions are collected and
  phase 2 is tried on the most promising first (lowest phase-2 heuristic);
  the shortest total wins. Longer phase-1 depths are tried too, since a
  longer phase 1 can give a shorter total.
- If the result is still long, the cube is also solved from its inverse
  state and the shorter of the two solutions is kept.
- A cube that resists the normal node budgets is retried with a much
  larger one, and the program never throws: an unsolved cube gets an
  empty solution so the run still completes and the other cubes keep
  their solutions.

## Local test results

Tested on 60 random 16–18 move scrambles (three seeds, 20 cubes each),
verified with an independent facelet-level replay harness (`test.mjs`,
not part of this repo):

| seed | solved | avg solution | avg scramble | score / 1,000,000 | time / 10 cubes |
|------|--------|--------------|--------------|-------------------|-----------------|
| 12345 | 20/20 | 20.35 | 17.15 | 663,648 | ~20 s |
| 777   | 20/20 | 19.85 | 17.30 | 688,532 | ~20 s |
| 2026  | 20/20 | 20.90 | 16.95 | 622,371 | ~17 s |

Mean solution length ≈ 20.4 moves vs the scramble's ≈ 17.1 (the score
rewards beating `par = scramble length − 2`, so shorter is better).
Determinism verified: two runs on the same input write byte-identical
`solution.txt` files. Edge cases: a solved cube yields an empty
solution; a single `U` scramble yields `U`.

## Files

- `main.ts` — the whole solver (26 KB).
- `LICENSE` — MIT.
- `.makefun/owner.json` — the entrant's Solana wallet.
