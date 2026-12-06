# Rubik's Cube Solver — make.fun bounty entry

A from-scratch Kociemba two-phase solver for the
["Build the best Rubik's Cube solver, 6 December 2026"](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
bounty on [make.fun](https://make.fun).

## What it does

`main.ts` (Node 22, no dependencies, no network, no clock reads) reads ten
scrambled cubes from `$MAKEFUN_INPUT_DIR/<id>/cube.txt` — 54-letter Kociemba
facelet strings — and writes a solving move string to
`$MAKEFUN_OUTPUT_DIR/<id>/solution.txt` for each, inside one 60-second wall
budget for the whole set. Every solution is verified by replay before it is
written, and every search is bounded by a fixed node count, never by wall
time, so two runs on the same set produce byte-identical output.

## Method

1. **Cubie model, derived from geometry.** The six face turns are computed
   at startup from the cube's 3D geometry: each facelet gets a 3D position
   and an outward normal, a clockwise face turn rotates the facelets on
   that layer by −90° about the face axis, and the resulting facelet
   permutation is read back as corner/edge permutations and orientations.
   No move table is copied in from anywhere.
2. **Coordinates.** Corner twist (2187), edge flip (2048), UD-slice
   combination (495); corner permutation (40320), U/D-edge permutation
   (40320) and middle-edge permutation (24). Every move table is computed
   at startup from representative cubes.
3. **Pruning tables, built once by BFS.** Twist × slice and flip × slice
   (phase 1); corner-perm × middle-edges and edge-perm × middle-edges
   (phase 2).
4. **Search.** One depth-first phase-1 enumeration to depth 12 collects
   every distinct subgroup cube with its shallowest phase-1 path. The
   candidates are ranked by their lower bound on the total length and each
   is solved with the shortest phase-2 search that can still beat the best
   total found so far. A per-cube node budget caps the work; if it is
   spent, a first-solution search at length 22 guarantees an answer.

## Results (measured locally)

- Practice set (kit's `practice/`): **10/10 solved, 19.8 moves on average,
  score 663,744** — above the house baseline two-phase 1.0.0, which scores
  585,405 on the same set (21.7 moves on average).
- 20 freshly drawn random scrambles (16–18 moves): **20/20 solved, 20.0
  moves on average, score 656,237**; a second run produced byte-identical
  output (deterministic).
- Runtime on the practice set: ~14 s locally, inside the 60 s wall budget.

## Run it

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## License

MIT — see `LICENSE`.
