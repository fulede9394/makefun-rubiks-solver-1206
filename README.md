# Rubik's Cube Solver — make.fun bounty

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/fulede9394/makefun-rubiks-solver-1206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/fulede9394/makefun-rubiks-solver-1206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

Entry for the [make.fun bounty: Build the best Rubik's Cube solver, 6 December 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206).

## Solver

`main.ts` (Node 22, stdlib only) is a from-scratch two-phase solver: its own cubie model, its own BFS pruning tables (corner twist, edge flip, UD-slice for phase 1; corner, UD-edge and slice permutations for phase 2), and total-length iterative deepening over phase-1 hits — for each target total T, each phase-1 hit is tried with phase 2 capped at exactly T minus the phase-1 depth, so the first T that yields a solution is minimal. Search effort is measured in nodes only, never wall clock, so two runs write byte-identical outputs.

## Practice result

Local grade on the kit practice set (10 cubes): **588,154** vs the house baseline (two-phase 1.0.0) **564,967** — mean 21.7 moves, all 10 solved, ~15 s of the 60 s wall.

## Run

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Reads each `<input>/<id>/cube.txt` (54-letter facelet string, Kociemba order) and writes `<output>/<id>/solution.txt` (space-separated moves in the half-turn metric).
