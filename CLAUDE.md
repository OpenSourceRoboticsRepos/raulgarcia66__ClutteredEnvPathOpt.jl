# CLAUDE.md

## What this is

`ClutteredEnvPathOpt.jl` is the Julia library behind *Combinatorial Disjunctive Constraints for
Obstacle Avoidance in Path Planning* (R. Garcia, I. V. Hicks, J. Huchette, IROS 2023,
arXiv:2312.02016). The free space of the unit square minus polygonal obstacles is partitioned
(constrained Delaunay triangulation), the conflict graph of the partition is covered by bicliques
with a planar-separator-based recursive algorithm, and the cover gives an ideal "independent
branching" (IB) MIP formulation for assigning each footstep to a free region. The footstep
planner is a MIQCQP adapted from Deits & Tedrake (2014) and compares IB (merged or original
biclique cover) against a big-M formulation.

## Build

No upstream build or Docker files. The package is a plain Julia project (`Project.toml`, no
committed Manifest). Upstream depends on Gurobi (licensed), PyPlot, StatsPlots, etc.

Docker (replication):

```
docker build --progress=plain -t osrr/raulgarcia66__clutteredenvpathopt.jl:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/raulgarcia66__clutteredenvpathopt.jl:demo
```

## Run

- `docker/demo/run_demo.jl` (the image's default command): recomputes Table III (averages over
  the paper's 69 scenarios with 1, 2, 3 obstacles), the Table II formulation sizes derived from
  it, the scenario-47 example (Table I), then solves the scenario-47 footstep plan with the
  three methods using SCIP. Prints `[demo] RESULT: PASS|FAIL`. Environment variables:
  `DEMO_TIME_LIMIT`, `DEMO_SOLVE_SEEDS` (`none` skips solving), `DEMO_SOLVE_NOBS`,
  `DEMO_METHODS`, `DEMO_OUT_DIR`.
- Upstream experiment scripts: `test/finaltesting.jl` (`biclique_cover_merger_stats`,
  `solve_time_stats`, the 69 seeds `star_4 ∪ star_3 \ {119}`), written for interactive use
  with Gurobi and plot windows; not run as-is.

## Architecture

- `src/types.jl`: `LabeledGraph` wrapper around LightGraphs graphs.
- `src/separator.jl`: Lipton–Tarjan and fundamental-cycle planar separators, finite element
  graph (FEG) separator, `pp_expell` post-processing.
- `src/biclique.jl`: `find_biclique_cover` (recursive separator-based cover of the FEG
  complement / conflict graph), `biclique_merger`, validity checks.
- `src/obstacles.jl`: obstacle generation/reading (`gen_obstacle_from_file`), free-space
  partitions (`construct_graph`, `construct_graph_delaunay` via Triangulate.jl).
- `src/stepper.jl`: `solve_steps` MIQCQP (JuMP, PiecewiseLinearOpt sin/cos, SOC
  reachability, indicator trimming), `get_M_A_b` big-M data.
- `src/plotting.jl`: Plots.jl helpers.
- `test/obstacle files/Seed N.txt`: the obstacle scenarios (rational vertex coordinates).

## Docker

- `Dockerfile`: `julia:1.6.7-bullseye` (paper used Julia 1.6.1). Copies the package, runs
  `docker/patch_solvers.sh` on the copy (Gurobi -> SCIP for the MIQCQP, HiGHS for the
  big-M LPs, GLPK for Polyhedra) and replaces its `Project.toml` with `docker/Project.toml`
  (unused deps dropped, mid-2023 compat pins). Precompiles, then runs as non-root `demo`.
- `docker/demo/run_demo.jl`: headless demo (GR with `GKSwstype=100`, no plots written).
