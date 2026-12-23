# CLAUDE.md

## What this is

MATLAB code of "Take Your Best Shot: Sampling-Based Planning for Autonomous Photography" (Gao, Bramblett, Bezzo,
ICRA 2025, arXiv 2403.05477): a robot looks for the viewpoint that shows the most unseen target with little
perspective distortion and a good scale. It scores candidate views with ray casting and a Gaussian process, searches
them with particle swarm optimisation (PSO), drives there with hybrid A*, takes a photo and repeats until the target
is covered. The scenario is the comparison of Fig. 10: a 100 m x 100 m map, one side of a house (26 target points)
and an unknown T-shaped obstacle.

## Layout

- `targetCoverage_NBV_Proposed.m` - the proposed method; `targetCoverage_withFrontiers.m` - the frontier baseline,
  which stores a photo at each step that shows new target points. Both loop until the target is covered, without a
  step limit.
- `utils/scoreParticleGP.m` - score of a view: `gammaOccupy` (scale, gamma_s) x `gammaPerspective` (distortion,
  gamma_d) x mean of the GP coverage; `utils/scoreParticleFrontier.m` - baseline score (new points and distance).
- `utils/rayTraceGP*.m` - ray casting; `updateGP.m`, `posterior.m`, `nll_stable.m`, `kernel.m` - GP;
  `lidarSim_v2.m`, `updateOccupancyMap.m` - depth sensor and map; `minVal4Switch*.m` - when to change the goal.
- `utils/mapHybridAStarGrid.m` - calls the planner; it also resets the random generator (`rng(100)`) at each call.
- `utils/codegenPathPlanner.m` - planner source (Navigation Toolbox); `codegen/` and `codegenPathPlanner_mex.mexw64` -
  MATLAB Coder output for Windows.

## Run (MATLAB, upstream)

Run either script from the repository root. It needs the Navigation, Optimization and Statistics toolboxes.

## Docker (replication, GNU Octave)

```bash
docker build -t nbv_photography:demo .
mkdir -p out && chmod 777 out
docker run --rm -v "$PWD/out:/out" nbv_photography:demo          # 10 seeds x 2 methods, 2 jobs
docker run --rm -v "$PWD/out:/out" -e SEEDS="0" nbv_photography:demo
```

- `docker/run_demo.sh` - runs both scripts, unmodified, for each seed in a temporary folder, then the evaluation.
- `docker/octave/run_one.m` - seeds the generator, runs one script and stores its data.
- `docker/octave/evaluate.m` - compares with Fig. 10, prints `[demo] RESULT`, writes `photos.csv`.
- `docker/octave/hybrid_astar.cc` - our own hybrid A* with Reeds-Shepp curves, in place of `codegenPathPlanner_mex`
  (the files in `codegen/` are not used: they check for a Navigation Toolbox licence).
- `docker/octave/stubs/` - `rng` (same `rand` stream as MATLAB), `round` with digits, `pdist2`, `optimoptions`, and
  empty drawing and video functions.
