# Agricultural Robot MPC

MATLAB simulations of predictive path following on variable terrain. The study compares nominal MPC, fixed robustness margins and online selection from a family of operating envelopes, then uses the controllers in coverage missions.

## Getting started

MATLAB with Control System, Robust Control, Optimization and Parallel Computing toolboxes. Full field missions also require the original field image and row geometry under data/farm.

Run from the repository root:

```sh
cd code
matlab -batch "run_all('fast')"
```

## Project structure

`code/covConfig.m` contains settings. `code/vehicle`, `mpc`, `terrain`, `sim` and `farm` contain the models and controllers. `code/experiments` runs comparisons; `diagrams/` contains architecture sources.

## Configuration

Set terrain and vehicle parameters in `code/covConfig.m`. Full field missions require the original field image and row geometry under `data/farm`. `legacy/` preserves four earlier graph-coverage implementations; run each from its own directory with its original local inputs.
