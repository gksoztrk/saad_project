# Aircraft Landing Problem: MIP vs Constraint Programming

Scheduling aircraft landings on one or more runways, comparing Mixed-Integer Programming with Constraint Programming.

## About

Each plane has an earliest, target and latest landing time, and a penalty for landing before or after its target. Planes must also be separated by a minimum time that depends on the pair. The goal is to find the schedule with the lowest total penalty.

We modelled the problem in both paradigms and compared them on the 13 [OR-Library instances](https://people.brunel.ac.uk/~mastjjb/jeb/orlib/airlandinfo.html), which range from 10 to 500 planes.

Developed for the Analytical Decision Support Systems course, 2025/26.

## Features

- **MIP models** (SCIP) for single and multiple runways, using Big-M separation constraints
- **CP models** (CP-SAT) for single and multiple runways, using conditional constraints
- **Two single-runway CP variants:** a simple one based on pairwise ordering, and one with explicit landing positions, tested with 7 search strategies
- **Two multi-runway variants:** no separation between different runways, or a reduced separation
- **Experiment runner** that solves every instance with a 60-second limit per run and saves the results to CSV

## Results

Single runway, MIP against the simple CP model:

| Instance | Planes | Optimal cost | MIP time | CP time |
|---|---:|---:|---:|---:|
| airland1 | 10 | 700 | 0.29 s | 0.03 s |
| airland2 | 15 | 1480 | 0.52 s | 0.16 s |
| airland3 | 20 | 820 | 0.23 s | 0.12 s |
| airland4 | 20 | 2520 | 4.15 s | 0.19 s |
| airland5 | 20 | 3100 | 18.40 s | 1.34 s |
| airland6 | 30 | 24442 | 0.01 s | 0.02 s |
| airland7 | 44 | 1550 | 0.31 s | 0.13 s |
| airland8 | 50 | 1950 | 3.36 s | 1.70 s |

- Both approaches prove the same optimum on all eight instances, and CP is faster on seven of them.
- With a single runway, neither approach proves optimality within 60 seconds on `airland9` to `airland13` (100 to 500 planes).

**Known limitation:** `airland9` to `airland13` have fractional penalty costs, which the CP models truncate to integers. Their CP costs are therefore understated and can't be compared directly with the MIP costs.

All results are in [`results/`](results).

## Project structure

| Path | Purpose |
|---|---|
| `data/` | OR-Library instances (`.txt`) |
| `data_transform.py` | Converts the instances to Python modules in `data_dat/` |
| `mip_ortools.py` | MIP, single runway |
| `mip_ortools_multiple.py` | MIP, multiple runways |
| `cp_ortools.py` | CP, single runway (both variants) |
| `cp_ortools_mutiple.py` | CP, multiple runways |
| `helper_file.py` | Data loading and CP metrics |
| `run_experiments.py` | Runs all the experiments |
| `results/` | Recorded results |

## How to run

Requires Python 3 and [OR-Tools](https://developers.google.com/optimization) (checked with Python 3.12 and OR-Tools 9.15).

```bash
pip install ortools
python data_transform.py
python run_experiments.py
```

The results are written to `results/comparison_results.csv`. The full run takes a long time, because many of the larger runs use the whole 60 seconds. For a quick test, reduce the instance range at the bottom of `run_experiments.py`.

## Team

- Alexandre Costa
- Leonor Couto
- [gksoztrk](https://github.com/gksoztrk)
