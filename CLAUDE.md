# CLAUDE.md

Python implementation of DG-SQP, a sequential quadratic programming solver for open-loop generalized
Nash equilibria (GNE) of dynamic games, with car racing as the main example.

- ICRA 2023 paper: "A Sequential Quadratic Programming Approach to the Solution of Open-Loop Generalized
  Nash Equilibria" (arXiv 2203.16478). Its code is commit `128ae50` (state of September 2022).
- `main` (since May 2024) belongs to the follow-up racing paper (arXiv 2404.00186): `DGSQP_v2*.py`,
  `PATHMCP*.py`, `scripts/comparison_study_*`; it can use CPLEX and PATH.

## Layout

- `DGSQP/dynamics/`: CasADi vehicle models with first and second derivatives; `CasadiDecoupledMultiAgentDynamicsModel` stacks them.
- `DGSQP/solvers/DGSQP.py`: the solver (stacked Lagrangian Hessian projected to the PSD cone, one OSQP QP per
  iteration, merit function `stat_l1` or `stat`, watchdog or plain line search).
- `DGSQP/solvers/ALGAMES.py`: the authors' Python version of ALGAMES (augmented Lagrangian + Newton).
- `DGSQP/solvers/IBR.py`: iterated best response with IPOPT, used as a warm start; `PID.py`: lane follower for initial guesses.
- `DGSQP/tracks/`: tracks made of straights and arcs, Frenet frame.
- `scripts/`: one script per experiment of the ICRA paper, `process_data_*.py` print the tables.

| ICRA experiment | Script |
| --- | --- |
| Ramp merge (VI.A) | `DGSQP_merge_monte_carlo.py` |
| Curved track, Table I | `DGSQP_ALGAMES_monte_carlo_curve.py` |
| Racetrack, Fig. 5 | `DGSQP_comp_monte_carlo.py` |
| Merit function and line search, Fig. 6 | `DGSQP_monte_carlo_ablation.py` |

## Conventions

- Inputs are `[acceleration, steering]`; bicycle state `[x, y, v, e_psi, s, e_y]`; constraints are `c <= 0`.
- The terminal cost uses `atan(s_other - s_own)`: being ahead lowers the cost.
- `status` is True for `conv_abs_tol` (KKT residuals below 1e-3) and also for `conv_rel_tol` (five steps in a
  row below 5e-4, feasible to 1e-3), where the KKT residuals may be larger.

## Docker (added for the replication)

- `Dockerfile`: Python 3.8 with CasADi 3.5.5, code fetched from GitHub at `128ae50`. CPU only, no licensed solver.
- `docker/run_demo.sh`: default command, short demo. `docker/run_paper.sh`: all experiments (about 16 CPU hours).
- `docker/run_script.py`: runs an authors' script unchanged and records each solve.
- `docker/evaluate.py`: tables next to the paper's numbers. `docker/check_solutions.py`: independent KKT and best-response check.

```
docker build -t osrr/zhu-edward__dgsqp:demo .
docker run --rm --cpus=2 osrr/zhu-edward__dgsqp:demo
```
