# Numerical wind tunnel

Batched finite-volume Euler solvers on the GPU (NVIDIA Warp), used to compute the wave-drag tables that ship with
the program. Inviscid, perfect gas (gamma 1.4): MUSCL reconstruction with the van Albada limiter, SLAU2 flux with
the pressure dissipation speed capped at the speed of sound, four-stage local-time-step Runge-Kutta.

Requirements: Python 3.12, `numpy`, `scipy`, `warp-lang` (1.8.1 on older drivers, 1.20.1 otherwise), an NVIDIA GPU.
Run from this directory; the device argument is `cuda:0`.

| File | Purpose |
|---|---|
| `euler_body.py` | Solver for bodies of revolution (axisymmetric, or 3-D at incidence) |
| `euler_fin.py` | 3-D solver for fins on a cylinder (drag, or lift at incidence) |
| `verify_cones.py` | Cones against exact Taylor-Maccoll: 0.54 % mean, 17 cones, M 1.3-8 |
| `verify_fins.py`, `verify_fin_grid.py` | Fins against linear theory, grid convergence |
| `validate_tn3650.py` | Delta wings of NACA TN 3650: 17 % mean, 14 % low |
| `run_noses.py` | Nose matrix, 4000 cases (`low` M 0.8-1.2, `high` M 1.3-10) |
| `make_nose_table.py` | Builds `nose-wave-drag.csv` (resource) and the raw copy `paper/data/csv/nwt_nose_wave_drag.csv` |
| `run_boattails.py`, `run_curved_boattails.py` | Boattail matrix, 350 + 700 cases (`paper/data/csv/nwt_*_boattails.csv`) |
| `verify_boattails.py` | 48 random bodies off the boattail grid, the held-out check of the table |

A table is used only for the inviscid pressure drag. Friction, base pressure and flow separation come from the
program's other models.
