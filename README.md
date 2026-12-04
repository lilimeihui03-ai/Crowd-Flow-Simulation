# Crowd Flow Simulation

This project explores pedestrian evacuation and congestion near exits. It includes a Python simulation with individual pedestrians and smoothed particle hydrodynamics (SPH) density estimates, plus an OpenFOAM case that models the crowd as a continuous density field.

![Four simulated pedestrian density maps at 0, 12, 48, and 60 seconds. A queue forms near the doorway at 12 seconds.](figures/evacuation-density.png)

*Density snapshots from the [portfolio demonstration](https://sites.google.com/view/melanie-li/crowd-evacuation-simulation). The OpenFOAM case included here is a separate two-exit room configuration.*

## Python simulation

From the repository root, use Python 3 with NumPy and Matplotlib. A desktop Matplotlib backend is needed for the interactive windows.

```sh
python -m pip install -r python/requirements.txt
python python/main.py
```

- [`python/main.py`](python/main.py) opens the research-group simulation with its default room and population.
- [`python/experiment.py`](python/experiment.py) compares exit widths across multiple seeds. Run `python python/experiment.py --help` to see the settings. It writes CSVs and a plot to `python/experiment_results/`.
- [`python/crowd_evacuation_sim.py`](python/crowd_evacuation_sim.py) is a self-contained interactive demonstration with its own room and parameters.

## OpenFOAM case

The packaged case uses a 20 m × 10 m room with two exits and a circular obstacle. It includes the original initial-field templates, Gmsh geometry, solver source, and scripts for mesh generation, initialization, and simulation. Use Ubuntu or WSL with **OpenFOAM Foundation 13**, Gmsh, and Python 3. Use ParaView to view the results.

![Density maps from the two-exit OpenFOAM case at 0, 10, 18, and 60 seconds. The crowd splits around the obstacle and moves toward both exits.](figures/two-exit-density.png)

*Cell density from the [OpenFOAM Foundation 13 rerun](https://github.com/lilimeihui03-ai/Crowd-Flow-Simulation/actions/runs/47429176997), with the same color scale across all four snapshots.*

```bash
source /opt/openfoam13/etc/bashrc
cd openfoam
bash solver/Allwmake
bash run.sh
```

See the [OpenFOAM case guide](openfoam/README.md) for the model equations, step-by-step commands, and verification history. The custom solver is derived from OpenFOAM and retains its original [license](openfoam/LICENSE) and [notices](openfoam/NOTICE).
