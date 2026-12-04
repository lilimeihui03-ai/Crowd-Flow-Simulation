# Crowd Flow Simulation

This portfolio repository documents a two-exit evacuation case and Python crowd-simulation demos. The OpenFOAM case uses a Foundation 13 port of `crowdCentralFoam` from [Dr. Jingyi Zeng’s lab repository](https://github.com/JingyiZeng/crowd-simulation), which requires GitHub access. The lab’s [room-evacuation example](https://github.com/JingyiZeng/crowd-simulation#room-evacuation-example) uses a single doorway and a corridor. The case in this repository uses two exits around a circular obstacle.

## Earlier single-exit preview

![Four density snapshots of the single-doorway room and corridor at 0, 12, 48, and 60 seconds.](figures/evacuation-density.png)

*This figure shows the earlier single-exit example featured on the [portfolio page](https://sites.google.com/view/melanie-li/crowd-evacuation-simulation).*

## Python simulation

These SPH demos estimate density from individual pedestrians and have their own entry points. From the repository root, use Python 3 with NumPy and Matplotlib. A desktop Matplotlib backend is needed for the interactive windows.

```sh
python -m pip install -r python/requirements.txt
python python/main.py
```

- [`python/main.py`](python/main.py) opens the interactive SPH simulation with its default room and population.
- [`python/experiment.py`](python/experiment.py) compares exit widths across multiple seeds. Run `python python/experiment.py --help` to see the settings. It writes CSVs and a plot to `python/experiment_results/`.
- [`python/crowd_evacuation_sim.py`](python/crowd_evacuation_sim.py) is a self-contained interactive demonstration with its own room and parameters.

## OpenFOAM case

The two-exit case uses a 20 m × 10 m room with a circular obstacle and an initial population of 15. The repository includes the initial-field templates, Gmsh geometry, Foundation 13 solver port, and scripts for mesh generation and initialization. Use Ubuntu or WSL with **OpenFOAM Foundation 13**, Gmsh, and Python 3. Use ParaView to view the results.

![Density maps from the two-exit OpenFOAM case at 0, 10, 18, and 60 seconds. The crowd splits around the obstacle and moves toward both exits.](figures/two-exit-density.png)

*Cell density at 0, 10, 18, and 60 seconds from the [two-exit OpenFOAM Foundation 13 rerun](https://github.com/lilimeihui03-ai/Crowd-Flow-Simulation/actions/runs/47429176997), plotted on a shared color scale.*

```bash
source /opt/openfoam13/etc/bashrc
cd openfoam
bash solver/Allwmake
bash run.sh
```

See the [OpenFOAM case guide](openfoam/README.md) for the model equations, step-by-step commands, and verification history. The custom solver is derived from OpenFOAM and retains its original [license](openfoam/LICENSE) and [notices](openfoam/NOTICE).
