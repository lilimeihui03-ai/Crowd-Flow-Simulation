# Crowd evacuation with OpenFOAM

20 m × 10 m room · two exits · one circular obstacle · 15 people

一个用于学习的二维宏观人群疏散算例。使用 **OpenFOAM Foundation 13** 的自定义 `crowdCentralFoam` 求解器，在 **ParaView** 中查看人群密度与平均速度。

![房间和初始人群区域](docs/geometry.png)

## Simulation setup 模拟设置

| 项目 | 设置 |
| --- | --- |
| 房间 | x=0..20 m，y=0..10 m |
| 下方出口 `exit1` | x=20 m，y=1..3 m，宽 2 m |
| 上方出口 `exit2` | x=20 m，y=7..9 m，宽 2 m |
| 圆形障碍物 | 中心 (10,5) m，半径 1 m |
| 初始人数 | 密度积分为 15 人 |
| 初始人群区域 | x=1..4 m，y=2..7 m |
| 初始速度 | U=(0,0,0) m/s |
| 初始区域面积 | (4−1)(7−2)=15 m² |
| 计算厚度 | 1 m，一层单元，前后面 empty |
| 保存间隔 | 0.5 s |
| 结束时刻 | 60 s，先做 2 s 检查再续算 |

This is a continuous-density model. It evolves density and mean velocity, rather than tracking 15 separate people.

## Start reading here 先看这些代码

| 文件 | 作用 |
| --- | --- |
| [case/room.geo](case/room.geo) | 房间、两个出口、圆形孔和网格尺寸 |
| [case/system/setFieldsDict](case/system/setFieldsDict) | 初始人群区域和密度模板 |
| [case/prepare_population.py](case/prepare_population.py) | 按实际选中单元体积，把总量归一化为 15 人 |
| [case/0.orig/U](case/0.orig/U) | 初始速度和速度边界条件 |
| [case/0.orig/rho](case/0.orig/rho) | 密度模板和密度边界条件 |
| [case/constant/crowdProperties](case/constant/crowdProperties) | 行走参数和出口方向设置 |
| [case/system/controlDict](case/system/controlDict) | 时间步、终止时刻和输出设置 |
| [case/system/fvSchemes](case/system/fvSchemes) | 离散格式 |
| [case/system/fvSolution](case/system/fvSolution) | 方程求解设置 |
| [solver/crowdCentralFoam.C](solver/crowdCentralFoam.C) | 密度与动量的计算循环 |
| [solver/createFields.H](solver/createFields.H) | 读取初始场，计算出口距离和目标方向 |
| [run.sh](run.sh) | 全新算例的完整运行流程 |

## Requirements 环境

- Ubuntu / WSL Ubuntu with **OpenFOAM Foundation 13** and its `wmake` build tools.
- Gmsh with the `gmsh` command available.
- Python 3; the case scripts use the standard library only.
- ParaView for viewing results.

The solver is a Foundation 13 port. OpenCFD releases use different APIs and are not the target of this package.

## Run step by step 正确操作步骤

在 Ubuntu 终端中，从本项目的根目录开始。使用全新解压的项目副本。

### 1 Load OpenFOAM

```bash
source /opt/openfoam13/etc/bashrc
foamVersion
```

### 2 Build the solver

```bash
bash solver/Allwmake
crowdCentralFoam -help
```

### 3 Generate and check the mesh

```bash
cd case
bash Allmesh
```

`Allmesh` runs Gmsh, checks surface groups and the population setup, converts the mesh with `gmshToFoam`, assigns boundary types and runs `checkMesh`. Confirm `Mesh OK` before proceeding.

### 4 Set the initial density

```bash
bash Allinitialise
```

The starting box is x=1..4 and y=2..7. Because whole cells are selected by their centres, their actual total volume can differ from the nominal 15 m³. The script writes `rho_initial = 15 / selected_volume` to `system/setFieldsDict`. The committed value `1` is only a template.

### 5 Run to 2 seconds and verify the initial population

```bash
foamDictionary system/controlDict -entry endTime -set 2
bash Allsolve
python3 check_initial_population.py
```

The population check reads the actual OpenFOAM `0/rho` and `0/cellVolume` fields, which become available after solver startup. It requires the initial integral to be within 1e-5 of 15 people.

### 6 Continue to 60 seconds

After inspecting the short run and confirming the latest saved time is 2 s:

```bash
foamDictionary system/controlDict -entry startFrom -set latestTime
foamDictionary system/controlDict -entry endTime -set 60
crowdCentralFoam > log.continue 2>&1
tail -n 25 log.continue
```

Do not rerun mesh generation or initialization for continuation. Scripts stop when existing case data would be overwritten.

### Optional Run the same sequence with one script

Instead of steps 3–6, after building the solver, run this **from the project root in a fresh copy**:

```bash
bash run.sh
```

### 7 View in ParaView

1. Open `case/room20x10.foam`, created by `Allmesh`, and click **Apply**.
2. Select `internalMesh`, turn off **Skip Zero Time**, and use an XY top view.
3. Choose **Cell Data → rho** for density.
4. Set a fixed custom colour range of **0 to 1.1**, with automatic rescaling disabled.
5. Play the saved time sequence. Choose **U → Magnitude** for speed; use a **Glyph** filter with U for direction arrows.
6. The lower and upper exit patches are `exit1` and `exit2`. Highlight them separately when presenting the layout.

## Model 模型

```text
d(rho)/dt + div(rho U) = 0
d(rho U)/dt + div(rho U tensor U) + grad(p)
    = rho (Ue e - U) / tau
Ue = uMax max(1 - rho/rhoMax, 0)
p  = c0^2 rhoMax/gamma (rho/rhoMax)^gamma
e  = normalized negative gradient of exitDist
```

| Parameter | Value | Meaning |
| --- | --- | --- |
| uMax | 1.34 m/s | Free desired speed; not a hard cap on actual velocity |
| rhoMax | 5.4 people/m³ | Density at which desired speed becomes zero |
| tau | 0.5 s | Relaxation timescale |
| c0 | 1.5 m/s | Pressure-law wave parameter |
| gamma | 2 | Pressure exponent |
| rhoMin | 0.001 people/m³ | Low-density velocity regularization threshold |

Density has units of people/m³ in this solver. With the chosen 1 m thickness, its numerical value equals the corresponding people/m². Population is the volume integral of rho. `p` is a crowd-pressure-like quantity computed from rho, not air pressure and not read from `0/p`.

Walls and the obstacle use `slip` velocity conditions. Exits use `zeroGradient` velocity and `inletOutlet` density with zero incoming density. The front/back patches are `empty`.

The target direction is calculated at startup using `advectionDiffusion` distance with a Poisson initial guess. It is not recomputed dynamically to avoid congested exits. The model has no temperature, energy, viscosity or turbulence equation. It uses Euler time discretization with Kurganov fluxes and vanLeer/vanLeerV reconstruction.

## Verification status 检查状态

The underlying solver and case inputs were previously built and run on the user's Foundation 13 installation. That run had 9926 cells, passed `checkMesh`, and had an initial population integral of 15.0000007278. At 60 s, the remaining integral was 0.062017221. Mesh versions can change cell counts and normalization values.

The [GitHub Actions rerun](https://github.com/lilimeihui03-ai/Crowd-Flow-Simulation/actions/runs/47429176997) built the Foundation 13 port and ran `run.sh` from a fresh checkout. The regenerated mesh had 9,928 cells and passed `checkMesh`. The initial population integral was 14.9999998749, and the solver completed at 60 s with a remaining density integral of approximately 0.064. The [density figure](../figures/two-exit-density.png) uses fields from that run.

Per-exit cumulative outflow, numerical wall fluxes, clipping-related population errors, and mesh/time-step convergence still require verification. A tiny positive density tail is not an individual pedestrian; changing the colour range does not remove the tail. Model parameters have not been calibrated against measured pedestrian data.

## License

GPL-3.0-or-later. The solver derives from OpenFOAM `rhoCentralFoam`. Original notices are retained; see [LICENSE](LICENSE) and [NOTICE](NOTICE).
