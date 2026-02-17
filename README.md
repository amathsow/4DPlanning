# Multi UAVs Preflight Planning in a Shared and Dynamic Airspace

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](https://opensource.org/licenses/MIT)
[![AAMAS 2026](https://img.shields.io/badge/AAMAS-2026-blue.svg)](https://aamas2026.org/)
[![C++17](https://img.shields.io/badge/C++-17-orange.svg)](https://isocpp.org/)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10+-yellow.svg)](https://www.python.org/)

> **A Scalable Multi-Agent Path Finding Framework for Large-Scale UAV Traffic Management**

This repository contains the official implementation of **DTAPP-IICR**, a novel preflight planning framework for large-scale Unmanned Aerial Vehicle (UAV) fleets in dynamic, shared airspace. The framework addresses key challenges in Unmanned Traffic Management (UTM), including temporal No-Fly Zones (NFZs), heterogeneous vehicle profiles, and complex round-trip mission profiles.

📄 [Pre-print arXiv version](https://doi.org/10.48550/arXiv.2602.12055)

---

## Demonstration

Watch DTAPP-IICR in action planning paths for multiple UAVs in an urban environment with temporal No-Fly Zones:

![DTAPP-IICR Urban UAV Planning with NFZs](liu_nfz.gif)

*Urban UAV delivery scenario showing DTAPP-IICR planning round-trip trajectories while avoiding temporal NFZs (red zones) and inter-agent conflicts.*


---

## Key Features

| Feature | Description |
|---------|-------------|
| **Continuous Time** | Geometric conflict detection in continuous time |
| **Heterogeneous Agents** | Support for UAVs with varying speeds, sizes (radii), and starter times |
| **Temporal NFZs** | Dynamic No-Fly Zones that activate/deactivate over time |
| **Round-Trip Missions** | Full outbound → delivery wait → return trajectory planning |
| **3D Airspace** | Native support for 3D voxel-based environments |
| **Scalability** | Tested with up to 1000+ agents in complex urban scenarios |

---

##  Algorithm Overview

### DTAPP-IICR Framework

Our framework operates in three stages:

1. **Priority-Based Initial Planning**: Missions are ordered by departure time (urgency). Each agent computes an initial trajectory using our novel single-agent planner.

2. **SFIPP-ST (Safe Flight Interval Path Planning with Soft and Temporal Constraints)**: A 4D single-agent planner that:
   - Handles heterogeneous UAV speeds and sizes
   - Strictly enforces temporal NFZ constraints
   - Models inter-agent conflicts as soft constraints for initial planning
   - Supports complete round-trip mission profiles

3. **Iterative Conflict Resolution via LNS**: A Large Neighborhood Search (LNS) module, inspired by [MAPF-LNS2](https://ojs.aaai.org/index.php/AAAI/article/view/21266), iteratively selects conflicting agents and replans their paths until all conflicts are resolved.

4. **Goal-Biased Directional Pruning**: A completeness-preserving heuristic that accelerates 3D search by prioritizing neighbors in the direction of the goal.

### Algorithm Variants

| Algorithm | Description | Command |
|-----------|-------------|---------|
| **DTAPP-IICR** | Full framework with iterative conflict resolution  | `--initLNS true --enablePruning true` |
| **DTAPP-PP** | Priority Planning only (no LNS repair: soft constraint is considered as hard constraints) | `--initLNS false --enablePruning true` |

### Baseline Algorithms

For comparison, we re-implemented the algorithms from:

> **"Multi-Agent Path Finding for UAV Traffic Management"**  
> F. Ho, R. Geraldes, A. Gonçalves, A. Salta, M. Cavazza, H. Prendinger — *AAMAS 2019*

| Algorithm | Description | Command |
|-----------|-------------|---------|
| **UAV-CBS** | Conflict-Based Search adapted for 3D UAV planning | `--solver UAV-CBS` |
| **UAV-ECBS** | Enhanced CBS with suboptimality bounds | `--solver UAV-ECBS --suboptimalityBound 1.5` |

---

## Installation

### Prerequisites

- **C++ Compiler**: GCC 9+ or Clang 10+ with C++17 support
- **CMake**: Version 3.16 or higher
- **Python**: Version 3.10+ (for experiment scripts and visualization)
- **Boost**: [boost.org](https://www.boost.org/) — used for program options parsing
- **Eigen3**: [eigen.tuxfamily.org](https://eigen.tuxfamily.org/) — used for linear algebra computing

### Installing Dependencies (Ubuntu/Debian)

```bash
# Update package lists
sudo apt update

# Install build tools
sudo apt install build-essential cmake

# Install Eigen library (linear algebra)
sudo apt install libeigen3-dev

# Install Boost library (program options)
sudo apt install libboost-all-dev

# Install Python dependencies (for experiments/visualization)
pip install numpy matplotlib pandas
```

### Build Instructions

```bash
# 1. Clone the repository
git clone https://github.com/your-username/4DPlanning.git
cd 4DPlanning

# 2. Build the C++ planner
cmake -DCMAKE_BUILD_TYPE=Release .
make -j$(nproc)
```

After successful compilation, you will have the `preflight_plan` executable in the project root.

### Verify Installation

```bash
./preflight_plan --help
```

---


### Command-Line Arguments

| Argument | Description | Default |
|----------|-------------|---------|
| `-m, --map` | Path to the 3D map file (`.3dmap`) | Required |
| `-a, --agents` | Path to the scenario file (`.3dscen`) | Required |
| `-k, --agentNum` | Number of agents to plan for | Required |
| `-t, --cutoffTime` | Time limit in seconds | 7200 |
| `-o, --output` | Output file prefix for results CSV | Optional |
| `--outputPaths` | Output file prefix for path files | Optional |
| `--stats` | Output file for iteration statistics | Optional |
| `--roundTrip` | Enable round-trip mission planning | `true` |
| `--deliveryWaitTime` | Wait time at delivery location (seconds) | 10 |
| `--initLNS` | Use LNS for conflict resolution | `true` |
| `--neighborSize` | Size of the neighborhood for LNS | 10 |
| `--enablePruning` | Enable directional pruning | `true` |
| `--screen` | Verbosity level (0=silent, 1=normal, 2=verbose) | 1 |
| `--seed` | Random seed for reproducibility | 0 |

### Output Files

When you specify output options, the following files are generated:

| Option | Files Generated |
|--------|-----------------|
| `-o <prefix>` | `<prefix>-LNS.csv` (results), `<prefix>-initLNS.csv` (InitLNS stats) |
| `--outputPaths <prefix>` | `<prefix>.txt` (full paths), `<prefix>_outbound.txt`, `<prefix>_return.txt` |
| `--stats <prefix>` | `<prefix>.csv` (iteration statistics) |

### Example Commands

**DTAPP-IICR (Recommended for large instances):**
```bash
./preflight_plan \
  -m uav_scenarios_nfz/environment_nfz.3dmap \
  -a uav_scenarios_nfz/scenario_0.3dscen \
  -k 100 -t 300 \
  -o dtapp_iicr_solution \
  --outputPaths dtapp_iicr_paths \
  --roundTrip true --deliveryWaitTime 10 \
  --initLNS true --enablePruning true --screen 1
```

This generates:
- `dtapp_iicr_solution-LNS.csv` — Solution statistics
- `dtapp_iicr_solution-initLNS.csv` — InitLNS iteration details
- `dtapp_iicr_paths.txt` — Full round-trip paths
- `dtapp_iicr_paths_outbound.txt` — Outbound paths only
- `dtapp_iicr_paths_return.txt` — Return paths only

**Priority Planning (PP) Baseline:**
```bash
./preflight_plan \
  -m uav_scenarios_nfz/environment_nfz.3dmap \
  -a uav_scenarios_nfz/scenario_0.3dscen \
  -k 50 -t 300 \
  -o pp_baseline \
  --outputPaths pp_paths \
  --roundTrip true --deliveryWaitTime 10 \
  --initLNS false --enablePruning true --screen 1
```

**CBS/ECBS Baselines:**
```bash
# UAV-CBS (Optimal)
./preflight_plan --solver UAV-CBS \
  -m uav_scenarios_nfz/environment_nfz.3dmap \
  -a uav_scenarios_nfz/scenario_0.3dscen \
  -k 10 -t 60 \
  -o cbs_test \
  --roundTrip true --deliveryWaitTime 10

# UAV-ECBS (Bounded Suboptimal)
./preflight_plan --solver UAV-ECBS \
  -m uav_scenarios_nfz/environment_nfz.3dmap \
  -a uav_scenarios_nfz/scenario_0.3dscen \
  -k 10 -t 60 \
  -o ecbs_test \
  --roundTrip true --deliveryWaitTime 10 \
  --suboptimalityBound 2.0 --focalSearch true
```

---

## Input File Formats

### 3D Map File (`.3dmap`)

Defines the 3D voxel grid environment with optional temporal No-Fly Zones:

```
<width> <height> <depth>
<num_obstacles>
<obs_x> <obs_y> <obs_z>
...
<num_nfz>
<zone_id> <t_start> <t_end> <num_voxels>
<voxel_x> <voxel_y> <voxel_z>
...
```

**Example:**
```
100 100 4
400
0 25 2
0 35 0
...
2
0 482 592 381
26 60 0
26 60 1
...
1 150 355 456
30 40 0
...
```

### Scenario File (`.3dscen`)

Defines agent start/goal locations and properties:

```
<width> <height> <depth>
<num_agents>
<start_x> <start_y> <start_z> <goal_x> <goal_y> <goal_z> <start_time> <radius> <speed> <optional>
...
```

**Example:**
```
100 100 4
500
41 58 1 23 66 3 5 0.53 4.58 0
87 34 0 87 32 3 5 0.79 4.49 0
...
```

| Field | Description |
|-------|-------------|
| `start_x/y/z` | Agent starting position |
| `goal_x/y/z` | Agent goal/delivery position |
| `start_time` | Mission start time (timesteps) |
| `radius` | Agent collision radius |
| `speed` | Agent speed (voxels per timestep) |

---

## Reproducing Paper Experiments

All experiments from the AAMAS 2026 paper can be reproduced using the scripts in `run_experiments/`.

### Experiment 1: Pruning Effectiveness

Evaluates the impact of Goal-Biased Directional Pruning on solver performance.

```bash
cd run_experiments
./run_prunning.sh
```
- **Scenarios**: `experiment1/` with 5% and 10% obstacle densities
- **Instances**: 20 per configuration

### Experiment 2: Scalability Analysis

Compares DTAPP-IICR, PP, CBS, and ECBS across varying agent counts (10–1000).

```bash
cd run_experiments
./run_scalability.sh
python plot_scalability.py
```
- **Scenarios**: `experiment2/` with 5% and 10% obstacle densities
- **Time Limit**: 480 seconds

### Experiment 3: Temporal NFZ Robustness

Evaluates performance under dynamic airspace constraints.

```bash
cd run_experiments
./run_nfz_experiments.sh
python plot_nfz_results.py
```
- **Scenarios**: `experiment3/` with {1, 2, 4} NFZ configurations
- **Sub-experiments**:
  - **3A**: 50 agents, success rate vs. NFZ count
  - **3B**: 1000 agents, runtime vs. NFZ count

### Experiment 4: Urban Delivery Simulation

Realistic city-scale UAV delivery with multiple hubs and NFZs.

```bash
cd run_experiments
./run_urban_parallel.sh
python plot_urban_results.py
```
- **Environment**: 400×400×25 voxel urban grid (1m³ per voxel)
- **Configuration**: 3 delivery hubs, {0, 2, 4} NFZs

---

##  Demo

To run the demo, execute the following:

```bash
cd demo
python runDemo_DTAPP-IICR.py
```

This code will run the `LiUSmall.x86_64` program, which contains an exported version of the UNetyEmu simulator using a 3D map of a small part of Linköping University.

![Demo Agent DTAPP-IICR](demo_agent.png)

During the simulation, it is possible to observe the outbound and return routes of 100 drones with different size and speed characteristics. The drones start the simulation by carrying a package and taking off at an altitude of 2 meters from their initial position. After that, they wait until the second marks their departure time and execute their planned outbound route using our proposed algorithm. Upon reaching their destination, and during 10 seconds, the drones land, deliver the package, and take off again to immediately begin the planned return route.

You will be able to follow the flight of the drones while interacting with some visual components. At any time during the simulation, you can click on the button in the lower right corner to show or hide the menu with all the available options that you can use with your keyboard keys:

![Demo Menu DTAPP-IICR](demo_menu.png)

For this demonstration, we used map `uav_scenarios_nfz/LiUSmall3DMap_demo.3dmap` with two no-fly zones and scenario `uav_scenarios_nfz/scenario_demo.3dscen` with 100 drones in the scene distributed across three hubs. The starting positions were selected randomly within each hub, while the package delivery positions were added randomly throughout the map, considering not only the ground but also the roofs of buildings.

The simulation takes about 6 minutes to complete all the routes for the 100 drones. After that, the drones will remain turned off in the positions where they started.

---

##  Acknowledgments

This work builds upon several foundational contributions to Multi-Agent Path Finding:

- [MAPF-LNS2](https://github.com/Jiaoyang-Li/MAPF-LNS2) by Li et al. (AAAI 2022) — Large Neighborhood Search framework
- [UNetyEmu](https://github.com/intrig-unicamp/UNetyEmu) — Unity-based simulator for aerial and non-aerial vehicles with integrated network emulation

This work is supported in part by Sweden’s Innovation Agency Vinnova (Projects 2022-02671 DyMuDRoP and  2024-01322 AHA-IMPUT). Also, this work was supported by Ericsson Telecomunicações Ltda., and by the São Paulo Research Foundation (FAPESP), grant 2021/00199-8, CPE SMARTNESS.

---

## References

1. Jiaoyang Li, Zhe Chen, Daniel Harabor, Peter J. Stuckey and Sven Koenig. *"MAPF-LNS2: Fast Repairing for Multi-Agent Path Finding via Large Neighborhood Search"*. In Proceedings of the AAAI Conference on Artificial Intelligence, 2022. [[Paper]](https://ojs.aaai.org/index.php/AAAI/article/view/21266)

2. Jiaoyang Li, Zhe Chen, Daniel Harabor, Peter J. Stuckey, Sven Koenig. *"Anytime Multi-Agent Path Finding via Large Neighborhood Search"*. In Proceedings of the International Joint Conference on Artificial Intelligence (IJCAI), pages 4127-4135, 2021. [[Paper]](https://www.ijcai.org/proceedings/2021/0568.pdf)

3. F. Ho, R. Geraldes, A. Gonçalves, A. Salta, M. Cavazza, and H. Prendinger. *"Multi-Agent Path Finding for UAV Traffic Management"*. AAMAS 2019. [[Paper]](https://dl.acm.org/doi/10.5555/3306127.3331795)

4. Rodriguez Cesen, M.; Góes de Castro, A.; Santana, I.; Fontes, R. R.; R. Cesen, F.; Esteve Rothenberg, C. (2025). *"UNetyEmu: Unity-based simulator for aerial and non-aerial vehicles with integrated network emulation"*. In 43rd SBRC 2025, Brazil. [[Paper]](https://doi.org/10.5753/sbrc_estendido.2025.7122)

---

##  Contact

For questions or issues, please open a [GitHub Issue](https://github.com/amathsow/4DPlanning/issues) or contact the authors.
