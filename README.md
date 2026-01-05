# DTAPP-IICR: Delivery-Time Aware Prioritized Planning with Iterative Conflict Resolution

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](https://opensource.org/licenses/MIT)
[![AAMAS 2026](https://img.shields.io/badge/AAMAS-2026-blue.svg)](https://aamas2026.org/)
[![C++17](https://img.shields.io/badge/C++-17-orange.svg)](https://isocpp.org/)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10+-yellow.svg)](https://www.python.org/)

> **A Scalable Multi-Agent Path Finding Framework for Large-Scale UAV Traffic Management**

This repository contains the official implementation of **DTAPP-IICR**, a novel preflight planning framework for large-scale Unmanned Aerial Vehicle (UAV) fleets in dynamic, shared airspace. The framework addresses key challenges in Unmanned Traffic Management (UTM), including temporal No-Fly Zones (NFZs), heterogeneous vehicle profiles, and complex round-trip mission profiles.

---

## 📖 Citation

If you use this code in your research, please cite our AAMAS 2026 paper:

```bibtex
@inproceedings{author2026dtapp,
  title     = {DTAPP-IICR: Delivery-Time Aware Prioritized Planning with Iterative Conflict Resolution for Large-Scale UAV Fleets},
  author    = {Author, First and Author, Second and Author, Third},
  booktitle = {Proceedings of the 25th International Conference on Autonomous Agents and Multiagent Systems (AAMAS)},
  year      = {2026},
  publisher = {IFAAMAS}
}
```

---

## 🎥 Demonstration

Watch DTAPP-IICR in action planning paths for multiple UAVs in an urban environment with temporal No-Fly Zones:

[![DTAPP-IICR Urban UAV Planning Demo](https://img.youtube.com/vi/RoGFQ7YvAG0/maxresdefault.jpg)](https://youtu.be/RoGFQ7YvAG0)

**[▶️ Watch Full Demo on YouTube](https://youtu.be/RoGFQ7YvAG0)**

*Urban UAV delivery scenario showing DTAPP-IICR planning round-trip trajectories while avoiding temporal NFZs and inter-agent conflicts.*

---

## 🚀 Key Features

| Feature | Description |
|---------|-------------|
| **Continuous Time** | Geometric conflict detection in continuous time, not discrete timesteps |
| **Heterogeneous Agents** | Support for UAVs with varying speeds, sizes (radii), and mission profiles |
| **Temporal NFZs** | Dynamic No-Fly Zones that activate/deactivate over time |
| **Round-Trip Missions** | Full outbound → delivery wait → return trajectory planning |
| **3D Airspace** | Native support for 3D voxel-based environments |
| **Scalability** | Tested with up to 1000+ agents in complex urban scenarios |

---

## 🏗️ Algorithm Overview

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
| **DTAPP-IICR** | Full framework with iterative conflict resolution (recommended) | `--initLNS true --enablePruning true` |
| **DTAPP-PP** | Priority Planning only (no LNS repair) | `--initLNS false --enablePruning true` |

### Baseline Algorithms

For comparison, we also provide implementations of:

| Algorithm | Description | Command |
|-----------|-------------|---------|
| **UAV-CBS** | Conflict-Based Search adapted for 3D UAV planning | `--solver UAV-CBS` |
| **UAV-ECBS** | Enhanced CBS with suboptimality bounds | `--solver UAV-ECBS --suboptimalityBound 2.0` |

---

## 📦 Installation

### Prerequisites

- **C++ Compiler**: GCC 9+ or Clang 10+ with C++17 support
- **CMake**: Version 3.16 or higher
- **Python**: Version 3.10 or higher
- **Boost**: Version 1.81.0 ([download](https://www.boost.org/))
- **Eigen3**: Version 3.3+ ([download](https://eigen.tuxfamily.org/))

### Build Instructions

```bash
# 1. Clone the repository
git clone https://github.com/your-username/4DPlanning.git
cd 4DPlanning

# 2. Install Python dependencies
pip install -r requirements.txt

# 3. Build the C++ planner
cmake -DCMAKE_BUILD_TYPE=Release .
make -j$(nproc)
```

After successful compilation, you will have the `preflight_plan` executable in the project root.

---

## 💻 Usage

### Basic Usage

```bash
./preflight_plan -m <map_file> -a <scenario_file> -k <num_agents> -t <time_limit> -o <output_file> [options]
```

### Command-Line Arguments

| Argument | Description | Default |
|----------|-------------|---------|
| `-m, --map` | Path to the 3D map file (`.3dmap`) | Required |
| `-a, --agents` | Path to the scenario file (`.3dscen`) | Required |
| `-k, --agentNum` | Number of agents to plan for | Required |
| `-t, --cutoffTime` | Time limit in seconds | 300 |
| `-o, --output` | Output file prefix | Required |
| `--roundTrip` | Enable round-trip mission planning | `true` |
| `--deliveryWaitTime` | Wait time at delivery location (seconds) | 10 |
| `--initLNS` | Use LNS for conflict resolution | `true` |
| `--enablePruning` | Enable directional pruning | `true` |
| `--screen` | Verbosity level (0=silent, 1=normal, 2=verbose) | 1 |

### Example Commands

**DTAPP-IICR (Recommended for large instances):**
```bash
./preflight_plan \
  -m uav_scenarios_nfz/environment_nfz.3dmap \
  -a uav_scenarios_nfz/scenario_0.3dscen \
  -k 100 -t 300 -o results/dtapp_iicr \
  --roundTrip true --deliveryWaitTime 10 \
  --initLNS true --enablePruning true --screen 1
```

**Priority Planning (PP) Baseline:**
```bash
./preflight_plan \
  -m uav_scenarios_nfz/environment_nfz.3dmap \
  -a uav_scenarios_nfz/scenario_0.3dscen \
  -k 50 -t 300 -o results/pp_baseline \
  --roundTrip true --deliveryWaitTime 10 \
  --initLNS false --enablePruning true --screen 1
```

**CBS/ECBS Baselines:**
```bash
# UAV-CBS (Optimal)
./preflight_plan --solver UAV-CBS \
  -m uav_scenarios/environment.3dmap \
  -a uav_scenarios/scenario_0.3dscen \
  -k 10 -t 60 -o results/cbs_test \
  --roundTrip true --deliveryWaitTime 10

# UAV-ECBS (Bounded Suboptimal)
./preflight_plan --solver UAV-ECBS \
  -m uav_scenarios/environment.3dmap \
  -a uav_scenarios/scenario_0.3dscen \
  -k 10 -t 60 -o results/ecbs_test \
  --roundTrip true --deliveryWaitTime 10 \
  --suboptimalityBound 2.0 --focalSearch true
```

---

## 🧪 Reproducing Paper Experiments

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

## 📁 Project Structure

```
4DPlanning/
├── src/                    # C++ source files
│   ├── driver.cpp          # Main entry point
│   ├── LNS.cpp             # Large Neighborhood Search
│   ├── InitLNS.cpp         # Initial solution & conflict resolution
│   ├── SIPP.cpp            # Safe Interval Path Planning
│   └── ...
├── inc/                    # C++ header files
├── experiment1-4/          # Scenario generation scripts
├── run_experiments/        # Experiment runner scripts & plotting
├── uav_scenarios_nfz/      # Sample scenarios with NFZs
├── CMakeLists.txt          # CMake build configuration
├── requirements.txt        # Python dependencies
└── README.md               # This file
```

---

## 📊 Input File Formats

### 3D Map File (`.3dmap`)

Defines the 3D voxel grid environment:

```
type octile3d
height <rows>
width <cols>
depth <layers>
nfz <num_nfz>
map
<layer 0 data>
...
<layer n data>
nfz_data
<nfz_x> <nfz_y> <nfz_z> <start_time> <end_time>
...
```

- `.` = free space
- `@` or `T` = obstacle

### Scenario File (`.3dscen`)

Defines agent start/goal locations and properties:

```
version 1
<bucket> <map_file> <cols> <rows> <depth> <start_x> <start_y> <start_z> <goal_x> <goal_y> <goal_z> <optimal_length> <start_time> <speed> <radius>
...
```

---

## 📄 License

This project is licensed under the MIT License. See [LICENSE](LICENSE) for details.

---

## 🙏 Acknowledgments

This work builds upon several foundational contributions to Multi-Agent Path Finding:

- [MAPF-LNS2](https://github.com/Jiaoyang-Li/MAPF-LNS2) by Li et al. (AAAI 2022) — Large Neighborhood Search framework
- [SIPPS](https://github.com/PathPlanning/SIPPS) — Safe Interval Path Planning with Soft Constraints
- [libMultiRobotPlanning](https://github.com/whoenig/libMultiRobotPlanning) — CBS implementation reference

---

## 📚 References

1. J. Li, Z. Chen, D. Harabor, P. J. Stuckey, and S. Koenig. *"MAPF-LNS2: Fast Repairing for Multi-Agent Path Finding via Large Neighborhood Search"*. AAAI 2022. [[Paper]](https://ojs.aaai.org/index.php/AAAI/article/view/21266)

2. J. Li et al. *"MAPF-LNS: Anytime Multi-Agent Path Finding via Large Neighborhood Search"*. IJCAI 2021.

3. T. Phan et al. *"Adaptive Anytime Multi-Agent Path Finding using Bandit-Based Large Neighborhood Search"*. AAAI 2024.

4. M. Phillips and M. Likhachev. *"SIPP: Safe Interval Path Planning for Dynamic Environments"*. ICRA 2011.

---

## 📧 Contact

For questions or issues, please open a [GitHub Issue](https://github.com/your-username/4DPlanning/issues) or contact the authors.
