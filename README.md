# DTAPP-IICR: Delivery-Time Aware Prioritized Planning for Large-Scale UAV Fleets

Preflight planning for large-scale Unmanned Aerial Vehicle (UAV) fleets in dynamic, shared airspace presents significant challenges, including temporal No-Fly Zones (NFZs), heterogeneous vehicle profiles, and strict delivery deadlines. While Multi-Agent Path Finding provides a formal framework, existing methods often lack the scalability and flexibility required for real-world Unmanned Traffic Management (UTM). 

We propose **DTAPP-IICR**, a Delivery-Time Aware Prioritized Planning method with Incremental and Iterative Conflict Resolution. Our framework first generates an initial solution by prioritizing missions based on urgency. Secondly, it computes round-trip trajectories using Safe Flight Interval Path Planning with Soft and Temporal Constraints (SFIPP-ST), a novel 4D single-agent planner. SFIPP-ST handles heterogeneous UAVs, strictly enforces temporal NFZs, and models inter-agent conflicts as soft constraints. Subsequently, an iterative Large Neighborhood Search, guided by a geometric conflict graph, efficiently resolves any residual conflicts. A completeness-preserving directional pruning technique further accelerates the 3D search.

## **Demonstration**

Watch DTAPP-IICR in action planning paths for multiple UAVs in an urban environment with temporal No-Fly Zones:

[![DTAPP-IICR Urban UAV Planning Demo](https://img.shields.io/badge/▶️-Watch%20Demo%20Video-blue?style=for-the-badge)](city_urban.mp4)

*Urban UAV delivery scenario showing DTAPP-IICR planning round-trip trajectories while avoiding temporal NFZs and inter-agent conflicts.*

**Alternative options for viewing:**
- **Direct link**: [city_urban.mp4](city_urban.mp4) 
- **For best GitHub compatibility**: Convert to GIF using `ffmpeg -i city_urban.mp4 -vf "fps=10,scale=800:-1" city_urban.gif`

## **Algorithm Overview**

### **DTAPP-IICR **
- **Approach**: Delivery-time aware prioritized planning with iterative conflict resolution
- **Single-Agent Planner**: SFIPP-ST (Safe Flight Interval Path Planning with Soft and Temporal Constraints)
- **Conflict Resolution**: Large Neighborhood Search guided by geometric conflict graph
- **Optimization**: Direction-based pruning for completeness-preserving 3D search acceleration
- **Strengths**: Scalable, handles temporal NFZs, supports heterogeneous UAVs
- **Usage**: `--solver LNS --initLNS true --enablePruning true`

### **Baseline Algorithms (For Comparison from Ho et Al)**
- **UAV-CBS**: Optimal conflict-based search  - `--solver UAV-CBS`
- **UAV-ECBS**: Enhanced CBS with suboptimality bounds - `--solver UAV-ECBS --suboptimalityBound 2.0`


## **DTAPP Planning Variants**

### **DTAPP-IICR**
- **Strategy**: Initial independent planning followed by iterative conflict resolution
- **Advantages**: Robust to planning failures, handles high-density scenarios
- **Usage**: `--initLNS=true` (default)

### **Prioritized Planning(PP)**  
- **Strategy**: Sequential planning by delivery urgency priority usign SFIPP-ST where soft collisions are considered as hard collisions
- **Advantages**: Guaranteed conflict-free solutions, deterministic
- **Usage**: `--initLNS=false`



The code requires `Python 3.10` and external C++ libraries [`BOOST 1.81.0`](https://www.boost.org/) and [`Eigen 3.3`](https://eigen.tuxfamily.org/), and [`CMake`](https://cmake.org)

## Installation procedure

1. Clone the repository to for example: ```~/git```
```
mkdir -p ${HOME}/git
cd ${HOME}/git && git clone <repository's link>
```
2. Move to project directory and install requirements.txt
```
cd ${HOME}/4DPlanning && pip install -r requirements.txt
```
3. Then run the commands
```
cmake -DCMAKE_BUILD_TYPE=RELEASE .
make
```

## Usage Examples

### **DTAPP-IICR: Large-Scale UAV Fleet Planning**
```bash
# DTAPP-IICR: Recommended for large instances with temporal NFZs and pruning optimization
./preflight_plan -m uav_scenarios_nfz/environment_nfz.3dmap -a uav_scenarios_nfz/scenario_0.3dscen -k 50 -t 300 -o dtapp_iicr_solution --roundTrip true --deliveryWaitTime 10 --initLNS true --enablePruning true --screen 1
```

### **PP: Priority-Based Planning**
```bash
# PP: Sequential priority-based planning for deterministic solutions
./preflight_plan -m uav_scenarios_nfz/environment_nfz.3dmap -a uav_scenarios_nfz/scenario_0.3dscen -k 20 -t 300 -o dtapp_inc_solution --roundTrip true --deliveryWaitTime 10 --initLNS false --enablePruning true --screen 1
```

### **Baseline Comparison**
```bash

./preflight_plan --solver UAV-CBS -m uav_scenarios/environment.3dmap -a uav_scenarios/scenario_0.3dscen -k 10 -t 60 -o cbs_test --roundTrip true --deliveryWaitTime 10

./preflight_plan --solver UAV-ECBS -m uav_scenarios/environment.3dmap -a uav_scenarios/scenario_0.3dscen -k 10 -t 60 -o ecbs_test --roundTrip true --deliveryWaitTime 10 --suboptimalityBound 2 --focalSearch true
```



##  **Experimental Evaluation**

This repository includes comprehensive experimental scripts to evaluate algorithm performance across different scenarios. All experiments are designed for research publication and include statistical analysis.

### **Experiment 1: Pruning Effectiveness Evaluation**
**Purpose**: Compare DTAPP-IICR and Priority Planning (PP) with and without pruning optimization.

**Setup**: Uses `experiment1/` scenarios with 5% and 10% obstacle densities, 20 instances per configuration.

```bash
# Run pruning experiments
cd run_experiments
./run_prunning.sh
```

### **Experiment 2: Scalability Evaluation**  
**Purpose**: Assess algorithm scalability from 10 to 1000 agents comparing DTAPP-IICR, CBS, ECBS, and PP.

**Setup**: Uses `experiment2/` scenarios with 5% and 10% obstacle densities, 480s time limit.

```bash
# Run scalability experiments  
cd run_experiments
./run_scalability.sh

# Generate scalability plots
python plot_scalability.py 
```


### **Experiment 3: Dynamic No-Fly Zone (NFZ) Evaluation**
**Purpose**: Evaluate robustness under dynamic airspace constraints with temporal NFZs.

**Setup**: Uses `experiment3/` scenarios with NFZ configurations {1,2,4}.
- **Experiment 3A**: 50 agents, success rate vs NFZ count, 420s time limit
- **Experiment 3B**: 1000 agents, runtime vs NFZ count, 900s time limit

```bash
# Run NFZ experiments
cd run_experiments  
./run_nfz_experiments.sh

# Generate NFZ analysis plots with 95% confidence intervals
python plot_nfz_results.py
```


### **Experiment 4: Urban Delivery Simulation**
**Purpose**: Realistic city-scale UAV delivery scenarios with varying NFZ configurations.

**Setup**: Uses `experiment4/` scenarios with 400×400×25 urban environment, 3 delivery hubs, {0,2,4} NFZs.

```bash
# Run urban experiments (parallel execution)
cd run_experiments
./run_urban_parallel.sh

# Generate urban results table
python plot_urban_results.py
```



This software is released under MIT License. See license.txt for further details.

## References

- [1] T. Phan et al. *"Adaptive Anytime Multi-Agent Path Finding using Bandit-Based Large Neighborhood Search"*. AAAI 2024.
- [2] J. Li et al. *"MAPF-LNS2: Fast Repairing for Multi-Agent Path Finding via Large Neighborhood Search"*. AAAI 2022.
- [3] J. Li et al. *"MAPF-LNS: Anytime Multi-Agent Path Finding via Large Neighborhood Search"*. IJCAI 2021.
- [4] A. Gravier et al. *"On Upper-Confidence Bound Policies for Non-Stationary Bandit Problems"*. HAL 2008.






