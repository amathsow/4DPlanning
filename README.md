# 4D UAV Traffic Management in a Shared and Dynamic Airspace: On-Demand Delivery Use Case

It's a multi-UAV path planning algorithm for Preflight and Inflight with **round-trip delivery capabilities**.

This work is based on our previous work on 2D: Anytime multi-agents paths planning using non stationary MAB and Adaptive LNS.

We implemented 3 neighborhood heuristics in the context of 3D space: Random, Map-based and Agent-Based

We have implemented 2 versions of preflight_plan tailored for Non-stationary MAB: preflight_plan(α-UCB) and preflight_plan(ε-Greedy)

## 🚀 New Features: Round-Trip Delivery System

This implementation now supports **round-trip delivery missions** where UAVs:
1. **Outbound leg**: Travel from start location to delivery destination
2. **Delivery wait**: Stay at delivery location for a specified duration (e.g., package pickup/dropoff)
3. **Return leg**: Travel back to the original start location

### Key Features:
- ✅ **NFZ Compliance**: Respects No-Fly Zone constraints with exemptions for start/goal locations
- ✅ **Speed-Aware Planning**: Accounts for different UAV speeds and agent properties
- ✅ **Separate Path Outputs**: Generates outbound, return, and complete path files
- ✅ **Enhanced Statistics**: Detailed cost breakdown for outbound/return segments
- ✅ **Geometric Collision Avoidance**: Advanced 3D collision detection during planning

## 🎯 Planning Algorithms: DTAPP-Inc vs DTAPP-IICR

The system implements two distinct planning strategies:

### **DTAPP-Inc (Incremental Constraint-Based Planning)**
- **Strategy**: Plans UAVs sequentially by priority (delivery urgency)
- **Constraint Handling**: Each UAV avoids all previously planned paths
- **Advantages**: Guaranteed conflict-free solutions, deterministic
- **Best For**: Low-to-medium density scenarios where prioritized planning succeeds
- **Usage**: `--initLNS=false`

### **DTAPP-IICR (Initial Planning with Iterative Conflict Resolution)**
- **Strategy**: Plans all UAVs independently first, then iteratively resolves conflicts
- **Conflict Handling**: Uses geometric collision-based heuristics for conflict resolution
- **Advantages**: Robust to planning failures, handles high-density scenarios
- **Best For**: High-density scenarios where strict prioritization may fail
- **Usage**: `--initLNS=true` (default)

Note: The code is based on Balance-MAPF implementation(https://github.com/thomyphan/anytime-mapf).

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

### DTAPP-IICR: High-Density Round-Trip Delivery (Recommended)
```bash
./preflight_plan -m uav_scenarios_nfz/environment_nfz.3dmap -a uav_scenarios_nfz/scenario_0.3dscen -o test -k 10 -t 3000 --outputPaths=paths.txt --seed=0 --deliveryWaitTime=10 --roundTrip=True --initLNS=true
```

### DTAPP-Inc: Sequential Priority-Based Planning
```bash
./preflight_plan -m uav_scenarios_nfz/environment_nfz.3dmap -a uav_scenarios_nfz/scenario_0.3dscen -o test -k 10 -t 3000 --outputPaths=paths.txt --seed=0 --deliveryWaitTime=10 --roundTrip=True --initLNS=false
```

### Advanced Configuration with Bandit Algorithms
```bash
./preflight_plan -m uav_scenarios_nfz/environment_nfz.3dmap -a uav_scenarios_nfz/scenario_0.3dscen -o test -k 10 -t 1000 --outputPaths=paths.txt --banditAlgo=EpsilonGreedy --neighborCandidateSizes=5 --neighborSize=5 --seed=0 --alphaUCB=10000 --decayWindow=100 --lambdaDecay=0.01 --initialEpsilon=1 --destroyStrategy=Random --deliveryWaitTime=10 --roundTrip=True --initLNS=true
```

### Standard Multi-Agent Planning (No Round-Trip)
```bash
./preflight_plan -m Berlin_1_256.map -a Berlin_1_256-random-1.scen -o test -k 500 -t 120 --outputPaths=paths.txt --banditAlgo=AlphaUCB --neighborCandidateSizes=5 --seed=0 --alphaUCB=10000 --decayWindow=100 --lambdaDecay=10 --initialEpsilon=0.5 --roundTrip=False --initLNS=false
```

## Command Line Parameters

| Parameter                  | Description                                                                    | Default |
| :---                       | :---:                                                                          | :---:   |
| m                          | the map file from the MAPF benchmark                                           | -       |
| a                          | the scenario file                                                              | -       |
| o                          | the output file name                                                           | -       |
| k                          | the number of agents                                                           | 0       |
| outputPaths                | the output file that contains the paths                                        | -       |
| t                          | cutoff time in seconds                                                         | 7200    |
| seed                       | the random seed                                                                | 0       |
| initLNS                    | Planning algorithm: true=DTAPP-IICR, false=DTAPP-Inc                           | true    |
| roundTrip                  | Enable round-trip delivery planning (True/False)                               | true    |
| deliveryWaitTime           | Delivery wait time in timesteps (e.g., 300 = 5 minutes)                        | 300     |
|enablePruning               | Enable direction-based neighbor pruning in SIPP (True/False)                   | true    |

## Algorithm Selection Guide

### When to use **DTAPP-Inc** (`--initLNS=false`):
- ✅ Low to medium agent density (< 50 agents)
- ✅ Need deterministic, conflict-free solutions
- ✅ Sufficient time for sequential planning
- ✅ Well-structured environments with clear priority orders

### When to use **DTAPP-IICR** (`--initLNS=true`):
- ✅ High agent density (50+ agents)
- ✅ Complex environments with many constraints
- ✅ Need robust solutions when prioritized planning fails
- ✅ Time-critical scenarios requiring fast initial solutions

## Round-Trip Output Files

When round-trip mode is enabled, the system generates three path files:

1. **`paths.txt`**: Complete round-trip paths (outbound → wait → return)
2. **`paths_outbound.txt`**: Only the outbound journey (start → delivery location)
3. **`paths_return.txt`**: Only the return journey (delivery location → start)

## NFZ (No-Fly Zone) Support

The system includes advanced NFZ constraint handling:
- **Temporal NFZ**: Restricted areas active during specific time windows
- **Start/Goal Exemptions**: Agents can access their designated start/goal locations even if within NFZ
- **Real-time Validation**: Comprehensive NFZ compliance checking with detailed reporting

Example NFZ scenario files are available in `uav_scenarios_nfz/` directory.

## Enhanced Statistics

The CSV output includes detailed round-trip metrics:
- `outbound_cost`: Cost of the outbound journey
- `return_cost`: Cost of the return journey  
- `total_cost`: Combined cost including delivery wait time
- `round_trip_enabled`: Boolean flag indicating round-trip mode
- `delivery_wait_time`: Configured wait time at delivery location

## Credits

The software is mainly based on code developed by T. Phan et al. in [Balance](https://github.com/thomyphan/anytime-mapf).

The rule-based MAPF solvers (i.e., PPS, PIBT, and winPIBT) inside the software were borrowed from 
https://github.com/Kei18/pibt/tree/v1.3

This software is released under MIT License. See license.txt for further details.

## References

- [1] T. Phan et al. *"Adaptive Anytime Multi-Agent Path Finding using Bandit-Based Large Neighborhood Search"*. AAAI 2024.
- [2] J. Li et al. *"MAPF-LNS2: Fast Repairing for Multi-Agent Path Finding via Large Neighborhood Search"*. AAAI 2022.
- [3] J. Li et al. *"MAPF-LNS: Anytime Multi-Agent Path Finding via Large Neighborhood Search"*. IJCAI 2021.
- [4] A. Gravier et al. *"On Upper-Confidence Bound Policies for Non-Stationary Bandit Problems"*. HAL 2008.






