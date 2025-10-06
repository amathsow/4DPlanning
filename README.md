# 4D UAV Traffic Management in a Shared and Dynamic Airspace: On-Demand Delivery Use Case

Multi-UAV path planning system for Preflight and Inflight operations with **round-trip delivery capabilities** and **geometric conflict-based search**.

This work implements multiple state-of-the-art algorithms for multi-agent pathfinding (MAPF) in 3D space:

## 🔬 **Implemented Algorithms**

### **1. Adaptive Large Neighborhood Search (LNS)**
- **Approach**: Iterative improvement using non-stationary multi-armed bandits
- **Variants**: α-UCB and ε-Greedy bandit strategies  
- **Neighborhood Heuristics**: Random, Map-based, and Agent-based destruction/repair
- **Strengths**: Fast, scalable, good for large instances
- **Usage**: `--solver LNS`

### **2. UAV Conflict-Based Search (UAV-CBS)** ⭐ *New Implementation*
- **Approach**: Optimal tree search based on Ho et al. (AAMAS 2019)
- **Features**: Geometric capsule conflict detection, 3D A* low-level search
- **Constraints**: Heterogeneous UAV sizes, speeds, and start times
- **Strengths**: Optimal solutions, handles complex geometric constraints
- **Usage**: `--solver UAV-CBS`

### **3. UAV Enhanced CBS (UAV-ECBS)** ⭐ *New Implementation*  
- **Approach**: Bounded-suboptimal search with focal lists
- **Features**: Configurable suboptimality bound, conflict-based focal search
- **Parameters**: `--suboptimalityBound W` (1.0=optimal, >1.0=faster)
- **Strengths**: Faster than CBS while maintaining solution quality bounds
- **Usage**: `--solver UAV-ECBS --suboptimalityBound 1.5 --focalSearch true`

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

## 🎯 Algorithm Comparison & Selection Guide

| Algorithm | Optimality | Speed | Scalability | Best Use Case |
|-----------|------------|-------|-------------|---------------|
| **LNS** | Suboptimal | Fast | High | Large instances (>50 agents) |
| **UAV-CBS** | Optimal | Moderate | Medium | Quality-critical missions (<20 agents) |
| **UAV-ECBS** | Bounded-suboptimal | Fast | Medium-High | Balanced quality/speed (20-50 agents) |

### **Planning Strategies for LNS:**

#### **DTAPP-Inc (Incremental Constraint-Based Planning)**
- **Strategy**: Plans UAVs sequentially by priority (delivery urgency)
- **Constraint Handling**: Each UAV avoids all previously planned paths
- **Advantages**: Guaranteed conflict-free solutions, deterministic
- **Best For**: Low-to-medium density scenarios where prioritized planning succeeds
- **Usage**: `--initLNS=false`

#### **DTAPP-IICR (Initial Planning with Iterative Conflict Resolution)**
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

## 📖 Usage Examples

### **1. UAV-CBS: Optimal Geometric Planning**
```bash
# Optimal solution for small-to-medium instances
./preflight_plan --solver UAV-CBS -m uav_scenarios/environment.3dmap -a uav_scenarios/scenario_0.3dscen -k 5 -t 60 -o optimal_solution --roundTrip true --deliveryWaitTime 300 --screen 1
```

### **2. UAV-ECBS: Fast Bounded-Suboptimal Planning**
```bash
# 1.5x suboptimal bound with focal search for faster solutions
./preflight_plan --solver UAV-ECBS -m experiment1/obstacles_5pct/environment.3dmap -a experiment1/obstacles_5pct/scenario_0.3dscen -k 10 -t 120 -o ecbs_solution --roundTrip true --deliveryWaitTime 300 --suboptimalityBound 1.5 --focalSearch true --screen 1
```

### **3. LNS: Scalable Heuristic Planning**
```bash
# DTAPP-IICR: High-density round-trip delivery (Recommended for large instances)
./preflight_plan --solver LNS -m uav_scenarios_nfz/environment_nfz.3dmap -a uav_scenarios_nfz/scenario_0.3dscen -k 20 -t 300 -o lns_solution --roundTrip true --deliveryWaitTime 300 --initLNS true --banditAlgo AlphaUCB --screen 1
```

### **4. LNS: Priority-Based Sequential Planning**
```bash
# DTAPP-Inc: Sequential priority-based planning
./preflight_plan --solver LNS -m uav_scenarios_nfz/environment_nfz.3dmap -a uav_scenarios_nfz/scenario_0.3dscen -k 15 -t 300 -o priority_solution --roundTrip true --deliveryWaitTime 300 --initLNS false --screen 1
```

### **5. Algorithm Comparison**
```bash
# Compare all three algorithms on the same instance
./preflight_plan --solver UAV-CBS -m uav_scenarios/environment.3dmap -a uav_scenarios/scenario_0.3dscen -k 5 -t 60 -o cbs_test --roundTrip true --deliveryWaitTime 300

./preflight_plan --solver UAV-ECBS -m uav_scenarios/environment.3dmap -a uav_scenarios/scenario_0.3dscen -k 5 -t 60 -o ecbs_test --roundTrip true --deliveryWaitTime 300 --suboptimalityBound 2 --focalSearch true

./preflight_plan --solver LNS -m uav_scenarios/environment.3dmap -a uav_scenarios/scenario_0.3dscen -k 5 -t 60 -o lns_test --roundTrip true --deliveryWaitTime 300 --initLNS true
```

## 🔧 Command Line Parameters

### **Core Parameters**
| Parameter                  | Description                                                                    | Default |
| :---                       | :---:                                                                          | :---:   |
| **solver**                 | Algorithm: LNS, UAV-CBS, UAV-ECBS                                             | LNS     |
| **m**                      | Map file from the MAPF benchmark                                               | -       |
| **a**                      | Scenario file                                                                  | -       |
| **o**                      | Output file name                                                               | -       |
| **k**                      | Number of agents                                                               | 0       |
| **t**                      | Cutoff time in seconds                                                         | 7200    |
| **seed**                   | Random seed                                                                    | 0       |
| **screen**                 | Screen output: 0=none, 1=basic, 2=detailed                                     | 1       |

### **Round-Trip Delivery Parameters**
| Parameter                  | Description                                                                    | Default |
| :---                       | :---:                                                                          | :---:   |
| **roundTrip**              | Enable round-trip delivery planning (true/false)                               | true    |
| **deliveryWaitTime**       | Delivery wait time in timesteps (e.g., 300 = 5 minutes)                        | 300.0   |
| **outputPaths**            | Output file that contains the paths                                            | -       |

### **LNS-Specific Parameters**
| Parameter                  | Description                                                                    | Default |
| :---                       | :---:                                                                          | :---:   |
| **initLNS**                | Planning strategy: true=DTAPP-IICR, false=DTAPP-Inc                            | true    |
| **banditAlgo**             | Bandit algorithm: Random, Roulette, UCB1, AlphaUCB, EpsilonGreedy, Thompson    | AlphaUCB|
| **neighborSize**           | Size of the neighborhood                                                       | 8       |
| **maxIterations**          | Maximum number of iterations                                                   | 0       |
| **enablePruning**          | Enable direction-based neighbor pruning in SIPP (true/false)                   | true    |

### **UAV-ECBS Parameters**
| Parameter                  | Description                                                                    | Default |
| :---                       | :---:                                                                          | :---:   |
| **suboptimalityBound**     | ECBS suboptimality bound (1.0=optimal, >1.0=faster)                          | 1.0     |
| **focalSearch**            | Enable focal search in ECBS (true/false)                                      | false   |

## 🎯 Algorithm Selection Guide

### **Choose UAV-CBS when:**
- ✅ **Optimality is critical** (safety-critical missions)
- ✅ **Small to medium instances** (<20 agents)
- ✅ **Complex geometric constraints** (heterogeneous UAV sizes/speeds)
- ✅ **Research/benchmarking** requiring optimal baselines

### **Choose UAV-ECBS when:**
- ✅ **Balanced quality/speed** trade-off needed
- ✅ **Medium instances** (10-50 agents)
- ✅ **Bounded suboptimality acceptable** (e.g., 1.2-1.5x optimal)
- ✅ **Time-sensitive operations** with quality guarantees

### **Choose LNS when:**
- ✅ **Large-scale instances** (>50 agents)
- ✅ **Real-time constraints** (fastest solutions)
- ✅ **High-density scenarios** where exact methods struggle
- ✅ **Operational deployment** prioritizing scalability

#### **LNS Planning Strategies:**
- **DTAPP-IICR** (`--initLNS=true`): Recommended for high-density scenarios
- **DTAPP-Inc** (`--initLNS=false`): Better for priority-based sequential planning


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

## 📊 Enhanced Statistics

The CSV output includes detailed round-trip metrics:
- `outbound_cost`: Cost of the outbound journey
- `return_cost`: Cost of the return journey  
- `total_cost`: Combined cost including delivery wait time
- `round_trip_enabled`: Boolean flag indicating round-trip mode
- `delivery_wait_time`: Configured wait time at delivery location

## 🔬 Technical Implementation

### **UAV-CBS Implementation**
- **Based on**: Ho et al. "Multi-Agent Path Finding for UAV Traffic Management" (AAMAS 2019)
- **Features**: Geometric capsule conflict detection, 3D A* low-level search, heterogeneous agent support
- **Search Strategy**: Complete tree search with optimal solutions
- **Complexity**: Exponential in worst-case, polynomial for many practical instances

### **UAV-ECBS Implementation**  
- **Based on**: Enhanced CBS with focal search and suboptimality bounds
- **Features**: Configurable w-admissible search, conflict-based focal lists
- **Search Strategy**: Bounded-suboptimal with quality guarantees
- **Complexity**: Faster than CBS while maintaining solution quality within w-bound

### **LNS Implementation**
- **Based on**: Adaptive Large Neighborhood Search with multi-armed bandits
- **Features**: Non-stationary bandit algorithms (α-UCB, ε-Greedy), multiple destruction heuristics
- **Search Strategy**: Iterative improvement with intelligent neighborhood selection
- **Complexity**: Polynomial time, highly scalable

## 📚 References

1. **Ho et al.** "Multi-Agent Path Finding for UAV Traffic Management" (AAMAS 2019)
2. **Sharon et al.** "Conflict-Based Search for Optimal Multi-Agent Path Finding" (Artificial Intelligence 2015)  
3. **Barer et al.** "Suboptimal Variants of the Conflict-Based Search Algorithm for the Multi-Agent Pathfinding Problem" (SOCS 2014)
4. **Li et al.** "Anytime Multi-Agent Path Finding via Large Neighborhood Search" (IJCAI 2021)

## 🏗️ Dependencies

- **C++ Standard**: C++14 or higher
- **CMake**: 3.10 or higher  
- **Boost**: 1.81.0 (program_options, tokenizer)
- **Eigen**: 3.3 (linear algebra)
- **Python**: 3.10+ (for analysis scripts)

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






