#pragma once
#include "common.h"
#include "SpaceTimeAStar.h"
#include "SIPP.h"
#include <random>

// Agent structure - represents a single UAV agent with its path planner
struct Agent
{
    int id;
    SingleAgentSolver* path_planner = nullptr; // start, goal, and heuristics are stored in the path planner
    Path path;

    Agent(const Instance& instance, int id, bool sipp) : id(id)
    {
        if(sipp)
            path_planner = new SIPP(instance, id);
        else
            path_planner = new SpaceTimeAStar(instance, id);
    }
    ~Agent(){ delete path_planner; }

    int getNumOfDelays() const
    {
        return (int) path.size() - 1 - path_planner->my_heuristic[path_planner->start_location];
    }
};

// Neighbor structure - represents a neighborhood of agents for LNS replanning
struct Neighbor
{
    vector<int> agents;
    int sum_of_costs;
    int old_sum_of_costs;
    set<pair<int, int>> colliding_pairs;  // id1 < id2
    set<pair<int, int>> old_colliding_pairs;  // id1 < id2
    vector<Path> old_paths;
    double success_rate = 1.0; // Success rate: planned agents / total agents to plan
};

// BasicLNS - Base class for LNS-based planners (DTAPP-IICR)
class BasicLNS
{
public:
    // Statistics
    int num_of_failures = 0; // #replanning that fails to find any solutions
    list<IterationStats> iteration_stats; // Stats about each iteration
    double runtime = 0;
    double average_group_size = -1;
    int sum_of_costs = 0;

    // Simplified constructor for DTAPP-IICR
    BasicLNS(const Instance& instance, double time_limit, int neighbor_size, int screen);
    
    virtual ~BasicLNS() = default;
    virtual string getSolverName() const = 0;

protected:
    // Input parameters
    const Instance& instance; // Avoid making copies of this variable as much as possible
    double time_limit;
    double replan_time_limit; // Time limit for replanning
    int neighbor_size;
    int screen;
    
    // Helper variables
    high_resolution_clock::time_point start_time;
    Neighbor neighbor;
};
