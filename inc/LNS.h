#pragma once
#include "BasicLNS.h"
#include "InitLNS.h"

// DTAPP-IICR: Delivery-Time Aware Prioritized Planning with Iterative Conflict Resolution
// This class orchestrates the LNS-based planning framework for UAV preflight planning

class LNS : public BasicLNS
{
public:
    vector<Agent> agents;
    double preprocessing_time = 0;
    double initial_solution_runtime = 0;
    int initial_sum_of_costs = -1;
    int sum_of_costs_lowerbound = -1;
    int sum_of_distances = -1;
    int restart_times = 0;

    // Round-trip configuration
    bool enable_round_trip = false;          // Enable round-trip planning
    double delivery_wait_time = 10.0;        // Delivery wait time in timesteps 
    
    // Direction-based pruning configuration
    bool enable_pruning = true;              // Enable direction-based neighbor pruning in SIPP

    // Simplified constructor for DTAPP-IICR
    LNS(const Instance& instance, double time_limit,
        int neighbor_size, int num_of_iterations, bool init_lns,
        int screen,
        bool enable_round_trip = false, double delivery_wait_time = 300.0, bool enable_pruning = true);
    ~LNS();
    
    bool getInitialSolution();
    bool run();
    void validateSolution() const;
    void writeIterStatsToFile(const string & file_name) const;
    void writeResultToFile(const string & file_name) const;
    void writePathsToFile(const string & file_name) const;
    void writeOutboundPathsToFile(const string & base_file_name) const;
    void writeReturnPathsToFile(const string & base_file_name) const;
    string getSolverName() const override;
    bool verifyNFZCompliance();

private:
    InitLNS* init_lns = nullptr;
    string init_algo_name;
    string replan_algo_name;
    bool use_init_lns; // use LNS to find initial solutions
    int num_of_iterations;
    string init_destroy_name;

    PathTable path_table; // stores the paths of all agents in a time-space table
    unordered_set<int> tabu_list;

    bool runPP();
    
    int calculateSpeedAwareCost() const;
    std::tuple<int, int, int> calculateRoundTripCosts() const;
    std::pair<Path, Path> splitRoundTripPath(const Path& full_path, int goal_location) const;
};
