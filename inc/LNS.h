#pragma once
#include "BasicLNS.h"
#include "InitLNS.h"

//pibt related
#include "simplegrid.h"
#include "simplegrid3d.h"
#include "pibt_agent.h"
#include "problem.h"
#include "mapf.h"
#include "pibt.h"
#include "pps.h"
#include "winpibt.h"

enum destroy_heuristic { RANDOMAGENTS, RANDOMWALK, HOTSPOTS, INTERSECTION, DESTROY_COUNT };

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
    double delivery_wait_time = 300.0;       // Delivery wait time in timesteps (5 minutes = 300 seconds)
    
    // Direction-based pruning configuration
    bool enable_pruning = true;              // Enable direction-based neighbor pruning in SIPP

    LNS(const Instance& instance, double time_limit,
        const string & init_algo_name, const string & replan_algo_name, const string & destroy_name,
        int neighbor_size, int num_of_iterations, bool init_lns, const string & init_destroy_name, bool use_sipp,
        int screen, PIBTPPS_option pipp_option, const string & bandit_algorithm_name, int neighborhoodSizes,double alphaUCB, double initialEpsilon, double lambdaDecay, double decayWindow,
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
    destroy_heuristic destroy_strategy = RANDOMAGENTS;
    int num_of_iterations;
    string init_destroy_name;
    PIBTPPS_option pipp_option;

    double initial_decayWindow; 
    bool initial_decayWindow_set = false;
    double temperature= 10000; // temprature for Boltzmann distribution

    double calculatePathEntropy(const Agent& agent);
    double calculateLocationEntropy( int location, int timestep);
    std::vector<std::pair<int, double>> computeAgentEntropies();

    void randomWalkWithEntropy(int agent_id, int start_location, int start_timestep,
                    std::set<int>& conflicting_agents, int neighbor_size,
                    int upperbound);

    PathTable path_table; // 1. stores the paths of all agents in a time-space table;
    // 2. avoid making copies of this variable as much as possible.
    unordered_set<int> tabu_list; // used by randomwalk strategy
    list<int> intersections;

    bool runEECBS();
    bool runCBS();
    bool runPP();
    bool runPIBT();
    bool runPPS();
    bool runWinPIBT();


    MAPF preparePIBTProblem(vector<int>& shuffled_agents);
    void updatePIBTResult(const PIBT_Agents& A, vector<int>& shuffled_agents);

    void chooseDestroyHeuristicbyALNS();

    bool generateNeighborBySynchroizedRandomWalk();
    bool generateNeighborByHotspots();
    bool generateNeighborByIntersection();

    int findMostDelayedAgent();
    int findRandomAgent() const;
    void randomWalk(int agent_id, int start_location, int start_timestep,
                    set<int>& neighbor, int neighbor_size, int upperbound);


    void synchronizedRandomWalk(const vector<int>& seed_agents, set<int>& conflicting_agents, int target_size);
    
    

    bool runPIBT(double lean, bool winPIBT = false);
    int calculateSpeedAwareCost() const;
    std::tuple<int, int, int> calculateRoundTripCosts() const;  // Returns (outbound_cost, return_cost, total_cost)
    std::pair<Path, Path> splitRoundTripPath(const Path& full_path) const;  // Returns (outbound_path, return_path)
};
