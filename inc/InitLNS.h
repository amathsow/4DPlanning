#pragma once
#include "BasicLNS.h"

// Destroy heuristic for LNS - only Collision-based is used in DTAPP-IICR
enum init_destroy_heuristic { COLLISION_BASED };

class InitLNS : public BasicLNS
{
public:
    vector<Agent>& agents;
    int num_of_colliding_pairs = 0;

    InitLNS(const Instance& instance, vector<Agent>& agents, double time_limit,
            int neighbor_size, int screen,
            bool enable_round_trip = false, double delivery_wait_time = 300.0, bool enable_pruning = true);

    bool getInitialSolution();
    bool run();
    void writeIterStatsToFile(const string & file_name) const;
    void writeResultToFile(const string & file_name, int sum_of_distances, double preprocessing_time) const;
    string getSolverName() const override { 
        string base_name = "InitLNS(" + replan_algo_name + ")";
        if (enable_round_trip) {
            base_name += "_RoundTrip(wait=" + std::to_string(static_cast<int>(delivery_wait_time)) + ")";
        }
        return base_name;
    }

    void printPath() const;
    void printResult();
    void clear(); // delete useless data to save memory

    bool validatePathTable() const;
    void acceptNeighbor();

private:
    string replan_algo_name;
    init_destroy_heuristic init_destroy_strategy = COLLISION_BASED;

    // Round-trip configuration
    bool enable_round_trip = false;
    double delivery_wait_time = 300.0;
    
    // Direction-based pruning configuration
    bool enable_pruning = true;

    PathTableWC path_table; // 1. stores the paths of all agents in a time-space table;
    // 2. avoid making copies of this variable as much as possible.

    vector<set<int>> collision_graph;
    vector<int> goal_table;

    bool runPP();
    bool runGCBS();
    bool runPBS();

    bool updateCollidingPairs(set<pair<int, int>>& colliding_pairs, int agent_id, const Path& path) const;

    bool generateNeighborByCollisionGraph();

    // int findRandomAgent() const;
    // Case 1 of the paper (Sec. 4.5): spatial random walk from agent_id's position at a random time;
    // returns the first UAV not in `exclude` whose safety buffer overlaps the walker
    // (distance < r_a + r_b + gamma, same exemptions as the collision graph), NO_AGENT if none
    int randomWalk(int agent_id, const set<int>& exclude);

    void printCollisionGraph() const;

    static unordered_map<int, set<int>>& findConnectedComponent(const vector<set<int>>& graph, int vertex,
            unordered_map<int, set<int>>& sub_graph);

    bool hasCollision(const Agent& agent1, const Agent& agent2) const;
    int num_mismatches = 0;                         // [diagnostic]
    void reportMismatch(int id, size_t new_pairs);  // [diagnostic]
    void printRemainingCollisions() const;          // [diagnostic]

    bool verifyAgentNFZCompliance(const Agent& agent) const;
    
    // Helper functions for round-trip cost calculation
    int calculateSpeedAwareCost() const;
    int calculateStepBasedDistances() const;
};
