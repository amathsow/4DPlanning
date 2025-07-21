#pragma once
#include "common.h"
#include "CBSNode.h"
#include "SingleAgentSolver.h"
#include "SIPP.h"
#include <vector>
#include <queue>
#include <unordered_map>
#include <set>
#include <memory>
#include <fstream>

// Forward declarations
class UAV_CBSNode;
class UAVAgent;

// UAV-specific conflict types from Ho et al. 2019
enum class UAVConflictType {
    VERTEX,     // Same location at same time
    EDGE,       // Swapping locations
    FOLLOWING,  // Following too closely
    HEAD_ON,    // Head-on collision
    SEPARATION  // Minimum separation violation
};

// Geometric constraint representation (capsule volume)
struct CapsuleVolume {
    int start_location, end_location;  // Line segment endpoints
    double radius;                     // Agent radius
    int start_time, end_time;         // Conflict interval
    
    CapsuleVolume(int start_loc, int end_loc, double r, int start_t, int end_t)
        : start_location(start_loc), end_location(end_loc), radius(r), 
          start_time(start_t), end_time(end_t) {}
};

// Enhanced UAV constraint
struct UAVConstraint {
    int agent_id;
    CapsuleVolume occupied_space;
    int conflict_start_time, conflict_end_time;  // Conflict interval IC
    
    UAVConstraint(int agent, const CapsuleVolume& space, int start_t, int end_t)
        : agent_id(agent), occupied_space(space), 
          conflict_start_time(start_t), conflict_end_time(end_t) {}
};

// UAV conflict structure
struct UAVConflict {
    UAVConflictType type;
    int agent1, agent2;
    int location1, location2;  // -1 if not applicable
    int timestep1, timestep2;
    double separation_distance;
    
    // Conflict interval and geometric information
    int conflict_start_time, conflict_end_time;  // IC interval
    CapsuleVolume capsule1, capsule2;            // Occupied spaces
    
    UAVConflict(UAVConflictType t, int a1, int a2, int loc1, int loc2, int time1, int time2, 
                int ic_start, int ic_end, const CapsuleVolume& cap1, const CapsuleVolume& cap2, double sep = 0.0)
        : type(t), agent1(a1), agent2(a2), location1(loc1), location2(loc2), 
          timestep1(time1), timestep2(time2), conflict_start_time(ic_start), conflict_end_time(ic_end),
          capsule1(cap1), capsule2(cap2), separation_distance(sep) {}
};

// Enhanced agent structure for heterogeneous UAVs
struct UAVAgent {
    int id;
    double radius;          // UAV size
    double speed;           // UAV speed
    double start_time;      // Departure time
    int start_location;
    int goal_location;
    bool is_round_trip;     // Round-trip operation
    double delivery_wait_time;
    
    // Path storage (no path planner - CBS uses its own A* search)
    Path path;
    
    UAVAgent(int id, double r, double s, double st, int start_loc, int goal_loc, 
             const Instance& instance, bool round_trip = false, double wait_time = 0.0)
        : id(id), radius(r), speed(s), start_time(st), start_location(start_loc), 
          goal_location(goal_loc), is_round_trip(round_trip), delivery_wait_time(wait_time) {
        // No path planner initialization - CBS handles path planning internally
    }
};

// UAV CBS Node
class UAV_CBSNode : public CBSNode {
public:
    std::vector<UAVConflict> uav_conflicts;
    UAVConflict* chosen_conflict = nullptr;
    
    // Geometric constraints for each agent (replaces discrete constraints)
    std::vector<UAVConstraint> geometric_constraints;
    
    // Spatio-temporal pruning bounds (from Ho et al. 2019)
    struct PruningBounds {
        double min_x, max_x, min_y, max_y, min_z, max_z;
        int min_time, max_time;
    } pruning_bounds;
    
    UAV_CBSNode() : CBSNode() {}
    
    std::string getName() const override { return "UAV CBS Node"; }
    
    // ECBS comparator for focal search (conflict-based)
    struct compare_node_by_conflicts {
        bool operator()(const UAV_CBSNode* n1, const UAV_CBSNode* n2) const {
            // First priority: number of conflicts (fewer is better)
            if (n1->uav_conflicts.size() != n2->uav_conflicts.size())
                return n1->uav_conflicts.size() > n2->uav_conflicts.size();
            // Tie-breaker: f-value (g + h, lower is better)
            return (n1->g_val + n1->h_val) > (n2->g_val + n2->h_val);
        }
    };
};

// Main UAV CBS class implementing Ho et al. 2019
class UAV_CBS {
private:
    std::vector<UAVAgent> agents;
    const Instance& instance;
    double time_limit;
    int screen;
    
    // Algorithm parameters
    double min_separation_distance = 1.0;  // NOT USED - kept for compatibility (uses agent radii only for LNS consistency)
    bool use_batching = true;              // Batch vs incremental processing
    bool use_spatio_temporal_pruning = true;
    
    // ECBS-specific parameters
    bool use_ecbs = false;           // Enable ECBS mode
    double suboptimality_bound = 1.0; // w parameter (1.0 = optimal, >1.0 = suboptimal)
    bool use_focal_search = false;    // Use focal search in low-level
    
    // Search trees
    std::priority_queue<UAV_CBSNode*, std::vector<UAV_CBSNode*>, UAV_CBSNode::compare_node_by_f> open_list;
    std::vector<UAV_CBSNode*> all_nodes;
    
    // ECBS focal search structures
    std::priority_queue<UAV_CBSNode*, std::vector<UAV_CBSNode*>, UAV_CBSNode::compare_node_by_conflicts> focal_list;
    double focal_list_threshold = 0.0;
    
    // Statistics
    int num_expanded = 0;
    int num_generated = 0;
    double runtime = 0.0;
    
public:
    UAV_CBS(const Instance& instance, std::vector<UAVAgent>& agents, double time_limit = 60.0, int screen = 1,
             bool use_ecbs_mode = false, double w = 1.0, bool focal_search = false)
        : instance(instance), agents(agents), time_limit(time_limit), screen(screen),
          use_ecbs(use_ecbs_mode), suboptimality_bound(w), use_focal_search(focal_search) {}
    
    ~UAV_CBS();
    
    // ECBS configuration
    void setECBSMode(bool enable) { use_ecbs = enable; }
    void setSuboptimalityBound(double w) { suboptimality_bound = w; }
    void setFocalSearch(bool enable) { use_focal_search = enable; }
    bool isECBSMode() const { return use_ecbs; }
    
    // Main solving function
    bool solve();
    
    // Core CBS functions adapted for UAVs
    UAV_CBSNode* selectNode();
    std::vector<UAVConflict> findConflicts(const std::vector<Path>& paths);
    UAVConflict selectConflict(const std::vector<UAVConflict>& conflicts);
    std::vector<UAV_CBSNode*> generateChildren(UAV_CBSNode* node);
    bool validateNode(UAV_CBSNode* node);
    
    // ECBS-specific functions
    UAV_CBSNode* selectNodeECBS();
    void updateFocalList();
    bool isInFocalBound(UAV_CBSNode* node) const;
    
    // UAV-specific functions from Ho et al. 2019
    bool checkSeparationConstraint(const UAVAgent& agent1, const UAVAgent& agent2, 
                                  int loc1, int loc2, int time1, int time2);
    double calculateSeparationDistance(const UAVAgent& agent1, const UAVAgent& agent2,
                                     int loc1, int loc2, int time1, int time2);
    
    // Geometric conflict detection (Section 3.2 in paper)
    bool detectGeometricConflict(const UAVAgent& agent1, const UAVAgent& agent2,
                                const Path& path1, const Path& path2, int t1, int t2);
    CapsuleVolume createCapsuleVolume(const UAVAgent& agent, int start_loc, int end_loc, 
                                    int start_time, int end_time);
    bool capsuleIntersection(const CapsuleVolume& capsule1, const CapsuleVolume& capsule2);
    
    // Enhanced constraint handling
    std::vector<UAVConstraint> createGeometricConstraints(const UAVConflict& conflict);
    bool satisfiesGeometricConstraints(const UAVAgent& agent, int from_loc, int to_loc, 
                                     int current_time, int next_time, 
                                     const std::vector<UAVConstraint>& constraints);
    
    // Helper methods for geometric calculations
    double calculateMinSegmentDistance(double x1s, double y1s, double z1s, 
                                     double x1e, double y1e, double z1e,
                                     double x2s, double y2s, double z2s,
                                     double x2e, double y2e, double z2e);
    
    // Spatio-temporal pruning (Section 4.2 in paper)
    void computePruningBounds(UAV_CBSNode* node);
    bool isPrunedByBounds(const UAVAgent& agent, int location, int timestep, 
                         const UAV_CBSNode::PruningBounds& bounds);
    
    // Batching method (Section 4.3 in paper)
    bool solveBatch(std::vector<UAVAgent>& batch_agents);
    bool solveIncremental(std::vector<UAVAgent>& agents);
    
    // Low-level search (CBS A* with geometric constraints)
    Path findPathWithConstraints(const UAVAgent& agent, const std::vector<UAVConstraint>& constraints);
    
    // A* search node for low-level search
    struct AStarNode {
        int location;
        int timestep;
        double g_cost;      // Cost from start
        double h_cost;      // Heuristic cost to goal
        double f_cost;      // Total cost
        AStarNode* parent;
        
        AStarNode(int loc, int t, double g, double h, AStarNode* p = nullptr)
            : location(loc), timestep(t), g_cost(g), h_cost(h), f_cost(g + h), parent(p) {}
    };
    
    // A* utilities
    double calculateHeuristic(int from_loc, int to_loc, double speed);
    std::vector<int> getNeighbors(int location);
    std::vector<int> reconstructPath(AStarNode* goal_node);
    
    // Round-trip operations (Section 4.4 in paper)
    Path planRoundTripPath(UAVAgent& agent, const std::vector<UAVConstraint>& constraints);
    
    // Utilities
    void printSolution();
    void writeSolutionToFile(const std::string& filename);
    void writeResultToFile(const std::string& name, bool success = true) const;  // LNS-compatible CSV format
    double getSolutionCost();
    bool validateSolution();
    
    // Getters
    int getNumExpanded() const { return num_expanded; }
    int getNumGenerated() const { return num_generated; }
    double getRuntime() const { return runtime; }
    std::vector<Path> getSolutionPaths();
}; 