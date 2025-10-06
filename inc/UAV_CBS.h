#pragma once
#include "Instance.h"
#include <vector>
#include <queue>
#include <unordered_map>
#include <set>
#include <memory>
#include <fstream>

// UAV-specific path definition (independent of common.h)
typedef std::vector<int> UAVPath;

// Forward declarations
class UAV_CBSNode;
class UAVAgent;

// UAV-specific conflict types (Ho et al. 2019)
enum class UAVConflictType {
    GEOMETRIC   // Any separation distance violation detected by time-to-collision (Equation 1)
};

// Geometric constraint representation (capsule volume)
struct CapsuleVolume {
    int start_location, end_location;
    double radius;
    int start_time, end_time;
    
    // Default constructor
    CapsuleVolume() : start_location(-1), end_location(-1), radius(0.0), start_time(-1), end_time(-1) {}
    
    CapsuleVolume(int start_loc, int end_loc, double r, int start_t, int end_t)
        : start_location(start_loc), end_location(end_loc), radius(r), start_time(start_t), end_time(end_t) {}
};

// Enhanced UAV constraint
struct UAVConstraint {
    int agent_id;
    CapsuleVolume occupied_space;
    double conflict_start_time, conflict_end_time;  // Conflict interval IC (use double for precise time)
    
    UAVConstraint(int agent, const CapsuleVolume& space, double start_t, double end_t)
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
    double conflict_start_time, conflict_end_time;  // IC interval (use double for precise time)
    CapsuleVolume capsule1, capsule2;            // Occupied spaces
    
    // Default constructor
    UAVConflict() : type(UAVConflictType::GEOMETRIC), agent1(-1), agent2(-1), 
                   location1(-1), location2(-1), timestep1(-1), timestep2(-1),
                   conflict_start_time(-1.0), conflict_end_time(-1.0), 
                   separation_distance(0.0) {}
    
    UAVConflict(UAVConflictType t, int a1, int a2, int loc1, int loc2, int time1, int time2, 
                double ic_start, double ic_end, const CapsuleVolume& cap1, const CapsuleVolume& cap2, double sep = 0.0)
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
    UAVPath path;
    
    UAVAgent(int id, double r, double s, double st, int start_loc, int goal_loc, 
             const Instance& instance, bool round_trip = false, double wait_time = 0.0)
        : id(id), radius(r), speed(s), start_time(st), start_location(start_loc), 
          goal_location(goal_loc), is_round_trip(round_trip), delivery_wait_time(wait_time) {
        // No path planner initialization - CBS handles path planning internally
    }
};

// UAV CBS Node
class UAV_CBSNode {
public:
    std::vector<UAVConflict> uav_conflicts;
    UAVConflict chosen_conflict;         // Changed from pointer to direct object
    bool has_chosen_conflict = false;    // Flag to indicate if chosen_conflict is valid
    UAV_CBSNode* parent = nullptr;           // Parent node
    
    // Agent paths and constraints
    std::vector<std::pair<int, UAVPath>> paths; // Agent paths in this node
    std::vector<UAVConstraint> constraints;  // Constraints for this node
    
    // Node cost values
    double g_val = 0.0;         // Cost from root to this node
    double h_val = 0.0;         // Heuristic value for ECBS
    
    // Spatio-temporal pruning bounds (from Ho et al. 2019)
    struct PruningBounds {
        double min_x, max_x, min_y, max_y, min_z, max_z;
        int min_time, max_time;
    } pruning_bounds;
    
    UAV_CBSNode() = default;
    
    // ECBS comparator for f-value (g + h)
    struct compare_node_by_f {
        bool operator()(const UAV_CBSNode* n1, const UAV_CBSNode* n2) const {
            return (n1->g_val + n1->h_val) > (n2->g_val + n2->h_val);
        }
    };
    
    // CBS comparator for conflict-based search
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
    double min_separation_distance = 0.5;  // Safety margin added to agent radii (r1 + r2 + safety_distance)
    bool use_sequential_batching = true;    // Sequential batch processing (Ho et al. 2019)
    bool use_spatio_temporal_pruning = true;
    double spatio_temporal_safety_margin = 2.0;  // Safety margin for pruning (larger = less aggressive)
    bool use_prioritized_conflicts = true; // Use conflict prioritization heuristics
    int max_nodes = 2000000;                // Increased for complex constraint scenarios
    double max_runtime = 6000.0;             // Maximum runtime in seconds
    
    // Sequential batch processing
    std::vector<std::vector<int>> agent_batches;  // Batches of agent indices
    std::vector<UAVPath> committed_paths;         // Paths from previous batches (spatio-temporal obstacles)
    int current_batch_index = 0;                  // Current batch being processed
    
    // ECBS-specific parameters
    bool use_ecbs = false;           // Enable ECBS mode
    double suboptimality_bound = 5.0; // w parameter (1.0 = optimal, >1.0 = suboptimal)
    bool use_focal_search = true;     // Enable focal search in low-level (should be true for ECBS)
    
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
             bool use_ecbs_mode = false, double w = 1.0, bool focal_search = false, bool enablePruning = true)
        : instance(instance), agents(agents), time_limit(time_limit), screen(screen),
          use_ecbs(use_ecbs_mode), suboptimality_bound(w), use_focal_search(focal_search), use_spatio_temporal_pruning(enablePruning) {}
    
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
    std::vector<UAVConflict> findConflicts(const std::vector<UAVPath>& paths);
    std::vector<UAVConflict> findBatchConflicts(const std::vector<UAVPath>& batch_paths, 
                                               const std::vector<int>& batch_agent_indices);
    UAVConflict selectConflict(const std::vector<UAVConflict>& conflicts);
    std::vector<UAV_CBSNode*> generateChildren(UAV_CBSNode* node);
    bool validateNode(UAV_CBSNode* node);
    
    // Enhanced conflict selection and sequential batching (Ho et al. 2019 optimizations)
    std::vector<UAVConflict> selectPrioritizedConflicts(const std::vector<UAVConflict>& conflicts);
    double calculateConflictPriority(const UAVConflict& conflict);
    std::vector<std::vector<int>> createSequentialBatches();  // Create batches for sequential processing
    bool processSequentialBatches();                          // Process all batches sequentially
    bool processSingleBatch(const std::vector<int>& batch_agents);  // Process one batch
    void commitBatchPaths(const std::vector<int>& batch_agents);    // Commit paths as obstacles
    bool hasConflictWithCommittedPaths(const UAVPath& path, int agent_id);  // Check Type 1 conflicts
    std::vector<UAVConstraint> createCommittedPathConstraints(int agent_id); // Convert committed paths to constraints
    double calculateSpatialDistance(int loc1, int loc2); // Helper for spatial distance calculation
    int calculatePathCost(const UAVPath& path, int agent_id);
    
    // ECBS-specific functions
    UAV_CBSNode* selectNodeECBS();
    void updateFocalList();
    bool isInFocalBound(UAV_CBSNode* node) const;
    
    // UAV-specific functions from Ho et al. 2019
    // Removed checkSeparationConstraint and calculateSeparationDistance - now using time-to-collision
    
    // Geometric conflict detection (Section 3.2 in paper)
    bool detectGeometricConflict(const UAVAgent& agent1, const UAVAgent& agent2,
                                const UAVPath& path1, const UAVPath& path2, int t1, int t2);
    CapsuleVolume createCapsuleVolume(const UAVAgent& agent, int start_loc, int end_loc, 
                                    int start_time, int end_time);
    bool capsuleIntersection(const CapsuleVolume& capsule1, const CapsuleVolume& capsule2);
    
    // Time to collision calculation (Equation 1 from Ho et al. 2019)
    std::pair<bool, std::pair<double, double>> calculateTimeToCollision(
        const CapsuleVolume& capsule1, const CapsuleVolume& capsule2);
    
    // Enhanced constraint handling
    std::vector<UAVConstraint> createGeometricConstraints(const UAVConflict& conflict);
    bool satisfiesGeometricConstraints(const UAVAgent& agent, int from_loc, int to_loc, 
                                      double current_time, double next_time, 
                                      const std::vector<UAVConstraint>& constraints);
    
    // ECBS relaxed constraint checking
    bool satisfiesRelaxedGeometricConstraints(const UAVAgent& agent, int from_loc, int to_loc, 
                                            double current_time, double next_time, 
                                            const std::vector<UAVConstraint>& constraints, double w);
    

    
    // Spatio-temporal pruning (Section 4.2 in paper) - Algorithm 1
    std::vector<std::vector<int>> conflict_sets;  // OConflict_i for each agent i
    void computeConflictSets();  // Algorithm 1: Spatio-Temporal Pruning
    bool hasTemporalOverlap(const UAVAgent& agent1, const UAVAgent& agent2);
    double shortestDistance(const UAVAgent& agent1, const UAVAgent& agent2, 
                           double common_start_time, double common_end_time);
    
    void computePruningBounds(UAV_CBSNode* node);
    bool isPrunedByBounds(const UAVAgent& agent, int location, int timestep, 
                         const UAV_CBSNode::PruningBounds& bounds);
    
    // Batching method (Section 4.3 in paper)
    bool solveBatch(std::vector<UAVAgent>& batch_agents);
    bool solveIncremental(std::vector<UAVAgent>& agents);
    
    // Low-level search (CBS A* with geometric constraints)
    UAVPath findPathWithConstraints(const UAVAgent& agent, const std::vector<UAVConstraint>& constraints, double w = 1.0);
    
    // ECBS-specific path finding with suboptimality bound
    UAVPath findSuboptimalPath(const UAVAgent& agent, const std::vector<UAVConstraint>& constraints, double w);
    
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
    
    // ECBS focal search structures (proper implementation)
    struct ECBSLists {
        std::priority_queue<UAV_CBSNode*, std::vector<UAV_CBSNode*>, UAV_CBSNode::compare_node_by_f> cleanup_list;
        std::priority_queue<UAV_CBSNode*, std::vector<UAV_CBSNode*>, UAV_CBSNode::compare_node_by_conflicts> focal_list;
        double cost_lowerbound = 0.0;
        double focal_threshold = 0.0;
    };
    
    ECBSLists ecbs_lists;  // ECBS-specific data structures
    
    // A* utilities
    double calculateHeuristic(int from_loc, int to_loc, double speed);
    std::vector<int> getNeighbors(int location);
    std::vector<int> reconstructPath(AStarNode* goal_node);
    
    // Round-trip operations (Section 4.4 in paper)
    UAVPath planRoundTripPath(UAVAgent& agent, const std::vector<UAVConstraint>& constraints);
    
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
    std::vector<UAVPath> getSolutionPaths();
}; 