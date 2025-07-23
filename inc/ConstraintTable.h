#pragma once
#include "common.h"
#include "CBSNode.h"
#include "PathTable.h"

class ConstraintTable
{
public:
	int length_min = 0;
	int length_max = MAX_TIMESTEP;
	size_t num_col;
	size_t num_rows;
	size_t num_depth = 4;
	size_t map_size;
    const PathTable * path_table_for_CT;
    const PathTableWC * path_table_for_CAT;

	int getHoldingTime(int location, int earliest_timestep) const; // the earliest timestep that the agent can hold the location after earliest_timestep
    int getMaxTimestep() const; // everything is static after the max timestep
    int getLastCollisionTimestep(int location) const;
	bool constrained(size_t loc, int t) const;
    bool constrained(size_t curr_loc, size_t next_loc, int next_t) const;
	int getNumOfConflictsForStep(size_t curr_id, size_t next_id, int next_timestep) const;
	bool hasConflictForStep(size_t curr_id, size_t next_id, int next_timestep) const;
    bool hasEdgeConflict(size_t curr_id, size_t next_id, int next_timestep) const;
    int getFutureNumOfCollisions(int loc, int t) const;

    struct AgentInfo {
        double start_time;
        double speed;
        double radius;
        double safety_distance;
        size_t start_location;
        size_t goal_location;
        AgentInfo(double st = 0, double sp = 1, double r = 1, double sd = 1, 
                 size_t sl = 0, size_t gl = 0) 
            : start_time(st), speed(sp), radius(r), safety_distance(sd),
              start_location(sl), goal_location(gl) {}
    };

    enum ConflictType {
        NONE,
        PURSUIT,     // Following too closely
        HEAD_ON,     // Approaching head-on
        INTERSECTION // Crossing paths
    };

    unordered_map<size_t, AgentInfo> agent_info;
    
    // Make this static so it's shared across all instances
    static double global_safety_distance;
    
    // Agent position cache for efficient collision checking
    mutable unordered_map<size_t, std::vector<size_t>> agent_position_cache;
    
    void buildAgentPositionCache() const;
    void clearAgentPositionCache() const { agent_position_cache.clear(); }

    // Helper function to get an agent's move at a specific timestep
    // Moved here as it's used by geometric collision checks
    std::pair<size_t, size_t> get_agent_move(size_t agent_id, int timestep) const;

    // Geometric conflict detection methods
    // Detect if there's a collision between two agent trajectories within a time interval
    bool hasGeometricCollision(size_t agent1_id, size_t agent1_from, size_t agent1_to, 
                              size_t agent2_id, size_t agent2_from, size_t agent2_to,
                              double t_start, double t_end) const;
                              
    // Calculate collision time between two agents following linear trajectories
    std::pair<bool, std::pair<double, double>> calculateTimeToCollision(
        size_t agent1_id, const std::tuple<double, double, double>& p1_start, const std::tuple<double, double, double>& v1,
        size_t agent2_id, const std::tuple<double, double, double>& p2_start, const std::tuple<double, double, double>& v2,
        double t_start, double t_end) const;
        
    // Get the conflict interval during which agents would be in collision
    std::pair<double, double> getConflictInterval(
        size_t agent1_id, size_t agent1_from, size_t agent1_to, 
        size_t agent2_id, size_t agent2_from, size_t agent2_to,
        double t_start, double t_end) const;
        
    // Checks for geometric collisions during a move for a specific agent
    // Moved from ReservationTable
    bool hasGeometricCollisionDuringMove(
        size_t moving_agent_id, int from, int to,
        double move_start_time, double move_end_time) const;

    // Check for geometric collisions during a wait for a specific agent
    // Moved from ReservationTable
    bool hasGeometricCollisionDuringWait(
        size_t waiting_agent_id, int location,
        double wait_start_time, double wait_end_time) const;

    // Calculate velocity vector based on locations and speed
    std::tuple<double, double, double> calculateVelocityVector(
        size_t agent_id, size_t from_loc, size_t to_loc) const;

    // Deprecated dynamic conflict detection methods (kept for backward compatibility)
    ConflictType detectConflictType(size_t agent1_id, size_t agent1_from, size_t agent1_to, 
                                   size_t agent2_id, size_t agent2_from, size_t agent2_to) const;
    
    bool hasPursuitConflict(size_t agent1_id, size_t agent1_from, size_t agent1_to, 
                            size_t agent2_id, size_t agent2_from, size_t agent2_to) const;
    
    bool hasHeadOnConflict(size_t agent1_id, size_t agent1_from, size_t agent1_to, 
                           size_t agent2_id, size_t agent2_from, size_t agent2_to) const;
    
    bool hasIntersectionConflict(size_t agent1_id, size_t agent1_from, size_t agent1_to, 
                                 size_t agent2_id, size_t agent2_from, size_t agent2_to) const;
    
    double getRequiredSeparation(size_t agent1_id, size_t agent2_id, ConflictType conflict_type) const;
    
    // Helper method to calculate direction vector between locations
    std::tuple<double, double, double> getDirectionVector(size_t from_loc, size_t to_loc) const;
    
    // Calculate dot product of two direction vectors to determine if agents are moving in similar directions
    double calculateDirectionSimilarity(const std::tuple<double, double, double>& dir1, 
                                      const std::tuple<double, double, double>& dir2) const;

	ConstraintTable(size_t num_col, size_t map_size, size_t num_depth = 1, const PathTable* path_table_for_CT = nullptr,
	        const PathTableWC * path_table_for_CAT = nullptr) :
            num_col(num_col), num_rows(map_size / (num_col * num_depth)), map_size(map_size), num_depth(num_depth), 
            path_table_for_CT(path_table_for_CT), path_table_for_CAT(path_table_for_CAT) {}
	ConstraintTable(const ConstraintTable& other) { copy(other); }
    ~ConstraintTable() = default;

	void copy(const ConstraintTable& other);
	void init(const ConstraintTable& other) { copy(other); }
	void clear()
	{
	    ct.clear();
	    landmarks.clear();
	    cat.clear();
	}
	void insert2CT(const HLNode& node, int agent); // build the constraint table for the given agent at the give node
	void insert2CT(const list<Constraint>& constraints, int agent); // insert constraints for the given agent to the constraint table
    void insert2CT(const Path& path); // insert a path to the constraint table
    void insert2CT(size_t loc, int t_min, int t_max); // insert a vertex constraint to the constraint table
    void insert2CT(size_t from, size_t to, int t_min, int t_max); // insert an edge constraint to the constraint table
    void insert2CAT(int agent, const vector<Path*>& paths); // build the conflict avoidance table using a set of paths
    void insert2CAT(const Path& path); // insert a path to the collision avoidance table
     // New methods for agent properties and conflict detection
    void setAgentInfo(size_t agent_id, double start_time, double speed, 
                     double radius, double safety_distance,
                     size_t start_location, size_t goal_location) {
        agent_info[agent_id] = AgentInfo(start_time, speed, radius, safety_distance,
                                        start_location, goal_location);
    }

    // Helper method to calculate travel time between locations
    double getTravelTime(size_t start_loc, size_t end_loc, double agent_speed) const;

    // Helper method to convert location ID to 3D coordinates
    std::tuple<double, double, double> locationToCoords(size_t loc) const;

    // Add NFZ constraint storage
    void insertNFZConstraints(const std::vector<std::tuple<int, int, int>>& nfz_data) {
        nfz_constraints = nfz_data;
    }

protected:
    friend class ReservationTable;
    typedef unordered_map<size_t, list< pair<int, int> > > CT; // constraint table
	CT ct; // location -> time range, or edge -> time range
	int ct_max_timestep = 0;
    typedef vector< vector<bool> > CAT;
    CAT cat;
	int cat_max_timestep = 0;
	vector<int> cat_goals;
    map<int, size_t> landmarks; // <timestep, location>: the agent must be at the given location at the given timestep

    void insertLandmark(size_t loc, int t); // insert a landmark, i.e., the agent has to be at the given location at the given timestep
	list<pair<int, int> > decodeBarrier(int B1, int B2, int t) const;
    inline size_t getEdgeIndex(size_t from, size_t to) const { return (1 + from) * map_size + to; }

    // Add NFZ constraint storage
    std::vector<std::tuple<int, int, int>> nfz_constraints; // <location, t_start, t_end>
};