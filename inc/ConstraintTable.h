#pragma once
#include "common.h"
#include "CBSNode.h"
#include "PathTable.h"
#include <cmath>

struct Point3D {
    double x, y, z;
    Point3D(double x = 0, double y = 0, double z = 0) : x(x), y(y), z(z) {}
    
    double distance(const Point3D& other) const {
        double dx = x - other.x;
        double dy = y - other.y;
        double dz = z - other.z;
        return sqrt(dx*dx + dy*dy + dz*dz);
    }
};

struct Vector3D {
    double x, y, z;
    Vector3D(double x = 0, double y = 0, double z = 0) : x(x), y(y), z(z) {}
    
    double dot(const Vector3D& other) const {
        return x*other.x + y*other.y + z*other.z;
    }
    
    double magnitude() const {
        return sqrt(x*x + y*y + z*z);
    }

    Vector3D normalize() const {
        double mag = magnitude();
        if (mag > 0) {
            return Vector3D(x/mag, y/mag, z/mag);
        }
        return *this;
    }
};

class ConstraintTable
{
public:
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

    struct Conflict {
        ConflictType type = NONE;
        double time = 0;
        double distance = 0;
        size_t agent1 = 0;
        size_t agent2 = 0;
        Point3D pos1;
        Point3D pos2;
        Vector3D vel1;
        Vector3D vel2;
    };

	int length_min = 0;
	int length_max = MAX_TIMESTEP;
	size_t num_col;
	size_t map_size;
    const PathTable * path_table_for_CT; // Hard constraints from other agents' paths
    const PathTableWC * path_table_for_CAT; // Soft constraints from other agents' paths

    // New members for agent properties
    unordered_map<size_t, AgentInfo> agent_info;
    double global_safety_distance = 1.0;

	int getHoldingTime(int location, int earliest_timestep) const; // the earliest timestep that the agent can hold the location after earliest_timestep
    int getMaxTimestep() const; // everything is static after the max timestep
    int getLastCollisionTimestep(int location) const; // returns the last timestep when the agent was at location
	bool constrained(size_t loc, int t) const; // returns true if the agent is constrained at location loc at timestep t
    bool constrained(size_t curr_loc, size_t next_loc, int next_t) const; // returns true if the agent is constrained at edge (curr_loc, next_loc) at timestep next_t
	int getNumOfConflictsForStep(size_t curr_id, size_t next_id, int next_timestep) const; // returns the number of conflicts for the given step
	bool hasConflictForStep(size_t curr_id, size_t next_id, int next_timestep) const; // returns true if there is a conflict for the given step
    bool hasEdgeConflict(size_t curr_id, size_t next_id, int next_timestep) const; // returns true if there is an edge conflict for the given step
    int getFutureNumOfCollisions(int loc, int t) const; // returns the number of future collisions for the given location and timestep

	ConstraintTable(size_t num_col, size_t map_size, const PathTable* path_table_for_CT = nullptr,
	        const PathTableWC * path_table_for_CAT = nullptr,
            double default_safety_distance = 1.0) :
            num_col(num_col), map_size(map_size), path_table_for_CT(path_table_for_CT),
            path_table_for_CAT(path_table_for_CAT),
            global_safety_distance(default_safety_distance) {}
	ConstraintTable(const ConstraintTable& other) { copy(other); }
    ~ConstraintTable() = default;

	void copy(const ConstraintTable& other);
	void init(const ConstraintTable& other) { copy(other); }
	void clear()
	{
	    ct.clear();
	    landmarks.clear();
	    cat.clear();
	    agent_info.clear();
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

    Conflict detectConflict(size_t agent1, size_t agent2, 
                          const Point3D& pos1, const Point3D& pos2,
                          const Vector3D& vel1, const Vector3D& vel2) const;

    bool willConflict(size_t agent1, size_t agent2, double time) const;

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

    // New helper methods
    Point3D getAgentPosition(size_t agent_id, double time) const;
    Vector3D getAgentVelocity(size_t agent_id, double time) const;
    double getRequiredSeparation(size_t agent1, size_t agent2) const;
};

