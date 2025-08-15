#pragma once
#include "Instance.h"
#include "ConstraintTable.h"

class LLNode // low-level node
{
public:
	int location = 0;
	// double g_val = 0; // Cost so far (time)
    double timestep = 0.0; // Use double for time
	double g_val = 0.0; // g_val is often the same as timestep in time-optimal search
	double h_val = 0.0; // Heuristic (estimated time remaining)
	LLNode* parent = nullptr;
	// int timestep = 0; // Replaced by double
	int num_of_conflicts = 0; // Meaning might change or be unused
	bool in_openlist = false;
	bool wait_at_goal = false; // the action is to wait at the goal vertex or not. This is used for >lenghth constraints
    bool is_goal = false;
	// the following is used to comapre nodes in the OPEN list
	struct compare_node
	{
		// returns true if n1 > n2 (note -- this gives us *min*-heap).
		bool operator()(const LLNode* n1, const LLNode* n2) const
		{
            double f1 = n1->g_val + n1->h_val;
            double f2 = n2->g_val + n2->h_val;
            if (std::abs(f1 - f2) < 1e-9) // Compare doubles with tolerance
            {
                // First tie-breaker: prefer fewer conflicts
                if (n1->num_of_conflicts != n2->num_of_conflicts) {
                    return n1->num_of_conflicts >= n2->num_of_conflicts; // Prefer fewer conflicts
                }
                
                // Second tie-breaker: prefer smaller h-values (closer to goal)
                if (std::abs(n1->h_val - n2->h_val) < 1e-9)
                {
                    return rand() % 2 == 0;   // break ties randomly
                }
                return n1->h_val >= n2->h_val;  // break ties towards smaller h_vals (closer to goal location)
            }
			return f1 >= f2; // Min-heap based on f-value
		}
	};  // used by OPEN (heap) to compare nodes (top of the heap has min f-val, and then highest g-val)

		// the following is used to compare nodes in the FOCAL list
	struct secondary_compare_node
	{
		bool operator()(const LLNode* n1, const LLNode* n2) const // returns true if n1 > n2
		{
			if (n1->num_of_conflicts != n2->num_of_conflicts) {
                 return n1->num_of_conflicts >= n2->num_of_conflicts; // Prefer fewer conflicts
            }
            // Tie-break using primary comparison (f-value)
            compare_node primary_compare;
            return primary_compare(n1, n2);
		}
	};  // used by FOCAL (heap) to compare nodes (top of the heap has min number-of-conflicts)


	LLNode(int location = 0, double g = 0, double h = 0, LLNode* parent = nullptr, double time = 0, int conflicts = 0) :
		location(location), g_val(g), h_val(h), parent(parent), timestep(time), num_of_conflicts(conflicts) {}
	LLNode(const LLNode& other) { copy(other); }
    ~LLNode()= default;

	void copy(const LLNode& other)
	{
		location = other.location;
		g_val = other.g_val;
		h_val = other.h_val;
		parent = other.parent;
		timestep = other.timestep;
		num_of_conflicts = other.num_of_conflicts;
		wait_at_goal = other.wait_at_goal;
		is_goal = other.is_goal;
	}
    inline double getFVal() const { return g_val + h_val; }
};

std::ostream& operator<<(std::ostream& os, const LLNode& node);

class SingleAgentSolver
{
public:
    uint64_t accumulated_num_expanded = 0;
    uint64_t accumulated_num_generated = 0;
    uint64_t accumulated_num_reopened = 0;
    uint64_t num_runs = 0;

    int num_collisions = -1;
	double runtime_build_CT = 0; // runtimr of building constraint table
	double runtime_build_CAT = 0; // runtime of building conflict avoidance table
	double runtime_path_finding = 0;
	double path_cost;
	double lower_bound = 0;
	double w = 1; // suboptimal factor

	int start_location;
	int goal_location;
	int agent_id;
	double start_time;
	double radius;
	double speed;
	
	vector<int> my_heuristic;  // this is the precomputed heuristic for this agent
	
	// Static cache for heuristics: goal_location -> heuristic_vector
	static std::map<int, std::vector<int>> heuristic_cache;
	
	// Flag to enable lazy heuristic computation
	mutable bool heuristics_computed = false;
	
	int compute_heuristic(int from, int to) const  // compute admissible heuristic between two locations
	{
		cout << "compute_heuristic" << endl;
		return max(get_DH_heuristic(from, to), instance.getManhattanDistance(from, to));
	}
	const Instance& instance;

    int getAgentId() const { return agent_id; }

	virtual Path findOptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lower_bound) = 0;
	virtual pair<Path, int> findSuboptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lowerbound, double w) = 0;  // return the path and the lowerbound
    virtual Path findPath(const ConstraintTable& constraint_table) = 0;  // return the path
    void findMinimumSetofColldingTargets(vector<int>& goal_table,set<int>& A_target);
    virtual int getTravelTime(int start, int end, const ConstraintTable& constraint_table, int upper_bound) = 0;
	virtual string getName() const = 0;

	list<int> getNextLocations(int curr) const; // including itself and its neighbors
	list<int> getNeighbors(int curr) const { return instance.getNeighbors(curr); }
    uint64_t getNumExpanded() const { return num_expanded; }

	SingleAgentSolver(const Instance& instance, int agent_id) :
		instance(instance), agent_id(agent_id)
	{
		start_location = instance.start_locations[agent_id];
		goal_location = instance.goal_locations[agent_id];
		start_time = instance.getAgentStartTime(agent_id);
		radius = instance.getAgentRadius(agent_id);
		speed = instance.getAgentSpeed(agent_id);
		// Skip heuristic computation during construction - compute lazily when needed
	}
	virtual ~SingleAgentSolver()= default;
    void reset()
    {
        if (num_generated > 0)
        {
            accumulated_num_expanded += num_expanded;
            accumulated_num_generated += num_generated;
            accumulated_num_reopened += num_reopened;
            num_runs++;
        }
        num_expanded = 0;
        num_generated = 0;
        num_reopened = 0;
    }

    void compute_heuristics();
    void ensure_heuristics_computed() const;

protected:
    uint64_t num_expanded = 0;
    uint64_t num_generated = 0;
    uint64_t num_reopened = 0;
	int min_f_val; // minimal f value in OPEN
	// int lower_bound; // Threshold for FOCAL

	int get_DH_heuristic(int from, int to) const { return abs(my_heuristic[from] - my_heuristic[to]); }
};

