#pragma once
#include <boost/functional/hash.hpp>
#include "SingleAgentSolver.h"
#include "ReservationTable.h"

class SIPPNode: public LLNode
{
public:
	// define a typedefs for handles to the heaps (allow up to quickly update a node in the heap)
	typedef boost::heap::pairing_heap< SIPPNode*, compare<SIPPNode::compare_node> >::handle_type open_handle_t;
	typedef boost::heap::pairing_heap< SIPPNode*, compare<SIPPNode::secondary_compare_node> >::handle_type focal_handle_t;
	open_handle_t open_handle;
	focal_handle_t focal_handle;
	int high_generation; // End of interval (keep as int for now?)
    int high_expansion; // End of interval (keep as int for now?)
	bool collision_v;
	bool in_openlist = false;
    bool wait_at_goal = false;
    
    // New members for UTM application
    double radius = 1.0;  // Agent's physical radius
    double speed = 1.0;   // Agent's speed
    
    SIPPNode() : LLNode() {}
	SIPPNode(int loc, double g_val, double h_val, SIPPNode* parent, double timestep, int high_gen, int high_exp,
	        bool collision_v, int num_of_conflicts, double radius, double speed) :
            LLNode(loc, g_val, h_val, parent, timestep, num_of_conflicts), high_generation(high_gen), 
			high_expansion(high_exp), collision_v(collision_v),
            radius(radius), speed(speed)
            // collision_v(collision_v_unused) // Removed or repurposed
            {}
	SIPPNode(const SIPPNode& other) : 
        LLNode(other.location, other.g_val, other.h_val, other.parent, other.timestep, other.num_of_conflicts),
        high_generation(other.high_generation), high_expansion(other.high_expansion), 
        collision_v(other.collision_v), wait_at_goal(other.wait_at_goal),
        radius(other.radius), speed(other.speed) {}
	~SIPPNode() {}

	void copy(const SIPPNode& other) // copy everything except for handles
    {
	    LLNode::copy(other);
        high_generation = other.high_generation;
        high_expansion = other.high_expansion;
        collision_v = other.collision_v;
        wait_at_goal = other.wait_at_goal;
        radius = other.radius;
        speed = other.speed;
    }
	// The following is used by for generating the hash value of a nodes
	struct NodeHasher
	{
		std::size_t operator()(const SIPPNode* n) const
		{
            size_t seed = 0;
            boost::hash_combine(seed, n->location);
            boost::hash_combine(seed, n->high_generation);
            return seed;
		}
	};

	// The following is used for checking whether two nodes are equal
	// we say that two nodes, s1 and s2, are equal if
	// both are non-NULL and agree on the id and timestep
	struct eqnode
	{
		bool operator()(const SIPPNode* n1, const SIPPNode* n2) const
		{
			return (n1 == n2) ||
			            (n1 && n2 && n1->location == n2->location &&
				        n1->wait_at_goal == n2->wait_at_goal &&
				        n1->is_goal == n2->is_goal &&
                         n1->high_generation == n2->high_generation);
		}
	};
};

class SIPP: public SingleAgentSolver
{
public:

    // find path by SFIPP-ST

	Path findOptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lowerbound);
	pair<Path, int> findSuboptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lowerbound, double w);  // return the path and the lowerbound
    Path findPath(const ConstraintTable& constraint_table); // return A path that minimizes collisions, breaking ties by cost
    int getTravelTime(int start, int end, const ConstraintTable& constraint_table, int upper_bound);

	string getName() const { return "SIPP"; }

	SIPP(const Instance& instance, int agent):
		SingleAgentSolver(instance, agent) {}

    // Round-trip configuration
    bool enable_round_trip = false;
    double delivery_wait_time = 300.0; // Wait time at delivery location in timesteps
    
    // Collision handling mode
    bool soft_collision = true; // If true, count collisions; if false, avoid them completely
    
    // Direction-based pruning configuration
    bool enable_pruning = true; // Enable direction-based neighbor pruning
    
    // Round-trip setter methods
    void setRoundTripMode(bool enable, double wait_time = 300.0) {
        enable_round_trip = enable;
        delivery_wait_time = wait_time;
    }
    
    // Pruning setter method
    void setPruningMode(bool enable) {
        enable_pruning = enable;
    }

private:
	// define typedefs and handles for heap
	typedef boost::heap::pairing_heap< SIPPNode*, boost::heap::compare<LLNode::compare_node> > heap_open_t;
	typedef boost::heap::pairing_heap< SIPPNode*, boost::heap::compare<LLNode::secondary_compare_node> > heap_focal_t;
	heap_open_t open_list;
	heap_focal_t focal_list;

	// define typedef for hash_map
	typedef boost::unordered_map<SIPPNode*, list<SIPPNode*>, SIPPNode::NodeHasher, SIPPNode::eqnode> hashtable_t;
    hashtable_t allNodes_table;
    list<SIPPNode*> useless_nodes;
    
    // Pointer to the current constraint table being used
    const ConstraintTable* constraint_table = nullptr;

    void updatePath(const LLNode* goal, std::vector<PathEntry> &path);

	inline void pushNodeToOpenAndFocal(SIPPNode* node);
    inline void pushNodeToFocal(SIPPNode* node); 
    inline void eraseNodeFromLists(SIPPNode* node);
	void updateFocalList();
	void releaseNodes();
    bool dominanceCheck(SIPPNode* new_node);
	void printSearchTree() const;
	
	// Round-trip planning helper functions
	Path planRoundTripPath(const ConstraintTable& constraint_table);
	Path planSingleLeg(int start_loc, int goal_loc, double start_time, 
	                   const ConstraintTable& constraint_table);
	Path generateWaitingPath(int location, double start_time, double wait_duration);
	Path combinePathSegments(const Path& outbound, const Path& waiting, const Path& return_path);

	// In-flight collision check for InitLNS (soft_collision with the CAT path table). The search time is
	// the absolute time (= path index). True if the UAV at loc at any time in [t_from, t_to] would be
	// closer than r_i + r_j + 1 to another UAV in flight (ConstraintTable::blockedTimes).
	bool soft_check = false;
	int soft_handover_cell = -1; // outbound leg of a round trip: the delivery point (arrival = handover, not checked)
	bool softBlocked(int loc, int t_from, int t_to, const ConstraintTable& constraint_table) const;
};