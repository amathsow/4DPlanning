#include "SIPP.h"
#include <limits>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

// Helper struct for direction-based pruning
struct DirectionSector {
    int dx;
    int dy;
    int dz;
    
    bool operator==(const DirectionSector& other) const {
        return dx == other.dx && dy == other.dy && dz == other.dz;
    }
};

namespace std {
    template<>
    struct hash<DirectionSector> {
        size_t operator()(const DirectionSector& s) const {
            size_t seed = 0;
            boost::hash_combine(seed, s.dx);
            boost::hash_combine(seed, s.dy);
            boost::hash_combine(seed, s.dz);
            return seed;
        }
    };
}

// Cache for neighbors to avoid repeatedly computing the same set
std::unordered_map<int, std::vector<int>> neighbor_cache;
const size_t MAX_CACHE_SIZE = 10000; // Clear cache when it gets too large

// Get the normalized direction sector from current location to goal
DirectionSector getDirectionSector(const Instance& instance, int from_loc, int to_loc) {
    auto from_coords = instance.getCoordinate(from_loc);
    auto to_coords = instance.getCoordinate(to_loc);
    
    int dx = std::get<0>(to_coords) - std::get<0>(from_coords);
    int dy = std::get<1>(to_coords) - std::get<1>(from_coords);
    int dz = std::get<2>(to_coords) - std::get<2>(from_coords);
    
    // Normalize to -1, 0, 1
    dx = (dx == 0) ? 0 : (dx > 0 ? 1 : -1);
    dy = (dy == 0) ? 0 : (dy > 0 ? 1 : -1);
    dz = (dz == 0) ? 0 : (dz > 0 ? 1 : -1);
    
    return {dx, dy, dz};
}

// Check if a neighbor is in a promising direction toward the goal
bool isPromisingSector(const Instance& instance, int curr_loc, int next_loc, int goal_loc) {
    // Always consider waiting at current location as promising
    if (curr_loc == next_loc) return true;
    
    // Always consider the goal as promising
    if (next_loc == goal_loc) return true;
    
    // Get direction sectors
    DirectionSector goal_sector = getDirectionSector(instance, curr_loc, goal_loc);
    DirectionSector neighbor_sector = getDirectionSector(instance, curr_loc, next_loc);
    
    // Diagonal movement in the right direction is promising
    if (neighbor_sector.dx == goal_sector.dx && neighbor_sector.dy == goal_sector.dy) {
        return true;
    }
    
    // Orthogonal movement in the right direction is promising
    if ((neighbor_sector.dx == goal_sector.dx && neighbor_sector.dx != 0 && neighbor_sector.dy == 0) ||
        (neighbor_sector.dy == goal_sector.dy && neighbor_sector.dy != 0 && neighbor_sector.dx == 0)) {
        return true;
    }
    
    // In 3D, consider z-axis too
    if (neighbor_sector.dz == goal_sector.dz && neighbor_sector.dz != 0) {
        return true;
    }
    
    // Otherwise, not promising
    return false;
}

// Get pruned neighbors that are most promising for reaching the goal
std::vector<int> getPrunedNeighbors(const Instance& instance, int curr_loc, int goal_loc, bool generous = false) {
    // Check if we've cached this result
    if (neighbor_cache.find(curr_loc) != neighbor_cache.end()) {
        return neighbor_cache[curr_loc];
    }
    
    // Get all neighbors
    std::vector<int> all_neighbors;
    for (int loc : instance.getNeighbors(curr_loc)) {
        all_neighbors.push_back(loc);
    }
    
    // If being generous or at goal, return all neighbors
    if (generous || curr_loc == goal_loc) {
        neighbor_cache[curr_loc] = all_neighbors;
        return all_neighbors;
    }
    
    // Filter neighbors based on promising direction
    std::vector<int> pruned_neighbors;
    for (int loc : all_neighbors) {
        if (isPromisingSector(instance, curr_loc, loc, goal_loc)) {
            pruned_neighbors.push_back(loc);
        }
    }
    
    // FALLBACK: If no promising neighbors found, use all neighbors to avoid getting stuck
    if (pruned_neighbors.empty()) {
        pruned_neighbors = all_neighbors;
    }
    
    // Add the wait action (staying at current location)
    pruned_neighbors.push_back(curr_loc);
    
    // Cache the result
    neighbor_cache[curr_loc] = pruned_neighbors;
    
    // Clear cache if it gets too large
    if (neighbor_cache.size() > MAX_CACHE_SIZE) {
        neighbor_cache.clear();
    }
    
    return pruned_neighbors;
}

void SIPP::updatePath(const LLNode* goal, vector<PathEntry> &path)
{
    num_collisions = goal->num_of_conflicts;
    path.resize(goal->timestep + 1);

    const auto* curr = goal;
    while (curr->parent != nullptr)
    {
        const auto* prev = curr->parent;
        int t = prev->timestep + 1;
        while (t < curr->timestep)
        {
            path[t].location = prev->location;
            t++;
        }
        path[curr->timestep].location = curr->location;
        curr = prev;
    }
    assert(curr->timestep == 0);
    path[0].location = curr->location;
}


// find path by A*
// Returns a path that minimizes the collisions with the paths in the path table, breaking ties by the length
Path SIPP::findPath(const ConstraintTable& constraint_table)
{
    reset();
    // Store constraint table for use in other methods
    this->constraint_table = &constraint_table;
    
    // Create reservation table 
    ReservationTable reservation_table(constraint_table, goal_location,
                                     start_time, speed, radius);
    Path path;
    // Find the first interval where the start location vertex is free from hard constraints
    Interval first_vertex_interval;
    if (!reservation_table.find_first_vertex_safe_interval(first_vertex_interval, start_location, start_time)) {
        return path; // No safe start interval
    }

    if (get<0>(first_vertex_interval) > start_time) {
        cout << "No safe start interval found" << endl;
        return path;
    }
    
    // Calculate initial heuristic and node creation
    double earliest_start_time = std::max(start_time, static_cast<double>(get<0>(first_vertex_interval)));

    
    // Calculate heuristic components
    auto holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
    auto h_dist = constraint_table.getTravelTime(start_location, goal_location, speed);
    auto h_val = std::max(h_dist, static_cast<double>(holding_time));


    // Create start node
    auto start = new SIPPNode(
        start_location,         // loc
        0,                      // g_val (path cost from start, which is 0 for start node)
        h_val,                  // h_val
        nullptr,                // parent
        0.0,                    // timestep 
        get<1>(first_vertex_interval), // high_generation set to interval end time
        get<1>(first_vertex_interval), // high_expansion set to interval end time
        get<2>(first_vertex_interval), // collision_v
        get<2>(first_vertex_interval), // num_of_conflicts 
        radius,                 // agent radius
        speed                   // agent speed
    );
    
    pushNodeToFocal(start);

    while (!focal_list.empty())
    {
        auto* curr = focal_list.top();
        focal_list.pop();
        curr->in_openlist = false;
        num_expanded++;
        assert(curr->location >= 0);


        // check if poped node is goal node
        if (curr->location == goal_location) {
            updatePath(curr, path);
            break;
        }

        else if (curr->location == goal_location && // arrive at the goal location
                 !curr->wait_at_goal && // not wait at the goal location
                 curr->timestep >= holding_time) // the agent can hold the goal location afterward
            {
            int future_collisions = constraint_table.getFutureNumOfCollisions(curr->location, curr->timestep);
            cout << "future_collisions: " << future_collisions << endl;
            if (future_collisions == 0) {
                updatePath(curr, path);
                break;
            }
            // generate goal node, adding future penalties/collisions
            auto goal = new SIPPNode(*curr);
            goal->is_goal = true;
            goal->h_val = 0; // h=0 at goal
            goal->num_of_conflicts += future_collisions; // Add soft conflicts count
            if (dominanceCheck(goal)) {
                pushNodeToFocal(goal);
            } else {
                delete goal;
            }
            
        }

        // Get pruned neighbors using direction-based pruning
        std::vector<int> neighbor_locs = getPrunedNeighbors(instance, curr->location, goal_location);

        // Expansion to neighbors
        for (int next_location : neighbor_locs) // move to promising neighboring locations only
        {
            // Skip self for movement expansion (handled separately as waiting)
            if (next_location == curr->location) {
                continue;
            }
            
            // Calculate travel time and earliest possible arrival
            double travel_time = constraint_table.getTravelTime(curr->location, next_location, speed);
            double earliest_arrival_time = curr->timestep + travel_time;
            
            // Get vertex-safe intervals at the next location
            list<Interval> arrival_intervals = reservation_table.get_vertex_safe_intervals(
                next_location, earliest_arrival_time, constraint_table.length_max + 1.0);
                

            for (const auto& arrival_interval : arrival_intervals) {
                // Determine actual arrival time
                double arrival_time = std::max(earliest_arrival_time, static_cast<double>(get<0>(arrival_interval)));
                int arrival_timestep_int = static_cast<int>(arrival_time + 0.5); // Rounded integer time for checks
                
                // COMMENT OUT: Traditional discrete constraint checks
                // if (!constraint_table.constrained(next_location, arrival_timestep_int) &&
                //     !constraint_table.constrained(curr->location, next_location, arrival_timestep_int))
                
                // REPLACE WITH: Only geometric collision check
                bool has_geometric_collision = false;
                
                if (next_location != curr->location) {
                    // Moving - check geometric collision during move
                    double move_start_time = static_cast<double>(curr->timestep);
                    double move_end_time = static_cast<double>(arrival_timestep_int);
                    
                    has_geometric_collision = constraint_table.hasGeometricCollisionDuringMove(
                        this->agent_id, curr->location, next_location, 
                        move_start_time, move_end_time);
                } else {
                    // Waiting - check geometric collision during wait
                    double wait_start_time = static_cast<double>(curr->timestep);
                    double wait_end_time = static_cast<double>(arrival_timestep_int);
                    
                    has_geometric_collision = constraint_table.hasGeometricCollisionDuringWait(
                        this->agent_id, curr->location,
                        wait_start_time, wait_end_time);
                }
                
                // Only proceed if no geometric collision
                if (!has_geometric_collision)
                {
                    // Since hard vertex/edge/target/geometric conflicts are checked beforehand,
                    // the accumulated conflict count should ideally remain 0.
                    int next_conflicts = curr->num_of_conflicts; // Inherit parent count

                    double next_h_val = std::max(0.0,
                        constraint_table.getTravelTime(next_location, goal_location, speed));

                    auto next = new SIPPNode(next_location,            // loc
                                           arrival_time,             // g_val
                                           next_h_val,               // h_val
                                           curr,                     // parent
                                           arrival_time,             // timestep
                                           get<1>(arrival_interval), // high_gen (using end time)
                                           get<1>(arrival_interval), // high_exp (using end time)
                                           false,                  // collision_v (hard vertex conflict already checked)
                                           next_conflicts,           // num_of_conflicts (should be 0)
                                           curr->radius,
                                           curr->speed);

                    // Check dominance and add to open/focal list
                    if (dominanceCheck(next)) {
                        pushNodeToFocal(next);
                    } else {
                        delete next;
                    }
                }
            }
        }

        // Try waiting at current location (to next available interval)
        Interval wait_interval;
        double next_interval_start = curr->timestep + 1e-6; // Start search just after current time
        
        if (reservation_table.find_first_vertex_safe_interval(wait_interval, curr->location, next_interval_start)) {
            double wait_start_time = static_cast<double>(get<0>(wait_interval));
            
            // COMMENT OUT: Traditional discrete constraint checks
            // if (get<2>(wait_interval)) {
            //      continue; // Skip this wait interval
            // }

            // const PathTable* pt_wait = constraint_table.path_table_for_CT;
            // if (pt_wait != nullptr && pt_wait->goals[curr->location] < MAX_TIMESTEP && 
            //     wait_start_time >= pt_wait->goals[curr->location]) {
            //      continue; // Skip waiting at/after another agent reaches its goal here
            // }

            // *** Only generate node if NO geometric collision ***
            bool geom_wait_collision = constraint_table.hasGeometricCollisionDuringWait(
                   this->agent_id, curr->location, curr->timestep, wait_start_time);

            if (!geom_wait_collision)
            {
                // Calculate next conflict count for waiting (should remain 0)
                int next_wait_conflicts = curr->num_of_conflicts;

                // Generate node 
                double next_h_val = std::max(0.0,
                    constraint_table.getTravelTime(curr->location, goal_location, speed));

                auto next = new SIPPNode(curr->location,           // loc
                                      wait_start_time,        // g_val
                                      next_h_val,             // h_val
                                      curr,                   // parent
                                      wait_start_time,        // timestep
                                      get<1>(wait_interval),  // high_gen (using end time)
                                      get<1>(wait_interval),  // high_exp (using end time)
                                      false,                  // collision_v (hard vertex conflict already checked)
                                      next_wait_conflicts,    // num_of_conflicts (should be 0)
                                      curr->radius,
                                      curr->speed);

                next->wait_at_goal = (curr->location == goal_location);

                if (dominanceCheck(next)) {
                    pushNodeToFocal(next);
                } else {
                    delete next;
                }
            }
        }
    }

    // Clear the neighbor cache to free memory
    neighbor_cache.clear();
    
    releaseNodes();
    return path;
}
Path SIPP::findOptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
	const vector<Path*>& paths, int agent, int lowerbound)
{
	return findSuboptimalPath(node, initial_constraints, paths, agent, lowerbound, 1).first;
}
// find path by SIPP
// Returns a shortest path that satisfies the constraints of the give node  while
// minimizing the number of internal conflicts (that is conflicts with known_paths for other agents found so far).
// lowerbound is an underestimation of the length of the path in order to speed up the search.
pair<Path, int> SIPP::findSuboptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
	const vector<Path*>& paths, int agent, int lowerbound, double w)
{
    reset();
	this->w = w;
    // Store constraint table for use in other methods
    this->constraint_table = &initial_constraints;

	// build constraint table
    auto t = clock();
    ConstraintTable constraint_table(initial_constraints);
    constraint_table.insert2CT(node, agent);
	runtime_build_CT = (double)(clock() - t) / CLOCKS_PER_SEC;
	int holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
	t = clock();
    constraint_table.insert2CAT(agent, paths);
	runtime_build_CAT = (double)(clock() - t) / CLOCKS_PER_SEC;

	// build reservation table (no longer needs agent_id directly)
	ReservationTable reservation_table(constraint_table, goal_location, start_time, speed, radius);
    cout << "findSuboptimalPath - start_time: " << start_time << " speed: " << speed << " radius: " << radius << endl;

    Path path;
	num_expanded = 0;
	num_generated = 0;
	Interval interval;
	if (!reservation_table.find_first_vertex_safe_interval(interval, start_location, start_time)) {
		return {path, 0}; // Return empty path if no safe interval found
	}

    // Get agent properties for start node creation
    double agent_radius = radius; // Use class member variable
    double agent_speed = speed;   // Use class member variable

    // Also check constraint_table for specific agent info
    auto it = constraint_table.agent_info.find(agent);
    if (it != constraint_table.agent_info.end()) {
        agent_radius = it->second.radius;
        agent_speed = it->second.speed;
    }

    // Create start node with agent properties
    auto start = new SIPPNode(start_location, 0, max(my_heuristic[start_location], holding_time), nullptr, 0,
        get<1>(interval), get<1>(interval), get<2>(interval), get<2>(interval),
        agent_radius, agent_speed); // Use local variables instead of curr->
    min_f_val = max(holding_time, max((int)start->getFVal(), lowerbound));
    pushNodeToOpenAndFocal(start);

	while (!open_list.empty()) 
	{
		updateFocalList(); // update FOCAL if min f-val increased
		SIPPNode* curr = focal_list.top(); focal_list.pop();
		open_list.erase(curr->open_handle);
		curr->in_openlist = false;
		num_expanded++;

		// check if the popped node is a goal node
        if (curr->location == goal_location && // arrive at the goal location
			!curr->wait_at_goal && // not wait at the goal location
			curr->timestep >= holding_time) // the agent can hold the goal location afterward
        {
            updatePath(curr, path);
            break;
        }

        // Get pruned neighbors for better performance
        std::vector<int> next_locations = getPrunedNeighbors(instance, curr->location, goal_location);

        for (int next_location : next_locations) // move to neighboring locations
		{
            // Skip self since we handle waiting separately
            if (next_location == curr->location) {
                continue;
            }
            
			for (auto & i : reservation_table.get_vertex_safe_intervals(
				next_location, // Only need the target location
				static_cast<double>(curr->timestep + 1), // Earliest time to consider
				static_cast<double>(curr->high_expansion + 1))) // Upper bound
			{
			    // Declare next_timestep before using it in tie()
			    int next_timestep;
			    // Unpack only the 3 values from the Interval tuple
			    int next_high_generation, next_high_expansion;
			    bool has_collision;
			    tie(next_timestep, next_high_generation, has_collision) = i;
			    
			    // Set variables that were previously unpacked from a 5-tuple
			    bool next_v_collision = has_collision; // Vertex collision flag
			    bool next_e_collision = false; // Edge collision is no longer tracked separately
			    
			    // compute cost to next_id via curr node
			    int next_g_val = next_timestep;
			    double next_h_val = std::max(static_cast<double>(my_heuristic[next_location]), 
			                               curr->getFVal() - next_g_val);  // path max
			    if (next_g_val + next_h_val > reservation_table.constraint_table.length_max)
			        continue;
			    int next_conflicts = curr->num_of_conflicts +
			            //(int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
			            (int)next_v_collision + (int)next_e_collision;
			    auto next = new SIPPNode(next_location, next_g_val, next_h_val, curr, next_timestep,
			            next_high_generation, next_high_expansion, next_v_collision, next_conflicts,
                    agent_radius, agent_speed);
			    if (dominanceCheck(next))
			        pushNodeToOpenAndFocal(next);
			    else
			        delete next;
			}
		}  // end for loop that generates successors
		   
		// wait at the current location
		if (curr->high_expansion == curr->high_generation and
            reservation_table.find_first_vertex_safe_interval(interval, curr->location, 
                                                   static_cast<double>(curr->high_expansion)))
		{
		    auto next_timestep = get<0>(interval);
            double next_h_val = std::max(static_cast<double>(my_heuristic[curr->location]), 
                                       curr->getFVal() - next_timestep);  // path max
            auto next_collisions = curr->num_of_conflicts + (int)get<2>(interval);
            auto next = new SIPPNode(curr->location, next_timestep, next_h_val, curr, next_timestep,
                                     get<1>(interval), get<1>(interval), get<2>(interval), next_collisions,
                                     agent_radius, agent_speed);
            if (curr->location == goal_location)
                next->wait_at_goal = true;
            if (dominanceCheck(next))
                pushNodeToOpenAndFocal(next);
            else
                delete next;
		}
	}  // end while loop
	  
    // Clear the neighbor cache to free memory
    neighbor_cache.clear();
    
	// no path found
	releaseNodes();
	return {path, min_f_val};
}

int SIPP::getTravelTime(int start, int end, const ConstraintTable& constraint_table, int upper_bound)
{
    reset();
    // Store constraint table for use in other methods
    this->constraint_table = &constraint_table;
    
    min_f_val = -1; // this disables focal list
    int length = MAX_TIMESTEP;
    auto root = new SIPPNode(start, 0, compute_heuristic(start, end), nullptr, 0, 1, 1, 0, 0, 1.0, 1.0);
    pushNodeToOpenAndFocal(root);
    auto static_timestep = constraint_table.getMaxTimestep(); // everything is static after this timestep
    while (!open_list.empty())
    {
        auto curr = open_list.top(); open_list.pop();
        if (curr->location == end)
        {
            length = curr->g_val;
            break;
        }
        
        // Get pruned neighbors but be more generous for travel time calculation
        std::vector<int> next_locations = getPrunedNeighbors(instance, curr->location, end, true);
        
        for (int next_location : next_locations)
        {
            int next_timestep = curr->timestep + 1;
            int next_g_val = curr->g_val + 1;
            
            // Calculate travel time based on agent speed if available
            double speed = 1.0;
            
            // Find an agent that could be at this location
            for (const auto& agent_entry : constraint_table.agent_info) {
                if (agent_entry.second.start_location == curr->location) {
                    speed = agent_entry.second.speed;
                    
                    // If this is a move action (not waiting), calculate actual travel time
                    if (curr->location != next_location) {
                        // Calculate distance between locations
                        auto from_coords = constraint_table.locationToCoords(curr->location);
                        auto to_coords = constraint_table.locationToCoords(next_location);
                        
                        double dx = std::get<0>(to_coords) - std::get<0>(from_coords);
                        double dy = std::get<1>(to_coords) - std::get<1>(from_coords);
                        double dz = std::get<2>(to_coords) - std::get<2>(from_coords);
                        
                        // Calculate Euclidean distance
                        double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
                        
                        // Calculate travel time based on speed
                        int travel_time = std::ceil(distance / speed);
                        if (travel_time < 1) travel_time = 1; // Minimum time is 1 timestep
                        
                        // Adjust the next g_val based on actual travel time
                        next_g_val = curr->g_val + travel_time;
                        next_timestep = curr->timestep + travel_time;
                    }
                    break;
                }
            }
            
            if (static_timestep <= curr->timestep)
            {
                if (curr->location == next_location)
                {
                    continue;
                }
                next_timestep--;
            }
            if (!constraint_table.constrained(next_location, next_timestep) &&
                !constraint_table.constrained(curr->location, next_location, next_timestep))
            {  // if that grid is not blocked
                int next_h_val = compute_heuristic(next_location, end);
                if (next_g_val + next_h_val >= upper_bound) // the cost of the path is larger than the upper bound
                    continue;
                auto next = new SIPPNode(next_location, next_g_val, next_h_val, nullptr, next_timestep,
                                         next_timestep + 1, next_timestep + 1, 0, 0, 1.0, 1.0);
                if (dominanceCheck(next))
                    pushNodeToOpenAndFocal(next);
                else
                    delete next;
            }
        }
    }
    
    // Clear the neighbor cache to free memory
    neighbor_cache.clear();
    
    releaseNodes();
    return length;
}

void SIPP::updateFocalList()
{
	auto open_head = open_list.top();
	if (open_head->getFVal() > min_f_val)
	{
		int new_min_f_val = (int)open_head->getFVal();
		for (auto n : open_list)
		{
			if (n->getFVal() > w * min_f_val && n->getFVal() <= w * new_min_f_val)
				n->focal_handle = focal_list.push(n);
		}
		min_f_val = new_min_f_val;
	}
}

inline void SIPP::pushNodeToOpenAndFocal(SIPPNode* node)
{
    num_generated++;
	node->open_handle = open_list.push(node);
	node->in_openlist = true;
	if (node->getFVal() <= w * min_f_val)
		node->focal_handle = focal_list.push(node);
    allNodes_table[node].push_back(node);
}
inline void SIPP::pushNodeToFocal(SIPPNode* node)
{
    num_generated++;
    allNodes_table[node].push_back(node);
    node->in_openlist = true;
    node->focal_handle = focal_list.push(node); // we only use focal list; no open list is used
}
inline void SIPP::eraseNodeFromLists(SIPPNode* node)
{
    if (open_list.empty())
    { // we only have focal list
        focal_list.erase(node->focal_handle);
    }
    else if (focal_list.empty())
    {  // we only have open list
        open_list.erase(node->open_handle);
    }
    else
    { // we have both open and focal
        open_list.erase(node->open_handle);
        if (node->getFVal() <= w * min_f_val)
            focal_list.erase(node->focal_handle);
    }
}
void SIPP::releaseNodes()
{
    open_list.clear();
    focal_list.clear();
    for (auto & node_list : allNodes_table)
        for (auto n : node_list.second)
            delete n;
    allNodes_table.clear();
    for (auto n : useless_nodes)
        delete n;
    useless_nodes.clear();
}

void SIPP::printSearchTree() const
{
    vector<list<SIPPNode*>> nodes;
    for (const auto & node_list : allNodes_table)
    {
        for (const auto & n : node_list.second)
        {
            if (nodes.size() <= n->timestep)
                nodes.resize(n->timestep + 1);
            nodes[n->timestep].emplace_back(n);
        }
    }
    cout << "Search Tree" << endl;
    for(int t = 0; t < nodes.size(); t++)
    {
        cout << "t=" << t << ":\t";
        for (const auto & n : nodes[t])
            cout << *n << "[" << n->timestep << "," << n->high_expansion << "),c=" << n->num_of_conflicts << "\t";
        cout << endl;
    }
}

// return true iff we the new node is not dominated by any old node
bool SIPP::dominanceCheck(SIPPNode* new_node)
{
    auto ptr = allNodes_table.find(new_node);
    if (ptr == allNodes_table.end())
        return true;
    for (auto & old_node : ptr->second)
    {
        // In conflict-avoidance: only check time since conflicts should be 0
        if (old_node->timestep <= new_node->timestep)
        { // the new node is dominated by the old node
            return false;
        }
        else if (old_node->timestep >= new_node->timestep) // the old node is dominated by the new node
        { // delete the old node
            if (old_node->in_openlist)
                eraseNodeFromLists(old_node);
            else
                num_reopened++;
            useless_nodes.push_back(old_node);
            ptr->second.remove(old_node);
            num_generated--;
            return true;
        }
        else if(old_node->timestep < new_node->high_expansion and new_node->timestep < old_node->high_expansion)
        { // intervals overlap --> we need to split the node to make them disjoint
            if (old_node->timestep <= new_node->timestep)
            {
                // In pure conflict avoidance, we still need interval splitting for correctness
                old_node->high_expansion = new_node->timestep;
            }
            else // i.e., old_node->timestep > new_node->timestep
            {
                new_node->high_expansion = old_node->timestep;
            }
        }
    }
    return true;
}