#include "SIPP.h"
#include <limits>
#include <cmath>
#include <algorithm>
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

// Get all neighbors without pruning
std::vector<int> getAllNeighbors(const Instance& instance, int curr_loc) {
    std::vector<int> all_neighbors;
    for (int loc : instance.getNeighbors(curr_loc)) {
        all_neighbors.push_back(loc);
    }
    // Add the wait action (staying at current location)
    all_neighbors.push_back(curr_loc);
    return all_neighbors;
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


// SFIPP-ST plannign for one way trip
Path SIPP::findPath(const ConstraintTable& constraint_table)
{
    // Store constraint table for use in other methods
    this->constraint_table = &constraint_table;
    
    // Check if round-trip mode is enabled
    if (enable_round_trip) {
        return planRoundTripPath(constraint_table);
    }
    
    // Regular single-trip planning
    reset();
    // [fix] InitLNS: let the search see the other UAVs (it lands at its destination: exempt there)
    soft_check = soft_collision && constraint_table.path_table_for_CAT != nullptr;
    soft_handover_cell = -1;
    if (soft_check)
        constraint_table.prepareSeparationIndex(agent_id, goal_location);
    
    // Create reservation table for hard constraints only (obstacles, NFZ)
    // Pass agent_id so ReservationTable can access PathTable for geometric collision detection
    ReservationTable reservation_table(this->agent_id, constraint_table, goal_location,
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

        // Get neighbors based on pruning setting
        std::vector<int> neighbor_locs;
        if (enable_pruning) {
            neighbor_locs = getPrunedNeighbors(instance, curr->location, goal_location);
        } else {
            neighbor_locs = getAllNeighbors(instance, curr->location);
        }

        // Expansion to neighbors
        for (int next_location : neighbor_locs) // move to neighboring locations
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
                int arrival_timestep_int = static_cast<int>(arrival_time + 1); // Rounded integer time for checks
                
                // Check NFZ constraints first (these are hard constraints)
                // Convert to absolute timestep for NFZ constraint checking
                int absolute_timestep = arrival_timestep_int + static_cast<int>(start_time);
                // Allow agents to be at their start or goal locations even if in NFZ
                bool is_start_or_goal = (next_location == start_location || next_location == goal_location);
                if (!is_start_or_goal && constraint_table.constrained(next_location, absolute_timestep)) {
                    continue; // Skip if NFZ constraint violated (unless at start/goal)
                }
                
                // Then check geometric collision
                bool has_geometric_collision = false;
                
                if (soft_check) {
                    // [fix] in-flight check against the other UAVs' paths (search time = path index):
                    // the arrival sample at next (not the arrival at the delivery point, which is the
                    // handover) and, after the first move, the samples spent at curr before moving
                    const int arrival_idx = static_cast<int>(std::lround(arrival_time));
                    if (next_location != soft_handover_cell)
                        has_geometric_collision = softBlocked(next_location, arrival_idx, arrival_idx, constraint_table);
                    if (!has_geometric_collision && curr->parent != nullptr)
                        has_geometric_collision = softBlocked(curr->location, static_cast<int>(std::lround(curr->timestep)) + 1,
                                                              arrival_idx - 1, constraint_table);
                } else if (next_location != curr->location) {
                    // Moving - check geometric collision during move
                    double move_start_time = static_cast<double>(curr->timestep);
                    double move_end_time = static_cast<double>(arrival_timestep_int);
                    
                    has_geometric_collision = constraint_table.hasGeometricCollisionDuringMove(
                        this->agent_id, curr->location, next_location, 
                        move_start_time + this->start_time, move_end_time + this->start_time);
                        
                } else {
                    // Waiting - check geometric collision during wait
                    double wait_start_time = static_cast<double>(curr->timestep);
                    double wait_end_time = static_cast<double>(arrival_timestep_int);
                    
                    has_geometric_collision = constraint_table.hasGeometricCollisionDuringWait(
                        this->agent_id, curr->location,
                        wait_start_time + this->start_time, wait_end_time + this->start_time);
                }
                
                // Handle geometric collisions based on soft_collision mode
                if (!soft_collision && has_geometric_collision) {
                    continue; // Skip node if hard collision mode
                }
                
                // Always create node, but count geometric collisions
                    int next_conflicts = curr->num_of_conflicts; // Inherit parent count
                
                // Increment conflict count if geometric collision detected
                if (has_geometric_collision) {
                    next_conflicts++;
                }

                    double next_h_val = std::max(0.0,
                        constraint_table.getTravelTime(next_location, goal_location, speed));

                    auto next = new SIPPNode(next_location,            // loc
                                           arrival_time,             // g_val
                                           next_h_val,               // h_val
                                           curr,                     // parent
                                           arrival_time,             // timestep
                                           get<1>(arrival_interval), // high_gen (using end time)
                                           get<1>(arrival_interval), // high_exp (using end time)
                                       has_geometric_collision,  // collision_v (mark if geometric collision)
                                       next_conflicts,           // num_of_conflicts (incremented if collision)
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

        // Try waiting at current location (to next available interval)
        Interval wait_interval;
        double next_interval_start = curr->timestep + 1e-6; // Start search just after current time
        
        if (reservation_table.find_first_vertex_safe_interval(wait_interval, curr->location, next_interval_start)) {
            double wait_start_time = static_cast<double>(get<0>(wait_interval));
            
            // Check NFZ constraints for waiting action
            int wait_timestep_int = static_cast<int>(wait_start_time + 0.5);
            // Convert to absolute timestep for NFZ constraint checking
            int absolute_wait_timestep = wait_timestep_int + static_cast<int>(start_time);
            // Allow agents to wait at their start or goal locations even if in NFZ
            bool is_start_or_goal_wait = (curr->location == start_location || curr->location == goal_location);
            if (!is_start_or_goal_wait && constraint_table.constrained(curr->location, absolute_wait_timestep)) {
                continue; // Skip if NFZ constraint violated during waiting (unless at start/goal)
            }

            // Handle geometric collisions during waiting based on soft_collision mode
            // [fix] in-flight check of the samples spent waiting (the start node is on the ground)
            bool geom_wait_collision = soft_check
                ? (curr->parent != nullptr &&
                   softBlocked(curr->location, static_cast<int>(std::lround(curr->timestep)) + 1,
                               static_cast<int>(std::lround(wait_start_time)), constraint_table))
                : constraint_table.hasGeometricCollisionDuringWait(
                   this->agent_id, curr->location, curr->timestep + this->start_time, wait_start_time + this->start_time);

            if (!soft_collision && geom_wait_collision) {
                continue; // Skip node if hard collision mode
            }

            // Calculate conflict count for waiting, increment if geometric collision
                int next_wait_conflicts = curr->num_of_conflicts;
            if (geom_wait_collision) {
                next_wait_conflicts++;
            }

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
                                  geom_wait_collision,    // collision_v (mark if geometric collision during wait)
                                  next_wait_conflicts,    // num_of_conflicts (incremented if collision)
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

	// build reservation table with agent ID for geometric collision checking
	ReservationTable reservation_table(agent, constraint_table, goal_location, start_time, speed, radius);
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

        // Get neighbors based on pruning setting
        std::vector<int> next_locations;
        if (enable_pruning) {
            next_locations = getPrunedNeighbors(instance, curr->location, goal_location);
        } else {
            next_locations = getAllNeighbors(instance, curr->location);
        }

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
        
        // Get neighbors based on pruning setting, but be more generous for travel time calculation
        std::vector<int> next_locations;
        if (enable_pruning) {
            next_locations = getPrunedNeighbors(instance, curr->location, end, true);
        } else {
            next_locations = getAllNeighbors(instance, curr->location);
        }
        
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
        // UAV-aware dominance check that handles both hard and soft collision modes
        
        if (soft_collision) {
            // SOFT COLLISION MODE (InitLNS): Minimize conflicts, allow some conflicts
            
            // Primary criterion: Conflict count (fewer conflicts = better)
            if (old_node->num_of_conflicts < new_node->num_of_conflicts) {
                // Old node has fewer conflicts -> new node is dominated
            return false;
        }
            else if (old_node->num_of_conflicts > new_node->num_of_conflicts) {
                // New node has fewer conflicts -> old node is dominated
            if (old_node->in_openlist)
                eraseNodeFromLists(old_node);
            else
                num_reopened++;
            useless_nodes.push_back(old_node);
            ptr->second.remove(old_node);
            num_generated--;
            return true;
        }
            
            // If conflict counts are equal, compare arrival times with speed normalization
            if (old_node->num_of_conflicts == new_node->num_of_conflicts) {
                double old_efficiency = old_node->speed / (old_node->timestep + 1e-6);
                double new_efficiency = new_node->speed / (new_node->timestep + 1e-6);
                
                if (old_node->timestep <= new_node->timestep && old_efficiency >= new_efficiency) {
                    return false; // Old node dominates
                }
                else if (new_node->timestep <= old_node->timestep && new_efficiency >= old_efficiency) {
                    // New node dominates old node
                    if (old_node->in_openlist)
                        eraseNodeFromLists(old_node);
                    else
                        num_reopened++;
                    useless_nodes.push_back(old_node);
                    ptr->second.remove(old_node);
                    num_generated--;
                    return true;
                }
            }
        }
        else {
            // HARD COLLISION MODE (PP): Avoid conflicts entirely, prefer collision-free paths
            
            // Critical: In hard collision mode, collision-free paths always dominate paths with conflicts
            if (old_node->num_of_conflicts == 0 && new_node->num_of_conflicts > 0) {
                // Old node is collision-free, new node has conflicts -> new node is dominated
                return false;
            }
            else if (old_node->num_of_conflicts > 0 && new_node->num_of_conflicts == 0) {
                // New node is collision-free, old node has conflicts -> old node is dominated
                if (old_node->in_openlist)
                    eraseNodeFromLists(old_node);
                else
                    num_reopened++;
                useless_nodes.push_back(old_node);
                ptr->second.remove(old_node);
                num_generated--;
                return true;
            }
            
            // If both nodes have same conflict status (both 0 or both >0), compare by time/efficiency
            if (old_node->num_of_conflicts == new_node->num_of_conflicts) {
                double old_efficiency = old_node->speed / (old_node->timestep + 1e-6);
                double new_efficiency = new_node->speed / (new_node->timestep + 1e-6);
                
                if (old_node->timestep <= new_node->timestep && old_efficiency >= new_efficiency) {
                    return false; // Old node dominates
                }
                else if (new_node->timestep <= old_node->timestep && new_efficiency >= old_efficiency) {
                    // New node dominates old node
                    if (old_node->in_openlist)
                        eraseNodeFromLists(old_node);
                    else
                        num_reopened++;
                    useless_nodes.push_back(old_node);
                    ptr->second.remove(old_node);
                    num_generated--;
                    return true;
                }
            }
        }
        
        // Handle interval overlaps for SIPP correctness
        if (old_node->timestep < new_node->high_expansion && new_node->timestep < old_node->high_expansion) {
            // Intervals overlap -> split them to make disjoint
            if (old_node->timestep <= new_node->timestep) {
                old_node->high_expansion = new_node->timestep;
            }
            else {
                new_node->high_expansion = old_node->timestep;
            }
        }
    }
    return true;
}

// Round-trip planning implementation for SFIPP-ST
Path SIPP::planRoundTripPath(const ConstraintTable& constraint_table) {
    int original_start = start_location;
    int delivery_goal = goal_location;
    // [fix] InitLNS: let the search see the other UAVs (both legs use the same snapshot of their paths)
    soft_check = soft_collision && constraint_table.path_table_for_CAT != nullptr;
    if (soft_check)
        constraint_table.prepareSeparationIndex(agent_id);
    
    // Step 1: Plan outbound leg (start -> delivery goal)
    soft_handover_cell = delivery_goal;
    Path outbound_path = planSingleLeg(original_start, delivery_goal, start_time, constraint_table);
    soft_handover_cell = -1;
    if (outbound_path.empty()) {
        return Path(); // Return empty path if outbound fails
    }
    const int outbound_conflicts = num_collisions;   // [fix] updatePath of the return leg overwrites it
    
    // Calculate arrival time at delivery location
    // [fix] the leg search runs in absolute time (path index = time; the UAV sits at its hub until its
    // start time), so the arrival time is the last index. Adding start_time again delayed the return by
    // start_time + the outbound duration: UAVs stayed 38-293 steps at the delivery point instead of W.
    double arrival_time = static_cast<double>(outbound_path.size() - 1);
    double delivery_start_time = arrival_time;
    double delivery_end_time = delivery_start_time + delivery_wait_time;
    
    // Step 2: Generate waiting path at delivery location
    Path waiting_path = generateWaitingPath(delivery_goal, delivery_start_time, delivery_wait_time);
    
    // Step 3: Plan return leg (delivery goal -> original start)
    Path return_path = planSingleLeg(delivery_goal, original_start, delivery_end_time, constraint_table);
    if (return_path.empty()) {
        return Path(); // Return empty path if return fails
    }
    
    num_collisions += outbound_conflicts;   // [fix] conflicts of both legs

    // Step 4: Combine all three segments
    Path complete_path = combinePathSegments(outbound_path, waiting_path, return_path);
    
    return complete_path;
}

// SFIPP-ST plannign for outbound or return leg
Path SIPP::planSingleLeg(int start_loc, int goal_loc, double start_time_leg, 
                        const ConstraintTable& constraint_table) {
    // Store original values
    int original_start = start_location;
    int original_goal = goal_location;
    double original_start_time = start_time;
    
    // Set new values for this leg
    start_location = start_loc;
    goal_location = goal_loc;
    start_time = start_time_leg;
    
    reset();
    
    // Create reservation table for hard constraints only (obstacles, NFZ)
    // Pass agent_id so ReservationTable can access PathTable for geometric collision detection
    ReservationTable reservation_table(this->agent_id, constraint_table, goal_location,
                                     start_time, speed, radius);
    Path path;
    // Find the first interval where the start location vertex is free from hard constraints
    Interval first_vertex_interval;
    if (!reservation_table.find_first_vertex_safe_interval(first_vertex_interval, start_location, start_time)) {
        // Restore original values
        start_location = original_start;
        goal_location = original_goal;
        start_time = original_start_time;
        return path; // No safe start interval
    }

    if (get<0>(first_vertex_interval) > start_time) {
        // Restore original values
        start_location = original_start;
        goal_location = original_goal;
        start_time = original_start_time;
        return path;
    }
    
    // Calculate initial heuristic and node creation
    double earliest_start_time = std::max(start_time, static_cast<double>(get<0>(first_vertex_interval)));

    // Calculate heuristic components
    auto holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
    auto h_dist = constraint_table.getTravelTime(start_location, goal_location, speed);
    auto h_val = std::max(h_dist, static_cast<double>(holding_time));

    // Create start node
    auto start_node = new SIPPNode(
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
    
    pushNodeToFocal(start_node);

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

        // Get neighbors based on pruning setting
        std::vector<int> neighbor_locs;
        if (enable_pruning) {
            neighbor_locs = getPrunedNeighbors(instance, curr->location, goal_location);
        } else {
            neighbor_locs = getAllNeighbors(instance, curr->location);
        }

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
                
                // Check NFZ constraints first (these are hard constraints)
                // Convert to absolute timestep for NFZ constraint checking
                int absolute_timestep = arrival_timestep_int + static_cast<int>(start_time);
                // Allow agents to be at their start or goal locations even if in NFZ
                // Note: In round-trip mode, we need to check against original start/goal, not current leg's start/goal
                bool is_start_or_goal = (next_location == original_start || next_location == original_goal);
                if (!is_start_or_goal && constraint_table.constrained(next_location, absolute_timestep)) {
                    continue; // Skip if NFZ constraint violated (unless at start/goal)
                }
                
                // Then check geometric collision
                bool has_geometric_collision = false;
                
                if (soft_check) {
                    // [fix] in-flight check against the other UAVs' paths (search time = path index):
                    // the arrival sample at next (not the arrival at the delivery point, which is the
                    // handover) and, after the first move, the samples spent at curr before moving
                    const int arrival_idx = static_cast<int>(std::lround(arrival_time));
                    if (next_location != soft_handover_cell)
                        has_geometric_collision = softBlocked(next_location, arrival_idx, arrival_idx, constraint_table);
                    if (!has_geometric_collision && curr->parent != nullptr)
                        has_geometric_collision = softBlocked(curr->location, static_cast<int>(std::lround(curr->timestep)) + 1,
                                                              arrival_idx - 1, constraint_table);
                } else if (next_location != curr->location) {
                    // Moving - check geometric collision during move
                    double move_start_time = static_cast<double>(curr->timestep);
                    double move_end_time = static_cast<double>(arrival_timestep_int);
                    
                    has_geometric_collision = constraint_table.hasGeometricCollisionDuringMove(
                        this->agent_id, curr->location, next_location, 
                        move_start_time + this->start_time, move_end_time + this->start_time);
                        
                } else {
                    // Waiting - check geometric collision during wait
                    double wait_start_time = static_cast<double>(curr->timestep);
                    double wait_end_time = static_cast<double>(arrival_timestep_int);
                    
                    has_geometric_collision = constraint_table.hasGeometricCollisionDuringWait(
                        this->agent_id, curr->location,
                        wait_start_time + this->start_time, wait_end_time + this->start_time);
                }
                
                // Handle geometric collisions based on soft_collision mode
                if (!soft_collision && has_geometric_collision) {
                    continue; // Skip node if hard collision mode
                }
                
                // Always create node, but count geometric collisions
                    int next_conflicts = curr->num_of_conflicts; // Inherit parent count
                
                // Increment conflict count if geometric collision detected
                if (has_geometric_collision) {
                    next_conflicts++;
                }

                    double next_h_val = std::max(0.0,
                        constraint_table.getTravelTime(next_location, goal_location, speed));

                    auto next = new SIPPNode(next_location,            // loc
                                           arrival_time,             // g_val
                                           next_h_val,               // h_val
                                           curr,                     // parent
                                           arrival_time,             // timestep
                                           get<1>(arrival_interval), // high_gen (using end time)
                                           get<1>(arrival_interval), // high_exp (using end time)
                                       has_geometric_collision,  // collision_v (mark if geometric collision)
                                       next_conflicts,           // num_of_conflicts (incremented if collision)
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

        // Try waiting at current location (to next available interval)
        Interval wait_interval;
        double next_interval_start = curr->timestep + 1e-6; // Start search just after current time
        
        if (reservation_table.find_first_vertex_safe_interval(wait_interval, curr->location, next_interval_start)) {
            double wait_start_time = static_cast<double>(get<0>(wait_interval));
            
            // Check NFZ constraints for waiting action
            int wait_timestep_int = static_cast<int>(wait_start_time + 0.5);
            // Convert to absolute timestep for NFZ constraint checking
            int absolute_wait_timestep = wait_timestep_int + static_cast<int>(start_time);
            // Allow agents to wait at their start or goal locations even if in NFZ
            // Note: In round-trip mode, we need to check against original start/goal, not current leg's start/goal
            bool is_start_or_goal_wait = (curr->location == original_start || curr->location == original_goal);
            if (!is_start_or_goal_wait && constraint_table.constrained(curr->location, absolute_wait_timestep)) {
                continue; // Skip if NFZ constraint violated during waiting (unless at start/goal)
            }
            
            // Handle geometric collisions during waiting based on soft_collision mode
            // [fix] in-flight check of the samples spent waiting (the start node is on the ground)
            bool geom_wait_collision = soft_check
                ? (curr->parent != nullptr &&
                   softBlocked(curr->location, static_cast<int>(std::lround(curr->timestep)) + 1,
                               static_cast<int>(std::lround(wait_start_time)), constraint_table))
                : constraint_table.hasGeometricCollisionDuringWait(
                   this->agent_id, curr->location, curr->timestep + this->start_time, wait_start_time + this->start_time);

            if (!soft_collision && geom_wait_collision) {
                continue; // Skip node if hard collision mode
            }

            // Calculate conflict count for waiting, increment if geometric collision
                int next_wait_conflicts = curr->num_of_conflicts;
            if (geom_wait_collision) {
                next_wait_conflicts++;
            }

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
                                  geom_wait_collision,    // collision_v (mark if geometric collision during wait)
                                  next_wait_conflicts,    // num_of_conflicts (incremented if collision)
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

    // Clear the neighbor cache to free memory
    neighbor_cache.clear();
    
    releaseNodes();
    
    // Restore original values
    start_location = original_start;
    goal_location = original_goal;
    start_time = original_start_time;
    
    return path;
}

bool SIPP::softBlocked(int loc, int t_from, int t_to, const ConstraintTable& constraint_table) const
{
    if (t_from > t_to) return false;
    int forever;
    const std::vector<int>& bt = constraint_table.blockedTimes(loc, forever);
    if (t_to >= forever) return true;
    auto it = std::lower_bound(bt.begin(), bt.end(), t_from);
    return it != bt.end() && *it <= t_to;
}

Path SIPP::generateWaitingPath(int location, double start_time_wait, double wait_duration) {
    Path waiting_path;
    
    // Generate path entries for the waiting period
    int wait_timesteps = static_cast<int>(ceil(wait_duration));
    for (int i = 0; i < wait_timesteps; ++i) {
        waiting_path.push_back(PathEntry(location));
    }
    
    return waiting_path;
}

Path SIPP::combinePathSegments(const Path& outbound, const Path& waiting, const Path& return_path) {
    Path combined_path;
    
    // Add outbound path (excluding the last timestep to avoid duplication)
    for (size_t i = 0; i < outbound.size() - 1; ++i) {
        combined_path.push_back(outbound[i]);
    }
    
    // Add waiting path (this includes the delivery location for the wait duration)
    for (const auto& entry : waiting) {
        combined_path.push_back(entry);
    }
    
    // Add return path (excluding the first timestep to avoid duplication)
    // [fix] the return leg is planned in absolute time as well (index = time, the UAV at the delivery
    // point until it may leave), so continue at the index reached so far
    for (size_t i = std::max<size_t>(1, combined_path.size()); i < return_path.size(); ++i) {
        combined_path.push_back(return_path[i]);
    }
    
    return combined_path;
}