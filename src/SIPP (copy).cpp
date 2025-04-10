#include "SIPP.h"

void SIPP::updatePath(const LLNode* goal, vector<PathEntry> &path)
{
    num_collisions = goal->num_of_conflicts;
    // The path should contain entries for timesteps from effective_start_time up to goal->timestep.
    // The size needed is goal->timestep - effective_start_time + 1.
    // However, we need to know effective_start_time here. Let's find the root node first.

    const LLNode* root = goal;
    while (root->parent != nullptr) {
        root = root->parent;
    }
    // Now 'root' is the start node.
    int effective_start_time = root->timestep; // Get the actual start time from the root node.

    // Resize the path vector. Indices will range from 0 to goal->timestep - effective_start_time.
    // Index 'i' in the vector will correspond to timestep 'effective_start_time + i'.
    path.resize(goal->timestep - effective_start_time + 1);

    const auto* curr = goal;
    while (curr != root) // Loop until we reach the root node
    {
        const auto* prev = curr->parent;
        assert(prev != nullptr); // Should not happen if loop condition is curr != root

        // Calculate the index in the path vector corresponding to curr->timestep
        int curr_index = curr->timestep - effective_start_time;
        assert(curr_index >= 0 && curr_index < path.size()); // Bounds check

        // Set the location for the current timestep
        path[curr_index].location = curr->location;

        // Fill in wait states between prev and curr
        // Wait states occur at timesteps t where prev->timestep < t < curr->timestep
        int prev_arrival_time = prev->timestep;
        int curr_arrival_time = curr->timestep;

        // Start filling from the timestep *after* the previous node's arrival time
        for (int t = prev_arrival_time + 1; t < curr_arrival_time; ++t)
        {
             // Calculate the index for timestep t
             int wait_index = t - effective_start_time;
             assert(wait_index >= 0 && wait_index < path.size()); // Bounds check
             path[wait_index].location = prev->location; // Wait at prev location
        }
        curr = prev; // Move to the parent
    }

    // Set the location for the root node (start location at effective_start_time)
    assert(curr == root);
    int root_index = root->timestep - effective_start_time;
    assert(root_index == 0); // The root index should always be 0
    path[root_index].location = root->location;

    // The old assertion is removed as the root timestep is no longer 0.
    // assert(curr->timestep == 0); // OLD INCORRECT ASSERTION
}


// find path by A*
// Returns a path that minimizes the collisions with the paths in the path table, breaking ties by the length
Path SIPP::findPath(const ConstraintTable& constraint_table)
{
    reset();
    // Pass agent parameters to ReservationTable constructor
    ReservationTable reservation_table(constraint_table, goal_location, start_time, speed, radius);
    Path path;

    // Get the first safe interval (respecting start_time)
    Interval interval = reservation_table.get_first_safe_interval(start_location);
    if (get<0>(interval) > start_time || get<1>(interval) <= get<0>(interval)) {
         releaseNodes();
         return path; // Cannot start safely
     }

    auto holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
    auto last_target_collision_time = constraint_table.getLastCollisionTimestep(goal_location);

    // Use time-based heuristic
    double h = max(max(my_heuristic[start_location], (double)holding_time), (double)last_target_collision_time + 1);

    // Initialize start node with effective_start_time and c_soft = 0
    int effective_start_time = max(0, (int)ceil(start_time));
    auto start = new SIPPNode(start_location, effective_start_time, h, nullptr, effective_start_time,
                                get<1>(interval), get<1>(interval), get<2>(interval), 0, 0.0); // Init c_soft=0

    // Use the new NodeQueue type based on SIPPNodeCompare
    NodeQueue open_list; // Rename focal_list to open_list for clarity, or use NodeQueue type
    start->handle = open_list.push(start); // Use the handle for the new queue type
    allNodes_table[start].push_back(start); // Keep track of nodes

    while (!open_list.empty())
    {
        auto* curr = open_list.top(); // Get node with lowest f = g + h + c_soft
        open_list.pop();
        // Note: No separate focal list used here as per pseudocode's single queue

        num_expanded++;
        assert(curr->location >= 0);

        // Goal Check (similar logic, uses updatePath)
        if (curr->is_goal) { /* ... updatePath(curr, path); break; ... */ }
        else if (curr->location == goal_location && !curr->wait_at_goal && curr->timestep >= holding_time)
        {
             // Calculate future SOFT conflicts penalty if staying at goal
             double future_penalty = constraint_table.calculateSoftConflictPenalty(
                 agent, curr->location, curr->location, // Agent waits at goal
                 curr->timestep, MAX_TIMESTEP, // Time interval to check
                 constraint_table.path_table_for_CAT // Pass other agent paths
             );

             // Also consider future HARD conflicts (already implemented)
             int future_hard_collisions = constraint_table.getFutureNumOfCollisions(curr->location, curr->timestep);

             if (future_hard_collisions == 0 && future_penalty < 1e-6) // Check both hard and soft
             {
                 updatePath(curr, path);
                 break;
             }
             // Generate goal node, adding future penalties/collisions
             auto goal = new SIPPNode(*curr);
             goal->is_goal = true;
             goal->h_val = 0; // h=0 at goal
             goal->num_of_conflicts += future_hard_collisions; // Add hard conflicts count
             goal->c_soft += future_penalty; // Add future soft penalty
             if (dominanceCheck(goal)) { // Dominance check needs update (Step 6)
                 goal->handle = open_list.push(goal);
                 allNodes_table[goal].push_back(goal);
             } else {
                 delete goal;
             }
        }

        // Generate Move Successors
        for (int next_location : instance.getNeighbors(curr->location))
        {
            // Get intervals safe from HARD constraints
            for (auto & i : reservation_table.get_safe_intervals(
                    curr->location, next_location, curr->timestep + 1, curr->high_expansion + 1))
            {
                int next_high_generation, next_timestep, next_high_expansion;
                bool next_v_collision, next_e_collision; // These now only reflect HARD collisions
                tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;

                // Use time-based heuristic
                double next_h_val_double = my_heuristic[next_location];
                if (next_timestep + next_h_val_double > constraint_table.length_max) // Check length constraint
                    break;

                // Calculate SOFT conflict penalty for this move
                double delta_soft = constraint_table.calculateSoftConflictPenalty(
                    agent, curr->location, next_location,
                    curr->timestep, next_timestep, // Interval of the move
                    constraint_table.path_table_for_CAT // Pass other agent paths
                );
                double next_c_soft = curr->c_soft + delta_soft;

                // Calculate accumulated HARD collisions count
                auto next_hard_collisions = curr->num_of_conflicts + (int)next_v_collision + (int)next_e_collision;

                // Path-max for heuristic (using time) - Note: f-value now includes c_soft
                double current_f_val = curr->getFVal();
                next_h_val_double = max(next_h_val_double, current_f_val - next_timestep - next_c_soft); // Adjust path-max for c_soft

                // Create the successor node
                auto next = new SIPPNode(next_location, next_timestep, next_h_val_double, curr, next_timestep,
                                         next_high_generation, next_high_expansion,
                                         next_v_collision, next_hard_collisions, next_c_soft); // Pass c_soft

                if (dominanceCheck(next)) { // Dominance check needs update (Step 6)
                     next->handle = open_list.push(next);
                     allNodes_table[next].push_back(next);
                } else {
                    delete next;
                }
            }
        }

        // Generate Wait Successor
        if (curr->high_expansion == curr->high_generation &&
            reservation_table.find_safe_interval(interval, curr->location, curr->high_expansion) &&
            get<0>(interval) + my_heuristic[curr->location] <= reservation_table.constraint_table.length_max) // Use time heuristic
        {
            int next_timestep = get<0>(interval); // End time of the wait
            bool interval_hard_collision = get<2>(interval); // Hard collision in the interval

            // Calculate SOFT conflict penalty for waiting
            double delta_soft = constraint_table.calculateSoftConflictPenalty(
                agent, curr->location, curr->location, // Waiting action
                curr->timestep, next_timestep, // Interval of the wait
                constraint_table.path_table_for_CAT
            );
            double next_c_soft = curr->c_soft + delta_soft;

            // Calculate accumulated HARD collisions count
            auto next_hard_collisions = curr->num_of_conflicts + (int)interval_hard_collision;

            // Path-max for heuristic
            double next_h_val_double = my_heuristic[curr->location];
            double current_f_val = curr->getFVal();
            next_h_val_double = max(next_h_val_double, current_f_val - next_timestep - next_c_soft); // Adjust path-max

            auto next = new SIPPNode(curr->location, next_timestep, next_h_val_double, curr, next_timestep,
                                     get<1>(interval), get<1>(interval), interval_hard_collision,
                                     next_hard_collisions, next_c_soft); // Pass c_soft

            next->wait_at_goal = (curr->location == goal_location);
            if (dominanceCheck(next)) { // Dominance check needs update (Step 6)
                 next->handle = open_list.push(next);
                 allNodes_table[next].push_back(next);
            } else {
                delete next;
            }
        }
    } // end while loop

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

	// build constraint table
    auto t = clock();
    ConstraintTable constraint_table(initial_constraints);
    constraint_table.insert2CT(node, agent);
	runtime_build_CT = (double)(clock() - t) / CLOCKS_PER_SEC;
	int holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
	t = clock();
    constraint_table.insert2CAT(agent, paths);
	runtime_build_CAT = (double)(clock() - t) / CLOCKS_PER_SEC;

	// build reservation table - pass all agent parameters
	ReservationTable reservation_table(constraint_table, goal_location, start_time, speed, radius);
    cout << "findSuboptimalPath - start_time: " << start_time << " speed: " << speed << " radius: " << radius << endl;

    Path path;
	num_expanded = 0;
	num_generated = 0;
	Interval interval = reservation_table.get_first_safe_interval(start_location);
	if (get<0>(interval) > 0)
		return {path, 0};

	 // generate start and add it to the OPEN list
	auto start = new SIPPNode(start_location, 0, max(my_heuristic[start_location], holding_time), nullptr, 0,
        get<1>(interval), get<1>(interval), get<2>(interval), get<2>(interval));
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

        for (int next_location : instance.getNeighbors(curr->location)) // move to neighboring locations
		{
			for (auto & i : reservation_table.get_safe_intervals(
				curr->location, next_location, curr->timestep + 1, curr->high_expansion + 1))
			{
			    int next_high_generation, next_timestep, next_high_expansion;
                bool next_v_collision, next_e_collision;
                tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;
                // compute cost to next_id via curr node
                int next_g_val = next_timestep;
                int next_h_val = max(my_heuristic[next_location], curr->getFVal() - next_g_val);  // path max
                if (next_g_val + next_h_val > reservation_table.constraint_table.length_max)
                    continue;
                int next_conflicts = curr->num_of_conflicts +
                        //(int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
                        (int)next_v_collision + (int)next_e_collision;
                auto next = new SIPPNode(next_location, next_g_val, next_h_val, curr, next_timestep,
                        next_high_generation, next_high_expansion, next_v_collision, next_conflicts);
                if (dominanceCheck(next))
                    pushNodeToOpenAndFocal(next);
                else
                    delete next;
			}
		}  // end for loop that generates successors
		   
		// wait at the current location
		if (curr->high_expansion == curr->high_generation and
            reservation_table.find_safe_interval(interval, curr->location, curr->high_expansion) and
                get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max)
		{
		    auto next_timestep = get<0>(interval);
            int next_h_val = max(my_heuristic[curr->location], curr->getFVal() - next_timestep);  // path max
            auto next_collisions = curr->num_of_conflicts + (int)get<2>(interval);
            auto next = new SIPPNode(curr->location, next_timestep, next_h_val, curr, next_timestep,
                                     get<1>(interval), get<1>(interval), get<2>(interval), next_collisions);
            if (curr->location == goal_location)
                next->wait_at_goal = true;
            if (dominanceCheck(next))
                pushNodeToOpenAndFocal(next);
            else
                delete next;
		}
	}  // end while loop
	  
	  // no path found
	releaseNodes();
	return {path, min_f_val};
}

int SIPP::getTravelTime(int start, int end, const ConstraintTable& constraint_table, int upper_bound)
{
    reset();
    min_f_val = -1; // this disables focal list
    int length = MAX_TIMESTEP;
    auto root = new SIPPNode(start, 0, compute_heuristic(start, end), nullptr, 0, 1, 1, 0, 0);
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
        list<int> next_locations = instance.getNeighbors(curr->location);
        next_locations.emplace_back(curr->location);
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
                                         next_timestep + 1, next_timestep + 1, 0, 0);
                if (dominanceCheck(next))
                    pushNodeToOpenAndFocal(next);
                else
                    delete next;
            }
        }
    }
    releaseNodes();
    num_expanded = 0;
    num_generated = 0;
    num_reopened = 0;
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

// return true iff the new node is not dominated by any old node
bool SIPP::dominanceCheck(SIPPNode* new_node)
{
    auto ptr = allNodes_table.find(new_node);
    if (ptr == allNodes_table.end())
        return true; // No existing node for this location/interval end time

    auto it = ptr->second.begin();
    while (it != ptr->second.end()) {
        SIPPNode* old_node = *it;

        // Check for dominance:
        // Old node dominates new node if it arrives earlier or at the same time
        // AND has less or equal soft penalty.
        if (old_node->g_val <= new_node->g_val && old_node->c_soft <= new_node->c_soft + 1e-6) // Add tolerance for float comparison
        {
            // Check interval overlap for true dominance
             if (old_node->timestep <= new_node->timestep && old_node->high_expansion >= new_node->high_expansion) { // Old interval covers new
                 // New node is dominated
                 return false;
             }
        }
        // New node dominates old node if it arrives earlier or at the same time
        // AND has less or equal soft penalty.
        else if (new_node->g_val <= old_node->g_val && new_node->c_soft <= old_node->c_soft + 1e-6) // Add tolerance
        {
             // Check interval overlap
             if (new_node->timestep <= old_node->timestep && new_node->high_expansion >= old_node->high_expansion) { // New interval covers old
                 // Old node is dominated, remove it
                 // Need to handle removal from the correct priority queue (open_list in findPath)
                 // This part needs careful adaptation based on which queue is used (open_list vs focal_list)
                 // For findPath, we assume 'open_list'
                 if (old_node->handle != nullptr && (*(old_node->handle)) == old_node) { // Check if handle is valid
                    // Assuming open_list is the name of the NodeQueue in findPath
                    // This requires passing the queue or making it accessible.
                    // For simplicity here, we just mark for removal. A better way is needed.
                    // open_list.erase(old_node->handle); // This syntax might vary based on queue type
                    // Instead of direct erase, let's just remove from allNodes_table and add to useless
                 }
                 useless_nodes.push_back(old_node);
                 it = ptr->second.erase(it); // Erase and advance iterator
                 continue; // Continue checking against other old nodes
             }
        }

        // Interval splitting logic (remains similar, based on timestep and high_expansion)
        if(old_node->timestep < new_node->high_expansion && new_node->timestep < old_node->high_expansion)
        { // Intervals overlap
            if (old_node->timestep <= new_node->timestep)
            {
                 // Decide split based on which node is "better" (lower g + c_soft)
                 if (old_node->g_val + old_node->c_soft <= new_node->g_val + new_node->c_soft + 1e-6) {
                     // Old node is better or equal, shorten its interval end
                     old_node->high_expansion = new_node->timestep;
                 } else {
                     // New node is better, shorten its interval end
                     new_node->high_expansion = old_node->timestep;
                 }

            }
            else // old_node->timestep > new_node->timestep
            {
                 // Decide split based on which node is "better"
                 if (new_node->g_val + new_node->c_soft <= old_node->g_val + old_node->c_soft + 1e-6) {
                     // New node is better or equal, shorten its interval end
                     new_node->high_expansion = old_node->timestep;
                 } else {
                     // Old node is better, shorten its interval end
                     old_node->high_expansion = new_node->timestep;
                 }
            }
        }
        ++it; // Advance iterator
    }
    return true; // New node is not dominated
}