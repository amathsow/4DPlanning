#include "SIPP.h"

void SIPP::updatePath(const LLNode* goal, vector<PathEntry> &path)
{
    num_collisions = goal->num_of_conflicts;
	path.resize(goal->timestep + 1);

	const auto* curr = goal;
	while (curr->parent != nullptr) // non-root node
	{
		const auto* prev = curr->parent;
		int t = prev->timestep + 1;
		while (t < curr->timestep)
		{
			path[t].location = prev->location; // wait at prev location
			t++;
		}
		path[curr->timestep].location = curr->location; // move to curr location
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
    ReservationTable reservation_table(constraint_table, goal_location);
    Path path;
    Interval interval = reservation_table.get_first_safe_interval(start_location);   // interval: [t_min, t_max), has collision
    if (get<0>(interval) > 0)
        return path;
    auto holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
    auto last_target_collision_time = constraint_table.getLastCollisionTimestep(goal_location);
    // generate start and add it to the OPEN & FOCAL list
    auto h = max(max(my_heuristic[start_location], holding_time), last_target_collision_time + 1);

    // generate start and add it to the OPEN & FOCAL list
    //auto h = max(my_heuristic[start_location], last_target_collision_time + 1);
    auto start = new SIPPNode(start_location, 0, h, nullptr, 0, get<1>(interval), get<1>(interval),
                                get<2>(interval), get<2>(interval));
    pushNodeToFocal(start);

    while (!focal_list.empty())
    {
        auto* curr = focal_list.top();
        focal_list.pop();
        curr->in_openlist = false;
        num_expanded++;
        assert(curr->location >= 0);
        // check if the popped node is a goal
        if (curr->is_goal)
        {
            updatePath(curr, path);
            break;
        }
        else if (curr->location == goal_location && !curr->wait_at_goal) // Removed holding time requirement for goal location
        {
            int future_collisions = constraint_table.getFutureNumOfCollisions(curr->location, curr->timestep);
            if (future_collisions == 0)
            {
                updatePath(curr, path);
                break;
            }
            // generate a goal node
            auto goal = new SIPPNode(*curr);
            goal->is_goal = true;
            goal->h_val = 0;
            goal->num_of_conflicts += future_collisions;
            // try to retrieve it from the hash table
            if (dominanceCheck(goal))
                pushNodeToFocal(goal);
            else
                delete goal;
        }

        for (int next_location : instance.getNeighbors(curr->location)) // move to neighboring locations
        {
            
            for (auto & i : reservation_table.get_safe_intervals(
                    curr->location, next_location, curr->timestep + 1, curr->high_expansion + 1))
            {   
                int next_high_generation, next_timestep, next_high_expansion;
                bool next_v_collision, next_e_collision;
                tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;
                if (next_timestep + my_heuristic[next_location] > constraint_table.length_max)
                    break;
                    
                // Consider agent sizes and speeds when calculating collisions
                auto next_collisions = curr->num_of_conflicts +
                                    (int)next_v_collision + (int)next_e_collision;
                                   
                // Penalize paths that involve more potential geometric collisions
                if (false && !constraint_table.agent_info.empty()) {
                    // Determine which agent we're planning for based on start location
                    size_t current_agent_id = SIZE_MAX; // Use SIZE_MAX as "unknown"
                    for (const auto& agent_entry : constraint_table.agent_info) {
                        if (agent_entry.second.start_location == start_location) {
                            current_agent_id = agent_entry.first;
                            break;
                        }
                    }
                    
                    // If we couldn't identify the agent, use a default agent ID
                    if (current_agent_id == SIZE_MAX) {
                        current_agent_id = 0;
                    }
                    
                    // Get coordinates for spatial pruning
                    auto curr_coords = constraint_table.locationToCoords(curr->location);
                    auto next_coords = constraint_table.locationToCoords(next_location);
                    
                    // Calculate maximum possible collision distance based on agent properties
                    double max_collision_dist = 0.0;
                    if (constraint_table.agent_info.count(current_agent_id) > 0) {
                        // Use this agent's radius as part of calculation
                        max_collision_dist = constraint_table.agent_info.at(current_agent_id).radius;
                    } else {
                        // Default radius if we can't determine the agent
                        max_collision_dist = 0.5;
                    }
                    
                    // Add a margin to account for maximum possible radius of other agents
                    // plus the global safety distance
                    max_collision_dist += 2.0 + constraint_table.global_safety_distance;
                    
                    // Square the distance for efficient comparison (avoid sqrt)
                    double max_collision_dist_squared = max_collision_dist * max_collision_dist;
                    
                    // Check against all other agents in constraint table
                    for (const auto& other_agent : constraint_table.agent_info) {
                        // Skip self
                        if (other_agent.first == current_agent_id)
                            continue;
                        
                        // Get the other agent's positions at relevant timesteps
                        size_t other_from = other_agent.second.start_location;
                        size_t other_to = other_agent.second.goal_location;
                        
                        // Try to get more precise locations from path table if available
                        if (constraint_table.path_table_for_CT != nullptr && 
                            !constraint_table.path_table_for_CT->table.empty()) {
                            // Find positions at the specific timesteps we care about
                            if (next_timestep > 0) {
                                // Look for agent's position at t-1
                                for (size_t loc = 0; loc < constraint_table.path_table_for_CT->table.size(); loc++) {
                                    if (next_timestep - 1 < constraint_table.path_table_for_CT->table[loc].size() && 
                                        constraint_table.path_table_for_CT->table[loc][next_timestep - 1] == other_agent.first) {
                                        other_from = loc;
                                        break;
                                    }
                                }
                                
                                // Look for agent's position at t
                                for (size_t loc = 0; loc < constraint_table.path_table_for_CT->table.size(); loc++) {
                                    if (next_timestep < constraint_table.path_table_for_CT->table[loc].size() && 
                                        constraint_table.path_table_for_CT->table[loc][next_timestep] == other_agent.first) {
                                        other_to = loc;
                                        break;
                                    }
                                }
                            }
                        }
                        
                        // SPATIAL PRUNING: Quick check to see if agents are far enough apart
                        auto other_coords = constraint_table.locationToCoords(other_to);
                        double dx = std::get<0>(next_coords) - std::get<0>(other_coords);
                        double dy = std::get<1>(next_coords) - std::get<1>(other_coords);
                        double dz = std::get<2>(next_coords) - std::get<2>(other_coords);
                        double squared_dist = dx*dx + dy*dy + dz*dz;
                        
                        // If too far apart to possibly collide, skip detailed check
                        if (squared_dist > max_collision_dist_squared) {
                            continue;
                        }
                        
                        // Detailed collision check with correct agent IDs and specific time window
                        if (constraint_table.hasGeometricCollision(
                                current_agent_id, curr->location, next_location,
                                other_agent.first, other_from, other_to,
                                next_timestep-1, next_timestep)) {
                            next_collisions++;
                            
                            // Optional: early break if we only care about whether there's a collision or not
                            // break;
                        }
                    }
                }
                
                // Use holding_time only for intermediate locations, not for goal
                auto next_h_val = max(my_heuristic[next_location], (next_collisions > 0 && next_location != goal_location ?
                    holding_time : curr->getFVal()) - next_timestep); // path max
                    
                // generate node
                auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
                                         next_high_generation, next_high_expansion, next_v_collision, next_collisions);
                // try to retrieve it from the hash table
                if (dominanceCheck(next))
                    pushNodeToFocal(next);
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
            
            // Use holding_time only for intermediate locations, not for goal
            auto next_h_val = max(my_heuristic[curr->location], 
                                 (get<2>(interval) && curr->location != goal_location ? 
                                 holding_time : curr->getFVal()) - next_timestep); // path max
                                 
            auto next_collisions = curr->num_of_conflicts + (int)get<2>(interval);
            
            auto next = new SIPPNode(curr->location, next_timestep, next_h_val, curr, next_timestep,
                                     get<1>(interval), get<1>(interval), get<2>(interval), next_collisions);
            next->wait_at_goal = (curr->location == goal_location);
            if (dominanceCheck(next))
                pushNodeToFocal(next);
            else
                delete next;
        }
    }  // end while loop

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
	
	// Keep holding_time for intermediate locations only
	int holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
	
	t = clock();
    constraint_table.insert2CAT(agent, paths);
	runtime_build_CAT = (double)(clock() - t) / CLOCKS_PER_SEC;

	// build reservation table
	ReservationTable reservation_table(constraint_table, goal_location);

    Path path;
	num_expanded = 0;
	num_generated = 0;
	Interval interval = reservation_table.get_first_safe_interval(start_location);
	if (get<0>(interval) > 0)
		return {path, 0};

	 // generate start and add it to the OPEN list
	auto start = new SIPPNode(start_location, 0, my_heuristic[start_location], nullptr, 0,
        get<1>(interval), get<1>(interval), get<2>(interval), get<2>(interval));
    min_f_val = max((int)start->getFVal(), lowerbound);
    pushNodeToOpenAndFocal(start);

	while (!open_list.empty()) 
	{
		updateFocalList(); // update FOCAL if min f-val increased
		SIPPNode* curr = focal_list.top(); focal_list.pop();
		open_list.erase(curr->open_handle);
		curr->in_openlist = false;
		num_expanded++;

		// check if the popped node is a goal node (without holding time requirement)
        if (curr->location == goal_location && !curr->wait_at_goal) 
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
                
                // Use appropriate h-value - no special handling for goal
                int next_h_val = my_heuristic[next_location]; 
                
                if (next_g_val + next_h_val > reservation_table.constraint_table.length_max)
                    continue;
                    
                int next_conflicts = curr->num_of_conflicts +
                        (int)next_v_collision + (int)next_e_collision;
                
                // Check for geometric collisions with other agents
                if (false && constraint_table.agent_info.size() > 1) {
                    // Get coordinates for spatial pruning
                    auto curr_coords = constraint_table.locationToCoords(curr->location);
                    auto next_coords = constraint_table.locationToCoords(next_location);
                    
                    // Calculate maximum possible collision distance based on agent properties
                    double max_collision_dist = 0.0;
                    if (constraint_table.agent_info.count(agent) > 0) {
                        // Use this agent's radius as part of calculation
                        max_collision_dist = constraint_table.agent_info.at(agent).radius;
                    } else {
                        // Default radius if we can't determine the agent
                        max_collision_dist = 0.5;
                    }
                    
                    // Add a margin to account for maximum possible radius of other agents
                    // plus the global safety distance
                    max_collision_dist += 2.0 + constraint_table.global_safety_distance;
                    
                    // Square the distance for efficient comparison (avoid sqrt)
                    double max_collision_dist_squared = max_collision_dist * max_collision_dist;
                    
                    for (const auto& other_agent : constraint_table.agent_info) {
                        // Skip self
                        if (agent == other_agent.first)
                            continue;
                        
                        // Get other agent locations
                        size_t other_from = other_agent.second.start_location;
                        size_t other_to = other_agent.second.goal_location;
                        
                        // Try to find better location info from paths if available
                        if (paths.size() > other_agent.first && paths[other_agent.first] != nullptr) {
                            const Path* other_path = paths[other_agent.first];
                            if (next_timestep > 0 && next_timestep - 1 < other_path->size()) {
                                other_from = other_path->at(next_timestep - 1).location;
                                if (next_timestep < other_path->size()) {
                                    other_to = other_path->at(next_timestep).location;
                                }
                            }
                        }
                        
                        // SPATIAL PRUNING: Quick check to see if agents are far enough apart
                        auto other_coords = constraint_table.locationToCoords(other_to);
                        double dx = std::get<0>(next_coords) - std::get<0>(other_coords);
                        double dy = std::get<1>(next_coords) - std::get<1>(other_coords);
                        double dz = std::get<2>(next_coords) - std::get<2>(other_coords);
                        double squared_dist = dx*dx + dy*dy + dz*dz;
                        
                        // If too far apart to possibly collide, skip detailed check
                        if (squared_dist > max_collision_dist_squared) {
                            continue;
                        }
                        
                        // Check for geometric collision
                        if (constraint_table.hasGeometricCollision(
                                agent, curr->location, next_location,
                                other_agent.first, other_from, other_to,
                                next_timestep - 1, next_timestep)) {
                            next_conflicts++;
                        }
                    }
                }
                        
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
		    
		    // Simplified h-value - just use the heuristic
		    int next_h_val = my_heuristic[curr->location];
            
            auto next_collisions = curr->num_of_conflicts + (int)get<2>(interval);
            
            // Check for geometric collisions while waiting
            if (false && constraint_table.agent_info.size() > 1) {
                // Get coordinates for spatial pruning
                auto curr_coords = constraint_table.locationToCoords(curr->location);
                
                // Calculate maximum possible collision distance based on agent properties
                double max_collision_dist = 0.0;
                if (constraint_table.agent_info.count(agent) > 0) {
                    // Use this agent's radius as part of calculation
                    max_collision_dist = constraint_table.agent_info.at(agent).radius;
                } else {
                    // Default radius if we can't determine the agent
                    max_collision_dist = 0.5;
                }
                
                // Add a margin to account for maximum possible radius of other agents
                // plus the global safety distance
                max_collision_dist += 2.0 + constraint_table.global_safety_distance;
                
                // Square the distance for efficient comparison (avoid sqrt)
                double max_collision_dist_squared = max_collision_dist * max_collision_dist;
                
                for (const auto& other_agent : constraint_table.agent_info) {
                    // Skip self
                    if (agent == other_agent.first)
                        continue;
                    
                    // Get other agent locations
                    size_t other_from = other_agent.second.start_location;
                    size_t other_to = other_agent.second.goal_location;
                    
                    // Try to find better location info from paths if available
                    if (paths.size() > other_agent.first && paths[other_agent.first] != nullptr) {
                        const Path* other_path = paths[other_agent.first];
                        if (next_timestep > 0 && next_timestep - 1 < other_path->size()) {
                            other_from = other_path->at(next_timestep - 1).location;
                            if (next_timestep < other_path->size()) {
                                other_to = other_path->at(next_timestep).location;
                            }
                        }
                    }
                    
                    // SPATIAL PRUNING: Quick check to see if agents are far enough apart
                    auto other_coords = constraint_table.locationToCoords(other_to);
                    double dx = std::get<0>(curr_coords) - std::get<0>(other_coords);
                    double dy = std::get<1>(curr_coords) - std::get<1>(other_coords);
                    double dz = std::get<2>(curr_coords) - std::get<2>(other_coords);
                    double squared_dist = dx*dx + dy*dy + dz*dz;
                    
                    // If too far apart to possibly collide, skip detailed check
                    if (squared_dist > max_collision_dist_squared) {
                        continue;
                    }
                    
                    // Check for geometric collision while waiting
                    if (constraint_table.hasGeometricCollision(
                            agent, curr->location, curr->location,
                            other_agent.first, other_from, other_to,
                            next_timestep - 1, next_timestep)) {
                        next_collisions++;
                    }
                }
            }
            
            auto next = new SIPPNode(curr->location, next_timestep, next_h_val, curr, next_timestep,
                                     get<1>(interval), get<1>(interval), get<2>(interval), next_collisions);
                                     
            next->wait_at_goal = (curr->location == goal_location);
            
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

// return true iff we the new node is not dominated by any old node
bool SIPP::dominanceCheck(SIPPNode* new_node)
{
    auto ptr = allNodes_table.find(new_node);
    if (ptr == allNodes_table.end())
        return true;
    for (auto & old_node : ptr->second)
    {
        if (old_node->timestep <= new_node->timestep and
            old_node->num_of_conflicts <= new_node->num_of_conflicts)
        { // the new node is dominated by the old node
            return false;
        }
        else if (old_node->timestep >= new_node->timestep and
                old_node->num_of_conflicts >= new_node->num_of_conflicts) // the old node is dominated by the new node
        { // delete the old node
            if (old_node->in_openlist) // the old node has not been expanded yet
                eraseNodeFromLists(old_node); // delete it from open and/or focal lists
            else // the old node has been expanded already
                num_reopened++; //re-expand it
            useless_nodes.push_back(old_node);
            ptr->second.remove(old_node);
            num_generated--; // this is because we later will increase num_generated when we insert the new node into lists.
            return true;
        }
        else if(old_node->timestep < new_node->high_expansion and new_node->timestep < old_node->high_expansion)
        { // intervals overlap --> we need to split the node to make them disjoint
            if (old_node->timestep <= new_node->timestep)
            {
                assert(old_node->num_of_conflicts > new_node->num_of_conflicts);
                old_node->high_expansion = new_node->timestep;
            }
            else // i.e., old_node->timestep > new_node->timestep
            {
                assert(old_node->num_of_conflicts <= new_node->num_of_conflicts);
                new_node->high_expansion = old_node->timestep;
            }
        }
    }
    return true;
}