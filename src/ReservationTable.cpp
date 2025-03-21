#include "ReservationTable.h"

void ReservationTable::insert2SIT(int location, int t_min, int t_max)
{
	assert(t_min >= 0 and t_min < t_max and !sit[location].empty());
    for (auto it = sit[location].begin(); it != sit[location].end();)
    {
        if (t_min >= get<1>(*it))
			++it; 
        else if (t_max <= get<0>(*it))
            break;
        else if (get<0>(*it) < t_min && get<1>(*it) <= t_max)
        {
            (*it) = make_tuple(get<0>(*it), t_min, get<2>(*it));
			++it;
        }
        else if (t_min <= get<0>(*it) && t_max < get<1>(*it))
        {
            (*it) = make_tuple(t_max, get<1>(*it), get<2>(*it));
            break;
        }
        else if (get<0>(*it) < t_min && t_max < get<1>(*it))
        {
            sit[location].insert(it, make_tuple(get<0>(*it), t_min, get<2>(*it)));
            (*it) = make_tuple(t_max, get<1>(*it), get<2>(*it));
            break;
        }
        else
        {
            it = sit[location].erase(it);
        }
    }
}

void ReservationTable::insertSoftConstraint2SIT(int location, int t_min, int t_max)
{
    assert(t_min >= 0 && t_min < t_max and !sit[location].empty());
    for (auto it = sit[location].begin(); it != sit[location].end(); ++it)
    {
        if (t_min >= get<1>(*it) || get<2>(*it))
            continue;
        else if (t_max <= get<0>(*it))
            break;

        auto i_min = get<0>(*it);
        auto i_max = get<1>(*it);
        if (i_min < t_min && i_max <= t_max)
        {
            if (it != sit[location].end() and std::next(it) != sit[location].end() and
                    (location != goal_location || i_max != constraint_table.length_min) and
                    i_max == get<0>(*std::next(it)) and get<2>(*std::next(it))) // we can merge the current interval with the next one
            {
                (*it) = make_tuple(i_min, t_min, false);
                ++it;
                (*it) = make_tuple(t_min, get<1>(*it), true);
            }
            else
            {
                sit[location].insert(it, make_tuple(i_min, t_min, false));
                (*it) = make_tuple(t_min, i_max, true);
            }

        }
        else if (t_min <= i_min && t_max < i_max)
        {
            if (it != sit[location].begin() and (location != goal_location || i_min != constraint_table.length_min) and
                    i_min == get<1>(*std::prev(it)) and get<2>(*std::prev(it))) // we can merge the current interval with the previous one
            {
                (*std::prev(it)) = make_tuple(get<0>(*std::prev(it)), t_max, true);
            }
            else
            {
                sit[location].insert(it, make_tuple(i_min, t_max, true));
            }
            (*it) = make_tuple(t_max, i_max, false);
        }
        else if (i_min < t_min && t_max < i_max)
        {
            sit[location].insert(it, make_tuple(i_min, t_min, false));
            sit[location].insert(it, make_tuple(t_min, t_max, true));
            (*it) = make_tuple(t_max, i_max, false);
        }
        else // constraint_min <= get<0>(*it) && get<1> <= constraint_max
        {
            if (it != sit[location].begin() and (location != goal_location || i_min != constraint_table.length_min) and
                i_min == get<1>(*std::prev(it)) and get<2>(*std::prev(it))) // we can merge the current interval with the previous one
            {
                if (it != sit[location].end() and std::next(it) != sit[location].end() and
                        (location != goal_location || i_max != constraint_table.length_min) and
                        i_max == get<0>(*std::next(it)) and get<2>(*std::next(it))) // we can merge the current interval with the next one
                {
                    (*std::prev(it)) = make_tuple(get<0>(*std::prev(it)), get<1>(*std::next(it)), true);
                    sit[location].erase(std::next(it));
                    it = sit[location].erase(it);
                }
                else
                {
                    (*std::prev(it)) = make_tuple(get<0>(*std::prev(it)), i_max, true);
                    it = sit[location].erase(it);
                }
                --it;
            }
            else
            {
                if (it != sit[location].end() and std::next(it) != sit[location].end() and
                        (location != goal_location || i_max != constraint_table.length_min) and
                        i_max == get<0>(*std::next(it)) and get<2>(*std::next(it))) // we can merge the current interval with the next one
                {
                    (*it) = make_tuple(i_min, get<1>(*std::next(it)), true);
                    sit[location].erase(std::next(it));
                }
                else
                {
                    (*it) = make_tuple(i_min, i_max, true);
                }
            }
        }
    }
}


// update SIT at the given location
void ReservationTable::updateSIT(int location)
{
    assert(sit[location].empty());
    // length constraints for the goal location
    if (location == goal_location) // we need to divide the same intervals into 2 parts [0, length_min) and [length_min, length_max + 1)
    {
        if (constraint_table.length_min > constraint_table.length_max) // the location is blocked for the entire time horizon
        {
            sit[location].emplace_back(0, 0, false);
            return;
        }
        if (0 < constraint_table.length_min)
        {
            sit[location].emplace_back(0, constraint_table.length_min, false);
        }
        assert(constraint_table.length_min >= 0);
        sit[location].emplace_back(constraint_table.length_min, min(constraint_table.length_max + 1, MAX_TIMESTEP), false);
    }
    else
    {
        sit[location].emplace_back(0, min(constraint_table.length_max, MAX_TIMESTEP - 1) + 1, false);
    }
    // path table
    if (constraint_table.path_table_for_CT != nullptr and !constraint_table.path_table_for_CT->table.empty())
    {
        if (location < constraint_table.map_size) // vertex conflict
        {
            for (int t = 0; t < (int)constraint_table.path_table_for_CT->table[location].size(); t++)
            {
                if (constraint_table.path_table_for_CT->table[location][t] != NO_AGENT)
                {
                    insert2SIT(location, t, t+1);
                }
            }
            if (constraint_table.path_table_for_CT->goals[location] < MAX_TIMESTEP) // target conflict
                insert2SIT(location, constraint_table.path_table_for_CT->goals[location], MAX_TIMESTEP + 1);
        }
        else // edge conflict
        {
            auto from = location / constraint_table.map_size - 1;
            auto to = location % constraint_table.map_size;
            if (from != to)
            {
                int t_max = (int) min(constraint_table.path_table_for_CT->table[from].size(),
                                      constraint_table.path_table_for_CT->table[to].size() + 1);
                for (int t = 1; t < t_max; t++)
                {
                    if (constraint_table.path_table_for_CT->table[to][t - 1] != NO_AGENT and
                        constraint_table.path_table_for_CT->table[to][t - 1] ==
                        constraint_table.path_table_for_CT->table[from][t])
                    {
                        insert2SIT(location, t, t+1);
                    }
                }
            }
        }
    }

    // negative constraints
    const auto& it = constraint_table.ct.find(location);
    if (it != constraint_table.ct.end())
    {
        for (auto time_range : it->second)
            insert2SIT(location, time_range.first, time_range.second);
    }

    // positive constraints
    if (location < constraint_table.map_size)
    {
        for (auto landmark : constraint_table.landmarks)
        {
            if (landmark.second != location)
            {
                insert2SIT(location, landmark.first, landmark.first + 1);
            }
        }
    }

    // Add geometric conflict constraints
    if (location < constraint_table.map_size) {
        // Try to find which agent is at this location
        size_t agent_id = find_agent_at_location(location);
        
        if (agent_id != SIZE_MAX) {
            // Check for geometric conflicts with all other agents
            for (const auto& other_agent : constraint_table.agent_info) {
                size_t other_id = other_agent.first;
                if (other_id == agent_id) continue; // Skip self
                
                size_t other_location = other_agent.second.start_location;
                
                // If agents are close enough for potential collision
                auto agent_coords = constraint_table.locationToCoords(location);
                auto other_coords = constraint_table.locationToCoords(other_location);
                
                double dx = std::get<0>(agent_coords) - std::get<0>(other_coords);
                double dy = std::get<1>(agent_coords) - std::get<1>(other_coords);
                double dz = std::get<2>(agent_coords) - std::get<2>(other_coords);
                
                double distance_squared = dx*dx + dy*dy + dz*dz;
                
                // Get minimum required separation
                double r1 = constraint_table.agent_info.at(agent_id).radius;
                double r2 = constraint_table.agent_info.at(other_id).radius;
                double min_separation = r1 + r2 + constraint_table.global_safety_distance;
                
                // If agents are too close (collision)
                if (distance_squared <= min_separation * min_separation) {
                    // Block the entire time range
                    insert2SIT(location, 0, MAX_TIMESTEP);
                    break;
                }
            }
        }
    }

    // soft path table
    if (constraint_table.path_table_for_CAT != nullptr and
        !constraint_table.path_table_for_CAT->table.empty())
    {
        if (location < constraint_table.map_size) // vertex conflict
        {
            for (int t = 0; t < (int)constraint_table.path_table_for_CAT->table[location].size(); t++)
            {
                if (!constraint_table.path_table_for_CAT->table[location][t].empty())
                {
                    insertSoftConstraint2SIT(location, t, t+1);
                }
            }
            if (constraint_table.path_table_for_CAT->goals[location] < MAX_TIMESTEP) // target conflict
                insertSoftConstraint2SIT(location, constraint_table.path_table_for_CAT->goals[location], MAX_TIMESTEP + 1);
        }
        else // edge conflict
        {
            auto from = location / constraint_table.map_size - 1;
            auto to = location % constraint_table.map_size;
            if (from != to)
            {
                int t_max = (int) min(constraint_table.path_table_for_CAT->table[from].size(),
                                      constraint_table.path_table_for_CAT->table[to].size() + 1);
                for (int t = 1; t < t_max; t++)
                {
                    bool found = false;
                    for (auto a1 : constraint_table.path_table_for_CAT->table[to][t - 1])
                    {
                        for (auto a2: constraint_table.path_table_for_CAT->table[from][t])
                        {
                            if (a1 == a2)
                            {
                                insertSoftConstraint2SIT(location, t, t+1);
                                found = true;
                                break;
                            }
                            if (found)
                                break;
                        }
                    }
                }
            }
        }
    }

    // soft constraints
    if (!constraint_table.cat.empty())
    {
        for (auto t = 0; t < constraint_table.cat[location].size(); t++)
        {
            if (constraint_table.cat[location][t])
                insertSoftConstraint2SIT(location, t, t + 1);
        }
        if (constraint_table.cat_goals[location] < MAX_TIMESTEP)
            insertSoftConstraint2SIT(location, constraint_table.cat_goals[location], MAX_TIMESTEP + 1);
    }
}

// return <upper_bound, low, high,  vertex collision, edge collision>
list<tuple<int, int, int, bool, bool>> ReservationTable::get_safe_intervals(int from, int to, int lower_bound, int upper_bound)
{
    list<tuple<int, int, int, bool, bool>> rst;
    if (lower_bound >= upper_bound)
        return rst;

    if (sit[to].empty())
        updateSIT(to);

    for(auto interval : sit[to])
    {
        if (lower_bound >= get<1>(interval))
            continue;
        else if (upper_bound <= get<0>(interval))
            break;
        // the interval overlaps with [lower_bound, upper_bound)
        auto t1 = get_earliest_arrival_time(from, to,
                max(lower_bound, get<0>(interval)), min(upper_bound, get<1>(interval)));
        if (t1 < 0) // the interval is not reachable
            continue;
        else if (get<2>(interval)) // the interval has collisions
        {
            rst.emplace_back(get<1>(interval), t1, get<1>(interval), true, false);
        }
        else // the interval does not have collisions
        { // so we need to check the move action has collisions or not
            auto t2 = get_earliest_no_collision_arrival_time(from, to, interval, t1, upper_bound);
            if (t1 == t2)
                rst.emplace_back(get<1>(interval), t1, get<1>(interval), false, false);
            else if (t2 < 0)
                rst.emplace_back(get<1>(interval), t1, get<1>(interval), false, true);
            else
            {
                rst.emplace_back(get<1>(interval), t1, t2, false, true);
                rst.emplace_back(get<1>(interval), t2, get<1>(interval), false, false);
            }
        }
    }
    return rst;
}

Interval ReservationTable::get_first_safe_interval(size_t location)
{
    if (sit[location].empty())
	    updateSIT(location);
    return sit[location].front();
}

// find a safe interval with t_min as given
bool ReservationTable::find_safe_interval(Interval& interval, size_t location, int t_min)
{
	if (t_min >= min(constraint_table.length_max, MAX_TIMESTEP - 1) + 1)
		return false;
    if (sit[location].empty())
	    updateSIT(location);
    for( auto & i : sit[location])
    {
        if ((int)get<0>(i) <= t_min && t_min < (int)get<1>(i))
        {
            interval = Interval(t_min, get<1>(i), get<2>(i));
            return true;
        }
        else if (t_min < (int)get<0>(i))
            break;
    }
    return false;
}

int ReservationTable::get_earliest_arrival_time(int from, int to, int lower_bound, int upper_bound) const
{
    // Find the agent that's moving
    size_t agent_id = find_agent_at_location(from);
    
    // If we couldn't identify the agent, use default behavior
    if (agent_id == SIZE_MAX) {
        for (auto t = lower_bound; t < upper_bound; t++) {
            if (!constraint_table.constrained(from, to, t))
                return t;
        }
        return -1;
    }
    
    // Get agent speed - default to 1.0 if not found
    double speed = 1.0;
    if (constraint_table.agent_info.count(agent_id) > 0) {
        speed = constraint_table.agent_info.at(agent_id).speed;
    }
    
    // Calculate distance between locations
    auto from_coords = constraint_table.locationToCoords(from);
    auto to_coords = constraint_table.locationToCoords(to);
    
    double dx = std::get<0>(to_coords) - std::get<0>(from_coords);
    double dy = std::get<1>(to_coords) - std::get<1>(from_coords);
    double dz = std::get<2>(to_coords) - std::get<2>(from_coords);
    
    // Calculate Euclidean distance
    double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
    
    // Calculate travel time based on speed
    int travel_time = std::ceil(distance / speed);
    if (travel_time < 1) travel_time = 1; // Minimum time is 1 timestep
    
    // Calculate earliest possible arrival time
    int earliest_arrival = lower_bound + travel_time - 1;
    
    // Check if the movement is constrained at the calculated arrival time
    for (auto t = earliest_arrival; t < upper_bound; t++) {
        if (!constraint_table.constrained(from, to, t))
            return t;
    }
    
    return -1; // No valid arrival time found
}

int ReservationTable::get_earliest_no_collision_arrival_time(int from, int to, const Interval& interval,
                                                             int lower_bound, int upper_bound) const
{
    // Find the agent that's moving
    size_t agent_id = find_agent_at_location(from);
    
    // If we couldn't identify the agent, use default behavior
    if (agent_id == SIZE_MAX) {
        for (auto t = max(lower_bound, get<0>(interval)); t < min(upper_bound, get<1>(interval)); t++) {
            if (!constraint_table.hasEdgeConflict(from, to, t))
                return t;
        }
        return -1;
    }
    
    // Get agent speed and size
    double speed = 1.0;
    double radius = 0.5;
    if (constraint_table.agent_info.count(agent_id) > 0) {
        speed = constraint_table.agent_info.at(agent_id).speed;
        radius = constraint_table.agent_info.at(agent_id).radius;
    }
    
    // Calculate distance between locations
    auto from_coords = constraint_table.locationToCoords(from);
    auto to_coords = constraint_table.locationToCoords(to);
    
    double dx = std::get<0>(to_coords) - std::get<0>(from_coords);
    double dy = std::get<1>(to_coords) - std::get<1>(from_coords);
    double dz = std::get<2>(to_coords) - std::get<2>(from_coords);
    
    // Calculate Euclidean distance
    double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
    
    // Calculate travel time based on speed
    int travel_time = std::ceil(distance / speed);
    if (travel_time < 1) travel_time = 1; // Minimum time is 1 timestep
    
    // Calculate earliest possible arrival time considering agent's speed
    int earliest_arrival = lower_bound + travel_time - 1;
    
    // Check for edge conflicts at each possible arrival time
    for (auto t = max(earliest_arrival, get<0>(interval)); t < min(upper_bound, get<1>(interval)); t++) {
        // Check for edge conflicts with all other agents
        bool has_conflict = false;
        
        // First check using the standard edge conflict detection
        if (constraint_table.hasEdgeConflict(from, to, t)) {
            has_conflict = true;
        } 
        // Then check for geometric edge conflicts
        else {
            for (const auto& other_agent : constraint_table.agent_info) {
                size_t other_id = other_agent.first;
                if (other_id == agent_id) continue; // Skip self
                
                // Get other agent locations at these timesteps
                size_t other_from = get_agent_location(other_id, t-1);
                size_t other_to = get_agent_location(other_id, t);
                
                if (other_from != SIZE_MAX && other_to != SIZE_MAX) {
                    // Check for geometric collision during edge traversal
                    if (constraint_table.hasGeometricCollision(
                            agent_id, from, to, other_id, other_from, other_to, t-1, t)) {
                        has_conflict = true;
                        break;
                    }
                }
            }
        }
        
        if (!has_conflict) {
            return t;
        }
    }
    
    return -1; // No valid arrival time found
}

// Helper function to find agent ID at a specific location
size_t ReservationTable::find_agent_at_location(size_t location) const {
    if (constraint_table.path_table_for_CT == nullptr) return SIZE_MAX;
    
    // Check the path table to find which agent is at this location
    for (size_t agent_id = 0; agent_id < constraint_table.agent_info.size(); agent_id++) {
        auto it = constraint_table.agent_info.find(agent_id);
        if (it != constraint_table.agent_info.end()) {
            // If this is the agent's start location, return the agent's ID
            if (it->second.start_location == location) {
                return agent_id;
            }
        }
    }
    
    // If no agent found directly, try to find from the path table
    if (constraint_table.path_table_for_CT != nullptr && !constraint_table.path_table_for_CT->table.empty()) {
        for (const auto& agent : constraint_table.agent_info) {
            // Check if this agent's path contains this location
            // (This is a simplified approach - in a real implementation, you'd need to check timesteps)
            if (agent.second.start_location == location) {
                return agent.first;
            }
        }
    }
    
    return SIZE_MAX; // Agent not found
}

// Helper function to get an agent's location at a specific timestep
size_t ReservationTable::get_agent_location(size_t agent_id, int timestep) const {
    // Check if we have path information
    if (constraint_table.path_table_for_CT == nullptr || agent_id >= constraint_table.agent_info.size()) {
        return SIZE_MAX;
    }
    
    auto it = constraint_table.agent_info.find(agent_id);
    if (it == constraint_table.agent_info.end()) {
        return SIZE_MAX;
    }
    
    // If before start time, agent is at start location
    if (timestep <= 0) {
        return it->second.start_location;
    }
    
    // If we have the path table information
    if (constraint_table.path_table_for_CT != nullptr && !constraint_table.path_table_for_CT->table.empty()) {
        // Try to find the agent's location at the given timestep
        // This is a simplified approach assuming we have access to the path information
        for (size_t loc = 0; loc < constraint_table.path_table_for_CT->table.size(); loc++) {
            if (constraint_table.path_table_for_CT->table[loc].size() > timestep && 
                constraint_table.path_table_for_CT->table[loc][timestep] == agent_id) {
                return loc;
            }
        }
    }
    
    // Default to returning the agent's goal location if we can't determine exactly
    return it->second.goal_location;
}