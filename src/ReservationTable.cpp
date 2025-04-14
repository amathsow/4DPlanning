#include "ReservationTable.h"
#include <limits>
#include <cmath> // For std::ceil, std::floor

// Constructor needs agent_id for self-identification during collision checking
ReservationTable::ReservationTable(size_t agent_id, const ConstraintTable& constraint_table, 
                                  int goal_location, double start_time,
                                  double agent_speed, double agent_radius) :
    agent_id(agent_id), constraint_table(constraint_table), goal_location(goal_location),
    start_time(start_time), agent_speed(agent_speed), agent_radius(agent_radius),
    sit(constraint_table.map_size) {}

// Implementation for the constructor without agent_id
ReservationTable::ReservationTable(const ConstraintTable& constraint_table, int goal_location, 
                                 double start_time, double agent_speed, double agent_radius) :
    agent_id(SIZE_MAX), // Default value for agent_id when not specified
    constraint_table(constraint_table), 
    goal_location(goal_location),
    start_time(start_time), 
    agent_speed(agent_speed), 
    agent_radius(agent_radius),
    sit(constraint_table.map_size) {}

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

// Creates a Safe Flight Interval Table considering only hard constraints
void ReservationTable::updateSIT_vertex_only(int location)
{
    if (!sit[location].empty()) // Already updated
        return;

    // Initialize with a single large safe interval [start_time, infinity)
    double effective_start_time = std::max(0.0, static_cast<double>(this->start_time));
    sit[location].emplace_back(static_cast<int>(std::floor(effective_start_time)),
                              constraint_table.length_max + 1,
                              false); // Initially no conflict

    // Insert hard vertex constraints from CT
    const auto& ct_it = constraint_table.ct.find(location);
    if (ct_it != constraint_table.ct.end())
    {
        for (auto time_range : ct_it->second) {
            insert2SIT(location, time_range.first, time_range.second);
        }
    }

    // Insert landmark constraints
    for (auto landmark : constraint_table.landmarks)
    {
        if (landmark.second != location) {
            // Cannot be at this location during landmark time
            insert2SIT(location, landmark.first, landmark.first + 1);
        }
    }
    // Note: We do NOT insert path conflicts here - we'll check them dynamically
}

// Get all vertex-safe intervals for a location
list<Interval> ReservationTable::get_vertex_safe_intervals(int location, double earliest_time, double upper_bound)
{
    list<Interval> safe_intervals;
    updateSIT_vertex_only(location);

    for (const auto& interval : sit[location])
    {
        int interval_start = get<0>(interval);
        int interval_end = get<1>(interval);
        
        // Find overlap between [earliest_time, upper_bound) and [interval_start, interval_end)
        double overlap_start = std::max(earliest_time, static_cast<double>(interval_start));
        double overlap_end = std::min(upper_bound, static_cast<double>(interval_end));

        if (overlap_start < overlap_end) {
            safe_intervals.emplace_back(static_cast<int>(std::ceil(overlap_start)), 
                                      static_cast<int>(std::floor(overlap_end)), 
                                      get<2>(interval));
        }
    }
    return safe_intervals;
}

// Find first vertex-safe interval for a location
bool ReservationTable::find_first_vertex_safe_interval(Interval& interval, int location, double start_after_time)
{
    updateSIT_vertex_only(location);

    for (const auto& sit_interval : sit[location])
    {
        int interval_start = get<0>(sit_interval);
        int interval_end = get<1>(sit_interval);
        
        if (interval_end > start_after_time) {
            int safe_start = std::max(interval_start, static_cast<int>(std::ceil(start_after_time)));
            if (safe_start < interval_end) {
                interval = make_tuple(safe_start, interval_end, get<2>(sit_interval));
                return true;
            }
        }
    }
    return false;
}

// Checks for geometric collisions during a move
bool ReservationTable::hasGeometricCollisionDuringMove(int from, int to, double move_start_time, double move_end_time) const
{
    if (constraint_table.path_table_for_CT == nullptr || move_start_time >= move_end_time) {
        return false;
    }

    // Calculate our trajectory
    auto p1_start = constraint_table.locationToCoords(from);
    auto v1 = constraint_table.calculateVelocityVector(agent_id, from, to);

    // Check against all other agents
    for (const auto& agent_pair : constraint_table.agent_info) {
        size_t other_agent_id = agent_pair.first;
        if (other_agent_id == this->agent_id) continue;

        // For each discrete timestep in the move interval
        int start_timestep = static_cast<int>(std::floor(move_start_time));
        int end_timestep = static_cast<int>(std::ceil(move_end_time));

        for (int t = start_timestep; t < end_timestep; ++t) {
            // Get other agent's move during [t, t+1)
            auto other_move = get_agent_move(other_agent_id, t);
            if (other_move.first == std::numeric_limits<size_t>::max()) continue;

            // Calculate other agent's trajectory
            auto p2_start = constraint_table.locationToCoords(other_move.first);
            auto v2 = constraint_table.calculateVelocityVector(other_agent_id, other_move.first, other_move.second);

            // Calculate collision window
            double overlap_start = std::max(move_start_time, static_cast<double>(t));
            double overlap_end = std::min(move_end_time, static_cast<double>(t + 1));

            // Check for collision during this time window
            auto collision_result = constraint_table.calculateTimeToCollision(
                agent_id, p1_start, v1, 
                other_agent_id, p2_start, v2,
                overlap_start - move_start_time, // Adjust to relative time
                overlap_end - move_start_time    // Adjust to relative time
            );

            if (collision_result.first) {
                return true; // Collision detected
            }
        }
    }
    return false;
}

// Check for geometric collisions during a wait
bool ReservationTable::hasGeometricCollisionDuringWait(int location, double wait_start_time, double wait_end_time) const
{
     // Similar logic to hasGeometricCollisionDuringMove, but the current agent is stationary (from == to)
     if (constraint_table.path_table_for_CT == nullptr || wait_start_time >= wait_end_time) {
        return false;
    }

    for (const auto& agent_pair : constraint_table.agent_info) {
        size_t other_agent_id = agent_pair.first;
        if (other_agent_id == this->agent_id) {
            continue;
        }

        int start_timestep_floor = static_cast<int>(std::floor(wait_start_time));
        int end_timestep_ceil = static_cast<int>(std::ceil(wait_end_time));

        for (int t = start_timestep_floor; t < end_timestep_ceil; ++t) {
            std::pair<size_t, size_t> other_move = get_agent_move(other_agent_id, t);
            size_t other_from = other_move.first;
            size_t other_to = other_move.second;

            if (other_from == std::numeric_limits<size_t>::max() || other_to == std::numeric_limits<size_t>::max()) {
                continue;
            }

            double other_segment_start_time = static_cast<double>(t);
            double other_segment_end_time = static_cast<double>(t + 1);

            double overlap_start = std::max(wait_start_time, other_segment_start_time);
            double overlap_end = std::min(wait_end_time, other_segment_end_time);

            if (overlap_start < overlap_end) {
                // Current agent is waiting at 'location', so from=location, to=location
                if (constraint_table.hasGeometricCollision(
                        this->agent_id, location, location, // Current agent waits
                        other_agent_id, other_from, other_to, // Other agent's move
                        overlap_start, overlap_end))
                {
                     constraint_table.num_geometric_collisions++;
            return true;
        }
            }
        }
    }
    return false;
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

// Revised implementation of get_agent_move based on the actual PathTable structure
std::pair<size_t, size_t> ReservationTable::get_agent_move(size_t agent_id, int timestep) const {
    if (constraint_table.path_table_for_CT == nullptr) {
        return {std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max()};
    }
    
    const auto& path_table = constraint_table.path_table_for_CT;
    
    // Check if agent_id is within bounds
    if (agent_id >= path_table->table.size()) {
        return {std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max()};
    }
    
    const auto& path = path_table->table[agent_id];
    
    // Check if timestep is within bounds
    if (timestep >= static_cast<int>(path.size() - 1)) {
        return {std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max()};
    }
    
    // Since path elements are just integers representing locations directly
    size_t from_loc = path[timestep];
    size_t to_loc = path[timestep + 1];
    
    return {from_loc, to_loc};
}