#include "ReservationTable.h"
#include <limits>
#include <cmath> // For std::ceil, std::floor
#include <iostream> // For potential debugging output

// Constructor needs agent_id for self-identification during collision checking
ReservationTable::ReservationTable(const ConstraintTable& constraint_table,
                                  int goal_location, double start_time,
                                  double agent_speed, double agent_radius) :
    constraint_table(constraint_table), goal_location(goal_location),
    start_time(start_time), agent_speed(agent_speed), agent_radius(agent_radius),
    sit(constraint_table.map_size) {}

// Constructor with agent_id 
ReservationTable::ReservationTable(size_t agent_id, const ConstraintTable& constraint_table,
                                  int goal_location, double start_time,
                                  double agent_speed, double agent_radius) :
    constraint_table(constraint_table), goal_location(goal_location),
    start_time(start_time), agent_speed(agent_speed), agent_radius(agent_radius),
    sit(constraint_table.map_size), current_agent_id(agent_id) {}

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

// Creates a Safe Flight Interval Table considering only hard constraints (obstacles, NFZ)
void ReservationTable::updateSIT_vertex_only(int location)
{
    if (!sit[location].empty()) // Already updated
        return;
    
    // Initialize with a single large safe interval [start_time, infinity)
    double effective_start_time = std::max(0.0, static_cast<double>(this->start_time));
    sit[location].emplace_back(static_cast<int>(std::floor(effective_start_time)),
                              constraint_table.length_max + 1,
                              false); // Initially no conflict

    // Insert hard vertex constraints from CT (obstacles, NFZ)
    const auto& ct_it = constraint_table.ct.find(location);
    if (ct_it != constraint_table.ct.end())
    {
        // [fix] NFZs do not apply at the UAV's own start and goal cells (a hub or delivery point inside
        // an NFZ is not a violation, as in the search's NFZ check); other constraints still do
        bool own_cell = false;
        auto info = constraint_table.agent_info.find(current_agent_id);
        if (info != constraint_table.agent_info.end())
            own_cell = (static_cast<size_t>(location) == info->second.start_location ||
                        static_cast<size_t>(location) == info->second.goal_location);
        for (auto time_range : ct_it->second) {
            if (own_cell) {
                bool is_nfz = false;
                for (const auto& nfz : constraint_table.nfz_constraints)
                    if (std::get<0>(nfz) == location && std::get<1>(nfz) == time_range.first &&
                        std::get<2>(nfz) == time_range.second) { is_nfz = true; break; }
                if (is_nfz) continue;
            }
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

    // Note: We do NOT insert path conflicts here - SIPP will handle geometric collisions during expansion
}

// Get all vertex-safe intervals for a location (free from hard constraints only)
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

// Find first vertex-safe interval for a location (free from hard constraints only)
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
            if (agent.second.start_location == location) {
                return agent.first;
            }
        }
    }
    
    return SIZE_MAX; // Agent not found based on start/goal location match
}