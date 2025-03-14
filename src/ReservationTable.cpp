#include "ReservationTable.h"

void ReservationTable::insert2SIT(int location, double t_min, double t_max)
{
	assert(t_min >= 0 and t_min < t_max and !sit[location].empty());
    for (auto it = sit[location].begin(); it != sit[location].end();)
    {
        if (t_min >= std::get<1>(*it))
			++it; 
        else if (t_max <= std::get<0>(*it))
            break;
        else if (std::get<0>(*it) < t_min && std::get<1>(*it) <= t_max)
        {
            (*it) = std::make_tuple(std::get<0>(*it), t_min, std::get<2>(*it));
			++it;
        }
        else if (t_min <= std::get<0>(*it) && t_max < std::get<1>(*it))
        {
            (*it) = std::make_tuple(t_max, std::get<1>(*it), std::get<2>(*it));
            break;
        }
        else if (std::get<0>(*it) < t_min && t_max < std::get<1>(*it))
        {
            sit[location].insert(it, std::make_tuple(std::get<0>(*it), t_min, std::get<2>(*it)));
            (*it) = std::make_tuple(t_max, std::get<1>(*it), std::get<2>(*it));
            break;
        }
        else
        {
            it = sit[location].erase(it);
        }
    }
}

void ReservationTable::insertSoftConstraint2SIT(int location, double t_min, double t_max)
{
    assert(t_min >= 0 && t_min < t_max && !sit[location].empty());
    for (auto it = sit[location].begin(); it != sit[location].end(); ++it)
    {
        if (t_min >= std::get<1>(*it) || std::get<2>(*it))
            continue;
        else if (t_max <= std::get<0>(*it))
            break;

        auto i_min = std::get<0>(*it);
        auto i_max = std::get<1>(*it);
        if (i_min < t_min && i_max <= t_max)
        {
            if (it != sit[location].end() && std::next(it) != sit[location].end() &&
                    (location != goal_location || i_max != constraint_table.length_min) &&
                    i_max == std::get<0>(*std::next(it)) && std::get<2>(*std::next(it)))
            {
                (*it) = std::make_tuple(i_min, t_min, false);
                ++it;
                (*it) = std::make_tuple(t_min, std::get<1>(*it), true);
            }
            else
            {
                sit[location].insert(it, std::make_tuple(i_min, t_min, false));
                (*it) = std::make_tuple(t_min, i_max, true);
            }
        }
        else if (t_min <= i_min && t_max < i_max)
        {
            if (it != sit[location].begin() && 
                (location != goal_location || i_min != constraint_table.length_min) &&
                i_min == std::get<1>(*std::prev(it)) && std::get<2>(*std::prev(it)))
            {
                (*std::prev(it)) = std::make_tuple(std::get<0>(*std::prev(it)), t_max, true);
            }
            else
            {
                sit[location].insert(it, std::make_tuple(i_min, t_max, true));
            }
            (*it) = std::make_tuple(t_max, i_max, false);
        }
        else if (i_min < t_min && t_max < i_max)
        {
            sit[location].insert(it, std::make_tuple(i_min, t_min, false));
            sit[location].insert(it, std::make_tuple(t_min, t_max, true));
            (*it) = std::make_tuple(t_max, i_max, false);
        }
        else
        {
            if (it != sit[location].begin() && 
                (location != goal_location || i_min != constraint_table.length_min) &&
                i_min == std::get<1>(*std::prev(it)) && std::get<2>(*std::prev(it)))
            {
                if (it != sit[location].end() && std::next(it) != sit[location].end() &&
                    (location != goal_location || i_max != constraint_table.length_min) &&
                    i_max == std::get<0>(*std::next(it)) && std::get<2>(*std::next(it)))
                {
                    (*std::prev(it)) = std::make_tuple(std::get<0>(*std::prev(it)), std::get<1>(*std::next(it)), true);
                    sit[location].erase(std::next(it));
                    it = sit[location].erase(it);
                }
                else
                {
                    (*std::prev(it)) = std::make_tuple(std::get<0>(*std::prev(it)), i_max, true);
                    it = sit[location].erase(it);
                }
                --it;
            }
            else
            {
                if (it != sit[location].end() && std::next(it) != sit[location].end() &&
                    (location != goal_location || i_max != constraint_table.length_min) &&
                    i_max == std::get<0>(*std::next(it)) && std::get<2>(*std::next(it)))
                {
                    (*it) = std::make_tuple(i_min, std::get<1>(*std::next(it)), true);
                    sit[location].erase(std::next(it));
                }
                else
                {
                    (*it) = std::make_tuple(i_min, i_max, true);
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
std::list<std::tuple<double, double, double, bool, bool>> ReservationTable::get_safe_intervals(
    int from, int to, double lower_bound, double upper_bound)
{
    std::list<std::tuple<double, double, double, bool, bool>> safe_intervals;
    
    if (sit[to].empty()) {
        updateSIT(to);
    }

    for (const auto& interval : sit[to]) {
        if (lower_bound >= std::get<1>(interval)) {
            continue;
        }
        if (upper_bound <= std::get<0>(interval)) {
            break;
        }

        double t1 = getEarliestSafeArrival(from, to, 
            std::max(lower_bound, std::get<0>(interval)), interval);

        if (t1 < 0) { // No safe arrival time found
            continue;
        }

        if (std::get<2>(interval)) { // Interval has collisions
            safe_intervals.emplace_back(
                std::get<1>(interval), t1, std::get<1>(interval), true, false);
        }
        else { // Interval is collision-free
            safe_intervals.emplace_back(
                std::get<1>(interval), t1, std::get<1>(interval), false, false);
        }
    }

    return safe_intervals;
}


TimeInterval ReservationTable::get_first_safe_interval(size_t location)
{
    if (sit[location].empty())
        updateSIT(location);
    return sit[location].front();
}

// find a safe interval with t_min as given
bool ReservationTable::find_safe_interval(TimeInterval& interval, size_t location, double t_min)
{
    if (t_min >= std::min(constraint_table.length_max + 1.0, static_cast<double>(MAX_TIMESTEP)))
        return false;
    if (sit[location].empty())
        updateSIT(location);
    for (const auto& i : sit[location])
    {
        if (std::get<0>(i) <= t_min && t_min < std::get<1>(i))
        {
            interval = std::make_tuple(t_min, std::get<1>(i), std::get<2>(i));
            return true;
        }
        else if (t_min < std::get<0>(i))
            break;
    }
    return false;
}

// Helper functions for continuous time collision checking
bool ReservationTable::checkPursuitConflict(const Point3D& pos1, const Point3D& pos2, 
                                          const Vector3D& vel1, const Vector3D& vel2) const 
{
    double dot_product = vel1.dot(vel2);
    double v1_mag = vel1.magnitude();
    double v2_mag = vel2.magnitude();
    
    if (v1_mag > 0 && v2_mag > 0) {
        double cos_angle = dot_product / (v1_mag * v2_mag);
        return cos_angle > 0.7; // Parallel movement (within ~45 degrees)
    }
    return false;
}

bool ReservationTable::checkHeadOnConflict(const Point3D& pos1, const Point3D& pos2,
                                         const Vector3D& vel1, const Vector3D& vel2) const 
{
    double dot_product = vel1.dot(vel2);
    double v1_mag = vel1.magnitude();
    double v2_mag = vel2.magnitude();
    
    if (v1_mag > 0 && v2_mag > 0) {
        double cos_angle = dot_product / (v1_mag * v2_mag);
        return cos_angle < -0.7; // Opposite movement
    }
    return false;
}

// bool ReservationTable::checkIntersectionConflict(const Point3D& pos1, const Point3D& pos2,
//                                                const Vector3D& vel1, const Vector3D& vel2) const 
// {
//     double dot_product = vel1.dot(vel2);
//     double v1_mag = vel1.magnitude();
//     double v2_mag = vel2.magnitude();
    
//     if (v1_mag > 0 && v2_mag > 0) {
//         double cos_angle = dot_product / (v1_mag * v2_mag);
//         return cos_angle >= -0.7 && cos_angle <= 0.7; // Crossing paths
//     }
//     return false;
// }

bool ReservationTable::checkIntersectionConflict(const Point3D& pos1, const Point3D& pos2, 
    const Vector3D& vel1, const Vector3D& vel2,
    size_t agent1, size_t agent2) const
{
    
    Vector3D rel_vel(vel1.x - vel2.x, vel1.y - vel2.y, vel1.z - vel2.z);
    Vector3D rel_pos(pos1.x - pos2.x, pos1.y - pos2.y, pos1.z - pos2.z);

    double rel_vel_dot = rel_vel.dot(rel_vel);
    if (rel_vel_dot == 0) return false; // Avoid division by zero

    double t_min = -rel_pos.dot(rel_vel) / rel_vel_dot;
    if (t_min < 0) return false; // Ignore past collisions

    Point3D pos1_min(
    pos1.x + vel1.x * t_min,
    pos1.y + vel1.y * t_min,
    pos1.z + vel1.z * t_min
    );
    Point3D pos2_min(
    pos2.x + vel2.x * t_min,
    pos2.y + vel2.y * t_min,
    pos2.z + vel2.z * t_min
    );

    double min_distance = pos1_min.distance(pos2_min);

    return min_distance < constraint_table.getRequiredSeparation(agent1, agent2);
}


bool ReservationTable::checkCollisionInInterval(int from, int to, double start_time, double end_time) const
{
    
    for (const auto& agent_pair : constraint_table.agent_info) {
        size_t agent_id = agent_pair.first;
        const auto& agent_data = agent_pair.second;

        cout << "Agent Info for Agent " << agent_id << ":" << endl;
        cout << "  Start Location: " << agent_data.start_location << endl;
        cout << "  Goal Location: " << agent_data.goal_location << endl;
        cout << "  Start Time: " << agent_data.start_time << endl;
        cout << "  Radius: " << agent_data.radius << endl;
        cout << "  Speed: " << agent_data.speed << endl;
        cout << endl; // Add an empty line for better readability

        Point3D pos_from = constraint_table.getAgentPosition(from, start_time);
        Point3D pos_to = constraint_table.getAgentPosition(to, start_time);
        Vector3D vel_from = constraint_table.getAgentVelocity(from, start_time);
        Vector3D vel_to = constraint_table.getAgentVelocity(to, start_time);

        double required_separation = constraint_table.getRequiredSeparation(from, to);

        // Time step for checking conflicts
        double time_step = 0.1; // Adjust as needed
        for (double t = start_time; t < end_time; t += time_step) {
            Point3D pos_from_t = Point3D(
                pos_from.x + vel_from.x * (t - start_time),
                pos_from.y + vel_from.y * (t - start_time),
                pos_from.z + vel_from.z * (t - start_time)
            );
            Point3D pos_to_t = Point3D(
                pos_to.x + vel_to.x * (t - start_time),
                pos_to.y + vel_to.y * (t - start_time),
                pos_to.z + vel_to.z * (t - start_time)
            );
            double distance = pos_from_t.distance(pos_to_t);

            // Pursuit conflict: agents move closely in the same direction
            if ((vel_from.dot(vel_to) > 0) && (distance < required_separation)) {
                cout << "Pursuit conflict detected at time " << t << endl;
                return true;
            }

            // Head-on conflict: agents move in opposite directions
            if ((vel_from.dot(vel_to) < 0) && (distance < required_separation)) {
                cout << "Head-on conflict detected at time " << t << endl;
                return true;
            }

            // Intersection conflict: agents cross paths
            if (checkIntersectionConflict(pos_from_t, pos_to_t, vel_from, vel_to, from, to)) {
                cout << "Intersection conflict detected at time " << t << endl;
                return true;
            }
            
        }
    }

    return false;
    
    
    
    
    
    

    //if (checkPursuitConflict(pos_from, pos_to, vel_from, vel_to) ||
    //    checkHeadOnConflict(pos_from, pos_to, vel_from, vel_to) ||
    //    checkIntersectionConflict(pos_from, pos_to, vel_from, vel_to))
    //{
    //    return true;
    //}

    //double required_separation = constraint_table.getRequiredSeparation(from, to);
    //return pos_from.distance(pos_to) < required_separation;
    // return false;
    
}

double ReservationTable::getEarliestSafeArrival(int from, int to, double start_time, const TimeInterval& interval) const 
{
    double t_min = std::get<0>(interval);
    double t_max = std::min(std::get<1>(interval), start_time + 1000.0); // Cap search horizon
    double step = 1.0; // Increase from 0.1 to 1.0

         
    // Add a safety limit to prevent infinite loops
    const int MAX_ITERATIONS = 10000;
    int iterations = 0;

    for (double t = std::max(start_time, t_min); t < t_max && iterations < MAX_ITERATIONS; t += step, iterations++) {
        if (!checkCollisionInInterval(from, to, t, t + step)) {
            
            return t;
        }
    }
    
    if (iterations >= MAX_ITERATIONS) {
        cout << "WARNING: Reached max iterations in getEarliestSafeArrival" << endl;
    }
    
    cout << "No safe arrival found within time window" << endl;
    return -1; // No safe arrival time found
}