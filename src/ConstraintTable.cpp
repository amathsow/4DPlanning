#include "ConstraintTable.h"
#include <cmath>

int ConstraintTable::getMaxTimestep() const // everything is static after the max timestep
{
    int rst = max(max(ct_max_timestep, cat_max_timestep), length_min);
    if (path_table_for_CT != nullptr)
        rst = max(rst, path_table_for_CT->makespan);
    if (path_table_for_CAT != nullptr)
        rst = max(rst, path_table_for_CAT->makespan);
    if (length_max < MAX_TIMESTEP)
        rst = max(rst, length_max);
    if (!landmarks.empty())
        rst = max(rst, landmarks.rbegin()->first);
    return rst;
}

// Geometric conflict detection methods implementation

std::tuple<double, double, double> ConstraintTable::calculateVelocityVector(
    size_t agent_id, size_t from_loc, size_t to_loc) const {
    
    // Get the coordinates for the start and goal locations
    auto from_coords = locationToCoords(from_loc);
    auto to_coords = locationToCoords(to_loc);
    
    // Calculate the direction vector components
    double dx = std::get<0>(to_coords) - std::get<0>(from_coords);
    double dy = std::get<1>(to_coords) - std::get<1>(from_coords);
    double dz = std::get<2>(to_coords) - std::get<2>(from_coords);
    
    // Return the velocity vector as a tuple (x, y, z)
    return std::make_tuple(dx, dy, dz);
}

std::pair<bool, std::pair<double, double>> ConstraintTable::calculateTimeToCollision(
    size_t agent1_id, const std::tuple<double, double, double>& p1_start, const std::tuple<double, double, double>& v1,
    size_t agent2_id, const std::tuple<double, double, double>& p2_start, const std::tuple<double, double, double>& v2,
    double t_start, double t_end) const {
    
    // Get agent radii
    double r1 = agent_info.at(agent1_id).radius;
    double r2 = agent_info.at(agent2_id).radius;
    
    // Calculate minimum separation distance required
    double min_separation = r1 + r2 + global_safety_distance;
    
    // Calculate the relative position and velocity vectors
    double dx = std::get<0>(p1_start) - std::get<0>(p2_start);
    double dy = std::get<1>(p1_start) - std::get<1>(p2_start);
    double dz = std::get<2>(p1_start) - std::get<2>(p2_start);
    
    double dvx = std::get<0>(v1) - std::get<0>(v2);
    double dvy = std::get<1>(v1) - std::get<1>(v2);
    double dvz = std::get<2>(v1) - std::get<2>(v2);
    
    // Calculate quadratic formula coefficients
    double a = dvx * dvx + dvy * dvy + dvz * dvz;
    double b = 2 * (dx * dvx + dy * dvy + dz * dvz);
    double c = dx * dx + dy * dy + dz * dz - min_separation * min_separation;
    
    // Check if the agents are already colliding at t_start
    if (c <= 0) {
        return std::make_pair(true, std::make_pair(t_start, t_start));
    }
    
    // Check if the agents are stationary relative to each other
    if (std::abs(a) < 1e-6) {
        return std::make_pair(false, std::make_pair(0, 0));
    }
    
    // Calculate the discriminant
    double discriminant = b * b - 4 * a * c;
    
    // Check if collision is possible (discriminant >= 0)
    if (discriminant < 0) {
        return std::make_pair(false, std::make_pair(0, 0));
    }
    
    // Calculate collision times
    double t1 = (-b - sqrt(discriminant)) / (2 * a);
    double t2 = (-b + sqrt(discriminant)) / (2 * a);
    
    // Sort the times
    if (t1 > t2) {
        std::swap(t1, t2);
    }
    
    // Check if collision occurs within the time interval [t_start, t_end]
    bool collision = (t1 <= t_end && t2 >= t_start);
    
    // Adjust collision interval to the given time bounds
    double collision_start = std::max(t1, t_start);
    double collision_end = std::min(t2, t_end);
    
    return std::make_pair(collision, std::make_pair(collision_start, collision_end));
}

std::pair<double, double> ConstraintTable::getConflictInterval(
    size_t agent1_id, size_t agent1_from, size_t agent1_to, 
    size_t agent2_id, size_t agent2_from, size_t agent2_to,
    double t_start, double t_end) const {
    
    // Get starting positions
    auto p1_start = locationToCoords(agent1_from);
    auto p2_start = locationToCoords(agent2_from);
    
    // Calculate velocity vectors
    auto v1 = calculateVelocityVector(agent1_id, agent1_from, agent1_to);
    auto v2 = calculateVelocityVector(agent2_id, agent2_from, agent2_to);
    
    // Calculate time to collision
    auto [collides, interval] = calculateTimeToCollision(
        agent1_id, p1_start, v1, agent2_id, p2_start, v2, t_start, t_end);
    
    if (collides) {
        return interval;
    } else {
        // No collision, return invalid interval
        return std::make_pair(-1.0, -1.0);
    }
}

bool ConstraintTable::hasGeometricCollision(
    size_t agent1_id, size_t agent1_from, size_t agent1_to, 
    size_t agent2_id, size_t agent2_from, size_t agent2_to,
    double t_start, double t_end) const {
    
    // Increment collision counter for profiling and debugging
    num_geometric_collisions++;
    
    // Quick check 1: Are the agents the same? If so, no collision
    if (agent1_id == agent2_id) {
        return false;
    }
    
    // Quick check 2: No need to do complex calculations if both agents are stationary at the same positions
    if (agent1_from == agent1_to && agent2_from == agent2_to) {
        // If both are stationary, just check distance between them
        auto p1 = locationToCoords(agent1_from);
        auto p2 = locationToCoords(agent2_from);
        
        double dx = std::get<0>(p1) - std::get<0>(p2);
        double dy = std::get<1>(p1) - std::get<1>(p2);
        double dz = std::get<2>(p1) - std::get<2>(p2);
        
        double distance_squared = dx*dx + dy*dy + dz*dz;
        
        // Get minimum required separation
        double r1 = agent_info.at(agent1_id).radius;
        double r2 = agent_info.at(agent2_id).radius;
        double min_separation = r1 + r2 + global_safety_distance;
        
        return distance_squared <= min_separation * min_separation;
    }
    
    // Quick check 3: Do a simple distance check to see if agents are far apart
    auto p1_from = locationToCoords(agent1_from);
    auto p2_from = locationToCoords(agent2_from);
    
    double start_dx = std::get<0>(p1_from) - std::get<0>(p2_from);
    double start_dy = std::get<1>(p1_from) - std::get<1>(p2_from);
    double start_dz = std::get<2>(p1_from) - std::get<2>(p2_from);
    
    double start_distance_squared = start_dx*start_dx + start_dy*start_dy + start_dz*start_dz;
    
    // Get radii (or default if not found)
    double r1 = 0.5, r2 = 0.5;
    if (agent_info.count(agent1_id) > 0)
        r1 = agent_info.at(agent1_id).radius;
    if (agent_info.count(agent2_id) > 0)
        r2 = agent_info.at(agent2_id).radius;
    
    // Calculate maximum separation for the time period (assuming max speed)
    double max_speed1 = agent_info.count(agent1_id) > 0 ? agent_info.at(agent1_id).speed : 1.0;
    double max_speed2 = agent_info.count(agent2_id) > 0 ? agent_info.at(agent2_id).speed : 1.0;
    
    // Maximum distance agents could travel in this time
    double max_travel_distance = (max_speed1 + max_speed2) * (t_end - t_start);
    
    // Minimum required separation
    double min_separation = r1 + r2 + global_safety_distance;
    
    // If agents are too far apart to possibly collide, even with maximum movement
    double max_possible_approach = max_travel_distance + min_separation;
    if (sqrt(start_distance_squared) > max_possible_approach) {
        return false;
    }
    
    // If we get here, we need to do the full calculation
    auto conflict_interval = getConflictInterval(
        agent1_id, agent1_from, agent1_to, agent2_id, agent2_from, agent2_to, t_start, t_end);
    
    // If the interval is valid (start <= end), there's a collision
    return conflict_interval.first <= conflict_interval.second && conflict_interval.first >= 0;
}

// New implementations for dynamic conflict detection

std::tuple<double, double, double> ConstraintTable::getDirectionVector(size_t from_loc, size_t to_loc) const {
    auto from_coords = locationToCoords(from_loc);
    auto to_coords = locationToCoords(to_loc);
    
    double dx = std::get<0>(to_coords) - std::get<0>(from_coords);
    double dy = std::get<1>(to_coords) - std::get<1>(from_coords);
    double dz = std::get<2>(to_coords) - std::get<2>(from_coords);
    
    // Calculate magnitude for normalization
    double magnitude = std::sqrt(dx * dx + dy * dy + dz * dz);
    
    // Avoid division by zero
    if (magnitude > 0) {
        dx /= magnitude;
        dy /= magnitude;
        dz /= magnitude;
    }
    
    return std::make_tuple(dx, dy, dz);
}

double ConstraintTable::calculateDirectionSimilarity(const std::tuple<double, double, double>& dir1, 
                                                   const std::tuple<double, double, double>& dir2) const {
    // Calculate dot product to determine direction similarity
    return std::get<0>(dir1) * std::get<0>(dir2) + 
           std::get<1>(dir1) * std::get<1>(dir2) + 
           std::get<2>(dir1) * std::get<2>(dir2);
}

double ConstraintTable::getRequiredSeparation(size_t agent1_id, size_t agent2_id, ConflictType conflict_type) const {
    const auto& info1 = agent_info.at(agent1_id);
    const auto& info2 = agent_info.at(agent2_id);
    
    // Base separation is sum of radii plus safety distances
    double base_separation = info1.radius + info2.radius + info1.safety_distance + info2.safety_distance;
    
    // Adjust based on conflict type
    switch (conflict_type) {
        case PURSUIT:
            // For pursuit conflicts, we need more space if trailing agent is faster
            if (info1.speed > info2.speed) {
                return base_separation * (1.0 + (info1.speed - info2.speed) / info2.speed);
            } else if (info2.speed > info1.speed) {
                return base_separation * (1.0 + (info2.speed - info1.speed) / info1.speed);
            }
            return base_separation;
            
        case HEAD_ON:
            // For head-on conflicts, we need more space based on combined speeds
            return base_separation * (1.0 + (info1.speed + info2.speed) / (2.0 * global_safety_distance));
            
        case INTERSECTION:
            // For intersection conflicts, we need moderate additional space
            return base_separation * 1.2;
            
        default:
            return base_separation;
    }
}

ConstraintTable::ConflictType ConstraintTable::detectConflictType(size_t agent1_id, size_t agent1_from, size_t agent1_to, 
                                              size_t agent2_id, size_t agent2_from, size_t agent2_to) const {
    // Get direction vectors for both agents
    auto dir1 = getDirectionVector(agent1_from, agent1_to);
    auto dir2 = getDirectionVector(agent2_from, agent2_to);
    
    // Calculate direction similarity (dot product of direction vectors)
    double dirSimilarity = calculateDirectionSimilarity(dir1, dir2);
    
    // Check for different conflict types based on direction similarity
    if (dirSimilarity > 0.7) {  // Agents moving in similar directions (cos(45°) ≈ 0.7)
        return PURSUIT;
    } else if (dirSimilarity < -0.7) {  // Agents moving in opposite directions
        return HEAD_ON;
    } else {  // Agents crossing paths
        return INTERSECTION;
    }
}

bool ConstraintTable::hasPursuitConflict(size_t agent1_id, size_t agent1_start, size_t agent1_goal,
                                      size_t agent2_id, size_t agent2_start, size_t agent2_goal) const {
    auto pos1 = getDirectionVector(agent1_start, agent1_goal);
    auto pos2 = getDirectionVector(agent2_start, agent2_goal);
    
    // Calculate the Euclidean distance between agent directions
    double dx = std::get<0>(pos1) - std::get<0>(pos2);
    double dy = std::get<1>(pos1) - std::get<1>(pos2);
    double dz = std::get<2>(pos1) - std::get<2>(pos2);
    
    // Check if agents are moving in similar directions (angle < 90 degrees)
    double similarity = calculateDirectionSimilarity(pos1, pos2);
    
    // Agents are moving in similar directions, and Euclidean distance is small
    return similarity > 0 && (dx*dx + dy*dy + dz*dz) < 0.5;
}

bool ConstraintTable::hasHeadOnConflict(size_t agent1_id, size_t agent1_start, size_t agent1_goal,
                                      size_t agent2_id, size_t agent2_start, size_t agent2_goal) const {
    auto pos1 = getDirectionVector(agent1_start, agent1_goal);
    auto pos2 = getDirectionVector(agent2_start, agent2_goal);
    
    // Calculate the Euclidean distance between agent directions
    double dx = std::get<0>(pos1) - std::get<0>(pos2);
    double dy = std::get<1>(pos1) - std::get<1>(pos2);
    double dz = std::get<2>(pos1) - std::get<2>(pos2);
    
    // Check if agents are moving in opposite directions (angle > 90 degrees, dot product < 0)
    double similarity = calculateDirectionSimilarity(pos1, pos2);
    
    // Agents are moving in opposite directions
    return similarity < 0;
}

bool ConstraintTable::hasIntersectionConflict(size_t agent1_id, size_t agent1_start, size_t agent1_goal,
                                           size_t agent2_id, size_t agent2_start, size_t agent2_goal) const {
    auto pos1 = getDirectionVector(agent1_start, agent1_goal);
    auto pos2 = getDirectionVector(agent2_start, agent2_goal);
    
    // Calculate the Euclidean distance between agent directions
    double dx = std::get<0>(pos1) - std::get<0>(pos2);
    double dy = std::get<1>(pos1) - std::get<1>(pos2);
    double dz = std::get<2>(pos1) - std::get<2>(pos2);
    
    // Check if agents are moving in perpendicular directions (angle close to 90 degrees, dot product near 0)
    double similarity = calculateDirectionSimilarity(pos1, pos2);
    
    // Agents are moving in perpendicular directions (similarity close to 0)
    return std::abs(similarity) < 0.1;
}

int ConstraintTable::getLastCollisionTimestep(int location) const
{
    int rst = -1;
    if (path_table_for_CAT != nullptr)
        rst = path_table_for_CAT->getLastCollisionTimestep(location);
    if (!cat.empty())
    {
        for (auto t = cat[location].size() - 1; t > rst; t--)
        {
            if (cat[location][t])
                return t;
        }
    }
    return rst;
}
void ConstraintTable::insert2CT(size_t from, size_t to, int t_min, int t_max)
{
	insert2CT(getEdgeIndex(from, to), t_min, t_max);
}
void ConstraintTable::insert2CT(size_t loc, int t_min, int t_max)
{
	assert(loc >= 0);
	ct[loc].emplace_back(t_min, t_max);
	if (t_max < MAX_TIMESTEP && t_max > ct_max_timestep)
	{
        ct_max_timestep = t_max;
	}
	else if (t_max == MAX_TIMESTEP && t_min > ct_max_timestep)
	{
        ct_max_timestep = t_min;
	}
}
// build the constraint table for the given agent at the give node
void ConstraintTable::insert2CT(const HLNode& node, int agent)
{
    auto curr = &node;
    while (curr->parent != nullptr)
    {
        insert2CT(curr->constraints, agent);
        curr = curr->parent;
    }
}
// add constraints for the given agent
void ConstraintTable::insert2CT(const list<Constraint>& constraints, int agent)
{
    if (constraints.empty())
        return;
    int a, x, y, t;
    constraint_type type;
    tie(a, x, y, t, type) = constraints.front();
    switch (type)
    {
        case constraint_type::LEQLENGTH:
            assert(constraints.size() == 1);
            if (agent == a) // this agent has to reach its goal at or before timestep t.
                length_max = min(length_max, t);
            else // other agents cannot stay at x at or after timestep t
                insert2CT(x, t, MAX_TIMESTEP);
            break;
        case constraint_type::GLENGTH:
            assert(constraints.size() == 1);
            if (a == agent) // path of agent_id should be of length at least t + 1
                length_min = max(length_min, t + 1);
            break;
        case constraint_type::POSITIVE_VERTEX:
            assert(constraints.size() == 1);
            if (agent == a) // this agent has to be at x at timestep t
            {
                insertLandmark(x, t);
            }
            else // other agents cannot stay at x at timestep t
            {
                insert2CT(x, t, t + 1);
            }
            break;
        case constraint_type::POSITIVE_EDGE:
            assert(constraints.size() == 1);
            if (agent == a) // this agent has to be at x at timestep t - 1 and be at y at timestep t
            {
                insertLandmark(x, t - 1);
                insertLandmark(y, t);
            }
            else // other agents cannot stay at x at timestep t - 1, be at y at timestep t, or traverse edge (y, x) from timesteps t - 1 to t
            {
                insert2CT(x, t - 1, t);
                insert2CT(y, t, t + 1);
                insert2CT(y, x, t, t + 1);
            }
            break;
        case constraint_type::VERTEX:
            if (a == agent)
            {
                for (const auto& constraint : constraints)
                {
                    tie(a, x, y, t, type) = constraint;
                    insert2CT(x, t, t + 1);
                }
            }
            break;
        case  constraint_type::EDGE:
            assert(constraints.size() == 1);
            if (a == agent)
                insert2CT(x, y, t, t + 1);
            break;
        case constraint_type::BARRIER:
            if (a == agent)
            {
                for (auto constraint : constraints)
                {
                    tie(a, x, y, t, type) = constraint;
                    auto states = decodeBarrier(x, y, t);
                    for (const auto& state : states)
                    {
                        insert2CT(state.first, state.second, state.second + 1);
                    }

                }
            }
            break;
        case constraint_type::RANGE:
            if (a == agent)
            {
                assert(constraints.size() == 1);
                insert2CT(x, y, t + 1); // the agent cannot stay at x from timestep y to timestep t.
            }
            break;
    }
}
void ConstraintTable::insert2CT(const Path& path)
{
    int prev_location = path.front().location;
    int prev_timestep = 0;
    for (int timestep = 0; timestep < (int) path.size(); timestep++)
    {
        auto curr_location = path[timestep].location;
        if (prev_location != curr_location)
        {
            insert2CT(prev_location, prev_timestep, timestep); // add vertex conflict
            insert2CT(curr_location, prev_location, timestep, timestep + 1); // add edge conflict
            prev_location = curr_location;
            prev_timestep = timestep;
        }
    }
    insert2CT(path.back().location, (int) path.size() - 1, MAX_TIMESTEP);
}

void ConstraintTable::insertLandmark(size_t loc, int t)
{
	auto it = landmarks.find(t);
	if (it == landmarks.end())
	{
		landmarks[t] = loc;
	}
	else
		assert(it->second == loc);
}

// build the conflict avoidance table
void ConstraintTable::insert2CAT(int agent, const vector<Path*>& paths)
{
    for (size_t ag = 0; ag < paths.size(); ag++)
    {
        if (ag == agent || paths[ag] == nullptr)
            continue;
        insert2CAT(*paths[ag]);
    }
}
void ConstraintTable::insert2CAT(const Path& path)
{
    if (cat.empty())
    {
        cat.resize(map_size);
        cat_goals.resize(map_size, MAX_TIMESTEP);
    }
    assert(cat_goals[path.back().location] == MAX_TIMESTEP);
    cat_goals[path.back().location] = path.size() - 1;
    for (auto timestep = (int)path.size() - 1; timestep >= 0; timestep--)
    {
        int loc = path[timestep].location;
        if (cat[loc].size() <= timestep)
            cat[loc].resize(timestep + 1, false);
        cat[loc][timestep] = true;
    }
    cat_max_timestep = max(cat_max_timestep, (int)path.size() - 1);
}


// return the location-time pairs on the barrier in an increasing order of their timesteps
list<pair<int, int> > ConstraintTable::decodeBarrier(int x, int y, int t) const
{
	list<pair<int, int> > rst;
	int x1 = x / num_col, y1 = x % num_col;
	int x2 = y / num_col, y2 = y % num_col;
	if (x1 == x2)
	{
		if (y1 < y2)
			for (int i = min(y2 - y1, t); i>= 0; i--)
			{
				rst.emplace_back(x1 * num_col + y2 - i, t - i);
			}
		else
			for (int i = min(y1 - y2, t); i >= 0; i--)
			{
				rst.emplace_back(x1 * num_col + y2 + i, t - i);
			}
	}
	else // y1== y2
	{
		if (x1 < x2)
			for (int i = min(x2 - x1, t); i>= 0; i--)
			{
				rst.emplace_back((x2 - i) * num_col + y1, t - i);
			}
		else
			for (int i = min(x1 - x2, t); i>= 0; i--)
			{
				rst.emplace_back((x2 + i) * num_col + y1, t - i);
			}
	}
	return rst;
}

bool ConstraintTable::constrained(size_t loc, int t) const
{
	assert(loc >= 0);
	
	// Check explicit constraints from the constraint table
	const auto& it = ct.find(loc);
	if (it != ct.end())
	{
		for (const auto& constraint: it->second)
		{
			if (constraint.first <= t && t < constraint.second)
				return true;
		}
	}
	
	// Check landmarks
	const auto& landmark_it = landmarks.find(t);
	if (landmark_it != landmarks.end() && landmark_it->second != loc)
		return true;  // violate the positive vertex constraint
		
	return false;
}

bool ConstraintTable::constrained(size_t curr_loc, size_t next_loc, int next_t) const
{
    // First check explicit edge constraints
    if (constrained(getEdgeIndex(curr_loc, next_loc), next_t))
        return true;
    
    // Now check for geometric collisions with all other agents
    // ACTIVATE geometric collision check
    size_t agent_id = SIZE_MAX;
    
    // Try to identify which agent is moving from curr_loc to next_loc
    for (const auto& agent : agent_info) {
        // Check if this is the agent's starting location or along its path
        if (agent.second.start_location == curr_loc || 
            (path_table_for_CT != nullptr && !path_table_for_CT->table.empty() && 
             path_table_for_CT->table[curr_loc].size() > next_t - 1 && 
             path_table_for_CT->table[curr_loc][next_t - 1] == agent.first)) {
            agent_id = agent.first;
            break;
        }
    }
    
    if (agent_id == SIZE_MAX) return false; // Can't identify the agent, assume no conflict
    
    // Check for conflicts with all other agents
    for (const auto& other_agent : agent_info) {
        size_t other_id = other_agent.first;
        if (other_id == agent_id) continue; // Skip self
        
        // We need the locations of the other agent at timestep next_t-1 and next_t
        size_t other_from = SIZE_MAX;
        size_t other_to = SIZE_MAX;
        
        // Try to determine other agent's locations from path table or agent info
        if (path_table_for_CT != nullptr && !path_table_for_CT->table.empty()) {
            // Search through all locations for the agent at the given timesteps
            for (size_t loc = 0; loc < path_table_for_CT->table.size(); loc++) {
                if (path_table_for_CT->table[loc].size() > next_t-1 && 
                    path_table_for_CT->table[loc][next_t-1] == other_id) {
                    other_from = loc;
                }
                if (path_table_for_CT->table[loc].size() > next_t && 
                    path_table_for_CT->table[loc][next_t] == other_id) {
                    other_to = loc;
                }
            }
        }
        
        // If can't determine from path, use start/goal locations as fallback
        if (other_from == SIZE_MAX) {
            other_from = other_agent.second.start_location;
        }
        if (other_to == SIZE_MAX) {
            other_to = other_agent.second.goal_location;
        }
        
        // Check for geometric collision
        if (hasGeometricCollision(agent_id, curr_loc, next_loc, other_id, other_from, other_to, next_t-1, next_t)) {
            return true; // Conflict detected
        }
    }
    
    return false; // No conflict found
}

void ConstraintTable::copy(const ConstraintTable& other)
{
	length_min = other.length_min;
	length_max = other.length_max;
	num_col = other.num_col;
	num_rows = other.num_rows;
	map_size = other.map_size;
	ct = other.ct;
	ct_max_timestep = other.ct_max_timestep;
	cat = other.cat;
	cat_goals = other.cat_goals;
	cat_max_timestep = other.cat_max_timestep;
	landmarks = other.landmarks;
    path_table_for_CT = other.path_table_for_CT;
    path_table_for_CAT = other.path_table_for_CAT;
    num_depth = other.num_depth;
    agent_info = other.agent_info;
    global_safety_distance = other.global_safety_distance;
    num_geometric_collisions = other.num_geometric_collisions;
}


int ConstraintTable::getNumOfConflictsForStep(size_t curr_id, size_t next_id, int next_timestep) const
{
    int rst = 0;
    if (path_table_for_CAT != nullptr)
        rst = path_table_for_CAT->getNumOfCollisions(curr_id, next_id, next_timestep);

    if (!cat.empty())
    {
        if (cat[next_id].size() > next_timestep and cat[next_id][next_timestep])
            rst++;
        if (curr_id != next_id and cat[next_id].size() >= next_timestep and cat[curr_id].size() > next_timestep and
                cat[next_id][next_timestep - 1]and cat[curr_id][next_timestep])
            rst++;
        if (cat_goals[next_id] < next_timestep)
            rst++;
    }
    return rst;
}
bool ConstraintTable::hasConflictForStep(size_t curr_id, size_t next_id, int next_timestep) const
{
    if (path_table_for_CAT != nullptr and path_table_for_CAT->hasCollisions(curr_id, next_id, next_timestep))
        return true;
    if (!cat.empty())
    {
        if (cat[next_id].size() > next_timestep and cat[next_id][next_timestep])
            return true;
        if (curr_id != next_id and cat[next_id].size() >= next_timestep and cat[curr_id].size() > next_timestep and
            cat[next_id][next_timestep - 1]and cat[curr_id][next_timestep])
            return true;
        if (cat_goals[next_id] < next_timestep)
            return true;
    }
    return false;
}
bool ConstraintTable::hasEdgeConflict(size_t curr_id, size_t next_id, int next_timestep) const
{
    assert(curr_id != next_id);
    if (path_table_for_CAT != nullptr and path_table_for_CAT->hasEdgeCollisions(curr_id, next_id, next_timestep))
        return true;
    return !cat.empty() and curr_id != next_id and cat[next_id].size() >= next_timestep and
            cat[curr_id].size() > next_timestep and
            cat[next_id][next_timestep - 1] and cat[curr_id][next_timestep];
}
int ConstraintTable::getFutureNumOfCollisions(int loc, int t) const
{
    int rst = 0;
    if (path_table_for_CAT != nullptr)
        rst = path_table_for_CAT->getFutureNumOfCollisions(loc, t);
    if (!cat.empty())
    {
        for (auto timestep = t + 1; timestep < cat[loc].size(); timestep++)
        {
            rst += (int)cat[loc][timestep];
        }
    }
    return rst;
}

// return the earliest timestep that the agent can hold the location
int ConstraintTable::getHoldingTime(int location, int earliest_timestep) const
{
    // path table
    int rst = earliest_timestep;
    if (path_table_for_CT!= nullptr)
        rst = path_table_for_CT->getHoldingTime(location, earliest_timestep);
    // CT
	auto it = ct.find(location);
	if (it != ct.end())
	{
		for (auto time_range : it->second)
			rst = max(rst, time_range.second);
	}
	// Landmark
	for (auto landmark : landmarks)
	{
		if (landmark.second != location)
			rst = max(rst, (int)landmark.first + 1);
	}

	return rst;
}