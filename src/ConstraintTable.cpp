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

std::pair<double, double> ConstraintTable::calculateVelocityVector(
    size_t agent_id, size_t from_loc, size_t to_loc) const {
    
    auto dir_vector = getDirectionVector(from_loc, to_loc);
    const auto& info = agent_info.at(agent_id);
    
    // Scale the direction vector by agent's speed
    return std::make_pair(
        dir_vector.first * info.speed,
        dir_vector.second * info.speed
    );
}

std::pair<bool, std::pair<double, double>> ConstraintTable::calculateTimeToCollision(
    size_t agent1_id, const std::pair<double, double>& p1_start, const std::pair<double, double>& v1,
    size_t agent2_id, const std::pair<double, double>& p2_start, const std::pair<double, double>& v2,
    double t_start, double t_end) const {
    
    // Get agent radii (plus safety distances)
    const auto& info1 = agent_info.at(agent1_id);
    const auto& info2 = agent_info.at(agent2_id);
    double min_separation = info1.radius + info2.radius + info1.safety_distance + info2.safety_distance;
    double min_separation_squared = min_separation * min_separation;
    
    // Initial position difference
    double dx = p2_start.first - p1_start.first;
    double dy = p2_start.second - p1_start.second;
    
    // Relative velocity
    double dvx = v2.first - v1.first;
    double dvy = v2.second - v1.second;
    
    // Coefficients for quadratic equation: at^2 + bt + c = 0
    // This represents the squared distance between agents over time
    double a = dvx*dvx + dvy*dvy;
    double b = 2 * (dx*dvx + dy*dvy);
    double c = dx*dx + dy*dy - min_separation_squared;
    
    // If a is near zero, agents are moving in parallel
    if (std::abs(a) < 1e-6) {
        // If b is near zero too, distance doesn't change over time
        if (std::abs(b) < 1e-6) {
            // If c <= 0, agents are already in collision
            if (c <= 0) {
                return std::make_pair(true, std::make_pair(t_start, t_end));
            }
            // Otherwise, they never collide
            return std::make_pair(false, std::make_pair(0.0, 0.0));
        }
        
        // Linear case: one solution at -c/b
        double t = -c/b;
        if (t >= t_start && t <= t_end) {
            // Collision happens in the given time interval
            return std::make_pair(true, std::make_pair(t, t));
        }
        return std::make_pair(false, std::make_pair(0.0, 0.0));
    }
    
    // Calculate discriminant
    double discriminant = b*b - 4*a*c;
    
    if (discriminant < 0) {
        // No real solutions, agents never collide
        return std::make_pair(false, std::make_pair(0.0, 0.0));
    }
    
    // Calculate both solutions (entry and exit times)
    double sqrt_discriminant = std::sqrt(discriminant);
    double t1 = (-b - sqrt_discriminant) / (2*a);
    double t2 = (-b + sqrt_discriminant) / (2*a);
    
    // Sort the times
    if (t1 > t2) std::swap(t1, t2);
    
    // Check if collision occurs within the given time interval
    if (t2 < t_start || t1 > t_end) {
        // No collision in the interval
        return std::make_pair(false, std::make_pair(0.0, 0.0));
    }
    
    // Clamp collision times to the interval
    double collision_start = std::max(t1, t_start);
    double collision_end = std::min(t2, t_end);
    
    return std::make_pair(true, std::make_pair(collision_start, collision_end));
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
    
    auto conflict_interval = getConflictInterval(
        agent1_id, agent1_from, agent1_to, agent2_id, agent2_from, agent2_to, t_start, t_end);
    
    // If the interval is valid (start <= end), there's a collision
    return conflict_interval.first <= conflict_interval.second && conflict_interval.first >= 0;
}

// New implementations for dynamic conflict detection

std::pair<double, double> ConstraintTable::getDirectionVector(size_t from_loc, size_t to_loc) const {
    auto from_coords = locationToCoords(from_loc);
    auto to_coords = locationToCoords(to_loc);
    
    double dx = to_coords.first - from_coords.first;
    double dy = to_coords.second - from_coords.second;
    
    // Normalize the direction vector
    double magnitude = sqrt(dx*dx + dy*dy);
    if (magnitude > 0) {
        dx /= magnitude;
        dy /= magnitude;
    }
    
    return std::make_pair(dx, dy);
}

double ConstraintTable::calculateDirectionSimilarity(const std::pair<double, double>& dir1, 
                                                  const std::pair<double, double>& dir2) const {
    // Calculate dot product to determine direction similarity
    return dir1.first * dir2.first + dir1.second * dir2.second;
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

bool ConstraintTable::hasPursuitConflict(size_t agent1_id, size_t agent1_from, size_t agent1_to, 
                                       size_t agent2_id, size_t agent2_from, size_t agent2_to) const {
    // First check if we have a pursuit scenario (agents moving in similar directions)
    auto dir1 = getDirectionVector(agent1_from, agent1_to);
    auto dir2 = getDirectionVector(agent2_from, agent2_to);
    
    double dirSimilarity = calculateDirectionSimilarity(dir1, dir2);
    if (dirSimilarity <= 0.7) {  // Not moving in similar directions
        return false;
    }
    
    // Calculate the positions of the agents
    auto pos1 = locationToCoords(agent1_to);
    auto pos2 = locationToCoords(agent2_to);
    
    // Calculate distance between agents
    double dx = pos1.first - pos2.first;
    double dy = pos1.second - pos2.second;
    double distance = sqrt(dx*dx + dy*dy);
    
    // Check if the distance is less than the required separation for pursuit
    return distance < getRequiredSeparation(agent1_id, agent2_id, PURSUIT);
}

bool ConstraintTable::hasHeadOnConflict(size_t agent1_id, size_t agent1_from, size_t agent1_to, 
                                      size_t agent2_id, size_t agent2_from, size_t agent2_to) const {
    // First check if we have a head-on scenario (agents moving in opposite directions)
    auto dir1 = getDirectionVector(agent1_from, agent1_to);
    auto dir2 = getDirectionVector(agent2_from, agent2_to);
    
    double dirSimilarity = calculateDirectionSimilarity(dir1, dir2);
    if (dirSimilarity >= -0.7) {  // Not moving in opposite directions
        return false;
    }
    
    // Calculate the positions of the agents
    auto pos1 = locationToCoords(agent1_to);
    auto pos2 = locationToCoords(agent2_to);
    
    // Calculate distance between agents
    double dx = pos1.first - pos2.first;
    double dy = pos1.second - pos2.second;
    double distance = sqrt(dx*dx + dy*dy);
    
    // Check if the distance is less than the required separation for head-on
    return distance < getRequiredSeparation(agent1_id, agent2_id, HEAD_ON);
}

bool ConstraintTable::hasIntersectionConflict(size_t agent1_id, size_t agent1_from, size_t agent1_to, 
                                           size_t agent2_id, size_t agent2_from, size_t agent2_to) const {
    // First check if we have an intersection scenario (agents with crossing paths)
    auto dir1 = getDirectionVector(agent1_from, agent1_to);
    auto dir2 = getDirectionVector(agent2_from, agent2_to);
    
    double dirSimilarity = calculateDirectionSimilarity(dir1, dir2);
    if (dirSimilarity <= -0.7 || dirSimilarity >= 0.7) {  // Not crossing paths
        return false;
    }
    
    // Calculate the positions of the agents
    auto pos1 = locationToCoords(agent1_to);
    auto pos2 = locationToCoords(agent2_to);
    
    // Calculate distance between agents
    double dx = pos1.first - pos2.first;
    double dy = pos1.second - pos2.second;
    double distance = sqrt(dx*dx + dy*dy);
    
    // Check if the distance is less than the required separation for intersection
    return distance < getRequiredSeparation(agent1_id, agent2_id, INTERSECTION);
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
    size_t agent_id = SIZE_MAX;
    
    // Try to identify which agent is moving from curr_loc to next_loc
    for (const auto& agent : agent_info) {
        // This is a simplified approach - in reality, you'd need a more reliable way to identify agents
        if (agent.second.start_location == curr_loc) {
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
	map_size = other.map_size;
	ct = other.ct;
	ct_max_timestep = other.ct_max_timestep;
	cat = other.cat;
	cat_goals = other.cat_goals;
	cat_max_timestep = other.cat_max_timestep;
	landmarks = other.landmarks;
    path_table_for_CT = other.path_table_for_CT;
    path_table_for_CAT = other.path_table_for_CAT;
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