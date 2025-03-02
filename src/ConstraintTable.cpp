#include "ConstraintTable.h"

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
	if (loc < map_size)
	{
	    if (path_table_for_CT != nullptr and path_table_for_CT->constrained(loc, loc, t))
	        return true;
		const auto& it = landmarks.find(t);
		if (it != landmarks.end() && it->second != loc)
			return true;  // violate the positive vertex constraint
	}	

	const auto& it = ct.find(loc);
	if (it == ct.end())
	{
		return false;
	}
	for (const auto& constraint: it->second)
	{
		if (constraint.first <= t && t < constraint.second)
			return true;
	}
	return false;
}
bool ConstraintTable::constrained(size_t curr_loc, size_t next_loc, int next_t) const
{
    return (path_table_for_CT != nullptr and path_table_for_CT->constrained(curr_loc, next_loc, next_t)) or
        constrained(getEdgeIndex(curr_loc, next_loc), next_t);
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
    agent_info = other.agent_info;
    global_safety_distance = other.global_safety_distance;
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

double ConstraintTable::getRequiredSeparation(size_t agent1, size_t agent2) const {
    auto it1 = agent_info.find(agent1);
    auto it2 = agent_info.find(agent2);
    
    double radius1 = (it1 != agent_info.end()) ? it1->second.radius : 1.0;
    double radius2 = (it2 != agent_info.end()) ? it2->second.radius : 1.0;
    
    double safety1 = (it1 != agent_info.end()) ? it1->second.safety_distance : global_safety_distance;
    double safety2 = (it2 != agent_info.end()) ? it2->second.safety_distance : global_safety_distance;
    
    double total = radius1 + radius2 + safety1 + safety2;
    cout << "Required separation between " << agent1 << " and " << agent2 
         << ": " << total << " (radius1=" << radius1 << ", radius2=" << radius2 
         << ", safety1=" << safety1 << ", safety2=" << safety2 << ")" << endl;
    
    return total;
}

Point3D ConstraintTable::getAgentPosition(size_t agent_id, double time) const {
    const auto& info_it = agent_info.find(agent_id);
    if (info_it == agent_info.end()) {
        return Point3D(0, 0, 0); // No info for this agent
    }
    
    const AgentInfo& info = info_it->second;
    
    // If time is before agent's start time, agent is at its start position
    if (time < info.start_time) {
        // Convert the agent's start location to 3D coordinates
        // Assuming you have access to the start location in AgentInfo
        size_t start_loc = info.start_location;
        int x = start_loc % num_col;
        int y = (start_loc / num_col) % num_col;
        int z = start_loc / (num_col * num_col);
        return Point3D(x, y, z);
    }
    
    // If we have a path table, we can interpolate the position
    if (path_table_for_CT != nullptr) {
        // Get the agent's path from the path table
        Path path;
        bool has_path = false;
        
        // Check if path_table_for_CT has a path for this agent
        // This will depend on your PathTable implementation
        // You might need to modify this based on your actual implementation
        
        if (!has_path) {
            // If no path in path table, use a direct line from start to goal
            // Assuming you have access to start and goal locations in AgentInfo
            size_t start_loc = info.start_location;
            size_t goal_loc = info.goal_location;
            
            // Get elapsed time since agent started
            double elapsed_time = time - info.start_time;
            
            // Calculate distance traveled at current speed
            double distance_traveled = elapsed_time * info.speed;
            
            // Convert locations to 3D coordinates
            int start_x = start_loc % num_col;
            int start_y = (start_loc / num_col) % num_col;
            int start_z = start_loc / (num_col * num_col);
            
            int goal_x = goal_loc % num_col;
            int goal_y = (goal_loc / num_col) % num_col;
            int goal_z = goal_loc / (num_col * num_col);
            
            // Calculate total path length
            double total_length = sqrt(
                pow(goal_x - start_x, 2) + 
                pow(goal_y - start_y, 2) + 
                pow(goal_z - start_z, 2)
            );
            
            // Calculate progress along path (capped at 1.0)
            double progress = min(1.0, distance_traveled / total_length);
            
            // Interpolate position
            double x = start_x + progress * (goal_x - start_x);
            double y = start_y + progress * (goal_y - start_y);
            double z = start_z + progress * (goal_z - start_z);
            
            return Point3D(x, y, z);
        }
        
        // If we have a path, interpolate along it
        // This part would use the path from the path table
        // Implementation would depend on your Path structure
    }
    
    // Fallback if we can't calculate position
    return Point3D(0, 0, 0);
}

Vector3D ConstraintTable::getAgentVelocity(size_t agent_id, double time) const {
    const auto& info_it = agent_info.find(agent_id);
    if (info_it == agent_info.end()) {
        return Vector3D(0, 0, 0); // No info for this agent
    }
    
    const AgentInfo& info = info_it->second;
    
    // If time is before agent's start time, agent is not moving
    if (time < info.start_time) {
        return Vector3D(0, 0, 0);
    }
    
    // If we have a path table, we can calculate the velocity
    if (path_table_for_CT != nullptr) {
        // Check if path_table_for_CT has a path for this agent
        // This will depend on your PathTable implementation
        
        // If no path or direct path, calculate velocity from start to goal
        // Assuming you have access to start and goal locations in AgentInfo
        size_t start_loc = info.start_location;
        size_t goal_loc = info.goal_location;
        
        // Convert locations to 3D coordinates
        int start_x = start_loc % num_col;
        int start_y = (start_loc / num_col) % num_col;
        int start_z = start_loc / (num_col * num_col);
        
        int goal_x = goal_loc % num_col;
        int goal_y = (goal_loc / num_col) % num_col;
        int goal_z = goal_loc / (num_col * num_col);
        
        // Calculate direction vector
        double dx = goal_x - start_x;
        double dy = goal_y - start_y;
        double dz = goal_z - start_z;
        
        // Normalize and scale by speed
        double length = sqrt(dx*dx + dy*dy + dz*dz);
        if (length > 0) {
            dx = dx / length * info.speed;
            dy = dy / length * info.speed;
            dz = dz / length * info.speed;
        }
        
        return Vector3D(dx, dy, dz);
    }
    
    // Fallback if we can't calculate velocity
    return Vector3D(0, 0, 0);
}

ConstraintTable::Conflict ConstraintTable::detectConflict(
    size_t agent1, size_t agent2,
    const Point3D& pos1, const Point3D& pos2,
    const Vector3D& vel1, const Vector3D& vel2) const {
    
    Conflict conflict;
    double distance = pos1.distance(pos2);
    double required_separation = getRequiredSeparation(agent1, agent2);

    if (distance < required_separation) {
        // Determine conflict type based on velocity vectors
        Vector3D rel_vel(vel2.x - vel1.x, vel2.y - vel1.y, vel2.z - vel1.z);
        double dot_product = vel1.dot(vel2);
        double v1_mag = vel1.magnitude();
        double v2_mag = vel2.magnitude();
        
        if (v1_mag > 0 && v2_mag > 0) {
            double cos_angle = dot_product / (v1_mag * v2_mag);
            
            if (cos_angle > 0.7) { // Parallel movement (within ~45 degrees)
                conflict.type = ConflictType::PURSUIT;
            }
            else if (cos_angle < -0.7) { // Opposite movement
                conflict.type = ConflictType::HEAD_ON;
            }
            else {
                conflict.type = ConflictType::INTERSECTION;
            }
        }
        
        conflict.distance = distance;
        conflict.agent1 = agent1;
        conflict.agent2 = agent2;
        conflict.pos1 = pos1;
        conflict.pos2 = pos2;
        conflict.vel1 = vel1;
        conflict.vel2 = vel2;
    }
    
    return conflict;
}

bool ConstraintTable::willConflict(size_t agent1, size_t agent2, double time) const {
    const auto& info1 = agent_info.find(agent1);
    const auto& info2 = agent_info.find(agent2);
    
    // Check if both agents have started at this time
    if (info1 == agent_info.end() || info2 == agent_info.end() ||
        time < info1->second.start_time || time < info2->second.start_time) {
        return false;
    }

    Point3D pos1 = getAgentPosition(agent1, time);
    Point3D pos2 = getAgentPosition(agent2, time);
    Vector3D vel1 = getAgentVelocity(agent1, time);
    Vector3D vel2 = getAgentVelocity(agent2, time);
    
    Conflict conflict = detectConflict(agent1, agent2, pos1, pos2, vel1, vel2);
    return conflict.type != ConflictType::NONE;
}
