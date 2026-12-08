#include "ConstraintTable.h"
#include <cmath>
#include <iostream>
#include <limits> // Required for numeric_limits
#include <algorithm>


double ConstraintTable::global_safety_distance = 1.0;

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
    
    if (from_loc == to_loc) return std::make_tuple(0.0, 0.0, 0.0);
    
    auto from_coords = locationToCoords(from_loc);
    auto to_coords = locationToCoords(to_loc);
    
    double dx = std::get<0>(to_coords) - std::get<0>(from_coords);
    double dy = std::get<1>(to_coords) - std::get<1>(from_coords);
    double dz = std::get<2>(to_coords) - std::get<2>(from_coords);
    
    // Get agent's speed
    double speed = 1.0; // Default
    auto it = agent_info.find(agent_id);
    if (it != agent_info.end()) {
        speed = it->second.speed;
    }
    
    // Normalize direction and scale by speed
    double dist = std::sqrt(dx*dx + dy*dy + dz*dz);
    if (dist < 1e-9) return std::make_tuple(0.0, 0.0, 0.0);
    
    return std::make_tuple(
        (dx / dist) * speed,
        (dy / dist) * speed,
        (dz / dist) * speed
    );
}

std::pair<bool, std::pair<double, double>> ConstraintTable::calculateTimeToCollision(
    size_t agent1_id, const std::tuple<double, double, double>& p1_start, const std::tuple<double, double, double>& v1,
    size_t agent2_id, const std::tuple<double, double, double>& p2_start, const std::tuple<double, double, double>& v2,
    double t_start, double t_end) const {
    
    // Get agent radii
    double r1 = 0.5, r2 = 0.5; // Default radii
    auto it1 = agent_info.find(agent1_id);
    auto it2 = agent_info.find(agent2_id);
    if (it1 != agent_info.end()) r1 = it1->second.radius;
    if (it2 != agent_info.end()) r2 = it2->second.radius;
    
    // Calculate velocity directions to determine conflict type
    double v1_mag = std::sqrt(std::get<0>(v1)*std::get<0>(v1) + std::get<1>(v1)*std::get<1>(v1) + std::get<2>(v1)*std::get<2>(v1));
    double v2_mag = std::sqrt(std::get<0>(v2)*std::get<0>(v2) + std::get<1>(v2)*std::get<1>(v2) + std::get<2>(v2)*std::get<2>(v2));
    
    // Determine conflict type based on velocity directions
    ConflictType conflict_type = NONE;
    if (v1_mag > 1e-9 && v2_mag > 1e-9) { // Both agents moving
        // Normalize velocity vectors
        auto v1_norm = std::make_tuple(std::get<0>(v1)/v1_mag, std::get<1>(v1)/v1_mag, std::get<2>(v1)/v1_mag);
        auto v2_norm = std::make_tuple(std::get<0>(v2)/v2_mag, std::get<1>(v2)/v2_mag, std::get<2>(v2)/v2_mag);
        
        // Calculate dot product of normalized velocity vectors
        double dot_product = std::get<0>(v1_norm)*std::get<0>(v2_norm) + 
                            std::get<1>(v1_norm)*std::get<1>(v2_norm) + 
                            std::get<2>(v1_norm)*std::get<2>(v2_norm);
        
        if (dot_product > 0.7) {        // cos(45°) ≈ 0.7 - similar directions
            conflict_type = PURSUIT;
        } else if (dot_product < -0.7) { // cos(135°) ≈ -0.7 - opposite directions  
            conflict_type = HEAD_ON;
        } else {                        // perpendicular directions
            conflict_type = INTERSECTION;
        }
    }
    
    // Get conflict-type-aware required separation
    double min_dist;
    if (conflict_type != NONE) {
        min_dist = getRequiredSeparation(agent1_id, agent2_id, conflict_type);
    } else {
        // Fallback to basic separation for stationary agents
        min_dist = r1 + r2 + global_safety_distance;
    }
    
    // Relative position and velocity
    double x0 = std::get<0>(p1_start) - std::get<0>(p2_start);
    double y0 = std::get<1>(p1_start) - std::get<1>(p2_start);
    double z0 = std::get<2>(p1_start) - std::get<2>(p2_start);
    
    double vx = std::get<0>(v1) - std::get<0>(v2);
    double vy = std::get<1>(v1) - std::get<1>(v2);
    double vz = std::get<2>(v1) - std::get<2>(v2);
    
    // Quadratic equation coefficients: at² + bt + c = 0
    // Where t is time to collision if distance = min_dist
    double a = vx*vx + vy*vy + vz*vz;
    double b = 2 * (x0*vx + y0*vy + z0*vz);
    double c = x0*x0 + y0*y0 + z0*z0 - min_dist*min_dist;
    
    // Agents not moving relative to each other
    if (std::abs(a) < 1e-9) {
        // Check if they're already colliding
        return {c <= 0, {t_start, t_end}}; 
    }
    
    // Solve quadratic equation
    double discriminant = b*b - 4*a*c;
    
    if (discriminant < 0) {
        // No collision
        return {false, {-1, -1}};
    }
    
    // Calculate collision time interval
    double t1 = (-b - std::sqrt(discriminant)) / (2*a);
    double t2 = (-b + std::sqrt(discriminant)) / (2*a);
    
    // Ensure t1 ≤ t2
    if (t1 > t2) std::swap(t1, t2);
    
    // Check if collision interval overlaps with [t_start, t_end]
    if (t2 < t_start || t1 > t_end) {
        return {false, {-1, -1}}; // No overlap
    }
    
    // Clip collision interval to [t_start, t_end]
    double collision_start = std::max(t1, t_start);
    double collision_end = std::min(t2, t_end);
    
    return {true, {collision_start, collision_end}};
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
    
    // Calculate trajectories
    auto p1_start = locationToCoords(agent1_from);
    auto v1 = calculateVelocityVector(agent1_id, agent1_from, agent1_to);
    
    auto p2_start = locationToCoords(agent2_from);
    auto v2 = calculateVelocityVector(agent2_id, agent2_from, agent2_to);
    
    // Check for collision
    auto collision_result = calculateTimeToCollision(
        agent1_id, p1_start, v1,
        agent2_id, p2_start, v2,
        t_start, t_end
    );
    
    return collision_result.first;
}




double ConstraintTable::getRequiredSeparation(size_t agent1_id, size_t agent2_id, ConflictType conflict_type) const {
    const auto& info1 = agent_info.at(agent1_id);
    const auto& info2 = agent_info.at(agent2_id);
    
    // Base separation is sum of radii plus one global safety distance
    double base_separation = info1.radius + info2.radius + global_safety_distance;
    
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
    // Check NFZ constraints
    for (const auto& nfz : nfz_constraints) {
        if (static_cast<size_t>(std::get<0>(nfz)) == loc && 
            t >= std::get<1>(nfz) && 
            t < std::get<2>(nfz)) {
            // Remove debug output for cleaner logs
            // std::cout << "NFZ CONSTRAINT TRIGGERED: location=" << loc 
            //           << ", time=" << t << ", NFZ_range=[" 
            //           << std::get<1>(nfz) << "," << std::get<2>(nfz) << ")" << std::endl;
            return true; // Location is in NFZ during this time
        }
    }
    
    return false; // Only geometric and NFZ constraints active
}

bool ConstraintTable::constrained(size_t curr_loc, size_t next_loc, int next_t) const
{
    // COMMENT OUT: All discrete edge constraint checks
    // size_t edge = getEdgeIndex(curr_loc, next_loc);
    // auto it = ct.find(edge);
    // if (it != ct.end()) {
    //     for (const auto& constraint : it->second) {
    //         if (constraint.first <= next_t && next_t < constraint.second)
    //             return true;
    //     }
    // }
    
    return false; // No discrete edge constraints in pure geometric mode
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
    agent_position_cache = other.agent_position_cache;
    nfz_constraints = other.nfz_constraints;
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

// Helper method to calculate travel time between locations
double ConstraintTable::getTravelTime(size_t start_loc, size_t end_loc, double agent_speed) const {
    if (start_loc == end_loc) return 0.0;
    if (agent_speed <= 1e-9) return std::numeric_limits<double>::infinity();

    auto start_coords = locationToCoords(start_loc);
    auto end_coords = locationToCoords(end_loc);

    double dx = std::get<0>(end_coords) - std::get<0>(start_coords);
    double dy = std::get<1>(end_coords) - std::get<1>(start_coords);
    double dz = std::get<2>(end_coords) - std::get<2>(start_coords);

    double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
    return distance / agent_speed;
}

// Convert location ID to 3D coordinates
std::tuple<double, double, double> ConstraintTable::locationToCoords(size_t loc) const {
    int z = loc / (num_col * num_rows);
    int remaining = loc % (num_col * num_rows);
    int y = remaining / num_col;
    int x = remaining % num_col;
    return std::make_tuple(x, y, z);
}


// Checks for geometric collisions during a move for a specific agent
bool ConstraintTable::hasGeometricCollisionDuringMove(
    size_t moving_agent_id, int from, int to,
    double move_start_time, double move_end_time) const
{
    // Basic checks
    if (move_start_time >= move_end_time) return false;
    // If no other agents or path table, no collision is possible
    if (this->agent_info.empty() || this->path_table_for_CT == nullptr) {
        //cout << "no other agents or path table, no collision is possible" << endl;
        return false;
    }

    // Calculate the moving agent's trajectory parameters once
    auto agent1_info_it = this->agent_info.find(moving_agent_id);
    if (agent1_info_it == this->agent_info.end()) return false; // Should not happen if populated
    double r1 = agent1_info_it->second.radius;
    double s1 = agent1_info_it->second.speed;
    
    auto p1_start = this->locationToCoords(from);
    auto v1 = this->calculateVelocityVector(moving_agent_id, from, to);
    
    // Check against all other agents present in agent_info
    for (const auto& agent_pair : this->agent_info) {
        //cout << "agent_pair: " << agent_pair.first << endl;
        size_t other_agent_id = agent_pair.first;
        // Skip check against self
        if (other_agent_id == moving_agent_id) continue;

        // Iterate through discrete timesteps that overlap with the move interval
        auto agent2_info_it = this->agent_info.find(other_agent_id);
        if (agent2_info_it == this->agent_info.end()) continue; // Skip if other agent info missing
        double r2 = agent2_info_it->second.radius;
        double s2 = agent2_info_it->second.speed;
        
        // --- Pruning Pre-calculations --- 
        // Use maximum possible separation for pruning (worst-case scenario)
        double max_possible_sep = r1 + r2 + global_safety_distance * 2.0; // Conservative estimate
        double max_approach_step = (s1 + s2) * 1.0; // Max distance covered towards each other in 1 timestep
        double cutoff_dist_sq = pow(max_possible_sep + max_approach_step, 2);
        // --- End Pruning Pre-calculations ---
        
        int start_timestep_floor = static_cast<int>(std::floor(move_start_time));
        int end_timestep_ceil = static_cast<int>(std::ceil(move_end_time));
        start_timestep_floor = std::max(0, start_timestep_floor);

        for (int t = start_timestep_floor; t < end_timestep_ceil; ++t) {
            // Get the other agent's planned move during the discrete interval [t, t+1)
            auto other_move = this->get_agent_move(other_agent_id, t);
            size_t other_from = other_move.first;
            size_t other_to = other_move.second;
            
            // If other agent's position is unknown or invalid for this timestep, skip
            if (other_from == std::numeric_limits<size_t>::max()) continue;
            
            // --- Pruning Check for timestep t --- 
            // Estimate agent 1's position at time t
            double t_relative = std::max(0.0, static_cast<double>(t) - move_start_time);
            std::tuple<double, double, double> p1_at_t = { 
                std::get<0>(p1_start) + std::get<0>(v1) * t_relative,
                std::get<1>(p1_start) + std::get<1>(v1) * t_relative,
                std::get<2>(p1_start) + std::get<2>(v1) * t_relative
            };
            // Other agent starts at other_from at time t
            auto p2_at_t = this->locationToCoords(other_from);

            double dx = std::get<0>(p1_at_t) - std::get<0>(p2_at_t);
            double dy = std::get<1>(p1_at_t) - std::get<1>(p2_at_t);
            double dz = std::get<2>(p1_at_t) - std::get<2>(p2_at_t);
            double current_dist_sq = dx*dx + dy*dy + dz*dz;

            if (current_dist_sq > cutoff_dist_sq) {
                continue; // Agents too far apart at start of t to collide before t+1
            }
            // --- End Pruning Check ---
            
            // Calculate other agent's trajectory parameters for the step [t, t+1)
            auto p2_start = this->locationToCoords(other_from);
            auto v2 = this->calculateVelocityVector(other_agent_id, other_from, other_to);
            
            // Determine the actual time window of overlap
            double overlap_start = std::max(move_start_time, static_cast<double>(t));
            double overlap_end = std::min(move_end_time, static_cast<double>(t + 1.0));
            
            // If there's a positive duration overlap
            if (overlap_start < overlap_end - 1e-9) { // Use epsilon
                // Check for collision within this specific overlap window
                if (this->hasGeometricCollision(
                        moving_agent_id, from, to,
                        other_agent_id, other_from, other_to,
                        overlap_start, overlap_end))
                {
                    // std::cout << "Geometric collision detected: agent " << moving_agent_id << " vs " << other_agent_id << std::endl;
                    return true; // Collision detected
                }
            }
        } // End loop over discrete timesteps t
    } // End loop over other agents

    // No collisions found
    return false;
}


// Check for geometric collisions during a wait for a specific agent
bool ConstraintTable::hasGeometricCollisionDuringWait(
    size_t waiting_agent_id, int location,
    double wait_start_time, double wait_end_time) const
{
     // Basic checks
     if (wait_start_time >= wait_end_time) return false;
     // If no other agents or path table, no collision is possible
     if (this->agent_info.empty() || this->path_table_for_CT == nullptr) {
         return false;
     }

    // The waiting agent is stationary at 'location'
    auto agent1_info_it = this->agent_info.find(waiting_agent_id);
    if (agent1_info_it == this->agent_info.end()) return false; 
    double r1 = agent1_info_it->second.radius;
    // double s1 = 0.0; // Waiting agent speed is 0
    
    int from = location;
    int to = location;
    
    // Check against all other agents
    for (const auto& agent_pair : this->agent_info) {
        size_t other_agent_id = agent_pair.first;
        if (other_agent_id == waiting_agent_id) {
            continue; // Skip self
        }
        
        auto agent2_info_it = this->agent_info.find(other_agent_id);
        if (agent2_info_it == this->agent_info.end()) continue; 
        double r2 = agent2_info_it->second.radius;
        double s2 = agent2_info_it->second.speed;
        
        // --- Pruning Pre-calculations --- 
        // Use maximum possible separation for pruning (worst-case scenario)
        double max_possible_sep = r1 + r2 + global_safety_distance * 2.0; // Conservative estimate
        double max_approach_step = (0.0 + s2) * 1.0; // Agent 1 is stationary
        double cutoff_dist_sq = pow(max_possible_sep + max_approach_step, 2);
        // --- End Pruning Pre-calculations ---
        
        
        // Iterate through discrete timesteps overlapping the wait interval
        int start_timestep_floor = static_cast<int>(std::floor(wait_start_time));
        int end_timestep_ceil = static_cast<int>(std::ceil(wait_end_time));
        start_timestep_floor = std::max(0, start_timestep_floor);

        for (int t = start_timestep_floor; t < end_timestep_ceil; ++t) {
            // Get the other agent's move during [t, t+1)
            std::pair<size_t, size_t> other_move = this->get_agent_move(other_agent_id, t);
            size_t other_from = other_move.first;
            size_t other_to = other_move.second;
            
            // Skip if other agent's state is unknown
            if (other_from == std::numeric_limits<size_t>::max()) {
                continue;
            }
            
            // --- Pruning Check for timestep t --- 
            auto p1_at_t = this->locationToCoords(location); // Waiting agent stays put
            auto p2_at_t = this->locationToCoords(other_from); // Other agent starts step t at other_from
            
            double dx_wait = std::get<0>(p1_at_t) - std::get<0>(p2_at_t);
            double dy_wait = std::get<1>(p1_at_t) - std::get<1>(p2_at_t);
            double dz_wait = std::get<2>(p1_at_t) - std::get<2>(p2_at_t);
            double current_dist_sq_wait = dx_wait*dx_wait + dy_wait*dy_wait + dz_wait*dz_wait;
            
            if (current_dist_sq_wait > cutoff_dist_sq) {
                continue; // Agents too far apart at start of t to collide before t+1
            }
            // --- End Pruning Check ---
            
            // Determine the overlap time window
            double overlap_start = std::max(wait_start_time, static_cast<double>(t));
            double overlap_end = std::min(wait_end_time, static_cast<double>(t + 1.0));
            
            // Check for collision if there's a valid overlap duration
            if (overlap_start < overlap_end - 1e-9) { // Use epsilon
                if (this->hasGeometricCollision(
                        waiting_agent_id, from, to, // Waiting agent (stationary)
                        other_agent_id, other_from, other_to, // Other agent's move
                        overlap_start, overlap_end)) // Check within the overlap period
                {
                    // std::cout << "Geometric collision detected during WAIT: agent " << waiting_agent_id << " vs " << other_agent_id << std::endl;
                    // this->num_geometric_collisions++; // Mutating member in const function - needs `mutable` or remove
                    return true; // Collision detected
                }
            }
        } // End loop over timesteps t
    } // End loop over other agents

    // No collision detected during the wait
    return false;
}

// Gets an agent's move [from, to] locations for the discrete interval [timestep, timestep+1)
std::pair<size_t, size_t> ConstraintTable::get_agent_move(size_t agent_id, int timestep) const {
    // Ensure path table exists
    if (this->path_table_for_CT == nullptr) {
        return {std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max()};
    }

    // Build agent position cache if not already built
    if (agent_position_cache.empty()) {
        buildAgentPositionCache();
    }
    
    // Determine this agent's start time offset if available
    int start_time_offset = 0;
    auto agent_it_info = this->agent_info.find(agent_id);
    if (agent_it_info != this->agent_info.end()) {
        start_time_offset = static_cast<int>(std::floor(agent_it_info->second.start_time));
    }

    // Convert absolute timestep to path index by subtracting start time
    int relative_timestep = timestep - start_time_offset;

    // If before the agent's start, return the start location
    if (relative_timestep < 0 && agent_it_info != this->agent_info.end()) {
        return {agent_it_info->second.start_location, agent_it_info->second.start_location};
    }
    
    // Check if agent exists in cache
    if (agent_position_cache.find(agent_id) == agent_position_cache.end()) {
        // Agent not found, try to get from agent_info
        if (agent_it_info != this->agent_info.end()) {
            if (relative_timestep < 0) {
                return {agent_it_info->second.start_location, agent_it_info->second.start_location};
            } else {
                // Agent might have finished its path, use goal location
                return {agent_it_info->second.goal_location, agent_it_info->second.goal_location};
            }
        }
        return {std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max()};
    }
    
    const auto& agent_path = agent_position_cache.at(agent_id);
    
    // Handle edge cases
    if (agent_path.empty()) {
        if (agent_it_info != this->agent_info.end()) {
            size_t loc = (relative_timestep <= 0) ? agent_it_info->second.start_location : agent_it_info->second.goal_location;
            return {loc, loc};
        }
        return {std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max()};
    }
    
    // Get from and to positions
    size_t from_loc, to_loc;
    int path_size = static_cast<int>(agent_path.size());
    
    if (relative_timestep < 0) {
        from_loc = agent_path[0];
        to_loc = agent_path[0];
    } else if (relative_timestep >= path_size - 1) {
        from_loc = agent_path.back();
        to_loc = agent_path.back();
    } else {
        from_loc = agent_path[relative_timestep];
        to_loc = agent_path[relative_timestep + 1];
    }
    
    return {from_loc, to_loc};
}

// Build efficient cache of agent positions over time
void ConstraintTable::buildAgentPositionCache() const {
    if (this->path_table_for_CT == nullptr) return;
    
    const auto& path_table = *this->path_table_for_CT;
    agent_position_cache.clear();
    
    // Find the maximum timestep to limit our search
    int max_timestep = 0;
    for (size_t location = 0; location < path_table.table.size(); ++location) {
        max_timestep = std::max(max_timestep, static_cast<int>(path_table.table[location].size()));
    }
    
    // For each agent mentioned in agent_info, build their path
    for (const auto& agent_pair : this->agent_info) {
        size_t agent_id = agent_pair.first;
        std::vector<size_t> agent_path;
        
        // Search through time to find this agent's positions
        for (int t = 0; t < max_timestep; ++t) {
            bool found = false;
            for (size_t location = 0; location < path_table.table.size(); ++location) {
                if (t < static_cast<int>(path_table.table[location].size()) && 
                    path_table.table[location][t] == static_cast<int>(agent_id)) {
                    agent_path.push_back(location);
                    found = true;
                    break;
                }
            }
            if (!found) {
                // Agent not found at this timestep, probably finished
                break;
            }
        }
        
        agent_position_cache[agent_id] = agent_path;
    }
}



// ---------------------------------------------------------------------------------------------
// Separation index for the soft-collision SIPP (see ConstraintTable.h)
std::pair<int, int> ConstraintTable::handoverWindow(const Path& path, size_t hub, size_t goal)
{
    if (path.empty() || goal == hub || static_cast<size_t>(path.back().location) != hub)
        return {1, 0};                                   // not a round trip
    int first = 0;
    while (first < static_cast<int>(path.size()) && static_cast<size_t>(path[first].location) != goal) first++;
    if (first == static_cast<int>(path.size())) return {1, 0};
    int last = first;
    while (last + 1 < static_cast<int>(path.size()) && static_cast<size_t>(path[last + 1].location) == goal) last++;
    return {first, last};
}

void ConstraintTable::prepareSeparationIndex(size_t agent_id, size_t landing_loc) const
{
    if (sep_key.size() != map_size) { sep_key.assign(map_size, 0); sep_build = 0; }
    if (++sep_build == 0) { std::fill(sep_key.begin(), sep_key.end(), 0); sep_build = 1; }   // wrap-around
    sep_pool_used = 0;
    sep_agent = agent_id;
    sep_landing = landing_loc;
    sep_rmax = 0.0;
    const int B = SEP_BUCKET;
    const int cols = static_cast<int>(num_col);
    const int layer = static_cast<int>(num_col * num_rows);
    sep_nbx = (cols + B - 1) / B;
    sep_nby = (static_cast<int>(num_rows) + B - 1) / B;
    sep_nbz = static_cast<int>((map_size + layer - 1) / layer);
    const size_t num_buckets = static_cast<size_t>(sep_nbx) * sep_nby * sep_nbz;
    if (sep_buckets.size() != num_buckets) {
        sep_buckets.assign(num_buckets, std::vector<SepSample>());
        sep_used.clear();
    }
    for (int k : sep_used) sep_buckets[k].clear();            // [speed] only the buckets filled last time
    sep_used.clear();
    if (path_table_for_CAT == nullptr) return;

    const size_t n = path_table_for_CAT->numAgents();
    if (sep_radius.size() != n) {
        sep_radius.assign(n, 0.0);
        sep_hub.assign(n, std::numeric_limits<size_t>::max());
        sep_goal.assign(n, std::numeric_limits<size_t>::max());
        for (const auto& kv : agent_info)
            if (kv.first < n) {
                sep_radius[kv.first] = kv.second.radius;
                sep_hub[kv.first] = kv.second.start_location;
                sep_goal[kv.first] = kv.second.goal_location;
            }
    }
    sep_ra = (agent_id < n) ? sep_radius[agent_id] : 0.0;

    for (size_t b = 0; b < n; ++b) {
        if (b == agent_id) continue;
        const Path* pb = path_table_for_CAT->getPath(static_cast<int>(b));
        if (pb == nullptr || pb->empty()) continue;            // not planned (yet)
        const size_t hub = sep_hub[b];
        const double rb = sep_radius[b];
        const std::pair<int, int> handover = handoverWindow(*pb, hub, sep_goal[b]);
        const size_t landing = pb->back().location;            // hub (round trip) or destination (one-way)
        bool airborne = false;
        for (int t = 0; t < static_cast<int>(pb->size()); ++t) {
            const int loc = (*pb)[t].location;
            if (static_cast<size_t>(loc) == hub || static_cast<size_t>(loc) == landing)
                continue;                                         // take-off / landing (on the ground)
            if (handover.first <= t && t <= handover.second) continue;   // parcel handover
            const int x = loc % cols, y = (loc % layer) / cols, z = loc / layer;
            const int k = (z * sep_nby + y / B) * sep_nbx + x / B;
            std::vector<SepSample>& bucket = sep_buckets[k];
            if (bucket.empty()) sep_used.push_back(k);
            bucket.push_back({rb, t, static_cast<short>(x), static_cast<short>(y)});
            airborne = true;
        }
        // after its path the UAV has landed (at its hub or one-way destination): not checked, no tail
        if (airborne) sep_rmax = std::max(sep_rmax, rb);
    }
}

const std::vector<int>& ConstraintTable::blockedTimes(size_t loc, int& blocked_forever_from) const
{
    static const std::vector<int> none;
    // a UAV is not checked after its path (it has landed), so no cell is blocked forever
    blocked_forever_from = std::numeric_limits<int>::max();
    if (sep_build == 0 || loc >= sep_key.size()) return none;        // index not prepared
    const uint64_t key = sep_key[loc];
    if (static_cast<uint32_t>(key >> 32) == sep_build) {             // computed in this search
        const uint32_t n = static_cast<uint32_t>(key);
        return n == 0 ? none : sep_pool[n - 1];
    }
    const uint64_t stamp = static_cast<uint64_t>(sep_build) << 32;
    if ((sep_agent < sep_hub.size() && loc == sep_hub[sep_agent]) || loc == sep_landing) {
        sep_key[loc] = stamp;                                        // own take-off / landing cell
        return none;
    }
    if (sep_pool_used == sep_pool.size()) sep_pool.emplace_back();
    std::vector<int>& out = sep_pool[sep_pool_used];
    out.clear();
    const int cols = static_cast<int>(num_col), rows = static_cast<int>(num_rows);
    const int layer = cols * rows;
    const int q = static_cast<int>(loc);
    const int qx = q % cols, qy = (q % layer) / cols, qz = q / layer;
    const double reach = sep_ra + sep_rmax + global_safety_distance;
    const int span = std::max(0, static_cast<int>(std::ceil(reach)) - 1);  // |d| < reach on each axis
    const int B = SEP_BUCKET;
    const int bx0 = std::max(0, qx - span) / B, bx1 = std::min(cols - 1, qx + span) / B;
    const int by0 = std::max(0, qy - span) / B, by1 = std::min(rows - 1, qy + span) / B;
    // [speed] only the layers within reach: |dz| > span means |dz| >= ceil(reach) >= sep, never a conflict
    const int z0 = std::max(0, qz - span), z1 = std::min(sep_nbz - 1, qz + span);
    for (int z = z0; z <= z1; ++z) {
        const int dz = z - qz;
        for (int by = by0; by <= by1; ++by)
            for (int bx = bx0; bx <= bx1; ++bx)
                for (const SepSample& s : sep_buckets[(z * sep_nby + by) * sep_nbx + bx]) {
                    const double sep = sep_ra + s.r + global_safety_distance;
                    const int dx = s.x - qx, dy = s.y - qy;
                    if (std::abs(dx) >= sep || std::abs(dy) >= sep || std::abs(dz) >= sep) continue;
                    if (std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz)) < sep) out.push_back(s.t);
                }
    }
    if (out.empty()) { sep_key[loc] = stamp; return none; }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    sep_key[loc] = stamp | static_cast<uint64_t>(++sep_pool_used);
    return out;
}
