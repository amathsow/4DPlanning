#include "InitLNS.h"

// [fix] Only in-flight conflicts are counted: a UAV at its start cell (take-off) or at the last cell of
// its path (landing: the hub for a round trip, the destination for a one-way trip), or doing its parcel
// handover at the delivery point (ConstraintTable::handoverWindow), is not checked.
static bool notInFlight(const Path& p, int t, size_t loc, const std::pair<int, int>& handover)
{
    return loc == (size_t)p.front().location || loc == (size_t)p.back().location ||
           (handover.first <= t && t <= handover.second);
}
#include <queue>
#include <algorithm>
//#include "GCBS.h"
//#include "PBS.h"

// DTAPP-IICR simplified constructor
InitLNS::InitLNS(const Instance& instance, vector<Agent>& agents, double time_limit,
         int neighbor_size, int screen,
         bool enable_round_trip, double delivery_wait_time, bool enable_pruning) :
         BasicLNS(instance, time_limit, neighbor_size, screen),
         agents(agents), replan_algo_name("PP"), enable_round_trip(enable_round_trip), delivery_wait_time(delivery_wait_time), enable_pruning(enable_pruning),
         path_table(instance.map_size, agents.size()), collision_graph(agents.size()), goal_table(instance.map_size, -1)
{
    replan_time_limit = time_limit;
    
    // DTAPP-IICR uses only Collision-based destroy strategy
    init_destroy_strategy = COLLISION_BASED;

    for (auto& i : agents) {
        goal_table[i.path_planner->goal_location] = i.id;
    }
}

bool InitLNS::run()
{
    start_time = Time::now();
    bool succ = getInitialSolution();
    runtime = ((fsec)(Time::now() - start_time)).count();
    // Calculate actual success rate: if we timed out, the success rate should be 0
    // if we succeeded, the success rate should be 1 (since InitLNS only succeeds if all collisions are resolved)
    double actual_success_rate = succ ? 1.0 : 0.0;
    iteration_stats.emplace_back(neighbor.agents.size(), sum_of_costs, runtime, "PP", 0, num_of_colliding_pairs, actual_success_rate);
    if (screen >= 3)
        printPath();
    if (screen >= 1)
        cout << "Iteration " << iteration_stats.size() << ", "
             << "group size = " << neighbor.agents.size() << ", "
             << "colliding pairs = " << num_of_colliding_pairs << ", "
             << "solution cost = " << sum_of_costs << ", "
             << "remaining time = " << time_limit - runtime << endl;
    if (runtime >= time_limit and !succ)
    {
        printResult();
        return false;
    }

    // Calculate initial speed-aware cost
    sum_of_costs = calculateSpeedAwareCost();

    vector<Path*> paths(agents.size());
    for (auto i = 0; i < agents.size(); i++)
        paths[i] = &agents[i].path;
    while (runtime < time_limit and num_of_colliding_pairs > 0)
    {
        assert(instance.validateSolution(paths, sum_of_costs, num_of_colliding_pairs));

        // Use collision-based destroy strategy (DTAPP-IICR)
        succ = generateNeighborByCollisionGraph();
        
        if(!succ || neighbor.agents.empty())
            continue;

        // get colliding pairs
        neighbor.old_colliding_pairs.clear();
        for (int a : neighbor.agents)
        {
            for (auto j: collision_graph[a])
            {
                neighbor.old_colliding_pairs.emplace(min(a, j), max(a, j));
            }
        }
        if (neighbor.old_colliding_pairs.empty()) // no need to replan
            continue;

        // store the neighbor information
        neighbor.old_paths.resize(neighbor.agents.size());
        neighbor.old_sum_of_costs = 0;
        for (int i = 0; i < (int)neighbor.agents.size(); i++)
        {
            int a = neighbor.agents[i];
            if (replan_algo_name == "PP" || neighbor.agents.size() == 1)
                neighbor.old_paths[i] = agents[a].path;
            path_table.deletePath(neighbor.agents[i]);
            double agent_speed = agents[a].path_planner->speed;
            int path_length = agents[a].path.size() - 1;
            neighbor.old_sum_of_costs += static_cast<int>(ceil(path_length / agent_speed));
        }
        if (screen >= 2)
        {
            cout << "Neighbors: ";
            for (auto a : neighbor.agents)
                cout << a << ", ";
            cout << endl;
            cout << "Old colliding pairs (" << neighbor.old_colliding_pairs.size() << "): ";
            for (const auto & p : neighbor.old_colliding_pairs)
            {
                cout << "(" << p.first << "," << p.second << "), ";
            }
            cout << endl;

        }

        // Replan using Priority Planning (PP)
        succ = runPP();

        if (screen >= 2)
            cout << "New colliding pairs = " << neighbor.colliding_pairs.size() << endl;
        if (succ) // update collision graph
        {
            num_of_colliding_pairs += (int)neighbor.colliding_pairs.size() - (int)neighbor.old_colliding_pairs.size();
            for(const auto& agent_pair : neighbor.old_colliding_pairs)
            {
                collision_graph[agent_pair.first].erase(agent_pair.second);
                collision_graph[agent_pair.second].erase(agent_pair.first);
            }
            for(const auto& agent_pair : neighbor.colliding_pairs)
            {
                collision_graph[agent_pair.first].emplace(agent_pair.second);
                collision_graph[agent_pair.second].emplace(agent_pair.first);
            }
            if (screen >= 2)
                printCollisionGraph();
        }
        runtime = ((fsec)(Time::now() - start_time)).count();
        sum_of_costs += neighbor.sum_of_costs - neighbor.old_sum_of_costs;
        if (screen >= 1)
            cout << "Iteration " << iteration_stats.size() << ", "
                 << "group size = " << neighbor.agents.size() << ", "
                 << "colliding pairs = " << num_of_colliding_pairs << ", "
                 << "solution cost = " << sum_of_costs << ", "
                 << "remaining time = " << time_limit - runtime << endl;
        iteration_stats.emplace_back(neighbor.agents.size(), sum_of_costs, runtime, replan_algo_name,
                                     0, num_of_colliding_pairs);
    }

    printResult();
    if (num_of_colliding_pairs > 0)
        printRemainingCollisions();
    return (num_of_colliding_pairs == 0);
}

// [diagnostic] the search and the collision graph must agree: a path the search found conflict-free must
// not create colliding pairs (if it does, the search cannot see that conflict and LNS cannot repair it)
void InitLNS::reportMismatch(int id, size_t new_pairs)
{
    if (agents[id].path_planner->num_collisions != 0 || new_pairs == 0)
        return;
    if (++num_mismatches <= 10)
        cout << "[check] agent " << id << ": the search reported no conflict but its path adds " << new_pairs
             << " colliding pair(s)" << endl;
}

// [diagnostic] where the colliding pairs left at the end collide (same rule as hasCollision)
void InitLNS::printRemainingCollisions() const
{
    cout << "[check] search/collision-graph mismatches: " << num_mismatches << endl;
    int shown = 0;
    for (int i = 0; i < (int)agents.size() && shown < 10; i++) {
        for (int j : collision_graph[i]) {
            if (j <= i || shown >= 10) continue;
            const Agent* ag[2] = {&agents[i], &agents[j]};
            std::pair<int, int> ho[2];
            int lift[2], land[2];
            for (int k = 0; k < 2; k++) {
                const Path& p = ag[k]->path;
                ho[k] = ConstraintTable::handoverWindow(p, ag[k]->path_planner->start_location,
                                                        ag[k]->path_planner->goal_location);
                lift[k] = 0;
                while (lift[k] + 1 < (int)p.size() && p[lift[k]].location == p.front().location) lift[k]++;
                land[k] = (int)p.size() - 1;
                while (land[k] > 0 && p[land[k]].location == p.back().location) land[k]--;
            }
            const double sep = ag[0]->path_planner->radius + ag[1]->path_planner->radius +
                               ConstraintTable::global_safety_distance;
            const int max_time = (int)std::max(ag[0]->path.size(), ag[1]->path.size());
            int first = -1, count = 0;
            double first_dist = 0;
            for (int t = 0; t < max_time; t++) {
                size_t loc[2];
                bool skip = false;
                for (int k = 0; k < 2; k++) {
                    const Path& p = ag[k]->path;
                    loc[k] = (t < (int)p.size()) ? p[t].location : p.back().location;
                    if (notInFlight(p, t, loc[k], ho[k])) skip = true;
                }
                if (skip) continue;
                const double d = std::sqrt(
                    std::pow(instance.getColCoordinate(loc[0]) - instance.getColCoordinate(loc[1]), 2) +
                    std::pow(instance.getRowCoordinate(loc[0]) - instance.getRowCoordinate(loc[1]), 2) +
                    std::pow(instance.getDepthCoordinate(loc[0]) - instance.getDepthCoordinate(loc[1]), 2));
                if (d < sep) { if (first < 0) { first = t; first_dist = d; } count++; }
            }
            cout << "[check] remaining pair (" << i << ", " << j << "): " << count << " conflicting steps, first at t="
                 << first << ", distance " << first_dist << " < " << sep << endl;
            for (int k = 0; k < 2 && first >= 0; k++) {
                const Path& p = ag[k]->path;
                const size_t l = (first < (int)p.size()) ? p[first].location : p.back().location;
                cout << "    UAV " << ag[k]->id << " start " << ag[k]->path_planner->start_time << " at ("
                     << instance.getColCoordinate(l) << "," << instance.getRowCoordinate(l) << ","
                     << instance.getDepthCoordinate(l) << "): " << (first - lift[k] + 1) << " step(s) after take-off, "
                     << (land[k] - first + 1) << " before landing";
                if (ho[k].first <= ho[k].second)
                    cout << ", handover " << ho[k].first << ".." << ho[k].second;
                cout << endl;
            }
            shown++;
        }
    }
}

bool InitLNS::runPP()
{
    auto agents_to_plan = neighbor.agents;

    // [fix] Repair order: random priorities within the group, as in MAPF-LNS2 (Alg. 3 line 13 does not fix
    // the order; the initial plan in getInitialSolution keeps the start-time order). With the start-time
    // order the earlier UAV of a colliding pair was always replanned first, without seeing the later one,
    // so it took the same path again; when the later UAV cannot avoid it (e.g. its fixed take-off is next
    // to the earlier UAV's route) the pair was never repaired, however long LNS ran.
    if (agents_to_plan.size() > 1) {
        std::random_device rd;
        std::mt19937 rng(rd());
        std::shuffle(agents_to_plan.begin(), agents_to_plan.end(), rng);
    }

    if (screen >= 2) {
        cout<<"Neighbors_set: ";
        for (auto id : agents_to_plan)
            cout << id << ", ";
        cout << endl;
    }
    int remaining_agents = (int)agents_to_plan.size();
    auto p = agents_to_plan.begin();
    neighbor.sum_of_costs = 0;
    neighbor.colliding_pairs.clear();
    // [fix] agents of the neighbourhood not replanned yet must not be checked against their old paths
    // (they are restored from neighbor.old_paths if the replanning is rejected)
    for (int a : agents_to_plan)
        agents[a].path.clear();
    runtime = ((fsec)(Time::now() - start_time)).count();
    double T = min(time_limit - runtime, replan_time_limit);
    auto time = Time::now();
    ConstraintTable constraint_table(instance.num_of_cols, instance.map_size, instance.num_of_depth, nullptr, &path_table);

    // Add NFZ constraints to constraint table
    constraint_table.insertNFZConstraints(instance.getNFZConstraints());
    
    // ***** POPULATE agent_info in the ConstraintTable *****
    for (int i = 0; i < instance.getDefaultNumberOfAgents(); ++i) {
        // Fetch ALL required properties using your Instance methods
        double agent_start_time = instance.getAgentStartTime(i);
        double agent_speed = instance.getAgentSpeed(i);
        double agent_radius = instance.getAgentRadius(i);
        double agent_safety_dist = ConstraintTable::global_safety_distance; // Use static global value
        size_t agent_start_loc = instance.getStarts()[i];                  // Use getStarts()
        size_t agent_goal_loc = instance.getGoals()[i];                    // Use getGoals()

        // Call the method ON the specific ConstraintTable object
        constraint_table.setAgentInfo(
            i,                   // Agent ID
            agent_start_time,
            agent_speed,
            agent_radius,
            agent_safety_dist,   // Pass safety distance
            agent_start_loc,     // Pass start location
            agent_goal_loc       // Pass goal location
        );
    }
    
    // *** ADD NFZ CONSTRAINTS from Instance to ConstraintTable ***
    for (const auto& nfz_constraint : instance.getNFZConstraints()) { 
        constraint_table.insert2CT(std::get<0>(nfz_constraint), // location
                                  std::get<1>(nfz_constraint), // t_start
                                  std::get<2>(nfz_constraint)); // t_end
    }

    while (p != agents_to_plan.end() && ((fsec)(Time::now() - time)).count() < T)
    {
        int id = *p;
        
        // Configure SIPP for round-trip if enabled
        if (enable_round_trip) {
            // Cast to SIPP and set round-trip mode
            SIPP* sipp_solver = dynamic_cast<SIPP*>(agents[id].path_planner);
            if (sipp_solver) {
                sipp_solver->setRoundTripMode(true, delivery_wait_time);
                if (screen >= 2) {
                    cout << "  Enabled round-trip mode for agent " << id 
                         << " with delivery wait time: " << delivery_wait_time << " timesteps" << endl;
                }
            }
        }
        
        // Configure SIPP pruning mode and collision handling
        SIPP* sipp_solver = dynamic_cast<SIPP*>(agents[id].path_planner);
        if (sipp_solver) {
            sipp_solver->setPruningMode(enable_pruning);
            sipp_solver->soft_collision = true; // Use soft collision counting for InitLNS
        }
        
        agents[id].path = agents[id].path_planner->findPath(constraint_table);
        assert(!agents[id].path.empty() && agents[id].path.back().location == agents[id].path_planner->goal_location);
        
        // Verify NFZ compliance for this agent's path
        if (!verifyAgentNFZCompliance(agents[id]))
        {
            cout << "WARNING: Agent " << id << " replanned path violates NFZ constraints!" << endl;
        }
        
        // [fix] always check: the search's own count missed pairs (it never saw the other UAVs)
        const size_t pairs_before = neighbor.colliding_pairs.size();
        updateCollidingPairs(neighbor.colliding_pairs, agents[id].id, agents[id].path);
        reportMismatch(id, neighbor.colliding_pairs.size() - pairs_before);
        // Calculate speed-aware cost for this agent
        double agent_speed = agents[id].path_planner->speed;
        int path_length = agents[id].path.size() - 1;
        neighbor.sum_of_costs += static_cast<int>(ceil(path_length / agent_speed));
        remaining_agents--;
        if (screen >= 3)
        {
            runtime = ((fsec)(Time::now() - start_time)).count();
            cout << "After agent " << id << ": Remaining agents = " << remaining_agents <<
                 ", colliding pairs = " << neighbor.colliding_pairs.size() <<
                 ", LL nodes = " << agents[id].path_planner->getNumExpanded() <<
                 ", remaining time = " << time_limit - runtime << " seconds. " << endl;
        }
        if (neighbor.colliding_pairs.size() >= neighbor.old_colliding_pairs.size())
            break;
        path_table.insertPath(agents[id].id, agents[id].path);
        ++p;
    }
    if (p == agents_to_plan.end() && neighbor.colliding_pairs.size() <= neighbor.old_colliding_pairs.size()) // accept new paths
    {
        return true;
    }
    else // stick to old paths
    {
        if (p != agents_to_plan.end())
            num_of_failures++;
        auto p2 = agents_to_plan.begin();
        while (p2 != p)
        {
            int a = *p2;
            path_table.deletePath(agents[a].id);
            ++p2;
        }
        if (!neighbor.old_paths.empty())
        {
            p2 = neighbor.agents.begin();
            for (int i = 0; i < (int)neighbor.agents.size(); i++)
            {
                int a = *p2;
                agents[a].path = neighbor.old_paths[i];
                path_table.insertPath(agents[a].id);
                ++p2;
            }
            neighbor.sum_of_costs = neighbor.old_sum_of_costs;
        }
        return false;
    }
}

bool InitLNS::getInitialSolution()
{
    cout << "InitLNS::getInitialSolution() started" << endl;
    neighbor.agents.clear();
    neighbor.agents.reserve(agents.size());
    sum_of_costs = 0;
    for (int i = 0; i < (int)agents.size(); i++)
    {
        if (agents[i].path.empty())
            neighbor.agents.push_back(i);
        else
        {
            sum_of_costs += (int)agents[i].path.size() - 1;
            path_table.insertPath(agents[i].id, agents[i].path);
        }
    }
    int remaining_agents = (int)neighbor.agents.size();
    
    // *** Sort agents by start time for consistent ordering ***
    std::sort(neighbor.agents.begin(), neighbor.agents.end(), 
              [this](int a, int b) { 
                  return agents[a].path_planner->start_time < agents[b].path_planner->start_time; 
              });

    // *** Randomize order for agents with the same start time ***
    if (neighbor.agents.size() > 1) {
        std::random_device rd;  
        std::mt19937 rng(rd()); 
        
        size_t block_start = 0;
        for (size_t i = 1; i <= neighbor.agents.size(); ++i) {
            if (i == neighbor.agents.size() || 
                agents[neighbor.agents[i]].path_planner->start_time != agents[neighbor.agents[block_start]].path_planner->start_time)
            {
                if (i - block_start > 1) {
                    std::shuffle(neighbor.agents.begin() + block_start, neighbor.agents.begin() + i, rng);
                }
                block_start = i;
            }
        }
    }
    
    // Create constraint table and add NFZ constraints
    ConstraintTable constraint_table(instance.num_of_cols, instance.map_size, instance.num_of_depth, nullptr, &path_table);
    
    // Add NFZ constraints to constraint table
    constraint_table.insertNFZConstraints(instance.getNFZConstraints());
    
    // ***** POPULATE agent_info in the ConstraintTable *****
    for (int i = 0; i < instance.getDefaultNumberOfAgents(); ++i) {
        // Fetch ALL required properties using your Instance methods
        double agent_start_time = instance.getAgentStartTime(i);
        double agent_speed = instance.getAgentSpeed(i);
        double agent_radius = instance.getAgentRadius(i);
        double agent_safety_dist = ConstraintTable::global_safety_distance; // Use static global value
        size_t agent_start_loc = instance.getStarts()[i];                  // Use getStarts()
        size_t agent_goal_loc = instance.getGoals()[i];                    // Use getGoals()

        // Call the method ON the specific ConstraintTable object
        constraint_table.setAgentInfo(
            i,                   // Agent ID
            agent_start_time,
            agent_speed,
            agent_radius,
            agent_safety_dist,   // Pass safety distance
            agent_start_loc,     // Pass start location
            agent_goal_loc       // Pass goal location
        );
    }
    
    // *** ADD NFZ CONSTRAINTS from Instance to ConstraintTable ***
    for (const auto& nfz_constraint : instance.getNFZConstraints()) { 
        constraint_table.insert2CT(std::get<0>(nfz_constraint), // location
                                  std::get<1>(nfz_constraint), // t_start
                                  std::get<2>(nfz_constraint)); // t_end
    }
    
    set<pair<int, int>> colliding_pairs;
    
    for (auto id : neighbor.agents)
    {
        // Configure SIPP for round-trip if enabled
        if (enable_round_trip) {
            // Cast to SIPP and set round-trip mode
            SIPP* sipp_solver = dynamic_cast<SIPP*>(agents[id].path_planner);
            if (sipp_solver) {
                sipp_solver->setRoundTripMode(true, delivery_wait_time);
                if (screen >= 2) {
                    cout << "  Enabled round-trip mode for agent " << id 
                         << " with delivery wait time: " << delivery_wait_time << " timesteps" << endl;
                }
            }
        }
        
        // Configure SIPP pruning mode and collision handling
        SIPP* sipp_solver = dynamic_cast<SIPP*>(agents[id].path_planner);
        if (sipp_solver) {
            sipp_solver->setPruningMode(enable_pruning);
            sipp_solver->soft_collision = true; // Use soft collision counting for InitLNS
        }
        
        auto agent_start = Time::now();
        agents[id].path = agents[id].path_planner->findPath(constraint_table);
        auto agent_end = Time::now();
        double agent_time = ((fsec)(agent_end - agent_start)).count();
        
        //if (agent_time > 1.0) {
        //    cout << "Agent " << id << " findPath took " << agent_time << " seconds" << endl;
        //}
        
        assert(!agents[id].path.empty() && agents[id].path.back().location == agents[id].path_planner->goal_location);
        
        // Verify NFZ compliance for this agent's path
        if (!verifyAgentNFZCompliance(agents[id]))
        {
            cout << "WARNING: Agent " << id << " path violates NFZ constraints!" << endl;
        }
        
        const size_t pairs_before = colliding_pairs.size();
        updateCollidingPairs(colliding_pairs, agents[id].id, agents[id].path);   // [fix] always check
        reportMismatch(id, colliding_pairs.size() - pairs_before);
        sum_of_costs += (int)agents[id].path.size() - 1;
        remaining_agents--;
        path_table.insertPath(agents[id].id, agents[id].path);
        runtime = ((fsec)(Time::now() - start_time)).count();
        if (screen >= 3)
        {
            cout << "After agent " << id << ": Remaining agents = " << remaining_agents <<
                 ", colliding pairs = " << colliding_pairs.size() <<
                 ", LL nodes = " << agents[id].path_planner->getNumExpanded() <<
                 ", remaining time = " << time_limit - runtime << " seconds. " << endl;
        }
        if (runtime > time_limit)
            break;
    }

    num_of_colliding_pairs = colliding_pairs.size();
    for(const auto& agent_pair : colliding_pairs)
    {
        collision_graph[agent_pair.first].emplace(agent_pair.second);
        collision_graph[agent_pair.second].emplace(agent_pair.first);
    }
    if (screen >= 2)
        printCollisionGraph();

    // Build collision graph with speed-aware collision detection
    collision_graph.clear();
    collision_graph.resize(agents.size());
    num_of_colliding_pairs = 0;   // [fix] recounted below over all pairs (was added on top of the count above)
    
    for (int i = 0; i < agents.size(); i++)
    {
        for (int j = i + 1; j < agents.size(); j++)
        {
            if (hasCollision(agents[i], agents[j]))
            {
                collision_graph[i].insert(j);
                collision_graph[j].insert(i);
                num_of_colliding_pairs++;
            }
        }
    }

    return remaining_agents == 0;
}

// return true if the new p[ath has collisions;
bool InitLNS::updateCollidingPairs(set<pair<int, int>>& colliding_pairs, int agent_id, const Path& path) const
{
    bool has_collision = false;
    
    for (int i = 0; i < agents.size(); i++)
    {
        if (i == agent_id) continue;
        
        const Path& other_path = agents[i].path;
        if (path.empty() || other_path.empty()) continue;   // [fix] not planned (yet)
        double agent_radius = agents[agent_id].path_planner->radius;
        double other_radius = agents[i].path_planner->radius;
        // [fix] same separation as hasCollision and the paper (r_i + r_j + gamma)
        double safety_distance = agent_radius + other_radius + ConstraintTable::global_safety_distance;
        const std::pair<int, int> ho1 = ConstraintTable::handoverWindow(path,
            agents[agent_id].path_planner->start_location, agents[agent_id].path_planner->goal_location);
        const std::pair<int, int> ho2 = ConstraintTable::handoverWindow(other_path,
            agents[i].path_planner->start_location, agents[i].path_planner->goal_location);
        
        // Check for collisions between the two paths
        int max_time = max(path.size(), other_path.size());
        
        for (int t = 0; t < max_time; t++)
        {
            // Get positions at time t (stay at goal if path is shorter)
            size_t agent_loc = (t < path.size()) ? path[t].location : path.back().location;
            size_t other_loc = (t < other_path.size()) ? other_path[t].location : other_path.back().location;
            if (notInFlight(path, t, agent_loc, ho1) || notInFlight(other_path, t, other_loc, ho2))
                continue;   // [fix] take-off, landing, handover
            
            // Calculate 3D distance between locations using coordinates
            int agent_x = instance.getColCoordinate(agent_loc);
            int agent_y = instance.getRowCoordinate(agent_loc);
            int agent_z = instance.getDepthCoordinate(agent_loc);
            
            int other_x = instance.getColCoordinate(other_loc);
            int other_y = instance.getRowCoordinate(other_loc);
            int other_z = instance.getDepthCoordinate(other_loc);
            
            double distance = sqrt(pow(agent_x - other_x, 2) + 
                                 pow(agent_y - other_y, 2) + 
                                 pow(agent_z - other_z, 2));
            
            if (distance < safety_distance)
            {
                colliding_pairs.emplace(min(agent_id, i), max(agent_id, i));
                has_collision = true;
                break; // Found collision with this agent, move to next
            }
        }
    }
    
    return has_collision;
}

bool InitLNS::generateNeighborByCollisionGraph()
{
    vector<int> all_vertices;
    all_vertices.reserve(collision_graph.size());
    for (int i = 0; i < (int)collision_graph.size(); i++)
    {
        if (!collision_graph[i].empty())
            all_vertices.push_back(i);
    }
    unordered_map<int, set<int>> G;
    auto v = all_vertices[rand() % all_vertices.size()]; // pick a random vertex
    findConnectedComponent(collision_graph, v, G);
    assert(G.size() > 1);

    assert(neighbor_size <= (int)agents.size());
    set<int> neighbors_set;
    if ((int)G.size() <= neighbor_size)
    {
        for (const auto& node : G)
            neighbors_set.insert(node.first);
        int count = 0;
        while ((int)neighbors_set.size() < neighbor_size && count < 10)
        {
            int a1 = *std::next(neighbors_set.begin(), rand() % neighbors_set.size());
            int a2 = randomWalk(a1, neighbors_set);   // [paper Case 1] geometric walk, new UAVs only
            if (a2 != NO_AGENT)
                neighbors_set.insert(a2);
            else
                count++;
        }
    }
    else
    {
        int a = std::next(G.begin(), rand() % G.size())->first;
        neighbors_set.insert(a);
        while ((int)neighbors_set.size() < neighbor_size)
        {
            a = *std::next(G[a].begin(), rand() % G[a].size());
            neighbors_set.insert(a);
        }
    }
    neighbor.agents.assign(neighbors_set.begin(), neighbors_set.end());
    if (screen >= 2)
        cout << "Generate " << neighbor.agents.size() << " neighbors by collision graph" << endl;
    return true;

}

// [paper Sec. 4.5, Case 1] Spatial random walk. Start at agent_id's position at a random time index t of
// its path, then move to a random cell of the 26-neighbourhood or wait, one step per time index. Stop at
// the first time t where another UAV b (not in `exclude`) is in flight and closer to the walker than
// r_a + r_b + gamma (the collision-graph rule of updateCollidingPairs, with the same take-off / landing /
// handover exemptions), and return b (random among the UAVs hit at that step). NO_AGENT once no UAV is
// in flight any more (after the longest path every UAV has landed).
// The released code (from MAPF-LNS2) only stopped on another UAV in the exact same cell at the same t,
// which almost never happens with continuous separation distances, and could return members of the set.
int InitLNS::randomWalk(int agent_id, const set<int>& exclude)
{
    const Path& own = agents[agent_id].path;
    if (own.empty())
        return NO_AGENT;
    const int n = (int)agents.size();
    const double ra = agents[agent_id].path_planner->radius;
    int horizon = 0;
    vector<int> candidates;
    vector<std::pair<int, int>> handover(n, {1, 0});
    for (int b = 0; b < n; b++)
    {
        const Path& pb = agents[b].path;
        if (b == agent_id || pb.empty() || exclude.count(b))
            continue;
        candidates.push_back(b);
        horizon = max(horizon, (int)pb.size());
        handover[b] = ConstraintTable::handoverWindow(pb, agents[b].path_planner->start_location,
                                                      agents[b].path_planner->goal_location);
    }
    if (candidates.empty())
        return NO_AGENT;

    int t = rand() % (int)own.size();
    int loc = own[t].location;
    vector<int> hits;
    while (t < horizon)
    {
        const int x = instance.getColCoordinate(loc), y = instance.getRowCoordinate(loc),
                  z = instance.getDepthCoordinate(loc);
        hits.clear();
        for (int b : candidates)
        {
            const Path& pb = agents[b].path;
            if (t >= (int)pb.size())
                continue;   // landed
            const size_t lb = pb[t].location;
            if (notInFlight(pb, t, lb, handover[b]))
                continue;   // take-off, landing, handover
            const double dx = x - instance.getColCoordinate(lb), dy = y - instance.getRowCoordinate(lb),
                         dz = z - instance.getDepthCoordinate(lb);
            const double sep = ra + agents[b].path_planner->radius + ConstraintTable::global_safety_distance;
            if (dx * dx + dy * dy + dz * dz < sep * sep)
                hits.push_back(b);
        }
        if (!hits.empty())
            return hits[rand() % hits.size()];
        auto next_locs = instance.getNeighbors(loc);
        next_locs.push_back(loc);   // wait
        loc = *std::next(next_locs.begin(), rand() % next_locs.size());
        t = t + 1;
    }
    return NO_AGENT;
}

void InitLNS::writeIterStatsToFile(const string & file_name) const
{
    std::ofstream output;
    output.open(file_name);
    // header
    output << "sum of costs," <<
           "num of colliding pairs," <<
           "runtime" << endl;

    for (const auto &data : iteration_stats)
    {
        output << data.sum_of_costs << "," <<
               data.num_of_colliding_pairs << "," <<
               data.runtime << endl;
    }
    output.close();
}

void InitLNS::writeResultToFile(const string & file_name, int sum_of_distances, double preprocessing_time) const
{
    std::ifstream infile(file_name);
    bool exist = infile.good();
    infile.close();
    if (!exist)
    {
        ofstream addHeads(file_name);
        addHeads << "runtime,num of collisions,solution cost,initial collisions,initial solution cost," <<
                 "sum of distances,iterations,group size," <<
                 "runtime of initial solution,area under curve," <<
                 "LL expanded nodes,LL generated,LL reopened,LL runs," <<
                 "preprocessing runtime,solver name,instance name,success,selected_neighbor,neighbor_size" << endl;
        addHeads.close();
    }
    uint64_t num_LL_expanded = 0, num_LL_generated = 0, num_LL_reopened = 0, num_LL_runs = 0;
    for (auto & agent : agents)
    {
        agent.path_planner->reset();
        num_LL_expanded += agent.path_planner->accumulated_num_expanded;
        num_LL_generated += agent.path_planner->accumulated_num_generated;
        num_LL_reopened += agent.path_planner->accumulated_num_reopened;
        num_LL_runs += agent.path_planner->num_runs;
    }
    double auc = 0;
    if (!iteration_stats.empty())
    {
        auto prev = iteration_stats.begin();
        auto curr = prev;
        ++curr;
        while (curr != iteration_stats.end() && curr->runtime < time_limit)
        {
            auc += prev->num_of_colliding_pairs * (curr->runtime - prev->runtime);
            prev = curr;
            ++curr;
        }
        auc += prev->num_of_colliding_pairs * (time_limit - prev->runtime);
    }

    ofstream stats(file_name, std::ios::app);
    stats << runtime << "," << iteration_stats.back().num_of_colliding_pairs << "," <<
          sum_of_costs << "," << iteration_stats.front().num_of_colliding_pairs << "," <<
          iteration_stats.front().sum_of_costs << "," << sum_of_distances << "," <<
          iteration_stats.size() << "," << average_group_size << "," <<
          iteration_stats.front().runtime << "," << auc << "," <<
          num_LL_expanded << "," << num_LL_generated << "," << num_LL_reopened << "," << num_LL_runs << "," <<
          preprocessing_time << "," << getSolverName() << "," << instance.getInstanceName() << "," << iteration_stats.back().success << "," << 0 << "," << neighbor_size << endl;
    stats.close();
}

void InitLNS::printCollisionGraph() const
{
    cout << "Collision graph: ";
    int edges = 0;
    for (size_t i = 0; i < collision_graph.size(); i++)
    {
        for (int j : collision_graph[i])
        {
            if (i < j)
            {
                cout << "(" << i << "," << j << "),";
                edges++;
            }
        }
    }
    cout << endl <<  "|V|=" << collision_graph.size() << ", |E|=" << edges << endl;
}


unordered_map<int, set<int>>& InitLNS::findConnectedComponent(const vector<set<int>>& graph, int vertex,
                                                               unordered_map<int, set<int>>& sub_graph)
{
    std::queue<int> Q;
    Q.push(vertex);
    sub_graph.emplace(vertex, graph[vertex]);
    while (!Q.empty())
    {
        auto v = Q.front(); Q.pop();
        for (const auto & u : graph[v])
        {
            auto ret = sub_graph.emplace(u, graph[u]);
            if (ret.second) // insert successfully
                Q.push(u);
        }
    }
    return sub_graph;
}

void InitLNS::printPath() const
{
    for (const auto& agent : agents)
        cout << "Agent " << agent.id << ": " << agent.path << endl;
}

void InitLNS::printResult()
{
    average_group_size = - iteration_stats.front().num_of_agents;
    for (const auto& data : iteration_stats)
        average_group_size += data.num_of_agents;
    if (average_group_size > 0)
        average_group_size /= (double)(iteration_stats.size() - 1);
    assert(!iteration_stats.empty());
    cout << "\t" << getSolverName() << ": "
         << "runtime = " << runtime << ", "
         << "iterations = " << iteration_stats.size() << ", "
         << "colliding pairs = " << num_of_colliding_pairs << ", "
         << "initial colliding pairs = " << iteration_stats.front().num_of_colliding_pairs << ", "
         << "solution cost = " << sum_of_costs << ", "
         << "initial solution cost = " << iteration_stats.front().sum_of_costs << ", "
         << "failed iterations = " << num_of_failures << endl;
}

void InitLNS::clear()
{
    path_table.clear();
    collision_graph.clear();
    goal_table.clear();
}


bool InitLNS::validatePathTable() const
{
    for (auto i = 0; i < agents.size(); i++)
        assert(path_table.getPath(i) == &agents[i].path);
    return true;
}

// Add helper function to check collision between two agents
bool InitLNS::hasCollision(const Agent& agent1, const Agent& agent2) const
{
    const Path& path1 = agent1.path;
    const Path& path2 = agent2.path;
    
    double radius1 = agent1.path_planner->radius;
    double radius2 = agent2.path_planner->radius;
    double safety_distance = radius1 + radius2 + 1.0; // Add 1-meter safety gap
    if (path1.empty() || path2.empty()) return false;   // [fix] not planned
    const std::pair<int, int> ho1 = ConstraintTable::handoverWindow(path1, agent1.path_planner->start_location,
                                                                    agent1.path_planner->goal_location);
    const std::pair<int, int> ho2 = ConstraintTable::handoverWindow(path2, agent2.path_planner->start_location,
                                                                    agent2.path_planner->goal_location);
    
    int max_time = max(path1.size(), path2.size());
    
    for (int t = 0; t < max_time; t++)
    {
        // Get positions at time t
        size_t loc1 = (t < path1.size()) ? path1[t].location : path1.back().location;
        size_t loc2 = (t < path2.size()) ? path2[t].location : path2.back().location;
        if (notInFlight(path1, t, loc1, ho1) || notInFlight(path2, t, loc2, ho2))
            continue;   // [fix] take-off, landing, handover
        
        // Calculate 3D distance using coordinates
        int x1 = instance.getColCoordinate(loc1);
        int y1 = instance.getRowCoordinate(loc1);
        int z1 = instance.getDepthCoordinate(loc1);
        
        int x2 = instance.getColCoordinate(loc2);
        int y2 = instance.getRowCoordinate(loc2);
        int z2 = instance.getDepthCoordinate(loc2);
        
        double distance = sqrt(pow(x1 - x2, 2) + pow(y1 - y2, 2) + pow(z1 - z2, 2));
        
        if (distance < safety_distance)
        {
            return true;
        }
    }
    
    return false;
}

bool InitLNS::verifyAgentNFZCompliance(const Agent& agent) const
{
    const auto& path = agent.path;
    size_t agent_start_location = agent.path_planner->start_location;
    size_t agent_goal_location = agent.path_planner->goal_location;
    
    for (int t = 0; t < path.size(); t++) {
        size_t location = path[t].location;
        int timestep = t + agent.path_planner->start_time;
        
        // Check against all NFZ constraints
        for (const auto& nfz : instance.getNFZConstraints()) {
            if (static_cast<size_t>(std::get<0>(nfz)) == location && 
                timestep >= std::get<1>(nfz) && 
                timestep < std::get<2>(nfz)) {
                
                // Allow agents to be at their start or goal locations even if in NFZ
                bool is_start_or_goal = (location == agent_start_location || location == agent_goal_location);
                if (!is_start_or_goal) {
                    return false; // NFZ violation found
                }
            }
        }
    }
    return true; // No violations
}

// Calculate speed-aware cost for all agents
int InitLNS::calculateSpeedAwareCost() const {
    int total_cost = 0;
    for (const auto& agent : agents) {
        double agent_speed = agent.path_planner->speed;
        int path_length = agent.path.size() - 1; // Number of moves
        // Cost is time = distance / speed, where distance is proportional to path length
        total_cost += static_cast<int>(ceil(path_length / agent_speed));
    }
    return total_cost;
}

// Calculate step-based distances for round-trip mode
int InitLNS::calculateStepBasedDistances() const {
    int total_distance = 0;
    for (const auto& agent : agents) {
        double agent_speed = agent.path_planner->speed;
        double distance = agent.path_planner->my_heuristic[agent.path_planner->start_location];
        
        // For round-trip mode, double the distance (outbound + return) and add delivery wait time
        if (enable_round_trip) {
            distance *= 2.0;
            // Calculate travel time and add delivery wait time directly
            int travel_time = static_cast<int>(ceil(distance / agent_speed));
            total_distance += travel_time + static_cast<int>(delivery_wait_time);
        } else {
            total_distance += static_cast<int>(ceil(distance / agent_speed));
        }
    }
    return total_distance;
}