#include "LNS.h"
#include <queue>
#include <fstream>
#include <sstream>
#include <iostream>
#include <numeric>
#include <cmath>
#include <random>
#include <set>
#include <unordered_map>
#include <vector>
#include <tuple>
#include <algorithm>
#include <cassert>



LNS::LNS(const Instance& instance, double time_limit, const string & init_algo_name, const string & replan_algo_name,
         const string & destroy_name, int neighbor_size, int num_of_iterations, bool use_init_lns,
         const string & init_destroy_name, bool use_sipp, int screen, PIBTPPS_option pipp_option, const string & bandit_algorithm_name, int neighborhoodSizes,double alphaUCB, double initialEpsilon, double lambdaDecay, double decayWindow,
         bool enable_round_trip, double delivery_wait_time, bool enable_pruning) :
         BasicLNS(instance, time_limit, neighbor_size, screen, bandit_algorithm_name, neighborhoodSizes, alphaUCB, initialEpsilon, lambdaDecay, decayWindow,DESTROY_COUNT),
         init_algo_name(init_algo_name),  replan_algo_name(replan_algo_name), num_of_iterations(num_of_iterations),
         use_init_lns(use_init_lns),init_destroy_name(init_destroy_name),
         path_table(instance.map_size, instance.num_of_cols), 
         pipp_option(pipp_option), enable_round_trip(enable_round_trip), delivery_wait_time(delivery_wait_time), enable_pruning(enable_pruning)
{
    start_time = Time::now();
    replan_time_limit = time_limit / 100;
    // Set initial_decayWindow if not already set
    if (!initial_decayWindow_set) {
        initial_decayWindow = decayWindow;
        initial_decayWindow_set = true;
    }
    
    // Initialize the static member here
    ConstraintTable::global_safety_distance = 1.0;

    
    
    if (destroy_name == "Random")
        destroy_strategy = RANDOMAGENTS;
    else if (destroy_name == "RandomWalk")
        destroy_strategy = RANDOMWALK;
    else if (destroy_name == "Hotspots")
        destroy_strategy = HOTSPOTS;
    else if (destroy_name == "Intersection")
        destroy_strategy = INTERSECTION;
    else if (destroy_name == "Adaptive")
    {
        destroy_strategy = RANDOMAGENTS;
        ALNS = true;
    }
    else
    {
        cerr << "Destroy heuristic " << destroy_name << " does not exist!" << endl;
        exit(-1);
    }
    int N = instance.getDefaultNumberOfAgents();
    cout << "number of agents = " << N << " agents" << endl;
    agents.reserve(N);
    for (int i = 0; i < N; i++) {
        agents.emplace_back(instance, i, use_sipp);
    }

    preprocessing_time = ((fsec)(Time::now() - start_time)).count();
    if (screen >= 2)
        cout << "Pre-processing time = " << preprocessing_time << " seconds." << endl;
        
}

LNS::~LNS()
{
    delete init_lns;
}

bool LNS::run()
{

    // only for statistic analysis, and thus is not included in runtime
    sum_of_distances = 0;
    
    for (const auto & agent : agents)
    {   
        // Don't compute heuristics here - will be done when findPath is called
        double agent_speed = agent.path_planner->speed;
        
        // Calculate simple Manhattan distance as estimate
        int start_x = instance.getColCoordinate(agent.path_planner->start_location);
        int start_y = instance.getRowCoordinate(agent.path_planner->start_location);
        int start_z = instance.getDepthCoordinate(agent.path_planner->start_location);
        
        int goal_x = instance.getColCoordinate(agent.path_planner->goal_location);
        int goal_y = instance.getRowCoordinate(agent.path_planner->goal_location);
        int goal_z = instance.getDepthCoordinate(agent.path_planner->goal_location);
        
        double distance = abs(goal_x - start_x) + abs(goal_y - start_y) + abs(goal_z - start_z);
        
        // For round-trip mode, double the distance (outbound + return) and add delivery wait time
        if (enable_round_trip) {
            distance *= 2.0;
            // Calculate travel time and add delivery wait time directly
            int travel_time = static_cast<int>(ceil(distance / agent_speed));
            sum_of_distances += travel_time + static_cast<int>(delivery_wait_time);
        } else {
            sum_of_distances += static_cast<int>(ceil(distance / agent_speed));
        }
    }
    
    //cout << "sum_of_distances = " << sum_of_distances << endl;


    initial_solution_runtime = 0;
    start_time = Time::now();
    bool succ = false;
    
    if (use_init_lns) {
        // Go directly to InitLNS - skip regular getInitialSolution()
        succ = false; // Force InitLNS path
    } else {
        // Use regular prioritized planning first
        succ = getInitialSolution();
    }
    
    initial_solution_runtime = ((fsec)(Time::now() - start_time)).count();
    if (!succ && initial_solution_runtime < time_limit)
    {
        if (use_init_lns)
        {
            init_lns = new InitLNS(instance, agents, time_limit - initial_solution_runtime,
                    replan_algo_name,init_destroy_name, neighbor_size, screen, bandit_algorithm_name, numberOfNeighborhoodSizeCandidates,
                    enable_round_trip, delivery_wait_time, enable_pruning);
            succ = init_lns->run();
            if (succ) // accept new paths
            {
                path_table.reset();
                for (const auto & agent : agents)
                {
                    path_table.insertPath(agent.id, agent.path);
                }
                init_lns->clear();
                // Calculate speed-aware initial cost
                initial_sum_of_costs = calculateSpeedAwareCost();
                sum_of_costs = initial_sum_of_costs;
            }
            initial_solution_runtime = ((fsec)(Time::now() - start_time)).count();
        }
        else // use random restart
        {
            while (!succ && initial_solution_runtime < time_limit)
            {
                succ = getInitialSolution();
                initial_solution_runtime = ((fsec)(Time::now() - start_time)).count();
                restart_times++;
            }
        }
    }

    // Calculate initial cost with speed awareness for all cases
    if (succ) {
        initial_sum_of_costs = calculateSpeedAwareCost();
        sum_of_costs = initial_sum_of_costs;
        // neighbor.success_rate should already be set by runPP() if it was used
    }

    int searchSuccess = succ? 1 : 0;
    iteration_stats.emplace_back(neighbor.agents.size(),
                                 initial_sum_of_costs, initial_solution_runtime, init_algo_name, 0, 0, neighbor.success_rate);
    runtime = initial_solution_runtime;
    if (succ)
    {
        if (screen >= 1)
            cout << "Initial solution cost = " << initial_sum_of_costs << ", "
                 << "runtime = " << initial_solution_runtime << endl;
        return true;
    }
    else
    {
        neighbor.success_rate = 0.0; // Failed to find initial solution
        cout << "Failed to find an initial solution in "
             << runtime << " seconds after  " << restart_times << " restarts" << endl;
        return false; // terminate because no initial solution is found
    }

    while (runtime < time_limit && iteration_stats.size() <= num_of_iterations)
    {
        runtime =((fsec)(Time::now() - start_time)).count();
        if(screen >= 1)
            validateSolution();
        if (ALNS)
        {
            chooseDestroyHeuristicbyALNS();
        }

        switch (destroy_strategy)
        {
            case RANDOMWALK:
                succ = generateNeighborBySynchroizedRandomWalk();
                break;
            case HOTSPOTS:
                succ = generateNeighborByHotspots();
                break;
            case INTERSECTION:
                succ = generateNeighborByIntersection();
                break;
            case RANDOMAGENTS:
                { // Add scope for local variables
                    std::map<double, std::vector<int>> agents_by_start_time;
                    // 1. Group agents by start time
                    for (int i = 0; i < agents.size(); ++i) {
                        agents_by_start_time[agents[i].path_planner->start_time].push_back(i);
                    }

                    // 2. Filter for groups with multiple agents
                    std::vector<std::vector<int>> valid_groups;
                    for (const auto& pair : agents_by_start_time) {
                        if (pair.second.size() > 1) { // Only consider groups with 2 or more agents
                            valid_groups.push_back(pair.second);
                        }
                    }

                    // 3. Select a group or fallback
                    if (!valid_groups.empty()) {
                        // Randomly select a group with shared start times
                        int group_index = rand() % valid_groups.size();
                        std::vector<int>& chosen_group = valid_groups[group_index];

                        // Select exactly neighbor_size agents randomly from this group, or all if group is smaller
                        if (chosen_group.size() <= neighbor_size) {
                            neighbor.agents = chosen_group; // Take the whole group
                        } else {
                            // Group is larger than neighbor_size, sample randomly
                            neighbor.agents = chosen_group; // Copy the group first
                            std::random_shuffle(neighbor.agents.begin(), neighbor.agents.end()); // Shuffle it
                            neighbor.agents.resize(neighbor_size); // Take the first N
                        }

                        if (screen >= 2)
                            cout << "Selected " << neighbor.agents.size() << " random neighbors from group with start time: "
                                 << agents[neighbor.agents[0]].path_planner->start_time << endl;
                        succ = true;
                    } else {
                        // Fallback: Original random selection
                        if (screen >= 1)
                            cout << "No groups found with shared start time (>1 agent). Using fallback random selection." << endl;
                        neighbor.agents.resize(agents.size());
                        for (int i = 0; i < (int)agents.size(); i++)
                            neighbor.agents[i] = i;
                        if (neighbor.agents.empty()) {
                             succ = false; // Cannot select if no agents exist
                        } else if (neighbor.agents.size() > neighbor_size) {
                            std::random_shuffle(neighbor.agents.begin(), neighbor.agents.end());
                            neighbor.agents.resize(neighbor_size);
                            succ = true;
                        } else {
                             // Keep all agents if total <= neighbor_size
                            succ = true;
                        }
                    }
                    // Ensure neighborhood is not empty if succ is true
                    if (succ && neighbor.agents.empty()) {
                        succ = false;
                    }
                     if(succ) assert(neighbor.agents.size() > 0);
                } // End scope
                break;
            default:
                cerr << "Unknown destroy heuristic" << endl;
                exit(-1);
        }
        searchSuccess = succ? 1 : 0;
        if(!succ)
            continue;

        // store the neighbor information
        neighbor.old_paths.resize(neighbor.agents.size());
        neighbor.old_sum_of_costs = 0;
        for (int i = 0; i < (int)neighbor.agents.size(); i++)
        {
            if (replan_algo_name == "PP")
                neighbor.old_paths[i] = agents[neighbor.agents[i]].path;
            path_table.deletePath(neighbor.agents[i], agents[neighbor.agents[i]].path);
            
            // Calculate speed-aware old cost
            double agent_speed = agents[neighbor.agents[i]].path_planner->speed;
            int path_length = agents[neighbor.agents[i]].path.size() - 1;
            neighbor.old_sum_of_costs += static_cast<int>(ceil(path_length / agent_speed));
        }

        
        // Determine which replanning algorithm to use
        if (replan_algo_name == "PP") 
            succ = runPP();
        else if (replan_algo_name == "PIBT")
            succ = runPIBT();
        else if (replan_algo_name == "PPS")
            succ = runPPS();
        else if (replan_algo_name == "winPIBT")
            succ = runWinPIBT();
        else {
            cerr << "Error: Unknown or unimplemented replanning strategy '" << replan_algo_name << "'" << endl;
            exit(-1);
        }

        if (ALNS) // update destroy heuristics
        {
            const bool condition = neighbor.old_sum_of_costs > neighbor.sum_of_costs;
            double value = (neighbor.old_sum_of_costs - neighbor.sum_of_costs);//
            if(neighbor.agents.size())
            {
                value /= neighbor.agents.size();
            }
            updateDestroyAndNeighborhoodWeights(value, condition);
        }
        runtime = ((fsec)(Time::now() - start_time)).count();
        sum_of_costs += neighbor.sum_of_costs - neighbor.old_sum_of_costs;
        if (screen >= 1)
            cout << "Iteration " << iteration_stats.size() << ", "
                 << "group size = " << neighbor.agents.size() << ", "
                 << "solution cost = " << sum_of_costs << ", "
                 << "remaining time = " << time_limit - runtime << endl;
        iteration_stats.emplace_back(neighbor.agents.size(), sum_of_costs, runtime, replan_algo_name, 0, 0, neighbor.success_rate);

        // Update sum_of_costs after each successful iteration
        if (neighbor.sum_of_costs < neighbor.old_sum_of_costs) // if improved
        {
            // Update the global cost to be speed-aware
            sum_of_costs = calculateSpeedAwareCost();
        }
    }


    average_group_size = - iteration_stats.front().num_of_agents;
    for (const auto& data : iteration_stats)
        average_group_size += data.num_of_agents;
    if (average_group_size > 0)
        average_group_size /= (double)(iteration_stats.size() - 1);

    cout << getSolverName() << ": "
         << "runtime = " << runtime << ", "
         << "iterations = " << iteration_stats.size() << ", "
         << "solution cost = " << sum_of_costs << ", "
         << "initial solution cost = " << initial_sum_of_costs << ", "
         << "failed iterations = " << num_of_failures << endl;
    
    // Verify final solution
    verifyNFZCompliance();
    
    // Final cost calculation
    sum_of_costs = calculateSpeedAwareCost();
    
    return true;
}


bool LNS::getInitialSolution()
{

    
    neighbor.agents.resize(agents.size());
    for (int i = 0; i < (int)agents.size(); i++)
        neighbor.agents[i] = i;
    neighbor.old_sum_of_costs = MAX_COST;
    neighbor.sum_of_costs = 0;
    bool succ = false;

    if (init_algo_name == "PP")
        succ = runPP();
    else if (init_algo_name == "PIBT")
        succ = runPIBT();
    else if (init_algo_name == "PPS")
        succ = runPPS();
    else if (init_algo_name == "winPIBT")
        succ = runWinPIBT();
    else
    {
        cerr <<  "Initial MAPF solver " << init_algo_name << " does not exist!" << endl;
        exit(-1);
    }
    if (succ)
    {
        initial_sum_of_costs = neighbor.sum_of_costs;
        sum_of_costs = neighbor.sum_of_costs;
        // neighbor.success_rate should already be set by runPP() if it was used
        return true;
    }
    else
    {
        neighbor.success_rate = 0.0; // Failed to find initial solution
        return false;
    }

}


bool LNS::runPP()
{
    auto agents_to_plan = neighbor.agents;
    //std::random_shuffle(agents_to_plan.begin(), agents_to_plan.end()); // Keep this commented
    
    // *** Sort the selected agents by their start times ***
    std::sort(agents_to_plan.begin(), agents_to_plan.end(), 
              [this](int a, int b) { // Lambda function for comparison
                  return agents[a].path_planner->start_time < agents[b].path_planner->start_time; 
              });

    
    // *** Randomize order for agents with the same start time ***
    if (agents_to_plan.size() > 1) {
        // Create a properly seeded random engine
        std::random_device rd;  
        std::mt19937 rng(rd()); 
        
        size_t block_start = 0;
        for (size_t i = 1; i <= agents_to_plan.size(); ++i) {
            // Check if we are at the end or if the next agent has a different start time
            if (i == agents_to_plan.size() || 
                agents[agents_to_plan[i]].path_planner->start_time != agents[agents_to_plan[block_start]].path_planner->start_time)
            {
                // If the block has more than one agent, shuffle it
                if (i - block_start > 1) {
                    std::shuffle(agents_to_plan.begin() + block_start, agents_to_plan.begin() + i, rng);
                }
                // Start a new block
                block_start = i;
            }
        }
    }
    // *************************************************
    
    int remaining_agents = (int)agents_to_plan.size();
    int total_agents_to_plan = remaining_agents; // Store original count for success rate calculation
    auto p = agents_to_plan.begin();
    neighbor.sum_of_costs = 0;
    runtime = ((fsec)(Time::now() - start_time)).count();
    double T = time_limit - runtime; // time limit
    if (!iteration_stats.empty()) // replan
        T = min(T, replan_time_limit);
    auto time = Time::now();
    
    // Create a constraint table 
    ConstraintTable constraint_table(instance.num_of_cols, instance.map_size, instance.num_of_depth, &path_table);
    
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
    // **************************************************
    
    // *** ADD NFZ CONSTRAINTS from Instance to ConstraintTable ***
    for (const auto& nfz_constraint : instance.getNFZConstraints()) { 
        constraint_table.insert2CT(std::get<0>(nfz_constraint), // location
                                  std::get<1>(nfz_constraint), // t_start
                                  std::get<2>(nfz_constraint)); // t_end
    } 
    // **********************************************************
    
    // Track successfully planned agents
    int successfully_planned_count = 0;
    
    while (p != agents_to_plan.end() && ((fsec)(Time::now() - time)).count() < T)
    {
        int id = *p;

        
        if (screen >= 2)
            cout << "Remaining agents = " << remaining_agents <<
                 ", remaining time = " << T - ((fsec)(Time::now() - time)).count() << " seconds. " << endl
                 << "Agent " << agents[id].id << " start time = " << agents[id].path_planner->start_time << endl;
        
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
            sipp_solver->soft_collision = false; // Use hard collision avoidance for PP mode
            if (screen >= 3) {
                cout << "  Set pruning mode for agent " << id << ": " 
                     << (enable_pruning ? "enabled" : "disabled") << endl;
            }
        }
        
        agents[id].path = agents[id].path_planner->findPath(constraint_table);
        

        int path_collisions = agents[id].path_planner->num_collisions; 

        
        // If no path found, skip this agent and continue with others
        if (agents[id].path.empty()) {
            if (screen >= 2) {
                cout << "  Failed to find path for agent " << id << endl;
            }
            remaining_agents--;
            ++p;
            continue;
        }
        
        neighbor.sum_of_costs += (int)agents[id].path.size() - 1;
        
        // Only check cost improvement during LNS iterations, not initial solution
        if (!neighbor.old_paths.empty() && neighbor.sum_of_costs >= neighbor.old_sum_of_costs)
            break;
        
        remaining_agents--;
        successfully_planned_count++;
        path_table.insertPath(agents[id].id, agents[id].path);
        
        // CRITICAL: Invalidate agent position cache after updating PathTable
        // This ensures that collision detection sees the newly added agent
        constraint_table.clearAgentPositionCache();
        
        ++p;
        
        if (screen >= 2) {
            cout << "  Successfully planned agent " << id << " (path length: " << agents[id].path.size() << ")" << endl;
        }
    }
    
    // Calculate success rate for display and statistics
    double success_rate = (total_agents_to_plan > 0) ? (double)successfully_planned_count / total_agents_to_plan : 0.0;
    
    if (screen >= 1) {
        cout << "Planning result: " << successfully_planned_count << "/" << total_agents_to_plan 
             << " agents planned successfully (success rate: " << (success_rate * 100.0) << "%)" << endl;
    }
    
    // Store success rate for statistics (will be used in iteration_stats)
    neighbor.success_rate = success_rate;
    
    // Always accept partial solutions if at least one agent was planned
    if (successfully_planned_count > 0)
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
            path_table.deletePath(agents[a].id, agents[a].path);
            ++p2;
        }
        if (!neighbor.old_paths.empty())
        {
            p2 = neighbor.agents.begin();
            for (int i = 0; i < (int)neighbor.agents.size(); i++)
            {
                int a = *p2;
                agents[a].path = neighbor.old_paths[i];
                path_table.insertPath(agents[a].id, agents[a].path);
                ++p2;
            }
            neighbor.sum_of_costs = neighbor.old_sum_of_costs;
        }
        return false;
    }
}
bool LNS::runPPS(){
    auto shuffled_agents = neighbor.agents;
    std::random_shuffle(shuffled_agents.begin(), shuffled_agents.end());

    MAPF P = preparePIBTProblem(shuffled_agents);
    P.setTimestepLimit(pipp_option.timestepLimit);

    // seed for solver
    auto* MT_S = new std::mt19937(0);
    PPS solver(&P,MT_S);
    solver.setTimeLimit(time_limit);
    bool result = solver.solve();
    if (result) {
        updatePIBTResult(P.getA(),shuffled_agents);
        neighbor.success_rate = 1.0; // All agents planned successfully
    } else {
        neighbor.success_rate = 0.0; // No agents planned
    }
    return result;
}
bool LNS::runPIBT(){
    auto shuffled_agents = neighbor.agents;
     std::random_shuffle(shuffled_agents.begin(), shuffled_agents.end());

    MAPF P = preparePIBTProblem(shuffled_agents);

    // seed for solver
    auto MT_S = new std::mt19937(0);
    PIBT solver(&P,MT_S);
    solver.setTimeLimit(time_limit);
    bool result = solver.solve();
    if (result) {
        updatePIBTResult(P.getA(),shuffled_agents);
        neighbor.success_rate = 1.0; // All agents planned successfully
    } else {
        neighbor.success_rate = 0.0; // No agents planned
    }
    return result;
}
bool LNS::runWinPIBT(){
    auto shuffled_agents = neighbor.agents;
    std::random_shuffle(shuffled_agents.begin(), shuffled_agents.end());

    MAPF P = preparePIBTProblem(shuffled_agents);
    P.setTimestepLimit(pipp_option.timestepLimit);

    // seed for solver
    auto* MT_S = new std::mt19937(0);
    winPIBT solver(&P,pipp_option.windowSize,pipp_option.winPIBTSoft,MT_S);
    solver.setTimeLimit(time_limit);
    bool result = solver.solve();
    if (result) {
        updatePIBTResult(P.getA(),shuffled_agents);
        neighbor.success_rate = 1.0; // All agents planned successfully
    } else {
        neighbor.success_rate = 0.0; // No agents planned
    }
    return result;
}

MAPF LNS::preparePIBTProblem(vector<int>& shuffled_agents){

    // seed for problem and graph
    auto MT_PG = new std::mt19937(0);
    Graph* G = new SimpleGrid3D(instance.getMapFile());

    std::vector<Task*> T;
    PIBT_Agents A;

    for (int i : shuffled_agents){
        assert(G->existNode(agents[i].path_planner->start_location));
        assert(G->existNode(agents[i].path_planner->goal_location));
        auto a = new PIBT_Agent(G->getNode( agents[i].path_planner->start_location));
        A.push_back(a);
        Task* tau = new Task(G->getNode( agents[i].path_planner->goal_location));


        T.push_back(tau);
        if(screen>=5){
            cout<<"Agent "<<i<<" start: " <<a->getNode()->getPos()<<" goal: "<<tau->getG().front()->getPos()<<endl;
        }
    }

    return MAPF(G, A, T, MT_PG);

}

void LNS::updatePIBTResult(const PIBT_Agents& A, vector<int>& shuffled_agents)
{
    int soc = 0;
    for (int i=0; i<A.size();i++){
        int a_id = shuffled_agents[i];

        agents[a_id].path.resize(A[i]->getHist().size());
        int last_goal_visit = 0;
        if(screen>=2)
            std::cout<<A[i]->logStr()<<std::endl;
        for (int n_index = 0; n_index < A[i]->getHist().size(); n_index++){
            auto n = A[i]->getHist()[n_index];
            agents[a_id].path[n_index] = PathEntry(n->v->getId());

            //record the last time agent reach the goal from a non-goal vertex.
            if(agents[a_id].path_planner->goal_location == n->v->getId()
                && n_index - 1>=0
                && agents[a_id].path_planner->goal_location !=  agents[a_id].path[n_index - 1].location)
                last_goal_visit = n_index;

        }
        //resize to last goal visit time
        agents[a_id].path.resize(last_goal_visit + 1);
        if(screen>=2)
            std::cout<<" Length: "<< agents[a_id].path.size() <<std::endl;
        if(screen>=5){
            cout <<"Agent "<<a_id<<":";
            for (auto loc : agents[a_id].path){
                cout <<loc.location<<",";
            }
            cout<<endl;
        }
        path_table.insertPath(agents[a_id].id, agents[a_id].path);
        soc += (int)agents[a_id].path.size()-1;
    }

    // Calculate speed-aware cost for the neighborhood
    int soc_speed_aware = 0;
    for (int a_id : neighbor.agents) {
        double agent_speed = agents[a_id].path_planner->speed;
        int path_length = agents[a_id].path.size() - 1;
        soc_speed_aware += static_cast<int>(ceil(path_length / agent_speed));
    }
    neighbor.sum_of_costs = soc_speed_aware;
}

void LNS::chooseDestroyHeuristicbyALNS()
{
    sampleDestroyHeuristicAndNeighborhoodSize();
    switch (selected_neighbor)
    {
        case 0 : destroy_strategy = INTERSECTION; break;
        case 1 : destroy_strategy = HOTSPOTS; break;
        case 2 : destroy_strategy = RANDOMAGENTS; break;
        default : cerr << "ERROR" << endl; exit(-1);
    }
    
}

bool LNS::generateNeighborByIntersection()
{
    if (intersections.empty())
    {
        for (int i = 0; i < instance.map_size; i++)
        {
            if (!instance.isObstacle(i) && instance.getDegree(i) > 2)
                intersections.push_back(i);
        }
    }

    set<int> neighbors_set;
    auto pt = intersections.begin();
    std::advance(pt, rand() % intersections.size());
    int location = *pt;
    path_table.get_agents(neighbors_set, neighbor_size, location);
    if (neighbors_set.size() < neighbor_size)
    {
        set<int> closed;
        closed.insert(location);
        std::queue<int> open;
        open.push(location);
        while (!open.empty() && (int) neighbors_set.size() < neighbor_size)
        {
            int curr = open.front();
            open.pop();
            for (auto next : instance.getNeighbors(curr))
            {
                if (closed.count(next) > 0)
                    continue;
                open.push(next);
                closed.insert(next);
                if (instance.getDegree(next) >= 3)
                {
                    path_table.get_agents(neighbors_set, neighbor_size, next);
                    if ((int) neighbors_set.size() == neighbor_size)
                        break;
                }
            }
        }
    }
    neighbor.agents.assign(neighbors_set.begin(), neighbors_set.end());
    if (neighbor.agents.size() > neighbor_size)
    {
        std::random_shuffle(neighbor.agents.begin(), neighbor.agents.end());
        neighbor.agents.resize(neighbor_size);
    }
    if (screen >= 2)
        cout << "Generate " << neighbor.agents.size() << " neighbors by intersection " << location << endl;
    return true;
}

bool LNS::generateNeighborBySynchroizedRandomWalk()
{
    if (neighbor_size >= (int)agents.size())
    {
        cout << "neighbor size is already at maximum capacity" << endl;
        neighbor.agents.resize(agents.size());
        for (int i = 0; i < (int)agents.size(); i++)
            neighbor.agents[i] = i;
        return true;
    }

    // Start with multiple seed agents - select top k most delayed agents
    vector<pair<int, int>> delayed_agents; // (delays, agent_id)
    for (int i = 0; i < (int)agents.size(); i++)
    {
        if (tabu_list.find(i) != tabu_list.end())
            continue;
        delayed_agents.emplace_back(agents[i].getNumOfDelays(), i);
    }

    // Sort by delays in descending order
    sort(delayed_agents.begin(), delayed_agents.end(),
         [](const auto& a, const auto& b) { return a.first > b.first; });


    // Select top k agents as seeds (k = min(3, neighbor_size/2))
  
    int num_seeds = 1 + std::rand() % (neighbor_size / 2);
    set<int> neighbors_set;
    vector<int> seed_agents;

    for (int i = 0; i < num_seeds && i < (int)delayed_agents.size(); i++)
    {
        if (delayed_agents[i].first > 0) // only include if they have delays
        {
            seed_agents.push_back(delayed_agents[i].second);
            neighbors_set.insert(delayed_agents[i].second);
            tabu_list.insert(delayed_agents[i].second);
        }
    }

    if (seed_agents.empty())
    {
        tabu_list.clear();
        return false;
    }

    // Perform synchronized random walks from all seed agents
    synchronizedRandomWalk(seed_agents, neighbors_set, neighbor_size);

    // If we still need more agents, perform additional walks
    int attempts = 0;
    while (neighbors_set.size() < neighbor_size && attempts < 10)
    {
        // Select random agents from current set as new seeds
        vector<int> new_seeds;
        vector<int> current_agents(neighbors_set.begin(), neighbors_set.end());
        for (int i = 0; i < min(2, (int)current_agents.size()); i++)
        {
            int idx = rand() % current_agents.size();
            new_seeds.push_back(current_agents[idx]);
        }
        
        synchronizedRandomWalk(new_seeds, neighbors_set, neighbor_size);
        attempts++;
    }

    if (neighbors_set.size() < 2)
        return false;

    neighbor.agents.assign(neighbors_set.begin(), neighbors_set.end());
    
    if (screen >= 2)
    {
        cout << "Generate " << neighbor.agents.size() << " neighbors by synchronized random walks from "
             << seed_agents.size() << " seed agents" << endl;
    }
    
    return true;
}

void LNS::synchronizedRandomWalk(const vector<int>& seed_agents, set<int>& conflicting_agents, int target_size)
{
    vector<pair<int, int>> current_states;
    vector<int> upperbounds;
    
    // Initialize states and upperbounds
    for (int agent_id : seed_agents)
    {
        current_states.emplace_back(agents[agent_id].path[0].location, 0);
        upperbounds.push_back((int)agents[agent_id].path.size() - 1);
    }

    // Simply use number of agents as the step limit
    int max_steps = agents.size();  // Direct and simple

    // Track progress
    int steps_since_last_find = 0;
    const int MAX_STEPS_WITHOUT_IMPROVEMENT = max_steps/2; // Adjust early stopping based on num agents

    // Perform synchronized random walks
    for (int step = 0; step < max_steps && conflicting_agents.size() < target_size; step++)
    {
        int previous_size = conflicting_agents.size();

        // For each seed agent
        for (size_t i = 0; i < seed_agents.size(); i++)
        {
            int agent_id = seed_agents[i];
            int cur_loc = current_states[i].first;
            int cur_time = current_states[i].second;

            if (cur_time >= upperbounds[i])
                continue;

            // Get possible next locations
            auto next_locs = instance.getNeighbors(cur_loc);
            next_locs.push_back(cur_loc); // Include staying in place

            // Try each possible move
            while (!next_locs.empty() && conflicting_agents.size() < target_size)
            {
                int idx = rand() % next_locs.size();
                auto it = next_locs.begin();
                advance(it, idx);
                int next_loc = *it;

                // Check if this move is valid
                int next_h_val = agents[agent_id].path_planner->my_heuristic[next_loc];
                if (cur_time + 1 + next_h_val < upperbounds[i])
                {
                    // Check for conflicts with this move
                    path_table.getConflictingAgents(agent_id, conflicting_agents, 
                                                  cur_loc, next_loc, cur_time + 1);

                    // Update position
                    current_states[i].first = next_loc;
                    current_states[i].second = cur_time + 1;
                    break;
                }
                next_locs.erase(it);
            }
        }

        // Check if we found any new conflicts
        if (conflicting_agents.size() > previous_size)
        {
            steps_since_last_find = 0;
        }
        else
        {
            steps_since_last_find++;
            
            // Random jumps if stuck
            if (steps_since_last_find >= MAX_STEPS_WITHOUT_IMPROVEMENT / 2)
            {
                for (size_t i = 0; i < seed_agents.size(); i++)
                {
                    if (upperbounds[i] > 1)
                    {
                        int new_time = rand() % upperbounds[i];
                        current_states[i] = make_pair(
                            agents[seed_agents[i]].path[new_time].location, 
                            new_time
                        );
                    }
                }
            }
            
            if (steps_since_last_find >= MAX_STEPS_WITHOUT_IMPROVEMENT)
            {
                break;
            }
        }
    }
}



// Add these implementations to your existing LNS.cpp file

double LNS::calculatePathEntropy(const Agent& agent) {
    map<int, int> location_frequencies;
    double entropy = 0.0;
    
    // Count frequency of locations in the path
    for (const auto& node : agent.path) {
        location_frequencies[node.location]++;
    }
    
    // Calculate entropy using Shannon's formula
    double path_length = static_cast<double>(agent.path.size());
    for (const auto& freq_pair : location_frequencies) {
        double probability = freq_pair.second / path_length;
        entropy -= probability * log2(probability);
    }
    
    return entropy;
}

double LNS::calculateLocationEntropy(int location, int timestep) {
    map<int, int> agent_frequencies;
    double entropy = 0.0;
    
    // Count agents at this location and timestep
    for (size_t i = 0; i < agents.size(); i++) {
        if (timestep < agents[i].path.size() && 
            agents[i].path[timestep].location == location) {
            agent_frequencies[i]++;
        }
    }
    
    // Calculate entropy
    double total_agents = static_cast<double>(agent_frequencies.size());
    if (total_agents == 0) return 0.0;
    
    for (const auto& freq_pair : agent_frequencies) {
        double probability = freq_pair.second / total_agents;
        entropy -= probability * log2(probability);
    }
    
    return entropy;
}

vector<pair<int, double>> LNS::computeAgentEntropies() {
    vector<pair<int, double>> agent_entropies;
    
    for (size_t i = 0; i < agents.size(); i++) {
        if (tabu_list.find(i) != tabu_list.end()) continue;
        
        double path_entropy = calculatePathEntropy(agents[i]);
        double delay_factor = agents[i].getNumOfDelays();
        
        // Combine entropy with delay information
        double combined_score = path_entropy * (1.0 + delay_factor);
        agent_entropies.push_back(make_pair(i, combined_score));
    }
    
    // Sort by entropy score in descending order
    sort(agent_entropies.begin(), agent_entropies.end(),
         [](const auto& a, const auto& b) { return a.second > b.second; });
    
    return agent_entropies;
}

bool LNS::generateNeighborByHotspots() {
    if (neighbor_size >= (int)agents.size()) {
        neighbor.agents.resize(agents.size());
        for (int i = 0; i < (int)agents.size(); i++)
            neighbor.agents[i] = i;
        return true;
    }

    auto agent_entropies = computeAgentEntropies();
    if (agent_entropies.empty()) return false;

    set<int> selected_agents;
    vector<double> probabilities;
    double sum_exp = 0.0;
    
    // Calculate Boltzmann probabilities
    for (const auto& agent_entry : agent_entropies) {
        double exp_val = exp(agent_entry.second / temperature);
        probabilities.push_back(exp_val);
        sum_exp += exp_val;
    }
    
    // Normalize probabilities
    for (double& prob : probabilities) {
        prob /= sum_exp;
    }
    
    // Select initial agent
    double rand_val = static_cast<double>(rand()) / RAND_MAX;
    double cumulative_prob = 0.0;
    int selected_idx = 0;
    
    for (size_t i = 0; i < probabilities.size(); i++) {
        cumulative_prob += probabilities[i];
        if (rand_val <= cumulative_prob) {
            selected_idx = i;
            break;
        }
    }
    
    int initial_agent = agent_entropies[selected_idx].first;
    selected_agents.insert(initial_agent);

    // Use entropy-based random walk
    randomWalkWithEntropy(initial_agent, agents[initial_agent].path[0].location, 
                         0, selected_agents, neighbor_size, 
                         (int)agents[initial_agent].path.size() - 1);

    if (selected_agents.size() < 2)
        return false;

    neighbor.agents.assign(selected_agents.begin(), selected_agents.end());
    
    if (screen >= 2) {
        cout << "Generate " << neighbor.agents.size() 
             << " neighbors by entropy-based selection. Initial agent: " 
             << initial_agent << " (entropy: " 
             << agent_entropies[selected_idx].second << ")" << endl;
    }
    
    return true;
}

void LNS::randomWalkWithEntropy(int agent_id, int start_location, int start_timestep,
                               set<int>& conflicting_agents, int neighbor_size, 
                               int upperbound) {
    int loc = start_location;
    
    for (int t = start_timestep; t < upperbound; t++) {
        auto next_locs = instance.getNeighbors(loc);
        next_locs.push_back(loc);
        
        vector<pair<int, double>> location_scores;
        for (int next_loc : next_locs) {
            double entropy = calculateLocationEntropy(next_loc, t + 1);
            double h_val = agents[agent_id].path_planner->my_heuristic[next_loc];
            double score = entropy * (1.0 / (1.0 + h_val));
            location_scores.push_back(make_pair(next_loc, score));
        }
        
        sort(location_scores.begin(), location_scores.end(),
             [](const auto& a, const auto& b) { return a.second > b.second; });
        
        bool moved = false;
        for (const auto& loc_score : location_scores) {
            int next_loc = loc_score.first;
            int next_h_val = agents[agent_id].path_planner->my_heuristic[next_loc];
            
            if (t + 1 + next_h_val < upperbound) {
                path_table.getConflictingAgents(agent_id, conflicting_agents, 
                                              loc, next_loc, t + 1);
                loc = next_loc;
                moved = true;
                break;
            }
        }
        
        if (!moved || conflicting_agents.size() >= neighbor_size)
            break;
    }
}



int LNS::findMostDelayedAgent()
{
    int a = -1;
    int max_delays = -1;
    for (int i = 0; i < agents.size(); i++)
    {
        if (tabu_list.find(i) != tabu_list.end())
            continue;
        int delays = agents[i].getNumOfDelays();
        if (max_delays < delays)
        {
            a = i;
            max_delays = delays;
        }
    }
    if (max_delays == 0)
    {
        tabu_list.clear();
        return -1;
    }
    tabu_list.insert(a);
    if (tabu_list.size() == agents.size())
        tabu_list.clear();
    return a;
}

void LNS::validateSolution() const
{
    if (screen < 2) // Only validate if screen level is high enough
        return;

    //cout << "Validating solution..." << endl;
    int sum = 0;
    // Create a temporary constraint table for validation, populated with agent info
    ConstraintTable validation_ct(instance.num_of_cols, instance.map_size, instance.num_of_depth);
    for (const auto& agent : agents) {
        validation_ct.setAgentInfo(
            agent.id,
            agent.path_planner->start_time,
            agent.path_planner->speed,
            agent.path_planner->radius,
            ConstraintTable::global_safety_distance, // Use the global setting
            agent.path_planner->start_location,
            agent.path_planner->goal_location
        );
        sum += (int)agent.path.size() - 1;
    }
     // Set the path table pointer for the validation CT
    validation_ct.path_table_for_CT = &path_table; // Assuming path_table is up-to-date


    for (int i = 0; i < agents.size(); i++)
    {
        const auto& a1 = agents[i];
        for (int j = i + 1; j < agents.size(); j++)
        {
            const auto& a2 = agents[j];
            double start_time1 = a1.path_planner->start_time;
            double start_time2 = a2.path_planner->start_time;
            int max_path_len = max(a1.path.size(), a2.path.size());

            for (int t = 0; t < max_path_len; ++t)
            {
                // Get locations for timestep t (handle end of path)
                size_t loc1_t = (t < a1.path.size()) ? a1.path[t].location : a1.path.back().location;
                size_t loc2_t = (t < a2.path.size()) ? a2.path[t].location : a2.path.back().location;

                // Get locations for timestep t-1 (handle start of path)
                size_t loc1_prev = (t > 0 && t < a1.path.size()) ? a1.path[t-1].location : loc1_t;
                size_t loc2_prev = (t > 0 && t < a2.path.size()) ? a2.path[t-1].location : loc2_t;

                // --- RELY ON GEOMETRIC CHECK for interval [t-1, t) ---
                if (t > 0) // Geometric check applies to movement intervals
                {
                    // Convert path indices to absolute time by adding agent start times
                    double abs_time1_start = start_time1 + static_cast<double>(t - 1);
                    double abs_time1_end = start_time1 + static_cast<double>(t);
                    double abs_time2_start = start_time2 + static_cast<double>(t - 1);
                    double abs_time2_end = start_time2 + static_cast<double>(t);
                    
                    // Find the overlapping time interval
                    double interval_start = std::max(abs_time1_start, abs_time2_start);
                    double interval_end = std::min(abs_time1_end, abs_time2_end);
                    
                    // Only check collision if there's an actual time overlap
                    if (interval_start >= interval_end) {
                        continue; // No temporal overlap, skip collision check
                    }

                    // Perform the geometric check using the validation constraint table
                    // Pass the locations from the *previous* and *current* discrete steps
                    if (validation_ct.hasGeometricCollision(
                            a1.id, loc1_prev, loc1_t,
                            a2.id, loc2_prev, loc2_t,
                            interval_start, interval_end))
                    {
                        // Get coordinates for better error message
                        auto coord1_prev = instance.getCoordinate(loc1_prev);
                        auto coord1_t = instance.getCoordinate(loc1_t);
                        auto coord2_prev = instance.getCoordinate(loc2_prev);
                        auto coord2_t = instance.getCoordinate(loc2_t);

                        cerr << "Found a dynamic geometric collision between agents " << a1.id << " (start: " << start_time1 << ") and " << a2.id << " (start: " << start_time2 << ")"
                             << " during interval [" << interval_start << ", " << interval_end << ")" << endl;
                        cerr << "  Agent " << a1.id << " moves from ("
                             << get<0>(coord1_prev) << "," << get<1>(coord1_prev) << "," << get<2>(coord1_prev)
                             << ") to ("
                             << get<0>(coord1_t) << "," << get<1>(coord1_t) << "," << get<2>(coord1_t) << ")" << endl;
                        cerr << "  Agent " << a2.id << " moves from ("
                             << get<0>(coord2_prev) << "," << get<1>(coord2_prev) << "," << get<2>(coord2_prev)
                             << ") to ("
                             << get<0>(coord2_t) << "," << get<1>(coord2_t) << "," << get<2>(coord2_t) << ")" << endl;
                        exit(-1);
                    }
                }
            } // End timestep loop
        } // End inner agent loop
    } // End outer agent loop

    // For round-trip mode, validate using speed-aware cost calculation
    int expected_cost = calculateSpeedAwareCost();
    if (sum_of_costs != expected_cost)
    {
        cerr << "The computed sum of costs " << sum_of_costs <<
             " is different from the calculated speed-aware cost " << expected_cost << endl;
        if (screen >= 2) {
            cerr << "Raw path length sum: " << sum << endl;
            cerr << "Round-trip mode: " << (enable_round_trip ? "enabled" : "disabled") << endl;
            cerr << "Delivery wait time: " << delivery_wait_time << endl;
        }
        exit(-1);
    }
    // cout << "Validation successful." << endl; // Add success message
}

void LNS::writeIterStatsToFile(const string & file_name) const
{
    if (init_lns != nullptr)
    {
        init_lns->writeIterStatsToFile(file_name + "-initLNS.csv");
    }
    if (iteration_stats.size() <= 1)
        return;
    string name = file_name;
    if (use_init_lns or num_of_iterations > 0)
        name += "-LNS.csv";
    else
        name += "-" + init_algo_name + ".csv";
    std::ofstream output;
    output.open(name);
    // header
    output << "num of agents," <<
           "sum of costs," <<
           "runtime," <<
           "cost lowerbound," <<
           "sum of distances," <<
           "MAPF algorithm" << endl;

    for (const auto &data : iteration_stats)
    {
        output << data.num_of_agents << "," <<
               data.sum_of_costs << "," <<
               data.runtime << "," <<
               max(sum_of_costs_lowerbound, sum_of_distances) << "," <<
               sum_of_distances << "," <<
               data.algorithm << endl;
    }
    output.close();
}

void LNS::writeResultToFile(const string & name) const
{
    if (init_lns != nullptr)
    {
        init_lns->writeResultToFile(name + "-initLNS.csv", sum_of_distances, preprocessing_time);
    }
    
    string name_full = name;
    if (use_init_lns or num_of_iterations > 0)
        name_full += "-LNS.csv";
    else
        name_full += "-" + init_algo_name + ".csv";
    
    std::ifstream infile(name_full);
    bool exist = infile.good();
    infile.close();
    
    if (screen >= 2) {
        cout << "Writing to file: " << name_full << " (exists: " << exist << ")" << endl;
    }
    
    if (!exist)
    {
        ofstream addHeads(name_full);
        addHeads << "number of agents,runtime,solution cost,initial solution cost,lower bound,sum of distance," <<
                  "iterations," <<
                  "group size," <<
                  "runtime of initial solution,restart times,area under curve," <<
                  "LL expanded nodes,LL generated,LL reopened,LL runs," <<
                  "preprocessing runtime,solver name,instance name,success,selected_neighbor,neighbor_size," <<
                  "outbound_cost,return_cost,total_cost,round_trip_enabled,delivery_wait_time" << endl;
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
    
    // Calculate AUC using the original method with iteration stats
    double auc = 0;
    if (!iteration_stats.empty())
    {
        auto prev = iteration_stats.begin();
        auto curr = prev;
        ++curr;
        while (curr != iteration_stats.end() && curr->runtime < time_limit)
        {
            // Use sum_of_distances (step-based) for AUC calculation
            auc += (prev->sum_of_costs - sum_of_distances) * (curr->runtime - prev->runtime);
            prev = curr;
            ++curr;
        }
        auc += (prev->sum_of_costs - sum_of_distances) * (time_limit - prev->runtime);
    }
    
    // Calculate round-trip cost breakdown
    auto [outbound_cost, return_cost, total_cost] = calculateRoundTripCosts();
    
    // Always append to the file
    ofstream stats(name_full, std::ios::app);
    stats << agents.size() << "," << runtime << "," << sum_of_costs << "," << initial_sum_of_costs << "," <<
          max(sum_of_distances, sum_of_costs_lowerbound) << "," << sum_of_distances << "," <<
          iteration_stats.size() << "," << average_group_size << "," <<
          initial_solution_runtime << "," << restart_times << "," << auc << "," <<
          num_LL_expanded << "," << num_LL_generated << "," << num_LL_reopened << "," << num_LL_runs << "," <<
          preprocessing_time << ",\"" << getSolverName() << "\",\"" << instance.getInstanceName() << "\"," << iteration_stats.back().success << "," << selected_neighbor << "," << neighbor_size << "," <<
          outbound_cost << "," << return_cost << "," << total_cost << "," << enable_round_trip << "," << delivery_wait_time << endl;
    stats.close();
}

void LNS::writePathsToFile(const string & file_name) const
{
    std::ofstream output;
    output.open(file_name);

    for (const auto &agent : agents)
    {
        // Include agent ID, radius, and speed in the header
        output << "Agent " << agent.id 
               << " [Radius: " << agent.path_planner->radius
               << ", Speed: " << agent.path_planner->speed
               << ", Start Time: " << agent.path_planner->start_time
               << "]:";
        
        // Output the actual path coordinates directly from agent.path
        for (const auto &state : agent.path)
            output << "(" << instance.getColCoordinate(state.location) << "," <<
                            instance.getRowCoordinate(state.location) << "," <<
                            instance.getDepthCoordinate(state.location) << ")->";
        output << endl;
    }
    output.close();
    
    // If round-trip mode is enabled, also write separate outbound and return path files
    if (enable_round_trip) {
        writeOutboundPathsToFile(file_name);
        writeReturnPathsToFile(file_name);
    }
}

void LNS::writeOutboundPathsToFile(const string & base_file_name) const
{
    // Create outbound filename by inserting "_outbound" before the extension
    string outbound_file_name = base_file_name;
    size_t dot_pos = outbound_file_name.find_last_of(".");
    if (dot_pos != string::npos) {
        outbound_file_name.insert(dot_pos, "_outbound");
    } else {
        outbound_file_name += "_outbound";
    }
    
    std::ofstream output;
    output.open(outbound_file_name);

    for (const auto &agent : agents)
    {
        auto [outbound_path, return_path] = splitRoundTripPath(agent.path);
        
        // Include agent ID, radius, and speed in the header
        output << "Agent " << agent.id 
               << " [Radius: " << agent.path_planner->radius
               << ", Speed: " << agent.path_planner->speed
               << ", Start Time: " << agent.path_planner->start_time
               << "] OUTBOUND:";
        
        // Output the outbound path coordinates
        for (const auto &state : outbound_path)
            output << "(" << instance.getColCoordinate(state.location) << "," <<
                            instance.getRowCoordinate(state.location) << "," <<
                            instance.getDepthCoordinate(state.location) << ")->";
        output << endl;
    }
    output.close();
    
    if (screen >= 1) {
        cout << "Outbound paths written to: " << outbound_file_name << endl;
    }
}

void LNS::writeReturnPathsToFile(const string & base_file_name) const
{
    // Create return filename by inserting "_return" before the extension
    string return_file_name = base_file_name;
    size_t dot_pos = return_file_name.find_last_of(".");
    if (dot_pos != string::npos) {
        return_file_name.insert(dot_pos, "_return");
    } else {
        return_file_name += "_return";
    }
    
    std::ofstream output;
    output.open(return_file_name);

    for (const auto &agent : agents)
    {
        auto [outbound_path, return_path] = splitRoundTripPath(agent.path);
        
        // Include agent ID, radius, and speed in the header
        output << "Agent " << agent.id 
               << " [Radius: " << agent.path_planner->radius
               << ", Speed: " << agent.path_planner->speed
               << ", Start Time: " << agent.path_planner->start_time
               << "] RETURN:";
        
        // Output the return path coordinates
        for (const auto &state : return_path)
            output << "(" << instance.getColCoordinate(state.location) << "," <<
                            instance.getRowCoordinate(state.location) << "," <<
                            instance.getDepthCoordinate(state.location) << ")->";
        output << endl;
    }
    output.close();
    
    if (screen >= 1) {
        cout << "Return paths written to: " << return_file_name << endl;
    }
}

bool LNS::verifyNFZCompliance() {
    cout << "=== VERIFYING NFZ COMPLIANCE ===" << endl;
    bool violations_found = false;
    
    for (int i = 0; i < agents.size(); i++) {
        const auto& path = agents[i].path;
        size_t agent_start_location = agents[i].path_planner->start_location;
        size_t agent_goal_location = agents[i].path_planner->goal_location;
        
        for (int t = 0; t < path.size(); t++) {
            size_t location = path[t].location;
            int timestep = t + agents[i].path_planner->start_time;
            
            // Check against all NFZ constraints
            for (const auto& nfz : instance.getNFZConstraints()) {
                if (static_cast<size_t>(std::get<0>(nfz)) == location && 
                    timestep >= std::get<1>(nfz) && 
                    timestep < std::get<2>(nfz)) {
                    
                    // Allow agents to be at their start or goal locations even if in NFZ
                    bool is_start_or_goal = (location == agent_start_location || location == agent_goal_location);
                    if (!is_start_or_goal) {
                        cout << "NFZ VIOLATION: Agent " << i 
                             << " at location " << location 
                             << " at time " << timestep 
                             << " (NFZ active " << std::get<1>(nfz) 
                             << "-" << std::get<2>(nfz) << ")" << endl;
                        violations_found = true;
                    } else {
                        //cout << "NFZ EXEMPTION: Agent " << i 
                        //     << " at " << (location == agent_start_location ? "START" : "GOAL") 
                        //     << " location " << location 
                        //     << " at time " << timestep 
                        //     << " (NFZ active " << std::get<1>(nfz) 
                         //    << "-" << std::get<2>(nfz) << ") - ALLOWED" << endl;
                    }
                }
            }
        }
    }
    
    if (!violations_found) {
        cout << "✅ NO NFZ VIOLATIONS FOUND" << endl;
    }
    return !violations_found;
}

// Add a new function to calculate speed-aware cost
int LNS::calculateSpeedAwareCost() const {
    int total_cost = 0;
    for (const auto& agent : agents) {
        double agent_speed = agent.path_planner->speed;
        int path_length = agent.path.size() - 1; // Number of moves
        // Cost is time = distance / speed, where distance is proportional to path length
        total_cost += static_cast<int>(ceil(path_length / agent_speed));
    }
    return total_cost;
}





// Helper function to calculate round-trip costs (outbound, return, total)
std::tuple<int, int, int> LNS::calculateRoundTripCosts() const {
    int total_outbound_cost = 0;
    int total_return_cost = 0;
    int total_cost = 0;
    
    if (!enable_round_trip) {
        // If not round-trip mode, just return regular costs
        total_cost = calculateSpeedAwareCost();
        return std::make_tuple(total_cost, 0, total_cost);
    }
    
    for (const auto& agent : agents) {
        if (agent.path.empty()) continue;
        
        double agent_speed = agent.path_planner->speed;
        int total_path_length = agent.path.size() - 1;
        
        // For round-trip: estimate outbound and return segments
        // Outbound: start to delivery location
        // Wait: delivery_wait_time timesteps
        // Return: delivery location back to start
        
        // Estimate outbound cost (roughly half the path minus wait time)
        int wait_timesteps = static_cast<int>(delivery_wait_time);
        int travel_timesteps = total_path_length - wait_timesteps;
        int outbound_timesteps = travel_timesteps / 2;  // Approximate
        int return_timesteps = travel_timesteps - outbound_timesteps;
        
        int outbound_cost = static_cast<int>(ceil(outbound_timesteps / agent_speed));
        int return_cost = static_cast<int>(ceil(return_timesteps / agent_speed));
        
        total_outbound_cost += outbound_cost;
        total_return_cost += return_cost;
        total_cost += static_cast<int>(ceil(total_path_length / agent_speed));
    }
    
    return std::make_tuple(total_outbound_cost, total_return_cost, total_cost);
}

// Helper function to split round-trip path into outbound and return segments
std::pair<Path, Path> LNS::splitRoundTripPath(const Path& full_path) const {
    Path outbound_path;
    Path return_path;
    
    if (!enable_round_trip || full_path.empty()) {
        // If not round-trip mode, return full path as outbound and empty return
        return std::make_pair(full_path, return_path);
    }
    
    int wait_timesteps = static_cast<int>(delivery_wait_time);
    int total_timesteps = full_path.size();
    
    if (total_timesteps <= wait_timesteps) {
        // Path is too short to be a proper round-trip
        return std::make_pair(full_path, return_path);
    }
    
    // Find the delivery location (where agent stays for wait_timesteps)
    // Look for a sequence of identical locations
    int delivery_start = -1;
    int delivery_end = -1;
    
    for (int t = 0; t < total_timesteps - wait_timesteps; t++) {
        bool is_waiting = true;
        int current_location = full_path[t].location;
        
        // Check if agent stays at same location for wait_timesteps
        for (int w = 0; w < wait_timesteps && (t + w) < total_timesteps; w++) {
            if (full_path[t + w].location != current_location) {
                is_waiting = false;
                break;
            }
        }
        
        if (is_waiting) {
            delivery_start = t;
            delivery_end = t + wait_timesteps - 1;
            break;
        }
    }
    
    if (delivery_start == -1) {
        // Couldn't find clear delivery waiting period, split roughly in half
        int split_point = (total_timesteps - wait_timesteps) / 2;
        
        // Outbound path: from start to split point
        for (int t = 0; t <= split_point; t++) {
            outbound_path.push_back(full_path[t]);
        }
        
        // Return path: from split point + wait time to end
        for (int t = split_point + wait_timesteps; t < total_timesteps; t++) {
            return_path.push_back(full_path[t]);
        }
    } else {
        // Clear delivery period found
        // Outbound path: from start to delivery start
        for (int t = 0; t <= delivery_start; t++) {
            outbound_path.push_back(full_path[t]);
        }
        
        // Return path: from delivery end to final destination
        for (int t = delivery_end; t < total_timesteps; t++) {
            return_path.push_back(full_path[t]);
        }
    }
    
    return std::make_pair(outbound_path, return_path);
}

string LNS::getSolverName() const {
    string base_name = "LNS(" + init_algo_name + ";" + replan_algo_name + ")";
    
    if (enable_round_trip) {
        base_name += "_RoundTrip(wait=" + std::to_string(static_cast<int>(delivery_wait_time)) + ")";
    }
    
    return base_name;
}

