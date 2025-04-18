#include "LNS.h"
#include <queue>
#include <fstream>
#include <sstream>
#include <iostream>



LNS::LNS(const Instance& instance, double time_limit, const string & init_algo_name, const string & replan_algo_name,
         const string & destroy_name, int neighbor_size, int num_of_iterations, bool use_init_lns,
         const string & init_destroy_name, bool use_sipp, int screen, PIBTPPS_option pipp_option, const string & bandit_algorithm_name, int neighborhoodSizes,double alphaUCB, double initialEpsilon, double lambdaDecay, double decayWindow) :
         BasicLNS(instance, time_limit, neighbor_size, screen, bandit_algorithm_name, neighborhoodSizes, alphaUCB, initialEpsilon, lambdaDecay, decayWindow,DESTROY_COUNT),
         init_algo_name(init_algo_name),  replan_algo_name(replan_algo_name), num_of_iterations(num_of_iterations),
         use_init_lns(use_init_lns),init_destroy_name(init_destroy_name),
         path_table(instance.map_size), pipp_option(pipp_option)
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

    
    
    if (destroy_name == "Adaptive")
    {
        ALNS = true;
        heuristicBanditStats.destroy_weights.assign(DESTROY_COUNT, 1);
        heuristicBanditStats.destroy_weights_squared.assign(DESTROY_COUNT, 1);
        heuristicBanditStats.destroy_counts.assign(DESTROY_COUNT, 0);
        decay_factor = 0;
        reaction_factor = 0;
        if(numberOfNeighborhoodSizeCandidates > 0)
        {
            for(int index = 0; index < DESTROY_COUNT; index++)
            {
                neighborhoodBanditStats.push_back(new BanditStats());
                neighborhoodBanditStats[index]->destroy_weights.assign(numberOfNeighborhoodSizeCandidates, 1);
                neighborhoodBanditStats[index]->destroy_weights_squared.assign(numberOfNeighborhoodSizeCandidates, 1);
                neighborhoodBanditStats[index]->destroy_counts.assign(numberOfNeighborhoodSizeCandidates, 0);
            }
        }
    }
    else if (destroy_name == "RandomWalk")
        destroy_strategy = RANDOMWALK;
    else if (destroy_name == "Intersection")
        destroy_strategy = INTERSECTION;
    else if (destroy_name == "Random")
        destroy_strategy = RANDOMAGENTS;
    else
    {
        cerr << "Destroy heuristic " << destroy_name << " does not exists. " << endl;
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

bool LNS::run()
{
    // Sort agents by start time before planning
    //sortAgentsByStartTime();

    // only for statistic analysis, and thus is not included in runtime
    sum_of_distances = 0;
    for (const auto & agent : agents)
    {   
        sum_of_distances += agent.path_planner->my_heuristic[agent.path_planner->start_location];
    }

    // Resolve any geometric conflicts in the initial positions
    //resolveInitialGeometricConflicts();

    initial_solution_runtime = 0;
    start_time = Time::now();
    bool succ = getInitialSolution();
    initial_solution_runtime = ((fsec)(Time::now() - start_time)).count();
    cout << "initial_solution_runtime: " << initial_solution_runtime << endl;
    cout << "succ: " << succ << endl;
    if (!succ && initial_solution_runtime < time_limit)
    {
        if (use_init_lns)
        {
            init_lns = new InitLNS(instance, agents, time_limit - initial_solution_runtime,
                    replan_algo_name,init_destroy_name, neighbor_size, screen, bandit_algorithm_name, numberOfNeighborhoodSizeCandidates);
            succ = init_lns->run();
            if (succ) // accept new paths
            {
                path_table.reset();
                for (const auto & agent : agents)
                {
                    path_table.insertPath(agent.id, agent.path);
                }
                init_lns->clear();
                initial_sum_of_costs = init_lns->sum_of_costs;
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

    int searchSuccess = succ? 1 : 0;
    iteration_stats.emplace_back(neighbor.agents.size(),
                                 initial_sum_of_costs, initial_solution_runtime, init_algo_name, 0, 0, searchSuccess);
    runtime = initial_solution_runtime;
    if (succ)
    {
        if (screen >= 1)
            cout << "Initial solution cost = " << initial_sum_of_costs << ", "
                 << "runtime = " << initial_solution_runtime << endl;
    }
    else
    {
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
                succ = generateNeighborByRandomWalk();
                break;
            case INTERSECTION:
                succ = generateNeighborByIntersection();
                break;
            case RANDOMAGENTS:
                neighbor.agents.resize(agents.size());
                for (int i = 0; i < (int)agents.size(); i++)
                    neighbor.agents[i] = i;
                if (neighbor.agents.size() > neighbor_size)
                {
                    std::random_shuffle(neighbor.agents.begin(), neighbor.agents.end());
                    neighbor.agents.resize(neighbor_size);
                }
                assert(neighbor.agents.size() > 0);
                succ = true;
                break;
            default:
                cerr << "Wrong neighbor generation strategy" << endl;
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
            neighbor.old_sum_of_costs += agents[neighbor.agents[i]].path.size() - 1;
        }

        
        if (replan_algo_name == "PP")
            succ = runPP();
        else
        {
            cerr << "Wrong replanning strategy" << endl;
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
        iteration_stats.emplace_back(neighbor.agents.size(), sum_of_costs, runtime, replan_algo_name, 0, 0, searchSuccess);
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
        return true;
    }
    else
    {
        return false;
    }

}

bool LNS::runPP()
{
    auto agents_to_plan = neighbor.agents;
    
    int remaining_agents = (int)agents_to_plan.size();
    neighbor.sum_of_costs = 0;
    runtime = ((fsec)(Time::now() - start_time)).count();
    double T = time_limit - runtime; // time limit
    if (!iteration_stats.empty()) // replan
        T = min(T, replan_time_limit);
    auto time = Time::now();
    
    // Create a fresh constraint table 
    ConstraintTable constraint_table(instance.num_of_cols, instance.map_size, instance.num_of_depth, &path_table);
    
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
    
    // Use index-based iteration instead of iterator to ensure we process agents in order
    for (size_t idx = 0; idx < agents_to_plan.size() && ((fsec)(Time::now() - time)).count() < T; idx++)
    {
        int id = agents_to_plan[idx];
        if (screen >= 2)
            cout << "Remaining agents = " << remaining_agents <<
                 ", remaining time = " << T - ((fsec)(Time::now() - time)).count() << " seconds. " << endl
                 << "Agent " << agents[id].id << endl;
        
        agents[id].path = agents[id].path_planner->findPath(constraint_table);

        //int path_collisions = agents[id].path_planner->num_collisions; 
        //cout << "Path collisions = " << path_collisions << endl;

        
        // If no path found, break out
        if (agents[id].path.empty())
            break;
        
        neighbor.sum_of_costs += (int)agents[id].path.size() - 1;
        
        // Add this check to maintain solution quality
        if (neighbor.sum_of_costs >= neighbor.old_sum_of_costs)
            break;
        
        remaining_agents--;
        path_table.insertPath(agents[id].id, agents[id].path);

    }
    
    // If we've successfully planned for all agents and have a better solution, accept it
    if (remaining_agents == 0 && neighbor.sum_of_costs <= neighbor.old_sum_of_costs)
    {
        return true;
    }
    else // Otherwise, roll back to previous paths
    {
        if (remaining_agents > 0)
            num_of_failures++;
        
        // Delete any new paths we've created
        for (size_t i = 0; i < agents_to_plan.size() - remaining_agents; i++)
        {
            int a = agents_to_plan[i];
            path_table.deletePath(agents[a].id, agents[a].path);
        }
        
        // Restore old paths if available
        if (!neighbor.old_paths.empty())
        {
            for (size_t i = 0; i < neighbor.agents.size(); i++)
            {
                int a = neighbor.agents[i];
                agents[a].path = neighbor.old_paths[i];
                path_table.insertPath(agents[a].id, agents[a].path);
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
    if (result)
        updatePIBTResult(P.getA(),shuffled_agents);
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
    if (result)
        updatePIBTResult(P.getA(),shuffled_agents);
    return result;
}
bool LNS::runWinPIBT(){
    auto shuffled_agents = neighbor.agents;
    std::random_shuffle(shuffled_agents.begin(), shuffled_agents.end());

    MAPF P = preparePIBTProblem(shuffled_agents);
    P.setTimestepLimit(pipp_option.timestepLimit);

    // seed for solver
    auto MT_S = new std::mt19937(0);
    winPIBT solver(&P,pipp_option.windowSize,pipp_option.winPIBTSoft,MT_S);
    solver.setTimeLimit(time_limit);
    bool result = solver.solve();
    if (result)
        updatePIBTResult(P.getA(),shuffled_agents);
    return result;
}

MAPF LNS::preparePIBTProblem(vector<int>& shuffled_agents){

    // seed for problem and graph
    auto MT_PG = new std::mt19937(0);
    Graph* G = new SimpleGrid(instance.getMapFile());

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

void LNS::updatePIBTResult(const PIBT_Agents& A, vector<int>& shuffled_agents){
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

    neighbor.sum_of_costs =soc;
}

void LNS::chooseDestroyHeuristicbyALNS()
{
    sampleDestroyHeuristicAndNeighborhoodSize();
    switch (selected_neighbor)
    {
        case 0 : destroy_strategy = RANDOMWALK; break;
        case 1 : destroy_strategy = INTERSECTION; break;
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
    assert(!intersections.empty());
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
bool LNS::generateNeighborByRandomWalk()
{
    if (neighbor_size >= (int)agents.size())
    {
        neighbor.agents.resize(agents.size());
        for (int i = 0; i < (int)agents.size(); i++)
            neighbor.agents[i] = i;
        return true;
    }

    int a = findMostDelayedAgent();
    if (a < 0)
        return false;
    
    set<int> neighbors_set;
    neighbors_set.insert(a);
    randomWalk(a, agents[a].path[0].location, 0, neighbors_set, neighbor_size, (int) agents[a].path.size() - 1);
    int count = 0;
    while (neighbors_set.size() < neighbor_size && count < 10)
    {
        int t = rand() % agents[a].path.size();
        randomWalk(a, agents[a].path[t].location, t, neighbors_set, neighbor_size, (int) agents[a].path.size() - 1);
        count++;
        // select the next agent randomly
        int idx = rand() % neighbors_set.size();
        int i = 0;
        for (auto n : neighbors_set)
        {
            if (i == idx)
            {
                a = i;
                break;
            }
            i++;
        }
    }
    if (neighbors_set.size() < 2)
        return false;
    neighbor.agents.assign(neighbors_set.begin(), neighbors_set.end());
    if (screen >= 2)
        cout << "Generate " << neighbor.agents.size() << " neighbors by random walks of agent " << a
             << "(" << agents[a].path_planner->my_heuristic[agents[a].path_planner->start_location]
             << "->" << agents[a].path.size() - 1 << ")" << endl;
    assert(neighbor.agents.size() > 0);
    return true;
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

int LNS::findRandomAgent() const
{
    int a = 0;
    int pt = rand() % (sum_of_costs - sum_of_distances) + 1;
    int sum = 0;
    for (; a < (int) agents.size(); a++)
    {
        sum += agents[a].getNumOfDelays();
        if (sum >= pt)
            break;
    }
    assert(sum >= pt);
    return a;
}

// a random walk with path that is shorter than upperbound and has conflicting with neighbor_size agents
void LNS::randomWalk(int agent_id, int start_location, int start_timestep,
                     set<int>& conflicting_agents, int neighbor_size, int upperbound)
{
    int loc = start_location;
    for (int t = start_timestep; t < upperbound; t++)
    {
        auto next_locs = instance.getNeighbors(loc);
        next_locs.push_back(loc);
        while (!next_locs.empty())
        {
            int step = rand() % next_locs.size();
            auto it = next_locs.begin();
            advance(it, step);
            int next_h_val = agents[agent_id].path_planner->my_heuristic[*it];
            if (t + 1 + next_h_val < upperbound) // move to this location
            {
                // Use the PathTable's getConflictingAgents for backward compatibility
                path_table.getConflictingAgents(agent_id, conflicting_agents, loc, *it, t + 1);
                
                
                
                loc = *it;
                break;
            }
            next_locs.erase(it);
        }
        if (next_locs.empty() || conflicting_agents.size() >= neighbor_size)
            break;
    }
}

void LNS::validateSolution() const
{
    int sum = 0;
    // Create a temporary constraint table for checking geometric collisions
    ConstraintTable validation_ct(instance.num_of_cols, instance.map_size, instance.num_of_depth);
    
    // Initialize agent info in the constraint table
    for (const auto& agent : agents) {
        validation_ct.setAgentInfo(
            agent.id, 
            agent.path_planner->start_time,
            agent.path_planner->speed, 
            agent.path_planner->radius, 
            validation_ct.global_safety_distance, // Use the global safety distance
            agent.path_planner->start_location, 
            agent.path_planner->goal_location
        );
    }
    
    // Check individual paths for validity first
    for (const auto& a1_ : agents)
    {
        if (a1_.path.empty())
        {
            cerr << "No solution for agent " << a1_.id << endl;
            exit(-1);
        }
        else if (a1_.path_planner->start_location != a1_.path.front().location)
        {
            cerr << "The path of agent " << a1_.id << " starts from location " << a1_.path.front().location
                << ", which is different from its start location " << a1_.path_planner->start_location << endl;
            exit(-1);
        }
        else if (a1_.path_planner->goal_location != a1_.path.back().location)
        {
            cerr << "The path of agent " << a1_.id << " ends at location " << a1_.path.back().location
                 << ", which is different from its goal location " << a1_.path_planner->goal_location << endl;
            exit(-1);
        }
        for (int t = 1; t < (int) a1_.path.size(); t++ )
        {
            if (!instance.validMove(a1_.path[t - 1].location, a1_.path[t].location))
            {
                cerr << "The path of agent " << a1_.id << " jump from "
                     << a1_.path[t - 1].location << " to " << a1_.path[t].location
                     << " between timesteps " << t - 1 << " and " << t << endl;
                exit(-1);
            }
        }
        sum += (int) a1_.path.size() - 1;
    }
    
    // Check for geometric collisions between agents
    for (const auto& a1_ : agents)
    {
        for (const auto& a2_ : agents)
        {
            if (a1_.id >= a2_.id) // Only check each pair once
                continue;
                
            const auto& a1 = a1_;
            const auto& a2 = a2_;
            
            // Check for agent proximity during path execution
            for (int t = 0; t < min(a1.path.size(), a2.path.size()); t++)
            {
                // Calculate Euclidean distance between agents at this timestep
                auto p1 = make_tuple(
                    instance.getColCoordinate(a1.path[t].location),
                    instance.getRowCoordinate(a1.path[t].location),
                    instance.getDepthCoordinate(a1.path[t].location));
                    
                auto p2 = make_tuple(
                    instance.getColCoordinate(a2.path[t].location),
                    instance.getRowCoordinate(a2.path[t].location),
                    instance.getDepthCoordinate(a2.path[t].location));
                
                double dx = get<0>(p1) - get<0>(p2);
                double dy = get<1>(p1) - get<1>(p2);
                double dz = get<2>(p1) - get<2>(p2);
                
                double euclidean_dist = sqrt(dx*dx + dy*dy + dz*dz);
                
                // Required separation based on agent properties
                double min_separation = a1.path_planner->radius + a2.path_planner->radius + validation_ct.global_safety_distance;
                
                if (euclidean_dist < min_separation)
                {
                    cerr << "Found a static proximity violation between agents " << a1.id << " and " << a2.id 
                         << " at timestep " << t << endl;
                    cerr << "Agent " << a1.id << " at position (" 
                         << get<0>(p1) << "," << get<1>(p1) << "," << get<2>(p1) << ")" << endl;
                    cerr << "Agent " << a2.id << " at position (" 
                         << get<0>(p2) << "," << get<1>(p2) << "," << get<2>(p2) << ")" << endl;
                    cerr << "Distance: " << euclidean_dist << ", Required separation: " << min_separation << endl;
                    cerr << "Agent radii: " << a1.path_planner->radius << " and " << a2.path_planner->radius << endl;
                    exit(-1);
                }
                
                // Skip dynamic collision check for t=0 or if this is the last timestep
                if (t == 0 || t == min(a1.path.size(), a2.path.size()) - 1)
                    continue;
                    
                // --- Dynamic Geometric Check for interval [t-1, t) ---
                if (t > 0) // Check interval [t-1, t)
                {
                    // Get start times for the relevant agents
                    double start_time1 = a1.path_planner->start_time; 
                    double start_time2 = a2.path_planner->start_time;

                    // Only perform dynamic check if the END of the interval (t) is after BOTH agents' start times
                    if (static_cast<double>(t) > start_time1 && static_cast<double>(t) > start_time2) 
                    {
                        // Get locations at time t-1
                        size_t loc1_prev = (t-1 < a1.path.size()) ? a1.path[t-1].location : a1.path.back().location;
                        size_t loc2_prev = (t-1 < a2.path.size()) ? a2.path[t-1].location : a2.path.back().location;

                        // Check if at least one agent moved
                        bool a1_moving = (loc1_prev != a1.path[t].location);
                        bool a2_moving = (loc2_prev != a2.path[t].location);

                        if (a1_moving || a2_moving) {
                            // Check for geometric collision during the move from t-1 to t
                            bool has_collision = validation_ct.hasGeometricCollision(
                                a1.id, loc1_prev, a1.path[t].location, // Agent 1's move
                                a2.id, loc2_prev, a2.path[t].location, // Agent 2's move
                                static_cast<double>(t-1.0), static_cast<double>(t) // Check interval [t-1, t)
                            );

                            if (has_collision)
                            {
                                // Get the coordinates for better error reporting
                                std::tuple<int, int, int> coord1_prev = instance.getCoordinate(loc1_prev);
                                std::tuple<int, int, int> coord1_t = instance.getCoordinate(a1.path[t].location);
                                std::tuple<int, int, int> coord2_prev = instance.getCoordinate(loc2_prev);
                                std::tuple<int, int, int> coord2_t = instance.getCoordinate(a2.path[t].location);

                                cerr << "Found a dynamic geometric collision between agents " << a1.id << " (start: " << start_time1 << ") and " << a2.id << " (start: " << start_time2 << ")"
                                     << " during interval [" << (t-1) << ", " << t << ")" << endl;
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
                    } 
                } // End if (t > 0)
            }
            
            // Check for target conflicts (one agent reaching another's goal location)
            // This is still needed even with geometric checking
            int longer_path_size = max(a1.path.size(), a2.path.size());
            int shorter_path_size = min(a1.path.size(), a2.path.size());
            const auto& shorter_agent = a1.path.size() <= a2.path.size() ? a1 : a2;
            const auto& longer_agent = a1.path.size() <= a2.path.size() ? a2 : a1;
            
            size_t target = shorter_agent.path.back().location;
            for (int t = shorter_path_size; t < longer_path_size; t++)
            {
                if (longer_agent.path[t].location == target) 
                {
                    cerr << "Find a target conflict where agent " << longer_agent.id << " traverses agent " 
                         << shorter_agent.id << "'s target location " << target << " at timestep " << t << endl;
                    exit(-1);
                }
            }
        }
    }
    
    if (sum_of_costs != sum)
    {
        cerr << "The computed sum of costs " << sum_of_costs <<
             " is different from the sum of the paths in the solution " << sum << endl;
        exit(-1);
    }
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

void LNS::writeResultToFile(const string & file_name) const
{
    if (init_lns != nullptr)
    {
        init_lns->writeResultToFile(file_name + "-initLNS.csv", sum_of_distances, preprocessing_time);
    }
    string name = file_name;
    if (use_init_lns or num_of_iterations > 0)
        name += "-LNS.csv";
    else
        name += "-" + init_algo_name + ".csv";
    std::ifstream infile(name);
    bool exist = infile.good();
    infile.close();
    if (!exist)
    {
        ofstream addHeads(name);
        addHeads << "number of agents,runtime,solution cost,initial solution cost,lower bound,sum of distance," <<
                 "iterations," <<
                 "group size," <<
                 "runtime of initial solution,restart times,area under curve," <<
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
            auc += (prev->sum_of_costs - sum_of_distances) * (curr->runtime - prev->runtime);
            prev = curr;
            ++curr;
        }
        auc += (prev->sum_of_costs - sum_of_distances) * (time_limit - prev->runtime);
    }
    ofstream stats(name, std::ios::app);
    stats << agents.size() << "," << runtime << "," << sum_of_costs << "," << initial_sum_of_costs << "," <<
          max(sum_of_distances, sum_of_costs_lowerbound) << "," << sum_of_distances << "," <<
          iteration_stats.size() << "," << average_group_size << "," <<
          initial_solution_runtime << "," << restart_times << "," << auc << "," <<
          num_LL_expanded << "," << num_LL_generated << "," << num_LL_reopened << "," << num_LL_runs << "," <<
          preprocessing_time << "," << getSolverName() << "," << instance.getInstanceName() << "," << iteration_stats.back().success << "," << selected_neighbor << "," << neighbor_size << endl;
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
        
        // Calculate start delay from agent start time
        int start_delay = static_cast<int>(std::ceil(agent.path_planner->start_time));
        
        // Add explicit waiting at start position for delayed agents
        size_t start_loc = agent.path_planner->start_location;
        for (int t = 0; t < start_delay; t++) {
            output << "(" << instance.getColCoordinate(start_loc) << "," <<
                             instance.getRowCoordinate(start_loc) << "," <<
                             instance.getDepthCoordinate(start_loc) << ")->";
        }
        
        // Output the actual path coordinates
        for (const auto &state : agent.path)
            output << "(" << instance.getColCoordinate(state.location) << "," <<
                            instance.getRowCoordinate(state.location) << "," <<
                            instance.getDepthCoordinate(state.location) << ")->";
        output << endl;
    }
    output.close();
}

