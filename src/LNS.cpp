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
         path_table(instance.map_size), pipp_option(pipp_option),
         global_constraint_table(instance.num_of_cols, instance.map_size, instance.num_of_rows, &path_table, nullptr)
{
    start_time = Time::now();
    replan_time_limit = time_limit / 100;
    // Set initial_decayWindow if not already set
    if (!initial_decayWindow_set) {
        initial_decayWindow = decayWindow;
        initial_decayWindow_set = true;
    }
    
    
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
    double safety_distance = 0.1; // Reduce from 0.5 to 0.1
    int N = instance.getDefaultNumberOfAgents();
    cout << "number of agents = " << N << " agents" << endl;
    agents.reserve(N);
    for (int i = 0; i < N; i++) {
        agents.emplace_back(instance, i, use_sipp);
        global_constraint_table.setAgentInfo(i, 
                                           agents[i].path_planner->start_time, 
                                           agents[i].path_planner->speed,
                                           agents[i].path_planner->radius, 
                                           safety_distance,
                                           agents[i].path_planner->start_location,
                                           agents[i].path_planner->goal_location);
        //cout << "Agent " << i << ":" << endl;
        //cout << "  Start location: " << agents[i].path_planner->start_location << endl;
        //cout << "  Goal location: " << agents[i].path_planner->goal_location << endl;
        //cout << "  Start time: " << agents[i].path_planner->start_time << endl;
        // cout << "  Radius: " << agents[i].path_planner->radius << endl;
        //cout << "  Speed: " << agents[i].path_planner->speed << endl;
        //cout << endl;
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
    resolveInitialGeometricConflicts();

    initial_solution_runtime = 0;
    start_time = Time::now();
    bool succ = getInitialSolution();
    initial_solution_runtime = ((fsec)(Time::now() - start_time)).count();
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

    
    // Sort agents by start time 
    std::sort(agents_to_plan.begin(), agents_to_plan.end(), 
              [this](int a, int b) { 
                  return agents[a].path_planner->start_time < agents[b].path_planner->start_time; 
              });
    
    if (screen >= 2) {
        for (auto id : agents_to_plan)
            cout << id << "(" << agents[id].path_planner->my_heuristic[agents[id].path_planner->start_location] <<
                "->" << agents[id].path.size() - 1 << "), ";
        cout << endl;
    }
    int remaining_agents = (int)agents_to_plan.size();
    auto p = agents_to_plan.begin();
    neighbor.sum_of_costs = 0;
    runtime = ((fsec)(Time::now() - start_time)).count();
    double T = time_limit - runtime; // time limit
    if (!iteration_stats.empty()) // replan
        T = min(T, replan_time_limit);
    auto time = Time::now();
    
    // Use the global constraint table that has all agent info
    ConstraintTable constraint_table(global_constraint_table);
    
    while (p != agents_to_plan.end() && ((fsec)(Time::now() - time)).count() < T)
    {
        int id = *p;
        if (screen >= 2)
            cout << "Remaining agents = " << remaining_agents <<
                 ", remaining time = " << T - ((fsec)(Time::now() - time)).count() << " seconds. " << endl
                 << "Agent " << agents[id].id << endl;
        agents[id].path = agents[id].path_planner->findPath(constraint_table);
        if (agents[id].path.empty()) break;
        neighbor.sum_of_costs += (int)agents[id].path.size() - 1;
        if (neighbor.sum_of_costs >= neighbor.old_sum_of_costs)
            break;
        remaining_agents--;
        path_table.insertPath(agents[id].id, agents[id].path);
        ++p;
    }
    if (remaining_agents == 0 && neighbor.sum_of_costs <= neighbor.old_sum_of_costs) // accept new paths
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
    size_t num_geometric_collisions = 0;
    
    // Determine maximum timestep across all agent paths
    size_t max_timestep = 0;
    for (const auto& agent : agents) {
        max_timestep = std::max(max_timestep, agent.path.size() - 1);
    }
    
    // For each timestep, check for geometric collisions between all pairs of agents
    for (size_t t = 0; t <= max_timestep; t++) {
        for (size_t i = 0; i < agents.size(); i++) {
            const auto& agent1 = agents[i];
            
            // Skip if agent1 has already reached its goal and this timestep is beyond its path
            if (t >= agent1.path.size()) continue;
            
            size_t loc1 = agent1.path[t].location;
            
            for (size_t j = i + 1; j < agents.size(); j++) {
                const auto& agent2 = agents[j];
                
                // Skip if agent2 has already reached its goal and this timestep is beyond its path
                if (t >= agent2.path.size()) continue;
                
                size_t loc2 = agent2.path[t].location;
                
                // Skip if agents are at the same location (this would be caught by standard collision detection)
                if (loc1 == loc2) continue;
                
                // Convert locations to 3D coordinates
                auto coords1 = global_constraint_table.locationToCoords(loc1);
                auto coords2 = global_constraint_table.locationToCoords(loc2);
                
                // Calculate distance between agents
                double dx = std::get<0>(coords1) - std::get<0>(coords2);
                double dy = std::get<1>(coords1) - std::get<1>(coords2);
                double dz = std::get<2>(coords1) - std::get<2>(coords2);
                double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
                
                // Calculate minimum required separation
                double r1 = agent1.path_planner->radius;
                double r2 = agent2.path_planner->radius;
                double safety_distance = global_constraint_table.global_safety_distance;
                double min_separation = r1 + r2 + safety_distance;
                
                // If agents are too close (potential collision)
                if (distance <= min_separation) {
                    num_geometric_collisions++;
                    if (screen >= 2) {
                        cout << "Geometric collision at timestep " << t 
                             << " between agents " << agent1.id << " and " << agent2.id
                             << " (distance: " << distance << ", required: " << min_separation << ")" << endl;
                    }
                }
            }
        }
    }
    
    if (num_geometric_collisions > 0) {
        cout << "Found " << num_geometric_collisions << " geometric collisions in the solution" << endl;
    }

    // Check for classical path collisions (vertex and edge conflicts)
    // Vertex conflicts
    for (int a1 = 0; a1 < (int)agents.size(); a1++)
    {
        for (int a2 = a1 + 1; a2 < (int)agents.size(); a2++)
        {
            const auto& a1_ = agents[a1];
            const auto& a2_ = agents[a2];
            int t_max = (int) min(a1_.path.size(), a2_.path.size());
            for (int t = 0; t < t_max; t++)
            {
                if (a1_.path[t].location == a2_.path[t].location)
                {
                    cerr << "Agents " << a1 << " and " << a2 << " collides at location " << a1_.path[t].location <<
                         " at timestep " << t << endl;
                    exit(-1);
                }
            }
            // Edge conflicts
            for (int t = 0; t < t_max - 1; t++)
            {
                if (a1_.path[t].location == a2_.path[t + 1].location && a1_.path[t + 1].location == a2_.path[t].location)
                {
                    cerr << "Agents " << a1 << " and " << a2 << " collides on edge (" << a1_.path[t].location << "," <<
                         a1_.path[t + 1].location << ") at timestep " << t << endl;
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

void LNS::resolveInitialGeometricConflicts() 
{
    // Make sure all agents are registered in the global constraint table
    for (size_t i = 0; i < agents.size(); i++) {
        auto& agent = agents[i];
        // Register agent info if not already present
        if (global_constraint_table.agent_info.find(i) == global_constraint_table.agent_info.end()) {
            global_constraint_table.setAgentInfo(
                i,
                agent.path_planner->start_time,
                agent.path_planner->speed,
                agent.path_planner->radius,
                global_constraint_table.global_safety_distance,
                agent.path_planner->start_location,
                agent.path_planner->goal_location
            );
        }
    }

    // Check for geometric conflicts in initial configuration (timestep 0)
    std::vector<std::pair<size_t, size_t>> conflicts; // Store pairs of conflicting agents
    
    if (screen >= 2) {
        std::cout << "Checking for initial geometric conflicts..." << std::endl;
    }
    
    // Check each pair of agents for potential initial conflicts
    for (size_t i = 0; i < agents.size(); i++) {
        auto& agent1 = agents[i];
        size_t loc1 = agent1.path_planner->start_location;
        
        for (size_t j = i + 1; j < agents.size(); j++) {
            auto& agent2 = agents[j];
            size_t loc2 = agent2.path_planner->start_location;
            
            // Convert locations to 3D coordinates
            auto coords1 = global_constraint_table.locationToCoords(loc1);
            auto coords2 = global_constraint_table.locationToCoords(loc2);
            
            // Calculate distance between agents
            double dx = std::get<0>(coords1) - std::get<0>(coords2);
            double dy = std::get<1>(coords1) - std::get<1>(coords2);
            double dz = std::get<2>(coords1) - std::get<2>(coords2);
            double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
            
            // Get safety parameters
            double r1 = agent1.path_planner->radius;
            double r2 = agent2.path_planner->radius;
            double safety_distance = global_constraint_table.global_safety_distance;
            double min_separation = r1 + r2 + safety_distance;
            
            // If agents are too close (potential collision)
            if (distance <= min_separation) {
                conflicts.push_back({i, j});
                if (screen >= 3) {
                    std::cout << "Initial geometric conflict detected between agents " 
                             << i << " and " << j 
                             << " (distance: " << distance 
                             << ", required: " << min_separation << ")" << std::endl;
                }
            }
        }
    }
    
    if (screen >= 1) {
        std::cout << "Found " << conflicts.size() << " initial geometric conflicts" << std::endl;
    }
    
    // Maps to keep track of which agents have been delayed and by how much
    std::unordered_map<size_t, double> additional_delays;
    
    // Resolve conflicts by adjusting start times
    for (const auto& conflict : conflicts) {
        size_t agent1_id = conflict.first;
        size_t agent2_id = conflict.second;
        
        auto& agent1 = agents[agent1_id];
        auto& agent2 = agents[agent2_id];
        
        // Calculate locations
        size_t loc1 = agent1.path_planner->start_location;
        size_t loc2 = agent2.path_planner->start_location;
        
        // Convert locations to 3D coordinates
        auto coords1 = global_constraint_table.locationToCoords(loc1);
        auto coords2 = global_constraint_table.locationToCoords(loc2);
        
        // Calculate distance between agents
        double dx = std::get<0>(coords1) - std::get<0>(coords2);
        double dy = std::get<1>(coords1) - std::get<1>(coords2);
        double dz = std::get<2>(coords1) - std::get<2>(coords2);
        double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
        
        // Calculate required separation
        double r1 = agent1.path_planner->radius;
        double r2 = agent2.path_planner->radius;
        double safety_distance = global_constraint_table.global_safety_distance;
        double min_separation = r1 + r2 + safety_distance;
        
        // Calculate how much delay we need
        double required_delay = std::ceil((min_separation - distance) / std::min(agent1.path_planner->speed, agent2.path_planner->speed)) + 1;
        
        // Choose the agent with higher ID to be delayed
        size_t delayed_agent_id = (agent2_id > agent1_id) ? agent2_id : agent1_id;
        
        // Track additional delay for this agent (accounting for previous delays)
        if (additional_delays.find(delayed_agent_id) == additional_delays.end()) {
            additional_delays[delayed_agent_id] = required_delay;
        } else {
            additional_delays[delayed_agent_id] = std::max(additional_delays[delayed_agent_id], required_delay);
        }
    }
    
    // Apply all the delays
    size_t delayed_agents = 0;
    for (const auto& delay_pair : additional_delays) {
        size_t agent_id = delay_pair.first;
        double delay = delay_pair.second;
        
        // Update the agent's start time in the SingleAgentSolver
        agents[agent_id].path_planner->start_time += delay;
        
        // Also update in the global constraint table if it exists
        if (global_constraint_table.agent_info.find(agent_id) != global_constraint_table.agent_info.end()) {
            auto& agent_info = global_constraint_table.agent_info[agent_id];
            agent_info.start_time += delay;
        }
        
        delayed_agents++;
        
        if (screen >= 2) {
            std::cout << "Delayed agent " << agent_id << " by " << delay << " timesteps" << std::endl;
        }
    }
    
    if (screen >= 1 && delayed_agents > 0) {
        std::cout << "Delayed " << delayed_agents << " agents to resolve " 
                 << conflicts.size() << " initial geometric conflicts" << std::endl;
    }
}

