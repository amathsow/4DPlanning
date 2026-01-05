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



// DTAPP-IICR simplified constructor
LNS::LNS(const Instance& instance, double time_limit,
         int neighbor_size, int num_of_iterations, bool use_init_lns,
         int screen,
         bool enable_round_trip, double delivery_wait_time, bool enable_pruning) :
         BasicLNS(instance, time_limit, neighbor_size, screen),
         init_algo_name("PP"), replan_algo_name("PP"), num_of_iterations(num_of_iterations),
         use_init_lns(use_init_lns), init_destroy_name("Collision"),
         path_table(instance.map_size, instance.num_of_cols), 
         enable_round_trip(enable_round_trip), delivery_wait_time(delivery_wait_time), enable_pruning(enable_pruning)
{
    start_time = Time::now();
    
    // Initialize the static member here
    ConstraintTable::global_safety_distance = 1.0;
    
    int N = instance.getDefaultNumberOfAgents();
    cout << "number of agents = " << N << " agents" << endl;
    agents.reserve(N);
    for (int i = 0; i < N; i++) {
        agents.emplace_back(instance, i, true); // use_sipp = true (SFIPP-ST)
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
                    neighbor_size, screen,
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
    
    // Note: Cost improvement via LNS iterations is not used in DTAPP-IICR
    // The algorithm returns after finding a collision-free initial solution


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
    
    // DTAPP-IICR uses Priority Planning for initial solution
    bool succ = runPP();
    
    if (succ)
    {
        initial_sum_of_costs = neighbor.sum_of_costs;
        sum_of_costs = neighbor.sum_of_costs;
        return true;
    }
    else
    {
        neighbor.success_rate = 0.0;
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
// Note: PIBT-related functions and unused destroy heuristics removed
// DTAPP-IICR only uses InitLNS with collision-based strategy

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
          preprocessing_time << ",\"" << getSolverName() << "\",\"" << instance.getInstanceName() << "\"," << iteration_stats.back().success << "," << 0 << "," << neighbor_size << "," <<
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

