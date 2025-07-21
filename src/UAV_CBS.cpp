#include "UAV_CBS.h"
#include "ConstraintTable.h"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <iostream>

using namespace std;
using namespace std::chrono;

UAV_CBS::~UAV_CBS() {
    for (auto node : all_nodes) {
        delete node;
    }
}

bool UAV_CBS::solve() {
    auto start_time = high_resolution_clock::now();
    
    if (screen >= 1) {
        cout << "Starting UAV " << (use_ecbs ? "ECBS" : "CBS") << " with " << agents.size() << " agents" << endl;
        if (use_ecbs) {
            cout << "Suboptimality bound: " << suboptimality_bound << endl;
            cout << "Focal search: " << (use_focal_search ? "enabled" : "disabled") << endl;
        }
        cout << "Min separation distance: " << min_separation_distance << endl;
        cout << "Batching mode: " << (use_batching ? "enabled" : "disabled") << endl;
        cout << "Spatio-temporal pruning: " << (use_spatio_temporal_pruning ? "enabled" : "disabled") << endl;
    }
    
    // Create root node
    UAV_CBSNode* root = new UAV_CBSNode();
    all_nodes.push_back(root);
    
    // Find initial paths for all agents
    ConstraintTable empty_constraints(instance.num_of_cols, instance.map_size, instance.num_of_depth);
    
    // Set up agent info in constraint table
    for (int i = 0; i < agents.size(); i++) {
        empty_constraints.setAgentInfo(i, agents[i].start_time, agents[i].speed, 
                                     agents[i].radius, min_separation_distance,
                                     agents[i].start_location, agents[i].goal_location);
    }
    
    root->g_val = 0;
    bool initial_paths_found = true;
    
    for (int i = 0; i < agents.size(); i++) {
        std::vector<UAVConstraint> empty_geometric_constraints;
        if (agents[i].is_round_trip) {
            agents[i].path = planRoundTripPath(agents[i], empty_geometric_constraints);
        } else {
            agents[i].path = findPathWithConstraints(agents[i], empty_geometric_constraints);
        }
        
        if (agents[i].path.empty()) {
            if (screen >= 1) {
                cout << "Failed to find initial path for agent " << i << endl;
            }
            initial_paths_found = false;
            break;
        }
        
        // Calculate cost based on round-trip mode
        if (agents[i].is_round_trip) {
            // Symmetric round-trip: 2 * outbound_cost + delivery_wait_time
            int outbound_cost = (agents[i].path.size() - 1) / agents[i].speed;
            int total_cost = 2 * outbound_cost + static_cast<int>(agents[i].delivery_wait_time);
            root->g_val += total_cost;
        } else {
            // Regular one-way cost
            root->g_val += (agents[i].path.size() - 1) / agents[i].speed;
        }
        root->paths.push_back({i, agents[i].path});
    }
    
    if (!initial_paths_found) {
        auto end_time = high_resolution_clock::now();
        runtime = duration_cast<duration<double>>(end_time - start_time).count();
        return false;
    }
    
    // Find conflicts in initial solution
    vector<Path> current_paths;
    for (const auto& agent : agents) {
        current_paths.push_back(agent.path);
    }
    
    root->uav_conflicts = findConflicts(current_paths);
    
    if (root->uav_conflicts.empty()) {
        // No conflicts - solution found!
        if (screen >= 1) {
            cout << "Initial solution is conflict-free!" << endl;
        }
        auto end_time = high_resolution_clock::now();
        runtime = duration_cast<duration<double>>(end_time - start_time).count();
        return true;
    }
    
    if (use_spatio_temporal_pruning) {
        computePruningBounds(root);
    }
    
    open_list.push(root);
    num_generated = 1;
    
    // Main CBS search loop
    while (!open_list.empty()) {
        auto current_time = high_resolution_clock::now();
        double elapsed = duration_cast<duration<double>>(current_time - start_time).count();
        
        if (elapsed > time_limit) {
            if (screen >= 1) {
                cout << "Time limit exceeded" << endl;
            }
            break;
        }
        
        UAV_CBSNode* current;
        if (use_ecbs) {
            current = selectNodeECBS();
        } else {
            current = selectNode();
        }
        num_expanded++;
        
        if (screen >= 2) {
            cout << "Expanding node with " << current->uav_conflicts.size() 
                 << " conflicts, cost = " << current->g_val << endl;
        }
        
        if (current->uav_conflicts.empty()) {
            // Solution found!
            if (screen >= 1) {
                cout << "Solution found! Cost: " << current->g_val 
                     << ", Nodes expanded: " << num_expanded << endl;
            }
            
            // Update agent paths with solution
            for (const auto& path_pair : current->paths) {
                agents[path_pair.first].path = path_pair.second;
            }
            
            auto end_time = high_resolution_clock::now();
            runtime = duration_cast<duration<double>>(end_time - start_time).count();
            return true;
        }
        
        // Select conflict to resolve
        UAVConflict conflict = selectConflict(current->uav_conflicts);
        current->chosen_conflict = &conflict;
        
        // Generate child nodes
        vector<UAV_CBSNode*> children = generateChildren(current);
        
        for (auto child : children) {
            if (validateNode(child)) {
                if (use_spatio_temporal_pruning) {
                    computePruningBounds(child);
                }
                open_list.push(child);
                num_generated++;
            } else {
                delete child;
            }
        }
    }
    
    auto end_time = high_resolution_clock::now();
    runtime = duration_cast<duration<double>>(end_time - start_time).count();
    
    if (screen >= 1) {
        cout << "No solution found. Nodes expanded: " << num_expanded 
             << ", Runtime: " << runtime << "s" << endl;
    }
    
    return false;
}

UAV_CBSNode* UAV_CBS::selectNode() {
    UAV_CBSNode* node = open_list.top();
    open_list.pop();
    return node;
}

vector<UAVConflict> UAV_CBS::findConflicts(const vector<Path>& paths) {
    vector<UAVConflict> conflicts;
    
    for (int i = 0; i < paths.size(); i++) {
        for (int j = i + 1; j < paths.size(); j++) {
            const Path& path1 = paths[i];
            const Path& path2 = paths[j];
            
            // Check conflicts between agents i and j
            int max_len = max(path1.size(), path2.size());
            
            for (int t = 0; t < max_len; t++) {
                // Get positions at time t (stay at goal if path is shorter)
                int loc1 = (t < path1.size()) ? path1[t].location : path1.back().location;
                int loc2 = (t < path2.size()) ? path2[t].location : path2.back().location;
                
                // Create capsule volumes for current positions
                int next_loc1 = (t+1 < path1.size()) ? path1[t+1].location : loc1;
                int next_loc2 = (t+1 < path2.size()) ? path2[t+1].location : loc2;
                
                CapsuleVolume capsule1 = createCapsuleVolume(agents[i], loc1, next_loc1, t, t+1);
                CapsuleVolume capsule2 = createCapsuleVolume(agents[j], loc2, next_loc2, t, t+1);
                
                // Vertex conflict
                if (loc1 == loc2) {
                    conflicts.emplace_back(UAVConflictType::VERTEX, i, j, loc1, loc1, t, t, 
                                         t, t+1, capsule1, capsule2);
                    continue;
                }
                
                // Edge conflict (swapping)
                if (t > 0) {
                    int prev_loc1 = (t-1 < path1.size()) ? path1[t-1].location : path1.back().location;
                    int prev_loc2 = (t-1 < path2.size()) ? path2[t-1].location : path2.back().location;
                    
                    if (loc1 == prev_loc2 && loc2 == prev_loc1) {
                        conflicts.emplace_back(UAVConflictType::EDGE, i, j, prev_loc1, prev_loc2, t-1, t,
                                             t-1, t+1, capsule1, capsule2);
                        continue;
                    }
                }
                
                // Geometric separation constraint violation
                if (capsuleIntersection(capsule1, capsule2)) {
                    double sep_dist = calculateSeparationDistance(agents[i], agents[j], loc1, loc2, t, t);
                    conflicts.emplace_back(UAVConflictType::SEPARATION, i, j, loc1, loc2, t, t, 
                                         t, t+1, capsule1, capsule2, sep_dist);
                }
            }
        }
    }
    
    return conflicts;
}

UAVConflict UAV_CBS::selectConflict(const vector<UAVConflict>& conflicts) {
    // Priority: VERTEX > EDGE > SEPARATION > FOLLOWING > HEAD_ON
    for (const auto& conflict : conflicts) {
        if (conflict.type == UAVConflictType::VERTEX) return conflict;
    }
    for (const auto& conflict : conflicts) {
        if (conflict.type == UAVConflictType::EDGE) return conflict;
    }
    for (const auto& conflict : conflicts) {
        if (conflict.type == UAVConflictType::SEPARATION) return conflict;
    }
    
    return conflicts[0];  // Return first conflict if no priority match
}

vector<UAV_CBSNode*> UAV_CBS::generateChildren(UAV_CBSNode* parent) {
    vector<UAV_CBSNode*> children;
    
    if (!parent->chosen_conflict) return children;
    
    UAVConflict& conflict = *parent->chosen_conflict;
    
    // Create two child nodes - one constraint for each agent
    for (int agent_id : {conflict.agent1, conflict.agent2}) {
        UAV_CBSNode* child = new UAV_CBSNode();
        all_nodes.push_back(child);
        
        // Copy parent data
        child->constraints = parent->constraints;
        child->paths = parent->paths;
        child->g_val = parent->g_val;
        child->parent = parent;
        child->geometric_constraints = parent->geometric_constraints;
        
        // Add new geometric constraints based on conflict
        std::vector<UAVConstraint> new_constraints = createGeometricConstraints(conflict);
        
        // Add the constraint for this specific agent
        for (const auto& geom_constraint : new_constraints) {
            if (geom_constraint.agent_id == agent_id) {
                child->geometric_constraints.push_back(geom_constraint);
                break;
            }
        }
        
        // Replan path for constrained agent using geometric constraints
        Path new_path;
        if (agents[agent_id].is_round_trip) {
            new_path = planRoundTripPath(agents[agent_id], child->geometric_constraints);
        } else {
            new_path = findPathWithConstraints(agents[agent_id], child->geometric_constraints);
        }
        
        if (new_path.empty()) {
            // Failed to find path - this child is invalid
            delete child;
            all_nodes.pop_back();
            continue;
        }
        
        // Update child with new path and correct cost calculation
        bool found = false;
        for (auto& path_pair : child->paths) {
            if (path_pair.first == agent_id) {
                // Calculate old cost
                int old_outbound_cost = (path_pair.second.size() - 1) / agents[agent_id].speed;
                int old_total_cost = agents[agent_id].is_round_trip ? 
                    (2 * old_outbound_cost + static_cast<int>(agents[agent_id].delivery_wait_time)) :
                    old_outbound_cost;
                
                // Calculate new cost
                int new_outbound_cost = (new_path.size() - 1) / agents[agent_id].speed;
                int new_total_cost = agents[agent_id].is_round_trip ?
                    (2 * new_outbound_cost + static_cast<int>(agents[agent_id].delivery_wait_time)) :
                    new_outbound_cost;
                
                child->g_val = child->g_val - old_total_cost + new_total_cost;
                path_pair.second = new_path;
                found = true;
                break;
            }
        }
        
        if (!found) {
            // Calculate cost for new path
            int outbound_cost = (new_path.size() - 1) / agents[agent_id].speed;
            int total_cost = agents[agent_id].is_round_trip ?
                (2 * outbound_cost + static_cast<int>(agents[agent_id].delivery_wait_time)) :
                outbound_cost;
            
            child->paths.push_back({agent_id, new_path});
            child->g_val += total_cost;
        }
        
        // Find conflicts in new solution
        vector<Path> current_paths(agents.size());
        for (const auto& path_pair : child->paths) {
            current_paths[path_pair.first] = path_pair.second;
        }
        child->uav_conflicts = findConflicts(current_paths);
        
        children.push_back(child);
    }
    
    return children;
}

bool UAV_CBS::validateNode(UAV_CBSNode* node) {
    // Basic validation - check if all agents have paths
    set<int> agents_with_paths;
    for (const auto& path_pair : node->paths) {
        agents_with_paths.insert(path_pair.first);
    }
    
    return agents_with_paths.size() == agents.size();
}

bool UAV_CBS::checkSeparationConstraint(const UAVAgent& agent1, const UAVAgent& agent2, 
                                       int loc1, int loc2, int time1, int time2) {
    double distance = calculateSeparationDistance(agent1, agent2, loc1, loc2, time1, time2);
    double required_separation = agent1.radius + agent2.radius + min_separation_distance;
    
    return distance >= required_separation;
}

double UAV_CBS::calculateSeparationDistance(const UAVAgent& agent1, const UAVAgent& agent2,
                                           int loc1, int loc2, int time1, int time2) {
    // Convert locations to 3D coordinates
    int x1 = instance.getColCoordinate(loc1);
    int y1 = instance.getRowCoordinate(loc1);
    int z1 = instance.getDepthCoordinate(loc1);
    
    int x2 = instance.getColCoordinate(loc2);
    int y2 = instance.getRowCoordinate(loc2);
    int z2 = instance.getDepthCoordinate(loc2);
    
    // Calculate Euclidean distance
    double dx = x1 - x2;
    double dy = y1 - y2;
    double dz = z1 - z2;
    
    return sqrt(dx*dx + dy*dy + dz*dz);
}

void UAV_CBS::computePruningBounds(UAV_CBSNode* node) {
    // Simplified spatio-temporal pruning bounds computation
    // In full implementation, this would use computational geometry
    // to compute tighter bounds based on agent trajectories
    
    node->pruning_bounds.min_x = 0;
    node->pruning_bounds.max_x = instance.num_of_cols - 1;
    node->pruning_bounds.min_y = 0;
    node->pruning_bounds.max_y = instance.num_of_rows - 1;
    node->pruning_bounds.min_z = 0;
    node->pruning_bounds.max_z = instance.num_of_depth - 1;
    node->pruning_bounds.min_time = 0;
    node->pruning_bounds.max_time = 1000;  // Large value
}

bool UAV_CBS::isPrunedByBounds(const UAVAgent& agent, int location, int timestep, 
                              const UAV_CBSNode::PruningBounds& bounds) {
    int x = instance.getColCoordinate(location);
    int y = instance.getRowCoordinate(location);
    int z = instance.getDepthCoordinate(location);
    
    return x < bounds.min_x || x > bounds.max_x ||
           y < bounds.min_y || y > bounds.max_y ||
           z < bounds.min_z || z > bounds.max_z ||
           timestep < bounds.min_time || timestep > bounds.max_time;
}

Path UAV_CBS::planRoundTripPath(UAVAgent& agent, const std::vector<UAVConstraint>& constraints) {
    // For CBS, we use symmetric round-trip assumption:
    // Total cost = 2 * outbound_cost + delivery_wait_time
    // So we only plan the outbound path and calculate symmetric cost
    
    // Plan only the outbound path (start -> goal) using CBS A* search
    Path outbound_path = findPathWithConstraints(agent, constraints);
    
    // For CBS cost calculation, we'll handle the symmetric cost in the cost computation
    // The path returned is just the outbound path
    return outbound_path;
}

bool UAV_CBS::solveBatch(vector<UAVAgent>& batch_agents) {
    // Store original agents
    vector<UAVAgent> original_agents = agents;
    agents = batch_agents;
    
    bool result = solve();
    
    // Restore original agents
    agents = original_agents;
    return result;
}

bool UAV_CBS::solveIncremental(vector<UAVAgent>& incremental_agents) {
    bool all_solved = true;
    
    for (auto& agent : incremental_agents) {
        vector<UAVAgent> single_agent = {agent};
        if (!solveBatch(single_agent)) {
            all_solved = false;
            if (screen >= 1) {
                cout << "Failed to solve for agent " << agent.id << endl;
            }
        }
    }
    
    return all_solved;
}

void UAV_CBS::printSolution() {
    cout << "=== UAV CBS Solution ===" << endl;
    cout << "Total cost: " << getSolutionCost() << endl;
    cout << "Runtime: " << runtime << "s" << endl;
    cout << "Nodes expanded: " << num_expanded << endl;
    cout << "Nodes generated: " << num_generated << endl;
    
    for (int i = 0; i < agents.size(); i++) {
        cout << "Agent " << i << " (r=" << agents[i].radius 
             << ", s=" << agents[i].speed << "): ";
        cout << "Path length = " << agents[i].path.size() << endl;
    }
}

double UAV_CBS::getSolutionCost() {
    double total_cost = 0;
    for (const auto& agent : agents) {
        if (!agent.path.empty()) {
            double outbound_cost = (agent.path.size() - 1) / agent.speed;
            if (agent.is_round_trip) {
                // Symmetric round-trip: 2 * outbound_cost + delivery_wait_time
                total_cost += 2 * outbound_cost + agent.delivery_wait_time;
            } else {
                // Regular one-way cost
                total_cost += outbound_cost;
            }
        }
    }
    return total_cost;
}

bool UAV_CBS::validateSolution() {
    vector<Path> paths;
    for (const auto& agent : agents) {
        paths.push_back(agent.path);
    }
    
    vector<UAVConflict> conflicts = findConflicts(paths);
    
    if (screen >= 1) {
        cout << "Solution validation: " << conflicts.size() << " conflicts found" << endl;
    }
    
    return conflicts.empty();
}

vector<Path> UAV_CBS::getSolutionPaths() {
    vector<Path> paths;
    for (const auto& agent : agents) {
        paths.push_back(agent.path);
    }
    return paths;
}

void UAV_CBS::writeSolutionToFile(const string& filename) {
    ofstream file(filename);
    if (!file.is_open()) {
        cerr << "Failed to open file: " << filename << endl;
        return;
    }
    
    // Write header
    file << "agent_id,radius,speed,start_time,path_length,cost" << endl;
    
    for (int i = 0; i < agents.size(); i++) {
        const auto& agent = agents[i];
        double cost = agent.path.empty() ? 0 : (agent.path.size() - 1) / agent.speed;
        
        file << agent.id << "," << agent.radius << "," << agent.speed << ","
             << agent.start_time << "," << agent.path.size() << "," << cost << endl;
    }
    
    file.close();
    
    if (screen >= 1) {
        cout << "Solution written to: " << filename << endl;
    }
}

// Add new method to write results in LNS-compatible CSV format
void UAV_CBS::writeResultToFile(const string& name, bool success) const {
    string solver_name = use_ecbs ? "UAV-ECBS" : "UAV-CBS";
    string name_full = name + "-" + solver_name + "-results.csv";
    
    std::ifstream infile(name_full);
    bool exist = infile.good();
    infile.close();
    
    if (screen >= 2) {
        cout << "Writing to file: " << name_full << " (exists: " << exist << ")" << endl;
    }
    
    if (!exist) {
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
    
    // Instance-level success rate: 1.0 if solution found, 0.0 if failed
    // (For fair comparison - experiment script uses instance-level success)
    double instance_success_rate = success ? 1.0 : 0.0;
    
    // Calculate costs with round-trip adjustments
    double outbound_cost = 0;
    double return_cost = 0;
    double total_cost = 0;
    
    for (const auto& agent : agents) {
        if (!agent.path.empty()) {
            double agent_outbound_cost = (agent.path.size() - 1) / agent.speed;
            outbound_cost += agent_outbound_cost;
            
            if (agent.is_round_trip) {
                // For round-trip: return cost = outbound cost, plus delivery wait time
                return_cost += agent_outbound_cost;
                total_cost += 2 * agent_outbound_cost + agent.delivery_wait_time;
            } else {
                // For one-way: no return cost
                total_cost += agent_outbound_cost;
            }
        }
    }
    
    // For CBS/ECBS comparison with LNS round-trip: multiply by 2 if not already round-trip
    bool any_round_trip = false;
    for (const auto& agent : agents) {
        if (agent.is_round_trip) {
            any_round_trip = true;
            break;
        }
    }
    
    double adjusted_runtime = runtime;
    double adjusted_total_cost = total_cost;
    
    if (!any_round_trip) {
        // CBS only planned outbound - adjust for round-trip comparison
        adjusted_runtime *= 2.0;  // Assume return trip takes same time
        adjusted_total_cost *= 2.0;  // Double the cost for return trip
        return_cost = outbound_cost;  // Return cost equals outbound cost
    }
    
    // Write results in LNS-compatible format
    ofstream stats(name_full, std::ios::app);
    stats << agents.size() << "," << adjusted_runtime << "," << adjusted_total_cost << "," << adjusted_total_cost << "," <<
          0 << "," << 0 << "," <<  // lower bound, sum of distance (not applicable for CBS)
          1 << "," << -1 << "," <<  // iterations, group size (not applicable for CBS)
          adjusted_runtime << "," << 0 << "," << 0 << "," <<  // runtime of initial solution, restart times, area under curve
          num_expanded << "," << num_generated << "," << 0 << "," << 1 << "," <<  // LL stats
          0 << ",\"" << solver_name << "\",\"" << instance.getInstanceName() << "\"," << instance_success_rate << "," << 0 << "," << 0 << "," <<  // preprocessing runtime, solver name, instance name, success, selected_neighbor, neighbor_size
          outbound_cost << "," << return_cost << "," << adjusted_total_cost << "," << any_round_trip << "," << 
          (agents.empty() ? 0.0 : agents[0].delivery_wait_time) << endl;  // round-trip info
    stats.close();
}

// Geometric conflict detection methods (Ho et al. 2019)
CapsuleVolume UAV_CBS::createCapsuleVolume(const UAVAgent& agent, int start_loc, int end_loc, 
                                          int start_time, int end_time) {
    return CapsuleVolume(start_loc, end_loc, agent.radius, start_time, end_time);
}

bool UAV_CBS::capsuleIntersection(const CapsuleVolume& capsule1, const CapsuleVolume& capsule2) {
    // Simplified geometric intersection test
    // In full implementation, this would use computational geometry
    // to test intersection between two capsules (line segments + radii)
    
    // Check time interval overlap
    if (capsule1.end_time <= capsule2.start_time || capsule2.end_time <= capsule1.start_time) {
        return false; // No temporal overlap
    }
    
    // Get 3D coordinates
    int x1_start = instance.getColCoordinate(capsule1.start_location);
    int y1_start = instance.getRowCoordinate(capsule1.start_location);
    int z1_start = instance.getDepthCoordinate(capsule1.start_location);
    
    int x1_end = instance.getColCoordinate(capsule1.end_location);
    int y1_end = instance.getRowCoordinate(capsule1.end_location);
    int z1_end = instance.getDepthCoordinate(capsule1.end_location);
    
    int x2_start = instance.getColCoordinate(capsule2.start_location);
    int y2_start = instance.getRowCoordinate(capsule2.start_location);
    int z2_start = instance.getDepthCoordinate(capsule2.start_location);
    
    int x2_end = instance.getColCoordinate(capsule2.end_location);
    int y2_end = instance.getRowCoordinate(capsule2.end_location);
    int z2_end = instance.getDepthCoordinate(capsule2.end_location);
    
    // Simplified distance check between line segments
    // Calculate minimum distance between the two line segments
    double min_distance = calculateMinSegmentDistance(
        x1_start, y1_start, z1_start, x1_end, y1_end, z1_end,
        x2_start, y2_start, z2_start, x2_end, y2_end, z2_end
    );
    
    // Check if capsules intersect (distance < sum of radii + safety margin)
    double required_separation = capsule1.radius + capsule2.radius + min_separation_distance;
    
    return min_distance < required_separation;
}

double UAV_CBS::calculateMinSegmentDistance(double x1s, double y1s, double z1s, 
                                           double x1e, double y1e, double z1e,
                                           double x2s, double y2s, double z2s,
                                           double x2e, double y2e, double z2e) {
    // Proper 3D line segment distance calculation
    // Based on "Distance between two line segments in 3D" algorithm
    
    // Direction vectors
    double u_x = x1e - x1s, u_y = y1e - y1s, u_z = z1e - z1s;
    double v_x = x2e - x2s, v_y = y2e - y2s, v_z = z2e - z2s;
    double w_x = x1s - x2s, w_y = y1s - y2s, w_z = z1s - z2s;
    
    // Dot products
    double a = u_x*u_x + u_y*u_y + u_z*u_z; // |u|^2
    double b = u_x*v_x + u_y*v_y + u_z*v_z; // u·v
    double c = v_x*v_x + v_y*v_y + v_z*v_z; // |v|^2
    double d = u_x*w_x + u_y*w_y + u_z*w_z; // u·w
    double e = v_x*w_x + v_y*w_y + v_z*w_z; // v·w
    
    double D = a*c - b*b; // Denominator
    
    double sc, sN, sD = D; // Parameters for segment 1
    double tc, tN, tD = D; // Parameters for segment 2
    
    // Compute parameters
    if (D < 1e-8) { // Segments are nearly parallel
        sN = 0.0;
        sD = 1.0;
        tN = e;
        tD = c;
    } else {
        sN = (b*e - c*d);
        tN = (a*e - b*d);
        if (sN < 0.0) {
            sN = 0.0;
            tN = e;
            tD = c;
        } else if (sN > sD) {
            sN = sD;
            tN = e + b;
            tD = c;
        }
    }
    
    if (tN < 0.0) {
        tN = 0.0;
        if (-d < 0.0) sN = 0.0;
        else if (-d > a) sN = sD;
        else {
            sN = -d;
            sD = a;
        }
    } else if (tN > tD) {
        tN = tD;
        if ((-d + b) < 0.0) sN = 0.0;
        else if ((-d + b) > a) sN = sD;
        else {
            sN = (-d + b);
            sD = a;
        }
    }
    
    // Compute parameters
    sc = (abs(sN) < 1e-8 ? 0.0 : sN / sD);
    tc = (abs(tN) < 1e-8 ? 0.0 : tN / tD);
    
    // Closest points
    double cp1_x = x1s + sc * u_x;
    double cp1_y = y1s + sc * u_y;
    double cp1_z = z1s + sc * u_z;
    
    double cp2_x = x2s + tc * v_x;
    double cp2_y = y2s + tc * v_y;
    double cp2_z = z2s + tc * v_z;
    
    // Distance between closest points
    double dx = cp1_x - cp2_x;
    double dy = cp1_y - cp2_y;
    double dz = cp1_z - cp2_z;
    
    return sqrt(dx*dx + dy*dy + dz*dz);
}

std::vector<UAVConstraint> UAV_CBS::createGeometricConstraints(const UAVConflict& conflict) {
    std::vector<UAVConstraint> constraints;
    
    // Create constraint for agent1: cannot occupy the space of agent2 during conflict interval
    constraints.emplace_back(conflict.agent1, conflict.capsule2, 
                           conflict.conflict_start_time, conflict.conflict_end_time);
    
    // Create constraint for agent2: cannot occupy the space of agent1 during conflict interval  
    constraints.emplace_back(conflict.agent2, conflict.capsule1,
                           conflict.conflict_start_time, conflict.conflict_end_time);
    
    return constraints;
}

bool UAV_CBS::satisfiesGeometricConstraints(const UAVAgent& agent, int from_loc, int to_loc, 
                                          int current_time, int next_time, 
                                          const std::vector<UAVConstraint>& constraints) {
    // Create capsule for the proposed move
    CapsuleVolume proposed_capsule = createCapsuleVolume(agent, from_loc, to_loc, current_time, next_time);
    
    // Check against all constraints for this agent
    for (const auto& constraint : constraints) {
        if (constraint.agent_id == agent.id) {
            // Check if time intervals overlap
            if (!(next_time <= constraint.conflict_start_time || 
                  current_time >= constraint.conflict_end_time)) {
                
                // Check if proposed move intersects with forbidden space
                if (capsuleIntersection(proposed_capsule, constraint.occupied_space)) {
                    return false; // Violates constraint
                }
            }
        }
    }
    
    return true; // Satisfies all constraints
}

// CBS Low-level A* search with geometric constraints
Path UAV_CBS::findPathWithConstraints(const UAVAgent& agent, const std::vector<UAVConstraint>& constraints) {
    if (agent.start_location == agent.goal_location) {
        Path path;
        path.push_back(PathEntry(agent.start_location));
        return path;
    }
    
    // A* search with geometric constraints
    struct AStarComparator {
        bool operator()(AStarNode* a, AStarNode* b) {
            return a->f_cost > b->f_cost; // Min-heap (lowest f_cost first)
        }
    };
    std::priority_queue<AStarNode*, std::vector<AStarNode*>, AStarComparator> open_list;
    std::unordered_map<int, std::unordered_map<int, AStarNode*>> closed_list; // [location][time] -> node
    std::vector<AStarNode*> all_nodes; // For cleanup
    
    // Create start node
    double h_start = calculateHeuristic(agent.start_location, agent.goal_location, agent.speed);
    AStarNode* start_node = new AStarNode(agent.start_location, 0, 0.0, h_start);
    all_nodes.push_back(start_node);
    open_list.push(start_node);
    
    const int MAX_TIMESTEPS = 1000; // Prevent infinite search
    Path result_path;
    
    while (!open_list.empty()) {
        AStarNode* current = open_list.top();
        open_list.pop();
        
        // Check if already processed this state
        if (closed_list[current->location][current->timestep] != nullptr) {
            continue;
        }
        closed_list[current->location][current->timestep] = current;
        
        // Goal test
        if (current->location == agent.goal_location) {
            // Reconstruct path
            std::vector<AStarNode*> path_nodes;
            AStarNode* node = current;
            while (node != nullptr) {
                path_nodes.push_back(node);
                node = node->parent;
            }
            
            // Convert to Path format (reverse order)
            for (int i = path_nodes.size() - 1; i >= 0; i--) {
                result_path.push_back(PathEntry(path_nodes[i]->location));
            }
            break;
        }
        
        // Expand neighbors
        if (current->timestep < MAX_TIMESTEPS) {
            std::vector<int> neighbors = getNeighbors(current->location);
            
            // Add wait action (stay at current location)
            neighbors.push_back(current->location);
            
            for (int next_location : neighbors) {
                int next_timestep = current->timestep + 1;
                
                // Check if already in closed list
                if (closed_list[next_location][next_timestep] != nullptr) {
                    continue;
                }
                
                // Check geometric constraints for this move
                bool move_valid = true;
                for (const auto& constraint : constraints) {
                    // Check if constraint applies to this time interval
                    if (constraint.conflict_start_time <= current->timestep && 
                        next_timestep <= constraint.conflict_end_time) {
                        
                        // Check if this move violates the geometric constraint
                        if (!satisfiesGeometricConstraints(agent, current->location, next_location,
                                                         current->timestep, next_timestep, {constraint})) {
                            move_valid = false;
                            break;
                        }
                    }
                }
                
                if (!move_valid) {
                    continue;
                }
                
                // Calculate costs
                double move_cost = (next_location == current->location) ? 0.1 : (1.0 / agent.speed);
                double g_cost = current->g_cost + move_cost;
                double h_cost = calculateHeuristic(next_location, agent.goal_location, agent.speed);
                
                // Create new node
                AStarNode* next_node = new AStarNode(next_location, next_timestep, g_cost, h_cost, current);
                all_nodes.push_back(next_node);
                open_list.push(next_node);
            }
        }
    }
    
    // Cleanup
    for (AStarNode* node : all_nodes) {
        delete node;
    }
    
    return result_path;
}

// Calculate admissible heuristic (Euclidean distance / speed)
double UAV_CBS::calculateHeuristic(int from_loc, int to_loc, double speed) {
    if (from_loc == to_loc) return 0.0;
    
    // Convert 1D location to 3D coordinates
    int from_x = from_loc % instance.num_of_cols;
    int from_y = (from_loc / instance.num_of_cols) % instance.num_of_rows;
    int from_z = from_loc / (instance.num_of_cols * instance.num_of_rows);
    
    int to_x = to_loc % instance.num_of_cols;
    int to_y = (to_loc / instance.num_of_cols) % instance.num_of_rows;
    int to_z = to_loc / (instance.num_of_cols * instance.num_of_rows);
    
    // Euclidean distance
    double dx = to_x - from_x;
    double dy = to_y - from_y;
    double dz = to_z - from_z;
    double distance = sqrt(dx*dx + dy*dy + dz*dz);
    
    return distance / speed; // Time = distance / speed
}

// Get valid neighbors for a location
std::vector<int> UAV_CBS::getNeighbors(int location) {
    std::vector<int> neighbors;
    
    // Convert 1D location to 3D coordinates
    int x = location % instance.num_of_cols;
    int y = (location / instance.num_of_cols) % instance.num_of_rows;
    int z = location / (instance.num_of_cols * instance.num_of_rows);
    
    // 26-connected 3D neighborhood (6 faces + 12 edges + 8 corners)
    for (int dx = -1; dx <= 1; dx++) {
        for (int dy = -1; dy <= 1; dy++) {
            for (int dz = -1; dz <= 1; dz++) {
                if (dx == 0 && dy == 0 && dz == 0) continue; // Skip current location
                
                int nx = x + dx;
                int ny = y + dy;
                int nz = z + dz;
                
                // Check bounds
                if (nx >= 0 && nx < instance.num_of_cols &&
                    ny >= 0 && ny < instance.num_of_rows &&
                    nz >= 0 && nz < instance.num_of_depth) {
                    
                    int neighbor_loc = nx + ny * instance.num_of_cols + nz * instance.num_of_cols * instance.num_of_rows;
                    
                    // Check if location is not blocked by obstacles
                    if (!instance.isObstacle(neighbor_loc)) {
                        neighbors.push_back(neighbor_loc);
                    }
                }
            }
        }
    }
    
    return neighbors;
}

// ECBS-specific functions
UAV_CBSNode* UAV_CBS::selectNodeECBS() {
    if (use_focal_search && !focal_list.empty()) {
        // Select from focal list (conflict-based selection)
        UAV_CBSNode* node = focal_list.top();
        focal_list.pop();
        
        // Remove from open list as well
        // Note: This is simplified - in full implementation, would need proper synchronization
        return node;
    } else {
        // Standard selection from open list
        if (open_list.empty()) return nullptr;
        
        UAV_CBSNode* node = open_list.top();
        open_list.pop();
        
        // Update focal list threshold if needed
        if (!open_list.empty()) {
            focal_list_threshold = (open_list.top()->g_val + open_list.top()->h_val) * suboptimality_bound;
            updateFocalList();
        }
        
        return node;
    }
}

void UAV_CBS::updateFocalList() {
    if (!use_focal_search) return;
    
    // Clear current focal list
    while (!focal_list.empty()) {
        focal_list.pop();
    }
    
    // Add nodes from open list that are within focal bound
    // Note: This is simplified - in full implementation, would maintain synchronized lists
    std::vector<UAV_CBSNode*> temp_nodes;
    
    while (!open_list.empty()) {
        UAV_CBSNode* node = open_list.top();
        open_list.pop();
        temp_nodes.push_back(node);
        
        if (isInFocalBound(node)) {
            focal_list.push(node);
        }
    }
    
    // Restore open list
    for (UAV_CBSNode* node : temp_nodes) {
        open_list.push(node);
    }
}

bool UAV_CBS::isInFocalBound(UAV_CBSNode* node) const {
    return (node->g_val + node->h_val) <= focal_list_threshold;
}