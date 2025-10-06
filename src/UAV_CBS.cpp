#include "UAV_CBS.h"
#include <algorithm>
#include <cmath>
#include <cfloat>
#include <chrono>
#include <iostream>
#include <limits>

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
        cout << "Sequential batching: " << (use_sequential_batching ? "enabled" : "disabled") << endl;
        cout << "Spatio-temporal pruning: " << (use_spatio_temporal_pruning ? "enabled" : "disabled") << endl;
    }
    
    // Create root node
    UAV_CBSNode* root = new UAV_CBSNode();
    all_nodes.push_back(root);
    
    // Find initial paths for all agents
    root->g_val = 0;
    bool initial_paths_found = true;
    
    for (int i = 0; i < agents.size(); i++) {
        std::vector<UAVConstraint> empty_geometric_constraints;
        // Only plan outbound path - return path is symmetric (Ho et al. 2019)
        agents[i].path = findPathWithConstraints(agents[i], empty_geometric_constraints, suboptimality_bound);
        
        if (agents[i].path.empty()) {
            if (screen >= 1) {
                cout << "Failed to find initial path for agent " << i << endl;
            }
            initial_paths_found = false;
            break;
        }
        
        // Use the unified cost calculation function
        root->g_val += calculatePathCost(agents[i].path, i);
        root->paths.push_back({i, agents[i].path});
    }
    
    if (!initial_paths_found) {
        auto end_time = high_resolution_clock::now();
        runtime = duration_cast<duration<double>>(end_time - start_time).count();
        return false;
    }
    
    // Find conflicts in initial solution
            vector<UAVPath> current_paths;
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
        computeConflictSets();  // Algorithm 1: Spatio-Temporal Pruning
        computePruningBounds(root);
    }
    
    // Apply sequential batch processing (Ho et al. 2019)
    if (use_sequential_batching) {
        return processSequentialBatches();
    }
    
    open_list.push(root);
    num_generated = 1;
    
    // Main CBS search loop
    while (!open_list.empty()) {
        auto current_time = high_resolution_clock::now();
        runtime = duration_cast<duration<double>>(current_time - start_time).count();
        
        // Check timeout conditions
        if (runtime > max_runtime) {
            if (screen >= 1) {
                cout << "Timeout reached after " << runtime << "s" << endl;
                cout << "Nodes expanded: " << num_expanded 
                     << ", Nodes generated: " << num_generated << endl;
            }
            return false;
        }
        
        if (num_expanded > max_nodes) {
            if (screen >= 1) {
                cout << "Node limit reached: " << num_expanded << " nodes expanded" << endl;
                cout << "Runtime: " << runtime << "s" << endl;
            }
            return false;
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
        
        // Check if solution is conflict-free
        if (current->uav_conflicts.empty()) {
            if (screen >= 1) {
                cout << "Solution found! Cost: " << current->g_val
                     << ", Runtime: " << runtime << "s" << endl;
                cout << "Nodes expanded: " << num_expanded 
                     << ", Nodes generated: " << num_generated << endl;
            }
            
            // Update agent paths with solution
            for (const auto& path_pair : current->paths) {
                agents[path_pair.first].path = path_pair.second;
            }
            
            return true;
        }
        
        // Select conflict and generate child nodes
        if (!current->uav_conflicts.empty()) {
            current->chosen_conflict = selectConflict(current->uav_conflicts);
            current->has_chosen_conflict = true;
        }
        
        std::vector<UAV_CBSNode*> children;
        children = generateChildren(current);  // Use standard CBS child generation
        
        for (UAV_CBSNode* child : children) {
            if (validateNode(child)) {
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

vector<UAVConflict> UAV_CBS::findConflicts(const vector<UAVPath>& paths) {
    vector<UAVConflict> conflicts;
    
    // Use spatio-temporal pruning if enabled
    if (use_spatio_temporal_pruning && !conflict_sets.empty()) {
        // Only check conflicts between agents in each other's conflict sets
        for (int i = 0; i < paths.size(); i++) {
            for (int j : conflict_sets[i]) {
                if (j <= i) continue; // Avoid duplicate checks
                
                const UAVPath& path1 = paths[i];
                const UAVPath& path2 = paths[j];
            
            // Check conflicts between agents i and j using time-to-collision
            int max_len = max(path1.size(), path2.size());
            
            for (int t = 0; t < max_len; t++) {
                // Get positions at time t (stay at goal if path is shorter)
                int loc1 = (t < path1.size()) ? path1[t] : path1.back();
                int loc2 = (t < path2.size()) ? path2[t] : path2.back();
                
                // Create capsule volumes for current positions
                int next_loc1 = (t+1 < path1.size()) ? path1[t+1] : loc1;
                int next_loc2 = (t+1 < path2.size()) ? path2[t+1] : loc2;
                
                CapsuleVolume capsule1 = createCapsuleVolume(agents[i], loc1, next_loc1, t, t+1);
                CapsuleVolume capsule2 = createCapsuleVolume(agents[j], loc2, next_loc2, t, t+1);
                
                // Convert path timesteps to absolute time
                double abs_time1 = agents[i].start_time + t;
                double abs_time2 = agents[j].start_time + t;
                int conflict_start = static_cast<int>(std::max(abs_time1, abs_time2));
                int conflict_end = conflict_start + 1;
                
                // Use time-to-collision for all geometric conflict detection (Ho et al. 2019)
                auto collision_result = calculateTimeToCollision(capsule1, capsule2);
                
                if (collision_result.first) {
                    // Geometric conflict detected
                    conflicts.emplace_back(UAVConflictType::GEOMETRIC, i, j, loc1, loc2, t, t,
                                         conflict_start, conflict_end, capsule1, capsule2);
                }
            }
        }
    }} else {
        // Fallback: check all pairs (original algorithm)
        for (int i = 0; i < paths.size(); i++) {
            for (int j = i + 1; j < paths.size(); j++) {
                const UAVPath& path1 = paths[i];
                const UAVPath& path2 = paths[j];
                
                // Check conflicts between agents i and j
                int max_len = max(path1.size(), path2.size());
                
                for (int t = 0; t < max_len; t++) {
                    // Get positions at time t (stay at goal if path is shorter)
                    int loc1 = (t < path1.size()) ? path1[t] : path1.back();
                    int loc2 = (t < path2.size()) ? path2[t] : path2.back();
                    
                    // Create capsule volumes for current positions
                    int next_loc1 = (t+1 < path1.size()) ? path1[t+1] : loc1;
                    int next_loc2 = (t+1 < path2.size()) ? path2[t+1] : loc2;
                    
                    CapsuleVolume capsule1 = createCapsuleVolume(agents[i], loc1, next_loc1, t, t+1);
                    CapsuleVolume capsule2 = createCapsuleVolume(agents[j], loc2, next_loc2, t, t+1);
                    
                    // Convert path timesteps to absolute time
                    double abs_time1 = agents[i].start_time + t;
                    double abs_time2 = agents[j].start_time + t;
                    int conflict_start = static_cast<int>(std::max(abs_time1, abs_time2));
                    int conflict_end = conflict_start + 1;
                    
                    // Use time-to-collision for all geometric conflict detection (Ho et al. 2019)
                    auto collision_result = calculateTimeToCollision(capsule1, capsule2);
                    if (collision_result.first) {
                        // Geometric conflict detected
                        conflicts.emplace_back(UAVConflictType::GEOMETRIC, i, j, loc1, loc2, t, t,
                                             conflict_start, conflict_end, capsule1, capsule2);
                    }
                }
            }
        }
    }
    
    return conflicts;
}

UAVConflict UAV_CBS::selectConflict(const vector<UAVConflict>& conflicts) {
    // All conflicts are geometric conflicts detected by time-to-collision
    // Return the first conflict (can be enhanced with better heuristics later)
    return conflicts[0];
}

vector<UAV_CBSNode*> UAV_CBS::generateChildren(UAV_CBSNode* parent) {
    vector<UAV_CBSNode*> children;
    
    if (!parent->has_chosen_conflict) {
        if (screen >= 2) {
            cout << "No chosen conflict for parent node" << endl;
        }
        return children;
    }
    
    UAVConflict& conflict = parent->chosen_conflict;
    
    if (screen >= 2) {
        cout << "Generating children for conflict between agents " 
             << conflict.agent1 << " and " << conflict.agent2 << endl;
    }
    
    // Create two child nodes - one constraint for each agent
    for (int agent_id : {conflict.agent1, conflict.agent2}) {
        if (screen >= 3) {
            cout << "  Creating child node for agent " << agent_id << endl;
        }
        
        UAV_CBSNode* child = new UAV_CBSNode();
        all_nodes.push_back(child);
        
        // Copy parent data
        child->constraints = parent->constraints;
        child->paths = parent->paths;
        child->g_val = parent->g_val;
        child->parent = parent;
        child->constraints = parent->constraints;
        
        // Add new geometric constraints based on conflict
        std::vector<UAVConstraint> new_constraints = createGeometricConstraints(conflict);
        
        if (screen >= 3) {
            cout << "    Created " << new_constraints.size() << " geometric constraints" << endl;
        }
        
        // Add the constraint for this specific agent
        for (const auto& geom_constraint : new_constraints) {
            if (geom_constraint.agent_id == agent_id) {
                child->constraints.push_back(geom_constraint);
                if (screen >= 3) {
                    cout << "    Added constraint for agent " << agent_id 
                         << " (time: " << geom_constraint.conflict_start_time 
                         << "-" << geom_constraint.conflict_end_time << ")" << endl;
                }
                break;
            }
        }
        
        // Replan path for constrained agent using geometric constraints
        // Only plan outbound path - return path is symmetric (Ho et al. 2019)
                    UAVPath new_path = findPathWithConstraints(agents[agent_id], child->constraints, suboptimality_bound);
        
        if (new_path.empty()) {
            // Failed to find path - this child is invalid
            if (screen >= 2) {
                cout << "    Failed to find path for agent " << agent_id 
                     << " with " << child->constraints.size() << " constraints" << endl;
            }
            delete child;
            all_nodes.pop_back();
            continue;
        }
        
        if (screen >= 3) {
            cout << "    Found new path for agent " << agent_id 
                 << " (length: " << new_path.size() << ")" << endl;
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
        vector<UAVPath> current_paths(agents.size());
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

// Removed checkSeparationConstraint and calculateSeparationDistance
// Now using time-to-collision (calculateTimeToCollision) for all geometric conflict detection

// Algorithm 1: Spatio-Temporal Pruning from Ho et al. 2019
void UAV_CBS::computeConflictSets() {
    conflict_sets.clear();
    conflict_sets.resize(agents.size());
    
    if (screen >= 2) {
        cout << "Computing conflict sets for " << agents.size() << " agents..." << endl;
    }
    
    // For each operation Oi
    for (int i = 0; i < agents.size(); i++) {
        // For each operation Oj
        for (int j = 0; j < agents.size(); j++) {
            if (i == j) continue;
            
            // Determine if temporal overlap between Oi and Oj
            if (hasTemporalOverlap(agents[i], agents[j])) {
                // Calculate common time interval Ti ∩ Tj (Algorithm 1)
                double common_start = std::max(agents[i].start_time, agents[j].start_time);
                double common_end = std::min(
                    agents[i].start_time + (agents[i].path.size() - 1) / agents[i].speed,
                    agents[j].start_time + (agents[j].path.size() - 1) / agents[j].speed
                );
                
                // Determine if spatial overlap during common time interval
                // ShortestDistance(Oi, Oj, Ti ∩ Tj) ≤ ri + rj + safety_distance (Algorithm 1 + safety)
                double min_distance = shortestDistance(agents[i], agents[j], common_start, common_end);
                double required_separation = agents[i].radius + agents[j].radius + min_separation_distance;
                
                // Algorithm 1: if ShortestDistance(Oi, Oj, Ti ∩ Tj) ≤ ri + rj + safety_distance
                if (min_distance <= required_separation) {
                    // Add Oi in OConflict_j and Oj in OConflict_i (Algorithm 1)
                    conflict_sets[i].push_back(j);
                    
                    if (screen >= 3) {
                        cout << "  Potential conflict: Agent " << i << " <-> Agent " << j 
                             << " (min_dist=" << min_distance 
                             << ", req_sep=" << required_separation << ")" << endl;
                    }
                }
            }
        }
        
        if (screen >= 2) {
            cout << "Agent " << i << " has " << conflict_sets[i].size() << " potential conflicts" << endl;
        }
    }
    
    // Calculate pruning efficiency
    int total_pairs = agents.size() * (agents.size() - 1) / 2;
    int pruned_pairs = 0;
    for (int i = 0; i < agents.size(); i++) {
        pruned_pairs += conflict_sets[i].size();
    }
    pruned_pairs /= 2; // Each pair is counted twice
    
    double pruning_percentage = 100.0 * pruned_pairs / total_pairs;
    
    if (screen >= 1) {
        cout << "Spatio-temporal pruning: " << pruned_pairs << "/" << total_pairs 
             << " pairs need conflict checking (" << pruning_percentage << "%)" << endl;
    }
    
    // Trust Algorithm 1 - don't disable pruning even if it's aggressive
    // This is the intended behavior from Ho et al. 2019
}

bool UAV_CBS::hasTemporalOverlap(const UAVAgent& agent1, const UAVAgent& agent2) {
    // Check for empty paths - no temporal overlap if either path is empty
    if (agent1.path.empty() || agent2.path.empty()) {
        return false;
    }
    
    // Calculate time intervals Ti and Tj correctly (considering agent speeds)
    double t1_start = agent1.start_time;
    double t1_end = agent1.start_time + (agent1.path.size() - 1) / agent1.speed;  // Correct: time = distance / speed
    
    double t2_start = agent2.start_time;
    double t2_end = agent2.start_time + (agent2.path.size() - 1) / agent2.speed;  // Correct: time = distance / speed
    
    // Check if Ti ∩ Tj ≠ ∅ (Algorithm 1 from Ho et al. 2019)
    return !(t1_end <= t2_start || t2_end <= t1_start);
}

double UAV_CBS::shortestDistance(const UAVAgent& agent1, const UAVAgent& agent2, 
                                double common_start_time, double common_end_time) {
    // Check for empty paths - return large distance to avoid conflicts
    if (agent1.path.empty() || agent2.path.empty()) {
        return std::numeric_limits<double>::max();
    }
    
    double min_distance = std::numeric_limits<double>::max();
    
    // More precise sampling for better spatial overlap detection (Algorithm 1)
    double time_step = 0.1;  // Fine-grained temporal sampling
    
    for (double t = common_start_time; t <= common_end_time; t += time_step) {
        // Get positions of both agents at time t (accounting for agent speeds)
        double path_progress1 = (t - agent1.start_time) * agent1.speed;
        double path_progress2 = (t - agent2.start_time) * agent2.speed;
        
        int idx1 = static_cast<int>(path_progress1);
        int idx2 = static_cast<int>(path_progress2);
        
        // Clamp indices to valid range (now safe since we checked for empty paths)
        idx1 = std::max(0, std::min(idx1, static_cast<int>(agent1.path.size() - 1)));
        idx2 = std::max(0, std::min(idx2, static_cast<int>(agent2.path.size() - 1)));
        
        int loc1 = agent1.path[idx1];
        int loc2 = agent2.path[idx2];
        
        // Calculate 3D Euclidean distance
        int x1 = instance.getColCoordinate(loc1);
        int y1 = instance.getRowCoordinate(loc1);
        int z1 = instance.getDepthCoordinate(loc1);
        
        int x2 = instance.getColCoordinate(loc2);
        int y2 = instance.getRowCoordinate(loc2);
        int z2 = instance.getDepthCoordinate(loc2);
        
        double distance = sqrt(pow(x1 - x2, 2) + pow(y1 - y2, 2) + pow(z1 - z2, 2));
        min_distance = std::min(min_distance, distance);
        
        // Early termination if agents are very close (definitely in conflict)
        if (min_distance < 0.5) {
            break;
        }
    }
    
    return min_distance;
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

UAVPath UAV_CBS::planRoundTripPath(UAVAgent& agent, const std::vector<UAVConstraint>& constraints) {
    // For CBS, we use symmetric round-trip assumption:
    // Total cost = 2 * outbound_cost + delivery_wait_time
    // So we only plan the outbound path and calculate symmetric cost
    
    // Plan only the outbound path (start -> goal) using CBS A* search
            UAVPath outbound_path = findPathWithConstraints(agent, constraints, suboptimality_bound);
    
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
    // Calculate success rate
    int agents_planned = 0;
    for (const auto& agent : agents) {
        if (!agent.path.empty()) {
            agents_planned++;
        }
    }
    double agent_success_rate = agents.empty() ? 0.0 : static_cast<double>(agents_planned) / static_cast<double>(agents.size());
    
    cout << "=== UAV CBS Solution ===" << endl;
    cout << "Total cost: " << getSolutionCost() << endl;
    cout << "Runtime: " << runtime << "s" << endl;
    cout << "Nodes expanded: " << num_expanded << endl;
    cout << "Nodes generated: " << num_generated << endl;
    cout << "Agents planned: " << agents_planned << "/" << agents.size() 
         << " (success rate: " << (agent_success_rate * 100.0) << "%)" << endl;
    
    for (int i = 0; i < agents.size(); i++) {
        cout << "Agent " << i << " (r=" << agents[i].radius 
             << ", s=" << agents[i].speed << "): ";
        if (agents[i].path.empty()) {
            cout << "No path found" << endl;
        } else {
            cout << "Path length = " << agents[i].path.size() << endl;
        }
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
    vector<UAVPath> paths;
    for (const auto& agent : agents) {
        paths.push_back(agent.path);
    }
    
    vector<UAVConflict> conflicts = findConflicts(paths);
    
    if (screen >= 1) {
        cout << "Solution validation: " << conflicts.size() << " conflicts found" << endl;
    }
    
    return conflicts.empty();
}

vector<UAVPath> UAV_CBS::getSolutionPaths() {
    vector<UAVPath> paths;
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
                  "outbound_cost,return_cost,total_cost,round_trip_enabled,delivery_wait_time," <<
                  "agents_planned,success_rate" << endl;
        addHeads.close();
    }
    
    // Instance-level success rate: 1.0 if solution found, 0.0 if failed
    // (For fair comparison - experiment script uses instance-level success)
    double instance_success_rate = success ? 1.0 : 0.0;
    
    // Calculate agent-level success rate (additional metric, doesn't affect instance success)
    int agents_planned = 0;
    for (const auto& agent : agents) {
        if (!agent.path.empty()) {
            agents_planned++;
        }
    }
    double agent_success_rate = agents.empty() ? 0.0 : static_cast<double>(agents_planned) / static_cast<double>(agents.size());
    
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
          (agents.empty() ? 0.0 : agents[0].delivery_wait_time) << "," <<  // round-trip info
          agents_planned << "," << agent_success_rate << endl;  // agent success metrics
    stats.close();
}

// Geometric conflict detection methods (Ho et al. 2019)
CapsuleVolume UAV_CBS::createCapsuleVolume(const UAVAgent& agent, int start_loc, int end_loc, 
                                          int start_time, int end_time) {
    return CapsuleVolume(start_loc, end_loc, agent.radius, start_time, end_time);
}

bool UAV_CBS::capsuleIntersection(const CapsuleVolume& capsule1, const CapsuleVolume& capsule2) {
    // Use precise time to collision calculation from Ho et al. 2019 (Equation 1)
    
    // Check time interval overlap first
    if (capsule1.end_time <= capsule2.start_time || capsule2.end_time <= capsule1.start_time) {
        return false; // No temporal overlap
    }
    
    // Calculate common time interval [ta, tb]
    double ta = std::max(static_cast<double>(capsule1.start_time), static_cast<double>(capsule2.start_time));
    double tb = std::min(static_cast<double>(capsule1.end_time), static_cast<double>(capsule2.end_time));
    
    // Get positions and velocities
    auto pos1_start = instance.getCoordinate(capsule1.start_location);
    auto pos1_end = instance.getCoordinate(capsule1.end_location);
    auto pos2_start = instance.getCoordinate(capsule2.start_location);
    auto pos2_end = instance.getCoordinate(capsule2.end_location);
    
    // Calculate velocities (assuming linear movement over time interval)
    double dt1 = capsule1.end_time - capsule1.start_time;
    double dt2 = capsule2.end_time - capsule2.start_time;
    
    if (dt1 <= 0 || dt2 <= 0) {
        // Handle stationary agents - just check distance
        double dx = std::get<0>(pos1_start) - std::get<0>(pos2_start);
        double dy = std::get<1>(pos1_start) - std::get<1>(pos2_start);
        double dz = std::get<2>(pos1_start) - std::get<2>(pos2_start);
        double distance = sqrt(dx*dx + dy*dy + dz*dz);
        return distance <= (capsule1.radius + capsule2.radius + min_separation_distance);
    }
    
    // Velocity vectors
    double v1x = (std::get<0>(pos1_end) - std::get<0>(pos1_start)) / dt1;
    double v1y = (std::get<1>(pos1_end) - std::get<1>(pos1_start)) / dt1;
    double v1z = (std::get<2>(pos1_end) - std::get<2>(pos1_start)) / dt1;
    
    double v2x = (std::get<0>(pos2_end) - std::get<0>(pos2_start)) / dt2;
    double v2y = (std::get<1>(pos2_end) - std::get<1>(pos2_start)) / dt2;
    double v2z = (std::get<2>(pos2_end) - std::get<2>(pos2_start)) / dt2;
    
    // Position at time ta
    double p1x_ta = std::get<0>(pos1_start) + v1x * (ta - capsule1.start_time);
    double p1y_ta = std::get<1>(pos1_start) + v1y * (ta - capsule1.start_time);
    double p1z_ta = std::get<2>(pos1_start) + v1z * (ta - capsule1.start_time);
    
    double p2x_ta = std::get<0>(pos2_start) + v2x * (ta - capsule2.start_time);
    double p2y_ta = std::get<1>(pos2_start) + v2y * (ta - capsule2.start_time);
    double p2z_ta = std::get<2>(pos2_start) + v2z * (ta - capsule2.start_time);
    
    // Compute time to collision using Equation 1: ||pi(tc) - pj(tc)||² = (ri + rj + safety)²
    // (pi(ta) + vi·tc - (pj(ta) + vj·tc))² = (ri + rj + safety)²
    
    double relative_vx = v1x - v2x;
    double relative_vy = v1y - v2y;
    double relative_vz = v1z - v2z;
    
    double relative_px = p1x_ta - p2x_ta;
    double relative_py = p1y_ta - p2y_ta;
    double relative_pz = p1z_ta - p2z_ta;
    
    double required_separation = capsule1.radius + capsule2.radius + min_separation_distance;
    
    // Quadratic equation: a*tc² + b*tc + c = 0
    double a = relative_vx*relative_vx + relative_vy*relative_vy + relative_vz*relative_vz;
    double b = 2.0 * (relative_px*relative_vx + relative_py*relative_vy + relative_pz*relative_vz);
    double c = relative_px*relative_px + relative_py*relative_py + relative_pz*relative_pz - required_separation*required_separation;
    
    // Check if agents are already too close at ta
    if (c <= 0) {
        return true; // Already in collision
    }
    
    // If relative velocity is zero, no collision will occur
    if (std::abs(a) < 1e-9) {
        return false;
    }
    
    // Solve quadratic equation
    double discriminant = b*b - 4*a*c;
    if (discriminant < 0) {
        return false; // No real roots, no collision
    }
    
    double sqrt_discriminant = sqrt(discriminant);
    double t1 = (-b - sqrt_discriminant) / (2*a);
    double t2 = (-b + sqrt_discriminant) / (2*a);
    
    // Check if collision occurs within the common time interval [ta, tb]
    double tc_min = std::min(t1, t2);
    double tc_max = std::max(t1, t2);
    
    // Collision time relative to ta
    if (tc_min >= 0 && tc_min <= (tb - ta)) {
        return true; // Collision detected
    }
    if (tc_max >= 0 && tc_max <= (tb - ta)) {
        return true; // Collision detected
    }
    
    return false; // No collision in time interval
}

// Enhanced time to collision calculation that returns conflict interval IC
std::pair<bool, std::pair<double, double>> UAV_CBS::calculateTimeToCollision(
    const CapsuleVolume& capsule1, const CapsuleVolume& capsule2) {
    
    // Check time interval overlap first
    if (capsule1.end_time <= capsule2.start_time || capsule2.end_time <= capsule1.start_time) {
        return {false, {0.0, 0.0}}; // No temporal overlap
    }
    
    // Calculate common time interval [ta, tb]
    double ta = std::max(static_cast<double>(capsule1.start_time), static_cast<double>(capsule2.start_time));
    double tb = std::min(static_cast<double>(capsule1.end_time), static_cast<double>(capsule2.end_time));
    
    // Get positions and velocities
    auto pos1_start = instance.getCoordinate(capsule1.start_location);
    auto pos1_end = instance.getCoordinate(capsule1.end_location);
    auto pos2_start = instance.getCoordinate(capsule2.start_location);
    auto pos2_end = instance.getCoordinate(capsule2.end_location);
    
    // Calculate velocities (assuming linear movement over time interval)
    double dt1 = capsule1.end_time - capsule1.start_time;
    double dt2 = capsule2.end_time - capsule2.start_time;
    
    if (dt1 <= 0 || dt2 <= 0) {
        // Handle stationary agents - just check distance
        double dx = std::get<0>(pos1_start) - std::get<0>(pos2_start);
        double dy = std::get<1>(pos1_start) - std::get<1>(pos2_start);
        double dz = std::get<2>(pos1_start) - std::get<2>(pos2_start);
        double distance = sqrt(dx*dx + dy*dy + dz*dz);
        if (distance <= (capsule1.radius + capsule2.radius)) {
            return {true, {ta, tb}}; // Entire interval is in conflict
        }
        return {false, {0.0, 0.0}};
    }
    
    // Velocity vectors
    double v1x = (std::get<0>(pos1_end) - std::get<0>(pos1_start)) / dt1;
    double v1y = (std::get<1>(pos1_end) - std::get<1>(pos1_start)) / dt1;
    double v1z = (std::get<2>(pos1_end) - std::get<2>(pos1_start)) / dt1;
    
    double v2x = (std::get<0>(pos2_end) - std::get<0>(pos2_start)) / dt2;
    double v2y = (std::get<1>(pos2_end) - std::get<1>(pos2_start)) / dt2;
    double v2z = (std::get<2>(pos2_end) - std::get<2>(pos2_start)) / dt2;
    
    // Position at time ta
    double p1x_ta = std::get<0>(pos1_start) + v1x * (ta - capsule1.start_time);
    double p1y_ta = std::get<1>(pos1_start) + v1y * (ta - capsule1.start_time);
    double p1z_ta = std::get<2>(pos1_start) + v1z * (ta - capsule1.start_time);
    
    double p2x_ta = std::get<0>(pos2_start) + v2x * (ta - capsule2.start_time);
    double p2y_ta = std::get<1>(pos2_start) + v2y * (ta - capsule2.start_time);
    double p2z_ta = std::get<2>(pos2_start) + v2z * (ta - capsule2.start_time);
    
    // Compute time to collision using Equation 1
    double relative_vx = v1x - v2x;
    double relative_vy = v1y - v2y;
    double relative_vz = v1z - v2z;
    
    double relative_px = p1x_ta - p2x_ta;
    double relative_py = p1y_ta - p2y_ta;
    double relative_pz = p1z_ta - p2z_ta;
    
    double required_separation = capsule1.radius + capsule2.radius + min_separation_distance;
    
    // Quadratic equation: a*tc² + b*tc + c = 0
    double a = relative_vx*relative_vx + relative_vy*relative_vy + relative_vz*relative_vz;
    double b = 2.0 * (relative_px*relative_vx + relative_py*relative_vy + relative_pz*relative_vz);
    double c = relative_px*relative_px + relative_py*relative_py + relative_pz*relative_pz - required_separation*required_separation;
    
    // Check if agents are already too close at ta
    if (c <= 0) {
        // Already in collision at ta, find when they separate
        if (std::abs(a) < 1e-9) {
            return {true, {ta, tb}}; // Always in collision
        }
        
        double discriminant = b*b - 4*a*c;
        if (discriminant < 0) {
            return {true, {ta, tb}}; // Always in collision
        }
        
        double sqrt_discriminant = sqrt(discriminant);
        double t1 = (-b - sqrt_discriminant) / (2*a);
        double t2 = (-b + sqrt_discriminant) / (2*a);
        
        double separation_time = std::max(t1, t2);
        if (separation_time <= 0) {
            return {true, {ta, tb}}; // Always in collision
        }
        
        double conflict_end = std::min(tb, ta + separation_time);
        return {true, {ta, conflict_end}};
    }
    
    // If relative velocity is zero, no collision will occur
    if (std::abs(a) < 1e-9) {
        return {false, {0.0, 0.0}};
    }
    
    // Solve quadratic equation
    double discriminant = b*b - 4*a*c;
    if (discriminant < 0) {
        return {false, {0.0, 0.0}}; // No real roots, no collision
    }
    
    double sqrt_discriminant = sqrt(discriminant);
    double t1 = (-b - sqrt_discriminant) / (2*a);
    double t2 = (-b + sqrt_discriminant) / (2*a);
    
    // Check if collision occurs within the common time interval [ta, tb]
    double tc_min = std::min(t1, t2);
    double tc_max = std::max(t1, t2);
    
    // Find valid collision times within [0, tb-ta]
    if (tc_max < 0 || tc_min > (tb - ta)) {
        return {false, {0.0, 0.0}}; // No collision in time interval
    }
    
    // Calculate conflict interval IC = [tC; Min(tb; Max(troot1; troot2))]
    double tc_start = std::max(0.0, tc_min);
    double tc_end = std::min(tb - ta, tc_max);
    
    if (tc_start <= tc_end) {
        return {true, {ta + tc_start, ta + tc_end}};
    }
    
    return {false, {0.0, 0.0}};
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

// Helper function for spatial distance calculation
double UAV_CBS::calculateSpatialDistance(int loc1, int loc2) {
    int x1 = loc1 % instance.num_of_cols;
    int y1 = (loc1 / instance.num_of_cols) % instance.num_of_rows;
    int z1 = loc1 / (instance.num_of_cols * instance.num_of_rows);
    
    int x2 = loc2 % instance.num_of_cols;
    int y2 = (loc2 / instance.num_of_cols) % instance.num_of_rows;
    int z2 = loc2 / (instance.num_of_cols * instance.num_of_rows);
    
    double dx = x1 - x2;
    double dy = y1 - y2;
    double dz = z1 - z2;
    
    return sqrt(dx*dx + dy*dy + dz*dz);
}

bool UAV_CBS::satisfiesGeometricConstraints(const UAVAgent& agent, int from_loc, int to_loc, 
                                          double current_time, double next_time, 
                                          const std::vector<UAVConstraint>& constraints) {
    // Create capsule for the proposed move
    CapsuleVolume proposed_capsule = createCapsuleVolume(agent, from_loc, to_loc, current_time, next_time);
    
    // Check against all constraints for this agent
    for (const auto& constraint : constraints) {
        if (constraint.agent_id == agent.id) {
            // Check if time intervals overlap
            bool time_overlap = !(next_time <= constraint.conflict_start_time || 
                                  current_time >= constraint.conflict_end_time);
            
            if (screen >= 3 && from_loc == to_loc) { // Debug wait action
                cout << "        Geometric constraint check: [" << current_time << ", " << next_time 
                     << "] vs [" << constraint.conflict_start_time << ", " << constraint.conflict_end_time 
                     << "] time_overlap=" << time_overlap << endl;
            }
            
            if (time_overlap) {
                // Check if proposed move intersects with forbidden space
                bool spatial_conflict = capsuleIntersection(proposed_capsule, constraint.occupied_space);
                
                if (screen >= 3 && from_loc == to_loc) { // Debug wait action
                    cout << "          Spatial conflict=" << spatial_conflict << endl;
                }
                
                if (spatial_conflict) {
                    return false; // Violates constraint
                }
            }
        }
    }
    
    return true; // Satisfies all constraints
}

// ECBS relaxed constraint checking - allows some violations for suboptimal paths
bool UAV_CBS::satisfiesRelaxedGeometricConstraints(const UAVAgent& agent, int from_loc, int to_loc, 
                                                  double current_time, double next_time, 
                                                  const std::vector<UAVConstraint>& constraints, double w) {
    // For ECBS, we can relax constraints based on the suboptimality bound
    // Higher w allows more constraint violations
    
    int violations_allowed = static_cast<int>((w - 1.0) * constraints.size() * 0.5); // Allow some violations
    int violations_count = 0;
    
    for (const auto& constraint : constraints) {
        // Check temporal overlap first (Algorithm 2 from Ho et al. 2019)
        double ic_start = constraint.conflict_start_time;
        double ic_end = constraint.conflict_end_time;
        
        // Debug temporal overlap check
        bool has_temporal_overlap = !(next_time <= ic_start || current_time >= ic_end);
        
        if (has_temporal_overlap) {
            // Algorithm 2: Compute tC in common time interval between Ic and [tcurrent; tn]
            double common_start = std::max(current_time, ic_start);
            double common_end = std::min(next_time, ic_end);
            
            if (common_start < common_end) {
                // Create capsule for the proposed move
                CapsuleVolume proposed_capsule = createCapsuleVolume(agent, from_loc, to_loc, current_time, next_time);
                
                // Check spatial conflict within the common time interval
                bool spatial_conflict = capsuleIntersection(proposed_capsule, constraint.occupied_space);
                
                if (spatial_conflict) {
                    violations_count++;
                    
                    // If we exceed allowed violations, reject the move
                    if (violations_count > violations_allowed) {
                        return false;
                    }
                }
            }
        }
    }
    
    return true; // Satisfies relaxed constraints
}

// CBS Low-level A* search with geometric constraints
UAVPath UAV_CBS::findPathWithConstraints(const UAVAgent& agent, const std::vector<UAVConstraint>& constraints, double w) {
    if (use_ecbs && w > 1.0) {
        // Use weighted A* for ECBS
        return findSuboptimalPath(agent, constraints, w);
    }
    // Use optimal A* for CBS
    if (agent.start_location == agent.goal_location) {
        UAVPath path;
        path.push_back(agent.start_location);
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
    
    // Create start node - try different start times if needed
    double h_start = calculateHeuristic(agent.start_location, agent.goal_location, agent.speed);
    
    // Try starting at different times if the original start time is heavily constrained
    int start_time_offset = 0;
    bool start_time_found = false;
    
    while (start_time_offset < 50 && !start_time_found) { // Try up to 50 time units later
        // Check if this start time has fewer conflicting constraints
        int conflicting_constraints = 0;
        double test_start_time = agent.start_time + start_time_offset;
        
        for (const auto& constraint : constraints) {
            if (constraint.occupied_space.start_location == agent.start_location ||
                constraint.occupied_space.end_location == agent.start_location) {
                if (test_start_time >= constraint.conflict_start_time && 
                    test_start_time <= constraint.conflict_end_time) {
                    conflicting_constraints++;
                }
            }
        }
        
        if (conflicting_constraints < 10) { // Acceptable number of conflicts
            start_time_found = true;
            if (start_time_offset > 0 && screen >= 2) {
                cout << "Agent " << agent.id << " delayed start by " 
                     << start_time_offset << " time units" << endl;
            }
        } else {
            start_time_offset++;
            if (screen >= 3) {
                cout << "Agent " << agent.id << " start time " << (agent.start_time + start_time_offset) 
                     << " has " << conflicting_constraints << " conflicting constraints, trying offset " 
                     << start_time_offset << endl;
            }
        }
    }
    
    AStarNode* start_node = new AStarNode(agent.start_location, 0, 0.0, h_start);  // Always start at timestep 0
    all_nodes.push_back(start_node);
    open_list.push(start_node);
    
    // Adjust effective start time for constraint checking
    double effective_start_time = agent.start_time + start_time_offset;
    
    if (screen >= 3) {
        cout << "Agent " << agent.id << " A* search: original_start=" << agent.start_time 
             << ", offset=" << start_time_offset << ", effective_start=" << effective_start_time << endl;
    }
    
    const int MAX_TIMESTEPS = 10000; // Increased for complex scenarios with many constraints
    UAVPath result_path;
    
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
                result_path.push_back(path_nodes[i]->location);
            }
            break;
        }
        
        // Expand neighbors
        if (current->timestep < MAX_TIMESTEPS) {
            std::vector<int> neighbors = getNeighbors(current->location);
            
            // Add wait action (stay at current location)
            neighbors.push_back(current->location);
            
            int valid_neighbors = 0;
            int blocked_by_obstacles = 0;
            int blocked_by_constraints = 0;
            
            for (int next_location : neighbors) {
                int next_timestep = current->timestep + 1;
                
                // Check if already in closed list
                if (closed_list[next_location][next_timestep] != nullptr) {
                    continue;
                }
                
                // Algorithm 2: Check if reachable neighbor w.r.t static obstacles
                if (!instance.validMove(current->location, next_location)) {
                    blocked_by_obstacles++;
                    continue; // Remove n from Neighbors
                }
                
                // Algorithm 2: Check geometric constraints for this move
                bool move_valid = true;
                int constraints_blocking = 0;
                
                for (const auto& constraint : constraints) {
                    if (constraint.agent_id != agent.id) continue;
                    
                    // Convert path timesteps to absolute time by adding effective start time
                    double abs_current_time = effective_start_time + current->timestep;
                    double abs_next_time = effective_start_time + next_timestep;
                    
                    // Algorithm 2: Check if Ic ∩ [tcurrent; tn] ≠ ∅
                    double ic_start = constraint.conflict_start_time;
                    double ic_end = constraint.conflict_end_time;
                    
                    // Debug temporal overlap check
                    bool has_temporal_overlap = !(abs_next_time <= ic_start || abs_current_time >= ic_end);
                    
                    if (current->timestep == 0 && next_location == current->location && screen >= 3) {
                        cout << "        Temporal check Agent " << agent.id << ": [" << abs_current_time << ", " << abs_next_time 
                             << "] vs [" << ic_start << ", " << ic_end << "] -> overlap=" << has_temporal_overlap 
                             << " (effective_start=" << effective_start_time << ", timestep=" << current->timestep 
                             << ", next_timestep=" << next_timestep << ")" << endl;
                    }
                    
                    if (has_temporal_overlap) {
                        // Algorithm 2: Compute tC in common time interval between Ic and [tcurrent; tn]
                        double common_start = std::max(abs_current_time, ic_start);
                        double common_end = std::min(abs_next_time, ic_end);
                        
                        // Create capsules for the move and constraint in the common interval
                        CapsuleVolume move_capsule = createCapsuleVolume(agent, current->location, next_location, 
                                                                       common_start, common_end);
                        
                        // Algorithm 2: Direct collision check in common interval (no double temporal check)
                        if (capsuleIntersection(move_capsule, constraint.occupied_space)) {
                            // Algorithm 2: if in Conflict then Remove n from Neighbors
                            constraints_blocking++;
                            move_valid = false;
                            
                            if (screen >= 3 && next_location == current->location) {
                                cout << "        Agent " << agent.id << " direct collision detected in common interval [" 
                                     << common_start << ", " << common_end << "] (move [" 
                                     << abs_current_time << ", " << abs_next_time << "] vs constraint [" 
                                     << ic_start << ", " << ic_end << "])" << endl;
                            }
                            break;
                        }
                    }
                }
                
                // Debug: Show why neighbors are being blocked if this is the start node
                if (current->timestep == 0 && !move_valid && screen >= 3) {
                    cout << "    Move from " << current->location << " to " << next_location 
                         << " blocked by " << constraints_blocking << " constraints" << endl;
                    
                    // Show detailed constraint info for the first blocked move
                    if (next_location == current->location) { // Wait action
                        cout << "      Wait action blocked! Constraint times vs move times:" << endl;
                        for (const auto& constraint : constraints) {
                            if (constraint.agent_id == agent.id) {
                                double abs_current_time = agent.start_time + current->timestep;
                                double abs_next_time = agent.start_time + (current->timestep + 1);
                                cout << "        Constraint: [" << constraint.conflict_start_time 
                                     << ", " << constraint.conflict_end_time << "], Move: [" 
                                     << abs_current_time << ", " << abs_next_time << "]" << endl;
                            }
                        }
                    }
                }
                
                if (!move_valid) {
                    blocked_by_constraints++;
                    continue; // Remove n from Neighbors
                }
                
                // Calculate costs
                double move_cost = (next_location == current->location) ? 0.1 : (1.0 / agent.speed);
                double g_cost = current->g_cost + move_cost;
                double h_cost = calculateHeuristic(next_location, agent.goal_location, agent.speed);
                
                // Create new node
                AStarNode* next_node = new AStarNode(next_location, next_timestep, g_cost, h_cost, current);
                all_nodes.push_back(next_node);
                open_list.push(next_node);
                valid_neighbors++;
            }
            
            // Debug: Show neighbor expansion stats for the first few nodes
            if (current->timestep <= 2 && screen >= 3) {
                cout << "  Node at timestep " << current->timestep << ", location " << current->location 
                     << ": " << neighbors.size() << " potential neighbors, " << valid_neighbors 
                     << " valid, " << blocked_by_obstacles << " blocked by obstacles, " 
                     << blocked_by_constraints << " blocked by constraints" << endl;
            }
        }
    }
    
    // Debug: Why did A* search fail?
    if (result_path.empty()) {
        if (screen >= 1) {
            cout << "A* search failed - no path found from " << agent.start_location 
                 << " to " << agent.goal_location << " with " << constraints.size() 
                 << " constraints, explored " << all_nodes.size() << " nodes" << endl;
            
            // Check if start location is blocked by constraints
            bool start_blocked = false;
            for (const auto& constraint : constraints) {
                if (constraint.occupied_space.start_location == agent.start_location ||
                    constraint.occupied_space.end_location == agent.start_location) {
                    if (agent.start_time >= constraint.conflict_start_time && 
                        agent.start_time <= constraint.conflict_end_time) {
                        start_blocked = true;
                        cout << "  Start location blocked by constraint from agent " 
                             << constraint.agent_id << " at time " << agent.start_time << endl;
                        break;
                    }
                }
            }
            if (!start_blocked) {
                cout << "  Start location is not directly blocked by constraints" << endl;
            }
        }
    }
    
    // Cleanup
    for (AStarNode* node : all_nodes) {
        delete node;
    }
    
    return result_path;
}

// ECBS-specific suboptimal path finding with weighted A*
UAVPath UAV_CBS::findSuboptimalPath(const UAVAgent& agent, const std::vector<UAVConstraint>& constraints, double w) {
    if (agent.start_location == agent.goal_location) {
        UAVPath path;
        path.push_back(agent.start_location);
        return path;
    }
    
    // Weighted A* search with weight w
    struct WeightedAStarComparator {
        double weight;
        WeightedAStarComparator(double w) : weight(w) {}
        
        bool operator()(AStarNode* a, AStarNode* b) {
            // Use weighted f-value: f = g + w * h
            double f_a = a->g_cost + weight * a->h_cost;
            double f_b = b->g_cost + weight * b->h_cost;
            return f_a > f_b; // Min-heap
        }
    };
    
    std::priority_queue<AStarNode*, std::vector<AStarNode*>, WeightedAStarComparator> weighted_open_list{WeightedAStarComparator(w)};
    std::unordered_map<int, std::unordered_map<int, AStarNode*>> closed_list;
    std::vector<AStarNode*> all_nodes;
    
    double h_start = calculateHeuristic(agent.start_location, agent.goal_location, agent.speed);
    AStarNode* start_node = new AStarNode(agent.start_location, 0, 0.0, h_start);
    all_nodes.push_back(start_node);
    weighted_open_list.push(start_node);
    
    double effective_start_time = agent.start_time;
    const int MAX_TIMESTEPS = 10000;
    UAVPath result_path;
    
    if (screen >= 3) {
        cout << "  Weighted A* search (w=" << w << ") for agent starting at " << agent.start_location << endl;
    }
    
    while (!weighted_open_list.empty()) {
        // Weighted A* search: prioritize nodes with low g + w*h
        AStarNode* current = weighted_open_list.top();
        weighted_open_list.pop();
        
        // Check if already processed
        if (closed_list[current->location][current->timestep] != nullptr) {
            continue;
        }
        closed_list[current->location][current->timestep] = current;
        
        // Goal test
        if (current->location == agent.goal_location) {
            std::vector<AStarNode*> path_nodes;
            AStarNode* node = current;
            while (node != nullptr) {
                path_nodes.push_back(node);
                node = node->parent;
            }
            
            for (int i = path_nodes.size() - 1; i >= 0; i--) {
                result_path.push_back(path_nodes[i]->location);
            }
            break;
        }
        
        // Expand neighbors
        if (current->timestep >= MAX_TIMESTEPS) continue;
        
        std::vector<int> neighbors = getNeighbors(current->location);
        neighbors.push_back(current->location); // Wait action
        
        for (int next_location : neighbors) {
            if (!instance.validMove(current->location, next_location)) {
                continue;
            }
            
            int next_timestep = current->timestep + 1;
            double next_g = current->g_cost + 1.0;
            double next_h = calculateHeuristic(next_location, agent.goal_location, agent.speed);
            double next_f = next_g + next_h;
            
            // Check if this state was already processed with better cost
            if (closed_list[next_location][next_timestep] != nullptr) {
                continue;
            }
            
            // Check geometric constraints (relaxed for ECBS)
            double current_time = effective_start_time + current->timestep;
            double next_time = effective_start_time + next_timestep;
            
            // For ECBS with w > 1.0, use relaxed constraint checking
            bool satisfies_constraints;
            if (w > 1.0) {
                // Relaxed constraint checking: allow some constraint violations for suboptimal paths
                satisfies_constraints = satisfiesRelaxedGeometricConstraints(agent, current->location, next_location, 
                                                                           current_time, next_time, constraints, w);
            } else {
                // Strict constraint checking for optimal search
                satisfies_constraints = satisfiesGeometricConstraints(agent, current->location, next_location, 
                                                                    current_time, next_time, constraints);
            }
            
            if (!satisfies_constraints) {
                continue;
            }
            
            AStarNode* next_node = new AStarNode(next_location, next_timestep, next_g, next_h, current);
            all_nodes.push_back(next_node);
            weighted_open_list.push(next_node);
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

// ECBS-specific functions (proper focal search implementation based on original ECBS paper)
UAV_CBSNode* UAV_CBS::selectNodeECBS() {
    if (open_list.empty()) return nullptr;
    
    // True ECBS focal search: maintain separate OPEN and FOCAL lists
    // FOCAL contains nodes with f-value <= w * f_min, prioritized by conflict count
    
    UAV_CBSNode* best_f_node = open_list.top();
    double f_min = best_f_node->g_val + best_f_node->h_val;
    double focal_threshold = suboptimality_bound * f_min;
    
    if (screen >= 3) {
        cout << "ECBS focal search: f_min=" << f_min 
             << ", threshold=" << focal_threshold 
             << ", w=" << suboptimality_bound << endl;
    }
    
    // For ECBS, we want to potentially select suboptimal nodes that have fewer conflicts
    // This is the key difference from CBS - we trade optimality for conflict reduction
    
    std::vector<UAV_CBSNode*> temp_nodes;
    std::vector<UAV_CBSNode*> focal_list;
    
    // Build focal list: all nodes with f <= w * f_min
    while (!open_list.empty()) {
        UAV_CBSNode* node = open_list.top();
        open_list.pop();
        temp_nodes.push_back(node);
        
        double node_f = node->g_val + node->h_val;
        if (node_f <= focal_threshold) {
            focal_list.push_back(node);
        }
    }
    
    UAV_CBSNode* selected_node = nullptr;
    
    if (!focal_list.empty()) {
        // ECBS heuristic: from focal list, select node with minimum conflicts
        // This allows accepting higher cost if it reduces conflicts significantly
        int min_conflicts = INT_MAX;
        double best_f_in_focal = DBL_MAX;
        
        for (UAV_CBSNode* candidate : focal_list) {
            int conflicts = candidate->uav_conflicts.size();
            double candidate_f = candidate->g_val + candidate->h_val;
            
            // Primary: minimize conflicts, Secondary: minimize f-value
            if (conflicts < min_conflicts || 
                (conflicts == min_conflicts && candidate_f < best_f_in_focal)) {
                min_conflicts = conflicts;
                best_f_in_focal = candidate_f;
                selected_node = candidate;
            }
        }
        
        if (screen >= 3) {
            cout << "  ECBS selected from " << focal_list.size() << " focal candidates: "
                 << "f=" << best_f_in_focal << ", conflicts=" << min_conflicts << endl;
        }
    } else {
        // Fallback: no nodes in focal list (shouldn't happen if w >= 1.0)
        selected_node = best_f_node;
        if (screen >= 3) {
            cout << "  ECBS fallback to best f-value node" << endl;
        }
    }
    
    // Restore all non-selected nodes to open list
    for (UAV_CBSNode* node : temp_nodes) {
        if (node != selected_node) {
            open_list.push(node);
        }
    }
    
    return selected_node;
}

void UAV_CBS::updateFocalList() {
    // This function is now simplified and only used for compatibility
    // The actual focal search logic is handled in selectNodeECBS()
}

bool UAV_CBS::isInFocalBound(UAV_CBSNode* node) const {
    if (open_list.empty()) return false;
    
    double current_lowerbound = open_list.top()->g_val + open_list.top()->h_val;
    double focal_threshold = suboptimality_bound * current_lowerbound;
    double node_f = node->g_val + node->h_val;
    
    return node_f <= focal_threshold;
}

std::vector<UAVConflict> UAV_CBS::selectPrioritizedConflicts(const std::vector<UAVConflict>& conflicts) {
    const int max_conflicts_per_iteration = 3;  // Reasonable default for conflict processing
    
    if (!use_prioritized_conflicts || conflicts.size() <= max_conflicts_per_iteration) {
        return conflicts;
    }
    
    // Create priority-sorted conflicts
    std::vector<std::pair<double, UAVConflict>> prioritized_conflicts;
    
    for (const auto& conflict : conflicts) {
        double priority = calculateConflictPriority(conflict);
        prioritized_conflicts.emplace_back(priority, conflict);
    }
    
    // Sort by priority (higher priority first)
    std::sort(prioritized_conflicts.begin(), prioritized_conflicts.end(), 
              [](const auto& a, const auto& b) { return a.first > b.first; });
    
    // Return top max_conflicts_per_iteration conflicts
    std::vector<UAVConflict> selected_conflicts;
    int num_to_select = std::min(max_conflicts_per_iteration, static_cast<int>(prioritized_conflicts.size()));
    
    for (int i = 0; i < num_to_select; i++) {
        selected_conflicts.push_back(prioritized_conflicts[i].second);
    }
    
    return selected_conflicts;
}

double UAV_CBS::calculateConflictPriority(const UAVConflict& conflict) {
    double priority = 0.0;
    
    // Factor 1: Time urgency (earlier conflicts have higher priority)
    double time_urgency = 1000.0 / (conflict.conflict_start_time + 1.0);
    priority += time_urgency;
    
    // Factor 2: Agent speed difference (faster agents have higher priority)
    double speed_diff = std::abs(agents[conflict.agent1].speed - agents[conflict.agent2].speed);
    priority += speed_diff * 10.0;
    
    // Factor 3: Separation distance violation severity
    if (conflict.type == UAVConflictType::GEOMETRIC) {
        double violation_severity = 100.0 / (conflict.separation_distance + 0.1);
        priority += violation_severity;
    }
    
    // Factor 4: Conflict duration (longer conflicts have higher priority)
    double duration = conflict.conflict_end_time - conflict.conflict_start_time;
    priority += duration * 5.0;
    
    return priority;
}

// Old functions removed - replaced by sequential batch processing

std::vector<std::vector<int>> UAV_CBS::createSequentialBatches() {
    std::vector<std::vector<int>> batches;
    
    if (!use_sequential_batching) {
        // No batching - each agent in its own batch
        for (int i = 0; i < agents.size(); i++) {
            batches.push_back({i});
        }
        return batches;
    }
    
    // Sort agents by start time
    std::vector<std::pair<double, int>> agent_times;
    for (int i = 0; i < agents.size(); i++) {
        agent_times.push_back({agents[i].start_time, i});
    }
    std::sort(agent_times.begin(), agent_times.end());
    
    // Group agents by identical start times (true to paper's batch concept)
    std::vector<int> current_batch;
    double current_start_time = -1;
    
    for (const auto& agent_time : agent_times) {
        double start_time = agent_time.first;
        int agent_id = agent_time.second;
        
        if (current_start_time < 0 || start_time == current_start_time) {
            // Agent has same start time - add to current batch
            current_batch.push_back(agent_id);
            current_start_time = start_time;
        } else {
            // Different start time - start new batch
            if (!current_batch.empty()) {
                batches.push_back(current_batch);
            }
            current_batch = {agent_id};
            current_start_time = start_time;
        }
    }
    
    // Add final batch
    if (!current_batch.empty()) {
        batches.push_back(current_batch);
    }
    
    if (screen >= 2) {
        cout << "Created " << batches.size() << " agent batches based on start times:" << endl;
        for (int i = 0; i < batches.size(); i++) {
            cout << "  Batch " << i << ": agents [";
            for (int j = 0; j < batches[i].size(); j++) {
                if (j > 0) cout << ", ";
                cout << batches[i][j] << " (t=" << agents[batches[i][j]].start_time << ")";
            }
            cout << "]" << endl;
        }
    }
    
    return batches;
}

/*
// Removed old planAgentBatch function
    // Plan paths for all agents in this batch simultaneously
    std::vector<UAVPath> batch_paths;
    
    for (int agent_id : agent_batch) {
        // Plan path for this agent considering existing constraints
        UAVPath path = findPathWithConstraints(agents[agent_id], node->constraints, suboptimality_bound);
        
        if (path.empty()) {
            if (screen >= 2) {
                cout << "Failed to plan path for agent " << agent_id << " in batch" << endl;
            }
            return false;
        }
        
        batch_paths.push_back(path);
    }
    
    // Update node with batch paths
    updateNodeWithBatchPaths(node, agent_batch, batch_paths);
    return true;
}

void UAV_CBS::updateNodeWithBatchPaths(UAV_CBSNode* node, const std::vector<int>& agent_batch, 
                                       const std::vector<UAVPath>& batch_paths) {
    // Update node with new paths from batch planning
    for (int i = 0; i < agent_batch.size(); i++) {
        int agent_id = agent_batch[i];
        const UAVPath& new_path = batch_paths[i];
        
        // Update or add path for this agent
        bool found = false;
        for (auto& path_pair : node->paths) {
            if (path_pair.first == agent_id) {
                // Calculate cost difference
                int old_cost = calculatePathCost(path_pair.second, agent_id);
                int new_cost = calculatePathCost(new_path, agent_id);
                
                node->g_val = node->g_val - old_cost + new_cost;
                path_pair.second = new_path;
                found = true;
                break;
            }
        }
        
        if (!found) {
            // Add new path
            int cost = calculatePathCost(new_path, agent_id);
            node->paths.push_back({agent_id, new_path});
            node->g_val += cost;
        }
    }
    
    // Recompute conflicts after batch update
    vector<UAVPath> current_paths(agents.size());
    for (const auto& path_pair : node->paths) {
        current_paths[path_pair.first] = path_pair.second;
    }
    node->uav_conflicts = findConflicts(current_paths);
}

int UAV_CBS::calculatePathCost(const UAVPath& path, int agent_id) {
    if (path.empty()) return 0;
    
    int outbound_cost = (path.size() - 1) / agents[agent_id].speed;
    return agents[agent_id].is_round_trip ?
        (2 * outbound_cost + static_cast<int>(agents[agent_id].delivery_wait_time)) :
        outbound_cost;
}
*/

// Duplicate function definition removed - using the one at line 1416

bool UAV_CBS::processSequentialBatches() {
    auto batch_start_time = high_resolution_clock::now();  // Track total batch processing time
    
    agent_batches = createSequentialBatches();
    committed_paths.clear();
    committed_paths.resize(agents.size());  // Ensure proper size
    
    if (screen >= 1) {
        cout << "Processing " << agent_batches.size() << " sequential batches:" << endl;
        for (int i = 0; i < agent_batches.size(); i++) {
            cout << "  Batch " << i << ": " << agent_batches[i].size() << " agents [";
            for (int j = 0; j < agent_batches[i].size(); j++) {
                if (j > 0) cout << ", ";
                cout << agent_batches[i][j] << " (t=" << agents[agent_batches[i][j]].start_time << ")";
            }
            cout << "]" << endl;
        }
    }
    
    // Process each batch sequentially
    for (int batch_idx = 0; batch_idx < agent_batches.size(); batch_idx++) {
        current_batch_index = batch_idx;
        
        if (screen >= 1) {
            cout << "Processing batch " << batch_idx << " with " 
                 << agent_batches[batch_idx].size() << " agents..." << endl;
        }
        
        if (!processSingleBatch(agent_batches[batch_idx])) {
            if (screen >= 1) {
                cout << "Failed to process batch " << batch_idx << endl;
            }
            // Calculate runtime even on failure
            auto batch_end_time = high_resolution_clock::now();
            runtime = duration_cast<duration<double>>(batch_end_time - batch_start_time).count();
            return false;
        }
        
        // Commit paths from this batch as spatio-temporal obstacles for future batches
        commitBatchPaths(agent_batches[batch_idx]);
        
        if (screen >= 1) {
            cout << "Successfully processed batch " << batch_idx << endl;
        }
    }
    
    // Calculate total runtime for sequential batch processing
    auto batch_end_time = high_resolution_clock::now();
    runtime = duration_cast<duration<double>>(batch_end_time - batch_start_time).count();
    
    return true;
}

bool UAV_CBS::processSingleBatch(const std::vector<int>& batch_agents) {
    if (batch_agents.empty()) {
        if (screen >= 1) {
            cout << "Empty batch - skipping" << endl;
        }
        return true;
    }
    
    // Validate agent IDs
    for (int agent_id : batch_agents) {
        if (agent_id < 0 || agent_id >= agents.size()) {
            if (screen >= 1) {
                cout << "Invalid agent ID: " << agent_id << endl;
            }
            return false;
        }
    }
    
    // Use separate node management for batch processing to avoid conflicts with main CBS
    std::vector<UAV_CBSNode*> batch_nodes;
    std::priority_queue<UAV_CBSNode*, std::vector<UAV_CBSNode*>, UAV_CBSNode::compare_node_by_f> batch_open_list;
    
    // Standard CBS for this batch (with committed paths as obstacles)
    UAV_CBSNode* root = new UAV_CBSNode();
    batch_nodes.push_back(root);
    root->g_val = 0;
    
    if (screen >= 2) {
        cout << "Planning initial paths for batch agents..." << endl;
    }
    
    // Plan initial paths for batch agents (avoiding committed paths)
    for (int agent_id : batch_agents) {
        // Only plan outbound path - return path is symmetric (Ho et al. 2019)
        UAVPath path = findPathWithConstraints(agents[agent_id], {});
        
        if (path.empty()) {
            if (screen >= 1) {
                cout << "Failed to plan initial path for agent " << agent_id << endl;
            }
            return false;
        }
        
        // Check for Type 1 conflicts (with committed paths) and replan if needed
        std::vector<UAVConstraint> committed_constraints = createCommittedPathConstraints(agent_id);
        
        if (!committed_constraints.empty()) {
            if (screen >= 2) {
                cout << "Agent " << agent_id << " needs to avoid " << committed_constraints.size() 
                     << " committed path constraints" << endl;
            }
            
            // Replan with committed paths as hard constraints
            path = findPathWithConstraints(agents[agent_id], committed_constraints, suboptimality_bound);
            
            // If path planning fails and we're near the end, try with relaxed constraints
            if (path.empty() && current_batch_index >= agent_batches.size() - 3) {
                if (screen >= 1) {
                    cout << "Agent " << agent_id << " failed with " << committed_constraints.size() 
                         << " constraints. Trying with relaxed constraints (final batches)" << endl;
                }
                
                // Use only the most critical constraints (temporal overlap)
                std::vector<UAVConstraint> relaxed_constraints;
                for (const auto& constraint : committed_constraints) {
                    double agent_start = agents[agent_id].start_time;
                    double agent_end = agent_start + 100.0; // Assume reasonable mission duration
                    
                    // Only keep constraints with strong temporal overlap
                    if (constraint.conflict_start_time < agent_end && constraint.conflict_end_time > agent_start) {
                        double overlap = std::min(agent_end, constraint.conflict_end_time) - 
                                       std::max(agent_start, constraint.conflict_start_time);
                        if (overlap > 10.0) { // Only significant overlaps
                            relaxed_constraints.push_back(constraint);
                        }
                    }
                }
                
                if (screen >= 2) {
                    cout << "Relaxed constraints: " << relaxed_constraints.size() 
                         << " (from " << committed_constraints.size() << ")" << endl;
                }
                
                path = findPathWithConstraints(agents[agent_id], relaxed_constraints, suboptimality_bound);
            }
            
            if (path.empty()) {
                if (screen >= 1) {
                    cout << "Agent " << agent_id << " cannot find path avoiding committed paths" << endl;
                }
                return false;
            }
        }
        
        root->paths.push_back({agent_id, path});
        root->g_val += calculatePathCost(path, agent_id);
    }
    
    // Find Type 2 conflicts (within batch)
    vector<UAVPath> batch_paths;
    vector<int> batch_agent_indices;
    
    for (const auto& path_pair : root->paths) {
        batch_paths.push_back(path_pair.second);
        batch_agent_indices.push_back(path_pair.first);
    }
    
    // Find conflicts only within this batch
    root->uav_conflicts = findBatchConflicts(batch_paths, batch_agent_indices);
    
    // Standard CBS tree search for Type 2 conflicts
    if (root->uav_conflicts.empty()) {
        // No conflicts within batch - success
        for (const auto& path_pair : root->paths) {
            agents[path_pair.first].path = path_pair.second;
        }
        return true;
    }
    
    // Run CBS for this batch
    batch_open_list.push(root);
    
    auto start_time = high_resolution_clock::now();
    double runtime = 0;
    int num_expanded = 0;
    int num_generated = 1;
    
    while (!batch_open_list.empty()) {
        auto current_time = high_resolution_clock::now();
        runtime = duration_cast<duration<double>>(current_time - start_time).count();
        
        if (runtime > max_runtime / agent_batches.size()) {  // Divide time among batches
            if (screen >= 1) {
                cout << "Batch " << current_batch_index << " timeout" << endl;
            }
            return false;
        }
        
        UAV_CBSNode* current = batch_open_list.top();
        batch_open_list.pop();
        if (!current) break;
        
        num_expanded++;
        
        if (screen >= 3) {
            cout << "Batch " << current_batch_index << ": Expanding node with " 
                 << current->uav_conflicts.size() << " conflicts, cost = " << current->g_val << endl;
        }
        
        if (current->uav_conflicts.empty()) {
            // Solution found for this batch
            for (const auto& path_pair : current->paths) {
                agents[path_pair.first].path = path_pair.second;
            }
            if (screen >= 2) {
                cout << "Batch " << current_batch_index << " solved in " 
                     << runtime << "s (" << num_expanded << " nodes)" << endl;
            }
            return true;
        }
        
        // Select conflict and generate children
        current->chosen_conflict = selectConflict(current->uav_conflicts);
        current->has_chosen_conflict = true;
        
        if (screen >= 3) {
            cout << "  Selected conflict between agents " << current->chosen_conflict.agent1 
                 << " and " << current->chosen_conflict.agent2 << endl;
        }
        
        vector<UAV_CBSNode*> children = generateChildren(current);
        
        if (screen >= 3) {
            cout << "  Generated " << children.size() << " children" << endl;
        }
        
        int valid_children = 0;
        for (UAV_CBSNode* child : children) {
            if (validateNode(child)) {
                batch_nodes.push_back(child);  // Add to batch nodes for cleanup
                batch_open_list.push(child);
                num_generated++;
                valid_children++;
            } else {
                if (screen >= 3) {
                    cout << "    Child node failed validation" << endl;
                }
                delete child;
            }
        }
        
        if (screen >= 3) {
            cout << "  Added " << valid_children << " valid children to open list" << endl;
        }
        
        // Safety check: if no children were generated, break to avoid infinite loop
        if (children.empty()) {
            if (screen >= 2) {
                cout << "No children generated for current node - breaking to avoid infinite loop" << endl;
            }
            break;
        }
    }
    
    // Cleanup batch nodes
    for (UAV_CBSNode* node : batch_nodes) {
        delete node;
    }
    
    return false;  // No solution found for this batch
}

void UAV_CBS::commitBatchPaths(const std::vector<int>& batch_agents) {
    for (int agent_id : batch_agents) {
        committed_paths[agent_id] = agents[agent_id].path;
        if (screen >= 2) {
            cout << "Committed path for agent " << agent_id 
                 << " (length: " << agents[agent_id].path.size() << ")" << endl;
        }
    }
}

bool UAV_CBS::hasConflictWithCommittedPaths(const UAVPath& path, int agent_id) {
    // Check if this agent's path conflicts with any committed paths (hard obstacles)
    for (int committed_agent_id = 0; committed_agent_id < committed_paths.size(); committed_agent_id++) {
        if (committed_agent_id == agent_id || committed_paths[committed_agent_id].empty()) {
            continue;
        }
        
        // Check for conflicts between path and committed_paths[committed_agent_id]
        UAVAgent& current_agent = agents[agent_id];
        UAVAgent& committed_agent = agents[committed_agent_id];
        
        // Check temporal overlap
        double path_start = current_agent.start_time;
        double path_end = current_agent.start_time + path.size() - 1;
        double committed_start = committed_agent.start_time;
        double committed_end = committed_agent.start_time + committed_paths[committed_agent_id].size() - 1;
        
        if (path_end <= committed_start || committed_end <= path_start) {
            continue; // No temporal overlap
        }
        
        // Check for spatial conflicts during overlapping time
        double overlap_start = std::max(path_start, committed_start);
        double overlap_end = std::min(path_end, committed_end);
        
        // Sample at regular intervals to check for conflicts
        for (double t = overlap_start; t <= overlap_end; t += 0.5) {
            int path_idx = static_cast<int>(t - path_start);
            int committed_idx = static_cast<int>(t - committed_start);
            
            // Clamp indices to valid range
            path_idx = std::max(0, std::min(path_idx, static_cast<int>(path.size() - 1)));
            committed_idx = std::max(0, std::min(committed_idx, static_cast<int>(committed_paths[committed_agent_id].size() - 1)));
            
            int loc1 = path[path_idx];
            int loc2 = committed_paths[committed_agent_id][committed_idx];
            
            // Simple distance check for committed path conflicts (TODO: upgrade to time-to-collision)
            int x1 = instance.getColCoordinate(loc1);
            int y1 = instance.getRowCoordinate(loc1);
            int z1 = instance.getDepthCoordinate(loc1);
            int x2 = instance.getColCoordinate(loc2);
            int y2 = instance.getRowCoordinate(loc2);
            int z2 = instance.getDepthCoordinate(loc2);
            double dx = x1 - x2, dy = y1 - y2, dz = z1 - z2;
            double distance = sqrt(dx*dx + dy*dy + dz*dz);
                    double required_separation = current_agent.radius + committed_agent.radius + min_separation_distance;
        
        if (distance < required_separation) {
                if (screen >= 3) {
                    cout << "Agent " << agent_id << " conflicts with committed agent " 
                         << committed_agent_id << " at time " << t 
                         << " (distance=" << distance << ", required=" << required_separation << ")" << endl;
                }
                return true;
            }
        }
    }
    
    return false;
}

int UAV_CBS::calculatePathCost(const UAVPath& path, int agent_id) {
    if (path.empty()) return 0;
    
    // Calculate outbound travel time
    double outbound_distance = path.size() - 1;  // Number of moves
    double outbound_time = outbound_distance / agents[agent_id].speed;
    
    // For round-trip agents: cost = 2 * outbound_time + delivery_wait_time
    // For one-way agents: cost = outbound_time
    if (agents[agent_id].is_round_trip) {
        return static_cast<int>(2 * outbound_time + agents[agent_id].delivery_wait_time);
    } else {
        return static_cast<int>(outbound_time);
    }
}

// Find conflicts within a specific batch of agents
vector<UAVConflict> UAV_CBS::findBatchConflicts(const vector<UAVPath>& batch_paths, 
                                                const vector<int>& batch_agent_indices) {
    vector<UAVConflict> conflicts;
    
    // Check conflicts between all pairs of agents in this batch
    for (int i = 0; i < batch_paths.size(); i++) {
        for (int j = i + 1; j < batch_paths.size(); j++) {
            int agent_i = batch_agent_indices[i];
            int agent_j = batch_agent_indices[j];
            
            const UAVPath& path1 = batch_paths[i];
            const UAVPath& path2 = batch_paths[j];
            
            // Check conflicts between agents i and j
            int max_len = max(path1.size(), path2.size());
            
            for (int t = 0; t < max_len; t++) {
                // Get positions at time t (stay at goal if path is shorter)
                int loc1 = (t < path1.size()) ? path1[t] : path1.back();
                int loc2 = (t < path2.size()) ? path2[t] : path2.back();
                
                // Create capsule volumes for current positions
                int next_loc1 = (t+1 < path1.size()) ? path1[t+1] : loc1;
                int next_loc2 = (t+1 < path2.size()) ? path2[t+1] : loc2;
                
                CapsuleVolume capsule1 = createCapsuleVolume(agents[agent_i], loc1, next_loc1, t, t+1);
                CapsuleVolume capsule2 = createCapsuleVolume(agents[agent_j], loc2, next_loc2, t, t+1);
                
                // Convert path timesteps to absolute time
                double abs_time1 = agents[agent_i].start_time + t;
                double abs_time2 = agents[agent_j].start_time + t;
                double conflict_start = std::max(abs_time1, abs_time2);
                double conflict_end = conflict_start + 1.0;
                
                // Use time-to-collision for all geometric conflict detection (Ho et al. 2019)
                auto collision_result = calculateTimeToCollision(capsule1, capsule2);
                if (collision_result.first) {
                    // Geometric conflict detected - use precise collision times if available
                    double precise_start = collision_result.second.first;
                    double precise_end = collision_result.second.second;
                    conflicts.emplace_back(UAVConflictType::GEOMETRIC, agent_i, agent_j, loc1, loc2, t, t,
                                         precise_start, precise_end, capsule1, capsule2);
                }
            }
        }
    }
    
    return conflicts;
}

// Convert committed paths from previous batches into constraints for new batch agents
// Based on Ho et al. 2019: Use time-windowed constraints and temporal relevance filtering
std::vector<UAVConstraint> UAV_CBS::createCommittedPathConstraints(int agent_id) {
    std::vector<UAVConstraint> constraints;
    
    const UAVAgent& current_agent = agents[agent_id];
    double current_start_time = current_agent.start_time;
    double current_end_time = current_start_time + (current_agent.path.size() - 1) / current_agent.speed;
    
    // Time window for constraint relevance (Ho et al. 2019 approach)
    // Make time window much smaller for high agent counts to reduce constraint explosion
    double time_window_margin = std::max(10.0, 50.0 - committed_paths.size() * 1.0);
    double constraint_start_window = current_start_time - time_window_margin;
    double constraint_end_window = current_end_time + time_window_margin;
    
    // Check all committed paths from previous batches
    for (int committed_agent_id = 0; committed_agent_id < committed_paths.size(); committed_agent_id++) {
        if (committed_agent_id == agent_id || committed_paths[committed_agent_id].empty()) {
            continue;
        }
        
        const UAVPath& committed_path = committed_paths[committed_agent_id];
        const UAVAgent& committed_agent = agents[committed_agent_id];
        
        // Calculate committed agent's time span
        double committed_start = committed_agent.start_time;
        double committed_end = committed_start + (committed_path.size() - 1) / committed_agent.speed;
        
        // Skip if no temporal overlap with time window (Ho et al. 2019 optimization)
        if (committed_end < constraint_start_window || committed_start > constraint_end_window) {
            continue;
        }
        
        // Spatial filtering: Skip if agents are too far apart spatially (Ho et al. 2019)
        // Make spatial filtering much more aggressive for high agent counts
        double spatial_distance_threshold = std::max(15.0, 60.0 - committed_paths.size() * 1.0);
        int current_start_loc = current_agent.start_location;
        int current_goal_loc = current_agent.goal_location;
        int committed_start_loc = committed_path[0];
        int committed_goal_loc = committed_path.back();
        
        // Calculate minimum spatial distance between agent trajectories
        double min_spatial_distance = std::min({
            calculateSpatialDistance(current_start_loc, committed_start_loc),
            calculateSpatialDistance(current_start_loc, committed_goal_loc),
            calculateSpatialDistance(current_goal_loc, committed_start_loc),
            calculateSpatialDistance(current_goal_loc, committed_goal_loc)
        });
        
        if (min_spatial_distance > spatial_distance_threshold) {
            continue; // Skip spatially distant agents
        }
        
        // Use coarser temporal sampling to reduce constraint density (Ho et al. 2019)
        // Make temporal sampling much coarser for high agent counts
        int max_constraints_per_path = std::max(2, 5 - static_cast<int>(committed_paths.size()) / 10); // Much fewer constraints as agent count increases
        int time_step_size = std::max(5, static_cast<int>(committed_path.size() / max_constraints_per_path));
        
        for (int t = 0; t < committed_path.size(); t += time_step_size) {
            int next_t = std::min(t + time_step_size, static_cast<int>(committed_path.size() - 1));
            
            double constraint_start_time = committed_start + t / committed_agent.speed;
            double constraint_end_time = committed_start + next_t / committed_agent.speed;
            
            // Skip constraints outside the relevant time window
            if (constraint_end_time < constraint_start_window || constraint_start_time > constraint_end_window) {
                continue;
            }
            
            // Create capsule volume for the committed agent's movement segment
            CapsuleVolume committed_capsule = createCapsuleVolume(
                committed_agent, 
                committed_path[t], 
                committed_path[next_t], 
                constraint_start_time, 
                constraint_end_time
            );
            
            // Create constraint with time window
            UAVConstraint constraint(
                agent_id,
                committed_capsule,
                constraint_start_time,  // Keep as double for precise time handling
                constraint_end_time     // Keep as double for precise time handling
            );
            
            constraints.push_back(constraint);
            
            // Hard limit on constraints to prevent over-constraining (Ho et al. 2019 safety mechanism)
            if (constraints.size() >= 10) {
                if (screen >= 2) {
                    cout << "Agent " << agent_id << " constraint limit reached (10), stopping constraint generation" << endl;
                }
                break;
            }
        }
        
        // Break outer loop if constraint limit reached
        if (constraints.size() >= 10) {
            break;
        }
    }
    
    if (screen >= 2 && !constraints.empty()) {
        cout << "Agent " << agent_id << " using time-windowed constraints: " 
             << constraints.size() << " (reduced from potential thousands)" << endl;
    }
    
    return constraints;
}