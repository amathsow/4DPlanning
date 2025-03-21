#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <sstream>
#include <tuple>
#include <cmath>
#include <algorithm>
#include <unordered_map>
#include <set>
#include <regex>

// Structure to store agent properties
struct AgentInfo {
    double radius;
    double speed;
    double start_time;
    
    AgentInfo(double r = 0.5, double s = 1.0, double st = 0.0) 
        : radius(r), speed(s), start_time(st) {}
};

// Structure to represent a path step
struct PathStep {
    size_t location;
    std::tuple<double, double, double> coordinates;
    
    PathStep(size_t loc = 0, std::tuple<double, double, double> coords = std::make_tuple(0, 0, 0))
        : location(loc), coordinates(coords) {}
};

// Path representation
typedef std::vector<PathStep> Path;

// Function to convert location ID to 3D coordinates 
std::tuple<double, double, double> locationToCoords(int x, int y, int z) {
    return std::make_tuple(x, y, z);
}

// Function to convert location coordinates to location ID
size_t coordsToLocation(int x, int y, int z, size_t num_cols, size_t num_rows) {
    return z * (num_cols * num_rows) + y * num_cols + x;
}

// Function to check if two agents collide geometrically
bool hasGeometricCollision(
    const std::tuple<double, double, double>& pos1, 
    const std::tuple<double, double, double>& pos2,
    double radius1, double radius2, double safety_distance) {
    
    // Calculate the distance between agent positions
    double dx = std::get<0>(pos1) - std::get<0>(pos2);
    double dy = std::get<1>(pos1) - std::get<1>(pos2);
    double dz = std::get<2>(pos1) - std::get<2>(pos2);
    
    double distance_squared = dx*dx + dy*dy + dz*dz;
    
    // Minimum required separation
    double min_separation = radius1 + radius2 + safety_distance;
    
    // Check if the agents are too close
    return distance_squared <= min_separation * min_separation;
}

// Parse location coordinates from a string like "(x,y,z)"
std::tuple<int, int, int> parseCoordinates(const std::string& coord_str) {
    // Extract the coordinates using regex
    std::regex coord_regex("\\(([0-9]+),([0-9]+),([0-9]+)\\)");
    std::smatch matches;
    
    if (std::regex_search(coord_str, matches, coord_regex) && matches.size() == 4) {
        int x = std::stoi(matches[1].str());
        int y = std::stoi(matches[2].str());
        int z = std::stoi(matches[3].str());
        return std::make_tuple(x, y, z);
    }
    
    // Default coordinates if parsing fails
    return std::make_tuple(0, 0, 0);
}

// Function to load paths from a file
std::vector<Path> loadPaths(const std::string& filename, size_t num_cols, size_t num_rows, size_t num_depth, 
                           std::vector<AgentInfo>& agent_info) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Could not open file: " << filename << std::endl;
        return {};
    }
    
    std::vector<Path> paths;
    std::string line;
    
    // Agent ID pattern
    std::regex agent_pattern("Agent ([0-9]+) \\[Radius: ([0-9.]+), Speed: ([0-9.]+), Start Time: ([0-9.]+)\\]:(.*)");
    
    int agent_id = 0;
    while (std::getline(file, line)) {
        std::smatch matches;
        if (std::regex_search(line, matches, agent_pattern) && matches.size() == 6) {
            agent_id = std::stoi(matches[1].str());
            double radius = std::stod(matches[2].str());
            double speed = std::stod(matches[3].str());
            double start_time = std::stod(matches[4].str());
            
            // Make sure we have space for this agent
            if (agent_id >= paths.size()) {
                paths.resize(agent_id + 1);
                agent_info.resize(agent_id + 1);
            }
            
            // Parse the path
            std::string path_str = matches[5].str();
            std::vector<std::string> coords;
            
            // Split by "->"
            size_t pos = 0;
            std::string token;
            while ((pos = path_str.find("->")) != std::string::npos) {
                token = path_str.substr(0, pos);
                coords.push_back(token);
                path_str.erase(0, pos + 2);
            }
            // Add the last token if it's not empty
            if (!path_str.empty()) {
                coords.push_back(path_str);
            }
            
            // Process each coordinate
            Path& path = paths[agent_id];
            path.resize(coords.size());
            
            for (size_t i = 0; i < coords.size(); i++) {
                auto [x, y, z] = parseCoordinates(coords[i]);
                size_t location = coordsToLocation(x, y, z, num_cols, num_rows);
                path[i] = PathStep(location, std::make_tuple(x, y, z));
            }
            
            // Store agent info
            agent_info[agent_id] = AgentInfo(radius / 100.0, speed / 10.0, start_time); // Scale to reasonable sizes
        }
    }
    
    return paths;
}

int main(int argc, char** argv) {
    if (argc < 5) {
        std::cerr << "Usage: " << argv[0] << " <paths_file> <num_cols> <num_rows> <num_depth> [global_safety_distance]" << std::endl;
        return 1;
    }
    
    std::string paths_file = argv[1];
    size_t num_cols = std::stoul(argv[2]);
    size_t num_rows = std::stoul(argv[3]);
    size_t num_depth = std::stoul(argv[4]);
    double global_safety_distance = (argc > 5) ? std::stod(argv[5]) : 0.2;
    
    // Create agent info with default values
    std::vector<AgentInfo> agent_info;
    
    // Load paths
    std::cout << "Loading paths from " << paths_file << "..." << std::endl;
    auto paths = loadPaths(paths_file, num_cols, num_rows, num_depth, agent_info);
    
    if (paths.empty()) {
        std::cerr << "No paths loaded!" << std::endl;
        return 1;
    }
    
    std::cout << "Loaded " << paths.size() << " paths." << std::endl;
    
    // Print agent info
    std::cout << "Agent properties:" << std::endl;
    for (size_t i = 0; i < agent_info.size(); i++) {
        if (i < paths.size() && !paths[i].empty()) {
            std::cout << "  Agent " << i << ": Radius=" << agent_info[i].radius 
                      << ", Speed=" << agent_info[i].speed 
                      << ", Start Time=" << agent_info[i].start_time << std::endl;
        }
    }
    
    // Find the maximum path length
    size_t max_timesteps = 0;
    for (const auto& path : paths) {
        max_timesteps = std::max(max_timesteps, path.size());
    }
    
    std::cout << "Maximum path length: " << max_timesteps << " timesteps" << std::endl;
    
    // Simulate the paths and check for collisions
    int total_collisions = 0;
    std::set<std::pair<int, int>> colliding_pairs;
    
    std::cout << "Simulating paths and checking for geometric collisions..." << std::endl;
    
    for (size_t t = 0; t < max_timesteps; t++) {
        // Check all pairs of agents for collisions at this timestep
        for (size_t i = 0; i < paths.size(); i++) {
            // Check if agent i is active at this timestep based on start time
            size_t effective_time_i = (t >= agent_info[i].start_time) ? 
                                     (t - static_cast<size_t>(agent_info[i].start_time)) : 0;
                                     
            if (paths[i].empty() || effective_time_i >= paths[i].size()) continue; // Agent i has reached its goal or has no path
            
            // Get agent i's position
            auto pos_i = paths[i][effective_time_i].coordinates;
            
            for (size_t j = i + 1; j < paths.size(); j++) {
                // Check if agent j is active at this timestep based on start time
                size_t effective_time_j = (t >= agent_info[j].start_time) ? 
                                         (t - static_cast<size_t>(agent_info[j].start_time)) : 0;
                                        
                if (paths[j].empty() || effective_time_j >= paths[j].size()) continue; // Agent j has reached its goal or has no path
                
                // Get agent j's position
                auto pos_j = paths[j][effective_time_j].coordinates;
                
                // Scale radii and safety distance to match the environment scale
                double safety_distance = global_safety_distance;
                
                // Check for geometric collision
                if (hasGeometricCollision(
                        pos_i, pos_j, 
                        agent_info[i].radius, agent_info[j].radius, 
                        safety_distance)) {
                    total_collisions++;
                    colliding_pairs.insert(std::make_pair(i, j));
                    
                    std::cout << "Collision at timestep " << t << " between agents " << i << " and " << j << std::endl;
                    std::cout << "  Agent " << i << " at " << std::get<0>(pos_i) << "," << std::get<1>(pos_i) << "," << std::get<2>(pos_i) 
                              << " (radius=" << agent_info[i].radius << ")" << std::endl;
                    std::cout << "  Agent " << j << " at " << std::get<0>(pos_j) << "," << std::get<1>(pos_j) << "," << std::get<2>(pos_j)
                              << " (radius=" << agent_info[j].radius << ")" << std::endl;
                    std::cout << "  Distance: " << sqrt(pow(std::get<0>(pos_i) - std::get<0>(pos_j), 2) + 
                                                     pow(std::get<1>(pos_i) - std::get<1>(pos_j), 2) + 
                                                     pow(std::get<2>(pos_i) - std::get<2>(pos_j), 2)) << std::endl;
                    std::cout << "  Minimum required separation: " << (agent_info[i].radius + agent_info[j].radius + safety_distance) << std::endl;
                    std::cout << "  Agent " << i << " effective timestep: " << effective_time_i << " (start time: " << agent_info[i].start_time << ")" << std::endl;
                    std::cout << "  Agent " << j << " effective timestep: " << effective_time_j << " (start time: " << agent_info[j].start_time << ")" << std::endl;
                }
            }
        }
    }
    
    std::cout << "Simulation complete." << std::endl;
    std::cout << "Total geometric collisions: " << total_collisions << std::endl;
    std::cout << "Number of colliding agent pairs: " << colliding_pairs.size() << std::endl;
    
    if (total_collisions == 0) {
        std::cout << "SUCCESS: No geometric collisions detected!" << std::endl;
    } else {
        std::cout << "WARNING: Geometric collisions detected!" << std::endl;
        
        // Print out the colliding agent pairs
        std::cout << "Colliding agent pairs:" << std::endl;
        for (const auto& pair : colliding_pairs) {
            std::cout << "  Agents " << pair.first << " and " << pair.second << std::endl;
        }
    }
    
    return 0;
} 