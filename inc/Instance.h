#pragma once
#include "common.h"
// Currently works for 3D voxel grids
class Instance
{
public:
    int num_of_cols; // height (y-dimension)
    int num_of_rows; // width (x-dimension)
    int num_of_depth; // depth (z-dimension)
    int map_size;
    
    Instance() = default;
    Instance(const string& map_fname, const string& agent_fname, 
        int num_of_agents = 0, int num_of_rows = 0, int num_of_cols = 0, int num_of_depth = 0,
        int num_of_obstacles = 0, int warehouse_width = 0);
    
    void printAgents() const;
    string getMapFile() const { return map_fname; }
    vector<int> getStarts() const { return start_locations; }
    vector<int> getGoals() const { return goal_locations; }
    
    inline bool isObstacle(int loc) const { return my_map[loc]; }
    
    inline bool validMove(int curr, int next) const
    {
        if (next < 0 || next >= map_size)
            return false;
        if (my_map[next])
            return false;
        
        // Check for diagonal moves and prevent corner cutting
        if (curr != next) {
            int x1, y1, z1, x2, y2, z2;
            tie(x1, y1, z1) = getCoordinate(curr);
            tie(x2, y2, z2) = getCoordinate(next);
            
            int dx = x2 - x1;
            int dy = y2 - y1;
            int dz = z2 - z1;
            
            // If this is a diagonal move, check for corner cutting
            if ((dx != 0 && dy != 0) || (dx != 0 && dz != 0) || (dy != 0 && dz != 0)) {
                // Check intermediate cells to ensure they're not obstacles
                if (dx != 0 && dy != 0) {
                    if (my_map[linearizeCoordinate(x1 + dx, y1, z1)] || 
                        my_map[linearizeCoordinate(x1, y1 + dy, z1)])
                        return false;
                }
                
                if (dx != 0 && dz != 0) {
                    if (my_map[linearizeCoordinate(x1 + dx, y1, z1)] || 
                        my_map[linearizeCoordinate(x1, y1, z1 + dz)])
                        return false;
                }
                
                if (dy != 0 && dz != 0) {
                    if (my_map[linearizeCoordinate(x1, y1 + dy, z1)] || 
                        my_map[linearizeCoordinate(x1, y1, z1 + dz)])
                        return false;
                }
                
                // For 3D diagonal (all 3 coordinates change)
                if (dx != 0 && dy != 0 && dz != 0) {
                    if (my_map[linearizeCoordinate(x1 + dx, y1 + dy, z1)] || 
                        my_map[linearizeCoordinate(x1 + dx, y1, z1 + dz)] || 
                        my_map[linearizeCoordinate(x1, y1 + dy, z1 + dz)])
                        return false;
                }
            }
        }
        
        return true;
    }
    
    list<int> getNeighbors(int curr) const;
    
    // Convert 3D coordinates to linear index
    // x (width), y (height), z (depth)
    inline int linearizeCoordinate(int x, int y, int z) const { 
        return (num_of_cols * num_of_rows * z + num_of_cols * y + x); 
    }
    
    // Convert linear index back to 3D coordinates
    // Returns (x, y, z) = (width, height, depth)
    inline tuple<int, int, int> getCoordinate(int id) const {
        int z = id / (num_of_rows * num_of_cols);
        int remaining = id % (num_of_rows * num_of_cols);
        int y = remaining / num_of_cols;
        int x = remaining % num_of_cols;
        return {x, y, z};  // Returns (x, y, z)
    }
    
    inline int getRowCoordinate(int id) const { return get<1>(getCoordinate(id)); }  // y
    inline int getColCoordinate(int id) const { return get<0>(getCoordinate(id)); }  // x
    inline int getDepthCoordinate(int id) const { return get<2>(getCoordinate(id)); }  // z
    
    inline int getCols() const { return num_of_cols; }
    
    inline int getManhattanDistance(int loc1, int loc2) const
    {
        auto [x1, y1, z1] = getCoordinate(loc1);
        auto [x2, y2, z2] = getCoordinate(loc2);
        return abs(x1 - x2) + abs(y1 - y2) + abs(z1 - z2);
    }
    
    static inline int getManhattanDistance(const tuple<int, int, int>& loc1, const tuple<int, int, int>& loc2)
    {
        return abs(get<0>(loc1) - get<0>(loc2)) + 
               abs(get<1>(loc1) - get<1>(loc2)) + 
               abs(get<2>(loc1) - get<2>(loc2));
    }
    
    int getDegree(int loc) const
    {
        assert(loc >= 0 && loc < map_size && !my_map[loc]);
        int degree = 0;
        int x, y, z;
        tie(x, y, z) = getCoordinate(loc);
        
        // Check all 26 possible neighbors (Moore neighborhood)
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    // Skip the current cell itself
                    if (dx == 0 && dy == 0 && dz == 0) {
                        continue;
                    }

                    int nx = x + dx;
                    int ny = y + dy;
                    int nz = z + dz;

                    // Check boundaries
                    if (nx >= 0 && nx < num_of_rows &&
                        ny >= 0 && ny < num_of_cols &&
                        nz >= 0 && nz < num_of_depth)
                    {
                        int neighbor_idx = linearizeCoordinate(nx, ny, nz);
                        // Check for obstacles
                        if (!my_map[neighbor_idx]) {
                            degree++; // Increment degree for valid, non-obstacle neighbor
                        }
                    }
                }
            }
        }
        
        return degree;
    }
    
    int getDefaultNumberOfAgents() const { return num_of_agents; }
    string getInstanceName() const { return agent_fname; }
    
    void savePaths(const string& file_name, const vector<Path*>& paths) const;
    // Add getter for NFZ constraints
    const std::vector<std::tuple<int, int, int>>& getNFZConstraints() const;
    
    bool validateSolution(const vector<Path*>& paths, int sum_of_costs, int num_of_colliding_pairs) const;
    
    // Add these structures to store agent parameters
    struct AgentInfo {
        int agent_id;
        double start_time;
        double radius;
        double speed;
        int start_location;
        int goal_location;
        
        // Default constructor
        AgentInfo() : agent_id(-1), start_time(0), radius(0.5), speed(1.0), 
                      start_location(-1), goal_location(-1) {}
        
        // Constructor with parameters
        AgentInfo(int id, double st, double r, double sp, int start_loc, int goal_loc) : 
                 agent_id(id), start_time(st), radius(r), speed(sp), 
                 start_location(start_loc), goal_location(goal_loc) {}
    };
    
    // Add getter methods
    double getAgentStartTime(int id) const { return agent_info[id].start_time; }
    double getAgentRadius(int id) const { return agent_info[id].radius; }
    double getAgentSpeed(int id) const { return agent_info[id].speed; }

    // Force recomputation of neighbors (call after map changes)
    void invalidateNeighborCache() const;

private:
    vector<bool> my_map; // 3D voxel grid represented as a 1D vector
    string map_fname;
    string agent_fname;
    int num_of_agents;
    // Add member to store NFZ constraints: tuple<location, t_start, t_end>
    std::vector<std::tuple<int, int, int>> nfz_constraints;
    
    vector<int> start_locations;
    vector<int> goal_locations;
    bool nathan_benchmark = true;
    
    vector<AgentInfo> agent_info; // Store agent parameters
    
    // Cache for neighbors
    mutable std::vector<std::vector<int>> neighbor_cache;
    mutable bool neighbors_cached = false;
    
    // Helper method to pre-compute all neighbors
    void precomputeNeighbors() const;
    
    bool loadMap();
    void printMap() const;
    void saveMap() const;
    bool loadAgents();
    void saveAgents() const;
    void saveNathan() const;
    void generateConnectedRandomGrid(int rows, int cols, int depth, int obstacles);
    void generateRandomAgents(int warehouse_width);
    bool addObstacle(int obstacle);
    bool isConnected(int start, int goal);
    int randomWalk(int loc, int steps) const;
    
    // Class SingleAgentSolver can access private members of Node
    friend class SingleAgentSolver;
};