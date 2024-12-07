#pragma once
#include "common.h"
// Currently works for 3D voxel grids
class Instance
{
public:
    int num_of_cols; // y-dimension
    int num_of_rows; // x-dimension
    int num_of_depth; // z-dimension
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
        return getManhattanDistance(curr, next) < 2;
    }
    
    list<int> getNeighbors(int curr) const;
    
    inline int linearizeCoordinate(int row, int col, int depth) const { 
        return (num_of_cols * num_of_rows * depth + num_of_cols * row + col); 
    }
    
    inline tuple<int, int, int> getCoordinate(int id) const {
        int depth = id / (num_of_cols * num_of_rows);
        int remaining = id % (num_of_cols * num_of_rows);
        int row = remaining / num_of_cols;
        int col = remaining % num_of_cols;
        return {row, col, depth};
    }
    
    inline int getRowCoordinate(int id) const { return get<0>(getCoordinate(id)); }
    inline int getColCoordinate(int id) const { return get<1>(getCoordinate(id)); }
    inline int getDepthCoordinate(int id) const { return get<2>(getCoordinate(id)); }
    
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
        auto [x, y, z] = getCoordinate(loc);
        
        // Check 6 neighboring cells (up, down, left, right, above, below)
        vector<tuple<int,int,int>> neighbors = {
            {x-1, y, z}, {x+1, y, z},  // x-axis
            {x, y-1, z}, {x, y+1, z},  // y-axis
            {x, y, z-1}, {x, y, z+1}   // z-axis
        };
        
        for (const auto& [nx, ny, nz] : neighbors) {
            int neighbor_id = linearizeCoordinate(nx, ny, nz);
            if (neighbor_id >= 0 && neighbor_id < map_size && !my_map[neighbor_id])
                degree++;
        }
        
        return degree;
    }
    
    int getDefaultNumberOfAgents() const { return num_of_agents; }
    string getInstanceName() const { return agent_fname; }
    
    void savePaths(const string& file_name, const vector<Path*>& paths) const;
    bool validateSolution(const vector<Path*>& paths, int sum_of_costs, int num_of_colliding_pairs) const;

private:
    vector<bool> my_map; // 3D voxel grid represented as a 1D vector
    string map_fname;
    string agent_fname;
    int num_of_agents;
    vector<int> start_locations;
    vector<int> goal_locations;
    bool nathan_benchmark = true;
    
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