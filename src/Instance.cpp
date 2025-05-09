#include<boost/tokenizer.hpp>
#include <algorithm>    // std::shuffle
#include <random>      // std::default_random_engine
#include <chrono>       // std::chrono::system_clock
#include"Instance.h"

int RANDOM_WALK_STEPS = 100000;

Instance::Instance(const string& map_fname, const string& agent_fname,
                   int num_of_agents, int num_of_rows, int num_of_cols, int num_of_depth,
                   int num_of_obstacles, int warehouse_width)
    : map_fname(map_fname), agent_fname(agent_fname),
      num_of_agents(num_of_agents), num_of_rows(num_of_rows),
      num_of_cols(num_of_cols), num_of_depth(num_of_depth)
{
    map_size = num_of_rows * num_of_cols * num_of_depth;
    my_map.resize(map_size, false);

    bool succ = loadMap();
    if (!succ) {
        generateConnectedRandomGrid(num_of_rows, num_of_cols, num_of_depth, num_of_obstacles);
    }

    succ = loadAgents();
    if (!succ) {
        generateRandomAgents(warehouse_width);
    }

    // Pre-compute neighbors after map is finalized
    precomputeNeighbors();

    //printMap();

}


int Instance::randomWalk(int curr, int steps) const
{
	for (int walk = 0; walk < steps; walk++)
	{
		list<int> l = getNeighbors(curr);
		vector<int> next_locations(l.cbegin(), l.cend());
		auto rng = std::default_random_engine{};
		std::shuffle(std::begin(next_locations), std::end(next_locations), rng);
		for (int next : next_locations)
		{
			if (validMove(curr, next))
			{
				curr = next;
				break;
			}
		}
	}
	return curr;
}

void Instance::generateRandomAgents(int warehouse_width)
{
    cout << "Generate " << num_of_agents << " random start and goal locations " << endl;
    vector<bool> starts(map_size, false);
    vector<bool> goals(map_size, false);
    start_locations.resize(num_of_agents);
    goal_locations.resize(num_of_agents);

    if (warehouse_width == 0) // Generate agents randomly
    {
        // Choose random start locations
        int k = 0;
        while (k < num_of_agents)
        {
            int x = rand() % num_of_rows;
            int y = rand() % num_of_cols;
            int z = rand() % num_of_depth;
            int start = linearizeCoordinate(x, y, z);
            if (my_map[start] || starts[start])
                continue;

            // Find goal
            do {
                x = rand() % num_of_rows;
                y = rand() % num_of_cols;
                z = rand() % num_of_depth;
            } while (my_map[linearizeCoordinate(x, y, z)] || goals[linearizeCoordinate(x, y, z)]);

            int goal = linearizeCoordinate(x, y, z);
            if (!isConnected(start, goal))
                continue;

            // Update start and goal
            start_locations[k] = start;
            starts[start] = true;

            goal_locations[k] = goal;
            goals[goal] = true;

            k++;
        }
    }
    else // Generate agents for warehouse scenario
    {
        // Choose random start locations
        int k = 0;
        while (k < num_of_agents)
        {
            int x = rand() % num_of_rows;
            int y = rand() % warehouse_width;
            int z = rand() % num_of_depth;
            if (k % 2 == 0)
                y = num_of_cols - y - 1;

            int start = linearizeCoordinate(x, y, z);
            if (my_map[start] || starts[start])
                continue;

            start_locations[k] = start;
            starts[start] = true;
            k++;
        }

        // Choose random goal locations
        k = 0;
        while (k < num_of_agents)
        {
            int x = rand() % num_of_rows;
            int y = rand() % warehouse_width;
            int z = rand() % num_of_depth;
            if (k % 2 == 1)
                y = num_of_cols - y - 1;

            int goal = linearizeCoordinate(x, y, z);
            if (my_map[goal] || goals[goal])
                continue;

            goal_locations[k] = goal;
            goals[goal] = true;
            k++;
        }
    }
}



bool Instance::addObstacle(int obstacle)
{
    if (my_map[obstacle])
        return false;

    my_map[obstacle] = true;

    int obstacle_x = getRowCoordinate(obstacle);
    int obstacle_y = getColCoordinate(obstacle);
    int obstacle_z = getDepthCoordinate(obstacle);

    // Define potential neighbor coordinates in 3D (6-neighborhood) - Used for connectivity check ONLY
    int dx[] = {0, 1, 0, -1, 0, 0};
    int dy[] = {-1, 0, 1, 0, 0, 0};
    int dz[] = {0, 0, 0, 0, 1, -1};


    int start = -1, goal = -1;

    // Identify two valid neighbors for connectivity testing (using 6-connectivity is sufficient here)
    for (int i = 0; i < 6; i++)
    {
        int nx = obstacle_x + dx[i];
        int ny = obstacle_y + dy[i];
        int nz = obstacle_z + dz[i];

        if (nx >= 0 && nx < num_of_rows &&
            ny >= 0 && ny < num_of_cols &&
            nz >= 0 && nz < num_of_depth)
        {
            int neighbor = linearizeCoordinate(nx, ny, nz);
            if (!my_map[neighbor]) // Valid non-obstacle neighbor
            {
                if (start == -1)
                    start = neighbor;
                else if (goal == -1)
                {
                    goal = neighbor;
                    break; // We have both start and goal neighbors
                }
            }
        }
    }

    // Check connectivity between the two neighbors using the potentially updated neighbor generation (getNeighbors)
    if (start == -1 || goal == -1 || !isConnected(start, goal))
    {
        my_map[obstacle] = false; // Revert obstacle placement
        return false;
    }

    // Invalidate the neighbor cache since the map changed
    invalidateNeighborCache();

    return true; // Obstacle added successfully
}


bool Instance::isConnected(int start, int goal)
{
    std::queue<int> open;
    vector<bool> closed(map_size, false);

    open.push(start);
    closed[start] = true;

    while (!open.empty())
    {
        int curr = open.front();
        open.pop();

        if (curr == goal)
            return true;

        // Traverse all valid neighbors (using the potentially updated getNeighbors)
        for (int next : getNeighbors(curr))
        {
            if (closed[next])
                continue;

            open.push(next);
            closed[next] = true;
        }
    }

    return false;
}


void Instance::generateConnectedRandomGrid(int rows, int cols, int depth, int obstacles) {
    my_map.assign(rows * cols * depth, false);
    int total_cells = rows * cols * depth;

    // Randomly place obstacles while ensuring connectivity
    int placed_obstacles = 0;
    while (placed_obstacles < obstacles) {
        int obstacle = rand() % total_cells;
        if (!my_map[obstacle] && addObstacle(obstacle)) { // addObstacle now internally ensures connectivity remains
            placed_obstacles++;
        }
    }
}

bool Instance::loadMap()
{
    using namespace boost;
    using namespace std;

    ifstream myfile(map_fname.c_str());
    if (!myfile.is_open())
        return false;

    string line;
    // Read the first line containing dimensions
    getline(myfile, line);
    istringstream dims(line);
    dims >> num_of_rows >> num_of_cols >> num_of_depth;  // Match scenario file order: width, height, depth

    // Calculate total map size
    map_size = num_of_cols * num_of_rows * num_of_depth;
    my_map.resize(map_size, false);

    // Print map dimensions
    cout << "num_of_rows (width):" << num_of_rows << endl;
    cout << "num_of_cols (height):" << num_of_cols << endl;
    cout << "num_of_depth:" << num_of_depth << endl;

    // Read number of obstacles
    getline(myfile, line);
    int num_obstacles = stoi(line);


    // Read permanent obstacle coordinates
    int count_perm = 0;
    for (int i = 0; i < num_obstacles; ++i)
    {
        if (!getline(myfile, line)) { cerr << "Error: Unexpected end of file while reading permanent obstacles. Expected " << num_obstacles << ", got " << i << endl; return false; }
        istringstream coords(line);
        int x, y, z;
        if (!(coords >> x >> y >> z)) { cerr << "Error: Failed to parse permanent obstacle coordinates on line " << (i + 3) << ": " << line << endl; return false; } // +3 for header lines

        if (x >= 0 && x < num_of_rows && y >= 0 && y < num_of_cols && z >= 0 && z < num_of_depth)
        {
            int loc = linearizeCoordinate(x, y, z);
            if (!my_map[loc]) { // Avoid duplicates if any
                my_map[loc] = true;
                count_perm++;
            }
        } else {
            //cerr << "Warning: Obstacle coordinate out of bounds on line " << (i+3) << ": (" << x << "," << y << "," << z << "). Skipping." << endl;
        }
    }
    cout << "Successfully loaded " << count_perm << " permanent obstacles." << endl;

    // Read NFZ data
    nfz_constraints.clear();

    if (!getline(myfile, line)) {
        cerr << "Warning: Did not find NFZ data in map file. Assuming 0 NFZs." << endl;
         // Assuming file ends after obstacles if no NFZ line is found
         myfile.close();
         return true;
    }


    int num_nfz = 0; // Default to 0
    try {
        num_nfz = stoi(line);
    } catch (const std::invalid_argument& ia) {
        cerr << "Warning: Invalid number format for NFZ count: '" << line << "'. Assuming 0 NFZs." << endl;
        // Don't return false, just proceed assuming no NFZs
    } catch (const std::out_of_range& oor) {
        cerr << "Warning: Number of NFZs out of range: '" << line << "'. Assuming 0 NFZs." << endl;
        // Don't return false
    }


    cout << "Number of NFZs: " << num_nfz << endl;

    // read each nfz
    for (int i = 0; i < num_nfz; i++) {

        if (!getline(myfile, line)) {
            cerr << "Error: Cannot read NFZ metadata from map file. Expected metadata for NFZ " << i << endl;
            return false;
        }

        istringstream metadata(line);
        int zone_id, t_start, t_end, num_voxels;
        if (!(metadata >> zone_id >> t_start >> t_end >> num_voxels)) {
            cerr << "Error: Invalid NFZ metadata format on line " << (count_perm + 4 + i * (1+ (num_voxels>0?num_voxels:0))) << ": " << line << endl;
            return false;
        }
        cout << "NFZ " << zone_id << " from t=" << t_start << " to t=" << t_end << " with " << num_voxels << " voxels" << endl;

        if (t_start > t_end) {
            cerr << "Error: Invalid NFZ time range in metadata: " << t_start << " to " << t_end << endl;
            return false;
        }


        // read each voxel
        for (int j = 0; j < num_voxels; j++) {
            if (!getline(myfile, line)) {
                cerr << "Error: Cannot read voxel data from map file. Expected voxel " << j+1 << "/" << num_voxels << " for NFZ " << zone_id << "." << endl;
                return false;
            }

            istringstream voxel_coords(line);
            int vx, vy, vz;
            if (!(voxel_coords >> vx >> vy >> vz)) {
                cerr << "Error: Invalid voxel coordinates format: " << line << endl;
                return false;
            }

            if (vx >= 0 && vx < num_of_rows && vy >= 0 && vy < num_of_cols && vz >= 0 && vz < num_of_depth) {
                int loc = linearizeCoordinate(vx, vy, vz);
                nfz_constraints.emplace_back(loc, t_start, t_end);
            } else {
                cerr << "Error: Voxel coordinates out of bounds: " << vx << "," << vy << "," << vz << endl;
                return false;
            }

        }

    }

    cout << "Finished loading NFZs. Total NFZ constraints added: " << nfz_constraints.size() << endl;




    myfile.close();
    return true;
}


// Getter for NFZ constraints
const std::vector<std::tuple<int, int, int>>& Instance::getNFZConstraints() const {
    return nfz_constraints;
}

void Instance::printMap() const
{

    for (int z = 0; z < num_of_depth; ++z)
    {
        cout << "Layer " << z << ":" << endl;
        for (int i = 0; i < num_of_rows; ++i)
        {
            for (int j = 0; j < num_of_cols; ++j)
            {
                if (my_map[linearizeCoordinate(i, j, z)])
                    cout << '@';
                else
                    cout << '.';
            }
            cout << endl;
        }
        cout << endl;
    }
}



void Instance::saveMap() const
{
    ofstream myfile;
    myfile.open(map_fname);
    if (!myfile.is_open())
    {
        cout << "Fail to save the map to " << map_fname << endl;
        return;
    }

    // Save dimensions first: rows, columns, and depth (z)
    myfile << num_of_rows << "," << num_of_cols << "," << num_of_depth << endl;

    // Loop through each depth layer
    for (int z = 0; z < num_of_depth; z++)
    {
        // For each layer, write rows and columns
        for (int i = 0; i < num_of_rows; i++)
        {
            for (int j = 0; j < num_of_cols; j++)
            {
                // Save '@' if obstacle, otherwise save '.'
                if (my_map[linearizeCoordinate(i, j, z)])
                    myfile << "@";
                else
                    myfile << ".";
            }
            myfile << endl;
        }
        // Optionally, separate layers with a blank line or special marker
        myfile << endl;  // Uncomment if you want a blank line between layers
    }

    myfile.close();
}



bool Instance::loadAgents()
{
    using namespace std;
    using namespace boost;
    string line;
    ifstream myfile(agent_fname.c_str());
    if (!myfile.is_open())
        return false;

    // Read dimensions and number of agents
    getline(myfile, line);
    istringstream header(line);
    int width, height, depth;
    header >> width >> height >> depth;

    // Read number of agents if not specified
    getline(myfile, line);
    if (num_of_agents == 0)
    {
        num_of_agents = stoi(line);
    }

    start_locations.resize(num_of_agents);
    goal_locations.resize(num_of_agents);
    agent_info.resize(num_of_agents);

    // Skip the empty line
    //getline(myfile, line);

    // Read each agent's data
    for (int i = 0; i < num_of_agents; i++)
    {
        getline(myfile, line);
        if (line.empty())
        {
            cerr << "Error: Unexpected empty line for agent " << i << endl;
            return false;
        }

        istringstream iss(line);
        int start_x, start_y, start_z, goal_x, goal_y, goal_z;
        double start_time, radius, speed;  // Still read it but don't store it

        if (!(iss >> start_x >> start_y >> start_z >>
              goal_x >> goal_y >> goal_z >>
              start_time >> radius >> speed)) {
            cerr << "Error parsing line for agent " << i << endl;
            return false;
        }


        // Verify coordinates are within bounds
        if (start_x < 0 || start_x >= num_of_rows || start_y < 0 || start_y >= num_of_cols ||
            start_z < 0 || start_z >= num_of_depth ||
            goal_x < 0 || goal_x >= num_of_rows || goal_y < 0 || goal_y >= num_of_cols ||
            goal_z < 0 || goal_z >= num_of_depth)
        {
            cerr << "Error: Coordinates out of bounds for agent " << i << endl;
            return false;
        }

        // Store locations
        start_locations[i] = linearizeCoordinate(start_x, start_y, start_z);
        goal_locations[i] = linearizeCoordinate(goal_x, goal_y, goal_z);

        // Store agent parameters (without optimal_path)
        agent_info[i].agent_id = i;
        agent_info[i].start_time = start_time;
        agent_info[i].radius = radius;
        agent_info[i].speed = speed;
        agent_info[i].start_location = start_locations[i];
        agent_info[i].goal_location = goal_locations[i];


        // Verify positions are not obstacles
        if (my_map[start_locations[i]] || my_map[goal_locations[i]])
        {
            cerr << "Error: Agent " << i << " start or goal position overlaps with obstacle" << endl;
            return false;
        }
    }

    myfile.close();
    return true;
}



void Instance::printAgents() const
{
    for (int i = 0; i < num_of_agents; i++)
    {
        cout << "Agent" << i << " : S=("
             << getRowCoordinate(start_locations[i]) << ","
             << getColCoordinate(start_locations[i]) << ","
             << getDepthCoordinate(start_locations[i]) << ") ; G=("
             << getRowCoordinate(goal_locations[i]) << ","
             << getColCoordinate(goal_locations[i]) << ","
             << getDepthCoordinate(goal_locations[i]) << ")" << endl;
    }
}


void Instance::saveAgents() const
{
    ofstream myfile;
    myfile.open(agent_fname);
    if (!myfile.is_open())
    {
        cout << "Fail to save the agents to " << agent_fname << endl;
        return;
    }
    myfile << num_of_agents << endl;
    for (int i = 0; i < num_of_agents; i++)
    {
        myfile << getRowCoordinate(start_locations[i]) << ","
               << getColCoordinate(start_locations[i]) << ","
               << getDepthCoordinate(start_locations[i]) << ","
               << getRowCoordinate(goal_locations[i]) << ","
               << getColCoordinate(goal_locations[i]) << ","
               << getDepthCoordinate(goal_locations[i]) << endl;
    }
    myfile.close();
}


void Instance::saveNathan() const
{
    ofstream myfile;
    myfile.open(agent_fname); // +"_nathan.scen");
    if (!myfile.is_open())
    {
        cout << "Fail to save the agents to " << agent_fname << endl;
        return;
    }
    myfile << "version 1" << endl;
    for (int i = 0; i < num_of_agents; i++)
    {
        myfile << i << "	"
               << map_fname << "	"
               << this->num_of_cols << "	"
               << this->num_of_rows << "	"
               << getColCoordinate(start_locations[i]) << "	"
               << getRowCoordinate(start_locations[i]) << "	"
               << getDepthCoordinate(start_locations[i]) << "	" // Add start depth
               << getColCoordinate(goal_locations[i]) << "	"
               << getRowCoordinate(goal_locations[i]) << "	"
               << getDepthCoordinate(goal_locations[i]) << "	" // Add goal depth
               << 0 << endl;
    }
    myfile.close();
}




void Instance::precomputeNeighbors() const {
    if (neighbors_cached) return;
    
    // Initialize the cache with empty vectors
    neighbor_cache.clear();
    neighbor_cache.resize(map_size);
    
    // Compute neighbors for each non-obstacle cell
    for (int loc = 0; loc < map_size; ++loc) {
        if (my_map[loc]) continue; // Skip obstacles
        
        int x, y, z;
        tie(x, y, z) = getCoordinate(loc);
        
        // Check all 26 possible neighbors
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    // Skip the cell itself
                    if (dx == 0 && dy == 0 && dz == 0) continue;
                    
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
                            // For diagonal moves, check that we're not cutting corners
                            if ((dx != 0 && dy != 0) || (dx != 0 && dz != 0) || (dy != 0 && dz != 0)) {
                                // This is a diagonal move - validate it doesn't cut corners
                                bool valid = true;
                                
                                // Check all intermediate cells to ensure they're not obstacles
                                if (dx != 0 && dy != 0) {
                                    // Check x-axis intermediate
                                    if (my_map[linearizeCoordinate(x + dx, y, z)]) valid = false;
                                    // Check y-axis intermediate
                                    if (my_map[linearizeCoordinate(x, y + dy, z)]) valid = false;
                                }
                                
                                if (dx != 0 && dz != 0) {
                                    // Check x-axis intermediate
                                    if (my_map[linearizeCoordinate(x + dx, y, z)]) valid = false;
                                    // Check z-axis intermediate
                                    if (my_map[linearizeCoordinate(x, y, z + dz)]) valid = false;
                                }
                                
                                if (dy != 0 && dz != 0) {
                                    // Check y-axis intermediate
                                    if (my_map[linearizeCoordinate(x, y + dy, z)]) valid = false;
                                    // Check z-axis intermediate
                                    if (my_map[linearizeCoordinate(x, y, z + dz)]) valid = false;
                                }
                                
                                // For 3D diagonal (all 3 coordinates change)
                                if (dx != 0 && dy != 0 && dz != 0) {
                                    // Check xy-plane intermediate
                                    if (my_map[linearizeCoordinate(x + dx, y + dy, z)]) valid = false;
                                    // Check xz-plane intermediate
                                    if (my_map[linearizeCoordinate(x + dx, y, z + dz)]) valid = false;
                                    // Check yz-plane intermediate
                                    if (my_map[linearizeCoordinate(x, y + dy, z + dz)]) valid = false;
                                }
                                
                                if (valid) {
                                    neighbor_cache[loc].push_back(neighbor_idx);
                                }
                            } else {
                                // This is a cardinal move, always valid
                                neighbor_cache[loc].push_back(neighbor_idx);
                            }
                        }
                    }
                }
            }
        }
    }
    
    neighbors_cached = true;
}

void Instance::invalidateNeighborCache() const {
    neighbors_cached = false;
    neighbor_cache.clear();
}

// Replace the existing getNeighbors implementation with this one
list<int> Instance::getNeighbors(int curr) const {
    // Ensure neighbors are pre-computed
    if (!neighbors_cached) {
        precomputeNeighbors();
    }
    
    // Check if the location is valid for the cache
    if (curr >= 0 && curr < neighbor_cache.size()) {
        // Return a copy of the cached neighbors
        return list<int>(neighbor_cache[curr].begin(), neighbor_cache[curr].end());
    }
    
    // Return empty list if location is invalid or has no neighbors
    return list<int>();
}

void Instance::savePaths(const string & file_name, const vector<Path*>& paths) const
{
    std::ofstream output;
    output.open(file_name);

    for (auto i = 0; i < paths.size(); i++)
    {
        output << "Agent " << i << ":";
        for (const auto &state : (*paths[i]))
        {
            if (nathan_benchmark)
                output << "(" << getColCoordinate(state.location) << ","
                       << getRowCoordinate(state.location) << ","
                       << getDepthCoordinate(state.location) << ")->"; // Include depth (z)
            else
                output << "(" << getRowCoordinate(state.location) << ","
                       << getColCoordinate(state.location) << ","
                       << getDepthCoordinate(state.location) << ")->"; // Include depth (z)
        }
        output << endl;
    }
    output.close();
}


bool Instance::validateSolution(const vector<Path*>& paths, int sum_of_costs, int num_of_colliding_pairs) const
{
    cout << "Validate solution ..." << endl;
    if (paths.size() != start_locations.size())
    {
        cerr << "We have " << paths.size() << " for " << start_locations.size() << " agents." << endl;
        exit(-1);
    }
    int sum = 0;
    for (auto i = 0; i < start_locations.size(); i++)
    {
        if (paths[i] == nullptr or paths[i]->empty())
        {
            cerr << "No path for agent " << i << endl;
            exit(-1);
        }
        else if (start_locations[i] != paths[i]->front().location)
        {
            cerr << "The path of agent " << i << " starts from location " << paths[i]->front().location
                 << ", which is different from its start location " << start_locations[i] << endl;
            exit(-1);
        }
        else if (goal_locations[i] != paths[i]->back().location)
        {
            cerr << "The path of agent " << i << " ends at location " << paths[i]->back().location
                 << ", which is different from its goal location " << goal_locations[i] << endl;
            exit(-1);
        }
        else
        {
            for (auto j = 0; j < i; j++)
            {
                if (paths[i]->back().location == paths[j]->front().location)
                {
                    cerr << "Agent " << i << " and agent " << j << " collide at location " << paths[i]->back().location << endl;
                    exit(-1);
                }
            }
        }
    }
    if (sum_of_costs != sum)
    {
        cerr << "The computed sum of costs " << sum_of_costs <<
             " is different from that of the solution " << sum << endl;
        exit(-1);
    }
    if (num_of_colliding_pairs != 0)
    {
        cerr << "The computed number of colliding pairs " << num_of_colliding_pairs <<
             " is different from that of the solution " << 0 << endl;
        exit(-1);
    }
    cout << "Done!" << endl;
    return true;
}

// NOTE: Instance::getDegree was removed from here and updated definition is in Instance.h 