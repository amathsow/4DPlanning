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

    if (!loadMap()) {
        generateConnectedRandomGrid(num_of_rows, num_of_cols, num_of_depth, num_of_obstacles);
    }
    if (!loadAgents()) {
        generateRandomAgents(warehouse_width);
    }

    printMap();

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
            if (starts[start])
                continue;

            // Update start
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
            if (goals[goal])
                continue;

            // Update goal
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

    // Define potential neighbor coordinates in 3D (6-neighborhood)
    int dx[6] = { 0,  1,  0, -1,  0,  0 };
    int dy[6] = {-1,  0,  1,  0,  0,  0 };
    int dz[6] = { 0,  0,  0,  0,  1, -1 };

    int start = -1, goal = -1;

    // Identify two valid neighbors for connectivity testing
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

    if (start == -1 || goal == -1 || !isConnected(start, goal))
    {
        my_map[obstacle] = false; // Revert obstacle placement
        return false;
    }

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

        // Traverse all valid neighbors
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
        if (!my_map[obstacle] && addObstacle(obstacle)) {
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
    tokenizer<char_separator<char>>::iterator beg;

    // Read the map dimensions and format
    getline(myfile, line); // Read the first line of the file, which contains the header
    istringstream iss(line); // Create a string stream to parse the line
    
    string fileFormat;
    iss >> fileFormat; // Extract the first word (should be "voxel")

    if (fileFormat == "voxel") // Check if the header starts with "voxel"
    {
        iss >> num_of_cols >> num_of_rows >> num_of_depth; // Extract the number of columns, rows, and depth from the header
    }
    else // Handle unsupported file formats
    {
        cerr << "Unrecognized file format." << endl; // Print an error message if the header is invalid
        //return false; // Exit the function as the file format is not supported
    }
    
    // getline(myfile, line);
    // if (line[0] == 't') // Nathan's benchmark
    // {
    //     nathan_benchmark = true;
    //     char_separator<char> sep(" ");
    //     getline(myfile, line);
    //     tokenizer<char_separator<char>> tok(line, sep);
    //     beg = tok.begin();
    //     beg++;
    //     num_of_rows = atoi((*beg).c_str()); // Read number of rows
    //     getline(myfile, line);
    //     tokenizer<char_separator<char>> tok2(line, sep);
    //     beg = tok2.begin();
    //     beg++;
    //     num_of_cols = atoi((*beg).c_str()); // Read number of cols
    //     getline(myfile, line);
    //     tokenizer<char_separator<char>> tok3(line, sep);
    //     beg = tok3.begin();
    //     beg++;
    //     num_of_depth = atoi((*beg).c_str()); // Read number of depth layers
    //     getline(myfile, line); // Skip "map"
    // }
    // else // Custom benchmark
    // {
    //     nathan_benchmark = false;
    //     char_separator<char> sep(",");
    //     tokenizer<char_separator<char>> tok(line, sep);
    //     beg = tok.begin();
    //     num_of_rows = atoi((*beg).c_str()); // Read number of rows
    //     beg++;
    //     num_of_cols = atoi((*beg).c_str()); // Read number of cols
    //     beg++;
    //     num_of_depth = atoi((*beg).c_str()); // Read number of depth layers
    // }

    // Calculate total map size
    map_size = num_of_cols * num_of_rows * num_of_depth;
    my_map.resize(map_size, false);

    // Print map dimensions
    cout << "num_of_cols:" << num_of_cols << endl;
    cout << "num_of_rows:" << num_of_rows << endl;
    cout << "num_of_depth:" << num_of_depth << endl;

    // Read the map (and obstacles) for all layers
    int x, y, z;
    while (getline(myfile, line))
    {
        istringstream voxel_line(line);
        voxel_line >> x >> y >> z;
        if (x >= 0 && x < num_of_rows && y >= 0 && y < num_of_cols && z >= 0 && z < num_of_depth)
        {
            my_map[linearizeCoordinate(x, y, z)] = true; // Mark the corresponding voxel as an obstacle
        }
    }

    // // Read the map (and obstacles) for all layers
    // for (int z = 0; z < num_of_depth; z++)
    // {
    //     for (int i = 0; i < num_of_rows; i++)
    //     {
    //         getline(myfile, line);
    //         for (int j = 0; j < num_of_cols; j++)
    //         {
    //             // Determine if the current voxel is an obstacle
    //             my_map[linearizeCoordinate(i, j, z)] = (line[j] != '.');
    //         }
    //     }
    // }

    myfile.close();
    return true;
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

    // // Loop through each depth layer
    // for (int z = 0; z < num_of_depth; z++)
    // {
    //     cout << "Layer " << z << ":" << endl;
        
    //     // Loop through each row
    //     for (int i = 0; i < num_of_rows; i++)
    //     {
    //         // Loop through each column in the current layer
    //         for (int j = 0; j < num_of_cols; j++)
    //         {
    //             // Print '@' if obstacle, otherwise print '.'
    //             if (this->my_map[linearizeCoordinate(i, j, z)])
    //                 cout << '@';
    //             else
    //                 cout << '.';
    //         }
    //         cout << endl;
    //     }
    //     cout << endl; // Print a blank line between layers for clarity
    // }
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

    getline(myfile, line);
    if (nathan_benchmark) // Nathan's benchmark
    {
        if (num_of_agents == 0)
        {
            cerr << "The number of agents should be larger than 0" << endl;
            exit(-1);
        }
        start_locations.resize(num_of_agents);
        goal_locations.resize(num_of_agents);
        char_separator<char> sep("\t");
        for (int i = 0; i < num_of_agents; i++)
        {
            getline(myfile, line);
            if (line.empty())
            {
                cerr << "Error! The instance has only " << i << " agents" << endl;
                exit(-1);
            }
            tokenizer< char_separator<char> > tok(line, sep);
            tokenizer< char_separator<char> >::iterator beg = tok.begin();
            beg++; // skip the first number (agent id)
            beg++; // skip the map name
            beg++; // skip the columns
            beg++; // skip the rows
            beg++; // skip the depth (if applicable)

            // Read start [row, col, depth] for agent i
            int col = atoi((*beg).c_str());
            beg++;
            int row = atoi((*beg).c_str());
            beg++;
            int depth = atoi((*beg).c_str()); // Depth for 3D grid
            start_locations[i] = linearizeCoordinate(row, col, depth);

            // Read goal [row, col, depth] for agent i
            beg++;
            col = atoi((*beg).c_str());
            beg++;
            row = atoi((*beg).c_str());
            beg++;
            depth = atoi((*beg).c_str()); // Depth for 3D grid
            goal_locations[i] = linearizeCoordinate(row, col, depth);
        }
    }
    else // My benchmark
    {
        char_separator<char> sep(",");
        tokenizer< char_separator<char> > tok(line, sep);
        tokenizer< char_separator<char> >::iterator beg = tok.begin();
        num_of_agents = atoi((*beg).c_str());
        start_locations.resize(num_of_agents);
        goal_locations.resize(num_of_agents);

        for (int i = 0; i < num_of_agents; i++)
        {
            getline(myfile, line);
            tokenizer< char_separator<char> > col_tok(line, sep);
            tokenizer< char_separator<char> >::iterator c_beg = col_tok.begin();
            pair<int, int> curr_pair;

            // Read start [row, col, depth] for agent i
            int row = atoi((*c_beg).c_str());
            c_beg++;
            int col = atoi((*c_beg).c_str());
            c_beg++;
            int depth = atoi((*c_beg).c_str()); // Depth for 3D grid
            start_locations[i] = linearizeCoordinate(row, col, depth);

            // Read goal [row, col, depth] for agent i
            c_beg++;
            row = atoi((*c_beg).c_str());
            c_beg++;
            col = atoi((*c_beg).c_str());
            c_beg++;
            depth = atoi((*c_beg).c_str()); // Depth for 3D grid
            goal_locations[i] = linearizeCoordinate(row, col, depth);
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
        myfile << i << "\t"
               << map_fname << "\t"
               << this->num_of_cols << "\t" 
               << this->num_of_rows << "\t"
               << getColCoordinate(start_locations[i]) << "\t"
               << getRowCoordinate(start_locations[i]) << "\t"
               << getDepthCoordinate(start_locations[i]) << "\t" // Add start depth
               << getColCoordinate(goal_locations[i]) << "\t"
               << getRowCoordinate(goal_locations[i]) << "\t"
               << getDepthCoordinate(goal_locations[i]) << "\t" // Add goal depth
               << 0 << endl;
    }
    myfile.close();
}




list<int> Instance::getNeighbors(int curr) const {
    list<int> neighbors;
    int x, y, z;
    tie(x, y, z) = getCoordinate(curr);

    // Check all 6 possible neighbors in 3D
    for (auto [dx, dy, dz] : {make_tuple(-1, 0, 0), make_tuple(1, 0, 0), 
                              make_tuple(0, -1, 0), make_tuple(0, 1, 0), 
                              make_tuple(0, 0, -1), make_tuple(0, 0, 1)}) 
    {
        int nx = x + dx;
        int ny = y + dy;
        int nz = z + dz;

        if (nx >= 0 && nx < num_of_rows &&
            ny >= 0 && ny < num_of_cols &&
            nz >= 0 && nz < num_of_depth) 
        {
            int neighbor = linearizeCoordinate(nx, ny, nz);
            if (!my_map[neighbor]) {
                neighbors.push_back(neighbor);
            }
        }
    }
    return neighbors;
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
        for (int t = 1; t < (int) paths[i]->size(); t++ )
        {
            if (!validMove(paths[i]->at(t - 1).location, paths[i]->at(t).location))
            {
                cerr << "The path of agent " << i << " jumps from "
                     << paths[i]->at(t - 1).location << " to " << paths[i]->at(t).location
                     << " between timesteps " << t - 1 << " and " << t << endl;
                exit(-1);
            }
        }
        sum += (int) paths[i]->size() - 1;
    }
    if (sum_of_costs != sum)
    {
        cerr << "The computed sum of costs " << sum_of_costs <<
             " is different from that of the solution " << sum << endl;
        exit(-1);
    }
    // Check for collisions (vertex and edge in 3D)
    int collisions = 0;
    for (auto i = 0; i < start_locations.size(); i++)
    {
        for (auto j = i + 1; j < start_locations.size(); j++)
        {
            bool found_collision = false;
            const auto a1 = paths[i]->size() <= paths[j]->size() ? i : j;
            const auto a2 = paths[i]->size() <= paths[j]->size() ? j : i;
            int t = 1;
            for (; t < (int) paths[a1]->size(); t++)
            {
                if (paths[a1]->at(t).location == paths[a2]->at(t).location) // vertex conflict (check x, y, z)
                {
                    if (num_of_colliding_pairs == 0)
                    {
                        cerr << "Find a vertex conflict between agents " << a1 << " and " << a2 <<
                             " at location " << paths[a1]->at(t).location << " at timestep " << t << endl;
                        exit(-1);
                    }
                    collisions++;
                    found_collision = true;
                    break;
                }
                else if (paths[a1]->at(t).location == paths[a2]->at(t - 1).location &&
                         paths[a1]->at(t - 1).location == paths[a2]->at(t).location) // edge conflict (check x, y, z)
                {
                    if (num_of_colliding_pairs == 0)
                    {
                        cerr << "Find an edge conflict between agents " << a1 << " and " << a2 <<
                             " at edge (" << paths[a1]->at(t - 1).location << "," << paths[a1]->at(t).location <<
                             ") at timestep " << t << endl;
                        exit(-1);
                    }
                    collisions++;
                    found_collision = true;
                    break;
                }
            }
            if (!found_collision)
            {
                auto target = paths[a1]->back().location;
                for (; t < (int) paths[a2]->size(); t++)
                {
                    if (paths[a2]->at(t).location == target)  // target conflict (check x, y, z)
                    {
                        if (num_of_colliding_pairs == 0)
                        {
                            cerr << "Find a target conflict where agent " << a2 << " (of length " << paths[a2]->size() - 1 <<
                                 ") traverses agent " << a1 << " (of length " << paths[a1]->size() - 1<<
                                 ")'s target location " << target << " at timestep " << t << endl;
                            exit(-1);
                        }
                        collisions++;
                        break;
                    }
                }
            }
        }
    }
    if (collisions != num_of_colliding_pairs)
    {
        cerr << "The computed number of colliding pairs " << num_of_colliding_pairs <<
             " is different from that of the solution " << collisions << endl;
        exit(-1);
    }
    cout << "Done!" << endl;
    return true;
}
