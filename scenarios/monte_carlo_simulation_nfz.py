import numpy as np
import os
import random

def get_neighbors(coord, grid_size, include_self=False):
    """ Helper to get valid 3D neighbors (6-connectivity) """
    x, y, z = coord
    width, height, depth = grid_size
    neighbors = []
    potential_deltas = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]
    if include_self:
        potential_deltas.append((0,0,0))

    for dx, dy, dz in potential_deltas:
        nx, ny, nz = x + dx, y + dy, z + dz
        if 0 <= nx < width and 0 <= ny < height and 0 <= nz < depth:
            neighbors.append((nx, ny, nz))
    return neighbors

def generate_uav_environment_with_nfz(
    grid_size=(100, 100, 4),
    obstacle_density=0.05,
    num_no_fly_zones=2,         # Number of NFZs to generate
    nfz_size_range=(10, 50),    # Min/Max number of voxels per NFZ
    nfz_time_range=(1, 61),     # Min start time, Max end time (exclusive) [t_start, t_end)
    output_folder="uav_scenarios_nfz"
):
    """
    Generates a single .3dmap file containing permanent obstacles and
    temporal No-Fly Zones (NFZs).
    """
    width, height, depth = grid_size
    num_permanent_obstacles = int(obstacle_density * width * height * depth)

    os.makedirs(output_folder, exist_ok=True)

    # --- Generate Permanent Obstacles ---
    permanent_obstacles = set()
    while len(permanent_obstacles) < num_permanent_obstacles:
        # Ensure obstacle is within bounds
        obs_x = np.random.randint(0, width)
        obs_y = np.random.randint(0, height)
        obs_z = np.random.randint(0, depth)
        permanent_obstacles.add((obs_x, obs_y, obs_z))
    print(f"Generated {len(permanent_obstacles)} permanent obstacles.")

    # --- Generate No-Fly Zones ---
    no_fly_zones_data = [] # List to store final NFZ data for file writing
    all_nfz_voxels = set() # Keep track of all voxels used by any NFZ to avoid overlap

    for zone_id in range(num_no_fly_zones):
        current_nfz_voxels = set()
        target_size = np.random.randint(nfz_size_range[0], nfz_size_range[1] + 1)
        attempts = 0
        max_attempts = target_size * 5 # Limit attempts to find a valid zone

        # Find a valid seed/center for the NFZ
        seed_coord = None
        seed_attempts = 0
        while seed_attempts < 100: # Try finding a seed location
             potential_seed = (np.random.randint(0, width),
                               np.random.randint(0, height),
                               np.random.randint(0, depth))
             if potential_seed not in permanent_obstacles and potential_seed not in all_nfz_voxels:
                 seed_coord = potential_seed
                 break
             seed_attempts += 1

        if seed_coord is None:
            print(f"Warning: Could not find a valid seed location for NFZ {zone_id} after {seed_attempts} attempts. Skipping this zone.")
            continue

        # Grow the NFZ using a randomized expansion (like BFS)
        queue = [seed_coord]
        current_nfz_voxels.add(seed_coord)
        all_nfz_voxels.add(seed_coord) # Mark globally

        while len(current_nfz_voxels) < target_size and queue and attempts < max_attempts:
            current_voxel = queue.pop(0) # FIFO for BFS-like expansion
            attempts += 1
            neighbors = get_neighbors(current_voxel, grid_size)
            random.shuffle(neighbors) # Randomize neighbor exploration order

            for neighbor in neighbors:
                if (neighbor not in permanent_obstacles and
                    neighbor not in all_nfz_voxels and # Check global NFZ set
                    neighbor not in current_nfz_voxels): # Ensure not already in this zone
                    current_nfz_voxels.add(neighbor)
                    all_nfz_voxels.add(neighbor) # Add to global set
                    queue.append(neighbor)
                    if len(current_nfz_voxels) >= target_size:
                        break # Reached target size
            if len(current_nfz_voxels) >= target_size:
                break # Reached target size

        if not current_nfz_voxels:
             print(f"Warning: Failed to generate any voxels for NFZ {zone_id}. Skipping.")
             continue

        # Assign time interval [start_time, end_time)
        min_t_start, max_t_end = nfz_time_range
        if min_t_start >= max_t_end:
             print(f"Warning: Invalid time range {nfz_time_range} for NFZ {zone_id}. Using default [1, 61).")
             min_t_start, max_t_end = 1, 61

        start_time = np.random.randint(min_t_start, max_t_end) # e.g., 1 to 60
        # Ensure end_time is strictly greater than start_time
        end_time = np.random.randint(start_time + 1, max_t_end + 1) # e.g., start_time+1 to 61

        no_fly_zones_data.append({
            "id": zone_id,
            "start_time": start_time,
            "end_time": end_time,
            "voxels": current_nfz_voxels
        })
        print(f"Generated NFZ {zone_id}: {len(current_nfz_voxels)} voxels, time [{start_time}, {end_time})")

    # --- Write to .3dmap file ---
    map_filename = os.path.join(output_folder, "environment_nfz.3dmap")
    with open(map_filename, "w") as map_file:
        # Header
        map_file.write(f"{width} {height} {depth}\n")

        # Permanent Obstacles
        map_file.write(f"{len(permanent_obstacles)}\n")
        # Sort obstacles for consistent output (optional)
        sorted_obstacles = sorted(list(permanent_obstacles))
        for obs in sorted_obstacles:
            map_file.write(f"{obs[0]} {obs[1]} {obs[2]}\n")

        # No-Fly Zones
        map_file.write(f"{len(no_fly_zones_data)}\n")
        for zone in no_fly_zones_data:
            # Metadata line for the zone
            map_file.write(f"{zone['id']} {zone['start_time']} {zone['end_time']} {len(zone['voxels'])}\n")
            # Voxel coordinates for the zone, sorted for consistency (optional)
            sorted_voxels = sorted(list(zone['voxels']))
            for voxel in sorted_voxels:
                map_file.write(f"{voxel[0]} {voxel[1]} {voxel[2]}\n")

    print(f"\nSaved environment with {len(permanent_obstacles)} permanent obstacles and {len(no_fly_zones_data)} No-Fly Zones to {map_filename}")
    return map_filename # Return the path for the scenario generator

# --- Scenario Generation (Remains Separate) ---
def generate_uav_scenarios(
    map_filename, # Use the generated map with NFZs
    num_agents=50,
    num_simulations=10,
    output_folder="uav_scenarios_nfz" # Use the same folder
):
    """
    Generates .3dscen files for agents, referencing the provided .3dmap file.
    Requires knowledge of permanent obstacles from the map file to place agents.
    """
    os.makedirs(output_folder, exist_ok=True)

    # --- Read Map Data (Permanent Obstacles and Dimensions ONLY) ---
    permanent_obstacles = set()
    width, height, depth = 0, 0, 0
    try:
        with open(map_filename, "r") as f:
            # Read dimensions
            line = f.readline()
            width, height, depth = map(int, line.strip().split())
            # Read num permanent obstacles
            line = f.readline()
            num_perm_obs = int(line.strip())
            # Read permanent obstacle coords
            for i in range(num_perm_obs):
                line = f.readline()
                if not line: raise EOFError("Unexpected end of file reading permanent obstacles")
                x, y, z = map(int, line.strip().split())
                permanent_obstacles.add((x, y, z))
            # We STOP reading here - don't need NFZ data for agent placement
            print(f"Read map dimensions ({width}x{height}x{depth}) and {len(permanent_obstacles)} permanent obstacles from {map_filename}")

    except FileNotFoundError:
        print(f"Error: Map file '{map_filename}' not found for scenario generation.")
        return
    except Exception as e:
        print(f"Error reading map file '{map_filename}' for scenario generation: {e}")
        return

    if width == 0: # Check if map reading failed
        return

    # --- Create list of valid (non-obstacle) locations --- 
    valid_locations = []
    for z in range(depth):
        for y in range(height):
            for x in range(width):
                coord = (x, y, z)
                if coord not in permanent_obstacles:
                    valid_locations.append(coord)

    if len(valid_locations) < 2:
        print(f"Error: Not enough valid locations ({len(valid_locations)}) in the map '{map_filename}' to place agents.")
        return
    # ----------------------------------------------------

    # --- Generate Scenarios --- 
    for sim in range(num_simulations):
        agents = []
        agent_starts_goals = set() # Avoid duplicate start/goal pairs within a scenario

        print(f"Generating scenario {sim}...") # Added progress indicator
        agents_added = 0
        total_attempts = 0
        max_total_attempts = num_agents * 1000 # Overall limit

        while agents_added < num_agents and total_attempts < max_total_attempts:
            total_attempts += 1
            # Sample two distinct valid locations uniformly
            try:
                start, goal = random.sample(valid_locations, 2)
            except ValueError:
                 print(f"Error: Could not sample 2 distinct locations from {len(valid_locations)} valid locations. Check map.")
                 return # Cannot proceed

            # Check if this start/goal pair has already been used
            if (start, goal) not in agent_starts_goals:
                # Generate other agent parameters
                start_time = np.random.randint(1, 1801) # Random start time 1s-1800s
                radius = np.random.uniform(0.5, 2.0)   # Random radius 0.5m-2.0m
                speed = np.random.uniform(1, 5)       # Random speed 1m/s-5m/s

                agents.append({
                    "id": agents_added, # Use agents_added as ID
                    "start": start, "goal": goal, "start_time": start_time,
                    "radius": radius, "speed": speed
                })
                agent_starts_goals.add((start, goal))
                agents_added += 1
            # No need for inner attempt loop or obstacle checks anymore

        if agents_added < num_agents:
             print(f"Warning: Only able to place {agents_added}/{num_agents} agents in scenario {sim} after {total_attempts} attempts due to unique start/goal pair requirement.")


        # Sort agents by start time
        agents.sort(key=lambda agent: agent['start_time'])

        # Save to .3dscen file
        scen_filename = os.path.join(output_folder, f"scenario_{sim}.3dscen")
        with open(scen_filename, "w") as scen_file:
            # Dimensions again (standard for .3dscen)
            scen_file.write(f"{width} {height} {depth}\n")
            # Number of agents in this scenario
            scen_file.write(f"{len(agents)}\n")
            # Agent data
            for agent in agents:
                 # Format: start_x start_y start_z goal_x goal_y goal_z start_time radius speed optimal_path_len (0 for now)
                scen_file.write(f"{agent['start'][0]} {agent['start'][1]} {agent['start'][2]} "
                                f"{agent['goal'][0]} {agent['goal'][1]} {agent['goal'][2]} "
                                f"{agent['start_time']} {agent['radius']:.2f} {agent['speed']:.2f} "
                                f"0\n") # optimal_path_len is 0

    print(f"\nGenerated {num_simulations} scenario files in {output_folder} referencing map {os.path.basename(map_filename)}")


# --- Main Execution ---
output_directory = "uav_scenarios_nfz" # Define output directory

# 1. Generate the environment map with NFZs
#    Using Linkoping dimensions and reasonable NFZ parameters
generated_map_path = generate_uav_environment_with_nfz(
    grid_size=(100, 100, 4),
    obstacle_density=0.05,       # 5% permanent obstacles (~200k for this size)
    num_no_fly_zones=2,          # Generate 3 NFZs
    nfz_size_range=(100, 500),   # Each NFZ has 100-500 voxels
    nfz_time_range=(1, 100),    # NFZs active between t=60s and t=600s
    output_folder=output_directory
)

# 2. Generate the scenario files using the created map (if map generation succeeded)
if generated_map_path:
    generate_uav_scenarios(
        map_filename=generated_map_path,
        num_agents=1000,              # Number of agents per scenario
        num_simulations=5,           # Generate 5 scenarios
        output_folder=output_directory
    )
else:
    print("Skipping scenario generation because map generation failed.")