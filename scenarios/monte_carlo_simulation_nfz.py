import numpy as np
import os
import random

def get_neighbors(coord, grid_size, include_self=False, obstacles=None):
    """ Helper to get valid 3D neighbors (26-connectivity) """
    x, y, z = coord
    width, height, depth = grid_size
    neighbors = []
    
    # Generate all 26 possible neighbors (3x3x3 cube minus center)
    for dz in [-1, 0, 1]:
        for dy in [-1, 0, 1]:
            for dx in [-1, 0, 1]:
                # Skip the center point (self) unless explicitly included
                if dx == 0 and dy == 0 and dz == 0 and not include_self:
                    continue
                
                nx, ny, nz = x + dx, y + dy, z + dz
                if 0 <= nx < width and 0 <= ny < height and 0 <= nz < depth:
                    # If obstacles are provided, check for corner cutting
                    if obstacles and (dx != 0 and dy != 0) or (dx != 0 and dz != 0) or (dy != 0 and dz != 0):
                        # Check intermediate cells for obstacles
                        valid = True
                        
                        # Check for obstacles in the intermediate cells
                        if dx != 0 and dy != 0:
                            if (x+dx, y, z) in obstacles or (x, y+dy, z) in obstacles:
                                valid = False
                                
                        if dx != 0 and dz != 0:
                            if (x+dx, y, z) in obstacles or (x, y, z+dz) in obstacles:
                                valid = False
                                
                        if dy != 0 and dz != 0:
                            if (x, y+dy, z) in obstacles or (x, y, z+dz) in obstacles:
                                valid = False
                        
                        # For 3D diagonal (all 3 coordinates change)
                        if dx != 0 and dy != 0 and dz != 0:
                            if (x+dx, y+dy, z) in obstacles or (x+dx, y, z+dz) in obstacles or (x, y+dy, z+dz) in obstacles:
                                valid = False
                        
                        if not valid:
                            continue
                    
                    neighbors.append((nx, ny, nz))
    return neighbors

def generate_uav_environment_with_nfz(
    grid_size=(100, 100, 4),
    obstacle_density=0.01,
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
            # Use the updated get_neighbors function with 26-connectivity
            neighbors = get_neighbors(current_voxel, grid_size, obstacles=permanent_obstacles)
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
    output_folder="uav_scenarios_nfz", # Use the same folder
    grouped_start_times_config=None # List of tuples: [(time1, count1), (time2, count2), ...]
):
    """
    Generates .3dscen files for agents, referencing the provided .3dmap file.
    Agents specified in grouped_start_times_config are generated first with fixed
    start times, preserving the specified group order. Remaining agents get
    random start times and are appended.

    Args:
        map_filename (str): Path to the .3dmap file.
        num_agents (int): Total number of agents per scenario.
        num_simulations (int): Number of scenario files to generate.
        output_folder (str): Directory to save scenario files.
        grouped_start_times_config (list, optional): A list of tuples like
                                                    [(start_time_1, num_agents_1), (start_time_2, num_agents_2), ...].
                                                    The order determines the output sequence. Defaults to None.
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

    # --- Validate Group Config ---
    total_grouped_agents = 0
    max_grouped_start_time = 0
    if grouped_start_times_config:
        for start_time, count in grouped_start_times_config:
            if count <= 0:
                print(f"Warning: Group config has non-positive count ({count}) for time {start_time}. Ignoring.")
                continue # Skip invalid group counts
            total_grouped_agents += count
            max_grouped_start_time = max(max_grouped_start_time, start_time)
        if total_grouped_agents > num_agents:
            print(f"Warning: Requested {total_grouped_agents} grouped agents, but only generating {num_agents} total. "
                  "Will only generate agents up to the limit, preserving group order.")
            # Adjust the config implicitly by how many we generate later
    # -----------------------------


    # --- Generate Scenarios ---
    for sim in range(num_simulations):
        all_agents_in_scenario = []
        agent_starts_goals = set() # Avoid duplicate start/goal pairs within a scenario
        agents_generated_count = 0
        max_total_attempts_overall = num_agents * 1000 # Safety break

        print(f"Generating scenario {sim}...")

        # 1. Generate grouped agents
        if grouped_start_times_config:
            for start_time, group_count in grouped_start_times_config:
                 if agents_generated_count >= num_agents: break # Stop if we hit the total agent limit

                 print(f"  Generating group: {group_count} agents at start_time {start_time}")
                 agents_in_group_added = 0
                 attempts_for_group = 0
                 max_attempts_for_group = group_count * 100 # Limit attempts per group

                 while agents_in_group_added < group_count and agents_generated_count < num_agents and attempts_for_group < max_attempts_for_group:
                      attempts_for_group += 1
                      max_total_attempts_overall -= 1
                      if max_total_attempts_overall <= 0: break # Overall safety break

                      try:
                           start, goal = random.sample(valid_locations, 2)
                      except ValueError:
                           print(f"Error: Could not sample 2 distinct locations from {len(valid_locations)}. Check map.")
                           return

                      if (start, goal) not in agent_starts_goals:
                           radius = np.random.uniform(0.5, 2.0)
                           speed = np.random.uniform(1, 5)

                           all_agents_in_scenario.append({
                                "id": -1, # Assign final ID later
                                "start": start, "goal": goal, "start_time": start_time, # Fixed start time
                                "radius": radius, "speed": speed
                           })
                           agent_starts_goals.add((start, goal))
                           agents_in_group_added += 1
                           agents_generated_count += 1

                 if agents_in_group_added < group_count:
                      print(f"  Warning: Only placed {agents_in_group_added}/{group_count} agents for start_time {start_time} after {attempts_for_group} attempts.")
                 if max_total_attempts_overall <= 0:
                      print("  Warning: Hit overall attempt limit during grouped generation.")
                      break # Exit outer loop if overall limit hit


        # 2. Generate remaining random agents
        num_random_agents_to_add = num_agents - agents_generated_count
        if num_random_agents_to_add > 0:
            print(f"  Generating {num_random_agents_to_add} remaining agents with random start times.")
            random_agents_added = 0
            attempts_for_random = 0
            max_attempts_for_random = num_random_agents_to_add * 100

            random_agents_list = [] # Temporary list for random agents

            while random_agents_added < num_random_agents_to_add and attempts_for_random < max_attempts_for_random:
                attempts_for_random += 1
                max_total_attempts_overall -= 1
                if max_total_attempts_overall <= 0: break # Overall safety break

                try:
                    start, goal = random.sample(valid_locations, 2)
                except ValueError:
                    print(f"Error: Could not sample 2 distinct locations from {len(valid_locations)}. Check map.")
                    return

                if (start, goal) not in agent_starts_goals:
                    # Assign random start time, ensuring it's > max grouped time if groups exist
                    random_start_time = np.random.randint(max_grouped_start_time + 1, max_grouped_start_time + 1801)

                    radius = np.random.uniform(0.5, 2.0)
                    speed = np.random.uniform(1, 5)

                    random_agents_list.append({
                        "id": -1, # Assign final ID later
                        "start": start, "goal": goal, "start_time": random_start_time,
                        "radius": radius, "speed": speed
                    })
                    agent_starts_goals.add((start, goal))
                    random_agents_added += 1
                    agents_generated_count += 1 # Increment overall count

            if random_agents_added < num_random_agents_to_add:
                print(f"  Warning: Only placed {random_agents_added}/{num_random_agents_to_add} random agents after {attempts_for_random} attempts.")
            if max_total_attempts_overall <= 0:
                 print("  Warning: Hit overall attempt limit during random generation.")

            # Sort ONLY the random agents by their start time
            random_agents_list.sort(key=lambda agent: agent['start_time'])
            # Append sorted random agents to the main list
            all_agents_in_scenario.extend(random_agents_list)


        # 3. Assign final sequential IDs
        for i, agent in enumerate(all_agents_in_scenario):
            agent['id'] = i

        # 4. Save to .3dscen file (NO final sort needed)
        scen_filename = os.path.join(output_folder, f"scenario_{sim}.3dscen")
        with open(scen_filename, "w") as scen_file:
            scen_file.write(f"{width} {height} {depth}\n")
            scen_file.write(f"{len(all_agents_in_scenario)}\n") # Use actual number generated
            for agent in all_agents_in_scenario:
                scen_file.write(f"{agent['start'][0]} {agent['start'][1]} {agent['start'][2]} "
                                f"{agent['goal'][0]} {agent['goal'][1]} {agent['goal'][2]} "
                                f"{agent['start_time']} {agent['radius']:.2f} {agent['speed']:.2f} "
                                f"0\n")

    print(f"\nGenerated {num_simulations} scenario files in {output_folder} referencing map {os.path.basename(map_filename)}")


# --- Main Execution ---
output_directory = "uav_scenarios_nfz" # Define output directory

# 1. Generate the environment map with NFZs (or ensure it exists)
#    (Assuming the map generation part is unchanged and environment_nfz.3dmap exists)
generated_map_path = os.path.join(output_directory, "environment_nfz.3dmap")
if not os.path.exists(generated_map_path):
     print(f"Map file {generated_map_path} not found. Please generate it first.")
     generated_map_path = generate_uav_environment_with_nfz(
         grid_size=(100, 100, 4),
         obstacle_density=0.01,
         num_no_fly_zones=2,
         nfz_size_range=(100, 500),
         nfz_time_range=(60, 600),
         output_folder=output_directory
     )


# 2. Generate the scenario files using the map
if generated_map_path and os.path.exists(generated_map_path):
    # Define the grouped start times and counts - ORDER MATTERS
    # Example: First 10 agents start at t=10, next 20 start at t=50
    group_config = [
        (5, 50),
        (10, 50)
        # Add more groups as needed: (start_time, num_agents)
    ]

    generate_uav_scenarios(
        map_filename=generated_map_path,
        num_agents=500,              # Total number of agents per scenario
        num_simulations=5,           # Generate 5 scenarios
        output_folder=output_directory,
        grouped_start_times_config=group_config # Pass the group config here
    )
else:
    print("Skipping scenario generation because map generation failed or map file not found.")