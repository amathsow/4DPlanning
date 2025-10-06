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

def generate_nfz_environment(
    grid_size=(100, 100, 10),
    obstacle_density=0.0,
    num_no_fly_zones=1,
    nfz_size_range=(50, 200),
    nfz_time_range=(60, 600),
    output_folder="experiment3"
):
    """
    Generates a single .3dmap file with specified obstacle density and NFZs for dynamic constraint testing.
    NFZs are time-dependent and appear/disappear at different times.
    """
    width, height, depth = grid_size

    # Create specific folder for this configuration
    density_name = f"obstacles_{int(obstacle_density*100)}pct"
    nfz_name = f"nfz_{num_no_fly_zones}"
    config_folder = os.path.join(output_folder, density_name, nfz_name)
    os.makedirs(config_folder, exist_ok=True)

    # --- Generate Permanent Obstacles (only in lower 4 levels) ---
    permanent_obstacles = set()
    obstacle_levels = min(4, depth)  # Only use lower 4 levels for obstacles
    
    # Calculate obstacle density based on ONLY the lower levels
    lower_level_cells = width * height * obstacle_levels
    actual_num_obstacles = int(obstacle_density * lower_level_cells)
    
    while len(permanent_obstacles) < actual_num_obstacles:
        # Place obstacles only in lower levels (0-3)
        obs_x = np.random.randint(0, width)
        obs_y = np.random.randint(0, height)
        obs_z = np.random.randint(0, obstacle_levels)
        permanent_obstacles.add((obs_x, obs_y, obs_z))
    
    # Calculate actual densities for clarity
    total_cells = width * height * depth
    lower_level_density = len(permanent_obstacles) / lower_level_cells * 100 if lower_level_cells > 0 else 0
    overall_density = len(permanent_obstacles) / total_cells * 100
    
    print(f"Generated {len(permanent_obstacles)} permanent obstacles:")
    print(f"  - Density in lower {obstacle_levels} levels (0-{obstacle_levels-1}): {lower_level_density:.1f}%")
    print(f"  - Overall 3D density: {overall_density:.1f}%")
    print(f"  - Upper levels ({obstacle_levels}-{depth-1}): 0% (clear airspace)")

    # --- Generate No-Fly Zones ---
    no_fly_zones_data = []
    all_nfz_voxels = set()  # Keep track of all voxels used by any NFZ to avoid overlap

    for zone_id in range(num_no_fly_zones):
        print(f"\nGenerating NFZ {zone_id + 1}/{num_no_fly_zones}...")
        
        # Choose NFZ size
        min_size, max_size = nfz_size_range
        target_size = np.random.randint(min_size, max_size + 1)
        
        # Find a valid seed location in upper levels (NFZs in airspace)
        attempts = 0
        max_seed_attempts = 1000
        seed_coord = None
        
        while attempts < max_seed_attempts:
            # Place NFZs in upper levels (4-9) where UAVs fly
            nfz_x = np.random.randint(0, width)
            nfz_y = np.random.randint(0, height)
            nfz_z = np.random.randint(obstacle_levels, depth)  # Upper levels only
            
            candidate_seed = (nfz_x, nfz_y, nfz_z)
            
            if (candidate_seed not in permanent_obstacles and 
                candidate_seed not in all_nfz_voxels):
                seed_coord = candidate_seed
                break
            attempts += 1
        
        if seed_coord is None:
            print(f"Warning: Could not find valid seed location for NFZ {zone_id}. Skipping.")
            continue
        
        # Grow NFZ using BFS
        current_nfz_voxels = {seed_coord}
        queue = [seed_coord]
        attempts = 0
        max_attempts = target_size * 10
        
        all_nfz_voxels.add(seed_coord)
        
        while len(current_nfz_voxels) < target_size and queue and attempts < max_attempts:
            current_voxel = queue.pop(0)
            attempts += 1
            
            neighbors = get_neighbors(current_voxel, grid_size, obstacles=permanent_obstacles)
            random.shuffle(neighbors)
            
            for neighbor in neighbors:
                # Ensure NFZ stays in upper levels and doesn't overlap
                if (neighbor[2] >= obstacle_levels and  # Stay in upper levels
                    neighbor not in permanent_obstacles and
                    neighbor not in all_nfz_voxels and
                    neighbor not in current_nfz_voxels):
                    
                    current_nfz_voxels.add(neighbor)
                    all_nfz_voxels.add(neighbor)
                    queue.append(neighbor)
                    
                    if len(current_nfz_voxels) >= target_size:
                        break
            
            if len(current_nfz_voxels) >= target_size:
                break
        
        if not current_nfz_voxels:
            print(f"Warning: Failed to generate any voxels for NFZ {zone_id}. Skipping.")
            continue
        
        # Assign time interval for dynamic behavior
        min_t_start, max_t_end = nfz_time_range
        if min_t_start >= max_t_end:
            print(f"Warning: Invalid time range {nfz_time_range} for NFZ {zone_id}. Using default [60, 600).")
            min_t_start, max_t_end = 60, 600
        
        # Create time intervals that ensure NFZs appear and disappear during mission
        start_time = np.random.randint(min_t_start, max_t_end - 60)  # Ensure at least 60s duration
        end_time = np.random.randint(start_time + 60, max_t_end + 1)  # At least 60s active
        
        no_fly_zones_data.append({
            "id": zone_id,
            "start_time": start_time,
            "end_time": end_time,
            "voxels": current_nfz_voxels
        })
        
        print(f"Generated NFZ {zone_id}: {len(current_nfz_voxels)} voxels, active from t={start_time} to t={end_time}")

    # --- Write to .3dmap file ---
    map_filename = os.path.join(config_folder, "environment.3dmap")
    with open(map_filename, "w") as map_file:
        # Header
        map_file.write(f"{width} {height} {depth}\n")

        # Permanent Obstacles
        map_file.write(f"{len(permanent_obstacles)}\n")
        sorted_obstacles = sorted(list(permanent_obstacles))
        for obs in sorted_obstacles:
            map_file.write(f"{obs[0]} {obs[1]} {obs[2]}\n")

        # No-Fly Zones
        map_file.write(f"{len(no_fly_zones_data)}\n")
        for zone in no_fly_zones_data:
            # Metadata line for the zone
            map_file.write(f"{zone['id']} {zone['start_time']} {zone['end_time']} {len(zone['voxels'])}\n")
            # Voxel coordinates for the zone
            sorted_voxels = sorted(list(zone['voxels']))
            for voxel in sorted_voxels:
                map_file.write(f"{voxel[0]} {voxel[1]} {voxel[2]}\n")

    print(f"\nSaved environment with {len(permanent_obstacles)} permanent obstacles and {len(no_fly_zones_data)} No-Fly Zones to {map_filename}")
    return map_filename

def generate_nfz_scenarios(
    map_filename,
    num_agents=50,
    num_simulations=20,
    obstacle_density=0.0,
    num_nfz=1
):
    """
    Generates .3dscen files for NFZ testing with agents that may encounter dynamic constraints.
    """
    # Get the directory where the map file is located
    output_folder = os.path.dirname(map_filename)

    # --- Read Map Data ---
    permanent_obstacles = set()
    nfz_data = []
    width, height, depth = 0, 0, 0
    
    try:
        with open(map_filename, "r") as f:
            # Read dimensions
            line = f.readline()
            width, height, depth = map(int, line.strip().split())
            
            # Read permanent obstacles
            line = f.readline()
            num_perm_obs = int(line.strip())
            for i in range(num_perm_obs):
                line = f.readline()
                if not line: 
                    raise EOFError("Unexpected end of file reading permanent obstacles")
                x, y, z = map(int, line.strip().split())
                permanent_obstacles.add((x, y, z))
            
            # Read NFZ data
            line = f.readline()
            num_nfz_zones = int(line.strip())
            for i in range(num_nfz_zones):
                line = f.readline()
                if not line:
                    raise EOFError("Unexpected end of file reading NFZ metadata")
                nfz_id, start_time, end_time, num_voxels = map(int, line.strip().split())
                
                nfz_voxels = set()
                for j in range(num_voxels):
                    line = f.readline()
                    if not line:
                        raise EOFError("Unexpected end of file reading NFZ voxels")
                    x, y, z = map(int, line.strip().split())
                    nfz_voxels.add((x, y, z))
                
                nfz_data.append({
                    "id": nfz_id,
                    "start_time": start_time,
                    "end_time": end_time,
                    "voxels": nfz_voxels
                })
            
            print(f"Read map: {width}x{height}x{depth}, {len(permanent_obstacles)} obstacles, {len(nfz_data)} NFZs")

    except FileNotFoundError:
        print(f"Error: Map file '{map_filename}' not found for scenario generation.")
        return
    except Exception as e:
        print(f"Error reading map file '{map_filename}': {e}")
        return

    if width == 0:
        return

    # --- Create list of valid locations ---
    valid_locations = []
    for z in range(depth):
        for y in range(height):
            for x in range(width):
                coord = (x, y, z)
                if coord not in permanent_obstacles:
                    valid_locations.append(coord)

    if len(valid_locations) < 2:
        print(f"Error: Not enough valid locations ({len(valid_locations)}) in the map.")
        return

    # --- Generate Scenarios ---
    for sim in range(num_simulations):
        all_agents_in_scenario = []
        agent_starts_goals = set()
        agents_generated_count = 0
        max_attempts = num_agents * 100

        print(f"Generating NFZ scenario {sim} with {num_agents} agents...")

        attempts = 0
        while agents_generated_count < num_agents and attempts < max_attempts:
            attempts += 1
            
                try:
                    start, goal = random.sample(valid_locations, 2)
                except ValueError:
                print(f"Error: Could not sample 2 distinct locations from {len(valid_locations)}.")
                    return

            if (start, goal) not in agent_starts_goals:
                # Generate start times that may interact with NFZ time windows
                # Some agents start before NFZ activation, some during, some after
                if len(nfz_data) > 0:
                    earliest_nfz = min(zone["start_time"] for zone in nfz_data)
                    latest_nfz = max(zone["end_time"] for zone in nfz_data)
                    
                    # Distribute start times across the NFZ timeline
                    time_options = [
                        np.random.randint(1, earliest_nfz),  # Before NFZ activation
                        np.random.randint(earliest_nfz, latest_nfz),  # During NFZ period
                        np.random.randint(latest_nfz, latest_nfz + 300)  # After NFZ deactivation
                    ]
                    start_time = np.random.choice(time_options)
                else:
                    start_time = np.random.randint(1, 600)
                
                radius = np.random.uniform(0.5, 2.0)
                speed = np.random.uniform(1.0, 3.0)

                all_agents_in_scenario.append({
                    "id": agents_generated_count,
                    "start": start, 
                    "goal": goal, 
                    "start_time": start_time,
                    "radius": radius, 
                    "speed": speed
                })
                agent_starts_goals.add((start, goal))
                agents_generated_count += 1

        if agents_generated_count < num_agents:
            print(f"Warning: Only generated {agents_generated_count}/{num_agents} agents after {attempts} attempts.")

        # Sort agents by start time
        all_agents_in_scenario.sort(key=lambda agent: agent['start_time'])

        # Assign final sequential IDs
        for i, agent in enumerate(all_agents_in_scenario):
            agent['id'] = i

        # Save to .3dscen file
        scen_filename = os.path.join(output_folder, f"scenario_{sim}.3dscen")
        with open(scen_filename, "w") as scen_file:
            scen_file.write(f"{width} {height} {depth}\n")
            scen_file.write(f"{len(all_agents_in_scenario)}\n")
            for agent in all_agents_in_scenario:
                scen_file.write(f"{agent['start'][0]} {agent['start'][1]} {agent['start'][2]} "
                                f"{agent['goal'][0]} {agent['goal'][1]} {agent['goal'][2]} "
                                f"{agent['start_time']} {agent['radius']:.2f} {agent['speed']:.2f} "
                                f"0\n")

    print(f"Generated {num_simulations} scenario files for {obstacle_density*100:.1f}% obstacles with {num_nfz} NFZs")

# --- Main Execution ---
def main():
    """
    Main function to generate NFZ scenarios for Experiment 3: Dynamic Constraint Handling.
    Creates environments with 2% and 5% obstacle densities and varying numbers of NFZs (1, 2, 4).
    IMPORTANT: Base environment (obstacles + agent scenarios) is identical across NFZ counts.
    Only NFZ placement and count varies between configurations.
    """
    print("=== Experiment 3: Dynamic Constraint Handling - NFZ Scenario Generation ===")
    
    # Configuration for NFZ testing
    output_directory = "experiment3"
    obstacle_densities = [0.02, 0.05]  # 2% and 5% obstacle densities
    nfz_counts = [1, 2, 4]  # Number of NFZs per environment
    num_scenarios_per_config = 20  # 20 instances per configuration
    agents_per_scenario = 50  # 50 agents per scenario
    
    # Grid size - layered environment for UAV operations
    grid_size = (100, 100, 10)  # 100x100x10 = 100,000 total cells
    # Levels 0-3: Ground level with obstacles (40,000 cells)
    # Levels 4-9: Clear airspace for UAV operations where NFZs appear (60,000 cells)
    
    # NFZ configuration
    nfz_size_range = (50, 200)  # NFZ size: 50-200 voxels
    nfz_time_range = (60, 600)  # NFZ active time: 60-600 seconds
    
    # Create output directory
    os.makedirs(output_directory, exist_ok=True)
    
    total_configs = len(obstacle_densities) * len(nfz_counts)
    current_config = 0
    
    # Generate scenarios for each obstacle density
    for density in obstacle_densities:
        # Set random seed for reproducibility (consistent per density)
        np.random.seed(42 + int(density * 1000))  # Different seed per density
        random.seed(42 + int(density * 1000))
        print(f"\n=== OBSTACLE DENSITY: {density*100:.1f}% ===")
        
        # Step 1: Generate base environment (obstacles only, no NFZs yet)
        print("Step 1: Generating base environment (obstacles only)...")
        
        width, height, depth = grid_size
        obstacle_levels = min(4, depth)  # Only use lower 4 levels for obstacles
        
        # Generate permanent obstacles (consistent for all NFZ configurations)
        permanent_obstacles = set()
        lower_level_cells = width * height * obstacle_levels
        actual_num_obstacles = int(density * lower_level_cells)
        
        while len(permanent_obstacles) < actual_num_obstacles:
            # Place obstacles only in lower levels (0-3)
            obs_x = np.random.randint(0, width)
            obs_y = np.random.randint(0, height)
            obs_z = np.random.randint(0, obstacle_levels)
            permanent_obstacles.add((obs_x, obs_y, obs_z))
        
        print(f"Generated {len(permanent_obstacles)} permanent obstacles for {density*100:.1f}% density")
        
        # Step 2: Generate agent scenarios (consistent for all NFZ configurations)
        print("Step 2: Generating agent scenarios...")
        
        # Create list of valid locations for agents
        valid_locations = []
        for z in range(depth):
            for y in range(height):
                for x in range(width):
                    coord = (x, y, z)
                    if coord not in permanent_obstacles:
                        valid_locations.append(coord)
        
        if len(valid_locations) < 2:
            print(f"Error: Not enough valid locations ({len(valid_locations)}) in the map.")
            continue
        
        # Generate agent scenarios (same for all NFZ counts)
        base_agent_scenarios = []
        for sim in range(num_scenarios_per_config):
            agents_in_scenario = []
            agent_starts_goals = set()
            agents_generated_count = 0
            max_attempts = agents_per_scenario * 100
            
            print(f"  Generating base scenario {sim} with {agents_per_scenario} agents...")
            
            attempts = 0
            while agents_generated_count < agents_per_scenario and attempts < max_attempts:
                attempts += 1
                
                try:
                    start, goal = random.sample(valid_locations, 2)
                except ValueError:
                    print(f"Error: Could not sample 2 distinct locations from {len(valid_locations)}.")
                    break
                
                if (start, goal) not in agent_starts_goals:
                    # Generate start times distributed across mission timeline
                    start_time = np.random.randint(1, 600)  # Will adjust based on NFZ timing later
                    radius = np.random.uniform(0.5, 2.0)
                    speed = np.random.uniform(1.0, 3.0)
                    
                    agents_in_scenario.append({
                        "id": agents_generated_count,
                        "start": start, 
                        "goal": goal, 
                        "start_time": start_time,
                        "radius": radius, 
                        "speed": speed
                    })
                    agent_starts_goals.add((start, goal))
                    agents_generated_count += 1
            
            if agents_generated_count < agents_per_scenario:
                print(f"Warning: Only generated {agents_generated_count}/{agents_per_scenario} agents after {attempts} attempts.")
            
            # Sort agents by start time and assign sequential IDs
            agents_in_scenario.sort(key=lambda agent: agent['start_time'])
            for i, agent in enumerate(agents_in_scenario):
                agent['id'] = i
            
            base_agent_scenarios.append(agents_in_scenario)
        
        print(f"Generated {len(base_agent_scenarios)} base agent scenarios")
        
        # Step 3: Generate NFZ configurations and create environment files
        for num_nfz in nfz_counts:
            current_config += 1
            print(f"\n--- Configuration {current_config}/{total_configs}: {density*100:.1f}% obstacles, {num_nfz} NFZs ---")
            
            # Create directory structure
            density_name = f"obstacles_{int(density*100)}pct"
            nfz_name = f"nfz_{num_nfz}"
            config_folder = os.path.join(output_directory, density_name, nfz_name)
            os.makedirs(config_folder, exist_ok=True)
            
            # Set separate random seed for NFZ generation (varies by NFZ count)
            nfz_seed = 1000 + int(density * 1000) + num_nfz
            np.random.seed(nfz_seed)
            random.seed(nfz_seed)
        
            # Generate NFZs for this configuration
            print(f"Generating {num_nfz} NFZs...")
            no_fly_zones_data = []
            all_nfz_voxels = set()  # Track all voxels used by any NFZ to avoid overlap
            
            for zone_id in range(num_nfz):
                print(f"  Generating NFZ {zone_id + 1}/{num_nfz}...")
                
                # Choose NFZ size
                min_size, max_size = nfz_size_range
                target_size = np.random.randint(min_size, max_size + 1)
                
                # Find a valid seed location in upper levels (NFZs in airspace)
                attempts = 0
                max_seed_attempts = 1000
                seed_coord = None
                
                while attempts < max_seed_attempts:
                    # Place NFZs in upper levels (4-9) where UAVs fly
                    nfz_x = np.random.randint(0, width)
                    nfz_y = np.random.randint(0, height)
                    nfz_z = np.random.randint(obstacle_levels, depth)  # Upper levels only
                    
                    candidate_seed = (nfz_x, nfz_y, nfz_z)
                    
                    if (candidate_seed not in permanent_obstacles and 
                        candidate_seed not in all_nfz_voxels):
                        seed_coord = candidate_seed
                        break
                    attempts += 1
                
                if seed_coord is None:
                    print(f"    Warning: Could not find valid seed location for NFZ {zone_id}. Skipping.")
                    continue
                
                # Grow NFZ using BFS
                current_nfz_voxels = {seed_coord}
                queue = [seed_coord]
                attempts = 0
                max_attempts = target_size * 10
                
                all_nfz_voxels.add(seed_coord)
                
                while len(current_nfz_voxels) < target_size and queue and attempts < max_attempts:
                    current_voxel = queue.pop(0)
                    attempts += 1
                    
                    neighbors = get_neighbors(current_voxel, grid_size, obstacles=permanent_obstacles)
                    random.shuffle(neighbors)
                    
                    for neighbor in neighbors:
                        # Ensure NFZ stays in upper levels and doesn't overlap
                        if (neighbor[2] >= obstacle_levels and  # Stay in upper levels
                            neighbor not in permanent_obstacles and
                            neighbor not in all_nfz_voxels and
                            neighbor not in current_nfz_voxels):
                            
                            current_nfz_voxels.add(neighbor)
                            all_nfz_voxels.add(neighbor)
                            queue.append(neighbor)
                            
                            if len(current_nfz_voxels) >= target_size:
                                break
                    
                    if len(current_nfz_voxels) >= target_size:
                        break
                
                if not current_nfz_voxels:
                    print(f"    Warning: Failed to generate any voxels for NFZ {zone_id}. Skipping.")
                    continue
                
                # Assign time interval for dynamic behavior
                min_t_start, max_t_end = nfz_time_range
                if min_t_start >= max_t_end:
                    print(f"    Warning: Invalid time range {nfz_time_range} for NFZ {zone_id}. Using default [60, 600).")
                    min_t_start, max_t_end = 60, 600
                
                # Create time intervals that ensure NFZs appear and disappear during mission
                start_time = np.random.randint(min_t_start, max_t_end - 60)  # Ensure at least 60s duration
                end_time = np.random.randint(start_time + 60, max_t_end + 1)  # At least 60s active
                
                no_fly_zones_data.append({
                    "id": zone_id,
                    "start_time": start_time,
                    "end_time": end_time,
                    "voxels": current_nfz_voxels
                })
                
                print(f"    Generated NFZ {zone_id}: {len(current_nfz_voxels)} voxels, active from t={start_time} to t={end_time}")
            
            # Write environment.3dmap file
            map_filename = os.path.join(config_folder, "environment.3dmap")
            with open(map_filename, "w") as map_file:
                # Header
                map_file.write(f"{width} {height} {depth}\n")
                
                # Permanent Obstacles
                map_file.write(f"{len(permanent_obstacles)}\n")
                sorted_obstacles = sorted(list(permanent_obstacles))
                for obs in sorted_obstacles:
                    map_file.write(f"{obs[0]} {obs[1]} {obs[2]}\n")
                
                # No-Fly Zones
                map_file.write(f"{len(no_fly_zones_data)}\n")
                for zone in no_fly_zones_data:
                    # Metadata line for the zone
                    map_file.write(f"{zone['id']} {zone['start_time']} {zone['end_time']} {len(zone['voxels'])}\n")
                    # Voxel coordinates for the zone
                    sorted_voxels = sorted(list(zone['voxels']))
                    for voxel in sorted_voxels:
                        map_file.write(f"{voxel[0]} {voxel[1]} {voxel[2]}\n")
            
            print(f"    Saved environment to {map_filename}")
            
            # Write scenario files using base agent scenarios
            for sim, agents_in_scenario in enumerate(base_agent_scenarios):
                # Adjust agent start times to interact with NFZ time windows
                adjusted_agents = []
                for agent in agents_in_scenario:
                    adjusted_agent = agent.copy()
                    
                    # Distribute start times to interact with NFZ periods
                    if len(no_fly_zones_data) > 0:
                        earliest_nfz = min(zone["start_time"] for zone in no_fly_zones_data)
                        latest_nfz = max(zone["end_time"] for zone in no_fly_zones_data)
                        
                        # Distribute start times across the NFZ timeline
                        time_options = [
                            np.random.randint(1, earliest_nfz),  # Before NFZ activation
                            np.random.randint(earliest_nfz, latest_nfz),  # During NFZ period
                            np.random.randint(latest_nfz, latest_nfz + 300)  # After NFZ deactivation
                        ]
                        adjusted_agent['start_time'] = np.random.choice(time_options)
        else:
                        adjusted_agent['start_time'] = np.random.randint(1, 600)
                    
                    adjusted_agents.append(adjusted_agent)
                
                # Sort by start time and reassign IDs
                adjusted_agents.sort(key=lambda agent: agent['start_time'])
                for i, agent in enumerate(adjusted_agents):
                    agent['id'] = i
                
                # Save scenario file
                scen_filename = os.path.join(config_folder, f"scenario_{sim}.3dscen")
                with open(scen_filename, "w") as scen_file:
                    scen_file.write(f"{width} {height} {depth}\n")
                    scen_file.write(f"{len(adjusted_agents)}\n")
                    for agent in adjusted_agents:
                        scen_file.write(f"{agent['start'][0]} {agent['start'][1]} {agent['start'][2]} "
                                        f"{agent['goal'][0]} {agent['goal'][1]} {agent['goal'][2]} "
                                        f"{agent['start_time']} {agent['radius']:.2f} {agent['speed']:.2f} "
                                        f"0\n")
            
            print(f"    Generated {len(base_agent_scenarios)} scenario files")
    
    print(f"\n=== Experiment 3: NFZ Scenario Generation Complete ===")
    print(f"Generated scenarios in: {output_directory}")
    print(f"Key improvement: Base environment (obstacles + agent positions) is now IDENTICAL across NFZ counts!")
    print(f"Only NFZ placement and count varies between configurations.")
    print(f"Configurations:")
    for density in obstacle_densities:
        for num_nfz in nfz_counts:
            print(f"  - {density*100:.1f}% obstacles, {num_nfz} NFZ(s): 20 scenarios with {agents_per_scenario} agents each")
    
    print(f"Total configurations: {total_configs}")
    print(f"Total scenario files: {total_configs * num_scenarios_per_config}")
    
    # Print folder structure
    print(f"\n=== Generated Folder Structure ===")
    for density in obstacle_densities:
        density_name = f"obstacles_{int(density*100)}pct"
        print(f"{output_directory}/{density_name}/")
        for num_nfz in nfz_counts:
            nfz_name = f"nfz_{num_nfz}"
            print(f"  └── {nfz_name}/")
            print(f"      ├── environment.3dmap")
            for i in range(num_scenarios_per_config):
                print(f"      ├── scenario_{i}.3dscen")
        print()

if __name__ == "__main__":
    main() 