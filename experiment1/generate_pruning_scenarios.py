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

def generate_scalability_environment(
    grid_size=(100, 100, 10),
    obstacle_density=0.0,
    output_folder="experiment1"
):
    """
    Generates a single .3dmap file with specified obstacle density for scalability testing.
    Obstacles are placed only in the lower 4 levels (0-3) to create a layered environment
    with clear airspace above for UAV operations.
    """
    width, height, depth = grid_size

    # Create specific folder for this obstacle density
    density_folder = os.path.join(output_folder, f"obstacles_{int(obstacle_density*100)}pct")
    os.makedirs(density_folder, exist_ok=True)

    # --- Generate Permanent Obstacles (only in lower 4 levels) ---
    permanent_obstacles = set()
    obstacle_levels = min(4, depth)  # Only use lower 4 levels for obstacles
    
    # Calculate obstacle density based on ONLY the lower levels (realistic for UAV scenarios)
    lower_level_cells = width * height * obstacle_levels
    actual_num_obstacles = int(obstacle_density * lower_level_cells)
    
    while len(permanent_obstacles) < actual_num_obstacles:
        # Place obstacles only in lower levels (0-3)
        obs_x = np.random.randint(0, width)
        obs_y = np.random.randint(0, height)
        obs_z = np.random.randint(0, obstacle_levels)  # Only lower 4 levels
        permanent_obstacles.add((obs_x, obs_y, obs_z))
    
    # Calculate actual densities for clarity
    total_cells = width * height * depth
    lower_level_density = len(permanent_obstacles) / lower_level_cells * 100
    overall_density = len(permanent_obstacles) / total_cells * 100
    
    print(f"Generated {len(permanent_obstacles)} permanent obstacles:")
    print(f"  - Density in lower {obstacle_levels} levels (0-{obstacle_levels-1}): {lower_level_density:.1f}%")
    print(f"  - Overall 3D density: {overall_density:.1f}%")
    print(f"  - Upper levels ({obstacle_levels}-{depth-1}): 0% (clear airspace)")

    # --- Write to .3dmap file ---
    map_filename = os.path.join(density_folder, "environment.3dmap")
    with open(map_filename, "w") as map_file:
        # Header
        map_file.write(f"{width} {height} {depth}\n")

        # Permanent Obstacles
        map_file.write(f"{len(permanent_obstacles)}\n")
        # Sort obstacles for consistent output
        sorted_obstacles = sorted(list(permanent_obstacles))
        for obs in sorted_obstacles:
            map_file.write(f"{obs[0]} {obs[1]} {obs[2]}\n")

        # No NFZ zones for scalability testing (simplified)
        map_file.write("0\n")

    print(f"Saved environment to {map_filename}")
    return map_filename

def generate_scalability_scenarios(
    map_filename,
    num_agents=1000,  # Always generate 1000 agents per scenario
    num_simulations=20,
    obstacle_density=0.0
):
    """
    Generates .3dscen files optimized for high PP (Priority Planning) success rates.
    
    PP Optimizations implemented:
    - Larger hub radius (33% of map width) for more space
    - Wider temporal spacing (5-minute intervals with 2-minute random offset)
    - Minimum 3-cell distance between agent start positions
    - Extended time horizon (50 minutes) to reduce congestion
    
    Based on the existing NFZ scenario generation but adapted for scalability.
    """
    # Get the directory where the map file is located
    output_folder = os.path.dirname(map_filename)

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
                if not line: 
                    raise EOFError("Unexpected end of file reading permanent obstacles")
                x, y, z = map(int, line.strip().split())
                permanent_obstacles.add((x, y, z))
            # We STOP reading here - don't need NFZ data for scalability testing
            print(f"Read map dimensions ({width}x{height}x{depth}) and {len(permanent_obstacles)} permanent obstacles from {map_filename}")

    except FileNotFoundError:
        print(f"Error: Map file '{map_filename}' not found for scenario generation.")
        return
    except Exception as e:
        print(f"Error reading map file '{map_filename}' for scenario generation: {e}")
        return

    if width == 0:  # Check if map reading failed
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

    # --- Create 3 Hub Zones for Better Distribution ---
    def create_hub_zones(width, height, depth, valid_locations, permanent_obstacles):
        """Create 3 well-distributed hub zones for agent takeoff/landing"""
        
        # Define 3 hub centers at the same realistic building-top altitude
        base_altitude = 4  # Building-top level (just above obstacle levels 0-3)
        hub_centers = [
            (width // 5, height // 5, base_altitude),        # Bottom-left hub (level 4)
            (4 * width // 5, height // 5, base_altitude),    # Bottom-right hub (level 4)  
            (width // 2, 4 * height // 5, base_altitude)     # Top-center hub (level 4)
        ]
        
        hub_radius = min(width, height) // 3  # Even larger hub radius (about 33 cells for 100x100 map) for better PP success
        hub_zones = []
        
        for center_x, center_y, center_z in hub_centers:
            hub_locations = []
            
            # Find valid locations within hub radius at the same level
            for z in range(center_z, center_z + 1):  # Only at hub level (level 4)
                for y in range(max(0, center_y - hub_radius), min(height, center_y + hub_radius + 1)):
                    for x in range(max(0, center_x - hub_radius), min(width, center_x + hub_radius + 1)):
                        # Check if within circular radius and not an obstacle
                        distance = ((x - center_x) ** 2 + (y - center_y) ** 2) ** 0.5
                        if distance <= hub_radius and (x, y, z) not in permanent_obstacles:
                            hub_locations.append((x, y, z))
            
            if len(hub_locations) > 0:
                hub_zones.append(hub_locations)
                print(f"  Hub at ({center_x}, {center_y}, {center_z}) has {len(hub_locations)} valid locations")
        
        return hub_zones

    # --- Generate Scenarios ---
    for sim in range(num_simulations):
        all_agents_in_scenario = []
        agent_starts_goals = set()  # Avoid duplicate start/goal pairs within a scenario
        agents_generated_count = 0
        max_total_attempts_overall = num_agents * 1000  # Safety break

        print(f"Generating scenario {sim} with {num_agents} agents using hub-based distribution with exclusive territories...")

        # Create hub zones for this scenario
        hub_zones = create_hub_zones(width, height, depth, valid_locations, permanent_obstacles)
        
        if len(hub_zones) < 3:
            print(f"Warning: Only found {len(hub_zones)} valid hub zones, falling back to random placement")
            use_hubs = False
        else:
            use_hubs = True
            print(f"  Using 3 hub zones with {[len(hub) for hub in hub_zones]} locations each")

        # Generate agents using hub-based distribution with exclusive territories
        attempts = 0
        while agents_generated_count < num_agents and attempts < max_total_attempts_overall:
            attempts += 1
            
            if use_hubs:
                # Assign agents evenly to hubs (round-robin)
                hub_idx = agents_generated_count % len(hub_zones)
                
                # Start position: within assigned hub
                start = random.choice(hub_zones[hub_idx])
                
                # Goal position: anywhere EXCEPT inside other hubs
                goal_attempts = 0
                goal = None
                while goal_attempts < 100:
                    candidate_goal = random.choice(valid_locations)
                    
                    # Check if goal is inside any OTHER hub (not the agent's own hub)
                    goal_in_other_hub = False
                    for other_hub_idx, other_hub in enumerate(hub_zones):
                        if other_hub_idx != hub_idx and candidate_goal in other_hub:
                            goal_in_other_hub = True
                            break
                    
                    if not goal_in_other_hub:
                        goal = candidate_goal
                        break
                    goal_attempts += 1
                
                if goal is None:
                    # Fallback: use random goal if we couldn't find one outside other hubs
                    goal = random.choice(valid_locations)
            else:
                # Fallback to random placement
                try:
                    start, goal = random.sample(valid_locations, 2)
                except ValueError:
                    print(f"Error: Could not sample 2 distinct locations from {len(valid_locations)}. Check map.")
                    return

            # Check minimum distance constraint to reduce conflicts
            min_distance_ok = True
            if use_hubs and len(all_agents_in_scenario) > 0:
                # Ensure minimum distance of 3 cells between agent start positions
                min_distance = 3
                for existing_agent in all_agents_in_scenario:
                    existing_start = existing_agent["start"]
                    distance = ((start[0] - existing_start[0])**2 + 
                               (start[1] - existing_start[1])**2 + 
                               (start[2] - existing_start[2])**2)**0.5
                    if distance < min_distance:
                        min_distance_ok = False
                        break
            
            if (start, goal) not in agent_starts_goals and min_distance_ok:
                # Generate start times optimized for PP success
                if use_hubs:
                    # Spread start times more to reduce congestion for PP planning
                    # Use staggered intervals with larger gaps (every 5 minutes = 300s)
                    common_intervals = [1, 300, 600, 900, 1200, 1500, 1800, 2100, 2400, 2700, 3000]
                    base_time = np.random.choice(common_intervals)
                    # Add larger random offset (0-120 seconds) to spread agents more
                    start_time = base_time + np.random.randint(0, 121)
                else:
                    # Random start time with wider spread (50 minutes)
                    start_time = np.random.randint(1, 3001)
                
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

        # Sort agents by start time for better planning order
        all_agents_in_scenario.sort(key=lambda agent: agent['start_time'])

        # Assign final sequential IDs
        for i, agent in enumerate(all_agents_in_scenario):
            agent['id'] = i

        # Save to .3dscen file in the same folder as the map
        scen_filename = os.path.join(output_folder, f"scenario_{sim}.3dscen")
        with open(scen_filename, "w") as scen_file:
            scen_file.write(f"{width} {height} {depth}\n")
            scen_file.write(f"{len(all_agents_in_scenario)}\n")  # Use actual number generated
            for agent in all_agents_in_scenario:
                scen_file.write(f"{agent['start'][0]} {agent['start'][1]} {agent['start'][2]} "
                                f"{agent['goal'][0]} {agent['goal'][1]} {agent['goal'][2]} "
                                f"{agent['start_time']} {agent['radius']:.2f} {agent['speed']:.2f} "
                                f"0\n")

    print(f"Generated {num_simulations} scenario files for {obstacle_density*100:.1f}% obstacle density")

# --- Main Execution ---
def main():
    """
    Main function to generate scalability test scenarios with different obstacle densities.
    Based on the existing monte_carlo_simulation_nfz.py but adapted for scalability evaluation.
    """
    print("=== Scalability Scenario Generation ===")
    
    # Configuration for scalability testing
    output_directory = "experiment1"
    obstacle_densities = [0.05, 0.10, 0.25]  # 5%, 10%, 25% in LOWER 4 levels only
    num_scenarios_per_density = 20
    agents_per_scenario = 1000  # Each scenario contains 1000 agents
    
    # Grid size - layered environment for UAV operations
    grid_size = (100, 100, 10)  # 100x100x10 = 100,000 total cells
    # Levels 0-3: Ground level with obstacles (40,000 cells)
    # Levels 4-9: Clear airspace for UAV operations (60,000 cells)
    
    # Set random seed for reproducibility
    np.random.seed(42)
    random.seed(42)
    
    # Create output directory
    os.makedirs(output_directory, exist_ok=True)
    
    # Generate scenarios for each obstacle density
    for density in obstacle_densities:
        print(f"\n--- Generating scenarios for obstacle density: {density*100:.1f}% ---")
        
        # Generate map for this density
        map_filename = generate_scalability_environment(
            grid_size=grid_size,
            obstacle_density=density,
            output_folder=output_directory
        )
        
        # Generate scenarios using this map
        if map_filename and os.path.exists(map_filename):
            generate_scalability_scenarios(
                map_filename=map_filename,
                num_agents=agents_per_scenario,
                num_simulations=num_scenarios_per_density,
                obstacle_density=density
            )
        else:
            print(f"Failed to generate map for density {density*100:.1f}%, skipping scenarios.")
    
    print(f"\n=== Scalability Scenario Generation Complete ===")
    print(f"Generated scenarios in: {output_directory}")
    print(f"Obstacle densities: {[f'{d*100:.1f}%' for d in obstacle_densities]}")
    print(f"Scenarios per density: {num_scenarios_per_density}")
    print(f"Agents per scenario: {agents_per_scenario}")
    print(f"Total scenario files: {len(obstacle_densities) * num_scenarios_per_density}")
    
    # Print folder structure
    print(f"\n=== Generated Folder Structure ===")
    for density in obstacle_densities:
        folder_name = f"obstacles_{int(density*100)}pct"
        print(f"{output_directory}/{folder_name}/")
        print(f"  ├── environment.3dmap")
        for i in range(num_scenarios_per_density):
            print(f"  ├── scenario_{i}.3dscen")
        print()
    


if __name__ == "__main__":
    main() 