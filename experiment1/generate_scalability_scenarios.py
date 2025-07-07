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
    grid_size=(100, 100, 4),
    obstacle_density=0.0,
    output_folder="experiment1"
):
    """
    Generates a single .3dmap file with specified obstacle density for scalability testing.
    Adapted from the NFZ generation but simplified for scalability evaluation.
    """
    width, height, depth = grid_size
    num_permanent_obstacles = int(obstacle_density * width * height * depth)

    # Create specific folder for this obstacle density
    density_folder = os.path.join(output_folder, f"obstacles_{int(obstacle_density*100)}pct")
    os.makedirs(density_folder, exist_ok=True)

    # --- Generate Permanent Obstacles ---
    permanent_obstacles = set()
    while len(permanent_obstacles) < num_permanent_obstacles:
        # Ensure obstacle is within bounds
        obs_x = np.random.randint(0, width)
        obs_y = np.random.randint(0, height)
        obs_z = np.random.randint(0, depth)
        permanent_obstacles.add((obs_x, obs_y, obs_z))
    
    print(f"Generated {len(permanent_obstacles)} permanent obstacles (density: {obstacle_density*100:.1f}%).")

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
    num_simulations=10,
    obstacle_density=0.0
):
    """
    Generates .3dscen files for scalability testing with 1000 agents per scenario.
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

    # --- Generate Scenarios ---
    for sim in range(num_simulations):
        all_agents_in_scenario = []
        agent_starts_goals = set()  # Avoid duplicate start/goal pairs within a scenario
        agents_generated_count = 0
        max_total_attempts_overall = num_agents * 1000  # Safety break

        print(f"Generating scenario {sim} with {num_agents} agents...")

        # Generate all agents with random start times (no grouping for scalability)
        attempts = 0
        while agents_generated_count < num_agents and attempts < max_total_attempts_overall:
            attempts += 1
            
            try:
                start, goal = random.sample(valid_locations, 2)
            except ValueError:
                print(f"Error: Could not sample 2 distinct locations from {len(valid_locations)}. Check map.")
                return

            if (start, goal) not in agent_starts_goals:
                # Generate start times with grouping: some agents start at same time
                # 20% of agents start at common times (every 2 minutes)
                # 80% get random times within 20 minutes
                if np.random.random() < 0.2:
                    # Group start times: every 120 seconds (2 minutes) for 20 minutes
                    common_times = [1, 120, 240, 360, 480, 600, 720, 840, 960, 1080, 1200]
                    start_time = np.random.choice(common_times)
                else:
                    # Random start time between 1 and 1200 (20 minutes)
                    start_time = np.random.randint(1, 1201)
                
                radius = np.random.uniform(0.5, 2.0)
                speed = np.random.uniform(1, 5)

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
    obstacle_densities = [0.0, 0.05, 0.10, 0.25, 0.50]  # 0%, 5%, 10%, 25%, 50%
    num_scenarios_per_density = 10
    agents_per_scenario = 1000  # Each scenario contains 1000 agents
    
    # Grid size - using same size as existing scenarios
    grid_size = (100, 100, 4)  # 100x100x4 = 40,000 total cells
    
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