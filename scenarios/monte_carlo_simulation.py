import numpy as np
import os

def generate_uav_scenarios(grid_size=(100, 100, 4), obstacle_density=0.05, num_agents=50, num_simulations=30, output_folder="scenarios"):
    """
    Generate Monte Carlo simulations for UAV path planning scenarios and save them in .3dmap and .3dscen formats.
    """
    width, height, depth = grid_size
    num_obstacles = int(obstacle_density * width * height * depth)
    
    os.makedirs(output_folder, exist_ok=True)
    
    # Generate obstacles once and save to a single .3dmap file
    obstacles = set()
    while len(obstacles) < num_obstacles:
        obstacle = tuple(np.random.randint(0, [width, height, depth]))
        obstacles.add(obstacle)
    
    map_filename = os.path.join(output_folder, "environment.3dmap")
    with open(map_filename, "w") as map_file:
        map_file.write(f"{width} {height} {depth}\n")
        map_file.write(f"{len(obstacles)}\n")
        for obs in obstacles:
            map_file.write(f"{obs[0]} {obs[1]} {obs[2]}\n")
    
    # Generate different scenarios with the same obstacles
    for sim in range(num_simulations):
        agents = []
        for _ in range(num_agents):
            while True:
                start = tuple(np.random.randint(0, [width, height, depth]))
                goal = tuple(np.random.randint(0, [width, height, depth]))
                start_time = np.random.randint(1, 1801)  # Random start time between 1s and 1800s
                radius = np.random.uniform(1.5, 3.0)  # Random radius between 1.5m and 3.0m
                speed = np.random.uniform(5, 15)      # Random speed between 5m/s and 15m/s
                safety_distance = 20.0  # Match C++ global_safety_distance
                
                if start != goal and start not in obstacles and goal not in obstacles:
                    optimal_path = []  # Placeholder for future path computation
                    agents.append({
                        "start": start, "goal": goal, "start_time": start_time,
                        "radius": radius, "speed": speed, "optimal_path": optimal_path
                    })
                    break
        
        # Sort agents by their start time in increasing order
        agents.sort(key=lambda agent: agent['start_time'])
        
        # Save to .3dscen file
        scen_filename = os.path.join(output_folder, f"scenario_{sim}.3dscen")
        with open(scen_filename, "w") as scen_file:
            scen_file.write(f"{width} {height} {depth}\n")
            scen_file.write(f"{num_agents}\n")
            for agent in agents:
                scen_file.write(f"{agent['start'][0]} {agent['start'][1]} {agent['start'][2]} "
                                f"{agent['goal'][0]} {agent['goal'][1]} {agent['goal'][2]} "
                                f"{agent['start_time']} {agent['radius']:.2f} {agent['speed']:.2f} "
                                f"{len(agent['optimal_path'])}\n")
                for step in agent['optimal_path']:
                    scen_file.write(f"{step[0]} {step[1]} {step[2]}\n")
    
    print(f"Saved 1 environment file and {num_simulations} scenarios in {output_folder} folder.")

# Example usage
generate_uav_scenarios(num_agents=1000, num_simulations=10, output_folder="uav_scenarios")
