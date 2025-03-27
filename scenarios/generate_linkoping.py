import random
import numpy as np
from scipy.spatial import KDTree
import re  # Add this import at the top

def generate_linkoping_scenario(map_file, num_agents, output_file):
    """Generate valid UAV scenarios for Linköping 3D map with physics parameters"""
    
    # Load 3D map data
    with open(map_file, 'r') as f:
        lines = f.readlines()
        cols, rows, depth = map(int, lines[0].split())
        
        # Handle large obstacle lists efficiently
        obstacle_line = lines[1].strip().replace('\n', ' ').replace(',', ' ')
        obstacles = set()
        buffer = []
        for char in obstacle_line:
            if char.isdigit():
                buffer.append(char)
            elif buffer:
                obstacles.add(int(''.join(buffer)))
                buffer = []
        if buffer:  # Catch last number
            obstacles.add(int(''.join(buffer)))
    
    print(f"Loaded Linköping 3D map: {cols}x{rows}x{depth}, {len(obstacles)} obstacles")

    # Physics parameter ranges (adjust based on UAV specs)
    START_TIME_RANGE = (0, 300)    # Start time in seconds (0-5 mins)
    RADIUS_RANGE = (0.5, 1.5)      # UAV radius in meters (including safety margin)
    SPEED_RANGE = (5.0, 15.0)      # Cruise speed in m/s (18-54 km/h)
    SAFETY_DISTANCE = 0.5          # Minimum separation distance in meters

    free_space = [loc for loc in range(cols*rows*depth) if loc not in obstacles]
    kd_tree = KDTree(np.array([(loc//(rows*cols), (loc//cols)%rows, loc%cols) 
                              for loc in free_space]))

    def is_connected_3d(start, goal):
        """Optimized BFS with early exit and obstacle pre-check"""
        if start == goal:
            return True
        
        visited = np.zeros(cols*rows*depth, dtype=bool)
        queue = [start]
        visited[start] = True
        
        while queue:
            current = queue.pop(0)
            
            # Get 3D coordinates
            z = current // (rows*cols)
            y = (current // cols) % rows
            x = current % cols
            
            # Check all 6 directions
            for dz, dy, dx in [(-1,0,0),(1,0,0),(0,-1,0),(0,1,0),(0,0,-1),(0,0,1)]:
                nz = z + dz
                ny = y + dy
                nx = x + dx
                
                if 0 <= nz < depth and 0 <= ny < rows and 0 <= nx < cols:
                    neighbor = nz*rows*cols + ny*cols + nx
                    
                    if neighbor == goal:
                        return True
                    
                    if not visited[neighbor] and neighbor not in obstacles:
                        visited[neighbor] = True
                        queue.append(neighbor)
        
        return False

    agents = []
    attempts = 0
    max_attempts = num_agents * 1000  # Prevent infinite loops

    while len(agents) < num_agents and attempts < max_attempts:
        attempts += 1
        
        # Generate random start and goal
        start, goal = random.sample(free_space, 2)
        
        # Skip if start/goal are too close (3D distance check)
        start_xyz = np.array(np.unravel_index(start, (depth, rows, cols)))
        goal_xyz = np.array(np.unravel_index(goal, (depth, rows, cols)))
        if np.linalg.norm(start_xyz - goal_xyz) < 5:  # Minimum 5 cell distance
            continue
            
        # Check connectivity
        if not is_connected_3d(start, goal):
            continue
            
        # Generate physics parameters
        start_time = random.randint(*START_TIME_RANGE)
        radius = round(random.uniform(*RADIUS_RANGE), 2)
        speed = round(random.uniform(*SPEED_RANGE), 2)
        
        # Add safety distance to radius
        radius += SAFETY_DISTANCE
        
        agents.append({
            'start': start,
            'goal': goal,
            'start_time': start_time,
            'radius': radius,
            'speed': speed
        })
    
    if len(agents) < num_agents:
        raise RuntimeError(f"Failed to generate {num_agents} valid agents after {max_attempts} attempts")

    # Write to scenario file
    with open(output_file, 'w') as f:
        f.write(f"{cols} {rows} {depth}\n")
        f.write(f"{num_agents}\n")
        for i, agent in enumerate(agents):
            sz, sy, sx = np.unravel_index(agent['start'], (depth, rows, cols))
            gz, gy, gx = np.unravel_index(agent['goal'], (depth, rows, cols))
            f.write(
                f"{i+1}\t"  # Agent ID
                f"{sx}\t{sy}\t{sz}\t"  # Start (x,y,z)
                f"{gx}\t{gy}\t{gz}\t"  # Goal (x,y,z)
                f"{agent['start_time']}\t"  # Start time (s)
                f"{agent['radius']:.2f}\t"  # Radius (m)
                f"{agent['speed']:.2f}\n"   # Speed (m/s)
            )

    print(f"Generated {num_agents} UAVs in {output_file}")

# Example usage:
if __name__ == "__main__":
    generate_linkoping_scenario(
        map_file="uav_scenarios/Linkoping3DMap.3dmap",
        num_agents=100,
        output_file="uav_scenarios/LinkopingScenario_2.3dscen"
    )