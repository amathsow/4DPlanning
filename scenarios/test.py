# write a function that simulate agents mouvementin pathx.txt and environmnt in environment.3dmap

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import matplotlib.animation as animation
import re
import os
import sys
from matplotlib.colors import LinearSegmentedColormap

# Let matplotlib choose the best available backend
# import matplotlib
# matplotlib.use('TkAgg')  # Try TkAgg or Qt5Agg

def parse_3dmap(map_file):
    """Parse a 3D map file and return the obstacles as a list of (x, y, z) coordinates."""
    obstacles = []
    
    with open(map_file, 'r') as f:
        # Read dimensions
        dimensions = f.readline().strip().split()
        width, height, depth = map(int, dimensions)
        
        # Read number of obstacles
        num_obstacles = int(f.readline().strip())
        
        # Read obstacle coordinates
        for _ in range(num_obstacles):
            line = f.readline().strip().split()
            if len(line) == 3:
                x, y, z = map(int, line)
                obstacles.append((x, y, z))
    
    print(f"Loaded map with dimensions: {width}x{height}x{depth}")
    print(f"Loaded {len(obstacles)} obstacles")
    return obstacles, (width, height, depth)

def parse_paths(paths_file):
    """Parse a paths file and return a dictionary of agent paths and their properties."""
    paths = {}
    agent_properties = {}
    
    with open(paths_file, 'r') as f:
        for line in f:
            # Extract agent ID and properties
            match = re.match(r'Agent (\d+) \[Radius: ([0-9.]+), Speed: ([0-9.]+), Start Time: ([0-9.]+)\]:(.*)', line)
            if match:
                agent_id = int(match.group(1))
                radius = float(match.group(2))
                speed = float(match.group(3))
                start_time = float(match.group(4))
                path_str = match.group(5)
                
                # Extract coordinates from path
                coords = re.findall(r'\((\d+),(\d+),(\d+)\)', path_str)
                path = [(int(x), int(y), int(z)) for x, y, z in coords]
                
                paths[agent_id] = path
                agent_properties[agent_id] = {
                    'radius': radius,
                    'speed': speed,
                    'start_time': start_time
                }
                print(f"Loaded agent {agent_id} with {len(path)} steps, radius: {radius}, speed: {speed}")
    
    print(f"Total agents loaded: {len(paths)}")
    return paths, agent_properties

def interpolate_path(path, agent_speed, base_speed=1.5, base_frames=5):
    """
    Interpolate a path to create smoother animations, taking agent speed into account.
    
    Faster agents will have fewer frames per step (moving faster through the grid),
    while slower agents will have more frames (moving slower).
    
    Args:
        path: The original path as list of (x,y,z) coordinates
        agent_speed: The speed of this specific agent
        base_speed: A reference speed to scale from
        base_frames: The number of frames to use for an agent moving at base_speed
    """
    if len(path) <= 1:
        return path
    
    # Calculate frames per step based on agent speed (inverse relationship)
    # Faster agents get fewer frames (move faster), slower agents get more frames (move slower)
    speed_ratio = base_speed / agent_speed
    num_frames_per_step = max(1, int(base_frames * speed_ratio))
    
    interpolated_path = []
    
    for i in range(len(path) - 1):
        x1, y1, z1 = path[i]
        x2, y2, z2 = path[i + 1]
        
        for j in range(num_frames_per_step):
            t = j / num_frames_per_step
            x = x1 + t * (x2 - x1)
            y = y1 + t * (y2 - y1)
            z = z1 + t * (z2 - z1)
            interpolated_path.append((x, y, z))
    
    # Add the last point
    interpolated_path.append(path[-1])
    
    return interpolated_path

def visualize_paths(map_file, paths_file, output_file=None, base_frames_per_step=5):
    """Visualize agent paths in a 3D environment."""
    # Parse input files
    obstacles, (width, height, depth) = parse_3dmap(map_file)
    paths, agent_properties = parse_paths(paths_file)
    
    if not paths:
        print("ERROR: No valid paths found in the paths file!")
        return None
    
    # Interpolate paths for smoother animation, respecting agent speeds
    interpolated_paths = {}
    max_length = 0
    min_speed = float('inf')
    max_speed = 0
    
    # Find min and max speeds for normalization
    for agent_id, props in agent_properties.items():
        min_speed = min(min_speed, props['speed'])
        max_speed = max(max_speed, props['speed'])
    
    print(f"Agent speed range: {min_speed:.2f} to {max_speed:.2f}")
    
    # Calculate a base speed (average of min and max)
    base_speed = (min_speed + max_speed) / 2
    
    for agent_id, path in paths.items():
        agent_speed = agent_properties[agent_id]['speed']
        interpolated_path = interpolate_path(path, agent_speed, base_speed, base_frames_per_step)
        
        # Account for agent start time by adding empty positions at the beginning
        start_time_frames = int(agent_properties[agent_id]['start_time'] / 10)  # Scale down start time
        if start_time_frames > 0:
            # Add stationary points at the start position
            start_position = path[0] if path else (0, 0, 0)
            initial_positions = [start_position] * start_time_frames
            interpolated_path = initial_positions + interpolated_path
        
        interpolated_paths[agent_id] = interpolated_path
        max_length = max(max_length, len(interpolated_path))
        
        print(f"Agent {agent_id}: Speed {agent_speed:.2f}, Path length {len(path)}, " +
              f"Interpolated to {len(interpolated_path)} frames")
    
    print(f"Maximum interpolated path length: {max_length} frames")
    
    # Pad shorter paths with their final position
    for agent_id, path in interpolated_paths.items():
        if len(path) < max_length:
            final_pos = path[-1]
            interpolated_paths[agent_id] = path + [final_pos] * (max_length - len(path))
    
    # Create figure and 3D axis
    fig = plt.figure(figsize=(12, 10))
    ax = fig.add_subplot(111, projection='3d')
    
    # Set axis limits
    ax.set_xlim(0, width)
    ax.set_ylim(0, height)
    ax.set_zlim(0, depth)
    
    # Set labels
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title('UAV Path Visualization (Speed-Aware)')
    
    # Plot obstacles - limit to a smaller random sample if there are too many
    if obstacles:
        if len(obstacles) > 500:
            # Sample a subset of obstacles to avoid cluttering the visualization
            indices = np.random.choice(len(obstacles), 500, replace=False)
            sample_obstacles = [obstacles[i] for i in indices]
            obstacle_x, obstacle_y, obstacle_z = zip(*sample_obstacles)
            print(f"Showing 500 random obstacles (of {len(obstacles)} total)")
        else:
            obstacle_x, obstacle_y, obstacle_z = zip(*obstacles)
        
        ax.scatter(obstacle_x, obstacle_y, obstacle_z, c='gray', marker='s', s=100, alpha=0.5, label='Obstacles')
    
    # Create a custom colormap for agents
    num_agents = len(paths)
    colors = plt.cm.jet(np.linspace(0, 1, num_agents))
    
    # Create scatter plots for each agent's current position
    scatters = {}
    for i, agent_id in enumerate(sorted(paths.keys())):
        # Make the agent markers more visible and size based on radius
        # Use a more direct scaling to make size differences more apparent
        marker_size = agent_properties[agent_id]['radius'] * 30  # More direct scaling with radius
        scatter = ax.scatter([], [], [], c=[colors[i]], s=marker_size, 
                           label=f'Agent {agent_id} (Radius: {agent_properties[agent_id]["radius"]:.2f}, Speed: {agent_properties[agent_id]["speed"]:.2f})', 
                           marker='o', edgecolors='black')
        scatters[agent_id] = scatter
    
    # Create line plots for each agent's path history
    lines = {}
    for i, agent_id in enumerate(sorted(paths.keys())):
        line, = ax.plot([], [], [], c=colors[i], linewidth=2, alpha=0.7)
        lines[agent_id] = line
    
    # Add a legend - limit the number of agents shown in legend if there are many
    if len(paths) > 10:
        # Only show first 10 agents in legend
        legend_items = list(scatters.values())[:10]
        legend_labels = [f'Agent {i} (R: {agent_properties[i]["radius"]:.1f}, S: {agent_properties[i]["speed"]:.1f})' 
                        for i in sorted(paths.keys())[:10]]
        legend_labels.append('+ others')
        ax.legend(legend_items, legend_labels, loc='upper right', fontsize=8)
    else:
        ax.legend(loc='upper right')
    
    # Add timestamp text
    timestamp_text = ax.text2D(0.05, 0.95, "", transform=ax.transAxes, fontsize=12, 
                             bbox=dict(facecolor='white', alpha=0.7))
    
    def init():
        """Initialize the animation."""
        for scatter in scatters.values():
            scatter._offsets3d = (np.array([]), np.array([]), np.array([]))
        
        for line in lines.values():
            line.set_data([], [])
            line.set_3d_properties([])
        
        timestamp_text.set_text("")
        
        return list(scatters.values()) + list(lines.values()) + [timestamp_text]
    
    def animate(frame):
        """Update the animation for each frame."""
        for agent_id, scatter in scatters.items():
            if frame < len(interpolated_paths[agent_id]):
                x, y, z = interpolated_paths[agent_id][frame]
                scatter._offsets3d = ([x], [y], [z])
        
        for agent_id, line in lines.items():
            if frame < len(interpolated_paths[agent_id]):
                path = interpolated_paths[agent_id][:frame+1]
                xs, ys, zs = zip(*path) if path else ([], [], [])
                line.set_data(xs, ys)
                line.set_3d_properties(zs)
        
        # Update timestamp (assuming each step is 1 time unit)
        timestamp = frame / 10  # Scale down for nicer display
        timestamp_text.set_text(f"Time: {timestamp:.1f}")
        
        # Print status periodically to show progress
        if frame % 50 == 0:
            print(f"Rendering frame {frame}/{max_length} ({100*frame/max_length:.1f}%)")
        
        return list(scatters.values()) + list(lines.values()) + [timestamp_text]
    
    print("Starting animation...")
    
    # Create animation
    ani = animation.FuncAnimation(
        fig, animate, frames=max_length,
        init_func=init, blit=False, interval=50)
    
    # Save animation if output file is specified
    if output_file:
        print(f"Saving animation to {output_file}...")
        try:
            ani.save(output_file, writer='ffmpeg', fps=20)
            print(f"Animation saved to {output_file}")
        except Exception as e:
            print(f"Error saving animation: {e}")
            print("Continuing with display...")
    
    plt.tight_layout()
    print("Displaying animation. Close the window to continue...")
    plt.show()
    
    return ani

if __name__ == "__main__":
    # Default file paths
    map_file = "environment.3dmap"
    paths_file = "paths.txt"
    output_file = "uav_simulation.mp4"
    
    # Check if file paths are provided as command line arguments
    if len(sys.argv) > 1:
        paths_file = sys.argv[1]
    if len(sys.argv) > 2:
        map_file = sys.argv[2]
    if len(sys.argv) > 3:
        output_file = sys.argv[3]
    
    # Use absolute paths if not provided
    if not os.path.isabs(map_file):
        map_file = os.path.join("/home/amath/Documents/challenges/4DPlanning/scenarios/", map_file)
    if not os.path.isabs(paths_file):
        paths_file = os.path.join("/home/amath/Documents/challenges/4DPlanning/scenarios/", paths_file)
    
    # Print the files we're using
    print(f"Using paths file: {paths_file}")
    print(f"Using map file: {map_file}")
    print(f"Output will be saved to: {output_file}")
    
    # Ensure the files exist
    if not os.path.exists(map_file):
        print(f"Error: Map file '{map_file}' not found.")
        sys.exit(1)
    if not os.path.exists(paths_file):
        print(f"Error: Paths file '{paths_file}' not found.")
        sys.exit(1)
    
    # Check for ffmpeg
    import subprocess
    try:
        subprocess.run(['ffmpeg', '-version'], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        print("ffmpeg found, can save animations")
    except:
        print("Warning: ffmpeg not found. Will display animation but may not be able to save to file.")
    
    # Visualize the paths
    visualize_paths(map_file, paths_file, output_file)


