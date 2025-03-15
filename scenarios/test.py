# write a function that simulate agents mouvementin pathx.txt and environmnt in environment.3dmap

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import matplotlib.animation as animation
import re
import os
import sys
from matplotlib.colors import LinearSegmentedColormap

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
    
    return obstacles, (width, height, depth)

def parse_paths(paths_file):
    """Parse a paths file and return a dictionary of agent paths."""
    paths = {}
    
    with open(paths_file, 'r') as f:
        for line in f:
            # Extract agent ID
            match = re.match(r'Agent (\d+):(.*)', line)
            if match:
                agent_id = int(match.group(1))
                path_str = match.group(2)
                
                # Extract coordinates from path
                coords = re.findall(r'\((\d+),(\d+),(\d+)\)', path_str)
                path = [(int(x), int(y), int(z)) for x, y, z in coords]
                
                paths[agent_id] = path
    
    return paths

def interpolate_path(path, num_frames_per_step=5):
    """Interpolate a path to create smoother animations."""
    if len(path) <= 1:
        return path
    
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

def visualize_paths(map_file, paths_file, output_file=None, num_frames_per_step=5):
    """Visualize agent paths in a 3D environment."""
    # Parse input files
    obstacles, (width, height, depth) = parse_3dmap(map_file)
    paths = parse_paths(paths_file)
    
    # Interpolate paths for smoother animation
    interpolated_paths = {}
    max_length = 0
    
    for agent_id, path in paths.items():
        interpolated_path = interpolate_path(path, num_frames_per_step)
        interpolated_paths[agent_id] = interpolated_path
        max_length = max(max_length, len(interpolated_path))
    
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
    ax.set_title('UAV Path Visualization')
    
    # Plot obstacles
    if obstacles:
        obstacle_x, obstacle_y, obstacle_z = zip(*obstacles)
        ax.scatter(obstacle_x, obstacle_y, obstacle_z, c='gray', marker='s', s=100, alpha=0.5, label='Obstacles')
    
    # Create a custom colormap for agents
    num_agents = len(paths)
    colors = plt.cm.jet(np.linspace(0, 1, num_agents))
    
    # Create scatter plots for each agent's current position
    scatters = {}
    for i, agent_id in enumerate(sorted(paths.keys())):
        scatter = ax.scatter([], [], [], c=[colors[i]], s=100, label=f'Agent {agent_id}')
        scatters[agent_id] = scatter
    
    # Create line plots for each agent's path history
    lines = {}
    for i, agent_id in enumerate(sorted(paths.keys())):
        line, = ax.plot([], [], [], c=colors[i], linewidth=1, alpha=0.5)
        lines[agent_id] = line
    
    # Add a legend
    ax.legend(loc='upper right')
    
    # Add timestamp text
    timestamp_text = ax.text2D(0.05, 0.95, "", transform=ax.transAxes)
    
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
        timestamp = frame / num_frames_per_step
        timestamp_text.set_text(f"Time: {timestamp:.1f}")
        
        return list(scatters.values()) + list(lines.values()) + [timestamp_text]
    
    # Create animation
    ani = animation.FuncAnimation(
        fig, animate, frames=max_length,
        init_func=init, blit=False, interval=50)
    
    # Save animation if output file is specified
    if output_file:
        ani.save(output_file, writer='ffmpeg', fps=20)
    
    plt.tight_layout()
    plt.show()
    
    return ani

if __name__ == "__main__":
    # Default file paths
    map_file = "/home/amath/Documents/challenges/4DPlanning/scenarios/environment.3dmap"
    paths_file = "/home/amath/Documents/challenges/4DPlanning/scenarios/paths.txt"
    output_file = "uav_simulation.mp4"
    
    # Check if file paths are provided as command line arguments
    if len(sys.argv) > 1:
        paths_file = sys.argv[1]
    if len(sys.argv) > 2:
        map_file = sys.argv[2]
    if len(sys.argv) > 3:
        output_file = sys.argv[3]
    
    # Ensure the files exist
    if not os.path.exists(map_file):
        print(f"Error: Map file '{map_file}' not found.")
        sys.exit(1)
    if not os.path.exists(paths_file):
        print(f"Error: Paths file '{paths_file}' not found.")
        sys.exit(1)
    
    # Visualize the paths
    visualize_paths(map_file, paths_file, output_file)


