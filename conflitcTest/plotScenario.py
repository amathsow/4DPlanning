import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import re
 
def read_3dmap_file(file_path):
    with open(file_path, 'r') as file:
        x_max, y_max, z_max = map(int, file.readline().strip().split())
        num_points = int(file.readline().strip())
        points = [tuple(map(int, file.readline().strip().split())) for _ in range(num_points)]
    return x_max, y_max, z_max, points

def read_agent_paths(file_paths):
    paths = {}
    for file_path in file_paths:
        with open(file_path, 'r') as file:
            for line in file:
                agent, path = line.strip().split(':')
                agent_id = int(re.search(r'\d+', agent).group())
                points = re.findall(r'\((\d+),(\d+),(\d+)\)', path)
                if agent_id not in paths:
                    paths[agent_id] = []
                paths[agent_id].extend([tuple(map(int, point)) for point in points])
    return paths

def plot_3d_points(x_max, y_max, z_max, points, paths1, paths2):
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    xs, ys, zs = zip(*points)
    
    # Scatter plot for collisions with smaller points
    ax.scatter(xs, ys, zs, c='pink', marker='o', label='Collisions', s=10)  # Reduced size of collisions
    
    # Define separate colors for the agents from both files
    colors_file1 = ['blue', 'green', 'orange', 'purple', 'brown']
    colors_file2 = ['cyan', 'magenta', 'yellow', 'grey', 'red']
    
    # Plot paths for agents in paths1 (from the first file)
    for agent_id, path in paths1.items():
        if path:
            xs, ys, zs = zip(*path)
            ax.plot(xs, ys, zs, color=colors_file1[agent_id % len(colors_file1)], label=f'Agent {agent_id} (File 1)', linewidth=2)  # Increased line width
    
    # Plot paths for agents in paths2 (from the second file) with dashed lines
    for agent_id, path in paths2.items():
        if path:
            xs, ys, zs = zip(*path)
            ax.plot(xs, ys, zs, color=colors_file2[agent_id % len(colors_file2)], label=f'Agent {agent_id} (File 2)', linewidth=3, linestyle='--')  # Dashed lines for file 2
    
    ax.set_xlim([0, x_max])
    ax.set_ylim([0, y_max])
    ax.set_zlim([0, z_max])
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    plt.legend()
    plt.show()

# Path to the 3D map file
map_file_path = '/home/amath/Documents/challenges/4DPlanning/conflitcTest/environment.3dmap'

# Paths to the agent route files
agent_paths_file1 = '/home/amath/Documents/challenges/4DPlanning/conflitcTest/paths.txt'
agent_paths_file2 = '/home/amath/Documents/challenges/4DPlanning/conflitcTest/paths_initial.txt'

# Read the 3D map and agent paths
x_max, y_max, z_max, points = read_3dmap_file(map_file_path)
paths_file1 = read_agent_paths([agent_paths_file1])
paths_file2 = read_agent_paths([agent_paths_file2])

# Plot the points and paths
plot_3d_points(x_max, y_max, z_max, points, paths_file1, paths_file2)
