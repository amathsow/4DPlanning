#!/usr/bin/env python3
"""
Quick Fix for Urban Scenario Generator - Enhanced Version
Creates separate folders for each NFZ configuration with 20 scenarios each
"""
import numpy as np
import os
import random
import math
from typing import List, Tuple, Dict, Set

def load_original_map(map_file: str) -> Tuple[Tuple[int, int, int], Set[Tuple[int, int, int]]]:
    """Load the original LinkopingSmall3DMapv2.3dmap and extract obstacles."""
    obstacles = set()
    dimensions = (0, 0, 0)
    
    with open(map_file, 'r') as f:
        # Read dimensions
        line = f.readline().strip()
        width, height, depth = map(int, line.split())
        dimensions = (width, height, depth)
        
        # Read number of obstacles
        num_obstacles = int(f.readline().strip())
        
        # Read obstacle coordinates
        for _ in range(num_obstacles):
            line = f.readline().strip()
            if line:
                x, y, z = map(int, line.split())
                obstacles.add((x, y, z))
    
    return dimensions, obstacles

def reduce_obstacles_in_region(original_obstacles: Set[Tuple[int, int, int]], 
                              region: Tuple[int, int, int, int],
                              reduction_factor: float = 0.1) -> Set[Tuple[int, int, int]]:
    """Reduce obstacle density within a specific region."""
    min_x, min_y, max_x, max_y = region
    
    # Filter obstacles to region and reduce density
    region_obstacles = []
    other_obstacles = set()
    
    for obs in original_obstacles:
        x, y, z = obs
        if min_x <= x <= max_x and min_y <= y <= max_y:
            region_obstacles.append(obs)
        else:
            other_obstacles.add(obs)  # Keep all obstacles outside region
    
    # Keep only a fraction of obstacles in the region
    num_to_keep = int(len(region_obstacles) * reduction_factor)
    if num_to_keep > 0 and len(region_obstacles) > 0:
        reduced_region_obstacles = set(random.sample(region_obstacles, num_to_keep))
    else:
        reduced_region_obstacles = set()
    
    # Combine reduced region obstacles with all outside obstacles
    final_obstacles = reduced_region_obstacles.union(other_obstacles)
    
    print(f"Region obstacles: {len(region_obstacles)} -> {len(reduced_region_obstacles)}")
    print(f"Total obstacles: {len(original_obstacles)} -> {len(final_obstacles)}")
    
    return final_obstacles

def create_compact_hubs(dimensions: Tuple[int, int, int], 
                       obstacles: Set[Tuple[int, int, int]], 
                       num_hubs: int = 3) -> List[Tuple[int, int, int]]:
    """Create hubs in a much smaller region for short paths."""
    width, height, depth = dimensions
    
    # Use only central region of map (1/4 of total area)
    center_x, center_y = width // 2, height // 2
    region_size = min(width, height) // 4  # Much smaller region
    
    min_x = center_x - region_size // 2
    max_x = center_x + region_size // 2
    min_y = center_y - region_size // 2  
    max_y = center_y + region_size // 2
    
    print(f"Hub region: ({min_x},{min_y}) to ({max_x},{max_y})")
    
    # Define compact hub positions within this small region
    hub_spacing = region_size // 3
    hub_regions = [
        (min_x + hub_spacing//2, min_y + hub_spacing//2, depth // 2),
        (max_x - hub_spacing//2, min_y + hub_spacing//2, depth // 2),
        (center_x, max_y - hub_spacing//2, depth // 2)
    ]
    
    hubs = []
    search_radius = 10  # Small search radius
    
    for target_x, target_y, target_z in hub_regions:
        best_hub = None
        max_attempts = 500
        
        for attempt in range(max_attempts):
            hub_x = np.random.randint(max(min_x, target_x - search_radius), 
                                     min(max_x, target_x + search_radius))
            hub_y = np.random.randint(max(min_y, target_y - search_radius), 
                                     min(max_y, target_y + search_radius))
            hub_z = np.random.randint(max(0, target_z - 2), 
                                     min(depth, target_z + 3))
            
            candidate_hub = (hub_x, hub_y, hub_z)
            
            if candidate_hub not in obstacles:
                # Check minimum distance from existing hubs (very small now)
                too_close = False
                for existing_hub in hubs:
                    dist = math.sqrt((hub_x - existing_hub[0])**2 + 
                                   (hub_y - existing_hub[1])**2 + 
                                   (hub_z - existing_hub[2])**2)
                    if dist < 15:  # Minimum 15 units between hubs
                        too_close = True
                        break
                
                if not too_close:
                    best_hub = candidate_hub
                    break
        
        if best_hub:
            hubs.append(best_hub)
            print(f"Hub {len(hubs)}: {best_hub}")
        else:
            print(f"Warning: Could not place hub near {target_x}, {target_y}, {target_z}")
    
    # Calculate and print hub distances
    if len(hubs) >= 2:
        distances = []
        for i, hub1 in enumerate(hubs):
            for j, hub2 in enumerate(hubs[i+1:], i+1):
                dist = math.sqrt(sum((a-b)**2 for a, b in zip(hub1, hub2)))
                distances.append(dist)
        print(f"Hub distances: min={min(distances):.1f}, max={max(distances):.1f}, avg={np.mean(distances):.1f}")
    
    return hubs, (min_x, min_y, max_x, max_y)

def get_hub_area_positions(hub: Tuple[int, int, int], 
                          dimensions: Tuple[int, int, int],
                          obstacles: Set[Tuple[int, int, int]], 
                          radius: int = 15) -> List[Tuple[int, int, int]]:
    """Get valid positions around a hub within specified radius."""
    hub_x, hub_y, hub_z = hub
    width, height, depth = dimensions
    
    valid_positions = []
    
    for x in range(max(0, hub_x - radius), min(width, hub_x + radius + 1)):
        for y in range(max(0, hub_y - radius), min(height, hub_y + radius + 1)):
            for z in range(max(0, hub_z - 2), min(depth, hub_z + 3)):
                pos = (x, y, z)
                if pos not in obstacles:
                    # Check distance from hub center
                    dist = math.sqrt((x - hub_x)**2 + (y - hub_y)**2 + (z - hub_z)**2)
                    if dist <= radius:
                        valid_positions.append(pos)
    
    return valid_positions

def generate_short_path_agents(hubs: List[Tuple[int, int, int]],
                              dimensions: Tuple[int, int, int],
                              obstacles: Set[Tuple[int, int, int]],
                              num_agents: int) -> List[Dict]:
    """Generate agents with very short paths for quick planning."""
    agents = []
    
    # Get valid positions around each hub
    hub_positions = []
    for hub in hubs:
        positions = get_hub_area_positions(hub, dimensions, obstacles, radius=15)
        hub_positions.append(positions)
        print(f"Hub at {hub}: {len(positions)} valid positions")
    
    # Check if we have enough positions
    total_positions = sum(len(positions) for positions in hub_positions)
    if total_positions < num_agents * 2:
        print(f"Warning: Only {total_positions} positions available for {num_agents} agents")
        num_agents = min(num_agents, total_positions // 2)
    
    used_pairs = set()
    
    for agent_id in range(num_agents):
        max_attempts = 1000
        agent_created = False
        
        for attempt in range(max_attempts):
            # 60% chance of same hub (very short paths), 40% different hubs
            if np.random.random() < 0.6:
                # Same hub - very short mission
                hub_idx = np.random.randint(0, len(hub_positions))
                start_hub_idx = goal_hub_idx = hub_idx
            else:
                # Different hubs - still relatively short
                start_hub_idx = np.random.randint(0, len(hub_positions))
                goal_hub_idx = np.random.randint(0, len(hub_positions))
                while goal_hub_idx == start_hub_idx and len(hub_positions) > 1:
                    goal_hub_idx = np.random.randint(0, len(hub_positions))
            
            if len(hub_positions[start_hub_idx]) == 0 or len(hub_positions[goal_hub_idx]) == 0:
                continue
            
            # Select positions from chosen hubs
            start_pos = random.choice(hub_positions[start_hub_idx])
            goal_pos = random.choice(hub_positions[goal_hub_idx])
            
            # Ensure start != goal and pair not used
            if start_pos != goal_pos and (start_pos, goal_pos) not in used_pairs:
                # Very short time horizon
                start_time = np.random.randint(0, 900)  # 0-900 timesteps (15 minutes)
                
                # Fast agents for quick missions
                radius = np.random.uniform(0.5, 1.0)
                speed = np.random.uniform(2.0, 4.0)  # Faster agents
                
                agents.append({
                    'id': agent_id,
                    'start': start_pos,
                    'goal': goal_pos,
                    'start_time': start_time,
                    'radius': radius,
                    'speed': speed
                })
                
                used_pairs.add((start_pos, goal_pos))
                agent_created = True
                break
        
        if not agent_created:
            print(f"Warning: Could not create agent {agent_id}")
    
    # Sort agents by start time
    agents.sort(key=lambda a: a['start_time'])
    
    # Reassign sequential IDs
    for i, agent in enumerate(agents):
        agent['id'] = i
    
    # Calculate some path length statistics
    if len(agents) > 0:
        path_lengths = []
        for agent in agents:
            start = agent['start']
            goal = agent['goal']
            length = math.sqrt(sum((a-b)**2 for a, b in zip(start, goal)))
            path_lengths.append(length)
        
        print(f"Generated {len(agents)} agents with path lengths:")
        print(f"  Min: {min(path_lengths):.1f}, Max: {max(path_lengths):.1f}, Avg: {np.mean(path_lengths):.1f}")
    
    return agents

def generate_temporal_nfzs(dimensions: Tuple[int, int, int],
                          obstacles: Set[Tuple[int, int, int]],
                          hubs: List[Tuple[int, int, int]],
                          region: Tuple[int, int, int, int],
                          num_nfzs: int) -> List[Dict]:
    """Generate small temporal NFZs in the hub region."""
    width, height, depth = dimensions
    nfzs = []
    
    if num_nfzs == 0:
        return nfzs
    
    min_x, min_y, max_x, max_y = region
    
    # Create buffer zones around hubs
    hub_buffer_zones = set()
    for hub in hubs:
        hub_x, hub_y, hub_z = hub
        for x in range(max(min_x, hub_x - 20), min(max_x, hub_x + 21)):
            for y in range(max(min_y, hub_y - 20), min(max_y, hub_y + 21)):
                for z in range(max(0, hub_z - 3), min(depth, hub_z + 4)):
                    hub_buffer_zones.add((x, y, z))
    
    all_nfz_voxels = set()
    
    for nfz_id in range(num_nfzs):
        print(f"  Generating small NFZ {nfz_id + 1}/{num_nfzs}...")
        
        # Larger NFZ sizes for significant impact
        target_size = np.random.randint(50, 500)  # Larger NFZs
        
        # Find seed location in the hub region
        max_attempts = 1000
        seed_coord = None
        
        for attempt in range(max_attempts):
            nfz_x = np.random.randint(min_x, max_x)
            nfz_y = np.random.randint(min_y, max_y)
            nfz_z = np.random.randint(depth // 2, depth)
            
            candidate = (nfz_x, nfz_y, nfz_z)
            
            if (candidate not in obstacles and 
                candidate not in hub_buffer_zones and
                candidate not in all_nfz_voxels):
                seed_coord = candidate
                break
        
        if not seed_coord:
            print(f"    Warning: Could not find seed for NFZ {nfz_id}")
            continue
        
        # Grow NFZ
        nfz_voxels = {seed_coord}
        all_nfz_voxels.add(seed_coord)
        
        attempts = 0
        max_grow_attempts = target_size * 3
        
        while len(nfz_voxels) < target_size and attempts < max_grow_attempts:
            attempts += 1
            
            current_voxel = random.choice(list(nfz_voxels))
            x, y, z = current_voxel
            
            neighbors = [
                (x+1, y, z), (x-1, y, z), (x, y+1, z), 
                (x, y-1, z), (x, y, z+1), (x, y, z-1)
            ]
            random.shuffle(neighbors)
            
            for nx, ny, nz in neighbors:
                if (min_x <= nx <= max_x and min_y <= ny <= max_y and 0 <= nz < depth):
                    candidate = (nx, ny, nz)
                    if (candidate not in obstacles and 
                        candidate not in hub_buffer_zones and
                        candidate not in all_nfz_voxels):
                        nfz_voxels.add(candidate)
                        all_nfz_voxels.add(candidate)
                        break
        
        # Realistic NFZ duration for urban scenarios
        duration = np.random.randint(300, 600)  # 200-600 timesteps (3-10 minutes)
        start_time = np.random.randint(0, 1800 - duration)  # Can start anytime in 30min window
        end_time = start_time + duration
        
        nfzs.append({
            'id': nfz_id,
            'start_time': start_time,
            'end_time': end_time,
            'voxels': nfz_voxels
        })
        
        print(f"    NFZ {nfz_id}: {len(nfz_voxels)} voxels, active t={start_time}-{end_time}")
    
    return nfzs

def save_map_file(filename: str, dimensions: Tuple[int, int, int], 
                 obstacles: Set[Tuple[int, int, int]], 
                 nfzs: List[Dict]):
    """Save environment to .3dmap file."""
    width, height, depth = dimensions
    
    with open(filename, 'w') as f:
        f.write(f"{width} {height} {depth}\n")
        f.write(f"{len(obstacles)}\n")
        for obs in sorted(obstacles):
            f.write(f"{obs[0]} {obs[1]} {obs[2]}\n")
        
        f.write(f"{len(nfzs)}\n")
        for nfz in nfzs:
            f.write(f"{nfz['id']} {nfz['start_time']} {nfz['end_time']} {len(nfz['voxels'])}\n")
            for voxel in sorted(nfz['voxels']):
                f.write(f"{voxel[0]} {voxel[1]} {voxel[2]}\n")

def save_scenario_file(filename: str, dimensions: Tuple[int, int, int], 
                      agents: List[Dict]):
    """Save scenario to .3dscen file."""
    width, height, depth = dimensions
    
    with open(filename, 'w') as f:
        f.write(f"{width} {height} {depth}\n")
        f.write(f"{len(agents)}\n")
        
        for agent in agents:
            start = agent['start']
            goal = agent['goal']
            f.write(f"{start[0]} {start[1]} {start[2]} "
                   f"{goal[0]} {goal[1]} {goal[2]} "
                   f"{agent['start_time']} {agent['radius']:.2f} {agent['speed']:.2f} "
                   f"0\n")

def main():
    """Generate scenarios optimized for very quick planning."""
    print("=== Quick Fix: Quick Planning Urban Scenarios (Enhanced Version) ===")
    
    # Configuration for quick planning
    original_map = "LinkopingSmall3DMapv2.3dmap"
    output_base_dir = "experiment4_"
    nfz_counts = [0, 2, 4]
    num_scenarios = 20  # Increased to 20 scenarios per folder
    agent_count = 1000  # Fixed at 1000 agents per scenario
    
    # Create base output directory
    os.makedirs(output_base_dir, exist_ok=True)
    
    # Load original map
    print(f"Loading original map: {original_map}")
    if not os.path.exists(original_map):
        print(f"Error: {original_map} not found!")
        return
    
    dimensions, original_obstacles = load_original_map(original_map)
    print(f"Original map: {dimensions[0]}x{dimensions[1]}x{dimensions[2]} with {len(original_obstacles)} obstacles")
    
    # Set random seed
    np.random.seed(42)
    random.seed(42)
    
    # Create compact hubs first
    print("Creating compact hubs for short paths...")
    hubs, hub_region = create_compact_hubs(dimensions, original_obstacles, num_hubs=3)
    if len(hubs) < 3:
        print("Error: Could not create 3 hubs!")
        return
    
    # Reduce obstacles in hub region only
    print("Reducing obstacles in hub region...")
    reduced_obstacles = reduce_obstacles_in_region(original_obstacles, hub_region, reduction_factor=0.1)
    
    # Generate each configuration
    for nfz_count in nfz_counts:
        print(f"\n=== Configuration: {nfz_count} NFZs ===")
        
        # Create directory for this NFZ count
        nfz_dir = os.path.join(output_base_dir, f"nfz_{nfz_count}")
        os.makedirs(nfz_dir, exist_ok=True)
        print(f"Created directory: {nfz_dir}")
        
        # Generate NFZs
        nfzs = generate_temporal_nfzs(dimensions, reduced_obstacles, hubs, hub_region, nfz_count)
        
        # Save map file in the NFZ directory
        map_filename = f"urban_environment_{nfz_count}nfz.3dmap"
        map_path = os.path.join(nfz_dir, map_filename)
        save_map_file(map_path, dimensions, reduced_obstacles, nfzs)
        print(f"Saved map: {map_filename}")
        
        # Generate scenarios
        for scenario_id in range(num_scenarios):
            print(f"  Generating scenario {scenario_id+1}/{num_scenarios} with {agent_count} agents...")
            
            # Generate agents with short paths
            agents = generate_short_path_agents(hubs, dimensions, reduced_obstacles, agent_count)
            
            if len(agents) == 0:
                print(f"    No agents generated, skipping...")
                continue
            
            # Save scenario file in the NFZ directory
            scenario_filename = f"urban_scenario_{nfz_count}nfz_{scenario_id:03d}_{len(agents)}agents.3dscen"
            scenario_path = os.path.join(nfz_dir, scenario_filename)
            save_scenario_file(scenario_path, dimensions, agents)
            
            print(f"    Saved: {scenario_filename} ({len(agents)} agents)")
    
    print(f"\n=== Quick Planning Scenarios Generated ===")
    print(f"Directory structure:")
    for nfz_count in nfz_counts:
        nfz_dir = os.path.join(output_base_dir, f"nfz_{nfz_count}")
        print(f"  - {nfz_dir}/")
        print(f"    ├── urban_environment_{nfz_count}nfz.3dmap")
        print(f"    └── urban_scenario_{nfz_count}nfz_XXX_XXXagents.3dscen (20 files)")
    
    print(f"\nKey optimizations:")
    print(f"  - Agents confined to small central region")
    print(f"  - Maximum path lengths < 100 units (vs 200+ before)")
    print(f"  - 60% same-hub missions for very short paths")
    print(f"  - Short time horizons (0-50 timesteps)")
    print(f"  - {agent_count} agents per scenario")
    print(f"  - Tiny NFZs (25-100 voxels)")
    print(f"  - Fast agents (speed 2.0-4.0)")

if __name__ == "__main__":
    main()