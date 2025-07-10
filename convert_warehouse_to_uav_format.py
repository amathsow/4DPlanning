#!/usr/bin/env python3
"""
Convert warehouse maps and scenarios to UAV format.
This script converts the warehouse format to the format used by the 4D UAV planning system.
"""

import os
import sys
import random
import argparse
from pathlib import Path

def parse_warehouse_map(map_file):
    """Parse a warehouse map file and extract dimensions and obstacles."""
    with open(map_file, 'r') as f:
        lines = f.readlines()
    
    # First line: "voxel X Y Z"
    first_line = lines[0].strip().split()
    if first_line[0] != 'voxel':
        raise ValueError(f"Expected 'voxel' at start of {map_file}")
    
    width, height, depth = int(first_line[1]), int(first_line[2]), int(first_line[3])
    
    # Rest are obstacle coordinates
    obstacles = []
    for line in lines[1:]:
        line = line.strip()
        if line:
            coords = line.split()
            if len(coords) == 3:
                x, y, z = int(coords[0]), int(coords[1]), int(coords[2])
                obstacles.append((x, y, z))
    
    return width, height, depth, obstacles

def parse_warehouse_scenario(scenario_file):
    """Parse a warehouse scenario file and extract agent data."""
    with open(scenario_file, 'r') as f:
        lines = f.readlines()
    
    # Skip "version 1" and map filename
    agents = []
    for line in lines[2:]:  # Skip first two lines
        line = line.strip()
        if line:
            parts = line.split()
            if len(parts) >= 7:  # At least start_x, start_y, start_z, goal_x, goal_y, goal_z, distance
                start_x, start_y, start_z = int(parts[0]), int(parts[1]), int(parts[2])
                goal_x, goal_y, goal_z = int(parts[3]), int(parts[4]), int(parts[5])
                # Distance and other info are in parts[6], parts[7] if available
                agents.append({
                    'start': (start_x, start_y, start_z),
                    'goal': (goal_x, goal_y, goal_z)
                })
    
    return agents

def generate_uav_profiles(num_agents, profile_type='mixed'):
    """Generate UAV profiles for agents."""
    profiles = []
    
    if profile_type == 'uniform':
        # All agents have same profile
        for i in range(num_agents):
            profiles.append({
                'start_time': 0.0,
                'radius': 1.0,
                'speed': 1.0
            })
    elif profile_type == 'mixed':
        # Mixed profiles with different speeds, radii, and start times (conservative ranges)
        for i in range(num_agents):
            # Vary speed between 1.5 and 3.0 (more conservative)
            speed = round(random.uniform(1.5, 3.0), 2)
            # Vary radius between 0.8 and 1.5 (more conservative)
            radius = round(random.uniform(0.8, 1.5), 2)
            # Vary start time between 0 and 5 (more conservative)
            start_time = round(random.uniform(0.0, 5.0), 1)
            
            profiles.append({
                'start_time': start_time,
                'radius': radius,
                'speed': speed
            })
    elif profile_type == 'staggered':
        # Staggered start times, uniform other properties
        for i in range(num_agents):
            profiles.append({
                'start_time': float(i * 2),  # Start every 2 time units
                'radius': 1.0,
                'speed': 2.0
            })
    
    return profiles

def write_uav_map(output_file, width, height, depth, obstacles, nfz_constraints=None):
    """Write a map file in UAV format."""
    with open(output_file, 'w') as f:
        # Write dimensions
        f.write(f"{width} {height} {depth}\n")
        
        # Write number of obstacles
        f.write(f"{len(obstacles)}\n")
        
        # Write obstacle coordinates
        for x, y, z in obstacles:
            f.write(f"{x} {y} {z}\n")
        
        # Write NFZ constraints (if any)
        if nfz_constraints:
            f.write(f"{len(nfz_constraints)}\n")
            for nfz in nfz_constraints:
                zone_id, t_start, t_end, voxels = nfz
                f.write(f"{zone_id} {t_start} {t_end} {len(voxels)}\n")
                for vx, vy, vz in voxels:
                    f.write(f"{vx} {vy} {vz}\n")
        else:
            f.write("0\n")  # No NFZ constraints

def write_uav_scenario(output_file, width, height, depth, agents, profiles):
    """Write a scenario file in UAV format."""
    with open(output_file, 'w') as f:
        # Write dimensions
        f.write(f"{width} {height} {depth}\n")
        
        # Write number of agents
        f.write(f"{len(agents)}\n")
        
        # Write agent data with UAV profiles
        for i, (agent, profile) in enumerate(zip(agents, profiles)):
            start_x, start_y, start_z = agent['start']
            goal_x, goal_y, goal_z = agent['goal']
            start_time = profile['start_time']
            radius = profile['radius']
            speed = profile['speed']
            
            f.write(f"{start_x} {start_y} {start_z} {goal_x} {goal_y} {goal_z} "
                   f"{start_time} {radius} {speed}\n")

def convert_warehouse_files(warehouse_dir, scenario_dir, output_dir, 
                          profile_type='mixed', max_agents=None, seed=42):
    """Convert all warehouse files to UAV format."""
    random.seed(seed)
    
    # Create output directories
    output_map_dir = Path(output_dir) / 'maps'
    output_scenario_dir = Path(output_dir) / 'scenarios'
    output_map_dir.mkdir(parents=True, exist_ok=True)
    output_scenario_dir.mkdir(parents=True, exist_ok=True)
    
    warehouse_dir = Path(warehouse_dir)
    scenario_dir = Path(scenario_dir)
    
    # Get all map files
    map_files = list(warehouse_dir.glob('*.3dmap'))
    
    print(f"Found {len(map_files)} warehouse map files")
    
    for map_file in map_files:
        map_name = map_file.stem
        scenario_file = scenario_dir / f"{map_name}.3dmap.3dscen"
        
        if not scenario_file.exists():
            print(f"Warning: No scenario file found for {map_name}")
            continue
        
        print(f"Converting {map_name}...")
        
        try:
            # Parse warehouse files
            width, height, depth, obstacles = parse_warehouse_map(map_file)
            agents = parse_warehouse_scenario(scenario_file)
            
            # Limit number of agents if specified
            if max_agents and len(agents) > max_agents:
                agents = agents[:max_agents]
            
            # Generate UAV profiles
            profiles = generate_uav_profiles(len(agents), profile_type)
            
            # Write UAV format files
            output_map_file = output_map_dir / f"{map_name}.3dmap"
            output_scenario_file = output_scenario_dir / f"{map_name}.3dscen"
            
            write_uav_map(output_map_file, width, height, depth, obstacles)
            write_uav_scenario(output_scenario_file, width, height, depth, agents, profiles)
            
            print(f"  Converted {map_name}: {width}x{height}x{depth}, "
                  f"{len(obstacles)} obstacles, {len(agents)} agents")
            
        except Exception as e:
            print(f"Error converting {map_name}: {e}")
            continue

def main():
    parser = argparse.ArgumentParser(description='Convert warehouse maps and scenarios to UAV format')
    parser.add_argument('--warehouse-dir', default='warframe', 
                       help='Directory containing warehouse .3dmap files')
    parser.add_argument('--scenario-dir', default='warframe-3dscen', 
                       help='Directory containing warehouse .3dscen files')
    parser.add_argument('--output-dir', default='converted_warehouse', 
                       help='Output directory for converted files')
    parser.add_argument('--profile-type', choices=['uniform', 'mixed', 'staggered'], 
                       default='mixed', help='Type of UAV profiles to generate')
    parser.add_argument('--max-agents', type=int, help='Maximum number of agents per scenario')
    parser.add_argument('--seed', type=int, default=42, help='Random seed for profile generation')
    
    args = parser.parse_args()
    
    if not os.path.exists(args.warehouse_dir):
        print(f"Error: Warehouse directory '{args.warehouse_dir}' not found")
        sys.exit(1)
    
    if not os.path.exists(args.scenario_dir):
        print(f"Error: Scenario directory '{args.scenario_dir}' not found")
        sys.exit(1)
    
    print(f"Converting warehouse files to UAV format...")
    print(f"Warehouse maps: {args.warehouse_dir}")
    print(f"Warehouse scenarios: {args.scenario_dir}")
    print(f"Output directory: {args.output_dir}")
    print(f"Profile type: {args.profile_type}")
    print(f"Max agents: {args.max_agents or 'unlimited'}")
    print(f"Random seed: {args.seed}")
    print()
    
    convert_warehouse_files(
        args.warehouse_dir, 
        args.scenario_dir, 
        args.output_dir,
        args.profile_type,
        args.max_agents,
        args.seed
    )
    
    print(f"\nConversion complete! Files saved to {args.output_dir}")

if __name__ == '__main__':
    main() 