#!/usr/bin/env python3
"""
Comprehensive collision verification script for UAV paths.
Verifies that there are no collisions between UAVs using multiple detection methods.
"""

import re
import math
import sys
import time
from typing import List, Tuple, Dict, Set
from dataclasses import dataclass
from collections import defaultdict

@dataclass
class Agent:
    id: int
    radius: float
    speed: float
    start_time: int
    path: List[Tuple[int, int, int]]  # List of (x, y, z) positions at each timestep

class CollisionVerifier:
    def __init__(self, min_separation_distance: float = 0.0):
        self.min_separation_distance = min_separation_distance
        self.agents: List[Agent] = []
        
    def parse_path_file(self, filename: str) -> None:
        """Parse a path file and extract agent information and paths."""
        print(f"Parsing {filename}...")
        
        with open(filename, 'r') as f:
            content = f.read()
        
        # Parse each agent's information
        agent_pattern = r'Agent (\d+) \[Radius: ([\d.]+), Speed: ([\d.]+), Start Time: (\d+)\](?:\s+(?:OUTBOUND:|RETURN:))?(.*?)(?=Agent \d+|\Z)'
        matches = re.findall(agent_pattern, content, re.DOTALL)
        
        for match in matches:
            agent_id = int(match[0])
            radius = float(match[1])
            speed = float(match[2])
            start_time = int(match[3])
            path_str = match[4]
            
            # Parse path coordinates
            coord_pattern = r'\((\d+),(\d+),(\d+)\)'
            coordinates = re.findall(coord_pattern, path_str)
            path = [(int(x), int(y), int(z)) for x, y, z in coordinates]
            
            # Check if we already have this agent (from a previous file)
            existing_agent = None
            for agent in self.agents:
                if agent.id == agent_id:
                    existing_agent = agent
                    break
            
            if existing_agent:
                # Extend the existing path (for round-trip scenarios)
                existing_agent.path.extend(path)
            else:
                # Create new agent
                agent = Agent(agent_id, radius, speed, start_time, path)
                self.agents.append(agent)
        
        print(f"Loaded {len(self.agents)} agents")
        if self.agents:
            avg_path_length = sum(len(agent.path) for agent in self.agents) / len(self.agents)
            print(f"Average path length: {avg_path_length:.1f} timesteps")
    
    def euclidean_distance_3d(self, pos1: Tuple[int, int, int], pos2: Tuple[int, int, int]) -> float:
        """Calculate 3D Euclidean distance between two positions."""
        return math.sqrt((pos1[0] - pos2[0])**2 + (pos1[1] - pos2[1])**2 + (pos1[2] - pos2[2])**2)
    
    def calculate_velocity_vector(self, from_pos: Tuple[int, int, int], to_pos: Tuple[int, int, int], speed: float) -> Tuple[float, float, float]:
        """Calculate velocity vector from from_pos to to_pos with given speed."""
        if from_pos == to_pos:
            return (0.0, 0.0, 0.0)
        
        dx = to_pos[0] - from_pos[0]
        dy = to_pos[1] - from_pos[1]
        dz = to_pos[2] - from_pos[2]
        
        # Normalize direction and scale by speed
        dist = math.sqrt(dx*dx + dy*dy + dz*dz)
        if dist < 1e-9:
            return (0.0, 0.0, 0.0)
        
        return ((dx / dist) * speed, (dy / dist) * speed, (dz / dist) * speed)
    
    def time_to_collision_check(self, agent1: Agent, agent2: Agent, time: int) -> bool:
        """
        Check for collision using time-to-collision analysis (matches your new InitLNS implementation).
        """
        if time + 1 >= len(agent1.path) or time + 1 >= len(agent2.path):
            return False
        
        # Get current and next positions
        pos1_curr = agent1.path[time]
        pos1_next = agent1.path[time + 1]
        pos2_curr = agent2.path[time]
        pos2_next = agent2.path[time + 1]
        
        # Calculate velocity vectors
        v1 = self.calculate_velocity_vector(pos1_curr, pos1_next, agent1.speed)
        v2 = self.calculate_velocity_vector(pos2_curr, pos2_next, agent2.speed)
        
        # Minimum separation distance
        min_separation = agent1.radius + agent2.radius + self.min_separation_distance
        
        # Relative position and velocity
        x0 = pos1_curr[0] - pos2_curr[0]
        y0 = pos1_curr[1] - pos2_curr[1]
        z0 = pos1_curr[2] - pos2_curr[2]
        
        vx = v1[0] - v2[0]
        vy = v1[1] - v2[1]
        vz = v1[2] - v2[2]
        
        # Quadratic equation coefficients: at² + bt + c = 0
        a = vx*vx + vy*vy + vz*vz
        b = 2 * (x0*vx + y0*vy + z0*vz)
        c = x0*x0 + y0*y0 + z0*z0 - min_separation*min_separation
        
        # Check if agents are already too close at start
        if c <= 0:
            return True  # Already colliding
        
        # Agents not moving relative to each other
        if abs(a) < 1e-9:
            return False  # No relative motion, and not currently colliding
        
        # Solve quadratic equation
        discriminant = b*b - 4*a*c
        
        if discriminant < 0:
            return False  # No collision possible
        
        # Calculate collision time interval
        sqrt_disc = math.sqrt(discriminant)
        t1 = (-b - sqrt_disc) / (2*a)
        t2 = (-b + sqrt_disc) / (2*a)
        
        # Ensure t1 ≤ t2
        if t1 > t2:
            t1, t2 = t2, t1
        
        # Check if collision interval overlaps with [0, 1) (this timestep)
        return t2 >= 0 and t1 <= 1
    
    def check_separation_constraint(self, agent1: Agent, agent2: Agent, time: int) -> bool:
        """
        Check if two agents violate separation constraints at a given time.
        """
        if time >= len(agent1.path) or time >= len(agent2.path):
            return False  # No collision if one agent has finished
        
        pos1 = agent1.path[time]
        pos2 = agent2.path[time]
        
        distance = self.euclidean_distance_3d(pos1, pos2)
        required_separation = agent1.radius + agent2.radius + self.min_separation_distance
        
        return distance < required_separation
    
    def find_all_collisions(self) -> Dict[str, List[Tuple[int, int, int]]]:
        """
        Find all collisions using different detection methods.
        Returns a dictionary with method names and lists of (agent1_id, agent2_id, time) tuples.
        """
        collisions = {
            'time_to_collision': [],
            'separation_constraint': []
        }
        
        print("Checking for collisions...")
        total_pairs = len(self.agents) * (len(self.agents) - 1) // 2
        processed_pairs = 0
        start_time = time.time()
        
        # Check all pairs of agents
        for i in range(len(self.agents)):
            for j in range(i + 1, len(self.agents)):
                agent1 = self.agents[i]
                agent2 = self.agents[j]
                processed_pairs += 1
                
                # Progress reporting
                if processed_pairs % 1000 == 0 or processed_pairs == total_pairs:
                    elapsed = time.time() - start_time
                    progress = processed_pairs / total_pairs * 100
                    print(f"Progress: {processed_pairs}/{total_pairs} pairs ({progress:.1f}%) - {elapsed:.1f}s elapsed")
                
                # Determine the time range to check
                max_time = min(len(agent1.path), len(agent2.path))
                
                for time_step in range(max_time):
                    # Check separation constraint violation
                    if self.check_separation_constraint(agent1, agent2, time_step):
                        collisions['separation_constraint'].append((agent1.id, agent2.id, time_step))
                    
                    # Check time-to-collision (only for timesteps that have next position)
                    if time_step < max_time - 1:
                        if self.time_to_collision_check(agent1, agent2, time_step):
                            collisions['time_to_collision'].append((agent1.id, agent2.id, time_step))
        
        return collisions
    
    def verify_no_collisions(self) -> bool:
        """
        Main verification function. Returns True if no collisions are found.
        """
        if not self.agents:
            print("No agents loaded. Please parse a path file first.")
            return False
        
        print(f"\nVerifying collision-free paths for {len(self.agents)} agents...")
        print(f"Using minimum separation distance: {self.min_separation_distance}")
        
        collisions = self.find_all_collisions()
        
        # Report results
        total_collisions = sum(len(collision_list) for collision_list in collisions.values())
        
        if total_collisions == 0:
            print("\n✅ SUCCESS: No collisions detected!")
            print("All UAV paths are collision-free.")
            return True
        else:
            print(f"\n❌ FAILURE: {total_collisions} collisions detected!")
            
            for method, collision_list in collisions.items():
                if collision_list:
                    print(f"\n{method.replace('_', ' ').title()} violations:")
                    # Group by agent pairs
                    pair_collisions = defaultdict(list)
                    for agent1_id, agent2_id, time in collision_list:
                        pair_collisions[(agent1_id, agent2_id)].append(time)
                    
                    # Show first 5 pairs with most collisions
                    sorted_pairs = sorted(pair_collisions.items(), key=lambda x: len(x[1]), reverse=True)
                    for (agent1_id, agent2_id), times in sorted_pairs[:5]:
                        print(f"  Agents {agent1_id} and {agent2_id}: {len(times)} collisions at times {times[:10]}{'...' if len(times) > 10 else ''}")
                    
                    if len(sorted_pairs) > 5:
                        print(f"  ... and {len(sorted_pairs) - 5} more agent pairs with collisions")
            
            return False
    
    def generate_detailed_report(self, output_file: str = "collision_report.txt") -> None:
        """Generate a detailed collision report."""
        print(f"\nGenerating detailed report...")
        collisions = self.find_all_collisions()
        
        with open(output_file, 'w') as f:
            f.write("=== UAV Collision Verification Report ===\n\n")
            f.write(f"Total agents: {len(self.agents)}\n")
            f.write(f"Minimum separation distance: {self.min_separation_distance}\n\n")
            
            for method, collision_list in collisions.items():
                f.write(f"\n--- {method.replace('_', ' ').title()} Results ---\n")
                if not collision_list:
                    f.write("No collisions detected.\n")
                else:
                    f.write(f"Total violations: {len(collision_list)}\n\n")
                    
                    # Group by agent pairs
                    pair_collisions = defaultdict(list)
                    for agent1_id, agent2_id, time in collision_list:
                        pair_collisions[(agent1_id, agent2_id)].append(time)
                    
                    for (agent1_id, agent2_id), times in pair_collisions.items():
                        agent1 = next(a for a in self.agents if a.id == agent1_id)
                        agent2 = next(a for a in self.agents if a.id == agent2_id)
                        
                        f.write(f"Agents {agent1_id} and {agent2_id}:\n")
                        f.write(f"  Agent {agent1_id}: radius={agent1.radius}, speed={agent1.speed}\n")
                        f.write(f"  Agent {agent2_id}: radius={agent2.radius}, speed={agent2.speed}\n")
                        f.write(f"  Collision times: {times}\n")
                        
                        # Show details for first few collisions
                        for time in times[:3]:
                            if time < len(agent1.path) and time < len(agent2.path):
                                pos1 = agent1.path[time]
                                pos2 = agent2.path[time]
                                distance = self.euclidean_distance_3d(pos1, pos2)
                                f.write(f"    Time {time}: Agent {agent1_id} at {pos1}, Agent {agent2_id} at {pos2}, distance={distance:.2f}\n")
                        f.write("\n")
        
        print(f"Detailed report written to {output_file}")

def main():
    """Main function to run collision verification."""
    if len(sys.argv) < 2:
        print("Usage: python verify_no_collisions.py <path_file> [min_separation_distance]")
        print("Example: python verify_no_collisions.py paths.txt 0.0")
        print("Available files: paths.txt, paths_outbound.txt, paths_return.txt")
        sys.exit(1)
    
    path_file = sys.argv[1]
    min_separation = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    
    verifier = CollisionVerifier(min_separation_distance=min_separation)
    
    try:
        start_time = time.time()
        verifier.parse_path_file(path_file)
        
        # Run verification
        success = verifier.verify_no_collisions()
        
        total_time = time.time() - start_time
        print(f"\nTotal verification time: {total_time:.2f} seconds")
        
        # Generate detailed report only if there are collisions
        if not success:
            verifier.generate_detailed_report()
        
        sys.exit(0 if success else 1)
        
    except FileNotFoundError:
        print(f"Error: File '{path_file}' not found.")
        sys.exit(1)
    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)

if __name__ == "__main__":
    main() 