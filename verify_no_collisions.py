#!/usr/bin/env python3
import re
import math
import sys
from typing import List, Tuple, Optional

class Agent:
    def __init__(self, agent_id: int, radius: float, speed: float, start_time: int, path: List[Tuple[int, int, int]]):
        self.id = agent_id
        self.radius = radius
        self.speed = speed
        self.start_time = start_time
        self.path = path

class CollisionVerifier:
    def __init__(self, min_separation_distance: float = 1.0):
        self.min_separation_distance = min_separation_distance
        self.agents = []
    
    def load_agents_from_file(self, filename: str):
        """Load agents from paths file."""
        self.agents = []
        
        with open(filename, 'r') as f:
            content = f.read()
        
        # Parse each agent - handle both regular format and round-trip format
        # Regular format: Agent X [Radius: Y, Speed: Z, Start Time: W]:(path)
        # Round-trip format: Agent X [Radius: Y, Speed: Z, Start Time: W] OUTBOUND:(path)
        agent_pattern = r'Agent (\d+) \[Radius: ([\d.]+), Speed: ([\d.]+), Start Time: (\d+)\](?:\s+OUTBOUND)?:(.*?)(?=Agent \d+|\Z)'
        matches = re.findall(agent_pattern, content, re.DOTALL)
        
        for match in matches:
            agent_id = int(match[0])
            radius = float(match[1])
            speed = float(match[2])
            start_time = int(match[3])
            path_str = match[4].strip()
            
            # Parse path coordinates
            positions = []
            if path_str:  # Only parse if path is not empty
                coord_pattern = r'\((\d+),(\d+),(\d+)\)'
                coords = re.findall(coord_pattern, path_str)
                positions = [(int(x), int(y), int(z)) for x, y, z in coords]
            
            # Skip agents with empty paths (failed planning)
            if not positions:
                continue
            
            agent = Agent(agent_id, radius, speed, start_time, positions)
            self.agents.append(agent)
        
        print(f"Loaded {len(self.agents)} agents successfully")
    
    def get_agent_position_at_time(self, agent: Agent, abs_time: int) -> Optional[Tuple[int, int, int]]:
        """Get agent position at absolute time, accounting for start_time delays."""
        if abs_time < 0:
            return None
        
        if abs_time < agent.start_time:
            # Agent is waiting at start position
            if len(agent.path) > 0:
                return agent.path[0]  # Stay at start position
            else:
                return None  # No path available
        else:
            # Agent is executing its path
            path_time = abs_time - agent.start_time
            if path_time < len(agent.path):
                return agent.path[path_time]
            else:
                # Agent has finished its path, stays at final position
                return agent.path[-1] if agent.path else None
    
    def euclidean_distance_3d(self, pos1: Tuple[int, int, int], pos2: Tuple[int, int, int]) -> float:
        """Calculate 3D Euclidean distance between two positions."""
        return math.sqrt((pos1[0] - pos2[0])**2 + (pos1[1] - pos2[1])**2 + (pos1[2] - pos2[2])**2)
    
    def check_collisions(self) -> int:
        """Check for collisions between all agent pairs."""
        total_collisions = 0
        collision_pairs = []
        
        print(f"Checking collisions between {len(self.agents)} agents...")
        print(f"Safety distance: {self.min_separation_distance}m")
        
        for i in range(len(self.agents)):
            for j in range(i + 1, len(self.agents)):
                agent1 = self.agents[i]
                agent2 = self.agents[j]
                
                # Calculate absolute time ranges for both agents
                agent1_end_abs = agent1.start_time + len(agent1.path) - 1
                agent2_end_abs = agent2.start_time + len(agent2.path) - 1
                
                # Check collisions from time 0 until both agents have finished
                max_end_time = max(agent1_end_abs, agent2_end_abs)
                
                collision_times = []
                for abs_time in range(0, max_end_time + 1):
                    # Get positions for both agents at this absolute time
                    pos1 = self.get_agent_position_at_time(agent1, abs_time)
                    pos2 = self.get_agent_position_at_time(agent2, abs_time)
                    
                    if pos1 is None or pos2 is None:
                        continue
                    
                    # Check separation constraint violation
                    distance = self.euclidean_distance_3d(pos1, pos2)
                    required_separation = agent1.radius + agent2.radius + self.min_separation_distance
                    
                    if distance < required_separation:
                        collision_times.append(abs_time)
                
                if collision_times:
                    total_collisions += len(collision_times)
                    collision_pairs.append((agent1.id, agent2.id, collision_times))
                    print(f"COLLISION: Agents {agent1.id} and {agent2.id} at times {collision_times[:5]}{'...' if len(collision_times) > 5 else ''}")
        
        print(f"\nSUMMARY:")
        print(f"Total collisions detected: {total_collisions}")
        print(f"Agent pairs with collisions: {len(collision_pairs)}")
        
        if total_collisions == 0:
            print("✅ NO COLLISIONS DETECTED - Paths are collision-free!")
        else:
            print("❌ COLLISIONS DETECTED - Paths have collision issues!")
        
        return total_collisions

def main():
    if len(sys.argv) != 3:
        print("Usage: python3 verify_no_collisions.py <paths_file> <min_separation_distance>")
        sys.exit(1)
    
    paths_file = sys.argv[1]
    min_separation = float(sys.argv[2])
    
    verifier = CollisionVerifier(min_separation)
    verifier.load_agents_from_file(paths_file)
    collisions = verifier.check_collisions()
    
    return collisions

if __name__ == "__main__":
    main() 