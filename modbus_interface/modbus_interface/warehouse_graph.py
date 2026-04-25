# warehouse_map_data.py

import heapq
from typing import List, Tuple, Dict

# --- GRAPH DEFINITION based on the provided sketch (warehouse_path.jpeg) ---
# Nodes: H=Home, P1, P2, P3=Intersections, Des1, Des2, Des3=Destinations

WAREHOUSE_GRAPH = {
    # Node: [(Neighbor, Distance_m, Direction), ...]
    
    # Top Row Intersections (Left to Right)
    'P1': [('H', 2.0, 'EAST')], 
    'H': [('P1', 2.0, 'WEST'), ('P2', 1.0, 'EAST'), ('Int1', 2.0, 'SOUTH')], # New Int1 node
    'P2': [('H', 1.0, 'WEST'), ('P3', 1.0, 'EAST')],
    'P3': [('P2', 1.0, 'WEST'), ('Des3', 2.0, 'SOUTH')],

    # Vertical Intersections (Int1)
    'Int1': [('H', 2.0, 'NORTH'), ('Int2', 2.0, 'SOUTH'), ('Int3', 1.0, 'WEST')], # Int1 is below Home
    
    # Mid-Row Intersections (Int2, Int3)
    'Int3': [('Int1', 1.0, 'EAST'), ('Des1', 2.0, 'SOUTH')], # Int3 is to the left of Int1
    'Int2': [('Int1', 2.0, 'NORTH'), ('Des2', 2.0, 'WEST')], # Int2 is below Int1

    # Bottom Row (Destinations)
    'Des1': [('Int3', 2.0, 'NORTH'), ('P4', 1.0, 'WEST')], # P4 is the bottom-left corner
    'Des2': [('Int2', 2.0, 'EAST')],
    'Charging Station': [('P3', 2.0, 'NORTH')],
    
    # Outer Corners
    'P4': [('Des1', 1.0, 'EAST'), ('P5', 4.0, 'NORTH')], # P4 is bottom-left corner
    'P5': [('P4', 4.0, 'SOUTH')], # P5 is top-left corner
}

# User-friendly names for the destinations
DESTINATIONS = {
    "Destination 1": "Des1",
    "Destination 2": "Des2",
    "Charging Station": "Charging Station"
}

# The starting node is HOME
START_NODE = 'H'

# --- DIJKSTRA'S ALGORITHM (Unchanged, remains correct) ---
def find_shortest_path(graph: Dict[str, List[Tuple[str, float, str]]], start_node: str, end_node: str) -> Tuple[List[str], float]:
    """Uses Dijkstra's algorithm to find the shortest path in meters."""
    priority_queue = [(0, start_node, [start_node])]
    distances = {node: float('inf') for node in graph}
    distances[start_node] = 0
    
    while priority_queue:
        current_dist, current_node, path = heapq.heappop(priority_queue)

        if current_dist > distances[current_node]:
            continue
        
        if current_node == end_node:
            return path, current_dist

        for neighbor, weight, _ in graph.get(current_node, []):
            distance = current_dist + weight
            if distance < distances[neighbor]:
                distances[neighbor] = distance
                heapq.heappush(priority_queue, (distance, neighbor, path + [neighbor]))
                
    return [], 0.0

# --- PATH TO ACTIONS (Unchanged, remains correct) ---
def path_to_actions(graph: Dict[str, List[Tuple[str, float, str]]], node_path: List[str]) -> List[Tuple[str, float]]:
    """Converts a sequence of nodes into a sequence of (Action, Distance) tuples."""
    if not node_path or len(node_path) < 2:
        return []

    simple_actions = []
    for i in range(len(node_path) - 1):
        current_node = node_path[i]
        next_node = node_path[i+1]
        
        transition = next((t for t in graph.get(current_node, []) if t[0] == next_node), None)
        
        if transition:
            _, distance, _ = transition 
            simple_actions.append(("Forward", distance)) 
                
    return simple_actions