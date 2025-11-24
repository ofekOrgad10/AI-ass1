import ex1_check
import search
import utils

id = ["123456789"]  # <-- Put your ID number here


class WateringProblem(search.Problem):
    """This class implements a plant watering problem"""

    def __init__(self, initial):
        """
        State is represented as a tuple of:
        - robots: tuple of (robot_id, row, col, current_load)
        - taps: tuple of ((row, col), remaining_water)
        - plants: tuple of ((row, col), water_received)
        
        initial is the dictionary containing the problem definition
        """
        # Save unchanging problem details
        self.size = initial["Size"]
        self.walls = frozenset(initial["Walls"])
        
        # Save max capacity of each robot (doesn't change)
        self.robot_capacities = {rid: data[3] for rid, data in initial["Robots"].items()}
        
        # Save water requirements of each plant (doesn't change)
        self.plant_requirements = {pos: water for pos, water in initial["Plants"].items()}
        
        # Create initial state
        initial_state = self._create_state(
            initial["Robots"],
            initial["Taps"],
            initial["Plants"]
        )
        
        search.Problem.__init__(self, initial_state)

    def _create_state(self, robots_dict, taps_dict, plants_dict):
        """Creates a hashable state from dictionary structures"""
        # Robots: tuple sorted by ID
        robots = tuple(sorted(
            [(rid, data[0], data[1], data[2]) for rid, data in robots_dict.items()]
        ))
        
        # Taps: tuple sorted by position
        taps = tuple(sorted(
            [((pos[0], pos[1]), water) for pos, water in taps_dict.items()]
        ))
        
        # Plants: tuple sorted by position (amount of water already received)
        # Initially all receive 0
        if isinstance(plants_dict, dict):
            plants = tuple(sorted(
                [((pos[0], pos[1]), 0) for pos in plants_dict.keys()]
            ))
        else:
            plants = plants_dict
        
        return (robots, taps, plants)

    def successor(self, state):
        """Generates all possible next states from the current state"""
        successors = []
        robots, taps, plants = state
        
        # Convert to dictionaries for easy access
        robot_positions = {(r, c): (rid, load) for rid, r, c, load in robots}
        tap_dict = {pos: water for pos, water in taps}
        plant_dict = {pos: water for pos, water in plants}
        
        # Check if any plant still needs water (early termination)
        any_plant_needs_water = any(
            plant_dict[pos] < self.plant_requirements[pos]
            for pos in plant_dict.keys()
        )
        
        if not any_plant_needs_water:
            return successors  # Goal reached, no successors needed
        
        # For each robot
        for robot_idx, (rid, r, c, load) in enumerate(robots):
            current_pos = (r, c)
            capacity = self.robot_capacities[rid]
            
            # LOAD action - only if on tap and has space
            if current_pos in tap_dict:
                tap_water = tap_dict[current_pos]
                
                if tap_water > 0 and load < capacity:
                    # Update robot
                    new_robots = list(robots)
                    new_robots[robot_idx] = (rid, r, c, load + 1)
                    
                    # Update tap
                    new_taps = [(pos, water - 1 if pos == current_pos else water) 
                                for pos, water in taps]
                    
                    new_state = (tuple(new_robots), tuple(new_taps), plants)
                    action = f"LOAD{{{rid}}}"
                    successors.append((action, new_state))
            
            # POUR action - only if on plant, has water, and plant needs it
            if current_pos in plant_dict:
                plant_water = plant_dict[current_pos]
                required = self.plant_requirements[current_pos]
                
                if load > 0 and plant_water < required:
                    # Update robot
                    new_robots = list(robots)
                    new_robots[robot_idx] = (rid, r, c, load - 1)
                    
                    # Update plant
                    new_plants = [(pos, water + 1 if pos == current_pos else water) 
                                  for pos, water in plants]
                    
                    new_state = (tuple(new_robots), taps, tuple(new_plants))
                    action = f"POUR{{{rid}}}"
                    successors.append((action, new_state))
            
            # Movement actions - only generate if robot might need to move
            # Skip if robot is on a tap/plant and can do useful action there
            can_load_here = (current_pos in tap_dict and 
                           tap_dict[current_pos] > 0 and 
                           load < capacity)
            can_pour_here = (current_pos in plant_dict and 
                           load > 0 and 
                           plant_dict[current_pos] < self.plant_requirements[current_pos])
            
            # Always allow movement, but prioritize useful actions
            for action_name, (dr, dc) in [("UP", (-1, 0)), ("DOWN", (1, 0)), 
                                          ("LEFT", (0, -1)), ("RIGHT", (0, 1))]:
                new_r, new_c = r + dr, c + dc
                
                # Legality checks
                if not (0 <= new_r < self.size[0] and 0 <= new_c < self.size[1]):
                    continue  # Out of bounds
                if (new_r, new_c) in self.walls:
                    continue  # Wall exists
                if (new_r, new_c) in robot_positions:
                    continue  # Another robot exists
                
                # Create new state
                new_robots = list(robots)
                new_robots[robot_idx] = (rid, new_r, new_c, load)
                new_state = (tuple(new_robots), taps, plants)
                
                action = f"{action_name}{{{rid}}}"
                successors.append((action, new_state))
        
        return successors

    def goal_test(self, state):
        """Check if all plants have received their required water amount"""
        robots, taps, plants = state
        
        for pos, water_received in plants:
            required = self.plant_requirements[pos]
            if water_received < required:
                return False
        
        return True

    def h_astar(self, node):
        """
        Improved admissible heuristic for A*
        
        Calculates a more informed lower bound:
        - Each water unit needs at least 1 POUR
        - Plus realistic distance estimates
        """
        state = node.state
        robots, taps, plants = state
        
        # Calculate how much water each plant still needs
        water_needed = {}
        for pos, water_received in plants:
            required = self.plant_requirements[pos]
            remaining = required - water_received
            if remaining > 0:
                water_needed[pos] = remaining
        
        if not water_needed:
            return 0
        
        total_needed = sum(water_needed.values())
        
        # Water currently carried by robots
        robot_water = [(rid, r, c, load) for rid, r, c, load in robots if load > 0]
        total_in_robots = sum(load for rid, r, c, load in robot_water)
        
        # Water available in taps
        tap_dict = {pos: water for pos, water in taps}
        
        # Minimum cost: must pour total_needed times
        min_cost = total_needed
        
        # Add distance estimate: find minimum total distance to deliver water
        if water_needed:
            # For water already in robots: min distance to closest plant
            if robot_water:
                min_delivery_dist = 0
                for rid, r, c, load in robot_water:
                    closest_plant_dist = float('inf')
                    for plant_pos in water_needed.keys():
                        dist = abs(r - plant_pos[0]) + abs(c - plant_pos[1])
                        closest_plant_dist = min(closest_plant_dist, dist)
                    if closest_plant_dist != float('inf'):
                        min_delivery_dist = max(min_delivery_dist, closest_plant_dist)
                min_cost += min_delivery_dist
            
            # For water still needed: estimate distance through closest tap
            water_to_fetch = max(0, total_needed - total_in_robots)
            if water_to_fetch > 0 and tap_dict:
                # Find a robot that needs to fetch water
                min_fetch_cost = float('inf')
                
                # Try each robot
                for rid, r, c, load in robots:
                    if load < self.robot_capacities[rid]:  # Robot can carry more
                        # Distance to closest tap
                        tap_dist = float('inf')
                        closest_tap = None
                        for tap_pos, tap_water in tap_dict.items():
                            if tap_water > 0:
                                dist = abs(r - tap_pos[0]) + abs(c - tap_pos[1])
                                if dist < tap_dist:
                                    tap_dist = dist
                                    closest_tap = tap_pos
                        
                        if closest_tap:
                            # From tap to closest plant
                            plant_dist = float('inf')
                            for plant_pos in water_needed.keys():
                                dist = abs(closest_tap[0] - plant_pos[0]) + abs(closest_tap[1] - plant_pos[1])
                                plant_dist = min(plant_dist, dist)
                            
                            total_dist = tap_dist + plant_dist
                            min_fetch_cost = min(min_fetch_cost, total_dist)
                
                if min_fetch_cost != float('inf'):
                    # Add a fraction of the cost to keep it admissible
                    # We divide by a factor because one trip can deliver multiple waters
                    min_cost += min_fetch_cost // max(1, self.robot_capacities[rid])
        
        return int(min_cost)

    def h_gbfs(self, node):
        """
        Improved heuristic for GBFS
        More aggressive and informative than A* (doesn't need to be admissible)
        """
        state = node.state
        robots, taps, plants = state
        
        # Calculate how much water each plant still needs
        water_needed = {}
        for pos, water_received in plants:
            required = self.plant_requirements[pos]
            remaining = required - water_received
            if remaining > 0:
                water_needed[pos] = remaining
        
        if not water_needed:
            return 0
        
        total_needed = sum(water_needed.values())
        total_in_robots = sum(load for rid, r, c, load in robots)
        tap_dict = {pos: water for pos, water in taps}
        
        heuristic = 0
        
        # Strategy: assign each robot to closest task and sum all costs
        used_water = 0
        
        # 1. Robots with water: distance to nearest plant + pours
        for rid, r, c, load in robots:
            if load > 0:
                min_dist = float('inf')
                for plant_pos in water_needed.keys():
                    dist = abs(r - plant_pos[0]) + abs(c - plant_pos[1])
                    min_dist = min(min_dist, dist)
                
                if min_dist != float('inf'):
                    # Cost: move to plant + pour all water
                    heuristic += min_dist + load
                    used_water += load
        
        # 2. Remaining water needed: closest path tap->plant
        remaining_water = total_needed - used_water
        if remaining_water > 0:
            # Find closest tap-plant pair
            min_tap_plant_total = float('inf')
            best_tap = None
            
            for tap_pos, tap_water in tap_dict.items():
                if tap_water > 0:
                    for plant_pos in water_needed.keys():
                        dist = abs(tap_pos[0] - plant_pos[0]) + abs(tap_pos[1] - plant_pos[1])
                        if dist < min_tap_plant_total:
                            min_tap_plant_total = dist
                            best_tap = tap_pos
            
            if best_tap:
                # Find closest robot to this tap
                min_robot_tap = float('inf')
                for rid, r, c, load in robots:
                    dist = abs(r - best_tap[0]) + abs(c - best_tap[1])
                    min_robot_tap = min(min_robot_tap, dist)
                
                if min_robot_tap != float('inf'):
                    # Total cost: robot->tap + tap->plant + loads + pours
                    heuristic += min_robot_tap + min_tap_plant_total + remaining_water * 2
        
        return int(heuristic)


def create_watering_problem(game):
    """Creates a plant watering problem from the description"""
    return WateringProblem(game)


if __name__ == '__main__':
    ex1_check.main()