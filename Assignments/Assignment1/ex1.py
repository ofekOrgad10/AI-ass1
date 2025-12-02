import ex1_check
import search
import utils

id = ["206765794"]  


class WateringProblem(search.Problem):
    """This class implements a plant watering problem, extending the generic search.Problem class."""

    def __init__(self, initial):
        """
        Constructor. Saves static problem details and creates the initial hashable state.
        'initial' is the dictionary containing the problem definition (Size, Walls, Taps, Plants, Robots).
        """
        # Save unchanging problem details (O(1))
        self.size = initial["Size"] # (N, M) dimensions of the grid
        self.walls = frozenset(initial["Walls"]) # Set of (r, c) wall coordinates (frozenset is hashable)
        
        # Save max capacity of each robot (doesn't change)
        # self.robot_capacities: {rid: capacity}
        self.robot_capacities = {rid: data[3] for rid, data in initial["Robots"].items()}
        
        # Save water requirements of each plant (doesn't change)
        # self.plant_requirements: {pos: required_water}
        self.plant_requirements = {pos: water for pos, water in initial["Plants"].items()}
        
        # Create the initial hashable state (tuple of tuples)
        initial_state = self._create_state(
            initial["Robots"],
            initial["Taps"],
            initial["Plants"]
        )
        
        # Initialize the base Problem class with the hashable initial state
        search.Problem.__init__(self, initial_state)

    def _create_state(self, robots_dict, taps_dict, plants_dict):
        """
        Creates the hashable State tuple: (Robots_Tuple, Taps_Tuple, Plants_Tuple).
        Sorting ensures state representation is canonical (consistent order).
        """
        # Robots_Tuple: tuple sorted by ID, storing (rid, row, col, current_load)
        robots = tuple(sorted(
            [(rid, data[0], data[1], data[2]) for rid, data in robots_dict.items()]
        ))
        
        # Taps_Tuple: tuple sorted by position, storing ((row, col), remaining_water)
        taps = tuple(sorted(
            [((pos[0], pos[1]), water) for pos, water in taps_dict.items()]
        ))
        
        # Plants_Tuple: tuple sorted by position, storing ((row, col), water_received)
        # If initializing, water_received is 0. If updating (recursive call), use existing data.
        if isinstance(plants_dict, dict):
            plants = tuple(sorted(
                [((pos[0], pos[1]), 0) for pos in plants_dict.keys()]
            ))
        else:
            plants = plants_dict # Use the existing tuple if it's already a state tuple
        
        return (robots, taps, plants)

    def successor(self, state):
        """Generates all possible next states from the current state (Successor Function)"""
        
        robots, taps, plants = state # Unpack the current state tuple
        
        # Create fast lookup dicts for efficiency in the inner loop
        robot_positions = {(r, c): (rid, load) for rid, r, c, load in robots}
        tap_dict = {pos: water for pos, water in taps}
        tap_water_total = sum(tap_dict.values()) # Optimization helper
        plant_dict = {pos: water for pos, water in plants}
        
        # Check if any plant still needs water (Optimization: if goal is reached, stop generating successors)
        any_plant_needs_water = any(
            plant_dict[pos] < self.plant_requirements[pos]
            for pos in plant_dict.keys()
        )
        
        if not any_plant_needs_water:
            return []

        # --- SINGLE ROBOT OPTIMIZATION CHECK ---
        is_single_robot = len(robots) == 1
        
        successors = []
        # For each robot 
        for robot_idx, (rid, r, c, load) in enumerate(robots):
            current_pos = (r, c)
            capacity = self.robot_capacities[rid]
            
            # Pre-calculate useful actions at the current position
            can_load_here = (current_pos in tap_dict and 
                             tap_dict[current_pos] > 0 and 
                             load < capacity and
                             tap_water_total > 0) # Check if there is any water left globally
                             
            can_pour_here = (current_pos in plant_dict and 
                             load > 0 and 
                             plant_dict[current_pos] < self.plant_requirements[current_pos])
            
            generated_useful_action = False
            
            # --- LOAD action ---
            if can_load_here:
                # [LOAD logic, identical to yours]
                tap_water = tap_dict[current_pos]
                
                # 1. Update robot (load increases by 1)
                new_robots = list(robots)
                new_robots[robot_idx] = (rid, r, c, load + 1)
                
                # 2. Update tap
                new_taps = [(pos, water - 1 if pos == current_pos else water) 
                             for pos, water in taps]
                
                # 3. Create new state
                new_state = (tuple(new_robots), tuple(new_taps), plants)
                action = f"LOAD{{{rid}}}"
                successors.append((action, new_state))
                generated_useful_action = True
            
            # --- POUR action ---
            if can_pour_here:
                
                
                # We need the water_received value from the current state:
                plant_water = plant_dict[current_pos] 
                
                # 1. Update robot (load decreases by 1)
                new_robots = list(robots)
                new_robots[robot_idx] = (rid, r, c, load - 1)
                
                # 2. Update plant (water received increases by 1) 
                new_plants = [(pos, water + 1 if pos == current_pos else water) 
                              for pos, water in plants]
                
                # 3. Create new state
                new_state = (tuple(new_robots), taps, tuple(new_plants))
                action = f"POUR{{{rid}}}"
                successors.append((action, new_state))
                generated_useful_action = True
            
            # --- MOVEMENT actions (Pruning applied here) ---
            
            # If R=1 and a useful action (LOAD or POUR) was generated, 
            # we MUST NOT generate movement, as it would be suboptimal.
            if is_single_robot and generated_useful_action:
                continue # Skip movement generation for the current robot

            # If R > 1, or if no useful action was possible, generate movement actions
            for action_name, (dr, dc) in [("UP", (-1, 0)), ("DOWN", (1, 0)), 
                                         ("LEFT", (0, -1)), ("RIGHT", (0, 1))]:
                new_r, new_c = r + dr, c + dc
                new_pos = (new_r, new_c)
                
                # Legality checks (identical to your original code):
                if not (0 <= new_r < self.size[0] and 0 <= new_c < self.size[1]):
                    continue # Out of bounds
                if new_pos in self.walls:
                    continue # Wall exists
                if new_pos in robot_positions:
                    continue # Another robot exists
                
                # Create new state (only robot position changes)
                new_robots = list(robots)
                new_robots[robot_idx] = (rid, new_r, new_c, load)
                new_state = (tuple(new_robots), taps, plants)
                
                action = f"{action_name}{{{rid}}}"
                successors.append((action, new_state))
        
        return successors
    def goal_test(self, state):
        """Checks if all plants have received their required water amount."""
        robots, taps, plants = state
        
        # Checks if the water received for each plant meets the requirement
        for pos, water_received in plants:
            required = self.plant_requirements[pos]
            if water_received < required:
                return False
        
        return True

    def h_astar(self, node):
        """
        Admissible Heuristic for A*. MUST NOT OVERESTIMATE the optimal cost.
        Cost = Total_Actions + Admissible_Distance_Penalty
        """
        state = node.state
        robots, taps, plants = state
        
        
        water_needed = {}
        for pos, water_received in plants:
            required = self.plant_requirements[pos]
            remaining = required - water_received
            if remaining > 0:
                water_needed[pos] = remaining
        
        if not water_needed:
            return 0
            
        total_needed = sum(water_needed.values()) # Total WU still required
        
        robot_water = [(rid, r, c, load) for rid, r, c, load in robots if load > 0]
        total_in_robots = sum(load for rid, r, c, load in robot_water)
        
        
        tap_dict = {pos: water for pos, water in taps}
        
        # Total POUR actions needed
        min_pours = total_needed
        # Total LOAD actions needed (WU not currently carried)
        min_loads = max(0, total_needed - total_in_robots)
        
        min_cost = min_pours + min_loads # Min actions = Total WU needed + Min loads needed
        
        # --- 2. Admissible Distance Penalty (Bottleneck Cost) ---
        # This part is highly likely to be the bottleneck (O(R*T*P) complexity)
        
        if water_needed:
            # A. Find minimum distance from already loaded robots to closest plant (Minimax)
            if robot_water:
                min_delivery_dist_from_loaded = 0
                for rid, r, c, load in robot_water: # O(R)
                    closest_plant_dist = float('inf')
                    for plant_pos in water_needed.keys(): # O(P)
                        dist = abs(r - plant_pos[0]) + abs(c - plant_pos[1]) # Manhattan dist
                        closest_plant_dist = min(closest_plant_dist, dist)
                    if closest_plant_dist != float('inf'):
                        min_delivery_dist_from_loaded = max(min_delivery_dist_from_loaded, closest_plant_dist)
                min_cost += min_delivery_dist_from_loaded # Add the max distance required for current water
            
            # B. Estimate distance for water still needed 
            water_to_fetch = max(0, total_needed - total_in_robots)
            if water_to_fetch > 0 and tap_dict:
                min_fetch_cost_for_one_trip = float('inf')
                
                for rid, r, c, load in robots: # O(R)
                    if load < self.robot_capacities[rid]: 
                        
                        # Find closest tap (O(T))
                        tap_dist = float('inf')
                        closest_tap = None
                        for tap_pos, tap_water in tap_dict.items():
                            if tap_water > 0:
                                dist = abs(r - tap_pos[0]) + abs(c - tap_pos[1])
                                if dist < tap_dist:
                                    tap_dist = dist
                                    closest_tap = tap_pos
                        
                        if closest_tap:
                            # Find closest plant from that tap (O(P))
                            plant_dist = float('inf')
                            for plant_pos in water_needed.keys():
                                dist = abs(closest_tap[0] - plant_pos[0]) + abs(closest_tap[1] - plant_pos[1])
                                plant_dist = min(plant_dist, dist)
                            
                            total_dist = tap_dist + plant_dist # R->T->P movement cost
                            min_fetch_cost_for_one_trip = min(min_fetch_cost_for_one_trip, total_dist)
                
                # Add a fraction of the cost to maintain admissibility
                # We divide by the robot's capacity (rid) because one trip can service multiple WUs.
                if min_fetch_cost_for_one_trip != float('inf'):
                    # The cost is added based on the individual robot's capacity (rid) that achieved the minimum cost
                    # Note: Finding the capacity that achieved the min_fetch_cost is inefficient. 
                    # Use max capacity (as a simpler lower bound) to keep the cost down and admissible:
                    max_cap_val = max(self.robot_capacities.values()) if self.robot_capacities else 1
                    min_cost += min_fetch_cost_for_one_trip // max_cap_val
        
        return int(min_cost)

    def h_gbfs(self, node):
        """
        GBFS Heuristic. Does NOT need to be admissible; should be highly informative 
        and aggressive to find a solution quickly.
        """
        state = node.state
        robots, taps, plants = state
        
        # O(P) preparation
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
        
        # Heuristic based on reducing total water needed (primary goal) and current movement cost.
        heuristic = 0
        used_water = 0
        
        # 1. Robots with water: distance to nearest plant + actual pours needed
        for rid, r, c, load in robots: # O(R)
            if load > 0:
                min_dist = float('inf')
                for plant_pos in water_needed.keys(): # O(P)
                    dist = abs(r - plant_pos[0]) + abs(c - plant_pos[1])
                    min_dist = min(min_dist, dist)
                
                if min_dist != float('inf'):
                    # Heuristic = Distance to plant + Pours (weighted heavily)
                    heuristic += min_dist + load * 2 # Multiply load to emphasize pouring
                    used_water += load
        
        # 2. Remaining water needed: estimate cost of one trip (R->T->P) * total remaining WUs
        remaining_water = total_needed - used_water
        if remaining_water > 0:
            # Find the best R -> T -> P path (cheapest cost for one WU)
            min_robot_tap_plant_total = float('inf')
            
            for tap_pos, tap_water in tap_dict.items(): # O(T)
                if tap_water > 0:
                    for plant_pos in water_needed.keys(): # O(P)
                        dist_t_to_p = abs(tap_pos[0] - plant_pos[0]) + abs(tap_pos[1] - plant_pos[1])
                        
                        min_robot_tap = float('inf')
                        for rid, r, c, load in robots: # O(R)
                            dist_r_to_t = abs(r - tap_pos[0]) + abs(c - tap_pos[1])
                            min_robot_tap = min(min_robot_tap, dist_r_to_t)
                        
                        if min_robot_tap != float('inf'):
                            min_robot_tap_plant_total = min(min_robot_tap_plant_total, min_robot_tap + dist_t_to_p)
            
            if min_robot_tap_plant_total != float('inf'):
                # Total cost: Estimated trip distance + all necessary LOAD/POUR actions
                # This is aggressive: assumes one robot can handle all remaining WUs with max cost trip.
                heuristic += min_robot_tap_plant_total + remaining_water * 2
        
        # GBFS prioritizes states with lower HEURISTIC value.
        return int(heuristic)


def create_watering_problem(game):
    """Creates a plant watering problem from the description"""
    return WateringProblem(game)


if __name__ == '__main__':
    ex1_check.main()