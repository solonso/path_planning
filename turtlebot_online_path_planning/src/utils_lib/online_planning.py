import numpy as np

import copy
from .RRT import RRT
import math

def wrap_angle(angle):
    return (angle + ( 2.0 * np.pi * np.floor( ( np.pi - angle ) / ( 2.0 * np.pi ) ) ) )

def distance_to_goal(self):
        return math.sqrt((self.goal_x - self.x)**2 + (self.goal_y - self.y)**2)

class StateValidityChecker:
    """ Checks if a position or a path is valid given an occupancy map."""

    # Constructor
    def __init__(self, distance=0.1, is_unknown_valid=True):
        # map: 2D array of integers which categorizes world occupancy
        self.map = None 
        # map sampling resolution (size of a cell))                            
        self.resolution = None
        # world position of cell (0, 0) in self.map                      
        self.origin = (0,0) #None
        # set method has been called                          
        self.there_is_map = False
        # radius arround the robot used to check occupancy of a given position                 
        self.distance = distance                    
        # if True, unknown space is considered valid
        self.is_unknown_valid = is_unknown_valid    
    
    # Set occupancy map, its resolution and origin. 
    def set(self, data, resolution, origin):
        self.map = data
        self.resolution = resolution
        self.origin = np.array(origin)
        self.there_is_map = True
    
    # Given a pose, returs true if the pose is not in collision and false othewise.
    def is_valid(self, pose):
        coord_robo_pos = self.__position_to_map__(pose)
        
        # Get dimensions from map array itself
        max_x, max_y = self.map.shape
        
        cells_to_check = int(self.distance / self.resolution)
        
        for i in range(-cells_to_check, cells_to_check + 1):
            for j in range(-cells_to_check, cells_to_check + 1):
                x = coord_robo_pos[0] + i
                y = coord_robo_pos[1] + j
                
                # Check boundaries using actual map shape
                if x < 0 or x >= max_x or y < 0 or y >= max_y:
                    return self.is_unknown_valid  # Handle out-of-bounds as unknown
                
                cell_value = self.map[x, y]  # Fixed typo from 'map' to 'self.map'
                
                if cell_value == 100:    # Occupied
                    return False
                if cell_value == -1:     # Unknown
                    return self.is_unknown_valid
                    
        return True
    # def is_valid(self, pose): 

    #     # TODO: convert world robot position to map coordinates using method __position_to_map__
    #     # TODO: check occupancy of the vicinity of a robot position (indicated by self.distance atribute). 
    #     # Return True if free, False if occupied and self.is_unknown_valid if unknown. 
    #     # If checked position is outside the map bounds consider it as unknown.
    #     pass

    # def is_valid(self, pose):

    #     coord_robo_pos = self.__position_to_map__(pose)#, self.origin, self.resolution, self.shape
        
    #     # Calculate the number of cells to check around the robot
    #     cells_to_check = int(self.distance / self.resolution)
        
    #     # Check the surrounding cellss
    #     for i in range(-cells_to_check, cells_to_check + 1):
    #         for j in range(-cells_to_check, cells_to_check + 1):
    #             x = coord_robo_pos[0] + i
    #             y = coord_robo_pos[1] + j
                
    #             # Check if the cell is within the map boundaries
    #             if x < 0 or x >= self.map.shape[0] or y < 0 or y >= self.map.shape[1]:
    #                 return False
                
    #             if self.map[x, y] == -1:
    #                 return self.is_unknown_valid
                
    #             # Check if the cell is occupied
    #             if self.map[x, y] == 100:
    #                 return False
        
    #     return True    

    # Given a path, returs true if the path is not in collision and false othewise.
    # def check_path(self, path):

    #     # TODO: Discretize the positions between 2 waypoints with an step_size = 2*self.distance
    #     # TODO: for each point check if `is_valid``. If only one element is not valid return False, otherwise True.
    #     print("checking path\n")
    #     step_size = 2 * self.distance

    #     for i in range(len(path) - 1):
    #         start = np.array([path[i][0],path[i][1]])
    #         end = np.array([path[i + 1][0],path[i + 1][1]])
    #         diff = end - start
    #         distance = np.linalg.norm(diff)
 
    #         num_points = int(distance / step_size) 
    #         points_tbv = np.linspace(start, end, num_points)
    #         for int_point in points_tbv:  #int_point->intermediate point
    #             if not self.is_valid(int_point):
    #                 return False
    #     return True
    
    def check_path(self, path):

        # TODO: Discretize the positions between 2 waypoints with an step_size = 2*self.distance
        # TODO: for each point check if `is_valid``. If only one element is not valid return False, otherwise True.

        step_size = 0.5 * self.distance
        
        # Discretize the path
        for i in range(len(path) - 1):
            start = np.array(path[i])   # Convert the start position to a numpy array
            end = np.array(path[i+1])   # Convert the end position
            vec = end - start           # the vector between the two points 
            dist = np.linalg.norm(vec)

            if dist == 0:  # Handle identical points
                continue

            direction = (vec / dist) *step_size # Normalized direction vector

            current = start.copy()
            remaining_dist = dist

            # Check points along the segment
            while remaining_dist > step_size:
                current += list(map(int, direction))
                if not self.is_valid(current.tolist()):
                    return False
                remaining_dist -= step_size

             # Explicitly check the endpoint
            if not self.is_valid(end.tolist()):
                return False
            
        # Check the first waypoint
        if len(path) > 0 and not self.is_valid(path[0]):
            return False
        
        return True

    # Transform position with respect the map origin to cell coordinates
    def __position_to_map__(self, p):
        # TODO: convert world position to map coordinates. 
        x = int((p[0] - self.origin[0]) / self.resolution)
        y = int((p[1] - self.origin[1]) / self.resolution)
        return x, y
    def __map_to_position__(self,m):
        xm = m[0] * self.resolution + self.origin[0]
        ym = m[1] * self.resolution + self.origin[1]
        return xm, ym
    
# Define Planner class (you can take code from Autonopmous Systems course!)
class Planner:
    def  __init__(self,start, goal, state_validity_checker, max_iterations=100000):
        # define constructor ...
        self.rrt_planner = RRT(start=start, goal=goal,p=0.2,map=state_validity_checker.map,goal_threshold=0.2,  max_iter=max_iterations, step_size=10, search_radius=10)
    
    def compute_path(self, q_start, q_goal,smooth_path):
        # Implement RRT algorithm.
        # Use the state_validity_checker object to see if a position is valid or not.
        if smooth_path:
            nodes,edges,_,_ = self.rrt_planner.rrt(smooth_path=True)
        else:
            nodes,edges = self.rrt_planner.rrt(smooth_path=False)
        return nodes

    def smooth_path(self, nodes):
        # Optionally, you can implement a finction to smooth the RRT path.
        smth_path = self.rrt_planner.smooth( nodes)
        return smth_path

    # def ... # If you need any auxiliar method include it in this class


# Planner: This function has to plan a path from start_p to goal_p. To check if a position is valid the 
# StateValidityChecker class has to be used. The planning dominion must be specified as well as the maximum planning time.
# The planner returns a path that is a list of poses ([x, y]).
def compute_path(start_p, goal_p,smooth_path, state_validity_checker, max_iterations):

    # TODO: Plan a path from start_p to goal_p inside dominiont using a Planner Object and the 
    # StateValidityChecker Object previously defined.
    planner = Planner(start_p, goal_p, state_validity_checker, max_iterations=max_iterations)
    planned_path = planner.compute_path(start_p, goal_p,smooth_path=True)
    planned_path = [[node.x, node.y] for node in planned_path ]
    # state_validity_checker.check_path(planned_path)
    # TODO: if solved, return a list with the [x, y] points in the solution path.
    # example: [[x1, y1], [x2, y2], ...]
    # TODO: Ensure that the path brings the robot to the goal (with a small tolerance)!
    return planned_path
    # if state_validity_checker.check_path(planned_path):
    #     return planned_path
    # else:
    #     return []
    

# Controller: Given the current position and the goal position, this function computes the desired 
# lineal velocity and angular velocity to be applied in order to reah the goal.

# def move_to_point(current, goal,msg, Kv=0.5, Kw=0.5, max_v=2, max_w=2):
    
#     # TODO: Use a proportional controller which sets a velocity command to move from current position to goal (u = Ke)
#     # To avoid strange curves, first correct the orientation and then the distance. 
#     # Hint: use wrap_angle function to maintain yaw in [-pi, pi]
#     # This function should return only  linear velocity (v) and angular velocity (w)
#     dif_x = goal[0] - current[0]
#     dif_y = goal[1] - current[1]

#     heading_to_goal = math.atan2(dif_y, dif_x)
#     ang = heading_to_goal - msg.theta

#     dif_theta = wrap_angle(ang)

#     dist_to_goal = distance_to_goal()

#     v_d = np.clip(Kv * dist_to_goal, -max_v, max_v)
#     w_d = np.clip(Kw * dif_theta, -max_w, max_w)

#     return v_d, w_d

def move_to_point(current, goal, Kv=0.5, Kw=0.5):
    dx = goal[0] - current[0]
    dy = goal[1] - current[1]
    target_angle = np.arctan2(dy, dx)
    current_angle = current[2]
    angle_diff = wrap_angle(current_angle-target_angle)
    if abs(angle_diff) > 0.1:
        w = Kw * angle_diff
        v = 0.0
    else:
        distance = np.hypot(dx, dy)
        v = Kv * distance
        w = 0.0
    return v, w

# from rrt import RRT

# def wrap_angle(angle):
#     return (angle + ( 2.0 * np.pi * np.floor( ( np.pi - angle ) / ( 2.0 * np.pi ) ) ) )

# class StateValidityChecker:
#     """ Checks if a position or a path is valid given an occupancy map."""

#     # Constructor
#     def __init__(self, distance=0.1, is_unknown_valid=True):
#         # map: 2D array of integers which categorizes world occupancy
#         self.map = None 
#         # map sampling resolution (size of a cell))                            
#         self.resolution = None
#         # world position of cell (0, 0) in self.map                      
#         self.origin = None
#         # set method has been called                          
#         self.there_is_map = False
#         # radius arround the robot used to check occupancy of a given position                 
#         self.distance = distance                    
#         # if True, unknown space is considered valid
#         self.is_unknown_valid = is_unknown_valid    
    
#     # Set occupancy map, its resolution and origin. 
#     def set(self, data, resolution, origin):
#         self.map = data
#         self.resolution = resolution
#         self.origin = np.array(origin)
#         self.there_is_map = True

#         #setting the height and width of the map
#         # self.shape_x  = data.shape[0] #Height ie the row grid
#         # self.shape_y = data.shape[1]  #Width ie the coulmn grid
    
#     # Given a pose, returs true if the pose is not in collision and false othewise.
#     def is_valid(self, pose):
#         coord_robo_pos = self.__position_to_map__(pose)
        
#         # Get dimensions from map array itself
#         max_x, max_y = self.map.shape
        
#         cells_to_check = int(self.distance / self.resolution)
        
#         for i in range(-cells_to_check, cells_to_check + 1):
#             for j in range(-cells_to_check, cells_to_check + 1):
#                 x = coord_robo_pos[0] + i
#                 y = coord_robo_pos[1] + j
                
#                 # Check boundaries using actual map shape
#                 if x < 0 or x >= max_x or y < 0 or y >= max_y:
#                     return self.is_unknown_valid  # Handle out-of-bounds as unknown
                
#                 cell_value = self.map[x, y]  # Fixed typo from 'map' to 'self.map'
                
#                 if cell_value == 100:    # Occupied
#                     return False
#                 if cell_value == -1:     # Unknown
#                     return self.is_unknown_valid
                    
#         return True

#     # Given a path, returs true if the path is not in collision and false othewise.
#     def check_path(self, path):

#         # TODO: Discretize the positions between 2 waypoints with an step_size = 2*self.distance
#         # TODO: for each point check if `is_valid``. If only one element is not valid return False, otherwise True.

#         step_size = 0.5 * self.distance
        
#         # Discretize the path
#         for i in range(len(path) - 1):
#             start = np.array(path[i])   # Convert the start position to a numpy array
#             end = np.array(path[i+1])   # Convert the end position
#             vec = end - start           # the vector between the two points 
#             dist = np.linalg.norm(vec)

#             if dist == 0:  # Handle identical points
#                 continue

#             direction = (vec / dist) *step_size # Normalized direction vector

#             current = start.copy()
#             remaining_dist = dist

#             # Check points along the segment
#             while remaining_dist > step_size:
#                 current += list(map(int, direction))
#                 if not self.is_valid(current.tolist()):
#                     return False
#                 remaining_dist -= step_size

#              # Explicitly check the endpoint
#             if not self.is_valid(end.tolist()):
#                 return False
            
#         # Check the first waypoint
#         if len(path) > 0 and not self.is_valid(path[0]):
#             return False
        
#         return True


#     # Transform position with respect the map origin to cell coordinates
#     def __position_to_map__(self, pose):

#         # TODO: convert world position to map coordinates. 
#         x = int(round((pose[0] - self.origin[0]) / self.resolution))
#         y = int(round((pose[1] - self.origin[1]) / self.resolution))
#         return (x, y)
    
# # Define Planner class (you can take code from Autonopmous Systems course!)
# class Planner:
#     def  __init__(self, start, goal,state_validity_checker, max_iterations=10000, dominion=[-10, 10, -10, 10], dq=0.5, p=0.2):
#         # define constructor ...
#         self.svc = state_validity_checker
#         self.max_iter = max_iterations
#         self.dominion = dominion
#         self.dq = dq
#         self.p = p
#         self.goal = goal
#         self.start = start
#         self.nodes = [{'point': np.array(self.start)[:2], 'parent': None, 'cost' : 0}]

    
    
#     def compute_path(self, q_goal):
#         q_goal = np.array(q_goal)
#         for _ in range(self.max_iter):
#             # Get valid random point using your method
#             q_rand = self.find_valid_random_point()
            
#             # Find nearest node using your nearest_vertex method
#             q_near = self.nearest_vertex(q_rand)
            
#             # Steer towards random point using your method
#             q_new = self.steer(q_near['point'], q_rand)
            
#             # Check path validity using your method
#             if self.check_segment(q_new, q_near['point']):
#                 # Find nearby nodes using your method
#                 near_nodes = self.find_near_nodes(q_new, max_dist=4)
                
#                 # Initialize cost through nearest node
#                 min_cost = q_near['cost'] + np.linalg.norm(q_new - q_near['point'])
#                 q_new_parent = q_near
                
#                 # Check for cheaper paths through nearby nodes
#                 for node in near_nodes:
#                     if self.check_segment(q_new, node['point']):
#                         potential_cost = node['cost'] + np.linalg.norm(q_new - node['point'])
#                         if potential_cost < min_cost:
#                             min_cost = potential_cost
#                             q_new_parent = node
                
#                 # Add new node to tree with optimal parent
#                 new_node = self.add_new_node(q_new, q_new_parent, min_cost)
                
#                 # Rewire tree using your method
#                 # self.rewire(new_node, near_nodes)
                
#                 # Check goal proximity
#                 if (np.linalg.norm(new_node['point'] - q_goal) <= self.dq and 
#                     self.check_segment(new_node['point'], q_goal)):
                    
#                     # Add goal node to tree
#                     goal_cost = new_node['cost'] + np.linalg.norm(q_goal - new_node['point'])
#                     goal_node = self.add_new_node(q_goal, new_node, goal_cost)
                    
#                     # Reconstruct and validate full path
#                     total_path = self.reconstruct_path(goal_node)
                    
#                     return total_path
#                     # if self.svc.check_path(total_path):
#                     #     # Smooth path using your method
#                     #     return self.smooth_path(total_path, self.start, q_goal)
        
#         return []

#     #Done 5
#     def smooth_path(self, path, start, goal):
#         # Optionally, you can implement a finction to smooth the RRT path.
#         if len(path) < 2:
#             return path
        
#         smooth = [goal]  # Starting with goal
#         current = goal
#         counter = 0
#         max_iterations = 10000  # Safety limit

#         while True:
#             found_connection = False
#             # Check points backward from start to goal (exclude goal)
#             for point in reversed(path[:-1]):  
#                 if self.svc.check_path([point, current]):
#                     smooth.append(point)
#                     current = point
#                     found_connection = True
#                     break  # Move to next segment
            
#             # Add this check to use found_connection properly
#             if not found_connection:
#                 print("No connection found in iteration")
#                 break  # Exit if no progress made

#             # Check if we've reached near the start
#             if self.is_close(current, start):
#                 break

#             # Avoid infinite loops
#             counter += 1
#             if counter >= max_iterations:
#                 print("Max iterations reached")
#                 return path  # Fallback to original path

#         smooth.reverse()  # Reverse to start-to-goal order
#         return smooth

#     #Done 1
#     def sample_random_point(self):
#         if np.random.random() < self.p:
#             return (self.goal[0], self.goal[1])
#         else:
#             x = np.random.uniform(self.dominion[0], self.dominion[1]) #minimum and maximum of x
#             y = np.random.uniform(self.dominion[2], self.dominion[3]) #mnimum and maximum of y
#             return (x, y)

#     #Done 2
#     def nearest_vertex(self, q_rand):
#         min_dist = np.inf
#         nearest = None
#         tree = self.nodes
#         for node in tree:
#             if node['point'] is None:
#                 continue  # Skip invalid nodes
#             # Extract 2D coordinates
#             node_x = node['point'][0]
#             node_y = node['point'][1]
            
#             # Equivalent distance calculation
#             dist = np.hypot(node_x - q_rand[0], node_y - q_rand[1])

#             if dist < min_dist:
#                 min_dist = dist
#                 nearest = node  # Return the full node object
#         return nearest   

#     #Done 3
#     def steer(self, q_near, q_rand):
#         q_near_np = np.array(q_near)
#         q_rand_np = np.array(q_rand)
#         direction = q_rand_np - q_near_np
#         dist = np.linalg.norm(direction)

#         if dist == 0:
#             return q_near_np
        
#         if self.dq > dist:
#             return q_rand_np  # Return full random_point if within delta_q range
        
#         step = min(self.dq, dist)
#         direction_unit = direction / dist

#         q_new = q_near_np + direction_unit * step
#         return [int(q_new[0]), int(q_new[1])]
    
#     #Done 4
#     def reconstruct_path(self, goal_node):
#         path = [goal_node['point']]
#         current = goal_node
#         # Loop until start node (parent is None)
#         while current['parent'] is not None:

#             # 
#             parent_found = None
#             for node in self.nodes:  #
#                 if np.array_equal(node['point'], current['parent']):
#                     parent_found = node
#                     break
                    
#             if parent_found is None:  # 
#                 break
                
#             current = parent_found
#             path.append(current['point'])  # 
        
#         return path[::-1]  # 
    
#     ####Check###
#     def add_new_node(self, new_point, parent_node, new_node_cost):
#         parent_point = parent_node['point'] if parent_node and 'point' in parent_node else None
#         cost = new_node_cost if parent_point is not None else 0  # Ensure proper cost assignment
        
#         new_node = {
#             'point': new_point,
#             'parent': parent_point,
#             'cost': cost
#         }
#         self.nodes.append(new_node)
#         return new_node
    
#     def find_valid_random_point(self):
#         qrand = self.sample_random_point()
#         return qrand if self.svc.is_valid(qrand) else self.find_valid_random_point()

#     def check_segment(self, q_new, q_near):
#         return self.svc.check_path([q_new, q_near])

#     def find_near_nodes(self, new_point, max_dist):
#         near = []
#         for node in self.nodes:
#             if np.linalg.norm(new_point - node['point'][:2]) <= max_dist:
#                 near.append(node)
#         return near

#     def rewire(self, new_node, near_nodes):
#         for node in near_nodes:
#             new_cost = new_node['cost'] + np.linalg.norm(new_node['point'][:2] - node['point'][:2])
#             if new_cost < node['cost'] and self.check_segment(new_node['point'][:2], node['point'][:2]):
#                 node['parent'] = new_node['point']
#                 node['cost'] = new_cost
#                 self.update_descendant_costs(node)

#     def update_descendant_costs(self, node):
#         for child in [n for n in self.nodes if np.array_equal(n['parent'], node['point'])]:
#             child['cost'] = node['cost'] + np.linalg.norm(child['point'] - node['point'])
#             self.update_descendant_costs(child)

#     def is_close(self, a, b, tol=0.01):
#         if a is None or b is None:
#             return False
#         print(f"Checking proximity: {np.linalg.norm(np.array(a)-np.array(b)) <= tol}")
#         return np.linalg.norm(np.array(a)-np.array(b)) <= tol



# # Planner: This function has to plan a path from start_p to goal_p. To check if a position is valid the 
# # StateValidityChecker class has to be used. The planning dominion must be specified as well as the maximum planning time.
# # The planner returns a path that is a list of poses ([x, y]).
# def compute_path(start_p, goal_p, state_validity_checker, dominion, max_iterations=1000):
#     # Validate start and goal positions
#     if not state_validity_checker.is_valid(start_p) or not state_validity_checker.is_valid(goal_p):
#         return []
    
#     # CORRECTED PARAMETER ORDER
#     planner = Planner(
#         start=start_p,
#         goal=goal_p,  # Was missing this parameter
#         state_validity_checker=state_validity_checker,
#         max_iterations=max_iterations,
#         dominion=dominion,
#         dq=0.5,
#         p=0.2
#     )

#     # Compute raw path using RRT*
#     raw_path = planner.compute_path(goal_p)  # Pass goal to planner's method
    
#     # Smooth the path if one was found
#     if not raw_path:
#         return []
    
#     # smooth_path = planner.smooth_path(raw_path, start_p, goal_p)
    
#     # Final validation check
#     # if state_validity_checker.check_path(smooth_path):
#     #     return smooth_path
#     # return []
#     if state_validity_checker.check_path(raw_path):
#         return raw_path
#     return []


# # Controller: Given the current position and the goal position, this function computes the desired 
# # lineal velocity and angular velocity to be applied in order to reah the goal.
# def move_to_point(current, goal, Kv=0.5, Kw=0.5):
    
#     # TODO: Use a proportional controller which sets a velocity command to move from current position to goal (u = Ke)
#     # To avoid strange curves, first correct the orientation and then the distance. 
#     # Hint: use wrap_angle function to maintain yaw in [-pi, pi]
#     # This function should return only  linear velocity (v) and angular velocity (w)
    
#     # return v, w
#     dx = goal[0] - current[0]
#     dy = goal[1] - current[1]
#     target_angle = np.arctan2(dy, dx)
#     current_angle = current[2]
#     angle_diff = wrap_angle(target_angle - current_angle)
#     if abs(angle_diff) > 0.1:
#         w = Kw * angle_diff
#         v = 0.0
#     else:
#         distance = np.hypot(dx, dy)
#         v = Kv * distance
#         w = 0.0
#     return v, w