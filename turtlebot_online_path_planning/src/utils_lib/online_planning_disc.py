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
    
    def check_path(self, path, step_size=0.02):
        waypoints = []  # Store interpolated points

        # Discretizing the path
        for i in range(len(path) - 1):
            start = np.array(path[i])  
            end = np.array(path[i + 1])  
            vec = end - start          
            dist = np.linalg.norm(vec)

            if dist == 0:  # Ensuring identical waypoints are checked
                if not self.is_valid(start.tolist()):
                    return False
                continue

            num_steps = int(dist / step_size)  # Number of interpolation steps

            for j in range(num_steps):
                interpolation = float(j) / num_steps
                x = start[0] * (1 - interpolation) + end[0] * interpolation
                y = start[1] * (1 - interpolation) + end[1] * interpolation
                x_cell, y_cell = self.__position_to_map__((x, y))
                for xc in range(x_cell - 4, x_cell + 4):
                    for yc in range(y_cell - 4, y_cell + 4):
                        if xc < 0 or xc >= self.map.shape[0] or yc < 0 or yc >= self.map.shape[1]:
                            continue
                        if self.map[xc, yc] == 100:
                            return False

                waypoints.append((x, y))

        # Checking all waypoints for validity
        for w in waypoints:
            if not self.is_valid(w):
                return False

        # Ensuring the first and last waypoints are checked
        if len(path) > 0 and not self.is_valid(path[0]):
            return False
        if len(path) > 0 and not self.is_valid(path[-1]):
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
    
def move_to_point(current, goal, Kv=0.5, Kw=0.5):
    
    # TODO: Use a proportional controller which sets a velocity command to move from current position to goal (u = Ke)
    # To avoid strange curves, first correct the orientation and then the distance. 
    # Hint: use wrap_angle function to maintain yaw in [-pi, pi]
    # This function should return only  linear velocity (v) and angular velocity (w)
    psi_d = np.arctan2(goal[1] - current[1], goal[0] - current[0])  
    w_d = -Kw * wrap_angle(psi_d - current[2])
    v_d = 0
    if abs(w_d) < 0.05: 
        v_d = Kv * np.linalg.norm(goal - current[0:2])
    return v_d, w_d