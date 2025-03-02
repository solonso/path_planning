#!/usr/bin/python3
import numpy as np
import rospy
import tf

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA 
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped 
from utils_lib.online_planning_conti import StateValidityChecker, move_to_point, compute_path
# from utils_lib.online_planning_ompl import StateValidityChecker, move_to_point, compute_path
from utils_lib.RRT import RRT 
from utils_lib.online_planning_conti import Planner
# from utils_lib.online_planning_ompl import Planner
class OnlinePlanner:

    # OnlinePlanner Constructor
    def __init__(self, gridmap_topic, odom_topic, cmd_vel_topic, dominion, distance_threshold):

        # ATTRIBUTES
        # List of points which define the plan. None if there is no plan
        self.path = []
        # State Validity Checker object                                                 
        self.svc = StateValidityChecker(distance_threshold)
        # Current robot SE2 pose [x, y, yaw], None if unknown            
        self.current_pose = None
        # Goal where the robot has to move, None if it is not set                                                                   
        self.goal = None
        # Last time a map was received (to avoid map update too often)                                                
        self.last_map_time = rospy.Time.now()
        # Dominion [min_x_y, max_x_y] in which the path planner will sample configurations                           
        self.dominion = dominion                                        

        # CONTROLLER PARAMETERS
        # Proportional linear velocity controller gain
        self.Kv = 2
        # Proportional angular velocity controller gain                   
        self.Kw = 3
        # Maximum linear velocity control action                   
        self.v_max = 0.15
        # Maximum angular velocity control action               
        self.w_max = 0.3   
        # self.v_max = 0.15
        # self.w_max = 0.3                
        # self.distance_threshold = 0.2             

        # PUBLISHERS
        # Publisher for sending velocity commands to the robot
        self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=1) # Publisher to cmd_vel_topic
        # Publisher for visualizing the path with rviz
        self.marker_pub = rospy.Publisher('/path_marker', Marker, queue_size=1)
        # SUBSCRIBERS
        self.gridmap_sub = rospy.Subscriber(gridmap_topic, OccupancyGrid, self.get_gridmap) # Subscriber to gridmap_topic from Octomap Server  
        self.odom_sub = rospy.Subscriber(odom_topic, Odometry, self.get_odom) # Subscriber to odom_topic  
        self.move_goal_sub = rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.get_goal) # Subscriber to /move_base_simple/goal published by rviz    
        #flags
        # self.ismoving = False
        
        # TIMERS
        # Timer for velocity controller
        rospy.Timer(rospy.Duration(0.1), self.controller)
    
    # Odometry callback: Gets current robot pose and stores it into self.current_pose
    def get_odom(self, odom):
        _, _, yaw = tf.transformations.euler_from_quaternion([odom.pose.pose.orientation.x, 
                                                              odom.pose.pose.orientation.y,
                                                              odom.pose.pose.orientation.z,
                                                              odom.pose.pose.orientation.w])

        # Store current position (x, y, yaw) as a np.array in self.current_pose var.
        self.current_pose = np.array([(odom.pose.pose.position.x), 
                                      (odom.pose.pose.position.y), 
                                      yaw])
        # print("New pose received: ", self.current_pose )

    # Map callback: Gets the latest occupancy map published by Octomap server and update 
    # the state validity checker
    # def get_gridmap(self, gridmap):
      
    #     # To avoid map update too often (change value '1' if necessary)
    #     if (gridmap.header.stamp - self.last_map_time).to_sec() > 5:            
    #         self.last_map_time = gridmap.header.stamp

    #         # Update State Validity Checker
    #         env = np.array(gridmap.data).reshape(gridmap.info.height, gridmap.info.width).T
    #         origin = [gridmap.info.origin.position.x, gridmap.info.origin.position.y]
    #         self.svc.set(env, gridmap.info.resolution, origin)
    #         # If the robot is following a path, check if it is still valid
    #         if len(self.path) > 0 and not self.ismoving:
    #             print("Map received!")

    #             # create total_path adding the current position to the rest of waypoints in the path
    #             self.path = [self.current_pose] + self.path
    #             # TODO: check total_path validity. If total_path is not valid replan
    #             # if not self.svc.check_path(total_path):
    #             #     print("Path invalid, replanning...")
    #             #     self.plan()
    #         # print("Map received!")

    #     else:
    #         print("Map not received")
    # 
    def get_gridmap(self, gridmap):
        # Avoid updating the map too frequently (change '1' if necessary)
        if (gridmap.header.stamp - self.last_map_time).to_sec() > 1:            
            self.last_map_time = gridmap.header.stamp

            # Update the State Validity Checker
            env = np.array(gridmap.data).reshape(gridmap.info.height, gridmap.info.width).T
            origin = [gridmap.info.origin.position.x, gridmap.info.origin.position.y]
            self.svc.set(env, gridmap.info.resolution, origin)

            # If the robot is following a path, check if it is still valid
            if self.path is not None and len(self.path) > 0:

                # Create total_path by adding the current position to the rest of waypoints
                total_path = [self.current_pose[0:2]] + self.path

                # Check total_path validity. If total_path is not valid, replan
                if not self.svc.check_path(total_path):
                    rospy.logerr("Current path is not valid")
                    self.path = []
                    self.plan()
                else:
                    rospy.logwarn("Current path is valid")
 
    # def get_gridmap(self, gridmap):
    #     if (gridmap.header.stamp - self.last_map_time).to_sec() > 1:            
    #         self.last_map_time = gridmap.header.stamp
    #         env = np.array(gridmap.data).reshape(gridmap.info.height, gridmap.info.width).T
    #         origin = [gridmap.info.origin.position.x, gridmap.info.origin.position.y]
    #         self.svc.set(env, gridmap.info.resolution, origin)

    #         if self.path and len(self.path) > 0:
    #             total_path = [self.current_pose[0:2]] + self.path
    #             # Corrected method name to check_path
    #             if not self.svc.check_path(total_path):
    #                 rospy.logerr("Path is not valid anymore")
    #                 self.path = []
    #                 self.plan()
    # Goal callback: Get new goal from /move_base_simple/goal topic published by rviz 
    # and computes a plan to it using self.plan() method
    # def get_goal(self, goal):
    #     print("New goal received: ", goal)
    #     if self.svc.there_is_map:
    #         # TODO: Store goal (x,y) as a numpy aray in self.goal var and print it 
    #         self.goal = np.array([(goal.pose.position.x), (goal.pose.position.y)])#self.svc.__position_to_map__(np.array([(goal.pose.position.x), (goal.pose.position.y)]))
    #         # new_goal = self.svc.__map_to_position__(np.array(self.goal))
    #         # self.goal = [goal.pose.position.x,goal.pose.position.y]
    #         print("Goal:",goal)
    #         # Plan a new path to self.goal
    #         self.plan()

    def get_goal(self, goal):
        if self.svc.there_is_map:
            # Store goal (x, y) as a numpy array
            self.goal = np.array([goal.pose.position.x, goal.pose.position.y])
            print("Received new goal:", self.goal)

            # Check if the goal is valid before planning
            if self.svc.is_valid(self.goal):
                self.plan()  # Plan a new path to self.goal
            else:
                print("Goal is not valid")



    # Solve plan from current position to self.goal. 
    def plan(self):
        # Invalidate previous plan if available
        self.path = []

        print("Compute new path")
        # TODO: plan a path from self.current_pose to self.goal
        current =self.current_pose[0:2]# self.svc.__position_to_map__(np.array([self.current_pose[0],self.current_pose[1]]))
        # goal = (int(self.goal[0]),int(self.goal[1]))
        # self.path = compute_path(current,goal,self.svc,max_iterations=1000)
        computed_path= compute_path(start_p=current, goal_p=self.goal, state_validity_checker=self.svc, dominion=self.dominion, max_iterations=1000)#(start_p=current, goal_p=self.goal,smooth_path=True,state_validity_checker=self.svc, max_iterations=3000)
        self.path = computed_path# [self.svc.__map_to_position__(p) for p in computed_path]

        # TODO: If planning fails, consider increasing the planning time, retry the planning a few times, etc.
        if len(self.path) == 0:
            print("Planning failed. Retrying...")
            # Retry planning
            self.path = compute_path(start_p=current, goal_p=self.goal, state_validity_checker=self.svc, dominion=self.dominion, max_iterations=1000)#(self.current_pose[0:2], self.goal, self.svc.map, self.svc, max_iterations=2000)
            if len(self.path) == 0:
                print("Planning failed. Retrying...")
                # Retry planning
                computed_path= compute_path(start_p=current, goal_p=self.goal, state_validity_checker=self.svc, dominion=self.dominion, max_iterations=1000)#compute_path(self.current_pose[0:2], self.goal, self.svc.map, self.svc, max_iterations=3000)
                self.path = computed_path#[self.svc.__map_to_position__(p) for p in computed_path]
        if len(self.path) == 0:
            print("Path not found!")
        else:
            print("Path found")
            # Publish plan marker to visualize in rviz
            self.publish_path()
            # remove initial waypoint in the path (current pose is already reached)
            del self.path[0]                    
        

    # This method is called every 0.1s. It computes the velocity comands in order to reach the 
    # next waypoint in the path. It also sends zero velocity commands if there is no active path.

    def controller(self, event):
        v = 0
        w = 0
        if len(self.path) > 0:

            # TODO: If current waypoint is reached with some tolerance (0.1) move to the next waypoint.
            if np.linalg.norm(self.path[0] - self.current_pose[0:2]) < 0.1:  

                del self.path[0]

                # If it was the last waypoint in the path show a message indicating it   
                if len(self.path) == 0:
                    self.goal = None
                    print("Final position reached!")
                    
            else: # TODO: Compute velocities using controller function in utils_lib (online_planning)
                v,w = move_to_point(self.current_pose, self.path[0], self.Kv, self.Kw)
        else:
            pass
        # # Publish velocity commands
        self.__send_commnd__(v, w)


    # def controller(self, event):
    #     if len(self.path) > 0:
    #         if np.linalg.norm(np.array(self.current_pose[0:2]) - np.array(self.path[0][0:2])) < 0.3:
    #             self.path.pop(0)
    #             if len(self.path) == 0:
    #                 print("Goal reached!")
    #                 self.__send_commnd__(0, 0)  # Stop smoothly
    #                 return

    #         # Compute velocities smoothly
    #         v, w = move_to_point(self.current_pose, self.path[0], Kv=self.Kv, Kw=self.Kw)
            
    #         # Apply velocity smoothing (e.g., simple low-pass filtering)
    #         v = 0.9 * v + 0.1 * v  # Adjust weight for smoothing
    #         w = 0.9 * w + 0.1 * w

    #         self.__send_commnd__(v, w)

  
  
    # def controller(self, event):
    #     v = 0
    #     w = 0
    #     self.ismoving = True
    #     if len(self.path) > 0:
    #         print("controller called",self.path)
    #         if np.linalg.norm(np.array(self.current_pose[0:2]) - np.array(self.path[0][0:2])) < 0.2: # TODO: If current waypoint is reached with some tolerance move to the next waypoint. 
    #             self.current_pose = self.path[0]
    #             self.path.pop(0)

    #             # If it was the last waypoint in the path show a message indicating it 
    #             if len(self.path) == 0:
    #                 print("Goal reached!")

    #         else: # TODO: Compute velocities using controller function in utils_lib
    #             v,w = move_to_point(self.current_pose, self.path[0], Kv=self.Kv, Kw=self.Kw)
                 
                        
    #     # Publish velocity commands
    #     self.__send_commnd__(v, w)
    

    # PUBLISHER HELPERS
    # Transform linear and angular velocity (v, w) into a Twist message and publish it
    def __send_commnd__(self, v, w):
        cmd = Twist()
        cmd.linear.x = np.clip(v, -self.v_max, self.v_max)
        cmd.linear.y = 0
        cmd.linear.z = 0
        cmd.angular.x = 0
        cmd.angular.y = 0
        cmd.angular.z = -np.clip(w, -self.w_max, self.w_max)
        self.cmd_pub.publish(cmd)





    # Publish a path as a series of line markers
    def publish_path(self):
        if len(self.path) > 1:
            print("Publish path!")
            m = Marker()
            m.header.frame_id = 'world_ned'
            m.header.stamp = rospy.Time.now()
            m.id = 0
            m.type = Marker.LINE_STRIP
            m.ns = 'path'
            m.action = Marker.DELETE
            m.lifetime = rospy.Duration(0)
            self.marker_pub.publish(m)

            m.action = Marker.ADD
            m.scale.x = 0.1
            m.scale.y = 0.0
            m.scale.z = 0.0
            
            m.pose.orientation.x = 0
            m.pose.orientation.y = 0
            m.pose.orientation.z = 0
            m.pose.orientation.w = 1
            
            color_red = ColorRGBA()
            color_red.r = 1
            color_red.g = 0
            color_red.b = 0
            color_red.a = 1
            color_blue = ColorRGBA()
            color_blue.r = 0
            color_blue.g = 0
            color_blue.b = 1
            color_blue.a = 1

            p = Point()
            p.x = self.current_pose[0]
            p.y = self.current_pose[1]
            p.z = 0.0
            m.points.append(p)
            m.colors.append(color_blue)
            
            for n in self.path:
                p = Point()
                p.x = n[0]
                p.y = n[1]
                p.z = 0.0
                m.points.append(p)
                m.colors.append(color_red)
            
            self.marker_pub.publish(m)
            
            
# MAIN FUNCTION
if __name__ == '__main__':
    rospy.init_node('turtlebot_online_path_planning_node')   
    node = OnlinePlanner('/projected_map', '/turtlebot/odom_ground_truth', '/turtlebot/kobuki/commands/velocity', np.array([-10.0, 10.0, -10.0, 10.0]), 0.2)
    # Run forever
    rospy.spin()

    
# import numpy as np
# import rospy
# import tf

# from geometry_msgs.msg import Twist
# from nav_msgs.msg import Odometry
# from visualization_msgs.msg import Marker
# from geometry_msgs.msg import Point
# from std_msgs.msg import ColorRGBA 
# from nav_msgs.msg import OccupancyGrid
# from geometry_msgs.msg import PoseStamped
# # from rrt_ml import RRT
# from utils_lib.online_planning import StateValidityChecker, Planner, move_to_point, compute_path

# # from ..src.utils_lib.online_planning import StateValidityChecker, move_to_point, compute_path

# class OnlinePlanner:

#     # OnlinePlanner Constructor
#     def __init__(self, gridmap_topic, odom_topic, cmd_vel_topic, dominion, distance_threshold):

#         # ATTRIBUTES
#         # List of points which define the plan. None if there is no plan
#         self.path = []
#         # State Validity Checker object                                                 
#         self.svc = StateValidityChecker(distance_threshold)
#         # Current robot SE2 pose [x, y, yaw], None if unknown            
#         self.current_pose = None
#         # Goal where the robot has to move, None if it is not set                                                                   
#         self.goal = None
#         # Last time a map was received (to avoid map update too often)                                                
#         self.last_map_time = rospy.Time.now()
#         # Dominion [min_x_y, max_x_y] in which the path planner will sample configurations                           
#         self.dominion = dominion                                        

#         # CONTROLLER PARAMETERS
#         # Proportional linear velocity controller gain
#         self.Kv = 0.5
#         # Proportional angular velocity controller gain                   
#         self.Kw = 0.5
#         # Maximum linear velocity control action                   
#         self.v_max = 1
#         # Maximum angular velocity control action               
#         self.w_max = 1                

#         # PUBLISHERS
#         # Publisher for sending velocity commands to the robot
#         self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=10) # Publisher to cmd_vel_topic
#         # Publisher for visualizing the path with rviz
#         self.marker_pub = rospy.Publisher('/path_marker', Marker, queue_size=1)
#         # SUBSCRIBERS
#         self.gridmap_sub = rospy.Subscriber(gridmap_topic, OccupancyGrid, self.get_gridmap) # Subscriber to gridmap_topic from Octomap Server  
#         self.odom_sub = rospy.Subscriber(odom_topic, Odometry, self.get_odom) # Subscriber to odom_topic  
#         self.move_goal_sub = rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.get_goal) # Subscriber to /move_base_simple/goal published by rviz    
#         # TIMERS
#         # Timer for velocity controller
#         rospy.Timer(rospy.Duration(0.1), self.controller)
    
#     # Odometry callback: Gets current robot pose and stores it into self.current_pose
#     def get_odom(self, odom):
#         _, _, yaw = tf.transformations.euler_from_quaternion([odom.pose.pose.orientation.x, 
#                                                               odom.pose.pose.orientation.y,
#                                                               odom.pose.pose.orientation.z,
#                                                               odom.pose.pose.orientation.w])

#         # Store current position (x, y, yaw) as a np.array in self.current_pose var.
#         self.current_pose = np.array([int(odom.pose.pose.position.x), 
#                                       int(odom.pose.pose.position.y), 
#                                       yaw])
#         print("New pose received: ", self.current_pose )

#     # Map callback: Gets the latest occupancy map published by Octomap server and update 
#     # the state validity checker
#     def get_gridmap(self, gridmap):
      
#         # To avoid map update too often (change value '1' if necessary)
#         if (gridmap.header.stamp - self.last_map_time).to_sec() > 1:            
#             self.last_map_time = gridmap.header.stamp

#             # Update State Validity Checker
#             env = np.array(gridmap.data).reshape(gridmap.info.height, gridmap.info.width).T
#             origin = [gridmap.info.origin.position.x, gridmap.info.origin.position.y]
#             self.svc.set(env, gridmap.info.resolution, origin)
#             # If the robot is following a path, check if it is still valid
#             if len(self.path) > 0:
#                 print("Map received!")

#                 # create total_path adding the current position to the rest of waypoints in the path
#                 total_path = [self.current_pose[0:2]] + self.path
#                 # TODO: check total_path validity. If total_path is not valid replan
#                 if not self.svc.check_path(total_path):
#                     print("Path invalid, replanning...")
#                     self.plan()
#             # print("Map received!")

#         else:
#             print("Map not received") 
#     # Goal callback: Get new goal from /move_base_simple/goal topic published by rviz 
#     # and computes a plan to it using self.plan() method
#     def get_goal(self, goal):
#         print("New goal received: ", goal)
#         if self.svc.there_is_map:
#             # TODO: Store goal (x,y) as a numpy aray in self.goal var and print it 
#             self.goal = self.svc.__position_to_map__(np.array([(goal.pose.position.x), (goal.pose.position.y)]))
#             print("Goal:",self.goal)
#             # Plan a new path to self.goal
#             self.plan()


#     # Solve plan from current position to self.goal. 
#     def plan(self):
#         # Invalidate previous plan if available
#         self.path = []

#         print("Compute new path")
#         # TODO: plan a path from self.current_pose to self.goal
#         current = self.svc.__position_to_map__(np.array([self.current_pose[0],self.current_pose[1]]))
#         goal = (int(self.goal[0]),int(self.goal[1]))
#         # self.path = compute_path(current,goal,self.svc,max_iterations=1000)
#         # self.path = Planner(start=current, goal=goal, state_validity_checker, dominion=[-10, 10, -10, 10], dq=0.5, p=0.2)
#         # self.path = compute_path(self.current_pose[0:2], self.goal, self.svc, self.dominion, max_iterations=1000)
#         self.path = compute_path(current[0:2], goal, self.svc, self.dominion, max_iterations=1000)

#         # TODO: If planning fails, consider increasing the planning time, retry the planning a few times, etc.
#         if len(self.path) == 0:
#             print("Planning failed. Retrying...")
#             # Retry planning
#             self.path = compute_path(current[0:2], goal, self.svc, self.dominion, max_iterations=1000)
#             if len(self.path) == 0:
#                 print("Planning failed. Retrying...")
#                 # Retry planning
#                 self.path = compute_path(current[0:2], self.goal, self.svc, self.dominion, max_iterations=1000)

#         if len(self.path) == 0:
#             print("Path not found!")
#         else:
#             print("Path found")
#             # Publish plan marker to visualize in rviz
#             self.publish_path()
#             # remove initial waypoint in the path (current pose is already reached)
#             del self.path[0]                 
        

#     # This method is called every 0.1s. It computes the velocity comands in order to reach the 
#     # next waypoint in the path. It also sends zero velocity commands if there is no active path.
#     def controller(self, event):
#         v = 0
#         w = 0
#         if len(self.path) > 0:
#             print("controller called",self.path)
#             if np.linalg.norm(np.array(self.current_pose[0:2]) - np.array(self.path[0])) < 1: # TODO: If current waypoint is reached with some tolerance move to the next waypoint. 
#                 self.current_pose = self.path[0]
#                 self.path.pop(0)

#                 # If it was the last waypoint in the path show a message indicating it 
#                 if len(self.path) == 0:
#                     print("Goal reached!")

#             else: # TODO: Compute velocities using controller function in utils_lib
#                 v,w = move_to_point(self.current_pose, self.path[0], Kv=self.Kv, Kw=self.Kw)

                        
#         # Publish velocity commands
#         self.__send_commnd__(v, w)
    

#     # PUBLISHER HELPERS
#     # Transform linear and angular velocity (v, w) into a Twist message and publish it
#     def __send_commnd__(self, v, w):
#         cmd = Twist()
#         cmd.linear.x = np.clip(v, -self.v_max, self.v_max)
#         cmd.linear.y = 0
#         cmd.linear.z = 0
#         cmd.angular.x = 0
#         cmd.angular.y = 0
#         cmd.angular.z = np.clip(w, -self.w_max, self.w_max)
#         self.cmd_pub.publish(cmd)


#     # Publish a path as a series of line markers
#     def publish_path(self):
#         if len(self.path) > 1:
#             print("Publish path!")
#             m = Marker()
#             m.header.frame_id = 'odom'
#             m.header.stamp = rospy.Time.now()
#             m.id = 0
#             m.type = Marker.LINE_STRIP
#             m.ns = 'path'
#             m.action = Marker.DELETE
#             m.lifetime = rospy.Duration(0)
#             self.marker_pub.publish(m)

#             m.action = Marker.ADD
#             m.scale.x = 0.1
#             m.scale.y = 0.0
#             m.scale.z = 0.0
            
#             m.pose.orientation.x = 0
#             m.pose.orientation.y = 0
#             m.pose.orientation.z = 0
#             m.pose.orientation.w = 1
            
#             color_red = ColorRGBA()
#             color_red.r = 1
#             color_red.g = 0
#             color_red.b = 0
#             color_red.a = 1
#             color_blue = ColorRGBA()
#             color_blue.r = 0
#             color_blue.g = 0
#             color_blue.b = 1
#             color_blue.a = 1

#             p = Point()
#             p.x = self.current_pose[0]
#             p.y = self.current_pose[1]
#             p.z = 0.0
#             m.points.append(p)
#             m.colors.append(color_blue)
            
#             for n in self.path:
#                 p = Point()
#                 p.x = n[0]
#                 p.y = n[1]
#                 p.z = 0.0
#                 m.points.append(p)
#                 m.colors.append(color_red)
            
#             self.marker_pub.publish(m)
            
            
# # MAIN FUNCTION
# if __name__ == '__main__':
#     rospy.init_node('turtlebot_online_path_planning_node')   
#     node = OnlinePlanner('/projected_map', '/turtlebot/odom_ground_truth', '/cmd_vel', np.array([-10.0, 10.0, -10.0, 10.0]), 0.2)
#     # Run forever
#     rospy.spin()