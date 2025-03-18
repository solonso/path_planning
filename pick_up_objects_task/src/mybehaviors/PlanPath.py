import rospy
import tf
import math 
import numpy as np
from geometry_msgs.msg import Pose,PoseStamped
from nav_msgs.msg import Path
import py_trees
from nav_msgs.msg import Odometry
from mybehaviors.online_planning_conti import compute_path
from mybehaviors.online_planning_conti import StateValidityChecker
from mybehaviors.turtlebot_online_path_planning_node_conti import OnlinePlanner
import math
import tf
from tf.transformations import quaternion_from_euler, unit_vector
from geometry_msgs.msg import PoseStamped


# Behavior for planning path
class PlanPath(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super(PlanPath, self).__init__(name)
        self.blackboard = self.attach_blackboard_client(name=self.name)
        self.blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
        self.blackboard.set("goals",[[2, 3],[-0.5, 3.5]]) ,#, [2.4, 3.15],[0.7, 2.5], 1st three goals are pickup places, last one is droping place
        
        self.goal=PoseStamped()
        # planner class object
        self.odom_sub = rospy.Subscriber('/turtlebot/kobuki/odom_ground_truth', Odometry, self.odom_callback)
        self.current_pos = None
        
        self.planner=Planner(self.blackboard)
        self.waypoints=[]

    def odom_callback(self, data: Odometry):
        self.current_pos = [data.pose.pose.position.x, data.pose.pose.position.y]

    def setup(self):
        self.logger.debug("  %s [PlanPath::setup()]" % self.name)
        self.pathPub=rospy.Publisher("/turtlebot/planned_path",Path,queue_size=1,latch=True)

    def initialise(self):
        self.logger.debug("  %s [PlanPath::initialise()]" % self.name)
        # print("Planning to goal:")
        # print(self.blackboard.get("goal"))
        # print(self.goal)
        self.planner.waypoints=self.waypoints

    def update(self):
        try:
            self.logger.debug("  {}: computing path".format(self.name))
            self.planner.current_pose = self.current_pos
            path:Path=self.planner.plan(self.blackboard.goals[0])

            
            if len(path.poses) != 0:
                self.pathPub.publish(path)

                return py_trees.common.Status.SUCCESS
            else:
                self.logger.debug("  {}: Path not found".format(self.name))
                return py_trees.common.Status.FAILURE
        except:
            self.logger.debug("  {}: Error, path not computed".format(self.name))
            return py_trees.common.Status.FAILURE

    def terminate(self, new_status):
        self.logger.debug(
            "  %s [PlanPath::terminate().terminate()][%s->%s]"
            % (self.name, self.status, new_status)
        )


# simple planner class, replace with your RRT path planner
class Planner:
    def __init__(self,blackboard):
        # initialize planner params
        self.path=Path()
        self.path.header.frame_id="world_ned"
        self.blackboard=blackboard
        self.waypoints=[] 
        self.current_pos = None 
        self.online_planner = OnlinePlanner(gridmap_topic='/projected_map',odom_topic='/projece/turtlebot/odom_ground_truth', cmd_vel_topic='/turtlebot/kobuki/commands/velocity', dominion=np.array([-10.0, 10.0, -10.0, 10.0]), distance_threshold=1)
        self.odom_sub = rospy.Subscriber('/turtlebot/kobuki/odom_ground_truth', Odometry, self.odom_callback)
        # self.move_goal_sub = rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.get_goal) 

    def odom_callback(self, data: Odometry):
        _, _, yaw = tf.transformations.euler_from_quaternion([data.pose.pose.orientation.x, 
                                                              data.pose.pose.orientation.y,
                                                              data.pose.pose.orientation.z,
                                                              data.pose.pose.orientation.w])
        self.current_pos = [data.pose.pose.position.x, data.pose.pose.position.y,yaw]
    
    def get_goal(self, goal):
        # if self.svc.there_is_map:
            # Store goal (x, y) as a numpy array
        self.goal = [goal.pose.position.x, goal.pose.position.y]
        print("Received new goal:", self.goal)
    
    # def plan(self,goal:PoseStamped):
    #     for wp in self.waypoints:
    #         poseS=PoseStamped()
    #         poseS.pose.orientation.w=1
    #         poseS.pose.position.x=wp[0]
    #         poseS.pose.position.y=wp[1]
    #         self.path.poses.append(poseS)

    #     # self.path.poses.append(goal)
        
    #     return self.path 
               
    # def plan(self,goal:PoseStamped):
        
    #     self.online_planner.current_pose = self.current_pos
    #     # if len(self.blackboard.goals[0])>0:
    #     self.online_planner.goal = [2,3]#self.blackboard.get("goals")[0]
    #     # if goal:
    #     self.waypoints = self.online_planner.plan()
    #     for wp in self.waypoints:
    #         poseS=PoseStamped()
    #         poseS.pose.orientation.w=1
    #         poseS.pose.position.x=wp[0]
    #         poseS.pose.position.y=wp[1]
    #         self.path.poses.append(poseS)
    #         # self.path.poses.append(goal)
    #         # if self.path.poses:
    #         # # Modifying local copy and reassigning to ensure update
    #         #     goals = self.blackboard.goals
    #         #     if goals:
    #         #         goals[0].pop(0)
    #         #         self.blackboard.goals = goals
    #     return self.path
 
    def plan(self, goal: PoseStamped):
        # self.online_planner.current_pose = self.current_pos
        # # self.online_planner.goal = [2,3]  # Replace with actual goal if needed
        # self.waypoints = self.online_planner.plan()
        # self.online_planner.current_pose = self.current_pos
        #     # if len(self.blackboard.goals[0])>0:
        self.online_planner.goal = self.blackboard.get("goals")[0]
        #     # if goal:
        self.online_planner.current_pose = self.current_pos
        self.waypoints = self.online_planner.plan()
        # Clear the previous path before adding new waypoints
        self.path.poses.clear()

        for wp in self.waypoints:
            poseS = PoseStamped()
            poseS.pose.position.x = wp[0]
            poseS.pose.position.y = wp[1]
            
            # Compute desired yaw: difference between waypoint and current position
            dx = wp[0] - self.current_pos[0]
            dy = wp[1] - self.current_pos[1]
            yaw = math.atan2(dy, dx)
            
            # Convert yaw to quaternion
            quat = quaternion_from_euler(0, 0, yaw)
            poseS.pose.orientation.x = quat[0]
            poseS.pose.orientation.y = quat[1]
            poseS.pose.orientation.w = 0.7 
            
            self.path.poses.append(poseS)
            
        return self.path

# def plan(self, goal: PoseStamped):
#     self.online_planner.current_pose = self.current_pos
#     self.online_planner.goal = [2,3]  # Replace with dynamic goal if needed

#     self.waypoints = self.online_planner.plan()
    
#     if not self.waypoints or len(self.waypoints) == 0:
#         rospy.logwarn("No waypoints generated! Robot may keep rotating.")
#         return None  # Prevent sending an empty path

#     for wp in self.waypoints:
#         poseS = PoseStamped() 
#         poseS.pose.position.x = wp[0]
#         poseS.pose.position.y = wp[1]

#         # Compute meaningful orientation
#         dx = wp[0] - self.current_pos[0]
#         dy = wp[1] - self.current_pos[1]
#         yaw = math.atan2(dy, dx)  # Compute heading angle

#         # Convert yaw to normalized quaternion
#         quat = quaternion_from_euler(0, 0, yaw)
#         quat = unit_vector(quat)  

#         poseS.pose.orientation.x = quat[0]
#         poseS.pose.orientation.y = quat[1]
#         poseS.pose.orientation.z = quat[2]
#         poseS.pose.orientation.w = quat[3]  # ✅ Ensure full quaternion

#         self.path.poses.append(poseS)

#     return self.path
