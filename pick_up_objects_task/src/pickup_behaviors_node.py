#!/usr/bin/env python

import rospy
import rospkg
import py_trees
import time
from mybehaviors.FollowPath import FollowPath
from mybehaviors.CheckObject import CheckObject
from mybehaviors.GetObject import GetObject
from mybehaviors.LetObject import LetObject
from mybehaviors.PlanPath import PlanPath
from pick_up_objects_task.srv import CheckPath, CheckPathResponse
from mybehaviors.svc_service_node import CheckPathService
import py_trees.blackboard as bb


if __name__ == "__main__":

    py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node("behavior_trees")
    
    # Set up the blackboard with goals.
    blackboard = bb.Client(name="blackboard")
    blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
    blackboard.set("goals", [[1.6, 0.7], [-0.2, 3.5], [2.55, 3.15], [-0.2, 3.5], [0.5, 2.37], [-0.2, 3.5]])
    
    # Create pick behaviors.
    plan_pick = PlanPath("PlanPick", blackboard)
    follow_pick = FollowPath("FollowPick")
    check_pick = CheckObject("CheckPick")
    get_ball = GetObject("GetBall")
    
    check_path_service = CheckPathService(plan_pick.planner)
    
    # Create drop behaviors.
    plan_drop = PlanPath("PlanDrop", blackboard)
    follow_drop = FollowPath("FollowDrop")
    drop_ball = LetObject("DropBall")

    # Build the Drop Sequence.
    drop_seq = py_trees.composites.Sequence("DropSequence", memory=True)
    # dropseq_invert = py_trees.decorators.Inverter(name="DropSeqInvert",
    #                                         child=drop_seq) 
    dropseq_repeat = py_trees.decorators.Retry(name="DropSeqRepeat",
                                            child=drop_seq, num_failures=999)  # Selector resets children on failure
    # retry_follow = py_trees.decorators.Repeat(name="RepeatFollow",
    #                                         child=follow_drop, num_success=1)  # Selector resets children on failure
    retry_plan = py_trees.decorators.Repeat(name="RepeatPlan",
                                            child=plan_drop, num_success=1)
    drop_seq.add_children([retry_plan,follow_drop,drop_ball])
    
    # Build the Pick Sequence.
    pick_seq = py_trees.composites.Sequence("PickSequence", memory=True)
    pick_seq.add_children([plan_pick, follow_pick, check_pick, get_ball])
    
    # Build the Pick-and-Place Sequence as a parent that first picks then drops.
    pick_and_place_seq = py_trees.composites.Sequence("PickAndPlaceSequence", memory=True)
    pick_and_place_seq.add_children([pick_seq, dropseq_repeat])  # ✅ Use retry_drop instead of drop_seq
    
    # Wrap the entire pick-and-place sequence in a Repeat decorator to execute it 3 times.
    repeat_pick_and_place = py_trees.decorators.Repeat(
        child=pick_and_place_seq,
        num_success=3,
        name="RepeatPickAndPlace"
    )
    
    # Create the root of the tree and add the repeated pick-and-place sequence.
    root = py_trees.composites.Sequence("RootSequence", memory=True)
    root.add_child(repeat_pick_and_place)
    
    # Create and setup the behavior tree.
    behavior_tree = py_trees.trees.BehaviourTree(root=root)
    behavior_tree.setup(timeout=15)
    
    # Optionally, save the tree as an image.
    rospack = rospkg.RosPack()
    filepath = rospack.get_path("pick_up_objects_task")
    py_trees.display.render_dot_tree(root=root, target_directory=filepath)
    
    # Tick the tree until completion.
    try:
        while not rospy.is_shutdown():
            if behavior_tree.root.status != py_trees.common.Status.SUCCESS:
                behavior_tree.tick()
                time.sleep(0.5)
            else:
                print("Task complete: all balls have been picked and placed.")
                break
    except KeyboardInterrupt:
        pass



# #!/usr/bin/env python

# import rospy
# import rospkg
# import py_trees
# import time
# from mybehaviors.FollowPath import FollowPath
# from mybehaviors.CheckObject import CheckObject
# from mybehaviors.GetObject import GetObject
# from mybehaviors.LetObject import LetObject
# from mybehaviors.PlanPath import PlanPath
# from pick_up_objects_task.srv import CheckPath, CheckPathResponse
# from mybehaviors.svc_service_node import CheckPathService
# import py_trees.blackboard as bb


# if __name__ == "__main__":

#     py_trees.logging.level = py_trees.logging.Level.DEBUG
#     rospy.init_node("behavior_trees")
    
#     # Set up the blackboard with goals.
#     blackboard = bb.Client(name="blackboard")
#     blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
#     blackboard.set("goals", [[2.6, 3.15], [-0.25, 3.5]])#[[1.6, 0.7], [-0.25, 3.5], [2.6, 3.15], [-0.25, 3.5], [0.9, 2.5], [-0.25, 3.5]])
    
#     # Create pick behaviors.
#     plan_pick = PlanPath("PlanPick", blackboard)
#     follow_pick = FollowPath("FollowPick")
#     check_pick = CheckObject("CheckPick")
#     get_ball = GetObject("GetBall")
    
#     check_path_service = CheckPathService(plan_pick.planner)
    
#     # Create drop behaviors.
#     plan_drop = PlanPath("PlanDrop", blackboard)
#     follow_drop = FollowPath("FollowDrop")
#     drop_ball = LetObject("DropBall")
    
#     # Build the Pick Sequence.
#     pick_seq = py_trees.composites.Sequence("PickSequence", memory=True)
#     pick_seq.add_children([plan_pick, follow_pick, check_pick, get_ball])
    
#     # Build the Drop Sequence.
#     drop_seq = py_trees.composites.Sequence("DropSequence", memory=True)
#     drop_seq.add_children([plan_drop, follow_drop, drop_ball])
    
#     # Wrap the Drop Sequence with the RepeatUntilSuccess decorator
#     retry_drop = py_trees.decorators.Repeat(child=drop_seq,num_success=1, name="RetryDrop")
    
#     # Build the Pick-and-Place Sequence as a parent that first picks then drops.
#     pick_and_place_seq = py_trees.composites.Sequence("PickAndPlaceSequence", memory=True)
#     pick_and_place_seq.add_children([pick_seq, retry_drop])  # Use retry_drop instead of drop_seq
    
#     # Wrap the entire pick-and-place sequence in a Repeat decorator to execute it 3 times.
#     repeat_pick_and_place = py_trees.decorators.Repeat(
#         child=pick_and_place_seq,
#         num_success=3,
#         name="RepeatPickAndPlace"
#     )
    
#     # Create the root of the tree and add the repeated pick-and-place sequence.
#     root = py_trees.composites.Sequence("RootSequence", memory=True)
#     root.add_child(repeat_pick_and_place)
    
#     # Create and setup the behavior tree.
#     behavior_tree = py_trees.trees.BehaviourTree(root=root)
#     behavior_tree.setup(timeout=15)
    
#     # Optionally, save the tree as an image.
#     rospack = rospkg.RosPack()
#     filepath = rospack.get_path("pick_up_objects_task")
#     py_trees.display.render_dot_tree(root=root, target_directory=filepath)
    
#     # Tick the tree until completion.
#     try:
#         while not rospy.is_shutdown():
#             if behavior_tree.root.status != py_trees.common.Status.SUCCESS:
#                 behavior_tree.tick()
#                 time.sleep(0.5)
#             else:
#                 print("Task complete: all balls have been picked and placed.")
#                 break
#     except KeyboardInterrupt:
#         pass

# #!/usr/bin/env python

# import rospy
# import rospkg
# from geometry_msgs.msg import PoseStamped
# from std_srvs.srv import Trigger, TriggerRequest
# import py_trees
# import time
# from mybehaviors.FollowPath import FollowPath
# from mybehaviors.CheckObject import CheckObject
# from mybehaviors.GetObject import GetObject
# from mybehaviors.LetObject import LetObject
# from mybehaviors.PlanPath import PlanPath
# from pick_up_objects_task.srv import CheckPath, CheckPathResponse
# from mybehaviors.svc_service_node import CheckPathService
# import py_trees.blackboard as bb

# if __name__ == "__main__":
    
#     py_trees.logging.level = py_trees.logging.Level.DEBUG
#     rospy.init_node("behavior_trees")
    
#     # Set up the blackboard with goals.
#     blackboard = bb.Client(name="blackboard")
#     blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
#     blackboard.set("goals", [[1.6, 0.7], [-0.25, 3.5], [2.6, 3.15], [-0.25, 3.5], [0.9, 2.5], [-0.25, 3.5]])
    
#     # Create pick behaviors.
#     plan_pick = PlanPath("PlanPick", blackboard)
#     follow_pick = FollowPath("FollowPick")
#     check_pick = CheckObject("CheckPick")
#     get_ball = GetObject("GetBall")
    
#     check_path_service = CheckPathService(plan_pick.planner)
    
#     # Create drop behaviors.
#     plan_drop = PlanPath("PlanDrop", blackboard)
#     follow_drop = FollowPath("FollowDrop")
#     drop_ball = LetObject("DropBall")
    
#     # Build the Pick Sequence.
#     pick_seq = py_trees.composites.Sequence("PickSequence", memory=True)
#     pick_seq.add_children([
#         plan_pick,
#         follow_pick,
#         check_pick,
#         get_ball
#     ])
    
#     # Build the Drop Sequence.
#     drop_seq = py_trees.composites.Sequence("DropSequence", memory=True)
#     drop_seq.add_children([
#         plan_drop,
#         follow_drop,
#         drop_ball
#     ])
    
#     # Build the Pick-and-Place Sequence as a parent that first picks then drops.
#     pick_and_place_seq = py_trees.composites.Sequence("PickAndPlaceSequence", memory=True)
#     pick_and_place_seq.add_children([pick_seq, drop_seq])
    
#     # Wrap the entire pick-and-place sequence in a Repeat decorator to execute it 3 times.
#     repeat_pick_and_place = py_trees.decorators.Repeat(
#         child=pick_and_place_seq,
#         num_success=3,
#         name="RepeatPickAndPlace"
#     )
    
#     # Create the root of the tree and add the repeated pick-and-place sequence.
#     root = py_trees.composites.Sequence("RootSequence", memory=True)
#     root.add_child(repeat_pick_and_place)
    
#     # Create and setup the behavior tree.
#     behavior_tree = py_trees.trees.BehaviourTree(root=root)
#     behavior_tree.setup(timeout=15)
    
#     # Optionally, save the tree as an image.
#     rospack = rospkg.RosPack()
#     filepath = rospack.get_path("pick_up_objects_task")
#     py_trees.display.render_dot_tree(root=root, target_directory=filepath)
    
#     # Tick the tree until completion.
#     try:
#         while not rospy.is_shutdown():
#             if behavior_tree.root.status != py_trees.common.Status.SUCCESS:
#                 behavior_tree.tick()
#                 time.sleep(0.5)
#             else:
#                 print("Task complete: all balls have been picked and placed.")
#                 break
#     except KeyboardInterrupt:
#         pass



# #!/usr/bin/env python

# import rospy
# import rospkg
# from geometry_msgs.msg import PoseStamped
# from std_srvs.srv import Trigger, TriggerRequest
# import py_trees
# import time
# from mybehaviors.FollowPath import FollowPath
# from mybehaviors.CheckObject import CheckObject
# from mybehaviors.GetObject import GetObject
# from mybehaviors.LetObject import LetObject
# from mybehaviors.PlanPath import PlanPath
# from pick_up_objects_task.srv import CheckPath,CheckPathResponse
# from mybehaviors.svc_service_node import CheckPathService
# import py_trees.blackboard as bb
# # TODO: Create any other required behavior like those to move the robot to a point,
# # add or check elements in the blackboard, ...

# if __name__ == "__main__":
    
#     py_trees.logging.level = py_trees.logging.Level.DEBUG
#     rospy.init_node("behavior_trees")
#     blackboard = bb.Client(name="blackboard")
#     blackboard.register_key("goals",access=py_trees.common.Access.WRITE)
#     blackboard.set("goals",[[1.6,0.7],[-0.25, 3.5],[2.6, 3.15],[-0.25, 3.5],[0.9, 2.5],[-0.25, 3.5]])
#     # blackboard.register_key("drop_goals")
#     # blackboard.set("drop_goals",[[-0.35, 3.5]])
   
#     # Create pick behaviors
#     plan_pick = PlanPath("PlanPick",blackboard)
#     follow_pick = FollowPath("FollowPick")
#     check_pick = CheckObject("CheckPick")
#     get_ball = GetObject("GetBall")

#     check_path_service = CheckPathService(plan_pick.planner)

#     # Create drop behaviors
#     plan_drop = PlanPath("PlanDrop",blackboard)
#     follow_drop = FollowPath("FollowDrop")
#     drop_ball = LetObject("DropBall")
 
#     # Build the Pick-and-Place Sequence:
#     pick_and_place_seq = py_trees.composites.Sequence("PickAndPlaceSequence", memory=True)
#     pick_and_place_seq.add_children([
#         plan_pick,
#         follow_pick,
#         check_pick,
#         get_ball,
#         plan_drop,
#         follow_drop,
#         drop_ball
#     ])

#     # Wrap the pick_and_place sequence in a Repeat decorator to execute it 3 times
#     repeat_pick_and_place = py_trees.decorators.Repeat(
#         child=pick_and_place_seq,
#         num_success=3,
#         name="RepeatPickAndPlace"
#     ) 


#     # Create the root of the tree and add the repeated pick-and-place sequence
#     root = py_trees.composites.Sequence("RootSequence", memory=True)
#     root.add_child(repeat_pick_and_place)

#     # Create and setup the behavior tree
#     behavior_tree = py_trees.trees.BehaviourTree(root=root)
#     behavior_tree.setup(timeout=15)

#     # Save the tree as an image (optional)
#     rospack = rospkg.RosPack()
#     filepath = rospack.get_path("pick_up_objects_task")
#     py_trees.display.render_dot_tree(root=root, target_directory=filepath)

#     # Tick the tree until completion
#     try:
#         while not rospy.is_shutdown():
#             if behavior_tree.root.status != py_trees.common.Status.SUCCESS:
#                 behavior_tree.tick()
#                 time.sleep(0.5)
#             else:
#                 print("Task complete: all balls have been picked and placed.")
#                 break
#     except KeyboardInterrupt:
#         pass


#     # # Create Behaviors
#     # plan_path=PlanPath("plan_path")
#     # follow_path = FollowPath("follow_path")
#     # check_object = CheckObject("check_object")
#     # get_object = GetObject("get_object")
#     # let_object = LetObject("let_object")
#     # check_path_service = CheckPathService(plan_path.planner)
        
#     # # create tree, define root and add behaviors
#     # root = py_trees.composites.Sequence(name="Sequence", memory=True)
#     # root.add_children([plan_path,
#     #                    follow_path,
#     #                    check_object,
#     #                    get_object])
#     # behavior_tree = py_trees.trees.BehaviourTree(root=root)
#     # # call setup method of all tree behaviors
#     # behavior_tree.setup(timeout=15)

#     # # save tree as image
#     # rospack = rospkg.RosPack()
#     # filepath = rospack.get_path("pick_up_objects_task")
#     # py_trees.display.render_dot_tree(root=root, target_directory=filepath)

#     # # manual path because im lazy but you are not (O__O)
#     # plan_path.waypoints = [[3.0,-0.78],[3.0,0.7],[1.5,0.7]]

#     # # tick the tree
#     # try:
#     #     while not rospy.is_shutdown():
#     #         if behavior_tree.root.status!=py_trees.common.Status.SUCCESS:
#     #             behavior_tree.tick()
#     #             time.sleep(0.5)
#     #         else:
#     #             print("root returned success, tree done")
#     #             break
#     #     print("\n")
#     # except KeyboardInterrupt:
#     #     print("")
#     #     pass