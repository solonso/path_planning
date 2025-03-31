#!/usr/bin/env python

import rospy
import rospkg
import py_trees
import time
import py_trees.blackboard as bb
from mybehaviors.FollowPath import FollowPath
from mybehaviors.CheckObject import CheckObject
from mybehaviors.GetObject import GetObject
from mybehaviors.LetObject import LetObject
from mybehaviors.PlanPath import PlanPath
from pick_up_objects_task.srv import CheckPath, CheckPathResponse
from mybehaviors.svc_service_node import CheckPathService

class RetryUntilSuccess(py_trees.decorators.Decorator):
    def __init__(self, child, name="RetryUntilSuccess"):
        super(RetryUntilSuccess, self).__init__(child=child, name=name)

    def update(self):
        child_status = self.decorated.status

        if child_status == py_trees.common.Status.SUCCESS:
            return py_trees.common.Status.SUCCESS
        elif child_status == py_trees.common.Status.FAILURE:
            # If failure, reset the child and retry
            self.decorated.stop(py_trees.common.Status.INVALID)
            return py_trees.common.Status.RUNNING
        else:
            # If running, continue running without stopping/resetting
            return py_trees.common.Status.RUNNING

if __name__ == "__main__":

    py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node("behavior_trees")
    
    # Set up the blackboard with goals.
    blackboard = bb.Client(name="blackboard")
    blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
    blackboard.set("goals",  [[1.6, 0.7], [-0.1, 3.4], [2.58, 3.15],[-0.1, 3.4], [0.54, 2.36], [-0.1, 3.4]])
    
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
    # Optionally, you can still repeat the plan if needed:
    retry_plan = py_trees.decorators.Repeat(name="RepeatPlan",
                                            child=plan_drop, num_success=1)
    drop_seq.add_children([retry_plan, follow_drop, drop_ball])
    
    # Wrap the drop sequence with our custom retry decorator.
    drop_seq_retry = RetryUntilSuccess(child=drop_seq, name="DropSeqRetry")
    
    # Build the Pick Sequence.
    pick_seq = py_trees.composites.Sequence("PickSequence", memory=True)
    pick_seq.add_children([plan_pick, follow_pick, check_pick, get_ball])
    
    # Build the Pick-and-Place Sequence as a parent that first picks then drops.
    pick_and_place_seq = py_trees.composites.Sequence("PickAndPlaceSequence", memory=True)
    pick_and_place_seq.add_children([pick_seq, drop_seq_retry])
    
    # Wrap the entire pick-and-place sequence in a Repeat decorator to execute it 3 times.
    repeat_pick_and_place = py_trees.decorators.Repeat(
        child=pick_and_place_seq,
        num_success=3,
        name="RepeatPickAndPlace",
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
            behavior_tree.tick()
            if behavior_tree.root.status == py_trees.common.Status.SUCCESS or len(blackboard.get("goals"))==0:
                print("Task complete: all balls have been picked and placed.")
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
