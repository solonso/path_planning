# Pick and Place Behavior Tree

## Group Members
- Muhammad Faran Akram (u1999088)
- Solomon Nwafor Chibuzo (u1999124)

## Installation

Make sure you have ROS Noetic installed, and install the required Python library:
```bash
pip install py_trees
```

## Description

This project implements a behavior tree using the py_trees library for a robotic pick-and-place task.  
The robot visits a set of predefined coordinates, checks for nearby objects, picks them up, and delivers them to a fixed location.  
The task is executed using ROS services integrated into a behavior tree structure.

## Execution Instructions

1. Launch the simulation environment:
```bash
   roslaunch pick_up_objects_task stonefish.launch
```  

2. Launch the object handling and motion control infrastructure:
```bash
 
   roslaunch pick_up_objects_task pick_up_objects_task.launch
```

3. Run the main behavior tree node:

```bash
   rosrun pick_up_objects_task pickup_behaviors_node.py
  ``` 

4. Needs to make the file executable to run step 3:

```bash
   chmod +x src/pickup_behaviors_node.py
```  
5. To run using integrated terminal 

```bash
   python src/pickup_behaviors_node.py
```  

## Behavior Tree Visualization

![Behavior Tree](rootsequence.png)

> Generated using py_trees.display.render_dot_tree()

## Explanation of the Behavior Tree

The behavior tree is organized into modular components using sequence and decorator nodes.

### RootSequence

The root node has a single child:

- RepeatPickAndPlace: A decorator that iterates through all object pickup points.

### RepeatPickAndPlace

This node loops over the three pickup locations:

- [1.6, 0.7] 
- [2.58, 3.15]
- [0.54, 2.36] 

For each location, it runs the PickAndPlaceSequence.

### PickAndPlaceSequence

This sequence coordinates both pickup and delivery behaviors. It has two children:

#### 1. PickSequence

Handles the object retrieval process:

- PlanPick: Plans a path to the current pickup location.  
- FollowPick: Executes the path using the turtlebot controller.  
- CheckPick: Calls the check_object service to detect nearby objects. If found, it stores the object name on the blackboard.  
- GetBall: Picks up the object using the get_object service.

#### 2. DropSeqRetry

A retry decorator that wraps the drop sequence to ensure it completes even if the first attempt fails.

- DropSequence:
  - RepeatPlan: Ensures the robot re-plans if movement fails.  
  - PlanDrop: Sets a fixed drop-off goal at (-0.5, 3.5).  
  - FollowDrop: Moves the robot to the drop location.  
  - DropBall: Releases the object using the let_object service.

### Blackboard

A blackboard is used to store shared data, such as detected object names and goal status, allowing coordination across nodes.

## Video Demonstration

[![Watch the video](https://img.youtube.com/vi/Pc0E4Z2yqnM/0.jpg)](https://youtu.be/Pc0E4Z2yqnM)

This video shows the full task being executed: the robot visits all pickup points, collects objects when found, and deposits them into the goal zone.

## Problems Found

- *Bounding Box Approximation*  
  We defined the robot's shape as a fixed rectangle in pixel space. This did not reflect changes in robot orientation. As a result, neighborhood checks near obstacles became inaccurate.

- *Drop Orientation*  
  The robot failed to drop objects inside the bucket when approaching from the side. We fixed this by adding an orientation correction step before releasing the object.

- *Goals as Obstacles*  
  The RRT path planner marked the goal location as occupied due to its color. We redefined pickup and drop positions to nearby, accessible points without direct collisions.

## Conclusions

This lab showed how to structure a complete pick-and-place task using behavior trees.  
Each behavior node was mapped to a clear ROS service or action, and the logic was organized into reusable sequences.  
The use of decorators like retries improved reliability and reduced failure cases in real-time operation.  
We observed that behavior trees simplify modular task control.
Overall, the system performed the task consistently and responded correctly to edge cases like navigation failure.