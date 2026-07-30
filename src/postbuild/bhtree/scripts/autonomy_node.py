#!/usr/bin/env python3

import os
from typing import Dict
import yaml
import random
from py_trees.composites import Parallel, Selector, Sequence
from py_trees_ros.trees import BehaviourTree
import rclpy
from rclpy.node import Node
import time
import py_trees
from py_trees.common import OneShotPolicy
from ament_index_python.packages import get_package_share_directory
from go_to_pose import GoToPose
from find_frontier_goal import FindFrontier
from random_location import RandomLocation
from py_trees import logging as log_tree
from geometry_msgs.msg import PoseStamped
import py_trees_ros
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Bool
import operator
import functools
from py_trees_ros import publishers, action_clients
import copy
from set_param_action import ControllerParamSetter, EnableLocalExplorer, DisableLocalExplorer
from marker_interfaces.msg import MarkerArray
from markers_behaviours import NoUnvisitedMarkersCondition, GetPoseToVisitMarker, ProcessVisitedMarkers, SetMarkerVisited


class AutonomyBehavior(Node):

    def __init__(self, period=0.5):
        super().__init__('autonomy_node')
        
        self.tree: BehaviourTree = self.create_tree()
        self.bb = py_trees.blackboard.Blackboard()
        self.bb.set('/go_to_pose/goal', PoseStamped())
        self.bb.set('/map_exploration/done', False)
        self.bb.set('/local_exploration/enabled', True)
        visited_markers: Dict[int, bool] = {}
        self.bb.set('/visited_markers', visited_markers)
        self.bb.set('/detected_markers', MarkerArray())

        self.tree.tick_tock(period_ms=period * 1000.0)

        self.get_logger().info('Autonomy behavior initialized')

    def create_tree(self) -> BehaviourTree:




        # Movement branch

        map_exploration_sequence = create_map_exploration_tree()


        def have_no_unvisited_markers(blackboard: py_trees.blackboard.Blackboard) -> bool:
            status = False
            visited_markers = blackboard.get('/visited_markers')
            if visited_markers is not None:
                if all(visited_markers.values()):
                    status = True
            return status

        # Kill map exploration whenever there is new unvisited marker
        map_exploration_guard = py_trees.decorators.EternalGuard(
            name="Map Exploration Guard",
            condition=have_no_unvisited_markers,
            blackboard_keys={"/visited_markers"},
            child=map_exploration_sequence
        )

        data_collector_parallel = create_data_collector_subtree()
        new_marker_interruption = create_new_marker_interruption_subtree()

        # Merge branches
        main_tasks = py_trees.composites.Sequence(name="Main Task Sequence", memory=True)
        main_tasks.add_children([new_marker_interruption, map_exploration_guard])

        parallel = py_trees.composites.Parallel(name="Update BB and Go To Pose",
                                                policy=py_trees.common.ParallelPolicy.SuccessOnOne()) # type: ignore
        parallel.add_children([data_collector_parallel, main_tasks])

        failure_handler = py_trees.decorators.FailureIsRunning(
            name="Failure handler",
            child=parallel
        )

        loop = py_trees.decorators.SuccessIsRunning(
            name="Loop",
            child=failure_handler
        )

        # Create tree
        tree = py_trees_ros.trees.BehaviourTree(loop)
        tree.setup(timeout=15.0, node=self)        
        snapshot_visitor = py_trees.visitors.SnapshotVisitor()
        # tree.add_post_tick_handler(
        #     functools.partial(
        #         AutonomyBehavior.post_tick_handler,
        #         snapshot_visitor, # type: ignore
        #     )
        # )

        return tree
        
    def execute(self, period=1.0):
        print('Executing autonomy behavior')
        print('Autonomy behavior finished')

    def post_tick_handler(snapshot_visitor, behaviour_tree): # type: ignore
        print(
            py_trees.display.unicode_tree(
                behaviour_tree.root,
                visited=snapshot_visitor.visited, # type: ignore
                previously_visited=snapshot_visitor.visited # type: ignore
            )
        )

def create_get_pose_subtree() -> Selector:
    find_frontier_action: FindFrontier = FindFrontier("Get Frontier Goal Action")
    find_frontier = py_trees.decorators.Retry(
        name="Retry Get Frontier Goal",
        child=find_frontier_action,
        num_failures=1
    )
    get_random_pose_action: RandomLocation = RandomLocation("Get Random Location Action")
    get_pose = py_trees.composites.Selector(name="Get Pose Selector", memory=True)
    get_pose.add_children([find_frontier, get_random_pose_action])
    # get_pose.add_children([get_random_pose_action, find_frontier])

    return get_pose

def create_local_explore_while_getting_pose_subtree():
    enable_local_exploration = EnableLocalExplorer("Enable Local Exploration")
    disable_local_exploration = DisableLocalExplorer("Disable Local Exploration")

    success_is_running = py_trees.decorators.SuccessIsRunning(
        name="Success Is Running",
        child=enable_local_exploration
    )

    get_pose = create_get_pose_subtree()
    wait = py_trees.timers.Timer(
        name="Wait",
        duration=0.0,
    )
    get_pose_delay = py_trees.composites.Parallel(name="Get Pose Delay", policy=py_trees.common.ParallelPolicy.SuccessOnAll())
    get_pose_delay.add_children([wait, get_pose])

    parallel = py_trees.composites.Parallel(name="Local Exploration Parallel", policy=py_trees.common.ParallelPolicy.SuccessOnOne())
    parallel.add_children([success_is_running, get_pose_delay])
    # parallel.add_children([get_pose_delay])

    sequence = py_trees.composites.Sequence(name="Local Exploration Sequence", memory=True)
    sequence.add_children([parallel, disable_local_exploration])
    # sequence.add_children([parallel])

    return sequence

def create_map_exploration_tree() -> Sequence:
    # Create the map exploration behavior tree

    # get_pose = create_get_pose_subtree()
    local_explore_while_getting_pose = create_local_explore_while_getting_pose_subtree()

    go_to_pose: GoToPose = GoToPose("Go To Pose Action")


    disable_controller_goal_tolerance: ControllerParamSetter = ControllerParamSetter("Disable Controller Goal Tolerance", yaw_goal_tolerance=3.0, xy_goal_tolerance=0.2)
    enable_controller_goal_tolerance: ControllerParamSetter = ControllerParamSetter("Enable Controller Goal Tolerance", yaw_goal_tolerance=0.1, xy_goal_tolerance=0.15)

    map_exploration_sequence = py_trees.composites.Sequence(name="Map Exploration Sequence", memory=True)
    map_exploration_sequence.add_children([local_explore_while_getting_pose, disable_controller_goal_tolerance, go_to_pose, enable_controller_goal_tolerance])
    return map_exploration_sequence

def create_data_collector_subtree() -> Parallel:
    markers_array_2_bb = py_trees_ros.subscribers.ToBlackboard(
                            name="Markers2BB",
                            topic_name="/tracked_markers",
                            topic_type=MarkerArray,
                            qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
                            blackboard_variables = {'detected_markers': None}
                        )
    process_visited_markers = ProcessVisitedMarkers(name="Process Visited Markers")


    data_collector = py_trees.decorators.SuccessIsRunning(
        name="ToBB",
        child=markers_array_2_bb
    )

    data_processor = py_trees.decorators.SuccessIsRunning(
        name="Data Processor",
        child=process_visited_markers
    )

    data_collector_parallel = py_trees.composites.Parallel(
        name="Data Collector Parallel",
        policy=py_trees.common.ParallelPolicy.SuccessOnOne()
    )
    data_collector_parallel.add_children([data_collector, data_processor])

    return data_collector_parallel


def create_new_marker_interruption_subtree() -> Selector:

    no_new_unvisited_markers = NoUnvisitedMarkersCondition(name="No Unvisited Markers?")
    get_pose_to_visit_marker = GetPoseToVisitMarker(name="Get Pose To Visit Marker")
    go_to_marker: GoToPose = GoToPose(name="Go to Marker")
    set_marker_visited = SetMarkerVisited(name="Set Marker Visited")
    disable_local_exploration = DisableLocalExplorer("Disable Local Exploration")

    wait = py_trees.timers.Timer(
        name="Wait",
        duration=3.0,
    )
    enable_controller_goal_tolerance: ControllerParamSetter = ControllerParamSetter("Enable Controller Goal Tolerance", yaw_goal_tolerance=0.01, xy_goal_tolerance=0.01)
    visit_marker = py_trees.composites.Sequence(name="Visit Marker Sequence", memory=True)
    visit_marker.add_children([get_pose_to_visit_marker, enable_controller_goal_tolerance, disable_local_exploration, go_to_marker, wait, set_marker_visited])


    new_marker_interruption = py_trees.composites.Selector(name="New Marker Interruption", memory=True)
    new_marker_interruption.add_children([no_new_unvisited_markers, visit_marker])

    return new_marker_interruption

def main(args=None):
    log_tree.level = log_tree.Level.INFO


    rclpy.init(args=args)
    autonomy_behavior = AutonomyBehavior()
    # py_trees.display.render_dot_tree(autonomy_behavior.tree.root)

    executor = MultiThreadedExecutor()
    executor.add_node(autonomy_behavior)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        autonomy_behavior.destroy_node()
    
    
if __name__ == '__main__':
    # log_tree.level = py_trees.logging.Level.DEBUG   
    main()
