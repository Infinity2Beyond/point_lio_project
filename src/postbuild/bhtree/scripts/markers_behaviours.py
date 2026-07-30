from ast import Dict

from geometry_msgs.msg import Quaternion
import py_trees
from py_trees.behaviour import Behaviour
from py_trees.blackboard import Client
from py_trees.common import Status

from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from math import atan2, sqrt
from frontier_interfaces.srv import FrontierGoal
from time import sleep

from rclpy.task import Future
from marker_interfaces.msg import MarkerArray, Marker
from typing import Any, Dict
from tf_transformations import euler_from_quaternion, quaternion_from_euler


class ProcessVisitedMarkers(Behaviour):
    def __init__(self, name: str):
        super().__init__(name)
        self.bb = self.attach_blackboard_client(name="ProcessVisitedMarkers")
        self.bb.register_key('/detected_markers', access=py_trees.common.Access.READ)
        self.bb.register_key('/visited_markers', access=py_trees.common.Access.WRITE)


    def update(self) -> Status:
        detected_markers: MarkerArray = self.bb.get('/detected_markers')
        visited_markers: Dict[int, bool] = self.bb.get('/visited_markers')
        for marker in detected_markers.markers:
            if marker.id not in visited_markers:
                visited_markers[marker.id] = False
        self.bb.set('/visited_markers', visited_markers)
        return Status.SUCCESS

class NoUnvisitedMarkersCondition(Behaviour):

    def __init__(self, name: str):
        super().__init__(name)
        self.bb = self.attach_blackboard_client(name="NoUnvisitedMarkersCondition")
        self.bb.register_key('/visited_markers', access=py_trees.common.Access.READ)


    def update(self) -> Status:
        visited_markers: Dict[int, bool] = self.bb.get('/visited_markers')
        if all(visited_markers.values()):
            return Status.SUCCESS
        return Status.FAILURE
    
class PseudoVisitMarker(Behaviour):

    def __init__(self, name: str):
        super().__init__(name)
        self.bb = self.attach_blackboard_client(name="NoUnvisitedMarkersCondition")
        self.bb.register_key('/detected_markers', access=py_trees.common.Access.READ)
        self.bb.register_key('/visited_markers', access=py_trees.common.Access.WRITE)


    def update(self) -> Status:
        visited_markers: Dict[int, bool] = self.bb.get('/visited_markers')
        for marker_id, visited in visited_markers.items():
            if not visited:
                # Simulate visiting the marker
                visited_markers[marker_id] = True
                self.bb.set('/visited_markers', visited_markers)
                return Status.SUCCESS
        return Status.FAILURE
    
class GetPoseToVisitMarker(Behaviour):

    def __init__(self, name: str):
        super().__init__(name)
        self.bb: Client = self.attach_blackboard_client(name="GetPoseToVisitMarker")
        self.bb.register_key('/detected_markers', access=py_trees.common.Access.READ)
        self.bb.register_key('/visited_markers', access=py_trees.common.Access.READ)
        self.bb.register_key('/go_to_pose/goal', access=py_trees.common.Access.WRITE)
        self.bb.register_key('/current_visiting_marker', access=py_trees.common.Access.WRITE)

    def update(self) -> Status:
        detected_markers: MarkerArray = self.bb.get('/detected_markers')
        visited_markers: Dict[int, bool] = self.bb.get('/visited_markers')

        for marker in detected_markers.markers:
            if marker.id not in visited_markers:
                visited_markers[marker.id] = False

        if all(visited_markers.values()): # All markers visited
            return Status.FAILURE

        # Get the first unvisited marker's pose
        marker: Marker = None # type: ignore
        for m in detected_markers.markers:
            if not visited_markers[m.id]:
                marker = m
                break

        if marker is None:
            return Status.FAILURE

        self.logger.info(f"Visiting marker: {marker.id} at position  ({marker.position.x}, {marker.position.y})")

        goal_pose: PoseStamped = PoseStamped()
        goal_pose.header.frame_id = marker.header.frame_id
        goal_pose.header.stamp = marker.header.stamp

        # position
        scale = 0.4
        goal_pose.pose.position.x = marker.position.x + scale * marker.normal.x
        goal_pose.pose.position.y = marker.position.y + scale * marker.normal.y
        goal_pose.pose.position.z = marker.position.z + scale * marker.normal.z

        # orientation
        # compress the normal vector to xy plane and inverse it (so robot face it)
        normal_x = -marker.normal.x
        normal_y = -marker.normal.y
        # compute the angle between the normal vector and the x-axis
        angle: float = atan2(normal_y, normal_x)

        # create a quaternion from the euler angles
        quat: tuple[Any, Any, Any, Any] = quaternion_from_euler(0, 0, angle)
        quat_msg = Quaternion()
        quat_msg.x, quat_msg.y, quat_msg.z, quat_msg.w = quat
        goal_pose.pose.orientation = quat_msg

        self.bb.set('/go_to_pose/goal', goal_pose)
        self.bb.set('/current_visiting_marker', marker.id)

        return Status.SUCCESS
    

class SetMarkerVisited(Behaviour):

    def __init__(self, name: str):
        super().__init__(name)
        self.bb: Client = self.attach_blackboard_client(name="SetMarkerVisited")
        self.bb.register_key('/visited_markers', access=py_trees.common.Access.WRITE)
        self.bb.register_key('/current_visiting_marker', access=py_trees.common.Access.READ)

    def update(self) -> Status:
        visited_markers: Dict[int, bool] = self.bb.get('/visited_markers')
        current_marker_id: int = self.bb.get('/current_visiting_marker')

        if current_marker_id in visited_markers:
            visited_markers[current_marker_id] = True
            self.bb.set('/visited_markers', visited_markers)
            return Status.SUCCESS

        return Status.FAILURE
