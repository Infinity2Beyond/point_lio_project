from typing import Literal
import py_trees
from py_trees.behaviour import Behaviour
from py_trees.common import Status

from geometry_msgs.msg import PoseStamped
from robot_navigator import BasicNavigator
from rclpy.node import Node
from nav2_msgs.msg import Costmap
import random
import numpy as np


class RandomLocation(Behaviour):
    """_description
    This class is a behaviour that generates a random location for the robot to navigate to.
    

    Args:
        Behaviour (_type_): _description_
    """
    def __init__(self, name):
        super(RandomLocation, self).__init__(name=name)
        self.bb = self.attach_blackboard_client(name="RandomLocation")
        self.bb.register_key(key='/go_to_pose/goal', access=py_trees.common.Access.WRITE)
        
    def setup(self, node: Node, **kwargs): # type: ignore
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.node = node
        self.navigator = BasicNavigator()
        self.call_count = 0
        
    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)

        self.logger.info('[%s] Generating a random goal' % self.__class__.__name__)

        status, goal_pose= self.get_random_goal()
        if not status:
            self.logger.error('[%s] Failed to get random goal' % self.__class__.__name__)
            return Status.FAILURE

        self.bb.set('/go_to_pose/goal', goal_pose)

        self.logger.info('[%s] Got random goal: x: %f, y: %f' % (self.__class__.__name__, goal_pose.pose.position.x, goal_pose.pose.position.y))

        return Status.SUCCESS

    def get_random_goal(self) -> tuple[bool, PoseStamped]:
        self.call_count += 1
        status = True
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()

        if not self.navigator.get_costmap_global_srv.wait_for_service(timeout_sec=1.0):
            self.logger.error('[%s] Global costmap is not available' % self.__class__.__name__)
            status = False
            return status, PoseStamped()

        global_costmap : Costmap = self.navigator.getGlobalCostmap()

        if global_costmap is None:
            self.logger.error('[%s] Failed to get global costmap' % self.__class__.__name__)
            status = False
            return status, PoseStamped()

        # Get the size of the map
        map_width: int = global_costmap.metadata.size_x
        map_height: int = global_costmap.metadata.size_y

        # Get the resolution of the map
        resolution: float = global_costmap.metadata.resolution

        # Get the origin of the map
        origin_x: float = global_costmap.metadata.origin.position.x
        origin_y: float = global_costmap.metadata.origin.position.y

        # create corners as a NumPy array (rows = points, cols = [x, y])
        top_left = np.array([origin_x + (map_width - 1) * resolution, origin_y + (map_height - 1) * resolution])
        top_right = np.array([origin_x + (map_width - 1) * resolution, origin_y])
        bottom_left = np.array([origin_x, origin_y + (map_height - 1) * resolution])
        bottom_right = np.array([origin_x, origin_y])
        center = np.array([origin_x + (map_width - 1) * resolution / 2, origin_y + (map_height - 1) * resolution / 2])
        top_mid = (top_left + top_right) / 2
        bottom_mid = (bottom_left + bottom_right) / 2
        left_mid = (top_left + bottom_left) / 2
        right_mid = (top_right + bottom_right) / 2

        # create a 10x10 grid of points using grid mesh
        resolution = 3
        x = np.linspace(bottom_right[0], top_left[0], resolution)
        y = np.linspace(bottom_right[1], top_left[1], resolution)
        grid_points = np.array(np.meshgrid(x, y)).T.reshape(-1, 2)

        # sort grid points so that they are ordered from left to right, top to bottom
        grid_points = grid_points[np.argsort(grid_points[:, 1])]
        grid_points = grid_points[np.argsort(grid_points[:, 0])]

        corners_np = np.array([
            top_left,
            top_right,
            bottom_left,
            bottom_right,
            center
        ])

        np.random.shuffle(corners_np)

        num = 5

        if self.call_count < num:
            goal = bottom_left
        elif self.call_count < num*2:
            goal = top_left
        elif self.call_count < num*3:
            goal = center
        elif self.call_count < num*4:
            goal = top_right
        elif self.call_count < num*5:
            goal = bottom_right
        else:
            goal = grid_points[self.call_count % grid_points.shape[0]]

        goal_pose.pose.position.x = goal[0]
        goal_pose.pose.position.y = goal[1]
        goal_pose.pose.position.z = 0.0

        # else: 
        #     # Generate a random goal
        #     goal_x = origin_x + (map_width - 1) * resolution * random.random()
        #     goal_y = origin_y + (map_height - 1) * resolution * random.random()
            
        #     goal_pose.pose.position.x = goal_x
        #     goal_pose.pose.position.y = goal_y
        #     goal_pose.pose.position.z = 0.0
        
        return True, goal_pose
