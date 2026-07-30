import py_trees
import transforms3d

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from py_trees.behaviour import Behaviour
from py_trees.common import Status

from geometry_msgs.msg import PoseStamped
import rclpy.duration
from turtlebot_autonomy.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.duration import Duration
from time import sleep
from rclpy.node import Node
import threading
from math import sqrt
from frontier_interfaces.srv import FrontierGoal
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from rclpy.executors import MultiThreadedExecutor
from threading import Thread
from nav2_msgs.msg import Costmap
import random
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose2D
from math import cos, sin, atan2

from visualization_msgs.msg import Marker
from std_msgs.msg import Header, ColorRGBA
from geometry_msgs.msg import Vector3
from geometry_msgs.msg import Twist
from geometry_msgs.msg import Pose
from pose_getter_interfaces.srv import GetPose
from nav_msgs.msg import Path
import numpy as np

import asyncio
from pprint import pprint

class GoToPose(Behaviour):
    def __init__(self, name):
        super(GoToPose, self).__init__(name=name)
        self.bb = self.attach_blackboard_client(name="GoToPose", namespace='go_to_pose')
        self.bb.register_key(key='goal', access=py_trees.common.Access.READ)
    
    def setup(self, node: Node, **kwargs):
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.navigator = BasicNavigator(namespace='tb2_0')
        self.node = node
    
    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        
        # Clear the navigate thread
        self.navigate_thread = None
        
        # Initialize the navigator
        # self.navigator.cancelTask() # Cancel any existing task
        
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)
        
        # Check if the navigate thead is running
        if self.navigate_thread is not None and self.navigate_thread.is_alive():
            # Print the estimated time of arrival
            feedback = self.navigator.getFeedback()
            if feedback is not None:
                self.logger.info(
                        'Estimated time of arrival: '
                        + '{0:.0f}'.format(
                            Duration.from_msg(feedback.estimated_time_remaining).nanoseconds
                            / 1e9
                        )
                        + ' seconds.'
                    )
                
                # Check if the navigation time is too long
                if Duration.from_msg(feedback.navigation_time) > Duration(seconds=5.0):
                    self.navigator.cancelTask()
                
            return Status.RUNNING
        
        # Check if the navigate thead is finished
        if self.navigate_thread is not None and not self.navigate_thread.is_alive():
            result = self.navigator.getResult()
            if result is not None:
                if result == TaskResult.SUCCEEDED:
                    self.logger.debug('Navigation succeeded')
                    return Status.SUCCESS
                else:
                    self.logger.debug('Navigation failed')
                    return Status.FAILURE
            
        # Get the goal from the blackboard
        try:
            goal = self.bb.get('goal')
            if goal is None:
                self.logger.error('No goal set')
                return Status.FAILURE
        except:
            self.logger.error('No goal set')
            return Status.FAILURE
        
        goal_pose = goal
        
        if goal_pose.header.frame_id != 'map':
            goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()
            goal_pose.header.frame_id = 'map'
        
        
        self.navigate_thread = threading.Thread(target=self.go_to_pose, args=(goal_pose,))
        
        self.navigate_thread.start()
        
        return Status.RUNNING
        
        
    def go_to_pose(self, goal_pose: PoseStamped):
        self.logger.debug('Navigating to pose')
        # Go to the goal pose
        self.navigator.goToPose(goal_pose)
        self.logger.debug('Navigation started')
        # Wait for the task to complete
        while not self.navigator.isTaskComplete():
            # Do something with the feedback
            pass
            sleep(0.1)
                
        return
                    
    
    def terminate(self, new_status: Status) -> None:
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
        
        if new_status == Status.INVALID:
            # Cancel the navigation task if it's running
            self.logger.debug('Cancelling navigation task')
            if self.navigate_thread is not None and self.navigate_thread.is_alive():
                self.navigator.cancelTask()
                self.navigate_thread.join()
        
        
class GetExploreGoal(Behaviour):
    def __init__(self, name, node: Node):
        super(GetExploreGoal, self).__init__(name=name)
        self.bb = self.attach_blackboard_client(name="GetExploreGoal")
        self.bb.register_key(key='/go_to_pose/goal', access=py_trees.common.Access.WRITE)
        self.node = node
        
    def setup(self, node: Node, **kwargs):
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        
        self.req = FrontierGoal.Request()
        self.navigator = BasicNavigator(namespace='tb2_0')
        
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        
        
        self.logger.debug("%s.setup() finished" % self.__class__.__name__)

    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        
        self.client = self.node.create_client(FrontierGoal, 'frontier_pose')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('service not available, waiting again...')
        
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)
        
        # Get the goal
        result = self.get_reachable_goal()
        
        # Check if get_reachable_goal() returned a goal
        goal_pose = result.goal_pose
        success = result.success
        
        if success:
            if goal_pose is not None:
                self.logger.info('New goal received')
                self.bb.set('/go_to_pose/goal', goal_pose)    
            return Status.SUCCESS
        else:
            return Status.FAILURE
        
    
    def terminate(self, new_status: Status) -> None:
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
        
    def get_current_pose(self) -> PoseStamped:
        try:
            t = self.tf_buffer.lookup_transform(
                "map",
                "tb2_0/base_footprint",
                rclpy.time.Time())
        except TransformException as ex:
            self.node.get_logger().info(
                f'Could not transform map to tb2_0/base_footprint: {ex}')
            self.node.get_logger().warn('Current pose unavailable.')
            return None
            
        p = PoseStamped()
        p.pose.position.x = t.transform.translation.x
        p.pose.position.y = t.transform.translation.y
        p.pose.orientation = t.transform.rotation
        p.header.stamp = self.navigator.get_clock().now().to_msg()
        p.header.frame_id = 'map'
        return p
        

    def send_request(self, rank: int) -> FrontierGoal.Response:
        request = FrontierGoal.Request()
        request.goal_rank = rank
        
        self.node.get_logger().info('Sending request')
    
        future = self.client.call_async(request)
        
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if future.done():
                break
        
        try:
            response = future.result()
        except Exception as e:
            self.node.get_logger().error(f'Service call failed: {e}')
            return None
        
        return response
        
    def future_callback(self, future):
        try:
            self.response : FrontierGoal.Response = future.result()
        except Exception as e:
            self.node.get_logger().error(f'Service call failed: {e}')
        else:
            self.node.get_logger().info(f'Goal received: {self.response.goal_pose}')
    

    def get_reachable_goal(self) -> FrontierGoal.Response:
        rank = 0
        reachable = False
        while not reachable:
            
            # Send request
            result = self.send_request(rank)
            
            goal = result.goal_pose
            if (result.goal_pose is None) and (result.success == True) :
                self.logger.info('No more frontiers')
                return result
            if (result.success == False):
                self.logger.error('Failed to get goal')
                return result

            self.goal_pose = goal
            self.goal_pose.header.frame_id = 'map'
            self.goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()

            
            initial_pose = self.get_current_pose()
            if initial_pose is None:
                # Return goal is current pose is unavailble
                return goal
            
            # # Check if distance to goal is too short
            goal_x = self.goal_pose.pose.position.x
            goal_y = self.goal_pose.pose.position.y
            robot_x = initial_pose.pose.position.x
            robot_y = initial_pose.pose.position.y
            
            distance = sqrt((goal_x - robot_x)**2 + (goal_y - robot_y)**2)
            
            if distance < 0.5:
                # self.get_logger().warn('Goal is too closed. Calculating new goal...')
                # Tính vector hướng từ robot đến mục tiêu cũ
                direction_x = goal_x - robot_x
                direction_y = goal_y - robot_y

                # Tính độ dài của vector hướng
                direction_length = sqrt(direction_x**2 + direction_y**2)

                # Chuẩn hóa vector hướng để có độ dài bằng 1
                unit_direction_x = direction_x / direction_length
                unit_direction_y = direction_y / direction_length

                # Tính tọa độ mục tiêu mới
                new_goal_x = robot_x + unit_direction_x*0.5
                new_goal_y = robot_y + unit_direction_y*0.5
                
                # Update new goal
                self.goal_pose.pose.position.x = new_goal_x
                self.goal_pose.pose.position.y = new_goal_y
                
                
                
            # sanity check a valid path exists
            path = self.navigator.getPath(initial_pose, self.goal_pose)

            # If top 4 frontiers are not reachable, abort
            if path is not None:
                return result
            elif rank > 3:
                # Out of frontiers
                result.success = True
                result.goal_pose = None
                return result
            rank += 1
        
        
class FindFrontier(Behaviour):
    def __init__(self, name):
        super(FindFrontier, self).__init__(name=name)
        self.bb = self.attach_blackboard_client(name="FindFrontier")
        self.bb.register_key(key='/go_to_pose/goal', access=py_trees.common.Access.WRITE)
        
    def setup(self, node: Node, **kwargs):
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.node = node
        self.client = self.node.create_client(FrontierGoal, 'frontier_pose')
        self.last_goal = None
        self.rank = 0
        
    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        self.future = None
            
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)
        
        if self.future is not None and self.future.done():
            result = self.future.result()
            if result.success == False:
                self.node.get_logger().error('Failed to get goal')
                return Status.FAILURE
            goal_pose: PoseStamped = self.future.result().goal_pose
            
            # Check if goal_pose is None, if true, return FAILURE
            if goal_pose is None:
                self.node.get_logger().info('No more frontiers')
                return Status.FAILURE
            
            # Check if the goal is the same as the last goal, increase rank if true
            if self.last_goal is not None and sqrt((goal_pose.pose.position.x - self.last_goal.pose.position.x)**2 + (goal_pose.pose.position.y - self.last_goal.pose.position.y)**2) < 0.1:
                self.rank += 1
                self.node.get_logger().error('Goal too closed')
                return Status.FAILURE
            else:
                self.rank = 0
            
            # Check if it outside the map (x < 0)
            if goal_pose.pose.position.x < 0:
                self.rank += 1
                self.node.get_logger().error('Goal outside map. Retrying')
                return Status.FAILURE
                
            self.last_goal = goal_pose
            self.bb.set('/go_to_pose/goal', goal_pose)
            
            return Status.SUCCESS
        
        if self.future is not None and not self.future.done():
            return Status.RUNNING
        
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.logger.info('service not available, waiting again...')
            
            
        request = FrontierGoal.Request()
        request.goal_rank = self.rank
        
        self.node.get_logger().info('Sending request')
    
        self.future = self.client.call_async(request)
        self.future.add_done_callback(self.future_callback)
        
        return Status.RUNNING    
    
    def future_callback(self, future):
        try:
            self.response : FrontierGoal.Response = future.result()
        except Exception as e:
            self.node.get_logger().error(f'Service call failed: {e}')
        else:
            # self.node.get_logger().info(f'Goal received: {self.response.goal_pose}')
            pass
        
        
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
        
    def setup(self, node: Node, **kwargs):
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.node = node
        self.navigator = BasicNavigator(namespace='tb2_0')
        self.call_count = 0
        
    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)
        
        goal_pose = self.get_random_goal()
        self.bb.set('/go_to_pose/goal', goal_pose)
        
        return Status.SUCCESS
    
    def get_random_goal(self) -> PoseStamped:
        self.call_count += 1
        
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()
        
        global_costmap : Costmap = self.navigator.getGlobalCostmap()
        
        # Get the size of the map
        map_width = global_costmap.metadata.size_x
        map_height = global_costmap.metadata.size_y
        
        # Get the resolution of the map
        resolution = global_costmap.metadata.resolution
        
        # Get the origin of the map
        origin_x = global_costmap.metadata.origin.position.x
        origin_y = global_costmap.metadata.origin.position.y
        
        # For the first 5 calls, return the goal at the center of the map and 4 corners. For the rest, return a random goal
        
        if self.call_count <= 5:
            
            if self.call_count == 1:
                goal_x = origin_x + (map_width - 1) * resolution / 2
                goal_y = origin_y + (map_height - 1) * resolution / 2
            elif self.call_count == 2:
                goal_x = origin_x
                goal_y = origin_y
            elif self.call_count == 3:
                goal_x = origin_x
                goal_y = origin_y + (map_height - 1) * resolution
            elif self.call_count == 4:
                goal_x = origin_x + (map_width - 1) * resolution
                goal_y = origin_y
            elif self.call_count == 5:
                goal_x = origin_x + (map_width - 1) * resolution
                goal_y = origin_y + (map_height - 1) * resolution
                
            goal_pose.pose.position.x = goal_x
            goal_pose.pose.position.y = goal_y
            goal_pose.pose.position.z = 0.0
            
            return goal_pose
        
        # Generate a random goal
        goal_x = origin_x + (map_width - 1) * resolution * random.random()
        goal_y = origin_y + (map_height - 1) * resolution * random.random()
        
        goal_pose.pose.position.x = goal_x
        goal_pose.pose.position.y = goal_y
        goal_pose.pose.position.z = 0.0
        
        return goal_pose
        

class RepositionRobots(Behaviour):
    """_description
    This class is a behaviour that repositions the robots so as to ease the marker detection process.

    Args:
        Behaviour (_type_): _description_
    """
    
    def __init__(self, name, desired_distance):
        super(RepositionRobots, self).__init__(name=name)
        self.desired_distance = desired_distance
    
    def setup(self, node: Node, **kwargs):
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.node = node
        self.first_navigator = BasicNavigator(namespace='tb2_0')
        
        
        self.pose_odom_sub = self.node.create_subscription(Odometry, '/cup_detection/odom', self.pose_odom_callback, 10)
        self.pose_odom = Odometry()
        
        self.base_frame = 'tb2_0/base_footprint'
        self.map_frame = 'map'
        
        # Get location of the first robot on the map using TF
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        
        # cmd_vel publisher
        self.second_cmd_vel_publisher = self.node.create_publisher(Twist, '/tb2_1/cmd_vel', 10)
        
        # Marker publisher
        self.marker_header = Header()
        self.marker_header.frame_id = ''
        self.riz_marker_msg = Marker(header=self.marker_header,
                                     ns="",
                                     id=0,
                                     # set shape: ARROW, CUBE, SPHERE, CYLINDER
                                     type=Marker.CYLINDER,
                                     action=Marker.ADD,
                                     scale=Vector3(x=0.1*2, y=0.1*2, z=0.5),
                                     color=ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.))
        self.rviz_marker_publisher_ = self.node.create_publisher(
            Marker, '/new_pose', 10)
        
        
    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        
        # Create an asyncio event loop
        self.loop = asyncio.new_event_loop()
        self.loop_thread = threading.Thread(target=self.loop.run_forever)
        self.loop_thread.start()
        
        # Schedule the coroutine on the event loop
        self.future = asyncio.run_coroutine_threadsafe(
            self.tf_buffer.lookup_transform_async(
                target_frame=self.map_frame, 
                source_frame=self.base_frame, 
                time=rclpy.time.Time()
            ),
            self.loop
        )
        # Navigation thread
        self.thread = None
        
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)
        
        if self.thread is not None and self.thread.is_alive():
            self.on_running()
            return Status.RUNNING
        
        if self.thread is not None and not self.thread.is_alive():
            self.on_success()
            return Status.SUCCESS
        
        
        if self.future is not None and not self.future.done():
            return Status.RUNNING
        
        if self.future is not None and self.future.done():
            try:
                self.first_robot_transform = self.future.result()
            except Exception as e:
                self.logger.error(f'Failed to get transform: {e}')
                return Status.FAILURE
            
        # Start the navigation thread
        if self.first_robot_transform is not None and self.pose_odom != Odometry():
            self.thread = threading.Thread(target=self.reposition_robots)
            self.thread.start()
            return Status.RUNNING
        
        return Status.FAILURE
    
    def on_running(self):
        first_feedback = self.first_navigator.getFeedback()
        
        # Print the estimated time of arrival
        # try:
        #     if first_feedback is not None:
        #         self.logger.info(
        #             'Estimated time of arrival: '
        #             + '{0:.0f}'.format(
        #                 Duration.from_msg(first_feedback.estimated_time_remaining).nanoseconds
        #                 / 1e9
        #             )
        #             + ' seconds.'
        #         )
        # except:
        #     pass
        # self.logger.debug('Repositioning robots...')
        
        return
    
    def on_success(self):
        self.logger.debug('Repositioning robots finished')
        return
    
    def terminate(self, new_status: Status) -> None:
        # cleanup things like shutting down threads
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
        
        if new_status == Status.INVALID:
        
            # Stop the second robot
            self.second_cmd_vel_publisher.publish(Twist())

            # Cancel the navigation task
            self.first_navigator.cancelTask()
            
            # asyncio cleanup 
            self.loop.call_soon_threadsafe(self.loop.stop)
        
        return super().terminate(new_status)
        
    
    def pose_odom_callback(self, msg: Odometry):
        # This callback function is called when the cup is detected
        self.pose_odom = msg
        
    def get_new_pose(self, desired_distance) -> PoseStamped:
        """_description
        This function calculates the new pose for the first robot so as to make the distance between the two robots n meters
        """
        
        # Get the current pose of the first robot
        first_robot_location = Pose2D()
        first_robot_location.x = self.first_robot_transform.transform.translation.x
        first_robot_location.y = self.first_robot_transform.transform.translation.y
        first_robot_location.theta = transforms3d.euler.quat2euler([
            self.first_robot_transform.transform.rotation.x,
            self.first_robot_transform.transform.rotation.y,
            self.first_robot_transform.transform.rotation.z,
            self.first_robot_transform.transform.rotation.w
        ])[0]
        
        # Suppose the base_scan of the first robot have the same orientation as the base_footprint
        # Calculate the position of the second robot using the Odom message assosiacted with the map frame
        
        # self.pose_odom is the pose of the second robot in the first robot's frame
        # We want to transform it to the map frame using the first robot's pose
        # second_robot_pose = Pose2D()
        # second_robot_pose.x = self.pose_odom.pose.pose.position.x * cos(first_robot_location.theta) - self.pose_odom.pose.pose.position.y * sin(first_robot_location.theta) + first_robot_location.x
        # second_robot_pose.y = self.pose_odom.pose.pose.position.x * sin(first_robot_location.theta) + self.pose_odom.pose.pose.position.y * cos(first_robot_location.theta) + first_robot_location.y
        
        # Because base_scan have oposite orientation as base_footprint
        
        first_robot_location.theta = first_robot_location.theta + np.pi
        
        second_robot_pose = Pose2D()
        second_robot_pose.x = self.pose_odom.pose.pose.position.x * cos(first_robot_location.theta) - self.pose_odom.pose.pose.position.y * sin(first_robot_location.theta) + first_robot_location.x
        second_robot_pose.y = self.pose_odom.pose.pose.position.x * sin(first_robot_location.theta) + self.pose_odom.pose.pose.position.y * cos(first_robot_location.theta) + first_robot_location.y
        
        # Calculate the distance between the first and the second robot
        distance = sqrt((first_robot_location.x - second_robot_pose.x)**2 + (first_robot_location.y - second_robot_pose.y)**2)
        
        self.logger.debug(f'Distance between the two robots: {distance}')
        self.logger.debug(f'First robot theta: {first_robot_location.theta}')
        
        # Calculate the vector between the two robots
        vector_x = second_robot_pose.x - first_robot_location.x
        vector_y = second_robot_pose.y - first_robot_location.y
        
        # Normalize the vector
        vector_length = distance
        unit_vector_x = vector_x / vector_length
        unit_vector_y = vector_y / vector_length
        
        
        
        # Calculate the new pose for the first robot so as to make the distance between the two robots n meters
        # The new pose must be beween the first robot and the second robot
        
        # Desired distance between the two robots
        n = desired_distance
        
        new_first_robot_pose = PoseStamped()
        new_first_robot_pose.header.frame_id = 'map'
        new_first_robot_pose.header.stamp = self.node.get_clock().now().to_msg()
        new_first_robot_pose.pose.position.x = first_robot_location.x + unit_vector_x * (distance - n)
        new_first_robot_pose.pose.position.y = first_robot_location.y + unit_vector_y * (distance - n)
        new_first_robot_pose.pose.position.z = 0.0
        
        # The orientation of the first robot must face the second robot. We can calculate the orientation of the first robot using the vector between the two robots
        theta = atan2(vector_y, vector_x)
        
        new_first_robot_pose.pose.orientation.x = 0.0
        new_first_robot_pose.pose.orientation.y = 0.0
        new_first_robot_pose.pose.orientation.z = sin(theta/2)
        new_first_robot_pose.pose.orientation.w = cos(theta/2)
        
        # For debugging

        # Publish the new pose as marker
        self.riz_marker_msg.header = new_first_robot_pose.header
        self.riz_marker_msg.pose = new_first_robot_pose.pose
        self.rviz_marker_publisher_.publish(self.riz_marker_msg)
        
        # Publish the second robot pose as marker
        # self.riz_marker_msg.header.frame_id = 'map'
        # self.riz_marker_msg.header.stamp = self.node.get_clock().now().to_msg()
        # self.riz_marker_msg.pose.position.x = second_robot_pose.x
        # self.riz_marker_msg.pose.position.y = second_robot_pose.y
        # self.riz_marker_msg.pose.position.z = 0.0
        # self.riz_marker_msg.pose.orientation = self.first_robot_transform.transform.rotation
        # self.rviz_marker_publisher_.publish(self.riz_marker_msg)
        
        return new_first_robot_pose
        
    
    def reposition_robots(self):
        
        # Make second robot self spin
        # print(self.first_robot_transform)
        
        # Calculate the new pose for the first robot so as to make the distance between the two robots n meters
        new_first_robot_pose = self.get_new_pose(self.desired_distance)
        
        
        # First robot go to the new pose
        self.first_navigator.goToPose(new_first_robot_pose)
        
        # Wait for the task to complete
        while not self.first_navigator.isTaskComplete():
            sleep(0.1)
            
        # Wait for 5 seconds
        self.logger.info("Start rotation on second robot")
        duration = Duration(seconds=5)
        start_time = self.node.get_clock().now()
        while self.node.get_clock().now() - start_time < duration:
            self.second_cmd_vel_publisher.publish(Twist(angular=Vector3(z=1.0)))
            
            
        # Stop the second robot
        self.second_cmd_vel_publisher.publish(Twist())
        self.logger.info("Stop rotation on second robot")
        
        # Reset pose odom
        self.pose_odom = Odometry()
        return
    

class RescureTask(Behaviour):
    def __init__(self, name):
        super(RescureTask, self).__init__(name=name)
        
    def setup(self, node: Node, **kwargs):
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.node = node
        self.first_navigator = BasicNavigator(namespace='tb2_0')
        self.second_navigator = BasicNavigator(namespace='tb2_1')
        self.get_pose_client = self.node.create_client(GetPose, 'get_pose')
        
        
    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        self.nav_thread = None
        
        
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)
        
        if self.nav_thread is not None and self.nav_thread.is_alive():
            self.on_running()
            return Status.RUNNING
        
        if self.nav_thread is not None and not self.nav_thread.is_alive():
            return Status.SUCCESS
        
        # Do something and start the navigation thread
        self.nav_thread = threading.Thread(target=self.rescure)
        self.nav_thread.start()
        
        return Status.RUNNING
    
    def terminate(self, new_status: Status) -> None:
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
        
        return super().terminate(new_status)
    
    def on_running(self):
        # Get the feedback
        # first_feedback = self.first_navigator.getFeedback()
        second_feedback = self.second_navigator.getFeedback()
        
        # Print the estimated time of arrival
        # try:
        #     if second_feedback is not None:
        #         self.logger.info(
        #             'Estimated time of arrival: '
        #             + '{0:.0f}'.format(
        #                 Duration.from_msg(second_feedback.estimated_time_remaining).nanoseconds
        #                 / 1e9
        #             )
        #             + ' seconds.'
        #         )
        # except:
        #     pass
        
        return
    
    def get_pose(self, source_frame: str, target_frame: str) -> PoseStamped | None:
        request = GetPose.Request()
        request.source_frame = source_frame
        request.target_frame = target_frame
        
        while not self.get_pose_client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('get_pose_client service not available, waiting again...')
            
        future = self.get_pose_client.call_async(request)
        
        while not future.done():
            sleep(0.1)
            
        try:
            response = future.result()
        except Exception as e:
            self.node.get_logger().error(f'Service call failed: {e}')
            return None
        
        if response is None:
            self.node.get_logger().error('Failed to get pose')
            return None
        
        if response.success == False:
            self.node.get_logger().error('Failed to get pose')
            return None
        
        return response.pose
    
    def create_pose(self, x: float, y: float, theta: float = 0.0) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = sin(theta/2)
        pose.pose.orientation.w = cos(theta/2)
        
        return pose
    
    def rescure(self) -> None:
            
        # Calculate full path from current pose of the first robot to the origin of the map
        # But we only allow the first robot to move to a point 1 meter from the current pose. We will use the planner server to update the path
        # After the first robot has moved to the new pose, we will calculate the path from the second robot to the first robot manually (without using the planner server)
        # The second robot will go to the old pose of the first robot using the path calculated previously
        # After the second robot has moved to the old pose of the first robot, we repeat the process
        # A condition is if the second robot is close enough to the origin of the map, we will make the second robot go directly to the origin of the map. (But maybe the second robot will collise with the first robot)
        
        # 
        # Prepare the robots for the rescure task
        # 
        
        
            #
            # If the distance between the two robots is more than 1 meter, we will make the first robot go to the position 1 meter away from the second robot
            #
            
            # Calculate the distance between the two robots
        first_robot_pose = self.get_pose(source_frame='tb2_0/base_footprint', target_frame='map')
        second_robot_pose = self.get_pose(source_frame='tb2_1/base_footprint', target_frame='map')
        
        vector_x = second_robot_pose.pose.position.x - first_robot_pose.pose.position.x
        vector_y = second_robot_pose.pose.position.y - first_robot_pose.pose.position.y
        distance = sqrt(vector_x**2 + vector_y**2)
        
        if distance > 1.0:
            # Calculate the new pose for the first robot
            new_pose = self.create_pose(
                second_robot_pose.pose.position.x - vector_x / distance,
                second_robot_pose.pose.position.y - vector_y / distance,
                atan2(vector_y, vector_x)
            )
            
            # First robot go to the new pose
            self.first_navigator.goToPose(new_pose)
            
            # Wait for the task to complete
            while not self.first_navigator.isTaskComplete():
                sleep(0.5)
                self.logger.info('First robot is moving toward second robot...')
        
        
        
            # 
            # Both robots must face to each other
            # 
        
        # Second robot rotate to face the first robot
        first_robot_pose = self.get_pose(source_frame='tb2_0/base_footprint', target_frame='map')
        second_robot_pose = self.get_pose(source_frame='tb2_1/base_footprint', target_frame='map')
        
        ## Calculate the pose of the second robot that faces the first robot
        vector_x = first_robot_pose.pose.position.x - second_robot_pose.pose.position.x
        vector_y = first_robot_pose.pose.position.y - second_robot_pose.pose.position.y
        theta = atan2(vector_y, vector_x)
        
        target_pose = self.create_pose(second_robot_pose.pose.position.x, second_robot_pose.pose.position.y, theta)
        
        # Second robot go to the target pose
        # self.second_navigator.
        # Pass directly to second robot controller
        tmp_path = Path()
        tmp_path.header = target_pose.header
        tmp_path.poses.append(target_pose)
        self.second_navigator.followPath(tmp_path)
        
        ## Wait for the task to complete
        self.logger.info('Second robot is rotating...')
        while not self.second_navigator.isTaskComplete():
            sleep(0.5)
            
        # First robot rotate to face the second robot
        vector_x = second_robot_pose.pose.position.x - first_robot_pose.pose.position.x
        vector_y = second_robot_pose.pose.position.y - first_robot_pose.pose.position.y
        theta = atan2(vector_y, vector_x)
        
        target_pose = self.create_pose(first_robot_pose.pose.position.x, first_robot_pose.pose.position.y, theta)
        
        ## First robot go to the target pose
        self.first_navigator.goToPose(target_pose)
        
        ## Wait for the task to complete
        self.logger.info('First robot is rotating...')
        while not self.first_navigator.isTaskComplete():
            sleep(0.5)
    
        # Both robots are facing to each other
        self.logger.info('Both robots are facing to each other')
            
        # Wait for 5 seconds
        sleep(5)
        
        finished = False
        
        while not finished:
            
            
            
            # 
            # Moving to the origin of the map
            # 
            
            # Calculate the path from the current pose of the first robot to the origin of the map
            first_robot_pose = self.get_pose(source_frame='tb2_0/base_footprint', target_frame='map')
            
            # Vector from origin to first robot 
            vector_x = first_robot_pose.pose.position.x
            vector_y = first_robot_pose.pose.position.y
            
            distance = sqrt(vector_x**2 + vector_y**2)
            unit_vector_x = vector_x / distance
            unit_vector_y = vector_y / distance
            
            step_size = 0.05
            x = 0.0
            y = 0.0
            
            full_path = None
            while full_path is None:
                full_path: Path = self.first_navigator.getPath(first_robot_pose, self.create_pose(x, y))
                self.logger.error("Failed to get full path")
                # x += unit_vector_x*step_size
                # y += unit_vector_y*step_size
            
            # Get the pose in the full path that is 1 meter away from the current pose of the first robot
            target_pose = full_path.poses[-1]
            for pose in full_path.poses:
                distance = sqrt((pose.pose.position.x - first_robot_pose.pose.position.x)**2 + (pose.pose.position.y - first_robot_pose.pose.position.y)**2)
                if distance >= 1.0:
                    target_pose = pose
                    break
                
            # The orientation of the target pose must face the current pose of the first robot
            vector_x = first_robot_pose.pose.position.x - target_pose.pose.position.x
            vector_y = first_robot_pose.pose.position.y - target_pose.pose.position.y
            theta = atan2(vector_y, vector_x)
            
            
            
            target_pose.pose.orientation.z = sin(theta/2)
            target_pose.pose.orientation.w = cos(theta/2)
            
            
            # First robot go to the target pose
            task_result = False
            while not task_result:
                target_pose.header.stamp = self.first_navigator.get_clock().now().to_msg()
                target_pose.header.frame_id = 'map'
                self.first_navigator.goToPose(target_pose)
                
                # Wait for the task to complete
                self.logger.info('First robot is moving toward origin...')
                while not self.first_navigator.isTaskComplete():
                    sleep(0.5)
                    
                # Check the result of the task
                current_first_robot_pose = self.get_pose(source_frame='tb2_0/base_footprint', target_frame='map')
                distance = sqrt((target_pose.pose.position.x - current_first_robot_pose.pose.position.x)**2 + (target_pose.pose.position.y - current_first_robot_pose.pose.position.y)**2)
                
                if distance <= 0.25:
                    task_result = True
                else:
                    task_result = False
                    self.logger.error("Task result: Failed")
            
            # Suppose the first robot has reached the target pose
            # Calculate the path from the second robot to the first robot
            second_robot_pose = self.get_pose(source_frame='tb2_1/base_footprint', target_frame='map')
            
            # Calculate the target pose for the second robot
            second_target_pose = first_robot_pose
                #  TODO: fix the orientation here
            
            # The orientation of the target pose must face to the target pose of the first robot
            vector_x = target_pose.pose.position.x - second_robot_pose.pose.position.x
            vector_y = target_pose.pose.position.y - second_robot_pose.pose.position.y
            
            
            theta = atan2(vector_y, vector_x)
            
            second_target_pose.pose.orientation.z = sin(theta/2)
            second_target_pose.pose.orientation.w = cos(theta/2)
            
            # Calculate the unit vector between the second robot and the old pose of the first robot
            vector_x = first_robot_pose.pose.position.x - second_robot_pose.pose.position.x
            vector_y = first_robot_pose.pose.position.y - second_robot_pose.pose.position.y
            distance = sqrt(vector_x**2 + vector_y**2)
            unit_vector_x = vector_x / distance
            unit_vector_y = vector_y / distance
            
            
            # Calculate the path from the second robot to the first robot old pose
            done = False
            move_step = 0.05
            while not done:
                path = self.second_navigator.getPath(second_robot_pose, first_robot_pose, use_start=True)
                if path is not None:
                    done = True
                else:
                    # Move the pose of the second robot to the direction of the first robot
                    second_robot_pose.pose.position.x += unit_vector_x * move_step
                    second_robot_pose.pose.position.y += unit_vector_y * move_step
                
            # Second robot go to the old pose of the first robot
            
            task_result = False
            while not task_result:
                self.second_navigator.followPath(path)
                
                # Wait for the task to complete
                self.logger.info('Second robot is moving toward the first robot...')
                while not self.second_navigator.isTaskComplete():
                    sleep(0.5)
                    
                # Check the result of the task
                result = self.second_navigator.getResult()
                if result == TaskResult.SUCCEEDED:
                    task_result = True
                else:
                    task_result = False
                    self.logger.error("Task result: Failed ")
                    
            # Suppose the second robot has reached the old pose of the first robot
            
            # Check if the first robot is at the origin of the map, then the second robot move directly to (0, 1)
            
            first_robot_pose = self.get_pose(source_frame='tb2_0/base_footprint', target_frame='map')
            second_robot_pose = self.get_pose(source_frame='tb2_1/base_footprint', target_frame='map')
            
            distance_first = sqrt(first_robot_pose.pose.position.x**2 + first_robot_pose.pose.position.y**2)
            distance_second = sqrt(second_robot_pose.pose.position.x**2 + second_robot_pose.pose.position.y**2)
            
            if distance_first < 0.5:
            
                if distance_second < 1.0:
                    self.logger.info('Second robot is close enough to the origin of the map')
                    # Second robot go to the origin of the map
                    origin_pose = self.create_pose(0.0, 1.0)
                     # Calculate the path from the second robot to the origin pose
                    done = False
                    move_step = 0.05
                    while not done:
                        path = self.second_navigator.getPath(second_robot_pose, origin_pose, use_start=True)
                        if path is not None:
                            done = True
                        else:
                            # Move the pose of the second robot to the direction of the first robot
                            second_robot_pose.pose.position.x += unit_vector_x * move_step
                            second_robot_pose.pose.position.y += unit_vector_y * move_step
                        
                    # Second robot go to the old pose of the first robot
                    
                    task_result = False
                    while not task_result:
                        self.second_navigator.followPath(path)
                        
                        # Wait for the task to complete
                        self.logger.info('Second robot is moving toward the origin...')
                        while not self.second_navigator.isTaskComplete():
                            sleep(0.5)
                            
                        # Check the result of the task
                        result = self.second_navigator.getResult()
                        if result == TaskResult.SUCCEEDED:
                            task_result = True
                            finished = True
                        else:
                            task_result = False
                            self.logger.error("Task result: Failed ")
            
        
        return
    