import py_trees
from py_trees.behaviour import Behaviour
from py_trees.blackboard import Client
from py_trees.common import Status

from geometry_msgs.msg import PoseStamped
from robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from time import sleep
from rclpy.node import Node
import threading
import rclpy

# Các thư viện thêm vào để transform tọa độ toán học
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import TransformException
import tf2_geometry_msgs  # Thư viện thiết yếu để biến đổi hình học


class GoToPose(Behaviour):
    def __init__(self, name):
        super(GoToPose, self).__init__(name=name)
        self.bb: Client = self.attach_blackboard_client(name="GoToPose", namespace='go_to_pose')
        self.bb.register_key(key='goal', access=py_trees.common.Access.READ)
        self.max_navigation_time = Duration(seconds=30)
        self.print_feedback = False
    
    def setup(self, node: Node, **kwargs): # type: ignore
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.navigator = BasicNavigator()
        self.node: Node = node
        
        # Khởi tạo TF buffer và listener để liên tục lắng nghe Cây tọa độ
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
    
    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        
        # Clear the sub thread
        self.subthread = None
        
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)

        # 1. Subthread is running
        if self.subthread is not None and self.subthread.is_alive():
            # Print the estimated time of arrival
            feedback = self.navigator.getFeedback()
            if feedback is not None:
                if self.print_feedback:
                    self.logger.info(
                            'Estimated time of arrival: '
                            + '{0:.0f}'.format(
                                Duration.from_msg(feedback.estimated_time_remaining).nanoseconds
                                / 1e9
                            )
                            + ' seconds.'
                        )
                
                # Check if the navigation time is too long
                if Duration.from_msg(feedback.navigation_time) > self.max_navigation_time:
                    self.logger.error('[%s] Navigation time exceeded maximum limit. Cancelling task.' % self.__class__.__name__)
                    self.navigator.cancelTask()
                
            return Status.RUNNING

        # 2. Subthread is finished
        if self.subthread is not None and not self.subthread.is_alive():
            result = self.navigator.getResult()
            if result is not None:
                if result == TaskResult.SUCCEEDED:
                    self.logger.debug('[%s] Navigation succeeded' % self.__class__.__name__)
                    return Status.SUCCESS
                else:
                    self.logger.debug('[%s] Navigation failed' % self.__class__.__name__)
                    return Status.FAILURE

        # 3. Subthread is not initialized

        # Get the goal from the blackboard
        try:
            goal_pose: PoseStamped = self.bb.get('goal')
        except:
            self.logger.error('[%s] Failed to get goal from blackboard' % self.__class__.__name__)
            return Status.FAILURE

        # Thực hiện Transform toán học về map nếu goal_pose đang ở frame khác (VD: camera_front)
        if goal_pose.header.frame_id != 'map':
            self.logger.warning('[%s] Goal pose is in %s frame. Transforming to map...' % (self.__class__.__name__, goal_pose.header.frame_id))
            try:
                # Hàm transform tự động tra cứu ma trận và nhân vector tọa độ để ra vị trí thực trên map
                goal_pose = self.tf_buffer.transform(goal_pose, 'map', timeout=rclpy.duration.Duration(seconds=1.0))
                
                # Cập nhật lại thời gian để Costmap của Nav2 không coi đây là dữ liệu cũ
                goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()
            except TransformException as ex:
                self.logger.error('[%s] Could not transform goal pose: %s' % (self.__class__.__name__, ex))
                return Status.FAILURE

        # Start the subthread
        self.subthread = threading.Thread(target=self.go_to_pose, args=(goal_pose,))
        self.subthread.start()
        
        return Status.RUNNING
        
        
    def terminate(self, new_status: Status) -> None:
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

        # In case of invalid status. Maybe interrupted by another node
        if new_status == Status.INVALID:
            # Cancel the navigation task if it's running
            self.logger.debug('[%s] Status is INVALID. Cancelling navigation task.' % self.__class__.__name__)
            if self.subthread is not None and self.subthread.is_alive():
                self.navigator.cancelTask()
                self.subthread.join()

    def go_to_pose(self, goal_pose: PoseStamped):
        self.logger.debug('[%s] Navigating to pose' % self.__class__.__name__)
        # Go to the goal pose
        self.navigator.goToPose(goal_pose)
        # Wait for the task to complete
        while not self.navigator.isTaskComplete():
            sleep(0.1)
        return