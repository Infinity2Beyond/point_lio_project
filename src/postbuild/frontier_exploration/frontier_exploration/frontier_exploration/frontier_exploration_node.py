#! /usr/bin/env python3

'''
This node is for autonomous exploration. It requests frontier regions from a service and
sends the goal points to the nav2 stack until the the entire environment has been explored.

Reference code: https://automaticaddison.com/how-to-send-goals-to-the-ros-2-navigation-stack-nav2/
'''
from math import atan2, sqrt
from tf_transformations import quaternion_from_euler
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from frontier_interfaces.srv import FrontierGoal
# from nav2_simple_commander.robot_navigator import TaskResult
from frontier_exploration.robot_navigator import BasicNavigator, TaskResult
 
class FrontierExplorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')
        self.cli = self.create_client(FrontierGoal, 'frontier_pose')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        self.req = FrontierGoal.Request()
        self.navigator = BasicNavigator()
        

        self.EXPLORATION_TIME_OUT_SEC = Duration(seconds=1200)
        self.NAV_TO_GOAL_TIMEOUT_SEC = 40
        self.DIST_THRESH_FOR_HEADING_CALC = 0.5

        self.goal_pose = PoseStamped()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.start_time = self.get_clock().now()
        self.get_logger().info('Starting frontier exploration...')
        self.explore()

    def explore(self):

        while self.start_time - self.get_clock().now() < self.EXPLORATION_TIME_OUT_SEC:

            # Delay getting next goal so map updates
            prev_time = self.get_clock().now()
            while self.get_clock().now() - prev_time < Duration(seconds=0.3):
                pass

            # Get a frontier we can drive to
            result = self.get_reachable_goal()
            self.goal_pose = result.goal_pose
            succeeded = result.success

            # If we cant find a path to any frontiers
            if succeeded == False:
                self.get_logger().error('No reachable frontiers! Performing recovery actions')
                self.navigator.spin(spin_dist=1.57, time_allowance=10)
                continue
            elif self.goal_pose == "Done":
                self.get_logger().info('Exploration complete! No frontiers detected.')
                exit(0)
            
            # Go to the goal pose
            self.set_goal_heading()
            self.navigator.goToPose(self.goal_pose)
            
            # Keep doing stuff as long as the robot is moving towards the goal
            i = 0
            start_nav_time = self.get_clock().now()
            while not self.navigator.isTaskComplete():

                i = i + 1
                feedback = self.navigator.getFeedback()
                if feedback and i % 40 == 0:
                    self.get_logger().info('Distance remaining: ' + '{:.2f}'.format(
                        feedback.distance_remaining) + ' meters.')
                
                    # Set goal pose heading to robots current heading once it is close]
                    # This avoids unecessary rotation once reaching the goal position
                    # if feedback.distance_remaining <= self.DIST_THRESH_FOR_HEADING_CALC:
                    #     self.get_logger().info('Setting new heading')
                    #     self.set_goal_heading()
                    #     # self.navigator.cancelTask()
                    #     self.navigator.goToPose(self.goal_pose)
            
                # Cancel the goal if robot takes too long
                if self.get_clock().now() - start_nav_time > Duration(seconds=self.NAV_TO_GOAL_TIMEOUT_SEC):
                    self.get_logger().warn('Navigation taking too long. Cancelling goal.')
                    self.navigator.cancelTask()
                    
            
            # Print result when nav completes
            result = self.navigator.getResult()
            self.log_nav_status(result)
            
            # self.navigator.driveOnHeading(dist=1.0, speed=0.5, time_allowance=10)
            # i = 0
            # while not self.navigator.isTaskComplete():
            #     i = i + 1
            #     feedback = self.navigator.getFeedback()
            #     if feedback and i % 10 == 0:
            #         self.get_logger().info('Driving on heading.')
                    

    def get_reachable_goal(self):
        rank = 0
        reachable = False
        while not reachable:
            result = self.send_request(rank)
            goal = result.goal_pose
            if (result.goal_pose is None) and (result.success == True) :
                return "Done"
            if (result.success == False):
                print("Fail to get frontier")
                return result

            self.goal_pose = goal
            self.goal_pose.header.frame_id = 'map'
            self.goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()

            
            initial_pose = self.get_current_pose()
            if initial_pose is None:
                # Return goal is current pose is unavailble
                return goal
            
            # Check if distance to goal is too short
            goal_x = self.goal_pose.pose.position.x
            goal_y = self.goal_pose.pose.position.y
            robot_x = initial_pose.pose.position.x
            robot_y = initial_pose.pose.position.y
            
            distance = sqrt((goal_x - robot_x)**2 + (goal_y - robot_y)**2)
            
            if distance < 1.5:
                self.get_logger().warn('Goal is too closed. Calculating new goal...')
                # Tính vector hướng từ robot đến mục tiêu cũ
                direction_x = goal_x - robot_x
                direction_y = goal_y - robot_y

                # Tính độ dài của vector hướng
                direction_length = sqrt(direction_x**2 + direction_y**2)

                # Chuẩn hóa vector hướng để có độ dài bằng 1
                unit_direction_x = direction_x / direction_length
                unit_direction_y = direction_y / direction_length

                # Tính tọa độ mục tiêu mới
                new_goal_x = robot_x + unit_direction_x*3
                new_goal_y = robot_y + unit_direction_y*3
                
                # Update new goal
                self.goal_pose.pose.position.x = new_goal_x
                self.goal_pose.pose.position.y = new_goal_y
                
                
                
            # sanity check a valid path exists
            path = self.navigator.getPath(initial_pose, self.goal_pose)

            # If top 4 frontiers are not reachable, abort
            if path is not None:
                return result
            elif rank > 3:
                return result
                
            # self.navigator.spin(spin_dist=1.57, time_allowance=10)
            # while not self.navigator.isTaskComplete():
            #     pass 
            rank += 1

    def send_request(self, rank):
        self.req.goal_rank = rank
        self.future = self.cli.call_async(self.req)
        rclpy.spin_until_future_complete(self, self.future)
        res = self.future.result()
        return res

    def get_current_pose(self) -> PoseStamped:
        try:
            t = self.tf_buffer.lookup_transform(
                "map",
                "base_link",
                rclpy.time.Time(), Duration(seconds=0.5))
        except TransformException as ex:
            self.get_logger().info(
                f'Could not transform map to base_link: {ex}')
            self.get_logger().warn('Current pose unavailable.')
            return None
            
        p = PoseStamped()
        p.pose.position.x = t.transform.translation.x
        p.pose.position.y = t.transform.translation.y
        p.pose.orientation = t.transform.rotation
        p.header.stamp = self.navigator.get_clock().now().to_msg()
        p.header.frame_id = 'map'
        return p
    
    def set_goal_heading(self):
        curr_pose = self.get_current_pose()
        goal_pose = self.goal_pose
        
        # If current pose is unavailable, return
        if curr_pose is None:
            return
        
        # Set goal orientation to the angle between the robot and the goal
        goal_x = goal_pose.pose.position.x
        goal_y = goal_pose.pose.position.y
        robot_x = curr_pose.pose.position.x
        robot_y = curr_pose.pose.position.y
        
        direction_x = goal_x - robot_x
        direction_y = goal_y - robot_y
        
        goal_heading = atan2(direction_y, direction_x)
        [x, y, z, w] = quaternion_from_euler(0, 0, goal_heading)
        
        goal_pose.pose.orientation.x = x
        goal_pose.pose.orientation.y = y
        goal_pose.pose.orientation.z = z
        goal_pose.pose.orientation.w = w
        
        # self.get_logger().warn('Current orientation' + str(curr_pose.pose.orientation))
        # self.get_logger().warn('Goal orientation'+ str(self.goal_pose.pose.orientation))
        
        # Set goal orientation to current heading
        # self.goal_pose.pose.orientation = curr_pose.pose.orientation
    
    def log_nav_status(self, result):
        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('Goal succeeded!')
        elif result == TaskResult.CANCELED:
            self.get_logger().info('Goal was canceled!')
        elif result == TaskResult.FAILED:
            self.get_logger().info('Goal failed!')
        else:
            self.get_logger().error('Goal has an invalid return status!')

def main(args=None):
    rclpy.init(args=args)
    frontier_explorer = FrontierExplorer()   
    frontier_explorer.destroy_node()
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()