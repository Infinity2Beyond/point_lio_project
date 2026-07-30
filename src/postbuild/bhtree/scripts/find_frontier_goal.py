import py_trees
from py_trees.behaviour import Behaviour
from py_trees.common import Status

from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from math import sqrt
from frontier_interfaces.srv import FrontierGoal
from time import sleep

from rclpy.task import Future


class FindFrontier(Behaviour):
    def __init__(self, name):
        super(FindFrontier, self).__init__(name=name)
        self.bb = self.attach_blackboard_client(name="FindFrontier")
        self.bb.register_key(key='/go_to_pose/goal', access=py_trees.common.Access.WRITE)
        
    def setup(self, node: Node, **kwargs): # type: ignore
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.node = node
        self.client = self.node.create_client(FrontierGoal, 'frontier_pose')
        self.last_goal = None # type: ignore
        self.rank = 0
        
    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        # Clear any previous future
        self.future = None # type: ignore
            
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)

        # TODO: This should be move to a separate method
        # 1. The request is done
        if self.future is not None and self.future.done():
            result: FrontierGoal.Response = self.future.result() # type: ignore
            if result.success == False or result.goal_pose is None:
                self.logger.error('[%s] Failed to get goal' % self.__class__.__name__)
                return Status.FAILURE

            # Get the goal pose successfully
            goal_pose: PoseStamped = result.goal_pose
            
            # Check if the goal is the same as the last goal, increase rank if true
            if self.last_goal is not None and sqrt((goal_pose.pose.position.x - self.last_goal.pose.position.x)**2 + (goal_pose.pose.position.y - self.last_goal.pose.position.y)**2) < 0.1:
                self.logger.debug('[%s] Goal is the same as last goal, increasing rank' % self.__class__.__name__)
                self.rank += 1
                return Status.FAILURE
            else:
                self.rank = 0
                
            # Set the goal to the blackboard

            self.last_goal: PoseStamped = goal_pose
            self.bb.set('/go_to_pose/goal', goal_pose)
            self.logger.info('[%s] Got goal: x: %f, y: %f' % (self.__class__.__name__, goal_pose.pose.position.x, goal_pose.pose.position.y))

            # Reset the future
            self.future = None # type: ignore
            # Return SUCCESS
            return Status.SUCCESS

        # 2. The request is still ongoing
        if self.future is not None and not self.future.done():
            self.logger.info('[%s] Waiting for service to finish...' % self.__class__.__name__)
            return Status.RUNNING

        # 3. The service is not available
        if not self.client.wait_for_service(timeout_sec=5.0):
            self.logger.error('[%s] Service not available.' % self.__class__.__name__)
            return Status.FAILURE

        # 4. The service is available
        request = FrontierGoal.Request()
        request.goal_rank = self.rank
        
        self.logger.info('[%s] Requesting goal' % self.__class__.__name__)

        self.future: Future = self.client.call_async(request)
        self.future.add_done_callback(self.future_callback)
        
        return Status.RUNNING    
    
    def future_callback(self, future):
        try:
            response : FrontierGoal.Response = future.result()
            self.logger.debug('[%s] Goal received: %s' % (self.__class__.__name__, response.goal_pose))
        except Exception as e:
            self.logger.error('[%s] Service call failed: %s' % (self.__class__.__name__, e))
        else:
            # self.logger.info(f'Goal received: {response.goal_pose}')
            pass

