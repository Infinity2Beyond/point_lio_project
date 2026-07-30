import py_trees
from py_trees.behaviour import Behaviour
from py_trees.common import Status

from geometry_msgs.msg import PoseStamped
from rclpy.client import Client
from rclpy.node import Node
from math import sqrt
from time import sleep

from rclpy.task import Future
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterType

class ControllerParamSetter(Behaviour):
    def __init__(self, name, yaw_goal_tolerance: float, xy_goal_tolerance: float):
        super(ControllerParamSetter, self).__init__(name=name)
        self.yaw_goal_tolerance: float = yaw_goal_tolerance
        self.xy_goal_tolerance: float = xy_goal_tolerance

    def setup(self, node: Node, **kwargs): # type: ignore
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.node: Node = node
        self.client: Client = self.node.create_client(SetParameters, '/controller_server/set_parameters')

    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        self.future = None # type: ignore
            
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)

        # 1. The request is done
        if self.future is not None and self.future.done():
            result: SetParameters.Response = self.future.result() # type: ignore
            if result is not None and result.results[0].successful == False: # type: ignore
                self.logger.error('[%s] Failed to set parameters' % self.__class__.__name__)
                return Status.FAILURE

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
        request: SetParameters.Request = SetParameters.Request()

        yaw_goal_tolerance_param = Parameter()
        yaw_goal_tolerance_param.name = "general_goal_checker.yaw_goal_tolerance"
        yaw_goal_tolerance_param.value.type = ParameterType.PARAMETER_DOUBLE
        yaw_goal_tolerance_param.value.double_value = self.yaw_goal_tolerance

        request.parameters.append(yaw_goal_tolerance_param) # type: ignore

        xy_goal_tolerance_param = Parameter()
        xy_goal_tolerance_param.name = "general_goal_checker.xy_goal_tolerance"
        xy_goal_tolerance_param.value.type = ParameterType.PARAMETER_DOUBLE
        xy_goal_tolerance_param.value.double_value = self.xy_goal_tolerance

        request.parameters.append(xy_goal_tolerance_param) # type: ignore

        self.future: Future = self.client.call_async(request)
        self.future.add_done_callback(self.future_callback)
        
        return Status.RUNNING    
    
    def future_callback(self, future):
        try:
            response : SetParameters.Response = future.result()
            self.logger.debug('[%s] Parameters set: %s' % (self.__class__.__name__, response))
        except Exception as e:
            self.logger.error('[%s] Service call failed: %s' % (self.__class__.__name__, e))



class EnableLocalExplorer(Behaviour):
    def __init__(self, name):
        super(EnableLocalExplorer, self).__init__(name=name)

    def setup(self, node: Node, **kwargs): # type: ignore
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.node: Node = node
        self.client: Client = self.node.create_client(SetParameters, '/local_explorer/set_parameters')

    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        self.future = None # type: ignore
        self.logger.info("%s.initialise()" % self.__class__.__name__)
            
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)

        # 1. The request is done
        if self.future is not None and self.future.done():
            result: SetParameters.Response = self.future.result() # type: ignore
            if result is not None and result.results[0].successful == False: # type: ignore
                self.logger.error('[%s] Failed to set parameters' % self.__class__.__name__)
                return Status.FAILURE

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
        request: SetParameters.Request = SetParameters.Request()

        status_param = Parameter()
        status_param.name = "enable"
        status_param.value.type = ParameterType.PARAMETER_BOOL
        # if self.status == 'true':
        status_param.value.bool_value = True
        # else:
            # status_param.value.bool_value = False

        request.parameters.append(status_param) # type: ignore

        self.future: Future = self.client.call_async(request)
        self.future.add_done_callback(self.future_callback)
        
        return Status.RUNNING    
    
    def future_callback(self, future):
        try:
            response : SetParameters.Response = future.result()
            self.logger.debug('[%s] Parameters set: %s' % (self.__class__.__name__, response))
        except Exception as e:
            self.logger.error('[%s] Service call failed: %s' % (self.__class__.__name__, e))



class DisableLocalExplorer(Behaviour):
    def __init__(self, name):
        super(DisableLocalExplorer, self).__init__(name=name)

    def setup(self, node: Node, **kwargs): # type: ignore
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        self.node: Node = node
        self.client: Client = self.node.create_client(SetParameters, '/local_explorer/set_parameters')

    def initialise(self) -> None:
        self.logger.debug("%s.initialise()" % self.__class__.__name__)
        self.future = None # type: ignore
        self.logger.info("%s.initialise()" % self.__class__.__name__)
            
    def update(self) -> Status:
        self.logger.debug("%s.update()" % self.__class__.__name__)

        # 1. The request is done
        if self.future is not None and self.future.done():
            result: SetParameters.Response = self.future.result() # type: ignore
            if result is not None and result.results[0].successful == False: # type: ignore
                self.logger.error('[%s] Failed to set parameters' % self.__class__.__name__)
                return Status.FAILURE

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
        request: SetParameters.Request = SetParameters.Request()

        status_param = Parameter()
        status_param.name = "enable"
        status_param.value.type = ParameterType.PARAMETER_BOOL
        # if self.status == 'true':
        # status_param.value.bool_value = True
        # else:
        status_param.value.bool_value = False

        request.parameters.append(status_param) # type: ignore

        self.future: Future = self.client.call_async(request)
        self.future.add_done_callback(self.future_callback)
        
        return Status.RUNNING    
    
    def future_callback(self, future):
        try:
            response : SetParameters.Response = future.result()
            self.logger.debug('[%s] Parameters set: %s' % (self.__class__.__name__, response))
        except Exception as e:
            self.logger.error('[%s] Service call failed: %s' % (self.__class__.__name__, e))



