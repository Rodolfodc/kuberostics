"""Graph operations of the conformance runs: lifecycle transitions, parameters, goals sent without blocking.

Thin helpers over the probe node of a `Harness`; they decide nothing.
"""
from typing import List, Optional

from action_msgs.msg import GoalStatusArray
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient

SERVER = 'docking_server'
UP = (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE)
DOWN = (Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_CLEANUP)


def wait_future(h, future, timeout: float = 20.0):
    h.spin_for(timeout, future.done)
    return future.result() if future.done() else None


def call_service(h, srv_type, name: str, request, timeout: float = 20.0):
    client = h.node.create_client(srv_type, name)
    response = None
    if client.wait_for_service(timeout_sec=timeout):
        response = wait_future(h, client.call_async(request), timeout)
    h.node.destroy_client(client)
    return response


def transition(h, node: str, transition_id: int) -> bool:
    request = ChangeState.Request(transition=Transition(id=transition_id))
    response = call_service(h, ChangeState, f'/{node}/change_state', request)
    return bool(response and response.success)


def transitions(h, node: str, ids) -> bool:
    done = [transition(h, node, i) for i in ids]
    return all(done)


def state_of(h, node: str) -> str:
    response = call_service(h, GetState, f'/{node}/get_state', GetState.Request())
    return response.current_state.label if response else 'unknown'


def set_string_parameter(h, node: str, name: str, value: str) -> bool:
    parameter = Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value))
    response = call_service(h, SetParameters, f'/{node}/set_parameters',
                            SetParameters.Request(parameters=[parameter]))
    return bool(response and response.results[0].successful)


def parameter_values(h, node: str, names: List[str]) -> dict:
    """Name to bool, string or None (not declared, or another type). One request per name: an rclcpp node answers a
    request holding any undeclared name with no value at all."""
    return {name: _parameter_value(h, node, name) for name in names}


def _parameter_value(h, node: str, name: str):
    response = call_service(h, GetParameters, f'/{node}/get_parameters', GetParameters.Request(names=[name]))
    return _plain(response.values[0]) if response is not None and response.values else None


def _plain(value):
    if value.type == ParameterType.PARAMETER_BOOL:
        return value.bool_value
    if value.type == ParameterType.PARAMETER_STRING:
        return value.string_value
    return None


class Goal:
    """One goal sent to an action of the strategy, watched without blocking."""

    def __init__(self, h, action_type, name: str, goal, feedback=None):
        self._h = h
        self._client = ActionClient(h.node, action_type, name)
        self.accepted = False
        self.handle = None
        self._result = None
        if self._client.wait_for_server(timeout_sec=20.0):
            self.handle = wait_future(h, self._client.send_goal_async(goal, feedback_callback=feedback))
        if self.handle is not None and self.handle.accepted:
            self.accepted = True
            self._result = self.handle.get_result_async()

    def done(self) -> bool:
        return self._result is not None and self._result.done()

    def wait(self, timeout: float):
        """The result wrapper (status, result), or None when it did not end in time."""
        if self._result is None:
            return None
        self._h.spin_for(timeout, self._result.done)
        return self._result.result() if self._result.done() else None

    def cancel(self) -> None:
        if self.accepted:
            wait_future(self._h, self.handle.cancel_goal_async())


def error_code(outcome) -> Optional[int]:
    return None if outcome is None else outcome.result.error_code


def statuses_of(h, action: str, sink: list):
    """Subscribes to the status of an action; `sink` collects each message as a list of status codes."""
    return h.node.create_subscription(GoalStatusArray, f'{action}/_action/status',
                                      lambda m: sink.append([s.status for s in m.status_list]), 10)
