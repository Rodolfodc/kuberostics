"""Warm-up of the request path of a fake action server, shared by the supervisor node tests (not a test module)."""
import time

from rclpy.callback_groups import ReentrantCallbackGroup


def wait_for(predicate, timeout=30.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def warm_action(node, name, per_try_s=2.0, timeout=30.0):
    """Proves the request path of an action server for this process before the first real goal.

    `server_is_ready()` only says that the client has discovered the five endpoints; on Lyrical the first request
    sent right after a server appears can still be lost, and the supervisor sends a goal exactly once. The probe
    is a `cancel_goal` request for an unknown goal id (answered with ERROR_UNKNOWN_GOAL_ID, no side effect, it
    cancels nothing); it is resent until answered. Test-side only: production sends once, the orchestrator repeats
    the mode every 0.2 s.
    """
    from action_msgs.msg import GoalInfo
    from action_msgs.srv import CancelGoal
    from unique_identifier_msgs.msg import UUID
    client = node.create_client(CancelGoal, f'{name}/_action/cancel_goal', callback_group=ReentrantCallbackGroup())
    try:
        assert wait_for(client.service_is_ready, timeout), f'{name} cancel service not discovered'
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            request = CancelGoal.Request()
            request.goal_info = GoalInfo(goal_id=UUID(uuid=[1] * 16))     # non-zero id: never "cancel all"
            if wait_for(client.call_async(request).done, per_try_s):
                return
        raise AssertionError(f'{name} did not answer the warm-up request')
    finally:
        node.destroy_client(client)
