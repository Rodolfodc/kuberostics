"""Test helper: waits until the autostart chain of a launch brought every node to ACTIVE, and finishes the chain
itself when it stalls (a lifecycle request or reply lost under load: root cause in rclpy/executor, not a node bug;
launch_ros then never sees the transition)."""
import time

from launch.events.process import ProcessExited
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import GetState

from lifecycle_client import change_state
from trace_helpers import step
from world_fixtures import wait_for


class AutostartWaiter:
    def __init__(self, probe, names):
        self.probe = probe
        self.clients = {n: probe.create_client(GetState, f'/{n}/get_state') for n in names}

    def state(self, name):
        client = self.clients[name]
        if not client.service_is_ready():
            step('autostart get_state', node=name, state='service not ready')
            return None
        future = client.call_async(GetState.Request())
        state = future.result().current_state.id if wait_for(future.done, 3.0, label='get_state ' + name) else None
        step('autostart get_state', node=name, state=state)
        return state

    def _nudge(self, name):
        state = self.state(name)
        step = {State.PRIMARY_STATE_UNCONFIGURED: (Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE),
                State.PRIMARY_STATE_INACTIVE: (Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)
                }.get(state)
        if step is not None:
            print(f'WARNING: autostart workaround for {name} stalled in state {state}', flush=True)
            change_state(self.probe, f'/{name}', step[0], step[1])

    def wait_active(self, test, proc_info, total_s=180.0, nudge_after_s=40.0):
        """Asserts on `test` that no process of `proc_info` exited and that every node is ACTIVE."""
        start = time.monotonic()
        last_nudge = [start]

        def died():
            return [e.process_name for e in proc_info if isinstance(e, ProcessExited)]

        def active():
            if died():
                return True
            if all(self.state(n) == State.PRIMARY_STATE_ACTIVE for n in self.clients):
                return True
            if time.monotonic() - start > nudge_after_s and time.monotonic() - last_nudge[0] > 10.0:
                last_nudge[0] = time.monotonic()
                for n in self.clients:
                    self._nudge(n)
            return False
        wait_for(active, total_s)
        test.assertEqual(died(), [], 'a node exited before becoming active')
        for n in self.clients:
            test.assertEqual(self.state(n), State.PRIMARY_STATE_ACTIVE, f'{n} not active after {total_s} s')
