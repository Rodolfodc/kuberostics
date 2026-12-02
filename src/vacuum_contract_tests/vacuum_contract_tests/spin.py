"""Test harness helper: one executor and one thread per party of a graph test (the node under test, the fake world,
the probe), as in production where each is its own process.

Why: a fake (action server, timers at 50 to 100 Hz) and the node under test on ONE `MultiThreadedExecutor` made the
executor spin without work for seconds while holding the GIL (measured on Lyrical, thousands of wait sets per second),
so the test measured the harness and not the node: late timers, late cancels, a fake robot that did not move.
Giving each party its own executor removes that coupling. Nothing here changes a timing budget of any test.
"""
import threading

from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor


class Party:
    """Nodes served by one executor on one thread. `threads=1` is a `SingleThreadedExecutor` (no blocking callbacks);
    more threads are for nodes with blocking callbacks (an action `execute_callback` that sleeps)."""

    def __init__(self, nodes, context=None, threads=1):
        self.nodes = list(nodes)
        self.executor = (SingleThreadedExecutor(context=context) if threads <= 1
                         else MultiThreadedExecutor(num_threads=threads, context=context))
        for node in self.nodes:
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def stop(self):
        self.executor.shutdown()
        self.thread.join(timeout=3)


class Parties:
    """Several `Party` objects, stopped together (in reverse order of creation)."""

    def __init__(self):
        self._parties = []

    def serve(self, nodes, context=None, threads=1):
        party = Party(nodes, context=context, threads=threads)
        self._parties.append(party)
        return party

    def stop(self):
        for party in reversed(self._parties):
            party.stop()
        self._parties = []
