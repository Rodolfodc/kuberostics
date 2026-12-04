"""Pure tests of ExploreClientKeeper (the explore client recovery, no ROS): a server that stays 'not ready' is
rediscovered by recreating the client; after a bounded number of recreations the exploration is given up."""
from vacuum_supervisor.explore_client_keeper import GAVE_UP, READY, WAITING, ExploreClientKeeper


class FakeClient:
    def __init__(self, ready=False):
        self.ready = ready
        self.destroyed = False

    def server_is_ready(self):
        return self.ready

    def destroy(self):
        self.destroyed = True


class Log:
    def __init__(self):
        self.lines = []

    def warning(self, m): self.lines.append(('warning', m))
    def info(self, m): self.lines.append(('info', m))
    def error(self, m): self.lines.append(('error', m))

    def of(self, level):
        return [m for lv, m in self.lines if lv == level]


def make(recreate_s=10.0, max_recreates=6):
    clients = [FakeClient()]
    log = Log()

    def factory():
        clients.append(FakeClient())
        return clients[-1]
    keeper = ExploreClientKeeper(clients[0], factory, recreate_s, max_recreates, log)
    return keeper, clients, log


def test_005_R34_not_ready_warning_is_throttled_to_one_per_period():
    keeper, _, log = make(recreate_s=1000.0)
    for i in range(100):                                  # 20 s at 5 Hz
        keeper.poll(i * 0.2)
    assert 3 <= len(log.of('warning')) <= 5, log.of('warning')


def test_005_R34_ready_client_is_ready_and_nothing_is_recreated():
    keeper, clients, _ = make()
    clients[0].ready = True
    assert keeper.poll(0.0) == READY
    assert len(clients) == 1


def test_005_R34_client_is_recreated_after_the_threshold_with_an_info_log():
    keeper, clients, log = make(recreate_s=10.0)
    assert keeper.poll(0.0) == WAITING
    assert keeper.poll(9.9) == WAITING
    assert len(clients) == 1
    assert keeper.poll(10.0) == WAITING
    assert len(clients) == 2 and clients[0].destroyed
    assert keeper.client is clients[1]
    assert log.of('info') == ['explore client recreated (server not ready for 10 s)']


def test_005_R34_at_most_one_recreation_per_interval():
    keeper, clients, _ = make(recreate_s=10.0)
    keeper.poll(0.0)
    for t in (10.0, 10.2, 15.0, 19.9):
        keeper.poll(t)
    assert len(clients) == 2
    keeper.poll(20.0)
    assert len(clients) == 3


def test_005_R34_gives_up_after_max_recreates_failed_recreations():
    keeper, clients, log = make(recreate_s=10.0, max_recreates=2)
    keeper.poll(0.0)
    assert keeper.poll(10.0) == WAITING
    assert keeper.poll(20.0) == WAITING
    assert len(clients) == 3                              # original + 2 recreations
    assert keeper.poll(30.0) == GAVE_UP
    assert len(clients) == 3
    assert len(log.of('error')) == 1 and 'giving up' in log.of('error')[0]


def test_005_R34_a_client_that_becomes_ready_resets_the_counters():
    keeper, clients, _ = make(recreate_s=10.0, max_recreates=2)
    keeper.poll(0.0)
    keeper.poll(10.0)
    clients[1].ready = True
    assert keeper.poll(11.0) == READY
    clients[1].ready = False
    keeper.poll(100.0)                                    # a new wait starts here, with a fresh count
    keeper.poll(110.0)
    assert keeper.poll(120.0) == WAITING                  # 2nd recreation of the new wait, not a give up
    assert keeper.poll(130.0) == GAVE_UP


def test_005_R34_reset_forgets_the_wait():
    keeper, clients, _ = make(recreate_s=10.0)
    keeper.poll(0.0)
    keeper.reset()
    keeper.poll(50.0)                                     # a new wait starts at 50
    assert len(clients) == 1
    keeper.poll(60.0)
    assert len(clients) == 2
