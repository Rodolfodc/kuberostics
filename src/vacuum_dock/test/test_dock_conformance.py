"""The conformance checks of spec 012 against the stub strategy, through the same code as `dock_strategy_check`.
Needs the installed package and ROS (no simulator). `opennav` runs the stock server in the fake kinematic world with a
fake `NavigateToPose`. Requirements: 012-R15, R74, R78."""
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs')


def installed() -> bool:
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('vacuum_dock')
        return True
    except Exception:               # noqa: B902
        return False


@pytest.mark.skipif(not installed(), reason='vacuum_dock is not installed (run through colcon)')
def test_012_R74_the_stub_strategy_passes_every_implemented_check():
    from vacuum_dock.conformance import run_checks
    results = run_checks('stub')
    lines = [r.line() for r in results]
    assert results and all(r.ok for r in results), '\n'.join(lines)
    assert {r.id for r in results} >= {'C01', 'C02', 'C03', 'C04', 'C05', 'C10', 'C11', 'C13b', 'C14', 'C20', 'C26'}


@pytest.mark.skipif(not installed(), reason='vacuum_dock is not installed (run through colcon)')
def test_012_R09_R11_R12_the_stock_server_docks_and_undocks_in_the_fake_world():
    from vacuum_dock.conformance import KNOWN_STOCK_FINDINGS, run_checks
    results = run_checks('opennav')
    lines = [r.line() for r in results]
    unexpected = [r for r in results if not r.ok and (r.id, r.checked) not in KNOWN_STOCK_FINDINGS]
    assert results and not unexpected, '\n'.join(lines)
    assert {r.id for r in results} == {'C01', 'C02', 'C03', 'C04', 'C05', 'C06', 'C07', 'C08', 'C09', 'C10', 'C10b', 'C11',
                                       'C12', 'C13', 'C13a', 'C13b', 'C14', 'C17', 'C20', 'C21', 'C22', 'C23', 'C26'}
