"""The conformance checks of spec 012 against the stub strategy, through the same code as `dock_strategy_check`.
Needs the installed package and ROS (no simulator). `opennav` is not run here: it needs the fake Nav2 and the fake
kinematic world (T1206, T1216), listed as remaining work. Requirements: 012-R15, R74, R78."""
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
    assert {r.id for r in results} >= {'C02', 'C05', 'C10', 'C11', 'C13b', 'C20'}
