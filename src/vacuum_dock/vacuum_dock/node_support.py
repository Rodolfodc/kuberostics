"""Glue shared by the lifecycle nodes of vacuum_dock."""
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# The QoS of the charging-base topics (contract profile ia368ii): reliable, volatile, depth 1.
QOS_IA368II = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


def spin(node_factory, args=None) -> None:
    rclpy.init(args=args)
    node = node_factory()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        try:
            node.destroy_node()
        except Exception:                      # noqa: B902 - the context may already be invalid after SIGINT
            pass
        rclpy.try_shutdown()


def diagnostic(node, name: str, values: dict, level_ok: bool = True):
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    status = DiagnosticStatus(name=name, hardware_id='vacuum',
                              level=DiagnosticStatus.OK if level_ok else DiagnosticStatus.WARN,
                              message=str(values.get('state', values.get('beam', ''))),
                              values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])
    array = DiagnosticArray(status=[status])
    array.header.stamp = node.get_clock().now().to_msg()
    return array
