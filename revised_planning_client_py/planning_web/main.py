"""Entry point ``planning_web``: the planning UI in the browser (http://localhost:<port>)."""

import signal
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

STOP_TIMEOUT = 5.0  # s to wait for the ROS thread at the end


def main(args=None) -> int:
    rclpy.init(args=args)
    import viser

    from revised_planning_client_py.planning_web.app import WebApp

    node = Node('planning_web')
    port = int(node.declare_parameter('port', 8080).value)
    session_args = {
        'kinematics_namespace': node.declare_parameter('kinematics_namespace', '/planning_kinematics').value,
        'action_name': node.declare_parameter('action_name', 'tesseract_get_structured_motion_plan').value,
        'conversion_service': node.declare_parameter(
            'conversion_service', '/trajectory_conversion/ros_to_tesseract').value,
        'workbench_topic': node.declare_parameter(
            'workbench_topic', '/tesseract_joint_trajectory_workbench').value,
        'monitor_namespace': node.declare_parameter('monitor_namespace', 'revised_planning_server').value,
        'executor_name': node.declare_parameter('executor_name', 'trajectory_executor').value,
        # The topic chosen in Publish Plan at start.
        'send_trajectory_topic': node.declare_parameter('send_trajectory_topic', '').value,
    }

    # No callback blocks. With several threads, the 500 joint states per second of a UR slow
    # everything else down (the first drawing of the scene took twice as long).
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    server = viser.ViserServer(host='0.0.0.0', port=port, label='Tesseract planning')
    app = WebApp(server, node, executor.create_task, **session_args)

    spinning = threading.Thread(target=executor.spin, daemon=True)
    spinning.start()
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    node.get_logger().info(f'Planning UI on http://localhost:{port}')
    try:
        app.run(lambda: not stop.is_set() and rclpy.ok())
    finally:
        server.stop()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()  # wakes the spin thread
        # It must be out of ROS before Python exits, or the process aborts.
        spinning.join(timeout=STOP_TIMEOUT)
        node.destroy_node()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
