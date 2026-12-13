'''Copyright (c) 2026 Acada Robotics and Can Altineller

The executor a node spins on: rclpy's events executor, unless the node's parameter
events_executor is false (then rclpy's default, the single threaded one). The events
executor runs the same callbacks for a fraction of the CPU: on duckiebot carpet_driver
went from 51% of a core to 14% (IMU 50 Hz, odometry 32 Hz, tag fixes 10 Hz).

    ex = executor_for(node)
    ex.spin()
'''
import rclpy.executors


def executor_for(node):
    ex = None
    if node.declare_parameter('events_executor', True).value:
        try:
            from rclpy.experimental import EventsExecutor
            ex = EventsExecutor()
        except ImportError:
            node.get_logger().warn('no rclpy EventsExecutor here: the default executor')
    ex = ex or rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    return ex
