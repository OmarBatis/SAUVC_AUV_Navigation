import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
import time

SEARCH = 'SEARCH'
APPROACH = 'APPROACH'
PASSING = 'PASSING'
POST_GATE_FORWARD = 'POST_GATE_FORWARD'
DONE = 'DONE'


class MainGateNode(Node):
    def __init__(self):
        super().__init__('main_gate_node')

        self.cb_group = ReentrantCallbackGroup()

        self.srv = self.create_service(
            Trigger,
            'main_gate_task',
            self.task_callback,
            callback_group=self.cb_group
        )

        self.detection_sub = self.create_subscription(
            Detection2DArray,
            'detections',
            self.detection_callback,
            10,
            callback_group=self.cb_group
        )

        self.depth_sub = self.create_subscription(
            Float64,
            '/depth_sensor',
            self.depth_callback,
            10,
            callback_group=self.cb_group
        )

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.depth_cmd_pub = self.create_publisher(Float64, 'cmd_depth', 10)

        self.is_active = False
        self.current_depth = 0.0
        self.last_detections = None
        self.detections_fresh = False
        self.pass_count = 0

        self.IMG_W = 800.0
        self.IMG_H = 600.0

        self.get_logger().info('Main Gate Node ready.')

    def depth_callback(self, msg):
        self.current_depth = msg.data

    def detection_callback(self, msg):
        if self.is_active:
            self.last_detections = msg
            self.detections_fresh = True

    def _publish_depth(self, depth):
        msg = Float64()
        msg.data = depth
        self.depth_cmd_pub.publish(msg)

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def task_callback(self, request, response):
        self.get_logger().info('Gate Task started.')

        self.is_active = True
        self.last_detections = None
        self.detections_fresh = False

        state = SEARCH
        timeout = 100.0
        start_time = time.time()
        loop_hz = 10.0
        dt = 1.0 / loop_hz

        target_depth = 0.8
        current_cmd_depth = self.current_depth if self.current_depth > 0.0 else 0.8

        last_error_x = 0.0
        last_size_x = 0.0
        phase_start = time.time()

        while rclpy.ok():
            if time.time() - start_time > timeout:
                self.get_logger().warn('Gate Task timed out.')
                break

            if state == DONE:
                break

            max_depth_rate = 0.08
            if target_depth > current_cmd_depth:
                current_cmd_depth = min(target_depth, current_cmd_depth + max_depth_rate * dt)
            elif target_depth < current_cmd_depth:
                current_cmd_depth = max(target_depth, current_cmd_depth - max_depth_rate * dt)

            self._publish_depth(current_cmd_depth)

            gate = None
            flares = []

            if self.detections_fresh and self.last_detections is not None:
                self.detections_fresh = False

                for det in self.last_detections.detections:
                    if not det.results:
                        continue

                    class_id = det.results[0].hypothesis.class_id.lower().replace(' ', '_')

                    if class_id == 'gate':
                        gate = det
                    elif 'flare' in class_id:
                        flares.append(det)

            critical_flare = None
            max_flare_size = 0.0

            for f in flares:
                size = max(f.bbox.size_x, f.bbox.size_y)
                near_center = abs(f.bbox.center.position.x - self.IMG_W / 2.0) < 220.0

                if size > 90.0 and size > max_flare_size and near_center:
                    max_flare_size = size
                    critical_flare = f

            avoid_y = 0.0
            avoid_forward_scale = 1.0

            if critical_flare is not None:
                flare_error_x = critical_flare.bbox.center.position.x - self.IMG_W / 2.0
                direction = 1.0 if flare_error_x >= 0 else -1.0
                avoid_y = direction * min(0.8, max(0.25, 0.004 * max_flare_size))
                avoid_forward_scale = max(0.0, min(1.0, (220.0 - max_flare_size) / 130.0))

            cmd = Twist()

            if state == SEARCH:
                if gate is not None:
                    self.get_logger().info('Gate detected — switching to APPROACH.')
                    state = APPROACH
                else:
                    cmd.angular.z = 0.35

            elif state == APPROACH:
                target_depth = 0.8

                if gate is None:
                    if abs(last_error_x) < 90.0 and last_size_x > 380.0:
                        self.get_logger().info('Gate disappeared after being close — switching to PASSING.')
                        state = PASSING
                        phase_start = time.time()
                    else:
                        cmd.linear.x = 0.45 * avoid_forward_scale
                        cmd.linear.y = avoid_y if critical_flare else -0.002 * last_error_x
                else:
                    error_x = gate.bbox.center.position.x - self.IMG_W / 2.0
                    last_error_x = error_x
                    last_size_x = gate.bbox.size_x

                    cmd.linear.x = 0.8 * avoid_forward_scale
                    cmd.linear.y = avoid_y if critical_flare else -0.0025 * error_x
                    cmd.angular.z = -0.0015 * error_x

                    if gate.bbox.size_x > 550.0 and abs(error_x) < 80.0:
                        self.get_logger().info('Gate close and centered — switching to PASSING.')
                        state = PASSING
                        phase_start = time.time()

            elif state == PASSING:
                cmd.linear.x = 0.75
                cmd.linear.y = 0.0
                cmd.angular.z = 0.0

                if time.time() - phase_start > 5.0:
                    self.get_logger().info('Gate crossed. Moving forward to clear gate area.')
                    state = POST_GATE_FORWARD
                    phase_start = time.time()

            elif state == POST_GATE_FORWARD:
                cmd.linear.x = 0.45
                cmd.linear.y = 0.0
                cmd.angular.z = 0.0

                if time.time() - phase_start > 2.5:
                    self.get_logger().info('Post-gate positioning complete.')
                    state = DONE

            self.cmd_pub.publish(cmd)
            time.sleep(dt)

        self._stop()
        self.is_active = False

        if state == DONE:
            self.pass_count += 1

        response.success = state == DONE
        response.message = (
            'Gate task completed successfully.'
            if response.success else
            'Gate task failed or timed out.'
        )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MainGateNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()