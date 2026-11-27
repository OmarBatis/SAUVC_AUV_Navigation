import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64, String
import time

SEARCH = 'SEARCH'
FORWARD_SEARCH = 'FORWARD_SEARCH'
APPROACH = 'APPROACH'
DOWN_APPROACH = 'DOWN_APPROACH'
DROP_1 = 'DROP_1'
RISE_1 = 'RISE_1'
DROP_2 = 'DROP_2'
RISE_2 = 'RISE_2'
REACHED = 'REACHED'


class DrumNode(Node):
    def __init__(self):
        super().__init__('drum_node')

        self.cb_group = ReentrantCallbackGroup()

        self.srv = self.create_service(
            Trigger,
            'drum_task',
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
        self.switch_pub = self.create_publisher(String, 'camera_switch', 10)
        self.depth_cmd_pub = self.create_publisher(Float64, 'cmd_depth', 10)

        self.is_active = False
        self.current_depth = 0.0
        self.last_detections = None
        self.detections_fresh = False
        self.call_count = 0

        self.IMG_W = 800.0
        self.IMG_H = 600.0

        self.get_logger().info('Drum Node ready.')

    def depth_callback(self, msg):
        self.current_depth = msg.data

    def detection_callback(self, msg):
        if self.is_active:
            self.last_detections = msg
            self.detections_fresh = True

    def _switch_camera(self, camera_name):
        msg = String()
        msg.data = camera_name
        self.switch_pub.publish(msg)

    def _publish_depth(self, depth):
        msg = Float64()
        msg.data = depth
        self.depth_cmd_pub.publish(msg)

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _find_blue_drum(self):
        if not self.detections_fresh or self.last_detections is None:
            return None

        self.detections_fresh = False

        best = None
        best_size = 0.0

        for det in self.last_detections.detections:
            if not det.results:
                continue

            class_id = det.results[0].hypothesis.class_id.lower().replace(' ', '_')

            if class_id in ('blue_drum', 'blue_pail'):
                size = det.bbox.size_x * det.bbox.size_y
                if size > best_size:
                    best = det
                    best_size = size

        return best

    def task_callback(self, request, response):
        self.call_count += 1
        invocation = self.call_count

        if invocation == 1:
            self.get_logger().info('Drum Task 1: place ball in blue drum.')
        else:
            self.get_logger().info('Drum Task 2: retrieve ball from blue drum.')

        self.is_active = True
        self.last_detections = None
        self.detections_fresh = False

        self._switch_camera('front')

        state = SEARCH
        timeout = 140.0
        start_time = time.time()
        phase_start = time.time()

        loop_hz = 10.0
        dt = 1.0 / loop_hz

        target_depth = 0.5
        current_cmd_depth = self.current_depth if self.current_depth > 0.0 else 0.5

        centered_frames = 0
        large_blue_frames = 0

        scan_start = time.time()
        scan_duration = 7.5
        forward_search_duration = 3.0

        smooth_x = 0.0
        smooth_y = 0.0
        smooth_wz = 0.0

        drop_state = DROP_1 if invocation == 1 else DROP_2
        rise_state = RISE_1 if invocation == 1 else RISE_2

        while rclpy.ok():
            if time.time() - start_time > timeout:
                self.get_logger().warn('Drum task timed out.')
                break

            if state == REACHED:
                break

            max_depth_rate = 0.07
            if target_depth > current_cmd_depth:
                current_cmd_depth = min(target_depth, current_cmd_depth + max_depth_rate * dt)
            elif target_depth < current_cmd_depth:
                current_cmd_depth = max(target_depth, current_cmd_depth - max_depth_rate * dt)

            self._publish_depth(current_cmd_depth)

            blue_drum = self._find_blue_drum()
            cmd = Twist()

            if state == SEARCH:
                target_depth = 0.5

                if blue_drum is not None:
                    self.get_logger().info('Blue drum detected — switching to APPROACH.')
                    state = APPROACH
                    large_blue_frames = 0
                else:
                    cmd.angular.z = 0.35
                    cmd.linear.x = 0.0

                    if time.time() - scan_start > scan_duration:
                        self.get_logger().info('Full scan done, moving forward to search new area.')
                        state = FORWARD_SEARCH
                        phase_start = time.time()

            elif state == FORWARD_SEARCH:
                if blue_drum is not None:
                    self.get_logger().info('Blue drum found during forward search — APPROACH.')
                    state = APPROACH
                    large_blue_frames = 0
                else:
                    cmd.linear.x = 0.35
                    cmd.angular.z = 0.0

                    if time.time() - phase_start > forward_search_duration:
                        self.get_logger().info('Forward search done, scanning again.')
                        state = SEARCH
                        scan_start = time.time()

            elif state == APPROACH:
                target_depth = 0.5

                if blue_drum is None:
                    cmd.linear.x = 0.05
                    cmd.angular.z = 0.30
                else:
                    error_x = blue_drum.bbox.center.position.x - self.IMG_W / 2.0

                    cmd.linear.x = 0.45
                    cmd.linear.y = -0.0018 * error_x
                    cmd.angular.z = -0.0018 * error_x

                    cmd.linear.y = max(-0.35, min(0.35, cmd.linear.y))
                    cmd.angular.z = max(-0.45, min(0.45, cmd.angular.z))

                    if blue_drum.bbox.size_x > 240.0:
                        large_blue_frames += 1
                    else:
                        large_blue_frames = 0

                    if large_blue_frames >= 5:
                        self.get_logger().info('Close to blue drum — switching to down camera.')
                        self._switch_camera('down')
                        state = DOWN_APPROACH
                        centered_frames = 0
                        phase_start = time.time()

            elif state == DOWN_APPROACH:
                target_depth = 0.45

                if blue_drum is None:
                    cmd.linear.x = 0.15
                    cmd.linear.y = 0.0
                    cmd.angular.z = 0.0
                    centered_frames = 0
                else:
                    error_x = blue_drum.bbox.center.position.x - self.IMG_W / 2.0
                    error_y = blue_drum.bbox.center.position.y - self.IMG_H / 2.0

                    cmd.linear.x = -0.0006 * error_y
                    cmd.linear.y = -0.0006 * error_x
                    cmd.angular.z = 0.0

                    cmd.linear.x = max(-0.15, min(0.15, cmd.linear.x))
                    cmd.linear.y = max(-0.15, min(0.15, cmd.linear.y))

                    if abs(error_x) < 30.0 and abs(error_y) < 30.0:
                        centered_frames += 1
                    else:
                        centered_frames = 0

                    if centered_frames >= 15:
                        action = 'placing ball' if invocation == 1 else 'retrieving ball'
                        self.get_logger().info(f'Blue drum centered — {action}.')
                        state = drop_state
                        phase_start = time.time()

            elif state == DROP_1:
                target_depth = 0.65

                if blue_drum is not None:
                    error_x = blue_drum.bbox.center.position.x - self.IMG_W / 2.0
                    error_y = blue_drum.bbox.center.position.y - self.IMG_H / 2.0
                    cmd.linear.x = max(-0.12, min(0.12, -0.0005 * error_y))
                    cmd.linear.y = max(-0.12, min(0.12, -0.0005 * error_x))

                if time.time() - phase_start > 5.0:
                    self.get_logger().info('Ball placed. Rising.')
                    state = RISE_1
                    phase_start = time.time()

            elif state == RISE_1:
                target_depth = 0.45

                if time.time() - phase_start > 5.0:
                    self.get_logger().info('Drum task 1 complete.')
                    self._switch_camera('front')
                    state = REACHED

            elif state == DROP_2:
                target_depth = 0.65

                if blue_drum is not None:
                    error_x = blue_drum.bbox.center.position.x - self.IMG_W / 2.0
                    error_y = blue_drum.bbox.center.position.y - self.IMG_H / 2.0
                    cmd.linear.x = max(-0.12, min(0.12, -0.0005 * error_y))
                    cmd.linear.y = max(-0.12, min(0.12, -0.0005 * error_x))

                if time.time() - phase_start > 5.0:
                    self.get_logger().info('Ball retrieved. Rising.')
                    state = RISE_2
                    phase_start = time.time()

            elif state == RISE_2:
                target_depth = 0.45

                if time.time() - phase_start > 5.0:
                    self.get_logger().info('Drum task 2 complete.')
                    self._switch_camera('front')
                    state = REACHED

            alpha = 0.25
            smooth_x = alpha * cmd.linear.x + (1.0 - alpha) * smooth_x
            smooth_y = alpha * cmd.linear.y + (1.0 - alpha) * smooth_y
            smooth_wz = alpha * cmd.angular.z + (1.0 - alpha) * smooth_wz

            cmd.linear.x = smooth_x
            cmd.linear.y = smooth_y
            cmd.angular.z = smooth_wz

            self.cmd_pub.publish(cmd)
            time.sleep(dt)

        self._stop()
        self._switch_camera('front')
        self.is_active = False

        response.success = state == REACHED
        response.message = (
            f'Drum task invocation {invocation} completed.'
            if response.success else
            f'Drum task invocation {invocation} failed or timed out.'
        )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = DrumNode()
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