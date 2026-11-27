import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
import time

# ─── States ───────────────────────────────────────────────────────────────────
SEARCH   = 'SEARCH'     # Spinning to find the gate
APPROACH = 'APPROACH'   # Gate found, centering and moving forward
PASSING  = 'PASSING'    # Gate very close, punching through
DONE     = 'DONE'


class MainGateNode(Node):
    def __init__(self):
        super().__init__('main_gate_node')

        self.declare_parameter('is_qualifying', False)
        self.is_qualifying = self.get_parameter('is_qualifying').value

        self.cb_group = ReentrantCallbackGroup()

        # Service
        self.srv = self.create_service(
            Trigger,
            'main_gate_task',
            self.task_callback,
            callback_group=self.cb_group
        )

        # Subscriptions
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

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.depth_cmd_pub = self.create_publisher(Float64, 'cmd_depth', 10)

        # State
        self.is_active      = False
        self.current_depth  = 0.0
        self.last_detections = None      # Most recent Detection2DArray
        self.detections_fresh = False    # True only until we consume it
        self.pass_count     = 0          # Track number of times passed

        # Camera: 800 × 600
        self.IMG_W  = 800.0
        self.IMG_H  = 600.0

        # Detection-rate diagnostics
        self._det_count = 0
        self._det_window_start = time.time()

        self.get_logger().info('Main Gate Node ready.')

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def depth_callback(self, msg):
        self.current_depth = msg.data

    def detection_callback(self, msg):
        if self.is_active:
            self.last_detections  = msg
            self.detections_fresh = True
            # Track detection rate
            self._det_count += 1
            now = time.time()
            if now - self._det_window_start >= 2.0:
                rate = self._det_count / (now - self._det_window_start)
                self.get_logger().info(f'[DIAG] detection rate: {rate:.1f} Hz')
                self._det_count = 0
                self._det_window_start = now

    # ── Task ───────────────────────────────────────────────────────────────────

    def task_callback(self, request, response):
        self.get_logger().info('Gate Task started.')
        self.is_active       = True
        self.last_detections = None
        self.detections_fresh = False

        state      = SEARCH
        timeout    = 90.0          # seconds
        start_time = time.time()
        LOOP_HZ    = 10.0
        dt         = 1.0 / LOOP_HZ

        target_depth = self.current_depth
        current_cmd_depth = self.current_depth

        last_error_x = 0.0
        last_size_x  = 0.0

        while rclpy.ok():
            # ── Depth Control ────────────────────────────────────────────────
            max_depth_rate = 0.05  # Very gradual depth adjustment
            if target_depth > current_cmd_depth:
                current_cmd_depth = min(target_depth, current_cmd_depth + max_depth_rate * dt)
            elif target_depth < current_cmd_depth:
                current_cmd_depth = max(target_depth, current_cmd_depth - max_depth_rate * dt)

            depth_msg = Float64()
            depth_msg.data = current_cmd_depth
            self.depth_cmd_pub.publish(depth_msg)

            # ── Timeout ──────────────────────────────────────────────────────
            if time.time() - start_time > timeout:
                self.get_logger().warn('Gate Task timed out.')
                break

            if state == DONE:
                break

            # ── Consume latest detections once per loop ───────────────────────
            gate = None
            flares = []
            if self.detections_fresh:
                self.detections_fresh = False
                for det in self.last_detections.detections:
                    raw_class_id = det.results[0].hypothesis.class_id if det.results else ""
                    class_id = raw_class_id.lower()
                    if class_id == 'gate':
                        gate = det
                    elif 'flare' in class_id:
                        flares.append(det)

            # Find the most critical flare to avoid (largest size and close enough)
            critical_flare = None
            max_flare_size = 0.0
            AVOID_THRESHOLD_SIZE = 80.0  # Size above which we need to avoid it
            for f in flares:
                size = max(f.bbox.size_x, f.bbox.size_y)
                is_near_middle = abs(f.bbox.center.position.x - (self.IMG_W / 2.0)) < 200.0
                if size > AVOID_THRESHOLD_SIZE and size > max_flare_size and is_near_middle:
                    max_flare_size = size
                    critical_flare = f

            avoid_y = 0.0
            avoid_forward_scale = 1.0   # 1.0 = full forward speed, 0.0 = stop forward
            if critical_flare is not None:
                flare_error_x = critical_flare.bbox.center.position.x - (self.IMG_W / 2.0)
                # If flare is on the right, strafe left (positive). If on the left, strafe right (negative)
                direction = 1.0 if flare_error_x >= 0 else -1.0

                # Proportional avoidance speed based on flare size (stronger than before)
                avoid_speed = 0.006 * max_flare_size
                avoid_speed = min(0.8, max(0.3, avoid_speed))

                avoid_y = direction * avoid_speed

                # CRITICAL: cut forward speed as the flare gets closer/bigger, so the
                # robot actually moves sideways to clear it instead of plowing into it.
                # At size 80 -> ~full speed; at size 200+ -> near zero forward.
                avoid_forward_scale = max(0.0, min(1.0, (200.0 - max_flare_size) / 120.0))

                self.get_logger().info(
                    f'Avoiding flare (size: {max_flare_size:.1f})! Strafe: {avoid_y:.2f}, fwd_scale: {avoid_forward_scale:.2f}',
                    throttle_duration_sec=1.5)

            cmd = Twist()

            # ── FSM ──────────────────────────────────────────────────────────
            if state == SEARCH:
                # Stay at the initial depth to avoid drum below
                target_depth = self.current_depth
                if gate is not None:
                    self.get_logger().info('Gate detected — switching to APPROACH.')
                    state = APPROACH
                else:
                    cmd.linear.x = 0.0
                    cmd.linear.y = 0.0 
                    cmd.angular.z = 0.3  # Spin in place to find the gate

            elif state == APPROACH:
                # Gradually lower to appropriate height for the gate
                target_depth = 0.8
                
                if gate is None:
                    # Robust Passing Check: if we were centered and it was large, we likely passed it
                    if abs(last_error_x) < 80 and last_size_x > 400:
                        self.get_logger().info('Gate was centered and disappeared — assuming passed.')
                        state = PASSING
                    else:
                        # Otherwise, keep moving forward to reacquire or reach it
                        if critical_flare is not None:
                            cmd.linear.x = 0.7 * avoid_forward_scale
                            cmd.linear.y = avoid_y
                        else:
                            cmd.linear.x = 0.7
                            cmd.linear.y = -0.002 * last_error_x
                        cmd.angular.z = 0.0
                else:
                    error_x = gate.bbox.center.position.x - (self.IMG_W / 2.0)
                    last_error_x = error_x
                    last_size_x = gate.bbox.size_x

                    if critical_flare is not None:
                        cmd.linear.y = avoid_y
                    else:
                        cmd.linear.y = -0.003 * error_x

                    # Orient the robot to face the gate
                    cmd.angular.z = -0.002 * error_x
                    cmd.linear.x  = 1.2 * avoid_forward_scale if critical_flare is not None else 1.2
                    
                    # If it's extremely close, transition to PASSING anyway
                    if gate.bbox.size_x > 600 and abs(error_x) < 50:
                        state = PASSING

            elif state == PASSING:
                if self.is_qualifying:
                    if self.pass_count == 0:
                        # First pass qualifying
                        cmd.linear.x = 0.8
                        self.cmd_pub.publish(cmd)
                        time.sleep(7.0) # move forward through the gate
                        
                        self.get_logger().info('Spinning 180 degrees...')
                        cmd.linear.x = 0.0
                        cmd.angular.z = 0.5
                        self.cmd_pub.publish(cmd)
                        time.sleep(7.3) # Spin ~180 degrees
                        
                        cmd.angular.z = 0.0
                        self.cmd_pub.publish(cmd)
                    elif self.pass_count == 1:
                        # Second pass qualifying
                        cmd.linear.x = 0.8
                        self.cmd_pub.publish(cmd)
                        time.sleep(15.0) # move forward to start
                        
                        cmd.linear.x = 0.0
                        self.cmd_pub.publish(cmd)
                else:
                    # Original logic
                    cmd.linear.x = 0.8
                    self.cmd_pub.publish(cmd)
                    
                    if self.pass_count == 0:
                        sleep_duration = 5.5
                    elif self.pass_count == 1:
                        sleep_duration = 9.5
                    else:
                        sleep_duration = 5.5
                        
                    time.sleep(sleep_duration)
                    
                self.pass_count += 1
                
                self.get_logger().info('Gate passed!')
                state = DONE
                continue

            # ── APPROACH diagnostics (once per second) ───────────────────────
            if state == APPROACH:
                cf_size = max(critical_flare.bbox.size_x, critical_flare.bbox.size_y) if critical_flare is not None else 0.0
                self.get_logger().info(
                    f'[DIAG] APPROACH gate_seen={gate is not None} '
                    f'last_err_x={last_error_x:.0f} last_size_x={last_size_x:.0f} '
                    f'crit_flare={cf_size:.0f} | cmd vx={cmd.linear.x:.2f} '
                    f'vy={cmd.linear.y:.2f} wz={cmd.angular.z:.2f}',
                    throttle_duration_sec=1.0)

            self.cmd_pub.publish(cmd)
            time.sleep(dt)

        # Stop
        self.cmd_pub.publish(Twist())
        self.is_active = False

        response.success = (state == DONE)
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