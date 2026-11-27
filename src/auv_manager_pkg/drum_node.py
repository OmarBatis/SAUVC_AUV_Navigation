import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64, String
import time

SEARCH        = 'SEARCH'         # Spinning to find the blue drum
APPROACH      = 'APPROACH'       # Blue drum detected -> centering and advancing
DOWN_APPROACH = 'DOWN_APPROACH'  # Close to drums -> switch to down camera and center
DROP_1        = 'DROP_1'         # First invocation: lower to place ball
RISE_1        = 'RISE_1'         # First invocation: rise after placing ball
DROP_2        = 'DROP_2'         # Second invocation: lower to retrieve ball
RISE_2        = 'RISE_2'         # Second invocation: rise after retrieving ball
REACHED       = 'REACHED'        # Sub-task complete -> return to orchestrator


class DrumNode(Node):
    def __init__(self):
        super().__init__('drum_node')

        self.cb_group = ReentrantCallbackGroup()

        # Service
        self.srv = self.create_service(
            Trigger,
            'drum_task',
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

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.switch_pub = self.create_publisher(String, 'camera_switch', 10)
        self.depth_cmd_pub = self.create_publisher(Float64, 'cmd_depth', 10)

        # State
        self.is_active       = False
        self.current_depth   = 0.0
        self.last_detections = None
        self.detections_fresh = False
        self.call_count      = 0   # Incremented each time task_callback is called

        # Camera: 800 × 600
        self.IMG_W = 800.0
        self.IMG_H = 600.0

        self.get_logger().info('Drum Node ready.')

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def depth_callback(self, msg):
        self.current_depth = msg.data

    def detection_callback(self, msg):
        if self.is_active:
            self.last_detections  = msg
            self.detections_fresh = True

    # ── Task ───────────────────────────────────────────────────────────────────

    def task_callback(self, request, response):
        self.call_count += 1
        invocation = self.call_count   # 1 = place ball, 2 = retrieve ball

        if invocation == 1:
            self.get_logger().info('Drum Task (Invocation 1): Searching for blue drum to place ball.')
        else:
            self.get_logger().info(f'Drum Task (Invocation {invocation}): Searching for blue drum to retrieve ball.')

        self.is_active        = True
        self.last_detections  = None
        self.detections_fresh = False

        # Make sure YOLO starts on front camera
        msg = String()
        msg.data = 'front'
        self.switch_pub.publish(msg)

        state      = SEARCH
        target_depth = 0.4
        current_cmd_depth = 0.4
        phase_start = time.time()
        blue_pail_count = 0
        centered_frames = 0
        large_blue_pail_frames = 0
        timeout    = 120.0
        start_time = time.time()
        LOOP_HZ    = 10.0
        dt         = 1.0 / LOOP_HZ
        smooth_cmd_x = 0.0
        smooth_cmd_y = 0.0

        while rclpy.ok():
            # ── Timeout ──────────────────────────────────────────────────────
            if time.time() - start_time > timeout:
                self.get_logger().warn('Drum Task timed out.')
                break

            if state == REACHED:
                break

            self.get_logger().info(f'--- Current Phase: {state} ---', throttle_duration_sec=2.0)

            # Rate-limit depth commands inside drum task to keep it smooth
            max_depth_rate = 0.05  # m/s
            if target_depth > current_cmd_depth:
                current_cmd_depth = min(target_depth, current_cmd_depth + max_depth_rate * dt)
            elif target_depth < current_cmd_depth:
                current_cmd_depth = max(target_depth, current_cmd_depth - max_depth_rate * dt)
                
            depth_msg = Float64()
            depth_msg.data = current_cmd_depth
            self.depth_cmd_pub.publish(depth_msg)

            # ── Consume latest detections ───────────────────────
            blue_pail = None
            if self.detections_fresh and self.last_detections is not None:
                self.detections_fresh = False
                for det in self.last_detections.detections:
                    if det.results:
                        det_class_id = det.results[0].hypothesis.class_id.lower().replace(' ', '_')
                        if det_class_id in ('blue_drum', 'blue_pail'):
                            blue_pail = det
            
            cmd = Twist()

            # ── FSM ──────────────────────────────────────────────────────────
            # Determine which drop/rise pair to use based on invocation number.
            # Invocation 1 => DROP_1 / RISE_1  (place ball)
            # Invocation 2+ => DROP_2 / RISE_2 (retrieve ball)
            drop_state = DROP_1 if invocation == 1 else DROP_2
            rise_state = RISE_1 if invocation == 1 else RISE_2

            if blue_pail is not None:
                blue_pail_count += 1
            else:
                blue_pail_count = 0

            # Global Override: If blue pail is sustained, go to APPROACH
            if blue_pail_count >= 10 and state == SEARCH:
                state = APPROACH

            if state == SEARCH:
                if blue_pail is not None:
                    self.get_logger().info('Blue pail detected — switching to APPROACH.')
                    state = APPROACH
                else:
                    # Spin in place until we find it
                    cmd.angular.z = 0.4
                    cmd.linear.x = 0.0

            elif state == APPROACH:
                if blue_pail is None:
                    # Lost sight — stop and spin to reacquire
                    cmd.linear.x = 0.0
                    cmd.angular.z = 0.3
                else:
                    error_x = blue_pail.bbox.center.position.x - (self.IMG_W / 2.0)
                    
                    # Simultaneous move, turn, and strafe - slower forward and horizontal adjustments
                    cmd.linear.x  = 0.6             # Move forward
                    cmd.linear.y  = -0.005 * error_x # Strafe to center
                    
                    if blue_pail.bbox.size_x > 250:
                        large_blue_pail_frames += 1
                        if large_blue_pail_frames >= 5:
                            self.get_logger().info('Close to blue drum! Switching to down camera.')
                            # Switch to down camera
                            msg = String()
                            msg.data = 'down'
                            self.switch_pub.publish(msg)
                            state = DOWN_APPROACH
                            centered_frames = 0
                    else:
                        large_blue_pail_frames = 0
            
            elif state == DOWN_APPROACH:
                target_depth = 0.4
                if blue_pail is None:
                    # If we don't see it in the down camera yet, drift forward slowly to find it
                    cmd.linear.x = 0.3
                    cmd.linear.y = 0.0
                    cmd.angular.z = 0.0
                    centered_frames = 0
                else:
                    error_x = blue_pail.bbox.center.position.x - (self.IMG_W / 2.0)
                    error_y = blue_pail.bbox.center.position.y - (self.IMG_H / 2.0)

                    # Proportional controller to center under the down camera
                    cmd.linear.x = -0.0006 * error_x
                    cmd.linear.y = 0.0006 * error_y
                    cmd.angular.z = 0.0  # No yaw rotation while centering downwards

                    # Cap speeds for safety and stability
                    cmd.linear.x = max(-0.15, min(0.15, cmd.linear.x))
                    cmd.linear.y = max(-0.15, min(0.15, cmd.linear.y))

                    self.get_logger().info(
                        f'Down centering error - X: {error_x:.1f}, Y: {error_y:.1f} '
                        f'(Centered: {centered_frames})',
                        throttle_duration_sec=1.0
                    )

                    # Ensure AUV is stable in the center before the drop/retrieve
                    if abs(error_x) < 25.0 and abs(error_y) < 25.0:
                        centered_frames += 1
                        if centered_frames >= 15:
                            action = 'place ball' if invocation == 1 else 'retrieve ball'
                            self.get_logger().info(
                                f'Blue drum perfectly centered! Starting {action} sequence...'
                            )
                            state = drop_state
                            phase_start = time.time()
                            centered_frames = 0
                    else:
                        centered_frames = 0
 
            elif state == DROP_1:
                # Invocation 1 only: lower to place ball in drum
                target_depth = 0.6
                if blue_pail is None:
                    cmd.linear.x = 0.0
                    cmd.linear.y = 0.0
                else:
                    error_x = blue_pail.bbox.center.position.x - (self.IMG_W / 2.0)
                    error_y = blue_pail.bbox.center.position.y - (self.IMG_H / 2.0)
                    cmd.linear.x = max(-0.15, min(0.15, -0.0006 * error_x))
                    cmd.linear.y = max(-0.15, min(0.15, 0.0006 * error_y))
                cmd.angular.z = 0.0

                elapsed = time.time() - phase_start
                if (elapsed >= 3.0 and abs(self.current_depth - target_depth) < 0.08) or elapsed >= 8.0:
                    self.get_logger().info('Ball placed in drum. Rising back up...')
                    state = RISE_1
                    phase_start = time.time()
                    centered_frames = 0

            elif state == RISE_1:
                # Invocation 1 only: rise after placing ball — then signal completion
                target_depth = 0.4
                if blue_pail is None:
                    cmd.linear.x = 0.0
                    cmd.linear.y = 0.0
                    centered_frames = 0
                else:
                    error_x = blue_pail.bbox.center.position.x - (self.IMG_W / 2.0)
                    error_y = blue_pail.bbox.center.position.y - (self.IMG_H / 2.0)
                    cmd.linear.x = max(-0.15, min(0.15, -0.0006 * error_x))
                    cmd.linear.y = max(-0.15, min(0.15, 0.0006 * error_y))

                    if abs(error_x) < 25.0 and abs(error_y) < 25.0 and abs(self.current_depth - target_depth) < 0.08:
                        centered_frames += 1
                    else:
                        centered_frames = 0
                cmd.angular.z = 0.0

                elapsed = time.time() - phase_start
                if (elapsed >= 3.0 and centered_frames >= 15) or elapsed >= 10.0:
                    self.get_logger().info(
                        'Invocation 1 complete: Ball placed and AUV risen. '
                        'Returning to orchestrator to pass through gate before reacquisition.'
                    )
                    # Stop AUV and restore front camera
                    cmd.linear.x = 0.0
                    cmd.linear.y = 0.0
                    self.cmd_pub.publish(cmd)
                    msg = String()
                    msg.data = 'front'
                    self.switch_pub.publish(msg)
                    state = REACHED

            elif state == DROP_2:
                # Invocation 2: lower to retrieve ball from drum
                target_depth = 0.6
                if blue_pail is None:
                    cmd.linear.x = 0.0
                    cmd.linear.y = 0.0
                else:
                    error_x = blue_pail.bbox.center.position.x - (self.IMG_W / 2.0)
                    error_y = blue_pail.bbox.center.position.y - (self.IMG_H / 2.0)
                    cmd.linear.x = max(-0.15, min(0.15, -0.0006 * error_x))
                    cmd.linear.y = max(-0.15, min(0.15, 0.0006 * error_y))
                cmd.angular.z = 0.0

                elapsed = time.time() - phase_start
                if (elapsed >= 3.0 and abs(self.current_depth - target_depth) < 0.08) or elapsed >= 8.0:
                    self.get_logger().info('Ball retrieved from drum. Rising back up for final time...')
                    state = RISE_2
                    phase_start = time.time()

            elif state == RISE_2:
                # Invocation 2: rise after retrieving ball — then signal completion
                target_depth = 0.4
                if blue_pail is None:
                    cmd.linear.x = 0.0
                    cmd.linear.y = 0.0
                else:
                    error_x = blue_pail.bbox.center.position.x - (self.IMG_W / 2.0)
                    error_y = blue_pail.bbox.center.position.y - (self.IMG_H / 2.0)
                    cmd.linear.x = max(-0.15, min(0.15, -0.0006 * error_x))
                    cmd.linear.y = max(-0.15, min(0.15, 0.0006 * error_y))
                cmd.angular.z = 0.0

                elapsed = time.time() - phase_start
                if (elapsed >= 3.0 and abs(self.current_depth - target_depth) < 0.08) or elapsed >= 8.0:
                    self.get_logger().info('Drum task reacquisition complete! Ball retrieved and AUV risen.')
                    # Stop AUV
                    cmd.linear.x = 0.0
                    cmd.linear.y = 0.0
                    self.cmd_pub.publish(cmd)
                    # Switch back to front camera for flare task
                    msg = String()
                    msg.data = 'front'
                    self.switch_pub.publish(msg)
                    state = REACHED
 
            # Apply low-pass filtering to control velocities to prevent oscillations/sudden jerks
            alpha = 0.25
            smooth_cmd_x = alpha * cmd.linear.x + (1.0 - alpha) * smooth_cmd_x
            smooth_cmd_y = alpha * cmd.linear.y + (1.0 - alpha) * smooth_cmd_y
            
            cmd.linear.x = smooth_cmd_x
            cmd.linear.y = smooth_cmd_y

            self.cmd_pub.publish(cmd)
            time.sleep(dt)

        # Stop
        self.cmd_pub.publish(Twist())
        
        # Restore front camera for subsequent tasks
        msg = String()
        msg.data = 'front'
        self.switch_pub.publish(msg)
        
        self.is_active = False

        response.success = (state == REACHED)
        if response.success:
            if invocation == 1:
                response.message = (
                    'Drum task (Invocation 1) completed: ball placed in blue drum. '
                    'Orchestrator should now pass through gate then call drum_task again.'
                )
            else:
                response.message = (
                    'Drum task (Invocation 2) completed: ball retrieved from blue drum. '
                    'Proceeding to flare task.'
                )
        else:
            response.message = f'Drum task (Invocation {invocation}) failed or timed out.'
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
