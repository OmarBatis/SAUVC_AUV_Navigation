import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
import time
import threading

# ─── Per-flare States ─────────────────────────────────────────────────────────
SPIN     = 'SPIN'       # Spinning in place to find the current target flare
APPROACH = 'APPROACH'   # Target found, centering + advancing
TOUCH    = 'TOUCH'      # Final lunge
BACKUP   = 'BACKUP'     # Back off before searching for next flare

# Flares to touch, in order
FLARE_SEQUENCE = ['yellow flare', 'red flare', 'blue flare']


class FlareNode(Node):
    def __init__(self):
        super().__init__('flare_node')

        self.cb_group = ReentrantCallbackGroup()
        self._executor = None  # set by main() after executor is created

        # Service
        self.srv = self.create_service(
            Trigger,
            'flare_task',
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
        self.depth_cmd_pub = self.create_publisher(Float64, 'cmd_depth', 10)

        # State
        self.is_active       = False
        self.current_depth   = 0.0
        self.last_detections = None
        self.detections_fresh = False
        self._det_lock = threading.Lock()

        # Camera: 800 × 600
        self.IMG_W = 800.0
        self.IMG_H = 600.0

        self.get_logger().info('Flare Node ready.')

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def depth_callback(self, msg):
        self.current_depth = msg.data

    def detection_callback(self, msg):
        with self._det_lock:
            self.last_detections  = msg
            self.detections_fresh = True

    # ── Helpers ────────────────────────────────────────────────────────────────

    def _find_flare(self, target_class_id):
        """Return the Detection2D for target_class_id, or None."""
        if not self.detections_fresh:
            return None
        self.detections_fresh = False
        target_norm = target_class_id.lower().replace(' ', '_')
        for det in self.last_detections.detections:
            if det.results:
                det_class_id = det.results[0].hypothesis.class_id.lower().replace(' ', '_')
                if det_class_id == target_norm:
                    return det
        return None

    def _publish_stop(self):
        self.cmd_pub.publish(Twist())

    # ── Task ───────────────────────────────────────────────────────────────────

    def task_callback(self, request, response):
        self.get_logger().info('Flare Task started.')
        self.is_active        = True
        self.last_detections  = None
        self.detections_fresh = False

        total_timeout   = 800.0   # 5 min across all 3 flares
        start_time      = time.time()
        LOOP_HZ         = 10.0
        dt              = 1.0 / LOOP_HZ
        TOUCH_DURATION  = 2.0     # seconds to lunge
        BACKUP_DURATION = 4.0     # seconds to back up 

        flares_done = 0
        target_depth = self.current_depth if self.current_depth > 0.0 else 0.8
        current_cmd_depth = target_depth

        # ── Gate Pass-Through Phase ────────────────────────────────────────────
        self.get_logger().info('Starting Gate Pass-Through Phase before flare search...')
        gate_seen = False
        gate_seen_time = 0.0
        max_depth_rate = 0.15  # m/s for smooth depth adjustment
        
        # We need to decide whether to skip the gate or pass through it
        decision_made = False
        skip_gate = False
        search_start_time = time.time()

        while rclpy.ok():
            if time.time() - start_time > total_timeout:
                self.get_logger().warn('Flare Task global timeout during Gate Pass-Through.')
                self._publish_stop()
                self.is_active = False
                response.success = False
                response.message = 'Flare task timed out during Gate Pass-Through.'
                return response

            if target_depth > current_cmd_depth:
                current_cmd_depth = min(target_depth, current_cmd_depth + max_depth_rate * dt)
            elif target_depth < current_cmd_depth:
                current_cmd_depth = max(target_depth, current_cmd_depth - max_depth_rate * dt)
            
            depth_msg = Float64()
            depth_msg.data = current_cmd_depth
            self.depth_cmd_pub.publish(depth_msg)

            gate_det = None
            target_det = None
            with self._det_lock:
                fresh = self.detections_fresh
                snap  = self.last_detections
                if fresh:
                    self.detections_fresh = False
                    
            if snap is not None:
                for det in snap.detections:
                    if det.results:
                        det_class_id = det.results[0].hypothesis.class_id.lower().replace(' ', '_')
                        if det_class_id == 'gate':
                            gate_det = det
                        elif det_class_id == 'yellow_flare':
                            target_det = det

            # If we haven't made a decision yet, evaluate the conditions
            if not decision_made:
                # If we see the yellow flare but not the gate (after a brief moment to search, or immediately if clear)
                # or if we see both and they don't overlap/are far from each other
                if target_det is not None and gate_det is None:
                    # Let's verify if we've seen it long enough or just skip the gate immediately as it's not blocking the flare
                    self.get_logger().info('Target (Yellow Flare) detected, but no gate in sight. Skipping gate pass-through!')
                    decision_made = True
                    skip_gate = True
                elif target_det is not None and gate_det is not None:
                    gate_x = gate_det.bbox.center.position.x
                    target_x = target_det.bbox.center.position.x
                    # Check horizontal overlap / proximity
                    if abs(gate_x - target_x) > 250.0:
                        self.get_logger().info(f'Gate (x={gate_x:.1f}) and Target (x={target_x:.1f}) do not overlap/are far apart. Skipping gate!')
                        decision_made = True
                        skip_gate = True
                    else:
                        self.get_logger().info(f'Gate (x={gate_x:.1f}) overlaps/is near Target (x={target_x:.1f}). Proceeding to pass through gate first.')
                        decision_made = True
                        skip_gate = False
                elif time.time() - search_start_time > 8.0:
                    # If we spun for 8 seconds and only saw the gate, or saw nothing but need to act
                    if gate_det is not None:
                        self.get_logger().info('Only gate detected after search. Passing through gate.')
                        decision_made = True
                        skip_gate = False
                    else:
                        self.get_logger().info('Neither gate nor target found after 8s spin. Proceeding directly to flare search.')
                        decision_made = True
                        skip_gate = True

            if decision_made and skip_gate:
                self.get_logger().info('Gate evaluation: Proceeding directly to yellow flare target.')
                break

            cmd = Twist()
            if gate_det is not None:
                gate_seen = True
                gate_seen_time = time.time()
                gate_error_x = gate_det.bbox.center.position.x - (self.IMG_W / 2.0)
                
                # Center on the gate to go through it
                cmd.linear.y = -0.001 * gate_error_x
                cmd.linear.x = 0.4
                cmd.angular.z = 0.0
                self.get_logger().info(f'Passing through gate: strafe={cmd.linear.y:.2f}, forward={cmd.linear.x:.2f}', throttle_duration_sec=1.5)
            else:
                if gate_seen:
                    time_since_seen = time.time() - gate_seen_time
                    if time_since_seen > 5.0:
                        self.get_logger().info('Successfully passed through the gate!')
                        break
                    else:
                        cmd.linear.x = 0.4
                        cmd.linear.y = 0.0
                        cmd.angular.z = 0.0
                        self.get_logger().info(f'Gate cleared from view. Moving forward to ensure we are through it ({time_since_seen:.1f}s)...', throttle_duration_sec=1.5)
                else:
                    cmd.linear.x = 0.0
                    cmd.linear.y = 0.0
                    cmd.angular.z = 0.4
                    self.get_logger().info('Spinning to search for gate & target...', throttle_duration_sec=1.5)

            self.cmd_pub.publish(cmd)
            time.sleep(dt)

        self._publish_stop()
        self.get_logger().info('Gate Bypass Phase complete. Entering Flare Search Phase.')

        for target_id in FLARE_SEQUENCE:
            label = target_id.title()   # e.g. 'Yellow Flare'
            self.get_logger().info(f'Searching for {label}...')

            state             = SPIN
            phase_start       = time.time()   # when current phase began
            last_yaw_dir      = 0.2
            lost_frames       = 0
            spin_detect_count = 0

            while rclpy.ok():
                self.get_logger().info(f'Targeting: {label} (Current state: {state})', throttle_duration_sec=2.0)

                # ── Global timeout ────────────────────────────────────────────
                if time.time() - start_time > total_timeout:
                    self.get_logger().warn('Flare Task global timeout.')
                    self._publish_stop()
                    self.is_active = False
                    response.success = False
                    response.message = f'Flare task timed out after {flares_done} flares.'
                    return response

                # Rate-limit depth commands inside flare task to keep it smooth and gentle
                max_depth_rate = 0.15  # m/s
                if target_depth > current_cmd_depth:
                    current_cmd_depth = min(target_depth, current_cmd_depth + max_depth_rate * dt)
                elif target_depth < current_cmd_depth:
                    current_cmd_depth = max(target_depth, current_cmd_depth - max_depth_rate * dt)

                depth_msg = Float64()
                depth_msg.data = current_cmd_depth
                self.depth_cmd_pub.publish(depth_msg)

                flare = None
                obstacles = []
                with self._det_lock:
                    fresh = self.detections_fresh
                    snap  = self.last_detections
                    if fresh:
                        self.detections_fresh = False
                if snap is not None:
                    target_norm = target_id.lower().replace(' ', '_')
                    for det in snap.detections:
                        if det.results:
                            det_class_id = det.results[0].hypothesis.class_id.lower().replace(' ', '_')
                            if det_class_id == target_norm:
                                flare = det
                            elif det_class_id == 'gate' or ('flare' in det_class_id and det_class_id != target_norm and det_class_id != 'orange_flare'):
                                obstacles.append(det)

                # Find the most critical obstacle to avoid (largest size and close enough)
                critical_obstacle = None
                max_obstacle_size = 0.0
                AVOID_THRESHOLD_SIZE = 150.0  # Size above which we need to avoid it
                
                flare_size = max(flare.bbox.size_x, flare.bbox.size_y) if flare else 0.0
                
                for obs in obstacles:
                    size = max(obs.bbox.size_x, obs.bbox.size_y)
                    obs_class_id = obs.results[0].hypothesis.class_id.lower().replace(' ', '_') if obs.results else ''
                    
                    # Ignore the gate as an obstacle if it is far enough
                    if obs_class_id == 'gate' and size < 250.0:
                        continue
                        
                    # Ignore other flares if their bounding box is smaller than the target flare, meaning they are behind
                    if 'flare' in obs_class_id and flare_size > 0 and size < flare_size:
                        continue
                        
                    is_near_middle = abs(obs.bbox.center.position.x - (self.IMG_W / 2.0)) < 300.0
                    if size > AVOID_THRESHOLD_SIZE and size > max_obstacle_size and is_near_middle:
                        max_obstacle_size = size
                        critical_obstacle = obs

                avoid_y = 0.0
                if critical_obstacle is not None:
                    obs_error_x = critical_obstacle.bbox.center.position.x - (self.IMG_W / 2.0)
                    direction = 1.0 if obs_error_x >= 0 else -1.0
                    
                    # Scale obstacle avoidance proportionally based on the obstacle size
                    avoid_speed = 0.003 * max_obstacle_size
                    avoid_speed = min(0.35, max(0.15, avoid_speed))
                    avoid_y = direction * avoid_speed
                    self.get_logger().info(f'Avoiding obstacle (size: {max_obstacle_size:.1f})! Repulsive strafe: {avoid_y:.2f}', throttle_duration_sec=1.5)

                cmd   = Twist()

                # ── FSM ───────────────────────────────────────────────────────
                if state == SPIN:
                    if flare is not None:
                        spin_detect_count += 1
                        if spin_detect_count >= 2:
                            self.get_logger().info(f'{label} found — approaching.')
                            state = APPROACH
                            lost_frames = 0
                    else:
                        spin_detect_count = 0
                        # Spin in place until we see it
                        cmd.angular.z = 0.4 * (1 if last_yaw_dir > 0 else -1)
                        cmd.linear.x  = 0.0

                elif state == APPROACH:
                    if flare is None:
                        lost_frames += 1
                        if lost_frames >= 12:  # ~1.2 seconds of lost detection
                            # Target lost — switch back to SPIN state to stop and rotate constantly to find it again
                            self.get_logger().info(f'{label} lost — switching back to SPIN.')
                            state = SPIN
                            cmd.angular.z = 0.4 * (1 if last_yaw_dir > 0 else -1)
                            cmd.linear.x  = 0.0
                            spin_detect_count = 0
                        else:
                            # Keep moving forward slowly and yaw in the last known direction while trying to reacquire
                            cmd.linear.x = 0.1
                            cmd.linear.y = 0.0
                            cmd.angular.z = 0.3 * (1 if last_yaw_dir > 0 else -1)
                    else:
                        lost_frames = 0
                        error_x = flare.bbox.center.position.x - (self.IMG_W / 2.0)
                        error_y = flare.bbox.center.position.y - (self.IMG_H / 2.0)
                        
                        last_yaw_dir = 0.2 if error_x < 0 else -0.2
                        
                        # Match center depth slowly (not too aggressively)
                        target_depth = max(0.2, min(1.2, self.current_depth + 0.0008 * error_y))
                        
                        # Attractive vector to target (strafe and forward)
                        target_y = -0.001 * error_x
                        target_x = 0.9
                        
                        # Mixed vector summation for obstacle avoidance and target approach
                        if critical_obstacle is not None:
                            # Reduce forward speed based on obstacle size
                            if max_obstacle_size > 160.0:
                                target_x = 0.0
                            elif max_obstacle_size > 120.0:
                                target_x = min(target_x, 0.35)
                            else:
                                target_x = min(target_x, 0.70)
                            
                            # Vector sum: target strafe + obstacle repulsive strafe
                            cmd.linear.y = target_y + avoid_y
                            cmd.linear.x = target_x
                            cmd.angular.z = -0.0015 * error_x
                        else:
                            cmd.linear.y = target_y
                            cmd.linear.x = target_x
                            cmd.angular.z = -0.0015 * error_x

                        # Log the bounding box size to help calibrate hitting threshold
                        self.get_logger().info(
                            f'Approaching {label} | Current size (y): {flare.bbox.size_y:.2f}', 
                            throttle_duration_sec=1.0
                        )

                        if flare.bbox.size_y > 300 and abs(error_x) < 200.0:  # Hit range and centered
                            self.get_logger().info(f'Touching {label}!')
                            state       = TOUCH
                            phase_start = time.time()

                elif state == TOUCH:
                    # Lunge forward for TOUCH_DURATION
                    cmd.linear.x = 0.6
                    if time.time() - phase_start >= TOUCH_DURATION:
                        self.get_logger().info(f'{label} touched!')
                        state       = BACKUP
                        phase_start = time.time()

                elif state == BACKUP:
                    # target_depth = self.current_depth  # Hold current depth during backup
                    # Reverse for BACKUP_DURATION then move to next flare
                    cmd.linear.x = -0.3
                    if time.time() - phase_start >= BACKUP_DURATION:
                        flares_done += 1
                        self.get_logger().info(f'{label} complete ({flares_done}/{len(FLARE_SEQUENCE)}).')
                        self._publish_stop()
                        break   # move to next flare in the outer for-loop

                self.cmd_pub.publish(cmd)
                # Use a short sleep — detection callbacks run on separate executor threads
                # so time.sleep here does NOT block them (MultiThreadedExecutor).
                time.sleep(dt)

        # All flares done (or loop exited normally)
        self._publish_stop()
        self.is_active = False

        success = flares_done == len(FLARE_SEQUENCE)
        response.success = success
        response.message = (
            'Flare task completed. All flares touched.'
            if success else
            f'Flare task incomplete. Touched {flares_done}/{len(FLARE_SEQUENCE)} flares.'
        )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FlareNode()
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
