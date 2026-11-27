#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy,
)
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO

class UnderwaterBrainNode(Node):
    def __init__(self):
        super().__init__('underwater_brain')

        model_path = '/home/oasb/auv_simulation_ws1/src/simple_auv_simulation/auv_planar_sim/best .pt'
        self.model = YOLO(model_path)
        self.bridge = CvBridge()

        # YOLO runs at a lower controlled rate so it does not block the
        # full-rate image stream needed by visual localization.
        self.yolo_rate_hz = max(
            0.5,
            float(self.declare_parameter('yolo_rate_hz', 5.0).value)
        )
        self.yolo_imgsz = int(
            self.declare_parameter('yolo_imgsz', 416).value
        )
        self.show_yolo_window = bool(
            self.declare_parameter('show_yolo_window', False).value
        )

        # The camera callback stores only the newest message.
        self.latest_image_msg = None

        self.get_logger().info(f"MODEL CLASSES: {self.model.names}")

        self.GATE_CLASS = 'gate'
        self.DRUM_CLASS = 'blue_drum'

        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.image_sub = self.create_subscription(
            Image,
            '/front_camera/image_raw',
            self.store_latest_image,
            image_qos,
        )

        self.yolo_timer = self.create_timer(
            1.0 / self.yolo_rate_hz,
            self.process_latest_image,
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel_ramped',
            10,
        )

        self.current_state = "TRACKING_GATE"
        self.gate_cleared = False   # drum is invisible to the logic until gate is cleared

        # ---- GATE: simple working version ----
        self.gate_pass_width_frac = 0.55   # gate this wide => push through
        self.gate_was_close = False
        self.gate_close_frac = 0.40        # "reasonably big" threshold for the vanish-trigger

        # ---- blind push-through ----
        self.pass_ticker = 0

        # Preserve the old timing, which was tuned at approximately 10 Hz:
        # 70 ticks = 7 seconds.
        self.legacy_control_hz = 10.0
        self.pass_through_ticks = max(
            1,
            round(70 * self.yolo_rate_hz / self.legacy_control_hz),
        )

        # ---- search tuning ----
        self.search_ticker = 0
        self.search_left_ticks = max(
            1,
            round(80 * self.yolo_rate_hz / self.legacy_control_hz),
        )
        self.search_right_ticks = max(
            1,
            round(160 * self.yolo_rate_hz / self.legacy_control_hz),
        )

        # ---- drum tracking robustness ----
        self.drum_miss_count = 0
        self.drum_lost_threshold = max(
            1,
            round(15 * self.yolo_rate_hz / self.legacy_control_hz),
        )

        self.get_logger().info(
            "Underwater Brain ready: gate pass -> search LEFT/RIGHT "
            "-> go to blue drum."
        )
        self.get_logger().info(
            f"YOLO processing rate: {self.yolo_rate_hz:.1f} Hz, "
            f"inference size: {self.yolo_imgsz}"
        )

    def store_latest_image(self, msg):
        """Store only the newest camera message.

        A best-effort queue depth of one prevents old images from building
        up while YOLO is performing inference.
        """
        self.latest_image_msg = msg

    def process_latest_image(self):
        """Run YOLO on the newest available image at a controlled rate."""
        msg = self.latest_image_msg

        if msg is None:
            return

        # Consume this message. A newer message will replace it while the
        # timer waits for its next processing period.
        self.latest_image_msg = None

        try:
            cv_frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8',
            )
        except Exception as exc:
            self.get_logger().error(
                f"Failed to convert camera image: {exc}"
            )
            return

        height, width, _ = cv_frame.shape
        frame_center_x = width / 2.0

        results = self.model.predict(
            source=cv_frame,
            imgsz=self.yolo_imgsz,
            verbose=False,
        )

        if self.show_yolo_window:
            annotated_frame = results[0].plot()
            cv2.imshow(
                "YOLO Live AUV Detection View",
                annotated_frame,
            )
            cv2.waitKey(1)

        twist = Twist()
        detected_objects = {}
        for r in results:
            for box in r.boxes:
                label = self.model.names[int(box.cls[0])]
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                w = x2 - x1
                area = w * (y2 - y1)
                if label not in detected_objects or area > detected_objects[label]['box_area']:
                    detected_objects[label] = {
                        'center_x': (x1 + x2) / 2.0,
                        'width': w,
                        'box_area': area
                    }

        gate_seen = self.GATE_CLASS in detected_objects
        drum_seen = self.gate_cleared and (self.DRUM_CLASS in detected_objects)

        # =====================================================================
        # STATE 1: TRACK GATE  (drum hard-locked OFF)
        # =====================================================================
        if self.current_state == "TRACKING_GATE":
            if gate_seen:
                gate = detected_objects[self.GATE_CLASS]
                width_frac = gate['width'] / width
                error_x = gate['center_x'] - frame_center_x

                if width_frac >= self.gate_close_frac:
                    self.gate_was_close = True

                self.get_logger().info(f"Gate: offset {error_x:.0f}, width {width_frac*100:.0f}%")

                twist.angular.z = -float(error_x) / 300.0
                twist.linear.x = 0.3

                if width_frac >= self.gate_pass_width_frac:
                    self.current_state = "PASSING_GATE"
                    self.pass_ticker = 0
                    self.get_logger().info("Gate wide. PASSING straight through.")
            else:
                if self.gate_was_close:
                    self.current_state = "PASSING_GATE"
                    self.pass_ticker = 0
                    self.get_logger().info("Gate vanished while close. PASSING straight through.")
                else:
                    twist.angular.z = 0.0
                    twist.linear.x = 0.15
                    self.get_logger().info("Looking for gate (creeping forward)...")

        # =====================================================================
        # STATE 1.5: PASS GATE — committed straight drive (drum still locked)
        # =====================================================================
        elif self.current_state == "PASSING_GATE":
            self.pass_ticker += 1
            twist.linear.x = 0.35
            twist.angular.z = 0.0
            self.get_logger().info(f"Passing gate... ({self.pass_ticker}/{self.pass_through_ticks})")
            if self.pass_ticker >= self.pass_through_ticks:
                self.gate_cleared = True
                self.current_state = "SEARCH_LEFT"
                self.search_ticker = 0
                self.get_logger().info("Gate cleared! Drum unlocked. Searching LEFT.")

        # =====================================================================
        # STATE 2: SEARCH LEFT
        # =====================================================================
        elif self.current_state == "SEARCH_LEFT":
            if drum_seen:
                self.current_state = "TARGETING_DRUM"
                self.drum_miss_count = 0
                self.get_logger().info("Drum acquired (left). Locking on.")
            else:
                self.search_ticker += 1
                twist.angular.z = 0.35   # +z = left (swap sign if your AUV turns the other way)
                twist.linear.x = 0.0
                self.get_logger().info(f"Searching LEFT... ({self.search_ticker}/{self.search_left_ticks})")
                if self.search_ticker >= self.search_left_ticks:
                    self.current_state = "SEARCH_RIGHT"
                    self.get_logger().info("Not on left. Turning RIGHT.")

        # =====================================================================
        # STATE 3: SEARCH RIGHT
        # =====================================================================
        elif self.current_state == "SEARCH_RIGHT":
            if drum_seen:
                self.current_state = "TARGETING_DRUM"
                self.drum_miss_count = 0
                self.get_logger().info("Drum acquired (right). Locking on.")
            else:
                self.search_ticker += 1
                twist.angular.z = -0.35
                twist.linear.x = 0.0
                self.get_logger().info(f"Searching RIGHT... ({self.search_ticker}/{self.search_right_ticks})")
                if self.search_ticker >= self.search_right_ticks:
                    twist.angular.z = -0.2

        # =====================================================================
        # STATE 4: TARGET DRUM — center it, then approach
        # =====================================================================
        elif self.current_state == "TARGETING_DRUM":
            if drum_seen:
                self.drum_miss_count = 0
                drum = detected_objects[self.DRUM_CLASS]
                error_x = drum['center_x'] - frame_center_x
                twist.angular.z = -float(error_x) / 250.0

                centered = abs(error_x) < (width * 0.15)
                if not centered:
                    twist.linear.x = 0.05
                    self.get_logger().info(f"Centering drum. Offset: {error_x:.0f}")
                elif drum['width'] < 180:
                    twist.linear.x = 0.25
                    self.get_logger().info(f"Approaching drum. Width: {drum['width']:.0f}")
                else:
                    twist.linear.x = 0.0
                    twist.angular.z = 0.0
                    self.get_logger().info("GOAL REACHED! Arrived at the blue drum.")
            else:
                self.drum_miss_count += 1
                twist.linear.x = 0.0
                twist.angular.z = 0.2
                self.get_logger().info(f"Drum lost ({self.drum_miss_count}/{self.drum_lost_threshold}).")
                if self.drum_miss_count >= self.drum_lost_threshold:
                    self.current_state = "SEARCH_LEFT"
                    self.search_ticker = 0
                    self.get_logger().info("Drum truly lost. Restarting search.")

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = UnderwaterBrainNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
