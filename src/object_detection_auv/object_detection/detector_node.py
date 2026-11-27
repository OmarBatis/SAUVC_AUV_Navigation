"""Three shape classes and OpenCV colour for the original working AUV stack."""
import copy
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np
from .pipeline import ShapeColourPipeline, draw_records
from .legacy_bridge import task_label, box_geometry


def make_detection(header, camera_name, box, class_id, score, center=None):
    detection = Detection2D()
    detection.header = copy.deepcopy(header)
    detection.header.frame_id = camera_name
    cx, cy, width, height = box_geometry(box)
    if center is not None:
        cx, cy = center
    position = getattr(detection.bbox.center, 'position', detection.bbox.center)
    position.x, position.y = float(cx), float(cy)
    detection.bbox.size_x, detection.bbox.size_y = float(width), float(height)
    hypothesis = ObjectHypothesisWithPose()
    hypothesis.hypothesis.class_id = str(class_id)
    hypothesis.hypothesis.score = float(score)
    detection.results.append(hypothesis)
    return detection


class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__('yolo_detector_node')
        share = Path(get_package_share_directory('object_detection'))
        default_model = share / 'weights' / 'shape3_from_best4.torchscript'
        self.declare_parameter('model_path', str(default_model))
        self.declare_parameter('image_topic', '/front_camera/image_raw')
        self.declare_parameter('down_image_topic', '/down_camera/image_raw')
        self.declare_parameter('conf_threshold', 0.15)
        self.declare_parameter('show_window', True)
        # Accepted for older launch files. Colour always comes from OpenCV.
        self.declare_parameter('use_hsv_confirm', True)
        self.declare_parameter('colour_config', str(share / 'config' / 'colour.json'))
        # '' keeps the method of colour_config (hue_ranges); 'water_contrast' uses the fitted
        # water-relative model (config/colour_model.json or colour_model), see docs/PERCEPTION.md.
        self.declare_parameter('colour_method', '')
        self.declare_parameter('colour_model', '')
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('cpu_threads', 2)
        model_path = Path(self.get_parameter('model_path').value).expanduser()
        if not model_path.is_file():
            if default_model.is_file():
                self.get_logger().warn('Model path missing; using the installed three-shape model: ' + str(default_model))
                model_path = default_model
            else:
                raise FileNotFoundError('Build object_detection to install its model: ' + str(model_path))
        self.conf_threshold = self.get_parameter('conf_threshold').value
        self.show_window = self.get_parameter('show_window').value
        if not self.get_parameter('use_hsv_confirm').value:
            self.get_logger().warn('use_hsv_confirm is deprecated: task colour always comes from OpenCV pixels.')
        colour_config = self.get_parameter('colour_config').value
        if self.get_parameter('colour_method').value:
            colour_config = json.loads(Path(colour_config).read_text()) if colour_config else {}
            colour_config['method'] = self.get_parameter('colour_method').value
            if self.get_parameter('colour_model').value:
                colour_config['model_path'] = self.get_parameter('colour_model').value
        self.pipeline = ShapeColourPipeline(
            model_path, colour_config,
            confidence=self.conf_threshold,
            device=self.get_parameter('device').value,
            cpu_threads=self.get_parameter('cpu_threads').value)
        self.bridge = CvBridge()
        self.active_camera = 'front'
        self.switch_sub = self.create_subscription(String, 'camera_switch', self.switch_callback, 10)
        image_topic = self.get_parameter('image_topic').value
        down_image_topic = self.get_parameter('down_image_topic').value
        # Keep the original topics, active-camera selection and callback behavior.
        self.front_sub = self.create_subscription(Image, image_topic, self.front_callback, qos_profile_sensor_data)
        self.down_sub = self.create_subscription(Image, down_image_topic, self.down_callback, qos_profile_sensor_data)
        self.publisher = self.create_publisher(Detection2DArray, 'detections', 10)
        self.shape_publisher = self.create_publisher(Detection2DArray, 'detections/shapes', 10)
        self.colour_publisher = self.create_publisher(String, 'detections/colours', 10)
        self.last_circle_cx = None
        self.last_circle_cy = None
        self.circle_ever_detected = False
        self.get_logger().info('Model classes: 0=Flare, 1=Gate, 2=Drum. Colour: OpenCV only.')
        self.get_logger().info('Original task interface retained on /detections; subscribed to ' + image_topic + ' and ' + down_image_topic)

    def switch_callback(self, msg):
        self.active_camera = msg.data.lower()
        self.get_logger().info('Switching active camera to: ' + self.active_camera)
        if self.active_camera == 'front':
            self.circle_ever_detected = False
            self.last_circle_cx = None
            self.last_circle_cy = None

    def front_callback(self, msg):
        if self.active_camera == 'front':
            self.image_callback(msg, 'front')

    def down_callback(self, msg):
        if self.active_camera == 'down':
            self.image_callback(msg, 'down')

    def image_callback(self, msg, camera_name='front'):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            records = self.pipeline.process(cv_image, camera=camera_name)
            detections_msg, shapes_msg = Detection2DArray(), Detection2DArray()
            for outgoing in (detections_msg, shapes_msg):
                outgoing.header = copy.deepcopy(msg.header)
                outgoing.header.frame_id = camera_name
            viz_image = draw_records(cv_image, records) if self.show_window else None
            for record in records:
                cx, cy, _, _ = box_geometry(record['bbox'])
                cx, cy = self._original_drum_center(
                    cv_image, record['bbox'], camera_name, record['shape'] == 'Drum',
                    cx, cy, viz_image)
                detections_msg.detections.append(make_detection(
                    msg.header, camera_name, record['bbox'], task_label(record),
                    record['confidence'], center=(cx, cy)))
                shapes_msg.detections.append(make_detection(
                    msg.header, camera_name, record['bbox'], record['shape_id'], record['confidence']))
            self.publisher.publish(detections_msg)
            self.shape_publisher.publish(shapes_msg)
            colours = String()
            colours.data = json.dumps({'camera': camera_name, 'objects': records})
            self.colour_publisher.publish(colours)
            if self.show_window:
                cv2.imshow('Flare, Gate, Drum + OpenCV (' + camera_name.title() + ' Camera)', viz_image)
                cv2.waitKey(1)
        except Exception as error:
            self.get_logger().error('Error in image callback: ' + str(error))

    def _original_drum_center(self, cv_image, box, camera_name, is_drum, x_center, y_center, viz_image):
        # Preserve the original downward-camera Hough-circle center refinement.
        x1, y1, x2, y2 = (int(value) for value in box)
        if camera_name == 'down' and is_drum:
            try:
                # Crop region
                crop_bgr = cv_image[y1:y2, x1:x2]
                if crop_bgr.size > 0:
                    h, w = crop_bgr.shape[:2]
                    # Downscale to a max boundary of 120px for high speed and performance
                    max_size = 120.0
                    scale = min(max_size / w, max_size / h)
                    if scale < 1.0:
                        crop_small = cv2.resize(crop_bgr, (0, 0), fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                    else:
                        crop_small = crop_bgr.copy()
                        scale = 1.0
                    
                    gray = cv2.cvtColor(crop_small, cv2.COLOR_BGR2GRAY)
                    # Median blur is highly effective for Hough Circles as it removes noise without blurring edges
                    gray = cv2.medianBlur(gray, 5)
                    
                    # More lenient parameters for Hough Circle detection:
                    circles = cv2.HoughCircles(
                        gray, 
                        cv2.HOUGH_GRADIENT, 
                        dp=1, 
                        minDist=max(crop_small.shape[0], crop_small.shape[1]), 
                        param1=40, 
                        param2=15, 
                        minRadius=int(min(crop_small.shape[0], crop_small.shape[1]) * 0.1), 
                        maxRadius=int(max(crop_small.shape[0], crop_small.shape[1]) * 0.9)
                    )
                    
                    if circles is not None:
                        circles = np.round(circles[0, :]).astype("float")
                        cx, cy, r = circles[0]
                        
                        # Scale coordinates back up to original bounding box size
                        cx_orig = cx / scale
                        cy_orig = cy / scale
                        r_orig = r / scale
                        
                        # Translate to global image coordinates
                        self.last_circle_cx = float(x1 + cx_orig)
                        self.last_circle_cy = float(y1 + cy_orig)
                        self.last_circle_r = r_orig
                        self.circle_ever_detected = True
                    
                    # Once a circle has been detected, stop using the bounding box detection center entirely
                    if self.circle_ever_detected and self.last_circle_cx is not None:
                        x_center = self.last_circle_cx
                        y_center = self.last_circle_cy
                        
                        # Draw the circle detection on visualizer
                        if self.show_window and hasattr(self, 'last_circle_r'):
                            cv2.circle(viz_image, (int(x_center), int(y_center)), int(self.last_circle_r), (0, 255, 255), 2)
                            cv2.circle(viz_image, (int(x_center), int(y_center)), 3, (0, 0, 255), -1)
            except Exception as circle_err:
                self.get_logger().warn(f"Hough Circle detection failed: {str(circle_err)}")

        return x_center, y_center


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloDetectorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
