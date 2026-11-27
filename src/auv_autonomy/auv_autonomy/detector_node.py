import copy
import json
import time
from pathlib import Path
import cv2
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from vision_msgs.msg import Detection2DArray
from cv_bridge import CvBridge
from object_detection.pipeline import ShapeColourPipeline,draw_records
from object_detection.detector_node import make_detection
from object_detection.legacy_bridge import task_label
from .ros_utils import seconds
from .runtime import rig,run,latest_sensor_qos
from .timing import is_fresh


class ThreeCameraDetector(Node):
    def __init__(self):
        super().__init__('three_camera_detector')
        share=Path(get_package_share_directory('object_detection'))
        self.declare_parameter('model_path',str(share/'weights/shape3_from_best4.torchscript'))
        self.declare_parameter('show_window',True)
        self.declare_parameter('detector_total_rate',12.)
        self.declare_parameter('conf_threshold',.3)
        self.declare_parameter('device','cpu')
        self.declare_parameter('cpu_threads',2)
        self.rig=rig(self)
        # Same colour thresholds as the original detector, plus thin-structure colour
        # evidence for 1.6 cm flare rods (docs/PERCEPTION.md); the original mode is unchanged.
        # Grey-world colour constancy before the hue decision (water removes red with range;
        # a camera with fixed white balance sees the pool cyan). docs/PERCEPTION.md.
        self.declare_parameter('white_balance','gray_world')
        # Colour after YOLO: 'water_contrast' = the object's ratio to the water beside it in linear
        # RGB with a fitted model (config/colour_model.json; refit for a real pool with
        # scripts/fit_colour_model.py); 'hue_ranges' = the HSV hue votes of v3.1 (grey world).
        # Measured on held-out simulator views: docs/VALIDATION.md (colour after YOLO).
        self.declare_parameter('colour_method','water_contrast')
        self.declare_parameter('colour_model',str(share/'config/colour_model.json'))
        self.declare_parameter('recover_blue_flares', False)
        period = 1. / max(1., self.get_parameter('detector_total_rate').value)
        colour_config=dict(json.loads((share/'config/colour.json').read_text()),thin_flare_evidence=True,
                           white_balance=self.get_parameter('white_balance').value,
                           method=self.get_parameter('colour_method').value,
                           model_path=self.get_parameter('colour_model').value,
                           recover_blue_flares=self.get_parameter('recover_blue_flares').value)
        # A secondary camera gets one inference per five slots. Allow one
        # skipped inference in the water model's colour-confirmation window.
        water_colour = colour_config['method'] == 'water_contrast'
        colour_config['bridge_uncertain_colour'] = water_colour
        slots = 10 if water_colour else 5
        colour_config['track_max_age'] = max(float(colour_config.get('track_max_age', .8)), slots * period + .4)
        self.pipeline=ShapeColourPipeline(self.get_parameter('model_path').value,
            colour_config,confidence=self.get_parameter('conf_threshold').value,
            device=self.get_parameter('device').value,cpu_threads=self.get_parameter('cpu_threads').value)
        water_model=getattr(getattr(self.pipeline,'classifier',None),'water_model',None)
        if water_model is not None:
            # Say which data the colour model was fitted on: a simulator-fitted model must be refitted
            # on footage of the real pool before its colours are trusted there (docs/CALIBRATION.md).
            self.get_logger().info('colour after YOLO: water_contrast, model %s fitted on: %s'%(
                self.get_parameter('colour_model').value,water_model.model.get('provenance','unknown data')))
        else:
            self.get_logger().info('colour after YOLO: hue_ranges (white balance %s)'%self.get_parameter('white_balance').value)
        self.bridge=CvBridge();self.frames={};self.last={};self.turn=0
        self.names=['front','back','down'];self.detection_publishers={}
        self.raw_stamps={};self.inference_ms=0.;self.state='IDLE';self.reversing=False;self.priority='front'
        self.colour_pub=self.create_publisher(String,'/perception/colours',10)
        self.heartbeat=self.create_publisher(String,'/perception/heartbeat',10)
        for name in self.names:
            self.create_subscription(Image,'/'+name+'_camera/image_raw',
                lambda msg,n=name:self.on_image(n,msg),latest_sensor_qos())
            self.detection_publishers[name]=self.create_publisher(Detection2DArray,'/perception/detections/'+name,10)
        self.create_timer(period,self.process)
        self.create_timer(.1,self.publish_heartbeat)
        self.create_subscription(String,'/mission/status',self.on_status,10)
        self.create_subscription(Twist,'/cmd_vel',lambda msg:setattr(self,'reversing',msg.linear.x<-.03),10)

    def on_image(self,name,msg):
        self.frames[name]=msg;self.raw_stamps[name]=seconds(msg.header.stamp)

    def on_status(self,msg):
        try:
            status=json.loads(msg.data)
            self.state=status.get('state','IDLE');self.priority=status.get('camera','front')
        except (ValueError,TypeError,AttributeError):pass

    def publish_heartbeat(self):
        values=dict(self.raw_stamps or self.last)
        values['_processed']=self.last.copy();values['_inference_ms']=self.inference_ms
        self.heartbeat.publish(String(data=json.dumps(values)))

    def process(self):
        # The mission coordinator names the camera that matters for its current state;
        # reverse motion promotes the rear camera. The up camera is handled by task perception.
        requested=getattr(self,'priority','front')
        primary='back' if self.reversing else (requested if requested in ('front','down','back') else 'front')
        others=[name for name in self.names if name!=primary]
        schedule=[primary,others[0],primary,others[1],primary]
        name=schedule[self.turn%len(schedule)];self.turn+=1
        if name not in self.frames:return
        msg=self.frames[name];t=seconds(msg.header.stamp)
        now=self.get_clock().now().nanoseconds*1e-9
        if t==self.last.get(name) or not is_fresh(now,t,.65):return
        try:
            image=self.bridge.imgmsg_to_cv2(msg,'bgr8')
            began=time.perf_counter()
            records=self.pipeline.process(image,name,t)
            self.inference_ms=1000*(time.perf_counter()-began)
            out=Detection2DArray();out.header=copy.deepcopy(msg.header)
            out.header.frame_id=self.rig[name][2]
            for record in records:
                # Keep uncoloured shapes as conservative obstacles.
                out.detections.append(make_detection(out.header,out.header.frame_id,
                    record['bbox'],task_label(record),record['confidence']))
            self.detection_publishers[name].publish(out);self.last[name]=t
            self.colour_pub.publish(String(data=json.dumps({'camera':name,'stamp':t,'objects':records})))
            self.publish_heartbeat()
            if self.get_parameter('show_window').value:
                cv2.imshow('Autonomy: shapes + OpenCV '+name,draw_records(image,records));cv2.waitKey(1)
        except Exception as error:
            self.get_logger().error(str(error),throttle_duration_sec=3.)


def main():
    try:run(ThreeCameraDetector)
    finally:cv2.destroyAllWindows()
