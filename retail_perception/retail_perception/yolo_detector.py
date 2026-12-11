"""YOLO-based item detector. Same interface as the stub:
    service  /detect_items  (retail_interfaces/srv/DetectItems)
    topic    /detected_items (visualization_msgs/MarkerArray)
    topic    /detections/image (annotated camera image, for debugging and the demo)
    TF       item_<name> frames for each detected item

Designed to be camera-agnostic (simulation or a real RealSense):
  * inputs are only standard ROS topics: colour image, depth image, camera_info, TF
  * depth in 32FC1 (metres, Gazebo) or 16UC1 (millimetres, RealSense) is handled
  * intrinsics come from camera_info, the camera pose from TF (world file or hand-eye calibration)
  * model file, class names and product sizes come from parameters / a catalogue YAML

Pipeline per request:
  YOLO box -> median depth over the box centre -> 3D point in the optical frame
  -> TF to base_link (front face of the item) -> item centre = face + depth/2 along +x
"""
import os
import threading

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped, Vector3
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformBroadcaster, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from retail_interfaces.msg import DetectedItem
from retail_interfaces.srv import DetectItems



class YoloDetector(Node):
    def __init__(self):
        super().__init__('yolo_detector')
        share = get_package_share_directory('retail_perception')
        p = self.declare_parameter
        self.model_path = p('model_path', os.path.join(share, 'models', 'retail_yolov8n.pt')).value
        self.catalogue_yaml = p('catalogue_yaml', os.path.join(share, 'config', 'perception_stub.yaml')).value
        self.color_topic = p('color_topic', '/camera/color/image_raw').value
        self.depth_topic = p('depth_topic', '/camera/depth/image_raw').value
        self.info_topic = p('info_topic', '/camera/color/camera_info').value
        self.base_frame = p('base_frame', 'base_link').value
        self.conf_threshold = p('conf_threshold', 0.4).value
        self.depth_roi = p('depth_roi_fraction', 0.4).value     # central part of the box used for depth
        self.min_depth = p('min_depth', 0.1).value
        self.max_depth = p('max_depth', 3.0).value
        self.device = p('device', 'cpu').value

        # product catalogue: sizes and grasp types (like a retail product database)
        cfg = yaml.safe_load(open(self.catalogue_yaml))
        params = next(iter(cfg.values()))['ros__parameters']
        self.catalogue = {n: {'size': list(params[n]['size']),
                              'grasp_type': params[n].get('grasp_type', 'suction')}
                          for n in params['item_names']}

        if self.device == 'cpu':
            os.environ.setdefault('CUDA_VISIBLE_DEVICES', '')   # skip the slow, noisy GPU probe
        from ultralytics import YOLO                     # imported here so the node starts fast on errors
        self.model = YOLO(self.model_path)
        self.class_names = self.model.names              # {id: name}, from training
        self.get_logger().info(f'Loaded {self.model_path} with classes {self.class_names}')

        # warm-up: run once on a blank image so the first real request is fast
        self.model.predict(np.zeros((480, 848, 3), dtype=np.uint8), device=self.device, verbose=False)
        self.get_logger().info('YOLO warm-up done')

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.color, self.depth, self.K, self.cam_frame = None, None, None, None

        cb = ReentrantCallbackGroup()
        self.create_subscription(Image, self.color_topic, self.on_color, 5, callback_group=cb)
        self.create_subscription(Image, self.depth_topic, self.on_depth, 5, callback_group=cb)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, 5, callback_group=cb)
        self.create_service(DetectItems, 'detect_items', self.on_detect, callback_group=cb)
        # self.marker_pub = self.create_publisher(MarkerArray, 'detected_items', 10)
        self.image_pub = self.create_publisher(Image, 'detections/image', 2)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.get_logger().info('YOLO detector ready, serving /detect_items')

    # ---------------- inputs ----------------
    def on_color(self, msg):
        with self.lock:
            self.color = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.cam_frame = msg.header.frame_id

    def on_depth(self, msg):
        d = self.bridge.imgmsg_to_cv2(msg, 'passthrough')
        if msg.encoding == '16UC1':                      # RealSense: millimetres
            d = d.astype(np.float32) / 1000.0
        else:                                            # Gazebo 32FC1: metres
            d = d.astype(np.float32)
        with self.lock:
            self.depth = d

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    # ---------------- geometry ----------------
    def depth_at_box(self, depth, x0, y0, x1, y1):
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        hw, hh = (x1 - x0) * self.depth_roi / 2, (y1 - y0) * self.depth_roi / 2
        u0, u1 = int(max(cx - hw, 0)), int(min(cx + hw, depth.shape[1] - 1)) + 1
        v0, v1 = int(max(cy - hh, 0)), int(min(cy + hh, depth.shape[0] - 1)) + 1
        roi = depth[v0:v1, u0:u1]
        valid = roi[np.isfinite(roi) & (roi > self.min_depth) & (roi < self.max_depth)]
        return float(np.median(valid)) if valid.size else None

    def camera_to_base(self, point):
        tf = self.tf_buffer.lookup_transform(self.base_frame, self.cam_frame, rclpy.time.Time())
        t, q = tf.transform.translation, tf.transform.rotation
        R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        return R @ np.asarray(point) + np.array([t.x, t.y, t.z])

    # ---------------- service ----------------
    def on_detect(self, request, response):
        with self.lock:
            color = None if self.color is None else self.color.copy()
            depth = None if self.depth is None else self.depth.copy()
        if color is None or depth is None or self.K is None:
            response.success, response.message = False, 'no camera data yet'
            return response

        result = self.model.predict(color, conf=self.conf_threshold, device=self.device, verbose=False)[0]
        self.image_pub.publish(self.bridge.cv2_to_imgmsg(result.plot(), 'bgr8'))

        # best detection per class
        best = {}
        for cls, conf, xyxy in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist(),
                                   result.boxes.xyxy.tolist()):
            name = self.class_names[int(cls)]
            if name in self.catalogue and (name not in best or conf > best[name][0]):
                best[name] = (conf, xyxy)

        wanted = list(request.names) if request.names else list(best.keys())
        fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
        missing = []
        for name in wanted:
            if name not in best:
                missing.append(f'{name} (not detected)')
                continue
            conf, (x0, y0, x1, y1) = best[name]
            d = self.depth_at_box(depth, x0, y0, x1, y1)
            if d is None:
                missing.append(f'{name} (no valid depth)')
                continue
            u, v = (x0 + x1) / 2, (y0 + y1) / 2
            face_cam = [(u - cx) * d / fx, (v - cy) * d / fy, d]           # optical frame
            try:
                face = self.camera_to_base(face_cam)
            except Exception as e:
                missing.append(f'{name} (TF error: {e})')
                continue
            size = self.catalogue[name]['size']
            centre = face + np.array([size[0] / 2.0, 0.0, 0.0])          # shelf items face -x

            item = DetectedItem()
            item.name = name
            item.pose.header.frame_id = self.base_frame
            item.pose.header.stamp = self.get_clock().now().to_msg()
            item.pose.pose.position.x, item.pose.pose.position.y, item.pose.pose.position.z = map(float, centre)
            item.pose.pose.orientation.w = 1.0
            item.size = Vector3(x=float(size[0]), y=float(size[1]), z=float(size[2]))
            item.grasp_type = self.catalogue[name]['grasp_type']
            item.confidence = float(conf)
            response.items.append(item)

            tf = TransformStamped()
            tf.header = item.pose.header
            tf.child_frame_id = f'item_{name}'
            tf.transform.translation.x = item.pose.pose.position.x
            tf.transform.translation.y = item.pose.pose.position.y
            tf.transform.translation.z = item.pose.pose.position.z
            tf.transform.rotation = item.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)

        response.success = len(missing) == 0
        response.message = 'all items found' if response.success else 'not found: ' + ', '.join(missing)
        self.get_logger().info(f'detect_items {wanted} -> {len(response.items)} found; {response.message}')
        # self.publish_markers(response.items)
        return response

    # def publish_markers(self, items):
    #     arr = MarkerArray()
    #     clear = Marker()
    #     clear.action = Marker.DELETEALL
    #     arr.markers.append(clear)
    #     for i, it in enumerate(items):
    #         m = Marker()
    #         m.header.frame_id = self.base_frame
    #         m.ns, m.id, m.type, m.action = 'yolo_items', i, Marker.CUBE, Marker.ADD
    #         m.pose = it.pose.pose
    #         m.scale.x, m.scale.y, m.scale.z = it.size.x, it.size.y, it.size.z
    #         m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.3, 0.5
    #         arr.markers.append(m)
    #         t = Marker()
    #         t.header.frame_id = self.base_frame
    #         t.ns, t.id, t.type, t.action = 'yolo_labels', i, Marker.TEXT_VIEW_FACING, Marker.ADD
    #         t.pose.position.x = it.pose.pose.position.x
    #         t.pose.position.y = it.pose.pose.position.y
    #         t.pose.position.z = it.pose.pose.position.z + it.size.z / 2 + 0.03
    #         t.pose.orientation.w = 1.0
    #         t.scale.z = 0.025
    #         t.color.r = t.color.g = t.color.b = t.color.a = 1.0
    #         t.text = f'{it.name} {it.confidence:.2f}'
    #         arr.markers.append(t)
    #     self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = YoloDetector()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()