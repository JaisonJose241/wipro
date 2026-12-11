"""Perception stub: serves ground-truth item poses through the same interface
as the real detectors (/detect_items service + /detected_items markers).

Used to develop the orchestrator before the camera-based detector is ready.
Item data comes from config/perception_stub.yaml (copied from retail_world.sdf).
"""
import random

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from retail_interfaces.msg import DetectedItem
from retail_interfaces.srv import DetectItems

DEFAULT_ITEMS = ['cereal_box', 'chips_packet', 'bottle', 'soda_can', 'medicine_box']


class PerceptionStub(Node):
    def __init__(self):
        super().__init__('perception_stub')

        self.frame_id = self.declare_parameter('frame_id', 'base_link').value
        self.noise_std = self.declare_parameter('noise_std', 0.0).value
        names = self.declare_parameter('item_names', DEFAULT_ITEMS).value

        # load each item's data: <name>.position, <name>.size, <name>.grasp_type
        self.items = {}
        for name in names:
            pos = self.declare_parameter(f'{name}.position', [0.0, 0.0, 0.0]).value
            size = self.declare_parameter(f'{name}.size', [0.0, 0.0, 0.0]).value
            grasp = self.declare_parameter(f'{name}.grasp_type', 'suction').value
            self.items[name] = {'position': list(pos), 'size': list(size), 'grasp_type': grasp}
        self.picked = set()

        self.srv = self.create_service(DetectItems, 'detect_items', self.on_detect)
        self.create_subscription(String, 'item_picked', self.on_picked, 10)
        # self.marker_pub = self.create_publisher(MarkerArray, 'detected_items', 10)
        # self.create_timer(1.0, self.publish_markers)

        self.get_logger().info(f'Perception stub ready with {len(self.items)} items: {names}')

    # ---------- service ----------
    def on_detect(self, request, response):
        wanted = list(request.names) if request.names else list(self.items.keys())
        missing = []
        for name in wanted:
            if name not in self.items:
                missing.append(f'{name} (unknown)')
            elif name in self.picked:
                missing.append(f'{name} (already picked)')
            else:
                response.items.append(self.make_item(name))

        response.success = len(missing) == 0
        response.message = 'all items found' if response.success else 'not found: ' + ', '.join(missing)
        self.get_logger().info(f'detect_items {wanted} -> {len(response.items)} found; {response.message}')
        return response

    def make_item(self, name):
        data = self.items[name]
        item = DetectedItem()
        item.name = name
        item.pose.header.frame_id = self.frame_id
        item.pose.header.stamp = self.get_clock().now().to_msg()
        x, y, z = (v + random.gauss(0.0, self.noise_std) for v in data['position'])
        item.pose.pose.position.x, item.pose.pose.position.y, item.pose.pose.position.z = x, y, z
        item.pose.pose.orientation.w = 1.0          # items stand upright, aligned with base_link
        item.size = Vector3(x=data['size'][0], y=data['size'][1], z=data['size'][2])
        item.grasp_type = data['grasp_type']
        item.confidence = 1.0
        return item

    # ---------- picked items ----------
    def on_picked(self, msg):
        if msg.data in self.items:
            self.picked.add(msg.data)
            self.get_logger().info(f'{msg.data} marked as picked')
        else:
            self.get_logger().warn(f'item_picked: unknown item "{msg.data}"')

    # ---------- RViz markers ----------
    # def publish_markers(self):
    #     arr = MarkerArray()
    #     clear = Marker()
    #     clear.action = Marker.DELETEALL
    #     arr.markers.append(clear)

    #     for i, (name, data) in enumerate(self.items.items()):
    #         if name in self.picked:
    #             continue
    #         box = Marker()
    #         box.header.frame_id = self.frame_id
    #         box.header.stamp = self.get_clock().now().to_msg()
    #         box.ns, box.id = 'items', i
    #         box.type, box.action = Marker.CUBE, Marker.ADD
    #         box.pose.position.x, box.pose.position.y, box.pose.position.z = data['position']
    #         box.pose.orientation.w = 1.0
    #         box.scale.x, box.scale.y, box.scale.z = data['size']
    #         box.color.r, box.color.g, box.color.b, box.color.a = 1.0, 0.6, 0.0, 0.5
    #         arr.markers.append(box)

    #         label = Marker()
    #         label.header = box.header
    #         label.ns, label.id = 'labels', i
    #         label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
    #         label.pose.position.x = data['position'][0]
    #         label.pose.position.y = data['position'][1]
    #         label.pose.position.z = data['position'][2] + data['size'][2] / 2 + 0.03
    #         label.pose.orientation.w = 1.0
    #         label.scale.z = 0.025
    #         label.color.r = label.color.g = label.color.b = label.color.a = 1.0
    #         label.text = name
    #         arr.markers.append(label)

    #     self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = PerceptionStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()