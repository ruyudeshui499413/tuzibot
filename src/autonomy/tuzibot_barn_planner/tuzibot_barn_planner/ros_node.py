"""ROS 2 规划接口，发布占据栅格、姿态路径和含动作的请求结果。"""

from functools import lru_cache
import json
from math import ceil, cos, sin

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .layout import HEADLAND, Layout, Pose
from .planner import Planner


@lru_cache(maxsize=8)
def occupancy(model):
    resolution = 0.10
    cols = ceil((model.length + 2 * HEADLAND) / resolution)
    rows = ceil(model.width / resolution)
    data = []
    racks = [model.rack_bounds(row) for row in range(1, model.rows + 1)]
    for j in range(rows):
        y = (j + 0.5)*resolution
        rack = any(low <= y <= high for low, high in racks)
        for i in range(cols):
            x = (i + 0.5) * resolution - HEADLAND
            blocked = y > model.width or x > model.length + HEADLAND or (rack and 0 <= x <= model.length)
            data.append(100 if blocked else 0)
    return resolution, cols, rows, data


class PlannerNode(Node):
    def __init__(self):
        super().__init__('barn_planner')
        latest = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.maps = self.create_publisher(OccupancyGrid, 'map', latest)
        self.paths = self.create_publisher(Path, 'path', latest)
        self.replies = self.create_publisher(String, 'response', 10)
        self.create_subscription(String, 'request', self.on_request, 10)

    def on_request(self, message):
        reply = {'id': None, 'ok': False}
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        try:
            request = json.loads(message.data)
            if not isinstance(request, dict):
                raise ValueError('规划请求须为 JSON 对象')
            reply['id'] = request['id']
            layout = Layout.from_dict(request['layout'])
            self.publish_map(layout, path.header)
            if request.get('target') is not None:
                legs = Planner(layout).route(Pose(**request['start']), request['target'])
                reply['steps'] = []
                for leg in legs:
                    p = PoseStamped(header=path.header)
                    p.pose.position.x, p.pose.position.y = float(leg.pose.x), float(leg.pose.y)
                    p.pose.orientation.z = sin(leg.pose.yaw/2)
                    p.pose.orientation.w = cos(leg.pose.yaw/2)
                    path.poses.append(p)
                    reply['steps'].append(dict(x=leg.pose.x, y=leg.pose.y, yaw=leg.pose.yaw, action=leg.action))
            reply['ok'] = True
        except (ValueError, TypeError, KeyError, AttributeError) as error:
            reply['error'] = str(error)
        self.paths.publish(path)
        self.replies.publish(String(data=json.dumps(reply, ensure_ascii=False)))

    def publish_map(self, layout, header):
        resolution, width, height, data = occupancy(layout)
        message = OccupancyGrid(header=header, data=data)
        message.info.resolution = resolution
        message.info.width, message.info.height = width, height
        message.info.origin.position.x = -HEADLAND
        message.info.origin.orientation.w = 1.0
        self.maps.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
