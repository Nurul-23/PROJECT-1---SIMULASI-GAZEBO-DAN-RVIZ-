import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from . import course

COL = {'green': (0.1, 0.9, 0.1), 'red': (0.9, 0.1, 0.1), 'blue': (0.1, 0.3, 0.9),
       'wall': (0.65, 0.45, 0.25), 'stone': (0.6, 0.6, 0.62), 'gold': (0.85, 0.68, 0.15),
       'dirt': (0.48, 0.33, 0.20), 'cream': (0.86, 0.83, 0.72), 'slate': (0.36, 0.38, 0.45), 'darkwood': (0.30, 0.20, 0.10), 'concrete': (0.58, 0.59, 0.62), 'white': (0.92, 0.92, 0.92), 'clay': (0.72, 0.52, 0.32), 'yellow': (0.95, 0.80, 0.10), 'wood': (0.50, 0.34, 0.18), 'thatch': (0.78, 0.62, 0.25), 'black': (0.02, 0.02, 0.02)}


class ArenaMarkers(Node):
    def __init__(self):
        super().__init__('arena_markers')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pub = self.create_publisher(MarkerArray, '/arena_markers', qos)
        arr, self.n = MarkerArray(), 0
        for side in ('left',):   # satu lapangan
            for x, y, c in course.balls(side):
                arr.markers.append(self.mk(Marker.SPHERE, x, y, 0.25, 0.5, 0.5, 0.5, c))
            for (u, v), c in ((course.BLUE_BOX, 'blue'), (course.GREEN_BOX, 'green')):
                x, y = course.world_xy(u, v, side)
                sx, sy, sz = course.BOX_SIZE
                arr.markers.append(self.mk(Marker.CUBE, x, y, sz / 2, sx, sy, sz, c))
            for u, v in course.BLUE_BALLS:
                x, y = course.world_xy(u, v, side)
                d = 2 * course.BLUE_BALL_R
                arr.markers.append(self.mk(Marker.SPHERE, x, y, course.BLUE_BALL_R, d, d, d, 'blue'))
        for cx, cy, sx, sy, yaw in course.WALLS:
            arr.markers.append(self.mk(Marker.CUBE, cx, cy, course.WALL_H / 2, sx, sy, course.WALL_H, course.WALL_COLOR, yaw))
        arr.markers.append(self.mk(Marker.CUBE, 0, 0, -0.011, course.ARENA_W, course.ARENA_H, 0.02, course.FLOOR_COLOR))
        # jalan = pita segitiga selebar ROAD_W (sama persis dengan jalan di Gazebo)
        m = self.mk(Marker.TRIANGLE_LIST, 0, 0, 0.003, 1, 1, 1, course.ROAD_COLOR)
        pts = course.road_points()
        hw = course.ROAD_W / 2
        edge = []
        for k, (x, y) in enumerate(pts):
            a, b = pts[max(0, k - 1)], pts[min(len(pts) - 1, k + 1)]
            d = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
            edge.append(((x - hw * (b[1] - a[1]) / d, y + hw * (b[0] - a[0]) / d),
                         (x + hw * (b[1] - a[1]) / d, y - hw * (b[0] - a[0]) / d)))
        for (l0, r0), (l1, r1) in zip(edge[:-1], edge[1:]):
            for q in (l0, r0, l1, r0, r1, l1):
                m.points.append(Point(x=float(q[0]), y=float(q[1]), z=0.0))
        arr.markers.append(m)
        # grid hitam di lantai
        g = self.mk(Marker.LINE_LIST, 0, 0, 0.008, course.GRID_W, 0, 0, course.GRID_COLOR)
        for x0, y0, x1, y1 in course.grid_lines():
            g.points += [Point(x=float(x0), y=float(y0), z=0.0), Point(x=float(x1), y=float(y1), z=0.0)]
        arr.markers.append(g)
        for side in ('left',):
            for wx, wy, su, sv in course.hut_walls(side):
                arr.markers.append(self.mk(Marker.CUBE, wx, wy, course.HUT_H / 2, su, sv, course.HUT_H, 'darkwood'))
            rx, ry = course.world_xy(course.HUT_ROOF[0], course.HUT_ROOF[1], side)
            arr.markers.append(self.mk(Marker.CUBE, rx, ry, 1.08, 1.8, course.HUT_ROOF[2], 0.06, course.ROOF_COLOR))
        pub.publish(arr)

    def mk(self, typ, x, y, z, sx, sy, sz, color, yaw=0.0):
        m = Marker()
        m.header.frame_id = 'map'
        m.ns, m.id, self.n = 'arena', self.n, self.n + 1
        m.type, m.action = typ, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
        m.color.r, m.color.g, m.color.b = COL[color]
        m.color.a = 1.0
        return m


def main():
    rclpy.init()
    rclpy.spin(ArenaMarkers())
    rclpy.shutdown()
