#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


class CityWorldNode(Node):
    def __init__(self):
        super().__init__('city_world_node')
        self.pub = self.create_publisher(MarkerArray, '/city_markers', 10)
        self.timer = self.create_timer(0.5, self.publish_markers)

    @staticmethod
    def make_color(r, g, b, a=1.0):
        c = ColorRGBA()
        c.r = r
        c.g = g
        c.b = b
        c.a = a
        return c

    @staticmethod
    def make_point(x, y, z=0.0):
        p = Point()
        p.x = x
        p.y = y
        p.z = z
        return p

    def publish_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        now_sec = self.get_clock().now().nanoseconds / 1e9

        coords = [-8.0, -4.0, 0.0, 4.0, 8.0]

        ground = Marker()
        ground.header.frame_id = 'map'
        ground.header.stamp = stamp
        ground.ns = 'city'
        ground.id = 0
        ground.type = Marker.CUBE
        ground.action = Marker.ADD
        ground.pose.position = self.make_point(0.0, 0.0, -0.05)
        ground.scale.x = 20.0
        ground.scale.y = 20.0
        ground.scale.z = 0.1
        ground.color = self.make_color(0.95, 0.96, 0.92, 1.0)
        arr.markers.append(ground)

        road = Marker()
        road.header.frame_id = 'map'
        road.header.stamp = stamp
        road.ns = 'city'
        road.id = 1
        road.type = Marker.LINE_LIST
        road.action = Marker.ADD
        road.scale.x = 1.05
        road.color = self.make_color(0.46, 0.46, 0.46)
        for y in coords:
            road.points.append(self.make_point(-9.0, y, 0.02))
            road.points.append(self.make_point(9.0, y, 0.02))
        for x in coords:
            road.points.append(self.make_point(x, -9.0, 0.02))
            road.points.append(self.make_point(x, 9.0, 0.02))
        arr.markers.append(road)

        lane = Marker()
        lane.header.frame_id = 'map'
        lane.header.stamp = stamp
        lane.ns = 'city'
        lane.id = 3
        lane.type = Marker.LINE_LIST
        lane.action = Marker.ADD
        lane.scale.x = 0.10
        lane.color = self.make_color(1.0, 1.0, 1.0, 0.9)
        for y in coords:
            for x0 in (-8, -5, -2, 1, 4, 7):
                lane.points.append(self.make_point(float(x0), y, 0.03))
                lane.points.append(self.make_point(float(x0 + 1), y, 0.03))
        for x in coords:
            for y0 in (-8, -5, -2, 1, 4, 7):
                lane.points.append(self.make_point(x, float(y0), 0.03))
                lane.points.append(self.make_point(x, float(y0 + 1), 0.03))
        arr.markers.append(lane)

        import random
        random.seed(42)  # For consistent city look
        for i, (bx, by) in enumerate([
            (-6.0, -2.0), (2.0, -2.0), (-2.0, 6.0), (6.0, 6.0),
            (-6.0, 2.0), (2.0, 2.0), (-2.0, -6.0), (6.0, -6.0),
        ]):
            building = Marker()
            building.header.frame_id = 'map'
            building.header.stamp = stamp
            building.ns = 'buildings'
            building.id = 100 + i
            building.type = Marker.CUBE
            building.action = Marker.ADD
            building.scale.x = 2.2 + random.uniform(-0.2, 0.2)
            building.scale.y = 2.2 + random.uniform(-0.2, 0.2)
            height = random.uniform(1.0, 3.5)
            building.scale.z = height
            building.pose.position = self.make_point(bx, by, height / 2.0)
            
            # Varied colors (gray, blueish, beige)
            colors = [
                (0.67, 0.76, 0.88, 0.95),
                (0.55, 0.55, 0.60, 0.95),
                (0.85, 0.80, 0.75, 0.95),
                (0.40, 0.50, 0.65, 0.95)
            ]
            c = random.choice(colors)
            building.color = self.make_color(*c)
            arr.markers.append(building)
            
        # Add Trees
        for i, (tx, ty) in enumerate([
            (-7.0, -3.0), (-5.0, -3.0), (1.0, -3.0), (3.0, -3.0),
            (-3.0, 5.0), (-1.0, 5.0), (5.0, 5.0), (7.0, 5.0),
            (-3.0, -7.0), (-1.0, -7.0), (5.0, -7.0), (7.0, -7.0),
            (-7.0, 1.0), (-5.0, 1.0), (1.0, 1.0), (3.0, 1.0)
        ]):
            trunk = Marker()
            trunk.header.frame_id = 'map'
            trunk.header.stamp = stamp
            trunk.ns = 'trees'
            trunk.id = 200 + i * 2
            trunk.type = Marker.CYLINDER
            trunk.action = Marker.ADD
            trunk.scale.x = 0.2
            trunk.scale.y = 0.2
            trunk.scale.z = 0.4
            trunk.pose.position = self.make_point(tx, ty, 0.2)
            trunk.color = self.make_color(0.4, 0.2, 0.0)
            
            leaves = Marker()
            leaves.header.frame_id = 'map'
            leaves.header.stamp = stamp
            leaves.ns = 'trees'
            leaves.id = 200 + i * 2 + 1
            leaves.type = Marker.SPHERE
            leaves.action = Marker.ADD
            leaves.scale.x = 0.8
            leaves.scale.y = 0.8
            leaves.scale.z = 0.8
            leaves.pose.position = self.make_point(tx, ty, 0.5)
            leaves.color = self.make_color(0.1, 0.6, 0.1)
            
            arr.markers.append(trunk)
            arr.markers.append(leaves)

        pickup = Marker()
        pickup.header.frame_id = 'map'
        pickup.header.stamp = stamp
        pickup.ns = 'zones'
        pickup.id = 10
        pickup.type = Marker.SPHERE_LIST
        pickup.action = Marker.ADD
        pickup.scale.x = 0.72
        pickup.scale.y = 0.72
        pickup.scale.z = 0.72
        pickup.color = self.make_color(0.0, 0.75, 0.0)
        pickup.points = [
            self.make_point(-8.0, -8.0),
            self.make_point(-4.0, 8.0),
            self.make_point(8.0, -8.0),
            self.make_point(4.0, 8.0),
        ]
        arr.markers.append(pickup)

        dropoff = Marker()
        dropoff.header.frame_id = 'map'
        dropoff.header.stamp = stamp
        dropoff.ns = 'zones'
        dropoff.id = 11
        dropoff.type = Marker.CUBE_LIST
        dropoff.action = Marker.ADD
        dropoff.scale.x = 0.72
        dropoff.scale.y = 0.72
        dropoff.scale.z = 0.72
        dropoff.color = self.make_color(0.0, 0.45, 0.95)
        dropoff.points = [
            self.make_point(8.0, 8.0),
            self.make_point(8.0, -4.0),
            self.make_point(-8.0, 4.0),
            self.make_point(-4.0, -8.0),
        ]
        arr.markers.append(dropoff)

        closure = Marker()
        closure.header.frame_id = 'map'
        closure.header.stamp = stamp
        closure.ns = 'dynamic'
        closure.id = 20
        closure.type = Marker.CUBE
        closure.action = Marker.ADD
        closure.scale.x = 2.0
        closure.scale.y = 2.0
        closure.scale.z = 0.2
        closure.pose.position = self.make_point(0.0, -4.0, 0.1)
        closure.color = self.make_color(0.95, 0.2, 0.2, 0.65)
        arr.markers.append(closure)

        closure_text = Marker()
        closure_text.header.frame_id = 'map'
        closure_text.header.stamp = stamp
        closure_text.ns = 'dynamic'
        closure_text.id = 21
        closure_text.type = Marker.TEXT_VIEW_FACING
        closure_text.action = Marker.ADD
        closure_text.pose.position = self.make_point(0.0, -4.0, 1.15)
        closure_text.scale.z = 0.70
        closure_text.color = self.make_color(0.1, 0.1, 0.1)
        closure_text.text = 'Road Closed'
        arr.markers.append(closure_text)

        closure2 = Marker()
        closure2.header.frame_id = 'map'
        closure2.header.stamp = stamp
        closure2.ns = 'dynamic'
        closure2.id = 22
        closure2.type = Marker.CUBE
        closure2.action = Marker.ADD
        closure2.scale.x = 2.0
        closure2.scale.y = 2.0
        closure2.scale.z = 0.2
        closure2.pose.position = self.make_point(-4.0, 0.0, 0.1)
        active = (now_sec % 16.0) < 8.0
        closure2.color = self.make_color(0.98, 0.5, 0.15, 0.70 if active else 0.18)
        arr.markers.append(closure2)

        closure2_text = Marker()
        closure2_text.header.frame_id = 'map'
        closure2_text.header.stamp = stamp
        closure2_text.ns = 'dynamic'
        closure2_text.id = 23
        closure2_text.type = Marker.TEXT_VIEW_FACING
        closure2_text.action = Marker.ADD
        closure2_text.pose.position = self.make_point(-4.0, 0.0, 1.15)
        closure2_text.scale.z = 0.55
        closure2_text.color = self.make_color(0.1, 0.1, 0.1)
        closure2_text.text = 'Dynamic Closure' if active else 'Route Open'
        arr.markers.append(closure2_text)

        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = CityWorldNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
