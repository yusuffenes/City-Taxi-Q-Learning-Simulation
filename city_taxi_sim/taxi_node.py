#!/usr/bin/env python3

import json
import math
import os
import random
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


@dataclass
class Cell:
    x: int
    y: int


@dataclass
class Customer:
    cid: int
    pickup: Cell
    dropoff: Cell
    status: str


class TaxiNode(Node):
    # 0:N, 1:S, 2:E, 3:W, 4:PICKUP, 5:DROPOFF
    MOVES = [(0, 1), (0, -1), (1, 0), (-1, 0)]
    ROAD_LINES = {-8, -4, 0, 4, 8}

    def __init__(self):
        super().__init__('taxi_node')
        self.marker_pub = self.create_publisher(MarkerArray, '/taxi_markers', 10)
        self.path_pub = self.create_publisher(Path, '/taxi_path', 10)
        self.red_pub = self.create_publisher(Bool, '/traffic_light_red', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)

        self.timer = self.create_timer(0.2, self.update)

        self.min_c = -9
        self.max_c = 9
        self.depot = Cell(-8, -8)
        self.pos = Cell(self.depot.x, self.depot.y)

        self.customers = [
            Customer(1, Cell(-8, -8), Cell(8, 8), 'waiting'),
            Customer(2, Cell(-4, 8), Cell(8, -4), 'waiting'),
            Customer(3, Cell(8, -8), Cell(-8, 4), 'waiting'),
            Customer(4, Cell(4, 8), Cell(-4, -8), 'waiting'),
            Customer(5, Cell(-8, 4), Cell(8, 4), 'waiting'),
            Customer(6, Cell(8, 0), Cell(-8, 0), 'waiting'),
        ]

        self.phase = 'IDLE'  # IDLE, TO_PICKUP, TO_DROPOFF
        self.active_customer = None

        self.path_hist = Path()
        self.path_hist.header.frame_id = 'map'

        # Q-learning (stabilized for faster learning)
        self.q = {}
        self.alpha = 0.18
        self.gamma = 0.96
        self.epsilon = 0.35
        self.epsilon_min = 0.03
        self.epsilon_decay = 0.995
        self.max_episode_steps = 180
        self.ep_steps = 0
        self.ep_reward = 0.0
        self.episodes = 0

        self.q_file = os.path.expanduser('~/.city_taxi_q_table.json')
        self.load_q_table()

        self.rides_done = 0
        self.failed_episodes = 0
        self.timeouts = 0
        self.red_violations = 0
        self.total_distance = 0.0
        self.total_fare = 0.0
        self.last_event = 'start'

        self.get_logger().info('Taxi node started: simplified city + improved Q-learning active.')

    @staticmethod
    def color(r, g, b, a=1.0):
        c = ColorRGBA()
        c.r = r
        c.g = g
        c.b = b
        c.a = a
        return c

    @staticmethod
    def point(x, y, z=0.0):
        p = Point()
        p.x = float(x)
        p.y = float(y)
        p.z = float(z)
        return p

    @staticmethod
    def manhattan(a: Cell, b: Cell):
        return abs(a.x - b.x) + abs(a.y - b.y)

    @staticmethod
    def dist(a: Cell, b: Cell):
        return math.hypot(a.x - b.x, a.y - b.y)

    @staticmethod
    def eq(a: Cell, b: Cell):
        return a.x == b.x and a.y == b.y

    def current_target(self):
        if self.active_customer is None:
            return self.depot
        if self.phase == 'TO_PICKUP':
            return self.active_customer.pickup
        return self.active_customer.dropoff

    def state_key(self):
        target = self.current_target()
        phase_id = 0 if self.phase == 'TO_PICKUP' else 1
        return f'{self.pos.x},{self.pos.y},{phase_id},{target.x},{target.y}'

    def ensure_q(self, key):
        if key not in self.q:
            # mild optimistic init speeds early exploration
            self.q[key] = [0.4, 0.4, 0.4, 0.4, 0.0, 0.0]

    def get_q(self, key):
        self.ensure_q(key)
        return self.q[key]

    def save_q_table(self):
        try:
            with open(self.q_file, 'w', encoding='utf-8') as f:
                json.dump(self.q, f)
        except OSError:
            pass

    def load_q_table(self):
        if not os.path.exists(self.q_file):
            return
        try:
            with open(self.q_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if isinstance(data, dict):
                self.q = data
        except (OSError, json.JSONDecodeError):
            self.q = {}

    def is_red_light(self):
        now_sec = self.get_clock().now().nanoseconds / 1e9
        return (now_sec % 9.0) < 5.0

    @staticmethod
    def in_intersection(c: Cell):
        return abs(c.x) <= 1 and abs(c.y) <= 1

    def on_road(self, c: Cell):
        return c.x in self.ROAD_LINES or c.y in self.ROAD_LINES

    def dynamic_closure_active(self):
        now_sec = self.get_clock().now().nanoseconds / 1e9
        return (now_sec % 16.0) < 8.0

    def is_blocked(self, c: Cell):
        blocks = [
            (-7, -5, -3, -1),
            (1, 3, -3, -1),
            (-3, -1, 5, 7),
            (5, 7, 5, 7),
            (-7, -5, 1, 3),
            (1, 3, 1, 3),
            (-3, -1, -7, -5),
            (5, 7, -7, -5),
            (3, 5, -1, 1),
            (-1, 1, 3, 5),
        ]
        for xmin, xmax, ymin, ymax in blocks:
            if xmin <= c.x <= xmax and ymin <= c.y <= ymax:
                return True

        if -1 <= c.x <= 1 and -5 <= c.y <= -3:
            return True
        if self.dynamic_closure_active() and -5 <= c.x <= -3 and -1 <= c.y <= 1:
            return True

        return False

    def valid_cell(self, c: Cell):
        if c.x < self.min_c or c.x > self.max_c or c.y < self.min_c or c.y > self.max_c:
            return False
        if not self.on_road(c):
            return False
        if self.is_blocked(c):
            return False
        return True

    def next_cell(self, c: Cell, action: int):
        dx, dy = self.MOVES[action]
        return Cell(c.x + dx, c.y + dy)

    def action_mask(self, pos: Cell):
        mask = [0] * 6

        for a in range(4):
            if self.valid_cell(self.next_cell(pos, a)):
                mask[a] = 1

        if self.active_customer is None:
            return mask

        if self.phase == 'TO_PICKUP' and self.eq(pos, self.active_customer.pickup):
            mask[4] = 1
        if self.phase == 'TO_DROPOFF' and self.eq(pos, self.active_customer.dropoff):
            mask[5] = 1

        return mask

    def choose_action(self, s_key, mask):
        valid = [i for i, m in enumerate(mask) if m == 1]
        if not valid:
            return 0

        if random.random() < self.epsilon:
            return random.choice(valid)

        qv = self.get_q(s_key)
        best = max(qv[a] for a in valid)
        best_actions = [a for a in valid if abs(qv[a] - best) < 1e-9]
        return random.choice(best_actions)

    def max_next_q(self, s2_key, mask2):
        valid = [i for i, m in enumerate(mask2) if m == 1]
        if not valid:
            return 0.0
        qv = self.get_q(s2_key)
        return max(qv[a] for a in valid)

    def update_q(self, s_key, action, reward, s2_key, mask2, done):
        qv = self.get_q(s_key)
        target = reward if done else reward + self.gamma * self.max_next_q(s2_key, mask2)
        qv[action] = qv[action] + self.alpha * (target - qv[action])

    def reset_episode(self, reason: str):
        self.failed_episodes += 1
        self.last_event = reason
        self.pos = Cell(self.depot.x, self.depot.y)
        self.ep_steps = 0
        self.ep_reward = 0.0
        self.path_hist.poses.clear()

        if self.active_customer is not None and self.phase != 'IDLE':
            self.active_customer.status = 'waiting'
        self.active_customer = None
        self.phase = 'IDLE'

        self.episodes += 1
        self.epsilon = max(self.epsilon_min, self.epsilon * self.epsilon_decay)
        self.save_q_table()

    def finish_ride(self):
        if self.active_customer is None:
            return
        d = self.dist(self.active_customer.pickup, self.active_customer.dropoff)
        self.total_fare += max(0.0, 20.0 + 2.2 * d - 1.0 * self.red_violations)
        self.active_customer.status = 'done'
        self.active_customer = None
        self.phase = 'IDLE'
        self.rides_done += 1
        self.last_event = 'ride_done'

        self.episodes += 1
        self.epsilon = max(self.epsilon_min, self.epsilon * self.epsilon_decay)
        self.save_q_table()

    def dispatch_customer(self):
        waiting = [c for c in self.customers if c.status == 'waiting']
        if not waiting:
            for c in self.customers:
                c.status = 'waiting'
            waiting = self.customers

        self.active_customer = min(waiting, key=lambda c: self.manhattan(self.pos, c.pickup))
        self.phase = 'TO_PICKUP'
        self.ep_steps = 0
        self.ep_reward = 0.0
        self.last_event = f'dispatch C{self.active_customer.cid}'

    def rl_step(self):
        if self.phase == 'IDLE' or self.active_customer is None:
            self.dispatch_customer()

        self.ep_steps += 1
        if self.ep_steps > self.max_episode_steps:
            self.timeouts += 1
            self.reset_episode('timeout>36s')
            return

        s_key = self.state_key()
        mask = self.action_mask(self.pos)
        action = self.choose_action(s_key, mask)

        reward = -0.8
        done = False
        old_pos = Cell(self.pos.x, self.pos.y)
        target_before = self.current_target()
        d_before = self.manhattan(old_pos, target_before)

        if action <= 3:
            nxt = self.next_cell(self.pos, action)
            if not self.valid_cell(nxt):
                reward -= 28.0
                self.last_event = 'blocked_move'
            else:
                self.pos = nxt
                self.total_distance += self.dist(old_pos, self.pos)

                target_after = self.current_target()
                d_after = self.manhattan(self.pos, target_after)
                reward += 1.2 * (d_before - d_after)

                if self.is_red_light() and self.in_intersection(self.pos):
                    reward -= 12.0
                    self.red_violations += 1
                    self.last_event = 'red_violation'

        elif action == 4:  # pickup
            if self.active_customer is not None and self.phase == 'TO_PICKUP' and self.eq(self.pos, self.active_customer.pickup):
                reward += 30.0
                self.phase = 'TO_DROPOFF'
                self.active_customer.status = 'picked'
                self.last_event = f'picked C{self.active_customer.cid}'
            else:
                reward -= 18.0
                self.last_event = 'illegal_pickup'

        else:  # dropoff
            if self.active_customer is not None and self.phase == 'TO_DROPOFF' and self.eq(self.pos, self.active_customer.dropoff):
                reward += 80.0
                done = True
                self.last_event = f'dropoff C{self.active_customer.cid}'
            else:
                reward -= 18.0
                self.last_event = 'illegal_dropoff'

        self.ep_reward += reward

        s2_key = self.state_key()
        mask2 = self.action_mask(self.pos)
        self.update_q(s_key, action, reward, s2_key, mask2, done)

        if done:
            self.finish_ride()

    def build_policy_marker(self, arr, stamp):
        if self.active_customer is None or self.phase == 'IDLE':
            return

        target = self.current_target()

        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = stamp
        marker.ns = 'policy'
        marker.id = 300
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.13
        marker.color = self.color(0.05, 0.25, 0.95, 0.95)

        cur = Cell(self.pos.x, self.pos.y)
        marker.points.append(self.point(cur.x, cur.y, 0.08))

        seen = set()
        for _ in range(90):
            if self.eq(cur, target):
                break
            if (cur.x, cur.y) in seen:
                break
            seen.add((cur.x, cur.y))

            phase_id = 0 if self.phase == 'TO_PICKUP' else 1
            fake_key = f'{cur.x},{cur.y},{phase_id},{target.x},{target.y}'
            qv = self.get_q(fake_key)

            valid = []
            for a in range(4):
                if self.valid_cell(self.next_cell(cur, a)):
                    valid.append(a)
            if not valid:
                break

            best = max(qv[a] for a in valid)
            action = random.choice([a for a in valid if abs(qv[a] - best) < 1e-9])
            nxt = self.next_cell(cur, action)
            marker.points.append(self.point(nxt.x, nxt.y, 0.08))
            cur = nxt

        arr.markers.append(marker)

    def build_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        taxi = Marker()
        taxi.header.frame_id = 'map'
        taxi.header.stamp = stamp
        taxi.ns = 'taxi'
        taxi.id = 1
        taxi.type = Marker.CUBE
        taxi.action = Marker.ADD
        taxi.pose.position = self.point(self.pos.x, self.pos.y, 0.25)
        taxi.scale.x = 0.9
        taxi.scale.y = 0.55
        taxi.scale.z = 0.45
        taxi.color = self.color(1.0, 0.82, 0.0)
        arr.markers.append(taxi)

        if self.active_customer is not None:
            target = self.current_target()
            goal = Marker()
            goal.header.frame_id = 'map'
            goal.header.stamp = stamp
            goal.ns = 'taxi'
            goal.id = 2
            goal.type = Marker.SPHERE
            goal.action = Marker.ADD
            goal.pose.position = self.point(target.x, target.y, 0.35)
            goal.scale.x = 0.45
            goal.scale.y = 0.45
            goal.scale.z = 0.45
            goal.color = self.color(0.1, 0.95, 0.55)
            arr.markers.append(goal)

        waiting = Marker()
        waiting.header.frame_id = 'map'
        waiting.header.stamp = stamp
        waiting.ns = 'customers'
        waiting.id = 100
        waiting.type = Marker.SPHERE_LIST
        waiting.action = Marker.ADD
        waiting.scale.x = 0.55
        waiting.scale.y = 0.55
        waiting.scale.z = 0.55
        waiting.color = self.color(1.0, 0.35, 0.85)

        drop = Marker()
        drop.header.frame_id = 'map'
        drop.header.stamp = stamp
        drop.ns = 'customers'
        drop.id = 101
        drop.type = Marker.CUBE_LIST
        drop.action = Marker.ADD
        drop.scale.x = 0.5
        drop.scale.y = 0.5
        drop.scale.z = 0.5
        drop.color = self.color(0.1, 0.65, 1.0)

        lid = 110
        for c in self.customers:
            if c.status == 'waiting':
                waiting.points.append(self.point(c.pickup.x, c.pickup.y, 0.3))
                drop.points.append(self.point(c.dropoff.x, c.dropoff.y, 0.3))
                label = Marker()
                label.header.frame_id = 'map'
                label.header.stamp = stamp
                label.ns = 'customers'
                label.id = lid
                lid += 1
                label.type = Marker.TEXT_VIEW_FACING
                label.action = Marker.ADD
                label.pose.position = self.point(c.pickup.x, c.pickup.y, 1.1)
                label.scale.z = 0.35
                label.color = self.color(0.05, 0.05, 0.05)
                label.text = f'C{c.cid}'
                arr.markers.append(label)

        arr.markers.append(waiting)
        arr.markers.append(drop)

        light = Marker()
        light.header.frame_id = 'map'
        light.header.stamp = stamp
        light.ns = 'traffic'
        light.id = 3
        light.type = Marker.CYLINDER
        light.action = Marker.ADD
        light.pose.position = self.point(0, 0, 0.8)
        light.scale.x = 0.7
        light.scale.y = 0.7
        light.scale.z = 1.6
        light.color = self.color(0.95, 0.1, 0.1) if self.is_red_light() else self.color(0.1, 0.9, 0.1)
        arr.markers.append(light)

        hud = Marker()
        hud.header.frame_id = 'map'
        hud.header.stamp = stamp
        hud.ns = 'hud'
        hud.id = 10
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position = self.point(-8.7, 8.8, 2.1)
        hud.scale.z = 0.40
        hud.color = self.color(0.05, 0.05, 0.05)
        wait_n = len([c for c in self.customers if c.status == 'waiting'])
        hud.text = (
            f'phase:{self.phase} rides:{self.rides_done} fail:{self.failed_episodes} tmo:{self.timeouts} '
            f'wait:{wait_n} eps:{self.epsilon:.2f} step:{self.ep_steps}/{self.max_episode_steps} '
            f'R:{self.ep_reward:.1f} ev:{self.last_event}'
        )
        arr.markers.append(hud)

        self.build_policy_marker(arr, stamp)

        return arr

    def append_path(self):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position = self.point(self.pos.x, self.pos.y, 0.0)
        ps.pose.orientation.w = 1.0
        self.path_hist.poses.append(ps)
        self.path_hist.header.stamp = ps.header.stamp
        if len(self.path_hist.poses) > 2200:
            self.path_hist.poses = self.path_hist.poses[-2200:]

    @staticmethod
    def ray_circle_distance(px, py, dx, dy, cx, cy, radius):
        ox = px - cx
        oy = py - cy
        b = 2.0 * (dx * ox + dy * oy)
        c = ox * ox + oy * oy - radius * radius
        disc = b * b - 4.0 * c
        if disc < 0.0:
            return None
        root = math.sqrt(disc)
        t1 = (-b - root) / 2.0
        t2 = (-b + root) / 2.0
        vals = [t for t in (t1, t2) if t > 0.0]
        return min(vals) if vals else None

    @staticmethod
    def ray_boundary_distance(px, py, dx, dy, limit=9.0):
        cand = []
        if abs(dx) > 1e-9:
            for xw in (-limit, limit):
                t = (xw - px) / dx
                if t > 0.0:
                    y = py + t * dy
                    if -limit <= y <= limit:
                        cand.append(t)
        if abs(dy) > 1e-9:
            for yw in (-limit, limit):
                t = (yw - py) / dy
                if t > 0.0:
                    x = px + t * dx
                    if -limit <= x <= limit:
                        cand.append(t)
        return min(cand) if cand else limit

    def publish_scan(self):
        circles = [
            (-6.0, -2.0, 1.4),
            (2.0, -2.0, 1.4),
            (-2.0, 6.0, 1.4),
            (6.0, 6.0, 1.4),
            (-6.0, 2.0, 1.4),
            (2.0, 2.0, 1.4),
            (-2.0, -6.0, 1.4),
            (6.0, -6.0, 1.4),
            (0.0, -4.0, 1.1),
        ]
        if self.dynamic_closure_active():
            circles.append((-4.0, 0.0, 1.1))

        scan = LaserScan()
        scan.header.frame_id = 'map'
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.radians(4.0)
        scan.scan_time = 0.2
        scan.time_increment = 0.0
        scan.range_min = 0.05
        scan.range_max = 9.0

        ranges = []
        ang = scan.angle_min
        while ang <= scan.angle_max + 1e-6:
            dx = math.cos(ang)
            dy = math.sin(ang)
            dist = self.ray_boundary_distance(self.pos.x, self.pos.y, dx, dy, scan.range_max)
            for cx, cy, r in circles:
                hit = self.ray_circle_distance(self.pos.x, self.pos.y, dx, dy, cx, cy, r)
                if hit is not None:
                    dist = min(dist, hit)
            ranges.append(max(scan.range_min, min(scan.range_max, dist)))
            ang += scan.angle_increment

        scan.ranges = ranges
        self.scan_pub.publish(scan)

    def update(self):
        self.rl_step()
        self.append_path()

        red = Bool()
        red.data = self.is_red_light()
        self.red_pub.publish(red)
        self.path_pub.publish(self.path_hist)
        self.marker_pub.publish(self.build_markers())
        self.publish_scan()


def main(args=None):
    rclpy.init(args=args)
    node = TaxiNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_q_table()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
