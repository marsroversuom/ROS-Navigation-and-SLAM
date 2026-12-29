#!/usr/bin/env python3
"""Obstacle-avoidance wandering that yields to Nav2 whenever a goal is active."""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan

ACTIVE_STATES = (GoalStatus.STATUS_ACCEPTED,
                 GoalStatus.STATUS_EXECUTING,
                 GoalStatus.STATUS_CANCELING)


class GoToPoint(Node):
    def __init__(self):
        super().__init__('go_to_point')
        self._linear_speed = 0.5
        self._turn_speed = 1.5
        self._obstacle_distance = 1.0
        self._forward_speed = 0.0
        self._turn_direction = 0.0
        self._last_scan_time = 0.0
        self._hold_until = 0.0
        self._active = {}  # status topic -> is a goal running?

        self._publisher = self.create_publisher(TwistStamped, '/cmd_vel_nav', 10)
        self.create_subscription(
            LaserScan, '/scan', self._scan_callback, qos_profile_sensor_data)

        # Latched QoS, so a goal that started before this node is still seen
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for action in ('navigate_to_pose', 'navigate_through_poses'):
            topic = f'/{action}/_action/status'
            self.create_subscription(
                GoalStatusArray, topic,
                lambda msg, t=topic: self._status_callback(t, msg), status_qos)

        # Nav2 itself acts on /goal_pose; we only listen so we stop at once
        self.create_subscription(PoseStamped, '/goal_pose', self._goal_callback, 10)
        self.create_timer(0.1, self._publish_command)
        self.get_logger().info('Obstacle-avoidance wandering started')

    @staticmethod
    def _sector_minimum(scan, lower, upper):
        distances = []
        for index, distance in enumerate(scan.ranges):
            angle = scan.angle_min + index * scan.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if not lower <= angle <= upper:
                continue
            if math.isinf(distance) and distance > 0.0:
                distances.append(scan.range_max)
            elif (math.isfinite(distance)
                    and scan.range_min <= distance <= scan.range_max):
                distances.append(distance)
        return min(distances) if distances else None

    def _scan_callback(self, scan):
        front = self._sector_minimum(scan, -0.35, 0.35)
        left = self._sector_minimum(scan, 0.35, 1.4)
        right = self._sector_minimum(scan, -1.4, -0.35)

        if front is None:
            self._forward_speed = 0.0
            self._turn_direction = 0.0
        elif front < self._obstacle_distance:
            self._forward_speed = 0.0
            # Pick a side once and keep it, to avoid left-right dithering
            if self._turn_direction == 0.0:
                left = scan.range_max if left is None else left
                right = scan.range_max if right is None else right
                self._turn_direction = 1.0 if left >= right else -1.0
        else:
            self._forward_speed = self._linear_speed
            self._turn_direction = 0.0

        self._last_scan_time = time.monotonic()

    def _goal_callback(self, _pose):
        self._hold_until = time.monotonic() + 2.0  # until Nav2 reports status
        self._publisher.publish(self._new_command())  # zero velocity

    def _status_callback(self, topic, msg):
        active = any(s.status in ACTIVE_STATES for s in msg.status_list)
        if active != self._active.get(topic, False):
            latest = [s.status for s in msg.status_list][-1:]
            self.get_logger().info(f'{topic}: active={active}, status={latest}')
            self._active[topic] = active

    def _new_command(self):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        return command

    def _publish_command(self):
        now = time.monotonic()
        if any(self._active.values()) or now < self._hold_until:
            return  # Nav2 is driving

        command = self._new_command()
        if now - self._last_scan_time <= 0.5:
            command.twist.linear.x = self._forward_speed
            command.twist.angular.z = self._turn_direction * self._turn_speed
        self._publisher.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = GoToPoint()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()