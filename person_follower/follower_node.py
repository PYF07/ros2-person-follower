"""Follow the detected person at a safe distance."""

import csv
import math
import os

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker

from person_follower.geometry import bearing, clamp, distance, focal_length

PERIOD = 0.1

PARAMETERS = {
    'image_width': 416,
    'image_height': 312,
    'camera_tilt': 0.33,
    'horizontal_fov': 1.085595,
    'person_height': 1.7,
    'follow_distance': 2.2,
    'linear_gain': 0.6,
    'angular_gain': 1.2,
    'max_linear': 0.26,
    'max_reverse': 0.2,
    'max_angular': 0.9,
    'lost_after': 1.5,
    'search_speed': 0.5,
    'slow_distance': 0.8,
    'stop_distance': 0.35,
    'run_time': 120.0,
    'results_file': 'follow_results.csv',
}


class FollowerNode(Node):
    """Search for a person, then keep them centred and at a fixed distance."""

    def __init__(self):
        super().__init__('follower_node')
        for name, default in PARAMETERS.items():
            self.declare_parameter(name, default)
            setattr(self, name, self.get_parameter(name).value)
        self.focal = focal_length(self.image_width, self.horizontal_fov)

        self.target = None         # (bearing, distance), smoothed
        self.last_box_x = None
        self.last_seen = None
        self.search_direction = 1.0
        self.front = self.left = self.right = self.rear = math.inf
        self.state = 'SEARCHING'
        self.start_time = None
        self.first_found = None
        self.times_lost = 0
        self.rows = []
        self.finished = False

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'follower_status', 10)
        self.marker_pub = self.create_publisher(Marker, 'person_marker', 10)
        self.path_pub = self.create_publisher(Path, 'travelled_path', 10)
        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.create_subscription(Detection2DArray, 'person_detections', self.on_detections, 1)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_timer(PERIOD, self.update)
        self.get_logger().info('Follower started, searching for a person.')

    # ------------------------------------------------------------------ inputs

    def now(self):
        """Return the current time in seconds."""
        return self.get_clock().now().nanoseconds / 1e9

    def on_detections(self, message):
        """Pick one person and update the smoothed bearing and distance."""
        if not message.detections:
            return
        if self.last_box_x is None:
            box = max(message.detections, key=lambda d: d.results[0].hypothesis.score).bbox
        else:  # stay with the same person if there are several
            box = min(message.detections,
                      key=lambda d: abs(d.bbox.center.position.x - self.last_box_x)).bbox

        x, y = box.center.position.x, box.center.position.y
        angle = bearing(x, self.image_width, self.focal)
        range_ = distance(y - box.size_y / 2, y + box.size_y / 2, self.image_height,
                          self.focal, self.camera_tilt, self.person_height)
        if self.target is None:
            self.target = (angle, range_)
        else:
            self.target = (0.5 * self.target[0] + 0.5 * angle,
                           0.8 * self.target[1] + 0.2 * range_)
        self.last_box_x = x
        self.last_seen = self.now()
        self.search_direction = 1.0 if angle >= 0 else -1.0

    def on_scan(self, scan):
        """Find the closest obstacle in front, left, right and behind."""
        def closest(low, high):
            values = []
            for i, value in enumerate(scan.ranges):
                angle = math.degrees(scan.angle_min + i * scan.angle_increment)
                angle = (angle - low) % 360.0 + low
                if low <= angle <= high and scan.range_min < value < scan.range_max:
                    values.append(value)
            return min(values, default=math.inf)

        self.front = closest(-25, 25)
        self.left = closest(25, 75)
        self.right = closest(-75, -25)
        self.rear = closest(140, 220)

    def on_odom(self, message):
        """Record the driven path for RViz."""
        position = message.pose.pose.position
        if self.path.poses:
            last = self.path.poses[-1].pose.position
            if math.hypot(position.x - last.x, position.y - last.y) < 0.05:
                return
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.pose = message.pose.pose
        self.path.poses.append(pose)
        self.path_pub.publish(self.path)

    # ----------------------------------------------------------------- control

    def update(self):
        """Run the state machine ten times per second."""
        now = self.now()
        if self.finished or now == 0.0:
            return
        if self.start_time is None:
            self.start_time = now

        visible = self.last_seen is not None and now - self.last_seen < self.lost_after
        self.change_state('FOLLOWING' if visible else 'SEARCHING', now)
        command = self.follow() if visible else self.search()
        self.cmd_pub.publish(command)
        self.report(now, command)

        if self.run_time > 0 and now - self.start_time >= self.run_time:
            self.finish()

    def change_state(self, state, now):
        """Log every change between searching and following."""
        if state == self.state:
            return
        self.state = state
        if state == 'FOLLOWING':
            if self.first_found is None:
                self.first_found = now - self.start_time
            self.get_logger().info(f'Person found, {self.target[1]:.1f} m away. Following.')
        else:
            self.times_lost += 1
            self.target = None
            self.last_box_x = None
            self.get_logger().warn('Person lost. Searching.')

    def search(self):
        """Turn towards the side where the person was last seen."""
        command = Twist()
        command.angular.z = self.search_direction * self.search_speed
        return command

    def follow(self):
        """Turn towards the person and keep the distance, backwards if needed."""
        angle, range_ = self.target
        turn = self.angular_gain * angle
        speed = self.linear_gain * (range_ - self.follow_distance)
        speed = clamp(speed, -self.max_reverse, self.max_linear) * max(math.cos(angle), 0.0)

        if speed > 0.0 and self.front < self.slow_distance:
            # Something is in the way: slow down and turn to the free side.
            free = clamp((self.front - self.stop_distance)
                         / (self.slow_distance - self.stop_distance), 0.0, 1.0)
            speed *= free
            side = 1.0 if self.left > self.right else -1.0
            turn += side * 0.8 * (1.0 - free)
        elif speed < 0.0 and self.rear < self.slow_distance:
            speed = 0.0  # the person comes closer, but there is no room behind

        command = Twist()
        command.linear.x = speed
        command.angular.z = clamp(turn, -self.max_angular, self.max_angular)
        return command

    # ----------------------------------------------------------------- outputs

    def report(self, now, command):
        """Publish the status and store one row of results."""
        following = self.state == 'FOLLOWING'
        text = 'SEARCHING'
        if following:
            angle, range_ = self.target
            text = f'FOLLOWING  {range_:.1f} m  {math.degrees(angle):+.0f} deg'
            self.publish_marker(angle, range_)
        self.status_pub.publish(String(data=text))
        self.rows.append({
            'time_s': round(now - self.start_time, 1),
            'state': self.state,
            'distance_m': round(self.target[1], 2) if following else '',
            'bearing_deg': round(math.degrees(self.target[0]), 1) if following else '',
            'speed_mps': round(command.linear.x, 3),
            'turn_radps': round(command.angular.z, 3),
        })

    def publish_marker(self, angle, range_):
        """Show the estimated position of the person in RViz."""
        marker = Marker()
        marker.header.frame_id = 'base_footprint'
        marker.type = Marker.CYLINDER
        marker.pose.position.x = range_ * math.cos(angle)
        marker.pose.position.y = range_ * math.sin(angle)
        marker.pose.position.z = 0.85
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = 0.4
        marker.scale.z = 1.7
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.1, 0.7, 0.2, 0.9
        marker.lifetime.nanosec = 500_000_000
        self.marker_pub.publish(marker)

    def finish(self):
        """Stop the robot, print a summary and save the results."""
        self.finished = True
        self.cmd_pub.publish(Twist())
        self.status_pub.publish(String(data='FINISHED'))
        path = os.path.abspath(self.results_file)
        with open(path, 'w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=self.rows[0].keys())
            writer.writeheader()
            writer.writerows(self.rows)

        lines = ['', '========== FOLLOWING FINISHED ==========']
        if self.first_found is None:
            lines.append('No person was found.')
        else:
            rows = [r for r in self.rows if r['time_s'] >= self.first_found]
            seen = [r for r in rows if r['state'] == 'FOLLOWING']
            mean_distance = sum(r['distance_m'] for r in seen) / len(seen)
            mean_angle = sum(abs(r['bearing_deg']) for r in seen) / len(seen)
            driven = sum(abs(r['speed_mps']) for r in self.rows) * PERIOD
            lines += [
                f'Person found after:    {self.first_found:.1f} s',
                f'Person kept in view:   {100 * len(seen) / len(rows):.0f} %',
                f'Times lost:            {self.times_lost}',
                f'Mean distance:         {mean_distance:.2f} m '
                f'(goal {self.follow_distance:.2f} m)',
                f'Mean angle off centre: {mean_angle:.1f} deg',
                f'Distance driven:       {driven:.1f} m',
            ]
        lines += [f'Saved to:              {path}',
                  '========================================']
        self.get_logger().info('\n'.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = FollowerNode()
    # One executor for the whole run. rclpy.spin_once(node) would start over on
    # every call, and on a busy computer the detections then arrive late.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.finished:
            executor.spin_once(timeout_sec=0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
