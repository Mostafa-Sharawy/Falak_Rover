import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class LocalPlannerNode(Node):
    def __init__(self):
        super().__init__('local_planner_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_raw')
        self.declare_parameter('course_end_topic', '/course_end')

        self.declare_parameter('robot_radius', 0.22)     
        self.declare_parameter('safety_margin', 0.15)   
        self.declare_parameter('max_speed', 0.30)      
        self.declare_parameter('max_turn', 1.0)          
        self.declare_parameter('stop_distance', 0.35)     

        self.declare_parameter('lookahead', 2.0)         
        self.declare_parameter('fov_deg', 160.0)          
        self.declare_parameter('heading_step_deg', 5.0)
        self.declare_parameter('turn_gain', 1.5)
        self.declare_parameter('straight_bias', 0.3)      

        self.declare_parameter('end_free_distance', 3.5)  
        self.declare_parameter('end_free_time', 3.0)      
        self.declare_parameter('min_obstacles_before_end', 1)

        p = self.get_parameter
        self.r_safe = p('robot_radius').value + p('safety_margin').value
        self.max_speed = p('max_speed').value
        self.max_turn = p('max_turn').value
        self.stop_dist = p('stop_distance').value
        self.lookahead = p('lookahead').value
        self.fov = math.radians(p('fov_deg').value)
        self.step = math.radians(p('heading_step_deg').value)
        self.turn_gain = p('turn_gain').value
        self.bias = p('straight_bias').value
        self.end_dist = p('end_free_distance').value
        self.end_time = p('end_free_time').value
        self.min_obs = p('min_obstacles_before_end').value

        half = self.fov / 2.0
        self.headings = np.arange(-half, half + 1e-6, self.step)

        self.cmd_pub = self.create_publisher(Twist, p('cmd_vel_topic').value, 10)
        self.end_pub = self.create_publisher(Bool, p('course_end_topic').value, 10)
        self.create_subscription(LaserScan, p('scan_topic').value,
                                 self.scan_cb, qos_profile_sensor_data)

        self.blocked_count = 0        
        self.was_blocked = False
        self.free_since = None        
        self.course_ended = False
        self.get_logger().info('local_planner_node started')



    def scan_cb(self, msg: LaserScan):
        if self.course_ended:
            self.publish_cmd(0.0, 0.0)
            return

        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

        valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < self.lookahead)
        x = ranges[valid] * np.cos(angles[valid])
        y = ranges[valid] * np.sin(angles[valid])

        # free distance along each candidate heading
        free = np.full(len(self.headings), self.lookahead)
        for i, th in enumerate(self.headings):
            along = x * math.cos(th) + y * math.sin(th)
            side = np.abs(-x * math.sin(th) + y * math.cos(th))
            hit = (along > 0.0) & (side < self.r_safe)
            if np.any(hit):
                free[i] = min(self.lookahead, float(along[hit].min()))

        score = free / self.lookahead - self.bias * np.abs(self.headings) / (self.fov / 2.0)
        best = int(np.argmax(score))
        best_heading = float(self.headings[best])
        best_free = float(free[best])

        straight_free = float(free[int(np.argmin(np.abs(self.headings)))])
        self.update_course_end(straight_free)

        if best_free < self.stop_dist:
            left = float(np.mean(free[self.headings > 0])) if np.any(self.headings > 0) else 0.0
            right = float(np.mean(free[self.headings < 0])) if np.any(self.headings < 0) else 0.0
            self.publish_cmd(0.0, self.max_turn if left >= right else -self.max_turn)
            return

        angular = float(np.clip(self.turn_gain * best_heading, -self.max_turn, self.max_turn))
        linear = self.max_speed * min(1.0, best_free / self.lookahead)
        linear *= max(0.0, math.cos(best_heading))  
        self.publish_cmd(linear, angular)



    def update_course_end(self, straight_free):
        now = self.get_clock().now().nanoseconds / 1e9


        blocked = straight_free < self.lookahead * 0.75
        if blocked and not self.was_blocked:
            self.blocked_count += 1
        self.was_blocked = blocked

        if straight_free >= min(self.lookahead, self.end_dist) and \
                self.blocked_count >= self.min_obs:
            if self.free_since is None:
                self.free_since = now
            elif now - self.free_since >= self.end_time:
                self.course_ended = True
                self.end_pub.publish(Bool(data=True))
                self.get_logger().info('Course end detected')
        else:
            self.free_since = None

    def publish_cmd(self, linear, angular):
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = LocalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
