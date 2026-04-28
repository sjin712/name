import rclpy as rp
import numpy as np
import math
from rclpy.node import Node
from rclpy.qos import QoSProfile
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist
from erp42_msgs.msg import ControlMessage

class state:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, v=0.0):
        self.x = x
        self.y = y
        self.yaw = yaw
        self.v = v

class stanley():
    def __init__(self):
        self.L = 1.24
        self.hdr = 0.0
        self.ctr = 0.0

        self.kv = 0.5
    
    def norm_angle(self,angle):
        while angle > np.pi:
            angle -= 2.0 * np.pi

        while angle < -np.pi:
            angle += 2.0 * np.pi

        return angle
    
    def cal_target(self, state, cx, cy):
        fx = state.x + self.L * np.cos(state.yaw) / 2.0
        fy = state.y + self.L * np.sin(state.yaw) / 2.0

        dx = [fx - point_x for point_x in cx]
        dy = [fy - point_y for point_y in cy]

        d = np.hypot(dx, dy)
        target_ind = int(np.argmin(d))
        
        front_axle_vec = [-np.cos(state.yaw + np.pi / 2), -np.sin(state.yaw + np.pi / 2)]

        error_front_axle = np.dot(
            [dx[target_ind], dy[target_ind]], front_axle_vec)

        return target_ind, error_front_axle

    def stan_control(self, state, cx, cy, cyaw, h_gain, c_gain):
        current_target_ind, error_front_axle = self.cal_target(state, cx, cy)
        theta_e = self.norm_angle(cyaw[current_target_ind] - state.yaw) * h_gain
        
        #abs_error = abs(error_front_axle)

        #if abs_error > 0.4:
        #     c_gain = 0.5
        #else:
        #    c_gain = 0.1

        #print(f"현재 실시간 c_gain = {c_gain}")

        theta_d = np.arctan2(c_gain * error_front_axle ,self.kv + state.v)

        delta = theta_d + theta_e

        if abs(error_front_axle) < 0.05 and abs(theta_e) < math.radians(1.0):
            delta = 0.0

        delta = np.clip(delta, math.radians(-28), math.radians(28))

        return delta
    
class teststanley(Node):
    def __init__(self):
        super().__init__('stanley_control')

        self.vehicle_state = state()
        self.calcul = stanley()

        self.cx = []
        self.cy = []
        self.cyaw = []

        self.path_sub = self.create_subscription(Path , '/local_path', self.path_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/localization/kinematic_state', self.odom_callback, 10)
        self.cmd_pub = self.create_publisher(ControlMessage, '/cmd_msg', 10)

        self.timer = self.create_timer(0.01, self.control_loop)

    def path_callback(self, msg):
        self.cx = [pose.pose.position.x for pose in msg.poses]
        self.cy = [pose.pose.position.y for pose in msg.poses]

        self.cyaw=[0.0] * len(self.cx)

        self.get_logger().info("경로 수신중")

    def odom_callback(self, msg):
        self.vehicle_state.x = msg.pose.pose.position.x
        self.vehicle_state.y = msg.pose.pose.position.y

        self.vehicle_state.v = msg.twist.twist.linear.x

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        self.vehicle_state.yaw = math.atan2(siny_cosp, cosy_cosp)

    def control_loop(self):
        if not self.cx or not self.cy:
            return

        delta = self.calcul.stan_control(self.vehicle_state, self.cx, self.cy, self.cyaw, 0.5, 0.24)

        cmd_msg = ControlMessage()
        cmd_msg.steer = int(math.degrees(-delta))
        cmd_msg.estop = 0
        cmd_msg.gear = 2

        #active_speed = 70 - (abs(math.degrees(delta)) * 10)
        cmd_msg.speed = 120 #int(np.clip(active_speed, 30, 70))


        self.cmd_pub.publish(cmd_msg)

def main(args=None):
    rp.init(args=args)
    node = teststanley()
    rp.spin(node)
    node.destroy_node()
    rp.shutdown()

if __name__ == '__main__':
    main()      
