import rclpy as rp
from rclpy.node import Node
from nav_msgs.msg import Path
import pandas as pd
from geometry_msgs.msg import PoseStamped

class testpublisher(Node):
    def __init__(self):
        super().__init__('test_publisher')
        self.declare_parameter('path_file', '/home/sjin712/ACCA2026/src/erp42/erp42_control/erp42_control/complex_path.csv')
        csv_path = self.get_parameter('path_file').value
        
        self.path_pub = self.create_publisher(Path, '/local_path', 10)

        self.path_msg = Path()
        self.path_msg.header.frame_id = 'map'

        dirc = pd.read_csv(csv_path)
        self.get_logger().info('CSV 읽음.')

        for index, row in dirc.iterrows():
            pose = PoseStamped()
            pose.header.frame_id= 'map'
            pose.pose.position.x = float(row['x'])
            pose.pose.position.y = float(row['y'])
            self.path_msg.poses.append(pose)

        self.timer = self.create_timer(0.5, self.timer_callback)

    def timer_callback(self):
            self.path_pub.publish(self.path_msg)

def main(args=None):
    rp.init(args=args)
    node = testpublisher()
    rp.spin(node)
    node.destroy_node()
    rp.shutdown()

if __name__ == '__main__':
    main()      