# 用于测试 RMSerialDriver，发布 wz 到 /cmd_vel_wz
# 可直接运行：python3 test_cmd_vel_wz_pub.py

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class CmdVelWzPublisher(Node):
    def __init__(self):
        super().__init__('cmd_vel_wz_pub')
        self.publisher_ = self.create_publisher(Float32, '/cmd_vel_wz', 10)
        self.timer = self.create_timer(0.3, self.timer_callback)  # 每秒发布一次

    def timer_callback(self):
        msg = Float32()
        msg.data = 0.5   # wz (rad/s)
        self.publisher_.publish(msg)
        self.get_logger().info(f'Published: wz={msg.data}')


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelWzPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

## 运行
# python3 test_cmd_vel_wz_pub.py