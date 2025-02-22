#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float64


class AdaptiveController(Node):

    def __init__(self):
        super().__init__('adaptive_controller')
        
        # Subscriber to the reference position
        self.command_subscriber = self.create_subscription(Float64, 'reference_position', self.command_callback, 10)
        self.reference_position = 0.0

        # Publisher
        self.publisher_ = self.create_publisher(Int32, 'adaptive_output', 10)

        # Timer
        timer_period = 0.01  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def command_callback(self, msg):
        self.reference_position = msg.data
        self.get_logger().info('Received: "%s"' % msg.data)

    def timer_callback(self):
        msg = Int32()
        msg.data = 1
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing: "%s"' % msg.data)