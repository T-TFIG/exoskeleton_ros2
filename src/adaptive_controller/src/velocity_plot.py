#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import collections
from threading import Lock
import numpy as np

class VelocityPlotter(Node):
    def __init__(self):
        super().__init__('velocity_plotter')
        self.subscription = self.create_subscription(
            Float32,
            '/velocity_thing',
            self.velocity_callback,
            10
        )
        
        # Initialize data structures with thread-safe lock
        self.lock = Lock()
        self.velocity_data = collections.deque(maxlen=100)  # Store last 100 points
        self.time_data = collections.deque(maxlen=100)
        self.start_time = self.get_clock().now().nanoseconds / 1e9

        # Setup the plot
        self.fig, self.ax = plt.subplots(figsize=(10, 6))  # Make the figure a bit larger
        self.line, = self.ax.plot([], [], 'bo-', label='Velocity')
        self.ax.set_title("Real-time Velocity Plot")
        self.ax.set_xlabel("Time (s)")
        self.ax.set_ylabel("Velocity")
        self.ax.grid(True)
        
        # Set initial view limits
        self.ax.set_xlim(0, 10)  # Show first 10 seconds
        self.ax.set_ylim(-1, 1)   # Set reasonable initial y-limits
        self.ax.legend()
        
        # Initialize animation
        self.ani = FuncAnimation(
            self.fig, 
            self.update_plot,
            init_func=self.init_plot,
            interval=100,  # Update every 100ms
            blit=False    # Set to False to ensure grid updates
        )

    def velocity_callback(self, msg):
        current_time = self.get_clock().now().nanoseconds / 1e9 - self.start_time
        with self.lock:
            self.velocity_data.append(msg.data)
            self.time_data.append(current_time)
        self.get_logger().info(f'Received velocity: {msg.data:.2f}')

    def init_plot(self):
        self.line.set_data([], [])
        return self.line,

    def update_plot(self, frame):
        with self.lock:
            if len(self.time_data) > 0:
                # Convert deques to lists for plotting
                time_list = list(self.time_data)
                velocity_list = list(self.velocity_data)
                
                # Update line data
                self.line.set_data(time_list, velocity_list)
                
                # Adjust x-axis limit to show last 10 seconds of data
                if time_list:
                    x_min = max(0, time_list[-1] - 10)
                    self.ax.set_xlim(x_min, x_min + 10)
                    
                    # Adjust y-axis limits based on data
                    if velocity_list:
                        y_min = min(velocity_list)
                        y_max = max(velocity_list)
                        margin = (y_max - y_min) * 0.1 if y_max != y_min else 0.1
                        self.ax.set_ylim(y_min - margin, y_max + margin)
        
        return self.line,

def main(args=None):
    rclpy.init(args=args)
    node = VelocityPlotter()
    
    # Create a timer for ROS2 callbacks
    def timer_callback():
        rclpy.spin_once(node, timeout_sec=0)
    
    # Setup timer for ROS2 callbacks (100Hz)
    timer = node.create_timer(0.01, timer_callback)
    
    try:
        plt.show()  # This will block and run the matplotlib event loop
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()