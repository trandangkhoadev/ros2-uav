#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class GcsSender(Node):
    def __init__(self):
        super().__init__('gcs_sender')
        self.publisher_ = self.create_publisher(String, '/request', 10)
        
        # We will run a test sequence on startup after waiting for other services to initialize
        self.timer = self.create_timer(1.0, self.run_sequence)
        self.step = 0
        self.logger = self.get_logger()
        self.logger.info("GCS Simulator node initialized. Waiting for uav-computer and PX4 to start up...")

    def run_sequence(self):
        self.step += 1
        # Stop timer during execution of sequence to use sleep delays
        self.timer.cancel()

        self.logger.info("Starting GCS automated mission sequence in 10 seconds...")
        time.sleep(10.0)

        # 1. Request status
        self.send_command("status")
        time.sleep(3.0)

        # 2. Arm the drone
        self.send_command("arm")
        time.sleep(5.0)

        # 3. Take off
        self.send_command("takeoff")
        time.sleep(15.0)

        # 4. Fly to a coordinate (e.g., North=5m, East=5m, Altitude=2m -> Down=-2m)
        self.send_command("goto 5 5 -2")
        time.sleep(20.0)

        # 5. Land the drone
        self.send_command("land")
        time.sleep(10.0)
        
        self.logger.info("GCS automated sequence completed.")

    def send_command(self, cmd_text):
        msg = String()
        msg.data = cmd_text
        self.logger.info(f"Publishing GCS Command: '{cmd_text}'")
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = GcsSender()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
