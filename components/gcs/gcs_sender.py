#!/usr/bin/env python3
import time
import threading
import json
from flask import Flask, request, jsonify, send_from_directory
from flask_cors import CORS

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

app = Flask(__name__, static_folder='.')
CORS(app)

# Global ROS 2 Node instance
gcs_node = None

class GcsSenderNode(Node):
    def __init__(self):
        super().__init__('gcs_sender')
        self.publisher_ = self.create_publisher(String, '/request', 10)
        self.subscription_ = self.create_subscription(
            String,
            '/drone/status',
            self.status_callback,
            10
        )
        self.latest_status = "Waiting for connection..."
        self.logs = []
        self.get_logger().info("GCS ROS 2 Node initialized. Ready to publish/subscribe.")

    def status_callback(self, msg):
        self.latest_status = msg.data
        log_entry = f"Status Update: {msg.data}"
        self.logs.append(log_entry)
        if len(self.logs) > 50:
            self.logs.pop(0)
        self.get_logger().info(log_entry)

    def send_command(self, cmd_text):
        msg = String()
        msg.data = cmd_text
        self.publisher_.publish(msg)
        log_entry = f"Sent Command: {cmd_text}"
        self.logs.append(log_entry)
        if len(self.logs) > 50:
            self.logs.pop(0)
        self.get_logger().info(log_entry)

    def execute_automated_sequence(self):
        self.get_logger().info("Starting GCS automated mission sequence in 5 seconds...")
        time.sleep(5.0)

        # 1. Request status
        self.send_command("status")
        time.sleep(3.0)

        # # 2. Arm the drone
        # self.send_command("arm")
        # time.sleep(5.0)

        # 3. Take off
        self.send_command("takeoff")
        time.sleep(15.0)

        # 4. Fly to a coordinate
        self.send_command("goto 5 5 -2")
        time.sleep(20.0)

        # 5. Land the drone
        self.send_command("land")
        time.sleep(10.0)
        
        self.get_logger().info("GCS automated sequence completed.")

@app.route('/')
def serve_index():
    return send_from_directory('.', 'index.html')

@app.route('/api/status', methods=['GET'])
def get_status():
    global gcs_node
    if gcs_node is None:
        return jsonify({"error": "ROS 2 node not initialized"}), 503
    return jsonify({
        "status": gcs_node.latest_status,
        "logs": gcs_node.logs
    })

@app.route('/api/command', methods=['POST'])
def post_command():
    global gcs_node
    if gcs_node is None:
        return jsonify({"error": "ROS 2 node not initialized"}), 503
    
    data = request.json or {}
    command = data.get("command", "")
    
    if not command:
        return jsonify({"error": "Command is required"}), 400

    if command == "takeoff_sequence":
        # Run arm then takeoff sequence in a background thread to prevent blocking Flask
        def run_takeoff():
            # gcs_node.send_command("arm")
            # time.sleep(3.0)
            gcs_node.send_command("takeoff")
        
        threading.Thread(target=run_takeoff).start()
        return jsonify({"status": "success", "message": "Triggered takeoff sequence (arm + takeoff)"})
    
    elif command == "kill_enemy":
        # Move 1m relative (1 0 0)
        gcs_node.send_command("move 1 0 0")
        return jsonify({"status": "success", "message": "Triggered kill enemy command (move 1 0 0)"})
    
    else:
        # Send raw command
        gcs_node.send_command(command)
        return jsonify({"status": "success", "message": f"Sent raw command: {command}"})

@app.route('/api/sequence', methods=['POST'])
def trigger_sequence():
    global gcs_node
    if gcs_node is None:
        return jsonify({"error": "ROS 2 node not initialized"}), 503
    
    threading.Thread(target=gcs_node.execute_automated_sequence).start()
    return jsonify({"status": "success", "message": "Automated mission sequence started"})

def ros2_spin_thread():
    global gcs_node
    rclpy.init()
    gcs_node = GcsSenderNode()
    rclpy.spin(gcs_node)
    gcs_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    # Start ROS 2 node in a separate thread
    ros_thread = threading.Thread(target=ros2_spin_thread, daemon=True)
    ros_thread.start()
    
    # Run the web server (listens on all interfaces so docker host can access it)
    app.run(host='0.0.0.0', port=5000, debug=False)
