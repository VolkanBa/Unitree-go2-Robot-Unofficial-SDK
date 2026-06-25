#!/usr/bin/env python3
# ==============================================================================
# Publish PLY Point Cloud to ROS2 for Lichtblick Visualization
# ==============================================================================

import sys
import os
import numpy as np
import open3d as o3d
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

class PLYPublisherNode(Node):
    def __init__(self, filepath, topic_name="/point_cloud2"):
        super().__init__('ply_publisher_node')
        self.publisher = self.create_publisher(PointCloud2, topic_name, 10)
        self.filepath = filepath
        self.topic_name = topic_name
        
        # Load point cloud data
        self.get_logger().info(f"Loading PLY file: {filepath}...")
        pcd = o3d.io.read_point_cloud(filepath)
        self.points = np.asarray(pcd.points)
        self.get_logger().info(f"Successfully loaded {len(self.points):,} points.")
        
        # Timer to publish cloud repeatedly (every 2.0s) so it stays visible in the TUI/3D panel
        self.timer = self.create_timer(2.0, self.publish_cloud)

    def publish_cloud(self):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "map"  # Fixed frame
        
        # Package point cloud data into PointCloud2 message
        cloud_msg = point_cloud2.create_cloud_xyz32(header, self.points)
        self.publisher.publish(cloud_msg)
        self.get_logger().info(f"Published point cloud to {self.topic_name}")

def main():
    if len(sys.argv) < 2:
        # Auto-detect latest scan
        script_dir = os.path.dirname(os.path.abspath(__file__))
        scan_dir = os.path.abspath(os.path.join(script_dir, "..", "Scandaten"))
        
        if os.path.exists(scan_dir):
            ply_files = [f for f in os.listdir(scan_dir) if f.endswith('.ply')]
            if ply_files:
                ply_files.sort()
                latest_file = os.path.join(scan_dir, ply_files[-1])
                print(f"No file specified. Auto-detecting latest scan: {latest_file}")
                filepath = latest_file
            else:
                print("Usage: python3 publish_ply.py <path_to_ply_file>")
                sys.exit(1)
        else:
            print("Usage: python3 publish_ply.py <path_to_ply_file>")
            sys.exit(1)
    else:
        filepath = sys.argv[1]

    if not os.path.exists(filepath):
        print(f"Error: File '{filepath}' does not exist.")
        sys.exit(1)

    rclpy.init()
    node = PLYPublisherNode(filepath)
    try:
        print("\n==================================================")
        print(" SOURCING & STREAMING POINT CLOUD TO ROS2")
        print("==================================================")
        print(" Steps to view in Lichtblick:")
        print("  1. Make sure Lichtblick is open and connected to your ROS2 bridge.")
        print("  2. Add a '3D Panel' in Lichtblick.")
        print("  3. Check the box for '/point_cloud2' topic.")
        print("  4. Set the Fixed Frame to 'map'.")
        print("==================================================\n")
        print("Press Ctrl+C to stop streaming.")
        
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nStopping publisher node...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
