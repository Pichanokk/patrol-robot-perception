#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import ros2_numpy as ros_numpy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, Bool, String

WARN_DIST = 0.8    # warning distance
STOP_DIST = 0.5    # stop distance
UPDATE_RATE = 10.0 # Hz - how often to check for obstacles

class ObstacleDetectorNode(Node):
    def __init__(self):
        super().__init__("obstacle_detector_node")
        
        # Subscribe to depth camera
        self.depth_sub = self.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw", self.depth_callback, 10)
        
        # Publish obstacle information
        self.distances_pub = self.create_publisher(Float32MultiArray, "/perception/obstacles", 10)
        self.warning_pub = self.create_publisher(Bool, "/perception/obstacle_warning", 10)
        self.info_pub = self.create_publisher(String, "/perception/obstacle_info", 10)
        
        # Store latest depth image
        self.current_depth = None
        
        # Process obstacles at fixed rate
        self.timer = self.create_timer(1.0 / UPDATE_RATE, self.check_obstacles)
        
        self.get_logger().info("Obstacle Detector Node started. Waiting for depth data...")
    
    def depth_callback(self, depth_msg):
        try:
            depth_raw = ros_numpy.numpify(depth_msg)
            self.current_depth = depth_raw.astype(np.float32) / 1000.0  # mm. -> m.
        except Exception as e:
            self.get_logger().error(f"Error reading depth image: {e}")
    
    def check_obstacles(self):
        if self.current_depth is None:
            return
        
        try:
            depth_img = self.current_depth
            img_height, img_width = depth_img.shape

            # Focus on lower part of image (ignore ceiling/lights)
            start_row = int(img_height * 0.3)
            depth_roi = depth_img[start_row:, :]
            
            # Divine into 3 vertical zones: left, center, right
            third = img_width // 3
            left_zone = depth_roi[:, :third]
            center_zone = depth_roi[:, third:2 * third]
            right_zone = depth_roi[:, 2 * third:]
    
            zones = [left_zone, center_zone, right_zone]
            min_distances = []
            closest_obstacle = float('inf')
            
            # Find closest obstacle in each zone
            for zone in zones:
                # Filter out NaN and invalid depths
                valid_depths = zone[
                    ~np.isnan(zone) & 
                    (zone > 0.1) & 
                    (zone < 10.0)
                ]
                
                if len(valid_depths) > 100:
                    # 5th percentile instead of min() to avoid noise
                    distance = float(np.percentile(valid_depths, 5))
                else:
                    distance = float('inf')
                
                min_distances.append(distance)
                if distance < closest_obstacle:
                    closest_obstacle = distance
            
            # Warning message
            warning = Bool()
            if closest_obstacle < STOP_DIST:
                warning.data = True
                status = "STOP"
            elif closest_obstacle < WARN_DIST:
                warning.data = True
                status = "WARNING"
            else:
                warning.data = False
                status = "CLEAR"
            
            # Publish results
            distances_msg = Float32MultiArray()
            distances_msg.data = min_distances
            self.distances_pub.publish(distances_msg)
            self.warning_pub.publish(warning)
            
            # Info message
            info = String()
            info.data = (
                f"L:{min_distances[0]:.2f} m. "
                f"C:{min_distances[1]:.2f} m. "
                f"R:{min_distances[2]:.2f} m. | {status}")
            self.info_pub.publish(info)
            
            # Log
            if warning.data:
                self.get_logger().warn(
                    f"⚠️ {status} | Closest obstacle: {closest_obstacle:.2f} m. | "
                    f"L:{min_distances[0]:.2f} C:{min_distances[1]:.2f} R:{min_distances[2]:.2f}",
                    throttle_duration_sec=1.0
                )
            else:
                self.get_logger().info(
                    f"⚠️ {status} | Min: {closest_obstacle:.2f}m",
                    throttle_duration_sec=5.0
                )
                
        except Exception as e:
            self.get_logger().error(f"Error processing obstacles: {e}")
            import traceback
            traceback.print_exc()

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()