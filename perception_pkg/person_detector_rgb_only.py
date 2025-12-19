#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import ros2_numpy as ros_numpy
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool, String
from ultralytics import YOLO
from cv_bridge import CvBridge

MIN_DIST = 100000           # pixel² - person is about 1 m. away
MAX_DIST = 30000            # pixel² - person is about 3 m. away
SAFE_DIST = 1.5             # meters - safe following distance
CENTER_THRESHOLD = 0.15     # Propotion - How much the person should be near center of image

class PersonDetectorRGBNode(Node):
    def __init__(self):
        super().__init__("person_detector_rgb_node")
        
        # ROS parameters
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)    
        self.declare_parameter('color_topic', '/camera/image_raw')
        self.declare_parameter('camera_frame', 'camera_rgb_optical_frame')
        
        color_topic = self.get_parameter('color_topic').value
        self.camera_frame = self.get_parameter('camera_frame').value
        
        self.get_logger().info("Starting RGB-only person detector (no depth sensor)")
        
        # Load YOLO model
        self.get_logger().info("Loading YOLO model...")
        self.model = YOLO("yolo11m-seg.pt")
        self.bridge = CvBridge()
        self.get_logger().info("YOLO model loaded")
        
        # Subscribe to camera topic
        self.color_sub = self.create_subscription(
            Image, color_topic, self.detect_person, 10)
        
        # Publishers
        self.goal_pub = self.create_publisher(
            PointStamped, "/perception/person_goal", 10)
        self.detected_pub = self.create_publisher(
            Bool, "/perception/person_detected", 10)
        self.debug_image_pub = self.create_publisher(
            Image, "/perception/debug_image", 10)
        self.info_pub = self.create_publisher(
            String, "/perception/detection_info", 10)
        
        self.get_logger().info(f"Subscribed to: {color_topic}")
        self.get_logger().info("Waiting for camera data...")
    
    def detect_person(self, color_msg):
        try:
            # Convert ROS image to numpy array
            image = ros_numpy.numpify(color_msg)
            img_h, img_w = image.shape[:2]
            
            # Run YOLO to detect people (class 0 = person)
            results = self.model(image, classes=[0], verbose=False)
            detections = results[0].boxes
            
            # Find the best person to follow
            best_person = None
            best_score = -1.0
            
            if detections is not None and len(detections) > 0:
                for box in detections:
                    x_center, y_center, width, height = box.xywh[0].cpu().numpy()
                    confidence = float(box.conf[0].cpu().numpy())
                    box_area = float(width * height)
                    
                    # Calculate how centered the person is (0 = center, 1 = edge)
                    distance_x = abs((x_center / img_w) - 0.5)  
                    distance_y = abs((y_center / img_h) - 0.5)
                    center_distance = np.sqrt(distance_x**2 + distance_y**2)

                    # Score = centered + high confidence + close = better
                    score = (1.0 - center_distance) * confidence * (box_area / 10000.0)
                    
                    if score > best_score:
                        best_score = score
                        best_person = {
                            'box_area': box_area,
                            'center_x': x_center,
                            'center_y': y_center,
                            'distance_x': (x_center / img_w) - 0.5,
                            'confidence': confidence
                        }
            
            # Detection status message
            person_detected = Bool()
            
            if best_person is not None:
                person_detected.data = True
                
                box_area = best_person['box_area']
                
                # Estimate distance based on bounding box size
                if box_area >= MIN_DIST:
                    estimated_distance = 1.0 
                elif box_area <= MAX_DIST:
                    estimated_distance = 3.0 
                else:
                    # From 1.0 - 3.0 meters
                    ratio = (box_area - MAX_DIST) / (MIN_DIST - MAX_DIST)
                    estimated_distance = 3.0 - (ratio * 2.0)

                # FOV of the camera (~ 1.2 rad = 69°)
                fov = 1.2
                angle_rad = best_person['distance_x'] * fov
                
                # Calculate distance to move toward the person
                goal_distance = max(0.5, estimated_distance - SAFE_DIST)
                goal_x = goal_distance * np.cos(angle_rad)
                goal_y = goal_distance * np.sin(angle_rad)
                
                # Create goal message
                goal = PointStamped()
                goal.header.stamp = self.get_clock().now().to_msg()
                goal.header.frame_id = self.camera_frame
                goal.point.x = float(goal_x)
                goal.point.y = float(goal_y)
                goal.point.z = 0.0
                
                self.goal_pub.publish(goal)
                
                # Log
                self.get_logger().info(f"✅ Person | Area: {box_area:.0f} px² | Estimate Distance: {estimated_distance:.2f} m. | Goal: ({goal_x:.2f}, {goal_y:.2f}) | ", throttle_duration_sec=1.0)
                
                # Additional info
                info = String()
                info.data = (f"Person: area={box_area:.0f} px², est_dist={estimated_distance:.2f} m., angle={np.degrees(angle_rad):.1f}°, conf={best_person['confidence']:.2f}")
                self.info_pub.publish(info)
                
            else:
                person_detected.data = False
                self.get_logger().info("❌ No person detected", throttle_duration_sec=2.0)
            
            self.detected_pub.publish(person_detected)
            
            # Debug Image
            debug_image = results[0].plot()
            debug_msg = self.bridge.cv2_to_imgmsg(debug_image, "bgr8")
            debug_msg.header = color_msg.header
            self.debug_image_pub.publish(debug_msg)
            
        except Exception as e:
            self.get_logger().error(f"Error in detection: {e}")
            import traceback
            traceback.print_exc()

def main(args=None):
    rclpy.init(args=args)
    node = PersonDetectorRGBNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()