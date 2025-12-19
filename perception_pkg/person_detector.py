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
import message_filters

MIN_DIST = 0.5   # minimum distance to track person
MAX_DIST = 5.0   # maximum distance to track person 
SAFE_DIST = 1.5  # How far to keep from person

class PersonDetectorNode(Node):
    def __init__(self):
        super().__init__("person_detector_node")
        
        self.get_logger().info("Loading YOLO model...")
        self.model = YOLO("yolo11m-seg.pt")
        self.bridge = CvBridge()
        self.get_logger().info("YOLO model loaded")
        
        # Subscribe to camera topics
        # Need to sync RGB and depth because they come at different times
        self.rgb_sub = message_filters.Subscriber(self, Image, "/camera/camera/color/image_raw")
        self.depth_sub = message_filters.Subscriber(self, Image, "/camera/camera/aligned_depth_to_color/image_raw")
        
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], 
            queue_size=10, 
            slop=0.1  # time difference between messages
        )
        self.sync.registerCallback(self.camera_callback)
        
        # Publishers 
        self.goal_pub = self.create_publisher(PointStamped, "/perception/person_goal", 10)
        self.detected_pub = self.create_publisher(Bool, "/perception/person_detected", 10)
        self.debug_image_pub = self.create_publisher(Image, "/perception/debug_img", 10)
        self.info_pub = self.create_publisher(String, "/perception/detection_info", 10)
        
        self.get_logger().info("Person Detector Node started. Waiting for camera data...")
    
    def camera_callback(self, rgb_msg, depth_msg):
        try:
            # Convert ROS messages to numpy array
            rgb_img = ros_numpy.numpify(rgb_msg)
            depth_raw = ros_numpy.numpify(depth_msg)
            depth_m = depth_raw.astype(np.float32) / 1000.0  # convert mm. to m.
            
            img_h, img_w = depth_m.shape
            
            # Run YOLO to detect people (class 0 = person)
            results = self.model(rgb_img, classes=[0], verbose=False)
            detections = results[0].boxes
            
            # Find the best person to follow
            best_person = None
            best_score = -1.0
            
            if detections is not None and len(detections) > 0:
                for box in detections:
                    # Bounding box info (xywh format)
                    x_center, y_center, width, height = box.xywh[0].cpu().numpy()
                    confidence = float(box.conf[0].cpu().numpy())
                    
                    # Calculate how centered the person is (0 = center, 1 = edge)
                    distance_x = abs((x_center / img_w) - 0.5) 
                    distance_y = abs((y_center / img_h) - 0.5)  
                    center_distance = np.sqrt(distance_x**2 + distance_y**2)
                    
                    # Convert detection point to int pixel coordinates
                    px = int(x_center)
                    py = int(y_center)
                    px = max(0, min(px, img_w - 1))
                    py = max(0, min(py, img_h - 1))
                    
                    # Sample depth around the person (10x10 pixel area)
                    sample_size = 10
                    x1 = max(0, px - sample_size)
                    x2 = min(img_w, px + sample_size)
                    y1 = max(0, py - sample_size)
                    y2 = min(img_h, py + sample_size)
                    
                    depth_sample = depth_m[y1:y2, x1:x2]
                    # Filter out bad values
                    valid_depths = depth_sample[(depth_sample > 0.1) & (depth_sample < 10.0)]
                    
                    if len(valid_depths) == 0:
                        continue
                    
                    person_distance = float(np.median(valid_depths))
                    
                    # Skip if person is too close or too far
                    if person_distance < MIN_DIST or person_distance > MAX_DIST:
                        continue
                    
                    # Score = centered + high confidence + close = better
                    # Times distance to give better score to closer person
                    score = (1.0 - center_distance) * confidence * (1.0 / person_distance)
                    
                    if score > best_score:
                        best_score = score
                        best_person = {
                            'distance': person_distance,
                            'distance_x': (x_center / img_w) - 0.5, 
                            'confidence': confidence,
                        }
            
            # Detection status message
            person_detected = Bool()
            
            if best_person is not None:
                person_detected.data = True
                distance = best_person['distance']
                
                # Camera FOV (found from RealSense specs)
                fov = 1.2  # radians (~ 69 degrees)
                angle_rad = best_person['distance_x'] * fov
                
                # Calculate distance to move toward the person (far from person by SAFE_DIST meters)
                goal_distance = max(0.3, distance - SAFE_DIST)
                goal_x = goal_distance * np.cos(angle_rad)
                goal_y = goal_distance * np.sin(angle_rad)
                
                # Create goal message
                goal = PointStamped()
                goal.header.stamp = self.get_clock().now().to_msg()
                goal.header.frame_id = "camera_link"
                goal.point.x = float(goal_x)
                goal.point.y = float(goal_y)
                goal.point.z = 0.0 
                
                self.goal_pub.publish(goal)
                
                # Log (every second)
                self.get_logger().info(f"'✅ Person detected : {distance:.2f} m. | Goal: ({goal_x:.2f}, {goal_y:.2f})", throttle_duration_sec=1.0)
                # Additional info
                info = String()
                info.data = f"dist={distance:.2f} m., angle={np.degrees(angle_rad):.1f}°, conf={best_person['confidence']:.2f}"
                self.info_pub.publish(info)
                
            else:
                person_detected.data = False
                self.get_logger().info("❌ No person found",throttle_duration_sec=2.0)
            
            self.detected_pub.publish(person_detected)
            
            # Publish debug image with bounding boxes
            debug_img = results[0].plot()
            debug_msg = self.bridge.cv2_to_imgmsg(debug_img, "bgr8")
            debug_msg.header = rgb_msg.header
            self.debug_image_pub.publish(debug_msg)
            
        except Exception as e:
            self.get_logger().error(f"Error in detection: {e}")
            import traceback
            traceback.print_exc()

def main(args=None):
    rclpy.init(args=args)
    node = PersonDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()