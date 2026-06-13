import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from rclpy.qos import qos_profile_sensor_data
import math

class LidarObstacleDetector(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_detector')

        # Subscriber to LiDAR scan data
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',  # Topic for LiDAR data
            self.scan_callback,
            qos_profile_sensor_data
        )

        # Publisher to inform decision component about obstacles
        self.publisher = self.create_publisher(Bool, '/obstacle', 10)

        # Parameters for obstacle detection
        self.angle_range = 36  # Degrees
        self.distance_threshold = 0.8 # 20 cm

    def scan_callback(self, msg: LaserScan):
        obstacle_msg = Bool()

        if not msg.ranges:  # Handle empty ranges
            obstacle_msg.data = False
            self.publisher.publish(obstacle_msg)
            self.get_logger().info("No obstacle detected (empty ranges).")
            return

        # Offset from center of the scan
        offset = - math.radians(45) / msg.angle_increment
        num_ranges = len(msg.ranges)
        cone_index = num_ranges // 2
        threshold_index = math.radians(self.angle_range) / msg.angle_increment

        # Calculate start and end indices safely
        start_index = max(0, int((cone_index - threshold_index // 2) + offset))
        end_index = min(num_ranges, int((cone_index + threshold_index // 2) + offset))

        for i in range(start_index, end_index):
            if 0 <= i < num_ranges and msg.ranges[i] <= self.distance_threshold and msg.ranges[i] != 0.0:
                obstacle_msg.data = True
                break
        else:
            obstacle_msg.data = False

        self.publisher.publish(obstacle_msg)

        if obstacle_msg.data:
            self.get_logger().info(f"Obstacle detected within {self.angle_range} degrees and {self.distance_threshold} m!")
        else:
            self.get_logger().info("No obstacle detected.")


def main(args=None):
    rclpy.init(args=args)

    # Create and spin the LiDAR obstacle detector node
    lidar_obstacle_detector = LidarObstacleDetector()

    rclpy.spin(lidar_obstacle_detector)
    lidar_obstacle_detector.destroy_node()
    rclpy.shutdown()

#    try:
#        rclpy.spin(lidar_obstacle_detector)
#    except KeyboardInterrupt:
#        lidar_obstacle_detector.get_logger().info("Shutting down LiDAR obstacle detector.")
#    finally:
#        lidar_obstacle_detector.destroy_node()
#        rclpy.shutdown()

if __name__ == '__main__':
    main()
