import rclpy  # Import the ROS 2 Python client library
from rclpy.node import Node  # Import the Node class from the ROS 2 library

# Import various message types used in the node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool, UInt8
from v2x.msg import Spat, CAM
from geometry_msgs.msg import Pose, Twist
from platoon_msgs.msg import UserCommands, EgoLatLon

class CommunicationCompNode(Node):
    def __init__(self):
        super().__init__("platoon_communication_component")  # Initialize the node with a name

        # Create publishers for various topics
        self.publisher_Response_LV = self.create_publisher(Bool, '/LV_Accepted', 10)
        self.publisher_UserCmd = self.create_publisher(UserCommands, '/User_Command', 10)
        self.publisher_CAM = self.create_publisher(CAM, '/Cam', 10)
        self.publisher_successful_joining = self.create_publisher(Bool, '/confirmation_joining', 10)
        self.publisher_spot = self.create_publisher(Pose, '/vacant_spot', 10)

        timer_period = 0.5  # Define the timer period (in seconds)
        self.timer = self.create_timer(timer_period, self.timer_callback)  # Create a timer that calls timer_callback every 0.5 seconds

        # Create subscribers for various topics
        self.subscription_User_Inputs = self.create_subscription(UserCommands, 'User_Input_Commands', self.user_input_callback, 10)
        self.subscription_spat = self.create_subscription(Spat, '/spat', self.spat_callback, 1)
        self.subscription_certificate = self.create_subscription(Image, '/Certificate_image', self.certificate_callback, 1)
        self.subscription_LV = self.create_subscription(Bool, '/Response_LV', self.lv_callback, 1)
        self.subscription_spot = self.create_subscription(Pose, '/Spot_info', self.spot_callback, 1)
        self.subscription_state = self.create_subscription(UInt8, '/Vehicle_State', self.state_callback, 1)
        self.subscription_trajectory = self.create_subscription(Twist, '/trj_vel', self.trajectory_callback, 1)
        self.subscription_lat_lon = self.create_subscription(EgoLatLon, '/ego_lat_lon', self.lat_lon_callback, 1)

        self.count = 0  # Initialize a counter variable
        self.get_logger().info("Node has been started")  # Log a message indicating the node has started

        self.latlon = EgoLatLon()  # Initialize an instance of EgoLatLon to store latitude and longitude data

    def timer_callback(self):
        # Define message instances to be published
        my_user_cmd = UserCommands()
        my_lv_res = Bool()
        confirmation_joining = Bool()
        confirmation_joining.data = False  # Default value for confirmation joining

        my_cam = CAM()  # Create an instance of the CAM message
        # Fill the CAM message with data
        my_cam.header.protocol_version = 99  # Example protocol version
        my_cam.header.message_id = 2  # Message ID for CAM
        my_cam.header.station_id = 999  # Example station ID

        my_cam.cam.generation_deltatime = 9  # Example generation delta time

        # Fill the basic container of the CAM message
        my_cam.cam.cam_parameters.basic_container.station_type = 5  # 5 for car
        my_cam.cam.cam_parameters.basic_container.reference_position.latitude = self.latlon.latitude  # Latitude
        my_cam.cam.cam_parameters.basic_container.reference_position.longitude = self.latlon.longitude  # Longitude
        my_cam.cam.cam_parameters.basic_container.reference_position.altitude.altitude_value = self.latlon.altitude  # Altitude value
        my_cam.cam.cam_parameters.basic_container.reference_position.altitude.altitude_confidence = 0  # Altitude confidence
        my_cam.cam.cam_parameters.basic_container.reference_position.position_confidence_ellipse.semi_major_axis_length = 0  # Semi-major axis length
        my_cam.cam.cam_parameters.basic_container.reference_position.position_confidence_ellipse.semi_minor_axis_length = 0  # Semi-minor axis length
        my_cam.cam.cam_parameters.basic_container.reference_position.position_confidence_ellipse.semi_major_axis_orientation = 0  # Semi-major axis orientation

        # Fill the high frequency container of the CAM message
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.heading.heading_value = 0  # Heading value
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.heading.heading_confidence = 0  # Heading confidence
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.speed.speed_value = 0  # Speed value
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.speed.speed_confidence = 0  # Speed confidence
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.drive_direction = 0  # Drive direction (0 for forward)
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.vehicle_length.vehicle_length_value = 0  # Vehicle length value
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.vehicle_length.vehicle_length_confidence_indication = 0  # Vehicle length confidence indication
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.vehicle_width = 0  # Vehicle width
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.longitudinal_acceleration.acceleration_confidence = 0  # Longitudinal acceleration confidence
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.longitudinal_acceleration.longitudinal_acceleration_value = 0  # Longitudinal acceleration value
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.curvature.curvature_value = 0  # Curvature value
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.curvature.curvature_confidence = 0  # Curvature confidence
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.curvature_calculation_mode = 0  # Curvature calculation mode
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.yaw_rate.yaw_rate_value = 0  # Yaw rate value
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.yaw_rate.yaw_rate_confidence = 0  # Yaw rate confidence
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.acceleration_control = 0  # Acceleration control
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.lane_position = -1  # Lane position (-1 means not on road)
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.steering_wheel_angle.steering_wheel_angle_value = 0  # Steering wheel angle value
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.steering_wheel_angle.steering_wheel_angle_confidence = 0  # Steering wheel angle confidence
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.lateral_acceleration.acceleration_confidence = 0  # Lateral acceleration confidence
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.lateral_acceleration.lateral_acceleration_value = 0  # Lateral acceleration value
        my_cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.performance_class = 0  # Performance class (0 for unknown)

        # Publish the CAM and confirmation joining messages
        self.publisher_CAM.publish(my_cam)
        self.publisher_successful_joining.publish(confirmation_joining)

        self.count += 1  # Increment the counter

    def spat_callback(self, data: Spat):
        event_descriptions = {
            0: "unavailable",
            1: "dark",
            2: "stop_then_proceed",
            3: "stop_and_remain",
            4: "pre_movement",
            5: "permissive_movement_allowed",
            6: "protected_movement_allowed",
            7: "permissive_clearance",
            8: "protected_clearance",
            9: "caution_conflicting_traffic"
        }
        # Iterate through the SPAT data and print the event descriptions
        for i in range(len(data.intersections)):
            for j in range(len(data.intersections[i].states)):
                for k in range(len(data.intersections[i].states[j].state_time_speed)):
                    event = data.intersections[i].states[j].state_time_speed[k].event_state
                    description = event_descriptions.get(event, "unknown")
                    print(f"Intersection {i}, State {j}, Event {k}: {event} - {description}")

    def certificate_callback(self, data):
        print("received certificate")  # Print when certificate data is received

    def lv_callback(self, data):
        self.publisher_Response_LV.publish(data)  # Publish the received lead vehicle response
        print("received LV answer")

    def spot_callback(self, data):
        print("received spot information from LV")  # Print when spot information is received
        self.publisher_spot.publish(data)  # Publish the spot information

    def state_callback(self, data):
        print("received state from DC")  # Print when vehicle state is received

    def trajectory_callback(self, data):
        print("received trajectory")  # Print when trajectory data is received

    def user_input_callback(self, data):
        print("received user input")  # Print when user input is received
        self.publisher_UserCmd.publish(data)  # Publish the received user input

    def lat_lon_callback(self, data: EgoLatLon):
        self.latlon = data  # Store the received latitude and longitude data
        print("received lat lon")

def main(args=None):
    rclpy.init(args=args)  # Initialize the ROS 2 Python client library
    node = CommunicationCompNode()  # Create an instance of the CommunicationCompNode
    rclpy.spin(node)  # Keep the node running
    rclpy.shutdown()  # Shutdown the ROS 2 Python client library

if __name__ == '__main__':
    main()  # Run the main function if the script is executed directly
