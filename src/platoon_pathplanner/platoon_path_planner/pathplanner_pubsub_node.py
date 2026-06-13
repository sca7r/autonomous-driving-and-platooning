import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, PoseArray
from nav_msgs.msg import Path
from yasmin_msgs.msg import State as StateMsg
from v2x.msg import CAM  
import math
import json
from queue import PriorityQueue
import numpy as np
from scipy.interpolate import CubicSpline
#from scipy.interpolate import QuadtaricSpline
#from scipy.interpolate import InterpolatedUnivariateSpline

class HybridAStarPathPlanner(Node):
    def __init__(self):
        super().__init__('hybrid_a_star_path_planner')

        # ROS Publishers and Subscribers
        self.ego_pose_subscriber = self.create_subscription(
            PoseStamped, '/ego_pose', self.ego_pose_callback, 10)
        self.vacant_spot_subscriber = self.create_subscription(
            PoseStamped, '/vacant_spot', self.vacant_spot_callback, 10)
        self.vehicle_state_subscriber = self.create_subscription(
            StateMsg, '/vehicle_state', self.vehicle_state_callback, 10)
        #self.cam_subscriber = self.create_subscription(
        #    CAM, '/CAM', self.cam_callback, 10)  # Get real-time vehicle positions
        self.cam_subscriber = self.create_subscription(
            PoseArray, '/filtered_vehicles_enu', self.cam_callback, 10)  # Get real-time vehicle positions


        self.path_publisher = self.create_publisher(Path, '/planned_path', 10)
        self.planned_path = None

        # Load nodes and neighbors from JSON
        #try:
        #    with open('/home/user/Downloads/new_map.json', 'r') as file:
        #        self.roadmap = json.load(file)
        #    self.get_logger().info(f"Loaded roadmap with {len(self.roadmap)} nodes.")
        #except Exception as e:
        #    self.get_logger().error(f"Failed to load roadmap: {e}")
        #    self.roadmap = {}
        self.roadmap = {
            1: {'coords': (0.52, 0.50), 'neighbors': {2: 100, 17: 100, 28:100, 29:100}},
            2: {'coords': (1.50, 0.50), 'neighbors': {1: 100, 3: 100, 28: 100, 29: 100, 30: 100, 31: 100}},
            28: {'coords': (1.50, 0.73), 'neighbors': {1: 100, 2: 100, 3: 100, 30: 100}},
            29: {'coords': (1.50, 0.30), 'neighbors': {1: 100, 2: 100, 3: 100, 31: 100}},
            3: {'coords': (2.50, 0.50), 'neighbors': {2: 100, 4: 100, 30: 100, 31: 100, 28: 100, 29: 100, 32: 50, 33: 100}},
            30: {'coords': (2.50, 0.73), 'neighbors': {2: 100, 3: 100, 4: 100, 28: 100, 32: 100}},
            31: {'coords': (2.50, 0.30), 'neighbors': {2: 100, 3: 100, 4: 50, 13: 100, 29: 100, 33: 100}},
            4: {'coords': (3.50, 0.50), 'neighbors': {3: 100, 5: 100, 30: 100, 31: 50, 32: 100, 33: 100, 34: 100, 35: 100}},
            32: {'coords': (3.50, 0.73), 'neighbors': {3: 100, 4: 100, 5: 100, 30: 100, 34: 100, 500: 100}},
            33: {'coords': (3.50, 0.30), 'neighbors': {3: 100, 4: 100, 5: 100, 31: 100, 35: 100}},
            500: {'coords': (3.60, 1.46), 'neighbors': {32: 100, 52: 100, 34: 50}},
            5: {'coords': (4.50, 0.50), 'neighbors': {4: 100, 6: 100, 32: 100, 33: 100, 34: 100, 35: 100, 36: 100, 37: 100}},
            34: {'coords': (4.50, 0.73), 'neighbors': {4: 100, 5: 100, 6: 100, 32: 100, 36: 100}},
            35: {'coords': (4.50, 0.30), 'neighbors': {4: 100, 5: 100, 6: 100, 33: 100, 37: 100}},
            6: {'coords': (5.50, 0.50), 'neighbors': {5: 100, 7: 100, 34: 100, 35: 100, 36: 100, 37: 100, 38: 100, 39: 100}},
            36: {'coords': (5.50, 0.73), 'neighbors': {5: 100, 6: 100, 7: 100, 34: 100, 38: 100}},
            37: {'coords': (5.50, 0.30), 'neighbors': {5: 100, 6: 100, 7: 100, 35: 100, 39: 100}},
            7: {'coords': (6.50, 0.50), 'neighbors': {6: 100, 8: 100, 36: 100, 37: 100, 38: 100, 39: 100, 40: 100, 41: 50}},
            38: {'coords': (6.50, 0.73), 'neighbors': {6: 100, 7: 100, 8: 50, 36: 100, 40: 100}},
            39: {'coords': (6.50, 0.30), 'neighbors': {6: 100, 7: 100, 8: 100, 37: 100, 41: 50}},
            8: {'coords': (7.20, 0.77), 'neighbors': {7: 100, 9: 100, 38: 100, 39: 100, 40: 100, 41: 100, 42: 100, 43: 50}},
            40: {'coords': (7.04, 0.90), 'neighbors': {7: 100, 8: 100, 9: 50, 38: 100, 42: 100}},
            41: {'coords': (7.29, 0.62), 'neighbors': {7: 100, 8: 100, 9: 100, 39: 100, 43: 50}},
            9: {'coords': (7.49, 1.38), 'neighbors': {8: 100, 10: 100, 40: 100, 41: 100, 42: 100, 43: 100, 44: 50, 45: 100}},
            42: {'coords': (7.32, 1.45), 'neighbors': {8: 100, 9: 100, 10: 50, 40: 100, 44: 100}},
            43: {'coords': (7.62, 1.49), 'neighbors': {8: 100, 9: 100, 10: 50, 41: 100, 45: 75}},
            10: {'coords': (7.34, 2.04), 'neighbors': {9: 100, 11: 50, 42: 100, 43: 100, 44: 100, 45: 100, 46: 75, 47: 100}},
            44: {'coords': (7.17, 1.99), 'neighbors': {9: 100, 10: 100, 11: 50, 42: 100, 46: 100}},
            45: {'coords': (7.40, 2.26), 'neighbors': {9: 100, 10: 100, 11: 50, 43: 100, 47: 75}},
            11: {'coords': (6.68, 2.50), 'neighbors': {10: 100, 12: 100, 44: 100, 45: 100, 46: 100, 47: 100, 48: 100, 49: 100}},
            46: {'coords': (6.60, 2.30), 'neighbors': {10: 100, 11: 100, 12: 100, 44: 100, 48: 100}},
            47: {'coords': (6.67, 2.71), 'neighbors': {10: 100, 11: 100, 12: 100, 45: 100, 49: 100}},
            12: {'coords': (5.50, 2.50), 'neighbors': {11: 100, 13: 100, 46: 100, 47: 100, 48: 100, 49: 100, 50: 100, 51: 100}},
            48: {'coords': (5.50, 2.30), 'neighbors': {11: 100, 12: 100, 13: 100, 46: 100, 50: 100}},
            49: {'coords': (5.50, 2.73), 'neighbors': {11: 100, 12: 100, 13: 100, 47: 100, 51: 100}},
            13: {'coords': (4.50, 2.50), 'neighbors': {12: 100, 14: 100, 48: 100, 49: 100, 50: 100, 51: 100, 52: 100, 53: 100}},
            50: {'coords': (4.50, 2.30), 'neighbors': {12: 100, 13: 100, 14: 100, 48: 100, 52: 100}},
            51: {'coords': (4.50, 2.73), 'neighbors': {12: 100, 13: 100, 14: 100, 49: 100, 53: 100}},
            14: {'coords': (3.50, 2.48), 'neighbors': {13: 100, 15: 100, 50: 100, 51: 100, 52: 100, 53: 100, 54: 100, 55: 100, 501: 100}},
            52: {'coords': (3.66, 2.16), 'neighbors': {13: 100, 14: 100, 15: 100, 50: 100, 54: 100, 500: 100}},
            53: {'coords': (3.66, 2.78), 'neighbors': {13: 125, 14: 100, 15: 100, 51: 150, 55: 100, 501: 100}},
            15: {'coords': (3.00, 2.49), 'neighbors': {14: 100, 16: 100, 52: 100, 53: 100, 54: 100, 55: 100, 56: 100, 57: 100}},
            54: {'coords': (3.20, 2.22), 'neighbors': {14: 100, 15: 100, 16: 100, 52: 100, 56: 100, 500: 100}},
            55: {'coords': (3.23, 2.73), 'neighbors': {14: 100, 15: 100, 16: 100, 53: 100, 57: 100, 501: 100}},
            16: {'coords': (2.51, 2.50), 'neighbors': {15: 100, 17: 100, 54: 100, 55: 100, 56: 100, 57: 100, 58: 100, 59: 100}},
            56: {'coords': (2.50, 2.30), 'neighbors': {15: 100, 16: 100, 17: 100, 54: 100, 58: 100}},
            57: {'coords': (2.50, 2.73), 'neighbors': {14: 100, 15: 100, 16: 100, 53: 100, 57: 100}},
            17: {'coords': (1.50, 2.50), 'neighbors': {16: 100, 18: 50, 56: 100, 57: 100, 58: 100, 59: 100, 60: 100, 61: 100}},
            58: {'coords': (1.50, 2.30), 'neighbors': {16: 100, 17: 100, 18: 50, 56: 100, 60: 100}},
            59: {'coords': (1.50, 2.73), 'neighbors': {16: 100, 17: 100, 18: 50, 57: 100, 61: 100}},
            18: {'coords': (0.72, 2.60), 'neighbors': {17: 100, 19: 50, 58: 100, 59: 100, 60: 100, 61: 100, 63: 100, 64: 100}},
            60: {'coords': (0.50, 1.50), 'neighbors': {1: 100, 59: 100, 18: 100}},
            61: {'coords': (0.50, 2.50), 'neighbors': {18: 100, 60: 100, 62: 100, 19: 100, 63: 100, 64: 100}},
            62: {'coords': (0.30, 2.50), 'neighbors': {61: 100, 60: 100, 64: 100, 19: 100}},
            19: {'coords': (0.50, 3.50), 'neighbors': {18: 50, 61: 100, 62: 100, 63: 100, 64: 100, 65: 100, 66: 100}},
            63: {'coords': (0.70, 3.50), 'neighbors': {18: 100, 19: 100, 20: 100, 61: 100, 65: 100}},
            64: {'coords': (0.30, 3.50), 'neighbors': {18: 100, 19: 100, 20: 100, 61: 100, 62: 100, 66: 100}},
            20: {'coords': (0.50, 4.50), 'neighbors': {19: 100, 21: 100, 63: 100, 64: 100, 65: 100, 66: 100, 67: 100, 68: 100}},
            65: {'coords': (0.70, 4.50), 'neighbors': {19: 100, 20: 100, 21: 100, 63: 100, 67: 100}},
            66: {'coords': (0.30, 4.50), 'neighbors': {19: 100, 20: 100, 21: 100, 64: 100, 68: 100}},
            21: {'coords': (0.50, 5.45), 'neighbors': {20: 100, 22: 100, 65: 100, 66: 100, 67: 100, 68: 100, 69: 1000, 70: 100}},
            67: {'coords': (0.70, 5.45), 'neighbors': {20: 100, 21: 100, 22: 50, 65: 100, 69: 100}},
            68: {'coords': (0.30, 5.45), 'neighbors': {20: 100, 21: 100, 22: 100, 66: 100, 70: 100}},
            22: {'coords': (0.62, 6.53), 'neighbors': {21: 100, 23: 50, 67: 100, 68: 100, 69: 100, 70: 100, 71: 1000, 72: 100}},
            69: {'coords': (0.88, 6.53), 'neighbors': {21: 100, 22: 100, 23: 50, 67: 100, 71: 100}},
            70: {'coords': (0.42, 6.60), 'neighbors': {21: 100, 22: 100, 23: 50, 68: 100, 72: 100}},
            23: {'coords': (1.49, 7.36), 'neighbors': {22: 100, 24: 50, 69: 100, 70: 100, 71: 100, 72: 100, 73: 1000, 74: 100}},
            71: {'coords': (1.55, 7.16), 'neighbors': {22: 100, 23: 100, 24: 50, 69: 100, 73: 100}},
            72: {'coords': (1.47, 7.58), 'neighbors': {22: 100, 23: 100, 24: 50, 70: 100, 74: 100}},
            24: {'coords': (2.46, 7.36), 'neighbors': {23: 100, 25: 50, 71: 100, 72: 100, 73: 100, 74: 100, 75: 1000, 76: 100}},
            73: {'coords': (2.46, 7.12), 'neighbors': {23: 100, 24: 100, 25: 50, 71: 100, 75: 100}},
            74: {'coords': (2.51, 7.54), 'neighbors': {23: 100, 24: 100, 25: 50, 72: 100, 76: 100}},
            25: {'coords': (3.38, 6.48), 'neighbors': {24: 100, 26: 50, 73: 100, 74: 100, 75: 100, 76: 100, 77: 100, 78: 100}},
            75: {'coords': (3.18, 6.35), 'neighbors': {24: 100, 25: 100, 26: 50, 73: 100, 77: 100}},
            76: {'coords': (3.58, 6.46), 'neighbors': {24: 100, 25: 100, 26: 50, 74: 100, 78: 100}},
            26: {'coords': (3.50, 5.45), 'neighbors': {25: 100, 27: 100, 75: 100, 76: 100, 77: 100, 78: 100, 79: 100, 80: 100}},
            77: {'coords': (3.30, 5.45), 'neighbors': {25: 100, 26: 100, 27: 100, 75: 100, 79: 100}},
            78: {'coords': (3.70, 5.45), 'neighbors': {25: 100, 26: 100, 27: 100, 76: 100, 80: 100}},
            27: {'coords': (3.50, 4.45), 'neighbors': {26: 100, 501: 100, 77: 100, 78: 100, 79: 100, 80: 100, 81: 100, 82: 100}},
            79: {'coords': (3.30, 4.45), 'neighbors': {26: 100, 27: 100, 501: 100, 77: 100, 81: 100}},
            80: {'coords': (3.70, 4.45), 'neighbors': {26: 100, 27: 100, 501: 100, 78: 100, 82: 100}},
            501: {'coords': (3.50, 3.45), 'neighbors': {27: 100, 53: 100, 79: 100, 80: 100, 81: 100, 82: 100, 55: 150, 14: 100, 13: 100}},
            81: {'coords': (3.30, 3.45), 'neighbors': {27: 100, 501: 100, 14: 100, 79: 100, 55: 100, 53: 100}},
            82: {'coords': (3.70, 3.45), 'neighbors': {27: 100, 501: 100, 14: 100, 80: 100, 53: 100, 51: 100}},
            
        }



        # Variables to store inputs
        self.ego_pose = None
        self.ego_yaw = None
        self.vacant_spot = None
        self.vehicle_state = None
        self.other_vehicles = []  # Store positions of other vehicles

        # Timer for continuous path publishing
        self.publish_timer = self.create_timer(0.5, self.publish_path)


        # Vehicle parameters (79 cm length, 40 cm width)
        self.vehicle_length = 0.79  # meters
        self.vehicle_width = 0.40  # meters
        self.max_turning_radius = 1.6  
        self.turning_bias = 0.15 

    def quaternion_to_yaw(self, quaternion: Quaternion):
        """Convert a quaternion to a yaw angle in radians."""
        siny_cosp = 2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
        cosy_cosp = 1 - 2 * (quaternion.y**2 + quaternion.z**2)
        return math.atan2(siny_cosp, cosy_cosp)

    def ego_pose_callback(self, msg: PoseStamped):
        self.ego_pose = msg.pose
        self.ego_yaw = self.quaternion_to_yaw(self.ego_pose.orientation)
        self.try_plan_path()

    def vacant_spot_callback(self, msg: Pose):
        self.vacant_spot = msg
        self.try_plan_path()

    def vehicle_state_callback(self, msg: StateMsg):
        self.vehicle_state = msg.id
        self.try_plan_path()

    def cam_callback(self, msg):
        """Callback to update positions of other vehicles."""
        for pose in msg.poses:
            self.other_vehicles.append([(pose.position.x, pose.position.y)])  # Assuming CAM contains GPS data
        self.try_plan_path()

    def heuristic(self, node_id, goal_id):
        """Calculate the heuristic (distance with turning penalty)."""
        x1, y1 = self.roadmap[node_id]['coords']
        x2, y2 = self.roadmap[goal_id]['coords']
        distance = math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

        # Apply outward bias for smoother turns
        return distance + (distance / self.max_turning_radius) + self.turning_bias

    def is_collision(self, x, y):
        """Check if a point collides with other vehicles, considering vehicle size (length and width)."""
        for vehicle in self.other_vehicles:
            vehicle_x = vehicle[0][0]
            vehicle_y = vehicle[0][-1]
            # Calculate the expanded vehicle footprint (length and width)
            distance = math.dist((x, y), (vehicle_x, vehicle_y))
            if distance < (1.0*min((self.vehicle_length), (self.vehicle_width))):
                return True  # Collision detected with the vehicle footprint
        return False

    def reconstruct_path(self, came_from, current):
        """Reconstruct the path from start to goal."""
        path = []
        while current is not None:
            x, y = self.roadmap[current]['coords']
            if self.is_collision(x, y):
                #
                current = came_from.get(current)
                continue  # Avoid adding points that collide

            pose = PoseStamped()
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation = Quaternion(w=1.0)
            path.insert(0, pose)
            current = came_from.get(current)
        return path

    def smooth_path(self, path):
        if len(path) < 3:
            return path

        x = [pose.pose.position.x for pose in path]
        y = [pose.pose.position.y for pose in path]
        t = np.linspace(0, 1, len(x))

        spline_x = CubicSpline(t, x)
        spline_y = CubicSpline(t, y)
        #spline_x = InterpolatedUnivariateSpline(t, x, k=2)
        #spline_y = InterpolatedUnivariateSpline(t, y, k=2)

        smooth_path = []
        for t_val in np.linspace(0, 1, 50):
            smooth_pose = PoseStamped()
            smooth_pose.pose.position.x = float(spline_x(t_val))
            smooth_pose.pose.position.y = float(spline_y(t_val))
            smooth_pose.pose.orientation = self.calculate_orientation(spline_x, spline_y, t_val)
            smooth_path.append(smooth_pose)

        return smooth_path

    def calculate_orientation(self, spline_x, spline_y, t_val):
        dx = spline_x(t_val, 1)
        dy = spline_y(t_val, 1)
        heading = math.atan2(dy, dx)
        return Quaternion(x=0.0, y=0.0, z=math.sin(heading / 2), w=math.cos(heading / 2))

    def hybrid_a_star(self, start_id, goal_id):
        """Hybrid A* algorithm with outward movement bias and obstacle avoidance."""
        open_set = PriorityQueue()
        open_set.put((0, start_id))
        came_from = {start_id: None}
        g_score = {start_id: 0}

        while not open_set.empty():
            _, current = open_set.get()

            if current == goal_id:
                raw_path = self.reconstruct_path(came_from, current)
                #return raw_path
                return self.smooth_path(raw_path)

            for neighbor_id, cost in self.roadmap[current]['neighbors'].items():
                x, y = self.roadmap[neighbor_id]['coords']

                # Avoid other vehicles (check for collision with vehicle footprint)
                if self.is_collision(x, y):
                    print('Detected Collision')
                    continue

                # Apply outward movement bias
                turning_penalty = self.turning_bias if cost < self.max_turning_radius else 0
                tentative_g_score = g_score[current] + cost + turning_penalty

                if neighbor_id not in g_score or tentative_g_score < g_score[neighbor_id]:
                    came_from[neighbor_id] = current
                    g_score[neighbor_id] = tentative_g_score
                    f_score = tentative_g_score + self.heuristic(neighbor_id, goal_id)
                    open_set.put((f_score, neighbor_id))

        self.get_logger().warn("Hybrid A* failed to find a path.")
        return []

    def try_plan_path(self):
        """Attempt to plan the path if all inputs are available."""
        if self.ego_pose and self.vacant_spot and self.vehicle_state == 2:
            ego_coords = (self.ego_pose.position.x, self.ego_pose.position.y)
            vacant_coords = (self.vacant_spot.pose.position.x, self.vacant_spot.pose.position.y)

            start_id = min(self.roadmap, key=lambda node: math.dist(ego_coords, self.roadmap[node]['coords']))
            goal_id = min(self.roadmap, key=lambda node: math.dist(vacant_coords, self.roadmap[node]['coords']))

            path = self.hybrid_a_star(start_id, goal_id)

            if not path:
                print('Path is None')
                self.planned_path = None
            else:
                print('path is there')
                self.planned_path = Path()
                self.planned_path.header.frame_id = "map"
                self.planned_path.poses = path
        print('Reached end of try path')
        print(self.ego_pose, self.vacant_spot, self.vehicle_state)

    def old_publish_path(self):
        if self.planned_path:
            self.path_publisher.publish(self.planned_path)



    def publish_path(self):
        """Publish the planned path at regular intervals."""
        if self.planned_path:
            self.path_publisher.publish(self.planned_path)
            self.get_logger().info("Republished planned path.")
        else:
            self.get_logger().warn("No valid path to publish.")


def main(args=None):
    rclpy.init(args=args)
    node = HybridAStarPathPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
 