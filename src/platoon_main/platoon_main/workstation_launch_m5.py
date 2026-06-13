from launch import LaunchDescription
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        # Launch platoon_ego_localization in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run platoon_ego_localization platoon_ego_localization; exec bash"],
            name="platoon_ego_localization"
        ),

        # Launch platoon_path_planner in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run platoon_path_planner pathplanner_pubsub_node; exec bash"],
            name="platoon_pathplanner"
        ),

        # Launch platoon_trajectoryplanner in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run platoon_trajectoryplanner controller; exec bash"],
            name="platoon_trajectoryplanner"
        ),

        # Launch platoon_v2x_handler in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run platoon_v2x_handler platoon_v2x_handler; exec bash"],
            name="platoon_v2x_handler"
        ),

        # Launch platoon_v2x_lead_vehicle (lv_id=7) in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run platoon_lead_vehicle platoon_lead_vehicle --ros-args -p lv_id:=7; exec bash"],
            name="platoon_v2x_lead_vehicle_lv7"
        ),

        # Launch platoon_v2x_lead_vehicle (lv_id=4) in a new terminal
        ExecuteProcess(
           cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run platoon_lead_vehicle platoon_lead_vehicle --ros-args -p lv_id:=4; exec bash"],
           name="platoon_v2x_lead_vehicle_lv4"
       ),

        # Launch platoon_server in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run platoon_server platoon_server; exec bash"],
            name="platoon_server"
        ),

        # Launch platoon_user_interface in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run platoon_user_interface platoon_user_interface; exec bash"],
            name="platoon_user_interface"
        ),

        # Launch communication_handler in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run communication_handler communication_handler_node; exec bash"],
            name="communication_handler"
        ),

        # Launch lidar_obstacle_detector in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run lidar_obstacle_detector lidar_obstacle_detector; exec bash"],
            name="lidar_obstacle_detector"
        ),

        # Launch platoon_decision_component in a new terminal
        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run platoon_decision_component platoon_decision_component; exec bash"],
            name="platoon_decision_component"
        ),

        ExecuteProcess(
            cmd=["gnome-terminal", "--", "bash", "-c", "ros2 run yasmin_viewer yasmin_viewer_node; exec bash"],
            name="yasmin_viewer"
        ),
    ])
