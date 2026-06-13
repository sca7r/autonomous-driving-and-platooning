from launch import LaunchDescription
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        # Run ydlidar_node
        ExecuteProcess(
            cmd=["ros2", "run", "ydlidar", "ydlidar_node"],
            name="ydlidar",
            output="screen"
        ),

        # Run realsense2_camera rs_launch.py
        ExecuteProcess(
            cmd=["ros2", "launch", "realsense2_camera", "rs_launch.py"],
            name="camera",
            output="screen"
        ),

    ])