import subprocess
import time
import os



def main():


    while True:
        map_cmd = "map:=mc24.yaml"
        cmd = "ros2 "+"launch "+"nav2_bringup "+"localization_launch.py "+map_cmd
        process = subprocess.Popen([cmd])
        # print(cmd)
    #         subprocess.run([cmd], check=True)

    
   
    # # Get the directory of the current script
    # current_path= os.path.dirname(os.path.abspath(__file__))
 
    # while True:
    #     print("Launching localization...")
    #     try:
    #         # Run the ros2 launch command
    #         map_cmd = "map:=mc24.yaml"
    #         print(f"map cmd is : {map_cmd}")
    #         cmd = "ros2 "+"launch "+"nav2_bringup "+"localization_launch.py "+map_cmd
    #         print(f"*********************************command is {cmd}*********************************")
    #         # /home/user/ros2_ws/src/platoon_path_planner/platoon_path_planner/map_publisher.py/map*

    #         subprocess.run([cmd], check=True)
    #         # ros2 launch nav2_bringup localization_launch.py map:=mc24.yaml


    #         # print("Workinggggggggggggggggggggggggggggggggggggggggggggg")

           
    #     except subprocess.CalledProcessError as e:
    #         print(f"Localization exited with error: {e}")
        
    #     # Optional delay before restart
    #     time.sleep(2)

if __name__ == '__main__':
    main()
