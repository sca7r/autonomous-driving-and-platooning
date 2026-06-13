# Usage


## Initial Setup

Run these commands to set up new platoon workspace and to clone all relevant repos.

```

mkdir -p ~/platoon/src && cd ~/platoon/src

```

```
for repo in \
    "https://github.com/harshpatil/platoon_trajectoryplanner" \
    "https://github.com/harshpatil/platoon_communication_component" \
    "https://github.com/harshpatil/platoon_decision_component" \
    "https://github.com/harshpatil/platoon_ego_localization" \
    "https://github.com/harshpatil/platoon_longitudinalcontroller" \
    "https://github.com/harshpatil/platoon_pathplanner" \
    "https://github.com/harshpatil/platoon_object_processing" \
    "https://github.com/harshpatil/platoon_msgs" \
    "https://github.com/harshpatil/platoon_object_detection" \
    "https://github.com/harshpatil/platoon_main" \
    "https://github.com/harshpatil/platoon_lateralcontroller" \
    "https://github.com/harshpatil/Autonomous_Driving/v2x" \
    "https://github.com/harshpatil/pau5849s/mocap_msgs"; do
  git clone "$repo"
done
```


Now build the workspace (maybe twice if you face errors)

```
cd ~/platoon &&colcon build
```

Source
```
source install/setup.bash
```

In case you want to add it to bashrc run: 
```
echo 'source /home/'"$USER"'/platoon/install/setup.bash' >> ~/.bashrc
```

Now you have everything on your local machine

## Pulling all repos from Git

If you want to update everything platoon related from git run this command: 
```
for dir in ~/platoon/src/platoon_* ; do
    if [ -d "$dir" ]; then
        if [ -d "$dir/.git" ]; then
            echo "Pulling in repository: $dir"
            cd "$dir"
            git pull origin main
            cd - > /dev/null
        else
            echo "$dir is not a Git repository."
        fi
    else
        echo "$dir does not exist."
    fi
done
```

## Use Launchfiles to start all platoon nodes
Run this on the local Workstation:
```
ros2 launch src/platoon_main/platoon_main/workstation_launch.xml
```
```
ros2 run platoon_server platoon_server
```
```
ros2 run platoon_lead_vehicle platoon_lead_vehicle --ros-args -p lv_id:=7
```
```
ros2 run platoon_user_interface platoon_user_interface
```
```
ros2 run yasmin_viewer yasmin_viewer_node

```

```
ros2 launch nav2_bringup localization_launch.py map:='path/to/map.yaml'

```


This on the jetson:
```
ssh af@fma-ki-jet06w
```
```
ros2 launch src/platoon_main/platoon_main/car_launch.xml
```
or, in case this does not work:
```
ros2 launch ros_deep_learning detectnet???
ros2 launch realsense2_camera rs_launch.py
```
