# Sadit_ws — ROS 2 LiDAR (Humble)


## Gereksinimler
- Ubuntu 22.04, ROS 2 Humble
- colcon, Python3 (veya C++), RViz2
- (Opsiyonel) slam_toolbox, nav2
- Desteklenen LiDAR: (örn. RPLIDAR A2/A3, Hokuyo, Ouster …)

## Kurulum
```bash

#1. Terminalde
# Paket klasörüne gel ve derle
cd ~/sadit_ws
colcon build --packages-select rplidar_slam --symlink-install
source install/setup.bash

#LiDAR + URDF + Cartographer + /map
source /opt/ros/humble/setup.bash
ros2 launch rplidar_slam bringup_cartographer.launch.py



# 2.Terminalde
#KONTROL – /scan header 
source /opt/ros/humble/setup.bash
source ~/sadit_ws/install/setup.bash
ros2 topic echo /scan --once | head -n 10

#KONTROL – TF’ler
ros2 run tf2_ros tf2_echo base_link lidar_link

# 3. Terminalde
#
ros2 run tf2_ros tf2_echo map base_link

# 4. Terminalde 
#RVİZ
rviz2 -d ~/sadit_ws/install/sadit_description/share/sadit_description/config/display.rviz
