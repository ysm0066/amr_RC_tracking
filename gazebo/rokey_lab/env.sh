# Source from bash in a separate terminal to connect to this simulation only.
source /opt/ros/jazzy/setup.bash
if [[ -f "$HOME/turtlebot4_ws/install/setup.bash" ]]; then source "$HOME/turtlebot4_ws/install/setup.bash"; fi
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID="${LAB_DOMAIN:-87}" GZ_PARTITION="${LAB_PARTITION:-rokey_lab_$USER}" GZ_IP=127.0.0.1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
export FASTRTPS_DEFAULT_PROFILES_FILE="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/loopback.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
