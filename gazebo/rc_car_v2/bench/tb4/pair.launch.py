"""Run with pair.sh. Keep world name separate from the SDF file path for ROS bridges."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import GroupAction, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, Shutdown, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    root=Path(__file__).resolve().parent
    paths=[str(root)]+[str(Path(share(s)).parent) for s in ['turtlebot4_description','irobot_create_description']]
    paths.append(os.environ.get('GZ_SIM_RESOURCE_PATH',''))
    args=['gz','sim','-r','-v','2']
    args+=['-s','--headless-rendering'] if os.getenv('LAB_MODE') in ('headless','nav-headless') else ['--gui-config',os.environ['LAB_GUI']]
    gz=ExecuteProcess(cmd=args+[str(root.parents[1]/'data'/'pair.sdf')],output='screen',
                      additional_env={'GZ_SIM_RESOURCE_PATH':':'.join(paths)})
    spawn=IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(share('turtlebot4_gz_bringup'))/'launch/turtlebot4_spawn.launch.py')),
        launch_arguments={'world':'rokey_lab','model':'standard','namespace':'robot3','use_sim_time':'true',
                          'x':'1.23','y':'-3.1','z':'0.0','yaw':'-1.5707963','rviz':'false'}.items())
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',name='lab_bridge',
                arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                           '/rokey/webcam/image@sensor_msgs/msg/Image[gz.msgs.Image'],output='screen')
    return LaunchDescription([RegisterEventHandler(OnProcessExit(target_action=gz,
        on_exit=[Shutdown(reason='Gazebo closed')])),gz,bridge,spawn])
