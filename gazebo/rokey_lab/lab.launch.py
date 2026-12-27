"""Run with run.sh. Keep world name separate from the SDF file path for ROS bridges."""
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
    gz=ExecuteProcess(cmd=args+[str(root/'rokey_lab_tb4.sdf')],output='screen',
                      additional_env={'GZ_SIM_RESOURCE_PATH':':'.join(paths)})
    spawn=IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(share('turtlebot4_gz_bringup'))/'launch/turtlebot4_spawn.launch.py')),
        launch_arguments={'world':'rokey_lab','model':'standard','namespace':'robot3','use_sim_time':'true',
                          'x':'0.030','y':'-0.03','z':'0.0','yaw':'3.14159265','rviz':'false'}.items())
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',name='lab_bridge',
                arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                           '/rokey/webcam/image@sensor_msgs/msg/Image[gz.msgs.Image'],output='screen')
    extra=[]
    if os.getenv('LAB_MODE')=='rviz':
        # Odometry starts at zero. For visual comparison only, do not combine with AMCL.
        tf=[('/tf','tf'),('/tf_static','tf_static')]
        common=dict(namespace='robot3',output='screen',remappings=tf)
        extra=[
            Node(package='nav2_map_server',executable='map_server',name='map_server',**common,
                 parameters=[{'use_sim_time':True,'yaml_filename':str(root/'maps/turtlebot_map2.yaml'),'topic_name':'map'}]),
            Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lab_lifecycle',**common,
                 parameters=[{'use_sim_time':True,'autostart':True,'node_names':['map_server']}]),
            Node(package='tf2_ros',executable='static_transform_publisher',name='map_alignment',**common,
                 arguments=['--x','0.03','--y','-0.03','--yaw','3.14159265','--frame-id','map','--child-frame-id','odom']),
            TimerAction(period=7.0,actions=[Node(package='rviz2',executable='rviz2',name='lab_rviz',**common,
                 arguments=['-d',str(root/'map.rviz')],parameters=[{'use_sim_time':True}])])]
    if os.getenv('LAB_MODE') in ('nav','nav-headless'):
        # Scope Nav2 includes only. The delayed wheel controller needs the spawn namespace.
        def stack(file, **kwargs):
            args = {'namespace':'robot3','use_sim_time':'true',**kwargs}
            src = Path(share('turtlebot4_navigation'))/'launch'/file
            return GroupAction([IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(src)),launch_arguments=args.items())])
        extra = [
            stack('localization.launch.py',map=str(root/'maps/turtlebot_map2.yaml'),
                  params=str(root/'amcl_sim.yaml')),
            stack('nav2.launch.py',params_file=str(root/'nav2_sim.yaml'))]
        if os.getenv('LAB_MODE')=='nav':
            extra.append(TimerAction(period=9.0,actions=[Node(
                package='rviz2',executable='rviz2',name='lab_nav_rviz',namespace='robot3',
                remappings=[('/tf','tf'),('/tf_static','tf_static')],
                arguments=['-d',str(root/'nav.rviz')],parameters=[{'use_sim_time':True}])]))
    return LaunchDescription([RegisterEventHandler(OnProcessExit(target_action=gz,
        on_exit=[Shutdown(reason='Gazebo closed')])),*extra,gz,bridge,
        spawn])
