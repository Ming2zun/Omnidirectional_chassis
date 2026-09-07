import os
import shutil
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

def generate_launch_description():
    root=os.environ['COTTON_ROOT']
    bridge=Node(package='cotton_sim_bridge',executable='bridge',output='screen',parameters=[{'use_sim_time':False, 'publish_truth_tf':False}])
    controller=Node(package='cotton_sim_bridge',executable='four_ws_controller',output='screen',
                    parameters=[{'use_sim_time':False}, get_package_share_directory('cotton_sim_bridge')+'/config/controller.yaml'])
    core=ExecuteProcess(cmd=[shutil.which('node'),root+'/simworld/runtime/core.mjs'],cwd=root+'/simworld',output='screen')
    web=ExecuteProcess(cmd=[root+'/start.sh'],cwd=root,output='screen',
                       additional_env={'COTTON_SIM_MODE':'ros'})
    enabled = IfCondition(LaunchConfiguration('rviz'))
    markers = Node(package='cotton_sim_bridge', executable='vehicle_markers', output='screen', condition=enabled)
    follower = Node(package='cotton_sim_bridge', executable='path_follower', output='screen', condition=enabled,
                    parameters=[{'frame_id':'map'}])
    path = Node(package='cotton_sim_bridge', executable='rviz_path', output='screen', condition=enabled)
    rviz = Node(package='rviz2', executable='rviz2', output='screen', condition=enabled,
                arguments=['-d', get_package_share_directory('cotton_sim_bridge')+'/rviz/cotton.rviz'])
    rtk = Node(package='cotton_sim_bridge', executable='rtk_odometry', output='screen')
    slam = Node(package='cotton_sim_slam', executable='mapping', output='screen', condition=enabled)
    segmented = Node(package='cotton_sim_bridge', executable='segmented_cloud', output='screen', condition=enabled,
                     parameters=[get_package_share_directory('cotton_sim_bridge')+'/config/segmentation.yaml'])
    actions=[segmented,rtk,slam,bridge,controller,core,web,markers,follower,path,rviz]
    return LaunchDescription([DeclareLaunchArgument('rviz', default_value='false')]+actions+[RegisterEventHandler(OnProcessExit(target_action=p,on_exit=[EmitEvent(event=Shutdown(reason='A CottonSim process exited'))])) for p in actions])
