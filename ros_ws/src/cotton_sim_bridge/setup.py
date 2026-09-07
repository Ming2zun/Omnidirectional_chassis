from setuptools import setup
from glob import glob
setup(name='cotton_sim_bridge',version='0.1.0',packages=['cotton_sim_bridge'],
 data_files=[('share/ament_index/resource_index/packages',['resource/cotton_sim_bridge']),('share/cotton_sim_bridge',['package.xml']),('share/cotton_sim_bridge/launch',glob('launch/*.launch.py')),('share/cotton_sim_bridge/rviz',glob('rviz/*.rviz')),('share/cotton_sim_bridge/config',glob('config/*.yaml'))],
 install_requires=['setuptools'],entry_points={'console_scripts':['segmented_cloud = cotton_sim_bridge.segmented_cloud:main','rtk_odometry = cotton_sim_bridge.rtk_odometry:main','vehicle_markers = cotton_sim_bridge.vehicle_markers:main','rviz_path = cotton_sim_bridge.rviz_path:main','bridge = cotton_sim_bridge.bridge:main','four_ws_controller = cotton_sim_bridge.controller:main','path_follower = cotton_sim_bridge.path_follower:main']})
