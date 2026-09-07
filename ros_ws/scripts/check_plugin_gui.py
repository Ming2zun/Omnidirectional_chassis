"""Read the actual path published by RViz after mouse interaction."""
import json,time,math
from pathlib import Path as FilePath
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import Path,Odometry
rclpy.init();n=rclpy.create_node('cotton_plugin_gui_check');seen={}
n.create_subscription(Path,'/test_c/click_path_request',lambda m:seen.update(path=m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(Odometry,'/sim/rtk/odom',lambda m:seen.update(odom=m),qos_profile_sensor_data)
end=time.monotonic()+5
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
assert len(seen['path'].poses)>2
assert seen['path'].header.frame_id=='map'
p=seen['odom'].pose.pose.position;g=seen['path'].poses[-1].pose.position
err=math.hypot(p.x-g.x,p.y-g.y)
result={'plugin':'test_c/LineDrawTool','samples':len(seen['path'].poses),'frame':'map','goalErrorM':err,'speedMps':seen['odom'].twist.twist.linear.x}
print(result)
assert err<.3
assert abs(result['speedMps'])<.05
FilePath('simworld/outputs/linux/ros-plugin-gui.json').write_text(json.dumps(result,indent=2))
n.destroy_node();rclpy.try_shutdown()
