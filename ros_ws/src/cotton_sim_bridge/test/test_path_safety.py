import json
import time
from types import SimpleNamespace
from unittest.mock import Mock
from cotton_sim_bridge.path_follower import PathFollower


def state(**changes):
    values = dict(path=[object()], pub=Mock(), status={'owner':'ros','connected':True,'resetId':1},
                  started=True, status_at=time.monotonic(), updated=time.monotonic()-1, pose=object())
    values.update(changes)
    return SimpleNamespace(**values)


def test_inactive_follower_does_not_override_other_velocity_commands():
    node=state(path=None)
    PathFollower.update(node)
    node.pub.publish.assert_not_called()


def test_stale_localization_cancels_instead_of_resuming_old_path():
    node=state()
    PathFollower.update(node)
    assert node.path is None
    assert node.pub.publish.call_args.args[0].linear.x == 0.


def test_manual_takeover_cancels_path():
    node=state()
    PathFollower.on_status(node,SimpleNamespace(data=json.dumps({'owner':'manual','connected':True,'resetId':1})))
    assert node.path is None
    node.pub.publish.assert_called_once()


def test_reset_cancels_path_even_if_ros_ownership_is_unchanged():
    node=state()
    PathFollower.on_status(node,SimpleNamespace(data=json.dumps({'owner':'ros','connected':True,'resetId':2})))
    assert node.path is None


def test_estop_cancels_path():
    node=state()
    PathFollower.on_status(node,SimpleNamespace(data=json.dumps({'owner':'ros','connected':True,'resetId':1,'estop':True})))
    assert node.path is None


def tracking_node(x,y,yaw=0.):
    import math
    from geometry_msgs.msg import Pose,PoseStamped
    pose=Pose();pose.orientation.z=math.sin(yaw/2);pose.orientation.w=math.cos(yaw/2)
    target=PoseStamped();target.pose.position.x=float(x);target.pose.position.y=float(y)
    return state(path=[target],pose=pose,updated=time.monotonic(),index=0,
                 get_parameter=lambda name:SimpleNamespace(value={'lookahead':1.5,'speed':1.}[name]))


def test_fixed_front_never_selects_crab_or_reverse():
    for x,y in [(3,1),(3,-1),(0,3),(0,-3),(-3,0),(-3,1)]:
        n=tracking_node(x,y);PathFollower.update(n);cmd=n.pub.publish.call_args.args[0]
        assert cmd.linear.x>=0 and cmd.linear.y==0
        assert abs(cmd.angular.z)<=.5
        assert cmd.angular.z!=0
        assert cmd.angular.z*y>0 if y else cmd.angular.z>0


def test_forward_is_relative_to_physical_vehicle_heading():
    import math
    n=tracking_node(0,3,math.pi/2);PathFollower.update(n);cmd=n.pub.publish.call_args.args[0]
    assert cmd.linear.x==1.;assert cmd.linear.y==0.;assert abs(cmd.angular.z)<1e-9


def test_corner_slows_to_preserve_curvature_and_goal_stops():
    import math
    n=tracking_node(.5,.5);PathFollower.update(n);cmd=n.pub.publish.call_args.args[0]
    assert 0<cmd.linear.x<1.;assert cmd.angular.z==.5
    assert math.isclose(cmd.angular.z/cmd.linear.x,2.)
    n=tracking_node(.1,0);PathFollower.update(n)
    assert n.path is None;assert n.pub.publish.call_args.args[0].linear.x==0.
