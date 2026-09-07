import json,math,time
from types import SimpleNamespace
from unittest.mock import Mock
from geometry_msgs.msg import Twist
from cotton_sim_bridge.controller import FourWsController


def node():
    return SimpleNamespace(target=([math.pi/2]*4,[1.]*4),feedback=[0.]*4,
        command_at=time.monotonic(),feedback_at=time.monotonic(),timeout=.3,feedback_timeout=.3,
        authorized=True,status_at=time.monotonic(),epoch=("test",0),was_sending=False,steering_reference=[math.pi/2]*4,pub=Mock(),stop_pub=Mock())


def test_large_turn_still_stops_until_measured_wheels_align():
    n=node();FourWsController.update(n)
    assert list(n.pub.publish.call_args.args[0].wheel_velocities)==[0.]*4
    n.feedback=[math.pi/2]*4;FourWsController.update(n)
    assert list(n.pub.publish.call_args.args[0].wheel_velocities)==[1.]*4


def test_stale_command_and_feedback_stop_and_forget_branch():
    for field in ['command_at','feedback_at']:
        n=node();n.was_sending=True;setattr(n,field,time.monotonic()-1.)
        FourWsController.update(n)
        assert json.loads(n.stop_pub.publish.call_args.args[0].data)['emergency']
        n.pub.publish.assert_not_called()
        assert n.steering_reference is None


def test_manual_wheel_commands_are_not_approximated():
    n=node();n.get_logger=lambda:Mock()
    command=SimpleNamespace(steering_angles=[-math.pi/2]*4,wheel_velocities=[-1.]*4)
    FourWsController.wheels(n,command)
    assert n.target==(command.steering_angles,command.wheel_velocities)
    assert n.steering_reference is None


def test_unauthorized_commands_are_not_buffered_for_later_takeover():
    n=node();n.target=None;n.authorized=False
    FourWsController.twist(n,Twist())
    FourWsController.wheels(n,SimpleNamespace(steering_angles=[0.]*4,wheel_velocities=[1.]*4))
    assert n.target is None
    FourWsController.status(n,SimpleNamespace(data=json.dumps({'connected':True,'owner':'ros','session':'test','resetId':0})))
    FourWsController.update(n);n.pub.publish.assert_not_called()


def test_feedback_recovery_does_not_resume_old_target():
    n=node();n.was_sending=True;n.feedback_at=time.monotonic()-1.
    FourWsController.update(n)
    n.feedback_at=time.monotonic();FourWsController.update(n)
    assert n.target is None;n.pub.publish.assert_not_called()


def test_nonfinite_feedback_cannot_bypass_alignment():
    n=node();n.was_sending=True
    FourWsController.joints(n,SimpleNamespace(name=[f'{i}_steer_joint' for i in ('fl','fr','rl','rr')],position=[float('nan')]*4))
    FourWsController.update(n)
    n.pub.publish.assert_not_called();n.stop_pub.publish.assert_called_once()


def test_reset_clears_previous_command_and_branch():
    n=node()
    FourWsController.status(n,SimpleNamespace(data=json.dumps({'connected':True,'owner':'ros','session':'test','resetId':1})))
    assert n.target is None;assert n.steering_reference is None


def test_status_timeout_disables_commands():
    n=node();n.was_sending=True;n.status_at=time.monotonic()-1.
    FourWsController.update(n)
    n.pub.publish.assert_not_called();assert n.target is None
