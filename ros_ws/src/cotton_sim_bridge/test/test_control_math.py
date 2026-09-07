import math
import pytest
from cotton_sim_bridge.control_math import wheel_targets, validate_wheels

def test_forward_crab_spin_and_saturation():
    a,v=wheel_targets(1,0,0);assert a==[0]*4;assert v==pytest.approx([1/.55]*4)
    for sign in [-1,1]:
        a,v=wheel_targets(0,sign,0);assert a==pytest.approx([sign*math.pi/2]*4);assert v==pytest.approx([1/.55]*4)
    a,v=wheel_targets(0,0,.5)
    # Reconstruct rigid-body contact velocities from angles and signed speeds.
    for angle,speed,(x,y) in zip(a,v,[(1,1.2),(1,-1.2),(-1,1.2),(-1,-1.2)]):
        assert speed*.55*math.cos(angle)==pytest.approx(-.5*y)
        assert speed*.55*math.sin(angle)==pytest.approx(.5*x)
    _,v=wheel_targets(5,5,2);assert max(map(abs,v))==pytest.approx(2*math.pi)

def test_invalid_commands():
    with pytest.raises(ValueError):wheel_targets(float('nan'),0,0)
    with pytest.raises(ValueError):validate_wheels([0]*3,[0]*4)
    with pytest.raises(ValueError):validate_wheels([2]*4,[0]*4)
    with pytest.raises(ValueError):validate_wheels([0]*4,[7]*4)

@pytest.mark.parametrize('left',[-1.,1.])
def test_crab_correction_crossing_zero_does_not_flip_steering(left):
    angles,_=wheel_targets(0,left,-.01)
    for yaw in [.001,-.002,.02,-.02,0.,.001]:
        new,speeds=wheel_targets(0,left,yaw,reference_angles=angles)
        assert max(abs(a-b) for a,b in zip(new,angles))<math.radians(5)
        assert min(map(abs,speeds))>1.
        validate_wheels(new,speeds)
        # Approximation is bounded by five degrees at each wheel contact.
        for a,s,(x,y) in zip(new,speeds,[(1,1.2),(1,-1.2),(-1,1.2),(-1,-1.2)]):
            vx,vy=-yaw*y,left+yaw*x
            error=math.hypot(s*.55*math.cos(a)-vx,s*.55*math.sin(a)-vy)
            assert error<=math.hypot(vx,vy)*math.sin(math.radians(5))+1e-9
        angles=new


def test_real_turn_exits_hold_band_and_respects_limits():
    previous,_=wheel_targets(0,1,-.001)
    exact,speeds=wheel_targets(0,1,.3)
    actual,values=wheel_targets(0,1,.3,reference_angles=previous)
    assert actual==pytest.approx(exact);assert values==pytest.approx(speeds)
    assert max(abs(a-b) for a,b in zip(actual,previous))>math.pi/2
    a,v=wheel_targets(5,5,2,reference_angles=actual)
    validate_wheels(a,v)


def test_hold_can_be_disabled_and_reversal_preserves_wheel_branch():
    ref=[math.pi/2]*4
    a,v=wheel_targets(0,-1,0,reference_angles=ref)
    assert a==pytest.approx(ref);assert all(s<0 for s in v)
    nominal,_=wheel_targets(0,1,.01)
    a,_=wheel_targets(0,1,.01,reference_angles=ref,boundary_hold_deg=0)
    assert a==pytest.approx(nominal)
    with pytest.raises(ValueError):wheel_targets(0,1,0,reference_angles=[float('nan')]*4)


def test_stationary_turn_center_wheel_keeps_its_angle():
    reference=[.7,.2,.1,-.4]
    angles,speeds=wheel_targets(.6,-.5,.5,reference_angles=reference)
    assert speeds[0]==0.;assert angles[0]==reference[0]
