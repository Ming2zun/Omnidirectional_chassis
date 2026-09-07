import math
import pytest
from cotton_sim_bridge.geodesy import enu, antenna_pose
ORIGIN={'latitudeDeg':31.241423,'longitudeDeg':119.23123,'altitudeM':2.}

def test_configured_origin_is_map_zero():
    assert enu(31.241423,119.23123,2.,ORIGIN)==pytest.approx((0,0,0),abs=1.e-9)

def test_east_north_and_height_have_correct_sign():
    assert enu(31.241423,119.23124,2.,ORIGIN)[0]>.9
    assert enu(31.241433,119.23123,2.,ORIGIN)[1]>1.1
    assert enu(31.241423,119.23123,5.03,ORIGIN)==pytest.approx((0,0,3.03),abs=1.e-7)

@pytest.mark.parametrize('yaw',[0,math.pi/2,-math.pi/2,math.pi,.4])
def test_dual_antenna_lever_arm_and_heading(yaw):
    mounts=[(.8,.1,3.03),(-.8,.1,3.03)];base=(5.,-3.,0.)
    points=[(base[0]+math.cos(yaw)*x-math.sin(yaw)*y,base[1]+math.sin(yaw)*x+math.cos(yaw)*y,z) for x,y,z in mounts]
    pos,angle=antenna_pose(*points,*mounts)
    assert pos==pytest.approx(base,abs=1.e-8)
    assert math.sin(angle-yaw)==pytest.approx(0,abs=1.e-8)
