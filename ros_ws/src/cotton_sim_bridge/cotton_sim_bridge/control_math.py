"""FL/FR/RL/RR, FLU axes and SI units. No Gazebo motor sign inversion."""
import math

def wheel_targets(forward,left,yaw,radius=.55,wheelbase=2.,track=2.4,max_rpm=60., *, reference_angles=None, boundary_hold_deg=5.):
    if not all(math.isfinite(v) for v in (forward,left,yaw)) or abs(forward)>5 or abs(left)>5 or abs(yaw)>2:
        raise ValueError('invalid body velocity')
    if not math.isfinite(boundary_hold_deg) or not 0 <= boundary_hold_deg <= 10:
        raise ValueError('boundary hold must be between 0 and 10 degrees')
    if reference_angles is not None:
        validate_wheels(reference_angles,[0.]*4)
    hold=math.radians(boundary_hold_deg)
    angles=[]; speeds=[]
    for x,y in [(wheelbase/2,track/2),(wheelbase/2,-track/2),(-wheelbase/2,track/2),(-wheelbase/2,-track/2)]:
        vx,vy=forward-yaw*y,left+yaw*x
        angle=math.atan2(vy,vx);speed=math.hypot(vx,vy)/radius
        if angle>math.pi/2:angle-=math.pi;speed=-speed
        elif angle<-math.pi/2:angle+=math.pi;speed=-speed
        if reference_angles is not None and math.hypot(vx,vy)<=1e-10:
            angle=reference_angles[len(angles)];speed=0.
        elif reference_angles is not None:
            previous=reference_angles[len(angles)]
            # At +/-90 the exact representation flips by 180 degrees. Keep the
            # previous branch within a narrow band and project onto its limit.
            # This bounds the contact-velocity approximation to sin(hold).
            if hold>0 and abs(angle-previous)>math.pi/2 and math.pi/2-abs(angle)<=hold:
                angle=math.copysign(math.pi/2,previous)
                speed=(vx*math.cos(angle)+vy*math.sin(angle))/radius
        angles.append(angle);speeds.append(speed)
    limit=max_rpm*math.pi/30;peak=max(map(abs,speeds))
    if peak>limit:speeds=[v*limit/peak for v in speeds]
    return angles,speeds

def validate_wheels(angles,speeds,max_rpm=60.):
    if len(angles)!=4 or len(speeds)!=4 or not all(math.isfinite(v) for v in [*angles,*speeds]):raise ValueError('four finite angles and velocities required')
    if any(abs(v)>math.pi/2+1e-9 for v in angles):raise ValueError('steering exceeds +/-90 degrees')
    if any(abs(v)>max_rpm*math.pi/30+1e-9 for v in speeds):raise ValueError('speed exceeds +/-60 rpm')
