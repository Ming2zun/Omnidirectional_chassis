"""WGS84 geodetic -> fixed local ENU, matching the simulator's inverse transform."""
import math


def ecef(latitude, longitude, altitude):
    lat, lon = map(math.radians, (latitude, longitude))
    a, e2 = 6378137., 6.6943799901413165e-3
    n = a / math.sqrt(1-e2*math.sin(lat)**2)
    return ((n+altitude)*math.cos(lat)*math.cos(lon),
            (n+altitude)*math.cos(lat)*math.sin(lon),
            (n*(1-e2)+altitude)*math.sin(lat))


def enu(latitude, longitude, altitude, origin):
    ref = ecef(origin['latitudeDeg'], origin['longitudeDeg'], origin['altitudeM'])
    dx, dy, dz = (a-b for a, b in zip(ecef(latitude, longitude, altitude), ref))
    lat, lon = map(math.radians, (origin['latitudeDeg'], origin['longitudeDeg']))
    return (-math.sin(lon)*dx+math.cos(lon)*dy,
            -math.sin(lat)*math.cos(lon)*dx-math.sin(lat)*math.sin(lon)*dy+math.cos(lat)*dz,
            math.cos(lat)*math.cos(lon)*dx+math.cos(lat)*math.sin(lon)*dy+math.sin(lat)*dz)


def antenna_pose(front, rear, front_mount, rear_mount):
    """Return base position/yaw; mounts are ROS FLU, measured points are map ENU."""
    yaw = math.atan2(front[1]-rear[1], front[0]-rear[0])-math.atan2(front_mount[1]-rear_mount[1], front_mount[0]-rear_mount[0])
    c, s = math.cos(yaw), math.sin(yaw)
    positions = [(p[0]-c*m[0]+s*m[1], p[1]-s*m[0]-c*m[1], p[2]-m[2])
                 for p, m in [(front, front_mount), (rear, rear_mount)]]
    return tuple((a+b)/2 for a, b in zip(*positions)), math.atan2(s, c)
