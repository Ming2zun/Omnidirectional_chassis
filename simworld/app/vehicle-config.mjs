export const PHYSICS_RATE_HZ=200;
export const FARM_BOUNDS=Object.freeze({halfWidth:62,halfDepth:56});
export const FARM_OBSTACLES=Object.freeze([
 {id:'workshop',x:-48,z:24,r:5.9},
 {id:'tank',x:48,z:26,r:3.2},
 {id:'rock-east',x:37,z:34,r:1},
 {id:'rock-west',x:-38,z:34,r:.9},
 {id:'rock-north',x:39,z:-35,r:1.3},
]);
export const VEHICLE=Object.freeze({massKg:900,yawInertia:1200,trackM:2.4,wheelbaseM:2,wheelRadiusM:.55,maxSteerDeg:90,maxRpm:60,steerRateDegPerSec:60,rpmRatePerSec:30,friction:.72,motorForceN:900,cornerStiffness:4200,longitudinalStiffness:1400,collisionRadiusM:2.25});
// Three.js: +X is vehicle LEFT, +Y UP, +Z FORWARD. Positive yaw/steer turns LEFT.
// ROS FLU conversion: [x_ros,y_ros,z_ros] = [z_three,x_three,y_three].
export const WHEEL_LAYOUT=Object.freeze([
 {id:'fl',name:'左前轮',x:1.2,z:1}, {id:'fr',name:'右前轮',x:-1.2,z:1},
 {id:'rl',name:'左后轮',x:1.2,z:-1}, {id:'rr',name:'右后轮',x:-1.2,z:-1},
]);
