import {initial} from '../app/dynamics.mjs';
import {SENSOR_CONFIG as C} from '../app/sensor-config.mjs';
const origin=initial();
const heading=C.gnssOrigin.initialHeadingDeg*Math.PI/180;
// Scene +X points east, -Z north when the initial vehicle heading is north.
export function sceneToENU(x,y,z){
 const e=x-origin.x,n=origin.z-z,c=Math.cos(heading),s=Math.sin(heading);
 return [e*c+n*s,-e*s+n*c,y];
}
export function poseENU(s){return {position:sceneToENU(s.x,0,s.z),yaw:s.yaw-Math.PI/2-heading}}
export function mountWorld(s,position){
 const [x,y,z]=position,c=Math.cos(s.yaw),n=Math.sin(s.yaw);
 return [s.x+c*x+n*z,y,s.z-n*x+c*z];
}
// WGS84 ECEF <-> geodetic avoids degree-per-meter approximations.
const A=6378137,E2=6.6943799901413165e-3;
function ecef(lat,lon,h){const n=A/Math.sqrt(1-E2*Math.sin(lat)**2);return [(n+h)*Math.cos(lat)*Math.cos(lon),(n+h)*Math.cos(lat)*Math.sin(lon),(n*(1-E2)+h)*Math.sin(lat)]}
const lat0=C.gnssOrigin.latitudeDeg*Math.PI/180,lon0=C.gnssOrigin.longitudeDeg*Math.PI/180;
const xyz0=ecef(lat0,lon0,C.gnssOrigin.altitudeM);
export function enuToGeodetic([e,n,u]){
 const sl=Math.sin(lon0),cl=Math.cos(lon0),sp=Math.sin(lat0),cp=Math.cos(lat0);
 const x=xyz0[0]-sl*e-sp*cl*n+cp*cl*u,y=xyz0[1]+cl*e-sp*sl*n+cp*sl*u,z=xyz0[2]+cp*n+sp*u;
 const p=Math.hypot(x,y);let lat=Math.atan2(z,p*(1-E2)),h;
 for(let i=0;i<8;i++){const N=A/Math.sqrt(1-E2*Math.sin(lat)**2);h=p/Math.cos(lat)-N;lat=Math.atan2(z,p*(1-E2*N/(N+h)))}
 return {latitude:lat*180/Math.PI,longitude:Math.atan2(y,x)*180/Math.PI,altitude:h};
}
export function rtkSamples(s){return C.rtk.map(m=>({id:m.id,...enuToGeodetic(sceneToENU(...mountWorld(s,m.position)))}))}
export function imuSample(s,previous,dt){
 const c=Math.cos(s.yaw),n=Math.sin(s.yaw),ax=(s.vx-previous.vx)/dt,az=(s.vz-previous.vz)/dt,alpha=(s.w-previous.w)/dt;
 const [lx,,lz]=C.imu.position;
 return {linearAcceleration:[n*ax+c*az-alpha*lx-s.w*s.w*lz,c*ax-n*az+alpha*lz-s.w*s.w*lx,9.80665],angularVelocity:[0,0,s.w]};
}
export function sample(s,previous,dt,stampMs){return {stampMs,pose:poseENU(s),imu:imuSample(s,previous,dt)}}
