export const SENSOR_CONFIG=Object.freeze({
 schemaVersion:2,streamingEnabled:true,
 coordinates:{scene:'X left, Y up, Z forward; meters',ros:'X forward, Y left, Z up',sceneToRos:'[z,x,y]'},
 // Streaming requires the Node core and ROS bridge; standalone browser stays local.
 clock:{source:'system',stampAt:'measurement',scheduler:'monotonic',useSimTime:false},
 gnssOrigin:{latitudeDeg:31.241423,longitudeDeg:119.23123,altitudeM:2,anchor:'initial_vehicle_origin',initialHeadingDeg:0},
 rtk:[
  {id:'rtk_front',type:'GNSS_RTK',rateHz:10,position:[0,3.03,.8],outputFields:['latitude_deg','longitude_deg','altitude_m'],enabled:true},
  {id:'rtk_rear',type:'GNSS_RTK',rateHz:10,position:[0,3.03,-.8],outputFields:['latitude_deg','longitude_deg','altitude_m'],enabled:true},
 ],
 imu:{id:'imu',rateHz:100,position:[0,2.1,0],outputFields:['ax_mps2','ay_mps2','az_mps2','gx_radps','gy_radps','gz_radps'],enabled:true},
 cameras:[
  {id:'front',name:'前摄像头',position:[0,2.27,1.53],yaw:0,fovDeg:90,rateHz:5,width:320,height:180,maxLatencyMs:5000},
  {id:'rear',name:'后摄像头',position:[0,2.27,-1.53],yaw:Math.PI,fovDeg:90,rateHz:5,width:320,height:180,maxLatencyMs:5000},
  {id:'left',name:'左摄像头',position:[1.34,2.27,0],yaw:Math.PI/2,fovDeg:90,rateHz:5,width:320,height:180,maxLatencyMs:5000},
  {id:'right',name:'右摄像头',position:[-1.34,2.27,0],yaw:-Math.PI/2,fovDeg:90,rateHz:5,width:320,height:180,maxLatencyMs:5000},
 ],
 lidar:{id:'lidar_front',channels:36,position:[0,2.6,1.42],yaw:0,model:'ideal_36_snapshot',verticalAnglesDeg:Array.from({length:36},(_,i)=>-20+i),azimuthSamples:180,scanRateHz:10,minRangeM:.2,rangeM:30,renderRays:false,enabled:true},
 notes:'Ideal sensors, no noise/calibration. Altitude uses the configured WGS84 ellipsoid height (no geoid correction). LiDAR uses simplified cylinders/ground with snapshot time=0 per point; not a vendor scan. Images require an active browser renderer.'
});
