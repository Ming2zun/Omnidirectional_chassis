"""End-to-end stage changes, paused map clearing and current-stage lidar geometry."""
import asyncio,json,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
import websockets

rclpy.init();node=rclpy.create_node('cotton_growth_cloud_check');seen={};empty={'map':0,'registered':0,'segmented':0}
def cloud(key,msg):
 seen[key]=msg
 if key in empty and not msg.width:empty[key]+=1
for key,topic in [('raw','/sim/lidar/points'),('registered','/sim/slam/registered_points'),('map','/sim/slam/local_map'),('segmented','/sim/segmentation/accumulated_points')]:
 node.create_subscription(PointCloud2,topic,lambda m,k=key:cloud(k,m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL) if key in ('map','segmented') else qos_profile_sensor_data)
node.create_subscription(String,'/sim/status',lambda m:seen.update(status=json.loads(m.data)),10)
def crop_count(msg,offset=0):
 if not msg.width:return 0
 field=next(f for f in msg.fields if f.name=='z')
 dtype=np.dtype({'names':['z'],'formats':['<f4'],'offsets':[field.offset],'itemsize':msg.point_step})
 z=np.frombuffer(bytes(msg.data),dtype=dtype)['z']+offset
 return int(np.count_nonzero((z>.4)&(z<1.6)))
async def wait(predicate,timeout=6):
 end=time.monotonic()+timeout
 while time.monotonic()<end:
  rclpy.spin_once(node,timeout_sec=0)
  if predicate():return
  await asyncio.sleep(.005)
 raise AssertionError('Timeout waiting for stage/cloud state: '+str(seen.get('status')))
async def main():
 await wait(lambda:all(k in seen for k in ['status','raw','map','registered','segmented']) and seen['map'].width>100)
 assert seen['status']['growthStage']=='opening',seen['status']
 report={'openingRawCropHits':crop_count(seen['raw'],2.6),'openingMapCropHits':crop_count(seen['map'])}
 async with websockets.connect('ws://127.0.0.1:8765/browser') as ws:
  hello=json.loads(await ws.recv());seq=0
  async def drain():
   async for message in ws:pass
  reader=asyncio.create_task(drain())
  async def command(action,**values):
   nonlocal seq
   seq+=1
   await ws.send(json.dumps({'session':hello['session'],'seq':seq,'sentMs':time.time()*1000,'action':action,**values}))
  try:
   await command('owner',value='manual');await wait(lambda:seen['status']['owner']=='manual')
   await command('pause',value=True);await wait(lambda:seen['status']['paused'])
   old=seen['status']['sceneRevision'];clear_before=empty.copy()
   await command('stage',value='seedling')
   await wait(lambda:seen['status']['sceneRevision']==old+1 and empty['map']>clear_before['map'] and empty['registered']>clear_before['registered'] and empty['segmented']>clear_before['segmented'])
   assert seen['map'].width==seen['registered'].width==seen['segmented'].width==0
   await command('pause',value=False)
   await wait(lambda:seen['map'].width>100 and not seen['status']['paused'])
   report.update(seedlingRawCropHits=crop_count(seen['raw'],2.6),seedlingMapCropHits=crop_count(seen['map']),pausedMapCleared=True,pausedSegmentedCloudCleared=True)
   assert report['seedlingRawCropHits']<report['openingRawCropHits']/2,report
   assert report['seedlingMapCropHits']<report['openingMapCropHits']/2,report
   for stage in ['opening','seedling','opening']:await command('stage',value=stage)
   await wait(lambda:seen['status']['sceneRevision']==old+4 and seen['status']['growthStage']=='opening' and crop_count(seen['map'])>report['openingMapCropHits']/2)
   report.update(finalStage=seen['status']['growthStage'],finalRevision=seen['status']['sceneRevision'])
   Path('simworld/outputs/linux/ros-growth-cloud.json').write_text(json.dumps(report,indent=2))
   print('PASS stage geometry, paused clearing, rapid switches',report)
  finally:
   await command('stage',value='opening');await command('pause',value=False)
   reader.cancel()
   try:await reader
   except asyncio.CancelledError:pass
try:asyncio.run(main())
finally:node.destroy_node();rclpy.try_shutdown()
