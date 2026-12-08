"""Real sensor/odometry dropout checks with hardware actuation disabled."""
import json
import os
from pathlib import Path
import re
import signal
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool,String

out=Path('~/radar_integration_artifacts/base_development_20261108T1940')
rclpy.init();node=Node('dry_hardware_validation')
base=[];safe=[];status=[];health=[];source=[];processed=[];enabled=False
subs=[node.create_subscription(Twist,'/base/driver_cmd_vel',lambda m:base.append((time.monotonic(),m.linear.x,m.angular.z)),10),node.create_subscription(Twist,'/radar/cmd_vel_safe',lambda m:safe.append((time.monotonic(),m.linear.x,m.angular.z)),10),node.create_subscription(String,'/base/watchdog_status',lambda m:status.append((time.monotonic(),json.loads(m.data))),10),node.create_subscription(String,'/radar_front/status',lambda m:health.append((time.monotonic(),json.loads(m.data))),10),node.create_subscription(PointCloud2,'/radar/points',lambda m:source.append(time.monotonic()),10),node.create_subscription(PointCloud2,'/radar_front/points',lambda m:processed.append(time.monotonic()),10)]
pub=node.create_publisher(Bool,'/radar/enable',1)
def spin(seconds):
 end=time.monotonic()+seconds
 next_publish=0
 while time.monotonic()<end:
  now=time.monotonic()
  if now>=next_publish:pub.publish(Bool(data=enabled));next_publish=now+.05
  rclpy.spin_once(node,timeout_sec=.005)
def event(name,**kwargs):
 row=dict(event=name,unix=time.time(),monotonic=time.monotonic(),**kwargs)
 with (out/'events.jsonl').open('a') as f:f.write(json.dumps(row)+'\n')
 return row
def process_identity(pid,word):
 assert word.encode() in Path(f'/proc/{pid}/cmdline').read_bytes()
report={};paused=[]
try:
 spin(3)
 assert status and status[-1][1]['actuate'] is False,'Requires dry base'
 assert source and processed,'Requires real radar + real odometry'
 native=status[-1][1]['base_pid'];process_identity(native,'turtlebot3_ros')
 driver=int(re.search(r'\[awr1843_driver-\d+\]: process started with pid \[(\d+)\]',(out/'radar.log').read_text()).group(1));process_identity(driver,'awr1843_driver')
 event('dry_validation_begin',base_pid=native,radar_pid=driver)
 enabled=True;spin(3)
 enabled_window=safe[-40:]
 report['enabled_dry_output_max']=[max(abs(v[i]) for v in enabled_window) for i in (1,2)]
 enabled=False;disabled=event('dry_enable_false');spin(.5)
 report['disable_first_zero_s']=next((t-disabled['monotonic'] for t,v,w in safe if t>=disabled['monotonic'] and v==w==0),None)
 enabled=True;spin(1)
 stop=event('dry_radar_sigstop');os.kill(driver,signal.SIGSTOP);paused.append(driver);spin(2.4)
 report['sensor_dropout_stale']=any(t>stop['monotonic'] and h['stale'] for t,h in health)
 report['sensor_dropout_output_zero']=all(v==w==0 for t,v,w in safe if stop['monotonic']+.5<t<stop['monotonic']+2.3)
 resume=event('dry_radar_sigcont');os.kill(driver,signal.SIGCONT);paused.remove(driver);spin(.5)
 report['source_frames_first_quarter_second_after_resume']=sum(resume['monotonic']<=t<=resume['monotonic']+.25 for t in source)
 spin(1.5)
 stop=event('dry_odometry_sigstop');os.kill(native,signal.SIGSTOP);paused.append(native);spin(2.4)
 report['odom_dropout_stale']=any(t>stop['monotonic'] and h['stale'] for t,h in health)
 report['odom_dropout_processed_after_one_second']=sum(t>stop['monotonic']+1 for t in processed)
 report['odom_dropout_output_zero']=all(v==w==0 for t,v,w in safe if stop['monotonic']+.5<t<stop['monotonic']+2.3)
 event('dry_odometry_sigcont');os.kill(native,signal.SIGCONT);paused.remove(native);spin(2)
 report['base_output_always_zero']=all(v==w==0 for t,v,w in base)
 report['controller_caps_respected']=all(abs(v)<=.050001 and abs(w)<=.200001 for t,v,w in safe)
 report['base_pid']=native;report['radar_pid']=driver
 report['passed']=all(report[k] for k in ['sensor_dropout_stale','sensor_dropout_output_zero','odom_dropout_stale','odom_dropout_output_zero','base_output_always_zero','controller_caps_respected']) and report['odom_dropout_processed_after_one_second']==0 and report['source_frames_first_quarter_second_after_resume']<=6
 event('dry_validation_end',passed=report['passed'])
finally:
 for pid in paused:os.kill(pid,signal.SIGCONT)
 enabled=False;spin(.3)
 node.destroy_node();rclpy.shutdown()
 path=out/'dry_hardware_validation.json'
 if path.exists():path=out/'dry_hardware_validation_retry.json'
 path.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
if not report.get('passed'):raise SystemExit(1)
