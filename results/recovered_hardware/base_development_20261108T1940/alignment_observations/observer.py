import argparse
import collections
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import JointState, Imu, BatteryState, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from turtlebot3_msgs.msg import SensorState
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool
from tf2_msgs.msg import TFMessage

ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);args=ap.parse_args()
out=args.output;out.mkdir(parents=True,exist_ok=True)
rclpy.init();node=Node('hardware_evidence_observer');f=(out/'observations.jsonl').open('w',buffering=1)
counts=collections.Counter();subs=[]
def emit(kind,**data):
 counts[kind]+=1;f.write(json.dumps(dict(kind=kind,unix=time.time(),monotonic=time.monotonic(),**data))+'\n')
def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def odom(m):emit('odom',stamp_ns=stamp(m),frame=m.header.frame_id,child=m.child_frame_id,x=m.pose.pose.position.x,y=m.pose.pose.position.y,yaw=yaw(m.pose.pose.orientation),linear=m.twist.twist.linear.x,angular=m.twist.twist.angular.z)
def joint(m):emit('joints',stamp_ns=stamp(m),names=list(m.name),position=list(m.position),velocity=list(m.velocity),effort=list(m.effort))
def sensor(m):emit('sensor',stamp_ns=stamp(m),torque=m.torque,battery=m.battery,left_encoder=m.left_encoder,right_encoder=m.right_encoder)
def imu(m):emit('imu',stamp_ns=stamp(m),yaw=yaw(m.orientation),angular_z=m.angular_velocity.z)
def tf(kind,m):
 for t in m.transforms:
  if t.child_frame_id not in ['base_footprint','base_link','radar_link']:continue
  p,q=t.transform.translation,t.transform.rotation
  emit(kind,stamp_ns=stamp(t),parent=t.header.frame_id,child=t.child_frame_id,translation=[p.x,p.y,p.z],rotation=[q.x,q.y,q.z,q.w])
schemas={}
def cloud(kind,m):
 fields=[p.name for p in m.fields]
 if kind not in schemas:schemas[kind]=dict(frame=m.header.frame_id,fields=fields,point_step=m.point_step);emit('schema',topic=kind,**schemas[kind])
 points=[[float(v) for v in p] for p in read_points(m,field_names=fields,skip_nans=False)]
 emit(kind,stamp_ns=stamp(m),frame=m.header.frame_id,points=points)
def occupancy(m):emit('occupancy',stamp_ns=stamp(m),frame=m.header.frame_id,occupied=[[i,v] for i,v in enumerate(m.data) if v>=65],unknown=sum(v<0 for v in m.data))
def twist(kind,m):emit(kind,linear=m.linear.x,angular=m.angular.z)
subs.extend([node.create_subscription(Odometry,'/odom',odom,20),node.create_subscription(JointState,'/joint_states',joint,20),node.create_subscription(SensorState,'/sensor_state',sensor,20),node.create_subscription(Imu,'/base/native_imu',imu,qos_profile_sensor_data),node.create_subscription(TFMessage,'/tf',lambda m:tf('tf',m),qos_profile_sensor_data),node.create_subscription(TFMessage,'/tf_static',lambda m:tf('tf_static',m),QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)),node.create_subscription(OccupancyGrid,'/radar_front/occupancy',occupancy,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))])
for kind,topic in [('source','/radar/points'),('processed','/radar_front/points')]:subs.append(node.create_subscription(PointCloud2,topic,lambda m,k=kind:cloud(k,m),qos_profile_sensor_data))
for kind,topic in [('base_command','/base/driver_cmd_vel'),('safe_command','/radar/cmd_vel_safe')]:subs.append(node.create_subscription(Twist,topic,lambda m,k=kind:twist(k,m),20))
for kind,topic in [('base_status','/base/watchdog_status'),('control_status','/radar/control_status'),('radar_status','/radar_front/status')]:subs.append(node.create_subscription(String,topic,lambda m,k=kind:emit(k,data=json.loads(m.data)),20))
subs.append(node.create_subscription(Bool,'/radar/enable',lambda m:emit('enable',value=m.data),20))
started=time.monotonic();snapshot=0
try:
 while time.monotonic()-started<7200 and not (out/'finish_observer').exists():
  rclpy.spin_once(node,timeout_sec=.05)
  if time.monotonic()-snapshot>10:
   g=dict(unix=time.time(),nodes=node.get_node_names_and_namespaces(),topics=node.get_topic_names_and_types(),endpoints={})
   for topic in ['/odom','/tf','/tf_static','/radar/points','/base/driver_cmd_vel','/radar/cmd_vel_safe','/cmd_vel']:
    g['endpoints'][topic]=dict(publishers=[dict(name=p.node_name,namespace=p.node_namespace,type=p.topic_type,qos=str(p.qos_profile)) for p in node.get_publishers_info_by_topic(topic)],subscriptions=[dict(name=p.node_name,namespace=p.node_namespace,type=p.topic_type) for p in node.get_subscriptions_info_by_topic(topic)])
   (out/'graph_latest.json').write_text(json.dumps(g,indent=2)+'\n');snapshot=time.monotonic()
except KeyboardInterrupt:pass
finally:
 (out/'observer_summary.json').write_text(json.dumps(dict(counts=counts,schemas=schemas),indent=2)+'\n')
 f.close();node.destroy_node();rclpy.shutdown()
