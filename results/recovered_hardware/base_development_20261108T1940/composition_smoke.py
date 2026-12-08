import json,time,collections,math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool,String
from tf2_msgs.msg import TFMessage
rclpy.init();node=Node('composition_smoke');rows=collections.defaultdict(list);subs=[];edges=collections.defaultdict(set)
def take(k,**data):rows[k].append(dict(t=time.monotonic(),**data))
subs.append(node.create_subscription(Odometry,'/odom',lambda m:take('odom',frame=m.header.frame_id,child=m.child_frame_id),20))
for k,topic in [('source','/radar/points'),('processed','/radar_front/points')]:subs.append(node.create_subscription(PointCloud2,topic,lambda m,k=k:take(k,frame=m.header.frame_id,stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec),qos_profile_sensor_data))
subs.append(node.create_subscription(OccupancyGrid,'/radar_front/occupancy',lambda m:take('map',frame=m.header.frame_id),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
for k,topic in [('base','/base/driver_cmd_vel'),('safe','/radar/cmd_vel_safe')]:subs.append(node.create_subscription(Twist,topic,lambda m,k=k:take(k,v=m.linear.x,w=m.angular.z),20))
for k,topic in [('guard','/base/watchdog_status'),('health','/radar_front/status')]:subs.append(node.create_subscription(String,topic,lambda m,k=k:take(k,data=json.loads(m.data)),20))
def tf(m):
 for tr in m.transforms:
  if tr.child_frame_id in ['base_footprint','base_link','radar_link']:edges[tr.header.frame_id+' -> '+tr.child_frame_id].add(tuple([tr.transform.translation.x,tr.transform.translation.y,tr.transform.translation.z,tr.transform.rotation.x,tr.transform.rotation.y,tr.transform.rotation.z,tr.transform.rotation.w]))
subs.append(node.create_subscription(TFMessage,'/tf',tf,qos_profile_sensor_data));subs.append(node.create_subscription(TFMessage,'/tf_static',tf,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
enable=node.create_publisher(Bool,'/radar/enable',1)
start=time.monotonic();next_pub=0
try:
 while time.monotonic()-start<20:
  now=time.monotonic()
  if now>=next_pub:enable.publish(Bool(data=True));next_pub=now+.05
  rclpy.spin_once(node,timeout_sec=.005)
finally:
 for _ in range(5):enable.publish(Bool(data=False));rclpy.spin_once(node,timeout_sec=.01)
result=dict(duration=time.monotonic()-start,counts={k:len(v) for k,v in rows.items()},rates={k:(len(v)-1)/(v[-1]['t']-v[0]['t']) for k,v in rows.items() if len(v)>1},frames={k:sorted(set(r['frame'] for r in rows[k])) for k in ['odom','source','processed','map']},tf_edges=sorted(edges),base_always_zero=bool(rows['base']) and all(r['v']==r['w']==0 for r in rows['base']),guard_dry=bool(rows['guard']) and all(not r['data']['actuate'] for r in rows['guard']),max_dry_output=[max([abs(r['v']) for r in rows['safe']]+[0]),max([abs(r['w']) for r in rows['safe']]+[0])],publishers={k:[p.node_name for p in node.get_publishers_info_by_topic(k)] for k in ['/odom','/radar/points','/base/driver_cmd_vel','/radar/cmd_vel_safe','/cmd_vel','/tf','/tf_static']})
result['passed']=all(result['counts'].get(k,0)>n for k,n in [('odom',300),('source',150),('processed',150),('map',75)]) and result['base_always_zero'] and result['guard_dry'] and sorted(result['publishers']['/tf'])==['diff_drive_controller','robot_state_publisher'] and sorted(result['publishers']['/tf_static'])==['radar_tf','robot_state_publisher'] and result['frames']['processed']==['odom'] and result['frames']['map']==['odom'] and not result['publishers']['/cmd_vel']
Path('~/radar_integration_artifacts/base_development_20261108T1940/composition_smoke.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));node.destroy_node();rclpy.shutdown()
assert result['passed']
