import json,time,collections,math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import JointState,PointCloud2
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool,String
from tf2_ros import Buffer,TransformListener
rclpy.init();n=Node('alignment_smoke');buffer=Buffer();listener=TransformListener(buffer,n);rows=collections.defaultdict(list);subs=[];native={};pairs=[];pending=[];errors=[];joint_native={};joint_pairs=[]
def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
def take(k,**data):rows[k].append(dict(t=time.monotonic(),**data))
def native_odom(m):native[stamp(m)]=m;take('native_odom',frame=m.header.frame_id,child=m.child_frame_id)
def canonical_odom(m):
 take('odom',frame=m.header.frame_id,child=m.child_frame_id);pending.append(m)
 if stamp(m) in native:
  o=native[stamp(m)];pairs.append(max(abs(m.pose.pose.position.x+o.pose.pose.position.x),abs(m.pose.pose.position.y+o.pose.pose.position.y),abs(m.twist.twist.linear.x+o.twist.twist.linear.x),abs(m.twist.twist.angular.z-o.twist.twist.angular.z)))
def nj(m):joint_native[stamp(m)]=m

def cj(m):
 if stamp(m) in joint_native:
  o=joint_native[stamp(m)];joint_pairs.append(max(abs(m.position[0]+o.position[1]),abs(m.position[1]+o.position[0]),abs(m.velocity[0]+o.velocity[1]),abs(m.velocity[1]+o.velocity[0])))
subs.extend([n.create_subscription(Odometry,'/base/native_odom',native_odom,20),n.create_subscription(Odometry,'/odom',canonical_odom,20),n.create_subscription(JointState,'/base/native_joint_states',nj,20),n.create_subscription(JointState,'/joint_states',cj,20)])
for k,topic in [('source','/radar/points'),('processed','/radar_front/points')]:subs.append(n.create_subscription(PointCloud2,topic,lambda m,k=k:take(k,frame=m.header.frame_id),qos_profile_sensor_data))
subs.append(n.create_subscription(OccupancyGrid,'/radar_front/occupancy',lambda m:take('map',frame=m.header.frame_id),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
subs.append(n.create_subscription(Twist,'/base/driver_cmd_vel',lambda m:take('command',v=m.linear.x,w=m.angular.z),20))
subs.append(n.create_subscription(String,'/base/watchdog_status',lambda m:take('guard',data=json.loads(m.data)),20))
pub=n.create_publisher(Bool,'/radar/enable',1)
warm=time.monotonic()+3
while time.monotonic()<warm:rclpy.spin_once(n,timeout_sec=.005)
rows.clear();pairs.clear();joint_pairs.clear();pending.clear();errors.clear();start=time.monotonic();next_pub=0
try:
 while time.monotonic()-start<20:
  if time.monotonic()>=next_pub:pub.publish(Bool(data=True));next_pub=time.monotonic()+.05
  rclpy.spin_once(n,timeout_sec=.003)
  for m in pending[:]:
   try:
    tf=buffer.lookup_transform('odom','base_footprint',Time.from_msg(m.header.stamp));p=tf.transform.translation;q=tf.transform.rotation;pose=m.pose.pose
    yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    errors.append(max(abs(p.x-pose.position.x),abs(p.y-pose.position.y),abs(math.remainder(yaw(q)-yaw(pose.orientation),2*math.pi))));pending.remove(m)
   except Exception:pass
  pending[:]=pending[-20:]
finally:
 for _ in range(5):pub.publish(Bool(data=False));rclpy.spin_once(n,timeout_sec=.01)
mount=buffer.lookup_transform('base_footprint','radar_link',Time()).transform
result=dict(duration_s=time.monotonic()-start,counts={k:len(v) for k,v in rows.items()},rates={k:(len(v)-1)/(v[-1]['t']-v[0]['t']) for k,v in rows.items() if len(v)>1},frames={k:sorted(set((r['frame'],r.get('child','')) for r in rows[k])) for k in ['native_odom','odom','source','processed','map']},native_canonical_pairs=len(pairs),max_odom_conversion_error=max(pairs or [float('inf')]),native_canonical_joint_pairs=len(joint_pairs),max_joint_conversion_error=max(joint_pairs or [float('inf')]),tf_odom_comparisons=len(errors),max_tf_odom_error=max(errors or [float('inf')]),mount_translation=[mount.translation.x,mount.translation.y,mount.translation.z],base_always_zero=bool(rows['command']) and all(r['v']==r['w']==0 for r in rows['command']),guard_dry=bool(rows['guard']) and all(not r['data']['actuate'] for r in rows['guard']),publishers={t:[p.node_name for p in n.get_publishers_info_by_topic(t)] for t in ['/odom','/base/native_odom','/joint_states','/tf','/tf_static','/base/driver_cmd_vel','/radar/cmd_vel_safe','/cmd_vel']})
result['passed']=all(result['counts'].get(k,0)>v for k,v in [('odom',300),('native_odom',300),('source',150),('processed',150),('map',75)]) and len(errors)>250 and len(pairs)>250 and len(joint_pairs)>250 and result['max_tf_odom_error']<1e-6 and result['max_odom_conversion_error']<1e-8 and result['max_joint_conversion_error']<1e-8 and result['mount_translation']==[.15,.06,.19] and result['base_always_zero'] and result['guard_dry'] and result['publishers']['/odom']==['base_frame_adapter'] and len(result['publishers']['/base/native_odom'])==1 and sorted(result['publishers']['/tf_static'])==['base_frame_adapter','radar_tf','robot_state_publisher'] and not result['publishers']['/cmd_vel']
out=Path('~/radar_integration_artifacts/base_development_20261108T1940');(out/'alignment_smoke.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));n.destroy_node();rclpy.shutdown();assert result['passed']
