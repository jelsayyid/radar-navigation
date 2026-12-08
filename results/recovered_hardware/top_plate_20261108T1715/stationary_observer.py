import collections
import json
import math
import pathlib
import statistics
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

OUT = pathlib.Path('~/radar_integration_artifacts/top_plate_20261108T1715')
rclpy.init()
node = Node('stationary_validation_observer')
stream = (OUT/'observations.jsonl').open('w', buffering=1)
counts = collections.Counter()
arrivals = collections.defaultdict(list)
ages = collections.defaultdict(list)
schemas = {}
subs = []
started = time.monotonic()

def emit(kind, **data):
    stream.write(json.dumps(dict(kind=kind, monotonic=time.monotonic(), unix=time.time(), **data), allow_nan=True)+'\n')

def cloud(kind, msg):
    now = time.monotonic()
    counts[kind] += 1
    arrivals[kind].append(now)
    stamp = msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
    ages[kind].append((node.get_clock().now().nanoseconds-stamp)/1e6)
    fields = [f.name for f in msg.fields]
    if kind not in schemas:
        schemas[kind] = dict(frame=msg.header.frame_id, fields=[dict(name=f.name,offset=f.offset,datatype=f.datatype,count=f.count) for f in msg.fields], point_step=msg.point_step, is_bigendian=msg.is_bigendian)
        emit('schema', topic=kind, **schemas[kind])
    points = [[float(v) for v in p] for p in read_points(msg, field_names=fields, skip_nans=False)]
    emit(kind, stamp_ns=stamp, frame=msg.header.frame_id, points=points, width=msg.width, height=msg.height)

def status(msg):
    counts['status'] += 1
    emit('status', data=json.loads(msg.data))

def metadata(msg):
    counts['metadata'] += 1
    emit('metadata', data=json.loads(msg.data))

def occupancy(msg):
    counts['occupancy'] += 1
    arrivals['occupancy'].append(time.monotonic())
    occupied = [[i,v] for i,v in enumerate(msg.data) if v >= 65]
    known = sum(v >= 0 for v in msg.data)
    emit('occupancy', stamp_ns=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec, frame=msg.header.frame_id, occupied=occupied, known=known, unknown=len(msg.data)-known, resolution=msg.info.resolution, width=msg.info.width,height=msg.info.height,origin=[msg.info.origin.position.x,msg.info.origin.position.y,msg.info.origin.position.z])

def tf(kind,msg):
    for t in msg.transforms:
        v,q=t.transform.translation,t.transform.rotation
        emit(kind,parent=t.header.frame_id,child=t.child_frame_id,translation=[v.x,v.y,v.z],rotation=[q.x,q.y,q.z,q.w])

for kind,topic in [('source','/radar/points'),('raw','/radar_front/points_raw'),('processed','/radar_front/points')]:
    subs.append(node.create_subscription(PointCloud2,topic,lambda m,k=kind:cloud(k,m),qos_profile_sensor_data))
subs += [node.create_subscription(String,'/radar_front/status',status,10),node.create_subscription(String,'/radar_front/metadata',metadata,10),node.create_subscription(OccupancyGrid,'/radar_front/occupancy',occupancy,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),node.create_subscription(TFMessage,'/tf_static',lambda m:tf('tf_static',m),QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)),node.create_subscription(TFMessage,'/tf',lambda m:tf('tf',m),qos_profile_sensor_data)]
emit('observer_start')
snapshot_done = False
try:
    while time.monotonic()-started < 3600 and not (OUT/'finish_observer').exists():
        rclpy.spin_once(node,timeout_sec=.05)
        if not snapshot_done and time.monotonic()-started > 4:
            result = dict(nodes=node.get_node_names_and_namespaces(),topics=node.get_topic_names_and_types(),endpoints={})
            for topic in ['/radar/points','/radar_front/points_raw','/radar_front/points','/radar_front/status','/radar_front/occupancy','/tf_static','/tf','/cmd_vel']:
                result['endpoints'][topic] = {direction:[dict(node=e.node_name,namespace=e.node_namespace,type=e.topic_type,qos=str(e.qos_profile)) for e in getter(topic)] for direction,getter in [('publishers',node.get_publishers_info_by_topic),('subscriptions',node.get_subscriptions_info_by_topic)]}
            (OUT/'live_graph.json').write_text(json.dumps(result,indent=2)+'\n')
            snapshot_done=True
except KeyboardInterrupt:
    pass
finally:
    report = dict(elapsed_seconds=time.monotonic()-started,counts=dict(counts),schemas=schemas,rates={},age_ms={})
    for kind,values in arrivals.items():
        report['rates'][kind] = (len(values)-1)/(values[-1]-values[0]) if len(values)>1 else None
    for kind,values in ages.items():
        report['age_ms'][kind]=dict(p50=statistics.median(values),p95=sorted(values)[max(0,math.ceil(len(values)*.95)-1)],max=max(values))
    (OUT/'observer_summary.json').write_text(json.dumps(report,indent=2)+'\n')
    emit('observer_end',summary=report)
    stream.close()
    node.destroy_node()
    rclpy.shutdown()
    print(json.dumps(report,indent=2),flush=True)
