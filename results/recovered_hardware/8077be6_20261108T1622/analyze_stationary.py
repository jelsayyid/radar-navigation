import collections
import hashlib
import json
import math
import pathlib
import sqlite3
import statistics

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

out=pathlib.Path('~/radar_integration_artifacts/8077be6_20261108T1622')
rows=[json.loads(l) for l in (out/'observations.jsonl').read_text().splitlines()]
events=[json.loads(l) for l in (out/'operator_events.jsonl').read_text().splitlines()]
source=[r for r in rows if r['kind']=='source']
processed=[r for r in rows if r['kind']=='processed']
last=source[-1]
stop=next(e for e in events if e['event']=='acquisition_stop_requested')
stale=next(r for r in rows if r['kind']=='status' and r['monotonic']>last['monotonic'] and r['data']['stale'])
unknown=next(r for r in rows if r['kind']=='occupancy' and r['monotonic']>last['monotonic'] and r['known']==0)
history=collections.deque()
transform_errors=[]
raw_errors=[]
sources={r['stamp_ns']:r for r in source}
for r in rows:
    if r['kind']=='source':history.append(r)
    if r['kind']=='raw' and r['stamp_ns'] in sources:
        original=sources[r['stamp_ns']]['points']
        assert len(original)==len(r['points'])
        raw_errors += [max(abs(a-b) for a,b in zip(p[:4],q)) for p,q in zip(original,r['points'])]
    if r['kind']!='processed':continue
    while history and history[0]['stamp_ns']<r['stamp_ns']-510000000:history.popleft()
    candidates=[[v[0]+.036,v[1]-.065,v[2]+.185,v[3]] for s in history if s['stamp_ns']<=r['stamp_ns'] for v in s['points']]
    if candidates:
        transform_errors.extend(min(math.dist(q,v) for v in candidates) for q in r['points'])

def interval_rate(rr):
    return (len(rr)-1)/(rr[-1]['monotonic']-rr[0]['monotonic']) if len(rr)>1 else None

stable_start=source[0]['monotonic']+5
stable_end=last['monotonic']-.5
rates={}
for kind in ['source','raw','processed','occupancy']:
    rr=[r for r in rows if r['kind']==kind and stable_start<=r['monotonic']<=stable_end]
    rates[kind]=dict(messages=len(rr),first_to_last_hz=interval_rate(rr),interval_seconds=rr[-1]['monotonic']-rr[0]['monotonic'] if rr else None)
metadata=[r['data'] for r in rows if r['kind']=='metadata']
quality_errors=[]
for m in metadata:
    if m['stamp_ns'] in sources:
        original=sources[m['stamp_ns']]['points']
        side=m['metadata']['side_info_db']
        assert len(side)==len(original)
        quality_errors += [abs(a-b) for p,q in zip(original,side) for a,b in zip(p[4:],q)]
quality=[v for r in source for p in r['points'] for v in p[4:]]
maps=[r for r in rows if r['kind']=='occupancy']
summary=dict(
    navigation_revision='8077be6a5c1cbf996d914daf03203b3f5c6771ed',
    preserved_driver_revision='9bee6926c19a846af50e3197726adbf625b8291b',
    tests=dict(build='PASS',offline=dict(passed=26,failed=0),required_middleware=dict(domain=89,passed=1,failed=0)),
    physical_domain=30,fixed_frame='base_footprint',robot_motion_commanded=False,
    steady_window_rates=rates,
    probe_30s=json.loads((out/'probe_30s.json').read_text()),
    source=dict(observed_frames=len(source),empty_frames=sum(not r['points'] for r in source),points=sum(len(r['points']) for r in source),quality_values=len(quality),finite_quality_values=sum(math.isfinite(v) for v in quality),schema=next(r for r in rows if r['kind']=='schema' and r['topic']=='source')),
    transform=dict(observed=[r for r in rows if r['kind']=='tf_static'],dynamic_transforms=sum(r['kind']=='tf' for r in rows),raw_compared_points=len(raw_errors),raw_max_abs_error=max(raw_errors,default=None),processed_compared_points=len(transform_errors),processed_max_4d_match_error=max(transform_errors,default=None),comparison='Each processed point matched to source points from its timestamp or preceding 0.51 s, transformed once by measured mount; accommodates 0.5 s persistence and voxel deduplication. This checks data transformation, not surveyed physical accuracy.'),
    metadata=dict(hardware_frame_counter_available=any(m.get('metadata',{}).get('hardware_frame_number_available',True) for m in metadata),messages=len(metadata),quality_values_compared=len(quality_errors),quality_max_abs_error=max(quality_errors,default=None)),
    occupancy=dict(resolution_m=maps[-1]['resolution'],width=maps[-1]['width'],height=maps[-1]['height'],max_occupied_cells=max(len(r['occupied']) for r in maps),final_known_cells=maps[-1]['known'],final_unknown_cells=maps[-1]['unknown']),
    input_stop_test=dict(stop_requested=stop,last_source_receipt_monotonic=last['monotonic'],last_source_stamp_ns=last['stamp_ns'],first_stale_monotonic=stale['monotonic'],first_all_unknown_monotonic=unknown['monotonic'],stale_after_last_source_receipt_s=stale['monotonic']-last['monotonic'],stale_after_last_source_stamp_s=stale['unix']-last['stamp_ns']/1e9,all_unknown_after_last_source_receipt_s=unknown['monotonic']-last['monotonic'],all_unknown_after_last_source_stamp_s=unknown['unix']-last['stamp_ns']/1e9,note='Actual real-input cessation; not a test of physical reflector removal. Receipt timings include observer dispatch delay.'),
    surveyed_reflector_validation=dict(status='BLOCKED: operator placement/position/removal confirmation not received',position_error_m=None,physical_axis_signs_verified=False,physical_removal_expiry_s=None),
)
db=sqlite3.connect('file:'+str(out/'stationary_bag/stationary_bag_0.db3')+'?mode=ro',uri=True)
topics={i:(name,typ) for i,name,typ in db.execute('SELECT id,name,type FROM topics')}
bag={}
for topic_id,(name,typ) in topics.items():
    count,first,last_time=db.execute('SELECT COUNT(*),MIN(timestamp),MAX(timestamp) FROM messages WHERE topic_id=?',(topic_id,)).fetchone()
    info=dict(type=typ,messages=count,first_bag_timestamp_ns=first,last_bag_timestamp_ns=last_time,receipt_interval_hz=(count-1)*1e9/(last_time-first) if count>1 and last_time>first else None)
    if name=='/radar/points' and count:
        stamps=[]
        for (data,) in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(topic_id,)):
            m=deserialize_message(data,get_message(typ))
            stamps.append(m.header.stamp.sec*1000000000+m.header.stamp.nanosec)
        delta=[(b-a)/1e6 for a,b in zip(stamps,stamps[1:])]
        info['source_header_interval_ms']=dict(p50=statistics.median(delta),p95=sorted(delta)[math.ceil(.95*len(delta))-1],max=max(delta))
    bag[name]=info
db.close()
summary['bag_topics']=bag
summary['unpublished_requested_topics']=['/tf'] if '/tf' not in bag else []
(out/'measured_results.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
