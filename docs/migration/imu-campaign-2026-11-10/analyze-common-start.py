import bisect
import json
import math
import sqlite3
import statistics
import sys
from pathlib import Path

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

def samples(db, topic):
    rows = []
    sql = 'select data from messages join topics on messages.topic_id=topics.id where topics.name=? order by timestamp'
    for (data,) in db.execute(sql, (topic,)):
        msg = deserialize_message(data, Odometry)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        rows.append((stamp, p.x, p.y, yaw))
    assert rows and all(a[0] < b[0] for a, b in zip(rows, rows[1:])), topic
    return rows

def summary(values):
    v = sorted(values)
    return {'median': statistics.median(v), 'p95': v[math.ceil(.95*len(v))-1], 'max': v[-1]}

def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))

root=Path(sys.argv[1])
with sqlite3.connect((root/'output/output_0.db3').as_uri()+'?mode=ro',uri=True) as db:
    assert db.execute('pragma quick_check').fetchone() == ('ok',)
    pix = samples(db,'/replay/pixhawk')
    pcb = samples(db,'/replay/pcb')
with sqlite3.connect((root/'input/input_0.db3').as_uri()+'?mode=ro',uri=True) as db:
    wheel = samples(db,'/wheel/odometry')[0]
times = [row[0] for row in pcb]
pairs = []
for t,x,y,yaw in pix:
    index = bisect.bisect_left(times,t)
    if index<len(pcb) and times[index]==t:
        _,px,py,pa = pcb[index]
    elif 0<index<len(pcb) and times[index]-times[index-1]<=150_000_000:
        left,right = pcb[index-1],pcb[index]
        f=(t-left[0])/(right[0]-left[0])
        px,py = (left[i]+f*(right[i]-left[i]) for i in (1,2))
        pa = left[3]+f*wrap(right[3]-left[3])
    else:
        continue
    pairs.append(((t-wheel[0])/1e9, math.hypot(x-px,y-py),abs(math.degrees(wrap(yaw-pa)))))
def metrics(rows):
    return dict(pairs=len(rows),position_m=summary(r[1] for r in rows),yaw_deg=summary(r[2] for r in rows))
print(json.dumps(dict(wheel_first=wheel,pixhawk_first=pix[0],pcb_first=pcb[0],
                      pixhawk_count=len(pix),pcb_count=len(pcb),all_pairs=metrics(pairs),
                      first_3s=metrics([r for r in pairs if r[0]<3]),
                      after_3s=metrics([r for r in pairs if r[0]>=3])),indent=2,allow_nan=False))
