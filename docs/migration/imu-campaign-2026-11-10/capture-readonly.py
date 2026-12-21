import json, math, statistics, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from salus_imu_observation.bmi088_node import Bmi088Node

rclpy.init()
observer = Bmi088Node(parameter_overrides=[
    Parameter('port', value='/dev/salus_imu_candidate'),
    Parameter('device_id', value='SALUS-V3-001'),
    Parameter('calibration_path', value='/campaign/calibration.json')])
collector = Node('imu_campaign_readonly_capture')
executor = SingleThreadedExecutor()
executor.add_node(observer); executor.add_node(collector)
out = Path('/out/repeat-60s'); out.mkdir(exist_ok=True)
rows = {}; statuses = []
raw = (out/'simultaneous.jsonl').open('w')

def on_imu(topic, kind, m):
    v = m.angular_velocity if kind == 'gyro' else m.linear_acceleration
    row = {'topic': topic, 'kind': kind, 'received_monotonic': time.monotonic(),
           'received_ros_s': collector.get_clock().now().nanoseconds/1e9,
           'stamp': m.header.stamp.sec + m.header.stamp.nanosec/1e9,
           'frame': m.header.frame_id, 'v': [float(v.x),float(v.y),float(v.z)]}
    rows.setdefault(topic, []).append(row)
    raw.write(json.dumps(row)+'\n')
subs=[]
for topic, kind in [('/hardware/imu_primary/data','gyro'),('/salus/imu/data','gyro'),
                    ('/hardware/imu_bmi088/data','gyro'),('/hardware/imu_bmi088/data_raw','gyro'),
                    ('/hardware/imu_bmi088/accel','accel'),('/hardware/imu_bmi088/accel_raw','accel')]:
    subs.append(collector.create_subscription(Imu, topic, lambda m,t=topic,k=kind:on_imu(t,k,m), qos_profile_sensor_data))
def on_status(m):
    status=json.loads(m.data); statuses.append(status)
    raw.write(json.dumps({'kind':'status','received_monotonic':time.monotonic(),'data':status})+'\n')
subs.append(collector.create_subscription(String,'/hardware/imu_bmi088/status',on_status,10))
start=time.monotonic()
try:
    while time.monotonic()-start < 60:
        executor.spin_once(timeout_sec=.05)
finally:
    raw.close()
    report={'duration_s':time.monotonic()-start,'mount_rotation_known':False,'stationarity_confirmed':True,'topics':{},'last_status':statuses[-1] if statuses else None,'status_reasons':sorted(set(s.get('reason','') for s in statuses))}
    for topic, samples in rows.items():
        d={'count':len(samples),'frames':sorted(set(r['frame'] for r in samples))}
        if len(samples)>1:
            d.update(received_hz=(len(samples)-1)/(samples[-1]['received_monotonic']-samples[0]['received_monotonic']),
                     mean=[statistics.mean(r['v'][i] for r in samples) for i in range(3)],
                     std=[statistics.pstdev(r['v'][i] for r in samples) for i in range(3)],
                     mean_norm=statistics.mean(math.sqrt(sum(v*v for v in r['v'])) for r in samples),
                     stamp_regressions=sum(b['stamp']<a['stamp'] for a,b in zip(samples,samples[1:])),
                     max_receive_gap_s=max(b['received_monotonic']-a['received_monotonic'] for a,b in zip(samples,samples[1:])))
        report['topics'][topic]=d
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)
    executor.remove_node(observer);executor.remove_node(collector)
    observer.destroy_node();collector.destroy_node();executor.shutdown();rclpy.shutdown()
