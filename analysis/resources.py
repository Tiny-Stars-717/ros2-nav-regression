"""Use recorder reception times and /clock to recover actual 5-second RTFs."""
from pathlib import Path
import json
import pandas as pd
from rclpy.serialization import deserialize_message
import rosbag2_py as rb
from rosgraph_msgs.msg import Clock

samples=[]
for f in sorted(Path('runs/formal').glob('*/*/result.json')):
    rec=json.loads(f.read_text())
    if not rec['valid']:continue
    r=rb.SequentialReader()
    r.open(rb.StorageOptions(uri=str(f.parent/'bag'),storage_id='mcap'),rb.ConverterOptions('',''))
    r.set_filter(rb.StorageFilter(topics=['/clock']))
    start=None
    while r.has_next():
        _,data,t=r.read_next()
        if start is None or t-start>=5_000_000_000:
            stamp=deserialize_message(data,Clock).clock
            sim=stamp.sec+stamp.nanosec/1e9
            if start is not None:
                samples.append(dict(trace_id=rec['trace_id'],unix=t/1e9,span=(t-start)/1e9,rtf=(sim-first)*1e9/(t-start)))
            start,first=t,sim
    del r
resource=pd.read_csv('reports/resource_samples.csv').sort_values('unix')
pd.merge_asof(pd.DataFrame(samples).sort_values('unix'),resource,on='unix',direction='nearest',tolerance=3.).to_csv('reports/rtf.csv',index=False)
