"""Snapshot hardware bounds, confirmed contact evidence and the demonstration."""
from pathlib import Path
import pandas as pd
import xml.etree.ElementTree as ET
import shutil
p=Path('reports')
for src,name in [('runs/formal/aisle.pgm','aisle.pgm'),('runs/formal/aisle.yaml','aisle.yaml'),('runs/slam0/slam.yaml','slam.yaml'),('runs/slam0/slam.pgm','slam.pgm'),('runs/fifo/trace.csv','fifo.csv'),('runs/fifo/duplicate.txt','duplicate.txt')]:
    shutil.copy(src,p/name)
pd.read_json('runs/fifo/events.jsonl',lines=True).to_csv(p/'fifo_events.csv',index=False)
d=pd.read_csv('.runtime/budget.csv',names='unix mem_available_mib swap_used_mib disk_free_gib vram_free_mib gpu_pct cpu_pct'.split())
d.to_csv(p/'resource_samples.csv',index=False)
pkgs=['nav2_bringup','nav2_minimal_tb3_sim','ros_gz_bridge','slam_toolbox','rclcpp','rclpy','rviz2','rosbag2','gz_sim_vendor','nav2_amcl','nav2_controller']
with open(p/'versions.txt','w') as f:
    for pkg in pkgs:
        print(pkg,ET.parse('/opt/ros/jazzy/share/'+pkg+'/package.xml').findtext('version'),file=f)
