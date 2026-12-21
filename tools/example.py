"""Repeatable replacement for the two manual RViz clicks, official TB3 map."""
import signal,subprocess as sp,json,os,time
from pathlib import Path
import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time

from exclusive import simulator_lease
@simulator_lease()
def main():
    d=Path('runs/example')
    d.mkdir(parents=True,exist_ok=True)
    proc=sp.Popen(['ros2','launch','nav2_bringup','tb3_simulation_launch.py','use_rviz:=False','headless:=True','use_composition:=False'],stdout=open(d/'launch.log','w'),stderr=sp.STDOUT,process_group=0)
    rclpy.init()
    n=rclpy.create_node('tb3_check')
    client=ActionClient(n,NavigateToPose,'navigate_to_pose')
    loc=n.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
    buf=Buffer();listener=TransformListener(buf,n)
    mgr=n.create_client(GetState,'/amcl/get_state')
    def get(f,t):
        rclpy.spin_until_future_complete(n,f,timeout_sec=t)
        if not f.done():raise TimeoutError()
        return f.result()
    try:
        assert mgr.wait_for_service(timeout_sec=30)
        init=PoseWithCovarianceStamped()
        init.header.frame_id='map'
        init.pose.pose.position.x=-2.;init.pose.pose.position.y=-.5
        init.pose.pose.orientation.w=1.
        end=time.monotonic()+45
        while time.monotonic()<end:
            if get(mgr.call_async(GetState.Request()),4).current_state.id==3:
                loc.publish(init)
                for _ in range(50):rclpy.spin_once(n,timeout_sec=.05)
                if buf.can_transform('map','base_link',Time()):break
            time.sleep(.15)
        assert buf.can_transform('map','base_link',Time())
        assert client.wait_for_server(timeout_sec=20)
        time.sleep(1.5)
        result=[]
        for x in [-1.32,1.55]:
            goal=NavigateToPose.Goal()
            goal.pose.header.frame_id='map'
            goal.pose.pose.position.x=x;goal.pose.pose.position.y=-.5;goal.pose.pose.orientation.w=1.
            h=get(client.send_goal_async(goal),5)
            assert h.accepted
            final=get(h.get_result_async(),90)
            result.append(dict(x=x,y=-.5,status=final.status,code=final.result.error_code))
            print(result[-1],flush=True)
            (d/'goals.json').write_text(json.dumps(result,indent=2))
            assert final.status==4
    finally:
        n.destroy_node();rclpy.shutdown()
        proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=8)
        except sp.TimeoutExpired:pass
        try:os.killpg(proc.pid,signal.SIGKILL)
        except ProcessLookupError:pass
if __name__=='__main__':main()
