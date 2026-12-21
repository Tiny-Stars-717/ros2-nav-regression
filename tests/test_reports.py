"""Offline release acceptance. No ROS services or network needed."""
import math
from pathlib import Path
import numpy as np
import pandas as pd
import pytest
from tools.reference import astar

def path_and_yaw(times,x,y,yaw):
    if len(times)==0:raise ValueError('empty trajectory')
    idx=np.flatnonzero(np.r_[True,np.diff(times)>0])
    return np.hypot(np.diff(np.asarray(x)[idx]),np.diff(np.asarray(y)[idx])).sum(),math.remainder(yaw[-1]-yaw[0],math.tau)

def test_path_cases():
    with pytest.raises(ValueError):path_and_yaw([],[],[],[])
    assert path_and_yaw([0,1],[0,3],[0,4],[0,0])==(5,0)
    length,angle=path_and_yaw([0,1,1,2],[0,3,42,3],[0,0,42,4],[math.pi-.02,0,0,-math.pi+.02])
    assert length==7 and angle==pytest.approx(.04)

def test_manifest():
    d=pd.read_csv('reports/episodes.csv')
    assert len(d)==20 and d.valid.all() and d.run_id.is_unique
    assert d.groupby(['seed','scenario']).variant.nunique().eq(2).sum()==10
    assert d.commit.nunique()==1 and d.manifest_hash.nunique()==1
    assert d.injection_ok.all() and d[d.scenario=='S4'].scan_bag.eq(0).all()
    assert d[d.scenario=='S1'].drops.eq(0).all()
    assert d[d.scenario=='S4'].raw_bag.ge(4).all()
    assert d[d.scenario=='S1'].sim_s.gt(4).all()
    tr=pd.read_csv('reports/traces.csv')
    for r in d.itertuples():
        seg=tr[tr.trace_id==r.trace_id]
        assert seg.stamp.is_monotonic_increasing
        t=np.r_[np.arange(r.start,r.end,.1),r.end]
        xyz=[np.interp(t,seg.stamp,seg[k]) for k in ['x','y','yaw']]
        assert abs(path_and_yaw(t,*xyz)[0]-r.path_m)<1e-5
        assert abs(math.dist([xyz[0][-1],xyz[1][-1]],[r.gx,r.gy])-r.goal_error_m)<1e-5
        assert abs(astar(Path('reports/aisle.pgm'),r.x,r.y,r.gx,r.gy)-r.reference_m)<1e-6
        assert (r.status=='success')==(r.action_result=='SUCCEEDED' and not r.contact and not r.timeout and r.goal_error_m<=.25 and r.yaw_error_deg<=15)

def test_camera_contact():
    d=pd.read_csv('reports/contact_checks.csv')
    assert len(d)==6 and d.initial_error_m.lt(.01).all()
    assert d.loc[d.case.str.startswith('impact'),'first_body'].str.contains('camera_link').sum()==3
    assert d.loc[d.case.str.startswith('safe'),'contacts'].eq(0).sum()==3

def test_fifo():
    df=pd.read_csv('reports/fifo_events.csv')
    assert list(df[df.state=='SENDING'].id)==list('ABC')
    a,b,c=df[df.state=='FINISHED'].itertuples()
    assert [a.result,b.result,c.result]==['SUCCEEDED','CANCELED','SUCCEEDED']
    assert b.reason=='OPERATOR'
    assert b.seq<df[(df.id=='C')&(df.state=='SENDING')].seq.item()

def test_shared_metrics():
    # Identical coordinates and duplicate timestamp to Metrics.PathAndAngle.
    p,y=path_and_yaw([.1,.2,.2,.3],[0,3,10,3],[0,0,10,4],[0,0,0,0])
    assert p==pytest.approx(7.,abs=1e-9) and y==0.
