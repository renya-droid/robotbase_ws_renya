import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
import json
import pytest
from sensor_msgs.msg import Imu
from std_msgs.msg import String
spec=importlib.util.spec_from_file_location('imu_viewer',Path(__file__).resolve().parents[1]/'tools/imu_viewer.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

class Label:
    def setText(self,t):self.text=t
class Trace:
    def __init__(self):self.values=[]
    def add(self,*v):self.values.append(v)

def observer():
    return NS(window=NS(raw_text=Label(),raw_plot=Trace(),vertical_plot=Trace(),filtered_plot=Trace(),log=NS(appendPlainText=lambda _:None)),
              raw_received=None,state_received=None,last_plot=0.,use_orientation=True,axis='z',sign=1.,baseline=9.8)

def test_raw_axes_and_vertical_residual():
    o=observer();msg=Imu();msg.orientation.w=1.;msg.linear_acceleration.z=10.
    m.Observer.on_raw(o,msg)
    assert o.window.raw_plot.values[-1][1]==(0.,0.,10.)
    assert o.window.vertical_plot.values[-1][1][0]==pytest.approx(.2)

@pytest.mark.parametrize('bad', ['accel','orientation'])
def test_invalid_measurement_does_not_plot_residual(bad):
    o=observer();msg=Imu();msg.orientation.w=1.;msg.linear_acceleration.z=10.
    if bad=='accel':msg.linear_acceleration_covariance[0]=-1.
    else:msg.orientation_covariance[0]=-1.
    m.Observer.on_raw(o,msg)
    assert o.window.vertical_plot.values[-1][1][0] is None

def test_no_calibration_no_residual():
    o=observer();o.baseline=None;msg=Imu();msg.orientation.w=1.
    m.Observer.on_raw(o,msg)
    assert o.window.vertical_plot.values[-1][1][0] is None

def test_monitor_reset_clears_baseline():
    o=observer()
    m.Observer.on_state(o,String(data=json.dumps(dict(state='CALIBRATING',calibrated=False,baseline_mps2=9.8))))
    assert o.baseline is None
    assert o.state_received is not None

def test_bad_json_ignored():
    o=observer();m.Observer.on_state(o,String(data='broken'))
    assert o.state_received is None
