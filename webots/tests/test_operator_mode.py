"""Regression checks for survey gating and operator-owned delivery state."""
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'webots/controllers/pallet_robot'),str(ROOT/'ros2_ws/src/navigation')]
from delivery import Delivery
from operator_mode import OperatorMode
import pytest


def build_operator(path):
    def save(now):
        (path/'survey.json').write_text('{}',encoding='utf-8')
    runtime = SimpleNamespace(out=path, repo=ROOT, mission=Delivery(), save_map=save, blocked_since=None)
    runtime.calls = []
    runtime.send = lambda **fields: runtime.calls.append(fields)
    return OperatorMode(runtime)


def packet():
    return dict(autonomous=False, carried_order=None, output_pallets=[
        dict(id='ORDER_0001',station='P01',destination='D03',pickup=[999,999],dropoff=[999,999],
             status='ready')],gates=[dict(id='G03',open=False)])


def teach_stations(mode):
    mode.stations.update(P01=dict(type='Pickup',position_m=[1,2],yaw_rad=3.1),
                         D03=dict(type='Drop-off',position_m=[4,5],yaw_rad=0.),
                         D02=dict(type='Drop-off',position_m=[6,7],yaw_rad=0.))
    mode.announce_map(0.)


def test_dispatch_uses_detected_coordinates(tmp_path):
    mode = build_operator(tmp_path)
    with pytest.raises(ValueError, match='Create a map'):
        mode.handle(['A','to','A'],0.,packet())
    teach_stations(mode)
    mode.handle(['A','to','A'],1.,packet())
    assert mode.runtime.mission.job['pickup'] == [1,2]
    assert mode.runtime.mission.job['dropoff'] == [4,5]
    assert not mode.runtime.mission.explore_during_transport
    assert mode.runtime.mission.align_pickup_entry
    with pytest.raises(ValueError, match='Cancel'):
        mode.handle(['menu'],2.,packet())
    mode.handle(['cancel'],2.,packet())
    mode.handle(['menu'],3.,packet())
    assert not mode.enabled and mode.runtime.mission.explore_during_transport
    assert not mode.runtime.mission.align_pickup_entry


def test_assignment_waits_for_facility_confirmation(tmp_path):
    mode = build_operator(tmp_path)
    teach_stations(mode)
    state = packet()
    mode.handle(['P01','to','D02'],1.,state)
    request = mode.runtime.calls[-1]
    assert request['op'] == 'operator_assign'
    assert mode.runtime.mission.phase == 'Confirming assignment'
    assert mode.step(2.,(0,0,0),state,None,None,0,True,True).stop
    mode.command_result(dict(request_id=request['request_id'],ok=True))
    state['output_pallets'][0]['destination'] = 'D02'
    assert mode.step(2.5,(0,0,0),state,None,None,0,True,True).stop
    assert mode.runtime.mission.job['dropoff'] == [6,7]


def test_waiting_door_preserves_stopped_task_until_gate_opens(tmp_path):
    mode = build_operator(tmp_path)
    teach_stations(mode)
    state = packet()
    mode.handle(['A','to','A'],1.,state)
    mission = mode.runtime.mission
    mission.fail('No reachable route',2.)
    mode.handle(['wait-door','G03'],3.,state)
    assert mode.step(4.,(0,0,0),state,None,None,0,True,True).stop
    assert mission.phase == 'Stopped'
    state['gates'][0]['open'] = True
    mission.step = lambda *_: mission.phase
    assert mode.step(5.,(0,0,0),state,None,None,0,True,True) == 'Travel to pickup'
    assert mode.job_id == 'ORDER_0001'

def test_door_hint_waits_only_near_clicked_point_and_resumes_once(tmp_path):
    mode = build_operator(tmp_path)
    teach_stations(mode)
    state = packet()
    with pytest.raises(ValueError, match='Dispatch'):
        mode.handle(['door','10','12'],0.,state)
    mode.handle(['A','to','A'],1.,state)
    mission = mode.runtime.mission
    mission.step = lambda *_: 'drive'
    mode.handle(['door','10','12'],2.,state)
    assert mode.step(3.,(0,0,0),state,None,None,0,True,True) == 'drive'
    mission.fail('No reachable route',4.)
    assert mode.step(5.,(8,12,0),state,None,None,0,True,True).stop
    assert mode.step(14.9,(8,12,0),state,None,None,0,True,True).stop
    assert mode.step(15.,(8,12,0),state,None,None,0,True,True) == 'drive'
    assert mode.step(16.,(8,12,0),state,None,None,0,True,True) == 'drive'
    assert mission.phase == 'Travel to pickup'
    assert mode.job_id == 'ORDER_0001'


def test_parking_requires_start_heading_before_finishing(tmp_path):
    mission = build_operator(tmp_path).runtime.mission
    mission.phase_to('Park at bay',0.)
    mission.aligned = True
    camera = SimpleNamespace(getRecognitionObjects=lambda: [])
    state = dict(carried_order=None, output_pallets=[], parking=[-3.9,-3.,-1.5708])
    request = mission.step(1.,(-3.9,-3.,0.),state,None,camera,0.,True,True)
    assert request.v == 0. and request.w < 0.
    request = mission.step(1.5,(-3.80,-3.,0.),state,None,camera,0.,True,True)
    assert request.v == 0. and request.w < 0.
    assert mission.phase == 'Park at bay'
    assert mission.step(2.,tuple(state['parking']),state,None,camera,0.,False,True).stop
    assert mission.phase == 'Park at bay'
    assert mission.step(3.,tuple(state['parking']),state,None,camera,0.,True,True).stop
    assert mission.phase == 'Dispatch'
