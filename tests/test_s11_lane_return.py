"""S11 lane-return test: pure parts (world file, geometry, trace analysis, pass rule). No Gazebo."""
import importlib.util
import math
import os
import xml.etree.ElementTree as ET

_P = os.path.join(os.path.dirname(__file__), '..', 'tools', 'validation', 'robust', 's11_lane_return.py')
_spec = importlib.util.spec_from_file_location('s11_lane_return', _P)
s11 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(s11)


def test_world_has_cones_and_lanes(tmp_path):
    path = s11.build_world(str(tmp_path))
    world = ET.parse(path).getroot().find('world')
    cones = {m.get('name'): [float(v) for v in m.findtext('pose').split()] for m in world.findall('model') if m.get('name').startswith('cone_')}
    assert len(cones) == 4
    assert abs(cones['cone_1'][0] - (s11.START_X + 4.0)) < 1e-9 and abs(cones['cone_1'][1] - s11.lane_y(0)) < 1e-9
    assert abs(cones['cone_2'][1] - (s11.lane_y(1) + 0.3)) < 1e-9
    assert abs(cones['cone_3'][1] - (s11.lane_y(2) + 0.3)) < 1e-9 and abs(cones['cone_4'][1] - (s11.lane_y(2) - 0.3)) < 1e-9
    assert abs(cones['cone_4'][0] - cones['cone_3'][0] - 3.0) < 1e-9
    assert world.find("model[@name='lane_course']") is not None


def test_minimum_excursion_geometry():
    assert abs(s11.excursion_min([(4.0, 0.0)], 0.0) - (0.733 - (0.835 - 0.15))) < 1e-9     # centre cone: free span 0.685 < 0.733
    assert s11.excursion_min([(4.0, 0.3)], 0.07) == 0.0                                        # 0.3 left: right span 0.985


def test_analyse_and_judge():
    tr = [dict(t=0.1 * i, x=s11.START_X + 0.1 * i * 3, y=0.0 if i < 20 else 0.0, yaw=0.0, clr=1.0, who=None) for i in range(200)]
    tr[10]['y'] = 0.5
    r = s11.analyse(tr, 0.0, [(4.0, 0.0)], s11.START_X + 10.5)
    assert abs(r['max_lat'] - 0.5) < 1e-9
    assert abs(r['lat_after_4m']) < 1e-9 and abs(r['lat_after_2m']) < 1e-9
    assert r['lane_excursion'] <= 0.0 + 0.5 + 0.3665 - s11.LANE_IN + 1e-9
    r['lane_excursion'] = 0.0
    assert s11.judge(r, True)
    assert not s11.judge(r, False)
    r['min_clearance'] = 0.0
    assert not s11.judge(r, True)
