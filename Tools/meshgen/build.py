"""모든 메시를 OBJ 로 내보낸다.  사용: python build.py <출력 폴더> [이름 필터]"""
import json
import os
import sys

import numpy as np

import car
import factory as f
import robot as rb
from geo import Asm, tag, write_obj

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'anim'))
import kin  # noqa: E402


def grip_frame(part, mirror=False):
    """차체 좌표에서 본 그리퍼 TCP 좌표계. X 가 부품 면 안쪽, Z 가 그리퍼 긴 변."""
    p, n, a, tool = car.GRIP[part]
    p, n, a = np.array(p, float), np.array(n, float), np.array(a, float)
    if mirror:
        p = p * [1, -1, 1]
    x = -n
    return kin.frame(np.c_[x, np.cross(a, x), a], p), tool


def held(part, mirror=False):
    """로봇이 든 부품. 영점 자세 로봇의 TCP 에 붙여서 링크 6 으로 내보낸다."""
    G, tool = grip_frame(part, mirror)
    T0 = kin.fk((0,) * 6, rb.TCP[tool])[2]
    return tag(car.build(part).xf(T0 @ np.linalg.inv(G)), 6)


SYMMETRIC = ('FrontModule', 'CenterFloor', 'RearFloor', 'SeatCross', 'Underbody', 'RoofBowsF', 'RoofBowsR',
             'PackageTray', 'Roof', 'Hood', 'TrunkLid')

ASSETS = {}
for tool in rb.TOOLS:
    ASSETS['SM_RobotA_' + tool] = lambda tool=tool: rb.robot_anim(tool)
for name in list(car.PARTS) + list(car.ASSY):
    ASSETS['SM_G80_' + name] = lambda name=name: car.build(name)
for name in car.GRIP:
    ASSETS['SM_Held_' + name] = lambda name=name: held(name)
    if name in SYMMETRIC:
        ASSETS['SM_Held_%sM' % name] = lambda name=name: held(name, True)

ASSETS.update({
    'SM_Riser_60': lambda: f.riser(60), 'SM_Riser_120': lambda: f.riser(120),
    'SM_Riser_180': lambda: f.riser(180), 'SM_Riser_240': lambda: f.riser(240),
    'SM_Controller': f.controller, 'SM_WeldTimer': f.weld_timer, 'SM_TipDresser': f.tip_dresser,
    'SM_HmiStand': f.hmi_stand, 'SM_SignalTower': f.signal_tower,
    'SM_Fence_200': lambda: f.fence_panel(200), 'SM_Fence_100': lambda: f.fence_panel(100),
    'SM_FencePost': f.fence_post, 'SM_FenceGate': lambda: f.fence_gate(100),
    'SM_SkidConveyor_600': lambda: f.skid_conveyor(600), 'SM_Skid': f.skid,
    'SM_JigStation': f.jig_station, 'SM_JigSmall': lambda: f.jig_station(300, 180),
    'SM_FramingGate': f.framing_gate, 'SM_Lifter': f.lifter,
    'SM_Platform_600': f.platform, 'SM_Stairs_450': f.stairs,
    'SM_Column_1400': f.column, 'SM_Truss_2400': f.truss, 'SM_Purlin_2400': f.purlin,
    'SM_WallPanel_2400': f.wall_panel, 'SM_RoofPanel_2400': f.roof_panel, 'SM_DockDoor': f.dock_door,
    'SM_HighbayLight': f.highbay_light, 'SM_LinearLight': f.linear_light,
    'SM_CableTray_600': f.cable_tray, 'SM_Duct_600': f.duct, 'SM_FumeHood': f.fume_hood,
    'SM_AndonBoard': f.andon_board, 'SM_AGV': f.agv, 'SM_PartRack': f.part_rack, 'SM_PartRackEmpty': lambda: f.part_rack(0),
    'SM_PalletBox': f.pallet_box,
    'SM_EmsRail_600': f.ems_rail, 'SM_EmsCarrier': f.ems_carrier, 'SM_Sign': f.sign_board, 'SM_AndonFace': f.andon_face,
})
for rx, ly in f.LIFT_SIZES:
    ASSETS['SM_LiftFrame_%dx%d' % (rx, ly)] = lambda rx=rx, ly=ly: f.lift_frame(rx, ly)

for _m in ('FloorGray', 'FloorGreen', 'FloorBlue', 'LineYellow', 'LineWhite', 'Concrete', 'WallPanel', 'Glass', 'EquipGray',
           'SafetyYellow'):
    ASSETS['SM_Box_' + _m] = lambda _m=_m: f.unit_box('M_' + _m)

if __name__ == '__main__':
    out = sys.argv[1]
    flt = sys.argv[2].split(',') if len(sys.argv) > 2 else ['']
    os.makedirs(out, exist_ok=True)
    mf = os.path.join(out, 'manifest.json')
    info = json.load(open(mf)) if os.path.exists(mf) else {}
    for name, fn in ASSETS.items():
        if not any(k in name for k in flt):
            continue
        a = fn()
        tris = write_obj(a, os.path.join(out, name + '.obj'))
        lo, hi = a.bounds()
        info[name] = {'tris': tris, 'min': [round(v, 1) for v in lo], 'max': [round(v, 1) for v in hi],
                      'mats': sorted({k for _, k in a.items})}
    json.dump(info, open(mf, 'w'), indent=1)
    print(len(info), 'meshes,', sum(v['tris'] for v in info.values()), 'tris')
