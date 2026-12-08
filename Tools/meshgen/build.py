"""모든 메시를 OBJ 로 내보낸다.  사용: python build.py <출력 폴더> [이름 필터]"""
import json
import os
import sys

import numpy as np

import car
import factory as f
import robot as rb
from geo import Asm, T, write_obj


def recenter(a):
    """바운딩 박스 바닥 중앙을 원점으로."""
    lo, hi = a.bounds()
    return a.xf(T(-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]))


ROBOT_SETS = {'SpotX': 'ABCD', 'SpotC': 'ABE', 'Grip': 'ACH', 'Seal': 'BE', 'Vision': 'AC', 'Laser': 'AB', 'Hem': 'BE'}
PIVOTS = [(0, 0, 0), (0, 0, 0), tuple(rb.J2), tuple(rb.J3), (rb.J3[0], 0, rb.FZ), (rb.WX, 0, rb.FZ), (rb.WX, 0, rb.FZ)]

ASSETS = {}
for tool, poses in ROBOT_SETS.items():
    for p in poses:
        ASSETS['SM_Robot_%s_%s' % (tool, p)] = lambda tool=tool, p=p: rb.robot(rb.POSES[p], tool)
for i, fn in enumerate(rb.PARTS):
    ASSETS['SM_RobotPart_J%d' % i] = lambda i=i, fn=fn: fn().xf(T(*(-np.array(PIVOTS[i]))))
for tool, fn in rb.TOOLS.items():
    ASSETS['SM_Tool_' + tool] = fn

for s in ('Floor', 'Framed', 'Roofed', 'Complete'):
    ASSETS['SM_Body_' + s] = lambda s=s: car.stage(s)
ASSETS.update({
    'SM_Body_SideLH': lambda: recenter(car.side_panel()),
    'SM_Body_SideRH': lambda: recenter(car.mirror_y(car.side_panel())),
    'SM_Body_CenterFloor': lambda: recenter(car.center_floor()),
    'SM_Body_RearFloor': lambda: recenter(car.rear_floor()),
    'SM_Body_FrontEnd': lambda: recenter(car.front_end()),
    'SM_Body_Roof': lambda: recenter(car.roof_panel()),
    'SM_Door_FrontLH': lambda: recenter(car.door(True)),
    'SM_Door_FrontRH': lambda: recenter(car.mirror_y(car.door(True))),
    'SM_Door_RearLH': lambda: recenter(car.door(False)),
    'SM_Door_RearRH': lambda: recenter(car.mirror_y(car.door(False))),
    'SM_Hood': lambda: recenter(car.hood()),
    'SM_Tailgate': lambda: recenter(car.tailgate()),
    'SM_FenderLH': lambda: recenter(car.fender()),
    'SM_FenderRH': lambda: recenter(car.mirror_y(car.fender())),
})

ASSETS.update({
    'SM_Riser_60': lambda: f.riser(60), 'SM_Riser_120': lambda: f.riser(120),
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
    'SM_AndonBoard': f.andon_board, 'SM_AGV': f.agv, 'SM_PartRack': f.part_rack, 'SM_PalletBox': f.pallet_box,
    'SM_EmsRail_600': f.ems_rail, 'SM_EmsCarrier': f.ems_carrier,
})

for _m in ('FloorGray', 'FloorGreen', 'FloorBlue', 'LineYellow', 'LineWhite', 'Concrete', 'WallPanel', 'Glass', 'EquipGray'):
    ASSETS['SM_Box_' + _m] = lambda _m=_m: f.unit_box('M_' + _m)

if __name__ == '__main__':
    out = sys.argv[1]
    flt = sys.argv[2] if len(sys.argv) > 2 else ''
    os.makedirs(out, exist_ok=True)
    info = {}
    for name, fn in ASSETS.items():
        if flt and flt not in name:
            continue
        a = fn()
        tris = write_obj(a, os.path.join(out, name + '.obj'))
        lo, hi = a.bounds()
        info[name] = {'tris': tris, 'min': [round(v, 1) for v in lo], 'max': [round(v, 1) for v in hi],
                      'mats': sorted({k for _, k in a.items})}
    json.dump(info, open(os.path.join(out, 'manifest.json'), 'w'), indent=1)
    print(len(info), 'meshes,', sum(v['tris'] for v in info.values()), 'tris')
