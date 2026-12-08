"""제네시스 G80(RG3) 차체(BIW) 부품. 전장 4,995 / 전폭 1,925 / 전고 1,465 / 축거 3,010 mm 기준.
원점은 사이드실 밑면 높이의 차체 중앙, 전방이 +X. 모든 부품은 차체 좌표 그대로 만든다."""
import math

import numpy as np
import trimesh
from shapely.geometry import Polygon

from geo import Asm, R, T, X, Y, Z, box, cyl, extrude, hull, lathe, mv, rot, sqtube

BODY, ALU, DARK = 'M_BodySteel', 'M_BodyAlu', 'M_BodySteelDark'   # 아연도금 강판 / 알루미늄 / 핫스탬핑강
FA, RA = 164.0, -137.0         # 앞·뒤 차축 x (축거 301)
WZ, WR = 22.0, 40.0            # 휠 중심 높이, 휠아치 반지름
BELT = 90.0                    # 벨트라인 높이
X_DASH, X_KICK, X_REAR = 118.0, -95.0, -238.0


def arc(cx, cz, r, a0, a1, n=10):
    return [(cx + r * math.cos(math.radians(a)), cz + r * math.sin(math.radians(a)))
            for a in np.linspace(a0, a1, n)]


def rounded(pts, r=5, n=4):
    """다각형 모서리를 둥글게."""
    out, m = [], len(pts)
    for i in range(m):
        p0, p1, p2 = np.array(pts[i - 1]), np.array(pts[i]), np.array(pts[(i + 1) % m])
        d0, d1 = p0 - p1, p2 - p1
        l0, l1 = np.linalg.norm(d0), np.linalg.norm(d1)
        k = min(r, l0 / 2.2, l1 / 2.2)
        a, b = p1 + d0 / l0 * k, p1 + d1 / l1 * k
        for t in np.linspace(0, 1, n):
            out.append(tuple((1 - t) ** 2 * a + 2 * t * (1 - t) * p1 + t * t * b))
    return out


def shrink(pts, d):
    """다각형을 안쪽으로 d 만큼 줄인다 (음수면 키운다)."""
    p = Polygon(pts).buffer(-d, join_style=1, resolution=3)
    return list(p.exterior.coords)[:-1]


# ---------------------------------------------------------------- 외판 곡면

def plan_w(x):
    """평면에서 본 차체 반폭."""
    x = np.asarray(x, dtype=float)
    f = np.clip((x - 60) / 180, 0, None)
    r = np.clip((-60 - x) / 180, 0, None)
    return 96.0 - 12.0 * f ** 2 - 10.0 * r ** 2


def hood_z(x):
    """후드와 펜더가 만나는 선의 높이."""
    t = np.clip((np.asarray(x, dtype=float) - 110) / 128, 0, 1)
    return 74.0 + 19.0 * (1 - t ** 1.6)


def side_y(x, z):
    """차체 옆면의 y (LH). 벨트 아래는 살짝 부풀고 위로는 안쪽으로 기운다."""
    x, z = np.asarray(x, dtype=float), np.asarray(z, dtype=float)
    y = plan_w(x) - 2.5 * ((np.minimum(z, BELT) - 55) / 55) ** 2
    y = y - 3.0 * np.clip(1 - z / 16, 0, 1) ** 2                      # 실 아래 말림
    y = y - 31.0 * np.clip((z - BELT) / (131 - BELT), 0, None) ** 1.35  # 텀블홈
    sh = np.clip((z - (hood_z(x) - 9)) / 9, 0, 1) * (x > 108)           # 펜더 어깨
    return y - 7.0 * sh ** 2


ROOF_TOP = [(44, 129.5), (-10, 132.0), (-84, 128.8)]


def roof_z(x, y):
    xs, zs = zip(*ROOF_TOP[::-1])
    zc = np.interp(x, xs, zs) + 2.6 - 0.00042 * (np.asarray(x) + 15) ** 2 * 0.3
    return zc - 4.6 * (np.abs(y) / 64.0) ** 2.2


def drape_y(pts, t, holes=None, off=0.0, edge=9.0):
    """XZ 평면 윤곽을 옆면 곡면에 붙인 판 (LH). off 는 곡면에서 안쪽으로 물리는 거리."""
    m = extrude(pts, t, holes, axis='y')
    v, f = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, edge, max_iter=12)
    v = v.copy()
    v[:, 1] = side_y(v[:, 0], v[:, 2]) - off - t + v[:, 1]
    return trimesh.Trimesh(v, f, process=True)


def drape_z(pts, t, fn, holes=None, edge=9.0):
    """XY 평면 윤곽을 높이 함수 fn(x, y) 에 붙인 판."""
    m = extrude(pts, t, holes)
    v, f = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, edge, max_iter=12)
    v = v.copy()
    v[:, 2] = fn(v[:, 0], v[:, 1]) - t + v[:, 2]
    return trimesh.Trimesh(v, f, process=True)


def mirror_y(a):
    out = Asm()
    M = np.diag([1.0, -1.0, 1.0, 1.0])
    for m, k in a.items:
        m = m.copy()
        m.apply_transform(M)
        m.fix_normals()
        out.add(m, k)
    return out


# ---------------------------------------------------------------- 사이드

SIDE_OUT = ([(124, 0), (124, 84), (110, 91.5)] + ROOF_TOP + [(-150, 113), (-190, 101), (-238, 96.5), (-241, 91), (-241, 34), (-228, 24)]
            + arc(RA, WZ, WR, 183, -25, 16) + [(-103, 0)])
FD_OPEN = [(117, 19), (117, 85), (99, 93.5), (44, 121.5), (9, 123), (9, 19)]
RD_OPEN = [(-5, 19), (-5, 123), (-66, 121.5), (-103, 107), (-108, 90), (-104, 66), (-93, 46), (-90, 19)]
QTR_WIN = [(-114, 96), (-112, 109), (-142, 106), (-158, 96.5)]
FD_WIN = [(94, 95), (46, 119), (14, 120), (14, 95)]
RD_WIN = [(-10, 95), (-10, 120), (-64, 118.5), (-97, 106), (-101, 95)]


def side_outer():
    """사이드 아우터 (LH): 도어 개구 2개와 쿼터 글라스 개구가 있는 한 장 외판."""
    a = Asm()
    holes = [rounded(FD_OPEN, 6), rounded(RD_OPEN, 6), rounded(QTR_WIN, 3)]
    a.add(drape_y(rounded(SIDE_OUT, 3, 3), 1.2, holes, edge=11), BODY)
    return a


def side_inner():
    """사이드 이너 (LH): A·B·C 필러 보강, 루프 레일, 실 아우터 보강. 핫스탬핑 부품."""
    a = Asm()
    out = shrink(rounded(SIDE_OUT, 3, 3), 1.5)
    holes = [shrink(rounded(FD_OPEN, 6), -3.0), shrink(rounded(RD_OPEN, 6), -3.0), shrink(rounded(QTR_WIN, 3), -2.0)]
    lite = [[(x + 7 * math.cos(t), 62 + 9 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 14, endpoint=False)]
            for x in (-196, -216)]
    a.add(drape_y(out, 1.0, holes + lite, off=4.5, edge=14), DARK)
    # 필러 단면을 채우는 보강재
    a.add(drape_y([(-3.5, 17), (-3.5, 123), (7.5, 123), (7.5, 17)], 6.0, off=1.3, edge=14), DARK)          # B 필러
    a.add(drape_y([(118.5, 17), (118.5, 85), (123, 85), (123, 17)], 7.0, off=1.3, edge=14), DARK)          # 힌지 필러
    a.add(drape_y([(-102, 1), (123, 1), (123, 17.5), (-100, 17.5)], 6.0, off=1.3, edge=18), DARK)          # 실
    a.add(drape_y([(42, 124.2), (-84, 123.6), (-84, 127.6), (-10, 130.8), (42, 128.3)], 5.0, off=1.3, edge=14), DARK)   # 루프 레일
    # 리어 휠하우스 아우터
    wh = lathe([(WR - 2, 0), (WR + 1, 0), (WR + 1, 22), (WR - 2, 22), (WR - 2, 0)], 28, 'y')
    wh.apply_translation([RA, 62, WZ])
    a.add(wh.slice_plane([0, 0, WZ + 2], [0, 0, 1]), BODY)
    return a


def fender():
    """프런트 펜더 (LH)."""
    top = [(x, float(hood_z(x)) + 0.5) for x in np.linspace(110, 238, 9)]
    outl = [(122.5, 19.5), (122.5, 86.5)] + top + [(241, 70), (242, 47), (236, 34)] + arc(FA, WZ, WR, 14, 164, 16)
    a = Asm()
    a.add(drape_y(rounded(outl, 2, 2), 1.0, edge=8), BODY)
    return a


def door(front=True):
    """도어 (LH): 알루미늄 아우터와 이너, 창틀, 임팩트 빔."""
    o = shrink(rounded(FD_OPEN if front else RD_OPEN, 6), 0.6)
    w = rounded(FD_WIN if front else RD_WIN, 4)
    a = Asm()
    a.add(drape_y(o, 1.0, [w]), ALU)
    inner = shrink(o, 3.0)
    x0, x1 = min(p[0] for p in inner), max(p[0] for p in inner)
    cut = [w] + [[(cx + rx * math.cos(t), 56 + 15 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
                 for cx, rx in ((x0 + (x1 - x0) * 0.3, 15), (x0 + (x1 - x0) * 0.68, 17))]
    a.add(drape_y(inner, 0.8, cut, off=7.5, edge=12), ALU)
    belt = min(p[1] for p in w)
    a.add(drape_y([(x0 + 2, belt - 6), (x1 - 2, belt - 6), (x1 - 2, belt - 2), (x0 + 2, belt - 2)], 5.5, off=2.0, edge=14), ALU)   # 벨트 보강
    beam = [(x0 + 6, 40), (x1 - 4, 58), (x1 - 4, 62), (x0 + 6, 44)]
    a.add(drape_y(beam, 2.5, off=3.0, edge=14), DARK)                                                       # 임팩트 빔
    for z in (34, 74):                                                                                       # 힌지
        a.add(box(5, 4, 9, 0.8, at=(x1 + 1.0, float(side_y(x1, z)) - 6, z)), DARK)
    return a


# ---------------------------------------------------------------- 언더보디

def front_module():
    """프런트 엔드 모듈: 대시, 카울, 프런트 사이드 멤버, 쇼크 타워(알루미늄 주조), 에이프런, 프런트 엔드 캐리어."""
    a = Asm()
    dash = extrude([(-86, 8), (-86, 88), (86, 88), (86, 8), (24, 8), (16, 34), (-16, 34), (-24, 8)], 2.5, axis='x')
    a.add(mv(dash, X_DASH, 0, 0), BODY)
    a.add(box(18, 176, 7, 2.5, at=(X_DASH - 2, 0, 90)), BODY)                    # 카울
    a.add(box(10, 150, 5, 1.5, at=(X_DASH + 8, 0, 60)), DARK)                    # 대시 크로스 멤버
    for s in (-1, 1):
        rail = extrude([(X_DASH - 30, 8), (X_DASH + 6, 8), (X_DASH + 26, 30), (236, 30), (236, 43), (X_DASH + 20, 43), (X_DASH - 4, 20), (X_DASH - 30, 20)], 9, axis='y')
        a.add(mv(rail, 0, s * 42 - 4.5, 0), DARK)                                 # 프런트 사이드 멤버
        a.add(box(14, 12, 12, 1.5, at=(243, s * 42, 36.5)), ALU)                  # 크래시 박스
        tower = hull(cyl(15, 5, 20, at=(FA, s * 61, 80)), box(46, 26, 6, 1, at=(FA, s * 58, 44)), box(30, 6, 30, 1, at=(FA, s * 47, 58)))
        a.add(tower, ALU)                                                         # 쇼크 타워
        a.add(cyl(5.5, 1.6, 16, at=(FA, s * 61, 85)), DARK)
        for dx in (-9, 9):
            a.add(cyl(1.3, 2.4, 8, at=(FA + dx, s * 61 + 6, 85)), DARK)
        a.add(box(86, 2, 36, 0.8, at=(FA + 28, s * 47, 60)), BODY)                # 에이프런 이너
        up = extrude([(X_DASH - 4, 78), (X_DASH - 4, 86), (190, 80), (234, 66), (234, 59), (190, 72)], 7, axis='y')
        a.add(mv(up, 0, s * 78 - 3.5, 0), DARK)                                   # 펜더 어퍼 멤버
        a.add(box(6, 9, 40, 1.5, at=(236, s * 60, 52)), DARK)                     # 캐리어 측면
        a.add(box(40, 30, 3, 1, at=(X_DASH + 22, s * 62, 34)), BODY)              # 휠하우스 뒤 보강
    a.add(box(6, 150, 7, 1.5, at=(236, 0, 70)), DARK)                            # 캐리어 상단
    a.add(box(6, 128, 6, 1.5, at=(236, 0, 30)), DARK)
    a.add(box(7, 140, 11, 2.5, at=(250.5, 0, 36.5)), ALU)                        # 범퍼 빔
    a.add(box(60, 8, 6, 1.5, at=(205, 0, 26)), DARK)                             # 서브프레임 마운트 크로스
    return a


def center_floor():
    """센터 플로어: 바닥 패널과 큰 변속기 터널(후륜구동)."""
    a = Asm()
    for s in (-1, 1):
        a.add(box(X_DASH - X_KICK, 62, 2.2, 0.6, at=((X_DASH + X_KICK) / 2, s * 52, 8)), BODY)
        for i in range(7):
            a.add(box(22, 44, 1.0, 0.3, at=(X_KICK + 20 + i * 28, s * 52, 9.4)), BODY)       # 바닥 비드
    tun = extrude([(-23, 7), (-13, 33), (13, 33), (23, 7), (20, 7), (11, 30.5), (-11, 30.5), (-20, 7)], X_DASH - X_KICK, axis='x')
    a.add(mv(tun, X_KICK, 0, 0), BODY)
    a.add(box(X_DASH - X_KICK - 30, 7, 2, 0.6, at=((X_DASH + X_KICK) / 2, 0, 34)), DARK)       # 터널 보강
    return a


def sill_inner():
    """사이드실 이너 (LH)."""
    a = Asm()
    a.add(box(X_DASH - X_KICK + 8, 7, 15, 2, at=((X_DASH + X_KICK) / 2 + 1, 80.5, 9)), DARK)
    return a


def seat_cross():
    """시트 크로스 멤버 세트."""
    a = Asm()
    for x in (72, 30, -42):
        for s in (-1, 1):
            m = extrude([(-4.5, 0), (-3, 6.5), (3, 6.5), (4.5, 0)], 56, axis='y')
            a.add(mv(m, x, s * 50.5 - 28, 9), DARK)
            a.add(box(8, 8, 3, 0.6, at=(x, s * 38, 17)), BODY)                      # 시트 브래킷
            a.add(box(8, 8, 3, 0.6, at=(x, s * 66, 17)), BODY)
    return a


def rear_floor():
    """리어 플로어: 킥업, 리어 사이드 멤버, 휠하우스 이너, 트렁크 바닥, 리어 패널."""
    a = Asm()
    kick = extrude([(X_KICK - 2, 7), (X_KICK + 1, 7), (X_KICK - 8, 31), (X_KICK - 11, 31)], 166, axis='y')
    a.add(mv(kick, 0, -83, 0), BODY)
    a.add(box(X_KICK - 10 - X_REAR, 100, 2.2, 0.6, at=((X_KICK - 10 + X_REAR) / 2, 0, 30)), BODY)
    a.add(box(52, 86, 2, 0.6, at=(-208, 0, 22)), BODY)                              # 트렁크 웰
    for s in (-1, 1):
        a.add(box(52, 2, 9, 0.5, at=(-208, s * 43, 26)), BODY)
        a.add(box(X_KICK - X_REAR - 6, 9, 11, 2, at=((X_KICK + X_REAR) / 2 - 3, s * 51, 24.5)), DARK)   # 리어 사이드 멤버
        wh = lathe([(WR - 4, 0), (WR - 1, 0), (WR - 1, 24), (WR - 4, 24), (WR - 4, 0)], 28, 'y')
        wh.apply_translation([RA, s * 68 - 12, WZ])
        a.add(wh.slice_plane([0, 0, 31], [0, 0, 1]), BODY)                            # 휠하우스 이너
        a.add(hull(cyl(11, 4, 16, at=(RA, s * 50, 60)), box(30, 20, 4, 1, at=(RA, s * 50, 40))), DARK)   # 리어 쇼크 마운트
        a.add(box(2.2, 22, 62, 0.8, at=(X_REAR + 1, s * 72, 62)), BODY)               # 테일램프 포켓
    for x in (-112, -166, -232):
        a.add(box(8, 96, 6, 1.5, at=(x, 0, 34)), DARK)                              # 리어 크로스 멤버
    a.add(box(2.4, 168, 32, 1, at=(X_REAR + 1, 0, 46)), BODY)                       # 리어 패널
    a.add(box(5, 150, 6, 1.5, at=(X_REAR - 2, 0, 40)), DARK)                        # 리어 범퍼 빔 마운트
    return a


def package_tray():
    """패키지 트레이와 리어 시트백 패널 (세단 고유)."""
    a = Asm()
    holes = [[(y0, 44), (y0 + 34, 44), (y0 + 34, 76), (y0, 76)] for y0 in (-56, -17, 22)]
    back = extrude([(-78, 31), (78, 31), (78, 90), (-78, 90)], 2, holes, axis='x')
    back.apply_transform(R(-11, Y, [0, 0, 31]))
    a.add(mv(back, -113, 0, 0), BODY)
    tray = extrude([(-124, -76), (-124, 76), (-188, 70), (-188, -70)], 2,
                   [[(-140 + 9 * math.cos(t), s * 46 + 9 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 14, endpoint=False)] for s in (-1, 1)])
    a.add(mv(tray, 0, 0, 91), BODY)
    a.add(box(6, 150, 5, 1.5, at=(-186, 0, 94)), DARK)                              # 백라이트 하단 멤버
    for s in (-1, 1):
        a.add(box(60, 5, 5, 1.2, at=(-155, s * 72, 89)), DARK)
    return a


def roof_bows(front=True):
    """루프 헤더와 보. front: 프런트 헤더 + 보 1, 아니면 보 2 + 리어 헤더."""
    a = Asm()
    for x, w in (((41, 9), (4, 6)) if front else ((-38, 6), (-81, 9))):
        pts = [(x - w / 2, -63), (x + w / 2, -63), (x + w / 2, 63), (x - w / 2, 63)]
        a.add(drape_z(pts, 3.0, lambda xx, yy: roof_z(xx, yy) - 1.3, edge=10), DARK)
    return a


def roof():
    """루프 패널."""
    a = Asm()
    pts = [(45, -61), (48, -30), (49, 0), (48, 30), (45, 61), (-84, 59), (-87, 0), (-84, -59)]
    a.add(drape_z(rounded(pts, 4, 3), 1.2, roof_z, edge=12), BODY)
    return a


def hood():
    a = Asm()
    pts = [(112, -86), (108, -40), (107, 0), (108, 40), (112, 86), (190, 84), (239, 78), (244, 40), (245, 0), (244, -40), (239, -78), (190, -84)]

    def hz(x, y):
        hw = np.interp(x, [108, 245], [88, 80])
        return hood_z(x) + 3.2 - 7.5 * (np.abs(y) / hw) ** 2.6

    a.add(drape_z(rounded(pts, 5, 3), 1.2, hz, edge=12), ALU)
    inner = [(118, -70), (118, 70), (232, 66), (232, -66)]
    cut = [[(cx - 20, cy - 16), (cx + 20, cy - 16), (cx + 20, cy + 16), (cx - 20, cy + 16)] for cx in (150, 200) for cy in (-38, 0, 38)]
    a.add(drape_z(inner, 0.8, lambda x, y: hz(x, y) - 3.2, cut, edge=16), ALU)
    return a


def trunk_lid():
    a = Asm()
    pts = [(-190.5, -80), (-190.5, 80), (-238, 78), (-240, 0), (-238, -78)]

    def tz(x, y):
        return np.interp(x, [-240, -190], [96.2, 100.6]) + 1.2 - 5.0 * (np.abs(y) / 80.0) ** 2.4

    a.add(drape_z(rounded(pts, 4, 3), 1.2, tz), ALU)
    back = extrude(rounded([(-78, 62), (78, 62), (78, 93.5), (-78, 93.5)], 5), 1.2,
                   [rounded([(-27, 68), (27, 68), (27, 82), (-27, 82)], 2)], axis='x')
    a.add(mv(back, -241.6, 0, 0), ALU)
    a.add(mv(extrude([(-70, 66), (70, 66), (70, 90), (-70, 90)], 0.8, axis='x'), -237.5, 0, 0), ALU)
    return a


def lh(fn, *args):
    return fn(*args)


def rh(fn, *args):
    return mirror_y(fn(*args))


PARTS = {
    'FrontModule': front_module, 'CenterFloor': center_floor, 'RearFloor': rear_floor,
    'SillInnerLH': sill_inner, 'SillInnerRH': lambda: rh(sill_inner), 'SeatCross': seat_cross,
    'SideInnerLH': side_inner, 'SideInnerRH': lambda: rh(side_inner),
    'SideOuterLH': side_outer, 'SideOuterRH': lambda: rh(side_outer),
    'RoofBowsF': lambda: roof_bows(True), 'RoofBowsR': lambda: roof_bows(False), 'PackageTray': package_tray,
    'Roof': roof, 'FenderLH': fender, 'FenderRH': lambda: rh(fender),
    'DoorFL': lambda: door(True), 'DoorFR': lambda: rh(door, True),
    'DoorRL': lambda: door(False), 'DoorRR': lambda: rh(door, False),
    'Hood': hood, 'TrunkLid': trunk_lid,
}

# 공정 순서대로 차체에 붙는 부품
UNDERBODY = ['FrontModule', 'CenterFloor', 'RearFloor', 'SillInnerLH', 'SillInnerRH', 'SeatCross']
SIDES = ['SideInnerLH', 'SideOuterLH', 'SideInnerRH', 'SideOuterRH']
UPPER = ['RoofBowsF', 'RoofBowsR', 'PackageTray', 'Roof']
CLOSURES = ['FenderLH', 'FenderRH', 'DoorFL', 'DoorFR', 'DoorRL', 'DoorRR', 'Hood', 'TrunkLid']


# 공정 중간 상태를 한 덩어리로 묶은 것
ASSY = {
    'SideLH': ['SideInnerLH', 'SideOuterLH'], 'SideRH': ['SideInnerRH', 'SideOuterRH'],
    'Underbody': UNDERBODY,
    'Framed': UNDERBODY + SIDES,
    'BIW': UNDERBODY + SIDES + UPPER,
    'Complete': UNDERBODY + SIDES + UPPER + CLOSURES,
}

# 그리퍼가 잡는 자리: (잡는 점, 그 면의 바깥 법선, 그리퍼 긴 변 방향, 그리퍼 종류)
GRIP = {
    'FrontModule': ((178, 34, 92), (0, 0, 1), (1, 0, 0), 'Grip'),
    'CenterFloor': ((12, 48, 10), (0, 0, 1), (1, 0, 0), 'Grip'),
    'RearFloor': ((-165, 36, 32), (0, 0, 1), (1, 0, 0), 'Grip'),
    'SillInnerLH': ((12, 80.5, 17), (0, 0, 1), (1, 0, 0), 'GripS'),
    'SillInnerRH': ((12, -80.5, 17), (0, 0, 1), (1, 0, 0), 'GripS'),
    'SeatCross': ((30, 50, 18), (0, 0, 1), (1, 0, 0), 'GripS'),
    'Underbody': ((12, 48, 10), (0, 0, 1), (1, 0, 0), 'Grip'),
    'SideInnerLH': ((0, 88, 66), (0, -1, 0), (1, 0, 0), 'Grip'),
    'SideInnerRH': ((0, -88, 66), (0, 1, 0), (1, 0, 0), 'Grip'),
    'SideOuterLH': ((0, 96.5, 66), (0, 1, 0), (1, 0, 0), 'Grip'),
    'SideOuterRH': ((0, -96.5, 66), (0, -1, 0), (1, 0, 0), 'Grip'),
    'SideLH': ((0, 96.5, 66), (0, 1, 0), (1, 0, 0), 'Grip'),
    'SideRH': ((0, -96.5, 66), (0, -1, 0), (1, 0, 0), 'Grip'),
    'RoofBowsF': ((22, 30, 132), (0, 0, 1), (0, 1, 0), 'GripS'),
    'RoofBowsR': ((-60, -30, 131), (0, 0, 1), (0, 1, 0), 'GripS'),
    'PackageTray': ((-156, 30, 93.5), (0, 0, 1), (0, 1, 0), 'GripS'),
    'Roof': ((-20, -28, 133), (0, 0, 1), (1, 0, 0), 'Grip'),
    'FenderLH': ((182, 91.5, 64), (0, 1, 0), (1, 0, 0), 'GripS'),
    'FenderRH': ((182, -91.5, 64), (0, -1, 0), (1, 0, 0), 'GripS'),
    'DoorFL': ((62, 96, 58), (0, 1, 0), (1, 0, 0), 'GripS'),
    'DoorFR': ((62, -96, 58), (0, -1, 0), (1, 0, 0), 'GripS'),
    'DoorRL': ((-52, 96, 58), (0, 1, 0), (1, 0, 0), 'GripS'),
    'DoorRR': ((-52, -96, 58), (0, -1, 0), (1, 0, 0), 'GripS'),
    'Hood': ((176, 36, 91), (0, 0, 1), (0, 1, 0), 'Grip'),
    'TrunkLid': ((-214, 30, 99.5), (0, 0, 1), (0, 1, 0), 'GripS'),
}


def assembly(names):
    a = Asm()
    for n in names:
        a.merge(PARTS[n]())
    return a


def build(name):
    """부품 하나 또는 묶음."""
    return PARTS[name]() if name in PARTS else assembly(ASSY[name])
