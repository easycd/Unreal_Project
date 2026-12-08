"""대형 SUV 차체(BIW)와 공정 단계별 조립 상태. 원점은 차체 바닥 중앙, 전방이 +X."""
import math

import numpy as np

from geo import Asm, R, T, X, Y, Z, box, box0, cyl, extrude, hull, lathe, mv, rot, sqtube

BODY, ALU, DARK = 'M_BodySteel', 'M_BodyAlu', 'M_BodySteelDark'
HALF_W = 98.0          # 차폭의 절반
SIDE_T = 7.0           # 사이드 패널 두께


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


FRONT_DOOR = [(141, 21), (141, 93), (96, 137), (40, 145), (31, 145), (31, 21)]
REAR_DOOR = [(17, 21), (17, 145), (-66, 144), (-98, 112), (-103, 64), (-84, 21)]
QUARTER = [(-116, 112), (-108, 138), (-186, 140), (-216, 128), (-222, 112)]
FRONT_WIN = [(133, 97), (92, 131), (40, 138), (37, 97)]
REAR_WIN = [(11, 97), (11, 138), (-63, 137), (-90, 110), (-92, 97)]


def side_panel():
    """사이드 아우터 컴플리트 (LH 기준, y+ 쪽)."""
    outer = [(150, 0), (150, 96), (97, 145), (40, 153), (-190, 151), (-228, 139), (-250, 102), (-252, 46), (-240, 31)]
    outer += arc(-150, 6, 47, 148, 32, 12)
    outer += [(-107, 0)]
    holes = [rounded(FRONT_DOOR, 7), rounded(REAR_DOOR, 7), rounded(QUARTER, 5)]
    a = Asm()
    m = extrude(rounded(outer, 4, 3), SIDE_T, holes, axis='y')
    a.add(mv(m, 0, HALF_W - SIDE_T, 0), BODY)
    # 안쪽 보강 (로커 이너, 필러 이너)
    a.add(box(255, 9, 16, 2, at=(22, HALF_W - SIDE_T - 4, 10)), DARK)
    a.add(box(11, 5, 120, 1.5, at=(24, HALF_W - SIDE_T - 2, 84)), DARK)
    a.add(box(250, 6, 6, 1.5, at=(-70, HALF_W - SIDE_T - 3, 148)), DARK)
    return a


def mirror_y(a):
    """좌우 대칭 복사. 면 방향은 trimesh 가 반전 변환에서 알아서 맞춘다."""
    out = Asm()
    M = np.diag([1.0, -1.0, 1.0, 1.0])
    for m, k in a.items:
        m = m.copy()
        m.apply_transform(M)
        out.add(m, k)
    return out


def center_floor():
    a = Asm()
    a.add(box(250, 176, 3, 0.8, at=(25, 0, 9)), BODY)
    tun = extrude([(-14, 0), (14, 0), (9, 16), (-9, 16)], 250, axis='x')
    a.add(mv(tun, -100, 0, 10), BODY)
    for x in (120, 62, 4, -50):
        for s in (-1, 1):
            a.add(box(9, 70, 7, 1.5, at=(x, s * 50, 14)), DARK)
    for i in range(9):                         # 바닥 비드
        for s in (-1, 1):
            a.add(box(34, 3, 1.2, 0.4, at=(-70 + i * 26, s * 52, 11)), BODY)
    return a


def rear_floor():
    a = Asm()
    a.add(box(152, 176, 3, 0.8, at=(-176, 0, 31)), BODY)
    a.add(box(6, 176, 22, 1, at=(-100, 0, 20)), BODY)                  # 킥업
    a.add(cyl(34, 14, 28, at=(-205, 0, 18)), BODY)                     # 스페어 타이어 웰
    for s in (-1, 1):
        a.add(box(150, 9, 12, 2, at=(-176, s * 56, 24)), DARK)         # 리어 사이드 멤버
        wh = lathe([(34, 0), (43, 0), (43, 30), (34, 30), (34, 0)], 24, 'y')
        wh.apply_translation([-150, s * 76 - 15, 6])
        a.add(wh.slice_plane([0, 0, 30], [0, 0, 1]), BODY)             # 휠하우스 이너
    for x in (-130, -180, -235):
        a.add(box(8, 120, 6, 1.5, at=(x, 0, 35)), DARK)
    a.add(box(5, 180, 34, 1.5, at=(-250, 0, 47)), BODY)                # 백 패널
    return a


def front_end():
    """엔진룸: 대시, 프런트 사이드 멤버, 스트럿 타워, 에이프런, 라디에이터 서포트."""
    a = Asm()
    a.add(box(4, 180, 86, 1, at=(150, 0, 53)), BODY)                   # 대시 패널
    a.add(box(22, 184, 10, 2.5, at=(146, 0, 99)), BODY)                # 카울
    for s in (-1, 1):
        a.add(box(104, 9, 13, 2, at=(200, s * 44, 34)), DARK)          # 사이드 멤버
        a.add(box(96, 3, 44, 1, at=(198, s * 82, 66)), BODY)           # 에이프런
        a.add(hull(cyl(17, 4, 20, at=(186, s * 64, 84)), box(40, 34, 4, 1, at=(186, s * 66, 46))), BODY)
        a.add(cyl(6, 1.5, 16, at=(186, s * 64, 88)), DARK)
        a.add(box(98, 6, 6, 1.5, at=(199, s * 84, 90)), DARK)          # 어퍼 멤버
        a.add(box(5, 8, 62, 1.5, at=(249, s * 60, 60)), DARK)          # 라디에이터 서포트 측면
    a.add(box(5, 170, 7, 1.5, at=(249, 0, 90)), DARK)
    a.add(box(5, 130, 7, 1.5, at=(249, 0, 30)), DARK)
    a.add(box(8, 150, 10, 2, at=(253, 0, 44)), 'M_BodyAlu')            # 범퍼 빔
    return a


def roof_frame():
    a = Asm()
    for x in (95, 30, -30, -95, -160, -205):
        a.add(box(7, 176, 4, 1, at=(x, 0, 149)), DARK)                 # 루프 보
    a.add(box(10, 178, 6, 2, at=(-232, 0, 138)), DARK)                 # 리어 헤더
    return a


def roof_panel():
    a = Asm()
    top = [(100, -86), (100, 86), (-190, 88), (-230, 84), (-230, -84), (-190, -88)]
    m = extrude(rounded(top, 6, 3), 2.2)
    a.add(mv(m, 0, 0, 151.5), BODY)
    for y in (-60, -30, 0, 30, 60):
        a.add(box(240, 3, 0.8, 0.3, at=(-60, y, 154)), BODY)           # 루프 비드
    return a


def door(front=True):
    """도어 (LH). 창틀 포함."""
    o = FRONT_DOOR if front else REAR_DOOR
    w = FRONT_WIN if front else REAR_WIN
    pts = rounded(o, 6)
    c = np.mean(np.array(pts), axis=0)
    pts = [tuple(c + (np.array(p) - c) * 0.985) for p in pts]
    a = Asm()
    m = extrude(pts, 5.5, [rounded(w, 5)], axis='y')
    a.add(mv(m, 0, HALF_W - 4.5, 0), ALU)
    belt = min(p[1] for p in w)
    x0, x1 = min(p[0] for p in o) + 4, max(p[0] for p in o) - 4
    a.add(box(x1 - x0, 3, 4, 1, at=((x0 + x1) / 2, HALF_W - 6, belt - 6)), DARK)   # 임팩트 빔
    a.add(rot(box((x1 - x0) * 1.02, 2.5, 4, 1), 12, Y).apply_translation([(x0 + x1) / 2, HALF_W - 6, 52]), DARK)
    return a


def hood():
    a = Asm()
    top = [(148, -84), (148, 84), (250, 78), (256, 40), (256, -40), (250, -78)]
    m = extrude(rounded(top, 8, 4), 3)
    m.apply_transform(R(4, Y, [148, 0, 100]))
    a.add(mv(m, 0, 0, 99), ALU)
    return a


def fender():
    """프런트 펜더 (LH)."""
    outer = [(150, 44), (150, 97), (252, 86), (256, 50), (246, 40)] + arc(200, 6, 47, 40, 140, 12)
    a = Asm()
    a.add(mv(extrude(outer, 3, axis='y'), 0, HALF_W - 3, 0), ALU)
    return a


def tailgate():
    a = Asm()
    prof = [(-87, 0), (87, 0), (84, 100), (-84, 100)]          # (y, z)
    win = rounded([(-70, 52), (70, 52), (66, 92), (-66, 92)], 6)
    m = extrude(prof, 5, [win], axis='x')
    m.apply_transform(R(-10, Y))
    a.add(mv(m, -258, 0, 44), ALU)
    return a


def lh_rh(fn, *args):
    l = fn(*args)
    return Asm().merge(l).merge(mirror_y(l))


def stage(name):
    a = Asm()
    if name in ('Floor', 'Framed', 'Roofed', 'Complete'):
        a.merge(center_floor()).merge(rear_floor()).merge(front_end())
    if name in ('Framed', 'Roofed', 'Complete'):
        a.merge(lh_rh(side_panel)).merge(roof_frame())
    if name in ('Roofed', 'Complete'):
        a.merge(roof_panel())
    if name == 'Complete':
        a.merge(lh_rh(door, True)).merge(lh_rh(door, False)).merge(lh_rh(fender)).merge(hood()).merge(tailgate())
    return a
